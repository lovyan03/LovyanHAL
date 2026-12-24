// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_WORKER_HPP_
#define LHAL_REMOTE_SERVER_WORKER_HPP_

#include "../assert.hpp"
#include "../error.hpp"
#include "../frame/frame.hpp"
#include "../runtime/runtime.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::remote {

/*!
  @brief Bounded work/completion queue and worker pool separating remote wire
         framing (Ping/Pong, Credit, Data) from blocking bus execution.

  On targets without real multi-tasking primitives (stub Task, Mutex, or
  Event), start() returns UNSUPPORTED so callers fall back to synchronous
  dispatch automatically. start(), stop(), and enqueue*() must be called from
  the wire/control task only.
 */
class RemoteServerWorkerPool {
public:
    static constexpr uint8_t kMaxWorkers = 4;
    static constexpr size_t kQueueCap    = 16;

    static constexpr bool isSupported()
    {
        return LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK != LHAL_V2_VARIANT_ID_FRAMEWORK_STUB &&
               LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX != LHAL_V2_VARIANT_ID_FRAMEWORK_STUB &&
               LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT != LHAL_V2_VARIANT_ID_FRAMEWORK_STUB;
    }

    struct WorkItem {
        uint32_t epoch      = 0;
        uint8_t seq         = 0;
        bool wants_response = true;
        // Per-physical-bus FIFO key (binding slot index + 1; 0 = unordered).
        // Items sharing a key execute one at a time in enqueue order;
        // items with other keys still run in parallel on other workers.
        uint32_t order_key   = 0;
        uint64_t wait_us     = 0;
        uint64_t received_us = 0;
        uint8_t payload[frame::kMaxPayload]{};
        size_t payload_len = 0;
    };

    struct DoneItem {
        uint32_t epoch        = 0;
        uint8_t seq           = 0;
        bool wants_response   = true;
        error::error_t status = error::error_t::OK;
        uint8_t resp[frame::kMaxPayload]{};
        size_t resp_len = 0;
    };

    using exec_fn_t = void (*)(void* ctx, uint8_t worker_idx, const WorkItem& work, DoneItem& done);

    RemoteServerWorkerPool() = default;
    ~RemoteServerWorkerPool()
    {
        stop();
    }

    RemoteServerWorkerPool(const RemoteServerWorkerPool&)            = delete;
    RemoteServerWorkerPool& operator=(const RemoteServerWorkerPool&) = delete;

    result_t<void> start(uint8_t worker_count, exec_fn_t fn, void* ctx, uint32_t stack_bytes = 8192)
    {
        if (LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB ||
            LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        if (worker_count == 0 || worker_count > kMaxWorkers || fn == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_running) {
            stop();
        }
        _exec_fn      = fn;
        _exec_ctx     = ctx;
        _worker_count = worker_count;
        _stopping.store(false, std::memory_order_release);
        _work_head = _work_tail = _work_count = 0;
        _done_head = _done_tail = _done_count = 0;
        _has_wire_head                        = false;
        _idle_mask                            = 0;
        _active_order_keys                    = 0;
        _active_workers.store(0, std::memory_order_release);
        _outstanding_work.store(0, std::memory_order_release);

        for (uint8_t i = 0; i < _worker_count; ++i) {
            (void)_worker_events[i].wait(0);
            _worker_args[i] = {this, i};
            auto started =
                _tasks[i].start(&RemoteServerWorkerPool::workerEntry, &_worker_args[i], "lhal_rw", stack_bytes, 2);
            if (!started.has_value()) {
                if (i > 0) {
                    _worker_count = i;
                    _running      = true;
                    stop();
                } else {
                    _worker_count = 0;
                    _running      = false;
                }
                return started;
            }
        }
        _running = true;
        return {};
    }

    void stop()
    {
        if (!_running) {
            return;
        }
        {
            runtime::MutexGuard lk(_mu);
            _stopping.store(true, std::memory_order_release);
            _idle_mask = 0;
        }
        for (uint8_t i = 0; i < _worker_count; ++i) {
            _worker_events[i].notify();
        }
        for (uint8_t i = 0; i < _worker_count; ++i) {
            _tasks[i].join();
        }
        _running      = false;
        _worker_count = 0;
        _outstanding_work.store(0, std::memory_order_release);
    }

    bool running() const
    {
        return _running;
    }

    uint8_t workerCount() const
    {
        return _worker_count;
    }

    uint8_t activeWorkers() const
    {
        return _active_workers.load(std::memory_order_acquire);
    }

    size_t outstandingWorkCount() const
    {
        return _outstanding_work.load(std::memory_order_acquire);
    }

    uint32_t epoch() const
    {
        return _epoch.load(std::memory_order_acquire);
    }

    uint32_t advanceEpoch()
    {
        const uint32_t next = _epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
        dropOlderThan(next);
        return next;
    }

    result_t<void> enqueuePayload(uint32_t epoch, uint8_t seq, bool wants_response, data::ConstDataSpan payload,
                                  uint64_t wait_us, uint64_t received_us, uint32_t order_key = 0)
    {
        if (!_running || _stopping.load(std::memory_order_acquire)) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        if (payload.size > sizeof(WorkItem::payload)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        int wake_idx = -1;
        {
            runtime::MutexGuard lk(_mu);
            if (_work_count >= kQueueCap ||
                _outstanding_work.load(std::memory_order_acquire) + _done_count >= kQueueCap) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            auto& dst          = _work_q[_work_tail];
            dst.epoch          = epoch;
            dst.seq            = seq;
            dst.wants_response = wants_response;
            dst.order_key      = order_key <= 32 ? order_key : 0;
            dst.wait_us        = wait_us;
            dst.received_us    = received_us;
            dst.payload_len    = payload.size;
            if (payload.size > 0) {
                ::memcpy(dst.payload, payload.data, payload.size);
            }
            _work_tail = (_work_tail + 1) % kQueueCap;
            ++_work_count;
            _outstanding_work.fetch_add(1, std::memory_order_acq_rel);
            wake_idx = claimIdleWorkerLocked();
        }
        if (wake_idx >= 0) {
            _worker_events[wake_idx].notify();
        }
        return {};
    }

    // Peek the head DoneItem into pool-owned wire storage without placing a
    // 264-byte DoneItem on the wire task stack. Call consumeDone() once sent.
    const DoneItem* peekDone()
    {
        if (!_running) {
            return nullptr;
        }
        runtime::MutexGuard lk(_mu);
        if (_has_wire_head) {
            return &_wire_head;
        }
        if (_done_count == 0) {
            return nullptr;
        }
        _wire_head = _done_q[_done_head];
        _done_head = (_done_head + 1) % kQueueCap;
        --_done_count;
        _has_wire_head = true;
        return &_wire_head;
    }

    void consumeDone()
    {
        if (!_running) {
            return;
        }
        runtime::MutexGuard lk(_mu);
        _has_wire_head = false;
    }

    result_t<void> enqueue(const WorkItem& item)
    {
        if (!_running || _stopping.load(std::memory_order_acquire)) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        // Same validation as enqueuePayload(): an oversize payload_len or
        // an order_key above 32 would otherwise reach the 1u << (key - 1)
        // bookkeeping as an out-of-range shift.
        if (item.payload_len > sizeof(WorkItem::payload)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        int wake_idx = -1;
        {
            runtime::MutexGuard lk(_mu);
            if (_work_count >= kQueueCap ||
                _outstanding_work.load(std::memory_order_acquire) + _done_count >= kQueueCap) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            _work_q[_work_tail] = item;
            if (_work_q[_work_tail].order_key > 32) {
                _work_q[_work_tail].order_key = 0;
            }
            _work_tail = (_work_tail + 1) % kQueueCap;
            ++_work_count;
            _outstanding_work.fetch_add(1, std::memory_order_acq_rel);
            wake_idx = claimIdleWorkerLocked();
        }
        if (wake_idx >= 0) {
            _worker_events[wake_idx].notify();
        }
        return {};
    }

    bool popDone(DoneItem& out)
    {
        if (!_running) {
            return false;
        }
        runtime::MutexGuard lk(_mu);
        if (_done_count == 0) {
            return false;
        }
        out        = _done_q[_done_head];
        _done_head = (_done_head + 1) % kQueueCap;
        --_done_count;
        return true;
    }

    // Re-insert a popped DoneItem at the front when the wire encoder is full.
    void pushDoneFront(const DoneItem& item)
    {
        if (!_running) {
            return;
        }
        runtime::MutexGuard lk(_mu);
        // Do not consume a completion slot already reserved by accepted work.
        if (_outstanding_work.load(std::memory_order_acquire) + _done_count < kQueueCap) {
            _done_head          = (_done_head + kQueueCap - 1) % kQueueCap;
            _done_q[_done_head] = item;
            ++_done_count;
        }
    }

    // Compact out done items belonging to an older epoch, and drop the
    // retained wire head if it is one. Queued work items are NOT removed:
    // they keep occupying queue capacity until dequeued, where the exec
    // thunk sees the stale epoch and skips the actual processing.
    void dropOlderThan(uint32_t min_epoch)
    {
        if (!_running) {
            return;
        }
        runtime::MutexGuard lk(_mu);
        size_t kept = 0;
        for (size_t i = 0; i < _done_count; ++i) {
            const size_t src = (_done_head + i) % kQueueCap;
            if (_done_q[src].epoch >= min_epoch) {
                const size_t dst = (_done_head + kept) % kQueueCap;
                if (dst != src) {
                    _done_q[dst] = _done_q[src];
                }
                ++kept;
            }
        }
        _done_tail  = (_done_head + kept) % kQueueCap;
        _done_count = kept;
        if (_has_wire_head && _wire_head.epoch < min_epoch) {
            _has_wire_head = false;
        }
    }

    size_t pendingWorkCount()
    {
        if (!_running) {
            return 0;
        }
        runtime::MutexGuard lk(_mu);
        return _work_count;
    }

private:
    struct WorkerArg {
        RemoteServerWorkerPool* self = nullptr;
        uint8_t idx                  = 0;
    };

    static void workerEntry(void* raw)
    {
        auto* arg = static_cast<WorkerArg*>(raw);
        arg->self->workerLoop(arg->idx);
    }

    int claimIdleWorkerLocked()
    {
        if (_idle_mask == 0) {
            return -1;
        }
        for (uint8_t i = 0; i < _worker_count; ++i) {
            const uint8_t bit = static_cast<uint8_t>(1u << i);
            if ((_idle_mask & bit) != 0) {
                _idle_mask &= static_cast<uint8_t>(~bit);
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void workerLoop(uint8_t worker_idx)
    {
        const uint8_t bit = static_cast<uint8_t>(1u << worker_idx);
        for (;;) {
            WorkItem work;
            bool got = false;
            {
                runtime::MutexGuard lk(_mu);
                // Take the oldest item whose order key is not executing:
                // same-key items run strictly in enqueue order, other
                // keys (and unordered work) are not blocked behind them.
                int pick = -1;
                for (size_t i = 0; i < _work_count; ++i) {
                    const auto& cand = _work_q[(_work_head + i) % kQueueCap];
                    if (cand.order_key == 0 || (_active_order_keys & (uint32_t{1} << (cand.order_key - 1))) == 0) {
                        pick = static_cast<int>(i);
                        break;
                    }
                }
                if (pick >= 0) {
                    const size_t pick_idx = static_cast<size_t>(pick);
                    work                  = _work_q[(_work_head + pick_idx) % kQueueCap];
                    for (size_t j = pick_idx; j + 1 < _work_count; ++j) {
                        _work_q[(_work_head + j) % kQueueCap] = _work_q[(_work_head + j + 1) % kQueueCap];
                    }
                    _work_tail = (_work_tail + kQueueCap - 1) % kQueueCap;
                    --_work_count;
                    if (work.order_key != 0) {
                        _active_order_keys |= uint32_t{1} << (work.order_key - 1);
                    }
                    _idle_mask &= static_cast<uint8_t>(~bit);
                    got = true;
                } else if (_stopping.load(std::memory_order_acquire)) {
                    _idle_mask &= static_cast<uint8_t>(~bit);
                    break;
                } else {
                    _idle_mask |= bit;
                }
            }
            if (!got) {
                if (!_worker_events[worker_idx].wait(types::TIMEOUT_FOREVER).has_value()) {
                    runtime::delayMs(1);
                }
                continue;
            }

            _active_workers.fetch_add(1, std::memory_order_acq_rel);
            DoneItem done;
            done.epoch          = work.epoch;
            done.seq            = work.seq;
            done.wants_response = work.wants_response;
            _exec_fn(_exec_ctx, worker_idx, work, done);
            _active_workers.fetch_sub(1, std::memory_order_acq_rel);

            int wake_idx = -1;
            {
                runtime::MutexGuard lk(_mu);
                if (done.wants_response) {
                    // Admission reserves one of the bounded work/done slots until
                    // this atomic handoff, so completion never waits for wire drain.
                    LHAL_ASSERT(_done_count < kQueueCap, "worker done reservation missing");
                    _done_q[_done_tail] = done;
                    _done_tail          = (_done_tail + 1) % kQueueCap;
                    ++_done_count;
                }
                _outstanding_work.fetch_sub(1, std::memory_order_acq_rel);
                if (work.order_key != 0) {
                    _active_order_keys &= ~(uint32_t{1} << (work.order_key - 1));
                    if (_work_count > 0) {
                        wake_idx = claimIdleWorkerLocked();
                    }
                }
            }
            if (wake_idx >= 0) {
                _worker_events[wake_idx].notify();
            }
        }
    }

    runtime::Mutex _mu;
    runtime::Task _tasks[kMaxWorkers];
    runtime::Event _worker_events[kMaxWorkers];
    WorkerArg _worker_args[kMaxWorkers]{};
    uint8_t _idle_mask = 0;
    // Bit (order_key - 1) set while an item with that key executes.
    uint32_t _active_order_keys = 0;

    WorkItem _work_q[kQueueCap]{};
    size_t _work_head  = 0;
    size_t _work_tail  = 0;
    size_t _work_count = 0;

    DoneItem _done_q[kQueueCap]{};
    size_t _done_head  = 0;
    size_t _done_tail  = 0;
    size_t _done_count = 0;
    DoneItem _wire_head{};
    bool _has_wire_head = false;

    exec_fn_t _exec_fn = nullptr;
    void* _exec_ctx    = nullptr;

    bool _running         = false;
    uint8_t _worker_count = 0;
    std::atomic<bool> _stopping{false};
    std::atomic<uint8_t> _active_workers{0};
    std::atomic<size_t> _outstanding_work{0};
    std::atomic<uint32_t> _epoch{1};
};

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_WORKER_HPP_
