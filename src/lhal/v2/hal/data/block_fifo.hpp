// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_BLOCK_FIFO_HPP_
#define LHAL_DATA_BLOCK_FIFO_HPP_

#include "../data.hpp"
#include "../memory/allocator.hpp"
#include "../runtime/runtime.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::data {

/*!
  @brief DMA-capable block-pool FIFO with reservation-order streaming.

  Owns a fixed pool of HAL-allocated DMA-capable blocks so producers draw
  directly into a borrowed block and consumers (SPI / display DMA) transmit
  the same block zero-copy without a separate staging buffer.

  Key contracts:
  - For zero-copy on L1-cached internal RAM chips (e.g. ESP32-P4/S3), choose
    `block_bytes` as a multiple of 64 bytes.
  - Producers call borrow() (safe from multiple tasks/cores). Allocation of a
    free block, stream-local index() assignment, and remaining byte size() are
    decided atomically under the internal mutex in reservation order.
  - WriteSlot::commit() may be called out of order; blocks become visible to
    the consumer strictly in borrow() order.
  - Destroying an uncommitted WriteSlot cuts the stream immediately, waking all
    waiters; skipping a missing strip in a pixel stream is never allowed.
  - Once total bytes of a stream have been borrowed, further borrow() returns
    an empty WriteSlot (!slot). A new stream may start via beginStream(total)
    (total > 0) once the previous stream has been fully borrowed and its
    producers have joined, overlapping the next frame's rendering with the
    previous frame's tail DMA.
  - Single-consumer contract: at most one consumer task may use Reader at a
    time. Consumer waits only when zero DMA leases are in flight (so N >= 1
    works without deadlock). On detachDmaLease(), the stream is terminated and
    the detached block ownership moves to DetachedDmaStorage (derived contract:
    subsequent peek() returns INVALID_STATE, matching StagedReaderSource).
  - Uncommitted WriteSlot destruction (_cut) and abort() close the entire FIFO
    across generations so no stale/incomplete frame can silently continue.
  - After one generation reaches eof(), peek() continues returning empty spans
    until prepareStream() explicitly switches to the next generation.
  - reset() is only allowed after the FIFO has been closed (abort / cut /
    detach) and all WriteSlots, DMA leases, active consumer transfers, and
    waiting tasks have left the FIFO; otherwise it returns BUSY (active users)
    or INVALID_STATE (not closed).
  - Lifetime: destroy all WriteSlots and join all producer/consumer tasks
    before destroying BlockFIFO (same join contract as WaitingFIFO).
 */
class BlockFIFO {
public:
    static constexpr size_t kMaxBlocks         = 16u;
    static constexpr size_t kQueueCap          = 32u;  // power of 2, >= kMaxBlocks
    static constexpr size_t kMaxPendingStreams = 4u;

    class WriteSlot final {
    public:
        WriteSlot() noexcept = default;
        ~WriteSlot() noexcept
        {
            if (_owner != nullptr) {
                _owner->cutUncommitted(_q_pos);
                _owner = nullptr;
            }
        }
        WriteSlot(const WriteSlot&)            = delete;
        WriteSlot& operator=(const WriteSlot&) = delete;

        WriteSlot(WriteSlot&& other) noexcept
            : _owner{other._owner}, _data{other._data}, _size{other._size}, _index{other._index}, _q_pos{other._q_pos}
        {
            other._owner = nullptr;
            other._data  = nullptr;
            other._size  = 0u;
        }

        WriteSlot& operator=(WriteSlot&& other) noexcept
        {
            if (this != &other) {
                if (_owner != nullptr) {
                    _owner->cutUncommitted(_q_pos);
                }
                _owner       = other._owner;
                _data        = other._data;
                _size        = other._size;
                _index       = other._index;
                _q_pos       = other._q_pos;
                other._owner = nullptr;
                other._data  = nullptr;
                other._size  = 0u;
            }
            return *this;
        }

        explicit operator bool() const noexcept
        {
            return _owner != nullptr;
        }

        uint8_t* data() const noexcept
        {
            return _data;
        }

        size_t size() const noexcept
        {
            return _size;
        }

        uint32_t index() const noexcept
        {
            return _index;
        }

        /// Publish the full reserved size() to the consumer in borrow() order.
        result_t<void> commit() noexcept
        {
            if (_owner == nullptr) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            BlockFIFO* owner = _owner;
            const uint32_t p = _q_pos;
            _owner           = nullptr;
            _data            = nullptr;
            _size            = 0u;
            return owner->commitSlot(p);
        }

    private:
        friend class BlockFIFO;
        WriteSlot(BlockFIFO* owner, uint8_t* data, size_t size, uint32_t index, uint32_t q_pos) noexcept
            : _owner{owner}, _data{data}, _size{size}, _index{index}, _q_pos{q_pos}
        {
        }

        BlockFIFO* _owner = nullptr;
        uint8_t* _data    = nullptr;
        size_t _size      = 0u;
        uint32_t _index   = 0u;
        uint32_t _q_pos   = 0u;
    };

    class Reader final : public Source {
    public:
        Reader(const Reader&)            = delete;
        Reader& operator=(const Reader&) = delete;

        /// Peek contiguous ready bytes in the current generation.
        /// Errors: INVALID_STATE (detached), CLOSED (aborted),
        /// BUFFER_UNDERFLOW (uncommitted slot dropped), TIMEOUT_ERROR (wait
        /// expired), or init error. Cursor is unchanged on error.
        result_t<ConstDataSpan> peek(size_t max_len) override
        {
            return _owner.peek(max_len);
        }

        /// Advance the consumer cursor by n contiguous ready bytes (may span
        /// multiple Ready blocks). Errors: INVALID_STATE (detached or active
        /// DMA lease), CLOSED (aborted), BUFFER_UNDERFLOW (cut),
        /// INVALID_ARGUMENT (n exceeds contiguous ready bytes or remaining
        /// generation bytes). On error, the cursor is not advanced (an initial
        /// queued generation may have been selected if none was active yet).
        result_t<void> advance(size_t n) override
        {
            return _owner.advance(n);
        }

        /// True iff the current generation is active, fully consumed, and the
        /// FIFO has not been closed (aborted / cut / detached).
        bool eof() const override
        {
            return _owner.consumerEof();
        }

        /// Wait for the next stream generation, verify its total byte count,
        /// and mark the consumer transfer active (blocks reset() until
        /// finishStream() is called).
        result_t<void> prepareStream(size_t expected_total) noexcept
        {
            return _owner.prepareConsumerStream(expected_total);
        }

        /// Mark the active consumer transfer complete so reset() may proceed.
        void finishStream() noexcept
        {
            _owner.finishConsumerStream();
        }

        /// Abort the entire FIFO after a consumer/transport failure.
        void abort() noexcept
        {
            _owner.abort();
        }

        /// Enable or disable non-blocking consumer reads (used by taskless
        /// cooperative pumps). When enabled, peek() and acquireDmaLease()
        /// return empty instead of waiting and awaitsRefill() returns true.
        void setNonBlocking(bool enable) noexcept
        {
            _owner.setReaderNonBlocking(enable);
        }

        /// Non-blocking variant of prepareStream(): activates the next pending
        /// stream only if its first block is already Ready. Returns true when
        /// activated, false when no ready stream is available yet, or an error.
        result_t<bool> tryPrepareReadyStream(size_t expected_total) noexcept
        {
            return _owner.tryPrepareReadyConsumerStream(expected_total);
        }

    private:
        friend class BlockFIFO;

        explicit Reader(BlockFIFO& owner) noexcept : _owner{owner}
        {
        }

        bool awaitsRefill() const override
        {
            return _owner.readerAwaitsRefill();
        }

        detail::DmaLease acquireDmaLease(size_t max_len) override
        {
            return _owner.acquireDmaLease(max_len);
        }

        void releaseDmaLease(detail::DmaLease lease, bool committed) override
        {
            _owner.releaseDmaLease(lease, committed);
        }

        detail::DetachedDmaStorage detachDmaLease(detail::DmaLease lease) override
        {
            return _owner.detachDmaLease(lease);
        }

        BlockFIFO& _owner;
    };

    BlockFIFO(size_t block_count, size_t block_bytes, uint32_t timeout_ms,
              memory::Allocator& allocator = memory::defaultAllocator()) noexcept
        : _allocator{&allocator}, _timeout_ms{timeout_ms}, _reader{*this}
    {
        if (block_count == 0u || block_count > kMaxBlocks || block_bytes == 0u ||
            timeout_ms == types::TIMEOUT_FOREVER) {
            _init_error = error::error_t::INVALID_ARGUMENT;
            return;
        }
        for (size_t i = 0u; i < block_count; ++i) {
            auto* p = static_cast<uint8_t*>(_allocator->allocate(block_bytes, memory::usage_t::PersistentDma));
            if (p == nullptr) {
                for (size_t j = 0u; j < i; ++j) {
                    _allocator->deallocate(_blocks[j]);
                    _blocks[j] = nullptr;
                }
                _init_error = error::error_t::OUT_OF_RESOURCE;
                return;
            }
            _blocks[i]             = p;
            _free_stack[_free_top] = static_cast<uint8_t>(i);
            ++_free_top;
        }
        _block_count = block_count;
        _block_bytes = block_bytes;
        _init_error  = error::error_t::OK;
        _valid       = true;
    }

    ~BlockFIFO() noexcept
    {
        if (!_valid) {
            return;
        }
        for (size_t i = 0u; i < _block_count; ++i) {
            if (_blocks[i] != nullptr && !_block_in_dma[i]) {
                _allocator->deallocate(_blocks[i]);
                _blocks[i] = nullptr;
            }
        }
    }

    BlockFIFO(const BlockFIFO&)            = delete;
    BlockFIFO& operator=(const BlockFIFO&) = delete;

    bool valid() const noexcept
    {
        return _valid;
    }

    size_t blockCount() const noexcept
    {
        return _block_count;
    }

    size_t blockBytes() const noexcept
    {
        return _block_bytes;
    }

    Reader& reader() noexcept
    {
        return _reader;
    }

    /// Start a new fixed-total stream generation (total_bytes > 0). May be
    /// called while the previous generation's tail blocks are still being
    /// transmitted, provided all bytes of the previous generation have already
    /// been borrowed.
    result_t<void> beginStream(size_t total_bytes, size_t stream_block_bytes = 0u) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        const size_t eff_block = (stream_block_bytes == 0u) ? _block_bytes : stream_block_bytes;
        if (total_bytes == 0u || eff_block > _block_bytes) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        bool wake_r = false;
        bool wake_w = false;
        {
            runtime::MutexGuard lock{_mutex};
            if (_aborted || _cut || _detached) {
                return make_unexpected(error::error_t::CLOSED);
            }
            if (_prod_left != 0u) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            if (_stream_count >= kMaxPendingStreams) {
                return make_unexpected(error::error_t::BUSY);
            }
            const uint32_t gen = ++_prod_gen;
            _prod_index        = 0u;
            _prod_left         = total_bytes;
            _prod_block_bytes  = eff_block;
            const size_t pos   = (_stream_head + _stream_count) % kMaxPendingStreams;
            _streams[pos]      = StreamGen{gen, total_bytes};
            ++_stream_count;
            wake_r = (_consumer_waiters > 0u);
            wake_w = (_producer_waiters > 0u);
        }
        if (wake_r) _readable.notify();
        if (wake_w) _writable.notify();
        return {};
    }

    /// Non-blocking attempt to borrow the next write block.
    /// Returns true if a block was borrowed (out is valid) OR the current
    /// stream has no remaining bytes to borrow (!out).
    /// Returns false if blocks remain to be borrowed but no free block is
    /// currently available.
    result_t<bool> tryBorrow(WriteSlot& out) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        out                = WriteSlot{};
        error::error_t err = error::error_t::OK;
        runtime::MutexGuard lock{_mutex};
        if (tryBorrowLocked(out, err)) {
            return (err == error::error_t::OK) ? result_t<bool>{true} : make_unexpected(err);
        }
        return false;
    }

    bool hasPendingWork() const noexcept
    {
        runtime::MutexGuard lock{_mutex};
        return _stream_count > 0u || (_cons_active && _cons_left > 0u) || _active_leases > 0u;
    }

    /// Borrow the next write block in stream order. Returns an empty WriteSlot
    /// (!slot) once the current stream's total bytes have all been borrowed.
    result_t<WriteSlot> borrow() noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        WriteSlot out{};
        error::error_t err = error::error_t::OK;
        {
            runtime::MutexGuard lock{_mutex};
            if (tryBorrowLocked(out, err)) {
                return (err == error::error_t::OK) ? result_t<WriteSlot>{std::move(out)} : make_unexpected(err);
            }
            if (_timeout_ms == 0u) {
                return make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            ++_producer_waiters;
        }

        // Slow path: serialize _writable.wait() across concurrent producers via
        // _borrow_mutex so runtime::Event preserves its single-waiter contract.
        // _producer_waiters remains > 0 until the final _mutex check completes,
        // closing any race window against reset().
        const uint32_t start = runtime::millis();
        uint32_t left        = _timeout_ms;
        auto locked          = _borrow_mutex.lock(left);
        if (!locked.has_value()) {
            const error::error_t why = locked.error();
            {
                runtime::MutexGuard lock{_mutex};
                const bool ok = tryBorrowLocked(out, err);
                if (_producer_waiters > 0u) --_producer_waiters;
                if (ok) {
                    return (err == error::error_t::OK) ? result_t<WriteSlot>{std::move(out)} : make_unexpected(err);
                }
            }
            return make_unexpected(why);
        }

        bool expired       = false;
        error::error_t why = error::error_t::TIMEOUT_ERROR;
        bool done          = false;
        for (;;) {
            const uint32_t elapsed = runtime::millis() - start;
            left                   = (elapsed < _timeout_ms) ? _timeout_ms - elapsed : 0u;
            {
                runtime::MutexGuard lock{_mutex};
                if (tryBorrowLocked(out, err)) {
                    if (_producer_waiters > 0u) --_producer_waiters;
                    done = true;
                    break;
                }
                if (expired || left == 0u) {
                    if (_producer_waiters > 0u) --_producer_waiters;
                    break;
                }
            }
            auto woke = _writable.wait(left);
            if (!woke.has_value()) {
                expired = true;
                why     = woke.error();
            }
        }
        (void)_borrow_mutex.unlock();
        if (!done) {
            return make_unexpected(why);
        }
        if (err != error::error_t::OK) {
            return make_unexpected(err);
        }
        // GCC 7 does not move a local into the converting constructor of result_t.
        return result_t<WriteSlot>{std::move(out)};
    }

    /// Abort all active/pending streams and wake all waiting producers/consumer.
    void abort() noexcept
    {
        bool wake_r = false;
        bool wake_w = false;
        {
            runtime::MutexGuard lock{_mutex};
            _aborted = true;
            wake_r   = (_consumer_waiters > 0u);
            wake_w   = (_producer_waiters > 0u);
        }
        if (wake_r) _readable.notify();
        if (wake_w) _writable.notify();
    }

    /// Reset after failure/abort once all WriteSlots, DMA leases, active
    /// consumer transfers, and waiting tasks have exited the FIFO.
    /// Attempts once to reallocate any block lost to detachDmaLease().
    result_t<void> reset() noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        runtime::MutexGuard lock{_mutex};
        if (_writing_count != 0u || _active_leases != 0u || _producer_waiters != 0u || _consumer_waiters != 0u ||
            _consumer_busy) {
            return make_unexpected(error::error_t::BUSY);
        }
        if (!_aborted && !_cut && !_detached) {
            return make_unexpected(error::error_t::INVALID_STATE);
        }
        for (size_t i = 0u; i < _block_count; ++i) {
            if (_blocks[i] == nullptr) {
                auto* p = static_cast<uint8_t*>(_allocator->allocate(_block_bytes, memory::usage_t::PersistentDma));
                if (p == nullptr) {
                    return make_unexpected(error::error_t::OUT_OF_RESOURCE);
                }
                _blocks[i]       = p;
                _block_in_dma[i] = false;
            }
        }
        _free_top = 0u;
        for (size_t i = 0u; i < _block_count; ++i) {
            _free_stack[_free_top++] = static_cast<uint8_t>(i);
            _block_in_dma[i]         = false;
        }
        for (QueueEntry& e : _queue) {
            e = QueueEntry{};
        }
        _q_head         = 0u;
        _q_tail         = 0u;
        _prod_index     = 0u;
        _prod_left      = 0u;
        _stream_head    = 0u;
        _stream_count   = 0u;
        _cons_active    = false;
        _cons_gen       = 0u;
        _cons_left      = 0u;
        _aborted        = false;
        _cut            = false;
        _detached       = false;
        _lease_wait_err = error::error_t::OK;
        return {};
    }

private:
    enum class SlotState : uint8_t { Empty, Writing, Ready };

    struct QueueEntry {
        uint8_t block_idx = 0u;
        uint32_t gen      = 0u;
        size_t size       = 0u;
        size_t cursor     = 0u;
        size_t leased     = 0u;
        uint32_t leases   = 0u;
        SlotState state   = SlotState::Empty;
    };

    struct StreamGen {
        uint32_t gen = 0u;
        size_t total = 0u;
    };

    // Must be called with _mutex held.
    bool tryBorrowLocked(WriteSlot& out, error::error_t& err) noexcept
    {
        if (_aborted || _cut || _detached) {
            err = error::error_t::CLOSED;
            return true;
        }
        if (_prod_left == 0u) {
            err = error::error_t::OK;
            return true;
        }
        if (_free_top == 0u || (_q_tail - _q_head) >= kQueueCap) {
            return false;
        }
        const uint8_t b_idx  = _free_stack[--_free_top];
        const size_t step    = (_prod_block_bytes != 0u) ? _prod_block_bytes : _block_bytes;
        const size_t len     = std::min(step, _prod_left);
        const uint32_t q_pos = _q_tail++;
        const uint32_t idx   = _prod_index++;
        _prod_left -= len;
        ++_writing_count;

        QueueEntry& e = _queue[q_pos & (kQueueCap - 1u)];
        e             = QueueEntry{};
        e.block_idx   = b_idx;
        e.gen         = _prod_gen;
        e.size        = len;
        e.state       = SlotState::Writing;

        out = WriteSlot{this, _blocks[b_idx], len, idx, q_pos};
        err = error::error_t::OK;
        return true;
    }

    template <typename Ready, typename OnFail>
    result_t<void> waitConsumerWithHook(Ready ready, OnFail on_fail) noexcept
    {
        const uint32_t start = runtime::millis();
        uint32_t left        = _timeout_ms;
        bool expired         = false;
        bool registered      = false;
        error::error_t why   = error::error_t::TIMEOUT_ERROR;
        for (;;) {
            {
                runtime::MutexGuard lock{_mutex};
                if (ready()) {
                    if (registered && _consumer_waiters > 0u) --_consumer_waiters;
                    return {};
                }
                if (expired || left == 0u) {
                    on_fail(why);
                    if (registered && _consumer_waiters > 0u) --_consumer_waiters;
                    return make_unexpected(why);
                }
                if (!registered) {
                    ++_consumer_waiters;
                    registered = true;
                }
            }
            auto woke = _readable.wait(left);
            if (!woke.has_value()) {
                expired = true;
                why     = woke.error();
                continue;
            }
            const uint32_t elapsed = runtime::millis() - start;
            left                   = (elapsed < _timeout_ms) ? _timeout_ms - elapsed : 0u;
        }
    }

    template <typename Ready>
    result_t<void> waitConsumer(Ready ready) noexcept
    {
        return waitConsumerWithHook(ready, [](error::error_t) {});
    }

    result_t<void> commitSlot(uint32_t q_pos) noexcept
    {
        bool wake_r        = false;
        bool wake_w        = false;
        error::error_t err = error::error_t::OK;
        {
            runtime::MutexGuard lock{_mutex};
            if (_writing_count > 0u) --_writing_count;
            QueueEntry& e = _queue[q_pos & (kQueueCap - 1u)];
            if (_aborted || _cut || _detached) {
                if (e.state == SlotState::Writing) {
                    e.state = SlotState::Empty;
                    if (_blocks[e.block_idx] != nullptr) {
                        _free_stack[_free_top++] = e.block_idx;
                    }
                }
                err    = error::error_t::CLOSED;
                wake_r = (_consumer_waiters > 0u);
                wake_w = (_producer_waiters > 0u);
            } else {
                e.state = SlotState::Ready;
                wake_r  = (_consumer_waiters > 0u);
            }
        }
        if (wake_r) _readable.notify();
        if (wake_w) _writable.notify();
        if (err != error::error_t::OK) {
            return make_unexpected(err);
        }
        return {};
    }

    void cutUncommitted(uint32_t q_pos) noexcept
    {
        bool wake_r = false;
        bool wake_w = false;
        {
            runtime::MutexGuard lock{_mutex};
            if (_writing_count > 0u) --_writing_count;
            QueueEntry& e = _queue[q_pos & (kQueueCap - 1u)];
            if (e.state == SlotState::Writing) {
                e.state = SlotState::Empty;
                if (_blocks[e.block_idx] != nullptr) {
                    _free_stack[_free_top++] = e.block_idx;
                }
            }
            _cut   = true;
            wake_r = (_consumer_waiters > 0u);
            wake_w = (_producer_waiters > 0u);
        }
        if (wake_r) _readable.notify();
        if (wake_w) _writable.notify();
    }

    // Must be called with _mutex held. Loads the first queued generation only
    // when no generation has been activated yet. Once a generation finishes
    // (_cons_active && _cons_left == 0), switching to the next generation
    // requires an explicit prepareConsumerStream() call so eof() stays sticky.
    bool ensureInitialConsumerGenLocked() noexcept
    {
        if (_cons_active) {
            return true;
        }
        if (_stream_count == 0u) {
            return false;
        }
        const StreamGen sg = _streams[_stream_head];
        _stream_head       = (_stream_head + 1u) % kMaxPendingStreams;
        --_stream_count;
        _cons_active = true;
        _cons_gen    = sg.gen;
        _cons_left   = sg.total;
        return true;
    }

    void setReaderNonBlocking(bool enable) noexcept
    {
        runtime::MutexGuard lock{_mutex};
        _non_blocking_reader = enable;
    }

    bool readerAwaitsRefill() const noexcept
    {
        runtime::MutexGuard lock{_mutex};
        return _non_blocking_reader && !_aborted && !_cut && !_detached;
    }

    result_t<bool> tryPrepareReadyConsumerStream(size_t expected_total) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        runtime::MutexGuard lock{_mutex};
        if (_detached) {
            return make_unexpected(error::error_t::INVALID_STATE);
        }
        if (_aborted) {
            return make_unexpected(error::error_t::CLOSED);
        }
        if (_cut) {
            return make_unexpected(error::error_t::BUFFER_UNDERFLOW);
        }
        if (_consumer_busy) {
            return make_unexpected(error::error_t::BUSY);
        }
        if (_cons_active && _cons_left > 0u) {
            if (_cons_left != expected_total) {
                return make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            if (_q_head == _q_tail) {
                return false;
            }
            const QueueEntry& e = _queue[_q_head & (kQueueCap - 1u)];
            if (e.gen != _cons_gen || e.state != SlotState::Ready) {
                return false;
            }
            _consumer_busy  = true;
            _lease_wait_err = error::error_t::OK;
            return true;
        }
        if (_stream_count == 0u || _q_head == _q_tail) {
            return false;
        }
        const StreamGen sg = _streams[_stream_head];
        if (sg.total != expected_total) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        const QueueEntry& e = _queue[_q_head & (kQueueCap - 1u)];
        if (e.gen != sg.gen || e.state != SlotState::Ready) {
            return false;
        }
        _stream_head = (_stream_head + 1u) % kMaxPendingStreams;
        --_stream_count;
        _cons_active    = true;
        _cons_gen       = sg.gen;
        _cons_left      = sg.total;
        _consumer_busy  = true;
        _lease_wait_err = error::error_t::OK;
        return true;
    }

    result_t<void> prepareConsumerStream(size_t expected_total) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        error::error_t err = error::error_t::OK;
        auto waited        = waitConsumer([&] {
            if (_detached) {
                err = error::error_t::INVALID_STATE;
                return true;
            }
            if (_aborted) {
                err = error::error_t::CLOSED;
                return true;
            }
            if (_cut) {
                err = error::error_t::BUFFER_UNDERFLOW;
                return true;
            }
            if (_consumer_busy) {
                err = error::error_t::BUSY;
                return true;
            }
            if (_cons_active && _cons_left > 0u) {
                if (_cons_left != expected_total) {
                    err = error::error_t::INVALID_ARGUMENT;
                    return true;
                }
                _consumer_busy  = true;
                _lease_wait_err = error::error_t::OK;
                err             = error::error_t::OK;
                return true;
            }
            if (_stream_count == 0u) {
                return false;
            }
            const StreamGen sg = _streams[_stream_head];
            if (sg.total != expected_total) {
                err = error::error_t::INVALID_ARGUMENT;
                return true;
            }
            _stream_head = (_stream_head + 1u) % kMaxPendingStreams;
            --_stream_count;
            _cons_active    = true;
            _cons_gen       = sg.gen;
            _cons_left      = sg.total;
            _consumer_busy  = true;
            _lease_wait_err = error::error_t::OK;
            err             = error::error_t::OK;
            return true;
        });
        if (!waited.has_value()) {
            return make_unexpected(waited.error());
        }
        if (err != error::error_t::OK) {
            return make_unexpected(err);
        }
        return {};
    }

    void finishConsumerStream() noexcept
    {
        runtime::MutexGuard lock{_mutex};
        _consumer_busy = false;
    }

    // Must be called with _mutex held. Finds the oldest entry in the current
    // consumer generation that has unleased bytes ready to lend.
    QueueEntry* nextLendableLocked() noexcept
    {
        if (!ensureInitialConsumerGenLocked() || _cons_left == 0u) {
            return nullptr;
        }
        for (uint32_t p = _q_head; p != _q_tail; ++p) {
            QueueEntry& e = _queue[p & (kQueueCap - 1u)];
            if (e.gen != _cons_gen) {
                return nullptr;
            }
            if (e.state != SlotState::Ready) {
                return nullptr;  // strict borrow() order
            }
            if (e.cursor + e.leased < e.size) {
                return &e;
            }
        }
        return nullptr;
    }

    detail::DmaLease acquireDmaLease(size_t max_len) noexcept
    {
        if (!_valid || max_len == 0u) {
            return {};
        }

        detail::DmaLease out{};
        auto tryGrab = [&]() -> bool {
            if (_detached || _aborted || _cut) {
                return true;
            }
            QueueEntry* e = nextLendableLocked();
            if (e != nullptr) {
                const size_t avail = e->size - (e->cursor + e->leased);
                size_t in_flight   = 0u;
                for (uint32_t p = _q_head; p != _q_tail; ++p) {
                    const QueueEntry& q = _queue[p & (kQueueCap - 1u)];
                    if (q.gen != _cons_gen) break;
                    in_flight += q.leased;
                }
                const size_t gen_rem = (_cons_left > in_flight) ? (_cons_left - in_flight) : 0u;
                const size_t len     = std::min({max_len, avail, gen_rem});
                if (len == 0u) {
                    return true;
                }
                const uint8_t* ptr = _blocks[e->block_idx] + e->cursor + e->leased;
                e->leased += len;
                ++e->leases;
                ++_active_leases;
                _block_in_dma[e->block_idx] = true;
                _lease_wait_err             = error::error_t::OK;
                out                         = detail::DmaLease{ptr, len};
                return true;
            }
            if (_cons_active && _cons_left == 0u) {
                return true;
            }
            // If any lease is already in flight, return empty immediately so the
            // SPI backend collects the completed slot instead of deadlocking.
            if (_active_leases > 0u || _non_blocking_reader) {
                return true;
            }
            return false;
        };

        auto waited = waitConsumerWithHook(tryGrab, [&](error::error_t why) { _lease_wait_err = why; });
        if (!waited.has_value()) {
            return {};
        }
        return out;
    }

    void releaseDmaLease(detail::DmaLease lease, bool committed) noexcept
    {
        if (lease.ptr == nullptr || lease.len == 0u) {
            return;
        }
        bool wake_w = false;
        {
            runtime::MutexGuard lock{_mutex};
            if (_active_leases > 0u) --_active_leases;
            if (committed) {
                // Committed leases return oldest-first.
                for (uint32_t p = _q_head; p != _q_tail; ++p) {
                    QueueEntry& e = _queue[p & (kQueueCap - 1u)];
                    if (e.leases > 0u && _blocks[e.block_idx] != nullptr && lease.ptr >= _blocks[e.block_idx] &&
                        lease.ptr < _blocks[e.block_idx] + _block_bytes) {
                        e.cursor += lease.len;
                        e.leased -= lease.len;
                        --e.leases;
                        _cons_left = (_cons_left >= lease.len) ? (_cons_left - lease.len) : 0u;
                        if (e.leases == 0u) {
                            _block_in_dma[e.block_idx] = false;
                        }
                        break;
                    }
                }
                wake_w = retireCompletedHeadLocked();
            } else {
                // Uncommitted leases return newest-first.
                for (uint32_t p = _q_tail; p != _q_head;) {
                    --p;
                    QueueEntry& e = _queue[p & (kQueueCap - 1u)];
                    if (e.leases > 0u && _blocks[e.block_idx] != nullptr && lease.ptr >= _blocks[e.block_idx] &&
                        lease.ptr < _blocks[e.block_idx] + _block_bytes) {
                        e.leased -= lease.len;
                        --e.leases;
                        if (e.leases == 0u) {
                            _block_in_dma[e.block_idx] = false;
                        }
                        break;
                    }
                }
            }
        }
        if (wake_w) _writable.notify();
    }

    detail::DetachedDmaStorage detachDmaLease(detail::DmaLease lease) noexcept
    {
        if (lease.ptr == nullptr || lease.len == 0u) {
            return {};
        }
        detail::DetachedDmaStorage storage{};
        bool wake_w = false;
        bool wake_r = false;
        {
            runtime::MutexGuard lock{_mutex};
            _detached = true;
            if (_active_leases > 0u) --_active_leases;
            // Called newest lease first after a failed transfer.
            for (uint32_t p = _q_tail; p != _q_head;) {
                --p;
                QueueEntry& e = _queue[p & (kQueueCap - 1u)];
                if (e.leases > 0u && _blocks[e.block_idx] != nullptr && lease.ptr >= _blocks[e.block_idx] &&
                    lease.ptr < _blocks[e.block_idx] + _block_bytes) {
                    e.leased -= lease.len;
                    --e.leases;
                    uint8_t* ptr               = _blocks[e.block_idx];
                    _blocks[e.block_idx]       = nullptr;
                    _block_in_dma[e.block_idx] = false;
                    storage                    = detail::DetachedDmaStorage{ptr, _allocator->share()};
                    break;
                }
            }
            wake_w = (_producer_waiters > 0u);
            wake_r = (_consumer_waiters > 0u);
        }
        if (wake_w) _writable.notify();
        if (wake_r) _readable.notify();
        return storage;
    }

    result_t<ConstDataSpan> peek(size_t max_len) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        ConstDataSpan span{};
        error::error_t err = error::error_t::OK;

        auto waited = waitConsumer([&] {
            if (_detached) {
                err = error::error_t::INVALID_STATE;
                return true;
            }
            if (_aborted) {
                err = error::error_t::CLOSED;
                return true;
            }
            if (_cut) {
                err = error::error_t::BUFFER_UNDERFLOW;
                return true;
            }
            if (_lease_wait_err != error::error_t::OK) {
                err             = _lease_wait_err;
                _lease_wait_err = error::error_t::OK;
                return true;
            }
            if (!ensureInitialConsumerGenLocked()) {
                if (_non_blocking_reader) {
                    span = ConstDataSpan{};
                    return true;
                }
                return false;
            }
            if (_cons_left == 0u) {
                span = ConstDataSpan{};
                return true;
            }
            if (_active_leases > 0u) {
                // Do not peek while a DMA lease is active on the front.
                span = ConstDataSpan{};
                return true;
            }
            if (_q_head == _q_tail) {
                if (_non_blocking_reader) {
                    span = ConstDataSpan{};
                    return true;
                }
                return false;
            }
            QueueEntry& e = _queue[_q_head & (kQueueCap - 1u)];
            if (e.gen != _cons_gen || e.state != SlotState::Ready) {
                if (_non_blocking_reader) {
                    span = ConstDataSpan{};
                    return true;
                }
                return false;
            }
            const size_t avail = std::min({max_len, e.size - e.cursor, _cons_left});
            span               = ConstDataSpan{_blocks[e.block_idx] + e.cursor, avail};
            return true;
        });

        if (!waited.has_value()) {
            return make_unexpected(waited.error());
        }
        if (err != error::error_t::OK) {
            return make_unexpected(err);
        }
        return span;
    }

    result_t<void> advance(size_t n) noexcept
    {
        if (!_valid) {
            return make_unexpected(_init_error);
        }
        bool wake_w = false;
        {
            runtime::MutexGuard lock{_mutex};
            if (_detached) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            if (_aborted) {
                return make_unexpected(error::error_t::CLOSED);
            }
            if (_cut) {
                return make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            if (_active_leases > 0u) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            if (n == 0u) {
                return {};
            }
            if (!ensureInitialConsumerGenLocked() || n > _cons_left) {
                return make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            // Verify contiguous Ready bytes across head entries before mutating.
            size_t ready_total = 0u;
            for (uint32_t p = _q_head; p != _q_tail && ready_total < n; ++p) {
                const QueueEntry& e = _queue[p & (kQueueCap - 1u)];
                if (e.gen != _cons_gen || e.state != SlotState::Ready) {
                    break;
                }
                ready_total += (e.size - e.cursor);
            }
            if (n > ready_total) {
                return make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            size_t rem = n;
            for (uint32_t p = _q_head; p != _q_tail && rem > 0u; ++p) {
                QueueEntry& e      = _queue[p & (kQueueCap - 1u)];
                const size_t avail = e.size - e.cursor;
                const size_t take  = std::min(rem, avail);
                e.cursor += take;
                rem -= take;
            }
            _cons_left -= n;
            wake_w = retireCompletedHeadLocked();
        }
        if (wake_w) _writable.notify();
        return {};
    }

    bool consumerEof() const noexcept
    {
        runtime::MutexGuard lock{_mutex};
        return _valid && !_detached && !_aborted && !_cut && _cons_active && _cons_left == 0u;
    }

    // Must be called with _mutex held. Retires fully consumed head entries
    // back to the free block stack.
    bool retireCompletedHeadLocked() noexcept
    {
        bool freed = false;
        while (_q_head != _q_tail) {
            QueueEntry& e = _queue[_q_head & (kQueueCap - 1u)];
            if (e.state == SlotState::Ready && e.cursor >= e.size && e.leases == 0u) {
                const uint8_t b_idx = e.block_idx;
                e                   = QueueEntry{};
                ++_q_head;
                if (_blocks[b_idx] != nullptr) {
                    _free_stack[_free_top++] = b_idx;
                    freed                    = true;
                }
            } else {
                break;
            }
        }
        return freed && (_producer_waiters > 0u);
    }

    memory::Allocator* const _allocator;
    size_t _block_count      = 0u;
    size_t _block_bytes      = 0u;
    size_t _prod_block_bytes = 0u;
    const uint32_t _timeout_ms;
    error::error_t _init_error = error::error_t::OK;
    bool _valid                = false;
    Reader _reader;

    mutable runtime::Mutex _mutex;
    runtime::Mutex _borrow_mutex;
    uint8_t* _blocks[kMaxBlocks]    = {};
    bool _block_in_dma[kMaxBlocks]  = {};
    uint8_t _free_stack[kMaxBlocks] = {};
    size_t _free_top                = 0u;

    QueueEntry _queue[kQueueCap]{};
    uint32_t _q_head        = 0u;
    uint32_t _q_tail        = 0u;
    uint32_t _writing_count = 0u;

    uint32_t _prod_gen   = 0u;
    uint32_t _prod_index = 0u;
    size_t _prod_left    = 0u;

    StreamGen _streams[kMaxPendingStreams]{};
    size_t _stream_head  = 0u;
    size_t _stream_count = 0u;

    bool _cons_active       = false;
    bool _consumer_busy     = false;
    uint32_t _cons_gen      = 0u;
    size_t _cons_left       = 0u;
    uint32_t _active_leases = 0u;

    bool _aborted                  = false;
    bool _cut                      = false;
    bool _detached                 = false;
    bool _non_blocking_reader      = false;
    error::error_t _lease_wait_err = error::error_t::OK;

    uint32_t _producer_waiters = 0u;
    uint32_t _consumer_waiters = 0u;
    runtime::Event _readable;
    runtime::Event _writable;
};

}  // namespace lhal::v2::data

#endif  // LHAL_DATA_BLOCK_FIFO_HPP_
