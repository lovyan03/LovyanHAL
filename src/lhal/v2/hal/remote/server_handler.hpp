// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_HANDLER_HPP_
#define LHAL_REMOTE_SERVER_HANDLER_HPP_

#include "../gpio/group.hpp"
#include "server_adapter.hpp"
#include "server_bus_pool.hpp"
#include "server_worker.hpp"
#include "bus_capabilities_wire.hpp"
#include <memory>

namespace lhal::v2::remote {

// Call resetConnection() while the MuxFrameDecoder is still alive before
// destroying or moving a handler that holds pending requests (otherwise a
// surviving decoder must be cleared via releaseAll()).
struct RemoteServerHandler {
    static constexpr size_t kMaxGpioSubscriptions     = 64;
    static constexpr size_t kMaxGpioSubscriptionPorts = 32;
    // Requests held back while the encoder output has no block left for
    // their reply (see PendingIncomingRequest).
    static constexpr size_t kMaxPendingIncoming = 4;

    RemoteServerHandler() = default;
    ~RemoteServerHandler()
    {
        // Teardown cannot assume the borrowed decoder is still alive.
        _held_mask_dec = nullptr;
        stopWorkers();
    }
    RemoteServerHandler(const RemoteServerHandler&)            = delete;
    RemoteServerHandler& operator=(const RemoteServerHandler&) = delete;
    RemoteServerHandler(RemoteServerHandler&& other) noexcept
    {
        *this = std::move(other);
    }
    RemoteServerHandler& operator=(RemoteServerHandler&& other) noexcept
    {
        if (this == &other) {
            return *this;
        }
        // Always stop both worker pools before mutating fields so no worker
        // thread can dereference a moved-from or partially overwritten handler.
        // A held request belongs to the connection it arrived on, and
        // stopWorkers() drops its active seq: it is discarded there on both
        // sides, so neither handler replies to a peer it no longer tracks.
        // Nothing is running during a move; drop the markers first so the
        // discard does not keep a front entry for a run that is not there.
        _pending_incoming_running       = false;
        _running_request                = false;
        _held_mask_dec                  = nullptr;
        other._pending_incoming_running = false;
        other._running_request          = false;
        other._held_mask_dec            = nullptr;
        stopWorkers();
        other.stopWorkers();
        server                     = other.server;
        pool                       = other.pool;
        hello_flags                = other.hello_flags;
        gpio                       = other.gpio;
        gpio_group                 = other.gpio_group;
        static_spi_acc             = other.static_spi_acc;
        static_spi_bus_id          = other.static_spi_bus_id;
        worker_count               = other.worker_count;
        max_inflight               = other.max_inflight;
        advertise_liveness         = other.advertise_liveness;
        gpio_snapshot_count        = other.gpio_snapshot_count;
        gpio_event_seq             = other.gpio_event_seq;
        _epoch                     = other._epoch;
        _active_seq_lo             = other._active_seq_lo;
        _active_seq_hi             = other._active_seq_hi;
        _pending_reset_after_epoch = false;
        for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
            gpio_subscriptions[i] = other.gpio_subscriptions[i];
            gpio_monitor_masks[i] = other.gpio_monitor_masks[i];
        }
        for (size_t i = 0; i < kMaxGpioSubscriptions; ++i) {
            gpio_snapshot_pins[i]   = other.gpio_snapshot_pins[i];
            gpio_snapshot_levels[i] = other.gpio_snapshot_levels[i];
        }
        return *this;
    }

    Server* server                      = nullptr;
    ServerBusPool* pool                 = nullptr;
    uint8_t hello_flags                 = 0x00;
    gpio::IGPIO* gpio                   = nullptr;
    gpio::GPIOGroup* gpio_group         = nullptr;
    spi::MasterAccessor* static_spi_acc = nullptr;
    uint8_t static_spi_bus_id           = 0;
    // Number of async execution workers (0 = synchronous single-thread fallback).
    uint8_t worker_count = 0;
    uint8_t max_inflight = 1;
    // Advertise the liveness TLV even when worker_count == 0 (for host tests).
    bool advertise_liveness = false;

    struct GpioSubscription {
        types::gpio_slot_t slot  = 0;
        uint8_t port_index       = 0;
        uint32_t subscribed_mask = 0;
        uint32_t last_value      = 0;
        bool used                = false;
    };

    struct GpioMonitorMask {
        types::gpio_slot_t slot = 0;
        uint8_t port_index      = 0;
        uint32_t mask           = 0;
        bool used               = false;
    };

    struct GpioPinRef {
        types::gpio_number_t pin       = -1;
        types::gpio_slot_t slot        = 0;
        types::gpio_local_pin_t local  = 0;
        uint8_t port_index             = 0;
        uint32_t bit_mask              = 0;
        gpio::GPIOGroup::PortAccess pa = {};
    };

    struct PendingGpioBit {
        types::gpio_slot_t slot = 0;
        uint8_t port_index      = 0;
        uint32_t bit_mask       = 0;
    };

    // A Request or HelloReq that arrived while the encoder output was
    // full. Running it then would execute the script and lose its reply,
    // so it waits here, in arrival order, until poll() sees a free block.
    struct PendingIncomingRequest {
        frame::Kind kind           = frame::Kind::Request;
        uint8_t seq                = 0;
        size_t payload_len         = 0;
        uint64_t received_us       = 0;
        data::MuxFrameDecoder* dec = nullptr;
        // Streams this request will create and feed from Data frames.
        uint16_t stream_tx_mask = 0;
        uint8_t payload[frame::kMaxPayload];
    };

    GpioSubscription gpio_subscriptions[kMaxGpioSubscriptionPorts] = {};
    GpioMonitorMask gpio_monitor_masks[kMaxGpioSubscriptionPorts]  = {};
    types::gpio_number_t gpio_snapshot_pins[kMaxGpioSubscriptions] = {};
    bool gpio_snapshot_levels[kMaxGpioSubscriptions]               = {};
    size_t gpio_snapshot_count                                     = 0;
    uint8_t gpio_event_seq                                         = 0;

    static result_t<void> handler(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                  data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec);
    static result_t<void> gpioSubscribe(void* ctx, bool subscribe, const types::gpio_number_t* pins, size_t count);
    static result_t<void> gpioModeSet(void* ctx, types::gpio_number_t pin, types::gpio_mode_t mode);
    static void gpioPinsClaimed(void* ctx, const types::gpio_number_t* pins, size_t count);
    static result_t<void> poll(void* ctx, data::MuxFrameEncoder& enc);
    result_t<void> resetConnection();
    result_t<void> startWorkers(uint8_t count, uint8_t inflight = 1, uint32_t stack_bytes = 8192);
    void stopWorkers();
    bool workersRunning() const
    {
        return _workers != nullptr && _workers->running();
    }

    uint32_t epoch() const
    {
        return _epoch;
    }
    size_t pendingIncomingCount() const
    {
        return _pending_incoming_count;
    }
    void registerActiveSeq(uint8_t seq)
    {
        const uint8_t id = seq & 0x7Fu;
        if (id < 64) {
            _active_seq_lo |= (uint64_t{1} << id);
        } else {
            _active_seq_hi |= (uint64_t{1} << (id - 64));
        }
    }
    void unregisterActiveSeq(uint8_t seq)
    {
        const uint8_t id   = seq & 0x7Fu;
        const size_t start = _pending_incoming_running ? 1u : 0u;
        for (size_t i = start; i < _pending_incoming_count; ++i) {
            const auto& held = _pending_incoming[(_pending_incoming_head + i) % kMaxPendingIncoming];
            if (held.kind == frame::Kind::Request && (held.seq & 0x80) == 0 && (held.seq & 0x7Fu) == id) {
                return;
            }
        }
        if (id < 64) {
            _active_seq_lo &= ~(uint64_t{1} << id);
        } else {
            _active_seq_hi &= ~(uint64_t{1} << (id - 64));
        }
    }
    void clearActiveSeqs()
    {
        _active_seq_lo = 0;
        _active_seq_hi = 0;
    }
    size_t encodeActiveSeqs(uint8_t* out, size_t cap) const
    {
        size_t n = 0;
        for (uint8_t id = 0; id < 128 && n < cap; ++id) {
            const bool set = id < 64 ? ((_active_seq_lo & (uint64_t{1} << id)) != 0)
                                     : ((_active_seq_hi & (uint64_t{1} << (id - 64))) != 0);
            if (set) {
                out[n++] = id;
            }
        }
        return n;
    }

private:
    static void executeWorkThunk(void* ctx, uint8_t worker_idx, const RemoteServerWorkerPool::WorkItem& work,
                                 RemoteServerWorkerPool::DoneItem& done);
    result_t<void> drainWorkerCompletions(data::MuxFrameEncoder& enc);
    result_t<void> lockWireExclusive();
    bool workerWorkOutstanding() const;
    // Runs a Hello reset that was deferred while old-epoch worker work was
    // outstanding. Must run before any new-session request is accepted so
    // the reset can never release resources the new session created.
    result_t<void> applyPendingReset();
    // resetConnection() without dropping held requests: a Hello reset runs
    // while requests of the session it opens may already be waiting.
    result_t<void> resetSession();
    // Runs one Request. Returns false, with nothing executed, when it has
    // to wait for a free output block; received_us is the arrival time, so
    // the time spent waiting counts against the request's wait budget.
    result_t<bool> runRequest(uint8_t seq, data::ConstDataSpan payload, uint64_t received_us,
                              data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec);
    result_t<void> pushPendingIncoming(frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, uint64_t received_us,
                                       data::MuxFrameDecoder& dec);
    void popPendingIncoming();
    void clearPendingIncoming();
    void registerPendingIncomingSeqs();
    // Tells the decoder which streams held requests are about to create,
    // so the Data sent right behind such a request is not dropped as stale.
    void syncHeldStreamMask();
    static uint16_t streamTxMask(data::ConstDataSpan request_payload);
    // A Hello that has ended the old session but has not run yet. It sits
    // behind the front entry while that entry is still being run.
    bool helloPending() const
    {
        const size_t at = _pending_incoming_running ? 1u : 0u;
        return _pending_incoming_count > at &&
               _pending_incoming[(_pending_incoming_head + at) % kMaxPendingIncoming].kind == frame::Kind::HelloReq;
    }
    result_t<void> drainPendingIncoming(data::MuxFrameEncoder& enc);

    uint32_t _epoch                 = 1;
    uint64_t _active_seq_lo         = 0;
    uint64_t _active_seq_hi         = 0;
    bool _pending_reset_after_epoch = false;
    // Ring of held requests; only the wire task (handler / poll /
    // resetConnection) touches it, never a worker.
    PendingIncomingRequest _pending_incoming[kMaxPendingIncoming];
    size_t _pending_incoming_head  = 0;
    size_t _pending_incoming_count = 0;
    // The front entry is being run by drainPendingIncoming().
    bool _pending_incoming_running = false;
    // A script is inside processScript(), from either entry point. A wire
    // service driven from inside a bus transfer can call back into
    // handler() and poll() while this is set.
    bool _running_request = false;
    // Decoder that currently carries a non-zero held stream mask.
    data::MuxFrameDecoder* _held_mask_dec = nullptr;
    std::unique_ptr<RemoteServerWorkerPool> _workers;
    result_t<void> handleHello(uint8_t seq, data::MuxFrameEncoder& enc);
    void clearGpioSubscriptions();
    void clearGpioMonitorMasks();
    void clearGpioSnapshot();
    result_t<void> appendGpioSnapshot(types::gpio_number_t pin, bool level);
    result_t<void> writeGpioSnapshotEvent(data::MuxFrameEncoder& enc);
    result_t<void> writeGpioSnapshotThenResponse(data::MuxFrameEncoder& enc, uint8_t seq, data::ConstDataSpan response);
    bool resolveGpioPin(types::gpio_number_t pin, GpioPinRef& ref);
    bool decodeGpioPin(types::gpio_number_t pin, types::gpio_slot_t& slot, uint8_t& port_index,
                       uint32_t& bit_mask) const;
    GpioSubscription* findGpioSubscription(types::gpio_slot_t slot, uint8_t port_index);
    GpioSubscription* firstFreeGpioSubscription();
    GpioMonitorMask* findGpioMonitorMask(types::gpio_slot_t slot, uint8_t port_index);
    GpioMonitorMask* firstFreeGpioMonitorMask();
    size_t freeGpioSubscriptionCount() const;
    size_t freeGpioSubscriptionPortCount() const;
    size_t subscribedGpioBitCount() const;
    void removeGpioSubscription(types::gpio_number_t pin);
    static bool hasPendingGpioBit(const PendingGpioBit* bits, size_t count, types::gpio_slot_t slot, uint8_t port_index,
                                  uint32_t bit_mask);
    static bool hasPendingGpioPort(const PendingGpioBit* bits, size_t count, types::gpio_slot_t slot,
                                   uint8_t port_index);
    static size_t countBits(uint32_t value);
    static result_t<void> writeError(data::MuxFrameEncoder& enc, uint8_t seq, error::error_t code);
};

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_HANDLER_HPP_
