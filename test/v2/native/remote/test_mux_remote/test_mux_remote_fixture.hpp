// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_MUX_REMOTE_FIXTURE_HPP_
#define LHAL_TEST_MUX_REMOTE_FIXTURE_HPP_

#include "support/transfer_result_assert.hpp"
// Native gtest for RemoteSession / RemoteServerAdapter (new frame-based API).

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL_remote.hpp>
#include <lhal/v2/variants/frameworks/remote/backend.hpp>
#include <lhal/v2/variants/frameworks/remote/detail_helpers.hpp>
#include <lhal/v2/hal/remote/server_handler.hpp>
#include <lhal/v2/hal/remote/runner_access.hpp>
#include <lhal/v2/hal/remote/server_bus_pool.hpp>

#include <array>
#include <deque>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

namespace test_mux_remote {

using namespace lhal::v2;
namespace mem = memory;

inline size_t pumpValue(data::MuxFrameEncoder& enc)
{
    auto r = enc.pump();
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameEncoder::pump failed: " << error::toString(r.error());
        return 0;
    }
    return r.value();
}

inline size_t pumpValue(data::MuxFrameDecoder& dec, data::Source& src)
{
    auto r = dec.pump(src);
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameDecoder::pump failed: " << error::toString(r.error());
        return 0;
    }
    return r.value();
}

inline result_t<bus::TransferTotals> transferI2cThroughAccessor(i2c::MasterAccessor& accessor,
                                                                const i2c::TransferDesc& desc, data::Source* src,
                                                                size_t tx_len, data::Sink* dst, size_t rx_len)
{
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        return lhal::v2::make_unexpected(begun.error());
    }
    auto transferred = accessor.transfer(desc, src, tx_len, dst, rx_len);
    (void)accessor.endAccess();
    return transferred;
}

inline result_t<bus::TransferTotals> transferI2cThroughAccessor(const i2c::BusHandle& bus,
                                                                const i2c::MasterAccessConfig& config,
                                                                const i2c::TransferDesc& desc, data::Source* src,
                                                                size_t tx_len, data::Sink* dst, size_t rx_len)
{
    i2c::MasterAccessor accessor{bus, config};
    return transferI2cThroughAccessor(accessor, desc, src, tx_len, dst, rx_len);
}

inline result_t<bus::TransferTotals> transferI2cThroughAccessor(i2c::IBus& bus, const i2c::MasterAccessConfig& config,
                                                                const i2c::TransferDesc& desc, data::Source* src,
                                                                size_t tx_len, data::Sink* dst, size_t rx_len)
{
    i2c::MasterAccessor accessor{bus, config};
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        return lhal::v2::make_unexpected(begun.error());
    }
    auto transferred = accessor.transfer(desc, src, tx_len, dst, rx_len);
    (void)accessor.endAccess();
    return transferred;
}

struct SessionPair {
    mem::Allocator& alloc = mem::defaultAllocator();
    uint8_t wire_ab_buf[4096], wire_ba_buf[4096];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};

    SessionPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }

    void pump()
    {
        pumpValue(enc_a);
        transfer(enc_a.output(), wire_ab.sink());
        pumpValue(dec_b, wire_ab.source());

        pumpValue(enc_b);
        transfer(enc_b.output(), wire_ba.sink());
        pumpValue(dec_a, wire_ba.source());
    }

    static void transfer(data::Source& src, data::Sink& dst)
    {
        while (!src.eof()) {
            auto p = src.peek(4096);
            if (!p.has_value() || p.value().size == 0) {
                break;
            }
            auto rsv = dst.reserve(p.value().size);
            if (!rsv.has_value() || rsv.value().size == 0) {
                break;
            }
            size_t n = rsv.value().size < p.value().size ? rsv.value().size : p.value().size;
            ::memcpy(rsv.value().data, p.value().data, n);
            (void)dst.commit(n);
            (void)src.advance(n);
        }
    }
};

class PortMaskRecordingPort : public gpio::IPort {
public:
    uint32_t value         = 0;
    size_t read_pin_calls  = 0;
    size_t read_port_calls = 0;

protected:
    void _writePinEncoded(uint32_t pin_mask, bool v) override
    {
        if (v) {
            value |= pin_mask;
        } else {
            value &= ~pin_mask;
        }
    }
    bool _readPinEncoded(uint32_t pin_mask) override
    {
        ++read_pin_calls;
        return (value & pin_mask) != 0;
    }
    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t, types::gpio_mode_t) override
    {
        return {};
    }
    uint32_t _readPortAll() override
    {
        ++read_port_calls;
        return value;
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t pin_mask) const override
    {
        for (uint8_t bit = 0; bit < 32; ++bit) {
            if ((pin_mask & (1u << bit)) != 0) {
                return bit;
            }
        }
        return 0;
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin) const override
    {
        return 1u << (pin & 31);
    }
};

struct PortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t) const override
    {
        return &port;
    }
    gpio::IPort* getPort(uint8_t) const override
    {
        return &port;
    }
    uint16_t getPinCount() const override
    {
        return 8;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }
    mutable PortMaskRecordingPort port;
};

struct TwoPortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t pin) const override
    {
        return &ports[pin >> 5];
    }
    gpio::IPort* getPort(uint8_t port) const override
    {
        return &ports[port];
    }
    uint16_t getPinCount() const override
    {
        return 40;
    }
    uint8_t getPortCount() const override
    {
        return 2;
    }
    mutable PortMaskRecordingPort ports[2];
};

struct ReorderedPortMaskGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t pin) const override
    {
        return &ports[pin == 0 ? 1 : 0];
    }
    gpio::IPort* getPort(uint8_t port) const override
    {
        return &ports[port];
    }
    uint16_t getPinCount() const override
    {
        return 2;
    }
    uint8_t getPortCount() const override
    {
        return 2;
    }
    mutable PortMaskRecordingPort ports[2];
};

struct GpioEventCapture {
    struct Event {
        types::gpio_number_t pin = -1;
        bool level               = false;
    };

    std::vector<Event> events;

    static void onEvent(void* ctx, types::gpio_number_t pin, bool level)
    {
        static_cast<GpioEventCapture*>(ctx)->events.push_back(Event{pin, level});
    }
};

inline result_t<void> pollGpioEventBody(remote::RemoteServerHandler& handler, std::vector<uint8_t>& event_body)
{
    event_body.clear();

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    if (!poll.has_value()) {
        return lhal::v2::make_unexpected(poll.error());
    }
    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    return {};
}

inline result_t<void> decodeGpioEventBody(const std::vector<uint8_t>& event_body, GpioEventCapture& capture)
{
    remote::EventDecoder decoder;
    auto run = decoder.decode({event_body.data(), event_body.size()}, &GpioEventCapture::onEvent, &capture);
    if (!run.has_value()) {
        return lhal::v2::make_unexpected(run.error());
    }
    return {};
}

class RemoteTestHal : public Hal {
public:
    explicit RemoteTestHal(bus::IHalBackend* backend) : Hal{backend}
    {
    }
};

class RecordingI2SBus : public i2s::IBus {
public:
    result_t<void> endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    explicit RecordingI2SBus(size_t max_write) : max_write_per_call{max_write}
    {
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::FullDuplex)
            .setLimit(bus::BusLimit::MaxAtomicTxBytes, 1024)
            .setLimit(bus::BusLimit::MaxAtomicRxBytes, 1024)
            .build();
    }

    result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        last_cfg = context.config;
        ++write_calls;
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return lhal::v2::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            bytes.insert(bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return lhal::v2::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    result_t<size_t> readBackend(bus::OperationContext<i2s::AccessConfig>&, data::Sink* dst, size_t len) override
    {
        ++read_calls;
        const auto count = std::min(len, read_available);
        if (count == 0) return size_t{0};
        auto reserved = dst->reserve(count);
        if (!reserved.has_value()) return lhal::v2::make_unexpected(reserved.error());
        std::memset(reserved->data, 0x39, reserved->size);
        auto committed = dst->commit(reserved->size);
        if (!committed.has_value()) return lhal::v2::make_unexpected(committed.error());
        return reserved->size;
    }

    size_t read_available     = 0;
    size_t read_calls         = 0;
    size_t max_write_per_call = 0;
    size_t write_calls        = 0;
    i2s::AccessConfig last_cfg{};
    std::vector<uint8_t> bytes;
};

class EchoUARTBus : public uart::IBus {
public:
    error::error_t tx_end_error = error::error_t::OK;

    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        if (context.runtime.mode == bus::OperationMode::Tx && error::isError(tx_end_error)) {
            return lhal::v2::make_unexpected(tx_end_error);
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::FullDuplex)
            .build();
    }

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        const auto& cfg = context.config;
        last_cfg        = cfg;
        if (++write_calls > timeout_after_writes) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return lhal::v2::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            rx_queue.insert(rx_queue.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return lhal::v2::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                 size_t len) override
    {
        const auto& cfg = context.config;
        last_cfg        = cfg;
        ++read_calls;
        read_first_timeouts.push_back(bus::detail::waitMilliseconds(cfg.first_byte_timeout));
        const size_t limit = len < max_read_per_call ? len : max_read_per_call;
        size_t done        = 0;
        while (done < limit && dst != nullptr && !dst->closed() && !rx_queue.empty()) {
            auto rsv = dst->reserve(limit - done);
            if (!rsv.has_value()) {
                return lhal::v2::make_unexpected(rsv.error());
            }
            if (rsv.value().size == 0) {
                break;
            }
            size_t n = rsv.value().size < rx_queue.size() ? rsv.value().size : rx_queue.size();
            ::memcpy(rsv.value().data, rx_queue.data(), n);
            rx_queue.erase(rx_queue.begin(), rx_queue.begin() + static_cast<std::vector<uint8_t>::difference_type>(n));
            auto commit = dst->commit(n);
            if (!commit.has_value()) {
                return lhal::v2::make_unexpected(commit.error());
            }
            done += n;
        }
        return done;
    }

    result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        last_cfg = context.config;
        return rx_queue.size();
    }

    uart::AccessConfig last_cfg{};
    std::vector<uint8_t> rx_queue;
    size_t max_write_per_call   = static_cast<size_t>(-1);
    size_t max_read_per_call    = static_cast<size_t>(-1);
    size_t write_calls          = 0;
    size_t timeout_after_writes = SIZE_MAX;
    size_t read_calls           = 0;
    std::vector<uint32_t> read_first_timeouts;
};

class CorruptFirstLargeDataFrameSink : public data::Sink {
public:
    CorruptFirstLargeDataFrameSink(data::Sink& sink, bool& corrupted) : _inner{sink}, _corrupted{corrupted}
    {
    }

    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        auto span = _inner.reserve(max_len);
        if (span.has_value()) _reserved = *span;
        return span;
    }

    result_t<void> commit(size_t n) override
    {
        if (!_corrupted && _reserved.data != nullptr) {
            for (size_t off = 0; off + 2 <= n;) {
                const size_t frame_len = _reserved.data[off];
                const size_t total     = 2 + frame_len;
                if (total < 4 || off + total > n) break;
                if (_reserved.data[off + 1] == static_cast<uint8_t>(frame::Kind::Data) && frame_len > 100) {
                    _reserved.data[off + 2] ^= 0xFF;
                    _corrupted = true;
                    break;
                }
                off += total;
            }
        }
        return _inner.commit(n);
    }

    bool closed() const override
    {
        return _inner.closed();
    }

private:
    data::Sink& _inner;
    bool& _corrupted;
    data::DataSpan _reserved{};
};

class SplitRxSPIBus : public spi::IBus {
public:
    error::error_t end_error = error::error_t::OK;
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        context.runtime.ending = end_error == error::error_t::OK ? bus::EndState::Released : bus::EndState::Unknown;
        if (end_error != error::error_t::OK) {
            return lhal::v2::make_unexpected(end_error);
        }
        return {};
    }

    explicit SplitRxSPIBus(size_t max_rx) : max_rx_per_call{max_rx}
    {
    }

protected:
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        (void)context;
        (void)desc;
        ++transfer_calls;
        bus::TransferTotals totals{};
        size_t consumed = 0;
        while (consumed < tx_len && src != nullptr && !src->eof()) {
            auto p = src->peek(tx_len - consumed);
            if (!p.has_value()) {
                return lhal::v2::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            tx_bytes.insert(tx_bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return lhal::v2::make_unexpected(adv.error());
            }
            consumed += p.value().size;
        }
        totals.tx = consumed;

        const size_t rx_step = rx_len < max_rx_per_call ? rx_len : max_rx_per_call;
        if (rx_step != 0 && dst != nullptr) {
            auto rsv = dst->reserve(rx_step);
            if (!rsv.has_value()) {
                return lhal::v2::make_unexpected(rsv.error());
            }
            const size_t n = rsv.value().size < rx_step ? rsv.value().size : rx_step;
            for (size_t i = 0; i < n; ++i) {
                rsv.value().data[i] = static_cast<uint8_t>(0xA0u + ((rx_cursor + i) & 0x0Fu));
            }
            auto commit = dst->commit(n);
            if (!commit.has_value()) {
                return lhal::v2::make_unexpected(commit.error());
            }
            rx_cursor += n;
            totals.rx = n;
        }
        last_totals = totals;
        return {};
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        (void)context;
        auto out    = last_totals;
        last_totals = bus::TransferTotals{};
        return out;
    }

public:
    size_t max_rx_per_call = 0;
    size_t transfer_calls  = 0;
    size_t rx_cursor       = 0;
    std::vector<uint8_t> tx_bytes;
    bus::TransferTotals last_totals;
};

class PacedSPIBus : public SplitRxSPIBus {
public:
    PacedSPIBus() : SplitRxSPIBus{0}
    {
    }

    enum class Event { Begin, Start, Drain, End };
    std::vector<Event> events;
    std::vector<spi::TransferDesc> commands;
    size_t stream_calls = 0;
    bool supported      = true;
    bool hold_dma       = false;
    // Send lent queue bytes in place, committing them only when the DMA
    // returns, as a DMA backend does with a DMA-capable run.
    bool zero_copy = false;
    // Leases kept in flight at once, and how many may still complete.
    size_t zero_copy_depth                  = 1;
    size_t complete_limit                   = SIZE_MAX;
    bool waited_before_dma_returned         = false;
    bool end_stuck                          = false;
    size_t recoveries                       = 0;
    error::error_t start_error              = error::error_t::OK;
    error::error_t begin_error              = error::error_t::OK;
    error::error_t reap_error               = error::error_t::OK;
    bool lose_deferred_on_lock              = false;
    data::MuxFrameDecoder* observed_decoder = nullptr;
    remote::SPISlot* observed_binding       = nullptr;
    uint8_t observed_stream_id              = 0;

    size_t dmaBytes() const
    {
        size_t lent = 0;
        for (const auto& lease : _leases) lent += lease.len;
        return _in_flight.size() + lent;
    }

protected:
    bool supportsDeferredTx() const override
    {
        return supported;
    }

    result_t<void> acquireAccessLock(bus::IAccessor& accessor, uint32_t timeout_ms) override
    {
        auto locked = spi::IBus::acquireAccessLock(accessor, timeout_ms);
        if (locked.has_value() && lose_deferred_on_lock) supported = false;
        return locked;
    }

    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        events.push_back(Event::Begin);
        if (error::isError(begin_error)) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::INVALID_ARGUMENT;
            return lhal::v2::make_unexpected(begin_error);
        }
        return {};
    }

    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        events.push_back(Event::Start);
        commands.push_back(desc);
        if (src == nullptr || !data::detail::SourceReadiness::awaitsRefill(*src)) {
            return SplitRxSPIBus::transferBackend(context, desc, src, tx_len, dst, rx_len);
        }
        ++stream_calls;
        ++transfer_calls;
        EXPECT_EQ(rx_len, 0u);
        if (error::isError(start_error)) return lhal::v2::make_unexpected(start_error);
        _source    = src;
        _remaining = tx_len;
        return {};
    }

    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        if (_source == nullptr) return false;
        if (hold_dma && dmaBytes() != 0) return true;
        drainChunk();
        if (zero_copy) {
            while (_leases.size() < zero_copy_depth && _remaining != 0 && !_source->eof()) {
                auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*_source, std::min<size_t>(_remaining, 512));
                if (lease.len == 0) break;
                _remaining -= lease.len;
                _leases.push_back(lease);
            }
            if (!_leases.empty()) return true;
            if (_remaining == 0 || _source->eof()) return false;
            return !_source->closed();
        }
        if (_remaining == 0 || _source->eof()) return false;
        auto peeked = _source->peek(std::min<size_t>(_remaining, 512));
        if (!peeked.has_value()) {
            _error = peeked.error();
            return false;
        }
        if (peeked->size == 0) return !_source->closed();
        _in_flight.assign(peeked->data, peeked->data + peeked->size);
        _remaining -= peeked->size;
        auto advanced = _source->advance(peeked->size);
        if (!advanced.has_value()) {
            _error = advanced.error();
            return false;
        }
        return true;
    }

    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (error::isError(reap_error)) {
            _source = nullptr;
            return lhal::v2::make_unexpected(reap_error);
        }
        return !transferBusyBackend(context);
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (_source == nullptr) return SplitRxSPIBus::waitTransferBackend(context);
        if (observed_decoder != nullptr) {
            EXPECT_NE(observed_decoder->source(observed_stream_id), nullptr);
        }
        EXPECT_TRUE(_source->closed());
        EXPECT_TRUE(_source->eof());
        waited_before_dma_returned |= hold_dma && dmaBytes() != 0;
        drainChunk();
        _source                = nullptr;
        const auto transferred = std::exchange(_transferred, 0);
        if (error::isError(_error)) return lhal::v2::make_unexpected(std::exchange(_error, error::error_t::OK));
        return bus::TransferTotals{transferred, 0};
    }

    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        EXPECT_EQ(_source, nullptr);
        if (observed_binding != nullptr) {
            EXPECT_TRUE(observed_binding->used);
        }
        if (observed_decoder != nullptr) {
            EXPECT_NE(observed_decoder->source(observed_stream_id), nullptr);
        }
        events.push_back(Event::End);
        if (end_stuck) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::INVALID_ARGUMENT;
            return {};
        }
        return SplitRxSPIBus::endOperationBackend(context);
    }

    result_t<void> recoverAccessBackend(const bus::OperationRuntime&) override
    {
        ++recoveries;
        if (error::isError(reap_error)) return lhal::v2::make_unexpected(reap_error);
        if (end_stuck) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        drainChunk();
        return {};
    }

private:
    void drainChunk()
    {
        if (!_leases.empty()) {
            while (!_leases.empty() && complete_limit != 0) {
                const auto lease = _leases.front();
                _leases.pop_front();
                if (complete_limit != SIZE_MAX) --complete_limit;
                events.push_back(Event::Drain);
                tx_bytes.insert(tx_bytes.end(), lease.ptr, lease.ptr + lease.len);
                _transferred += lease.len;
                if (_source != nullptr) data::detail::SourceZeroCopy::releaseDmaLease(*_source, lease, true);
            }
            return;
        }
        if (_in_flight.empty()) return;
        events.push_back(Event::Drain);
        tx_bytes.insert(tx_bytes.end(), _in_flight.begin(), _in_flight.end());
        _transferred += _in_flight.size();
        _in_flight.clear();
    }

    data::Source* _source = nullptr;
    size_t _remaining     = 0;
    size_t _transferred   = 0;
    error::error_t _error = error::error_t::OK;
    std::vector<uint8_t> _in_flight;
    std::deque<data::detail::DmaLease> _leases;
};

class PatternI2CBus : public i2c::IBus {
public:
    PatternI2CBus(uint16_t ack_address, size_t max_rx, uint32_t advertised_frequency = 400000)
        : advertised_frequency_hz{advertised_frequency}, ack_addr{ack_address}, max_rx_per_call{max_rx}
    {
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .setLimit(bus::BusLimit::MaxFrequencyHz, advertised_frequency_hz)
            .build();
    }

protected:
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        auto result = [&]() -> result_t<void> {
            const auto& cfg = context.config;
            ++transfer_calls;
            ready_totals.clear();
            last_addr = cfg.address;

            if (cfg.address != ack_addr) {
                return lhal::v2::make_unexpected(error::error_t::I2C_NO_ACK);
            }
            if (desc.prefix_len == 0 && tx_len == 0 && rx_len == 0) {
                ++probe_calls;
                return {};
            }

            size_t consumed = 0;
            while (consumed < tx_len && src != nullptr && !src->eof()) {
                auto p = src->peek(tx_len - consumed);
                if (!p.has_value()) {
                    return lhal::v2::make_unexpected(p.error());
                }
                if (p.value().size == 0) {
                    break;
                }
                tx_bytes.insert(tx_bytes.end(), p.value().data, p.value().data + p.value().size);
                auto adv = src->advance(p.value().size);
                if (!adv.has_value()) {
                    return lhal::v2::make_unexpected(adv.error());
                }
                consumed += p.value().size;
            }

            size_t produced      = 0;
            const size_t rx_step = rx_len < max_rx_per_call ? rx_len : max_rx_per_call;
            while (produced < rx_step && dst != nullptr && !dst->closed()) {
                auto rsv = dst->reserve(rx_step - produced);
                if (!rsv.has_value()) {
                    return lhal::v2::make_unexpected(rsv.error());
                }
                if (rsv.value().size == 0) {
                    break;
                }
                size_t n = rsv.value().size;
                if (n > rx_step - produced) {
                    n = rx_step - produced;
                }
                for (size_t i = 0; i < n; ++i) {
                    rsv.value().data[i] = static_cast<uint8_t>((rx_cursor + i) & 0xFFu);
                }
                auto commit = dst->commit(n);
                if (!commit.has_value()) {
                    return lhal::v2::make_unexpected(commit.error());
                }
                produced += n;
            }
            rx_cursor += produced;
            ready_totals = bus::TransferTotals{consumed, produced};
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<bus::TransferTotals> {
            auto out = ready_totals;
            ready_totals.clear();
            return out;
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

public:
    uint32_t advertised_frequency_hz = 400000;
    uint16_t ack_addr                = 0x42;
    size_t max_rx_per_call           = 0;
    size_t transfer_calls            = 0;
    size_t probe_calls               = 0;
    size_t rx_cursor                 = 0;
    uint16_t last_addr               = 0;
    std::vector<uint8_t> tx_bytes;
    bus::TransferTotals ready_totals;
};

class FragmentedMemorySource : public data::Source {
public:
    FragmentedMemorySource(data::ConstDataSpan bytes, size_t fragment) : _bytes{bytes}, _fragment{fragment}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t remaining = _cursor < _bytes.size ? _bytes.size - _cursor : 0;
        const size_t n         = std::min(std::min(max_len, _fragment), remaining);
        return data::ConstDataSpan{_cursor == 0 ? _bytes.data : _bytes.data + _cursor, n};
    }
    result_t<void> advance(size_t n) override
    {
        _cursor += std::min(n, _bytes.size - _cursor);
        return {};
    }
    bool eof() const override
    {
        return _cursor >= _bytes.size;
    }

private:
    data::ConstDataSpan _bytes;
    size_t _fragment = 1;
    size_t _cursor   = 0;
};

class EmptyStateSource : public data::Source {
public:
    explicit EmptyStateSource(bool closed) : _closed{closed}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t) override
    {
        return data::ConstDataSpan{};
    }
    result_t<void> advance(size_t) override
    {
        return {};
    }
    bool eof() const override
    {
        return _closed;
    }
    bool closed() const override
    {
        return _closed;
    }

private:
    bool _closed;
};

struct CapturedMuxFrame {
    frame::Kind kind = frame::Kind::Padding;
    uint8_t seq      = 0;
    std::vector<uint8_t> payload;
};

struct MuxFrameCapture {
    std::vector<CapturedMuxFrame> frames;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* cap = static_cast<MuxFrameCapture*>(ctx);
        CapturedMuxFrame out;
        out.kind = view.kind;
        out.seq  = view.b3;
        if (view.payload.size != 0) {
            out.payload.assign(view.payload.data, view.payload.data + view.payload.size);
        }
        cap->frames.push_back(out);
    }
};

inline void pumpEncoderToDecoder(data::MuxFrameEncoder& enc, data::RingFIFO& wire, data::MuxFrameDecoder& dec)
{
    pumpValue(enc);
    SessionPair::transfer(enc.output(), wire.sink());
    pumpValue(dec, wire.source());
}

// Registry/lifetime scenarios use the real protocol endpoint. These plain HAL
// buses intentionally advertise no optional instance capabilities.
class DynamicBusCreatePeer {
public:
    explicit DynamicBusCreatePeer(SessionPair& pair)
        : _server{{_scratch, sizeof(_scratch)}},
          _adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()}
    {
        _handler.server = &_server;
        _server.setBusCreateHandler(&DynamicBusCreatePeer::onBusCreate, this);
        _adapter.setHandler(&DynamicBusCreatePeer::onFrame, this);
        _adapter.setPollHandler(&remote::RemoteServerHandler::poll, &_handler);
    }
    size_t hello_count   = 0;
    size_t create_count  = 0;
    size_t release_count = 0;
    bool fail_release    = false;
    // Status the peer answers a refused release with (while fail_release is set).
    error::error_t release_error = error::error_t::IO_ERROR;
    std::function<void()> release_hook;
    types::bus_kind_t last_kind{types::bus_kind_t::I2C};
    uint8_t last_bus_id = 0xff;
    std::vector<uint8_t> last_pin_config;

private:
    static result_t<void> onFrame(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                  data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
    {
        auto* self = static_cast<DynamicBusCreatePeer*>(ctx);
        if (kind == frame::Kind::HelloReq) {
            ++self->hello_count;
        }
        return remote::RemoteServerHandler::handler(&self->_handler, kind, seq, payload, enc, dec);
    }
    static result_t<void> onBusCreate(void* ctx, bool create, types::bus_kind_t kind, uint8_t id,
                                      data::ConstDataSpan pins)
    {
        auto& p       = *static_cast<DynamicBusCreatePeer*>(ctx);
        p.last_kind   = kind;
        p.last_bus_id = id;
        if (!create && p.fail_release) return lhal::v2::make_unexpected(p.release_error);
        if (create) {
            ++p.create_count;
            p.last_pin_config.assign(pins.data, pins.data + pins.size);
            if (id >= 4) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            switch (kind) {
                case types::bus_kind_t::I2C:
                    return p._server.runner().registerI2C(id, p._i2c_accs[id]);
                case types::bus_kind_t::SPI:
                    return p._server.runner().registerSPI(id, p._spi_accs[id]);
                case types::bus_kind_t::UART:
                    return p._server.runner().registerUART(id, p._uart_accs[id]);
                case types::bus_kind_t::I2S:
                    return p._server.runner().registerI2S(id, p._i2s_accs[id]);
                default:
                    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
        }
        if (p.release_hook) p.release_hook();
        ++p.release_count;
        p.last_pin_config.clear();
        switch (kind) {
            case types::bus_kind_t::I2C:
                p._server.runner().unregisterI2C(id);
                break;
            case types::bus_kind_t::SPI:
                p._server.runner().unregisterSPI(id);
                break;
            case types::bus_kind_t::UART:
                p._server.runner().unregisterUART(id);
                break;
            case types::bus_kind_t::I2S:
                p._server.runner().unregisterI2S(id);
                break;
            default:
                break;
        }
        return {};
    }
    uint8_t _scratch[remote::kMaxScriptSize];
    remote::Server _server;
    remote::RemoteServerHandler _handler;
    i2c::IBus _i2c_bus;
    spi::IBus _spi_bus;
    uart::IBus _uart_bus;
    i2s::IBus _i2s_bus;
    // One accessor per bus id: a runner refuses the same accessor
    // object under two ids, exactly like separate dynamic buses.
    i2c::MasterAccessor _i2c_accs[4]{{_i2c_bus, i2c::MasterAccessConfig{}},
                                     {_i2c_bus, i2c::MasterAccessConfig{}},
                                     {_i2c_bus, i2c::MasterAccessConfig{}},
                                     {_i2c_bus, i2c::MasterAccessConfig{}}};
    spi::MasterAccessor _spi_accs[4]{{_spi_bus, spi::MasterAccessConfig{}},
                                     {_spi_bus, spi::MasterAccessConfig{}},
                                     {_spi_bus, spi::MasterAccessConfig{}},
                                     {_spi_bus, spi::MasterAccessConfig{}}};
    uart::Accessor _uart_accs[4]{{_uart_bus, uart::AccessConfig{}},
                                 {_uart_bus, uart::AccessConfig{}},
                                 {_uart_bus, uart::AccessConfig{}},
                                 {_uart_bus, uart::AccessConfig{}}};
    i2s::Accessor _i2s_accs[4]{{_i2s_bus, i2s::AccessConfig{}},
                               {_i2s_bus, i2s::AccessConfig{}},
                               {_i2s_bus, i2s::AccessConfig{}},
                               {_i2s_bus, i2s::AccessConfig{}}};
    remote::RemoteServerAdapter _adapter;
};

class CapabilityBusCreatePeer {
public:
    CapabilityBusCreatePeer(SessionPair& pair, uint32_t frequency = 400000,
                            uint32_t rx_ceiling = remote::kMaxTransferRx)
        : _server{{_scratch, sizeof(_scratch)}, config(rx_ceiling)},
          _bus{0x42, remote::kMaxTransferRx, frequency},
          _accessor{_bus, i2c::MasterAccessConfig{}},
          _adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()}
    {
        _handler.server = &_server;
        _server.setBusCreateHandler(&CapabilityBusCreatePeer::onBusCreate, this);
        _adapter.setHandler(&remote::RemoteServerHandler::handler, &_handler);
        _adapter.setPollHandler(&remote::RemoteServerHandler::poll, &_handler);
    }
    result_t<size_t> runLegacyDiscardCreate(uint8_t id)
    {
        uint8_t bytes[remote::kMaxScriptSize];
        data::MemorySink script{bytes, sizeof(bytes)};
        bytecode::BytecodeEncoder encoder{script};
        const uint8_t pins[] = {22, 0, 21, 0};
        auto e = encoder.busCreate(types::bus_kind_t::I2C, id, bytecode::kDiscardStoreId, {pins, sizeof(pins)});
        if (e.has_value()) e = encoder.end();
        if (!e.has_value()) return lhal::v2::make_unexpected(e.error());
        auto ran = _server.runner().run({bytes, script.written()});
        if (!ran.has_value()) return lhal::v2::make_unexpected(ran.error());
        return _server.runner().storedCount();
    }

private:
    static remote::Server::Config config(uint32_t ceiling)
    {
        remote::Server::Config cfg;
        cfg.max_transfer_rx = ceiling;
        return cfg;
    }
    static result_t<void> onBusCreate(void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan)
    {
        auto& p = *static_cast<CapabilityBusCreatePeer*>(ctx);
        if (kind != types::bus_kind_t::I2C) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        if (create) return p._server.runner().registerI2C(id, p._accessor);
        p._server.runner().unregisterI2C(id);
        return {};
    }
    uint8_t _scratch[remote::kMaxScriptSize];
    remote::Server _server;
    remote::RemoteServerHandler _handler;
    PatternI2CBus _bus;
    i2c::MasterAccessor _accessor;
    remote::RemoteServerAdapter _adapter;
};

struct RemoteConfigCompatHarness {
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    DynamicBusCreatePeer peer{pair};
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    RemoteConfigCompatHarness()
    {
        session.setPeerPoll(
            [](void* ctx) {
                auto* p = static_cast<SessionPair*>(ctx);
                p->pump();
            },
            &pair);
    }
};

// Mimics the POSIX UART transport's write coalescing (`Bus_posix`, sized
// for I2S remote-audio throughput): small writes sit buffered
// until either the buffer would overflow, or a read is attempted on this
// same connection ("flush-before-read", real UART reads and writes share
// one `Bus_posix` instance). Couples one outgoing wire (buffered) with one
// incoming wire (whose peek triggers the flush) to reproduce that pairing.
class CoalescingWire {
public:
    CoalescingWire(data::Sink& real_out, data::Source& real_in) : _out{&real_out}, _in{&real_in}
    {
    }

    void flush()
    {
        if (_used == 0) {
            return;
        }
        auto rsv = _out->reserve(_used);
        if (rsv.has_value() && rsv.value().size > 0) {
            size_t n = rsv.value().size < _used ? rsv.value().size : _used;
            ::memcpy(rsv.value().data, _buf, n);
            (void)_out->commit(n);
        }
        _used = 0;
    }

    result_t<data::DataSpan> reserveWrite(size_t max_len)
    {
        if (_used >= sizeof(_buf)) {
            flush();
        }
        size_t avail = sizeof(_buf) - _used;
        size_t n     = max_len < avail ? max_len : avail;
        return data::DataSpan{_buf + _used, n};
    }
    result_t<void> commitWrite(size_t n)
    {
        _used += n;
        if (_used >= kCoalesceCap) {
            flush();
        }
        return {};
    }

    result_t<data::ConstDataSpan> peekRead(size_t max_len)
    {
        flush();  // flush-before-read, mirroring Bus_posix::read()
        return _in->peek(max_len);
    }
    result_t<void> advanceRead(size_t n)
    {
        return _in->advance(n);
    }
    bool eofRead() const
    {
        return _in->eof();
    }

private:
    static constexpr size_t kCoalesceCap = 4096;
    data::Sink* _out;
    data::Source* _in;
    uint8_t _buf[4096];
    size_t _used = 0;
};

class CoalescingSink : public data::Sink {
public:
    explicit CoalescingSink(CoalescingWire& w) : _w{&w}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return _w->reserveWrite(max_len);
    }
    result_t<void> commit(size_t n) override
    {
        return _w->commitWrite(n);
    }
    bool closed() const override
    {
        return false;
    }

private:
    CoalescingWire* _w;
};

class CoalescingSource : public data::Source {
public:
    explicit CoalescingSource(CoalescingWire& w) : _w{&w}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        return _w->peekRead(max_len);
    }
    result_t<void> advance(size_t n) override
    {
        return _w->advanceRead(n);
    }
    bool eof() const override
    {
        return _w->eofRead();
    }

private:
    CoalescingWire* _w;
};

inline data::ConstDataSpan findInstructionPayload(data::ConstDataSpan script, bytecode::OpCode opcode)
{
    while (script.size != 0) {
        const auto length = bytecode::decodeLenVar(script);
        if (!length.valid || length.consumed == 0 || length.consumed > script.size || length.value == 0 ||
            length.value > script.size - length.consumed) {
            return {};
        }
        const auto* instruction = script.data + length.consumed;
        if (*instruction == static_cast<uint8_t>(opcode)) {
            return {instruction + 1, length.value - 1};
        }
        const auto consumed = length.consumed + length.value;
        script              = {script.data + consumed, script.size - consumed};
    }
    return {};
}

// Serializer/cache unit tests only: this peer captures bytecode and supplies
// terminal reports, without modeling HAL execution. HAL integration tests use
// Server + RemoteServerHandler + RemoteServerAdapter below.
struct ScriptCapturePeer {
    data::MuxFrameEncoder* enc = nullptr;
    std::vector<std::vector<uint8_t>> requests;
    std::vector<std::vector<uint8_t>> request_payloads;
    std::vector<uint8_t> rx_pattern;
    bool fail_next_request = false;

    explicit ScriptCapturePeer(data::MuxFrameEncoder& e) : enc{&e}
    {
    }

    void handle(const frame::View& view)
    {
        if (view.kind == frame::Kind::HelloReq) {
            uint8_t caps[] = {remote::kProtocolVersion,
                              remote::kHelloFlagWaitAndOutcome,
                              0,
                              6,
                              remote::kHelloExtensionWaitAndOutcome,
                              4,
                              0xe8,
                              3,
                              0,
                              0};
            (void)enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            return;
        }
        if (view.kind != frame::Kind::Request) {
            return;
        }
        request_payloads.emplace_back(view.payload.data, view.payload.data + view.payload.size);
        size_t envelope_size = 1;
        if (view.payload.size != 0 && (view.payload.data[0] & remote::kReqFlagHasWait) != 0) {
            envelope_size = 5;
        }
        if (view.payload.size < envelope_size) return;
        const data::ConstDataSpan script{view.payload.data + envelope_size, view.payload.size - envelope_size};
        requests.emplace_back(script.data, script.data + script.size);

        uint8_t resp_buf[frame::kMaxPayload];
        data::MemorySink resp_sink{resp_buf, sizeof(resp_buf)};
        remote::ResponseEncoder resp;
        const error::error_t status = fail_next_request ? error::error_t::IO_ERROR : error::error_t::OK;
        fail_next_request           = false;
        result_t<void> r;
        if (!error::isError(status)) {
            const auto stream = findInstructionPayload(script, bytecode::OpCode::BusStreamTransfer);
            if (stream.size >= 12) {
                // Model a peer that accepts the complete request. The two
                // little-endian lengths have the same encoding in its reply.
                r = resp.addStore(remote::kDefaultStoreId, {stream.data + 4, 8});
                if (r.has_value()) {
                    // A real server delivers the RX bytes as Data frames on
                    // the stream before the terminal Response; totals
                    // without the bytes would (correctly) fail the host's
                    // delivered-vs-reported check.
                    const uint32_t rx_len =
                        static_cast<uint32_t>(stream.data[8]) | (static_cast<uint32_t>(stream.data[9]) << 8) |
                        (static_cast<uint32_t>(stream.data[10]) << 16) | (static_cast<uint32_t>(stream.data[11]) << 24);
                    if (rx_len != 0) {
                        rx_pattern.resize(rx_len);
                        for (size_t i = 0; i < rx_pattern.size(); ++i) {
                            rx_pattern[i] = static_cast<uint8_t>(0x80 + i);
                        }
                        data::MemorySource rx_src{rx_pattern.data(), rx_pattern.size()};
                        if (enc->attach(stream.data[2], rx_src)) {
                            (void)enc->pump();
                            enc->detach(stream.data[2]);
                        }
                    }
                }
            }
        }
        const auto outcome = bus::TransferResult<void>::failure(status, bus::EndState::NotRun);
        if (r.has_value()) r = resp.encode(resp_sink, status, 0, &outcome);
        if (r.has_value()) {
            (void)enc->writeFrame(frame::Kind::Response, view.b3, {resp_buf, resp_sink.written()});
        }
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        static_cast<ScriptCapturePeer*>(ctx)->handle(view);
    }
};

inline void attachScriptCapturePeer(SessionPair& pair, ScriptCapturePeer& peer, remote::RemoteSession& session)
{
    pair.dec_b.setFrameHandler(&ScriptCapturePeer::onFrame, &peer);
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);
}

inline void attachRealServer(remote::RemoteSession& session, remote::RemoteServerAdapter& adapter,
                             remote::RemoteServerHandler& handler, remote::Server& server)
{
    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);
}

inline result_t<void> handleScript(remote::RemoteServerHandler& handler, uint8_t seq, data::ConstDataSpan script,
                                   data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec,
                                   std::optional<uint32_t> wait_us = {})
{
    uint8_t request[remote::kMaxScriptSize + 5]{};
    const size_t envelope_size = wait_us.has_value() ? 5u : 1u;
    if (script.size > sizeof(request) - envelope_size || (script.size != 0 && script.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (wait_us.has_value()) {
        request[0] = remote::kReqFlagHasWait;
        request[1] = static_cast<uint8_t>(*wait_us);
        request[2] = static_cast<uint8_t>(*wait_us >> 8);
        request[3] = static_cast<uint8_t>(*wait_us >> 16);
        request[4] = static_cast<uint8_t>(*wait_us >> 24);
    }
    if (script.size != 0) std::memcpy(request + envelope_size, script.data, script.size);
    return remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, seq,
                                                {request, envelope_size + script.size}, enc, dec);
}

inline std::vector<uint8_t> writtenBytes(const uint8_t* buf, size_t len)
{
    return std::vector<uint8_t>{buf, buf + len};
}

template <typename Config>
inline std::vector<uint8_t> expectedConfigScript(uint8_t bus_id, const Config& cfg)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

template <typename Desc>
inline std::vector<uint8_t> expectedAtomicTransferScript(uint8_t bus_id, const Desc& desc, data::ConstDataSpan tx,
                                                         size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.transfer(bus_id, desc, tx, rx_len, remote::kDefaultStoreId);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

inline std::vector<uint8_t> expectedSpiBeginScript(uint8_t bus_id, const spi::MasterAccessConfig& cfg)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.busAccessBegin(types::bus_kind_t::SPI, bus_id);
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

inline std::vector<uint8_t> expectedSpiEndScript(uint8_t bus_id)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.busAccessEnd(types::bus_kind_t::SPI, bus_id);
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

inline std::vector<uint8_t> expectedUartStreamScript(uint8_t bus_id, uint8_t stream_id, const uart::AccessConfig& cfg,
                                                     size_t tx_len, size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.configure(bus_id, cfg);
    if (r.has_value()) {
        r = enc.streamTransfer(types::bus_kind_t::UART, bus_id, stream_id, static_cast<uint32_t>(tx_len),
                               static_cast<uint32_t>(rx_len), {});
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

inline std::vector<uint8_t> expectedI2sStreamScript(uint8_t bus_id, uint8_t stream_id, const i2s::AccessConfig& cfg,
                                                    size_t tx_len, size_t rx_len)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto r = enc.i2sConfig(bus_id, cfg);
    if (r.has_value()) {
        r = enc.streamTransfer(types::bus_kind_t::I2S, bus_id, stream_id, static_cast<uint32_t>(tx_len),
                               static_cast<uint32_t>(rx_len), {});
    }
    if (r.has_value()) {
        r = enc.end();
    }
    EXPECT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    return writtenBytes(buf, sink.written());
}

inline bool scriptContainsOpcode(const std::vector<uint8_t>& script, bytecode::OpCode opcode)
{
    return findInstructionPayload({script.data(), script.size()}, opcode).data != nullptr;
}

}  // namespace test_mux_remote

#endif  // LHAL_TEST_MUX_REMOTE_FIXTURE_HPP_
