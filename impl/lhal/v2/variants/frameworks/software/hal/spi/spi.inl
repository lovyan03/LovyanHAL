// SPDX-License-Identifier: MIT
// Software (bit-bang) SPI implementation. Included by LHAL_v2.cpp via the
// software variant's hal.inl hub.

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_SPI_SPI_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_SPI_SPI_INL

#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/variants/frameworks/software/hal/spi/spi.hpp"

#include <cstddef>
#include <new>

namespace lhal::v2::spi {

namespace {
namespace impl_software {

constexpr uint32_t kNsecPerSec = 1000000000u;

result_t<service::fast_tick_t> halfPeriodTick(const spi::MasterAccessConfig& cfg)
{
    if (cfg.freq == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const uint64_t denom = static_cast<uint64_t>(cfg.freq) * 2ull;
    uint64_t half_nsec   = (static_cast<uint64_t>(kNsecPerSec) + (denom / 2ull)) / denom;
    if (half_nsec == 0) {
        half_nsec = 1;
    }
    return service::nsecToFastTickCeil(static_cast<service::tick_nsec_t>(half_nsec), service::fastTickFrequencyHz());
}

void waitUntil(service::fast_tick_t due_tick)
{
    while (!service::hasReached(service::fastTick(), due_tick)) {
    }
}

void stepClock(gpio::Pin& clk, bool level, service::fast_tick_t half_tick, service::fast_tick_t& due_tick)
{
    due_tick += half_tick;
    waitUntil(due_tick);
    clk.write(level);
}

struct TransferPlan {
    bool cpol         = false;
    bool cpha         = false;
    bool first_level  = false;
    bool second_level = true;
    bool has_mosi     = false;
    bool has_miso     = false;
    uint8_t masks[8]{};
};

TransferPlan makePlan(const spi::MasterAccessConfig& cfg, bool has_mosi, bool has_miso)
{
    TransferPlan plan;
    plan.cpol     = (static_cast<uint8_t>(cfg.spi_mode) & 0x02) != 0;
    plan.cpha     = (static_cast<uint8_t>(cfg.spi_mode) & 0x01) != 0;
    plan.has_mosi = has_mosi;
    plan.has_miso = has_miso;
    // A bit is driven as MOSI update -> first clock level -> second clock
    // level (MOSI ordering rationale = writeFirstEdge). This keeps the
    // MOSI/MISO work in one half-cycle instead of spreading it across both.
    plan.first_level  = plan.cpol ^ plan.cpha;
    plan.second_level = !plan.first_level;

    uint8_t mask = (cfg.bit_order == BitOrder::MsbFirst) ? uint8_t{0x80} : uint8_t{0x01};
    for (uint8_t i = 0; i < 8; ++i) {
        plan.masks[i] = mask;
        mask =
            (cfg.bit_order == BitOrder::MsbFirst) ? static_cast<uint8_t>(mask >> 1) : static_cast<uint8_t>(mask << 1);
    }
    return plan;
}

result_t<void> resolveOptionalPin(gpio::GPIOGroup& gpio_group, types::gpio_number_t gpio_num, gpio::Pin& out)
{
    out = {};
    if (gpio_num < 0) {
        return {};
    }
    auto pin = gpio_group.tryGetPin(gpio_num);
    if (!pin.has_value()) {
        return lhal::v2::make_unexpected(pin.error());
    }
    out = pin.value();
    return {};
}

class ByteTransferState {
public:
    void begin(uint8_t tx_byte)
    {
        _tx_byte             = tx_byte;
        _rx_byte             = 0;
        _bit_index           = 0;
        _active              = true;
        _done                = false;
        _pending_second_edge = false;
    }

    bool active() const
    {
        return _active;
    }

    bool done() const
    {
        return _done;
    }

    uint8_t rxByte() const
    {
        return _rx_byte;
    }

    void clearDone()
    {
        _done = false;
    }

    uint_fast8_t pollEdges(uint_fast8_t edge_budget, gpio::Pin& clk, gpio::Pin& mosi, gpio::Pin& miso,
                           const TransferPlan& plan)
    {
        if (!plan.has_miso) {
            return pollWriteOnlyEdges(edge_budget, clk, mosi, plan);
        }
        if (edge_budget == 0 || !_active) {
            return edge_budget;
        }

        if (_pending_second_edge) {
            writeSecondEdge(clk, miso, plan);
            --edge_budget;
            if (!_active || edge_budget == 0) {
                return edge_budget;
            }
        }

        while (_bit_index < 8) {
            writeFirstEdge(clk, mosi, plan);
            if (edge_budget < 2) {
                return 0;
            }
            writeSecondEdge(clk, miso, plan);
            edge_budget = static_cast<uint_fast8_t>(edge_budget - 2);
            if (!_active || edge_budget == 0) {
                return edge_budget;
            }
        }
        return edge_budget;
    }

private:
    void finishSecondEdge()
    {
        ++_bit_index;
        _pending_second_edge = false;
        if (_bit_index >= 8) {
            _active = false;
            _done   = true;
        }
    }

    void writeFirstEdge(gpio::Pin& clk, gpio::Pin& mosi, const TransferPlan& plan)
    {
        // MOSI must already be valid when the launch edge appears on the
        // wire: some slaves sample MOSI near the launch edge instead of the
        // nominal sample edge (classic ESP32 slave in CPHA=1 — a hardware
        // master's output delay is a few ns, but a GPIO write gap after the
        // edge makes such a slave read the PREVIOUS bit, shifting the whole
        // stream 1 bit late). Writing MOSI first also removes the window
        // where preemption between the two writes stretches that gap.
        // Canonical doc = spec/design/spi.md wire-timing invariants.
        if (plan.has_mosi) {
            mosi.write((_tx_byte & plan.masks[_bit_index]) != 0);
        }
        clk.write(plan.first_level);
        _pending_second_edge = true;
    }

    void writeSecondEdge(gpio::Pin& clk, gpio::Pin& miso, const TransferPlan& plan)
    {
        clk.write(plan.second_level);
        if (miso.read()) {
            _rx_byte |= plan.masks[_bit_index];
        }
        finishSecondEdge();
    }

    uint_fast8_t pollWriteOnlyEdges(uint_fast8_t edge_budget, gpio::Pin& clk, gpio::Pin& mosi, const TransferPlan& plan)
    {
        if (edge_budget == 0 || !_active) {
            return edge_budget;
        }

        if (_pending_second_edge) {
            writeSecondEdgeNoRead(clk, plan);
            --edge_budget;
            if (!_active || edge_budget == 0) {
                return edge_budget;
            }
        }

        while (_bit_index < 8) {
            writeFirstEdge(clk, mosi, plan);
            if (edge_budget < 2) {
                return 0;
            }
            writeSecondEdgeNoRead(clk, plan);
            edge_budget = static_cast<uint_fast8_t>(edge_budget - 2);
            if (!_active || edge_budget == 0) {
                return edge_budget;
            }
        }
        return edge_budget;
    }

    void writeSecondEdgeNoRead(gpio::Pin& clk, const TransferPlan& plan)
    {
        clk.write(plan.second_level);
        finishSecondEdge();
    }

    uint8_t _tx_byte          = 0;
    uint8_t _rx_byte          = 0;
    uint8_t _bit_index        = 0;
    bool _active              = false;
    bool _done                = false;
    bool _pending_second_edge = false;
};

class TransferService {
    enum class Phase : uint8_t {
        command,
        address,
        dummy,
        data,
        done,
    };

public:
    TransferService(gpio::Pin& clk, gpio::Pin& mosi, gpio::Pin& miso, gpio::Pin& dc)
        : _clk{clk}, _mosi{mosi}, _miso{miso}, _dc{dc}
    {
    }

    void begin(const spi::MasterAccessConfig& cfg, const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
               data::Sink* dst, size_t rx_len, service::fast_tick_t half_tick, bool has_mosi, bool has_miso,
               bool half_duplex, bool shared_data_pin)
    {
        _plan            = makePlan(cfg, has_mosi, half_duplex ? false : has_miso);
        _tx              = src;
        _rx              = dst;
        _tx_remaining    = (src != nullptr) ? tx_len : 0;
        _rx_remaining    = (dst != nullptr) ? rx_len : 0;
        _half_tick       = half_tick;
        _half_duplex     = half_duplex;
        _shared_data_pin = shared_data_pin;
        _input_available = has_miso;
        _rx_phase        = false;
        if (_shared_data_pin) {
            auto direction = _mosi.setMode(types::gpio_mode_t::Output);
            if (!direction.has_value()) {
                _error = direction.error();
                return;
            }
        }
        // Intra-call spin anchor: begin() itself paces real edges through
        // setDC (enterPhase below), so it reads the live counter once. This
        // absolute tick never leaves the call — polls re-derive their own
        // real-axis anchor from ctx (see service()).
        _due_tick               = service::fastTick();
        _command                = desc.command;
        _address                = desc.address;
        _command_bytes          = desc.command_bytes;
        _address_bytes          = desc.address_bytes;
        _command_dc             = desc.command_dc_level;
        _address_dc             = desc.address_dc_level;
        _data_dc                = desc.data_dc_level;
        const bool has_phase_dc = _command_dc >= 0 || _address_dc >= 0 || _data_dc >= 0;
        if (!has_phase_dc && desc.dc_level_valid) {
            _data_dc = desc.dc_level ? 1 : 0;
        }
        _dummy_remaining = desc.dummy_cycles;
        _totals.clear();
        _tx_span     = {};
        _rx_span     = {};
        _chunk_len   = 0;
        _chunk_index = 0;
        _clk.write(_plan.cpol);
        enterPhase(firstPhase());
        // Virtual-timeline origin: begin() exits right at its last real edge
        // (setDC spins to _due_tick before writing), so "last edge position"
        // maps to virtual now. Sub-half-period mapping error only delays the
        // first polled edge — the safe direction.
        _svc_now = 0;
        _due_v   = 0;
    }

    bool active() const
    {
        return _phase != Phase::done;
    }

    bus::TransferTotals totals() const
    {
        return _totals;
    }

    error::error_t error() const
    {
        return _error;
    }

    service::ServicePoll service(const service::ServiceContext& ctx)
    {
        if (error::isError(_error)) {
            return service::ServiceResult::Error;
        }
        if (!active()) {
            return service::ServiceResult::Done;
        }

        // Two-axis bookkeeping: scheduling decisions live on the private
        // virtual timeline (_svc_now/_due_v, advanced only by caller-vouched
        // elapsed), while the edge pacing below spins on the real counter.
        // Map _due_v into THIS call's real axis through the fixed point
        // (local_tick <-> _svc_now); after the mapping, every comparison in
        // the body is same-axis/same-call, so the pre-existing real-tick
        // machinery runs unchanged. The mapping runs for EVERY poll —
        // including the dummy phase, which bypasses the gate below but still
        // paces edges from _due_tick (a carried-over real tick here was the
        // exact cross-core comparison this contract removes).
        _svc_now += ctx.elapsed;
        _due_tick = static_cast<service::fast_tick_t>(ctx.local_tick - (_svc_now - _due_v));

        uint_fast8_t edge_budget = 0;
        if (_phase != Phase::dummy) {
            const auto next_due = nextEdgeDue();
            if (!service::hasReached(ctx.local_tick, next_due)) {
                // Not due yet: _due_tick was not advanced, no write-back
                // needed. next_due is ahead of local_tick here, so the
                // difference is the positive relative hint.
                return {service::ServiceResult::Idle, static_cast<service::fast_tick_t>(next_due - ctx.local_tick)};
            }
            edge_budget = availableEdgeBudget(ctx.local_tick, next_due);
        }

        auto polled = poll(edge_budget);
        // Write the advanced edge position back onto the virtual axis via
        // the same fixed point, whatever poll() did to _due_tick (edge
        // steps, DC waits, late re-anchor).
        _due_v = static_cast<service::fast_tick_t>(_svc_now + (_due_tick - ctx.local_tick));
        if (!polled.has_value()) {
            _error = polled.error();
            enterDone();  // park the clock at idle even on the error path
            _due_v = static_cast<service::fast_tick_t>(_svc_now + (_due_tick - ctx.local_tick));
            return service::ServiceResult::Error;
        }
        if (error::isError(_error)) {
            return service::ServiceResult::Error;
        }
        return polled.value();
    }

private:
    result_t<service::ServiceResult> poll(uint_fast8_t edge_budget)
    {
        switch (_phase) {
            case Phase::command:
            case Phase::address: {
                const Phase current_phase = _phase;
                auto result               = pollMetaByte(edge_budget);
                if (result == service::ServiceResult::Done) {
                    if (_meta_remaining == 0) {
                        enterPhase(nextPhase(current_phase));
                    }
                    return service::ServiceResult::Progress;
                }
                return result;
            }

            case Phase::dummy:
                pollDummyClock();
                if (_dummy_remaining == 0) {
                    enterPhase(Phase::data);
                }
                return service::ServiceResult::Progress;

            case Phase::data:
                if (_chunk_index >= _chunk_len) {
                    auto chunk = acquireChunk();
                    if (!chunk.has_value()) {
                        return lhal::v2::make_unexpected(chunk.error());
                    }
                    if (_phase == Phase::done) {
                        return service::ServiceResult::Done;
                    }
                }
                {
                    auto result = pollDataByte(edge_budget);
                    if (result == service::ServiceResult::Done) {
                        if (_chunk_index >= _chunk_len) {
                            auto finished = finishChunk();
                            if (!finished.has_value()) {
                                return lhal::v2::make_unexpected(finished.error());
                            }
                        }
                        return service::ServiceResult::Progress;
                    }
                    return result;
                }

            case Phase::done:
            default:
                return service::ServiceResult::Done;
        }
    }

    Phase firstPhase() const
    {
        if (_command_bytes != 0) {
            return Phase::command;
        }
        if (_address_bytes != 0) {
            return Phase::address;
        }
        if (_dummy_remaining != 0) {
            return Phase::dummy;
        }
        return Phase::data;
    }

    Phase nextPhase(Phase phase) const
    {
        switch (phase) {
            case Phase::command:
                if (_address_bytes != 0) {
                    return Phase::address;
                }
                if (_dummy_remaining != 0) {
                    return Phase::dummy;
                }
                return Phase::data;

            case Phase::address:
                return (_dummy_remaining != 0) ? Phase::dummy : Phase::data;

            case Phase::dummy:
                return Phase::data;

            case Phase::data:
            case Phase::done:
            default:
                return Phase::done;
        }
    }

    void enterPhase(Phase phase)
    {
        _phase = phase;
        switch (phase) {
            case Phase::command:
                setDC(_command_dc);
                _meta_value     = _command;
                _meta_remaining = _command_bytes;
                break;

            case Phase::address:
                setDC(_address_dc);
                _meta_value     = _address;
                _meta_remaining = _address_bytes;
                break;

            case Phase::data:
                setDC(_data_dc);
                if ((_command_dc >= 0 || _address_dc >= 0) && _data_dc < 0) {
                    setDC(1);
                }
                if (_half_duplex && !txPending()) {
                    enterRxPhase();
                }
                break;

            case Phase::dummy:
            case Phase::done:
            default:
                break;
        }
    }

    // DC changes ride the half-period grid: phase entry happens in the
    // same poll as the previous phase's final sample edge, so an
    // immediate write would change DC a few µs after that edge (razor-
    // thin hold for the device, and unresolvable for the capture-based
    // wire test). Spending one half period first puts the DC transition
    // cleanly between the phases.
    void setDC(int8_t level)
    {
        if (_dc.isValid() && level >= 0) {
            _due_tick += _half_tick;
            waitUntil(_due_tick);
            _dc.write(level != 0);
        }
    }

    // Terminal transition: give the final half period its full width,
    // park the clock at the idle level (CPOL) - previously it stayed at
    // second_level until the NEXT transfer's begin(), so CS deassert
    // happened on an active clock - and let idle settle for one more
    // half period so the deassert edge has a clean setup time. The park
    // write is a no-op for modes that already end at idle (CPHA=1).
    void enterDone()
    {
        stepClock(_clk, _plan.cpol, _half_tick, _due_tick);
        _due_tick += _half_tick;
        waitUntil(_due_tick);
        if (_shared_data_pin) {
            auto direction = _mosi.setMode(types::gpio_mode_t::Output);
            if (!direction.has_value() && !error::isError(_error)) {
                _error = direction.error();
            }
        }
        _phase = Phase::done;
    }

    bool txPending() const
    {
        return _tx != nullptr && _tx_remaining > 0 && !_tx->eof();
    }

    void enterRxPhase()
    {
        _rx_phase      = true;
        _plan.has_mosi = false;
        _plan.has_miso = _input_available;
        if (_shared_data_pin) {
            auto direction = _mosi.setMode(types::gpio_mode_t::Input);
            if (!direction.has_value()) {
                _error = direction.error();
            }
        }
    }

    service::fast_tick_t nextEdgeDue() const
    {
        return static_cast<service::fast_tick_t>(_due_tick + _half_tick);
    }

    uint_fast8_t availableEdgeBudget(service::fast_tick_t now_tick, service::fast_tick_t next_due)
    {
        const auto second_due = static_cast<service::fast_tick_t>(next_due + _half_tick);
        if (service::hasReached(now_tick, second_due)) {
            _due_tick = now_tick;
        } else {
            _due_tick = next_due;
        }
        return 1;
    }

    service::ServiceResult pollMetaByte(uint_fast8_t edge_budget)
    {
        if (!_byte.active() && !_byte.done()) {
            const uint8_t shift = static_cast<uint8_t>((_meta_remaining - 1u) * 8u);
            const uint8_t byte  = static_cast<uint8_t>(_meta_value >> shift);
            _byte.begin(byte);
        }
        (void)_byte.pollEdges(edge_budget, _clk, _mosi, _miso, _plan);
        if (_byte.done()) {
            --_meta_remaining;
            _byte.clearDone();
            return service::ServiceResult::Done;
        }
        return service::ServiceResult::Progress;
    }

    void pollDummyClock()
    {
        // Clock dummy cycles exactly like data bits (first -> second
        // level). The line rests at second_level after a byte, so the
        // old "!cpol then cpol" order made the first dummy cycle's
        // leading write a no-transition for CPHA=0 - the wire carried
        // one less dummy edge than configured (off-by-one against
        // devices that count dummy clocks on the sample edge). With
        // first/second ordering every cycle toggles onto its sample
        // edge regardless of the resting level.
        stepClock(_clk, _plan.first_level, _half_tick, _due_tick);
        stepClock(_clk, _plan.second_level, _half_tick, _due_tick);
        --_dummy_remaining;
    }

    result_t<void> acquireChunk()
    {
        _tx_span     = {};
        _rx_span     = {};
        _chunk_len   = 0;
        _chunk_index = 0;

        if (!_half_duplex || !_rx_phase) {
            if (_tx != nullptr && _tx_remaining > 0 && !_tx->eof()) {
                auto peeked = _tx->peek(_tx_remaining);
                if (!peeked.has_value()) {
                    return lhal::v2::make_unexpected(peeked.error());
                }
                _tx_span = peeked.value();
                _tx_span = _tx_span.first(_tx_remaining);
                if (_tx_span.size == 0 && !_tx->closed()) {
                    // Transactional underflow policy (spec/design/spi.md
                    // §backend 実装 seam): an empty peek from a producer that
                    // is still attached is a stall, not a natural short
                    // transfer — completing here would put a silently
                    // truncated write on the wire and report success.
                    return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
                }
            }
        }
        if (_half_duplex && !_rx_phase && _tx_span.size == 0) {
            enterRxPhase();
            if (error::isError(_error)) {
                return lhal::v2::make_unexpected(_error);
            }
        }
        if (!_half_duplex || _rx_phase) {
            if (_rx != nullptr && _rx_remaining > 0 && !_rx->closed()) {
                auto reserved = _rx->reserve(_rx_remaining);
                if (!reserved.has_value()) {
                    return lhal::v2::make_unexpected(reserved.error());
                }
                _rx_span = reserved.value();
                _rx_span = _rx_span.first(_rx_remaining);
                if (_rx_span.size == 0) {
                    // A sink that lends nothing ends the RX side (the
                    // transfer degrades) instead of clocking bytes the sink
                    // cannot absorb.
                    _rx_remaining = 0;
                }
            }
        }

        // Full-duplex overlap advances TX and RX on the same clock: clip the
        // pair to the shorter contiguous lend so both spans cover the same
        // wire window — a short RX lend re-reserves on the next chunk instead
        // of dropping the overlap bytes it could not hold, and no extra
        // clocks run beyond the paired exchange. Half-duplex phases are
        // single-sided, so the clip never applies there.
        if (_tx_span.size > 0 && _rx_span.size > 0) {
            const size_t step = (_tx_span.size < _rx_span.size) ? _tx_span.size : _rx_span.size;
            _tx_span          = _tx_span.first(step);
            _rx_span          = _rx_span.first(step);
        }
        _chunk_len = (_tx_span.size > _rx_span.size) ? _tx_span.size : _rx_span.size;
        if (_chunk_len == 0) {
            enterDone();  // natural end of the transfer
        }
        return {};
    }

    service::ServiceResult pollDataByte(uint_fast8_t edge_budget)
    {
        if (!_byte.active() && !_byte.done()) {
            const uint8_t tx_byte = (_chunk_index < _tx_span.size) ? _tx_span.data[_chunk_index] : 0xFF;
            _byte.begin(tx_byte);
        }
        (void)_byte.pollEdges(edge_budget, _clk, _mosi, _miso, _plan);
        if (_byte.done()) {
            if (_chunk_index < _rx_span.size) {
                _rx_span.data[_chunk_index] = _byte.rxByte();
            }
            ++_chunk_index;
            _byte.clearDone();
            return service::ServiceResult::Done;
        }
        return service::ServiceResult::Progress;
    }

    result_t<void> finishChunk()
    {
        // TX advance runs before the RX commit: the chunk's TX bytes are
        // already on the wire, so the Source cursor consumes them even when
        // the sink then fails to commit (same ordering as
        // bus::drainPairedTransactional).
        if (_tx_span.size > 0) {
            auto advanced = _tx->advance(_tx_span.size);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
        }
        if (_rx_span.size > 0) {
            auto committed = _rx->commit(_rx_span.size);
            if (!committed.has_value()) {
                return lhal::v2::make_unexpected(committed.error());
            }
        }
        _tx_remaining -= (_tx_span.size < _tx_remaining) ? _tx_span.size : _tx_remaining;
        _rx_remaining -= (_rx_span.size < _rx_remaining) ? _rx_span.size : _rx_remaining;
        _totals.tx += _tx_span.size;
        _totals.rx += _rx_span.size;
        _tx_span     = {};
        _rx_span     = {};
        _chunk_len   = 0;
        _chunk_index = 0;
        return {};
    }

    gpio::Pin& _clk;
    gpio::Pin& _mosi;
    gpio::Pin& _miso;
    gpio::Pin& _dc;
    TransferPlan _plan{};
    data::Source* _tx = nullptr;
    data::Sink* _rx   = nullptr;
    data::ConstDataSpan _tx_span{};
    data::DataSpan _rx_span{};
    bus::TransferTotals _totals{};
    service::fast_tick_t _half_tick = 1;
    // Real-axis edge cursor, valid only WITHIN one call (begin or a poll):
    // re-derived from ctx at every poll entry, written back to _due_v at
    // poll exit. Never compared against a tick from another call.
    service::fast_tick_t _due_tick = 0;
    // Private virtual clock and the virtual image of _due_tick (last edge
    // position, half period NOT included).
    service::fast_tick_t _svc_now = 0;
    service::fast_tick_t _due_v   = 0;
    ByteTransferState _byte{};
    size_t _chunk_len        = 0;
    size_t _chunk_index      = 0;
    size_t _tx_remaining     = 0;
    size_t _rx_remaining     = 0;
    uint32_t _command        = 0;
    uint32_t _address        = 0;
    uint32_t _meta_value     = 0;
    uint8_t _command_bytes   = 0;
    uint8_t _address_bytes   = 0;
    uint8_t _meta_remaining  = 0;
    uint8_t _dummy_remaining = 0;
    int8_t _command_dc       = -1;
    int8_t _address_dc       = -1;
    int8_t _data_dc          = -1;
    bool _half_duplex        = false;
    bool _shared_data_pin    = false;
    bool _input_available    = false;
    bool _rx_phase           = false;
    Phase _phase             = Phase::done;
    error::error_t _error    = error::error_t::OK;
};

}  // namespace impl_software
}  // anonymous namespace

Bus_software::Bus_software()
{
}

Bus_software::~Bus_software()
{
    (void)teardown();
}

result_t<void> Bus_software::teardown(void)
{
    auto cleared = clearTransferService();
    if (!cleared.has_value()) {
        return lhal::v2::make_unexpected(cleared.error());
    }
    _pin_clk        = {};
    _pin_dc         = {};
    _pin_dc_acc     = {};
    _acc_dc_num     = -1;
    _dc_level_high  = false;
    _pin_mosi       = {};
    _pin_miso       = {};
    _transaction_cs = {};
    return {};
}

bus::CloseOutcome Bus_software::closeBackend(void)
{
    auto closed = teardown();
    if (!closed.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(closed.error());
    }
    return bus::CloseOutcome::success();
}

service::ServicePoll Bus_software::serviceImpl(const service::ServiceContext& ctx)
{
    return serviceTransfer(ctx);
}

result_t<void> Bus_software::unregisterTransferService(void)
{
    if (_transfer_registered.exchange(false, std::memory_order_relaxed)) {
        auto removed = localResources().services->remove(*this);
        if (!removed.has_value()) {
            _transfer_registered.store(true, std::memory_order_relaxed);
            return lhal::v2::make_unexpected(removed.error());
        }
    }
    return {};
}

result_t<void> Bus_software::clearTransferService(void)
{
    auto unregistered = unregisterTransferService();
    if (!unregistered.has_value()) {
        return lhal::v2::make_unexpected(unregistered.error());
    }
    if (_transfer_service != nullptr) {
        delete static_cast<impl_software::TransferService*>(_transfer_service);
        _transfer_service = nullptr;
    }
    _transfer_owner = nullptr;
    _transfer_error = error::error_t::OK;
    _transfer_totals.clear();
    _transfer_gate.reset();
    return {};
}

service::ServicePoll Bus_software::serviceTransfer(const service::ServiceContext& ctx)
{
    using GateState = service::CompletionGate::State;
    if (_transfer_gate.state() != GateState::Busy) {
        auto unregistered = unregisterTransferService();
        if (!unregistered.has_value()) {
            _transfer_error = unregistered.error();
            return service::ServiceResult::Error;
        }
        return service::ServiceResult::Idle;
    }

    auto* service = static_cast<impl_software::TransferService*>(_transfer_service);
    auto result   = service->service(ctx);
    // Terminal order matters: finish() must precede unregisterTransferService().
    // Once _transfer_registered is cleared, a concurrent teardown
    // (teardown/dtor/init) skips the synchronous remove() and may delete the
    // service and reset the gate -- a finish() issued after that would write
    // freed/cleared storage. Publishing first keeps every write to this object
    // inside the window the teardown's remove() still waits for.
    // unregisterTransferService() cannot change the terminal outcome here:
    // a registered transfer runs as ServiceRunner's current writer, whose
    // remove() is an infallible direct write; an unregistered sole-pumper
    // takes the idempotent no-op path. Keep finish() a single terminal
    // transition and never rewrite payload after its release publication.
    if (result == service::ServiceResult::Error) {
        _transfer_error  = service->error();
        _transfer_totals = service->totals();
        _transfer_gate.finish(GateState::Error);
        (void)unregisterTransferService();
        return result;
    }
    if (result == service::ServiceResult::Done) {
        _transfer_totals = service->totals();
        _transfer_gate.finish(GateState::Done);
        (void)unregisterTransferService();
        return result;
    }
    return result;
}

result_t<void> Bus_software::init(const IBusConfig& config)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    const auto& resources = localResources();
    if (!resources.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }

    if (config.pin_clk < 0) {
        LHAL_LOGW("spi", "Set the CLK pin for software SPI");
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto clk = resources.gpio->tryGetPin(config.pin_clk);
    if (!clk.has_value()) {
        return lhal::v2::make_unexpected(clk.error());
    }

    gpio::Pin pin_dc;
    gpio::Pin pin_mosi;
    gpio::Pin pin_miso;
    auto dc = impl_software::resolveOptionalPin(*resources.gpio, config.pin_dc, pin_dc);
    if (!dc.has_value()) {
        return lhal::v2::make_unexpected(dc.error());
    }
    auto mosi = impl_software::resolveOptionalPin(*resources.gpio, config.pin_mosi, pin_mosi);
    if (!mosi.has_value()) {
        return lhal::v2::make_unexpected(mosi.error());
    }
    auto miso = impl_software::resolveOptionalPin(*resources.gpio, config.pin_miso, pin_miso);
    if (!miso.has_value()) {
        return lhal::v2::make_unexpected(miso.error());
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    _config   = config;
    _pin_clk  = clk.value();
    _pin_dc   = pin_dc;
    _pin_mosi = pin_mosi;
    _pin_miso = pin_miso;

    auto mode = _pin_clk.setMode(types::gpio_mode_t::Output);
    if (!mode.has_value()) {
        (void)teardown();
        return mode;
    }
    _pin_clk.writeLow();
    if (_pin_dc.isValid()) {
        mode = _pin_dc.setMode(types::gpio_mode_t::Output);
        if (!mode.has_value()) {
            (void)teardown();
            return mode;
        }
        _pin_dc.writeHigh();
        _dc_level_high = true;
    }
    if (_pin_mosi.isValid()) {
        mode = _pin_mosi.setMode(types::gpio_mode_t::Output);
        if (!mode.has_value()) {
            (void)teardown();
            return mode;
        }
        _pin_mosi.writeLow();
    }
    if (_pin_miso.isValid()) {
        mode = _pin_miso.setMode(types::gpio_mode_t::Input);
        if (!mode.has_value()) {
            (void)teardown();
            return mode;
        }
    }
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
}

result_t<void> Bus_software::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                             const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                             data::Sink* dst, size_t rx_len)
{
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;
    auto waited     = waitTransferBackend(context);
    if (!waited.has_value()) {
        return lhal::v2::make_unexpected(waited.error());
    }

    // This variant bit-bangs a single-lane MOSI/MISO pair. Multi-lane
    // phases and the in-band D/C bit are not implemented. Half duplex runs
    // TX and RX as sequential phases; HalfDuplexSharedMosi switches the MOSI
    // pin to input for the RX phase, even when the bus also wires MISO.
    if (spi::detail::unimplementedTransferShape(cfg, desc)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const bool half_duplex = cfg.data_path != spi::DataPath::FullDuplex;
    if (!_pin_clk.isValid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto half_tick = impl_software::halfPeriodTick(cfg);
    if (!half_tick.has_value()) {
        return lhal::v2::make_unexpected(half_tick.error());
    }
    if (desc.command_bytes > 4 || desc.address_bytes > 4) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const bool has_mosi    = _pin_mosi.isValid();
    const bool has_miso    = _pin_miso.isValid();
    const bool shared_mosi = cfg.data_path == spi::DataPath::HalfDuplexSharedMosi;
    if ((tx_len > 0 || desc.command_bytes > 0 || desc.address_bytes > 0 || shared_mosi) && !has_mosi) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (rx_len > 0 && !has_miso && !shared_mosi) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const bool shared_data_pin = rx_len > 0 && shared_mosi;

    // D/C is driven only under DcMode::Pin. A non-negative accessor pin_dc
    // beats the bus-level default; the override pin is resolved/configured
    // once and cached (resolution walks the GPIOGroup; too slow per call).
    const bool pin_dc_mode = cfg.dc_mode == spi::DcMode::Pin;
    const bool uses_bus_dc = pin_dc_mode && cfg.pin_dc < 0;
    if (uses_bus_dc && !_pin_dc.isValid()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (pin_dc_mode && cfg.pin_dc >= 0 && cfg.pin_dc != _acc_dc_num) {
        auto acc_dc = localResources().gpio->tryGetPin(cfg.pin_dc);
        if (!acc_dc.has_value()) {
            return lhal::v2::make_unexpected(acc_dc.error());
        }
        auto configured = acc_dc->setMode(types::gpio_mode_t::Output);
        if (!configured.has_value()) {
            return configured;
        }
        _pin_dc_acc = acc_dc.value();
        _pin_dc_acc.writeHigh();
        _acc_dc_num = cfg.pin_dc;
    }
    gpio::Pin& dc_pin = !pin_dc_mode ? _pin_dc_none : (uses_bus_dc ? _pin_dc : _pin_dc_acc);

    const bool has_phase_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_phase_dc && dc_pin.isValid() && desc.dc_level_valid) {
        dc_pin.write(desc.dc_level);
        if (uses_bus_dc) {
            _dc_level_high = desc.dc_level;
        }
    }
    if (uses_bus_dc && has_phase_dc) {
        if (desc.data_dc_level >= 0) {
            _dc_level_high = desc.data_dc_level != 0;
        } else if (desc.command_dc_level >= 0 || desc.address_dc_level >= 0) {
            _dc_level_high = true;
        }
    }

    gpio::Pin& input_pin = shared_data_pin ? _pin_mosi : _pin_miso;

    auto* transfer_service = new (std::nothrow) impl_software::TransferService{_pin_clk, _pin_mosi, input_pin, dc_pin};
    if (transfer_service == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    _transfer_service = transfer_service;
    _transfer_owner   = owner;
    _transfer_error   = error::error_t::OK;
    _transfer_gate.arm();

    transfer_service->begin(cfg, desc, src, tx_len, dst, rx_len, half_tick.value(), has_mosi,
                            has_miso || shared_data_pin, half_duplex, shared_data_pin);
    // First poll: a fresh stream vouches for nothing yet (elapsed 0);
    // local_tick anchors the intra-call edge spins.
    auto first = serviceTransfer(service::ServiceContext{0, service::fastTick()});
    if (first == service::ServiceResult::Error) {
        const auto err = _transfer_error;
        auto cleared   = clearTransferService();
        if (!cleared.has_value()) {
            return lhal::v2::make_unexpected(cleared.error());
        }
        return lhal::v2::make_unexpected(err);
    }

    if (_transfer_gate.busy()) {
        _transfer_registered.store(true, std::memory_order_relaxed);
        auto added = localResources().services->add(*this);
        if (!added.has_value()) {
            auto cleared = clearTransferService();
            if (!cleared.has_value()) {
                return lhal::v2::make_unexpected(cleared.error());
            }
            return lhal::v2::make_unexpected(added.error());
        }
        // The bit-bang backend relies on service progress. Finish it before
        // returning so a caller's busy-poll loop cannot starve the runner.
        finishServiceTransfer();
    }

    return {};
}

void Bus_software::finishServiceTransfer(void)
{
    // Yield budget sized to outlast a typical transfer: the sleep phase
    // quantizes completion latency to the FreeRTOS tick (10 ms at the
    // IDF-default 100 Hz), so it must stay the priority-inversion liveness
    // backstop, not the expected path (measured: a short yield
    // phase doubled the 256-byte exchange median on a 100 Hz-tick build).
    service::SpinBackoff backoff{50000};
    // Sole-pumper poll stream: measured per iteration so a task that
    // migrates cores mid-wait gap-drops (elapsed=0) instead of comparing
    // ticks from two different cycle counters.
    service::TickStream pump_stream;
    while (_transfer_gate.busy()) {
        if (_transfer_registered.load(std::memory_order_relaxed)) {
            // Runner-owned state: pump only through runOnce()'s try-lock so
            // this thread can never poll the same TransferService concurrently
            // with the runner task (double-pump window at auto-run start).
            // The wait must eventually BLOCK, not merely yield: taskYIELD()
            // only yields to READY tasks of the SAME priority.
            if (localResources().services->autoRunActive()) {
                backoff.step();
            } else {
                auto pumped = localResources().services->runOnce();
                // BUSY is transient runner contention; a successful false
                // payload means the pass itself made no progress.
                if (!pumped.has_value() || !pumped.value()) {
                    backoff.step();
                } else {
                    backoff.reset();
                }
            }
        } else {
            // Unpublished state: this thread is the sole pumper; spin at full
            // speed to honor the bit-bang half-period schedule (no backoff).
            const auto s = service::sampleTickWithDomain();
            if (serviceTransfer(service::ServiceContext{pump_stream.step(s.tick, s.domain), s.tick}) ==
                service::ServiceResult::Error) {
                break;
            }
        }
    }
}

result_t<bus::TransferTotals> Bus_software::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    using GateState = service::CompletionGate::State;
    if (_transfer_gate.state() != GateState::Idle && _transfer_owner != owner) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    finishServiceTransfer();
    if (_transfer_gate.state() == GateState::Error) {
        const auto err = _transfer_error;
        auto cleared   = clearTransferService();
        if (!cleared.has_value()) {
            return lhal::v2::make_unexpected(cleared.error());
        }
        return lhal::v2::make_unexpected(err);
    }

    const auto totals = _transfer_totals;
    auto cleared      = clearTransferService();
    if (!cleared.has_value()) {
        return lhal::v2::make_unexpected(cleared.error());
    }
    return totals;
}

bool Bus_software::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    return _transfer_gate.busy() && _transfer_owner == owner;
}

result_t<void> Bus_software::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto& cfg = context.config;
    if (!_pin_clk.isValid() || cfg.freq == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    auto cs_result = impl_software::resolveOptionalPin(*localResources().gpio, cfg.pin_cs, _transaction_cs);
    if (!cs_result.has_value()) {
        return lhal::v2::make_unexpected(cs_result.error());
    }

    _pin_clk.write((static_cast<uint8_t>(cfg.spi_mode) & 0x02) != 0);
    if (_transaction_cs.isValid()) {
        auto configured = _transaction_cs.setMode(types::gpio_mode_t::Output);
        if (!configured.has_value()) {
            _transaction_cs = {};
            return configured;
        }
        _transaction_cs.writeLow();
    }
    if (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc < 0 && _pin_dc.isValid() && !_dc_level_high) {
        _pin_dc.writeHigh();
        _dc_level_high = true;
    }
    return {};
}

result_t<void> Bus_software::recoverAccessBackend(const bus::OperationRuntime&)
{
    return clearTransferService();
}

result_t<void> Bus_software::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto result = [&]() -> result_t<void> {
        const auto& cfg = context.config;
        auto waited     = waitTransferBackend(context);
        _pin_clk.write((static_cast<uint8_t>(cfg.spi_mode) & 0x02) != 0);
        if (_transaction_cs.isValid()) {
            _transaction_cs.writeHigh();
            _transaction_cs = {};
        }
        if (!waited.has_value()) {
            return lhal::v2::make_unexpected(waited.error());
        }
        return {};
    }();
    if (result.has_value()) {
        context.runtime.ending = bus::EndState::Released;
    } else if (_transfer_registered) {
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = result.error();
    } else {
        context.runtime.ending = bus::EndState::Released;
    }
    return result;
}

}  // namespace lhal::v2::spi

#endif
