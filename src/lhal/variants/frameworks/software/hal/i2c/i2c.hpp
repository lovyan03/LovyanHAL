// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_I2C_I2C_HPP
#define LHAL_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_I2C_I2C_HPP

#include "../../../../../hal/v2/gpio/port.hpp"
#include "../../../../../hal/v2/bus/hal_backend.hpp"
#include "../../../../../hal/v2/bus/portable_factory.hpp"
#include "../../../../../hal/v2/i2c/i2c.hpp"
#include "../../../../../hal/v2/hal_core.hpp"
#include "../../../../../hal/v2/service/completion_gate.hpp"
#include "../../../../../hal/v2/service/service.hpp"

#include <atomic>

// I2C bit-bang implementation. Drives SCL / SDA through the
// `lhal::v2::gpio::Pin` value type; callers populate
// `IBusConfig::pin_scl` / `pin_sda` with `gpio_number_t` values.
// `Bus::init` resolves them through the injected LocalResourceContext GPIOGroup
// (global lookup through the `HalCore` singleton) and stores the
// resulting `IPort` / `Pin` in members. Any `gpio_number_t` is
// accepted, including pins behind an I/O expander.

namespace lhal::variants::frameworks::software::hal::v2::i2c {

using namespace ::lhal::v2;  // resolve unqualified types::/bus:: refs

namespace detail {

class MasterLineDriver {
public:
    virtual ~MasterLineDriver() = default;

    virtual void writeSclHigh()      = 0;
    virtual void writeSclLow()       = 0;
    virtual void writeSda(bool high) = 0;
    virtual bool readScl() const     = 0;
    virtual bool readSda() const     = 0;
};

// Timing pair for the detail services. fromConfig() stores mixed
// duration units explicitly: `half_period` is nanoseconds for sub-us
// hardware-clock precision, while `timeout` is microseconds for one SCL
// stretch. The synchronous
// transfer path converts both once with serviceTimingToTicks() and pumps
// raw fastTick() counts instead. Unit tests that drive detail services
// directly may still fill both fields with arbitrary comparable ticks.
struct MasterTiming {
    ::lhal::v2::service::fast_tick_t half_period = 5000;
    ::lhal::v2::service::fast_tick_t timeout     = 1000000u;

    static constexpr uint32_t kNsecPerSec  = 1000000000u;
    static constexpr uint32_t kUsecPerMsec = 1000u;
    static constexpr uint32_t kMaxUsec     = 0xFFFFFFFFu;

    // Both explicit and default stretches must fit the clock-dependent
    // wrap-safe virtual tick domain.
    static ::lhal::v2::result_t<MasterTiming> fromConfig(const ::lhal::v2::i2c::MasterAccessConfig& cfg);
};

class MasterServiceTiming {
public:
    enum class ClockWaitResult : uint8_t { Released, Waiting, Timeout };

    void reset(::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::fast_tick_t dueTick() const;
    template <typename State>
    void scheduleAfterHalfFromNow(const MasterTiming& timing, ::lhal::v2::service::fast_tick_t now_tick, State& state,
                                  State next)
    {
        _due  = now_tick + timing.half_period;
        state = next;
    }
    template <typename State>
    void scheduleNextHalf(const MasterTiming& timing, ::lhal::v2::service::fast_tick_t now_tick, State& state,
                          State next)
    {
        // Preserve the ideal clock phase for small service/GPIO overhead, but
        // resync after a large delay so the bus never emits catch-up bursts.
        const auto next_due = _due + timing.half_period;
        _due  = ::lhal::v2::service::hasReached(now_tick, next_due) ? now_tick + timing.half_period : next_due;
        state = next;
    }
    template <typename State>
    void scheduleNow(::lhal::v2::service::fast_tick_t now_tick, State& state, State next)
    {
        _due  = now_tick;
        state = next;
    }
    template <typename State>
    void beginClockStretch(::lhal::v2::service::fast_tick_t now_tick, State& state, State wait_state)
    {
        _stretch_start = now_tick;
        _due           = now_tick;
        state          = wait_state;
    }
    ClockWaitResult waitClockHigh(const MasterLineDriver& lines, const MasterTiming& timing,
                                  ::lhal::v2::service::fast_tick_t now_tick) const;
    template <typename State>
    ::lhal::v2::service::ServiceResult serviceClockStretch(const MasterLineDriver& lines, const MasterTiming& timing,
                                                           ::lhal::v2::service::fast_tick_t now_tick, State& state,
                                                           State resume_state, State timeout_state,
                                                           ::lhal::v2::error::error_t& error)
    {
        switch (waitClockHigh(lines, timing, now_tick)) {
            case ClockWaitResult::Released:
                scheduleAfterHalfFromNow(timing, now_tick, state, resume_state);
                return ::lhal::v2::service::ServiceResult::Progress;
            case ClockWaitResult::Timeout:
                error = ::lhal::v2::error::error_t::TIMEOUT_ERROR;
                state = timeout_state;
                return ::lhal::v2::service::ServiceResult::Error;
            case ClockWaitResult::Waiting:
                return ::lhal::v2::service::ServiceResult::Idle;
        }
        return ::lhal::v2::service::ServiceResult::Idle;
    }

private:
    ::lhal::v2::service::fast_tick_t _due           = 0;
    ::lhal::v2::service::fast_tick_t _stretch_start = 0;
};

class StartConditionService {
public:
    enum class State : uint8_t { Idle, ReleaseScl, WaitClockHigh, PullSdaLow, PullSclLow, Done, Timeout };

    void begin(MasterLineDriver& lines, const MasterTiming& timing, ::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult service(::lhal::v2::service::fast_tick_t now_tick);

    State state() const;

    bool done() const;

    ::lhal::v2::service::fast_tick_t dueTick() const;

    ::lhal::v2::error::error_t error() const;

private:
    MasterLineDriver* _lines = nullptr;
    MasterTiming _timing;
    MasterServiceTiming _clock;
    ::lhal::v2::error::error_t _error = ::lhal::v2::error::error_t::OK;
    State _state                      = State::Idle;
};

class WriteByteService {
public:
    enum class State : uint8_t {
        RaiseClock    = 0x00,
        LowerClock    = 0x01,
        RaiseAckClock = 0x02,
        WaitClockHigh = 0x03,
        SampleAck     = 0x04,
        Idle          = 0x80,
        Done          = 0x81,
        Nack          = 0xC0,
        Timeout       = 0xC1,
    };

    void begin(MasterLineDriver& lines, const MasterTiming& timing, uint8_t byte,
               ::lhal::v2::service::fast_tick_t now_tick);

    void restart(uint8_t byte, ::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult service(::lhal::v2::service::fast_tick_t now_tick);

    State state() const;

    bool done() const;

    bool acked() const;

    ::lhal::v2::error::error_t error() const;

    uint8_t bitIndex() const;

    ::lhal::v2::service::fast_tick_t dueTick() const;

private:
    static constexpr uint8_t kTerminalStateMask = 0x80;
    static constexpr uint8_t kErrorStateMask    = 0x40;

    static constexpr ::lhal::v2::service::ServiceResult terminalStateResult(uint8_t state_value);

    bool bitValue() const;

    void scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next);

    void waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next);

    MasterLineDriver* _lines = nullptr;
    MasterTiming _timing;
    MasterServiceTiming _clock;
    State _state                      = State::Idle;
    State _after_stretch              = State::Idle;
    ::lhal::v2::error::error_t _error = ::lhal::v2::error::error_t::OK;
    uint8_t _byte                     = 0;
    uint8_t _bit_index                = 0;
    uint8_t _bit_mask                 = 0x80;
    bool _acked                       = false;
};

class StopConditionService {
public:
    enum class State : uint8_t {
        Idle,
        PullSdaLow,
        RaiseClock,
        WaitClockHigh,
        ReleaseSda,
        VerifySdaHigh,
        Done,
        BusError,
        Timeout,
    };

    void begin(MasterLineDriver& lines, const MasterTiming& timing, ::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult service(::lhal::v2::service::fast_tick_t now_tick);

    State state() const;

    bool done() const;

    ::lhal::v2::error::error_t error() const;

    ::lhal::v2::service::fast_tick_t dueTick() const;

private:
    void scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next);

    void waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next);

    MasterLineDriver* _lines = nullptr;
    MasterTiming _timing;
    MasterServiceTiming _clock;
    State _state                      = State::Idle;
    State _after_stretch              = State::Idle;
    ::lhal::v2::error::error_t _error = ::lhal::v2::error::error_t::OK;
};

class ReadByteService {
public:
    enum class State : uint8_t {
        RaiseClock    = 0x00,
        SampleBit     = 0x01,
        ReleaseSda    = 0x02,
        RaiseAckClock = 0x03,
        LowerAckClock = 0x04,
        WaitClockHigh = 0x05,
        Idle          = 0x80,
        Done          = 0x81,
        Timeout       = 0xC0,
    };

    void begin(MasterLineDriver& lines, const MasterTiming& timing, bool ack_after_read,
               ::lhal::v2::service::fast_tick_t now_tick);

    void restart(bool ack_after_read, ::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult service(::lhal::v2::service::fast_tick_t now_tick);

    void setPendingAck(bool ack)
    {
        _lines->writeSda(!ack);
    }
    State state() const;

    bool done() const;

    uint8_t byte() const;

    ::lhal::v2::error::error_t error() const;

    uint8_t bitIndex() const;

    ::lhal::v2::service::fast_tick_t dueTick() const;

private:
    static constexpr uint8_t kTerminalStateMask = 0x80;
    static constexpr uint8_t kErrorStateMask    = 0x40;

    static constexpr ::lhal::v2::service::ServiceResult terminalStateResult(uint8_t state_value);

    void scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next);

    void scheduleAfterHalfFromNow(::lhal::v2::service::fast_tick_t now_tick, State next);

    void waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next);

    MasterLineDriver* _lines = nullptr;
    MasterTiming _timing;
    MasterServiceTiming _clock;
    State _state                      = State::Idle;
    State _after_stretch              = State::Idle;
    ::lhal::v2::error::error_t _error = ::lhal::v2::error::error_t::OK;
    uint8_t _byte                     = 0;
    uint8_t _bit_index                = 0;
    uint8_t _bit_mask                 = 0x80;
    bool _ack_after_read              = false;
};

class MasterTransactionService {
public:
    enum class Operation : uint8_t { Idle, Stop, Address, WriteBuffer, ReadBuffer };
    enum class Phase : uint8_t { Idle, Start, Write, Read };

    void beginStop(MasterLineDriver& lines, const MasterTiming& timing, ::lhal::v2::service::fast_tick_t now_tick);

    void beginAddress(MasterLineDriver& lines, const MasterTiming& timing, uint8_t addr_byte,
                      ::lhal::v2::service::fast_tick_t now_tick);

    void beginWriteBuffer(MasterLineDriver& lines, const MasterTiming& timing, const uint8_t* data, size_t len,
                          ::lhal::v2::service::fast_tick_t now_tick);

    void beginReadBuffer(MasterLineDriver& lines, const MasterTiming& timing, uint8_t* data, size_t len, bool last_nack,
                         ::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult service(::lhal::v2::service::fast_tick_t now_tick);

    // After sampling the eighth bit, SCL stays low until the ACK clock.
    // A synchronous Sink can commit its chunk and decide whether to ACK.
    bool takeFinalByteBeforeAck()
    {
        if (_operation != Operation::ReadBuffer || !_rx_data || _index + 1 != _length ||
            _read.state() != ReadByteService::State::RaiseAckClock)
            return false;
        _rx_data[_index] = _read.byte();
        _rx_data         = nullptr;
        return true;
    }
    void setPendingAck(bool ack)
    {
        _read.setPendingAck(ack);
    }

    Operation operation() const;

    ::lhal::v2::error::error_t error() const;

    size_t transferred() const;

    ::lhal::v2::service::fast_tick_t dueTick() const;

private:
    bool ackAfterRead(size_t index) const;

    ::lhal::v2::service::ServiceResult serviceAddress(::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult serviceWriteBuffer(::lhal::v2::service::fast_tick_t now_tick);

    ::lhal::v2::service::ServiceResult serviceReadBuffer(::lhal::v2::service::fast_tick_t now_tick);
    template <typename Service>
    ::lhal::v2::service::ServiceResult serviceActive(Service& service, ::lhal::v2::service::fast_tick_t now_tick)
    {
        auto result = service.service(now_tick);
        if (result == ::lhal::v2::service::ServiceResult::Done) {
            _operation = Operation::Idle;
        } else if (result == ::lhal::v2::service::ServiceResult::Error) {
            _error     = service.error();
            _operation = Operation::Idle;
        }
        return result;
    }
    template <typename Service>
    ::lhal::v2::service::ServiceResult serviceComposite(Service& service, ::lhal::v2::service::fast_tick_t now_tick)
    {
        auto result = service.service(now_tick);
        if (result == ::lhal::v2::service::ServiceResult::Error) {
            _error     = service.error();
            _operation = Operation::Idle;
            _phase     = Phase::Idle;
        }
        return result;
    }

    Operation _operation              = Operation::Idle;
    Phase _phase                      = Phase::Idle;
    MasterLineDriver* _lines          = nullptr;
    const MasterTiming* _timing       = nullptr;
    ::lhal::v2::error::error_t _error = ::lhal::v2::error::error_t::OK;
    StartConditionService _start;
    WriteByteService _write;
    ReadByteService _read;
    StopConditionService _stop;
    const uint8_t* _tx_data = nullptr;
    uint8_t* _rx_data       = nullptr;
    size_t _length          = 0;
    size_t _index           = 0;
    uint8_t _byte           = 0;
    bool _last_nack         = true;
};

}  // namespace detail

}  // namespace lhal::variants::frameworks::software::hal::v2::i2c

// The direct software Bus lives in the kind namespace; the bit-bang machinery
// above stays in the variant namespace as an implementation detail.
namespace lhal::v2::i2c {

class Bus_software : public IBus, private service::IService {
public:
    ~Bus_software() override;

    result_t<void> close(void)
    {
        return i2c::IBus::close();
    }

    result_t<void> init(const IBusConfig& config);
    result_t<bus::WaitFor> maxStallLimit() const override;
    const char* backendName(void) const override
    {
        return "software";
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::MasterProbe)
            .enable(bus::BusFeature::MasterStallLimitConfigurable)
            .build();
    }

private:
    result_t<void> teardown(void);

protected:
    StallLimitQuery dynamicStallLimitQuery() const override;
    result_t<void> recoverAccessBackend(const bus::OperationRuntime&) override;
    result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override;
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context) override;
    bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context) override;
    bool supportsStreamTx(void) const override
    {
        return true;
    }
    result_t<void> startStreamTxBackend(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                        data::Source* src, size_t tx_len) override;
    result_t<detail::StreamTxPollState> streamTxPollBackend(
        bus::OperationContext<MasterAccessConfig>& context) override;
    bus::CloseOutcome closeBackend(void) override;

private:
    result_t<void> startTransferInternal(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                         data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                         bool register_service);
    service::ServicePoll serviceImpl(const service::ServiceContext& ctx) override;
    service::ServiceResult serviceTransfer(const service::ServiceContext& ctx);
    result_t<void> unregisterTransferService(void);
    result_t<void> clearTransferState(void);

    gpio::Pin _pin_scl{};
    gpio::Pin _pin_sda{};
    void* _transfer_state           = nullptr;
    bus::IAccessor* _transfer_owner = nullptr;
    std::atomic<bool> _transfer_registered{false};
    service::CompletionGate _transfer_gate;
    error::error_t _transfer_error        = error::error_t::OK;
    bus::EndState _transfer_ending        = bus::EndState::NotRun;
    error::error_t _transfer_ending_error = error::error_t::OK;
    bus::TransferTotals _transfer_totals{};
    service::TickStream _stream_pump;
};

// Portable provider factory for the software backend.
inline result_t<std::unique_ptr<IBus>> makePortableBackend_software(const bus::LocalResourceContext& resources,
                                                                    const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_software, IBusConfig>(resources, config);
}

// software backend factory: builds a bit-bang Bus_software from a
// LogicalBusConfig's pins. HalCore wires this into i2c::BusView (the logical
// acquire path). The software variant is always present, so this is the
// universal software fallback used when a bus is not (or not yet) on hardware.
inline result_t<IBus*> makeSoftwareBackendForI2C(const bus::LocalResourceContext& resources,
                                                 const LogicalBusConfig& logical)
{
    auto* backend = new (std::nothrow) Bus_software();
    if (backend == nullptr) {
        return m5::stl::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    backend->bindLocalResources(resources);
    IBusConfig cfg;
    cfg.pin_scl = logical.pin_scl;
    cfg.pin_sda = logical.pin_sda;
    auto r      = backend->init(cfg);
    if (!r.has_value()) {
        delete backend;
        return m5::stl::make_unexpected(r.error());
    }
    return static_cast<IBus*>(backend);
}

}  // namespace lhal::v2::i2c

#endif
