// SPDX-License-Identifier: MIT
// Software (bit-bang) I2C implementation. Included by LHAL_v2.cpp via
// the variant's hal.inl hub. Flat-injected as the default I2C when no
// platform variant offers a hardware implementation.

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_I2C_I2C_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_SOFTWARE_HAL_I2C_I2C_INL

#include <lhal/v2/hal/runtime/runtime.hpp>
#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/variants/frameworks/software/hal/i2c/i2c.hpp"

#include <algorithm>
#include <cstdint>
#include <new>

namespace lhal::v2::variants::frameworks::software::hal::i2c::detail {

inline ::lhal::v2::result_t<::lhal::v2::bus::WaitFor> maximumStallForClock()
{
    const auto hz     = ::lhal::v2::service::fastTickFrequencyHz();
    const auto max_us = static_cast<uint64_t>(::lhal::v2::service::kMaxComparableDelayTicks) * 1000000u / hz;
    return ::lhal::v2::bus::WaitFor::us(std::min<uint64_t>(max_us, UINT32_MAX));
}

::lhal::v2::result_t<MasterTiming> MasterTiming::fromConfig(const ::lhal::v2::i2c::MasterAccessConfig& cfg)
{
    if (cfg.freq == 0) {
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_ARGUMENT);
    }

    MasterTiming timing;
    const uint64_t denom = static_cast<uint64_t>(cfg.freq) * 2ull;
    uint64_t half        = (static_cast<uint64_t>(kNsecPerSec) + (denom / 2ull)) / denom;
    if (half == 0) {
        half = 1;
    }
    if (half > ::lhal::v2::service::kMaxComparableDelayTicks) {
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    timing.half_period = static_cast<::lhal::v2::service::fast_tick_t>(half);
    auto maximum       = maximumStallForClock();
    const auto stall   = cfg.stall_limit.value_or(::lhal::v2::bus::WaitFor::us(
        std::min<uint64_t>(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US, maximum->microseconds())));
    if (!stall.representable() || stall.microseconds() > maximum->microseconds()) {
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::UNSUPPORTED);
    }
    timing.timeout = static_cast<::lhal::v2::service::fast_tick_t>(stall.microseconds());
    return timing;
}

void MasterServiceTiming::reset(::lhal::v2::service::fast_tick_t now_tick)
{
    _due           = now_tick;
    _stretch_start = now_tick;
}

::lhal::v2::service::fast_tick_t MasterServiceTiming::dueTick() const
{
    return _due;
}

MasterServiceTiming::ClockWaitResult MasterServiceTiming::waitClockHigh(const MasterLineDriver& lines,
                                                                        const MasterTiming& timing,
                                                                        ::lhal::v2::service::fast_tick_t now_tick) const
{
    if (lines.readScl()) {
        return ClockWaitResult::Released;
    }
    if (::lhal::v2::service::elapsedTicks(now_tick, _stretch_start) >= timing.timeout) {
        return ClockWaitResult::Timeout;
    }
    return ClockWaitResult::Waiting;
}

void StartConditionService::begin(MasterLineDriver& lines, const MasterTiming& timing,
                                  ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines  = &lines;
    _timing = timing;
    _error  = ::lhal::v2::error::error_t::OK;
    _state  = State::ReleaseScl;
    _clock.reset(now_tick);
}

::lhal::v2::service::ServiceResult StartConditionService::service(::lhal::v2::service::fast_tick_t now_tick)
{
    using ::lhal::v2::service::hasReached;
    if (_lines == nullptr || _state == State::Idle) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }
    if (_state == State::Done) {
        return ::lhal::v2::service::ServiceResult::Done;
    }
    if (_state == State::Timeout) {
        return ::lhal::v2::service::ServiceResult::Error;
    }
    if (!hasReached(now_tick, _clock.dueTick())) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }

    switch (_state) {
        case State::ReleaseScl:
            _lines->writeSclHigh();
            if (_lines->readScl()) {
                _clock.scheduleAfterHalfFromNow(_timing, now_tick, _state, State::PullSdaLow);
            } else {
                _clock.beginClockStretch(now_tick, _state, State::WaitClockHigh);
            }
            break;
        case State::WaitClockHigh:
            return _clock.serviceClockStretch(*_lines, _timing, now_tick, _state, State::PullSdaLow, State::Timeout,
                                              _error);
        case State::PullSdaLow:
            _lines->writeSda(false);
            _clock.scheduleAfterHalfFromNow(_timing, now_tick, _state, State::PullSclLow);
            break;
        case State::PullSclLow:
            _lines->writeSclLow();
            _state = State::Done;
            break;
        case State::Idle:
        case State::Done:
        case State::Timeout:
            break;
    }
    if (_state == State::Done) {
        return ::lhal::v2::service::ServiceResult::Done;
    }
    if (_state == State::Timeout) {
        return ::lhal::v2::service::ServiceResult::Error;
    }
    return ::lhal::v2::service::ServiceResult::Progress;
}

StartConditionService::State StartConditionService::state() const
{
    return _state;
}

bool StartConditionService::done() const
{
    return _state == State::Done;
}

::lhal::v2::service::fast_tick_t StartConditionService::dueTick() const
{
    return _clock.dueTick();
}

::lhal::v2::error::error_t StartConditionService::error() const
{
    return _error;
}

void WriteByteService::begin(MasterLineDriver& lines, const MasterTiming& timing, uint8_t byte,
                             ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines  = &lines;
    _timing = timing;
    restart(byte, now_tick);
}

void WriteByteService::restart(uint8_t byte, ::lhal::v2::service::fast_tick_t now_tick)
{
    _byte      = byte;
    _bit_index = 0;
    _bit_mask  = 0x80;
    _acked     = false;
    _error     = ::lhal::v2::error::error_t::OK;
    _state     = State::RaiseClock;
    _clock.reset(now_tick);
    _lines->writeSda(bitValue());
    _clock.scheduleAfterHalfFromNow(_timing, now_tick, _state, State::RaiseClock);
}

::lhal::v2::service::ServiceResult WriteByteService::service(::lhal::v2::service::fast_tick_t now_tick)
{
    using ::lhal::v2::service::hasReached;
    if (_lines == nullptr) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }

    const auto state_value = static_cast<uint8_t>(_state);
    if (state_value & kTerminalStateMask) {
        return terminalStateResult(state_value);
    }
    if (!hasReached(now_tick, _clock.dueTick())) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }

    if (_state == State::RaiseClock) {
        _lines->writeSclHigh();
        waitClockHighOrSchedule(now_tick, State::LowerClock);
        return ::lhal::v2::service::ServiceResult::Progress;
    }
    if (_state == State::LowerClock) {
        _lines->writeSclLow();
        _bit_mask >>= 1;
        if (_bit_mask != 0) {
            ++_bit_index;
            _lines->writeSda(bitValue());
            scheduleAfterHalf(now_tick, State::RaiseClock);
        } else {
            _lines->writeSda(true);
            scheduleAfterHalf(now_tick, State::RaiseAckClock);
        }
        return ::lhal::v2::service::ServiceResult::Progress;
    }

    switch (_state) {
        case State::RaiseClock:
        case State::LowerClock:
            break;
        case State::RaiseAckClock:
            _lines->writeSclHigh();
            waitClockHighOrSchedule(now_tick, State::SampleAck);
            return ::lhal::v2::service::ServiceResult::Progress;
        case State::WaitClockHigh:
            return _clock.serviceClockStretch(*_lines, _timing, now_tick, _state, _after_stretch, State::Timeout,
                                              _error);
        case State::SampleAck:
            _acked = !_lines->readSda();
            _lines->writeSclLow();
            if (_acked) {
                _state = State::Done;
                return ::lhal::v2::service::ServiceResult::Done;
            } else {
                _error = ::lhal::v2::error::error_t::I2C_NO_ACK;
                _state = State::Nack;
                return ::lhal::v2::service::ServiceResult::Error;
            }
        case State::Idle:
        case State::Done:
        case State::Nack:
        case State::Timeout:
            break;
    }
    return ::lhal::v2::service::ServiceResult::Idle;
}

WriteByteService::State WriteByteService::state() const
{
    return _state;
}

bool WriteByteService::done() const
{
    return _state == State::Done;
}

bool WriteByteService::acked() const
{
    return _acked;
}

::lhal::v2::error::error_t WriteByteService::error() const
{
    return _error;
}

uint8_t WriteByteService::bitIndex() const
{
    return _bit_index;
}

::lhal::v2::service::fast_tick_t WriteByteService::dueTick() const
{
    return _clock.dueTick();
}

constexpr ::lhal::v2::service::ServiceResult WriteByteService::terminalStateResult(uint8_t state_value)
{
    return (state_value & kErrorStateMask)
               ? ::lhal::v2::service::ServiceResult::Error
               : ((state_value == static_cast<uint8_t>(State::Done)) ? ::lhal::v2::service::ServiceResult::Done
                                                                     : ::lhal::v2::service::ServiceResult::Idle);
}

bool WriteByteService::bitValue() const
{
    return (_byte & _bit_mask) != 0;
}

void WriteByteService::scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    _clock.scheduleNextHalf(_timing, now_tick, _state, next);
}

void WriteByteService::waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    if (_lines->readScl()) {
        scheduleAfterHalf(now_tick, next);
    } else {
        _after_stretch = next;
        _clock.beginClockStretch(now_tick, _state, State::WaitClockHigh);
    }
}

void StopConditionService::begin(MasterLineDriver& lines, const MasterTiming& timing,
                                 ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines  = &lines;
    _timing = timing;
    _error  = ::lhal::v2::error::error_t::OK;
    _state  = State::PullSdaLow;
    _clock.reset(now_tick);
}

::lhal::v2::service::ServiceResult StopConditionService::service(::lhal::v2::service::fast_tick_t now_tick)
{
    using ::lhal::v2::service::hasReached;
    if (_lines == nullptr || _state == State::Idle) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }
    if (_state == State::Done) {
        return ::lhal::v2::service::ServiceResult::Done;
    }
    if (_state == State::BusError || _state == State::Timeout) {
        return ::lhal::v2::service::ServiceResult::Error;
    }
    if (!hasReached(now_tick, _clock.dueTick())) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }

    switch (_state) {
        case State::PullSdaLow:
            _lines->writeSda(false);
            scheduleAfterHalf(now_tick, State::RaiseClock);
            break;
        case State::RaiseClock:
            _lines->writeSclHigh();
            waitClockHighOrSchedule(now_tick, State::ReleaseSda);
            break;
        case State::WaitClockHigh:
            return _clock.serviceClockStretch(*_lines, _timing, now_tick, _state, _after_stretch, State::Timeout,
                                              _error);
        case State::ReleaseSda:
            _lines->writeSda(true);
            scheduleAfterHalf(now_tick, State::VerifySdaHigh);
            break;
        case State::VerifySdaHigh:
            if (_lines->readSda()) {
                _state = State::Done;
            } else {
                _error = ::lhal::v2::error::error_t::I2C_BUS_ERROR;
                _state = State::BusError;
            }
            break;
        case State::Idle:
        case State::Done:
        case State::BusError:
        case State::Timeout:
            break;
    }

    if (_state == State::Done) {
        return ::lhal::v2::service::ServiceResult::Done;
    }
    if (_state == State::BusError || _state == State::Timeout) {
        return ::lhal::v2::service::ServiceResult::Error;
    }
    return ::lhal::v2::service::ServiceResult::Progress;
}

StopConditionService::State StopConditionService::state() const
{
    return _state;
}

bool StopConditionService::done() const
{
    return _state == State::Done;
}

::lhal::v2::error::error_t StopConditionService::error() const
{
    return _error;
}

::lhal::v2::service::fast_tick_t StopConditionService::dueTick() const
{
    return _clock.dueTick();
}

void StopConditionService::scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    _clock.scheduleAfterHalfFromNow(_timing, now_tick, _state, next);
}

void StopConditionService::waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    if (_lines->readScl()) {
        scheduleAfterHalf(now_tick, next);
    } else {
        _after_stretch = next;
        _clock.beginClockStretch(now_tick, _state, State::WaitClockHigh);
    }
}

void ReadByteService::begin(MasterLineDriver& lines, const MasterTiming& timing, bool ack_after_read,
                            ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines  = &lines;
    _timing = timing;
    restart(ack_after_read, now_tick);
}

void ReadByteService::restart(bool ack_after_read, ::lhal::v2::service::fast_tick_t now_tick)
{
    _ack_after_read = ack_after_read;
    _byte           = 0;
    _bit_index      = 0;
    _bit_mask       = 0x80;
    _error          = ::lhal::v2::error::error_t::OK;
    _state          = State::ReleaseSda;
    _clock.reset(now_tick);
}

::lhal::v2::service::ServiceResult ReadByteService::service(::lhal::v2::service::fast_tick_t now_tick)
{
    using ::lhal::v2::service::hasReached;
    if (_lines == nullptr || _state == State::Idle) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }
    const auto state_value = static_cast<uint8_t>(_state);
    if (state_value & kTerminalStateMask) {
        return terminalStateResult(state_value);
    }
    if (!hasReached(now_tick, _clock.dueTick())) {
        return ::lhal::v2::service::ServiceResult::Idle;
    }

    if (_state == State::RaiseClock) {
        _lines->writeSclHigh();
        waitClockHighOrSchedule(now_tick, State::SampleBit);
        return ::lhal::v2::service::ServiceResult::Progress;
    }
    if (_state == State::SampleBit) {
        if (_lines->readSda()) {
            _byte |= _bit_mask;
        }
        _lines->writeSclLow();
        _bit_mask >>= 1;
        if (_bit_mask == 0) {
            _lines->writeSda(!_ack_after_read);
            scheduleAfterHalf(now_tick, State::RaiseAckClock);
        } else {
            ++_bit_index;
            scheduleAfterHalf(now_tick, State::RaiseClock);
        }
        return ::lhal::v2::service::ServiceResult::Progress;
    }

    switch (_state) {
        case State::ReleaseSda:
            _lines->writeSda(true);
            scheduleAfterHalfFromNow(now_tick, State::RaiseClock);
            break;
        case State::RaiseClock:
            break;
        case State::WaitClockHigh:
            return _clock.serviceClockStretch(*_lines, _timing, now_tick, _state, _after_stretch, State::Timeout,
                                              _error);
        case State::SampleBit:
            break;
        case State::RaiseAckClock:
            _lines->writeSclHigh();
            waitClockHighOrSchedule(now_tick, State::LowerAckClock);
            break;
        case State::LowerAckClock:
            _lines->writeSclLow();
            _state = State::Done;
            break;
        case State::Idle:
        case State::Done:
        case State::Timeout:
            break;
    }

    if (_state == State::Done) {
        return ::lhal::v2::service::ServiceResult::Done;
    }
    if (_state == State::Timeout) {
        return ::lhal::v2::service::ServiceResult::Error;
    }
    return ::lhal::v2::service::ServiceResult::Progress;
}

ReadByteService::State ReadByteService::state() const
{
    return _state;
}

bool ReadByteService::done() const
{
    return _state == State::Done;
}

uint8_t ReadByteService::byte() const
{
    return _byte;
}

::lhal::v2::error::error_t ReadByteService::error() const
{
    return _error;
}

uint8_t ReadByteService::bitIndex() const
{
    return _bit_index;
}

::lhal::v2::service::fast_tick_t ReadByteService::dueTick() const
{
    return _clock.dueTick();
}

constexpr ::lhal::v2::service::ServiceResult ReadByteService::terminalStateResult(uint8_t state_value)
{
    return (state_value & kErrorStateMask)
               ? ::lhal::v2::service::ServiceResult::Error
               : ((state_value == static_cast<uint8_t>(State::Done)) ? ::lhal::v2::service::ServiceResult::Done
                                                                     : ::lhal::v2::service::ServiceResult::Idle);
}

void ReadByteService::scheduleAfterHalf(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    _clock.scheduleNextHalf(_timing, now_tick, _state, next);
}

void ReadByteService::scheduleAfterHalfFromNow(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    _clock.scheduleAfterHalfFromNow(_timing, now_tick, _state, next);
}

void ReadByteService::waitClockHighOrSchedule(::lhal::v2::service::fast_tick_t now_tick, State next)
{
    if (_lines->readScl()) {
        scheduleAfterHalf(now_tick, next);
    } else {
        _after_stretch = next;
        _clock.beginClockStretch(now_tick, _state, State::WaitClockHigh);
    }
}

void MasterTransactionService::beginStop(MasterLineDriver& lines, const MasterTiming& timing,
                                         ::lhal::v2::service::fast_tick_t now_tick)
{
    _operation = Operation::Stop;
    _error     = ::lhal::v2::error::error_t::OK;
    _stop.begin(lines, timing, now_tick);
}

void MasterTransactionService::beginAddress(MasterLineDriver& lines, const MasterTiming& timing, uint8_t addr_byte,
                                            ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines     = &lines;
    _timing    = &timing;
    _operation = Operation::Address;
    _phase     = Phase::Start;
    _byte      = addr_byte;
    _error     = ::lhal::v2::error::error_t::OK;
    _start.begin(lines, timing, now_tick);
}

void MasterTransactionService::beginWriteBuffer(MasterLineDriver& lines, const MasterTiming& timing,
                                                const uint8_t* data, size_t len,
                                                ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines     = &lines;
    _timing    = &timing;
    _operation = Operation::WriteBuffer;
    _phase     = Phase::Write;
    _tx_data   = data;
    _length    = len;
    _index     = 0;
    _error     = ::lhal::v2::error::error_t::OK;
    _write.begin(lines, timing, data[0], now_tick);
}

void MasterTransactionService::beginReadBuffer(MasterLineDriver& lines, const MasterTiming& timing, uint8_t* data,
                                               size_t len, bool last_nack, ::lhal::v2::service::fast_tick_t now_tick)
{
    _lines     = &lines;
    _timing    = &timing;
    _operation = Operation::ReadBuffer;
    _phase     = Phase::Read;
    _rx_data   = data;
    _length    = len;
    _index     = 0;
    _last_nack = last_nack;
    _error     = ::lhal::v2::error::error_t::OK;
    _read.begin(lines, timing, ackAfterRead(0), now_tick);
}

::lhal::v2::service::ServiceResult MasterTransactionService::service(::lhal::v2::service::fast_tick_t now_tick)
{
    if (_operation == Operation::WriteBuffer) {
        return serviceWriteBuffer(now_tick);
    }
    if (_operation == Operation::ReadBuffer) {
        return serviceReadBuffer(now_tick);
    }

    switch (_operation) {
        case Operation::Stop:
            return serviceActive(_stop, now_tick);
        case Operation::Address:
            return serviceAddress(now_tick);
        case Operation::WriteBuffer:
            break;
        case Operation::ReadBuffer:
            break;
        case Operation::Idle:
            break;
    }
    return ::lhal::v2::service::ServiceResult::Idle;
}

MasterTransactionService::Operation MasterTransactionService::operation() const
{
    return _operation;
}

::lhal::v2::error::error_t MasterTransactionService::error() const
{
    return _error;
}

size_t MasterTransactionService::transferred() const
{
    return _index;
}

::lhal::v2::service::fast_tick_t MasterTransactionService::dueTick() const
{
    switch (_operation) {
        case Operation::Stop:
            return _stop.dueTick();
        case Operation::Address:
            return (_phase == Phase::Start) ? _start.dueTick() : _write.dueTick();
        case Operation::WriteBuffer:
            return _write.dueTick();
        case Operation::ReadBuffer:
            return _read.dueTick();
        case Operation::Idle:
            break;
    }
    return 0;
}

bool MasterTransactionService::ackAfterRead(size_t index) const
{
    return ((index + 1) < _length) || !_last_nack;
}

::lhal::v2::service::ServiceResult MasterTransactionService::serviceAddress(::lhal::v2::service::fast_tick_t now_tick)
{
    if (_phase == Phase::Start) {
        auto result = serviceComposite(_start, now_tick);
        if (result != ::lhal::v2::service::ServiceResult::Done) {
            return result;
        }
        _phase = Phase::Write;
        _write.begin(*_lines, *_timing, _byte, now_tick);
        return ::lhal::v2::service::ServiceResult::Progress;
    }

    auto result = serviceComposite(_write, now_tick);
    if (result == ::lhal::v2::service::ServiceResult::Done) {
        _operation = Operation::Idle;
        _phase     = Phase::Idle;
    }
    return result;
}

::lhal::v2::service::ServiceResult MasterTransactionService::serviceWriteBuffer(
    ::lhal::v2::service::fast_tick_t now_tick)
{
    auto result = _write.service(now_tick);
    if (result == ::lhal::v2::service::ServiceResult::Error) {
        _error     = _write.error();
        _operation = Operation::Idle;
        _phase     = Phase::Idle;
        return result;
    }
    if (result != ::lhal::v2::service::ServiceResult::Done) {
        return result;
    }

    ++_index;
    if (_index >= _length) {
        _operation = Operation::Idle;
        _phase     = Phase::Idle;
        return ::lhal::v2::service::ServiceResult::Done;
    }
    _write.restart(_tx_data[_index], now_tick);
    return ::lhal::v2::service::ServiceResult::Progress;
}

::lhal::v2::service::ServiceResult MasterTransactionService::serviceReadBuffer(
    ::lhal::v2::service::fast_tick_t now_tick)
{
    auto result = _read.service(now_tick);
    if (result == ::lhal::v2::service::ServiceResult::Error) {
        _error     = _read.error();
        _operation = Operation::Idle;
        _phase     = Phase::Idle;
        return result;
    }
    if (result != ::lhal::v2::service::ServiceResult::Done) {
        return result;
    }

    if (_rx_data) _rx_data[_index] = _read.byte();
    ++_index;
    if (_index >= _length) {
        _operation = Operation::Idle;
        _phase     = Phase::Idle;
        return ::lhal::v2::service::ServiceResult::Done;
    }
    _read.restart(ackAfterRead(_index), now_tick);
    return ::lhal::v2::service::ServiceResult::Progress;
}

}  // namespace lhal::v2::variants::frameworks::software::hal::i2c::detail

namespace lhal::v2::i2c {

namespace {
namespace impl_software {

// The bit-bang machinery stays in the variant namespace
// (software/hal/i2c/i2c.hpp); this TU-local alias keeps the `detail::`
// spelling working for Bus_software's implementation below.
namespace detail = ::lhal::v2::variants::frameworks::software::hal::i2c::detail;

class PinMasterLineDriver : public detail::MasterLineDriver {
public:
    PinMasterLineDriver(gpio::Pin& scl, gpio::Pin& sda) : _scl(scl), _sda(sda)
    {
    }

    void writeSclHigh() override
    {
        _scl.writeHigh();
    }
    void writeSclLow() override
    {
        _scl.writeLow();
    }
    void writeSda(bool high) override
    {
        _sda.write(high);
    }
    bool readScl() const override
    {
        return _scl.read();
    }
    bool readSda() const override
    {
        return _sda.read();
    }

private:
    gpio::Pin& _scl;
    gpio::Pin& _sda;
};

uint32_t serviceFastTickFrequencyHz()
{
    return service::fastTickFrequencyHz();
}

service::fast_tick_t serviceNsecToTick(service::tick_nsec_t nsec)
{
    return service::nsecToFastTickCeil(nsec, serviceFastTickFrequencyHz());
}

detail::MasterTiming serviceTimingToTicks(const detail::MasterTiming& timing)
{
    // Keep detail services generic, but run the synchronous software I2C path
    // in fastTick units so the hot loop does not pay fastTick->nsec conversion.
    const uint32_t frequency_hz = serviceFastTickFrequencyHz();
    detail::MasterTiming result;
    result.half_period = serviceNsecToTick(timing.half_period);
    result.timeout = static_cast<service::fast_tick_t>((uint64_t{timing.timeout} * frequency_hz + 999999u) / 1000000u);
    return result;
}

service::fast_tick_t serviceNowTick()
{
    return service::fastTick();
}

class TransferState {
public:
    enum class Phase : uint8_t {
        Idle,
        AddressWrite,
        Prefix,
        Tx,
        TxWait,
        StopBeforeRead,
        AddressRead,
        RxReserve,
        Rx,
        Stop,
        Done,
        Error,
    };

    TransferState(gpio::Pin& scl, gpio::Pin& sda, const i2c::MasterAccessConfig& cfg, const i2c::TransferDesc& desc,
                  data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len, const detail::MasterTiming& timing,
                  bool synchronous_rx)
        : _lines{scl, sda},
          _cfg{cfg},
          _src{src},
          _dst{dst},
          _tx_remaining{tx_len},
          _rx_remaining{rx_len},
          _timing{timing},
          _synchronous_rx{synchronous_rx}
    {
        if (desc.prefix_len > 0) {
            ::memcpy(_prefix, desc.prefix, desc.prefix_len);
            _header = data::ConstDataSpan{_prefix, desc.prefix_len};
        }
    }

    service::ServiceResult service(const service::ServiceContext& ctx)
    {
        // Private virtual timeline: all due/stretch math below runs on it
        // unchanged (the wrap-safe helpers keep working); only caller-vouched
        // elapsed advances it, so no cross-core absolute ticks ever meet.
        _svc_now += ctx.elapsed;
        const service::fast_tick_t now_tick = _svc_now;
        if (_phase == Phase::Idle) {
            startInitial(now_tick);
        }
        for (;;) {
            switch (_phase) {
                case Phase::AddressWrite:
                case Phase::Prefix:
                case Phase::Tx:
                case Phase::StopBeforeRead:
                case Phase::AddressRead:
                case Phase::Rx:
                case Phase::Stop: {
                    auto r = _transaction.service(now_tick);
                    if (r == service::ServiceResult::Error) {
                        if (_phase == Phase::Stop || _phase == Phase::StopBeforeRead) {
                            return stopFailed(_transaction.error());
                        }
                        return beginStopAfterError(_transaction.error(), now_tick);
                    }
                    if (_synchronous_rx && _phase == Phase::Rx && _transaction.takeFinalByteBeforeAck()) {
                        finishSyncChunk();
                    }
                    if (r != service::ServiceResult::Done) {
                        return r;
                    }
                    auto advanced = advanceAfterDone(now_tick);
                    if (advanced != service::ServiceResult::Progress) {
                        return advanced;
                    }
                    continue;
                }
                case Phase::TxWait: {
                    auto advanced = beginNextTxOrRead(now_tick);
                    if (advanced != service::ServiceResult::Progress) {
                        return advanced;
                    }
                    continue;
                }
                case Phase::RxReserve:
                    return beginReadChunk(now_tick);
                case Phase::Done:
                    return service::ServiceResult::Done;
                case Phase::Error:
                    return service::ServiceResult::Error;
                case Phase::Idle:
                    break;
            }
        }
    }

    error::error_t error() const
    {
        return _error;
    }
    const bus::TransferTotals& totals() const
    {
        return _totals;
    }
    bool done() const
    {
        return _phase == Phase::Done;
    }
    bool waitingForInput() const
    {
        return _phase == Phase::TxWait;
    }
    bus::EndState ending() const
    {
        return _ending;
    }
    error::error_t endingError() const
    {
        return _ending_error;
    }

private:
    service::ServiceResult stopFailed(error::error_t ending_error)
    {
        _ending       = bus::EndState::Stuck;
        _ending_error = ending_error;
        // Payload completion precedes the final STOP. A failed STOP must not
        // discard received data; STOP-before-read still belongs to the operation.
        if (_phase == Phase::Stop && !_stop_after_error) {
            _phase = Phase::Done;
            return service::ServiceResult::Done;
        }
        fail(_stop_after_error ? _error : ending_error);
        return service::ServiceResult::Error;
    }
    bool haveTx() const
    {
        return _src != nullptr && _tx_remaining > 0 && !_src->eof();
    }
    bool haveRx() const
    {
        return _dst != nullptr && _rx_remaining > 0;
    }
    void fail(error::error_t err)
    {
        _error = err;
        _phase = Phase::Error;
    }
    uint8_t addressByte(bool read_bit) const
    {
        return static_cast<uint8_t>((_cfg.address << 1) | (read_bit ? 1 : 0));
    }
    void beginAddress(bool read_bit, service::fast_tick_t now_tick, Phase phase)
    {
        _ending = bus::EndState::Unknown;
        _phase  = phase;
        _transaction.beginAddress(_lines, _timing, addressByte(read_bit), now_tick);
    }
    void beginStop(service::fast_tick_t now_tick)
    {
        _phase = Phase::Stop;
        _transaction.beginStop(_lines, _timing, now_tick);
    }
    void reserveSyncChunk()
    {
        _next_rx      = {};
        auto reserved = _dst->reserve(_rx_remaining);
        if (!reserved.has_value()) {
            _error = reserved.error();
        } else {
            _next_rx = reserved->first(_rx_remaining);
            if (!_next_rx.size && !_dst->closed() && !_totals.rx) _error = error::error_t::WOULD_BLOCK;
        }
    }

    void beginReadAddress(service::fast_tick_t now_tick)
    {
        if (_synchronous_rx) {
            reserveSyncChunk();
            if (!_next_rx.size) {
                if (_ending == bus::EndState::NotRun) {
                    _phase = error::isError(_error) ? Phase::Error : Phase::Done;
                    return;
                }
                _stop_after_error = error::isError(_error);
                beginStop(now_tick);
                return;
            }
        }
        beginAddress(true, now_tick, Phase::AddressRead);
    }

    void finishSyncChunk()
    {
        _next_rx       = {};
        auto committed = _dst->commit(_active_rx_len);
        if (!committed.has_value()) {
            _error = committed.error();
        } else {
            const bool unbounded = _rx_remaining == SIZE_MAX;
            _rx_remaining -= _active_rx_len;
            _totals.rx += _active_rx_len;
            if (!unbounded && _rx_remaining && !_dst->closed()) reserveSyncChunk();
        }
        // The slave may already drive the next data bit after an ACK. NACK
        // this byte before STOP whenever the Sink has no further storage.
        _transaction.setPendingAck(_next_rx.size != 0);
    }

    void startInitial(service::fast_tick_t now_tick)
    {
        if (!_header.size && !haveTx() && !haveRx()) {
            beginAddress(false, now_tick, Phase::AddressWrite);
            return;
        }
        if (_header.size || haveTx()) {
            beginAddress(false, now_tick, Phase::AddressWrite);
            return;
        }
        beginReadAddress(now_tick);
    }
    service::ServiceResult advanceAfterDone(service::fast_tick_t now_tick)
    {
        switch (_phase) {
            case Phase::AddressWrite:
                if (!_header.size && !haveTx() && !haveRx()) {
                    beginStop(now_tick);
                    return service::ServiceResult::Progress;
                }
                if (_header.size) {
                    _phase = Phase::Prefix;
                    _transaction.beginWriteBuffer(_lines, _timing, _header.data, _header.size, now_tick);
                    return service::ServiceResult::Progress;
                }
                return beginNextTxOrRead(now_tick);
            case Phase::Prefix:
                return beginNextTxOrRead(now_tick);
            case Phase::Tx: {
                auto advanced = _src->advance(_active_tx_len);
                if (!advanced.has_value()) {
                    return beginStopAfterError(advanced.error(), now_tick);
                }
                _tx_remaining -= _active_tx_len;
                _totals.tx += _active_tx_len;
                _active_tx_len = 0;
                return beginNextTxOrRead(now_tick);
            }
            case Phase::StopBeforeRead:
                beginReadAddress(now_tick);
                return service::ServiceResult::Progress;
            case Phase::AddressRead:
                _phase = Phase::RxReserve;
                return service::ServiceResult::Progress;
            case Phase::Rx: {
                if (_synchronous_rx) {
                    if (_next_rx.size) {
                        _phase = Phase::RxReserve;
                    } else {
                        _stop_after_error = error::isError(_error);
                        beginStop(now_tick);
                    }
                    return service::ServiceResult::Progress;
                }
                auto committed = _dst->commit(_active_rx_len);
                if (!committed.has_value()) {
                    return beginStopAfterError(committed.error(), now_tick);
                }
                _rx_remaining -= _active_rx_len;
                _totals.rx += _active_rx_len;
                _active_rx_len = 0;
                if (_rx_remaining > 0 && !_dst->closed()) {
                    _phase = Phase::RxReserve;
                    return service::ServiceResult::Progress;
                }
                beginStop(now_tick);
                return service::ServiceResult::Progress;
            }
            case Phase::Stop:
                _ending = bus::EndState::Released;
                if (_stop_after_error) {
                    _phase = Phase::Error;
                    return service::ServiceResult::Error;
                }
                _phase = Phase::Done;
                return service::ServiceResult::Done;
            case Phase::Idle:
            case Phase::TxWait:
            case Phase::RxReserve:
            case Phase::Done:
            case Phase::Error:
                break;
        }
        return service::ServiceResult::Idle;
    }
    service::ServiceResult beginNextTxOrRead(service::fast_tick_t now_tick)
    {
        if (haveTx()) {
            auto peeked = _src->peek(_tx_remaining);
            if (!peeked.has_value()) {
                return beginStopAfterError(peeked.error(), now_tick);
            }
            auto span = peeked.value().first(_tx_remaining);
            if (span.size > 0) {
                _active_tx_len = span.size;
                _phase         = Phase::Tx;
                _transaction.beginWriteBuffer(_lines, _timing, span.data, span.size, now_tick);
                return service::ServiceResult::Progress;
            }
            if (!_src->closed()) {
                if (!haveRx() && data::detail::SourceReadiness::awaitsRefill(*_src)) {
                    _phase = Phase::TxWait;
                    return service::ServiceResult::Idle;
                }
                // Transactional underflow policy (spec/design/i2c.md
                // §backend 実装 seam): an empty peek from a producer that
                // is still attached is a stall, not a natural short
                // transfer -- falling through here would put a silently
                // truncated write on the wire and report success. ADDR|W
                // (and any sent chunks) are already out, so terminate the
                // open transaction with STOP before reporting the error
                // (§master 側の終端責務).
                return beginStopAfterError(error::error_t::BUFFER_UNDERFLOW, now_tick);
            }
        }
        if (haveRx()) {
            if ((_header.size || _totals.tx > 0) && !_cfg.use_restart) {
                _phase = Phase::StopBeforeRead;
                _transaction.beginStop(_lines, _timing, now_tick);
                return service::ServiceResult::Progress;
            }
            beginReadAddress(now_tick);
            return service::ServiceResult::Progress;
        }
        beginStop(now_tick);
        return service::ServiceResult::Progress;
    }
    service::ServiceResult beginReadChunk(service::fast_tick_t now_tick)
    {
        auto reserved = _synchronous_rx ? result_t<data::DataSpan>{_next_rx} : _dst->reserve(_rx_remaining);
        if (!reserved.has_value()) {
            return beginStopAfterError(reserved.error(), now_tick);
        }
        auto span = reserved.value().first(_rx_remaining);
        if (span.size == 0) {
            // An empty reserve is "no progress right now", not the end of
            // the read (spec/design/data_io.md SSink): a sink that is not
            // closed may lend again after it drains. The address phase is
            // complete and the master has not clocked data yet, so waiting
            // in RxReserve is safe; only a closed sink ends the read here
            // as a short success.
            if (!_dst->closed()) {
                _phase = Phase::RxReserve;
                return service::ServiceResult::Idle;
            }
            beginStop(now_tick);
            return service::ServiceResult::Progress;
        }
        // `_rx_remaining` tracks the total unread byte count across
        // chunks; only advanceAfterDone()'s Phase::Rx case decrements it
        // (by `_active_rx_len`). A short `reserve()` (e.g. a ring buffer
        // near wrap) must not shrink the total, or the re-chunk loop
        // below `_rx_remaining > 0` can never trigger and the read is
        // silently truncated. NACK only the chunk that exhausts
        // `_rx_remaining` -- a mid-stream chunk must ACK so the slave
        // keeps sending. `_rx_remaining == SIZE_MAX` is the established
        // "no explicit cap, take whatever the Sink offers" sentinel
        // (mirrors slave.inl's `peek(SIZE_MAX)` use): there is no real
        // total to chunk toward, so the single `reserve()` above already
        // defines the whole read and must NACK its last byte.
        _active_rx_len       = span.size;
        const bool last_nack = (span.size == _rx_remaining) || (_rx_remaining == SIZE_MAX);
        _phase               = Phase::Rx;
        _transaction.beginReadBuffer(_lines, _timing, span.data, span.size, last_nack, now_tick);
        return service::ServiceResult::Progress;
    }
    service::ServiceResult beginStopAfterError(error::error_t err, service::fast_tick_t now_tick)
    {
        _error            = err;
        _stop_after_error = true;
        beginStop(now_tick);
        return service::ServiceResult::Progress;
    }

    PinMasterLineDriver _lines;
    i2c::MasterAccessConfig _cfg;  // Initialized from the caller by the only constructor.
    uint8_t _prefix[i2c::TransferDesc::PREFIX_CAPACITY]{};
    data::ConstDataSpan _header{};
    data::Source* _src    = nullptr;
    data::Sink* _dst      = nullptr;
    size_t _tx_remaining  = 0;
    size_t _rx_remaining  = 0;
    size_t _active_tx_len = 0;
    size_t _active_rx_len = 0;
    detail::MasterTiming _timing;
    bool _synchronous_rx;
    data::DataSpan _next_rx{};
    service::fast_tick_t _svc_now = 0;  // private virtual clock (ctx.elapsed accumulation)
    detail::MasterTransactionService _transaction;
    bus::TransferTotals _totals{};
    error::error_t _error        = error::error_t::OK;
    Phase _phase                 = Phase::Idle;
    bool _stop_after_error       = false;
    bus::EndState _ending        = bus::EndState::NotRun;
    error::error_t _ending_error = error::error_t::OK;
};

}  // namespace impl_software
}  // anonymous namespace

result_t<bus::WaitFor> Bus_software::maxStallLimit() const
{
    return impl_software::detail::maximumStallForClock();
}

IBus::StallLimitQuery Bus_software::dynamicStallLimitQuery() const
{
    return &impl_software::detail::maximumStallForClock;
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

    // The portable config uses the single gpio_number_t path. Resolve through
    // the creation-domain GPIOGroup with the CHECKED
    // `tryGetPin` — the pin numbers are caller input, so a bad value
    // must come back through the expected path, not the assert/UB
    // fast path of `getPin`. Cache the resulting `Pin` into
    // `_pin_scl` / `_pin_sda` so the transfer hot path skips the lookup.
    if (config.pin_scl < 0 || config.pin_sda < 0) {
        LHAL_LOGW("i2c", "Set both SDA and SCL pins for software I2C");
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto scl_pin = resources.gpio->tryGetPin(config.pin_scl);
    auto sda_pin = resources.gpio->tryGetPin(config.pin_sda);
    if (!scl_pin.has_value() || !sda_pin.has_value()) {
        LHAL_LOGW("i2c", "Use SDA and SCL pins exposed by this HAL");
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    _config                  = config;
    _pin_scl                 = scl_pin.value();
    _pin_sda                 = sda_pin.value();
    const auto configureLine = [](gpio::Pin pin) {
        auto mode = pin.setMode(types::gpio_mode_t::OutputOpenDrainPullup);
        if (!mode.has_value() && mode.error() == error::error_t::UNSUPPORTED) {
            // A provider may have open-drain output but no internal pull-up.
            return pin.setMode(types::gpio_mode_t::OutputOpenDrain);
        }
        return mode;
    };
    // Preload open-drain latches high before switching directions to avoid a
    // spurious low glitch (START/STOP) on an idle bus.
    _pin_scl.writeHigh();
    _pin_sda.writeHigh();
    auto mode = configureLine(_pin_scl);
    if (!mode.has_value()) {
        (void)teardown();
        return mode;
    }
    mode = configureLine(_pin_sda);
    if (!mode.has_value()) {
        (void)teardown();
        return mode;
    }
    lhal::v2::runtime::delayUs(5);
    // If a slave was cut off mid-read and holds SDA low while SCL is free,
    // clock it until it releases SDA (up to 9 clocks) and end with START+STOP.
    // Leave already-released lines idle without emitting an extra clock or STOP.
    if (!_pin_sda.read() && _pin_scl.read()) {
        constexpr uint32_t kHalfPeriodUs = 5;  // 100 kHz
        constexpr int kMaxClocks         = 9;  // Eight data bits plus ACK.
        bool scl_dropped                 = false;
        for (int i = 0; i < kMaxClocks && !_pin_sda.read(); ++i) {
            _pin_scl.writeLow();
            lhal::v2::runtime::delayUs(kHalfPeriodUs);
            _pin_scl.writeHigh();
            lhal::v2::runtime::delayUs(kHalfPeriodUs);
            if (!_pin_scl.read()) {
                scl_dropped = true;
                break;  // Clock held low externally: stop without START+STOP.
            }
        }
        if (!scl_dropped && _pin_sda.read() && _pin_scl.read()) {
            // The high bit may be data; START+STOP with SCL high ends the read.
            _pin_sda.writeLow();
            lhal::v2::runtime::delayUs(kHalfPeriodUs);
            _pin_sda.writeHigh();
            lhal::v2::runtime::delayUs(kHalfPeriodUs);
        }
    }
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
}

Bus_software::~Bus_software()
{
    (void)teardown();
}

result_t<void> Bus_software::teardown(void)
{
    auto cleared = clearTransferState();
    if (!cleared.has_value()) {
        return lhal::v2::make_unexpected(cleared.error());
    }
    _pin_scl = {};
    _pin_sda = {};
    recordEffectiveFrequency(0);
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

result_t<void> Bus_software::clearTransferState(void)
{
    auto unregistered = unregisterTransferService();
    if (!unregistered.has_value()) {
        return lhal::v2::make_unexpected(unregistered.error());
    }
    // The gate publishes visibility, not lifetime: deleting the state is
    // safe only after unregisterTransferService() (synchronous
    // ServiceRunner::remove()) guarantees no further serviceImpl call.
    delete static_cast<impl_software::TransferState*>(_transfer_state);
    _transfer_state = nullptr;
    _transfer_owner = nullptr;
    _transfer_error = error::error_t::OK;
    _transfer_totals.clear();
    _transfer_gate.reset();
    _stream_pump = {};
    return {};
}

service::ServiceResult Bus_software::serviceTransfer(const service::ServiceContext& ctx)
{
    using GateState = service::CompletionGate::State;
    auto* state     = static_cast<impl_software::TransferState*>(_transfer_state);
    const auto gate = _transfer_gate.state();
    if (gate != GateState::Busy) {
        auto unregistered = unregisterTransferService();
        if (!unregistered.has_value()) {
            _transfer_error = unregistered.error();
            return service::ServiceResult::Error;
        }
        return gate == GateState::Error ? service::ServiceResult::Error : service::ServiceResult::Done;
    }

    auto result            = state->service(ctx);
    _transfer_ending       = state->ending();
    _transfer_ending_error = state->endingError();
    // Terminal order matters: finish() must precede unregisterTransferService().
    // Once _transfer_registered is cleared, a concurrent teardown
    // (teardown/dtor/init) skips the synchronous remove() and may delete the
    // state and reset the gate -- a finish() issued after that would write
    // freed/cleared storage. Publishing first keeps every write to this object
    // inside the window the teardown's remove() still waits for.
    // unregisterTransferService() cannot change the terminal outcome here:
    // a registered transfer runs as ServiceRunner's current writer, whose
    // remove() is an infallible direct write; an unregistered sole-pumper
    // takes the idempotent no-op path. Keep finish() a single terminal
    // transition and never rewrite payload after its release publication.
    if (result == service::ServiceResult::Error) {
        _transfer_error = state->error();
        _transfer_gate.finish(GateState::Error);
        (void)unregisterTransferService();
    } else if (result == service::ServiceResult::Done || state->done()) {
        _transfer_totals = state->totals();
        _transfer_gate.finish(GateState::Done);
        (void)unregisterTransferService();
        return service::ServiceResult::Done;
    }
    return result;
}

result_t<void> Bus_software::recoverAccessBackend(const bus::OperationRuntime&)
{
    // A STOP interrupted by a low SCL can leave us driving SDA low.
    // Release SDA only after SCL is high so that recovery completes the STOP.
    _pin_scl.writeHigh();
    if (!_pin_scl.read()) return lhal::v2::make_unexpected(error::error_t::I2C_BUS_ERROR);
    _pin_sda.writeHigh();
    if (!_pin_sda.read()) return lhal::v2::make_unexpected(error::error_t::I2C_BUS_ERROR);
    return {};
}

result_t<void> Bus_software::transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                             const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                             data::Sink* dst, size_t rx_len)
{
    return startTransferInternal(context, desc, src, tx_len, dst, rx_len, true);
}

result_t<void> Bus_software::startStreamTxBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                  const i2c::TransferDesc& desc, data::Source* src, size_t tx_len)
{
    // Stream TX stays unregistered from ServiceRunner so the caller's poll loop
    // is the sole consumer of the receive Source (no cross-task race with
    // auto-run and no recursive runOnce deadlock during Hello/abort).
    return startTransferInternal(context, desc, src, tx_len, nullptr, 0, false);
}

result_t<void> Bus_software::startTransferInternal(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                   data::Sink* dst, size_t rx_len, bool register_service)
{
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;
    auto waited     = waitTransferBackend(context);
    if (!waited.has_value()) {
        return lhal::v2::make_unexpected(waited.error());
    }
    context.runtime.ending = bus::EndState::NotRun;
    auto* scl              = &_pin_scl;
    auto* sda              = &_pin_sda;
    if (!scl->isValid() || !sda->isValid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // This bit-bang master drives 7-bit addressing only: reject a 10-bit
    // request instead of silently truncating the address (which would
    // address the wrong device). Same degradation as the espidf gen4
    // backend.
    if (cfg.address > (cfg.address_is_10bit ? 0x03ffu : 0x007fu)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (cfg.address_is_10bit) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto timing_config   = cfg;
    const auto admission = bus::remainingWait(context.runtime, service::sharedNowUs());
    if (!admission.forever() && admission.microseconds() == 0) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    if (desc.isIndependentProbe()) timing_config.stall_limit.reset();
    auto timing = impl_software::detail::MasterTiming::fromConfig(timing_config);
    if (!timing.has_value()) {
        return lhal::v2::make_unexpected(timing.error());
    }
    const auto service_timing = impl_software::serviceTimingToTicks(*timing);
    _transfer_state           = new (std::nothrow) impl_software::TransferState{
        *scl, *sda, cfg, desc, src, tx_len, dst, rx_len, service_timing, context.runtime.stop_on_rx_backpressure};
    if (_transfer_state == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    const uint64_t tick_hz = service::fastTickFrequencyHz();
    const uint64_t period  = static_cast<uint64_t>(service_timing.half_period) * 2u;
    recordEffectiveFrequency(period != 0 ? static_cast<uint32_t>(tick_hz / period) : timing_config.freq);
    _transfer_owner = owner;
    _transfer_error = error::error_t::OK;
    _transfer_totals.clear();
    _transfer_gate.arm();

    // First poll: a fresh stream has no previous reading to vouch for, so
    // elapsed starts at 0; local_tick anchors any intra-call spin (none in
    // this backend, but the contract is uniform).
    auto first                   = serviceTransfer(service::ServiceContext{0, impl_software::serviceNowTick()});
    context.runtime.ending       = _transfer_ending;
    context.runtime.ending_error = _transfer_ending_error;
    if (first == service::ServiceResult::Error) {
        const auto err = _transfer_error;
        auto cleared   = clearTransferState();
        if (!cleared.has_value()) {
            return lhal::v2::make_unexpected(cleared.error());
        }
        return lhal::v2::make_unexpected(err);
    }
    if (owner == nullptr) {
        auto done = waitTransferBackend(context);
        if (!done.has_value()) {
            return lhal::v2::make_unexpected(done.error());
        }
        return {};
    }
    if (register_service && _transfer_gate.busy()) {
        _transfer_registered.store(true, std::memory_order_relaxed);
        auto added = localResources().services->add(*this);
        if (!added.has_value()) {
            auto cleared = clearTransferState();
            _pin_scl.writeHigh();
            _pin_sda.writeHigh();
            if (!cleared.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = cleared.error();
                return lhal::v2::make_unexpected(cleared.error());
            }
            if (!_pin_scl.read() || !_pin_sda.read()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = error::error_t::I2C_BUS_ERROR;
            } else {
                context.runtime.ending = bus::EndState::Released;
            }
            return lhal::v2::make_unexpected(added.error());
        }
    }
    return {};
}

result_t<bus::TransferTotals> Bus_software::waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context)
{
    auto result = [&]() -> result_t<bus::TransferTotals> {
        auto* owner     = &bus::OperationSlot::contextOwner(context);
        const auto& cfg = context.config;
        (void)cfg;
        using GateState = service::CompletionGate::State;
        if (_transfer_gate.state() != GateState::Idle && _transfer_owner != owner) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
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
                // this thread can never poll the same TransferState concurrently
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
        if (_transfer_gate.state() == GateState::Error) {
            const auto err = _transfer_error;
            auto cleared   = clearTransferState();
            if (!cleared.has_value()) {
                return lhal::v2::make_unexpected(cleared.error());
            }
            return lhal::v2::make_unexpected(err);
        }
        const auto totals = _transfer_totals;
        auto cleared      = clearTransferState();
        if (!cleared.has_value()) {
            return lhal::v2::make_unexpected(cleared.error());
        }
        return totals;
    }();
    context.runtime.ending       = _transfer_ending;
    context.runtime.ending_error = _transfer_ending_error;
    return result;
}

bool Bus_software::transferBusyBackend(bus::OperationContext<i2c::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    return _transfer_gate.busy() && _transfer_owner == owner;
}

result_t<detail::StreamTxPollState> Bus_software::streamTxPollBackend(
    bus::OperationContext<i2c::MasterAccessConfig>& context)
{
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    using GateState = service::CompletionGate::State;
    if (_transfer_gate.state() != GateState::Idle && _transfer_owner != owner) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (!_transfer_gate.busy()) {
        return detail::StreamTxPollState::Drained;
    }
    // Honor the bit-bang half-period schedule within a bounded per-poll time
    // slice so wire clock speed tracks cfg.freq rather than the server poll
    // cadence, while still yielding frequently for incoming Data frames.
    constexpr uint64_t kPollBudgetUs = 200u;
    const uint64_t start_us          = service::sharedNowUs();
    for (;;) {
        const auto s = service::sampleTickWithDomain();
        (void)serviceTransfer(service::ServiceContext{_stream_pump.step(s.tick, s.domain), s.tick});
        if (!_transfer_gate.busy()) {
            return detail::StreamTxPollState::Drained;
        }
        const auto* state = static_cast<const impl_software::TransferState*>(_transfer_state);
        if (state != nullptr && state->waitingForInput()) {
            return detail::StreamTxPollState::WaitingForInput;
        }
        if (service::sharedNowUs() - start_us >= kPollBudgetUs) {
            return detail::StreamTxPollState::Active;
        }
    }
}

}  // namespace lhal::v2::i2c

#endif
