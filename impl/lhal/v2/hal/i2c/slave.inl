// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_I2C_SLAVE_INL_
#define LHAL_HAL_V2_I2C_SLAVE_INL_

#include "lhal/v2/hal/i2c/slave.hpp"
#include "lhal/v2/hal/i2c/slave_accessor.hpp"

namespace lhal::v2::i2c {

void SlaveRegMapAccessor::beginExchange(void)
{
    _pointer_set  = false;
    _write_offset = 0;
}

void SlaveRegMapAccessor::ingest(data::ConstDataSpan src)
{
    if (src.data == nullptr) {
        return;
    }
    for (size_t i = 0; i < src.size; ++i) {
        const uint8_t b = src.data[i];
        if (!_pointer_set) {
            _pointer     = b;
            _pointer_set = true;
        } else {
            writeByte(static_cast<uint8_t>(_pointer + _write_offset), b);
            ++_write_offset;
        }
    }
}

size_t SlaveRegMapAccessor::composeReply(data::DataSpan dst, size_t offset)
{
    if (dst.data == nullptr) {
        return 0;
    }
    for (size_t i = 0; i < dst.size; ++i) {
        dst.data[i] = readByte(static_cast<uint8_t>(_pointer + offset + i));
    }
    return dst.size;
}

uint8_t SlaveRegMapAccessor::readByte(uint8_t reg) const
{
    return regMapReadByte(_reg_file, reg, _on_read, _on_read_ctx);
}

void SlaveRegMapAccessor::writeByte(uint8_t reg, uint8_t value)
{
    regMapWriteByte(_reg_file, reg, value, _on_write, _on_write_ctx);
}

result_t<void> ScopedSlaveServiceRegistration::registerTo(service::ServiceRunner &runner, ISlaveBus &driver)
{
    release();
    auto *svc = driver.service();
    if (svc == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto added = runner.add(*svc);
    if (!added.has_value()) {
        return lhal::v2::make_unexpected(added.error());
    }
    _runner  = &runner;
    _service = svc;
    return {};
}

void ScopedSlaveServiceRegistration::release()
{
    if (_runner != nullptr && _service != nullptr) {
        // release() is also used by the destructor and move assignment, which
        // cannot report teardown errors. Explicit registerTo() still reports
        // the exact registration error.
        (void)_runner->remove(*_service);
    }
    _runner  = nullptr;
    _service = nullptr;
}

bool ScopedSlaveServiceRegistration::registered() const
{
    return _runner != nullptr && _service != nullptr;
}

result_t<void> SlaveBus_software::init(SlaveLineDriver &lines, const SlaveBusConfig &config)
{
    // No pin of the local device is resolved here, so this entry does not
    // wait for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto locked = _queued_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock unlock{_queued_mutex};

    if (_queued_active || _queued_frame_active || _queued_detached.load(std::memory_order_acquire)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (config.address_is_10bit || config.address > 0x7F) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (config.tx_underrun.mode == TxUnderrun::Stretch &&
        (!config.tx_underrun.stretch_limit.representable() ||
         config.tx_underrun.stretch_limit.microseconds() > static_cast<uint64_t>(UINT32_MAX / 1000u))) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    _lines  = &lines;
    _config = config;
    resetProtocol();
    _queued_active   = false;
    _queued_accessor = nullptr;
    _queued_context  = nullptr;
    return markInitializationSucceeded(false);
}

result_t<void> SlaveBus_software::init(const SlaveBusConfig &cfg)
{
    (void)cfg;
    return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
}

result_t<void> SlaveBus_software::teardownBackend(void)
{
    auto locked = _queued_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock unlock{_queued_mutex};

    const bool detached = _queued_detached.load(std::memory_order_acquire);
    if (_queued_active && !detached) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (_lines != nullptr) {
        _lines->pullSdaLow(false);
        _lines->pullSclLow(false);
    }
    resetProtocol();
    _lines           = nullptr;
    _queued_active   = false;
    _queued_closing  = false;
    _queued_accessor = nullptr;
    _queued_context  = nullptr;
    _queued_detached.store(false, std::memory_order_release);
    return {};
}

bus::CloseOutcome SlaveBus_software::closeBackend(void)
{
    auto closed = teardownBackend();
    if (closed.has_value()) {
        return bus::CloseOutcome::success();
    }
    return bus::CloseOutcome::noMutation(closed.error());
}

service::IService *SlaveBus_software::service()
{
    return this;
}

result_t<void> SlaveBus_software::beginOperationBackend(bus::OperationContext<SlaveAccessConfig> &context)
{
    const uint32_t remaining = bus::remainingTimeout(context.runtime, service::sharedNowUs());
    auto locked              = _queued_mutex.lock(remaining);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock unlock{_queued_mutex};

    if (context.config.tx_mode == slave::QueueMode::Frame) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_lines == nullptr || _queued_active || _queued_detached.load(std::memory_order_acquire)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }

    auto &queued = static_cast<SlaveAccessor &>(operationOwner(context));
    if (queued.backendTxQueue().mode() != slave::QueueMode::Byte) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    _queued_accessor         = &queued;
    _queued_context          = &context;
    _queued_active           = true;
    _queued_closing          = false;
    _queued_frame_active     = false;
    _queued_frame_dropping   = false;
    _queued_segment_active   = false;
    _queued_segment_details  = true;
    _queued_tx_from_queue    = false;
    _queued_tx_fill_selected = false;
    _queued_frame_underrun   = false;
    _state                   = State::Idle;
    _is_address              = true;
    _matched                 = false;
    _stretching              = false;
    _lines->pullSdaLow(false);
    _lines->pullSclLow(false);
    _prev_scl = _lines->readScl();
    _prev_sda = _lines->readSda();
    return {};
}

bus::EndResult SlaveBus_software::endOperationBackend(bus::OperationContext<SlaveAccessConfig> &context,
                                                      const bus::OperationRuntime &close_budget)
{
    constexpr uint32_t kInternalMutexWaitMs = 50;
    auto &accessor                          = operationOwner(context);
    service::SpinBackoff backoff;
    for (;;) {
        const uint32_t remaining = bus::remainingTimeout(close_budget, service::sharedNowUs());
        auto locked              = _queued_mutex.lock(kInternalMutexWaitMs);
        if (!locked.has_value()) {
            _queued_detached.store(true, std::memory_order_release);
            markAccessBroken();
            // Wait up to kInternalMutexWaitMs for an in-flight service tick to
            // observe _queued_detached and exit before returning to the caller.
            bus::OperationRuntime drain_budget;
            drain_budget.begin(service::sharedNowUs(), bus::WaitFor::ms(kInternalMutexWaitMs),
                               bus::OperationMode::Slave);
            drain_budget.beginClose();
            service::SpinBackoff drain_backoff;
            while (_service_in_flight.load(std::memory_order_acquire) != 0 &&
                   bus::remainingTimeout(drain_budget, service::sharedNowUs()) != 0) {
                drain_backoff.step();
            }
            return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, locked.error());
        }
        if (!_queued_active || _queued_accessor != &accessor || _queued_context != &context) {
            auto unlocked = _queued_mutex.unlock();
            if (!unlocked.has_value()) {
                markAccessBroken();
                return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::Stuck, unlocked.error());
            }
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }

        _queued_closing = true;
        if (!_queued_frame_active) {
            _queued_active           = false;
            _state                   = State::Idle;
            _is_address              = true;
            _matched                 = false;
            _stretching              = false;
            _queued_tx_from_queue    = false;
            _queued_tx_fill_selected = false;
            _queued_accessor         = nullptr;
            _queued_context          = nullptr;
            _lines->pullSdaLow(false);
            _lines->pullSclLow(false);
            auto unlocked = _queued_mutex.unlock();
            if (!unlocked.has_value()) {
                markAccessBroken();
                return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, unlocked.error());
            }
            return bus::EndResult::released();
        }

        if (remaining == 0) {
            finishQueuedFrame(slave::FrameFlags::Begin | slave::FrameFlags::End | slave::FrameFlags::Aborted |
                                  slave::FrameFlags::Truncated,
                              error::error_t::TIMEOUT_ERROR);
            _queued_active           = false;
            _state                   = State::Idle;
            _is_address              = true;
            _matched                 = false;
            _stretching              = false;
            _queued_tx_from_queue    = false;
            _queued_tx_fill_selected = false;
            _queued_accessor         = nullptr;
            _queued_context          = nullptr;
            _lines->pullSdaLow(false);
            _lines->pullSclLow(false);
            auto unlocked = _queued_mutex.unlock();
            if (!unlocked.has_value()) {
                markAccessBroken();
                return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck, unlocked.error());
            }
            return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
        }
        auto unlocked = _queued_mutex.unlock();
        if (!unlocked.has_value()) {
            markAccessBroken();
            return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, unlocked.error());
        }
        backoff.step();
    }
}

size_t SlaveBus_software::masterAckCount() const
{
    return _master_ack_count;
}

bool SlaveBus_software::masterAckAt(size_t index) const
{
    return (index < _master_ack_count) ? _master_acks[index] : false;
}

size_t SlaveBus_software::stopCount() const
{
    return _stop_count;
}

service::ServicePoll SlaveBus_software::serviceImpl(const service::ServiceContext &ctx)
{
    if (!_queued_mutex.lock(0).has_value()) {
        return service::ServiceResult::Progress;
    }
    runtime::ScopedUnlock unlock{_queued_mutex};
    struct ServiceFlightGuard {
        std::atomic<uint32_t> &counter;
        explicit ServiceFlightGuard(std::atomic<uint32_t> &c) : counter{c}
        {
            counter.fetch_add(1, std::memory_order_acq_rel);
        }
        ~ServiceFlightGuard()
        {
            counter.fetch_sub(1, std::memory_order_acq_rel);
        }
    } flight_guard{_service_in_flight};
    if (_queued_detached.load(std::memory_order_acquire)) {
        if (_lines != nullptr) {
            _lines->pullSdaLow(false);
            _lines->pullSclLow(false);
        }
        resetProtocol();
        _queued_active   = false;
        _queued_closing  = false;
        _queued_accessor = nullptr;
        _queued_context  = nullptr;
        return service::ServiceResult::Idle;
    }
    if (_lines == nullptr) {
        return service::ServiceResult::Idle;
    }
    // Private virtual timeline for the stretch budget; gap-drop only makes
    // the stretch last longer (slave keeps waiting), which is the safe side.
    _svc_now += ctx.elapsed;

    const bool scl = _lines->readScl();
    const bool sda = _lines->readSda();

    auto result = service::ServiceResult::Idle;
    if (_prev_scl && _prev_sda && !sda) {
        startCondition();
        result = service::ServiceResult::Progress;
    }

    if (_state == State::WaitTx) {
        if (txAvailableForCurrent() || stretchExpired(_svc_now)) {
            _lines->pullSclLow(false);
            _stretching = false;
            _state      = State::Transmit;
            _bit_count  = 0;
            driveTxBit();
            result = service::ServiceResult::Progress;
        }
    }

    if (!_prev_scl && scl && _state == State::Receive) {
        _byte = static_cast<uint8_t>((_byte << 1) | (sda ? 1 : 0));
        ++_bit_count;
        if (_bit_count == 8) {
            if (_is_address) {
                const uint8_t addr = _byte >> 1;
                // Address acceptance exists only inside a queued Access -- the
                // comparator is parked (never matches) outside one.
                const bool queued_accept = _queued_active && (!_queued_closing || _queued_frame_active);
                _matched                 = (addr == _config.address) && queued_accept;
                _read_phase              = (_byte & 1) != 0;
                if (_matched) {
                    if (beginQueuedFrame()) {
                        beginQueuedSegment(_read_phase ? I2cFrameDirection::Read : I2cFrameDirection::Write);
                    }
                }
                _drive_ack = _matched;
            } else {
                storeQueuedReceivedByte(_byte);
                _drive_ack = _matched && !_read_phase;
            }
            _state = State::AckSetup;
        }
        result = service::ServiceResult::Progress;
    }

    if (!_prev_scl && scl && _state == State::ReadMasterAck) {
        _master_ack = !sda;
        storeMasterAck(_master_ack);
        result = service::ServiceResult::Progress;
    }

    if (_prev_scl && !scl && _state == State::Transmit) {
        if (++_bit_count < 8) {
            driveTxBit();
        } else {
            completeQueuedTransmitByte();
            _lines->pullSdaLow(false);
            _state = State::ReadMasterAck;
        }
        result = service::ServiceResult::Progress;
    } else if (_prev_scl && !scl && _state == State::ReadMasterAck) {
        if (_master_ack) {
            _bit_count = 0;
            if (_config.tx_underrun.mode == TxUnderrun::Stretch && !txAvailableForCurrent()) {
                beginStretch(_svc_now);
            } else {
                _state = State::Transmit;
                driveTxBit();
            }
        } else {
            _state = State::Ignore;
            _lines->pullSdaLow(false);
        }
        result = service::ServiceResult::Progress;
    } else if (_prev_scl && !scl && _state == State::AckSetup) {
        _lines->pullSdaLow(_drive_ack);
        _state = State::Ack;
        result = service::ServiceResult::Progress;
    } else if (_prev_scl && !scl && _state == State::Ack) {
        _lines->pullSdaLow(false);
        _byte      = 0;
        _bit_count = 0;
        if (_matched && _read_phase) {
            if (_config.tx_underrun.mode == TxUnderrun::Stretch && !txAvailableForCurrent()) {
                beginStretch(_svc_now);
            } else {
                _state = State::Transmit;
                driveTxBit();
            }
        } else {
            _is_address = false;
            _state      = _matched && !_read_phase ? State::Receive : State::Ignore;
        }
        result = service::ServiceResult::Progress;
    }

    if (_prev_scl && scl && !_prev_sda && sda) {
        stopCondition();
        result = service::ServiceResult::Progress;
    }

    _prev_scl = scl;
    _prev_sda = sda;
    return result;
}

void SlaveBus_software::resetProtocol()
{
    _state                      = State::Idle;
    _prev_scl                   = true;
    _prev_sda                   = true;
    _is_address                 = true;
    _matched                    = false;
    _read_phase                 = false;
    _drive_ack                  = false;
    _master_ack                 = false;
    _byte                       = 0;
    _bit_count                  = 0;
    _stop_count                 = 0;
    _master_ack_count           = 0;
    _stretching                 = false;
    _queued_frame               = I2cObservedFrameReservation{};
    _queued_frame_active        = false;
    _queued_frame_dropping      = false;
    _queued_segment_active      = false;
    _queued_segment_details     = true;
    _queued_tx_from_queue       = false;
    _queued_tx_fill_selected    = false;
    _queued_frame_underrun      = false;
    _queued_frame_id            = 0;
    _queued_frame_wire_bytes    = 0;
    _queued_frame_write_bytes   = 0;
    _queued_frame_dropped_bytes = 0;
    _queued_segment_offset      = 0;
    _queued_segment_length      = 0;
    _queued_segment_ordinal     = 0;
    for (size_t i = 0; i < kMaxObservedMasterAcks; ++i) {
        _master_acks[i] = false;
    }
    if (_lines != nullptr) {
        _lines->pullSdaLow(false);
        _lines->pullSclLow(false);
    }
}

void SlaveBus_software::startCondition()
{
    if (_queued_active && _queued_frame_active) {
        finishQueuedSegment();
    }
    _state      = State::Receive;
    _byte       = 0;
    _bit_count  = 0;
    _is_address = true;
    _matched    = false;
    _read_phase = false;
    _drive_ack  = false;
    _lines->pullSdaLow(false);
}

void SlaveBus_software::stopCondition()
{
    if (_queued_active && _queued_frame_active) {
        finishQueuedFrame(slave::FrameFlags::Begin | slave::FrameFlags::End, error::error_t::OK);
    }
    _state = State::Idle;
    ++_stop_count;
    _stretching = false;
    _lines->pullSdaLow(false);
    _lines->pullSclLow(false);
}

void SlaveBus_software::storeMasterAck(bool ack)
{
    if (_master_ack_count < kMaxObservedMasterAcks) {
        _master_acks[_master_ack_count++] = ack;
    }
}

bool SlaveBus_software::txAvailableForCurrent() const
{
    return _queued_active && _queued_accessor != nullptr && _queued_accessor->backendTxQueue().readable() != 0;
}

uint8_t SlaveBus_software::nextTxByte()
{
    if (_queued_active && _queued_accessor != nullptr) {
        auto bytes = _queued_accessor->backendTxQueue().peekBytes(1);
        if (bytes.has_value() && bytes->first.size != 0) {
            _queued_tx_from_queue    = true;
            _queued_tx_fill_selected = false;
            return static_cast<const uint8_t *>(bytes->first.data)[0];
        }
        _queued_tx_from_queue    = false;
        _queued_tx_fill_selected = true;
        return _config.tx_underrun.fill_byte;
    }
    return _config.tx_underrun.fill_byte;
}

bool SlaveBus_software::queuedAccepting() const
{
    return _queued_active && _queued_accessor != nullptr && _queued_context != nullptr;
}

bool SlaveBus_software::beginQueuedFrame()
{
    if (!queuedAccepting()) {
        return false;
    }
    if (_queued_frame_active) {
        return true;
    }

    _queued_frame_active        = true;
    _queued_frame_dropping      = false;
    _queued_segment_active      = false;
    _queued_segment_details     = true;
    _queued_frame_underrun      = false;
    _queued_tx_fill_selected    = false;
    _queued_frame_wire_bytes    = 0;
    _queued_frame_write_bytes   = 0;
    _queued_frame_dropped_bytes = 0;
    _queued_segment_offset      = 0;
    _queued_segment_length      = 0;
    _queued_segment_ordinal     = 0;
    ++_queued_frame_id;
    if (_queued_frame_id == 0) {
        ++_queued_frame_id;
    }

    if (_queued_context->config.rx_mode == slave::QueueMode::Frame) {
        auto begun = _queued_accessor->backendRxFrames().beginFrame();
        if (!begun.has_value()) {
            _queued_frame_dropping  = true;
            _queued_segment_details = false;
            if (begun.error() != error::error_t::WOULD_BLOCK && begun.error() != error::error_t::OUT_OF_RESOURCE) {
                publishQueuedEvent(slave::SlaveEvent::BusBroken);
            }
            return true;
        }
        _queued_frame = std::move(*begun);
    }
    return true;
}

void SlaveBus_software::beginQueuedSegment(I2cFrameDirection direction)
{
    if (!_queued_frame_active) {
        return;
    }
    _queued_segment_active    = true;
    _queued_segment_direction = direction;
    _queued_segment_offset    = _queued_frame_wire_bytes;
    _queued_segment_length    = 0;
}

void SlaveBus_software::finishQueuedSegment()
{
    if (!_queued_segment_active) {
        return;
    }
    if (!_queued_frame_dropping && _queued_segment_details &&
        _queued_context->config.rx_mode == slave::QueueMode::Frame) {
        I2cFrameSegment segment;
        segment.offset    = _queued_segment_offset;
        segment.length    = _queued_segment_length;
        segment.direction = _queued_segment_direction;
        if (_queued_segment_ordinal != 0) {
            segment.flags = I2cSegmentFlags::RepeatedStart;
        }
        auto appended = _queued_accessor->backendRxFrames().appendSegment(_queued_frame, segment);
        if (!appended.has_value()) {
            if (appended.error() == error::error_t::WOULD_BLOCK ||
                appended.error() == error::error_t::OUT_OF_RESOURCE) {
                _queued_segment_details = false;
            } else {
                (void)_queued_accessor->backendRxFrames().cancelFrame(_queued_frame);
                _queued_frame_dropping  = true;
                _queued_segment_details = false;
                publishQueuedEvent(slave::SlaveEvent::BusBroken);
            }
        }
    }
    ++_queued_segment_ordinal;
    _queued_segment_active = false;
}

void SlaveBus_software::finishQueuedFrame(slave::FrameFlags flags, error::error_t frame_error)
{
    if (!_queued_frame_active || _queued_accessor == nullptr || _queued_context == nullptr) {
        return;
    }
    finishQueuedSegment();
    if (_queued_frame_underrun) {
        flags |= slave::FrameFlags::Underrun;
    }

    slave::SlaveEvent events = slave::SlaveEvent::None;
    if (_queued_context->config.rx_mode == slave::QueueMode::Frame) {
        if (_queued_frame_dropping) {
            _queued_accessor->backendRecordDroppedFrame(_queued_frame_write_bytes);
            events |= slave::SlaveEvent::Overflow;
        } else {
            slave::FrameMetadata metadata;
            metadata.frame_id   = _queued_frame_id;
            metadata.wire_bytes = _queued_frame_wire_bytes;
            metadata.flags      = flags;
            metadata.error      = frame_error;
            auto committed      = _queued_accessor->backendRxFrames().commitFrame(_queued_frame, metadata);
            if (committed.has_value()) {
                events |= slave::SlaveEvent::FrameCompleted;
                if (_queued_accessor->readable() != 0) {
                    events |= slave::SlaveEvent::RxAvailable;
                }
            } else {
                _queued_accessor->backendRecordDroppedFrame(_queued_frame_write_bytes);
                events |= slave::SlaveEvent::Overflow | slave::SlaveEvent::BusBroken;
            }
        }
    } else {
        if (_queued_frame_dropped_bytes != 0) {
            _queued_accessor->backendRecordDroppedFrame(_queued_frame_dropped_bytes);
            events |= slave::SlaveEvent::Overflow;
        }
        events |= slave::SlaveEvent::FrameCompleted;
        if (_queued_accessor->readable() != 0) {
            events |= slave::SlaveEvent::RxAvailable;
        }
    }
    if (slave::any(flags & slave::FrameFlags::Aborted)) {
        events |= slave::SlaveEvent::FrameAborted;
    }
    publishQueuedEvent(events);

    _queued_frame            = I2cObservedFrameReservation{};
    _queued_frame_active     = false;
    _queued_frame_dropping   = false;
    _queued_segment_active   = false;
    _queued_segment_details  = true;
    _queued_tx_from_queue    = false;
    _queued_tx_fill_selected = false;
    _queued_frame_underrun   = false;
}

void SlaveBus_software::storeQueuedReceivedByte(uint8_t value)
{
    if (!_queued_frame_active || _queued_accessor == nullptr || _queued_context == nullptr) {
        return;
    }
    if (_queued_frame_wire_bytes != UINT32_MAX) {
        ++_queued_frame_wire_bytes;
    }
    if (_queued_frame_write_bytes != UINT32_MAX) {
        ++_queued_frame_write_bytes;
    }
    if (_queued_segment_length != UINT32_MAX) {
        ++_queued_segment_length;
    }

    result_t<size_t> stored = size_t{0};
    if (_queued_context->config.rx_mode == slave::QueueMode::Frame) {
        if (!_queued_frame_dropping) {
            stored = _queued_accessor->backendRxFrames().appendReceived(_queued_frame, {&value, 1});
            if (!stored.has_value() && stored.error() != error::error_t::WOULD_BLOCK &&
                stored.error() != error::error_t::OUT_OF_RESOURCE) {
                (void)_queued_accessor->backendRxFrames().cancelFrame(_queued_frame);
                _queued_frame_dropping  = true;
                _queued_segment_details = false;
                publishQueuedEvent(slave::SlaveEvent::BusBroken);
            }
        }
    } else {
        stored = _queued_accessor->backendWriteRx({&value, 1});
        if (!stored.has_value() || *stored == 0) {
            if (_queued_frame_dropped_bytes != UINT32_MAX) {
                ++_queued_frame_dropped_bytes;
            }
        }
    }
    if (stored.has_value() && *stored != 0) {
        publishQueuedEvent(slave::SlaveEvent::RxAvailable);
    } else if (!stored.has_value() && stored.error() == error::error_t::WOULD_BLOCK) {
        publishQueuedEvent(slave::SlaveEvent::Overflow);
    }
}

void SlaveBus_software::completeQueuedTransmitByte()
{
    if (!_queued_active || !_queued_frame_active || _queued_segment_direction != I2cFrameDirection::Read ||
        _queued_accessor == nullptr) {
        return;
    }
    if (_queued_frame_wire_bytes != UINT32_MAX) {
        ++_queued_frame_wire_bytes;
    }
    if (_queued_segment_length != UINT32_MAX) {
        ++_queued_segment_length;
    }
    if (_queued_tx_from_queue) {
        auto popped = _queued_accessor->backendTxQueue().popBytes(1);
        if (popped.has_value()) {
            publishQueuedEvent(slave::SlaveEvent::TxSpace);
        } else {
            publishQueuedEvent(slave::SlaveEvent::BusBroken);
        }
    } else if (_queued_tx_fill_selected) {
        _queued_frame_underrun = true;
        _queued_accessor->backendTxQueue().recordUnderrun();
        publishQueuedEvent(slave::SlaveEvent::Underrun);
    }
    _queued_tx_from_queue    = false;
    _queued_tx_fill_selected = false;
}

void SlaveBus_software::publishQueuedEvent(slave::SlaveEvent events)
{
    if (_queued_detached.load(std::memory_order_acquire) || _queued_accessor == nullptr || _queued_context == nullptr ||
        !slave::any(events)) {
        return;
    }
    _queued_accessor->backendEvents().publish(events, _queued_accessor->readable(), _queued_accessor->writable(),
                                              _queued_context->runtime.generation);
}

void SlaveBus_software::driveTxBit()
{
    if (_lines == nullptr) {
        return;
    }
    if (_bit_count == 0) {
        _tx_byte = nextTxByte();
    }
    const bool bit = (_tx_byte & (0x80u >> _bit_count)) != 0;
    _lines->pullSdaLow(!bit);
}

void SlaveBus_software::beginStretch(service::fast_tick_t now_tick)
{
    _state                 = State::WaitTx;
    _stretching            = true;
    _stretch_start         = now_tick;
    const uint64_t nsec    = _config.tx_underrun.stretch_limit.microseconds() * uint64_t{1000};
    const uint32_t clamped = nsec > static_cast<uint64_t>(UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(nsec);
    _stretch_budget =
        service::nsecToFastTickCeil(static_cast<service::tick_nsec_t>(clamped), service::fastTickFrequencyHz());
    _lines->pullSclLow(true);
    _lines->pullSdaLow(false);
}

bool SlaveBus_software::stretchExpired(service::fast_tick_t now_tick) const
{
    return _stretching && service::elapsedTicks(now_tick, _stretch_start) >= _stretch_budget;
}

void SlaveBus_software::resumeStretchIfReady()
{
    if (_stretching && txAvailableForCurrent() && _lines != nullptr) {
        _stretching = false;
        _lines->pullSclLow(false);
    }
}

}  // namespace lhal::v2::i2c

#endif  // LHAL_HAL_V2_I2C_SLAVE_INL_
