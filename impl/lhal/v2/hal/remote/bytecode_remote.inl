// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_BYTECODE_REMOTE_INL_
#define LHAL_REMOTE_BYTECODE_REMOTE_INL_

#include "lhal/v2/hal/bytecode/bytecode_internal.hpp"
#include "lhal/v2/hal/remote/message_codec.hpp"

#include <string.h>

// Remote-specific BytecodeEncoder / BytecodeRunner methods compiled into the
// remote TU (`LHAL_v2_remote.cpp`) so local-only bytecode builds stay focused
// on core local execution.
namespace lhal::v2::bytecode {

namespace {
using error_t = lhal::v2::error::error_t;
using bus::wire::putU16;
}  // namespace

// ---- BytecodeEncoder (remote opcodes) ---------------------------------------

result_t<void> BytecodeEncoder::gpioSubscribe(const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = detail::checkedAdd(count, count);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioSubscribe, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    for (size_t i = 0; i < count; ++i) {
        putU16(payload.value().data + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioUnsubscribe(const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = detail::checkedAdd(count, count);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioUnsubscribe, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    for (size_t i = 0; i < count; ++i) {
        putU16(payload.value().data + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::streamTransfer(types::bus_kind_t kind, uint8_t bus_id, uint8_t stream_id,
                                               uint32_t tx_len, uint32_t rx_len, data::ConstDataSpan meta)
{
    // meta_size is a single u8 on the wire (p[3]); reject anything that would
    // silently truncate. A null data pointer with non-zero size is incoherent.
    if (meta.size > 255 || (meta.data == nullptr && meta.size != 0)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const size_t payload_size = 4 + 8 + meta.size;  // kind+bus_id+stream_id+meta_size + tx_len(4) + rx_len(4) + meta
    auto payload              = beginInstruction(OpCode::BusStreamTransfer, payload_size);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(kind);
    p[1]       = bus_id;
    p[2]       = stream_id;
    p[3]       = static_cast<uint8_t>(meta.size);
    p[4]       = static_cast<uint8_t>(tx_len & 0xFF);
    p[5]       = static_cast<uint8_t>((tx_len >> 8) & 0xFF);
    p[6]       = static_cast<uint8_t>((tx_len >> 16) & 0xFF);
    p[7]       = static_cast<uint8_t>((tx_len >> 24) & 0xFF);
    p[8]       = static_cast<uint8_t>(rx_len & 0xFF);
    p[9]       = static_cast<uint8_t>((rx_len >> 8) & 0xFF);
    p[10]      = static_cast<uint8_t>((rx_len >> 16) & 0xFF);
    p[11]      = static_cast<uint8_t>((rx_len >> 24) & 0xFF);
    if (meta.size > 0 && meta.data != nullptr) {
        ::memcpy(p + 12, meta.data, meta.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::busCreate(types::bus_kind_t kind, uint8_t bus_id, uint8_t store_id,
                                          data::ConstDataSpan pin_config)
{
    if (pin_config.data == nullptr && pin_config.size != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = detail::checkedPayload(3, pin_config.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::BusCreate, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    payload.value().data[0] = static_cast<uint8_t>(kind);
    payload.value().data[1] = bus_id;
    payload.value().data[2] = store_id;
    if (pin_config.size > 0 && pin_config.data != nullptr) {
        ::memcpy(payload.value().data + 3, pin_config.data, pin_config.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::busRelease(types::bus_kind_t kind, uint8_t bus_id)
{
    auto payload = beginInstruction(OpCode::BusRelease, 2);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    payload.value().data[0] = static_cast<uint8_t>(kind);
    payload.value().data[1] = bus_id;
    return emit();
}

// ---- BytecodeRunner (remote streaming, server coordination, responses) ------

result_t<bus::Wait> BytecodeRunner::pendingInterval(types::bus_kind_t kind, uint8_t id) const
{
    const auto* slot = binding(kind, id);
    if (slot == nullptr) return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    if (slot->has_pending_interval) {
        auto remaining = bus::remainingWait(slot->pending_interval, service::sharedNowUs());
        if (!remaining.forever() && remaining.microseconds() == 0 && !slot->request_wait_immediate) {
            return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
        }
        return remaining;
    }
    if (slot->require_pending_interval) return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    return bus::WaitForever{};
}

result_t<bus::Wait> BytecodeRunner::i2sWriteTimeout(uint8_t bus_id) const
{
    const auto* slot = binding(types::bus_kind_t::I2S, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (slot->tx == nullptr) return bus::WaitForever{};
    return static_cast<const i2s::TxAccessor*>(slot->tx)->getConfig().write_timeout;
}

spi::MasterAccessor* BytecodeRunner::spiStreamAccessor(uint8_t bus_id) const
{
    const auto* slot = binding(types::bus_kind_t::SPI, bus_id);
    return slot == nullptr ? nullptr : static_cast<spi::MasterAccessor*>(slot->main);
}

result_t<spi::MasterAccessor*> BytecodeRunner::startSpiStream(uint8_t bus_id, data::ConstDataSpan meta,
                                                              data::Source& source, size_t tx_len, bool& owned_access)
{
    auto* accessor = spiStreamAccessor(bus_id);
    if (accessor == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    // A handle-bound accessor has no bus outside an Access; the check goes
    // through the lifetime gate and reports a closed bus as CLOSED.
    auto supported = spi::detail::DeferredTx::requireSupport(*accessor);
    if (!supported.has_value()) {
        return lhal::v2::make_unexpected(supported.error());
    }
    auto& slot = *binding(types::bus_kind_t::SPI, bus_id);
    if (!accessor->getConfig().configured() || (!accessor->inAccess() && slot.protocol_transaction_depth != 0)) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    spi::TransferDesc desc;
    if (!detail::decodeMeta(meta, desc)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const bool has_receipt = slot.has_pending_interval;
    auto interval          = detail::takeInterval(slot, bus::WaitForever{});
    if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
    if (has_receipt && !interval->forever() && interval->microseconds() == 0 && !slot.request_wait_immediate)
        return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
    owned_access = !accessor->inAccess();
    if (owned_access) {
        auto begun = detail::beginSpiAccess(slot, *accessor, *interval, has_receipt, true, slot.request_wait_immediate);
        if (!begun.has_value()) {
            _has_execution_outcome = true;
            _execution_outcome     = slot.outcome;
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto started = accessor->transfer(desc, &source, tx_len, nullptr, 0);
    if (!started.has_value()) {
        auto ended             = detail::finishSpiTransaction(slot, *accessor);
        _has_execution_outcome = true;
        _execution_outcome     = bus::TransferResult<void>::failure(started.error(), ended.ending(),
                                                                    bus::TransferStage::Data, ended.endingError());
        return lhal::v2::make_unexpected(started.error());
    }
    return accessor;
}

bus::EndResult BytecodeRunner::finishSpiStream(uint8_t bus_id, spi::MasterAccessor& accessor, error_t drain_error)
{
    auto* slot = binding(types::bus_kind_t::SPI, bus_id);
    if (slot == nullptr || slot->main != &accessor) {
        if (error::isError(drain_error)) return spi::detail::DeferredTx::finishStuck(accessor, drain_error);
        return bus::detail::AccessEnd::finish(accessor);
    }
    return detail::finishSpiTransaction(*slot, accessor, drain_error);
}

i2c::MasterAccessor* BytecodeRunner::i2cStreamAccessor(uint8_t bus_id) const
{
    const auto* slot = binding(types::bus_kind_t::I2C, bus_id);
    return slot == nullptr ? nullptr : static_cast<i2c::MasterAccessor*>(slot->main);
}

// Two bindings drive the same physical bus when they name the same
// accessor object or resolve to the same underlying bus instance. The
// bus pointer is captured while registration pins the provider lifetime,
// so comparisons never inspect an accessor's per-operation mutable state.
bool BytecodeRunner::bindingsSharePhysicalBus(const detail::RunnerBusBinding& lhs,
                                              const detail::RunnerBusBinding& rhs) const
{
    if (!lhs.registered() || !rhs.registered() || lhs.kind != rhs.kind) {
        return false;
    }
    if (lhs.bus_id == rhs.bus_id) {
        return true;
    }
    return (lhs.main != nullptr && lhs.main == rhs.main) || (lhs.tx != nullptr && lhs.tx == rhs.tx) ||
           (lhs.rx != nullptr && lhs.rx == rhs.rx) || (lhs.bus != nullptr && lhs.bus == rhs.bus);
}

uint32_t BytecodeRunner::sharingSlotMask(types::bus_kind_t kind, uint8_t bus_id) const
{
    const int self = findBindingSlot(kind, bus_id);
    if (self < 0) {
        return 0;
    }
    uint32_t mask = 0;
    for (size_t i = 0; i < kMaxBindingSlots; ++i) {
        if (bindingsSharePhysicalBus(_bindings[static_cast<size_t>(self)], _bindings[i])) {
            mask |= uint32_t{1} << i;
        }
    }
    return mask;
}

bool BytecodeRunner::hasOpenTransactionOnSharedBus(types::bus_kind_t kind, uint8_t bus_id) const
{
    // Depth only, deliberately not accessor inAccess(): a worker's own
    // in-flight transfer also holds its accessor, and treating that as
    // wire-owned would route the next same-bus script onto the wire
    // path, blocking the enqueueing thread in lockWireExclusive behind
    // the very worker it just fed.
    const uint32_t mask = sharingSlotMask(kind, bus_id);
    for (size_t i = 0; i < kMaxBindingSlots; ++i) {
        if ((mask & (uint32_t{1} << i)) != 0 && _bindings[i].protocol_transaction_depth > 0) {
            return true;
        }
    }
    return false;
}

bool BytecodeRunner::hasPendingInterval(types::bus_kind_t kind, uint8_t bus_id) const
{
    const auto* slot = binding(kind, bus_id);
    return slot != nullptr && slot->has_pending_interval;
}

result_t<i2c::MasterAccessor*> BytecodeRunner::startI2cStream(uint8_t bus_id, data::ConstDataSpan meta,
                                                              data::Source& source, size_t tx_len, bool& owned_access)
{
    auto* accessor = i2cStreamAccessor(bus_id);
    if (accessor == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    auto supported = i2c::detail::StreamTx::requireSupport(*accessor);
    if (!supported.has_value()) {
        return lhal::v2::make_unexpected(supported.error());
    }
    auto& slot = *binding(types::bus_kind_t::I2C, bus_id);
    if (!accessor->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    i2c::TransferDesc desc;
    if (!detail::decodeMeta(meta, desc)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const bool has_receipt = slot.has_pending_interval;
    auto interval          = detail::takeInterval(slot, bus::WaitForever{});
    if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
    if (has_receipt && !interval->forever() && interval->microseconds() == 0 && !slot.request_wait_immediate)
        return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
    owned_access = !accessor->inAccess();
    if (owned_access) {
        auto begun = detail::beginBoundAccess(*accessor, *interval, has_receipt, slot.request_wait_immediate);
        if (!begun.has_value()) {
            _has_execution_outcome = true;
            _execution_outcome     = bus::TransferResult<void>::failure(begun.error(), bus::EndState::NotRun);
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto started = i2c::detail::StreamTx::start(*accessor, desc, source, tx_len);
    if (!started.has_value()) {
        auto ended             = finishI2cStream(*accessor, owned_access);
        const auto status      = accessor->getLastTransferStatus();
        const auto stage       = status.has_value() ? status->stage : bus::TransferStage::Unknown;
        _has_execution_outcome = true;
        _execution_outcome     = detail::transferWithEnding(started.error(), ended, stage);
        return lhal::v2::make_unexpected(started.error());
    }
    return accessor;
}

bus::EndResult BytecodeRunner::finishI2cStream(i2c::MasterAccessor& accessor, bool owned_access)
{
    i2c::detail::StreamTx::finishTransfer(accessor);
    auto ended = i2c::detail::TransferOutcomeObserver::ending(accessor);
    if (owned_access) {
        ended = bus::detail::AccessEnd::finish(accessor);
    }
    return ended;
}

result_t<void> BytecodeRunner::executeI2cBufferedStream(uint8_t bus_id, data::ConstDataSpan meta,
                                                        data::ConstDataSpan tx, bus::Wait admission_wait,
                                                        bool has_receipt, bool admission_wait_immediate,
                                                        size_t& actual_tx_len)
{
    actual_tx_len          = 0;
    _has_execution_outcome = true;
    _execution_outcome     = bus::TransferResult<void>::failure(error_t::INVALID_STATE, bus::EndState::NotRun);
    auto* slot             = binding(types::bus_kind_t::I2C, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto* acc = static_cast<i2c::MasterAccessor*>(slot->main);
    auto ok   = detail::requireAccessor(acc);
    if (!ok.has_value()) {
        _execution_outcome = bus::TransferResult<void>::failure(ok.error(), bus::EndState::NotRun);
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    i2c::TransferDesc desc;
    if (!detail::decodeMeta(meta, desc)) {
        _execution_outcome = bus::TransferResult<void>::failure(error_t::PROTOCOL_ERROR, bus::EndState::NotRun);
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const bool borrowed = acc->inAccess();
    if (!borrowed) {
        if (has_receipt && !admission_wait.forever() && admission_wait.microseconds() == 0 &&
            !admission_wait_immediate) {
            _has_execution_outcome = true;
            _execution_outcome     = bus::TransferResult<void>::failure(error_t::TIMEOUT_ERROR, bus::EndState::NotRun);
            return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
        }
        auto begun = detail::beginBoundAccess(*acc, admission_wait, has_receipt, admission_wait_immediate);
        if (!begun.has_value()) {
            _has_execution_outcome = true;
            _execution_outcome     = bus::TransferResult<void>::failure(begun.error(), bus::EndState::NotRun);
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto result = acc->transfer(desc, tx, data::DataSpan{});
    auto ended  = i2c::detail::TransferOutcomeObserver::ending(*acc);
    if (!borrowed) {
        ended = bus::detail::AccessEnd::finish(*acc);
    }
    const auto status      = acc->getLastTransferStatus();
    const auto stage       = status.has_value() ? status->stage : bus::TransferStage::Unknown;
    _has_execution_outcome = true;
    _execution_outcome = detail::transferWithEnding(result.has_value() ? error_t::OK : result.error(), ended, stage);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    actual_tx_len = result->tx;
    return {};
}

result_t<void> BytecodeRunner::streamTransferChunk(types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan meta,
                                                   data::ConstDataSpan src, data::DataSpan dst, size_t& actual_tx_len,
                                                   size_t& actual_rx_len, const bus::Wait* continuation_wait,
                                                   bool wait_immediate)
{
    _has_execution_outcome = false;
    auto* bus              = binding(kind, bus_id);
    if (bus == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    actual_tx_len = 0;
    actual_rx_len = 0;

    if (bus->ops == nullptr || bus->ops->transfer == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    const auto admission     = bus->pending_interval;
    const bool had_admission = bus->has_pending_interval;
    const bool was_immediate = bus->request_wait_immediate;
    if (continuation_wait != nullptr) {
        bus->pending_interval.started_us = service::sharedNowUs();
        bus->pending_interval.budget     = *continuation_wait;
        bus->has_pending_interval        = true;
        bus->request_wait_immediate      = wait_immediate;
    }
    bus->has_outcome            = false;
    auto result                 = bus->ops->transfer(*bus, meta, src, dst, actual_tx_len, actual_rx_len);
    bus->pending_interval       = admission;
    bus->has_pending_interval   = had_admission;
    bus->request_wait_immediate = was_immediate;
    _has_execution_outcome      = true;
    _execution_outcome          = bus->has_outcome
                                      ? bus->outcome
                                      : bus::TransferResult<void>::failure(result.has_value() ? error_t::OK : result.error(),
                                                                  bus::EndState::NotRun);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    if (actual_rx_len > dst.size) {
        actual_rx_len = dst.size;
    }
    return {};
}

result_t<void> BytecodeRunner::uartReadContinuationChunk(uint8_t bus_id, data::DataSpan dst, size_t& actual_rx_len,
                                                         const bus::Wait* continuation_wait, bool wait_immediate)
{
    _has_execution_outcome = false;
    auto* bus              = binding(types::bus_kind_t::UART, bus_id);
    if (bus == nullptr || bus->main == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto* acc                           = static_cast<uart::Accessor*>(bus->main);
    const auto saved_cfg                = acc->rx().getConfig();
    auto continuation_cfg               = saved_cfg;
    continuation_cfg.first_byte_timeout = continuation_cfg.inter_byte_timeout;
    auto configured                     = acc->rx().setConfig(continuation_cfg);
    if (!configured.has_value()) {
        return configured;
    }

    size_t actual_tx_len = 0;
    auto transfer = streamTransferChunk(types::bus_kind_t::UART, bus_id, {}, {}, dst, actual_tx_len, actual_rx_len,
                                        continuation_wait, wait_immediate);
    auto restored = acc->rx().setConfig(saved_cfg);
    if (!transfer.has_value()) {
        return transfer;
    }
    if (!restored.has_value()) {
        return restored;
    }
    return {};
}

result_t<void> BytecodeRunner::i2sWriteNonBlockingChunk(uint8_t bus_id, data::ConstDataSpan src, size_t& actual_tx_len,
                                                        const bus::Wait* continuation_wait, bool wait_immediate)
{
    _has_execution_outcome = false;
    auto* bus              = binding(types::bus_kind_t::I2S, bus_id);
    if (bus == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (bus->tx != nullptr) {
        auto* tx = static_cast<i2s::TxAccessor*>(bus->tx);
        i2s::detail::ScopedWriteTimeout non_blocking{*tx, bus::WaitFor::ms(0)};
        size_t dummy_rx = 0;
        return streamTransferChunk(types::bus_kind_t::I2S, bus_id, {}, src, {}, actual_tx_len, dummy_rx,
                                   continuation_wait, wait_immediate);
    }
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
}

result_t<void> BytecodeRunner::writeResponse(data::Sink& dst, error_t status)
{
    remote::ResponseEncoder encoder;
    for (const auto& slot : _slots) {
        if (slot.id == kDiscardStoreId) {
            continue;
        }
        auto written = encoder.addStore(slot.id, {static_cast<const uint8_t*>(slot.buf.data()), slot.len});
        if (!written.has_value()) {
            return written;
        }
    }
    const auto outcome =
        _has_execution_outcome ? _execution_outcome : bus::TransferResult<void>::failure(status, bus::EndState::NotRun);
    return encoder.encode(dst, status, _last_offset, &outcome);
}

}  // namespace lhal::v2::bytecode

#endif
