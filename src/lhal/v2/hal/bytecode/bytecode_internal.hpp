// SPDX-License-Identifier: MIT
#ifndef LHAL_BYTECODE_BYTECODE_INTERNAL_HPP_
#define LHAL_BYTECODE_BYTECODE_INTERNAL_HPP_

#include "bytecode.hpp"

#include <type_traits>

// Internal helpers shared strictly between the core bytecode TU
// (`lhal/v2/hal/bytecode/bytecode.inl`) and the remote TUs
// (`lhal/v2/hal/remote/bytecode_remote.inl`, `lhal/v2/hal/remote/server.inl`).
// Not part of the public API.
namespace lhal::v2::bytecode::detail {

/*!
  @brief Extract target `(bus_kind, bus_id)` for bus-targeting opcodes.

  Single source of truth shared between bytecode and remote prescan so newly
  added opcodes cannot drift out of sync with shared-bus conflict checks.
 */
inline bool extractOpcodeBusTarget(uint8_t opcode, data::ConstDataSpan payload, types::bus_kind_t& kind,
                                   uint8_t& bus_id)
{
    switch (static_cast<OpCode>(opcode)) {
        case OpCode::BusCreate:
        case OpCode::BusRelease:
        case OpCode::BusConfigure:
        case OpCode::BusAccessBegin:
        case OpCode::BusAccessEnd:
        case OpCode::BusTransfer:
        case OpCode::BusStreamTransfer:
            if (payload.size < 2) return false;
            kind   = static_cast<types::bus_kind_t>(payload.data[0]);
            bus_id = payload.data[1];
            return true;
        case OpCode::I2cMaskedWrite:
        case OpCode::I2cWaitReady:
            if (payload.size < 1) return false;
            kind   = types::bus_kind_t::I2C;
            bus_id = payload.data[0];
            return true;
        case OpCode::SpiWriteCmdList:
            if (payload.size < 1) return false;
            kind   = types::bus_kind_t::SPI;
            bus_id = payload.data[0];
            return true;
        default:
            return false;
    }
}

/*!
  @brief Extract the upper-bound wait duration in microseconds for delay/polling opcodes.

  Returns true and writes `delay_us` when `opcode` carries a bounded delay or
  poll timeout (`DelayMs`, `DelayUs`, `I2cWaitReady`) with a decodable payload.
 */
inline bool extractOpcodeMaxDelayUs(uint8_t opcode, data::ConstDataSpan payload, uint64_t& delay_us)
{
    switch (static_cast<OpCode>(opcode)) {
        case OpCode::DelayMs: {
            uint32_t ms = 0;
            if (!decodeVarU32(payload, ms)) return false;
            delay_us = static_cast<uint64_t>(ms) * 1000ULL;
            return true;
        }
        case OpCode::DelayUs: {
            uint32_t us = 0;
            if (!decodeVarU32(payload, us)) return false;
            delay_us = us;
            return true;
        }
        case OpCode::I2cWaitReady: {
            if (payload.size != 9) return false;
            delay_us = bus::wire::getU32(payload.data + 1);
            return true;
        }
        default:
            return false;
    }
}

inline result_t<void> requireAccessor(const void* ptr)
{
    if (ptr == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return {};
}

inline result_t<size_t> checkedAdd(size_t lhs, size_t rhs)
{
    if (lhs > static_cast<size_t>(-1) - rhs) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return lhs + rhs;
}

inline result_t<size_t> checkedPayload(size_t base, size_t extra)
{
    return checkedAdd(base, extra);
}

inline result_t<size_t> checkedPayload(size_t base, size_t extra0, size_t extra1)
{
    auto sum = checkedAdd(base, extra0);
    if (!sum.has_value()) {
        return lhal::v2::make_unexpected(sum.error());
    }
    return checkedAdd(sum.value(), extra1);
}

// A request wait begins at receipt and bounds later access admission.
template <class Accessor>
result_t<void> beginBoundAccess(Accessor& accessor, bus::Wait wait, bool has_receipt_interval, bool immediate = false)
{
    if (!has_receipt_interval) return accessor.beginAccess();
    if (immediate) return accessor.beginAccess(bus::WaitFor::us(0));
    bus::OperationRuntime receipt;
    receipt.begin(service::sharedNowUs(), wait, bus::OperationMode::TxRx);
    if constexpr (std::is_base_of_v<bus::IAccessor, Accessor>) {
        bus::detail::ScopedReceiptInterval guard{accessor, receipt};
        return accessor.beginAccess();
    } else {
        bus::detail::ScopedReceiptInterval tx_guard{accessor.tx(), receipt};
        bus::detail::ScopedReceiptInterval rx_guard{accessor.rx(), receipt};
        return accessor.beginAccess();
    }
}

bool decodeMeta(data::ConstDataSpan src, i2c::TransferDesc& desc);
bool decodeMeta(data::ConstDataSpan src, spi::TransferDesc& desc);
result_t<bus::Wait> takeInterval(RunnerBusBinding& binding, bus::Wait fallback, bool consume = true);
result_t<void> beginSpiAccess(RunnerBusBinding& binding, spi::MasterAccessor& accessor, bus::Wait wait,
                              bool has_receipt, bool deferred_tx, bool immediate = false);
bus::EndResult finishSpiTransaction(RunnerBusBinding& binding, spi::MasterAccessor& accessor,
                                    error::error_t drain_error = error::error_t::OK);
bus::TransferResult<void> transferWithEnding(error::error_t operation, const bus::EndResult& ended,
                                             bus::TransferStage stage);

}  // namespace lhal::v2::bytecode::detail

#endif
