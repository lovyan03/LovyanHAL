// SPDX-License-Identifier: MIT
#ifndef LHAL_I2C_C_ABI_ADAPTER_HPP_
#define LHAL_I2C_C_ABI_ADAPTER_HPP_

#include "../../../../lhal_if/v2/bus/i2c.hpp"
#include "./i2c.hpp"

#include <cstring>
#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::i2c {

// Re-export brand-neutral handle and device types into the brand namespace so
// handles have the exact same C++ type across all HAL providers.
using lhal_if::v2::I2cDevice;
using lhal_if::v2::I2cHandle;

namespace detail {

static_assert(sizeof(bus::BusHandleToken) == sizeof(uint64_t), "BusHandleToken must match uint64_t C-ABI token size");

// Compile-time 1:1 lock between internal error::error_t and fixed C-ABI status codes.
static_assert(static_cast<int>(error::error_t::ASYNC_RUNNING) == LHAL_IF_V2_ASYNC_RUNNING);
static_assert(static_cast<int>(error::error_t::OK) == LHAL_IF_V2_OK);
static_assert(static_cast<int>(error::error_t::UNKNOWN_ERROR) == LHAL_IF_V2_UNKNOWN_ERROR);
static_assert(static_cast<int>(error::error_t::TIMEOUT_ERROR) == LHAL_IF_V2_TIMEOUT_ERROR);
static_assert(static_cast<int>(error::error_t::INVALID_ARGUMENT) == LHAL_IF_V2_INVALID_ARGUMENT);
static_assert(static_cast<int>(error::error_t::NOT_IMPLEMENTED) == LHAL_IF_V2_NOT_IMPLEMENTED);
static_assert(static_cast<int>(error::error_t::I2C_BUS_ERROR) == LHAL_IF_V2_I2C_BUS_ERROR);
static_assert(static_cast<int>(error::error_t::I2C_NO_ACK) == LHAL_IF_V2_I2C_NO_ACK);
static_assert(static_cast<int>(error::error_t::BUSY) == LHAL_IF_V2_BUSY);
static_assert(static_cast<int>(error::error_t::IO_ERROR) == LHAL_IF_V2_IO_ERROR);
static_assert(static_cast<int>(error::error_t::CLOSED) == LHAL_IF_V2_CLOSED);
static_assert(static_cast<int>(error::error_t::OUT_OF_RESOURCE) == LHAL_IF_V2_OUT_OF_RESOURCE);
static_assert(static_cast<int>(error::error_t::BUFFER_OVERFLOW) == LHAL_IF_V2_BUFFER_OVERFLOW);
static_assert(static_cast<int>(error::error_t::BUFFER_UNDERFLOW) == LHAL_IF_V2_BUFFER_UNDERFLOW);
static_assert(static_cast<int>(error::error_t::END_OF_STREAM) == LHAL_IF_V2_END_OF_STREAM);
static_assert(static_cast<int>(error::error_t::CHECKSUM_ERROR) == LHAL_IF_V2_CHECKSUM_ERROR);
static_assert(static_cast<int>(error::error_t::PROTOCOL_ERROR) == LHAL_IF_V2_PROTOCOL_ERROR);
static_assert(static_cast<int>(error::error_t::DISCONNECTED) == LHAL_IF_V2_DISCONNECTED);
static_assert(static_cast<int>(error::error_t::REMOTE_FAULT) == LHAL_IF_V2_REMOTE_FAULT);
static_assert(static_cast<int>(error::error_t::UNSUPPORTED) == LHAL_IF_V2_UNSUPPORTED);
static_assert(static_cast<int>(error::error_t::DEVICE_MISMATCH) == LHAL_IF_V2_DEVICE_MISMATCH);
static_assert(static_cast<int>(error::error_t::INVALID_STATE) == LHAL_IF_V2_INVALID_STATE);
static_assert(static_cast<int>(error::error_t::NOT_CONNECTED) == LHAL_IF_V2_NOT_CONNECTED);
static_assert(static_cast<int>(error::error_t::WOULD_BLOCK) == LHAL_IF_V2_WOULD_BLOCK);

inline uint64_t packCAbiToken(const BusHandle& bus) noexcept
{
    uint64_t packed = 0u;
    if (bus.valid()) {
        const bus::BusHandleToken tok = bus.token();
        std::memcpy(&packed, static_cast<const void*>(&tok), sizeof(packed));
    }
    return packed;
}

inline BusHandle unpackCAbiToken(uint64_t packed) noexcept
{
    if (packed == 0u) {
        return BusHandle{};
    }
    bus::BusHandleToken tok{};
    std::memcpy(static_cast<void*>(&tok), &packed, sizeof(tok));
    return BusHandle{tok};
}

inline lhal_if_v2_status_t toCAbiStatus(error::error_t err) noexcept
{
    return static_cast<lhal_if_v2_status_t>(err);
}

inline lhal_if_v2_status_t validateCAbiTransferPlan(const lhal_if_v2_i2c_target_t* target,
                                                    const lhal_if_v2_i2c_msg_t* msgs, size_t msg_count) noexcept
{
    if (target == nullptr || msgs == nullptr || msg_count == 0u || target->reserved != 0u || target->addr_10bit > 1u) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    if ((target->addr_10bit == 0u && target->addr > 0x7Fu) || (target->addr_10bit == 1u && target->addr > 0x3FFu)) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }

    constexpr uint32_t kKnownFlags =
        LHAL_IF_V2_I2C_FLAG_READ | LHAL_IF_V2_I2C_FLAG_NO_STOP | LHAL_IF_V2_I2C_FLAG_NO_START;

    // Pass 1: structural validation across the full sequence before emitting START.
    for (size_t i = 0; i < msg_count; ++i) {
        const auto& m = msgs[i];
        if ((m.flags & ~kKnownFlags) != 0u || (m.data == nullptr && m.len > 0u)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool is_read  = (m.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
        const bool no_stop  = (m.flags & LHAL_IF_V2_I2C_FLAG_NO_STOP) != 0u;
        const bool no_start = (m.flags & LHAL_IF_V2_I2C_FLAG_NO_START) != 0u;

        if (i == 0u && no_start) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (i + 1u == msg_count && no_stop) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (no_start) {
            const auto& prev     = msgs[i - 1u];
            const bool prev_read = (prev.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
            const bool prev_ns   = (prev.flags & LHAL_IF_V2_I2C_FLAG_NO_STOP) != 0u;
            if (!prev_ns || is_read != prev_read) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
        }
    }

    // Pass 2: capability/plan validation — reject valid sequences we cannot
    // reproduce atomically before emitting any START on the wire.
    // A zero-length READ cannot be expressed as a probe or transfer, alone
    // or combined; reject it here so no earlier message reaches the wire.
    for (size_t i = 0; i < msg_count; ++i) {
        const auto& m = msgs[i];
        if ((m.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u && m.len == 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
    }
    for (size_t i = 0; i < msg_count; ++i) {
        const auto& m      = msgs[i];
        const bool is_read = (m.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
        const bool no_stop = (m.flags & LHAL_IF_V2_I2C_FLAG_NO_STOP) != 0u;

        if (!no_stop) {
            continue;
        }
        // Structural pass guaranteed (i + 1u < msg_count).
        const auto& next         = msgs[i + 1u];
        const bool next_is_read  = (next.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
        const bool next_no_start = (next.flags & LHAL_IF_V2_I2C_FLAG_NO_START) != 0u;
        const bool next_no_stop  = (next.flags & LHAL_IF_V2_I2C_FLAG_NO_STOP) != 0u;

        if (!is_read && next_is_read && !next_no_start && !next_no_stop) {
            // Supported: WRITE(NO_STOP) + READ (single repeated-START),
            // unless either side is empty (a direction change needs bytes
            // on both sides; a lone zero-length WRITE stays a probe).
            if (m.len == 0u || next.len == 0u) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            ++i;
            continue;
        }
        if (!is_read && !next_is_read && next_no_start && !next_no_stop && m.len <= TransferDesc::PREFIX_CAPACITY) {
            // Supported: WRITE(NO_STOP, <=8B) + WRITE(NO_START) via TransferDesc prefix.
            ++i;
            continue;
        }
        return LHAL_IF_V2_UNSUPPORTED;
    }

    return LHAL_IF_V2_OK;
}

inline lhal_if_v2_status_t cAbiTransferThunk(void* ctx, uint64_t token, const lhal_if_v2_i2c_target_t* target,
                                             const lhal_if_v2_i2c_msg_t* msgs, size_t msg_count) noexcept
{
    (void)ctx;
    const lhal_if_v2_status_t plan_status = validateCAbiTransferPlan(target, msgs, msg_count);
    if (plan_status != LHAL_IF_V2_OK) {
        return plan_status;
    }
    const BusHandle bus = unpackCAbiToken(token);
    if (!bus.valid()) {
        return LHAL_IF_V2_CLOSED;
    }

    MasterAccessConfig cfg;
    cfg.setAddress(target->addr).setAddressIs10Bit(target->addr_10bit != 0u);
    if (target->freq_hz > 0u) {
        cfg.setFreq(target->freq_hz);
    }
    // Same sentinels as the other v2 C-ABI timeouts: 0 is a single try-lock
    // attempt (not "provider default"), UINT32_MAX waits indefinitely.
    if (target->lock_wait_us == UINT32_MAX) {
        cfg.setLockWait(bus::WaitForever{});
    } else {
        cfg.setLockWait(bus::WaitFor::us(target->lock_wait_us));
    }

    MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        return toCAbiStatus(begun.error());
    }

    lhal_if_v2_status_t status = LHAL_IF_V2_OK;

    // Single zero-length WRITE probes target address ACK.
    if (msg_count == 1u && (msgs[0].flags & LHAL_IF_V2_I2C_FLAG_READ) == 0u && msgs[0].len == 0u) {
        auto r = accessor.probe();
        if (!r.has_value()) {
            status = toCAbiStatus(r.error());
        }
    } else {
        for (size_t i = 0; i < msg_count; ++i) {
            const auto& m      = msgs[i];
            const bool is_read = (m.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
            const bool no_stop = (m.flags & LHAL_IF_V2_I2C_FLAG_NO_STOP) != 0u;

            if (!is_read && no_stop) {
                const auto& next         = msgs[i + 1u];
                const bool next_is_read  = (next.flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u;
                const bool next_no_start = (next.flags & LHAL_IF_V2_I2C_FLAG_NO_START) != 0u;

                if (next_is_read) {
                    auto r = accessor.transfer(TransferDesc{}, data::ConstDataSpan{m.data, m.len},
                                               data::DataSpan{next.data, next.len});
                    if (!r.has_value()) {
                        status = toCAbiStatus(r.error());
                        break;
                    }
                    ++i;
                    continue;
                }

                if (next_no_start) {
                    TransferDesc desc{};
                    if (m.len > 0u) {
                        std::memcpy(desc.prefix, m.data, m.len);
                        desc.prefix_len = static_cast<uint8_t>(m.len);
                    }
                    auto r = accessor.transfer(desc, data::ConstDataSpan{next.data, next.len}, data::DataSpan{});
                    if (!r.has_value()) {
                        status = toCAbiStatus(r.error());
                        break;
                    }
                    ++i;
                    continue;
                }
            }

            if (is_read) {
                auto r = accessor.read(m.data, m.len);
                if (!r.has_value()) {
                    status = toCAbiStatus(r.error());
                    break;
                }
            } else {
                auto r = accessor.write(m.data, m.len);
                if (!r.has_value()) {
                    status = toCAbiStatus(r.error());
                    break;
                }
            }
        }
    }

    auto ended = accessor.endAccess();
    if (status == LHAL_IF_V2_OK && !ended.has_value()) {
        status = toCAbiStatus(ended.error());
    }
    return status;
}

inline const void* cAbiQueryExtThunk(void* ctx, uint64_t token, uint32_t ext_id) noexcept
{
    (void)ctx;
    (void)token;
    (void)ext_id;
    return nullptr;
}

inline const lhal_if_v2_i2c_ops_t* cAbiOpsTable() noexcept
{
    static const lhal_if_v2_i2c_ops_t kOps = {
        &cAbiTransferThunk,
        &cAbiQueryExtThunk,
    };
    return &kOps;
}

}  // namespace detail

inline lhal_if_v2_i2c_handle_t BusHandle::toCAbi(void) const noexcept
{
    return lhal_if_v2_i2c_handle_t{nullptr, detail::cAbiOpsTable(), detail::packCAbiToken(*this)};
}

inline BusHandle::operator lhal_if::v2::I2cHandle(void) const noexcept
{
    return lhal_if::v2::I2cHandle{toCAbi()};
}

}  // namespace lhal::v2::i2c

#endif  // LHAL_I2C_C_ABI_ADAPTER_HPP_
