// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the fixed C-ABI in <lhal_if/v2/bus/i2c.h>.
// Shared byte-identically across all HAL distributions; vendor namespaces
// re-export these types via `using lhal_if::v2::I2cHandle;` etc. so handles
// are the exact same C++ type across brands with zero conversion overhead.
#ifndef LHAL_IF_V2_BUS_I2C_HPP_
#define LHAL_IF_V2_BUS_I2C_HPP_

#include "i2c.h"
#if !defined(LHAL_IF_V2_I2C_ABI_ID) || (LHAL_IF_V2_I2C_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/bus/i2c.h included"
#endif

#include <stddef.h>
#include <stdint.h>

namespace lhal_if::v2 {

/// Value-type C++ wrapper around `lhal_if_v2_i2c_handle_t`.
/// Trivially copyable; safe to pass by value with no lifetime pitfalls.
struct I2cHandle {
    lhal_if_v2_i2c_handle_t raw{nullptr, nullptr, 0u};

    constexpr I2cHandle() noexcept = default;
    constexpr I2cHandle(const lhal_if_v2_i2c_handle_t& h) noexcept : raw{h}
    {
    }

    constexpr operator lhal_if_v2_i2c_handle_t() const noexcept
    {
        return raw;
    }

    constexpr bool valid() const noexcept
    {
        return raw.ops != nullptr && raw.ops->transfer != nullptr && raw.token != 0u;
    }

    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    inline lhal_if_v2_status_t transfer(const lhal_if_v2_i2c_target_t& target, const lhal_if_v2_i2c_msg_t* msgs,
                                        size_t msg_count) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->transfer(raw.ctx, raw.token, &target, msgs, msg_count);
    }

    inline const void* queryExt(uint32_t ext_id) const noexcept
    {
        if (raw.ops == nullptr || raw.ops->query_ext == nullptr) {
            return nullptr;
        }
        return raw.ops->query_ext(raw.ctx, raw.token, ext_id);
    }
};

/// Lightweight HAL-agnostic C++ helper for I2C sensor/peripheral drivers.
/// All methods inline directly to the fixed C-ABI table.
class I2cDevice {
public:
    constexpr I2cDevice() noexcept = default;

    /// `lock_wait_us`: 0 = single try-lock attempt, UINT32_MAX = wait indefinitely (default).
    inline lhal_if_v2_status_t begin(I2cHandle bus, uint16_t addr, uint32_t freq_hz = 100000u, bool addr_10bit = false,
                                     uint32_t lock_wait_us = UINT32_MAX) noexcept
    {
        if (!bus.valid()) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        _bus                 = bus;
        _target.addr         = addr;
        _target.addr_10bit   = addr_10bit ? 1u : 0u;
        _target.reserved     = 0u;
        _target.freq_hz      = freq_hz;
        _target.lock_wait_us = lock_wait_us;
        return LHAL_IF_V2_OK;
    }

    constexpr bool isBound() const noexcept
    {
        return _bus.valid();
    }

    constexpr I2cHandle bus() const noexcept
    {
        return _bus;
    }

    inline lhal_if_v2_status_t write(const uint8_t* data, size_t len) const noexcept
    {
        lhal_if_v2_i2c_msg_t msg{const_cast<uint8_t*>(data), len, LHAL_IF_V2_I2C_FLAG_WRITE};
        return _bus.transfer(_target, &msg, 1u);
    }

    inline lhal_if_v2_status_t read(uint8_t* data, size_t len) const noexcept
    {
        lhal_if_v2_i2c_msg_t msg{data, len, LHAL_IF_V2_I2C_FLAG_READ};
        return _bus.transfer(_target, &msg, 1u);
    }

    inline lhal_if_v2_status_t writeThenRead(const uint8_t* tx, size_t tx_len, uint8_t* rx,
                                             size_t rx_len) const noexcept
    {
        lhal_if_v2_i2c_msg_t msgs[2] = {
            {const_cast<uint8_t*>(tx), tx_len, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
            {rx, rx_len, LHAL_IF_V2_I2C_FLAG_READ},
        };
        return _bus.transfer(_target, msgs, 2u);
    }

    inline lhal_if_v2_status_t readRegister(uint8_t reg, uint8_t* rx, size_t rx_len) const noexcept
    {
        return writeThenRead(&reg, 1u, rx, rx_len);
    }

    inline lhal_if_v2_status_t writeRegister(uint8_t reg, const uint8_t* tx, size_t tx_len) const noexcept
    {
        if (tx == nullptr && tx_len > 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        lhal_if_v2_i2c_msg_t msgs[2] = {
            {&reg, 1u, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
            {const_cast<uint8_t*>(tx), tx_len, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_START},
        };
        return _bus.transfer(_target, msgs, 2u);
    }

private:
    I2cHandle _bus{};
    lhal_if_v2_i2c_target_t _target{};
};

}  // namespace lhal_if::v2

#endif  // LHAL_IF_V2_BUS_I2C_HPP_
