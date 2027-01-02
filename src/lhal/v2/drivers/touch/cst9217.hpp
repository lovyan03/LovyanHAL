// SPDX-License-Identifier: MIT
//
// Supported: CST9217 (host tests only).
#ifndef LHAL_V2_DRIVERS_TOUCH_CST9217_HPP_
#define LHAL_V2_DRIVERS_TOUCH_CST9217_HPP_
#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"
#include "../../hal/runtime/runtime.hpp"

namespace lhal::v2::drivers::touch {

// Hynitron CST9217 two-point capacitive touch controller (e.g. M5StopWatch at
// 0x5A). Uses 16-bit big-endian command/register addressing and requires an
// ACK write `{0xD0, 0x00, 0xAB}` after each coordinate report.
// Covered by host tests only; not yet verified on hardware.
// The bus and gpio_ctx must outlive the open panel.
struct Cst9217Config {
    uint16_t i2c_addr     = 0x5Au;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 465, min_y = 0, max_y = 465;
    uint16_t max_points = 2u;
    input::TouchAxisConfig axis{};
    void (*delay_ms)(void*, uint32_t) noexcept = nullptr;
    void (*pulse_reset)(void*) noexcept        = nullptr;
    void* gpio_ctx                             = nullptr;
};

class Cst9217Touch final : public input::TouchDevice<Cst9217Touch, 2> {
public:
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Cst9217Config& cfg = {}) noexcept
    {
        if (!bus.valid() || !cfg.max_points || cfg.max_points > 2u || cfg.min_x > cfg.max_x || cfg.min_y > cfg.max_y ||
            cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Invalid arguments preserve the live panel. Hardware setup invalidates it.
        end();
        auto status = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;
        if (cfg.pulse_reset) cfg.pulse_reset(cfg.gpio_ctx);

        // Enter debug-info mode to verify checkcode (0xCACA) and chip type (0x9217).
        status = writeReg16(0xD101u);
        if (status != LHAL_IF_V2_OK) return status;
        delayMs(10u);

        auto failExitDebug = [&](lhal_if_v2_status_t err) noexcept -> lhal_if_v2_status_t {
            (void)writeReg16(0xD109u);
            return err;
        };

        uint8_t data[4]{};
        status = readReg16(0xD1FCu, data, sizeof(data));
        if (status != LHAL_IF_V2_OK) return failExitDebug(status);
        if (data[2] != 0xCAu || data[3] != 0xCAu) return failExitDebug(LHAL_IF_V2_DEVICE_MISMATCH);

        status = readReg16(0xD204u, data, sizeof(data));
        if (status != LHAL_IF_V2_OK) return failExitDebug(status);
        const uint16_t chip_type = static_cast<uint16_t>(data[2] | (static_cast<uint16_t>(data[3]) << 8));
        if (chip_type != 0x9217u) return failExitDebug(LHAL_IF_V2_DEVICE_MISMATCH);

        status = writeReg16(0xD109u);
        if (status != LHAL_IF_V2_OK) return status;
        delayMs(5u);

        uint32_t caps = LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID;
        if (cfg.max_points > 1u) caps |= LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 1u, 1u, 0u},
                                  cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        uint8_t data[kReportLength]{};
        const auto read_st               = readReg16(0xD000u, data, sizeof(data));
        static constexpr uint8_t kAck[3] = {0xD0u, 0x00u, 0xABu};
        const auto ack_st                = normalizeBusStatus(_device.write(kAck, sizeof(kAck)));
        if (read_st != LHAL_IF_V2_OK) return read_st;
        if (ack_st != LHAL_IF_V2_OK) return ack_st;

        if (data[6] != 0xABu || data[0] == 0xABu || data[0] == 0u) {
            count = 0u;
            return LHAL_IF_V2_OK;
        }

        uint16_t slots = data[5] & 0x7Fu;
        if (slots > 2u) slots = 2u;

        count            = 0u;
        uint8_t used_ids = 0u;
        for (uint16_t i = 0u; i < slots && count < _cfg.max_points && count < capacity; ++i) {
            const size_t off  = static_cast<size_t>(i * 5u + (i ? 2u : 0u));
            const uint8_t id  = static_cast<uint8_t>(data[off] >> 4);
            const uint8_t evt = static_cast<uint8_t>(data[off] & 0x0Fu);
            if (evt != kEventPressed || id >= 2u || (used_ids & static_cast<uint8_t>(1u << id)) != 0u) {
                continue;
            }
            used_ids |= static_cast<uint8_t>(1u << id);
            auto& p    = points[count++];
            p.x        = static_cast<int32_t>((static_cast<uint16_t>(data[off + 1]) << 4) |
                                              static_cast<uint16_t>(data[off + 3] >> 4));
            p.y        = static_cast<int32_t>((static_cast<uint16_t>(data[off + 2]) << 4) |
                                              static_cast<uint16_t>(data[off + 3] & 0x0Fu));
            p.id       = id;
            p.size     = 1u;
            p.pressure = 1u;
            p.flags    = 0u;
        }
        return LHAL_IF_V2_OK;
    }

private:
    static constexpr size_t kReportLength  = 15u;
    static constexpr uint8_t kEventPressed = 0x06u;

    void delayMs(uint32_t ms) noexcept
    {
        if (_cfg.delay_ms)
            _cfg.delay_ms(_cfg.gpio_ctx, ms);
        else
            runtime::delayMs(ms);
    }

    lhal_if_v2_status_t writeReg16(uint16_t reg) noexcept
    {
        const uint8_t buf[2] = {static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg & 0xFFu)};
        return normalizeBusStatus(_device.write(buf, sizeof(buf)));
    }

    lhal_if_v2_status_t readReg16(uint16_t reg, uint8_t* out, size_t len) noexcept
    {
        const uint8_t buf[2] = {static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg & 0xFFu)};
        return normalizeBusStatus(_device.writeThenRead(buf, sizeof(buf), out, len));
    }

    lhal_if::v2::I2cDevice _device{};
    Cst9217Config _cfg{};
};

}  // namespace lhal::v2::drivers::touch

#endif  // LHAL_V2_DRIVERS_TOUCH_CST9217_HPP_
