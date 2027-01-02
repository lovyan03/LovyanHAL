// SPDX-License-Identifier: MIT
//
// Supported: GT911 (run on hardware).
//
// Goodix GT911 capacitive multi-touch controller driver (up to 5 points) over I2C.
#ifndef LHAL_V2_DRIVERS_TOUCH_GT911_HPP_
#define LHAL_V2_DRIVERS_TOUCH_GT911_HPP_

#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"

#include <cstdint>

namespace lhal::v2::drivers::touch {

struct Gt911Config {
    uint16_t i2c_addr     = 0x14u;  // 0x14 (INT high on reset release) or 0x5D
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 719, min_y = 0, max_y = 1279;
    uint16_t max_points = 5u;
    input::TouchAxisConfig axis{};
};

class Gt911Touch final : public input::TouchDevice<Gt911Touch, 5> {
public:
    static constexpr uint16_t kDefaultAddr1 = 0x14u;
    static constexpr uint16_t kDefaultAddr2 = 0x5Du;

    /// The controller must be out of reset with its configuration loaded: after the reset,
    /// hold INT low for 50 ms, then release it. INVALID_STATE means it has no configuration
    /// (it answers on I2C, but does not scan).
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Gt911Config& cfg = {}) noexcept
    {
        if (!bus.valid() || cfg.max_points == 0u || cfg.max_points > 5u || cfg.min_x > cfg.max_x ||
            cfg.min_y > cfg.max_y || cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        auto status = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;

        // 0x8048: X output max and Y output max (little-endian). All zero without a configuration.
        static constexpr uint8_t kRangeReg[2] = {0x80u, 0x48u};
        uint8_t range[4]{};
        status = normalizeBusStatus(_device.writeThenRead(kRangeReg, sizeof(kRangeReg), range, sizeof(range)));
        if (status != LHAL_IF_V2_OK) return status;
        if ((range[0] | range[1]) == 0u || (range[2] | range[3]) == 0u) return LHAL_IF_V2_INVALID_STATE;

        // Clear status register 0x814E to confirm communication and arm fresh reports.
        status = clearStatus();
        if (status != LHAL_IF_V2_OK) return status;

        uint32_t caps = LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID | LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE;
        if (cfg.max_points > 1u) caps |= LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 255u, 1u, 0u},
                                  cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        static constexpr uint8_t kStatusReg[2] = {0x81u, 0x4Eu};
        uint8_t status_byte                    = 0u;
        auto st = normalizeBusStatus(_device.writeThenRead(kStatusReg, sizeof(kStatusReg), &status_byte, 1u));
        if (st != LHAL_IF_V2_OK) return st;

        // Bit 7 (buffer status) = 0 means no new scan frame is ready yet.
        if ((status_byte & 0x80u) == 0u) {
            return LHAL_IF_V2_WOULD_BLOCK;
        }

        const uint8_t raw_count = static_cast<uint8_t>(status_byte & 0x0Fu);
        count                   = 0u;

        if (raw_count > 5u) {
            // Not a release: keep the previous frame and ask for a new report.
            (void)clearStatus();
            return LHAL_IF_V2_PROTOCOL_ERROR;
        }
        if (raw_count > 0u) {
            const uint8_t to_read = (raw_count > _cfg.max_points) ? static_cast<uint8_t>(_cfg.max_points) : raw_count;
            static constexpr uint8_t kPtReg[2] = {0x81u, 0x4Fu};
            uint8_t buf[5u * 8u]{};
            st = normalizeBusStatus(
                _device.writeThenRead(kPtReg, sizeof(kPtReg), buf, static_cast<size_t>(to_read) * 8u));
            if (st != LHAL_IF_V2_OK) return st;

            for (uint8_t i = 0u; i < to_read && count < capacity; ++i) {
                const uint8_t* p = &buf[static_cast<size_t>(i) * 8u];
                const int32_t x =
                    static_cast<int32_t>(static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8u));
                const int32_t y =
                    static_cast<int32_t>(static_cast<uint16_t>(p[3]) | (static_cast<uint16_t>(p[4]) << 8u));
                const uint16_t sz =
                    static_cast<uint16_t>(static_cast<uint16_t>(p[5]) | (static_cast<uint16_t>(p[6]) << 8u));
                auto& dst    = points[count++];
                dst.x        = x;
                dst.y        = y;
                dst.id       = p[0];
                dst.size     = (sz > 0u) ? sz : 1u;
                dst.pressure = 1u;
                dst.flags    = 0u;
            }
        }

        // Writing 0x00 to 0x814E asks for the next report. The points are already read, so a
        // failure here does not drop them: at worst the same report is read again.
        (void)clearStatus();
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if_v2_status_t clearStatus() noexcept
    {
        static constexpr uint8_t kClear[3] = {0x81u, 0x4Eu, 0x00u};
        return normalizeBusStatus(_device.write(kClear, sizeof(kClear)));
    }

    lhal_if::v2::I2cDevice _device{};
    Gt911Config _cfg{};
};

}  // namespace lhal::v2::drivers::touch

#endif  // LHAL_V2_DRIVERS_TOUCH_GT911_HPP_
