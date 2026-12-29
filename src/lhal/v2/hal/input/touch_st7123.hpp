// SPDX-License-Identifier: MIT
//
// Sitronix ST7123 / ST7121 integrated capacitive touch controller driver over I2C
// (up to 10 points, big-endian 16-bit register addressing).
#ifndef LHAL_V2_HAL_INPUT_TOUCH_ST7123_HPP_
#define LHAL_V2_HAL_INPUT_TOUCH_ST7123_HPP_

#include "touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"

#include <cstdint>

namespace lhal::v2::input {

/// Tab5 panel classification from touch probe results (pure helper for unit testing).
enum class Tab5PanelKind : uint8_t {
    Unknown  = 0u,
    Ili9881c = 1u,
    St7123   = 2u,
    St7121   = 3u,
};

/// Classify Tab5 display panel from touch probe results without guessing:
/// - ST touch FW version 1 -> ST7121
/// - ST touch FW version 3 -> ST7123
/// - No ST response + GT911 ACK -> ILI9881C
/// - Anything else -> Unknown (do not initialize display)
inline constexpr Tab5PanelKind classifyTab5Panel(bool st_fw_ok, uint8_t st_fw_version, bool gt911_ack) noexcept
{
    if (st_fw_ok) {
        if (st_fw_version == 1u) return Tab5PanelKind::St7121;
        if (st_fw_version == 3u) return Tab5PanelKind::St7123;
        return Tab5PanelKind::Unknown;
    }
    if (gt911_ack) {
        return Tab5PanelKind::Ili9881c;
    }
    return Tab5PanelKind::Unknown;
}

struct St7123Config {
    uint16_t i2c_addr     = 0x55u;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 719, min_y = 0, max_y = 1279;
    uint16_t max_points = 5u;
    TouchAxisConfig axis{};
};

class St7123Touch final : public TouchDevice<St7123Touch, 10> {
public:
    static constexpr uint16_t kDefaultAddr       = 0x55u;
    static constexpr uint16_t kRegFwVersion      = 0x0000u;
    static constexpr uint16_t kRegMaxTouches     = 0x0009u;
    static constexpr uint16_t kRegAdvInfo        = 0x0010u;
    static constexpr uint16_t kRegReportCoord0   = 0x0014u;
    static constexpr size_t kReportBytesPerPoint = 7u;

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const St7123Config& cfg = {}) noexcept
    {
        if (!bus.valid() || cfg.max_points == 0u || cfg.max_points > 10u || cfg.min_x > cfg.max_x ||
            cfg.min_y > cfg.max_y || cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        auto status = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;

        uint8_t fw_ver      = 0u;
        uint8_t max_touches = 0u;
        status              = readReg(kRegFwVersion, &fw_ver, 1u);
        if (status != LHAL_IF_V2_OK) return status;
        status = readReg(kRegMaxTouches, &max_touches, 1u);
        if (status != LHAL_IF_V2_OK) return status;
        if (fw_ver == 0u && max_touches == 0u) {
            return LHAL_IF_V2_DEVICE_MISMATCH;
        }
        _fw_version      = fw_ver;
        _observed        = false;
        _last_had_active = false;

        uint32_t caps = LHAL_IF_V2_TOUCH_CAP_TRACKING_ID | LHAL_IF_V2_TOUCH_CAP_SIZE | LHAL_IF_V2_TOUCH_CAP_PRESSURE;
        if (cfg.max_points > 1u) caps |= LHAL_IF_V2_TOUCH_CAP_MULTI_TOUCH;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 255u, 255u, 0u},
                                  cfg.axis);
    }

    uint8_t fwVersion() const noexcept
    {
        return _fw_version;
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        uint8_t adv_info = 0u;
        auto st          = readReg(kRegAdvInfo, &adv_info, 1u);
        if (st != LHAL_IF_V2_OK) return st;

        // adv_info bit 3 = with_coord.
        if ((adv_info & 0x08u) == 0u) {
            if (_observed && !_last_had_active) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            count            = 0u;
            _last_had_active = false;
            _observed        = true;
            return LHAL_IF_V2_OK;
        }

        uint8_t hw_max = 0u;
        st             = readReg(kRegMaxTouches, &hw_max, 1u);
        if (st != LHAL_IF_V2_OK) return st;
        if (hw_max > 10u) hw_max = 10u;

        count = 0u;
        if (hw_max > 0u) {
            uint8_t buf[10u * kReportBytesPerPoint]{};
            st = readReg(kRegReportCoord0, buf, static_cast<size_t>(hw_max) * kReportBytesPerPoint);
            if (st != LHAL_IF_V2_OK) return st;

            for (uint8_t i = 0u; i < hw_max && count < capacity; ++i) {
                const uint8_t* p = &buf[static_cast<size_t>(i) * kReportBytesPerPoint];
                if ((p[0] & 0x80u) == 0u) continue;  // valid bit
                const int32_t x = static_cast<int32_t>((static_cast<uint16_t>(p[0] & 0x3Fu) << 8u) | p[1]);
                const int32_t y = static_cast<int32_t>((static_cast<uint16_t>(p[2]) << 8u) | p[3]);
                auto& dst       = points[count++];
                dst.x           = x;
                dst.y           = y;
                dst.id          = i;
                dst.size        = (p[4] > 0u) ? p[4] : 1u;
                dst.pressure    = (p[5] > 0u) ? p[5] : 1u;
                dst.flags       = 0u;
            }
        }

        _last_had_active = (count > 0u);
        _observed        = true;
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if_v2_status_t readReg(uint16_t reg, uint8_t* dst, size_t len) noexcept
    {
        const uint8_t addr[2] = {static_cast<uint8_t>(reg >> 8u), static_cast<uint8_t>(reg & 0xFFu)};
        return normalizeBusStatus(_device.writeThenRead(addr, sizeof(addr), dst, len));
    }

    lhal_if::v2::I2cDevice _device{};
    St7123Config _cfg{};
    uint8_t _fw_version   = 0u;
    bool _observed        = false;
    bool _last_had_active = false;
};

}  // namespace lhal::v2::input

#endif  // LHAL_V2_HAL_INPUT_TOUCH_ST7123_HPP_
