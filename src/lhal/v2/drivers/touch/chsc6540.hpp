// SPDX-License-Identifier: MIT
//
// Supported: CHSC6540 (host tests only).
#ifndef LHAL_V2_DRIVERS_TOUCH_CHSC6540_HPP_
#define LHAL_V2_DRIVERS_TOUCH_CHSC6540_HPP_
#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"

#include <cstring>

namespace lhal::v2::drivers::touch {

// CHSC6540 capacitive touch controller (e.g. M5Tough at 0x2E).
// GPIO callbacks own reset pulse timing and INT polarity (active-low).
// The bus and gpio_ctx must outlive the open panel.
struct Chsc6540Config {
    uint16_t i2c_addr     = 0x2Eu;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 319, min_y = 0, max_y = 239;
    uint16_t max_points = 2u;
    input::TouchAxisConfig axis{};
    // Unlike Ft6336uTouch (which returns BUSY on retry exhaustion), exhausting retries
    // with valid moving points returns the latest sample so flicks are not dropped.
    uint8_t stable_read_retries             = 4u;  // Zero selects a single read.
    bool (*read_int_active)(void*) noexcept = nullptr;
    void (*pulse_reset)(void*) noexcept     = nullptr;
    void* gpio_ctx                          = nullptr;
};

class Chsc6540Touch final : public input::TouchDevice<Chsc6540Touch, 2> {
public:
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Chsc6540Config& cfg = {}) noexcept
    {
        if (!bus.valid() || !cfg.max_points || cfg.max_points > 2u || cfg.min_x > cfg.max_x || cfg.min_y > cfg.max_y ||
            cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Invalid arguments preserve the live panel. Hardware setup invalidates it.
        end();
        auto status = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) {
            return status;
        }
        _cfg = cfg;
        if (cfg.pulse_reset) {
            cfg.pulse_reset(cfg.gpio_ctx);
        }
        static constexpr uint8_t kIrqModeCmd[2] = {0x5Au, 0x5Au};
        status                                  = normalizeBusStatus(_device.write(kIrqModeCmd, sizeof(kIrqModeCmd)));
        if (status != LHAL_IF_V2_OK) {
            return status;
        }
        _observed        = false;
        _last_had_active = false;
        const uint32_t caps =
            (cfg.max_points > 1u) ? static_cast<uint32_t>(LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH) : 0u;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 1u, 1u, 0u},
                                  cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        if (_cfg.read_int_active && !_cfg.read_int_active(_cfg.gpio_ctx)) {
            if (_observed && !_last_had_active) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            // Emit lift-up / initial idle observation cleanly without an unnecessary read.
            count            = 0u;
            _last_had_active = false;
            _observed        = true;
            return LHAL_IF_V2_OK;
        }

        const size_t length = static_cast<size_t>(6u * _cfg.max_points - 1u);
        uint8_t buffers[2][11]{};
        uint8_t* data   = buffers[0];
        bool have_valid = false;
        for (unsigned attempt = 0u;; ++attempt) {
            uint8_t* cur      = buffers[attempt & 1u];
            const auto status = normalizeBusStatus(_device.readRegister(0x02u, cur, length));
            if (status != LHAL_IF_V2_OK) {
                return status;
            }
            const bool valid_count = (cur[0] <= 2u);
            if (valid_count) {
                data = cur;
                if (!_cfg.stable_read_retries ||
                    (have_valid && std::memcmp(cur, buffers[(attempt - 1u) & 1u], length) == 0)) {
                    have_valid = true;
                    break;
                }
                have_valid = true;
            } else {
                have_valid = false;
            }
            if (attempt == _cfg.stable_read_retries) {
                if (!have_valid) {
                    return LHAL_IF_V2_PROTOCOL_ERROR;
                }
                // Exhausted retries while valid points are moving: keep latest sample so flicks are not dropped.
                break;
            }
        }

        unsigned records = data[0];
        if (records > _cfg.max_points) {
            records = _cfg.max_points;
        }
        if (records > capacity) {
            records = capacity;
        }
        count = 0u;
        for (unsigned i = 0u; i < records; ++i) {
            const uint8_t* d = &data[1u + 6u * i];
            auto& p          = points[count++];
            p.x              = static_cast<int32_t>(((d[0] & 0x0Fu) << 8) | d[1]);
            p.y              = static_cast<int32_t>(((d[2] & 0x0Fu) << 8) | d[3]);
            p.id             = static_cast<uint16_t>(i);
            p.size           = 1u;
            p.pressure       = 1u;  // Binary contact indicator (unmeasured).
            p.flags          = 0u;
        }
        _last_had_active = (count > 0u);
        _observed        = true;
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if::v2::I2cDevice _device{};
    Chsc6540Config _cfg{};
    bool _observed        = false;
    bool _last_had_active = false;
};

}  // namespace lhal::v2::drivers::touch

#endif  // LHAL_V2_DRIVERS_TOUCH_CHSC6540_HPP_
