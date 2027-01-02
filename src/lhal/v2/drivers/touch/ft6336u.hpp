// SPDX-License-Identifier: MIT
//
// Supported: FT6336U (run on hardware).
#ifndef LHAL_V2_DRIVERS_TOUCH_FT6336U_HPP_
#define LHAL_V2_DRIVERS_TOUCH_FT6336U_HPP_
#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"
#include <string.h>

namespace lhal::v2::drivers::touch {
// FocalTech FT6336U self-capacitive touch controller (two points). GPIO callbacks own pulse timing and INT polarity.
// The bus and gpio_ctx must outlive the open panel.
struct Ft6336uConfig {
    uint16_t i2c_addr     = 0x38u;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 319, min_y = 0, max_y = 319;
    uint16_t max_points = 2u;
    input::TouchAxisConfig axis{};
    /// Reads after the first one until two in a row agree. Zero selects a single read. With one,
    /// a report that changes between the two reads ends in BUSY: about 5% of the reads of a moving
    /// finger on a CoreS3.
    uint8_t stable_read_retries             = 2u;
    bool (*read_int_active)(void*) noexcept = nullptr;
    void (*pulse_reset)(void*) noexcept     = nullptr;
    void (*pulse_wake)(void*) noexcept      = nullptr;
    void* gpio_ctx                          = nullptr;
};

class Ft6336uTouch final : public input::TouchDevice<Ft6336uTouch, 2> {
public:
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Ft6336uConfig& cfg = {}) noexcept
    {
        if (!bus.valid() || !cfg.max_points || cfg.max_points > 2 || cfg.min_x > cfg.max_x || cfg.min_y > cfg.max_y ||
            cfg.i2c_addr > 0x7f)
            return LHAL_IF_V2_INVALID_ARGUMENT;
        // Invalid arguments preserve the live panel. Hardware setup invalidates it.
        end();
        auto status = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;
        if (cfg.pulse_reset) cfg.pulse_reset(cfg.gpio_ctx);
        status = writeReg(0x00, 0x00);
        if (status != LHAL_IF_V2_OK) return status;
        uint8_t identity[6];
        status = normalizeBusStatus(_device.readRegister(0xa3, identity, sizeof(identity)));
        if (status != LHAL_IF_V2_OK) return status;
        if (!identity[5]) return LHAL_IF_V2_DEVICE_MISMATCH;
        status = writeReg(0xa4, 0x00);
        if (status != LHAL_IF_V2_OK) return status;
        _observed        = false;
        _last_had_active = false;
        _sleeping        = false;
        uint32_t caps    = LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID | LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT |
                        LHAL_IF_V2_TOUCH_PANEL_CAP_POWER;
        if (cfg.max_points > 1) caps |= LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 1, 1, 0},
                                  cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        if (_sleeping) return LHAL_IF_V2_WOULD_BLOCK;
        // An inactive line may still have a final release pending.
        if (_observed && !_last_had_active && _cfg.read_int_active && !_cfg.read_int_active(_cfg.gpio_ctx))
            return LHAL_IF_V2_WOULD_BLOCK;
        uint8_t buffers[2][13];
        const size_t length = 1u + 6u * _cfg.max_points;
        uint8_t* data       = buffers[0];
        for (unsigned attempt = 0;; ++attempt) {
            data              = buffers[attempt & 1u];
            const auto status = normalizeBusStatus(_device.readRegister(0x02, data, length));
            if (status != LHAL_IF_V2_OK) return status;
            if (!_cfg.stable_read_retries || (attempt && memcmp(data, buffers[(attempt - 1u) & 1u], length) == 0))
                break;
            // Never publish a torn sample when retries are exhausted.
            if (attempt == _cfg.stable_read_retries) return LHAL_IF_V2_BUSY;
        }
        unsigned records = data[0] & 0x0fu;
        if (records > _cfg.max_points) records = _cfg.max_points;
        count            = 0;
        _last_had_active = false;
        for (unsigned i = 0; i < records && count < capacity; ++i) {
            const auto* d        = data + 1 + 6 * i;
            const unsigned event = d[0] >> 6;
            if (event == 3) continue;
            auto& p    = points[count++];
            p.x        = ((d[0] & 15) << 8) | d[1];
            p.y        = ((d[2] & 15) << 8) | d[3];
            p.id       = d[2] >> 4;
            p.size     = event == 1 ? 0 : 1;
            p.pressure = p.size;  // Unmeasured like size: binary, 1 in contact and 0 on lift-up.
            p.flags    = 0;
            if (p.size) _last_had_active = true;
        }
        _observed = true;
        return LHAL_IF_V2_OK;
    }

    const void* queryExtRaw(uint32_t id) noexcept
    {
        static constexpr lhal_if_v2_touch_panel_ext_power_t power{nullptr, setSleep};
        return id == LHAL_IF_V2_TOUCH_PANEL_EXT_POWER ? &power : nullptr;
    }

private:
    lhal_if_v2_status_t writeReg(uint8_t reg, uint8_t value) noexcept
    {
        const uint8_t bytes[] = {reg, value};
        return normalizeBusStatus(_device.write(bytes, sizeof(bytes)));
    }
    static lhal_if_v2_status_t setSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Ft6336uTouch*>(ctx);
        if (!self || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        // A repeated wake must not publish a release over a live contact.
        const bool target = (sleep != 0);
        if (self->_sleeping == target) return LHAL_IF_V2_OK;
        if (!target && self->_cfg.pulse_wake) self->_cfg.pulse_wake(self->_cfg.gpio_ctx);
        const auto status = self->writeReg(0xa5, target ? 0x03 : 0x01);
        if (status == LHAL_IF_V2_OK) {
            self->_sleeping        = target;
            self->_last_had_active = false;
            self->_observed        = true;
            self->publishEmpty();
        }
        return status;
    }
    lhal_if::v2::I2cDevice _device{};
    Ft6336uConfig _cfg{};
    bool _observed        = false;
    bool _last_had_active = false;
    bool _sleeping        = false;
};
}  // namespace lhal::v2::drivers::touch
#endif
