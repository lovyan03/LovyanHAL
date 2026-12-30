// SPDX-License-Identifier: MIT
//
// Supported: CST820 (run on hardware), CST816D (built only), CST816S (not tried).
#ifndef LHAL_V2_DRIVERS_TOUCH_CST820_HPP_
#define LHAL_V2_DRIVERS_TOUCH_CST820_HPP_
#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"

namespace lhal::v2::drivers::touch {

// Hynitron CST816S / CST820 single-point capacitive touch controller (e.g.
// M5StopWatch at 0x15). Many modules enter sleep while idle and NACK I2C until
// touched; `allow_sleep_nack` defers init and treats idle NACKs as no contact.
// INT only pulses for 2 ms on a change, so contact is always read over I2C.
// The bus and gpio_ctx must outlive the open panel.
struct Cst820Config {
    uint16_t i2c_addr     = 0x15u;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 239, min_y = 0, max_y = 239;
    bool allow_sleep_nack = true;
    input::TouchAxisConfig axis{};
    void (*pulse_reset)(void*) noexcept = nullptr;
    void* gpio_ctx                      = nullptr;
};

class Cst820Touch final : public input::TouchDevice<Cst820Touch, 1> {
public:
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Cst820Config& cfg = {}) noexcept
    {
        if (!bus.valid() || cfg.min_x > cfg.max_x || cfg.min_y > cfg.max_y || cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Invalid arguments preserve the live panel. Hardware setup invalidates it.
        end();
        _hw_inited       = false;
        _observed        = false;
        _last_had_active = false;
        _asleep          = false;
        auto status      = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;
        if (cfg.pulse_reset) cfg.pulse_reset(cfg.gpio_ctx);

        const auto init_rc = tryInitController();
        if (init_rc == LHAL_IF_V2_OK) {
            _hw_inited = true;
        } else if (!detectSleep(init_rc)) {
            return init_rc;
        }
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, 0u, 1u, 1u, 1u, 0u}, cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        // An empty write is enough to see that it still sleeps. A failed transfer can make the bus
        // recover, which is too slow to repeat for every poll.
        if (_asleep) {
            if (ping() == LHAL_IF_V2_I2C_NO_ACK) return reportIdle(count);
            _asleep = false;
        }
        if (!_hw_inited) {
            const auto init_rc = tryInitController();
            if (init_rc != LHAL_IF_V2_OK) return detectSleep(init_rc) ? reportIdle(count) : init_rc;
            _hw_inited = true;
        }

        uint8_t buf[6]{};
        uint8_t raw_count = 0u;
        int retry         = 3;
        do {
            const auto st = normalizeBusStatus(_device.readRegister(0x02u, buf, sizeof(buf)));
            if (st != LHAL_IF_V2_OK) {
                return (!_last_had_active && detectSleep(st)) ? reportIdle(count) : st;
            }
            raw_count = buf[0];
        } while (raw_count > 1u && --retry > 0);
        if (raw_count > 1u) {
            raw_count = 0u;
        }

        if (raw_count == 1u && capacity >= 1u) {
            points[0].x        = static_cast<int32_t>(((buf[1] & 0x0Fu) << 8) | buf[2]);
            points[0].y        = static_cast<int32_t>(((buf[3] & 0x0Fu) << 8) | buf[4]);
            points[0].id       = 0u;
            points[0].size     = 1u;
            points[0].pressure = 1u;
            points[0].flags    = 0u;
            count              = 1u;
            _last_had_active   = true;
        } else {
            count            = 0u;
            _last_had_active = false;
        }
        _observed = true;
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if_v2_status_t ping() noexcept
    {
        return normalizeBusStatus(_device.write(nullptr, 0u));
    }

    // Some I2C drivers (ESP-IDF) report a missing ACK like any other bus error, so ask again with
    // an empty write, which every backend answers with I2C_NO_ACK when nobody is there.
    bool detectSleep(lhal_if_v2_status_t failure) noexcept
    {
        _asleep = _cfg.allow_sleep_nack && (failure == LHAL_IF_V2_I2C_NO_ACK ||
                                            (failure == LHAL_IF_V2_I2C_BUS_ERROR && ping() == LHAL_IF_V2_I2C_NO_ACK));
        return _asleep;
    }

    lhal_if_v2_status_t reportIdle(uint16_t& count) noexcept
    {
        if (_observed && !_last_had_active) return LHAL_IF_V2_WOULD_BLOCK;
        count            = 0u;
        _last_had_active = false;
        _observed        = true;
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t writeReg8(uint8_t reg, uint8_t val) noexcept
    {
        const uint8_t buf[2] = {reg, val};
        return normalizeBusStatus(_device.write(buf, sizeof(buf)));
    }

    lhal_if_v2_status_t tryInitController() noexcept
    {
        auto st = writeReg8(0x00u, 0x00u);
        if (st != LHAL_IF_V2_OK) return st;
        uint8_t id[3]{};
        st = normalizeBusStatus(_device.readRegister(0xA7u, id, sizeof(id)));
        if (st != LHAL_IF_V2_OK) return st;
        // Edge-triggered 2 ms INT pulse on change (continuous pulses degrade accuracy).
        st = writeReg8(0xFAu, 0x20u);
        if (st != LHAL_IF_V2_OK) return st;
        return writeReg8(0xEDu, 20u);
    }

    lhal_if::v2::I2cDevice _device{};
    bool _asleep = false;
    Cst820Config _cfg{};
    bool _hw_inited       = false;
    bool _observed        = false;
    bool _last_had_active = false;
};

}  // namespace lhal::v2::drivers::touch

#endif  // LHAL_V2_DRIVERS_TOUCH_CST820_HPP_
