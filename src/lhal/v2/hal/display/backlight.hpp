// SPDX-License-Identifier: MIT
//
// Backlight switched by a GPIO, independent of the display instance so boards and
// display drivers can keep it off across power-up, reset, and initial framebuffer clear.
#ifndef LHAL_V2_HAL_DISPLAY_BACKLIGHT_HPP_
#define LHAL_V2_HAL_DISPLAY_BACKLIGHT_HPP_

#include "brightness.hpp"
#include "detail.hpp"
#include "../../../../lhal_if/v2/common.h"
#include "../gpio/group.hpp"
#include "../types.hpp"

#include <cstdint>

namespace lhal::v2::display {

/// Simple digital GPIO backlight (non-zero level enables output).
/// The `GPIOGroup` passed to `begin()` must outlive this `GpioBacklight`.
class GpioBacklight {
public:
    constexpr GpioBacklight()                      = default;
    GpioBacklight(const GpioBacklight&)            = delete;
    GpioBacklight& operator=(const GpioBacklight&) = delete;

    ~GpioBacklight() noexcept
    {
        end();
    }

    [[nodiscard]] lhal_if_v2_status_t begin(gpio::GPIOGroup& gpio, types::gpio_number_t pin, bool active_high = true,
                                            uint16_t initial_level = 0u) noexcept
    {
        if (pin < 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        auto resolved = gpio.tryGetPin(pin);
        if (!resolved.has_value()) {
            return static_cast<lhal_if_v2_status_t>(resolved.error());
        }
        const bool on       = (initial_level > 0u) ? active_high : !active_high;
        const bool same_pin = (_token != 0u && _gpio == &gpio && _pin_num == pin);
        const bool prev_on  = (_level > 0u) ? _active_high : !_active_high;
        // Pre-load output latch before enabling output to avoid an active-low glitch.
        if (!same_pin || on != prev_on) {
            (void)resolved->write(on);
        }
        auto mode = resolved->setMode(types::gpio_mode_t::Output);
        if (!mode.has_value()) {
            if (same_pin && on != prev_on) {
                (void)resolved->write(prev_on);
            }
            return static_cast<lhal_if_v2_status_t>(mode.error());
        }
        if (_token != 0u && !same_pin) {
            end();
        }
        _pin         = *resolved;
        _gpio        = &gpio;
        _pin_num     = pin;
        _active_high = active_high;
        _level       = initial_level;
        (void)_pin.write(on);
        _token = detail::nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_token != 0u) {
            (void)_pin.write(!_active_high);
            _token   = 0u;
            _level   = 0u;
            _gpio    = nullptr;
            _pin_num = -1;
        }
    }

    BrightnessHandle handle() noexcept
    {
        if (_token == 0u) {
            return BrightnessHandle{};
        }
        return BrightnessHandle{this, &kOps, _token};
    }

private:
    static lhal_if_v2_status_t opSetLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<GpioBacklight*>(ctx);
        if (self == nullptr || self->_token == 0u || self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        const bool on = (level > 0u) ? self->_active_high : !self->_active_high;
        self->_pin.write(on);
        self->_level = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<GpioBacklight*>(ctx);
        if (self == nullptr || self->_token == 0u || self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->_level;
        return LHAL_IF_V2_OK;
    }

    static constexpr BrightnessOps kOps = {
        &GpioBacklight::opSetLevel,
        &GpioBacklight::opGetLevel,
    };

    gpio::Pin _pin{};
    gpio::GPIOGroup* _gpio        = nullptr;
    types::gpio_number_t _pin_num = -1;
    bool _active_high             = true;
    uint16_t _level               = 0u;
    uint64_t _token               = 0u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_BACKLIGHT_HPP_
