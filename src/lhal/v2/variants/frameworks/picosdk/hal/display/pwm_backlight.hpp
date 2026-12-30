// SPDX-License-Identifier: MIT
//
// Standalone Pico SDK hardware PWM backlight provider implementing
// `display::BrightnessHandle` (RP2040 / RP2350).
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_DISPLAY_PWM_BACKLIGHT_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_DISPLAY_PWM_BACKLIGHT_HPP_

#include "../../../../../hal/display/backlight.hpp"

#if defined(LHAL_FRAMEWORK_HAS_PICOSDK) && LHAL_FRAMEWORK_HAS_PICOSDK && \
    !(defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO)

#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>

#include <cstdint>

namespace lhal::v2::variants::frameworks::picosdk::display {

/// PWM backlight driven by an RP2040/RP2350 hardware PWM slice.
///
/// Notes on hardware sharing and clocks:
/// - Each PWM slice is shared by two GPIO pins (`(gpio >> 1) & 7` on RP2040;
///   plus slices 8..11 on RP2350B). If user code uses the sibling pin on the
///   same slice, both channels share the slice frequency (`div` and `wrap`).
///   `begin()` also puts the slice in free-running, trailing-edge mode.
///   `end()` only drives this pin off and clears its own channel; it does not
///   disable the slice so the sibling channel keeps running. A pin 16 numbers
///   away can share the same channel: do not use both for PWM.
/// - A running slice takes a new level at the end of its period. `begin()` on
///   such a slice can show the channel's previous level for up to one period
///   (50 us at 20 kHz).
/// - The divider and wrap are calculated once in `begin()` from
///   `clock_get_hz(clk_sys)`. Changing `clk_sys` afterwards scales the output
///   frequency proportionally without automatic recalculation.
/// - Call `begin()`, `end()`, and handle operations from the owning core only.
/// - The `GPIOGroup` passed to `begin()` must outlive this object, and this
///   object must outlive all calls through issued `BrightnessHandle` values.
class PwmBacklight {
public:
    constexpr PwmBacklight()                     = default;
    PwmBacklight(const PwmBacklight&)            = delete;
    PwmBacklight& operator=(const PwmBacklight&) = delete;

    ~PwmBacklight() noexcept
    {
        end();
    }

    [[nodiscard]] lhal_if_v2_status_t begin(gpio::GPIOGroup& gpio, types::gpio_number_t pin, uint32_t freq_hz = 20000u,
                                            bool active_high = true, uint16_t initial_level = 0u) noexcept
    {
        if (pin < 0 || freq_hz == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint8_t div_int   = 1u;
        uint8_t div_frac4 = 0u;
        uint16_t wrap     = 1u;
        if (!computeDividerAndWrap(clock_get_hz(clk_sys), freq_hz, div_int, div_frac4, wrap)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        auto resolved = gpio.tryGetPin(pin);
        if (!resolved.has_value()) {
            return static_cast<lhal_if_v2_status_t>(resolved.error());
        }
        end();

        // Pre-load the OFF logic level as SIO output before switching to PWM
        // so the backlight never flashes during initialization.
        (void)resolved->write(!active_high);
        auto mode = resolved->setMode(types::gpio_mode_t::Output);
        if (!mode.has_value()) {
            return static_cast<lhal_if_v2_status_t>(mode.error());
        }
        (void)resolved->write(!active_high);

        const unsigned int gpio_num = static_cast<unsigned int>(pin);
        const unsigned int slice    = pwm_gpio_to_slice_num(gpio_num);
        const unsigned int chan     = pwm_gpio_to_channel(gpio_num);

        // Configure the slice without calling pwm_init() so the sibling
        // channel's compare level is not clobbered.
        pwm_set_phase_correct(slice, false);
        pwm_set_clkdiv_mode(slice, PWM_DIV_FREE_RUNNING);
        pwm_set_clkdiv_int_frac4(slice, div_int, div_frac4);
        pwm_set_wrap(slice, wrap);

        const uint16_t off_cc = active_high ? 0u : static_cast<uint16_t>(wrap + 1u);
        pwm_set_chan_level(slice, chan, off_cc);
        // An earlier user may have left this channel inverted. Keep the sibling's setting.
        ::hw_clear_bits(&pwm_hw->slice[slice].csr, chan == 0u ? PWM_CH0_CSR_A_INV_BITS : PWM_CH0_CSR_B_INV_BITS);
        pwm_set_enabled(slice, true);
        gpio_set_function(gpio_num, GPIO_FUNC_PWM);

        _pin         = *resolved;
        _slice       = slice;
        _chan        = chan;
        _wrap        = wrap;
        _active_high = active_high;
        _level       = 0u;
        _token       = lhal::v2::display::detail::nextToken();

        if (initial_level != 0u) {
            return applyLevel(initial_level);
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_token != 0u) {
            const uint16_t off_cc = _active_high ? 0u : static_cast<uint16_t>(_wrap + 1u);
            pwm_set_chan_level(_slice, _chan, off_cc);
            // Switch the pad back to SIO output driven OFF (never floating)
            // without disabling the PWM slice so a sibling channel keeps running.
            (void)_pin.write(!_active_high);
            (void)_pin.setMode(types::gpio_mode_t::Output);
            (void)_pin.write(!_active_high);
            _token = 0u;
            _level = 0u;
        }
    }

    lhal::v2::display::BrightnessHandle handle() noexcept
    {
        if (_token == 0u) {
            return lhal::v2::display::BrightnessHandle{};
        }
        return lhal::v2::display::BrightnessHandle{this, &kOps, _token};
    }

private:
    // Maximum wrap is 65534 so that `wrap + 1` (65535) fits in uint16_t and
    // yields true 100% duty with no narrow off-pulse.
    static constexpr uint32_t kMaxWrap   = 65534u;
    static constexpr uint32_t kMaxPeriod = kMaxWrap + 1u;  // 65535
    static constexpr uint32_t kMinDivRaw = 16u;            // 1.0 in 8.4 fixed point
    static constexpr uint32_t kMaxDivRaw = 4095u;          // 255.9375 in 8.4 fixed point

    static bool computeDividerAndWrap(uint32_t sys_hz, uint32_t freq_hz, uint8_t& out_div_int, uint8_t& out_div_frac4,
                                      uint16_t& out_wrap) noexcept
    {
        if (sys_hz == 0u || freq_hz == 0u) {
            return false;
        }
        // Highest achievable frequency is sys_hz / 2 (div = 1.0, wrap = 1).
        if (freq_hz > sys_hz / 2u) {
            return false;
        }
        // Lowest achievable frequency is (16 * sys_hz) / (4095 * 65535).
        const uint64_t scaled_sys = static_cast<uint64_t>(sys_hz) * 16u;
        const uint64_t max_counts = static_cast<uint64_t>(kMaxDivRaw) * static_cast<uint64_t>(kMaxPeriod);
        if (scaled_sys > static_cast<uint64_t>(freq_hz) * max_counts) {
            return false;
        }

        const uint64_t total_16 = (scaled_sys + (freq_hz / 2u)) / freq_hz;
        uint64_t div_raw        = (total_16 + (kMaxPeriod - 1u)) / kMaxPeriod;
        if (div_raw < kMinDivRaw) {
            div_raw = kMinDivRaw;
        }
        if (div_raw > kMaxDivRaw) {
            return false;
        }
        uint64_t period = (total_16 + (div_raw / 2u)) / div_raw;
        if (period < 2u) {
            period = 2u;
        } else if (period > kMaxPeriod) {
            period = kMaxPeriod;
        }

        out_div_int   = static_cast<uint8_t>(div_raw >> 4);
        out_div_frac4 = static_cast<uint8_t>(div_raw & 0x0Fu);
        out_wrap      = static_cast<uint16_t>(period - 1u);
        return true;
    }

    lhal_if_v2_status_t applyLevel(uint16_t level) noexcept
    {
        const uint32_t duty_max = static_cast<uint32_t>(_wrap) + 1u;
        uint32_t duty           = 0u;
        if (level == 65535u) {
            duty = duty_max;
        } else if (level > 0u) {
            duty = (static_cast<uint32_t>(level) * duty_max + 32767u) / 65535u;
            if (duty == 0u) {
                duty = 1u;
            } else if (duty > duty_max) {
                duty = duty_max;
            }
        }
        const uint16_t hw_cc = static_cast<uint16_t>(_active_high ? duty : (duty_max - duty));
        pwm_set_chan_level(_slice, _chan, hw_cc);
        _level = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opSetLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<PwmBacklight*>(ctx);
        if (self == nullptr || self->_token == 0u || self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->applyLevel(level);
    }

    static lhal_if_v2_status_t opGetLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<PwmBacklight*>(ctx);
        if (self == nullptr || self->_token == 0u || self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->_level;
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal::v2::display::BrightnessOps kOps = {
        &PwmBacklight::opSetLevel,
        &PwmBacklight::opGetLevel,
    };

    gpio::Pin _pin{};
    unsigned int _slice = 0u;
    unsigned int _chan  = 0u;
    uint16_t _wrap      = 0u;
    bool _active_high   = true;
    uint16_t _level     = 0u;
    uint64_t _token     = 0u;
};

}  // namespace lhal::v2::variants::frameworks::picosdk::display

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO
#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_DISPLAY_PWM_BACKLIGHT_HPP_
