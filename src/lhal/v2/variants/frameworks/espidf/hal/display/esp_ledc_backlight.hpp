// SPDX-License-Identifier: MIT
//
// ESP-IDF LEDC PWM backlight provider implementing `display::BrightnessHandle`.
// Falls back cleanly out of compilation when <driver/ledc.h> is unavailable.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LEDC_BACKLIGHT_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LEDC_BACKLIGHT_HPP_

#include "../../../../../hal/display/backlight.hpp"

#if defined(ESP_PLATFORM) && defined(__has_include)
#if __has_include(<driver/ledc.h>) && __has_include(<soc/soc_caps.h>)
#define LHAL_V2_HAS_ESP_LEDC_BACKLIGHT 1
#endif
#endif

#if defined(LHAL_V2_HAS_ESP_LEDC_BACKLIGHT)

#include <driver/ledc.h>
#include <esp_idf_version.h>
#include <soc/soc_caps.h>

#include <cstdint>

namespace lhal::v2::variants::frameworks::espidf::display {

/// PWM backlight driven by ESP-IDF LEDC (9-bit resolution, 0..512 duty).
/// Drives a local MCU GPIO pin only (do not pass a remote Hal GPIO group).
/// Timer index is `(channel >> 1) & 3` and is shared with the adjacent channel.
/// The `GPIOGroup` passed to `begin()` must outlive this object, and this
/// object must outlive all calls through issued `BrightnessHandle` values.
class EspLedcBacklight {
public:
    constexpr EspLedcBacklight()                         = default;
    EspLedcBacklight(const EspLedcBacklight&)            = delete;
    EspLedcBacklight& operator=(const EspLedcBacklight&) = delete;

    ~EspLedcBacklight() noexcept
    {
        end();
    }

    [[nodiscard]] lhal_if_v2_status_t begin(gpio::GPIOGroup& gpio, types::gpio_number_t pin, uint32_t freq_hz = 44100u,
                                            uint8_t channel  = static_cast<uint8_t>(LEDC_CHANNEL_MAX - 1),
                                            bool active_high = true, uint16_t initial_level = 0u) noexcept
    {
        if (pin < 0 || freq_hz == 0u || channel >= static_cast<uint8_t>(LEDC_CHANNEL_MAX)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        auto resolved = gpio.tryGetPin(pin);
        if (!resolved.has_value()) {
            return static_cast<lhal_if_v2_status_t>(resolved.error());
        }
        end();

        // Pre-load the OFF logic level and configure push-pull output before LEDC
        // takes over so open-drain flags are cleared and no startup flash occurs.
        (void)resolved->write(!active_high);
        auto mode = resolved->setMode(types::gpio_mode_t::Output);
        if (!mode.has_value()) {
            return static_cast<lhal_if_v2_status_t>(mode.error());
        }
        (void)resolved->write(!active_high);

        const auto timer_num = static_cast<ledc_timer_t>((channel >> 1) & 3u);
        const auto ch_num    = static_cast<ledc_channel_t>(channel);

        ledc_timer_config_t timer_cfg{};
        timer_cfg.speed_mode      = kSpeedMode;
        timer_cfg.duty_resolution = kDutyResolution;
        timer_cfg.timer_num       = timer_num;
        timer_cfg.freq_hz         = freq_hz;
        timer_cfg.clk_cfg         = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timer_cfg) != ESP_OK) {
            return LHAL_IF_V2_IO_ERROR;
        }

        ledc_channel_config_t ch_cfg{};
        ch_cfg.gpio_num   = static_cast<int>(pin);
        ch_cfg.speed_mode = kSpeedMode;
        ch_cfg.channel    = ch_num;
        ch_cfg.timer_sel  = timer_num;
        ch_cfg.duty       = active_high ? 0u : kDutyMax;
        ch_cfg.hpoint     = 0;
#if !defined(ESP_IDF_VERSION) || ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
        ch_cfg.intr_type = LEDC_INTR_DISABLE;
#endif
        if (ledc_channel_config(&ch_cfg) != ESP_OK) {
            return LHAL_IF_V2_IO_ERROR;
        }

        _pin         = *resolved;
        _channel     = ch_num;
        _active_high = active_high;
        _level       = 0u;
        _token       = lhal::v2::display::detail::nextToken();

        const auto st = applyLevel(initial_level);
        if (st != LHAL_IF_V2_OK) {
            end();
            return st;
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_token != 0u) {
            (void)ledc_stop(kSpeedMode, _channel, _active_high ? 0u : 1u);
            // Detach GPIO from the LEDC output matrix so reusing the pin or channel
            // does not leave stale PWM routed to the old pad.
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
#if defined(SOC_LEDC_SUPPORT_HS_MODE) && SOC_LEDC_SUPPORT_HS_MODE
    static constexpr ledc_mode_t kSpeedMode = LEDC_HIGH_SPEED_MODE;
#else
    static constexpr ledc_mode_t kSpeedMode = LEDC_LOW_SPEED_MODE;
#endif
    static constexpr ledc_timer_bit_t kDutyResolution = LEDC_TIMER_9_BIT;
    static constexpr uint32_t kDutyMax                = (1u << 9);

    lhal_if_v2_status_t applyLevel(uint16_t level) noexcept
    {
        uint32_t duty = 0u;
        if (level > 0u) {
            duty = (static_cast<uint32_t>(level) * kDutyMax + 32767u) / 65535u;
            if (duty == 0u) {
                duty = 1u;
            } else if (duty > kDutyMax) {
                duty = kDutyMax;
            }
        }
        const uint32_t hw_duty = _active_high ? duty : (kDutyMax - duty);
        if (ledc_set_duty(kSpeedMode, _channel, hw_duty) != ESP_OK ||
            ledc_update_duty(kSpeedMode, _channel) != ESP_OK) {
            return LHAL_IF_V2_IO_ERROR;
        }
        _level = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opSetLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<EspLedcBacklight*>(ctx);
        if (self == nullptr || self->_token == 0u || self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->applyLevel(level);
    }

    static lhal_if_v2_status_t opGetLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<EspLedcBacklight*>(ctx);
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
        &EspLedcBacklight::opSetLevel,
        &EspLedcBacklight::opGetLevel,
    };

    gpio::Pin _pin{};
    ledc_channel_t _channel = static_cast<ledc_channel_t>(LEDC_CHANNEL_MAX - 1);
    bool _active_high       = true;
    uint16_t _level         = 0u;
    uint64_t _token         = 0u;
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // LHAL_V2_HAS_ESP_LEDC_BACKLIGHT
#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LEDC_BACKLIGHT_HPP_
