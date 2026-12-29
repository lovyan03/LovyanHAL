// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_GPIO_GPIO_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_GPIO_GPIO_HPP

// GPIO_picosdk implementation for the Raspberry Pi Pico SDK framework variant.
// Wraps hardware/gpio.h. Open-drain is emulated by driving low as output and
// releasing high as input, matching the generic Arduino GPIO contract.
// Authoritative spec: spec/design/gpio.md, spec/design/variants.md.

#include "../../../../../hal/assert.hpp"
#include "../../../../../hal/gpio/gpio.hpp"
#include "../../../../../hal/gpio/group.hpp"
#include "../../../../../hal/gpio/port.hpp"

#if LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#include <hardware/gpio.h>

namespace lhal::v2::gpio {

class Port_picosdk : public gpio::IPort {
public:
    static constexpr uint8_t kWidth = static_cast<uint8_t>(NUM_BANK0_GPIOS);

    constexpr Port_picosdk() = default;

protected:
    void _writePinEncoded(uint32_t encoded_num, bool v) override
    {
        if (encoded_num >= kWidth) return;
        const auto pin = static_cast<unsigned int>(encoded_num);
        if (_open_drain[encoded_num]) {
            if (v) {
                ::gpio_set_dir(pin, false);  // Release to external/internal pull-up.
            } else {
                ::gpio_put(pin, false);  // Set low latch before enabling output.
                ::gpio_set_dir(pin, true);
            }
            return;
        }
        ::gpio_put(pin, v);
    }

    bool _readPinEncoded(uint32_t encoded_num) override
    {
        if (encoded_num >= kWidth) return false;
        return ::gpio_get(static_cast<unsigned int>(encoded_num));
    }

    result_t<void> _setPinModeEncoded(uint32_t encoded_num, types::gpio_mode_t mode) override
    {
        if (encoded_num >= kWidth) {
            return ::lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        namespace bits       = types::gpio_mode_bits;
        const uint8_t value  = static_cast<uint8_t>(mode);
        constexpr auto pulls = bits::pull_up | bits::pull_down;
        if ((value & pulls) == pulls) {
            return ::lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }

        const auto pin       = static_cast<unsigned int>(encoded_num);
        const bool is_output = (value & bits::output) != 0;
        const bool is_od     = is_output && ((value & bits::open_drain) != 0);

        // Configure pulls, direction, and SIO function separately instead of
        // calling gpio_init(): gpio_init() sets input and clears the output
        // latch to 0, which would glitch an already-High output pin (e.g. CS or
        // RESET) low on Output re-configuration. Matching arduino / espidf,
        // re-applying Output preserves the existing latch level.
        // gpio_set_function() also enables the input and clears the overrides
        // that earlier SDK code may have left. A pin that is already on SIO
        // gets that first; any other pin joins SIO only once its direction and
        // latch are set.
        const bool on_sio = ::gpio_get_function(pin) == GPIO_FUNC_SIO;
        if (on_sio) {
            ::gpio_set_function(pin, GPIO_FUNC_SIO);
        }
        ::gpio_set_pulls(pin, (value & bits::pull_up) != 0, (value & bits::pull_down) != 0);
        if (is_od) {
            // Release output drive before arming the low latch so an active
            // High output transitions cleanly to high-Z without a low glitch.
            ::gpio_set_dir(pin, false);
            ::gpio_put(pin, false);
        } else {
            ::gpio_set_dir(pin, is_output);
        }
        if (!on_sio) {
            ::gpio_set_function(pin, GPIO_FUNC_SIO);
        }
        _open_drain[encoded_num] = is_od;
        return {};
    }

    types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<types::gpio_local_pin_t>(encoded_num);
    }

    uint32_t _fromLocalPin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(kWidth), "pin_index out of range");
        return static_cast<uint32_t>(pin_index);
    }

private:
    // Callers serialize mode changes and I/O on the same physical pin.
    // The constexpr GPIO singleton itself remains stateless.
    inline static bool _open_drain[kWidth]{};
};

class GPIO_picosdk : public gpio::IGPIO {
public:
    static constexpr uint8_t portCount = (Port_picosdk::kWidth + 31u) >> 5;

    gpio::IPort* portForPin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_picosdk::kWidth), "pin_index out of range");
        return &_port;
    }
    gpio::IPort* getPort(uint8_t portNumber) const override
    {
        LHAL_ASSERT(portNumber < portCount, "portNumber out of range");
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return Port_picosdk::kWidth;
    }
    uint8_t getPortCount() const override
    {
        return portCount;
    }
    PinLocation locatePin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_picosdk::kWidth), "pin_index out of range");
        return PinLocation{static_cast<uint8_t>(pin_index >> 5), static_cast<uint8_t>(pin_index & 31u)};
    }

    static const GPIO_picosdk* getInstance()
    {
        static constexpr GPIO_picosdk s_gpio_instance{};
        return &s_gpio_instance;
    }

protected:
    constexpr GPIO_picosdk() = default;

    constexpr GPIO_picosdk(const GPIO_picosdk&)            = delete;
    constexpr GPIO_picosdk& operator=(const GPIO_picosdk&) = delete;
    constexpr GPIO_picosdk(GPIO_picosdk&&)                 = delete;
    constexpr GPIO_picosdk& operator=(GPIO_picosdk&&)      = delete;

private:
    mutable Port_picosdk _port{};
};

inline const gpio::IGPIO* getMCUGPIO_picosdk()
{
    return GPIO_picosdk::getInstance();
}

inline const gpio::IGPIO* getGPIO_picosdk()
{
    return getMCUGPIO_picosdk();
}

}  // namespace lhal::v2::gpio

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_GPIO_GPIO_HPP
