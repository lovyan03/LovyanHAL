// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_GPIO_GPIO_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_GPIO_GPIO_HPP

// GPIO_arduino implementation for the arduino framework variant — wraps the
// Arduino API (`pinMode` / `digitalWrite` / `digitalRead`). The
// encoded value is the gpio_number itself: even on ESP32 boards, the
// Arduino API addresses by gpio_number, so one stateless Port_arduino
// can serve every logical 32-bit port ordinal.
// Authoritative spec: spec/design/gpio.md, spec/design/variants.md.

#include "../../../../../hal/gpio/gpio.hpp"
#include "../../../../../hal/gpio/port.hpp"
#include "../../../../../hal/gpio/group.hpp"
#include "../../../../../hal/assert.hpp"

#if __has_include(<Arduino.h>)
#include <Arduino.h>
#endif

#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
#include <driver/gpio.h>
#include "../../../espidf/detail/gpio_mode.hpp"
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_GPIO_HAS_ESPIDF_PULL_ 1
#else
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_GPIO_HAS_ESPIDF_PULL_ 0
#endif

#if defined(ARDUINO)

namespace lhal::v2::gpio {

class Port_arduino : public gpio::IPort {
public:
    // Concrete pin validity is delegated to the Arduino API; `kWidth` only caps the range.
    static constexpr uint8_t kWidth = NUM_DIGITAL_PINS;

    constexpr Port_arduino() = default;

protected:
    void _writePinEncoded(uint32_t encoded_num, bool v) override
    {
        if constexpr (kHasEmulatedOpenDrain) {
            if (encoded_num >= kWidth) return;
            if (_emulated_open_drain[encoded_num]) {
                const auto pin = static_cast<uint8_t>(encoded_num);
                if (v) {
                    pinMode(pin, INPUT);  // Release to the external pull-up.
                } else {
#if defined(ARDUINO_ARCH_SPRESENSE)
                    // The core disables the output in pinMode(), then drives
                    // the requested level on the next digitalWrite().
                    pinMode(pin, OUTPUT);
                    digitalWrite(pin, LOW);
#else
                    digitalWrite(pin, LOW);  // Set the latch before enabling output.
                    pinMode(pin, OUTPUT);
#endif
                }
                return;
            }
        }
        // HIGH/LOW retain ArduinoCore-API's PinStatus type on strict cores
        // (ArduinoCore-renesas) while remaining integer macros elsewhere.
        digitalWrite(static_cast<uint8_t>(encoded_num), v ? HIGH : LOW);
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        return digitalRead(static_cast<uint8_t>(encoded_num));
    }
    result_t<void> _setPinModeEncoded(uint32_t encoded_num, types::gpio_mode_t mode) override
    {
        if constexpr (kHasEmulatedOpenDrain) {
            if (encoded_num >= kWidth) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        namespace bits      = types::gpio_mode_bits;
        const uint8_t value = static_cast<uint8_t>(mode);
#if LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_GPIO_HAS_ESPIDF_PULL_
        auto valid =
            ::lhal::v2::variants::frameworks::espidf::detail::validateGpioMode(static_cast<int>(encoded_num), value);
        if (!valid.has_value()) {
            return valid;
        }
#else
        constexpr auto pulls = bits::pull_up | bits::pull_down;
        if ((value & pulls) == pulls || ((value & bits::output) != 0 && (value & pulls) != 0)) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
#endif

        // Preserve the core's mode type. ArduinoCore-renesas uses the strict
        // PinMode enum; older cores expose integer macros.
        auto arduino_mode = INPUT;
        if (value & bits::output) {
            if ((value & bits::open_drain) != 0 && emulatesOpenDrain(encoded_num)) {
                arduino_mode = INPUT;
            } else {
#if defined(OUTPUT_OPEN_DRAIN)
                arduino_mode = (value & bits::open_drain) ? OUTPUT_OPEN_DRAIN : OUTPUT;
#elif defined(OUTPUT_OPENDRAIN)
                arduino_mode = (value & bits::open_drain) ? OUTPUT_OPENDRAIN : OUTPUT;
#else
                arduino_mode = OUTPUT;
#endif
            }
        } else if (value & bits::pull_up) {
#if defined(ARDUINO_ARCH_ESP8266)
            if (encoded_num == 16) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
#endif
            arduino_mode = INPUT_PULLUP;
        } else if (value & bits::pull_down) {
#if defined(ARDUINO_ARCH_ESP8266)
            if (encoded_num != 16) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
            arduino_mode = INPUT_PULLDOWN_16;
#elif defined(ARDUINO_ARCH_RENESAS_UNO)
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#else
            arduino_mode = INPUT_PULLDOWN;
#endif
        } else {
            arduino_mode = INPUT;
        }
        pinMode(static_cast<uint8_t>(encoded_num), arduino_mode);
        if constexpr (kHasEmulatedOpenDrain) {
            _emulated_open_drain[encoded_num] = (value & bits::open_drain) != 0 && emulatesOpenDrain(encoded_num);
        }

#if LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_GPIO_HAS_ESPIDF_PULL_
        const auto gpio_num = static_cast<gpio_num_t>(encoded_num);
        // Arduino-ESP32's OUTPUT modes disable the input path.  LHAL's GPIO
        // contract keeps it enabled so read()/remote watch can observe the
        // actual pad level while the pin is driven, matching the ESP-IDF
        // variant.  Apply this after pinMode(), which otherwise overwrites the
        // direction selected here.
        if (value & bits::output) {
            const auto direction = (value & bits::open_drain) ? GPIO_MODE_INPUT_OUTPUT_OD : GPIO_MODE_INPUT_OUTPUT;
            if (::gpio_set_direction(gpio_num, direction) != ESP_OK) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
        }
        const auto up   = (value & bits::pull_up) ? ::gpio_pullup_en(gpio_num) : ::gpio_pullup_dis(gpio_num);
        const auto down = (value & bits::pull_down) ? ::gpio_pulldown_en(gpio_num) : ::gpio_pulldown_dis(gpio_num);
        // On pins without internal pulls, disabling a missing pull is harmless.
        if ((up != ESP_OK && (value & bits::pull_up) != 0) || (down != ESP_OK && (value & bits::pull_down) != 0)) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
#endif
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
#if !defined(ARDUINO_ARCH_ESP8266) && !defined(ARDUINO_ARCH_RENESAS_UNO) && \
    (defined(OUTPUT_OPEN_DRAIN) || defined(OUTPUT_OPENDRAIN) ||             \
     LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_GPIO_HAS_ESPIDF_PULL_)
    static constexpr bool kHasEmulatedOpenDrain = false;
#else
    static constexpr bool kHasEmulatedOpenDrain = true;
#endif

    static constexpr bool emulatesOpenDrain(uint32_t pin)
    {
#if defined(ARDUINO_ARCH_ESP8266)
        // The core's OUTPUT_OPEN_DRAIN applies only to GPIO 0–15.
        return pin == 16;
#elif defined(ARDUINO_ARCH_RENESAS_UNO)
        // This core's OUTPUT_OPENDRAIN selects the PMOS high-side driver.
        // Emulate the low-side driver and high-impedance release instead.
        (void)pin;
        return true;
#else
        (void)pin;
        return kHasEmulatedOpenDrain;
#endif
    }

    // Callers serialize mode changes and I/O on the same physical pin.
    // The constexpr GPIO singleton itself remains stateless.
    inline static bool _emulated_open_drain[kWidth]{};
};

// Minimal GPIO_arduino with one stateless Port_arduino shared by all
// logical 32-bit mask words. constexpr singleton —
// `getInstance()` returns a `static constexpr` placed in rodata, so
// there is no guard variable. `_port` is stateless, which keeps the
// `mutable` + rodata combination free of UB.
class GPIO_arduino : public gpio::IGPIO {
public:
    static constexpr uint8_t portCount = (Port_arduino::kWidth + 31u) >> 5;

    gpio::IPort* portForPin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_arduino::kWidth), "pin_index out of range");
        return &_port;
    }
    gpio::IPort* getPort(uint8_t portNumber) const override
    {
        LHAL_ASSERT(portNumber < portCount, "portNumber out of range");
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return Port_arduino::kWidth;
    }
    uint8_t getPortCount() const override
    {
        return portCount;
    }
    PinLocation locatePin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_arduino::kWidth), "pin_index out of range");
        return PinLocation{static_cast<uint8_t>(pin_index >> 5), static_cast<uint8_t>(pin_index & 31u)};
    }

    static const GPIO_arduino* getInstance()
    {
        static constexpr GPIO_arduino s_gpio_instance{};

        return &s_gpio_instance;
    }

protected:
    constexpr GPIO_arduino() = default;

    // Singleton: copy / move deleted (also required to keep the type literal).
    constexpr GPIO_arduino(const GPIO_arduino&)            = delete;
    constexpr GPIO_arduino& operator=(const GPIO_arduino&) = delete;
    constexpr GPIO_arduino(GPIO_arduino&&)                 = delete;
    constexpr GPIO_arduino& operator=(GPIO_arduino&&)      = delete;

private:
    mutable Port_arduino _port{};
};

// MCU-internal GPIO_arduino (constexpr instance). Call directly when a test
// (or similar) needs to talk to this specific implementation.
inline const gpio::IGPIO* getMCUGPIO_arduino()
{
    return GPIO_arduino::getInstance();
}

// Flat-injection entry: the MCU-internal GPIO_arduino as an `IGPIO*` (the
// local pin space). `HalCore::ctor` uses this as the slot-0
// bootstrap source.
inline const gpio::IGPIO* getGPIO_arduino()
{
    return getMCUGPIO_arduino();
}

// `getGPIOGroup()` / `pin()` free functions are gone. Global lookups
// go through `lhal::v2::DefaultHal.Gpio.getPin(num)`.

}  // namespace lhal::v2::gpio

#endif  // ARDUINO

#endif
