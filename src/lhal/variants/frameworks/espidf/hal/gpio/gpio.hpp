// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_GPIO_GPIO_HPP
#define LHAL_VARIANTS_FRAMEWORKS_ESPIDF_HAL_GPIO_GPIO_HPP

// GPIO_espidf implementation for the espidf framework variant — wraps the
// ESP-IDF SDK (`gpio_config` / `gpio_set_level` / `gpio_get_level`
// from `driver/gpio.h`). Activation: `ESP_PLATFORM`. Even from
// Arduino-on-IDF builds, this variant can be selected explicitly via
// its alias. The encoded value is the gpio_number itself, so one
// stateless Port_espidf can serve every logical 32-bit port ordinal.
// Authoritative spec: spec/design/gpio.md, spec/design/variants.md.

#include "../../../../../hal/v2/gpio/gpio.hpp"
#include "../../../../../hal/v2/gpio/port.hpp"
#include "../../../../../hal/v2/gpio/group.hpp"
#include "../../../../../hal/v2/assert.hpp"

#if defined(ESP_PLATFORM)

#include "driver/gpio.h"
#include "../../detail/gpio_mode.hpp"
#include "soc/soc_caps.h"

namespace lhal::v2::gpio {

class Port_espidf : public gpio::IPort {
public:
    // Per chip (esp32 = 40 / s3 = 49 / c6 = 31 / p4 = 55). Out-of-range
    // checking is centralized in `_fromLocalPin`'s assert.
    static constexpr uint8_t kWidth = SOC_GPIO_PIN_COUNT;

    constexpr Port_espidf() = default;

protected:
    void _writePinEncoded(uint32_t encoded_num, bool v) override
    {
        gpio_set_level(static_cast<gpio_num_t>(encoded_num), v ? 1 : 0);
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        return gpio_get_level(static_cast<gpio_num_t>(encoded_num)) != 0;
    }
    result_t<void> _setPinModeEncoded(uint32_t encoded_num, types::gpio_mode_t mode) override
    {
        // The SDK mode retains input sensing while the pad drives the bus.
        return ::lhal::variants::frameworks::espidf::detail::setGpioMode(static_cast<int>(encoded_num), mode);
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
};

// Minimal GPIO_espidf with one stateless Port_espidf shared by all
// logical 32-bit mask words (`gpio_num_t` addresses pins individually).
// constexpr singleton — `getInstance()` returns a `static constexpr`
// placed in rodata, so there is no guard variable.
class GPIO_espidf : public gpio::IGPIO {
public:
    static constexpr uint8_t portCount = (Port_espidf::kWidth + 31u) >> 5;

    gpio::IPort* portForPin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_espidf::kWidth), "pin_index out of range");
        return &_port;
    }
    gpio::IPort* getPort(uint8_t portNumber) const override
    {
        LHAL_ASSERT(portNumber < portCount, "portNumber out of range");
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return Port_espidf::kWidth;
    }
    uint8_t getPortCount() const override
    {
        return portCount;
    }
    PinLocation locatePin(types::gpio_local_pin_t pin_index) const override
    {
        LHAL_ASSERT(pin_index < static_cast<types::gpio_local_pin_t>(Port_espidf::kWidth), "pin_index out of range");
        return PinLocation{static_cast<uint8_t>(pin_index >> 5), static_cast<uint8_t>(pin_index & 31u)};
    }

    static const GPIO_espidf* getInstance()
    {
        static constexpr GPIO_espidf s_gpio_instance{};

        return &s_gpio_instance;
    }

protected:
    constexpr GPIO_espidf() = default;

    // Singleton: copy / move deleted (also required to keep the type literal).
    constexpr GPIO_espidf(const GPIO_espidf&)            = delete;
    constexpr GPIO_espidf& operator=(const GPIO_espidf&) = delete;
    constexpr GPIO_espidf(GPIO_espidf&&)                 = delete;
    constexpr GPIO_espidf& operator=(GPIO_espidf&&)      = delete;

private:
    mutable Port_espidf _port{};
};

// MCU-internal GPIO_espidf (constexpr instance).
inline const gpio::IGPIO* getMCUGPIO_espidf()
{
    return GPIO_espidf::getInstance();
}

// Flat-injection entry: the MCU-internal GPIO_espidf as an `IGPIO*` (the
// local pin space). `HalCore::ctor` uses this as the slot-0
// bootstrap source.
inline const gpio::IGPIO* getGPIO_espidf()
{
    return getMCUGPIO_espidf();
}

// `getGPIOGroup()` / `pin()` free functions are gone. Global lookups
// go through `lhal::v2::DefaultHal.Gpio.getPin(num)`.

}  // namespace lhal::v2::gpio

#endif  // ESP_PLATFORM

#endif
