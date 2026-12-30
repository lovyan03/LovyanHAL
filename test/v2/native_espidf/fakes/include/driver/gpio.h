// SPDX-License-Identifier: MIT
#pragma once

// Fake mirror of ESP-IDF's driver/gpio.h. The espidf slave backend only
// uses this to manually mux SDA/SCL into the I2C peripheral at init() and
// restore the pins at close() -- pure hardware-routing side effects, not
// part of the ISR-driven state machine under test. No-ops throughout.

#include <esp_err.h>
#include <gpio_level_trace.hpp>

#include <cstdint>

enum gpio_num_t : int {};

enum gpio_mode_t {
    GPIO_MODE_INPUT,
    GPIO_MODE_INPUT_OUTPUT_OD,
    GPIO_MODE_INPUT_OUTPUT,
    GPIO_MODE_OUTPUT,
};

enum gpio_pull_mode_t {
    GPIO_PULLUP_ONLY,
};

enum gpio_pullup_t {
    GPIO_PULLUP_DISABLE = 0,
    GPIO_PULLUP_ENABLE  = 1,
};

enum gpio_pulldown_t {
    GPIO_PULLDOWN_DISABLE = 0,
    GPIO_PULLDOWN_ENABLE  = 1,
};

enum gpio_int_type_t {
    GPIO_INTR_DISABLE = 0,
};

struct gpio_config_t {
    uint64_t pin_bit_mask        = 0;
    gpio_mode_t mode             = GPIO_MODE_OUTPUT;
    gpio_pullup_t pull_up_en     = GPIO_PULLUP_DISABLE;
    gpio_pulldown_t pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_int_type_t intr_type    = GPIO_INTR_DISABLE;
};

namespace lhal_hostharness {
inline int gpioFailLevelPin                        = -1;
inline int gpioFailLevel                           = -1;
inline uint64_t gpioConfiguredMask                 = 0;
inline uint64_t gpioConfigCalledMask               = 0;
inline uint64_t gpioHighMask                       = 0;  ///< Last level set on each pin below 64.
inline uint64_t gpioInputOnlyMask                  = 0;  ///< Pins below 64 that cannot be outputs.
inline void (*gpioDirectionHook)(int, gpio_mode_t) = nullptr;
}  // namespace lhal_hostharness
#define GPIO_IS_VALID_OUTPUT_GPIO(gpio_num) \
    ((gpio_num) >= 0 && ((lhal_hostharness::gpioInputOnlyMask >> (gpio_num)) & 1u) == 0u)

inline esp_err_t gpio_config(const gpio_config_t* cfg)
{
    if (cfg == nullptr) return ESP_ERR_INVALID_ARG;
    lhal_hostharness::gpioConfiguredMask |= cfg->pin_bit_mask;
    lhal_hostharness::gpioConfigCalledMask |= cfg->pin_bit_mask;
    return ESP_OK;
}
inline esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    if (static_cast<int>(pin) == lhal_hostharness::gpioFailLevelPin &&
        static_cast<int>(level) == lhal_hostharness::gpioFailLevel)
        return ESP_ERR_INVALID_ARG;
    lhal_hostharness::gpioLevelTrace.record(static_cast<int>(pin), level, false);
    if (static_cast<int>(pin) >= 0 && static_cast<int>(pin) < 64) {
        const uint64_t bit = 1ULL << static_cast<unsigned>(pin);
        lhal_hostharness::gpioHighMask =
            level != 0 ? (lhal_hostharness::gpioHighMask | bit) : (lhal_hostharness::gpioHighMask & ~bit);
    }
    return ESP_OK;
}
inline esp_err_t gpio_set_direction(gpio_num_t pin, gpio_mode_t mode)
{
    if (static_cast<int>(pin) >= 0 && static_cast<int>(pin) < 64) {
        const uint64_t bit = 1ULL << static_cast<unsigned>(pin);
        if (mode == GPIO_MODE_INPUT) {
            lhal_hostharness::gpioConfiguredMask &= ~bit;
        } else if (mode == GPIO_MODE_INPUT_OUTPUT || mode == GPIO_MODE_OUTPUT) {
            lhal_hostharness::gpioConfiguredMask |= bit;
        }
    }
    if (lhal_hostharness::gpioDirectionHook != nullptr) {
        lhal_hostharness::gpioDirectionHook(static_cast<int>(pin), mode);
    }
    return ESP_OK;
}
inline esp_err_t gpio_set_pull_mode(gpio_num_t, gpio_pull_mode_t)
{
    return ESP_OK;
}
inline esp_err_t gpio_reset_pin(gpio_num_t)
{
    return ESP_OK;
}

#if defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) || defined(LHAL_TEST_ESPIDF_SPI_MASTER_HOST_HARNESS)
namespace lhal_hostharness {
inline int spiCsLevel = 1;
}
inline int gpio_get_level(gpio_num_t)
{
    return lhal_hostharness::spiCsLevel;
}
#endif

#if !defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) && !defined(LHAL_TEST_ESPIDF_SPI_MASTER_HOST_HARNESS)
namespace lhal_hostharness {
inline int i2cLineLevel        = 1;
inline int (*i2cLineHook)(int) = nullptr;  ///< Overrides i2cLineLevel per pin.
}  // namespace lhal_hostharness
inline int gpio_get_level(gpio_num_t pin)
{
    if (lhal_hostharness::i2cLineHook != nullptr) return lhal_hostharness::i2cLineHook(static_cast<int>(pin));
    return lhal_hostharness::i2cLineLevel;
}
#endif
