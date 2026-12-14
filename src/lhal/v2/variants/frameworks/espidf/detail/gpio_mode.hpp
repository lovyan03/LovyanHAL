// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_DETAIL_GPIO_MODE_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_DETAIL_GPIO_MODE_HPP

#include "../../../../hal/error.hpp"
#include "../../../../hal/types.hpp"

#include <driver/gpio.h>

namespace lhal::v2::variants::frameworks::espidf::detail {

inline ::lhal::v2::result_t<void> validateGpioMode(int pin, uint8_t value)
{
    namespace bits = ::lhal::v2::types::gpio_mode_bits;
    using Error    = ::lhal::v2::error::error_t;
    if (!GPIO_IS_VALID_GPIO(pin)) {
        return ::lhal::v2::make_unexpected(Error::INVALID_ARGUMENT);
    }
    // gpio_config() ignores the result of the SDK's pull-enable calls.
    // On input-only pads the SDK rejects output and both internal pulls.
    if ((value & (bits::output | bits::pull_up | bits::pull_down)) != 0 && !GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
        return ::lhal::v2::make_unexpected(Error::UNSUPPORTED);
    }
    return {};
}

inline ::lhal::v2::result_t<void> setGpioMode(int pin, ::lhal::v2::types::gpio_mode_t mode)
{
    namespace bits   = ::lhal::v2::types::gpio_mode_bits;
    using Error      = ::lhal::v2::error::error_t;
    const auto value = static_cast<uint8_t>(mode);
    auto valid       = validateGpioMode(pin, value);
    if (!valid.has_value()) {
        return valid;
    }
    gpio_config_t cfg = {};
    cfg.pin_bit_mask  = uint64_t{1} << pin;
    cfg.intr_type     = GPIO_INTR_DISABLE;
    cfg.mode          = GPIO_MODE_INPUT;
    if ((value & bits::output) != 0) {
        cfg.mode = (value & bits::open_drain) ? GPIO_MODE_INPUT_OUTPUT_OD : GPIO_MODE_INPUT_OUTPUT;
    }
    cfg.pull_up_en   = (value & bits::pull_up) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = (value & bits::pull_down) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    if (::gpio_config(&cfg) != ESP_OK) {
        return ::lhal::v2::make_unexpected(Error::IO_ERROR);
    }
    return {};
}

}  // namespace lhal::v2::variants::frameworks::espidf::detail

#endif
