// SPDX-License-Identifier: MIT
#pragma once

// Fake mirror of ESP-IDF's hal/gpio_ll.h, limited to the output level write.
//
// Like the real LL it cannot fail and checks nothing: it ignores the level
// failure injection of the fake gpio_set_level. A write to a pin that was
// never configured through gpio_config would not reach the pad on hardware,
// so the fake flags it in the level trace for the test to fail on.

#include <driver/gpio.h>
#include <gpio_level_trace.hpp>
#include <soc/gpio_struct.h>

#include <cstdint>

inline void gpio_ll_set_level(gpio_dev_t*, gpio_num_t gpio_num, uint32_t level)
{
    auto& trace         = lhal_hostharness::gpioLevelTrace;
    const auto pin_num  = static_cast<int>(gpio_num);
    if (pin_num < 0 || pin_num >= 64 || (lhal_hostharness::gpioConfiguredMask & (1ULL << pin_num)) == 0u) {
        trace.direct_write_to_unconfigured_pin = true;
        return;
    }
    trace.record(pin_num, level, true);
    const uint64_t bit = 1ULL << pin_num;
    lhal_hostharness::gpioHighMask =
        level != 0 ? (lhal_hostharness::gpioHighMask | bit) : (lhal_hostharness::gpioHighMask & ~bit);
}
