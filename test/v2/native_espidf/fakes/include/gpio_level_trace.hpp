// SPDX-License-Identifier: MIT
#pragma once

// Ordered record of the output levels written through the fake GPIO driver
// (gpio_set_level) and the fake LL (gpio_ll_set_level).
//
// A test arms the record around the steps it observes. While disarmed nothing
// is stored, so a harness that never reads the order cannot fill it. A write
// that arrives with the record full sets `overflowed` instead of being
// dropped silently: every reader must check it and fail.
//
// Not synchronized: touch it from the test thread only.

#include <cstddef>
#include <cstdint>

namespace lhal_hostharness {

struct GpioLevelWrite {
    int pin;
    uint32_t level;
    bool direct;  ///< true: gpio_ll_set_level, false: gpio_set_level.

    friend bool operator==(const GpioLevelWrite& lhs, const GpioLevelWrite& rhs)
    {
        return lhs.pin == rhs.pin && lhs.level == rhs.level && lhs.direct == rhs.direct;
    }
};

struct GpioLevelTrace {
    static constexpr size_t kCapacity = 64;

    GpioLevelWrite writes[kCapacity] = {};
    size_t count                     = 0;
    bool armed                       = false;
    bool overflowed                  = false;
    /// Set by the fake LL, armed or not: a direct write hit a pin that
    /// gpio_config never made an output.
    bool direct_write_to_unconfigured_pin = false;

    void arm()
    {
        count      = 0;
        overflowed = false;
        armed      = true;
    }

    void disarm()
    {
        armed = false;
    }

    void record(int pin, uint32_t level, bool direct)
    {
        if (!armed) {
            return;
        }
        if (count >= kCapacity) {
            overflowed = true;
            return;
        }
        writes[count++] = GpioLevelWrite{pin, level, direct};
    }
};

inline GpioLevelTrace gpioLevelTrace;

}  // namespace lhal_hostharness
