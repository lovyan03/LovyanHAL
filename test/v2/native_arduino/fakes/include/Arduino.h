// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_NATIVE_ARDUINO_FAKE_ARDUINO_H_
#define LHAL_TEST_NATIVE_ARDUINO_FAKE_ARDUINO_H_

#include <cstddef>
#include <cstdint>

inline constexpr uint8_t NUM_DIGITAL_PINS = 20;
inline constexpr uint8_t INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2, INPUT_PULLDOWN = 3;
inline constexpr uint8_t LOW = 0, HIGH = 1;

namespace lhal_hostharness {
inline uint8_t gpioMode[NUM_DIGITAL_PINS]{};
inline uint8_t gpioLatch[NUM_DIGITAL_PINS]{};
inline bool enabledHighOutput = false;
}  // namespace lhal_hostharness
inline void pinMode(uint8_t pin, uint8_t mode)
{
    using namespace lhal_hostharness;
    if (mode == OUTPUT && gpioLatch[pin] == HIGH) enabledHighOutput = true;
    gpioMode[pin] = mode;
}
inline void digitalWrite(uint8_t pin, uint8_t level)
{
    using namespace lhal_hostharness;
    if (gpioMode[pin] == OUTPUT && level == HIGH) enabledHighOutput = true;
    gpioLatch[pin] = level;
}
inline int digitalRead(uint8_t pin)
{
    using namespace lhal_hostharness;
    return gpioMode[pin] == INPUT ? HIGH : gpioLatch[pin];
}

#endif
