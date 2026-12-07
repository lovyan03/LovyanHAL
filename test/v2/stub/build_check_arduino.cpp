// SPDX-License-Identifier: MIT
// Shared build-check stub for v2 Arduino envs that need no target assertion.
// Provides setup() / loop() so the firmware links during build check.
#include <Arduino.h>

#include "../build_check/build_check.hpp"

#if defined(ARDUINO_ARCH_SAMD) && defined(__SAMD51__) && !defined(DAC)
#error "M5HAL must preserve the SAMD51 CMSIS DAC macro."
#endif
#if defined(ARDUINO_ARCH_STM32) && defined(STM32F4xx) && !defined(ADC)
#error "M5HAL must preserve the STM32F4 CMSIS ADC macro."
#endif

void setup()
{
    m5hal_build_check::v2::compileApiSurface();
}
void loop()
{
}
