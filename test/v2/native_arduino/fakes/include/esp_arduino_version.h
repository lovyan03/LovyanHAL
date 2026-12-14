// SPDX-License-Identifier: MIT
#pragma once
#if defined(LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C) && !defined(LHAL_TEST_ARDUINO_ESP32_3_1)
#define ESP_ARDUINO_VERSION_MAJOR 2
#else
#define ESP_ARDUINO_VERSION_MAJOR 3
#endif
