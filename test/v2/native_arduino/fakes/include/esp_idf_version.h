// SPDX-License-Identifier: MIT
#pragma once

#define ESP_IDF_VERSION_VAL(major, minor, patch) ((major) * 10000 + (minor) * 100 + (patch))
#if defined(LHAL_TEST_ARDUINO_ESP32_3_1)
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5, 3, 2)
#elif defined(LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(4, 4, 7)
#else
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5, 5, 4)
#endif
