// SPDX-License-Identifier: MIT
#define LHAL_TEST_ARDUINO_ESP32_3_1
#define LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C
#include <esp_arduino_version.h>

static_assert(ESP_ARDUINO_VERSION_MAJOR == 3);
#include "../test_arduino_i2c_short_write/test_arduino_i2c_short_write.cpp"
