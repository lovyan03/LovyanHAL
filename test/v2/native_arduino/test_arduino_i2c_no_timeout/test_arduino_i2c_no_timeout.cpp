// SPDX-License-Identifier: MIT
// SAMD-shaped Wire omits setTimeOut; compile the real backend and shared scenarios.
#define LHAL_TEST_NO_WIRE_TIMEOUT 1
#include "../test_arduino_i2c_short_write/test_arduino_i2c_short_write.cpp"
