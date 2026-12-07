// SPDX-License-Identifier: MIT
#pragma once
// Same register-width metadata as classic ESP32 and the XTAL exponent parts.
#if defined(CONFIG_IDF_TARGET_ESP32)
#define I2C_TIME_OUT_REG_V 0xFFFFFu
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
#define I2C_TIME_OUT_REG_V 0xFFFFFFu
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
#define I2C_TIME_OUT_REG_V 0x1Fu
#else
#define I2C_TIME_OUT_VALUE_V 0x1Fu
#endif
