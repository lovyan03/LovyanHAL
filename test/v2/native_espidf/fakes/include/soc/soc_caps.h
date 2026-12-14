// SPDX-License-Identifier: MIT
#pragma once

// Fake capability probes for the native espidf host harness, sized to make
// the espidf I2C slave backend select its LL stretch-primitive path (see
// espidf/hal/i2c/slave.hpp's LHAL_ESPIDF_I2C_SLAVE_LL derivation). Values
// match a real stretch-cause SoC (e.g. ESP32-S3) by default.
//
// Define LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_NO_STRETCH_CAPABILITY to model a SoC
// with no stretch cause instead: the same LL-path headers (hal/i2c_ll.h,
// soc/i2c_struct.h, soc/i2c_periph.h) stay __has_include-able, so the espidf
// slave backend's LHAL_ESPIDF_I2C_SLAVE_LL_BE gate resolves true instead of
// LHAL_ESPIDF_I2C_SLAVE_LL -- the classic-ESP32 best-effort flavor, exercised
// by the test_espidf_i2c_slave_be env.
//
// That mode leaves SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE UNDEFINED rather than
// defining it to 0, because that is the only shape a real soc_caps.h produces:
// the vendor header states the convention at the top of its own file -- a false
// capability is "not define anything at all", since `#ifdef x` would be true
// even for `#define x 0`. The classic ESP32 accordingly defines
// SOC_I2C_SUPPORT_SLAVE and simply omits the stretch-cause macro. Defining a
// literal 0 here modelled a shape that ships nowhere, and let a flavor gate that
// required an explicit false stay green in this harness while breaking every
// real classic-ESP32 build.
#define SOC_I2C_FIFO_LEN      32
#define SOC_I2C_SUPPORT_SLAVE 1
#if !defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_NO_STRETCH_CAPABILITY)
#define SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE 1
#endif

// SOC_RCC_IS_INDEPENDENT=1 routes the shared initBringUpHardware() in
// slave.inl (both flavors' init() call it) through the direct
// i2c_ll_enable_bus_clock/reset_register calls instead of the
// PERIPH_RCC_ATOMIC() block macro -- this harness does not fake
// esp_private/periph_ctrl.h's RCC-atomic machinery (see driver clock gating
// in that file's real definition), only the header's existence.
// SOC_PERIPH_CLK_CTRL_SHARED is deliberately left undefined for the same
// reason (keeps the controller-clock block on the plain i2c_ll_* call path).
#define SOC_RCC_IS_INDEPENDENT 1
