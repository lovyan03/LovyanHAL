// SPDX-License-Identifier: MIT
// clang-format off
// Capability self-declaration for the Arduino framework variant.
//
// No include guard / #pragma once: the HAL entry header re-includes this during
// variant scanning, and offer_all.inl consumes + undefs the
// LHAL_VARIANT_CURRENT_*_ macros below on each pass.
//
// clang-format off / on keeps the aligned #define table as-is.

#define LHAL_VARIANT_CURRENT_ALIAS_   arduino
#define LHAL_VARIANT_CURRENT_BASE_NS_ variants::frameworks::arduino
#define LHAL_VARIANT_CURRENT_ID_      LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO

#define LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_    1
#define LHAL_VARIANT_CURRENT_HAS_HAL_I2C_     1
#define LHAL_VARIANT_CURRENT_HAS_HAL_SPI_     1
#define LHAL_VARIANT_CURRENT_HAS_HAL_UART_    1
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_ 1
// clang-format on
