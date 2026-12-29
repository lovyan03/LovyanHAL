// SPDX-License-Identifier: MIT
// clang-format off
// Capability self-declaration for the Raspberry Pi Pico SDK framework variant.
//
// No include guard / #pragma once: the HAL entry header re-includes this during
// variant scanning, and offer_all.inl consumes + undefs the
// LHAL_VARIANT_CURRENT_*_ macros below on each pass.
//
// Under plain Pico SDK, this variant supplies time, Mutex, Event, and GPIO.
// Under arduino-pico, Arduino keeps time and GPIO while Pico SDK supplies
// multicore-safe Mutex and Event. With FreeRTOS enabled there (__FREERTOS)
// they come from the freertos variant: that core does not connect the Pico SDK
// locks to its scheduler, so they could not tell tasks on one core apart.
// RUNTIME_TASK is intentionally not offered: core 1 belongs to the application.

#define LHAL_VARIANT_CURRENT_ALIAS_   picosdk
#define LHAL_VARIANT_CURRENT_BASE_NS_ variants::frameworks::picosdk
#define LHAL_VARIANT_CURRENT_ID_      LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK

#if !LHAL_FRAMEWORK_HAS_ARDUINO
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_ 1
#define LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_    1
#define LHAL_VARIANT_CURRENT_HAS_HAL_SPI_     1
#endif
#if !LHAL_FRAMEWORK_HAS_FREERTOS
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_ 1
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_ 1
#endif
// clang-format on
