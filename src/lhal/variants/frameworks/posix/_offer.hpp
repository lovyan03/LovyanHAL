// SPDX-License-Identifier: MIT
// clang-format off
// Capability self-declaration for the POSIX host framework variant.
//
// No include guard / #pragma once: the HAL entry header re-includes this during
// variant scanning, and offer_all.inl consumes + undefs the
// LHAL_VARIANT_CURRENT_*_ macros below on each pass.
//
// clang-format off / on keeps the aligned #define table as-is.
//
// This variant offers UART (host serial via termios) and runtime
// (CLOCK_MONOTONIC time + std::timed_mutex). It is active solely on a
// POSIX host build; see frameworks/_checker.hpp
// (LHAL_FRAMEWORK_HAS_POSIX). The LHAL_CONFIG_POSIX_UART opt-out
// suppresses the UART kind only — runtime stays offered so a host
// build never silently falls back to the stub fake mutex.

#define LHAL_VARIANT_CURRENT_ALIAS_   posix
#define LHAL_VARIANT_CURRENT_BASE_NS_ variants::frameworks::posix
#define LHAL_VARIANT_CURRENT_ID_      LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX

#if LHAL_CONFIG_POSIX_UART
#define LHAL_VARIANT_CURRENT_HAS_HAL_UART_ 1
#endif
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_ 1
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_ 1
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_  1
#define LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_ 1
// clang-format on
