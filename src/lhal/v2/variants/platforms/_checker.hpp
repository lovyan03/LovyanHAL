// SPDX-License-Identifier: MIT
#ifndef LHAL_PLATFORM_CHECKER_HPP
#define LHAL_PLATFORM_CHECKER_HPP

// v2 platform detection. All macros carry the LHAL_V2_ prefix so that a
// translation unit may include both generation entries: the frozen v0 tree
// owns the unprefixed LHAL_TARGET_PLATFORM_* / LHAL_PLATFORM_NUMBER_*
// names (hal/v0/platform_checker.hpp) and must keep seeing its own values
// (only the NAMES are generation-shared concerns; v2 ids deliberately do
// not carry v0's numbering).
//
// Detection logic only — the identity numbers live in the single
// registry (../ids.hpp). The detected platform is reported as
// LHAL_V2_DETECTED_PLATFORM_VARIANT_ID, a registry value, so it compares
// directly against LHAL_V2_SELECTED_VARIANT_<KIND> and the
// LHAL_V2_VARIANT_ID_* constants.

#include "../ids.hpp"

#if defined(LHAL_V2_DETECTED_PLATFORM_VARIANT_ID) || defined(LHAL_V2_DETECTED_PLATFORM_VARIANT_PATH)
#error "LHAL_V2_DETECTED_PLATFORM_VARIANT_ID/PATH are read-only outputs and must not be predefined"
#endif

#if defined(ESP_PLATFORM)
#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

// clang-format off
#if defined(CONFIG_IDF_TARGET)
#define LHAL_V2_DETECTED_PLATFORM_VARIANT_ID LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#define LHAL_V2_DETECTED_PLATFORM_VARIANT_PATH lhal/v2/variants/platforms/espressif/esp32
#endif
#else
#endif
// clang-format on

#if !defined(LHAL_V2_DETECTED_PLATFORM_VARIANT_ID)
#define LHAL_V2_DETECTED_PLATFORM_VARIANT_ID LHAL_V2_VARIANT_ID_NONE
#endif

#endif
