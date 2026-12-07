// SPDX-License-Identifier: MIT
// v0/v2 coexistence build check for pure ESP-IDF envs.
//
// Same intent as build_check_coexist_arduino.cpp: one translation unit
// includes BOTH public entries and proves the two platform checkers keep
// their own macro namespaces (v0 unprefixed, v2 LHAL_V2_-prefixed) on
// the pure-IDF path, where v0 takes its cherry-picked namespace route.
#include <LHAL_v0.hpp>

#include "../build_check/build_check.hpp"  // includes <LovyanHAL.hpp>

// The v0 macro values must survive the v2 include untouched.
#if defined(CONFIG_IDF_TARGET_ESP32)
static_assert(LHAL_TARGET_PLATFORM_NUMBER == LHAL_PLATFORM_NUMBER_ESP32_1st,
              "v0 platform number clobbered by the v2 entry");
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
static_assert(LHAL_TARGET_PLATFORM_NUMBER == LHAL_PLATFORM_NUMBER_ESP32_S3,
              "v0 platform number clobbered by the v2 entry");
#endif
static_assert(LHAL_V2_DETECTED_PLATFORM_VARIANT_ID == LHAL_V2_VARIANT_ID_PLATFORM_ESP32,
              "v2 platform variant id missing or clobbered");

// Both generations' core symbols resolve through their explicit namespaces.
static_assert(static_cast<int>(::lovyan::hal::v0::error::error_t::OK) == 0, "v0 symbols unusable");
static_assert(static_cast<int>(::lhal::v2::error::error_t::OK) == 0, "v2 symbols unusable");

extern "C" void app_main(void)
{
    m5hal_build_check::v2::compileApiSurface();
}
