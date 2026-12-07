// SPDX-License-Identifier: MIT
// v0/v2 coexistence build check for Arduino-based ESP32 envs.
//
// One translation unit includes BOTH public entries, in the direction a
// real migration takes (a legacy v0 sketch starts adding v2 code). The
// native fence (test_coexist_include) already guards include-guard
// collisions; this device fence additionally proves the two platform
// checkers keep their own macro namespaces: v0 owns the unprefixed
// LHAL_TARGET_PLATFORM_* names, v2 owns LHAL_V2_DETECTED_PLATFORM_VARIANT_*.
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

void setup()
{
    m5hal_build_check::v2::compileApiSurface();
}
void loop()
{
}
