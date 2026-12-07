// SPDX-License-Identifier: MIT
// Compile-only fixture: appending another provider pass after the standard
// scan must not replace an existing ordered first-hit winner.
#include <LovyanHAL.hpp>

static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX);
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE);
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE);
static_assert(LHAL_V2_SELECTED_VARIANT_I2S == LHAL_V2_VARIANT_ID_NONE);
static_assert(LHAL_V2_SELECTED_VARIANT_PDM == LHAL_V2_VARIANT_ID_NONE);
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX);

// Synthetic scan-tail offer. The current winners must remain sealed.
#include "lhal/variants/frameworks/remote/_offer.hpp"
#include "lhal/_macro/offer_all.inl"

static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE,
              "a provider appended to the scan must not replace the first hit");
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE,
              "a provider appended to the scan must not replace the first hit");
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "a provider appended to the scan must not replace the first hit");
static_assert(LHAL_V2_SELECTED_VARIANT_I2S == LHAL_V2_VARIANT_ID_NONE,
              "the completed scan must seal an unoffered kind as NONE");
static_assert(LHAL_V2_SELECTED_VARIANT_PDM == LHAL_V2_VARIANT_ID_NONE,
              "the completed scan must seal an unoffered kind as NONE");
