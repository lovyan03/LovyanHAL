// SPDX-License-Identifier: MIT
// clang-format off
// Capability self-declaration for the Espressif ESP32 (1st gen) platform variant.
//
// This file intentionally has NO include guard and NO #pragma once.
// See frameworks/arduino/_offer.hpp for the rationale.

#define LHAL_VARIANT_CURRENT_ALIAS_   esp32
#define LHAL_VARIANT_CURRENT_BASE_NS_ variants::platforms::espressif::esp32
#define LHAL_VARIANT_CURRENT_ID_      LHAL_V2_VARIANT_ID_PLATFORM_ESP32

// Concrete Port / GPIO have been shipped under
// platforms::espressif::esp32::hal::v2::gpio, so the capability is
// enabled. Platform variants come earlier than framework variants
// in the scan order, so the ESP32 (1st gen) build picks this
// platform's GPIO and activates the W1TS / W1TC direct-register
// fast path (the `_writePinEncodedHigh/Low` overrides).
#define LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_ 1

// Platform SPI fast path (ESP32-S3 GDMA TX / dual-core ESP32 SPI_TRANS_DONE).
// Configuration and target participation live in hal/spi/config.hpp.
#include "hal/spi/config.hpp"
#if LHAL_CONFIG_PLATFORM_ESP32_SPI && LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED
#include "../../../frameworks/espidf/detail/espidf_version.hpp"
#if LHAL_ESPIDF_SPI_HAS_MASTER
#define LHAL_VARIANT_CURRENT_HAS_HAL_SPI_ 1
#endif
#endif
// clang-format on
