// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_CONFIG_HPP
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_CONFIG_HPP

// Pure preprocessor configuration for the ESP32-family direct-register SPI TX
// fast path (Bus_esp32). Kept free of spi.hpp / Bus_espidf includes so both
// _offer.hpp (re-scanned without guards) and spi.hpp share one source of truth.

#if defined(ESP_PLATFORM)
#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif
#if (defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32)) && __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#endif

#if !defined(CONFIG_FREERTOS_UNICORE) && defined(SOC_CPU_CORES_NUM) && (SOC_CPU_CORES_NUM > 1)
#define LHAL_DETAIL_ESP32_SPI_DUAL_CORE 1
#else
#define LHAL_DETAIL_ESP32_SPI_DUAL_CORE 0
#endif

// Target participation:
// - ESP32-S3: supported on both dual-core and unicore (unicore keeps opt-in
//   explicit =1 support; default stays 0 on unicore).
// - ESP32 classic: supported on dual-core only (requires a free CPU core for
//   ETS_SPI*_INTR_SOURCE alongside spi_master; unicore is always excluded).
// - All other targets / host: always excluded (0 B delta even if set to 1).
#if defined(ESP_PLATFORM) && \
    (defined(CONFIG_IDF_TARGET_ESP32S3) || (defined(CONFIG_IDF_TARGET_ESP32) && LHAL_DETAIL_ESP32_SPI_DUAL_CORE))
#define LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED 1
#else
#define LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED 0
#endif

// Value-based feature gate (0/1), kept orthogonal to LHAL_CONFIG_VARIANT_SPI
// so participation and selector override remain independent.
// Default is 1 on dual-core ESP32-S3 and dual-core ESP32 classic, and 0
// (opt-in) on ESP32-S3 unicore and all other targets/host.
#ifndef LHAL_CONFIG_PLATFORM_ESP32_SPI
#if defined(ESP_PLATFORM) && (defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32)) && \
    LHAL_DETAIL_ESP32_SPI_DUAL_CORE
#define LHAL_CONFIG_PLATFORM_ESP32_SPI 1
#else
#define LHAL_CONFIG_PLATFORM_ESP32_SPI 0
#endif
#endif

#endif
