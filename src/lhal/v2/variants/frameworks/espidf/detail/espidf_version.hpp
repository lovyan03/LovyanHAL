// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_DETAIL_ESPIDF_VERSION_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_DETAIL_ESPIDF_VERSION_HPP

// Centralized ESP-IDF feature detection for the espidf framework variant.
// Prefer capability probes over raw version checks so backports and future
// driver reshuffles stay local to this file.

// The public query is present in 5.2.8 and 5.4.3, and absent in 5.3.1.
#define LHAL_DETAIL_ESPIDF_VERSION_HAS_BUS_QUERY_(v) \
    (((v) >= ESP_IDF_VERSION_VAL(5, 2, 8) && (v) < ESP_IDF_VERSION_VAL(5, 3, 0)) || (v) >= ESP_IDF_VERSION_VAL(5, 4, 3))

// i2c_device_config_t::scl_wait_us (the per-device SCL stall limit of the
// bus-device I2C driver) was added in v5.2.2, backported into the v5.2 line.
#define LHAL_DETAIL_ESPIDF_VERSION_HAS_I2C_DEVICE_SCL_WAIT_(v) ((v) >= ESP_IDF_VERSION_VAL(5, 2, 2))

#if defined(ESP_PLATFORM)

#include <esp_idf_version.h>
#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

// ESP32-H4 needs ESP-IDF v6.0 or later: v5.5 ships esp_driver_i2c/spi for
// this SoC as header-only stubs, so a v5.5 build compiles and then fails at
// link. The component manifest cannot express a per-target IDF floor, so it
// is enforced here instead of surfacing as an opaque linker error.
#if defined(CONFIG_IDF_TARGET_ESP32H4) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
#error \
    "LHAL on ESP32-H4 requires ESP-IDF v6.0+ (v5.5's esp_driver_i2c/spi are header-only for this SoC and fail at link)."
#endif

// ESP-IDF I2C master driver detection.
//
// gen<N> is an ERA TAG, not a driver design-generation count. ESP-IDF has had
// only two I2C driver designs:
//   - command-link (driver/i2c.h): the original, dating to 2015; spans v2..v5.1,
//     deprecated in v5.2, EOL as of v6.0. Tagged gen4 for its legacy era.
//   - bus-device (driver/i2c_master.h): introduced in v5.2; current on v5.2 and
//     later (incl. v6.x). Tagged gen5 (= "IDF5 or later", until a newer design ships).
// Detection is by header presence (__has_include), not by version number, so a
// runtime that ships only one of the headers still resolves correctly.

// Capability probes (header presence) — independent of which backend LHAL
// actually selects below.
//   gen5: bus-device API (driver/i2c_master.h, ESP-IDF v5.2+).
//   gen4: command-link (legacy) API (driver/i2c.h, ESP-IDF v2..v5.x).
#if __has_include(<driver/i2c_master.h>)
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GEN5_DRIVER_ 1
#else
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GEN5_DRIVER_ 0
#endif
#if __has_include(<driver/i2c.h>)
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GEN4_DRIVER_ 1
#else
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GEN4_DRIVER_ 0
#endif

// Backend selection — LHAL compiles exactly ONE I2C backend. ESP-IDF aborts at
// runtime if the legacy command-link driver (driver/i2c.h) and the modern
// bus-device driver (driver/i2c_master.h) are linked into the same image, so we
// must never pull in both. Default = modern gen5. The legacy gen4 backend is
// opt-in via LHAL_CONFIG_ESPIDF_I2C_MASTER_LEGACY_DRIVER=1: a project that already uses the
// legacy driver sets it to force LHAL onto gen4 and avoid the mixed-link abort.
// Exception: on ESP-IDF older than v5.2 the modern driver does not exist (so no
// conflict is possible), and LHAL falls back to gen4 automatically there.
#ifndef LHAL_CONFIG_ESPIDF_I2C_MASTER_LEGACY_DRIVER
#define LHAL_CONFIG_ESPIDF_I2C_MASTER_LEGACY_DRIVER 0
#endif
#if LHAL_CONFIG_ESPIDF_I2C_MASTER_LEGACY_DRIVER
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 0
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN4 LHAL_DETAIL_ESPIDF_I2C_HAS_GEN4_DRIVER_
#else
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 LHAL_DETAIL_ESPIDF_I2C_HAS_GEN5_DRIVER_
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN4 \
    (!LHAL_DETAIL_ESPIDF_I2C_HAS_GEN5_DRIVER_ && LHAL_DETAIL_ESPIDF_I2C_HAS_GEN4_DRIVER_)
#endif

#define LHAL_ESPIDF_I2C_HAS_MASTER (LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 || LHAL_ESPIDF_I2C_HAS_MASTER_GEN4)

#if LHAL_DETAIL_ESPIDF_I2C_HAS_GEN5_DRIVER_ && LHAL_DETAIL_ESPIDF_VERSION_HAS_BUS_QUERY_(ESP_IDF_VERSION)
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_ 1
#else
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_ 0
#endif

// No LHAL_ESPIDF_I2C_HAS_SLAVE_V2 probe: LHAL's I2C slave never uses ESP-IDF's
// callback slave driver, because that driver cannot report the ordered facts the
// queued lifecycles need. The backend flavors are selected from the LL headers
// alone -- see variants/frameworks/espidf/hal/i2c/slave.hpp.

#if __has_include(<driver/spi_master.h>)
#define LHAL_ESPIDF_SPI_HAS_MASTER 1
#else
#define LHAL_ESPIDF_SPI_HAS_MASTER 0
#endif

// ESP-IDF I2S gen5 driver detection (driver/i2s_std.h, ESP-IDF v5.0+).
// Only gen5 is supported; legacy gen4 (driver/i2s.h) is intentionally
// excluded. Header presence alone is NOT sufficient: on SoCs without I2S
// (e.g. esp32c2) the esp_driver_i2s headers are still on the include path
// but do not compile, so SOC_I2S_SUPPORTED must also be checked.
#if __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#if __has_include(<driver/i2s_std.h>) && defined(SOC_I2S_SUPPORTED) && SOC_I2S_SUPPORTED
#define LHAL_ESPIDF_I2S_HAS_STD 1
#else
#define LHAL_ESPIDF_I2S_HAS_STD 0
#endif

// PDM is a distinct public bus kind. Its initial backend requires hardware
// PDM RX plus the hardware PDM-to-PCM converter; raw capture is not silently
// substituted on SoCs lacking the converter.
#if __has_include(<driver/i2s_pdm.h>) && defined(SOC_I2S_SUPPORTS_PDM_RX) && SOC_I2S_SUPPORTS_PDM_RX && \
    defined(SOC_I2S_SUPPORTS_PDM2PCM) && SOC_I2S_SUPPORTS_PDM2PCM
#define LHAL_ESPIDF_PDM_HAS_RX_PCM 1
#else
#define LHAL_ESPIDF_PDM_HAS_RX_PCM 0
#endif

// LP_I2C exposure gate: the controller pool only reclaims the LP_I2C
// instance (SOC_I2C_NUM's HP+LP combined count) as a poolable, opt-in
// controller when ALL of the following hold:
//   - the modern bus-device driver is selected (gen5) -- gen4 (legacy
//     command-link) always rejects an LP port outright, so it stays HP-only
//     regardless of SOC_LP_I2C_SUPPORTED.
//   - the SoC has an LP_I2C instance at all (SOC_LP_I2C_SUPPORTED).
//   - ESP-IDF >= 5.4 for fixed-pin (IOMUX pad) LP chips, matching
//     arduino-esp32's own NG HAL gate: 5.3.x lacks a verified
//     `lp_source_clk` contract (asserts unconditionally on some builds, see
//     esp-idf#14908).
//   - ESP-IDF >= 5.5 for LP-GPIO-matrix chips: the driver's matrix routing
//     connects SDA/SCL to each other's signals in 5.3.x (i2c_common.c), the
//     fix is source-verified only in 5.5.x, and 5.4.x is UNVERIFIED -- so
//     the matrix path stays HP-only there rather than risking a silently
//     mis-wired bus.
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 && defined(SOC_LP_I2C_SUPPORTED) && SOC_LP_I2C_SUPPORTED && \
    ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
#if defined(SOC_LP_GPIO_MATRIX_SUPPORTED) && SOC_LP_GPIO_MATRIX_SUPPORTED
#define LHAL_ESPIDF_I2C_LP_POOL (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0))
#else
#define LHAL_ESPIDF_I2C_LP_POOL 1
#endif
#else
#define LHAL_ESPIDF_I2C_LP_POOL 0
#endif

#else

#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN5            0
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN4            0
#define LHAL_ESPIDF_I2C_HAS_MASTER                 0
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_ 0
#define LHAL_ESPIDF_SPI_HAS_MASTER                 0
#define LHAL_ESPIDF_I2S_HAS_STD                    0
#define LHAL_ESPIDF_PDM_HAS_RX_PCM                 0
#define LHAL_ESPIDF_I2C_LP_POOL                    0

#endif

#endif
