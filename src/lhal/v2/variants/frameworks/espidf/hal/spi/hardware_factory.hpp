// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_HARDWARE_FACTORY_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_HARDWARE_FACTORY_HPP

// Single post-scan definition of makeHardwareBackendForSPI().
// Included by entry headers immediately after the variant scan completes so
// LHAL_V2_SELECTED_VARIANT_SPI picks the winning concrete backend for the
// controller pool (Bus_esp32 when the ESP32 platform variant won SPI, or
// Bus_espidf otherwise).

#include "spi.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER

#if !defined(LHAL_V2_SELECTED_VARIANT_SPI)
#error "hardware_factory.hpp must be included after variant scan completes"
#endif

#if LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#include "../../../../platforms/espressif/esp32/hal/spi/spi.hpp"
#endif

namespace lhal::v2::spi {

inline spi::IBus* makeHardwareBackendForSPI(const bus::LocalResourceContext& resources,
                                            const spi::LogicalBusConfig& logical, int8_t controller)
{
#if LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
    return detail_espidf_spi::makeHardwareBackendForSPIImpl<Bus_esp32>(resources, logical, controller);
#else
    return detail_espidf_spi::makeHardwareBackendForSPIImpl<Bus_espidf>(resources, logical, controller);
#endif
}

}  // namespace lhal::v2::spi

#endif

#endif
