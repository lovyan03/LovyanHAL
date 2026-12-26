// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_HPP
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_HPP

#include "../../../../hal/bus/bus.hpp"
#include "hal/gpio/lowlevel.hpp"
#include "hal/gpio/gpio.hpp"
#include "hal/gpio/pin_backup.hpp"
#include "hal/spi/spi.hpp"

// Chip-level types (placed outside the hal sub-namespace so they do not
// collide with using-directive of ::lhal::v2 inside hal).
namespace lhal::v2::variants::platforms::espressif::esp32::types {

enum class PeripheralType : uint8_t {
    none = 0,
    i2c0,
    i2c1,
    spi2,
    spi3,
};
using periph_t = PeripheralType;

}  // namespace lhal::v2::variants::platforms::espressif::esp32::types

#endif
