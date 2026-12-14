// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_CONSOLE_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_CONSOLE_HPP_

#include <Arduino.h>

#include "../../../../hal/console.hpp"

namespace lhal::v2::console {

/*! @brief Enable console output through a borrowed, initialized Arduino Print object. */
void setOutput(Print& output);

}  // namespace lhal::v2::console
#endif
