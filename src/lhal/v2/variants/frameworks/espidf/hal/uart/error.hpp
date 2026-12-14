// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_ERROR_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_ERROR_HPP

#include "../../../../../hal/error.hpp"

#if defined(ESP_PLATFORM)

#include "../../detail/esp_err_map.hpp"

#include <esp_err.h>

namespace lhal::v2::uart::impl_espidf {

inline error::error_t mapEspErr(::esp_err_t err)
{
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}

}  // namespace lhal::v2::uart::impl_espidf

#endif  // ESP_PLATFORM

#endif
