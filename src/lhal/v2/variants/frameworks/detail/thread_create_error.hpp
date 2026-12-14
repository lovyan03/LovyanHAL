// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_DETAIL_THREAD_CREATE_ERROR_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_DETAIL_THREAD_CREATE_ERROR_HPP_

#include <system_error>

#include "../../../hal/error.hpp"

namespace lhal::v2::variants::frameworks::detail {

inline ::lhal::v2::error::error_t mapThreadCreateError(const std::error_code& code)
{
    const auto condition = code.default_error_condition();
    return condition == std::errc::resource_unavailable_try_again || condition == std::errc::not_enough_memory
               ? ::lhal::v2::error::error_t::OUT_OF_RESOURCE
               : ::lhal::v2::error::error_t::IO_ERROR;
}

}  // namespace lhal::v2::variants::frameworks::detail

#endif
