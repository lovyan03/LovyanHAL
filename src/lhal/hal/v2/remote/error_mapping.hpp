// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_ERROR_MAPPING_HPP_
#define LHAL_REMOTE_ERROR_MAPPING_HPP_

#include "../error.hpp"

#include <stdint.h>

namespace lhal::v2::remote {

namespace detail {
constexpr bool knownMessageStatus(error::error_t status)
{
    return status >= error::error_t::WOULD_BLOCK && status <= error::error_t::ASYNC_RUNNING;
}
}  // namespace detail

/*!
  @brief Map a remote-reported i8 error code into the local error_t.

  Codes this build does not know fold into `REMOTE_FAULT`, so a newer
  server never breaks an older host (spec §error mapping).
 */
constexpr error::error_t mapRemoteError(int8_t code)
{
    const auto status = static_cast<error::error_t>(code);
    return detail::knownMessageStatus(status) ? status : error::error_t::REMOTE_FAULT;
}

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_ERROR_MAPPING_HPP_
