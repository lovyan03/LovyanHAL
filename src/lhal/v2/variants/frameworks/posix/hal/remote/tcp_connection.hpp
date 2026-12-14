// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP

#if LHAL_FRAMEWORK_HAS_POSIX

#include "../../../bsd/hal/remote/tcp_connection.hpp"

#if LHAL_DETAIL_BSD_TCP_AVAILABLE

#include "connection_core.hpp"

namespace lhal::v2::variants::frameworks::posix::hal::remote {

using PosixTcpConnection = ::lhal::v2::remote::BsdTcpConnectionT<PosixRemoteConnectionCore>;

}  // namespace lhal::v2::variants::frameworks::posix::hal::remote

#endif  // LHAL_DETAIL_BSD_TCP_AVAILABLE

#endif  // LHAL_FRAMEWORK_HAS_POSIX

#endif
