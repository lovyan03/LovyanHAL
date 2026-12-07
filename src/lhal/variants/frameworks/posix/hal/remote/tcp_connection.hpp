// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP
#define LHAL_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_TCP_CONNECTION_HPP

#if LHAL_FRAMEWORK_HAS_POSIX

#include "../../../bsd/hal/remote/tcp_connection.hpp"

#if LHAL_DETAIL_BSD_TCP_AVAILABLE

#include "connection_core.hpp"

namespace lhal::variants::frameworks::posix::hal::v2::remote {

using PosixTcpConnection = ::lhal::v2::remote::BsdTcpConnectionT<PosixRemoteConnectionCore>;

}  // namespace lhal::variants::frameworks::posix::hal::v2::remote

#endif  // LHAL_DETAIL_BSD_TCP_AVAILABLE

#endif  // LHAL_FRAMEWORK_HAS_POSIX

#endif
