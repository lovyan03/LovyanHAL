// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_TCP_TCP_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_TCP_TCP_HPP

// Host TCP transport for the remote bus. The stream / listener bodies
// (including client `connect`) are the shared BSD-socket variant
// (bsd/hal/tcp/bsd_tcp.hpp).
//
// Gated like the rest of the posix variant: active on POSIX host builds
// only (frameworks/_checker.hpp, LHAL_FRAMEWORK_HAS_POSIX).

#if LHAL_FRAMEWORK_HAS_POSIX

#include "../../../bsd/hal/tcp/bsd_tcp.hpp"

namespace lhal::v2::variants::frameworks::posix::hal::tcp {

using namespace ::lhal::v2;

using TcpStream   = ::lhal::v2::detail::BsdTcpStream;
using TcpListener = ::lhal::v2::detail::BsdTcpListener;

}  // namespace lhal::v2::variants::frameworks::posix::hal::tcp

#endif  // LHAL_FRAMEWORK_HAS_POSIX

#endif
