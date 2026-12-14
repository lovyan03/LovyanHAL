// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_HPP

// TCP transport for the remote bus on ESP-IDF / arduino-esp32. The
// stream / listener bodies (including client `connect`) are the shared
// BSD-socket variant (bsd/hal/tcp/bsd_tcp.hpp); lwIP serves the BSD API
// through the ESP-IDF VFS, so the SAME implementation backs both the
// espidf and the arduino-esp32 framework — the framework difference is
// the WiFi bring-up, which is example responsibility (spec/design/remote.md).
//
// WiFi credentials / network bring-up never enter the HAL.

#if defined(ESP_PLATFORM) && __has_include(<sys/socket.h>)

#include "../../../bsd/hal/tcp/bsd_tcp.hpp"

namespace lhal::v2::variants::frameworks::espidf::hal::tcp {

using namespace ::lhal::v2;

using TcpStream   = ::lhal::v2::detail::BsdTcpStream;
using TcpListener = ::lhal::v2::detail::BsdTcpListener;

}  // namespace lhal::v2::variants::frameworks::espidf::hal::tcp

#endif  // ESP_PLATFORM && <sys/socket.h>

#endif
