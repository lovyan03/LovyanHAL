// SPDX-License-Identifier: MIT
//
// Opt-in entry header for LovyanHAL v2 Remote Control (remote proxy buses,
// RemoteSession, remote::connect, Server, MuxFrameEncoder/Decoder, and
// BSD TCP server when available).
//
// Core local HAL users only need `#include <LovyanHAL.hpp>` and do not pull in
// any of the headers below.
#ifndef LOVYAN_HAL_V2_REMOTE_HPP_
#define LOVYAN_HAL_V2_REMOTE_HPP_

#include "LovyanHAL_v2.hpp"

#if defined(__cplusplus) && __cplusplus >= 201703L

#include "./lhal/v2/hal/data/limited.hpp"
#include "./lhal/v2/hal/data/mux.hpp"
#include "./lhal/v2/hal/data/ring.hpp"
#include "./lhal/v2/hal/data/tap.hpp"
#include "./lhal/v2/hal/remote/remote.hpp"
#include "./lhal/v2/hal/remote/remote_connection.hpp"
#include "./lhal/v2/hal/remote/server.hpp"
#include "./lhal/v2/hal/remote/server_adapter.hpp"
#include "./lhal/v2/variants/frameworks/remote/backend.hpp"
#include "./lhal/v2/variants/frameworks/remote/session.hpp"
#if LHAL_FRAMEWORK_HAS_BSD_SOCKET
#include "./lhal/v2/variants/frameworks/bsd/hal/remote/tcp_server.hpp"
#endif

#endif  // defined(__cplusplus) && __cplusplus >= 201703L

#endif  // LOVYAN_HAL_V2_REMOTE_HPP_
