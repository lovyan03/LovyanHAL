// SPDX-License-Identifier: MIT
//
// Opt-in entry header for LovyanHAL v2 Remote Control (remote proxy buses,
// RemoteSession, remote::connect, Server, MuxFrameEncoder/Decoder, and
// BSD TCP server when available).
//
// Core local HAL users only need `#include <LovyanHAL.hpp>` and do not pull in
// any of the headers below.
#ifndef LOVYAN_HAL_REMOTE_HPP_
#define LOVYAN_HAL_REMOTE_HPP_

#include "LovyanHAL.hpp"

#if !defined(__cplusplus) || __cplusplus >= 201703L

#include "./lhal/hal/v2/data/limited.hpp"
#include "./lhal/hal/v2/data/mux.hpp"
#include "./lhal/hal/v2/data/ring.hpp"
#include "./lhal/hal/v2/data/tap.hpp"
#include "./lhal/hal/v2/remote/remote.hpp"
#include "./lhal/hal/v2/remote/remote_connection.hpp"
#include "./lhal/hal/v2/remote/server.hpp"
#include "./lhal/hal/v2/remote/server_adapter.hpp"
#include "./lhal/variants/frameworks/remote/backend.hpp"
#include "./lhal/variants/frameworks/remote/session.hpp"
#if LHAL_FRAMEWORK_HAS_BSD_SOCKET
#include "./lhal/variants/frameworks/bsd/hal/remote/tcp_server.hpp"
#endif

#endif  // !defined(__cplusplus) || __cplusplus >= 201703L

#endif  // LOVYAN_HAL_REMOTE_HPP_
