// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_HPP

// Per-kind hub for the POSIX host framework variant. Offers UART (host
// serial via termios; opt-out via LHAL_CONFIG_POSIX_UART=0, which is
// scoped to this kind) and runtime; the tcp/ files are a remote-bus
// TRANSPORT, not a bus kind, so they appear here but not in
// _offer.hpp. Each subfile is self-contained: the
// LHAL_FRAMEWORK_HAS_POSIX gating, namespace scaffolding, and the
// `using namespace ::lhal::v2;` resolver are local to the kind file.
#include "hal/runtime/runtime.hpp"
#if LHAL_CONFIG_POSIX_UART
#include "hal/uart/uart.hpp"
#include "hal/uart/ports.hpp"
#endif
#include "hal/tcp/tcp.hpp"

#endif
