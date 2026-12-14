// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_TCP_TCP_INL

#include "lhal/v2/variants/frameworks/espidf/hal/tcp/tcp.hpp"

#if defined(ESP_PLATFORM) && __has_include(<sys/socket.h>)

// Everything is the shared BSD-socket detail; this variant adds nothing
// on the implementation side (the aliases live in tcp.hpp).
#include "../../../bsd/hal/tcp/bsd_tcp.inl"

#endif  // ESP_PLATFORM && <sys/socket.h>

#endif
