// SPDX-License-Identifier: MIT
// Per-kind impl hub for the POSIX host framework variant. Included by
// LHAL_v2.cpp when LHAL_FRAMEWORK_HAS_POSIX is set; each subfile is
// self-contained for its kind. runtime is header-only and has no impl
// here. The UART kind honours the LHAL_CONFIG_POSIX_UART opt-out.

#if LHAL_CONFIG_POSIX_UART
#include "hal/uart/uart.inl"
#include "hal/uart/ports.inl"
#endif
