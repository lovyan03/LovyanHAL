// SPDX-License-Identifier: MIT
// Per-kind impl hub for the arduino framework variant. Included by
// LHAL_v2.cpp; each subfile is self-contained for its kind.

#include "hal/i2c/i2c.inl"
#include "hal/spi/spi.inl"
#include "hal/uart/uart.inl"
#include "hal/runtime/atomic_libcalls.inl"
