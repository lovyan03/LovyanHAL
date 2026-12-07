/* SPDX-License-Identifier: MIT
 *
 * Common frozen C-ABI definitions shared across all lhal_if/v2 headers.
 *
 * Rules:
 * - Pure C11 / C++17 compatible, zero external dependencies.
 * - Byte-frozen for a given LHAL_IF_V2_COMMON_ABI_ID.
 * - Status codes are wire-compatible int8_t values matching HAL v2 error_t.
 *   Callers MUST treat any negative value (< 0) as failure, including codes
 *   not explicitly named in this header.
 * - Enables both cross-vendor C++ drivers and pure-C runtimes (e.g. MicroPython)
 *   to call the active HAL provider without writing a custom C++->C wrapper.
 */
#ifndef LHAL_IF_V2_COMMON_H_
#define LHAL_IF_V2_COMMON_H_

#define LHAL_IF_V2_COMMON_ABI_ID 0x02000001u

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Wire-compatible int8_t status codes (matches HAL v2 error_t values 1:1). */
typedef int8_t lhal_if_v2_status_t;

enum {
    LHAL_IF_V2_ASYNC_RUNNING    = 1,
    LHAL_IF_V2_OK               = 0,
    LHAL_IF_V2_UNKNOWN_ERROR    = -1,
    LHAL_IF_V2_TIMEOUT_ERROR    = -2,
    LHAL_IF_V2_INVALID_ARGUMENT = -3,
    LHAL_IF_V2_NOT_IMPLEMENTED  = -4,
    LHAL_IF_V2_I2C_BUS_ERROR    = -5,
    LHAL_IF_V2_I2C_NO_ACK       = -6,
    LHAL_IF_V2_BUSY             = -7,
    LHAL_IF_V2_IO_ERROR         = -8,
    LHAL_IF_V2_CLOSED           = -9,
    LHAL_IF_V2_OUT_OF_RESOURCE  = -10,
    LHAL_IF_V2_BUFFER_OVERFLOW  = -11,
    LHAL_IF_V2_BUFFER_UNDERFLOW = -12,
    LHAL_IF_V2_END_OF_STREAM    = -13,
    LHAL_IF_V2_CHECKSUM_ERROR   = -14,
    LHAL_IF_V2_PROTOCOL_ERROR   = -15,
    LHAL_IF_V2_DISCONNECTED     = -16,
    LHAL_IF_V2_REMOTE_FAULT     = -17,
    LHAL_IF_V2_UNSUPPORTED      = -18,
    LHAL_IF_V2_DEVICE_MISMATCH  = -19,
    LHAL_IF_V2_INVALID_STATE    = -20,
    LHAL_IF_V2_NOT_CONNECTED    = -21,
    LHAL_IF_V2_WOULD_BLOCK      = -22
};

/*
 * Pure-C lifecycle entry points for the single active HAL provider linked
 * into the binary. Unused in C++-only builds (dropped by --gc-sections).
 *
 * Ownership contract:
 * - lhal_if_v2_begin() / end() delegate directly to the singleton provider and
 *   do not reference-count. lhal_if_v2_end() closes all open buses in the
 *   domain.
 * - In runtimes sharing a HAL with resident C++ code (e.g. MicroPython soft
 *   reset), the VM must NOT call lhal_if_v2_end() or close resident-owned
 *   shared buses; only VM-exclusive buses are closed individually.
 */
lhal_if_v2_status_t lhal_if_v2_begin(void);
lhal_if_v2_status_t lhal_if_v2_end(void);

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_COMMON_H_ */
