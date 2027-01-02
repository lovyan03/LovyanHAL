/* SPDX-License-Identifier: MIT
 *
 * Common fixed C-ABI definitions shared across all lhal_if/v2 headers.
 *
 * Rules:
 * - Pure C11 / C++17 compatible, zero external dependencies.
 * - Byte-fixed for a given LHAL_IF_V2_COMMON_ABI_ID.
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

/* Wire-compatible int8_t status codes (matches HAL v2 error_t values 1:1).
 * Typed as lhal_if_v2_status_t so conditional expressions mixing variables and
 * status constants do not trigger -Wextra enum/non-enum warnings. */
typedef int8_t lhal_if_v2_status_t;

#ifdef __cplusplus
static constexpr lhal_if_v2_status_t LHAL_IF_V2_ASYNC_RUNNING    = 1;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_OK               = 0;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_UNKNOWN_ERROR    = -1;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_TIMEOUT_ERROR    = -2;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_INVALID_ARGUMENT = -3;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_NOT_IMPLEMENTED  = -4;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_I2C_BUS_ERROR    = -5;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_I2C_NO_ACK       = -6;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_BUSY             = -7;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_IO_ERROR         = -8;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_CLOSED           = -9;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_OUT_OF_RESOURCE  = -10;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_BUFFER_OVERFLOW  = -11;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_BUFFER_UNDERFLOW = -12;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_END_OF_STREAM    = -13;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_CHECKSUM_ERROR   = -14;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_PROTOCOL_ERROR   = -15;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_DISCONNECTED     = -16;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_REMOTE_FAULT     = -17;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_UNSUPPORTED      = -18;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_DEVICE_MISMATCH  = -19;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_INVALID_STATE    = -20;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_NOT_CONNECTED    = -21;
static constexpr lhal_if_v2_status_t LHAL_IF_V2_WOULD_BLOCK      = -22;
#else
#define LHAL_IF_V2_ASYNC_RUNNING    ((lhal_if_v2_status_t)1)
#define LHAL_IF_V2_OK               ((lhal_if_v2_status_t)0)
#define LHAL_IF_V2_UNKNOWN_ERROR    ((lhal_if_v2_status_t)(-1))
#define LHAL_IF_V2_TIMEOUT_ERROR    ((lhal_if_v2_status_t)(-2))
#define LHAL_IF_V2_INVALID_ARGUMENT ((lhal_if_v2_status_t)(-3))
#define LHAL_IF_V2_NOT_IMPLEMENTED  ((lhal_if_v2_status_t)(-4))
#define LHAL_IF_V2_I2C_BUS_ERROR    ((lhal_if_v2_status_t)(-5))
#define LHAL_IF_V2_I2C_NO_ACK       ((lhal_if_v2_status_t)(-6))
#define LHAL_IF_V2_BUSY             ((lhal_if_v2_status_t)(-7))
#define LHAL_IF_V2_IO_ERROR         ((lhal_if_v2_status_t)(-8))
#define LHAL_IF_V2_CLOSED           ((lhal_if_v2_status_t)(-9))
#define LHAL_IF_V2_OUT_OF_RESOURCE  ((lhal_if_v2_status_t)(-10))
#define LHAL_IF_V2_BUFFER_OVERFLOW  ((lhal_if_v2_status_t)(-11))
#define LHAL_IF_V2_BUFFER_UNDERFLOW ((lhal_if_v2_status_t)(-12))
#define LHAL_IF_V2_END_OF_STREAM    ((lhal_if_v2_status_t)(-13))
#define LHAL_IF_V2_CHECKSUM_ERROR   ((lhal_if_v2_status_t)(-14))
#define LHAL_IF_V2_PROTOCOL_ERROR   ((lhal_if_v2_status_t)(-15))
#define LHAL_IF_V2_DISCONNECTED     ((lhal_if_v2_status_t)(-16))
#define LHAL_IF_V2_REMOTE_FAULT     ((lhal_if_v2_status_t)(-17))
#define LHAL_IF_V2_UNSUPPORTED      ((lhal_if_v2_status_t)(-18))
#define LHAL_IF_V2_DEVICE_MISMATCH  ((lhal_if_v2_status_t)(-19))
#define LHAL_IF_V2_INVALID_STATE    ((lhal_if_v2_status_t)(-20))
#define LHAL_IF_V2_NOT_CONNECTED    ((lhal_if_v2_status_t)(-21))
#define LHAL_IF_V2_WOULD_BLOCK      ((lhal_if_v2_status_t)(-22))
#endif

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
