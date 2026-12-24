/* SPDX-License-Identifier: MIT
 *
 * Minimal fixed C-ABI contract for synchronous I2C master transfer and
 * pure-C lifecycle (acquire / close).
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Byte-fixed for a given LHAL_IF_V2_I2C_ABI_ID per target ABI (size/align).
 *   Never append fields to structs under this ABI ID; extensions must use new
 *   struct names and query_ext().
 * - Shared across HAL distributions under the common include path
 *   <lhal_if/v2/bus/i2c.h> (or a byte-identical fallback copy in drivers).
 */
#ifndef LHAL_IF_V2_BUS_I2C_H_
#define LHAL_IF_V2_BUS_I2C_H_

#define LHAL_IF_V2_I2C_ABI_ID 0x02000001u

#include "../common.h"
#if !defined(LHAL_IF_V2_COMMON_ABI_ID) || (LHAL_IF_V2_COMMON_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/common.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Transfer message flags. */
enum {
    LHAL_IF_V2_I2C_FLAG_WRITE    = 0x00u,
    LHAL_IF_V2_I2C_FLAG_READ     = 0x01u,
    LHAL_IF_V2_I2C_FLAG_NO_STOP  = 0x02u, /* Emit repeated START (or continue with NO_START) before next segment */
    LHAL_IF_V2_I2C_FLAG_NO_START = 0x04u  /* Continue previous same-direction NO_STOP segment without START */
};

typedef struct lhal_if_v2_i2c_bus_config_s {
    int16_t pin_scl; /* Global GPIO number for SCL (-1 = invalid) */
    int16_t pin_sda; /* Global GPIO number for SDA (-1 = invalid) */
    uint32_t flags;  /* Reserved, must be 0 */
} lhal_if_v2_i2c_bus_config_t;

typedef struct lhal_if_v2_i2c_target_s {
    uint16_t addr;      /* 7-bit (0..0x7F) or 10-bit (0..0x3FF) target address */
    uint8_t addr_10bit; /* 0 = 7-bit, 1 = 10-bit */
    uint8_t reserved;   /* Must be 0 */
    uint32_t freq_hz;   /* 0 = provider default */
    /*
     * Bus lock acquisition wait in us (the SCL stall limit is separate).
     * Same sentinels as the other v2 timeouts (e.g. image/display.h flush()):
     * 0 = do not wait (single try-lock attempt), UINT32_MAX = wait indefinitely.
     * Note: 0 used to mean "provider default"; a zero-initialized target now
     * fails with a timeout status instead of blocking when the bus is held.
     */
    uint32_t lock_wait_us;
} lhal_if_v2_i2c_target_t;

typedef struct lhal_if_v2_i2c_msg_s {
    uint8_t* data;  /* Caller-owned buffer for the duration of transfer() */
    size_t len;     /* Byte count */
    uint32_t flags; /* Bitmask of LHAL_IF_V2_I2C_FLAG_* */
} lhal_if_v2_i2c_msg_t;

typedef struct lhal_if_v2_i2c_ops_s {
    /*
     * Execute an atomic sequence of I2C segments (supports repeated START).
     *
     * Contract:
     * - Provider validates `token` (generation/close check), validates the
     *   entire message sequence BEFORE emitting START, and locks the bus
     *   internally.
     * - Malformed inputs (msg_count == 0, unknown flags, NULL data with len > 0,
     *   out-of-range address, leading NO_START, trailing NO_STOP, mismatched
     *   NO_START direction) return LHAL_IF_V2_INVALID_ARGUMENT before START.
     * - Valid sequences that the provider cannot reproduce atomically return
     *   LHAL_IF_V2_UNSUPPORTED before START (never silently split).
     * - A single zero-length WRITE segment probes target address ACK.
     * - Valid 10-bit addresses may be attempted by the backend if support is
     *   only known at runtime; runtime errors do not guarantee zero wire side
     *   effects.
     */
    lhal_if_v2_status_t (*transfer)(void* ctx, uint64_t token, const lhal_if_v2_i2c_target_t* target,
                                    const lhal_if_v2_i2c_msg_t* msgs, size_t msg_count);

    /*
     * Query an optional extension table by immutable 32-bit extension ID.
     * Optional: returns NULL if unsupported; transfer() never requires it.
     */
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);
} lhal_if_v2_i2c_ops_t;

/*
 * Value-type borrowed I2C bus handle (trivially copyable, no adapter lifetime
 * dependency). `token` embeds the provider's 8-byte generation-checked handle.
 */
typedef struct lhal_if_v2_i2c_handle_s {
    void* ctx;                       /* Provider context (may be NULL) */
    const lhal_if_v2_i2c_ops_t* ops; /* Immutable operation table */
    uint64_t token;                  /* Opaque 8-byte bus handle token */
} lhal_if_v2_i2c_handle_t;

/*
 * Pure-C I2C bus lifecycle entry points (single active HAL provider).
 *
 * - lhal_if_v2_i2c_acquire() returns the same bus token for identical wiring
 *   (no per-caller reference count).
 * - lhal_if_v2_i2c_close() clears handle->token ONLY on LHAL_IF_V2_OK or
 *   LHAL_IF_V2_CLOSED. On retryable failure (e.g. LHAL_IF_V2_BUSY),
 *   handle->token is preserved so the caller may retry close().
 */
lhal_if_v2_status_t lhal_if_v2_i2c_acquire(const lhal_if_v2_i2c_bus_config_t* cfg, lhal_if_v2_i2c_handle_t* out_handle);
lhal_if_v2_status_t lhal_if_v2_i2c_close(lhal_if_v2_i2c_handle_t* handle);

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_BUS_I2C_H_ */
