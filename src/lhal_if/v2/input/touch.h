/* SPDX-License-Identifier: MIT
 * Dependency-free C11/C++17 ABI. Never append fields under the same ABI ID.
 * Add new structures via query_ext for extensions.
 * One borrowed handle per panel. The provider must outlive all calls.
 * Token zero and expired generations are closed (LHAL_IF_V2_CLOSED, outputs untouched).
 */
#ifndef LHAL_IF_V2_INPUT_TOUCH_H_
#define LHAL_IF_V2_INPUT_TOUCH_H_
#define LHAL_IF_V2_TOUCH_ABI_ID 0x02000001u

#include "../common.h"
#if !defined(LHAL_IF_V2_COMMON_ABI_ID) || LHAL_IF_V2_COMMON_ABI_ID != 0x02000001u
#error "Incompatible lhal_if/v2/common.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum {
    LHAL_IF_V2_TOUCH_PANEL_CAP_NONE        = 0x00u,
    LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH = (1u << 0), /* Set iff max_points > 1 */
    LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID = (1u << 1), /* Stable tracking id while contact persists */
    LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE        = (1u << 2), /* size carries measured area/diameter (off: max_size == 1) */
    LHAL_IF_V2_TOUCH_PANEL_CAP_PRESSURE    = (1u << 3), /* pressure carries measured force/Z (off: max_pressure == 1) */
    LHAL_IF_V2_TOUCH_PANEL_CAP_HOVER       = (1u << 4), /* May report non-contact hover points (FLAG_HOVER) */
    LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT = (1u << 5), /* May report lift-up coordinate points */
    LHAL_IF_V2_TOUCH_PANEL_CAP_RAW_ADC =
        (1u << 6),                               /* Coordinates are raw ADC space requiring upper-layer calibration */
    LHAL_IF_V2_TOUCH_PANEL_CAP_POWER = (1u << 7) /* Set iff query_ext(LHAL_IF_V2_TOUCH_PANEL_EXT_POWER) != NULL */
};

enum {
    LHAL_IF_V2_TOUCH_POINT_FLAG_NONE   = 0x00u,
    LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER  = (1u << 0), /* Non-contact hover point (size and pressure MUST be 0) */
    LHAL_IF_V2_TOUCH_POINT_FLAG_STYLUS = (1u << 1), /* Stylus / pen input */
    LHAL_IF_V2_TOUCH_POINT_FLAG_PALM   = (1u << 2)  /* Palm rejection / large contact hint */
};

/* size and pressure follow the same split as coordinates: the provider reports
 * native values with max_size / max_pressure as the scale reference, and upper
 * layers rescale. Both maxima are always >= 1. Without the matching CAP bit
 * the maximum is exactly 1 and the value is binary (1 in contact, 0 otherwise).
 * With it the maximum is a nominal full scale or the bit-width limit. Values
 * may exceed it, because providers do not saturate. Upper layers clamp if needed. */
typedef struct lhal_if_v2_touch_panel_info_s {
    int32_t min_x;         /* Inclusive minimum X in panel coordinates (after HAL swap/mirror) */
    int32_t max_x;         /* Inclusive maximum X in panel coordinates (min_x <= max_x) */
    int32_t min_y;         /* Inclusive minimum Y in panel coordinates */
    int32_t max_y;         /* Inclusive maximum Y in panel coordinates (min_y <= max_y) */
    uint32_t caps;         /* Bitmask of LHAL_IF_V2_TOUCH_PANEL_CAP_* */
    uint16_t max_points;   /* Maximum points returned by read() (>= 1) */
    uint16_t max_size;     /* Native full-scale size (>= 1; exactly 1 when CAP_SIZE is off) */
    uint16_t max_pressure; /* Native full-scale pressure (>= 1; exactly 1 when CAP_PRESSURE is off) */
    uint16_t reserved;     /* Must be 0 */
} lhal_if_v2_touch_panel_info_t;

/* A contact has size >= 1 and pressure >= 1. Providers raise a measured 0 to 1
 * while in contact. Hover and lift-up points have size == 0 and pressure == 0. */
typedef struct lhal_if_v2_touch_point_s {
    int32_t x;         /* Panel X coordinate (not clamped to display bounds) */
    int32_t y;         /* Panel Y coordinate (not clamped to display bounds) */
    uint16_t id;       /* Stable with CAP_TRACKING_ID, otherwise unspecified and possibly unstable */
    uint16_t size;     /* Native size, >= 1 in contact (1 when CAP_SIZE is off), 0 for hover/release */
    uint16_t pressure; /* Native pressure, >= 1 in contact (1 when CAP_PRESSURE is off), 0 for hover/release */
    uint16_t flags;    /* Bitmask of LHAL_IF_V2_TOUCH_POINT_FLAG_* */
} lhal_if_v2_touch_point_t;

/* Compare seq only within a token. Reset last_seq to zero when reacquiring a handle. */
typedef struct lhal_if_v2_touch_frame_s {
    uint32_t seq;      /* 0 = no complete observation yet; increments on each new observation (wraps 0xFFFFFFFF -> 1) */
    uint16_t count;    /* Number of valid entries written to out_points (0..capacity) */
    uint16_t reserved; /* Must be 0 */
} lhal_if_v2_touch_frame_t;

/* get_info and read are required. A missing query_ext or unknown ID means no extension.
 * get_info rejects null out_info with LHAL_IF_V2_INVALID_ARGUMENT.
 * query_ext returns NULL for a zero or expired token.
 * Before I/O, read rejects a null frame or null points with positive capacity
 * (INVALID_ARGUMENT), then capacity below max_points (BUFFER_OVERFLOW).
 * Both leave outputs untouched. On OK, consume only the first count points.
 * Before the first observation seq and count are zero. Each complete observation
 * advances seq, including an empty frame. No update replays the last snapshot
 * unchanged. Bus errors return a negative status, never synthesize a release
 * and preserve the snapshot and out_frame. Bus errors may overwrite out_points.
 */
typedef struct lhal_if_v2_touch_panel_ops_s {
    lhal_if_v2_status_t (*get_info)(void* ctx, uint64_t token, lhal_if_v2_touch_panel_info_t* out_info);
    lhal_if_v2_status_t (*read)(void* ctx, uint64_t token, lhal_if_v2_touch_point_t* out_points, uint16_t capacity,
                                lhal_if_v2_touch_frame_t* out_frame);
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);
} lhal_if_v2_touch_panel_ops_t;

typedef struct lhal_if_v2_touch_panel_handle_s {
    void* ctx;
    const lhal_if_v2_touch_panel_ops_t* ops;
    uint64_t token;
} lhal_if_v2_touch_panel_handle_t;

#define LHAL_IF_V2_TOUCH_PANEL_EXT_POWER 0x54434801u

/* Pass the handle's ctx and token to each callback. After sleep, power loss
 * or controller reset, the provider must first publish one empty observation
 * (OK, count == 0) on resume to clear the previous snapshot. */
typedef struct lhal_if_v2_touch_panel_ext_power_s {
    /* Individual entries may be NULL or return LHAL_IF_V2_UNSUPPORTED. */
    lhal_if_v2_status_t (*set_power)(void* ctx, uint64_t token, uint8_t on);
    lhal_if_v2_status_t (*set_sleep)(void* ctx, uint64_t token, uint8_t sleep);
} lhal_if_v2_touch_panel_ext_power_t;

#ifdef __cplusplus
}
#endif
#endif
