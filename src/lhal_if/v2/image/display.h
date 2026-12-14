/* SPDX-License-Identifier: MIT
 *
 * Minimal frozen C-ABI contract for platform-neutral display output/input.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Byte-frozen for a given LHAL_IF_V2_DISPLAY_ABI_ID per target ABI.
 *   Never append fields to structs under this ABI ID; extensions must use new
 *   struct names and query_ext().
 * - No shape drawing or color conversion implementation belongs here.
 * - `token == 0` is always invalid across all lhal_if/v2 handle categories.
 */
#ifndef LHAL_IF_V2_IMAGE_DISPLAY_H_
#define LHAL_IF_V2_IMAGE_DISPLAY_H_

#define LHAL_IF_V2_DISPLAY_ABI_ID 0x02000001u

#include "view.h"
#if !defined(LHAL_IF_V2_IMAGE_VIEW_ABI_ID) || (LHAL_IF_V2_IMAGE_VIEW_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/view.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Capability flags reported by get_info(). */
enum {
    LHAL_IF_V2_DISPLAY_CAP_READ            = (1u << 0), /* read_rect() supported */
    LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE     = (1u << 1), /* FLAG_ASYNC on write_rect() supported */
    LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB       = (1u << 2), /* EXT_DIRECT_FB available */
    LHAL_IF_V2_DISPLAY_CAP_TRANSFORM       = (1u << 3), /* EXT_TRANSFORM available */
    LHAL_IF_V2_DISPLAY_CAP_POWER           = (1u << 4), /* EXT_POWER available */
    LHAL_IF_V2_DISPLAY_CAP_PALETTE         = (1u << 5), /* EXT_PALETTE available */
    LHAL_IF_V2_DISPLAY_CAP_STREAM          = (1u << 6), /* EXT_STREAM available */
    LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED = (1u << 7)  /* flush(NULL) swaps/presents back buffer */
};

/* Transfer flags for write_rect() / stream push_pixels(). */
enum {
    LHAL_IF_V2_DISPLAY_FLAG_NONE  = 0x00u,
    LHAL_IF_V2_DISPLAY_FLAG_ASYNC = (1u << 0) /* Caller keeps src->data immutable until flush() returns OK */
};

typedef struct lhal_if_v2_display_info_s {
    uint16_t width;                          /* Logical width in pixels (reflects HW swap_xy) */
    uint16_t height;                         /* Logical height in pixels (reflects HW swap_xy) */
    lhal_if_v2_pixel_format_t native_format; /* Native pixel format descriptor */
    uint32_t caps;                           /* Bitmask of LHAL_IF_V2_DISPLAY_CAP_* */
    uint16_t align_x;                        /* Required x & w alignment (>= 1) */
    uint16_t align_y;                        /* Required y & h alignment (>= 1) */
} lhal_if_v2_display_info_t;

typedef struct lhal_if_v2_display_ops_s {
    /*
     * Member requirements: get_info, write_rect and flush are REQUIRED
     * (a valid handle's ops must provide them). read_rect, fill_rect and
     * query_ext may be NULL; a NULL read_rect/fill_rect behaves as
     * LHAL_IF_V2_UNSUPPORTED and a NULL query_ext yields NULL for every ID.
     *
     * Query current logical geometry, native format, and capability flags.
     * Returns LHAL_IF_V2_INVALID_ARGUMENT if out_info is NULL.
     */
    lhal_if_v2_status_t (*get_info)(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out_info);

    /*
     * Write pixels from `src` view to destination rectangle
     * (dst_x, dst_y, src->width, src->height).
     *
     * Contract:
     * - Baseline requirement is native format only (matched via
     *   lhal_if_v2_pixel_format_equals). Non-native conversion is optional;
     *   unsupported formats return LHAL_IF_V2_UNSUPPORTED.
     * - src->width == 0 || src->height == 0 returns LHAL_IF_V2_OK (no-op).
     * - Out-of-bounds rect, unaligned rect, NULL src/src->data/src->format,
     *   stride_bytes == 0 or |stride_bytes| smaller than required row bytes,
     *   or unknown flags return LHAL_IF_V2_INVALID_ARGUMENT without side effects.
     * - Without FLAG_ASYNC, src->data may be reused immediately on return.
     * - With FLAG_ASYNC, caller MUST keep src->data immutable until a
     *   subsequent flush() returns LHAL_IF_V2_OK.
     */
    lhal_if_v2_status_t (*write_rect)(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                      const lhal_if_v2_image_const_view_t* src, uint32_t flags);

    /*
     * Read pixels from (src_x, src_y, dst->width, dst->height) into `dst` view.
     * Returns LHAL_IF_V2_UNSUPPORTED if readback or format is unsupported.
     * dst == NULL returns LHAL_IF_V2_INVALID_ARGUMENT; a zero width or
     * height in dst returns LHAL_IF_V2_OK (no-op).
     */
    lhal_if_v2_status_t (*read_rect)(void* ctx, uint64_t token, uint16_t src_x, uint16_t src_y,
                                     const lhal_if_v2_image_view_t* dst);

    /*
     * Fill `rect` with a single native-format raw pixel value.
     *
     * `raw_color` encoding:
     * - Sub-byte formats (1/2/4 bpp): lower `bpp` bits hold pixel/index value.
     * - Byte-multiple formats: `byte[i] = (raw_color >> (8*i)) & 0xFF` matches
     *   native in-memory pixel byte order (e.g. RGB565_BE: byte0 = MSB in bits 7..0).
     * - `flags` is reserved (must be 0; unknown bits return INVALID_ARGUMENT).
     * - rect == NULL returns LHAL_IF_V2_INVALID_ARGUMENT; rect->w == 0 or
     *   rect->h == 0 returns LHAL_IF_V2_OK (no-op).
     */
    lhal_if_v2_status_t (*fill_rect)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect, uint32_t raw_color,
                                     uint32_t flags);

    /*
     * Complete all pending asynchronous writes accepted before this call and
     * present buffered contents to the display.
     *
     * - When flush() returns LHAL_IF_V2_OK, ALL prior async write_rect()
     *   source buffers on this handle may be reused regardless of `rect`.
     *   On LHAL_IF_V2_TIMEOUT_ERROR / BUSY, completion is not confirmed.
     * - `rect` is a presentation hint (NULL = full display).
     * - `timeout_us == 0`: non-blocking poll (LHAL_IF_V2_BUSY if pending).
     * - `timeout_us == UINT32_MAX`: wait indefinitely.
     * - `flags` is reserved (must be 0; unknown bits return INVALID_ARGUMENT).
     */
    lhal_if_v2_status_t (*flush)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect, uint32_t timeout_us,
                                 uint32_t flags);

    /* Query optional extension table by immutable 32-bit ID (NULL if unsupported). */
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);
} lhal_if_v2_display_ops_t;

/*
 * Value-type borrowed display handle (trivially copyable).
 * `token == 0` is always invalid (static/local providers use a non-zero token e.g. 1u).
 */
typedef struct lhal_if_v2_display_handle_s {
    void* ctx;
    const lhal_if_v2_display_ops_t* ops;
    uint64_t token;
} lhal_if_v2_display_handle_t;

/* ============================================================================
 * Optional Extension Contracts (queried via ops->query_ext)
 * ============================================================================ */

/* --- EXT 1: Direct Framebuffer Access (zero-copy CPU read/write) --- */
#define LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB 0x44535001u

typedef struct lhal_if_v2_display_ext_direct_fb_s {
    /*
     * Acquire direct CPU access to the writable framebuffer.
     * Lifecycle: lock_fb() -> CPU read/write -> unlock_fb(dirty_rect) -> flush().
     */
    lhal_if_v2_status_t (*lock_fb)(void* ctx, uint64_t token, lhal_if_v2_image_view_t* out_view, uint32_t timeout_us);
    /*
     * Release direct CPU access; pointer returned by lock_fb() is immediately
     * invalidated. Accumulates dirty region for subsequent flush().
     * - dirty_rect == NULL: entire buffer may have been modified.
     * - dirty_rect->w == 0 || dirty_rect->h == 0: read-only unlock (no writes).
     */
    lhal_if_v2_status_t (*unlock_fb)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* dirty_rect);
} lhal_if_v2_display_ext_direct_fb_t;

/* --- EXT 2: Hardware Orientation / Transform (swap_xy / mirror) --- */
#define LHAL_IF_V2_DISPLAY_EXT_TRANSFORM 0x44535002u

enum {
    LHAL_IF_V2_DISPLAY_TRANSFORM_NONE     = 0x00u,
    LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY  = (1u << 0),
    LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X = (1u << 1),
    LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y = (1u << 2)
};

typedef struct lhal_if_v2_display_ext_transform_s {
    /* Unsupported combinations MUST return LHAL_IF_V2_UNSUPPORTED without partial change.
     * While direct-FB access is locked or an async write is still pending,
     * set_transform MUST return LHAL_IF_V2_BUSY and change nothing. */
    lhal_if_v2_status_t (*set_transform)(void* ctx, uint64_t token, uint32_t transform_flags);
    lhal_if_v2_status_t (*get_transform)(void* ctx, uint64_t token, uint32_t* out_transform_flags);
} lhal_if_v2_display_ext_transform_t;

/* --- EXT 3: Power / Sleep / Brightness --- */
#define LHAL_IF_V2_DISPLAY_EXT_POWER 0x44535003u

typedef struct lhal_if_v2_display_ext_power_s {
    /* Individual entries may be NULL or return LHAL_IF_V2_UNSUPPORTED. */
    lhal_if_v2_status_t (*set_power)(void* ctx, uint64_t token, uint8_t on);
    lhal_if_v2_status_t (*set_sleep)(void* ctx, uint64_t token, uint8_t sleep);
    lhal_if_v2_status_t (*set_brightness)(void* ctx, uint64_t token, uint16_t level); /* 0..65535 */
} lhal_if_v2_display_ext_power_t;

/* --- EXT 4: Palette (for INDEX1/2/4/8 displays / CLUT) --- */
#define LHAL_IF_V2_DISPLAY_EXT_PALETTE 0x44535004u

typedef struct lhal_if_v2_display_ext_palette_s {
    lhal_if_v2_status_t (*set_palette)(void* ctx, uint64_t token, uint16_t start_index,
                                       const lhal_if_v2_palette_view_t* palette);
    lhal_if_v2_status_t (*get_palette)(void* ctx, uint64_t token, uint16_t start_index,
                                       lhal_if_v2_palette_mut_view_t* out_palette);
} lhal_if_v2_display_ext_palette_t;

/* --- EXT 5: Streamed Window Push (for chunked SPI / 8080 transfers) --- */
#define LHAL_IF_V2_DISPLAY_EXT_STREAM 0x44535005u

typedef struct lhal_if_v2_display_ext_stream_s {
    lhal_if_v2_status_t (*begin_window)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                        lhal_if_v2_pixel_format_t fmt);
    lhal_if_v2_status_t (*push_pixels)(void* ctx, uint64_t token, const void* src, size_t pixel_count, uint32_t flags);
    lhal_if_v2_status_t (*end_window)(void* ctx, uint64_t token, uint32_t timeout_us);
} lhal_if_v2_display_ext_stream_t;

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_IMAGE_DISPLAY_H_ */
