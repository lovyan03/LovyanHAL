/* SPDX-License-Identifier: MIT
 *
 * Minimal C-ABI contract for platform-neutral display output/input.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Layout-fixed for a given LHAL_IF_V2_DISPLAY_ABI_ID per target ABI once
 *   published (pre-release ABI is not yet finalized). After publication, do
 *   not append fields to structs under the same ABI ID; extensions use new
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
    LHAL_IF_V2_DISPLAY_CAP_READ        = (1u << 0), /* read_rect() supported */
    LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE = (1u << 1), /* FLAG_ASYNC on write_rect() supported */
    LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB   = (1u << 2), /* EXT_DIRECT_FB available */
    LHAL_IF_V2_DISPLAY_CAP_TRANSFORM   = (1u << 3), /* EXT_TRANSFORM available */
    LHAL_IF_V2_DISPLAY_CAP_POWER       = (1u << 4), /* EXT_POWER available */
    LHAL_IF_V2_DISPLAY_CAP_PALETTE     = (1u << 5), /* EXT_PALETTE available */
    LHAL_IF_V2_DISPLAY_CAP_STREAM      = (1u << 6), /* EXT_STREAM available */
    LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED =
        (1u << 7), /* flush() swaps/presents back buffer; next draw buffer contents are unspecified after present */
    /* Mutually exclusive with CAP_DOUBLE_BUFFERED. Once completed, a write_rect() is visible on the display without
     * flush(); for write_rect(), flush() only waits for completion (fill_rect() CPU fallback and direct-FB writes may
     * still require flush() to become visible). A caller may overlap async writes of one frame with the next using
     * distinct buffers, while keeping each FLAG_ASYNC src->data immutable until a subsequent flush() returns OK. */
    LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT = (1u << 8)
};

/* Transfer flags for write_rect() / stream push_pixels(). */
enum {
    LHAL_IF_V2_DISPLAY_FLAG_NONE  = 0x00u,
    LHAL_IF_V2_DISPLAY_FLAG_ASYNC = (1u << 0) /* Caller keeps src->data immutable until flush() returns OK */
};

/* Flags for flush(). Unknown bits MUST return LHAL_IF_V2_INVALID_ARGUMENT. */
enum {
    LHAL_IF_V2_DISPLAY_FLUSH_NONE       = 0x00u,
    LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT = (1u << 0) /* Drain pending async writes only; do not swap/present */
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
     * (a valid handle's ops must provide them). read_rect, fill_rect,
     * query_ext, begin_access and end_access may be NULL; a NULL
     * read_rect/fill_rect behaves as LHAL_IF_V2_UNSUPPORTED, a NULL query_ext
     * yields NULL for every ID, and NULL begin_access/end_access means the
     * display has no Access-batching scope (drawing works as usual).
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
     * - Without FLAG_ASYNC, src->data may be reused as soon as the call returns
     *   LHAL_IF_V2_OK. After an error the bus may not have confirmed that it is
     *   done with the data; on displays with begin_access(), keep it until a
     *   later outermost begin_access() returns LHAL_IF_V2_OK.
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
     * - If no non-empty write (`write_rect`, `fill_rect`, or `unlock_fb` with
     *   a non-empty dirty rect) has occurred since the last successful present,
     *   flush() MUST NOT swap/rotate the presented buffer; it waits for any
     *   pending completion and returns LHAL_IF_V2_OK.
     * - `rect` is a presentation hint (NULL = full display).
     * - `timeout_us == 0`: non-blocking poll (LHAL_IF_V2_BUSY if pending).
     * - `timeout_us == UINT32_MAX`: wait indefinitely.
     * - `flags`: bitmask of `LHAL_IF_V2_DISPLAY_FLUSH_*` (unknown bits return
     *   LHAL_IF_V2_INVALID_ARGUMENT). `LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT`
     *   waits for pending async writes without presenting/swapping buffers.
     */
    lhal_if_v2_status_t (*flush)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect, uint32_t timeout_us,
                                 uint32_t flags);

    /* Query optional extension table by immutable 32-bit ID (NULL if unsupported). */
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);

    /*
     * Optional Access-batching scope (both NULL or both non-NULL).
     * Capability discovery is the ops pointers themselves (`begin_access != NULL
     * && end_access != NULL`); no `LHAL_IF_V2_DISPLAY_CAP_*` bit is defined.
     *
     * Holds the underlying bus Access open across multiple drawing calls so
     * each call borrows the active Access instead of acquiring and releasing
     * the bus every time. Calls outside the scope acquire and release per call
     * as before.
     *
     * - Acquisition follows the wait and exclusion policy configured on the
     *   display's accessor (same as a single draw outside the scope) and may
     *   block indefinitely by default. If begin_access() returns anything
     *   other than LHAL_IF_V2_OK, no scope was opened (callers inspect the
     *   returned status such as BUSY to decide whether to retry).
     * - Nestable by count: the outermost begin_access() acquires the bus
     *   Access and the outermost end_access() releases it.
     * - `out_consumed` on end_access() (optional; ignored when NULL) is set to
     *   1 if this call consumed one nesting level (popped an inner level or
     *   closed the outermost scope, even when returning a sticky or close
     *   error), and 0 if no level was consumed (invalid token, no active
     *   scope, or the underlying Access remained open). Calling the outermost
     *   end_access() from a transfer callback on the same display is a
     *   contract violation (it cannot close the Access and sets
     *   *out_consumed = 0).
     * - Do NOT pair an end_access() with a begin_access() that returned
     *   anything other than LHAL_IF_V2_OK.
     * - On providers that implement begin_access/end_access, calling
     *   end_access() without a matching begin_access() returns
     *   LHAL_IF_V2_INVALID_STATE with *out_consumed = 0. On a valid handle
     *   where both pointers are NULL, the C++ DisplayHandle wrapper does not
     *   track counts and always returns LHAL_IF_V2_OK with *out_consumed = true
     *   as a virtual no-op level (so mismatched calls stay silent on NULL-op
     *   displays); an invalid handle returns LHAL_IF_V2_CLOSED with
     *   *out_consumed = false.
     * - The scope is owned by the task that opened it; do not pass the handle
     *   across tasks while a scope is active. This includes nested
     *   begin_access() calls: they only count, without waiting or checking the
     *   calling task.
     *   Exception: the C++ `lhal::v2::display::StripSession` wrapper (in its
     *   `SpiPipeline` mode over `PortableSpiDisplay`) may advance the active
     *   SPI DMA stream from other producer tasks inside `borrow()` / `commit()`
     *   while serializing all bus progress under its internal mutex; opening
     *   the session (`beginFrame()`), `endFrame()`, `finish()`, and destroying
     *   the session (which closes the underlying `end_access()`) remain
     *   restricted to the owning task.
     * - Sticky error: any non-OK, non-BUSY error inside the scope (including
     *   argument/unsupported errors) is latched as the scope's first error.
     *   Every subsequent call in the scope except get_info(), query_ext()
     *   (whose returned extension entries still gate on the sticky error), and
     *   inner end_access() (which still pops its level) returns that same
     *   first error immediately after token validation without side effects
     *   (including empty rectangles, read_rect(), flush(), set_brightness(),
     *   get_brightness(), and nested begin_access()). Errors of get_info()
     *   itself are never latched (it does not touch the bus). BUSY is not
     *   latched; the call returns BUSY and the scope remains open for retry.
     * - After an error is returned inside a scope, callers must not free or
     *   overwrite pixel buffers passed to draws in that scope until the
     *   outermost end_access() has consumed the scope (*out_consumed = 1) and
     *   a subsequent outermost begin_access() on this handle returns
     *   LHAL_IF_V2_OK (do not treat a draw returning OK as proof of recovery,
     *   since empty rectangles return OK without touching the bus). Likewise,
     *   after a scope ends with an error, before accessing another device on
     *   the same SDK bus through a non-HAL driver, confirm that both the
     *   subsequent outermost begin_access() and its end_access() return
     *   LHAL_IF_V2_OK; otherwise the SDK bus lock may still be held.
     * - Exclusion details depend on the underlying bus implementation. For
     *   example, on a local ESP-IDF hardware SPI bus the scope holds both the
     *   SDK bus lock (`spi_device_acquire_bus`) and its PM lock for the entire
     *   scope: another HAL Accessor on the same task gets INVALID_STATE, other
     *   tasks wait on the bus mutex, and synchronously waiting for completion
     *   on another device of the same SDK bus (directly on the same task or by
     *   waiting on another task) will not return (deadlock). No duration cap
     *   is enforced here; callers sharing a bus with another device (e.g. SD
     *   card) must end the scope before accessing it, even on displays where
     *   begin_access/end_access are NULL.
     */
    lhal_if_v2_status_t (*begin_access)(void* ctx, uint64_t token);
    lhal_if_v2_status_t (*end_access)(void* ctx, uint64_t token, uint8_t* out_consumed);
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

/* Reserved for internal extensions shared within a single build.
 * No stable ABI is implied for IDs in this inclusive range. */
#define LHAL_IF_V2_DISPLAY_EXT_PRIVATE_BASE 0x4C480000u
#define LHAL_IF_V2_DISPLAY_EXT_PRIVATE_END  0x4C48FFFFu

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
    /*
     * Individual entries may be NULL or return LHAL_IF_V2_UNSUPPORTED.
     *
     * LHAL_IF_V2_DISPLAY_CAP_POWER and non-NULL function pointers indicate that
     * a call may be attempted; actual support is confirmed by the first call's
     * return value (distinguish LHAL_IF_V2_UNSUPPORTED from I/O errors).
     *
     * Call power and brightness entries outside begin_access()/end_access()
     * scopes and from the drawing task: non-OK, non-BUSY errors inside a scope
     * (including UNSUPPORTED) latch as the scope's sticky error and halt
     * subsequent draws, and self-emissive panels share the drawing bus.
     *
     * get_brightness returns the initial brightness level or the last
     * requested level whose set succeeded (0..65535; failed sets do not
     * overwrite it) and returns LHAL_IF_V2_INVALID_ARGUMENT if out_level is
     * NULL. Providers that delegate to an injected brightness source do not
     * cache a separate copy and return LHAL_IF_V2_UNSUPPORTED when the source
     * cannot read back.
     */
    lhal_if_v2_status_t (*set_power)(void* ctx, uint64_t token, uint8_t on);
    lhal_if_v2_status_t (*set_sleep)(void* ctx, uint64_t token, uint8_t sleep);
    lhal_if_v2_status_t (*set_brightness)(void* ctx, uint64_t token, uint16_t level); /* 0..65535 */
    lhal_if_v2_status_t (*get_brightness)(void* ctx, uint64_t token, uint16_t* out_level);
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
