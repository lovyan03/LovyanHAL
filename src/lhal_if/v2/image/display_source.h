/* SPDX-License-Identifier: MIT
 *
 * Optional display extension: write one rectangle whose pixels are pulled
 * from the caller, so no full-size pixel buffer is needed.
 *
 * Rules:
 * - Header-only, no dependency other than display.h (C11 / C++17 compatible).
 * - Byte-fixed for a given LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID per target ABI.
 * - Queried with query_ext(LHAL_IF_V2_DISPLAY_EXT_SOURCE). A NULL result is
 *   normal: the caller then splits the rectangle over write_rect().
 */
#ifndef LHAL_IF_V2_IMAGE_DISPLAY_SOURCE_H_
#define LHAL_IF_V2_IMAGE_DISPLAY_SOURCE_H_

#define LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID 0x02000001u

#include "display.h"
#if !defined(LHAL_IF_V2_DISPLAY_ABI_ID) || (LHAL_IF_V2_DISPLAY_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/display.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* --- EXT 6: Pulled rectangle write (caller-supplied pixel reader) --- */
#define LHAL_IF_V2_DISPLAY_EXT_SOURCE 0x44535006u

/*
 * Pixel stream supplied by the caller of write_rect_from().
 *
 * - read() is called on the thread that called write_rect_from(), in stream
 *   order, never overlapping another read(). The stream holds packed rows:
 *   on success the `len` values add up to exactly
 *   lhal_if_v2_pixel_row_bytes(fmt, rect->w) * rect->h, and never exceed it.
 *   `len` is never 0. A call may begin or end in the middle of a row or of a
 *   pixel.
 * - `dst` is provider memory. The callback may access it only during the call.
 * - read() reports a failure with a negative status. After anything but
 *   LHAL_IF_V2_OK it is not called again and write_rect_from() returns that
 *   value, or LHAL_IF_V2_IO_ERROR if it is positive.
 * - read() must not use this display or another device on the same bus. The
 *   provider may keep the bus occupied while read() waits.
 */
typedef struct lhal_if_v2_display_pixel_reader_s {
    void* ctx;
    /* Write exactly `len` bytes to `dst`, continuing the pixel stream. */
    lhal_if_v2_status_t (*read)(void* ctx, void* dst, size_t len);
} lhal_if_v2_display_pixel_reader_t;

typedef struct lhal_if_v2_display_ext_source_s {
    /*
     * Write `rect` with the pixels `reader` supplies. REQUIRED: a provider that
     * returns this table must set it.
     *
     * - Synchronous: `reader` and its `ctx` are not used after the return.
     *   There is no implicit flush().
     * - `fmt` must match the native format (lhal_if_v2_pixel_format_equals);
     *   any other format returns LHAL_IF_V2_UNSUPPORTED.
     * - Other return values are those of write_rect(). Arguments are checked
     *   before the first read(), in this order:
     *   1. An invalid token returns LHAL_IF_V2_CLOSED.
     *   2. NULL `rect`, `reader` or `reader->read`, or a nonzero `flags`,
     *      returns LHAL_IF_V2_INVALID_ARGUMENT.
     *   3. An empty rectangle (w == 0 or h == 0) returns LHAL_IF_V2_OK without
     *      calling read(); `fmt`, position and alignment are not checked.
     *   4. `fmt`: NULL returns LHAL_IF_V2_INVALID_ARGUMENT, not native returns
     *      LHAL_IF_V2_UNSUPPORTED.
     *   5. Bounds, alignment, and a pixel stream longer than SIZE_MAX bytes
     *      return LHAL_IF_V2_INVALID_ARGUMENT.
     * - After a failure the rectangle may be partly updated, and how much of
     *   the stream was consumed is unspecified.
     */
    lhal_if_v2_status_t (*write_rect_from)(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                           lhal_if_v2_pixel_format_t fmt,
                                           const lhal_if_v2_display_pixel_reader_t* reader, uint32_t flags);
} lhal_if_v2_display_ext_source_t;

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_IMAGE_DISPLAY_SOURCE_H_ */
