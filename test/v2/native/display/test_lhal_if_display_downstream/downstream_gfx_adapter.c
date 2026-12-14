/* SPDX-License-Identifier: MIT
 *
 * C (C11-compatible) separate translation unit simulating a downstream graphics
 * library (e.g. a panel adapter). It includes ONLY <lhal_if/v2/image/display.h>
 * and has zero knowledge of concrete HAL headers or display providers.
 */
#if !defined(__STDC_VERSION__) || (__STDC_VERSION__ < 201112L)
#error "downstream_gfx_adapter.c requires C11 or later"
#endif

#include <lhal_if/v2/image/display.h>

#if !defined(LHAL_IF_V2_DISPLAY_ABI_ID) || (LHAL_IF_V2_DISPLAY_ABI_ID != 0x02000001u)
#error "Unexpected lhal_if/v2/image/display.h ABI ID"
#endif

#include <stddef.h>
#include <stdint.h>

/* Draw a horizontal-stripe pattern using a SINGLE reusable row buffer.
 * After each synchronous write_rect() returns, the row buffer is immediately
 * overwritten with a poison pattern (0xDEAD) before moving to the next row,
 * verifying (against synchronous host/bus mocks) that the display provider
 * consumes the source during write_rect() and does not defer reading caller
 * memory until a later call such as flush(). (Async bus DMA drain is outside
 * the scope of the synchronous mock bus.) */
lhal_if_v2_status_t downstream_draw_stripes_reusing_row_buf(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                                            uint16_t w, uint16_t h_rows, const uint16_t* row_colors_be)
{
    if (h.ops == NULL || h.token == 0u || row_colors_be == NULL || w == 0u || w > 64u || h_rows == 0u ||
        ((uint32_t)y + (uint32_t)h_rows) > 0x10000u) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }

    uint8_t row_buf[64u * 2u];
    const lhal_if_v2_pixel_format_t fmt = lhal_if_v2_pixel_format_rgb565_be();

    for (uint16_t r = 0u; r < h_rows; ++r) {
        const uint8_t hi = (uint8_t)(row_colors_be[r] >> 8u);
        const uint8_t lo = (uint8_t)(row_colors_be[r] & 0xFFu);
        for (uint16_t c = 0u; c < w; ++c) {
            row_buf[c * 2u]      = hi;
            row_buf[c * 2u + 1u] = lo;
        }

        const lhal_if_v2_image_const_view_t view = {
            row_buf, fmt, (int32_t)(w * 2u), w, 1u, 0u, 0u,
        };
        const lhal_if_v2_status_t st = h.ops->write_rect(h.ctx, h.token, x, (uint16_t)(y + r), &view, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        /* Immediately clobber the shared row buffer with poison bytes. */
        for (uint16_t c = 0u; c < w; ++c) {
            row_buf[c * 2u]      = 0xDEu;
            row_buf[c * 2u + 1u] = 0xADu;
        }
    }

    return h.ops->flush(h.ctx, h.token, NULL, UINT32_MAX, 0u);
}

/* Exercise the EXT_STREAM probe and fallback path: queries EXT_STREAM and,
 * when absent (NULL), falls back to row-by-row synchronous write_rect() using
 * a single reusable row buffer. (The active EXT_STREAM path is intentionally
 * unimplemented here until a provider implements EXT_STREAM.) */
lhal_if_v2_status_t downstream_stream_or_fallback_stripes(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                                          uint16_t w, uint16_t h_rows, const uint16_t* row_colors_be,
                                                          int* out_used_ext_stream)
{
    if (h.ops == NULL || h.token == 0u || row_colors_be == NULL || out_used_ext_stream == NULL) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }

    const void* ext =
        (h.ops->query_ext != NULL) ? h.ops->query_ext(h.ctx, h.token, LHAL_IF_V2_DISPLAY_EXT_STREAM) : NULL;
    if (ext != NULL) {
        *out_used_ext_stream = 1;
        return LHAL_IF_V2_NOT_IMPLEMENTED;
    }

    *out_used_ext_stream = 0;
    return downstream_draw_stripes_reusing_row_buf(h, x, y, w, h_rows, row_colors_be);
}
