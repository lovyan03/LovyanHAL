/* SPDX-License-Identifier: MIT
 * Pure C11 translation unit verifying <lhal_if/v2/image/display.h> compiles
 * cleanly under strict C11 and interoperates with a C++ provider handle.
 */
#include <lhal_if/v2/image/display.h>

lhal_if_v2_status_t lhal_if_display_c11_probe(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y, uint32_t raw_color)
{
    lhal_if_v2_display_info_t info;
    lhal_if_v2_status_t st = h.ops->get_info(h.ctx, h.token, &info);
    if (st != LHAL_IF_V2_OK) {
        return st;
    }
    lhal_if_v2_image_rect_t rect = {x, y, 2u, 2u};
    st                           = h.ops->fill_rect(h.ctx, h.token, &rect, raw_color, 0u);
    if (st != LHAL_IF_V2_OK) {
        return st;
    }
    return h.ops->flush(h.ctx, h.token, &rect, 0u, 0u);
}

int lhal_if_display_c11_equals_rgb565_be(lhal_if_v2_pixel_format_t other)
{
    return lhal_if_v2_pixel_format_equals(lhal_if_v2_pixel_format_rgb565_be(), other);
}
