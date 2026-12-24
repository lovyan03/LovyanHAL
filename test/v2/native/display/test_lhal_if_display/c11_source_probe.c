/* SPDX-License-Identifier: MIT
 * Pure C11 translation unit verifying that <lhal_if/v2/image/display_source.h>
 * is self-contained: it must stay the only include here.
 */
#include <lhal_if/v2/image/display_source.h>

_Static_assert(LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID == 0x02000001u, "display_source ABI ID");
_Static_assert(LHAL_IF_V2_DISPLAY_EXT_SOURCE == 0x44535006u, "EXT_SOURCE ID");

static lhal_if_v2_status_t fill_gradient(void* ctx, void* dst, size_t len)
{
    uint8_t* next = (uint8_t*)ctx;
    uint8_t* out  = (uint8_t*)dst;
    for (size_t i = 0u; i < len; ++i) {
        out[i] = (*next)++;
    }
    return LHAL_IF_V2_OK;
}

lhal_if_v2_status_t lhal_if_display_source_c11_probe(lhal_if_v2_display_handle_t h, const lhal_if_v2_image_rect_t* rect,
                                                     lhal_if_v2_pixel_format_t fmt)
{
    if (h.ops->query_ext == NULL) {
        return LHAL_IF_V2_UNSUPPORTED;
    }
    const lhal_if_v2_display_ext_source_t* ext =
        (const lhal_if_v2_display_ext_source_t*)h.ops->query_ext(h.ctx, h.token, LHAL_IF_V2_DISPLAY_EXT_SOURCE);
    if (ext == NULL) {
        return LHAL_IF_V2_UNSUPPORTED;
    }
    uint8_t next                             = 1u;
    lhal_if_v2_display_pixel_reader_t reader = {&next, fill_gradient};
    return ext->write_rect_from(h.ctx, h.token, rect, fmt, &reader, 0u);
}
