/* SPDX-License-Identifier: MIT
 *
 * Non-owning 2D pixel buffer view types for lhal_if/v2/image.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Byte-frozen for a given LHAL_IF_V2_IMAGE_VIEW_ABI_ID per target ABI.
 * - `stride_bytes` MUST be non-zero for any non-empty view (0 is rejected as
 *   LHAL_IF_V2_INVALID_ARGUMENT to avoid sub-view pitch ambiguity).
 * - For negative `stride_bytes` (bottom-up buffers), `data` MUST point to the
 *   start of logical row y = 0 (the physically last row in memory), so row
 *   address is uniformly `data + (intptr_t)(view.y + local_y) * stride_bytes`.
 * - Horizontally packed rows only in v2.0.
 */
#ifndef LHAL_IF_V2_IMAGE_VIEW_H_
#define LHAL_IF_V2_IMAGE_VIEW_H_

#define LHAL_IF_V2_IMAGE_VIEW_ABI_ID 0x02000001u

#include "pixel_format.h"
#if !defined(LHAL_IF_V2_PIXEL_FORMAT_ABI_ID) || (LHAL_IF_V2_PIXEL_FORMAT_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/pixel_format.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lhal_if_v2_image_rect_s {
    uint16_t x; /* Left coordinate (inclusive) */
    uint16_t y; /* Top coordinate (inclusive) */
    uint16_t w; /* Width in pixels (0 = empty / no-op) */
    uint16_t h; /* Height in pixels (0 = empty / no-op) */
} lhal_if_v2_image_rect_t;

/* Non-owning read-only 2D pixel buffer view. */
typedef struct lhal_if_v2_image_const_view_s {
    const void* data;                 /* Logical row 0 base pointer */
    lhal_if_v2_pixel_format_t format; /* Pixel format descriptor */
    int32_t stride_bytes;             /* Non-zero row pitch in bytes (<0 = bottom-up) */
    uint16_t width;                   /* View width in pixels */
    uint16_t height;                  /* View height in pixels */
    uint16_t x;                       /* Sub-view X offset in pixels */
    uint16_t y;                       /* Sub-view Y offset in pixels */
} lhal_if_v2_image_const_view_t;

/* Non-owning read/write 2D pixel buffer view. */
typedef struct lhal_if_v2_image_view_s {
    void* data;                       /* Logical row 0 base pointer */
    lhal_if_v2_pixel_format_t format; /* Pixel format descriptor */
    int32_t stride_bytes;             /* Non-zero row pitch in bytes (<0 = bottom-up) */
    uint16_t width;                   /* View width in pixels */
    uint16_t height;                  /* View height in pixels */
    uint16_t x;                       /* Sub-view X offset in pixels */
    uint16_t y;                       /* Sub-view Y offset in pixels */
} lhal_if_v2_image_view_t;

static inline lhal_if_v2_image_const_view_t lhal_if_v2_image_view_as_const(const lhal_if_v2_image_view_t* v)
{
    lhal_if_v2_image_const_view_t out = {v->data, v->format, v->stride_bytes, v->width, v->height, v->x, v->y};
    return out;
}

static inline lhal_if_v2_image_const_view_t lhal_if_v2_image_const_view_sub(const lhal_if_v2_image_const_view_t* v,
                                                                            uint16_t dx, uint16_t dy, uint16_t w,
                                                                            uint16_t h)
{
    lhal_if_v2_image_const_view_t out = {
        v->data, v->format, v->stride_bytes, w, h, (uint16_t)(v->x + dx), (uint16_t)(v->y + dy)};
    return out;
}

static inline lhal_if_v2_image_view_t lhal_if_v2_image_view_sub(const lhal_if_v2_image_view_t* v, uint16_t dx,
                                                                uint16_t dy, uint16_t w, uint16_t h)
{
    lhal_if_v2_image_view_t out = {
        v->data, v->format, v->stride_bytes, w, h, (uint16_t)(v->x + dx), (uint16_t)(v->y + dy)};
    return out;
}

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_IMAGE_VIEW_H_ */
