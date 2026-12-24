/* SPDX-License-Identifier: MIT */
#ifndef LHAL_IF_V2_INPUT_TOUCH_TRANSFORM_H_
#define LHAL_IF_V2_INPUT_TOUCH_TRANSFORM_H_
#include "touch.h"
#if !defined(LHAL_IF_V2_TOUCH_ABI_ID) || (LHAL_IF_V2_TOUCH_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/input/touch.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Rows (a,b,c) and (d,e,f) multiply (x,y,1), then divide by 2^shift (0..31). */
typedef struct lhal_if_v2_touch_affine_s {
    int32_t a, b, c, d, e, f;
    uint8_t shift;
    uint8_t reserved[3]; /* Reserved; set to zero (ignored). */
} lhal_if_v2_touch_affine_t;

static inline int64_t lhal_if_v2_touch_detail_floor_row_(int32_t a, int32_t b, int32_t c, int32_t x, int32_t y,
                                                         uint8_t shift)
{
    /* Each product fits. The minimum sum is -2^63 + 2^31. Positive
     * overflow already exceeds the output range even at shift 31. */
    const int64_t p = (int64_t)a * x + c;
    const int64_t q = (int64_t)b * y;
    if (shift > 31 || (q > 0 && p > INT64_MAX - q)) return INT64_MAX;
    const int64_t sum   = p + q;
    const int64_t scale = INT64_C(1) << shift;
    return sum / scale - (sum % scale < 0);
}

/* LHAL_IF_V2_OK updates the point in place. LHAL_IF_V2_INVALID_ARGUMENT
 * (null pointer or shift > 31) and LHAL_IF_V2_BUFFER_OVERFLOW (result outside
 * int32_t) leave it unchanged. */
static inline lhal_if_v2_status_t lhal_if_v2_touch_apply_affine(const lhal_if_v2_touch_affine_t* m,
                                                                lhal_if_v2_touch_point_t* p)
{
    if (!m || !p || m->shift > 31) return LHAL_IF_V2_INVALID_ARGUMENT;
    const int64_t x = lhal_if_v2_touch_detail_floor_row_(m->a, m->b, m->c, p->x, p->y, m->shift);
    const int64_t y = lhal_if_v2_touch_detail_floor_row_(m->d, m->e, m->f, p->x, p->y, m->shift);
    if (x < INT32_MIN || x > INT32_MAX || y < INT32_MIN || y > INT32_MAX) return LHAL_IF_V2_BUFFER_OVERFLOW;
    p->x = (int32_t)x;
    p->y = (int32_t)y;
    return LHAL_IF_V2_OK;
}

/* Rotate the natural point (x, y) clockwise using natural display dimensions:
 * 90 -> (height - 1 - y, x), 180 -> (width - 1 - x, height - 1 - y),
 * 270 -> (y, width - 1 - x). To undo 90 degrees, pass the rotated dimensions
 * (height, width) and 270 degrees.
 * LHAL_IF_V2_OK updates the point in place. LHAL_IF_V2_INVALID_ARGUMENT
 * (null point, nonpositive dimensions or unsupported angle) and
 * LHAL_IF_V2_BUFFER_OVERFLOW (result outside int32_t) leave it unchanged.
 * Floor natural coordinates FIRST:
 * reflecting a fractional last pixel before flooring can produce -1 instead of 0. */
static inline lhal_if_v2_status_t lhal_if_v2_touch_rotate(lhal_if_v2_touch_point_t* p, int32_t width, int32_t height,
                                                          uint16_t degrees)
{
    if (!p || width <= 0 || height <= 0) return LHAL_IF_V2_INVALID_ARGUMENT;
    int64_t x = p->x, y = p->y;
    switch (degrees) {
        case 0:
            return LHAL_IF_V2_OK;
        case 90:
            x = (int64_t)height - 1 - p->y;
            y = p->x;
            break;
        case 180:
            x = (int64_t)width - 1 - p->x;
            y = (int64_t)height - 1 - p->y;
            break;
        case 270:
            x = p->y;
            y = (int64_t)width - 1 - p->x;
            break;
        default:
            return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    if (x > INT32_MAX || y > INT32_MAX) return LHAL_IF_V2_BUFFER_OVERFLOW;
    p->x = (int32_t)x;
    p->y = (int32_t)y;
    return LHAL_IF_V2_OK;
}
#ifdef __cplusplus
}
#endif
#endif
