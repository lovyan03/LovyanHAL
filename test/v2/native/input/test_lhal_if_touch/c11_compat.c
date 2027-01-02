/* SPDX-License-Identifier: MIT */
#include <lhal_if/v2/input/touch.h>
#include <lhal_if/v2/input/touch_transform.h>

_Static_assert(LHAL_IF_V2_TOUCH_ABI_ID == 0x02000001u, "touch ABI");
_Static_assert(sizeof(lhal_if_v2_touch_panel_info_t) == 28, "info layout");
_Static_assert(sizeof(lhal_if_v2_touch_point_t) == 16, "point layout");
_Static_assert(sizeof(lhal_if_v2_touch_frame_t) == 8, "frame layout");

_Static_assert(sizeof(lhal_if_v2_touch_affine_t) == 28, "affine layout");
_Static_assert(offsetof(lhal_if_v2_touch_affine_t, shift) == 24, "shift offset");
_Static_assert(offsetof(lhal_if_v2_touch_affine_t, reserved) == 25, "reserved offset");

lhal_if_v2_status_t touch_c11_probe(lhal_if_v2_touch_panel_handle_t h)
{
    lhal_if_v2_touch_panel_info_t info;
    lhal_if_v2_touch_frame_t frame;
    lhal_if_v2_touch_point_t points[2];
    if (h.ops->get_info(h.ctx, h.token, &info) != LHAL_IF_V2_OK || info.max_points != 2) return LHAL_IF_V2_IO_ERROR;
    if ((info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH) == 0u) return LHAL_IF_V2_IO_ERROR;
    if (h.ops->query_ext) {
        const lhal_if_v2_touch_panel_ext_power_t* pwr = (const lhal_if_v2_touch_panel_ext_power_t*)h.ops->query_ext(
            h.ctx, h.token, LHAL_IF_V2_TOUCH_PANEL_EXT_POWER);
        (void)pwr;
    }
    const lhal_if_v2_status_t status = h.ops->read(h.ctx, h.token, points, 2, &frame);
    if (status != LHAL_IF_V2_OK) return status;
    if (!frame.count) return LHAL_IF_V2_IO_ERROR;
    const lhal_if_v2_touch_affine_t m = {1, 0, 1, 0, 1, 0, 0, {0}};
    if (lhal_if_v2_touch_apply_affine(&m, points) != LHAL_IF_V2_OK ||
        lhal_if_v2_touch_rotate(points, 320, 240, 90) != LHAL_IF_V2_OK || points[0].x != 34 || points[0].y != 6)
        return LHAL_IF_V2_IO_ERROR;
    if (lhal_if_v2_touch_apply_transform(points, 240, 320,
                                         LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y) !=
            LHAL_IF_V2_OK ||
        points[0].x != 6 || points[0].y != 205)
        return LHAL_IF_V2_IO_ERROR;
    return LHAL_IF_V2_OK;
}
