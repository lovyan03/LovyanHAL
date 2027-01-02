// SPDX-License-Identifier: MIT
#ifndef LHAL_IF_V2_INPUT_TOUCH_HPP_
#define LHAL_IF_V2_INPUT_TOUCH_HPP_
#include "touch.h"
#include <cstddef>
#if !defined(LHAL_IF_V2_TOUCH_ABI_ID) || LHAL_IF_V2_TOUCH_ABI_ID != 0x02000001u
#error "Incompatible lhal_if/v2/input/touch.h included"
#endif

namespace lhal_if::v2 {
constexpr bool isTouchContact(const lhal_if_v2_touch_point_t& p) noexcept
{
    return p.size > 0u;
}
constexpr bool isTouchHover(const lhal_if_v2_touch_point_t& p) noexcept
{
    return p.size == 0u && (p.flags & LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER) != 0u;
}
inline const lhal_if_v2_touch_point_t* firstTouchContact(const lhal_if_v2_touch_point_t* points,
                                                         uint16_t count) noexcept
{
    if (!points) return nullptr;
    for (uint16_t i = 0; i < count; ++i) {
        if (isTouchContact(points[i])) return &points[i];
    }
    return nullptr;
}

class TouchPanelHandle {
public:
    constexpr TouchPanelHandle() noexcept = default;
    constexpr TouchPanelHandle(lhal_if_v2_touch_panel_handle_t h) noexcept : _h{h}
    {
    }
    // Structural only. The provider checks the generation on each call.
    constexpr bool valid() const noexcept
    {
        return _h.ops && _h.token && _h.ops->get_info && _h.ops->read;
    }
    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }
    constexpr lhal_if_v2_touch_panel_handle_t raw() const noexcept
    {
        return _h;
    }
    lhal_if_v2_status_t getInfo(lhal_if_v2_touch_panel_info_t& out) const noexcept
    {
        if (!valid()) return LHAL_IF_V2_CLOSED;
        return _h.ops->get_info(_h.ctx, _h.token, &out);
    }
    lhal_if_v2_status_t read(lhal_if_v2_touch_point_t* out_points, uint16_t capacity,
                             lhal_if_v2_touch_frame_t& out_frame) const noexcept
    {
        if (!valid()) return LHAL_IF_V2_CLOSED;
        return _h.ops->read(_h.ctx, _h.token, out_points, capacity, &out_frame);
    }
    template <size_t N>
    lhal_if_v2_status_t read(lhal_if_v2_touch_point_t (&out_points)[N],
                             lhal_if_v2_touch_frame_t& out_frame) const noexcept
    {
        static_assert(N <= 0xFFFFu, "Touch point array capacity exceeds uint16_t");
        return read(out_points, static_cast<uint16_t>(N), out_frame);
    }
    const void* queryExt(uint32_t id) const noexcept
    {
        return valid() && _h.ops->query_ext ? _h.ops->query_ext(_h.ctx, _h.token, id) : nullptr;
    }
    const lhal_if_v2_touch_panel_ext_power_t* extPower() const noexcept
    {
        return static_cast<const lhal_if_v2_touch_panel_ext_power_t*>(queryExt(LHAL_IF_V2_TOUCH_PANEL_EXT_POWER));
    }

private:
    lhal_if_v2_touch_panel_handle_t _h{};
};
}  // namespace lhal_if::v2
#endif
