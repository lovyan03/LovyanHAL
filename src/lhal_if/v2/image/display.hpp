// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the frozen C-ABI in <lhal_if/v2/image/display.h>.
// Shared byte-identically across all HAL distributions; vendor namespaces
// re-export these types via `using lhal_if::v2::DisplayHandle;` etc.
#ifndef LHAL_IF_V2_IMAGE_DISPLAY_HPP_
#define LHAL_IF_V2_IMAGE_DISPLAY_HPP_

#include "display.h"
#if !defined(LHAL_IF_V2_DISPLAY_ABI_ID) || (LHAL_IF_V2_DISPLAY_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/display.h included"
#endif

#include <stddef.h>
#include <stdint.h>

namespace lhal_if::v2 {

/// Value-type C++ wrapper around `lhal_if_v2_image_const_view_t`.
struct ImageConstView {
    lhal_if_v2_image_const_view_t raw{nullptr, nullptr, 0, 0u, 0u, 0u, 0u};

    constexpr ImageConstView() noexcept = default;
    constexpr ImageConstView(const lhal_if_v2_image_const_view_t& v) noexcept : raw{v}
    {
    }
    constexpr ImageConstView(const lhal_if_v2_image_view_t& v) noexcept
        : raw{v.data, v.format, v.stride_bytes, v.width, v.height, v.x, v.y}
    {
    }
    inline ImageConstView(const void* data, lhal_if_v2_pixel_format_t fmt, uint16_t w, uint16_t h,
                          int32_t stride_bytes = 0, uint16_t x = 0u, uint16_t y = 0u) noexcept
        : raw{data, fmt, (stride_bytes != 0) ? stride_bytes : static_cast<int32_t>(lhal_if_v2_pixel_row_bytes(fmt, w)),
              w,    h,   x,
              y}
    {
    }

    constexpr operator lhal_if_v2_image_const_view_t() const noexcept
    {
        return raw;
    }

    constexpr ImageConstView subView(uint16_t dx, uint16_t dy, uint16_t w, uint16_t h) const noexcept
    {
        return ImageConstView{lhal_if_v2_image_const_view_t{raw.data, raw.format, raw.stride_bytes, w, h,
                                                            static_cast<uint16_t>(raw.x + dx),
                                                            static_cast<uint16_t>(raw.y + dy)}};
    }
};

/// Value-type C++ wrapper around `lhal_if_v2_image_view_t`.
struct ImageView {
    lhal_if_v2_image_view_t raw{nullptr, nullptr, 0, 0u, 0u, 0u, 0u};

    constexpr ImageView() noexcept = default;
    constexpr ImageView(const lhal_if_v2_image_view_t& v) noexcept : raw{v}
    {
    }
    inline ImageView(void* data, lhal_if_v2_pixel_format_t fmt, uint16_t w, uint16_t h, int32_t stride_bytes = 0,
                     uint16_t x = 0u, uint16_t y = 0u) noexcept
        : raw{data, fmt, (stride_bytes != 0) ? stride_bytes : static_cast<int32_t>(lhal_if_v2_pixel_row_bytes(fmt, w)),
              w,    h,   x,
              y}
    {
    }

    constexpr operator lhal_if_v2_image_view_t() const noexcept
    {
        return raw;
    }
    constexpr operator ImageConstView() const noexcept
    {
        return ImageConstView{raw};
    }

    constexpr ImageView subView(uint16_t dx, uint16_t dy, uint16_t w, uint16_t h) const noexcept
    {
        return ImageView{lhal_if_v2_image_view_t{raw.data, raw.format, raw.stride_bytes, w, h,
                                                 static_cast<uint16_t>(raw.x + dx), static_cast<uint16_t>(raw.y + dy)}};
    }
};

/// Value-type C++ wrapper around `lhal_if_v2_display_handle_t`.
/// Trivially copyable; `token == 0` is always invalid.
struct DisplayHandle {
    lhal_if_v2_display_handle_t raw{nullptr, nullptr, 0u};

    constexpr DisplayHandle() noexcept = default;
    constexpr DisplayHandle(const lhal_if_v2_display_handle_t& h) noexcept : raw{h}
    {
    }

    constexpr operator lhal_if_v2_display_handle_t() const noexcept
    {
        return raw;
    }

    constexpr bool valid() const noexcept
    {
        return raw.ops != nullptr && raw.ops->get_info != nullptr && raw.ops->write_rect != nullptr &&
               raw.ops->flush != nullptr && raw.token != 0u;
    }

    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    inline lhal_if_v2_status_t getInfo(lhal_if_v2_display_info_t& out) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->get_info(raw.ctx, raw.token, &out);
    }

    inline lhal_if_v2_status_t writeRect(uint16_t dst_x, uint16_t dst_y, const ImageConstView& src,
                                         uint32_t flags = LHAL_IF_V2_DISPLAY_FLAG_NONE) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->write_rect(raw.ctx, raw.token, dst_x, dst_y, &src.raw, flags);
    }

    inline lhal_if_v2_status_t readRect(uint16_t src_x, uint16_t src_y, const ImageView& dst) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->read_rect == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return raw.ops->read_rect(raw.ctx, raw.token, src_x, src_y, &dst.raw);
    }

    inline lhal_if_v2_status_t fillRect(const lhal_if_v2_image_rect_t& rect, uint32_t raw_color,
                                        uint32_t flags = 0u) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->fill_rect == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return raw.ops->fill_rect(raw.ctx, raw.token, &rect, raw_color, flags);
    }

    inline lhal_if_v2_status_t flush(const lhal_if_v2_image_rect_t* rect = nullptr, uint32_t timeout_us = UINT32_MAX,
                                     uint32_t flags = 0u) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->flush(raw.ctx, raw.token, rect, timeout_us, flags);
    }

    inline const void* queryExt(uint32_t ext_id) const noexcept
    {
        if (!valid() || raw.ops->query_ext == nullptr) {
            return nullptr;
        }
        return raw.ops->query_ext(raw.ctx, raw.token, ext_id);
    }

    inline const lhal_if_v2_display_ext_direct_fb_t* extDirectFb() const noexcept
    {
        return static_cast<const lhal_if_v2_display_ext_direct_fb_t*>(queryExt(LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB));
    }
    inline const lhal_if_v2_display_ext_transform_t* extTransform() const noexcept
    {
        return static_cast<const lhal_if_v2_display_ext_transform_t*>(queryExt(LHAL_IF_V2_DISPLAY_EXT_TRANSFORM));
    }
    inline const lhal_if_v2_display_ext_power_t* extPower() const noexcept
    {
        return static_cast<const lhal_if_v2_display_ext_power_t*>(queryExt(LHAL_IF_V2_DISPLAY_EXT_POWER));
    }
    inline const lhal_if_v2_display_ext_palette_t* extPalette() const noexcept
    {
        return static_cast<const lhal_if_v2_display_ext_palette_t*>(queryExt(LHAL_IF_V2_DISPLAY_EXT_PALETTE));
    }
    inline const lhal_if_v2_display_ext_stream_t* extStream() const noexcept
    {
        return static_cast<const lhal_if_v2_display_ext_stream_t*>(queryExt(LHAL_IF_V2_DISPLAY_EXT_STREAM));
    }
};

}  // namespace lhal_if::v2

#endif  // LHAL_IF_V2_IMAGE_DISPLAY_HPP_
