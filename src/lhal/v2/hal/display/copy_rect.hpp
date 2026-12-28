// SPDX-License-Identifier: MIT
//
// Moves a rectangle inside one framebuffer, e.g. to scroll it.
#ifndef LHAL_V2_HAL_DISPLAY_COPY_RECT_HPP_
#define LHAL_V2_HAL_DISPLAY_COPY_RECT_HPP_

#include "../../../../lhal_if/v2/image/view.h"
#include "blitter.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

namespace copy_rect_detail {

/// memmove() through a small buffer. The library function copies single bytes on
/// Xtensa, which is several times slower than two memcpy() calls.
inline void moveBytes(uint8_t* dst, const uint8_t* src, size_t size) noexcept
{
    uint8_t chunk[128];
    if (dst < src) {
        for (size_t done = 0u; done < size;) {
            const size_t n = (size - done < sizeof(chunk)) ? size - done : sizeof(chunk);
            std::memcpy(chunk, src + done, n);
            std::memcpy(dst + done, chunk, n);
            done += n;
        }
    } else {
        while (size != 0u) {
            const size_t n = (size < sizeof(chunk)) ? size : sizeof(chunk);
            size -= n;
            std::memcpy(chunk, src + size, n);
            std::memcpy(dst + size, chunk, n);
        }
    }
}

}  // namespace copy_rect_detail

/// Copies the pixels of `src` so that its top-left corner lands on (`dst_x`, `dst_y`).
/// Both rectangles are relative to `view` and may overlap; the result is as if `src`
/// had been read completely first (`BlitterHandle::blit()` does not allow overlap).
///
/// Typical use is between `lock_fb()` and `unlock_fb()`. Displays with
/// `LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED` do not keep the previous frame after a
/// present, so scrolling them this way does not work.
///
/// - `LHAL_IF_V2_INVALID_ARGUMENT`: invalid view, or a rectangle outside of it (no clipping).
/// - `LHAL_IF_V2_UNSUPPORTED`: 1/2/4 bpp when a left edge or the width is not on a byte boundary.
/// - The CPU cache is not written back.
[[nodiscard]] inline lhal_if_v2_status_t copyRect(const lhal_if_v2_image_view_t& view, uint16_t dst_x, uint16_t dst_y,
                                                  const lhal_if_v2_image_rect_t& src) noexcept
{
    const auto fits = [&view, &src](uint32_t x, uint32_t y) noexcept {
        return x + src.w <= view.width && y + src.h <= view.height;
    };
    if (!blitter_detail::isViewValid(&view) || !fits(src.x, src.y) || !fits(dst_x, dst_y)) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    if (src.w == 0u || src.h == 0u) {
        return LHAL_IF_V2_OK;
    }
    const uint32_t per_unit = view.format->pixels_per_unit;
    const uint32_t from_x   = static_cast<uint32_t>(view.x) + src.x;
    const uint32_t to_x     = static_cast<uint32_t>(view.x) + dst_x;
    if (from_x % per_unit != 0u || to_x % per_unit != 0u || src.w % per_unit != 0u) {
        return LHAL_IF_V2_UNSUPPORTED;
    }
    const size_t unit_bytes = view.format->bytes_per_unit;
    const size_t row_bytes  = src.w / per_unit * unit_bytes;
    const auto row          = [&view](uint32_t y) noexcept {
        return static_cast<uint8_t*>(view.data) +
               static_cast<ptrdiff_t>(static_cast<int64_t>(view.y + y) * view.stride_bytes);
    };
    // Moving down starts at the last row, so no row is overwritten before it is read.
    const bool bottom_first = dst_y > src.y;
    const bool same_row     = dst_y == src.y;  // otherwise the rows of one step never overlap
    for (uint32_t i = 0u; i < src.h; ++i) {
        const uint32_t y    = bottom_first ? src.h - 1u - i : i;
        uint8_t* to         = row(dst_y + y) + to_x / per_unit * unit_bytes;
        const uint8_t* from = row(src.y + y) + from_x / per_unit * unit_bytes;
        if (same_row) {
            copy_rect_detail::moveBytes(to, from, row_bytes);
        } else {
            std::memcpy(to, from, row_bytes);
        }
    }
    return LHAL_IF_V2_OK;
}

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_COPY_RECT_HPP_
