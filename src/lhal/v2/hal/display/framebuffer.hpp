// SPDX-License-Identifier: MIT
//
// Zero-dependency in-memory framebuffer provider implementing the frozen
// lhal_if/v2/image/display.h C-ABI contract.
#ifndef LHAL_V2_HAL_DISPLAY_FRAMEBUFFER_HPP_
#define LHAL_V2_HAL_DISPLAY_FRAMEBUFFER_HPP_

#include "../../../../lhal_if/v2/image/display.hpp"

#include <atomic>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

/// Zero-dependency in-memory framebuffer provider.
/// Supports byte-multiple (8/16/24/32 bpp) and horizontally bit-packed
/// (1/2/4 bpp, MSB/LSB first) formats, positive/negative strides, sub-views,
/// EXT_DIRECT_FB, and optional EXT_PALETTE.
class FramebufferDisplay {
public:
    constexpr FramebufferDisplay() noexcept = default;

    /// Bind an externally owned pixel buffer.
    /// If `stride_bytes == 0`, uses packed row length for `width`.
    /// For negative `stride_bytes`, `buffer` must point to logical row 0.
    lhal_if_v2_status_t begin(void* buffer, uint16_t width, uint16_t height, lhal_if_v2_pixel_format_t format,
                              int32_t stride_bytes = 0) noexcept
    {
        if (buffer == nullptr || format == nullptr || width == 0u || height == 0u || format->pixels_per_unit == 0u ||
            format->bytes_per_unit == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_row = lhal_if_v2_pixel_row_bytes(format, width);
        if (min_row == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const int32_t resolved_stride = (stride_bytes != 0) ? stride_bytes : static_cast<int32_t>(min_row);
        if (absStride(resolved_stride) < min_row) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Only power-of-two sub-byte depths (1/2/4) or byte-multiple depths (8/16/24/32) are supported.
        const uint8_t bpp = format->bits_per_pixel;
        if (!(bpp == 1u || bpp == 2u || bpp == 4u || bpp == 8u || bpp == 16u || bpp == 24u || bpp == 32u)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!isFormatConsistent(format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        _data         = static_cast<uint8_t*>(buffer);
        _format       = format;
        _stride_bytes = resolved_stride;
        _width        = width;
        _height       = height;
        _locked       = false;
        _has_dirty    = false;
        _dirty_rect   = {0u, 0u, 0u, 0u};
        _token        = nextToken();
        return LHAL_IF_V2_OK;
    }

    bool isLocked() const noexcept
    {
        return _locked;
    }

    /// Optionally attach an externally owned palette storage buffer for EXT_PALETTE.
    lhal_if_v2_status_t attachPalette(void* palette_buf, lhal_if_v2_pixel_format_t entry_format,
                                      uint16_t capacity) noexcept
    {
        if (palette_buf == nullptr || entry_format == nullptr || capacity == 0u ||
            entry_format->bytes_per_pixel == 0u || entry_format->pixels_per_unit != 1u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        _palette_data     = static_cast<uint8_t*>(palette_buf);
        _palette_format   = entry_format;
        _palette_capacity = capacity;
        return LHAL_IF_V2_OK;
    }

    /// Invalidate active handle token.
    void end() noexcept
    {
        _token            = 0u;
        _data             = nullptr;
        _locked           = false;
        _palette_data     = nullptr;
        _palette_format   = nullptr;
        _palette_capacity = 0u;
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) {
            return lhal_if::v2::DisplayHandle{};
        }
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

    bool hasDirtyRect() const noexcept
    {
        return _has_dirty;
    }

    lhal_if_v2_image_rect_t dirtyRect() const noexcept
    {
        return _dirty_rect;
    }

    void clearDirtyRect() noexcept
    {
        _has_dirty  = false;
        _dirty_rect = {0u, 0u, 0u, 0u};
    }

private:
    static uint32_t absStride(int32_t s) noexcept
    {
        return (s < 0) ? static_cast<uint32_t>(-static_cast<int64_t>(s)) : static_cast<uint32_t>(s);
    }

    static bool isFormatConsistent(lhal_if_v2_pixel_format_t format) noexcept
    {
        if (format == nullptr) {
            return false;
        }
        const uint8_t bpp = format->bits_per_pixel;
        if (bpp >= 8u) {
            return format->pixels_per_unit == 1u && format->bytes_per_unit == format->bytes_per_pixel &&
                   static_cast<uint32_t>(format->bytes_per_pixel) * 8u == static_cast<uint32_t>(bpp);
        }
        if (bpp == 0u || (8u % bpp) != 0u) {
            return false;
        }
        return format->bytes_per_unit == 1u && format->pixels_per_unit == static_cast<uint8_t>(8u / bpp);
    }

    static uint64_t nextToken() noexcept
    {
        static std::atomic<uint32_t> counter{1u};
        uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
        if (v == 0u) {
            v = counter.fetch_add(1u, std::memory_order_relaxed);
        }
        return static_cast<uint64_t>(v);
    }

    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _data != nullptr;
    }

    static bool checkBounds(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t lim_w, uint16_t lim_h) noexcept
    {
        return (static_cast<uint32_t>(x) + static_cast<uint32_t>(w) <= static_cast<uint32_t>(lim_w)) &&
               (static_cast<uint32_t>(y) + static_cast<uint32_t>(h) <= static_cast<uint32_t>(lim_h));
    }

    static uint8_t readSubBytePixel(const uint8_t* row, uint16_t px, uint8_t bpp, uint8_t bit_order) noexcept
    {
        const uint8_t per_byte = static_cast<uint8_t>(8u / bpp);
        const uint8_t byte_val = row[px / per_byte];
        const uint8_t slot     = static_cast<uint8_t>(px % per_byte);
        const uint8_t shift    = (bit_order == LHAL_IF_V2_BIT_ORDER_MSB_FIRST)
                                     ? static_cast<uint8_t>(8u - bpp - slot * bpp)
                                     : static_cast<uint8_t>(slot * bpp);
        const uint8_t mask     = static_cast<uint8_t>((1u << bpp) - 1u);
        return static_cast<uint8_t>((byte_val >> shift) & mask);
    }

    static void writeSubBytePixel(uint8_t* row, uint16_t px, uint8_t val, uint8_t bpp, uint8_t bit_order) noexcept
    {
        const uint8_t per_byte = static_cast<uint8_t>(8u / bpp);
        uint8_t& cell          = row[px / per_byte];
        const uint8_t slot     = static_cast<uint8_t>(px % per_byte);
        const uint8_t shift    = (bit_order == LHAL_IF_V2_BIT_ORDER_MSB_FIRST)
                                     ? static_cast<uint8_t>(8u - bpp - slot * bpp)
                                     : static_cast<uint8_t>(slot * bpp);
        const uint8_t mask     = static_cast<uint8_t>(((1u << bpp) - 1u) << shift);
        cell                   = static_cast<uint8_t>((cell & ~mask) | ((val << shift) & mask));
    }

    static void copyRow(uint8_t* dst_row, uint16_t dst_x, const uint8_t* src_row, uint16_t src_x, uint16_t w,
                        lhal_if_v2_pixel_format_t fmt) noexcept
    {
        const uint8_t bpp = fmt->bits_per_pixel;
        if (bpp >= 8u) {
            const size_t bpx = fmt->bytes_per_pixel;
            std::memcpy(dst_row + static_cast<size_t>(dst_x) * bpx, src_row + static_cast<size_t>(src_x) * bpx,
                        static_cast<size_t>(w) * bpx);
            return;
        }
        const uint8_t order = fmt->bit_order;
        for (uint16_t i = 0u; i < w; ++i) {
            const uint8_t px = readSubBytePixel(src_row, static_cast<uint16_t>(src_x + i), bpp, order);
            writeSubBytePixel(dst_row, static_cast<uint16_t>(dst_x + i), px, bpp, order);
        }
    }

    void accumulateDirty(const lhal_if_v2_image_rect_t* rect) noexcept
    {
        if (rect == nullptr) {
            _has_dirty  = true;
            _dirty_rect = {0u, 0u, _width, _height};
            return;
        }
        if (rect->w == 0u || rect->h == 0u) {
            return;
        }
        if (!_has_dirty) {
            _has_dirty  = true;
            _dirty_rect = *rect;
            return;
        }
        const uint16_t x0 = (_dirty_rect.x < rect->x) ? _dirty_rect.x : rect->x;
        const uint16_t y0 = (_dirty_rect.y < rect->y) ? _dirty_rect.y : rect->y;
        const uint32_t ax = static_cast<uint32_t>(_dirty_rect.x) + _dirty_rect.w;
        const uint32_t bx = static_cast<uint32_t>(rect->x) + rect->w;
        const uint32_t ay = static_cast<uint32_t>(_dirty_rect.y) + _dirty_rect.h;
        const uint32_t by = static_cast<uint32_t>(rect->y) + rect->h;
        const uint32_t x1 = (ax > bx) ? ax : bx;
        const uint32_t y1 = (ay > by) ? ay : by;
        _dirty_rect       = {x0, y0, static_cast<uint16_t>(x1 - x0), static_cast<uint16_t>(y1 - y0)};
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out_info) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint32_t caps = LHAL_IF_V2_DISPLAY_CAP_READ | LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB;
        if (self->_palette_data != nullptr) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_PALETTE;
        }
        out_info->width         = self->_width;
        out_info->height        = self->_height;
        out_info->native_format = self->_format;
        out_info->caps          = caps;
        out_info->align_x       = 1u;
        out_info->align_y       = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_locked) {
            return LHAL_IF_V2_BUSY;
        }
        if (src == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((flags & LHAL_IF_V2_DISPLAY_FLAG_ASYNC) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (src->width == 0u || src->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(src->format, self->_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!checkBounds(dst_x, dst_y, src->width, src->height, self->_width, self->_height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t req_end = static_cast<uint32_t>(src->x) + static_cast<uint32_t>(src->width);
        if (req_end > 65535u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_src_stride = lhal_if_v2_pixel_row_bytes(src->format, static_cast<uint16_t>(req_end));
        if (absStride(src->stride_bytes) < min_src_stride) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const auto* src_base = static_cast<const uint8_t*>(src->data);
        for (uint16_t row = 0u; row < src->height; ++row) {
            uint8_t* dst_row =
                self->_data + static_cast<intptr_t>(dst_y + row) * static_cast<intptr_t>(self->_stride_bytes);
            const uint8_t* src_row =
                src_base + static_cast<intptr_t>(src->y + row) * static_cast<intptr_t>(src->stride_bytes);
            copyRow(dst_row, dst_x, src_row, src->x, src->width, self->_format);
        }
        const lhal_if_v2_image_rect_t dirty = {dst_x, dst_y, src->width, src->height};
        self->accumulateDirty(&dirty);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t src_x, uint16_t src_y,
                                          const lhal_if_v2_image_view_t* dst) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_locked) {
            return LHAL_IF_V2_BUSY;
        }
        if (dst == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (dst->width == 0u || dst->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (dst->data == nullptr || dst->format == nullptr || dst->stride_bytes == 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(dst->format, self->_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!checkBounds(src_x, src_y, dst->width, dst->height, self->_width, self->_height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t req_end = static_cast<uint32_t>(dst->x) + static_cast<uint32_t>(dst->width);
        if (req_end > 65535u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_dst_stride = lhal_if_v2_pixel_row_bytes(dst->format, static_cast<uint16_t>(req_end));
        if (absStride(dst->stride_bytes) < min_dst_stride) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        auto* dst_base = static_cast<uint8_t*>(dst->data);
        for (uint16_t row = 0u; row < dst->height; ++row) {
            const uint8_t* src_row =
                self->_data + static_cast<intptr_t>(src_y + row) * static_cast<intptr_t>(self->_stride_bytes);
            uint8_t* dst_row =
                dst_base + static_cast<intptr_t>(dst->y + row) * static_cast<intptr_t>(dst->stride_bytes);
            copyRow(dst_row, dst->x, src_row, src_x, dst->width, self->_format);
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_locked) {
            return LHAL_IF_V2_BUSY;
        }
        if (rect == nullptr || flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (!checkBounds(rect->x, rect->y, rect->w, rect->h, self->_width, self->_height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const uint8_t bpp  = self->_format->bits_per_pixel;
        const uint8_t c[4] = {static_cast<uint8_t>(raw_color & 0xFFu), static_cast<uint8_t>((raw_color >> 8) & 0xFFu),
                              static_cast<uint8_t>((raw_color >> 16) & 0xFFu),
                              static_cast<uint8_t>((raw_color >> 24) & 0xFFu)};

        for (uint16_t row = 0u; row < rect->h; ++row) {
            uint8_t* dst_row =
                self->_data + static_cast<intptr_t>(rect->y + row) * static_cast<intptr_t>(self->_stride_bytes);
            if (bpp == 8u) {
                std::memset(dst_row + rect->x, c[0], rect->w);
            } else if (bpp == 16u) {
                uint8_t* p    = dst_row + static_cast<size_t>(rect->x) * 2u;
                uint16_t px16 = 0u;
                std::memcpy(&px16, c, 2u);
                const uint32_t pair32 = static_cast<uint32_t>(px16) | (static_cast<uint32_t>(px16) << 16);
                size_t i              = 0u;
                for (; i + 1u < static_cast<size_t>(rect->w); i += 2u) {
                    std::memcpy(p + i * 2u, &pair32, 4u);
                }
                if (i < static_cast<size_t>(rect->w)) {
                    std::memcpy(p + i * 2u, &px16, 2u);
                }
            } else if (bpp == 24u) {
                uint8_t* p = dst_row + static_cast<size_t>(rect->x) * 3u;
                for (uint16_t i = 0u; i < rect->w; ++i) {
                    p[0] = c[0];
                    p[1] = c[1];
                    p[2] = c[2];
                    p += 3u;
                }
            } else if (bpp == 32u) {
                uint8_t* p    = dst_row + static_cast<size_t>(rect->x) * 4u;
                uint32_t px32 = 0u;
                std::memcpy(&px32, c, 4u);
                for (uint16_t i = 0u; i < rect->w; ++i) {
                    std::memcpy(p, &px32, 4u);
                    p += 4u;
                }
            } else {
                const uint8_t order = self->_format->bit_order;
                const uint8_t val   = static_cast<uint8_t>(raw_color & ((1u << bpp) - 1u));
                for (uint16_t i = 0u; i < rect->w; ++i) {
                    writeSubBytePixel(dst_row, static_cast<uint16_t>(rect->x + i), val, bpp, order);
                }
            }
        }
        self->accumulateDirty(rect);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                       uint32_t timeout_us, uint32_t flags) noexcept
    {
        (void)rect;
        (void)timeout_us;
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_locked) {
            return LHAL_IF_V2_BUSY;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB) {
            return &kExtDirectFb;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_PALETTE && self->_palette_data != nullptr) {
            return &kExtPalette;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extLockFb(void* ctx, uint64_t token, lhal_if_v2_image_view_t* out_view,
                                         uint32_t timeout_us) noexcept
    {
        (void)timeout_us;
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_view == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_locked) {
            return LHAL_IF_V2_BUSY;
        }
        self->_locked          = true;
        out_view->data         = self->_data;
        out_view->format       = self->_format;
        out_view->stride_bytes = self->_stride_bytes;
        out_view->width        = self->_width;
        out_view->height       = self->_height;
        out_view->x            = 0u;
        out_view->y            = 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extUnlockFb(void* ctx, uint64_t token,
                                           const lhal_if_v2_image_rect_t* dirty_rect) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_locked) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (dirty_rect != nullptr && dirty_rect->w > 0u && dirty_rect->h > 0u &&
            !checkBounds(dirty_rect->x, dirty_rect->y, dirty_rect->w, dirty_rect->h, self->_width, self->_height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        self->_locked = false;
        self->accumulateDirty(dirty_rect);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetPalette(void* ctx, uint64_t token, uint16_t start_index,
                                             const lhal_if_v2_palette_view_t* palette) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_palette_data == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (palette == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (palette->count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (palette->data == nullptr || palette->format == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(palette->format, self->_palette_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (static_cast<uint32_t>(start_index) + palette->count > self->_palette_capacity) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t entry_bytes = self->_palette_format->bytes_per_pixel;
        std::memcpy(self->_palette_data + static_cast<size_t>(start_index) * entry_bytes, palette->data,
                    static_cast<size_t>(palette->count) * entry_bytes);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetPalette(void* ctx, uint64_t token, uint16_t start_index,
                                             lhal_if_v2_palette_mut_view_t* out_palette) noexcept
    {
        auto* self = static_cast<FramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_palette_data == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (out_palette == nullptr || out_palette->data == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (out_palette->format != nullptr &&
            !lhal_if_v2_pixel_format_equals(out_palette->format, self->_palette_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (start_index > self->_palette_capacity) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint16_t avail     = static_cast<uint16_t>(self->_palette_capacity - start_index);
        const uint16_t n         = (out_palette->capacity < avail) ? out_palette->capacity : avail;
        const size_t entry_bytes = self->_palette_format->bytes_per_pixel;
        if (n > 0u) {
            std::memcpy(out_palette->data, self->_palette_data + static_cast<size_t>(start_index) * entry_bytes,
                        static_cast<size_t>(n) * entry_bytes);
        }
        out_palette->format = self->_palette_format;
        out_palette->count  = n;
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &FramebufferDisplay::opGetInfo,  &FramebufferDisplay::opWriteRect, &FramebufferDisplay::opReadRect,
        &FramebufferDisplay::opFillRect, &FramebufferDisplay::opFlush,     &FramebufferDisplay::opQueryExt,
    };

    static constexpr lhal_if_v2_display_ext_direct_fb_t kExtDirectFb = {
        &FramebufferDisplay::extLockFb,
        &FramebufferDisplay::extUnlockFb,
    };

    static constexpr lhal_if_v2_display_ext_palette_t kExtPalette = {
        &FramebufferDisplay::extSetPalette,
        &FramebufferDisplay::extGetPalette,
    };

    uint8_t* _data                            = nullptr;
    lhal_if_v2_pixel_format_t _format         = nullptr;
    int32_t _stride_bytes                     = 0;
    uint16_t _width                           = 0u;
    uint16_t _height                          = 0u;
    uint64_t _token                           = 0u;
    bool _locked                              = false;
    bool _has_dirty                           = false;
    lhal_if_v2_image_rect_t _dirty_rect       = {0u, 0u, 0u, 0u};
    uint8_t* _palette_data                    = nullptr;
    lhal_if_v2_pixel_format_t _palette_format = nullptr;
    uint16_t _palette_capacity                = 0u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_FRAMEBUFFER_HPP_
