// SPDX-License-Identifier: MIT
//
// Platform-independent 2D pixel buffer blitters implementing the C-ABI contract
// in <lhal_if/v2/image/blitter.h>:
// - `CpuBlitter`: zero-allocation, cache-agnostic CPU blit & fill with a
//   3-tier conversion pipeline (same-format memcpy -> sibling-endian SWAR
//   byte-swap -> 64-px stack-chunked RGBA8888 bridge).
// - `FallbackBlitter`: explicit composite blitter that tries `primary` first
//   and falls back to `fallback` ONLY on pre-submission `LHAL_IF_V2_UNSUPPORTED`,
//   with an optional post-fallback cache-sync hook for DMA-visible destinations.
#ifndef LHAL_V2_HAL_DISPLAY_BLITTER_HPP_
#define LHAL_V2_HAL_DISPLAY_BLITTER_HPP_

#include "../../../../lhal_if/v2/image/blitter.hpp"
#include "detail.hpp"
#include "fill_pixels.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

using lhal_if::v2::BlitterHandle;

namespace blitter_detail {

inline constexpr uint32_t kAllBlitterFlags =
    LHAL_IF_V2_BLITTER_FLAG_ROT_MASK | LHAL_IF_V2_BLITTER_FLAG_MIRROR_X | LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y;

template <typename ViewT>
inline bool isViewValid(const ViewT* v) noexcept
{
    if (v == nullptr || v->data == nullptr || v->format == nullptr || v->stride_bytes == 0) {
        return false;
    }
    if (!detail::isFormatConsistent(v->format)) {
        return false;
    }
    if (v->width == 0u || v->height == 0u) {
        return true;
    }
    const uint32_t end_x = static_cast<uint32_t>(v->x) + static_cast<uint32_t>(v->width);
    if (end_x > 65535u) {
        return false;
    }
    const uint32_t min_row = lhal_if_v2_pixel_row_bytes(v->format, static_cast<uint16_t>(end_x));
    return min_row != 0u && detail::absStride(v->stride_bytes) >= min_row;
}

inline uint8_t* rowPtr(const lhal_if_v2_image_view_t& v, uint16_t local_y) noexcept
{
    const int64_t row_off = static_cast<int64_t>(static_cast<int32_t>(v.y) + static_cast<int32_t>(local_y)) *
                            static_cast<int64_t>(v.stride_bytes);
    const size_t x_off = static_cast<size_t>(v.x) * static_cast<size_t>(v.format->bytes_per_pixel);
    return static_cast<uint8_t*>(v.data) + static_cast<ptrdiff_t>(row_off) + x_off;
}

inline const uint8_t* rowPtr(const lhal_if_v2_image_const_view_t& v, uint16_t local_y) noexcept
{
    const int64_t row_off = static_cast<int64_t>(static_cast<int32_t>(v.y) + static_cast<int32_t>(local_y)) *
                            static_cast<int64_t>(v.stride_bytes);
    const size_t x_off = static_cast<size_t>(v.x) * static_cast<size_t>(v.format->bytes_per_pixel);
    return static_cast<const uint8_t*>(v.data) + static_cast<ptrdiff_t>(row_off) + x_off;
}

inline void swap16Row(uint8_t* dst, const uint8_t* src, uint16_t count) noexcept
{
    size_t i       = 0u;
    const size_t n = count;
    // Process 2 pixels (4 bytes) at a time via memcpy (strict-aliasing safe).
    const size_t n2 = n >> 1;
    for (size_t k = 0u; k < n2; ++k) {
        uint32_t v = 0u;
        std::memcpy(&v, src + k * 4u, sizeof(v));
        v = ((v & 0x00FF00FFu) << 8) | ((v & 0xFF00FF00u) >> 8);
        std::memcpy(dst + k * 4u, &v, sizeof(v));
    }
    i = n2 << 1;
    for (; i < n; ++i) {
        const uint8_t b0 = src[i * 2u];
        const uint8_t b1 = src[i * 2u + 1u];
        dst[i * 2u]      = b1;
        dst[i * 2u + 1u] = b0;
    }
}

inline bool isSupportedConvertFormat(uint32_t id) noexcept
{
    switch (id) {
        case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB332:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
        case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
        case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
            return true;
        default:
            return false;
    }
}

inline void toRgba8888(uint8_t* dst, const uint8_t* src, uint32_t src_id, size_t count) noexcept
{
    switch (src_id) {
        case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
            std::memcpy(dst, src, count * 4u);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 4u + 0u] = src[i * 4u + 2u];
                dst[i * 4u + 1u] = src[i * 4u + 1u];
                dst[i * 4u + 2u] = src[i * 4u + 0u];
                dst[i * 4u + 3u] = src[i * 4u + 3u];
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 4u + 0u] = src[i * 3u + 0u];
                dst[i * 4u + 1u] = src[i * 3u + 1u];
                dst[i * 4u + 2u] = src[i * 3u + 2u];
                dst[i * 4u + 3u] = 255u;
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 4u + 0u] = src[i * 3u + 2u];
                dst[i * 4u + 1u] = src[i * 3u + 1u];
                dst[i * 4u + 2u] = src[i * 3u + 0u];
                dst[i * 4u + 3u] = 255u;
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE: {
            const bool be = (src_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE);
            for (size_t i = 0u; i < count; ++i) {
                const uint16_t p =
                    be ? static_cast<uint16_t>((static_cast<uint16_t>(src[i * 2u]) << 8) | src[i * 2u + 1u])
                       : static_cast<uint16_t>(src[i * 2u] | (static_cast<uint16_t>(src[i * 2u + 1u]) << 8));
                const uint8_t r5 = static_cast<uint8_t>((p >> 11) & 0x1Fu);
                const uint8_t g6 = static_cast<uint8_t>((p >> 5) & 0x3Fu);
                const uint8_t b5 = static_cast<uint8_t>(p & 0x1Fu);
                dst[i * 4u + 0u] = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
                dst[i * 4u + 1u] = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
                dst[i * 4u + 2u] = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
                dst[i * 4u + 3u] = 255u;
            }
            break;
        }
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB332:
            for (size_t i = 0u; i < count; ++i) {
                const uint8_t p  = src[i];
                const uint8_t r3 = static_cast<uint8_t>((p >> 5) & 0x07u);
                const uint8_t g3 = static_cast<uint8_t>((p >> 2) & 0x07u);
                const uint8_t b2 = static_cast<uint8_t>(p & 0x03u);
                dst[i * 4u + 0u] = static_cast<uint8_t>((r3 << 5) | (r3 << 2) | (r3 >> 1));
                dst[i * 4u + 1u] = static_cast<uint8_t>((g3 << 5) | (g3 << 2) | (g3 >> 1));
                dst[i * 4u + 2u] = static_cast<uint8_t>((b2 << 6) | (b2 << 4) | (b2 << 2) | b2);
                dst[i * 4u + 3u] = 255u;
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
            for (size_t i = 0u; i < count; ++i) {
                const uint8_t g  = src[i];
                dst[i * 4u + 0u] = g;
                dst[i * 4u + 1u] = g;
                dst[i * 4u + 2u] = g;
                dst[i * 4u + 3u] = 255u;
            }
            break;
        default:
            break;
    }
}

inline void fromRgba8888(uint8_t* dst, const uint8_t* src, uint32_t dst_id, size_t count) noexcept
{
    switch (dst_id) {
        case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
            std::memcpy(dst, src, count * 4u);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 4u + 0u] = src[i * 4u + 2u];
                dst[i * 4u + 1u] = src[i * 4u + 1u];
                dst[i * 4u + 2u] = src[i * 4u + 0u];
                dst[i * 4u + 3u] = src[i * 4u + 3u];
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 3u + 0u] = src[i * 4u + 0u];
                dst[i * 3u + 1u] = src[i * 4u + 1u];
                dst[i * 3u + 2u] = src[i * 4u + 2u];
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
            for (size_t i = 0u; i < count; ++i) {
                dst[i * 3u + 0u] = src[i * 4u + 2u];
                dst[i * 3u + 1u] = src[i * 4u + 1u];
                dst[i * 3u + 2u] = src[i * 4u + 0u];
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE: {
            const bool be = (dst_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE);
            for (size_t i = 0u; i < count; ++i) {
                const uint16_t p = static_cast<uint16_t>(((static_cast<uint16_t>(src[i * 4u + 0u]) & 0xF8u) << 8) |
                                                         ((static_cast<uint16_t>(src[i * 4u + 1u]) & 0xFCu) << 3) |
                                                         (static_cast<uint16_t>(src[i * 4u + 2u]) >> 3));
                if (be) {
                    dst[i * 2u + 0u] = static_cast<uint8_t>(p >> 8);
                    dst[i * 2u + 1u] = static_cast<uint8_t>(p & 0xFFu);
                } else {
                    dst[i * 2u + 0u] = static_cast<uint8_t>(p & 0xFFu);
                    dst[i * 2u + 1u] = static_cast<uint8_t>(p >> 8);
                }
            }
            break;
        }
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB332:
            for (size_t i = 0u; i < count; ++i) {
                dst[i] = static_cast<uint8_t>((src[i * 4u + 0u] & 0xE0u) | ((src[i * 4u + 1u] & 0xE0u) >> 3) |
                                              (src[i * 4u + 2u] >> 6));
            }
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
            for (size_t i = 0u; i < count; ++i) {
                // BT.601 integer approximation: (77*R + 150*G + 29*B + 128) >> 8
                const uint32_t y = 77u * src[i * 4u + 0u] + 150u * src[i * 4u + 1u] + 29u * src[i * 4u + 2u] + 128u;
                dst[i]           = static_cast<uint8_t>(y >> 8);
            }
            break;
        default:
            break;
    }
}

}  // namespace blitter_detail

/// Stateless, zero-allocation CPU 2D blitter (cache-agnostic).
class CpuBlitter {
public:
    CpuBlitter() noexcept : _token{detail::nextToken()}
    {
    }

    BlitterHandle handle() noexcept
    {
        return BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, _token}};
    }

private:
    static bool validToken(void* ctx, uint64_t token) noexcept
    {
        if (ctx == nullptr || token == 0u) {
            return false;
        }
        return static_cast<const CpuBlitter*>(ctx)->_token == token;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_blitter_info_t* out_info) noexcept
    {
        if (!validToken(ctx, token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        out_info->caps =
            LHAL_IF_V2_BLITTER_CAP_CONVERT | LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP | LHAL_IF_V2_BLITTER_CAP_FILL;
        out_info->dst_addr_align = 1u;
        out_info->dst_size_align = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                      const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        if (!validToken(ctx, token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if ((flags & ~blitter_detail::kAllBlitterFlags) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!blitter_detail::isViewValid(dst) || !blitter_detail::isViewValid(src)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool dst_empty = (dst->width == 0u || dst->height == 0u);
        const bool src_empty = (src->width == 0u || src->height == 0u);
        if (dst_empty && src_empty) {
            return LHAL_IF_V2_OK;
        }
        if (dst_empty != src_empty) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (flags != LHAL_IF_V2_BLITTER_FLAG_NONE) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (dst->width != src->width || dst->height != src->height) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        // Byte-multiple pixel formats only in v2.0 CPU blitter (sub-byte packing
        // is unsupported unless byte-aligned same-format copy).
        const bool same_fmt = (lhal_if_v2_pixel_format_equals(dst->format, src->format) != 0);
        if (dst->format->bits_per_pixel < 8u || src->format->bits_per_pixel < 8u) {
            if (!same_fmt) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            const uint8_t ppu = dst->format->pixels_per_unit;
            if ((dst->x % ppu) != 0u || (src->x % ppu) != 0u || (dst->width % ppu) != 0u) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            const size_t row_bytes = lhal_if_v2_pixel_row_bytes(dst->format, dst->width);
            const size_t dst_x_off = static_cast<size_t>(dst->x / ppu) * dst->format->bytes_per_unit;
            const size_t src_x_off = static_cast<size_t>(src->x / ppu) * src->format->bytes_per_unit;
            for (uint16_t y = 0u; y < dst->height; ++y) {
                uint8_t* d = static_cast<uint8_t*>(dst->data) +
                             static_cast<intptr_t>(static_cast<int32_t>(dst->y) + y) * dst->stride_bytes + dst_x_off;
                const uint8_t* s = static_cast<const uint8_t*>(src->data) +
                                   static_cast<intptr_t>(static_cast<int32_t>(src->y) + y) * src->stride_bytes +
                                   src_x_off;
                std::memcpy(d, s, row_bytes);
            }
            return LHAL_IF_V2_OK;
        }

        // Tier 1: Same-format direct copy.
        if (same_fmt) {
            const size_t row_bytes = static_cast<size_t>(dst->width) * dst->format->bytes_per_pixel;
            for (uint16_t y = 0u; y < dst->height; ++y) {
                std::memcpy(blitter_detail::rowPtr(*dst, y), blitter_detail::rowPtr(*src, y), row_bytes);
            }
            return LHAL_IF_V2_OK;
        }

        // Tier 2: Direct sibling-endian 16-bit byte swap (RGB565_LE <-> RGB565_BE).
        const uint32_t sid = src->format->format_id;
        const uint32_t did = dst->format->format_id;
        if (sid != LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM && src->format->sibling_endian_id == did &&
            src->format->bytes_per_pixel == 2u && dst->format->bytes_per_pixel == 2u) {
            for (uint16_t y = 0u; y < dst->height; ++y) {
                blitter_detail::swap16Row(blitter_detail::rowPtr(*dst, y), blitter_detail::rowPtr(*src, y), dst->width);
            }
            return LHAL_IF_V2_OK;
        }

        // Tier 3: Stack-chunked RGBA8888 bridge (64 px * 4 B = 256 B on stack, zero heap).
        if (!blitter_detail::isSupportedConvertFormat(sid) || !blitter_detail::isSupportedConvertFormat(did)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        constexpr size_t kChunkPx = 64u;
        uint8_t rgba_chunk[kChunkPx * 4u];
        const size_t src_bpp = src->format->bytes_per_pixel;
        const size_t dst_bpp = dst->format->bytes_per_pixel;
        for (uint16_t y = 0u; y < dst->height; ++y) {
            const uint8_t* s = blitter_detail::rowPtr(*src, y);
            uint8_t* d       = blitter_detail::rowPtr(*dst, y);
            size_t rem       = dst->width;
            while (rem != 0u) {
                const size_t n = (rem < kChunkPx) ? rem : kChunkPx;
                blitter_detail::toRgba8888(rgba_chunk, s, sid, n);
                blitter_detail::fromRgba8888(d, rgba_chunk, did, n);
                s += n * src_bpp;
                d += n * dst_bpp;
                rem -= n;
            }
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        if (!validToken(ctx, token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_BLITTER_FLAG_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!blitter_detail::isViewValid(dst)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (dst->width == 0u || dst->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (dst->format->bits_per_pixel < 8u || dst->format->bytes_per_pixel > 4u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        uint8_t pixel[4];
        for (uint8_t i = 0u; i < dst->format->bytes_per_pixel; ++i) {
            pixel[i] = static_cast<uint8_t>((raw_color >> (8u * i)) & 0xFFu);
        }
        detail::fillPixelRows(blitter_detail::rowPtr(*dst, 0u), static_cast<ptrdiff_t>(dst->stride_bytes), dst->height,
                              pixel, dst->format->bytes_per_pixel, dst->width);
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal_if_v2_blitter_ops_t kOps{
        &CpuBlitter::opGetInfo,
        &CpuBlitter::opBlit,
        &CpuBlitter::opFillRect,
        nullptr,
    };

    uint64_t _token = 0u;
};

/// Explicit composite blitter: calls `primary` first, and retries on `fallback`
/// ONLY when `primary` returns `LHAL_IF_V2_UNSUPPORTED` (pre-submission, no
/// side effects). When `post_fallback_sync_cb` is supplied, it is invoked after
/// a successful fallback write (e.g. to flush CPU cache lines to PSRAM so
/// `LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE` holds uniformly).
class FallbackBlitter {
public:
    using SyncCb = lhal_if_v2_status_t (*)(void* user_ctx, const lhal_if_v2_image_view_t* dst);

    FallbackBlitter(BlitterHandle primary, BlitterHandle fallback, SyncCb post_fallback_sync_cb = nullptr,
                    void* sync_ctx = nullptr) noexcept
        : _primary{primary},
          _fallback{fallback},
          _sync_cb{post_fallback_sync_cb},
          _sync_ctx{sync_ctx},
          _token{detail::nextToken()}
    {
    }

    BlitterHandle handle() noexcept
    {
        return BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, _token}};
    }

private:
    static FallbackBlitter* selfFrom(void* ctx, uint64_t token) noexcept
    {
        if (ctx == nullptr || token == 0u) {
            return nullptr;
        }
        auto* self = static_cast<FallbackBlitter*>(ctx);
        return (self->_token == token) ? self : nullptr;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_blitter_info_t* out_info) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        lhal_if_v2_blitter_info_t p_info{0u, 1u, 1u};
        lhal_if_v2_blitter_info_t f_info{0u, 1u, 1u};
        const bool has_p = self->_primary.valid() && (self->_primary.getInfo(p_info) == LHAL_IF_V2_OK);
        const bool has_f = self->_fallback.valid() && (self->_fallback.getInfo(f_info) == LHAL_IF_V2_OK);
        if (!has_p && !has_f) {
            return LHAL_IF_V2_CLOSED;
        }
        const uint32_t non_vis_mask =
            ~(static_cast<uint32_t>(LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE) | LHAL_IF_V2_BLITTER_CAP_ASYNC);
        uint32_t caps = (p_info.caps & non_vis_mask) | (f_info.caps & non_vis_mask);
        if (self->_primary.valid() && self->_primary.extAsync() != nullptr) {
            caps |= LHAL_IF_V2_BLITTER_CAP_ASYNC;
        }
        const bool p_vis = !has_p || ((p_info.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE) != 0u);
        const bool f_vis =
            !has_f || ((f_info.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE) != 0u) || (self->_sync_cb != nullptr);
        if (p_vis && f_vis) {
            caps |= LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE;
        }
        out_info->caps           = caps;
        out_info->dst_addr_align = has_f ? f_info.dst_addr_align : p_info.dst_addr_align;
        out_info->dst_size_align = has_f ? f_info.dst_size_align : p_info.dst_size_align;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                      const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_primary.valid() && !self->_fallback.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_primary.valid()) {
            const lhal_if_v2_status_t st =
                self->_primary.raw().ops->blit(self->_primary.raw().ctx, self->_primary.raw().token, dst, src, flags);
            if (st != LHAL_IF_V2_UNSUPPORTED) {
                return st;
            }
            const lhal_if_v2_status_t wst = self->_primary.waitIdle(UINT32_MAX);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
        }
        if (!self->_fallback.valid()) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const lhal_if_v2_status_t st =
            self->_fallback.raw().ops->blit(self->_fallback.raw().ctx, self->_fallback.raw().token, dst, src, flags);
        if (st == LHAL_IF_V2_OK && self->_sync_cb != nullptr && dst != nullptr && dst->width > 0u && dst->height > 0u) {
            const lhal_if_v2_status_t sst = self->_sync_cb(self->_sync_ctx, dst);
            // dst was already modified; never report pre-submission UNSUPPORTED.
            return (sst == LHAL_IF_V2_UNSUPPORTED) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR) : sst;
        }
        return st;
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_primary.valid() && !self->_fallback.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_primary.valid()) {
            if (self->_primary.raw().ops->fill_rect != nullptr) {
                const lhal_if_v2_status_t st = self->_primary.raw().ops->fill_rect(
                    self->_primary.raw().ctx, self->_primary.raw().token, dst, raw_color, flags);
                if (st != LHAL_IF_V2_UNSUPPORTED) {
                    return st;
                }
            }
            const lhal_if_v2_status_t wst = self->_primary.waitIdle(UINT32_MAX);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
        }
        if (!self->_fallback.valid() || self->_fallback.raw().ops->fill_rect == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const lhal_if_v2_status_t st = self->_fallback.raw().ops->fill_rect(
            self->_fallback.raw().ctx, self->_fallback.raw().token, dst, raw_color, flags);
        if (st == LHAL_IF_V2_OK && self->_sync_cb != nullptr && dst != nullptr && dst->width > 0u && dst->height > 0u) {
            const lhal_if_v2_status_t sst = self->_sync_cb(self->_sync_ctx, dst);
            return (sst == LHAL_IF_V2_UNSUPPORTED) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR) : sst;
        }
        return st;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_BLITTER_EXT_ASYNC && self->_primary.valid() && self->_primary.extAsync() != nullptr) {
            return &kExtAsync;
        }
        if (ext_id == detail::kPrivateBlitterAsyncQueueExtId && self->_primary.valid() &&
            self->_primary.extAsync() != nullptr) {
            static_assert(detail::kPrivateBlitterAsyncQueueExtId >= LHAL_IF_V2_BLITTER_EXT_PRIVATE_BASE &&
                          detail::kPrivateBlitterAsyncQueueExtId <= LHAL_IF_V2_BLITTER_EXT_PRIVATE_END &&
                          detail::kPrivateBlitterAsyncQueueExtId != LHAL_IF_V2_BLITTER_EXT_ASYNC);
            return self->_primary.queryExt(ext_id);
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extSubmitBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                             const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_primary.valid() && !self->_fallback.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_primary.valid()) {
            const auto* ext = self->_primary.extAsync();
            if (ext != nullptr && ext->submit_blit != nullptr) {
                const lhal_if_v2_status_t st =
                    ext->submit_blit(self->_primary.raw().ctx, self->_primary.raw().token, dst, src, flags);
                if (st != LHAL_IF_V2_UNSUPPORTED) {
                    return st;
                }
                if (ext->wait_idle != nullptr) {
                    const lhal_if_v2_status_t wst =
                        ext->wait_idle(self->_primary.raw().ctx, self->_primary.raw().token, UINT32_MAX);
                    if (wst != LHAL_IF_V2_OK) {
                        return wst;
                    }
                }
            }
        }
        if (!self->_fallback.valid()) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const lhal_if_v2_status_t st =
            self->_fallback.raw().ops->blit(self->_fallback.raw().ctx, self->_fallback.raw().token, dst, src, flags);
        if (st == LHAL_IF_V2_OK && self->_sync_cb != nullptr && dst != nullptr && dst->width > 0u && dst->height > 0u) {
            const lhal_if_v2_status_t sst = self->_sync_cb(self->_sync_ctx, dst);
            return (sst == LHAL_IF_V2_UNSUPPORTED) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR) : sst;
        }
        return st;
    }

    static lhal_if_v2_status_t extWaitIdle(void* ctx, uint64_t token, uint32_t timeout_us) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_primary.valid()) {
            return LHAL_IF_V2_OK;
        }
        return self->_primary.waitIdle(timeout_us);
    }

    static constexpr lhal_if_v2_blitter_ext_async_t kExtAsync{
        &FallbackBlitter::extSubmitBlit,
        &FallbackBlitter::extWaitIdle,
    };

    static constexpr lhal_if_v2_blitter_ops_t kOps{
        &FallbackBlitter::opGetInfo,
        &FallbackBlitter::opBlit,
        &FallbackBlitter::opFillRect,
        &FallbackBlitter::opQueryExt,
    };

    BlitterHandle _primary{};
    BlitterHandle _fallback{};
    SyncCb _sync_cb = nullptr;
    void* _sync_ctx = nullptr;
    uint64_t _token = 0u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_BLITTER_HPP_
