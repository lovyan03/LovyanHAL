// SPDX-License-Identifier: MIT
//
// Platform-independent 2D pixel buffer blitters implementing the C-ABI contract
// in <lhal_if/v2/image/blitter.h>:
// - `CpuBlitter`: zero-allocation, cache-agnostic CPU blit & fill. Conversion
//   paths are chosen by `resolveConverter()` in pixel_convert.hpp. 90-degree
//   rotations and mirrors work for 8 to 32 bpp source formats, without scaling.
// - `FallbackBlitter`: explicit composite blitter that tries `primary` first
//   and falls back to `fallback` ONLY on pre-submission `LHAL_IF_V2_UNSUPPORTED`,
//   with an optional post-fallback cache-sync hook for DMA-visible destinations.
#ifndef LHAL_V2_HAL_DISPLAY_BLITTER_HPP_
#define LHAL_V2_HAL_DISPLAY_BLITTER_HPP_

#include "../../../../lhal_if/v2/image/blitter.hpp"
#include "detail.hpp"
#include "fill_pixels.hpp"
#include "pixel_compose.hpp"
#include "pixel_convert.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

using lhal_if::v2::BlitterHandle;

namespace blitter_detail {

inline constexpr uint32_t kAllBlitterFlags = LHAL_IF_V2_BLITTER_FLAG_ROT_MASK | LHAL_IF_V2_BLITTER_FLAG_MIRROR_X |
                                             LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y | LHAL_IF_V2_BLITTER_FLAG_FAST;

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

// Copies `count` pixels of `Bpp` bytes, moving `step` bytes through the source per pixel.
using GatherFn = void (*)(uint8_t* dst, const uint8_t* src, ptrdiff_t step, uint32_t count);

template <uint8_t Bpp>
inline void gatherPixels(uint8_t* dst, const uint8_t* src, ptrdiff_t step, uint32_t count) noexcept
{
    // Index from the first pixel: stepping `src` past the last one would leave the image.
    for (uint32_t n = 0u; n < count; ++n, dst += Bpp) {
        const uint8_t* s = src + static_cast<ptrdiff_t>(n) * step;
        for (uint8_t i = 0u; i < Bpp; ++i) {
            dst[i] = s[i];
        }
    }
}

// Not one template: GCC drops may_alias from template arguments.
inline void gather16(uint8_t* dst, const uint8_t* src, ptrdiff_t step, uint32_t count) noexcept
{
    using pixel_convert_detail::AliasedU16;
    const uintptr_t bits =
        reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src) | static_cast<uintptr_t>(step);
    if ((bits & 1u) != 0u) {
        gatherPixels<2u>(dst, src, step, count);
        return;
    }
    AliasedU16* d = reinterpret_cast<AliasedU16*>(dst);
    for (uint32_t n = 0u; n < count; ++n) {
        d[n] = *reinterpret_cast<const AliasedU16*>(src + static_cast<ptrdiff_t>(n) * step);
    }
}

inline void gather32(uint8_t* dst, const uint8_t* src, ptrdiff_t step, uint32_t count) noexcept
{
    using pixel_convert_detail::AliasedU32;
    const uintptr_t bits =
        reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src) | static_cast<uintptr_t>(step);
    if ((bits & 3u) != 0u) {
        gatherPixels<4u>(dst, src, step, count);
        return;
    }
    AliasedU32* d = reinterpret_cast<AliasedU32*>(dst);
    for (uint32_t n = 0u; n < count; ++n) {
        d[n] = *reinterpret_cast<const AliasedU32*>(src + static_cast<ptrdiff_t>(n) * step);
    }
}

inline GatherFn selectGather(uint8_t bytes_per_pixel) noexcept
{
    switch (bytes_per_pixel) {
        case 1u:
            return &gatherPixels<1u>;
        case 2u:
            return &gather16;
        case 3u:
            return &gatherPixels<3u>;
        case 4u:
            return &gather32;
        default:
            return nullptr;
    }
}

// Where the source pixel of destination pixel (x, y) is: origin + x * step_x + y * step_y.
struct SourceWalk {
    const uint8_t* origin;
    ptrdiff_t step_x;
    ptrdiff_t step_y;
};

// `src` must not be empty. Rotation comes first, then the mirrors along the destination axes.
inline SourceWalk makeSourceWalk(const lhal_if_v2_image_const_view_t& src, uint32_t flags) noexcept
{
    const uint32_t rot   = flags & LHAL_IF_V2_BLITTER_FLAG_ROT_MASK;
    const bool transpose = (rot & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;
    // Whether the source is read backwards as the destination x / y grows.
    const bool back_x = (rot == LHAL_IF_V2_BLITTER_FLAG_ROT_90 || rot == LHAL_IF_V2_BLITTER_FLAG_ROT_180) !=
                        ((flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_X) != 0u);
    const bool back_y =
        ((rot & LHAL_IF_V2_BLITTER_FLAG_ROT_180) != 0u) != ((flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y) != 0u);
    const bool back_col    = transpose ? back_y : back_x;
    const bool back_row    = transpose ? back_x : back_y;
    const ptrdiff_t bpp    = src.format->bytes_per_pixel;
    const ptrdiff_t stride = src.stride_bytes;
    const ptrdiff_t col    = back_col ? -bpp : bpp;
    const ptrdiff_t row    = back_row ? -stride : stride;
    const uint8_t* origin  = rowPtr(src, back_row ? static_cast<uint16_t>(src.height - 1u) : uint16_t{0u}) +
                            (back_col ? static_cast<ptrdiff_t>(src.width - 1u) * bpp : 0);
    return transpose ? SourceWalk{origin, row, col} : SourceWalk{origin, col, row};
}

// Calls `run(dst_pixels, first_source_pixel, count)` for every row piece of every block.
template <typename RunFn>
inline void forEachRun(const lhal_if_v2_image_view_t& dst, const SourceWalk& walk, uint32_t block_w, uint32_t block_h,
                       RunFn&& run) noexcept
{
    const uint32_t width  = dst.width;
    const uint32_t height = dst.height;
    const uint8_t bpp     = dst.format->bytes_per_pixel;
    for (uint32_t y0 = 0u; y0 < height; y0 += block_h) {
        const uint32_t y_end = (height - y0 < block_h) ? height : y0 + block_h;
        for (uint32_t x0 = 0u; x0 < width; x0 += block_w) {
            const uint32_t n        = (width - x0 < block_w) ? width - x0 : block_w;
            const uint8_t* s_column = walk.origin + static_cast<ptrdiff_t>(x0) * walk.step_x;
            for (uint32_t y = y0; y < y_end; ++y) {
                run(rowPtr(dst, static_cast<uint16_t>(y)) + x0 * bpp,
                    s_column + static_cast<ptrdiff_t>(y) * walk.step_y, n);
            }
        }
    }
}

// Checks shared by blit() and compose(). When `*done` is set, the call ends with the
// returned status: the views are invalid, or both are empty.
inline lhal_if_v2_status_t checkViews(const lhal_if_v2_image_view_t* dst, const lhal_if_v2_image_const_view_t* src,
                                      bool* done) noexcept
{
    *done = true;
    if (!isViewValid(dst) || !isViewValid(src)) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    const bool dst_empty = (dst->width == 0u || dst->height == 0u);
    const bool src_empty = (src->width == 0u || src->height == 0u);
    if (dst_empty != src_empty) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    *done = dst_empty;
    return LHAL_IF_V2_OK;
}

inline bool needsScaling(const lhal_if_v2_image_view_t& dst, const lhal_if_v2_image_const_view_t& src,
                         uint32_t flags) noexcept
{
    const bool transpose = (flags & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;
    return dst.width != (transpose ? src.height : src.width) || dst.height != (transpose ? src.width : src.height);
}

inline bool isComposeParamsValid(const lhal_if_v2_compose_params_t* p) noexcept
{
    constexpr uint32_t kKnown = kAllBlitterFlags | LHAL_IF_V2_COMPOSE_FLAG_OPACITY | LHAL_IF_V2_COMPOSE_FLAG_COLOR_KEY;
    return p != nullptr && (p->flags & ~kKnown) == 0u && (p->reserved[0] | p->reserved[1] | p->reserved[2]) == 0u &&
           ((p->flags & LHAL_IF_V2_COMPOSE_FLAG_OPACITY) != 0u || p->opacity == 0u) &&
           ((p->flags & LHAL_IF_V2_COMPOSE_FLAG_COLOR_KEY) != 0u || p->color_key == 0u);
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

    /// Like `handle()`, plus `BlitterHandle::compose()`. Kept apart so that programs
    /// that never call this do not link the composition code.
    BlitterHandle handleWithCompose() noexcept
    {
        return BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOpsWithCompose, _token}};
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
        out_info->caps = LHAL_IF_V2_BLITTER_CAP_CONVERT | LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP |
                         LHAL_IF_V2_BLITTER_CAP_FILL | LHAL_IF_V2_BLITTER_CAP_TRANSFORM;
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
        bool done                    = false;
        const lhal_if_v2_status_t st = blitter_detail::checkViews(dst, src, &done);
        if (done) {
            return st;
        }
        if (blitter_detail::needsScaling(*dst, *src, flags)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const bool transpose = (flags & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;

        // Byte-multiple pixel formats only in v2.0 CPU blitter (sub-byte packing
        // is unsupported unless byte-aligned same-format copy).
        const bool same_fmt = (lhal_if_v2_pixel_format_equals(dst->format, src->format) != 0);
        if (dst->format->bits_per_pixel < 8u || src->format->bits_per_pixel < 8u) {
            if (!same_fmt || (flags & ~static_cast<uint32_t>(LHAL_IF_V2_BLITTER_FLAG_FAST)) != 0u) {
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

        const PixelConverter conv = resolveConverter(
            dst->format, src->format,
            (flags & LHAL_IF_V2_BLITTER_FLAG_FAST) != 0u ? ConvertQuality::Fast : ConvertQuality::Exact);
        if (!conv.valid()) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const uint8_t src_bpp                 = src->format->bytes_per_pixel;
        const blitter_detail::SourceWalk walk = blitter_detail::makeSourceWalk(*src, flags);
        if (walk.step_x == static_cast<ptrdiff_t>(src_bpp)) {
            for (uint16_t y = 0u; y < dst->height; ++y) {
                conv.convertRow(blitter_detail::rowPtr(*dst, y), walk.origin + y * walk.step_y, dst->width);
            }
            return LHAL_IF_V2_OK;
        }
        const blitter_detail::GatherFn gather = blitter_detail::selectGather(src_bpp);
        if (gather == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        // Reading down source columns touches one cache line per pixel, and rows
        // whose stride is a power of two compete for the same cache sets. Small
        // blocks keep those lines cached until their next column is read.
        constexpr uint32_t kBlockPx = 32u;
        const uint32_t block_w      = (transpose || !same_fmt) ? kBlockPx : dst->width;
        const uint32_t block_h      = transpose ? kBlockPx : dst->height;
        blitter_detail::forEachRun(*dst, walk, block_w, block_h,
                                   [&](uint8_t* d, const uint8_t* s, uint32_t n) noexcept {
                                       if (same_fmt) {
                                           gather(d, s, walk.step_x, n);
                                       } else {
                                           alignas(4) uint8_t gathered[kBlockPx * 4u];
                                           gather(gathered, s, walk.step_x, n);
                                           conv.convertRow(d, gathered, n);
                                       }
                                   });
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

    static lhal_if_v2_status_t extCompose(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                          const lhal_if_v2_image_const_view_t* src,
                                          const lhal_if_v2_compose_params_t* params) noexcept
    {
        if (!validToken(ctx, token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!blitter_detail::isComposeParamsValid(params)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        bool done                    = false;
        const lhal_if_v2_status_t st = blitter_detail::checkViews(dst, src, &done);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        const uint8_t src_bpp = src->format->bytes_per_pixel;
        if (src->format->bits_per_pixel < 32u && (params->color_key >> src->format->bits_per_pixel) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (done) {
            return LHAL_IF_V2_OK;
        }
        if ((params->flags & LHAL_IF_V2_BLITTER_FLAG_FAST) != 0u ||
            blitter_detail::needsScaling(*dst, *src, params->flags) || dst->format->bits_per_pixel < 8u ||
            dst->format->bytes_per_pixel > 4u || src->format->bits_per_pixel < 8u || src_bpp > 4u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        pixel_compose_detail::Composer composer;
        if (!composer.prepare(dst->format, src->format, *params)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        constexpr uint32_t kRunPx             = pixel_compose_detail::kRunPx;
        const blitter_detail::SourceWalk walk = blitter_detail::makeSourceWalk(*src, params->flags);
        const blitter_detail::GatherFn gather =
            (walk.step_x == static_cast<ptrdiff_t>(src_bpp)) ? nullptr : blitter_detail::selectGather(src_bpp);
        const bool transpose = (params->flags & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;
        blitter_detail::forEachRun(*dst, walk, kRunPx, transpose ? kRunPx : dst->height,
                                   [&](uint8_t* d, const uint8_t* s, uint32_t n) noexcept {
                                       alignas(4) uint8_t gathered[kRunPx * 4u];
                                       if (gather != nullptr) {
                                           gather(gathered, s, walk.step_x, n);
                                           s = gathered;
                                       }
                                       composer.run(d, s, n);
                                   });
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        return (validToken(ctx, token) && ext_id == LHAL_IF_V2_BLITTER_EXT_COMPOSE) ? &kExtCompose : nullptr;
    }

    static constexpr lhal_if_v2_blitter_ext_compose_t kExtCompose{&CpuBlitter::extCompose};

    static constexpr lhal_if_v2_blitter_ops_t kOpsWithCompose{
        &CpuBlitter::opGetInfo,
        &CpuBlitter::opBlit,
        &CpuBlitter::opFillRect,
        &CpuBlitter::opQueryExt,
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
        if (ext_id == LHAL_IF_V2_BLITTER_EXT_COMPOSE &&
            (self->_primary.extCompose() != nullptr || self->_fallback.extCompose() != nullptr)) {
            return &kExtCompose;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extCompose(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                          const lhal_if_v2_image_const_view_t* src,
                                          const lhal_if_v2_compose_params_t* params) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_primary.valid() && !self->_fallback.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        // Reject these before waiting for the primary below.
        if (!blitter_detail::isComposeParamsValid(params) || !blitter_detail::isViewValid(dst) ||
            !blitter_detail::isViewValid(src)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (const auto* ext = self->_primary.extCompose(); ext != nullptr) {
            const lhal_if_v2_status_t st =
                ext->compose(self->_primary.raw().ctx, self->_primary.raw().token, dst, src, params);
            if (st != LHAL_IF_V2_UNSUPPORTED) {
                return st;
            }
        }
        const auto* ext = self->_fallback.extCompose();
        if (ext == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_primary.valid()) {
            const lhal_if_v2_status_t wst = self->_primary.waitIdle(UINT32_MAX);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
        }
        const lhal_if_v2_status_t st =
            ext->compose(self->_fallback.raw().ctx, self->_fallback.raw().token, dst, src, params);
        if (st == LHAL_IF_V2_OK && self->_sync_cb != nullptr && dst->width > 0u && dst->height > 0u) {
            const lhal_if_v2_status_t sst = self->_sync_cb(self->_sync_ctx, dst);
            return (sst == LHAL_IF_V2_UNSUPPORTED) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR) : sst;
        }
        return st;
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

    static constexpr lhal_if_v2_blitter_ext_compose_t kExtCompose{&FallbackBlitter::extCompose};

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
