// SPDX-License-Identifier: MIT
//
// Pixel kernels behind `CpuBlitter::handleWithCompose()`: color key, opacity and
// source-over as defined by `LHAL_IF_V2_BLITTER_EXT_COMPOSE` in blitter.h.
#ifndef LHAL_V2_HAL_DISPLAY_PIXEL_COMPOSE_HPP_
#define LHAL_V2_HAL_DISPLAY_PIXEL_COMPOSE_HPP_

#include "../../../../lhal_if/v2/image/blitter.h"
#include "pixel_convert.hpp"

#include <cstdint>
#include <cstring>

namespace lhal::v2::display::pixel_compose_detail {

using pixel_convert_detail::AliasedU16;
using pixel_convert_detail::AliasedU32;

// One bit per pixel, bit 0 first. A run never exceeds the bits of the mask.
inline constexpr uint32_t kRunPx = 32u;

template <uint8_t Bpp>
inline uint32_t matchKeyBytes(const uint8_t* src, uint32_t key, uint32_t count) noexcept
{
    uint32_t mask = 0u;
    for (uint32_t i = 0u; i < count; ++i, src += Bpp) {
        uint32_t raw = 0u;
        for (uint8_t b = 0u; b < Bpp; ++b) {
            raw |= static_cast<uint32_t>(src[b]) << (8u * b);
        }
        mask |= static_cast<uint32_t>(raw == key) << i;
    }
    return mask;
}

/// Bits of the pixels whose raw value equals `key`.
inline uint32_t matchKey(const uint8_t* src, uint8_t bytes_per_pixel, uint32_t key, uint32_t count) noexcept
{
    switch (bytes_per_pixel) {
        case 1u:
            return matchKeyBytes<1u>(src, key, count);
        case 2u:
            return matchKeyBytes<2u>(src, key, count);
        case 3u:
            return matchKeyBytes<3u>(src, key, count);
        default:
            return matchKeyBytes<4u>(src, key, count);
    }
}

/// Copies the pixels whose bit in `skip` is clear.
inline void copyUnskipped(uint8_t* dst, const uint8_t* src, uint8_t bytes_per_pixel, uint32_t skip,
                          uint32_t count) noexcept
{
    for (uint32_t i = 0u; i < count; ++i, skip >>= 1, dst += bytes_per_pixel, src += bytes_per_pixel) {
        if ((skip & 1u) == 0u) {
            for (uint8_t b = 0u; b < bytes_per_pixel; ++b) {
                dst[b] = src[b];
            }
        }
    }
}

/// Copies 16-bit pixels other than `key` (raw value, first byte in the lower bits).
inline void copyKeyed16(uint8_t* dst, const uint8_t* src, uint32_t key, uint32_t count) noexcept
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    if (((reinterpret_cast<uintptr_t>(src) | reinterpret_cast<uintptr_t>(dst)) & 1u) == 0u) {
        const AliasedU16* s = reinterpret_cast<const AliasedU16*>(src);
        AliasedU16* d       = reinterpret_cast<AliasedU16*>(dst);
        for (const AliasedU16* const end = s + count; s != end; ++s, ++d) {
            const uint32_t raw = *s;
            if (raw != key) {
                *d = static_cast<uint16_t>(raw);
            }
        }
        return;
    }
#endif
    copyUnskipped(dst, src, 2u, matchKeyBytes<2u>(src, key, count), count);
}

/// src = src over dst for one non-premultiplied RGBA8888 pixel with source alpha 1-254.
/// Both pointers are 4-byte aligned.
inline void overPixel(uint8_t* src, const uint8_t* dst) noexcept
{
    const uint32_t a  = src[3];
    const uint32_t ia = 255u - a;
    const uint32_t da = dst[3];
    if (da == 255u) {
        // Two channels per word. With x + 128, (x + (x >> 8)) >> 8 is round(x / 255).
        constexpr uint32_t kLanes           = 0x00FF00FFu;
        src[3]                              = 255u;
        const uint32_t s                    = *reinterpret_cast<const AliasedU32*>(src);
        const uint32_t d                    = *reinterpret_cast<const AliasedU32*>(dst);
        uint32_t even                       = (s & kLanes) * a + (d & kLanes) * ia + 0x00800080u;
        uint32_t odd                        = ((s >> 8) & kLanes) * a + ((d >> 8) & kLanes) * ia + 0x00800080u;
        even                                = ((even + ((even >> 8) & kLanes)) >> 8) & kLanes;
        odd                                 = (odd + ((odd >> 8) & kLanes)) & ~kLanes;
        *reinterpret_cast<AliasedU32*>(src) = even | odd;
        return;
    }
    const uint32_t src_weight = a * 255u;
    const uint32_t dst_weight = da * ia;
    const uint32_t total      = src_weight + dst_weight;
    for (uint8_t c = 0u; c < 3u; ++c) {
        src[c] = static_cast<uint8_t>((2u * (src[c] * src_weight + dst[c] * dst_weight) + total) / (2u * total));
    }
    src[3] = static_cast<uint8_t>((total + 127u) / 255u);
}

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
/// Draws RGBA8888 pixels over RGB565 in one pass, without widening `dst` into a buffer first.
/// Same results as overPixel(). `dst` is 2-byte and `src` 4-byte aligned.
template <bool BigEndian>
inline void overRgb565(uint8_t* dst, const uint8_t* src, uint32_t alpha_scale, uint32_t count) noexcept
{
    constexpr uint32_t kLanes = 0x00FF00FFu;
    const AliasedU32* s       = reinterpret_cast<const AliasedU32*>(src);
    AliasedU16* d             = reinterpret_cast<AliasedU16*>(dst);
    for (; count != 0u; --count, ++s, ++d) {
        const uint32_t fg = *s;
        const uint32_t a  = ((fg >> 24) * alpha_scale) >> 8;
        if (a == 0u) {
            continue;
        }
        uint32_t out = 0u;
        if (a == 255u) {
            out = ((fg & 0xF8u) << 8) | ((fg >> 5) & 0x07E0u) | ((fg >> 19) & 0x1Fu);
        } else {
            // round(x / 255) ends up in the upper byte of each 16-bit lane; cut the fields out there.
            const uint32_t bg = pixel_convert_detail::widenRgb565<BigEndian, false>(*d);
            const uint32_t ia = 255u - a;
            uint32_t rb       = (fg & kLanes) * a + (bg & kLanes) * ia + 0x00800080u;
            uint32_t g        = ((fg >> 8) & 0xFFu) * a + ((bg >> 8) & 0xFFu) * ia + 0x80u;
            rb += (rb >> 8) & kLanes;
            g += g >> 8;
            out = (rb & 0xF800u) | ((g >> 5) & 0x07E0u) | (rb >> 27);
        }
        *d = static_cast<uint16_t>(BigEndian ? ((out << 8) | (out >> 8)) : out);
    }
}
#endif

/// Everything that stays the same during one compose(), decided before the first row.
class Composer {
public:
    /// Returns false when a needed conversion is missing. Formats must be 8 to 32 bpp.
    bool prepare(lhal_if_v2_pixel_format_t dst, lhal_if_v2_pixel_format_t src,
                 const lhal_if_v2_compose_params_t& params) noexcept
    {
        _src_bpp     = src->bytes_per_pixel;
        _dst_bpp     = dst->bytes_per_pixel;
        _keyed       = (params.flags & LHAL_IF_V2_COMPOSE_FLAG_COLOR_KEY) != 0u;
        _key         = params.color_key;
        _alpha_scale = (params.flags & LHAL_IF_V2_COMPOSE_FLAG_OPACITY) != 0u ? params.opacity + 1u : 256u;
        _blend       = _alpha_scale != 256u || (src->flags & LHAL_IF_V2_PIXEL_FMT_FLAG_HAS_ALPHA) != 0u;
        if (!_blend) {
            _keyed16 = _keyed && _src_bpp == 2u && lhal_if_v2_pixel_format_equals(dst, src) != 0;
            _direct  = resolveConverter(dst, src);
            return _direct.valid();
        }
        const lhal_if_v2_pixel_format_t rgba = lhal_if_v2_pixel_format_rgba8888();
        _src_to_rgba                         = resolveConverter(rgba, src);
        _dst_to_rgba                         = resolveConverter(rgba, dst);
        _rgba_to_dst                         = resolveConverter(dst, rgba);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
        if (dst->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE) {
            _over565 = &overRgb565<false>;
        } else if (dst->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE) {
            _over565 = &overRgb565<true>;
        }
#endif
        return _src_to_rgba.valid() && _dst_to_rgba.valid() && _rgba_to_dst.valid();
    }

    /// `count` is at most `kRunPx`.
    void run(uint8_t* dst, const uint8_t* src, uint32_t count) const noexcept
    {
        if (_keyed16) {
            copyKeyed16(dst, src, _key, count);
            return;
        }
        const uint32_t all = (count < 32u) ? (1u << count) - 1u : 0xFFFFFFFFu;
        uint32_t skip      = _keyed ? matchKey(src, _src_bpp, _key, count) : 0u;
        if (skip == all) {
            return;
        }
        if (!_blend) {
            store(_direct, dst, src, skip, count);
            return;
        }
        alignas(4) uint8_t rgba[kRunPx * 4u];
        _src_to_rgba.convertRow(rgba, src, count);
        if (_over565 != nullptr && (reinterpret_cast<uintptr_t>(dst) & 1u) == 0u) {
            for (uint32_t i = 0u; skip != 0u; ++i, skip >>= 1) {
                if ((skip & 1u) != 0u) {
                    rgba[i * 4u + 3u] = 0u;
                }
            }
            _over565(dst, rgba, _alpha_scale, count);
            return;
        }
        bool translucent = false;
        for (uint32_t i = 0u; i < count; ++i) {
            const uint32_t a  = (rgba[i * 4u + 3u] * _alpha_scale) >> 8;
            rgba[i * 4u + 3u] = static_cast<uint8_t>(a);
            skip |= static_cast<uint32_t>(a == 0u) << i;
            translucent |= (a - 1u) < 254u;  // 1-254
        }
        if (skip == all) {
            return;
        }
        if (translucent) {
            alignas(4) uint8_t back[kRunPx * 4u];
            _dst_to_rgba.convertRow(back, dst, count);
            for (uint32_t i = 0u; i < count; ++i) {
                const uint8_t a = rgba[i * 4u + 3u];
                if (((skip >> i) & 1u) == 0u && a != 255u) {
                    overPixel(rgba + i * 4u, back + i * 4u);
                }
            }
        }
        store(_rgba_to_dst, dst, rgba, skip, count);
    }

private:
    void store(const PixelConverter& conv, uint8_t* dst, const uint8_t* src, uint32_t skip,
               uint32_t count) const noexcept
    {
        if (skip == 0u) {
            conv.convertRow(dst, src, count);
            return;
        }
        alignas(4) uint8_t converted[kRunPx * 4u];
        conv.convertRow(converted, src, count);
        copyUnskipped(dst, converted, _dst_bpp, skip, count);
    }

    PixelConverter _direct{};
    PixelConverter _src_to_rgba{};
    PixelConverter _dst_to_rgba{};
    PixelConverter _rgba_to_dst{};
    void (*_over565)(uint8_t* dst, const uint8_t* src, uint32_t alpha_scale, uint32_t count) = nullptr;
    uint32_t _key                                                                            = 0u;
    uint32_t _alpha_scale                                                                    = 256u;
    uint8_t _src_bpp                                                                         = 0u;
    uint8_t _dst_bpp                                                                         = 0u;
    bool _keyed                                                                              = false;
    bool _keyed16                                                                            = false;
    bool _blend                                                                              = false;
};

}  // namespace lhal::v2::display::pixel_compose_detail

#endif  // LHAL_V2_HAL_DISPLAY_PIXEL_COMPOSE_HPP_
