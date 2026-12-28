// SPDX-License-Identifier: MIT
//
// Pixel row conversion through an RGBA8888 intermediate.
// `resolveConverter()` picks the cheapest path once per blit, so nothing is
// decided per pixel. Formats provide `LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT` through
// `query_ext`; standard metadata-only descriptors use the built-in tables here.
#ifndef LHAL_V2_HAL_DISPLAY_PIXEL_CONVERT_HPP_
#define LHAL_V2_HAL_DISPLAY_PIXEL_CONVERT_HPP_

#include "../../../../lhal_if/v2/image/pixel_format.h"
#include "detail.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

/// How source channels are widened to 8 bits.
/// - `Exact`: bit replication (maximum maps to 255).
/// - `Fast`: only the upper bits declared by `fast_bits` match `Exact`; the
///   bits below them are unspecified and may differ between CPU and hardware.
/// A conversion whose output cannot depend on those bits always uses `Fast`.
enum class ConvertQuality : uint8_t { Exact, Fast };

namespace pixel_convert_detail {

using ConvertExt = lhal_if_v2_pixel_format_ext_convert_t;
using RowFn      = void (*)(uint8_t* dst, const uint8_t* src, uint32_t count);

// Types that may access the byte buffers without breaking strict aliasing.
// Always name them: GCC drops the attribute when the type is deduced (`auto*`)
// or passed as a template argument, and then reorders the accesses.
#if defined(__GNUC__) || defined(__clang__)
using AliasedU16 = uint16_t __attribute__((may_alias));
using AliasedU32 = uint32_t __attribute__((may_alias));
#else
using AliasedU16 = uint16_t;  // MSVC does not optimize on strict aliasing.
using AliasedU32 = uint32_t;
#endif

/// Swaps the bytes of each 16-bit pixel. `dst` may equal `src`.
inline void swap16Row(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    const uintptr_t s_addr = reinterpret_cast<uintptr_t>(src);
    const uintptr_t d_addr = reinterpret_cast<uintptr_t>(dst);
    if ((((s_addr ^ d_addr) & 3u) | (s_addr & 1u)) == 0u) {
        if ((s_addr & 2u) != 0u && count != 0u) {
            const uint8_t b0 = src[0];
            dst[0]           = src[1];
            dst[1]           = b0;
            src += 2;
            dst += 2;
            --count;
        }
        // Hide the mask from GCC. Otherwise it rewrites the swap as bswap32 plus
        // a rotation, which is a library call per word on Xtensa with -Os.
        uint32_t mask = 0x00FF00FFu;
#if defined(__GNUC__) || defined(__clang__)
        __asm__("" : "+r"(mask));
#endif
        const auto swap     = [mask](uint32_t v) noexcept { return ((v & mask) << 8) | ((v >> 8) & mask); };
        const AliasedU32* s = reinterpret_cast<const AliasedU32*>(src);
        AliasedU32* d       = reinterpret_cast<AliasedU32*>(dst);
        for (; count >= 8u; count -= 8u, s += 4, d += 4) {
            const uint32_t v0 = s[0];
            const uint32_t v1 = s[1];
            const uint32_t v2 = s[2];
            const uint32_t v3 = s[3];
            d[0]              = swap(v0);
            d[1]              = swap(v1);
            d[2]              = swap(v2);
            d[3]              = swap(v3);
        }
        src = reinterpret_cast<const uint8_t*>(s);
        dst = reinterpret_cast<uint8_t*>(d);
    }
    for (; count != 0u; --count, src += 2, dst += 2) {
        const uint8_t b0 = src[0];
        const uint8_t b1 = src[1];
        dst[0]           = b1;
        dst[1]           = b0;
    }
}

/// `v` is the 16-bit value read little-endian from memory for either byte
/// order. Returns R, G, B, A in bits 0-7, 8-15, 16-23, 24-31.
template <bool BigEndian, bool Fast>
inline uint32_t widenRgb565(uint32_t v) noexcept
{
    // Move each channel to the top of its byte.
    const uint32_t x = BigEndian
                           ? ((v & 0xF8u) | ((v << 13) & 0xE000u) | ((v >> 3) & 0x1C00u) | ((v << 11) & 0xF80000u))
                           : (((v >> 8) & 0xF8u) | ((v << 5) & 0xFC00u) | ((v << 19) & 0xF80000u));
    if (Fast) {
        return x | 0xFF000000u;
    }
    return x | ((x >> 5) & 0x070007u) | ((x >> 6) & 0x0300u) | 0xFF000000u;
}

template <bool BigEndian, bool Fast>
inline void rgb565ToRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
    if (((reinterpret_cast<uintptr_t>(src) & 1u) | (reinterpret_cast<uintptr_t>(dst) & 3u)) == 0u) {
        // Direct accesses instead of fixed-size memcpy: GCC for Xtensa keeps
        // calling memcpy even when told the pointers are aligned.
        const AliasedU16* s = reinterpret_cast<const AliasedU16*>(src);
        AliasedU32* d       = reinterpret_cast<AliasedU32*>(dst);
        for (const AliasedU16* const end = s + count; s != end; ++s, ++d) {
            *d = widenRgb565<BigEndian, Fast>(*s);
        }
        return;
    }
#endif
    for (; count != 0u; --count, src += 2, dst += 4) {
        const uint32_t rgba = widenRgb565<BigEndian, Fast>(src[0] | (static_cast<uint32_t>(src[1]) << 8));
        dst[0]              = static_cast<uint8_t>(rgba);
        dst[1]              = static_cast<uint8_t>(rgba >> 8);
        dst[2]              = static_cast<uint8_t>(rgba >> 16);
        dst[3]              = 255u;
    }
}

template <bool BigEndian>
inline void rgb565FromRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 4, dst += 2) {
        const uint32_t p = ((src[0] & 0xF8u) << 8) | ((src[1] & 0xFCu) << 3) | (static_cast<uint32_t>(src[2]) >> 3);
        dst[BigEndian ? 1 : 0] = static_cast<uint8_t>(p);
        dst[BigEndian ? 0 : 1] = static_cast<uint8_t>(p >> 8);
    }
}

inline void rgba8Copy(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    std::memcpy(dst, src, static_cast<size_t>(count) * 4u);
}

/// BGRA8888 <-> RGBA8888 (the same operation both ways).
inline void rgba8SwapRb(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 4, dst += 4) {
        const uint8_t c0 = src[0];
        const uint8_t c2 = src[2];
        dst[0]           = c2;
        dst[1]           = src[1];
        dst[2]           = c0;
        dst[3]           = src[3];
    }
}

template <bool Bgr>
inline void rgb888ToRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 3, dst += 4) {
        dst[0] = src[Bgr ? 2 : 0];
        dst[1] = src[1];
        dst[2] = src[Bgr ? 0 : 2];
        dst[3] = 255u;
    }
}

template <bool Bgr>
inline void rgb888FromRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 4, dst += 3) {
        dst[0] = src[Bgr ? 2 : 0];
        dst[1] = src[1];
        dst[2] = src[Bgr ? 0 : 2];
    }
}

inline void rgb332ToRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, ++src, dst += 4) {
        const uint32_t p  = *src;
        const uint32_t r3 = (p >> 5) & 0x07u;
        const uint32_t g3 = (p >> 2) & 0x07u;
        dst[0]            = static_cast<uint8_t>((r3 << 5) | (r3 << 2) | (r3 >> 1));
        dst[1]            = static_cast<uint8_t>((g3 << 5) | (g3 << 2) | (g3 >> 1));
        dst[2]            = static_cast<uint8_t>((p & 0x03u) * 0x55u);
        dst[3]            = 255u;
    }
}

inline void rgb332FromRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 4, ++dst) {
        *dst = static_cast<uint8_t>((src[0] & 0xE0u) | ((src[1] & 0xE0u) >> 3) | (src[2] >> 6));
    }
}

inline void gray8ToRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, ++src, dst += 4) {
        const uint8_t g = *src;
        dst[0]          = g;
        dst[1]          = g;
        dst[2]          = g;
        dst[3]          = 255u;
    }
}

inline void gray8FromRgba8(uint8_t* dst, const uint8_t* src, uint32_t count) noexcept
{
    for (; count != 0u; --count, src += 4, ++dst) {
        // BT.601 integer approximation: (77*R + 150*G + 29*B + 128) >> 8
        *dst = static_cast<uint8_t>((77u * src[0] + 150u * src[1] + 29u * src[2] + 128u) >> 8);
    }
}

// {to_rgba8, to_rgba8_fast, from_rgba8, fast_bits, ignored_bits}
inline constexpr ConvertExt kRgb565Le{&rgb565ToRgba8<false, false>,
                                      &rgb565ToRgba8<false, true>,
                                      &rgb565FromRgba8<false>,
                                      {5u, 6u, 5u, 8u},
                                      {3u, 2u, 3u, 8u}};
inline constexpr ConvertExt kRgb565Be{&rgb565ToRgba8<true, false>,
                                      &rgb565ToRgba8<true, true>,
                                      &rgb565FromRgba8<true>,
                                      {5u, 6u, 5u, 8u},
                                      {3u, 2u, 3u, 8u}};
inline constexpr ConvertExt kRgb332{&rgb332ToRgba8, nullptr, &rgb332FromRgba8, {}, {5u, 5u, 6u, 8u}};
inline constexpr ConvertExt kGray8{&gray8ToRgba8, nullptr, &gray8FromRgba8, {}, {0u, 0u, 0u, 8u}};
inline constexpr ConvertExt kRgb888{&rgb888ToRgba8<false>, nullptr, &rgb888FromRgba8<false>, {}, {0u, 0u, 0u, 8u}};
inline constexpr ConvertExt kBgr888{&rgb888ToRgba8<true>, nullptr, &rgb888FromRgba8<true>, {}, {0u, 0u, 0u, 8u}};
inline constexpr ConvertExt kRgba8888{&rgba8Copy, nullptr, &rgba8Copy, {}, {}};
inline constexpr ConvertExt kBgra8888{&rgba8SwapRb, nullptr, &rgba8SwapRb, {}, {}};

struct BuiltinExt {
    uint32_t format_id;
    const ConvertExt* ext;
};
inline constexpr BuiltinExt kBuiltinExts[] = {
    {LHAL_IF_V2_PIXEL_FMT_ID_GRAY8, &kGray8},        {LHAL_IF_V2_PIXEL_FMT_ID_RGB332, &kRgb332},
    {LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE, &kRgb565Le}, {LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE, &kRgb565Be},
    {LHAL_IF_V2_PIXEL_FMT_ID_RGB888, &kRgb888},      {LHAL_IF_V2_PIXEL_FMT_ID_BGR888, &kBgr888},
    {LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888, &kRgba8888},  {LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888, &kBgra8888},
};

inline const ConvertExt* findExt(lhal_if_v2_pixel_format_t fmt) noexcept
{
    const auto* ext =
        static_cast<const ConvertExt*>(lhal_if_v2_pixel_format_query_ext(fmt, LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT));
    if (ext != nullptr) {
        return ext;
    }
    for (const BuiltinExt& e : kBuiltinExts) {
        if (e.format_id == fmt->format_id) {
            return e.ext;
        }
    }
    return nullptr;
}

/// True when the output does not read any bit that `to_rgba8_fast` leaves unspecified.
inline bool fastIsLossless(const ConvertExt& src, const ConvertExt& dst) noexcept
{
    for (size_t i = 0u; i < 4u; ++i) {
        if (src.fast_bits[i] + dst.ignored_bits[i] < 8) {
            return false;
        }
    }
    return true;
}

}  // namespace pixel_convert_detail

/// Row converter for one format pair. Obtain it from `resolveConverter()` and
/// check `valid()`. It refers to the conversion tables of both formats, so it
/// must not outlive custom format descriptors.
class PixelConverter {
public:
    constexpr PixelConverter() noexcept = default;

    constexpr bool valid() const noexcept
    {
        return _path != Path::None;
    }

    /// Convert `count` pixels. Rows must not overlap and need no alignment.
    /// Uses at most 256 bytes of stack for the intermediate. No-op if invalid.
    void convertRow(uint8_t* dst, const uint8_t* src, uint32_t count) const noexcept
    {
        switch (_path) {
            case Path::Copy:
                std::memcpy(dst, src, static_cast<size_t>(count) * _src_bpp);
                break;
            case Path::Single:
                _first(dst, src, count);
                break;
            case Path::Bridge: {
                constexpr uint32_t kChunkPx = 64u;
                alignas(4) uint8_t rgba[kChunkPx * 4u];
                while (count != 0u) {
                    const uint32_t n = (count < kChunkPx) ? count : kChunkPx;
                    _first(rgba, src, n);
                    _second(dst, rgba, n);
                    src += static_cast<size_t>(n) * _src_bpp;
                    dst += static_cast<size_t>(n) * _dst_bpp;
                    count -= n;
                }
                break;
            }
            case Path::None:
                break;
        }
    }

private:
    enum class Path : uint8_t { None, Copy, Single, Bridge };

    friend PixelConverter resolveConverter(lhal_if_v2_pixel_format_t dst, lhal_if_v2_pixel_format_t src,
                                           ConvertQuality quality) noexcept;

    pixel_convert_detail::RowFn _first  = nullptr;
    pixel_convert_detail::RowFn _second = nullptr;
    uint8_t _src_bpp                    = 0u;
    uint8_t _dst_bpp                    = 0u;
    Path _path                          = Path::None;
};

/// Pick the conversion path from `src` to `dst`. Returns an invalid converter
/// for sub-byte formats and for formats without a conversion table.
[[nodiscard]] inline PixelConverter resolveConverter(lhal_if_v2_pixel_format_t dst, lhal_if_v2_pixel_format_t src,
                                                     ConvertQuality quality = ConvertQuality::Exact) noexcept
{
    namespace pc = pixel_convert_detail;
    PixelConverter c;
    if (!detail::isFormatConsistent(dst) || !detail::isFormatConsistent(src) || dst->bits_per_pixel < 8u ||
        src->bits_per_pixel < 8u) {
        return c;
    }
    c._src_bpp = src->bytes_per_pixel;
    c._dst_bpp = dst->bytes_per_pixel;
    if (lhal_if_v2_pixel_format_equals(dst, src) != 0) {
        c._path = PixelConverter::Path::Copy;
        return c;
    }
    // sibling_endian_id 0 means "none" and must not match a custom format (ID 0).
    if (src->sibling_endian_id != 0u && src->sibling_endian_id == dst->format_id &&
        src->format_id != LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM && src->bytes_per_pixel == 2u && dst->bytes_per_pixel == 2u) {
        c._first = &pc::swap16Row;
        c._path  = PixelConverter::Path::Single;
        return c;
    }
    // RGBA8888 is the intermediate itself, so that side needs no table.
    const bool from_rgba       = src->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888;
    const bool to_rgba         = dst->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888;
    const pc::ConvertExt* se   = from_rgba ? nullptr : pc::findExt(src);
    const pc::ConvertExt* de   = to_rgba ? nullptr : pc::findExt(dst);
    const pc::RowFn write_back = (de != nullptr) ? de->from_rgba8 : nullptr;
    pc::RowFn widen            = (se != nullptr) ? se->to_rgba8 : nullptr;
    if ((!from_rgba && widen == nullptr) || (!to_rgba && write_back == nullptr)) {
        return c;
    }
    if (se != nullptr && se->to_rgba8_fast != nullptr &&
        (quality == ConvertQuality::Fast || (de != nullptr && pc::fastIsLossless(*se, *de)))) {
        widen = se->to_rgba8_fast;
    }
    c._first  = from_rgba ? write_back : widen;
    c._second = write_back;
    c._path   = (from_rgba || to_rgba) ? PixelConverter::Path::Single : PixelConverter::Path::Bridge;
    return c;
}

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_PIXEL_CONVERT_HPP_
