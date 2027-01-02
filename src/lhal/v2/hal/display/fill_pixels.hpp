// SPDX-License-Identifier: MIT
//
// Repeats one packed pixel over a buffer.
#ifndef LHAL_V2_HAL_DISPLAY_FILL_PIXELS_HPP_
#define LHAL_V2_HAL_DISPLAY_FILL_PIXELS_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

/// Magnitude of a signed row stride in bytes, safe for `INT32_MIN`.
inline uint32_t absStride(int32_t s) noexcept
{
    return (s < 0) ? static_cast<uint32_t>(-static_cast<int64_t>(s)) : static_cast<uint32_t>(s);
}

namespace detail {

/// Stores `count` pixels of `N` bytes one by one; `N` fixed so the stores unroll.
template <size_t N>
inline uint8_t* storePixels(uint8_t* dst, const uint8_t* pixel, size_t count) noexcept
{
    uint8_t b[N];
    for (size_t i = 0u; i < N; ++i) {
        b[i] = pixel[i];
    }
    for (; count != 0u; --count) {
        for (size_t i = 0u; i < N; ++i) {
            *dst++ = b[i];
        }
    }
    return dst;
}

}  // namespace detail

/// Writes `count` copies of the `pixel_bytes` bytes at `pixel` to `dst`.
/// The caller makes sure that `count * pixel_bytes` fits in size_t.
/// `dst` may have any alignment. Past a few pixels the part already written
/// is copied over the rest, twice as much each time: a store per pixel
/// compiles to byte stores or a memcpy() call, as nothing tells the compiler
/// that `dst` is aligned, while the copies cost a call each.
inline void fillPixels(uint8_t* dst, const uint8_t* pixel, size_t pixel_bytes, size_t count) noexcept
{
    if (count == 0u || pixel_bytes == 0u) {
        return;
    }
    if (pixel_bytes == 1u) {
        std::memset(dst, pixel[0], count);
        return;
    }
    constexpr size_t kStoredPixels = 16u;
    const size_t first             = (count < kStoredPixels) ? count : kStoredPixels;
    switch (pixel_bytes) {
        case 2u:
            detail::storePixels<2u>(dst, pixel, first);
            break;
        case 3u:
            detail::storePixels<3u>(dst, pixel, first);
            break;
        case 4u:
            detail::storePixels<4u>(dst, pixel, first);
            break;
        default:
            for (size_t p = 0u; p < first; ++p) {
                for (size_t i = 0u; i < pixel_bytes; ++i) {
                    dst[p * pixel_bytes + i] = pixel[i];
                }
            }
            break;
    }
    const size_t total = count * pixel_bytes;
    for (size_t done = first * pixel_bytes; done < total;) {
        const size_t n = (total - done < done) ? total - done : done;
        std::memcpy(dst + done, dst, n);
        done += n;
    }
}

/// fillPixels() over `rows` rows `stride` bytes apart. A narrow rectangle
/// (a vertical line, say) stores its pixels directly, choosing the store once.
inline void fillPixelRows(uint8_t* dst, ptrdiff_t stride, size_t rows, const uint8_t* pixel, size_t pixel_bytes,
                          size_t count) noexcept
{
    constexpr size_t kNarrowPixels = 16u;
    if (count <= kNarrowPixels && pixel_bytes >= 2u && pixel_bytes <= 4u) {
        for (; rows != 0u; --rows) {
            if (pixel_bytes == 2u) {
                detail::storePixels<2u>(dst, pixel, count);
            } else if (pixel_bytes == 3u) {
                detail::storePixels<3u>(dst, pixel, count);
            } else {
                detail::storePixels<4u>(dst, pixel, count);
            }
            if (rows > 1u) {
                dst += stride;
            }
        }
        return;
    }
    for (; rows != 0u; --rows) {
        fillPixels(dst, pixel, pixel_bytes, count);
        if (rows > 1u) {
            dst += stride;
        }
    }
}

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_FILL_PIXELS_HPP_
