// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_HAL_DISPLAY_DETAIL_HPP_
#define LHAL_V2_HAL_DISPLAY_DETAIL_HPP_

#include "../../../../lhal_if/v2/image/pixel_format.h"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::display::detail {
inline uint32_t absStride(int32_t s) noexcept
{
    return (s < 0) ? static_cast<uint32_t>(-static_cast<int64_t>(s)) : static_cast<uint32_t>(s);
}

inline bool isFormatConsistent(lhal_if_v2_pixel_format_t format) noexcept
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

inline uint64_t nextToken() noexcept
{
    static std::atomic<uint32_t> counter{1u};
    uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
    if (v == 0u) {
        v = counter.fetch_add(1u, std::memory_order_relaxed);
    }
    return static_cast<uint64_t>(v);
}

// A sub-row allocation can still serve horizontal tiles. Never borrow a partial pixel.
inline size_t stagingRequest(uint64_t want, size_t cap, size_t bpx) noexcept
{
    const size_t req = want < cap ? static_cast<size_t>(want) : cap;
    return bpx != 0u ? req - req % bpx : req;
}

// Same-build only async submission queue depth query (within
// LHAL_IF_V2_DISPLAY_EXT_PRIVATE_BASE..END). Providers returning a non-null
// pointer advertise how many non-blocking operations may stay in flight before
// callers should drain earlier completions.
inline constexpr uint32_t kPrivateDisplayAsyncQueueExtId = 0x4C480002u;
inline constexpr uint32_t kPrivateBlitterAsyncQueueExtId = kPrivateDisplayAsyncQueueExtId;

struct PrivateAsyncQueueExt {
    uint32_t max_pending;
};
}  // namespace lhal::v2::display::detail
#endif
