// SPDX-License-Identifier: MIT
//
// Write one rectangle with pixels pulled from a data::Source, on any display
// handle and without a full-size pixel buffer.
#ifndef LHAL_V2_HAL_DISPLAY_WRITE_RECT_SOURCE_HPP_
#define LHAL_V2_HAL_DISPLAY_WRITE_RECT_SOURCE_HPP_

#include "../../../../lhal_if/v2/image/display.hpp"
#include "../../../../lhal_if/v2/image/display_source.h"
#if !defined(LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID) || (LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/display_source.h included"
#endif
#include "../data.hpp"
#include "../memory/allocator.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::display {

using lhal_if::v2::DisplayHandle;

namespace detail {

/// Target size of the staging band used when a display has no EXT_SOURCE.
constexpr size_t kSourceBandBytes = 4096u;

/// Callers test status < 0. A Source error that carries OK or another
/// non-negative code must not pass for filled pixels.
inline lhal_if_v2_status_t sourceFault(error::error_t err) noexcept
{
    const auto st = static_cast<lhal_if_v2_status_t>(err);
    return (st < 0) ? st : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR);
}

/// lhal_if_v2_display_pixel_reader_t callback; `ctx` is a data::Source.
inline lhal_if_v2_status_t readPixelsFromSource(void* ctx, void* dst, size_t len) noexcept
{
    auto& src  = *static_cast<data::Source*>(ctx);
    auto* out  = static_cast<uint8_t*>(dst);
    auto fault = [](error::error_t err) {
        // writeRect() saw pixels before it started, so an end reported now
        // cuts the rectangle short.
        const auto st = sourceFault(err);
        return (st == LHAL_IF_V2_END_OF_STREAM) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_BUFFER_UNDERFLOW) : st;
    };
    while (len != 0u) {
        auto peeked = src.peek(len);
        if (!peeked.has_value()) {
            return fault(peeked.error());
        }
        const data::ConstDataSpan bytes = peeked->first(len);
        if (bytes.size == 0u) {
            // Waiting for a producer is the Source's job, not the display's.
            return LHAL_IF_V2_BUFFER_UNDERFLOW;
        }
        std::memcpy(out, bytes.data, bytes.size);
        auto advanced = src.advance(bytes.size);
        if (!advanced.has_value()) {
            return fault(advanced.error());
        }
        out += bytes.size;
        len -= bytes.size;
    }
    return LHAL_IF_V2_OK;
}

/// Fallback for displays without EXT_SOURCE: copy whole rows into a band and
/// hand each band to write_rect(). `rect` is already checked against `info`.
inline lhal_if_v2_status_t writeRectInBands(const DisplayHandle& handle, const lhal_if_v2_image_rect_t& rect,
                                            lhal_if_v2_pixel_format_t fmt, uint32_t row_bytes, uint16_t align_y,
                                            data::Source& src) noexcept
{
    // Every band starts and ends on align_y. rect.h is a multiple of it too,
    // so the shorter last band also satisfies the alignment.
    uint32_t rows = static_cast<uint32_t>(kSourceBandBytes) / row_bytes;
    rows -= rows % align_y;
    if (rows == 0u) {
        rows = align_y;
    }
    if (rows > rect.h) {
        rows = rect.h;
    }
    memory::TempBuffer band{memory::defaultAllocator(), static_cast<size_t>(rows) * row_bytes};
    if (!band) {
        return LHAL_IF_V2_OUT_OF_RESOURCE;
    }
    for (uint32_t done = 0u; done < rect.h;) {
        const uint32_t left    = rect.h - done;
        const uint32_t n       = (left < rows) ? left : rows;
        lhal_if_v2_status_t st = readPixelsFromSource(&src, band.data(), static_cast<size_t>(n) * row_bytes);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        const lhal_if::v2::ImageConstView view{band.data(), fmt, rect.w, static_cast<uint16_t>(n),
                                               static_cast<int32_t>(row_bytes)};
        st = handle.writeRect(rect.x, static_cast<uint16_t>(rect.y + done), view);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        done += n;
    }
    return LHAL_IF_V2_OK;
}

}  // namespace detail

/// Write the `w` x `h` rectangle at (`x`, `y`) with pixels pulled from `src`.
///
/// `src` supplies packed rows in `fmt`, which must be the display's native
/// format: a Source carries no format, and a mismatch would only show up as
/// wrong colors. Exactly row bytes * `h` bytes are consumed on success; spans
/// may end anywhere, even inside a pixel.
///
/// Synchronous: `src` is not used after the return. There is no implicit
/// flush(). `src` must not use this display or its bus from peek() / advance().
///
/// - CLOSED: `handle` is invalid. INVALID_ARGUMENT: `fmt` is NULL, or the
///   rectangle is out of bounds or violates the display's alignment.
///   UNSUPPORTED: `fmt` is not the native format. OUT_OF_RESOURCE: no staging
///   memory. These are decided before `src` is advanced (the bus itself can
///   still report any of them later). On a valid handle an empty rectangle
///   returns OK before `fmt` and the position are checked.
/// - END_OF_STREAM: `src` had already ended, and nothing was drawn. Drawing
///   frames until this status shows every frame of a stream. The check is a
///   peek() before the display takes its bus, so waiting for the first pixels
///   does not hold the bus; waiting for later ones may.
/// - BUFFER_UNDERFLOW: `src` ended inside the rectangle, or an empty peek()
///   without eof(). A Source fed by another task has to wait in peek(), as
///   data::WaitingFIFO does.
/// - Any other error from `src` is returned as is (IO_ERROR if its code is not
///   negative).
/// - `src` must not throw from peek() / advance() / eof().
/// - After a failure the rectangle may be partly updated and the position of
///   `src` is unspecified.
inline lhal_if_v2_status_t writeRect(DisplayHandle handle, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                     lhal_if_v2_pixel_format_t fmt, data::Source& src) noexcept
{
    lhal_if_v2_display_info_t info{};
    const lhal_if_v2_status_t got = handle.getInfo(info);
    if (got != LHAL_IF_V2_OK) {
        return got;
    }
    if (w == 0u || h == 0u) {
        return LHAL_IF_V2_OK;
    }
    if (fmt == nullptr) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    if (!lhal_if_v2_pixel_format_equals(fmt, info.native_format)) {
        return LHAL_IF_V2_UNSUPPORTED;
    }
    const uint16_t align_x = (info.align_x != 0u) ? info.align_x : static_cast<uint16_t>(1u);
    const uint16_t align_y = (info.align_y != 0u) ? info.align_y : static_cast<uint16_t>(1u);
    if (static_cast<uint32_t>(x) + w > info.width || static_cast<uint32_t>(y) + h > info.height ||
        (x % align_x) != 0u || (w % align_x) != 0u || (y % align_y) != 0u || (h % align_y) != 0u) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(fmt, w);
    // The total must fit size_t; on 32-bit targets a 64K x 64K one does not.
    if (row_bytes == 0u || h > SIZE_MAX / row_bytes) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }

    // Ask for no more than a band: a Source may make whatever it is asked for.
    const size_t total = static_cast<size_t>(row_bytes) * h;
    const auto first   = src.peek((total < detail::kSourceBandBytes) ? total : detail::kSourceBandBytes);
    if (!first.has_value()) {
        return detail::sourceFault(first.error());
    }
    if (first->empty()) {
        return src.eof() ? LHAL_IF_V2_END_OF_STREAM : LHAL_IF_V2_BUFFER_UNDERFLOW;
    }

    const lhal_if_v2_image_rect_t rect{x, y, w, h};
    const auto* ext =
        static_cast<const lhal_if_v2_display_ext_source_t*>(handle.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    if (ext != nullptr && ext->write_rect_from != nullptr) {
        const lhal_if_v2_display_pixel_reader_t reader{&src, &detail::readPixelsFromSource};
        return ext->write_rect_from(handle.raw.ctx, handle.raw.token, &rect, fmt, &reader, 0u);
    }
    return detail::writeRectInBands(handle, rect, fmt, row_bytes, align_y, src);
}

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_WRITE_RECT_SOURCE_HPP_
