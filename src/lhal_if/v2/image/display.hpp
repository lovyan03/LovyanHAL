// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the C-ABI in <lhal_if/v2/image/display.h>.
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

    /// True when this handle is valid and its provider implements both
    /// `begin_access` and `end_access`. Even when false, callers should still
    /// close any scope before touching another device on a shared bus.
    constexpr bool hasAccessScope() const noexcept
    {
        return valid() && raw.ops->begin_access != nullptr && raw.ops->end_access != nullptr;
    }

    /// Begin a nestable Access-batching scope using the display's configured
    /// wait and exclusion policy (same as a single draw outside a scope).
    /// Returns OK as a no-op when both ops are NULL, and UNSUPPORTED if only
    /// one of begin_access/end_access is provided. Do not pair endAccess()
    /// with a call that returned anything other than OK, and use the scope
    /// only from the task that opened it.
    inline lhal_if_v2_status_t beginAccess() const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->begin_access == nullptr && raw.ops->end_access == nullptr) {
            return LHAL_IF_V2_OK;
        }
        if (raw.ops->begin_access == nullptr || raw.ops->end_access == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return raw.ops->begin_access(raw.ctx, raw.token);
    }

    /// End a nestable Access-batching scope. Returns OK as a no-op when both
    /// ops are NULL (setting `*out_consumed = true`), and UNSUPPORTED if only
    /// one of begin_access/end_access is provided (`*out_consumed = false`).
    /// When `out_consumed` is non-NULL, it receives whether this call consumed
    /// one scope level (independent of whether a sticky or close error was
    /// returned).
    inline lhal_if_v2_status_t endAccess(bool* out_consumed = nullptr) const noexcept
    {
        if (out_consumed != nullptr) {
            *out_consumed = false;
        }
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->begin_access == nullptr && raw.ops->end_access == nullptr) {
            if (out_consumed != nullptr) {
                *out_consumed = true;
            }
            return LHAL_IF_V2_OK;
        }
        if (raw.ops->begin_access == nullptr || raw.ops->end_access == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        uint8_t consumed             = 0u;
        const lhal_if_v2_status_t st = raw.ops->end_access(raw.ctx, raw.token, &consumed);
        if (out_consumed != nullptr) {
            *out_consumed = (consumed != 0u);
        }
        return st;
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

/// Scoped guard for `DisplayHandle::beginAccess()` / `endAccess()`.
/// On a valid handle where both `begin_access` and `end_access` are NULL, the
/// guard is a no-op (holds no bus lock; invalid handles yield `CLOSED` and
/// half-NULL ops yield `UNSUPPORTED`, both with `ok() == false`). Call
/// `finish()` to end the scope and observe any end error. Ownership is released
/// strictly according to whether `endAccess()` consumed the scope level
/// (matching `bus::ScopedAccess::finish()` checking `stillInAccess()`): if
/// consumed, ownership is released even when a sticky or close error is
/// returned; subsequent `finish()` calls are idempotent and return that last
/// end status (unlike `bus::ScopedAccess::finish()`, which returns
/// `INVALID_STATE`). If not consumed (e.g. a contract-violating close attempt
/// from a transfer callback), ownership is retained so `finish()` can be
/// retried later. The destructor is the final retry attempt: if the
/// destructor's `endAccess()` still does not consume the level, the scope
/// remains open and must be closed later via `DisplayHandle::endAccess()`.
/// While a guard owns a level, do not close that level through
/// `DisplayHandle::endAccess()`: the guard cannot tell, and would close a level
/// opened later.
class DisplayAccessGuard {
public:
    explicit DisplayAccessGuard(DisplayHandle display) noexcept
        : _display(display), _status(display.beginAccess()), _active(_status == LHAL_IF_V2_OK)
    {
    }

    ~DisplayAccessGuard() noexcept
    {
        if (_active) {
            (void)_display.endAccess();
        }
    }

    // Non-copyable and non-movable so scope ownership cannot be duplicated.
    DisplayAccessGuard(const DisplayAccessGuard&)            = delete;
    DisplayAccessGuard& operator=(const DisplayAccessGuard&) = delete;
    DisplayAccessGuard(DisplayAccessGuard&&)                 = delete;
    DisplayAccessGuard& operator=(DisplayAccessGuard&&)      = delete;

    bool ok() const noexcept
    {
        return _status == LHAL_IF_V2_OK;
    }

    explicit operator bool() const noexcept
    {
        return ok();
    }

    lhal_if_v2_status_t status() const noexcept
    {
        return _status;
    }

    lhal_if_v2_status_t finish() noexcept
    {
        if (!_active) {
            return _status;
        }
        bool consumed                    = false;
        const lhal_if_v2_status_t end_st = _display.endAccess(&consumed);
        _status                          = end_st;
        if (consumed) {
            _active = false;
        }
        return end_st;
    }

private:
    DisplayHandle _display;
    lhal_if_v2_status_t _status;
    bool _active;
};

}  // namespace lhal_if::v2

#endif  // LHAL_IF_V2_IMAGE_DISPLAY_HPP_
