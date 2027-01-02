// SPDX-License-Identifier: MIT
//
// Generic framebuffer wrapper exposing `align_x = 1, align_y = 1` and
// `EXT_DIRECT_FB` over a display whose native transfer requires coarser
// alignment (e.g. CO5300 QSPI `align_x = 2, align_y = 1`).
// On `flush()`, dirty rectangles are expanded outward to the target's
// `(align_x, align_y)` grid without shifting pixels or needing guard columns,
// provided `width % align_x == 0` and `height % align_y == 0`.
#ifndef LHAL_V2_HAL_DISPLAY_ALIGNED_FRAMEBUFFER_HPP_
#define LHAL_V2_HAL_DISPLAY_ALIGNED_FRAMEBUFFER_HPP_

#include "framebuffer.hpp"

#include <cstdint>

namespace lhal::v2::display {

class AlignedFramebufferDisplay {
public:
    constexpr AlignedFramebufferDisplay() noexcept = default;
    ~AlignedFramebufferDisplay() noexcept
    {
        end();
    }
    AlignedFramebufferDisplay(const AlignedFramebufferDisplay&)            = delete;
    AlignedFramebufferDisplay& operator=(const AlignedFramebufferDisplay&) = delete;

    /// Bind a caller-owned framebuffer covering `target`'s full dimensions and
    /// native pixel format. `target` and `buffer` must outlive this wrapper.
    [[nodiscard]] lhal_if_v2_status_t begin(lhal_if::v2::DisplayHandle target, void* buffer,
                                            int32_t stride_bytes = 0) noexcept
    {
        if (!target.valid() || buffer == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        lhal_if_v2_display_info_t tinfo{};
        const auto info_rc = target.getInfo(tinfo);
        if (info_rc != LHAL_IF_V2_OK) {
            return info_rc;
        }
        if (tinfo.width == 0u || tinfo.height == 0u || tinfo.native_format == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint16_t ax = (tinfo.align_x != 0u) ? tinfo.align_x : 1u;
        const uint16_t ay = (tinfo.align_y != 0u) ? tinfo.align_y : 1u;
        if ((tinfo.width % ax) != 0u || (tinfo.height % ay) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_row = lhal_if_v2_pixel_row_bytes(tinfo.native_format, tinfo.width);
        if (min_row == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const int32_t resolved_stride = (stride_bytes != 0) ? stride_bytes : static_cast<int32_t>(min_row);
        const auto fb_rc = _fb.begin(buffer, tinfo.width, tinfo.height, tinfo.native_format, resolved_stride);
        if (fb_rc != LHAL_IF_V2_OK) {
            return fb_rc;
        }

        _target       = target;
        _buffer       = static_cast<uint8_t*>(buffer);
        _stride_bytes = resolved_stride;
        _info         = tinfo;
        _align_x      = ax;
        _align_y      = ay;
        _token        = nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token        = 0u;
        _target       = lhal_if::v2::DisplayHandle{};
        _buffer       = nullptr;
        _stride_bytes = 0;
        _info         = {};
        _align_x      = 1u;
        _align_y      = 1u;
        _fb.end();
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) return lhal_if::v2::DisplayHandle{};
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

    bool hasDirtyRect() const noexcept
    {
        return _fb.hasDirtyRect();
    }

    lhal_if_v2_image_rect_t dirtyRect() const noexcept
    {
        return _fb.dirtyRect();
    }

private:
    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _target.valid() && _buffer != nullptr;
    }

    lhal_if::v2::DisplayHandle fbHandle() noexcept
    {
        return _fb.handle();
    }

    static bool rectCovers(const lhal_if_v2_image_rect_t& outer, const lhal_if_v2_image_rect_t& inner) noexcept
    {
        return outer.x <= inner.x && outer.y <= inner.y &&
               (static_cast<uint32_t>(outer.x) + outer.w >= static_cast<uint32_t>(inner.x) + inner.w) &&
               (static_cast<uint32_t>(outer.y) + outer.h >= static_cast<uint32_t>(inner.y) + inner.h);
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if (out == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        uint32_t caps = LHAL_IF_V2_DISPLAY_CAP_READ | LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB;
        if (self->_target.extPower() != nullptr) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_POWER;
        }
        out->width         = self->_info.width;
        out->height        = self->_info.height;
        out->native_format = self->_info.native_format;
        out->caps          = caps;
        out->align_x       = 1u;
        out->align_y       = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto h = self->fbHandle();
        return h.raw.ops->write_rect(h.raw.ctx, h.raw.token, dst_x, dst_y, src, flags);
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t src_x, uint16_t src_y,
                                          const lhal_if_v2_image_view_t* dst) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto h = self->fbHandle();
        return h.raw.ops->read_rect(h.raw.ctx, h.raw.token, src_x, src_y, dst);
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto h = self->fbHandle();
        return h.raw.ops->fill_rect(h.raw.ctx, h.raw.token, rect, raw_color, flags);
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                       uint32_t timeout_us, uint32_t flags) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_fb.isLocked()) {
            return LHAL_IF_V2_BUSY;
        }
        if ((flags & LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT) != 0u) {
            return self->_target.flush(nullptr, timeout_us, flags);
        }
        lhal_if_v2_image_rect_t src_rect{};
        if (rect != nullptr) {
            if (rect->w == 0u || rect->h == 0u) return LHAL_IF_V2_OK;
            if (static_cast<uint32_t>(rect->x) + rect->w > self->_info.width ||
                static_cast<uint32_t>(rect->y) + rect->h > self->_info.height) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
            src_rect = *rect;
        } else if (self->_fb.hasDirtyRect()) {
            src_rect = self->_fb.dirtyRect();
        } else {
            return LHAL_IF_V2_OK;
        }

        const uint16_t ax0 = static_cast<uint16_t>((src_rect.x / self->_align_x) * self->_align_x);
        const uint16_t ay0 = static_cast<uint16_t>((src_rect.y / self->_align_y) * self->_align_y);
        const uint32_t ax1_excl =
            ((static_cast<uint32_t>(src_rect.x) + src_rect.w + self->_align_x - 1u) / self->_align_x) * self->_align_x;
        const uint32_t ay1_excl =
            ((static_cast<uint32_t>(src_rect.y) + src_rect.h + self->_align_y - 1u) / self->_align_y) * self->_align_y;
        const uint16_t aw = static_cast<uint16_t>(ax1_excl - ax0);
        const uint16_t ah = static_cast<uint16_t>(ay1_excl - ay0);

        const lhal_if_v2_image_const_view_t view = {
            self->_buffer, self->_info.native_format, self->_stride_bytes, aw, ah, ax0, ay0,
        };
        const auto tr          = self->_target.raw;
        lhal_if_v2_status_t st = tr.ops->write_rect(tr.ctx, tr.token, ax0, ay0, &view, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        st = self->_target.flush(nullptr, timeout_us, flags);
        if (st == LHAL_IF_V2_OK) {
            if (rect == nullptr || (self->_fb.hasDirtyRect() && rectCovers(src_rect, self->_fb.dirtyRect()))) {
                self->_fb.clearDirtyRect();
            }
        }
        return st;
    }

    static lhal_if_v2_status_t opLockFb(void* ctx, uint64_t token, lhal_if_v2_image_view_t* out_view,
                                        uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto h   = self->fbHandle();
        const auto* ex = h.extDirectFb();
        if (ex == nullptr || ex->lock_fb == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return ex->lock_fb(h.raw.ctx, h.raw.token, out_view, timeout_us);
    }

    static lhal_if_v2_status_t opUnlockFb(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* dirty) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto h   = self->fbHandle();
        const auto* ex = h.extDirectFb();
        if (ex == nullptr || ex->unlock_fb == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return ex->unlock_fb(h.raw.ctx, h.raw.token, dirty);
    }

    static lhal_if_v2_status_t opSetPower(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto* pw = self->_target.extPower();
        if (pw == nullptr || pw->set_power == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return pw->set_power(self->_target.raw.ctx, self->_target.raw.token, on);
    }

    static lhal_if_v2_status_t opSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto* pw = self->_target.extPower();
        if (pw == nullptr || pw->set_brightness == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return pw->set_brightness(self->_target.raw.ctx, self->_target.raw.token, level);
    }

    static lhal_if_v2_status_t opGetBrightness(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if (out_level == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        const auto* pw = self->_target.extPower();
        if (pw == nullptr || pw->get_brightness == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return pw->get_brightness(self->_target.raw.ctx, self->_target.raw.token, out_level);
    }

    static lhal_if_v2_status_t opSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        const auto* pw = self->_target.extPower();
        if (pw == nullptr || pw->set_sleep == nullptr) return LHAL_IF_V2_UNSUPPORTED;
        return pw->set_sleep(self->_target.raw.ctx, self->_target.raw.token, sleep);
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<AlignedFramebufferDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return nullptr;
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB) return &kExtDirectFb;
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER && self->_target.extPower() != nullptr) return &kExtPower;
        return nullptr;
    }

    static constexpr lhal_if_v2_display_ext_direct_fb_t kExtDirectFb = {
        opLockFb,
        opUnlockFb,
    };

    static constexpr lhal_if_v2_display_ext_power_t kExtPower = {
        opSetPower,
        opSetSleep,
        opSetBrightness,
        opGetBrightness,
    };

    static constexpr lhal_if_v2_display_ops_t kOps = {
        opGetInfo, opWriteRect, opReadRect, opFillRect, opFlush, opQueryExt, nullptr, nullptr,
    };

    lhal_if::v2::DisplayHandle _target{};
    FramebufferDisplay _fb{};
    uint8_t* _buffer      = nullptr;
    int32_t _stride_bytes = 0;
    lhal_if_v2_display_info_t _info{};
    uint16_t _align_x = 1u;
    uint16_t _align_y = 1u;
    uint64_t _token   = 0u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_ALIGNED_FRAMEBUFFER_HPP_
