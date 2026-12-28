// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the C-ABI in <lhal_if/v2/image/blitter.h>.
// Shared byte-identically across all HAL distributions; vendor namespaces
// re-export these types via `using lhal_if::v2::BlitterHandle;` etc.
#ifndef LHAL_IF_V2_IMAGE_BLITTER_HPP_
#define LHAL_IF_V2_IMAGE_BLITTER_HPP_

#include "blitter.h"
#if !defined(LHAL_IF_V2_BLITTER_ABI_ID) || (LHAL_IF_V2_BLITTER_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/blitter.h included"
#endif

#include "display.hpp"

#include <stdint.h>

namespace lhal_if::v2 {

/// Settings for `BlitterHandle::compose()`. The default draws with the alpha of the source.
/// Each function returns a changed copy:
/// `ComposeParams{}.colorKey(0xF81Fu).transform(LHAL_IF_V2_BLITTER_FLAG_MIRROR_X)`.
struct ComposeParams {
    lhal_if_v2_compose_params_t raw{};

    /// 0 draws nothing, 255 keeps the alpha of the source.
    [[nodiscard]] constexpr ComposeParams opacity(uint8_t value) const noexcept
    {
        ComposeParams p = *this;
        p.raw.opacity   = value;
        p.raw.flags |= LHAL_IF_V2_COMPOSE_FLAG_OPACITY;
        return p;
    }
    /// Raw source pixel that is not drawn, first byte in the lowest bits like `fillRect()`:
    /// magenta is 0xF81F for RGB565_LE and 0x1FF8 for RGB565_BE. Alpha bits must match too.
    [[nodiscard]] constexpr ComposeParams colorKey(uint32_t raw_color) const noexcept
    {
        ComposeParams p = *this;
        p.raw.color_key = raw_color;
        p.raw.flags |= LHAL_IF_V2_COMPOSE_FLAG_COLOR_KEY;
        return p;
    }
    /// Adds `LHAL_IF_V2_BLITTER_FLAG_ROT_*` / `MIRROR_*` flags.
    [[nodiscard]] constexpr ComposeParams transform(uint32_t blitter_flags) const noexcept
    {
        ComposeParams p = *this;
        p.raw.flags |= blitter_flags;
        return p;
    }
};

/// Non-owning C++ wrapper around `lhal_if_v2_blitter_handle_t`.
class BlitterHandle {
public:
    constexpr BlitterHandle() noexcept = default;
    constexpr BlitterHandle(lhal_if_v2_blitter_handle_t h) noexcept : _h{h}
    {
    }

    constexpr bool valid() const noexcept
    {
        return _h.ops != nullptr && _h.token != 0u && _h.ops->get_info != nullptr && _h.ops->blit != nullptr;
    }
    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    constexpr lhal_if_v2_blitter_handle_t raw() const noexcept
    {
        return _h;
    }

    lhal_if_v2_status_t getInfo(lhal_if_v2_blitter_info_t& out) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return _h.ops->get_info(_h.ctx, _h.token, &out);
    }

    lhal_if_v2_status_t blit(const ImageView& dst, const ImageConstView& src,
                             uint32_t flags = LHAL_IF_V2_BLITTER_FLAG_NONE) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return _h.ops->blit(_h.ctx, _h.token, &dst.raw, &src.raw, flags);
    }

    lhal_if_v2_status_t fillRect(const ImageView& dst, uint32_t raw_color,
                                 uint32_t flags = LHAL_IF_V2_BLITTER_FLAG_NONE) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (_h.ops->fill_rect == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return _h.ops->fill_rect(_h.ctx, _h.token, &dst.raw, raw_color, flags);
    }

    const void* queryExt(uint32_t ext_id) const noexcept
    {
        if (!valid() || _h.ops->query_ext == nullptr) {
            return nullptr;
        }
        return _h.ops->query_ext(_h.ctx, _h.token, ext_id);
    }

    const lhal_if_v2_blitter_ext_async_t* extAsync() const noexcept
    {
        const auto* ext = static_cast<const lhal_if_v2_blitter_ext_async_t*>(queryExt(LHAL_IF_V2_BLITTER_EXT_ASYNC));
        if (ext == nullptr || ext->submit_blit == nullptr || ext->wait_idle == nullptr) {
            return nullptr;
        }
        return ext;
    }

    const lhal_if_v2_blitter_ext_compose_t* extCompose() const noexcept
    {
        const auto* ext =
            static_cast<const lhal_if_v2_blitter_ext_compose_t*>(queryExt(LHAL_IF_V2_BLITTER_EXT_COMPOSE));
        return (ext == nullptr || ext->compose == nullptr) ? nullptr : ext;
    }

    /// Draws `src` over `dst`. `LHAL_IF_V2_UNSUPPORTED` means nothing was drawn: either the
    /// provider has no composition (`extCompose()` is null; `CpuBlitter` offers it through
    /// `handleWithCompose()`), or not for these formats, sizes or flags.
    lhal_if_v2_status_t compose(const ImageView& dst, const ImageConstView& src,
                                const ComposeParams& params = {}) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        const auto* ext = extCompose();
        if (ext == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return ext->compose(_h.ctx, _h.token, &dst.raw, &src.raw, &params.raw);
    }

    lhal_if_v2_status_t submitBlit(const ImageView& dst, const ImageConstView& src,
                                   uint32_t flags = LHAL_IF_V2_BLITTER_FLAG_NONE) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        const auto* ext = extAsync();
        if (ext == nullptr || ext->submit_blit == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return ext->submit_blit(_h.ctx, _h.token, &dst.raw, &src.raw, flags);
    }

    lhal_if_v2_status_t waitIdle(uint32_t timeout_us = UINT32_MAX) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        const auto* ext = extAsync();
        if (ext == nullptr || ext->wait_idle == nullptr) {
            return LHAL_IF_V2_OK;
        }
        return ext->wait_idle(_h.ctx, _h.token, timeout_us);
    }

private:
    lhal_if_v2_blitter_handle_t _h{nullptr, nullptr, 0u};
};

}  // namespace lhal_if::v2

#endif /* LHAL_IF_V2_IMAGE_BLITTER_HPP_ */
