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
