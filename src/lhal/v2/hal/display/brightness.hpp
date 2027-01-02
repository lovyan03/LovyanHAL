// SPDX-License-Identifier: MIT
//
// Brightness of a display, independent of what makes the light and of the display instance.
#ifndef LHAL_V2_HAL_DISPLAY_BRIGHTNESS_HPP_
#define LHAL_V2_HAL_DISPLAY_BRIGHTNESS_HPP_

#include "../../../../lhal_if/v2/common.h"

#include <atomic>
#include <cstdint>

namespace lhal::v2::display {

/// Allocates a process-wide non-zero generation token for display, blitter, and
/// brightness providers. Uses a 32-bit atomic counter to avoid 64-bit libatomic
/// dependencies on 32-bit MCUs, skipping zero on wraparound.
inline uint64_t nextToken() noexcept
{
    static std::atomic<uint32_t> counter{1u};
    uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
    if (v == 0u) {
        v = counter.fetch_add(1u, std::memory_order_relaxed);
    }
    return static_cast<uint64_t>(v);
}

/// Function table for a brightness provider bound to a `BrightnessHandle`.
/// Any non-zero `token` may be used to invalidate handles after provider `end()`.
/// Providers must outlive all calls made through issued handles.
struct BrightnessOps {
    lhal_if_v2_status_t (*set_level)(void* ctx, uint64_t token, uint16_t level) noexcept      = nullptr;
    lhal_if_v2_status_t (*get_level)(void* ctx, uint64_t token, uint16_t* out_level) noexcept = nullptr;
};

/// Non-owning value handle for wiring a brightness source (`0..65535`) during board and driver
/// assembly (for example, keeping an independent backlight off across power-up, reset, and failure
/// cleanup, or injecting it into a display provider). It is the same whether a backlight (GPIO, PWM
/// or power IC) or the panel itself (OLED) makes the light.
///
/// Once a display is initialized, callers should control brightness through
/// `DisplayHandle::extPower()` (outside any `begin_access()`/`end_access()` scope, from the drawing
/// task) so OLED and LCD panels share one contract.
///
/// Not synchronized. `EXT_POWER::set_brightness()` / `get_brightness()` of the display reach the
/// same output, so make all calls through either way, and `begin()` / `end()` of the board, from
/// one task or under one lock. An OLED shares its bus device with drawing: use the drawing task there.
class BrightnessHandle {
public:
    constexpr BrightnessHandle() noexcept = default;
    constexpr BrightnessHandle(void* ctx_, const BrightnessOps* ops_, uint64_t token_) noexcept
        : ctx(ctx_), ops(ops_), token(token_)
    {
    }

    constexpr bool valid() const noexcept
    {
        return ctx != nullptr && ops != nullptr && ops->set_level != nullptr && token != 0u;
    }

    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    lhal_if_v2_status_t setLevel(uint16_t level) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return ops->set_level(ctx, token, level);
    }

    /// Convenience wrapper over `setLevel()`. Does not remember the previous
    /// brightness; pass the value saved from `getLevel()` as `on_level` to restore it.
    lhal_if_v2_status_t setEnabled(bool on, uint16_t on_level = 65535u) const noexcept
    {
        return setLevel(on ? on_level : 0u);
    }

    /// Returns the initial level or the last requested level whose set succeeded.
    lhal_if_v2_status_t getLevel(uint16_t& out) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (ops->get_level == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return ops->get_level(ctx, token, &out);
    }

    void* ctx                = nullptr;
    const BrightnessOps* ops = nullptr;
    uint64_t token           = 0u;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_BRIGHTNESS_HPP_
