// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_HAL_INPUT_TOUCH_HPP_
#define LHAL_V2_HAL_INPUT_TOUCH_HPP_
#include "../../../../lhal_if/v2/input/touch.hpp"
#include <atomic>
#include <utility>

namespace lhal::v2::input {
using lhal_if::v2::isTouchContact;
using lhal_if::v2::isTouchHover;
using lhal_if::v2::TouchPanelHandle;

struct TouchAxisConfig {
    bool swap_xy  = false;
    bool mirror_x = false;
    bool mirror_y = false;
};

/// Allocates a process-wide non-zero generation token for touch providers.
/// Shares generations across all providers, including objects rebuilt at the
/// same address. Uses a 32-bit atomic to avoid libatomic 64-bit link
/// dependencies on 32-bit MCUs.
inline uint64_t nextTouchToken() noexcept
{
    static std::atomic<uint32_t> counter{1u};
    uint32_t token = counter.fetch_add(1u, std::memory_order_relaxed);
    if (token == 0u) token = counter.fetch_add(1u, std::memory_order_relaxed);
    return static_cast<uint64_t>(token);
}

namespace detail {
constexpr uint32_t nextTouchSequence(uint32_t seq) noexcept
{
    return seq == UINT32_MAX ? 1u : seq + 1u;
}
}  // namespace detail

// Single-task synchronous CRTP provider. Derived supplies public noexcept
// readRaw(points, capacity, count), writing complete points within capacity.
// Return native coordinates. OK means a new observation. Reserve WOULD_BLOCK
// for no new sample (map bus WOULD_BLOCK to BUSY). Never return positive codes,
// INVALID_ARGUMENT, BUFFER_OVERFLOW or CLOSED. Do not reenter begin() or end().
// Contacts have size >= 1 and pressure >= 1 (1 if unmeasured, and a measured 0
// is raised to 1). Hover (FLAG_HOVER) and lift-up points have both at 0.
// Report native values without saturating at max_size / max_pressure.
// An optional public noexcept queryExtRaw(id) returns tables whose callbacks receive Derived*
// as ctx and must validate the token via accepts(). Handles borrow this object.
template <class Derived, uint16_t MaxPoints>
class TouchDevice {
    static_assert(MaxPoints > 0, "A panel must support at least one point");

public:
    TouchDevice(const TouchDevice&)            = delete;
    TouchDevice& operator=(const TouchDevice&) = delete;

    // Supply raw panel ranges before applying axis. max_size and max_pressure
    // are scale references and must be >= 1, exactly 1 without the matching
    // CAP bit. A zero is rejected, not normalized, so a provider that never
    // declared a scale cannot pass as a binary one.
    lhal_if_v2_status_t begin(lhal_if_v2_touch_panel_info_t info, TouchAxisConfig axis = {}) noexcept
    {
        if (!info.max_points || info.max_points > MaxPoints || info.min_x > info.max_x || info.min_y > info.max_y)
            return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!info.max_size || !info.max_pressure) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE) && info.max_size != 1) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_PRESSURE) && info.max_pressure != 1)
            return LHAL_IF_V2_INVALID_ARGUMENT;
        if (axis.swap_xy) {
            std::swap(info.min_x, info.min_y);
            std::swap(info.max_x, info.max_y);
        }
        info.reserved  = 0;
        _info          = info;
        _axis          = axis;
        _frame         = {};
        _pending_empty = false;
        _token         = nextTouchToken();
        return LHAL_IF_V2_OK;
    }
    void end() noexcept
    {
        _token = 0;
    }
    // Reacquire after each begin(). Earlier handles, including those obtained
    // before begin() or after end(), never become live again.
    TouchPanelHandle handle() noexcept
    {
        static constexpr lhal_if_v2_touch_panel_ops_t ops{getInfo, read, queryExt};
        return lhal_if_v2_touch_panel_handle_t{static_cast<Derived*>(this), &ops, _token};
    }
    bool accepts(uint64_t token) const noexcept
    {
        return token != 0 && token == _token;
    }

protected:
    // Bus contention is not an idle panel. Reserve preflight errors for
    // the touch handle and its arguments, including extension callbacks.
    static lhal_if_v2_status_t normalizeBusStatus(lhal_if_v2_status_t status) noexcept
    {
        if (status == LHAL_IF_V2_WOULD_BLOCK) return LHAL_IF_V2_BUSY;
        if (status > 0 || status == LHAL_IF_V2_CLOSED || status == LHAL_IF_V2_INVALID_ARGUMENT ||
            status == LHAL_IF_V2_BUFFER_OVERFLOW)
            return LHAL_IF_V2_IO_ERROR;
        return status;
    }

    // Publish a release across sleep, power transitions or controller reset.
    void publishEmpty() noexcept
    {
        _frame         = {detail::nextTouchSequence(_frame.seq), 0u, 0u};
        _pending_empty = true;
    }
    TouchDevice() noexcept = default;
    ~TouchDevice()
    {
        end();
    }
    const void* queryExtRaw(uint32_t) noexcept
    {
        return nullptr;
    }

private:
    static lhal_if_v2_status_t getInfo(void* ctx, uint64_t token, lhal_if_v2_touch_panel_info_t* out) noexcept
    {
        auto* self        = static_cast<Derived*>(ctx);
        TouchDevice* base = self;
        if (!base || !base->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!out) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out = base->_info;
        return LHAL_IF_V2_OK;
    }
    static const void* queryExt(void* ctx, uint64_t token, uint32_t id) noexcept
    {
        auto* self        = static_cast<Derived*>(ctx);
        TouchDevice* base = self;
        return base && base->accepts(token) ? self->queryExtRaw(id) : nullptr;
    }
    static lhal_if_v2_status_t read(void* ctx, uint64_t token, lhal_if_v2_touch_point_t* points, uint16_t capacity,
                                    lhal_if_v2_touch_frame_t* frame) noexcept
    {
        auto* self        = static_cast<Derived*>(ctx);
        TouchDevice* base = self;
        if (!base || !base->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!frame || (capacity && !points)) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (capacity < base->_info.max_points) return LHAL_IF_V2_BUFFER_OVERFLOW;
        return base->poll(points, *frame);
    }

    void orient(lhal_if_v2_touch_point_t& p) const noexcept
    {
        // Swap first, then reflect about the reported inclusive intervals without clipping.
        if (_axis.swap_xy) std::swap(p.x, p.y);
        if (_axis.mirror_x) p.x = static_cast<int32_t>(_info.min_x + (int64_t(_info.max_x) - p.x));
        if (_axis.mirror_y) p.y = static_cast<int32_t>(_info.min_y + (int64_t(_info.max_y) - p.y));
    }

    lhal_if_v2_status_t poll(lhal_if_v2_touch_point_t* points, lhal_if_v2_touch_frame_t& frame) noexcept
    {
        // Deliver the reset boundary before a new contact can overwrite it.
        if (_pending_empty) {
            _pending_empty = false;
            frame          = _frame;
            return LHAL_IF_V2_OK;
        }
        // With no saved points, stage internally so an initial WOULD_BLOCK
        // leaves the caller's buffer untouched. Otherwise protect the snapshot.
        auto* staging     = _frame.count ? points : _snapshot;
        auto* destination = _frame.count ? _snapshot : points;
        uint16_t count    = 0;
        const auto status = static_cast<Derived*>(this)->readRaw(staging, _info.max_points, count);
        if (status == LHAL_IF_V2_OK) {
            if (count > _info.max_points) return LHAL_IF_V2_IO_ERROR;
            for (uint16_t i = 0; i < count; ++i) {
                orient(staging[i]);
                destination[i] = staging[i];
            }
            _frame = {detail::nextTouchSequence(_frame.seq), count, 0};
        } else if (status == LHAL_IF_V2_WOULD_BLOCK) {
            for (uint16_t i = 0; i < _frame.count; ++i) points[i] = _snapshot[i];
        } else {
            return normalizeBusStatus(status);
        }
        frame = _frame;
        return LHAL_IF_V2_OK;
    }
    uint64_t _token     = 0;
    bool _pending_empty = false;
    TouchAxisConfig _axis{};
    lhal_if_v2_touch_panel_info_t _info{};
    lhal_if_v2_touch_frame_t _frame{};
    lhal_if_v2_touch_point_t _snapshot[MaxPoints]{};
};
}  // namespace lhal::v2::input
#endif
