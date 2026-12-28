// SPDX-License-Identifier: MIT
#pragma once
#include <lhal_if/v2/image/display.hpp>
#include <lhal_if/v2/input/touch.hpp>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::boards {
enum class ProbeResult : uint8_t { NoMatch, Match, Indeterminate };
// Ok and a succeeded board begin() indicate platform initialization only.
// Check displayCount(), panelState() and touchState() for device availability.
// The supplied Hal must outlive the board or remain alive until end().
enum class AutoDetectStatus : uint8_t { NotRun, Ok, NotFound, Ambiguous, Indeterminate, InitFailed };

template <class... Boards>
struct BoardList {};
namespace detail {
template <class... Lists>
struct Join;
template <class... B>
struct Join<BoardList<B...>> {
    using type = BoardList<B...>;
};
template <class... A, class... B, class... Rest>
struct Join<BoardList<A...>, BoardList<B...>, Rest...> : Join<BoardList<A..., B...>, Rest...> {};
}  // namespace detail
template <class... Lists>
using ConcatBoardLists = typename detail::Join<BoardList<>, Lists...>::type;

enum class SlotState : uint8_t { NotStarted, Failed, Ready };

// Each supported board has one panel and one optional touch controller.
// Slot diagnostics remain available even if discovery omits a device.
class BoardDevices {
public:
    size_t displayCount() const noexcept
    {
        return display_.valid() ? 1 : 0;
    }
    lhal_if::v2::DisplayHandle display(size_t i) const noexcept
    {
        return i == 0 ? display_ : lhal_if::v2::DisplayHandle{};
    }
    size_t touchCount() const noexcept
    {
        return touch_handle_.valid() ? 1 : 0;
    }
    lhal_if::v2::TouchHandle touch(size_t i) const noexcept
    {
        return i == 0 ? touch_handle_ : lhal_if::v2::TouchHandle{};
    }
    // The index k in touch(k) is not guaranteed to match a display index.
    // Use touchForDisplay(i) to get the primary touch input for display(i),
    // or an invalid handle if either is unavailable.
    lhal_if::v2::TouchHandle touchForDisplay(size_t i) const noexcept
    {
        return (i == 0 && display_.valid()) ? touch_handle_ : lhal_if::v2::TouchHandle{};
    }
    SlotState panelState() const noexcept
    {
        return panel_state_;
    }
    SlotState touchState() const noexcept
    {
        return touch_state_;
    }
    const char* lastError() const noexcept
    {
        return last_error_;
    }

protected:
    lhal_if::v2::DisplayHandle display_{};
    lhal_if::v2::TouchHandle touch_handle_{};
    SlotState panel_state_ = SlotState::NotStarted;
    SlotState touch_state_ = SlotState::NotStarted;
    char last_error_[128]{};
};
}  // namespace lhal::v2::boards
