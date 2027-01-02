// SPDX-License-Identifier: MIT
#pragma once
#include <lhal/v2/hal/display/brightness.hpp>
#include <lhal_if/v2/audio/input.hpp>
#include <lhal_if/v2/audio/output.hpp>
#include <lhal_if/v2/image/display.hpp>
#include <lhal_if/v2/input/touch.hpp>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::boards {
enum class ProbeResult : uint8_t { NoMatch, Match, Indeterminate };
// Ok and a succeeded board begin() indicate platform initialization only.
// Check displayCount(), panelState() (display) and touchPanelState() for device availability.
// Parameterless begin() starts the default local Hal if unbound; begin(Hal&) and
// candidate boards' probe(Hal&) borrow an already-connected local Hal and reject
// unbound, ending, or external bindings before I/O without stopping an active board.
// end() never closes the Hal. If a board-created bus cannot be closed during end()
// (e.g. another caller still holds an active Access), a concrete board retries closing
// it on a subsequent end(), begin(), or destruction; any bus still busy at destruction
// (or on AutoBoard::end(), which destroys the concrete board) must be recovered by
// Hal::end() or by closing a retained handle. At most one board may be active
// on a given Hal at a time, and the Hal must outlive the board or remain alive until end().
enum class AutoDetectStatus : uint8_t {
    NotRun,
    Ok,
    NotFound,
    Ambiguous,
    Indeterminate,
    InitFailed,
    NotConnected,
    UnsupportedBinding,
};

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

/// Optional startup preferences passed to `AutoBoard::begin(...)` or concrete boards.
/// Boards that do not support a preference (for example, SPI panels without
/// multi-framebuffer support) ignore it and use their normal configuration.
struct BoardOptions {
    /// Requested display frame buffer count for multi-framebuffer panels (e.g. MIPI-DSI).
    /// `0` or `1` selects the default single-buffer mode (writes persist across frames).
    /// `2` or `3` selects double/triple buffering (callers must redraw the full frame or
    /// track dirty regions across frames). Values above a panel's hardware limit are
    /// rejected with `INVALID_ARGUMENT`.
    uint8_t frame_buffer_count = 1u;

    /// Enable VSYNC pacing for multi-framebuffer displays (`frame_buffer_count >= 2`).
    /// Ignored when `frame_buffer_count <= 1`.
    bool vsync_wait = false;

    constexpr BoardOptions& setFrameBufferCount(uint8_t count) & noexcept
    {
        frame_buffer_count = count;
        return *this;
    }
    constexpr BoardOptions setFrameBufferCount(uint8_t count) && noexcept
    {
        frame_buffer_count = count;
        return *this;
    }

    constexpr BoardOptions& setVsyncWait(bool enable) & noexcept
    {
        vsync_wait = enable;
        return *this;
    }
    constexpr BoardOptions setVsyncWait(bool enable) && noexcept
    {
        vsync_wait = enable;
        return *this;
    }
};

/// Numeric board identifier matching canonical M5Stack board IDs (0 = unknown).
using BoardId                            = uint16_t;
inline constexpr BoardId kBoardIdUnknown = 0u;

enum class PmicKind : uint8_t { Unknown = 0, Axp192, Axp2101, Pm1 };
/// `Ili9342Default` covers ILI9342 panels that did not respond to the E read-back key.
enum class PanelKind : uint8_t {
    Unknown = 0,
    Ili9342Default,
    Ili9342E,
    St7102,
    Co5300,
    Ili9881c,
    St7123,
    St7121,
};

// Each supported board has one panel, one optional backlight, and one optional touch controller.
// Slot diagnostics remain available even if discovery omits a device.
class BoardDevices {
public:
    BoardId boardId() const noexcept
    {
        return board_id_;
    }
    PmicKind pmicKind() const noexcept
    {
        return pmic_kind_;
    }
    PanelKind panelKind() const noexcept
    {
        return panel_kind_;
    }
    size_t displayCount() const noexcept
    {
        return display_.valid() ? 1 : 0;
    }
    lhal_if::v2::DisplayHandle display(size_t i) const noexcept
    {
        return i == 0 ? display_ : lhal_if::v2::DisplayHandle{};
    }
    // Board-level wiring helper. After a display is initialized, prefer
    // `display(i).extPower()` (outside any begin_access/end_access scope, from
    // the drawing task) for normal brightness control so OLEDs and LCDs share
    // one contract.
    size_t brightnessCount() const noexcept
    {
        return brightness_.valid() ? 1 : 0;
    }
    display::BrightnessHandle brightness(size_t i) const noexcept
    {
        return i == 0 ? brightness_ : display::BrightnessHandle{};
    }
    display::BrightnessHandle brightnessForDisplay(size_t i) const noexcept
    {
        return (i == 0 && display_.valid()) ? brightness_ : display::BrightnessHandle{};
    }
    size_t touchPanelCount() const noexcept
    {
        return touch_handle_.valid() ? 1 : 0;
    }
    lhal_if::v2::TouchPanelHandle touchPanel(size_t i) const noexcept
    {
        return i == 0 ? touch_handle_ : lhal_if::v2::TouchPanelHandle{};
    }
    // The index k in touchPanel(k) is not guaranteed to match a display index.
    // Use touchPanelForDisplay(i) to get the primary touch panel for display(i),
    // or an invalid handle if either is unavailable.
    lhal_if::v2::TouchPanelHandle touchPanelForDisplay(size_t i) const noexcept
    {
        return (i == 0 && display_.valid()) ? touch_handle_ : lhal_if::v2::TouchPanelHandle{};
    }
    SlotState panelState() const noexcept
    {
        return panel_state_;
    }
    SlotState touchPanelState() const noexcept
    {
        return touch_state_;
    }
    size_t audioOutCount() const noexcept
    {
        return audio_out_.valid() ? 1 : 0;
    }
    lhal_if::v2::AudioOutHandle audioOut(size_t i) const noexcept
    {
        return i == 0 ? audio_out_ : lhal_if::v2::AudioOutHandle{};
    }
    size_t audioInCount() const noexcept
    {
        return audio_in_.valid() ? 1 : 0;
    }
    lhal_if::v2::AudioInHandle audioIn(size_t i) const noexcept
    {
        return i == 0 ? audio_in_ : lhal_if::v2::AudioInHandle{};
    }
    SlotState audioOutState() const noexcept
    {
        return audio_out_state_;
    }
    SlotState audioInState() const noexcept
    {
        return audio_in_state_;
    }
    const char* lastError() const noexcept
    {
        return last_error_;
    }

protected:
    BoardId board_id_     = kBoardIdUnknown;
    PmicKind pmic_kind_   = PmicKind::Unknown;
    PanelKind panel_kind_ = PanelKind::Unknown;
    lhal_if::v2::DisplayHandle display_{};
    display::BrightnessHandle brightness_{};
    lhal_if::v2::TouchPanelHandle touch_handle_{};
    lhal_if::v2::AudioOutHandle audio_out_{};
    lhal_if::v2::AudioInHandle audio_in_{};
    SlotState panel_state_     = SlotState::NotStarted;
    SlotState touch_state_     = SlotState::NotStarted;
    SlotState audio_out_state_ = SlotState::NotStarted;
    SlotState audio_in_state_  = SlotState::NotStarted;
    char last_error_[128]{};
};
}  // namespace lhal::v2::boards
