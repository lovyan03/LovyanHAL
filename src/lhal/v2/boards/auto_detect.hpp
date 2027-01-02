// SPDX-License-Identifier: MIT
#pragma once
#include "board.hpp"
#include "board_support.hpp"
#include <lhal/v2/hal/hal_core.hpp>
#include <algorithm>
#include <new>
#include <type_traits>

namespace lhal::v2::boards {
template <class List>
class AutoBoard;

// Candidates publicly derive from BoardDevices, are default constructible,
// and provide static probe(Hal&), result_t<void> begin(Hal&), end() and name().
// Handles may only be used while their board is alive.
// The selected type stays fixed across restarts on the same locally bound Hal
// instance (to switch to a different Hal instance, construct a new AutoBoard).
// Parameterless begin() starts the default local Hal if unbound; begin(Hal&)
// borrows an already-connected local Hal without connecting it. Calls rejected
// by binding or Hal-identity checks return without calling end() on an active
// board. end() never closes the Hal.
template <class... Boards>
class AutoBoard<BoardList<Boards...>> {
    static_assert((std::is_base_of_v<BoardDevices, Boards> && ...), "Candidates must derive from BoardDevices");

public:
    AutoBoard()                            = default;
    AutoBoard(const AutoBoard&)            = delete;
    AutoBoard& operator=(const AutoBoard&) = delete;
    ~AutoBoard()
    {
        end();
    }

    AutoDetectStatus begin()
    {
        return begin(BoardOptions{});
    }

    AutoDetectStatus begin(const BoardOptions& options)
    {
        auto& hal = getDefaultHal();
        if (start_ && bound_hal_ != &hal) {
            return rejectBeforeRestart(AutoDetectStatus::UnsupportedBinding, "Board cannot switch to a different HAL");
        }
        const auto status = detail::ensureDefaultLocalHalResult(hal);
        if (!status.has_value()) {
            return rejectHalBinding(status.error());
        }
        end();
        return beginBound(hal, options);
    }

    AutoDetectStatus begin(Hal& hal)
    {
        return begin(hal, BoardOptions{});
    }

    AutoDetectStatus begin(Hal& hal, const BoardOptions& options)
    {
        const auto status = detail::requireLocalHal(hal);
        if (!status.has_value()) {
            return rejectHalBinding(status.error());
        }
        if (start_ && bound_hal_ != &hal) {
            return rejectBeforeRestart(AutoDetectStatus::UnsupportedBinding, "Board cannot switch to a different HAL");
        }
        end();
        return beginBound(hal, options);
    }

    void end() noexcept
    {
        if (devices_) {
            auto* d  = devices_;
            devices_ = nullptr;
            destroy_(d);
        }
        error_reason_ = nullptr;
        status_       = AutoDetectStatus::NotRun;
    }
    const char* name() const noexcept
    {
        return devices_ ? name_ : "Unknown";
    }
    BoardId boardId() const noexcept
    {
        return devices_ ? devices_->boardId() : kBoardIdUnknown;
    }
    PmicKind pmicKind() const noexcept
    {
        return devices_ ? devices_->pmicKind() : PmicKind::Unknown;
    }
    PanelKind panelKind() const noexcept
    {
        return devices_ ? devices_->panelKind() : PanelKind::Unknown;
    }
    size_t displayCount() const noexcept
    {
        return devices_ ? devices_->displayCount() : 0;
    }
    auto display(size_t i) const noexcept
    {
        return devices_ ? devices_->display(i) : lhal_if::v2::DisplayHandle{};
    }
    size_t brightnessCount() const noexcept
    {
        return devices_ ? devices_->brightnessCount() : 0;
    }
    auto brightness(size_t i) const noexcept
    {
        return devices_ ? devices_->brightness(i) : display::BrightnessHandle{};
    }
    auto brightnessForDisplay(size_t i) const noexcept
    {
        return devices_ ? devices_->brightnessForDisplay(i) : display::BrightnessHandle{};
    }
    size_t touchPanelCount() const noexcept
    {
        return devices_ ? devices_->touchPanelCount() : 0;
    }
    auto touchPanel(size_t i) const noexcept
    {
        return devices_ ? devices_->touchPanel(i) : lhal_if::v2::TouchPanelHandle{};
    }
    auto touchPanelForDisplay(size_t i) const noexcept
    {
        return devices_ ? devices_->touchPanelForDisplay(i) : lhal_if::v2::TouchPanelHandle{};
    }
    SlotState panelState() const noexcept
    {
        return devices_ ? devices_->panelState() : SlotState::NotStarted;
    }
    SlotState touchPanelState() const noexcept
    {
        return devices_ ? devices_->touchPanelState() : SlotState::NotStarted;
    }
    size_t audioOutCount() const noexcept
    {
        return devices_ ? devices_->audioOutCount() : 0;
    }
    auto audioOut(size_t i) const noexcept
    {
        return devices_ ? devices_->audioOut(i) : lhal_if::v2::AudioOutHandle{};
    }
    size_t audioInCount() const noexcept
    {
        return devices_ ? devices_->audioInCount() : 0;
    }
    auto audioIn(size_t i) const noexcept
    {
        return devices_ ? devices_->audioIn(i) : lhal_if::v2::AudioInHandle{};
    }
    SlotState audioOutState() const noexcept
    {
        return devices_ ? devices_->audioOutState() : SlotState::NotStarted;
    }
    SlotState audioInState() const noexcept
    {
        return devices_ ? devices_->audioInState() : SlotState::NotStarted;
    }
    const char* lastError() const noexcept
    {
        if (error_reason_) return error_reason_;
        if (devices_) return devices_->lastError();
        switch (status_) {
            case AutoDetectStatus::Indeterminate:
                return "Board probe inconclusive";
            case AutoDetectStatus::NotFound:
                return "No matching board";
            case AutoDetectStatus::Ambiguous:
                return "Multiple matching boards";
            case AutoDetectStatus::NotConnected:
                return "HAL not connected";
            case AutoDetectStatus::UnsupportedBinding:
                return "External HAL binding not supported";
            default:
                return "";
        }
    }
    AutoDetectStatus detectStatus() const noexcept
    {
        return status_;
    }

private:
    template <class B, class = void>
    struct HasBeginWithOptions : std::false_type {};

    template <class B>
    struct HasBeginWithOptions<
        B, std::void_t<decltype(std::declval<B&>().begin(std::declval<Hal&>(), std::declval<const BoardOptions&>()))>>
        : std::true_type {};

    using Start = bool (*)(AutoBoard&, Hal&, const BoardOptions&);
    AutoDetectStatus rejectBeforeRestart(AutoDetectStatus st, const char* reason) noexcept
    {
        error_reason_ = reason;
        if (!devices_) {
            status_ = st;
        }
        return st;
    }
    AutoDetectStatus rejectHalBinding(error::error_t err) noexcept
    {
        const auto st = (err == error::error_t::UNSUPPORTED) ? AutoDetectStatus::UnsupportedBinding
                                                             : AutoDetectStatus::NotConnected;
        return rejectBeforeRestart(st, detail::localHalErrorText(err));
    }
    AutoDetectStatus beginBound(Hal& hal, const BoardOptions& options)
    {
        error_reason_ = nullptr;
        if (!start_) {
            size_t matches = 0;
            bool uncertain = false;
            Start selected = nullptr;
            (probe<Boards>(hal, matches, uncertain, selected), ...);
            if (uncertain) return status_ = AutoDetectStatus::Indeterminate;
            if (!matches) return status_ = AutoDetectStatus::NotFound;
            if (matches > 1) return status_ = AutoDetectStatus::Ambiguous;
            start_     = selected;
            bound_hal_ = &hal;
        }
        return status_ = start_(*this, hal, options) ? AutoDetectStatus::Ok : AutoDetectStatus::InitFailed;
    }
    template <class B>
    static void probe(Hal& hal, size_t& matches, bool& uncertain, Start& selected)
    {
        const auto result = B::probe(hal);
        if (result == ProbeResult::Indeterminate) uncertain = true;
        if (result != ProbeResult::Match) return;
        ++matches;
        selected = [](AutoBoard& self, Hal& h, const BoardOptions& options) {
            auto* board   = ::new (self.storage_) B{};
            self.devices_ = board;
            self.destroy_ = [](BoardDevices* p) {
                auto* b = static_cast<B*>(p);
                b->end();
                b->~B();
            };
            bool ok = false;
            if constexpr (HasBeginWithOptions<B>::value) {
                ok = board->begin(h, options).has_value();
            } else {
                (void)options;
                ok = board->begin(h).has_value();
            }
            self.name_ = board->name();
            return ok;
        };
    }
    alignas(std::max({size_t{1}, alignof(Boards)...})) unsigned char storage_[std::max({size_t{1}, sizeof(Boards)...})];
    Start start_                    = nullptr;
    const Hal* bound_hal_           = nullptr;
    void (*destroy_)(BoardDevices*) = nullptr;
    BoardDevices* devices_          = nullptr;
    const char* name_               = nullptr;
    const char* error_reason_       = nullptr;
    AutoDetectStatus status_        = AutoDetectStatus::NotRun;
};
}  // namespace lhal::v2::boards
