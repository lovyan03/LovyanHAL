// SPDX-License-Identifier: MIT
#pragma once
#include "board.hpp"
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
// The selected type stays fixed across restarts.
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

    AutoDetectStatus begin(Hal& hal = getDefaultHal())
    {
        end();
        if (!start_) {
            size_t matches = 0;
            bool uncertain = false;
            Start selected = nullptr;
            (probe<Boards>(hal, matches, uncertain, selected), ...);
            if (uncertain) return status_ = AutoDetectStatus::Indeterminate;
            if (!matches) return status_ = AutoDetectStatus::NotFound;
            if (matches > 1) return status_ = AutoDetectStatus::Ambiguous;
            start_ = selected;
        }
        return status_ = start_(*this, hal) ? AutoDetectStatus::Ok : AutoDetectStatus::InitFailed;
    }
    void end() noexcept
    {
        if (devices_) {
            auto* d  = devices_;
            devices_ = nullptr;
            destroy_(d);
        }
        status_ = AutoDetectStatus::NotRun;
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
    size_t touchCount() const noexcept
    {
        return devices_ ? devices_->touchCount() : 0;
    }
    auto touch(size_t i) const noexcept
    {
        return devices_ ? devices_->touch(i) : lhal_if::v2::TouchHandle{};
    }
    auto touchForDisplay(size_t i) const noexcept
    {
        return devices_ ? devices_->touchForDisplay(i) : lhal_if::v2::TouchHandle{};
    }
    SlotState panelState() const noexcept
    {
        return devices_ ? devices_->panelState() : SlotState::NotStarted;
    }
    SlotState touchState() const noexcept
    {
        return devices_ ? devices_->touchState() : SlotState::NotStarted;
    }
    const char* lastError() const noexcept
    {
        if (devices_) return devices_->lastError();
        switch (status_) {
            case AutoDetectStatus::Indeterminate:
                return "Board probe inconclusive";
            case AutoDetectStatus::NotFound:
                return "No matching board";
            case AutoDetectStatus::Ambiguous:
                return "Multiple matching boards";
            default:
                return "";
        }
    }
    AutoDetectStatus detectStatus() const noexcept
    {
        return status_;
    }

private:
    using Start = bool (*)(AutoBoard&, Hal&);
    template <class B>
    static void probe(Hal& hal, size_t& matches, bool& uncertain, Start& selected)
    {
        const auto result = B::probe(hal);
        if (result == ProbeResult::Indeterminate) uncertain = true;
        if (result != ProbeResult::Match) return;
        ++matches;
        selected = [](AutoBoard& self, Hal& h) {
            auto* board   = ::new (self.storage_) B{};
            self.devices_ = board;
            self.destroy_ = [](BoardDevices* p) {
                auto* b = static_cast<B*>(p);
                b->end();
                b->~B();
            };
            const bool ok = board->begin(h).has_value();
            self.name_    = board->name();
            return ok;
        };
    }
    alignas(std::max({size_t{1}, alignof(Boards)...})) unsigned char storage_[std::max({size_t{1}, sizeof(Boards)...})];
    Start start_                    = nullptr;
    void (*destroy_)(BoardDevices*) = nullptr;
    BoardDevices* devices_          = nullptr;
    const char* name_               = nullptr;
    AutoDetectStatus status_        = AutoDetectStatus::NotRun;
};
}  // namespace lhal::v2::boards
