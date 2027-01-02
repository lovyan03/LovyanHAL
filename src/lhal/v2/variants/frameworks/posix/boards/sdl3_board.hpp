// SPDX-License-Identifier: MIT
//
// PC SDL3 board wrapper deriving from lhal::v2::boards::BoardDevices so user
// code can consume display, touch, audio output, and audio input through the
// exact same BoardDevices / lhal_if/v2 handle contracts as real hardware.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_BOARDS_SDL3_BOARD_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_BOARDS_SDL3_BOARD_HPP_

#include "../../../../boards/board.hpp"
#include "../hal/audio/sdl3_audio.hpp"
#include "../hal/display/sdl3_display.hpp"

#include <cstdio>
#include <cstring>

namespace lhal::v2::variants::frameworks::posix::boards {

/// Configuration for initializing an `Sdl3Board`.
struct Sdl3BoardConfig {
    display::Sdl3DisplayConfig display{};
    audio::Sdl3AudioOutConfig audio_out{};
    audio::Sdl3AudioInConfig audio_in{};
    bool enable_display   = true;
    bool enable_audio_out = true;
    bool enable_audio_in  = true;
};

/// PC SDL3 virtual board exposing display, touch, audio output, and audio input
/// through the same `BoardDevices` interface used by embedded boards.
class Sdl3Board final : public lhal::v2::boards::BoardDevices {
public:
    static constexpr const char* name() noexcept
    {
        return "SDL3";
    }

    Sdl3Board() noexcept = default;
    ~Sdl3Board() noexcept
    {
        end();
    }

    Sdl3Board(const Sdl3Board&)            = delete;
    Sdl3Board& operator=(const Sdl3Board&) = delete;

    [[nodiscard]] lhal_if_v2_status_t begin(const Sdl3BoardConfig& cfg = Sdl3BoardConfig{})
    {
        using lhal::v2::boards::SlotState;

        end();
        size_t enabled_count            = 0u;
        size_t ready_count              = 0u;
        lhal_if_v2_status_t first_error = LHAL_IF_V2_OK;

        if (cfg.enable_display) {
            ++enabled_count;
            const lhal_if_v2_status_t st = _display.begin(cfg.display);
            if (st == LHAL_IF_V2_INVALID_ARGUMENT || st == LHAL_IF_V2_UNSUPPORTED) {
                return failFatal("display", st);
            }
            if (st == LHAL_IF_V2_OK) {
                display_     = _display.handle();
                panel_state_ = SlotState::Ready;
                if (cfg.display.enable_touch) {
                    touch_handle_ = _display.touchPanelHandle();
                    touch_state_  = SlotState::Ready;
                }
                ++ready_count;
            } else {
                panel_state_ = SlotState::Failed;
                if (cfg.display.enable_touch) {
                    touch_state_ = SlotState::Failed;
                }
                if (first_error == LHAL_IF_V2_OK) {
                    first_error = st;
                }
                appendError("display", st);
            }
        }

        if (cfg.enable_audio_out) {
            ++enabled_count;
            const lhal_if_v2_status_t st = _audio_out.begin(cfg.audio_out);
            if (st == LHAL_IF_V2_INVALID_ARGUMENT || st == LHAL_IF_V2_UNSUPPORTED) {
                return failFatal("audio_out", st);
            }
            if (st == LHAL_IF_V2_OK) {
                audio_out_       = _audio_out.handle();
                audio_out_state_ = SlotState::Ready;
                ++ready_count;
            } else {
                audio_out_state_ = SlotState::Failed;
                if (first_error == LHAL_IF_V2_OK) {
                    first_error = st;
                }
                appendError("audio_out", st);
            }
        }

        if (cfg.enable_audio_in) {
            ++enabled_count;
            const lhal_if_v2_status_t st = _audio_in.begin(cfg.audio_in);
            if (st == LHAL_IF_V2_INVALID_ARGUMENT || st == LHAL_IF_V2_UNSUPPORTED) {
                return failFatal("audio_in", st);
            }
            if (st == LHAL_IF_V2_OK) {
                audio_in_       = _audio_in.handle();
                audio_in_state_ = SlotState::Ready;
                ++ready_count;
            } else {
                audio_in_state_ = SlotState::Failed;
                if (first_error == LHAL_IF_V2_OK) {
                    first_error = st;
                }
                appendError("audio_in", st);
            }
        }

        if (enabled_count > 0u && ready_count == 0u) {
            char saved_error[sizeof(last_error_)]{};
            std::memcpy(saved_error, last_error_, sizeof(saved_error));
            end();
            std::memcpy(last_error_, saved_error, sizeof(last_error_));
            return first_error;
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        using lhal::v2::boards::SlotState;

        display_         = {};
        brightness_      = {};
        touch_handle_    = {};
        audio_out_       = {};
        audio_in_        = {};
        panel_state_     = SlotState::NotStarted;
        touch_state_     = SlotState::NotStarted;
        audio_out_state_ = SlotState::NotStarted;
        audio_in_state_  = SlotState::NotStarted;
        last_error_[0]   = '\0';
        _audio_in.end();
        _audio_out.end();
        _display.end();
    }

    void pollEvents() noexcept
    {
        if (panel_state_ == lhal::v2::boards::SlotState::Ready) {
            (void)_display.pollEvents();
        }
    }

    void handleEvent(const SDL_Event& ev) noexcept
    {
        if (panel_state_ == lhal::v2::boards::SlotState::Ready) {
            _display.handleEvent(ev);
        }
    }

    bool quitRequested() const noexcept
    {
        return (panel_state_ == lhal::v2::boards::SlotState::Ready) && _display.quitRequested();
    }

    const display::Sdl3Display& rawDisplay() const noexcept
    {
        return _display;
    }

    const audio::Sdl3AudioOut& rawAudioOut() const noexcept
    {
        return _audio_out;
    }

    const audio::Sdl3AudioIn& rawAudioIn() const noexcept
    {
        return _audio_in;
    }

private:
    lhal_if_v2_status_t failFatal(const char* slot, lhal_if_v2_status_t st) noexcept
    {
        appendError(slot, st);
        char saved_error[sizeof(last_error_)]{};
        std::memcpy(saved_error, last_error_, sizeof(saved_error));
        end();
        std::memcpy(last_error_, saved_error, sizeof(last_error_));
        return st;
    }

    void appendError(const char* slot, lhal_if_v2_status_t st) noexcept
    {
        const size_t used = std::strlen(last_error_);
        if (used + 1u >= sizeof(last_error_)) {
            return;
        }
        std::snprintf(last_error_ + used, sizeof(last_error_) - used, "%s%s init failed (%d)", used == 0u ? "" : "; ",
                      slot, static_cast<int>(st));
    }

    display::Sdl3Display _display{};
    audio::Sdl3AudioOut _audio_out{};
    audio::Sdl3AudioIn _audio_in{};
};

}  // namespace lhal::v2::variants::frameworks::posix::boards

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_BOARDS_SDL3_BOARD_HPP_
