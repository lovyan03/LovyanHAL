// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the C-ABI in <lhal_if/v2/audio/input.h>.
// Shared byte-identically across all HAL distributions; vendor namespaces
// re-export these types via `using lhal_if::v2::AudioInHandle;` etc.
#ifndef LHAL_IF_V2_AUDIO_INPUT_HPP_
#define LHAL_IF_V2_AUDIO_INPUT_HPP_

#include "input.h"
#if !defined(LHAL_IF_V2_AUDIO_IN_ABI_ID) || (LHAL_IF_V2_AUDIO_IN_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/audio/input.h included"
#endif

#include <stddef.h>
#include <stdint.h>

namespace lhal_if::v2 {

/// Value-type C++ wrapper around `lhal_if_v2_audio_in_handle_t`.
/// Trivially copyable; `token == 0` is always invalid.
struct AudioInHandle {
    lhal_if_v2_audio_in_handle_t raw{nullptr, nullptr, 0u};

    constexpr AudioInHandle() noexcept = default;
    constexpr AudioInHandle(const lhal_if_v2_audio_in_handle_t& h) noexcept : raw{h}
    {
    }

    constexpr operator lhal_if_v2_audio_in_handle_t() const noexcept
    {
        return raw;
    }

    constexpr bool valid() const noexcept
    {
        return raw.ops != nullptr && raw.ops->get_info != nullptr && raw.ops->start != nullptr &&
               raw.ops->stop != nullptr && raw.ops->read != nullptr && raw.token != 0u;
    }

    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    inline lhal_if_v2_status_t getInfo(lhal_if_v2_audio_info_t& out) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->get_info(raw.ctx, raw.token, &out);
    }

    inline lhal_if_v2_status_t start(const lhal_if_v2_audio_format_t& format) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->start(raw.ctx, raw.token, &format);
    }

    inline lhal_if_v2_status_t stop(bool* out_stopped = nullptr,
                                    uint32_t flags    = LHAL_IF_V2_AUDIO_STOP_NONE) const noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = false;
        }
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        uint8_t stopped              = 0u;
        const lhal_if_v2_status_t st = raw.ops->stop(raw.ctx, raw.token, flags, &stopped);
        if (out_stopped != nullptr) {
            *out_stopped = (stopped != 0u);
        }
        return st;
    }

    inline lhal_if_v2_status_t read(void* frames, size_t frame_count, uint32_t timeout_us = UINT32_MAX,
                                    size_t* out_frames = nullptr) const noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->read(raw.ctx, raw.token, frames, frame_count, timeout_us, out_frames);
    }

    inline lhal_if_v2_status_t readableFrames(size_t& out_frames) const noexcept
    {
        out_frames = 0u;
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->readable_frames == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return raw.ops->readable_frames(raw.ctx, raw.token, &out_frames);
    }

    inline const void* queryExt(uint32_t ext_id) const noexcept
    {
        if (!valid() || raw.ops->query_ext == nullptr) {
            return nullptr;
        }
        return raw.ops->query_ext(raw.ctx, raw.token, ext_id);
    }

    inline const lhal_if_v2_audio_ext_gain_t* extGain() const noexcept
    {
        return static_cast<const lhal_if_v2_audio_ext_gain_t*>(queryExt(LHAL_IF_V2_AUDIO_EXT_GAIN));
    }

    inline const lhal_if_v2_audio_ext_power_t* extPower() const noexcept
    {
        return static_cast<const lhal_if_v2_audio_ext_power_t*>(queryExt(LHAL_IF_V2_AUDIO_EXT_POWER));
    }
};

/// Scoped RAII guard for `AudioInHandle::start()` / `stop()`.
/// Mirrors `DisplayAccessGuard`: ownership is released strictly when `stop()`
/// reports `*out_stopped == true`. `ok()` / `operator bool()` reflect the most
/// recent status from `start()` or `finish()`, while `active()` reports whether
/// this guard still holds ownership. If `finish()` leaves `active() == true`,
/// retry `finish()`; if the destructor's final `stop()` attempt cannot close
/// the session (`*out_stopped == false`), retry `stop()` directly on the
/// retained `AudioInHandle` from the owning task.
class AudioInSession {
public:
    AudioInSession(AudioInHandle in, const lhal_if_v2_audio_format_t& format) noexcept
        : _in(in), _status(in.start(format)), _active(_status == LHAL_IF_V2_OK)
    {
    }

    ~AudioInSession() noexcept
    {
        if (_active) {
            (void)_in.stop();
        }
    }

    AudioInSession(const AudioInSession&)            = delete;
    AudioInSession& operator=(const AudioInSession&) = delete;
    AudioInSession(AudioInSession&&)                 = delete;
    AudioInSession& operator=(AudioInSession&&)      = delete;

    bool ok() const noexcept
    {
        return _status == LHAL_IF_V2_OK;
    }

    explicit operator bool() const noexcept
    {
        return ok();
    }

    bool active() const noexcept
    {
        return _active;
    }

    lhal_if_v2_status_t status() const noexcept
    {
        return _status;
    }

    lhal_if_v2_status_t read(void* frames, size_t frame_count, uint32_t timeout_us = UINT32_MAX,
                             size_t* out_frames = nullptr) const noexcept
    {
        if (!_active) {
            if (out_frames != nullptr) {
                *out_frames = 0u;
            }
            return LHAL_IF_V2_INVALID_STATE;
        }
        return _in.read(frames, frame_count, timeout_us, out_frames);
    }

    lhal_if_v2_status_t finish(uint32_t flags = LHAL_IF_V2_AUDIO_STOP_NONE) noexcept
    {
        if (!_active) {
            return _status;
        }
        bool stopped                 = false;
        const lhal_if_v2_status_t st = _in.stop(&stopped, flags);
        _status                      = st;
        if (stopped) {
            _active = false;
        }
        return st;
    }

private:
    AudioInHandle _in;
    lhal_if_v2_status_t _status;
    bool _active;
};

}  // namespace lhal_if::v2

#endif  // LHAL_IF_V2_AUDIO_INPUT_HPP_
