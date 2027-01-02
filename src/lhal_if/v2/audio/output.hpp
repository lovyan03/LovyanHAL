// SPDX-License-Identifier: MIT
//
// Header-only C++17 sugar over the C-ABI in <lhal_if/v2/audio/output.h>.
// Shared byte-identically across all HAL distributions; vendor namespaces
// re-export these types via `using lhal_if::v2::AudioOutHandle;` etc.
#ifndef LHAL_IF_V2_AUDIO_OUTPUT_HPP_
#define LHAL_IF_V2_AUDIO_OUTPUT_HPP_

#include "output.h"
#if !defined(LHAL_IF_V2_AUDIO_OUT_ABI_ID) || (LHAL_IF_V2_AUDIO_OUT_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/audio/output.h included"
#endif

#include <stddef.h>
#include <stdint.h>

namespace lhal_if::v2 {

/// Value-type C++ wrapper around `lhal_if_v2_audio_out_handle_t`.
/// Trivially copyable; `token == 0` is always invalid.
struct AudioOutHandle {
    lhal_if_v2_audio_out_handle_t raw{nullptr, nullptr, 0u};

    constexpr AudioOutHandle() noexcept = default;
    constexpr AudioOutHandle(const lhal_if_v2_audio_out_handle_t& h) noexcept : raw{h}
    {
    }

    constexpr operator lhal_if_v2_audio_out_handle_t() const noexcept
    {
        return raw;
    }

    constexpr bool valid() const noexcept
    {
        return raw.ops != nullptr && raw.ops->get_info != nullptr && raw.ops->start != nullptr &&
               raw.ops->stop != nullptr && raw.ops->write != nullptr && raw.token != 0u;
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

    inline lhal_if_v2_status_t write(const void* frames, size_t frame_count, uint32_t timeout_us = UINT32_MAX,
                                     size_t* out_frames = nullptr) const noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return raw.ops->write(raw.ctx, raw.token, frames, frame_count, timeout_us, out_frames);
    }

    inline lhal_if_v2_status_t writableFrames(size_t& out_frames) const noexcept
    {
        out_frames = 0u;
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (raw.ops->writable_frames == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return raw.ops->writable_frames(raw.ctx, raw.token, &out_frames);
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

    inline const lhal_if_v2_audio_ext_drain_t* extDrain() const noexcept
    {
        return static_cast<const lhal_if_v2_audio_ext_drain_t*>(queryExt(LHAL_IF_V2_AUDIO_EXT_DRAIN));
    }
};

/// Scoped RAII guard for `AudioOutHandle::start()` / `stop()`.
/// Mirrors `DisplayAccessGuard`: ownership is released strictly when `stop()`
/// reports `*out_stopped == true`. `ok()` / `operator bool()` reflect the most
/// recent status from `start()` or `finish()`, while `active()` reports whether
/// this guard still holds ownership. If `finish()` leaves `active() == true`,
/// retry `finish()`; if the destructor's final `stop()` attempt cannot close
/// the session (`*out_stopped == false`), retry `stop()` directly on the
/// retained `AudioOutHandle` from the owning task.
class AudioOutSession {
public:
    AudioOutSession(AudioOutHandle out, const lhal_if_v2_audio_format_t& format) noexcept
        : _out(out), _status(out.start(format)), _active(_status == LHAL_IF_V2_OK)
    {
    }

    ~AudioOutSession() noexcept
    {
        if (_active) {
            (void)_out.stop();
        }
    }

    AudioOutSession(const AudioOutSession&)            = delete;
    AudioOutSession& operator=(const AudioOutSession&) = delete;
    AudioOutSession(AudioOutSession&&)                 = delete;
    AudioOutSession& operator=(AudioOutSession&&)      = delete;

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

    lhal_if_v2_status_t write(const void* frames, size_t frame_count, uint32_t timeout_us = UINT32_MAX,
                              size_t* out_frames = nullptr) const noexcept
    {
        if (!_active) {
            if (out_frames != nullptr) {
                *out_frames = 0u;
            }
            return LHAL_IF_V2_INVALID_STATE;
        }
        return _out.write(frames, frame_count, timeout_us, out_frames);
    }

    lhal_if_v2_status_t drain(uint32_t timeout_us = UINT32_MAX) const noexcept
    {
        if (!_active) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const auto* d = _out.extDrain();
        if (d == nullptr || d->drain == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return d->drain(_out.raw.ctx, _out.raw.token, timeout_us);
    }

    lhal_if_v2_status_t finish(uint32_t flags = LHAL_IF_V2_AUDIO_STOP_NONE) noexcept
    {
        if (!_active) {
            return _status;
        }
        bool stopped                 = false;
        const lhal_if_v2_status_t st = _out.stop(&stopped, flags);
        _status                      = st;
        if (stopped) {
            _active = false;
        }
        return st;
    }

private:
    AudioOutHandle _out;
    lhal_if_v2_status_t _status;
    bool _active;
};

}  // namespace lhal_if::v2

#endif  // LHAL_IF_V2_AUDIO_OUTPUT_HPP_
