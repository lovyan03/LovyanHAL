// SPDX-License-Identifier: MIT
//
// PC verification SDL3 concrete audio output/input providers implementing the
// fixed lhal_if/v2/audio/{output,input}.h C-ABI contracts.
//
// Wraps SDL_OpenAudioDeviceStream() (SDL3 push/pull stream API) with bounded
// buffering, blocking/non-blocking wait via SDL stream callbacks + condition
// variable, EXT_GAIN, and EXT_DRAIN (output only).
//
// PC verification notes (differences from embedded hardware providers):
// - EXT_GAIN uses SDL_SetAudioStreamGain() (software stream gain) rather than
//   a hardware analog/DAC volume register.
// - Accepted PCM formats (1-8 ch, 6 SDL-native sample formats) may be
//   transparently converted/resampled by SDL3 to match the OS audio device.
// - EXT_DRAIN verifies the SDL3 stream queue and converted buffer are empty
//   (handoff to the SDL audio device boundary); SDL3 does not expose the
//   downstream OS/DAC hardware mix tail.
// - Per SDL3 subsystem rules, begin() and end() should be called on the main
//   thread. Argument/format validation runs before end() (preserving any prior
//   active session), while runtime SDL init failures occur after end().
// - Keep buffer_ms large enough for SDL3 resampling lookahead (defaults:
//   60 ms output, 200 ms input).
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_AUDIO_SDL3_AUDIO_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_AUDIO_SDL3_AUDIO_HPP_

#include "../../../../../hal/audio/detail.hpp"
#include "../../../../../hal/audio/pa_switch.hpp"
#include "../../../../../../../lhal_if/v2/audio/input.hpp"
#include "../../../../../../../lhal_if/v2/audio/output.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>

namespace lhal::v2::variants::frameworks::posix::audio {

namespace detail {

inline constexpr int16_t kMinGainCentiDb = -6000;
inline constexpr int16_t kMaxGainCentiDb = 0;

inline SDL_AudioFormat toSdlAudioFormat(uint16_t sample_format) noexcept
{
    switch (sample_format) {
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_U8:
            return SDL_AUDIO_U8;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S8:
            return SDL_AUDIO_S8;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE:
            return SDL_AUDIO_S16LE;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_BE:
            return SDL_AUDIO_S16BE;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S32_LE:
            return SDL_AUDIO_S32LE;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_F32_LE:
            return SDL_AUDIO_F32LE;
        default:
            return SDL_AUDIO_UNKNOWN;
    }
}

inline bool isSupportedSdlFormat(const lhal_if_v2_audio_format_t& fmt) noexcept
{
    return toSdlAudioFormat(fmt.sample_format) != SDL_AUDIO_UNKNOWN && fmt.channels >= 1u && fmt.channels <= 8u &&
           fmt.sample_rate_hz <= static_cast<uint32_t>(std::numeric_limits<int>::max());
}

inline size_t computeCapBytes(const lhal_if_v2_audio_format_t& fmt, uint32_t buffer_ms, size_t frame_bytes) noexcept
{
    if (frame_bytes == 0u) {
        return 0u;
    }
    uint64_t cap_frames = (static_cast<uint64_t>(fmt.sample_rate_hz) * static_cast<uint64_t>(buffer_ms) + 999u) / 1000u;
    if (cap_frames == 0u) {
        cap_frames = 1u;
    }
    const uint64_t max_int_frames =
        static_cast<uint64_t>(std::numeric_limits<int>::max()) / static_cast<uint64_t>(frame_bytes);
    if (max_int_frames == 0u) {
        return frame_bytes;
    }
    if (cap_frames > max_int_frames) {
        cap_frames = max_int_frames;
    }
    return static_cast<size_t>(cap_frames) * frame_bytes;
}

inline float gainFromCentiDb(int16_t centi_db, bool muted) noexcept
{
    if (muted) {
        return 0.0f;
    }
    return std::pow(10.0f, static_cast<float>(centi_db) / 2000.0f);
}

inline int16_t clampCentiDb(int16_t centi_db) noexcept
{
    if (centi_db < kMinGainCentiDb) {
        return kMinGainCentiDb;
    }
    if (centi_db > kMaxGainCentiDb) {
        return kMaxGainCentiDb;
    }
    return centi_db;
}

inline lhal_if_v2_status_t waitForSeqChange(std::mutex& mtx, std::condition_variable& cv, const bool& closing,
                                            std::atomic<uint64_t>& cb_seq, uint64_t observed_seq, bool infinite,
                                            std::chrono::steady_clock::time_point deadline) noexcept
{
    std::unique_lock<std::mutex> lock(mtx);
    if (closing) {
        return LHAL_IF_V2_CLOSED;
    }
    if (cb_seq.load(std::memory_order_acquire) != observed_seq) {
        if (!infinite && std::chrono::steady_clock::now() >= deadline) {
            return LHAL_IF_V2_TIMEOUT_ERROR;
        }
        return LHAL_IF_V2_OK;
    }
    auto pred = [&closing, &cb_seq, observed_seq]() noexcept {
        return closing || cb_seq.load(std::memory_order_acquire) != observed_seq;
    };
    constexpr auto kMaxSlice =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::milliseconds(5));
    if (infinite) {
        cv.wait_for(lock, kMaxSlice, pred);
        return closing ? LHAL_IF_V2_CLOSED : LHAL_IF_V2_OK;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
        return closing ? LHAL_IF_V2_CLOSED : LHAL_IF_V2_TIMEOUT_ERROR;
    }
    const auto remaining = deadline - now;
    const auto slice     = (remaining < kMaxSlice) ? remaining : kMaxSlice;
    cv.wait_for(lock, slice, pred);
    if (closing) {
        return LHAL_IF_V2_CLOSED;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
        return LHAL_IF_V2_TIMEOUT_ERROR;
    }
    return LHAL_IF_V2_OK;
}

struct ReentryGuard {
    std::atomic<bool>& flag;
    bool entered;

    explicit ReentryGuard(std::atomic<bool>& f) noexcept
        : flag(f), entered(!f.exchange(true, std::memory_order_acq_rel))
    {
    }
    ~ReentryGuard() noexcept
    {
        if (entered) {
            flag.store(false, std::memory_order_release);
        }
    }

    ReentryGuard(const ReentryGuard&)            = delete;
    ReentryGuard& operator=(const ReentryGuard&) = delete;
};

}  // namespace detail

/// Configuration for creating a PC SDL3 verification audio output provider.
struct Sdl3AudioOutConfig {
    SDL_AudioDeviceID device_id              = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    lhal_if_v2_audio_format_t default_format = {48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    uint32_t buffer_ms                       = 60u;
};

/// PC SDL3 audio output provider implementing `lhal_if_v2_audio_out_handle_t`.
///
/// Supports `CAP_BUFFER_LEVEL`, `EXT_GAIN` (applied via `SDL_SetAudioStreamGain`),
/// and `EXT_DRAIN` (flushes the stream when queued bytes remain and waits until
/// queued/available bytes reach zero).
class Sdl3AudioOut {
public:
    Sdl3AudioOut() noexcept = default;
    ~Sdl3AudioOut() noexcept
    {
        end();
    }

    Sdl3AudioOut(const Sdl3AudioOut&)            = delete;
    Sdl3AudioOut& operator=(const Sdl3AudioOut&) = delete;

    [[nodiscard]] lhal_if_v2_status_t begin(const Sdl3AudioOutConfig& cfg = Sdl3AudioOutConfig{})
    {
        if (cfg.device_id == 0u || cfg.device_id == SDL_AUDIO_DEVICE_DEFAULT_RECORDING || cfg.buffer_ms == 0u ||
            !lhal::v2::audio::detail::isValidFormat(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isSupportedSdlFormat(cfg.default_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK) {
            bool already_init = false;
            {
                std::lock_guard<std::mutex> lock(_mtx);
                already_init = _sdl_audio_init && !_closing;
            }
            if (already_init && !SDL_IsAudioDevicePlayback(cfg.device_id)) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
        }
        end();
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            return LHAL_IF_V2_IO_ERROR;
        }
        if (cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK && !SDL_IsAudioDevicePlayback(cfg.device_id)) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _cfg            = cfg;
            _sdl_audio_init = true;
            _gain_centi_db  = 0;
            _muted          = false;
            _running.store(false, std::memory_order_release);
            _owner_task    = nullptr;
            _stream        = nullptr;
            _active_format = {};
            _frame_bytes.store(0u, std::memory_order_release);
            _cap_bytes.store(0u, std::memory_order_release);
            _token = lhal::v2::audio::nextToken();
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        SDL_AudioStream* stream_to_close = nullptr;
        bool quit_audio                  = false;
        {
            std::unique_lock<std::mutex> lock(_mtx);
            if (_closing) {
                _close_cv.wait(lock, [this]() noexcept { return !_closing; });
                return;
            }
            _closing = true;
            _token   = 0u;
            _cv.notify_all();
            _close_cv.wait(lock, [this]() noexcept { return _active_calls == 0u; });
            stream_to_close = _stream;
            _stream         = nullptr;
            quit_audio      = _sdl_audio_init;
            _sdl_audio_init = false;
        }
        if (stream_to_close != nullptr) {
            SDL_SetAudioStreamGetCallback(stream_to_close, nullptr, nullptr);
            SDL_DestroyAudioStream(stream_to_close);
        }
        _running.store(false, std::memory_order_release);
        _owner_task    = nullptr;
        _active_format = {};
        _frame_bytes.store(0u, std::memory_order_release);
        _cap_bytes.store(0u, std::memory_order_release);
        if (quit_audio) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
        }
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _closing = false;
            _close_cv.notify_all();
        }
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        uint64_t tok = 0u;
        {
            std::lock_guard<std::mutex> lock(_mtx);
            tok = _closing ? 0u : _token;
        }
        if (tok == 0u) {
            return lhal_if::v2::AudioOutHandle{};
        }
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&Sdl3AudioOut::opGetInfo,        &Sdl3AudioOut::opStart,
                                                         &Sdl3AudioOut::opStop,           &Sdl3AudioOut::opWrite,
                                                         &Sdl3AudioOut::opWritableFrames, &Sdl3AudioOut::opQueryExt};
        return lhal_if::v2::AudioOutHandle{lhal_if_v2_audio_out_handle_t{this, &kOps, tok}};
    }

private:
    bool tryEnterCall(uint64_t token) noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        if (_closing || token == 0u || _token != token) {
            return false;
        }
        ++_active_calls;
        return true;
    }

    void leaveCall() noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        if (_active_calls > 0u) {
            --_active_calls;
        }
        if (_closing && _active_calls == 0u) {
            _close_cv.notify_all();
        }
    }

    bool accepts(uint64_t token) noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return !_closing && token != 0u && _token == token;
    }

    bool isClosing() noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _closing;
    }

    struct CallGuard {
        Sdl3AudioOut* self = nullptr;
        bool active        = false;

        CallGuard(Sdl3AudioOut* s, uint64_t token) noexcept : self(s), active(s != nullptr && s->tryEnterCall(token))
        {
        }
        ~CallGuard() noexcept
        {
            if (active) {
                self->leaveCall();
            }
        }
        bool entered() const noexcept
        {
            return active;
        }

        CallGuard(const CallGuard&)            = delete;
        CallGuard& operator=(const CallGuard&) = delete;
    };

    static void SDLCALL onStreamGet(void* userdata, SDL_AudioStream* /*stream*/, int /*additional_amount*/,
                                    int /*total_amount*/) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(userdata);
        if (self == nullptr) {
            return;
        }
        std::lock_guard<std::mutex> lock(self->_mtx);
        self->_cb_seq.fetch_add(1u, std::memory_order_release);
        self->_cv.notify_one();
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_cfg.default_format;
        out_info->caps =
            LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN | LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN;
        out_info->state = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                         : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !lhal::v2::audio::detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isSupportedSdlFormat(*format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK &&
            !SDL_IsAudioDevicePlayback(self->_cfg.device_id)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const size_t fb        = lhal_if_v2_audio_frame_bytes(format);
        const size_t cap_bytes = detail::computeCapBytes(*format, self->_cfg.buffer_ms, fb);
        if (fb == 0u || cap_bytes == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        self->_frame_bytes.store(fb, std::memory_order_release);
        self->_cap_bytes.store(cap_bytes, std::memory_order_release);

        SDL_AudioSpec spec{};
        spec.format   = detail::toSdlAudioFormat(format->sample_format);
        spec.channels = static_cast<int>(format->channels);
        spec.freq     = static_cast<int>(format->sample_rate_hz);

        SDL_AudioStream* stream =
            SDL_OpenAudioDeviceStream(self->_cfg.device_id, &spec, &Sdl3AudioOut::onStreamGet, self);
        if (stream == nullptr) {
            self->_frame_bytes.store(0u, std::memory_order_release);
            self->_cap_bytes.store(0u, std::memory_order_release);
            return LHAL_IF_V2_IO_ERROR;
        }

        const float gain = detail::gainFromCentiDb(self->_gain_centi_db, self->_muted);
        if (!SDL_SetAudioStreamGain(stream, gain) || !SDL_ResumeAudioStreamDevice(stream)) {
            SDL_SetAudioStreamGetCallback(stream, nullptr, nullptr);
            SDL_DestroyAudioStream(stream);
            self->_frame_bytes.store(0u, std::memory_order_release);
            self->_cap_bytes.store(0u, std::memory_order_release);
            return LHAL_IF_V2_IO_ERROR;
        }

        self->_stream        = stream;
        self->_active_format = *format;
        self->_owner_task    = runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_stream != nullptr) {
            SDL_SetAudioStreamGetCallback(self->_stream, nullptr, nullptr);
            SDL_DestroyAudioStream(self->_stream);
            self->_stream = nullptr;
        }
        self->_owner_task    = nullptr;
        self->_active_format = {};
        self->_frame_bytes.store(0u, std::memory_order_release);
        self->_cap_bytes.store(0u, std::memory_order_release);
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) {
            *out_stopped = 1u;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                       uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task) || self->_stream == nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (frame_count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t fb  = self->_frame_bytes.load(std::memory_order_acquire);
        const size_t cap = self->_cap_bytes.load(std::memory_order_acquire);
        size_t req_bytes = 0u;
        if (fb == 0u || lhal::v2::audio::detail::mulOverflow(frame_count, fb, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const size_t max_int_frames = static_cast<size_t>(std::numeric_limits<int>::max()) / fb;
        const bool infinite         = (timeout_us == UINT32_MAX);
        const auto deadline         = infinite ? std::chrono::steady_clock::time_point::max()
                                               : (std::chrono::steady_clock::now() + std::chrono::microseconds(timeout_us));
        bool waited                 = false;

        for (;;) {
            if (self->isClosing()) {
                return LHAL_IF_V2_CLOSED;
            }
            const uint64_t seq = self->_cb_seq.load(std::memory_order_acquire);
            const int queued   = SDL_GetAudioStreamQueued(self->_stream);
            if (queued < 0) {
                return LHAL_IF_V2_IO_ERROR;
            }
            const size_t q_bytes     = static_cast<size_t>(queued);
            const size_t free_frames = (q_bytes < cap) ? ((cap - q_bytes) / fb) : static_cast<size_t>(0u);
            if (free_frames > 0u) {
                if (!infinite && waited && std::chrono::steady_clock::now() >= deadline) {
                    return LHAL_IF_V2_TIMEOUT_ERROR;
                }
                const size_t take_frames = std::min({frame_count, free_frames, max_int_frames});
                const int take_bytes     = static_cast<int>(take_frames * fb);
                if (!SDL_PutAudioStreamData(self->_stream, frames, take_bytes)) {
                    return LHAL_IF_V2_IO_ERROR;
                }
                if (out_frames != nullptr) {
                    *out_frames = take_frames;
                }
                return LHAL_IF_V2_OK;
            }
            if (timeout_us == 0u) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            const lhal_if_v2_status_t wst =
                detail::waitForSeqChange(self->_mtx, self->_cv, self->_closing, self->_cb_seq, seq, infinite, deadline);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
            waited = true;
        }
    }

    static lhal_if_v2_status_t opWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task) || self->_stream == nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const int queued = SDL_GetAudioStreamQueued(self->_stream);
        if (queued < 0) {
            return LHAL_IF_V2_IO_ERROR;
        }
        const size_t q_bytes = static_cast<size_t>(queued);
        const size_t fb      = self->_frame_bytes.load(std::memory_order_acquire);
        const size_t cap     = self->_cap_bytes.load(std::memory_order_acquire);
        *out_frames          = (q_bytes < cap && fb != 0u) ? ((cap - q_bytes) / fb) : static_cast<size_t>(0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opDrain(void* ctx, uint64_t token, uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task) || self->_stream == nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }

        const bool infinite = (timeout_us == UINT32_MAX);
        const auto deadline = infinite ? std::chrono::steady_clock::time_point::max()
                                       : (std::chrono::steady_clock::now() + std::chrono::microseconds(timeout_us));

        bool flushed = false;
        bool waited  = false;
        for (;;) {
            if (self->isClosing()) {
                return LHAL_IF_V2_CLOSED;
            }
            const uint64_t seq = self->_cb_seq.load(std::memory_order_acquire);
            const int queued   = SDL_GetAudioStreamQueued(self->_stream);
            const int avail    = SDL_GetAudioStreamAvailable(self->_stream);
            if (queued < 0 || avail < 0) {
                return LHAL_IF_V2_IO_ERROR;
            }
            if (queued == 0 && avail == 0) {
                if (!infinite && waited && std::chrono::steady_clock::now() >= deadline) {
                    return LHAL_IF_V2_TIMEOUT_ERROR;
                }
                return LHAL_IF_V2_OK;
            }
            if (!flushed && queued > 0) {
                if (!SDL_FlushAudioStream(self->_stream)) {
                    return LHAL_IF_V2_IO_ERROR;
                }
                flushed = true;
                continue;
            }
            if (timeout_us == 0u) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            const lhal_if_v2_status_t wst =
                detail::waitForSeqChange(self->_mtx, self->_cv, self->_closing, self->_cb_seq, seq, infinite, deadline);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
            waited = true;
        }
    }

    static lhal_if_v2_status_t extGetRange(void* ctx, uint64_t token, lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_range == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        out_range->min_centi_db  = detail::kMinGainCentiDb;
        out_range->max_centi_db  = detail::kMaxGainCentiDb;
        out_range->step_centi_db = 0u;
        out_range->step_count    = 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetGain(void* ctx, uint64_t token, int16_t centi_db,
                                          int16_t* out_applied_centi_db) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        const int16_t clamped = detail::clampCentiDb(centi_db);
        if (self->_stream != nullptr) {
            if (!SDL_SetAudioStreamGain(self->_stream, detail::gainFromCentiDb(clamped, self->_muted))) {
                return LHAL_IF_V2_IO_ERROR;
            }
        }
        self->_gain_centi_db = clamped;
        if (out_applied_centi_db != nullptr) {
            *out_applied_centi_db = clamped;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetGain(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_centi_db == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_centi_db = self->_gain_centi_db;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetMute(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        const bool next_muted = (muted != 0u);
        if (self->_stream != nullptr) {
            if (!SDL_SetAudioStreamGain(self->_stream, detail::gainFromCentiDb(self->_gain_centi_db, next_muted))) {
                return LHAL_IF_V2_IO_ERROR;
            }
        }
        self->_muted = next_muted;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetMute(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_muted == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_muted = self->_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Sdl3AudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) {
            static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Sdl3AudioOut::extGetRange, &Sdl3AudioOut::extSetGain,
                                                               &Sdl3AudioOut::extGetGain, &Sdl3AudioOut::extSetMute,
                                                               &Sdl3AudioOut::extGetMute};
            return &kGain;
        }
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_DRAIN) {
            static constexpr lhal_if_v2_audio_ext_drain_t kDrain{&Sdl3AudioOut::opDrain};
            return &kDrain;
        }
        return nullptr;
    }

    Sdl3AudioOutConfig _cfg{};
    bool _sdl_audio_init                     = false;
    SDL_AudioStream* _stream                 = nullptr;
    lhal_if_v2_audio_format_t _active_format = {};
    std::atomic<size_t> _frame_bytes{0u};
    std::atomic<size_t> _cap_bytes{0u};
    int16_t _gain_centi_db = 0;
    bool _muted            = false;
    std::atomic<bool> _running{false};
    void* _owner_task = nullptr;

    std::mutex _mtx;
    std::condition_variable _cv;
    std::condition_variable _close_cv;
    bool _closing        = false;
    size_t _active_calls = 0u;
    uint64_t _token      = 0u;
    std::atomic<uint64_t> _cb_seq{0u};
};

/// Configuration for creating a PC SDL3 verification audio input provider.
struct Sdl3AudioInConfig {
    SDL_AudioDeviceID device_id              = SDL_AUDIO_DEVICE_DEFAULT_RECORDING;
    lhal_if_v2_audio_format_t default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    uint32_t buffer_ms                       = 200u;
};

/// PC SDL3 audio input provider implementing `lhal_if_v2_audio_in_handle_t`.
///
/// Supports `CAP_BUFFER_LEVEL` and `EXT_GAIN` (applied via `SDL_SetAudioStreamGain`).
/// Overruns discard the oldest whole frames in the put callback to keep buffered
/// memory bounded to `buffer_ms`.
class Sdl3AudioIn {
public:
    Sdl3AudioIn() noexcept = default;
    ~Sdl3AudioIn() noexcept
    {
        end();
    }

    Sdl3AudioIn(const Sdl3AudioIn&)            = delete;
    Sdl3AudioIn& operator=(const Sdl3AudioIn&) = delete;

    [[nodiscard]] lhal_if_v2_status_t begin(const Sdl3AudioInConfig& cfg = Sdl3AudioInConfig{})
    {
        if (cfg.device_id == 0u || cfg.device_id == SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK || cfg.buffer_ms == 0u ||
            !lhal::v2::audio::detail::isValidFormat(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isSupportedSdlFormat(cfg.default_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_RECORDING) {
            bool already_init = false;
            {
                std::lock_guard<std::mutex> lock(_mtx);
                already_init = _sdl_audio_init && !_closing;
            }
            if (already_init && SDL_IsAudioDevicePlayback(cfg.device_id)) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
        }
        end();
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            return LHAL_IF_V2_IO_ERROR;
        }
        if (cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_RECORDING && SDL_IsAudioDevicePlayback(cfg.device_id)) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _cfg            = cfg;
            _sdl_audio_init = true;
            _gain_centi_db  = 0;
            _muted          = false;
            _running.store(false, std::memory_order_release);
            _owner_task    = nullptr;
            _stream        = nullptr;
            _active_format = {};
            _frame_bytes.store(0u, std::memory_order_release);
            _cap_bytes.store(0u, std::memory_order_release);
            _token = lhal::v2::audio::nextToken();
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        SDL_AudioStream* stream_to_close = nullptr;
        bool quit_audio                  = false;
        {
            std::unique_lock<std::mutex> lock(_mtx);
            if (_closing) {
                _close_cv.wait(lock, [this]() noexcept { return !_closing; });
                return;
            }
            _closing = true;
            _token   = 0u;
            _cv.notify_all();
            _close_cv.wait(lock, [this]() noexcept { return _active_calls == 0u; });
            stream_to_close = _stream;
            _stream         = nullptr;
            quit_audio      = _sdl_audio_init;
            _sdl_audio_init = false;
        }
        if (stream_to_close != nullptr) {
            SDL_SetAudioStreamPutCallback(stream_to_close, nullptr, nullptr);
            SDL_DestroyAudioStream(stream_to_close);
        }
        _running.store(false, std::memory_order_release);
        _owner_task    = nullptr;
        _active_format = {};
        _frame_bytes.store(0u, std::memory_order_release);
        _cap_bytes.store(0u, std::memory_order_release);
        if (quit_audio) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
        }
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _closing = false;
            _close_cv.notify_all();
        }
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        uint64_t tok = 0u;
        {
            std::lock_guard<std::mutex> lock(_mtx);
            tok = _closing ? 0u : _token;
        }
        if (tok == 0u) {
            return lhal_if::v2::AudioInHandle{};
        }
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&Sdl3AudioIn::opGetInfo,        &Sdl3AudioIn::opStart,
                                                        &Sdl3AudioIn::opStop,           &Sdl3AudioIn::opRead,
                                                        &Sdl3AudioIn::opReadableFrames, &Sdl3AudioIn::opQueryExt};
        return lhal_if::v2::AudioInHandle{lhal_if_v2_audio_in_handle_t{this, &kOps, tok}};
    }

private:
    bool tryEnterCall(uint64_t token) noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        if (_closing || token == 0u || _token != token) {
            return false;
        }
        ++_active_calls;
        return true;
    }

    void leaveCall() noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        if (_active_calls > 0u) {
            --_active_calls;
        }
        if (_closing && _active_calls == 0u) {
            _close_cv.notify_all();
        }
    }

    bool accepts(uint64_t token) noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return !_closing && token != 0u && _token == token;
    }

    bool isClosing() noexcept
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _closing;
    }

    struct CallGuard {
        Sdl3AudioIn* self = nullptr;
        bool active       = false;

        CallGuard(Sdl3AudioIn* s, uint64_t token) noexcept : self(s), active(s != nullptr && s->tryEnterCall(token))
        {
        }
        ~CallGuard() noexcept
        {
            if (active) {
                self->leaveCall();
            }
        }
        bool entered() const noexcept
        {
            return active;
        }

        CallGuard(const CallGuard&)            = delete;
        CallGuard& operator=(const CallGuard&) = delete;
    };

    static void SDLCALL onStreamPut(void* userdata, SDL_AudioStream* stream, int /*additional_amount*/,
                                    int /*total_amount*/) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(userdata);
        if (self == nullptr) {
            return;
        }
        detail::ReentryGuard reentry(self->_in_put_cb);
        if (!reentry.entered) {
            return;
        }
        const size_t fb  = self->_frame_bytes.load(std::memory_order_acquire);
        const size_t cap = self->_cap_bytes.load(std::memory_order_acquire);
        if (stream != nullptr && fb != 0u) {
            const int avail = SDL_GetAudioStreamAvailable(stream);
            if (avail > 0 && static_cast<size_t>(avail) > cap) {
                const size_t over   = static_cast<size_t>(avail) - cap;
                size_t discard_left = ((over + fb - 1u) / fb) * fb;
                uint8_t scratch[512];
                const size_t aligned_chunk = (sizeof(scratch) / fb) * fb;
                const size_t chunk_cap     = (aligned_chunk != 0u) ? aligned_chunk : sizeof(scratch);
                while (discard_left > 0u) {
                    const size_t step = (discard_left < chunk_cap) ? discard_left : chunk_cap;
                    const int got     = SDL_GetAudioStreamData(stream, scratch, static_cast<int>(step));
                    if (got <= 0) {
                        break;
                    }
                    if (static_cast<size_t>(got) >= discard_left) {
                        break;
                    }
                    discard_left -= static_cast<size_t>(got);
                }
            }
        }
        std::lock_guard<std::mutex> lock(self->_mtx);
        self->_cb_seq.fetch_add(1u, std::memory_order_release);
        self->_cv.notify_one();
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_cfg.default_format;
        out_info->caps           = LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN;
        out_info->state          = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                                  : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !lhal::v2::audio::detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isSupportedSdlFormat(*format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_cfg.device_id != SDL_AUDIO_DEVICE_DEFAULT_RECORDING &&
            SDL_IsAudioDevicePlayback(self->_cfg.device_id)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const size_t fb        = lhal_if_v2_audio_frame_bytes(format);
        const size_t cap_bytes = detail::computeCapBytes(*format, self->_cfg.buffer_ms, fb);
        if (fb == 0u || cap_bytes == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        self->_frame_bytes.store(fb, std::memory_order_release);
        self->_cap_bytes.store(cap_bytes, std::memory_order_release);

        SDL_AudioSpec spec{};
        spec.format   = detail::toSdlAudioFormat(format->sample_format);
        spec.channels = static_cast<int>(format->channels);
        spec.freq     = static_cast<int>(format->sample_rate_hz);

        SDL_AudioStream* stream =
            SDL_OpenAudioDeviceStream(self->_cfg.device_id, &spec, &Sdl3AudioIn::onStreamPut, self);
        if (stream == nullptr) {
            self->_frame_bytes.store(0u, std::memory_order_release);
            self->_cap_bytes.store(0u, std::memory_order_release);
            return LHAL_IF_V2_IO_ERROR;
        }

        const float gain = detail::gainFromCentiDb(self->_gain_centi_db, self->_muted);
        if (!SDL_SetAudioStreamGain(stream, gain) || !SDL_ResumeAudioStreamDevice(stream)) {
            SDL_SetAudioStreamPutCallback(stream, nullptr, nullptr);
            SDL_DestroyAudioStream(stream);
            self->_frame_bytes.store(0u, std::memory_order_release);
            self->_cap_bytes.store(0u, std::memory_order_release);
            return LHAL_IF_V2_IO_ERROR;
        }

        self->_stream        = stream;
        self->_active_format = *format;
        self->_owner_task    = runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_stream != nullptr) {
            SDL_SetAudioStreamPutCallback(self->_stream, nullptr, nullptr);
            SDL_DestroyAudioStream(self->_stream);
            self->_stream = nullptr;
        }
        self->_owner_task    = nullptr;
        self->_active_format = {};
        self->_frame_bytes.store(0u, std::memory_order_release);
        self->_cap_bytes.store(0u, std::memory_order_release);
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) {
            *out_stopped = 1u;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opRead(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                      size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task) || self->_stream == nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (frame_count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t fb  = self->_frame_bytes.load(std::memory_order_acquire);
        size_t req_bytes = 0u;
        if (fb == 0u || lhal::v2::audio::detail::mulOverflow(frame_count, fb, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const size_t max_int_frames = static_cast<size_t>(std::numeric_limits<int>::max()) / fb;
        const bool infinite         = (timeout_us == UINT32_MAX);
        const auto deadline         = infinite ? std::chrono::steady_clock::time_point::max()
                                               : (std::chrono::steady_clock::now() + std::chrono::microseconds(timeout_us));
        bool waited                 = false;

        for (;;) {
            if (self->isClosing()) {
                return LHAL_IF_V2_CLOSED;
            }
            const uint64_t seq = self->_cb_seq.load(std::memory_order_acquire);
            const int avail    = SDL_GetAudioStreamAvailable(self->_stream);
            if (avail < 0) {
                return LHAL_IF_V2_IO_ERROR;
            }
            const size_t avail_frames = static_cast<size_t>(avail) / fb;
            if (avail_frames > 0u) {
                if (!infinite && waited && std::chrono::steady_clock::now() >= deadline) {
                    return LHAL_IF_V2_TIMEOUT_ERROR;
                }
                const size_t take_frames = std::min({frame_count, avail_frames, max_int_frames});
                const int want_bytes     = static_cast<int>(take_frames * fb);
                const int got            = SDL_GetAudioStreamData(self->_stream, frames, want_bytes);
                if (got < 0) {
                    return LHAL_IF_V2_IO_ERROR;
                }
                const size_t got_frames = static_cast<size_t>(got) / fb;
                if (got_frames > 0u) {
                    if (out_frames != nullptr) {
                        *out_frames = got_frames;
                    }
                    return LHAL_IF_V2_OK;
                }
            }
            if (timeout_us == 0u) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            const lhal_if_v2_status_t wst =
                detail::waitForSeqChange(self->_mtx, self->_cv, self->_closing, self->_cb_seq, seq, infinite, deadline);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
            waited = true;
        }
    }

    static lhal_if_v2_status_t opReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task) || self->_stream == nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const int avail = SDL_GetAudioStreamAvailable(self->_stream);
        if (avail < 0) {
            return LHAL_IF_V2_IO_ERROR;
        }
        const size_t fb = self->_frame_bytes.load(std::memory_order_acquire);
        *out_frames     = (fb != 0u) ? (static_cast<size_t>(avail) / fb) : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetRange(void* ctx, uint64_t token, lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_range == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        out_range->min_centi_db  = detail::kMinGainCentiDb;
        out_range->max_centi_db  = detail::kMaxGainCentiDb;
        out_range->step_centi_db = 0u;
        out_range->step_count    = 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetGain(void* ctx, uint64_t token, int16_t centi_db,
                                          int16_t* out_applied_centi_db) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        const int16_t clamped = detail::clampCentiDb(centi_db);
        if (self->_stream != nullptr) {
            if (!SDL_SetAudioStreamGain(self->_stream, detail::gainFromCentiDb(clamped, self->_muted))) {
                return LHAL_IF_V2_IO_ERROR;
            }
        }
        self->_gain_centi_db = clamped;
        if (out_applied_centi_db != nullptr) {
            *out_applied_centi_db = clamped;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetGain(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_centi_db == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_centi_db = self->_gain_centi_db;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetMute(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        const bool next_muted = (muted != 0u);
        if (self->_stream != nullptr) {
            if (!SDL_SetAudioStreamGain(self->_stream, detail::gainFromCentiDb(self->_gain_centi_db, next_muted))) {
                return LHAL_IF_V2_IO_ERROR;
            }
        }
        self->_muted = next_muted;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetMute(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        CallGuard guard(self, token);
        if (!guard.entered()) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_muted == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_muted = self->_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Sdl3AudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) {
            static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Sdl3AudioIn::extGetRange, &Sdl3AudioIn::extSetGain,
                                                               &Sdl3AudioIn::extGetGain, &Sdl3AudioIn::extSetMute,
                                                               &Sdl3AudioIn::extGetMute};
            return &kGain;
        }
        return nullptr;
    }

    Sdl3AudioInConfig _cfg{};
    bool _sdl_audio_init                     = false;
    SDL_AudioStream* _stream                 = nullptr;
    lhal_if_v2_audio_format_t _active_format = {};
    std::atomic<size_t> _frame_bytes{0u};
    std::atomic<size_t> _cap_bytes{0u};
    std::atomic<bool> _in_put_cb{false};
    int16_t _gain_centi_db = 0;
    bool _muted            = false;
    std::atomic<bool> _running{false};
    void* _owner_task = nullptr;

    std::mutex _mtx;
    std::condition_variable _cv;
    std::condition_variable _close_cv;
    bool _closing        = false;
    size_t _active_calls = 0u;
    uint64_t _token      = 0u;
    std::atomic<uint64_t> _cb_seq{0u};
};

}  // namespace lhal::v2::variants::frameworks::posix::audio

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_AUDIO_SDL3_AUDIO_HPP_
