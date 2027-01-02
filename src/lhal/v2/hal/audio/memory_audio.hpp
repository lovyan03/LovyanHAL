// SPDX-License-Identifier: MIT
//
// Zero-dependency memory-backed audio output and input providers implementing
// lhal_if/v2/audio/{output,input}.h. Suitable for host/unit tests, offline PCM
// capture/playback, and cross-backend verification.
#ifndef LHAL_V2_HAL_AUDIO_MEMORY_AUDIO_HPP_
#define LHAL_V2_HAL_AUDIO_MEMORY_AUDIO_HPP_

#include "../../../../lhal_if/v2/audio/input.hpp"
#include "../../../../lhal_if/v2/audio/output.hpp"
#include "detail.hpp"
#include "pa_switch.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::audio {

/// Memory-backed audio output provider writing interleaved PCM frames into a
/// caller-owned byte buffer. Supports `EXT_DRAIN` (all accepted frames are
/// already written to memory) and `CAP_BUFFER_LEVEL`.
/// Restarting after `stop()` preserves `writtenBytes()` for append semantics;
/// changing to a format whose frame byte size does not divide `writtenBytes()`
/// returns `LHAL_IF_V2_INVALID_ARGUMENT` until `clear()` is called.
class MemoryAudioOut {
public:
    MemoryAudioOut()                                 = default;
    MemoryAudioOut(const MemoryAudioOut&)            = delete;
    MemoryAudioOut& operator=(const MemoryAudioOut&) = delete;
    ~MemoryAudioOut()
    {
        end();
    }

    /// Attach a caller-owned destination buffer. Does not allocate.
    /// `eof_on_full`: when true, a full buffer returns `END_OF_STREAM` on zero
    /// progress; when false (default), returns `WOULD_BLOCK` (0 us) or
    /// `TIMEOUT_ERROR` (> 0 us), modeling a streaming FIFO.
    lhal_if_v2_status_t begin(uint8_t* buffer, size_t capacity_bytes,
                              lhal_if_v2_audio_format_t default_format = {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE,
                                                                          2u, 0u},
                              bool eof_on_full                         = false) noexcept
    {
        if (buffer == nullptr && capacity_bytes != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isValidFormat(default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        _buffer         = buffer;
        _capacity_bytes = capacity_bytes;
        _written_bytes  = 0u;
        _default_format = default_format;
        _active_format  = {};
        _eof_on_full    = eof_on_full;
        _running.store(false, std::memory_order_release);
        _owner_task = nullptr;
        _token      = nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token = 0u;
        _running.store(false, std::memory_order_release);
        _owner_task     = nullptr;
        _active_format  = {};
        _buffer         = nullptr;
        _capacity_bytes = 0u;
        _written_bytes  = 0u;
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{
            &MemoryAudioOut::opGetInfo, &MemoryAudioOut::opStart,          &MemoryAudioOut::opStop,
            &MemoryAudioOut::opWrite,   &MemoryAudioOut::opWritableFrames, &MemoryAudioOut::opQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _token};
    }

    size_t writtenBytes() const noexcept
    {
        return _written_bytes;
    }

    size_t writtenFrames() const noexcept
    {
        const size_t fb = lhal_if_v2_audio_frame_bytes(&_active_format);
        return fb != 0u ? (_written_bytes / fb) : 0u;
    }

    const lhal_if_v2_audio_format_t& activeFormat() const noexcept
    {
        return _active_format;
    }

    /// Clear written data so additional frames can be accepted.
    void clear() noexcept
    {
        _written_bytes = 0u;
    }

private:
    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_default_format;
        out_info->caps           = LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN;
        out_info->state          = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                                  : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const size_t fb = lhal_if_v2_audio_frame_bytes(format);
        if (fb == 0u || (self->_written_bytes % fb) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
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
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        self->_owner_task = nullptr;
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
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (frame_count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t fb  = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        size_t req_bytes = 0u;
        if (fb == 0u || detail::mulOverflow(frame_count, fb, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t avail_bytes  = self->_capacity_bytes - self->_written_bytes;
        const size_t avail_frames = avail_bytes / fb;
        if (avail_frames == 0u) {
            if (self->_eof_on_full) {
                return LHAL_IF_V2_END_OF_STREAM;
            }
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        const size_t take_frames = (frame_count < avail_frames) ? frame_count : avail_frames;
        const size_t take_bytes  = take_frames * fb;
        std::memcpy(self->_buffer + self->_written_bytes, frames, take_bytes);
        self->_written_bytes += take_bytes;
        if (out_frames != nullptr) {
            *out_frames = take_frames;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const size_t fb = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        *out_frames     = fb != 0u ? ((self->_capacity_bytes - self->_written_bytes) / fb) : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opDrain(void* ctx, uint64_t token, uint32_t /*timeout_us*/) noexcept
    {
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<MemoryAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_DRAIN) {
            static constexpr lhal_if_v2_audio_ext_drain_t kDrain{&MemoryAudioOut::opDrain};
            return &kDrain;
        }
        return nullptr;
    }

    uint8_t* _buffer                          = nullptr;
    size_t _capacity_bytes                    = 0u;
    size_t _written_bytes                     = 0u;
    lhal_if_v2_audio_format_t _default_format = {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    lhal_if_v2_audio_format_t _active_format  = {};
    bool _eof_on_full                         = false;
    std::atomic<bool> _running{false};
    void* _owner_task = nullptr;
    uint64_t _token   = 0u;
};

/// Memory-backed audio input provider reading interleaved PCM frames from a
/// caller-owned byte buffer.
/// Restarting after `stop()` preserves `readBytes()`; changing to a format
/// whose frame byte size does not divide `readBytes()` returns
/// `LHAL_IF_V2_INVALID_ARGUMENT` until `rewind()` is called.
class MemoryAudioIn {
public:
    MemoryAudioIn()                                = default;
    MemoryAudioIn(const MemoryAudioIn&)            = delete;
    MemoryAudioIn& operator=(const MemoryAudioIn&) = delete;
    ~MemoryAudioIn()
    {
        end();
    }

    lhal_if_v2_status_t begin(const uint8_t* buffer, size_t size_bytes,
                              lhal_if_v2_audio_format_t default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE,
                                                                          1u, 0u},
                              bool eof_on_empty                        = false) noexcept
    {
        if (buffer == nullptr && size_bytes != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isValidFormat(default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        _buffer         = buffer;
        _size_bytes     = size_bytes;
        _read_pos       = 0u;
        _default_format = default_format;
        _active_format  = {};
        _eof_on_empty   = eof_on_empty;
        _running.store(false, std::memory_order_release);
        _owner_task = nullptr;
        _token      = nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token = 0u;
        _running.store(false, std::memory_order_release);
        _owner_task    = nullptr;
        _active_format = {};
        _buffer        = nullptr;
        _size_bytes    = 0u;
        _read_pos      = 0u;
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&MemoryAudioIn::opGetInfo,        &MemoryAudioIn::opStart,
                                                        &MemoryAudioIn::opStop,           &MemoryAudioIn::opRead,
                                                        &MemoryAudioIn::opReadableFrames, &MemoryAudioIn::opQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _token};
    }

    void rewind() noexcept
    {
        _read_pos = 0u;
    }

    size_t readBytes() const noexcept
    {
        return _read_pos;
    }

private:
    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<MemoryAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_default_format;
        out_info->caps           = LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL;
        out_info->state          = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                                  : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<MemoryAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const size_t fb = lhal_if_v2_audio_frame_bytes(format);
        if (fb == 0u || (self->_read_pos % fb) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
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
        auto* self = static_cast<MemoryAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        self->_owner_task = nullptr;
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
        auto* self = static_cast<MemoryAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (frame_count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t fb  = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        size_t req_bytes = 0u;
        if (fb == 0u || detail::mulOverflow(frame_count, fb, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t avail_bytes  = self->_size_bytes - self->_read_pos;
        const size_t avail_frames = avail_bytes / fb;
        if (avail_frames == 0u) {
            if (self->_eof_on_empty) {
                return LHAL_IF_V2_END_OF_STREAM;
            }
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        const size_t take_frames = (frame_count < avail_frames) ? frame_count : avail_frames;
        const size_t take_bytes  = take_frames * fb;
        std::memcpy(frames, self->_buffer + self->_read_pos, take_bytes);
        self->_read_pos += take_bytes;
        if (out_frames != nullptr) {
            *out_frames = take_frames;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<MemoryAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const size_t fb = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        *out_frames     = fb != 0u ? ((self->_size_bytes - self->_read_pos) / fb) : 0u;
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* /*ctx*/, uint64_t /*token*/, uint32_t /*ext_id*/) noexcept
    {
        return nullptr;
    }

    const uint8_t* _buffer                    = nullptr;
    size_t _size_bytes                        = 0u;
    size_t _read_pos                          = 0u;
    lhal_if_v2_audio_format_t _default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    lhal_if_v2_audio_format_t _active_format  = {};
    bool _eof_on_empty                        = false;
    std::atomic<bool> _running{false};
    void* _owner_task = nullptr;
    uint64_t _token   = 0u;
};

}  // namespace lhal::v2::audio

#endif  // LHAL_V2_HAL_AUDIO_MEMORY_AUDIO_HPP_
