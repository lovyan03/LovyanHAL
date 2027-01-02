// SPDX-License-Identifier: MIT
//
// PDM-backed audio input adapter implementing lhal_if/v2/audio/input.h over
// `lhal::v2::pdm::RxAccessor` (16-bit mono S16_LE PCM capture).
#ifndef LHAL_V2_HAL_AUDIO_PDM_AUDIO_HPP_
#define LHAL_V2_HAL_AUDIO_PDM_AUDIO_HPP_

#include "../../../../lhal_if/v2/audio/input.hpp"
#include "../pdm/pdm.hpp"
#include "detail.hpp"
#include "i2s_audio.hpp"
#include "pa_switch.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::audio {

struct PdmAudioInConfig {
    lhal_if_v2_audio_format_t default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    bus::Wait lock_wait                      = bus::WaitFor::ms(1000u);
    /// Optional duplex/half-duplex coordinator. For shared-pin half-duplex
    /// hardware (pin reset on stop), use the on-demand `BusView` begin() overload.
    I2sDuplexCoordinator* coordinator = nullptr;
    bool has_buffer_level             = true;
};

/// Synchronous 16-bit mono audio input provider over `lhal::v2::pdm::RxAccessor`.
class PdmAudioIn {
public:
    PdmAudioIn()                             = default;
    PdmAudioIn(const PdmAudioIn&)            = delete;
    PdmAudioIn& operator=(const PdmAudioIn&) = delete;
    /// Destroy provider. Must not be destroyed from a non-owning task while a
    /// stream is active (member RxAccessor teardown closes any open Access).
    ~PdmAudioIn()
    {
        end();
    }

    lhal_if_v2_status_t begin(const pdm::BusHandle& bus, const PdmAudioInConfig& cfg = {}) noexcept
    {
        if (!bus.valid() || !isPdmFormat(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto prep = prepareRebegin();
        if (prep != LHAL_IF_V2_OK) {
            return prep;
        }
        const auto bind_rc = _rx.bind(bus);
        if (!bind_rc.has_value()) {
            return detail::toStatus(bind_rc.error());
        }
        const auto bn =
            bus::GlobalBusRegistry::instance().backendName(bus.token(), types::bus_kind_t::PDM, bus::BusRole::Master);
        const bool is_local_non_remote =
            bn.has_value() && bn.value() != nullptr && std::strcmp(bn.value(), "remote") != 0;
        return finishBegin(cfg, cfg.has_buffer_level && is_local_non_remote);
    }

    lhal_if_v2_status_t begin(pdm::IBus& bus, const PdmAudioInConfig& cfg = {}) noexcept
    {
        if (!isPdmFormat(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto prep = prepareRebegin();
        if (prep != LHAL_IF_V2_OK) {
            return prep;
        }
        const auto bind_rc = _rx.bind(bus);
        if (!bind_rc.has_value()) {
            return detail::toStatus(bind_rc.error());
        }
        const bool is_remote = (bus.backendName() != nullptr && std::strcmp(bus.backendName(), "remote") == 0);
        return finishBegin(cfg, cfg.has_buffer_level && !is_remote);
    }

    /// On-demand acquire mode: acquires the PDM bus on start() and closes it
    /// (if newly created) on stop(), releasing the shared I2S controller and pins.
    lhal_if_v2_status_t begin(pdm::BusView& bus_view, const pdm::BusConfig& bus_cfg,
                              const PdmAudioInConfig& cfg = {}) noexcept
    {
        if (bus_cfg.pin_clk < 0 || bus_cfg.pin_din < 0 || !isPdmFormat(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto prep = prepareRebegin();
        if (prep != LHAL_IF_V2_OK) {
            return prep;
        }
        _bus_view = &bus_view;
        _bus_cfg  = bus_cfg;
        return finishBegin(cfg, cfg.has_buffer_level && bus_view.hasLocalDomain());
    }

    /// Stop and invalidate all handles. Must be called after stop() or from
    /// the owning task; skips cross-task unlock and retains deferred state
    /// until the owning task calls end().
    void end() noexcept
    {
        _token                        = 0u;
        const bool active_or_deferred = _running.load(std::memory_order_acquire) || _cross_task_deferred;
        const bool cross_task_active  = active_or_deferred && !detail::sameOwnerTask(_owner_task);
        if (cross_task_active) {
            _cross_task_deferred = true;
            _running.store(false, std::memory_order_release);
            return;
        }
        _cross_task_deferred = false;
        if (_rx.inAccess()) {
            (void)_rx.endAccess();
        }
        const bool unbind_ok = _rx.unbind().has_value();
        if (_owned_bus.valid() || _owned_bus.owned()) {
            (void)_owned_bus.close();
        }
        const bool faulted     = _rx.accessUnlockFailed() || !unbind_ok;
        const bool still_owned = _owned_bus.owned();
        if (faulted) {
            _bus_faulted = true;
        }
        if (still_owned) {
            _pending_close = true;
        }
        if (!faulted && !still_owned) {
            if (_coord_reserved && _cfg.coordinator != nullptr) {
                _cfg.coordinator->releaseRx();
                _coord_reserved = false;
            }
            _bus_view      = nullptr;
            _pending_close = false;
            _bus_faulted   = false;
        }
        _running.store(false, std::memory_order_release);
        _has_partial_rx_byte = false;
        _partial_rx_byte     = 0u;
        _owner_task          = nullptr;
        _active_format       = {};
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&PdmAudioIn::opGetInfo,        &PdmAudioIn::opStart,
                                                        &PdmAudioIn::opStop,           &PdmAudioIn::opRead,
                                                        &PdmAudioIn::opReadableFrames, &PdmAudioIn::opQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _token};
    }

private:
    static bool isPdmFormat(const lhal_if_v2_audio_format_t& fmt) noexcept
    {
        return detail::isValidFormat(fmt) && fmt.sample_format == LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE &&
               fmt.channels == 1u;
    }

    lhal_if_v2_status_t prepareRebegin() noexcept
    {
        end();
        if (_cross_task_deferred) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (_owned_bus.owned() || _coord_reserved || _bus_faulted) {
            return _bus_faulted ? LHAL_IF_V2_IO_ERROR : LHAL_IF_V2_BUSY;
        }
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t finishBegin(const PdmAudioInConfig& cfg, bool has_buffer_level) noexcept
    {
        _cfg              = cfg;
        _has_buffer_level = has_buffer_level;
        _running.store(false, std::memory_order_release);
        _cross_task_deferred = false;
        _pending_close       = false;
        _bus_faulted         = false;
        _coord_reserved      = false;
        _has_partial_rx_byte = false;
        _partial_rx_byte     = 0u;
        _owner_task          = nullptr;
        _active_format       = {};
        _token               = nextToken();
        return LHAL_IF_V2_OK;
    }

    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    bool isHalfDuplex() const noexcept
    {
        return _cfg.coordinator != nullptr && _cfg.coordinator->isHalfDuplexExclusive();
    }

    lhal_if_v2_status_t releaseRxAccessAndBus(lhal_if_v2_status_t first_err) noexcept
    {
        lhal_if_v2_status_t st = first_err;
        if (_rx.inAccess()) {
            const auto end_rc = _rx.endAccess();
            if (!end_rc.has_value() && st == LHAL_IF_V2_OK) {
                st = detail::toStatus(end_rc.error());
            }
        }
        bool unbind_ok = true;
        if (_bus_view != nullptr) {
            const auto unbind_rc = _rx.unbind();
            if (!unbind_rc.has_value()) {
                unbind_ok = false;
                if (st == LHAL_IF_V2_OK) {
                    st = detail::toStatus(unbind_rc.error());
                }
            }
        }
        if (_rx.accessUnlockFailed() || !unbind_ok) {
            _bus_faulted = true;
            return st != LHAL_IF_V2_OK ? st : LHAL_IF_V2_IO_ERROR;
        }
        if (_bus_view != nullptr && (_owned_bus.valid() || _owned_bus.owned())) {
            const auto close_rc = _owned_bus.close();
            if (!close_rc.has_value() && st == LHAL_IF_V2_OK) {
                st = detail::toStatus(close_rc.error());
            }
            if (_owned_bus.owned()) {
                _pending_close = true;
                return st != LHAL_IF_V2_OK ? st : LHAL_IF_V2_BUSY;
            }
        }
        _pending_close = false;
        if (_coord_reserved && _cfg.coordinator != nullptr) {
            _cfg.coordinator->releaseRx();
            _coord_reserved = false;
        }
        return st;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<PdmAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_cfg.default_format;
        if (self->_cfg.coordinator != nullptr) {
            out_info->peer_active_format = self->_cfg.coordinator->peerForRx();
        }
        uint32_t caps = self->_has_buffer_level ? LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL : LHAL_IF_V2_AUDIO_CAP_NONE;
        if (self->isHalfDuplex()) {
            caps |= LHAL_IF_V2_AUDIO_CAP_HALF_DUPLEX;
        }
        out_info->caps  = caps;
        out_info->state = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                         : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<PdmAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (format->sample_format != LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE || format->channels != 1u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_bus_faulted) {
            return LHAL_IF_V2_IO_ERROR;
        }
        if (self->_pending_close) {
            if (self->_owned_bus.valid() || self->_owned_bus.owned()) {
                const auto close_rc = self->_owned_bus.close();
                if (self->_owned_bus.owned()) {
                    return !close_rc.has_value() ? detail::toStatus(close_rc.error()) : LHAL_IF_V2_BUSY;
                }
            }
            self->_pending_close = false;
            if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                self->_cfg.coordinator->releaseRx();
                self->_coord_reserved = false;
            }
        }
        if (self->_cfg.coordinator != nullptr) {
            const auto rc = self->_cfg.coordinator->reserveRx(*format);
            if (rc != LHAL_IF_V2_OK) {
                return rc;
            }
            self->_coord_reserved = true;
        }

        if (self->_bus_view != nullptr) {
            const auto acq = self->_owned_bus.acquireOpen(*self->_bus_view, self->_bus_cfg);
            if (!acq.has_value()) {
                if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseRx();
                    self->_coord_reserved = false;
                }
                return detail::toStatus(acq.error());
            }
            // Shared-pin half-duplex boards require exclusive bus ownership so
            // stop() can close and reset shared pins before switching direction.
            if (self->isHalfDuplex() && !self->_owned_bus.owned()) {
                (void)self->_owned_bus.close();
                if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseRx();
                    self->_coord_reserved = false;
                }
                return LHAL_IF_V2_BUSY;
            }
            const auto bind_rc = self->_rx.bind(self->_owned_bus.handle());
            if (!bind_rc.has_value()) {
                (void)self->_owned_bus.close();
                if (self->_owned_bus.owned()) {
                    self->_pending_close = true;
                } else if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseRx();
                    self->_coord_reserved = false;
                }
                return detail::toStatus(bind_rc.error());
            }
        }

        pdm::AccessConfig acfg{};
        acfg.setLockWait(self->_cfg.lock_wait)
            .setSampleRateHz(format->sample_rate_hz)
            .setBitsPerSample(16u)
            .setChannels(1u)
            .setReadTimeout(bus::WaitFor::ms(1000u));

        auto rc = self->_rx.setConfig(acfg);
        if (rc.has_value()) {
            rc = self->_rx.beginAccess();
        }
        if (!rc.has_value()) {
            bool unbind_ok = true;
            if (self->_bus_view != nullptr) {
                unbind_ok = self->_rx.unbind().has_value();
            }
            if (self->_rx.accessUnlockFailed() || !unbind_ok) {
                self->_bus_faulted = true;
            } else {
                if (self->_bus_view != nullptr && (self->_owned_bus.valid() || self->_owned_bus.owned())) {
                    (void)self->_owned_bus.close();
                }
                if (self->_owned_bus.owned()) {
                    self->_pending_close = true;
                } else if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseRx();
                    self->_coord_reserved = false;
                }
            }
            return detail::toStatus(rc.error());
        }

        self->_active_format       = *format;
        self->_has_partial_rx_byte = false;
        self->_partial_rx_byte     = 0u;
        self->_owner_task          = runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<PdmAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }

        const auto end_st          = self->releaseRxAccessAndBus(LHAL_IF_V2_OK);
        self->_has_partial_rx_byte = false;
        self->_partial_rx_byte     = 0u;
        self->_active_format       = {};
        self->_owner_task          = nullptr;
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) {
            *out_stopped = 1u;
        }
        return end_st;
    }

    static lhal_if_v2_status_t opRead(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                      size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<PdmAudioIn*>(ctx);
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
        constexpr size_t kFrameBytes = 2u;  // 16-bit mono S16_LE
        size_t req_bytes             = 0u;
        if (detail::mulOverflow(frame_count, kFrameBytes, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        auto* dst              = static_cast<uint8_t*>(frames);
        const size_t pref_len  = self->_has_partial_rx_byte ? 1u : 0u;
        const size_t read_want = req_bytes - pref_len;

        pdm::detail::ScopedReadTimeout timeout_guard{self->_rx, detail::waitFromTimeoutUs(timeout_us)};
        const auto rc = self->_rx.read(dst + pref_len, read_want);
        if (!rc.has_value()) {
            if (rc.error() == error::error_t::TIMEOUT_ERROR) {
                return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
            }
            return detail::toStatus(rc.error());
        }
        const size_t got = rc.value();
        if (got == 0u) {
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        if (pref_len != 0u) {
            dst[0] = self->_partial_rx_byte;
        }
        const size_t total      = pref_len + got;
        const size_t got_frames = total / kFrameBytes;
        if ((total & 1u) != 0u) {
            self->_partial_rx_byte     = dst[got_frames * kFrameBytes];
            self->_has_partial_rx_byte = true;
        } else {
            self->_has_partial_rx_byte = false;
        }
        if (got_frames == 0u) {
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        if (out_frames != nullptr) {
            *out_frames = got_frames;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<PdmAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_has_buffer_level) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const auto rc = self->_rx.readableBytes();
        if (!rc.has_value()) {
            return detail::toStatus(rc.error());
        }
        const size_t carry = self->_has_partial_rx_byte ? 1u : 0u;
        *out_frames        = (rc.value() + carry) / 2u;
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* /*ctx*/, uint64_t /*token*/, uint32_t /*ext_id*/) noexcept
    {
        return nullptr;
    }

    pdm::RxAccessor _rx{};
    pdm::BusView* _bus_view = nullptr;
    pdm::BusConfig _bus_cfg{};
    bus::OwnedBus<pdm::BusHandle> _owned_bus{};
    PdmAudioInConfig _cfg{};
    lhal_if_v2_audio_format_t _active_format = {};
    uint8_t _partial_rx_byte                 = 0u;
    bool _has_partial_rx_byte                = false;
    bool _has_buffer_level                   = true;
    std::atomic<bool> _running{false};
    bool _cross_task_deferred = false;
    bool _pending_close       = false;
    bool _bus_faulted         = false;
    bool _coord_reserved      = false;
    void* _owner_task         = nullptr;
    uint64_t _token           = 0u;
};

}  // namespace lhal::v2::audio

#endif  // LHAL_V2_HAL_AUDIO_PDM_AUDIO_HPP_
