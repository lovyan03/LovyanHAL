// SPDX-License-Identifier: MIT
//
// I2S-backed audio output and input adapters implementing
// lhal_if/v2/audio/{output,input}.h over `lhal::v2::i2s`.
//
// - Lazy DMA activation: underlying I2S channels are created on the first
//   start() (via i2s::TxAccessor/RxAccessor::beginAccess()), so unused audio
//   devices consume zero DMA memory.
// - Optional external PA switch sequencing: start() stabilizes clocks before
//   enabling PA (and attempts PA OFF before stopping clocks if PA ON fails);
//   stop() disables PA before releasing the I2S Access.
// - Optional I2sDuplexCoordinator: atomically enforces shared format across
//   full-duplex TX/RX streams or mutual exclusion across half-duplex shared-pin
//   pairs, exposing `peer_active_format` and `CAP_HALF_DUPLEX` via get_info().
// - EXT_DRAIN is intentionally not offered on ESP-IDF I2S until hardware tail
//   emission is verified independently of silent auto_clear callbacks.
#ifndef LHAL_V2_HAL_AUDIO_I2S_AUDIO_HPP_
#define LHAL_V2_HAL_AUDIO_I2S_AUDIO_HPP_

#include "../../../../lhal_if/v2/audio/input.hpp"
#include "../../../../lhal_if/v2/audio/output.hpp"
#include "../i2s/i2s.hpp"
#include "../runtime/runtime.hpp"
#include "detail.hpp"
#include "pa_switch.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::audio {

/// Shared format coordinator for full-duplex I2S pairs (either one duplex
/// codec or separate amplifier + ADC sharing an I2S controller) or half-duplex
/// mutually exclusive pairs (e.g. I2S speaker and PDM mic sharing GPIO 0).
class I2sDuplexCoordinator {
public:
    explicit I2sDuplexCoordinator(bool half_duplex_exclusive = false) noexcept
        : _half_duplex_exclusive(half_duplex_exclusive)
    {
    }
    I2sDuplexCoordinator(const I2sDuplexCoordinator&)            = delete;
    I2sDuplexCoordinator& operator=(const I2sDuplexCoordinator&) = delete;

    bool isHalfDuplexExclusive() const noexcept
    {
        return _half_duplex_exclusive;
    }

    lhal_if_v2_status_t reserveTx(const lhal_if_v2_audio_format_t& fmt) noexcept
    {
        runtime::MutexGuard lock{_mutex};
        if (_tx_active) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (_rx_active && (_half_duplex_exclusive || !lhal_if_v2_audio_format_equals(&_rx_fmt, &fmt))) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        _tx_active = true;
        _tx_fmt    = fmt;
        return LHAL_IF_V2_OK;
    }

    void releaseTx() noexcept
    {
        runtime::MutexGuard lock{_mutex};
        _tx_active = false;
        _tx_fmt    = {};
    }

    lhal_if_v2_status_t reserveRx(const lhal_if_v2_audio_format_t& fmt) noexcept
    {
        runtime::MutexGuard lock{_mutex};
        if (_rx_active) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (_tx_active && (_half_duplex_exclusive || !lhal_if_v2_audio_format_equals(&_tx_fmt, &fmt))) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        _rx_active = true;
        _rx_fmt    = fmt;
        return LHAL_IF_V2_OK;
    }

    void releaseRx() noexcept
    {
        runtime::MutexGuard lock{_mutex};
        _rx_active = false;
        _rx_fmt    = {};
    }

    lhal_if_v2_audio_format_t peerForTx() noexcept
    {
        runtime::MutexGuard lock{_mutex};
        return _rx_active ? _rx_fmt : lhal_if_v2_audio_format_t{};
    }

    lhal_if_v2_audio_format_t peerForRx() noexcept
    {
        runtime::MutexGuard lock{_mutex};
        return _tx_active ? _tx_fmt : lhal_if_v2_audio_format_t{};
    }

private:
    runtime::Mutex _mutex;
    bool _half_duplex_exclusive       = false;
    bool _tx_active                   = false;
    bool _rx_active                   = false;
    lhal_if_v2_audio_format_t _tx_fmt = {};
    lhal_if_v2_audio_format_t _rx_fmt = {};
};

struct I2sAudioOutConfig {
    lhal_if_v2_audio_format_t default_format = {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    PaSwitchHandle pa_switch{};
    uint32_t pa_enable_delay_ms  = 0u;
    uint32_t pa_disable_delay_ms = 0u;
    bus::Wait lock_wait          = bus::WaitFor::ms(1000u);
    /// Optional duplex/half-duplex coordinator. For shared-pin half-duplex
    /// hardware (pin reset on stop), use the on-demand `BusView` begin() overload.
    I2sDuplexCoordinator* coordinator = nullptr;
    bool has_buffer_level             = true;  ///< Clear for remote I2S proxies whose writableBytes() is always 0.
};

struct I2sAudioInConfig {
    lhal_if_v2_audio_format_t default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    bus::Wait lock_wait                      = bus::WaitFor::ms(1000u);
    I2sDuplexCoordinator* coordinator        = nullptr;
    bool has_buffer_level                    = true;
};

/// Synchronous audio output provider over `lhal::v2::i2s::TxAccessor`.
class I2sAudioOut {
public:
    I2sAudioOut()                              = default;
    I2sAudioOut(const I2sAudioOut&)            = delete;
    I2sAudioOut& operator=(const I2sAudioOut&) = delete;
    /// Destroy provider. Must not be destroyed from a non-owning task while a
    /// stream is active (member TxAccessor teardown closes any open Access).
    ~I2sAudioOut()
    {
        end();
    }

    lhal_if_v2_status_t begin(const i2s::BusHandle& bus, const I2sAudioOutConfig& cfg = {}) noexcept
    {
        if (!bus.valid() || !detail::isValidFormat(cfg.default_format) ||
            !detail::isBaselineS16Le(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto prep = prepareRebegin();
        if (prep != LHAL_IF_V2_OK) {
            return prep;
        }
        const auto bind_rc = _tx.bind(bus);
        if (!bind_rc.has_value()) {
            return detail::toStatus(bind_rc.error());
        }
        const auto bn =
            bus::GlobalBusRegistry::instance().backendName(bus.token(), types::bus_kind_t::I2S, bus::BusRole::Master);
        const bool is_local_non_remote =
            bn.has_value() && bn.value() != nullptr && std::strcmp(bn.value(), "remote") != 0;
        return finishBegin(cfg, cfg.has_buffer_level && is_local_non_remote);
    }

    lhal_if_v2_status_t begin(i2s::IBus& bus, const I2sAudioOutConfig& cfg = {}) noexcept
    {
        if (!detail::isValidFormat(cfg.default_format) || !detail::isBaselineS16Le(cfg.default_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto prep = prepareRebegin();
        if (prep != LHAL_IF_V2_OK) {
            return prep;
        }
        const auto bind_rc = _tx.bind(bus);
        if (!bind_rc.has_value()) {
            return detail::toStatus(bind_rc.error());
        }
        const bool is_remote = (bus.backendName() != nullptr && std::strcmp(bus.backendName(), "remote") == 0);
        return finishBegin(cfg, cfg.has_buffer_level && !is_remote);
    }

    /// On-demand acquire mode: acquires the I2S bus on start() and closes it
    /// (if newly created) on stop(), releasing both DMA and GPIO matrix pins.
    lhal_if_v2_status_t begin(i2s::BusView& bus_view, const i2s::BusConfig& bus_cfg,
                              const I2sAudioOutConfig& cfg = {}) noexcept
    {
        if (bus_cfg.pin_bclk < 0 || bus_cfg.pin_ws < 0 || bus_cfg.pin_dout < 0 ||
            !detail::isValidFormat(cfg.default_format) || !detail::isBaselineS16Le(cfg.default_format)) {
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
    /// the owning task; if called from another task while an Access is active,
    /// skips cross-task unlock and retains deferred state until the owning task
    /// calls end().
    void end() noexcept
    {
        _token = 0u;
        const bool active_or_deferred =
            _running.load(std::memory_order_acquire) || _pending_pa_off || _cross_task_deferred;
        const bool cross_task_active = active_or_deferred && !detail::sameOwnerTask(_owner_task);
        if (_pa_enabled && _cfg.pa_switch.valid()) {
            (void)_cfg.pa_switch.setEnabled(false);
            if (_cfg.pa_disable_delay_ms != 0u) {
                runtime::delayMs(_cfg.pa_disable_delay_ms);
            }
            _pa_enabled = false;
        }
        if (cross_task_active) {
            // Preserve _owner_task, _cfg, _coord_reserved, and _owned_bus so
            // repeated non-owner end()/begin() calls never unlock another
            // task's mutex or strand the coordinator reservation.
            _cross_task_deferred = true;
            _running.store(false, std::memory_order_release);
            _pending_pa_off = false;
            return;
        }
        _cross_task_deferred = false;
        if (_tx.inAccess()) {
            (void)_tx.endAccess();
        }
        const bool unbind_ok = _tx.unbind().has_value();
        if (_owned_bus.valid() || _owned_bus.owned()) {
            (void)_owned_bus.close();
        }
        const bool faulted     = _tx.accessUnlockFailed() || !unbind_ok;
        const bool still_owned = _owned_bus.owned();
        if (faulted) {
            _bus_faulted = true;
        }
        if (still_owned) {
            _pending_close = true;
        }
        if (!faulted && !still_owned) {
            if (_coord_reserved && _cfg.coordinator != nullptr) {
                _cfg.coordinator->releaseTx();
                _coord_reserved = false;
            }
            _bus_view      = nullptr;
            _pending_close = false;
            _bus_faulted   = false;
        }
        _running.store(false, std::memory_order_release);
        _pending_pa_off     = false;
        _owner_task         = nullptr;
        _pending_tail_bytes = 0u;
        _active_format      = {};
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&I2sAudioOut::opGetInfo,        &I2sAudioOut::opStart,
                                                         &I2sAudioOut::opStop,           &I2sAudioOut::opWrite,
                                                         &I2sAudioOut::opWritableFrames, &I2sAudioOut::opQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _token};
    }

private:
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

    lhal_if_v2_status_t finishBegin(const I2sAudioOutConfig& cfg, bool has_buffer_level) noexcept
    {
        _cfg              = cfg;
        _has_buffer_level = has_buffer_level;
        _running.store(false, std::memory_order_release);
        _cross_task_deferred = false;
        _pending_pa_off      = false;
        _pending_close       = false;
        _bus_faulted         = false;
        _pa_enabled          = false;
        _coord_reserved      = false;
        _owner_task          = nullptr;
        _pending_tail_bytes  = 0u;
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

    // Releases TX Access, unbinds/closes on-demand bus, and releases the
    // coordinator only when unlock and bus close actually succeeded.
    lhal_if_v2_status_t releaseTxAccessAndBus(lhal_if_v2_status_t first_err) noexcept
    {
        lhal_if_v2_status_t st = first_err;
        if (_tx.inAccess()) {
            const auto end_rc = _tx.endAccess();
            if (!end_rc.has_value() && st == LHAL_IF_V2_OK) {
                st = detail::toStatus(end_rc.error());
            }
        }
        bool unbind_ok = true;
        if (_bus_view != nullptr) {
            const auto unbind_rc = _tx.unbind();
            if (!unbind_rc.has_value()) {
                unbind_ok = false;
                if (st == LHAL_IF_V2_OK) {
                    st = detail::toStatus(unbind_rc.error());
                }
            }
        }
        if (_tx.accessUnlockFailed() || !unbind_ok) {
            // Lock release failed: lower bus is fenced broken and handle gate
            // remains entered. Retain coordinator reservation so opposite
            // direction never touches shared hardware while unclosed.
            _bus_faulted = true;
            return st != LHAL_IF_V2_OK ? st : LHAL_IF_V2_IO_ERROR;
        }
        if (_bus_view != nullptr && (_owned_bus.valid() || _owned_bus.owned())) {
            const auto close_rc = _owned_bus.close();
            if (!close_rc.has_value() && st == LHAL_IF_V2_OK) {
                st = detail::toStatus(close_rc.error());
            }
            if (_owned_bus.owned()) {
                // Bus still occupies registry/pins; keep coordinator reserved
                // until a later start() or end() closes it.
                _pending_close = true;
                return st != LHAL_IF_V2_OK ? st : LHAL_IF_V2_BUSY;
            }
        }
        _pending_close = false;
        if (_coord_reserved && _cfg.coordinator != nullptr) {
            _cfg.coordinator->releaseTx();
            _coord_reserved = false;
        }
        return st;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<I2sAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_cfg.default_format;
        if (self->_cfg.coordinator != nullptr) {
            out_info->peer_active_format = self->_cfg.coordinator->peerForTx();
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
        auto* self = static_cast<I2sAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isBaselineS16Le(*format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_bus_faulted) {
            return LHAL_IF_V2_IO_ERROR;
        }

        // Recover any PA-uncertain / TX-active state left by an earlier failed
        // start() whose PA OFF rollback failed transiently.
        if (self->_pending_pa_off) {
            if (!detail::sameOwnerTask(self->_owner_task)) {
                return LHAL_IF_V2_INVALID_STATE;
            }
            if (self->_pa_enabled && self->_cfg.pa_switch.valid()) {
                const auto pa_off = self->_cfg.pa_switch.setEnabled(false);
                if (pa_off != LHAL_IF_V2_OK && !detail::isPermanentPaError(pa_off)) {
                    return pa_off;
                }
                if (pa_off == LHAL_IF_V2_OK && self->_cfg.pa_disable_delay_ms != 0u) {
                    runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
                self->_pa_enabled = false;
            }
            self->_pending_pa_off = false;
            self->_owner_task     = nullptr;
            const auto rel_st     = self->releaseTxAccessAndBus(LHAL_IF_V2_OK);
            if (self->_bus_faulted || self->_pending_close) {
                return rel_st != LHAL_IF_V2_OK ? rel_st : LHAL_IF_V2_IO_ERROR;
            }
        } else if (self->_pending_close) {
            if (self->_owned_bus.valid() || self->_owned_bus.owned()) {
                const auto close_rc = self->_owned_bus.close();
                if (self->_owned_bus.owned()) {
                    return !close_rc.has_value() ? detail::toStatus(close_rc.error()) : LHAL_IF_V2_BUSY;
                }
            }
            self->_pending_close = false;
            if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                self->_cfg.coordinator->releaseTx();
                self->_coord_reserved = false;
            }
        }

        if (self->_cfg.coordinator != nullptr) {
            const auto rc = self->_cfg.coordinator->reserveTx(*format);
            if (rc != LHAL_IF_V2_OK) {
                return rc;
            }
            self->_coord_reserved = true;
        }

        if (self->_bus_view != nullptr) {
            const auto acq = self->_owned_bus.acquireOpen(*self->_bus_view, self->_bus_cfg);
            if (!acq.has_value()) {
                if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseTx();
                    self->_coord_reserved = false;
                }
                return detail::toStatus(acq.error());
            }
            // Shared-pin half-duplex boards require exclusive bus ownership so
            // stop() can close and reset shared pins before switching direction.
            if (self->isHalfDuplex() && !self->_owned_bus.owned()) {
                (void)self->_owned_bus.close();
                if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseTx();
                    self->_coord_reserved = false;
                }
                return LHAL_IF_V2_BUSY;
            }
            const auto bind_rc = self->_tx.bind(self->_owned_bus.handle());
            if (!bind_rc.has_value()) {
                (void)self->_owned_bus.close();
                if (self->_owned_bus.owned()) {
                    self->_pending_close = true;
                } else if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseTx();
                    self->_coord_reserved = false;
                }
                return detail::toStatus(bind_rc.error());
            }
        }

        i2s::AccessConfig acfg{};
        acfg.setLockWait(self->_cfg.lock_wait)
            .setSampleRateHz(format->sample_rate_hz)
            .setBitsPerSample(16u)
            .setChannels(format->channels)
            .setWriteTimeout(bus::WaitFor::ms(1000u));

        auto rc = self->_tx.setConfig(acfg);
        if (rc.has_value()) {
            rc = self->_tx.beginAccess();
        }
        if (!rc.has_value()) {
            bool unbind_ok = true;
            if (self->_bus_view != nullptr) {
                unbind_ok = self->_tx.unbind().has_value();
            }
            if (self->_tx.accessUnlockFailed() || !unbind_ok) {
                self->_bus_faulted = true;
            } else {
                if (self->_bus_view != nullptr && (self->_owned_bus.valid() || self->_owned_bus.owned())) {
                    (void)self->_owned_bus.close();
                }
                if (self->_owned_bus.owned()) {
                    self->_pending_close = true;
                } else if (self->_coord_reserved && self->_cfg.coordinator != nullptr) {
                    self->_cfg.coordinator->releaseTx();
                    self->_coord_reserved = false;
                }
            }
            return detail::toStatus(rc.error());
        }

        if (self->_cfg.pa_switch.valid()) {
            if (self->_cfg.pa_enable_delay_ms != 0u) {
                runtime::delayMs(self->_cfg.pa_enable_delay_ms);
            }
            const auto pa_rc = self->_cfg.pa_switch.setEnabled(true);
            if (pa_rc != LHAL_IF_V2_OK) {
                // Hardware write may have already enabled the PA even when
                // setEnabled(true) reported an error (e.g., I2C endAccess fail).
                // Attempt PA OFF before stopping I2S clocks.
                const auto pa_off = self->_cfg.pa_switch.setEnabled(false);
                if (pa_off != LHAL_IF_V2_OK && !detail::isPermanentPaError(pa_off)) {
                    // PA state remains uncertain: keep clocks and coordinator
                    // reservation intact while stream stays STOPPED so the next
                    // start() or end() retries PA OFF first.
                    self->_pa_enabled     = true;
                    self->_pending_pa_off = true;
                    self->_owner_task     = runtime::currentTaskId();
                    return pa_rc;
                }
                if (pa_off == LHAL_IF_V2_OK && self->_cfg.pa_disable_delay_ms != 0u) {
                    runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
                self->_pa_enabled = false;
                (void)self->releaseTxAccessAndBus(LHAL_IF_V2_OK);
                return pa_rc;
            }
            self->_pa_enabled = true;
        }

        self->_active_format      = *format;
        self->_pending_tail_bytes = 0u;
        self->_pending_pa_off     = false;
        self->_owner_task         = runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<I2sAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }

        lhal_if_v2_status_t end_st = LHAL_IF_V2_OK;
        // Disable PA first while clocks remain valid; for transient errors keep
        // the session unconsumed in pending-PA-off state so the owning task can
        // retry stop(). Permanent PA failures (CLOSED/UNSUPPORTED) proceed to
        // bus release instead of wedging the stream permanently.
        if (self->_pa_enabled && self->_cfg.pa_switch.valid()) {
            const auto pa_rc = self->_cfg.pa_switch.setEnabled(false);
            if (pa_rc != LHAL_IF_V2_OK) {
                if (!detail::isPermanentPaError(pa_rc)) {
                    self->_pending_pa_off = true;
                    return pa_rc;
                }
                end_st            = pa_rc;
                self->_pa_enabled = false;
            } else {
                self->_pa_enabled = false;
                if (self->_cfg.pa_disable_delay_ms != 0u) {
                    runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
            }
        }

        end_st                    = self->releaseTxAccessAndBus(end_st);
        self->_pending_tail_bytes = 0u;
        self->_active_format      = {};
        self->_pending_pa_off     = false;
        self->_owner_task         = nullptr;
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) {
            *out_stopped = 1u;
        }
        return end_st;
    }

    static lhal_if_v2_status_t opWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                       uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<I2sAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) || self->_pending_pa_off ||
            !detail::sameOwnerTask(self->_owner_task)) {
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

        uint32_t body_timeout_us = timeout_us;
        // Flush any 2-byte trailing right-channel sample retained from a rare
        // half-frame short write on sample-granularity backends before sending
        // new frames, deducting elapsed time from finite budgets.
        if (self->_pending_tail_bytes != 0u) {
            const bool track_budget = (timeout_us != 0u && timeout_us != UINT32_MAX);
            const uint32_t start_us = track_budget ? runtime::micros() : 0u;
            i2s::detail::ScopedWriteTimeout tail_guard{self->_tx, detail::waitFromTimeoutUs(timeout_us)};
            const auto tail_rc = self->_tx.write(self->_pending_tail, self->_pending_tail_bytes);
            if (!tail_rc.has_value()) {
                // Account for any prefix bytes already confirmed before error
                // (e.g. remote I2S partial write) so they are not replayed.
                const size_t confirmed = self->_tx.partialWriteAccepted();
                if (confirmed > 0u && confirmed <= self->_pending_tail_bytes) {
                    const size_t remain = self->_pending_tail_bytes - confirmed;
                    if (remain != 0u) {
                        std::memmove(self->_pending_tail, self->_pending_tail + confirmed, remain);
                    }
                    self->_pending_tail_bytes = static_cast<uint8_t>(remain);
                }
                if (tail_rc.error() == error::error_t::TIMEOUT_ERROR) {
                    return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
                }
                return detail::toStatus(tail_rc.error());
            }
            const size_t sent = tail_rc.value();
            if (sent < self->_pending_tail_bytes) {
                const size_t remain = self->_pending_tail_bytes - sent;
                std::memmove(self->_pending_tail, self->_pending_tail + sent, remain);
                self->_pending_tail_bytes = static_cast<uint8_t>(remain);
                return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
            }
            self->_pending_tail_bytes = 0u;
            if (track_budget) {
                const uint32_t elapsed_us = runtime::micros() - start_us;
                body_timeout_us           = (elapsed_us >= timeout_us) ? 0u : (timeout_us - elapsed_us);
            }
        }

        i2s::detail::ScopedWriteTimeout timeout_guard{self->_tx, detail::waitFromTimeoutUs(body_timeout_us)};
        const auto* src = static_cast<const uint8_t*>(frames);
        const auto rc   = self->_tx.write(src, req_bytes);
        size_t written  = 0u;
        if (!rc.has_value()) {
            const size_t confirmed = self->_tx.partialWriteAccepted();
            if (confirmed == 0u || confirmed > req_bytes) {
                if (rc.error() == error::error_t::TIMEOUT_ERROR) {
                    return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
                }
                return detail::toStatus(rc.error());
            }
            written = confirmed;
        } else {
            written = rc.value();
        }
        if (written == 0u) {
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        size_t accepted_frames = written / fb;
        const size_t rem       = written % fb;
        if (rem != 0u) {
            // Left half of a stereo frame already entered the DMA; retain the
            // remaining bytes so the frame is counted as accepted and caller's
            // buffer may be reused immediately without losing L/R alignment.
            const size_t tail_len = fb - rem;
            std::memcpy(self->_pending_tail, src + written, tail_len);
            self->_pending_tail_bytes = static_cast<uint8_t>(tail_len);
            ++accepted_frames;
        }
        if (out_frames != nullptr) {
            *out_frames = accepted_frames;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<I2sAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_has_buffer_level) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->_running.load(std::memory_order_acquire) || self->_pending_pa_off ||
            !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        const auto rc = self->_tx.writableBytes();
        if (!rc.has_value()) {
            return detail::toStatus(rc.error());
        }
        const size_t fb = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        if (fb == 0u || rc.value() <= self->_pending_tail_bytes) {
            *out_frames = 0u;
        } else {
            *out_frames = (rc.value() - self->_pending_tail_bytes) / fb;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* /*ctx*/, uint64_t /*token*/, uint32_t /*ext_id*/) noexcept
    {
        return nullptr;
    }

    i2s::TxAccessor _tx{};
    i2s::BusView* _bus_view = nullptr;
    i2s::BusConfig _bus_cfg{};
    bus::OwnedBus<i2s::BusHandle> _owned_bus{};
    I2sAudioOutConfig _cfg{};
    lhal_if_v2_audio_format_t _active_format = {};
    uint8_t _pending_tail[4]{};
    uint8_t _pending_tail_bytes = 0u;
    bool _has_buffer_level      = true;
    std::atomic<bool> _running{false};
    bool _cross_task_deferred = false;
    bool _pending_pa_off      = false;
    bool _pending_close       = false;
    bool _bus_faulted         = false;
    bool _pa_enabled          = false;
    bool _coord_reserved      = false;
    void* _owner_task         = nullptr;
    uint64_t _token           = 0u;
};

/// Synchronous audio input provider over `lhal::v2::i2s::RxAccessor`.
class I2sAudioIn {
public:
    I2sAudioIn()                             = default;
    I2sAudioIn(const I2sAudioIn&)            = delete;
    I2sAudioIn& operator=(const I2sAudioIn&) = delete;
    /// Destroy provider. Must not be destroyed from a non-owning task while a
    /// stream is active (member RxAccessor teardown closes any open Access).
    ~I2sAudioIn()
    {
        end();
    }

    lhal_if_v2_status_t begin(const i2s::BusHandle& bus, const I2sAudioInConfig& cfg = {}) noexcept
    {
        if (!bus.valid() || !detail::isValidFormat(cfg.default_format) ||
            !detail::isBaselineS16Le(cfg.default_format)) {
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
            bus::GlobalBusRegistry::instance().backendName(bus.token(), types::bus_kind_t::I2S, bus::BusRole::Master);
        const bool is_local_non_remote =
            bn.has_value() && bn.value() != nullptr && std::strcmp(bn.value(), "remote") != 0;
        return finishBegin(cfg, cfg.has_buffer_level && is_local_non_remote);
    }

    lhal_if_v2_status_t begin(i2s::IBus& bus, const I2sAudioInConfig& cfg = {}) noexcept
    {
        if (!detail::isValidFormat(cfg.default_format) || !detail::isBaselineS16Le(cfg.default_format)) {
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

    /// On-demand acquire mode: acquires the I2S bus on start() and closes it
    /// (if newly created) on stop(), releasing both DMA and GPIO matrix pins.
    lhal_if_v2_status_t begin(i2s::BusView& bus_view, const i2s::BusConfig& bus_cfg,
                              const I2sAudioInConfig& cfg = {}) noexcept
    {
        if (bus_cfg.pin_bclk < 0 || bus_cfg.pin_ws < 0 || bus_cfg.pin_din < 0 ||
            !detail::isValidFormat(cfg.default_format) || !detail::isBaselineS16Le(cfg.default_format)) {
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
        _owner_task       = nullptr;
        _partial_rx_bytes = 0u;
        _active_format    = {};
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&I2sAudioIn::opGetInfo,        &I2sAudioIn::opStart,
                                                        &I2sAudioIn::opStop,           &I2sAudioIn::opRead,
                                                        &I2sAudioIn::opReadableFrames, &I2sAudioIn::opQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _token};
    }

private:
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

    lhal_if_v2_status_t finishBegin(const I2sAudioInConfig& cfg, bool has_buffer_level) noexcept
    {
        _cfg              = cfg;
        _has_buffer_level = has_buffer_level;
        _running.store(false, std::memory_order_release);
        _cross_task_deferred = false;
        _pending_close       = false;
        _bus_faulted         = false;
        _coord_reserved      = false;
        _owner_task          = nullptr;
        _partial_rx_bytes    = 0u;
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
        auto* self = static_cast<I2sAudioIn*>(ctx);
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
        auto* self = static_cast<I2sAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::isBaselineS16Le(*format)) {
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

        i2s::AccessConfig acfg{};
        acfg.setLockWait(self->_cfg.lock_wait)
            .setSampleRateHz(format->sample_rate_hz)
            .setBitsPerSample(16u)
            .setChannels(format->channels)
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

        self->_active_format    = *format;
        self->_partial_rx_bytes = 0u;
        self->_owner_task       = runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<I2sAudioIn*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) || !detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }

        const auto end_st       = self->releaseRxAccessAndBus(LHAL_IF_V2_OK);
        self->_partial_rx_bytes = 0u;
        self->_active_format    = {};
        self->_owner_task       = nullptr;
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
        auto* self = static_cast<I2sAudioIn*>(ctx);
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

        auto* dst              = static_cast<uint8_t*>(frames);
        const size_t pref_len  = self->_partial_rx_bytes;
        const size_t read_want = req_bytes - pref_len;

        i2s::detail::ScopedReadTimeout timeout_guard{self->_rx, detail::waitFromTimeoutUs(timeout_us)};
        const auto prev_st      = self->_rx.getLastTransferStatus();
        const uint32_t prev_tid = prev_st.has_value() ? prev_st.value().transfer_id : 0u;
        const auto rc           = self->_rx.read(dst + pref_len, read_want);
        size_t got              = 0u;
        lhal_if_v2_status_t err = LHAL_IF_V2_OK;
        if (!rc.has_value()) {
            err                 = (rc.error() == error::error_t::TIMEOUT_ERROR)
                                      ? ((timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR)
                                      : detail::toStatus(rc.error());
            const auto after_st = self->_rx.getLastTransferStatus();
            if (after_st.has_value() && after_st.value().transfer_id != prev_tid && after_st.value().totals.rx > 0u &&
                after_st.value().totals.rx <= read_want) {
                got = after_st.value().totals.rx;
            } else {
                return err;
            }
        } else {
            got = rc.value();
        }
        if (got == 0u) {
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        if (pref_len != 0u) {
            std::memcpy(dst, self->_partial_rx, pref_len);
        }
        const size_t total        = pref_len + got;
        const size_t whole_frames = total / fb;
        const size_t rem          = total % fb;
        if (rem != 0u) {
            std::memcpy(self->_partial_rx, dst + whole_frames * fb, rem);
        }
        self->_partial_rx_bytes = static_cast<uint8_t>(rem);
        if (whole_frames == 0u) {
            return err != LHAL_IF_V2_OK ? err
                                        : ((timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR);
        }
        if (out_frames != nullptr) {
            *out_frames = whole_frames;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<I2sAudioIn*>(ctx);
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
        const size_t fb = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        *out_frames     = fb != 0u ? ((rc.value() + self->_partial_rx_bytes) / fb) : 0u;
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* /*ctx*/, uint64_t /*token*/, uint32_t /*ext_id*/) noexcept
    {
        return nullptr;
    }

    i2s::RxAccessor _rx{};
    i2s::BusView* _bus_view = nullptr;
    i2s::BusConfig _bus_cfg{};
    bus::OwnedBus<i2s::BusHandle> _owned_bus{};
    I2sAudioInConfig _cfg{};
    lhal_if_v2_audio_format_t _active_format = {};
    uint8_t _partial_rx[4]{};
    uint8_t _partial_rx_bytes = 0u;
    bool _has_buffer_level    = true;
    std::atomic<bool> _running{false};
    bool _cross_task_deferred = false;
    bool _pending_close       = false;
    bool _bus_faulted         = false;
    bool _coord_reserved      = false;
    void* _owner_task         = nullptr;
    uint64_t _token           = 0u;
};

}  // namespace lhal::v2::audio

#endif  // LHAL_V2_HAL_AUDIO_I2S_AUDIO_HPP_
