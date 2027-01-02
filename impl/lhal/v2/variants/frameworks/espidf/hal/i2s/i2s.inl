// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_I2S_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_I2S_INL

#include "lhal/v2/variants/frameworks/espidf/hal/i2s/i2s.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2S_HAS_STD

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"
#include "lhal/v2/hal/bus/transfer_drain.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include "lhal/v2/variants/frameworks/espidf/hal/i2s/sdk_io.hpp"

#include <cstdlib>

namespace lhal::v2::i2s {

namespace {
namespace impl_espidf {
// Independent finite bound for internal termination bookkeeping.
constexpr uint32_t kCleanupLockTimeoutMs = 1000;

error::error_t mapEspErr(::esp_err_t err)
{
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}

// esp_err_t → the guard-free chunk-policy classification (chunk_policy.hpp).
detail_espidf_i2s::ChunkIoStatus classifyEspErr(::esp_err_t err)
{
    if (err == ESP_OK) {
        return detail_espidf_i2s::ChunkIoStatus::Ok;
    }
    if (err == ESP_ERR_TIMEOUT) {
        return detail_espidf_i2s::ChunkIoStatus::Timeout;
    }
    return detail_espidf_i2s::ChunkIoStatus::Fatal;
}

bool sameAccessConfig(const i2s::AccessConfig& a, const i2s::AccessConfig& b)
{
    return a.sample_rate_hz == b.sample_rate_hz && a.bits_per_sample == b.bits_per_sample && a.channels == b.channels;
}

// Clamped subtraction on an atomic byte counter (never underflows even if
// the ISR-side producer and this consumer race; the next-value math is the
// native-tested clampedSubtract).
inline void decrementClamped(std::atomic<size_t>& counter, size_t dec_by)
{
    size_t cur = counter.load(std::memory_order_relaxed);
    while (cur != 0) {
        if (counter.compare_exchange_weak(cur, detail_espidf_i2s::clampedSubtract(cur, dec_by),
                                          std::memory_order_relaxed)) {
            break;
        }
    }
}

}  // namespace impl_espidf
}  // namespace

// ---------------------------------------------------------------------------
// static callback (runs in I2S ISR; must live in IRAM when CONFIG_I2S_ISR_IRAM_SAFE=y)
// ---------------------------------------------------------------------------
IRAM_ATTR bool Bus_espidf::onSentCallback(::i2s_chan_handle_t /*handle*/, ::i2s_event_data_t* event, void* user_ctx)
{
    if (event == nullptr || user_ctx == nullptr) {
        return false;
    }
    auto* self           = static_cast<Bus_espidf*>(user_ctx);
    const size_t sent_sz = event->size;
    // Clamped subtraction (CAS loop, ISR-safe): silence buffers played during
    // an underrun also land here, but must not push in-flight below zero.
    size_t cur = self->_dma_in_flight.load(std::memory_order_relaxed);
    while (cur != 0) {
        const size_t next = (sent_sz < cur) ? (cur - sent_sz) : 0u;
        if (self->_dma_in_flight.compare_exchange_weak(cur, next, std::memory_order_relaxed)) {
            break;
        }
    }
    return false;
}

IRAM_ATTR bool Bus_espidf::onRecvCallback(::i2s_chan_handle_t /*handle*/, ::i2s_event_data_t* event, void* user_ctx)
{
    if (event == nullptr || user_ctx == nullptr) {
        return false;
    }
    auto* self = static_cast<Bus_espidf*>(user_ctx);
    // Clamped addition (CAS loop, ISR-safe): the on_recv mirror of on_sent.
    // Each captured DMA block bumps the available count, capped at the RX DMA
    // capacity so a reader that falls behind (the driver overwrites the oldest
    // descriptor) cannot make readableBytes() over-report what the DMA holds.
    // A zero capacity means "not sized yet" — unbounded, never clamp-to-zero.
    const size_t cap           = self->_dma_rx_capacity;
    const size_t effective_cap = (cap != 0) ? cap : static_cast<size_t>(-1);
    const size_t add_sz        = event->size;
    size_t cur                 = self->_dma_rx_available.load(std::memory_order_relaxed);
    for (;;) {
        const size_t next =
            (cur >= effective_cap) ? effective_cap : ((add_sz >= effective_cap - cur) ? effective_cap : (cur + add_sz));
        if (next == cur) {
            break;
        }
        if (self->_dma_rx_available.compare_exchange_weak(cur, next, std::memory_order_relaxed)) {
            break;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// init
// ---------------------------------------------------------------------------
Bus_espidf::~Bus_espidf()
{
    (void)teardownBackend();
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    // Standard I2S always needs both clocks and at least one data direction.
    // Reject incomplete wiring here so init/acquire cannot succeed only to
    // fail later when the first I/O lazily creates the channel.
    if (config.pin_bclk < 0 || config.pin_ws < 0 || (config.pin_dout < 0 && config.pin_din < 0)) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    _config          = config;
    _configured      = false;
    _channel_enabled = false;
    _dma_in_flight.store(0, std::memory_order_relaxed);
    _dma_rx_available.store(0, std::memory_order_relaxed);
    _dma_capacity    = 0;
    _dma_rx_capacity = 0;
    _dma_tx_frames   = 0;
    _dma_rx_frames   = 0;
    auto marked      = markInitializationSucceeded(false);
    if (marked.has_value()) {
        _tx_stream_broken.store(false, std::memory_order_relaxed);
        _rx_stream_broken.store(false, std::memory_order_relaxed);
    }
    return marked;
}

// ---------------------------------------------------------------------------
// close
// ---------------------------------------------------------------------------
bus::CloseOutcome Bus_espidf::closeBackend(void)
{
    return teardownBackend();
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    _active_tx_owner      = nullptr;
    _active_rx_owner      = nullptr;
    _operation_configured = false;
    if (_tx_handle == nullptr && _rx_handle == nullptr) {
        if (_controller >= 0) {
            detail_espidf_i2s_controller::release(_controller);
            _controller = -1;
        }
        return bus::CloseOutcome::success();
    }
    // Disable each non-null handle WITHOUT consulting _channel_enabled: in a
    // partial-enable failure (e.g. TX enabled, then RX enable failed)
    // _channel_enabled is still false, yet the TX channel is enabled and
    // i2s_del_channel rejects an enabled channel. Disabling unconditionally is
    // safe — i2s_channel_disable on an already-disabled channel returns
    // ESP_ERR_INVALID_STATE, which is the one harmless error here.
    error::error_t first_error = error::error_t::OK;
    if (_tx_handle != nullptr) {
        const esp_err_t disabled = ::i2s_channel_disable(_tx_handle);
        if (disabled != ESP_OK && disabled != ESP_ERR_INVALID_STATE) {
            first_error = impl_espidf::mapEspErr(disabled);
        } else {
            const esp_err_t deleted = ::i2s_del_channel(_tx_handle);
            if (deleted == ESP_OK) {
                _tx_handle = nullptr;
            } else {
                first_error = impl_espidf::mapEspErr(deleted);
            }
        }
    }
    if (_rx_handle != nullptr) {
        const esp_err_t disabled = ::i2s_channel_disable(_rx_handle);
        if (disabled != ESP_OK && disabled != ESP_ERR_INVALID_STATE) {
            if (!error::isError(first_error)) {
                first_error = impl_espidf::mapEspErr(disabled);
            }
        } else {
            const esp_err_t deleted = ::i2s_del_channel(_rx_handle);
            if (deleted == ESP_OK) {
                _rx_handle = nullptr;
            } else if (!error::isError(first_error)) {
                first_error = impl_espidf::mapEspErr(deleted);
            }
        }
    }
    if (_tx_handle != nullptr || _rx_handle != nullptr) {
        return bus::CloseOutcome::partialOrUnknown(first_error);
    }
    // Unbind the pins ourselves: unlike spi_bus_free (gpio_reset_pin) and the
    // I2C deinit (gpio_output_disable), i2s_del_channel only revokes the
    // esp_gpio_reserve bookkeeping — the GPIO matrix routing and the
    // peripheral-controlled output enable survive the delete, so every output
    // pin keeps actively driving its last level (measured on ESP32 and
    // ESP32-S3 with IDF 5.5: a deleted channel's BCLK/WS/DOUT ignores external
    // pulls until something re-takes the pin). gpio_reset_pin returns them to
    // the chip-default high-Z-with-pullup state, matching what the other bus
    // kinds' vendor drivers leave behind. _config still holds the pins this
    // channel was created with (re-init overwrites it only after this runs).
    const int pins[] = {_config.pin_bclk, _config.pin_ws, _config.pin_dout, _config.pin_din, _config.pin_mclk};
    for (int pin : pins) {
        if (pin >= 0) {
            ::gpio_reset_pin(static_cast<gpio_num_t>(pin));
        }
    }
    _channel_enabled = false;
    _configured      = false;
    _dma_in_flight.store(0, std::memory_order_relaxed);
    _dma_rx_available.store(0, std::memory_order_relaxed);
    _dma_capacity    = 0;
    _dma_rx_capacity = 0;
    _dma_tx_frames   = 0;
    _dma_rx_frames   = 0;
    _rx_drain_state.reset();
    detail_espidf_i2s_controller::release(_controller);
    _controller = -1;
    return bus::CloseOutcome::success();
}

result_t<void> Bus_espidf::resetForInitialization(void)
{
    const auto outcome = teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        return {};
    }
    quarantineLifecycleAfterPartialTeardown();
    return lhal::v2::make_unexpected(outcome.error_code);
}

result_t<void> Bus_espidf::failAfterSetup(error::error_t cause)
{
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    return lhal::v2::make_unexpected(cause);
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    auto* accessor = operationOwner(context);
    if (accessor == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    const bool tx = context.runtime.mode == bus::OperationMode::Tx;
    const bool rx = context.runtime.mode == bus::OperationMode::Rx;
    if ((!tx && !rx) || (tx && _config.pin_dout < 0) || (rx && _config.pin_din < 0)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto locked = _operation_mutex.lock(bus::remainingTimeout(context.runtime, service::sharedNowUs()));
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock unlocker{_operation_mutex};

    bus::IAccessor* opposite = (tx ? _active_rx_owner : _active_tx_owner).load(std::memory_order_acquire);
    if (opposite != nullptr && _operation_configured &&
        !impl_espidf::sameAccessConfig(_active_operation_cfg, context.config)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (opposite == nullptr && _rx_drain_state.pendingBytes() != 0 &&
        (!_configured || !impl_espidf::sameAccessConfig(_applied_cfg, context.config))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto ensured = ensureChannel(context.config);
    if (!ensured.has_value()) {
        return ensured;
    }
    if (tx) {
        _active_tx_owner.store(accessor, std::memory_order_release);
    } else {
        _active_rx_owner.store(accessor, std::memory_order_release);
    }
    _active_operation_cfg = context.config;
    _operation_configured = true;
    return {};
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    auto locked = _operation_mutex.lock(bus::remainingTimeout(runtime, service::sharedNowUs()));
    if (!locked.has_value()) return locked;
    runtime::ScopedUnlock unlocker{_operation_mutex};
    if (_active_tx_owner.load(std::memory_order_acquire) == nullptr &&
        _active_rx_owner.load(std::memory_order_acquire) == nullptr) {
        _operation_configured = false;
    }
    return {};
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    auto result = [&]() -> result_t<void> {
        auto* accessor = operationOwner(context);
        auto& active   = context.runtime.mode == bus::OperationMode::Tx ? _active_tx_owner : _active_rx_owner;
        auto locked    = _operation_mutex.lock(impl_espidf::kCleanupLockTimeoutMs);
        if (!locked.has_value()) {
            bus::IAccessor* expected = accessor;
            (void)active.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel);
            // The cleanup mutex is backend housekeeping, not caller I/O.
            if (locked.error() == error::error_t::TIMEOUT_ERROR) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = locked.error();
            }
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock unlocker{_operation_mutex};

        if (active.load(std::memory_order_acquire) != accessor) {
            context.runtime.ending = bus::EndState::NotRun;
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        active.store(nullptr, std::memory_order_release);
        if (_active_tx_owner.load(std::memory_order_acquire) == nullptr &&
            _active_rx_owner.load(std::memory_order_acquire) == nullptr) {
            _operation_configured = false;
        }
        return {};
    }();
    if (context.runtime.ending != bus::EndState::Stuck && context.runtime.ending != bus::EndState::NotRun) {
        if (result.has_value()) {
            context.runtime.ending = bus::EndState::Released;
        } else {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = result.error();
        }
    }
    return result;
}

// ---------------------------------------------------------------------------
// updateDerivedState
// ---------------------------------------------------------------------------
void Bus_espidf::updateDerivedState(const i2s::AccessConfig& cfg, size_t& out_frame_bytes)
{
    // Classic ESP32 (I2S HW v1) cannot duplicate a mono sample into both slots
    // in hardware: with slot_mode MONO the sample effectively updates a
    // fixed-slot mono amplifier at fs/2 (measured on Core2/NS4168: correct
    // 440 Hz fundamental plus fs/2 and fs/2±440 spurs — half-rate imaging).
    // M5Unified avoids the same trap on this silicon by duplicating each
    // sample into both 16-bit halves of its 32-bit mixing frames and only
    // uses the hardware mono registers (tx_mono/tx_chan_equal) on HW v2.
    // So on HW v1 we run stereo slots and duplicate in write()/read()
    // (_expand_mono); HW v2 and later keep the native mono slot mode.
#if SOC_I2S_HW_VERSION_1
    _expand_mono = (cfg.channels == 1);
#else
    _expand_mono = false;
#endif
    // IDF 5.5 on HW v2 reports one active DMA slot for MONO+BOTH, yet RX exposes
    // an adjacent L/R-shaped pair (duplicates when the source drives identical
    // mono slots). HW v1 already captures stereo-shaped frames for its software
    // mono path. In both cases read() keeps one physical left sample per frame.
    _collapse_mono_rx  = (cfg.channels == 1);
    const size_t slots = _expand_mono ? 2u : cfg.channels;
    out_frame_bytes    = static_cast<size_t>(cfg.bits_per_sample / 8) * slots;

    // 16-bit stereo on HW v1 transposes the two 16-bit halves of each 32-bit
    // FIFO word (= the L/R slots); undo it in the DMA buffer (see _swap16 doc
    // in the header). Mono is duplicated (L==R, no-op) and 24/32-bit fill a
    // whole word.
#if SOC_I2S_HW_VERSION_1
    _swap16 = (cfg.bits_per_sample == 16) && (slots == 2) && !_expand_mono;
#else
    _swap16 = false;
#endif
}

// ---------------------------------------------------------------------------
// ensureChannel
// ---------------------------------------------------------------------------
result_t<void> Bus_espidf::ensureChannel(const i2s::AccessConfig& cfg)
{
    // Only 16-bit samples are supported.
    if (cfg.bits_per_sample != 16) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // channels must be 1 or 2.
    if (cfg.channels != 1 && cfg.channels != 2) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    if (!_configured || !impl_espidf::sameAccessConfig(_applied_cfg, cfg)) {
        // need_reconfig (cheap check): take the setup mutex so the create /
        // reconfigure section is single-threaded. A full-duplex bus runs the TX
        // and RX paths under independent channel locks, so both can reach here
        // at once; without this gate they could double-create or destroy each
        // other's live handle. The lock is held only across setup (never nested
        // with the channel locks), and an RAII guard releases it on every
        // return path below.
        auto setup_locked = _setup_mutex.lock(types::TIMEOUT_FOREVER);
        if (!setup_locked.has_value()) {
            return lhal::v2::make_unexpected(setup_locked.error());
        }
        runtime::ScopedUnlock unlocker{_setup_mutex};

        // Re-evaluate under the lock (double-checked): another thread may have
        // configured the channel between the cheap check and acquiring the lock.
        const bool need_reconfig = !_configured || !impl_espidf::sameAccessConfig(_applied_cfg, cfg);
        if (!need_reconfig) {
            return {};
        }

        // Full-duplex bus: both TX and RX channels exist. Cannot
        // destroy/recreate — use the IDF reconfig API instead (disable →
        // reconfig clock/slot → re-enable, no channel tear-down).
        //
        // Limitation: i2s_channel_disable stops DMA immediately without
        // draining in-flight buffers (IDF has no drain API). The Slave
        // peer may capture a partial frame at the transition boundary.
        // ESP32-S3 Slaves re-sync within 1-2 frames; ESP32 classic
        // Slaves may need ~40 frames (observed rotl≈41-55/127 in stress
        // tests). Steady-state data after re-sync is always clean. A
        // protocol-level pre-notification would be needed to eliminate
        // the transient entirely.
        if (_configured && _tx_handle != nullptr && _rx_handle != nullptr) {
            // Recompute _expand_mono / _swap16 for the new cfg BEFORE building
            // the slot/clock config below: without this call the slot mode and
            // the write()/read() byte-swap path would keep using the PREVIOUS
            // cfg's derived state against the newly reconfigured hardware.
            size_t reconfig_frame_bytes = 0;
            updateDerivedState(cfg, reconfig_frame_bytes);

            // This path never tears down the channel, but the driver DOES
            // reallocate every descriptor's buffer when the new slot mode
            // changes the frame size (i2s_std_set_slot re-derives the buffer
            // size from the active slot count; measured on ESP32-S3: the DMA
            // heap swings by half the capacity on a mono<->stereo switch,
            // stays put on a rate-only change). The descriptor geometry
            // (desc_num * frame_num) is kept, so capacity tracks
            // frames * frame_bytes. Reallocation also discards whatever was
            // in flight, so the counts drop with it; on a rate-only change
            // buffers and counts survive alike and both stay untouched.
            // Frame size is constant on HW v1 (_expand_mono pins stereo
            // slots), so there this whole block is a no-op.
            const size_t new_tx_capacity = _dma_tx_frames * reconfig_frame_bytes;
            const size_t new_rx_capacity = _dma_rx_frames * reconfig_frame_bytes;
            if (new_tx_capacity != _dma_capacity) {
                _dma_capacity = new_tx_capacity;
                _dma_in_flight.store(0, std::memory_order_relaxed);
            }
            if (new_rx_capacity != _dma_rx_capacity) {
                _dma_rx_capacity = new_rx_capacity;
                _dma_rx_available.store(0, std::memory_order_relaxed);
            }

            const ::i2s_slot_mode_t slot_mode_fdx =
                (cfg.channels == 1 && !_expand_mono) ? I2S_SLOT_MODE_MONO : I2S_SLOT_MODE_STEREO;
            ::i2s_std_clk_config_t clk_cfg   = I2S_STD_CLK_DEFAULT_CONFIG(cfg.sample_rate_hz);
            ::i2s_std_slot_config_t slot_cfg = {};
            slot_cfg.data_bit_width          = static_cast<i2s_data_bit_width_t>(cfg.bits_per_sample);
            slot_cfg.slot_bit_width          = I2S_SLOT_BIT_WIDTH_16BIT;
            slot_cfg.slot_mode               = slot_mode_fdx;
            slot_cfg.slot_mask               = I2S_STD_SLOT_BOTH;
            slot_cfg.ws_width                = 16;
            slot_cfg.ws_pol                  = false;
            slot_cfg.bit_shift               = true;
#if SOC_I2S_HW_VERSION_1
            slot_cfg.msb_right = false;
#else
            slot_cfg.left_align    = true;
            slot_cfg.big_endian    = false;
            slot_cfg.bit_order_lsb = false;
#endif
            esp_err_t rc = ::i2s_channel_disable(_tx_handle);
            if (rc == ESP_ERR_INVALID_STATE) {
                rc = ESP_OK;
            }
            if (rc == ESP_OK) {
                rc = ::i2s_channel_disable(_rx_handle);
                if (rc == ESP_ERR_INVALID_STATE) {
                    rc = ESP_OK;
                }
            }
            if (rc != ESP_OK) {
                quarantineLifecycleAfterPartialTeardown();
                return lhal::v2::make_unexpected(impl_espidf::mapEspErr(rc));
            }
            rc = ::i2s_channel_reconfig_std_clock(_tx_handle, &clk_cfg);
            if (rc == ESP_OK) {
                rc = ::i2s_channel_reconfig_std_slot(_tx_handle, &slot_cfg);
            }
            if (rc == ESP_OK) {
                rc = ::i2s_channel_reconfig_std_clock(_rx_handle, &clk_cfg);
            }
            if (rc == ESP_OK) {
                rc = ::i2s_channel_reconfig_std_slot(_rx_handle, &slot_cfg);
            }
            const esp_err_t tx_enabled = ::i2s_channel_enable(_tx_handle);
            const esp_err_t rx_enabled = ::i2s_channel_enable(_rx_handle);
            if (rc == ESP_OK && tx_enabled != ESP_OK) {
                rc = tx_enabled;
            }
            if (rc == ESP_OK && rx_enabled != ESP_OK) {
                rc = rx_enabled;
            }
            if (rc != ESP_OK) {
                quarantineLifecycleAfterPartialTeardown();
                return lhal::v2::make_unexpected(impl_espidf::mapEspErr(rc));
            }
            _applied_cfg = cfg;
            return {};
        }

        // Single-channel bus: disable → destroy → recreate below.
        auto reset = resetForInitialization();
        if (!reset.has_value()) {
            return reset;
        }

        // --- Frame size (bytes per DMA frame = 1 sample across all slots) and
        // the _expand_mono / _swap16 derived state (see updateDerivedState for
        // why HW v1 needs them).
        size_t frame_bytes = 0;
        updateDerivedState(cfg, frame_bytes);

        // --- Which channels to open is pin-driven: DOUT enables TX, DIN enables RX.
        // At least one must be wired, or there is nothing to drive.
        const bool want_tx = (_config.pin_dout >= 0);
        const bool want_rx = (_config.pin_din >= 0);
        if (!want_tx && !want_rx) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }

        // --- DMA sizing (independent per direction; only the wired ones are used)
        uint32_t tx_desc_num  = 0;
        uint32_t tx_frame_num = 0;
        uint32_t rx_desc_num  = 0;
        uint32_t rx_frame_num = 0;
        if (want_tx) {
            const auto geometry = detail_espidf_i2s::planDmaDescriptors(_config.tx_buffer_size, frame_bytes);
            tx_desc_num         = geometry.desc_num;
            tx_frame_num        = geometry.frame_num;
            _dma_capacity       = geometry.capacity_bytes;
        }
        if (want_rx) {
            const auto geometry = detail_espidf_i2s::planDmaDescriptors(_config.rx_buffer_size, frame_bytes);
            rx_desc_num         = geometry.desc_num;
            rx_frame_num        = geometry.frame_num;
            _dma_rx_capacity    = geometry.capacity_bytes;
        }

        // --- Channel allocation. Role sets the clock direction (master generates
        // BCLK / WS, slave consumes a peer's). A full-duplex pair shares one
        // controller via a single i2s_new_channel call (shared BCLK / WS,
        // independent DMA) and ONE chan_cfg, so both channels get the same DMA
        // descriptor geometry. The chan_cfg is sized from the TX sizing when TX is
        // wired, otherwise from the RX sizing. Because both channels then share that
        // geometry, the RX accounting capacity is taken from the chan_cfg actually
        // applied (below), not from rx_buffer_size, so _dma_rx_available clamps to
        // the real RX DMA depth in the full-duplex case.
        const ::i2s_role_t role = (_config.role == IBusConfig::Role::Slave) ? I2S_ROLE_SLAVE : I2S_ROLE_MASTER;
        uint32_t rejected_mask  = 0;
        esp_err_t ret           = ESP_ERR_NOT_FOUND;
        while (_controller < 0) {
            _controller = detail_espidf_i2s_controller::claimStandard(rejected_mask);
            if (_controller < 0) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            const auto port_id            = static_cast<decltype(::i2s_chan_config_t{}.id)>(_controller);
            ::i2s_chan_config_t trial_cfg = I2S_CHANNEL_DEFAULT_CONFIG(port_id, role);
            trial_cfg.dma_desc_num        = want_tx ? tx_desc_num : rx_desc_num;
            trial_cfg.dma_frame_num       = want_tx ? tx_frame_num : rx_frame_num;
            trial_cfg.auto_clear          = true;
            ret = ::i2s_new_channel(&trial_cfg, want_tx ? &_tx_handle : nullptr, want_rx ? &_rx_handle : nullptr);
            if (ret == ESP_OK) {
                break;
            }
            // i2s_new_channel may publish one handle before allocating the
            // paired direction fails. Delete every partial channel before
            // trying another controller; otherwise the handle is overwritten
            // on the next iteration and the driver resource becomes unreachable.
            const int8_t rejected_controller = _controller;
            reset                            = resetForInitialization();
            if (!reset.has_value()) {
                return reset;
            }
            rejected_mask |= uint32_t{1} << rejected_controller;
        }
        const auto port_id           = static_cast<decltype(::i2s_chan_config_t{}.id)>(_controller);
        ::i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(port_id, role);
        chan_cfg.dma_desc_num        = want_tx ? tx_desc_num : rx_desc_num;
        chan_cfg.dma_frame_num       = want_tx ? tx_frame_num : rx_frame_num;
        chan_cfg.auto_clear          = true;  // underrun → silence

        // Both channels inherit chan_cfg's geometry, so the true capacity per
        // direction is that geometry (when RX is the only channel this equals
        // the rx_buffer_size sizing already in _dma_rx_capacity, but when
        // paired with TX it is the TX geometry — recompute either way to stay
        // correct). The frames factor is kept per direction so the full-duplex
        // reconfig path above can re-derive capacity when the frame size
        // changes (the driver keeps the geometry but reallocates the buffers).
        const size_t chan_frames = static_cast<size_t>(chan_cfg.dma_desc_num) * chan_cfg.dma_frame_num;
        if (want_tx) {
            _dma_tx_frames = chan_frames;
        }
        if (want_rx) {
            _dma_rx_frames   = chan_frames;
            _dma_rx_capacity = chan_frames * frame_bytes;
        }

        // --- Slot / clock config (Philips standard; stereo slots when
        // _expand_mono substitutes for the unusable HW v1 mono mode)
        const ::i2s_slot_mode_t slot_mode =
            (cfg.channels == 1 && !_expand_mono) ? I2S_SLOT_MODE_MONO : I2S_SLOT_MODE_STEREO;

        ::i2s_std_config_t std_cfg = {};
        std_cfg.clk_cfg            = I2S_STD_CLK_DEFAULT_CONFIG(cfg.sample_rate_hz);
        // Clock source note (ESP32 classic, measured on hardware): the default
        // PLL_160M fractional divider is exact for rates whose MCLK divides
        // 160 MHz cleanly (e.g. 32 kHz: 160M / 8.192M = 19 + 17/32) but dithers
        // audibly at e.g. 22.05 kHz. I2S_CLK_SRC_APLL was tried as a fix and
        // REJECTED: on IDF 5.5 it produced ~-6 % actual rate at 32 kHz (30.0 kHz
        // measured via the remote-stream drain rate). Prefer sample rates with an
        // exact PLL_160M divider on this chip.
        // Fully explicit Philips slot configuration (mirrors the field set proven
        // on this hardware family by M5Unified's speaker path). TX mono uses BOTH
        // so one logical sample is emitted on both wire slots. RX uses the same
        // mask because HW v2 returns no data with a single-slot mono mask on the
        // tested S3; read() collapses the stereo-shaped physical capture instead.
        std_cfg.slot_cfg.data_bit_width = static_cast<i2s_data_bit_width_t>(cfg.bits_per_sample);
        std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_16BIT;
        std_cfg.slot_cfg.slot_mode      = slot_mode;
        std_cfg.slot_cfg.slot_mask      = I2S_STD_SLOT_BOTH;
        std_cfg.slot_cfg.ws_width       = 16;
        std_cfg.slot_cfg.ws_pol         = false;
        std_cfg.slot_cfg.bit_shift      = true;
#if SOC_I2S_HW_VERSION_1
        std_cfg.slot_cfg.msb_right = false;
#else
        std_cfg.slot_cfg.left_align    = true;
        std_cfg.slot_cfg.big_endian    = false;
        std_cfg.slot_cfg.bit_order_lsb = false;
#endif
        std_cfg.gpio_cfg.bclk = static_cast<gpio_num_t>(_config.pin_bclk);
        std_cfg.gpio_cfg.ws   = static_cast<gpio_num_t>(_config.pin_ws);
        std_cfg.gpio_cfg.dout = static_cast<gpio_num_t>(_config.pin_dout);
        std_cfg.gpio_cfg.din  = (_config.pin_din >= 0) ? static_cast<gpio_num_t>(_config.pin_din) : I2S_GPIO_UNUSED;
        std_cfg.gpio_cfg.mclk = (_config.pin_mclk >= 0) ? static_cast<gpio_num_t>(_config.pin_mclk) : I2S_GPIO_UNUSED;
        std_cfg.gpio_cfg.invert_flags.mclk_inv = false;
        std_cfg.gpio_cfg.invert_flags.bclk_inv = false;
        std_cfg.gpio_cfg.invert_flags.ws_inv   = false;

        // --- Init the standard mode on each wired channel with the shared std_cfg
        // (the TX and RX of a full-duplex pair share BCLK / WS / slot format).
        if (_tx_handle != nullptr) {
            ret = ::i2s_channel_init_std_mode(_tx_handle, &std_cfg);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }
        if (_rx_handle != nullptr) {
            ret = ::i2s_channel_init_std_mode(_rx_handle, &std_cfg);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }

        // --- Register the on_sent / on_recv callbacks for DMA accounting (each on
        // its own channel; the unused hook stays null).
        if (_tx_handle != nullptr) {
            ::i2s_event_callbacks_t cbs = {};
            cbs.on_sent                 = &Bus_espidf::onSentCallback;
            ret                         = ::i2s_channel_register_event_callback(_tx_handle, &cbs, this);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }
        if (_rx_handle != nullptr) {
            ::i2s_event_callbacks_t cbs = {};
            cbs.on_recv                 = &Bus_espidf::onRecvCallback;
            ret                         = ::i2s_channel_register_event_callback(_rx_handle, &cbs, this);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }

        // --- Preload silence on TX before enabling. Starting the DMA engine on an
        // empty FIFO occasionally comes up byte-misaligned on the classic ESP32
        // (playback becomes harsh metallic noise until a lucky re-init); a full
        // preload makes the start deterministic and frame-aligned. The preloaded
        // bytes are counted as in-flight so writableBytes stays truthful (the
        // on_sent callback drains them as they play out as silence). RX has no
        // equivalent — its DMA starts empty and fills as samples arrive.
        if (_tx_handle != nullptr) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
            uint8_t zeros[480] = {};
            size_t preloaded   = 0;
            size_t loaded      = 0;
            do {
                loaded        = 0;
                esp_err_t pre = ::i2s_channel_preload_data(_tx_handle, zeros, sizeof(zeros), &loaded);
                if (pre != ESP_OK) {
                    break;
                }
                preloaded += loaded;
            } while (loaded == sizeof(zeros) && preloaded < _dma_capacity);
            _dma_in_flight.store(preloaded, std::memory_order_relaxed);
#else
            // ESP-IDF 5.0 has the channel API but not its preload helper.
            // Start empty there; later releases retain the deterministic
            // silence preload used to avoid classic-ESP32 frame misalignment.
            _dma_in_flight.store(0, std::memory_order_relaxed);
#endif
        }

        // --- Enable each wired channel
        if (_tx_handle != nullptr) {
            ret = ::i2s_channel_enable(_tx_handle);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }
        if (_rx_handle != nullptr) {
            ret = ::i2s_channel_enable(_rx_handle);
            if (ret != ESP_OK) {
                return failAfterSetup(impl_espidf::mapEspErr(ret));
            }
        }
        _channel_enabled = true;

        _applied_cfg = cfg;
        _configured  = true;
        // NOTE: _dma_in_flight keeps the TX preload count here. Zeroing it would
        // over-report free space by a full DMA capacity right after enable; the
        // host would then overfeed and the dropped (non-blocking) writes turn
        // into audible gaps until the accounting re-equilibrates. _dma_rx_available
        // starts at zero — RX reports readable bytes only as the DMA captures them.
        return {};
    }  // end setup section (the ScopedUnlock releases _setup_mutex here)

    // Already configured with a matching cfg: nothing to do.
    return {};
}

// ---------------------------------------------------------------------------
// write
// ---------------------------------------------------------------------------
result_t<size_t> Bus_espidf::writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                          size_t len)
{
    const auto& cfg = context.config;

    // Direction guard BEFORE ensureChannel: writing on an RX-only bus (no DOUT
    // wired) must not lazily create a TX channel as a side effect.
    if (_config.pin_dout < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    // No TX channel on this bus (RX-only wiring): writing is not supported.
    if (_tx_handle == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_tx_stream_broken.load(std::memory_order_relaxed)) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }

    const auto sdk_timeout = detail_espidf_i2s::sdkIoTimeoutMs(cfg.write_timeout);
    if (!sdk_timeout.has_value()) {
        return lhal::v2::make_unexpected(sdk_timeout.error());
    }

    // Never leave the DMA on a partial frame: a frame-straddling resume would
    // desync the mono duplication / L/R swap pairing, and even on the plain
    // path a one-byte phase shift turns all subsequent playback into harsh
    // fs/2-sideband noise until the channel is re-initialised. One frame's
    // space frees every frame period, so the short blocking completion is
    // effectively instant; a retry that accepts nothing means the DMA is
    // wedged and the completion stops (chunk_policy.hpp owns the request
    // math and, via the shape flags, the partial-tail consumption decision).
    auto complete_tx_frames = [&](const uint8_t* base, size_t& written, size_t requested, size_t frame_bytes) -> bool {
        if (!detail_espidf_i2s::driverProgressWithinRequest(requested, written)) {
            return false;
        }
        size_t need = 0;
        while ((need = detail_espidf_i2s::frameCompletionRequest(written, requested, frame_bytes)) != 0) {
            size_t completed = 0;
            (void)::i2s_channel_write(_tx_handle, base + written, need, &completed, 50);
            if (!detail_espidf_i2s::driverProgressWithinRequest(need, completed)) {
                return false;
            }
            if (completed == 0) {
                break;
            }
            written += completed;
        }
        return true;
    };
    // Apply one chunk's verdict (chunk_policy.hpp): bytes the DMA accepted
    // are counted in-flight and consumed unconditionally — even on a fatal
    // driver error — so a retry can never replay audio that already reached
    // the wire (the same consume-what-hit-the-wire rule as
    // drainPairedTransactional). prior_done stays 0: the TX-side fatal
    // short-success conversion lives in drainSourceStreaming itself.
    auto settle_tx = [&](size_t written_phys, esp_err_t err,
                         const detail_espidf_i2s::StreamChunkShape& shape) -> result_t<bus::StreamChunkOutcome> {
        const auto verdict =
            detail_espidf_i2s::judgeStreamChunk(written_phys, shape, impl_espidf::classifyEspErr(err), 0);
        if (verdict.accounting_delta > 0) {
            _dma_in_flight.fetch_add(verdict.accounting_delta, std::memory_order_relaxed);
        }
        if (verdict.incomplete_frame) {
            _tx_stream_broken.store(true, std::memory_order_relaxed);
        }
        if (verdict.propagate_error) {
            return lhal::v2::make_unexpected(impl_espidf::mapEspErr(err));
        }
        if (verdict.incomplete_frame && verdict.logical_accepted == 0) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        if (err == ESP_ERR_TIMEOUT && verdict.logical_accepted == 0) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        return bus::StreamChunkOutcome{verdict.logical_accepted, verdict.stop};
    };

    // Streaming drain (bus/transfer_drain.hpp): the shared loop owns the
    // peek/advance ordering and the progress-vs-error policy; each chunk
    // callable reports the LOGICAL source bytes the DMA consumed. A
    // chunk-level timeout stops the drain: looping again would wait another
    // full timeout window per chunk, exceeding the write_timeout contract.
    auto drained =
        bus::drainSourceStreaming(src, len, [&](data::ConstDataSpan span, size_t) -> result_t<bus::StreamChunkOutcome> {
            alignas(4) uint8_t bounce[960];
            if (_expand_mono) {
                // Duplicate each 16-bit sample into both slots via a bounce
                // buffer. Accepted bytes stay logical (mono) for the caller;
                // only _dma_in_flight counts physical bytes.

                const size_t samples = detail_espidf_i2s::planMonoConversionSamples(span.size, sizeof(bounce));
                if (samples == 0) {
                    return bus::StreamChunkOutcome{0, true};  // less than one whole sample available
                }
                const size_t physical_request =
                    detail_espidf_i2s::duplicateMono16ToStereoPairs(bounce, span.data, samples);
                size_t written_phys = 0;
                esp_err_t mret = ::i2s_channel_write(_tx_handle, bounce, physical_request, &written_phys, *sdk_timeout);
                if (!complete_tx_frames(bounce, written_phys, physical_request, 4)) {
                    _tx_stream_broken.store(true, std::memory_order_relaxed);
                    return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
                }
                return settle_tx(written_phys, mret, detail_espidf_i2s::kMonoExpandTxShape);
            }

            if (_swap16) {
                // HW v1 16-bit stereo: write through a bounce with each frame's
                // L/R 16-bit halves transposed so the silicon's transpose lands
                // the data back in standard order on the wire. Accounting is 1:1
                // (no mono expansion); only whole 4-byte frames are written so
                // the swap never straddles a frame boundary.

                const size_t avail = detail_espidf_i2s::planWholeFrameChunk(span.size, 4, sizeof(bounce));
                if (avail == 0) {
                    return bus::StreamChunkOutcome{0, true};  // less than one whole frame available
                }
                // Copy into the bounce with each frame's L/R 16-bit halves
                // transposed (one fused pass; leaves the caller's source buffer
                // untouched).
                detail_espidf_i2s::swapHalfwords(bounce, span.data, avail);
                size_t written = 0;
                esp_err_t sret = ::i2s_channel_write(_tx_handle, bounce, avail, &written, *sdk_timeout);
                if (!complete_tx_frames(bounce, written, avail, 4)) {
                    _tx_stream_broken.store(true, std::memory_order_relaxed);
                    return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
                }
                return settle_tx(written, sret, detail_espidf_i2s::kStereoSwap16Shape);
            }

            const size_t want = detail_espidf_i2s::planWholeFrameChunk(span.size, 2);
            if (want == 0) {
                return bus::StreamChunkOutcome{0, true};
            }
            size_t written = 0;
            esp_err_t ret  = ::i2s_channel_write(_tx_handle, span.data, want, &written, *sdk_timeout);
            if (!complete_tx_frames(span.data, written, want, 2)) {
                _tx_stream_broken.store(true, std::memory_order_relaxed);
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return settle_tx(written, ret, detail_espidf_i2s::kPlainSample16Shape);
        });
    context.runtime.transfer_progress = drained.sent;
    return drained.publicResult();
}

// ---------------------------------------------------------------------------
// writableBytes
// ---------------------------------------------------------------------------
result_t<size_t> Bus_espidf::writableBytesBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    (void)context;

    // Direction guard BEFORE ensureChannel: an RX-only bus (no DOUT) has nothing
    // writable, and querying it must not lazily create a TX channel.
    if (_config.pin_dout < 0) {
        return static_cast<size_t>(0);
    }

    // No TX channel on this bus (RX-only wiring): nothing is writable.
    if (_tx_handle == nullptr) {
        return static_cast<size_t>(0);
    }
    if (_tx_stream_broken.load(std::memory_order_relaxed)) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }

    const size_t in_flight = _dma_in_flight.load(std::memory_order_relaxed);
    const size_t capacity  = _dma_capacity;
    const size_t free_phys = (in_flight < capacity) ? (capacity - in_flight) : 0;
    return _expand_mono ? free_phys / 2 : free_phys;
}

// ---------------------------------------------------------------------------
// read
// ---------------------------------------------------------------------------
result_t<size_t> Bus_espidf::readBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Sink* dst, size_t len)
{
    const auto& cfg = context.config;

    // Direction guard BEFORE ensureChannel: reading on a TX-only bus (no DIN
    // wired) must not lazily create an RX channel as a side effect.
    if (_config.pin_din < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    // No RX channel on this bus (TX-only wiring): reading is not supported.
    if (_rx_handle == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_rx_stream_broken.load(std::memory_order_relaxed)) {
        // The fence blocks NEW transport I/O, not delivery: logical bytes
        // already decoded into the retained staging predate the phase loss
        // and are still valid, and spec/design/i2s.md promises pending is
        // delivered before anything else and discarded only by a successful
        // close()+init(). Drain the staging with a callable that never
        // touches i2s_channel_read; once it runs dry, the error surfaces.
        if (_rx_drain_state.pendingBytes() == 0) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        auto drained =
            bus::drainSinkStreaming(_rx_drain_state, *localResources().memory, dst, len,
                                    [](data::DataSpan, size_t) -> result_t<bus::StreamChunkOutcome> {
                                        return bus::StreamChunkOutcome{0, true};  // pending only, no transport
                                    });
        context.runtime.transfer_progress = drained.committed;
        return drained.publicResult();
    }

    const auto sdk_timeout = detail_espidf_i2s::sdkIoTimeoutMs(cfg.read_timeout);
    if (!sdk_timeout.has_value()) {
        return lhal::v2::make_unexpected(sdk_timeout.error());
    }

    // Never leave the stream on a partial physical frame: a phase shift would
    // swap the L/R slots (conversion paths) or turn every later sample into
    // fs/2-sideband noise (plain path). One frame's worth frees every frame
    // period, so the short blocking completion is effectively instant; a
    // retry that delivers nothing means the DMA is wedged and the completion
    // stops (chunk_policy.hpp owns the request math).
    auto complete_rx_frames = [&](uint8_t* base, size_t& read_bytes, size_t requested, size_t frame_bytes) -> bool {
        if (!detail_espidf_i2s::driverProgressWithinRequest(requested, read_bytes)) {
            return false;
        }
        size_t need = 0;
        while ((need = detail_espidf_i2s::frameCompletionRequest(read_bytes, requested, frame_bytes)) != 0) {
            size_t completed = 0;
            (void)::i2s_channel_read(_rx_handle, base + read_bytes, need, &completed, 50);
            if (!detail_espidf_i2s::driverProgressWithinRequest(need, completed)) {
                return false;
            }
            if (completed == 0) {
                break;
            }
            read_bytes += completed;
        }
        return true;
    };
    // Apply one chunk's verdict (chunk_policy.hpp): the physical bytes left
    // the DMA either way, so the accounting delta is applied even when the
    // verdict then surfaces a fatal error; captured audio is committed even
    // when the driver reports a fatal error after progress (the transfer
    // prefers reporting progress; the error resurfaces on the next read —
    // the verdict swallows it and stops, per the drainSinkStreaming
    // contract, which is why prior_done participates here unlike settle_tx).
    auto settle_rx = [&](size_t read_phys, esp_err_t err, const detail_espidf_i2s::StreamChunkShape& shape,
                         size_t done) -> result_t<bus::StreamChunkOutcome> {
        const auto verdict =
            detail_espidf_i2s::judgeStreamChunk(read_phys, shape, impl_espidf::classifyEspErr(err), done);
        if (verdict.accounting_delta > 0) {
            impl_espidf::decrementClamped(_dma_rx_available, verdict.accounting_delta);
        }
        if (verdict.incomplete_frame) {
            _rx_stream_broken.store(true, std::memory_order_relaxed);
        }
        if (verdict.propagate_error) {
            return lhal::v2::make_unexpected(impl_espidf::mapEspErr(err));
        }
        if (verdict.incomplete_frame && verdict.logical_accepted == 0 && done == 0) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        return bus::StreamChunkOutcome{verdict.logical_accepted, verdict.stop};
    };
    auto reject_rx_integrity = [&](size_t done) -> result_t<bus::StreamChunkOutcome> {
        _rx_stream_broken.store(true, std::memory_order_relaxed);
        if (done > 0) {
            return bus::StreamChunkOutcome{0, true};
        }
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    };

    // Streaming drain (bus/transfer_drain.hpp): the shared loop owns the
    // reserve/commit ordering; each chunk callable reports the LOGICAL bytes
    // it filled into the lent span. A chunk-level timeout stops the drain:
    // looping again would wait another full timeout window per chunk,
    // exceeding the read_timeout contract.
    auto drained = bus::drainSinkStreaming(
        _rx_drain_state, *localResources().memory, dst, len,
        [&](data::DataSpan span, size_t done) -> result_t<bus::StreamChunkOutcome> {
            if (_collapse_mono_rx) {
                // Mono capture: the DMA delivers stereo-shaped physical pairs,
                // so read them into a bounce buffer and keep the left slot of
                // each frame as the logical mono sample. With a mono TX the
                // pair is duplicated. Accepted bytes stay logical; only the
                // i2s_channel_read size is physical.
                uint8_t bounce[960];
                const size_t samples = detail_espidf_i2s::planMonoConversionSamples(span.size, sizeof(bounce));
                if (samples == 0) {
                    return bus::StreamChunkOutcome{0, true};  // less than one whole sample of room
                }
                size_t read_phys = 0;
                esp_err_t rret   = ::i2s_channel_read(_rx_handle, bounce, samples * 4, &read_phys, *sdk_timeout);
                if (!complete_rx_frames(bounce, read_phys, samples * 4, 4)) {
                    return reject_rx_integrity(done);
                }
                const size_t got_samples = read_phys / 4;
                if (got_samples > 0) {
#if SOC_I2S_HW_VERSION_1
                    // HW v1 transposes the two 16-bit halves in every DMA word;
                    // raw pair[1] is therefore the physical left slot. Mono TX
                    // duplicates L/R so the distinction only shows with an
                    // external source whose slots differ.
                    constexpr bool kHwVersion1 = true;
#else
                    constexpr bool kHwVersion1 = false;
#endif
                    (void)detail_espidf_i2s::collapseStereo16RxPairsToMonoLeft(span.data, bounce, got_samples,
                                                                               kHwVersion1);
                }
                return settle_rx(read_phys, rret, detail_espidf_i2s::kMonoCollapseRxShape, done);
            }

            if (_swap16) {
                // HW v1 16-bit stereo: capture whole frames, then transpose
                // each frame's L/R 16-bit halves in place to undo the
                // silicon's transpose (the wire carries standard Philips).
                // Round to 4-byte frames and complete any partial frame so the
                // swap never straddles a boundary; the shape commits only
                // whole frames — an unswapped half-frame must never reach the
                // caller — while the full physical count leaves the accounting.
                const size_t want = detail_espidf_i2s::planWholeFrameChunk(span.size, 4);
                if (want == 0) {
                    return bus::StreamChunkOutcome{0, true};  // less than one whole frame of room
                }
                size_t read_bytes = 0;
                esp_err_t sret    = ::i2s_channel_read(_rx_handle, span.data, want, &read_bytes, *sdk_timeout);
                if (!complete_rx_frames(span.data, read_bytes, want, 4)) {
                    return reject_rx_integrity(done);
                }
                // In-place transpose; a trailing partial frame is left as-is
                // (the whole-frames-only commit hides it from the caller).
                detail_espidf_i2s::swapHalfwords(span.data, span.data, read_bytes);
                return settle_rx(read_bytes, sret, detail_espidf_i2s::kStereoSwap16Shape, done);
            }

            // Round the request DOWN to a whole 16-bit sample before reading:
            // when the lent span is odd-sized and i2s_channel_read happens to
            // return exactly that size, the completion pass (which only fires
            // on a short read) is skipped and an odd byte count would be
            // committed — a one-byte phase shift that turns every later sample
            // into fs/2-sideband noise.
            const size_t want = detail_espidf_i2s::planWholeFrameChunk(span.size, 2);
            if (want == 0) {
                return bus::StreamChunkOutcome{0, true};  // less than one whole sample of room
            }
            size_t read_bytes = 0;
            esp_err_t ret     = ::i2s_channel_read(_rx_handle, span.data, want, &read_bytes, *sdk_timeout);
            if (!complete_rx_frames(span.data, read_bytes, want, 2)) {
                return reject_rx_integrity(done);
            }
            return settle_rx(read_bytes, ret, detail_espidf_i2s::kPlainSample16Shape, done);
        });
    context.runtime.transfer_progress = drained.committed;
    return drained.publicResult();
}

// ---------------------------------------------------------------------------
// readableBytes
// ---------------------------------------------------------------------------
result_t<size_t> Bus_espidf::readableBytesBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    (void)context;

    // Direction guard BEFORE ensureChannel: a TX-only bus (no DIN) has nothing
    // readable, and querying it must not lazily create an RX channel.
    if (_config.pin_din < 0) {
        return static_cast<size_t>(0);
    }

    // No RX channel on this bus (TX-only wiring): nothing is readable.
    if (_rx_handle == nullptr) {
        return static_cast<size_t>(0);
    }
    if (_rx_stream_broken.load(std::memory_order_relaxed)) {
        // Retained pending stays readable through the fence (see readBackend);
        // the error surfaces only once nothing deliverable remains.
        const size_t pending = _rx_drain_state.pendingBytes();
        if (pending == 0) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        return pending;
    }

    const size_t available = _dma_rx_available.load(std::memory_order_relaxed);
    // Public accounting stays in logical (mono) bytes; the physical capture is
    // stereo-shaped physical pairs in mono mode, so halve it.
    const size_t logical = _collapse_mono_rx ? available / 2 : available;
    const size_t pending = _rx_drain_state.pendingBytes();
    return logical > static_cast<size_t>(-1) - pending ? static_cast<size_t>(-1) : logical + pending;
}

}  // namespace lhal::v2::i2s

#endif  // defined(ESP_PLATFORM) && LHAL_ESPIDF_I2S_HAS_STD

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_I2S_INL
