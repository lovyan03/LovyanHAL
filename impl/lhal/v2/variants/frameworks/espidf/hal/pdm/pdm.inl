// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_PDM_PDM_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_PDM_PDM_INL

#include "lhal/v2/variants/frameworks/espidf/hal/pdm/pdm.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_PDM_HAS_RX_PCM

#include "lhal/v2/variants/frameworks/espidf/hal/i2s/chunk_policy.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2s/controller_lease.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2s/sdk_io.hpp"

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"
#include "lhal/v2/hal/bus/transfer_drain.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_err.h>

namespace lhal::v2::pdm {
namespace {
error::error_t mapEspErr(esp_err_t err)
{
    // NOT_FOUND: the i2s channel allocator reports a free-channel miss with
    // this code — a resource-exhaustion case for this driver.
    if (err == ESP_ERR_NOT_FOUND) {
        return error::error_t::OUT_OF_RESOURCE;
    }
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}
}  // namespace

IRAM_ATTR bool Bus_espidf::onRecvCallback(i2s_chan_handle_t, i2s_event_data_t* event, void* user_ctx)
{
    if (event == nullptr || user_ctx == nullptr) {
        return false;
    }
    auto* self          = static_cast<Bus_espidf*>(user_ctx);
    const size_t cap    = self->_dma_capacity;
    const size_t add_sz = event->size;
    size_t current      = self->_dma_available.load(std::memory_order_relaxed);
    for (;;) {
        const size_t next = (current >= cap) ? cap : ((add_sz >= cap - current) ? cap : (current + add_sz));
        if (next == current) {
            break;
        }
        if (self->_dma_available.compare_exchange_weak(current, next, std::memory_order_relaxed)) {
            break;
        }
    }
    return false;
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    if (config.pin_clk < 0 || config.pin_din < 0 || config.rx_buffer_size == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    _config = config;
    return markInitializationSucceeded(false);
}

Bus_espidf::~Bus_espidf()
{
    (void)teardownBackend();
}

bus::CloseOutcome Bus_espidf::closeBackend(void)
{
    return teardownBackend();
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    if (context.runtime.mode != bus::OperationMode::Rx) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (_rx_drain_state.pendingBytes() != 0 &&
        (!_configured || context.config.sample_rate_hz != _applied_cfg.sample_rate_hz)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return ensureChannel(context.config);
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    context.runtime.ending = bus::EndState::NotRun;
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    if (_rx_handle != nullptr) {
        const esp_err_t disabled = i2s_channel_disable(_rx_handle);
        if (disabled != ESP_OK && disabled != ESP_ERR_INVALID_STATE) {
            return bus::CloseOutcome::partialOrUnknown(mapEspErr(disabled));
        }
        const esp_err_t deleted = i2s_del_channel(_rx_handle);
        if (deleted != ESP_OK) {
            return bus::CloseOutcome::partialOrUnknown(mapEspErr(deleted));
        }
        _rx_handle = nullptr;
        if (_config.pin_clk >= 0) {
            (void)gpio_reset_pin(static_cast<gpio_num_t>(_config.pin_clk));
        }
        if (_config.pin_din >= 0) {
            (void)gpio_reset_pin(static_cast<gpio_num_t>(_config.pin_din));
        }
    }
    detail_espidf_i2s_controller::release(_controller);
    _controller   = -1;
    _configured   = false;
    _dma_capacity = 0;
    _dma_available.store(0, std::memory_order_relaxed);
    _rx_drain_state.reset();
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

result_t<void> Bus_espidf::ensureChannel(const AccessConfig& cfg)
{
    if (cfg.sample_rate_hz == 0 || cfg.bits_per_sample != 16 || cfg.channels != 1) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (_configured && cfg.sample_rate_hz == _applied_cfg.sample_rate_hz) {
        return {};
    }
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }

    _controller = detail_espidf_i2s_controller::claimPdm();
    if (_controller < 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    constexpr size_t kFrameBytes = 2;  // 16-bit mono PCM
    const auto geometry          = i2s::detail_espidf_i2s::planDmaDescriptors(_config.rx_buffer_size, kFrameBytes);

    const auto port_id            = static_cast<decltype(i2s_chan_config_t{}.id)>(_controller);
    i2s_chan_config_t channel_cfg = I2S_CHANNEL_DEFAULT_CONFIG(port_id, I2S_ROLE_MASTER);
    channel_cfg.dma_desc_num      = geometry.desc_num;
    channel_cfg.dma_frame_num     = geometry.frame_num;
    _dma_capacity                 = geometry.capacity_bytes;

    esp_err_t err = i2s_new_channel(&channel_cfg, nullptr, &_rx_handle);
    if (err != ESP_OK) {
        return failAfterSetup(mapEspErr(err));
    }

    i2s_pdm_rx_config_t pdm_cfg = {};
    pdm_cfg.clk_cfg             = I2S_PDM_RX_CLK_DEFAULT_CONFIG(cfg.sample_rate_hz);
    pdm_cfg.slot_cfg            = I2S_PDM_RX_SLOT_PCM_FMT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
    pdm_cfg.gpio_cfg.clk        = static_cast<gpio_num_t>(_config.pin_clk);
    pdm_cfg.gpio_cfg.din        = static_cast<gpio_num_t>(_config.pin_din);
    pdm_cfg.gpio_cfg.invert_flags.clk_inv = false;
    err                                   = i2s_channel_init_pdm_rx_mode(_rx_handle, &pdm_cfg);
    if (err != ESP_OK) {
        return failAfterSetup(mapEspErr(err));
    }

    i2s_event_callbacks_t callbacks = {};
    callbacks.on_recv               = &Bus_espidf::onRecvCallback;
    err                             = i2s_channel_register_event_callback(_rx_handle, &callbacks, this);
    if (err == ESP_OK) {
        err = i2s_channel_enable(_rx_handle);
    }
    if (err != ESP_OK) {
        return failAfterSetup(mapEspErr(err));
    }
    _applied_cfg = cfg;
    _configured  = true;
    return {};
}

result_t<size_t> Bus_espidf::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    const auto& cfg = context.config;
    if (len != 0 && dst == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (_rx_handle == nullptr || !_configured) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }

    // Streaming drain (bus/transfer_drain.hpp): the shared loop owns the
    // reserve/commit ordering; the chunk callable reports the captured bytes.
    // A chunk-level timeout stops the drain (looping again would stack
    // another full timeout window per chunk); a fatal error after progress is
    // swallowed with the captured audio reported (it resurfaces on the next
    // read), and only a zero-progress first-chunk fatal error propagates.
    auto drained = bus::drainSinkStreaming(
        _rx_drain_state, *localResources().memory, dst, len,
        [&](data::DataSpan span, size_t done) -> result_t<bus::StreamChunkOutcome> {
            namespace policy     = i2s::detail_espidf_i2s;
            const size_t request = policy::planWholeFrameChunk(span.size, 2);
            if (request == 0) {
                return bus::StreamChunkOutcome{0, true};  // less than one whole sample of room
            }
            size_t captured        = 0;
            const auto sdk_timeout = policy::sdkIoTimeoutMs(cfg.read_timeout);
            if (!sdk_timeout.has_value()) {
                return lhal::v2::make_unexpected(sdk_timeout.error());
            }
            esp_err_t err = i2s_channel_read(_rx_handle, span.data, request, &captured, *sdk_timeout);
            if (policy::pcm16CaptureViolatesRequest(request, captured)) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            const auto verdict = policy::judgeStreamChunk(
                captured, policy::kPlainSample16Shape,
                (err == ESP_OK)
                    ? policy::ChunkIoStatus::Ok
                    : (err == ESP_ERR_TIMEOUT ? policy::ChunkIoStatus::Timeout : policy::ChunkIoStatus::Fatal),
                done);
            if (verdict.accounting_delta != 0) {
                size_t current = _dma_available.load(std::memory_order_relaxed);
                while (!_dma_available.compare_exchange_weak(
                    current, policy::clampedSubtract(current, verdict.accounting_delta), std::memory_order_relaxed)) {
                }
            }
            if (verdict.propagate_error) {
                return lhal::v2::make_unexpected(mapEspErr(err));
            }
            return bus::StreamChunkOutcome{verdict.logical_accepted, verdict.stop};
        });
    context.runtime.transfer_progress = drained.committed;
    return drained.publicResult();
}

result_t<size_t> Bus_espidf::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    if (_rx_handle == nullptr || !_configured) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    const size_t available = _dma_available.load(std::memory_order_relaxed) & ~size_t{1};
    const size_t pending   = _rx_drain_state.pendingBytes();
    return available > static_cast<size_t>(-1) - pending ? static_cast<size_t>(-1) : available + pending;
}

}  // namespace lhal::v2::pdm

#endif
#endif
