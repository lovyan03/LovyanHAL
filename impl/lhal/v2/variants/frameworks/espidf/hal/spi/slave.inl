// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_INL

#include "lhal/v2/variants/frameworks/espidf/hal/spi/slave.hpp"

#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS)) && LHAL_ESPIDF_SPI_HAS_SLAVE

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"

#include <esp_err.h>
#include <esp_heap_caps.h>
#include "lhal/v2/hal/log.hpp"
#include <esp_private/spi_slave_internal.h>
#include <driver/gpio.h>
#include <new>
#include <string.h>

#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"

namespace lhal::v2::spi {

namespace {
namespace impl_espidf_slave {

error::error_t mapEspErr(::esp_err_t err)
{
    // Unlike the other backends, INVALID_STATE is kept distinct from
    // INVALID_ARGUMENT here: the spi_slave driver reports lifecycle
    // conflicts (already initialized / not initialized) with
    // ESP_ERR_INVALID_STATE, and callers of the slave lifecycle API can
    // act on that distinction (re-init vs bad config).
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR,
                                                                             error::error_t::INVALID_STATE);
}

size_t copySpan(uint8_t* destination, size_t capacity, data::ConstDataSpan first, data::ConstDataSpan second)
{
    const size_t first_size = first.size < capacity ? first.size : capacity;
    if (first_size != 0) {
        ::memcpy(destination, first.data, first_size);
    }
    const size_t remaining   = capacity - first_size;
    const size_t second_size = second.size < remaining ? second.size : remaining;
    if (second_size != 0) {
        ::memcpy(destination + first_size, second.data, second_size);
    }
    return first_size + second_size;
}

}  // namespace impl_espidf_slave
}  // namespace

void SpiSlaveBus_espidf::BounceDeleter::operator()(uint8_t* storage) const
{
    ::heap_caps_free(storage);
}

result_t<void> SpiSlaveBus_espidf::init(const spi::SlaveBusConfig& cfg)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    if (cfg.pin_clk < 0 || cfg.pin_mosi < 0 || cfg.pin_miso < 0 || cfg.pin_cs < 0 ||
        !detail::validModeAndBitOrder(cfg.spi_mode, cfg.bit_order)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    ::spi_host_device_t host = SPI2_HOST;
#if defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS)
    int host_ordinal = 0;
    if (!detail_espidf_spi::slaveHostOrdinal(cfg.controller, 2, static_cast<int>(SPI2_HOST), host_ordinal)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    host = static_cast<::spi_host_device_t>(host_ordinal);
#else
    if (!detail_espidf_spi::hostForSlaveController(cfg.controller, host)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#endif

    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }

    _config     = cfg;
    _host       = host;
    _controller = static_cast<int8_t>(static_cast<int>(host) - static_cast<int>(SPI2_HOST));
    _configured = true;
    _driver_broken.store(false, std::memory_order_release);
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)resetForInitialization();
        return initialized;
    }
    return {};
}

bus::CloseOutcome SpiSlaveBus_espidf::teardownBackend(void)
{
    const auto driver_error = abortOperation();
    if (error::isError(driver_error)) {
        // The driver may still retain the descriptor, callback target, and DMA
        // buffers. Preserve that driver-owned storage until a later teardown
        // succeeds; the stopped task itself is safe to reclaim because the
        // callback and caller gates are already closed.
        _driver_broken.store(true, std::memory_order_release);
        deleteStoppedWorker();
        return bus::CloseOutcome::partialOrUnknown(driver_error);
    }
    deleteStoppedWorker();
    _tx_bounce.reset();
    _rx_bounce.reset();
    _bounce_capacity = 0;
    _configured      = false;
    _controller      = -1;
    _driver_broken.store(false, std::memory_order_release);
    return bus::CloseOutcome::success();
}

result_t<void> SpiSlaveBus_espidf::resetForInitialization(void)
{
    auto outcome = teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        return {};
    }
    if (outcome.disposition == bus::CloseDisposition::PartialOrUnknown) {
        quarantineLifecycleAfterPartialTeardown();
    }
    return lhal::v2::make_unexpected(outcome.error_code);
}

result_t<void> SpiSlaveBus_espidf::beginOperationBackend(bus::OperationContext<spi::SlaveAccessConfig>& context)
{
    if (!_configured || isBroken() || _driver_active || _worker_task != nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (context.config.transaction_bytes == 0 || context.config.transaction_bytes > kBounceCapacity) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Cover both the SDK descriptor and the final word written by classic ESP32 DMA.
    const size_t required = (descriptorBytes(context.config.transaction_bytes) + 3u) & ~size_t{3u};
    if (required > _bounce_capacity) {
        // No driver or worker owns these buffers. Avoid holding two pairs during growth.
        _tx_bounce.reset();
        _rx_bounce.reset();
        _bounce_capacity = 0;
        decltype(_tx_bounce) tx{static_cast<uint8_t*>(memory::detail::allocateEspidfTemp(required))};
        if (!tx) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        decltype(_rx_bounce) rx{static_cast<uint8_t*>(memory::detail::allocateEspidfTemp(required))};
        if (!rx) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        _tx_bounce = std::move(tx);
        _rx_bounce = std::move(rx);

        _bounce_capacity = required;
    }
    _callback_state = new (std::nothrow) OperationState;
    if (_callback_state == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    // ISlaveBus invokes this exact overload only for SpiSlaveAccessor.
    _callback_state->_access_config = context.config;
    _callback_state->_generation    = context.runtime.generation;
    auto& accessor                  = static_cast<SpiSlaveAccessor&>(operationOwner(context));
    _callback_state->_accessor.store(&accessor, std::memory_order_relaxed);
    _callback_state->_host     = _host;
    _callback_state->tx_bounce = _tx_bounce.get();
    _callback_state->rx_bounce = _rx_bounce.get();
    _callback_state->fill_byte = _config.tx_fill_byte;
    _callback_state->_frame_id = _frame_id;
    _callback_state->gate.store(0, std::memory_order_release);

    ::spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num        = _config.pin_mosi;
    buscfg.miso_io_num        = _config.pin_miso;
    buscfg.sclk_io_num        = _config.pin_clk;
    buscfg.quadwp_io_num      = -1;
    buscfg.quadhd_io_num      = -1;
    buscfg.max_transfer_sz    = static_cast<int>(descriptorBytes(context.config.transaction_bytes));

    ::spi_slave_interface_config_t slvcfg = {};
    slvcfg.spics_io_num                   = _config.pin_cs;
    slvcfg.queue_size                     = 1;
    slvcfg.mode                           = static_cast<uint8_t>(_config.spi_mode);
    slvcfg.flags                          = _config.bit_order == BitOrder::LsbFirst ? SPI_SLAVE_BIT_LSBFIRST : 0;
    slvcfg.post_trans_cb                  = &SpiSlaveBus_espidf::postTransaction;

    const esp_err_t initialize_error = ::spi_slave_initialize(_host, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
    auto mapped                      = impl_espidf_slave::mapEspErr(initialize_error);
    if (error::isError(mapped)) {
        LHAL_LOGE("spi", "spi_slave_initialize host=%d failed: %s (0x%x)", static_cast<int>(_host),
                  ::esp_err_to_name(initialize_error), static_cast<unsigned>(initialize_error));
        closeCallbackGate();
        detachAccessor();
        delete _callback_state;
        _callback_state = nullptr;
        return lhal::v2::make_unexpected(mapped);
    }
    _driver_active  = true;
    _driver_enabled = true;

    _callback_state->_worker_error.store(error::error_t::ASYNC_RUNNING, std::memory_order_relaxed);
    _callback_state->_worker_state.store(WorkerState::Starting, std::memory_order_relaxed);
    _callback_state->transaction_completed.store(false, std::memory_order_relaxed);
    _callback_state->_accepting.store(true, std::memory_order_release);
    if (::xTaskCreate(&SpiSlaveBus_espidf::workerEntry, "lhal_spi_slave", 3072, _callback_state,
                      configMAX_PRIORITIES - 1, &_worker_task) != pdPASS) {
        _callback_state->_accepting.store(false, std::memory_order_release);
        _callback_state->_worker_state.store(WorkerState::Stopped, std::memory_order_release);
        closeCallbackGate();
        detachAccessor();
        mapped = stopDriver();
        if (error::isError(mapped)) {
            markAccessBroken();
            return lhal::v2::make_unexpected(mapped);
        }
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    _callback_state->worker.store(_worker_task, std::memory_order_release);

    for (;;) {
        const WorkerState state = _callback_state->_worker_state.load(std::memory_order_acquire);
        if (state == WorkerState::Running) {
            return {};
        }
        const error::error_t observed_error = _callback_state->_worker_error.load(std::memory_order_acquire);
        if (state == WorkerState::Failed ||
            (state == WorkerState::Stopped && observed_error != error::error_t::ASYNC_RUNNING)) {
            const error::error_t worker_error = observed_error;
            mapped                            = abortOperation();
            if (error::isError(mapped)) {
                _driver_broken.store(true, std::memory_order_release);
                return lhal::v2::make_unexpected(mapped);
            }
            return lhal::v2::make_unexpected(worker_error);
        }
        if (bus::remainingTimeout(context.runtime, service::sharedNowUs()) == 0) {
            mapped = abortOperation();
            if (error::isError(mapped)) {
                _driver_broken.store(true, std::memory_order_release);
                return lhal::v2::make_unexpected(mapped);
            }
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        ::taskYIELD();
    }
}

bus::EndResult SpiSlaveBus_espidf::endOperationBackend(bus::OperationContext<spi::SlaveAccessConfig>& context,
                                                       const bus::OperationRuntime& close_budget)
{
    auto& accessor = static_cast<SpiSlaveAccessor&>(operationOwner(context));
    if (!_callback_state || &accessor != _callback_state->_accessor.load(std::memory_order_acquire) ||
        context.runtime.generation != _callback_state->_generation || !_driver_active || _worker_task == nullptr) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }

    _callback_state->_accepting.store(false, std::memory_order_release);
    const bool cs_active_at_start = ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) == 0;
    bool stopped                  = false;
    if (cs_active_at_start) {
        // Wait for either the worker to exit or CS to rise within frame_grace.
        // Once CS rises, first allow the ISR post-transaction callback to wake
        // the worker and drain the completed frame before forcing a wake.
        while (_callback_state->_worker_state.load(std::memory_order_acquire) != WorkerState::Stopped) {
            if (::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) != 0) {
                break;
            }
            if (bus::remainingTimeout(close_budget, service::sharedNowUs()) == 0) {
                break;
            }
            ::vTaskDelay(1);
        }
        stopped = (_callback_state->_worker_state.load(std::memory_order_acquire) == WorkerState::Stopped);
        if (!stopped && ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) != 0) {
            constexpr uint32_t kCsPostCompleteGraceMs = 20;
            stopped                                   = waitForWorkerStop(kCsPostCompleteGraceMs);
            if (!stopped) {
                ::xTaskNotifyGive(_worker_task);
                stopped = waitForWorkerStop(kAbortWorkerGraceMs);
            }
        }
    } else {
        ::xTaskNotifyGive(_worker_task);
        stopped = waitForWorkerStop(kAbortWorkerGraceMs);
    }
    if (!stopped) {
        const bool cs_still_low      = ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) == 0;
        const error::error_t aborted = abortOperation();
        if (cs_still_low) {
            if (error::isError(aborted)) {
                _driver_broken.store(true, std::memory_order_release);
                return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck, aborted);
            }
            return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
        }
        // Frame was not active (or finished), but worker exit timed out.
        _driver_broken.store(true, std::memory_order_release);
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck,
                                       error::isError(aborted) ? aborted : error::error_t::TIMEOUT_ERROR);
    }

    error::error_t outcome = _callback_state->_worker_error.load(std::memory_order_acquire);
    if (outcome == error::error_t::ASYNC_RUNNING) {
        outcome = error::error_t::OK;
    }
    closeCallbackGate();
    detachAccessor();
    auto stopped_driver = stopDriver();
    while (stopped_driver == error::error_t::UNSUPPORTED &&
           bus::remainingTimeout(close_budget, service::sharedNowUs()) != 0) {
        if (::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) != 0) {
            stopped_driver = stopDriver();
            if (stopped_driver != error::error_t::UNSUPPORTED) {
                break;
            }
        }
        ::vTaskDelay(1);
    }
    if (stopped_driver == error::error_t::UNSUPPORTED &&
        ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) != 0) {
        stopped_driver = stopDriver();
    }
    if (error::isError(stopped_driver)) {
        _driver_broken.store(true, std::memory_order_release);
        deleteStoppedWorker();
        if (stopped_driver == error::error_t::UNSUPPORTED && outcome == error::error_t::OK) {
            outcome = error::error_t::TIMEOUT_ERROR;
        }
        return bus::EndResult::failure(outcome, bus::EndState::Stuck, stopped_driver);
    }
    deleteStoppedWorker();
    if (error::isError(outcome)) {
        return bus::EndResult::failure(outcome, bus::EndState::Released);
    }
    return bus::EndResult::released();
}

void SpiSlaveBus_espidf::workerEntry(void* arg)
{
    auto* self = static_cast<OperationState*>(arg);
    self->worker.store(::xTaskGetCurrentTaskHandle(), std::memory_order_release);
    self->workerLoop();
}

void SpiSlaveBus_espidf::postTransaction(::spi_slave_transaction_t* transaction)
{
    auto* state   = static_cast<OperationState*>(transaction->user);
    uint32_t gate = state->gate.load(std::memory_order_acquire);
    for (;;) {
        if ((gate & kCallbackGateClosed) != 0 || (gate & kCallbackGateCount) == kCallbackGateCount) {
            return;
        }
        if (state->gate.compare_exchange_weak(gate, gate + 1, std::memory_order_acq_rel, std::memory_order_acquire)) {
            break;
        }
    }
    state->transaction_completed.store(true, std::memory_order_release);
    BaseType_t higher_priority_woken = pdFALSE;
    const TaskHandle_t worker        = state->worker.load(std::memory_order_acquire);
    if (worker != nullptr) {
        ::vTaskNotifyGiveFromISR(worker, &higher_priority_woken);
    }
    state->gate.fetch_sub(1, std::memory_order_release);
    if (higher_priority_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

void SpiSlaveBus_espidf::OperationState::workerLoop()
{
    error::error_t worker_error = prepareAndQueue();
    if (error::isError(worker_error)) {
        _worker_error.store(worker_error, std::memory_order_release);
        _worker_state.store(WorkerState::Failed, std::memory_order_release);
    } else {
        _worker_state.store(WorkerState::Running, std::memory_order_release);
    }

    while (!error::isError(worker_error)) {
        (void)::ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (transaction_completed.exchange(false, std::memory_order_acq_rel)) {
            worker_error = completeTransaction();
            if (error::isError(worker_error)) {
                break;
            }
        }
        if (!_accepting.load(std::memory_order_acquire)) {
            break;
        }
        worker_error = prepareAndQueue();
    }

    _worker_error.store(worker_error, std::memory_order_release);
    if (error::isError(worker_error)) {
        publish(slave::SlaveEvent::BusBroken);
    }
    _worker_state.store(WorkerState::Stopped, std::memory_order_release);
    for (;;) {
        (void)::ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

error::error_t SpiSlaveBus_espidf::OperationState::prepareAndQueue()
{
    const size_t capacity = _access_config.transaction_bytes;

    ::memset(tx_bounce, fill_byte, descriptorBytes(capacity));
    ::memset(rx_bounce, 0, capacity);
    _tx_payload_bytes = 0;
    _tx_frame_queued  = false;
    _tx_frame_bytes   = 0;

    SpiSlaveAccessor* accessor = borrowAccessor();
    if (accessor == nullptr) {
        return error::error_t::CLOSED;
    }
    slave::SlaveQueue& tx = accessor->backendTxQueue();
    if (_access_config.tx_mode == slave::QueueMode::Byte) {
        auto view = tx.peekBytes(capacity);
        if (view.has_value()) {
            _tx_payload_bytes = impl_espidf_slave::copySpan(tx_bounce, capacity, view->first, view->second);
        } else if (view.error() != error::error_t::WOULD_BLOCK) {
            const auto outcome = view.error();
            returnAccessor();
            return outcome;
        }
    } else {
        auto frame = tx.peekFrame();
        if (frame.has_value()) {
            _tx_frame_bytes   = frame->first.size + frame->second.size;
            _tx_payload_bytes = impl_espidf_slave::copySpan(tx_bounce, capacity, frame->first, frame->second);
            _tx_frame_queued  = true;
        } else if (frame.error() != error::error_t::WOULD_BLOCK) {
            const auto outcome = frame.error();
            returnAccessor();
            return outcome;
        }
    }

    returnAccessor();
    transaction           = {};
    transaction.length    = descriptorBytes(capacity) * 8;
    transaction.tx_buffer = tx_bounce;
    transaction.rx_buffer = rx_bounce;
    transaction.user      = this;
    // Keep every DMA buffer HAL-owned even when an installed descriptor is
    // cancelled: queue_reset cannot reclaim SDK-created alignment buffers.
    transaction_completed.store(false, std::memory_order_release);
    const esp_err_t queue_error = ::spi_slave_queue_trans(_host, &transaction, 0);
    const error::error_t queued = impl_espidf_slave::mapEspErr(queue_error);
    if (error::isError(queued)) {
        LHAL_LOGE("spi", "spi_slave_queue_trans host=%d failed: %s (0x%x)", static_cast<int>(_host),
                  ::esp_err_to_name(queue_error), static_cast<unsigned>(queue_error));
    }
    return queued;
}

error::error_t SpiSlaveBus_espidf::OperationState::completeTransaction()
{
    ::spi_slave_transaction_t* completed = nullptr;
    const error::error_t collected =
        impl_espidf_slave::mapEspErr(::spi_slave_get_trans_result(_host, &completed, portMAX_DELAY));
    if (error::isError(collected)) {
        return collected;
    }

    if (completed != &transaction) {
        return error::error_t::IO_ERROR;
    }

    const size_t capacity = _access_config.transaction_bytes;
    size_t wire_bytes     = static_cast<size_t>(transaction.trans_len) / 8;
    if (wire_bytes > capacity) {
        wire_bytes = capacity;
    }

    SpiSlaveAccessor* accessor = borrowAccessor();
    if (accessor == nullptr) {
        return error::error_t::OK;
    }
    slave::SlaveQueue& tx    = accessor->backendTxQueue();
    slave::SlaveQueue& rx    = accessor->backendRxQueue();
    slave::SlaveEvent events = slave::SlaveEvent::TxSpace;

    const size_t consumed = wire_bytes < _tx_payload_bytes ? wire_bytes : _tx_payload_bytes;
    result_t<void> advanced;
    if (_access_config.tx_mode == slave::QueueMode::Byte) {
        advanced = tx.popBytes(consumed);
    } else if (_tx_frame_queued) {
        advanced = tx.popFrame();
    }
    if (!advanced.has_value()) {
        const auto outcome = advanced.error();
        returnAccessor();
        return outcome;
    }

    const bool underrun = wire_bytes > _tx_payload_bytes;
    const bool tx_truncated =
        _access_config.tx_mode == slave::QueueMode::Frame && _tx_frame_queued && consumed < _tx_frame_bytes;
    if (underrun) {
        tx.recordUnderrun();
        events |= slave::SlaveEvent::Underrun;
    }
    if (tx_truncated) {
        const size_t dropped = _tx_frame_bytes - consumed;
        tx.recordDroppedFrames(0, static_cast<uint32_t>(dropped > UINT32_MAX ? UINT32_MAX : dropped));
        events |= slave::SlaveEvent::Overflow;
    }

    if (_access_config.rx_mode == slave::QueueMode::Frame) {
        slave::FrameMetadata metadata;
        metadata.frame_id = ++_frame_id;
        metadata.flags    = slave::FrameFlags::Begin | slave::FrameFlags::End;
        if (underrun) {
            metadata.flags |= slave::FrameFlags::Underrun;
        }
        if (tx_truncated) {
            metadata.flags |= slave::FrameFlags::Overflow | slave::FrameFlags::Truncated;
        }
        auto written = rx.writeObservedFrame({rx_bounce, wire_bytes}, metadata);
        if (!written.has_value() && written.error() != error::error_t::WOULD_BLOCK) {
            const auto outcome = written.error();
            returnAccessor();
            return outcome;
        }
        if (!written.has_value()) {
            events |= slave::SlaveEvent::Overflow;
        }
        events |= slave::SlaveEvent::FrameCompleted;
    } else if (wire_bytes != 0) {
        auto written = rx.write({rx_bounce, wire_bytes});
        if (!written.has_value()) {
            if (written.error() != error::error_t::WOULD_BLOCK) {
                const auto outcome = written.error();
                returnAccessor();
                return outcome;
            }
            rx.recordDroppedFrames(0, static_cast<uint32_t>(wire_bytes));
            events |= slave::SlaveEvent::Overflow;
        } else if (written.value() < wire_bytes) {
            rx.recordDroppedFrames(0, static_cast<uint32_t>(wire_bytes - written.value()));
            events |= slave::SlaveEvent::Overflow;
        }
    }

    if (wire_bytes != 0) {
        events |= slave::SlaveEvent::RxAvailable;
    }
    accessor->backendEvents().publish(events, rx.readable(), tx.writable(), _generation);
    returnAccessor();
    return error::error_t::OK;
}

void SpiSlaveBus_espidf::OperationState::publish(slave::SlaveEvent events)
{
    SpiSlaveAccessor* accessor = borrowAccessor();
    if (accessor == nullptr) {
        return;
    }
    accessor->backendEvents().publish(events, accessor->backendRxQueue().readable(),
                                      accessor->backendTxQueue().writable(), _generation);
    returnAccessor();
}

SpiSlaveAccessor* SpiSlaveBus_espidf::OperationState::borrowAccessor()
{
    uint32_t open = 0;
    if (!accessor_gate.compare_exchange_strong(open, 1, std::memory_order_acq_rel)) return nullptr;
    return _accessor.load(std::memory_order_acquire);
}

void SpiSlaveBus_espidf::OperationState::returnAccessor()
{
    accessor_gate.fetch_sub(1, std::memory_order_release);
}

void SpiSlaveBus_espidf::detachAccessor()
{
    if (!_callback_state) return;
    // Exactly one worker may borrow. The closed bit and borrow count share
    // one atomic so closing also fences a worker about to enter.
    auto& gate = _callback_state->accessor_gate;
    gate.fetch_or(kCallbackGateClosed, std::memory_order_acq_rel);
    while ((gate.load(std::memory_order_acquire) & kCallbackGateCount) != 0) ::vTaskDelay(1);
    _callback_state->_accessor.store(nullptr, std::memory_order_release);
}

void SpiSlaveBus_espidf::closeCallbackGate()
{
    if (_callback_state != nullptr) {
        _callback_state->gate.fetch_or(kCallbackGateClosed, std::memory_order_acq_rel);
    }
}

bool SpiSlaveBus_espidf::waitForCallbackDrain(uint32_t timeout_ms)
{
    if (_callback_state == nullptr) {
        return true;
    }
    const uint32_t started = runtime::millis();
    while ((_callback_state->gate.load(std::memory_order_acquire) & kCallbackGateCount) != 0) {
        if (runtime::millis() - started >= timeout_ms) {
            return false;
        }
        ::vTaskDelay(1);
    }
    return true;
}

error::error_t SpiSlaveBus_espidf::abortOperation()
{
    if (!_callback_state) return error::error_t::OK;
    closeCallbackGate();
    _callback_state->_accepting.store(false, std::memory_order_release);
    detachAccessor();
    if (_worker_task != nullptr) {
        ::xTaskNotifyGive(_worker_task);
        if (!waitForWorkerStop(kAbortWorkerGraceMs)) return error::error_t::TIMEOUT_ERROR;
    }
    const error::error_t stopped = stopDriver();
    (void)deleteStoppedWorker();
    return stopped;
}

bool SpiSlaveBus_espidf::deleteStoppedWorker()
{
    if (_worker_task == nullptr) {
        return true;
    }
    if (_callback_state->_worker_state.load(std::memory_order_acquire) != WorkerState::Stopped) {
        return false;
    }
    closeCallbackGate();
    if (!waitForCallbackDrain(kAbortWorkerGraceMs)) {
        return false;
    }
    if (_callback_state != nullptr) {
        _callback_state->worker.store(nullptr, std::memory_order_release);
    }
    ::vTaskDelete(_worker_task);
    _worker_task = nullptr;
    return true;
}

bool SpiSlaveBus_espidf::waitForWorkerStop(uint32_t timeout_ms)
{
    const uint32_t started = runtime::millis();
    while (_callback_state->_worker_state.load(std::memory_order_acquire) != WorkerState::Stopped) {
        if (timeout_ms != types::TIMEOUT_FOREVER && runtime::millis() - started >= timeout_ms) {
            return false;
        }
        ::vTaskDelay(1);
    }
    return true;
}

error::error_t SpiSlaveBus_espidf::stopDriver()
{
    if (!_driver_active) {
        return error::error_t::OK;
    }
    // Fence new master transactions before observing CS. Checking CS first
    // would leave a TOCTOU window in which the master could assert it before
    // disable, making the later private queue_reset call undefined.
    if (_driver_enabled) {
        const error::error_t disabled = impl_espidf_slave::mapEspErr(::spi_slave_disable(_host));
        if (error::isError(disabled)) {
            return disabled;
        }
        _driver_enabled = false;
    }
    // A low CS may denote an in-flight DMA transaction. ESP-IDF explicitly
    // declares queue_reset undefined in that state and provides no public hard
    // abort. Preserve only backend-owned storage and report unsupported; a
    // later teardown may retry after the master returns CS high.
    if (::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_cs)) == 0) {
        return error::error_t::UNSUPPORTED;
    }
    // No callback that entered before close may overlap driver teardown.
    if (!waitForCallbackDrain(kAbortWorkerGraceMs)) {
        return error::error_t::TIMEOUT_ERROR;
    }
    // queue_reset is private API, so capability/version gating is intentional
    // and documented by this backend rather than inferred from
    // spi_slave_free(). A successful free synchronously removes the interrupt
    // source; only then may OperationState be deleted.
    if (!deleteStoppedWorker()) return error::error_t::TIMEOUT_ERROR;
    const error::error_t reset = impl_espidf_slave::mapEspErr(::spi_slave_queue_reset(_host));
    if (error::isError(reset)) {
        return reset;
    }
    const error::error_t mapped = impl_espidf_slave::mapEspErr(::spi_slave_free(_host));
    if (!error::isError(mapped)) {
        _driver_active = false;
        _frame_id      = _callback_state->_frame_id;
        delete _callback_state;
        _callback_state = nullptr;
    }
    return mapped;
}

void SpiSlaveBus_espidf::abandonDriverOwnedStorage()
{
    // Terminal destructor fallback. The ESP-IDF driver may still own the
    // descriptor and DMA buffers, so intentionally leak only that backend
    // storage. OperationState outlives the bus and all caller borrows have
    // drained. A delayed worker or interrupt can still finish using it.
    closeCallbackGate();
    if (_callback_state != nullptr) {
        _callback_state->worker.store(nullptr, std::memory_order_release);
    }
    _callback_state = nullptr;
    (void)_tx_bounce.release();
    (void)_rx_bounce.release();
    _driver_active  = false;
    _driver_enabled = false;
    _configured     = false;
}

}  // namespace lhal::v2::spi

#endif  // ESP_PLATFORM || host harness

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_INL
