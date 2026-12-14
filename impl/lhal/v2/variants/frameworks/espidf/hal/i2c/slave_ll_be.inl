// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_LL_BE_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_LL_BE_INL

// BE (best-effort, no clock stretch) flavor body of the espidf I2C slave
// backend, included by slave.inl under `#elif LHAL_ESPIDF_I2C_SLAVE_LL_BE`. The
// flavor selection lives in slave.hpp and the includes, debug macros and
// flavor-independent members live in slave.inl, so this file is deliberately NOT
// self-contained: it carries only the BE flavor's HW-facing definitions. Guard
// against a direct include rather than letting it fail as a pile of unknown
// identifiers.
#if !defined(LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_INL) || !LHAL_ESPIDF_I2C_SLAVE_LL_BE
#error "slave_ll_be.inl is a body of slave.inl and must only be included through slave.inl."
#endif

namespace lhal::v2::i2c {

// ---------------------------------------------------------------------------
// Classic ESP32 path: LL best-effort (no clock stretch). The GPIO-matrix / RCC /
// FIFO bring-up is the shared initBringUpHardware() in slave.inl, which carries
// the "why" behind each step; what differs on this flavor is called out at the
// call site below.
// ---------------------------------------------------------------------------

result_t<void> SlaveBus_espidf::init(const i2c::SlaveBusConfig& cfg)
{
#if LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR
    // The ISR dereferences this bus while the flash cache may be disabled.
    if (!::esp_ptr_internal(this)) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
#endif
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    if (cfg.pin_scl < 0 || cfg.pin_sda < 0 || cfg.address_is_10bit || cfg.address > 0x7Fu) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // BE has no clock stretch, so nothing can hold the bus while a `stretch`
    // policy accessor composes its reply -- reject it up front.
    if (cfg.tx_underrun.mode != i2c::TxUnderrun::Fill) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#if !defined(SOC_I2C_SUPPORT_SLAVE) || !SOC_I2C_SUPPORT_SLAVE
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#endif
    const auto port_r = impl_espidf_slave::resolveSlaveControllerPort(cfg.controller);
    if (!port_r.has_value()) {
        return lhal::v2::make_unexpected(port_r.error());
    }

    if (_hw != nullptr || _task != nullptr || _intr != nullptr) {
        auto reset = resetForInitialization();
        if (!reset.has_value()) {
            return reset;
        }
    }
    auto claimed_port = impl_espidf_slave::acquireSlavePort(port_r.value());
    if (!claimed_port.has_value()) {
        return claimed_port;
    }
    _config  = cfg;
    _pin_scl = cfg.pin_scl;
    _pin_sda = cfg.pin_sda;

    {
        portENTER_CRITICAL_SAFE(&_mux);
        resetStateLocked();
        _task_notify_inflight     = 0;
        _queued_worker_inflight   = 0;
        _task_stop                = false;
        _task_running             = true;
        _queued_active            = false;
        _queued_be_reload_pending = false;
        _queued_closing           = false;
        _queued_accessor          = nullptr;
        _queued_context           = nullptr;
        _queued_generation        = 0;
        __atomic_store_n(&_queued_broken, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
        portEXIT_CRITICAL_SAFE(&_mux);
    }
    if (!initStartResponderTask()) {
        detail_espidf_i2c_slave::releasePort(port_r.value());
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    // RX water mark = 1 byte, where LL uses FIFO/2: without a stretch to hold the
    // master, the ISR must capture a write's leading byte as fast as possible
    // because a repeated-START read can follow it immediately. The TX mark stays
    // at FIFO/2 inside the shared sequence, same cadence as LL.
    const ::i2c_port_t port = static_cast<::i2c_port_t>(port_r.value());
    ::i2c_dev_t* const hw   = initBringUpHardware(cfg, port_r.value(), 1);

    // No clock-stretch enable block here, unlike LL: i2c_ll_slave_enable_scl_stretch
    // is a no-op on SoCs without SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE (that is what
    // selects this flavor in the first place), so skip it rather than call a
    // primitive that does nothing.

    if (::esp_intr_alloc(i2c_periph_signal[port].irq, LHAL_DETAIL_I2C_SLAVE_ISR_INTR_FLAGS_, &SlaveBus_espidf::isrThunk,
                         this, &_intr) != ESP_OK) {
        auto reset = resetForInitialization();
        if (!reset.has_value()) {
            return reset;
        }
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    ::i2c_ll_update(hw);

    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)resetForInitialization();
        return initialized;
    }
    return {};
}

bus::CloseOutcome SlaveBus_espidf::teardownBackend(bool wait_task_forever)
{
    if (_queued_active && _queued_accessor != nullptr && _queued_context != nullptr) {
        bus::OperationRuntime zero_budget;
        zero_budget.begin(service::sharedNowUs(), bus::WaitFor::ms(0), bus::OperationMode::Slave);
        zero_budget.beginClose();
        (void)endOperationBackend(*_queued_context, zero_budget);
    }
    bool intr_free_failed = false;
    if (_intr != nullptr) {
        if (_hw != nullptr) {
            ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
            ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
        }
        if (::esp_intr_free(_intr) != ESP_OK) {
            intr_free_failed = true;
        } else {
            _intr = nullptr;
        }
    }

    if (!stopResponderTask(wait_task_forever)) {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        markAccessBroken();
        return bus::CloseOutcome::partialOrUnknown(error::error_t::TIMEOUT_ERROR);
    }
    if (intr_free_failed) {
        return bus::CloseOutcome::partialOrUnknown(error::error_t::I2C_BUS_ERROR);
    }

    _queued_bridge.workerRecoverAfterAllProducersStopped();
    if (!_queued_bridge.workerReset()) {
        return bus::CloseOutcome::partialOrUnknown(error::error_t::INVALID_STATE);
    }

    restorePins();
    if (_hw != nullptr && _port >= 0) {
#if LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_CONTROLLER_CLOCK
        // The matching controller-clock enable was intentionally skipped.
#elif defined(SOC_PERIPH_CLK_CTRL_SHARED) && SOC_PERIPH_CLK_CTRL_SHARED
        PERIPH_RCC_ATOMIC()
        {
            i2c_ll_enable_controller_clock(_hw, false);
        }
#else
        i2c_ll_enable_controller_clock(_hw, false);
#endif

        const ::i2c_port_t port = static_cast<::i2c_port_t>(_port);
#if defined(SOC_RCC_IS_INDEPENDENT) && SOC_RCC_IS_INDEPENDENT
        i2c_ll_enable_bus_clock(port, false);
#else
        PERIPH_RCC_ATOMIC()
        {
            i2c_ll_enable_bus_clock(port, false);
        }
#endif
    }
    if (_port >= 0) {
        detail_espidf_i2c_slave::releasePort(_port);
    }
    _port = -1;
    _hw   = nullptr;

    portENTER_CRITICAL_SAFE(&_mux);
    resetStateLocked();
    _task_notify_inflight     = 0;
    _queued_worker_inflight   = 0;
    _task_stop                = false;
    _task_running             = false;
    _queued_active            = false;
    _queued_be_reload_pending = false;
    _queued_closing           = false;
    _queued_accessor          = nullptr;
    _queued_context           = nullptr;
    _queued_generation        = 0;
    __atomic_store_n(&_queued_broken, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
    // The accessor owns the binding storage and keeps it alive while bound.
    // Keep the binding/owner pair across close/init so the same accessor
    // remains usable; only its unbind path releases the slot.
    portEXIT_CRITICAL_SAFE(&_mux);
    return bus::CloseOutcome::success();
}

result_t<void> SlaveBus_espidf::beginOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context)
{
    auto& accessor = operationOwner(context);
    // A live binding dispatches to the regmap lifecycle when the beginning
    // accessor owns it; a byte-queue Access colliding with a FOREIGN fast
    // path refuses (the two engines cannot share the wire). The pair is
    // snapshotted under _mux (bind/unbind mutate it under the same mux), and
    // the byte-queue guard below re-checks _isr_binding inside ITS critical
    // section: a bindIsrRegMap racing into the gap between this dispatch and
    // the arm must refuse, not coexist.
    portENTER_CRITICAL_SAFE(&_mux);
    IsrRegMapBinding* dispatch_binding     = _isr_binding;
    bus::IAccessor* dispatch_binding_owner = _isr_binding_owner;
    portEXIT_CRITICAL_SAFE(&_mux);
    if (dispatch_binding != nullptr) {
        if (dispatch_binding_owner != &accessor) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return beginRegMapOperationBackend(context);
    }
    if (context.config.tx_mode != slave::QueueMode::Byte || context.config.rx_mode != slave::QueueMode::Byte ||
        _config.tx_underrun.mode != i2c::TxUnderrun::Fill) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#if LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_
    if (!::esp_ptr_internal(&_queued_bridge)) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
#endif
    portENTER_CRITICAL_SAFE(&_mux);
    if (_hw == nullptr || _queued_active || _isr_binding != nullptr ||
        __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0 ||
        !_queued_bridge.workerBegin(context.runtime.generation, _config.tx_underrun.fill_byte)) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    _queued_accessor          = static_cast<SlaveAccessor*>(&accessor);
    _queued_context           = &context;
    _queued_generation        = context.runtime.generation;
    _queued_copied_unique     = 0;
    _queued_popped_confirmed  = 0;
    _queued_active            = true;
    _queued_be_reload_pending = true;
    _queued_closing           = false;
    _queued_tx_ledger.reset();
    __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
    ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_txfifo_rst(_hw);
    ::i2c_ll_rxfifo_rst(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);
    processQueuedWorker();

    portENTER_CRITICAL_SAFE(&_mux);
    const bool ready = _queued_active && _queued_accessor == &accessor && _queued_context == &context &&
                       !_queued_be_reload_pending && __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0;
    portEXIT_CRITICAL_SAFE(&_mux);
    if (ready) return {};
    (void)_queued_bridge.workerRequestClose(context.runtime.generation);
    const auto aborted = stopQueuedProducerAndQuiesce(context.runtime.generation);
    detachQueuedEndpoints();
    if (!aborted.has_value()) return lhal::v2::make_unexpected(aborted.error());
    const bool reset = _queued_bridge.workerReset();
    if (!reset) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
}

result_t<void> SlaveBus_espidf::beginRegMapOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context)
{
    portENTER_CRITICAL_SAFE(&_mux);
    // The binding AND its owner are re-validated inside this critical section:
    // the caller's dispatch snapshot could have been unbound (or unbound and
    // re-bound by a different accessor) in the gap.
    if (_hw == nullptr || _queued_active || _regmap_active || _isr_binding == nullptr ||
        _isr_binding_owner != &operationOwner(context) || __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Quiesce, reset the engine's per-transaction state, PRIME the TX FIFO
    // (BE has no stretch to compose under: a read arriving before the first
    // write/STOP must find the regmap reply already staged), then arm -- all
    // in one pass, no worker/bridge to synchronize with.
    ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_txfifo_rst(_hw);
    ::i2c_ll_rxfifo_rst(_hw);
    _isr_binding->pointer_received = false;
    _isr_binding->write_offset     = 0;
    _isr_binding->tx_offset        = 0;
    rebuildTxRegMapLocked();
    _regmap_active = true;
    ::i2c_ll_set_slave_addr(_hw, _config.address, false);
    ::i2c_ll_enable_intr_mask(
        _hw, impl_espidf_slave::kBeRxWmIntr | I2C_TRANS_COMPLETE_INT_ENA_M | impl_espidf_slave::kBeTxWmIntr);
    ::i2c_ll_update(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);
    return {};
}

bus::EndResult SlaveBus_espidf::endRegMapOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context,
                                                          const bus::OperationRuntime& close_budget)
{
    (void)context;
    bool hard_stopped = false;
    portENTER_CRITICAL_SAFE(&_mux);
    if (!_regmap_active || _hw == nullptr) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    ::i2c_ll_set_slave_addr(_hw, 0x3FFu, true);
    ::i2c_ll_update(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);

    hard_stopped = waitBusIdleWithinBudget(close_budget);

    portENTER_CRITICAL_SAFE(&_mux);
    ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
    if (hard_stopped) {
        killControllerClockAndFenceLocked();
    } else {
        ::i2c_ll_txfifo_rst(_hw);
        ::i2c_ll_rxfifo_rst(_hw);
    }
    _regmap_active = false;
    portEXIT_CRITICAL_SAFE(&_mux);
    if (hard_stopped) {
        restorePins();
        return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck,
                                       error::error_t::TIMEOUT_ERROR);
    }
    return bus::EndResult::released();
}

bus::EndResult SlaveBus_espidf::endOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context,
                                                    const bus::OperationRuntime& close_budget)
{
    auto& accessor = operationOwner(context);
    if (_regmap_active) {
        if (_isr_binding_owner != &accessor) {
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }
        return endRegMapOperationBackend(context, close_budget);
    }
    const uint32_t generation = context.runtime.generation;
    uint32_t dropped_rx       = 0;
    bool hard_stopped         = false;
    portENTER_CRITICAL_SAFE(&_mux);
    if (!_queued_active || _queued_accessor != &accessor || _queued_context != &context || _hw == nullptr) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    ::i2c_ll_set_slave_addr(_hw, 0x3FFu, true);
    ::i2c_ll_update(_hw);
    _queued_closing = true;
    portEXIT_CRITICAL_SAFE(&_mux);
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    if (_test_run_worker_during_queued_end) {
        _test_run_worker_during_queued_end = false;
        processQueuedWorker();
    }
#endif
    hard_stopped = waitBusIdleWithinBudget(close_budget);
    portENTER_CRITICAL_SAFE(&_mux);
    ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
    if (hard_stopped) {
        killControllerClockAndFenceLocked();
    }
    uint32_t free = 0;
    if (!hard_stopped) ::i2c_ll_get_txfifo_len(_hw, &free);
    const uint32_t occupancy = free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
    if (!hard_stopped) {
        auto session = _queued_bridge.isrBegin(generation);
        if (session.status() == detail::SlaveQueueBridgeResult::Accepted) {
            uint32_t rx = 0;
            ::i2c_ll_get_rxfifo_cnt(_hw, &rx);
            if (rx != 0) {
                auto prepared = _queued_bridge.prepareRx(session, rx);
                if (prepared.status == detail::SlaveQueueBridgeResult::Accepted) {
                    if (prepared.first.size != 0)
                        ::i2c_ll_read_rxfifo(_hw, prepared.first.data, static_cast<uint32_t>(prepared.first.size));
                    if (prepared.second.size != 0)
                        ::i2c_ll_read_rxfifo(_hw, prepared.second.data, static_cast<uint32_t>(prepared.second.size));
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
                    if (_test_fail_next_queued_rx_commit) {
                        _test_fail_next_queued_rx_commit = false;
                        (void)_queued_bridge.cancel(session);
                    }
#endif
                    if (_queued_bridge.commitRx(session) != detail::SlaveQueueBridgeResult::Accepted) {
                        dropped_rx += rx;
                        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                    }
                } else {
                    uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
                    while (rx != 0) {
                        const uint32_t count = std::min<uint32_t>(rx, sizeof(scratch));
                        ::i2c_ll_read_rxfifo(_hw, scratch, count);
                        dropped_rx += count;
                        rx -= count;
                    }
                    __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                }
            }
            if (_queued_bridge.boundaryRequired()) (void)_queued_bridge.abortBoundary(session, occupancy);
        } else {
            __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
            uint32_t rx = 0;
            ::i2c_ll_get_rxfifo_cnt(_hw, &rx);
            uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
            while (rx != 0) {
                const uint32_t count = std::min<uint32_t>(rx, sizeof(scratch));
                ::i2c_ll_read_rxfifo(_hw, scratch, count);
                dropped_rx += count;
                rx -= count;
            }
        }
        ::i2c_ll_txfifo_rst(_hw);
        ::i2c_ll_rxfifo_rst(_hw);
    }
    _queued_be_reload_pending = false;
    (void)_queued_bridge.workerRequestClose(generation);
    portEXIT_CRITICAL_SAFE(&_mux);
    if (dropped_rx != 0) {
        auto& queued_accessor = static_cast<SlaveAccessor&>(accessor);
        queued_accessor.backendRecordDroppedBytes(dropped_rx);
        queued_accessor.backendEvents().publish(slave::SlaveEvent::Overflow, queued_accessor.readable(),
                                                queued_accessor.writable(), generation);
    }
    if (hard_stopped) restorePins();
    notifyTaskFromTask();
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    processQueuedWorker();
#endif
    bool forced                   = false;
    bool abort_error              = false;
    error::error_t abort_err_code = error::error_t::INVALID_STATE;
    bus::OperationRuntime worker_budget;
    worker_budget.begin(service::sharedNowUs(), bus::WaitFor::ms(100), bus::OperationMode::Slave);
    worker_budget.beginClose();
    for (;;) {
        if (_queued_bridge.workerTryQuiesce(generation)) break;
        if (bus::remainingTimeout(worker_budget, service::sharedNowUs()) == 0) {
            forced             = true;
            const auto aborted = stopQueuedProducerAndQuiesce(generation);
            if (!aborted.has_value()) {
                abort_error    = true;
                abort_err_code = aborted.error();
            }
            break;
        }
        notifyTaskFromTask();
        ::vTaskDelay(1);
    }
    detachQueuedEndpoints();
    portENTER_CRITICAL_SAFE(&_mux);
    const bool any_broken = __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0 || _queued_bridge.broken();
    __atomic_store_n(&_queued_broken, any_broken ? 1u : 0u, __ATOMIC_RELEASE);
    portEXIT_CRITICAL_SAFE(&_mux);
    if (any_broken) {
        markAccessBroken();
    }
    if (abort_error) {
        markAccessBroken();
        return bus::EndResult::failure(hard_stopped ? error::error_t::TIMEOUT_ERROR : error::error_t::OK,
                                       bus::EndState::Stuck, abort_err_code);
    }
    const bool reset = _queued_bridge.workerReset();
    if (!reset) {
        markAccessBroken();
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, error::error_t::INVALID_STATE);
    }
    if (hard_stopped) {
        return bus::EndResult::failure(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck,
                                       error::error_t::TIMEOUT_ERROR);
    }
    if (forced) {
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, error::error_t::TIMEOUT_ERROR);
    }
    if (any_broken) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::Stuck,
                                       error::error_t::INVALID_STATE);
    }
    return bus::EndResult::released();
}

void SlaveBus_espidf::notifyOperationActivity(bus::IAccessor* owner)
{
    portENTER_CRITICAL_SAFE(&_mux);
    const bool notify = _queued_active && _queued_accessor == owner;
    if (notify && _hw != nullptr && !::i2c_ll_is_bus_busy(_hw)) {
        // Replace the mandatory fill preload when real bytes arrive before
        // the next transaction, without claiming the fill was clocked.
        ::i2c_ll_set_slave_addr(_hw, 0x3FFu, true);
        ::i2c_ll_update(_hw);
        _queued_be_reload_pending = true;
    }
    portEXIT_CRITICAL_SAFE(&_mux);
    if (notify) notifyTaskFromTask();
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    if (notify) {
        processQueuedWorker();
        processQueuedWorker();
    }
#endif
}

void SlaveBus_espidf::resumeQueuedHardwareFromTask()
{
    portENTER_CRITICAL_SAFE(&_mux);
    if (!_queued_active || _queued_closing || !_queued_be_reload_pending || _hw == nullptr ||
        __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0 || _queued_bridge.txPaused()) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    if (::i2c_ll_is_bus_busy(_hw)) {
        // An address may have won just before the task-side fence. Its STOP
        // ISR establishes the real boundary and requests the same reload.
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    auto session = _queued_bridge.isrBegin(_queued_generation);
    if (session.status() != detail::SlaveQueueBridgeResult::Accepted) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    if (_queued_bridge.boundaryRequired()) {
        uint32_t free = 0;
        ::i2c_ll_get_txfifo_len(_hw, &free);
        const uint32_t occupancy = free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
        if (_queued_bridge.abortBoundary(session, occupancy) != detail::SlaveQueueBridgeResult::Accepted) {
            __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        } else {
            ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
            ::i2c_ll_txfifo_rst(_hw);
        }
        portEXIT_CRITICAL_SAFE(&_mux);
        notifyTaskFromTask();
        return;
    }
    ::i2c_ll_txfifo_rst(_hw);
    uint8_t local[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
    auto prepared = _queued_bridge.prepareTx(session, local, sizeof(local));
    if (prepared.status != detail::SlaveQueueBridgeResult::Accepted) {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    ::i2c_ll_write_txfifo(_hw, local, static_cast<uint32_t>(prepared.count));
    if (_queued_bridge.commitTxLoaded(session) != detail::SlaveQueueBridgeResult::Accepted) {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    _queued_be_reload_pending = false;
    ::i2c_ll_set_slave_addr(_hw, _config.address, false);
    ::i2c_ll_enable_intr_mask(
        _hw, impl_espidf_slave::kBeRxWmIntr | I2C_TRANS_COMPLETE_INT_ENA_M | impl_espidf_slave::kBeTxWmIntr);
    ::i2c_ll_update(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);
}

bool SlaveBus_espidf::handleQueuedBeIsrLocked(::i2c_dev_t* hw, uint32_t ints, uint32_t rx, bool& task_woken)
{
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) {
        uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
        uint32_t remaining = rx;
        while (remaining != 0) {
            const uint32_t chunk = std::min<uint32_t>(remaining, sizeof(scratch));
            ::i2c_ll_read_rxfifo(hw, scratch, chunk);
            remaining -= chunk;
        }
        if (rx != 0) __atomic_fetch_add(&_queued_dropped_rx, rx, __ATOMIC_RELAXED);
        if (ints & I2C_TRANS_COMPLETE_INT_ENA_M) {
            ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
            ::i2c_ll_txfifo_rst(hw);
            ::i2c_ll_rxfifo_rst(hw);
        } else {
            // Keep RX/STOP enabled until the accepted write reaches STOP so
            // every subsequently clocked byte is drained and counted exactly.
            ::i2c_ll_disable_intr_mask(hw, impl_espidf_slave::kBeTxWmIntr);
        }
        notifyTaskFromISR(task_woken);
        return false;
    }
    auto session = _queued_bridge.isrBegin(_queued_generation);
    if (session.status() != detail::SlaveQueueBridgeResult::Accepted) return false;
    bool activity      = false;
    auto break_backend = [&]() __attribute__((always_inline))
    {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        ::i2c_ll_set_slave_addr(hw, 0x3FFu, true);
        ::i2c_ll_disable_intr_mask(hw, impl_espidf_slave::kBeTxWmIntr);
        ::i2c_ll_update(hw);
    };
    auto drain_rx = [&](uint32_t count) __attribute__((always_inline))
    {
        if (count == 0) return true;
        auto prepared = _queued_bridge.prepareRx(session, count);
        if (prepared.status != detail::SlaveQueueBridgeResult::Accepted) {
            uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
            uint32_t remaining = count;
            while (remaining != 0) {
                const uint32_t chunk = std::min<uint32_t>(remaining, sizeof(scratch));
                ::i2c_ll_read_rxfifo(hw, scratch, chunk);
                remaining -= chunk;
            }
            __atomic_fetch_add(&_queued_dropped_rx, count, __ATOMIC_RELAXED);
            break_backend();
            return false;
        }
        if (prepared.first.size != 0)
            ::i2c_ll_read_rxfifo(hw, prepared.first.data, static_cast<uint32_t>(prepared.first.size));
        if (prepared.second.size != 0)
            ::i2c_ll_read_rxfifo(hw, prepared.second.data, static_cast<uint32_t>(prepared.second.size));
        if (_queued_bridge.commitRx(session) != detail::SlaveQueueBridgeResult::Accepted) {
            break_backend();
            return false;
        }
        activity = true;
        return true;
    };
    auto refill_tx = [&]() __attribute__((always_inline))
    {
        uint32_t free = 0;
        ::i2c_ll_get_txfifo_len(hw, &free);
        const uint32_t occupancy = free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
        if (_queued_bridge.observeFifo(session, occupancy) != detail::SlaveQueueBridgeResult::Accepted) {
            break_backend();
            return false;
        }
        if (free != 0) {
            uint8_t local[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
            auto prepared = _queued_bridge.prepareTx(session, local, std::min<size_t>(free, sizeof(local)));
            if (prepared.status != detail::SlaveQueueBridgeResult::Accepted) {
                break_backend();
                return false;
            }
            ::i2c_ll_write_txfifo(hw, local, static_cast<uint32_t>(prepared.count));
            if (_queued_bridge.commitTxLoaded(session) != detail::SlaveQueueBridgeResult::Accepted) {
                break_backend();
                return false;
            }
        }
        activity = true;
        return true;
    };
    if ((ints & impl_espidf_slave::kBeRxWmIntr) && rx) {
        (void)drain_rx(rx);
        rx = 0;
    }
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0 && (ints & impl_espidf_slave::kBeTxWmIntr))
        (void)refill_tx();
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0 && (ints & I2C_TRANS_COMPLETE_INT_ENA_M)) {
        if (rx) (void)drain_rx(rx);
        if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0) {
            uint32_t free = 0;
            ::i2c_ll_get_txfifo_len(hw, &free);
            const uint32_t occupancy =
                free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
            if (_queued_bridge.stopBoundary(session, occupancy) != detail::SlaveQueueBridgeResult::Accepted) {
                break_backend();
            } else {
                ::i2c_ll_set_slave_addr(hw, 0x3FFu, true);
                ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
                ::i2c_ll_txfifo_rst(hw);
                ::i2c_ll_update(hw);
                _queued_be_reload_pending = true;
                activity                  = true;
            }
        }
    }
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0 && (ints & I2C_TRANS_COMPLETE_INT_ENA_M)) {
        ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
        ::i2c_ll_txfifo_rst(hw);
        ::i2c_ll_rxfifo_rst(hw);
    }
    if (activity || __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) notifyTaskFromISR(task_woken);
    return activity;
}

void SlaveBus_espidf::handleIsr()
{
    ::i2c_dev_t* hw = _hw;
    if (hw == nullptr) {
        return;
    }
    bool woken = false;

    uint32_t ints = 0;
    ::i2c_ll_get_intr_mask(hw, &ints);
    ::i2c_ll_clear_intr_mask(hw, ints);

    uint32_t rx = 0;
    ::i2c_ll_get_rxfifo_cnt(hw, &rx);

    portENTER_CRITICAL_ISR(&_mux);

    if (_queued_active) {
        (void)handleQueuedBeIsrLocked(hw, ints, rx, woken);
        portEXIT_CRITICAL_ISR(&_mux);
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
        processQueuedWorker();
#endif
        if (woken) portYIELD_FROM_ISR();
        return;
    }

    // Snapshot once per pass: bindIsrRegMap/unbindIsrRegMap only run in task
    // context under this same _mux, so this cannot flip mid-pass.
    const bool regmap_fast_path = (_isr_binding != nullptr);

    if (!regmap_fast_path) {
        // No lifecycle is live (the address comparator is parked outside an
        // Access), so nothing can address-match: this pass is spurious or a
        // teardown straggler. Drain and reset defensively.
        if (rx) {
            uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
            uint32_t remaining = rx;
            while (remaining != 0) {
                const uint32_t count = std::min<uint32_t>(remaining, sizeof(scratch));
                ::i2c_ll_read_rxfifo(hw, scratch, count);
                remaining -= count;
            }
        }
        if (ints & I2C_TRANS_COMPLETE_INT_ENA_M) {
            ::i2c_ll_txfifo_rst(hw);
        }
        notifyConsumerFromISR(woken);
        portEXIT_CRITICAL_ISR(&_mux);
        if (woken) {
            portYIELD_FROM_ISR();
        }
        return;
    }

    // RX water-mark: the regmap engine interprets bytes as pointer/register
    // data directly; the reply compose happens INSIDE drainRxRegMapLocked at
    // the moment the pointer byte is seen (pre-write compose), so a
    // repeated-START read that follows sees correct data without waiting on a
    // task while data bytes of the same transaction cannot leak into the
    // reply.
    if ((ints & impl_espidf_slave::kBeRxWmIntr) && rx) {
        drainRxRegMapLocked(rx);
        rx = 0;
    }

    // TX water-mark: the FIFO dropped below the threshold. Per the class
    // comment, this only happens while genuinely being read (a write phase's
    // FIFO stays topped from the last STOP and never re-triggers it).
    if (ints & impl_espidf_slave::kBeTxWmIntr) {
        fillTxRegMapLocked();
    }

    // STOP: close out the transaction and re-prime the TX FIFO right here --
    // BE has no address-match interrupt to defer that to (unlike LL), and no
    // stretch to compose under, so a read arriving before the next write must
    // find the reply already staged.
    if (ints & I2C_TRANS_COMPLETE_INT_ENA_M) {
        if (rx) {
            drainRxRegMapLocked(rx);
            rx = 0;
        }
        ::i2c_ll_txfifo_rst(hw);
        // Next transaction's first byte is a new pointer (SPLIT / repeat-
        // read rely on the binding's pointer itself persisting, so it is
        // NOT reset here).
        _isr_binding->pointer_received = false;
        _isr_binding->write_offset     = 0;
        rebuildTxRegMapLocked();
    }

    // Wake a consumer parked in waitForActivity on this activity (RX applied
    // or STOP) so a custom loop resumes without a poll delay.
    notifyConsumerFromISR(woken);

    portEXIT_CRITICAL_ISR(&_mux);

    if (woken) {
        portYIELD_FROM_ISR();
    }
}

}  // namespace lhal::v2::i2c

#endif
