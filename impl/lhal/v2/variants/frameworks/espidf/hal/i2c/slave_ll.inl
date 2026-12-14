// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_LL_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_LL_INL

// LL (clock-stretch) flavor body of the espidf I2C slave backend, included by
// slave.inl under `#if LHAL_ESPIDF_I2C_SLAVE_LL`. The flavor selection lives in
// slave.hpp and the includes, debug macros and flavor-independent members live in
// slave.inl, so this file is deliberately NOT self-contained: it carries only the
// LL flavor's HW-facing definitions. Guard against a direct include rather than
// letting it fail as a pile of unknown identifiers.
#if !defined(LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_INL) || !LHAL_ESPIDF_I2C_SLAVE_LL
#error "slave_ll.inl is a body of slave.inl and must only be included through slave.inl."
#endif

namespace lhal::v2::i2c {

// ---------------------------------------------------------------------------
// Stretch-capable SoC path: LL stretch primitive.
//
// THE one non-obvious requirement: i2c_set_pin(..., I2C_MODE_SLAVE) leaves SCL
// input-only, so the slave can never drive SCL low to clock-stretch. We must
// reconnect the SCL output route to the GPIO matrix; without it the HW stretch
// logic fires internally but never reaches the wire, the master clocks through
// an empty FIFO and reads a leaked address byte + underrun.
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
    if (cfg.pin_scl < 0 || cfg.pin_sda < 0 || cfg.address_is_10bit || cfg.address > 0x7Fu ||
        (cfg.tx_underrun.mode != i2c::TxUnderrun::Fill && cfg.tx_underrun.mode != i2c::TxUnderrun::Stretch)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (cfg.tx_underrun.mode == i2c::TxUnderrun::Stretch &&
        !bus::detail::waitFitsMilliseconds(cfg.tx_underrun.stretch_limit)) {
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
        _hold_kind                   = HoldKind::none;
        _tx_hold_started             = 0;
        _masked_intrs                = 0;
        _baseline_intrs              = 0;
        _rx_hold_reserve_tail        = false;
        _queued_tx_boundary_required = false;
        _task_notify_inflight        = 0;
        _queued_worker_inflight      = 0;
        _task_stop                   = false;
        _task_running                = true;
        _queued_active               = false;
        _queued_accessor             = nullptr;
        _queued_context              = nullptr;
        _queued_generation           = 0;
        __atomic_store_n(&_queued_broken, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
        portEXIT_CRITICAL_SAFE(&_mux);
    }
    if (!initStartResponderTask()) {
        detail_espidf_i2c_slave::releasePort(port_r.value());
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    // RX water mark at half the HW FIFO (16B): the ISR is notified every ~16B for
    // a steady streaming cadence instead of per-byte. A short write (e.g. a
    // 1-byte register pointer) below the mark is still drained -- at the read
    // address-match stretch (write-then-read) or at STOP -- so it stays
    // available, and RX_FULL is the back-pressure safety above the mark. BE
    // cannot wait like this; see its call site.
    const ::i2c_port_t port = static_cast<::i2c_port_t>(port_r.value());
    ::i2c_dev_t* const hw   = initBringUpHardware(cfg, port_r.value(), LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ / 2);

    // Enable SCL stretch with a large protect count covering worst-case ISR/task
    // latency, then clear any stretch left from a prior session.
    ::i2c_ll_slave_enable_scl_stretch(hw, true);
    ::i2c_ll_slave_set_stretch_protect_num(hw, 0x3ff);
    ::i2c_ll_slave_clear_stretch(hw);

    if (::esp_intr_alloc(i2c_periph_signal[port].irq, LHAL_DETAIL_I2C_SLAVE_ISR_INTR_FLAGS_, &SlaveBus_espidf::isrThunk,
                         this, &_intr) != ESP_OK) {
        auto reset = resetForInitialization();
        if (!reset.has_value()) {
            return reset;
        }
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    _baseline_intrs = I2C_RXFIFO_WM_INT_ENA_M | I2C_TRANS_COMPLETE_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M;
    ::i2c_ll_update(hw);
#if LHAL_DEBUG_ESPIDF_I2C_SLAVE_GPIO_MARKERS
    {
        const int mpins[3] = {LHAL_DEBUG_ESPIDF_I2C_SLAVE_TX_FILL_MARKER_PIN,
                              LHAL_DEBUG_ESPIDF_I2C_SLAVE_RX_DRAIN_MARKER_PIN,
                              LHAL_DEBUG_ESPIDF_I2C_SLAVE_STRETCH_MARKER_PIN};
        for (int i = 0; i < 3; ++i) {
            ::gpio_set_direction((::gpio_num_t)mpins[i], GPIO_MODE_OUTPUT);
            ::gpio_set_level((::gpio_num_t)mpins[i], 0);
        }
    }
#endif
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
    _hold_kind                   = HoldKind::none;
    _tx_hold_started             = 0;
    _masked_intrs                = 0;
    _baseline_intrs              = 0;
    _rx_hold_reserve_tail        = false;
    _queued_tx_boundary_required = false;
    _task_notify_inflight        = 0;
    _queued_worker_inflight      = 0;
    _task_stop                   = false;
    _task_running                = false;
    _queued_active               = false;
    _queued_accessor             = nullptr;
    _queued_context              = nullptr;
    _queued_generation           = 0;
    __atomic_store_n(&_queued_broken, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
    portEXIT_CRITICAL_SAFE(&_mux);
    return bus::CloseOutcome::success();
}

result_t<void> SlaveBus_espidf::beginOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context)
{
    auto& accessor = operationOwner(context);
    // A live binding dispatches to the regmap lifecycle when the beginning
    // accessor owns it (bound just before this call); a byte-queue Access
    // colliding with a FOREIGN fast path refuses -- the two engines cannot
    // share the wire. The pair is snapshotted under _mux (bind/unbind mutate
    // it under the same mux), and the byte-queue guard below re-checks
    // _isr_binding inside ITS critical section: a bindIsrRegMap racing into
    // the gap between this dispatch and the arm must refuse, not coexist.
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
    if (context.config.tx_mode != slave::QueueMode::Byte || context.config.rx_mode != slave::QueueMode::Byte) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#if LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_
    if (!::esp_ptr_internal(&_queued_bridge)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
#endif
    portENTER_CRITICAL_SAFE(&_mux);
    if (_hw == nullptr || _queued_active || _isr_binding != nullptr ||
        __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!_queued_bridge.workerBegin(context.runtime.generation, _config.tx_underrun.fill_byte)) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    _queued_accessor             = static_cast<SlaveAccessor*>(&accessor);
    _queued_context              = &context;
    _queued_generation           = context.runtime.generation;
    _queued_copied_unique        = 0;
    _queued_popped_confirmed     = 0;
    _queued_worker_runs          = 0;
    _queued_tx_boundary_required = false;
    __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
    _queued_active = true;
    _queued_tx_ledger.reset();
    ::i2c_ll_txfifo_rst(_hw);
    ::i2c_ll_rxfifo_rst(_hw);
    ::i2c_ll_slave_clear_stretch(_hw);
    ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
    portEXIT_CRITICAL_SAFE(&_mux);

    // Prime caller-prequeued TX bytes synchronously while every peripheral
    // interrupt is still masked. Enabling address-match first would let an
    // external master observe fill bytes merely because the worker task had
    // not run yet.
    processQueuedWorker();

    portENTER_CRITICAL_SAFE(&_mux);
    if (!_queued_active || _queued_accessor != &accessor || _queued_context != &context ||
        __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) {
        portEXIT_CRITICAL_SAFE(&_mux);
        (void)_queued_bridge.workerRequestClose(context.runtime.generation);
        const auto aborted = stopQueuedProducerAndQuiesce(context.runtime.generation);
        detachQueuedEndpoints();
        if (!aborted.has_value()) return lhal::v2::make_unexpected(aborted.error());
        const bool reset = _queued_bridge.workerReset();
        if (!reset) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    ::i2c_ll_set_slave_addr(_hw, _config.address, false);
    ::i2c_ll_enable_intr_mask(_hw, _baseline_intrs);
    ::i2c_ll_update(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);
    return {};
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
    // Quiesce, reset the engine's per-transaction state, then arm -- all in
    // one pass, no worker/bridge to synchronize with. The TX FIFO is left
    // EMPTY on purpose: the first read composes under its ADDRESS_MATCH
    // stretch (a prefill would stream stale bytes without stretching).
    ::i2c_ll_disable_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_clear_intr_mask(_hw, I2C_LL_INTR_MASK);
    ::i2c_ll_txfifo_rst(_hw);
    ::i2c_ll_rxfifo_rst(_hw);
    ::i2c_ll_slave_clear_stretch(_hw);
    _isr_binding->pointer_received = false;
    _isr_binding->write_offset     = 0;
    _isr_binding->tx_offset        = 0;
    _regmap_active                 = true;
    ::i2c_ll_set_slave_addr(_hw, _config.address, false);
    ::i2c_ll_enable_intr_mask(_hw, _baseline_intrs);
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
        ::i2c_ll_slave_clear_stretch(_hw);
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
    // Fence new address matches before waiting for an already accepted wire
    // transaction to reach STOP. A 10-bit address cannot match this bus's
    // configured 7-bit address, while the transaction already in progress no
    // longer consults the address comparator.
    ::i2c_ll_set_slave_addr(_hw, 0x3FFu, true);
    ::i2c_ll_update(_hw);
    portEXIT_CRITICAL_SAFE(&_mux);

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
                    if (prepared.first.size != 0) {
                        ::i2c_ll_read_rxfifo(_hw, prepared.first.data, static_cast<uint32_t>(prepared.first.size));
                    }
                    if (prepared.second.size != 0) {
                        ::i2c_ll_read_rxfifo(_hw, prepared.second.data, static_cast<uint32_t>(prepared.second.size));
                    }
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
            if (_queued_bridge.boundaryRequired()) {
                (void)_queued_bridge.abortBoundary(session, occupancy);
            }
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
    }
    if (!hard_stopped) {
        ::i2c_ll_txfifo_rst(_hw);
        ::i2c_ll_rxfifo_rst(_hw);
        ::i2c_ll_slave_clear_stretch(_hw);
    }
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
        const uint32_t remaining = bus::remainingTimeout(worker_budget, service::sharedNowUs());
        if (remaining == 0) {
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
    portEXIT_CRITICAL_SAFE(&_mux);
    if (notify) notifyTaskFromTask();
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    if (notify) processQueuedWorker();
#endif
}

#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_QUEUE_RX_BACKPRESSURE) && LHAL_TEST_ESPIDF_I2C_SLAVE_QUEUE_RX_BACKPRESSURE
bool SlaveBus_espidf::testRxBackpressureHeld()
{
    portENTER_CRITICAL_SAFE(&_mux);
    const bool held =
        _queued_active && _hold_kind == HoldKind::rx_full && __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0;
    portEXIT_CRITICAL_SAFE(&_mux);
    return held;
}
#endif

void SlaveBus_espidf::resumeQueuedHardwareFromTask()
{
    portENTER_CRITICAL_SAFE(&_mux);
    if (!_queued_active || _hw == nullptr || __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    auto session = _queued_bridge.isrBegin(_queued_generation);
    if (session.status() != detail::SlaveQueueBridgeResult::Accepted) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return;
    }
    if (_hold_kind == HoldKind::rx_full) {
        uint32_t rx = 0;
        ::i2c_ll_get_rxfifo_cnt(_hw, &rx);
        const size_t reserve_bytes    = _rx_hold_reserve_tail ? LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ : 0;
        const uint32_t reserve_events = _rx_hold_reserve_tail ? 1u : 0u;
        bool ready                    = false;
        if (rx == 0) {
            ready = _queued_bridge.rxCanAccept(session, reserve_bytes, reserve_events) ==
                    detail::SlaveQueueBridgeResult::Accepted;
        } else {
            auto prepared = _queued_bridge.prepareRx(session, rx, reserve_bytes, reserve_events);
            if (prepared.status == detail::SlaveQueueBridgeResult::Accepted) {
                if (prepared.first.size != 0) {
                    ::i2c_ll_read_rxfifo(_hw, prepared.first.data, static_cast<uint8_t>(prepared.first.size));
                }
                if (prepared.second.size != 0) {
                    ::i2c_ll_read_rxfifo(_hw, prepared.second.data, static_cast<uint8_t>(prepared.second.size));
                }
                ready = _queued_bridge.commitRx(session) == detail::SlaveQueueBridgeResult::Accepted;
                if (!ready) {
                    __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                }
            }
        }
        if (ready) {
            const uint32_t masked = clearHoldLocked();
            ::i2c_ll_slave_clear_stretch(_hw);
            enableMaskedInterrupts(masked);
        }
    } else if (_hold_kind == HoldKind::address_read || _hold_kind == HoldKind::tx_empty) {
        uint32_t free = 0;
        ::i2c_ll_get_txfifo_len(_hw, &free);
        uint8_t local[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
        bool allow_fill = _config.tx_underrun.mode == i2c::TxUnderrun::Fill;
        if (!allow_fill) {
            const auto ms              = bus::detail::checkedWaitMilliseconds(_config.tx_underrun.stretch_limit);
            const ::TickType_t budget  = impl_espidf_slave::ticks(ms.has_value() ? *ms : 0u);
            const ::TickType_t elapsed = ::xTaskGetTickCount() - _tx_hold_started;
            allow_fill                 = elapsed >= budget;
        }
        auto prepared = _queued_bridge.prepareTx(session, local, std::min<size_t>(free, sizeof(local)), allow_fill);
        if (prepared.status == detail::SlaveQueueBridgeResult::Accepted) {
            ::i2c_ll_write_txfifo(_hw, local, static_cast<uint32_t>(prepared.count));
            if (_queued_bridge.commitTxLoaded(session) == detail::SlaveQueueBridgeResult::Accepted) {
                _queued_tx_boundary_required = true;
            }
            const uint32_t masked = clearHoldLocked();
            ::i2c_ll_slave_clear_stretch(_hw);
            enableMaskedInterrupts(masked);
        }
    }
    portEXIT_CRITICAL_SAFE(&_mux);
}

void SlaveBus_espidf::enterTxHoldFromIsrLocked(bool& task_woken, bool address_read)
{
    // RX back-pressure owns the physical stretch until read() has first drained
    // the ring and the residual FIFO tail. Do not reclassify it as a TX hold:
    // write() would then release SCL while RX still has no space. Once read()
    // lifts RX_FULL, the read reaches TX_EMPTY and re-enters here to establish
    // the normal TX hold (or refill immediately from an already queued reply).
    if (_hold_kind == HoldKind::rx_full) {
        return;
    }
    const HoldKind next = address_read ? HoldKind::address_read : HoldKind::tx_empty;
    if (_hold_kind != next) {
        _tx_hold_started = ::xTaskGetTickCountFromISR();
    }
    _hold_kind = next;
    if ((_masked_intrs & I2C_SLAVE_STRETCH_INT_ENA_M) == 0) {
        _masked_intrs |= I2C_SLAVE_STRETCH_INT_ENA_M;
        ::i2c_ll_clear_intr_mask(_hw, I2C_SLAVE_STRETCH_INT_ENA_M);
        ::i2c_ll_disable_intr_mask(_hw, I2C_SLAVE_STRETCH_INT_ENA_M);
    }
    notifyTaskFromISR(task_woken);
}

void SlaveBus_espidf::enterRxHoldFromIsrLocked(bool reserve_tail)
{
    if (_hold_kind == HoldKind::rx_full) {
        _rx_hold_reserve_tail = _rx_hold_reserve_tail || reserve_tail;
        return;  // already holding this transaction's full ring: do not re-mask
    }
    _hold_kind            = HoldKind::rx_full;
    _rx_hold_reserve_tail = reserve_tail;
    // Mask BOTH the stretch and the RX water mark: the HW already holds SCL low
    // (RX_FULL) and the FIFO stays at/over the mark while the ring is full, so an
    // unmasked ISR would spin re-entering here. Do NOT clear the stretch -- that is
    // the back-pressure. Once read() drains the ring and notifies the responder
    // task, resumeQueuedHardwareFromTask() re-enables these (masked & baseline)
    // and clears the stretch. No stretch budget: unlike a TX underrun there is
    // no fill fallback for RX (fabricating received bytes would lose data); the
    // consumer's read() progress is what lifts the hold.
    const uint32_t bits = (I2C_SLAVE_STRETCH_INT_ENA_M | I2C_RXFIFO_WM_INT_ENA_M) & ~_masked_intrs;
    if (bits != 0) {
        _masked_intrs |= bits;
        ::i2c_ll_clear_intr_mask(_hw, bits);
        ::i2c_ll_disable_intr_mask(_hw, bits);
    }
}

uint32_t SlaveBus_espidf::clearHoldLocked()
{
    const uint32_t masked = _masked_intrs;
    _hold_kind            = HoldKind::none;
    _tx_hold_started      = 0;
    _masked_intrs         = 0;
    _rx_hold_reserve_tail = false;
    return masked;
}

void SlaveBus_espidf::enableMaskedInterrupts(uint32_t mask)
{
    ::i2c_dev_t* hw = _hw;
    if (hw != nullptr) {
        const uint32_t enable = mask & _baseline_intrs;
        if (enable != 0) {
            ::i2c_ll_enable_intr_mask(hw, enable);
        }
    }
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
    const bool is_read = (::i2c_ll_slave_get_read_write_status(hw) == I2C_SLAVE_READ_BY_MASTER);

    portENTER_CRITICAL_ISR(&_mux);

    if (_queued_active) {
        (void)handleQueuedIsrLocked(hw, ints, rx, is_read, woken);
        portEXIT_CRITICAL_ISR(&_mux);
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
        // Deterministic worker-context seam: the host fake has no scheduler.
        processQueuedWorker();
#endif
        if (woken) portYIELD_FROM_ISR();
        return;
    }

    // Regmap engine bound? Snapshot once per pass: bind/unbind run in task
    // context under the same _mux, so this cannot flip mid-pass. While bound,
    // the engine serves everything inside the ISR and never enters the hold
    // machine -- the stretch causes below degrade to an in-ISR fill/drain +
    // immediate clear, acting purely as a latency safety net.
    const bool regmap_fast_path = (_isr_binding != nullptr);

    if (!regmap_fast_path) {
        // No lifecycle is live (the address comparator is parked outside an
        // Access), so nothing can address-match: this pass is spurious or a
        // teardown straggler. Drain and clear defensively so a level-type
        // source cannot spin the ISR.
        if (rx) {
            uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
            uint32_t remaining = rx;
            while (remaining != 0) {
                const uint32_t count = std::min<uint32_t>(remaining, sizeof(scratch));
                ::i2c_ll_read_rxfifo(hw, scratch, count);
                remaining -= count;
            }
        }
        ::i2c_ll_disable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
        if (ints & I2C_SLAVE_STRETCH_INT_ENA_M) {
            ::i2c_ll_slave_clear_stretch(hw);
        }
        notifyConsumerFromISR(woken);
        portEXIT_CRITICAL_ISR(&_mux);
        if (woken) {
            portYIELD_FROM_ISR();
        }
        return;
    }

    // RX water-mark: the regmap engine applies the written bytes straight to
    // the backing store (pre-write compose at the pointer byte, see
    // drainRxRegMapLocked) -- no ring, no back-pressure hold.
    if ((ints & I2C_RXFIFO_WM_INT_ENA_M) && rx) {
        drainRxRegMapLocked(rx);
        rx = 0;
    }

    // TX water-mark: during a read the FIFO has drained to its threshold
    // (FIFO/2). The register map always has a next byte -- top up proactively
    // and keep the water mark armed (it only drops below the threshold while a
    // read genuinely drains it), so the master clocks the reply continuously.
#if LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_
    if (ints & I2C_TXFIFO_WM_INT_ENA_M) {
        if (is_read) {
            fillTxRegMapLocked();
        } else {
            // Storm brake: the raw TXFIFO_WM source is level-type (valid while the
            // FIFO count stays below the threshold), and is_read (sr.slave_rw) only
            // tracks the most recent ADDRESS MATCH. Disable it here so a
            // stale-direction pass can never spin the ISR.
            ::i2c_ll_disable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
        }
    }
#endif

    // STOP: tear down the transaction. Handled BEFORE the stretch causes: when
    // a delayed ISR pass sees both the previous transaction's STOP and the
    // next transaction's ADDRESS_MATCH stretch in one snapshot, the bus-order
    // is STOP first.
    if (ints & I2C_TRANS_COMPLETE_INT_ENA_M) {
        if (rx) {
            // Transaction ending: whatever the FIFO still holds is this
            // transaction's write tail -- apply it now.
            drainRxRegMapLocked(rx);
            rx = 0;
        }
        // TX teardown is direction-INDEPENDENT: is_read is stale here both in the
        // race where the next transaction's address phase already ran before this
        // pass, and deterministically at the final STOP of a read->RESTART->write
        // composite. Gating on it leaves the level-type TXFIFO_WM armed with nothing
        // left to disable it (see the storm brake above). A write-STOP's TX FIFO is
        // idle, so the unconditional reset is harmless in that direction.
        ::i2c_ll_disable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
        ::i2c_ll_txfifo_rst(hw);
        const uint32_t masked = clearHoldLocked();
        if (masked != 0) {
            ::i2c_ll_slave_clear_stretch(hw);
            enableMaskedInterrupts(masked);
        }
        // Fresh transaction boundary for the regmap engine: the next
        // transaction starts with a fresh pointer phase. Do NOT recompose
        // here -- the txfifo_rst above leaves the FIFO empty on purpose, so
        // the next read stretches at ADDRESS_MATCH and the reply is composed
        // fresh under that stretch (a prefilled FIFO would stream WITHOUT
        // stretching, serving stale bytes to a read whose pointer write the
        // ISR has not drained yet). `pointer` itself persists (SPLIT read).
        _isr_binding->pointer_received = false;
        _isr_binding->write_offset     = 0;
    }

    // Stretch: the HW is holding SCL low waiting for us.
    if (ints & I2C_SLAVE_STRETCH_INT_ENA_M) {
        LHAL_DETAIL_I2C_SLAVE_MARK_HIGH_(LHAL_DEBUG_ESPIDF_I2C_SLAVE_STRETCH_MARKER_PIN);
        ::i2c_slave_stretch_cause_t cause;
        ::i2c_ll_slave_get_stretch_cause(hw, &cause);
        if (cause == I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH) {
            if (_hold_kind != HoldKind::none) {
                // Defensive: the regmap engine never enters the hold machine,
                // so a lingering hold can only be teardown residue.
                const uint32_t masked = clearHoldLocked();
                enableMaskedInterrupts(masked);
            }
            if (rx) {
                // Write phase: any pending RX is pointer/register data.
                drainRxRegMapLocked(rx);
                rx = 0;
            }
            if (is_read) {
                // Compose the reply under the stretch and release inside
                // this pass. An EMPTY FIFO means nothing is composed yet
                // (pure read from the persisted pointer): rebuild from
                // scratch, which also resets the stale tx_offset of the
                // previous transaction. A non-empty FIFO holds this
                // transaction's own pre-write window (composed when the
                // pointer byte drained above / at the RX watermark) and
                // may already be streaming -- only top it up, never reset
                // it (a reset would resend bytes the master already read).
                uint32_t free_len = 0;
                ::i2c_ll_get_txfifo_len(hw, &free_len);
                if (free_len >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_) {
                    rebuildTxRegMapLocked();
                } else {
                    fillTxRegMapLocked();
                }
                ::i2c_ll_slave_clear_stretch(hw);
#if LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_
                // Re-arm the proactive top-up for the read now streaming.
                ::i2c_ll_enable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
#endif
            } else if (_hold_kind != HoldKind::rx_full) {
                ::i2c_ll_slave_clear_stretch(hw);
            }
        } else if (cause == I2C_SLAVE_STRETCH_CAUSE_TX_EMPTY) {
            // Long-read continuation from the register map: always has a
            // next byte, so fill and release inside this ISR pass.
            fillTxRegMapLocked();
            ::i2c_ll_slave_clear_stretch(hw);
#if LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_
            ::i2c_ll_enable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
#endif
        } else if (cause == I2C_SLAVE_STRETCH_CAUSE_RX_FULL) {
            // The regmap engine drains straight to the backing store (no ring,
            // no hold) and releases -- an RX_FULL here only means this ISR was
            // late.
            if (rx) {
                drainRxRegMapLocked(rx);
            }
            ::i2c_ll_slave_clear_stretch(hw);
            rx = 0;
        } else {
            ::i2c_ll_slave_clear_stretch(hw);
        }
        LHAL_DETAIL_I2C_SLAVE_MARK_LOW_(LHAL_DEBUG_ESPIDF_I2C_SLAVE_STRETCH_MARKER_PIN);
    }

    // Wake a consumer parked in waitForActivity on this activity (RX applied,
    // reply composed, or STOP) so a custom loop resumes without a poll delay.
    notifyConsumerFromISR(woken);

    portEXIT_CRITICAL_ISR(&_mux);

    if (woken) {
        portYIELD_FROM_ISR();
    }
}

bool SlaveBus_espidf::handleQueuedIsrLocked(::i2c_dev_t* hw, uint32_t ints, uint32_t rx, bool is_read, bool& task_woken)
{
    auto session = _queued_bridge.isrBegin(_queued_generation);
    if (session.status() != detail::SlaveQueueBridgeResult::Accepted) return false;
    bool activity = false;
    ::i2c_slave_stretch_cause_t stretch_cause{};
    const bool has_stretch = (ints & I2C_SLAVE_STRETCH_INT_ENA_M) != 0;
    if (has_stretch) {
        ::i2c_ll_slave_get_stretch_cause(hw, &stretch_cause);
    }
    // A repeated-START read consumes the preceding write tail but starts no
    // new RX segment. Let its ADDRESS_MATCH path drain once without a future
    // write-tail reserve; attempting the generic reserve drain first can leave
    // a stale rx_full hold when the second drain succeeds.
    const bool address_read_snapshot = has_stretch && is_read && stretch_cause == I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH;

    enum class Drain { Done, Held, Failed };
    auto drain_rx = [&](uint32_t count, bool reserve_tail) __attribute__((always_inline))
    {
        if (count == 0) return Drain::Done;
        const size_t reserve_bytes    = reserve_tail ? LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ : 0;
        const uint32_t reserve_events = reserve_tail ? 1u : 0u;
        auto prepared                 = _queued_bridge.prepareRx(session, count, reserve_bytes, reserve_events);
        if (prepared.status == detail::SlaveQueueBridgeResult::NoSpace) {
            enterRxHoldFromIsrLocked(reserve_tail);
            return Drain::Held;
        }
        if (prepared.status != detail::SlaveQueueBridgeResult::Accepted) return Drain::Failed;
        if (prepared.first.size != 0) {
            ::i2c_ll_read_rxfifo(hw, prepared.first.data, static_cast<uint8_t>(prepared.first.size));
        }
        if (prepared.second.size != 0) {
            ::i2c_ll_read_rxfifo(hw, prepared.second.data, static_cast<uint8_t>(prepared.second.size));
        }
        if (_queued_bridge.commitRx(session) != detail::SlaveQueueBridgeResult::Accepted) return Drain::Failed;
        activity = true;
        return Drain::Done;
    };
    auto admit_write = [&]() __attribute__((always_inline))
    {
        const auto accepted = _queued_bridge.rxCanAccept(session, LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_, 1);
        if (accepted == detail::SlaveQueueBridgeResult::NoSpace) {
            enterRxHoldFromIsrLocked(true);
            return false;
        }
        return accepted == detail::SlaveQueueBridgeResult::Accepted;
    };
    auto load_tx = [&](bool address_read, bool record_occupancy) __attribute__((always_inline))
    {
        uint32_t free = 0;
        ::i2c_ll_get_txfifo_len(hw, &free);
        if (record_occupancy) {
            const uint32_t occupancy =
                free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
            if (_queued_bridge.observeFifo(session, occupancy) != detail::SlaveQueueBridgeResult::Accepted) {
                if (address_read) enterTxHoldFromIsrLocked(task_woken, true);
                return false;
            }
            activity = true;
        }
        if (free == 0) return true;
        uint8_t local[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
        const bool allow_fill = _config.tx_underrun.mode == i2c::TxUnderrun::Fill;
        auto prepared = _queued_bridge.prepareTx(session, local, std::min<size_t>(free, sizeof(local)), allow_fill);
        if (prepared.status != detail::SlaveQueueBridgeResult::Accepted) {
            // A preceding STOP may still have the bridge paused until the
            // worker resolves its TX provenance boundary. Address match is
            // already stretching, so retain that hold for every transient
            // prepare failure and let the worker resume it. A watermark miss
            // is different: TX_EMPTY will establish the physical hold if the
            // FIFO really drains.
            if (address_read) {
                enterTxHoldFromIsrLocked(task_woken, true);
            }
            return false;
        }
        ::i2c_ll_write_txfifo(hw, local, static_cast<uint32_t>(prepared.count));
        if (_queued_bridge.commitTxLoaded(session) != detail::SlaveQueueBridgeResult::Accepted) return false;
        _queued_tx_boundary_required = true;
        activity                     = true;
        return true;
    };

    const bool rx_full = has_stretch && stretch_cause == I2C_SLAVE_STRETCH_CAUSE_RX_FULL;
    if ((ints & I2C_RXFIFO_WM_INT_ENA_M) && rx && !address_read_snapshot && !rx_full) {
        if (drain_rx(rx, true) == Drain::Done) rx = 0;
    }

#if LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_
    if ((ints & I2C_TXFIFO_WM_INT_ENA_M) && !address_read_snapshot) {
        if (!is_read || !load_tx(false, true)) ::i2c_ll_disable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
    }
#endif

    if (ints & I2C_TRANS_COMPLETE_INT_ENA_M) {
        if (rx) {
            if (drain_rx(rx, false) != Drain::Done) {
                uint8_t scratch[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
                uint32_t remaining = rx;
                while (remaining != 0) {
                    const uint32_t count = std::min<uint32_t>(remaining, sizeof(scratch));
                    ::i2c_ll_read_rxfifo(hw, scratch, count);
                    remaining -= count;
                }
                __atomic_fetch_add(&_queued_dropped_rx, rx, __ATOMIC_RELAXED);
                __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                ::i2c_ll_set_slave_addr(hw, 0x3FFu, true);
                ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
                ::i2c_ll_update(hw);
            }
            rx = 0;
        }
        // Publish only when bytes have actually been loaded into the TX FIFO
        // since the previous TX boundary. A write STOP still resets the idle
        // FIFO below, but must not republish the preceding read's boundary
        // while that boundary is waiting for the worker. Transaction direction
        // is not sufficient evidence: the hardware register may already
        // describe the next address, and short reads do not always deliver a
        // separate address-match interrupt before their STOP.
        if (_queued_tx_boundary_required) {
            uint32_t free = 0;
            ::i2c_ll_get_txfifo_len(hw, &free);
            const uint32_t occupancy =
                free >= LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ ? 0 : LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ - free;
            if (_queued_bridge.stopBoundary(session, occupancy) != detail::SlaveQueueBridgeResult::Accepted) {
                __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
            } else {
                activity = true;
            }
        }
        _queued_tx_boundary_required = false;
        ::i2c_ll_disable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
        ::i2c_ll_txfifo_rst(hw);
        const uint32_t masked = clearHoldLocked();
        if (masked != 0 && __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0) {
            if (!rx_full) ::i2c_ll_slave_clear_stretch(hw);
            enableMaskedInterrupts(masked);
        }
    }

    if (has_stretch) {
        if (stretch_cause == I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH) {
            const bool rx_ready = rx == 0 || drain_rx(rx, !is_read) == Drain::Done;
            if (rx_ready) rx = 0;
            if (!rx_ready) {
                // The address-match stretch is the physical hold. The worker
                // releases it after the previous segment's tail is staged.
            } else if (is_read) {
                if (load_tx(true, (ints & I2C_TXFIFO_WM_INT_ENA_M) != 0)) {
                    ::i2c_ll_slave_clear_stretch(hw);
#if LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_
                    ::i2c_ll_enable_intr_mask(hw, I2C_TXFIFO_WM_INT_ENA_M);
#endif
                }
            } else if (admit_write()) {
                ::i2c_ll_slave_clear_stretch(hw);
            }
        } else if (stretch_cause == I2C_SLAVE_STRETCH_CAUSE_TX_EMPTY) {
            if ((ints & I2C_TRANS_COMPLETE_INT_ENA_M) != 0) {
                // STOP already closed this transaction and reset the TX FIFO in
                // the same ISR snapshot; the latched TX_EMPTY stretch belongs
                // to the finished transaction, so release SCL without entering
                // a stale TX hold (unless STOP itself broke the bridge).
                if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0) {
                    ::i2c_ll_slave_clear_stretch(hw);
                }
            } else {
                if (_queued_bridge.txEmptyBoundary(session, 0) == detail::SlaveQueueBridgeResult::Accepted) {
                    _queued_tx_boundary_required = false;
                    activity                     = true;
                }
                enterTxHoldFromIsrLocked(task_woken, false);
            }
        } else if (rx_full) {
            const auto result = __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) ? Drain::Failed : drain_rx(rx, true);
            if (result == Drain::Done) {
                ::i2c_ll_slave_clear_stretch(hw);
            } else if (result == Drain::Failed) {
                __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                ::i2c_ll_slave_clear_stretch(hw);
                ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
                activity = true;
            }
        } else {
            ::i2c_ll_slave_clear_stretch(hw);
        }
    }
    if (activity) notifyTaskFromISR(task_woken);
    return activity;
}

}  // namespace lhal::v2::i2c

#endif
