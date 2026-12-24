// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_INL

#include "lhal/v2/variants/frameworks/espidf/hal/i2c/slave.hpp"
#include "lhal/v2/hal/i2c/slave_accessor.hpp"

// LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS: mirrors the same gate in slave.hpp so this .inl
// compiles unmodified under the native host regression harness.
#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)) && \
    (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)

#include <algorithm>
#include <esp_err.h>
#include <soc/soc_caps.h>
#include <string.h>
#if __has_include(<esp_memory_utils.h>)
#include <esp_memory_utils.h>
#define LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_ 1
#elif __has_include(<soc/soc_memory_layout.h>)
#include <soc/soc_memory_layout.h>
#define LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_ 1
#else
#define LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_ 0
#endif

#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"
#include <freertos/task.h>

#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_GPIO_MARKERS
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_GPIO_MARKERS 0
#endif
#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_TX_FILL_MARKER_PIN
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_TX_FILL_MARKER_PIN 6
#endif
#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_RX_DRAIN_MARKER_PIN
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_RX_DRAIN_MARKER_PIN 7
#endif
#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_STRETCH_MARKER_PIN
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_STRETCH_MARKER_PIN 13
#endif
#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_TX_WATERMARK
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_TX_WATERMARK 0
#endif
#ifndef LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_CONTROLLER_CLOCK
#define LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_CONTROLLER_CLOCK 0
#endif

#include <driver/gpio.h>
// The occupancy probe needs i2c_master_get_bus_handle itself, not just
// the gen5 header (absent on ESP-IDF 5.3.x -- see espidf_version.hpp),
// and it may only be referenced when the gen5 master backend is the
// selected one: in the legacy opt-in configuration no TU may pull the
// new driver into the link (its presence alone trips the legacy
// driver's startup conflict check). There the HAL-internal master port
// ledger in detail/port_ledger.hpp is the only occupancy source.
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_HAS_GEN5_MASTER_PROBE_ \
    (LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_ && LHAL_ESPIDF_I2C_HAS_MASTER_GEN5)
#if LHAL_DETAIL_ESPIDF_I2C_SLAVE_HAS_GEN5_MASTER_PROBE_
#include <driver/i2c_master.h>
#endif
#include <esp_rom_gpio.h>
#include <hal/i2c_ll.h>
#if LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ == 2
#include <hal/i2c_periph.h>
#else
#include <soc/i2c_periph.h>
#endif
#if __has_include(<esp_private/periph_ctrl.h>)
#include <esp_private/periph_ctrl.h>
#else
#include <driver/periph_ctrl.h>
#endif

#if LHAL_DEBUG_ESPIDF_I2C_SLAVE_GPIO_MARKERS
// Non-perturbing GPIO markers for logic-analyzer correlation (IRAM-safe gpio_ll).
// Off by default; build the slave with -DLHAL_DEBUG_ESPIDF_I2C_SLAVE_GPIO_MARKERS=1 and wire the
// pins to the analyzer alongside SCL/SDA to see, for each 32-byte pause, WHO is
// pausing the bus:
//   TXFILL  (pin 6)  HIGH while the slave loads the TX FIFO  -> a read-side gap that
//                    lines up with this pulse is the slave refilling (TX_EMPTY).
//   RXDRAIN (pin 7)  HIGH while the slave reads the RX FIFO   -> a write-side gap on
//                    this pulse is the slave draining; a gap with NO pulse is the
//                    master pausing (its own HW FIFO refill), not the slave.
//   STRETCH (pin 13) HIGH while the stretch-cause ISR services a hold/refill.
#include <hal/gpio_ll.h>
#define LHAL_DETAIL_I2C_SLAVE_MARK_HIGH_(pin) ::gpio_ll_set_level(&GPIO, (::gpio_num_t)(pin), 1)
#define LHAL_DETAIL_I2C_SLAVE_MARK_LOW_(pin)  ::gpio_ll_set_level(&GPIO, (::gpio_num_t)(pin), 0)
#else
#define LHAL_DETAIL_I2C_SLAVE_MARK_HIGH_(pin) ((void)0)
#define LHAL_DETAIL_I2C_SLAVE_MARK_LOW_(pin)  ((void)0)
#endif

// The proactive TX water-mark top-up (refills the TX FIFO at FIFO/2 before it empties,
// smoothing the read-side 32-byte pause that the reactive TX_EMPTY stretch otherwise
// causes) can be turned off for A/B diagnosis with -DLHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_TX_WATERMARK=1.
// Default = on. With it off the TX FIFO is only refilled reactively on TX_EMPTY.
#if LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_TX_WATERMARK
#define LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_ 0
#else
#define LHAL_DETAIL_I2C_SLAVE_TX_WATERMARK_ 1
#endif

namespace lhal::v2::i2c {

namespace {
namespace impl_espidf_slave {

::TickType_t ticks(uint32_t timeout_ms)
{
    // Round UP: a nonzero timeout must never quantize to 0 ticks. At the IDF
    // default 100 Hz tick a round-down turns ticks(4) into 0, so every
    // "block up to 4 ms" wait (waitForActivity) returns immediately and the
    // consumer loops degrade to a busy spin -- IDLE0 starves and the task
    // watchdog sprays register dumps every period while serving stays
    // functionally correct, as confirmed by hardware-in-the-loop testing.
    return ::lhal::v2::detail::timeoutMsToTicksRoundUp(timeout_ms);
}

// Resolves SlaveBusConfig::controller (a claimed hardware controller index,
// or -1 for "backend default -- ledger-external, self-responsibility") to a
// validated port number. -1 becomes port 0, the pre-claim hardcoded default.
// Any other negative value, an out-of-range index, or an LP_I2C index is
// rejected: clock-stretch / ISR slave mode drives only a plain HP instance.
// ESP-IDF numbers LP_I2C ports after all HP ports (SOC_HP_I2C_NUM is the
// HP-only count on a chip that splits the two; SOC_I2C_NUM is the sole port
// count on a chip that does not), so rejecting everything from
// SOC_HP_I2C_NUM upward (falling back to SOC_I2C_NUM when the chip has no
// HP/LP split) excludes the LP range on every chip shape.
[[maybe_unused]] ::lhal::v2::result_t<int8_t> resolveSlaveControllerPort(int8_t controller)
{
    if (controller == -1) {
        return int8_t{0};
    }
    if (controller < 0) {
        // Only -1 is the documented default-port sentinel; any other
        // negative value is a corrupted / miscomputed index, not a request.
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
#if defined(SOC_HP_I2C_NUM)
    constexpr int8_t kPortLimit = static_cast<int8_t>(SOC_HP_I2C_NUM);
#elif defined(SOC_I2C_NUM)
    constexpr int8_t kPortLimit = static_cast<int8_t>(SOC_I2C_NUM);
#else
    constexpr int8_t kPortLimit = 1;
#endif
    if (controller >= kPortLimit) {
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    return controller;
}

[[maybe_unused]] ::lhal::v2::result_t<void> acquireSlavePort(int8_t port)
{
    namespace port_ledger = ::lhal::v2::i2c::detail_espidf_i2c_slave;
    if (!port_ledger::tryClaimPort(port)) {
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::BUSY);
    }
#if LHAL_DETAIL_ESPIDF_I2C_SLAVE_HAS_GEN5_MASTER_PROBE_
    ::i2c_master_bus_handle_t existing = nullptr;
    if (::i2c_master_get_bus_handle(static_cast<::i2c_port_t>(port), &existing) == ESP_OK && existing != nullptr) {
        port_ledger::releasePort(port);
        return lhal::v2::make_unexpected(::lhal::v2::error::error_t::BUSY);
    }
#endif
    return {};
}

[[maybe_unused]] bool waitAndTakeStoppedTask(::portMUX_TYPE* mux, ::TaskHandle_t& task_slot, bool& task_running,
                                             uint32_t& notify_inflight, ::TaskHandle_t& out_task)
{
    // pdMS_TO_TICKS(1) truncates to 0 at the default 100 Hz tick rate, where
    // vTaskDelay(0) only yields. Delay a whole tick and bound the wait by
    // elapsed ticks. The budget itself truncates to 0 below 10 Hz, so floor it
    // at one tick to keep the wait non-empty at any configTICK_RATE_HZ. The
    // outer iteration cap is a defensive backstop, independent of tick
    // advancement: for any configTICK_RATE_HZ <= 1000 the tick budget is
    // <= 100, so on real hardware the elapsed-tick check fires at or before
    // the cap (above 1000 Hz the cap fires first and merely shortens the
    // wait); its real job is to guard a host that never advances
    // xTaskGetTickCount() (no scheduler), where the tick check alone would
    // spin forever instead of returning the bounded false.
    const ::TickType_t start     = ::xTaskGetTickCount();
    const ::TickType_t raw_ticks = pdMS_TO_TICKS(100);
    const ::TickType_t budget    = (raw_ticks != 0) ? raw_ticks : 1;
    auto try_take                = [&]() {
        bool taken = false;
        portENTER_CRITICAL_SAFE(mux);
        if (task_slot == nullptr) {
            out_task = nullptr;
            taken    = true;
        } else if (!task_running && (notify_inflight == 0)) {
            // Confirm exit, confirm zero in-flight notifications, and detach
            // the handle atomically under the same critical section so a
            // concurrent stopper cannot borrow the handle between check and
            // delete.
            out_task  = task_slot;
            task_slot = nullptr;
            taken     = true;
        }
        portEXIT_CRITICAL_SAFE(mux);
        return taken;
    };
    for (uint32_t i = 0; i < 100; ++i) {
        if (try_take()) {
            return true;
        }
        if ((::xTaskGetTickCount() - start) >= budget) {
            return false;
        }
        ::vTaskDelay(1);
    }
    return try_take();
}

#if LHAL_ESPIDF_I2C_SLAVE_LL_BE
// Interrupt bit names differ by chip generation (classic ESP32: FULL/EMPTY,
// every other slave-capable SoC: WM). Both mean "RX FIFO at/above threshold" /
// "TX FIFO below threshold"; probe for the WM name and fall back to the
// classic one, mirroring ESP32_I2C_slave_example's INT_RX_WM/INT_TX_WM.
#if defined(I2C_RXFIFO_WM_INT_ENA_M)
constexpr uint32_t kBeRxWmIntr = I2C_RXFIFO_WM_INT_ENA_M;
constexpr uint32_t kBeTxWmIntr = I2C_TXFIFO_WM_INT_ENA_M;
#else
constexpr uint32_t kBeRxWmIntr = I2C_RXFIFO_FULL_INT_ENA_M;
constexpr uint32_t kBeTxWmIntr = I2C_TXFIFO_EMPTY_INT_ENA_M;
#endif
#endif  // LHAL_ESPIDF_I2C_SLAVE_LL_BE

}  // namespace impl_espidf_slave
}  // namespace

bool SlaveBus_espidf::stopResponderTask(bool wait_forever)
{
    ::TaskHandle_t to_delete = nullptr;
    for (;;) {
        ::TaskHandle_t task = nullptr;
        portENTER_CRITICAL_SAFE(&_mux);
        task = _task;
        if (task != nullptr) {
            _task_stop = true;
            ++_task_notify_inflight;
        }
        portEXIT_CRITICAL_SAFE(&_mux);
        if (task == nullptr) {
            return true;
        }

        // Wake the responder so it observes _task_stop. Holding
        // _task_notify_inflight across xTaskNotifyGive() keeps `task` alive
        // even if another path concurrently enters stopResponderTask().
        ::xTaskNotifyGive(task);
        portENTER_CRITICAL_SAFE(&_mux);
        --_task_notify_inflight;
        portEXIT_CRITICAL_SAFE(&_mux);
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
        if (!_test_stall_task_stop) {
            lhal_hostharness::runCreatedTaskOnNextDelay();
        }
#endif

        if (impl_espidf_slave::waitAndTakeStoppedTask(&_mux, _task, _task_running, _task_notify_inflight, to_delete)) {
            break;
        }
        if (!wait_forever) {
            // Never vTaskDelete() a task that has not confirmed exit: it may
            // still hold _mux or touch bus/accessor state. Keep _task intact
            // so a later teardown retry can reclaim it once it parks.
            return false;
        }
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
        // The single-threaded host harness has no scheduler to unblock a
        // deliberately stalled fake task; avoid hanging the test process.
        return false;
#endif
    }

    if (to_delete != nullptr) {
        ::vTaskDelete(to_delete);
    }
    return true;
}

void SlaveBus_espidf::detachQueuedEndpoints()
{
    // Fence new processQueuedWorker() borrows before clearing caller-owned
    // pointers, then wait unconditionally for any in-flight pass to exit
    // (required for caller pointer lifetime, independent of the 100 ms stop
    // budget). processQueuedWorker() invokes no user callbacks and never
    // blocks, so an in-flight pass completes as soon as the responder runs.
    portENTER_CRITICAL_SAFE(&_mux);
    _queued_active = false;
#if LHAL_ESPIDF_I2C_SLAVE_LL_BE
    _queued_be_reload_pending = false;
    _queued_closing           = false;
#endif
    portEXIT_CRITICAL_SAFE(&_mux);

    for (;;) {
        portENTER_CRITICAL_SAFE(&_mux);
        const bool idle = (_queued_worker_inflight == 0);
        if (idle) {
            _queued_accessor   = nullptr;
            _queued_context    = nullptr;
            _queued_generation = 0;
        }
        portEXIT_CRITICAL_SAFE(&_mux);
        if (idle) {
            break;
        }
        ::vTaskDelay(1);
    }
}

result_t<void> SlaveBus_espidf::stopQueuedProducerAndQuiesce(uint32_t generation)
{
    // The wire and interrupt producers must already be fenced and the bridge
    // must already be Closing.  Stop the only remaining producer before any
    // caller-owned Accessor/Context pointer can be detached.
    const bool stopped = stopResponderTask();

    // A stopped (or unconfirmed) producer task is not recreated until
    // teardown/init. Keep this backend fenced even if the bridge itself is
    // reset after detachment.
    __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
    markAccessBroken();

    if (!stopped) {
        // The producer task could not be confirmed stopped; do not abandon or
        // recover the bridge while it may still be active inside
        // processQueuedWorker().
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }

    bool quiesced = _queued_bridge.workerForceQuiesce(generation);
    if (!quiesced) {
        // The producer is known stopped, so abandonment is also a safe final
        // cleanup if the ordinary force-close invariant was unexpectedly lost.
        quiesced = _queued_bridge.workerAbandonAfterProducerStopped(generation);
    }
    if (!quiesced) {
        // Interrupts/wire were fenced by the caller and the producer task is
        // now gone. Recover independently of a corrupted state/generation so
        // teardown/re-init can never inherit a permanently Closing bridge.
        _queued_bridge.workerRecoverAfterAllProducersStopped();
    }
    return {};
}

#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
void SlaveBus_espidf::testHoldQueuedWorkerSession()
{
    if (_test_held_queued_worker != nullptr) return;
    auto worker = _queued_bridge.workerBeginSession(_queued_generation);
    if (worker.status() == detail::SlaveQueueBridgeResult::Accepted) {
        _test_held_queued_worker = new QueuedBridge::WorkerSession(static_cast<QueuedBridge::WorkerSession&&>(worker));
    }
}

void SlaveBus_espidf::testFailNextQueuedBeginWithHeldWorker()
{
    _test_fail_next_queued_begin = true;
}

void SlaveBus_espidf::testFailNextQueuedRxCommit()
{
    _test_fail_next_queued_rx_commit = true;
}

void SlaveBus_espidf::testRunWorkerDuringQueuedEnd()
{
#if LHAL_ESPIDF_I2C_SLAVE_LL_BE
    portENTER_CRITICAL_SAFE(&_mux);
    _queued_be_reload_pending          = true;
    _test_run_worker_during_queued_end = true;
    portEXIT_CRITICAL_SAFE(&_mux);
#endif
}

void SlaveBus_espidf::testReleaseHeldQueuedWorkerSession()
{
    delete _test_held_queued_worker;
    _test_held_queued_worker = nullptr;
}

void SlaveBus_espidf::testStallResponderTaskStop(bool stall)
{
    _test_stall_task_stop = stall;
}

bool SlaveBus_espidf::testQueuedEndpointsDetached() const
{
    return _queued_accessor == nullptr && _queued_context == nullptr;
}

bool SlaveBus_espidf::testQueuedProducerTaskPresent() const
{
    return _task != nullptr;
}
#endif

// ---------------------------------------------------------------------------
// ISR register-map fast-path engine, shared by the LL and BE flavors (see the
// header's shared-engine block comment). Touches only _hw/_isr_binding and
// i2c_ll FIFO primitives -- no flavor-specific state.
// ---------------------------------------------------------------------------

result_t<void> SlaveBus_espidf::bindIsrRegMap(bus::IAccessor* owner, IsrRegMapBinding* binding)
{
    if (binding == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR && LHAL_DETAIL_I2C_SLAVE_HAS_INTERNAL_PTR_CHECK_
    // The IRAM ISR reads the binding and the register file directly, so
    // both must live in internal RAM while that configuration is on: a
    // PSRAM-backed accessor or register array would fault the moment the
    // ISR runs during a flash-cache-disabled window. Reject here, once,
    // mirroring the byte-queue bridge check, instead of crashing there.
    if (!::esp_ptr_internal(binding)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (binding->reg_file.data != nullptr && binding->reg_file.size != 0 &&
        !(::esp_ptr_internal(binding->reg_file.data) &&
          ::esp_ptr_internal(binding->reg_file.data + binding->reg_file.size - 1))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
#endif
    portENTER_CRITICAL_SAFE(&_mux);
    // Single-slot ownership: a byte-queue Access and a FOREIGN binding both
    // refuse; re-binding the SAME struct is the hook-swap path and is allowed.
    if (_queued_active || (_isr_binding != nullptr && _isr_binding != binding)) {
        portEXIT_CRITICAL_SAFE(&_mux);
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Per-transaction wire state resets on every (re)bind; `pointer` itself is
    // NOT touched here -- the caller's initial/persisted value is respected.
    binding->pointer_received = false;
    binding->write_offset     = 0;
    binding->tx_offset        = 0;
    _isr_binding              = binding;
    _isr_binding_owner        = owner;
    // No FIFO priming here: bind runs only inside startListening, before the
    // comparator arms -- begin(Reg Map)OperationBackend owns the TX priming
    // policy (BE prefills there; LL composes under the read's ADDRESS_MATCH
    // stretch). Priming at bind time was the standalone-bind hazard: a
    // re-bind's prime could clobber an in-flight read's FIFO. That path no
    // longer exists.
    portEXIT_CRITICAL_SAFE(&_mux);
    return {};
}

void SlaveBus_espidf::unbindIsrRegMap(IsrRegMapBinding* binding)
{
    portENTER_CRITICAL_SAFE(&_mux);
    // Ownership check: only clear the slot if `binding` is the one bound -- an
    // unbind of a never-bound or already-released struct must not rip out a
    // live binding.
    if (_isr_binding == binding) {
        _isr_binding       = nullptr;
        _isr_binding_owner = nullptr;
    }
    portEXIT_CRITICAL_SAFE(&_mux);
}

// Drain RX-FIFO bytes directly into the bound register map: the first byte of
// each transaction sets _isr_binding->pointer and immediately recomposes the
// TX FIFO (pre-write compose), subsequent bytes store via regMapWriteByte
// (auto-increment, firing onWrite) WITHOUT recomposing. No back-pressure and
// no intermediate ring involvement -- see the header contract. Must run with
// _mux held, and only while _isr_binding != nullptr.
void SlaveBus_espidf::drainRxRegMapLocked(uint32_t count)
{
    IsrRegMapBinding* binding = _isr_binding;
    uint8_t buf[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
    while (count) {
        uint8_t c =
            (count > LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_) ? LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ : static_cast<uint8_t>(count);
        ::i2c_ll_read_rxfifo(_hw, buf, c);
        for (uint8_t i = 0; i < c; ++i) {
            if (!binding->pointer_received) {
                binding->pointer_received = true;
                // Relaxed atomic store: a task may read this byte through
                // SlaveRegMapAccessor::pointer() while this ISR owns the
                // binding. Relaxed is enough -- the reader is promised
                // freshness-only-best-effort, not ordering against reg_file.
                __atomic_store_n(&binding->pointer, buf[i], __ATOMIC_RELAXED);
                // Pre-write compose (the RegMap user contract): the reply is
                // rebuilt the moment the pointer arrives, BEFORE any data byte
                // of the same transaction is applied. Data bytes below only
                // update the backing store and never recompose the TX FIFO, so
                // a repeated-START read observes pre-write register values.
                rebuildTxRegMapLocked();
            } else {
                regMapWriteByte(binding->reg_file, static_cast<uint8_t>(binding->pointer + binding->write_offset),
                                buf[i], binding->on_write, binding->on_write_ctx);
                ++binding->write_offset;
            }
        }
        count -= c;
    }
}

// Fill the TX FIFO's free space from the bound register map starting at
// _isr_binding->pointer + tx_offset (auto-increment, 8-bit wrap via
// regMapReadByte). Unlike the streaming refill there is no underrun case --
// the reply IS the register map, so there is always a next byte. Must run
// with _mux held, and only while _isr_binding != nullptr.
void SlaveBus_espidf::fillTxRegMapLocked()
{
    IsrRegMapBinding* binding = _isr_binding;
    uint32_t space            = 0;
    ::i2c_ll_get_txfifo_len(_hw, &space);
    if (space == 0) {
        return;
    }
    if (space > LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_) {
        space = LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_;
    }
    uint8_t buf[LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_];
    for (uint32_t i = 0; i < space; ++i) {
        buf[i] = regMapReadByte(binding->reg_file, static_cast<uint8_t>(binding->pointer + binding->tx_offset + i),
                                binding->on_read, binding->on_read_ctx);
    }
    ::i2c_ll_write_txfifo(_hw, buf, static_cast<uint8_t>(space));
    binding->tx_offset += space;
}

// Discard whatever the TX FIFO holds and refill it from the register map at
// the current pointer (offset 0). A no-op before init() (_hw == nullptr).
// Must run with _mux held, and only while _isr_binding != nullptr.
void SlaveBus_espidf::rebuildTxRegMapLocked()
{
    if (_hw == nullptr || _isr_binding == nullptr) {
        return;
    }
    ::i2c_ll_txfifo_rst(_hw);
    _isr_binding->tx_offset = 0;
    fillTxRegMapLocked();
}

result_t<void> SlaveBus_espidf::resetForInitialization(void)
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

// ===========================================================================
// HW-facing layer -- one file per flavor
//
// The #if/#elif below IS the flavor selection for the bodies, kept in one place
// so the two remain mutually exclusive by construction and neither file can be
// reached without it (the probes that decide the two macros, and the guards that
// assert one of them was chosen, stay together in slave.hpp). The bodies reopen
// namespace lhal::v2::i2c themselves, so these includes sit at namespace
// scope 0 and each body reads as an ordinary source file.
// ===========================================================================
}  // namespace lhal::v2::i2c

#if LHAL_ESPIDF_I2C_SLAVE_LL
#include "slave_ll.inl"
#elif LHAL_ESPIDF_I2C_SLAVE_LL_BE
#include "slave_ll_be.inl"
#endif

namespace lhal::v2::i2c {

// ---------------------------------------------------------------------------
// Teardown and regmap end are the same sequence on both flavors. Only the
// flavor-owned state differs: the stretch release and hold bookkeeping exist on
// the LL flavor, the reload / closing flags on the BE flavor.
// ---------------------------------------------------------------------------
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
#if LHAL_ESPIDF_I2C_SLAVE_LL
    _hold_kind                   = HoldKind::none;
    _tx_hold_started             = 0;
    _masked_intrs                = 0;
    _baseline_intrs              = 0;
    _rx_hold_reserve_tail        = false;
    _queued_tx_boundary_required = false;
#else
    _queued_be_reload_pending = false;
    _queued_closing           = false;
#endif
    _task_notify_inflight   = 0;
    _queued_worker_inflight = 0;
    _task_stop              = false;
    _task_running           = false;
    _queued_active          = false;
    _queued_accessor        = nullptr;
    _queued_context         = nullptr;
    _queued_generation      = 0;
    __atomic_store_n(&_queued_broken, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&_queued_dropped_rx, 0, __ATOMIC_RELAXED);
    // The accessor owns the binding storage and keeps it alive while bound.
    // Keep the binding/owner pair across close/init so the same accessor
    // remains usable; only its unbind path releases the slot.
    portEXIT_CRITICAL_SAFE(&_mux);
    return bus::CloseOutcome::success();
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
#if LHAL_ESPIDF_I2C_SLAVE_LL
        ::i2c_ll_slave_clear_stretch(_hw);
#endif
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

// ---------------------------------------------------------------------------
// Shared end-path quiesce protocol (LL/BE x regmap/byte-queue -- see the
// header declarations). One implementation on purpose: a fix to the timeout
// poll granularity or the clock-kill selection must not have to be applied
// four times.
// ---------------------------------------------------------------------------

bool SlaveBus_espidf::waitBusIdleWithinBudget(const bus::OperationRuntime& close_budget)
{
    while (::i2c_ll_is_bus_busy(_hw)) {
        if (bus::remainingTimeout(close_budget, service::sharedNowUs()) == 0) {
            return true;
        }
        ::vTaskDelay(1);
    }
    return false;
}

void SlaveBus_espidf::killControllerClockAndFenceLocked()
{
#if defined(SOC_PERIPH_CLK_CTRL_SHARED) && SOC_PERIPH_CLK_CTRL_SHARED
    PERIPH_RCC_ATOMIC()
    {
        i2c_ll_enable_controller_clock(_hw, false);
    }
#else
    i2c_ll_enable_controller_clock(_hw, false);
#endif
    __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
    markAccessBroken();
}

// ---------------------------------------------------------------------------
// Shared init steps. Both flavors bring the peripheral up with the SAME
// register sequence, so it lives here once. Only four things genuinely differ,
// and each is stated at the flavor's own call site instead of being buried in a
// second copy of the sequence:
//   * the RX water mark (rx_full_thr) -- LL holds the master under a stretch and
//     can wait for FIFO/2, BE has no hold and must see a write's leading byte
//     immediately,
//   * the SCL-stretch enable block, LL only: the primitive is a no-op on a SoC
//     that reports no stretch cause, and that absence is what selects BE,
//   * the interrupt baseline armed after esp_intr_alloc,
//   * the fields each flavor resets under _mux before the responder task starts.
// ---------------------------------------------------------------------------

// Start the responder task. False (with _task_running cleared) when FreeRTOS
// refuses; the caller turns that into OUT_OF_RESOURCE.
bool SlaveBus_espidf::initStartResponderTask()
{
    // Create the latch before the address comparator can be armed. Lazy
    // creation in the first waitForActivity() lost a valid first TX-progress
    // wake when a master started immediately after startListening(), leaving the
    // producer asleep until its timeout and inserting fill at the queue
    // boundary.
    if (_consumer_sem == nullptr) {
        _consumer_sem = ::xSemaphoreCreateBinaryStatic(&_consumer_sem_buf);
        if (_consumer_sem == nullptr) {
            portENTER_CRITICAL_SAFE(&_mux);
            _task_running = false;
            portEXIT_CRITICAL_SAFE(&_mux);
            return false;
        }
    }
    ::TaskHandle_t created = nullptr;
    if (::xTaskCreate(&SlaveBus_espidf::taskThunk, "lhal_i2c_slave", 3072, this, configMAX_PRIORITIES - 1, &created) ==
        pdPASS) {
        portENTER_CRITICAL_SAFE(&_mux);
        _task = created;
        portEXIT_CRITICAL_SAFE(&_mux);
        return true;
    }
    portENTER_CRITICAL_SAFE(&_mux);
    _task         = nullptr;
    _task_running = false;
    portEXIT_CRITICAL_SAFE(&_mux);
    return false;
}

// Claim the resolved controller, enable its clocks, route SDA/SCL through the
// GPIO matrix and program the register set both flavors share. Publishes _hw /
// _port and returns the hw pointer. Leaves the address comparator parked behind
// the 10-bit fence and interrupts disabled -- arming is the caller's step.
::i2c_dev_t* SlaveBus_espidf::initBringUpHardware(const i2c::SlaveBusConfig& cfg, int8_t controller_port,
                                                  uint8_t rx_full_thr)
{
    const ::i2c_port_t port = static_cast<::i2c_port_t>(controller_port);
    ::i2c_dev_t* const hw   = I2C_LL_GET_HW(port);
    _hw                     = hw;
    _port                   = controller_port;

    // periph_module_enable() is deprecated as "not functional" on newer SoCs
    // (C61/C5/P4 and others) after the RCC refactor. Use the same RCC API as
    // ESP-IDF's I2C driver (esp_driver_i2c/i2c_common.c) to enable the I2C0 bus
    // clock and reset its registers. This works across IDF 5.5/6.0 and all SoCs.
    // SoCs with independent RCC (c5/c6/c61/h2) can call i2c_ll_* directly;
    // RCC_ATOMIC is unnecessary there. On SoCs with shared RCC
    // (s2/s3/c3/p4), i2c_ll_enable_bus_clock requires
    // __DECLARE_RCC_ATOMIC_ENV and therefore must run inside
    // PERIPH_RCC_ATOMIC().
    // Deliberately omit the `::` qualifier here. In shared-RCC i2c_ll.h these
    // operations are function-like macros expanding to
    // `do {(void)__DECLARE_RCC_ATOMIC_ENV; ...} while(0)`. A qualifier would
    // produce `:: do{...}` and fail with "expected id-expression". The
    // unqualified names resolve to the global functions or macros without a
    // conflicting nearby declaration.
#if defined(SOC_RCC_IS_INDEPENDENT) && SOC_RCC_IS_INDEPENDENT
    i2c_ll_enable_bus_clock(port, true);
    i2c_ll_reset_register(port);
#else
    PERIPH_RCC_ATOMIC()
    {
        i2c_ll_enable_bus_clock(port, true);
        i2c_ll_reset_register(port);
    }
#endif

    // Functional (controller) clock, distinct from the APB bus clock above. C6/H2
    // boot code explicitly gates it off (PCR i2c_sclk_en) and the P4 reset value is
    // disabled, so without this the peripheral is dead on cold boot there; S3-class
    // chips only work because their reset value happens to be enabled. Must come
    // AFTER i2c_ll_reset_register (the reset clears it). On P4 the clock control is
    // shared across peripherals and i2c_ll_set_source_clk is an RCC-atomic
    // function-like macro (same `::`-prefix caveat as the RCC block above).
    // A/B diagnosis knob: -DLHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_CONTROLLER_CLOCK=1 skips this block
    // (the pre-fix behavior) to reproduce the cold-boot failure on C6/H2.
#if LHAL_DEBUG_ESPIDF_I2C_SLAVE_NO_CONTROLLER_CLOCK
    // skipped: cold-boot A/B baseline
#elif defined(SOC_PERIPH_CLK_CTRL_SHARED) && SOC_PERIPH_CLK_CTRL_SHARED
    PERIPH_RCC_ATOMIC()
    {
        i2c_ll_enable_controller_clock(hw, true);
        i2c_ll_set_source_clk(hw, I2C_CLK_SRC_DEFAULT);
    }
#else
    i2c_ll_enable_controller_clock(hw, true);
    i2c_ll_set_source_clk(hw, I2C_CLK_SRC_DEFAULT);
#endif

    // Route SDA and SCL to the I2C peripheral by hand, via the GPIO matrix,
    // WITHOUT the legacy driver/i2c.h i2c_set_pin(): every LHAL build also links
    // the new (driver-ng) I2C master, and any legacy I2C driver call aborts at
    // runtime ("CONFLICT! driver_ng is not allowed to be used with this old
    // driver"). Manual muxing also keeps both lines open-drain in/out so the slave
    // can pull SCL low to clock-stretch -- i2c_set_pin(I2C_MODE_SLAVE) would leave
    // SCL input-only and defeat the stretch (the original reason this path existed).
    const ::gpio_num_t pins[2] = {static_cast<::gpio_num_t>(cfg.pin_sda), static_cast<::gpio_num_t>(cfg.pin_scl)};
    const uint32_t out_sig[2]  = {i2c_periph_signal[port].sda_out_sig, i2c_periph_signal[port].scl_out_sig};
    const uint32_t in_sig[2]   = {i2c_periph_signal[port].sda_in_sig, i2c_periph_signal[port].scl_in_sig};
    for (int i = 0; i < 2; ++i) {
        // Route the pad itself to the GPIO matrix (IO_MUX MCU_SEL): none of the
        // calls below touch it, so a pin whose reset function is not GPIO (e.g.
        // plain ESP32 GPIO1/3 = UART) would never reach the matrix without this.
        ::esp_rom_gpio_pad_select_gpio(pins[i]);
        (void)::gpio_set_level(pins[i], 1);
        (void)::gpio_set_direction(pins[i], GPIO_MODE_INPUT_OUTPUT_OD);
        (void)::gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
        ::esp_rom_gpio_connect_out_signal(pins[i], out_sig[i], false, false);
        ::esp_rom_gpio_connect_in_signal(pins[i], in_sig[i], false);
    }

    // LL register init. Prefer the portable i2c_ll_* helpers so this compiles on
    // every stretch-cause SoC; only the few fields without a helper are poked
    // directly, and those (sda/scl_force_out, fifo_prt_en, fifo_addr_cfg_en) share
    // the same struct field name across all of them, so the pokes stay portable.
    ::i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
    ::i2c_ll_clear_intr_mask(hw, I2C_LL_INTR_MASK);
    ::i2c_ll_txfifo_rst(hw);
    ::i2c_ll_rxfifo_rst(hw);

    // Slave output config. Open-drain force-out is a direct (portable) poke; the
    // ACK level and auto-start use LL helpers. Auto-start is REQUIRED: it starts
    // the TX shifter from the preloaded FIFO on the read's address ACK; without it
    // the first byte slot leaks the slave address byte.
    hw->ctr.sda_force_out = 1;
    hw->ctr.scl_force_out = 1;
    // Direct poke instead of i2c_ll_master_rx_full_ack_level: that helper
    // is missing from most SoCs' LL headers on ESP-IDF 5.3.x (present in
    // 5.2/5.4), while the register field exists everywhere except the
    // classic ESP32, where the helper is a no-op stub in the versions
    // that declare it.
#if !defined(CONFIG_IDF_TARGET_ESP32)
    hw->ctr.rx_full_ack_level = 0;
#endif
#if LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_V54_API_
    ::i2c_ll_slave_enable_auto_start(hw, true);
#else
    ::i2c_ll_slave_tx_auto_start_en(hw, true);
#endif

    // Park the address comparator outside any Access (10-bit fence): wire
    // acceptance is scoped to startListening/stopListening.
    ::i2c_ll_set_slave_addr(hw, 0x3FFu, true);
    // Make the bus timeout effectively never fire so it cannot abort a long clock
    // stretch (the timeout register name is SoC-specific; the helper is portable).
    ::i2c_ll_set_tout(hw, I2C_LL_MAX_TIMEOUT);

    ::i2c_ll_set_sda_timing(hw, 10, 10);
    ::i2c_ll_master_set_filter(hw, 7);  // light noise filter (not load-bearing)
    // RX uses the flavor-specific threshold supplied by the caller: FIFO/2 for
    // LL and one byte for BE. TX uses FIFO/2 for both flavors. The reason for
    // each RX choice belongs at its flavor's call site.
    ::i2c_ll_set_rxfifo_full_thr(hw, rx_full_thr);
    ::i2c_ll_set_txfifo_empty_thr(hw, LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ / 2);

    // Not a field on the classic ESP32 (the only BE target); every other
    // slave-capable SoC resets it to 1 already, so this only makes FIFO
    // pointer control explicit. Guarded by field existence, which is why the
    // condition names the chip rather than the flavor.
#if !defined(CONFIG_IDF_TARGET_ESP32)
    hw->fifo_conf.fifo_prt_en = 1;
#endif
#if LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_V54_API_
    ::i2c_ll_enable_fifo_mode(hw, true);
#else
    ::i2c_ll_slave_set_fifo_mode(hw, true);
#endif
    // REQUIRED: do NOT store the matched address byte in the RX FIFO. With its
    // power-on default the slave address lands in RX and is mistaken for data.
    hw->fifo_conf.fifo_addr_cfg_en = 0;
    return hw;
}

// ---------------------------------------------------------------------------
// Flavor-independent members that used to be duplicated per flavor. Each was
// byte-identical in the LL and BE bodies, so one definition serves both: the
// pin restore touches only the recorded pins, the ISR thunk only forwards to
// the flavor's handleIsr(), and the queued worker is pure bridge/ledger/
// accessor bookkeeping -- its single hardware step is the
// resumeQueuedHardwareFromTask() call at the end, which IS per flavor.
// ---------------------------------------------------------------------------

void SlaveBus_espidf::restorePins()
{
    if (_pin_scl >= 0) {
        (void)::gpio_reset_pin(static_cast<::gpio_num_t>(_pin_scl));
    }
    if (_pin_sda >= 0) {
        (void)::gpio_reset_pin(static_cast<::gpio_num_t>(_pin_sda));
    }
    _pin_scl = -1;
    _pin_sda = -1;
}

void SlaveBus_espidf::isrThunk(void* arg)
{
    static_cast<SlaveBus_espidf*>(arg)->handleIsr();
}

void SlaveBus_espidf::processQueuedWorker()
{
    SlaveAccessor* accessor = nullptr;
    uint32_t generation     = 0;
    bool consumer_activity  = false;
    portENTER_CRITICAL_SAFE(&_mux);
    if (_queued_active && _queued_accessor != nullptr && _queued_context != nullptr) {
        accessor   = _queued_accessor;
        generation = _queued_generation;
        ++_queued_worker_inflight;
    }
    portEXIT_CRITICAL_SAFE(&_mux);
    if (accessor == nullptr) return;
    struct WorkerBorrowGuard {
        SlaveBus_espidf* self;
        ~WorkerBorrowGuard()
        {
            portENTER_CRITICAL_SAFE(&self->_mux);
            --self->_queued_worker_inflight;
            portEXIT_CRITICAL_SAFE(&self->_mux);
        }
    } worker_borrow{this};

    auto worker = _queued_bridge.workerBeginSession(generation);
    if (worker.status() != detail::SlaveQueueBridgeResult::Accepted) return;
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    if (_test_fail_next_queued_begin) {
        _test_fail_next_queued_begin = false;
        _test_held_queued_worker = new QueuedBridge::WorkerSession(static_cast<QueuedBridge::WorkerSession&&>(worker));
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        return;
    }
#endif

    auto publish = [&](slave::SlaveEvent events) {
        accessor->backendEvents().publish(events, accessor->readable(), accessor->writable(), generation);
        consumer_activity = true;
    };
    const uint32_t dropped_rx = __atomic_exchange_n(&_queued_dropped_rx, 0, __ATOMIC_ACQ_REL);
    if (dropped_rx != 0) {
        accessor->backendRecordDroppedBytes(dropped_rx);
        publish(slave::SlaveEvent::Overflow);
    }
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0 || _queued_bridge.broken()) {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        publish(slave::SlaveEvent::BusBroken);
    }
    auto confirm = [&](const detail::SlaveTxTotals& totals, bool confirm_bridge_real) -> bool {
        if (totals.real != 0) {
            if (confirm_bridge_real && _queued_bridge.workerConfirmTxReal(worker, static_cast<uint32_t>(totals.real)) !=
                                           detail::SlaveQueueBridgeResult::Accepted) {
                return false;
            }
            auto popped = accessor->backendTxQueue().popBytes(totals.real);
            if (!popped.has_value()) {
                return false;
            }
            _queued_popped_confirmed += totals.real;
            publish(slave::SlaveEvent::TxSpace);
        }
        if (totals.fill != 0) {
            accessor->backendTxQueue().recordUnderrun(static_cast<uint32_t>(totals.fill));
            publish(slave::SlaveEvent::Underrun);
        }
        return true;
    };

    for (size_t iteration = 0; iteration < kQueuedEventCapacity; ++iteration) {
        detail::SlaveQueueRawEvent event;
        uint8_t rx_bytes[kQueuedRxCapacity];
        const auto peeked = _queued_bridge.workerPeekStep(worker, event, rx_bytes, sizeof(rx_bytes));
        if (peeked == detail::SlaveQueueWorkerStep::Empty) break;
        if (peeked != detail::SlaveQueueWorkerStep::Ready) {
            __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
            publish(slave::SlaveEvent::BusBroken);
            break;
        }

        bool commit   = true;
        bool retry_rx = false;
        bool boundary = false;
        detail::SlaveTxBoundaryResult boundary_result{};
        switch (event.kind) {
            case detail::SlaveQueueRawEventKind::RxPayload: {
                if (accessor->backendRxWritable() < event.count) {
                    retry_rx = true;
                    break;
                }
                auto written = accessor->backendWriteRx({rx_bytes, event.count});
                if (!written.has_value() || *written != event.count) {
                    retry_rx = true;
                    break;
                }
                publish(slave::SlaveEvent::RxAvailable);
                break;
            }
            case detail::SlaveQueueRawEventKind::TxLoadedReal:
                commit = _queued_tx_ledger.load(detail::SlaveTxProvenance::Real, event.count).has_value();
                break;
            case detail::SlaveQueueRawEventKind::TxLoadedFill:
                commit = _queued_tx_ledger.load(detail::SlaveTxProvenance::Fill, event.count).has_value();
                break;
            case detail::SlaveQueueRawEventKind::FifoOccupancy: {
                auto observed = _queued_tx_ledger.observeFifoOccupancy(event.value);
                commit        = observed.has_value() && confirm(*observed, true);
                break;
            }
            case detail::SlaveQueueRawEventKind::StopBoundary:
            case detail::SlaveQueueRawEventKind::TxEmptyBoundary:
            case detail::SlaveQueueRawEventKind::AbortBoundary: {
                consumer_activity   = true;
                const auto evidence = event.kind == detail::SlaveQueueRawEventKind::TxEmptyBoundary
                                          ? detail::SlaveTxBoundaryEvidence::ShifterDrained
                                          : detail::SlaveTxBoundaryEvidence::ShifterAmbiguous;
                auto stopped        = _queued_tx_ledger.confirmBoundaryAndDiscard(event.value, evidence);
                if (stopped.has_value()) {
                    boundary_result = *stopped;
                    boundary        = true;
                } else {
                    commit = false;
                }
                break;
            }
        }
        if (retry_rx) break;
        if (!commit || _queued_bridge.workerCommitStep(worker) != detail::SlaveQueueBridgeResult::Accepted) {
            __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
            publish(slave::SlaveEvent::BusBroken);
            break;
        }
        if (boundary) {
            if (_queued_bridge.workerResolveTxBoundary(worker, static_cast<uint32_t>(boundary_result.confirmed.real),
                                                       static_cast<uint32_t>(boundary_result.unclocked.real)) !=
                    detail::SlaveQueueBridgeResult::Accepted ||
                !confirm(boundary_result.confirmed, false)) {
                __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
                publish(slave::SlaveEvent::BusBroken);
                break;
            }
        }
    }

    if (consumer_activity) {
        notifyConsumerFromTask();
    }
    if (__atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0 &&
        _queued_bridge.workerState() == detail::SlaveQueueBridgeState::Active) {
        const size_t writable = _queued_bridge.workerTxWritable();
        const size_t borrowed = _queued_copied_unique - _queued_popped_confirmed;
        if (writable != 0) {
            auto bytes = accessor->backendTxQueue().peekBytes(borrowed + writable);
            if (bytes.has_value()) {
                const size_t available  = bytes->first.size + bytes->second.size;
                const size_t copy_count = available > borrowed ? std::min(writable, available - borrowed) : 0;
                uint8_t local[kQueuedTxCapacity];
                for (size_t i = 0; i < copy_count; ++i) {
                    const size_t source = borrowed + i;
                    local[i]            = source < bytes->first.size
                                              ? static_cast<const uint8_t*>(bytes->first.data)[source]
                                              : static_cast<const uint8_t*>(bytes->second.data)[source - bytes->first.size];
                }
                if (copy_count != 0 && _queued_bridge.workerStageTx(worker, local, copy_count) ==
                                           detail::SlaveQueueBridgeResult::Accepted) {
                    _queued_copied_unique += copy_count;
                }
            }
        }
    }
    if (_queued_bridge.broken()) {
        __atomic_store_n(&_queued_broken, 1, __ATOMIC_RELEASE);
        publish(slave::SlaveEvent::BusBroken);
    }
    // The worker session and task-side ISR session use separate bridge gates;
    // together with _mux they serialize hardware FIFO access cleanly.
    resumeQueuedHardwareFromTask();
}

// ===========================================================================
// Shared task / notification machinery (HW independent)
// ===========================================================================

void SlaveBus_espidf::taskThunk(void* arg)
{
    static_cast<SlaveBus_espidf*>(arg)->requestTaskLoop();
#if !defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    // Never self-delete: the bus is the sole owner of vTaskDelete(_task), so
    // normal exit and teardown can never race on a double-delete or stale handle.
    for (;;) {
        (void)::ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
#endif
}

void SlaveBus_espidf::resetStateLocked()
{
#if LHAL_ESPIDF_I2C_SLAVE_LL
    _hold_kind            = HoldKind::none;
    _tx_hold_started      = 0;
    _masked_intrs         = 0;
    _baseline_intrs       = 0;
    _rx_hold_reserve_tail = false;
#endif
    // A forced close during a live regmap Access never runs endRegMap: clear
    // the lifecycle dispatch key here so a re-init cannot inherit it (a stale
    // _regmap_active would intercept every later byte-queue stopListening with an
    // owner check that can no longer match). A binding can outlive close()
    // only until the owning accessor's stopListening/destructor unbinds it -- but
    // its per-transaction parser state must not survive: a close mid-transaction
    // (pointer drained, no STOP) would otherwise leave pointer_received set
    // and the first post-reinit write byte would be applied as data at the
    // stale pointer+offset instead of starting a fresh pointer phase.
    // `pointer` itself persists (SPLIT read / reinit re-prime contract).
    if (_isr_binding != nullptr) {
        _isr_binding->pointer_received = false;
        _isr_binding->write_offset     = 0;
        _isr_binding->tx_offset        = 0;
    }
    _regmap_active = false;
}

void SlaveBus_espidf::notifyTaskFromISR(bool& task_woken)
{
    // Must run with _mux held (called under portENTER_CRITICAL_ISR(&_mux) from
    // handleIsr), which serializes with stopResponderTask() clearing _task.
    if (_task != nullptr && !_task_stop) {
        ::BaseType_t higher_priority = pdFALSE;
        ::vTaskNotifyGiveFromISR(_task, &higher_priority);
        if (higher_priority == pdTRUE) {
            task_woken = true;
        }
    }
}

void SlaveBus_espidf::notifyConsumerFromISR(bool& task_woken)
{
    // Give the dedicated consumer semaphore (created during bus init).
    // Binary, so repeated gives latch to one pending wake and the consumer loop
    // never busy-spins;
    // a give before the consumer parks is held and consumed by its next take.
    if (_consumer_sem != nullptr) {
        ::BaseType_t higher_priority = pdFALSE;
        ::xSemaphoreGiveFromISR(_consumer_sem, &higher_priority);
        if (higher_priority == pdTRUE) {
            task_woken = true;
        }
    }
}

void SlaveBus_espidf::notifyConsumerFromTask()
{
    ::SemaphoreHandle_t sem = nullptr;
    portENTER_CRITICAL_SAFE(&_mux);
    sem = _consumer_sem;
    portEXIT_CRITICAL_SAFE(&_mux);
    if (sem != nullptr) {
        (void)::xSemaphoreGive(sem);
    }
}

void SlaveBus_espidf::notifyTaskFromTask()
{
    ::TaskHandle_t task = nullptr;
    portENTER_CRITICAL_SAFE(&_mux);
    if (_task != nullptr && !_task_stop) {
        task = _task;
        ++_task_notify_inflight;
    }
    portEXIT_CRITICAL_SAFE(&_mux);
    if (task != nullptr) {
        ::xTaskNotifyGive(task);
        portENTER_CRITICAL_SAFE(&_mux);
        --_task_notify_inflight;
        portEXIT_CRITICAL_SAFE(&_mux);
    }
}

result_t<bool> SlaveBus_espidf::waitForActivity(bus::IAccessor* owner, bus::Wait wait)
{
    (void)owner;
    auto converted = bus::detail::checkedWaitMilliseconds(wait);
    if (!converted.has_value()) {
        return lhal::v2::make_unexpected(converted.error());
    }
    const uint32_t timeout_ms = *converted;
    if (_consumer_sem == nullptr) {
        ::SemaphoreHandle_t sem = ::xSemaphoreCreateBinaryStatic(&_consumer_sem_buf);
        portENTER_CRITICAL_SAFE(&_mux);
        _consumer_sem = sem;
        portEXIT_CRITICAL_SAFE(&_mux);
    }
    return ::xSemaphoreTake(_consumer_sem, impl_espidf_slave::ticks(timeout_ms)) == pdTRUE;
}

void SlaveBus_espidf::requestTaskLoop()
{
    // The responder task is the queued lifecycle's worker context: every wake
    // (notifyOperationActivity, the queued ISR, teardown) runs one
    // processQueuedWorker pass. Outside a queued Access there is nothing to
    // respond to -- the regmap engine serves entirely inside the ISR -- so the
    // task just parks until the next wake or stop.
    for (;;) {
        portENTER_CRITICAL_SAFE(&_mux);
        const bool stop   = _task_stop;
        const bool queued = _queued_active;
        portEXIT_CRITICAL_SAFE(&_mux);
        if (stop) {
            break;
        }
        if (queued) {
            // Drain work that may already have been queued before this loop
            // observed queued mode. A notification arriving between this pass
            // and the take remains latched by FreeRTOS for the next pass.
            processQueuedWorker();
        }
        ::TickType_t wait_ticks = portMAX_DELAY;
#if LHAL_ESPIDF_I2C_SLAVE_LL
        portENTER_CRITICAL_SAFE(&_mux);
        const bool timed_tx_hold = _queued_active && __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) == 0 &&
                                   _config.tx_underrun.mode == i2c::TxUnderrun::Stretch &&
                                   (_hold_kind == HoldKind::address_read || _hold_kind == HoldKind::tx_empty);
        if (timed_tx_hold) {
            const auto ms              = bus::detail::checkedWaitMilliseconds(_config.tx_underrun.stretch_limit);
            const ::TickType_t budget  = impl_espidf_slave::ticks(ms.has_value() ? *ms : 0u);
            const ::TickType_t elapsed = ::xTaskGetTickCount() - _tx_hold_started;
            // A timed-out hold may still depend on a lower-priority RX consumer.
            // Give that task a tick after each unsuccessful worker pass.
            wait_ticks = elapsed >= budget ? 1 : budget - elapsed;
        }
        portEXIT_CRITICAL_SAFE(&_mux);
#endif
        (void)::ulTaskNotifyTake(pdTRUE, wait_ticks);
    }
    portENTER_CRITICAL_SAFE(&_mux);
    _task_running = false;
    portEXIT_CRITICAL_SAFE(&_mux);
}

}  // namespace lhal::v2::i2c

#endif

#endif
