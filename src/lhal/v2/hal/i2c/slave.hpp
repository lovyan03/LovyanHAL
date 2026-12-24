// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_I2C_SLAVE_HPP_
#define LHAL_HAL_V2_I2C_SLAVE_HPP_

#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/global_registry.hpp"
#include "../data.hpp"
#include "../error.hpp"
#include "../runtime/runtime.hpp"
#include "../service/service.hpp"
#include "../slave/event.hpp"
#include "../slave/queue.hpp"
#include "../types.hpp"
#include "slave_frame.hpp"

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <utility>

namespace lhal::v2::i2c {

class SlaveAccessor;

using SlaveBusHandle = bus::TypedBusHandle<types::bus_kind_t::I2C, bus::BusRole::Slave>;

enum class TxUnderrun : uint8_t { Fill, Stretch };

/*!
  @brief Policy for I2C slave TX underrun (empty TX queue during a master read).

  `fill()` immediately serves `fill_byte` without clock stretching.
  `stretchThenFill()` stretches SCL up to `stretch_limit` waiting for TX data,
  then falls back to `fill_byte`. A backend without stretch hardware rejects
  `Stretch` at `init()` with `UNSUPPORTED`.
 */
struct TxUnderrunPolicy {
    TxUnderrun mode            = TxUnderrun::Fill;
    uint8_t fill_byte          = 0xFF;
    bus::WaitFor stretch_limit = bus::WaitFor::ms(0);

    static constexpr TxUnderrunPolicy fill(uint8_t fill_byte = 0xFF)
    {
        return TxUnderrunPolicy{TxUnderrun::Fill, fill_byte, bus::WaitFor::ms(0)};
    }
    static constexpr TxUnderrunPolicy stretchThenFill(bus::WaitFor stretch_limit, uint8_t fill_byte = 0xFF)
    {
        return TxUnderrunPolicy{TxUnderrun::Stretch, fill_byte, stretch_limit};
    }
};

// ISR-safe register-map hook signatures, shared between SlaveRegMapAccessor and
// any backend ISR fast path bound directly into it (ISlaveBus::bindIsrRegMap
// below). Declared at namespace scope, ahead of ISlaveBus, so the interface can
// reference them before SlaveRegMapAccessor itself is declared.
using RegMapOnReadFn  = uint8_t (*)(uint8_t reg, void *ctx);
using RegMapOnWriteFn = void (*)(uint8_t reg, uint8_t value, void *ctx);

// Register-map byte semantics shared between the task-context SlaveRegMapAccessor
// (below) and an ISR fast path bound via ISlaveBus::bindIsrRegMap: pure (no
// allocation, no lock, no blocking), so both call sites can use it as-is. IRAM
// placement is the caller's responsibility -- these are `inline` so a caller in
// a different translation unit (e.g. an IRAM-attributed backend ISR) pulls the
// whole body into its own function rather than an out-of-line call that could
// straddle a flash-cache-disabled window.
#if defined(__GNUC__) || defined(__clang__)
inline __attribute__((always_inline)) uint8_t regMapReadByte(data::DataSpan reg_file, uint8_t reg,
                                                             RegMapOnReadFn on_read, void *ctx)
#else
inline uint8_t regMapReadByte(data::DataSpan reg_file, uint8_t reg, RegMapOnReadFn on_read, void *ctx)
#endif
{
    if (on_read != nullptr) {
        return on_read(reg, ctx);
    }
    return (reg_file.data != nullptr && reg < reg_file.size) ? reg_file.data[reg] : uint8_t{0};
}

#if defined(__GNUC__) || defined(__clang__)
inline __attribute__((always_inline)) void regMapWriteByte(data::DataSpan reg_file, uint8_t reg, uint8_t value,
                                                           RegMapOnWriteFn on_write, void *ctx)
#else
inline void regMapWriteByte(data::DataSpan reg_file, uint8_t reg, uint8_t value, RegMapOnWriteFn on_write, void *ctx)
#endif
{
    if (reg_file.data != nullptr && reg < reg_file.size) {
        reg_file.data[reg] = value;
    }
    if (on_write != nullptr) {
        on_write(reg, value, ctx);
    }
}

// Shared state for the optional ISR regmap fast path. Owned by the accessor
// (must outlive the binding; the destructor unbinds); the backend ISR reads
// and writes it directly, so an IRAM-safe ISR requires the binding and its
// register file to reside in internal RAM.
struct IsrRegMapBinding {
    data::DataSpan reg_file{};
    RegMapOnReadFn on_read   = nullptr;
    void *on_read_ctx        = nullptr;
    RegMapOnWriteFn on_write = nullptr;
    void *on_write_ctx       = nullptr;
    // Wire-side register-pointer state, maintained by the backend ISR while
    // the binding is active. `pointer` persists across transactions (SPLIT /
    // repeat-read); the per-transaction fields reset at STOP.
    //
    // `pointer` is the ONE field a task may read while the ISR owns the
    // binding (SlaveRegMapAccessor::pointer()). The store side does it with a
    // relaxed atomic builtin so that read is not a data race; the field stays a
    // plain uint8_t rather than std::atomic because the ISR reads it on every
    // pass through the register-map data path (once per received byte, and once
    // per byte of every TX FIFO refill) and must not pay for an atomic access
    // there -- the ISR is the only writer, so its own reads need no
    // synchronization. The observation contract is best-effort freshness --
    // see spec/design/i2c_slave.md "RegMap 利用者契約".
    uint8_t pointer       = 0;
    bool pointer_received = false;
    uint32_t write_offset = 0;
    uint32_t tx_offset    = 0;
};

struct SlaveBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_scl = -1;
    types::gpio_number_t pin_sda = -1;
    uint16_t address             = 0;
    bool address_is_10bit        = false;
    TxUnderrunPolicy tx_underrun = TxUnderrunPolicy::fill();
    // Hardware controller index this slave should occupy, e.g. the value
    // returned by `i2c::BusView::claimController` on the I2C BusView. -1
    // (default) means "the backend's own default port" -- outside the
    // controller pool's bookkeeping entirely, so the caller is responsible
    // for not colliding with a master bus (see spec/design/i2c_slave.md).
    int8_t controller = -1;

    constexpr SlaveBusConfig(void) : bus::IBusConfig{types::bus_kind_t::I2C}
    {
    }

    /*! @brief Set the SCL pin. */
    constexpr SlaveBusConfig &setPinScl(types::gpio_number_t value) &
    {
        pin_scl = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinScl(types::gpio_number_t value) &&
    {
        return std::move(setPinScl(value));
    }

    /*! @brief Set the SDA pin. */
    constexpr SlaveBusConfig &setPinSda(types::gpio_number_t value) &
    {
        pin_sda = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinSda(types::gpio_number_t value) &&
    {
        return std::move(setPinSda(value));
    }

    /*! @brief Set the I2C address. */
    constexpr SlaveBusConfig &setAddress(uint16_t value) &
    {
        address = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setAddress(uint16_t value) &&
    {
        return std::move(setAddress(value));
    }

    /*! @brief Select 10-bit I2C addressing. */
    constexpr SlaveBusConfig &setAddressIs10Bit(bool value) &
    {
        address_is_10bit = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setAddressIs10Bit(bool value) &&
    {
        return std::move(setAddressIs10Bit(value));
    }

    /*! @brief Set the slave TX underrun policy. */
    constexpr SlaveBusConfig &setTxUnderrun(TxUnderrunPolicy value) &
    {
        tx_underrun = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setTxUnderrun(TxUnderrunPolicy value) &&
    {
        return std::move(setTxUnderrun(value));
    }

    /*! @brief Set the hardware controller index. */
    constexpr SlaveBusConfig &setController(int8_t value) &
    {
        controller = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setController(int8_t value) &&
    {
        return std::move(setController(value));
    }
};

struct SlaveAccessConfig : public bus::IAccessConfig {
    slave::QueueMode tx_mode = slave::QueueMode::Byte;
    slave::QueueMode rx_mode = slave::QueueMode::Byte;

    constexpr SlaveAccessConfig() : bus::IAccessConfig{types::bus_kind_t::I2C}
    {
    }

    /*! @brief Set the slave TX queue mode. */
    constexpr SlaveAccessConfig &setTxMode(slave::QueueMode value) &
    {
        tx_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveAccessConfig setTxMode(slave::QueueMode value) &&
    {
        return std::move(setTxMode(value));
    }

    /*! @brief Set the slave RX queue mode. */
    constexpr SlaveAccessConfig &setRxMode(slave::QueueMode value) &
    {
        rx_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveAccessConfig setRxMode(slave::QueueMode value) &&
    {
        return std::move(setRxMode(value));
    }
};

class SlaveLineDriver {
public:
    virtual ~SlaveLineDriver() = default;

    virtual bool readScl() const           = 0;
    virtual bool readSda() const           = 0;
    virtual void pullSdaLow(bool pull_low) = 0;
    virtual void pullSclLow(bool pull_low) = 0;
};

struct ISlaveBus : public bus::IBus {
    bus::BusRole busRole(void) const override
    {
        return bus::BusRole::Slave;
    }
    const SlaveBusConfig &getConfig(void) const override
    {
        return _config;
    }

    virtual result_t<void> init(const SlaveBusConfig &cfg) = 0;
    virtual service::IService *service()                   = 0;

    // Queue-driven slave lifecycle. These non-virtual entries validate the
    // accessor-owned Context capability before dispatching to provider hooks.
    result_t<void> beginOperation(bus::OperationContext<SlaveAccessConfig> &context)
    {
        auto registered = _operation_slot.registerContext(context, this, _lock_owner);
        if (!registered.has_value()) {
            return registered;
        }
        auto begun = beginOperationBackend(context);
        if (!begun.has_value()) {
            _operation_slot.invalidate(context);
        }
        return begun;
    }
    bus::EndResult endOperation(bus::OperationContext<SlaveAccessConfig> &context,
                                const bus::OperationRuntime &close_budget)
    {
        if (!_operation_slot.valid(context, this, _lock_owner)) {
            if (_operation_slot.registered(context, this)) {
                if (_operation_slot.restoreRegisteredRuntime(context, this, _lock_owner)) {
                    (void)endOperationBackend(context, close_budget);
                }
                _operation_slot.invalidate(context);
            }
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }
        // The backend owns worker/ISR quiescence. Invalidate only after it has
        // returned, including its failure paths, so no retained Context can be
        // mistaken for live authority after Access cleanup releases the lock.
        auto ended = endOperationBackend(context, close_budget);
        _operation_slot.invalidate(context);
        return ended;
    }

    // Internal queue-progress wake. SlaveAccessor calls this after a successful
    // TX enqueue or RX dequeue so an event-driven backend can resume without a
    // polling dependency. Backends without a worker keep the no-op default.
    virtual void notifyOperationActivity(bus::IAccessor *owner)
    {
        (void)owner;
    }

    // Internal activity-wait seam called by SlaveAccessor::waitForActivity().
    // Returns true on confirmed wake, false on timeout (not an error).
    // Default is an advisory 1 ms poll fallback for backends without an
    // interrupt/event wake source: WaitFor::ms(0) returns false immediately;
    // any non-zero wait sleeps up to 1 ms and returns false so callers loop.
    virtual result_t<bool> waitForActivity(bus::IAccessor *owner, bus::Wait wait)
    {
        (void)owner;
        auto converted = bus::detail::checkedWaitMilliseconds(wait);
        if (!converted.has_value()) {
            return lhal::v2::make_unexpected(converted.error());
        }
        const uint32_t ms = *converted;
        if (ms == 0) {
            return false;
        }
        runtime::delayMs(ms == types::TIMEOUT_FOREVER ? 1u : (ms < 1u ? ms : 1u));
        return false;
    }

    // ISR engine seam for a register-map accessor: on a backend that can serve
    // WTR-timing register reads from its own ISR, bind the accessor-owned
    // `binding` directly into the ISR so a repeated-START read is answered
    // inside the window a task-context loop cannot meet. `owner` identifies the
    // accessor the binding belongs to. `binding` must outlive the binding (the
    // owning accessor unbinds it in `stopListening` / its destructor). Callers
    // reach this only through `SlaveRegMapAccessor::startListening`, which binds
    // while the address comparator is still parked -- there is no bind path
    // with a live wire, so a re-bind can never race an in-flight read.
    //
    // Ownership: the backend keeps a single mutable slot. While a binding is
    // held, binding a DIFFERENT struct fails with INVALID_STATE; re-binding the
    // SAME struct is allowed and resets its per-transaction fields
    // (pointer_received / write_offset / tx_offset); TX priming is performed by
    // the operation begin path. `binding->pointer` itself is left as the caller set it (bind
    // does not clobber an already-persisted wire pointer). Errors:
    // INVALID_ARGUMENT for a null binding; INVALID_STATE while a byte-queue
    // Access is active or a foreign binding is held (hardware and `binding`
    // untouched); UNSUPPORTED on a backend without the ISR engine -- the
    // regmap lifecycle is then not offered (no silent degradation).
    virtual result_t<void> bindIsrRegMap(bus::IAccessor *owner, IsrRegMapBinding *binding)
    {
        (void)owner;
        (void)binding;
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // Release a binding made by bindIsrRegMap, but ONLY if `binding` is the
    // currently-bound one (ownership check) -- unbinding a struct that is not
    // the bound one is a no-op. A no-op on backends that never bound one (the
    // base bindIsrRegMap always refuses).
    virtual void unbindIsrRegMap(IsrRegMapBinding *binding)
    {
        (void)binding;
    }

protected:
    virtual result_t<void> beginOperationBackend(bus::OperationContext<SlaveAccessConfig> &context)
    {
        (void)context;
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    virtual bus::EndResult endOperationBackend(bus::OperationContext<SlaveAccessConfig> &context,
                                               const bus::OperationRuntime &close_budget)
    {
        (void)close_budget;
        (void)context;
        return bus::EndResult::failure(error::error_t::UNSUPPORTED, bus::EndState::NotRun);
    }

    bus::IAccessor &operationOwner(bus::OperationContext<SlaveAccessConfig> &context)
    {
        return bus::OperationSlot::contextOwner(context);
    }

    SlaveBusConfig _config;
    bus::OperationSlot _operation_slot;
};

// Register-file slave accessor: the common "emulate a register device" policy,
// served by the backend's ISR regmap engine between startListening and stopListening.
//
// Holds an application-owned register file (data::DataSpan), an 8-bit register
// pointer with auto-increment, and optional onRead / onWrite hooks. The wire
// semantics it services (validated on 2-board HIL across WTR / SPLIT / WTEST x
// {100,400,800} kHz):
//   - The FIRST byte of a transaction is the register pointer. It persists
//     across transactions, so a SPLIT read (register write, STOP, then a pure
//     read) resolves against the pointer set by the preceding write.
//   - Subsequent write bytes store into reg_file[pointer + 0], [pointer + 1],
//     ... (auto-increment) and fire onWrite(reg, val).
//   - A read returns reg_file[pointer + 0], [pointer + 1], ... (auto-increment,
//     8-bit wrap); onRead(reg) overrides the byte for live / computed values
//     (generated just-in-time while the master is held under clock stretch --
//     the differentiating point of an LHAL stretch-capable slave).
//
// Execution model: set hooks while inactive, open one long-lived Access with
// startListening(), and let the backend's ISR engine serve the wire; stopListening()
// stops acceptance. A backend without the ISR engine refuses startListening with
// UNSUPPORTED (no silent degradation). For a wire-independent single-thread
// model (native determinism tests, custom tick loops), drive the
// transaction-step API (beginExchange / ingest / composeReply) directly.
class SlaveRegMapAccessor : public bus::IAccessor {
public:
    // Compatibility aliases: the byte-semantics function pointer types now live
    // at namespace scope (RegMapOnReadFn / RegMapOnWriteFn) so ISlaveBus::
    // bindIsrRegMap can reference them ahead of this class's declaration.
    using OnReadFn  = RegMapOnReadFn;
    using OnWriteFn = RegMapOnWriteFn;

    // Read-ahead note: the ISR engine composes reply bytes (and fires onRead)
    // AHEAD of what the master actually clocks out -- by up to the backend's
    // TX staging depth (the HW FIFO on the bundled espidf backends), streaming
    // past any read length by refilling as the master drains. Over-composed
    // bytes expire at STOP (Tx auto-vanish). A read-side-effect register
    // served via onRead must tolerate this read-ahead.

    // Construction only captures the register file; nothing binds here. The
    // ISR engine binds inside startListening (while the address comparator is
    // still parked) and unbinds in stopListening -- there is no standalone bind
    // outside an Access.
    SlaveRegMapAccessor(ISlaveBus &bus, data::DataSpan reg_file)
        : bus::IAccessor{bus}, _access_context{makeOperationContext(SlaveAccessConfig{})}, _reg_file{reg_file}
    {
        _isr_binding.reg_file = _reg_file;
    }
    SlaveRegMapAccessor(SlaveBusHandle bus, data::DataSpan reg_file)
        : bus::IAccessor{}, _access_context{makeOperationContext(SlaveAccessConfig{})}, _reg_file{reg_file}
    {
        _isr_binding.reg_file = _reg_file;
        _bindHandle(bus.token());
    }
    ~SlaveRegMapAccessor()
    {
        if (isListening()) {
            (void)stopListening(bus::WaitFor::ms(0));
        }
    }
    SlaveRegMapAccessor(const SlaveRegMapAccessor &)            = delete;
    SlaveRegMapAccessor &operator=(const SlaveRegMapAccessor &) = delete;

    [[nodiscard]] result_t<void> bind(SlaveBusHandle bus)
    {
        if (isListening() || _access_unlock_failed) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (!bus.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto unbound = _unbindAny();
        if (!unbound.has_value()) {
            return unbound;
        }
        _bindHandle(bus.token());
        return {};
    }
    [[nodiscard]] result_t<void> unbind(void)
    {
        if (isListening() || _access_unlock_failed) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return _unbindAny();
    }

    // --- Application-side register access (independent of the wire). ---------
    // getRegister / setRegister read and write the backing store directly; they
    // do NOT fire the hooks (the hooks model the master's view of the wire).
    uint8_t getRegister(uint8_t reg) const
    {
        return (_reg_file.data != nullptr && reg < _reg_file.size) ? _reg_file.data[reg] : uint8_t{0};
    }
    void setRegister(uint8_t reg, uint8_t value)
    {
        if (_reg_file.data != nullptr && reg < _reg_file.size) {
            _reg_file.data[reg] = value;
        }
    }
    // While an Access is live the wire-side pointer lives in the shared
    // binding (the backend ISR is what advances it); _pointer below carries
    // the last wire value between Accesses and for the step API.
    //
    // The bound read is a relaxed atomic load paired with the ISR's relaxed
    // store: no data race, but no freshness guarantee either. A transaction can
    // move the pointer between this load and the caller's use of the value, and
    // the load is NOT ordered against the register file contents -- pairing
    // pointer() with getRegister() does not yield a consistent snapshot. Callers
    // that need the pointer a specific transaction used must observe it from an
    // onRead / onWrite hook (which run in the ISR, in wire order).
    uint8_t pointer(void) const
    {
        return _isr_bound ? _loadRelaxedByte(_isr_binding.pointer) : _pointer;
    }

    // --- Access lifecycle (the queued lifecycle's regmap form). --------------
    // startListening binds the ISR engine into the backend (checked -- a foreign
    // binding or an active byte-queue Access refuses), then begins the backend
    // operation, which arms the address comparator (parked outside an Access).
    // The register file and the hooks ARE the data path: this accessor exposes
    // no byte-queue I/O, no queue diagnostics, and no event endpoint -- a
    // master write is observable through reg_file/onWrite only. stopListening
    // parks, waits out an in-flight wire transaction within the budget, and
    // ALWAYS releases the binding (a failed teardown cannot leave a live fast
    // path behind).
    const SlaveAccessConfig &getConfig(void) const override
    {
        return _access_config;
    }
    ISlaveBus &getBus(void) const
    {
        return static_cast<ISlaveBus &>(bus::IAccessor::getBus());
    }
    /*! @brief Start slave reception without waiting for a contending lock (returns BUSY if contended). */
    [[nodiscard]] result_t<void> startListening(void)
    {
        auto gate = _enterHandleGate(types::bus_kind_t::I2C, bus::BusRole::Slave);
        if (!gate.has_value()) {
            return gate;
        }
        auto result = _startListeningLocked();
        if (!result.has_value()) {
            _leaveHandleGateAfterAccess();
        }
        return result;
    }
    /*! @brief Stop slave reception, waiting up to `frame_grace` for an in-flight master transaction. */
    bus::EndResult stopListening(bus::Wait frame_grace)
    {
        if (!_inOperationAccess()) {
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }
        auto result =
            _endSlaveOperationAccess(_access_context, frame_grace,
                                     [&](auto &context, const bus::OperationRuntime &close_budget) -> bus::EndResult {
                                         auto ended = getBus().endOperation(context, close_budget);
                                         _pointer   = _loadRelaxedByte(_isr_binding.pointer);
                                         getBus().unbindIsrRegMap(&_isr_binding);
                                         _isr_bound = false;
                                         return ended;
                                     });
        _leaveHandleGateAfterAccess();
        return result;
    }
    bool isListening(void) const
    {
        return _inOperationAccess();
    }

    // --- Hooks (function pointer + void* ctx; no std::function, house style). -
    // onRead(reg) supplies a just-in-time byte for the read window (live /
    // computed values). onWrite(reg, val) is the master-write side-effect
    // (command registers); it fires after the byte is stored.
    // Hook exchange is inactive-only: while an Access is live the ISR reads
    // the hook pair straight out of the shared binding -- INVALID_STATE
    // instead of a mid-Access swap. The pending hook pair is pushed into the
    // binding at the next startListening (syncBindingFields), so nothing rebinds
    // here and a swap can never race an in-flight transaction.
    // [[nodiscard]]: this call REFUSING (INVALID_STATE during an Access) with
    // the hook silently not installed is exactly the failure a caller ported
    // from the old void signature would otherwise never see.
    [[nodiscard]] result_t<void> setOnRead(OnReadFn cb, void *ctx)
    {
        if (_inOperationAccess()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        _on_read     = cb;
        _on_read_ctx = ctx;
        return {};
    }
    [[nodiscard]] result_t<void> setOnWrite(OnWriteFn cb, void *ctx)
    {
        if (_inOperationAccess()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        _on_write     = cb;
        _on_write_ctx = ctx;
        return {};
    }

    // --- Transaction-step API (pure register-map logic; no bus I/O). ---------
    // The building blocks for a tick-driven ServiceRunner loop and the seam
    // exercised by the native unit tests; the backend ISR engine implements
    // the same order on hardware.

    // Begin a fresh wire-frame exchange: the next ingested byte becomes the
    // register pointer. The pointer value itself persists from the prior
    // transaction (SPLIT relies on this).
    void beginExchange(void);

    // Feed received bytes (write phase) in wire order. The first byte of the
    // exchange sets the register pointer; each subsequent byte stores into
    // reg_file[pointer + offset] (auto-increment) and fires onWrite.
    void ingest(data::ConstDataSpan src);

    // Compose up to dst.size reply bytes starting `offset` bytes past the
    // register pointer (auto-increment with 8-bit wrap; onRead overrides per
    // byte). Returns the number of bytes composed (== dst.size when dst.data
    // is non-null). A custom serve loop streams a long read by advancing
    // `offset` chunk by chunk; offset 0 (the default) is the original
    // one-window behavior. The pointer itself is NOT advanced -- a new
    // transaction re-serves from the same base (repeat-read semantics).
    size_t composeReply(data::DataSpan dst, size_t offset = 0);

private:
    static uint8_t _loadRelaxedByte(const uint8_t &src) noexcept
    {
#if defined(__GNUC__) || defined(__clang__)
        return __atomic_load_n(&src, __ATOMIC_RELAXED);
#else
        return *static_cast<const volatile uint8_t *>(&src);
#endif
    }

    result_t<void> _startListeningLocked(void)
    {
        return _beginSlaveOperationAccess(_access_context, [&](auto &context) -> result_t<void> {
            syncBindingFields();
            auto bound = getBus().bindIsrRegMap(this, &_isr_binding);
            if (!bound.has_value()) {
                return bound;
            }
            auto begun = getBus().beginOperation(context);
            if (!begun.has_value()) {
                getBus().unbindIsrRegMap(&_isr_binding);
                _isr_bound = false;
                return begun;
            }
            _isr_bound = true;
            return {};
        });
    }

    uint8_t readByte(uint8_t reg) const;

    void writeByte(uint8_t reg, uint8_t value);

    // Push the accessor-side hook/reg_file fields into the shared binding
    // before handing it to the backend (the ISR reads them from the binding).
    void syncBindingFields()
    {
        _isr_binding.reg_file     = _reg_file;
        _isr_binding.on_read      = _on_read;
        _isr_binding.on_read_ctx  = _on_read_ctx;
        _isr_binding.on_write     = _on_write;
        _isr_binding.on_write_ctx = _on_write_ctx;
    }

    // Byte/Byte is the fixed shape of the regmap Access: the backend's regmap
    // lifecycle never consults queue modes, but the operation seam contract
    // needs a config identity.
    SlaveAccessConfig _access_config{};
    bus::OperationContext<SlaveAccessConfig> _access_context;
    data::DataSpan _reg_file;
    uint8_t _pointer      = 0;
    bool _pointer_set     = false;
    uint8_t _write_offset = 0;
    OnReadFn _on_read     = nullptr;
    void *_on_read_ctx    = nullptr;
    OnWriteFn _on_write   = nullptr;
    void *_on_write_ctx   = nullptr;
    // Backend-visible binding for the ISR regmap engine (see IsrRegMapBinding);
    // synced at every startListening, valid (i.e. actually reflected by the
    // backend) only while _isr_bound is true.
    IsrRegMapBinding _isr_binding{};
    // True while an Access holds the backend bind (set by startListening, cleared
    // by stopListening and by a failed start's rollback).
    bool _isr_bound = false;
};

class ScopedSlaveServiceRegistration {
public:
    ScopedSlaveServiceRegistration() = default;
    ScopedSlaveServiceRegistration(service::ServiceRunner &runner, ISlaveBus &driver)
    {
        (void)registerTo(runner, driver);
    }
    ~ScopedSlaveServiceRegistration()
    {
        release();
    }

    ScopedSlaveServiceRegistration(const ScopedSlaveServiceRegistration &)            = delete;
    ScopedSlaveServiceRegistration &operator=(const ScopedSlaveServiceRegistration &) = delete;

    ScopedSlaveServiceRegistration(ScopedSlaveServiceRegistration &&other) noexcept
        : _runner{other._runner}, _service{other._service}
    {
        other._runner  = nullptr;
        other._service = nullptr;
    }
    ScopedSlaveServiceRegistration &operator=(ScopedSlaveServiceRegistration &&other) noexcept
    {
        if (this != &other) {
            release();
            _runner        = other._runner;
            _service       = other._service;
            other._runner  = nullptr;
            other._service = nullptr;
        }
        return *this;
    }

    result_t<void> registerTo(service::ServiceRunner &runner, ISlaveBus &driver);

    void release();

    bool registered() const;

private:
    service::ServiceRunner *_runner = nullptr;
    service::IService *_service     = nullptr;
};

class SlaveBus_software : public ISlaveBus, public service::IService {
public:
    static constexpr size_t kMaxObservedMasterAcks = 16;

    SlaveBus_software() = default;

    result_t<void> close(void)
    {
        return bus::IBus::close();
    }

    result_t<void> init(SlaveLineDriver &lines, const SlaveBusConfig &config);

    result_t<void> init(const SlaveBusConfig &cfg) override;

    const char *backendName(void) const override
    {
        return "software";
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::SlaveByteTx)
            .enable(bus::BusFeature::SlaveByteRx)
            .enable(bus::BusFeature::SlaveFrameRx)
            .enable(bus::BusFeature::ClockStretch, _config.tx_underrun.mode == TxUnderrun::Stretch)
            .build();
    }

    bool isBroken(void) const override
    {
        return bus::IBus::isBroken() || _queued_detached.load(std::memory_order_acquire);
    }

    service::IService *service() override;

    size_t masterAckCount() const;

    bool masterAckAt(size_t index) const;

    size_t stopCount() const;

    service::ServicePoll serviceImpl(const service::ServiceContext &ctx) override;

protected:
    bus::CloseOutcome closeBackend(void) override;

    bus::WaitFor _slavePreparationWait() const override
    {
        // 50 ms gives the service several scheduler ticks to finish a poll and release its mutex.
        return bus::WaitFor::ms(50);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<SlaveAccessConfig> &context) override;
    bus::EndResult endOperationBackend(bus::OperationContext<SlaveAccessConfig> &context,
                                       const bus::OperationRuntime &close_budget) override;

private:
    result_t<void> teardownBackend(void);

    enum class State : uint8_t { Idle, Receive, AckSetup, Ack, Transmit, ReadMasterAck, WaitTx, Ignore };

    void resetProtocol();

    void startCondition();

    void stopCondition();

    void storeMasterAck(bool ack);

    bool txAvailableForCurrent() const;

    uint8_t nextTxByte();

    bool queuedAccepting() const;

    bool beginQueuedFrame();

    void beginQueuedSegment(I2cFrameDirection direction);

    void finishQueuedSegment();

    void finishQueuedFrame(slave::FrameFlags flags, error::error_t frame_error);

    void storeQueuedReceivedByte(uint8_t value);

    void completeQueuedTransmitByte();

    void publishQueuedEvent(slave::SlaveEvent events);

    void driveTxBit();

    void beginStretch(service::fast_tick_t now_tick);

    bool stretchExpired(service::fast_tick_t now_tick) const;

    void resumeStretchIfReady();

    SlaveLineDriver *_lines                   = nullptr;
    State _state                              = State::Idle;
    bool _prev_scl                            = true;
    bool _prev_sda                            = true;
    bool _is_address                          = true;
    bool _matched                             = false;
    bool _read_phase                          = false;
    bool _drive_ack                           = false;
    bool _master_ack                          = false;
    bool _stretching                          = false;
    uint8_t _byte                             = 0;
    uint8_t _tx_byte                          = 0xFF;
    uint8_t _bit_count                        = 0;
    size_t _stop_count                        = 0;
    size_t _master_ack_count                  = 0;
    bool _master_acks[kMaxObservedMasterAcks] = {};
    service::fast_tick_t _stretch_start       = 0;
    service::fast_tick_t _stretch_budget      = 0;
    service::fast_tick_t _svc_now             = 0;  // private virtual clock (ctx.elapsed accumulation)
    runtime::Mutex _queued_mutex;
    std::atomic<bool> _queued_detached{false};
    std::atomic<uint32_t> _service_in_flight{0};
    SlaveAccessor *_queued_accessor                           = nullptr;
    bus::OperationContext<SlaveAccessConfig> *_queued_context = nullptr;
    I2cObservedFrameReservation _queued_frame{};
    bool _queued_active                         = false;
    bool _queued_closing                        = false;
    bool _queued_frame_active                   = false;
    bool _queued_frame_dropping                 = false;
    bool _queued_segment_active                 = false;
    bool _queued_segment_details                = true;
    bool _queued_tx_from_queue                  = false;
    bool _queued_tx_fill_selected               = false;
    bool _queued_frame_underrun                 = false;
    I2cFrameDirection _queued_segment_direction = I2cFrameDirection::Write;
    uint32_t _queued_frame_id                   = 0;
    uint32_t _queued_frame_wire_bytes           = 0;
    uint32_t _queued_frame_write_bytes          = 0;
    uint32_t _queued_frame_dropped_bytes        = 0;
    uint32_t _queued_segment_offset             = 0;
    uint32_t _queued_segment_length             = 0;
    uint32_t _queued_segment_ordinal            = 0;
};

}  // namespace lhal::v2::i2c

#endif  // LHAL_HAL_V2_I2C_SLAVE_HPP_
