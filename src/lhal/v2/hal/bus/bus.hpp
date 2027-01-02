// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_HPP_
#define LHAL_BUS_HPP_

#include "../assert.hpp"
#include "../error.hpp"
#include "../runtime/runtime.hpp"
#include "../types.hpp"
#include "bus_handle.hpp"
#include "capabilities.hpp"
#include "native_policy.hpp"
#include "operation.hpp"

#include <atomic>
#include <memory>
#include <optional>
#include <utility>
#include <type_traits>

namespace lhal::v2::gpio {
class GPIOGroup;
}
namespace lhal::v2::service {
class ServiceRunner;
uint64_t sharedNowUs();
}  // namespace lhal::v2::service
namespace lhal::v2::memory {
class Allocator;
}
namespace lhal::v2::i2c {
struct MasterAccessor;
}
namespace lhal::v2::spi {
struct MasterAccessor;
}
namespace lhal::v2::uart {
struct TxAccessor;
struct RxAccessor;
}  // namespace lhal::v2::uart
namespace lhal::v2::i2s {
struct TxAccessor;
struct RxAccessor;
}  // namespace lhal::v2::i2s
namespace lhal::v2::pdm {
struct RxAccessor;
}  // namespace lhal::v2::pdm

/*!
  @namespace lhal::v2::bus
  @brief IBus / IAccessor abstractions shared by every kind (I2C, SPI, ...).
 */
namespace lhal::v2::bus {

namespace detail {
// Internal callers preserve wire metadata and the existing transfer folding.
// Public endAccess/finish return only the projected operation error.
struct AccessEnd {
    template <class Accessor>
    static EndResult finish(Accessor& accessor)
    {
        return accessor.endAccessInternal();
    }
};
}  // namespace detail

template <class Traits>
struct ManagedBusFacade;
class GlobalBusRegistry;
struct IHalBackend;

/*! @brief Dependencies captured once when a local Bus is created. */
struct LocalResourceContext {
    gpio::GPIOGroup* gpio            = nullptr;
    service::ServiceRunner* services = nullptr;
    memory::Allocator* memory        = nullptr;
    std::shared_ptr<void> lifetime;
    // Set by the `ResourceDomain` these resources belong to: asks that
    // domain whether a local bus may be opened on it now. Both are null for
    // resources that belong to no domain; nothing is asked then. `lifetime`
    // keeps `binding_owner` alive (it may be replaced by an object that
    // co-owns the domain, so it is not the argument itself).
    result_t<void> (*binding_check)(void* owner) = nullptr;
    void* binding_owner                          = nullptr;

    bool valid(void) const
    {
        return gpio != nullptr && services != nullptr && memory != nullptr && lifetime != nullptr;
    }

    /*!
      @brief Whether a local bus may be opened on these resources now.

      The GPIO group resolves the pins of whatever the domain is bound to, so
      a bus that takes its pins from it needs the domain bound to the local
      device: `NOT_CONNECTED` before its `Hal::begin()` and from the moment an
      `end()` starts to close its buses, `INVALID_STATE` while it is bound to
      a remote device (whose pin numbers are not this MCU's).
     */
    result_t<void> usable(void) const
    {
        if (binding_check == nullptr) {
            return {};
        }
        return binding_check(binding_owner);
    }
};

/*!
  @brief Resources of the default `Hal` (`DefaultHal`), used by a directly built
         local bus that was given none with `bindLocalResources()`.
 */
const LocalResourceContext& defaultLocalResources(void);

struct IBus;
struct IAccessConfig;
struct IAccessor;
namespace detail {
class ScopedReceiptInterval;
}

/*! @brief How much backend state a failed close may have changed. */
enum class CloseDisposition : uint8_t { Success, NoMutation, PartialOrUnknown };

/*! @brief Internal close result used to decide registry rollback vs quarantine. */
struct CloseOutcome {
    CloseDisposition disposition = CloseDisposition::Success;
    error::error_t error_code    = error::error_t::OK;
    // The failure is a peer that was asked to release its side of the bus
    // and did not confirm it (the request could not be delivered, no answer,
    // or an error answer). Every other failure is local. Only this one can
    // be got out of by dropping the link.
    bool peer_unconfirmed = false;

    static CloseOutcome success(void)
    {
        return {};
    }
    static CloseOutcome noMutation(error::error_t e)
    {
        return {CloseDisposition::NoMutation, e};
    }
    static CloseOutcome partialOrUnknown(error::error_t e)
    {
        return {CloseDisposition::PartialOrUnknown, e};
    }
    static CloseOutcome peerUnconfirmed(CloseOutcome outcome)
    {
        outcome.peer_unconfirmed = true;
        return outcome;
    }
};

/*!
  @brief Abstract base for per-bus initialization configuration.

  Carries a kind tag (`bus_kind`) as a plain field, set by the derived
  constructor and forwarded to this base constructor. `getBusKind()` is
  non-virtual so the type has no vtable. The field is intentionally
  non-const because variant implementations copy-assign through a
  `_config = static_cast<const FooBusConfig&>(config);` pattern; the
  value is fixed at construction by the derived ctor (the sole entry
  point) by convention.
 */
struct IBusConfig {
    types::bus_kind_t bus_kind;  ///< Fixed by the derived constructor; dispatch relies on this type discriminator.
    types::bus_kind_t getBusKind(void) const
    {
        return bus_kind;
    }

protected:
    explicit constexpr IBusConfig(types::bus_kind_t k) : bus_kind{k}
    {
    }
};

//-------------------------------------------------------------------------
/*!
  @brief Marker base for per-call transfer metadata.

  Each master bus kind defines its own derivation (`i2c::TransferDesc`
  and `spi::TransferDesc`) carrying prefix bytes and per-transfer
  flags. This base has no virtual hook and no `getBusKind` — it exists
  only as a typed anchor.
 */
struct ITransferDesc {};

//-------------------------------------------------------------------------
namespace detail {
struct AccessConfigSeed;
struct AccessConfigFactory {
private:
    friend struct ::lhal::v2::bus::IBus;
    friend struct ::lhal::v2::bus::detail::AccessConfigSeed;
    friend struct ::lhal::v2::i2c::MasterAccessor;
    friend struct ::lhal::v2::spi::MasterAccessor;
    friend struct ::lhal::v2::uart::TxAccessor;
    friend struct ::lhal::v2::uart::RxAccessor;
    friend struct ::lhal::v2::i2s::TxAccessor;
    friend struct ::lhal::v2::i2s::RxAccessor;
    friend struct ::lhal::v2::pdm::RxAccessor;
    template <class Traits>
    friend struct ::lhal::v2::bus::ManagedBusFacade;
    template <class Config>
    static constexpr Config unconfigured()
    {
        Config config;
        config._configured = false;
        return config;
    }
};
struct AccessConfigSeed {
protected:
    template <class Config>
    static constexpr Config makeUnconfiguredAccessConfig()
    {
        return AccessConfigFactory::unconfigured<Config>();
    }
};
}  // namespace detail
/*!
  @brief Abstract base for accessor-side (per-target) configuration.

  The kind-tag convention matches `IBusConfig`: a non-virtual getter
  returns a field that the derived ctor forwards to this base ctor.
 */
struct IAccessConfig {
    types::bus_kind_t bus_kind;  ///< Fixed by the derived constructor for dispatch.
    types::bus_kind_t getBusKind() const
    {
        return bus_kind;
    }

protected:
    explicit constexpr IAccessConfig(types::bus_kind_t kind) : bus_kind{kind}
    {
    }
};

/*! @brief Master and stream access configuration with an ownership wait. */
struct IWaitAccessConfig : public IAccessConfig {
    Wait lock_wait = detail::kDefaultLockWait;

    /*! @brief Return whether the accessor's configuration was supplied by the caller. */
    bool configured() const
    {
        return _configured;
    }

protected:
    explicit constexpr IWaitAccessConfig(types::bus_kind_t kind) : IAccessConfig{kind}
    {
    }

private:
    friend struct detail::AccessConfigFactory;
    bool _configured = true;
};

//-------------------------------------------------------------------------
/*!
  @brief Abstract base for a per-target accessor.

  An `IAccessor` is the owner identity for an access, holds a pointer to
  its `IBus`, and provides the shared implementation used by kind-specific
  lifecycle APIs. Actual `beginAccess` / `endAccess` and I/O are defined by
  concrete derivations (`i2c::MasterAccessor`, `spi::MasterAccessor`, ...),
  because their typed OperationContext and backend hooks differ.

  An accessor may be constructed UNBOUND (no bus yet) and bound later
  through the derivation's kind-typed `bind()` — the
  "global driver object, begin(bus) in setup()" pattern. Unbound use
  is a contract violation gated at the access-window entry points
  (`beginAccess` and the kind-specific window openers): debug builds
  assert, release builds return `INVALID_ARGUMENT`. Hot-path calls
  below the gate (transfer and the sugars, which all pass through a
  gate first) skip the check by design.

  `getConfig()` returns a const reference to the (derived) `IAccessConfig`.
  It is named symmetrically with `IBus::getConfig() -> const IBusConfig&`.
  Derived classes may narrow the return type covariantly (e.g.
  `const MasterAccessConfig&`); the abstract base returns
  `const IAccessConfig&`.

  `getBusKind()` delegates to `getConfig()` (single source of truth).
  Routing the lookup through `IAccessConfig` leaves room for a future
  asymmetric setup where the bus and the accessor speak different kinds
  (for example, an I2C protocol accessor running on top of an SPI bus).
 */
struct IAccessor {
    virtual ~IAccessor(void)                           = default;
    virtual const IAccessConfig& getConfig(void) const = 0;
    types::bus_kind_t getBusKind(void) const;

    IAccessor(IBus& bus);
    /*!
      @brief Co-owning construction: the accessor shares ownership of the bus.

      For a directly constructed bus held in a `shared_ptr`: constructing an
      accessor from it keeps the bus alive for as long as the accessor lives,
      even when the caller does not separately retain the `shared_ptr`.
      `DefaultHal.<kind>.acquire(cfg)` returns a handle instead; the registry
      owns that bus and an accessor binds to it through the handle.

      The hot path still goes through the raw `_bus`; `_owner` only pins the
      lifetime. The `IBus&` overload above is the escape for callers that own
      the bus themselves (direct construction), leaving `_owner` empty.
     */
    explicit IAccessor(std::shared_ptr<IBus> owner);
    /*!
      @brief Whether a bus is currently bound, by reference or by handle.

      A handle binding counts as bound even after its bus has been closed;
      the next Access reports `CLOSED`.
     */
    bool isBound(void) const;
    /*!
      @brief Return the bound bus.

      Calling this on an unbound accessor is a contract violation
      (ungated null dereference). For a reference-bound accessor, check
      `isBound()` when in doubt. For a handle-bound accessor, a bus pointer is
      resolved only while an Access is open, so `getBus()` and `getBusConfig()`
      are valid only while `inAccess()` is true even though `isBound()` is true.
     */
    IBus& getBus(void) const;
    const IBusConfig& getBusConfig(void) const;

    /*! @brief Return whether the concrete accessor currently owns an operation. */
    bool inAccess(void) const;

    /*! @brief Return whether the last Access lock release failed (bus fenced broken). */
    bool accessUnlockFailed(void) const noexcept
    {
        return _access_unlock_failed;
    }

    /*!
      @brief Sibling accessor sharing one logical lock scope with this one
             (combined-accessor plumbing — e.g. the TX/RX children of
             `uart::Accessor`). Reconfiguration gates use it to recognize
             that "the opposite channel's holder" is in fact the caller
             itself. Set once at construction of the combined accessor;
             never mutated afterwards (not thread-safe to change while in
             use).
     */
    IAccessor* lockPeer(void) const
    {
        return _lock_peer;
    }
    void setLockPeer(IAccessor* peer)
    {
        _lock_peer = peer;
    }

protected:
    // Unbound construction is protected: only a derivation that also
    // offers the kind-typed bind() may expose it.
    IAccessor(void) = default;
    /*!
      @brief Bind (or rebind) the bus. Backs the derivation's typed bind().

      Must not be called while an access window is open — the open
      window holds the previous bus's lock. Derivations enforce that
      (`bind` returns `INVALID_STATE`) before delegating here.

      `bind` takes the bus by reference, so the accessor borrows it without
      owning it: any prior co-ownership (`_owner`, from a shared_ptr ctor) is
      dropped here. This keeps the invariant "`_owner` is empty, or owns the
      bus `_bus` points to" — otherwise rebinding would leak the old bus and
      leave `_owner` pointing at a different bus than `_bus`.
     */
    void _bindBus(IBus& bus);

    /*!
      @name Registry handle binding.

      A handle-bound accessor stores only the handle. Each Access enters the
      registry's lifetime gate (`_enterHandleGate`) before taking its bus
      lock, which sets `_bus` for the Access, and leaves it once the lock is
      known to be released (`_leaveHandleGateAfterAccess`). The reference
      binding paths are unchanged.

      The gate helpers are templates on the registry type only so that this
      header does not need the registry's definition: they are instantiated
      in kind sources that include `global_registry.hpp`.
      @{
     */
    bool _canRebind(void) const
    {
        return !_operation_active && !(_handle.valid() && _bus != nullptr);
    }
    // INVALID_ARGUMENT for an invalid token, INVALID_STATE while an Access or gate entry is open.
    // A gate kept entered by a failed unlock counts as open: dropping the
    // binding there would lose the only record of the entry and leave the
    // registry's in-flight count raised for good.
    result_t<void> _bindHandle(const BusHandleToken& token)
    {
        if (!token.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (!_canRebind()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        _bus    = nullptr;
        _owner  = {};
        _handle = token;
        return {};
    }
    // Drops a handle or reference binding; INVALID_STATE while an Access or gate entry is open.
    result_t<void> _unbindAny(void)
    {
        if (!_canRebind()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        _bus    = nullptr;
        _owner  = {};
        _handle = {};
        return {};
    }
    bool _handleBound(void) const
    {
        return _handle.valid();
    }
    // No-op success without a handle. CLOSED / INVALID_ARGUMENT from the registry.
    template <class Registry = GlobalBusRegistry>
    result_t<void> _enterHandleGate(types::bus_kind_t kind, BusRole role)
    {
        if (!_handle.valid()) {
            return {};
        }
        // Entering again would replace the bus of the open Access. `_bus` is
        // already set while an Access is still being opened (a backend begin
        // hook re-entering this accessor) and while a failed unlock keeps the
        // gate entered; `_operation_active` alone misses both.
        if (_operation_active || _bus != nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        auto entered = Registry::instance().enterAccess(_handle, kind, role);
        if (!entered.has_value()) {
            return lhal::v2::make_unexpected(entered.error());
        }
        _bus = entered.value();
        return {};
    }
    // Destructor fence for an Access that could not be ended (e.g. BUSY
    // when the accessor is destroyed from its own Source/Sink callback):
    // the lock cannot be released from the destructor, so fence the bus
    // as broken instead of leaving it silently locked. The ending is
    // Stuck by construction; recovery goes through the usual broken-bus
    // paths once the destroying task unwinds.
    void _markBusBrokenOnDestroy(void);
    // Leaves after an Access attempt unless the Access is still open or its
    // lock release failed (the gate then stays entered so the bus is not
    // closed under a lock that may still be held).
    template <class Registry = GlobalBusRegistry>
    void _leaveHandleGateAfterAccess(void)
    {
        if (!_operation_active && !_access_unlock_failed) {
            _leaveHandleGateNow<Registry>();
        }
    }
    // Leaves a gate entered outside any Access (a brief bus-wide step).
    template <class Registry = GlobalBusRegistry>
    void _leaveHandleGateNow(void)
    {
        if (!_handle.valid() || _bus == nullptr) {
            return;
        }
        _bus      = nullptr;
        auto left = Registry::instance().leaveAccess(_handle);
        LHAL_ASSERT(left.has_value(), "registry access gate was not entered by this accessor");
        (void)left;
    }
    // Scope guard for a brief bus-wide step: leaves the gate on every exit,
    // so a step that throws does not keep the bus counted as in flight.
    template <class Registry = GlobalBusRegistry>
    struct HandleGateExit {
        explicit HandleGateExit(IAccessor& accessor) : _accessor{accessor}
        {
        }
        ~HandleGateExit()
        {
            _accessor._leaveHandleGateNow<Registry>();
        }
        HandleGateExit(const HandleGateExit&)            = delete;
        HandleGateExit& operator=(const HandleGateExit&) = delete;

    private:
        IAccessor& _accessor;
    };
    /*! @} */

    template <class Config>
    OperationContext<Config> makeOperationContext(const Config& config)
    {
        return OperationContext<Config>{*this, config};
    }

    template <class Context, class BeginHook>
    result_t<void> _beginOneShot(Context& context, BeginHook&& begin)
    {
        const auto started_us = context.config.lock_wait.forever() ? 0 : service::sharedNowUs();
        auto begun            = begin();
        if (begun.has_value()) context.runtime.limitQueueWait(started_us, context.config.lock_wait);
        return begun;
    }

    template <class Context, class BeginHook>
    result_t<void> _beginSlaveOperationAccess(Context& context, BeginHook&& begin_hook);

    template <class Context, class EndHook>
    EndResult _endSlaveOperationAccess(Context& context, Wait frame_grace, EndHook&& end_hook);

    template <class Context, class EndHook, class UnlockHook>
    EndResult _endSlaveOperationAccess(Context& context, Wait frame_grace, EndHook&& end_hook,
                                       UnlockHook&& unlock_hook);

    template <class Context, class BeginHook>
    result_t<void> _beginOperationAccess(Context& context, Wait wait, OperationMode mode, BeginHook&& begin_hook);

    template <class Context, class LockHook, class UnlockHook, class BeginHook>
    result_t<void> _beginOperationAccess(Context& context, Wait wait, OperationMode mode, LockHook&& lock_hook,
                                         UnlockHook&& unlock_hook, BeginHook&& begin_hook,
                                         const OperationRuntime* interval = nullptr,
                                         bool use_slave_preparation_wait  = false);

    template <class Context, class BeginHook>
    result_t<void> _beginOperationAccess(Context& context, uint32_t timeout_ms, OperationMode mode, BeginHook&& hook)
    {
        if (timeout_ms == types::TIMEOUT_FOREVER) {
            return _beginOperationAccess(context, Wait{WaitForever{}}, mode, std::forward<BeginHook>(hook));
        }
        return _beginOperationAccess(context, Wait{WaitFor::ms(timeout_ms)}, mode, std::forward<BeginHook>(hook));
    }

    template <class Context, class EndHook>
    result_t<void> _endOperationAccess(Context& context, uint32_t timeout_ms, EndHook&& end_hook);

    template <class Context, class EndHook, class UnlockHook>
    result_t<void> _endOperationAccess(Context& context, uint32_t timeout_ms, EndHook&& end_hook,
                                       UnlockHook&& unlock_hook);

    template <class Context, class EndHook, class UnlockHook>
    EndResult _endTransferAccess(Context& context, EndHook&& end_hook, UnlockHook&& unlock_hook);
    template <class Context, class EndHook>
    EndResult _endTransferAccess(Context& context, EndHook&& end_hook);

    bool _inOperationAccess() const
    {
        return _operation_active;
    }

    IBus* _bus             = nullptr;
    bool _operation_active = false;
    // True when the last release of the bus access lock failed, so the lock
    // may still be held. A handle-bound accessor must then keep its registry
    // gate entered: the bus cannot be safely closed under a held lock.
    bool _access_unlock_failed = false;
    // Valid only when bound through a registry handle. `_bus` is then set
    // only between a successful registry enterAccess and the matching
    // leaveAccess.
    BusHandleToken _handle{};
    // Empty unless the accessor co-owns its bus (constructed from a
    // shared_ptr). Pins the bus lifetime; `_bus` aliases `_owner.get()`.
    std::shared_ptr<IBus> _owner{};
    // nullptr unless this accessor is one half of a combined accessor (see
    // lockPeer() above).
    IAccessor* _lock_peer = nullptr;

private:
    friend class detail::ScopedReceiptInterval;
    const OperationRuntime* _receipt_interval = nullptr;
};

namespace detail {
// The remote protocol owns an interval beginning at receipt, rather than at
// local acquisition. Preserve that cap without changing the public lock wait.
class ScopedReceiptInterval {
public:
    ScopedReceiptInterval(IAccessor& accessor, const OperationRuntime& interval)
        : _accessor{accessor}, _previous{accessor._receipt_interval}
    {
        _accessor._receipt_interval = &interval;
    }
    ~ScopedReceiptInterval()
    {
        _accessor._receipt_interval = _previous;
    }
    ScopedReceiptInterval(const ScopedReceiptInterval&)            = delete;
    ScopedReceiptInterval& operator=(const ScopedReceiptInterval&) = delete;

    static void rebase(IAccessor& accessor, OperationRuntime& runtime, uint64_t start, Wait budget)
    {
        const auto* receipt = accessor._receipt_interval;
        runtime.started_us  = receipt != nullptr ? receipt->started_us : start;
        runtime.budget      = receipt != nullptr ? receipt->budget : budget;
    }

private:
    IAccessor& _accessor;
    const OperationRuntime* _previous;
};
}  // namespace detail

//-------------------------------------------------------------------------
/*!
  @brief Abstract base for a communication bus.

  Instances are obtained via `hal.<KIND>.acquire(cfg)` on a `Hal` facade
  (e.g. `DefaultHal.I2C.acquire(cfg)`) — see the per-kind headers' file docs
  for the entry-point story.

  `getBusKind()` delegates to `IBusConfig` (single source of truth).
  Only one virtual call (`getConfig()`) is needed; derived classes do
  not override `getBusKind()` because the kind is already forwarded
  into `IBusConfig` by their constructor.
 */
struct IBus {
public:
    virtual ~IBus()                                 = default;
    virtual const IBusConfig& getConfig(void) const = 0;
    /*!
      @brief Master or slave instance. Slave bus bases override this.

      The registry checks it so a factory cannot publish a slave bus under a
      master handle (or the reverse) of the same kind.
     */
    virtual BusRole busRole(void) const
    {
        return BusRole::Master;
    }
    void bindLocalResources(const LocalResourceContext& resources)
    {
        _local_resources = resources;
    }

protected:
    template <class Config>
    static constexpr Config makeUnconfiguredAccessConfig()
    {
        return detail::AccessConfigFactory::unconfigured<Config>();
    }

public:
    const LocalResourceContext& localResourceContext(void) const
    {
        return localResources();
    }
    //! True when resources were bound to this bus (every initialized local
    //! bus). A bus with none (a remote proxy, for one) reports the default
    //! Hal's from localResourceContext(), which are not its device's.
    bool hasBoundLocalResources(void) const
    {
        return _local_resources.valid();
    }
    types::bus_kind_t getBusKind(void) const;

    // IBus initialization is intentionally NOT part of this abstract
    // interface. Each kind has one portable config, while a concrete provider
    // may additionally accept native::borrowed/managed policy arguments.
    // Those overloads cannot be represented by one kind-generic virtual init;
    // direct concrete/facade buses therefore declare non-virtual init methods.
    // The result_t return matches other fallible public commands, so callers
    // use `if (auto r = bus.init(cfg); !r.has_value()) ...` uniformly.

    // Backend query API. These describe HOW the bus is
    // currently driven, so a holder can react to a hot-swap (e.g. a
    // hardware->software downgrade when a controller is reassigned). They
    // are non-pure with safe defaults: any bus that has not opted into the
    // swappable-backend model answers "software / no controller / unknown
    // ceiling / never swapped", which never misleads a caller into assuming
    // hardware guarantees. The runtime facade forwards these to its live
    // backend so the answers track swaps.

    /*!
      @brief Whether this bus is driven by hardware or software right now.

      Defaults to `Software` (the safe answer: an un-migrated bus never
      claims hardware it does not have).
     */
    virtual types::backend_kind_t backendKind(void) const;

    /*!
      @brief Stable static-storage name of the concrete backend implementation currently driving this bus.

      Overrides MUST return a NUL-terminated string with static storage duration
      (typically a string literal) so callers and facade mirrors may hold the
      pointer safely across backend swaps and handle close.
     */
    virtual const char* backendName(void) const;

    /*!
      @brief Identifier of the hardware controller backing this bus, or -1.

      -1 = no dedicated controller (software backend, or a kind that does
      not participate in HW allocation). For hardware backends this is the
      peripheral index (e.g. an I2C port number).
     */
    virtual int8_t controllerId(void) const;

    /*!
      @brief Upper frequency the current backend can sustain, in Hz; 0 = unknown.

      Lets a holder notice a capability drop after a downgrade to software
      (declare the ceiling rather than silently slow down).
     */
    virtual uint32_t maxFrequency(void) const;

    /*!
      @brief Most recently applied effective bus clock or rate in Hz; 0 = not yet applied, reset, or unknown.

      Reset to 0 when the backend tears down or removes its active device configuration.
     */
    virtual uint32_t effectiveFrequency(void) const;

    /*!
      @brief Monotonic counter bumped on every backend swap (poll baseline).

      A holder that cached `backendKind()` / `maxFrequency()` detects a
      change by comparing this against a previously read value -- no
      callback needed. Stays 0 for buses that never swap.
     */
    virtual uint32_t backendGeneration(void) const;

    /*!
      @brief Allocation-free snapshot of this exact Bus instance generation.

      The returned value is independent of the Bus lifetime. A facade backend
      swap affects only later snapshots; previously returned values do not
      change.
     */
    virtual BusCapabilities capabilities(void) const;

    /*! @brief Return whether this bus has been quarantined as broken. */
    virtual bool isBroken(void) const
    {
        return _access_broken.load(std::memory_order_acquire);
    }

protected:
    /*! @brief Close a directly owned bus and release its backend resources. */
    [[nodiscard]] result_t<void> close(void);

    /*!
      @brief Provider teardown hook with mutation classification.

      Providers that own resources override this hook. The default succeeds
      for resource-free proxies and test doubles.
     */
    virtual CloseOutcome closeBackend(void);

    /*!
      @brief Internal direct-init lifecycle gate.

      A successfully closed directly constructed facade may be initialized
      again. Registry-bound facades are final once closed, and a facade whose
      teardown is in progress or quarantined cannot be reinitialized.
     */
    bool initializationAllowed(bool registry_bound) const;
    bool registryBound(void) const
    {
        return _registry_bound.load(std::memory_order_acquire);
    }
    // For a bus that resolves pins: initializationAllowed (INVALID_STATE),
    // plus whether the domain behind its resources (the bound ones, else the
    // default Hal's) accepts a local bus now (LocalResourceContext::usable).
    // A bus that resolves no pin checks initializationAllowed alone.
    result_t<void> checkInitialization(bool registry_bound) const;
    result_t<void> markInitializationSucceeded(bool registry_bound);
    static CloseOutcome closeOwnedBackend(IBus& backend)
    {
        return backend.closeWithOutcome();
    }
    void quarantineLifecycleAfterPartialTeardown(void)
    {
        _close_state.store(CloseState::Quarantined, std::memory_order_release);
    }
    bool accessLifecycleOpen(void) const
    {
        return _close_state.load(std::memory_order_acquire) == CloseState::Open;
    }
    bool accessLifecycleClosed(void) const
    {
        return _close_state.load(std::memory_order_acquire) == CloseState::Closed;
    }
    virtual result_t<void> tryAcquireCloseBarrier(void);
    virtual result_t<void> releaseCloseBarrier(void);

    const LocalResourceContext& localResources(void) const
    {
        return _local_resources.valid() ? _local_resources : defaultLocalResources();
    }

private:
    friend class GlobalBusRegistry;
    friend struct IHalBackend;
    void markRegistryBound(void)
    {
        _registry_bound.store(true, std::memory_order_release);
    }
    CloseOutcome closeWithOutcome(void);
    LocalResourceContext _local_resources;
    // Use a natural-width atomic.  Xtensa LX106 does not provide the byte CAS
    // helper (`__atomic_compare_exchange_1`) in its default Arduino link, while
    // close arbitration requires compare_exchange to remain lock-free and
    // allocation-free on every supported target.
    enum class CloseState : uint32_t { Open, Closing, Quarantined, Closed };
    std::atomic<CloseState> _close_state{CloseState::Open};
    std::atomic<bool> _registry_bound{false};

protected:
    /*!
      @brief Internal lock seam used by concrete Accessor lifecycles.

      This is deliberately not a public low-level access API. Concrete
      Accessors establish typed operation context before acquiring it and
      always pair it with `releaseAccessLock` during rollback or close.
     */
    virtual result_t<void> acquireAccessLock(IAccessor& owner, uint32_t timeout_ms = types::TIMEOUT_FOREVER);
    virtual result_t<void> releaseAccessLock(IAccessor& owner);

    // Finite preparation allowance for slave backends without a tighter bound.
    // 100 ms leaves several scheduler ticks for internal work on the usual RTOS configurations.
    virtual WaitFor _slavePreparationWait() const
    {
        return WaitFor::ms(100);
    }

    /*!
      @brief Access-poison for an unknown lock state (a mutex unlock failed).

      New Access begins are refused while set. Persistent until a successful
      `close()` + re-init on a directly constructed facade -- the same
      until-close/re-init contract backend-specific broken fences follow --
      because the close barrier re-proves every covered mutex before the
      Closed -> Open transition clears it.
     */
    bool accessBroken() const
    {
        return _access_broken.load(std::memory_order_acquire);
    }
    void markAccessBroken()
    {
        _access_broken.store(true, std::memory_order_release);
    }

    void markWireStuck();
    void resetWireState();
    result_t<void> recoverAccess(OperationRuntime& runtime);
    virtual result_t<void> recoverAccessBackend(const OperationRuntime& runtime);
    static result_t<void> recoverAccessOn(IBus& backend, const OperationRuntime& runtime)
    {
        return backend.recoverAccessBackend(runtime);
    }

    // Must be called under the bus access lock or before the backend is published
    // to a facade, so shareEffectiveFrequencyOn() cannot race a concurrent write.
    void recordEffectiveFrequency(uint32_t hz)
    {
        _effective_frequency.store(hz, std::memory_order_release);
        if (auto* sink = _effective_frequency_sink.load(std::memory_order_acquire)) {
            sink->store(hz, std::memory_order_release);
        }
    }
    static void shareEffectiveFrequencyOn(IBus& backend, std::atomic<uint32_t>* sink)
    {
        backend._effective_frequency_sink.store(sink, std::memory_order_release);
        if (sink != nullptr) {
            sink->store(backend.effectiveFrequency(), std::memory_order_release);
        }
    }

    runtime::Mutex _mutex;             // always embedded; backs the Access lock
    IAccessor* _lock_owner = nullptr;  // nullptr = not currently locked
    std::atomic<void*> _lock_task{nullptr};

private:
    friend struct IAccessor;
    std::atomic<bool> _access_broken{false};
    std::atomic<uint32_t> _effective_frequency{0};
    std::atomic<std::atomic<uint32_t>*> _effective_frequency_sink{nullptr};
    // Bit 0 is the unusable state. The generation protects a new failure
    // from being cleared by a recovery on another channel already in flight.
    std::atomic<uint32_t> _wire_state{0};
};

template <class Context, class EndHook, class UnlockHook>
EndResult IAccessor::_endTransferAccess(Context& context, EndHook&& end_hook, UnlockHook&& unlock_hook)
{
    if (!_operation_active) {
        return EndResult::failure(error::error_t::INVALID_STATE, EndState::NotRun);
    }
    context.runtime.beginClose();
    context.runtime.ending       = EndState::Unknown;
    context.runtime.ending_error = error::error_t::OK;
    context.runtime.stage        = TransferStage::Unknown;
    auto ended                   = detail::combineEndResults(end_hook(context), context.runtime.peer_end);
    // Publish before releasing ownership so the next Access sees the failure
    // before it can perform I/O. The completed data transfer is safe to keep.
    if (ended.ending() == EndState::Stuck) _bus->markWireStuck();
    _operation_active     = false;
    auto unlocked         = unlock_hook();
    _access_unlock_failed = !unlocked.has_value();
    if (!unlocked.has_value()) {
        const auto unlock_end = EndResult::failure(error::error_t::OK, EndState::Stuck, unlocked.error());
        context.runtime.state |= OperationStateFlags::Broken;
        _bus->markAccessBroken();
        return detail::combineEndResults(ended, unlock_end);
    }
    return ended;
}
template <class Context, class EndHook>
EndResult IAccessor::_endTransferAccess(Context& context, EndHook&& end_hook)
{
    return _endTransferAccess(context, std::forward<EndHook>(end_hook), [&] { return _bus->releaseAccessLock(*this); });
}

template <class Context, class BeginHook>
result_t<void> IAccessor::_beginSlaveOperationAccess(Context& context, BeginHook&& begin_hook)
{
    // Another listening period holds the lock until its owner stops reception, so try once.
    return _beginOperationAccess(
        context, WaitFor::us(0), OperationMode::Slave,
        [&](uint32_t timeout_ms) -> result_t<void> {
            auto locked = _bus->acquireAccessLock(*this, timeout_ms);
            if (!locked.has_value() && locked.error() == error::error_t::TIMEOUT_ERROR) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            return locked;
        },
        [&] { return _bus->releaseAccessLock(*this); }, std::forward<BeginHook>(begin_hook), nullptr, true);
}

template <class Context, class EndHook>
EndResult IAccessor::_endSlaveOperationAccess(Context& context, Wait frame_grace, EndHook&& end_hook)
{
    return _endSlaveOperationAccess(context, frame_grace, std::forward<EndHook>(end_hook),
                                    [&] { return _bus->releaseAccessLock(*this); });
}

template <class Context, class EndHook, class UnlockHook>
EndResult IAccessor::_endSlaveOperationAccess(Context& context, Wait frame_grace, EndHook&& end_hook,
                                              UnlockHook&& unlock_hook)
{
    if (!_operation_active) {
        return EndResult::failure(error::error_t::INVALID_STATE, EndState::NotRun);
    }
    if (!detail::waitFitsMilliseconds(frame_grace)) {
        return EndResult::failure(error::error_t::UNSUPPORTED, EndState::NotRun);
    }
    context.runtime.beginClose();
    context.runtime.ending       = EndState::Unknown;
    context.runtime.ending_error = error::error_t::OK;
    context.runtime.stage        = TransferStage::Unknown;

    OperationRuntime close_budget;
    close_budget.begin(service::sharedNowUs(), frame_grace, OperationMode::Slave);
    close_budget.beginClose();

    EndResult ended = end_hook(context, close_budget);
    if (ended.ending() == EndState::Stuck) {
        context.runtime.state |= OperationStateFlags::Broken;
        _bus->markAccessBroken();
    }
    _operation_active     = false;
    auto unlocked         = unlock_hook();
    _access_unlock_failed = !unlocked.has_value();
    if (!unlocked.has_value()) {
        const auto unlock_end = EndResult::failure(error::error_t::OK, EndState::Stuck, unlocked.error());
        context.runtime.state |= OperationStateFlags::Broken;
        _bus->markAccessBroken();
        return detail::combineEndResults(ended, unlock_end);
    }
    return ended;
}

template <class Context, class BeginHook>
result_t<void> IAccessor::_beginOperationAccess(Context& context, Wait wait, OperationMode mode, BeginHook&& begin_hook)
{
    return _beginOperationAccess(
        context, wait, mode, [&](uint32_t remaining_ms) { return _bus->acquireAccessLock(*this, remaining_ms); },
        [&] { return _bus->releaseAccessLock(*this); }, std::forward<BeginHook>(begin_hook));
}

template <class Context, class LockHook, class UnlockHook, class BeginHook>
result_t<void> IAccessor::_beginOperationAccess(Context& context, Wait wait, OperationMode mode, LockHook&& lock_hook,
                                                UnlockHook&& unlock_hook, BeginHook&& begin_hook,
                                                const OperationRuntime* interval, bool use_slave_preparation_wait)
{
    if (_operation_active) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    _access_unlock_failed = false;
    if constexpr (std::is_base_of_v<IWaitAccessConfig, std::decay_t<decltype(context.config)>>) {
        LHAL_ASSERT(context.config.configured(), "accessor has no valid configuration (setConfig() first)");
        if (!context.config.configured()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
    }
    LHAL_ASSERT(_bus != nullptr, "accessor is not bound to a bus (bind() it first)");
    if (_bus == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // The acquisition needs only its start and its budget. An unbounded one
    // has no deadline to measure, so it reads no clock.
    const Wait acquisition_budget = interval != nullptr ? interval->budget : wait;
    const bool bounded            = !acquisition_budget.forever();
    const uint64_t acquisition_started_us =
        interval != nullptr ? interval->started_us : (bounded ? service::sharedNowUs() : 0);
    if (!detail::waitFitsMilliseconds(acquisition_budget) ||
        (_receipt_interval != nullptr && !detail::waitFitsMilliseconds(_receipt_interval->budget))) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_bus->isBroken()) {
        context.runtime.state |= OperationStateFlags::Broken;
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }

    // The budget is unbounded until the lock is held, and started_us is read
    // only against a bounded budget: it is stamped below, once per path.
    context.runtime.begin(0, WaitForever{}, mode);
    context.runtime.stage = TransferStage::Lock;
    auto lock_ms          = types::TIMEOUT_FOREVER;
    if (bounded) {
        lock_ms =
            detail::waitMilliseconds(remainingWait(acquisition_budget, acquisition_started_us, service::sharedNowUs()));
    }
    if (_receipt_interval != nullptr) {
        const auto receipt_ms = remainingTimeout(*_receipt_interval, service::sharedNowUs());
        if (receipt_ms == 0) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        if (lock_ms == types::TIMEOUT_FOREVER || receipt_ms < lock_ms) lock_ms = receipt_ms;
    }
    auto locked = lock_hook(lock_ms);
    if (!locked.has_value()) {
        return locked;
    }
    auto roll_back = [&](error::error_t status) -> result_t<void> {
        auto unlocked = unlock_hook();
        if (!unlocked.has_value()) {
            _access_unlock_failed = true;
            context.runtime.state |= OperationStateFlags::Broken;
            context.runtime.ending       = EndState::Stuck;
            context.runtime.ending_error = unlocked.error();
            _bus->markAccessBroken();
        }
        return lhal::v2::make_unexpected(status);
    };
    if (_bus->isBroken()) {
        context.runtime.state |= OperationStateFlags::Broken;
        return roll_back(error::error_t::INVALID_STATE);
    }
    if (_receipt_interval != nullptr && remainingTimeout(*_receipt_interval, service::sharedNowUs()) == 0) {
        return roll_back(error::error_t::TIMEOUT_ERROR);
    }
    // An implicit slave start gets a separate backend budget after the lock.
    // Explicit waits share their deadline with backend preparation. An
    // unbounded local acquisition leaves the unbounded budget set above: the
    // recovery and the begin hook then have no deadline to measure, and the
    // rebase below stamps the start of the Access.
    if (bounded || use_slave_preparation_wait || _receipt_interval != nullptr) {
        const auto now             = service::sharedNowUs();
        context.runtime.started_us = now;
        context.runtime.budget     = use_slave_preparation_wait
                                         ? _bus->_slavePreparationWait()
                                         : remainingWait(acquisition_budget, acquisition_started_us, now);
        if (_receipt_interval != nullptr) {
            context.runtime.budget =
                detail::shorterWait(context.runtime.budget, remainingWait(*_receipt_interval, now));
        }
    }
    auto recovered = _bus->recoverAccess(context.runtime);
    if (!recovered.has_value()) return roll_back(recovered.error());

    context.runtime.stage = TransferStage::Begin;
    auto begun            = begin_hook(context);
    if (!begun.has_value()) {
        if (context.runtime.ending == EndState::Stuck) _bus->markWireStuck();
        return roll_back(begun.error());
    }
    // Local I/O has no Access-wide deadline. Retain only the received
    // protocol admission cap where an older peer supplied one.
    // Local observers use the post-lock start even for unbounded Access.
    // A receipt already supplies its own timestamp.
    detail::ScopedReceiptInterval::rebase(*this, context.runtime, _receipt_interval ? 0 : service::sharedNowUs(),
                                          WaitForever{});
    context.runtime.stage = TransferStage::Unknown;
    context.runtime.state |= OperationStateFlags::BackendStarted;
    _operation_active = true;
    return {};
}

template <class Context, class EndHook>
result_t<void> IAccessor::_endOperationAccess(Context& context, uint32_t timeout_ms, EndHook&& end_hook)
{
    return _endOperationAccess(context, timeout_ms, std::forward<EndHook>(end_hook),
                               [&] { return _bus->releaseAccessLock(*this); });
}

template <class Context, class EndHook, class UnlockHook>
result_t<void> IAccessor::_endOperationAccess(Context& context, uint32_t timeout_ms, EndHook&& end_hook,
                                              UnlockHook&& unlock_hook)
{
    if (!_operation_active) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    context.runtime.beginClose();
    // Slave lifecycles retain their separately chosen close budget. Keep the
    // Access origin immutable and pass this stack-owned budget down explicitly.
    OperationRuntime close_budget;
    const Wait wait = timeout_ms == types::TIMEOUT_FOREVER ? Wait{WaitForever{}} : Wait{WaitFor::ms(timeout_ms)};
    close_budget.begin(service::sharedNowUs(), wait, OperationMode::Slave);
    close_budget.beginClose();
    auto ended = [&] {
        if constexpr (std::is_invocable_v<EndHook, Context&, const OperationRuntime&>) {
            return end_hook(context, close_budget);
        } else {
            return end_hook(context);
        }
    }();
    _operation_active     = false;
    auto unlocked         = unlock_hook();
    _access_unlock_failed = !unlocked.has_value();
    if (!unlocked.has_value()) {
        context.runtime.ending       = EndState::Stuck;
        context.runtime.ending_error = unlocked.error();
        context.runtime.state |= OperationStateFlags::Broken;
        _bus->markAccessBroken();
    }
    if (!ended.has_value()) {
        return detail::accessEndResult(ended);
    }
    return detail::accessEndResult(unlocked);
}

//-------------------------------------------------------------------------
/*!
  @brief RAII helper that wraps an accessor's `beginAccess` / `endAccess`.

  Templated on the concrete accessor type so its own `beginAccess` / `endAccess`
  lifecycle is called by static dispatch. `IAccessor` intentionally has no
  type-erased lifecycle because it cannot carry a bus-kind `OperationContext`.
  Use CTAD:
  `ScopedAccess guard{tx_accessor};` deduces the accessor type. Slave
  accessors use `startListening()` / `stopListening(frame_grace)` and are
  intentionally excluded from `ScopedAccess`. Call `finish()`
  to observe the result. The destructor closes an active Access and discards
  the result. For asynchronous SPI TX, declare buffers and Sources before
  the guard or call `finish()` while they are still alive.

  Sugar methods borrow an already-active Access instead of opening a nested
  one. Both move and copy are deleted because the scope is not meant to
  outlive its lexical block. Use `has_value()` to check whether the guard
  owns an active Access. The check is explicit. `error()` reports the
  acquisition result, and `finish()` reports the result of closing the Access.
  A refused close leaves the guard responsible while the accessor remains in Access.
 */
template <class Accessor>
class ScopedAccess {
public:
    template <class A = Accessor,
              std::enable_if_t<std::is_same_v<decltype(std::declval<A&>().endAccess()), result_t<void>>, int> = 0>
    explicit ScopedAccess(Accessor& accessor) : _accessor{&accessor}
    {
        captureBegin(_accessor->beginAccess());
    }
    template <class A = Accessor,
              std::enable_if_t<std::is_same_v<decltype(std::declval<A&>().endAccess()), result_t<void>>, int> = 0>
    ScopedAccess(Accessor& accessor, Wait wait) : _accessor{&accessor}
    {
        captureBegin(_accessor->beginAccess(wait));
    }
    ~ScopedAccess()
    {
        if (_accessor != nullptr) {
            (void)_accessor->endAccess();
        }
    }
    ScopedAccess(const ScopedAccess&)            = delete;
    ScopedAccess& operator=(const ScopedAccess&) = delete;
    ScopedAccess(ScopedAccess&&)                 = delete;
    ScopedAccess& operator=(ScopedAccess&&)      = delete;

    result_t<void> finish()
    {
        if (_accessor == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        auto ended = detail::accessEndResult(_accessor->endAccess());
        if (!stillInAccess(*_accessor, 0)) {
            _accessor = nullptr;
        }
        return ended;
    }

    /*! @brief Check whether this guard still owns the Access it acquired. */
    bool has_value() const
    {
        return _accessor != nullptr;
    }
    /*! @brief Return the acquisition error (always negative), or OK if acquisition succeeded. */
    lhal::v2::error::error_t error(void) const
    {
        return _error;
    }

private:
    template <class A>
    static auto stillInAccess(A& accessor, int) -> decltype(static_cast<bool>(accessor.inAccess()))
    {
        return static_cast<bool>(accessor.inAccess());
    }

    // Lifecycle-only types can still use the guard with the original close behavior.
    static bool stillInAccess(Accessor&, long)
    {
        return false;
    }

    void captureBegin(const result_t<void>& result)
    {
        if (!result.has_value()) {
            _error    = detail::accessFailureCode(result.error());
            _accessor = nullptr;
        }
    }

    Accessor* _accessor             = nullptr;
    lhal::v2::error::error_t _error = lhal::v2::error::error_t::OK;
};

/*!
  @brief Non-owning bus reference registry (slot -> bus).

  This is NOT the entry point for obtaining a bus — that is
  `hal.<KIND>.acquire(cfg)`. `BusGroup` is a utility for upper layers
  (board-support packages) that want to publish slot-numbered wiring.

  A board-support layer can keep a separate `BusGroup` to publish
  references to the buses it already owns.

  @code
  static lhal::v2::spi::Bus spi_bus;
  static lhal::v2::spi::BusGroup buses;
  auto published = buses.addBus(&spi_bus, 1);
  if (!published.has_value()) {
      // Report published.error().
      return;
  }
  auto* bus = buses.getBus(1);  // nullptr for an empty slot
  @endcode

  - **Aliasing is natural**: registering the SAME pointer in several
    slots expresses "slot 1 (SD) and slot 2 (LCD) are one physical
    bus". The registry stores references, not instances, so nothing
    special is needed.
  - **Slot meanings belong to the upper layer** (a board-support
    package names its slots with constants); the HAL only provides the
    table.
  - **Lifetime rule**: registered buses should have static storage
    duration; call `removeBus` before destroying or `close()`-ing a
    registered bus. The registry never deletes.
  - Registration is a startup-time operation; afterwards the table is
    treated as read-only (no locking), like `GPIOGroup`.
 */
template <typename BusT>
class BusGroup {
public:
    /*! @brief Fixed slot count (a few pointers per kind). */
    static constexpr size_t kSlotCount = 8;

    constexpr BusGroup() noexcept = default;

    BusGroup(const BusGroup&)            = delete;
    BusGroup& operator=(const BusGroup&) = delete;
    BusGroup(BusGroup&&)                 = delete;
    BusGroup& operator=(BusGroup&&)      = delete;

    /*!
      @brief Publish `bus` at `slot`.

      Rejected (`INVALID_ARGUMENT`) when `bus == nullptr`,
      `slot >= kSlotCount`, or the slot is already in use. The same
      bus MAY occupy several slots (aliasing).
     */
    [[nodiscard]] result_t<void> addBus(BusT* bus, size_t slot)
    {
        if (bus == nullptr || slot >= kSlotCount || _slots[slot] != nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        _slots[slot] = bus;
        return {};
    }

    /*!
      @brief Withdraw the registration at `slot`.

      Rejected when `slot >= kSlotCount` or the slot is empty. Only the
      table entry is cleared — the bus object is untouched.
     */
    [[nodiscard]] result_t<void> removeBus(size_t slot)
    {
        if (slot >= kSlotCount || _slots[slot] == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        _slots[slot] = nullptr;
        return {};
    }

    /*! @brief Bus registered at `slot`, or `nullptr` (empty / out of range). */
    BusT* getBus(size_t slot) const
    {
        return slot < kSlotCount ? _slots[slot] : nullptr;
    }

    bool hasBus(size_t slot) const
    {
        return getBus(slot) != nullptr;
    }

private:
    BusT* _slots[kSlotCount] = {};
};

namespace detail {
/*!
  @brief Run `body` bracketed by `begin` / `end` with the shared
         release-error policy.

  Used by backend replacement. A `begin` failure returns immediately.
  Once `begin` succeeds, `end` always runs. Prefer a `body` error, otherwise
  report a failed `end` so callers can observe an unsuccessful unlock.

  All three callables return a `result_t`; the body's result type is
  the call's result type.
 */
template <typename BeginFn, typename BodyFn, typename EndFn>
auto guardedResult(BeginFn&& begin, BodyFn&& body, EndFn&& end) -> decltype(body())
{
    auto b = begin();
    if (!b.has_value()) {
        return lhal::v2::make_unexpected(b.error());
    }
    auto result = body();
    auto e      = end();
    if (!result.has_value()) {
        return result;
    }
    if (!e.has_value()) {
        return lhal::v2::make_unexpected(e.error());
    }
    return result;
}

}  // namespace detail

}  // namespace lhal::v2::bus

#endif
