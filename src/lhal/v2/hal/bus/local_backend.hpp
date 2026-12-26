// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_LOCAL_BACKEND_HPP_
#define LHAL_BUS_LOCAL_BACKEND_HPP_

#include "./allocation_core.hpp"
#include "./hal_backend.hpp"
#include "./managed_bus.hpp"
#include "../resource_domain.hpp"

#include <atomic>
#include <new>

/*!
  @namespace lhal::v2::bus
  @brief LocalBackend: the local (on-device) IHalBackend implementation.
 */
namespace lhal::v2::bus {

//-------------------------------------------------------------------------
/*!
  @brief Type-erased local provider for portable acquisition.

  A provider is registered independently of a config's concrete C++ type.
  It validates registry hits with the kind Traits and builds a ready backend
  on misses. Provider objects are borrowed and must outlive LocalBackend.
 */
struct ILocalPortableProvider {
    virtual types::bus_kind_t kind(void) const                                                  = 0;
    virtual ResourceKey identityFromConfig(const IBusConfig& cfg) const                         = 0;
    virtual bool configCompatible(const IBusConfig& current, const IBusConfig& requested) const = 0;
    /*!
      @brief Reject malformed wiring (e.g. a pin below `-1` or one pin of a pair)
             before claiming any fixed framework resource or touching a driver.
     */
    virtual bool validPortableWiring(const IBusConfig& cfg) const
    {
        (void)cfg;
        return true;
    }
    virtual result_t<std::unique_ptr<IBus>> createFacade(const LocalResourceContext& resources,
                                                         const IBusConfig& cfg) const = 0;
    /*!
      @brief The native resource the bus for `cfg` would use without being told.

      Invalid (the default) when the provider's buses use nothing a native
      policy could also name. Otherwise it is the identity that policy
      interns for the same resource, and the backend claims it before the
      registry is asked, so the two paths can never hold one resource twice.
     */
    virtual NativeIdentity fixedNativeIdentity(const IBusConfig& cfg) const
    {
        (void)cfg;
        return {};
    }
    virtual ~ILocalPortableProvider() = default;
};

/*!
  @brief Traits adapter for a selected variant's portable backend factory.

  `Factory` receives only the kind-level config and returns an initialized
  backend. The adapter wraps it in the kind's runtime facade so all providers
  publish the same public bus type in the global registry.
 */
template <class Traits>
class LocalPortableProvider : public ILocalPortableProvider {
public:
    using KindIBus   = typename Traits::IBus;
    using KindConfig = typename Traits::IBusConfig;
    using BusType    = typename Traits::BusType;
    using Factory    = result_t<std::unique_ptr<KindIBus>> (*)(const LocalResourceContext&, const KindConfig&);
    using IdentityFn = NativeIdentity (*)(const KindConfig&);

    explicit LocalPortableProvider(Factory factory, IdentityFn fixed_native = nullptr)
        : _factory{factory}, _fixed_native{fixed_native}
    {
    }

    types::bus_kind_t kind(void) const override
    {
        return Traits::KIND;
    }

    ResourceKey identityFromConfig(const IBusConfig& cfg) const override
    {
        return Traits::identityFromConfig(static_cast<const KindConfig&>(cfg));
    }

    bool configCompatible(const IBusConfig& current, const IBusConfig& requested) const override
    {
        return Traits::configCompatible(static_cast<const KindConfig&>(current),
                                        static_cast<const KindConfig&>(requested));
    }

    bool validPortableWiring(const IBusConfig& cfg) const override
    {
        return checkWiring<Traits>(static_cast<const KindConfig&>(cfg), 0);
    }

    result_t<std::unique_ptr<IBus>> createFacade(const LocalResourceContext& resources,
                                                 const IBusConfig& cfg) const override
    {
        if (_factory == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
        }
        // Allocate the facade before the backend starts its driver: an
        // allocation failure afterwards would have to undo the driver.
        std::unique_ptr<BusType> facade{new (std::nothrow) BusType()};
        if (!facade) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        facade->bindLocalResources(resources);
        auto made = _factory(resources, static_cast<const KindConfig&>(cfg));
        if (!made.has_value()) {
            return lhal::v2::make_unexpected(made.error());
        }
        if (!made.value()) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto adopted = facade->adoptPortableBackend(std::move(made.value()), static_cast<const KindConfig&>(cfg));
        if (!adopted.has_value()) {
            return lhal::v2::make_unexpected(adopted.error());
        }
        return std::unique_ptr<IBus>{std::move(facade)};
    }

    NativeIdentity fixedNativeIdentity(const IBusConfig& cfg) const override
    {
        if (_fixed_native == nullptr) {
            return {};
        }
        return _fixed_native(static_cast<const KindConfig&>(cfg));
    }

private:
    template <class T>
    static auto checkWiring(const KindConfig& cfg, int) -> decltype(T::nativeWiring(cfg), bool{})
    {
        return T::nativeWiring(cfg) != NativeWiring::Invalid;
    }
    template <class T>
    static bool checkWiring(const KindConfig&, long)
    {
        return true;
    }

    Factory _factory         = nullptr;
    IdentityFn _fixed_native = nullptr;
};

//-------------------------------------------------------------------------
/*!
  @brief Extended kind adapter for LocalBackend's logical acquire path.

  Adds facade creation and intent retagging to the base IAllocationKind.
  The AllocationCore only needs IAllocationKind (planning + atomic commit hooks);
  LocalBackend additionally needs to create facades on a logical-acquire
  miss and retag intents on a hit.
 */
struct ILocalKindAdapter : public IAllocationKind {
    /*!
      @brief Create a new facade with software backend for a logical miss.

      The `req.config` points to the kind-specific `LogicalBusConfig` (borrowed).
      Concrete adapters cast it to the correct type and call the software factory.
     */
    virtual result_t<std::unique_ptr<IBus>> createLogicalFacade(const AllocationRequest& req) const = 0;

    /*!
      @brief Re-tag the acquire intent on an existing bus (logical hit).

      A re-acquire of the same wiring with a different intent updates the bus's
      recorded intent for the next `commitBuses(wait)` resolution.
     */
    virtual void retagIntent(IBus& bus, const AllocationRequest& req) = 0;

    /*! @brief Validate a logical acquire before reusing and retagging an existing bus. */
    virtual result_t<void> checkLogicalReuse(const IBus&, const AllocationRequest&) const
    {
        return {};
    }

    /*!
      @brief Access the kind's AllocationCore (null for non-intent kinds).

      Intent-driven kinds (I2C/SPI) return their embedded core; static kinds
      (UART/I2S/PDM) return nullptr. Used by LocalBackend for commitBuses and
      hardwareInUse.
     */
    virtual AllocationCore* allocationCore(void)             = 0;
    virtual const AllocationCore* allocationCore(void) const = 0;

    /*!
      @brief Bind the owning connection's lifetime (see
             `LocalKindAdapter::bindLifetime`). Default: no-op, so adapters
             without lifetime-dependent resources need not implement it.
     */
    virtual void bindLifetime(const std::shared_ptr<void>& lifetime)
    {
        (void)lifetime;
    }

    /*!
      @brief Complete/validate a logical request before interning (pin
             auto-fill for single-element pin domains, early
             `INVALID_ARGUMENT` on mismatch). Default: no-op.

      `logical_config` borrows the kind's `LogicalBusConfig` (type-erased
      here so `IHalBackend::completeLogicalRequest` can call through it
      without knowing the kind); a concrete adapter casts it back.
     */
    virtual result_t<void> completeLogical(void* logical_config) const
    {
        (void)logical_config;
        return {};
    }
};

//-------------------------------------------------------------------------
/*!
  @brief Per-kind adapter template for LocalBackend.

  Implements ILocalKindAdapter (facade creation + intent retag) and the full
  IAllocationKind interface (planning + commit hooks used by AllocationCore).
  Extracted from the former `BusViewBase<Traits>` — the same logic, now owned
  by LocalBackend instead of BusView.

  The AllocationCore is embedded as a member: the adapter IS the kind's
  allocation policy owner. The core is constructed in the adapter's ctor and
  resolves the buses its backend's domain owns in the global registry.

  Traits contract: same as the former BusViewBase Traits — `IBus`, `BusType`,
  `LogicalBusConfig`, `KIND`, `CAPS_HARDWARE`, `applyAdopt`, `fillLogical`,
  `SoftwareBackendFactory` / `HardwareBackendFactory`
  follow the BusViewBase convention: function pointers taking `LogicalBusConfig`.
 */
template <class Traits>
class LocalKindAdapter : public ILocalKindAdapter {
public:
    using KindIBus         = typename Traits::IBus;
    using BusType          = typename Traits::BusType;
    using LogicalBusConfig = typename Traits::LogicalBusConfig;
    using SwFactory        = result_t<KindIBus*> (*)(const LocalResourceContext&, const LogicalBusConfig&);
    using HwFactory        = KindIBus* (*)(const LocalResourceContext&, const LogicalBusConfig&, int8_t controller);

    /*!
      @brief Non-uniform controller topology: the pieces a kind's variant
             supplies when its controllers are NOT interchangeable (e.g. an
             espidf I2C build with an LP_I2C instance).

      Every field is optional and defaults to "uniform, no restriction", so a
      kind that never passes a `Topology` (all existing call sites) keeps the
      original uniform behaviour exactly.
     */
    struct Topology {
        /// Per-controller capability bitmask; nullptr means uniform
        /// (`Traits::CAPS_HARDWARE` for every controller).
        types::backend_caps_t (*controller_caps)(int8_t controller) = nullptr;
        /// Capability bits that require explicit opt-in (see
        /// `IAllocationKind::optInCaps`).
        types::backend_caps_t opt_in = 0;
        /// Validates/auto-fills a logical request before interning (see
        /// `ILocalKindAdapter::completeLogical`); nullptr means no-op.
        result_t<void> (*complete_logical)(LogicalBusConfig&) = nullptr;
        /// Pin-domain membership check (see `IAllocationKind::controllerAcceptsBus`);
        /// nullptr means every controller accepts every wiring.
        bool (*pins_allowed)(const LogicalBusConfig&, int8_t controller) = nullptr;
    };

    LocalKindAdapter(GlobalBusRegistry& registry, uint8_t owner_domain_id, SwFactory sw, HwFactory hw = nullptr,
                     uint8_t hw_capacity = 0, Topology topo = {}, LocalResourceContext resources = {})
        : _sw_factory{sw},
          _hw_factory{hw},
          _capacity{hw_capacity},
          _core{registry, owner_domain_id, *this, hw_capacity},
          _topo{topo},
          _resources{std::move(resources)}
    {
    }

    LocalKindAdapter(const LocalKindAdapter&)            = delete;
    LocalKindAdapter& operator=(const LocalKindAdapter&) = delete;

    void setLocalResources(LocalResourceContext resources)
    {
        _resources = std::move(resources);
    }
    void bindLifetime(const std::shared_ptr<void>& lifetime) override
    {
        _lifetime = lifetime;
    }

    AllocationCore* allocationCore(void) override
    {
        return &_core;
    }
    const AllocationCore* allocationCore(void) const override
    {
        return &_core;
    }

    // --- ILocalKindAdapter ------------------------------------------------

    result_t<std::unique_ptr<IBus>> createLogicalFacade(const AllocationRequest& req) const override
    {
        const auto& logical = *static_cast<const LogicalBusConfig*>(req.config);
        auto resources      = localResources();
        std::unique_ptr<BusType> facade{new (std::nothrow) BusType()};
        if (!facade) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        facade->bindLocalResources(resources);
        if (_sw_factory == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto made = _sw_factory(resources, logical);
        if (!made.has_value()) {
            return lhal::v2::make_unexpected(made.error());
        }
        std::unique_ptr<KindIBus> sw{made.value()};
        if (!sw) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto r = facade->adoptBackend(std::move(sw), logical);
        if (!r.has_value()) {
            return lhal::v2::make_unexpected(r.error());
        }
        return std::unique_ptr<IBus>{std::move(facade)};
    }

    void retagIntent(IBus& bus, const AllocationRequest& req) override
    {
        const auto& logical = *static_cast<const LogicalBusConfig*>(req.config);
        _core.retagIntent(static_cast<BusType&>(bus), logical.intent);
    }

    // --- IAllocationKind --------------------------------------------------

    types::bus_kind_t kind(void) const override
    {
        return Traits::KIND;
    }
    uint8_t controllerCapacity(void) const override
    {
        return _capacity;
    }
    bool hasHardware(void) const override
    {
        return _hw_factory != nullptr;
    }
    IManagedBus& toManaged(IBus& b) const override
    {
        return static_cast<BusType&>(b);
    }
    result_t<void> commitPlaceholder(IManagedBus& mb, const types::AllocationIntent& intent,
                                     uint32_t timeout_ms) const override
    {
        auto& self = static_cast<BusType&>(mb);
        // The resolver only routes a bus here while it is CURRENTLY hardware
        // (AllocationCore's demote step), so the pre-swap controller read
        // below is always the one the swap is about to give up: on a failed
        // rebuild, the rollback factory re-makes hardware on that same
        // controller instead of leaving the bus without a backend.
        const int8_t cur = self.controllerId();
        // A null placeholder is a valid outcome ONLY for a software-less
        // kind (_makePlaceholder() returns null by design there, not by
        // failure). A kind WITH a software factory returning null instead
        // means the build itself failed (e.g. OOM): that must be treated as
        // a swap failure so the rollback factory below runs, rather than
        // silently landing the bus on no backend at all.
        return self.swapBackendWith(
            timeout_ms, /*allow_null=*/_sw_factory == nullptr,
            [&]() -> IBus* { return this->_makePlaceholder(mb, intent); },
            [this, &mb, &intent, cur]() -> IBus* { return this->_makeHardware(mb, intent, cur); });
    }
    result_t<void> commitHardware(IManagedBus& mb, const types::AllocationIntent& intent, int8_t controller,
                                  uint32_t timeout_ms) const override
    {
        auto& self = static_cast<BusType&>(mb);
        // The resolver only routes a bus here once it is off hardware (see
        // commitPlaceholder above -- a same-pass demote runs first), so the
        // rollback factory recreating the placeholder is always correct: for
        // a kind with a software placeholder it rebuilds that backend, and
        // for a software-less kind _makePlaceholder() itself returns null,
        // which is the correct pending fallback.
        return self.swapBackendWith(
            timeout_ms, /*allow_null=*/false, [&]() -> IBus* { return this->_makeHardware(mb, intent, controller); },
            [this, &mb, &intent]() -> IBus* { return this->_makePlaceholder(mb, intent); });
    }
    bool uniformControllers(void) const override
    {
        return _topo.controller_caps == nullptr;
    }
    types::backend_caps_t controllerCaps(int8_t controller) const override
    {
        return _topo.controller_caps != nullptr ? _topo.controller_caps(controller) : Traits::CAPS_HARDWARE;
    }
    types::backend_caps_t optInCaps(void) const override
    {
        return _topo.opt_in;
    }
    bool controllerAcceptsBus(const IManagedBus& bus, const types::AllocationIntent& intent,
                              int8_t controller) const override
    {
        return _topo.pins_allowed != nullptr
                   ? _topo.pins_allowed(static_cast<const BusType&>(bus).logicalConfig(intent), controller)
                   : true;
    }

    // --- ILocalKindAdapter (continued) ------------------------------------

    result_t<void> completeLogical(void* logical_config) const override
    {
        if (_topo.complete_logical == nullptr) {
            return {};
        }
        return _topo.complete_logical(*static_cast<LogicalBusConfig*>(logical_config));
    }

private:
    LocalResourceContext localResources(void) const
    {
        auto resources = _resources;
        if (auto lifetime = _lifetime.lock()) {
            resources.lifetime = std::move(lifetime);
        }
        return resources;
    }

    IBus* _makePlaceholder(IManagedBus& mb, const types::AllocationIntent& intent) const
    {
        auto& self     = static_cast<BusType&>(mb);
        auto resources = localResources();
        if (_sw_factory == nullptr) {
            return nullptr;
        }
        auto made = _sw_factory(resources, self.logicalConfig(intent));
        return made.has_value() ? made.value() : nullptr;
    }

    IBus* _makeHardware(IManagedBus& mb, const types::AllocationIntent& intent, int8_t controller) const
    {
        auto& self     = static_cast<BusType&>(mb);
        auto resources = localResources();
        return _hw_factory != nullptr ? _hw_factory(resources, self.logicalConfig(intent), controller) : nullptr;
    }

    SwFactory _sw_factory = nullptr;
    HwFactory _hw_factory = nullptr;
    uint8_t _capacity     = 0;
    AllocationCore _core;
    Topology _topo{};
    LocalResourceContext _resources;
    std::weak_ptr<void> _lifetime;
};

//-------------------------------------------------------------------------
/*!
  @brief Local backend bound to a co-owned ResourceDomain.

  Implements IHalBackend for the local case. Portable acquire is routed to a
  registered type-erased provider, while the logical path is routed to the
  allocation adapter. Both paths publish facades in the global bus registry
  under the domain's owner domain id.

  The owner domain id and GPIO/Services/Memory dependencies come from the
  injected domain. Per-kind adapters are borrowed from the owning local connection
  state; each allocation adapter owns its AllocationCore, while portable
  provider adapters hold the selected variant factory.
 */
class LocalBackend;

/*!
  @brief Kind-erased slave bus provider registered on `LocalBackend`.
 */
struct ILocalSlaveProvider {
    virtual types::bus_kind_t kind(void) const                                                                    = 0;
    virtual result_t<BusHandleToken> acquire(LocalBackend& backend, const ResourceKey& id, const IBusConfig& cfg) = 0;
    virtual ~ILocalSlaveProvider() = default;
};

class LocalBackend : public IHalBackend {
public:
    LocalBackend(void) = default;
    explicit LocalBackend(const ResourceDomain& domain) : _domain{domain}
    {
    }

    LocalBackend(const LocalBackend&)            = delete;
    LocalBackend& operator=(const LocalBackend&) = delete;

    void registerKind(ILocalKindAdapter& adapter);
    void registerPortableProvider(ILocalPortableProvider& provider);
    void registerSlaveProvider(ILocalSlaveProvider& provider);

    /*!
      @brief Owning registration used by the pull (lazy) path.

      A kind registrar constructs its adapter/provider on first use and hands
      ownership to this backend. A slot already filled (e.g. by a borrowed
      `registerKind` from a test harness) is left untouched and the offered
      object is discarded, so borrowed and lazy registration never conflict.
      The current lifetime binding is applied to a newly adopted adapter.
     */
    void adoptKind(std::unique_ptr<ILocalKindAdapter> adapter);
    void adoptPortableProvider(std::unique_ptr<ILocalPortableProvider> provider);
    void adoptSlaveProvider(std::unique_ptr<ILocalSlaveProvider> provider);

    result_t<void> ensureKindRegistered(types::bus_kind_t kind, KindRegistrationAxis axis,
                                        KindRegistrarFn registrar) override;

    uint8_t ownerDomainId(void) const override
    {
        return _domain.ownerDomainId();
    }

    const ResourceDomain& resourceDomain(void) const
    {
        return _domain;
    }
    const ResourceDomain* localResourceDomain(void) const override
    {
        return &_domain;
    }
    LocalResourceContext localResources(void) const override
    {
        auto resources = _domain.localResources();
        if (auto lifetime = _lifetime.lock()) {
            resources.lifetime = std::move(lifetime);
        }
        return resources;
    }
    void bindLifetime(const std::shared_ptr<void>& lifetime)
    {
        _lifetime = lifetime;
        for (auto& slot : _slots) {
            if (slot.owned_adapter) {
                slot.owned_adapter->bindLifetime(lifetime);
            }
        }
    }

    // --- IHalBackend ------------------------------------------------------

    result_t<BusHandleToken> acquireBusPortable(types::bus_kind_t kind, const ResourceKey& id,
                                                const IBusConfig& cfg) override;

    result_t<BusHandleToken> acquireBusPortableTracked(types::bus_kind_t kind, const ResourceKey& id,
                                                       const IBusConfig& cfg, bool& created) override;

    result_t<BusHandleToken> acquireBusLogical(types::bus_kind_t kind, const ResourceKey& id,
                                               const AllocationRequest& req) override;

    result_t<void> completeLogicalRequest(types::bus_kind_t kind, void* logical_config) override;

    result_t<void> commitBuses(types::bus_kind_t kind, bus::Wait wait) override;

    uint8_t hardwareInUse(types::bus_kind_t kind) const override;

    result_t<int8_t> claimController(types::bus_kind_t kind, const types::AllocationIntent& intent) override;

    result_t<void> releaseClaimedController(types::bus_kind_t kind, int8_t controller) override;

    result_t<BusHandleToken> acquireSlaveBus(types::bus_kind_t kind, const ResourceKey& id,
                                             const IBusConfig& cfg) override;

private:
    ResourceDomain _domain;
    std::weak_ptr<void> _lifetime;
    static constexpr size_t kMaxKinds = 6;

    struct KindSlot {
        ILocalKindAdapter* adapter                = nullptr;
        ILocalPortableProvider* portable_provider = nullptr;
        ILocalSlaveProvider* slave_provider       = nullptr;
        /// Owning storage for lazily adopted objects; the raw pointers above
        /// stay the single lookup path for both borrowed and owned entries.
        std::unique_ptr<ILocalKindAdapter> owned_adapter;
        std::unique_ptr<ILocalPortableProvider> owned_provider;
        std::unique_ptr<ILocalSlaveProvider> owned_slave_provider;
        /// One-shot bitmask latch per KindRegistrationAxis (a registrar that
        /// registers nothing — axis without a selected variant — must not
        /// be retried on every call; failed runs leave the bit unset).
        std::atomic<uint8_t> registered_axes{0u};
    };
    KindSlot _slots[kMaxKinds];
    runtime::Mutex _registration_mutex;

    static size_t kindIndex(types::bus_kind_t k);
};

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_LOCAL_BACKEND_HPP_
