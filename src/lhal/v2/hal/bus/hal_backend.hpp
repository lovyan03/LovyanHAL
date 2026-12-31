// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_HAL_BACKEND_HPP_
#define LHAL_BUS_HAL_BACKEND_HPP_

#include "./bus.hpp"              // IBus, IBusConfig, types, error, result_t
#include "./bus_handle.hpp"       // BusHandleToken
#include "./global_registry.hpp"  // GlobalBusRegistry
#include "./resource_key.hpp"     // ResourceKey

#include <cstdint>
#include <memory>
#include <utility>

/*!
  @namespace lhal::v2::bus
  @brief IHalBackend: the allocation seam a BusView delegates to.
 */
namespace lhal::v2::bus {

class LocalBackend;

}  // namespace lhal::v2::bus

namespace lhal::v2 {
class ResourceDomain;
}

namespace lhal::v2::bus {

//-------------------------------------------------------------------------
/*!
  @brief Type-erased logical (intent-driven) acquire request.

  The logical acquire path carries an `AllocationIntent` plus the wiring, which
  the typed `IBusConfig&` path cannot express (a kind's `LogicalBusConfig` is
  NOT derived from `IBusConfig`). `AllocationRequest` decouples the backend
  interface from each kind's `LogicalBusConfig` type: it surfaces the
  kind-neutral fields (`kind`, `identity`, `intent`) directly, and keeps a
  non-owning pointer to the original kind-specific request so a `LocalBackend`
  can hand the whole `LogicalBusConfig` to that kind's software/hardware factory
  without a downcast at this layer.

  The `config` pointer is borrowed: it must outlive the synchronous
  `acquireBusLogical()` call. A BusView builds an `AllocationRequest` on the
  stack from a caller-supplied `LogicalBusConfig&`, mirroring how the current
  `acquire(const LogicalBusConfig&)` forwards that reference down to the factory
  within the same call.
 */
struct AllocationRequest {
    types::bus_kind_t kind;          ///< Bus kind the request targets.
    ResourceKey identity;            ///< Exact identity projection (portable acquire currently uses Pins).
    types::AllocationIntent intent;  ///< Capability-based allocation request.
    const void* config = nullptr;    ///< Borrowed kind-specific `LogicalBusConfig`.

    AllocationRequest(types::bus_kind_t k, const ResourceKey& id, const types::AllocationIntent& in, const void* cfg)
        : kind{k}, identity{id}, intent{in}, config{cfg}
    {
    }
};

//-------------------------------------------------------------------------
/*!
  @brief Independent pull-registration axes for a local bus kind.

  Each axis is latched separately per kind so callers using only portable
  `acquire(IBusConfig)` do not link the logical allocator (`Bus_software` +
  controller pool) or slave backend.
 */
enum class KindRegistrationAxis : uint8_t {
    Portable = 1u << 0,
    Logical  = 1u << 1,
    Slave    = 1u << 2,
};

/*!
  @brief Allocation seam shared by every BusView.

  A BusView holds an `IHalBackend*` and forwards acquisition to it. Every
  backend publishes its buses in the process-wide `GlobalBusRegistry` under
  its own owner domain id (`ownerDomainId()`), so the same pins acquired
  through two backends are two buses. `LocalBackend` uses the id of its
  ResourceDomain; `RemoteBackend` reserves one per connection and publishes
  proxy buses that forward the same surface to a peer. Acquisition returns a
  handle (`BusHandleToken`); the registry alone owns the bus.

  The portable acquire path crosses this interface as the kind-level
  `IBusConfig`. LocalBackend selects the registered provider for that kind;
  RemoteBackend may translate the same request into a proxy acquire.

  The logical path (`acquireBusLogical`) and commit are virtual because they
  operate on type-erased requests, which both local and remote can implement.
 */
struct IHalBackend {
    /*!
      @brief Axis-typed registrar installed on first use of a kind axis (see
             `ensureKindRegistered`). Defined per kind in the library TU;
             receives the `LocalBackend` to register into. Returns
             `OUT_OF_RESOURCE` when construction fails (nothing is published
             then, so a later call may retry); a kind whose variant is
             intentionally absent returns success without registering.
     */
    using KindRegistrarFn = result_t<void> (*)(LocalBackend& backend);

    /*!
      @brief Owner domain id under which this backend publishes its buses.

      Buses acquired through this backend can be closed only through it
      (`closeBus` refuses a handle of another domain). Id 0 means the backend
      could not reserve an id; acquisition then fails with `OUT_OF_RESOURCE`.
     */
    virtual uint8_t ownerDomainId(void) const = 0;

    /*!
      @brief Ensure one axis of a kind's local backend graph is registered (pull
             registration).

      A BusView passes the registrar for the axis being entered. Only
      `LocalBackend` overrides this: it runs `registrar` once per (kind, axis),
      latching each axis bit independently on success. Because the registrar
      reference originates from the call site of that axis, unused kinds and
      unused axes (such as logical allocation or slave providers on portable-
      only builds) stay collectable by `--gc-sections`.
      Default: no-op success (remote/server backends have no local
      registration). `LocalBackend` propagates registrar and mutex failures
      (`OUT_OF_RESOURCE` / lock errors) and latches only successful runs,
      so a failed registration is retried on the next use instead of being
      misreported as `NOT_IMPLEMENTED`.
     */
    virtual result_t<void> ensureKindRegistered(types::bus_kind_t kind, KindRegistrationAxis axis,
                                                KindRegistrarFn registrar)
    {
        (void)kind;
        (void)axis;
        (void)registrar;
        return {};
    }

    virtual LocalResourceContext localResources(void) const
    {
        return {};
    }

    /*! @brief Local acquisition namespace, or nullptr for remote backends. */
    virtual const ResourceDomain* localResourceDomain(void) const
    {
        return nullptr;
    }

    /*!
      @brief Portable acquire path shared by local and remote backends.
      @param kind Bus kind.
      @param id Exact target identity projected from `cfg` by the kind Traits.
      @param cfg Variant-independent kind-level configuration.

      Backends override this entry and select a registered provider without
      consulting the dynamic config type. On success the bus is published in
      the global registry under `ownerDomainId()` and its handle is returned.
     */
    virtual result_t<BusHandleToken> acquireBusPortable(types::bus_kind_t kind, const ResourceKey& id,
                                                        const IBusConfig& cfg)
    {
        (void)kind;
        (void)id;
        (void)cfg;
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }

    // A physical pool may close only a bus it published. Backends that cannot
    // report publication hand the pool a borrowed handle.
    virtual result_t<BusHandleToken> acquireBusPortableTracked(types::bus_kind_t kind, const ResourceKey& id,
                                                               const IBusConfig& cfg, bool& created)
    {
        created = false;
        return acquireBusPortable(kind, id, cfg);
    }

    /*!
      @brief Map a portable target identity (`id`) to the registry key this
             backend publishes under.

      `LocalBackend` publishes directly under `id`; `RemoteBackend` namespaces
      it with the active session generation.
     */
    virtual result_t<ResourceKey> portableRegistryKey(types::bus_kind_t kind, const ResourceKey& id) const
    {
        (void)kind;
        return id;
    }

    /*!
      @brief Backend-specific config compatibility check for non-local backends.

      Local backends check compatibility via each kind's `Traits::configCompatible`;
      `RemoteBackend` overrides this to apply its wire-level base config rule.
     */
    virtual bool portableConfigCompatible(types::bus_kind_t kind, const IBusConfig& current,
                                          const IBusConfig& requested) const
    {
        (void)kind;
        (void)current;
        (void)requested;
        return false;
    }

    /*!
      @brief Logical (intent-driven) acquire used by the master-kind path.
      @param kind Bus kind the request belongs to.
      @param id Exact target identity (portable acquire supplies a Pins projection).
      @param req Type-erased intent + borrowed kind-specific logical config.
     */
    virtual result_t<BusHandleToken> acquireBusLogical(types::bus_kind_t kind, const ResourceKey& id,
                                                       const AllocationRequest& req) = 0;

    /*!
      @brief Complete/validate a logical request before it becomes an
             identity (pin auto-fill on a single-element pin domain, early
             `INVALID_ARGUMENT` on a wiring mismatch).
      @param kind Bus kind the request belongs to.
      @param logical_config Borrowed, type-erased kind-specific
             `LogicalBusConfig&`, mutated in place.

      Runs BEFORE identity derivation in the logical acquire path, so a kind
      whose low-power (or otherwise pin-restricted) controller has a fixed
      wiring can fill it in before the pins become the bus's identity.
      Default: no-op success. `LocalBackend` forwards to the registered
      kind's `ILocalKindAdapter::completeLogical`; `RemoteBackend` does not
      override this (remote acquires require explicit pins).
     */
    virtual result_t<void> completeLogicalRequest(types::bus_kind_t kind, void* logical_config)
    {
        (void)kind;
        (void)logical_config;
        return {};
    }

    /*!
      @brief Resolve every live bus of one kind from its pending intent.
      @param kind Bus kind to commit (no-op for kinds without an allocator).
      @param wait Explicit finite or infinite commit wait.
     */
    virtual result_t<void> commitBuses(types::bus_kind_t kind, bus::Wait wait) = 0;

    /*!
      @brief Close a bus acquired through this backend and free its registry slot.

      `OUT_OF_RESOURCE`, with the registry untouched, when this backend has
      no owner domain id (`ownerDomainId() == 0`). Otherwise closes through
      `GlobalBusRegistry::closeInDomain`, so the registry rules apply:
      `CLOSED` for a handle whose bus is already closed, `BUSY`
      while an Access is in flight or waiting or while a remote session holds
      wire ids on the bus, `INVALID_ARGUMENT` for a handle of another kind or
      of another backend's domain, and the teardown error when the bus could
      not be torn down (the slot is then restored or quarantined). Dormant
      accessors that stay bound do not block closing; their next Access
      returns `CLOSED`. A backend whose buses need extra teardown (a remote
      proxy releasing the peer's bus) does it in its bus's `closeBackend()`,
      so `closeDomain` follows the same path.
     */
    virtual result_t<void> closeBus(types::bus_kind_t kind, BusHandleToken token)
    {
        if (token.valid() && token.busKind() != kind) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        // A backend that could not reserve an id owns no bus. Id 0 belongs to
        // direct registry users, whose buses this backend must not close.
        const uint8_t domain = ownerDomainId();
        if (domain == 0) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        return GlobalBusRegistry::instance().closeInDomain(domain, token);
    }

    /*!
      @brief Hardware controllers currently leased for a kind (observation/tests).
      @param kind Bus kind to query.
     */
    virtual uint8_t hardwareInUse(types::bus_kind_t kind) const
    {
        (void)kind;
        return 0;
    }

    /*!
      @brief Claim a hardware controller for a caller OUTSIDE the intent
             resolver (e.g. a standalone slave with no `IManagedBus`).
      @param kind Bus kind the controller belongs to.
      @param intent Resolution request; a default-constructed intent is Auto.
      @return The claimed controller index, or an error (see
              `AllocationCore::claimController`).

      Default: `NOT_IMPLEMENTED` (a kind with no `AllocationCore`, or a
      backend with no local allocation at all -- e.g. `RemoteBackend`, where
      claiming a controller on a remote peer for local slave use is
      meaningless). `LocalBackend` forwards to the kind's `AllocationCore`.
     */
    virtual result_t<int8_t> claimController(types::bus_kind_t kind, const types::AllocationIntent& intent)
    {
        (void)kind;
        (void)intent;
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }

    /*!
      @brief Return a controller claimed via `claimController`.
      @param kind Bus kind the controller belongs to.
      @param controller Controller index returned by `claimController`.
     */
    virtual result_t<void> releaseClaimedController(types::bus_kind_t kind, int8_t controller)
    {
        (void)kind;
        (void)controller;
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }

    /*!
      @brief Acquire a slave bus in this backend's owner domain.

      Registered under `BusRole::Slave` in `GlobalBusRegistry` using the same
      pin `ResourceKey` as master buses so a master and a slave on the same
      wiring collide with `INVALID_STATE`. Default returns `NOT_IMPLEMENTED`
      (e.g. `RemoteBackend` or builds without a slave provider).
     */
    virtual result_t<BusHandleToken> acquireSlaveBus(types::bus_kind_t kind, const ResourceKey& id,
                                                     const IBusConfig& cfg)
    {
        (void)kind;
        (void)id;
        (void)cfg;
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }

    virtual ~IHalBackend() = default;
};

namespace detail {
/*!
  @brief Registry key of a bus acquired through a native policy.

  One rule for every provider (`Traits::nativeWiring` classifies the config):
  - wiring given: the kind's pin identity, the same key a portable or logical
    acquisition of those pins uses, so the two can never coexist;
  - wiring omitted: the interned native resource (`token`, discriminated by
    `identity_kind`);
  - wiring partly given: `INVALID_ARGUMENT`.

  The binding carries the native token in every case, which lets the registry
  refuse a second wrapper of the same native resource under another key.
 */
template <class Traits>
result_t<ResourceKey> nativePrimaryKey(const typename Traits::IBusConfig& cfg, NativeToken token,
                                       NativeIdentityKind identity_kind)
{
    switch (Traits::nativeWiring(cfg)) {
        case NativeWiring::Pins: {
            const ResourceKey key = Traits::identityFromConfig(cfg);
            if (!key.isValid()) {
                break;
            }
            return key;
        }
        case NativeWiring::Omitted:
            return ResourceKey::makeToken(Traits::KIND, ResourceTag::Native, token,
                                          static_cast<uint32_t>(identity_kind));
        case NativeWiring::Invalid:
            break;
    }
    return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
}

/*!
  @brief Publish (or find) a native-policy bus in the backend's owner domain.

  Shared by the native providers: the key and binding identify the bus,
  `claim` holds the native resource it would use, `validate(IBus&)` checks a
  hit, and `make()` builds the bus on a miss (see
  `GlobalBusRegistry::acquireOrFind`). The registry takes `claim` when it
  reserves a slot and returns it once that slot is empty again, so the bus
  itself never returns the identity. `OUT_OF_RESOURCE` when the backend has
  no owner domain id.
 */
template <class ValidateFn, class MakeFn>
result_t<BusHandleToken> acquireInBackendDomain(IHalBackend& backend, const ResourceKey& key,
                                                const BindingDescriptor& binding, NativeClaim& claim,
                                                ValidateFn&& validate, MakeFn&& make, bool* created = nullptr)
{
    const uint8_t domain = backend.ownerDomainId();
    if (domain == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    return GlobalBusRegistry::instance().acquireOrFind(domain, key.kind, BusRole::Master, key, binding, claim,
                                                       std::forward<ValidateFn>(validate), std::forward<MakeFn>(make),
                                                       created);
}
}  // namespace detail

}  // namespace lhal::v2::bus

#endif
