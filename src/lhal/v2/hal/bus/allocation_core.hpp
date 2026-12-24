// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_ALLOCATION_CORE_HPP_
#define LHAL_BUS_ALLOCATION_CORE_HPP_

#include "../error.hpp"
#include "../types.hpp"
#include "./bus.hpp"
#include "./hw_pool.hpp"
#include "./managed_bus.hpp"
#include "./global_registry.hpp"

#include <cstdlib>
#include <memory>
#include <optional>

/*!
  @namespace lhal::v2::bus
  @brief Kind-neutral intent-driven controller allocation.
 */
namespace lhal::v2::bus {

/*!
  @brief The kind-neutral controller-allocation resolver.

  Holds one kind's hardware-controller pool and resolves every live bus of
  that kind from its `AllocationIntent`, exactly as the original I2C
  `commitBuses` did, but driven through `IAllocationKind` (backend factories
  + capability model) and `IManagedBus` (per-bus intent + hot-swap) so spi /
  i2s reuse it without changing this code.

  For a kind whose controllers are interchangeable (`uniformControllers()`),
  the capability eligibility filter short-circuits to "always eligible", so
  control flow is identical to the pre-generalization I2C path.
 */
class AllocationCore {
public:
    AllocationCore(GlobalBusRegistry& registry, uint8_t owner_domain_id, const IAllocationKind& kind);

    AllocationCore(GlobalBusRegistry& registry, uint8_t owner_domain_id, const IAllocationKind& kind,
                   uint8_t controller_capacity);

    AllocationCore(const AllocationCore&)            = delete;
    AllocationCore& operator=(const AllocationCore&) = delete;

    GlobalBusRegistry& registry(void);
    /*! @brief Owner domain whose buses this core resolves. */
    uint8_t ownerDomainId(void) const;

    /*! @brief Hardware controllers currently leased (observation: tests). */
    uint8_t hardwareInUse(void) const;

    /*!
      @brief Re-tag one managed bus, serialized against commit intent snapshots.

      A logical re-acquire is excluded only from the short intent-snapshot
      phase of `commitBuses(wait)`. An update that lands after that snapshot is
      intentionally deferred to the next commit; the current pass threads its
      captured intent through planning and backend construction.
     */
    void retagIntent(IManagedBus& bus, const types::AllocationIntent& intent);

    /*!
      @brief Resolve every live bus of this kind's backend from its intent.

      See the original I2C `commitBuses` for the contract: highest priority
      first (required controller, required hardware, preferred, automatic),
      incumbency, deterministic lowest-free tie-break, conflict /
      over-subscription failures BEFORE any swap, pool-mediated demote-then-
      promote hot-swap. A software-less kind's placeholder is null, so a
      demoted bus becomes pending instead of software.

      Returns `BUSY`, before the pool or any bus is touched, while a bus of
      this kind in this domain is being constructed or closed, or stays
      quarantined after a failed close: such a bus may still hold a
      controller that the pass could not account for.
     */
    result_t<void> commitBuses(bus::Wait wait);

    /*!
      @brief Claim a hardware controller OUTSIDE the intent resolver.

      For a caller with no `IManagedBus` of its own (e.g. a standalone
      slave), not the master `acquire()`/`commitBuses(wait)` path. Resolution
      mirrors the resolver's own rules, restricted to the bus-independent
      part (capability + opt-in; there is no bus to run the pin-domain hook
      against): `Require(id)` claims exactly `id` (`OUT_OF_RESOURCE` if busy,
      `INVALID_ARGUMENT` if out of range or capability-ineligible);
      `Prefer(id)` tries `id` first, then falls back to Auto; `Auto` (the
      default, `intent == {}`) claims the lowest-numbered eligible free
      controller. `forbid & HARDWARE` or an invalid intent is
      `INVALID_ARGUMENT` (a claim is defined as hardware occupancy). Every
      live master of this kind counts as busy, including one acquired with a
      plain `BusConfig` that no commit has seen; a closed one does not.
      A master whose backend does not report its controller (`controllerId()`
      is -1, e.g. the Arduino `Wire` / `SPI` objects) cannot be counted.
      Returns `BUSY` under the same condition as `commitBuses(wait)`: a bus
      of this kind is being constructed or closed, or stays quarantined. A
      claimed controller survives `commitBuses(wait)`'s `releaseAll()` rebuild
      (see `HwControllerPool::releaseAll`) and is reserved out of the
      resolver's `used[]` set for the whole commit. Call only while the
      caller holds no Access or protocol-frame claim for this kind: a concurrent
      commit may hold the allocation lock while waiting for that bus lock.
     */
    result_t<int8_t> claimController(const types::AllocationIntent& intent);

    /*! @brief Return a controller claimed via `claimController`; same no-access-window rule. */
    result_t<void> releaseClaimedController(int8_t controller);

private:
    void _syncPoolFromLive(IBus* const* qbus, size_t n);

    // Bus-independent half of _eligible: the capability + opt-in filter,
    // shared by the commit-time resolver AND claimController (which has no
    // IManagedBus to run the pin-domain hook against).
    bool _eligibleCaps(const types::AllocationIntent& want, int8_t controller) const;

    // Whether a controller satisfies a bus's capability + pin-domain
    // constraints. The capability check (require/forbid/opt-in) runs for
    // EVERY kind, uniform or not (a uniform kind's caps are still
    // Traits::CAPS_HARDWARE, so a require bit it does not offer, e.g.
    // LOW_POWER on a plain kind, now fails here instead of silently
    // succeeding); the pin-domain hook (`controllerAcceptsBus`) is
    // non-uniform-only, matching the pre-generalization i2c path exactly
    // when `uniformControllers()` is true.
    bool _eligible(const IManagedBus& bus, const types::AllocationIntent& want, int8_t controller) const;

    // Map an AllocationIntent to a controller-resolver priority tier:
    // 0 = a specific controller is required, 1 = hardware required, 2 = hardware
    // or a specific controller preferred, 3 = automatic, -1 = software only.
    static int allocTier(const types::AllocationIntent& a);

    // Serializes commitBuses / claimController / releaseClaimedController
    // against each other. The resolver drives a whole
    // bin-packing pass from one task context, but claimController is a
    // public entry another task may call while a commit is mid-rebuild
    // (_syncPoolFromLive drops every ordinary lease before re-establishing
    // them one by one); without this lock a concurrent claim could take a
    // controller a live bus still occupies. Held across the whole commit;
    // claims never take a bus lock themselves. Public callers must likewise
    // hold no access-window bus lock while claiming/releasing; otherwise a
    // concurrent commit can form bus -> serial / serial -> bus lock order.
    using SerialGuard = runtime::MutexGuard;

    GlobalBusRegistry& _registry;
    uint8_t _owner_domain_id;
    const IAllocationKind& _kind;
    HwControllerPool _pool;
    // Protects only intent retags and the commit-time intent snapshot. It is
    // deliberately NOT held while a commit waits for a bus lock: an accessor
    // owner may re-acquire the same logical bus without creating a
    // bus-lock -> intent-lock / intent-lock -> bus-lock cycle.
    runtime::Mutex _intent_mutex;
    runtime::Mutex _serial_mutex;
    // Non-reentrant scratch protected by _serial_mutex. The snapshot pins only during commit.
    struct Entry {
        IManagedBus* managed_bus           = nullptr;
        IBus* bus                          = nullptr;
        types::AllocationIntent intent     = {};
        types::backend_kind_t backend_kind = types::backend_kind_t::Software;
        int8_t controller_id               = HwControllerPool::kNone;
        bool managed                       = false;
    };

    std::optional<GlobalBusRegistry::LiveSnapshot> _live;
    Entry _entries[GlobalBusRegistry::kCapacity];
    IBus* _qbus[GlobalBusRegistry::kCapacity];
    int8_t _target[GlobalBusRegistry::kCapacity];
    bool _demote_failed[GlobalBusRegistry::kCapacity];
};

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_ALLOCATION_CORE_HPP_
