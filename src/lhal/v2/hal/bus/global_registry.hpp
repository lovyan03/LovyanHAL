// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_GLOBAL_REGISTRY_HPP_
#define LHAL_BUS_GLOBAL_REGISTRY_HPP_

#include "./bus.hpp"  // IBus, CloseOutcome, runtime::Mutex, result_t
#include "./bus_handle.hpp"
#include "./native_binding.hpp"  // BindingDescriptor
#include "./resource_key.hpp"    // ResourceKey

#include <stddef.h>
#include <stdint.h>
#include <limits>
#include <memory>
#include <new>
#include <utility>

// Internal switches of the Access gate (see GlobalBusRegistry). Not public
// configuration: they are not part of the documented contract.
// - LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_: the short lock is a FreeRTOS
//   critical section (ESP targets, same detection as the memory pool).
// - LHAL_REGISTRY_GATE_SHORTLOCK: enterAccess/leaveAccess use the managing
//   flag and the short lock instead of the registry mutex. On by default only
//   where the short lock is a FreeRTOS critical section; other targets keep
//   the mutex. Host tests may set it to 1 to run the flag and the slow path
//   with an atomic_flag short lock.
#if defined(ESP_PLATFORM)
#if __has_include(<freertos/FreeRTOS.h>)
#include <freertos/FreeRTOS.h>
#define LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_ 1
#endif
#endif
#ifndef LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
#define LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_ 0
#endif
#ifndef LHAL_REGISTRY_GATE_SHORTLOCK
#define LHAL_REGISTRY_GATE_SHORTLOCK LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
#endif
#if LHAL_REGISTRY_GATE_SHORTLOCK && !LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
#include <atomic>
#endif

// Test-only observation points of the gate, compiled in only when a host test
// defines LHAL_TEST_REGISTRY_GATE_HOOKS (never in default or target builds).
// A test installs `registry_gate_test_point` before starting its threads and
// learns that a thread reached a step, or holds it there.
#if defined(LHAL_TEST_REGISTRY_GATE_HOOKS)
namespace lhal::v2::bus::detail {
enum class RegistryGatePoint : uint8_t {
    EnterSlow,        ///< enterAccess saw the flag up and goes for the mutex.
    EnterSlowLocked,  ///< enterAccess holds the mutex, before the short lock.
    LeaveSlow,        ///< leaveAccess saw the flag up and goes for the mutex.
    LeaveSlowLocked,  ///< leaveAccess holds the mutex, before the short lock.
    ManageArrive,     ///< A registry operation is about to take the mutex.
    ManageRaise,      ///< It holds the mutex, before raising the flag.
    ManageLower,      ///< It still holds the mutex, before lowering the flag.
    CountChange,      ///< The gate is about to check a slot and change its count.
};
inline void (*registry_gate_test_point)(RegistryGatePoint) = nullptr;
}  // namespace lhal::v2::bus::detail
#define LHAL_REGISTRY_GATE_TEST_POINT_(point)                                        \
    do {                                                                             \
        if (auto* const hook_ = ::lhal::v2::bus::detail::registry_gate_test_point) { \
            hook_(::lhal::v2::bus::detail::RegistryGatePoint::point);                \
        }                                                                            \
    } while (0)
#else
#define LHAL_REGISTRY_GATE_TEST_POINT_(point) ((void)0)
#endif

/*!
  @def LHAL_CONFIG_BUS_REGISTRY_CAPACITY
  @brief Total number of bus slots in the process-wide bus registry (all kinds, all domains).

  Defaults to 32 on host (POSIX) builds and 16 on MCU builds. The slot index
  is carried in one byte of the bus handle and 0xFF marks an invalid handle,
  so the value must be within 1..254.
 */
#ifndef LHAL_CONFIG_BUS_REGISTRY_CAPACITY
#if (defined(LHAL_FRAMEWORK_HAS_POSIX) && LHAL_FRAMEWORK_HAS_POSIX) || \
    (!defined(ESP_PLATFORM) && !defined(ARDUINO) &&                    \
     !(defined(LHAL_FRAMEWORK_HAS_PICOSDK) && LHAL_FRAMEWORK_HAS_PICOSDK))
#define LHAL_CONFIG_BUS_REGISTRY_CAPACITY 32
#else
#define LHAL_CONFIG_BUS_REGISTRY_CAPACITY 16
#endif
#endif

static_assert(LHAL_CONFIG_BUS_REGISTRY_CAPACITY >= 1 && LHAL_CONFIG_BUS_REGISTRY_CAPACITY <= 254,
              "LHAL_CONFIG_BUS_REGISTRY_CAPACITY must be within 1..254 (one-byte slot index, 0xFF = invalid)");

namespace lhal::v2::bus {

/*!
  @brief One held reference to a native resource identity of a domain.

  A provider takes a claim on the native resource a bus would use (an
  Arduino object, a controller number, an open device) before it asks the
  registry for the bus. The registry moves the claim into the slot it
  reserves and keeps it until that slot is empty again, so the identity
  stays taken for as long as any trace of the bus remains: while it is
  constructed, live, being closed, or quarantined. A claim the registry did
  not take (a hit, a refusal) is returned when the caller's object goes out
  of scope.

  Move-only. Destroying or resetting a claim returns the reference; it must
  not happen under the registry mutex, because the last reference to the
  domain state may be the one a claim holds.
 */
class NativeClaim {
public:
    using Interner = FixedNativeInterner<NativeIdentity, LHAL_CONFIG_BUS_REGISTRY_CAPACITY>;

    NativeClaim(void) = default;

    /*!
      @brief Take one reference to `identity` in `interner`.
      @param lifetime Co-owner of the storage `interner` lives in; kept until the claim is returned.
     */
    static result_t<NativeClaim> make(Interner& interner, std::shared_ptr<void> lifetime,
                                      const NativeIdentity& identity)
    {
        if (!identity.isValid() || !lifetime) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto token = interner.intern(identity);
        if (!token.has_value()) {
            return lhal::v2::make_unexpected(token.error());
        }
        NativeClaim claim;
        claim._interner = &interner;
        claim._lifetime = std::move(lifetime);
        claim._token    = token.value();
        return result_t<NativeClaim>{std::move(claim)};
    }

    NativeClaim(NativeClaim&& other) noexcept
        : _interner{other._interner}, _lifetime{std::move(other._lifetime)}, _token{other._token}
    {
        other._interner = nullptr;
        other._token    = {};
    }
    NativeClaim& operator=(NativeClaim&& other) noexcept
    {
        if (this != &other) {
            reset();
            _interner       = other._interner;
            _lifetime       = std::move(other._lifetime);
            _token          = other._token;
            other._interner = nullptr;
            other._token    = {};
        }
        return *this;
    }
    NativeClaim(const NativeClaim&)            = delete;
    NativeClaim& operator=(const NativeClaim&) = delete;
    ~NativeClaim()
    {
        reset();
    }

    bool valid(void) const
    {
        return _interner != nullptr && _token.valid();
    }
    /*! @brief The interned identity; equal tokens of one domain name the same native resource. */
    NativeToken token(void) const
    {
        return _token;
    }
    void reset(void)
    {
        if (valid()) {
            auto released = _interner->release(_token);
            LHAL_ASSERT(released.has_value(), "a native claim is returned exactly once");
            (void)released;
        }
        _interner = nullptr;
        _token    = {};
        _lifetime.reset();
    }

private:
    Interner* _interner = nullptr;
    std::shared_ptr<void> _lifetime;
    NativeToken _token{};
};

/*!
  @brief Process-lifetime registry that solely owns every registry-managed bus.

  One instance exists for the whole process (`instance()`); it is constructed
  on first use in static storage and never destroyed, so a stale handle or a
  dormant accessor can always reach it after its owner has gone.

  Each slot owns its bus through `std::unique_ptr<IBus>` and records the
  owning domain, kind, role, resource key, and native binding. The owning
  domain separates several `Hal` instances: the same pins acquired from two
  domains occupy two slots.

  Handles (`BusHandleToken`) name a slot and the generation the slot had
  when the bus was published. Closing a bus advances the generation, so
  every handle issued before the close is rejected with `CLOSED` afterwards,
  even after the slot is reused. A slot whose generation reaches
  `UINT32_MAX` is retired and never reused.

  Lifetime gate: an accessor calls `enterAccess` before taking the bus's
  access lock and `leaveAccess` after releasing it. The registry counts these
  in-flight accesses (including ones still waiting for the bus lock), and
  `close` / `closeDomain` return `BUSY` while any are counted or while a
  remote session still holds wire IDs on the bus. A dormant accessor that
  stays bound does not block closing.

  Gate cost: on ESP targets `enterAccess` / `leaveAccess` do not take the
  registry mutex while no other registry operation is running. Every other
  operation holds the mutex and, inside that, a "managing" flag that is
  raised after the mutex is taken and lowered before it is released; it
  keeps gate calls out only while its flag is up. The gate reads the flag
  and changes an in-flight count only inside a short lock (a FreeRTOS
  critical section); an operation whose flag is up reads and writes slots,
  counts included, without it. With the flag down, the gate checks the slot
  and changes its count inside the short lock alone; with the flag up, it
  waits for the mutex and checks the slot again, so a close that ran
  meanwhile is reported as `CLOSED`. Results, check order, and when `close` /
  `closeDomain` return `BUSY` are the same as with the mutex, and so is the
  priority inheritance of a waiting gate call. Inside the short lock there
  is no loop, no wait, and no call out; its length does not depend on the
  number of slots. Other targets keep the mutex for the gate.

  Concurrency: every operation may be called from any task or core, but not
  from an ISR (neither the mutex nor the gate's task-level critical section
  may be taken there). The registry mutex is held only for slot bookkeeping;
  `make`, waits for the bus lock, `closeBackend()`, and `~IBus()` all run
  outside it, and no registry operation calls the gate while holding it.
  Handles are taken by value so that teardown, which may destroy whatever
  object held the caller's handle, cannot change which slot is finished.
 */
class GlobalBusRegistry {
public:
    /*! @brief Total bus slots across all kinds and domains. */
    static constexpr size_t kCapacity = LHAL_CONFIG_BUS_REGISTRY_CAPACITY;

    /*! @brief Lifecycle of one slot. */
    enum class SlotState : uint8_t {
        Empty,         ///< Free (or retired when its generation is exhausted).
        Constructing,  ///< Reserved; the factory runs outside the registry mutex.
        Live,          ///< Published; handles with the current generation are accepted.
        Closing,       ///< Teardown runs outside the registry mutex.
        Quarantined,   ///< Teardown failed part-way; the bus is kept for a retry.
    };

    /*! @brief The single process-wide registry. Never destroyed. */
    static GlobalBusRegistry& instance(void)
    {
        // Placement in static storage: no heap use and no exit-time destructor,
        // so late users (static accessors, other threads) never see a dead registry.
        alignas(GlobalBusRegistry) static unsigned char storage[sizeof(GlobalBusRegistry)];
        static GlobalBusRegistry* const registry = new (storage) GlobalBusRegistry();
        return *registry;
    }

    GlobalBusRegistry(const GlobalBusRegistry&)            = delete;
    GlobalBusRegistry& operator=(const GlobalBusRegistry&) = delete;

    /*!
      @brief Return the bus for (`owner_domain_id`, `key`), creating it via `make` on a miss.

      A hit is a `Live` slot of the same domain whose key matches. The hit is
      returned only when its role and binding match (`INVALID_STATE`
      otherwise) and `validate(IBus&)` accepts it; `validate` runs under the
      registry mutex and must not block. A slot of the same identity that is
      still `Constructing`, `Closing`, or `Quarantined` returns `BUSY`.

      A native resource is used by at most one bus of a domain and kind.
      `claim` names the native resource the requested bus would use (empty
      when it uses none that can be named). A slot under a different key that
      holds a claim on the same resource conflicts with the request. This is
      what keeps one native object from being acquired a second time with
      other pins, once with pins and once without, or once through a native
      policy and once through the portable path that uses it implicitly. A
      binding that names a native resource (`binding.native`) must come with
      the claim on that same resource (`INVALID_ARGUMENT` otherwise).

      Every slot of the domain is examined before the answer is chosen, so
      the result does not depend on slot order:
      1. `INVALID_STATE` when a `Live` slot refuses the request: the slot of
         this key has another role or binding, or a slot of another key holds
         the claimed native resource. Waiting does not help; that bus stays
         until it is closed.
      2. `BUSY` when the only obstacles are in transition (`Constructing`,
         `Closing`, or `Quarantined`): the slot of this key, or a slot of
         another key that holds the claimed native resource.
      3. The `Live` slot of this key when `validate` accepts it.
      4. Otherwise a miss.

      On a miss a free slot is reserved as `Constructing`, takes `claim`
      (the caller's object is left empty), and
      `make() -> result_t<std::unique_ptr<IBus>>` runs outside the mutex. Only
      a successfully made bus of the requested kind and role is published
      (`INVALID_ARGUMENT` otherwise); on any failure the slot returns to
      `Empty` and no handle is issued. Returns `OUT_OF_RESOURCE` when no slot
      is free (all occupied or retired), and `BUSY` while `closeDomain` of
      the same domain is still tearing buses down. On success, `created` (if supplied)
      reports whether this call published the bus while holding the registry mutex.
     */
    template <class ValidateFn, class MakeFn>
    result_t<BusHandleToken> acquireOrFind(uint8_t owner_domain_id, types::bus_kind_t kind, BusRole role,
                                           const ResourceKey& key, const BindingDescriptor& binding, NativeClaim& claim,
                                           ValidateFn&& validate, MakeFn&& make, bool* created = nullptr)
    {
        if (!key.isValid() || key.kind != kind || kind == types::bus_kind_t::Unknown ||
            (role != BusRole::Master && role != BusRole::Slave)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        const bool binding_has_native_kind =
            binding.native_kind == NativeBindingKind::Native || binding.native_kind == NativeBindingKind::NativeAndPath;
        if (binding_has_native_kind) {
            if (!binding.native.valid() || binding.native.reserved != 0 || !claim.valid() ||
                !(claim.token() == binding.native)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
        }

        size_t reserved = kCapacity;
        uint32_t generation;
        {
            ManageGuard guard{*this};
            if (domainClosing(owner_domain_id)) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            size_t hit     = kCapacity;
            bool refused   = false;  // by a live bus: it stays until it is closed
            bool unsettled = false;  // by a bus in transition: it may still go away
            for (size_t i = 0; i < kCapacity; ++i) {
                Slot& s = _slots[i];
                if (s.state == SlotState::Empty) {
                    if (reserved == kCapacity && !retired(s)) {
                        reserved = i;
                    }
                    continue;
                }
                if (s.owner_domain_id != owner_domain_id) {
                    continue;
                }
                const bool live = s.state == SlotState::Live;
                if (s.key == key) {
                    if (!live) {
                        unsettled = true;
                    } else if (s.role != role || !(s.binding == binding)) {
                        refused = true;
                    } else {
                        hit = i;
                    }
                } else if (s.kind == kind && holdsNative(s, claim)) {
                    if (live) {
                        refused = true;
                    } else {
                        unsettled = true;
                    }
                }
            }
            if (refused) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            if (unsettled) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            if (hit != kCapacity) {
                Slot& s    = _slots[hit];
                auto valid = validate(*s.bus);
                if (!valid.has_value()) {
                    return lhal::v2::make_unexpected(valid.error());
                }
                if (created) *created = false;
                return makeToken(hit, s);
            }
            if (reserved == kCapacity) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            Slot& s           = _slots[reserved];
            s.state           = SlotState::Constructing;
            s.owner_domain_id = owner_domain_id;
            s.kind            = kind;
            s.role            = role;
            s.key             = key;
            s.binding         = binding;
            s.claim           = std::move(claim);
            generation        = s.generation;
        }

        // The made bus (on failure) is destroyed when `made` leaves scope,
        // after every registry critical section below has been released. The
        // rollback stays armed until publication so an exception from the
        // factory or from the kind/role queries cannot strand the reservation.
        ReservationRollback rollback{*this, reserved, generation};
        result_t<std::unique_ptr<IBus>> made = make();
        if (!made.has_value() || !made.value() || made.value()->getBusKind() != kind ||
            made.value()->busRole() != role) {
            error::error_t err = error::error_t::OUT_OF_RESOURCE;
            if (!made.has_value()) {
                err = made.error();
            } else if (made.value()) {
                err = error::error_t::INVALID_ARGUMENT;
                // Destroy the rejected bus outside the mutex before the slot
                // becomes reusable so teardown cannot overlap a new acquire.
                made.value().reset();
            }
            // Declared before the Guard: the claim is returned after the mutex is released.
            NativeClaim released;
            ManageGuard guard{*this};
            Slot& s = _slots[reserved];
            if (s.state == SlotState::Constructing && s.generation == generation) {
                released = releaseSlot(s);
            }
            rollback.dismiss();
            return lhal::v2::make_unexpected(err);
        }
        // A registry-owned bus must not be closed around the registry.
        made.value()->markRegistryBound();

        ManageGuard guard{*this};
        Slot& s = _slots[reserved];
        // Constructing slots are touched only by their reserving caller:
        // close/closeDomain report BUSY and never change them.
        s.bus   = std::move(made.value());
        s.state = SlotState::Live;
        rollback.dismiss();
        if (created) *created = true;
        return makeToken(reserved, s);
    }

    /*! @brief `acquireOrFind` for a bus that uses no native resource that can be named. */
    template <class ValidateFn, class MakeFn>
    result_t<BusHandleToken> acquireOrFind(uint8_t owner_domain_id, types::bus_kind_t kind, BusRole role,
                                           const ResourceKey& key, const BindingDescriptor& binding,
                                           ValidateFn&& validate, MakeFn&& make)
    {
        NativeClaim none;
        return acquireOrFind(owner_domain_id, kind, role, key, binding, none, std::forward<ValidateFn>(validate),
                             std::forward<MakeFn>(make));
    }

    /*! @brief `acquireOrFind` with no binding descriptor and no hit validation. */
    template <class MakeFn>
    result_t<BusHandleToken> acquireOrFind(uint8_t owner_domain_id, types::bus_kind_t kind, BusRole role,
                                           const ResourceKey& key, MakeFn&& make)
    {
        return acquireOrFind(
            owner_domain_id, kind, role, key, BindingDescriptor{}, [](IBus&) -> result_t<void> { return {}; },
            std::forward<MakeFn>(make));
    }

    /*!
      @brief Enter the lifetime gate for one Access (or one bus-wide operation).

      On success the slot's in-flight count is incremented and the bus is
      returned; it stays alive until the matching `leaveAccess`. The caller
      takes the bus's access lock afterwards and must call `leaveAccess` once
      the lock is released or could not be taken.

      Returns `CLOSED` for an invalid token, a token whose generation no
      longer matches, or a slot that is not `Live`. Returns
      `INVALID_ARGUMENT` when the token or slot has a different kind or role
      than expected.
     */
    result_t<IBus*> enterAccess(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role)
    {
        return enterForDomain(token, expected_kind, expected_role, 0);
    }

private:
    result_t<IBus*> enterForDomain(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                                   uint8_t expected_domain_id)
    {
        if (!token.valid() || token.slot >= kCapacity) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        if (token.busKind() != expected_kind || token.busRole() != expected_role) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        IBus* bus = nullptr;
        error::error_t err;
#if LHAL_REGISTRY_GATE_SHORTLOCK
        // Fast path: the managing flag is down (no registry operation is
        // between raising and lowering it), so the check and the count change
        // are done inside the short lock alone.
        _gate.lock();
        if (!_managing) {
            err = admitGated(token, expected_kind, expected_role, expected_domain_id, bus);
            _gate.unlock();
        } else {
            _gate.unlock();
            err = enterSlow(token, expected_kind, expected_role, expected_domain_id, bus);
        }
#else
        {
            Guard guard{_mutex};
            err = admitGated(token, expected_kind, expected_role, expected_domain_id, bus);
        }
#endif
        if (err != error::error_t::OK) {
            return lhal::v2::make_unexpected(err);
        }
        return bus;
    }

public:
    /*!
      @brief Leave the lifetime gate entered by a successful `enterAccess`.

      Returns `INVALID_STATE` when no matching entry is outstanding (a caller
      contract violation, including a token whose kind or role differs from
      the slot); the registry state is not changed in that case.
     */
    result_t<void> leaveAccess(BusHandleToken token)
    {
        if (!token.valid() || token.slot >= kCapacity) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        error::error_t err;
#if LHAL_REGISTRY_GATE_SHORTLOCK
        _gate.lock();
        if (!_managing) {
            err = dismissGated(token);
            _gate.unlock();
        } else {
            _gate.unlock();
            err = leaveSlow(token);
        }
#else
        {
            Guard guard{_mutex};
            err = dismissGated(token);
        }
#endif
        if (err != error::error_t::OK) {
            return lhal::v2::make_unexpected(err);
        }
        return {};
    }

    /*!
      @brief Query whether a live bus has been quarantined as broken.

      Returns `CLOSED` if the handle names a closed or invalid slot,
      `INVALID_ARGUMENT` if kind or role mismatches, otherwise the bus's
      unified broken state (`IBus::isBroken()`).
     */
    result_t<bool> isBroken(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                            uint8_t expected_domain_id = 0)
    {
        return queryLiveBus(token, expected_kind, expected_role, expected_domain_id,
                            [](const IBus& b) { return b.isBroken(); });
    }

    /*! @brief Query the static-storage backend name of a live bus. */
    result_t<const char*> backendName(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                                      uint8_t expected_domain_id = 0)
    {
        return queryLiveBus(token, expected_kind, expected_role, expected_domain_id,
                            [](const IBus& b) { return b.backendName(); });
    }

    /*! @brief Query the backend kind (Hardware / Software) of a live bus. */
    result_t<types::backend_kind_t> backendKind(BusHandleToken token, types::bus_kind_t expected_kind,
                                                BusRole expected_role, uint8_t expected_domain_id = 0)
    {
        return queryLiveBus(token, expected_kind, expected_role, expected_domain_id,
                            [](const IBus& b) { return b.backendKind(); });
    }

    /*! @brief Query the upper frequency ceiling (Hz, 0 = unknown) of a live bus. */
    result_t<uint32_t> maxFrequency(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                                    uint8_t expected_domain_id = 0)
    {
        return queryLiveBus(token, expected_kind, expected_role, expected_domain_id,
                            [](const IBus& b) { return b.maxFrequency(); });
    }

    /*! @brief Query the most recently applied effective frequency (Hz, 0 = unset/unknown) of a live bus. */
    result_t<uint32_t> effectiveFrequency(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                                          uint8_t expected_domain_id = 0)
    {
        return queryLiveBus(token, expected_kind, expected_role, expected_domain_id,
                            [](const IBus& b) { return b.effectiveFrequency(); });
    }

private:
    template <class Fn>
    auto queryLiveBus(BusHandleToken token, types::bus_kind_t expected_kind, BusRole expected_role,
                      uint8_t expected_domain_id, Fn&& fn) -> result_t<decltype(fn(*static_cast<const IBus*>(nullptr)))>
    {
        auto entered = enterForDomain(token, expected_kind, expected_role, expected_domain_id);
        if (!entered.has_value()) return lhal::v2::make_unexpected(entered.error());
        // A counted reader keeps the bus and its owner stable through the virtual call.
        struct Reader {
            GlobalBusRegistry& registry;
            BusHandleToken token;
            ~Reader()
            {
                (void)registry.leaveAccess(token);
            }
        } reader{*this, token};
        if (*entered == nullptr) return lhal::v2::make_unexpected(error::error_t::CLOSED);
        return fn(static_cast<const IBus&>(**entered));
    }

public:
    /*!
      @brief Count one remote-session wire ID that refers to this bus.

      Also taken by any other holder that keeps the bus registered under an
      id outside an Access (a bytecode runner binding of a handle-bound
      accessor). While any are counted, `close` and `closeDomain` return
      `BUSY`, and `closeDomainBestEffort` leaves the bus as it is.
      `CLOSED` when the token no longer names a live bus, `INVALID_ARGUMENT`
      when its kind or role differs from the slot.
     */
    result_t<void> retainWireRef(BusHandleToken token)
    {
        if (!token.valid() || token.slot >= kCapacity) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        ManageGuard guard{*this};
        Slot& s = _slots[token.slot];
        if (s.state != SlotState::Live || s.generation != token.generation) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        if (s.kind != token.busKind() || s.role != token.busRole()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (s.remote_wire_refs == std::numeric_limits<uint32_t>::max()) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        ++s.remote_wire_refs;
        return {};
    }

    /*!
      @brief Release one count taken by `retainWireRef`.

      `INVALID_STATE` when none is outstanding for this token (including a
      kind or role mismatch); nothing changes in that case.
     */
    result_t<void> releaseWireRef(BusHandleToken token)
    {
        if (!token.valid() || token.slot >= kCapacity) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        ManageGuard guard{*this};
        Slot& s = _slots[token.slot];
        if (!namedBy(s, token) || s.remote_wire_refs == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        --s.remote_wire_refs;
        return {};
    }

    /*!
      @brief Close the bus named by `token` and free its slot.

      - A token whose bus is already closed (or an invalid token) returns
        `CLOSED`. Closing is therefore not silently idempotent: the second
        caller learns that the handle no longer names a bus.
      - `BUSY`, with no state change, while an Access is in flight or waiting
        for the bus lock, while remote wire IDs refer to the bus, or while the
        slot is being constructed or closed by another caller.
      - Otherwise the slot becomes `Closing` and its generation advances
        before the registry mutex is released, so new `enterAccess` calls are
        refused immediately. Teardown and destruction run outside the mutex.
      - Teardown success frees the slot (retiring it when the generation is
        exhausted). A teardown that reports no mutation restores the slot and
        its generation unchanged and returns the error. A partial or unknown
        teardown, or an exception thrown by it, keeps the bus in
        `Quarantined` (the error is returned); calling `close` again with the
        same token, or `closeDomain`, retries it.
      - A bus that reports it was already closed has nothing left to tear
        down: it is destroyed and the slot is freed as on success.
     */
    result_t<void> close(BusHandleToken token)
    {
        return closeInternal(token, false, 0);
    }

    /*!
      @brief Close every bus owned by `owner_domain_id` (the `Hal::end()` path).

      Checked before anything is closed: if any slot of the domain has an
      Access in flight or waiting, remote wire IDs, or is `Constructing` /
      `Closing`, returns `BUSY` and closes nothing. Otherwise every `Live` and
      `Quarantined` slot of the domain becomes `Closing` (live slots advance
      their generation) in one critical section, and teardown then runs
      outside the mutex slot by slot. Slots whose teardown fails (or throws)
      are left `Quarantined` with their bus, and the first error is returned;
      calling `closeDomain` again retries them. Until the last teardown has
      finished, `acquireOrFind` and `closeDomain` for the same domain return
      `BUSY`. Slots of other domains are never touched.

      A bus whose teardown reports that it changed nothing gets its old
      handles back only when the whole call changed nothing. Once any bus of
      the call was closed or quarantined the domain is part-way closed, and
      such a bus is quarantined too: none of the handles issued before the
      call is accepted again.
     */
    result_t<void> closeDomain(uint8_t owner_domain_id)
    {
        const auto closed = closeDomainImpl(owner_domain_id, false);
        if (!closed.ok()) {
            return lhal::v2::make_unexpected(closed.error);
        }
        return {};
    }

    /*! @brief What one `closeDomain` call did, beyond its error. */
    struct DomainCloseResult {
        error::error_t error = error::error_t::OK;  //!< What `closeDomain` returns.
        //! This call closed or quarantined at least one bus. False when
        //! nothing changed, whatever other callers did to the domain meanwhile.
        bool mutated = false;
        //! A teardown failed because a remote peer did not confirm its
        //! release (`CloseOutcome::peer_unconfirmed`).
        bool peer_unconfirmed = false;

        bool ok(void) const
        {
            return error == error::error_t::OK;
        }
    };

    /*! @brief `closeDomain`, also reporting whether this call changed anything. */
    DomainCloseResult closeDomainDetailed(uint8_t owner_domain_id)
    {
        return closeDomainImpl(owner_domain_id, false);
    }

    /*!
      @brief Close the buses of `owner_domain_id` that can be closed now (an owner that is going away).

      Unlike `closeDomain`, a slot that is busy (an Access in flight or
      waiting, remote wire IDs, `Constructing`, or `Closing`) does not stop
      the others: every idle `Live` slot and every `Quarantined` slot of the
      domain is closed as in `closeDomain`, and the busy ones are left as
      they are. Returns the first teardown error, else `BUSY` when a busy
      slot was left, else success. `BUSY` with nothing closed while a
      `closeDomain` / `closeDomainBestEffort` of the same domain is running.
     */
    result_t<void> closeDomainBestEffort(uint8_t owner_domain_id)
    {
        const auto closed = closeDomainImpl(owner_domain_id, true);
        if (!closed.ok()) {
            return lhal::v2::make_unexpected(closed.error);
        }
        return {};
    }

    /*!
      @brief Close the bus named by `token` only if it belongs to `owner_domain_id`.

      A backend closes through this entry so that a handle issued to another
      domain (another `Hal`) cannot close that domain's bus. The owner is
      checked in the same critical section that starts the close, so the
      answer cannot be overtaken by the owner's own close: whenever the token
      names a slot of a different domain -- `Live`, `Quarantined`, or in the
      middle of being constructed or closed -- nothing is closed and
      `INVALID_ARGUMENT` is returned. Every other case behaves as
      `close(token)`.
     */
    result_t<void> closeInDomain(uint8_t owner_domain_id, BusHandleToken token)
    {
        return closeInternal(token, true, owner_domain_id);
    }

    /*!
      @brief Reserve an owner domain id for a new domain (a `Hal` or a remote connection).

      Returns the lowest free id within 1..255; id 0 is never issued (it is
      left for callers that use the registry directly). An id is free once
      it has been released and no slot of that domain remains. Returns
      `OUT_OF_RESOURCE` when every id is in use.
     */
    result_t<uint8_t> allocateDomainId(void)
    {
        ManageGuard guard{*this};
        for (unsigned id = 1; id < 256u; ++id) {
            const auto domain = static_cast<uint8_t>(id);
            if (testBit(_allocated_domains, domain) || domainClosing(domain) || occupiedLocked(domain) != 0) {
                continue;
            }
            setBit(_allocated_domains, domain, true);
            return domain;
        }
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    /*!
      @brief Return an id obtained from `allocateDomainId`.

      The id becomes reusable only once no slot of the domain remains and no
      `closeDomain` of it is in progress. Until then the release is
      remembered and completed by the close that frees the last slot, so an
      id is never handed to a new domain while buses of the old one exist.
      Releasing id 0 or an id that is not allocated does nothing.
     */
    void releaseDomainId(uint8_t owner_domain_id)
    {
        if (owner_domain_id == 0) {
            return;
        }
        ManageGuard guard{*this};
        if (!testBit(_allocated_domains, owner_domain_id)) {
            return;
        }
        setBit(_release_pending_domains, owner_domain_id, true);
        settleDomainId(owner_domain_id);
    }

    /*!
      @brief Pins every `Live` bus of one (domain, kind, role) for a bus-wide pass.

      Construction counts one in-flight access on each matching `Live` slot
      and records `{token, bus}`; destruction leaves every one of them. While
      the snapshot exists, `close` and `closeDomain` of those buses return
      `BUSY`, so a pass such as `commitBuses` can wait for bus locks and swap
      backends without the registry mutex held and without a bus being
      destroyed underneath it.

      A matching slot that cannot be pinned -- one being constructed or
      closed, a `Quarantined` one, or one whose in-flight count is saturated
      -- is left out and makes the snapshot `incomplete()`. Such a bus may
      still hold a resource (a hardware controller) that the pinned buses do
      not account for, so a pass that rebuilds shared bookkeeping from the
      snapshot must not run on an incomplete one.
     */
    class LiveSnapshot {
    public:
        struct Entry {
            BusHandleToken token{};
            IBus* bus = nullptr;
        };

        LiveSnapshot(GlobalBusRegistry& registry, uint8_t owner_domain_id, types::bus_kind_t kind, BusRole role)
            : _registry{registry}
        {
            ManageGuard guard{registry};
            for (size_t i = 0; i < kCapacity; ++i) {
                Slot& s = registry._slots[i];
                if (s.state == SlotState::Empty || s.owner_domain_id != owner_domain_id || s.kind != kind ||
                    s.role != role) {
                    continue;
                }
                if (s.state != SlotState::Live || s.inflight_count == std::numeric_limits<uint32_t>::max()) {
                    _incomplete = true;
                    continue;
                }
                ++s.inflight_count;
                _entries[_count].token = makeToken(i, s);
                _entries[_count].bus   = s.bus.get();
                ++_count;
            }
        }
        ~LiveSnapshot()
        {
            for (size_t i = 0; i < _count; ++i) {
                auto left = _registry.leaveAccess(_entries[i].token);
                LHAL_ASSERT(left.has_value(), "snapshot pin was not counted");
                (void)left;
            }
        }
        LiveSnapshot(const LiveSnapshot&)            = delete;
        LiveSnapshot& operator=(const LiveSnapshot&) = delete;

        size_t size(void) const
        {
            return _count;
        }
        /*! @brief Whether a matching slot could not be pinned (in transition, quarantined, or saturated). */
        bool incomplete(void) const
        {
            return _incomplete;
        }
        const Entry& operator[](size_t index) const
        {
            return _entries[index];
        }

    private:
        GlobalBusRegistry& _registry;
        Entry _entries[kCapacity];
        size_t _count    = 0;
        bool _incomplete = false;
    };

    /*! @brief The live bus of `key` whatever native resource it is bound to, or an invalid token. */
    BusHandleToken findLive(uint8_t owner_domain_id, types::bus_kind_t kind, BusRole role, const ResourceKey& key) const
    {
        ManageGuard guard{*this};
        for (size_t i = 0; i < kCapacity; ++i) {
            const Slot& s = _slots[i];
            if (s.state == SlotState::Live && s.owner_domain_id == owner_domain_id && s.kind == kind &&
                s.role == role && s.key == key) {
                return makeToken(i, s);
            }
        }
        return {};
    }

    /*! @brief Whether this generation can admit an Access or wire reference. */
    bool isLive(BusHandleToken token) const
    {
        if (!token.valid() || token.slot >= kCapacity) return false;
        ManageGuard guard{*this};
        return namedBy(_slots[token.slot], token);
    }

    /*! @brief Whether this generation still owns a slot, including teardown and quarantine. */
    bool contains(BusHandleToken token) const
    {
        if (!token.valid() || token.slot >= kCapacity) return false;
        ManageGuard guard{*this};
        const Slot& slot = _slots[token.slot];
        return namedBy(slot, token) ||
               ((slot.state == SlotState::Closing || slot.state == SlotState::Quarantined) && closedBy(slot, token));
    }

    /*! @brief Number of slots that are not `Empty` (live, in transition, or quarantined). */
    size_t occupiedCount(void) const
    {
        ManageGuard guard{*this};
        size_t n = 0;
        for (size_t i = 0; i < kCapacity; ++i) {
            if (_slots[i].state != SlotState::Empty) {
                ++n;
            }
        }
        return n;
    }

    /*! @brief Number of non-`Empty` slots owned by `owner_domain_id`. */
    size_t occupiedCount(uint8_t owner_domain_id) const
    {
        ManageGuard guard{*this};
        return occupiedLocked(owner_domain_id);
    }

    /*!
      @brief What the buses of one owner domain are doing right now.

      A snapshot: `busy()` is the condition under which `closeDomain` closes
      nothing and returns `BUSY`. `Hal::end` reads it to say what is in the
      way, and to tell a close that changed nothing from one that got
      part of the way.
     */
    struct DomainUsage {
        uint16_t live            = 0;  //!< `Live` slots, idle or not.
        uint16_t quarantined     = 0;  //!< Slots kept after a failed close.
        uint16_t in_transition   = 0;  //!< `Constructing` or `Closing` slots.
        uint16_t in_access       = 0;  //!< Slots with an Access in progress or waiting.
        uint16_t wire_referenced = 0;  //!< Slots that still hold remote wire IDs.

        bool busy(void) const
        {
            return in_transition != 0 || in_access != 0 || wire_referenced != 0;
        }
    };
    DomainUsage domainUsage(uint8_t owner_domain_id) const
    {
        DomainUsage usage;
        ManageGuard guard{*this};
        for (size_t i = 0; i < kCapacity; ++i) {
            const Slot& s = _slots[i];
            if (s.state == SlotState::Empty || s.owner_domain_id != owner_domain_id) {
                continue;
            }
            if (s.state == SlotState::Live) {
                ++usage.live;
            } else if (s.state == SlotState::Quarantined) {
                ++usage.quarantined;
            } else {
                ++usage.in_transition;
            }
            if (s.inflight_count != 0) {
                ++usage.in_access;
            }
            if (s.remote_wire_refs != 0) {
                ++usage.wire_referenced;
            }
        }
        return usage;
    }

    /*! @brief Whether `owner_domain_id` is currently issued by `allocateDomainId` (release may be pending). */
    bool domainIdAllocated(uint8_t owner_domain_id) const
    {
        ManageGuard guard{*this};
        return testBit(_allocated_domains, owner_domain_id);
    }

private:
    friend struct GlobalBusRegistryTestAccess;

    using Guard = runtime::MutexGuard;

#if LHAL_REGISTRY_GATE_SHORTLOCK
    // Short lock around the managing flag and the in-flight counts. On ESP
    // targets it is a FreeRTOS critical section (interrupts masked on this
    // core, spinlock against the other), so what runs inside must not loop,
    // wait, or call out: one flag test and one slot's check and count change.
    class GateLock {
    public:
        void lock(void) const
        {
#if LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
            portENTER_CRITICAL(&_mux);
#else
            while (_flag.test_and_set(std::memory_order_acquire)) {
            }
#endif
        }
        void unlock(void) const
        {
#if LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
            portEXIT_CRITICAL(&_mux);
#else
            _flag.clear(std::memory_order_release);
#endif
        }

    private:
        friend struct GlobalBusRegistryTestAccess;
#if LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
        mutable ::portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
#else
        mutable std::atomic_flag _flag = ATOMIC_FLAG_INIT;
#endif
    };
#endif

    // The managing flag held up for the lifetime of the object (no-op where
    // the gate has no short lock).
    class ManagingFlag {
    public:
        explicit ManagingFlag(const GlobalBusRegistry& registry)
#if LHAL_REGISTRY_GATE_SHORTLOCK
            : _registry{registry}
#endif
        {
#if LHAL_REGISTRY_GATE_SHORTLOCK
            LHAL_REGISTRY_GATE_TEST_POINT_(ManageRaise);
            _registry._gate.lock();
            _registry._managing = true;
            _registry._gate.unlock();
#else
            (void)registry;
#endif
        }
        ~ManagingFlag()
        {
#if LHAL_REGISTRY_GATE_SHORTLOCK
            LHAL_REGISTRY_GATE_TEST_POINT_(ManageLower);
            _registry._gate.lock();
            _registry._managing = false;
            _registry._gate.unlock();
#endif
        }
        ManagingFlag(const ManagingFlag&)            = delete;
        ManagingFlag& operator=(const ManagingFlag&) = delete;

#if LHAL_REGISTRY_GATE_SHORTLOCK
    private:
        const GlobalBusRegistry& _registry;
#endif
    };

    // Held by every registry operation other than the Access gate itself.
    // Takes the mutex, then raises the managing flag so that enterAccess /
    // leaveAccess fall back to the mutex until the flag is lowered. While the
    // flag is up no gate call reads a slot or changes a count, so the holder
    // may read and write slots (counts included) without the short lock.
    // Between two holders (after one lowers the flag, before the next raises
    // it) gate calls pass again; each holder keeps them out only while its
    // own flag is up.
    class ManageGuard {
    public:
        explicit ManageGuard(const GlobalBusRegistry& registry) : _guard{registry._mutex}, _flag{registry}
        {
        }
        ManageGuard(const ManageGuard&)            = delete;
        ManageGuard& operator=(const ManageGuard&) = delete;

    private:
#if defined(LHAL_TEST_REGISTRY_GATE_HOOKS)
        struct Arrive {
            Arrive(void)
            {
                LHAL_REGISTRY_GATE_TEST_POINT_(ManageArrive);
            }
        } _arrive;
#endif
        // Member order is the protocol: the mutex is taken before the flag is
        // raised and released only after the flag is lowered. Releasing it
        // first would let the next holder run with the flag down.
        Guard _guard;
        ManagingFlag _flag;
    };

    // Check and count one entry. Called with the short lock held (with the
    // mutex where the gate has no short lock).
    [[gnu::always_inline]] inline error::error_t admitGated(const BusHandleToken& token,
                                                            types::bus_kind_t expected_kind, BusRole expected_role,
                                                            uint8_t expected_domain_id, IBus*& bus)
    {
        LHAL_REGISTRY_GATE_TEST_POINT_(CountChange);
        Slot& s = _slots[token.slot];
        if (s.state != SlotState::Live || s.generation != token.generation) {
            return error::error_t::CLOSED;
        }
        // Reject foreign queries before checking or changing the reader count.
        if (s.kind != expected_kind || s.role != expected_role ||
            (expected_domain_id && s.owner_domain_id != expected_domain_id)) {
            return error::error_t::INVALID_ARGUMENT;
        }
        if (s.inflight_count == std::numeric_limits<uint32_t>::max()) {
            return error::error_t::BUSY;
        }
        ++s.inflight_count;
        bus = s.bus.get();
        return error::error_t::OK;
    }
    // Check and uncount one entry. Same lock as admitGated.
    [[gnu::always_inline]] inline error::error_t dismissGated(const BusHandleToken& token)
    {
        LHAL_REGISTRY_GATE_TEST_POINT_(CountChange);
        Slot& s = _slots[token.slot];
        // An outstanding entry keeps the slot Live with this generation.
        if (!namedBy(s, token) || s.inflight_count == 0) {
            return error::error_t::INVALID_STATE;
        }
        --s.inflight_count;
        return error::error_t::OK;
    }
#if LHAL_REGISTRY_GATE_SHORTLOCK
    // A management operation held the flag: wait for it on the mutex, then
    // check again (the slot may have been closed meanwhile). The flag is not
    // raised here, so fast-path calls may run alongside: the count still
    // changes only under the short lock.
    [[gnu::noinline]] error::error_t enterSlow(const BusHandleToken& token, types::bus_kind_t expected_kind,
                                               BusRole expected_role, uint8_t expected_domain_id, IBus*& bus)
    {
        LHAL_REGISTRY_GATE_TEST_POINT_(EnterSlow);
        Guard guard{_mutex};
        LHAL_REGISTRY_GATE_TEST_POINT_(EnterSlowLocked);
        _gate.lock();
        const auto err = admitGated(token, expected_kind, expected_role, expected_domain_id, bus);
        _gate.unlock();
        return err;
    }
    [[gnu::noinline]] error::error_t leaveSlow(const BusHandleToken& token)
    {
        LHAL_REGISTRY_GATE_TEST_POINT_(LeaveSlow);
        Guard guard{_mutex};
        LHAL_REGISTRY_GATE_TEST_POINT_(LeaveSlowLocked);
        _gate.lock();
        const auto err = dismissGated(token);
        _gate.unlock();
        return err;
    }
#endif

    struct Slot {
        std::unique_ptr<IBus> bus;
        ResourceKey key;
        BindingDescriptor binding;
        // The native resource this bus uses; held from the reservation until the slot is empty.
        NativeClaim claim;
        // Starts at 1 so an issued token never carries the invalid generation 0.
        uint32_t generation       = 1;
        uint32_t inflight_count   = 0;
        uint32_t remote_wire_refs = 0;
        types::bus_kind_t kind    = types::bus_kind_t::Unknown;
        BusRole role              = BusRole::Master;
        SlotState state           = SlotState::Empty;
        uint8_t owner_domain_id   = 0;
    };

    GlobalBusRegistry(void) = default;

    // close() and closeInDomain(). The owner check, the generation/state
    // check, and the transition to Closing share one critical section: an
    // owner check made earlier could be overtaken by the owner's own close
    // restoring the slot (a teardown that reported no mutation) or leaving it
    // quarantined, after which this call would close another domain's bus.
    result_t<void> closeInternal(BusHandleToken token, bool check_domain, uint8_t owner_domain_id)
    {
        if (!token.valid() || token.slot >= kCapacity) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        std::unique_ptr<IBus> taken;
        // Constructed before any registry Guard below, so on unwinding it runs
        // after those Guards have released the mutex.
        TeardownGuard teardown_guard{*this, token.slot, taken};
        bool retry = false;
        {
            ManageGuard guard{*this};
            Slot& s                 = _slots[token.slot];
            const bool live         = s.state == SlotState::Live && s.generation == token.generation;
            const bool quarantined  = s.state == SlotState::Quarantined && closedBy(s, token);
            const bool closing      = s.state == SlotState::Closing && closedBy(s, token);
            const bool constructing = s.state == SlotState::Constructing && s.generation == token.generation;
            if (!live && !quarantined && !closing && !constructing) {
                return lhal::v2::make_unexpected(error::error_t::CLOSED);
            }
            // The token points at this slot: a caller of another domain learns
            // nothing about its progress and can never act on it.
            if (check_domain && s.owner_domain_id != owner_domain_id) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            if (live) {
                if (s.kind != token.busKind() || s.role != token.busRole()) {
                    return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
                }
                if (s.inflight_count != 0 || s.remote_wire_refs != 0) {
                    return lhal::v2::make_unexpected(error::error_t::BUSY);
                }
                s.state = SlotState::Closing;
                ++s.generation;
                taken = std::move(s.bus);
            } else if (quarantined) {
                s.state = SlotState::Closing;
                taken   = std::move(s.bus);
                retry   = true;
            } else {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
        }

        const auto outcome = taken->closeWithOutcome();
        if (teardownFinished(*taken, outcome)) {
            // Destroy before the slot becomes reusable: a new bus for the same
            // resource must not be constructed while this one is still tearing down.
            // The native claim outlives both: it is returned only after the
            // slot is empty (and after the mutex is released), so no window
            // exists in which the resource looks free while this slot is still
            // Closing.
            taken.reset();
            NativeClaim released;
            ManageGuard guard{*this};
            released = releaseSlot(_slots[token.slot]);
            return {};
        }

        ManageGuard guard{*this};
        Slot& s = _slots[token.slot];
        s.bus   = std::move(taken);
        // Single-bus close restores on NoMutation alone (!retry only:
        // a retry started from Quarantined, whose generation was not
        // advanced when taken, so restoring it to Live would resurrect a
        // quarantined bus and corrupt the generation). Unlike
        // closeDomainImpl(), peer_unconfirmed does not quarantine here:
        // this caller owns the one handle, gets the outcome as its
        // return value, and retries the same close explicitly.
        if (outcome.disposition == CloseDisposition::NoMutation && !retry) {
            // Nothing changed: the handles issued for this bus stay valid.
            --s.generation;
            s.state = SlotState::Live;
        } else {
            s.state = SlotState::Quarantined;
        }
        return lhal::v2::make_unexpected(outcome.error_code);
    }

    // closeDomain() (all or nothing) and closeDomainBestEffort() (skip busy slots).
    DomainCloseResult closeDomainImpl(uint8_t owner_domain_id, bool best_effort)
    {
        DomainCloseResult result;
        std::unique_ptr<IBus> taken[kCapacity];
        bool was_live[kCapacity] = {};
        // Live before the call and untouched by its teardown: what becomes
        // of these is decided after the last teardown (see below).
        bool unchanged[kCapacity] = {};
        DomainTeardownGuard teardown_guard{*this, owner_domain_id, taken};
        bool skipped = false;
        {
            ManageGuard guard{*this};
            if (domainClosing(owner_domain_id)) {
                result.error = error::error_t::BUSY;
                return result;
            }
            const auto busy = [](const Slot& s) {
                return s.state == SlotState::Constructing || s.state == SlotState::Closing || s.inflight_count != 0 ||
                       s.remote_wire_refs != 0;
            };
            if (!best_effort) {
                for (size_t i = 0; i < kCapacity; ++i) {
                    const Slot& s = _slots[i];
                    if (s.state != SlotState::Empty && s.owner_domain_id == owner_domain_id && busy(s)) {
                        result.error = error::error_t::BUSY;
                        return result;
                    }
                }
            }
            for (size_t i = 0; i < kCapacity; ++i) {
                Slot& s = _slots[i];
                if (s.state == SlotState::Empty || s.owner_domain_id != owner_domain_id) {
                    continue;
                }
                if (busy(s)) {
                    skipped = true;
                    continue;
                }
                if (s.state == SlotState::Live) {
                    was_live[i] = true;
                    ++s.generation;
                }
                s.state  = SlotState::Closing;
                taken[i] = std::move(s.bus);
            }
            setDomainClosing(owner_domain_id, true);
            teardown_guard.arm();
        }

        error::error_t first_error = error::error_t::OK;
        for (size_t i = 0; i < kCapacity; ++i) {
            if (!taken[i]) {
                continue;
            }
            const auto outcome = taken[i]->closeWithOutcome();
            if (teardownFinished(*taken[i], outcome)) {
                taken[i].reset();
                result.mutated = true;
                NativeClaim released;
                ManageGuard guard{*this};
                released = releaseSlot(_slots[i]);
                continue;
            }
            if (first_error == error::error_t::OK) {
                first_error = outcome.error_code;
            }
            if (outcome.peer_unconfirmed) {
                result.peer_unconfirmed = true;
            }
            if (teardownUnchanged(outcome)) {
                if (was_live[i]) {
                    // Kept in `taken` (the slot stays Closing) until every
                    // teardown has run. If one of those throws, the guard
                    // quarantines it with the rest.
                    unchanged[i] = true;
                    continue;
                }
            } else {
                result.mutated = true;
            }
            ManageGuard guard{*this};
            _slots[i].bus   = std::move(taken[i]);
            _slots[i].state = SlotState::Quarantined;
        }
        {
            ManageGuard guard{*this};
            for (size_t i = 0; i < kCapacity; ++i) {
                if (!unchanged[i]) {
                    continue;
                }
                _slots[i].bus = std::move(taken[i]);
                if (result.mutated) {
                    // The domain is part-way closed: the generation stays
                    // advanced, so no handle from before the call is accepted.
                    _slots[i].state = SlotState::Quarantined;
                } else {
                    // Nothing changed: the handles issued for this bus stay valid.
                    --_slots[i].generation;
                    _slots[i].state = SlotState::Live;
                }
            }
        }
        if (first_error != error::error_t::OK) {
            result.error = first_error;
        } else if (skipped) {
            result.error = error::error_t::BUSY;
        }
        return result;
    }

    // Restore test for closeDomainImpl() only: the teardown changed
    // nothing and no peer state is left unconfirmed, so the bus may go
    // back to Live with its handles still valid. closeInternal() uses
    // the plainer NoMutation test instead (see there for why).
    static bool teardownUnchanged(const CloseOutcome& outcome)
    {
        return outcome.disposition == CloseDisposition::NoMutation && !outcome.peer_unconfirmed;
    }

    // A bus whose teardown succeeded, or whose lifecycle state is already Closed,
    // has no teardown left. A barrier/backend NoMutation(CLOSED) on an Open bus
    // did not close the bus and must not destroy it.
    static bool teardownFinished(const IBus& bus, const CloseOutcome& outcome)
    {
        return outcome.disposition == CloseDisposition::Success ||
               (outcome.disposition == CloseDisposition::NoMutation && outcome.error_code == error::error_t::CLOSED &&
                bus._close_state.load(std::memory_order_acquire) == IBus::CloseState::Closed);
    }

    // Puts a bus whose teardown threw back into its slot as Quarantined.
    class TeardownGuard {
    public:
        TeardownGuard(GlobalBusRegistry& registry, size_t index, std::unique_ptr<IBus>& taken)
            : _registry{registry}, _index{index}, _taken{taken}
        {
        }
        ~TeardownGuard()
        {
            if (_taken) {
                ManageGuard guard{_registry};
                _registry._slots[_index].bus   = std::move(_taken);
                _registry._slots[_index].state = SlotState::Quarantined;
            }
        }
        TeardownGuard(const TeardownGuard&)            = delete;
        TeardownGuard& operator=(const TeardownGuard&) = delete;

    private:
        GlobalBusRegistry& _registry;
        size_t _index;
        std::unique_ptr<IBus>& _taken;
    };

    // Quarantines every bus still held when closeDomain unwinds, and ends the
    // domain's closing period on every exit once it has been armed.
    class DomainTeardownGuard {
    public:
        DomainTeardownGuard(GlobalBusRegistry& registry, uint8_t domain, std::unique_ptr<IBus> (&taken)[kCapacity])
            : _registry{registry}, _domain{domain}, _taken{taken}
        {
        }
        ~DomainTeardownGuard()
        {
            if (!_armed) {
                return;
            }
            ManageGuard guard{_registry};
            for (size_t i = 0; i < kCapacity; ++i) {
                if (_taken[i]) {
                    _registry._slots[i].bus   = std::move(_taken[i]);
                    _registry._slots[i].state = SlotState::Quarantined;
                }
            }
            _registry.setDomainClosing(_domain, false);
            _registry.settleDomainId(_domain);
        }
        DomainTeardownGuard(const DomainTeardownGuard&)            = delete;
        DomainTeardownGuard& operator=(const DomainTeardownGuard&) = delete;
        void arm(void)
        {
            _armed = true;
        }

    private:
        GlobalBusRegistry& _registry;
        uint8_t _domain;
        std::unique_ptr<IBus> (&_taken)[kCapacity];
        bool _armed = false;
    };

    using DomainBits = uint32_t[256u / 32u];

    static bool testBit(const DomainBits& bits, uint8_t domain)
    {
        return (bits[domain / 32u] & (1u << (domain % 32u))) != 0;
    }
    static void setBit(DomainBits& bits, uint8_t domain, bool value)
    {
        const uint32_t bit = 1u << (domain % 32u);
        if (value) {
            bits[domain / 32u] |= bit;
        } else {
            bits[domain / 32u] &= ~bit;
        }
    }
    bool domainClosing(uint8_t domain) const
    {
        return testBit(_closing_domains, domain);
    }
    void setDomainClosing(uint8_t domain, bool closing)
    {
        setBit(_closing_domains, domain, closing);
    }
    size_t occupiedLocked(uint8_t domain) const
    {
        size_t n = 0;
        for (size_t i = 0; i < kCapacity; ++i) {
            if (_slots[i].state != SlotState::Empty && _slots[i].owner_domain_id == domain) {
                ++n;
            }
        }
        return n;
    }
    // Completes a deferred releaseDomainId once the domain has no slot left.
    // Called with the registry mutex held.
    void settleDomainId(uint8_t domain)
    {
        if (domain == 0 || !testBit(_release_pending_domains, domain) || domainClosing(domain) ||
            occupiedLocked(domain) != 0) {
            return;
        }
        setBit(_release_pending_domains, domain, false);
        setBit(_allocated_domains, domain, false);
    }
    // clearSlot plus the deferred domain-id release. Called with the registry
    // mutex held; the returned claim must be destroyed after it is released.
    NativeClaim releaseSlot(Slot& s)
    {
        const uint8_t domain = s.owner_domain_id;
        NativeClaim claim    = std::move(s.claim);
        clearSlot(s);
        settleDomainId(domain);
        return claim;
    }

    // Returns a reservation to Empty if the factory exits by an exception.
    class ReservationRollback {
    public:
        ReservationRollback(GlobalBusRegistry& registry, size_t index, uint32_t generation)
            : _registry{&registry}, _index{index}, _generation{generation}
        {
        }
        ~ReservationRollback()
        {
            if (_registry != nullptr) {
                NativeClaim released;
                ManageGuard guard{*_registry};
                Slot& s = _registry->_slots[_index];
                if (s.state == SlotState::Constructing && s.generation == _generation) {
                    released = _registry->releaseSlot(s);
                }
            }
        }
        ReservationRollback(const ReservationRollback&)            = delete;
        ReservationRollback& operator=(const ReservationRollback&) = delete;
        void dismiss(void)
        {
            _registry = nullptr;
        }

    private:
        GlobalBusRegistry* _registry;
        size_t _index;
        uint32_t _generation;
    };

    // Each publication consumes one generation (advanced when its bus is
    // closed). A slot whose generation is exhausted is never reserved again,
    // so no handle value can ever name two different buses.
    static bool retired(const Slot& s)
    {
        return s.generation == std::numeric_limits<uint32_t>::max();
    }

    // Whether the slot holds the native resource `claim` asks for.
    static bool holdsNative(const Slot& slot, const NativeClaim& claim)
    {
        return claim.valid() && slot.claim.valid() && slot.claim.token() == claim.token();
    }

    // A Live slot currently named by this token (generation, kind, and role).
    static bool namedBy(const Slot& s, const BusHandleToken& token)
    {
        return s.state == SlotState::Live && s.generation == token.generation && s.kind == token.busKind() &&
               s.role == token.busRole();
    }

    // Closing/Quarantined slots have already advanced past the generation of
    // the handle that named them.
    static bool closedBy(const Slot& s, const BusHandleToken& token)
    {
        return s.generation - 1u == token.generation && s.kind == token.busKind() && s.role == token.busRole();
    }

    static BusHandleToken makeToken(size_t index, const Slot& s)
    {
        BusHandleToken token;
        token.slot       = static_cast<uint8_t>(index);
        token.kind       = static_cast<uint8_t>(s.kind);
        token.role       = static_cast<uint8_t>(s.role);
        token.generation = s.generation;
        return token;
    }

    // Keeps the generation: a reservation that was never published issued no
    // handle, and a closed slot has already advanced its generation.
    static void clearSlot(Slot& s)
    {
        s.bus.reset();
        s.key              = {};
        s.binding          = {};
        s.inflight_count   = 0;
        s.remote_wire_refs = 0;
        s.kind             = types::bus_kind_t::Unknown;
        s.role             = BusRole::Master;
        s.state            = SlotState::Empty;
        s.owner_domain_id  = 0;
    }

    Slot _slots[kCapacity];
    // One bit per owner domain id whose closeDomain teardown is in progress.
    DomainBits _closing_domains = {};
    // Ids issued by allocateDomainId (bit 0 is never issued) and ids whose
    // release waits for the domain's last slot to be freed.
    DomainBits _allocated_domains       = {};
    DomainBits _release_pending_domains = {};
    mutable runtime::Mutex _mutex;
#if LHAL_REGISTRY_GATE_SHORTLOCK
    // Guarded by _gate. Raised only by a holder of _mutex (ManageGuard).
    mutable GateLock _gate;
    mutable bool _managing = false;
#endif
};

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_GLOBAL_REGISTRY_HPP_
