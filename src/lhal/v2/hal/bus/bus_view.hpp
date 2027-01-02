// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_BUS_VIEW_HPP_
#define LHAL_BUS_BUS_VIEW_HPP_

#include "./bus.hpp"
#include "./bus_handle.hpp"
#include "./global_registry.hpp"
#include "./hal_backend.hpp"
#include "./acquire_log.hpp"

#include <memory>
#include <type_traits>
#include <utility>

/*!
  @namespace lhal::v2::bus
  @brief BusViewCore: the kind-neutral spine shared by every kind's BusView.
 */
namespace lhal::v2::bus {

/*!
  @brief Result of an acquisition that also reports whether this call created the bus.

  Callers that only close buses they created themselves (e.g. board bring-up or
  external drivers sharing an application-opened bus) inspect `created`.
 */
template <class Handle>
struct AcquiredBus {
    Handle handle{};
    bool created = false;
};

template <class Handle>
class OwnedBus;

/*!
  @brief Kind-neutral BusView spine, parameterized by a per-kind Traits type.

  Every kind's `BusView` (i2c::BusView, spi::BusView, uart::BusView,
  i2s::BusView, pdm::BusView) delegates registry and allocation to the HAL backend through
  the identical portable-acquire / logical-acquire / commit / close surface;
  the only per-kind variation is whether `hardwareInUse()` forwards to the
  backend (I2C / SPI) or is always zero (UART / I2S / PDM). The
  `Traits` supplies: `IBus`, `IBusConfig`, `LogicalBusConfig`, `BusType`,
  `BusHandle`, `KIND`, `MANAGED_ALLOCATION`, and the identity / compatibility helpers
  (`identityFromConfig`, `identityFromLogical`, `configCompatible`). Static
  kinds also supply `portableConfig` to translate logical pins.
 */
template <class Traits>
class BusViewCore {
public:
    using IBus                              = typename Traits::IBus;
    using IBusConfig                        = typename Traits::IBusConfig;
    using LogicalBusConfig                  = typename Traits::LogicalBusConfig;
    using BusType                           = typename Traits::BusType;
    using BusHandle                         = typename Traits::BusHandle;
    using Acquired                          = AcquiredBus<BusHandle>;
    static constexpr types::bus_kind_t KIND = Traits::KIND;

    BusViewCore() : _backend{nullptr}
    {
    }
    explicit BusViewCore(IHalBackend* backend) : _backend{backend}
    {
    }
    BusViewCore(const BusViewCore&)            = delete;
    BusViewCore& operator=(const BusViewCore&) = delete;

    void setBackend(IHalBackend* backend)
    {
        _backend = backend;
    }

    /*! @brief Return whether this view is backed by a local resource domain (false for remote or unbound). */
    bool hasLocalDomain() const noexcept
    {
        return _backend != nullptr && _backend->localResourceDomain() != nullptr;
    }

    /*!
      @brief Acquire from the selected provider using only portable fields.

      The public `BusConfig` denotes the variant-independent `IBusConfig`;
      provider selection is independent of the config's concrete C++ type.
      Returns a handle to the bus, which the process-wide bus registry owns.
      Acquiring the same pins again from the same backend returns the same
      handle while the bus is open. The handle never owns the bus: copying or
      dropping it changes nothing, and the bus stays open until `close()`.
     */
    [[nodiscard]] result_t<BusHandle> acquire(const IBusConfig& cfg)
    {
        return acquirePortable(cfg, nullptr);
    }

    /*!
      @brief Like `acquire(cfg)`, also reporting whether this call created the bus.

      Built-in `LocalBackend` and `RemoteBackend` report publication accurately;
      custom `IHalBackend` implementations must override `acquireBusPortableTracked`
      for `created` to become `true` (otherwise `created` stays `false`).
     */
    [[nodiscard]] result_t<Acquired> acquireTracked(const IBusConfig& cfg)
    {
        bool created = false;
        auto res     = acquirePortable(cfg, &created);
        if (!res.has_value()) {
            return lhal::v2::make_unexpected(res.error());
        }
        return Acquired{res.value(), created};
    }

    /*!
      @brief Like `acquire(cfg, policy)`, also reporting whether this call created the bus.
     */
    template <class Policy>
    [[nodiscard]] result_t<Acquired> acquireTracked(const IBusConfig& cfg, Policy&& policy)
    {
        bool created = false;
        auto res     = acquireWithPolicy(cfg, std::forward<Policy>(policy), &created);
        if (!res.has_value()) {
            return lhal::v2::make_unexpected(res.error());
        }
        return Acquired{res.value(), created};
    }

    /*!
      @brief Acquire a bus for `cfg`, reusing any compatible already-open bus on the same wiring.

      Unlike `acquire(cfg)`, on a local backend this also accepts a bus of these
      pins that the application opened with a native policy (e.g.
      `native::borrowed(...)`), verifying wiring and `configCompatible` before
      returning `created = false`. Returns `INVALID_STATE` when an open bus on
      the same wiring has an incompatible configuration, and `INVALID_ARGUMENT`
      for malformed wiring. Otherwise acquires through the portable path and
      reports whether this call created the bus.
     */
    [[nodiscard]] result_t<Acquired> acquireOpen(const IBusConfig& cfg)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        // Remote backends do not support native policies; go straight through
        // the portable tracked path so wire-level config compatibility and
        // `created` tracking match `acquireTracked(cfg)`.
        if (_backend->localResourceDomain() == nullptr) {
            return acquireTracked(cfg);
        }
        if (!validOpenWiring<Traits>(cfg, 0)) {
            return acquireTrackedError(error::error_t::INVALID_ARGUMENT, "Check the bus pins in BusConfig");
        }
        auto existing = findOpenCompatible(cfg);
        if (!existing.has_value()) {
            return acquireTrackedError(existing.error(), "An open bus on these pins has an incompatible configuration");
        }
        if (existing.value().valid()) {
            return Acquired{existing.value(), false};
        }
        auto res = acquireTracked(cfg);
        if (!res.has_value() && res.error() == error::error_t::INVALID_STATE) {
            // Re-check once in case a concurrent caller opened a native-policy
            // bus on the same pins between `findOpenCompatible` and `acquireTracked`.
            auto retry = findOpenCompatible(cfg);
            if (!retry.has_value()) {
                return acquireTrackedError(retry.error(),
                                           "An open bus on these pins has an incompatible configuration");
            }
            if (retry.value().valid()) {
                return Acquired{retry.value(), false};
            }
        }
        return res;
    }

    /*!
      @brief Acquire through an explicit native ownership policy.

      The method name and portable config remain identical to the ordinary
      path. The provider is chosen by the type of the native resource (see the
      kind's `NativeProvider`), independent of the provider that serves
      `acquire(cfg)`; a type no enabled framework accepts returns
      `UNSUPPORTED`, and so does every native policy on a remote backend,
      before any wire I/O.

      Identity: when `cfg` names the wiring the bus is keyed by its pins, like
      any other bus of those pins; when `cfg` omits the wiring (every bus pin
      `-1`; SPI `pin_dc` is outside the bus wiring) it is keyed by the native
      resource. A wiring that is only partly given, or a pin below `-1`, is
      `INVALID_ARGUMENT`. One native resource backs at most one bus: asking for it again under another identity returns
      `INVALID_STATE` (`BUSY` while the bus that holds it is being
      constructed or closed), also when the other bus came from
      `acquire(cfg)` and uses that resource implicitly.

      Not every policy takes pins. A resource that fixes its own wiring (a
      POSIX device opened by path or borrowed as a descriptor) requires every
      pin of `cfg` to stay `-1` and is always keyed by the resource.
     */
    template <class Policy>
    [[nodiscard]] result_t<BusHandle> acquire(const IBusConfig& cfg, Policy&& policy)
    {
        return acquireWithPolicy(cfg, std::forward<Policy>(policy));
    }

    /*! @brief Acquire logical pins with the requested allocation intent.
        Static kinds accept default and hardware-compatible intents without
        controller or frequency constraints. Other intents return UNSUPPORTED. */
    [[nodiscard]] result_t<BusHandle> acquire(const LogicalBusConfig& req)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if constexpr (Traits::MANAGED_ALLOCATION) {
            auto ensured = ensureLocalLogical();
            if (!ensured.has_value()) {
                return acquireError(ensured.error(), "Check which bus providers are enabled");
            }
        }
        // Let the backend complete/validate the request (e.g. a low-power
        // controller's fixed-pin auto-fill) BEFORE identity derivation, so
        // the completed pins -- not the caller's possibly omitted ones --
        // become the bus's identity.
        LogicalBusConfig eff = req;
        auto rc              = _backend->completeLogicalRequest(KIND, &eff);
        if (!rc.has_value()) {
            return acquireError(rc.error(), "Set the required pins and check the allocation intent");
        }
        if (!eff.intent.valid()) {
            return acquireError(error::error_t::INVALID_ARGUMENT, "Check the allocation intent");
        }
        if constexpr (!Traits::MANAGED_ALLOCATION) {
            const auto& intent = eff.intent;
            if (((intent.require | intent.prefer) & ~types::backend_caps::HARDWARE) != 0 ||
                (intent.forbid & types::backend_caps::HARDWARE) != 0 ||
                intent.controller_mode != types::ControllerMode::Any || intent.max_freq != 0) {
                return acquireError(error::error_t::UNSUPPORTED,
                                    "Use default intent or request hardware without a controller or frequency");
            }
            if (_backend->localResourceDomain() != nullptr) {
                return acquire(Traits::portableConfig(eff));
            }
        }
        const ResourceKey id = Traits::identityFromLogical(eff);
        AllocationRequest ar{KIND, id, eff.intent, &eff};
        auto acquired = _backend->acquireBusLogical(KIND, id, ar);
        if (!acquired.has_value()) {
            return acquireError(acquired.error(), "Check the bus pins and the provider on the target");
        }
        return toHandle(acquired.value());
    }

    [[nodiscard]] result_t<void> commitBuses(bus::Wait wait)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if constexpr (Traits::MANAGED_ALLOCATION) {
            auto ensured = ensureLocalLogical();
            if (!ensured.has_value()) {
                return lhal::v2::make_unexpected(ensured.error());
            }
        }
        return _backend->commitBuses(KIND, wait);
    }

    /*!
      @brief Close a bus acquired via acquire() and free its registry slot.

      The handle is taken by value; it is not changed, and every copy of it
      names a closed bus afterwards. Accessors that are still bound but not
      in an Access do not block closing: their next `beginAccess()` (and
      every one-shot sugar that reaches the Access open) returns `CLOSED`.
      For a remote backend closing also releases the peer's bus.
      Returns `NOT_CONNECTED` if this view has no backend, `INVALID_ARGUMENT`
      for an invalid handle or one acquired through another backend,
      `CLOSED` if the bus is already closed, `BUSY` while an Access is in
      flight or waiting for the bus (or a remote session still refers to the
      bus), and the teardown error if the bus could not be torn down.
     */
    [[nodiscard]] result_t<void> close(BusHandle handle)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        // closeBus operates directly on GlobalBusRegistry and never consults
        // LocalBackend registration slots.
        return _backend->closeBus(KIND, handle.token());
    }

    /*!
      @brief Query whether a bus acquired via acquire() is quarantined as broken.
     */
    [[nodiscard]] result_t<bool> isBroken(BusHandle handle) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_backend->ownerDomainId() == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return GlobalBusRegistry::instance().isBroken(handle.token(), KIND, BusRole::Master, _backend->ownerDomainId());
    }

    /*!
      @brief Query the concrete backend name currently driving a bus handle.

      The returned pointer has static storage duration and remains valid after
      the handle is closed.
     */
    [[nodiscard]] result_t<const char*> backendName(BusHandle handle) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_backend->ownerDomainId() == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return GlobalBusRegistry::instance().backendName(handle.token(), KIND, BusRole::Master,
                                                         _backend->ownerDomainId());
    }

    /*! @brief Query whether a bus handle is driven by hardware or software right now. */
    [[nodiscard]] result_t<types::backend_kind_t> backendKind(BusHandle handle) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_backend->ownerDomainId() == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return GlobalBusRegistry::instance().backendKind(handle.token(), KIND, BusRole::Master,
                                                         _backend->ownerDomainId());
    }

    /*! @brief Query the upper frequency ceiling (Hz, 0 = unknown) of a bus handle. */
    [[nodiscard]] result_t<uint32_t> maxFrequency(BusHandle handle) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_backend->ownerDomainId() == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return GlobalBusRegistry::instance().maxFrequency(handle.token(), KIND, BusRole::Master,
                                                          _backend->ownerDomainId());
    }

    /*! @brief Query the most recently applied effective frequency (Hz, 0 = not yet applied or unknown). */
    [[nodiscard]] result_t<uint32_t> effectiveFrequency(BusHandle handle) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (!handle.valid()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (_backend->ownerDomainId() == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return GlobalBusRegistry::instance().effectiveFrequency(handle.token(), KIND, BusRole::Master,
                                                                _backend->ownerDomainId());
    }

    /*!
      @brief Claim a hardware controller of this kind OUTSIDE the intent
             resolver (e.g. for a standalone slave that has no `IManagedBus`
             of its own and never goes through `acquire()`/`commitBuses(wait)`).

      Omitting `intent` (the default) claims Auto (lowest-numbered eligible
      free controller); see `AllocationCore::claimController` for the full
      resolution contract. NOT_IMPLEMENTED on a backend / kind with no local
      allocation core (e.g. RemoteBackend, or a kind such as UART/I2S/PDM that
      never manages controllers this way). Call only outside every active
      Access or protocol-frame claim for this bus kind; a concurrent commit may
      hold the allocation lock while waiting for such a window to close.
     */
    [[nodiscard]] result_t<int8_t> claimController(const types::AllocationIntent& intent = {})
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if constexpr (Traits::MANAGED_ALLOCATION) {
            auto ensured = ensureLocalLogical();
            if (!ensured.has_value()) {
                return lhal::v2::make_unexpected(ensured.error());
            }
        }
        return _backend->claimController(KIND, intent);
    }

    /*! @brief Return a controller claimed via `claimController`; same no-access-window rule. */
    [[nodiscard]] result_t<void> releaseClaimedController(int8_t controller)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if constexpr (Traits::MANAGED_ALLOCATION) {
            auto ensured = ensureLocalLogical();
            if (!ensured.has_value()) {
                return lhal::v2::make_unexpected(ensured.error());
            }
        }
        return _backend->releaseClaimedController(KIND, controller);
    }

    uint8_t hardwareInUse(void) const
    {
        if constexpr (Traits::MANAGED_ALLOCATION) {
            if (_backend == nullptr) {
                return 0;
            }
            // The uint8_t surface cannot carry an ensure failure; an
            // unregistered kind legitimately reports zero controllers in use.
            if (!ensureLocalLogical().has_value()) {
                return 0;
            }
            return _backend->hardwareInUse(KIND);
        } else {
            return 0;
        }
    }

protected:
    /// Non-virtual: a BusView is never deleted through a `BusViewCore*`.
    /// `protected` makes that a compile error instead of silent UB
    /// (same policy as `IGPIO` / `IPort`).
    ~BusViewCore() = default;

private:
    friend class OwnedBus<BusHandle>;

    bool hasBackend() const noexcept
    {
        return _backend != nullptr;
    }

    uint8_t ownerDomainId() const noexcept
    {
        return (_backend != nullptr) ? _backend->ownerDomainId() : 0u;
    }

    template <class T>
    static auto validOpenWiring(const IBusConfig& cfg, int) -> decltype(T::nativeWiring(cfg), bool{})
    {
        return T::nativeWiring(cfg) != NativeWiring::Invalid;
    }
    template <class T>
    static bool validOpenWiring(const IBusConfig&, long)
    {
        return true;
    }

    bool checkExistingConfigCompatible(const bus::IBus& existing, const IBusConfig& requested) const
    {
        if (_backend != nullptr && _backend->localResourceDomain() == nullptr) {
            return _backend->portableConfigCompatible(KIND, existing.getConfig(), requested);
        }
        return Traits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), requested);
    }

    BusHandle findOpen(const IBusConfig& cfg) const
    {
        if (_backend == nullptr || _backend->ownerDomainId() == 0) {
            return BusHandle{};
        }
        const auto key = _backend->portableRegistryKey(KIND, Traits::identityFromConfig(cfg));
        if (!key.has_value() || !key.value().isValid()) {
            return BusHandle{};
        }
        return BusHandle{
            GlobalBusRegistry::instance().findLive(_backend->ownerDomainId(), KIND, BusRole::Master, key.value())};
    }

    // Returns a valid handle on a compatible live hit, an invalid handle on a
    // miss (including a bus closed concurrently), or INVALID_STATE when a live
    // bus on the same wiring is incompatible with `cfg`.
    result_t<BusHandle> findOpenCompatible(const IBusConfig& cfg) const
    {
        BusHandle open = findOpen(cfg);
        if (!open.valid()) {
            return BusHandle{};
        }
        auto& reg    = GlobalBusRegistry::instance();
        auto entered = reg.enterAccess(open.token(), KIND, BusRole::Master);
        if (!entered.has_value()) {
            return BusHandle{};
        }
        const bool compatible = checkExistingConfigCompatible(*entered.value(), cfg);
        (void)reg.leaveAccess(open.token());
        if (!compatible) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return open;
    }

    // Verify that `expected` is still the live bus for `cfg` in this view's
    // domain and is config-compatible, without creating any new bus.
    result_t<void> verifyOwnedHandleForReacquire(BusHandle expected, const IBusConfig& cfg) const
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        if (_backend->localResourceDomain() != nullptr && !validOpenWiring<Traits>(cfg, 0)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        const BusHandle live = findOpen(cfg);
        if (!live.valid() || live != expected) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        auto& reg    = GlobalBusRegistry::instance();
        auto entered = reg.enterAccess(expected.token(), KIND, BusRole::Master);
        if (!entered.has_value()) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        const bool compatible = checkExistingConfigCompatible(*entered.value(), cfg);
        (void)reg.leaveAccess(expected.token());
        if (!compatible) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        return {};
    }

    result_t<BusHandle> acquirePortable(const IBusConfig& cfg, bool* created)
    {
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        auto ensured = ensureLocalPortable();
        if (!ensured.has_value()) {
            return acquireError(ensured.error(), "Check which bus providers are enabled");
        }
        const ResourceKey id = Traits::identityFromConfig(cfg);
        result_t<BusHandleToken> acquired;
        if (created) {
            acquired = _backend->acquireBusPortableTracked(KIND, id, cfg, *created);
        } else {
            acquired = _backend->acquireBusPortable(KIND, id, cfg);
        }
        if (!acquired.has_value()) {
            if constexpr (KIND == types::bus_kind_t::UART) {
                if (_backend->localResourceDomain() != nullptr && acquired.error() == error::error_t::UNSUPPORTED) {
                    return acquireError(
                        acquired.error(),
                        "On Arduino use acquire(cfg, native::borrowed(Serial1)); on POSIX use a managed NativePath");
                }
            }
            return acquireError(acquired.error(), "Check the bus pins and the provider on the target");
        }
        return toHandle(acquired.value());
    }

    template <class Policy, class... Output>
    result_t<BusHandle> acquireWithPolicy(const IBusConfig& cfg, Policy&& policy, Output... output)
    {
        using PolicyT = typename std::decay<Policy>::type;
        static_assert(native::is_borrowed<PolicyT>::value || native::is_managed<PolicyT>::value,
                      "the second acquire argument must be native::borrowed(...) or native::managed(...)");
        if (_backend == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        // NativeProvider specializations claim directly from localResourceDomain()
        // and publish via GlobalBusRegistry without touching LocalBackend slots,
        // so native acquires skip pull registration to avoid linking unused
        // portable factories.
        auto acquired =
            Traits::template NativeProvider<PolicyT>::acquire(*_backend, cfg, std::forward<Policy>(policy), output...);
        if (!acquired.has_value()) {
            return acquireError(acquired.error(),
                                "Check that the native resource is initialized and supported by the provider");
        }
        return toHandle(acquired.value());
    }

    // A backend publishes only buses of this view's kind and master role;
    // anything else is a backend fault, reported instead of a handle that
    // silently refuses every use.
    static result_t<BusHandle> toHandle(const BusHandleToken& token)
    {
        BusHandle handle{token};
        if (!handle.valid()) {
            return acquireError(error::error_t::INVALID_STATE, "The backend returned a handle of another kind");
        }
        return handle;
    }

    static void logAcquireError(error::error_t code, const char* hint)
    {
        switch (detail::acquireLogLevel(code)) {
            case log::Level::Warn:
                LHAL_LOGW("bus", "acquire(kind=%u): %s. %s", static_cast<unsigned>(KIND), error::toString(code), hint);
                break;
            case log::Level::Error:
                LHAL_LOGE("bus", "acquire(kind=%u): %s", static_cast<unsigned>(KIND), error::toString(code));
                break;
            default:
                break;
        }
        (void)hint;  // Log macros can be compiled out.
    }

    static result_t<BusHandle> acquireError(error::error_t code, const char* hint)
    {
        logAcquireError(code, hint);
        return lhal::v2::make_unexpected(code);
    }

    static result_t<Acquired> acquireTrackedError(error::error_t code, const char* hint)
    {
        logAcquireError(code, hint);
        return lhal::v2::make_unexpected(code);
    }

    /*!
      @brief Pull registration: hand the axis registrar to the backend.

      These references are the ONLY paths from kind-neutral code into a kind's
      local backend graphs. Unused kinds and unused axes (such as logical
      allocation or slave providers in portable-only builds) stay collectable
      by `--gc-sections`. Registrar failures (OOM, mutex errors) are propagated
      by the caller instead of degrading into `NOT_IMPLEMENTED`.
     */
protected:
    result_t<void> ensureLocalPortable(void) const
    {
        return _backend->ensureKindRegistered(KIND, KindRegistrationAxis::Portable, &Traits::registerLocalPortable);
    }

    result_t<void> ensureLocalLogical(void) const
    {
        if constexpr (Traits::MANAGED_ALLOCATION) {
            return _backend->ensureKindRegistered(KIND, KindRegistrationAxis::Logical, &Traits::registerLocalLogical);
        } else {
            return {};
        }
    }

    IHalBackend* _backend;
};

/*!
  @brief Tracks one bus acquired through a `BusView` and closes it only if this
         slot created it.

  Ownership is recorded by registry domain ID and generation-checked handle token
  (never a raw `Hal*` or `BusView*`), so `close()` and destruction remain safe
  even after the `Hal` that acquired the bus has been ended or destroyed.

  Failure contract:
  - `acquire(view, cfg)` / `acquireOpen(view, cfg)`:
    - Pre-flight checks (`view` not connected -> `NOT_CONNECTED`, domain ID 0 ->
      `OUT_OF_RESOURCE`) fail without modifying existing handles or ownership.
    - Otherwise clears `handle()` and attempts to close any previously owned bus.
      If the bus is idle it is closed and a fresh bus is acquired (earlier copies
      of `handle()` become `CLOSED`). If the previously owned bus cannot be closed
      yet (`BUSY` or teardown failure), ownership stays retained and only
      re-acquiring that exact still-live bus with a compatible config in the same
      domain succeeds (without creating any new bus). Failure precedence while
      ownership is retained: different domain -> `BUSY`, invalid wiring (for kinds
      defining `nativeWiring`) -> `INVALID_ARGUMENT`, different or
      non-live/quarantined bus -> `BUSY`, incompatible config on the same bus ->
      `INVALID_STATE`. Custom `IHalBackend` implementations must override
      `acquireBusPortableTracked` for `OwnedBus` to observe ownership.
  - `close()`:
    - Always clears `handle()`.
    - Returns `result_t<bool>`: `true` if this call closed an owned bus, `false`
      if no bus was owned or the owned generation is already gone from the
      registry, or the close error while retaining ownership whenever the owned
      generation still occupies a registry slot (`Live`, `Closing`, or
      `Quarantined`). Check "closed by this call" with
      `auto r = slot.close(); if (r.has_value() && r.value()) { ... }`.
  - Destruction (`~OwnedBus()`) invokes `close()` once. A bus that is still `BUSY`
    or quarantined at destruction stays in the registry until `Hal::end()`; if an
    `OwnedBus` outlives its `Hal`, verify `close()` succeeded before destroying it.
  - Single-owner (not thread-safe on one `OwnedBus` instance); must not be called
    from an ISR. Calling `close()` while holding an Access on the owned bus
    returns `BUSY` and retains ownership without deadlocking.
 */
template <class Handle>
class OwnedBus {
public:
    using BusHandle = Handle;

    OwnedBus()                           = default;
    OwnedBus(const OwnedBus&)            = delete;
    OwnedBus& operator=(const OwnedBus&) = delete;
    OwnedBus(OwnedBus&&)                 = delete;
    OwnedBus& operator=(OwnedBus&&)      = delete;
    ~OwnedBus() noexcept
    {
        (void)close();
    }

    Handle handle() const noexcept
    {
        return _active;
    }

    bool valid() const noexcept
    {
        return _active.valid();
    }

    bool owned() const noexcept
    {
        return _owned.valid();
    }

    template <class View>
    [[nodiscard]] result_t<Handle> acquire(View& view, const typename View::IBusConfig& cfg) noexcept
    {
        return acquireImpl(view, cfg, false);
    }

    template <class View>
    [[nodiscard]] result_t<Handle> acquireOpen(View& view, const typename View::IBusConfig& cfg) noexcept
    {
        return acquireImpl(view, cfg, true);
    }

    /// Clears the active handle and closes the owned bus if this slot created it.
    /// Returns true if this call closed the owned bus, false if none was owned or
    /// it was already gone, or the underlying close error while keeping ownership.
    result_t<bool> close() noexcept
    {
        _active = {};
        return tryCloseOwned();
    }

private:
    Handle _active{};
    Handle _owned{};
    uint8_t _owner_domain_id = 0u;

    result_t<bool> tryCloseOwned() noexcept
    {
        if (!_owned.valid() || _owner_domain_id == 0u) {
            _owned           = {};
            _owner_domain_id = 0u;
            return false;
        }
        const auto rc = GlobalBusRegistry::instance().closeInDomain(_owner_domain_id, _owned.token());
        if (rc.has_value()) {
            _owned           = {};
            _owner_domain_id = 0u;
            return true;
        }
        // Release tracking only when this generation no longer occupies any
        // registry slot (already closed externally or retired). Retain ownership
        // whenever the slot is still Live, Closing, or Quarantined -- including
        // teardown failures that report CLOSED or INVALID_ARGUMENT.
        if (!GlobalBusRegistry::instance().contains(_owned.token())) {
            _owned           = {};
            _owner_domain_id = 0u;
            return false;
        }
        return lhal::v2::make_unexpected(rc.error());
    }

    template <class View>
    result_t<Handle> acquireImpl(View& view, const typename View::IBusConfig& cfg, bool accept_open) noexcept
    {
        static_assert(std::is_same_v<typename View::BusHandle, Handle>, "OwnedBus handle type must match BusView");
        if (!view.hasBackend()) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        const uint8_t domain_id = view.ownerDomainId();
        if (domain_id == 0u) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }

        _active = {};

        if (_owned.valid()) {
            (void)tryCloseOwned();
            if (_owned.valid()) {
                if (_owner_domain_id != domain_id) {
                    return lhal::v2::make_unexpected(error::error_t::BUSY);
                }
                // Still holding an unclosed bus in this domain: only re-bind
                // that exact live bus after verifying compatibility; never fall
                // through to creating a new bus or binding a different generation.
                auto verified = view.verifyOwnedHandleForReacquire(_owned, cfg);
                if (!verified.has_value()) {
                    return lhal::v2::make_unexpected(verified.error());
                }
                _active = _owned;
                return _active;
            }
        }

        auto res = accept_open ? view.acquireOpen(cfg) : view.acquireTracked(cfg);
        if (!res.has_value()) {
            return lhal::v2::make_unexpected(res.error());
        }

        if (res.value().created) {
            _owned           = res.value().handle;
            _owner_domain_id = domain_id;
        }
        _active = res.value().handle;
        return _active;
    }
};

}  // namespace lhal::v2::bus

#endif
