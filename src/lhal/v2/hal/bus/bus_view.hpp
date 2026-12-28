// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_BUS_VIEW_HPP_
#define LHAL_BUS_BUS_VIEW_HPP_

#include "./bus.hpp"
#include "./bus_handle.hpp"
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

namespace detail {
struct PoolBusAcquisition {
    template <class View>
    static auto acquire(View& view, const typename View::IBusConfig& cfg, bool& created)
    {
        return view.acquirePortable(cfg, &created);
    }

    template <class View, class Policy>
    static auto acquire(View& view, const typename View::IBusConfig& cfg, bool& created, Policy policy)
    {
        return view.acquireWithPolicy(cfg, policy, &created);
    }

    /// Like `acquire(cfg)`, but also accepts a bus of these pins that the application opened with
    /// a native policy. For code that must work on whatever bus the application set up.
    template <class View>
    static auto acquireOpen(View& view, const typename View::IBusConfig& cfg,
                            bool& created) -> decltype(view.acquirePortable(cfg, &created))
    {
        auto open = view.findOpen(cfg);
        if (open.valid()) {
            created = false;
            return open;
        }
        return view.acquirePortable(cfg, &created);
    }
};
}  // namespace detail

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
    friend struct detail::PoolBusAcquisition;

    BusHandle findOpen(const IBusConfig& cfg) const
    {
        if (_backend == nullptr || _backend->ownerDomainId() == 0) {
            return BusHandle{};
        }
        return BusHandle{GlobalBusRegistry::instance().findLive(_backend->ownerDomainId(), KIND, BusRole::Master,
                                                                Traits::identityFromConfig(cfg))};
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

    static result_t<BusHandle> acquireError(error::error_t code, const char* hint)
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

}  // namespace lhal::v2::bus

#endif
