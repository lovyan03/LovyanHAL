// SPDX-License-Identifier: MIT
// clang-format off
//
// Re-includable, no include guard. The per-kind winner emitter behind
// offer_all.inl: every kind dispatches here with parameter macros
// instead of repeating the namespace plumbing. What CANNOT move here
// stays in offer_all.inl — the kind-specific marker macros
// (LHAL_V2_SELECTED_VARIANT_<KIND>) and their #elif chains, because
// #define / #ifdef cannot compute macro names.
//
// Inputs (set by offer_all.inl, all consumed/undeffed here):
//   LHAL_OFFER_KIND_NS_         — kind namespace leaf (e.g. i2c)
//   LHAL_OFFER_KIND_EMIT_FLAT_  — defined: overall first hit for this kind;
//                                  emit the winner aliases below
//   LHAL_OFFER_KIND_GPIO_       — defined: gpio-shaped kind (Port / GPIO /
//                                  getMCUGPIO / getGPIO) instead of Bus /
//                                  BusConfig
//   LHAL_OFFER_KIND_RUNTIME_    — defined: runtime facility kind; the only
//                                  kind still injected via `using namespace`
//                                  (free functions + Mutex, see runtime.md)
//   LHAL_OFFER_KIND_FACADE_     — defined: the unsuffixed `Bus` is a runtime
// facade class in the kind header, so the winner binds only its portable
// factory (emitting `using Bus` would redefine the facade). Set for all
// facade-backed kinds (i2c / spi / i2s / uart).
// Plus the current _offer.hpp's LHAL_VARIANT_CURRENT_ALIAS_ (the variant
// short name, used as the provider-symbol suffix) and
// LHAL_VARIANT_CURRENT_BASE_NS_ (used by the runtime injection only).
//
// Winner binding contract: facade bus variants define `Bus_<variant>` and
// `makePortableBackend_<variant>` directly in lhal::v2::<kind>. The first
// eligible variant binds the portable factory; public `Bus` and portable
// `BusConfig` remain kind-level types. Native policies are not part of the
// winner: every enabled variant specializes `<kind>::NativeProvider` for its
// own native types, so they are dispatched by type whichever variant wins.
// GPIO and the non-facade legacy path continue to use the aliases emitted
// below.

#ifdef LHAL_OFFER_KIND_EMIT_FLAT_
#undef LHAL_OFFER_KIND_EMIT_FLAT_

#define LHAL_OFFER_PASTE2_(a, b) a##b
#define LHAL_OFFER_PASTE_(a, b) LHAL_OFFER_PASTE2_(a, b)

namespace lhal { namespace v2 { namespace LHAL_OFFER_KIND_NS_ {

#if defined(LHAL_OFFER_KIND_RUNTIME_)
    // runtime: free functions (millis / micros / delayMs / delayUs) plus
    // the Mutex class — names a type alias cannot carry, so this kind
    // keeps the namespace injection.
    using namespace ::lhal::v2::LHAL_VARIANT_CURRENT_BASE_NS_::hal::LHAL_OFFER_KIND_NS_;
#elif defined(LHAL_OFFER_KIND_GPIO_)
    using Port = LHAL_OFFER_PASTE_(Port_, LHAL_VARIANT_CURRENT_ALIAS_);
    using GPIO = LHAL_OFFER_PASTE_(GPIO_, LHAL_VARIANT_CURRENT_ALIAS_);
    inline const IGPIO* getMCUGPIO(void)
    {
        return LHAL_OFFER_PASTE_(getMCUGPIO_, LHAL_VARIANT_CURRENT_ALIAS_)();
    }
    inline const IGPIO* getGPIO(void)
    {
        return LHAL_OFFER_PASTE_(getGPIO_, LHAL_VARIANT_CURRENT_ALIAS_)();
    }
#elif defined(LHAL_OFFER_KIND_FACADE_)
    // Facade kinds expose one portable BusConfig from the kind header.
    // The winner selects a provider, never a configuration type.
    inline result_t<std::unique_ptr<IBus>> makeSelectedPortableBackend(
        const bus::LocalResourceContext& resources, const IBusConfig& config)
    {
        return LHAL_OFFER_PASTE_(makePortableBackend_, LHAL_VARIANT_CURRENT_ALIAS_)(resources, config);
    }
    // The native resource the winner's portable bus uses without being told, if any.
    inline bus::NativeIdentity selectedPortableNativeIdentity(const IBusConfig& config)
    {
        return bus::portableNativeIdentity<LHAL_OFFER_PASTE_(Bus_, LHAL_VARIANT_CURRENT_ALIAS_), IBusConfig>(config);
    }
    inline result_t<void> Bus::init(const IBusConfig& config)
    {
        // Resources given with bindLocalResources() are the ones to use; the
        // default Hal's are only the fallback. A copy, because binding them
        // below writes the member this would otherwise refer to.
        const bus::LocalResourceContext resources = localResourceContext();
        auto usable = resources.usable();
        if (!usable.has_value()) {
            return usable;
        }
        auto backend = makeSelectedPortableBackend(resources, config);
        if (!backend.has_value()) {
            return lhal::v2::make_unexpected(backend.error());
        }
        bindLocalResources(resources);
        return adoptPortableBackend(std::move(backend.value()), config);
    }
#else
    using Bus       = LHAL_OFFER_PASTE_(Bus_, LHAL_VARIANT_CURRENT_ALIAS_);
    using BusConfig = LHAL_OFFER_PASTE_(BusConfig_, LHAL_VARIANT_CURRENT_ALIAS_);
#endif

} } }

#undef LHAL_OFFER_PASTE_
#undef LHAL_OFFER_PASTE2_

#endif  // LHAL_OFFER_KIND_EMIT_FLAT_

#ifdef LHAL_OFFER_KIND_GPIO_
#undef LHAL_OFFER_KIND_GPIO_
#endif
#ifdef LHAL_OFFER_KIND_RUNTIME_
#undef LHAL_OFFER_KIND_RUNTIME_
#endif
#ifdef LHAL_OFFER_KIND_FACADE_
#undef LHAL_OFFER_KIND_FACADE_
#endif
#undef LHAL_OFFER_KIND_NS_
