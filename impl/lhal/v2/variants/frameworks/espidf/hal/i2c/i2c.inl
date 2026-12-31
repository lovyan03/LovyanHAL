// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_I2C_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_I2C_INL

#include "lhal/v2/variants/frameworks/espidf/hal/i2c/i2c.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/slave.hpp"  // defines LHAL_ESPIDF_I2C_SLAVE_LL used by the gate below
#include "lhal/v2/hal/resource_domain.hpp"

#include <new>

// The slave backend is provided when the SoC can drive a real SCL stretch (LL
// stretch primitive, e.g. ESP32-S3) or takes the LL best-effort flavor (classic
// ESP32, no stretch cause). A SoC that offers neither -- no I2C slave hardware
// at all -- does not declare the kind, rather than exposing a bus whose init
// always fails. slave.hpp derives LHAL_ESPIDF_I2C_SLAVE_LL /
// LHAL_ESPIDF_I2C_SLAVE_LL_BE.
#if defined(ESP_PLATFORM) && (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)
#include "slave.inl"
#endif

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
#include "backend_master_gen5.inl"
#elif defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
#include "backend_master_gen4.inl"

#endif

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
namespace lhal::v2::i2c {
namespace detail_espidf_i2c_native {

constexpr uint16_t kProvider = 0x0201;

uint32_t portableFingerprint(const IBusConfig& cfg)
{
    return static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_scl)) |
           (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_sda)) << 16);
}

result_t<bus::BusHandleToken> acquire(bus::IHalBackend& backend, const IBusConfig& cfg,
                                      const bus::NativeIdentity& identity, ::i2c_master_bus_handle_t borrowed_handle,
                                      bool* created = nullptr)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // Both pins or neither: the borrowed handle already owns its pins, so
    // naming them only selects the registry identity (see nativePrimaryKey).
    if (BusTraits::nativeWiring(cfg) == bus::NativeWiring::Invalid || !identity.isValid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto claimed = domain->claimNative(identity);
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus.
    bus::NativeClaim claim = std::move(claimed.value());
    auto key               = bus::detail::nativePrimaryKey<BusTraits>(cfg, claim.token(), identity.kind);
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    bus::BindingDescriptor binding;
    binding.provider       = kProvider;
    binding.ownership      = bus::Ownership::Borrowed;
    binding.native_kind    = bus::NativeBindingKind::Native;
    binding.native         = claim.token();
    binding.config_primary = portableFingerprint(cfg);

    auto acquired = bus::detail::acquireInBackendDomain(
        backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() {
            return bus::makeNativeFacade<Bus, Bus_espidf, IBus, IBusConfig>(
                backend.localResources(), cfg,
                [&](Bus_espidf& concrete) { return concrete.adoptBorrowedNative(borrowed_handle, cfg); });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

}  // namespace detail_espidf_i2c_native

result_t<void> Bus_espidf::adoptBorrowedNative(::i2c_master_bus_handle_t bus_handle, const IBusConfig& config)
{
    auto attached = attachBorrowedNative(bus_handle);
    if (error::isError(attached)) {
        return lhal::v2::make_unexpected(attached);
    }
    _config = config;
    return {};
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<NativeMasterBus>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Borrowed<NativeMasterBus> policy, bool* created)
{
    if (backend.localResourceDomain() == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto handle = policy.resource().value;
    if (handle == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto identity = bus::NativeIdentity::make(bus::NativeIdentityKind::ObjectAddress,
                                              {static_cast<uint64_t>(reinterpret_cast<uintptr_t>(handle))});
    if (!identity.has_value()) {
        return lhal::v2::make_unexpected(identity.error());
    }
    return detail_espidf_i2c_native::acquire(backend, cfg, identity.value(), handle, created);
}

}  // namespace lhal::v2::i2c
#endif

#endif
