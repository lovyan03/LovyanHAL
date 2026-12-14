// SPDX-License-Identifier: MIT

#include "../../LovyanHAL_v2.hpp"

#include "../../../impl/lhal/v2/hal/frame/frame.inl"
#include "../../../impl/lhal/v2/hal/i2c/i2c.inl"
#include "../../../impl/lhal/v2/hal/i2c/slave.inl"
#include "../../../impl/lhal/v2/hal/spi/spi.inl"
#include "../../../impl/lhal/v2/hal/uart/bus_streaming.inl"
#include "../../../impl/lhal/v2/hal/uart/bus_console.inl"
#include "../../../impl/lhal/v2/hal/uart/uart.inl"
#include "../../../impl/lhal/v2/hal/i2s/i2s.inl"
#include "../../../impl/lhal/v2/hal/pdm/pdm.inl"

// clang-format off
#define LHAL_STATIC_MACRO_PATH_IMPL LHAL_STATIC_MACRO_CONCAT3(../../../impl, LHAL_V2_DETECTED_PLATFORM_VARIANT_PATH, hal.inl)
// clang-format on

#if LHAL_V2_DETECTED_PLATFORM_VARIANT_ID != LHAL_V2_VARIANT_ID_NONE
#include LHAL_STATIC_MACRO_PATH_IMPL
#endif

#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "../../../impl/lhal/v2/variants/frameworks/arduino/hal.inl"
#endif

#if LHAL_FRAMEWORK_HAS_ESPIDF
#include "../../../impl/lhal/v2/variants/frameworks/espidf/hal.inl"
#endif

#if LHAL_FRAMEWORK_HAS_POSIX
#include "../../../impl/lhal/v2/variants/frameworks/posix/hal.inl"
#endif

#include "../../../impl/lhal/v2/variants/frameworks/software/hal.inl"

namespace lhal {
namespace v2 {
// ---- Pull registration: one registrar per kind ----
//
// Each registrar builds the same adapter/provider set the old eager
// LocalConnectionState members did, but only when its kind is first used.
// Construction failure returns OUT_OF_RESOURCE without publishing
// anything, so the ensure latch stays unset and a later use retries.

namespace i2c {
result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
{
    bus::LocalKindAdapter<BusTraits>::Topology topology{};
#if defined(LHAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_)
    topology = controllerTopologyForI2C();
#endif
    topology.complete_logical = [](LogicalBusConfig& config) -> result_t<void> {
#if defined(LHAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_) && LHAL_ESPIDF_I2C_LP_POOL
        auto completed = completeLogicalForI2C(config);
        if (!completed.has_value()) {
            return completed;
        }
#endif
        // Validate after fixed-pin controllers have resolved omitted pins.
        if (config.pin_scl < 0 || config.pin_sda < 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return {};
    };
    // The ctor resources must NOT carry the connection lifetime: the
    // adapter is owned by the backend, and a strong lifetime inside its
    // `_resources` would make the connection state own itself (the
    // adapter re-locks its weak lifetime binding on every use instead).
    std::unique_ptr<bus::LocalKindAdapter<BusTraits>> adapter{
#if defined(LHAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_)
        new (std::nothrow) bus::LocalKindAdapter<BusTraits>{bus::GlobalBusRegistry::instance(), backend.ownerDomainId(),
                                                            &makeSoftwareBackendForI2C, &makeHardwareBackendForI2C,
                                                            hardwareControllerCountForI2C(), topology,
                                                            backend.resourceDomain().localResources()}
#else
        new (std::nothrow) bus::LocalKindAdapter<BusTraits>{bus::GlobalBusRegistry::instance(), backend.ownerDomainId(),
                                                            &makeSoftwareBackendForI2C, nullptr, 0, topology,
                                                            backend.resourceDomain().localResources()}
#endif
    };
    if (!adapter) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#if LHAL_V2_SELECTED_VARIANT_I2C != LHAL_V2_VARIANT_ID_NONE
    std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
        new (std::nothrow)
            bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
    if (!portable) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#endif
#if (LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && \
    (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)
    struct OwnedEspidfI2cSlaveBus final : public SlaveBus_espidf {
        bus::LocalBackend* backend = nullptr;
        int8_t claimed_ctrl        = -1;
        std::shared_ptr<void> lifetime{};
        ~OwnedEspidfI2cSlaveBus() override
        {
            if (!registryBound()) {
                (void)close();
            }
            if (backend != nullptr && claimed_ctrl >= 0 && accessLifecycleClosed()) {
                (void)backend->releaseClaimedController(types::bus_kind_t::I2C, claimed_ctrl);
            }
        }
    };
    struct EspidfI2cSlaveProvider final : public bus::ILocalSlaveProvider {
        types::bus_kind_t kind(void) const override
        {
            return types::bus_kind_t::I2C;
        }
        result_t<bus::BusHandleToken> acquire(bus::LocalBackend& b, const bus::ResourceKey& id,
                                              const bus::IBusConfig& raw_cfg) override
        {
            const uint8_t domain = b.ownerDomainId();
            if (domain == 0) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            const auto& cfg = static_cast<const SlaveBusConfig&>(raw_cfg);
            if (cfg.controller < -1) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            bus::BindingDescriptor binding{};
            bus::NativeClaim claim{};
            return bus::GlobalBusRegistry::instance().acquireOrFind(
                domain, types::bus_kind_t::I2C, bus::BusRole::Slave, id, binding, claim,
                [&](bus::IBus& existing) -> result_t<void> {
                    const auto& existing_cfg = static_cast<const SlaveBusConfig&>(existing.getConfig());
                    const bool same_stretch  = existing_cfg.tx_underrun.mode != TxUnderrun::Stretch ||
                                              existing_cfg.tx_underrun.stretch_limit.microseconds() ==
                                                  cfg.tx_underrun.stretch_limit.microseconds();
                    const bool same_ctrl = cfg.controller == -1 || existing_cfg.controller == cfg.controller;
                    if (existing_cfg.pin_scl != cfg.pin_scl || existing_cfg.pin_sda != cfg.pin_sda ||
                        existing_cfg.address != cfg.address || existing_cfg.address_is_10bit != cfg.address_is_10bit ||
                        existing_cfg.tx_underrun.mode != cfg.tx_underrun.mode ||
                        existing_cfg.tx_underrun.fill_byte != cfg.tx_underrun.fill_byte || !same_stretch ||
                        !same_ctrl) {
                        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
                    }
                    return {};
                },
                [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                    SlaveBusConfig effective = cfg;
                    int8_t claimed_ctrl      = -1;
                    types::AllocationIntent intent{};
                    if (cfg.controller >= 0) {
                        intent.controller_id   = cfg.controller;
                        intent.controller_mode = types::ControllerMode::Require;
                    }
                    auto claimed = b.claimController(types::bus_kind_t::I2C, intent);
                    if (claimed.has_value()) {
                        claimed_ctrl         = claimed.value();
                        effective.controller = claimed_ctrl;
                    } else if (claimed.error() != error::error_t::NOT_IMPLEMENTED) {
                        return lhal::v2::make_unexpected(claimed.error());
                    }
                    std::unique_ptr<OwnedEspidfI2cSlaveBus> bus{new (std::nothrow) OwnedEspidfI2cSlaveBus{}};
                    if (!bus) {
                        if (claimed_ctrl >= 0) {
                            (void)b.releaseClaimedController(types::bus_kind_t::I2C, claimed_ctrl);
                        }
                        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                    }
                    bus->backend      = &b;
                    bus->claimed_ctrl = claimed_ctrl;
                    bus->lifetime     = b.localResources().lifetime;
                    bus->bindLocalResources(b.localResources());
                    auto initialized = bus->init(effective);
                    if (!initialized.has_value()) {
                        return lhal::v2::make_unexpected(initialized.error());
                    }
                    return std::unique_ptr<bus::IBus>{std::move(bus)};
                });
        }
    };
    std::unique_ptr<bus::ILocalSlaveProvider> slave_provider{new (std::nothrow) EspidfI2cSlaveProvider{}};
    if (!slave_provider) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#endif
    backend.adoptKind(std::move(adapter));
#if LHAL_V2_SELECTED_VARIANT_I2C != LHAL_V2_VARIANT_ID_NONE
    backend.adoptPortableProvider(std::move(portable));
#endif
#if (LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && \
    (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)
    backend.adoptSlaveProvider(std::move(slave_provider));
#endif
    return {};
}

result_t<SlaveBusHandle> BusView::acquireSlave(const SlaveBusConfig& cfg)
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    auto ensured = ensureLocalKind();
    if (!ensured.has_value()) {
        return lhal::v2::make_unexpected(ensured.error());
    }
    const auto id = bus::ResourceKey::fromPins(types::bus_kind_t::I2C, {cfg.pin_scl, cfg.pin_sda});
    if (!id.isValid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto tok = _backend->acquireSlaveBus(types::bus_kind_t::I2C, id, cfg);
    if (!tok.has_value()) {
        return lhal::v2::make_unexpected(tok.error());
    }
    return SlaveBusHandle{tok.value()};
}

result_t<void> BusView::close(SlaveBusHandle handle)
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto ensured = ensureLocalKind();
    if (!ensured.has_value()) {
        return lhal::v2::make_unexpected(ensured.error());
    }
    return _backend->closeBus(types::bus_kind_t::I2C, handle.token());
}

result_t<bool> BusView::isBroken(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().isBroken(handle.token(), types::bus_kind_t::I2C, bus::BusRole::Slave);
}

result_t<const char*> BusView::backendName(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().backendName(handle.token(), types::bus_kind_t::I2C, bus::BusRole::Slave);
}

result_t<types::backend_kind_t> BusView::backendKind(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().backendKind(handle.token(), types::bus_kind_t::I2C, bus::BusRole::Slave);
}
}  // namespace i2c

namespace spi {
result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
{
    bus::LocalKindAdapter<BusTraits>::Topology topology{};
    topology.complete_logical = [](LogicalBusConfig& config) -> result_t<void> {
        if (config.pin_clk < 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return {};
    };
    std::unique_ptr<bus::LocalKindAdapter<BusTraits>> adapter{
#if defined(LHAL_DETAIL_SPI_HAS_HARDWARE_BACKEND_)
        new (std::nothrow) bus::LocalKindAdapter<BusTraits>{bus::GlobalBusRegistry::instance(), backend.ownerDomainId(),
                                                            &makeSoftwareBackendForSPI, &makeHardwareBackendForSPI,
                                                            hardwareControllerCountForSPI(), topology,
                                                            backend.resourceDomain().localResources()}
#else
        new (std::nothrow) bus::LocalKindAdapter<BusTraits>{bus::GlobalBusRegistry::instance(), backend.ownerDomainId(),
                                                            &makeSoftwareBackendForSPI, nullptr, 0, topology,
                                                            backend.resourceDomain().localResources()}
#endif
    };
    if (!adapter) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#if LHAL_V2_SELECTED_VARIANT_SPI != LHAL_V2_VARIANT_ID_NONE
    std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
        new (std::nothrow)
            bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
    if (!portable) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#endif
#if (LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && LHAL_ESPIDF_SPI_HAS_SLAVE
    struct OwnedEspidfSpiSlaveBus final : public SpiSlaveBus_espidf {
        bus::LocalBackend* backend = nullptr;
        int8_t claimed_ctrl        = -1;
        std::shared_ptr<void> lifetime{};
        ~OwnedEspidfSpiSlaveBus() override
        {
            if (!registryBound()) {
                (void)close();
            }
            if (backend != nullptr && claimed_ctrl >= 0 && accessLifecycleClosed()) {
                (void)backend->releaseClaimedController(types::bus_kind_t::SPI, claimed_ctrl);
            }
        }
    };
    struct EspidfSpiSlaveProvider final : public bus::ILocalSlaveProvider {
        types::bus_kind_t kind(void) const override
        {
            return types::bus_kind_t::SPI;
        }
        result_t<bus::BusHandleToken> acquire(bus::LocalBackend& b, const bus::ResourceKey& id,
                                              const bus::IBusConfig& raw_cfg) override
        {
            const uint8_t domain = b.ownerDomainId();
            if (domain == 0) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            const auto& cfg = static_cast<const SlaveBusConfig&>(raw_cfg);
            if (cfg.controller < -1) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            bus::BindingDescriptor binding{};
            bus::NativeClaim claim{};
            return bus::GlobalBusRegistry::instance().acquireOrFind(
                domain, types::bus_kind_t::SPI, bus::BusRole::Slave, id, binding, claim,
                [&](bus::IBus& existing) -> result_t<void> {
                    const auto& existing_cfg = static_cast<const SlaveBusConfig&>(existing.getConfig());
                    const bool same_ctrl     = cfg.controller == -1 || existing_cfg.controller == cfg.controller;
                    if (existing_cfg.pin_clk != cfg.pin_clk || existing_cfg.pin_mosi != cfg.pin_mosi ||
                        existing_cfg.pin_miso != cfg.pin_miso || existing_cfg.pin_cs != cfg.pin_cs ||
                        existing_cfg.spi_mode != cfg.spi_mode || existing_cfg.bit_order != cfg.bit_order ||
                        existing_cfg.tx_fill_byte != cfg.tx_fill_byte || !same_ctrl) {
                        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
                    }
                    return {};
                },
                [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                    SlaveBusConfig effective = cfg;
                    int8_t claimed_ctrl      = -1;
                    types::AllocationIntent intent{};
                    if (cfg.controller >= 0) {
                        intent.controller_id   = cfg.controller;
                        intent.controller_mode = types::ControllerMode::Require;
                    }
                    auto claimed = b.claimController(types::bus_kind_t::SPI, intent);
                    if (claimed.has_value()) {
                        claimed_ctrl         = claimed.value();
                        effective.controller = claimed_ctrl;
                    } else if (claimed.error() != error::error_t::NOT_IMPLEMENTED) {
                        return lhal::v2::make_unexpected(claimed.error());
                    }
                    std::unique_ptr<OwnedEspidfSpiSlaveBus> bus{new (std::nothrow) OwnedEspidfSpiSlaveBus{}};
                    if (!bus) {
                        if (claimed_ctrl >= 0) {
                            (void)b.releaseClaimedController(types::bus_kind_t::SPI, claimed_ctrl);
                        }
                        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
                    }
                    bus->backend      = &b;
                    bus->claimed_ctrl = claimed_ctrl;
                    bus->lifetime     = b.localResources().lifetime;
                    bus->bindLocalResources(b.localResources());
                    auto initialized = bus->init(effective);
                    if (!initialized.has_value()) {
                        return lhal::v2::make_unexpected(initialized.error());
                    }
                    return std::unique_ptr<bus::IBus>{std::move(bus)};
                });
        }
    };
    std::unique_ptr<bus::ILocalSlaveProvider> slave_provider{new (std::nothrow) EspidfSpiSlaveProvider{}};
    if (!slave_provider) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
#endif
    backend.adoptKind(std::move(adapter));
#if LHAL_V2_SELECTED_VARIANT_SPI != LHAL_V2_VARIANT_ID_NONE
    backend.adoptPortableProvider(std::move(portable));
#endif
#if (LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF) && LHAL_ESPIDF_SPI_HAS_SLAVE
    backend.adoptSlaveProvider(std::move(slave_provider));
#endif
    return {};
}

result_t<SlaveBusHandle> BusView::acquireSlave(const SlaveBusConfig& cfg)
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    auto ensured = ensureLocalKind();
    if (!ensured.has_value()) {
        return lhal::v2::make_unexpected(ensured.error());
    }
    const auto id = bus::ResourceKey::fromPins(types::bus_kind_t::SPI, {cfg.pin_clk, cfg.pin_mosi, cfg.pin_miso});
    if (!id.isValid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto tok = _backend->acquireSlaveBus(types::bus_kind_t::SPI, id, cfg);
    if (!tok.has_value()) {
        return lhal::v2::make_unexpected(tok.error());
    }
    return SlaveBusHandle{tok.value()};
}

result_t<void> BusView::close(SlaveBusHandle handle)
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto ensured = ensureLocalKind();
    if (!ensured.has_value()) {
        return lhal::v2::make_unexpected(ensured.error());
    }
    return _backend->closeBus(types::bus_kind_t::SPI, handle.token());
}

result_t<bool> BusView::isBroken(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().isBroken(handle.token(), types::bus_kind_t::SPI, bus::BusRole::Slave);
}

result_t<const char*> BusView::backendName(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().backendName(handle.token(), types::bus_kind_t::SPI, bus::BusRole::Slave);
}

result_t<types::backend_kind_t> BusView::backendKind(SlaveBusHandle handle) const
{
    if (_backend == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    if (!handle.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::GlobalBusRegistry::instance().backendKind(handle.token(), types::bus_kind_t::SPI, bus::BusRole::Slave);
}
}  // namespace spi

namespace uart {
result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
{
#if LHAL_V2_SELECTED_VARIANT_UART != LHAL_V2_VARIANT_ID_NONE
    std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
        new (std::nothrow)
            bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
    if (!portable) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    backend.adoptPortableProvider(std::move(portable));
#else
    (void)backend;
#endif
    return {};
}
}  // namespace uart

namespace i2s {
result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
{
#if LHAL_V2_SELECTED_VARIANT_I2S != LHAL_V2_VARIANT_ID_NONE
    std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
        new (std::nothrow)
            bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
    if (!portable) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    backend.adoptPortableProvider(std::move(portable));
#else
    (void)backend;
#endif
    return {};
}
}  // namespace i2s

namespace pdm {
result_t<void> BusTraits::registerLocal(bus::LocalBackend& backend)
{
#if LHAL_V2_SELECTED_VARIANT_PDM != LHAL_V2_VARIANT_ID_NONE
    std::unique_ptr<bus::LocalPortableProvider<BusTraits>> portable{
        new (std::nothrow)
            bus::LocalPortableProvider<BusTraits>{&makeSelectedPortableBackend, &selectedPortableNativeIdentity}};
    if (!portable) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    backend.adoptPortableProvider(std::move(portable));
#else
    (void)backend;
#endif
    return {};
}
}  // namespace pdm
}  // namespace v2
}  // namespace lhal

extern "C" lhal_if_v2_status_t lhal_if_v2_i2c_acquire(const lhal_if_v2_i2c_bus_config_t* cfg,
                                                      lhal_if_v2_i2c_handle_t* out_handle)
{
    if (cfg == nullptr || out_handle == nullptr || cfg->flags != 0u) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    *out_handle  = lhal_if_v2_i2c_handle_t{nullptr, nullptr, 0u};
    auto bus_cfg = lhal::v2::i2c::BusConfig{}.setPinScl(cfg->pin_scl).setPinSda(cfg->pin_sda);
    auto r       = lhal::v2::DefaultHal.I2C.acquire(bus_cfg);
    if (!r.has_value()) {
        return static_cast<lhal_if_v2_status_t>(r.error());
    }
    *out_handle = r.value().toCAbi();
    return LHAL_IF_V2_OK;
}

extern "C" lhal_if_v2_status_t lhal_if_v2_i2c_close(lhal_if_v2_i2c_handle_t* handle)
{
    if (handle == nullptr) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    if (handle->ops != nullptr && handle->ops != lhal::v2::i2c::detail::cAbiOpsTable()) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    const auto bus = lhal::v2::i2c::detail::unpackCAbiToken(handle->token);
    if (!bus.valid()) {
        handle->token = 0u;
        return LHAL_IF_V2_CLOSED;
    }
    if (handle->ops == nullptr) {
        return LHAL_IF_V2_INVALID_ARGUMENT;
    }
    auto r = lhal::v2::DefaultHal.I2C.close(bus);
    if (r.has_value() || r.error() == lhal::v2::error::error_t::CLOSED) {
        handle->token = 0u;
    }
    return r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                         : static_cast<lhal_if_v2_status_t>(r.error());
}

// Per-TU strong provider anchor to prevent silent cross-provider partial extraction.
extern "C" const uint32_t lhal_if_v2_peripherals_anchor = 0x4C48414Cu;  // "LHAL"
