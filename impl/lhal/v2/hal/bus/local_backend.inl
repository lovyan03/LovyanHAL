// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_LOCAL_BACKEND_INL_
#define LHAL_HAL_V2_BUS_LOCAL_BACKEND_INL_

#include "lhal/v2/hal/bus/local_backend.hpp"

namespace lhal::v2::bus {

void LocalBackend::registerKind(ILocalKindAdapter& adapter)
{
    _slots[kindIndex(adapter.kind())].adapter = &adapter;
}

void LocalBackend::registerPortableProvider(ILocalPortableProvider& provider)
{
    _slots[kindIndex(provider.kind())].portable_provider = &provider;
}

void LocalBackend::registerSlaveProvider(ILocalSlaveProvider& provider)
{
    _slots[kindIndex(provider.kind())].slave_provider = &provider;
}

void LocalBackend::adoptKind(std::unique_ptr<ILocalKindAdapter> adapter)
{
    if (!adapter) {
        return;
    }
    auto& slot = _slots[kindIndex(adapter->kind())];
    if (slot.adapter != nullptr) {
        return;  // borrowed registration wins; discard the offered object
    }
    if (auto lifetime = _lifetime.lock()) {
        adapter->bindLifetime(lifetime);
    }
    slot.owned_adapter = std::move(adapter);
    slot.adapter       = slot.owned_adapter.get();
}

void LocalBackend::adoptPortableProvider(std::unique_ptr<ILocalPortableProvider> provider)
{
    if (!provider) {
        return;
    }
    auto& slot = _slots[kindIndex(provider->kind())];
    if (slot.portable_provider != nullptr) {
        return;
    }
    slot.owned_provider    = std::move(provider);
    slot.portable_provider = slot.owned_provider.get();
}

void LocalBackend::adoptSlaveProvider(std::unique_ptr<ILocalSlaveProvider> provider)
{
    if (!provider) {
        return;
    }
    auto& slot = _slots[kindIndex(provider->kind())];
    if (slot.slave_provider != nullptr) {
        return;
    }
    slot.owned_slave_provider = std::move(provider);
    slot.slave_provider       = slot.owned_slave_provider.get();
}

result_t<void> LocalBackend::ensureKindRegistered(types::bus_kind_t kind, KindRegistrationAxis axis,
                                                  KindRegistrarFn registrar)
{
    const uint8_t bit = static_cast<uint8_t>(axis);
    if (bit == 0u || (bit & static_cast<uint8_t>(bit - 1u)) != 0u) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (registrar == nullptr) {
        return {};
    }
    auto& slot = _slots[kindIndex(kind)];
    if ((slot.registered_axes.load(std::memory_order_acquire) & bit) != 0u) {
        return {};
    }
    auto locked = _registration_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    result_t<void> result{};
    const uint8_t current = slot.registered_axes.load(std::memory_order_relaxed);
    if ((current & bit) == 0u) {
        result = registrar(*this);
        if (result.has_value()) {
            // Latch only a successful run: a failed registrar (OOM) leaves
            // this axis bit unset so a later use can retry once memory is
            // available, while keeping other latched axes intact.
            const uint8_t updated = slot.registered_axes.load(std::memory_order_relaxed);
            slot.registered_axes.store(static_cast<uint8_t>(updated | bit), std::memory_order_release);
        }
    }
    auto unlocked = _registration_mutex.unlock();
    if (result.has_value() && !unlocked.has_value()) {
        return lhal::v2::make_unexpected(unlocked.error());
    }
    return result;
}

result_t<BusHandleToken> LocalBackend::acquireBusPortable(types::bus_kind_t kind, const ResourceKey& id,
                                                          const IBusConfig& cfg)
{
    bool created;
    return acquireBusPortableTracked(kind, id, cfg, created);
}

result_t<BusHandleToken> LocalBackend::acquireBusPortableTracked(types::bus_kind_t kind, const ResourceKey& id,
                                                                 const IBusConfig& cfg, bool& created)
{
    created = false;
    if (!id.isValid() || id.kind != kind || cfg.getBusKind() != kind) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto* provider = _slots[kindIndex(kind)].portable_provider;
    if (provider == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    if (!(provider->identityFromConfig(cfg) == id) || !provider->validPortableWiring(cfg)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const uint8_t domain = ownerDomainId();
    if (domain == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    // A provider whose bus lands on one fixed framework object or controller
    // claims it like the native policy for that resource does: the registry
    // then refuses whichever of the two paths comes second.
    NativeClaim claim;
    const NativeIdentity fixed_native = provider->fixedNativeIdentity(cfg);
    if (fixed_native.isValid()) {
        auto claimed = resourceDomain().claimNative(fixed_native);
        if (!claimed.has_value()) {
            return lhal::v2::make_unexpected(claimed.error());
        }
        claim = std::move(claimed.value());
    }
    return GlobalBusRegistry::instance().acquireOrFind(
        domain, kind, BusRole::Master, id, BindingDescriptor{}, claim,
        [provider, &cfg](IBus& existing) -> result_t<void> {
            if (!provider->configCompatible(existing.getConfig(), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [this, provider, &cfg]() { return provider->createFacade(localResources(), cfg); }, &created);
}

result_t<BusHandleToken> LocalBackend::acquireBusLogical(types::bus_kind_t kind, const ResourceKey& id,
                                                         const AllocationRequest& req)
{
    if (!id.isValid() || id.kind != kind || req.kind != kind || !(req.identity == id) || req.config == nullptr ||
        !req.intent.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    const uint8_t domain = ownerDomainId();
    if (domain == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto& registry = GlobalBusRegistry::instance();
    auto acquired  = registry.acquireOrFind(
        domain, kind, BusRole::Master, id, BindingDescriptor{},
        [&](IBus& existing) { return slot.adapter->checkLogicalReuse(existing, req); },
        [&]() { return slot.adapter->createLogicalFacade(req); });
    if (!acquired.has_value()) {
        return acquired;
    }
    // Record the requested intent for the next commit. The lifetime gate
    // keeps the bus alive while it is retagged; a bus closed in between
    // reports CLOSED instead of a handle to nothing.
    const auto token = acquired.value();
    auto entered     = registry.enterAccess(token, kind, BusRole::Master);
    if (!entered.has_value()) {
        return lhal::v2::make_unexpected(entered.error());
    }
    // Leaves the gate on every exit: a retag that throws must not keep the
    // bus counted as in flight (it could then never be closed).
    struct GateExit {
        GlobalBusRegistry& registry;
        BusHandleToken token;
        ~GateExit()
        {
            auto left = registry.leaveAccess(token);
            LHAL_ASSERT(left.has_value(), "registry access gate was not entered by this acquire");
            (void)left;
        }
    } gate_exit{registry, token};
    slot.adapter->retagIntent(*entered.value(), req);
    return token;
}

result_t<void> LocalBackend::completeLogicalRequest(types::bus_kind_t kind, void* logical_config)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return {};
    }
    return slot.adapter->completeLogical(logical_config);
}

result_t<void> LocalBackend::commitBuses(types::bus_kind_t kind, bus::Wait wait)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return {};
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return {};
    }
    // Without an owner domain id this backend never published a bus, and id 0
    // is the one direct registry users share: a commit there would rebuild
    // this backend's pool from buses that are not its own.
    if (ownerDomainId() == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    return core->commitBuses(wait);
}

uint8_t LocalBackend::hardwareInUse(types::bus_kind_t kind) const
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return 0;
    }
    const auto* core = slot.adapter->allocationCore();
    return core != nullptr ? core->hardwareInUse() : 0;
}

result_t<int8_t> LocalBackend::claimController(types::bus_kind_t kind, const types::AllocationIntent& intent)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    // As in commitBuses: id 0 is the one direct registry users share, and a
    // claim reads the live buses of its domain too.
    if (ownerDomainId() == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    return core->claimController(intent);
}

result_t<void> LocalBackend::releaseClaimedController(types::bus_kind_t kind, int8_t controller)
{
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.adapter) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    auto* core = slot.adapter->allocationCore();
    if (!core) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    return core->releaseClaimedController(controller);
}

result_t<BusHandleToken> LocalBackend::acquireSlaveBus(types::bus_kind_t kind, const ResourceKey& id,
                                                       const IBusConfig& cfg)
{
    if (!id.isValid() || id.kind != kind || cfg.getBusKind() != kind) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto& slot = _slots[kindIndex(kind)];
    if (!slot.slave_provider) {
        return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
    }
    return slot.slave_provider->acquire(*this, id, cfg);
}

size_t LocalBackend::kindIndex(types::bus_kind_t k)
{
    switch (k) {
        case types::bus_kind_t::I2C:
            return 0;
        case types::bus_kind_t::SPI:
            return 1;
        case types::bus_kind_t::UART:
            return 2;
        case types::bus_kind_t::I2S:
            return 3;
        case types::bus_kind_t::PDM:
            return 4;
        default:
            return 5;
    }
}

}  // namespace lhal::v2::bus

#endif  // LHAL_HAL_V2_BUS_LOCAL_BACKEND_INL_
