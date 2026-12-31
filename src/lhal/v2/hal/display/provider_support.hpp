// SPDX-License-Identifier: MIT
//
// Public support helpers for display providers (both built-in and external
// IC drivers under `drivers/display/` or separate libraries).
#ifndef LHAL_V2_HAL_DISPLAY_PROVIDER_SUPPORT_HPP_
#define LHAL_V2_HAL_DISPLAY_PROVIDER_SUPPORT_HPP_

#include "../bus/global_registry.hpp"
#include "../gpio/group.hpp"
#include "../memory/allocator.hpp"
#include "../spi/spi.hpp"
#include "../types.hpp"

#include <memory>

namespace lhal::v2::display {

/// GPIO group and allocator a display provider on an SPI `BusHandle` uses:
/// any explicit caller overrides, and for each left null, the resource of the
/// bus's own local resource domain (never the default `Hal`). `lifetime` keeps
/// that domain's resources alive while the provider holds them.
struct BusResources {
    gpio::GPIOGroup* gpio        = nullptr;
    memory::Allocator* allocator = nullptr;
    bool is_local_hw             = false;
    std::shared_ptr<void> lifetime;
};

/// Resolves local GPIO / allocator resources bound to `bus`, falling back only
/// to the bus's own resource domain when `gpio_override` or `allocator_override`
/// is null. Remote proxies leave unset fields null.
inline lhal_if_v2_status_t resolveBusResources(spi::BusHandle bus, gpio::GPIOGroup* gpio_override,
                                               memory::Allocator* allocator_override, BusResources& out) noexcept
{
    out           = BusResources{};
    out.gpio      = gpio_override;
    out.allocator = allocator_override;
    auto& reg     = bus::GlobalBusRegistry::instance();
    auto entered  = reg.enterAccess(bus.token(), types::bus_kind_t::SPI, bus::BusRole::Master);
    if (!entered.has_value()) {
        return (entered.error() == error::error_t::INVALID_ARGUMENT) ? LHAL_IF_V2_INVALID_ARGUMENT : LHAL_IF_V2_CLOSED;
    }
    bus::IBus* ibus = entered.value();
    if (ibus->hasBoundLocalResources()) {
        out.is_local_hw                      = (ibus->backendKind() == types::backend_kind_t::Hardware);
        const bus::LocalResourceContext& res = ibus->localResourceContext();
        if (out.gpio == nullptr) {
            out.gpio = res.gpio;
        }
        if (out.allocator == nullptr) {
            out.allocator = res.memory;
        }
        if (gpio_override == nullptr || allocator_override == nullptr) {
            out.lifetime = res.lifetime;
        }
    }
    (void)reg.leaveAccess(bus.token());
    return LHAL_IF_V2_OK;
}

/// Configures a panel control GPIO (such as RST or BL) as an output with a
/// glitch-free initial level by pre-loading the output latch before switching
/// direction and writing it again afterwards.
inline result_t<gpio::Pin> panelOutput(gpio::GPIOGroup& group, types::gpio_number_t number, bool initial_level) noexcept
{
    auto pin = group.tryGetPin(number);
    if (!pin.has_value()) {
        return pin;
    }
    (void)pin->write(initial_level);
    auto mode = pin->setMode(types::gpio_mode_t::Output);
    if (!mode.has_value()) {
        return make_unexpected(mode.error());
    }
    (void)pin->write(initial_level);
    return pin;
}

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_PROVIDER_SUPPORT_HPP_
