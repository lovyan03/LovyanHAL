// SPDX-License-Identifier: MIT
#pragma once

#include "board.hpp"
#include <lhal/v2/hal/hal_core.hpp>

namespace lhal::v2::boards::detail {

enum class HalBindingCheck : uint8_t {
    Ok,
    NotConnected,
    UnsupportedBinding,
    Ending,
};

inline HalBindingCheck checkLocalHal(Hal& hal) noexcept
{
    const auto domain_binding = hal.resourceDomain().binding();
    if (domain_binding == DomainBinding::Ending) {
        return HalBindingCheck::Ending;
    }
    if (hal.hasExternalBinding() || domain_binding == DomainBinding::Remote) {
        return HalBindingCheck::UnsupportedBinding;
    }
    if (hal.backend() == nullptr) {
        return HalBindingCheck::NotConnected;
    }
    return HalBindingCheck::Ok;
}

inline result_t<void> requireLocalHal(Hal& hal) noexcept
{
    switch (checkLocalHal(hal)) {
        case HalBindingCheck::Ok:
            return {};
        case HalBindingCheck::UnsupportedBinding:
            return make_unexpected(error::error_t::UNSUPPORTED);
        case HalBindingCheck::Ending:
            return make_unexpected(error::error_t::BUSY);
        case HalBindingCheck::NotConnected:
        default:
            return make_unexpected(error::error_t::NOT_CONNECTED);
    }
}

inline result_t<void> ensureDefaultLocalHalResult(Hal& hal) noexcept
{
    switch (checkLocalHal(hal)) {
        case HalBindingCheck::Ok:
            return {};
        case HalBindingCheck::UnsupportedBinding:
            return make_unexpected(error::error_t::UNSUPPORTED);
        case HalBindingCheck::Ending:
            return make_unexpected(error::error_t::BUSY);
        case HalBindingCheck::NotConnected:
        default:
            return hal.begin();
    }
}

inline const char* localHalErrorText(error::error_t err) noexcept
{
    if (err == error::error_t::UNSUPPORTED) {
        return "External HAL binding not supported";
    }
    if (err == error::error_t::BUSY) {
        return "HAL is ending; finish Hal::end() first";
    }
    if (err == error::error_t::NOT_CONNECTED) {
        return "HAL not connected";
    }
    return "HAL.begin failed";
}

}  // namespace lhal::v2::boards::detail
