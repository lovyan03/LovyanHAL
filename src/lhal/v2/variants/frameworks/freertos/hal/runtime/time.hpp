// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_TIME_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_TIME_HPP

// FreeRTOS timeout conversion utilities.
//
// Shared by all FreeRTOS-hosted framework variants (arduino, espidf)
// for bus kind implementations that need native tick conversion.
// Namespace stays lhal::v2::detail — these are internal helpers,
// not part of the public runtime contract.

#if __has_include(<freertos/FreeRTOS.h>)

#include <freertos/FreeRTOS.h>

#include <cstdint>
#include "../../../../../hal/error.hpp"

namespace lhal::v2::detail {

constexpr uint32_t kTimeoutForeverU32 = 0xFFFFFFFFu;

// Only for checking a vendor's own pdMS_TO_TICKS conversion after its
// millisecond argument has already been rounded and given a phase margin.
inline result_t<TickType_t> vendorMsToTicksFloor(uint32_t timeout_ms)
{
    if (timeout_ms == 0) {
        return TickType_t{0};
    }
    if (timeout_ms == kTimeoutForeverU32) {
        return portMAX_DELAY;
    }
    const uint64_t ticks = (static_cast<uint64_t>(timeout_ms) * static_cast<uint64_t>(configTICK_RATE_HZ)) / 1000u;
    if (ticks >= static_cast<uint64_t>(portMAX_DELAY)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return static_cast<TickType_t>(ticks);
}

inline TickType_t timeoutMsToTicksRoundUp(uint32_t timeout_ms)
{
    if (timeout_ms == 0) {
        return 0;
    }
    if (timeout_ms == kTimeoutForeverU32) {
        return portMAX_DELAY;
    }
    const uint64_t ticks =
        (static_cast<uint64_t>(timeout_ms) * static_cast<uint64_t>(configTICK_RATE_HZ) + 999u) / 1000u;
    return ticks >= static_cast<uint64_t>(portMAX_DELAY) ? portMAX_DELAY : static_cast<TickType_t>(ticks);
}

inline TickType_t delayMsToTicksAtLeast(uint32_t ms)
{
    TickType_t ticks = timeoutMsToTicksRoundUp(ms);
    if (ticks != 0 && ticks != portMAX_DELAY) {
        ++ticks;
        if (ticks == 0 || ticks > portMAX_DELAY) {
            ticks = portMAX_DELAY;
        }
    }
    return ticks;
}

// A remaining interval must never become an immediate attempt merely because
// it is shorter than a tick. Round up, cover the current phase, and keep the
// infinity sentinel reserved for an explicitly infinite wait.
inline result_t<TickType_t> timeoutMsToTicks(uint32_t timeout_ms)
{
    const auto ticks = delayMsToTicksAtLeast(timeout_ms);
    if (timeout_ms != kTimeoutForeverU32 && ticks == portMAX_DELAY) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return ticks;
}

// For vendor APIs accepting milliseconds then flooring them to ticks:
// ceil the requested ticks, add the current phase, then ceil back to ms.
// Zero remains a nonblocking attempt and infinity remains explicit.
inline result_t<uint32_t> timeoutMsWithTickPhase(uint32_t timeout_ms)
{
    if (timeout_ms == 0 || timeout_ms == kTimeoutForeverU32) {
        return timeout_ms;
    }
    const auto ticks = delayMsToTicksAtLeast(timeout_ms);
    if (ticks == portMAX_DELAY) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const uint64_t milliseconds = (static_cast<uint64_t>(ticks) * 1000u + configTICK_RATE_HZ - 1u) / configTICK_RATE_HZ;
    if (milliseconds >= kTimeoutForeverU32) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto converted = vendorMsToTicksFloor(static_cast<uint32_t>(milliseconds));
    if (!converted.has_value()) {
        return lhal::v2::make_unexpected(converted.error());
    }
    return static_cast<uint32_t>(milliseconds);
}

inline uint32_t timeoutMsToUsecU32(uint32_t timeout_ms)
{
    return timeout_ms > (0xFFFFFFFFu / 1000u) ? 0xFFFFFFFFu : static_cast<uint32_t>(timeout_ms * 1000u);
}

}  // namespace lhal::v2::detail

#endif  // __has_include(<freertos/FreeRTOS.h>)

#endif
