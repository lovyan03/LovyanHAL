// SPDX-License-Identifier: MIT
//
// Shared internal helpers for lhal::v2::audio providers.
#ifndef LHAL_V2_HAL_AUDIO_DETAIL_HPP_
#define LHAL_V2_HAL_AUDIO_DETAIL_HPP_

#include "../../../../lhal_if/v2/audio/format.h"
#include "../bus/wait.hpp"
#include "../error.hpp"
#include "../runtime/runtime.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>

namespace lhal::v2::audio::detail {

constexpr lhal_if_v2_status_t toStatus(error::error_t err) noexcept
{
    return static_cast<lhal_if_v2_status_t>(err);
}

inline bus::Wait waitFromTimeoutUs(uint32_t timeout_us) noexcept
{
    if (timeout_us == 0u) {
        return bus::WaitFor::ms(0u);
    }
    if (timeout_us == UINT32_MAX) {
        return bus::WaitForever{};
    }
    // Round sub-millisecond finite waits up to 1 ms so a non-zero timeout
    // never collapses to a non-blocking poll, and clamp to a safe upper bound
    // so 32-bit FreeRTOS pdMS_TO_TICKS(ms) at <= 1 kHz cannot overflow and
    // return UNSUPPORTED.
    constexpr uint64_t kMaxFiniteWaitMs = 4000000u;
    uint64_t ms                         = (static_cast<uint64_t>(timeout_us) + 999u) / 1000u;
    if (ms > kMaxFiniteWaitMs) {
        ms = kMaxFiniteWaitMs;
    }
    return bus::WaitFor::ms(static_cast<uint32_t>(ms));
}

constexpr bool isPermanentPaError(lhal_if_v2_status_t st) noexcept
{
    return st == LHAL_IF_V2_CLOSED || st == LHAL_IF_V2_UNSUPPORTED || st == LHAL_IF_V2_INVALID_ARGUMENT ||
           st == LHAL_IF_V2_NOT_CONNECTED;
}

inline bool mulOverflow(size_t a, size_t b, size_t& out) noexcept
{
    if (a != 0u && b > (std::numeric_limits<size_t>::max() / a)) {
        return true;
    }
    out = a * b;
    return false;
}

inline bool isValidFormat(const lhal_if_v2_audio_format_t& fmt) noexcept
{
    return fmt.sample_rate_hz != 0u && fmt.channels != 0u && fmt.flags == 0u &&
           lhal_if_v2_audio_frame_bytes(&fmt) != 0u;
}

inline bool isBaselineS16Le(const lhal_if_v2_audio_format_t& fmt) noexcept
{
    return fmt.sample_format == LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE && (fmt.channels == 1u || fmt.channels == 2u);
}

inline bool sameOwnerTask(void* owner_task) noexcept
{
    void* current = runtime::currentTaskId();
    // Per runtime.hpp contract, a null currentTaskId() outside a running task
    // is unknown rather than a distinct identity; skip comparison in that case.
    if (current == nullptr || owner_task == nullptr) {
        return true;
    }
    return current == owner_task;
}

}  // namespace lhal::v2::audio::detail

#endif  // LHAL_V2_HAL_AUDIO_DETAIL_HPP_
