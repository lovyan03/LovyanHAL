// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_RUNTIME_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_RUNTIME_HPP

// runtime kind for the Raspberry Pi Pico SDK framework variant:
// time functions (pico/time.h), per-core task identity (get_core_num),
// cross-core Mutex (pico/mutex.h), and latching binary Event (pico/sem.h).
// Authoritative contract: spec/design/runtime.md.

#if LHAL_FRAMEWORK_HAS_PICOSDK

#include <pico/lock_core.h>
#include <pico/time.h>

#include <cstdint>

#if !LHAL_FRAMEWORK_HAS_FREERTOS
#include "event.hpp"
#include "mutex.hpp"
#endif

namespace lhal::v2::variants::frameworks::picosdk::hal::runtime {

#if !LHAL_FRAMEWORK_HAS_ARDUINO
inline uint32_t millis(void)
{
    return ::to_ms_since_boot(::get_absolute_time());
}

inline uint32_t micros(void)
{
    return ::time_us_32();
}

inline void delayMs(uint32_t ms)
{
    ::sleep_ms(ms);
}

inline void delayUs(uint32_t us)
{
    ::busy_wait_us_32(us);
}

inline void yield(void)
{
    ::tight_loop_contents();
}
#endif

/*!
  @brief Opaque caller identity derived from Pico SDK's lock_get_caller_owner_id().

  Without RTOS interop (1-byte core id), maps each core to a distinct fixed
  non-null address. With RTOS interop (wider task/owner id), preserves the
  caller id while ensuring owner 0 never maps to nullptr.
 */
inline void* currentTaskId(void)
{
    const lock_owner_id_t owner = lock_get_caller_owner_id();
    if constexpr (sizeof(lock_owner_id_t) == 1) {
        static char s_core_ids[2]{};
        return &s_core_ids[static_cast<unsigned int>(owner) & 1u];
    } else {
        static char s_zero_id{};
        const auto raw = static_cast<uintptr_t>(owner);
        return raw != 0u ? reinterpret_cast<void*>(raw) : static_cast<void*>(&s_zero_id);
    }
}

}  // namespace lhal::v2::variants::frameworks::picosdk::hal::runtime

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_RUNTIME_HPP
