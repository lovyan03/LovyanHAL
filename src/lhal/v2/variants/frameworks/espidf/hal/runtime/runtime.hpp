// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_RUNTIME_RUNTIME_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_RUNTIME_RUNTIME_HPP

// runtime kind for the ESP-IDF framework variant: time functions only
// (millis/micros via esp_timer, delayMs via vTaskDelay, delayUs via
// esp_rom_delay_us). Mutex and Task are provided by the FreeRTOS
// framework variant. Authoritative contract: spec/design/runtime.md.

#if defined(ESP_PLATFORM)

#include <esp_rom_sys.h>  // esp_rom_delay_us (IDF >= 4.3)
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>

#include "../../../freertos/hal/runtime/time.hpp"

namespace lhal::v2::variants::frameworks::espidf::hal::runtime {

inline uint32_t millis(void)
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}
inline uint32_t micros(void)
{
    return static_cast<uint32_t>(esp_timer_get_time());
}
inline void delayMs(uint32_t ms)
{
    // vTaskDelay(n) wakes between (n-1) and n ticks from the call; +1
    // guarantees "at least ms" at tick granularity. delayMs(0) keeps
    // the Arduino delay(0) behaviour (a bare yield).
    vTaskDelay(::lhal::v2::detail::delayMsToTicksAtLeast(ms));
}
inline void delayUs(uint32_t us)
{
    esp_rom_delay_us(us);
}
inline void yield(void)
{
    taskYIELD();
}

}  // namespace lhal::v2::variants::frameworks::espidf::hal::runtime

#endif  // ESP_PLATFORM

#endif
