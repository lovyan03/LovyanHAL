// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_MUTEX_HPP
#define LHAL_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_MUTEX_HPP

#if __has_include(<freertos/FreeRTOS.h>)

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <cstdint>

#include "../../../../../hal/v2/error.hpp"
#include "time.hpp"

#if !configSUPPORT_STATIC_ALLOCATION
#error "LHAL FreeRTOS runtime requires configSUPPORT_STATIC_ALLOCATION=1"
#endif
#if !defined(INCLUDE_vTaskSuspend) || !INCLUDE_vTaskSuspend
#error "LHAL FreeRTOS Mutex requires INCLUDE_vTaskSuspend=1 for TIMEOUT_FOREVER"
#endif

namespace lhal::variants::frameworks::freertos::hal::v2::runtime {

class Mutex {
public:
    Mutex(void) : _handle{xSemaphoreCreateMutexStatic(&_buffer)}
    {
    }
    ~Mutex(void)
    {
        if (_handle != nullptr) {
            vSemaphoreDelete(_handle);
        }
    }
    Mutex(const Mutex&)            = delete;
    Mutex& operator=(const Mutex&) = delete;

    ::lhal::v2::result_t<void> lock(uint32_t timeout_ms)
    {
        if (_handle == nullptr) {
            return ::m5::stl::make_unexpected(::lhal::v2::error::error_t::INVALID_STATE);
        }
        const auto ticks = ::lhal::v2::detail::delayMsToTicksAtLeast(timeout_ms);
        // A finite request must not become the semaphore's infinite sentinel.
        if (timeout_ms != ::lhal::v2::detail::kTimeoutForeverU32 && ticks == portMAX_DELAY) {
            return ::m5::stl::make_unexpected(::lhal::v2::error::error_t::UNSUPPORTED);
        }
        if (xSemaphoreTake(_handle, ticks) != pdTRUE) {
            return ::m5::stl::make_unexpected(::lhal::v2::error::error_t::TIMEOUT_ERROR);
        }
        return {};
    }
    ::lhal::v2::result_t<void> unlock(void)
    {
        if (_handle == nullptr || xSemaphoreGive(_handle) != pdTRUE) {
            return ::m5::stl::make_unexpected(::lhal::v2::error::error_t::INVALID_STATE);
        }
        return {};
    }

private:
    StaticSemaphore_t _buffer{};
    SemaphoreHandle_t _handle;
};

}  // namespace lhal::variants::frameworks::freertos::hal::v2::runtime

#endif  // __has_include(<freertos/FreeRTOS.h>)

#endif
