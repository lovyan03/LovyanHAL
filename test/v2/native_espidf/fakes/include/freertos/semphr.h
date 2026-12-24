// SPDX-License-Identifier: MIT
#pragma once

// Peripheral-agnostic FreeRTOS binary-semaphore fake. Like freertos/task.h,
// this never actually parks a caller: xSemaphoreTake returns immediately
// (pdFALSE, i.e. "not given / timed out"). The wave-1 regression scenarios
// never call the consumer wait path (waitForActivity) that would
// block on this, so the fake only needs to be link-complete, not
// behaviorally faithful. See ../../README.md.

#include "FreeRTOS.h"

struct StaticSemaphore_t {
    BaseType_t count = 0;
};
using SemaphoreHandle_t = void*;

// Observable argument for provider-contract tests. The fake never blocks,
// but retaining the requested budget lets the harness verify that lhal
// preserves zero, finite and portMAX_DELAY semantics at the FreeRTOS seam.
inline TickType_t m5hal_fake_last_semaphore_take_ticks = 0;

// Runs at the start of every take. A peripheral fake uses it to complete the
// transfer the caller is about to wait for.
namespace lhal_hostharness {
inline void (*beforeSemaphoreTake)() = nullptr;
}

inline SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* storage)
{
    // Non-null sentinel derived from the caller-owned static storage so each
    // bus instance gets a distinct (if unused) handle value.
    storage->count = 0;
    return reinterpret_cast<SemaphoreHandle_t>(storage);
}

inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* storage)
{
    storage->count = 1;
    return reinterpret_cast<SemaphoreHandle_t>(storage);
}

inline BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t handle, BaseType_t* higher_priority_task_woken)
{
    if (handle == nullptr) return pdFALSE;
    static_cast<StaticSemaphore_t*>(handle)->count = 1;
    if (higher_priority_task_woken != nullptr) {
        *higher_priority_task_woken = pdFALSE;
    }
    return pdTRUE;
}

#if defined(LHAL_TEST_ESPIDF_REGISTRY_GATE_HOST_HARNESS)
// The registry gate harness runs real host threads against the FreeRTOS
// runtime Mutex, so take must block (up to its tick budget) and give must
// wake a waiter. One process-wide lock guards every semaphore's count.
#include <chrono>
#include <condition_variable>
#include <mutex>
namespace lhal_hostharness {
inline std::mutex& semaphoreLock()
{
    static std::mutex m;
    return m;
}
inline std::condition_variable& semaphoreGiven()
{
    static std::condition_variable cv;
    return cv;
}
}  // namespace lhal_hostharness
#endif

inline BaseType_t xSemaphoreTake(SemaphoreHandle_t handle, TickType_t ticks)
{
    m5hal_fake_last_semaphore_take_ticks = ticks;
    if (lhal_hostharness::beforeSemaphoreTake != nullptr) lhal_hostharness::beforeSemaphoreTake();
    if (handle == nullptr) return pdFALSE;
    auto* semaphore = static_cast<StaticSemaphore_t*>(handle);
#if defined(LHAL_TEST_ESPIDF_REGISTRY_GATE_HOST_HARNESS)
    std::unique_lock<std::mutex> lock{lhal_hostharness::semaphoreLock()};
    const auto available = [&] { return semaphore->count != 0; };
    if (ticks == portMAX_DELAY) {
        lhal_hostharness::semaphoreGiven().wait(lock, available);
    } else {
        const auto ms = std::chrono::milliseconds{(static_cast<uint64_t>(ticks) * 1000u) / configTICK_RATE_HZ};
        if (!lhal_hostharness::semaphoreGiven().wait_for(lock, ms, available)) return pdFALSE;
    }
#else
    if (semaphore->count == 0) return pdFALSE;
#endif
    semaphore->count = 0;
    return pdTRUE;
}

// Pulled in by lhal's generic FreeRTOS runtime. The host harness constructs
// Mutex and Event directly to pin their result and timeout-conversion contracts.
inline SemaphoreHandle_t xSemaphoreCreateMutex()
{
    static StaticSemaphore_t storage{1};
    storage.count = 1;
    return &storage;
}
inline SemaphoreHandle_t xSemaphoreCreateBinary()
{
    static StaticSemaphore_t storage{};
    storage.count = 0;
    return &storage;
}
inline void vSemaphoreDelete(SemaphoreHandle_t)
{
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t handle)
{
    if (handle == nullptr) return pdFALSE;
    auto* semaphore = static_cast<StaticSemaphore_t*>(handle);
#if defined(LHAL_TEST_ESPIDF_REGISTRY_GATE_HOST_HARNESS)
    {
        std::lock_guard<std::mutex> lock{lhal_hostharness::semaphoreLock()};
        if (semaphore->count != 0) return pdFALSE;
        semaphore->count = 1;
    }
    lhal_hostharness::semaphoreGiven().notify_all();
    return pdTRUE;
#else
    if (semaphore->count != 0) return pdFALSE;
    semaphore->count = 1;
    return pdTRUE;
#endif
}
