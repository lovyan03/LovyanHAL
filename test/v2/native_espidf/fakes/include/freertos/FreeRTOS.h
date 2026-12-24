// SPDX-License-Identifier: MIT
#pragma once

// Peripheral-agnostic FreeRTOS core fake for the native espidf host harness
// (see ../../README.md for the harness design). Covers the handful of core
// types/macros the ISR-driven backends under test/v2/native_espidf need:
// tick types, critical-section stand-ins, and the pd* result codes. No
// The default harness has no scheduler; SPI lifecycle harnesses opt into the
// host-thread task model in freertos/task.h.

#include <cstdint>

using BaseType_t  = int;
using UBaseType_t = unsigned int;
using TickType_t  = uint32_t;

constexpr BaseType_t pdTRUE  = 1;
constexpr BaseType_t pdFALSE = 0;
constexpr BaseType_t pdPASS  = 1;
constexpr BaseType_t pdFAIL  = 0;

constexpr TickType_t portMAX_DELAY = 0xFFFFFFFFu;

// Use the common 100 Hz embedded configuration. A non-1:1 millisecond/tick
// ratio makes timeout conversion tests capable of detecting truncation in a
// path that promises to round finite waits up.
#ifndef LHAL_TEST_FREERTOS_TICK_RATE_HZ
#define LHAL_TEST_FREERTOS_TICK_RATE_HZ 100
#endif
constexpr uint32_t configTICK_RATE_HZ      = LHAL_TEST_FREERTOS_TICK_RATE_HZ;
constexpr UBaseType_t configMAX_PRIORITIES = 25;
#define configSUPPORT_STATIC_ALLOCATION 1
#define INCLUDE_vTaskSuspend            1

// Single-core fake: core-placement queries resolve to core 0. Used by the
// freertos runtime Task's core argument (TASK_CORE_SAME / TASK_CORE_OPPOSITE
// both degrade to core 0 here, same as a real single-core target).
constexpr int portNUM_PROCESSORS = 1;

inline BaseType_t xPortGetCoreID()
{
    return 0;
}

inline TickType_t pdMS_TO_TICKS(uint32_t ms)
{
    return static_cast<TickType_t>((static_cast<uint64_t>(ms) * configTICK_RATE_HZ) / 1000u);
}

// Real FreeRTOS portMUX_TYPE is a spinlock record. The default harness is
// single-threaded (no task ever runs -- see freertos/task.h), so the
// critical-section primitives are no-ops there; when a multi-threaded host
// harness is enabled (SPI master/slave, bus registry gate), back them with a real recursive mutex
// so concurrent task/callback tests still serialize critical sections.
struct portMUX_TYPE {
    int unused = 0;
};
inline constexpr portMUX_TYPE portMUX_INITIALIZER_UNLOCKED{};

#if defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) || defined(LHAL_TEST_ESPIDF_SPI_MASTER_HOST_HARNESS) || \
    defined(LHAL_TEST_ESPIDF_REGISTRY_GATE_HOST_HARNESS)
#include <memory>
#include <mutex>
#include <unordered_map>
namespace lhal_hostharness {
inline std::recursive_mutex& criticalSectionMutex(const portMUX_TYPE* mux)
{
    static std::mutex table_mtx;
    static std::unordered_map<const portMUX_TYPE*, std::unique_ptr<std::recursive_mutex>> table;
    std::lock_guard<std::mutex> guard(table_mtx);
    auto& entry = table[mux];
    if (!entry) {
        entry = std::make_unique<std::recursive_mutex>();
    }
    return *entry;
}
}  // namespace lhal_hostharness

inline void portENTER_CRITICAL_SAFE(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).lock();
}
inline void portEXIT_CRITICAL_SAFE(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).unlock();
}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).lock();
}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).unlock();
}
// Task-level critical section (the bus registry's gate uses it).
inline void portENTER_CRITICAL(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).lock();
}
inline void portEXIT_CRITICAL(portMUX_TYPE* mux)
{
    lhal_hostharness::criticalSectionMutex(mux).unlock();
}
#else
inline void portENTER_CRITICAL_SAFE(portMUX_TYPE*)
{
}
inline void portEXIT_CRITICAL_SAFE(portMUX_TYPE*)
{
}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE*)
{
}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE*)
{
}
inline void portENTER_CRITICAL(portMUX_TYPE*)
{
}
inline void portEXIT_CRITICAL(portMUX_TYPE*)
{
}
#endif
inline void portYIELD_FROM_ISR()
{
}

#if defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) || defined(LHAL_TEST_ESPIDF_SPI_MASTER_HOST_HARNESS)
#include <thread>
namespace lhal_hostharness {

struct TaskYieldHook {
    void (*callback)(void*) = nullptr;
    void* arg               = nullptr;
};
inline thread_local TaskYieldHook nextTaskYield{};

}  // namespace lhal_hostharness

inline void taskYIELD()
{
    const auto hook                 = lhal_hostharness::nextTaskYield;
    lhal_hostharness::nextTaskYield = {};
    if (hook.callback != nullptr) {
        hook.callback(hook.arg);
    }
    std::this_thread::yield();
}
#endif
