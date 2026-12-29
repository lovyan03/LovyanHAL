// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_PICO_SEM_H_
#define LHAL_TEST_FAKE_PICO_SEM_H_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>

#include "pico/time.h"

struct semaphore_t {
    std::mutex guard;
    std::condition_variable cv;
    bool initialized         = false;
    int16_t permits          = 0;
    int16_t max_permits      = 0;
    uint32_t last_timeout_ms = 0;
};

inline void sem_init(semaphore_t* sem, int16_t initial_permits, int16_t max_permits)
{
    std::lock_guard<std::mutex> lk(sem->guard);
    sem->initialized     = true;
    sem->permits         = initial_permits;
    sem->max_permits     = max_permits;
    sem->last_timeout_ms = 0;
}

inline bool sem_try_acquire(semaphore_t* sem)
{
    std::lock_guard<std::mutex> lk(sem->guard);
    if (sem->permits > 0) {
        --sem->permits;
        return true;
    }
    return false;
}

inline void sem_acquire_blocking(semaphore_t* sem)
{
    std::unique_lock<std::mutex> lk(sem->guard);
    sem->cv.wait(lk, [sem]() { return sem->permits > 0; });
    --sem->permits;
}

inline bool sem_acquire_timeout_ms(semaphore_t* sem, uint32_t timeout_ms)
{
    std::unique_lock<std::mutex> lk(sem->guard);
    sem->last_timeout_ms = timeout_ms;
    if (!sem->cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), [sem]() { return sem->permits > 0; })) {
        return false;
    }
    --sem->permits;
    return true;
}

inline bool sem_release(semaphore_t* sem)
{
    bool increased = false;
    {
        std::lock_guard<std::mutex> lk(sem->guard);
        if (sem->permits < sem->max_permits) {
            ++sem->permits;
            increased = true;
        }
    }
    if (increased) {
        sem->cv.notify_all();
    }
    return increased;
}

#endif  // LHAL_TEST_FAKE_PICO_SEM_H_
