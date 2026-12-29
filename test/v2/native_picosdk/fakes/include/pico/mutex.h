// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_PICO_MUTEX_H_
#define LHAL_TEST_FAKE_PICO_MUTEX_H_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>

#include "pico/lock_core.h"

struct mutex_t {
    std::mutex guard;
    std::condition_variable cv;
    bool initialized         = false;
    bool locked              = false;
    lock_owner_id_t owner    = LOCK_INVALID_OWNER_ID;
    uint32_t last_timeout_ms = 0;
    uint32_t exit_calls      = 0;
};

inline void mutex_init(mutex_t* mtx)
{
    std::lock_guard<std::mutex> lk(mtx->guard);
    mtx->initialized     = true;
    mtx->locked          = false;
    mtx->owner           = LOCK_INVALID_OWNER_ID;
    mtx->last_timeout_ms = 0;
    mtx->exit_calls      = 0;
}

inline bool mutex_try_enter(mutex_t* mtx, uint32_t* owner_out)
{
    std::lock_guard<std::mutex> lk(mtx->guard);
    if (!mtx->locked) {
        mtx->locked = true;
        mtx->owner  = lock_get_caller_owner_id();
        return true;
    }
    if (owner_out != nullptr) {
        *owner_out = static_cast<uint32_t>(mtx->owner);
    }
    return false;
}

inline void mutex_enter_blocking(mutex_t* mtx)
{
    std::unique_lock<std::mutex> lk(mtx->guard);
    mtx->cv.wait(lk, [mtx]() { return !mtx->locked; });
    mtx->locked = true;
    mtx->owner  = lock_get_caller_owner_id();
}

inline bool mutex_enter_timeout_ms(mutex_t* mtx, uint32_t timeout_ms)
{
    std::unique_lock<std::mutex> lk(mtx->guard);
    mtx->last_timeout_ms = timeout_ms;
    if (!mtx->cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), [mtx]() { return !mtx->locked; })) {
        return false;
    }
    mtx->locked = true;
    mtx->owner  = lock_get_caller_owner_id();
    return true;
}

inline void mutex_exit(mutex_t* mtx)
{
    {
        std::lock_guard<std::mutex> lk(mtx->guard);
        mtx->locked = false;
        mtx->owner  = LOCK_INVALID_OWNER_ID;
        ++mtx->exit_calls;
    }
    mtx->cv.notify_all();
}

#endif  // LHAL_TEST_FAKE_PICO_MUTEX_H_
