// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_MUTEX_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_MUTEX_HPP

#if LHAL_FRAMEWORK_HAS_PICOSDK

#include <pico/mutex.h>

#include <atomic>
#include <cstdint>

#include "../../../../../hal/error.hpp"
#include "../../../../../hal/types.hpp"

namespace lhal::v2::variants::frameworks::picosdk::hal::runtime {

/*!
  @brief Cross-core mutex satisfying the runtime::Mutex contract backed by
  Pico SDK's mutex_t.

  The owner is the caller id of the Pico SDK locks: the core number, or the
  task when an RTOS adapter is configured. Without one, unlock() cannot tell
  two contexts on the same core apart.

  Task/normal core context only; never call from an ISR. Static construction
  calls mutex_init(), which is safe because Pico SDK's crt0 runs runtime_init()
  (including PICO_RUNTIME_INIT_SPIN_LOCKS_RESET) before __init_array.
 */
class Mutex {
public:
    Mutex(void)
    {
        ::mutex_init(&_mtx);
    }
    ~Mutex(void)                   = default;
    Mutex(const Mutex&)            = delete;
    Mutex& operator=(const Mutex&) = delete;

    ::lhal::v2::result_t<void> lock(uint32_t timeout_ms)
    {
        if (timeout_ms == 0u) {
            if (!::mutex_try_enter(&_mtx, nullptr)) {
                return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::TIMEOUT_ERROR);
            }
        } else if (timeout_ms == ::lhal::v2::types::TIMEOUT_FOREVER) {
            ::mutex_enter_blocking(&_mtx);
        } else {
            if (!::mutex_enter_timeout_ms(&_mtx, timeout_ms)) {
                return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::TIMEOUT_ERROR);
            }
        }
        _owner.store(lock_get_caller_owner_id(), std::memory_order_relaxed);
        return {};
    }

    ::lhal::v2::result_t<void> unlock(void)
    {
        const lock_owner_id_t caller = lock_get_caller_owner_id();
        if (_owner.load(std::memory_order_relaxed) != caller) {
            return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_STATE);
        }
        _owner.store(LOCK_INVALID_OWNER_ID, std::memory_order_relaxed);
        ::mutex_exit(&_mtx);
        return {};
    }

private:
    mutex_t _mtx{};
    std::atomic<lock_owner_id_t> _owner{LOCK_INVALID_OWNER_ID};
};

}  // namespace lhal::v2::variants::frameworks::picosdk::hal::runtime

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_MUTEX_HPP
