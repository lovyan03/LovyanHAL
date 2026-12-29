// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_EVENT_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_EVENT_HPP

#if LHAL_FRAMEWORK_HAS_PICOSDK

#include <pico/sem.h>

#include <atomic>
#include <cstdint>

#include "../../../../../hal/error.hpp"
#include "../../../../../hal/types.hpp"

namespace lhal::v2::variants::frameworks::picosdk::hal::runtime {

/*!
  @brief Latching binary event satisfying the runtime::Event contract backed
  by Pico SDK's semaphore_t (max_permits = 1).

  Task/normal core context only; never call from an ISR. Repeated notify()
  calls merge into one latched permit while the atomic publication counter
  preserves release/acquire visibility across merged notifications.
 */
class Event {
public:
    Event(void)
    {
        ::sem_init(&_sem, 0, 1);
    }
    ~Event(void)                   = default;
    Event(const Event&)            = delete;
    Event& operator=(const Event&) = delete;

    ::lhal::v2::result_t<void> wait(uint32_t timeout_ms)
    {
        bool acquired = false;
        if (timeout_ms == 0u) {
            acquired = ::sem_try_acquire(&_sem);
        } else if (timeout_ms == ::lhal::v2::types::TIMEOUT_FOREVER) {
            ::sem_acquire_blocking(&_sem);
            acquired = true;
        } else {
            acquired = ::sem_acquire_timeout_ms(&_sem, timeout_ms);
        }
        if (!acquired) {
            return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::TIMEOUT_ERROR);
        }
        // Preserve release/acquire visibility for writes preceding merged
        // notifications even when sem_release() saw permits already at max.
        (void)_publication.fetch_add(0u, std::memory_order_acquire);
        return {};
    }

    void notify(void)
    {
        (void)_publication.fetch_add(1u, std::memory_order_release);
        (void)::sem_release(&_sem);
    }

private:
    semaphore_t _sem{};
    std::atomic<uint32_t> _publication{0u};
};

}  // namespace lhal::v2::variants::frameworks::picosdk::hal::runtime

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_RUNTIME_EVENT_HPP
