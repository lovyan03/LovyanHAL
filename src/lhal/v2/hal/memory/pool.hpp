// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_MEMORY_POOL_HPP_
#define LHAL_HAL_V2_MEMORY_POOL_HPP_

#include "../../../lhal_config.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#if __has_include(<freertos/FreeRTOS.h>)
#include <freertos/FreeRTOS.h>
#define LHAL_POOL_FREERTOS_CRITICAL_ 1
#endif
#endif
#ifndef LHAL_POOL_FREERTOS_CRITICAL_
#define LHAL_POOL_FREERTOS_CRITICAL_ 0
#endif

// The layout must not depend on what was included before this header, so the
// detection is read here. Only on these chips: host tests of the ESP-IDF
// backends define ESP_PLATFORM after including this header.
#if defined(PICO_RP2040) || defined(PICO_RP2350)
#include "../../variants/frameworks/_checker.hpp"
#endif
#if defined(LHAL_FRAMEWORK_HAS_PICOSDK) && LHAL_FRAMEWORK_HAS_PICOSDK && __has_include(<hardware/sync.h>)
#include <hardware/sync.h>
#define LHAL_POOL_PICO_SPINLOCK_ 1
#else
#define LHAL_POOL_PICO_SPINLOCK_ 0
#endif

namespace lhal::v2::memory::detail {

inline constexpr size_t kTempAlignment = 64;

#if defined(ESP_PLATFORM)
inline void* allocateEspidfTemp(size_t size)
{
    return ::heap_caps_aligned_alloc(kTempAlignment, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
}
#endif

template <size_t BlockSize, size_t BlockCount>
class FixedBlockPool {
    static_assert(BlockSize >= 4, "BlockSize must be >= 4");
    static_assert((BlockSize & 3) == 0, "BlockSize must be a multiple of 4");
    static_assert(BlockCount >= 1, "BlockCount must be >= 1");
    static_assert(BlockCount <= 32, "This pool variant stores block usage in one 32-bit bitmap");

public:
    FixedBlockPool()                                 = default;
    FixedBlockPool(const FixedBlockPool&)            = delete;
    FixedBlockPool& operator=(const FixedBlockPool&) = delete;

#if defined(ESP_PLATFORM)
    ~FixedBlockPool()
    {
        if (auto* p = storage_.load(std::memory_order_relaxed)) ::heap_caps_free(p);
    }
#endif

    void* allocate(size_t size);
    void* reallocate(void* ptr, size_t preserve_size, size_t new_size);
    /// Grows or shrinks the run starting at `ptr` without moving it.
    /// Returns false, leaving the run unchanged, when the blocks after it
    /// are taken or `ptr` is not a live run start.
    bool resizeInPlace(void* ptr, size_t new_size);
    bool deallocate(void* ptr);
    bool owns(const void* ptr) const;
    /// Byte capacity of the block run starting at `ptr` (0 when `ptr` is
    /// not a live run start). Lets the owner clamp copies when moving a
    /// pool allocation out to the fallback heap.
    size_t allocationSize(const void* ptr) const;
    size_t usedBlocks() const;
    size_t freeSingleBlocks() const;
    size_t largestFreeRun() const;
#if LHAL_DEBUG_MEMORY_TEMP_STATS
    size_t searchMissCount() const
    {
        return search_miss_count_.load(std::memory_order_relaxed);
    }
#endif

    bool hasStorage() const
    {
#if defined(ESP_PLATFORM)
        // A capacity probe must back advertised receive credit with real storage.
        if (storage_.load(std::memory_order_acquire)) return true;
        // Allocation and disposal can take heap locks. Only publish under the pool lock.
        auto* candidate = static_cast<uint8_t*>(allocateEspidfTemp(kPoolSize));
        lockPool();
        auto* installed = storage_.load(std::memory_order_relaxed);
        if (!installed && candidate) {
            installed = candidate;
            storage_.store(installed, std::memory_order_release);
            candidate = nullptr;
        }
        unlockPool();
        if (candidate) ::heap_caps_free(candidate);
        return installed != nullptr;
#else
        return true;
#endif
    }

    static constexpr size_t blockSize()
    {
        return BlockSize;
    }

    static constexpr size_t blockCount()
    {
        return BlockCount;
    }

    static constexpr size_t poolSize()
    {
        return kPoolSize;
    }

private:
    static constexpr size_t kPoolSize = BlockSize * BlockCount;

    static constexpr bool isAlignedStart(size_t index)
    {
#if defined(ESP_PLATFORM)
        return (index * BlockSize) % kTempAlignment == 0;
#else
        (void)index;
        return true;
#endif
    }

    void lockPool() const;
    void unlockPool() const;
    bool containsPointer(const void* ptr) const;
    void* search(size_t needed);
    void* allocateRun(size_t index, size_t count);
    bool isRunFree(uint32_t bitmap, size_t index, size_t count) const;
    bool findFreeRunInBitmap(uint32_t bitmap, size_t needed, size_t& found) const;
    bool findFreeRun(size_t needed, size_t& found) const;

#if defined(ESP_PLATFORM)
    // Each domain owns its pool. Place the backing in DMA-capable internal
    // RAM independently of where the containing domain or allocator lives.
    mutable std::atomic<uint8_t*> storage_{nullptr};
#else
    alignas(kTempAlignment) uint8_t storage_[kPoolSize]{};
#endif
    uint32_t bitmap_ = 0;
    uint8_t block_counts_[BlockCount]{};
#if LHAL_DEBUG_MEMORY_TEMP_STATS
    std::atomic<size_t> search_miss_count_{0};
#endif
    /*!
      Task-context only. Calling from an ISR on a single-core system will
      deadlock immediately because the ISR preempts the task that holds the
      lock and then waits forever for itself.

      On ESP targets the lock is a FreeRTOS critical section instead of a
      plain spinlock: while a task is inside one of these short operations
      (metadata operations over at most 32 blocks) it cannot be preempted on its own core, so a
      higher-priority task on a single-core chip can never spin waiting
      for a holder that cannot run; on dual-core chips the waiter spins
      on its own core while the holder finishes on the other. Other
      targets keep the atomic_flag spin below: hosted OSes timeslice the
      spinning thread, and the remaining bare-metal cores run no
      preemptive fixed-priority tasks against this pool.
     */
#if LHAL_POOL_FREERTOS_CRITICAL_
    mutable ::portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
#elif LHAL_POOL_PICO_SPINLOCK_
    // RP2040 / RP2350: a striped Pico SDK spin lock, held with interrupts off,
    // guards the pool across both cores without claiming a lock of its own. A
    // plain atomic_flag would not do: RP2040 cannot link it (no
    // __atomic_test_and_set), and under FreeRTOS a task holding it could be
    // preempted by one that spins on it. Same task-context-only, non-nested
    // contract as the FreeRTOS critical section path above.
    mutable ::spin_lock_t* _spin_lock = ::spin_lock_instance(::next_striped_spin_lock_num());
    mutable uint32_t _saved_irq       = 0;
#else
    mutable std::atomic_flag _lock = ATOMIC_FLAG_INIT;
#endif
};

}  // namespace lhal::v2::memory::detail

#endif  // LHAL_HAL_V2_MEMORY_POOL_HPP_
