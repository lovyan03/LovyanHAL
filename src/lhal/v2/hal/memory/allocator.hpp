// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_MEMORY_ALLOCATOR_HPP_
#define LHAL_HAL_V2_MEMORY_ALLOCATOR_HPP_

#include "../../../lhal_config.hpp"
#include "pool.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <atomic>
#include <memory>

namespace lhal {
namespace v2 {
namespace memory {

enum class usage_t : uint8_t {
    Temp,
    Persistent,
    PersistentSlow,
    PersistentDma,
};

struct FallbackOps {
    using malloc_fn_t  = void* (*)(size_t, usage_t);
    using realloc_fn_t = void* (*)(void*, size_t, size_t, usage_t);
    using free_fn_t    = void (*)(void*);

    constexpr FallbackOps() = default;
    constexpr FallbackOps(malloc_fn_t malloc, free_fn_t free) : malloc_fn{malloc}, free_fn{free}
    {
    }
    constexpr FallbackOps(malloc_fn_t malloc, realloc_fn_t realloc, free_fn_t free)
        : malloc_fn{malloc}, realloc_fn{realloc}, free_fn{free}
    {
    }

    constexpr bool valid() const
    {
        const bool standard = malloc_fn == nullptr && realloc_fn == nullptr && free_fn == nullptr;
        const bool custom   = malloc_fn != nullptr && free_fn != nullptr;
        return standard || custom;
    }

    malloc_fn_t malloc_fn   = nullptr;
    realloc_fn_t realloc_fn = nullptr;
    free_fn_t free_fn       = nullptr;
};

namespace detail {
// Everything an allocation needs to be returned: the temp pool, its
// release counter and the fallback hooks. Allocator shares it with
// AllocatorRef so pool storage outlives the Allocator while a holder
// still has bytes in it. Counted in place, not by std::shared_ptr: the
// state and its count are one nothrow allocation, so running out of
// heap leaves the Allocator empty instead of aborting without
// exceptions.
struct AllocatorState {
    explicit AllocatorState(FallbackOps fallback_ops) : fallback{fallback_ops}
    {
    }
    AllocatorState(const AllocatorState&)            = delete;
    AllocatorState& operator=(const AllocatorState&) = delete;

    void* mallocFallback(size_t size, usage_t usage);
    void freeFallback(void* ptr);
    void deallocate(void* ptr);

    // Null when the heap had no room for the state.
    static AllocatorState* create(FallbackOps fallback_ops);
    static void retain(AllocatorState* state);
    static void release(AllocatorState* state);

    FixedBlockPool<LHAL_CONFIG_MEMORY_TEMP_BLOCK_SIZE_BYTES, LHAL_CONFIG_MEMORY_TEMP_BLOCK_COUNT> temp_pool;
    std::atomic<size_t> temp_release_count{0};
#if LHAL_DEBUG_MEMORY_TEMP_STATS
    std::atomic<size_t> temp_fallback_ok_count{0};
    std::atomic<size_t> temp_fallback_fail_count{0};
#endif
    const FallbackOps fallback;
    std::atomic<uint32_t> refs{1};
};
}  // namespace detail

/// Returns allocations of an Allocator that may already be destroyed.
///
/// A copy keeps that allocator's temp pool storage allocated, so bytes
/// a DMA driver may still read or write are never freed under it. A
/// backend that has to keep such bytes past their owner's lifetime
/// holds one and calls deallocate() once the driver is done, or keeps
/// the bytes forever when the driver never returns them.
class AllocatorRef {
public:
    AllocatorRef() = default;
    AllocatorRef(const AllocatorRef& other);
    AllocatorRef(AllocatorRef&& other) noexcept;
    AllocatorRef& operator=(const AllocatorRef& other);
    AllocatorRef& operator=(AllocatorRef&& other) noexcept;
    ~AllocatorRef();

    /// Same as Allocator::deallocate() on the allocator it came from.
    void deallocate(void* ptr) const;

    /// Releases this handle without decrementing the shared reference count,
    /// keeping the underlying temp pool storage alive forever. Use only when
    /// an async DMA transfer cannot be confirmed idle before teardown.
    void leak() noexcept
    {
        _state = nullptr;
    }

    explicit operator bool() const
    {
        return _state != nullptr;
    }

private:
    friend class Allocator;
    // Takes a new hold on `state`.
    explicit AllocatorRef(detail::AllocatorState* state);

    detail::AllocatorState* _state = nullptr;
};

class Allocator {
public:
    using malloc_fn_t = FallbackOps::malloc_fn_t;
    /// Fallback reallocator hook.
    ///
    /// `preserve_size` is the number of bytes the caller wants to keep
    /// from `ptr`, not necessarily the backend allocation capacity.
    /// Implementations may use it as the copy bound when they cannot grow
    /// in place.
    using realloc_fn_t = FallbackOps::realloc_fn_t;
    using free_fn_t    = FallbackOps::free_fn_t;

    /// When the heap has no room for the allocator's own state, the
    /// Allocator is empty: allocate() returns nullptr, the queries
    /// return 0 or false, deallocate() ignores its argument and share()
    /// returns an empty AllocatorRef.
    Allocator();
    explicit Allocator(FallbackOps fallback);
    ~Allocator();
    Allocator(const Allocator&)            = delete;
    Allocator& operator=(const Allocator&) = delete;

    /// Allocates a buffer.
    ///
    /// Temporary allocations (`usage_t::Temp`) use the internal fixed-block
    /// pool first and fall back to the configured fallback allocator when the
    /// pool cannot satisfy the request.
    /// `usage_t::PersistentDma` bypasses the shared temp pool and allocates
    /// long-lived DMA-capable memory directly from the fallback allocator.
    /// On ESP-IDF, both `Temp` and `PersistentDma` return 64-byte-aligned,
    /// DMA-capable internal RAM.
    void* allocate(size_t size, usage_t usage = usage_t::Temp);

    /// Reallocates a buffer while preserving existing data.
    ///
    /// This is a low-level API. `preserve_size` is supplied by the caller
    /// and may be smaller than the old allocation, including zero, to
    /// intentionally reduce copy cost. LHAL preserves up to
    /// `min(preserve_size, new_size)` bytes. For pool-owned buffers the
    /// copy is additionally clamped to the actual pool allocation, so an
    /// oversized `preserve_size` cannot read past it; for fallback-owned
    /// buffers the old allocation size is unknown here, and a
    /// `preserve_size` larger than the readable old allocation may read
    /// undefined memory during fallback copy.
    ///
    /// The returned pointer may differ from `ptr`, including moves between
    /// the temp pool and fallback allocator. On failure, returns `nullptr`
    /// and leaves ownership and contents of `ptr` unchanged.
    void* reallocate(void* ptr, size_t preserve_size, size_t new_size, usage_t usage = usage_t::Temp);

    /// Resizes a temp-pool allocation without leaving the pool.
    ///
    /// Grows in place or moves within the pool, preserving
    /// `min(preserve_size, new_size)` bytes clamped to the old run. When
    /// the pool cannot satisfy `new_size`, or `ptr` is not a live pool
    /// allocation, returns `nullptr` and leaves `ptr` unchanged. Unlike
    /// reallocate(), never moves the bytes to the fallback allocator.
    void* reallocateInTempPool(void* ptr, size_t preserve_size, size_t new_size);

    /// Resizes a temp-pool allocation without moving it.
    ///
    /// Succeeds only when the pool blocks right after the allocation
    /// are free (or when shrinking). On failure, or when `ptr` is not a
    /// live pool allocation, returns false and leaves `ptr` unchanged.
    /// `new_size == 0` is a failure, not a release: use deallocate().
    /// Pointers into the first `min(old size, new size)` bytes stay
    /// valid. Shrinking returns the blocks past the new size to the
    /// pool, so pointers into them are not.
    bool resizeTempInPlace(void* ptr, size_t new_size);

    /// Deallocates a buffer returned by this allocator.
    void deallocate(void* ptr);

    /// A handle that can return this allocator's allocations after the
    /// Allocator is destroyed. See AllocatorRef.
    AllocatorRef share() const;

    size_t usedBlocks() const;
    /// Free pool blocks that can each be allocated as an independent buffer.
    size_t freeTempBlocks() const;
    /// True if this allocator has backing storage for its temp pool.
    bool hasTempPool() const;
    size_t largestFreeRun() const;
    size_t tempReleaseCount() const;
#if LHAL_DEBUG_MEMORY_TEMP_STATS
    /// Diagnostic counters enabled only when LHAL_DEBUG_MEMORY_TEMP_STATS=1.
    size_t debugTempFallbackOkCount() const;
    size_t debugTempFallbackFailCount() const;
    size_t debugTempPoolSearchMissCount() const;
#endif

    /// Returns whether `ptr` is the start of a live temp-pool allocation.
    ///
    /// This distinguishes pool storage from fallback allocations without
    /// inferring ownership from shared pool usage counters.
    bool isTempPoolAllocation(const void* ptr) const;

    static constexpr size_t tempBlockSize()
    {
        return LHAL_CONFIG_MEMORY_TEMP_BLOCK_SIZE_BYTES;
    }

    static constexpr size_t tempBlockCount()
    {
        return LHAL_CONFIG_MEMORY_TEMP_BLOCK_COUNT;
    }

    static constexpr size_t tempPoolSize()
    {
        return LHAL_CONFIG_MEMORY_TEMP_BLOCK_SIZE_BYTES * LHAL_CONFIG_MEMORY_TEMP_BLOCK_COUNT;
    }

private:
    void* reallocFallback(void* ptr, size_t preserve_size, size_t new_size, usage_t usage);

    // Shared with AllocatorRef holders. Null only when the state could
    // not be allocated.
    detail::AllocatorState* const _state;
};

class TempBuffer {
public:
    TempBuffer() = default;
    TempBuffer(Allocator& alloc, size_t size, usage_t usage = usage_t::Temp);
    ~TempBuffer();

    TempBuffer(TempBuffer&& other) noexcept;
    TempBuffer& operator=(TempBuffer&& other) noexcept;
    TempBuffer(const TempBuffer&)            = delete;
    TempBuffer& operator=(const TempBuffer&) = delete;

    void* data() const
    {
        return _ptr;
    }

    size_t size() const
    {
        return _size;
    }

    explicit operator bool() const
    {
        return _ptr != nullptr;
    }

    /// Reallocates this buffer.
    ///
    /// The buffer keeps track of its current valid data size and preserves
    /// that range automatically. The data pointer may change; call `data()`
    /// again after a successful reallocation.
    bool reallocate(size_t size);
    void reset();
    void* release();

private:
    Allocator* _alloc = nullptr;
    void* _ptr        = nullptr;
    size_t _size      = 0;
    usage_t _usage    = usage_t::Temp;
};

Allocator& defaultAllocator();

inline void* alloc_temp(size_t size)
{
    return defaultAllocator().allocate(size, usage_t::Temp);
}

inline void* alloc(size_t size, usage_t usage = usage_t::Persistent)
{
    return defaultAllocator().allocate(size, usage);
}

inline void* alloc_psram(size_t size)
{
    return defaultAllocator().allocate(size, usage_t::PersistentSlow);
}

inline void free(void* ptr)
{
    defaultAllocator().deallocate(ptr);
}

}  // namespace memory
}  // namespace v2
}  // namespace lhal

#endif  // LHAL_HAL_V2_MEMORY_ALLOCATOR_HPP_
