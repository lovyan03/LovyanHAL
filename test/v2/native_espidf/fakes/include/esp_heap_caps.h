// SPDX-License-Identifier: MIT
#pragma once

#include <cstddef>
#include <cstdlib>

constexpr unsigned MALLOC_CAP_DMA      = 1;
constexpr unsigned MALLOC_CAP_INTERNAL = 2;
constexpr unsigned MALLOC_CAP_8BIT     = 4;

namespace lhal_hostharness {
inline bool denyDmaHeapAlloc         = false;
inline unsigned lastAlignedHeapCaps  = 0;
inline size_t alignedHeapAllocations = 0;
inline size_t heapFrees              = 0;
inline unsigned lastHeapCaps         = 0;
inline size_t heapAllocations        = 0;
}  // namespace lhal_hostharness

inline void* heap_caps_malloc(size_t size, unsigned caps)
{
    lhal_hostharness::lastHeapCaps = caps;
    if ((caps & MALLOC_CAP_DMA) != 0 && lhal_hostharness::denyDmaHeapAlloc) {
        return nullptr;
    }
    void* ptr = std::malloc(size);
    if (ptr != nullptr) ++lhal_hostharness::heapAllocations;
    return ptr;
}

inline void* heap_caps_aligned_alloc(size_t alignment, size_t size, unsigned caps)
{
    lhal_hostharness::lastAlignedHeapCaps = caps;
    if ((caps & MALLOC_CAP_DMA) != 0 && lhal_hostharness::denyDmaHeapAlloc) {
        return nullptr;
    }
    void* ptr = nullptr;
    // ESP targets are 32-bit and accept 4-byte DMA alignment. POSIX on a
    // 64-bit host requires at least sizeof(void*) even though the stronger
    // host alignment still satisfies the product request.
    const size_t host_alignment = alignment < sizeof(void*) ? sizeof(void*) : alignment;
    if (posix_memalign(&ptr, host_alignment, size) != 0) return nullptr;
    ++lhal_hostharness::alignedHeapAllocations;
    return ptr;
}

inline void heap_caps_free(void* ptr)
{
    if (ptr != nullptr) ++lhal_hostharness::heapFrees;
    std::free(ptr);
}
