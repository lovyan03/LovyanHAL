// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_MEMORY_ALLOCATOR_INL_
#define LHAL_HAL_V2_MEMORY_ALLOCATOR_INL_

#include "lhal/v2/hal/memory/allocator.hpp"
#include "lhal/v2/hal/assert.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <new>
#include <utility>

namespace lhal {
namespace v2 {
namespace memory {

namespace {
FallbackOps validateFallback(FallbackOps fallback)
{
    LHAL_ASSERT(fallback.valid(), "Allocator fallback requires a malloc/free pair");
    return fallback.valid() ? fallback : FallbackOps{};
}
}  // namespace

namespace detail {
// The host pool keeps its storage inline with 64-byte alignment. Some
// embedded libstdc++ ports declare aligned new but cannot link it, so
// over-allocate through ordinary nothrow new and align by hand.
AllocatorState* AllocatorState::create(FallbackOps fallback_ops)
{
    constexpr size_t alignment = alignof(AllocatorState);
    static_assert((alignment & (alignment - 1u)) == 0u, "AllocatorState alignment must be a power of two");
    void* raw = ::operator new(sizeof(AllocatorState) + alignment - 1u + sizeof(void*), std::nothrow);
    if (raw == nullptr) {
        return nullptr;
    }
    const uintptr_t low                    = reinterpret_cast<uintptr_t>(raw) + sizeof(void*);
    const uintptr_t at                     = (low + alignment - 1u) & ~(static_cast<uintptr_t>(alignment) - 1u);
    void* place                            = reinterpret_cast<void*>(at);
    *(reinterpret_cast<void**>(place) - 1) = raw;
    return new (place) AllocatorState{fallback_ops};
}

void AllocatorState::retain(AllocatorState* state)
{
    if (state != nullptr) {
        state->refs.fetch_add(1, std::memory_order_relaxed);
    }
}

void AllocatorState::release(AllocatorState* state)
{
    if (state == nullptr || state->refs.fetch_sub(1, std::memory_order_acq_rel) != 1) {
        return;
    }
    void* raw = *(reinterpret_cast<void**>(state) - 1);
    state->~AllocatorState();
    ::operator delete(raw);
}

void* AllocatorState::mallocFallback(size_t size, usage_t usage)
{
    if (size == 0) {
        return nullptr;
    }

    auto malloc_fn = fallback.malloc_fn;
    if (malloc_fn != nullptr) {
        return malloc_fn(size, usage);
    }
#if defined(ESP_PLATFORM)
    if (usage == usage_t::Temp || usage == usage_t::PersistentDma) {
        return allocateEspidfTemp(size);
    }
#endif
    return std::malloc(size);
}

void AllocatorState::freeFallback(void* ptr)
{
    if (ptr == nullptr) {
        return;
    }

    auto free_fn = fallback.free_fn;
    if (free_fn != nullptr) {
        free_fn(ptr);
        return;
    }
    std::free(ptr);
}

void AllocatorState::deallocate(void* ptr)
{
    if (temp_pool.deallocate(ptr)) {
        temp_release_count.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    // A pointer inside the pool that the pool refused (double free or
    // interior pointer) must not reach the fallback `free` — that
    // would corrupt the heap. Contract violation: crash in debug,
    // ignore in release.
    if (temp_pool.owns(ptr)) {
        LHAL_ASSERT(false, "Allocator::deallocate: invalid in-pool pointer (double free or interior pointer)");
        return;
    }

    freeFallback(ptr);
}
}  // namespace detail

AllocatorRef::AllocatorRef(detail::AllocatorState* state) : _state{state}
{
    detail::AllocatorState::retain(_state);
}

AllocatorRef::AllocatorRef(const AllocatorRef& other) : AllocatorRef{other._state}
{
}

AllocatorRef::AllocatorRef(AllocatorRef&& other) noexcept : _state{other._state}
{
    other._state = nullptr;
}

AllocatorRef& AllocatorRef::operator=(const AllocatorRef& other)
{
    if (this != &other) {
        detail::AllocatorState::retain(other._state);
        detail::AllocatorState::release(_state);
        _state = other._state;
    }
    return *this;
}

AllocatorRef& AllocatorRef::operator=(AllocatorRef&& other) noexcept
{
    if (this != &other) {
        detail::AllocatorState::release(_state);
        _state       = other._state;
        other._state = nullptr;
    }
    return *this;
}

AllocatorRef::~AllocatorRef()
{
    detail::AllocatorState::release(_state);
}

void AllocatorRef::deallocate(void* ptr) const
{
    if (_state != nullptr) {
        _state->deallocate(ptr);
    }
}

Allocator::Allocator() : Allocator{FallbackOps{}}
{
}

Allocator::Allocator(FallbackOps fallback) : _state{detail::AllocatorState::create(validateFallback(fallback))}
{
}

Allocator::~Allocator()
{
    detail::AllocatorState::release(_state);
}

void* Allocator::allocate(size_t size, usage_t usage)
{
    if (_state == nullptr) {
        return nullptr;
    }
    if (usage == usage_t::Temp) {
        void* p = _state->temp_pool.allocate(size);
        if (p != nullptr) {
            return p;
        }
        void* fallback_ptr = _state->mallocFallback(size, usage);
#if LHAL_DEBUG_MEMORY_TEMP_STATS
        if (size > 0) {
            if (fallback_ptr != nullptr) {
                _state->temp_fallback_ok_count.fetch_add(1, std::memory_order_relaxed);
            } else {
                _state->temp_fallback_fail_count.fetch_add(1, std::memory_order_relaxed);
            }
        }
#endif
        return fallback_ptr;
    }

    return _state->mallocFallback(size, usage);
}

void* Allocator::reallocate(void* ptr, size_t preserve_size, size_t new_size, usage_t usage)
{
    if (ptr == nullptr) {
        return allocate(new_size, usage);
    }
    if (new_size == 0) {
        deallocate(ptr);
        return nullptr;
    }
    if (_state == nullptr) {
        return nullptr;
    }

    auto& pool = _state->temp_pool;
    // Dispatch on where `ptr` actually lives, not on `usage`: a
    // pool-owned pointer must never reach the fallback reallocator
    // (it is not a heap pointer). `usage` only decides where the
    // data moves to.
    if (pool.owns(ptr)) {
        if (usage == usage_t::Temp) {
            void* pool_ptr = pool.reallocate(ptr, preserve_size, new_size);
            if (pool_ptr != nullptr) {
                return pool_ptr;
            }
        }
        // Move out of the pool: either the usage changed away from
        // temp, or the pool cannot satisfy `new_size`.
        void* next = allocate(new_size, usage);
        if (next == nullptr) {
            return nullptr;
        }
        // `preserve_size` is caller input; clamp the copy to the actual
        // block run so it cannot read past the old pool allocation.
        const size_t pool_capacity = pool.allocationSize(ptr);
        std::memcpy(next, ptr, std::min(std::min(preserve_size, new_size), pool_capacity));
        deallocate(ptr);
        return next;
    }

    return reallocFallback(ptr, preserve_size, new_size, usage);
}

void* Allocator::reallocateInTempPool(void* ptr, size_t preserve_size, size_t new_size)
{
    if (_state == nullptr || ptr == nullptr || !_state->temp_pool.owns(ptr)) {
        return nullptr;
    }
    return _state->temp_pool.reallocate(ptr, preserve_size, new_size);
}

bool Allocator::resizeTempInPlace(void* ptr, size_t new_size)
{
    return _state != nullptr && ptr != nullptr && _state->temp_pool.resizeInPlace(ptr, new_size);
}

void Allocator::deallocate(void* ptr)
{
    if (_state != nullptr) {
        _state->deallocate(ptr);
    }
}

AllocatorRef Allocator::share() const
{
    return AllocatorRef{_state};
}

size_t Allocator::usedBlocks() const
{
    return _state != nullptr ? _state->temp_pool.usedBlocks() : 0;
}

size_t Allocator::freeTempBlocks() const
{
    return _state != nullptr ? _state->temp_pool.freeSingleBlocks() : 0;
}

bool Allocator::hasTempPool() const
{
    return _state != nullptr && _state->temp_pool.hasStorage();
}

size_t Allocator::largestFreeRun() const
{
    return _state != nullptr ? _state->temp_pool.largestFreeRun() : 0;
}

size_t Allocator::tempReleaseCount() const
{
    return _state != nullptr ? _state->temp_release_count.load(std::memory_order_relaxed) : 0;
}

#if LHAL_DEBUG_MEMORY_TEMP_STATS
size_t Allocator::debugTempFallbackOkCount() const
{
    return _state != nullptr ? _state->temp_fallback_ok_count.load(std::memory_order_relaxed) : 0;
}

size_t Allocator::debugTempFallbackFailCount() const
{
    return _state != nullptr ? _state->temp_fallback_fail_count.load(std::memory_order_relaxed) : 0;
}

size_t Allocator::debugTempPoolSearchMissCount() const
{
    return _state != nullptr ? _state->temp_pool.searchMissCount() : 0;
}
#endif

bool Allocator::isTempPoolAllocation(const void* ptr) const
{
    return _state != nullptr && _state->temp_pool.allocationSize(ptr) != 0;
}

void* Allocator::reallocFallback(void* ptr, size_t preserve_size, size_t new_size, usage_t usage)
{
    realloc_fn_t realloc_fn = _state->fallback.realloc_fn;
    if (realloc_fn != nullptr) {
        return realloc_fn(ptr, preserve_size, new_size, usage);
    }

    void* next = _state->mallocFallback(new_size, usage);
    if (next == nullptr) {
        return nullptr;
    }
    std::memcpy(next, ptr, std::min(preserve_size, new_size));
    _state->freeFallback(ptr);
    return next;
}

TempBuffer::TempBuffer(Allocator& alloc, size_t size, usage_t usage)
    : _alloc(&alloc), _ptr(alloc.allocate(size, usage)), _size(_ptr != nullptr ? size : 0), _usage(usage)
{
}

TempBuffer::~TempBuffer()
{
    reset();
}

TempBuffer::TempBuffer(TempBuffer&& other) noexcept
    : _alloc(other._alloc), _ptr(other._ptr), _size(other._size), _usage(other._usage)
{
    other._alloc = nullptr;
    other._ptr   = nullptr;
    other._size  = 0;
    other._usage = usage_t::Temp;
}

TempBuffer& TempBuffer::operator=(TempBuffer&& other) noexcept
{
    if (this != &other) {
        reset();
        _alloc       = other._alloc;
        _ptr         = other._ptr;
        _size        = other._size;
        _usage       = other._usage;
        other._alloc = nullptr;
        other._ptr   = nullptr;
        other._size  = 0;
        other._usage = usage_t::Temp;
    }
    return *this;
}

bool TempBuffer::reallocate(size_t size)
{
    if (_alloc == nullptr) {
        return size == 0;
    }
    void* ptr = _alloc->reallocate(_ptr, _size, size, _usage);
    if (ptr == nullptr && size != 0) {
        return false;
    }
    _ptr  = ptr;
    _size = size;
    return true;
}

void TempBuffer::reset()
{
    if (_ptr != nullptr && _alloc != nullptr) {
        _alloc->deallocate(_ptr);
    }
    _alloc = nullptr;
    _ptr   = nullptr;
    _size  = 0;
    _usage = usage_t::Temp;
}

void* TempBuffer::release()
{
    void* p = _ptr;
    _alloc  = nullptr;
    _ptr    = nullptr;
    _size   = 0;
    _usage  = usage_t::Temp;
    return p;
}

}  // namespace memory
}  // namespace v2
}  // namespace lhal

#endif  // LHAL_HAL_V2_MEMORY_ALLOCATOR_INL_
