// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include "lhal/v2/hal/memory/pool.inl"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <new>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {
// Set to make the next nothrow new fail, as on a device with no heap left.
bool fail_nothrow_new = false;
}  // namespace

// Replaces the global nothrow form only; the throwing forms stay as they
// are, and both kinds of memory go back through the same free().
void* operator new(std::size_t size, const std::nothrow_t&) noexcept
{
    if (fail_nothrow_new) {
        return nullptr;
    }
    return std::malloc(size == 0 ? 1 : size);
}

namespace {

using lhal::v2::getLovyan_Hal;
using lhal::v2::memory::Allocator;
using lhal::v2::memory::AllocatorRef;
using lhal::v2::memory::FallbackOps;
using lhal::v2::memory::TempBuffer;
using lhal::v2::memory::usage_t;

struct FallbackCounters {
    static inline size_t malloc_count               = 0;
    static inline size_t realloc_count              = 0;
    static inline size_t free_count                 = 0;
    static inline usage_t last_usage                = usage_t::Temp;
    static inline void* last_freed                  = nullptr;
    static inline size_t last_realloc_preserve_size = 0;
    static inline size_t last_realloc_new_size      = 0;

    static void reset()
    {
        malloc_count               = 0;
        realloc_count              = 0;
        free_count                 = 0;
        last_usage                 = usage_t::Temp;
        last_freed                 = nullptr;
        last_realloc_preserve_size = 0;
        last_realloc_new_size      = 0;
    }

    static void* mallocFn(size_t size, usage_t usage)
    {
        ++malloc_count;
        last_usage = usage;
        return std::malloc(size);
    }

    static void* reallocFn(void* ptr, size_t preserve_size, size_t new_size, usage_t usage)
    {
        ++realloc_count;
        last_usage                 = usage;
        last_realloc_preserve_size = preserve_size;
        last_realloc_new_size      = new_size;
        return std::realloc(ptr, new_size);
    }

    static void freeFn(void* ptr)
    {
        ++free_count;
        last_freed = ptr;
        std::free(ptr);
    }

    static void freeNoop(void* ptr)
    {
        ++free_count;
        last_freed = ptr;
    }
};

}  // namespace

TEST(MemoryAllocator, NoHeapForTheStateLeavesAnEmptyAllocator)
{
    FallbackCounters::reset();
    fail_nothrow_new = true;
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::reallocFn, &FallbackCounters::freeFn}};
    fail_nothrow_new = false;

    EXPECT_EQ(alloc.allocate(16, usage_t::Temp), nullptr);
    EXPECT_EQ(alloc.allocate(16, usage_t::Persistent), nullptr);
    EXPECT_EQ(alloc.reallocate(nullptr, 0, 16, usage_t::Temp), nullptr);
    alloc.deallocate(nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 0u);
    EXPECT_EQ(FallbackCounters::realloc_count, 0u);
    EXPECT_EQ(FallbackCounters::free_count, 0u);

    int outside = 0;
    EXPECT_EQ(alloc.reallocateInTempPool(&outside, 0, 16), nullptr);
    EXPECT_FALSE(alloc.resizeTempInPlace(&outside, 16));
    EXPECT_FALSE(alloc.isTempPoolAllocation(&outside));
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    EXPECT_EQ(alloc.freeTempBlocks(), 0u);
    EXPECT_FALSE(alloc.hasTempPool());
    EXPECT_EQ(alloc.largestFreeRun(), 0u);
    EXPECT_EQ(alloc.tempReleaseCount(), 0u);

    AllocatorRef ref = alloc.share();
    EXPECT_FALSE(static_cast<bool>(ref));
    ref.deallocate(nullptr);

    TempBuffer buffer{alloc, 16};
    EXPECT_EQ(buffer.data(), nullptr);
    EXPECT_EQ(buffer.size(), 0u);
}

TEST(MemoryAllocator, SharedStateOutlivesTheAllocatorWhileARefHoldsIt)
{
    void* block = nullptr;
    AllocatorRef kept;
    {
        Allocator alloc;
        block = alloc.allocate(1, usage_t::Temp);
        ASSERT_NE(block, nullptr);
        ASSERT_TRUE(alloc.isTempPoolAllocation(block));
        AllocatorRef first = alloc.share();
        AllocatorRef copy{first};
        kept = std::move(copy);
        EXPECT_TRUE(static_cast<bool>(first));
        EXPECT_FALSE(static_cast<bool>(copy));
    }
    ASSERT_TRUE(static_cast<bool>(kept));
    std::memset(block, 0x5a, Allocator::tempBlockSize());
    kept.deallocate(block);
}

TEST(MemoryAllocator, ZeroSizeReturnsNull)
{
    Allocator alloc;
    EXPECT_EQ(alloc.allocate(0), nullptr);
}

TEST(MemoryAllocator, TempPoolBlocksAreAlignedAndReturned)
{
    Allocator alloc;
    TempBuffer first{alloc, Allocator::tempBlockSize()};
    TempBuffer second{alloc, Allocator::tempBlockSize()};
    ASSERT_TRUE(alloc.isTempPoolAllocation(first.data()));
    ASSERT_TRUE(alloc.isTempPoolAllocation(second.data()));
    EXPECT_EQ(reinterpret_cast<uintptr_t>(first.data()) % 64, 0u);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(second.data()) % 64, 0u);
    ASSERT_TRUE(second.reallocate(Allocator::tempBlockSize() + 1));
    EXPECT_TRUE(alloc.isTempPoolAllocation(second.data()));
    EXPECT_EQ(reinterpret_cast<uintptr_t>(second.data()) % 64, 0u);
    first.reset();
    second.reset();
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, CopiesFallbackFamilyAtConstruction)
{
    FallbackCounters::reset();
    FallbackOps ops{&FallbackCounters::mallocFn, &FallbackCounters::freeFn};
    Allocator alloc{ops};
    ops = {};

    void* ptr = alloc.allocate(8, usage_t::Persistent);
    ASSERT_NE(ptr, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    alloc.deallocate(ptr);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
}

#if !defined(NDEBUG)
TEST(MemoryAllocatorDeathTest, InvalidFallbackFamilyAsserts)
{
    EXPECT_DEATH(([] { Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, nullptr}}; }()),
                 "requires a malloc/free pair");
}
#else
TEST(MemoryAllocator, InvalidFallbackFamilyUsesStandardFamily)
{
    FallbackCounters::reset();
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, nullptr}};
    void* ptr = alloc.allocate(8, usage_t::Persistent);
    ASSERT_NE(ptr, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 0u);
    alloc.deallocate(ptr);
}
#endif

TEST(ResourceDomain, CopiesShareConstructionTimeAllocator)
{
    FallbackCounters::reset();
    lhal::v2::ResourceDomain domain{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    auto copy = domain;
    lhal::v2::Hal hal{domain};
    EXPECT_TRUE(domain.sharesStateWith(copy));

    void* first  = copy.memory().allocate(8, usage_t::Persistent);
    void* second = hal.Memory.allocate(8, usage_t::Persistent);
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 2u);
    domain.memory().deallocate(first);
    hal.Memory.deallocate(second);
    EXPECT_EQ(FallbackCounters::free_count, 2u);
}

TEST(MemoryAllocator, ZeroSizeDoesNotCallFallback)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    EXPECT_EQ(alloc.allocate(0), nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 0u);
}

TEST(MemoryAllocator, OneByteAllocationUsesOneBlock)
{
    Allocator alloc;
    void* p = alloc.allocate(1);

    ASSERT_NE(p, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    EXPECT_EQ(alloc.largestFreeRun(), Allocator::tempBlockCount() - 1u);

    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    EXPECT_EQ(alloc.largestFreeRun(), Allocator::tempBlockCount());
}

TEST(MemoryAllocator, BoundaryAndMultiBlockAllocation)
{
    Allocator alloc;
    void* one = alloc.allocate(Allocator::tempBlockSize());
    void* two = alloc.allocate(Allocator::tempBlockSize() + 1u);

    ASSERT_NE(one, nullptr);
    ASSERT_NE(two, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 3u);

    alloc.deallocate(two);
    alloc.deallocate(one);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, SmallAllocationsAlternateHeadAndTail)
{
    Allocator alloc;
    auto* first  = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    auto* second = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    auto* third  = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));

    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    ASSERT_NE(third, nullptr);
    ASSERT_GT(second, first);
    EXPECT_EQ(static_cast<size_t>(second - first), Allocator::tempPoolSize() - Allocator::tempBlockSize());
    EXPECT_EQ(third, first + Allocator::tempBlockSize());

    alloc.deallocate(third);
    alloc.deallocate(second);
    alloc.deallocate(first);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, FullPoolAllocationUsesAllBlocks)
{
    Allocator alloc;
    void* p = alloc.allocate(Allocator::tempPoolSize());

    ASSERT_NE(p, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount());
    EXPECT_EQ(alloc.largestFreeRun(), 0u);

    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, OversizeTempFallsBack)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    void* p = alloc.allocate(Allocator::tempPoolSize() + 1u, usage_t::Temp);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(FallbackCounters::last_usage, usage_t::Temp);
    EXPECT_EQ(alloc.usedBlocks(), 0u);

    alloc.deallocate(p);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
}

TEST(MemoryAllocator, PoolExhaustionFallsBack)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    void* full = alloc.allocate(Allocator::tempPoolSize());
    ASSERT_NE(full, nullptr);

    void* extra = alloc.allocate(1, usage_t::Temp);
    ASSERT_NE(extra, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount());

    alloc.deallocate(extra);
    alloc.deallocate(full);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, IdentifiesOnlyLiveTempPoolAllocationStarts)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    auto* pool = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(pool, nullptr);
    void* fallback = alloc.allocate(1, usage_t::Persistent);
    ASSERT_NE(fallback, nullptr);

    EXPECT_TRUE(alloc.isTempPoolAllocation(pool));
    EXPECT_FALSE(alloc.isTempPoolAllocation(pool + 1));
    EXPECT_FALSE(alloc.isTempPoolAllocation(fallback));
    EXPECT_FALSE(alloc.isTempPoolAllocation(nullptr));

    alloc.deallocate(pool);
    EXPECT_FALSE(alloc.isTempPoolAllocation(pool));
    alloc.deallocate(fallback);
}

TEST(MemoryAllocator, RepeatedSmallAllocationsExhaustPoolThenFallback)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    std::array<void*, Allocator::tempBlockCount()> blocks{};
    for (auto& block : blocks) {
        block = alloc.allocate(1, usage_t::Temp);
        ASSERT_NE(block, nullptr);
    }
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount());
    EXPECT_EQ(alloc.largestFreeRun(), 0u);
    EXPECT_EQ(FallbackCounters::malloc_count, 0u);

    void* extra = alloc.allocate(1, usage_t::Temp);
    ASSERT_NE(extra, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount());

    alloc.deallocate(extra);
    for (auto* block : blocks) {
        alloc.deallocate(block);
    }
    EXPECT_EQ(FallbackCounters::free_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, PersistentBypassesPool)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    void* p = alloc.allocate(16, usage_t::Persistent);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(FallbackCounters::last_usage, usage_t::Persistent);
    EXPECT_EQ(alloc.usedBlocks(), 0u);

    alloc.deallocate(p);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
}

TEST(MemoryAllocator, PersistentReallocateUsesFallbackReallocator)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::reallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(16, usage_t::Persistent));
    ASSERT_NE(p, nullptr);
    p[0] = 0x56;

    auto* grown = static_cast<unsigned char*>(alloc.reallocate(p, 16, 64, usage_t::Persistent));
    ASSERT_NE(grown, nullptr);
    EXPECT_EQ(grown[0], 0x56);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(FallbackCounters::realloc_count, 1u);
    EXPECT_EQ(FallbackCounters::last_usage, usage_t::Persistent);
    EXPECT_EQ(FallbackCounters::last_realloc_preserve_size, 16u);
    EXPECT_EQ(FallbackCounters::last_realloc_new_size, 64u);
    EXPECT_EQ(FallbackCounters::free_count, 0u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);

    alloc.deallocate(grown);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
}

TEST(MemoryAllocator, PoolPointerReallocAcrossUsageMovesOutOfPool)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::reallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(16, usage_t::Temp));
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    std::memset(p, 0xA5, 16);

    // Promoting a pool-owned buffer to persistent must NOT hand the pool
    // pointer to the fallback reallocator (it is not a heap pointer);
    // it must allocate at the destination, copy, and release the block.
    auto* promoted = static_cast<unsigned char*>(alloc.reallocate(p, 16, 64, usage_t::Persistent));
    ASSERT_NE(promoted, nullptr);
    EXPECT_EQ(FallbackCounters::realloc_count, 0u);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(FallbackCounters::last_usage, usage_t::Persistent);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    for (size_t i = 0; i < 16; ++i) {
        EXPECT_EQ(promoted[i], 0xA5);
    }

    alloc.deallocate(promoted);
    EXPECT_EQ(FallbackCounters::free_count, 1u);
}

TEST(MemoryAllocator, PoolMoveOutClampsCopyToBlockRun)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::reallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(16, usage_t::Temp));
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    std::memset(p, 0x5A, 16);

    // Grow past the pool with an oversized `preserve_size`: both exceed
    // the one-block run, so an unclamped copy would read far past the
    // allocation (and even past the pool storage). The clamp bounds the
    // copy to the actual block run.
    const size_t huge_preserve = Allocator::tempPoolSize() * 2;
    const size_t big_new_size  = Allocator::tempPoolSize() + 64;
    auto* moved = static_cast<unsigned char*>(alloc.reallocate(p, huge_preserve, big_new_size, usage_t::Temp));
    ASSERT_NE(moved, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    for (size_t i = 0; i < 16; ++i) {
        EXPECT_EQ(moved[i], 0x5A);
    }

    alloc.deallocate(moved);
}

TEST(MemoryAllocator, DeallocateNullIsSafe)
{
    Allocator alloc;
    alloc.deallocate(nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, DeallocateNullDoesNotCallFallback)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    alloc.deallocate(nullptr);
    EXPECT_EQ(FallbackCounters::free_count, 0u);
}

// An invalid pointer inside the pool (interior pointer or double free)
// must never reach the fallback `free` (heap corruption). Debug builds
// assert; release builds ignore it. The death tests below pin down the
// debug behaviour; the release branch checks the silent-ignore path.
#if !defined(NDEBUG)
TEST(MemoryAllocatorDeathTest, InteriorPoolPointerAsserts)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeNoop}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(p, nullptr);

    EXPECT_DEATH({ alloc.deallocate(p + 1); }, "invalid in-pool pointer");
    EXPECT_EQ(FallbackCounters::free_count, 0u);

    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocatorDeathTest, DoubleFreeOfPoolBlockAsserts)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeNoop}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(p, nullptr);
    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);

    EXPECT_DEATH({ alloc.deallocate(p); }, "invalid in-pool pointer");
    EXPECT_EQ(FallbackCounters::free_count, 0u);
}
#else
TEST(MemoryAllocator, NonBoundaryPoolPointerIgnoredWithoutFallbackFree)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeNoop}};
    FallbackCounters::reset();

    auto* p = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(p, nullptr);

    alloc.deallocate(p + 1);
    EXPECT_EQ(FallbackCounters::free_count, 0u);
    EXPECT_EQ(alloc.usedBlocks(), 1u);

    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}
#endif  // !defined(NDEBUG)

TEST(MemoryAllocator, MixedAllocateFreeReusesReleasedBlocks)
{
    Allocator alloc;
    auto* first  = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    auto* second = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    auto* third  = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    auto* fourth = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));

    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    ASSERT_NE(third, nullptr);
    ASSERT_NE(fourth, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 4u);

    alloc.deallocate(second);
    alloc.deallocate(third);
    EXPECT_EQ(alloc.usedBlocks(), 2u);

    void* reused_tail = alloc.allocate(Allocator::tempBlockSize());
    void* reused_head = alloc.allocate(Allocator::tempBlockSize());
    EXPECT_EQ(reused_tail, second);
    EXPECT_EQ(reused_head, third);
    EXPECT_EQ(alloc.usedBlocks(), 4u);

    alloc.deallocate(reused_head);
    alloc.deallocate(reused_tail);
    alloc.deallocate(fourth);
    alloc.deallocate(first);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, FragmentedPoolCanAllocateFromAnotherRun)
{
    Allocator alloc;
    void* a = alloc.allocate(Allocator::tempBlockSize());
    void* b = alloc.allocate(Allocator::tempBlockSize());
    void* c = alloc.allocate(Allocator::tempBlockSize());

    ASSERT_NE(a, nullptr);
    ASSERT_NE(b, nullptr);
    ASSERT_NE(c, nullptr);

    alloc.deallocate(b);
    EXPECT_EQ(alloc.usedBlocks(), 2u);

    void* large = alloc.allocate(Allocator::tempBlockSize() * 4u);
    ASSERT_NE(large, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 6u);

    alloc.deallocate(large);
    alloc.deallocate(c);
    alloc.deallocate(a);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, FragmentedPoolFallsBackWhenNoContiguousRunFits)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    std::array<unsigned char*, Allocator::tempBlockCount()> blocks{};
    for (auto& block : blocks) {
        block = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
        ASSERT_NE(block, nullptr);
    }
    std::sort(blocks.begin(), blocks.end());

    for (size_t i = 1; i < blocks.size(); i += 2) {
        alloc.deallocate(blocks[i]);
    }
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount() / 2u);
    EXPECT_EQ(alloc.largestFreeRun(), 1u);

    void* needs_two_blocks = alloc.allocate(Allocator::tempBlockSize() * 2u, usage_t::Temp);
    ASSERT_NE(needs_two_blocks, nullptr);
    EXPECT_EQ(FallbackCounters::malloc_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), Allocator::tempBlockCount() / 2u);

    alloc.deallocate(needs_two_blocks);
    for (size_t i = 0; i < blocks.size(); i += 2) {
        alloc.deallocate(blocks[i]);
    }
    EXPECT_EQ(FallbackCounters::free_count, 1u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, ReallocateGrowsPoolBlockInPlaceWhenTailIsFree)
{
    Allocator alloc;
    auto* p = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(p, nullptr);
    p[0] = 0x12;

    void* grown = alloc.reallocate(p, Allocator::tempBlockSize(), Allocator::tempBlockSize() * 2u);
    EXPECT_EQ(grown, p);
    EXPECT_EQ(static_cast<unsigned char*>(grown)[0], 0x12);
    EXPECT_EQ(alloc.usedBlocks(), 2u);

    alloc.deallocate(grown);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, ReallocateMovesPoolBlockWhenTailIsOccupied)
{
    Allocator alloc{FallbackOps{&FallbackCounters::mallocFn, &FallbackCounters::freeFn}};
    FallbackCounters::reset();

    auto* p       = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    void* tail    = alloc.allocate(Allocator::tempBlockSize());
    void* blocker = alloc.allocate(Allocator::tempBlockSize());
    ASSERT_NE(p, nullptr);
    ASSERT_NE(tail, nullptr);
    ASSERT_NE(blocker, nullptr);
    p[0] = 0x34;

    void* grown = alloc.reallocate(p, Allocator::tempBlockSize(), Allocator::tempBlockSize() * 2u);
    ASSERT_NE(grown, nullptr);
    EXPECT_NE(grown, p);
    EXPECT_EQ(static_cast<unsigned char*>(grown)[0], 0x34);
    EXPECT_EQ(alloc.usedBlocks(), 4u);
    EXPECT_EQ(FallbackCounters::malloc_count, 0u);

    alloc.deallocate(grown);
    alloc.deallocate(blocker);
    alloc.deallocate(tail);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    EXPECT_EQ(FallbackCounters::free_count, 0u);
}

TEST(MemoryAllocator, OverlappingPoolMovePreservesPayloadAndAdjacentAllocation)
{
    lhal::v2::memory::detail::FixedBlockPool<64, 4> pool;
    auto* head = static_cast<unsigned char*>(pool.allocate(64));
    auto* tail = static_cast<unsigned char*>(pool.allocate(64));
    auto* src  = static_cast<unsigned char*>(pool.allocate(128));
    ASSERT_NE(head, nullptr);
    ASSERT_EQ(src, head + 64);
    ASSERT_EQ(tail, src + 128);
    for (size_t i = 0; i < 128; ++i) src[i] = static_cast<unsigned char>(i);
    *tail = 0xa5;
    ASSERT_TRUE(pool.deallocate(head));
    ASSERT_EQ(pool.reallocate(src, 128, 192), head);
    for (size_t i = 0; i < 128; ++i) EXPECT_EQ(head[i], i);
    EXPECT_EQ(*tail, 0xa5);
    EXPECT_EQ(pool.usedBlocks(), 4u);
    EXPECT_FALSE(pool.deallocate(src));
    EXPECT_TRUE(pool.deallocate(head));
    EXPECT_TRUE(pool.deallocate(tail));
    EXPECT_EQ(pool.usedBlocks(), 0u);
}

TEST(MemoryAllocator, ReallocateShrinksPoolBlockInPlace)
{
    Allocator alloc;
    void* p = alloc.allocate(Allocator::tempBlockSize() * 3u);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 3u);

    void* shrunk = alloc.reallocate(p, Allocator::tempBlockSize() * 3u, Allocator::tempBlockSize());
    EXPECT_EQ(shrunk, p);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    EXPECT_EQ(alloc.largestFreeRun(), Allocator::tempBlockCount() - 1u);

    alloc.deallocate(shrunk);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, ReallocateCanDropPreservedData)
{
    Allocator alloc;
    auto* p = static_cast<unsigned char*>(alloc.allocate(Allocator::tempBlockSize()));
    ASSERT_NE(p, nullptr);

    void* grown = alloc.reallocate(p, 0, Allocator::tempBlockSize() * 2u);
    ASSERT_NE(grown, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 2u);

    alloc.deallocate(grown);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, TempBufferReleasesOnDestruction)
{
    Allocator alloc;
    {
        TempBuffer buf{alloc, Allocator::tempBlockSize() + 1u};
        ASSERT_TRUE(buf);
        EXPECT_EQ(buf.size(), Allocator::tempBlockSize() + 1u);
        EXPECT_EQ(alloc.usedBlocks(), 2u);
    }
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, TempBufferReallocatePreservesData)
{
    Allocator alloc;
    TempBuffer buf{alloc, Allocator::tempBlockSize()};
    ASSERT_TRUE(buf);
    std::memset(buf.data(), 0x5A, buf.size());

    void* ptr = buf.data();
    ASSERT_TRUE(buf.reallocate(Allocator::tempBlockSize() * 2u));
    EXPECT_EQ(buf.data(), ptr);
    EXPECT_EQ(buf.size(), Allocator::tempBlockSize() * 2u);
    EXPECT_EQ(static_cast<unsigned char*>(buf.data())[0], 0x5A);
    EXPECT_EQ(alloc.usedBlocks(), 2u);
}

TEST(MemoryAllocator, TempBufferMoveConstructorTransfersOwnership)
{
    Allocator alloc;
    TempBuffer first{alloc, 64};
    void* ptr = first.data();
    ASSERT_NE(ptr, nullptr);

    TempBuffer second{std::move(first)};
    EXPECT_FALSE(first);
    EXPECT_TRUE(second);
    EXPECT_EQ(second.data(), ptr);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
}

TEST(MemoryAllocator, TempBufferMoveAssignmentTransfersOwnership)
{
    Allocator alloc;
    TempBuffer first{alloc, 64};
    TempBuffer second{alloc, 32};

    void* ptr = first.data();
    second    = std::move(first);

    EXPECT_FALSE(first);
    EXPECT_TRUE(second);
    EXPECT_EQ(second.data(), ptr);
    EXPECT_EQ(second.size(), 64u);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
}

TEST(MemoryAllocator, TempBufferReleaseGivesUpOwnership)
{
    Allocator alloc;
    TempBuffer buf{alloc, 32};
    void* ptr = buf.data();
    ASSERT_NE(ptr, nullptr);

    void* released = buf.release();
    EXPECT_EQ(released, ptr);
    EXPECT_FALSE(buf);
    EXPECT_EQ(alloc.usedBlocks(), 1u);

    alloc.deallocate(released);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(MemoryAllocator, DefaultAllocatorIsDefaultHalMemory)
{
    EXPECT_EQ(&lhal::v2::memory::defaultAllocator(), &getLovyan_Hal().Memory);
}

// Lock-property test for the temp pool: with every thread hammering the
// pool at once, no live allocation may be handed out twice, contents must
// survive until free, and every contender must finish (a waiter never
// prevents the lock holder from progressing). The single-core
// fixed-priority inversion this guards on ESP targets cannot be staged
// on a hosted OS, which timeslices spinning threads; there the pool lock
// is a FreeRTOS critical section (see pool.hpp).
TEST(MemoryAllocator, ConcurrentTempAllocationsNeverOverlapAndAllFinish)
{
    Allocator alloc;
    ASSERT_TRUE(alloc.hasTempPool());
    constexpr int kThreads    = 8;
    constexpr int kIterations = 2000;
    std::mutex live_mutex;
    std::unordered_set<void*> live;
    std::atomic<size_t> overlaps{0};
    std::atomic<size_t> corrupted{0};
    std::atomic<size_t> finished{0};

    auto run = [&](int thread_index) {
        const auto pattern = static_cast<uint8_t>(0xA0 + thread_index);
        uint32_t state     = 0x9E3779B9u * static_cast<uint32_t>(thread_index + 1);
        for (int i = 0; i < kIterations; ++i) {
            state          = state * 1664525u + 1013904223u;
            const size_t n = 16 + ((state >> 16) % 496);
            void* ptr      = alloc.allocate(n, usage_t::Temp);
            if (ptr == nullptr) {
                continue;  // pool and fallback may both decline under pressure
            }
            {
                std::lock_guard<std::mutex> guard{live_mutex};
                if (!live.insert(ptr).second) {
                    overlaps.fetch_add(1, std::memory_order_relaxed);
                }
            }
            std::memset(ptr, pattern, n);
            const auto* bytes = static_cast<const uint8_t*>(ptr);
            for (size_t j = 0; j < n; ++j) {
                if (bytes[j] != pattern) {
                    corrupted.fetch_add(1, std::memory_order_relaxed);
                    break;
                }
            }
            {
                std::lock_guard<std::mutex> guard{live_mutex};
                live.erase(ptr);
            }
            alloc.deallocate(ptr);
        }
        finished.fetch_add(1, std::memory_order_relaxed);
    };

    std::vector<std::thread> threads;
    threads.reserve(kThreads);
    for (int t = 0; t < kThreads; ++t) {
        threads.emplace_back(run, t);
    }
    for (auto& th : threads) {
        th.join();
    }
    EXPECT_EQ(finished.load(), static_cast<size_t>(kThreads));
    EXPECT_EQ(overlaps.load(), 0u);
    EXPECT_EQ(corrupted.load(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(AllocatorTest, PersistentDmaBypassesTempPoolAndPassesUsageToFallback)
{
    static usage_t last_usage = usage_t::Temp;
    static size_t calls       = 0u;
    last_usage                = usage_t::Temp;
    calls                     = 0u;

    FallbackOps ops{
        [](size_t size, usage_t usage) -> void* {
            last_usage = usage;
            ++calls;
            return std::malloc(size);
        },
        [](void* p) { std::free(p); },
    };
    Allocator alloc{ops};

    // Even when size fits inside the shared temp pool, PersistentDma must bypass it.
    void* p = alloc.allocate(Allocator::tempBlockSize(), usage_t::PersistentDma);
    ASSERT_NE(p, nullptr);
    EXPECT_FALSE(alloc.isTempPoolAllocation(p));
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    EXPECT_EQ(calls, 1u);
    EXPECT_EQ(last_usage, usage_t::PersistentDma);

    alloc.deallocate(p);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

#if LHAL_DEBUG_MEMORY_TEMP_STATS
TEST(AllocatorTest, DebugTempStatsTrackFallbackAndSearchMissSeparately)
{
    static bool force_fail = false;
    force_fail             = false;

    FallbackOps ops{
        [](size_t size, usage_t) -> void* {
            if (force_fail) {
                return nullptr;
            }
            return std::malloc(size);
        },
        [](void* p) { std::free(p); },
    };
    Allocator alloc{ops};

    // Baseline: in-pool allocation, zero-size, and non-Temp do not increment counters.
    void* p0 = alloc.allocate(Allocator::tempBlockSize(), usage_t::Temp);
    ASSERT_NE(p0, nullptr);
    EXPECT_TRUE(alloc.isTempPoolAllocation(p0));
    EXPECT_EQ(alloc.allocate(0, usage_t::Temp), nullptr);
    void* p_persist = alloc.allocate(Allocator::tempBlockSize(), usage_t::Persistent);
    ASSERT_NE(p_persist, nullptr);
    void* p_dma = alloc.allocate(Allocator::tempBlockSize(), usage_t::PersistentDma);
    ASSERT_NE(p_dma, nullptr);
    EXPECT_EQ(alloc.debugTempFallbackOkCount(), 0u);
    EXPECT_EQ(alloc.debugTempFallbackFailCount(), 0u);
    EXPECT_EQ(alloc.debugTempPoolSearchMissCount(), 0u);
    alloc.deallocate(p_persist);
    alloc.deallocate(p_dma);

    // Oversized Temp request: bypasses pool search (searchMiss unchanged) and hits fallback once.
    void* p_big = alloc.allocate(Allocator::tempPoolSize() + Allocator::tempBlockSize(), usage_t::Temp);
    ASSERT_NE(p_big, nullptr);
    EXPECT_FALSE(alloc.isTempPoolAllocation(p_big));
    EXPECT_EQ(alloc.debugTempPoolSearchMissCount(), 0u);
    EXPECT_EQ(alloc.debugTempFallbackOkCount(), 1u);
    EXPECT_EQ(alloc.debugTempFallbackFailCount(), 0u);
    alloc.deallocate(p_big);

    // Exhaust remaining pool blocks so the next in-range Temp allocation misses search and falls back.
    const size_t remaining = Allocator::tempPoolSize() - Allocator::tempBlockSize();
    void* p_rest           = alloc.allocate(remaining, usage_t::Temp);
    ASSERT_NE(p_rest, nullptr);
    EXPECT_TRUE(alloc.isTempPoolAllocation(p_rest));

    void* p_spill = alloc.allocate(Allocator::tempBlockSize(), usage_t::Temp);
    ASSERT_NE(p_spill, nullptr);
    EXPECT_FALSE(alloc.isTempPoolAllocation(p_spill));
    EXPECT_EQ(alloc.debugTempPoolSearchMissCount(), 1u);
    EXPECT_EQ(alloc.debugTempFallbackOkCount(), 2u);
    EXPECT_EQ(alloc.debugTempFallbackFailCount(), 0u);
    alloc.deallocate(p_spill);

    // Failed fallback increments fail count without incrementing ok count.
    force_fail = true;
    EXPECT_EQ(alloc.allocate(Allocator::tempBlockSize(), usage_t::Temp), nullptr);
    EXPECT_EQ(alloc.debugTempPoolSearchMissCount(), 2u);
    EXPECT_EQ(alloc.debugTempFallbackOkCount(), 2u);
    EXPECT_EQ(alloc.debugTempFallbackFailCount(), 1u);
    force_fail = false;

    // Reallocate moving out of the pool counts fallback exactly once (no double counting).
    void* p_grow = alloc.reallocate(p0, Allocator::tempBlockSize(), Allocator::tempBlockSize() * 2u, usage_t::Temp);
    ASSERT_NE(p_grow, nullptr);
    EXPECT_FALSE(alloc.isTempPoolAllocation(p_grow));
    EXPECT_EQ(alloc.debugTempPoolSearchMissCount(), 3u);
    EXPECT_EQ(alloc.debugTempFallbackOkCount(), 3u);
    EXPECT_EQ(alloc.debugTempFallbackFailCount(), 1u);

    alloc.deallocate(p_grow);
    alloc.deallocate(p_rest);
}
#endif

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
