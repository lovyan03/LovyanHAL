// SPDX-License-Identifier: MIT
//
// data::BlockFIFO: DMA block-pool FIFO with reservation-order streaming,
// N=1 continuous leasing, multi-producer out-of-order commit, uncommitted cut,
// split lease rollback & reverse detach, timeout propagation, and generation overlap.
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include <lhal/v2/hal/data/block_fifo.hpp>
#include <lhal/v2/hal/display/spi_display.hpp>
#include "support/gtest_watchdog.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

namespace {

using lhal::v2::data::BlockFIFO;
using lhal::v2::data::detail::SourceZeroCopy;
using lhal::v2::error::error_t;

constexpr uint32_t kLong = 5000u;

void pauseMs(int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds{ms});
}

uint8_t byteFor(uint32_t gen, uint32_t block_idx, size_t offset)
{
    return static_cast<uint8_t>((gen * 31u + block_idx * 17u + offset * 7u + 5u) & 0xFFu);
}

TEST(BlockFIFO, SingleBlockContinuousN1)
{
    constexpr size_t kBlock = 64u;
    constexpr size_t kTotal = kBlock * 10u;
    BlockFIFO fifo{1u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());

    std::thread producer{[&] {
        for (;;) {
            auto r = fifo.borrow();
            ASSERT_TRUE(r.has_value());
            if (!*r) break;
            for (size_t i = 0; i < r->size(); ++i) {
                r->data()[i] = byteFor(1u, r->index(), i);
            }
            ASSERT_TRUE(r->commit().has_value());
        }
    }};

    auto& reader = fifo.reader();
    ASSERT_TRUE(reader.prepareStream(kTotal).has_value());
    size_t got = 0u;
    for (uint32_t b = 0u; b < 10u; ++b) {
        auto lease = SourceZeroCopy::acquireDmaLease(reader, kBlock);
        ASSERT_NE(lease.ptr, nullptr);
        ASSERT_EQ(lease.len, kBlock);
        for (size_t i = 0; i < lease.len; ++i) {
            EXPECT_EQ(lease.ptr[i], byteFor(1u, b, i));
        }
        // While 1 lease is in flight on N=1, another acquire must return empty immediately (no deadlock).
        auto second = SourceZeroCopy::acquireDmaLease(reader, kBlock);
        EXPECT_EQ(second.ptr, nullptr);
        EXPECT_EQ(second.len, 0u);

        SourceZeroCopy::releaseDmaLease(reader, lease, true);
        got += lease.len;
    }
    EXPECT_EQ(got, kTotal);
    EXPECT_TRUE(reader.eof());
    reader.finishStream();
    producer.join();
}

TEST(BlockFIFO, MultiProducerOutOfOrderCommitMaintainsBorrowOrder)
{
    constexpr size_t kBlock = 128u;
    constexpr size_t kCount = 24u;
    constexpr size_t kTotal = kBlock * kCount;
    BlockFIFO fifo{4u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());

    auto worker = [&](int delay_even_ms) {
        for (;;) {
            auto r = fifo.borrow();
            ASSERT_TRUE(r.has_value());
            if (!*r) break;
            if ((r->index() % 2u) == 0u && delay_even_ms > 0) {
                pauseMs(delay_even_ms);
            }
            for (size_t i = 0; i < r->size(); ++i) {
                r->data()[i] = byteFor(1u, r->index(), i);
            }
            ASSERT_TRUE(r->commit().has_value());
        }
    };

    std::thread t0{worker, 4};
    std::thread t1{worker, 0};

    auto& reader = fifo.reader();
    ASSERT_TRUE(reader.prepareStream(kTotal).has_value());
    for (uint32_t expected = 0u; expected < kCount; ++expected) {
        auto lease = SourceZeroCopy::acquireDmaLease(reader, kBlock);
        ASSERT_NE(lease.ptr, nullptr);
        ASSERT_EQ(lease.len, kBlock);
        for (size_t i = 0; i < lease.len; ++i) {
            ASSERT_EQ(lease.ptr[i], byteFor(1u, expected, i));
        }
        SourceZeroCopy::releaseDmaLease(reader, lease, true);
    }
    EXPECT_TRUE(reader.eof());
    reader.finishStream();
    t0.join();
    t1.join();
}

TEST(BlockFIFO, UncommittedSlotCutsStreamAndWakesConsumer)
{
    constexpr size_t kBlock = 64u;
    constexpr size_t kTotal = kBlock * 3u;
    BlockFIFO fifo{3u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());

    auto s0 = fifo.borrow();
    auto s1 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && *s0);
    ASSERT_TRUE(s1.has_value() && *s1);
    ASSERT_TRUE(s1->commit().has_value());

    // Drop s0 without commit() -> cuts stream; s1 must not slide into s0's position.
    {
        auto dropped = std::move(*s0);
    }

    auto& reader = fifo.reader();
    auto lease   = SourceZeroCopy::acquireDmaLease(reader, kBlock);
    EXPECT_EQ(lease.ptr, nullptr);
    auto p = reader.peek(kBlock);
    ASSERT_FALSE(p.has_value());
    EXPECT_EQ(p.error(), error_t::BUFFER_UNDERFLOW);

    auto s2 = fifo.borrow();
    ASSERT_FALSE(s2.has_value());
    EXPECT_EQ(s2.error(), error_t::CLOSED);

    ASSERT_TRUE(fifo.reset().has_value());
}

TEST(BlockFIFO, SplitLeaseRollbackAndReverseDetachThenReset)
{
    constexpr size_t kBlock = 128u;
    BlockFIFO fifo{2u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(kBlock).has_value());

    auto s = fifo.borrow();
    ASSERT_TRUE(s.has_value() && *s);
    std::memset(s->data(), 0x5Au, s->size());
    ASSERT_TRUE(s->commit().has_value());

    auto& reader = fifo.reader();
    auto l0      = SourceZeroCopy::acquireDmaLease(reader, 64u);
    auto l1      = SourceZeroCopy::acquireDmaLease(reader, 64u);
    ASSERT_NE(l0.ptr, nullptr);
    ASSERT_EQ(l0.len, 64u);
    ASSERT_NE(l1.ptr, nullptr);
    ASSERT_EQ(l1.len, 64u);
    EXPECT_EQ(l1.ptr, l0.ptr + 64u);

    // Roll back newest lease l1, then re-acquire it.
    SourceZeroCopy::releaseDmaLease(reader, l1, false);
    auto l1_again = SourceZeroCopy::acquireDmaLease(reader, 64u);
    ASSERT_EQ(l1_again.ptr, l0.ptr + 64u);
    ASSERT_EQ(l1_again.len, 64u);

    // Reverse detach (newest first): first detach transfers block ownership, second returns empty.
    auto d1 = SourceZeroCopy::detachDmaLease(reader, l1_again);
    EXPECT_NE(d1.base, nullptr);
    auto d0 = SourceZeroCopy::detachDmaLease(reader, l0);
    EXPECT_EQ(d0.base, nullptr);

    // Derived contract: after detach, peek returns INVALID_STATE.
    auto p = reader.peek(64u);
    ASSERT_FALSE(p.has_value());
    EXPECT_EQ(p.error(), error_t::INVALID_STATE);

    // Reclaim detached storage and reset FIFO (reallocates lost block).
    d1.reclaim();
    ASSERT_TRUE(fifo.reset().has_value());
    ASSERT_TRUE(fifo.beginStream(64u).has_value());
    auto s_next = fifo.borrow();
    ASSERT_TRUE(s_next.has_value() && *s_next);
    EXPECT_EQ(s_next->size(), 64u);
    ASSERT_TRUE(s_next->commit().has_value());
}

TEST(BlockFIFO, TimeoutPropagatesWithoutDoubleWait)
{
    BlockFIFO fifo{2u, 64u, 30u};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(64u).has_value());

    auto& reader = fifo.reader();
    auto lease   = SourceZeroCopy::acquireDmaLease(reader, 64u);
    EXPECT_EQ(lease.ptr, nullptr);

    // Immediate peek after timed-out acquireDmaLease must report TIMEOUT_ERROR without waiting again.
    const auto t0 = std::chrono::steady_clock::now();
    auto p        = reader.peek(64u);
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_FALSE(p.has_value());
    EXPECT_EQ(p.error(), error_t::TIMEOUT_ERROR);
    EXPECT_LT(ms, 20);
}

TEST(BlockFIFO, OverlappingGenerationsAndUnalignedTailPeek)
{
    constexpr size_t kBlock = 64u;
    constexpr size_t kTotal = 64u + 3u;  // 2 blocks: 64 B + 3 B tail (covers <=4 B direct peek path)
    BlockFIFO fifo{4u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());

    // Frame 1 borrowed & committed, then Frame 2 started BEFORE Frame 1 is consumed.
    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());
    for (int i = 0; i < 2; ++i) {
        auto s = fifo.borrow();
        ASSERT_TRUE(s.has_value() && *s);
        for (size_t k = 0; k < s->size(); ++k) s->data()[k] = byteFor(1u, s->index(), k);
        ASSERT_TRUE(s->commit().has_value());
    }
    auto end1 = fifo.borrow();
    ASSERT_TRUE(end1.has_value() && !*end1);

    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());
    for (int i = 0; i < 2; ++i) {
        auto s = fifo.borrow();
        ASSERT_TRUE(s.has_value() && *s);
        for (size_t k = 0; k < s->size(); ++k) s->data()[k] = byteFor(2u, s->index(), k);
        ASSERT_TRUE(s->commit().has_value());
    }

    auto& reader = fifo.reader();
    for (uint32_t gen = 1u; gen <= 2u; ++gen) {
        ASSERT_TRUE(reader.prepareStream(kTotal).has_value());
        auto l0 = SourceZeroCopy::acquireDmaLease(reader, kBlock);
        ASSERT_EQ(l0.len, 64u);
        for (size_t k = 0; k < 64u; ++k) EXPECT_EQ(l0.ptr[k], byteFor(gen, 0u, k));
        SourceZeroCopy::releaseDmaLease(reader, l0, true);

        // Consume 3-byte unaligned tail via direct peek/advance.
        auto tail = reader.peek(4u);
        ASSERT_TRUE(tail.has_value());
        ASSERT_EQ(tail->size, 3u);
        for (size_t k = 0; k < 3u; ++k) EXPECT_EQ(tail->data[k], byteFor(gen, 1u, k));
        ASSERT_TRUE(reader.advance(3u).has_value());
        EXPECT_TRUE(reader.eof());
        reader.finishStream();
    }
}

TEST(BlockFIFO, AbortCutsOverlappingNextGenerationAndResetRecovers)
{
    BlockFIFO fifo{4u, 64u, kLong};
    ASSERT_TRUE(fifo.valid());

    ASSERT_TRUE(fifo.beginStream(64u).has_value());
    auto f1 = fifo.borrow();
    ASSERT_TRUE(f1.has_value() && *f1);
    ASSERT_TRUE(f1->commit().has_value());

    ASSERT_TRUE(fifo.beginStream(64u).has_value());
    auto f2 = fifo.borrow();
    ASSERT_TRUE(f2.has_value() && *f2);

    fifo.abort();
    // Next-gen Writing slot commit returns CLOSED and returns its block.
    auto cr = f2->commit();
    ASSERT_FALSE(cr.has_value());
    EXPECT_EQ(cr.error(), error_t::CLOSED);

    ASSERT_TRUE(fifo.reset().has_value());
    ASSERT_TRUE(fifo.beginStream(64u).has_value());
}

TEST(BlockFIFO, InvalidBlockCountAboveMaxDestroysSafely)
{
    BlockFIFO fifo{BlockFIFO::kMaxBlocks + 1u, 64u, 0u};
    EXPECT_FALSE(fifo.valid());
    EXPECT_EQ(fifo.blockCount(), 0u);
    auto r = fifo.beginStream(64u);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error_t::INVALID_ARGUMENT);
    // Destructor must not read past _blocks[kMaxBlocks].
}

TEST(BlockFIFO, BeginStreamZeroRejected)
{
    BlockFIFO fifo{2u, 64u, kLong};
    ASSERT_TRUE(fifo.valid());
    auto r = fifo.beginStream(0u);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error_t::INVALID_ARGUMENT);
}

TEST(BlockFIFO, MultiProducerFourTasksAllWakeOnEndAndAbort)
{
    // Part 1: 1 block, 4 producers wake cleanly on stream end without hitting timeout.
    {
        BlockFIFO fifo{1u, 64u, 2000u};
        ASSERT_TRUE(fifo.valid());
        ASSERT_TRUE(fifo.beginStream(64u * 4u).has_value());

        std::atomic<int> committed{0};
        auto t0 = std::chrono::steady_clock::now();
        std::vector<std::thread> workers;
        for (int w = 0; w < 4; ++w) {
            workers.emplace_back([&] {
                for (;;) {
                    auto s = fifo.borrow();
                    if (!s.has_value() || !*s) break;
                    s->data()[0] = static_cast<uint8_t>(s->index());
                    if (s->commit().has_value()) {
                        committed.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            });
        }

        auto& reader = fifo.reader();
        ASSERT_TRUE(reader.prepareStream(64u * 4u).has_value());
        for (int i = 0; i < 4; ++i) {
            auto l = SourceZeroCopy::acquireDmaLease(reader, 64u);
            ASSERT_EQ(l.len, 64u);
            EXPECT_EQ(l.ptr[0], static_cast<uint8_t>(i));
            SourceZeroCopy::releaseDmaLease(reader, l, true);
        }
        reader.finishStream();
        for (auto& th : workers) th.join();
        const auto elapsed =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        EXPECT_EQ(committed.load(), 4);
        EXPECT_LT(elapsed, 1000);
    }

    // Part 2: 1 block held, 4 producers simultaneously blocked in borrow(), then abort() wakes all with CLOSED.
    {
        BlockFIFO fifo{1u, 64u, 2000u};
        ASSERT_TRUE(fifo.valid());
        ASSERT_TRUE(fifo.beginStream(64u * 6u).has_value());
        auto held = fifo.borrow();
        ASSERT_TRUE(held.has_value() && *held);
        ASSERT_TRUE(held->commit().has_value());

        std::atomic<int> entered{0};
        std::atomic<int> closed_count{0};
        auto t0 = std::chrono::steady_clock::now();
        std::vector<std::thread> workers;
        for (int w = 0; w < 4; ++w) {
            workers.emplace_back([&] {
                entered.fetch_add(1, std::memory_order_release);
                auto s = fifo.borrow();
                if (!s.has_value() && s.error() == error_t::CLOSED) {
                    closed_count.fetch_add(1, std::memory_order_relaxed);
                }
            });
        }
        while (entered.load(std::memory_order_acquire) < 4) {
            pauseMs(1);
        }
        pauseMs(20);
        fifo.abort();
        for (auto& th : workers) th.join();
        const auto elapsed =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        EXPECT_EQ(closed_count.load(), 4);
        EXPECT_LT(elapsed, 1000);
    }
}

TEST(BlockFIFO, ResetGuardsActiveTransferWaiterAndNonClosedState)
{
    BlockFIFO fifo{1u, 64u, 2000u};
    ASSERT_TRUE(fifo.valid());

    // Non-closed healthy FIFO must reject reset() with INVALID_STATE.
    auto r_open = fifo.reset();
    ASSERT_FALSE(r_open.has_value());
    EXPECT_EQ(r_open.error(), error_t::INVALID_STATE);

    ASSERT_TRUE(fifo.beginStream(64u * 2u).has_value());

    auto& reader = fifo.reader();
    ASSERT_TRUE(reader.prepareStream(64u * 2u).has_value());
    // Transfer active with 0 active leases and 0 WriteSlots -> reset must refuse with BUSY.
    auto r_busy = fifo.reset();
    ASSERT_FALSE(r_busy.has_value());
    EXPECT_EQ(r_busy.error(), error_t::BUSY);
    reader.finishStream();

    // Producer blocked in borrow() -> reset must refuse with BUSY.
    auto s0 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && *s0);
    ASSERT_TRUE(s0->commit().has_value());
    std::atomic<bool> waiter_entered{false};
    std::atomic<bool> waiter_closed{false};
    std::thread waiter{[&] {
        waiter_entered.store(true, std::memory_order_release);
        auto s1 = fifo.borrow();
        if (!s1.has_value() && s1.error() == error_t::CLOSED) {
            waiter_closed.store(true, std::memory_order_release);
        }
    }};
    while (!waiter_entered.load(std::memory_order_acquire)) {
        pauseMs(1);
    }
    pauseMs(20);
    auto r_wait = fifo.reset();
    fifo.abort();
    waiter.join();

    ASSERT_FALSE(r_wait.has_value());
    EXPECT_EQ(r_wait.error(), error_t::BUSY);
    EXPECT_TRUE(waiter_closed.load());
    ASSERT_TRUE(fifo.reset().has_value());
}

TEST(BlockFIFO, WrapAroundOver65Blocks)
{
    constexpr size_t kBlock = 64u;
    constexpr size_t kCount = 65u;
    constexpr size_t kTotal = kBlock * kCount;
    BlockFIFO fifo{3u, kBlock, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(kTotal).has_value());

    std::thread prod{[&] {
        for (;;) {
            auto s = fifo.borrow();
            ASSERT_TRUE(s.has_value());
            if (!*s) break;
            for (size_t i = 0; i < s->size(); ++i) s->data()[i] = byteFor(1u, s->index(), i);
            ASSERT_TRUE(s->commit().has_value());
        }
    }};

    auto& reader = fifo.reader();
    ASSERT_TRUE(reader.prepareStream(kTotal).has_value());
    for (uint32_t idx = 0u; idx < kCount; ++idx) {
        auto l = SourceZeroCopy::acquireDmaLease(reader, kBlock);
        ASSERT_EQ(l.len, kBlock);
        for (size_t i = 0; i < kBlock; ++i) ASSERT_EQ(l.ptr[i], byteFor(1u, idx, i));
        SourceZeroCopy::releaseDmaLease(reader, l, true);
    }
    EXPECT_TRUE(reader.eof());
    reader.finishStream();
    prod.join();
}

TEST(BlockFIFO, AdvanceWithoutPriorPeekAndAcrossBlocks)
{
    BlockFIFO fifo{2u, 4u, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(8u).has_value());

    auto s0 = fifo.borrow();
    auto s1 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && s1.has_value());
    for (size_t i = 0; i < 4u; ++i) {
        s0->data()[i] = static_cast<uint8_t>(i);
        s1->data()[i] = static_cast<uint8_t>(4u + i);
    }
    ASSERT_TRUE(s0->commit().has_value());
    ASSERT_TRUE(s1->commit().has_value());

    auto& reader = fifo.reader();
    // Advance 5 bytes across 2 blocks without calling peek() first.
    ASSERT_TRUE(reader.advance(5u).has_value());
    auto p = reader.peek(8u);
    ASSERT_TRUE(p.has_value());
    ASSERT_EQ(p->size, 3u);
    EXPECT_EQ(p->data[0], 5u);
    EXPECT_EQ(p->data[2], 7u);
    ASSERT_TRUE(reader.advance(3u).has_value());
    EXPECT_TRUE(reader.eof());
}

TEST(BlockFIFO, EofDoesNotAutoPopNextGeneration)
{
    BlockFIFO fifo{2u, 64u, 0u};
    ASSERT_TRUE(fifo.valid());

    ASSERT_TRUE(fifo.beginStream(4u).has_value());
    auto s1 = fifo.borrow();
    ASSERT_TRUE(s1.has_value() && *s1);
    std::memset(s1->data(), 0x11, 4u);
    ASSERT_TRUE(s1->commit().has_value());

    ASSERT_TRUE(fifo.beginStream(4u).has_value());
    auto s2 = fifo.borrow();
    ASSERT_TRUE(s2.has_value() && *s2);
    std::memset(s2->data(), 0x22, 4u);
    ASSERT_TRUE(s2->commit().has_value());

    auto& reader = fifo.reader();
    ASSERT_TRUE(reader.prepareStream(4u).has_value());
    ASSERT_TRUE(reader.advance(4u).has_value());
    EXPECT_TRUE(reader.eof());
    reader.finishStream();

    // Without prepareStream(), peek() must remain at EOF (empty span) and not leak gen 2.
    auto p = reader.peek(4u);
    ASSERT_TRUE(p.has_value());
    EXPECT_TRUE(p->empty());
    EXPECT_TRUE(reader.eof());

    ASSERT_TRUE(reader.prepareStream(4u).has_value());
    auto p2 = reader.peek(4u);
    ASSERT_TRUE(p2.has_value());
    ASSERT_EQ(p2->size, 4u);
    EXPECT_EQ(p2->data[0], 0x22);
    ASSERT_TRUE(reader.advance(4u).has_value());
    reader.finishStream();
}

TEST(BlockFIFO, NewDetachThenOldReleaseMixRecoversOnReset)
{
    BlockFIFO fifo{2u, 64u, kLong};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(128u).has_value());

    auto s0 = fifo.borrow();
    auto s1 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && s1.has_value());
    ASSERT_TRUE(s0->commit().has_value());
    ASSERT_TRUE(s1->commit().has_value());

    auto& reader = fifo.reader();
    auto l0      = SourceZeroCopy::acquireDmaLease(reader, 64u);
    auto l1      = SourceZeroCopy::acquireDmaLease(reader, 64u);
    ASSERT_NE(l0.ptr, nullptr);
    ASSERT_NE(l1.ptr, nullptr);

    // Mirrors spi.inl: detach newer l1 first, then release completed older l0.
    auto d1 = SourceZeroCopy::detachDmaLease(reader, l1);
    EXPECT_NE(d1.base, nullptr);
    SourceZeroCopy::releaseDmaLease(reader, l0, true);
    d1.reclaim();

    ASSERT_TRUE(fifo.reset().has_value());
}

TEST(BlockFIFO, LeaseWaitErrorClearedOnSubsequentAcquireSuccess)
{
    BlockFIFO fifo{2u, 64u, 20u};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(64u).has_value());

    auto& reader = fifo.reader();
    // First acquire times out and records _lease_wait_err.
    auto l0 = SourceZeroCopy::acquireDmaLease(reader, 64u);
    EXPECT_EQ(l0.ptr, nullptr);

    // Producer commits before any peek() is called; next acquire succeeds and clears stale error.
    auto s = fifo.borrow();
    ASSERT_TRUE(s.has_value() && *s);
    std::memset(s->data(), 0x33u, s->size());
    ASSERT_TRUE(s->commit().has_value());

    auto l1 = SourceZeroCopy::acquireDmaLease(reader, 32u);
    ASSERT_NE(l1.ptr, nullptr);
    ASSERT_EQ(l1.len, 32u);
    SourceZeroCopy::releaseDmaLease(reader, l1, true);

    // Subsequent peek() sees remaining data instead of stale TIMEOUT_ERROR.
    auto p = reader.peek(32u);
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(p->size, 32u);
    EXPECT_EQ(p->data[0], 0x33u);
}

TEST(BlockFIFO, AdvanceErrorKeepsCursorAndClosedPrecedesActiveLease)
{
    BlockFIFO fifo{2u, 4u, 0u};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(8u).has_value());

    auto s0 = fifo.borrow();
    auto s1 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && s1.has_value());
    for (size_t i = 0; i < 4u; ++i) s0->data()[i] = static_cast<uint8_t>(0x10u + i);
    ASSERT_TRUE(s0->commit().has_value());
    // s1 is still Writing: advance(5) must fail without consuming s0.
    auto& reader = fifo.reader();
    auto adv     = reader.advance(5u);
    ASSERT_FALSE(adv.has_value());
    EXPECT_EQ(adv.error(), error_t::INVALID_ARGUMENT);
    auto p = reader.peek(4u);
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(p->size, 4u);
    EXPECT_EQ(p->data[0], 0x10u);

    // Lease + abort: advance() must report CLOSED (matching peek() precedence).
    auto l = SourceZeroCopy::acquireDmaLease(reader, 4u);
    ASSERT_EQ(l.len, 4u);
    fifo.abort();
    auto adv_closed = reader.advance(1u);
    ASSERT_FALSE(adv_closed.has_value());
    EXPECT_EQ(adv_closed.error(), error_t::CLOSED);
    SourceZeroCopy::releaseDmaLease(reader, l, false);
    (void)s1->commit();
}

TEST(BlockFIFO, ClosedDisplayWriteRectAbortsNonEmptyReader)
{
    BlockFIFO fifo{1u, 64u, 0u};
    ASSERT_TRUE(fifo.valid());
    ASSERT_TRUE(fifo.beginStream(64u).has_value());

    lhal::v2::display::PortableSpiDisplay disp{};
    const auto st = disp.writeRect(0u, 0u, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be(), fifo.reader());
    EXPECT_EQ(st, LHAL_IF_V2_CLOSED);

    // Reader must be aborted so producers immediately observe CLOSED.
    auto s = fifo.borrow();
    ASSERT_FALSE(s.has_value());
    EXPECT_EQ(s.error(), error_t::CLOSED);
}

TEST(BlockFIFO, UsesPersistentDmaAndDoesNotConsumeTempPool)
{
    lhal::v2::memory::Allocator alloc{};
    ASSERT_EQ(alloc.usedBlocks(), 0u);

    // Block size fits well inside temp_pool (256 B x 32 = 8 KiB), yet must not touch temp_pool.
    BlockFIFO fifo{4u, 512u, 0u, alloc};
    ASSERT_TRUE(fifo.valid());
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
