// SPDX-License-Identifier: MIT
// Native gtest for BlockSource (data/block.hpp).

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL_remote.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace {

namespace data  = lhal::v2::data;
namespace mem   = lhal::v2::memory;
namespace frame = lhal::v2::frame;

// ============================================================================
// Basic BlockSource
// ============================================================================

TEST(BlockSource, EmptyIsEof)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};
    EXPECT_TRUE(bs.eof());
    EXPECT_EQ(bs.blockCount(), 0u);
    EXPECT_EQ(bs.totalBuffered(), 0u);

    auto peeked = bs.peek(256);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked.value().size, 0u);
}

TEST(BlockSource, DefaultConstructorUsesDefaultAllocator)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    const size_t before   = alloc.usedBlocks();
    data::BlockSource blocks;
    auto* block = static_cast<uint8_t*>(alloc.allocate(16, mem::usage_t::Temp));
    ASSERT_NE(block, nullptr);
    ASSERT_TRUE(blocks.addBlock(block, 1));
    blocks.releaseAll();
    EXPECT_EQ(alloc.usedBlocks(), before);
}

TEST(BlockSource, SingleBlockPeekAdvance)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    auto* block = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    ASSERT_NE(block, nullptr);
    block[0] = 0xAA;
    block[1] = 0xBB;
    block[2] = 0xCC;

    ASSERT_TRUE(bs.addBlock(block, 3));
    EXPECT_EQ(bs.blockCount(), 1u);
    EXPECT_EQ(bs.totalBuffered(), 3u);
    EXPECT_FALSE(bs.eof());

    auto peeked = bs.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, 3u);
    EXPECT_EQ(peeked.value().data[0], 0xAA);
    EXPECT_EQ(peeked.value().data[1], 0xBB);
    EXPECT_EQ(peeked.value().data[2], 0xCC);

    ASSERT_TRUE(bs.advance(2).has_value());
    EXPECT_EQ(bs.totalBuffered(), 1u);

    peeked = bs.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, 1u);
    EXPECT_EQ(peeked.value().data[0], 0xCC);

    ASSERT_TRUE(bs.advance(1).has_value());
    EXPECT_TRUE(bs.eof());
    EXPECT_EQ(bs.blockCount(), 0u);
}

TEST(BlockSource, MultipleBlocksConsumedInOrder)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    auto* b0 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    auto* b1 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    ASSERT_NE(b0, nullptr);
    ASSERT_NE(b1, nullptr);

    b0[0] = 0x10;
    b0[1] = 0x11;
    b1[0] = 0x20;
    b1[1] = 0x21;
    b1[2] = 0x22;

    ASSERT_TRUE(bs.addBlock(b0, 2));
    ASSERT_TRUE(bs.addBlock(b1, 3));
    EXPECT_EQ(bs.blockCount(), 2u);
    EXPECT_EQ(bs.totalBuffered(), 5u);

    auto peeked = bs.peek(256);
    ASSERT_EQ(peeked.value().size, 2u);
    EXPECT_EQ(peeked.value().data[0], 0x10);

    ASSERT_TRUE(bs.advance(2).has_value());
    EXPECT_EQ(bs.blockCount(), 1u);

    peeked = bs.peek(256);
    ASSERT_EQ(peeked.value().size, 3u);
    EXPECT_EQ(peeked.value().data[0], 0x20);

    ASSERT_TRUE(bs.advance(3).has_value());
    EXPECT_TRUE(bs.eof());
    EXPECT_EQ(bs.blockCount(), 0u);
}

TEST(BlockSource, AdvanceAcrossBlockBoundary)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    auto* b0 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    auto* b1 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    b0[0]    = 0xA0;
    b0[1]    = 0xA1;
    b1[0]    = 0xB0;
    b1[1]    = 0xB1;

    ASSERT_TRUE(bs.addBlock(b0, 2));
    ASSERT_TRUE(bs.addBlock(b1, 2));

    ASSERT_TRUE(bs.advance(3).has_value());
    EXPECT_EQ(bs.blockCount(), 1u);
    EXPECT_EQ(bs.totalBuffered(), 1u);

    auto peeked = bs.peek(256);
    ASSERT_EQ(peeked.value().size, 1u);
    EXPECT_EQ(peeked.value().data[0], 0xB1);
}

TEST(BlockSource, PeekClampsToMaxLen)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    auto* b = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    std::memset(b, 0xFF, 100);
    ASSERT_TRUE(bs.addBlock(b, 100));

    auto peeked = bs.peek(10);
    ASSERT_EQ(peeked.value().size, 10u);
}

TEST(BlockSource, ReleaseAllFreesBlocks)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    const size_t before   = alloc.usedBlocks();

    data::BlockSource bs{alloc};
    auto* b0 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    auto* b1 = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    ASSERT_TRUE(bs.addBlock(b0, 10));
    ASSERT_TRUE(bs.addBlock(b1, 10));
    EXPECT_GT(alloc.usedBlocks(), before);

    bs.releaseAll();
    EXPECT_EQ(bs.blockCount(), 0u);
    EXPECT_TRUE(bs.eof());
    EXPECT_EQ(alloc.usedBlocks(), before);
}

TEST(BlockSource, DestructorFreesBlocks)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    const size_t before   = alloc.usedBlocks();

    {
        data::BlockSource bs{alloc};
        auto* b = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
        ASSERT_TRUE(bs.addBlock(b, 50));
    }

    EXPECT_EQ(alloc.usedBlocks(), before);
}

TEST(BlockSource, AddBlockRejectsOverflow)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) {
        auto* b = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
        ASSERT_TRUE(bs.addBlock(b, 1)) << "block " << i;
    }
    uint8_t dummy = 0;
    EXPECT_FALSE(bs.addBlock(&dummy, 1));

    bs.releaseAll();
}

TEST(BlockSource, AddBlockRejectsValidLenAboveUint16Max)
{
    mem::Allocator& alloc = mem::defaultAllocator();
    data::BlockSource bs{alloc};

    auto* b = static_cast<uint8_t*>(alloc.allocate(16, mem::usage_t::Temp));
    ASSERT_NE(b, nullptr);

    EXPECT_FALSE(bs.addBlock(b, static_cast<size_t>(UINT16_MAX) + 1u));
    EXPECT_EQ(bs.blockCount(), 0u);

    EXPECT_TRUE(bs.addBlock(b, UINT16_MAX));
    EXPECT_EQ(bs.blockCount(), 1u);
    EXPECT_EQ(bs.totalBuffered(), static_cast<size_t>(UINT16_MAX));

    bs.releaseAll();
}

// ============================================================================
// BlockSource + buildDataFrame roundtrip
// ============================================================================

TEST(BlockSource, BuildDataFrameRoundtrip)
{
    mem::Allocator& alloc = mem::defaultAllocator();

    const uint8_t raw_data[] = {0x11, 0x22, 0x33, 0x44, 0x55};
    data::MemorySource src{raw_data, sizeof(raw_data)};

    auto* block = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
    ASSERT_NE(block, nullptr);

    auto frame_size = frame::buildDataFrame(block, 7, src);
    ASSERT_TRUE(frame_size.has_value());
    ASSERT_GT(frame_size.value(), 0u);
    EXPECT_TRUE(src.eof());

    data::BlockSource bs{alloc};
    ASSERT_TRUE(bs.addBlock(block, frame_size.value()));

    auto peeked = bs.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, frame_size.value());

    frame::View view;
    auto result = frame::decode(peeked.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, 7);
    ASSERT_EQ(view.payload.size, sizeof(raw_data));
    EXPECT_EQ(std::memcmp(view.payload.data, raw_data, sizeof(raw_data)), 0);
}

TEST(BlockSource, MultiFrameRoundtrip)
{
    mem::Allocator& alloc = mem::defaultAllocator();

    std::array<uint8_t, 600> big{};
    for (size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource src{big.data(), big.size()};

    data::BlockSource bs{alloc};

    size_t total_payload = 0;
    while (!src.eof()) {
        auto* block = static_cast<uint8_t*>(alloc.allocate(256, mem::usage_t::Temp));
        ASSERT_NE(block, nullptr);
        auto frame_size = frame::buildDataFrame(block, 1, src);
        ASSERT_TRUE(frame_size.has_value());
        if (frame_size.value() == 0) {
            alloc.deallocate(block);
            break;
        }
        ASSERT_TRUE(bs.addBlock(block, frame_size.value()));
        total_payload += frame_size.value() - frame::kHeaderSize;
    }

    EXPECT_EQ(total_payload, big.size());
    EXPECT_EQ(bs.blockCount(), 3u);  // 252 + 252 + 96

    size_t verified = 0;
    while (!bs.eof()) {
        auto peeked = bs.peek(256);
        ASSERT_TRUE(peeked.has_value());
        if (peeked.value().size == 0) {
            break;
        }

        frame::View view;
        auto result = frame::decode(peeked.value(), view);
        ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
        EXPECT_EQ(view.b3, 1);

        for (size_t i = 0; i < view.payload.size; ++i) {
            EXPECT_EQ(view.payload.data[i], static_cast<uint8_t>((verified + i) & 0xFF))
                << "at byte " << (verified + i);
        }
        verified += view.payload.size;

        ASSERT_TRUE(bs.advance(result.consumed).has_value());
    }

    EXPECT_EQ(verified, big.size());
    EXPECT_EQ(bs.blockCount(), 0u);
}

class BlockRunPack : public ::testing::Test {
protected:
    void SetUp() override
    {
        auto* source = decoder.createBlockStream(0);
        ASSERT_NE(source, nullptr);
        blocks = static_cast<data::BlockSource*>(source);
    }

    bool push(const uint8_t* bytes, size_t len)
    {
        uint8_t wire[frame::kMaxFrameSize];
        auto encoded = frame::encodeData({wire, sizeof(wire)}, 0, {bytes, len});
        if (!encoded.has_value()) {
            return false;
        }
        data::MemorySource input{wire, encoded.value()};
        auto pumped = decoder.pump(input);
        return pumped.has_value() && pumped.value() == 1u;
    }

    mem::Allocator alloc;
    data::MuxFrameDecoder decoder{alloc};
    data::BlockSource* blocks = nullptr;
};

TEST_F(BlockRunPack, GrowsTheRunOneBlockAtATimeUpToTheLimit)
{
    uint8_t payload[200];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = static_cast<uint8_t>(i);
    }
    const size_t block_size = mem::Allocator::tempBlockSize();
    const size_t before     = alloc.usedBlocks();
    // A new run takes one block, so a single payload does not hold pool
    // blocks that the credit grant counted for other streams.
    ASSERT_TRUE(push(payload, sizeof(payload)));
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(alloc.usedBlocks(), before + 1u);
    for (int i = 1; i < 6; ++i) {
        payload[0] = static_cast<uint8_t>(i);
        ASSERT_TRUE(push(payload, sizeof(payload))) << "i=" << i;
        EXPECT_EQ(alloc.usedBlocks(),
                  before + (sizeof(payload) * static_cast<size_t>(i + 1) + block_size - 1) / block_size)
            << "i=" << i;
    }
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(alloc.usedBlocks(), before + data::BlockSource::kMaxRunBlocks);
    EXPECT_EQ(blocks->totalBuffered(), sizeof(payload) * 6u);

    // Past kMaxRunBytes the next payload starts a new one-block run.
    payload[0] = 6;
    ASSERT_TRUE(push(payload, sizeof(payload)));
    EXPECT_EQ(blocks->blockCount(), 2u);
    EXPECT_EQ(alloc.usedBlocks(), before + data::BlockSource::kMaxRunBlocks + 1u);

    for (int i = 0; i < 7; ++i) {
        auto peeked = blocks->peek(sizeof(payload));
        ASSERT_TRUE(peeked.has_value());
        ASSERT_EQ(peeked->size, sizeof(payload)) << "i=" << i;
        EXPECT_EQ(peeked->data[0], static_cast<uint8_t>(i));
        EXPECT_EQ(peeked->data[1], 1u);
        ASSERT_TRUE(blocks->advance(peeked->size).has_value());
    }
    EXPECT_EQ(alloc.usedBlocks(), before);
}

TEST_F(BlockRunPack, LeasedRunTakesNoAppendsAndReleaseKeepsTheOrder)
{
    const uint8_t first[]  = {0x10, 0x11, 0x12, 0x13};
    const uint8_t second[] = {0x20, 0x21};
    ASSERT_TRUE(push(first, sizeof(first)));
    const size_t used_after_first = alloc.usedBlocks();
    auto lease                    = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 1280);
    ASSERT_EQ(lease.len, sizeof(first));
    ASSERT_NE(lease.ptr, nullptr);
    EXPECT_TRUE(data::detail::SourceReadiness::awaitsRefill(*blocks));
    EXPECT_FALSE(blocks->eof());

    // A write next to the lent bytes could share a cache line that DMA is
    // reading, so the payload starts a new run.
    ASSERT_TRUE(push(second, sizeof(second)));
    EXPECT_EQ(blocks->blockCount(), 2u);
    EXPECT_EQ(alloc.usedBlocks(), used_after_first + 1u);
    EXPECT_EQ(blocks->totalBuffered(), sizeof(second));
    EXPECT_EQ(::memcmp(lease.ptr, first, sizeof(first)), 0);

    // Returned unused, the lent bytes are read first again.
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, false);
    EXPECT_FALSE(data::detail::SourceReadiness::awaitsRefill(*blocks));
    auto peeked = blocks->peek(16);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    ASSERT_EQ(peeked->size, sizeof(first));
    EXPECT_EQ(lease.ptr, peeked->data);
    EXPECT_EQ(::memcmp(peeked->data, first, sizeof(first)), 0);
    ASSERT_TRUE(blocks->advance(sizeof(first)).has_value());
    peeked = blocks->peek(16);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    ASSERT_EQ(peeked->size, sizeof(second));
    EXPECT_EQ(reinterpret_cast<uintptr_t>(peeked->data) % 64u, 0u);
    EXPECT_EQ(::memcmp(peeked->data, second, sizeof(second)), 0);
}

TEST_F(BlockRunPack, PartialLeasesKeepWireOrderAcrossRuns)
{
    uint8_t payload[200];
    // Two runs: 1200 bytes (6 payloads), then one more payload.
    for (int i = 0; i < 7; ++i) {
        std::memset(payload, i, sizeof(payload));
        ASSERT_TRUE(push(payload, sizeof(payload))) << "i=" << i;
    }
    ASSERT_EQ(blocks->blockCount(), 2u);
    EXPECT_EQ(blocks->totalBuffered(), 1400u);

    // A DMA limit smaller than the run leaves an unlent suffix. The next
    // lease continues it instead of jumping to the second run.
    auto a = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640);
    auto b = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640);
    ASSERT_EQ(a.len, 640u);
    ASSERT_EQ(b.len, 560u);
    EXPECT_EQ(b.ptr, a.ptr + a.len);
    EXPECT_EQ(b.ptr[b.len - 1], 5u);
    // Lent bytes are excluded, the second run is not.
    EXPECT_EQ(blocks->totalBuffered(), 200u);
    auto c = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640);
    ASSERT_EQ(c.len, 200u);
    EXPECT_EQ(c.ptr[0], 6u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);

    // Only the newest lease can be returned unused.
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, b, false);
    EXPECT_EQ(blocks->totalBuffered(), 0u);
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, c, false);
    EXPECT_EQ(blocks->totalBuffered(), 200u);
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, b, false);
    EXPECT_EQ(blocks->totalBuffered(), 760u);
    auto again = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640);
    EXPECT_EQ(again.ptr, b.ptr);
    ASSERT_EQ(again.len, 560u);

    // Commits arrive in order and free each run once it is fully sent.
    const size_t released = blocks->releasedTotal();
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, a, true);
    EXPECT_EQ(blocks->blockCount(), 2u);
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, again, true);
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(blocks->releasedTotal(), released + 1u);
    auto peeked = blocks->peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked->size, 200u);
    EXPECT_EQ(peeked->data[0], 6u);
}

TEST_F(BlockRunPack, AdvanceIsRejectedWhileTheFrontIsOnLoan)
{
    const uint8_t payload[] = {1, 2, 3, 4};
    ASSERT_TRUE(push(payload, sizeof(payload)));
    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 2);
    ASSERT_EQ(lease.len, 2u);
    auto peeked = blocks->peek(4);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked->size, 0u);
    auto advanced = blocks->advance(1);
    ASSERT_FALSE(advanced.has_value());
    EXPECT_EQ(advanced.error(), lhal::v2::error::error_t::INVALID_STATE);
    ASSERT_TRUE(blocks->advance(0).has_value());
    EXPECT_EQ(blocks->totalBuffered(), 2u);

    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, true);
    peeked = blocks->peek(4);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked->size, 2u);
    EXPECT_EQ(peeked->data[0], 3u);
}

TEST_F(BlockRunPack, ReleaseAllKeepsLentBytesUntilTheirRelease)
{
    uint8_t payload[200];
    std::memset(payload, 0x5a, sizeof(payload));
    for (int i = 0; i < 7; ++i) {
        ASSERT_TRUE(push(payload, sizeof(payload))) << "i=" << i;
    }
    const size_t before = alloc.usedBlocks();
    auto lease          = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640);
    ASSERT_EQ(lease.len, 640u);

    // Discarding drops the unlent suffix and the second run, but the bytes
    // on loan stay allocated for DMA.
    blocks->releaseAll();
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), before - 1u);
    EXPECT_FALSE(blocks->eof());
    EXPECT_EQ(data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 640).len, 0u);
    // A discarded run takes no more payloads.
    ASSERT_TRUE(push(payload, sizeof(payload)));
    EXPECT_EQ(blocks->blockCount(), 2u);
    EXPECT_EQ(lease.ptr[lease.len - 1], 0x5a);

    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, true);
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    blocks->releaseAll();
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST_F(BlockRunPack, ReleaseAllDropsLentBytesReturnedUnused)
{
    const uint8_t bytes[] = {0x30, 0x31, 0x32, 0x33};
    ASSERT_TRUE(push(bytes, sizeof(bytes)));
    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 2);
    ASSERT_EQ(lease.len, 2u);

    blocks->releaseAll();
    EXPECT_EQ(blocks->totalBuffered(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), 1u);

    // The caller already dropped these bytes; returning them unused must
    // not make them readable again.
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, false);
    EXPECT_EQ(blocks->blockCount(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    auto peeked = blocks->peek(16);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    EXPECT_EQ(peeked->size, 0u);
}

TEST_F(BlockRunPack, ReleaseAllDropsOnlyTheLatestLeaseReturnedUnused)
{
    const uint8_t bytes[] = {0x40, 0x41, 0x42, 0x43};
    ASSERT_TRUE(push(bytes, sizeof(bytes)));
    auto older = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 1);
    auto newer = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 1);
    ASSERT_EQ(older.len, 1u);
    ASSERT_EQ(newer.len, 1u);

    blocks->releaseAll();
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, newer, false);
    // The older lease still holds the run.
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(alloc.usedBlocks(), 1u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);

    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, older, true);
    auto peeked = blocks->peek(16);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    EXPECT_EQ(peeked->size, 0u);
    EXPECT_EQ(blocks->blockCount(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST_F(BlockRunPack, DetachedLeaseOwnsItsRunAfterTheQueueIsGone)
{
    uint8_t payload[200];
    for (int i = 0; i < 5; ++i) {
        std::memset(payload, 0x30 + i, sizeof(payload));
        ASSERT_TRUE(push(payload, sizeof(payload))) << "i=" << i;
    }
    const size_t used = alloc.usedBlocks();
    auto older        = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 512);
    auto newer        = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 512);
    ASSERT_EQ(older.len, 512u);
    ASSERT_EQ(newer.len, 488u);

    // Newest first: it owns the shared run, the older lease owns nothing.
    auto storage = data::detail::SourceZeroCopy::detachDmaLease(*blocks, newer);
    ASSERT_NE(storage.base, nullptr);
    EXPECT_EQ(storage.base, older.ptr);
    EXPECT_EQ(data::detail::SourceZeroCopy::detachDmaLease(*blocks, older).base, nullptr);
    EXPECT_EQ(blocks->blockCount(), 0u);

    // Releasing a forgotten lease does nothing, and the queue can go.
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, older, true);
    blocks->releaseAll();
    decoder.destroyStream(0);
    EXPECT_EQ(alloc.usedBlocks(), used);
    EXPECT_EQ(newer.ptr[0], 0x32);
    storage.reclaim();
    EXPECT_EQ(storage.base, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST_F(BlockRunPack, DetachKeepsTheUnlentTailReadable)
{
    // One 1000-byte run; DMA takes only its first 300 bytes.
    uint8_t bytes[1000];
    for (size_t i = 0; i < sizeof(bytes); ++i) {
        bytes[i] = static_cast<uint8_t>(i * 7 + 1);
    }
    for (size_t offset = 0; offset < sizeof(bytes); offset += 200) {
        ASSERT_TRUE(push(bytes + offset, 200)) << "offset=" << offset;
    }
    ASSERT_EQ(blocks->blockCount(), 1u);
    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 300);
    ASSERT_EQ(lease.len, 300u);

    // The failed transfer takes the run; the 700 bytes it never asked for
    // stay in the queue.
    auto storage = data::detail::SourceZeroCopy::detachDmaLease(*blocks, lease);
    ASSERT_NE(storage.base, nullptr);
    EXPECT_EQ(storage.base, lease.ptr);
    EXPECT_EQ(blocks->totalBuffered(), 700u);
    EXPECT_FALSE(blocks->eof());
    auto peeked = blocks->peek(1000);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 700u);
    EXPECT_EQ(::memcmp(peeked->data, bytes + 300, 700), 0);
    // DMA may still read the detached run, so it is a separate allocation.
    EXPECT_NE(peeked->data, lease.ptr + 300);
    EXPECT_EQ(lease.ptr[0], bytes[0]);

    const size_t block_size = mem::Allocator::tempBlockSize();
    const size_t used       = alloc.usedBlocks();
    storage.reclaim();
    EXPECT_EQ(alloc.usedBlocks(), used - (sizeof(bytes) + block_size - 1) / block_size);
    ASSERT_TRUE(blocks->advance(700).has_value());
    EXPECT_TRUE(blocks->eof());
}

TEST_F(BlockRunPack, DetachedRunOutlivesItsAllocator)
{
    // The receive queue and its allocator go away while DMA still holds a
    // detached run. The run and the pool behind it stay valid until the
    // backend reclaims it.
    auto own           = std::make_unique<mem::Allocator>();
    auto local_decoder = std::make_unique<data::MuxFrameDecoder>(*own);
    auto* queue        = static_cast<data::BlockSource*>(local_decoder->createBlockStream(3));
    ASSERT_NE(queue, nullptr);
    uint8_t payload[200];
    std::memset(payload, 0x6b, sizeof(payload));
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, 3, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());
    data::MemorySource input{wire, encoded.value()};
    ASSERT_TRUE(local_decoder->pump(input).has_value());

    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*queue, 200);
    ASSERT_EQ(lease.len, 200u);
    auto storage = data::detail::SourceZeroCopy::detachDmaLease(*queue, lease);
    ASSERT_NE(storage.base, nullptr);
    local_decoder.reset();
    own.reset();

    EXPECT_EQ(lease.ptr[0], 0x6b);
    EXPECT_EQ(lease.ptr[lease.len - 1], 0x6b);
    storage.reclaim();
    EXPECT_EQ(storage.base, nullptr);
}

// A receive queue whose allocator has no fallback heap, so a full pool
// leaves nowhere to move a detached run's unlent tail.
class BlockRunNoMemory : public ::testing::Test {
protected:
    static constexpr uint8_t kStream = 4;

    void SetUp() override
    {
        queue = static_cast<data::BlockSource*>(decoder.createBlockStream(kStream));
        ASSERT_NE(queue, nullptr);
        for (size_t i = 0; i < sizeof(bytes); ++i) {
            bytes[i] = static_cast<uint8_t>(i * 3 + 5);
        }
    }

    void TearDown() override
    {
        for (void* block : held) {
            alloc.deallocate(block);
        }
    }

    bool push(const uint8_t* data, size_t len)
    {
        uint8_t wire[frame::kMaxFrameSize];
        auto encoded = frame::encodeData({wire, sizeof(wire)}, kStream, {data, len});
        if (!encoded.has_value()) return false;
        data::MemorySource input{wire, encoded.value()};
        auto pumped = decoder.pump(input);
        return pumped.has_value() && pumped.value() == 1u;
    }

    // 1000 bytes in one four-block run.
    bool pushRun()
    {
        for (size_t offset = 0; offset < sizeof(bytes); offset += 200) {
            if (!push(bytes + offset, 200)) return false;
        }
        return queue->blockCount() == 1u;
    }

    void fillPool()
    {
        while (void* block = alloc.allocate(1, mem::usage_t::Temp)) {
            held.push_back(block);
        }
    }

    const mem::FallbackOps no_heap{+[](size_t, mem::usage_t) -> void* { return nullptr; }, +[](void*) {}};
    mem::Allocator alloc{no_heap};
    data::MuxFrameDecoder decoder{alloc};
    data::BlockSource* queue = nullptr;
    uint8_t bytes[1000]{};
    std::vector<void*> held;
};

TEST_F(BlockRunNoMemory, SharedRunReturnsToThePoolOnceBothSidesAreDone)
{
    // The unlent tail cannot move out, so the queue and the detached lease
    // share the run. Neither side alone returns it; the last one does.
    const size_t before = alloc.usedBlocks();
    ASSERT_TRUE(pushRun());
    fillPool();
    ASSERT_EQ(alloc.freeTempBlocks(), 0u);
    const size_t run_blocks = (sizeof(bytes) + mem::Allocator::tempBlockSize() - 1) / mem::Allocator::tempBlockSize();

    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*queue, 300);
    ASSERT_EQ(lease.len, 300u);
    auto storage = data::detail::SourceZeroCopy::detachDmaLease(*queue, lease);
    ASSERT_NE(storage.shared, nullptr);
    EXPECT_EQ(storage.base, lease.ptr);
    auto peeked = queue->peek(1000);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 700u);
    EXPECT_EQ(peeked->data, lease.ptr + 300);
    EXPECT_EQ(::memcmp(peeked->data, bytes + 300, 700), 0);

    // The queue lets go first: DMA may still read the head.
    const size_t used     = alloc.usedBlocks();
    const size_t released = queue->releasedTotal();
    ASSERT_TRUE(queue->advance(700).has_value());
    EXPECT_TRUE(queue->eof());
    EXPECT_EQ(queue->blockCount(), 0u);
    EXPECT_EQ(alloc.usedBlocks(), used);
    EXPECT_EQ(queue->releasedTotal(), released);
    EXPECT_EQ(lease.ptr[0], bytes[0]);

    // The DMA side returns it.
    storage.reclaim();
    EXPECT_EQ(storage.shared, nullptr);
    EXPECT_EQ(alloc.usedBlocks(), used - run_blocks);
    for (void* block : held) alloc.deallocate(block);
    held.clear();
    EXPECT_EQ(alloc.usedBlocks(), before);
}

TEST_F(BlockRunNoMemory, DetachingTheRestOfASharedRunKeepsLaterCommitsInStep)
{
    ASSERT_TRUE(pushRun());
    auto first = data::detail::SourceZeroCopy::acquireDmaLease(*queue, 300);
    ASSERT_EQ(first.len, 300u);
    // A payload cannot join a run on loan, so it starts the next run.
    const uint8_t later[] = {0x71, 0x72, 0x73};
    ASSERT_TRUE(push(later, sizeof(later)));
    ASSERT_EQ(queue->blockCount(), 2u);
    fillPool();
    const size_t used = alloc.usedBlocks();

    auto head = data::detail::SourceZeroCopy::detachDmaLease(*queue, first);
    ASSERT_NE(head.shared, nullptr);
    // The second failure takes everything left in the shared run. No
    // empty entry may stay at the front of the queue.
    auto rest = data::detail::SourceZeroCopy::acquireDmaLease(*queue, 1000);
    ASSERT_EQ(rest.len, 700u);
    auto tail = data::detail::SourceZeroCopy::detachDmaLease(*queue, rest);
    EXPECT_EQ(tail.shared, head.shared);
    ASSERT_EQ(queue->blockCount(), 1u);

    // Without a peek() in between, the next run is lent and committed.
    auto next = data::detail::SourceZeroCopy::acquireDmaLease(*queue, 16);
    ASSERT_EQ(next.len, sizeof(later));
    EXPECT_EQ(::memcmp(next.ptr, later, sizeof(later)), 0);
    data::detail::SourceZeroCopy::releaseDmaLease(*queue, next, true);
    EXPECT_EQ(queue->blockCount(), 0u);
    EXPECT_TRUE(queue->eof());
    EXPECT_EQ(alloc.usedBlocks(), used - 1u);

    // Both detached holds return the shared run once.
    head.reclaim();
    EXPECT_EQ(alloc.usedBlocks(), used - 1u);
    tail.reclaim();
    EXPECT_EQ(alloc.usedBlocks(), used - 1u - 4u);
}

TEST(BlockRunGrowth, PeekedSpanSurvivesTheNextPayload)
{
    // Stream A's run cannot grow in place once stream B takes the block
    // after it. A's next payload must not move the run a caller is reading
    // through peek().
    mem::Allocator alloc;
    // Leave only the four lowest pool blocks free: A takes the first and B
    // the one right after it, so A can grow only by moving.
    const size_t block_size = mem::Allocator::tempBlockSize();
    std::array<void*, mem::Allocator::tempBlockCount()> held{};
    for (auto& block : held) {
        block = alloc.allocate(1, mem::usage_t::Temp);
        ASSERT_TRUE(alloc.isTempPoolAllocation(block));
    }
    const auto* base = static_cast<const uint8_t*>(*std::min_element(held.begin(), held.end()));
    for (auto& block : held) {
        if (static_cast<const uint8_t*>(block) < base + 4 * block_size) {
            alloc.deallocate(block);
            block = nullptr;
        }
    }
    data::MuxFrameDecoder decoder{alloc};
    auto* a = static_cast<data::BlockSource*>(decoder.createBlockStream(1));
    auto* b = static_cast<data::BlockSource*>(decoder.createBlockStream(2));
    ASSERT_NE(a, nullptr);
    ASSERT_NE(b, nullptr);
    auto push = [&](uint8_t stream, uint8_t fill) {
        uint8_t payload[200];
        std::memset(payload, fill, sizeof(payload));
        uint8_t wire[frame::kMaxFrameSize];
        auto encoded = frame::encodeData({wire, sizeof(wire)}, stream, {payload, sizeof(payload)});
        if (!encoded.has_value()) return false;
        data::MemorySource input{wire, encoded.value()};
        auto pumped = decoder.pump(input);
        return pumped.has_value() && pumped.value() == 1u;
    };

    ASSERT_TRUE(push(1, 0x11));
    auto peeked = a->peek(200);
    ASSERT_TRUE(peeked.has_value()) << "err=" << lhal::v2::error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 200u);
    const auto* span = peeked->data;
    ASSERT_EQ(span, base);

    ASSERT_TRUE(push(2, 0x22));
    auto b_front = b->peek(1);
    ASSERT_TRUE(b_front.has_value());
    ASSERT_EQ(b_front->data, base + block_size);
    ASSERT_TRUE(push(1, 0x33));
    // Fill whatever A's run may have given back with other bytes.
    ASSERT_TRUE(push(2, 0x44));

    auto again = a->peek(200);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again->data, span);
    EXPECT_TRUE(std::all_of(span, span + 200, [](uint8_t v) { return v == 0x11; }));
    EXPECT_EQ(a->totalBuffered(), 400u);
    ASSERT_TRUE(a->advance(200).has_value());
    auto second = a->peek(200);
    ASSERT_TRUE(second.has_value());
    ASSERT_EQ(second->size, 200u);
    EXPECT_EQ(second->data[0], 0x33);
    for (void* block : held) {
        if (block != nullptr) alloc.deallocate(block);
    }
}

// A record reader that ends at a logical boundary, before the queue does.
class FirstRecordSource : public data::BlockSource {
public:
    using BlockSource::BlockSource;

    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t left = kRecord - _read;
        return BlockSource::peek(max_len < left ? max_len : left);
    }

    lhal::v2::result_t<void> advance(size_t n) override
    {
        auto advanced = BlockSource::advance(n);
        if (advanced.has_value()) _read += n;
        return advanced;
    }

    bool eof() const override
    {
        return _read >= kRecord || BlockSource::eof();
    }

    static constexpr size_t kRecord = 4;

private:
    size_t _read = 0;
};

TEST(BlockSourceLending, DerivationsLendOnlyWhenTheyOptIn)
{
    mem::Allocator alloc;
    auto fill = [&](data::BlockSource& source) {
        auto* run = static_cast<uint8_t*>(alloc.allocate(8, mem::usage_t::Temp));
        if (run == nullptr) return false;
        for (uint8_t i = 0; i < 8; ++i) run[i] = i;
        return source.addBlock(run, 8);
    };

    // Lending would read past the record boundary that eof() reports.
    FirstRecordSource records{alloc};
    ASSERT_TRUE(fill(records));
    EXPECT_EQ(data::detail::SourceZeroCopy::acquireDmaLease(records, 8).len, 0u);
    auto peeked = records.peek(8);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked->size, FirstRecordSource::kRecord);
    ASSERT_TRUE(records.advance(peeked->size).has_value());
    EXPECT_TRUE(records.eof());

    // A plain BlockSource lends only when asked to.
    data::BlockSource plain{alloc};
    ASSERT_TRUE(fill(plain));
    EXPECT_EQ(data::detail::SourceZeroCopy::acquireDmaLease(plain, 8).len, 0u);
    data::BlockSource lending{alloc, data::BlockSource::DmaLending::On};
    ASSERT_TRUE(fill(lending));
    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(lending, 8);
    ASSERT_EQ(lease.len, 8u);
    data::detail::SourceZeroCopy::releaseDmaLease(lending, lease, true);
    EXPECT_TRUE(lending.eof());
}

TEST(BlockRunCredit, TwoStreamsShareTheLastTwoPoolBlocks)
{
    // A credit of two lets the sender put one frame on each of two
    // streams. Each first frame must take one block, not reserve both.
    mem::Allocator alloc;
    std::array<void*, mem::Allocator::tempBlockCount()> held{};
    for (size_t i = 0; i + 2 < held.size(); ++i) {
        held[i] = alloc.allocate(1, mem::usage_t::Temp);
        ASSERT_NE(held[i], nullptr);
    }
    ASSERT_EQ(alloc.freeTempBlocks(), 2u);

    data::MuxFrameDecoder decoder{alloc};
    auto* first  = static_cast<data::BlockSource*>(decoder.createBlockStream(1));
    auto* second = static_cast<data::BlockSource*>(decoder.createBlockStream(2));
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);

    uint8_t wire[frame::kMaxFrameSize * 2];
    size_t used             = 0;
    const uint8_t payload[] = {0x01, 0x02, 0x03};
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 1, {payload, sizeof(payload)}).value();
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 2, {payload, sizeof(payload)}).value();
    data::MemorySource input{wire, used};
    auto pumped = decoder.pump(input);
    ASSERT_TRUE(pumped.has_value()) << "err=" << lhal::v2::error::toString(pumped.error());
    EXPECT_EQ(pumped.value(), 2u);
    EXPECT_EQ(first->totalBuffered(), sizeof(payload));
    EXPECT_EQ(second->totalBuffered(), sizeof(payload));
    EXPECT_EQ(alloc.freeTempBlocks(), 0u);

    decoder.releaseAll();
    for (void* p : held) {
        if (p != nullptr) {
            alloc.deallocate(p);
        }
    }
}

TEST_F(BlockRunPack, CommittedLeaseFreesTheRunOnce)
{
    const uint8_t payload[] = {0x01, 0x02, 0x03};
    ASSERT_TRUE(push(payload, sizeof(payload)));
    const size_t released = blocks->releasedTotal();
    auto lease            = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 64);
    ASSERT_EQ(lease.len, sizeof(payload));
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, true);
    EXPECT_EQ(blocks->blockCount(), 0u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);
    EXPECT_EQ(blocks->releasedTotal(), released + 1u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST_F(BlockRunPack, PoolExhaustionRecoversWithoutLosingThePayload)
{
    std::array<void*, mem::Allocator::tempBlockCount()> held{};
    for (size_t i = 0; i < held.size(); ++i) {
        held[i] = alloc.allocate(1, mem::usage_t::Temp);
        ASSERT_NE(held[i], nullptr);
    }
    const uint8_t payload[] = {0x55};
    EXPECT_FALSE(push(payload, sizeof(payload)));
    EXPECT_EQ(blocks->blockCount(), 0u);
    EXPECT_EQ(blocks->releasedTotal(), 0u);

    alloc.deallocate(held[0]);
    held[0] = nullptr;
    ASSERT_TRUE(push(payload, sizeof(payload)));
    EXPECT_EQ(blocks->blockCount(), 1u);
    EXPECT_EQ(blocks->totalBuffered(), sizeof(payload));

    auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*blocks, 16);
    ASSERT_EQ(lease.len, sizeof(payload));
    void* bounce = alloc.allocate(mem::Allocator::tempBlockSize(), mem::usage_t::Temp);
    ASSERT_NE(bounce, nullptr);
    EXPECT_EQ(lease.ptr[0], payload[0]);
    alloc.deallocate(bounce);
    data::detail::SourceZeroCopy::releaseDmaLease(*blocks, lease, false);
    auto peeked = blocks->peek(4);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked->size, sizeof(payload));
    EXPECT_EQ(peeked->data[0], payload[0]);

    for (void* p : held) {
        if (p != nullptr) {
            alloc.deallocate(p);
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
