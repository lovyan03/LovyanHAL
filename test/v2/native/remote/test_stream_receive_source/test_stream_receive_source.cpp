// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <lhal/hal/v2/remote/stream_receive_source.hpp>
#include <lhal/hal/v2/data/limited.hpp>
#include <lhal/hal/v2/data/memory.hpp>
#include <lhal/hal/v2/data/mux.hpp>

#include <cstring>

namespace {

using namespace lhal::v2;
using remote::detail::StreamReceiveSource;

constexpr uint8_t kStreamId = 0;

class RemoteStreamReceiveSource : public ::testing::Test {
protected:
    void SetUp() override
    {
        auto* source = decoder.createBlockStream(kStreamId);
        ASSERT_NE(source, nullptr);
        // A fresh decoder has no existing stream at this ID.
        blocks = static_cast<data::BlockSource*>(source);
    }

    void receive(data::ConstDataSpan bytes)
    {
        uint8_t wire[frame::kMaxFrameSize];
        auto encoded = frame::encodeData({wire, sizeof(wire)}, kStreamId, bytes);
        ASSERT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());
        data::MemorySource input{wire, encoded.value()};
        auto pumped = decoder.pump(input);
        ASSERT_TRUE(pumped.has_value()) << "err=" << error::toString(pumped.error());
        ASSERT_EQ(pumped.value(), 1u);
    }

    memory::Allocator allocator;
    data::MuxFrameDecoder decoder{allocator};
    data::BlockSource* blocks = nullptr;
};

TEST_F(RemoteStreamReceiveSource, EmptyBlockStreamAndLimitedSourceReportEof)
{
    // Characterize the mux queue's current EOF behavior. Revisit this test if
    // BlockSource begins distinguishing an empty queue from final EOF.
    data::LimitedSource limited{*blocks, 4};
    EXPECT_TRUE(blocks->eof());
    EXPECT_TRUE(limited.eof());
}

TEST_F(RemoteStreamReceiveSource, WaitsForDataAndExposesOnlyDeclaredLength)
{
    StreamReceiveSource source{*blocks, 4};
    EXPECT_FALSE(source.closed());
    EXPECT_FALSE(source.eof());
    auto peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    EXPECT_EQ(peeked->size, 0u);

    const uint8_t first[] = {0x11, 0x22};
    ASSERT_NO_FATAL_FAILURE(receive({first, sizeof(first)}));
    peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 2u);
    EXPECT_EQ(peeked->data[0], 0x11u);
    EXPECT_EQ(peeked->data[1], 0x22u);
    EXPECT_EQ(source.consumed(), 0u);

    auto advanced = source.advance(2);
    ASSERT_TRUE(advanced.has_value()) << "err=" << error::toString(advanced.error());
    EXPECT_EQ(source.consumed(), 2u);
    EXPECT_FALSE(source.closed());
    EXPECT_FALSE(source.eof());

    const uint8_t second[] = {0x33, 0x44, 0x55};
    ASSERT_NO_FATAL_FAILURE(receive({second, sizeof(second)}));
    peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 2u);
    EXPECT_EQ(peeked->data[0], 0x33u);
    EXPECT_EQ(peeked->data[1], 0x44u);

    advanced = source.advance(8);
    ASSERT_TRUE(advanced.has_value()) << "err=" << error::toString(advanced.error());
    EXPECT_EQ(source.consumed(), 4u);
    EXPECT_TRUE(source.closed());
    EXPECT_TRUE(source.eof());
    EXPECT_EQ(blocks->totalBuffered(), 1u);
    peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    EXPECT_EQ(peeked->size, 0u);
}

TEST_F(RemoteStreamReceiveSource, AdvanceCountsOnlyArrivedBytesAcrossBlocks)
{
    StreamReceiveSource source{*blocks, 4};
    const uint8_t payload[] = {0x11};
    ASSERT_NO_FATAL_FAILURE(receive({payload, sizeof(payload)}));
    ASSERT_NO_FATAL_FAILURE(receive({payload, sizeof(payload)}));

    auto advanced = source.advance(4);
    ASSERT_TRUE(advanced.has_value()) << "err=" << error::toString(advanced.error());
    EXPECT_EQ(source.consumed(), 2u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);
    EXPECT_FALSE(source.closed());
    EXPECT_FALSE(source.eof());
}

TEST_F(RemoteStreamReceiveSource, CloseEmptySourceExcludesLaterArrivals)
{
    StreamReceiveSource source{*blocks, 4};
    source.close();
    EXPECT_TRUE(source.closed());
    EXPECT_TRUE(source.eof());

    const uint8_t payload[] = {0x11};
    ASSERT_NO_FATAL_FAILURE(receive({payload, sizeof(payload)}));
    EXPECT_TRUE(source.eof());
    auto peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    EXPECT_EQ(peeked->size, 0u);
    EXPECT_EQ(source.consumed(), 0u);
}

TEST_F(RemoteStreamReceiveSource, CloseLetsBufferedBytesDrain)
{
    StreamReceiveSource source{*blocks, 4};
    const uint8_t payload[] = {0x11};
    ASSERT_NO_FATAL_FAILURE(receive({payload, sizeof(payload)}));
    source.close();
    EXPECT_TRUE(source.closed());
    EXPECT_FALSE(source.eof());
    auto peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 1u);
    EXPECT_EQ(peeked->data[0], 0x11u);

    auto advanced = source.advance(1);
    ASSERT_TRUE(advanced.has_value()) << "err=" << error::toString(advanced.error());
    EXPECT_EQ(source.consumed(), 1u);
    EXPECT_TRUE(source.eof());
}

TEST_F(RemoteStreamReceiveSource, ZeroLengthStartsClosed)
{
    StreamReceiveSource source{*blocks, 0};
    EXPECT_TRUE(source.closed());
    EXPECT_TRUE(source.eof());
    EXPECT_EQ(source.consumed(), 0u);
}

TEST_F(RemoteStreamReceiveSource, LeaseCommitCountsBytesAndFailedSubmitReturnsThem)
{
    StreamReceiveSource source{*blocks, 4};
    const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44};
    ASSERT_NO_FATAL_FAILURE(receive({payload, sizeof(payload)}));
    const size_t released = blocks->releasedTotal();

    auto failed = data::detail::SourceZeroCopy::acquireDmaLease(source, 3);
    ASSERT_EQ(failed.len, 3u);
    EXPECT_EQ(source.consumed(), 0u);
    EXPECT_FALSE(source.eof());
    data::detail::SourceZeroCopy::releaseDmaLease(source, failed, false);
    EXPECT_EQ(source.consumed(), 0u);
    EXPECT_EQ(blocks->releasedTotal(), released);
    auto peeked = source.peek(8);
    ASSERT_TRUE(peeked.has_value()) << "err=" << error::toString(peeked.error());
    ASSERT_EQ(peeked->size, 4u);
    EXPECT_EQ(::memcmp(peeked->data, payload, sizeof(payload)), 0);

    auto committed = data::detail::SourceZeroCopy::acquireDmaLease(source, 8);
    ASSERT_EQ(committed.len, 4u);
    EXPECT_TRUE(source.eof());
    data::detail::SourceZeroCopy::releaseDmaLease(source, committed, true);
    EXPECT_EQ(source.consumed(), 4u);
    EXPECT_TRUE(source.closed());
    EXPECT_EQ(blocks->blockCount(), 0u);
    EXPECT_EQ(blocks->releasedTotal(), released + 1u);
    EXPECT_EQ(blocks->totalBuffered(), 0u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
