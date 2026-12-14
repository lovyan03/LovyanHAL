// SPDX-License-Identifier: MIT
// Native unit tests for the ESP-IDF SPI master chunk pump (chunk_pump.hpp —
// IDF-free by design so these seam policies stay pinned without a fake
// driver): the transactional underflow distinction, natural TX end with the
// RX side continuing single-sided, full-duplex common clipping, sequential
// (half-duplex) ordering, and the pre-clock Sink lend that prevents the
// backend from consuming RX bytes it cannot commit.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <lhal/v2/variants/frameworks/espidf/hal/spi/chunk_pump.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace {

namespace bus   = lhal::v2::bus;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
namespace pump  = lhal::v2::spi::espidf_detail;
using lhal::v2::result_t;

constexpr size_t kMax = 64;

// Source that lends fixed-size chunks with a consumption counter.
class ChunkedSource : public data::Source {
public:
    ChunkedSource(const uint8_t* bytes, size_t len, size_t chunk) : _bytes{bytes}, _len{len}, _chunk{chunk}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(std::min(_chunk, _len - _pos), max_len);
        return data::ConstDataSpan{_bytes + _pos, n};
    }
    result_t<void> advance(size_t n) override
    {
        _pos = std::min(_len, _pos + n);
        return {};
    }
    bool eof() const override
    {
        return _pos >= _len;
    }
    size_t consumed() const
    {
        return _pos;
    }

private:
    const uint8_t* _bytes;
    size_t _len;
    size_t _chunk;
    size_t _pos = 0;
};

// Source that stalls: empty peek while eof()/closed() stay false.
class StallingSource : public data::Source {
public:
    result_t<data::ConstDataSpan> peek(size_t) override
    {
        return data::ConstDataSpan{};
    }
    result_t<void> advance(size_t) override
    {
        return {};
    }
    bool eof() const override
    {
        return false;
    }
    bool closed() const override
    {
        return false;
    }
};

// Source whose producer detached: empty peek, closed() true, eof() false.
class ClosedDrySource : public data::Source {
public:
    result_t<data::ConstDataSpan> peek(size_t) override
    {
        return data::ConstDataSpan{};
    }
    result_t<void> advance(size_t) override
    {
        return {};
    }
    bool eof() const override
    {
        return false;
    }
    bool closed() const override
    {
        return true;
    }
};

// Sink lending at most `lend` bytes per reserve.
class ShortLendSink : public data::Sink {
public:
    explicit ShortLendSink(size_t lend) : _lend{lend}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        ++reserve_calls;
        return data::DataSpan{_buffer + _committed, std::min(_lend, max_len)};
    }
    result_t<void> commit(size_t n) override
    {
        _committed += n;
        return {};
    }
    bool closed() const override
    {
        return false;
    }

    uint8_t _buffer[64]  = {};
    size_t _committed    = 0;
    size_t reserve_calls = 0;

private:
    size_t _lend;
};

// Sink with a hard capacity: lends up to the cap, then lends nothing.
class CappedSink : public data::Sink {
public:
    explicit CappedSink(size_t cap) : _cap{cap}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        ++reserve_calls;
        return data::DataSpan{_buffer + _committed, std::min(_cap - _committed, max_len)};
    }
    result_t<void> commit(size_t n) override
    {
        _committed += n;
        return {};
    }
    bool closed() const override
    {
        return false;
    }

    uint8_t _buffer[64]  = {};
    size_t _committed    = 0;
    size_t reserve_calls = 0;

private:
    size_t _cap;
};

// Sink that lends normally but fails the commit.
class FailingCommitSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return data::DataSpan{_buffer, std::min(sizeof(_buffer), max_len)};
    }
    result_t<void> commit(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    bool closed() const override
    {
        return false;
    }

private:
    uint8_t _buffer[16] = {};
};

class FailingReserveSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    result_t<void> commit(size_t) override
    {
        return {};
    }
    bool closed() const override
    {
        return false;
    }
};

//--------------------------------------------------------------------------
// prepareChunk

TEST(EspidfSpiChunkPump, PipelinePreparationWaitsForAnyRxBorrow)
{
    EXPECT_TRUE(pump::canPrepareNextWhileInFlight(pump::DataChunk{4, 0}));
    EXPECT_FALSE(pump::canPrepareNextWhileInFlight(pump::DataChunk{0, 4}));
    EXPECT_FALSE(pump::canPrepareNextWhileInFlight(pump::DataChunk{4, 4}));
}

TEST(EspidfSpiChunkPump, PrepareStalledSourceUnderflows)
{
    StallingSource source;
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 5;
    size_t rx_remaining = 0;

    auto chunk = pump::prepareChunk(&source, tx_remaining, nullptr, rx_remaining, buf, kMax, false);
    ASSERT_FALSE(chunk.has_value());
    EXPECT_EQ(chunk.error(), error::error_t::BUFFER_UNDERFLOW);
}

TEST(EspidfSpiChunkPump, PrepareClosedDrySourceEndsTxAndContinuesRx)
{
    ClosedDrySource source;
    ShortLendSink sink{8};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 5;
    size_t rx_remaining = 4;

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    // Natural TX end: the RX side continues single-sided instead of the
    // whole transfer collapsing to {0,0}.
    EXPECT_EQ(chunk->tx, 0u);
    EXPECT_EQ(chunk->rx, 4u);
    EXPECT_EQ(tx_remaining, 0u);
    EXPECT_EQ(rx_remaining, 0u);
}

TEST(EspidfSpiChunkPump, PrepareFullDuplexClipsToCommonLength)
{
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{8};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 4;
    size_t rx_remaining = 8;

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    EXPECT_EQ(chunk->tx, 4u);
    EXPECT_EQ(chunk->rx, 4u);  // clipped to the common length
    EXPECT_EQ(source.consumed(), 4u);
    EXPECT_EQ(std::vector<uint8_t>(buf, buf + 4), std::vector<uint8_t>(payload, payload + 4));
    EXPECT_EQ(tx_remaining, 0u);
    EXPECT_EQ(rx_remaining, 4u);
}

TEST(EspidfSpiChunkPump, PrepareFullDuplexClipsToShorterRxRemainder)
{
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{8};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 6;
    size_t rx_remaining = 2;  // RX declared shorter than the TX span

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    EXPECT_EQ(chunk->tx, 2u);
    EXPECT_EQ(chunk->rx, 2u);  // the common clip binds in both directions
    EXPECT_EQ(source.consumed(), 2u);
    EXPECT_EQ(tx_remaining, 4u);
    EXPECT_EQ(rx_remaining, 0u);
}

TEST(EspidfSpiChunkPump, PrepareFullDuplexClipsToSinkLendBeforeClocking)
{
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{2};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 6;
    size_t rx_remaining = 6;

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    EXPECT_EQ(chunk->tx, 2u);
    EXPECT_EQ(chunk->rx, 2u);
    EXPECT_EQ(chunk->rx_lend.size, 2u);
    EXPECT_EQ(source.consumed(), 2u);
    EXPECT_EQ(tx_remaining, 4u);
    EXPECT_EQ(rx_remaining, 4u);
    EXPECT_EQ(sink.reserve_calls, 1u);
}

TEST(EspidfSpiChunkPump, PrepareZeroLendEndsRxButContinuesTxOnly)
{
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    CappedSink sink{0};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 4;
    size_t rx_remaining = 4;

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    EXPECT_EQ(chunk->tx, 4u);
    EXPECT_EQ(chunk->rx, 0u);
    EXPECT_EQ(source.consumed(), 4u);
    EXPECT_EQ(tx_remaining, 0u);
    EXPECT_EQ(rx_remaining, 0u);
    EXPECT_EQ(sink.reserve_calls, 1u);
}

TEST(EspidfSpiChunkPump, PrepareZeroLendRxOnlyProducesNoWireChunk)
{
    CappedSink sink{0};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 0;
    size_t rx_remaining = 4;

    auto chunk = pump::prepareChunk(nullptr, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    EXPECT_EQ(chunk->tx, 0u);
    EXPECT_EQ(chunk->rx, 0u);
    EXPECT_EQ(rx_remaining, 0u);
}

TEST(EspidfSpiChunkPump, PrepareReserveErrorDoesNotConsumeTx)
{
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    FailingReserveSink sink;
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 4;
    size_t rx_remaining = 4;

    auto chunk = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, false);
    ASSERT_FALSE(chunk.has_value());
    EXPECT_EQ(chunk.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(source.consumed(), 0u);
    EXPECT_EQ(tx_remaining, 4u);
    EXPECT_EQ(rx_remaining, 4u);
}

TEST(EspidfSpiChunkPump, PrepareSequentialRunsTxThenRx)
{
    const uint8_t payload[] = {1, 2};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{8};
    uint8_t buf[kMax]   = {};
    size_t tx_remaining = 2;
    size_t rx_remaining = 3;

    auto first = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, true);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->tx, 2u);
    EXPECT_EQ(first->rx, 0u);  // sequential: no paired RX during the TX phase
    EXPECT_EQ(sink.reserve_calls, 0u);

    auto second = pump::prepareChunk(&source, tx_remaining, &sink, rx_remaining, buf, kMax, true);
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->tx, 0u);
    EXPECT_EQ(second->rx, 3u);
    EXPECT_EQ(sink.reserve_calls, 1u);
}

//--------------------------------------------------------------------------
// completeChunk

TEST(EspidfSpiChunkPump, CompleteCommitsThePreparedLendExactlyOnce)
{
    ShortLendSink sink{2};
    uint8_t prepare_buf[kMax] = {};
    uint8_t dma[2]            = {0x10, 0x11};
    bus::TransferTotals totals{};
    size_t tx_remaining = 0;
    size_t rx_remaining = 6;

    auto chunk = pump::prepareChunk(nullptr, tx_remaining, &sink, rx_remaining, prepare_buf, kMax, false);
    ASSERT_TRUE(chunk.has_value());
    ASSERT_EQ(chunk->rx, 2u);

    auto completed = pump::completeChunk(&sink, dma, chunk.value(), totals);
    ASSERT_TRUE(completed.has_value());
    EXPECT_EQ(totals.rx, 2u);
    EXPECT_EQ(sink._committed, 2u);
    EXPECT_EQ(rx_remaining, 4u);
    EXPECT_EQ(sink.reserve_calls, 1u);
    EXPECT_EQ(std::vector<uint8_t>(sink._buffer, sink._buffer + 2), std::vector<uint8_t>(dma, dma + 2));
}

TEST(EspidfSpiChunkPump, CappedSinkStopsBeforeAnotherRxChunkIsClocked)
{
    CappedSink sink{2};
    uint8_t prepare_buf[kMax] = {};
    uint8_t dma[2]            = {0x20, 0x21};
    bus::TransferTotals totals{};
    size_t tx_remaining = 0;
    size_t rx_remaining = 6;

    auto first = pump::prepareChunk(nullptr, tx_remaining, &sink, rx_remaining, prepare_buf, kMax, false);
    ASSERT_TRUE(first.has_value());
    ASSERT_EQ(first->rx, 2u);
    auto completed = pump::completeChunk(&sink, dma, first.value(), totals);
    ASSERT_TRUE(completed.has_value());

    auto next = pump::prepareChunk(nullptr, tx_remaining, &sink, rx_remaining, prepare_buf, kMax, false);
    ASSERT_TRUE(next.has_value());
    EXPECT_EQ(next->rx, 0u);
    EXPECT_EQ(totals.rx, 2u);
    EXPECT_EQ(sink._committed, 2u);
    EXPECT_EQ(rx_remaining, 0u);
    EXPECT_EQ(sink.reserve_calls, 2u);
}

TEST(EspidfSpiChunkPump, CompleteCommitErrorPropagates)
{
    FailingCommitSink sink;
    uint8_t dma[4] = {1, 2, 3, 4};
    bus::TransferTotals totals{};
    auto lend = sink.reserve(4);
    ASSERT_TRUE(lend.has_value());

    auto completed = pump::completeChunk(&sink, dma, pump::DataChunk{0, 4, lend.value()}, totals);
    ASSERT_FALSE(completed.has_value());
    EXPECT_EQ(completed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(totals.rx, 0u);
}

TEST(EspidfSpiChunkPump, CompleteAccountsTxOnly)
{
    bus::TransferTotals totals{};
    uint8_t dma[1] = {};

    auto completed = pump::completeChunk(nullptr, dma, pump::DataChunk{5, 0}, totals);
    ASSERT_TRUE(completed.has_value());
    EXPECT_EQ(totals.tx, 5u);
    EXPECT_EQ(totals.rx, 0u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
