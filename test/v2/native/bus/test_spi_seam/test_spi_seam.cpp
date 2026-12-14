// SPDX-License-Identifier: MIT
// Native gtest for the staged SPI backend seam (the tier-A default
// implementation bridging to the tier-B paired chunk hooks). Verifies
// the chunk protocol order, full-duplex span pairing, the begin/end
// bracket for data-less transfers, the cleanup guarantee, zero-copy
// pass-through, and the short-transfer behavior of fragmented
// sources/sinks.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace {

namespace bus   = lhal::v2::bus;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
namespace spi   = lhal::v2::spi;
using lhal::v2::result_t;

//--------------------------------------------------------------------------
// Fakes

// Tier-B fake: implements the paired chunk hooks and records the protocol
// as an event string, with per-hook failure injection.
class ChunkFakeBus : public spi::IBus {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::spi::MasterAccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    struct Chunk {
        std::vector<uint8_t> tx_bytes;
        const uint8_t* tx_ptr = nullptr;
        size_t rx_len         = 0;
    };
    std::vector<std::string> events;
    std::vector<Chunk> chunks;
    uint8_t begin_dummy_cycles = 0;
    size_t begin_tx_total      = 0;
    size_t begin_rx_total      = 0;
    size_t end_calls           = 0;
    bool end_aborted           = false;  // aborted flag observed by the last end call

    error::error_t fail_begin = error::error_t::OK;
    error::error_t fail_chunk = error::error_t::OK;  // fires on chunk #fail_chunk_at
    size_t fail_chunk_at      = 0;
    error::error_t fail_end   = error::error_t::OK;
    uint8_t rx_seed           = 0x50;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }
    result_t<void> beginTransferBackend(bus::OperationContext<spi::MasterAccessConfig>&, const spi::TransferDesc& desc,
                                        size_t tx_total, size_t rx_total) override
    {
        events.push_back("begin");
        begin_dummy_cycles = desc.dummy_cycles;
        begin_tx_total     = tx_total;
        begin_rx_total     = rx_total;
        if (error::isError(fail_begin)) {
            return lhal::v2::make_unexpected(fail_begin);
        }
        return {};
    }
    result_t<void> transferChunkBackend(bus::OperationContext<spi::MasterAccessConfig>&, data::ConstDataSpan tx_chunk,
                                        data::DataSpan rx_chunk) override
    {
        events.push_back("chunk");
        Chunk chunk;
        chunk.tx_bytes.assign(tx_chunk.data, tx_chunk.data + tx_chunk.size);
        chunk.tx_ptr = tx_chunk.data;
        chunk.rx_len = rx_chunk.size;
        for (size_t i = 0; i < rx_chunk.size; ++i) {
            rx_chunk.data[i] = rx_seed++;
        }
        chunks.push_back(std::move(chunk));
        if (error::isError(fail_chunk) && chunks.size() == fail_chunk_at) {
            return lhal::v2::make_unexpected(fail_chunk);
        }
        return {};
    }
    result_t<void> endTransferBackend(bus::OperationContext<spi::MasterAccessConfig>&, bool aborted) override
    {
        events.push_back("end");
        ++end_calls;
        end_aborted = aborted;
        if (error::isError(fail_end)) {
            return lhal::v2::make_unexpected(fail_end);
        }
        return {};
    }
};

// A bus that implements no transfer tier at all: the tier-A default must
// surface the begin default's UNSUPPORTED.
class HollowFakeBus : public spi::IBus {
protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }
};

//--------------------------------------------------------------------------
// Data helpers

// Source that lends its content in fixed-size chunks (forces multi-chunk
// drains through the tier-A default).
class ChunkedSource : public data::Source {
public:
    ChunkedSource(const uint8_t* bytes, size_t len, size_t chunk) : _bytes{bytes}, _len{len}, _chunk{chunk}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t avail = _len - _pos;
        const size_t n     = std::min(std::min(_chunk, avail), max_len);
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

// Sink that lends at most `lend` bytes per reserve (bounds the paired
// chunk size from the RX side).
class ShortLendSink : public data::Sink {
public:
    explicit ShortLendSink(size_t lend) : _lend{lend}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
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

    uint8_t _buffer[64] = {};
    size_t _committed   = 0;

private:
    size_t _lend;
};

// Source that yields a few bytes and then stalls: empty peek while
// closed()/eof() stay false (a stream whose producer is momentarily
// idle). The seam must NOT treat this as a natural short transfer.
class StallingSource : public data::Source {
public:
    StallingSource(const uint8_t* bytes, size_t avail) : _bytes{bytes}, _avail{avail}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(_avail - _pos, max_len);
        return data::ConstDataSpan{(n > 0) ? _bytes + _pos : nullptr, n};
    }
    result_t<void> advance(size_t n) override
    {
        _pos = std::min(_avail, _pos + n);
        return {};
    }
    bool eof() const override
    {
        return false;  // producer still attached
    }
    bool closed() const override
    {
        return false;
    }

private:
    const uint8_t* _bytes;
    size_t _avail;
    size_t _pos = 0;
};

// Sink whose reserve() itself reports a hard error (streaming/DMA-style
// failure), as opposed to the short-but-successful lend of ShortLendSink.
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

//--------------------------------------------------------------------------
// Paired chunk protocol

TEST(SpiSeamChunk, FullDuplexPairsChunksByShorterLend)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    ChunkedSource source{payload, sizeof(payload), 2};
    ShortLendSink sink{4};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(spi::TransferDesc{}, &source, sizeof(payload), &sink, sizeof(payload));
    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, sizeof(payload));

    const std::vector<std::string> expected{"begin", "chunk", "chunk", "chunk", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_FALSE(fake.end_aborted);
    EXPECT_EQ(fake.begin_tx_total, sizeof(payload));
    EXPECT_EQ(fake.begin_rx_total, sizeof(payload));
    ASSERT_EQ(fake.chunks.size(), 3u);
    // Full-duplex overlap: every chunk pair covers the same wire window.
    EXPECT_EQ(fake.chunks[0].tx_bytes, (std::vector<uint8_t>{1, 2}));
    EXPECT_EQ(fake.chunks[0].rx_len, 2u);
    EXPECT_EQ(fake.chunks[1].tx_bytes, (std::vector<uint8_t>{3, 4}));
    EXPECT_EQ(fake.chunks[1].rx_len, 2u);
    EXPECT_EQ(fake.chunks[2].tx_bytes, (std::vector<uint8_t>{5}));
    EXPECT_EQ(fake.chunks[2].rx_len, 1u);
    for (size_t i = 0; i < sizeof(payload); ++i) {
        EXPECT_EQ(sink._buffer[i], static_cast<uint8_t>(0x50 + i));
    }
}

TEST(SpiSeamChunk, TxRemainderContinuesWithEmptyRxSide)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};
    ShortLendSink sink{8};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(spi::TransferDesc{}, &source, sizeof(payload), &sink, 2);
    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, 2u);

    ASSERT_EQ(fake.chunks.size(), 2u);
    EXPECT_EQ(fake.chunks[0].tx_bytes.size(), 2u);
    EXPECT_EQ(fake.chunks[0].rx_len, 2u);
    EXPECT_EQ(fake.chunks[1].tx_bytes.size(), 2u);
    EXPECT_EQ(fake.chunks[1].rx_len, 0u);  // rx exhausted: tx continues single-sided
}

TEST(SpiSeamChunk, WriteOnlySpanPassesCallerBufferZeroCopy)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(payload));

    ASSERT_EQ(fake.chunks.size(), 1u);
    EXPECT_EQ(fake.chunks[0].tx_ptr, payload);  // zero-copy contract: the caller span is lent through
    EXPECT_EQ(fake.chunks[0].tx_bytes, std::vector<uint8_t>(payload, payload + sizeof(payload)));
    EXPECT_EQ(fake.chunks[0].rx_len, 0u);
}

TEST(SpiSeamChunk, ReadOnlyFillsSinkAndCountsTotals)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    uint8_t buffer[4] = {};

    auto read = dev.read(buffer, sizeof(buffer));
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), sizeof(buffer));  // tier-B backends surface totals via the wait default

    ASSERT_EQ(fake.chunks.size(), 1u);
    EXPECT_EQ(fake.chunks[0].tx_bytes.size(), 0u);
    EXPECT_EQ(fake.chunks[0].rx_len, sizeof(buffer));
    for (size_t i = 0; i < sizeof(buffer); ++i) {
        EXPECT_EQ(buffer[i], static_cast<uint8_t>(0x50 + i));
    }
}

TEST(SpiSeamChunk, ShortLendingSinkChunksTheRead)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    ShortLendSink sink{2};

    auto read = dev.read(sink, 5);
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), 5u);  // a sink that keeps lending absorbs the full read in chunks

    ASSERT_EQ(fake.chunks.size(), 3u);
    EXPECT_EQ(fake.chunks[0].rx_len, 2u);
    EXPECT_EQ(fake.chunks[1].rx_len, 2u);
    EXPECT_EQ(fake.chunks[2].rx_len, 1u);
    EXPECT_EQ(sink._committed, 5u);
}

TEST(SpiSeamChunk, ShortSourceTruncatesTotals)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {9, 8, 7};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, 10);  // upper bound larger than the source
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(payload));
    EXPECT_FALSE(fake.end_aborted);  // EOF is a natural short transfer, not a stall
}

TEST(SpiSeamChunk, DataLessTransferStillBracketsBeginEnd)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};

    auto sent = dev.sendDummyClock(8);
    ASSERT_TRUE(sent.has_value());

    // The desc meta phases (dummy cycles here) are driven by begin: the
    // bracket must run even though no data chunk follows.
    const std::vector<std::string> expected{"begin", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_FALSE(fake.end_aborted);
    EXPECT_EQ(fake.begin_dummy_cycles, 8u);
    EXPECT_EQ(fake.begin_tx_total, 0u);
    EXPECT_EQ(fake.begin_rx_total, 0u);
}

TEST(SpiSeamChunk, ZeroLendingSinkDegradesToWriteOnly)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    ShortLendSink sink{0};
    const uint8_t payload[] = {0x5A};
    ChunkedSource source{payload, sizeof(payload), 1};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(spi::TransferDesc{}, &source, sizeof(payload), &sink, 4);
    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, 0u);

    ASSERT_EQ(fake.chunks.size(), 1u);
    EXPECT_EQ(fake.chunks[0].tx_bytes.size(), 1u);  // tx still hit the wire
    EXPECT_EQ(fake.chunks[0].rx_len, 0u);
}

TEST(SpiSeamChunk, PureReadZeroLendStillBracketsBeginEnd)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    ShortLendSink sink{0};

    auto read = dev.read(sink, 4);
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), 0u);

    // SPI has no probe concept: the declared meta phases still go out
    // even when the sink absorbs nothing.
    const std::vector<std::string> expected{"begin", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_FALSE(fake.end_aborted);
}

//--------------------------------------------------------------------------
// Cleanup guarantee and error paths

TEST(SpiSeamChunk, HollowBusReportsUnsupportedWithoutConsumingSource)
{
    HollowFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2, 3};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(source.consumed(), 0u);  // begin rejects before the drain touches the Source
}

TEST(SpiSeamChunk, BeginErrorSkipsEndAndLeavesSourceUntouched)
{
    ChunkFakeBus fake;
    fake.fail_begin = error::error_t::IO_ERROR;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.end_calls, 0u);
    EXPECT_EQ(source.consumed(), 0u);
    const std::vector<std::string> expected{"begin"};
    EXPECT_EQ(fake.events, expected);
}

TEST(SpiSeamChunk, ChunkErrorStillRunsEndOnceAndWins)
{
    ChunkFakeBus fake;
    fake.fail_chunk    = error::error_t::TIMEOUT_ERROR;
    fake.fail_chunk_at = 2;
    fake.fail_end      = error::error_t::IO_ERROR;  // must NOT mask the first error
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);

    const std::vector<std::string> expected{"begin", "chunk", "chunk", "end"};
    EXPECT_EQ(fake.events, expected);
}

TEST(SpiSeamChunk, EndErrorSurfacesWhenBodySucceeds)
{
    ChunkFakeBus fake;
    fake.fail_end = error::error_t::IO_ERROR;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.end_calls, 1u);
}

TEST(SpiSeamChunk, StalledSourceAbortsWithUnderflow)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2};
    StallingSource source{payload, sizeof(payload)};  // stalls after 2 of 5 bytes

    auto written = dev.write(source, 5);
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);
    const std::vector<std::string> expected{"begin", "chunk", "end"};
    EXPECT_EQ(fake.events, expected);
}

TEST(SpiSeamChunk, SinkReserveErrorAbortsBeforeAnyChunk)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {0x33};
    ChunkedSource source{payload, sizeof(payload), 1};
    FailingReserveSink sink;

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(spi::TransferDesc{}, &source, sizeof(payload), &sink, 4);
    ASSERT_FALSE(totals.has_value());
    EXPECT_EQ(totals.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.chunks.size(), 0u);
    EXPECT_EQ(fake.end_calls, 1u);  // begin had succeeded: the bracket still closes
    EXPECT_TRUE(fake.end_aborted);
}

TEST(SpiSeamChunk, MultipleTransfersInOneAccessBracketIndependently)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t first[]  = {1, 2, 3};
    const uint8_t second[] = {4};
    uint8_t buffer[2]      = {};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto written = dev.write(first, sizeof(first));
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(first));
    auto written2 = dev.write(second, sizeof(second));
    ASSERT_TRUE(written2.has_value());
    EXPECT_EQ(written2.value(), sizeof(second));
    auto read = dev.read(buffer, sizeof(buffer));
    ASSERT_TRUE(read.has_value());
    // Totals reset per call: the read reports only its own RX count, not
    // an accumulation across the earlier writes in the same CS frame.
    EXPECT_EQ(read.value(), sizeof(buffer));

    const std::vector<std::string> expected{"begin", "chunk", "end", "begin", "chunk", "end", "begin", "chunk", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_EQ(fake.end_calls, 3u);
}

TEST(SpiSeamChunk, FullDuplexCommitErrorStillConsumesTransmittedTx)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    const uint8_t payload[] = {1, 2};
    ChunkedSource source{payload, sizeof(payload), 2};
    FailingCommitSink sink;

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(spi::TransferDesc{}, &source, sizeof(payload), &sink, sizeof(payload));
    ASSERT_FALSE(totals.has_value());
    EXPECT_EQ(totals.error(), error::error_t::IO_ERROR);
    // Guarantee of the tier-A DEFAULT (spec leaves the error-time Source
    // position implementation-defined per backend): the chunk hook had
    // already clocked the TX bytes out, so the Source cursor tracks the
    // wire even though the sink then failed to commit — a long-lived
    // streaming Source must not re-send those bytes on the next transfer.
    EXPECT_EQ(source.consumed(), sizeof(payload));
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);
}

TEST(SpiSeamChunk, SinkCommitErrorPropagatesAfterChunk)
{
    ChunkFakeBus fake;
    spi::MasterAccessor dev{fake, spi::MasterAccessConfig{}};
    FailingCommitSink sink;

    auto read = dev.read(sink, 4);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.chunks.size(), 1u);  // the wire chunk did happen; the sink failed after
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
