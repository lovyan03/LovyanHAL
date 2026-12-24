// SPDX-License-Identifier: MIT
// Streaming drain-policy conformance (spec/design/uart.md §write semantics,
// bus/transfer_drain.hpp streaming group), exercised through uart
// Bus_streaming — the tier every raw-byte streaming backend (POSIX fd,
// ESP-IDF UART, USB-JTAG, USB CDC, stdio, ...) inherits:
//   - a Source that runs dry mid-write is a NATURAL short transfer
//     (contrast: transactional kinds abort with BUFFER_UNDERFLOW)
//   - a transport error after progress returns the accepted prefix as a
//     short success (a retry must not re-send those bytes); before any
//     progress it propagates
//   - a transport error on read always propagates (committed bytes stay in
//     the Sink; re-reading cannot duplicate them)
//   - zero raw acceptance / zero sink lend ends the drain normally
//   - first_byte vs inter_byte read timeout selection is progress-driven

#include <LovyanHAL.hpp>
#include <lhal/v2/hal/uart/bus_streaming.hpp>
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace {
namespace v2    = lhal::v2;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
using lhal::v2::result_t;

// Bus_streaming subclass whose raw I/O follows a per-call script. Each
// rawWrite/rawRead consumes one step {accept, err}; an exhausted script
// accepts everything (so tests only script the interesting prefix).
class ScriptedStreamBus : public v2::uart::Bus_streaming {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::uart::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    struct Step {
        size_t accept      = SIZE_MAX;  // SIZE_MAX = accept the whole span
        error::error_t err = error::error_t::OK;
        bool overreport    = false;  // report span.size + 1 (a backend-seam violation)
    };
    std::vector<Step> write_steps;
    std::vector<Step> read_steps;
    std::vector<size_t> write_spans;      // span size handed to each rawWrite
    std::vector<uint32_t> read_timeouts;  // timeout handed to each rawRead
    size_t raw_readable   = 0;
    bool overreport_write = false;
    bool overreport_read  = false;

    void simulateTransportReset()
    {
        resetReadDrainState();
    }

protected:
    result_t<size_t> rawWrite(const uint8_t*, size_t len, uint32_t) override
    {
        write_spans.push_back(len);
        const Step step = takeStep(write_steps);
        if (error::isError(step.err)) {
            return lhal::v2::make_unexpected(step.err);
        }
        return (overreport_write || step.overreport) ? len + 1 : std::min(step.accept, len);
    }
    result_t<size_t> rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms) override
    {
        read_timeouts.push_back(timeout_ms);
        const Step step = takeStep(read_steps);
        if (error::isError(step.err)) {
            return lhal::v2::make_unexpected(step.err);
        }
        const size_t n = std::min(step.accept, len);
        for (size_t i = 0; i < n; ++i) {
            buf[i] = _next_read_byte++;
        }
        return (overreport_read || step.overreport) ? len + 1 : n;
    }
    result_t<size_t> rawReadableBytes() override
    {
        return raw_readable;
    }

private:
    static Step takeStep(std::vector<Step>& steps)
    {
        if (steps.empty()) {
            return Step{};
        }
        const Step step = steps.front();
        steps.erase(steps.begin());
        return step;
    }

    uint8_t _next_read_byte = 0;
};

// Source that yields `avail` bytes and then stalls (empty peek while
// eof()/closed() stay false) — the pole that transactional kinds reject
// with BUFFER_UNDERFLOW and streaming kinds accept as a short transfer.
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
        return false;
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

// Source lending fixed-size chunks; optionally fails advance() after
// `fail_advance_after` successful advances.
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
        if (_advances == fail_advance_after) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        ++_advances;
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

    size_t fail_advance_after = SIZE_MAX;

private:
    const uint8_t* _bytes;
    size_t _len;
    size_t _chunk;
    size_t _pos      = 0;
    size_t _advances = 0;
};

// Sink lending at most `lend` bytes per reserve.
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

    bool commitNeverFails() const override
    {
        return true;
    }

    uint8_t _buffer[64] = {};
    size_t _committed   = 0;

private:
    size_t _lend;
};

// A fallible Sink whose per-commit script controls both the accepted prefix
// and the returned error. It records only bytes actually accepted.
class ScriptedCommitSink : public data::Sink {
public:
    struct Step {
        size_t accept;
        error::error_t error;
    };

    ScriptedCommitSink(size_t lend, std::initializer_list<Step> steps) : _lend{lend}, _steps{steps}
    {
    }

    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return data::DataSpan{_scratch, std::min(std::min(_lend, max_len), sizeof(_scratch))};
    }

    result_t<void> commit(size_t n) override
    {
        const Step step = _steps.empty() ? Step{n, error::error_t::OK} : takeStep();
        _partial        = std::min(step.accept, n);
        accepted.insert(accepted.end(), _scratch, _scratch + _partial);
        if (error::isError(step.error)) {
            return lhal::v2::make_unexpected(step.error);
        }
        return {};
    }

    size_t partialCommitAccepted() const override
    {
        return _partial;
    }

    bool closed() const override
    {
        return false;
    }

    std::vector<uint8_t> accepted;

private:
    Step takeStep()
    {
        const Step step = _steps.front();
        _steps.erase(_steps.begin());
        return step;
    }

    uint8_t _scratch[64] = {};
    size_t _lend;
    std::vector<Step> _steps;
    size_t _partial = 0;
};

v2::uart::AccessConfig accessConfig()
{
    v2::uart::AccessConfig cfg{};
    cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(10);
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(111);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(22);
    return cfg;
}

TEST(StreamingDrainPolicy, StalledSourceIsANaturalShortWrite)
{
    ScriptedStreamBus bus;
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2};
    StallingSource source{payload, sizeof(payload)};  // stalls after 2 of 5 bytes

    // The streaming inversion of the transactional underflow policy: a
    // producer with nothing to lend ends the write as a short success.
    auto written = tx.write(source, 5);
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(payload));
}

TEST(StreamingDrainPolicy, TransportErrorAfterProgressReturnsShortSuccess)
{
    ScriptedStreamBus bus;
    bus.write_steps = {{2, error::error_t::OK}, {0, error::error_t::IO_ERROR}};
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};

    // The first chunk's bytes are already on the wire; surfacing the error
    // would make the caller re-send them.
    auto written = tx.write(source, sizeof(payload));
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), 2u);
    EXPECT_EQ(source.consumed(), 2u);
}

TEST(StreamingDrainPolicy, TransportErrorBeforeProgressPropagates)
{
    ScriptedStreamBus bus;
    bus.write_steps = {{0, error::error_t::IO_ERROR}};
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = tx.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(source.consumed(), 0u);
}

TEST(StreamingDrainPolicy, ZeroRawAcceptanceEndsDrainAsShortSuccess)
{
    ScriptedStreamBus bus;
    bus.write_steps = {{2, error::error_t::OK}, {0, error::error_t::OK}};
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = tx.write(source, sizeof(payload));
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), 2u);
}

TEST(StreamingDrainPolicy, SourceAdvanceErrorPropagatesEvenAfterProgress)
{
    ScriptedStreamBus bus;
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};
    source.fail_advance_after = 1;  // second advance fails

    // A broken Source is not a transport stall: a short success here would
    // misreport bytes the cursor never moved past.
    auto written = tx.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
}

TEST(StreamingDrainPolicy, WriteOverdeliveryIsRejectedBeforeSourceAdvance)
{
    ScriptedStreamBus bus;
    bus.overreport_write = true;
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};

    auto written = tx.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(source.consumed(), 0u);
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, 0u);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);
}

TEST(StreamingDrainPolicy, WriteOverdeliveryAfterProgressKeepsTheSentPrefixVisible)
{
    ScriptedStreamBus bus;
    bus.write_steps = {{2, error::error_t::OK}, {0, error::error_t::OK, /*overreport=*/true}};
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};

    // The seam violation still surfaces as an error (clamping would hide a
    // broken adapter), but chunk 1's bytes are on the wire: the status and
    // partialWriteAccepted() must expose them so an upstream retry resumes
    // at byte 2 instead of re-sending the prefix.
    auto written = tx.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(source.consumed(), 2u);
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, 2u);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);
    EXPECT_EQ(tx.partialWriteAccepted(), 2u);
}

TEST(StreamingDrainPolicy, SourceAdvanceErrorAfterProgressKeepsTheSentPrefixVisible)
{
    ScriptedStreamBus bus;
    v2::uart::TxAccessor tx{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};
    source.fail_advance_after = 1;  // second advance fails

    auto written = tx.write(source, sizeof(payload));
    ASSERT_FALSE(written.has_value());
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, 2u);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);
    EXPECT_EQ(tx.partialWriteAccepted(), 2u);
}

TEST(StreamingDrainPolicy, RefusedCompositeWriteClearsThePreviousAcceptedCount)
{
    ScriptedStreamBus bus;
    v2::uart::Accessor uart{bus, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};
    source.fail_advance_after = 1;
    ASSERT_FALSE(uart.write(source, sizeof(payload)).has_value());
    ASSERT_EQ(uart.tx().partialWriteAccepted(), 2u);

    auto refused = uart.write(v2::data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(uart.tx().partialWriteAccepted(), 0u);
}

TEST(StreamingDrainPolicy, ReadTransportErrorPropagatesEvenAfterProgress)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{2, error::error_t::OK}, {0, error::error_t::IO_ERROR}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ShortLendSink sink{16};

    // Committed bytes already live in the Sink, so no data is lost and a
    // re-read cannot duplicate them — the transport fault stays visible.
    auto read = rx.read(sink, 4);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(sink._committed, 2u);
}

TEST(StreamingDrainPolicy, ReadOverdeliveryIsRejectedBeforeSinkCommit)
{
    ScriptedStreamBus bus;
    bus.overreport_read = true;
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ShortLendSink sink{4};

    auto read = rx.read(sink, 4);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(sink._committed, 0u);
    auto status = rx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.rx, 0u);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);
}

TEST(StreamingDrainPolicy, ReadOverdeliveryAfterProgressKeepsTheCommittedPrefixVisible)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{2, error::error_t::OK}, {0, error::error_t::OK, /*overreport=*/true}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ShortLendSink sink{16};

    auto read = rx.read(sink, 4);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(sink._committed, 2u);
    auto status = rx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.rx, 2u);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);
}

TEST(StreamingDrainPolicy, ZeroSinkLendEndsReadWithoutRawIo)
{
    ScriptedStreamBus bus;
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ShortLendSink sink{0};

    auto read = rx.read(sink, 4);
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), 0u);
    EXPECT_TRUE(bus.read_timeouts.empty());  // the transport was never touched
}

TEST(StreamingDrainPolicy, FirstByteThenInterByteTimeoutSelection)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{1, error::error_t::OK}, {1, error::error_t::OK}, {0, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ShortLendSink sink{16};

    auto read = rx.read(sink, 4);
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), 2u);
    ASSERT_EQ(bus.read_timeouts.size(), 3u);
    EXPECT_EQ(bus.read_timeouts[0], 111u);  // first_byte_timeout
    EXPECT_EQ(bus.read_timeouts[1], 22u);   // inter_byte_timeout after progress
    EXPECT_EQ(bus.read_timeouts[2], 22u);
}

TEST(StreamingDrainPolicy, PartialCommitErrorReportsPrefixAndRetainsTail)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{8, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ScriptedCommitSink first{8, {{3, error::error_t::TIMEOUT_ERROR}}};

    auto read = rx.read(first, 8);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(first.accepted, (std::vector<uint8_t>{0, 1, 2}));

    auto status = rx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.rx, 3u);
    EXPECT_EQ(status->error, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Aborted);

    auto readable = rx.readableBytes();
    ASSERT_TRUE(readable.has_value());
    EXPECT_EQ(readable.value(), 5u);

    uint8_t tail[5] = {};
    auto retried    = rx.read(tail, sizeof(tail));
    ASSERT_TRUE(retried.has_value());
    EXPECT_EQ(retried.value(), sizeof(tail));
    EXPECT_EQ(std::vector<uint8_t>(tail, tail + sizeof(tail)), (std::vector<uint8_t>{3, 4, 5, 6, 7}));
    EXPECT_EQ(bus.read_timeouts.size(), 1u);  // pending delivery never re-reads the transport
}

TEST(StreamingDrainPolicy, AtomicCommitErrorRetainsWholeChunkAcrossSmallReads)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{4, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ScriptedCommitSink failing{4, {{0, error::error_t::IO_ERROR}}};

    auto read = rx.read(failing, 4);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::IO_ERROR);

    uint8_t first_half[2]  = {};
    uint8_t second_half[2] = {};
    ASSERT_EQ(rx.read(first_half, sizeof(first_half)).value(), 2u);
    ASSERT_EQ(rx.read(second_half, sizeof(second_half)).value(), 2u);
    EXPECT_EQ(std::vector<uint8_t>(first_half, first_half + 2), (std::vector<uint8_t>{0, 1}));
    EXPECT_EQ(std::vector<uint8_t>(second_half, second_half + 2), (std::vector<uint8_t>{2, 3}));
    EXPECT_EQ(bus.read_timeouts.size(), 1u);
}

TEST(StreamingDrainPolicy, CompletedChunkAndPartialFailureBothReachStatus)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{4, error::error_t::OK}, {4, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ScriptedCommitSink sink{4, {{4, error::error_t::OK}, {2, error::error_t::IO_ERROR}}};

    auto read = rx.read(sink, 8);
    ASSERT_FALSE(read.has_value());
    auto status = rx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.rx, 6u);
    EXPECT_EQ(status->error, error::error_t::IO_ERROR);
    EXPECT_EQ(sink.accepted, (std::vector<uint8_t>{0, 1, 2, 3, 4, 5}));

    uint8_t tail[2] = {};
    ASSERT_EQ(rx.read(tail, sizeof(tail)).value(), 2u);
    EXPECT_EQ(std::vector<uint8_t>(tail, tail + 2), (std::vector<uint8_t>{6, 7}));
}

TEST(StreamingDrainPolicy, PendingProgressSelectsInterByteTimeoutForNewData)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{4, error::error_t::OK}, {2, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ScriptedCommitSink failing{4, {{1, error::error_t::TIMEOUT_ERROR}}};
    ASSERT_FALSE(rx.read(failing, 4).has_value());

    uint8_t bytes[5] = {};
    auto read        = rx.read(bytes, sizeof(bytes));
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), sizeof(bytes));
    EXPECT_EQ(std::vector<uint8_t>(bytes, bytes + 5), (std::vector<uint8_t>{1, 2, 3, 4, 5}));
    ASSERT_EQ(bus.read_timeouts.size(), 2u);
    EXPECT_EQ(bus.read_timeouts[0], 111u);
    EXPECT_EQ(bus.read_timeouts[1], 22u);
}

TEST(StreamingDrainPolicy, TransportResetDropsPendingFromOldStream)
{
    ScriptedStreamBus bus;
    bus.read_steps = {{4, error::error_t::OK}, {2, error::error_t::OK}};
    v2::uart::RxAccessor rx{bus, accessConfig()};
    ScriptedCommitSink failing{4, {{0, error::error_t::IO_ERROR}}};
    ASSERT_FALSE(rx.read(failing, 4).has_value());

    bus.simulateTransportReset();
    uint8_t fresh[2] = {};
    ASSERT_EQ(rx.read(fresh, sizeof(fresh)).value(), 2u);
    EXPECT_EQ(std::vector<uint8_t>(fresh, fresh + 2), (std::vector<uint8_t>{4, 5}));
    EXPECT_EQ(bus.read_timeouts.size(), 2u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
