// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Native gtest for the staged I2C backend seam (tier-A/B default
// implementations bridging to tier-B chunk hooks and the tier-C
// contiguous hook). Verifies the chunk protocol order, the cleanup
// guarantee, span zero-copy pass-through, prefix merge/split, and the
// short-transfer behavior of fragmented sources/sinks.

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
namespace i2c   = lhal::v2::i2c;
using lhal::v2::result_t;

//--------------------------------------------------------------------------
// Fakes

// Tier-C fake: implements only transferContiguousBackend (plus the close
// hook every concrete bus needs). Records exactly what the base default
// implementations hand over.
class ContiguousFakeBus : public i2c::IBus {
public:
    struct Call {
        std::vector<uint8_t> prefix_bytes;
        std::vector<uint8_t> tx_bytes;
        const uint8_t* prefix_ptr = nullptr;
        const uint8_t* tx_ptr     = nullptr;
        uint8_t* rx_ptr           = nullptr;
        size_t rx_len             = 0;
        bool all_empty            = false;
    };
    std::vector<Call> calls;
    error::error_t fail_with = error::error_t::OK;
    bool split               = false;
    uint8_t rx_seed          = 0xA0;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }
    bool splitPrefixSupportedBackend(void) const override
    {
        return split;
    }
    result_t<void> transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                             const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                             data::ConstDataSpan tx, data::DataSpan rx) override
    {
        auto result = [&]() -> result_t<void> {
            (void)desc;
            Call call;
            call.prefix_bytes.assign(prefix.data, prefix.data + prefix.size);
            call.tx_bytes.assign(tx.data, tx.data + tx.size);
            call.prefix_ptr = prefix.data;
            call.tx_ptr     = tx.data;
            call.rx_ptr     = rx.data;
            call.rx_len     = rx.size;
            call.all_empty  = (prefix.size == 0 && tx.size == 0 && rx.size == 0);
            for (size_t i = 0; i < rx.size; ++i) {
                rx.data[i] = static_cast<uint8_t>(rx_seed + i);
            }
            calls.push_back(std::move(call));
            if (error::isError(fail_with)) {
                return m5::stl::make_unexpected(fail_with);
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
};

// Tier-B fake: implements the chunk hooks and records the protocol as an
// event string, with per-hook failure injection.
class ChunkFakeBus : public i2c::IBus {
public:
    std::vector<std::string> events;
    std::vector<std::vector<uint8_t>> write_chunks;
    size_t begin_prefix_len = 0;
    size_t begin_tx_total   = 0;
    size_t begin_rx_total   = 0;
    size_t end_calls        = 0;
    bool end_aborted        = false;  // aborted flag observed by the last end call

    error::error_t fail_begin = error::error_t::OK;
    error::error_t fail_write = error::error_t::OK;  // fires on write chunk #fail_write_at
    size_t fail_write_at      = 0;
    error::error_t fail_read  = error::error_t::OK;
    error::error_t fail_end   = error::error_t::OK;
    uint8_t rx_seed           = 0x50;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }
    result_t<void> beginTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&, const i2c::TransferDesc& desc,
                                        size_t tx_total, size_t rx_total) override
    {
        events.push_back("begin");
        begin_prefix_len = desc.prefix_len;
        begin_tx_total   = tx_total;
        begin_rx_total   = rx_total;
        if (error::isError(fail_begin)) {
            return m5::stl::make_unexpected(fail_begin);
        }
        return {};
    }
    result_t<void> writeChunkBackend(bus::OperationContext<i2c::MasterAccessConfig>&,
                                     data::ConstDataSpan chunk) override
    {
        events.push_back("write");
        write_chunks.emplace_back(chunk.data, chunk.data + chunk.size);
        if (error::isError(fail_write) && write_chunks.size() == fail_write_at) {
            return m5::stl::make_unexpected(fail_write);
        }
        return {};
    }
    result_t<void> readChunkBackend(bus::OperationContext<i2c::MasterAccessConfig>&, data::DataSpan chunk) override
    {
        events.push_back("read");
        for (size_t i = 0; i < chunk.size; ++i) {
            chunk.data[i] = static_cast<uint8_t>(rx_seed + i);
        }
        if (error::isError(fail_read)) {
            return m5::stl::make_unexpected(fail_read);
        }
        return {};
    }
    result_t<void> endTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context, bool aborted) override
    {
        auto result = [&]() -> result_t<void> {
            events.push_back("end");
            ++end_calls;
            end_aborted = aborted;
            if (error::isError(fail_end)) {
                return m5::stl::make_unexpected(fail_end);
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
};

// A bus that implements no transfer tier at all: the default chain must
// end in tier C's UNSUPPORTED.
class HollowFakeBus : public i2c::IBus {
protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }
};

//--------------------------------------------------------------------------
// Data helpers

// Source that lends its content in fixed-size chunks (forces the staging
// path of the tier-B defaults).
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

private:
    const uint8_t* _bytes;
    size_t _len;
    size_t _chunk;
    size_t _pos = 0;
};

// Sink that lends at most `lend` bytes per reserve (short lend -> the
// base must truncate the wire read instead of over-reading).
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
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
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
        return m5::stl::make_unexpected(error::error_t::IO_ERROR);
    }
    bool closed() const override
    {
        return false;
    }

private:
    uint8_t _buffer[16] = {};
};

i2c::MasterAccessConfig accessConfig(void)
{
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x42;
    return cfg;
}

//--------------------------------------------------------------------------
// Tier-C fake: zero-copy, merge, split, probe, short transfers

TEST(I2cSeamContiguous, SpanWritePassesCallerBufferZeroCopy)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(written)), sizeof(payload));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    EXPECT_EQ(call.prefix_bytes.size(), 0u);
    EXPECT_EQ(call.tx_ptr, payload);  // zero-copy contract: no staging copy
    EXPECT_EQ(call.tx_bytes, std::vector<uint8_t>(payload, payload + sizeof(payload)));
    EXPECT_EQ(call.rx_len, 0u);
}

TEST(I2cSeamContiguous, RegisterWriteMergesPrefixIntoOneBuffer)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0xAA, 0xBB, 0xCC};

    auto written = dev.writeRegister(0x10, payload, sizeof(payload));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(written)), sizeof(payload));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    EXPECT_EQ(call.prefix_bytes.size(), 0u);  // merged: prefix arrives inside tx
    const std::vector<uint8_t> expected{0x10, 0xAA, 0xBB, 0xCC};
    EXPECT_EQ(call.tx_bytes, expected);
    EXPECT_NE(call.tx_ptr, payload);  // staged copy, not the caller buffer
}

TEST(I2cSeamContiguous, SplitCapableBackendGetsPrefixAndPayloadSeparately)
{
    ContiguousFakeBus fake;
    fake.split = true;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0xAA, 0xBB, 0xCC};

    auto written = dev.writeRegister(0x10, payload, sizeof(payload));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(written));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    const std::vector<uint8_t> expected_prefix{0x10};
    EXPECT_EQ(call.prefix_bytes, expected_prefix);
    EXPECT_EQ(call.tx_ptr, payload);  // split keeps the payload zero-copy
    EXPECT_EQ(call.tx_bytes, std::vector<uint8_t>(payload, payload + sizeof(payload)));
}

TEST(I2cSeamContiguous, SpanReadPassesCallerBufferZeroCopy)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    uint8_t buffer[4] = {};

    auto read = dev.read(buffer, sizeof(buffer));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(read)), sizeof(buffer));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    EXPECT_EQ(call.rx_ptr, buffer);  // zero-copy contract on the rx side
    EXPECT_EQ(call.rx_len, sizeof(buffer));
    for (size_t i = 0; i < sizeof(buffer); ++i) {
        EXPECT_EQ(buffer[i], static_cast<uint8_t>(fake.rx_seed + i));
    }
}

TEST(I2cSeamContiguous, RegisterReadIsOneCallWithPrefixAsTx)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    uint8_t buffer[2] = {};

    auto read = dev.readRegister(0x7E, buffer, sizeof(buffer));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(read)), sizeof(buffer));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    const std::vector<uint8_t> expected_tx{0x7E};  // prefix-only write phase, no copy needed
    EXPECT_EQ(call.tx_bytes, expected_tx);
    EXPECT_EQ(call.rx_ptr, buffer);
    EXPECT_EQ(call.rx_len, sizeof(buffer));
}

TEST(I2cSeamContiguous, ProbeReachesBackendAllEmpty)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};

    auto probed = dev.probe();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(probed));

    ASSERT_EQ(fake.calls.size(), 1u);
    EXPECT_TRUE(fake.calls.front().all_empty);
}

TEST(I2cSeamContiguous, FragmentedSourceIsStagedContiguously)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, sizeof(payload));
    ASSERT_TRUE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(written)), sizeof(payload));

    ASSERT_EQ(fake.calls.size(), 1u);
    const auto& call = fake.calls.front();
    EXPECT_EQ(call.tx_bytes, std::vector<uint8_t>(payload, payload + sizeof(payload)));
    EXPECT_NE(call.tx_ptr, payload);  // staged: chunks were copied contiguous
}

TEST(I2cSeamContiguous, ShortSourceTruncatesTotals)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {9, 8, 7};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, 10);  // upper bound larger than the source
    ASSERT_TRUE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(written)), sizeof(payload));

    ASSERT_EQ(fake.calls.size(), 1u);
    EXPECT_EQ(fake.calls.front().tx_bytes.size(), sizeof(payload));
}

TEST(I2cSeamContiguous, ShortLendingSinkTruncatesWireRead)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    ShortLendSink sink{2};

    auto read = dev.read(sink, 5);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(read)), 2u);  // truncate, never over-read the device

    ASSERT_EQ(fake.calls.size(), 1u);
    EXPECT_EQ(fake.calls.front().rx_len, 2u);
    EXPECT_EQ(sink._committed, 2u);
}

TEST(I2cSeamContiguous, ZeroLendingSinkDegradesToWriteOnly)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    ShortLendSink sink{0};
    const uint8_t payload[] = {0x5A};
    ChunkedSource source{payload, sizeof(payload), 1};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(i2c::TransferDesc{}, &source, sizeof(payload), &sink, 4);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(totals));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(totals)->tx, sizeof(payload));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(totals)->rx, 0u);

    ASSERT_EQ(fake.calls.size(), 1u);
    EXPECT_EQ(fake.calls.front().rx_len, 0u);           // no read phase
    EXPECT_EQ(fake.calls.front().tx_bytes.size(), 1u);  // write phase still hit the wire
}

TEST(I2cSeamContiguous, PureReadZeroLendEmitsNothing)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    ShortLendSink sink{0};

    auto read = dev.read(sink, 4);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ((*m5hal_test_support::resultValuePointer(read)), 0u);
    // A declared read whose sink lends nothing must not morph into a
    // probe: tier C is never called, nothing reaches the wire.
    EXPECT_EQ(fake.calls.size(), 0u);
}

TEST(I2cSeamContiguous, DeclaredWriteWithEmptySourceStillProbes)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0x00};
    ChunkedSource source{payload, 0, 1};  // declared tx, immediately EOF

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(i2c::TransferDesc{}, &source, 3, nullptr, 0);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(totals));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(totals)->tx, 0u);

    // Parity with the pre-seam backends: a declared write that yields no
    // bytes and has no read phase degrades to the probe wire shape.
    ASSERT_EQ(fake.calls.size(), 1u);
    EXPECT_TRUE(fake.calls.front().all_empty);
}

TEST(I2cSeamContiguous, BackendErrorPropagates)
{
    ContiguousFakeBus fake;
    fake.fail_with = error::error_t::I2C_NO_ACK;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0x01};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultOperation(written), error::error_t::I2C_NO_ACK);
}

TEST(I2cSeamContiguous, HollowBusReportsUnsupported)
{
    HollowFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0x01};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultOperation(written), error::error_t::UNSUPPORTED);
}

TEST(I2cSeamContiguous, StalledSourceErrorsWithoutTouchingWire)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1, 2};
    StallingSource source{payload, sizeof(payload)};  // stalls after 2 of 5 bytes

    auto written = dev.write(source, 5);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultOperation(written), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(fake.calls.size(), 0u);  // the truncated payload never reaches the wire
}

TEST(I2cSeamContiguous, SinkReserveErrorAbortsBeforeWire)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {0x33};
    ChunkedSource source{payload, sizeof(payload), 1};
    FailingReserveSink sink;

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(i2c::TransferDesc{}, &source, sizeof(payload), &sink, 4);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(totals));
    EXPECT_EQ(m5hal_test_support::resultOperation(totals), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.calls.size(), 0u);  // aborted before tier C ran
}

TEST(I2cSeamContiguous, SinkCommitErrorPropagatesAfterWire)
{
    ContiguousFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    FailingCommitSink sink;

    auto read = dev.read(sink, 4);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ(m5hal_test_support::resultOperation(read), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.calls.size(), 1u);  // the wire read did happen; the sink failed after
}

//--------------------------------------------------------------------------
// Tier-B fake: protocol order and the cleanup guarantee

TEST(I2cSeamChunk, ProtocolOrderIsBeginWritesReadEnd)
{
    ChunkFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    ChunkedSource source{payload, sizeof(payload), 2};
    ShortLendSink sink{4};

    bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(i2c::TransferDesc{uint8_t{0x20}}, &source, sizeof(payload), &sink, 4);
    ASSERT_TRUE(m5hal_test_support::resultCompleted(totals));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(totals)->tx, sizeof(payload));
    EXPECT_EQ(m5hal_test_support::resultValuePointer(totals)->rx, 4u);

    const std::vector<std::string> expected{"begin", "write", "write", "write", "read", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_FALSE(fake.end_aborted);
    EXPECT_EQ(fake.begin_prefix_len, 1u);
    EXPECT_EQ(fake.begin_tx_total, sizeof(payload));
    EXPECT_EQ(fake.begin_rx_total, 4u);
    ASSERT_EQ(fake.write_chunks.size(), 3u);
    EXPECT_EQ(fake.write_chunks[0], (std::vector<uint8_t>{1, 2}));
    EXPECT_EQ(fake.write_chunks[1], (std::vector<uint8_t>{3, 4}));
    EXPECT_EQ(fake.write_chunks[2], (std::vector<uint8_t>{5}));
    for (size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(sink._buffer[i], static_cast<uint8_t>(fake.rx_seed + i));
    }
}

TEST(I2cSeamChunk, WriteErrorStillRunsEndOnceAndWins)
{
    ChunkFakeBus fake;
    fake.fail_write    = error::error_t::I2C_NO_ACK;
    fake.fail_write_at = 2;
    fake.fail_end      = error::error_t::IO_ERROR;  // must NOT mask the first error
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    ChunkedSource source{payload, sizeof(payload), 2};

    auto written = dev.write(source, sizeof(payload));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultError(written), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);

    const std::vector<std::string> expected{"begin", "write", "write", "end"};
    EXPECT_EQ(fake.events, expected);
}

TEST(I2cSeamChunk, ReadErrorStillRunsEnd)
{
    ChunkFakeBus fake;
    fake.fail_read = error::error_t::TIMEOUT_ERROR;
    i2c::MasterAccessor dev{fake, accessConfig()};
    ShortLendSink sink{4};

    auto read = dev.read(sink, 4);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(read));
    EXPECT_EQ(m5hal_test_support::resultError(read), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(fake.end_calls, 1u);
}

TEST(I2cSeamChunk, BeginErrorSkipsEnd)
{
    ChunkFakeBus fake;
    fake.fail_begin = error::error_t::I2C_BUS_ERROR;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultError(written), error::error_t::I2C_BUS_ERROR);
    EXPECT_EQ(fake.end_calls, 0u);
    const std::vector<std::string> expected{"begin"};
    EXPECT_EQ(fake.events, expected);
}

TEST(I2cSeamChunk, EndErrorSurfacesWhenBodySucceeds)
{
    ChunkFakeBus fake;
    fake.fail_end = error::error_t::IO_ERROR;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1};

    auto written = dev.write(payload, sizeof(payload));
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultError(written), error::error_t::IO_ERROR);
    EXPECT_EQ(fake.end_calls, 1u);
}

TEST(I2cSeamChunk, StalledSourceStillRunsEnd)
{
    ChunkFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};
    const uint8_t payload[] = {1, 2};
    StallingSource source{payload, sizeof(payload)};

    auto written = dev.write(source, 5);
    ASSERT_FALSE(m5hal_test_support::resultCompleted(written));
    EXPECT_EQ(m5hal_test_support::resultError(written), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(fake.end_calls, 1u);
    EXPECT_TRUE(fake.end_aborted);  // a stalled abort must not read as a probe
    const std::vector<std::string> expected{"begin", "write", "end"};
    EXPECT_EQ(fake.events, expected);
}

TEST(I2cSeamChunk, ProbeIsBeginEndOnly)
{
    ChunkFakeBus fake;
    i2c::MasterAccessor dev{fake, accessConfig()};

    auto probed = dev.probe();
    ASSERT_TRUE(m5hal_test_support::resultCompleted(probed));

    const std::vector<std::string> expected{"begin", "end"};
    EXPECT_EQ(fake.events, expected);
    EXPECT_FALSE(fake.end_aborted);  // a real probe ends un-aborted
    EXPECT_EQ(fake.begin_tx_total, 0u);
    EXPECT_EQ(fake.begin_rx_total, 0u);
    EXPECT_EQ(fake.begin_prefix_len, 0u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

TEST(I2cSeamEnding, CustomChunksKeepUnknownAndNeverCauseAnExtraProbe)
{
    class CustomChunks : public i2c::IBus {
    public:
        unsigned chunks     = 0;
        unsigned contiguous = 0;

    protected:
        result_t<void> writeChunkBackend(bus::OperationContext<i2c::MasterAccessConfig>&, data::ConstDataSpan) override
        {
            ++chunks;
            return {};
        }
        result_t<void> readChunkBackend(bus::OperationContext<i2c::MasterAccessConfig>&, data::DataSpan span) override
        {
            ++chunks;
            if (span.size) span.data[0] = 0x42;
            return {};
        }
        result_t<void> transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>&,
                                                 const i2c::TransferDesc&, data::ConstDataSpan, data::ConstDataSpan,
                                                 data::DataSpan) override
        {
            ++contiguous;
            return {};
        }
    } backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    uint8_t value = 0x11;
    auto written  = accessor.write(&value, 1);
    EXPECT_EQ(m5hal_test_support::resultOperation(written), error::error_t::OK);
    auto read = accessor.read(&value, 1);
    EXPECT_EQ(m5hal_test_support::resultOperation(read), error::error_t::OK);
    EXPECT_EQ(value, 0x42);
    EXPECT_EQ(backend.chunks, 2u);
    EXPECT_EQ(backend.contiguous, 0u);
}
