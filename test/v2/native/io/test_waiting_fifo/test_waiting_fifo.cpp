// SPDX-License-Identifier: MIT
//
// data::WaitingFIFO: waiting on both ends, the deadline, how each end learns
// that the other one is gone, and reuse for the next stream.
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include <lhal/v2/hal/data/waiting_fifo.hpp>
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>

namespace {
using lhal::v2::data::WaitingFIFO;
using lhal::v2::error::error_t;
using Clock = std::chrono::steady_clock;

constexpr uint32_t kLong = 20000u;  // Never expected to expire.

long elapsedMs(Clock::time_point since)
{
    return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - since).count());
}

void pause(int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds{ms});
}

uint8_t patternAt(size_t i)
{
    return static_cast<uint8_t>(i * 7u + i / 251u + 3u);
}

TEST(WaitingFIFO, CarriesEveryByteThroughATinyBuffer)
{
    constexpr size_t kTotal = 20000u;
    uint8_t buf[7];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    std::thread producer{[&] {
        auto out = fifo.writer();
        uint8_t chunk[13];
        for (size_t done = 0; done < kTotal;) {
            const size_t n = std::min(sizeof(chunk), kTotal - done);
            for (size_t i = 0; i < n; ++i) chunk[i] = patternAt(done + i);
            ASSERT_TRUE(out.write(chunk, n).has_value());
            done += n;
        }
        out.close();
    }};
    auto in     = fifo.reader();
    size_t seen = 0;
    size_t bad  = 0;
    for (;;) {
        auto span = in.peek(5);
        ASSERT_TRUE(span.has_value());
        if (span->empty()) break;
        ASSERT_LE(span->size, 5u);
        for (size_t i = 0; i < span->size; ++i) bad += (span->data[i] != patternAt(seen + i));
        ASSERT_TRUE(in.advance(span->size).has_value());
        seen += span->size;
    }
    producer.join();
    EXPECT_EQ(seen, kTotal);
    EXPECT_EQ(bad, 0u);
    EXPECT_TRUE(in.eof());
}

TEST(WaitingFIFO, EmptyPeekTimesOutAndCanBeRetried)
{
    uint8_t buf[8];
    WaitingFIFO fifo{buf, sizeof(buf), 50u};
    auto out         = fifo.writer();
    auto in          = fifo.reader();
    const auto start = Clock::now();
    auto span        = in.peek(1);
    ASSERT_FALSE(span.has_value());
    EXPECT_EQ(span.error(), error_t::TIMEOUT_ERROR);
    EXPECT_GE(elapsedMs(start), 45);
    EXPECT_FALSE(in.eof());

    ASSERT_TRUE(out.write("ab", 2).has_value());
    span = in.peek(8);
    ASSERT_TRUE(span.has_value());
    EXPECT_EQ(span->size, 2u);
}

TEST(WaitingFIFO, FullReserveTimesOut)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), 50u};
    auto out = fifo.writer();
    auto in  = fifo.reader();
    ASSERT_TRUE(out.write("abcd", 4).has_value());
    const auto start = Clock::now();
    auto space       = out.reserve(1);
    ASSERT_FALSE(space.has_value());
    EXPECT_EQ(space.error(), error_t::TIMEOUT_ERROR);
    EXPECT_GE(elapsedMs(start), 45);
    EXPECT_FALSE(out.closed());
}

TEST(WaitingFIFO, StaleNotificationDoesNotEndTheWaitEarly)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), 200u};
    {
        // close() always notifies, which leaves one latched for the next stream.
        auto out = fifo.writer();
        auto in  = fifo.reader();
    }
    auto in          = fifo.reader();
    const auto start = Clock::now();
    auto span        = in.peek(1);
    const long took  = elapsedMs(start);
    ASSERT_FALSE(span.has_value());
    EXPECT_EQ(span.error(), error_t::TIMEOUT_ERROR);
    EXPECT_GE(took, 190);
    EXPECT_LT(took, 5000);
}

TEST(WaitingFIFO, ZeroTimeoutDoesNotWait)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), 0u};
    auto out  = fifo.writer();
    auto in   = fifo.reader();
    auto span = in.peek(1);
    ASSERT_FALSE(span.has_value());
    EXPECT_EQ(span.error(), error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(out.write("a", 1).has_value());
    EXPECT_TRUE(in.peek(1).has_value());
}

TEST(WaitingFIFO, CloseLetsTheReaderDrainThenEnds)
{
    uint8_t buf[8];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    auto out = fifo.writer();
    auto in  = fifo.reader();
    ASSERT_TRUE(out.write("abc", 3).has_value());
    out.close();
    EXPECT_EQ(out.write("d", 1).error(), error_t::CLOSED);
    EXPECT_TRUE(in.closed());
    EXPECT_FALSE(in.eof());
    auto span = in.peek(8);
    ASSERT_TRUE(span.has_value());
    ASSERT_EQ(span->size, 3u);
    EXPECT_EQ(std::memcmp(span->data, "abc", 3), 0);
    ASSERT_TRUE(in.advance(3).has_value());
    EXPECT_TRUE(in.eof());
    span = in.peek(8);
    ASSERT_TRUE(span.has_value());
    EXPECT_TRUE(span->empty());
}

TEST(WaitingFIFO, CloseWakesAWaitingReader)
{
    uint8_t buf[8];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    auto in  = fifo.reader();
    auto out = fifo.writer();  // Outlives the wait: only close() may wake it.
    std::thread producer{[&] {
        pause(30);
        out.close();
    }};
    const auto start = Clock::now();
    auto span        = in.peek(1);
    ASSERT_TRUE(span.has_value());
    EXPECT_TRUE(span->empty());
    EXPECT_TRUE(in.eof());
    EXPECT_LT(elapsedMs(start), 5000);
    producer.join();
}

TEST(WaitingFIFO, DestroyingTheReaderWakesAWaitingWriter)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    std::atomic<int> result{0};
    const auto start = Clock::now();
    std::thread producer;
    {
        auto in  = fifo.reader();
        producer = std::thread{[&] {
            auto out    = fifo.writer();
            auto status = out.write("abcdefgh", 8);
            result.store(status.has_value() ? 1 : static_cast<int>(status.error()));
        }};
        ASSERT_TRUE(in.peek(1).has_value());
        pause(30);
    }
    producer.join();
    EXPECT_EQ(result.load(), static_cast<int>(error_t::CLOSED));
    EXPECT_LT(elapsedMs(start), 5000);
}

TEST(WaitingFIFO, CommitAfterTheReaderIsGoneIsRefused)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    auto out = fifo.writer();
    {
        auto in = fifo.reader();
        ASSERT_TRUE(out.reserve(2).has_value());
    }
    EXPECT_EQ(out.commit(2).error(), error_t::CLOSED);
    EXPECT_EQ(out.partialCommitAccepted(), 0u);
    EXPECT_FALSE(out.commitNeverFails());
    EXPECT_TRUE(out.closed());
}

TEST(WaitingFIFO, AbortWakesBothEnds)
{
    uint8_t buf[4];
    for (const bool reading : {true, false}) {
        SCOPED_TRACE(reading);
        WaitingFIFO fifo{buf, sizeof(buf), kLong};
        auto out = fifo.writer();
        auto in  = fifo.reader();
        if (!reading) {
            ASSERT_TRUE(out.write("abcd", 4).has_value());
        }
        std::thread other{[&] {
            pause(30);
            fifo.abort();
        }};
        const auto start  = Clock::now();
        const auto status = reading ? in.peek(1).error() : out.reserve(1).error();
        const long took   = elapsedMs(start);
        other.join();
        EXPECT_EQ(status, error_t::CLOSED);
        EXPECT_LT(took, 5000);
        EXPECT_EQ(in.peek(1).error(), error_t::CLOSED);
        EXPECT_EQ(in.advance(0).error(), error_t::CLOSED);
        EXPECT_EQ(out.reserve(1).error(), error_t::CLOSED);
        EXPECT_FALSE(in.eof());  // An abort is not an end.
        EXPECT_FALSE(in.closed());
    }
}

TEST(WaitingFIFO, OneEndOfEachKindPerStreamThenReusable)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), 20u};
    {
        auto in = fifo.reader();
        {
            auto out    = fifo.writer();
            auto second = fifo.writer();
            EXPECT_EQ(second.reserve(1).error(), error_t::INVALID_STATE);
            EXPECT_EQ(second.commit(0).error(), error_t::INVALID_STATE);
            EXPECT_TRUE(second.closed());
            ASSERT_TRUE(out.write("ab", 2).has_value());
        }
        // The first Writer is gone, but its stream is still being read.
        auto late = fifo.writer();
        EXPECT_EQ(late.reserve(1).error(), error_t::INVALID_STATE);
        auto second = fifo.reader();
        EXPECT_EQ(second.peek(1).error(), error_t::INVALID_STATE);
        EXPECT_EQ(second.advance(0).error(), error_t::INVALID_STATE);
        EXPECT_FALSE(second.eof());
        ASSERT_TRUE(in.peek(1).has_value());
        fifo.abort();
    }
    fifo.abort();  // No stream: must not poison the next one.
    auto out = fifo.writer();
    auto in  = fifo.reader();
    ASSERT_TRUE(out.write("wxyz", 4).has_value());
    auto span = in.peek(8);
    ASSERT_TRUE(span.has_value());
    ASSERT_EQ(span->size, 4u);
    EXPECT_EQ(std::memcmp(span->data, "wxyz", 4), 0);
}

TEST(WaitingFIFO, RejectsUnusableSettingsAndOversizedSteps)
{
    uint8_t buf[4];
    WaitingFIFO none{nullptr, 4u, 10u};
    EXPECT_EQ(none.reader().peek(1).error(), error_t::INVALID_ARGUMENT);
    EXPECT_EQ(none.reader().advance(0).error(), error_t::INVALID_STATE);  // Taken above.
    WaitingFIFO empty{buf, 0u, 10u};
    {
        auto out = empty.writer();
        auto in  = empty.reader();
        EXPECT_EQ(out.commit(0).error(), error_t::INVALID_ARGUMENT);
        EXPECT_EQ(in.advance(0).error(), error_t::INVALID_ARGUMENT);
    }
    EXPECT_EQ(empty.writer().reserve(1).error(), error_t::INVALID_ARGUMENT);
    WaitingFIFO forever{buf, sizeof(buf), lhal::v2::types::TIMEOUT_FOREVER};
    EXPECT_EQ(forever.reader().peek(1).error(), error_t::INVALID_ARGUMENT);

    WaitingFIFO fifo{buf, sizeof(buf), 10u};
    auto out = fifo.writer();
    auto in  = fifo.reader();
    EXPECT_EQ(out.commit(1).error(), error_t::BUFFER_OVERFLOW);
    ASSERT_TRUE(out.write("ab", 2).has_value());
    EXPECT_EQ(in.advance(3).error(), error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(in.advance(2).has_value());
}

TEST(WaitingFIFO, LeavingWithoutCloseIsACutStream)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), kLong};
    auto in = fifo.reader();
    std::thread producer{[&] {
        auto out = fifo.writer();
        ASSERT_TRUE(out.write("ab", 2).has_value());
        pause(30);
    }};
    auto span = in.peek(8);
    ASSERT_TRUE(span.has_value());
    EXPECT_EQ(span->size, 2u);  // What was written is still delivered.
    ASSERT_TRUE(in.advance(2).has_value());
    const auto start = Clock::now();
    EXPECT_EQ(in.peek(1).error(), error_t::BUFFER_UNDERFLOW);
    EXPECT_LT(elapsedMs(start), 5000);
    EXPECT_FALSE(in.eof());  // A loop on eof() must reach the error.
    EXPECT_FALSE(in.closed());
    producer.join();
}

TEST(WaitingFIFO, TotalEndsTheStreamWithoutClose)
{
    uint8_t buf[4];
    WaitingFIFO fifo{buf, sizeof(buf), kLong, 6u};
    for (int stream = 0; stream < 2; ++stream) {  // It applies to each stream.
        auto in = fifo.reader();
        {
            auto out = fifo.writer();
            ASSERT_TRUE(out.write("abcd", 4).has_value());
            EXPECT_FALSE(in.closed());
            ASSERT_TRUE(in.advance(4).has_value());
            auto space = out.reserve(4);
            ASSERT_TRUE(space.has_value());
            EXPECT_EQ(space->size, 2u);  // Only what is left of the total.
            ASSERT_TRUE(out.commit(2).has_value());
            EXPECT_EQ(out.write("x", 1).error(), error_t::BUFFER_OVERFLOW);
            EXPECT_TRUE(out.closed());
            EXPECT_TRUE(in.closed());
            EXPECT_FALSE(in.eof());
        }
        ASSERT_TRUE(in.advance(2).has_value());
        auto span = in.peek(1);
        ASSERT_TRUE(span.has_value());
        EXPECT_TRUE(span->empty());
        EXPECT_TRUE(in.eof());
    }
}

TEST(WaitingFIFO, CloseBeforeTheTotalIsANormalEndButLeavingIsNot)
{
    uint8_t buf[4];
    for (const bool close : {true, false}) {
        WaitingFIFO fifo{buf, sizeof(buf), kLong, 3u};
        auto in = fifo.reader();
        {
            auto out = fifo.writer();
            ASSERT_TRUE(out.write("ab", 2).has_value());
            if (close) out.close();
        }
        ASSERT_TRUE(in.advance(2).has_value());
        auto span = in.peek(1);
        EXPECT_EQ(span.has_value(), close);
        if (!close) {
            EXPECT_EQ(span.error(), error_t::BUFFER_UNDERFLOW);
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
