// SPDX-License-Identifier: MIT
// Host tests of the unmodified Arduino UART backend on borrowed streams:
// byte waits, the wait for TX space, and TX completion at the end of an Access.
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>

#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#define ARDUINO            10819
#define ARDUINO_ARCH_ESP32 1
#include "lhal/v2/variants/frameworks/arduino/hal/uart/uart.inl"

#include <algorithm>
#include <deque>
#include <utility>
#include <vector>

namespace {
namespace bus    = lhal::v2::bus;
namespace error  = lhal::v2::error;
namespace native = lhal::v2::native;
namespace uart   = lhal::v2::uart;
using Bytes      = std::vector<uint8_t>;
using lhal_hostharness::nowMs;

template <class T>
error::error_t errorOf(const lhal::v2::result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

// Received bytes become readable at their virtual time; written bytes are
// kept together with the size of each write call.
template <class Base>
class ScriptedPort : public Base {
public:
    std::deque<std::pair<uint32_t, uint8_t>> incoming;
    Bytes sent;
    std::vector<size_t> write_sizes;
    unsigned flushes       = 0;
    bool closed            = false;
    uint32_t refuses_until = 0;  // write() takes nothing before this time

    void arrive(uint32_t after_ms, const Bytes& bytes)
    {
        for (const auto byte : bytes) incoming.emplace_back(nowMs + after_ms, byte);
    }
    int available() override
    {
        if (closed) return -1;
        return static_cast<int>(
            std::count_if(incoming.begin(), incoming.end(), [](const auto& entry) { return entry.first <= nowMs; }));
    }
    int read() override
    {
        if (available() <= 0) return -1;
        const uint8_t byte = incoming.front().second;
        incoming.pop_front();
        return byte;
    }
    int peek() override
    {
        return available() <= 0 ? -1 : incoming.front().second;
    }
    size_t write(uint8_t byte) override
    {
        return write(&byte, 1);
    }
    size_t write(const uint8_t* data, size_t size) override
    {
        write_sizes.push_back(size);
        if (nowMs < refuses_until) return 0;
        sent.insert(sent.end(), data, data + size);
        return size;
    }
    void flush() override
    {
        ++flushes;
    }
};

// Inherits the default availableForWrite(), like a TCP client or a file.
using PlainStream = ScriptedPort<::Stream>;

// Reports its free space.
template <class Base>
class ReportingPort : public ScriptedPort<Base> {
public:
    std::deque<std::pair<uint32_t, int>> room;  // free space from this time on

    void roomFrom(uint32_t after_ms, int bytes)
    {
        room.emplace_back(nowMs + after_ms, bytes);
    }
    int availableForWrite() override
    {
        while (room.size() > 1 && room[1].first <= nowMs) room.pop_front();
        return room.empty() ? 128 : std::max(0, room.front().second);
    }
    size_t write(const uint8_t* data, size_t size) override
    {
        availableForWrite();
        if (!room.empty()) room.front().second -= static_cast<int>(size);
        return ScriptedPort<Base>::write(data, size);
    }
};

class FakeSerial : public ReportingPort<::HardwareSerial> {
public:
    bool started = true;

    explicit operator bool() const override
    {
        return started;
    }
};

uart::AccessConfig waits(uint32_t first_ms, uint32_t inter_ms)
{
    uart::AccessConfig cfg;
    cfg.first_byte_timeout = bus::WaitFor::ms(first_ms);
    cfg.inter_byte_timeout = bus::WaitFor::ms(inter_ms);
    return cfg;
}

uart::AccessConfig writeWait(bus::Wait wait)
{
    uart::AccessConfig cfg;
    cfg.write_timeout = wait;
    return cfg;
}

const Bytes kMessage{10, 11, 12, 13, 14, 15, 16, 17, 18, 19};

class ArduinoUart : public ::testing::Test {
protected:
    FakeSerial serial;
    PlainStream stream;
    uart::Bus_arduino backend;

    void useSerial()
    {
        ASSERT_EQ(errorOf(backend.init(uart::BusConfig{}, native::borrowed<::HardwareSerial>(serial))),
                  error::error_t::OK);
    }
    void useStream()
    {
        ASSERT_EQ(errorOf(backend.init(uart::BusConfig{}, native::borrowed<::Stream>(stream))), error::error_t::OK);
    }
    Bytes readUpTo(const uart::AccessConfig& cfg, size_t len)
    {
        Bytes buffer(len);
        uart::RxAccessor rx{backend, cfg};
        auto received = rx.read(buffer.data(), len);
        EXPECT_TRUE(received.has_value()) << error::toString(received.error());
        buffer.resize(received.has_value() ? received.value() : 0);
        return buffer;
    }
    lhal::v2::result_t<size_t> send(const uart::AccessConfig& cfg)
    {
        uart::TxAccessor tx{backend, cfg};
        return tx.write(kMessage.data(), kMessage.size());
    }
};

TEST_F(ArduinoUart, ShortPacketEndsAfterTheInterByteWait)
{
    useSerial();
    const uint32_t start = nowMs;
    serial.arrive(7, {1, 2, 3});
    serial.arrive(17, {4});
    serial.arrive(60, {5});
    EXPECT_EQ(readUpTo(waits(1000, 20), 10), (Bytes{1, 2, 3, 4}));
    EXPECT_EQ(nowMs - start, 17u + 20u);
    EXPECT_EQ(readUpTo(waits(1000, 20), 1), (Bytes{5}));
}

TEST_F(ArduinoUart, SilenceIsAnEmptyReadAfterTheFirstByteWait)
{
    useSerial();
    const uint32_t start = nowMs;
    EXPECT_EQ(readUpTo(waits(50, 20), 4), Bytes{});
    EXPECT_EQ(nowMs - start, 50u);
}

// Arduino-ESP32's USB serial ports report -1 until they are started.
TEST_F(ArduinoUart, NegativeAvailableCountsAsNothingToRead)
{
    useStream();
    stream.closed = true;
    uart::RxAccessor rx{backend, waits(0, 0)};
    auto readable = rx.readableBytes();
    ASSERT_TRUE(readable.has_value()) << error::toString(readable.error());
    EXPECT_EQ(readable.value(), 0u);
    EXPECT_EQ(readUpTo(waits(0, 0), 4), Bytes{});
}

TEST_F(ArduinoUart, WriteNeverExceedsTheReportedSpace)
{
    useSerial();
    serial.roomFrom(0, 4);
    serial.roomFrom(5, 3);
    serial.roomFrom(9, 100);
    auto written = send(writeWait(bus::WaitFor::ms(50)));
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), kMessage.size());
    EXPECT_EQ(serial.sent, kMessage);
    EXPECT_EQ(serial.write_sizes, (std::vector<size_t>{4, 3, 3}));
}

TEST_F(ArduinoUart, FullBufferTimesOutAndAnAcceptedPrefixIsReported)
{
    useSerial();
    serial.roomFrom(0, 0);
    const uint32_t start = nowMs;
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(nowMs - start, 50u);
    EXPECT_TRUE(serial.sent.empty());

    serial.roomFrom(0, 4);
    auto partial = send(writeWait(bus::WaitFor::ms(50)));
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(partial.value(), 4u);
}

// The default availableForWrite() is 0 at all times. That means "not
// reported", so the data goes to the core's own write().
TEST_F(ArduinoUart, StreamThatDoesNotReportSpaceIsWrittenDirectly)
{
    useStream();
    const uint32_t start = nowMs;
    auto written         = send(writeWait(bus::WaitFor::ms(50)));
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), kMessage.size());
    EXPECT_EQ(stream.sent, kMessage);
    EXPECT_EQ(nowMs - start, 0u);
}

// Such a port may take nothing for a while (a USB serial port without its
// host): the write is tried again until write_timeout.
TEST_F(ArduinoUart, RefusedDirectWriteIsRetriedUntilTheTimeout)
{
    useStream();
    stream.refuses_until = nowMs + 5;
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::OK);
    EXPECT_EQ(stream.sent, kMessage);

    const uint32_t start = nowMs;
    stream.refuses_until = nowMs + 1000;
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(nowMs - start, 50u);
}

// A UART type that declares the query itself is known to report its space,
// also when its buffer is full of earlier output while it is lent.
TEST_F(ArduinoUart, SerialLentWithAFullBufferKeepsTheBoundedWait)
{
    serial.roomFrom(0, 0);
    useSerial();
    const uint32_t start = nowMs;
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(nowMs - start, 50u);
    EXPECT_TRUE(serial.write_sizes.empty());
}

#if !defined(LHAL_TEST_STREAM_WITHOUT_SPACE_QUERY)
// A plain Stream that was full when it was lent reports its space later; from
// then on a full buffer is a timeout again.
TEST_F(ArduinoUart, SpaceReportedLaterRestoresTheBoundedWait)
{
    ReportingPort<::Stream> port;
    port.roomFrom(0, 0);
    ASSERT_EQ(errorOf(backend.init(uart::BusConfig{}, native::borrowed<::Stream>(port))), error::error_t::OK);
    port.roomFrom(0, 100);
    ASSERT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::OK);
    port.roomFrom(0, 0);
    port.write_sizes.clear();
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitFor::ms(50)))), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(port.write_sizes.empty());
    EXPECT_EQ(errorOf(backend.close()), error::error_t::OK);
}
#endif

TEST_F(ArduinoUart, InfiniteWriteWaitLeavesTheWaitToTheCore)
{
    useSerial();
    serial.roomFrom(0, 0);
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitForever{}))), error::error_t::OK);
    EXPECT_EQ(serial.write_sizes, std::vector<size_t>{kMessage.size()});
}

TEST_F(ArduinoUart, InfiniteWriteWaitOutlastsARefusal)
{
    useStream();
    const uint32_t start = nowMs;
    stream.refuses_until = nowMs + 5;
    EXPECT_EQ(errorOf(send(writeWait(bus::WaitForever{}))), error::error_t::OK);
    EXPECT_EQ(stream.sent, kMessage);
    EXPECT_EQ(nowMs - start, 5u);
}

TEST_F(ArduinoUart, OnlyATxAccessFlushesAndOnlyAtItsEnd)
{
    useSerial();
    readUpTo(waits(0, 0), 1);
    EXPECT_EQ(serial.flushes, 0u);
    uart::TxAccessor tx{backend, uart::AccessConfig{}};
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
    EXPECT_EQ(serial.flushes, 0u);
    ASSERT_TRUE(tx.endAccess().has_value());
    EXPECT_EQ(serial.flushes, 1u);
}

TEST_F(ArduinoUart, SerialThatWasNotStartedIsRefused)
{
    serial.started = false;
    EXPECT_EQ(errorOf(backend.init(uart::BusConfig{}, native::borrowed<::HardwareSerial>(serial))),
              error::error_t::INVALID_STATE);
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
