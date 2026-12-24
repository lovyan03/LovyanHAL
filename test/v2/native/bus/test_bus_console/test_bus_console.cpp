// SPDX-License-Identifier: MIT
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "lhal/v2/hal/uart/bus_console.hpp"
#include "support/gtest_watchdog.hpp"

#if LHAL_FRAMEWORK_HAS_POSIX && !defined(_WIN32)

#include <unistd.h>

#include <array>
#include <cstdio>

namespace {

namespace uart = ::lhal::v2::uart;

struct ConsoleFiles {
    FILE* input  = nullptr;
    FILE* output = nullptr;
    int writer   = -1;

    bool open()
    {
        int fds[2] = {-1, -1};
        if (::pipe(fds) != 0) {
            return false;
        }
        input = ::fdopen(fds[0], "r");
        if (input == nullptr) {
            ::close(fds[0]);
            ::close(fds[1]);
            return false;
        }
        writer = fds[1];
        output = ::tmpfile();
        return output != nullptr;
    }

    ~ConsoleFiles()
    {
        if (input != nullptr) {
            ::fclose(input);
        }
        if (writer >= 0) {
            ::close(writer);
        }
        if (output != nullptr) {
            ::fclose(output);
        }
    }
};

TEST(BusConsolePosix, InjectedOutputReceivesAccessorWrites)
{
    ConsoleFiles files;
    ASSERT_TRUE(files.open());

    uart::Bus_console bus;
    ASSERT_TRUE(bus.init(files.input, files.output).has_value());
    const auto caps = bus.capabilities();
    EXPECT_EQ(bus.backendKind(), ::lhal::v2::types::backend_kind_t::Hardware);
    EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::HardwareBackend));
    EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::Transmit));
    EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::Receive));
    EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::FullDuplex));
    uart::TxAccessor tx{bus, uart::AccessConfig{}};

    constexpr std::array<uint8_t, 5> payload = {0x4D, 0x35, 0x48, 0x41, 0x4C};
    auto written                             = tx.write(payload.data(), payload.size());
    ASSERT_TRUE(written.has_value());
    ASSERT_EQ(written.value(), payload.size());

    ASSERT_EQ(::fseek(files.output, 0, SEEK_SET), 0);
    std::array<uint8_t, payload.size()> actual{};
    ASSERT_EQ(::fread(actual.data(), 1, actual.size(), files.output), actual.size());
    EXPECT_EQ(actual, payload);
}

TEST(BusConsolePosix, InjectedPipeSupportsReadableBytesAndAccessorReads)
{
    ConsoleFiles files;
    ASSERT_TRUE(files.open());

    uart::Bus_console bus;
    ASSERT_TRUE(bus.init(files.input, files.output).has_value());
    uart::AccessConfig config{};
    config.first_byte_timeout = lhal::v2::bus::WaitFor::ms(10);
    config.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(0);
    uart::RxAccessor rx{bus, config};

    constexpr std::array<uint8_t, 4> payload = {0x10, 0x20, 0x30, 0x40};
    ASSERT_EQ(::write(files.writer, payload.data(), payload.size()), static_cast<ssize_t>(payload.size()));

    auto readable = rx.readableBytes();
    ASSERT_TRUE(readable.has_value());
    EXPECT_EQ(readable.value(), payload.size());

    std::array<uint8_t, payload.size()> actual{};
    auto read = rx.read(actual.data(), actual.size());
    ASSERT_TRUE(read.has_value());
    ASSERT_EQ(read.value(), actual.size());
    EXPECT_EQ(actual, payload);

    readable = rx.readableBytes();
    ASSERT_TRUE(readable.has_value());
    EXPECT_EQ(readable.value(), 0u);
}

TEST(BusConsolePosix, InitRejectsNullStreamsWithoutBecomingUsable)
{
    ConsoleFiles files;
    ASSERT_TRUE(files.open());

    uart::Bus_console bus;
    auto invalid = bus.init(nullptr, files.output);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), ::lhal::v2::error::error_t::INVALID_ARGUMENT);

    uart::TxAccessor tx{bus, uart::AccessConfig{}};
    const uint8_t byte = 0x55;
    auto written       = tx.write(&byte, 1);
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), ::lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(BusConsolePosix, WriteErrorReportsIoErrorAndDoesNotPoisonLaterWrites)
{
    ConsoleFiles files;
    ASSERT_TRUE(files.open());

    // Open a FILE* backed by a writable fd, then temporarily close its fd via
    // dup2/close to force fwrite() to fail with ferror, then restore a valid fd
    // and verify a subsequent write succeeds without lingering ferror.
    int sink_pipe[2] = {-1, -1};
    ASSERT_EQ(::pipe(sink_pipe), 0);
    FILE* out = ::fdopen(sink_pipe[1], "w");
    ASSERT_NE(out, nullptr);
    ::setvbuf(out, nullptr, _IONBF, 0);

    uart::Bus_console bus;
    ASSERT_TRUE(bus.init(files.input, out).has_value());
    uart::TxAccessor tx{bus, uart::AccessConfig{}};

    // Close the underlying fd so fwrite() fails with EBADF (0 bytes, ferror set).
    const int saved_fd = ::dup(sink_pipe[1]);
    ASSERT_GE(saved_fd, 0);
    ASSERT_EQ(::close(sink_pipe[1]), 0);

    const uint8_t first = 0xAA;
    auto failed         = tx.write(&first, 1);
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), ::lhal::v2::error::error_t::IO_ERROR);
    EXPECT_EQ(::ferror(out), 0);

    // Restore the fd and verify a subsequent write succeeds cleanly.
    ASSERT_EQ(::dup2(saved_fd, sink_pipe[1]), sink_pipe[1]);
    ::close(saved_fd);

    const uint8_t second = 0x55;
    auto ok              = tx.write(&second, 1);
    ASSERT_TRUE(ok.has_value()) << ::lhal::v2::error::toString(ok.error());
    EXPECT_EQ(ok.value(), 1u);

    uint8_t received = 0;
    ASSERT_EQ(::read(sink_pipe[0], &received, 1), 1);
    EXPECT_EQ(received, second);

    (void)bus.close();
    ::fclose(out);
    ::close(sink_pipe[0]);
}

TEST(BusConsolePosix, BufferedWriteLostAtFlushIsReported)
{
    ConsoleFiles files;
    ASSERT_TRUE(files.open());
    int sink_pipe[2] = {-1, -1};
    ASSERT_EQ(::pipe(sink_pipe), 0);
    FILE* out = ::fdopen(sink_pipe[1], "w");
    ASSERT_NE(out, nullptr);
    ::setvbuf(out, nullptr, _IOFBF, 256);

    uart::Bus_console bus;
    ASSERT_TRUE(bus.init(files.input, out).has_value());
    uart::TxAccessor tx{bus, uart::AccessConfig{}};
    ASSERT_EQ(::close(sink_pipe[1]), 0);

    // fwrite() only fills the buffer here, so it succeeds; fflush() fails.
    const uint8_t data[3] = {1, 2, 3};
    auto lost             = tx.write(data, sizeof(data));
    ASSERT_FALSE(lost.has_value());
    EXPECT_EQ(lost.error(), ::lhal::v2::error::error_t::IO_ERROR);

    (void)bus.close();
    (void)::fclose(out);
    ::close(sink_pipe[0]);
}

}  // namespace

#endif

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
