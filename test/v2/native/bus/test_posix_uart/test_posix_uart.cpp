// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
//
// Host POSIX UART variant round-trip test. Uses a pseudo-terminal (pty) as a
// loopback "serial cable": the test owns the master end, the lhal posix UART
// Bus opens the managed slave path, and bytes are exchanged both ways.
// Borrowed-descriptor tests configure the descriptor before acquisition.
//
// A pty (not socketpair) is required because the variant configures the line
// via termios (tcsetattr), which only succeeds on a tty. We open the pty with
// the portable POSIX primitives (posix_openpt/grantpt/unlockpt/ptsname) rather
// than openpty(3) so the test links without -lutil on both macOS and Linux.

#include <LovyanHAL.hpp>
#include <LovyanHAL_remote.hpp>
#include <lhal/v2/variants/frameworks/posix/hal/uart/write_drain.hpp>
#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <csignal>

#if LHAL_FRAMEWORK_HAS_POSIX

#include <fcntl.h>
#include <stdlib.h>
#include <sys/select.h>
#include <termios.h>  // for the B<rate> baud constants checked in AcceptsHighBaudRates
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <future>
#include <thread>
#include <type_traits>
#include <vector>

using ::lhal::v2::result_t;

namespace {

namespace uart         = ::lhal::v2::uart;
namespace data         = ::lhal::v2::data;
namespace error        = ::lhal::v2::error;
namespace remote       = ::lhal::v2::remote;
namespace native       = ::lhal::v2::native;
namespace v2           = ::lhal::v2;
namespace posix_detail = ::lhal::v2::uart::posix_detail;

error::error_t initBorrowed(uart::Bus_posix& bus, int fd)
{
    uart::NativeFd native_fd{fd};
    auto initialized = bus.init(uart::BusConfig{}, native::borrowed(native_fd));
    return initialized.has_value() ? error::error_t::OK : initialized.error();
}

error::error_t initManaged(uart::Bus_posix& bus, const char* path, uart::NativeOptions options = {})
{
    auto initialized = bus.init(uart::BusConfig{}, native::managed(uart::NativePath{path}, options));
    return initialized.has_value() ? error::error_t::OK : initialized.error();
}

// Block until fd is readable for up to timeout_ms. Returns true if readable.
bool waitReadable(int fd, uint32_t timeout_ms)
{
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd, &fds);
    struct timeval tv;
    tv.tv_sec  = static_cast<time_t>(timeout_ms / 1000);
    tv.tv_usec = static_cast<suseconds_t>((timeout_ms % 1000) * 1000);
    return ::select(fd + 1, &fds, nullptr, nullptr, &tv) > 0;
}

// RAII pty pair: master kept by the test, slave handed to the Bus.
struct PtyPair {
    int master = -1;
    int slave  = -1;

    bool open()
    {
        master = ::posix_openpt(O_RDWR | O_NOCTTY);
        if (master < 0) {
            return false;
        }
        if (::grantpt(master) != 0 || ::unlockpt(master) != 0) {
            return false;
        }
        const char* name = ::ptsname(master);
        if (name == nullptr) {
            return false;
        }
        slave = ::open(name, O_RDWR | O_NOCTTY);
        return slave >= 0;
    }

    bool prepareBorrowed() const
    {
        struct termios settings {};
        if (::tcgetattr(slave, &settings) != 0) return false;
        ::cfmakeraw(&settings);
        settings.c_cc[VMIN]  = 0;
        settings.c_cc[VTIME] = 0;
        const int flags      = ::fcntl(slave, F_GETFL);
        return flags >= 0 && ::tcsetattr(slave, TCSANOW, &settings) == 0 &&
               ::fcntl(slave, F_SETFL, flags | O_NONBLOCK) == 0;
    }

    ~PtyPair()
    {
        if (slave >= 0) {
            ::close(slave);
        }
        if (master >= 0) {
            ::close(master);
        }
    }
};

// Deterministic seam for PTY TX backpressure: the first kernel-facing write
// accepts only a prefix, and the next one accepts the remaining span.
class ShortWritePosixBus : public uart::Bus_posix {
public:
    std::vector<std::vector<uint8_t>> attempts;
    std::vector<uint8_t> accepted;
    std::vector<uint32_t> attempt_speeds;

protected:
    result_t<size_t> rawWrite(const uint8_t* data, size_t len, uint32_t) override
    {
        attempts.emplace_back(data, data + len);
        struct termios tio;
        attempt_speeds.push_back(::tcgetattr(nativeHandle(), &tio) == 0 ? static_cast<uint32_t>(::cfgetospeed(&tio))
                                                                        : UINT32_MAX);
        const size_t count = attempts.size() == 1   ? std::min<size_t>(2, len)
                             : attempts.size() == 2 ? std::min<size_t>(1, len)
                                                    : len;
        accepted.insert(accepted.end(), data, data + count);
        return count;
    }
};

uart::AccessConfig makeConfig()
{
    uart::AccessConfig cfg{};
    cfg.baud_rate = 115200;
    // Short timeouts: a pty delivers in microseconds, and StreamSource's
    // peek blocks up to first_byte/inter_byte when a request cannot be
    // fully satisfied - long values only slow the suite down.
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(200);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(20);
    cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(1000);
    cfg.data_bits          = 8;
    cfg.stop_bits          = 1;
    cfg.parity             = uart::parity_t::None;
    return cfg;
}

bool sameTermios(const struct termios& lhs, const struct termios& rhs)
{
#if defined(PENDIN)
    // PENDIN is kernel-maintained queue state, not persistent line
    // configuration. macOS PTYs may set it after tcsetattr restores lflag.
    constexpr tcflag_t kComparableLflagMask = ~static_cast<tcflag_t>(PENDIN);
#else
    constexpr tcflag_t kComparableLflagMask = ~static_cast<tcflag_t>(0);
#endif
    return lhs.c_iflag == rhs.c_iflag && lhs.c_oflag == rhs.c_oflag && lhs.c_cflag == rhs.c_cflag &&
           (lhs.c_lflag & kComparableLflagMask) == (rhs.c_lflag & kComparableLflagMask) &&
           ::memcmp(lhs.c_cc, rhs.c_cc, sizeof(lhs.c_cc)) == 0 && ::cfgetispeed(&lhs) == ::cfgetispeed(&rhs) &&
           ::cfgetospeed(&lhs) == ::cfgetospeed(&rhs);
}

TEST(PosixUART, ManagedInitOpensIndependentDescriptor)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open()) << "failed to open pty pair";

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    EXPECT_NE(bus.nativeHandle(), pty.slave);
    EXPECT_GE(bus.nativeHandle(), 0);

    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());
}

TEST(PosixUARTClose, RestoresTermiosAndAllowsDirectAttachReuse)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open()) << "failed to open pty pair";
    struct termios original;
    ASSERT_EQ(::tcgetattr(pty.slave, &original), 0);

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());

    struct termios restored;
    ASSERT_EQ(::tcgetattr(pty.slave, &restored), 0);
    EXPECT_TRUE(sameTermios(original, restored));

    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    uart::AccessConfig cfg = makeConfig();
    uart::TxAccessor tx{bus, cfg};
    auto begun = tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    auto ended = tx.endAccess();
    ASSERT_TRUE(ended.has_value()) << "err=" << error::toString(lhal_test_support::resultOperation(ended));
    auto reclosed = bus.close();
    ASSERT_TRUE(reclosed.has_value()) << "err=" << error::toString(reclosed.error());
}

TEST(PosixUARTClose, TermiosRestoreFailureIsNoMutationAndRetries)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open()) << "failed to open pty pair";
    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);

    ASSERT_EQ(::close(bus.nativeHandle()), 0);
    auto first = bus.close();
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    auto retried = bus.close();
    ASSERT_FALSE(retried.has_value());
    EXPECT_EQ(retried.error(), error::error_t::IO_ERROR);
}

// The device identity is not the bus's to return: the registry holds it for
// as long as the slot of the bus is occupied, a quarantined one included
// (see GlobalBusRegistryNative.* in test_bus_handle).
TEST(PosixUARTClose, AmbiguousOwnedFdCloseQuarantinesAndARetryCloses)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open()) << "failed to open pty pair";
    const int owned_fd = ::dup(pty.slave);
    ASSERT_GE(owned_fd, 0);

    uart::Bus_posix bus;
    uart::IBusConfig cfg;
    auto adopted = bus.adoptOwnedNative(owned_fd, cfg, 0);
    ASSERT_TRUE(adopted.has_value()) << "err=" << error::toString(adopted.error());
    ASSERT_EQ(::close(owned_fd), 0);

    auto first = bus.close();
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    uart::AccessConfig access_cfg = makeConfig();
    uart::TxAccessor tx{bus, access_cfg};
    auto rejected = tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::CLOSED);

    auto retried = bus.close();
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
}

TEST(PosixUARTClose, ManagedAndBorrowedInitCanReopenAClosedDirectBus)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open()) << "failed to open pty pair";
    const char* path = ::ptsname(pty.master);
    ASSERT_NE(path, nullptr);

    uart::Bus_posix bus;
    auto initialized = bus.init(uart::BusConfig{}, native::managed(uart::NativePath{path}));
    ASSERT_TRUE(initialized.has_value()) << "err=" << error::toString(initialized.error());
    auto init_closed = bus.close();
    ASSERT_TRUE(init_closed.has_value()) << "err=" << error::toString(init_closed.error());

    ASSERT_EQ(initManaged(bus, path), error::error_t::OK);
    auto managed_closed = bus.close();
    ASSERT_TRUE(managed_closed.has_value()) << "err=" << error::toString(managed_closed.error());

    ASSERT_TRUE(pty.prepareBorrowed());
    ASSERT_EQ(initBorrowed(bus, pty.slave), error::error_t::OK);
    auto borrowed_closed = bus.close();
    ASSERT_TRUE(borrowed_closed.has_value()) << "err=" << error::toString(borrowed_closed.error());

    initialized = bus.init(uart::BusConfig{}, native::managed(uart::NativePath{path}));
    ASSERT_TRUE(initialized.has_value()) << "err=" << error::toString(initialized.error());
}

TEST(PosixUART, WriteReachesMaster)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    const uint8_t tx[] = {0xDE, 0xAD, 0xBE, 0xEF};
    auto written       = dev.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(tx));

    ASSERT_TRUE(waitReadable(pty.master, 1000)) << "master never became readable";
    uint8_t got[16] = {};
    ssize_t n       = ::read(pty.master, got, sizeof(got));
    ASSERT_EQ(n, static_cast<ssize_t>(sizeof(tx)));
    EXPECT_EQ(::memcmp(got, tx, sizeof(tx)), 0);
}

TEST(PosixUART, ReadReceivesFromMaster)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    const uint8_t pat[] = {0x01, 0x02, 0x03};
    ASSERT_EQ(::write(pty.master, pat, sizeof(pat)), static_cast<ssize_t>(sizeof(pat)));

    uint8_t rx[16] = {};
    // Request more than will arrive: the read returns the 3 bytes once the
    // inter-byte gap times out.
    auto got = dev.read(data::DataSpan{rx, sizeof(rx)});
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got.value(), sizeof(pat));
    EXPECT_EQ(::memcmp(rx, pat, sizeof(pat)), 0);
}

TEST(PosixUART, ReadableBytesReportsPending)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    const uint8_t pat[] = {0x55, 0x66};
    ASSERT_EQ(::write(pty.master, pat, sizeof(pat)), static_cast<ssize_t>(sizeof(pat)));
    ASSERT_TRUE(waitReadable(bus.nativeHandle(), 1000)) << "slave never saw the bytes";

    auto avail = dev.readableBytes();
    ASSERT_TRUE(avail.has_value());
    EXPECT_GE(avail.value(), static_cast<size_t>(1));
}

TEST(PosixUART, ReadTimesOutWhenIdle)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg               = makeConfig();
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(50);  // keep the test quick
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    uint8_t rx[8] = {};
    auto got      = dev.read(data::DataSpan{rx, sizeof(rx)});
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got.value(), static_cast<size_t>(0));
}

TEST(PosixUART, ZeroWaitReadReturnsPendingBytesOrNothingAtOnce)
{
    // The remote session reads with no first-byte or inter-byte wait: an
    // empty line answers 0 (not an error) without blocking, and pending
    // bytes come back from the same call.
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg               = makeConfig();
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(0);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(0);
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    uint8_t rx[8]    = {};
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 200; ++i) {
        auto idle = dev.read(data::DataSpan{rx, sizeof(rx)});
        ASSERT_TRUE(idle.has_value()) << "err=" << error::toString(idle.error());
        EXPECT_EQ(idle.value(), 0u);
    }
    // 200 reads with even a 1 ms wait each would take 200 ms; the old
    // 2 ms wait, 400 ms. Without a wait they take well under a millisecond
    // each, so the bound leaves room for a loaded machine.
    const std::chrono::duration<double, std::milli> idle_time = std::chrono::steady_clock::now() - start;
    EXPECT_LT(idle_time.count(), 200.0);

    const uint8_t pat[] = {0x31, 0x32, 0x33};
    ASSERT_EQ(::write(pty.master, pat, sizeof(pat)), static_cast<ssize_t>(sizeof(pat)));
    ASSERT_TRUE(waitReadable(bus.nativeHandle(), 1000)) << "slave never saw the bytes";
    size_t got_total = 0;
    for (int i = 0; i < 100 && got_total < sizeof(pat); ++i) {
        auto got = dev.read(data::DataSpan{rx + got_total, sizeof(rx) - got_total});
        ASSERT_TRUE(got.has_value()) << "err=" << error::toString(got.error());
        got_total += got.value();
    }
    ASSERT_EQ(got_total, sizeof(pat));
    EXPECT_EQ(::memcmp(rx, pat, sizeof(pat)), 0);

    // The same through the StreamSource the session decodes from.
    uint8_t scratch[16] = {};
    data::StreamSource src{dev.rx(), data::DataSpan{scratch, sizeof(scratch)}};
    auto empty = src.peek(8);
    ASSERT_TRUE(empty.has_value());
    EXPECT_EQ(empty->size, 0u);
    EXPECT_FALSE(src.eof());
}

TEST(PosixUART, ManagedInitOwnsDevicePathInput)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    const char* slave_name = ::ptsname(pty.master);
    ASSERT_NE(slave_name, nullptr);
    char path[256] = {};
    ASSERT_LT(::strlen(slave_name), sizeof(path));
    ::strcpy(path, slave_name);

    uart::Bus_posix bus;
    auto initialized = bus.init(uart::BusConfig{}, native::managed(uart::NativePath{path}));
    ASSERT_TRUE(initialized.has_value()) << "err=" << error::toString(initialized.error());

    ::strcpy(path, "/invalid");
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    const uint8_t tx[] = {0xC3, 0x5A};
    auto written       = dev.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
    ASSERT_TRUE(waitReadable(pty.master, 1000));
    uint8_t got[sizeof(tx)] = {};
    ASSERT_EQ(::read(pty.master, got, sizeof(got)), static_cast<ssize_t>(sizeof(got)));
    EXPECT_EQ(::memcmp(got, tx, sizeof(tx)), 0);
}

TEST(PosixUARTNativeAcquire, ManagedPathReusesThePhysicalDevice)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    const char* slave_name = ::ptsname(pty.master);
    ASSERT_NE(slave_name, nullptr);

    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;
    auto first = hal.UART.acquire(cfg, native::managed(uart::NativePath{slave_name}));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = hal.UART.acquire(cfg, native::managed(uart::NativePath{slave_name}));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_EQ(first.value(), second.value());
}

TEST(PosixUARTNativeAcquire, BorrowedFdValidatesWithoutChangingFlagsOrLineSettings)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    v2::Hal hal;
    auto initialized = hal.begin();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    uart::NativeFd resource{pty.slave};
    auto refused = hal.UART.acquire(uart::BusConfig{}, native::borrowed(resource));
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::INVALID_STATE);

    ASSERT_TRUE(pty.prepareBorrowed());
    struct termios before {};
    ASSERT_EQ(::tcgetattr(pty.slave, &before), 0);
    ASSERT_EQ(::cfsetispeed(&before, B19200), 0);
    ASSERT_EQ(::cfsetospeed(&before, B19200), 0);
    ASSERT_EQ(::tcsetattr(pty.slave, TCSANOW, &before), 0);
    ASSERT_EQ(::tcgetattr(pty.slave, &before), 0);
    const int flags = ::fcntl(pty.slave, F_GETFL);
    ASSERT_GE(flags, 0);
    auto acquired = hal.UART.acquire(uart::BusConfig{}, native::borrowed(resource));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    {
        uart::TxAccessor tx{*acquired, makeConfig().setBaudRate(9600).setDataBits(7)};
        auto begun = tx.beginAccess(v2::bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        auto ended = tx.endAccess();
        ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    }
    auto closed = hal.UART.close(*acquired);
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());

    struct termios after {};
    ASSERT_EQ(::tcgetattr(pty.slave, &after), 0);
    EXPECT_EQ(::fcntl(pty.slave, F_GETFL), flags);
    EXPECT_EQ(after.c_iflag, before.c_iflag);
    EXPECT_EQ(after.c_oflag, before.c_oflag);
    EXPECT_EQ(after.c_cflag, before.c_cflag);
    EXPECT_EQ(after.c_lflag, before.c_lflag);
    EXPECT_EQ(::cfgetispeed(&after), ::cfgetispeed(&before));
    EXPECT_EQ(::cfgetospeed(&after), ::cfgetospeed(&before));
}

TEST(PosixUARTNativeAcquire, BorrowedFdIsDuplicatedAndSurvivesCallerClose)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    ASSERT_TRUE(pty.prepareBorrowed());

    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;
    uart::NativeFd caller_fd{pty.slave};
    auto acquired = hal.UART.acquire(cfg, native::borrowed(caller_fd));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    ASSERT_EQ(::close(pty.slave), 0);
    pty.slave = -1;

    auto access_cfg = makeConfig();
    uart::Accessor dev{acquired.value(), access_cfg};
    const uint8_t bytes[] = {0x72, 0x31};
    auto written          = dev.write(data::ConstDataSpan{bytes, sizeof(bytes)});
    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
    ASSERT_TRUE(waitReadable(pty.master, 1000));
    uint8_t received[sizeof(bytes)] = {};
    ASSERT_EQ(::read(pty.master, received, sizeof(received)), static_cast<ssize_t>(sizeof(received)));
    EXPECT_EQ(::memcmp(received, bytes, sizeof(bytes)), 0);
}

TEST(PosixUARTNativeAcquire, BorrowedFdReusesThePhysicalDevice)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    ASSERT_TRUE(pty.prepareBorrowed());

    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;
    uart::NativeFd caller_fd{pty.slave};
    auto first = hal.UART.acquire(cfg, native::borrowed(caller_fd));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = hal.UART.acquire(cfg, native::borrowed(caller_fd));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_EQ(first.value(), second.value());
}

TEST(PosixUARTNativeAcquire, BusKeepsNativeInternerAliveAfterHalAndDomainDestruction)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    ASSERT_TRUE(pty.prepareBorrowed());
    uart::BusHandle acquired;
    uint8_t owner = 0;
    {
        v2::ResourceDomain domain;
        v2::Hal hal{domain};
        ASSERT_TRUE(hal.begin().has_value());
        uart::BusConfig cfg;
        uart::NativeFd caller_fd{pty.slave};
        auto result = hal.UART.acquire(cfg, native::borrowed(caller_fd));
        ASSERT_TRUE(result.has_value()) << "err=" << error::toString(result.error());
        acquired = result.value();
        owner    = domain.ownerDomainId();
    }

    {
        auto access_cfg = makeConfig();
        uart::Accessor dev{acquired, access_cfg};
        const uint8_t byte = 0x4D;
        auto written       = dev.write(data::ConstDataSpan{&byte, 1});
        ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
        ASSERT_TRUE(waitReadable(pty.master, 1000));
        uint8_t received = 0;
        ASSERT_EQ(::read(pty.master, &received, 1), 1);
        EXPECT_EQ(received, byte);
    }

    // Closing destroys the bus, which dereferences the saved interner pointer
    // to release its token. ASan and this non-crashing teardown fix the
    // lifetime contract.
    auto closed = v2::bus::GlobalBusRegistry::instance().closeInDomain(owner, acquired.token());
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
}

TEST(PosixUARTNativeAcquire, ReusedDescriptorNumberDoesNotAliasTheOldDevice)
{
    PtyPair first_pty;
    PtyPair second_pty;
    ASSERT_TRUE(first_pty.open());
    ASSERT_TRUE(second_pty.open());
    ASSERT_TRUE(first_pty.prepareBorrowed());
    ASSERT_TRUE(second_pty.prepareBorrowed());

    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;
    const int reused_number = first_pty.slave;
    uart::NativeFd descriptor{reused_number};
    auto first = hal.UART.acquire(cfg, native::borrowed(descriptor));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());

    ASSERT_EQ(::close(first_pty.slave), 0);
    first_pty.slave = -1;
    ASSERT_EQ(::dup2(second_pty.slave, reused_number), reused_number);
    auto second = hal.UART.acquire(cfg, native::borrowed(descriptor));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_NE(first.value(), second.value());
    ASSERT_EQ(::close(reused_number), 0);
}

TEST(PosixUARTNativeAcquire, OwnershipAndOptionsAreExactBindingInputs)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    ASSERT_TRUE(pty.prepareBorrowed());
    const char* slave_name = ::ptsname(pty.master);
    ASSERT_NE(slave_name, nullptr);

    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;
    auto managed = hal.UART.acquire(cfg, native::managed(uart::NativePath{slave_name}, uart::NativeOptions{64}));
    ASSERT_TRUE(managed.has_value()) << "err=" << error::toString(managed.error());

    auto different_options =
        hal.UART.acquire(cfg, native::managed(uart::NativePath{slave_name}, uart::NativeOptions{32}));
    ASSERT_FALSE(different_options.has_value());
    EXPECT_EQ(different_options.error(), error::error_t::INVALID_STATE);

    auto different_config = cfg;
    different_config.rx_buffer_size += 1;
    auto incompatible_config =
        hal.UART.acquire(different_config, native::managed(uart::NativePath{slave_name}, uart::NativeOptions{64}));
    ASSERT_FALSE(incompatible_config.has_value());
    EXPECT_EQ(incompatible_config.error(), error::error_t::INVALID_STATE);

    uart::NativeFd caller_fd{pty.slave};
    auto borrowed = hal.UART.acquire(cfg, native::borrowed(caller_fd));
    ASSERT_FALSE(borrowed.has_value());
    EXPECT_EQ(borrowed.error(), error::error_t::INVALID_STATE);
}

TEST(PosixUARTNativeAcquire, RejectsInvalidNativeInputs)
{
    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    uart::BusConfig cfg;

    uart::NativeFd invalid_fd{-1};
    auto borrowed = hal.UART.acquire(cfg, native::borrowed(invalid_fd));
    ASSERT_FALSE(borrowed.has_value());
    EXPECT_EQ(borrowed.error(), error::error_t::INVALID_ARGUMENT);

    auto managed = hal.UART.acquire(cfg, native::managed(uart::NativePath{"/m5hal/not/a/device"}));
    ASSERT_FALSE(managed.has_value());
    EXPECT_EQ(managed.error(), error::error_t::INVALID_ARGUMENT);

    auto oversized =
        hal.UART.acquire(cfg, native::managed(uart::NativePath{"/dev/null"},
                                              uart::NativeOptions{uart::NativeOptions::kMaxTxCoalesceBytes + 1}));
    ASSERT_FALSE(oversized.has_value());
    EXPECT_EQ(oversized.error(), error::error_t::INVALID_ARGUMENT);

    cfg.pin_tx       = 1;
    auto nonportable = hal.UART.acquire(cfg, native::managed(uart::NativePath{"/dev/null"}));
    ASSERT_FALSE(nonportable.has_value());
    EXPECT_EQ(nonportable.error(), error::error_t::INVALID_ARGUMENT);
}

// End-to-end Stream adapter checks: the RX accessor consumed as a
// `Source` (StreamSource) and the TX accessor fed as a `Sink`
// (StreamSink), over a real posix UART Bus on a pty.
TEST(PosixUART, StreamSourcePullsFromRxAccessor)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    const uint8_t pat[] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
    ASSERT_EQ(::write(pty.master, pat, sizeof(pat)), static_cast<ssize_t>(sizeof(pat)));

    uint8_t scratch[16] = {};
    data::StreamSource src{dev.rx(), data::DataSpan{scratch, sizeof(scratch)}};
    EXPECT_FALSE(src.eof());

    auto peeked = src.peek(sizeof(pat));
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked->size, sizeof(pat));
    EXPECT_EQ(::memcmp(peeked->data, pat, sizeof(pat)), 0);

    // Consume a prefix; the rest stays peekable.
    ASSERT_TRUE(src.advance(4).has_value());
    auto rest = src.peek(8);
    ASSERT_TRUE(rest.has_value());
    ASSERT_EQ(rest->size, static_cast<size_t>(2));
    EXPECT_EQ(rest->data[0], 0xA4);
    EXPECT_EQ(rest->data[1], 0xA5);
}

TEST(PosixUART, StreamSourceReturnsEmptyWhenIdle)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg               = makeConfig();
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(50);  // keep the test quick
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    uint8_t scratch[16] = {};
    data::StreamSource src{dev.rx(), data::DataSpan{scratch, sizeof(scratch)}};

    auto peeked = src.peek(8);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked->size, 0u);
    EXPECT_FALSE(src.eof());  // idle is recoverable, not end-of-stream
    EXPECT_FALSE(src.closed());
}

TEST(PosixUART, StreamSinkPushesToTxAccessor)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    uint8_t scratch[16] = {};
    data::StreamSink snk{dev.tx(), data::DataSpan{scratch, sizeof(scratch)}};
    EXPECT_FALSE(snk.closed());

    const uint8_t pat[] = {0x5A, 0x5B, 0x5C, 0x5D};
    auto reserved       = snk.reserve(sizeof(pat));
    ASSERT_TRUE(reserved.has_value());
    ASSERT_GE(reserved->size, sizeof(pat));
    ::memcpy(reserved->data, pat, sizeof(pat));
    ASSERT_TRUE(snk.commit(sizeof(pat)).has_value());

    ASSERT_TRUE(waitReadable(pty.master, 1000)) << "master never became readable";
    uint8_t got[16] = {};
    ssize_t n       = ::read(pty.master, got, sizeof(got));
    ASSERT_EQ(n, static_cast<ssize_t>(sizeof(pat)));
    EXPECT_EQ(::memcmp(got, pat, sizeof(pat)), 0);
}

// End-to-end frame codec over a real posix UART: raw frames written to
// the pty master are pulled out as decoded frames through
// StreamSource + FrameReader, and FrameWriter + StreamSink transmits
// frames the master can decode.
TEST(PosixUART, FrameReaderExtractsFramesFromUART)
{
    namespace frame = ::lhal::v2::frame;

    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    // One delimiter + one data frame, written raw by the peer.
    uint8_t wire[64]        = {};
    size_t used             = 0;
    const uint8_t payload[] = {0xAB, 0xCD, 0xEF};
    used += frame::encodeDelimiter({wire, sizeof(wire)}).value();
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 0x11, {payload, sizeof(payload)}).value();
    ASSERT_EQ(::write(pty.master, wire, used), static_cast<ssize_t>(used));

    uint8_t scratch[frame::kMaxFrameSize] = {};
    data::StreamSource src{dev.rx(), data::DataSpan{scratch, sizeof(scratch)}};
    frame::FrameReader reader{src};

    frame::View view;
    auto result = reader.next(view);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result.value().status, frame::DecodeStatus::Delimiter);
    EXPECT_EQ(view.kind, frame::Kind::Delimiter);

    result = reader.next(view);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result.value().status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, 0x11);
    ASSERT_EQ(view.payload.size, sizeof(payload));
    EXPECT_EQ(::memcmp(view.payload.data, payload, sizeof(payload)), 0);
}

TEST(PosixUART, FrameWriterTransmitsFramesOverUART)
{
    namespace frame = ::lhal::v2::frame;

    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    uint8_t scratch[frame::kMaxFrameSize] = {};
    data::StreamSink snk{dev.tx(), data::DataSpan{scratch, sizeof(scratch)}};
    frame::FrameWriter writer{snk};

    const uint8_t payload[] = {0x12, 0x34};
    auto written            = writer.writeData(0x22, {payload, sizeof(payload)});
    ASSERT_TRUE(written.has_value());

    ASSERT_TRUE(waitReadable(pty.master, 1000)) << "master never became readable";
    uint8_t got[32] = {};
    ssize_t n       = ::read(pty.master, got, sizeof(got));
    ASSERT_EQ(n, static_cast<ssize_t>(written.value()));

    frame::View view;
    auto result = frame::decode({got, static_cast<size_t>(n)}, view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, 0x22);
    ASSERT_EQ(view.payload.size, sizeof(payload));
    EXPECT_EQ(::memcmp(view.payload.data, payload, sizeof(payload)), 0);
}

// Mini remote roundtrip: a bytecode script travels host -> device in a
// frame over the pty, the device runner executes it, and the response
// script comes back framed the same way. Exercises the whole lower-
// layer composition (Stream adapters x frame codec x bytecode) on a
// real posix UART, without any mux/transport layer.
TEST(PosixUART, BytecodeRoundtripOverFramedUART)
{
    namespace frame    = ::lhal::v2::frame;
    namespace bytecode = ::lhal::v2::bytecode;

    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    // Host side: a command script that remains hardware-free,
    // framed as kind=data and written raw to the pty master.
    uint8_t script[32] = {};
    data::MemorySink script_sink{data::DataSpan{script, sizeof(script)}};
    bytecode::BytecodeEncoder enc{script_sink};
    const uint8_t payload[] = {0xAB, 0xCD};
    ASSERT_TRUE(enc.delayMs(0).has_value());
    ASSERT_TRUE(enc.end().has_value());
    const size_t script_len = script_sink.written();

    uint8_t wire[frame::kMaxFrameSize] = {};
    auto framed                        = frame::encodeData({wire, sizeof(wire)}, 0x01, {script, script_len});
    ASSERT_TRUE(framed.has_value());
    ASSERT_EQ(::write(pty.master, wire, framed.value()), static_cast<ssize_t>(framed.value()));

    // Device side: frame in, bytecode run, response framed back out.
    uint8_t rx_scratch[frame::kMaxFrameSize] = {};
    data::StreamSource rx_src{dev.rx(), data::DataSpan{rx_scratch, sizeof(rx_scratch)}};
    frame::FrameReader reader{rx_src};
    frame::View view;
    auto received = reader.next(view);
    ASSERT_TRUE(received.has_value());
    ASSERT_EQ(received.value().status, frame::DecodeStatus::Ok);
    ASSERT_EQ(view.kind, frame::Kind::Data);
    const uint8_t stream_id = view.b3;

    bytecode::BytecodeRunner device_runner;
    auto executed = device_runner.run(view.payload);
    ASSERT_TRUE(executed.has_value());

    uint8_t resp_script[64] = {};
    data::MemorySink resp_sink{data::DataSpan{resp_script, sizeof(resp_script)}};
    remote::ResponseEncoder response_encoder;
    ASSERT_TRUE(response_encoder.addStore(3, {payload, sizeof(payload)}).has_value());
    ASSERT_TRUE(response_encoder.encode(resp_sink, error::error_t::OK, 0).has_value());
    const size_t resp_len = resp_sink.written();

    uint8_t tx_scratch[frame::kMaxFrameSize] = {};
    data::StreamSink tx_snk{dev.tx(), data::DataSpan{tx_scratch, sizeof(tx_scratch)}};
    frame::FrameWriter writer{tx_snk};
    ASSERT_TRUE(writer.writeData(stream_id, {resp_script, resp_len}).has_value());

    // Host side: decode the response frame and execute the response script.
    ASSERT_TRUE(waitReadable(pty.master, 1000)) << "no framed response arrived";
    uint8_t got[frame::kMaxFrameSize] = {};
    ssize_t n                         = ::read(pty.master, got, sizeof(got));
    ASSERT_GT(n, 0);
    frame::View resp_view;
    auto decoded = frame::decode({got, static_cast<size_t>(n)}, resp_view);
    ASSERT_EQ(decoded.status, frame::DecodeStatus::Ok);
    ASSERT_EQ(resp_view.kind, frame::Kind::Data);
    EXPECT_EQ(resp_view.b3, stream_id);

    remote::ResponseDecoder host_runner;
    auto host_run = host_runner.decode(resp_view.payload);
    ASSERT_TRUE(host_run.has_value());
    auto stored = host_runner.storedData(3);
    ASSERT_EQ(stored.size, sizeof(payload));
    EXPECT_EQ(::memcmp(stored.data, payload, sizeof(payload)), 0);
    EXPECT_EQ(host_runner.reportedStatus(), error::error_t::OK);
}

// Serial-port enumeration (ports.hpp): the pure ranking heuristic per
// platform, and a smoke run of the real /dev scan (its content is
// host-dependent, so only the invariants are asserted).
TEST(PosixUART, SerialPortNameRanking)
{
    namespace posix_uart = ::lhal::v2::variants::frameworks::posix::hal::uart;
#if defined(__APPLE__)
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.usbserial-1410"), 0);
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.usbmodem401"), 0);
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.SLAB_USBtoUART"), 1);
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.Bluetooth-Incoming-Port"), 2);
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.debug-console"), 2);
    EXPECT_EQ(posix_uart::rankSerialPortName("tty.usbserial-1410"), -1);  // dial-in side: not a candidate
    EXPECT_EQ(posix_uart::rankSerialPortName("ttyS0"), -1);
#else
    EXPECT_EQ(posix_uart::rankSerialPortName("ttyUSB0"), 0);
    EXPECT_EQ(posix_uart::rankSerialPortName("ttyACM3"), 0);
    EXPECT_EQ(posix_uart::rankSerialPortName("ttyS0"), -1);
    EXPECT_EQ(posix_uart::rankSerialPortName("cu.usbserial-1410"), -1);
#endif
    EXPECT_EQ(posix_uart::rankSerialPortName(nullptr), -1);
}

TEST(PosixUART, ListSerialPortsSmoke)
{
    namespace posix_uart = ::lhal::v2::variants::frameworks::posix::hal::uart;
    posix_uart::SerialPortInfo ports[8];
    const size_t n = posix_uart::listSerialPorts(ports, sizeof(ports) / sizeof(ports[0]));
    ASSERT_LE(n, sizeof(ports) / sizeof(ports[0]));
    for (size_t i = 0; i < n; ++i) {
        EXPECT_NE(ports[i].path[0], '\0');
        if (i > 0) {
            EXPECT_LE(ports[i - 1].rank, ports[i].rank);  // best candidates first
        }
    }
    EXPECT_EQ(posix_uart::listSerialPorts(nullptr, 4), 0u);
    EXPECT_EQ(posix_uart::listSerialPorts(ports, 0), 0u);
}

TEST(PosixUART, OpenMissingDeviceReportsIoError)
{
    uart::Bus_posix bus;
    EXPECT_EQ(initManaged(bus, "/dev/m5hal-this-device-should-not-exist"), error::error_t::IO_ERROR);
}

TEST(PosixUART, AttachNonTtyReportsInvalidState)
{
    int fds[2] = {-1, -1};
    ASSERT_EQ(::pipe(fds), 0);

    uart::Bus_posix bus;
    EXPECT_EQ(initBorrowed(bus, fds[0]), error::error_t::INVALID_STATE);

    ::close(fds[0]);
    ::close(fds[1]);
}

// High baud rates (>1 Mbaud) where the libc provides the B* constant — Linux
// glibc/musl do, macOS does not. A write forces applyConfig(baud), which runs
// baudToSpeed()+tcsetattr; on a pty the baud is accepted but otherwise ignored.
TEST(PosixUART, AcceptsHighBaudRates)
{
    std::vector<uint32_t> bauds;
#ifdef B1000000
    bauds.push_back(1000000);
#endif
#ifdef B1500000
    bauds.push_back(1500000);
#endif
#ifdef B2000000
    bauds.push_back(2000000);
#endif
#ifdef B3000000
    bauds.push_back(3000000);
#endif
    if (bauds.empty()) {
        GTEST_SKIP() << "this libc defines no >1 Mbaud B* constants (e.g. macOS)";
    }

    const uint8_t tx[] = {0x11, 0x22, 0x33};
    for (uint32_t b : bauds) {
        PtyPair pty;
        ASSERT_TRUE(pty.open());
        uart::Bus_posix bus;
        ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
        auto cfg      = makeConfig();
        cfg.baud_rate = b;
        uart::Accessor dev{bus, cfg};
        // write() triggers applyConfig(b) -> baudToSpeed(b) must succeed.
        EXPECT_TRUE(dev.write(data::ConstDataSpan{tx, sizeof(tx)}).has_value()) << "baud " << b;
    }
}

// White-box check of the baud -> termios B* table (Bus::baudToSpeed). A pty
// ignores the line speed, so the behavioral tests above cannot catch a wrong
// constant (e.g. mapping 1.5M to B2000000); this does. Each high rate is
// #ifdef-guarded by whether this libc defines its constant (Linux yes, macOS
// no — there IOSSIOSPEED handles it), so the test is correct on both.
TEST(PosixUART, BaudTableMapsKnownConstants)
{
    using Bus  = uart::Bus_posix;
    uint32_t s = 0;

    EXPECT_TRUE(Bus::baudToSpeed(9600, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B9600));
    EXPECT_TRUE(Bus::baudToSpeed(115200, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B115200));
    EXPECT_TRUE(Bus::baudToSpeed(230400, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B230400));

#ifdef B921600
    EXPECT_TRUE(Bus::baudToSpeed(921600, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B921600));
#else
    EXPECT_FALSE(Bus::baudToSpeed(921600, s));
#endif
#ifdef B1500000
    EXPECT_TRUE(Bus::baudToSpeed(1500000, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B1500000));
#else
    EXPECT_FALSE(Bus::baudToSpeed(1500000, s));
#endif
#ifdef B3000000
    EXPECT_TRUE(Bus::baudToSpeed(3000000, s));
    EXPECT_EQ(s, static_cast<uint32_t>(B3000000));
#else
    EXPECT_FALSE(Bus::baudToSpeed(3000000, s));
#endif

    // A rate no libc has a B* constant for is never mapped here (macOS would set
    // it via IOSSIOSPEED instead).
    EXPECT_FALSE(Bus::baudToSpeed(12345, s));
}

// UART state mutex + reconfiguration quiescence gate. These four tests
// exercise Bus_posix::reconfigSkips() (a diagnostic counter, see
// spec/design/uart.md), not the physical line speed (a pty ignores it).

// T1: with neither channel busy, a reconfigure applies immediately and never
// counts a skip.
TEST(PosixUART, ReconfigureAppliesWhenChannelsAreQuiescent)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);

    auto cfg_a = makeConfig();
    uart::TxAccessor tx{bus, cfg_a};

    const uint8_t tx1[] = {0x01};
    ASSERT_TRUE(tx.write(data::ConstDataSpan{tx1, sizeof(tx1)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);

    auto cfg_b      = cfg_a;
    cfg_b.baud_rate = 9600;
    ASSERT_TRUE(tx.setConfig(cfg_b).has_value());
    const uint8_t tx2[] = {0x02};
    ASSERT_TRUE(tx.write(data::ConstDataSpan{tx2, sizeof(tx2)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);
}

// T2: an open RX access window makes a concurrent TX reconfigure fail
// explicitly with BUSY; bytes are never sent under the stale configuration.
// Once the window closes the same requested config applies. This is decided
// by the same-task guard (step 2 of
// IBus::tryAcquireOppositeChannel): both accessors run on this
// one test thread, so the RX channel's lock-task slot matches the calling
// task id while its owner is neither `tx` nor `tx`'s lock peer, and the
// gate returns not-granted WITHOUT attempting a try-lock (a same-thread
// try_lock would be undefined behavior on POSIX std::timed_mutex).
TEST(PosixUART, ReconfigureSkipsWhenOppositeChannelBusy)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);

    auto cfg_a = makeConfig();
    uart::RxAccessor rx{bus, cfg_a};
    uart::TxAccessor tx{bus, cfg_a};

    // Establish cfg_a as the applied config (first write on this fd: no gate).
    const uint8_t seed[] = {0x00};
    ASSERT_TRUE(tx.write(data::ConstDataSpan{seed, sizeof(seed)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);

    // Hold the RX channel open, then ask for a different config from TX: the
    // same-task guard sees this thread's task id on the RX slot (owned by
    // `rx`, unrelated to `tx`) and reports not-granted without a try-lock.
    ASSERT_TRUE(rx.beginAccess().has_value());

    auto cfg_b      = cfg_a;
    cfg_b.baud_rate = 9600;
    ASSERT_TRUE(tx.setConfig(cfg_b).has_value());
    const uint8_t probe[] = {0x11};
    auto written          = tx.write(data::ConstDataSpan{probe, sizeof(probe)});
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::BUSY);
    EXPECT_EQ(bus.reconfigSkips(), 1u);

    ASSERT_TRUE(rx.endAccess().has_value());

    // Same (still-pending) cfg_b, now that RX is idle: applies this time,
    // without counting a second skip.
    auto written2 = tx.write(data::ConstDataSpan{probe, sizeof(probe)});
    ASSERT_TRUE(written2.has_value()) << "err=" << error::toString(written2.error());
    EXPECT_EQ(bus.reconfigSkips(), 1u);
}

// T3: both children of a combined accessor request one identical line
// configuration. TX applies it at beginOperation and RX observes the same
// applied config, so both operation starts succeed without a reconfigure.
TEST(PosixUART, ReconfigureViaCombinedAccessorApplies)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);

    auto cfg_a = makeConfig();
    uart::Accessor dev{bus, cfg_a};

    // Establish cfg_a (first write on this fd: no gate).
    const uint8_t seed[] = {0x00};
    ASSERT_TRUE(dev.write(data::ConstDataSpan{seed, sizeof(seed)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);

    auto cfg_b      = cfg_a;
    cfg_b.baud_rate = 9600;
    ASSERT_TRUE(dev.setConfig(cfg_b).has_value());

    const uint8_t txbuf[] = {0xAA};
    uint8_t rxbuf[4]      = {};
    auto totals = dev.transfer(data::ConstDataSpan{txbuf, sizeof(txbuf)}, data::DataSpan{rxbuf, sizeof(rxbuf)});
    ASSERT_TRUE(totals.has_value()) << "err=" << error::toString(totals.error());
    EXPECT_EQ(totals.value().tx, sizeof(txbuf));
    EXPECT_EQ(bus.reconfigSkips(), 0u);

    // The new config was already in effect for the transfer above: a
    // further write with the SAME cfg_b is a no-op sameConfig match and
    // counts no skip either.
    ASSERT_TRUE(dev.tx().write(data::ConstDataSpan{txbuf, sizeof(txbuf)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);
}

TEST(PosixUART, CombinedAccessorRejectsDivergentChildLineConfigs)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);
    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    auto rx_cfg      = cfg;
    rx_cfg.baud_rate = 9600;
    ASSERT_TRUE(dev.rx().setConfig(rx_cfg).has_value());

    auto begun = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), error::error_t::BUSY);
    EXPECT_FALSE(dev.inAccess());
    EXPECT_EQ(bus.reconfigSkips(), 1u);
}

// T5: a genuine CROSS-THREAD hold of the opposite channel (a different task,
// as opposed to T2's same-thread/different-accessor case) is the only
// scenario that reaches step 3 of IBus::tryAcquireOppositeChannel (the
// non-blocking try-lock actually attempted, and actually failing because
// another thread really does hold the RX mutex). The handshake between the
// two threads is fully deterministic (std::promise/future), not sleep-based:
// `other` signals once its RX window is open, main signals back once its
// write (and the reconfigure attempt inside it) has completed, and `other`
// only closes the window after that.
TEST(PosixUART, ReconfigureSkipsWhenOppositeHeldByAnotherThread)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    ASSERT_EQ(initManaged(bus, ::ptsname(pty.master)), error::error_t::OK);

    auto cfg_a = makeConfig();
    uart::RxAccessor rx{bus, cfg_a};
    uart::TxAccessor tx{bus, cfg_a};

    // Establish cfg_a as the applied config (first write on this fd: no gate).
    const uint8_t seed[] = {0x00};
    ASSERT_TRUE(tx.write(data::ConstDataSpan{seed, sizeof(seed)}).has_value());
    EXPECT_EQ(bus.reconfigSkips(), 0u);

    std::promise<void> rx_opened_promise;
    std::future<void> rx_opened = rx_opened_promise.get_future();
    std::promise<void> may_close_promise;
    std::future<void> may_close = may_close_promise.get_future();

    std::thread other([&]() {
        ASSERT_TRUE(rx.beginAccess().has_value());
        rx_opened_promise.set_value();
        may_close.wait();
        ASSERT_TRUE(rx.endAccess().has_value());
    });

    rx_opened.wait();

    // Reconfigure TX while `other` (a DIFFERENT thread) holds RX: the
    // same-task guard (step 2) does not fire here -- the RX lock-task slot
    // holds `other`'s task id, not this (main) thread's -- so the gate falls
    // through to the non-blocking try-lock (step 3), which fails because
    // `other` genuinely holds the RX mutex. Not granted -> BUSY.
    auto cfg_b      = cfg_a;
    cfg_b.baud_rate = 9600;
    ASSERT_TRUE(tx.setConfig(cfg_b).has_value());
    const uint8_t probe[] = {0x11};
    auto written          = tx.write(data::ConstDataSpan{probe, sizeof(probe)});
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::BUSY);
    EXPECT_EQ(bus.reconfigSkips(), 1u);

    may_close_promise.set_value();
    other.join();

    // RX is idle now: the same (still-pending) cfg_b applies without
    // counting a second skip.
    auto written2 = tx.write(data::ConstDataSpan{probe, sizeof(probe)});
    ASSERT_TRUE(written2.has_value()) << "err=" << error::toString(written2.error());
    EXPECT_EQ(bus.reconfigSkips(), 1u);
}

// T4: TX-side coalescing batches writes within an explicit Access. Closing
// the Access flushes pending bytes from the backend endOperation hook. A
// fresh Bus_posix is initialized through the managed native policy with
// coalescing enabled.
TEST(PosixUART, CoalesceFlushesOnTxEndAccess)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    uart::Bus_posix bus;
    const char* path = ::ptsname(pty.master);
    ASSERT_NE(path, nullptr);
    ASSERT_EQ(initManaged(bus, path, uart::NativeOptions{64}), error::error_t::OK);

    auto cfg = makeConfig();
    uart::Accessor dev{bus, cfg};
    ASSERT_TRUE(dev.setConfig(cfg).has_value());

    const uint8_t pat[] = {0x9A, 0x9B, 0x9C};
    ASSERT_TRUE(dev.tx().beginAccess().has_value());
    auto written = dev.write(data::ConstDataSpan{pat, sizeof(pat)});
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(pat));

    // Not yet on the wire: still sitting in the coalescing buffer.
    EXPECT_FALSE(waitReadable(pty.master, 50));

    ASSERT_TRUE(dev.tx().endAccess().has_value());

    ASSERT_TRUE(waitReadable(pty.master, 1000)) << "coalesced bytes never reached the master";
    uint8_t got[16] = {};
    ssize_t n       = ::read(pty.master, got, sizeof(got));
    ASSERT_EQ(n, static_cast<ssize_t>(sizeof(pat)));
    EXPECT_EQ(::memcmp(got, pat, sizeof(pat)), 0);
}

TEST(PosixUART, CoalescedShortFlushRetainsSuffixAcrossRxAndReconfigure)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    ShortWritePosixBus bus;
    const char* path = ::ptsname(pty.master);
    ASSERT_NE(path, nullptr);
    ASSERT_EQ(initManaged(bus, path, uart::NativeOptions{64}), error::error_t::OK);

    auto cfg = makeConfig();
    uart::TxAccessor tx{bus, cfg};
    const uint8_t payload[] = {0x30, 0x31, 0x32, 0x33, 0x34, 0x35};

    uint8_t scratch[sizeof(payload)] = {};
    data::StreamSink sink{tx, data::DataSpan{scratch, sizeof(scratch)}};
    auto reserved = sink.reserve(sizeof(payload));
    ASSERT_TRUE(reserved.has_value());
    ::memcpy(reserved->data, payload, sizeof(payload));
    auto committed = sink.commit(sizeof(payload));
    ASSERT_TRUE(committed.has_value()) << error::toString(committed.error());
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, sizeof(payload));
    EXPECT_EQ(status->error, error::error_t::OK);
    EXPECT_EQ(status->completion, v2::bus::CompletionLevel::Complete);
    ASSERT_EQ(bus.attempts.size(), 1u);
    EXPECT_EQ(bus.attempts[0], (std::vector<uint8_t>{0x30, 0x31, 0x32, 0x33, 0x34, 0x35}));
    EXPECT_EQ(bus.accepted, (std::vector<uint8_t>{0x30, 0x31}));

    uart::RxAccessor rx{bus, cfg};
    // RX-side queries are also flush points. A second short flush consumes one
    // more byte and retains the remaining suffix.
    auto readable = rx.readableBytes();
    ASSERT_FALSE(readable.has_value());
    EXPECT_EQ(readable.error(), error::error_t::IO_ERROR);
    ASSERT_EQ(bus.attempts.size(), 2u);
    EXPECT_EQ(bus.attempts[1], (std::vector<uint8_t>{0x32, 0x33, 0x34, 0x35}));
    EXPECT_EQ(bus.accepted, (std::vector<uint8_t>{0x30, 0x31, 0x32}));

    // A fresh operation with a new line configuration retries the Bus-owned
    // suffix under the old setting before applying the new one. No second
    // application write is needed.
    auto next_cfg      = cfg;
    next_cfg.baud_rate = 9600;
    ASSERT_TRUE(tx.setConfig(next_cfg).has_value());
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_EQ(bus.attempts.size(), 3u);
    EXPECT_EQ(bus.attempts[2], (std::vector<uint8_t>{0x33, 0x34, 0x35}));
    EXPECT_EQ(bus.accepted, (std::vector<uint8_t>{0x30, 0x31, 0x32, 0x33, 0x34, 0x35}));

    uint32_t old_speed = 0;
    uint32_t new_speed = 0;
    ASSERT_TRUE(uart::Bus_posix::baudToSpeed(cfg.baud_rate, old_speed));
    ASSERT_TRUE(uart::Bus_posix::baudToSpeed(next_cfg.baud_rate, new_speed));
    ASSERT_EQ(bus.attempt_speeds.size(), 3u);
    EXPECT_EQ(bus.attempt_speeds[0], old_speed);
    EXPECT_EQ(bus.attempt_speeds[1], old_speed);
    EXPECT_EQ(bus.attempt_speeds[2], old_speed);
    struct termios applied;
    ASSERT_EQ(::tcgetattr(bus.nativeHandle(), &applied), 0);
    EXPECT_EQ(static_cast<uint32_t>(::cfgetospeed(&applied)), new_speed);
    ASSERT_TRUE(tx.endAccess().has_value());

    const uint8_t fresh[] = {0x40};
    auto next_write       = tx.write(data::ConstDataSpan{fresh, sizeof(fresh)});
    ASSERT_TRUE(next_write.has_value());
    EXPECT_EQ(next_write.value(), sizeof(fresh));
    EXPECT_EQ(tx.partialWriteAccepted(), 0u);
}

// Records the timeout budget each kernel-facing write receives; `reject_next`
// makes one flush attempt accept nothing so a suffix stays Bus-owned.
class BudgetRecordingPosixBus : public uart::Bus_posix {
public:
    std::vector<uint32_t> budgets;
    bool reject_next = false;

protected:
    result_t<size_t> rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms) override
    {
        budgets.push_back(timeout_ms);
        if (reject_next) {
            reject_next = false;
            return static_cast<size_t>(0);
        }
        return uart::Bus_posix::rawWrite(data, len, timeout_ms);
    }
};

// Cleanup of accepted bytes uses the write policy independently of the Access
// admission wait, including when the wait has already reached zero.
TEST(PosixUART, FlushBudgetsPropagateToKernelWrites)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    BudgetRecordingPosixBus bus;
    const char* path = ::ptsname(pty.master);
    ASSERT_NE(path, nullptr);
    ASSERT_EQ(initManaged(bus, path, uart::NativeOptions{64}), error::error_t::OK);

    auto cfg      = makeConfig();
    cfg.lock_wait = lhal::v2::bus::WaitFor::ms(0);
    uart::TxAccessor tx{bus, cfg};

    const auto write_timeout = lhal::v2::bus::detail::waitMilliseconds(cfg.write_timeout);
    const uint8_t pat[]      = {0x51, 0x52, 0x53};
    ASSERT_TRUE(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto written = tx.write(data::ConstDataSpan{pat, sizeof(pat)});
    ASSERT_TRUE(written.has_value());
    EXPECT_TRUE(bus.budgets.empty());  // still coalesced, nothing kernel-facing yet
    ASSERT_TRUE(tx.endAccess().has_value());
    ASSERT_EQ(bus.budgets.size(), 1u);
    EXPECT_EQ(bus.budgets[0], write_timeout);
    ASSERT_TRUE(waitReadable(pty.master, 1000));
    uint8_t got[8] = {};
    ASSERT_EQ(::read(pty.master, got, sizeof(got)), static_cast<ssize_t>(sizeof(pat)));
    EXPECT_EQ(::memcmp(got, pat, sizeof(pat)), 0);

    // Leave a Bus-owned suffix behind: the implicit write op's closing flush
    // is rejected by the kernel seam.
    bus.reject_next      = true;
    const uint8_t tail[] = {0x54, 0x55};
    auto accepted        = tx.write(data::ConstDataSpan{tail, sizeof(tail)});
    ASSERT_TRUE(accepted.has_value()) << error::toString(accepted.error());
    EXPECT_EQ(*accepted, sizeof(tail));
    auto reopened = tx.beginAccess(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    ASSERT_EQ(bus.budgets.size(), 2u);
    EXPECT_EQ(bus.budgets[1], write_timeout);

    bus.reject_next   = true;
    auto close_failed = tx.endAccess();
    ASSERT_FALSE(close_failed.has_value());
    EXPECT_EQ(close_failed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(bus.budgets.back(), write_timeout);

    // Reconfigure under a FOREVER operation: the quiescence-gated flush of the
    // retained suffix is clamped to the applied write timeout, exactly.
    auto cfg_b      = cfg;
    cfg_b.baud_rate = 9600;
    cfg_b.lock_wait = lhal::v2::bus::WaitForever{};
    ASSERT_TRUE(tx.setConfig(cfg_b).has_value());
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_EQ(bus.budgets.size(), 4u);
    EXPECT_EQ(bus.budgets[3], lhal::v2::bus::detail::waitMilliseconds(cfg.write_timeout));
    ASSERT_TRUE(tx.endAccess().has_value());
    ASSERT_EQ(bus.budgets.size(), 4u);  // nothing pending: no extra kernel write
    ASSERT_TRUE(waitReadable(pty.master, 1000));
    ASSERT_EQ(::read(pty.master, got, sizeof(got)), static_cast<ssize_t>(sizeof(tail)));
    EXPECT_EQ(::memcmp(got, tail, sizeof(tail)), 0);

    // Reconfiguring with a zero start wait still flushes the previous data
    // using its write timeout and old line settings.
    bus.reject_next       = true;
    const uint8_t tail2[] = {0x56};
    auto accepted2        = tx.write(data::ConstDataSpan{tail2, sizeof(tail2)});
    ASSERT_TRUE(accepted2.has_value()) << error::toString(accepted2.error());
    EXPECT_EQ(*accepted2, sizeof(tail2));
    ASSERT_EQ(bus.budgets.size(), 5u);
    auto cfg_c      = cfg_b;
    cfg_c.baud_rate = 19200;
    cfg_c.lock_wait = lhal::v2::bus::WaitFor::ms(0);
    ASSERT_TRUE(tx.setConfig(cfg_c).has_value());
    ASSERT_TRUE(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    ASSERT_EQ(bus.budgets.size(), 6u);
    EXPECT_EQ(bus.budgets[5], write_timeout);
    ASSERT_TRUE(tx.endAccess().has_value());
    ASSERT_TRUE(waitReadable(pty.master, 1000));
    ASSERT_EQ(::read(pty.master, got, sizeof(got)), static_cast<ssize_t>(sizeof(tail2)));
    EXPECT_EQ(::memcmp(got, tail2, sizeof(tail2)), 0);
}

// Hold the real state mutex at its kernel-write seam while TX closes.
class BlockingFlushPosixBus : public uart::Bus_posix {
public:
    std::promise<void> entered;
    std::shared_future<void> release;
    bool timeout_data           = false;
    error::error_t tx_end_error = error::error_t::OK;

protected:
    result_t<void> endOperationBackend(v2::bus::OperationContext<uart::AccessConfig>& context) override
    {
        auto result = uart::Bus_posix::endOperationBackend(context);
        if (context.runtime.mode == v2::bus::OperationMode::Tx) {
            tx_end_error = result.has_value() ? error::error_t::OK : result.error();
        }
        return result;
    }
    result_t<size_t> rawWrite(const uint8_t*, size_t len, uint32_t) override
    {
        if (timeout_data) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        entered.set_value();
        if (release.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        return len;
    }
};

TEST(PosixUART, EndSeparatesInternalStateLockTimeoutFromDataTimeout)
{
    namespace bus = v2::bus;
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    BlockingFlushPosixBus backend;
    ASSERT_EQ(initManaged(backend, ::ptsname(pty.master), uart::NativeOptions{64}), error::error_t::OK);
    auto cfg = makeConfig();
    uart::TxAccessor tx{backend, cfg};
    ASSERT_TRUE(tx.beginAccess(bus::WaitFor::ms(0)).has_value());
    const uint8_t byte[] = {0x42};
    auto written         = tx.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());

    std::promise<void> release;
    backend.release    = release.get_future().share();
    auto entered       = backend.entered.get_future();
    auto receiver      = std::async(std::launch::async, [&] {
        uart::RxAccessor rx{backend, cfg};
        auto begun = rx.beginAccess(bus::WaitFor::ms(500));
        if (!begun.has_value()) {
            return false;
        }
        auto readable = rx.readableBytes();
        auto ended    = rx.endAccess();
        return readable.has_value() && ended.has_value();
    });
    const auto holding = entered.wait_for(std::chrono::seconds(1));
    auto ended         = tx.endAccess();
    release.set_value();
    const bool receiver_ok = receiver.get();
    ASSERT_EQ(holding, std::future_status::ready);
    EXPECT_TRUE(receiver_ok);
    EXPECT_EQ(backend.tx_end_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);

    // Recovery retries the retained suffix once the state mutex is free.
    auto recovered = tx.beginAccess(bus::WaitFor::ms(100));
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    // The same error from an actual data flush still belongs to the caller's I/O.
    auto queued = tx.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    backend.timeout_data = true;
    auto data_timeout    = tx.endAccess();
    EXPECT_EQ(backend.tx_end_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(lhal_test_support::resultOperation(data_timeout), error::error_t::TIMEOUT_ERROR);
}

TEST(PosixUART, WriteDrainSharesOneDeadlineAcrossRepeatedWouldBlock)
{
    std::vector<uint32_t> waits;
    const uint32_t times[] = {100u, 102u, 107u};
    size_t time_index      = 0;
    size_t attempts        = 0;

    auto drained = posix_detail::drainWrite(
        4, 10,
        [&](size_t offset, size_t remaining) {
            EXPECT_EQ(offset, 0u);
            EXPECT_EQ(remaining, 4u);
            ++attempts;
            return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::WouldBlock, 0};
        },
        [&](uint32_t remaining_ms) {
            waits.push_back(remaining_ms);
            return waits.size() == 1 ? posix_detail::WaitOutcome::Ready : posix_detail::WaitOutcome::TimedOut;
        },
        [&] {
            EXPECT_LT(time_index, std::size(times));
            return times[time_index++];
        });

    EXPECT_EQ(drained.accepted, 0u);
    EXPECT_FALSE(drained.failed);
    EXPECT_EQ(attempts, 2u);
    EXPECT_EQ(waits, (std::vector<uint32_t>{8u, 3u}));
}

TEST(PosixUART, WriteDrainStopsBeforeWaitWhenDeadlineExpires)
{
    std::vector<uint32_t> waits;
    const uint32_t times[] = {UINT32_MAX - 5u, UINT32_MAX - 3u, 4u};
    size_t time_index      = 0;

    auto drained = posix_detail::drainWrite(
        1, 10,
        [&](size_t, size_t) { return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::WouldBlock, 0}; },
        [&](uint32_t remaining_ms) {
            waits.push_back(remaining_ms);
            return posix_detail::WaitOutcome::Ready;
        },
        [&] { return times[time_index++]; });

    EXPECT_EQ(drained.accepted, 0u);
    EXPECT_FALSE(drained.failed);
    EXPECT_EQ(waits, (std::vector<uint32_t>{8u}));
    EXPECT_EQ(time_index, std::size(times));
}

TEST(PosixUART, WriteDrainHonorsZeroAndForeverTimeouts)
{
    size_t zero_waits = 0;
    auto zero         = posix_detail::drainWrite(
        1, 0, [](size_t, size_t) { return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::WouldBlock, 0}; },
        [&](uint32_t) {
            ++zero_waits;
            return posix_detail::WaitOutcome::Ready;
        },
        [] { return 7u; });
    EXPECT_EQ(zero.accepted, 0u);
    EXPECT_FALSE(zero.failed);
    EXPECT_EQ(zero_waits, 0u);

    size_t attempts = 0;
    auto forever    = posix_detail::drainWrite(
        1, v2::types::TIMEOUT_FOREVER,
        [&](size_t, size_t) {
            ++attempts;
            return attempts == 1 ? posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::WouldBlock, 0}
                                    : posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Accepted, 1};
        },
        [](uint32_t remaining_ms) {
            EXPECT_EQ(remaining_ms, v2::types::TIMEOUT_FOREVER);
            return posix_detail::WaitOutcome::Ready;
        },
        [] { return 9u; });
    EXPECT_EQ(forever.accepted, 1u);
    EXPECT_FALSE(forever.failed);
    EXPECT_EQ(attempts, 2u);
}

TEST(PosixUART, WriteDrainPreservesProgressAcrossTransportFailure)
{
    size_t attempts = 0;
    auto drained    = posix_detail::drainWrite(
        5, v2::types::TIMEOUT_FOREVER,
        [&](size_t offset, size_t remaining) {
            ++attempts;
            if (attempts == 1) {
                EXPECT_EQ(offset, 0u);
                EXPECT_EQ(remaining, 5u);
                return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Accepted, 2};
            }
            EXPECT_EQ(offset, 2u);
            EXPECT_EQ(remaining, 3u);
            return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Failed, 0};
        },
        [](uint32_t) {
            ADD_FAILURE() << "hard write failure must not enter the readiness wait";
            return posix_detail::WaitOutcome::Failed;
        },
        [] { return 42u; });

    EXPECT_EQ(drained.accepted, 2u);
    EXPECT_FALSE(drained.failed);
    EXPECT_EQ(attempts, 2u);
}

}  // namespace

#else  // LHAL_FRAMEWORK_HAS_POSIX

TEST(PosixUART, SkippedWhenDisabled)
{
    SUCCEED() << "POSIX UART variant disabled (LHAL_CONFIG_POSIX_UART=0 or non-POSIX host)";
}

#endif  // LHAL_FRAMEWORK_HAS_POSIX

int main(int argc, char** argv)
{
    // Closing a pty end can raise SIGHUP on the process; ignore it so the
    // test run is not killed during teardown.
    ::signal(SIGHUP, SIG_IGN);
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}

TEST(PosixUART, RxOnlyEndOwnsNoTermination)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    uart::Bus_posix backend;
    ASSERT_EQ(initManaged(backend, ::ptsname(pty.master)), error::error_t::OK);
    uart::RxAccessor rx{backend, makeConfig()};
    ASSERT_TRUE(rx.beginAccess().has_value());
    auto ended = rx.endAccess();
    EXPECT_TRUE(ended.has_value());
}

TEST(PosixUART, InvertTrueIsRejectedAsUnsupportedBeforeTouchingFd)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    uart::Bus_posix backend;
    ASSERT_EQ(initManaged(backend, ::ptsname(pty.master)), error::error_t::OK);

    // Apply a known baseline configuration first.
    auto base_cfg      = makeConfig();
    base_cfg.baud_rate = 115200;
    base_cfg.stop_bits = 1;
    uart::TxAccessor base_tx{backend, base_cfg};
    ASSERT_TRUE(base_tx.beginAccess(lhal::v2::bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(base_tx.endAccess().has_value());

    struct termios before {};
    ASSERT_EQ(::tcgetattr(backend.nativeHandle(), &before), 0);

    // Requesting invert=true with different line params must fail UNSUPPORTED without modifying the fd.
    auto inv_cfg      = makeConfig();
    inv_cfg.baud_rate = 9600;
    inv_cfg.stop_bits = 2;
    inv_cfg.invert    = true;
    uart::TxAccessor inv_tx{backend, inv_cfg};
    auto rejected = inv_tx.beginAccess(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);

    struct termios after {};
    ASSERT_EQ(::tcgetattr(backend.nativeHandle(), &after), 0);
    EXPECT_EQ(::memcmp(&before, &after, sizeof(before)), 0);
}
