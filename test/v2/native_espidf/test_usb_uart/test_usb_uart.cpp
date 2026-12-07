// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <LovyanHAL.hpp>
#include "lhal/hal/v2/diag.hpp"
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#include <string>
#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/no_local_domain_backend.hpp"

// Product sources use the native runtime. Only these concrete backends see
// the fake SDK, so their real Bus_streaming inheritance is exercised.
#define ESP_PLATFORM                         1
#define CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED 1
#define SOC_USB_OTG_SUPPORTED                1
#define CONFIG_TINYUSB_CDC_ENABLED           1
#include "lhal/variants/frameworks/espidf/hal/uart/uart.inl"
#include "lhal/variants/frameworks/espidf/hal/uart/usb_jtag.inl"
#include "lhal/variants/frameworks/espidf/hal/uart/usb_cdc.inl"
#include "lhal/variants/frameworks/freertos/hal/runtime/mutex.hpp"
#undef ESP_PLATFORM

namespace {
namespace bus   = lhal::v2::bus;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
template <class Usb>
void checkUsbSingleIo()
{
    Usb backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::TxAccessor tx{backend, cfg};
    lhal::v2::uart::RxAccessor rx{backend, cfg};
    const uint8_t byte[] = {0x17};
    auto written         = tx.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), 1u);
    uint8_t read  = 0;
    auto received = rx.read(&read, 1);
    ASSERT_TRUE(received.has_value()) << error::toString(received.error());
    EXPECT_EQ(received.value(), 1u);
    EXPECT_EQ(read, 0x42);
}
TEST(UsbUartEnding, JtagSingleWriteAndReadSucceed)
{
    checkUsbSingleIo<lhal::v2::uart::Bus_espidf_usb_jtag>();
}
TEST(UsbUartEnding, CdcSingleWriteAndReadSucceed)
{
    checkUsbSingleIo<lhal::v2::uart::Bus_espidf_usb_cdc>();
}
template <class Usb>
void checkUsbCloseDrain(esp_err_t& drain_error, error::error_t expected)
{
    Usb backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    lhal::v2::uart::TxAccessor tx{backend, lhal::v2::uart::AccessConfig{}};
    auto begun = tx.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t byte = 0x12;
    auto written       = tx.write(&byte, 1);
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    drain_error = ESP_ERR_TIMEOUT;
    auto ended  = tx.endAccess();
    drain_error = ESP_OK;
    EXPECT_EQ(m5hal_test_support::resultOperation(ended), expected) << m5hal_test_support::resultDescription(ended);
}
TEST(UsbUartEnding, JtagCloseDoesNotInvokeDrain)
{
    checkUsbCloseDrain<lhal::v2::uart::Bus_espidf_usb_jtag>(m5hal_fake_usb_drain_error, error::error_t::OK);
}
TEST(UsbUartEnding, CdcCloseReportsDrainAfterAcceptedWrite)
{
    checkUsbCloseDrain<lhal::v2::uart::Bus_espidf_usb_cdc>(m5hal_fake_cdc_drain_error,
                                                              error::error_t::TIMEOUT_ERROR);
}

TEST(UsbUartEnding, CdcEmptyAccessDoesNotRepeatPreviousDrainFailure)
{
    using namespace lhal::v2;
    uart::Bus_espidf_usb_cdc backend;
    auto initialized = backend.init();
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    uart::TxAccessor first{backend, uart::AccessConfig{}};
    uart::TxAccessor next{backend, uart::AccessConfig{}};
    auto begun = first.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t byte = 0x42;
    auto written       = first.write(&byte, 1);
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    m5hal_fake_cdc_drain_error = ESP_ERR_TIMEOUT;
    auto failed                = first.endAccess();
    auto reopened              = next.beginAccess(bus::WaitFor::ms(0));
    auto empty                 = next.endAccess();
    m5hal_fake_cdc_drain_error = ESP_OK;
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_TRUE(empty.has_value()) << error::toString(empty.error());
}

template <class Backend>
void rejectUartReconfigure(Backend& backend)
{
    using namespace lhal::v2;
    uart::RxAccessor rx{backend, uart::AccessConfig{}};
    uart::TxAccessor tx{backend, uart::AccessConfig{}.setBaudRate(9600)};
    auto read = rx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(read.has_value()) << error::toString(read.error());
    auto rejected = tx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_FALSE(rejected.has_value());
    ASSERT_EQ(rejected.error(), error::error_t::BUSY);
    auto ended = rx.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
}

struct UartDiagnosticObservation {
    void* bus;
    uint32_t (*readSkips)(void* bus);
    unsigned calls = 0;
    uint32_t skips = 0;
    std::string message;
};
UartDiagnosticObservation* uart_diagnostic = nullptr;

template <class Backend>
void checkUartDiagnostic(Backend& backend)
{
    using namespace lhal::v2;
    static_assert(LHAL_CONFIG_DIAG == 1, "The real diagnostic call must be enabled");
    UartDiagnosticObservation observed{
        &backend, [](void* bus) { return static_cast<Backend*>(bus)->reconfigSkips(); }, 0, 0, {}};
    uart_diagnostic = &observed;
    diag::setSink([](const char*, int, const char*, const char* format, va_list args) {
        char message[100]{};
        std::vsnprintf(message, sizeof(message), format, args);
        uart_diagnostic->message = message;
        uart_diagnostic->skips   = uart_diagnostic->readSkips(uart_diagnostic->bus);
        ++uart_diagnostic->calls;
    });
    rejectUartReconfigure(backend);
    diag::setSink(nullptr);
    uart_diagnostic = nullptr;
    EXPECT_EQ(observed.calls, 1u);
    EXPECT_EQ(observed.skips, 1u);
    EXPECT_EQ(observed.message, "uart reconfig rejected: opposite channel busy (skips=1)");
}

TEST(EspIdfUart, ReconfigureDiagnosticCanReadTheNonzeroCounter)
{
    using namespace lhal::v2;
    uart::Bus_espidf backend;
    auto initialized = backend.init(uart::BusConfig{});
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    checkUartDiagnostic(backend);
}

TEST(PosixUart, ReconfigureDiagnosticCanReadTheNonzeroCounter)
{
    using namespace lhal::v2;
    struct Terminal {
        int master = ::posix_openpt(O_RDWR | O_NOCTTY);
        ~Terminal()
        {
            if (master >= 0) ::close(master);
        }
    } terminal;
    ASSERT_GE(terminal.master, 0);
    ASSERT_EQ(::grantpt(terminal.master), 0);
    ASSERT_EQ(::unlockpt(terminal.master), 0);
    const auto* path = ::ptsname(terminal.master);
    ASSERT_NE(path, nullptr);
    uart::Bus_posix backend;
    auto initialized = backend.init(uart::BusConfig{}, native::managed(uart::NativePath{path}));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    checkUartDiagnostic(backend);
}

TEST(EspIdfUart, InstallErrorHandlerCanReadDiagnostics)
{
    using namespace lhal::v2;
    uart::Bus_espidf backend;
    auto first = backend.init(uart::BusConfig{});
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    ASSERT_NO_FATAL_FAILURE(rejectUartReconfigure(backend));
    auto closed = backend.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    struct Observation {
        uart::Bus_espidf* bus;
        unsigned calls      = 0;
        uint32_t skips      = 0;
        log::Level severity = log::Level::None;
    } observed{&backend};
    const auto previous = log::level();
    console::setOutput([](const uint8_t*, size_t, void*) {});
    log::setLevel(log::Level::Warn);
    log::setRecordHandler(
        [](const log::Record& record, void* context) {
            auto& observation = *static_cast<Observation*>(context);
            ++observation.calls;
            observation.severity = record.level;
            observation.skips    = observation.bus->reconfigSkips();
        },
        &observed);
    lhal_hostharness::uartInstallStatus = ESP_ERR_NO_MEM;
    auto initialized                     = backend.init(uart::BusConfig{});
    lhal_hostharness::uartInstallStatus = ESP_OK;
    log::setRecordHandler(nullptr);
    log::setLevel(previous);
    console::end();
    ASSERT_FALSE(initialized.has_value());
    EXPECT_EQ(initialized.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(observed.calls, 1u);
    EXPECT_EQ(observed.skips, 1u);
    EXPECT_EQ(observed.severity, log::Level::Error);
}

TEST(FreeRtosMutexWait, AddsTickPhaseMarginToFiniteWait)
{
    namespace rt = lhal::variants::frameworks::freertos::hal::v2::runtime;
    for (auto item : {std::make_pair(0u, 0u), std::make_pair(1u, 2u), std::make_pair(10u, 2u), std::make_pair(11u, 3u),
                      std::make_pair(UINT32_MAX, static_cast<uint32_t>(portMAX_DELAY))}) {
        rt::Mutex mutex;
        auto locked = mutex.lock(item.first);
        ASSERT_TRUE(locked.has_value()) << error::toString(locked.error());
        EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, item.second);
        auto unlocked = mutex.unlock();
        ASSERT_TRUE(unlocked.has_value()) << error::toString(unlocked.error());
    }
}

}  // namespace
TEST(FreeRtosTimeoutWait, MillisecondVendorBudgetCoversRoundingAndPhase)
{
    namespace detail = lhal::v2::detail;
    static_assert(configTICK_RATE_HZ == 100);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(1), 20u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(10), 20u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(11), 30u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(0), 0u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(UINT32_MAX), UINT32_MAX);
    EXPECT_EQ(detail::timeoutMsWithTickPhase(UINT32_MAX - 1).error(), lhal::v2::error::error_t::UNSUPPORTED);
}

TEST(FreeRtosTimeoutWait, RemainingIntervalCoversRoundingAndCurrentTickPhase)
{
    namespace detail = lhal::v2::detail;
    static_assert(configTICK_RATE_HZ == 100);
    for (auto value : {1u, 5u, 9u, 10u}) {
        auto ticks = detail::timeoutMsToTicks(value);
        ASSERT_TRUE(ticks.has_value()) << lhal::v2::error::toString(ticks.error());
        EXPECT_EQ(*ticks, 2u);
    }
    EXPECT_EQ(*detail::timeoutMsToTicks(11), 3u);
    EXPECT_EQ(*detail::timeoutMsToTicks(0), 0u);
    EXPECT_EQ(*detail::timeoutMsToTicks(UINT32_MAX), portMAX_DELAY);
}

// ---- UART controller policy -------------------------------------------------
// The same translation unit carries the real ESP-IDF UART backend, so the
// port policy is exercised here against the fake driver.
namespace {
namespace uart   = lhal::v2::uart;
namespace native = lhal::v2::native;
using lhal_hostharness::uartInstallCalls;
using lhal_hostharness::uartInstalled;

struct PortFixture {
    lhal::v2::ResourceDomain domain;
    m5hal_test_support::LocallyBoundDomain bound{domain};
    bus::LocalBackend local{domain};
    uart::BusView view{&local};

    PortFixture()
    {
        uartInstallCalls                     = 0;
        lhal_hostharness::uartInstallStatus = ESP_OK;
    }
    ~PortFixture()
    {
        m5hal_test_support::closeDomainBuses(local.ownerDomainId());
        lhal_hostharness::uartInstallStatus = ESP_OK;
    }
    size_t occupied() const
    {
        return bus::GlobalBusRegistry::instance().occupiedCount(local.ownerDomainId());
    }
    // How many holders the controller identity has besides this probe: the
    // interner hands out a new generation only once nobody holds the entry.
    bool portIdentityHeld(uart_port_t port)
    {
        auto identity =
            bus::NativeIdentity::make(bus::NativeIdentityKind::PlatformResource, {static_cast<uint64_t>(port)});
        auto& interner = domain.nativeInterner();
        auto first     = interner.intern(identity.value());
        (void)interner.release(first.value());
        auto second = interner.intern(identity.value());
        (void)interner.release(second.value());
        return first.value().generation == second.value().generation;
    }
};

uart::BusConfig uartWiring(int tx, int rx)
{
    uart::BusConfig cfg;
    cfg.pin_tx = static_cast<lhal::v2::types::gpio_number_t>(tx);
    cfg.pin_rx = static_cast<lhal::v2::types::gpio_number_t>(rx);
    return cfg;
}

template <class T>
error::error_t errorOf(const lhal::v2::result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

// The host's portable UART provider is not the ESP-IDF one; the port policy
// reaches the ESP-IDF backend by its native type.
TEST(EspidfUartPort, ManagedPortInstallsTheDriverOnTheNamedController)
{
    PortFixture f;
    auto acquired = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    EXPECT_TRUE(uartInstalled[UART_NUM_1]);
    EXPECT_FALSE(uartInstalled[UART_NUM_0]);
    uart::IBus* facade = m5hal_test_support::peekBus(acquired.value());
    ASSERT_NE(facade, nullptr);
    EXPECT_EQ(facade->controllerId(), static_cast<int8_t>(UART_NUM_1));
    EXPECT_TRUE(f.portIdentityHeld(UART_NUM_1));

    // The same port and wiring is the same bus; the driver is installed once.
    auto again = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());
    EXPECT_EQ(uartInstallCalls, 1u);
    // A different buffer size is not the same bus configuration.
    auto resized           = uartWiring(17, 16);
    resized.rx_buffer_size = 1024;
    EXPECT_EQ(errorOf(f.view.acquire(resized, native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_STATE);

    uart::TxAccessor tx{acquired.value(), uart::AccessConfig{}.setBaudRate(115200)};
    const uint8_t byte = 0x55;
    auto written       = tx.write(&byte, 1);
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), 1u);
}

TEST(EspidfUartPort, OnePortAndOneWiringEachBelongToOneBus)
{
    PortFixture f;
    auto acquired = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());

    // The same port with other pins or with none; the same pins on another port.
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(4, 5), native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(uart::BusConfig{}, native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_0}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(uartInstallCalls, 1u);
    EXPECT_EQ(f.occupied(), 1u);
    // The refused requests left no identity behind.
    EXPECT_FALSE(f.portIdentityHeld(UART_NUM_0));

    // Another port on other pins is another bus.
    auto console = f.view.acquire(uartWiring(1, 3), native::managed(uart::NativePort{UART_NUM_0}));
    ASSERT_TRUE(console.has_value()) << error::toString(console.error());
    EXPECT_TRUE(uartInstalled[UART_NUM_0]);
    EXPECT_EQ(f.occupied(), 2u);
}

TEST(EspidfUartPort, InvalidPortOrPartialWiringIsRejectedBeforeTheDriver)
{
    PortFixture f;
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_MAX}))),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(
        errorOf(f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{static_cast<uart_port_t>(-1)}))),
        error::error_t::INVALID_ARGUMENT);
    uart::BusConfig flow_only;
    flow_only.pin_rts = 4;
    EXPECT_EQ(errorOf(f.view.acquire(flow_only, native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(uartInstallCalls, 0u);
    EXPECT_EQ(f.occupied(), 0u);
}

// Closing deletes the driver and returns the controller identity, so the
// port can be taken again with another wiring.
TEST(EspidfUartPort, CloseDeletesTheDriverAndFreesThePort)
{
    PortFixture f;
    auto acquired = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    ASSERT_TRUE(f.view.close(acquired.value()).has_value());
    EXPECT_FALSE(uartInstalled[UART_NUM_1]);
    EXPECT_FALSE(f.portIdentityHeld(UART_NUM_1));
    EXPECT_EQ(f.occupied(), 0u);

    auto moved = f.view.acquire(uartWiring(4, 5), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(moved.has_value()) << error::toString(moved.error());
    EXPECT_TRUE(uartInstalled[UART_NUM_1]);
    EXPECT_EQ(uartInstallCalls, 2u);
}

// Without pins the bus is keyed by the controller; the pins stay as the
// driver has them.
TEST(EspidfUartPort, ManagedPortWithoutPinsIsKeyedByTheController)
{
    PortFixture f;
    auto acquired = f.view.acquire(uart::BusConfig{}, native::managed(uart::NativePort{UART_NUM_0}));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto again = f.view.acquire(uart::BusConfig{}, native::managed(uart::NativePort{UART_NUM_0}));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(1, 3), native::managed(uart::NativePort{UART_NUM_0}))),
              error::error_t::INVALID_STATE);
    auto other = f.view.acquire(uart::BusConfig{}, native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(other.has_value()) << error::toString(other.error());
    EXPECT_NE(other.value(), acquired.value());
}

TEST(EspidfUartPort, FailedInstallLeavesNoBusAndNoIdentity)
{
    PortFixture f;
    lhal_hostharness::uartInstallStatus = ESP_ERR_NO_MEM;
    auto failed = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(f.occupied(), 0u);
    EXPECT_FALSE(uartInstalled[UART_NUM_1]);
    EXPECT_FALSE(f.portIdentityHeld(UART_NUM_1));

    lhal_hostharness::uartInstallStatus = ESP_OK;
    auto acquired = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
}

// ---- UART0 through the portable path ----------------------------------------
// The portable ESP-IDF UART bus always installs its driver on UART0. The
// host's own portable provider is another framework, so the ESP-IDF one is
// registered here the way the library registers the winner: its factory
// together with the native resource its buses use.
static_assert(bus::detail::HasPortableNativeIdentity<uart::Bus_espidf, uart::IBusConfig>::value,
              "the ESP-IDF UART backend must name UART0, or its portable bus is invisible to the port policy");

bus::NativeIdentity portZeroIdentity(const uart::IBusConfig& cfg)
{
    return bus::portableNativeIdentity<uart::Bus_espidf, uart::IBusConfig>(cfg);
}

struct PortablePortFixture {
    bus::LocalPortableProvider<uart::BusTraits> espidf{&uart::makePortableBackend_espidf, &portZeroIdentity};
    lhal::v2::ResourceDomain domain;
    m5hal_test_support::LocallyBoundDomain bound{domain};
    bus::LocalBackend local{domain};
    uart::BusView view{&local};

    PortablePortFixture()
    {
        local.registerPortableProvider(espidf);
        uartInstallCalls                     = 0;
        lhal_hostharness::uartInstallStatus = ESP_OK;
    }
    ~PortablePortFixture()
    {
        m5hal_test_support::closeDomainBuses(local.ownerDomainId());
    }
    size_t occupied() const
    {
        return bus::GlobalBusRegistry::instance().occupiedCount(local.ownerDomainId());
    }
};

// acquire(cfg) and acquire(cfg, native::managed(NativePort{UART_NUM_0}))
// reach the same controller. Whichever comes second is refused by the
// registry, before a second driver install is attempted.
TEST(EspidfUartPort, PortZeroBelongsToOneBusWhicheverPathComesFirst)
{
    PortablePortFixture f;
    auto portable = f.view.acquire(uartWiring(1, 3));
    ASSERT_TRUE(portable.has_value()) << error::toString(portable.error());
    EXPECT_TRUE(uartInstalled[UART_NUM_0]);
    EXPECT_EQ(m5hal_test_support::peekBus(portable.value())->controllerId(), static_cast<int8_t>(UART_NUM_0));
    EXPECT_EQ(uartInstallCalls, 1u);

    // The port policy on UART0: other pins, no pins, the same pins.
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_0}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(uart::BusConfig{}, native::managed(uart::NativePort{UART_NUM_0}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(1, 3), native::managed(uart::NativePort{UART_NUM_0}))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(uartInstallCalls, 1u);
    // The same request is the same bus; another port on other pins is another bus.
    auto again = f.view.acquire(uartWiring(1, 3));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), portable.value());
    auto second = f.view.acquire(uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    ASSERT_TRUE(second.has_value()) << error::toString(second.error());
    EXPECT_EQ(f.occupied(), 2u);
    EXPECT_EQ(uartInstallCalls, 2u);

    ASSERT_TRUE(f.view.close(portable.value()).has_value());
    EXPECT_FALSE(uartInstalled[UART_NUM_0]);

    // The other order: the port policy holds UART0, the portable path is
    // refused before it reaches the driver.
    auto managed = f.view.acquire(uartWiring(4, 5), native::managed(uart::NativePort{UART_NUM_0}));
    ASSERT_TRUE(managed.has_value()) << error::toString(managed.error());
    EXPECT_EQ(uartInstallCalls, 3u);
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(1, 3))), error::error_t::INVALID_STATE);
    EXPECT_EQ(uartInstallCalls, 3u);
    EXPECT_EQ(f.occupied(), 2u);

    ASSERT_TRUE(f.view.close(managed.value()).has_value());
    auto reopened = f.view.acquire(uartWiring(1, 3));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_EQ(uartInstallCalls, 4u);
}

// A pin below -1 never reaches uart_set_pin.
TEST(EspidfUartPort, PinBelowMinusOneIsRejectedBeforeTheDriver)
{
    PortFixture f;
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(17, -2), native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(f.view.acquire(uartWiring(-2, -1), native::managed(uart::NativePort{UART_NUM_1}))),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(uartInstallCalls, 0u);
    EXPECT_EQ(f.occupied(), 0u);
    EXPECT_FALSE(f.portIdentityHeld(UART_NUM_1));
}

// A backend without a local domain (a remote one) has no controller to
// install a driver on: refused before the backend or the driver is used.
TEST(EspidfUartPort, BackendWithoutALocalDomainIsUnsupported)
{
    uartInstallCalls = 0;
    m5hal_test_support::NoLocalDomainBackend remote_like;
    auto acquired = uart::NativeProvider<native::Managed<uart::NativePort>>::acquire(
        remote_like, uartWiring(17, 16), native::managed(uart::NativePort{UART_NUM_1}));
    EXPECT_EQ(errorOf(acquired), error::error_t::UNSUPPORTED);
    EXPECT_EQ(remote_like.calls, 0u);
    EXPECT_EQ(uartInstallCalls, 0u);
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    m5hal_test_support::installBusRegistryCleanup();
    m5hal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
