// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Host regression harness for the unmodified Arduino TwoWire I2C backend.

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/no_local_domain_backend.hpp"

// Keep the native product TU and this TU on the same POSIX runtime/layout.
// Arduino is enabled only after the public native types have been declared;
// the include below then compiles the real Arduino I2C backend body against
// the fake Arduino-ESP32 Wire surface.
#include <LovyanHAL.hpp>

#define ARDUINO 10819
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
#define ESP_PLATFORM      1
#define I2C_BUFFER_LENGTH 128
#if defined(LHAL_TEST_ARDUINO_ESP32_3_1)
#define CONFIG_IDF_TARGET_ESP32S2 1
#define SOC_I2C_SUPPORT_APB       1
#else
#define CONFIG_IDF_TARGET_ESP32S3 1
#if defined(LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
#define SOC_I2C_SUPPORT_XTAL 1
#endif
#endif
#else
#define ARDUINO_ARCH_SAMD 1
#endif
#include "lhal/v2/variants/frameworks/arduino/hal/i2c/i2c.inl"
#if defined(LHAL_TEST_NO_WIRE_TIMEOUT)
#include "lhal/v2/variants/frameworks/arduino/hal/gpio/gpio.hpp"
#endif

#include <array>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <thread>
#include <functional>
#include <vector>

namespace {

#if defined(LHAL_TEST_NO_WIRE_TIMEOUT)
TEST(ArduinoGpio, EmulatedOpenDrainReleasesHighAndOnlyDrivesLow)
{
    using namespace lhal::v2;
    using namespace lhal_hostharness;
    gpio::Port_arduino port;
    constexpr uint8_t pin_number = 5;
    auto pin                     = port.getPin(pin_number);
    // Previous output latch is high; the first low must clear it before
    // enabling output, or the core would briefly drive the line high.
    gpioLatch[pin_number] = HIGH;
    enabledHighOutput     = false;
    auto configured       = pin.setMode(types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
    EXPECT_EQ(gpioMode[pin_number], INPUT);
    pin.writeLow();
    EXPECT_EQ(gpioMode[pin_number], OUTPUT);
    EXPECT_EQ(gpioLatch[pin_number], LOW);
    EXPECT_FALSE(pin.read());
    pin.writeHigh();
    EXPECT_EQ(gpioMode[pin_number], INPUT);
    EXPECT_TRUE(pin.read());
    EXPECT_FALSE(enabledHighOutput);
}

TEST(ArduinoGpio, RejectsOutOfRangeOpenDrainStateIndex)
{
    using namespace lhal::v2;
    struct Port : gpio::Port_arduino {
        using Port_arduino::_setPinModeEncoded;
        using Port_arduino::_writePinEncoded;
    } port;
    const auto invalid = port._setPinModeEncoded(Port::kWidth, types::gpio_mode_t::OutputOpenDrain);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);

    constexpr uint8_t pin_number = 0;
    auto pin                     = port.getPin(pin_number);
    const auto mode              = pin.setMode(types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(mode.has_value()) << error::toString(mode.error());
    pin.writeLow();
    port._writePinEncoded(uint32_t{UINT8_MAX} + 1, true);
    EXPECT_EQ(lhal_hostharness::gpioMode[pin_number], OUTPUT);
    EXPECT_EQ(lhal_hostharness::gpioLatch[pin_number], LOW);
}
#endif

enum class ShortWriteCall : uint8_t { None, First, Second };

struct WireTrace {
    ShortWriteCall short_write = ShortWriteCall::None;
    size_t begin_transmission_calls{};
    size_t wire_begin_calls{};
    size_t wire_end_calls{};
    size_t write_calls{};
    size_t end_transmission_calls{};
    size_t set_clock_calls{};
    size_t set_timeout_calls{};
    uint8_t address{};
    bool send_stop{};
    std::function<void()> end_hook;
    bool pending_nonstop                = false;
    bool stale_pending                  = false;
    uint16_t wire_timeout_ms            = 0;
    uint32_t degradations_at_wire       = 0;
    ::lhal::v2::i2c::IBus* observed_bus = nullptr;
    size_t request_calls{};
    uint32_t clock_hz{};
    uint16_t timeout_ms{};
    std::array<size_t, 2> write_sizes{};
    uint8_t end_transmission_result = 0;
};

WireTrace trace;

void resetTrace()
{
    trace = {};
}

namespace i2c    = ::lhal::v2::i2c;
namespace data   = ::lhal::v2::data;
namespace error  = ::lhal::v2::error;
namespace native = ::lhal::v2::native;

struct InspectableMasterAccessor : public i2c::MasterAccessor {
    using i2c::MasterAccessor::MasterAccessor;
    const ::lhal::v2::bus::EndResult& accessEnding() const
    {
        return _access_ending;
    }
};

struct Harness {
    TwoWire wire;
    i2c::Bus_arduino bus;
    i2c::IBusConfig bus_config;
    i2c::MasterAccessConfig access_config{};

    Harness()
    {
        resetTrace();
        bus_config.pin_sda    = 21;
        bus_config.pin_scl    = 22;
        access_config.address = 0x3C;
        access_config.freq    = 400000;
    }

    void init()
    {
        auto initialized = bus.init(bus_config, native::borrowed(wire));
        ASSERT_TRUE(initialized.has_value()) << "err=" << error::toString(initialized.error());
    }
};

TEST(ArduinoI2CConfig, ExplicitWiringRequiresBothPins)
{
    Harness harness;
    auto result = harness.bus.init(i2c::IBusConfig{}.setPinScl(22));
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(trace.begin_transmission_calls, 0u);
}

TEST(ArduinoI2CTimeout, FixedVendorDeadlineDegradesButExplicitStallExcessIsRejected)
{
    namespace bus = lhal::v2::bus;
    Harness harness;
    harness.init();
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(70000)}}) {
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        InspectableMasterAccessor accessor{harness.bus, cfg};
        const auto before = harness.bus.timeoutDegradations();
        auto result       = accessor.probe();
        ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
        EXPECT_EQ(harness.bus.timeoutDegradations(), before + 1);
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
        EXPECT_EQ(trace.wire_timeout_ms, 65535u);
        EXPECT_EQ(harness.wire.getTimeOut(), 50u);
#endif
    }
    // Borrowed hardware timer is opaque: every explicit ordinary-transfer
    // guarantee rejects, while the independent probe ignores that setting.
    i2c::MasterAccessConfig cfg{};
    for (auto stall : {bus::WaitFor::us(0), bus::WaitFor::us(1), bus::WaitFor::ms(65536)}) {
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{harness.bus, cfg};
        auto explicit_transfer = accessor.write(data::ConstDataSpan{});
        EXPECT_EQ(lhal_test_support::resultOperation(explicit_transfer), error::error_t::UNSUPPORTED);
        EXPECT_EQ(accessor.accessEnding().ending(), bus::EndState::NotRun);
        auto probe = accessor.probe();
        ASSERT_TRUE(lhal_test_support::resultCompleted(probe)) << lhal_test_support::resultDescription(probe);
    }
    EXPECT_FALSE(harness.bus.maxStallLimit().has_value());
}

TEST(ArduinoI2CTimeout, ZeroLockWaitStillAllowsImmediateProbe)
{
    namespace bus = lhal::v2::bus;
    Harness harness;
    harness.init();
    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::us(0)).has_value());
    auto result = accessor.probe();
    ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(trace.begin_transmission_calls, 1u);
    EXPECT_EQ(trace.end_transmission_calls, 1u);
    EXPECT_EQ(harness.bus.timeoutDegradations(), 1u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(ArduinoI2CTimeout, FixedVendorDeadlineCountsDegradation)
{
    Harness harness;
    harness.init();
    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto result = accessor.probe();
    ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
    EXPECT_EQ(harness.bus.timeoutDegradations(), 1u);
}

class InspectableAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    const ::lhal::v2::bus::EndResult& accessEnding() const
    {
        return _access_ending;
    }
    ::lhal::v2::bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};

TEST(ArduinoI2CTimeout, RepeatedStartFinishesReadAndStopAfterIntervalExpires)
{
    Harness h;
    h.init();
    InspectableAccessor accessor{h.bus, h.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = ::lhal::v2::bus::WaitFor::ms(100);
    trace.end_hook                    = [&] { accessor.context().runtime.started_us -= 1000000; };
    uint8_t received                  = 0;
    auto result                       = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
    EXPECT_EQ(trace.request_calls, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
    trace.end_hook = {};
    auto next      = accessor.write(data::ConstDataSpan{});
    EXPECT_TRUE(lhal_test_support::resultCompleted(next)) << lhal_test_support::resultDescription(next);
    EXPECT_FALSE(trace.stale_pending);
    EXPECT_EQ(h.bus.timeoutDegradations(), 2u);
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_EQ(h.wire.getTimeOut(), 50u);
#endif
}

TEST(ArduinoI2CTimeout, StopSeparatedReadFinishesAfterProtocolAdmissionExpires)
{
    Harness h;
    h.init();
    h.access_config.use_restart = false;
    InspectableAccessor accessor{h.bus, h.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = ::lhal::v2::bus::WaitFor::ms(100);
    trace.end_hook                    = [&] { accessor.context().runtime.started_us -= 1000000; };
    uint8_t received                  = 0;
    auto result                       = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(accessor.accessEnding().ending(), ::lhal::v2::bus::EndState::Released);
    EXPECT_EQ(trace.request_calls, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

#if defined(LHAL_TEST_ARDUINO_ESP32_3_1)
TEST(ArduinoI2CTimeout, LegacyOwnedTimerUsesCurrentApbAndRestoresDefaultOnSharedWire)
{
    namespace bus = ::lhal::v2::bus;
    using lhal_hostharness::i2cMaster;
    Harness h;
    i2c::Bus_arduino other_bus;
    i2cMaster        = {};
    i2cMaster.apb_hz = 40000000;
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto other_initialized = other_bus.init(h.bus_config);
    ASSERT_TRUE(other_initialized.has_value()) << error::toString(other_initialized.error());
    auto maximum = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 419430u);

    const uint8_t byte = 1;
    const auto write   = [&](i2c::Bus_arduino& target, std::optional<bus::WaitFor> stall) {
        auto cfg        = h.access_config;
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{target, cfg};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        EXPECT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
    };
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 1400000u);

    i2cMaster.apb_hz = 80000000;
    maximum          = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 209715u);
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 2800000u);
    write(other_bus, bus::WaitFor::ms(10));
    EXPECT_EQ(i2cMaster.stall_register, 800000u);
    write(h.bus, std::nullopt);
    EXPECT_EQ(i2cMaster.stall_register, 2800000u);
    EXPECT_EQ(trace.end_transmission_calls, 4u);
}
#elif defined(LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
TEST(ArduinoI2CTimeout, LegacyOwnedTimerProgramsEachLimit)
{
    namespace bus = ::lhal::v2::bus;
    using lhal_hostharness::i2cMaster;
    Harness h;
    i2cMaster        = {};
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto maximum = h.bus.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 53687091u);

    const uint8_t byte = 1;
    const auto write   = [&](std::optional<bus::WaitFor> stall) {
        auto cfg        = h.access_config;
        cfg.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, cfg};
        return accessor.write(data::ConstDataSpan{&byte, 1});
    };
    auto explicit_limit = write(bus::WaitFor::ms(10));
    ASSERT_TRUE(lhal_test_support::resultCompleted(explicit_limit))
        << lhal_test_support::resultDescription(explicit_limit);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 19u);

    h.access_config.stall_limit = bus::WaitFor::us(0);
    InspectableMasterAccessor accessor{h.bus, h.access_config};
    auto probed = accessor.probe();
    ASSERT_TRUE(probed.has_value()) << error::toString(probed.error());
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 21u);

    auto omitted = write(std::nullopt);
    ASSERT_TRUE(lhal_test_support::resultCompleted(omitted)) << lhal_test_support::resultDescription(omitted);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 3u);
    h.access_config.freq = 100000;
    auto changed_clock   = write(std::nullopt);
    ASSERT_TRUE(lhal_test_support::resultCompleted(changed_clock))
        << lhal_test_support::resultDescription(changed_clock);
    EXPECT_EQ(trace.set_clock_calls, 2u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 4u);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
    EXPECT_EQ(lhal_test_support::resultOperation(write(bus::WaitFor::us(maximum->microseconds() + 1))),
              error::error_t::UNSUPPORTED);
    EXPECT_EQ(trace.end_transmission_calls, 4u);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 4u);
}
#else
TEST(ArduinoI2CTimeout, FixedOwnedTimerAcceptsEqualityCountsTighterRequestAndRejectsAboveH)
{
    namespace bus = ::lhal::v2::bus;
    Harness h;
    auto initialized = h.bus.init(h.bus_config);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    auto maximum = h.bus.maxStallLimit();
#if defined(LHAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_FALSE(maximum.has_value());
    h.access_config.stall_limit = bus::WaitFor::us(1);
    InspectableMasterAccessor accessor{h.bus, h.access_config};
    auto rejected = accessor.write(data::ConstDataSpan{});
    EXPECT_EQ(lhal_test_support::resultOperation(rejected), error::error_t::UNSUPPORTED);
    EXPECT_EQ(trace.end_transmission_calls, 0u);
    return;
#else
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 3276u);
    const uint8_t byte = 1;
    for (auto stall : {bus::WaitFor::us(3276), bus::WaitFor::us(1000)}) {
        h.access_config.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, h.access_config};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
    }
    EXPECT_EQ(h.bus.timeoutDegradations(), 2u);
    const auto before = trace.end_transmission_calls;
    for (auto stall : {bus::WaitFor::us(0), bus::WaitFor::us(3277), bus::WaitFor::ms(60000)}) {
        h.access_config.stall_limit = stall;
        InspectableMasterAccessor accessor{h.bus, h.access_config};
        auto result = accessor.write(data::ConstDataSpan{&byte, 1});
        EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::UNSUPPORTED);
        EXPECT_EQ(accessor.accessEnding().ending(), bus::EndState::NotRun);
    }
    EXPECT_EQ(trace.end_transmission_calls, before);
#endif
}
#endif

// The host product runtime is POSIX and its portable I2C provider is not the
// Arduino one. A native policy is dispatched by the native type alone, so the
// ordinary BusView reaches the Arduino provider for a TwoWire all the same.
// Registry, facade and provider are real.
TEST(ArduinoI2CTimeout, AcquireFacadeExposesCounterBeforeNativeCallOncePerTransaction)
{
    namespace bus = ::lhal::v2::bus;
    Harness h;
    ::lhal::v2::ResourceDomain domain;
    lhal_test_support::LocallyBoundDomain bound{domain};
    bus::LocalBackend local{domain};
    // The bus borrows h.wire: close it before the harness goes away.
    struct CloseDomainAtExit {
        uint8_t domain;
        ~CloseDomainAtExit()
        {
            // The fake Wire callbacks observe the facade only while it is live.
            trace.observed_bus = nullptr;
            lhal_test_support::closeDomainBuses(domain);
        }
    } close_at_exit{local.ownerDomainId()};
    i2c::BusView view{&local};
    auto acquired = view.acquire(h.bus_config, native::borrowed(h.wire));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::IBus* facade = lhal_test_support::peekBus(acquired.value());
    ASSERT_NE(facade, nullptr);
    trace.observed_bus = facade;
    InspectableMasterAccessor accessor{*facade, h.access_config};
    uint8_t received = 0;
    auto result      = accessor.readRegister(0x12, &received, 1);
    ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
    EXPECT_EQ(facade->timeoutDegradations(), 1u);
    EXPECT_EQ(trace.degradations_at_wire, 1u);
    EXPECT_FALSE(trace.pending_nonstop);
}

// A local backend whose buses borrow native objects of the test: they are
// closed before those objects go away.
struct NativeAcquireFixture {
    ::lhal::v2::ResourceDomain domain;
    lhal_test_support::LocallyBoundDomain bound{domain};
    ::lhal::v2::bus::LocalBackend local{domain};
    i2c::BusView view{&local};

    ~NativeAcquireFixture()
    {
        lhal_test_support::closeDomainBuses(local.ownerDomainId());
    }
    size_t occupied() const
    {
        return ::lhal::v2::bus::GlobalBusRegistry::instance().occupiedCount(local.ownerDomainId());
    }
};

i2c::BusConfig wiring(int scl, int sda)
{
    i2c::BusConfig cfg;
    cfg.pin_scl = static_cast<::lhal::v2::types::gpio_number_t>(scl);
    cfg.pin_sda = static_cast<::lhal::v2::types::gpio_number_t>(sda);
    return cfg;
}

template <class T>
error::error_t errorOf(const ::lhal::v2::result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

// With pins the borrowed bus takes the pin identity: it is the one bus of
// those pins, whichever way they are asked for next.
TEST(ArduinoI2CNative, BorrowedWithPinsIsKeyedByThePins)
{
    TwoWire wire;
    TwoWire other_wire;
    NativeAcquireFixture f;
    auto acquired = f.view.acquire(wiring(22, 21), native::borrowed(wire));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());

    // The same wire and pins: the same bus.
    auto again = f.view.acquire(wiring(22, 21), native::borrowed(wire));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());
    EXPECT_EQ(f.occupied(), 1u);

    // The same pins through the portable and the logical path, and through
    // another native object: one bus per wiring.
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(other_wire))), error::error_t::INVALID_STATE);

    // The same wire with other pins or with none: one bus per native object.
    EXPECT_EQ(errorOf(f.view.acquire(wiring(32, 33), native::borrowed(wire))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(i2c::BusConfig{}, native::borrowed(wire))), error::error_t::INVALID_STATE);
    EXPECT_EQ(f.occupied(), 1u);

    // Closed, both the pins and the wire are free again.
    ASSERT_TRUE(f.view.close(acquired.value()).has_value());
    auto moved = f.view.acquire(wiring(32, 33), native::borrowed(wire));
    ASSERT_TRUE(moved.has_value()) << error::toString(moved.error());
    auto reused_pins = f.view.acquire(wiring(22, 21), native::borrowed(other_wire));
    ASSERT_TRUE(reused_pins.has_value()) << error::toString(reused_pins.error());
    EXPECT_EQ(f.occupied(), 2u);
}

// Without pins the bus is keyed by the native object; the wiring is whatever
// the lender configured.
TEST(ArduinoI2CNative, BorrowedWithoutPinsIsKeyedByTheNativeObject)
{
    TwoWire wire;
    TwoWire other_wire;
    NativeAcquireFixture f;
    auto acquired = f.view.acquire(i2c::BusConfig{}, native::borrowed(wire));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto again = f.view.acquire(i2c::BusConfig{}, native::borrowed(wire));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());

    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(wire))), error::error_t::INVALID_STATE);
    // Another object is another bus, with or without pins.
    auto other = f.view.acquire(i2c::BusConfig{}, native::borrowed(other_wire));
    ASSERT_TRUE(other.has_value()) << error::toString(other.error());
    EXPECT_NE(other.value(), acquired.value());
    EXPECT_EQ(f.occupied(), 2u);

    i2c::IBus* facade = lhal_test_support::peekBus(acquired.value());
    ASSERT_NE(facade, nullptr);
    i2c::MasterAccessConfig access{};
    access.address = 0x3C;
    access.freq    = 400000;
    i2c::MasterAccessor accessor{acquired.value(), access};
    uint8_t received = 0;
    auto result      = accessor.readRegister(0x12, &received, 1);
    EXPECT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
}

TEST(ArduinoI2CNative, OnePinOfThePairIsRejectedBeforeTheWireIsLookedAt)
{
    TwoWire wire;
    NativeAcquireFixture f;
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, -1), native::borrowed(wire))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(-1, 21), native::borrowed(wire))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(f.occupied(), 0u);
}

// Every refused or closed acquisition returns the identity it interned: a
// leak would fill the domain's table and fail the last acquisition here.
TEST(ArduinoI2CNative, RefusedAndClosedAcquisitionsReturnTheirNativeIdentity)
{
    constexpr size_t kRounds = ::lhal::v2::bus::GlobalBusRegistry::kCapacity + 2;
    TwoWire holder;
    std::vector<TwoWire> wires(kRounds);
    NativeAcquireFixture f;
    auto held = f.view.acquire(wiring(22, 21), native::borrowed(holder));
    ASSERT_TRUE(held.has_value()) << error::toString(held.error());
    for (auto& wire : wires) {
        // Refused on the pins held by another object.
        ASSERT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(wire))), error::error_t::INVALID_STATE);
        // Acquired and closed again.
        auto acquired = f.view.acquire(wiring(32, 33), native::borrowed(wire));
        ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
        ASSERT_TRUE(f.view.close(acquired.value()).has_value());
    }
    EXPECT_EQ(f.occupied(), 1u);
}

// A backend without a local domain (a remote one) cannot adopt a native
// object: refused before the backend or the object is used.
// ---- The default Wire through the portable path -----------------------------
// The portable Arduino I2C bus always begins the default Wire. The host's own
// portable provider is another framework, so the Arduino one is registered
// here the way the library registers the winner: its factory together with
// the native resource its buses use.
static_assert(::lhal::v2::bus::detail::HasPortableNativeIdentity<i2c::Bus_arduino, i2c::IBusConfig>::value,
              "the Arduino I2C backend must name the default Wire, or its portable bus is invisible to borrowed(Wire)");

::lhal::v2::bus::NativeIdentity defaultWireIdentity(const i2c::IBusConfig& cfg)
{
    return ::lhal::v2::bus::portableNativeIdentity<i2c::Bus_arduino, i2c::IBusConfig>(cfg);
}

struct PortableWireFixture {
    ::lhal::v2::bus::LocalPortableProvider<i2c::BusTraits> arduino{&i2c::makePortableBackend_arduino,
                                                                   &defaultWireIdentity};
    ::lhal::v2::ResourceDomain domain;
    lhal_test_support::LocallyBoundDomain bound{domain};
    ::lhal::v2::bus::LocalBackend local{domain};
    i2c::BusView view{&local};

    PortableWireFixture()
    {
        local.registerPortableProvider(arduino);
        resetTrace();
    }
    ~PortableWireFixture()
    {
        lhal_test_support::closeDomainBuses(local.ownerDomainId());
    }
    size_t occupied() const
    {
        return ::lhal::v2::bus::GlobalBusRegistry::instance().occupiedCount(local.ownerDomainId());
    }
};

// acquire(cfg) and acquire(cfg, native::borrowed(Wire)) reach the same Wire.
// Whichever comes second is refused, so closing one never ends the Wire
// under the other.
TEST(ArduinoI2CNative, DefaultWireBelongsToOneBusWhicheverPathComesFirst)
{
    PortableWireFixture f;
    auto portable = f.view.acquire(wiring(22, 21));
    ASSERT_TRUE(portable.has_value()) << error::toString(portable.error());
    EXPECT_EQ(lhal_test_support::peekBus(portable.value())->backendKind(), ::lhal::v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(trace.wire_begin_calls, 1u);

    // The borrowed path: without pins, with other pins, with the same pins.
    EXPECT_EQ(errorOf(f.view.acquire(i2c::BusConfig{}, native::borrowed(Wire))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(32, 33), native::borrowed(Wire))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(Wire))), error::error_t::INVALID_STATE);
    // The same request is still the same bus; another TwoWire is another resource.
    auto again = f.view.acquire(wiring(22, 21));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), portable.value());
    TwoWire other;
    auto second = f.view.acquire(i2c::BusConfig{}, native::borrowed(other));
    ASSERT_TRUE(second.has_value()) << error::toString(second.error());
    EXPECT_EQ(f.occupied(), 2u);
    EXPECT_EQ(trace.wire_begin_calls, 1u);
    EXPECT_EQ(trace.wire_end_calls, 0u);

    ASSERT_TRUE(f.view.close(portable.value()).has_value());
    EXPECT_EQ(trace.wire_end_calls, 1u);

    // acquireTracked(cfg, native::borrowed(...)) reports created=true on first publish,
    // created=false on hit, and acquireOpen reuses the borrowed bus with created=false.
    auto tracked_first = f.view.acquireTracked(wiring(22, 21), native::borrowed(Wire));
    ASSERT_TRUE(tracked_first.has_value()) << error::toString(tracked_first.error());
    EXPECT_TRUE(tracked_first.value().created);
    auto tracked_hit = f.view.acquireTracked(wiring(22, 21), native::borrowed(Wire));
    ASSERT_TRUE(tracked_hit.has_value()) << error::toString(tracked_hit.error());
    EXPECT_FALSE(tracked_hit.value().created);
    EXPECT_EQ(tracked_hit.value().handle, tracked_first.value().handle);
    auto opened = f.view.acquireOpen(wiring(22, 21));
    ASSERT_TRUE(opened.has_value()) << error::toString(opened.error());
    EXPECT_FALSE(opened.value().created);
    EXPECT_EQ(opened.value().handle, tracked_first.value().handle);
    ASSERT_TRUE(f.view.close(tracked_first.value().handle).has_value());
    EXPECT_EQ(trace.wire_end_calls, 1u);  // borrowed Wire is never ended by HAL close

    // The other order: the borrowed bus holds the Wire, the portable path is refused
    // before it begins the Wire again.
    auto borrowed = f.view.acquire(i2c::BusConfig{}, native::borrowed(Wire));
    ASSERT_TRUE(borrowed.has_value()) << error::toString(borrowed.error());
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21))), error::error_t::INVALID_STATE);
    EXPECT_EQ(trace.wire_begin_calls, 1u);
    EXPECT_EQ(f.occupied(), 2u);
    // A borrowed Wire is the lender's to end.
    ASSERT_TRUE(f.view.close(borrowed.value()).has_value());
    EXPECT_EQ(trace.wire_end_calls, 1u);

    auto reopened = f.view.acquire(wiring(22, 21));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_EQ(trace.wire_begin_calls, 2u);
}

TEST(ArduinoI2CNative, BackendWithoutALocalDomainIsUnsupported)
{
    TwoWire wire;
    resetTrace();
    lhal_test_support::NoLocalDomainBackend remote_like;
    auto acquired =
        i2c::NativeProvider<native::Borrowed<TwoWire>>::acquire(remote_like, wiring(22, 21), native::borrowed(wire));
    EXPECT_EQ(errorOf(acquired), error::error_t::UNSUPPORTED);
    EXPECT_EQ(remote_like.calls, 0u);
    EXPECT_EQ(trace.begin_transmission_calls, 0u);
}

TEST(ArduinoI2CShortWrite, PrefixShortReturnsBufferOverflowWithoutEndTransmission)
{
    Harness harness;
    harness.init();
    trace.short_write = ShortWriteCall::First;

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint16_t{0x1234}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(transferred));
    EXPECT_EQ(lhal_test_support::resultError(transferred), error::error_t::BUFFER_OVERFLOW);
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{1});
    EXPECT_EQ(trace.end_transmission_calls, size_t{0});

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
}

TEST(ArduinoI2CShortWrite, ReadLargerThanWireBufferReturnsBufferOverflowBeforeStart)
{
    Harness harness;
    harness.init();

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    auto limit = harness.bus.capabilities().limit(::lhal::v2::bus::BusLimit::MaxAtomicRxBytes);
    ASSERT_TRUE(limit.has_value());
    std::vector<uint8_t> rx(static_cast<size_t>(limit.value()) + 1u);
    auto transferred =
        accessor.transfer(i2c::TransferDesc{}, data::ConstDataSpan{}, data::DataSpan{rx.data(), rx.size()});
    ASSERT_FALSE(lhal_test_support::resultCompleted(transferred));
    EXPECT_EQ(lhal_test_support::resultError(transferred), error::error_t::BUFFER_OVERFLOW);
    EXPECT_EQ(trace.begin_transmission_calls, size_t{0});

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
}

TEST(ArduinoI2CShortWrite, PayloadShortReturnsBufferOverflowWithoutEndTransmission)
{
    Harness harness;
    harness.init();
    trace.short_write = ShortWriteCall::Second;

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint8_t{0x42}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(transferred));
    EXPECT_EQ(lhal_test_support::resultError(transferred), error::error_t::BUFFER_OVERFLOW);
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{2});
    EXPECT_EQ(trace.end_transmission_calls, size_t{0});

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
}

TEST(ArduinoI2CShortWrite, SuccessEndsOnceAndReportsPayloadTotalsAndConfig)
{
    Harness harness;
    harness.init();

    InspectableMasterAccessor accessor{harness.bus, harness.access_config};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[]{0xA1, 0xB2, 0xC3};
    auto transferred = accessor.transfer(i2c::TransferDesc{uint8_t{0x42}},
                                         data::ConstDataSpan{payload, sizeof(payload)}, data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transferred))
        << "err=" << error::toString(lhal_test_support::resultError(transferred));
    EXPECT_EQ(lhal_test_support::resultValuePointer(transferred)->tx, sizeof(payload));
    EXPECT_EQ(lhal_test_support::resultValuePointer(transferred)->rx, size_t{0});
    EXPECT_EQ(trace.begin_transmission_calls, size_t{1});
    EXPECT_EQ(trace.write_calls, size_t{2});
    EXPECT_EQ(trace.write_sizes[0], size_t{1});
    EXPECT_EQ(trace.write_sizes[1], sizeof(payload));
    EXPECT_EQ(trace.end_transmission_calls, size_t{1});
    EXPECT_EQ(trace.address, harness.access_config.address);
    EXPECT_TRUE(trace.send_stop);
    EXPECT_EQ(trace.set_clock_calls, size_t{1});
    EXPECT_EQ(trace.clock_hz, harness.access_config.freq);
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
    EXPECT_EQ(trace.set_timeout_calls, size_t{2});
    EXPECT_EQ(trace.wire_timeout_ms, 65535u);
    EXPECT_EQ(harness.wire.getTimeOut(), 50u);
#else
    EXPECT_EQ(trace.set_timeout_calls, 0u);
#endif
    EXPECT_EQ(harness.bus.getConfig().pin_sda, harness.bus_config.pin_sda);
    EXPECT_EQ(harness.bus.getConfig().pin_scl, harness.bus_config.pin_scl);

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
}

TEST(ArduinoI2cShortWrite, UnobservableBorrowedFaultDoesNotQuarantinePermanently)
{
    resetTrace();
    TwoWire wire;
    i2c::Bus_arduino bus;
    i2c::IBusConfig cfg{};
    cfg.pin_sda = -1;
    cfg.pin_scl = -1;
    ASSERT_TRUE(bus.init(cfg, native::borrowed(wire)).has_value());

    InspectableMasterAccessor accessor;
    ASSERT_TRUE(accessor.bind(bus).has_value());
    i2c::MasterAccessConfig acfg{};
    acfg.address = 0x3C;
    acfg.freq    = 100000;
    ASSERT_TRUE(accessor.setConfig(acfg).has_value());

    const uint8_t tx[1] = {0xAA};
    ASSERT_TRUE(accessor.beginAccess().has_value());
    trace.end_transmission_result = 5;  // TIMEOUT_ERROR
    auto failed                   = accessor.write(tx, sizeof(tx));
    EXPECT_EQ(lhal_test_support::resultOperation(failed), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(accessor.accessEnding().ending(), ::lhal::v2::bus::EndState::Released);
    ASSERT_TRUE(accessor.endAccess().has_value());

    trace.end_transmission_result = 0;
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto ok = accessor.write(tx, sizeof(tx));
    EXPECT_TRUE(ok.has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());
}

#if defined(ESP_PLATFORM)
TEST(ArduinoI2cShortWrite, ObservableOwnedFaultWithLowLinesStucksAndRecovers)
{
    resetTrace();
    lhal_hostharness::i2cLineLevel = 1;
    i2c::Bus_arduino bus;
    i2c::IBusConfig cfg{};
    cfg.pin_sda = 21;
    cfg.pin_scl = 22;
    ASSERT_TRUE(bus.init(cfg).has_value());

    InspectableMasterAccessor accessor;
    ASSERT_TRUE(accessor.bind(bus).has_value());
    i2c::MasterAccessConfig acfg{};
    acfg.address = 0x3C;
    acfg.freq    = 100000;
    ASSERT_TRUE(accessor.setConfig(acfg).has_value());

    const uint8_t tx[1]            = {0x55};
    lhal_hostharness::i2cLineLevel = 0;
    trace.end_transmission_result  = 4;  // I2C_BUS_ERROR
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto stuck = accessor.write(tx, sizeof(tx));
    EXPECT_EQ(lhal_test_support::resultOperation(stuck), error::error_t::I2C_BUS_ERROR);
    EXPECT_EQ(accessor.accessEnding().ending(), ::lhal::v2::bus::EndState::Stuck);
    EXPECT_EQ(accessor.accessEnding().endingError(), error::error_t::TIMEOUT_ERROR);
    auto ended = accessor.endAccess();
    EXPECT_FALSE(ended.has_value());

    auto blocked = accessor.beginAccess();
    EXPECT_FALSE(blocked.has_value());

    lhal_hostharness::i2cLineLevel = 1;
    trace.end_transmission_result  = 0;
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto ok = accessor.write(tx, sizeof(tx));
    EXPECT_TRUE(ok.has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());
}

TEST(ArduinoI2cShortWrite, ObservableOwnedNoAckDoesNotRebuildOrStuck)
{
    resetTrace();
    lhal_hostharness::i2cLineLevel = 0;  // e.g. QEMU esp32 without external pull-ups
    i2c::Bus_arduino bus;
    i2c::IBusConfig cfg{};
    cfg.pin_sda = 21;
    cfg.pin_scl = 22;
    ASSERT_TRUE(bus.init(cfg).has_value());
    const size_t begin_after_init = trace.wire_begin_calls;

    InspectableMasterAccessor accessor;
    ASSERT_TRUE(accessor.bind(bus).has_value());
    i2c::MasterAccessConfig acfg{};
    acfg.address = 0x08;
    acfg.freq    = 100000;
    ASSERT_TRUE(accessor.setConfig(acfg).has_value());

    const uint8_t tx[1]           = {0x00};
    trace.end_transmission_result = 2;  // I2C_NO_ACK
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto nack = accessor.write(tx, sizeof(tx));
    EXPECT_EQ(lhal_test_support::resultOperation(nack), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(accessor.accessEnding().ending(), ::lhal::v2::bus::EndState::Released);
    EXPECT_EQ(trace.wire_end_calls, 0u);
    EXPECT_EQ(trace.wire_begin_calls, begin_after_init);
    ASSERT_TRUE(accessor.endAccess().has_value());
}
#endif

}  // namespace

TwoWire Wire;

bool TwoWire::begin()
{
    ++trace.wire_begin_calls;
    return true;
}

bool TwoWire::begin(int, int, uint32_t)
{
    ++trace.wire_begin_calls;
    return true;
}

bool TwoWire::end()
{
    ++trace.wire_end_calls;
    return true;
}

bool TwoWire::setClock(uint32_t frequency)
{
    ++trace.set_clock_calls;
    trace.clock_hz = frequency;
    // The legacy Wire core restores the timer when it changes the clock.
#if defined(LHAL_TEST_ARDUINO_ESP32_3_1)
    lhal_hostharness::i2cMaster.stall_register = I2C_TIME_OUT_REG_V;
#elif defined(LHAL_TEST_ARDUINO_ESP32_LEGACY_I2C)
    lhal_hostharness::i2cMaster.stall_register = I2C_TIME_OUT_VALUE_V;
#endif
    return true;
}

#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
void TwoWire::setTimeOut(uint16_t timeout_ms)
{
    ++trace.set_timeout_calls;
    _timeout_ms      = timeout_ms;
    trace.timeout_ms = timeout_ms;
}
#endif

void TwoWire::beginTransmission(uint8_t address)
{
    if (trace.pending_nonstop) trace.stale_pending = true;
    ++trace.begin_transmission_calls;
    trace.address = address;
}

size_t TwoWire::write(const uint8_t*, size_t size)
{
    const size_t call = ++trace.write_calls;
    if (call <= trace.write_sizes.size()) {
        trace.write_sizes[call - 1] = size;
    }
    const bool short_write = (trace.short_write == ShortWriteCall::First && call == 1) ||
                             (trace.short_write == ShortWriteCall::Second && call == 2);
    return short_write && size > 0 ? size - 1 : size;
}

uint8_t TwoWire::endTransmission(bool send_stop)
{
    ++trace.end_transmission_calls;
    trace.pending_nonstop = !send_stop;
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
    trace.wire_timeout_ms = getTimeOut();
#endif
    if (trace.observed_bus) trace.degradations_at_wire = trace.observed_bus->timeoutDegradations();
    if (trace.end_hook) trace.end_hook();
    trace.send_stop = send_stop;
    return trace.end_transmission_result;
}

size_t TwoWire::requestFrom(uint8_t, size_t size, bool send_stop)
{
    ++trace.request_calls;
    if (send_stop) trace.pending_nonstop = false;
    if (trace.observed_bus) trace.degradations_at_wire = trace.observed_bus->timeoutDegradations();
    return size;
}

int TwoWire::read()
{
    return 0x5a;
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
