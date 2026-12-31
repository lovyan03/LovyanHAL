// SPDX-License-Identifier: MIT
// The binding of a Hal: begin() decides once what it talks to, end() closes
// the buses of that binding and lets it begin again. The remote side of the
// same contract (a real peer) lives in test_tcp_remote_server.

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/transfer_result_assert.hpp"
#include <LovyanHAL_remote.hpp>
#include <lhal/v2/hal/remote/server_adapter.hpp>
#include <lhal/v2/hal/remote/server_bus_pool.hpp>
#include <lhal/v2/hal/remote/server_handler.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

using namespace lhal::v2;
using lhal_test_support::resultError;

template <typename R>
void expectError(const R& r, error::error_t expected)
{
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), expected) << "err=" << error::toString(r.error());
}

void expectOk(const result_t<void>& r)
{
    ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
}

template <typename R>
void expectOkValue(const R& r)
{
    ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
}

i2c::BusConfig localWiring(void)
{
    return i2c::BusConfig{}.setPinScl(22).setPinSda(21);
}

void expectLocalI2CAcquire(Hal& hal)
{
    auto acq = hal.I2C.acquire(localWiring());
    expectOkValue(acq);
}

// A registry bus whose teardown result the test chooses.
class FakeI2cBus : public i2c::IBus {
public:
    bus::CloseOutcome close_outcome = bus::CloseOutcome::success();
    int close_calls                 = 0;
    // Runs inside the teardown, that is while an end() is closing the buses.
    std::function<void()> during_close;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        if (during_close) {
            during_close();
        }
        return close_outcome;
    }
};

// One 8-pin port whose whole-port read (what the watch poll does) the test
// can hold, to stop a poll pass in the middle of the slot table.
class HeldPort : public gpio::IPort {
public:
    void holdReads(void)
    {
        std::lock_guard<std::mutex> lock{_m};
        _hold = true;
    }
    void waitUntilReading(void)
    {
        std::unique_lock<std::mutex> lock{_m};
        _cv.wait(lock, [this] { return _reading; });
    }
    void releaseReads(void)
    {
        {
            std::lock_guard<std::mutex> lock{_m};
            _hold = false;
        }
        _cv.notify_all();
    }
    void setLevel(uint8_t bit, bool level)
    {
        std::lock_guard<std::mutex> lock{_m};
        _state = level ? (_state | (1u << bit)) : (_state & ~(1u << bit));
    }

protected:
    void _writePinEncoded(uint32_t encoded_num, bool value) override
    {
        setLevel(static_cast<uint8_t>(encoded_num), value);
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        std::lock_guard<std::mutex> lock{_m};
        return (_state & (1u << encoded_num)) != 0;
    }
    result_t<void> _setPinModeEncoded(uint32_t, types::gpio_mode_t) override
    {
        return {};
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<types::gpio_local_pin_t>(encoded_num);
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin_index) const override
    {
        return pin_index;
    }
    uint32_t _readPortAll() override
    {
        std::unique_lock<std::mutex> lock{_m};
        _reading = true;
        _cv.notify_all();
        _cv.wait(lock, [this] { return !_hold; });
        _reading = false;
        return _state;
    }
    void _writePortMasked(uint32_t set_mask, uint32_t clear_mask) override
    {
        std::lock_guard<std::mutex> lock{_m};
        _state = (_state & ~clear_mask) | set_mask;
    }

private:
    std::mutex _m;
    std::condition_variable _cv;
    uint32_t _state = 0;
    bool _hold      = false;
    bool _reading   = false;
};

// An expander for slots 1 and above.
struct ExpanderGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t) const override
    {
        return &port;
    }
    gpio::IPort* getPort(uint8_t) const override
    {
        return &port;
    }
    uint16_t getPinCount() const override
    {
        return 8;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }

    mutable HeldPort port;
};

// Lines that idle high: enough to open a software slave on them.
class IdleSlaveLines : public i2c::SlaveLineDriver {
public:
    bool readScl() const override
    {
        return true;
    }
    bool readSda() const override
    {
        return true;
    }
    void pullSdaLow(bool) override
    {
    }
    void pullSclLow(bool) override
    {
    }
};

void countEdges(void* ctx, types::gpio_number_t, bool, gpio::GPIOGroup::Edge)
{
    static_cast<std::atomic<int>*>(ctx)->fetch_add(1);
}

// File a fake bus under `domain`, as if one of its Hal objects had acquired it.
i2c::BusHandle fileFakeBus(uint8_t domain, int scl, FakeI2cBus** made_out = nullptr)
{
    const auto key = bus::ResourceKey::fromPins(
        types::bus_kind_t::I2C, {static_cast<types::gpio_number_t>(scl), static_cast<types::gpio_number_t>(scl + 1)});
    auto token = bus::GlobalBusRegistry::instance().acquireOrFind(
        domain, types::bus_kind_t::I2C, bus::BusRole::Master, key, [&]() -> result_t<std::unique_ptr<bus::IBus>> {
            auto made = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
            if (made_out != nullptr) *made_out = made.get();
            return std::unique_ptr<bus::IBus>(std::move(made));
        });
    EXPECT_TRUE(token.has_value()) << "err=" << error::toString(token.error());
    return token.has_value() ? i2c::BusHandle{token.value()} : i2c::BusHandle{};
}

i2c::MasterAccessConfig device(void)
{
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x40;
    return cfg;
}

size_t busesOf(const Hal& hal)
{
    return bus::GlobalBusRegistry::instance().occupiedCount(hal.resourceDomain().ownerDomainId());
}

}  // namespace

// Constructed is not bound: no bus, no pin of the device, nothing to end.
TEST(HalBinding, UnboundHalReportsNotConnected)
{
    Hal hal;

    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    expectError(hal.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);
    expectError(hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21)), error::error_t::NOT_CONNECTED);
    expectError(hal.I2C.commitBuses(lhal::v2::bus::WaitForever{}), error::error_t::NOT_CONNECTED);

    expectError(hal.SPI.acquire(spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19)),
                error::error_t::NOT_CONNECTED);
    expectError(hal.SPI.acquire(spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19)),
                error::error_t::NOT_CONNECTED);
    expectError(hal.SPI.commitBuses(lhal::v2::bus::WaitForever{}), error::error_t::NOT_CONNECTED);

    expectError(hal.UART.acquire(uart::BusConfig{}), error::error_t::NOT_CONNECTED);
    expectError(hal.UART.acquire(uart::LogicalBusConfig{}.setPinTx(17).setPinRx(16)), error::error_t::NOT_CONNECTED);
    expectError(hal.UART.commitBuses(lhal::v2::bus::WaitForever{}), error::error_t::NOT_CONNECTED);

    expectError(hal.I2S.acquire(i2s::IBusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2)),
                error::error_t::NOT_CONNECTED);
    expectError(hal.I2S.acquire(i2s::LogicalBusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2)),
                error::error_t::NOT_CONNECTED);
    expectError(hal.I2S.commitBuses(lhal::v2::bus::WaitForever{}), error::error_t::NOT_CONNECTED);

    expectError(remote::pump(hal), error::error_t::NOT_CONNECTED);

    // The device's pins are the ones without a slot. Other slots keep their
    // own answer.
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    expectError(hal.Gpio.tryGetPin(5), error::error_t::NOT_CONNECTED);
    expectError(hal.Gpio.tryGetPin(types::makeGpioNumber(1, 5)), error::error_t::INVALID_ARGUMENT);
    expectError(hal.Gpio.tryGetPin(-1), error::error_t::INVALID_ARGUMENT);

    expectOk(hal.end());
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
}

TEST(HalBinding, BeginWithoutArgumentsBindsLocalAndIsIdempotent)
{
    Hal hal;

    expectOk(hal.begin());
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    ASSERT_NE(hal.backend(), nullptr);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    expectLocalI2CAcquire(hal);
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    expectOkValue(hal.Gpio.tryGetPin(5));

    auto* backend = hal.backend();
    expectOk(hal.begin());
    EXPECT_EQ(hal.backend(), backend);
    expectLocalI2CAcquire(hal);
    expectOk(hal.end());
}

// Naming the device is a one-time decision, the local device included.
TEST(HalBinding, BeginThatNamesTheDeviceIsRefusedTheSecondTime)
{
    const char* endpoints[] = {nullptr, "", "local"};

    for (const char* endpoint : endpoints) {
        Hal hal;
        expectOk(remote::connect(hal, endpoint));
        ASSERT_NE(hal.backend(), nullptr);
        EXPECT_TRUE(hal.Gpio.hasGPIO(0));
        expectLocalI2CAcquire(hal);

        auto* backend = hal.backend();
        expectError(remote::connect(hal, endpoint), error::error_t::INVALID_STATE);
        expectError(remote::connect(hal, "local"), error::error_t::INVALID_STATE);
        expectError(remote::connect(hal, "uart:/nonexistent/path"), error::error_t::INVALID_STATE);
        expectError(remote::connect(hal, "tcp:127.0.0.1:1"), error::error_t::INVALID_STATE);
        // The form without arguments only asks for the local binding it has.
        expectOk(hal.begin());
        EXPECT_EQ(hal.backend(), backend);
        EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
        expectLocalI2CAcquire(hal);
        expectOk(hal.end());
    }
}

TEST(HalBinding, BeginRejectsInvalidEndpointGrammarAndStaysUnbound)
{
    Hal hal;

    expectError(remote::connect(hal, "bogus"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "uart"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "LOCAL"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:hostonly"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp::80"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:host:"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:127.0.0.1:0"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:127.0.0.1:65536"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:127.0.0.1:12a"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:[::1"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:[::1]80"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:[]:80"), error::error_t::INVALID_ARGUMENT);
    expectError(remote::connect(hal, "tcp:::1:80"), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    expectOk(hal.begin());
    expectOk(hal.end());
}

TEST(HalBinding, FailedRemoteBeginLeavesTheHalUnbound)
{
    Hal hal;

    auto remote = remote::connect(hal, "uart:/nonexistent/path");
    ASSERT_FALSE(remote.has_value());
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    auto tcp_fail = remote::connect(hal, "tcp:127.0.0.1:1");
    ASSERT_FALSE(tcp_fail.has_value());
    EXPECT_NE(tcp_fail.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    // Bracketed IPv6 syntax is accepted by parseEndpoint and reaches connect().
    auto ipv6_fail = remote::connect(hal, "tcp:[::1]:1");
    ASSERT_FALSE(ipv6_fail.has_value());
    EXPECT_TRUE(ipv6_fail.error() == error::error_t::IO_ERROR || ipv6_fail.error() == error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    // Nothing was decided: any device can still be named.
    expectOk(remote::connect(hal, "local"));
    expectLocalI2CAcquire(hal);
    expectOk(hal.end());
}

// end() closes idle buses, an Accessor still bound to one included, empties
// slot 0, and leaves the Hal ready for another begin.
TEST(HalBinding, EndClosesIdleBusesAndUnbinds)
{
    Hal hal;
    expectOk(hal.begin());
    auto acquired = hal.I2C.acquire(localWiring());
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    FakeI2cBus* fake = nullptr;
    auto fake_handle = fileFakeBus(hal.resourceDomain().ownerDomainId(), 40, &fake);
    ASSERT_TRUE(fake_handle.valid());
    i2c::MasterAccessor dormant{fake_handle, device()};
    ASSERT_TRUE(dormant.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(dormant.endAccess().has_value());
    ASSERT_EQ(busesOf(hal), 2u);
    ASSERT_TRUE(
        hal.Gpio.setWatchSink([](void*, types::gpio_number_t, bool, gpio::GPIOGroup::Edge) {}, nullptr).has_value());
    ASSERT_EQ(hal.Services.size(), 1u);

    expectOk(hal.end());
    EXPECT_EQ(busesOf(hal), 0u);
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.Services.size(), 0u) << "the watch sink leaves with the device";
    expectError(hal.Gpio.tryGetPin(5), error::error_t::NOT_CONNECTED);
    expectError(hal.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);

    // Handles and Accessors from before report CLOSED.
    EXPECT_EQ(resultError(dormant.beginAccess(bus::WaitFor::ms(0))), error::error_t::CLOSED);
    EXPECT_EQ(resultError(hal.I2C.close(acquired.value())), error::error_t::NOT_CONNECTED);
    EXPECT_EQ(resultError(bus::GlobalBusRegistry::instance().close(acquired.value().token())), error::error_t::CLOSED);

    expectOk(hal.end());

    expectOk(hal.begin());
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    auto again = hal.I2C.acquire(localWiring());
    ASSERT_TRUE(again.has_value()) << "err=" << error::toString(again.error());
    EXPECT_NE(again.value(), acquired.value());
    expectOk(hal.end());
}

// An Access in progress is not cut off: end() changes nothing and says BUSY.
TEST(HalBinding, EndIsBusyWhileAnAccessIsInProgress)
{
    Hal hal;
    expectOk(hal.begin());
    auto* backend = hal.backend();
    auto handle   = fileFakeBus(hal.resourceDomain().ownerDomainId(), 42);
    ASSERT_TRUE(handle.valid());
    i2c::MasterAccessor accessor{handle, device()};
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(0)).has_value());

    expectError(hal.end(), error::error_t::BUSY);
    EXPECT_EQ(hal.backend(), backend);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(busesOf(hal), 1u);
    expectLocalI2CAcquire(hal);
    EXPECT_TRUE(accessor.inAccess());

    ASSERT_TRUE(accessor.endAccess().has_value());
    expectOk(hal.end());
    EXPECT_EQ(busesOf(hal), 0u);
}

// A remote peer that still names a bus by its wire ID keeps it open.
TEST(HalBinding, EndIsBusyWhileABusHasRemoteWireIds)
{
    Hal hal;
    expectOk(hal.begin());
    auto handle    = fileFakeBus(hal.resourceDomain().ownerDomainId(), 44);
    auto& registry = bus::GlobalBusRegistry::instance();
    ASSERT_TRUE(registry.retainWireRef(handle.token()).has_value());

    expectError(hal.end(), error::error_t::BUSY);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    EXPECT_NE(hal.backend(), nullptr);
    EXPECT_EQ(busesOf(hal), 1u);

    ASSERT_TRUE(registry.releaseWireRef(handle.token()).has_value());
    expectOk(hal.end());
}

// An expander the application registered is the application's to remove.
TEST(HalBinding, EndIsBusyWhileAnExpanderIsRegistered)
{
    Hal hal;
    expectOk(hal.begin());
    const gpio::IGPIO* device_gpio = hal.Gpio.getGPIO(0);
    ASSERT_NE(device_gpio, nullptr);
    ASSERT_TRUE(hal.Gpio.addGPIO(device_gpio, 3).has_value());
    auto handle = hal.I2C.acquire(localWiring());
    ASSERT_TRUE(handle.has_value()) << "err=" << error::toString(handle.error());

    expectError(hal.end(), error::error_t::BUSY);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    EXPECT_NE(hal.backend(), nullptr);
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(busesOf(hal), 1u) << "nothing is closed by a refused end()";
    // A refused end() is over: expanders can be registered again.
    expectOk(hal.Gpio.addGPIO(device_gpio, 4));
    ASSERT_TRUE(hal.Gpio.removeGPIO(4).has_value());

    ASSERT_TRUE(hal.Gpio.removeGPIO(3).has_value());
    expectOk(hal.end());
}

// A bus that cannot be closed keeps the domain in Ending: the buses that
// did close stay closed, begin() waits, and end() again finishes the rest.
TEST(HalBinding, EndThatCannotCloseABusStaysEndingUntilRetried)
{
    Hal hal;
    expectOk(hal.begin());
    const uint8_t domain = hal.resourceDomain().ownerDomainId();
    auto closes          = hal.I2C.acquire(localWiring());
    ASSERT_TRUE(closes.has_value()) << "err=" << error::toString(closes.error());
    FakeI2cBus* stuck = nullptr;
    auto stuck_handle = fileFakeBus(domain, 46, &stuck);
    ASSERT_TRUE(stuck_handle.valid());
    stuck->close_outcome = bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
    i2c::MasterAccessor accessor{stuck_handle, device()};

    expectError(hal.end(), error::error_t::IO_ERROR);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(busesOf(hal), 1u) << "the bus that could be closed is gone";
    EXPECT_TRUE(hal.Gpio.hasGPIO(0)) << "the device stays until every bus is closed";
    // The old handles are closed, the failed one included.
    EXPECT_EQ(resultError(accessor.beginAccess(bus::WaitFor::ms(0))), error::error_t::CLOSED);
    expectError(hal.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);
    expectError(hal.begin(), error::error_t::BUSY);
    expectError(remote::connect(hal, "local"), error::error_t::BUSY);
    Hal sharing{hal.resourceDomain()};
    expectError(sharing.begin(), error::error_t::BUSY);
    // An expander registered now would be left behind when end() finishes.
    ExpanderGPIO expander;
    expectError(hal.Gpio.addGPIO(&expander, 1), error::error_t::BUSY);

    // Still failing: still Ending.
    expectError(hal.end(), error::error_t::IO_ERROR);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);
    EXPECT_EQ(stuck->close_calls, 2);
    expectError(hal.Gpio.addGPIO(&expander, 1), error::error_t::BUSY);

    stuck->close_outcome = bus::CloseOutcome::success();
    expectOk(hal.end());
    EXPECT_EQ(busesOf(hal), 0u);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_FALSE(hal.Gpio.hasExpander());
    // Finished: the group takes expanders again.
    expectOk(hal.Gpio.addGPIO(&expander, 1));
    ASSERT_TRUE(hal.Gpio.removeGPIO(1).has_value());

    expectOk(hal.begin());
    expectLocalI2CAcquire(hal);
    expectOk(hal.end());
}

// A teardown that reports it changed nothing leaves the bus live under its
// old handle, so the binding is as it was and the error is reported.
TEST(HalBinding, EndThatClosesNothingLeavesTheBindingAsItWas)
{
    Hal hal;
    expectOk(hal.begin());
    auto* backend       = hal.backend();
    FakeI2cBus* fake    = nullptr;
    auto handle         = fileFakeBus(hal.resourceDomain().ownerDomainId(), 48, &fake);
    fake->close_outcome = bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR);
    i2c::MasterAccessor accessor{handle, device()};

    expectError(hal.end(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    EXPECT_EQ(hal.backend(), backend);
    EXPECT_EQ(busesOf(hal), 1u);
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());
    expectLocalI2CAcquire(hal);
    ExpanderGPIO expander;
    expectOk(hal.Gpio.addGPIO(&expander, 1));
    ASSERT_TRUE(hal.Gpio.removeGPIO(1).has_value());

    fake->close_outcome = bus::CloseOutcome::success();
    expectOk(hal.end());
    EXPECT_EQ(busesOf(hal), 0u);
}

// Part-way closed is not "as it was": a bus whose teardown changed nothing
// is closed for its old handles too, whichever bus was torn down first.
TEST(HalBinding, PartialEndClosesTheHandleOfABusItCouldNotTouch)
{
    for (const bool untouched_first : {true, false}) {
        SCOPED_TRACE(untouched_first ? "the untouched bus is torn down first" : "the untouched bus is torn down last");
        Hal hal;
        expectOk(hal.begin());
        const uint8_t domain  = hal.resourceDomain().ownerDomainId();
        FakeI2cBus* untouched = nullptr;
        i2c::BusHandle untouched_handle;
        if (untouched_first) {
            untouched_handle = fileFakeBus(domain, 54, &untouched);
        }
        auto closes = hal.I2C.acquire(localWiring());
        ASSERT_TRUE(closes.has_value()) << "err=" << error::toString(closes.error());
        if (!untouched_first) {
            untouched_handle = fileFakeBus(domain, 54, &untouched);
        }
        ASSERT_NE(untouched, nullptr);
        untouched->close_outcome = bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR);
        i2c::MasterAccessor accessor{untouched_handle, device()};

        expectError(hal.end(), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);
        EXPECT_EQ(hal.backend(), nullptr);
        EXPECT_EQ(busesOf(hal), 1u);
        EXPECT_EQ(resultError(accessor.beginAccess(bus::WaitFor::ms(0))), error::error_t::CLOSED);
        EXPECT_FALSE(accessor.inAccess());

        untouched->close_outcome = bus::CloseOutcome::success();
        expectOk(hal.end());
        EXPECT_EQ(busesOf(hal), 0u);
        EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    }
}

// While end() is closing the buses, the domain is neither bound nor
// unbound for anybody else: every begin() and end() of it, the same Hal's
// included, is told BUSY, a bus built on its resources is refused, and so
// is a new expander.
TEST(HalBinding, WhileEndRunsNothingElseBindsEndsOrOpensABus)
{
    ResourceDomain domain;
    Hal hal{domain};
    Hal sharing{domain};
    expectOk(hal.begin());
    FakeI2cBus* fake = nullptr;
    fileFakeBus(domain.ownerDomainId(), 56, &fake);
    ASSERT_NE(fake, nullptr);
    ExpanderGPIO expander;

    struct Seen {
        error::error_t begin_same   = error::error_t::OK;
        error::error_t begin_named  = error::error_t::OK;
        error::error_t end_same     = error::error_t::OK;
        error::error_t begin_other  = error::error_t::OK;
        error::error_t end_other    = error::error_t::OK;
        error::error_t software_bus = error::error_t::OK;
        error::error_t facade_bus   = error::error_t::OK;
        error::error_t expander     = error::error_t::OK;
        DomainBinding binding       = DomainBinding::Unbound;
        int closes                  = 0;
    } seen;
    fake->during_close = [&]() {
        ++seen.closes;
        seen.binding     = domain.binding();
        seen.begin_same  = resultError(hal.begin());
        seen.begin_named = resultError(remote::connect(hal, "local"));
        seen.end_same    = resultError(hal.end());
        seen.begin_other = resultError(sharing.begin());
        seen.end_other   = resultError(sharing.end());
        i2c::Bus_software software;
        software.bindLocalResources(domain.localResources());
        seen.software_bus = resultError(software.init(localWiring()));
        i2c::Bus facade;
        facade.bindLocalResources(domain.localResources());
        seen.facade_bus = resultError(facade.init(localWiring()));
        seen.expander   = resultError(domain.gpio().addGPIO(&expander, 1));
    };

    expectOk(hal.end());
    ASSERT_EQ(seen.closes, 1);
    EXPECT_EQ(seen.binding, DomainBinding::Local) << "the binding is published when end() has settled";
    EXPECT_EQ(seen.begin_same, error::error_t::BUSY);
    EXPECT_EQ(seen.begin_named, error::error_t::BUSY);
    EXPECT_EQ(seen.end_same, error::error_t::BUSY);
    EXPECT_EQ(seen.begin_other, error::error_t::BUSY);
    EXPECT_EQ(seen.end_other, error::error_t::BUSY);
    EXPECT_EQ(seen.software_bus, error::error_t::NOT_CONNECTED);
    EXPECT_EQ(seen.facade_bus, error::error_t::NOT_CONNECTED);
    EXPECT_EQ(seen.expander, error::error_t::BUSY);
    EXPECT_EQ(domain.binding(), DomainBinding::Unbound);
    EXPECT_FALSE(domain.gpio().hasExpander());

    // Settled: all of it works again.
    expectOk(sharing.begin());
    expectOk(hal.begin());
    expectOk(hal.end());
    expectOk(sharing.end());
    EXPECT_EQ(domain.binding(), DomainBinding::Unbound);
}

// A teardown that throws passes its exception through end(). The domain is
// not left with a transition nobody finishes: it is in Ending, and end()
// again closes what the exception left behind.
TEST(HalBinding, EndThatThrowsLeavesTheDomainEndingAndCanBeRetried)
{
    Hal hal;
    expectOk(hal.begin());
    auto closes = hal.I2C.acquire(localWiring());
    ASSERT_TRUE(closes.has_value()) << "err=" << error::toString(closes.error());
    FakeI2cBus* fake = nullptr;
    fileFakeBus(hal.resourceDomain().ownerDomainId(), 58, &fake);
    ASSERT_NE(fake, nullptr);
    fake->during_close = []() { throw std::runtime_error("teardown"); };

    EXPECT_THROW((void)hal.end(), std::runtime_error);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);
    EXPECT_EQ(hal.backend(), nullptr);
    expectError(hal.begin(), error::error_t::BUSY);
    expectError(hal.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);

    fake->during_close = nullptr;
    const auto retried = hal.end();
    EXPECT_NE(resultError(retried), error::error_t::BUSY) << "the transition was given back";
    expectOk(retried);
    EXPECT_EQ(busesOf(hal), 0u);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    expectOk(hal.begin());
    expectLocalI2CAcquire(hal);
    expectOk(hal.end());
}

// Two tasks that begin() the same unbound Hal bind it once: one end()
// takes it back out, however the two calls interleave.
TEST(HalBinding, ConcurrentBeginOfOneHalBindsItOnce)
{
    for (int round = 0; round < 2000; ++round) {
        Hal hal;
        std::atomic<int> ready{0};
        std::atomic<bool> go{false};
        error::error_t results[2] = {error::error_t::OK, error::error_t::OK};
        auto run                  = [&](int index) {
            ready.fetch_add(1);
            while (!go.load()) {
            }
            results[index] = resultError(hal.begin());
        };
        std::thread a{run, 0};
        std::thread b{run, 1};
        while (ready.load() != 2) {
            std::this_thread::yield();
        }
        go.store(true);
        a.join();
        b.join();

        // OK: it bound the Hal, or found it bound. BUSY: the other one was
        // still binding it.
        for (const auto result : results) {
            ASSERT_TRUE(result == error::error_t::OK || result == error::error_t::BUSY)
                << "round " << round << " err=" << error::toString(result);
        }
        ASSERT_TRUE(results[0] == error::error_t::OK || results[1] == error::error_t::OK) << "round " << round;
        ASSERT_EQ(hal.resourceDomain().binding(), DomainBinding::Local) << "round " << round;
        ASSERT_TRUE(hal.end().has_value()) << "round " << round;
        ASSERT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound)
            << "round " << round << ": the Hal was counted twice, so its end() only left the binding";
        ASSERT_FALSE(hal.Gpio.hasGPIO(0)) << "round " << round;
    }
}

// begin() puts the device into slot 0 of a table the watch poll walks on
// another task. It waits for a pass in progress instead of moving the rows
// under it, and a second begin() of the Hal meanwhile is told BUSY.
TEST(HalBinding, BeginWaitsForAPollPassAndIsBusyForASecondCaller)
{
    Hal hal;
    ExpanderGPIO expander;
    std::atomic<int> edges{0};
    expectOk(hal.Gpio.addGPIO(&expander, 1));
    expectOk(hal.Gpio.setWatchSink(&countEdges, &edges));
    expectOk(hal.Gpio.watch(types::makeGpioNumber(1, 0)));

    expander.port.holdReads();
    std::thread poll{[&]() { (void)hal.Services.runOnce(); }};
    expander.port.waitUntilReading();

    auto first = std::async(std::launch::async, [&]() { return resultError(hal.begin()); });
    EXPECT_EQ(first.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout)
        << "begin() returned while the poll pass was inside the slot table";
    EXPECT_FALSE(hal.Gpio.hasGPIO(0)) << "slot 0 was filled under the pass";
    auto second                = std::async(std::launch::async, [&]() { return resultError(hal.begin()); });
    const bool second_answered = second.wait_for(std::chrono::milliseconds(500)) == std::future_status::ready;

    expander.port.releaseReads();
    poll.join();
    const auto first_result  = first.get();
    const auto second_result = second.get();
    // Normally the first holds the transition and the second is refused at
    // once. The asserts also hold if the second got there first.
    EXPECT_TRUE(second_answered || second_result == error::error_t::OK);
    EXPECT_TRUE((first_result == error::error_t::OK && second_result == error::error_t::BUSY) ||
                (first_result == error::error_t::BUSY && second_result == error::error_t::OK))
        << "first=" << error::toString(first_result) << " second=" << error::toString(second_result);
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);

    // The expander's watch is still served after the table changed.
    expander.port.setLevel(0, true);
    for (int i = 0; i < 50 && edges.load() == 0; ++i) {
        (void)hal.Services.runOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(edges.load(), 1);

    expectOk(hal.Gpio.setWatchSink(nullptr, nullptr));
    ASSERT_TRUE(hal.Gpio.removeGPIO(1).has_value());
    expectOk(hal.end());
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
}

// The count of Hal objects on a local binding does not wrap: one more than
// it can hold is refused, instead of making the next end() close a domain
// that is in use.
TEST(HalBinding, ADomainRefusesMoreLocalHalsThanItCanCount)
{
    ResourceDomain domain;
    std::vector<std::unique_ptr<Hal>> hals;
    hals.reserve(65535);
    for (size_t i = 0; i < 65535; ++i) {
        hals.emplace_back(new Hal{domain});
        ASSERT_TRUE(hals.back()->begin().has_value()) << "at " << i;
    }
    auto handle = hals.front()->I2C.acquire(localWiring());
    ASSERT_TRUE(handle.has_value()) << "err=" << error::toString(handle.error());

    Hal extra{domain};
    expectError(extra.begin(), error::error_t::OUT_OF_RESOURCE);
    expectError(remote::connect(extra, "local"), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(extra.backend(), nullptr);
    EXPECT_EQ(domain.binding(), DomainBinding::Local);

    // One leaves: there is room for one again, and the domain is still in use.
    expectOk(hals.back()->end());
    hals.pop_back();
    expectOk(extra.begin());
    expectOk(extra.end());
    EXPECT_EQ(domain.binding(), DomainBinding::Local);
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(domain.ownerDomainId()), 1u);

    Hal last{domain};
    expectOk(last.begin());
    hals.clear();
    expectOk(last.end());
    EXPECT_EQ(domain.binding(), DomainBinding::Unbound);
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(domain.ownerDomainId()), 0u);
}

// Hal objects that share a locally bound domain leave it one by one; the
// buses are closed when the last one leaves.
TEST(HalBinding, SharedLocalDomainIsClosedByTheLastHalToEnd)
{
    ResourceDomain domain;
    Hal first{domain};
    Hal second{domain};
    expectOk(first.begin());
    expectOk(remote::connect(second, "local"));
    EXPECT_EQ(first.backend(), second.backend());
    auto handle = first.I2C.acquire(localWiring());
    ASSERT_TRUE(handle.has_value()) << "err=" << error::toString(handle.error());

    expectOk(first.end());
    EXPECT_EQ(first.backend(), nullptr);
    expectError(first.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);
    EXPECT_EQ(domain.binding(), DomainBinding::Local);
    EXPECT_TRUE(domain.gpio().hasGPIO(0));
    EXPECT_EQ(busesOf(second), 1u);
    auto same = second.I2C.acquire(localWiring());
    ASSERT_TRUE(same.has_value()) << "err=" << error::toString(same.error());
    EXPECT_EQ(same.value(), handle.value());

    // It can join again, and a destroyed Hal leaves like one that ended.
    expectOk(first.begin());
    {
        Hal third{domain};
        expectOk(third.begin());
    }
    expectOk(first.end());
    EXPECT_EQ(busesOf(second), 1u);

    expectOk(second.end());
    EXPECT_EQ(busesOf(second), 0u);
    EXPECT_EQ(domain.binding(), DomainBinding::Unbound);
    EXPECT_FALSE(domain.gpio().hasGPIO(0));
}

// A Hal destroyed while its end() was unfinished leaves a local binding with
// an unclosed bus: another Hal on the domain joins it and ends it.
TEST(HalBinding, DestroyingAHalInEndingReturnsTheDomainToItsLocalBinding)
{
    ResourceDomain domain;
    FakeI2cBus* stuck = nullptr;
    {
        Hal hal{domain};
        expectOk(hal.begin());
        fileFakeBus(domain.ownerDomainId(), 50, &stuck);
        ASSERT_NE(stuck, nullptr);
        stuck->close_outcome = bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
        expectError(hal.end(), error::error_t::IO_ERROR);
        ASSERT_EQ(domain.binding(), DomainBinding::Ending);
    }
    EXPECT_EQ(domain.binding(), DomainBinding::Local);
    EXPECT_TRUE(domain.gpio().hasGPIO(0));
    // Back to a local binding: expanders are taken again.
    ExpanderGPIO expander;
    expectOk(domain.gpio().addGPIO(&expander, 1));
    ASSERT_TRUE(domain.gpio().removeGPIO(1).has_value());

    Hal next{domain};
    expectOk(next.begin());
    stuck->close_outcome = bus::CloseOutcome::success();
    expectOk(next.end());
    EXPECT_EQ(domain.binding(), DomainBinding::Unbound);
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(domain.ownerDomainId()), 0u);
}

// A bus built directly (not acquired through a Hal) falls back to the
// resources of the default Hal, and is refused while that Hal resolves no
// local pins. This test is the only one that touches Lovyan_Hal.
TEST(HalBinding, DirectlyBuiltBusNeedsTheDefaultHalToBeBoundLocally)
{
    auto& hal = getLovyan_Hal();
    ASSERT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound) << "Lovyan_Hal is not bound by construction";
    EXPECT_EQ(hal.backend(), nullptr);
    expectError(hal.I2C.acquire(localWiring()), error::error_t::NOT_CONNECTED);
    expectError(hal.Gpio.tryGetPin(5), error::error_t::NOT_CONNECTED);

    {
        i2c::Bus facade;
        expectError(facade.init(localWiring()), error::error_t::NOT_CONNECTED);
        i2c::Bus_software software;
        expectError(software.init(localWiring()), error::error_t::NOT_CONNECTED);
    }

    expectOk(hal.begin());
    {
        i2c::Bus facade;
        expectOk(facade.init(localWiring()));
        expectOk(facade.close());
        i2c::Bus_software software;
        expectOk(software.init(localWiring()));
        expectOk(software.close());
    }

    // An unfinished end() already hands out nothing, like an acquire.
    FakeI2cBus* stuck = nullptr;
    fileFakeBus(hal.resourceDomain().ownerDomainId(), 52, &stuck);
    ASSERT_NE(stuck, nullptr);
    stuck->close_outcome = bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
    expectError(hal.end(), error::error_t::IO_ERROR);
    {
        i2c::Bus facade;
        expectError(facade.init(localWiring()), error::error_t::NOT_CONNECTED);
        i2c::Bus_software software;
        expectError(software.init(localWiring()), error::error_t::NOT_CONNECTED);
    }
    stuck->close_outcome = bus::CloseOutcome::success();
    expectOk(hal.end());
    {
        i2c::Bus facade;
        expectError(facade.init(localWiring()), error::error_t::NOT_CONNECTED);
    }
}

// A bus that was given the resources of a domain follows the binding of
// that domain, not of the default Hal (which stays unbound throughout).
TEST(HalBinding, DirectlyBuiltBusFollowsTheDomainItWasGiven)
{
    ASSERT_EQ(getLovyan_Hal().resourceDomain().binding(), DomainBinding::Unbound);
    ResourceDomain domain;
    Hal hal{domain};
    const auto openBoth = [&](error::error_t expected) {
        i2c::Bus_software software;
        software.bindLocalResources(domain.localResources());
        const auto software_opened = software.init(localWiring());
        EXPECT_EQ(resultError(software_opened), expected) << "Bus_software";
        i2c::Bus facade;
        facade.bindLocalResources(domain.localResources());
        const auto facade_opened = facade.init(localWiring());
        EXPECT_EQ(resultError(facade_opened), expected) << "facade";
        // The facade kept the resources it was given.
        EXPECT_EQ(facade.localResourceContext().gpio, &domain.gpio());
        if (software_opened.has_value()) {
            EXPECT_TRUE(software.close().has_value());
        }
        if (facade_opened.has_value()) {
            EXPECT_TRUE(facade.close().has_value());
        }
    };

    openBoth(error::error_t::NOT_CONNECTED);
    expectOk(hal.begin());
    openBoth(error::error_t::OK);
    expectOk(hal.end());
    openBoth(error::error_t::NOT_CONNECTED);
}

// An entry that is handed its lines resolves no pin of the device, so it
// does not wait for any Hal to be bound.
TEST(HalBinding, BusThatResolvesNoPinNeedsNoBinding)
{
    ASSERT_EQ(getLovyan_Hal().resourceDomain().binding(), DomainBinding::Unbound);
    IdleSlaveLines lines;
    i2c::SlaveBus_software slave;
    expectOk(slave.init(lines, i2c::SlaveBusConfig{}));
    expectOk(slave.close());
}

namespace {

class ThreadSafeBytePipe : public data::StreamReader, public data::StreamWriter {
public:
    size_t max_chunk = 0;

    void close()
    {
        std::lock_guard<std::mutex> lk{_mu};
        _closed = true;
    }

    result_t<size_t> read(data::DataSpan dst) override
    {
        if (dst.size == 0) {
            return size_t{0};
        }
        if (dst.data == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        std::lock_guard<std::mutex> lk{_mu};
        size_t limit = std::min(dst.size, _buf.size());
        if (max_chunk > 0) {
            limit = std::min(limit, max_chunk);
        }
        for (size_t i = 0; i < limit; ++i) {
            dst.data[i] = _buf.front();
            _buf.pop_front();
        }
        return limit;
    }

    result_t<size_t> readableBytes(void) override
    {
        std::lock_guard<std::mutex> lk{_mu};
        return _buf.size();
    }

    result_t<size_t> write(data::ConstDataSpan src) override
    {
        if (src.size == 0) {
            return size_t{0};
        }
        if (src.data == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        std::lock_guard<std::mutex> lk{_mu};
        if (_closed) {
            return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
        }
        const size_t n = max_chunk > 0 ? std::min(src.size, max_chunk) : src.size;
        for (size_t i = 0; i < n; ++i) {
            _buf.push_back(src.data[i]);
        }
        return n;
    }

private:
    std::mutex _mu;
    std::deque<uint8_t> _buf;
    bool _closed = false;
};

}  // namespace

TEST(HalBinding, StreamBeginLifecycleAndI2cRpc)
{
    ThreadSafeBytePipe c2s;
    ThreadSafeBytePipe s2c;
    // Force short reads/writes so framing exercises multi-chunk StreamSource/StreamSink loops.
    c2s.max_chunk = 7;
    s2c.max_chunk = 7;

    ResourceDomain server_domain;
    Hal server_hal{server_domain};
    expectOk(server_hal.begin());

    {
        uint8_t server_scratch[remote::kMaxScriptSize]{};
        remote::Server server{data::DataSpan{server_scratch, sizeof(server_scratch)}};
        remote::ServerPhysicalBusPool phys{&server_hal};
        remote::ServerBusPool bus_pool{};
        bus_pool.server = &server;
        bus_pool.phys   = &phys;
        server.setBusCreateHandler(&remote::ServerBusPool::handler, &bus_pool);

        remote::RemoteServerHandler handler{};
        handler.server             = &server;
        handler.pool               = &bus_pool;
        handler.advertise_liveness = true;

        uint8_t srv_rx_buf[4096]{};
        uint8_t srv_tx_buf[4096]{};
        data::StreamSource srv_src{c2s, data::DataSpan{srv_rx_buf, sizeof(srv_rx_buf)}};
        data::StreamSink srv_snk{s2c, data::DataSpan{srv_tx_buf, sizeof(srv_tx_buf)}};
        data::MuxFrameEncoder srv_enc;
        data::MuxFrameDecoder srv_dec;
        remote::RemoteServerAdapter adapter{srv_enc, srv_dec, srv_src, srv_snk};
        adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
        adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

        std::atomic<bool> stop_server{false};
        std::thread server_thread([&] {
            while (!stop_server.load(std::memory_order_acquire)) {
                auto r = adapter.service();
                if (!r.has_value()) {
                    break;
                }
                if (r.value() == 0) {
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                }
            }
        });
        struct ServerThreadGuard {
            std::atomic<bool>& stop;
            ThreadSafeBytePipe& p1;
            ThreadSafeBytePipe& p2;
            std::thread& th;
            remote::ServerBusPool& pool;
            ~ServerThreadGuard()
            {
                stop.store(true, std::memory_order_release);
                p1.close();
                p2.close();
                if (th.joinable()) {
                    th.join();
                }
                pool.releaseAll();
            }
        } guard{stop_server, c2s, s2c, server_thread, bus_pool};

        ResourceDomain client_domain;
        Hal remote_hal{client_domain};
        remote::DeviceConfig dcfg{};
        dcfg.response_timeout_ms = 2000;
        expectOk(remote::connect(remote_hal, s2c, c2s, dcfg));
        EXPECT_EQ(client_domain.binding(), DomainBinding::Remote);

        // Repeating begin() on an already-bound Hal fails with INVALID_STATE.
        expectError(remote::connect(remote_hal, s2c, c2s, dcfg), error::error_t::INVALID_STATE);

        auto verify_i2c_probe = [&]() {
            auto acquired = remote_hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
            expectOkValue(acquired);

            i2c::MasterAccessConfig acc_cfg{};
            acc_cfg.address = 0x3C;
            acc_cfg.freq    = 100000;
            i2c::MasterAccessor acc{acquired.value(), acc_cfg};
            expectOk(acc.beginAccess());

            // Borrowed streams remain busy until all remote buses/accesses end.
            expectError(remote_hal.end(), error::error_t::BUSY);

            // On the host software I2C backend with no slave, probe reaches the
            // server bus and reports I2C_NO_ACK (proving end-to-end RPC execution).
            auto probed = acc.probe();
            expectError(probed, error::error_t::I2C_NO_ACK);

            expectOk(acc.endAccess());
            expectOkValue(remote::pump(remote_hal));
        };

        verify_i2c_probe();

        // RemoteBackend tracked / open acquire and OwnedBus must report created=true
        // on initial proxy creation, false on reuse, and close the remote proxy on OwnedBus::close().
        {
            const auto i2c_cfg = i2c::BusConfig{}.setPinScl(25).setPinSda(26);
            auto first         = remote_hal.I2C.acquireTracked(i2c_cfg);
            expectOkValue(first);
            EXPECT_TRUE(first.value().created);

            auto second = remote_hal.I2C.acquireTracked(i2c_cfg);
            expectOkValue(second);
            EXPECT_FALSE(second.value().created);
            EXPECT_EQ(second.value().handle, first.value().handle);

            auto opened = remote_hal.I2C.acquireOpen(i2c_cfg);
            expectOkValue(opened);
            EXPECT_FALSE(opened.value().created);
            EXPECT_EQ(opened.value().handle, first.value().handle);
            expectOk(remote_hal.I2C.close(first.value().handle));

            // OwnedBus on remote: creates proxy, retains across BUSY, re-acquires via session key, then closes.
            bus::OwnedBus<i2c::BusHandle> slot;
            auto owned = slot.acquireOpen(remote_hal.I2C, i2c_cfg);
            expectOkValue(owned);
            EXPECT_TRUE(slot.owned());

            i2c::MasterAccessConfig acc_cfg{};
            acc_cfg.address = 0x3C;
            acc_cfg.freq    = 100000;
            i2c::MasterAccessor holder{owned.value(), acc_cfg};
            expectOk(holder.beginAccess());
            auto busy_close = slot.close();
            expectError(busy_close, error::error_t::BUSY);
            EXPECT_TRUE(slot.owned());

            auto reacquired = slot.acquireOpen(remote_hal.I2C, i2c_cfg);
            expectOkValue(reacquired);
            EXPECT_EQ(reacquired.value(), owned.value());
            EXPECT_TRUE(slot.owned());

            expectOk(holder.endAccess());
            auto closed = slot.close();
            expectOkValue(closed);
            EXPECT_TRUE(closed.value());
            EXPECT_FALSE(slot.owned());
        }

        expectOk(remote_hal.end());
        EXPECT_EQ(client_domain.binding(), DomainBinding::Unbound);

        // After end() succeeds, the same Hal can re-bind over streams and run RPC again.
        expectOk(remote::connect(remote_hal, s2c, c2s, dcfg));
        verify_i2c_probe();

        // RemoteBackend tracked / open acquire and OwnedBus must report created=true
        // on initial proxy creation, false on reuse, and close the remote proxy on OwnedBus::close().
        {
            const auto i2c_cfg = i2c::BusConfig{}.setPinScl(25).setPinSda(26);
            auto first         = remote_hal.I2C.acquireTracked(i2c_cfg);
            expectOkValue(first);
            EXPECT_TRUE(first.value().created);

            auto second = remote_hal.I2C.acquireTracked(i2c_cfg);
            expectOkValue(second);
            EXPECT_FALSE(second.value().created);
            EXPECT_EQ(second.value().handle, first.value().handle);

            auto opened = remote_hal.I2C.acquireOpen(i2c_cfg);
            expectOkValue(opened);
            EXPECT_FALSE(opened.value().created);
            EXPECT_EQ(opened.value().handle, first.value().handle);
            expectOk(remote_hal.I2C.close(first.value().handle));

            // OwnedBus on remote: creates proxy, retains across BUSY, re-acquires via session key, then closes.
            bus::OwnedBus<i2c::BusHandle> slot;
            auto owned = slot.acquireOpen(remote_hal.I2C, i2c_cfg);
            expectOkValue(owned);
            EXPECT_TRUE(slot.owned());

            i2c::MasterAccessConfig acc_cfg{};
            acc_cfg.address = 0x3C;
            acc_cfg.freq    = 100000;
            i2c::MasterAccessor holder{owned.value(), acc_cfg};
            expectOk(holder.beginAccess());
            auto busy_close = slot.close();
            expectError(busy_close, error::error_t::BUSY);
            EXPECT_TRUE(slot.owned());

            auto reacquired = slot.acquireOpen(remote_hal.I2C, i2c_cfg);
            expectOkValue(reacquired);
            EXPECT_EQ(reacquired.value(), owned.value());
            EXPECT_TRUE(slot.owned());

            expectOk(holder.endAccess());
            auto closed = slot.close();
            expectOkValue(closed);
            EXPECT_TRUE(closed.value());
            EXPECT_FALSE(slot.owned());
        }

        expectOk(remote_hal.end());
    }

    // Server thread is joined and pool released before tearing down server_hal.
    expectOk(server_hal.end());
}

TEST(HalBinding, StreamBeginFailureLeavesDomainUnboundAndAllowsRetry)
{
    ThreadSafeBytePipe c2s;
    ThreadSafeBytePipe s2c;

    ResourceDomain client_domain;
    Hal remote_hal{client_domain};
    remote::DeviceConfig fail_cfg{};
    fail_cfg.response_timeout_ms = 50;

    // No server running: hello() times out, streams are released, and domain returns to Unbound.
    expectError(remote::connect(remote_hal, s2c, c2s, fail_cfg), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(client_domain.binding(), DomainBinding::Unbound);

    // Drain any orphaned HelloReq bytes from the failed attempt before bringing up the server.
    uint8_t drain[128]{};
    while (true) {
        auto r = c2s.read(data::DataSpan{drain, sizeof(drain)});
        if (!r.has_value() || r.value() == 0) {
            break;
        }
    }

    uint8_t server_scratch[remote::kMaxScriptSize]{};
    remote::Server server{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server             = &server;
    handler.advertise_liveness = true;

    uint8_t srv_rx_buf[4096]{};
    uint8_t srv_tx_buf[4096]{};
    data::StreamSource srv_src{c2s, data::DataSpan{srv_rx_buf, sizeof(srv_rx_buf)}};
    data::StreamSink srv_snk{s2c, data::DataSpan{srv_tx_buf, sizeof(srv_tx_buf)}};
    data::MuxFrameEncoder srv_enc;
    data::MuxFrameDecoder srv_dec;
    remote::RemoteServerAdapter adapter{srv_enc, srv_dec, srv_src, srv_snk};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    std::atomic<bool> stop_server{false};
    std::thread server_thread([&] {
        while (!stop_server.load(std::memory_order_acquire)) {
            auto r = adapter.service();
            if (!r.has_value()) {
                break;
            }
            if (r.value() == 0) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        }
    });
    struct RetryGuard {
        std::atomic<bool>& stop;
        ThreadSafeBytePipe& p1;
        ThreadSafeBytePipe& p2;
        std::thread& th;
        ~RetryGuard()
        {
            stop.store(true, std::memory_order_release);
            p1.close();
            p2.close();
            if (th.joinable()) {
                th.join();
            }
        }
    } guard{stop_server, c2s, s2c, server_thread};

    remote::DeviceConfig ok_cfg{};
    ok_cfg.response_timeout_ms = 2000;
    expectOk(remote::connect(remote_hal, s2c, c2s, ok_cfg));
    EXPECT_EQ(client_domain.binding(), DomainBinding::Remote);
    expectOk(remote_hal.end());
    EXPECT_EQ(client_domain.binding(), DomainBinding::Unbound);
}

TEST(HalBinding, EndBindingRespectsGeneration)
{
    Hal hal;
    EXPECT_EQ(hal.bindingGeneration(), 0u);
    expectOk(hal.begin());
    const uint64_t gen1 = hal.bindingGeneration();
    EXPECT_GT(gen1, 0u);

    expectOk(hal.endBinding(gen1));
    EXPECT_EQ(hal.backend(), nullptr);

    expectOk(hal.begin());
    const uint64_t gen2 = hal.bindingGeneration();
    EXPECT_GT(gen2, gen1);

    // Stale generation must not close the newer binding.
    expectOk(hal.endBinding(gen1));
    EXPECT_NE(hal.backend(), nullptr);

    // Matching generation closes it.
    expectOk(hal.endBinding(gen2));
    EXPECT_EQ(hal.backend(), nullptr);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    return RUN_ALL_TESTS();
}
