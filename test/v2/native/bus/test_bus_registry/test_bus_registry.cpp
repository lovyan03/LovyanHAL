// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/bus_handle_peek.hpp"

// Reuse the virtual open-drain bus + GPIO injection from the software-I2C
// suite for the Lovyan_Hal.I2C integration test (real software backend on
// injected pins).
#include "../test_software_i2c/i2c_virtual_bus.hpp"

#include <atomic>
#include <memory>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

namespace {
namespace v2 = lhal::v2;

class FakeI2cBus : public v2::i2c::IBus {
public:
    FakeI2cBus() = default;
    FakeI2cBus(v2::types::gpio_number_t scl, v2::types::gpio_number_t sda)
    {
        _config.pin_scl = scl;
        _config.pin_sda = sda;
    }

    v2::result_t<void> close(void)
    {
        return v2::bus::IBus::close();
    }
};

class RegistryBoundCloseI2cBus : public FakeI2cBus {
public:
    RegistryBoundCloseI2cBus() : FakeI2cBus{22, 21}
    {
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        return v2::bus::CloseOutcome::success();
    }

public:
    int close_calls = 0;
};

struct CloseBarrier {
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool proceed = false;
};

class BlockingCloseI2cBus : public FakeI2cBus {
public:
    explicit BlockingCloseI2cBus(CloseBarrier& barrier) : FakeI2cBus{22, 21}, _barrier{barrier}
    {
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        std::unique_lock<std::mutex> lock{_barrier.mutex};
        _barrier.entered = true;
        _barrier.cv.notify_all();
        _barrier.cv.wait(lock, [&] { return _barrier.proceed; });
        return v2::bus::CloseOutcome::success();
    }

public:
    std::atomic<int> close_calls{0};

private:
    CloseBarrier& _barrier;
};

class ScriptedCloseI2cBus : public FakeI2cBus {
public:
    explicit ScriptedCloseI2cBus(std::vector<v2::bus::CloseOutcome> outcomes)
        : FakeI2cBus{22, 21}, _outcomes{std::move(outcomes)}
    {
    }

    int close_calls = 0;

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        const size_t index = static_cast<size_t>(close_calls++);
        return index < _outcomes.size() ? _outcomes[index] : v2::bus::CloseOutcome::success();
    }

private:
    std::vector<v2::bus::CloseOutcome> _outcomes;
};

class ReleaseFailingCloseI2cBus : public FakeI2cBus {
public:
    bool initializationIsAllowed(void) const
    {
        return initializationAllowed(false);
    }

    int close_calls = 0;

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        return v2::bus::CloseOutcome::success();
    }

    v2::result_t<void> releaseCloseBarrier(void) override
    {
        auto released = FakeI2cBus::releaseCloseBarrier();
        if (!released.has_value()) {
            return released;
        }
        if (_fail_release_once) {
            _fail_release_once = false;
            return lhal::v2::make_unexpected(v2::error::error_t::IO_ERROR);
        }
        return {};
    }

private:
    bool _fail_release_once = true;
};

class CountingCloseUartBus : public v2::uart::IBus {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::uart::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    v2::result_t<void> close(void)
    {
        return v2::bus::IBus::close();
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        return v2::bus::CloseOutcome::success();
    }

public:
    int close_calls = 0;
};

class CountingCloseI2sBus : public v2::i2s::IBus {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::i2s::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    v2::result_t<void> close(void)
    {
        return v2::bus::IBus::close();
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        return v2::bus::CloseOutcome::success();
    }

public:
    int close_calls = 0;
};

// Publishes I2C fakes in the global registry under its own owner domain,
// as LocalBackend does. `next_bus` injects the bus the next miss publishes.
class FakeHalBackend : public v2::bus::IHalBackend {
public:
    FakeHalBackend()
    {
        auto id = v2::bus::GlobalBusRegistry::instance().allocateDomainId();
        EXPECT_TRUE(id.has_value());
        if (id.has_value()) {
            _domain = id.value();
        }
    }
    ~FakeHalBackend() override
    {
        auto& registry = v2::bus::GlobalBusRegistry::instance();
        (void)registry.closeDomain(_domain);
        registry.releaseDomainId(_domain);
    }
    uint8_t ownerDomainId(void) const override
    {
        return _domain;
    }
    v2::result_t<v2::bus::BusHandleToken> acquireBusPortable(v2::types::bus_kind_t kind, const v2::bus::ResourceKey& id,
                                                             const v2::bus::IBusConfig& cfg) override
    {
        const auto& i2c_cfg = static_cast<const v2::i2c::IBusConfig&>(cfg);
        return v2::bus::GlobalBusRegistry::instance().acquireOrFind(
            _domain, kind, v2::bus::BusRole::Master, id, [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                ++make_calls;
                if (next_bus) {
                    return std::move(next_bus);
                }
                return std::unique_ptr<v2::bus::IBus>{new FakeI2cBus(i2c_cfg.pin_scl, i2c_cfg.pin_sda)};
            });
    }

    v2::result_t<v2::bus::BusHandleToken> acquireBusLogical(v2::types::bus_kind_t kind, const v2::bus::ResourceKey& id,
                                                            const v2::bus::AllocationRequest& req) override
    {
        (void)kind;
        (void)id;
        (void)req;
        return lhal::v2::make_unexpected(v2::error::error_t::NOT_IMPLEMENTED);
    }

    v2::result_t<void> commitBuses(v2::types::bus_kind_t kind, lhal::v2::bus::Wait wait) override
    {
        (void)kind;
        (void)wait;
        return {};
    }

    size_t liveCount(void) const
    {
        return v2::bus::GlobalBusRegistry::instance().occupiedCount(_domain);
    }

    int make_calls = 0;
    std::unique_ptr<v2::bus::IBus> next_bus;

private:
    uint8_t _domain = 0;
};

// A fake backend that reports a distinct hardware identity and counts its
// closeBackend(), to verify swapBackend tears down the old backend and the
// facade's query API tracks the new one.
class FakeHwBackend : public v2::i2c::IBus {
public:
    FakeHwBackend(int8_t controller, int* close_counter) : _controller{controller}, _closes{close_counter}
    {
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return v2::types::backend_kind_t::Hardware;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }
    uint32_t maxFrequency(void) const override
    {
        return 400000;
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        if (_closes != nullptr) {
            ++(*_closes);
        }
        return v2::bus::CloseOutcome::success();
    }

private:
    int8_t _controller;
    int* _closes;
};

class CoherentCapabilityBackend : public v2::i2c::IBus {
public:
    explicit CoherentCapabilityBackend(bool low_power) : _low_power{low_power}
    {
    }
    v2::bus::BusCapabilities capabilities(void) const override
    {
        return v2::bus::detail::BusCapabilitiesBuilder{}
            .enable(v2::bus::BusFeature::LowPowerBackend, _low_power)
            .setLimit(v2::bus::BusLimit::MaxAtomicTxBytes, _low_power ? 111u : 222u)
            .setLimit(v2::bus::BusLimit::MaxAtomicRxBytes, _low_power ? 65535u : 32767u)
            .build();
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        return v2::bus::CloseOutcome::success();
    }

private:
    bool _low_power;
};

class FailingCloseHwBackend : public v2::i2c::IBus {
public:
    FailingCloseHwBackend(int8_t controller, int* close_counter) : _controller{controller}, _closes{close_counter}
    {
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return v2::types::backend_kind_t::Hardware;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }
    uint32_t maxFrequency(void) const override
    {
        return 400000;
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        if (_closes != nullptr) {
            ++(*_closes);
        }
        return v2::bus::CloseOutcome::partialOrUnknown(v2::error::error_t::IO_ERROR);
    }

private:
    int8_t _controller;
    int* _closes;
};

}  // namespace

TEST(BusViewClose, TeardownCompletesBeforeTheIdentityCanBeReacquired)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;
    CloseBarrier barrier;
    backend.next_bus.reset(new BlockingCloseI2cBus(barrier));
    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    EXPECT_EQ(backend.make_calls, 1);

    v2::result_t<void> close_result;
    std::thread closer{[&] { close_result = view.close(bus.value()); }};
    {
        std::unique_lock<std::mutex> lock{barrier.mutex};
        barrier.cv.wait(lock, [&] { return barrier.entered; });
    }

    auto during_teardown = view.acquire(cfg);
    ASSERT_FALSE(during_teardown.has_value());
    EXPECT_EQ(during_teardown.error(), v2::error::error_t::BUSY);
    EXPECT_EQ(backend.make_calls, 1);

    {
        std::lock_guard<std::mutex> lock{barrier.mutex};
        barrier.proceed = true;
        barrier.cv.notify_all();
    }
    closer.join();
    ASSERT_TRUE(close_result.has_value()) << "err=" << v2::error::toString(close_result.error());

    auto reacquired = view.acquire(cfg);
    ASSERT_TRUE(reacquired.has_value());
    EXPECT_NE(reacquired.value(), bus.value());
    EXPECT_EQ(backend.make_calls, 2);
}

TEST(BusDirectClose, ConcurrentAndRepeatedCloseNeverRepeatBackendTeardown)
{
    CloseBarrier barrier;
    BlockingCloseI2cBus bus{barrier};
    v2::result_t<void> first;
    std::thread closer{[&] { first = bus.close(); }};
    {
        std::unique_lock<std::mutex> lock{barrier.mutex};
        barrier.cv.wait(lock, [&] { return barrier.entered; });
    }

    auto concurrent = bus.close();
    EXPECT_FALSE(concurrent.has_value());
    if (!concurrent.has_value()) {
        EXPECT_EQ(concurrent.error(), v2::error::error_t::BUSY);
    }
    EXPECT_EQ(bus.close_calls.load(), 1);

    {
        std::lock_guard<std::mutex> lock{barrier.mutex};
        barrier.proceed = true;
        barrier.cv.notify_all();
    }
    closer.join();
    ASSERT_TRUE(first.has_value());

    auto repeated = bus.close();
    ASSERT_FALSE(repeated.has_value());
    EXPECT_EQ(repeated.error(), v2::error::error_t::CLOSED);
    EXPECT_EQ(bus.close_calls.load(), 1);
}

TEST(BusDirectClose, ReleaseFailureQuarantinesAndReportsPartialOutcome)
{
    ReleaseFailingCloseI2cBus bus;

    auto failed = bus.close();
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(bus.close_calls, 1);
    EXPECT_FALSE(bus.initializationIsAllowed());

    auto retried = bus.close();
    ASSERT_TRUE(retried.has_value()) << "err=" << v2::error::toString(retried.error());
    EXPECT_EQ(bus.close_calls, 2);
}

TEST(BusDirectClose, ActiveAccessReturnsBusyWithoutBackendTeardownThenCanClose)
{
    v2::i2c::Bus bus;
    int closes = 0;
    ASSERT_TRUE(
        bus.swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(1, &closes)}, lhal::v2::bus::WaitForever{})
            .has_value());

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{bus, access_cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());

    auto busy = bus.close();
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), v2::error::error_t::BUSY);
    EXPECT_EQ(closes, 0);

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    EXPECT_EQ(closes, 1);
}

TEST(BusDirectClose, UartBothChannelAccessesFormCloseBarrier)
{
    CountingCloseUartBus bus;
    v2::uart::AccessConfig cfg{};
    v2::uart::TxAccessor tx{bus, cfg};
    v2::uart::RxAccessor rx{bus, cfg};
    auto tx_begun = tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(tx_begun.has_value()) << "err=" << v2::error::toString(tx_begun.error());
    auto rx_begun = rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(rx_begun.has_value()) << "err=" << v2::error::toString(rx_begun.error());

    auto busy = bus.close();
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), v2::error::error_t::BUSY);
    EXPECT_EQ(bus.close_calls, 0);

    auto tx_ended = tx.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(tx_ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(tx_ended));
    auto rx_ended = rx.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(rx_ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(rx_ended));
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    EXPECT_EQ(bus.close_calls, 1);

    auto after_close = tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(after_close.has_value());
    EXPECT_EQ(after_close.error(), v2::error::error_t::CLOSED);
}

TEST(BusDirectClose, I2sBothChannelAccessesFormCloseBarrier)
{
    CountingCloseI2sBus bus;
    v2::i2s::AccessConfig cfg{};
    v2::i2s::TxAccessor tx{bus, cfg};
    v2::i2s::RxAccessor rx{bus, cfg};
    auto tx_begun = tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(tx_begun.has_value()) << "err=" << v2::error::toString(tx_begun.error());
    auto rx_begun = rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(rx_begun.has_value()) << "err=" << v2::error::toString(rx_begun.error());

    auto busy = bus.close();
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), v2::error::error_t::BUSY);
    EXPECT_EQ(bus.close_calls, 0);

    auto tx_ended = tx.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(tx_ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(tx_ended));
    auto rx_ended = rx.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(rx_ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(rx_ended));
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    EXPECT_EQ(bus.close_calls, 1);

    auto after_close = rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(after_close.has_value());
    EXPECT_EQ(after_close.error(), v2::error::error_t::CLOSED);
}

TEST(BusViewClose, ClosesTheBusAndAllowsReacquire)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    EXPECT_EQ(backend.make_calls, 1);
    EXPECT_EQ(backend.liveCount(), 1u);

    auto closed = view.close(bus.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    EXPECT_EQ(backend.liveCount(), 0u);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value()), nullptr);
    // Every copy of the handle now names a closed bus.
    auto again = view.close(bus.value());
    ASSERT_FALSE(again.has_value());
    EXPECT_EQ(again.error(), v2::error::error_t::CLOSED);

    auto reacquired = view.acquire(cfg);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << v2::error::toString(reacquired.error());
    EXPECT_NE(reacquired.value(), bus.value());
    EXPECT_EQ(backend.make_calls, 2);
}

TEST(BusViewClose, RegistryOwnedBusRejectsDirectCloseAndClosesThroughView)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    auto* candidate = new RegistryBoundCloseI2cBus();
    backend.next_bus.reset(candidate);

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    ASSERT_EQ(lhal_test_support::peekBus(bus.value()), candidate);

    auto direct = candidate->close();
    ASSERT_FALSE(direct.has_value());
    EXPECT_EQ(direct.error(), v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(candidate->close_calls, 0);

    auto closed = view.close(bus.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    EXPECT_EQ(backend.liveCount(), 0u);
}

TEST(BusViewClose, DowncastFacadeCannotBypassRegistryCloseOrdering)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    std::unique_ptr<v2::i2c::Bus> facade{new v2::i2c::Bus()};
    auto scripted  = std::unique_ptr<ScriptedCloseI2cBus>{new ScriptedCloseI2cBus({v2::bus::CloseOutcome::success()})};
    auto* observed = scripted.get();
    auto installed = facade->swapBackend(std::move(scripted), lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(installed.has_value()) << "err=" << v2::error::toString(installed.error());
    backend.next_bus = std::move(facade);

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    auto* concrete = dynamic_cast<v2::i2c::Bus*>(lhal_test_support::peekBus(bus.value()));
    ASSERT_NE(concrete, nullptr);

    auto direct = concrete->close();
    ASSERT_FALSE(direct.has_value());
    EXPECT_EQ(direct.error(), v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(observed->close_calls, 0);

    auto closed = view.close(bus.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
}

TEST(BusViewClose, DistinguishesUnconnectedViewFromInvalidHandle)
{
    FakeHalBackend backend;
    v2::i2c::BusView connected{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;
    auto bus    = connected.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    v2::i2c::BusView unconnected;
    auto not_connected = unconnected.close(bus.value());
    ASSERT_FALSE(not_connected.has_value());
    EXPECT_EQ(not_connected.error(), v2::error::error_t::NOT_CONNECTED);
    EXPECT_NE(lhal_test_support::peekBus(bus.value()), nullptr);

    auto invalid = connected.close(v2::i2c::BusHandle{});
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), v2::error::error_t::INVALID_ARGUMENT);
}

TEST(BusViewClose, DormantAccessorDoesNotBlockCloseButAnOpenAccessDoes)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    const auto copy = bus.value();

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{bus.value(), access_cfg};
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto busy = view.close(bus.value());
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), v2::error::error_t::BUSY);
    EXPECT_EQ(backend.liveCount(), 1u);
    ASSERT_TRUE(accessor.endAccess().has_value());

    // The accessor stays bound while dormant; that does not block closing.
    auto closed = view.close(copy);
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    auto reopened = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(reopened.has_value());
    EXPECT_EQ(reopened.error(), v2::error::error_t::CLOSED);
}

TEST(BusViewClose, HandleOfAnotherBackendIsInvalidArgument)
{
    FakeHalBackend backend;
    FakeHalBackend other_backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusView other_view{&other_backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    auto registered = view.acquire(cfg);
    ASSERT_TRUE(registered.has_value()) << "err=" << v2::error::toString(registered.error());
    auto foreign = other_view.acquire(cfg);
    ASSERT_TRUE(foreign.has_value()) << "err=" << v2::error::toString(foreign.error());
    // The same pins in two domains are two buses.
    EXPECT_NE(foreign.value(), registered.value());

    auto invalid = view.close(foreign.value());
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(other_backend.liveCount(), 1u);

    auto same = view.acquire(cfg);
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    EXPECT_EQ(same.value(), registered.value());
    EXPECT_EQ(backend.make_calls, 1);
}

TEST(BusViewClose, NoMutationFailureRollsBackLiveAndCanRetry)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl    = 22;
    cfg.pin_sda    = 21;
    auto* scripted = new ScriptedCloseI2cBus(std::vector<v2::bus::CloseOutcome>{
        v2::bus::CloseOutcome::noMutation(v2::error::error_t::TIMEOUT_ERROR),
        v2::bus::CloseOutcome::success(),
    });
    backend.next_bus.reset(scripted);

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    auto first = view.close(bus.value());
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::TIMEOUT_ERROR);
    // Nothing changed: the same handle still names the same live bus.
    EXPECT_EQ(lhal_test_support::peekBus(bus.value()), scripted);

    auto retried = view.close(bus.value());
    ASSERT_TRUE(retried.has_value());
    EXPECT_EQ(backend.liveCount(), 0u);
}

TEST(BusViewClose, PeerUnconfirmedNoMutationStillRollsBackLiveForSingleClose)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;
    backend.next_bus.reset(new ScriptedCloseI2cBus(std::vector<v2::bus::CloseOutcome>{
        v2::bus::CloseOutcome::peerUnconfirmed(v2::bus::CloseOutcome::noMutation(v2::error::error_t::TIMEOUT_ERROR)),
        v2::bus::CloseOutcome::success(),
    }));

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    auto first = view.close(bus.value());
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::TIMEOUT_ERROR);

    // Single-bus close (unlike closeDomain) restores Live even when the
    // peer is unconfirmed: the same handle re-acquires the same bus.
    auto same = view.acquire(cfg);
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    EXPECT_EQ(same.value(), bus.value());
    EXPECT_EQ(backend.make_calls, 1);

    auto retried = view.close(bus.value());
    ASSERT_TRUE(retried.has_value());
    EXPECT_EQ(backend.liveCount(), 0u);
}

TEST(BusViewQuery, ZeroDomainBackendIsRejectedBeforeQuery)
{
    struct ZeroDomainBackend : FakeHalBackend {
        uint8_t ownerDomainId(void) const override
        {
            return 0;
        }
    };
    FakeHalBackend backend;
    ZeroDomainBackend zero_backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusView zero_view{&zero_backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    // Domain id 0 means none was reserved: queries must refuse rather
    // than fall through to an unrestricted registry query.
    auto broken = zero_view.isBroken(bus.value());
    ASSERT_FALSE(broken.has_value());
    EXPECT_EQ(broken.error(), v2::error::error_t::INVALID_STATE);
    auto name = zero_view.backendName(bus.value());
    ASSERT_FALSE(name.has_value());
    EXPECT_EQ(name.error(), v2::error::error_t::INVALID_STATE);

    ASSERT_TRUE(view.close(bus.value()).has_value());
}

TEST(BusViewClose, PartialFailureQuarantinesAcquireAndSameHandleCanRetry)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;
    backend.next_bus.reset(new ScriptedCloseI2cBus(std::vector<v2::bus::CloseOutcome>{
        v2::bus::CloseOutcome::partialOrUnknown(v2::error::error_t::IO_ERROR),
        v2::bus::CloseOutcome::success(),
    }));

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    auto first = view.close(bus.value());
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(backend.liveCount(), 1u);

    auto blocked = view.acquire(cfg);
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), v2::error::error_t::BUSY);

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{bus.value(), access_cfg};
    auto operation = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(operation.has_value());
    EXPECT_EQ(operation.error(), v2::error::error_t::CLOSED);

    auto retried = view.close(bus.value());
    ASSERT_TRUE(retried.has_value());
    EXPECT_EQ(backend.liveCount(), 0u);
}

TEST(BusViewClose, QuarantinedFacadeIsRetriedByCloseDomainAndReclaimsSlot)
{
    FakeHalBackend backend;
    v2::i2c::BusView view{&backend};
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;

    std::unique_ptr<v2::i2c::Bus> facade{new v2::i2c::Bus()};
    auto scripted  = std::unique_ptr<ScriptedCloseI2cBus>{new ScriptedCloseI2cBus({
        v2::bus::CloseOutcome::partialOrUnknown(v2::error::error_t::IO_ERROR),
        v2::bus::CloseOutcome::success(),
    })};
    auto* observed = scripted.get();
    ASSERT_TRUE(facade->swapBackend(std::move(scripted), lhal::v2::bus::WaitForever{}).has_value());
    backend.next_bus = std::move(facade);

    auto bus = view.acquire(cfg);
    ASSERT_TRUE(bus.has_value());

    auto first = view.close(bus.value());
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(observed->close_calls, 1);
    EXPECT_EQ(backend.liveCount(), 1u);

    // Closing the whole domain retries the quarantined teardown; its success
    // frees the slot.
    ASSERT_TRUE(v2::bus::GlobalBusRegistry::instance().closeDomain(backend.ownerDomainId()).has_value());
    EXPECT_EQ(backend.liveCount(), 0u);

    auto reacquired = view.acquire(cfg);
    ASSERT_TRUE(reacquired.has_value());
    EXPECT_EQ(backend.make_calls, 2);
}

// ---- backend query API defaults ------------------------

TEST(BusBackendQuery, DefaultsAreSafeForUnmigratedBus)
{
    // A bus that has not opted into the backend model answers the
    // safe defaults: software / no controller / unknown ceiling / never
    // swapped. This keeps the query API harmless for every kind (and test
    // fake) that inherits it before implementing.
    FakeI2cBus bus;
    v2::bus::IBus& base = bus;
    EXPECT_EQ(base.backendKind(), v2::types::backend_kind_t::Software);
    EXPECT_EQ(base.controllerId(), -1);
    EXPECT_EQ(base.maxFrequency(), 0u);
    EXPECT_EQ(base.backendGeneration(), 0u);
}

TEST(BusCapabilities, IsBoundedOwnedAndRejectsAbsentOrUnknownValues)
{
    static_assert(sizeof(v2::bus::BusCapabilities) == 32);
    static_assert(std::is_trivially_copyable_v<v2::bus::BusCapabilities>);

    const auto caps = v2::bus::detail::BusCapabilitiesBuilder{}
                          .enable(v2::bus::BusFeature::Transmit)
                          .setLimit(v2::bus::BusLimit::MaxAtomicTxBytes, 243)
                          .setGeneration(17)
                          .build();
    EXPECT_TRUE(caps.supports(v2::bus::BusFeature::Transmit));
    EXPECT_FALSE(caps.supports(v2::bus::BusFeature::Receive));
    EXPECT_FALSE(caps.supports(static_cast<v2::bus::BusFeature>(31)));
    EXPECT_FALSE(caps.supports(static_cast<v2::bus::BusFeature>(32)));
    ASSERT_TRUE(caps.limit(v2::bus::BusLimit::MaxAtomicTxBytes).has_value());
    EXPECT_EQ(caps.limit(v2::bus::BusLimit::MaxAtomicTxBytes).value(), 243u);
    ASSERT_FALSE(caps.limit(v2::bus::BusLimit::MaxAtomicRxBytes).has_value());
    EXPECT_EQ(caps.limit(v2::bus::BusLimit::MaxAtomicRxBytes).error(), v2::error::error_t::UNSUPPORTED);
    ASSERT_FALSE(caps.limit(static_cast<v2::bus::BusLimit>(4)).has_value());
    EXPECT_EQ(caps.limit(static_cast<v2::bus::BusLimit>(4)).error(), v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(caps.generation(), 17u);
}

TEST(BusCapabilities, UnmigratedKindBaseFailsClosedWithoutInventingFeaturesOrLimits)
{
    FakeI2cBus bus;
    const auto caps = bus.capabilities();
    EXPECT_FALSE(caps.supports(v2::bus::BusFeature::MasterTransfer));
    EXPECT_FALSE(caps.supports(v2::bus::BusFeature::Transmit));
    EXPECT_FALSE(caps.supports(v2::bus::BusFeature::Receive));
    EXPECT_FALSE(caps.supports(v2::bus::BusFeature::HardwareBackend));
    EXPECT_FALSE(caps.limit(v2::bus::BusLimit::MaxFrequencyHz).has_value());
    EXPECT_EQ(caps.generation(), 0u);
}

// ---- Lovyan_Hal.I2C BusView integration (real software backend) --------------

TEST(I2cBusView, AcquireInternsAndDrivesBackend)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    const auto added = runner.add(slave.service());
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    auto& hal = v2::getLovyan_Hal();

    // Portable config -> the selected local provider picks the bit-bang backend.
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = gpio.scl();
    cfg.pin_sda = gpio.sda();

    // First acquire creates the facade (software backend) for these pins.
    auto a = hal.I2C.acquire(cfg);
    ASSERT_TRUE(a.has_value());
    ASSERT_TRUE(a.value().valid());
    auto* bus = lhal_test_support::peekBus(a.value());
    ASSERT_NE(bus, nullptr);
    EXPECT_EQ(bus->getConfig().pin_scl, gpio.scl());  // facade exposes the wiring

    // Same pins -> SAME interned bus (one physical wiring, one bus).
    auto b = hal.I2C.acquire(cfg);
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(a.value(), b.value());

    // The registry-created facade actually drives the wire: probe the slave
    // through the handle (the probe passes the registry's lifetime gate).
    EXPECT_TRUE(a.value().probe(0x42, ::lhal::v2::bus::WaitFor::ms(50)).has_value());   // slave ACKs
    EXPECT_FALSE(a.value().probe(0x21, ::lhal::v2::bus::WaitFor::ms(50)).has_value());  // no device -> NACK

    // The facade forwards the query API to its (software) backend, so an
    // selected software acquire reports software with no controller.
    EXPECT_EQ(bus->backendKind(), v2::types::backend_kind_t::Software);
    EXPECT_EQ(bus->controllerId(), -1);
    ASSERT_TRUE(hal.I2C.close(a.value()).has_value());
}

// ---- Lovyan_Hal.I2C logical acquire (pins + intent,) ---------

TEST(BusViewLogical, RejectsMissingRequiredWiring)
{
    auto& hal      = v2::getLovyan_Hal();
    const auto i2c = hal.I2C.acquire(v2::i2c::LogicalBusConfig{}.setPinScl(22));
    ASSERT_FALSE(i2c.has_value());
    EXPECT_EQ(i2c.error(), v2::error::error_t::INVALID_ARGUMENT);

    const auto spi = hal.SPI.acquire(v2::spi::LogicalBusConfig{}.setPinMiso(19));
    ASSERT_FALSE(spi.has_value());
    EXPECT_EQ(spi.error(), v2::error::error_t::INVALID_ARGUMENT);
}

TEST(I2cBusViewLogical, LogicalAcquireCreatesSoftwareBusAndInterns)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    const auto added = runner.add(slave.service());
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    auto& hal = v2::getLovyan_Hal();

    // Logical acquire states pins + intent, not a backend type. Before any
    // commit it lands on the software backend, so the bus works immediately.
    v2::i2c::LogicalBusConfig req = v2::i2c::LogicalBusConfig{}.setPinScl(gpio.scl()).setPinSda(gpio.sda());
    req.intent                    = v2::i2c::automatic();

    auto a = hal.I2C.acquire(req);
    ASSERT_TRUE(a.has_value());
    auto* bus = lhal_test_support::peekBus(a.value());
    ASSERT_NE(bus, nullptr);
    EXPECT_EQ(bus->getConfig().pin_scl, gpio.scl());
    EXPECT_EQ(bus->backendKind(), v2::types::backend_kind_t::Software);                // software before commit
    EXPECT_TRUE(a.value().probe(0x42, ::lhal::v2::bus::WaitFor::ms(50)).has_value());  // drives the wire on software

    // Identity is the pins alone: a portable acquire of the SAME wiring
    // shares the interned instance (first backend wins).
    v2::i2c::BusConfig portable;
    portable.pin_scl = gpio.scl();
    portable.pin_sda = gpio.sda();
    auto b           = hal.I2C.acquire(portable);
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(a.value(), b.value());  // same wiring -> same bus
    ASSERT_TRUE(hal.I2C.close(a.value()).has_value());
}

// ---- i2c::Bus facade hot-swap --------------------------

TEST(I2cFacadeSwap, SwapBackendTracksQueryAndBumpsGeneration)
{
    v2::i2c::Bus facade;
    // Start on the selected provider via the portable init. The pins
    // are arbitrary -- no wire I/O is performed in this test.
    v2::i2c::BusConfig sw;
    sw.pin_scl = 22;
    sw.pin_sda = 21;
    ASSERT_TRUE(facade.init(sw).has_value());
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Software);
    EXPECT_EQ(facade.backendGeneration(), 1u);
    const auto software_caps = facade.capabilities();
    EXPECT_TRUE(software_caps.supports(v2::bus::BusFeature::ManagedAllocation));
    EXPECT_TRUE(software_caps.supports(v2::bus::BusFeature::MasterTransfer));
    EXPECT_FALSE(software_caps.supports(v2::bus::BusFeature::HardwareBackend));
    EXPECT_EQ(software_caps.generation(), 1u);

    int closes_a = 0;
    int closes_b = 0;

    // Swap to a fake hardware backend: the query API tracks the new backend
    // and the generation counter advances.
    ASSERT_TRUE(
        facade
            .swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(1, &closes_a)}, lhal::v2::bus::WaitForever{})
            .has_value());
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(facade.controllerId(), 1);
    EXPECT_EQ(facade.maxFrequency(), 400000u);
    EXPECT_EQ(facade.backendGeneration(), 2u);
    const auto hardware_caps = facade.capabilities();
    EXPECT_TRUE(hardware_caps.supports(v2::bus::BusFeature::ManagedAllocation));
    EXPECT_TRUE(hardware_caps.supports(v2::bus::BusFeature::HardwareBackend));
    ASSERT_TRUE(hardware_caps.limit(v2::bus::BusLimit::MaxFrequencyHz).has_value());
    EXPECT_EQ(hardware_caps.limit(v2::bus::BusLimit::MaxFrequencyHz).value(), 400000u);
    EXPECT_EQ(hardware_caps.generation(), 2u);
    // A snapshot owns its values; a later hot-swap cannot mutate it.
    EXPECT_FALSE(software_caps.supports(v2::bus::BusFeature::HardwareBackend));
    EXPECT_EQ(software_caps.generation(), 1u);
    EXPECT_EQ(closes_a, 0);  // backend A is live, not closed yet

    // A second swap tears down backend A and advances the generation again.
    ASSERT_TRUE(
        facade
            .swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(0, &closes_b)}, lhal::v2::bus::WaitForever{})
            .has_value());
    EXPECT_EQ(closes_a, 1);  // old backend closed on swap
    EXPECT_EQ(facade.controllerId(), 0);
    EXPECT_EQ(facade.backendGeneration(), 3u);

    // A null backend is rejected without disturbing the live one.
    auto bad = facade.swapBackend(nullptr, lhal::v2::bus::WaitForever{});
    EXPECT_FALSE(bad.has_value());
    EXPECT_EQ(bad.error(), v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(facade.controllerId(), 0);
    EXPECT_EQ(facade.backendGeneration(), 3u);
}

TEST(I2cFacadeCapabilities, DirectCloseAndReinitPublishDistinctGenerations)
{
    v2::i2c::Bus facade;
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = 22;
    cfg.pin_sda = 21;
    ASSERT_TRUE(
        facade.adoptPortableBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(1, nullptr)}, cfg).has_value());
    const auto first = facade.capabilities();
    EXPECT_EQ(first.generation(), 1u);
    EXPECT_TRUE(first.supports(v2::bus::BusFeature::HardwareBackend));
    ASSERT_TRUE(first.limit(v2::bus::BusLimit::MaxFrequencyHz).has_value());
    EXPECT_EQ(first.limit(v2::bus::BusLimit::MaxFrequencyHz).value(), 400000u);

    ASSERT_TRUE(facade.close().has_value());
    const auto closed = facade.capabilities();
    EXPECT_NE(closed.generation(), first.generation());
    EXPECT_FALSE(closed.supports(v2::bus::BusFeature::MasterTransfer));
    EXPECT_FALSE(closed.supports(v2::bus::BusFeature::HardwareBackend));
    EXPECT_FALSE(closed.limit(v2::bus::BusLimit::MaxFrequencyHz).has_value());
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Software);
    EXPECT_EQ(facade.maxFrequency(), 0u);

    ASSERT_TRUE(facade.init(cfg).has_value());
    const auto reopened = facade.capabilities();
    EXPECT_NE(reopened.generation(), closed.generation());
    EXPECT_FALSE(reopened.supports(v2::bus::BusFeature::HardwareBackend));
    EXPECT_TRUE(reopened.supports(v2::bus::BusFeature::MasterTransfer));
    EXPECT_EQ(first.generation(), 1u);
}

TEST(I2cFacadeCapabilities, ConcurrentQueriesObserveOnlyCommittedSnapshots)
{
    v2::i2c::Bus facade;
    ASSERT_TRUE(facade
                    .swapBackend(std::unique_ptr<v2::i2c::IBus>{new CoherentCapabilityBackend(false)},
                                 lhal::v2::bus::WaitFor::ms(1000))
                    .has_value());
    std::atomic<bool> start{false};
    std::atomic<bool> reader_ready{false};
    std::atomic<bool> done{false};
    std::atomic<bool> failed{false};
    std::atomic<size_t> observations{0};

    std::thread reader{[&] {
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        uint32_t previous_generation = 0;
        while (!done.load(std::memory_order_acquire)) {
            const auto snapshot = facade.capabilities();
            reader_ready.store(true, std::memory_order_release);
            observations.fetch_add(1, std::memory_order_relaxed);
            auto tx_limit = snapshot.limit(v2::bus::BusLimit::MaxAtomicTxBytes);
            auto rx_limit = snapshot.limit(v2::bus::BusLimit::MaxAtomicRxBytes);
            if (!rx_limit.has_value() ||
                *rx_limit != (snapshot.supports(v2::bus::BusFeature::LowPowerBackend) ? 65535u : 32767u) ||
                !tx_limit.has_value() ||
                tx_limit.value() != (snapshot.supports(v2::bus::BusFeature::LowPowerBackend) ? 111u : 222u) ||
                snapshot.generation() < previous_generation) {
                failed.store(true, std::memory_order_release);
                break;
            }
            previous_generation = snapshot.generation();
        }
    }};

    start.store(true, std::memory_order_release);
    while (!reader_ready.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    for (size_t i = 0; i < 500; ++i) {
        auto swapped = facade.swapBackend(std::unique_ptr<v2::i2c::IBus>{new CoherentCapabilityBackend((i & 1u) != 0)},
                                          lhal::v2::bus::WaitFor::ms(1000));
        if (!swapped.has_value()) {
            failed.store(true, std::memory_order_release);
            break;
        }
    }
    done.store(true, std::memory_order_release);
    reader.join();
    EXPECT_FALSE(failed.load(std::memory_order_acquire));
    EXPECT_GT(observations.load(std::memory_order_relaxed), 1u);
}

TEST(I2cFacadeSwap, NoMutationCloseFailureKeepsFacadeLiveAndPropagatesExactError)
{
    v2::i2c::Bus facade;
    auto scripted  = std::unique_ptr<ScriptedCloseI2cBus>{new ScriptedCloseI2cBus({
        v2::bus::CloseOutcome::noMutation(v2::error::error_t::TIMEOUT_ERROR),
        v2::bus::CloseOutcome::success(),
    })};
    auto* observed = scripted.get();
    auto installed = facade.swapBackend(std::move(scripted), lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(installed.has_value()) << "err=" << v2::error::toString(installed.error());

    auto failed =
        facade.swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(1, nullptr)}, lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(observed->close_calls, 1);

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{facade, access_cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));

    auto retried =
        facade.swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(0, nullptr)}, lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(retried.has_value()) << "err=" << v2::error::toString(retried.error());
}

TEST(I2cFacadeSwap, PartialCloseFailureQuarantinesFacadeUntilCloseRetry)
{
    v2::i2c::Bus facade;
    auto scripted  = std::unique_ptr<ScriptedCloseI2cBus>{new ScriptedCloseI2cBus({
        v2::bus::CloseOutcome::partialOrUnknown(v2::error::error_t::IO_ERROR),
        v2::bus::CloseOutcome::success(),
    })};
    auto* observed = scripted.get();
    auto installed = facade.swapBackend(std::move(scripted), lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(installed.has_value()) << "err=" << v2::error::toString(installed.error());

    auto failed =
        facade.swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeHwBackend(1, nullptr)}, lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(observed->close_calls, 1);

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{facade, access_cfg};
    auto rejected = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), v2::error::error_t::CLOSED);

    auto retried = facade.close();
    ASSERT_TRUE(retried.has_value()) << "err=" << v2::error::toString(retried.error());
}

TEST(I2cFacadeClose, FailureKeepsBackendForRetry)
{
    v2::i2c::Bus facade;
    int closes = 0;
    ASSERT_TRUE(facade
                    .swapBackend(std::unique_ptr<v2::i2c::IBus>{new FailingCloseHwBackend(1, &closes)},
                                 lhal::v2::bus::WaitForever{})
                    .has_value());
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(facade.controllerId(), 1);
    EXPECT_EQ(facade.backendGeneration(), 1u);

    auto first = facade.close();
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(closes, 1);
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(facade.controllerId(), 1);
    EXPECT_EQ(facade.backendGeneration(), 1u);

    auto retry = facade.close();
    ASSERT_FALSE(retry.has_value());
    EXPECT_EQ(retry.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(closes, 2);
}

TEST(I2cFacadeClose, PreservesOwnedBackendNoMutationClassification)
{
    v2::i2c::Bus facade;
    auto scripted  = std::unique_ptr<ScriptedCloseI2cBus>{new ScriptedCloseI2cBus({
        v2::bus::CloseOutcome::noMutation(v2::error::error_t::TIMEOUT_ERROR),
        v2::bus::CloseOutcome::success(),
    })};
    auto* observed = scripted.get();
    auto swapped   = facade.swapBackend(std::move(scripted), lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(swapped.has_value()) << "err=" << v2::error::toString(swapped.error());

    auto first = facade.close();
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(observed->close_calls, 1);

    auto retried = facade.close();
    ASSERT_TRUE(retried.has_value()) << "err=" << v2::error::toString(retried.error());
}

TEST(I2cFacadeClose, DefaultCloseIsNoopSuccess)
{
    v2::i2c::Bus facade;
    ASSERT_TRUE(
        facade.swapBackend(std::unique_ptr<v2::i2c::IBus>{new FakeI2cBus()}, lhal::v2::bus::WaitForever{}).has_value());

    EXPECT_TRUE(facade.close().has_value());
    auto repeated = facade.close();
    ASSERT_FALSE(repeated.has_value());
    EXPECT_EQ(repeated.error(), v2::error::error_t::CLOSED);
}

TEST(I2cFacadeClose, DirectCloseThenInitReopensForAccess)
{
    v2::i2c::Bus bus;
    v2::i2c::BusConfig cfg;
    cfg.pin_scl      = 22;
    cfg.pin_sda      = 21;
    auto initialized = bus.init(cfg);
    ASSERT_TRUE(initialized.has_value()) << "err=" << v2::error::toString(initialized.error());

    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    auto reopened = bus.init(cfg);
    ASSERT_TRUE(reopened.has_value()) << "err=" << v2::error::toString(reopened.error());

    v2::i2c::MasterAccessConfig access_cfg{};
    access_cfg.address = 0x42;
    v2::i2c::MasterAccessor accessor{bus, access_cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));

    auto reclosed = bus.close();
    ASSERT_TRUE(reclosed.has_value()) << "err=" << v2::error::toString(reclosed.error());
}

// ---- Accessor bound through a handle (canonical registry path) ---------
//
// `Lovyan_Hal.<kind>.acquire(cfg)` returns a handle; the registry owns the bus.
// An accessor built from the acquire temporary keeps only the handle, and the
// bus stays open after the temporary is gone, so the accessor still drives
// the wire. Closing the bus makes the dormant accessor report CLOSED.
TEST(I2cBusViewHandle, AccessorBuiltFromTheAcquireTemporaryDrivesTheBus)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    const auto added = runner.add(slave.service());
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    auto& hal = v2::getLovyan_Hal();
    v2::i2c::BusConfig cfg;
    cfg.pin_scl = gpio.scl();
    cfg.pin_sda = gpio.sda();

    v2::i2c::MasterAccessConfig present{};
    present.address = 0x42;  // the slave that ACKs
    v2::i2c::MasterAccessConfig absent{};
    absent.address = 0x21;  // no device -> NACK

    v2::i2c::MasterAccessor dev{hal.I2C.acquire(cfg).value(), present};
    EXPECT_TRUE(dev.probe().has_value());
    v2::i2c::MasterAccessor miss{hal.I2C.acquire(cfg).value(), absent};
    EXPECT_FALSE(miss.probe().has_value());

    ASSERT_TRUE(hal.I2C.close(dev.handle()).has_value());
    auto closed = dev.probe();
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), v2::error::error_t::CLOSED);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}

TEST(TypedManagementWait, UnrepresentableSwapIsRejectedBeforeBackendChange)
{
    namespace v2 = lhal::v2;
    v2::i2c::Bus facade;
    auto rejected = facade.swapPending(v2::bus::WaitFor::ms(uint64_t{UINT32_MAX}));
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) {
        EXPECT_EQ(rejected.error(), v2::error::error_t::UNSUPPORTED);
    }
    EXPECT_TRUE(facade.swapPending(v2::bus::WaitFor::ms(0)).has_value());
}
