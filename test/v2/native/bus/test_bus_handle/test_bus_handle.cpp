// SPDX-License-Identifier: MIT
// Native gtest for the opaque bus handle and the process-lifetime global bus
// registry: handle layout, per-domain interning, the Access lifetime gate,
// close / closeDomain refusal rules, generation checks across slot reuse,
// capacity, and generation retirement.

#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/bus_handle_peek.hpp"
#include <LovyanHAL.hpp>
#include <lhal/v2/hal/remote/runner_access.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>

namespace lhal::v2::bus {
// Slot fields are touched the way a registry operation does (ManageGuard:
// mutex + managing flag), so a gate fast path never races these writes.
struct GlobalBusRegistryTestAccess {
    static std::unique_ptr<GlobalBusRegistry> makeIsolated(void)
    {
        return std::unique_ptr<GlobalBusRegistry>(new GlobalBusRegistry());
    }
    static void seedGeneration(GlobalBusRegistry& registry, size_t slot, uint32_t generation)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        registry._slots[slot].generation = generation;
    }
    static uint32_t generation(GlobalBusRegistry& registry, size_t slot)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        return registry._slots[slot].generation;
    }
    static uint32_t inflight(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        return registry._slots[token.slot].inflight_count;
    }
    static GlobalBusRegistry::SlotState state(GlobalBusRegistry& registry, size_t slot)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        return registry._slots[slot].state;
    }
    // Uncounted raw access, used only to hold the bus lock through a
    // reference-bound accessor that the registry does not see.
    static IBus* uncountedBus(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        return registry._slots[token.slot].bus.get();
    }
    // Drops gate entries deliberately left counted by a failed unlock, once
    // the test has released the lock itself.
    static void resetInflight(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        registry._slots[token.slot].inflight_count = 0;
    }
    static void setInflight(GlobalBusRegistry& registry, const BusHandleToken& token, uint32_t count)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        registry._slots[token.slot].inflight_count = count;
    }
};
}  // namespace lhal::v2::bus

namespace {

namespace v2    = lhal::v2;
namespace bus   = lhal::v2::bus;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
namespace i2c   = lhal::v2::i2c;
using bus::BusHandleToken;
using bus::BusRole;
using bus::GlobalBusRegistry;
using bus::GlobalBusRegistryTestAccess;
using v2::result_t;
using v2::types::bus_kind_t;
using SlotState = GlobalBusRegistry::SlotState;

std::atomic<int> g_destroyed{0};
std::atomic<int> g_close_calls{0};

// Tier-C fake: every transfer succeeds; a read returns `rx_value`. The
// teardown outcome, the reported role, lock release, and Access begin are
// selectable, and hooks run inside teardown and transfers.
class FakeI2cBus : public i2c::IBus {
public:
    explicit FakeI2cBus(bus::CloseOutcome close_outcome = bus::CloseOutcome::success()) : _close_outcome{close_outcome}
    {
    }
    ~FakeI2cBus() override
    {
        ++g_destroyed;
        if (on_destroy) on_destroy();
    }
    void setCloseOutcome(bus::CloseOutcome outcome)
    {
        _close_outcome = outcome;
    }
    BusRole busRole(void) const override
    {
        if (throw_on_role) throw std::runtime_error("role query");
        return reported_role;
    }
    // Exposes the direct close that registry ownership must refuse.
    result_t<void> closeDirect(void)
    {
        return v2::bus::IBus::close();
    }
    // Releases the lock that a simulated failure left held.
    result_t<void> releaseLockForTest(bus::IAccessor& owner)
    {
        return i2c::IBus::releaseAccessLock(owner);
    }

    uint8_t rx_value = 0x5A;
    std::atomic<int> transfers{0};
    BusRole reported_role = BusRole::Master;
    bool throw_on_role    = false;
    bool throw_on_close   = false;
    bool fail_unlock      = false;
    bool fail_begin       = false;
    std::function<void()> on_close;
    std::function<void()> on_destroy;
    std::function<void()> on_transfer;
    std::function<void()> on_begin;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++g_close_calls;
        if (on_close) on_close();
        if (throw_on_close) throw std::runtime_error("teardown");
        return _close_outcome;
    }
    result_t<void> releaseAccessLock(bus::IAccessor& owner) override
    {
        if (fail_unlock) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        return i2c::IBus::releaseAccessLock(owner);
    }
    result_t<void> beginOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        if (fail_begin) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        if (on_begin) on_begin();
        return i2c::IBus::beginOperationBackend(context);
    }
    result_t<void> transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                             const i2c::TransferDesc&, data::ConstDataSpan, data::ConstDataSpan,
                                             data::DataSpan rx) override
    {
        ++transfers;
        if (on_transfer) on_transfer();
        for (size_t i = 0; i < rx.size; ++i) {
            rx.data[i] = rx_value;
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

private:
    bus::CloseOutcome _close_outcome;
};

// Tests that need more than one slot at a time skip on smaller builds of
// LHAL_CONFIG_BUS_REGISTRY_CAPACITY (the minimum is 1).
#define REQUIRE_REGISTRY_SLOTS(n)                                                                              \
    do {                                                                                                       \
        if (GlobalBusRegistry::kCapacity < (n)) {                                                              \
            GTEST_SKIP() << "needs " << (n) << " registry slots, built with " << GlobalBusRegistry::kCapacity; \
        }                                                                                                      \
    } while (0)

bus::ResourceKey i2cKey(v2::types::gpio_number_t scl, v2::types::gpio_number_t sda)
{
    return bus::ResourceKey::fromPins(bus_kind_t::I2C, {scl, sda});
}

result_t<BusHandleToken> acquireFake(GlobalBusRegistry& registry, uint8_t domain, const bus::ResourceKey& key,
                                     FakeI2cBus** made_out = nullptr)
{
    return registry.acquireOrFind(domain, bus_kind_t::I2C, BusRole::Master, key,
                                  [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                                      auto made = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
                                      if (made_out != nullptr) *made_out = made.get();
                                      return std::unique_ptr<bus::IBus>(std::move(made));
                                  });
}

i2c::BusHandle acquireGlobal(uint8_t domain, const bus::ResourceKey& key, FakeI2cBus** made_out = nullptr)
{
    auto token = acquireFake(GlobalBusRegistry::instance(), domain, key, made_out);
    EXPECT_TRUE(token.has_value()) << "err=" << error::toString(token.error());
    return token.has_value() ? i2c::BusHandle{token.value()} : i2c::BusHandle{};
}

i2c::MasterAccessConfig deviceConfig(uint16_t address = 0x40)
{
    i2c::MasterAccessConfig cfg{};
    cfg.address = address;
    return cfg;
}

// Each test owns distinct domains of the process-wide registry and closes
// them on exit, so tests do not observe each other's buses.
class DomainCleanup {
public:
    explicit DomainCleanup(std::initializer_list<uint8_t> domains) : _domains{domains}
    {
    }
    ~DomainCleanup()
    {
        for (auto domain : _domains) {
            (void)GlobalBusRegistry::instance().closeDomain(domain);
        }
    }

private:
    std::vector<uint8_t> _domains;
};

bool waitUntil(const std::function<bool()>& condition, std::chrono::milliseconds limit)
{
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (condition()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return condition();
}

error::error_t errorOf(const result_t<void>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}
error::error_t errorOf(const result_t<BusHandleToken>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

//--------------------------------------------------------------------------
// Handle value shape

TEST(BusHandle, IsAnEightByteTriviallyCopyableValue)
{
    static_assert(sizeof(BusHandleToken) == 8u, "token size");
    static_assert(std::is_trivially_copyable<BusHandleToken>::value, "token copy");
    static_assert(sizeof(i2c::BusHandle) == 8u, "i2c handle size");
    static_assert(std::is_trivially_copyable<i2c::BusHandle>::value, "i2c handle copy");
    static_assert(sizeof(v2::spi::BusHandle) == 8u && sizeof(v2::uart::BusHandle) == 8u &&
                      sizeof(v2::i2s::BusHandle) == 8u && sizeof(v2::pdm::BusHandle) == 8u &&
                      sizeof(i2c::SlaveBusHandle) == 8u && sizeof(v2::spi::SlaveBusHandle) == 8u,
                  "typed handle size");
    static_assert(!std::is_convertible<v2::spi::BusHandle, i2c::BusHandle>::value, "kinds do not convert");
    static_assert(!std::is_convertible<i2c::SlaveBusHandle, i2c::BusHandle>::value, "roles do not convert");

    i2c::BusHandle none;
    EXPECT_FALSE(none.valid());
    EXPECT_FALSE(static_cast<bool>(none));
    EXPECT_EQ(none, i2c::BusHandle{});

    BusHandleToken token;
    token.slot       = 3;
    token.kind       = static_cast<uint8_t>(bus_kind_t::I2C);
    token.role       = static_cast<uint8_t>(BusRole::Master);
    token.generation = 7;
    i2c::BusHandle typed{token};
    EXPECT_TRUE(typed.valid());
    EXPECT_EQ(typed.token(), token);
    EXPECT_NE(typed, none);

    // A token of another kind or role does not become a typed handle.
    EXPECT_FALSE(v2::spi::BusHandle{token}.valid());
    EXPECT_FALSE(i2c::SlaveBusHandle{token}.valid());
}

//--------------------------------------------------------------------------
// Interning per domain

TEST(GlobalBusRegistry, SameDomainAndKeyReusesOneSlot)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{11, 12};
    auto& registry = GlobalBusRegistry::instance();
    const auto key = i2cKey(21, 22);

    int makes  = 0;
    auto maker = [&]() -> result_t<std::unique_ptr<bus::IBus>> {
        ++makes;
        return std::unique_ptr<bus::IBus>(new FakeI2cBus());
    };
    auto a = registry.acquireOrFind(11, bus_kind_t::I2C, BusRole::Master, key, maker);
    auto b = registry.acquireOrFind(11, bus_kind_t::I2C, BusRole::Master, key, maker);
    ASSERT_TRUE(a.has_value()) << "err=" << error::toString(a.error());
    ASSERT_TRUE(b.has_value()) << "err=" << error::toString(b.error());
    EXPECT_EQ(a.value(), b.value());
    EXPECT_EQ(makes, 1);

    // The same pins from another domain are a separate bus.
    auto c = registry.acquireOrFind(12, bus_kind_t::I2C, BusRole::Master, key, maker);
    ASSERT_TRUE(c.has_value()) << "err=" << error::toString(c.error());
    EXPECT_NE(c.value().slot, a.value().slot);
    EXPECT_EQ(makes, 2);
    EXPECT_EQ(registry.occupiedCount(11), 1u);
    EXPECT_EQ(registry.occupiedCount(12), 1u);

    // Closing one domain's bus leaves the other domain's bus usable.
    ASSERT_TRUE(registry.close(a.value()).has_value());
    i2c::MasterAccessor other{i2c::BusHandle{c.value()}, deviceConfig()};
    auto read = other.readRegister8(0x10);
    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(read.value(), 0x5A);
}

TEST(GlobalBusRegistry, HitChecksRoleBindingAndValidator)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    const auto key = i2cKey(1, 2);
    ASSERT_TRUE(acquireFake(registry, 1, key).has_value());

    auto slave = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Slave, key, [] {
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())};
    });
    ASSERT_FALSE(slave.has_value());
    EXPECT_EQ(slave.error(), error::error_t::INVALID_STATE);

    bus::BindingDescriptor other_binding;
    other_binding.provider = 7;
    auto rebound           = registry.acquireOrFind(
        1, bus_kind_t::I2C, BusRole::Master, key, other_binding, [](bus::IBus&) -> result_t<void> { return {}; },
        [] { return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())}; });
    ASSERT_FALSE(rebound.has_value());
    EXPECT_EQ(rebound.error(), error::error_t::INVALID_STATE);

    auto refused = registry.acquireOrFind(
        1, bus_kind_t::I2C, BusRole::Master, key, bus::BindingDescriptor{},
        [](bus::IBus&) -> result_t<void> { return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT); },
        [] { return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())}; });
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(registry.occupiedCount(), 1u);
    ASSERT_TRUE(registry.closeDomain(1).has_value());
}

TEST(GlobalBusRegistry, FailedOrMismatchedMakeLeavesSlotEmpty)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    const auto key = i2cKey(1, 2);

    auto failed = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Master, key, []() {
        return result_t<std::unique_ptr<bus::IBus>>{lhal::v2::make_unexpected(error::error_t::IO_ERROR)};
    });
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(registry.occupiedCount(), 0u);

    auto null_bus = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Master, key, []() {
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>{}};
    });
    ASSERT_FALSE(null_bus.has_value());
    EXPECT_EQ(null_bus.error(), error::error_t::OUT_OF_RESOURCE);

    // An SPI key with an I2C request is rejected before anything is made.
    auto wrong_key = registry.acquireOrFind(1, bus_kind_t::SPI, BusRole::Master, key, []() {
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())};
    });
    ASSERT_FALSE(wrong_key.has_value());
    EXPECT_EQ(wrong_key.error(), error::error_t::INVALID_ARGUMENT);

    // A factory returning a bus of another kind is not published.
    const int destroyed_before = g_destroyed.load();
    auto spi_key               = bus::ResourceKey::fromPins(bus_kind_t::SPI, {5, 6, 7});
    auto mismatched            = registry.acquireOrFind(1, bus_kind_t::SPI, BusRole::Master, spi_key, []() {
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())};
    });
    ASSERT_FALSE(mismatched.has_value());
    EXPECT_EQ(mismatched.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(g_destroyed.load(), destroyed_before + 1);
    EXPECT_EQ(registry.occupiedCount(), 0u);

    // The identity is usable again after every failure.
    auto ok = acquireFake(registry, 1, key);
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());
    ASSERT_TRUE(registry.closeDomain(1).has_value());
}

//--------------------------------------------------------------------------
// Lifetime gate

TEST(GlobalBusRegistry, EnterAccessChecksKindRoleAndGeneration)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    auto token     = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_TRUE(token.has_value());

    auto wrong_kind = registry.enterAccess(token.value(), bus_kind_t::SPI, BusRole::Master);
    ASSERT_FALSE(wrong_kind.has_value());
    EXPECT_EQ(wrong_kind.error(), error::error_t::INVALID_ARGUMENT);
    auto wrong_role = registry.enterAccess(token.value(), bus_kind_t::I2C, BusRole::Slave);
    ASSERT_FALSE(wrong_role.has_value());
    EXPECT_EQ(wrong_role.error(), error::error_t::INVALID_ARGUMENT);

    auto stale = token.value();
    ++stale.generation;
    auto mismatched = registry.enterAccess(stale, bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(mismatched.has_value());
    EXPECT_EQ(mismatched.error(), error::error_t::CLOSED);
    auto invalid = registry.enterAccess(BusHandleToken{}, bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error::error_t::CLOSED);

    auto entered = registry.enterAccess(token.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_TRUE(entered.has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, token.value()), 1u);
    ASSERT_TRUE(registry.leaveAccess(token.value()).has_value());
    // A leave without a matching enter is refused and changes nothing.
    EXPECT_FALSE(registry.leaveAccess(token.value()).has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, token.value()), 0u);
    ASSERT_TRUE(registry.close(token.value()).has_value());
}

TEST(BusHandleAccessor, DormantBoundAccessorReportsClosedAfterClose)
{
    DomainCleanup cleanup{21};
    auto handle = acquireGlobal(21, i2cKey(31, 32));
    ASSERT_TRUE(handle.valid());

    i2c::MasterAccessor dormant{handle, deviceConfig()};
    auto first = dormant.readRegister8(0x01);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    EXPECT_EQ(first.value(), 0x5A);
    EXPECT_TRUE(handle.probe(0x40).has_value());

    // A dormant accessor that stays bound does not block closing.
    const int destroyed_before = g_destroyed.load();
    auto closed                = GlobalBusRegistry::instance().close(handle.token());
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
    EXPECT_EQ(g_destroyed.load(), destroyed_before + 1);

    auto begun = dormant.beginAccess();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), error::error_t::CLOSED);
    EXPECT_FALSE(dormant.inAccess());
    auto read = dormant.readRegister8(0x01);
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::CLOSED);
    auto probed = handle.probe(0x40);
    ASSERT_FALSE(probed.has_value());
    EXPECT_EQ(probed.error(), error::error_t::CLOSED);
    EXPECT_FALSE(dormant.transferBusy());

    // Closing again with the same handle reports CLOSED.
    auto again = GlobalBusRegistry::instance().close(handle.token());
    ASSERT_FALSE(again.has_value());
    EXPECT_EQ(again.error(), error::error_t::CLOSED);
}

TEST(BusHandleAccessor, BindUnbindAndRebindToReference)
{
    DomainCleanup cleanup{22};
    auto handle = acquireGlobal(22, i2cKey(33, 34));
    ASSERT_TRUE(handle.valid());

    i2c::MasterAccessor accessor{deviceConfig()};
    auto invalid = accessor.bind(i2c::BusHandle{});
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);

    ASSERT_TRUE(accessor.bind(handle).has_value());
    EXPECT_EQ(accessor.handle(), handle);
    ASSERT_TRUE(accessor.beginAccess().has_value());
    // Rebinding or unbinding is refused while the Access holds the bus.
    auto rebind = accessor.bind(handle);
    ASSERT_FALSE(rebind.has_value());
    EXPECT_EQ(rebind.error(), error::error_t::INVALID_STATE);
    auto unbind_in_access = accessor.unbind();
    ASSERT_FALSE(unbind_in_access.has_value());
    EXPECT_EQ(unbind_in_access.error(), error::error_t::INVALID_STATE);
    auto nested = accessor.beginAccess();
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(GlobalBusRegistry::instance(), handle.token()), 1u);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(GlobalBusRegistry::instance(), handle.token()), 0u);

    ASSERT_TRUE(accessor.unbind().has_value());
    EXPECT_FALSE(accessor.handle().valid());

    // A reference bind clears the handle binding.
    FakeI2cBus own_bus;
    ASSERT_TRUE(accessor.bind(handle).has_value());
    ASSERT_TRUE(accessor.bind(own_bus).has_value());
    EXPECT_FALSE(accessor.handle().valid());
    auto read = accessor.readRegister8(0x02);
    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(own_bus.transfers.load(), 1);
}

TEST(BusHandleAccessor, ActiveAccessBlocksCloseAndCommunicationContinues)
{
    DomainCleanup cleanup{23};
    auto& registry = GlobalBusRegistry::instance();
    auto handle    = acquireGlobal(23, i2cKey(35, 36));
    ASSERT_TRUE(handle.valid());

    i2c::MasterAccessor accessor{handle, deviceConfig()};
    ASSERT_TRUE(accessor.beginAccess().has_value());

    auto closed = registry.close(handle.token());
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::BUSY);
    auto domain_closed = registry.closeDomain(23);
    ASSERT_FALSE(domain_closed.has_value());
    EXPECT_EQ(domain_closed.error(), error::error_t::BUSY);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, handle.token().slot), SlotState::Live);

    // The open Access keeps working after the refused closes.
    auto read = accessor.readRegister8(0x03);
    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    ASSERT_TRUE(accessor.endAccess().has_value());

    ASSERT_TRUE(registry.close(handle.token()).has_value());
}

TEST(BusHandleAccessor, WaitingAccessBlocksCloseUntilItFinishes)
{
    DomainCleanup cleanup{24};
    auto& registry = GlobalBusRegistry::instance();
    auto handle    = acquireGlobal(24, i2cKey(37, 38));
    ASSERT_TRUE(handle.valid());

    // Hold the bus lock through a reference-bound accessor the registry does
    // not count, so the only counted Access is the one waiting for the lock.
    auto* raw = static_cast<i2c::IBus*>(GlobalBusRegistryTestAccess::uncountedBus(registry, handle.token()));
    ASSERT_NE(raw, nullptr);
    i2c::MasterAccessor holder{*raw, deviceConfig()};
    ASSERT_TRUE(holder.beginAccess(bus::WaitFor::ms(0)).has_value());

    std::atomic<bool> waiter_done{false};
    result_t<uint8_t> waiter_read = lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    std::thread waiter([&] {
        i2c::MasterAccessor accessor{handle, deviceConfig()};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(10000));
        if (begun.has_value()) {
            waiter_read = accessor.readRegister8(0x04);
            (void)accessor.endAccess();
        } else {
            waiter_read = lhal::v2::make_unexpected(begun.error());
        }
        waiter_done = true;
    });

    ASSERT_TRUE(waitUntil([&] { return GlobalBusRegistryTestAccess::inflight(registry, handle.token()) == 1u; },
                          std::chrono::milliseconds(5000)));
    auto closed = registry.close(handle.token());
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::BUSY);
    auto domain_closed = registry.closeDomain(24);
    ASSERT_FALSE(domain_closed.has_value());
    EXPECT_EQ(domain_closed.error(), error::error_t::BUSY);
    EXPECT_FALSE(waiter_done.load());

    ASSERT_TRUE(holder.endAccess().has_value());
    waiter.join();
    ASSERT_TRUE(waiter_read.has_value()) << "err=" << error::toString(waiter_read.error());
    EXPECT_EQ(waiter_read.value(), 0x5A);
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 0u);
    ASSERT_TRUE(registry.close(handle.token()).has_value());
}

TEST(BusHandleAccessor, DestroyingAccessorInAccessReleasesTheGate)
{
    DomainCleanup cleanup{25};
    auto& registry = GlobalBusRegistry::instance();
    auto handle    = acquireGlobal(25, i2cKey(39, 40));
    ASSERT_TRUE(handle.valid());
    {
        i2c::MasterAccessor accessor{handle, deviceConfig()};
        ASSERT_TRUE(accessor.beginAccess().has_value());
        EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 1u);
    }
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 0u);
    ASSERT_TRUE(registry.close(handle.token()).has_value());
}

//--------------------------------------------------------------------------
// Generation across slot reuse

TEST(BusHandleAccessor, ReusedSlotRejectsOldHandleAndAccessor)
{
    DomainCleanup cleanup{26};
    auto& registry = GlobalBusRegistry::instance();
    const auto key = i2cKey(41, 42);
    auto old       = acquireGlobal(26, key);
    ASSERT_TRUE(old.valid());
    i2c::MasterAccessor old_accessor{old, deviceConfig()};
    ASSERT_TRUE(registry.close(old.token()).has_value());

    FakeI2cBus* fresh_bus = nullptr;
    auto fresh            = acquireGlobal(26, key, &fresh_bus);
    ASSERT_TRUE(fresh.valid());
    ASSERT_EQ(fresh.token().slot, old.token().slot);
    EXPECT_NE(fresh.token().generation, old.token().generation);
    EXPECT_NE(fresh, old);

    auto stale_read = old_accessor.readRegister8(0x05);
    ASSERT_FALSE(stale_read.has_value());
    EXPECT_EQ(stale_read.error(), error::error_t::CLOSED);
    auto stale_probe = old.probe(0x40);
    ASSERT_FALSE(stale_probe.has_value());
    EXPECT_EQ(stale_probe.error(), error::error_t::CLOSED);
    auto stale_close = registry.close(old.token());
    ASSERT_FALSE(stale_close.has_value());
    EXPECT_EQ(stale_close.error(), error::error_t::CLOSED);
    EXPECT_EQ(fresh_bus->transfers.load(), 0);

    i2c::MasterAccessor fresh_accessor{fresh, deviceConfig()};
    auto read = fresh_accessor.readRegister8(0x05);
    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(fresh_bus->transfers.load(), 1);
}

//--------------------------------------------------------------------------
// closeDomain

TEST(GlobalBusRegistry, CloseDomainPrecheckClosesNothingWhenBusy)
{
    REQUIRE_REGISTRY_SLOTS(3);
    DomainCleanup cleanup{27, 28};
    auto& registry = GlobalBusRegistry::instance();
    auto first     = acquireGlobal(27, i2cKey(43, 44));
    auto second    = acquireGlobal(27, i2cKey(45, 46));
    auto foreign   = acquireGlobal(28, i2cKey(43, 44));
    ASSERT_TRUE(first.valid() && second.valid() && foreign.valid());

    i2c::MasterAccessor busy{first, deviceConfig()};
    i2c::MasterAccessor idle{second, deviceConfig()};
    i2c::MasterAccessor other{foreign, deviceConfig()};
    ASSERT_TRUE(busy.beginAccess().has_value());

    const int close_calls_before = g_close_calls.load();
    auto refused                 = registry.closeDomain(27);
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::BUSY);
    EXPECT_EQ(g_close_calls.load(), close_calls_before);
    EXPECT_EQ(registry.occupiedCount(27), 2u);
    auto idle_read = idle.readRegister8(0x06);
    ASSERT_TRUE(idle_read.has_value()) << "err=" << error::toString(idle_read.error());
    ASSERT_TRUE(busy.endAccess().has_value());

    auto closed = registry.closeDomain(27);
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
    EXPECT_EQ(registry.occupiedCount(27), 0u);
    EXPECT_EQ(registry.occupiedCount(28), 1u);

    auto busy_after = busy.readRegister8(0x06);
    ASSERT_FALSE(busy_after.has_value());
    EXPECT_EQ(busy_after.error(), error::error_t::CLOSED);
    auto idle_after = idle.readRegister8(0x06);
    ASSERT_FALSE(idle_after.has_value());
    EXPECT_EQ(idle_after.error(), error::error_t::CLOSED);
    auto other_read = other.readRegister8(0x06);
    ASSERT_TRUE(other_read.has_value()) << "err=" << error::toString(other_read.error());
}

TEST(GlobalBusRegistry, PartialTeardownQuarantinesAndRetries)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto isolated     = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry    = *isolated;
    FakeI2cBus* fails = nullptr;
    FakeI2cBus* works = nullptr;
    auto a            = acquireFake(registry, 1, i2cKey(1, 2), &fails);
    auto b            = acquireFake(registry, 1, i2cKey(3, 4), &works);
    ASSERT_TRUE(a.has_value() && b.has_value());
    fails->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));

    auto closed = registry.closeDomain(1);
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, a.value().slot), SlotState::Quarantined);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, b.value().slot), SlotState::Empty);

    // Old handles are closed; the identity stays reserved while quarantined.
    auto entered = registry.enterAccess(a.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(entered.has_value());
    EXPECT_EQ(entered.error(), error::error_t::CLOSED);
    auto reacquired = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_FALSE(reacquired.has_value());
    EXPECT_EQ(reacquired.error(), error::error_t::BUSY);

    // The original handle retries the teardown; it still fails here, so the
    // bus stays quarantined.
    const int close_calls_before = g_close_calls.load();
    auto retried_by_token        = registry.close(a.value());
    ASSERT_FALSE(retried_by_token.has_value());
    EXPECT_EQ(retried_by_token.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(g_close_calls.load(), close_calls_before + 1);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, a.value().slot), SlotState::Quarantined);

    // Once teardown can succeed, retrying through the domain frees the slot.
    auto* quarantined = static_cast<FakeI2cBus*>(GlobalBusRegistryTestAccess::uncountedBus(registry, a.value()));
    ASSERT_NE(quarantined, nullptr);
    quarantined->setCloseOutcome(bus::CloseOutcome::success());
    auto retried = registry.closeDomain(1);
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_EQ(registry.occupiedCount(), 0u);
    EXPECT_TRUE(acquireFake(registry, 1, i2cKey(1, 2)).has_value());
}

// closeDomain gives a bus whose teardown changed nothing its old handles
// back only when the whole call changed nothing. Once another bus of the
// call was closed, the domain is part-way closed and that bus is quarantined
// as well, whichever of the two was torn down first.
TEST(GlobalBusRegistry, CloseDomainRestoresUntouchedBusesOnlyWhenNothingChanged)
{
    REQUIRE_REGISTRY_SLOTS(2);
    for (const bool untouched_first : {true, false}) {
        SCOPED_TRACE(untouched_first ? "untouched bus in the lower slot" : "untouched bus in the upper slot");
        auto isolated     = GlobalBusRegistryTestAccess::makeIsolated();
        auto& registry    = *isolated;
        FakeI2cBus* lower = nullptr;
        FakeI2cBus* upper = nullptr;
        auto a            = acquireFake(registry, 1, i2cKey(1, 2), &lower);
        auto b            = acquireFake(registry, 1, i2cKey(3, 4), &upper);
        ASSERT_TRUE(a.has_value() && b.has_value());
        ASSERT_LT(a.value().slot, b.value().slot);
        FakeI2cBus* untouched      = untouched_first ? lower : upper;
        FakeI2cBus* other          = untouched_first ? upper : lower;
        const auto untouched_token = untouched_first ? a.value() : b.value();
        const auto other_token     = untouched_first ? b.value() : a.value();

        // Every teardown reports no change: nothing changed, both stay live.
        untouched->setCloseOutcome(bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR));
        other->setCloseOutcome(bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR));
        const auto none = registry.closeDomainDetailed(1);
        EXPECT_EQ(none.error, error::error_t::TIMEOUT_ERROR);
        EXPECT_FALSE(none.mutated);
        EXPECT_FALSE(none.peer_unconfirmed);
        EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, untouched_token.slot), SlotState::Live);
        EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, other_token.slot), SlotState::Live);
        EXPECT_EQ(GlobalBusRegistryTestAccess::generation(registry, untouched_token.slot), untouched_token.generation);

        // The other one closes: the untouched bus is no longer reachable
        // through the handle issued before the call.
        other->setCloseOutcome(bus::CloseOutcome::success());
        const auto partial = registry.closeDomainDetailed(1);
        EXPECT_EQ(partial.error, error::error_t::TIMEOUT_ERROR);
        EXPECT_TRUE(partial.mutated);
        EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, other_token.slot), SlotState::Empty);
        EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, untouched_token.slot), SlotState::Quarantined);
        auto entered = registry.enterAccess(untouched_token, bus_kind_t::I2C, BusRole::Master);
        ASSERT_FALSE(entered.has_value());
        EXPECT_EQ(entered.error(), error::error_t::CLOSED);

        // A retry that again changes nothing reports so and keeps the quarantine.
        const auto again = registry.closeDomainDetailed(1);
        EXPECT_EQ(again.error, error::error_t::TIMEOUT_ERROR);
        EXPECT_FALSE(again.mutated);
        EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, untouched_token.slot), SlotState::Quarantined);

        untouched->setCloseOutcome(bus::CloseOutcome::success());
        const auto finished = registry.closeDomainDetailed(1);
        EXPECT_TRUE(finished.ok());
        EXPECT_TRUE(finished.mutated);
        EXPECT_EQ(registry.occupiedCount(), 0u);
    }
}

// What closeDomainDetailed says about a call beyond its error: whether the
// call itself changed anything, and whether a failure was a peer's.
TEST(GlobalBusRegistry, CloseDomainDetailedTellsALocalFailureFromAnUnconfirmedPeer)
{
    auto isolated    = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry   = *isolated;
    FakeI2cBus* made = nullptr;
    auto token       = acquireFake(registry, 1, i2cKey(1, 2), &made);
    ASSERT_TRUE(token.has_value());

    // Refused by the precheck: nothing was touched.
    ASSERT_TRUE(registry.retainWireRef(token.value()).has_value());
    const auto refused = registry.closeDomainDetailed(1);
    EXPECT_EQ(refused.error, error::error_t::BUSY);
    EXPECT_FALSE(refused.mutated);
    EXPECT_FALSE(refused.peer_unconfirmed);
    ASSERT_TRUE(registry.releaseWireRef(token.value()).has_value());

    // A local failure that left the bus part-way torn down.
    made->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    const auto local = registry.closeDomainDetailed(1);
    EXPECT_EQ(local.error, error::error_t::IO_ERROR);
    EXPECT_TRUE(local.mutated);
    EXPECT_FALSE(local.peer_unconfirmed);

    // The same failure, caused by a peer that did not confirm.
    made->setCloseOutcome(
        bus::CloseOutcome::peerUnconfirmed(bus::CloseOutcome::partialOrUnknown(error::error_t::TIMEOUT_ERROR)));
    const auto peer = registry.closeDomainDetailed(1);
    EXPECT_EQ(peer.error, error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(peer.mutated);
    EXPECT_TRUE(peer.peer_unconfirmed);

    // A peer-unconfirmed no-mutation teardown still quarantines the slot so
    // old handles cannot re-enter while the caller drops the session and retries.
    made->setCloseOutcome(
        bus::CloseOutcome::peerUnconfirmed(bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR)));
    const auto unasked = registry.closeDomainDetailed(1);
    EXPECT_EQ(unasked.error, error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(unasked.mutated);
    EXPECT_TRUE(unasked.peer_unconfirmed);

    made->setCloseOutcome(bus::CloseOutcome::success());
    EXPECT_TRUE(registry.closeDomainDetailed(1).ok());
    EXPECT_EQ(registry.occupiedCount(), 0u);
}

TEST(GlobalBusRegistry, NoMutationTeardownRestoresTheBus)
{
    auto isolated    = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry   = *isolated;
    FakeI2cBus* made = nullptr;
    auto token       = acquireFake(registry, 1, i2cKey(1, 2), &made);
    ASSERT_TRUE(token.has_value());
    made->setCloseOutcome(bus::CloseOutcome::noMutation(error::error_t::TIMEOUT_ERROR));

    auto closed = registry.close(token.value());
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Live);
    auto entered = registry.enterAccess(token.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_TRUE(entered.has_value()) << "err=" << error::toString(entered.error());
    ASSERT_TRUE(registry.leaveAccess(token.value()).has_value());

    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.close(token.value()).has_value());
}

//--------------------------------------------------------------------------
// Remote wire references

TEST(GlobalBusRegistry, RemoteWireRefsBlockClose)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    auto token     = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_TRUE(token.has_value());

    ASSERT_TRUE(registry.retainWireRef(token.value()).has_value());
    auto closed = registry.close(token.value());
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::BUSY);
    auto domain_closed = registry.closeDomain(1);
    ASSERT_FALSE(domain_closed.has_value());
    EXPECT_EQ(domain_closed.error(), error::error_t::BUSY);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Live);

    ASSERT_TRUE(registry.releaseWireRef(token.value()).has_value());
    EXPECT_FALSE(registry.releaseWireRef(token.value()).has_value());
    ASSERT_TRUE(registry.close(token.value()).has_value());
    auto after = registry.retainWireRef(token.value());
    ASSERT_FALSE(after.has_value());
    EXPECT_EQ(after.error(), error::error_t::CLOSED);
}

//--------------------------------------------------------------------------
// Capacity and retirement

TEST(GlobalBusRegistry, CapacityExhaustionReturnsOutOfResource)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    BusHandleToken first{};
    for (size_t i = 0; i < GlobalBusRegistry::kCapacity; ++i) {
        auto pin   = static_cast<v2::types::gpio_number_t>(2 * i);
        auto token = acquireFake(registry, 1, i2cKey(pin, static_cast<v2::types::gpio_number_t>(pin + 1)));
        ASSERT_TRUE(token.has_value()) << "slot " << i << " err=" << error::toString(token.error());
        if (i == 0) first = token.value();
    }
    EXPECT_EQ(registry.occupiedCount(), GlobalBusRegistry::kCapacity);

    auto full = acquireFake(registry, 2, i2cKey(100, 101));
    ASSERT_FALSE(full.has_value());
    EXPECT_EQ(full.error(), error::error_t::OUT_OF_RESOURCE);

    ASSERT_TRUE(registry.close(first).has_value());
    auto reused = acquireFake(registry, 2, i2cKey(100, 101));
    ASSERT_TRUE(reused.has_value()) << "err=" << error::toString(reused.error());
    EXPECT_EQ(reused.value().slot, first.slot);
    ASSERT_TRUE(registry.closeDomain(1).has_value());
    ASSERT_TRUE(registry.closeDomain(2).has_value());
}

TEST(GlobalBusRegistry, ExhaustedGenerationRetiresTheSlot)
{
    auto isolated           = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry          = *isolated;
    constexpr uint32_t kMax = std::numeric_limits<uint32_t>::max();
    GlobalBusRegistryTestAccess::seedGeneration(registry, 0, kMax - 1u);

    auto last = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_TRUE(last.has_value());
    EXPECT_EQ(last.value().slot, 0u);
    EXPECT_EQ(last.value().generation, kMax - 1u);
    ASSERT_TRUE(registry.close(last.value()).has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::generation(registry, 0), kMax);

    // The retired slot is never reserved again.
    auto next = acquireFake(registry, 1, i2cKey(1, 2));
    if (GlobalBusRegistry::kCapacity == 1) {
        ASSERT_FALSE(next.has_value());
        EXPECT_EQ(next.error(), error::error_t::OUT_OF_RESOURCE);
        return;
    }
    ASSERT_TRUE(next.has_value());
    EXPECT_NE(next.value().slot, 0u);
    auto stale = registry.enterAccess(last.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::CLOSED);
    ASSERT_TRUE(registry.close(next.value()).has_value());

    // When every other slot is also retired, acquisition is out of resource.
    for (size_t i = 1; i < GlobalBusRegistry::kCapacity; ++i) {
        GlobalBusRegistryTestAccess::seedGeneration(registry, i, kMax);
    }
    auto none = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_FALSE(none.has_value());
    EXPECT_EQ(none.error(), error::error_t::OUT_OF_RESOURCE);
}

//--------------------------------------------------------------------------
// Review round 1 regressions

TEST(GlobalBusRegistry, CloseUsesTheTokenValueEvenIfTheCallerHandleChanges)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto isolated     = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry    = *isolated;
    FakeI2cBus* first = nullptr;
    auto a            = acquireFake(registry, 1, i2cKey(1, 2), &first);
    auto b            = acquireFake(registry, 1, i2cKey(3, 4));
    ASSERT_TRUE(a.has_value() && b.has_value());

    // The caller's handle variable is rewritten from inside teardown.
    BusHandleToken handle = a.value();
    first->on_close       = [&] { handle = b.value(); };
    ASSERT_TRUE(registry.close(handle).has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, a.value().slot), SlotState::Empty);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, b.value().slot), SlotState::Live);
    auto entered = registry.enterAccess(b.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_TRUE(entered.has_value()) << "err=" << error::toString(entered.error());
    ASSERT_TRUE(registry.leaveAccess(b.value()).has_value());

    // Same with the handle cleared to the invalid value during teardown.
    FakeI2cBus* second = nullptr;
    auto c             = acquireFake(registry, 1, i2cKey(5, 6), &second);
    ASSERT_TRUE(c.has_value());
    handle           = c.value();
    second->on_close = [&] { handle = BusHandleToken{}; };
    ASSERT_TRUE(registry.close(handle).has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, c.value().slot), SlotState::Empty);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, b.value().slot), SlotState::Live);
    ASSERT_TRUE(registry.closeDomain(1).has_value());
}

TEST(BusHandle, ProbeLeavesTheGateWithTheTokenItEntered)
{
    DomainCleanup cleanup{29};
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(29, i2cKey(47, 48), &made);
    ASSERT_TRUE(handle.valid());
    const auto original = handle.token();

    made->on_transfer = [&] { handle = i2c::BusHandle{}; };
    auto probed       = handle.probe(0x40);
    ASSERT_TRUE(probed.has_value()) << "err=" << error::toString(probed.error());
    EXPECT_FALSE(handle.valid());
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(GlobalBusRegistry::instance(), original), 0u);
    made->on_transfer = nullptr;
    ASSERT_TRUE(GlobalBusRegistry::instance().close(original).has_value());
}

TEST(GlobalBusRegistry, FactoryRoleMismatchIsRejected)
{
    auto isolated              = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry             = *isolated;
    const auto key             = i2cKey(1, 2);
    const int destroyed_before = g_destroyed.load();

    auto slave_as_master = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Master, key, [] {
        auto made           = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
        made->reported_role = BusRole::Slave;
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(std::move(made))};
    });
    ASSERT_FALSE(slave_as_master.has_value());
    EXPECT_EQ(slave_as_master.error(), error::error_t::INVALID_ARGUMENT);

    auto master_as_slave = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Slave, key, [] {
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(new FakeI2cBus())};
    });
    ASSERT_FALSE(master_as_slave.has_value());
    EXPECT_EQ(master_as_slave.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(g_destroyed.load(), destroyed_before + 2);
    EXPECT_EQ(registry.occupiedCount(), 0u);

    // A matching role is published.
    auto slave = registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Slave, key, [] {
        auto made           = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
        made->reported_role = BusRole::Slave;
        return result_t<std::unique_ptr<bus::IBus>>{std::unique_ptr<bus::IBus>(std::move(made))};
    });
    ASSERT_TRUE(slave.has_value()) << "err=" << error::toString(slave.error());
    EXPECT_EQ(slave.value().busRole(), BusRole::Slave);
    ASSERT_TRUE(registry.closeDomain(1).has_value());
}

TEST(GlobalBusRegistry, RegistryOwnedBusRefusesDirectCloseAndAlreadyClosedIsFreed)
{
    auto isolated    = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry   = *isolated;
    FakeI2cBus* made = nullptr;
    auto token       = acquireFake(registry, 1, i2cKey(1, 2), &made);
    ASSERT_TRUE(token.has_value());

    auto direct = made->closeDirect();
    ASSERT_FALSE(direct.has_value());
    EXPECT_EQ(direct.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Live);

    // A NoMutation(CLOSED) returned while the bus lifecycle is still Open
    // (e.g. close barrier rejected) must NOT destroy the bus or free the slot.
    const int destroyed_before = g_destroyed.load();
    made->setCloseOutcome(bus::CloseOutcome::noMutation(error::error_t::CLOSED));
    auto blocked_close = registry.close(token.value());
    ASSERT_FALSE(blocked_close.has_value());
    EXPECT_EQ(blocked_close.error(), error::error_t::CLOSED);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Live);
    EXPECT_EQ(g_destroyed.load(), destroyed_before);

    // Once teardown succeeds, the slot is freed and the handle becomes CLOSED.
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.close(token.value()).has_value());
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Empty);
    EXPECT_EQ(g_destroyed.load(), destroyed_before + 1);
    auto entered = registry.enterAccess(token.value(), bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(entered.has_value());
    EXPECT_EQ(entered.error(), error::error_t::CLOSED);
}

TEST(BusHandleAccessor, HandleBindingCountsAsBound)
{
    DomainCleanup cleanup{30};
    auto handle = acquireGlobal(30, i2cKey(49, 50));
    ASSERT_TRUE(handle.valid());

    i2c::MasterAccessor accessor{deviceConfig()};
    EXPECT_FALSE(accessor.isBound());
    ASSERT_TRUE(accessor.bind(handle).has_value());
    EXPECT_TRUE(accessor.isBound());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.isBound());
    EXPECT_EQ(accessor.getBusConfig().getBusKind(), bus_kind_t::I2C);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_TRUE(accessor.isBound());
    ASSERT_TRUE(accessor.unbind().has_value());
    EXPECT_FALSE(accessor.isBound());

    i2c::MasterAccessor constructed{handle, deviceConfig()};
    EXPECT_TRUE(constructed.isBound());
    ASSERT_TRUE(GlobalBusRegistry::instance().close(handle.token()).has_value());
    // Still bound to the (closed) handle; the next Access reports CLOSED.
    EXPECT_TRUE(constructed.isBound());
}

TEST(BusHandleAccessor, FailedUnlockKeepsTheGateEntered)
{
    DomainCleanup cleanup{31};
    auto& registry   = GlobalBusRegistry::instance();
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(31, i2cKey(51, 52), &made);
    ASSERT_TRUE(handle.valid());

    {
        // endAccess: the lock release fails, so the lock may still be held.
        i2c::MasterAccessor accessor{handle, deviceConfig()};
        ASSERT_TRUE(accessor.beginAccess().has_value());
        made->fail_unlock = true;
        EXPECT_FALSE(accessor.endAccess().has_value());
        EXPECT_FALSE(accessor.inAccess());
        EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 1u);
        auto closed = registry.close(handle.token());
        ASSERT_FALSE(closed.has_value());
        EXPECT_EQ(closed.error(), error::error_t::BUSY);
        // Unbinding or rebinding (by handle or by reference) would drop the
        // only record of the kept entry and leave it counted for good.
        FakeI2cBus other;
        EXPECT_EQ(errorOf(accessor.unbind()), error::error_t::INVALID_STATE);
        EXPECT_EQ(errorOf(accessor.bind(handle)), error::error_t::INVALID_STATE);
        EXPECT_EQ(errorOf(accessor.bind(other)), error::error_t::INVALID_STATE);
        EXPECT_TRUE(accessor.isBound());
        EXPECT_EQ(accessor.handle(), handle);
        EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 1u);

        made->fail_unlock = false;
        ASSERT_TRUE(made->releaseLockForTest(accessor).has_value());
        GlobalBusRegistryTestAccess::resetInflight(registry, handle.token());
    }
    // The failed unlock poisoned this bus; replace it for the rollback case.
    ASSERT_TRUE(registry.close(handle.token()).has_value());
    handle = acquireGlobal(31, i2cKey(51, 52), &made);
    ASSERT_TRUE(handle.valid());
    {
        // beginAccess rollback: the backend begin fails and so does the unlock.
        i2c::MasterAccessor accessor{handle, deviceConfig()};
        made->fail_begin  = true;
        made->fail_unlock = true;
        EXPECT_FALSE(accessor.beginAccess().has_value());
        EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 1u);
        auto closed = registry.closeDomain(31);
        ASSERT_FALSE(closed.has_value());
        EXPECT_EQ(closed.error(), error::error_t::BUSY);

        made->fail_unlock = false;
        made->fail_begin  = false;
        ASSERT_TRUE(made->releaseLockForTest(accessor).has_value());
        GlobalBusRegistryTestAccess::resetInflight(registry, handle.token());
    }
    {
        // A begin failure whose unlock succeeds leaves the gate.
        ASSERT_TRUE(registry.close(handle.token()).has_value());
        handle = acquireGlobal(31, i2cKey(51, 52), &made);
        ASSERT_TRUE(handle.valid());
        i2c::MasterAccessor accessor{handle, deviceConfig()};
        made->fail_begin = true;
        EXPECT_FALSE(accessor.beginAccess().has_value());
        EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, handle.token()), 0u);
    }
}

TEST(GlobalBusRegistry, AcquireForAClosingDomainIsBusy)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto isolated    = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry   = *isolated;
    FakeI2cBus* made = nullptr;
    ASSERT_TRUE(acquireFake(registry, 1, i2cKey(1, 2), &made).has_value());

    result_t<BusHandleToken> same_domain  = lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    result_t<BusHandleToken> other_domain = lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    result_t<void> nested_close           = lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    made->on_close                        = [&] {
        same_domain  = acquireFake(registry, 1, i2cKey(3, 4));
        other_domain = acquireFake(registry, 2, i2cKey(3, 4));
        nested_close = registry.closeDomain(1);
    };
    ASSERT_TRUE(registry.closeDomain(1).has_value());
    ASSERT_FALSE(same_domain.has_value());
    EXPECT_EQ(same_domain.error(), error::error_t::BUSY);
    ASSERT_TRUE(other_domain.has_value()) << "err=" << error::toString(other_domain.error());
    ASSERT_FALSE(nested_close.has_value());
    EXPECT_EQ(nested_close.error(), error::error_t::BUSY);

    // The closing period ends with the teardown.
    auto after = acquireFake(registry, 1, i2cKey(3, 4));
    ASSERT_TRUE(after.has_value()) << "err=" << error::toString(after.error());
    ASSERT_TRUE(registry.closeDomain(1).has_value());
    ASSERT_TRUE(registry.closeDomain(2).has_value());
}

TEST(GlobalBusRegistry, TokenChecksRejectReservedFlagsAndKindRoleMismatch)
{
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;
    auto token     = acquireFake(registry, 1, i2cKey(1, 2));
    ASSERT_TRUE(token.has_value());

    auto flagged  = token.value();
    flagged.flags = 1;
    EXPECT_FALSE(flagged.valid());
    EXPECT_FALSE(i2c::BusHandle{flagged}.valid());
    auto entered = registry.enterAccess(flagged, bus_kind_t::I2C, BusRole::Master);
    ASSERT_FALSE(entered.has_value());
    EXPECT_EQ(entered.error(), error::error_t::CLOSED);

    auto other_kind = token.value();
    other_kind.kind = static_cast<uint8_t>(bus_kind_t::SPI);
    auto other_role = token.value();
    other_role.role = static_cast<uint8_t>(BusRole::Slave);

    ASSERT_TRUE(registry.enterAccess(token.value(), bus_kind_t::I2C, BusRole::Master).has_value());
    auto left_kind = registry.leaveAccess(other_kind);
    ASSERT_FALSE(left_kind.has_value());
    EXPECT_EQ(left_kind.error(), error::error_t::INVALID_STATE);
    auto left_role = registry.leaveAccess(other_role);
    ASSERT_FALSE(left_role.has_value());
    EXPECT_EQ(left_role.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(GlobalBusRegistryTestAccess::inflight(registry, token.value()), 1u);
    ASSERT_TRUE(registry.leaveAccess(token.value()).has_value());

    auto retained = registry.retainWireRef(other_role);
    ASSERT_FALSE(retained.has_value());
    EXPECT_EQ(retained.error(), error::error_t::INVALID_ARGUMENT);
    ASSERT_TRUE(registry.retainWireRef(token.value()).has_value());
    auto released = registry.releaseWireRef(other_kind);
    ASSERT_FALSE(released.has_value());
    EXPECT_EQ(released.error(), error::error_t::INVALID_STATE);
    auto still_busy = registry.close(token.value());
    ASSERT_FALSE(still_busy.has_value());
    EXPECT_EQ(still_busy.error(), error::error_t::BUSY);
    ASSERT_TRUE(registry.releaseWireRef(token.value()).has_value());
    ASSERT_TRUE(registry.close(token.value()).has_value());
}

#if defined(__cpp_exceptions)
TEST(GlobalBusRegistry, ExceptionsDoNotStrandSlots)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto isolated  = GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry = *isolated;

    // A throwing factory or role query returns the reservation to Empty.
    EXPECT_THROW((void)registry.acquireOrFind(
                     1, bus_kind_t::I2C, BusRole::Master, i2cKey(1, 2),
                     []() -> result_t<std::unique_ptr<bus::IBus>> { throw std::runtime_error("factory"); }),
                 std::runtime_error);
    EXPECT_EQ(registry.occupiedCount(), 0u);
    EXPECT_THROW((void)registry.acquireOrFind(1, bus_kind_t::I2C, BusRole::Master, i2cKey(1, 2),
                                              [] {
                                                  auto made           = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
                                                  made->throw_on_role = true;
                                                  return result_t<std::unique_ptr<bus::IBus>>{
                                                      std::unique_ptr<bus::IBus>(std::move(made))};
                                              }),
                 std::runtime_error);
    EXPECT_EQ(registry.occupiedCount(), 0u);

    // A throwing teardown leaves the bus quarantined, not lost.
    FakeI2cBus* single = nullptr;
    auto token         = acquireFake(registry, 1, i2cKey(1, 2), &single);
    ASSERT_TRUE(token.has_value());
    single->throw_on_close = true;
    EXPECT_THROW((void)registry.close(token.value()), std::runtime_error);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Quarantined);
    EXPECT_EQ(GlobalBusRegistryTestAccess::uncountedBus(registry, token.value()), single);
    // The close barrier was given back on the unwind, so the same close can
    // be tried again, and finishes once the teardown no longer throws.
    EXPECT_THROW((void)registry.close(token.value()), std::runtime_error);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.value().slot), SlotState::Quarantined);
    single->throw_on_close = false;
    ASSERT_TRUE(registry.close(token.value()).has_value());
    EXPECT_EQ(registry.occupiedCount(1), 0u);

    // closeDomain: the throwing slot is quarantined and the domain reopens.
    FakeI2cBus* thrower = nullptr;
    auto other          = acquireFake(registry, 2, i2cKey(3, 4), &thrower);
    ASSERT_TRUE(other.has_value());
    thrower->throw_on_close = true;
    EXPECT_THROW((void)registry.closeDomain(2), std::runtime_error);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, other.value().slot), SlotState::Quarantined);
    // The domain's closing period ended on the unwind: it accepts new buses.
    auto reopened = acquireFake(registry, 2, i2cKey(5, 6));
    ASSERT_TRUE(reopened.has_value()) << "err=" << error::toString(reopened.error());
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, other.value().slot), SlotState::Quarantined);
    // And the quarantined bus closes on a retry of closeDomain.
    thrower->throw_on_close = false;
    ASSERT_TRUE(registry.closeDomain(2).has_value());
    EXPECT_EQ(registry.occupiedCount(2), 0u);
}
#endif

//--------------------------------------------------------------------------
// SPI / UART / I2S / PDM accessors through handles

namespace i2s  = lhal::v2::i2s;
namespace pdm  = lhal::v2::pdm;
namespace spi  = lhal::v2::spi;
namespace uart = lhal::v2::uart;

class FakeSpiBus : public spi::IBus {
public:
    ~FakeSpiBus() override
    {
        ++g_destroyed;
    }
    result_t<void> releaseLockForTest(bus::IAccessor& owner)
    {
        return spi::IBus::releaseAccessLock(owner);
    }
    bool fail_unlock      = false;
    bool deferred_tx_ok   = false;
    bool throw_on_support = false;
    std::function<void()> on_begin;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++g_close_calls;
        return bus::CloseOutcome::success();
    }
    bool supportsDeferredTx() const override
    {
        if (throw_on_support) throw std::runtime_error("support query");
        return deferred_tx_ok;
    }
    result_t<void> releaseAccessLock(bus::IAccessor& owner) override
    {
        if (fail_unlock) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        return spi::IBus::releaseAccessLock(owner);
    }
    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (on_begin) on_begin();
        return spi::IBus::beginOperationBackend(context);
    }
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

constexpr uint8_t kFakeRxByte = 0xA5;

// UART and I2S share the channel-lock shape; one fake serves both. A read
// fills every requested byte with kFakeRxByte.
template <class Base, class Config, class Channel>
class FakeDuplexBus : public Base {
public:
    ~FakeDuplexBus() override
    {
        ++g_destroyed;
    }
    result_t<void> unlockChannelForTest(bus::IAccessor& owner, Channel ch)
    {
        return Base::unlockChannel(owner, ch);
    }
    bool fail_tx_lock   = false;
    bool fail_rx_unlock = false;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++g_close_calls;
        return bus::CloseOutcome::success();
    }
    result_t<void> lockChannel(bus::IAccessor& owner, Channel ch, uint32_t timeout_ms) override
    {
        if (fail_tx_lock && ch == Channel::Tx) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        return Base::lockChannel(owner, ch, timeout_ms);
    }
    result_t<void> unlockChannel(bus::IAccessor& owner, Channel ch) override
    {
        if (fail_rx_unlock && ch == Channel::Rx) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        return Base::unlockChannel(owner, ch);
    }
    result_t<void> endOperationBackend(bus::OperationContext<Config>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
    result_t<size_t> readBackend(bus::OperationContext<Config>&, data::Sink* dst, size_t len) override
    {
        if (dst == nullptr || len == 0) return size_t{0};
        auto span = dst->reserve(len);
        if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
        for (size_t i = 0; i < span->size; ++i) {
            span->data[i] = kFakeRxByte;
        }
        auto committed = dst->commit(span->size);
        if (!committed.has_value()) return lhal::v2::make_unexpected(committed.error());
        return span->size;
    }
};
using FakeUartBus = FakeDuplexBus<uart::IBus, uart::AccessConfig, uart::Channel>;
using FakeI2sBus  = FakeDuplexBus<i2s::IBus, i2s::AccessConfig, i2s::Channel>;

class FakePdmBus : public pdm::IBus {
public:
    ~FakePdmBus() override
    {
        ++g_destroyed;
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++g_close_calls;
        return bus::CloseOutcome::success();
    }
    result_t<void> endOperationBackend(bus::OperationContext<pdm::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

template <class Handle, class Fake>
Handle acquireKind(uint8_t domain, std::initializer_list<v2::types::gpio_number_t> pins, Fake** made_out = nullptr)
{
    auto token = GlobalBusRegistry::instance().acquireOrFind(domain, Handle::kKind, BusRole::Master,
                                                             bus::ResourceKey::fromPins(Handle::kKind, pins),
                                                             [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                                                                 auto made = std::unique_ptr<Fake>(new Fake());
                                                                 if (made_out != nullptr) *made_out = made.get();
                                                                 return std::unique_ptr<bus::IBus>(std::move(made));
                                                             });
    EXPECT_TRUE(token.has_value()) << "err=" << error::toString(token.error());
    return token.has_value() ? Handle{token.value()} : Handle{};
}

uint32_t inflightOf(const BusHandleToken& token)
{
    return GlobalBusRegistryTestAccess::inflight(GlobalBusRegistry::instance(), token);
}

TEST(BusHandleKinds, KindHandlesAreDistinctTypesAndWrongKindTokensAreRejected)
{
    static_assert(!std::is_convertible<spi::BusHandle, uart::BusHandle>::value, "kind handles must not convert");
    static_assert(!std::is_convertible<uart::BusHandle, i2s::BusHandle>::value, "kind handles must not convert");
    static_assert(!std::is_convertible<i2s::BusHandle, pdm::BusHandle>::value, "kind handles must not convert");
    static_assert(!std::is_constructible<uart::TxAccessor, spi::BusHandle, uart::AccessConfig>::value,
                  "a UART accessor must not accept an SPI handle");
    static_assert(!std::is_constructible<i2s::RxAccessor, uart::BusHandle, i2s::AccessConfig>::value,
                  "an I2S accessor must not accept a UART handle");
    static_assert(!std::is_constructible<pdm::RxAccessor, i2s::BusHandle, pdm::AccessConfig>::value,
                  "a PDM accessor must not accept an I2S handle");
    static_assert(!std::is_constructible<spi::MasterAccessor, i2c::BusHandle, spi::MasterAccessConfig>::value,
                  "an SPI accessor must not accept an I2C handle");
    static_assert(sizeof(spi::BusHandle) == 8u && sizeof(uart::BusHandle) == 8u, "handles stay 8 bytes");

    DomainCleanup cleanup{41};
    auto handle = acquireKind<uart::BusHandle, FakeUartBus>(41, {41, 42});
    ASSERT_TRUE(handle.valid());
    EXPECT_FALSE(i2s::BusHandle{handle.token()}.valid());
    EXPECT_FALSE(spi::BusHandle{handle.token()}.valid());
    auto& registry = GlobalBusRegistry::instance();
    auto wrong     = registry.enterAccess(handle.token(), bus_kind_t::I2S, BusRole::Master);
    ASSERT_FALSE(wrong.has_value());
    EXPECT_EQ(wrong.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(inflightOf(handle.token()), 0u);
}

TEST(BusHandleKinds, SpiMasterAccessorFollowsTheLifetimeGate)
{
    DomainCleanup cleanup{42};
    FakeSpiBus* made = nullptr;
    auto handle      = acquireKind<spi::BusHandle, FakeSpiBus>(42, {1, 2, 3}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();

    spi::MasterAccessor dev{spi::MasterAccessConfig{}};
    EXPECT_FALSE(dev.isBound());
    EXPECT_EQ(errorOf(dev.bind(spi::BusHandle{})), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(dev.isBound());
    ASSERT_TRUE(dev.bind(handle).has_value());
    EXPECT_TRUE(dev.isBound());
    EXPECT_EQ(dev.handle(), handle);
    EXPECT_FALSE(dev.transferBusy());  // no bus outside an Access

    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(dev.bind(handle)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(dev.unbind()), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(GlobalBusRegistry::instance().close(token)), error::error_t::BUSY);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(GlobalBusRegistry::instance(), token.slot), SlotState::Live);
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    const int closes = g_close_calls.load();
    ASSERT_TRUE(GlobalBusRegistry::instance().close(token).has_value());
    EXPECT_EQ(g_close_calls.load(), closes + 1);
    EXPECT_TRUE(dev.isBound());
    EXPECT_EQ(errorOf(dev.beginAccess()), error::error_t::CLOSED);
    const uint8_t byte = 0x11;
    auto written       = dev.write(data::ConstDataSpan{&byte, 1});
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::CLOSED);

    ASSERT_TRUE(dev.unbind().has_value());
    EXPECT_FALSE(dev.isBound());
    (void)made;
}

TEST(BusHandleKinds, SpiAccessorDestroyedInAccessAndFailedUnlockKeepGateRules)
{
    DomainCleanup cleanup{43};
    FakeSpiBus* made = nullptr;
    auto handle      = acquireKind<spi::BusHandle, FakeSpiBus>(43, {4, 5, 6}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    {
        spi::MasterAccessor dev{handle, spi::MasterAccessConfig{}};
        ASSERT_TRUE(dev.beginAccess().has_value());
        EXPECT_EQ(inflightOf(token), 1u);
    }
    EXPECT_EQ(inflightOf(token), 0u);

    spi::MasterAccessor dev{handle, spi::MasterAccessConfig{}};
    ASSERT_TRUE(dev.beginAccess().has_value());
    made->fail_unlock = true;
    EXPECT_FALSE(dev.endAccess().has_value());
    // The lock may still be held, so the gate stays entered and close waits.
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(GlobalBusRegistry::instance().close(token)), error::error_t::BUSY);
    EXPECT_EQ(errorOf(dev.unbind()), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(dev.bind(handle)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(dev.bind(*made)), error::error_t::INVALID_STATE);
    EXPECT_EQ(dev.handle(), handle);
    EXPECT_EQ(inflightOf(token), 1u);
    made->fail_unlock = false;
    (void)made->releaseLockForTest(dev);
    GlobalBusRegistryTestAccess::resetInflight(GlobalBusRegistry::instance(), token);
}

template <class Fake, class Handle, class TxA, class RxA, class Channel, class Config>
void checkDuplexChannelsGateIndependently(uint8_t domain, const Config& cfg)
{
    Fake* made  = nullptr;
    auto handle = acquireKind<Handle, Fake>(domain, {static_cast<v2::types::gpio_number_t>(domain), 7}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    auto& registry   = GlobalBusRegistry::instance();

    TxA tx{handle, cfg};
    RxA rx{handle, cfg};
    EXPECT_TRUE(tx.isBound());
    EXPECT_TRUE(rx.isBound());
    EXPECT_EQ(tx.handle(), handle);
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_TRUE(rx.beginAccess().has_value());
    EXPECT_EQ(inflightOf(token), 2u);
    EXPECT_EQ(errorOf(tx.bind(handle)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    EXPECT_EQ(errorOf(registry.closeDomain(domain)), error::error_t::BUSY);
    ASSERT_TRUE(tx.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    ASSERT_TRUE(rx.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    // A failed channel lock leaves the gate; a failed unlock keeps it entered.
    made->fail_tx_lock = true;
    EXPECT_EQ(errorOf(tx.beginAccess()), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(inflightOf(token), 0u);
    made->fail_tx_lock = false;
    ASSERT_TRUE(rx.beginAccess().has_value());
    made->fail_rx_unlock = true;
    EXPECT_FALSE(rx.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    // The binding is the only record of the kept gate entry: dropping or
    // replacing it is refused, and the entry stays counted.
    EXPECT_EQ(errorOf(rx.unbind()), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(rx.bind(handle)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(rx.bind(*made)), error::error_t::INVALID_STATE);
    EXPECT_TRUE(rx.isBound());
    EXPECT_EQ(rx.handle(), handle);
    EXPECT_EQ(inflightOf(token), 1u);
    // The next Access is refused without entering the gate again.
    EXPECT_EQ(errorOf(rx.beginAccess()), error::error_t::INVALID_STATE);
    EXPECT_EQ(inflightOf(token), 1u);
    made->fail_rx_unlock = false;
    ASSERT_TRUE(made->unlockChannelForTest(rx, Channel::Rx).has_value());
    // Test-only: drop the kept entry so the bus can be closed below. `rx`
    // keeps refusing every use from here on.
    GlobalBusRegistryTestAccess::resetInflight(registry, token);

    RxA rx_after{handle, cfg};
    ASSERT_TRUE(registry.close(token).has_value());
    EXPECT_EQ(errorOf(tx.beginAccess()), error::error_t::CLOSED);
    EXPECT_EQ(errorOf(rx_after.beginAccess()), error::error_t::CLOSED);
    EXPECT_EQ(errorOf(rx.beginAccess()), error::error_t::INVALID_STATE);
    uint8_t byte = 0x22;
    auto written = tx.write(data::ConstDataSpan{&byte, 1});
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::CLOSED);
    auto read = rx_after.read(data::DataSpan{&byte, 1});
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::CLOSED);
    ASSERT_TRUE(tx.unbind().has_value());
    EXPECT_FALSE(tx.isBound());
}

template <class Fake, class Handle, class Combined, class TxA, class Config>
void checkCombinedAccessorBindsBothChannels(uint8_t domain, const Config& cfg)
{
    Fake* made  = nullptr;
    auto handle = acquireKind<Handle, Fake>(domain, {static_cast<v2::types::gpio_number_t>(domain), 8}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    auto& registry   = GlobalBusRegistry::instance();

    Combined dev{cfg};
    EXPECT_EQ(errorOf(dev.bind(Handle{})), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(dev.tx().isBound());
    ASSERT_TRUE(dev.bind(handle).has_value());
    EXPECT_TRUE(dev.tx().isBound());
    EXPECT_TRUE(dev.rx().isBound());
    EXPECT_EQ(dev.handle(), handle);

    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_EQ(inflightOf(token), 2u);
    EXPECT_EQ(errorOf(dev.unbind()), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    // One channel open alone still blocks rebinding and close.
    ASSERT_TRUE(dev.rx().beginAccess().has_value());
    EXPECT_EQ(errorOf(dev.bind(handle)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    ASSERT_TRUE(dev.rx().endAccess().has_value());

    // The self-acquisition check looks through the gate of an idle channel:
    // this task holding TX through another accessor is refused, and the
    // brief look leaves no gate entry behind.
    TxA other{handle, cfg};
    ASSERT_TRUE(other.beginAccess().has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(dev.beginAccess()), error::error_t::INVALID_STATE);
    EXPECT_EQ(inflightOf(token), 1u);
    ASSERT_TRUE(other.endAccess().has_value());

    // A one-direction transfer uses only its own channel's bus.
    uint8_t rx_byte = 0;
    auto received   = dev.transfer(data::ConstDataSpan{nullptr, 0}, data::DataSpan{&rx_byte, 1});
    ASSERT_TRUE(received.has_value()) << error::toString(received.error());
    EXPECT_EQ(received->tx, 0u);
    EXPECT_EQ(received->rx, 1u);
    EXPECT_EQ(rx_byte, kFakeRxByte);
    EXPECT_EQ(inflightOf(token), 0u);

    // getBus() follows the channel in an Access, here RX alone.
    ASSERT_TRUE(dev.rx().beginAccess().has_value());
    EXPECT_TRUE(dev.inAccess());
    EXPECT_EQ(&dev.getBus(), &dev.rx().getBus());
    ASSERT_TRUE(dev.rx().endAccess().has_value());

    // handle() reports a handle only while both channels share it.
    ASSERT_TRUE(dev.rx().unbind().has_value());
    EXPECT_FALSE(dev.handle().valid());
    ASSERT_TRUE(dev.rx().bind(handle).has_value());
    EXPECT_EQ(dev.handle(), handle);
    if (GlobalBusRegistry::kCapacity >= 2) {
        auto other_handle = acquireKind<Handle, Fake>(domain, {static_cast<v2::types::gpio_number_t>(domain), 9});
        ASSERT_TRUE(other_handle.valid());
        ASSERT_TRUE(dev.rx().bind(other_handle).has_value());
        EXPECT_FALSE(dev.handle().valid());
        ASSERT_TRUE(dev.rx().bind(handle).has_value());
        EXPECT_EQ(dev.handle(), handle);
    }

    ASSERT_TRUE(registry.close(token).has_value());
    EXPECT_EQ(errorOf(dev.beginAccess()), error::error_t::CLOSED);
    auto transferred = dev.transfer(data::ConstDataSpan{&rx_byte, 1}, data::DataSpan{&rx_byte, 1});
    ASSERT_FALSE(transferred.has_value());
    EXPECT_EQ(transferred.error(), error::error_t::CLOSED);
    ASSERT_TRUE(dev.unbind().has_value());
    EXPECT_FALSE(dev.tx().isBound());
    EXPECT_FALSE(dev.rx().isBound());
    (void)made;
}

TEST(BusHandleKinds, UartTxAndRxGateIndependently)
{
    DomainCleanup cleanup{44};
    checkDuplexChannelsGateIndependently<FakeUartBus, uart::BusHandle, uart::TxAccessor, uart::RxAccessor,
                                         uart::Channel>(44, uart::AccessConfig{});
}

TEST(BusHandleKinds, UartCombinedAccessorBindsBothChannels)
{
    DomainCleanup cleanup{45};
    checkCombinedAccessorBindsBothChannels<FakeUartBus, uart::BusHandle, uart::Accessor, uart::TxAccessor>(
        45, uart::AccessConfig{});
}

TEST(BusHandleKinds, I2sTxAndRxGateIndependently)
{
    DomainCleanup cleanup{46};
    checkDuplexChannelsGateIndependently<FakeI2sBus, i2s::BusHandle, i2s::TxAccessor, i2s::RxAccessor, i2s::Channel>(
        46, i2s::AccessConfig{});
}

TEST(BusHandleKinds, I2sCombinedAccessorBindsBothChannels)
{
    DomainCleanup cleanup{47};
    checkCombinedAccessorBindsBothChannels<FakeI2sBus, i2s::BusHandle, i2s::Accessor, i2s::TxAccessor>(
        47, i2s::AccessConfig{});
}

TEST(BusHandleKinds, DestroyingChannelAccessorsInAccessReleasesTheGate)
{
    DomainCleanup cleanup{48};
    auto handle = acquireKind<uart::BusHandle, FakeUartBus>(48, {48, 9});
    ASSERT_TRUE(handle.valid());
    {
        uart::Accessor dev{handle, uart::AccessConfig{}};
        ASSERT_TRUE(dev.beginAccess().has_value());
        EXPECT_EQ(inflightOf(handle.token()), 2u);
    }
    EXPECT_EQ(inflightOf(handle.token()), 0u);
    ASSERT_TRUE(GlobalBusRegistry::instance().close(handle.token()).has_value());
}

TEST(BusHandleKinds, ReenteringBeginFromTheBackendIsRefusedWithoutTouchingTheGate)
{
    DomainCleanup cleanup{50};
    FakeSpiBus* made = nullptr;
    auto handle      = acquireKind<spi::BusHandle, FakeSpiBus>(50, {11, 12, 13}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    spi::MasterAccessor dev{handle, spi::MasterAccessConfig{}};

    bool called              = false;
    error::error_t inner     = error::error_t::OK;
    uint32_t inflight_inside = 0;
    made->on_begin           = [&] {
        called          = true;
        inner           = errorOf(dev.beginAccess());
        inflight_inside = inflightOf(token);
    };
    ASSERT_TRUE(dev.beginAccess().has_value());
    made->on_begin = nullptr;
    EXPECT_TRUE(called);
    EXPECT_EQ(inner, error::error_t::INVALID_STATE);
    EXPECT_EQ(inflight_inside, 1u);
    EXPECT_TRUE(dev.inAccess());
    EXPECT_EQ(inflightOf(token), 1u);
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);
    ASSERT_TRUE(GlobalBusRegistry::instance().close(token).has_value());
}

TEST(BusHandleKinds, SpiRecoveryUnlockFailureKeepsTheGateEntered)
{
    DomainCleanup cleanup{51};
    FakeSpiBus* made = nullptr;
    auto handle      = acquireKind<spi::BusHandle, FakeSpiBus>(51, {14, 15, 16}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    spi::MasterAccessor dev{handle, spi::MasterAccessConfig{}};

    made->fail_unlock = true;
    auto recovered    = spi::detail::DeferredTx::recover(dev);
    EXPECT_EQ(recovered.ending(), bus::EndState::Stuck);
    EXPECT_EQ(inflightOf(token), 1u);
    // A stray end after the failed recovery must not leave the gate.
    EXPECT_EQ(errorOf(dev.endAccess()), error::error_t::INVALID_STATE);
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(GlobalBusRegistry::instance().close(token)), error::error_t::BUSY);

    made->fail_unlock = false;
    (void)made->releaseLockForTest(dev);
    GlobalBusRegistryTestAccess::resetInflight(GlobalBusRegistry::instance(), token);
}

TEST(BusHandleKinds, PdmRxAccessorFollowsTheLifetimeGate)
{
    DomainCleanup cleanup{49};
    auto handle = acquireKind<pdm::BusHandle, FakePdmBus>(49, {49, 10});
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    auto& registry   = GlobalBusRegistry::instance();

    pdm::RxAccessor mic{pdm::AccessConfig{}};
    EXPECT_EQ(errorOf(mic.bind(pdm::BusHandle{})), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(mic.isBound());
    ASSERT_TRUE(mic.bind(handle).has_value());
    EXPECT_TRUE(mic.isBound());
    ASSERT_TRUE(mic.beginAccess().has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);
    ASSERT_TRUE(mic.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);
    {
        pdm::RxAccessor scoped{handle, pdm::AccessConfig{}};
        ASSERT_TRUE(scoped.beginAccess().has_value());
    }
    EXPECT_EQ(inflightOf(token), 0u);

    ASSERT_TRUE(registry.close(token).has_value());
    EXPECT_EQ(errorOf(mic.beginAccess()), error::error_t::CLOSED);
    uint8_t sample = 0;
    auto read      = mic.read(data::DataSpan{&sample, 1});
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::CLOSED);
    ASSERT_TRUE(mic.unbind().has_value());
    EXPECT_FALSE(mic.isBound());
}

TEST(GlobalBusRegistry, InstanceIsOneProcessWideObject)
{
    EXPECT_EQ(&GlobalBusRegistry::instance(), &GlobalBusRegistry::instance());
    EXPECT_GE(GlobalBusRegistry::kCapacity, 1u);
    EXPECT_LE(GlobalBusRegistry::kCapacity, 254u);
}

TEST(BusHandleKinds, I2cReenteringBeginFromTheBackendIsRefusedWithoutTouchingTheGate)
{
    DomainCleanup cleanup{52};
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(52, i2cKey(52, 53), &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();
    i2c::MasterAccessor dev{handle, deviceConfig()};

    bool called              = false;
    error::error_t inner     = error::error_t::OK;
    error::error_t rebind    = error::error_t::OK;
    uint32_t inflight_inside = 0;
    made->on_begin           = [&] {
        called          = true;
        inner           = errorOf(dev.beginAccess());
        rebind          = errorOf(dev.bind(handle));
        inflight_inside = inflightOf(token);
    };
    ASSERT_TRUE(dev.beginAccess().has_value());
    made->on_begin = nullptr;
    EXPECT_TRUE(called);
    EXPECT_EQ(inner, error::error_t::INVALID_STATE);
    EXPECT_EQ(rebind, error::error_t::INVALID_STATE);
    EXPECT_EQ(inflight_inside, 1u);
    EXPECT_TRUE(dev.inAccess());
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);
    // A stray end outside the Access neither fails loudly nor leaves the gate twice.
    EXPECT_EQ(errorOf(dev.endAccess()), error::error_t::INVALID_STATE);
    EXPECT_EQ(inflightOf(token), 0u);
    ASSERT_TRUE(GlobalBusRegistry::instance().close(token).has_value());
}

TEST(BusHandleKinds, SpiDeferredTxSupportCheckPassesTheGateOutsideAnAccess)
{
    DomainCleanup cleanup{54};
    FakeSpiBus* made = nullptr;
    auto handle      = acquireKind<spi::BusHandle, FakeSpiBus>(54, {17, 18, 19}, &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();

    spi::MasterAccessor unbound{spi::MasterAccessConfig{}};
    EXPECT_EQ(errorOf(spi::detail::DeferredTx::requireSupport(unbound)), error::error_t::UNSUPPORTED);

    spi::MasterAccessor dev{handle, spi::MasterAccessConfig{}};
    EXPECT_EQ(errorOf(spi::detail::DeferredTx::requireSupport(dev)), error::error_t::UNSUPPORTED);
    EXPECT_EQ(inflightOf(token), 0u);
    made->deferred_tx_ok = true;
    EXPECT_TRUE(spi::detail::DeferredTx::requireSupport(dev).has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    // Inside an Access the check reads the entered bus and keeps the gate as it is.
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_TRUE(spi::detail::DeferredTx::requireSupport(dev).has_value());
    EXPECT_EQ(inflightOf(token), 1u);
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    // A query that throws still leaves the gate and clears the bus it set.
    made->throw_on_support = true;
    EXPECT_THROW((void)spi::detail::DeferredTx::requireSupport(dev), std::runtime_error);
    made->throw_on_support = false;
    EXPECT_EQ(inflightOf(token), 0u);
    ASSERT_TRUE(dev.beginAccess().has_value());
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(inflightOf(token), 0u);

    ASSERT_TRUE(GlobalBusRegistry::instance().close(token).has_value());
    EXPECT_EQ(errorOf(spi::detail::DeferredTx::requireSupport(dev)), error::error_t::CLOSED);
}

//--------------------------------------------------------------------------
// Owner domain ids, domain-checked close, and commit snapshots

TEST(GlobalBusRegistryDomains, AllocatedIdsAreNonZeroDistinctAndReusedAfterRelease)
{
    auto& registry = GlobalBusRegistry::instance();
    auto a         = registry.allocateDomainId();
    auto b         = registry.allocateDomainId();
    ASSERT_TRUE(a.has_value()) << "err=" << error::toString(a.error());
    ASSERT_TRUE(b.has_value()) << "err=" << error::toString(b.error());
    EXPECT_NE(a.value(), 0u);
    EXPECT_NE(b.value(), 0u);
    EXPECT_NE(a.value(), b.value());
    EXPECT_TRUE(registry.domainIdAllocated(a.value()));

    registry.releaseDomainId(a.value());
    EXPECT_FALSE(registry.domainIdAllocated(a.value()));
    auto again = registry.allocateDomainId();
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again.value(), a.value());

    // Releasing 0 or an unallocated id changes nothing.
    registry.releaseDomainId(0);
    registry.releaseDomainId(again.value());
    registry.releaseDomainId(again.value());
    EXPECT_FALSE(registry.domainIdAllocated(again.value()));
    registry.releaseDomainId(b.value());
}

TEST(GlobalBusRegistryDomains, ReleaseWaitsForTheLastBusOfTheDomain)
{
    auto& registry = GlobalBusRegistry::instance();
    auto id        = registry.allocateDomainId();
    ASSERT_TRUE(id.has_value());
    const uint8_t domain = id.value();
    auto handle          = acquireGlobal(domain, i2cKey(60, 61));
    ASSERT_TRUE(handle.valid());

    registry.releaseDomainId(domain);
    // The bus still belongs to the domain: the id is not handed out again.
    EXPECT_TRUE(registry.domainIdAllocated(domain));
    auto other = registry.allocateDomainId();
    ASSERT_TRUE(other.has_value());
    EXPECT_NE(other.value(), domain);

    ASSERT_TRUE(registry.close(handle.token()).has_value());
    EXPECT_FALSE(registry.domainIdAllocated(domain));
    registry.releaseDomainId(other.value());
}

TEST(GlobalBusRegistryDomains, ReleaseCompletesAfterCloseDomainAndSkipsIdsInDirectUse)
{
    auto& registry = GlobalBusRegistry::instance();
    auto id        = registry.allocateDomainId();
    ASSERT_TRUE(id.has_value());
    const uint8_t domain = id.value();
    ASSERT_TRUE(acquireGlobal(domain, i2cKey(62, 63)).valid());
    ASSERT_TRUE(acquireGlobal(domain, i2cKey(64, 65)).valid());
    registry.releaseDomainId(domain);
    EXPECT_TRUE(registry.domainIdAllocated(domain));
    ASSERT_TRUE(registry.closeDomain(domain).has_value());
    EXPECT_FALSE(registry.domainIdAllocated(domain));

    // An id whose slots are in direct use (no allocation) is skipped.
    DomainCleanup cleanup{domain};
    ASSERT_TRUE(acquireGlobal(domain, i2cKey(66, 67)).valid());
    auto next = registry.allocateDomainId();
    ASSERT_TRUE(next.has_value());
    EXPECT_NE(next.value(), domain);
    registry.releaseDomainId(next.value());
}

TEST(GlobalBusRegistryDomains, ExhaustionReturnsOutOfResource)
{
    auto& registry = GlobalBusRegistry::instance();
    std::vector<uint8_t> ids;
    for (;;) {
        auto id = registry.allocateDomainId();
        if (!id.has_value()) {
            EXPECT_EQ(id.error(), error::error_t::OUT_OF_RESOURCE);
            break;
        }
        ids.push_back(id.value());
        ASSERT_LE(ids.size(), 255u);
    }
    EXPECT_FALSE(ids.empty());
    for (auto id : ids) {
        registry.releaseDomainId(id);
    }
    EXPECT_TRUE(registry.allocateDomainId().has_value());
    registry.releaseDomainId(ids.front());
}

TEST(GlobalBusRegistryDomains, CloseInDomainRefusesAnotherDomainsHandle)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{70, 71};
    auto& registry = GlobalBusRegistry::instance();
    auto mine      = acquireGlobal(70, i2cKey(70, 71));
    auto theirs    = acquireGlobal(71, i2cKey(70, 71));
    ASSERT_TRUE(mine.valid());
    ASSERT_TRUE(theirs.valid());

    EXPECT_EQ(errorOf(registry.closeInDomain(70, theirs.token())), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(registry.occupiedCount(71), 1u);
    i2c::MasterAccessor dev{theirs, deviceConfig()};
    EXPECT_TRUE(dev.beginAccess().has_value());
    ASSERT_TRUE(dev.endAccess().has_value());

    ASSERT_TRUE(registry.closeInDomain(70, mine.token()).has_value());
    EXPECT_EQ(errorOf(registry.closeInDomain(70, mine.token())), error::error_t::CLOSED);
    EXPECT_EQ(errorOf(registry.closeInDomain(70, BusHandleToken{})), error::error_t::CLOSED);
    ASSERT_TRUE(registry.closeInDomain(71, theirs.token()).has_value());
}

TEST(GlobalBusRegistryDomains, CloseInDomainRefusesAnotherDomainsQuarantinedBus)
{
    DomainCleanup cleanup{72};
    auto& registry   = GlobalBusRegistry::instance();
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(72, i2cKey(72, 73), &made);
    ASSERT_TRUE(handle.valid());
    made->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    EXPECT_EQ(errorOf(registry.close(handle.token())), error::error_t::IO_ERROR);

    EXPECT_EQ(errorOf(registry.closeInDomain(73, handle.token())), error::error_t::INVALID_ARGUMENT);
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.closeInDomain(72, handle.token()).has_value());
    EXPECT_EQ(registry.occupiedCount(72), 0u);
}

// Holds a teardown open so another caller can act on the slot while it is Closing.
struct TeardownGate {
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool proceed = false;

    void hold(void)
    {
        std::unique_lock<std::mutex> lock{mutex};
        entered = true;
        cv.notify_all();
        cv.wait(lock, [&] { return proceed; });
    }
    bool waitEntered(void)
    {
        std::unique_lock<std::mutex> lock{mutex};
        return cv.wait_for(lock, std::chrono::seconds(5), [&] { return entered; });
    }
    void release(void)
    {
        std::lock_guard<std::mutex> lock{mutex};
        proceed = true;
        cv.notify_all();
    }
};

// The owner's close is in progress and then reports no mutation, which puts
// the slot back to Live under its original generation. Another domain must be
// refused at every point of that sequence, and must not be able to close the
// restored bus with the same token.
TEST(GlobalBusRegistryDomains, CloseInDomainOfAnotherDomainIsRefusedThroughTheOwnersClosingAndRestore)
{
    DomainCleanup cleanup{76};
    auto& registry   = GlobalBusRegistry::instance();
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(76, i2cKey(76, 77), &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();

    TeardownGate gate;
    made->on_close = [&] { gate.hold(); };
    made->setCloseOutcome(bus::CloseOutcome::noMutation(error::error_t::IO_ERROR));
    result_t<void> owner_closed;
    std::thread owner{[&] { owner_closed = registry.closeInDomain(76, token); }};
    ASSERT_TRUE(gate.waitEntered());
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.slot), SlotState::Closing);

    // While the owner is closing: another domain is refused as not its bus;
    // the owner itself (and an unchecked close) sees the close in progress.
    EXPECT_EQ(errorOf(registry.closeInDomain(77, token)), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(registry.closeInDomain(76, token)), error::error_t::BUSY);
    EXPECT_EQ(errorOf(registry.close(token)), error::error_t::BUSY);

    gate.release();
    owner.join();
    EXPECT_EQ(errorOf(owner_closed), error::error_t::IO_ERROR);
    // Restored: the handle names the same live bus again.
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.slot), SlotState::Live);
    EXPECT_EQ(GlobalBusRegistryTestAccess::generation(registry, token.slot), token.generation);

    const int closes = g_close_calls.load();
    EXPECT_EQ(errorOf(registry.closeInDomain(77, token)), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(g_close_calls.load(), closes);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.slot), SlotState::Live);
    i2c::MasterAccessor dev{handle, deviceConfig()};
    ASSERT_TRUE(dev.beginAccess().has_value());
    ASSERT_TRUE(dev.endAccess().has_value());

    made->on_close = {};
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.closeInDomain(76, token).has_value());
    EXPECT_EQ(registry.occupiedCount(76), 0u);
}

// A failed teardown that leaves the slot quarantined is reached through the
// same Closing window: the other domain is refused before, during and after.
TEST(GlobalBusRegistryDomains, CloseInDomainOfAnotherDomainIsRefusedThroughTheOwnersClosingAndQuarantine)
{
    DomainCleanup cleanup{78};
    auto& registry   = GlobalBusRegistry::instance();
    FakeI2cBus* made = nullptr;
    auto handle      = acquireGlobal(78, i2cKey(78, 79), &made);
    ASSERT_TRUE(handle.valid());
    const auto token = handle.token();

    TeardownGate gate;
    made->on_close = [&] { gate.hold(); };
    made->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    result_t<void> owner_closed;
    std::thread owner{[&] { owner_closed = registry.closeInDomain(78, token); }};
    ASSERT_TRUE(gate.waitEntered());
    EXPECT_EQ(errorOf(registry.closeInDomain(79, token)), error::error_t::INVALID_ARGUMENT);
    gate.release();
    owner.join();
    EXPECT_EQ(errorOf(owner_closed), error::error_t::IO_ERROR);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.slot), SlotState::Quarantined);

    const int closes = g_close_calls.load();
    EXPECT_EQ(errorOf(registry.closeInDomain(79, token)), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(g_close_calls.load(), closes);
    EXPECT_EQ(GlobalBusRegistryTestAccess::state(registry, token.slot), SlotState::Quarantined);

    made->on_close = {};
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.closeInDomain(78, token).has_value());
}

// A slot still being constructed has issued no handle, but a token value
// that points at it is still answered by domain first.
TEST(GlobalBusRegistryDomains, CloseInDomainOfAnotherDomainIsRefusedWhileTheBusIsConstructed)
{
    DomainCleanup cleanup{80};
    auto& registry         = GlobalBusRegistry::instance();
    error::error_t foreign = error::error_t::OK;
    error::error_t own     = error::error_t::OK;
    bool found             = false;
    auto acquired          = registry.acquireOrFind(
        80, bus_kind_t::I2C, BusRole::Master, i2cKey(80, 81), [&]() -> result_t<std::unique_ptr<bus::IBus>> {
            for (size_t slot = 0; slot < GlobalBusRegistry::kCapacity; ++slot) {
                if (GlobalBusRegistryTestAccess::state(registry, slot) != SlotState::Constructing) {
                    continue;
                }
                BusHandleToken pointing;
                pointing.slot       = static_cast<uint8_t>(slot);
                pointing.kind       = static_cast<uint8_t>(bus_kind_t::I2C);
                pointing.role       = static_cast<uint8_t>(BusRole::Master);
                pointing.generation = GlobalBusRegistryTestAccess::generation(registry, slot);
                found               = true;
                foreign             = errorOf(registry.closeInDomain(81, pointing));
                own                 = errorOf(registry.closeInDomain(80, pointing));
                break;
            }
            return std::unique_ptr<bus::IBus>(new FakeI2cBus());
        });
    ASSERT_TRUE(acquired.has_value());
    ASSERT_TRUE(found);
    EXPECT_EQ(foreign, error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(own, error::error_t::BUSY);
    EXPECT_NE(lhal_test_support::peekBus(i2c::BusHandle{acquired.value()}), nullptr);
}

TEST(GlobalBusRegistryDomains, CloseDomainBestEffortClosesIdleBusesAndLeavesBusyOnes)
{
    REQUIRE_REGISTRY_SLOTS(3);
    DomainCleanup cleanup{82, 83};
    auto& registry          = GlobalBusRegistry::instance();
    FakeI2cBus* quarantined = nullptr;
    auto idle               = acquireGlobal(82, i2cKey(82, 83));
    auto busy               = acquireGlobal(82, i2cKey(84, 85));
    auto failed             = acquireGlobal(82, i2cKey(86, 87), &quarantined);
    auto elsewhere          = acquireGlobal(83, i2cKey(82, 83));
    ASSERT_TRUE(idle.valid() && busy.valid() && failed.valid() && elsewhere.valid());
    quarantined->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    EXPECT_EQ(errorOf(registry.close(failed.token())), error::error_t::IO_ERROR);
    quarantined->setCloseOutcome(bus::CloseOutcome::success());

    i2c::MasterAccessor dev{busy, deviceConfig()};
    ASSERT_TRUE(dev.beginAccess().has_value());
    // The all-or-nothing form closes nothing while one bus is in an Access.
    EXPECT_EQ(errorOf(registry.closeDomain(82)), error::error_t::BUSY);
    EXPECT_EQ(registry.occupiedCount(82), 3u);

    // Best effort: the idle bus and the quarantined one go, the busy one stays usable.
    EXPECT_EQ(errorOf(registry.closeDomainBestEffort(82)), error::error_t::BUSY);
    EXPECT_EQ(registry.occupiedCount(82), 1u);
    EXPECT_EQ(lhal_test_support::peekBus(idle), nullptr);
    EXPECT_EQ(inflightOf(busy.token()), 1u);
    uint8_t byte = 0;
    EXPECT_TRUE(dev.read(data::DataSpan{&byte, 1}).has_value());
    EXPECT_EQ(registry.occupiedCount(83), 1u);
    ASSERT_TRUE(dev.endAccess().has_value());

    ASSERT_TRUE(registry.closeDomainBestEffort(82).has_value());
    EXPECT_EQ(registry.occupiedCount(82), 0u);
    ASSERT_TRUE(registry.closeDomainBestEffort(82).has_value());
}

TEST(GlobalBusRegistryDomains, LiveSnapshotReportsSlotsItCouldNotPin)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{84};
    auto& registry   = GlobalBusRegistry::instance();
    FakeI2cBus* made = nullptr;
    auto steady      = acquireGlobal(84, i2cKey(88, 89));
    auto other       = acquireGlobal(84, i2cKey(90, 91), &made);
    ASSERT_TRUE(steady.valid() && other.valid());
    {
        GlobalBusRegistry::LiveSnapshot all{registry, 84, bus_kind_t::I2C, BusRole::Master};
        EXPECT_EQ(all.size(), 2u);
        EXPECT_FALSE(all.incomplete());
    }

    // Saturated in-flight count: the bus cannot be pinned.
    GlobalBusRegistryTestAccess::setInflight(registry, other.token(), std::numeric_limits<uint32_t>::max());
    {
        GlobalBusRegistry::LiveSnapshot saturated{registry, 84, bus_kind_t::I2C, BusRole::Master};
        EXPECT_EQ(saturated.size(), 1u);
        EXPECT_TRUE(saturated.incomplete());
    }
    GlobalBusRegistryTestAccess::resetInflight(registry, other.token());

    // Closing, then quarantined.
    TeardownGate gate;
    made->on_close = [&] { gate.hold(); };
    made->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    std::thread closer{[&] { (void)registry.close(other.token()); }};
    ASSERT_TRUE(gate.waitEntered());
    {
        GlobalBusRegistry::LiveSnapshot closing{registry, 84, bus_kind_t::I2C, BusRole::Master};
        EXPECT_EQ(closing.size(), 1u);
        EXPECT_TRUE(closing.incomplete());
        // Another kind or domain is not affected by this domain's I2C slot.
        GlobalBusRegistry::LiveSnapshot spi_view{registry, 84, bus_kind_t::SPI, BusRole::Master};
        EXPECT_FALSE(spi_view.incomplete());
        GlobalBusRegistry::LiveSnapshot elsewhere{registry, 85, bus_kind_t::I2C, BusRole::Master};
        EXPECT_FALSE(elsewhere.incomplete());
    }
    gate.release();
    closer.join();
    {
        GlobalBusRegistry::LiveSnapshot quarantined{registry, 84, bus_kind_t::I2C, BusRole::Master};
        EXPECT_EQ(quarantined.size(), 1u);
        EXPECT_TRUE(quarantined.incomplete());
    }
    made->on_close = {};
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.close(other.token()).has_value());
    GlobalBusRegistry::LiveSnapshot settled{registry, 84, bus_kind_t::I2C, BusRole::Master};
    EXPECT_FALSE(settled.incomplete());
}

// ---- One bus per native resource -------------------------------------------

// The identity table of one domain, as ResourceDomain keeps it: claims on the
// same id share one token for as long as any of them is held.
struct NativeTable {
    std::shared_ptr<bus::NativeClaim::Interner> interner{std::make_shared<bus::NativeClaim::Interner>()};

    bus::NativeClaim claim(uint64_t id) const
    {
        auto made = bus::NativeClaim::make(*interner, interner,
                                           bus::NativeIdentity::single(bus::NativeIdentityKind::ObjectAddress, id));
        if (!made.has_value()) {
            return {};
        }
        return std::move(made.value());
    }
    // Whether anybody besides this probe holds a claim on `id`: the table
    // hands out a new generation only once nobody holds the entry.
    bool held(uint64_t id) const
    {
        auto first            = claim(id);
        const auto generation = first.token().generation;
        first.reset();
        return claim(id).token().generation == generation;
    }
};

bus::BindingDescriptor nativeBinding(bus::NativeToken token, uint32_t pins_fingerprint = 0)
{
    bus::BindingDescriptor binding;
    binding.provider       = 0x7001;
    binding.ownership      = bus::Ownership::Borrowed;
    binding.native_kind    = bus::NativeBindingKind::Native;
    binding.native         = token;
    binding.config_primary = pins_fingerprint;
    return binding;
}

bus::ResourceKey nativeKey(bus_kind_t kind, bus::NativeToken token)
{
    auto key = bus::ResourceKey::makeToken(kind, bus::ResourceTag::Native, token,
                                           static_cast<uint32_t>(bus::NativeIdentityKind::ObjectAddress));
    return key.has_value() ? key.value() : bus::ResourceKey{};
}

result_t<std::unique_ptr<bus::IBus>> makeFakeI2c(FakeI2cBus** made_out, int* makes)
{
    if (makes != nullptr) ++*makes;
    auto made = std::unique_ptr<FakeI2cBus>(new FakeI2cBus());
    if (made_out != nullptr) *made_out = made.get();
    return std::unique_ptr<bus::IBus>(std::move(made));
}

// Acquire the bus of native resource `id` the way a native policy does:
// keyed by `pins` when they are given, by the resource otherwise. The pins
// are part of the binding, as in the providers.
result_t<BusHandleToken> acquireByPolicy(uint8_t domain, const NativeTable& table, uint64_t id,
                                         const bus::ResourceKey& pins = {}, FakeI2cBus** made_out = nullptr,
                                         int* makes = nullptr)
{
    auto claim             = table.claim(id);
    const auto key         = pins.isValid() ? pins : nativeKey(bus_kind_t::I2C, claim.token());
    const auto fingerprint = pins.isValid() ? static_cast<uint32_t>(pins.payload.pins.values[0]) + 1u : 0u;
    return GlobalBusRegistry::instance().acquireOrFind(
        domain, bus_kind_t::I2C, BusRole::Master, key, nativeBinding(claim.token(), fingerprint), claim,
        [](bus::IBus&) -> result_t<void> { return {}; }, [&]() { return makeFakeI2c(made_out, makes); });
}

// Acquire a bus on `pins` that uses native resource `id` without naming it,
// the way a portable provider with a fixed default object does.
result_t<BusHandleToken> acquireImplicit(uint8_t domain, const NativeTable& table, uint64_t id,
                                         const bus::ResourceKey& pins, FakeI2cBus** made_out = nullptr)
{
    auto claim = table.claim(id);
    return GlobalBusRegistry::instance().acquireOrFind(
        domain, bus_kind_t::I2C, BusRole::Master, pins, bus::BindingDescriptor{}, claim,
        [](bus::IBus&) -> result_t<void> { return {}; }, [&]() { return makeFakeI2c(made_out, nullptr); });
}

// The same native resource must not get a second bus under another key:
// neither with other pins nor once keyed by pins and once by the resource.
TEST(GlobalBusRegistryNative, SameNativeUnderAnotherKeyIsRefusedUntilItsBusIsClosed)
{
    REQUIRE_REGISTRY_SLOTS(5);
    DomainCleanup cleanup{88, 89};
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;
    NativeTable other_table;
    int makes    = 0;
    auto by_pins = acquireByPolicy(88, table, 3, i2cKey(88, 89), nullptr, &makes);
    ASSERT_TRUE(by_pins.has_value()) << error::toString(by_pins.error());
    ASSERT_EQ(makes, 1);

    // Other pins, and no pins at all (keyed by the resource).
    EXPECT_EQ(errorOf(acquireByPolicy(88, table, 3, i2cKey(90, 91), nullptr, &makes)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(acquireByPolicy(88, table, 3, {}, nullptr, &makes)), error::error_t::INVALID_STATE);
    EXPECT_EQ(makes, 1);
    EXPECT_EQ(registry.occupiedCount(88), 1u);

    // The same key and binding is still the same bus.
    auto again = acquireByPolicy(88, table, 3, i2cKey(88, 89), nullptr, &makes);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again.value(), by_pins.value());
    EXPECT_EQ(makes, 1);

    // Not the same resource: another native, no native, another domain
    // (identities are interned per domain), another kind.
    auto other_native = acquireByPolicy(88, table, 4, i2cKey(90, 91), nullptr, &makes);
    ASSERT_TRUE(other_native.has_value()) << error::toString(other_native.error());
    auto no_native = acquireFake(registry, 88, i2cKey(92, 93));
    ASSERT_TRUE(no_native.has_value()) << error::toString(no_native.error());
    auto other_domain = acquireByPolicy(89, other_table, 3, {}, nullptr, &makes);
    ASSERT_TRUE(other_domain.has_value()) << error::toString(other_domain.error());
    auto spi_claim  = table.claim(3);
    auto other_kind = registry.acquireOrFind(
        88, bus_kind_t::SPI, BusRole::Master, nativeKey(bus_kind_t::SPI, spi_claim.token()),
        nativeBinding(spi_claim.token()), spi_claim, [](bus::IBus&) -> result_t<void> { return {}; },
        []() -> result_t<std::unique_ptr<bus::IBus>> { return std::unique_ptr<bus::IBus>(new FakeSpiBus()); });
    ASSERT_TRUE(other_kind.has_value()) << error::toString(other_kind.error());

    // Closing the bus frees the resource for the other key.
    ASSERT_TRUE(registry.close(by_pins.value()).has_value());
    auto by_resource = acquireByPolicy(88, table, 3, {}, nullptr, &makes);
    ASSERT_TRUE(by_resource.has_value()) << error::toString(by_resource.error());
    EXPECT_EQ(errorOf(acquireByPolicy(88, table, 3, i2cKey(88, 89), nullptr, &makes)), error::error_t::INVALID_STATE);
}

// A bus that uses a native resource without naming it (a portable provider
// that always begins the framework's default object) and the native-policy
// bus of that resource exclude each other, whichever comes first.
TEST(GlobalBusRegistryNative, ImplicitUseAndTheNativePolicyBusExcludeEachOtherInEitherOrder)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{91};
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;

    auto portable = acquireImplicit(91, table, 7, i2cKey(100, 101));
    ASSERT_TRUE(portable.has_value()) << error::toString(portable.error());
    // The native policy: without pins, with other pins, with the same pins.
    EXPECT_EQ(errorOf(acquireByPolicy(91, table, 7)), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(acquireByPolicy(91, table, 7, i2cKey(102, 103))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(acquireByPolicy(91, table, 7, i2cKey(100, 101))), error::error_t::INVALID_STATE);
    // The default object has one wiring: a second implicit user on other pins.
    EXPECT_EQ(errorOf(acquireImplicit(91, table, 7, i2cKey(102, 103))), error::error_t::INVALID_STATE);
    // The same request again, and a request that names no native resource
    // (a logical acquisition of these pins), still find the bus.
    auto again = acquireImplicit(91, table, 7, i2cKey(100, 101));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), portable.value());
    auto unnamed = acquireFake(registry, 91, i2cKey(100, 101));
    ASSERT_TRUE(unnamed.has_value()) << error::toString(unnamed.error());
    EXPECT_EQ(unnamed.value(), portable.value());
    EXPECT_EQ(registry.occupiedCount(91), 1u);

    ASSERT_TRUE(registry.close(portable.value()).has_value());
    EXPECT_FALSE(table.held(7));

    auto native = acquireByPolicy(91, table, 7);
    ASSERT_TRUE(native.has_value()) << error::toString(native.error());
    EXPECT_EQ(errorOf(acquireImplicit(91, table, 7, i2cKey(100, 101))), error::error_t::INVALID_STATE);
    EXPECT_EQ(registry.occupiedCount(91), 1u);
}

// While the holder is being made, closed, or kept after a failed close, the
// resource may still become free: the second acquisition is told to retry.
TEST(GlobalBusRegistryNative, SameNativeUnderAnotherKeyIsBusyWhileItsBusIsInTransition)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{90};
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;
    error::error_t while_made = error::error_t::OK;
    FakeI2cBus* made          = nullptr;
    auto claim                = table.claim(5);
    auto first                = registry.acquireOrFind(
        90, bus_kind_t::I2C, BusRole::Master, i2cKey(94, 95), nativeBinding(claim.token(), 1), claim,
        [](bus::IBus&) -> result_t<void> { return {}; },
        [&]() -> result_t<std::unique_ptr<bus::IBus>> {
            while_made = errorOf(acquireByPolicy(90, table, 5));
            return makeFakeI2c(&made, nullptr);
        });
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    EXPECT_EQ(while_made, error::error_t::BUSY);
    // The registry took the claim with the reservation.
    EXPECT_FALSE(claim.valid());

    // Closing: held inside the teardown, which then fails and quarantines.
    TeardownGate gate;
    made->on_close = [&] { gate.hold(); };
    made->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    result_t<void> closed;
    std::thread closer{[&] { closed = registry.close(first.value()); }};
    ASSERT_TRUE(gate.waitEntered());
    EXPECT_EQ(errorOf(acquireByPolicy(90, table, 5)), error::error_t::BUSY);
    gate.release();
    closer.join();
    EXPECT_EQ(errorOf(closed), error::error_t::IO_ERROR);
    ASSERT_EQ(GlobalBusRegistryTestAccess::state(registry, first.value().slot), SlotState::Quarantined);
    EXPECT_EQ(errorOf(acquireByPolicy(90, table, 5)), error::error_t::BUSY);
    EXPECT_TRUE(table.held(5));
    EXPECT_EQ(registry.occupiedCount(90), 1u);

    made->on_close = {};
    made->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.close(first.value()).has_value());
    auto second = acquireByPolicy(90, table, 5);
    ASSERT_TRUE(second.has_value()) << error::toString(second.error());
}

// The claim on the native resource belongs to the slot, not to the bus: it
// is still held while the bus tears down and while it is destroyed, and is
// returned only once the slot is empty. A request for the same resource
// under another key that arrives in between therefore still meets the
// Closing slot instead of a resource that looks free.
TEST(GlobalBusRegistryNative, ClaimIsHeldUntilTheSlotIsEmpty)
{
    DomainCleanup cleanup{92};
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;
    FakeI2cBus* made = nullptr;
    auto first       = acquireByPolicy(92, table, 9, i2cKey(104, 105), &made);
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    EXPECT_TRUE(table.held(9));

    bool held_in_teardown          = false;
    bool held_in_destructor        = false;
    error::error_t while_destroyed = error::error_t::OK;
    made->on_close                 = [&] { held_in_teardown = table.held(9); };
    made->on_destroy               = [&] {
        held_in_destructor = table.held(9);
        while_destroyed    = errorOf(acquireByPolicy(92, table, 9));
    };
    ASSERT_TRUE(registry.close(first.value()).has_value());
    EXPECT_TRUE(held_in_teardown);
    EXPECT_TRUE(held_in_destructor);
    EXPECT_EQ(while_destroyed, error::error_t::BUSY);
    EXPECT_FALSE(table.held(9));
    EXPECT_EQ(registry.occupiedCount(92), 0u);

    // A reservation whose factory fails returns the claim it took.
    auto claim  = table.claim(9);
    auto failed = registry.acquireOrFind(
        92, bus_kind_t::I2C, BusRole::Master, i2cKey(104, 105), nativeBinding(claim.token(), 1), claim,
        [](bus::IBus&) -> result_t<void> { return {}; },
        []() -> result_t<std::unique_ptr<bus::IBus>> { return lhal::v2::make_unexpected(error::error_t::IO_ERROR); });
    EXPECT_EQ(errorOf(failed), error::error_t::IO_ERROR);
    EXPECT_FALSE(claim.valid());
    EXPECT_FALSE(table.held(9));
    EXPECT_EQ(registry.occupiedCount(92), 0u);
}

// A binding that names a native resource is only accepted together with the
// claim on that resource; otherwise nothing would keep the identity taken.
TEST(GlobalBusRegistryNative, BindingThatNamesANativeResourceNeedsItsClaim)
{
    DomainCleanup cleanup{95};
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;
    auto claim       = table.claim(11);
    auto other_claim = table.claim(12);
    int makes        = 0;
    const auto make  = [&]() { return makeFakeI2c(nullptr, &makes); };
    const auto any   = [](bus::IBus&) -> result_t<void> { return {}; };

    EXPECT_EQ(errorOf(registry.acquireOrFind(95, bus_kind_t::I2C, BusRole::Master, i2cKey(106, 107),
                                             nativeBinding(claim.token(), 1), any, make)),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(registry.acquireOrFind(95, bus_kind_t::I2C, BusRole::Master, i2cKey(106, 107),
                                             nativeBinding(claim.token(), 1), other_claim, any, make)),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(makes, 0);
    EXPECT_TRUE(other_claim.valid());
    EXPECT_EQ(registry.occupiedCount(95), 0u);
}

// Two slots stand in the way of one request: the answer is chosen from all
// of them, not from whichever slot is examined first. A live bus refuses for
// good (INVALID_STATE); a bus in transition alone means retry (BUSY).
void expectLiveRefusalOutranksTransition(uint8_t domain, bool live_bus_first)
{
    auto& registry = GlobalBusRegistry::instance();
    NativeTable table;
    const auto wiring_a = i2cKey(110, 111);
    const auto wiring_b = i2cKey(112, 113);
    const auto wiring_c = i2cKey(114, 115);
    // Resource 0 on wiring A stays live; resource 1 on wiring B is kept
    // quarantined after a failed close.
    FakeI2cBus* b_bus = nullptr;
    result_t<BusHandleToken> a{BusHandleToken{}};
    result_t<BusHandleToken> b{BusHandleToken{}};
    if (live_bus_first) {
        a = acquireByPolicy(domain, table, 0, wiring_a);
        b = acquireByPolicy(domain, table, 1, wiring_b, &b_bus);
    } else {
        b = acquireByPolicy(domain, table, 1, wiring_b, &b_bus);
        a = acquireByPolicy(domain, table, 0, wiring_a);
    }
    ASSERT_TRUE(a.has_value()) << error::toString(a.error());
    ASSERT_TRUE(b.has_value()) << error::toString(b.error());
    b_bus->setCloseOutcome(bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR));
    ASSERT_FALSE(registry.close(b.value()).has_value());
    ASSERT_EQ(GlobalBusRegistryTestAccess::state(registry, b.value().slot), SlotState::Quarantined);

    // Resource 0 on wiring B: the key is in transition, but resource 0 is live elsewhere.
    EXPECT_EQ(errorOf(acquireByPolicy(domain, table, 0, wiring_b)), error::error_t::INVALID_STATE);
    // Resource 1 on wiring A: the resource is in transition, but the key is live with another binding.
    EXPECT_EQ(errorOf(acquireByPolicy(domain, table, 1, wiring_a)), error::error_t::INVALID_STATE);
    // Only obstacles in transition: the key alone, the resource alone.
    EXPECT_EQ(errorOf(acquireByPolicy(domain, table, 2, wiring_b)), error::error_t::BUSY);
    EXPECT_EQ(errorOf(acquireByPolicy(domain, table, 1, wiring_c)), error::error_t::BUSY);
    EXPECT_EQ(registry.occupiedCount(domain), 2u);

    b_bus->setCloseOutcome(bus::CloseOutcome::success());
    ASSERT_TRUE(registry.close(b.value()).has_value());
    // With the transition settled, resource 0 is still refused; resource 1 is free.
    EXPECT_EQ(errorOf(acquireByPolicy(domain, table, 0, wiring_b)), error::error_t::INVALID_STATE);
    auto moved = acquireByPolicy(domain, table, 1, wiring_c);
    ASSERT_TRUE(moved.has_value()) << error::toString(moved.error());
}

TEST(GlobalBusRegistryNative, ALiveRefusalOutranksABusInTransitionWhateverTheSlotOrder)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{93, 94};
    expectLiveRefusalOutranksTransition(93, true);
    expectLiveRefusalOutranksTransition(94, false);
}

// ---- Registry key of a native-policy bus -----------------------------------

constexpr bus::NativeToken kProbeToken{6, 0, 1};

template <class Traits>
error::error_t nativeKeyError(const typename Traits::IBusConfig& cfg)
{
    auto key = bus::detail::nativePrimaryKey<Traits>(cfg, kProbeToken, bus::NativeIdentityKind::ObjectAddress);
    return key.has_value() ? error::error_t::OK : key.error();
}

template <class Traits>
bus::ResourceKey nativeKeyOf(const typename Traits::IBusConfig& cfg)
{
    auto key = bus::detail::nativePrimaryKey<Traits>(cfg, kProbeToken, bus::NativeIdentityKind::ObjectAddress);
    return key.has_value() ? key.value() : bus::ResourceKey{};
}

TEST(NativePrimaryKey, I2cUsesBothPinsOrTheResource)
{
    i2c::BusConfig cfg;
    EXPECT_EQ(i2c::BusTraits::nativeWiring(cfg), bus::NativeWiring::Omitted);
    EXPECT_EQ(nativeKeyOf<i2c::BusTraits>(cfg), nativeKey(bus_kind_t::I2C, kProbeToken));

    cfg.pin_scl = 22;
    EXPECT_EQ(i2c::BusTraits::nativeWiring(cfg), bus::NativeWiring::Invalid);
    EXPECT_EQ(nativeKeyError<i2c::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);
    cfg.pin_scl = -1;
    cfg.pin_sda = 21;
    EXPECT_EQ(nativeKeyError<i2c::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);

    cfg.pin_scl = 22;
    EXPECT_EQ(i2c::BusTraits::nativeWiring(cfg), bus::NativeWiring::Pins);
    // The key a portable or logical acquisition of these pins uses.
    EXPECT_EQ(nativeKeyOf<i2c::BusTraits>(cfg), i2c::BusTraits::identityFromConfig(cfg));
    EXPECT_EQ(nativeKeyOf<i2c::BusTraits>(cfg),
              i2c::BusTraits::identityFromLogical(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21)));
}

TEST(NativePrimaryKey, SpiIsNamedByItsClockPin)
{
    spi::BusConfig cfg;
    EXPECT_EQ(nativeKeyOf<spi::BusTraits>(cfg), nativeKey(bus_kind_t::SPI, kProbeToken));
    cfg.pin_dc = 27;  // driven by the HAL, not part of the bus wiring
    EXPECT_EQ(nativeKeyOf<spi::BusTraits>(cfg), nativeKey(bus_kind_t::SPI, kProbeToken));

    cfg.pin_mosi = 23;
    EXPECT_EQ(nativeKeyError<spi::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);
    cfg.pin_mosi = -1;
    cfg.pin_miso = 19;
    EXPECT_EQ(nativeKeyError<spi::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);

    cfg.pin_clk = 18;  // write-only wiring is valid
    EXPECT_EQ(nativeKeyOf<spi::BusTraits>(cfg), spi::BusTraits::identityFromConfig(cfg));
    cfg.pin_mosi = 23;
    EXPECT_EQ(nativeKeyOf<spi::BusTraits>(cfg), spi::BusTraits::identityFromConfig(cfg));
}

TEST(NativePrimaryKey, UartIsNamedByTxOrRx)
{
    uart::BusConfig cfg;
    EXPECT_EQ(nativeKeyOf<uart::BusTraits>(cfg), nativeKey(bus_kind_t::UART, kProbeToken));

    cfg.pin_rts = 4;  // flow control without a data line names no wiring
    EXPECT_EQ(nativeKeyError<uart::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);
    cfg.pin_rts = -1;
    cfg.pin_cts = 5;
    EXPECT_EQ(nativeKeyError<uart::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);

    cfg.pin_tx = 17;  // one-way links are valid
    EXPECT_EQ(nativeKeyOf<uart::BusTraits>(cfg), uart::BusTraits::identityFromConfig(cfg));
    cfg.pin_tx = -1;
    cfg.pin_rx = 16;
    EXPECT_EQ(nativeKeyOf<uart::BusTraits>(cfg), uart::BusTraits::identityFromConfig(cfg));
    cfg.pin_tx = 17;
    EXPECT_EQ(nativeKeyOf<uart::BusTraits>(cfg), uart::BusTraits::identityFromConfig(cfg));
}

// Every data line of the bus needs the clock: a line given alone is not a
// wiring, and must not pass as "no wiring" either.
TEST(NativePrimaryKey, SpiDataLineWithoutAClockIsInvalid)
{
    using pin_member_t              = decltype(&spi::BusConfig::pin_mosi);
    const pin_member_t data_lines[] = {&spi::BusConfig::pin_mosi, &spi::BusConfig::pin_miso, &spi::BusConfig::pin_d2,
                                       &spi::BusConfig::pin_d3,   &spi::BusConfig::pin_d4,   &spi::BusConfig::pin_d5,
                                       &spi::BusConfig::pin_d6,   &spi::BusConfig::pin_d7};
    for (const auto line : data_lines) {
        spi::BusConfig cfg;
        cfg.*line = 5;
        EXPECT_EQ(spi::BusTraits::nativeWiring(cfg), bus::NativeWiring::Invalid);
        EXPECT_EQ(nativeKeyError<spi::BusTraits>(cfg), error::error_t::INVALID_ARGUMENT);
        cfg.pin_clk = 18;
        EXPECT_EQ(spi::BusTraits::nativeWiring(cfg), bus::NativeWiring::Pins);
    }
    spi::BusConfig dc_only;
    dc_only.pin_dc = 27;
    EXPECT_EQ(spi::BusTraits::nativeWiring(dc_only), bus::NativeWiring::Omitted);
}

// "Not given" has one spelling, -1. Another negative number would give the
// same wiring a second key (TX 17 with RX -1, and with RX -2) and would reach
// the framework as a pin number.
TEST(NativePrimaryKey, PinBelowMinusOneIsInvalidOnEveryKind)
{
    {
        const auto member = {&i2c::BusConfig::pin_scl, &i2c::BusConfig::pin_sda};
        for (const auto pin : member) {
            i2c::BusConfig omitted;
            omitted.*pin = -2;
            EXPECT_EQ(i2c::BusTraits::nativeWiring(omitted), bus::NativeWiring::Invalid);
            i2c::BusConfig wired = i2c::BusConfig{}.setPinScl(22).setPinSda(21);
            wired.*pin           = -2;
            EXPECT_EQ(nativeKeyError<i2c::BusTraits>(wired), error::error_t::INVALID_ARGUMENT);
        }
    }
    {
        const auto member = {&spi::BusConfig::pin_clk,  &spi::BusConfig::pin_dc, &spi::BusConfig::pin_mosi,
                             &spi::BusConfig::pin_miso, &spi::BusConfig::pin_d2, &spi::BusConfig::pin_d3,
                             &spi::BusConfig::pin_d4,   &spi::BusConfig::pin_d5, &spi::BusConfig::pin_d6,
                             &spi::BusConfig::pin_d7};
        for (const auto pin : member) {
            spi::BusConfig omitted;
            omitted.*pin = -2;
            EXPECT_EQ(spi::BusTraits::nativeWiring(omitted), bus::NativeWiring::Invalid);
            spi::BusConfig wired;
            wired.pin_clk = 18;
            if (pin != &spi::BusConfig::pin_clk) {
                wired.*pin = -2;
                EXPECT_EQ(nativeKeyError<spi::BusTraits>(wired), error::error_t::INVALID_ARGUMENT);
            }
        }
    }
    {
        const auto member = {&uart::BusConfig::pin_tx, &uart::BusConfig::pin_rx, &uart::BusConfig::pin_rts,
                             &uart::BusConfig::pin_cts};
        for (const auto pin : member) {
            uart::BusConfig omitted;
            omitted.*pin = -2;
            EXPECT_EQ(uart::BusTraits::nativeWiring(omitted), bus::NativeWiring::Invalid);
            uart::BusConfig wired;
            wired.pin_tx = 17;
            if (pin != &uart::BusConfig::pin_tx) {
                wired.*pin = -2;
                EXPECT_EQ(nativeKeyError<uart::BusTraits>(wired), error::error_t::INVALID_ARGUMENT);
            }
        }
    }
    // The case that produced two keys for one link.
    uart::BusConfig one_way;
    one_way.pin_tx = 17;
    EXPECT_EQ(nativeKeyOf<uart::BusTraits>(one_way), uart::BusTraits::identityFromConfig(one_way));
    one_way.pin_rx = -2;
    EXPECT_EQ(nativeKeyError<uart::BusTraits>(one_way), error::error_t::INVALID_ARGUMENT);
}

TEST(GlobalBusRegistryDomains, LiveSnapshotPinsMatchingBusesUntilDestroyed)
{
    REQUIRE_REGISTRY_SLOTS(4);
    DomainCleanup cleanup{74, 75};
    auto& registry = GlobalBusRegistry::instance();
    auto first     = acquireGlobal(74, i2cKey(74, 75));
    auto second    = acquireGlobal(74, i2cKey(76, 77));
    auto spi_bus   = acquireKind<spi::BusHandle, FakeSpiBus>(74, {74, 75, 76});
    auto elsewhere = acquireGlobal(75, i2cKey(74, 75));
    ASSERT_TRUE(first.valid() && second.valid() && spi_bus.valid() && elsewhere.valid());

    {
        GlobalBusRegistry::LiveSnapshot snapshot{registry, 74, bus_kind_t::I2C, BusRole::Master};
        ASSERT_EQ(snapshot.size(), 2u);
        for (size_t i = 0; i < snapshot.size(); ++i) {
            EXPECT_NE(snapshot[i].bus, nullptr);
            EXPECT_TRUE(snapshot[i].token == first.token() || snapshot[i].token == second.token());
        }
        EXPECT_EQ(inflightOf(first.token()), 1u);
        EXPECT_EQ(inflightOf(spi_bus.token()), 0u);
        EXPECT_EQ(inflightOf(elsewhere.token()), 0u);
        EXPECT_EQ(errorOf(registry.close(first.token())), error::error_t::BUSY);
        EXPECT_EQ(errorOf(registry.closeDomain(74)), error::error_t::BUSY);
        // Other kinds and domains stay closable.
        ASSERT_TRUE(registry.close(elsewhere.token()).has_value());
    }
    EXPECT_EQ(inflightOf(first.token()), 0u);
    EXPECT_EQ(inflightOf(second.token()), 0u);
    ASSERT_TRUE(registry.closeDomain(74).has_value());

    GlobalBusRegistry::LiveSnapshot empty{registry, 74, bus_kind_t::I2C, BusRole::Master};
    EXPECT_EQ(empty.size(), 0u);
}

//--------------------------------------------------------------------------
// BusView over a real backend: handles, domains, and the dormant accessor
//--------------------------------------------------------------------------

i2c::BusConfig halI2cConfig(v2::types::gpio_number_t scl, v2::types::gpio_number_t sda)
{
    i2c::BusConfig cfg;
    cfg.pin_scl = scl;
    cfg.pin_sda = sda;
    return cfg;
}

TEST(BusViewHandle, AcquireBindCloseLeavesTheDormantAccessorClosed)
{
    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto acquired = hal.I2C.acquire(halI2cConfig(22, 21));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    const i2c::BusHandle handle = acquired.value();
    EXPECT_TRUE(handle.valid());
    // Same wiring in the same Hal names the same bus.
    auto again = hal.I2C.acquire(halI2cConfig(22, 21));
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again.value(), handle);

    i2c::MasterAccessor dev{handle, i2c::MasterAccessConfig{}.setAddress(0x42)};
    EXPECT_TRUE(dev.isBound());
    ASSERT_TRUE(dev.beginAccess(bus::WaitFor::ms(0)).has_value());
    EXPECT_EQ(errorOf(hal.I2C.close(handle)), error::error_t::BUSY);
    ASSERT_TRUE(dev.endAccess().has_value());

    // A bound but dormant accessor does not hold the bus open.
    ASSERT_TRUE(hal.I2C.close(handle).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(handle), nullptr);
    auto reopened = dev.beginAccess(bus::WaitFor::ms(0));
    ASSERT_FALSE(reopened.has_value());
    EXPECT_EQ(reopened.error(), error::error_t::CLOSED);
    EXPECT_EQ(errorOf(hal.I2C.close(handle)), error::error_t::CLOSED);

    // The wiring can be acquired again; the old handle stays closed.
    auto fresh = hal.I2C.acquire(halI2cConfig(22, 21));
    ASSERT_TRUE(fresh.has_value());
    EXPECT_NE(fresh.value(), handle);
    EXPECT_EQ(errorOf(dev.beginAccess(bus::WaitFor::ms(0))), error::error_t::CLOSED);
    ASSERT_TRUE(hal.I2C.close(fresh.value()).has_value());
}

TEST(BusViewHandle, AnotherHalCannotCloseTheBusAndKeepsItsOwnBus)
{
    v2::Hal first;
    v2::Hal second;
    ASSERT_TRUE(first.begin().has_value());
    ASSERT_TRUE(second.begin().has_value());
    ASSERT_NE(first.backend()->ownerDomainId(), second.backend()->ownerDomainId());

    auto mine   = first.I2C.acquire(halI2cConfig(22, 21));
    auto theirs = second.I2C.acquire(halI2cConfig(22, 21));
    ASSERT_TRUE(mine.has_value());
    ASSERT_TRUE(theirs.has_value());
    EXPECT_NE(mine.value(), theirs.value());

    EXPECT_EQ(errorOf(second.I2C.close(mine.value())), error::error_t::INVALID_ARGUMENT);
    EXPECT_NE(lhal_test_support::peekBus(mine.value()), nullptr);
    ASSERT_TRUE(second.I2C.close(theirs.value()).has_value());
    EXPECT_NE(lhal_test_support::peekBus(mine.value()), nullptr);
    ASSERT_TRUE(first.I2C.close(mine.value()).has_value());
}

TEST(BusViewHandle, InvalidAndWrongKindHandlesAreRejectedWithoutTouchingTheRegistry)
{
    v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    EXPECT_EQ(errorOf(hal.I2C.close(i2c::BusHandle{})), error::error_t::INVALID_ARGUMENT);
    i2c::BusView unconnected;
    auto acquired = hal.I2C.acquire(halI2cConfig(22, 21));
    ASSERT_TRUE(acquired.has_value());
    EXPECT_EQ(errorOf(unconnected.close(acquired.value())), error::error_t::NOT_CONNECTED);
    EXPECT_NE(lhal_test_support::peekBus(acquired.value()), nullptr);
    ASSERT_TRUE(hal.I2C.close(acquired.value()).has_value());
}

//--------------------------------------------------------------------------
// AllocationCore commit and registry close stay consistent
//--------------------------------------------------------------------------

struct CommitGate {
    std::mutex mutex;
    std::condition_variable cv;
    bool block   = false;
    bool entered = false;
    bool proceed = false;
};

struct ManagedFakeConfig : public bus::IBusConfig {
    ManagedFakeConfig(void) : bus::IBusConfig{bus_kind_t::I2S}
    {
    }
};

class ManagedHwStub : public bus::IBus {
public:
    explicit ManagedHwStub(int8_t controller) : _controller{controller}
    {
    }
    const bus::IBusConfig& getConfig(void) const override
    {
        return _cfg;
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return v2::types::backend_kind_t::Hardware;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }

private:
    ManagedFakeConfig _cfg;
    int8_t _controller;
};

class ManagedFakeBus : public bus::IBus, public bus::IManagedBus {
public:
    explicit ManagedFakeBus(v2::types::AllocationIntent intent) : _intent{intent}
    {
    }
    const bus::IBusConfig& getConfig(void) const override
    {
        return _cfg;
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return _kind;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }
    v2::types::AllocationIntent intent(void) const override
    {
        return _intent;
    }
    bool managed(void) const override
    {
        return true;
    }
    void retagIntent(const v2::types::AllocationIntent& intent) override
    {
        _intent = intent;
    }
    v2::result_t<void> swapBackend(std::unique_ptr<bus::IBus> backend, bus::Wait) override
    {
        _kind       = backend->backendKind();
        _controller = backend->controllerId();
        return {};
    }
    v2::result_t<void> swapPending(bus::Wait) override
    {
        _kind       = v2::types::backend_kind_t::Software;
        _controller = -1;
        return {};
    }
    bus::CloseOutcome close_outcome = bus::CloseOutcome::success();
    std::function<void()> on_close;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        if (on_close) on_close();
        return close_outcome;
    }

private:
    ManagedFakeConfig _cfg;
    v2::types::AllocationIntent _intent;
    v2::types::backend_kind_t _kind = v2::types::backend_kind_t::Software;
    int8_t _controller              = -1;
};

// One hardware controller; commitHardware can be held open to race a close.
class GatedAllocationKind : public bus::IAllocationKind {
public:
    explicit GatedAllocationKind(CommitGate& gate) : _gate{gate}
    {
    }
    bus_kind_t kind(void) const override
    {
        return bus_kind_t::I2S;
    }
    uint8_t controllerCapacity(void) const override
    {
        return 1;
    }
    bool hasHardware(void) const override
    {
        return true;
    }
    bus::IManagedBus& toManaged(bus::IBus& b) const override
    {
        return static_cast<ManagedFakeBus&>(b);
    }
    v2::result_t<void> commitPlaceholder(bus::IManagedBus& mb, const v2::types::AllocationIntent&,
                                         uint32_t) const override
    {
        return mb.swapPending(bus::WaitForever{});
    }
    v2::result_t<void> commitHardware(bus::IManagedBus& mb, const v2::types::AllocationIntent&, int8_t controller,
                                      uint32_t) const override
    {
        {
            std::unique_lock<std::mutex> lock{_gate.mutex};
            if (_gate.block) {
                _gate.entered = true;
                _gate.cv.notify_all();
                _gate.cv.wait(lock, [&] { return _gate.proceed; });
            }
        }
        return mb.swapBackend(std::unique_ptr<bus::IBus>{new ManagedHwStub(controller)}, bus::WaitForever{});
    }
    bool uniformControllers(void) const override
    {
        return true;
    }
    v2::types::backend_caps_t controllerCaps(int8_t) const override
    {
        return v2::types::backend_caps::HARDWARE;
    }

private:
    CommitGate& _gate;
};

v2::types::AllocationIntent requireHardwareIntent(void)
{
    v2::types::AllocationIntent intent;
    intent.require = v2::types::backend_caps::HARDWARE;
    return intent;
}

BusHandleToken internManaged(uint8_t domain, v2::types::gpio_number_t pin)
{
    auto key = bus::ResourceKey::fromPins(bus_kind_t::I2S, {pin, static_cast<v2::types::gpio_number_t>(pin + 1)});
    auto r   = GlobalBusRegistry::instance().acquireOrFind(
        domain, bus_kind_t::I2S, BusRole::Master, key, []() -> v2::result_t<std::unique_ptr<bus::IBus>> {
            return std::unique_ptr<bus::IBus>{new ManagedFakeBus(requireHardwareIntent())};
        });
    EXPECT_TRUE(r.has_value());
    return r.has_value() ? r.value() : BusHandleToken{};
}

v2::types::backend_kind_t backendKindOf(BusHandleToken token)
{
    auto& registry = GlobalBusRegistry::instance();
    auto entered   = registry.enterAccess(token, bus_kind_t::I2S, BusRole::Master);
    if (!entered.has_value()) {
        return v2::types::backend_kind_t::Software;
    }
    const auto kind = entered.value()->backendKind();
    (void)registry.leaveAccess(token);
    return kind;
}

TEST(AllocationCoreRegistry, CloseDuringCommitIsBusyAndAClosedBusFreesItsController)
{
    auto& registry = GlobalBusRegistry::instance();
    auto domain    = registry.allocateDomainId();
    ASSERT_TRUE(domain.has_value());
    const uint8_t id = domain.value();
    CommitGate gate;
    GatedAllocationKind kind{gate};
    bus::AllocationCore core{registry, id, kind};

    const auto first = internManaged(id, 40);
    ASSERT_TRUE(first.valid());

    gate.block = true;
    v2::result_t<void> committed;
    std::thread committer{[&] { committed = core.commitBuses(bus::WaitForever{}); }};
    {
        std::unique_lock<std::mutex> lock{gate.mutex};
        ASSERT_TRUE(gate.cv.wait_for(lock, std::chrono::seconds(5), [&] { return gate.entered; }));
    }
    // The commit pinned the bus it is placing: neither close nor closeDomain
    // may tear it down under the commit.
    EXPECT_EQ(errorOf(registry.close(first)), error::error_t::BUSY);
    EXPECT_EQ(errorOf(registry.closeDomain(id)), error::error_t::BUSY);
    {
        std::lock_guard<std::mutex> lock{gate.mutex};
        gate.proceed = true;
        gate.block   = false;
        gate.cv.notify_all();
    }
    committer.join();
    ASSERT_TRUE(committed.has_value()) << error::toString(committed.error());
    EXPECT_EQ(backendKindOf(first), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(core.hardwareInUse(), 1u);

    // After the close, the next commit no longer sees the bus: its controller
    // goes to the next bus that requires hardware.
    ASSERT_TRUE(registry.close(first).has_value());
    const auto second = internManaged(id, 50);
    ASSERT_TRUE(second.valid());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    EXPECT_EQ(backendKindOf(second), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(core.hardwareInUse(), 1u);

    ASSERT_TRUE(registry.closeDomain(id).has_value());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    EXPECT_EQ(core.hardwareInUse(), 0u);
    registry.releaseDomainId(id);
    EXPECT_FALSE(registry.domainIdAllocated(id));
}

ManagedFakeBus& managedBusOf(BusHandleToken token)
{
    return static_cast<ManagedFakeBus&>(
        *GlobalBusRegistryTestAccess::uncountedBus(GlobalBusRegistry::instance(), token));
}

// A bus that is being closed still holds its controller. A commit that ran
// now would rebuild the pool without it and give the controller to another
// bus; if the close then reports no mutation, two buses would own it.
TEST(AllocationCoreRegistry, CommitIsBusyWhileABusIsClosingAndTheRestoredBusKeepsItsController)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto& registry = GlobalBusRegistry::instance();
    auto domain    = registry.allocateDomainId();
    ASSERT_TRUE(domain.has_value());
    const uint8_t id = domain.value();
    CommitGate commit_gate;
    GatedAllocationKind kind{commit_gate};
    bus::AllocationCore core{registry, id, kind};

    const auto first = internManaged(id, 40);
    ASSERT_TRUE(first.valid());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    ASSERT_EQ(backendKindOf(first), v2::types::backend_kind_t::Hardware);
    ASSERT_EQ(core.hardwareInUse(), 1u);

    TeardownGate gate;
    managedBusOf(first).on_close      = [&] { gate.hold(); };
    managedBusOf(first).close_outcome = bus::CloseOutcome::noMutation(error::error_t::IO_ERROR);
    result_t<void> closed;
    std::thread closer{[&] { closed = registry.close(first); }};
    ASSERT_TRUE(gate.waitEntered());

    const auto second = internManaged(id, 50);
    ASSERT_TRUE(second.valid());
    EXPECT_EQ(errorOf(core.commitBuses(bus::WaitForever{})), error::error_t::BUSY);
    EXPECT_EQ(core.hardwareInUse(), 1u);
    EXPECT_EQ(backendKindOf(second), v2::types::backend_kind_t::Software);

    gate.release();
    closer.join();
    EXPECT_EQ(errorOf(closed), error::error_t::IO_ERROR);
    // The close changed nothing: the first bus is live again on its controller,
    // and the only controller is still not available to the second bus.
    EXPECT_EQ(backendKindOf(first), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(errorOf(core.commitBuses(bus::WaitForever{})), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(backendKindOf(first), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(backendKindOf(second), v2::types::backend_kind_t::Software);
    EXPECT_EQ(core.hardwareInUse(), 1u);

    managedBusOf(first).on_close      = {};
    managedBusOf(first).close_outcome = bus::CloseOutcome::success();
    ASSERT_TRUE(registry.closeDomain(id).has_value());
    registry.releaseDomainId(id);
}

// A quarantined bus (its close failed part way) may still hold its controller
// for as long as it stays in the registry.
TEST(AllocationCoreRegistry, CommitIsBusyWhileABusStaysQuarantinedAndProceedsOnceItIsClosed)
{
    REQUIRE_REGISTRY_SLOTS(2);
    auto& registry = GlobalBusRegistry::instance();
    auto domain    = registry.allocateDomainId();
    ASSERT_TRUE(domain.has_value());
    const uint8_t id = domain.value();
    CommitGate commit_gate;
    GatedAllocationKind kind{commit_gate};
    bus::AllocationCore core{registry, id, kind};

    const auto first = internManaged(id, 40);
    ASSERT_TRUE(first.valid());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    ASSERT_EQ(core.hardwareInUse(), 1u);
    ManagedFakeBus& stuck = managedBusOf(first);
    stuck.close_outcome   = bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
    EXPECT_EQ(errorOf(registry.close(first)), error::error_t::IO_ERROR);
    ASSERT_EQ(GlobalBusRegistryTestAccess::state(registry, first.slot), SlotState::Quarantined);

    const auto second = internManaged(id, 50);
    ASSERT_TRUE(second.valid());
    EXPECT_EQ(errorOf(core.commitBuses(bus::WaitForever{})), error::error_t::BUSY);
    EXPECT_EQ(core.hardwareInUse(), 1u);
    EXPECT_EQ(backendKindOf(second), v2::types::backend_kind_t::Software);

    // Retrying the close settles it; the controller then goes to the next bus.
    stuck.close_outcome = bus::CloseOutcome::success();
    ASSERT_TRUE(registry.close(first).has_value());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    EXPECT_EQ(backendKindOf(second), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(core.hardwareInUse(), 1u);

    ASSERT_TRUE(registry.closeDomain(id).has_value());
    registry.releaseDomainId(id);
}

TEST(AllocationCoreRegistry, CommitIgnoresOtherDomainsAndKinds)
{
    auto& registry = GlobalBusRegistry::instance();
    auto mine      = registry.allocateDomainId();
    auto other     = registry.allocateDomainId();
    ASSERT_TRUE(mine.has_value());
    ASSERT_TRUE(other.has_value());
    CommitGate gate;
    GatedAllocationKind kind{gate};
    bus::AllocationCore core{registry, mine.value(), kind};

    const auto foreign = internManaged(other.value(), 60);
    const auto own     = internManaged(mine.value(), 60);
    ASSERT_TRUE(foreign.valid());
    ASSERT_TRUE(own.valid());
    ASSERT_TRUE(core.commitBuses(bus::WaitForever{}).has_value());
    EXPECT_EQ(backendKindOf(own), v2::types::backend_kind_t::Hardware);
    EXPECT_EQ(backendKindOf(foreign), v2::types::backend_kind_t::Software);
    EXPECT_EQ(core.hardwareInUse(), 1u);

    ASSERT_TRUE(registry.closeDomain(mine.value()).has_value());
    ASSERT_TRUE(registry.closeDomain(other.value()).has_value());
    registry.releaseDomainId(mine.value());
    registry.releaseDomainId(other.value());
}

//--------------------------------------------------------------------------
// A backend without an owner domain id must not act on domain 0
//--------------------------------------------------------------------------

TEST(BusViewHandle, BackendWithoutADomainIdNeverTouchesDirectUsersBuses)
{
    DomainCleanup cleanup{0};
    auto& registry = GlobalBusRegistry::instance();
    // A bus that a direct registry user filed under id 0.
    auto direct = acquireGlobal(0, i2cKey(92, 93));
    ASSERT_TRUE(direct.valid());

    std::vector<uint8_t> ids;
    for (;;) {
        auto id = registry.allocateDomainId();
        if (!id.has_value()) break;
        ids.push_back(id.value());
        ASSERT_LE(ids.size(), 255u);
    }
    {
        v2::Hal starved;
        ASSERT_TRUE(starved.begin().has_value());
        ASSERT_EQ(starved.backend()->ownerDomainId(), 0u);

        const int closes = g_close_calls.load();
        EXPECT_EQ(errorOf(starved.I2C.close(direct)), error::error_t::OUT_OF_RESOURCE);
        EXPECT_EQ(g_close_calls.load(), closes);
        EXPECT_NE(lhal_test_support::peekBus(direct), nullptr);
        auto acquired = starved.I2C.acquire(halI2cConfig(22, 21));
        ASSERT_FALSE(acquired.has_value());
        EXPECT_EQ(acquired.error(), error::error_t::OUT_OF_RESOURCE);
        // The direct user's bus is not one of this backend's managed buses:
        // a commit must not walk domain 0.
        auto committed = starved.I2C.commitBuses(bus::WaitForever{});
        if (!committed.has_value()) {
            EXPECT_EQ(committed.error(), error::error_t::OUT_OF_RESOURCE);
        }
        EXPECT_EQ(inflightOf(direct.token()), 0u);
        EXPECT_NE(lhal_test_support::peekBus(direct), nullptr);
    }
    for (auto id : ids) {
        registry.releaseDomainId(id);
    }
    ASSERT_TRUE(registry.close(direct.token()).has_value());
}

//--------------------------------------------------------------------------
// BytecodeRunner bindings of handle-bound accessors
//--------------------------------------------------------------------------

TEST(BytecodeRunnerHandleBinding, RegisteredHandleBoundAccessorsKeepTheirBusOpenUntilUnregistered)
{
    REQUIRE_REGISTRY_SLOTS(2);
    DomainCleanup cleanup{86};
    auto& registry       = GlobalBusRegistry::instance();
    FakeSpiBus* spi_made = nullptr;
    auto i2c_handle      = acquireGlobal(86, i2cKey(94, 95));
    auto spi_handle      = acquireKind<spi::BusHandle, FakeSpiBus>(86, {96, 97, 98}, &spi_made);
    ASSERT_TRUE(i2c_handle.valid() && spi_handle.valid());

    i2c::MasterAccessor i2c_dev{i2c_handle, deviceConfig()};
    spi::MasterAccessor spi_dev{spi_handle, spi::MasterAccessConfig{}};
    v2::bytecode::BytecodeRunner runner;
    // Registration happens outside any Access.
    ASSERT_TRUE(runner.registerI2C(0, i2c_dev).has_value());
    ASSERT_TRUE(runner.registerSPI(0, spi_dev).has_value());
    EXPECT_EQ(inflightOf(i2c_handle.token()), 0u);
    EXPECT_EQ(inflightOf(spi_handle.token()), 0u);

    // Queries made outside an Access read the bus the binding keeps open.
    EXPECT_TRUE(v2::remote::detail::RunnerAccess::busCapabilities(runner, bus_kind_t::I2C, 0).has_value());
    EXPECT_TRUE(v2::remote::detail::RunnerAccess::busCapabilities(runner, bus_kind_t::SPI, 0).has_value());
    EXPECT_EQ(errorOf(spi::detail::DeferredTx::requireSupport(spi_dev)), error::error_t::UNSUPPORTED);
    spi_made->deferred_tx_ok = true;
    EXPECT_TRUE(spi::detail::DeferredTx::requireSupport(spi_dev).has_value());

    // The binding counts as a reference: the buses cannot be closed under it.
    EXPECT_EQ(errorOf(registry.close(i2c_handle.token())), error::error_t::BUSY);
    EXPECT_EQ(errorOf(registry.close(spi_handle.token())), error::error_t::BUSY);
    EXPECT_EQ(errorOf(registry.closeDomain(86)), error::error_t::BUSY);
    EXPECT_TRUE(v2::remote::detail::RunnerAccess::busCapabilities(runner, bus_kind_t::SPI, 0).has_value());
    // An Access through the registered accessor still works.
    ASSERT_TRUE(i2c_dev.beginAccess().has_value());
    ASSERT_TRUE(i2c_dev.endAccess().has_value());

    runner.unregisterSPI(0);
    EXPECT_FALSE(v2::remote::detail::RunnerAccess::hasBinding(runner, bus_kind_t::SPI, 0));
    ASSERT_TRUE(registry.close(spi_handle.token()).has_value());
    EXPECT_EQ(errorOf(registry.close(i2c_handle.token())), error::error_t::BUSY);
    runner.unregisterI2C(0);
    ASSERT_TRUE(registry.close(i2c_handle.token()).has_value());

    // A handle that no longer names a bus cannot be registered.
    EXPECT_EQ(errorOf(runner.registerI2C(0, i2c_dev)), error::error_t::CLOSED);
    EXPECT_EQ(errorOf(runner.registerSPI(0, spi_dev)), error::error_t::CLOSED);
    EXPECT_FALSE(v2::remote::detail::RunnerAccess::hasBinding(runner, bus_kind_t::I2C, 0));
    EXPECT_EQ(errorOf(spi::detail::DeferredTx::requireSupport(spi_dev)), error::error_t::CLOSED);
}

TEST(BytecodeRunnerHandleBinding, RefusedRegistrationAndRunnerDestructionReleaseTheBus)
{
    DomainCleanup cleanup{87};
    auto& registry = GlobalBusRegistry::instance();
    auto handle    = acquireGlobal(87, i2cKey(99, 100));
    ASSERT_TRUE(handle.valid());
    i2c::MasterAccessor first{handle, deviceConfig()};
    i2c::MasterAccessor second{handle, deviceConfig(0x41)};
    {
        v2::bytecode::BytecodeRunner runner;
        ASSERT_TRUE(runner.registerI2C(0, first).has_value());
        // Refused registrations (id in use, id out of range) leave no reference behind.
        EXPECT_EQ(errorOf(runner.registerI2C(0, second)), error::error_t::INVALID_STATE);
        EXPECT_EQ(errorOf(runner.registerI2C(static_cast<uint8_t>(v2::bytecode::kMaxBusBindings), second)),
                  error::error_t::INVALID_ARGUMENT);
        runner.unregisterI2C(0);
        ASSERT_TRUE(registry.close(handle.token()).has_value());
    }

    handle = acquireGlobal(87, i2cKey(99, 100));
    ASSERT_TRUE(handle.valid());
    ASSERT_TRUE(first.bind(handle).has_value());
    {
        v2::bytecode::BytecodeRunner runner;
        ASSERT_TRUE(runner.registerI2C(1, first).has_value());
        EXPECT_EQ(errorOf(registry.close(handle.token())), error::error_t::BUSY);
    }
    // The runner is gone without an explicit unregister.
    ASSERT_TRUE(registry.close(handle.token()).has_value());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
