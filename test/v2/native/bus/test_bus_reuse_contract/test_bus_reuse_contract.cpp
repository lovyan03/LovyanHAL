// SPDX-License-Identifier: MIT
// Native gtest for the direct-bus same-object reuse contract:
// access-broken poisoning x close() x re-init on one IBus instance.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>

namespace {

namespace bus   = lhal::v2::bus;
namespace error = lhal::v2::error;
namespace i2c   = lhal::v2::i2c;
using lhal::v2::result_t;

// Direct (non-registry) bus with a working access lifecycle and the same
// init gate concrete backends use (initializationAllowed +
// markInitializationSucceeded). `poisonAccess` enters the access-broken
// state through the protected seam production code sets on a failed mutex
// unlock; the entry conditions themselves live in the backend suites.
class ReusableFakeI2cBus : public i2c::IBus {
public:
    result_t<void> init(void)
    {
        if (!initializationAllowed(false)) {
            return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
        }
        return markInitializationSucceeded(false);
    }

    result_t<void> close(void)
    {
        return bus::IBus::close();
    }

    void poisonAccess(void)
    {
        markAccessBroken();
    }

    bool accessPoisoned(void) const
    {
        return accessBroken();
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++close_calls;
        return bus::CloseOutcome::success();
    }

    result_t<void> beginOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return {};
    }

    result_t<void> endOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<void> { return {}; }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

public:
    int close_calls = 0;
};

TEST(BusReuseContract, AccessBrokenRefusesNewAccessOnTheOpenBus)
{
    ReusableFakeI2cBus fake;
    i2c::MasterAccessor accessor{fake, i2c::MasterAccessConfig{}};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());

    fake.poisonAccess();
    auto refused = accessor.beginAccess();
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::INVALID_STATE);
}

TEST(BusReuseContract, AccessBrokenDoesNotBlockCloseWhileTheLockIsHealthy)
{
    ReusableFakeI2cBus fake;
    fake.poisonAccess();

    EXPECT_TRUE(fake.close().has_value());
    EXPECT_EQ(fake.close_calls, 1);
}

TEST(BusReuseContract, SuccessfulCloseAndReinitClearsAccessBroken)
{
    ReusableFakeI2cBus fake;
    i2c::MasterAccessor accessor{fake, i2c::MasterAccessConfig{}};

    fake.poisonAccess();
    // Reaching Closed proves the close barrier locked and unlocked every
    // covered mutex (an unlock failure quarantines instead), so the poison's
    // premise -- unknown lock state -- has been disproven by the time the
    // Closed -> Open re-init transition succeeds.
    ASSERT_TRUE(fake.close().has_value());
    ASSERT_TRUE(fake.init().has_value());

    EXPECT_FALSE(fake.accessPoisoned());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(BusReuseContract, ReinitWithoutCloseKeepsAccessBroken)
{
    ReusableFakeI2cBus fake;
    i2c::MasterAccessor accessor{fake, i2c::MasterAccessConfig{}};

    fake.poisonAccess();
    // Re-init while Open never runs the close barrier, so nothing has
    // re-proven the lock state; the poison must survive.
    ASSERT_TRUE(fake.init().has_value());

    EXPECT_TRUE(fake.accessPoisoned());
    auto refused = accessor.beginAccess();
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::INVALID_STATE);
}

TEST(BusReuseContract, ClosedBusStaysClosedUntilReinit)
{
    ReusableFakeI2cBus fake;
    i2c::MasterAccessor accessor{fake, i2c::MasterAccessConfig{}};

    ASSERT_TRUE(fake.close().has_value());
    auto refused = accessor.beginAccess();
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::CLOSED);

    ASSERT_TRUE(fake.init().has_value());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.endAccess().has_value());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
