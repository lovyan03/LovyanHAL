// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include "lhal/v2/variants/frameworks/freertos/hal/runtime/mutex.hpp"
#include "lhal/v2/variants/frameworks/freertos/hal/runtime/event.hpp"

TEST(FreeRtosMutexBoundary, FiniteMaximumNeverBecomesInfinite)
{
    namespace runtime = lhal::v2::variants::frameworks::freertos::hal::runtime;
    using E           = lhal::v2::error::error_t;
    static_assert(configTICK_RATE_HZ == 1000);
    runtime::Mutex mutex;
    m5hal_fake_last_semaphore_take_ticks = 77;
    // 0xFFFFFFFE ms is finite; the extra phase tick would produce portMAX_DELAY.
    auto rejected = mutex.lock(0xFFFFFFFEu);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), E::UNSUPPORTED);
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 77u);

    auto finite = mutex.lock(0xFFFFFFFDu);
    ASSERT_TRUE(finite.has_value()) << lhal::v2::error::toString(finite.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0xFFFFFFFEu);
    ASSERT_TRUE(mutex.unlock().has_value());

    auto zero = mutex.lock(0);
    ASSERT_TRUE(zero.has_value()) << lhal::v2::error::toString(zero.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0u);
    ASSERT_TRUE(mutex.unlock().has_value());
    auto infinite = mutex.lock(0xFFFFFFFFu);
    ASSERT_TRUE(infinite.has_value()) << lhal::v2::error::toString(infinite.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, portMAX_DELAY);
    ASSERT_TRUE(mutex.unlock().has_value());
}

TEST(FreeRtosEventBoundary, FiniteMaximumNeverBecomesInfinite)
{
    namespace runtime = lhal::v2::variants::frameworks::freertos::hal::runtime;
    using E           = lhal::v2::error::error_t;
    runtime::Event event;
    m5hal_fake_last_semaphore_take_ticks = 77;
    auto rejected                        = event.wait(0xFFFFFFFEu);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), E::UNSUPPORTED);
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 77u);
    event.notify();
    auto finite = event.wait(0xFFFFFFFDu);
    ASSERT_TRUE(finite.has_value()) << lhal::v2::error::toString(finite.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0xFFFFFFFEu);
    event.notify();
    auto zero = event.wait(0);
    ASSERT_TRUE(zero.has_value()) << lhal::v2::error::toString(zero.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0u);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
