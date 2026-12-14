// SPDX-License-Identifier: MIT
// This suite is its own executable; exercise a faster real FreeRTOS tick rate.
#undef LHAL_TEST_FREERTOS_TICK_RATE_HZ
#define LHAL_TEST_FREERTOS_TICK_RATE_HZ 2000
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2s/sdk_io.hpp"
TEST(FreeRtosTimeoutBoundary, FiniteOverflowIsRejectedAtTwoKilohertz)
{
    using namespace lhal::v2;
    static_assert(configTICK_RATE_HZ == 2000);
    auto finite = detail::timeoutMsToTicks(2147483646u);
    ASSERT_TRUE(finite.has_value());
    EXPECT_EQ(*finite, portMAX_DELAY - 2u);
    auto rejected = detail::timeoutMsToTicks(2147483647u);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(*detail::timeoutMsToTicks(1), 3u);
    EXPECT_EQ(*detail::timeoutMsToTicks(0), 0u);
    EXPECT_EQ(*detail::timeoutMsToTicks(UINT32_MAX), portMAX_DELAY);
}
TEST(FreeRtosTimeoutBoundary, MillisecondRoundingCannotProduceInfiniteTicks)
{
    namespace detail = lhal::v2::detail;
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(1), 2u);
    auto finite = detail::timeoutMsWithTickPhase(2147483646u);
    ASSERT_TRUE(finite.has_value());
    EXPECT_EQ(*finite, 2147483647u);
    auto rejected = detail::timeoutMsWithTickPhase(2147483647u);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), lhal::v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(0), 0u);
    EXPECT_EQ(*detail::timeoutMsWithTickPhase(UINT32_MAX), UINT32_MAX);
}

// Model the non-SMP kernel's 32-bit multiplication independently of the
// fake kernel's widened conversion. Both variants are shipped by the SDK.
constexpr bool i2sNarrowKernelBoundary(uint32_t rate)
{
    using lhal::v2::i2s::detail_espidf_i2s::sdkTicksMatch;
    const auto last_ms      = UINT32_MAX / rate;
    const auto narrow_ticks = [rate](uint32_t ms) { return (ms * rate) / 1000u; };
    return sdkTicksMatch(last_ms, rate, narrow_ticks(last_ms)) &&
           !sdkTicksMatch(last_ms + 1, rate, narrow_ticks(last_ms + 1));
}
static_assert(i2sNarrowKernelBoundary(100));
static_assert(i2sNarrowKernelBoundary(1000));
static_assert(i2sNarrowKernelBoundary(2000));

TEST(I2sSdkWait, UsesMillisecondArgumentsAndPreservesExplicitInfinity)
{
    using namespace lhal::v2;
    namespace audio = i2s::detail_espidf_i2s;

    const auto finite = audio::sdkIoTimeoutMs(bus::WaitFor::ms(100));
    ASSERT_TRUE(finite.has_value()) << error::toString(finite.error());
    EXPECT_EQ(*finite, 101u);

    const auto immediate = audio::sdkIoTimeoutMs(bus::WaitFor::ms(0));
    ASSERT_TRUE(immediate.has_value()) << error::toString(immediate.error());
    EXPECT_EQ(*immediate, 0u);

    const auto out_of_range = audio::sdkIoTimeoutMs(bus::WaitFor::ms(2147483647u));
    ASSERT_FALSE(out_of_range.has_value());
    EXPECT_EQ(out_of_range.error(), error::error_t::UNSUPPORTED);

    const auto forever = audio::sdkIoTimeoutMs(bus::WaitForever{});
    ASSERT_TRUE(forever.has_value()) << error::toString(forever.error());
    EXPECT_EQ(*forever, portMAX_DELAY);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
