// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"

using namespace test_mux_remote;

namespace {

TEST(BusLifecycleClose, ImmediateFailureDoesNotPublishReleasing)
{
    remote::BusLifecycle lifecycle;
    std::atomic<bool> operation_started{false};
    std::atomic<bool> release_operation{false};
    std::thread worker{[&] {
        remote::BusLifecycle::Operation operation{lifecycle, 1000};
        if (!operation) {
            return;
        }
        operation_started.store(true, std::memory_order_release);
        while (!release_operation.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
    }};
    for (size_t i = 0; i < 2000 && !operation_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    if (!operation_started.load(std::memory_order_acquire)) {
        release_operation.store(true, std::memory_order_release);
        worker.join();
        FAIL() << "operation did not start";
        return;
    }

    remote::BusLifecycle::Close close{lifecycle, 0};
    EXPECT_FALSE(static_cast<bool>(close));
    EXPECT_EQ(close.error(), error::error_t::BUSY);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Open);

    release_operation.store(true, std::memory_order_release);
    worker.join();
}

TEST(BusLifecycleClose, RemainingBudgetPreservesForeverAndWraps)
{
    EXPECT_EQ(bus::remainingTimeout(100u, types::TIMEOUT_FOREVER, UINT32_MAX), types::TIMEOUT_FOREVER);
    EXPECT_EQ(bus::remainingTimeout(UINT32_MAX - 4u, 10u, 2u), 3u);
    EXPECT_EQ(bus::remainingTimeout(UINT32_MAX - 4u, 10u, 5u), 0u);
}

TEST(BusLifecycleClose, RollbackPreservesConcurrentQuarantine)
{
    remote::BusLifecycle lifecycle;
    remote::BusLifecycle::Close close{lifecycle, 0};
    ASSERT_TRUE(static_cast<bool>(close)) << "err=" << error::toString(close.error());
    lifecycle.quarantineWithoutLock();

    const auto rolled_back = close.rollback();
    ASSERT_FALSE(rolled_back.has_value());
    EXPECT_EQ(rolled_back.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Quarantined);
}

TEST(BusLifecycleClose, CommitRejectsConcurrentQuarantine)
{
    remote::BusLifecycle lifecycle;
    remote::BusLifecycle::Close close{lifecycle, 0};
    ASSERT_TRUE(static_cast<bool>(close)) << "err=" << error::toString(close.error());
    lifecycle.quarantineWithoutLock();

    const auto committed = close.commit();
    ASSERT_FALSE(committed.has_value());
    EXPECT_EQ(committed.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Quarantined);
}

#if defined(LHAL_TEST_POSIX_MUTEX_FAULTS) && defined(__cpp_exceptions)
TEST(BusLifecycleClose, CommitReportsUnlockFailureAndQuarantines)
{
    remote::BusLifecycle lifecycle;
    remote::BusLifecycle::Close close{lifecycle, 0};
    ASSERT_TRUE(static_cast<bool>(close)) << "err=" << error::toString(close.error());
    lhal::variants::frameworks::posix::hal::v2::runtime::detail::failNextMutexUnlockWithIoError();

    const auto committed = close.commit();
    ASSERT_FALSE(committed.has_value());
    EXPECT_EQ(committed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Quarantined);
}

TEST(BusLifecycleClose, RollbackReportsUnlockFailureAndQuarantines)
{
    remote::BusLifecycle lifecycle;
    remote::BusLifecycle::Close close{lifecycle, 0};
    ASSERT_TRUE(static_cast<bool>(close)) << "err=" << error::toString(close.error());
    lhal::variants::frameworks::posix::hal::v2::runtime::detail::failNextMutexUnlockWithIoError();

    const auto rolled_back = close.rollback();
    ASSERT_FALSE(rolled_back.has_value());
    EXPECT_EQ(rolled_back.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Quarantined);
}
#endif

#if defined(LHAL_TEST_POSIX_EVENT_FAULTS) && defined(__cpp_exceptions)
TEST(BusLifecycleClose, EventWaitFailureIsReturnedAndRollsBack)
{
    remote::BusLifecycle lifecycle;
    remote::BusLifecycle::Operation operation{lifecycle, 0};
    ASSERT_TRUE(static_cast<bool>(operation)) << "err=" << error::toString(operation.error());
    lhal::variants::frameworks::posix::hal::v2::runtime::detail::failNextEventWaitWithSystemError();

    std::atomic<error::error_t> close_error{error::error_t::OK};
    std::thread closer{[&] {
        remote::BusLifecycle::Close close{lifecycle, 1000};
        close_error.store(close.error(), std::memory_order_release);
    }};
    closer.join();

    EXPECT_EQ(close_error.load(std::memory_order_acquire), error::error_t::IO_ERROR);
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Open);
}
#endif

}  // namespace
