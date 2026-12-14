// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include <type_traits>

namespace {
namespace hal = lhal::v2;
namespace bus = hal::bus;
using E       = hal::error::error_t;

template <class Accessor>
constexpr bool oneAxisEnd =
    std::is_same_v<decltype(std::declval<Accessor&>().endAccess()), hal::result_t<void>> &&
    std::is_same_v<decltype(std::declval<bus::ScopedAccess<Accessor>&>().finish()), hal::result_t<void>>;
static_assert(oneAxisEnd<hal::i2c::MasterAccessor>);
static_assert(oneAxisEnd<hal::spi::MasterAccessor>);
static_assert(oneAxisEnd<hal::uart::TxAccessor>);
static_assert(oneAxisEnd<hal::uart::RxAccessor>);
static_assert(oneAxisEnd<hal::uart::Accessor>);
static_assert(oneAxisEnd<hal::i2s::TxAccessor>);
static_assert(oneAxisEnd<hal::i2s::RxAccessor>);
static_assert(oneAxisEnd<hal::i2s::Accessor>);
static_assert(oneAxisEnd<hal::pdm::RxAccessor>);
template <class SlaveAcc>
constexpr bool twoAxisSlaveStop =
    std::is_same_v<decltype(std::declval<SlaveAcc&>().startListening()), hal::result_t<void>> &&
    std::is_same_v<decltype(std::declval<SlaveAcc&>().stopListening(std::declval<bus::Wait>())), bus::EndResult> &&
    !std::is_constructible_v<bus::ScopedAccess<SlaveAcc>, SlaveAcc&>;
static_assert(twoAxisSlaveStop<hal::i2c::SlaveAccessor>);
static_assert(twoAxisSlaveStop<hal::i2c::SlaveRegMapAccessor>);
static_assert(twoAxisSlaveStop<hal::spi::SpiSlaveAccessor>);

struct RejectedAccessor {
    E failure;
    unsigned end_calls = 0;

    hal::result_t<void> beginAccess(bus::Wait)
    {
        return lhal::v2::make_unexpected(failure);
    }

    hal::result_t<void> endAccess()
    {
        ++end_calls;
        return {};
    }
};

static_assert(!std::is_constructible_v<bool, const bus::ScopedAccess<RejectedAccessor>&>);

TEST(ScopedAccess, AcquisitionFailureReportsANegativeErrorAndDoesNotClose)
{
    struct Case {
        E failure;
        E expected;
    };
    const Case cases[] = {
        {E::OK, E::UNKNOWN_ERROR},
        {E::ASYNC_RUNNING, E::UNKNOWN_ERROR},
        {E::TIMEOUT_ERROR, E::TIMEOUT_ERROR},
    };
    for (const auto& item : cases) {
        RejectedAccessor accessor{item.failure};
        {
            bus::ScopedAccess scope{accessor, bus::WaitFor::ms(0)};
            EXPECT_FALSE(scope.has_value());
            EXPECT_EQ(scope.error(), item.expected);
            EXPECT_LT(static_cast<int>(scope.error()), 0);
            const auto ended = scope.finish();
            ASSERT_FALSE(ended.has_value());
            EXPECT_EQ(ended.error(), E::INVALID_STATE);
            EXPECT_FALSE(scope.has_value());
            EXPECT_EQ(scope.error(), item.expected);
        }
        EXPECT_EQ(accessor.end_calls, 0u);
    }
}

TEST(AccessEndResult, ProjectionPrioritizesErrorsAndAcceptsUnreportedEndingWithoutCode)
{
    struct Case {
        E operation;
        bus::EndState ending;
        E ending_error;
        E expected;
    };
    const Case cases[] = {
        {E::OK, bus::EndState::NotRun, E::OK, E::OK},
        {E::OK, bus::EndState::Released, E::OK, E::OK},
        {E::OK, bus::EndState::Unknown, E::OK, E::OK},
        {E::OK, bus::EndState::Stuck, E::OK, E::UNKNOWN_ERROR},
        {E::TIMEOUT_ERROR, bus::EndState::Unknown, E::IO_ERROR, E::TIMEOUT_ERROR},
        {E::OK, bus::EndState::Unknown, E::IO_ERROR, E::IO_ERROR},
        {E::OK, bus::EndState::Released, E::IO_ERROR, E::IO_ERROR},
        {E::OK, bus::EndState::Stuck, E::TIMEOUT_ERROR, E::TIMEOUT_ERROR},
        {E::ASYNC_RUNNING, bus::EndState::Released, E::OK, E::UNKNOWN_ERROR},
        {E::ASYNC_RUNNING, bus::EndState::Stuck, E::IO_ERROR, E::UNKNOWN_ERROR},
        {E::OK, bus::EndState::Released, E::ASYNC_RUNNING, E::UNKNOWN_ERROR},
        {E::OK, bus::EndState::Unknown, E::ASYNC_RUNNING, E::UNKNOWN_ERROR},
    };
    for (const auto& item : cases) {
        auto internal = bus::EndResult::failure(item.operation, item.ending, item.ending_error);
        auto ended    = bus::detail::accessEndResult(internal);
        EXPECT_EQ(ended.has_value(), item.expected == E::OK);
        if (!ended.has_value()) {
            EXPECT_LT(static_cast<int>(ended.error()), 0);
            EXPECT_EQ(ended.error(), item.expected);
        }
    }
}

class EndingBus : public hal::i2c::IBus {
public:
    bus::EndState ending = bus::EndState::Unknown;
    E operation = E::OK, ending_error = E::OK;

protected:
    hal::result_t<void> endOperationBackend(bus::OperationContext<hal::i2c::MasterAccessConfig>& context) override
    {
        context.runtime.ending       = ending;
        context.runtime.ending_error = ending_error;
        if (operation != E::OK) return lhal::v2::make_unexpected(operation);
        return {};
    }
};

TEST(AccessEndResult, UnknownWithoutCodeSucceedsAndScopeNoLongerOwnsAccess)
{
    EndingBus backend;
    hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << hal::error::toString(scope.error());
    auto ended = scope.finish();
    ASSERT_TRUE(ended.has_value()) << hal::error::toString(ended.error());
    EXPECT_FALSE(scope.has_value());
    EXPECT_EQ(scope.error(), E::OK);
    auto again = scope.finish();
    ASSERT_FALSE(again.has_value());
    EXPECT_EQ(again.error(), E::INVALID_STATE);
    auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)accessor.endAccess();
}

TEST(AccessEndResult, APositiveBackendStatusCannotEscapeThroughPublicFinish)
{
    EndingBus backend;
    backend.operation = E::ASYNC_RUNNING;
    hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << hal::error::toString(scope.error());
    auto ended = scope.finish();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), E::UNKNOWN_ERROR);
    auto direct = bus::detail::accessEndResult(hal::result_t<void>{lhal::v2::make_unexpected(E::ASYNC_RUNNING)});
    ASSERT_FALSE(direct.has_value());
    EXPECT_EQ(direct.error(), E::UNKNOWN_ERROR);
}

TEST(AccessEndResult, ACodeFreeStuckStillFencesOwnershipBeforeProjection)
{
    EndingBus backend;
    backend.ending = bus::EndState::Stuck;
    hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << hal::error::toString(scope.error());
    auto ended = scope.finish();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), E::UNKNOWN_ERROR);
    auto next = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_FALSE(next.has_value());
    EXPECT_EQ(next.error(), E::INVALID_STATE);
}

class ReleasedSpiBus : public hal::spi::IBus {
protected:
    hal::result_t<void> endOperationBackend(bus::OperationContext<hal::spi::MasterAccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

class ReleasedUartBus : public hal::uart::IBus {
protected:
    hal::result_t<void> endOperationBackend(bus::OperationContext<hal::uart::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

class ReleasedI2sBus : public hal::i2s::IBus {
protected:
    hal::result_t<void> endOperationBackend(bus::OperationContext<hal::i2s::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

class ReleasedPdmBus : public hal::pdm::IBus {
protected:
    hal::result_t<void> endOperationBackend(bus::OperationContext<hal::pdm::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
};

// Destroying an accessor bound directly (IBus& / shared_ptr, no registry
// handle) in the middle of an Access must still close the Access and
// release the bus lock, exactly as a handle-bound accessor does.
TEST(AccessorDestroy, I2cReferenceBoundDestroyReleasesAccess)
{
    EndingBus backend;
    backend.ending = bus::EndState::Released;
    {
        hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::i2c::MasterAccessor next{backend, hal::i2c::MasterAccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessorDestroy, I2cSharedPtrBoundDestroyReleasesAccess)
{
    auto backend   = std::make_shared<EndingBus>();
    backend->ending = bus::EndState::Released;
    {
        hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::i2c::MasterAccessor next{backend, hal::i2c::MasterAccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessorDestroy, SpiReferenceBoundDestroyReleasesAccess)
{
    ReleasedSpiBus backend;
    {
        hal::spi::MasterAccessor accessor{backend, hal::spi::MasterAccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::spi::MasterAccessor next{backend, hal::spi::MasterAccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessorDestroy, UartReferenceBoundDestroyReleasesAccess)
{
    ReleasedUartBus backend;
    {
        hal::uart::TxAccessor accessor{backend, hal::uart::AccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::uart::TxAccessor next{backend, hal::uart::AccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessorDestroy, I2sReferenceBoundDestroyReleasesAccess)
{
    ReleasedI2sBus backend;
    {
        hal::i2s::TxAccessor accessor{backend, hal::i2s::AccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::i2s::TxAccessor next{backend, hal::i2s::AccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessorDestroy, PdmReferenceBoundDestroyReleasesAccess)
{
    ReleasedPdmBus backend;
    {
        hal::pdm::RxAccessor accessor{backend, hal::pdm::AccessConfig{}};
        auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    }
    hal::pdm::RxAccessor next{backend, hal::pdm::AccessConfig{}};
    auto begun = next.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << hal::error::toString(begun.error());
    (void)next.endAccess();
}

TEST(AccessEndResult, FinishWithBusyErrorAfterCloseReleasesGuard)
{
    EndingBus backend;
    backend.operation = E::BUSY;
    hal::i2c::MasterAccessor accessor{backend, hal::i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor, bus::WaitFor::ms(0)};
    ASSERT_TRUE(scope.has_value()) << hal::error::toString(scope.error());
    auto ended = scope.finish();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), E::BUSY);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_FALSE(scope.has_value());
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
