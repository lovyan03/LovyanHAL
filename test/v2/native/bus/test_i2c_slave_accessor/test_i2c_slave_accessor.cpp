#include "support/transfer_result_assert.hpp"
// SPDX-License-Identifier: MIT
#include <LovyanHAL.hpp>

#include <gtest/gtest.h>

#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace {

using namespace lhal::v2;

#define ASSERT_OK(expression)                                                   \
    do {                                                                        \
        auto result = (expression);                                             \
        if (!lhal_test_support::resultCompleted(result)) {                     \
            FAIL() << error::toString(lhal_test_support::resultError(result)); \
        }                                                                       \
    } while (false)

class FakeSlaveBus : public i2c::ISlaveBus {
public:
    using Context = bus::OperationContext<i2c::SlaveAccessConfig>;

    result_t<void> init(const i2c::SlaveBusConfig& config) override
    {
        _config = config;
        return {};
    }

    result_t<void> lockFor(bus::IAccessor& accessor)
    {
        return acquireAccessLock(accessor, 0);
    }

    result_t<void> unlockFor(bus::IAccessor& accessor)
    {
        return releaseAccessLock(accessor);
    }

    Context& capturedContext()
    {
        return *captured_context;
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        active = false;
        return bus::CloseOutcome::success();
    }
    result_t<void> releaseAccessLock(bus::IAccessor& accessor) override
    {
        if (fail_unlock) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return i2c::ISlaveBus::releaseAccessLock(accessor);
    }

public:
    service::IService* service() override
    {
        return nullptr;
    }

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context) override
    {
        ++begin_backend_calls;
        captured_context = &context;
        if (fail_begin) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        auto& accessor = operationOwner(context);
        active         = true;
        owner          = &accessor;
        generation     = context.runtime.generation;
        operation_log.push_back(1);
        return {};
    }

    bus::EndResult endOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context,
                                       const bus::OperationRuntime& close_budget) override
    {
        ++end_backend_calls;
        observed_close_budget_us = close_budget.budget.microseconds();
        ended_generation         = context.runtime.generation;
        ended_mode               = context.runtime.mode;
        auto& accessor           = operationOwner(context);
        if (!active || owner != &accessor) {
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }
        active = false;
        operation_log.push_back(2);
        if (fail_end) {
            return bus::EndResult::failure(error::error_t::IO_ERROR, bus::EndState::Released);
        }
        return bus::EndResult::released();
    }

public:
    result_t<void> simulateFrame(data::ConstDataSpan received, const std::vector<i2c::I2cFrameSegment>& segments,
                                 uint32_t wire_bytes, bool exact = true)
    {
        if (!active || owner == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        auto& accessor = static_cast<i2c::SlaveAccessor&>(*owner);
        auto writer    = accessor.backendRxFrames();
        auto frame     = writer.beginFrame();
        if (!frame.has_value()) {
            return lhal::v2::make_unexpected(frame.error());
        }

        size_t stored = 0;
        auto appended = writer.appendReceived(*frame, received);
        if (appended.has_value()) {
            stored = *appended;
        } else if (appended.error() != error::error_t::WOULD_BLOCK) {
            (void)writer.cancelFrame(*frame);
            return lhal::v2::make_unexpected(appended.error());
        }
        if (exact) {
            for (const auto& segment : segments) {
                auto added = writer.appendSegment(*frame, segment);
                if (!added.has_value()) {
                    if (added.error() == error::error_t::WOULD_BLOCK ||
                        added.error() == error::error_t::OUT_OF_RESOURCE) {
                        break;
                    }
                    (void)writer.cancelFrame(*frame);
                    return added;
                }
            }
        }

        slave::FrameMetadata metadata;
        metadata.frame_id   = ++frame_id;
        metadata.wire_bytes = wire_bytes;
        metadata.flags      = slave::FrameFlags::Begin | slave::FrameFlags::End;
        auto committed      = writer.commitFrame(*frame, metadata);
        if (!committed.has_value()) {
            return committed;
        }
        slave::SlaveEvent event = slave::SlaveEvent::FrameCompleted;
        if (stored != 0) {
            event |= slave::SlaveEvent::RxAvailable;
        }
        if (stored != received.size) {
            event |= slave::SlaveEvent::Overflow;
        }
        accessor.backendEvents().publish(event, accessor.readable(), accessor.writable(), generation);
        return {};
    }

    result_t<void> leaveObservedFrameOpen()
    {
        if (!active || owner == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        auto& accessor = static_cast<i2c::SlaveAccessor&>(*owner);
        leaked_writer  = accessor.backendRxFrames();
        auto frame     = leaked_writer.beginFrame();
        if (!frame.has_value()) {
            return lhal::v2::make_unexpected(frame.error());
        }
        leaked_frame = std::move(*frame);
        return {};
    }

    bool active                       = false;
    bool fail_begin                   = false;
    bool fail_end                     = false;
    bool fail_unlock                  = false;
    bus::IAccessor* owner             = nullptr;
    uint64_t observed_close_budget_us = 0;
    uint32_t generation               = 0;
    uint32_t ended_generation         = 0;
    uint32_t frame_id                 = 0;
    size_t begin_backend_calls        = 0;
    size_t end_backend_calls          = 0;
    bus::OperationMode ended_mode     = bus::OperationMode::Control;
    Context* captured_context         = nullptr;
    std::vector<int> operation_log;
    i2c::I2cObservedFrameWriter leaked_writer;
    i2c::I2cObservedFrameReservation leaked_frame;
};

class I2cSlaveContextProbeAccessor : public bus::IAccessor {
public:
    explicit I2cSlaveContextProbeAccessor(FakeSlaveBus& bus)
        : bus::IAccessor{bus}, context{makeOperationContext(config)}
    {
    }

    const bus::IAccessConfig& getConfig() const override
    {
        return config;
    }

    i2c::SlaveAccessConfig config;
    bus::OperationContext<i2c::SlaveAccessConfig> context;
};

template <size_t TxBytes, size_t RxBytes, size_t TxFrames, size_t RxFrames, size_t Segments>
struct AccessorFixture {
    slave::StaticSlaveQueueStorage<TxBytes, RxBytes, TxFrames, RxFrames> queue_storage;
    i2c::StaticI2cSegmentStorage<Segments> segment_storage;
    i2c::SlaveAccessor accessor;

    AccessorFixture(FakeSlaveBus& bus, const i2c::SlaveAccessConfig& config = {})
        : accessor{bus, queue_storage.tx(), queue_storage.rx(), segment_storage.storage(), config}
    {
    }
};

i2c::SlaveAccessConfig framedRxConfig()
{
    i2c::SlaveAccessConfig config;
    config.rx_mode = slave::QueueMode::Frame;
    return config;
}

struct EventObservation {
    uint32_t calls = 0;
    slave::SlaveEventInfo last{};
};

void observeEvent(void* user, const slave::SlaveEventInfo& info)
{
    auto& observation = *static_cast<EventObservation*>(user);
    ++observation.calls;
    observation.last = info;
}

}  // namespace

TEST(I2cSlaveAccessor, DefaultsUsePortableByteModes)
{
    i2c::SlaveAccessConfig config;
    EXPECT_EQ(config.getBusKind(), types::bus_kind_t::I2C);
    EXPECT_EQ(config.tx_mode, slave::QueueMode::Byte);
    EXPECT_EQ(config.rx_mode, slave::QueueMode::Byte);
}

TEST(I2cSlaveAccessor, AccessLifecycleIsNonNestedAndBeginFailureUnlocks)
{
    FakeSlaveBus bus;
    AccessorFixture<8, 8, 2, 2, 4> first{bus};
    AccessorFixture<8, 8, 2, 2, 4> second{bus};

    ASSERT_OK(first.accessor.startListening());
    EXPECT_TRUE(first.accessor.isListening());
    EXPECT_EQ(first.accessor.startListening().error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(second.accessor.startListening().error(), error::error_t::INVALID_STATE);
    ASSERT_OK(first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
    EXPECT_FALSE(first.accessor.isListening());

    bus.fail_begin = true;
    EXPECT_EQ(first.accessor.startListening().error(), error::error_t::IO_ERROR);
    bus.fail_begin = false;
    ASSERT_OK(second.accessor.startListening());
    ASSERT_OK(second.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));

    bus.fail_end = true;
    ASSERT_OK(first.accessor.startListening());
    auto failed_end = first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    EXPECT_EQ(failed_end.operation(), error::error_t::IO_ERROR);
    EXPECT_EQ(failed_end.ending(), bus::EndState::Released);
    bus.fail_end = false;
    ASSERT_OK(second.accessor.startListening());
    ASSERT_OK(second.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveAccessor, SeparateEndBudgetNeverChangesTheAccessOrigin)
{
    FakeSlaveBus backend;
    AccessorFixture<4, 4, 0, 0, 0> fixture{backend};
    ASSERT_TRUE(fixture.accessor.startListening().has_value());
    auto& runtime     = backend.capturedContext().runtime;
    const auto origin = runtime.started_us;
    ASSERT_TRUE(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(37)).completed());
    EXPECT_EQ(backend.observed_close_budget_us, 37000u);
    EXPECT_EQ(runtime.started_us, origin);
    EXPECT_TRUE(runtime.budget.forever());

    ASSERT_TRUE(fixture.accessor.startListening().has_value());
    const auto second_origin = runtime.started_us;
    backend.fail_end         = true;
    const auto ended         = fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(29));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::IO_ERROR);
    EXPECT_EQ(ended.ending(), bus::EndState::Released);
    EXPECT_EQ(backend.observed_close_budget_us, 29000u);
    EXPECT_EQ(runtime.started_us, second_origin);
    EXPECT_TRUE(runtime.budget.forever());
}

TEST(I2cSlaveCheckedFacade, RejectsEndedWrongBusAndWrongAccessorContexts)
{
    FakeSlaveBus first_bus;
    FakeSlaveBus second_bus;
    I2cSlaveContextProbeAccessor never_started{first_bus};
    AccessorFixture<4, 4, 0, 1, 1> first{first_bus};
    AccessorFixture<4, 4, 0, 1, 1> second{first_bus};

    auto inactive_begin = first_bus.beginOperation(never_started.context);
    ASSERT_FALSE(inactive_begin.has_value());
    EXPECT_EQ(inactive_begin.error(), error::error_t::INVALID_STATE);
    auto inactive_end = first_bus.endOperation(never_started.context, never_started.context.runtime);
    ASSERT_FALSE(inactive_end.completed());
    EXPECT_EQ(inactive_end.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(first_bus.begin_backend_calls, 0u);
    EXPECT_EQ(first_bus.end_backend_calls, 0u);

    ASSERT_OK(first.accessor.startListening());
    auto& context  = first_bus.capturedContext();
    auto wrong_bus = second_bus.endOperation(context, context.runtime);
    ASSERT_FALSE(wrong_bus.completed());
    EXPECT_EQ(wrong_bus.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(second_bus.end_backend_calls, 0u);
    ASSERT_OK(first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));

    const size_t end_calls = first_bus.end_backend_calls;
    auto ended             = first_bus.endOperation(context, context.runtime);
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(first_bus.end_backend_calls, end_calls);

    context.runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::Slave);
    ASSERT_OK(first_bus.lockFor(second.accessor));
    const size_t begin_calls = first_bus.begin_backend_calls;
    auto wrong_accessor      = first_bus.beginOperation(context);
    ASSERT_FALSE(wrong_accessor.has_value());
    EXPECT_EQ(wrong_accessor.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(first_bus.begin_backend_calls, begin_calls);
    ASSERT_OK(first_bus.unlockFor(second.accessor));
}

TEST(I2cSlaveCheckedFacade, CorruptRuntimeIsRestoredForBackendCleanup)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 1> first{bus};
    AccessorFixture<4, 4, 0, 1, 1> second{bus};

    ASSERT_OK(first.accessor.startListening());
    auto& context                        = bus.capturedContext();
    const uint32_t registered_generation = context.runtime.generation;
    const size_t end_calls               = bus.end_backend_calls;
    ++context.runtime.generation;
    context.runtime.mode = bus::OperationMode::Tx;

    auto ended = first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.end_backend_calls, end_calls + 1);
    EXPECT_EQ(bus.ended_generation, registered_generation);
    EXPECT_EQ(bus.ended_mode, bus::OperationMode::Slave);
    EXPECT_FALSE(bus.active);
    EXPECT_FALSE(first.accessor.isListening());

    ASSERT_OK(second.accessor.startListening());
    ASSERT_OK(second.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveCheckedFacade, FailedRuntimeRestoreSkipsBackendAndRecoversSlotAndLock)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 1> first{bus};
    AccessorFixture<4, 4, 0, 1, 1> second{bus};

    ASSERT_OK(first.accessor.startListening());
    auto& context          = bus.capturedContext();
    const size_t end_calls = bus.end_backend_calls;
    ++context.runtime.generation;

    ASSERT_OK(bus.unlockFor(first.accessor));
    ASSERT_OK(bus.lockFor(second.accessor));
    auto skipped = bus.endOperation(context, context.runtime);
    ASSERT_FALSE(skipped.completed());
    EXPECT_EQ(skipped.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.end_backend_calls, end_calls);
    EXPECT_TRUE(bus.active);
    ASSERT_OK(bus.unlockFor(second.accessor));
    ASSERT_OK(bus.lockFor(first.accessor));

    auto ended = first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.end_backend_calls, end_calls);
    EXPECT_FALSE(first.accessor.isListening());

    ASSERT_OK(second.accessor.startListening());
    ASSERT_OK(second.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveAccessor, BeginRollbackUnlockFailureMarksBusBroken)
{
    FakeSlaveBus bus;
    AccessorFixture<2, 2, 0, 1, 1> first{bus};
    AccessorFixture<2, 2, 0, 1, 1> second{bus};
    bus.fail_begin  = true;
    bus.fail_unlock = true;
    EXPECT_EQ(first.accessor.startListening().error(), error::error_t::IO_ERROR);
    bus.fail_begin  = false;
    bus.fail_unlock = false;
    EXPECT_EQ(second.accessor.startListening().error(), error::error_t::INVALID_STATE);
}

TEST(I2cSlaveAccessor, EndUnlockFailureMarksBusBrokenAfterCleanup)
{
    FakeSlaveBus bus;
    AccessorFixture<2, 2, 0, 1, 1> first{bus};
    AccessorFixture<2, 2, 0, 1, 1> second{bus};
    ASSERT_OK(first.accessor.startListening());
    bus.fail_unlock  = true;
    auto unlock_fail = first.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    EXPECT_EQ(unlock_fail.operation(), error::error_t::OK);
    EXPECT_EQ(unlock_fail.ending(), bus::EndState::Stuck);
    EXPECT_EQ(unlock_fail.endingError(), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(first.accessor.isListening());
    EXPECT_TRUE(bus.isBroken());
    bus.fail_unlock = false;
    EXPECT_EQ(second.accessor.startListening().error(), error::error_t::INVALID_STATE);
}

TEST(I2cSlaveAccessor, ExactRepeatedStartDetailsAndPayloadPopTogether)
{
    FakeSlaveBus bus;
    AccessorFixture<8, 8, 0, 2, 4> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());

    const uint8_t received[] = {0x20, 0xAB};
    const std::vector<i2c::I2cFrameSegment> segments{
        {0, 2, i2c::I2cFrameDirection::Write, i2c::I2cSegmentFlags::None, 0},
        {2, 3, i2c::I2cFrameDirection::Read, i2c::I2cSegmentFlags::RepeatedStart, 0},
    };
    ASSERT_OK(bus.simulateFrame({received, sizeof(received)}, segments, 99));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));

    auto frame = fixture.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.wire_bytes, 5u);
    EXPECT_EQ(frame->frame.metadata.stored_bytes, 2u);
    EXPECT_EQ(frame->frame.metadata.segment_count, 2u);
    EXPECT_EQ(frame->segments.first.size + frame->segments.second.size, 2u);
    EXPECT_EQ(frame->segments.first.data[0].direction, i2c::I2cFrameDirection::Write);
    EXPECT_EQ(frame->segments.first.data[1].direction, i2c::I2cFrameDirection::Read);
    EXPECT_TRUE(i2c::any(frame->segments.first.data[1].flags & i2c::I2cSegmentFlags::RepeatedStart));
    ASSERT_OK(fixture.accessor.rxFrames().popFrame());
    EXPECT_EQ(fixture.accessor.rxFrames().readableFrames(), 0u);
    EXPECT_EQ(fixture.accessor.rxFrames().peekFrame().error(), error::error_t::WOULD_BLOCK);
}

TEST(I2cSlaveAccessor, ExactWriterRejectsNonContiguousOrMisflaggedSegments)
{
    FakeSlaveBus bus;
    AccessorFixture<2, 2, 0, 1, 2> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());
    auto writer = fixture.accessor.backendRxFrames();
    auto frame  = writer.beginFrame();
    ASSERT_TRUE(frame.has_value()) << error::toString(frame.error());
    EXPECT_EQ(
        writer.appendSegment(*frame, {0, 1, i2c::I2cFrameDirection::Write, i2c::I2cSegmentFlags::RepeatedStart, 0})
            .error(),
        error::error_t::INVALID_ARGUMENT);
    ASSERT_OK(writer.appendSegment(*frame, {0, 1, i2c::I2cFrameDirection::Write, i2c::I2cSegmentFlags::None, 0}));
    EXPECT_EQ(writer.appendSegment(*frame, {2, 1, i2c::I2cFrameDirection::Read, i2c::I2cSegmentFlags::RepeatedStart, 0})
                  .error(),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(writer.appendSegment(*frame, {1, 1, i2c::I2cFrameDirection::Read, i2c::I2cSegmentFlags::None, 0}).error(),
              error::error_t::INVALID_ARGUMENT);
    ASSERT_OK(writer.cancelFrame(*frame));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveAccessor, SegmentDetailsMayBeUnavailableWithoutFabrication)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 0> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());
    const uint8_t received = 7;
    ASSERT_OK(bus.simulateFrame({&received, 1}, {}, 1, false));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
    auto frame = fixture.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.segment_count, 0u);
    EXPECT_EQ(frame->segments.first.size + frame->segments.second.size, 0u);
}

TEST(I2cSlaveAccessor, SegmentExhaustionDropsOnlyDetailAndPreservesCommonFrame)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 1> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());
    const uint8_t received[] = {0x20, 0xAB};
    const std::vector<i2c::I2cFrameSegment> segments{
        {0, 2, i2c::I2cFrameDirection::Write, i2c::I2cSegmentFlags::None, 0},
        {2, 3, i2c::I2cFrameDirection::Read, i2c::I2cSegmentFlags::RepeatedStart, 0},
    };
    ASSERT_OK(bus.simulateFrame({received, sizeof(received)}, segments, 5));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
    auto frame = fixture.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.wire_bytes, 5u);
    EXPECT_EQ(frame->frame.metadata.stored_bytes, 2u);
    EXPECT_EQ(frame->frame.metadata.segment_count, 0u);
    EXPECT_EQ(frame->frame.first.size + frame->frame.second.size, 2u);
    EXPECT_EQ(frame->segments.first.size + frame->segments.second.size, 0u);
}

TEST(I2cSlaveAccessor, PreloadedTxAndCompletedRxPersistAcrossAccessBoundary)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 1> fixture{bus, framedRxConfig()};
    const uint8_t response[] = {0x11, 0x22};
    ASSERT_OK(fixture.accessor.write({response, sizeof(response)}));
    ASSERT_OK(fixture.accessor.startListening());
    const uint8_t received[] = {1, 2};
    ASSERT_OK(bus.simulateFrame({received, sizeof(received)}, {}, 2, false));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
    EXPECT_EQ(fixture.accessor.writable(), 2u);
    auto frame = fixture.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.segment_count, 0u);
    EXPECT_EQ(frame->segments.first.size + frame->segments.second.size, 0u);
}

TEST(I2cSlaveAccessor, ReservationsCannotCrossAccessBoundary)
{
    FakeSlaveBus bus;
    i2c::SlaveAccessConfig config;
    config.tx_mode = slave::QueueMode::Frame;
    AccessorFixture<4, 4, 1, 1, 1> fixture{bus, config};
    auto pending = fixture.accessor.txFrames().reserveFrame(1);
    ASSERT_TRUE(pending.has_value()) << error::toString(pending.error());
    EXPECT_EQ(fixture.accessor.startListening().error(), error::error_t::INVALID_STATE);
    ASSERT_OK(fixture.accessor.txFrames().cancelFrame(*pending));
    ASSERT_OK(fixture.accessor.startListening());

    auto leaked = fixture.accessor.txFrames().reserveFrame(1);
    ASSERT_TRUE(leaked.has_value()) << error::toString(leaked.error());
    auto leaked_tx_end = fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    EXPECT_EQ(leaked_tx_end.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(leaked_tx_end.ending(), bus::EndState::Released);
    EXPECT_FALSE(fixture.accessor.isListening());
    EXPECT_EQ(fixture.accessor.txFrames().commitFrame(*leaked, {}).error(), error::error_t::INVALID_STATE);
}

TEST(I2cSlaveAccessor, BackendReservationLeakIsCancelledDuringEnd)
{
    FakeSlaveBus bus;
    AccessorFixture<4, 4, 0, 1, 1> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());
    ASSERT_OK(bus.leaveObservedFrameOpen());
    auto leaked_be_end = fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    EXPECT_EQ(leaked_be_end.operation(), error::error_t::INVALID_STATE);
    EXPECT_EQ(leaked_be_end.ending(), bus::EndState::Released);
    EXPECT_FALSE(fixture.accessor.isListening());
    ASSERT_OK(fixture.accessor.startListening());
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveAccessor, FrameAndOverflowEventsRemainLevelObservable)
{
    FakeSlaveBus bus;
    AccessorFixture<2, 1, 0, 1, 0> fixture{bus, framedRxConfig()};
    EventObservation observation;
    ASSERT_OK(fixture.accessor.setEventCallback(&observeEvent, &observation));
    ASSERT_OK(fixture.accessor.startListening());
    const uint8_t received[] = {1, 2};
    ASSERT_OK(bus.simulateFrame({received, sizeof(received)}, {}, 2, false));
    ASSERT_OK(fixture.accessor.dispatchEvents());
    EXPECT_EQ(observation.calls, 1u);
    EXPECT_TRUE(slave::any(observation.last.events & slave::SlaveEvent::FrameCompleted));
    EXPECT_TRUE(slave::any(observation.last.events & slave::SlaveEvent::Overflow));
    EXPECT_EQ(fixture.accessor.rxStatus().dropped_bytes, 1u);
    ASSERT_OK(fixture.accessor.acknowledgeEvents(observation.last.events));
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

TEST(I2cSlaveAccessor, ExplicitClearIsInactiveOnlyAndKeepsRingsAligned)
{
    FakeSlaveBus bus;
    AccessorFixture<2, 2, 0, 1, 1> fixture{bus, framedRxConfig()};
    ASSERT_OK(fixture.accessor.startListening());
    const uint8_t received = 3;
    ASSERT_OK(
        bus.simulateFrame({&received, 1}, {{0, 1, i2c::I2cFrameDirection::Write, i2c::I2cSegmentFlags::None, 0}}, 1));
    EXPECT_EQ(fixture.accessor.clearRx().error(), error::error_t::INVALID_STATE);
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
    ASSERT_OK(fixture.accessor.clearRx());
    EXPECT_EQ(fixture.accessor.rxFrames().readableFrames(), 0u);
    ASSERT_OK(fixture.accessor.startListening());
    ASSERT_OK(fixture.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0)));
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

TEST(I2cSlaveWait, OmittedBeginWaitReturnsBusyOnContention)
{
    class ContendedBus : public FakeSlaveBus {
    public:
        uint32_t observed_wait_ms = UINT32_MAX;
        error::error_t lock_error = error::error_t::TIMEOUT_ERROR;

    protected:
        result_t<void> acquireAccessLock(bus::IAccessor&, uint32_t timeout_ms) override
        {
            observed_wait_ms = timeout_ms;
            return lhal::v2::make_unexpected(lock_error);
        }
    } backend;
    AccessorFixture<4, 4, 0, 0, 0> fixture{backend};
    auto rejected = fixture.accessor.startListening();
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::BUSY);
    EXPECT_EQ(backend.observed_wait_ms, 0u);
    EXPECT_EQ(backend.begin_backend_calls, 0u);

    backend.lock_error = error::error_t::INVALID_STATE;
    auto invalid_lock  = fixture.accessor.startListening();
    ASSERT_FALSE(invalid_lock.has_value());
    EXPECT_EQ(invalid_lock.error(), error::error_t::INVALID_STATE);
}

TEST(I2cSlaveWait, StopListeningRequiresExplicitFrameGraceAndReturnsEndResult)
{
    FakeSlaveBus backend;
    i2c::SlaveBusConfig cfg;
    auto initialized = backend.init(cfg);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    AccessorFixture<4, 4, 0, 0, 0> fixture{backend};
    auto begun = fixture.accessor.startListening();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    EXPECT_TRUE(backend.capturedContext().runtime.budget.forever());
    AccessorFixture<4, 4, 0, 0, 0> other{backend};
    auto rejected = other.accessor.startListening();
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_STATE);
    auto ended = fixture.accessor.stopListening(bus::WaitFor::ms(7));
    ASSERT_TRUE(ended.completed()) << ended.toString();
    EXPECT_EQ(ended.ending(), bus::EndState::Released);
    EXPECT_EQ(backend.observed_close_budget_us, 7000u);

    ASSERT_OK(fixture.accessor.startListening());
    auto unrepresentable = fixture.accessor.stopListening(bus::WaitFor::ms(UINT32_MAX));
    EXPECT_EQ(unrepresentable.operation(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(unrepresentable.ending(), bus::EndState::NotRun);
    EXPECT_TRUE(fixture.accessor.isListening());
    ASSERT_OK(fixture.accessor.stopListening(bus::WaitFor::ms(0)));
}

TEST(I2cSlaveWait, RegisterMapRejectsSameTaskWhileQueueOwnsTheBus)
{
    struct RegMapBus : public FakeSlaveBus {
        result_t<void> bindIsrRegMap(bus::IAccessor*, i2c::IsrRegMapBinding*) override
        {
            return {};
        }
        void unbindIsrRegMap(i2c::IsrRegMapBinding*) override
        {
        }
    } backend;
    i2c::SlaveBusConfig cfg;
    auto initialized = backend.init(cfg);
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    uint8_t registers[8]{};
    i2c::SlaveRegMapAccessor accessor{backend, {registers, sizeof(registers)}};
    AccessorFixture<4, 4, 0, 0, 0> queue{backend};
    auto holding = queue.accessor.startListening();
    ASSERT_TRUE(holding.has_value()) << error::toString(holding.error());
    auto rejected = accessor.startListening();
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_STATE);
    auto released = queue.accessor.stopListening(bus::WaitFor::ms(100));
    ASSERT_TRUE(released.completed()) << released.toString();
    auto begun = accessor.startListening();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    EXPECT_TRUE(backend.capturedContext().runtime.budget.forever());
    auto ended = accessor.stopListening(bus::WaitFor::ms(42));
    ASSERT_TRUE(ended.completed()) << ended.toString();
    EXPECT_EQ(backend.observed_close_budget_us, 42000u);
}

TEST(I2cSlaveWait, WaitForActivityReturnsFalseImmediatelyForZeroWait)
{
    FakeSlaveBus backend;
    AccessorFixture<4, 4, 0, 0, 0> fixture{backend};
    EXPECT_EQ(fixture.accessor.waitForActivity(bus::WaitFor::ms(0)).error(), error::error_t::INVALID_STATE);
    ASSERT_OK(fixture.accessor.startListening());
    auto waited = fixture.accessor.waitForActivity(bus::WaitFor::ms(0));
    ASSERT_TRUE(waited.has_value()) << error::toString(waited.error());
    EXPECT_FALSE(waited.value());
    ASSERT_OK(fixture.accessor.stopListening(bus::WaitFor::ms(0)));
}

TEST(I2cSlaveHandleLifecycle, AcquireSlaveRoleCollisionAndUnbindWhileListening)
{
    struct FakeSlaveProvider final : public bus::ILocalSlaveProvider {
        types::bus_kind_t kind(void) const override
        {
            return types::bus_kind_t::I2C;
        }
        result_t<bus::BusHandleToken> acquire(bus::LocalBackend& b, const bus::ResourceKey& id,
                                              const bus::IBusConfig& raw_cfg) override
        {
            const uint8_t domain = b.ownerDomainId();
            const auto& cfg      = static_cast<const i2c::SlaveBusConfig&>(raw_cfg);
            bus::BindingDescriptor binding{};
            bus::NativeClaim claim{};
            return bus::GlobalBusRegistry::instance().acquireOrFind(
                domain, types::bus_kind_t::I2C, bus::BusRole::Slave, id, binding, claim,
                [](bus::IBus&) -> result_t<void> { return {}; },
                [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                    auto bus = std::make_unique<FakeSlaveBus>();
                    auto r   = bus->init(cfg);
                    if (!r.has_value()) return lhal::v2::make_unexpected(r.error());
                    return std::unique_ptr<bus::IBus>{std::move(bus)};
                });
        }
    };

    bus::LocalBackend backend;
    FakeSlaveProvider provider;
    backend.registerSlaveProvider(provider);
    i2c::BusView view{&backend};

    auto slave_cfg = i2c::SlaveBusConfig{}.setPinScl(22).setPinSda(21).setAddress(0x42);
    auto acquired  = view.acquireSlave(slave_cfg);
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto handle = acquired.value();

    // Same pins acquired as slave again returns the same handle.
    auto again = view.acquireSlave(slave_cfg);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again.value(), handle);

    auto broken = view.isBroken(handle);
    ASSERT_TRUE(broken.has_value());
    EXPECT_FALSE(broken.value());

    slave::StaticSlaveQueueStorage<4, 4, 0, 0> queues;
    i2c::StaticI2cSegmentStorage<0> segs;
    i2c::SlaveAccessor acc{handle, queues.tx(), queues.rx(), segs.storage()};

    // Preload while inactive must not touch null _bus.
    const uint8_t preload[2] = {0xAA, 0xBB};
    ASSERT_OK(acc.write({preload, 2}));

    ASSERT_OK(acc.startListening());
    EXPECT_TRUE(acc.isListening());
    // Re-entering while already listening must fail without dropping the registry gate.
    EXPECT_EQ(acc.startListening().error(), error::error_t::INVALID_STATE);
    EXPECT_TRUE(acc.isListening());
    // R3: unbind while listening is INVALID_STATE.
    EXPECT_EQ(acc.unbind().error(), error::error_t::INVALID_STATE);
    // Close while listening is BUSY.
    EXPECT_EQ(view.close(handle).error(), error::error_t::BUSY);

    auto stopped = acc.stopListening(bus::WaitFor::ms(0));
    ASSERT_TRUE(stopped.completed()) << stopped.toString();
    ASSERT_OK(acc.unbind());
    ASSERT_OK(view.close(handle));
    EXPECT_EQ(view.isBroken(handle).error(), error::error_t::CLOSED);
}

TEST(I2cSlaveWait, SoftwareInitRejectsOutOfRangeStretchLimit)
{
    struct DummyLines final : public i2c::SlaveLineDriver {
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
    DummyLines lines;
    i2c::SlaveBus_software bus;
    auto too_long = i2c::SlaveBusConfig{}.setAddress(0x42).setTxUnderrun(
        i2c::TxUnderrunPolicy::stretchThenFill(bus::WaitFor::ms(5000)));
    EXPECT_EQ(bus.init(lines, too_long).error(), error::error_t::UNSUPPORTED);
    auto ok_cfg = i2c::SlaveBusConfig{}.setAddress(0x42).setTxUnderrun(
        i2c::TxUnderrunPolicy::stretchThenFill(bus::WaitFor::ms(10)));
    ASSERT_OK(bus.init(lines, ok_cfg));
    ASSERT_OK(bus.close());
}
