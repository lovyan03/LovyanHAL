// SPDX-License-Identifier: MIT
// Host regression harness for the espidf I2C slave backend
// (lhal/variants/frameworks/espidf/hal/i2c/slave.inl, which selects the
// slave_ll.inl flavor body here). The backend under
// test compiles UNMODIFIED (gated only by LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS, added
// alongside its existing ESP_PLATFORM gates) against the fake IDF header
// tree in ../fakes/include. See ../fakes/README.md for the harness design,
// its fidelity limits, and how to extend it to another peripheral.
//
// Each TEST drives the backend the same way real hardware would: an
// accessor (the queued SlaveAccessor's beginAccess/read/write/endAccess, or
// the register-map SlaveRegMapAccessor's beginAccess/endAccess with the ISR
// engine serving the wire directly) on one side, and hand-scripted fake ISR
// events (via fireIsr(), which pokes the fake i2c_dev_t model and then
// synchronously invokes the captured ISR handler) standing in for the wire
// on the other. No thread ever runs -- see ../fakes/README.md "Scope and
// fidelity limits" for why that is sufficient for these scenarios.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <LovyanHAL.hpp>

#include "lhal/v2/hal/bus/bus.inl"
#include "lhal/v2/hal/data/ring.inl"
#include "lhal/v2/hal/data/stream.inl"
#include "lhal/v2/hal/i2c/slave.inl"
#include "lhal/v2/hal/service/service.inl"

#include "lhal/v2/variants/frameworks/espidf/hal/i2c/slave.inl"

#include <esp_intr_alloc.h>
#include <hal/i2c_ll.h>
#include <hal/i2c_types.h>
#include <soc/i2c_struct.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <numeric>
#include <vector>

// This binary does not link the library proper, so there is no default Hal:
// a bus that was given no resources finds none, and no binding is asked for.
namespace lhal::v2::bus {
const LocalResourceContext& defaultLocalResources(void)
{
    static const LocalResourceContext resources{};
    return resources;
}
}  // namespace lhal::v2::bus

namespace {

using lhal::v2::data::ConstDataSpan;
using lhal::v2::data::DataSpan;
using lhal::v2::i2c::SlaveAccessConfig;
using lhal::v2::i2c::SlaveAccessor;
using lhal::v2::i2c::SlaveBus_espidf;
using lhal::v2::i2c::SlaveBusConfig;

void unusedTaskEntry(void*)
{
}

TEST(FreeRtosRuntimeMutex, ReportsTimeoutAndInvalidUnlock)
{
    namespace runtime = ::lhal::v2::runtime;
    using error_t     = ::lhal::v2::error::error_t;

    runtime::Mutex mutex;
    auto locked = mutex.lock(0);
    ASSERT_TRUE(locked.has_value()) << "err=" << ::lhal::v2::error::toString(locked.error());

    auto contended = mutex.lock(0);
    ASSERT_FALSE(contended.has_value());
    EXPECT_EQ(contended.error(), error_t::TIMEOUT_ERROR);

    auto unlocked = mutex.unlock();
    ASSERT_TRUE(unlocked.has_value()) << "err=" << ::lhal::v2::error::toString(unlocked.error());

    auto invalid = mutex.unlock();
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error_t::INVALID_STATE);
}

TEST(FreeRtosRuntimeMutex, PreservesTimeoutBudgetAtSemaphoreSeam)
{
    namespace runtime = ::lhal::v2::runtime;

    runtime::Mutex mutex;

    auto locked = mutex.lock(0);
    ASSERT_TRUE(locked.has_value());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0u);
    ASSERT_TRUE(mutex.unlock().has_value());

    locked = mutex.lock(17);
    ASSERT_TRUE(locked.has_value());
    // 17 ms at 100 Hz is 1.7 ticks, plus one tick for phase. The expected literal is deliberately
    // independent of the production conversion helper under test.
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 3u);
    ASSERT_TRUE(mutex.unlock().has_value());

    locked = mutex.lock(::lhal::v2::types::TIMEOUT_FOREVER);
    ASSERT_TRUE(locked.has_value());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, portMAX_DELAY);
    ASSERT_TRUE(mutex.unlock().has_value());
}

TEST(FreeRtosRuntimeEvent, LatchesMergesAndPreservesTimeoutBudget)
{
    namespace runtime = ::lhal::v2::runtime;
    using error_t     = ::lhal::v2::error::error_t;

    runtime::Event event;
    event.notify();
    event.notify();  // xSemaphoreGive() returns pdFALSE: a successful merge, not an error.
    auto consumed = event.wait(0);
    ASSERT_TRUE(consumed.has_value()) << "err=" << ::lhal::v2::error::toString(consumed.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 0u);

    auto empty = event.wait(17);
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error_t::TIMEOUT_ERROR);
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, 3u);  // ceil(17 ms / 10 ms) plus current tick phase.

    event.notify();
    auto forever = event.wait(::lhal::v2::types::TIMEOUT_FOREVER);
    ASSERT_TRUE(forever.has_value()) << "err=" << ::lhal::v2::error::toString(forever.error());
    EXPECT_EQ(m5hal_fake_last_semaphore_take_ticks, portMAX_DELAY);
}

TEST(FreeRtosRuntimeTask, StartMapsArgumentStateAndCreateFailures)
{
    namespace runtime = ::lhal::v2::runtime;
    using error_t     = ::lhal::v2::error::error_t;

    runtime::Task task;

    auto null_entry = task.start(nullptr, nullptr);
    ASSERT_FALSE(null_entry.has_value());
    EXPECT_EQ(null_entry.error(), error_t::INVALID_ARGUMENT);

    auto zero_stack = task.start(&unusedTaskEntry, nullptr, nullptr, 0);
    ASSERT_FALSE(zero_stack.has_value());
    EXPECT_EQ(zero_stack.error(), error_t::INVALID_ARGUMENT);

    if constexpr (sizeof(size_t) > sizeof(uint32_t)) {
        const auto oversized = static_cast<size_t>(std::numeric_limits<uint32_t>::max()) + 1u;
        auto bad_stack       = task.start(&unusedTaskEntry, nullptr, nullptr, oversized);
        ASSERT_FALSE(bad_stack.has_value());
        EXPECT_EQ(bad_stack.error(), error_t::INVALID_ARGUMENT);
    }

    auto negative_priority = task.start(&unusedTaskEntry, nullptr, nullptr, 4096, -1);
    ASSERT_FALSE(negative_priority.has_value());
    EXPECT_EQ(negative_priority.error(), error_t::INVALID_ARGUMENT);

    auto bad_priority = task.start(&unusedTaskEntry, nullptr, nullptr, 4096, configMAX_PRIORITIES);
    ASSERT_FALSE(bad_priority.has_value());
    EXPECT_EQ(bad_priority.error(), error_t::INVALID_ARGUMENT);

    auto bad_core = task.start(&unusedTaskEntry, nullptr, nullptr, 4096, 1, portNUM_PROCESSORS);
    ASSERT_FALSE(bad_core.has_value());
    EXPECT_EQ(bad_core.error(), error_t::INVALID_ARGUMENT);

    auto low_core = task.start(&unusedTaskEntry, nullptr, nullptr, 4096, 1, ::lhal::v2::types::TASK_CORE_SAME - 1);
    ASSERT_FALSE(low_core.has_value());
    EXPECT_EQ(low_core.error(), error_t::INVALID_ARGUMENT);

    lhal_hostharness::failNextPinnedTaskCreate();
    auto exhausted = task.start(&unusedTaskEntry, nullptr);
    ASSERT_FALSE(exhausted.has_value());
    EXPECT_EQ(exhausted.error(), error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(task.joinable());

    lhal_hostharness::runNextPinnedTaskSynchronously();
    auto started = task.start(&unusedTaskEntry, nullptr);
    ASSERT_TRUE(started.has_value());
    EXPECT_TRUE(task.joinable());

    auto invalid_while_joinable = task.start(nullptr, nullptr);
    ASSERT_FALSE(invalid_while_joinable.has_value());
    EXPECT_EQ(invalid_while_joinable.error(), error_t::INVALID_ARGUMENT);

    auto duplicate = task.start(&unusedTaskEntry, nullptr);
    ASSERT_FALSE(duplicate.has_value());
    EXPECT_EQ(duplicate.error(), error_t::INVALID_STATE);

    task.join();
    EXPECT_FALSE(task.joinable());
}

class IdleRunnerService final : public ::lhal::v2::service::IService {
    ::lhal::v2::service::ServicePoll serviceImpl(const ::lhal::v2::service::ServiceContext&) override
    {
        return ::lhal::v2::service::ServiceResult::Idle;
    }
};

TEST(FreeRtosServiceRunner, ImplicitTaskFailureIsExactAndRollsBackRegistration)
{
    using error_t = ::lhal::v2::error::error_t;

    ::lhal::v2::service::ServiceRunner runner;
    IdleRunnerService service;

    lhal_hostharness::failNextPinnedTaskCreate();
    auto added = runner.add(service);
    ASSERT_FALSE(added.has_value());
    EXPECT_EQ(added.error(), error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(runner.size(), size_t{0});
    EXPECT_FALSE(runner.autoRunActive());

    // Rollback must leave the service reusable rather than as a hidden
    // duplicate. The next add reaches Task::start again and reports that
    // second launch attempt's exact failure.
    lhal_hostharness::failNextPinnedTaskCreate();
    auto retried = runner.add(service);
    ASSERT_FALSE(retried.has_value());
    EXPECT_EQ(retried.error(), error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(runner.size(), size_t{0});
}

SlaveBusConfig makeConfig()
{
    SlaveBusConfig cfg;
    cfg.pin_scl = 1;
    cfg.pin_sda = 2;
    cfg.address = 0x42;
    return cfg;
}

// The fake device model is a process-wide singleton per port (matches real
// hardware: I2C_NUM_0 is one physical peripheral -- see hal/i2c_ll.h).
// SlaveBus_espidf::init() resets the fields the state machine depends on
// (FIFO counts, interrupt mask, stretch), so each TEST's fresh Harness
// starts from a clean model as long as it calls init() first (which the
// Harness ctor does).
i2c_dev_t& fakeHw()
{
    return lhal_hostharness::i2cDeviceFor(I2C_NUM_0);
}

// Appends bytes to the fake RX FIFO ("what the master just clocked in").
// Must be called with the fake FIFO fully drained by the state machine's
// last handleIsr() pass (i2c_ll_read_rxfifo consumes from the front and
// shifts the remainder down -- see soc/i2c_struct.h) -- every scenario below
// drains to 0 before the next prime, so plain append is safe here.
template <typename Container>
void primeRxFifo(const Container& bytes)
{
    auto& hw = fakeHw();
    for (uint8_t b : bytes) {
        ASSERT_LT(hw.rxfifo_count, i2c_dev_t::kFifoLen);
        hw.rxfifo[hw.rxfifo_count++] = b;
    }
}

// Scripts one fake ISR event: primes the interrupt-pending bit(s), the
// address-phase direction, and (for a STRETCH event) the stretch cause --
// then synchronously invokes the captured handler, exactly as
// SlaveBus_espidf::isrThunk would from a real interrupt. A STRETCH event
// always marks the fake stretch as held first (a STRETCH interrupt IS the
// hardware announcing it is holding SCL); the handler may clear it.
void fireIsr(uint32_t pending_bits, bool is_read,
             i2c_slave_stretch_cause_t stretch_cause = I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH)
{
    auto& hw = fakeHw();
    hw.int_st |= pending_bits;
    hw.slave_rw = is_read ? I2C_SLAVE_READ_BY_MASTER : I2C_SLAVE_WRITE_BY_MASTER;
    if ((pending_bits & I2C_SLAVE_STRETCH_INT_ENA_M) != 0) {
        hw.stretch_cause  = stretch_cause;
        hw.stretch_active = true;
    }
    lhal_hostharness::fireLastIsr();
}

SlaveAccessConfig byteQueueConfig()
{
    SlaveAccessConfig config;
    config.tx_mode = lhal::v2::slave::QueueMode::Byte;
    config.rx_mode = lhal::v2::slave::QueueMode::Byte;
    return config;
}

struct QueueHarness {
    SlaveBus_espidf bus;
    lhal::v2::slave::StaticSlaveQueueStorage<128, 128, 1, 1> queues;
    lhal::v2::i2c::StaticI2cSegmentStorage<1> segments;
    SlaveAccessor acc{bus, queues.tx(), queues.rx(), segments.storage(), byteQueueConfig()};

    explicit QueueHarness(const SlaveBusConfig& config = makeConfig())
    {
        auto r = bus.init(config);
        if (!r.has_value()) ADD_FAILURE() << "bus.init failed: " << lhal::v2::error::toString(r.error());
    }
};

}  // namespace

TEST(EspidfI2cSlaveQueuedHostHarness, ByteLifecycleRxAndEnd)
{
    QueueHarness h;
    auto begun = h.acc.startListening();
    ASSERT_TRUE(begun.has_value()) << lhal::v2::error::toString(begun.error());
    const uint8_t wire[] = {0x11, 0x22, 0x33};
    primeRxFifo(wire);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);

    uint8_t received[sizeof(wire)]{};
    auto read = h.acc.read({received, sizeof(received)});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, sizeof(wire));
    EXPECT_TRUE(std::equal(std::begin(wire), std::end(wire), received));
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_FALSE(h.acc.isListening());
}

TEST(EspidfI2cSlaveQueuedHostHarness, RxFullAndWatermarkReleaseOneStretch)
{
    QueueHarness h;
    auto begun = h.acc.startListening();
    ASSERT_TRUE(begun.has_value()) << lhal::v2::error::toString(begun.error());
    const uint8_t wire[] = {0x27};
    primeRxFifo(wire);
    const auto before = fakeHw().stretch_clear_count;
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, false, I2C_SLAVE_STRETCH_CAUSE_RX_FULL);
    EXPECT_EQ(fakeHw().stretch_clear_count, before + 1);
    EXPECT_FALSE(fakeHw().stretch_active);
    EXPECT_EQ(h.acc.readable(), sizeof(wire));
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, QueuedTxProgressWakesConsumerAfterWritableAdvances)
{
    QueueHarness h;
    std::array<uint8_t, 128> reply{};
    std::iota(reply.begin(), reply.end(), 0);
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(h.acc.writable(), 0u);

    // Loading the FIFO borrows bytes but does not yet release caller-owned
    // queue capacity.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_EQ(h.acc.writable(), 0u);

    // Once occupancy proves that the master clocked the load, the worker pops
    // those bytes and only then wakes the producer. Drive this before the first
    // wait call to pin init-time latch creation: an immediately starting master
    // must not lose the first progress wake.
    fakeHw().txfifo_count = 0;
    const auto before     = fakeHw().txfifo_sample_count;
    fireIsr(I2C_TXFIFO_WM_INT_ENA_M, /*is_read=*/true);
    EXPECT_EQ(fakeHw().txfifo_sample_count, before + 1);
    EXPECT_GT(h.acc.writable(), 0u);
    auto woken = h.acc.waitForActivity(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(woken.has_value());
    EXPECT_TRUE(*woken);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, RxBackpressurePreservesEarlierTxProgressWake)
{
    QueueHarness h;
    std::array<uint8_t, 128> reply{};
    std::iota(reply.begin(), reply.end(), 0);
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());

    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    for (size_t i = 0; i < 4; ++i) {
        std::fill(batch.begin(), batch.end(), static_cast<uint8_t>(i));
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    }
    ASSERT_EQ(h.acc.readable(), 128u);
    auto prior_wake = h.acc.waitForActivity(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(prior_wake.has_value());
    EXPECT_TRUE(*prior_wake);
    prior_wake = h.acc.waitForActivity(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(prior_wake.has_value());
    EXPECT_FALSE(*prior_wake);

    // Accumulate wire events so one worker pass confirms TX progress before
    // encountering an RX payload that the caller queue cannot yet accept.
    h.bus.testHoldQueuedWorkerSession();
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TXFIFO_WM_INT_ENA_M, /*is_read=*/true);
    const uint8_t tail[] = {0xE1};
    primeRxFifo(tail);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    h.bus.testReleaseHeldQueuedWorkerSession();
    fireIsr(0, /*is_read=*/false);

    EXPECT_GT(h.acc.writable(), 0u);
    auto progress_wake = h.acc.waitForActivity(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(progress_wake.has_value());
    EXPECT_TRUE(*progress_wake);

    std::array<uint8_t, 128> received{};
    auto read = h.acc.read({received.data(), received.size()});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, received.size());
    uint8_t received_tail = 0;
    read                  = h.acc.read({&received_tail, 1});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, 1u);
    EXPECT_EQ(received_tail, tail[0]);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, StretchUnderrunWaitsForProducerAndResumesWithRealBytes)
{
    auto config        = makeConfig();
    config.tx_underrun = lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(100));
    QueueHarness h{config};
    ASSERT_TRUE(h.acc.startListening().has_value());

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_TRUE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().txfifo_count, 0u);

    const uint8_t reply[] = {0x51, 0x52, 0x53};
    ASSERT_TRUE(h.acc.write({reply, sizeof(reply)}).has_value());
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, sizeof(reply));
    EXPECT_TRUE(std::equal(std::begin(reply), std::end(reply), fakeHw().txfifo));

    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    EXPECT_EQ(h.acc.txStatus().underrun_count, 0u);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, StretchTimeoutFallsBackToConfiguredFill)
{
    auto config        = makeConfig();
    config.tx_underrun = lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(0), 0xE7);
    QueueHarness h{config};
    ASSERT_TRUE(h.acc.startListening().has_value());

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::all_of(fakeHw().txfifo, fakeHw().txfifo + fakeHw().txfifo_count,
                            [](uint8_t byte) { return byte == 0xE7; }));

    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    EXPECT_GT(h.acc.txStatus().underrun_count, 0u);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, RxBackpressureStillResumesTimedOutRepeatedStartRead)
{
    auto config        = makeConfig();
    config.tx_underrun = lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(0), 0xE7);
    QueueHarness h{config};
    ASSERT_TRUE(h.acc.startListening().has_value());

    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    for (size_t i = 0; i < 4; ++i) {
        std::fill(batch.begin(), batch.end(), static_cast<uint8_t>(i));
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    }
    ASSERT_EQ(h.acc.readable(), 128u);

    // Keep the repeated-start RX tail and read hold in one worker batch. The
    // full caller RX queue must retain the tail without blocking timeout fill.
    h.bus.testHoldQueuedWorkerSession();
    const uint8_t tail[] = {0xE1, 0xE2, 0xE3};
    primeRxFifo(tail);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true,
            I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_TRUE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().rxfifo_count, 0u);

    // A still-held worker session models the consumer being unable to drain.
    // Capture the real responder loop's first scheduler wait at its deadline.
    struct SchedulerWait {
        TickType_t ticks;
    };
    lhal_hostharness::onNotifyWait = [](TickType_t ticks) { throw SchedulerWait{ticks}; };
    auto task                      = lhal_hostharness::capturedTask();
    try {
        task.function(task.arg);
        ADD_FAILURE() << "worker exited before waiting";
    } catch (SchedulerWait wait) {
        EXPECT_GT(wait.ticks, 0u);
        EXPECT_LT(wait.ticks, portMAX_DELAY);
    }
    lhal_hostharness::onNotifyWait = nullptr;

    h.bus.testReleaseHeldQueuedWorkerSession();
    fireIsr(0, /*is_read=*/true);

    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::all_of(fakeHw().txfifo, fakeHw().txfifo + fakeHw().txfifo_count,
                            [](uint8_t byte) { return byte == 0xE7; }));

    std::array<uint8_t, 128> received{};
    auto read = h.acc.read({received.data(), received.size()});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, received.size());
    std::array<uint8_t, sizeof(tail)> received_tail{};
    read = h.acc.read({received_tail.data(), received_tail.size()});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, received_tail.size());
    EXPECT_TRUE(std::equal(received_tail.begin(), received_tail.end(), std::begin(tail)));

    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, StuckWorkerEndDeletesTaskDetachesAndKeepsBackendBroken)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(h.acc.startListening().has_value());
    h.bus.testHoldQueuedWorkerSession();
    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
    EXPECT_FALSE(h.acc.startListening().has_value());
    h.bus.testReleaseHeldQueuedWorkerSession();
    ASSERT_TRUE(h.bus.close().has_value());
    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, BeginRollbackStopsStuckWorkerAndDetaches)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    h.bus.testFailNextQueuedBeginWithHeldWorker();
    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
    h.bus.testReleaseHeldQueuedWorkerSession();
}

TEST(EspidfI2cSlaveQueuedHostHarness, NormalCloseDeletesResponderTaskExactlyOnce)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());
    EXPECT_TRUE(bus.testQueuedProducerTaskPresent());
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(bus.close().has_value());
    EXPECT_FALSE(bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
}

TEST(EspidfI2cSlaveQueuedHostHarness, StalledResponderTaskStopDoesNotDeleteAndQuarantinesUntilRetry)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(h.acc.startListening().has_value());
    h.bus.testHoldQueuedWorkerSession();
    h.bus.testStallResponderTaskStop(true);

    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_TRUE(h.bus.isBroken());

    h.bus.testReleaseHeldQueuedWorkerSession();

    auto failed_close = h.bus.close();
    ASSERT_FALSE(failed_close.has_value());
    EXPECT_EQ(failed_close.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_FALSE(h.acc.startListening().has_value());

    h.bus.testStallResponderTaskStop(false);
    ASSERT_TRUE(h.bus.close().has_value());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);

    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, BeginRollbackWithStalledResponderTaskDoesNotDeleteAndQuarantinesUntilRetry)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    h.bus.testFailNextQueuedBeginWithHeldWorker();
    h.bus.testStallResponderTaskStop(true);

    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_TRUE(h.bus.isBroken());

    h.bus.testReleaseHeldQueuedWorkerSession();
    auto failed_close = h.bus.close();
    ASSERT_FALSE(failed_close.has_value());
    EXPECT_EQ(failed_close.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);

    h.bus.testStallResponderTaskStop(false);
    ASSERT_TRUE(h.bus.close().has_value());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);

    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
}

TEST(EspidfI2cSlaveQueuedHostHarness, StopAndTxEmptyInSameSnapshotClearsStretchWithoutTxHold)
{
    QueueHarness h;
    const uint8_t reply[] = {0x51, 0x52, 0x53, 0x54};
    ASSERT_TRUE(h.acc.write({reply, sizeof(reply)}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_GE(fakeHw().txfifo_count, sizeof(reply));

    // Deliver STOP and a latched TX_EMPTY stretch in the same ISR snapshot.
    // STOP closes the transaction and resets TX FIFO; the stale TX_EMPTY must
    // release SCL rather than entering a TX hold with stretch masked.
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_TX_EMPTY);
    EXPECT_FALSE(fakeHw().stretch_active);
    EXPECT_NE(fakeHw().int_ena & I2C_SLAVE_STRETCH_INT_ENA_M, 0u);
    EXPECT_FALSE(h.bus.isBroken());
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, TxLoadDoesNotPopUntilStopAndSuffixIsRetained)
{
    QueueHarness h;
    const uint8_t reply[] = {0xA0, 0xA1, 0xA2, 0xA3};
    ASSERT_TRUE(h.acc.write({reply, sizeof(reply)}).has_value());
    auto begun = h.acc.startListening();
    ASSERT_TRUE(begun.has_value()) << lhal::v2::error::toString(begun.error());

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_EQ(h.acc.writable(), 128u - sizeof(reply));
    ASSERT_GE(fakeHw().txfifo_count, sizeof(reply));
    // Two bytes reached the master and the next byte moved into the shifter
    // before the early NACK. FIFO occupancy alone cannot confirm that third byte.
    fakeHw().txfifo_count = i2c_dev_t::kFifoLen - 3;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_EQ(h.acc.writable(), 126u);
    EXPECT_NE(fakeHw().int_ena & I2C_SLAVE_STRETCH_INT_ENA_M, 0u);

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_GE(fakeHw().txfifo_count, 2u);
    EXPECT_EQ(fakeHw().txfifo[0], 0xA2);
    EXPECT_EQ(fakeHw().txfifo[1], 0xA3);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, FillResumesNextReadAfterPendingStopBoundary)
{
    QueueHarness h;
    const uint8_t reply[] = {0xA0, 0xA1, 0xA2, 0xA3};
    ASSERT_TRUE(h.acc.write({reply, sizeof(reply)}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());

    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_GE(fakeHw().txfifo_count, sizeof(reply));

    // Keep the first read's STOP provenance pending while the next read
    // address arrives in the same ISR pass. prepareTx() is temporarily
    // Rejected while that boundary pauses the bridge; the hardware is already
    // stretching and must retain a logical address-read hold for the worker to
    // resume after it resolves the boundary.
    h.bus.testHoldQueuedWorkerSession();
    fakeHw().txfifo_count = i2c_dev_t::kFifoLen - 3;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true,
            I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_TRUE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().txfifo_count, 0u);

    h.bus.testReleaseHeldQueuedWorkerSession();
    fireIsr(0, /*is_read=*/true);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_GE(fakeHw().txfifo_count, 2u);
    EXPECT_EQ(fakeHw().txfifo[0], 0xA2);
    EXPECT_EQ(fakeHw().txfifo[1], 0xA3);

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, WriteStopDoesNotRepublishPendingReadBoundary)
{
    QueueHarness h;
    const uint8_t reply[] = {0xA0, 0xA1, 0xA2, 0xA3};
    ASSERT_TRUE(h.acc.write({reply, sizeof(reply)}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());

    // Hold the worker across two wire transactions to reproduce the delayed
    // worker scheduling window observed on CoreS3. The read STOP publishes the
    // sole TX provenance boundary; the following write STOP must not publish
    // another.
    h.bus.testHoldQueuedWorkerSession();
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_GE(fakeHw().txfifo_count, sizeof(reply));
    fakeHw().txfifo_count = i2c_dev_t::kFifoLen - 4;
    // A delayed hardware pass may report the read STOP together with the next
    // write address match. The ISR must retire the read boundary first, then
    // arm the write without inventing a second TX boundary for its STOP.
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/false,
            I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    const uint8_t wire[] = {0x31, 0x32, 0x33};
    primeRxFifo(wire);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    h.bus.testReleaseHeldQueuedWorkerSession();

    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    uint8_t received[sizeof(wire)]{};
    auto read = h.acc.read({received, sizeof(received)});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, sizeof(wire));
    EXPECT_TRUE(std::equal(std::begin(wire), std::end(wire), received));
}

TEST(EspidfI2cSlaveQueuedHostHarness, EndAccessDrainsResidualHardwareRx)
{
    QueueHarness h;
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
    EXPECT_EQ(fakeHw().int_ena & I2C_LL_INTR_MASK, 0u);
    const unsigned updates_before_begin = fakeHw().update_count;
    auto begun                          = h.acc.startListening();
    ASSERT_TRUE(begun.has_value()) << lhal::v2::error::toString(begun.error());
    EXPECT_GT(fakeHw().update_count, updates_before_begin);
    EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
    EXPECT_FALSE(fakeHw().slave_address_10bit);

    const uint8_t wire[] = {0x31, 0x32, 0x33};
    primeRxFifo(wire);
    const unsigned updates_before_end = fakeHw().update_count;
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_GT(fakeHw().update_count, updates_before_end);
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);

    uint8_t received[sizeof(wire)]{};
    auto read = h.acc.read({received, sizeof(received)});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, sizeof(wire));
    EXPECT_TRUE(std::equal(std::begin(wire), std::end(wire), received));
}

TEST(EspidfI2cSlaveQueuedHostHarness, EndAccessRxCommitFailureAccountsDroppedBytesAndBreaksAcceptance)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    const uint8_t wire[] = {0x41, 0x42, 0x43};
    primeRxFifo(wire);
    h.bus.testFailNextQueuedRxCommit();

    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, sizeof(wire));
    EXPECT_FALSE(h.acc.startListening().has_value());
}

TEST(EspidfI2cSlaveQueuedHostHarness, EndAccessHardStopsBusyWireAndKeepsBackendBroken)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    fakeHw().bus_busy = true;

    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(h.acc.isListening());
    EXPECT_FALSE(h.acc.startListening().has_value());

    // Keep the process-wide fake sane for the next test's fresh init.
    fakeHw().bus_busy = false;
}

TEST(EspidfI2cSlaveQueuedHostHarness, StopTailUsesReservedSpaceAndNextWriteWaitsForAdmission)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    std::array<uint8_t, 8 * i2c_dev_t::kFifoLen> expected{};

    // Four batches fill the caller RX queue. The next three occupy the bridge
    // while its final HW-FIFO-sized slot and one event remain reserved for the
    // transaction tail.
    for (size_t i = 0; i < 7; ++i) {
        for (size_t j = 0; j < batch.size(); ++j) {
            batch[j]                       = static_cast<uint8_t>(i * batch.size() + j);
            expected[i * batch.size() + j] = batch[j];
        }
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    }
    EXPECT_EQ(h.acc.readable(), 128u);

    // STOP consumes the reserved slot. No byte is dropped and the endpoint
    // remains live even though both caller and bridge queues are now full.
    for (size_t j = 0; j < batch.size(); ++j) {
        batch[j]                       = static_cast<uint8_t>(7 * batch.size() + j);
        expected[7 * batch.size() + j] = batch[j];
    }
    primeRxFifo(batch);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, false);
    EXPECT_EQ(fakeHw().rxfifo_count, 0u);
    EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
    EXPECT_FALSE(fakeHw().slave_address_10bit);
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, 0u);

    // A new write address is already physically stretching. With no fresh tail
    // reserve it must remain held until the consumer drains the caller queue.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, false, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_TRUE(fakeHw().stretch_active);

    std::array<uint8_t, 128> first{};
    auto first_read = h.acc.read({first.data(), first.size()});
    ASSERT_TRUE(first_read.has_value());
    ASSERT_EQ(*first_read, first.size());
    EXPECT_TRUE(std::equal(first.begin(), first.end(), expected.begin()));
    EXPECT_FALSE(fakeHw().stretch_active);

    std::array<uint8_t, 128> second{};
    auto second_read = h.acc.read({second.data(), second.size()});
    ASSERT_TRUE(second_read.has_value());
    ASSERT_EQ(*second_read, second.size());
    EXPECT_TRUE(std::equal(second.begin(), second.end(), expected.begin() + first.size()));
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, 0u);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, RepeatedWriteAddressWaitsForPriorTailAndFreshReserve)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    constexpr size_t kExpectedSize = 7 * i2c_dev_t::kFifoLen + 3;
    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    std::array<uint8_t, kExpectedSize> expected{};

    for (size_t i = 0; i < 7; ++i) {
        for (size_t j = 0; j < batch.size(); ++j) {
            batch[j]                       = static_cast<uint8_t>(i * batch.size() + j);
            expected[i * batch.size() + j] = batch[j];
        }
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    }
    EXPECT_EQ(h.acc.readable(), 128u);

    const uint8_t tail[] = {0xE1, 0xE2, 0xE3};
    std::copy(std::begin(tail), std::end(tail), expected.end() - sizeof(tail));
    primeRxFifo(tail);
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, false, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_TRUE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().rxfifo_count, sizeof(tail));

    std::array<uint8_t, 128> first{};
    auto first_read = h.acc.read({first.data(), first.size()});
    ASSERT_TRUE(first_read.has_value());
    ASSERT_EQ(*first_read, first.size());
    EXPECT_TRUE(std::equal(first.begin(), first.end(), expected.begin()));
    EXPECT_FALSE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().rxfifo_count, 0u);

    std::array<uint8_t, 3 * i2c_dev_t::kFifoLen> second{};
    auto second_read = h.acc.read({second.data(), second.size()});
    ASSERT_TRUE(second_read.has_value());
    ASSERT_EQ(*second_read, second.size());
    EXPECT_TRUE(std::equal(second.begin(), second.end(), expected.begin() + first.size()));

    std::array<uint8_t, 3> third{};
    auto third_read = h.acc.read({third.data(), third.size()});
    ASSERT_TRUE(third_read.has_value());
    ASSERT_EQ(*third_read, third.size());
    EXPECT_TRUE(std::equal(third.begin(), third.end(), expected.begin() + first.size() + second.size()));
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, 0u);

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, false);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveQueuedHostHarness, CombinedRxWatermarkAndRepeatedReadDoesNotLeaveRxHold)
{
    auto config        = makeConfig();
    config.tx_underrun = lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(100));
    QueueHarness h{config};

    std::array<uint8_t, 2 * i2c_dev_t::kFifoLen> reply{};
    std::iota(reply.begin(), reply.end(), uint8_t{0x80});
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());

    constexpr size_t kExpectedSize = 7 * i2c_dev_t::kFifoLen + 3;
    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    std::array<uint8_t, kExpectedSize> expected{};
    for (size_t i = 0; i < 7; ++i) {
        for (size_t j = 0; j < batch.size(); ++j) {
            batch[j]                       = static_cast<uint8_t>(i * batch.size() + j);
            expected[i * batch.size() + j] = batch[j];
        }
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    }
    EXPECT_EQ(h.acc.readable(), 128u);

    const uint8_t tail[] = {0xE1, 0xE2, 0xE3};
    std::copy(std::begin(tail), std::end(tail), expected.end() - sizeof(tail));
    primeRxFifo(tail);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M | I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);

    EXPECT_FALSE(fakeHw().stretch_active);
    EXPECT_EQ(fakeHw().rxfifo_count, 0u);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(reply.begin(), reply.begin() + i2c_dev_t::kFifoLen, fakeHw().txfifo));
    EXPECT_NE(fakeHw().int_ena & I2C_RXFIFO_WM_INT_ENA_M, 0u);
    EXPECT_NE(fakeHw().int_ena & I2C_SLAVE_STRETCH_INT_ENA_M, 0u);

    std::array<uint8_t, 128> first{};
    auto first_read = h.acc.read({first.data(), first.size()});
    ASSERT_TRUE(first_read.has_value());
    ASSERT_EQ(*first_read, first.size());
    EXPECT_TRUE(std::equal(first.begin(), first.end(), expected.begin()));

    fakeHw().txfifo_count = 0;
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, true, I2C_SLAVE_STRETCH_CAUSE_TX_EMPTY);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(reply.begin() + i2c_dev_t::kFifoLen, reply.end(), fakeHw().txfifo));

    std::array<uint8_t, kExpectedSize - 128> second{};
    auto second_read = h.acc.read({second.data(), second.size()});
    ASSERT_TRUE(second_read.has_value());
    ASSERT_EQ(*second_read, second.size());
    EXPECT_TRUE(std::equal(second.begin(), second.end(), expected.begin() + first.size()));
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, 0u);

    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveHostHarness, InitRejectsNonSentinelNegativeAndOutOfRangeController)
{
    // Only -1 is the "backend default port" sentinel; every other negative
    // value is a corrupted / miscomputed index. An index at or beyond the
    // chip's HP port count (127 exceeds every chip's) is likewise rejected
    // before any hardware state is touched.
    SlaveBus_espidf bus;
    auto cfg       = makeConfig();
    cfg.controller = -2;
    auto r         = bus.init(cfg);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);

    cfg.controller = 127;
    r              = bus.init(cfg);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(EspidfI2cSlaveHostHarness, InitRejectsUnknownTxUnderrunPolicy)
{
    SlaveBus_espidf bus;
    auto cfg             = makeConfig();
    cfg.tx_underrun.mode = static_cast<lhal::v2::i2c::TxUnderrun>(0xFF);
    const auto result    = bus.init(cfg);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(EspidfI2cSlaveHostHarness, ForcedCloseCompletesCleanupAndAllowsReinit)
{
    using lhal_hostharness::I2cClockEvent;
    lhal_hostharness::resetI2cClockTrace();

    SlaveBus_espidf bus;
    auto init = bus.init(makeConfig());
    ASSERT_TRUE(init.has_value()) << lhal::v2::error::toString(init.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));

    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable}));

    auto reinit = bus.init(makeConfig());
    ASSERT_TRUE(reinit.has_value());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable,
                                          I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));
}

TEST(EspidfI2cSlaveHostHarness, SuccessfulCloseDisablesClocksInReverseOrder)
{
    using lhal_hostharness::I2cClockEvent;
    lhal_hostharness::resetI2cClockTrace();

    SlaveBus_espidf bus;
    auto init = bus.init(makeConfig());
    ASSERT_TRUE(init.has_value()) << lhal::v2::error::toString(init.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));

    lhal_hostharness::runCreatedTaskOnNextDelay();
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << lhal::v2::error::toString(closed.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable}));
}

// ---------------------------------------------------------------------------
// 38bf837d: a write-direction ISR pass must disable the level-type
// TXFIFO_WM source outright, not spin re-entering the ISR (the storm
// brake). Reproduces a stale TXFIFO_WM left armed from a read whose STOP
// teardown was skipped.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveHostHarness, TxfifoWmStormBrakeDisablesOnStaleWriteDirection)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());

    fakeHw().int_ena |= I2C_TXFIFO_WM_INT_ENA_M;
    fireIsr(I2C_TXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    EXPECT_EQ(fakeHw().int_ena & I2C_TXFIFO_WM_INT_ENA_M, 0u)
        << "a write-direction pass must disable TXFIFO_WM, or the level-type source spins the ISR forever";
}

// ===========================================================================
// ISR register-map fast path on the LL flavor (the engine shared with BE, see
// the backend's shared-engine block comment). Unlike BE, the LL engine keeps
// the TX FIFO EMPTY between transactions and composes the reply under the
// read's ADDRESS_MATCH stretch: real silicon does not stretch a read whose TX
// FIFO already holds data, so a between-transaction prefill would stream
// STALE bytes before the ISR can recompose (observed as a hardware sweep
// failure -- the fake cannot model that no-stretch streaming, which is why
// these tests pin the empty-between-transactions invariant itself). The hold
// machine is never
// entered while bound -- observable as the stretch / RX-water-mark interrupt
// enables never being masked.
// ===========================================================================

namespace {

struct RegMapHarness {
    uint8_t reg_file[256] = {};
    SlaveBus_espidf bus;
    std::unique_ptr<lhal::v2::i2c::SlaveRegMapAccessor> acc;

    RegMapHarness()
    {
        for (int i = 0; i < 256; ++i) {
            reg_file[i] = static_cast<uint8_t>(i);
        }
        auto r = bus.init(makeConfig());
        if (!r.has_value()) {
            ADD_FAILURE() << "bus.init failed: err=" << lhal::v2::error::toString(r.error());
        }
        acc = std::make_unique<lhal::v2::i2c::SlaveRegMapAccessor>(bus, DataSpan{reg_file, sizeof(reg_file)});
    }
};

}  // namespace

TEST(EspidfI2cSlaveLlRegMapHostHarness, PureReadComposesUnderAddressMatchStretchAndReleases)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());

    // beginAccess does NOT prime on LL (empty-between-transactions invariant).
    // Force the empty precondition rather than asserting it, then a pure read:
    // the reply composes from pointer 0 under the ADDRESS_MATCH stretch and
    // the stretch is released in the same ISR pass. No hold: the stretch
    // interrupt stays enabled (enterTxHoldFromIsrLocked would have masked it)
    // and the proactive TX water mark is armed for the read.
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active) << "regmap must release the stretch in the same ISR pass";
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x00) << "composed from the persisted pointer (0 after construction)";
    EXPECT_NE(fakeHw().int_ena & I2C_SLAVE_STRETCH_INT_ENA_M, 0u) << "no hold: the stretch intr stays enabled";
    EXPECT_NE(fakeHw().int_ena & I2C_TXFIFO_WM_INT_ENA_M, 0u) << "the proactive top-up is armed for the read";

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, ComposesReplyBeforeApplyingSameTransactionData)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());
    ASSERT_EQ(h.reg_file[0x10], 0x10);
    fakeHw().txfifo_count = 0;

    // Master wrote [0x10, 0xAA] and issued the repeated-START read: on LL the
    // pointer byte is typically still in the RX FIFO when the read phase's
    // ADDRESS_MATCH stretch fires (the FIFO/2 RX watermark does not trip for
    // two bytes). The drain inside this pass captures the pointer, composes
    // the PRE-write reply, then applies the data byte without recomposing.
    primeRxFifo(std::vector<uint8_t>{0x10, 0xAA});
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);

    EXPECT_FALSE(fakeHw().stretch_active);
    EXPECT_EQ(h.reg_file[0x10], 0xAA) << "the data byte must still land in the backing store";
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x10) << "pre-write compose: the reply may not observe the data byte";

    // STOP: the FIFO is reset and stays EMPTY (no between-transaction
    // prefill on LL -- a prefilled read would not stretch on real silicon).
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    EXPECT_EQ(fakeHw().txfifo_count, 0u) << "empty between transactions";

    // The next pure read composes fresh from the persisted pointer and now
    // sees the post-write value.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0xAA) << "a follow-up transaction reads the post-write value";

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, TxEmptyContinuationRefillsFromRegMapAndReleases)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());
    fakeHw().txfifo_count = 0;

    // Pointer-write transaction: the STOP drain captures the pointer; the
    // FIFO is left empty by the STOP teardown.
    primeRxFifo(std::vector<uint8_t>{0x30});
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(fakeHw().txfifo_count, 0u);

    // Pure read: composes the first window under the ADDRESS_MATCH stretch,
    // then the master drains it all and the TX_EMPTY stretch continuation
    // must refill the next auto-increment window and release inside the ISR
    // (the register map always has a next byte).
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x30);
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_TX_EMPTY);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], static_cast<uint8_t>(0x30 + i2c_dev_t::kFifoLen))
        << "the continuation keeps auto-incrementing where the first window left off";

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, RxFullDrainsToBackingStoreAndReleasesWithoutHold)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());

    // A long write burst filled the RX FIFO: [pointer=0x40][data...].
    std::vector<uint8_t> burst;
    burst.push_back(0x40);
    for (size_t i = 1; i < i2c_dev_t::kFifoLen; ++i) {
        burst.push_back(0x77);
    }
    primeRxFifo(burst);
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/false, I2C_SLAVE_STRETCH_CAUSE_RX_FULL);

    EXPECT_FALSE(fakeHw().stretch_active) << "regmap drains to the store and releases -- no back-pressure hold";
    EXPECT_NE(fakeHw().int_ena & I2C_RXFIFO_WM_INT_ENA_M, 0u) << "no hold: the RX water mark stays enabled";
    EXPECT_EQ(h.reg_file[0x40], 0x77);
    EXPECT_EQ(h.reg_file[0x40 + static_cast<int>(i2c_dev_t::kFifoLen) - 2], 0x77);
    EXPECT_EQ(h.reg_file[0x40 + static_cast<int>(i2c_dev_t::kFifoLen) - 1],
              static_cast<uint8_t>(0x40 + i2c_dev_t::kFifoLen - 1))
        << "exactly kFifoLen-1 data bytes were applied";

    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

// Reinit no longer preserves a "standalone" fast path (there is none -- the
// engine only binds inside an Access, see SlaveRegMapAccessor::beginAccess).
// What must survive is the ACCESSOR ITSELF: after an Access ends, the bus
// closes/reinits, and the same accessor opens a fresh Access, the engine
// rebinds and starts a clean pointer phase (no leftover per-transaction
// parser state from the pre-close Access).
TEST(EspidfI2cSlaveLlRegMapHostHarness, BeginAccessRecoversAfterBusCloseAndReinit)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());

    // Drain a pointer byte with no STOP: the Access ends mid-transaction,
    // with pointer_received latched on the binding.
    primeRxFifo(std::vector<uint8_t>{0x33});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.acc->pointer(), 0x33);

    // endAccess unbinds; only then can close() acquire the bus lock (a live
    // Access holds it for the whole beginAccess..endAccess span).
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    auto closed = h.bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << lhal::v2::error::toString(closed.error());
    auto reinitialized = h.bus.init(makeConfig());
    ASSERT_TRUE(reinitialized.has_value()) << "err=" << lhal::v2::error::toString(reinitialized.error());

    // The same accessor rebinds on a fresh beginAccess and starts a FRESH
    // pointer phase: the first post-reinit write byte is parsed as a new
    // pointer, not data at the stale pointer+offset (which would corrupt
    // reg_file[0x33..0x34]).
    ASSERT_TRUE(h.acc->startListening().has_value());
    primeRxFifo(std::vector<uint8_t>{0x24, 0xA5});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.reg_file[0x24], 0xA5) << "first byte must be parsed as the new pointer";
    EXPECT_EQ(h.reg_file[0x33], 0x33) << "no data write at the stale pointer";
    EXPECT_EQ(h.reg_file[0x34], 0x34) << "no auto-increment write after the stale pointer";

    // A pure read composes from the new pointer under the ADDRESS_MATCH
    // stretch. No between-transaction prefill happens on LL.
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0xA5) << "composed from the pointer written after reinit";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, OwnedBindingDispatchesBeginToRegMapLifecycle)
{
    QueueHarness h;
    std::array<uint8_t, 256> registers{};
    for (size_t i = 0; i < 256u; ++i) {
        registers[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {registers.data(), registers.size()};
    ASSERT_TRUE(h.bus.bindIsrRegMap(&h.acc, &binding).has_value());

    // The bound accessor's beginAccess dispatches to the regmap lifecycle:
    // armed at the real address with the TX FIFO left EMPTY (LL composes
    // under the read's ADDRESS_MATCH stretch), no worker/bridge involved.
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
    EXPECT_FALSE(fakeHw().slave_address_10bit);
    EXPECT_EQ(fakeHw().txfifo_count, 0u) << "empty at begin: LL composes under stretch";

    // A pure read inside the Access composes and releases in the ISR.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x00);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);

    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
    h.bus.unbindIsrRegMap(&binding);
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, RegMapAccessorBindsInsideItsOwnAccess)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());  // Parked until an Access arms.
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);

    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveRegMapAccessor acc{bus, DataSpan{reg_file, sizeof(reg_file)}};
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu) << "the construction bind must not arm the comparator";

    ASSERT_TRUE(acc.startListening().has_value());
    EXPECT_TRUE(acc.isListening());
    EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
    EXPECT_EQ(fakeHw().txfifo_count, 0u) << "LL leaves the FIFO empty at begin (composes under stretch)";

    // A pure read inside the Access composes under the stretch and releases.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x00);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);

    ASSERT_TRUE(acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_FALSE(acc.isListening());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, CapabilitiesDeclareBackPressureAndIsrRegMap)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());
    auto caps = bus.capabilities();
    EXPECT_TRUE(caps.supports(lhal::v2::bus::BusFeature::SlaveRxBackPressure))
        << "LL guarantees lossless RX via the RX_FULL stretch hold";
    EXPECT_TRUE(caps.supports(lhal::v2::bus::BusFeature::IsrRegMap));
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, RegMapBindingIsRejectedDuringQueuedAccess)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());

    std::array<uint8_t, 16> file{};
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {file.data(), file.size()};
    auto bound       = h.bus.bindIsrRegMap(nullptr, &binding);
    ASSERT_FALSE(bound.has_value());
    EXPECT_EQ(bound.error(), lhal::v2::error::error_t::INVALID_STATE);

    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding).has_value());
    h.bus.unbindIsrRegMap(&binding);
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, ForeignBindingRefusesByteQueueBegin)
{
    QueueHarness h;
    std::array<uint8_t, 16> file{};
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {file.data(), file.size()};
    ASSERT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding).has_value());  // standalone: foreign to h.acc

    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::INVALID_STATE);

    h.bus.unbindIsrRegMap(&binding);
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, SplitReadAfterStopUsesPersistedPointer)
{
    RegMapHarness h;
    ASSERT_TRUE(h.acc->startListening().has_value());
    fakeHw().txfifo_count = 0;
    primeRxFifo(std::vector<uint8_t>{0x55});
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP drains the pointer write
    EXPECT_EQ(fakeHw().txfifo_count, 0u) << "empty between transactions";

    // Separate pure-read transaction with NO new RX: the reply composes under
    // the ADDRESS_MATCH stretch from the persisted pointer.
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    EXPECT_FALSE(fakeHw().stretch_active);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x55);

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, DestructorEndsALiveRegMapAccess)
{
    QueueHarness h;  // The Access lifecycle arms and parks the comparator.
    uint8_t reg_file[32] = {};
    {
        lhal::v2::i2c::SlaveRegMapAccessor acc{h.bus, DataSpan{reg_file, sizeof(reg_file)}};
        ASSERT_TRUE(acc.startListening().has_value());
        EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
        // Destroyed while inAccess(): the destructor must END the Access, not
        // just unbind -- otherwise the comparator stays armed with a lifecycle
        // nobody can exit and the bus access lock is never released.
    }
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu) << "the destructor must park the comparator (endAccess ran)";
    EXPECT_TRUE(fakeHw().slave_address_10bit);

    // The byte-queue lifecycle must be fully usable afterwards.
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveLlRegMapHostHarness, PointerReportsWireValueBetweenAccesses)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveRegMapAccessor acc{bus, DataSpan{reg_file, sizeof(reg_file)}};

    ASSERT_TRUE(acc.startListening().has_value());
    // The master writes register pointer 0x55 (then STOP) during the Access.
    primeRxFifo(std::vector<uint8_t>{0x55});
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    ASSERT_TRUE(acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());

    // Between Accesses the accessor still reports the WIRE pointer (SPLIT-read
    // contract): the engine's persisted pointer is carried back at endAccess.
    EXPECT_EQ(acc.pointer(), 0x55);

    // And the next Access re-arms from that same persisted pointer.
    ASSERT_TRUE(acc.startListening().has_value());
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_SLAVE_STRETCH_INT_ENA_M, /*is_read=*/true, I2C_SLAVE_STRETCH_CAUSE_ADDRESS_MATCH);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x55) << "the pure read serves from the persisted pointer";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);
    ASSERT_TRUE(acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveHostHarness, ControllerIdTracksActivePortAcrossInitAndClose)
{
    SlaveBus_espidf bus;
    EXPECT_EQ(bus.controllerId(), -1);

    auto cfg       = makeConfig();
    cfg.controller = -1;
    auto init_res  = bus.init(cfg);
    ASSERT_TRUE(init_res.has_value()) << lhal::v2::error::toString(init_res.error());
    EXPECT_EQ(bus.controllerId(), 0);

    auto close_res = bus.close();
    ASSERT_TRUE(close_res.has_value()) << lhal::v2::error::toString(close_res.error());
    EXPECT_EQ(bus.controllerId(), -1);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
