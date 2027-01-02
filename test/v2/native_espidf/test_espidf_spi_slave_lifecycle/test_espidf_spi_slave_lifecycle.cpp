// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <lhal/lhal_config.hpp>
#define ESP_PLATFORM 1
#include "lhal/v2/hal/memory/allocator.hpp"
#undef ESP_PLATFORM

#include <LovyanHAL.hpp>

#include "lhal/v2/hal/bus/bus.inl"
#include "lhal/v2/hal/data/ring.inl"
#include "lhal/v2/hal/data/stream.inl"
#include "lhal/v2/hal/service/service.inl"
#include "lhal/v2/hal/spi/slave.inl"
#include "lhal/v2/variants/frameworks/espidf/hal/spi/slave.inl"

#include <driver/gpio.h>
#include <driver/spi_slave.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <thread>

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

using namespace lhal::v2;

spi::SlaveBusConfig busConfig()
{
    spi::SlaveBusConfig config;
    config.pin_clk  = 1;
    config.pin_mosi = 2;
    config.pin_miso = 3;
    config.pin_cs   = 4;
    return config;
}

spi::SlaveAccessConfig byteConfig(uint32_t transaction_bytes = 4)
{
    spi::SlaveAccessConfig config;
    config.transaction_bytes = transaction_bytes;
    config.tx_mode           = slave::QueueMode::Byte;
    config.rx_mode           = slave::QueueMode::Byte;
    return config;
}

struct Harness {
    spi::SpiSlaveBus_espidf bus;
    slave::StaticSlaveQueueStorage<64, 64, 4, 4> storage;
    spi::SpiSlaveAccessor accessor;

    explicit Harness(const spi::SlaveAccessConfig& config = byteConfig())
        : accessor{bus, storage.tx(), storage.rx(), config}
    {
        lhal_hostharness::resetSpiSlave();
        lhal_hostharness::spiCsLevel = 1;
        auto initialized             = bus.init(busConfig());
        if (!initialized.has_value()) {
            ADD_FAILURE() << error::toString(initialized.error());
        }
    }
};

void expectBegin(Harness& harness, uint32_t timeout_ms = 1000)
{
    (void)timeout_ms;
    auto begun = harness.accessor.startListening();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
}

}  // namespace

TEST(EspidfSpiSlaveLifecycle, BounceGrowsOnlyWhenRequired)
{
    const auto before = lhal_hostharness::alignedHeapAllocations;
    Harness harness{byteConfig(4)};
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, before);
    for (auto size : {4u, 129u, 17u}) {
        auto cfg = harness.accessor.setConfig(byteConfig(size));
        ASSERT_TRUE(cfg.has_value()) << error::toString(cfg.error());
        expectBegin(harness);
        EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, before + (size == 4 ? 2u : 4u));
        ASSERT_TRUE(harness.accessor.stopListening(bus::WaitFor::ms(100)).completed());
    }
}
TEST(EspidfSpiSlaveLifecycle, PaddedDescriptorDoesNotExtendPublicFrame)
{
    Harness harness{byteConfig(17)};
    expectBegin(harness);
    auto& driver = lhal_hostharness::fakeSpiSlave();
    {
        std::lock_guard<std::mutex> lock(driver.mutex);
        ASSERT_NE(driver.queued, nullptr);
        EXPECT_EQ(driver.queued->length, 64u * 8);
        const auto* tx = static_cast<const uint8_t*>(driver.queued->tx_buffer);
        EXPECT_TRUE(std::all_of(tx + 17, tx + 64, [](uint8_t v) { return v == busConfig().tx_fill_byte; }));
    }
    std::array<uint8_t, 64> rx{};
    ASSERT_TRUE(lhal_hostharness::completeSpiTransaction(rx.data(), rx.size()));
    ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
    EXPECT_EQ(harness.accessor.readable(), 17u);
    EXPECT_TRUE(harness.accessor.stopListening(bus::WaitFor::ms(100)).completed());
}

TEST(EspidfSpiSlaveLifecycle, UnclockedQueuedAndInstalledFramesReleaseDmaStorage)
{
    for (bool installed : {false, true}) {
        const auto allocations = lhal_hostharness::alignedHeapAllocations;
        const auto frees       = lhal_hostharness::heapFrees;
        {
            Harness harness{byteConfig(17)};
            expectBegin(harness);
            if (installed) {
                auto& driver = lhal_hostharness::fakeSpiSlave();
                std::lock_guard<std::mutex> lock(driver.mutex);
                driver.installed = driver.queued;
                driver.queued    = nullptr;
            }
            EXPECT_TRUE(harness.accessor.stopListening(bus::WaitFor::ms(100)).completed());
            EXPECT_EQ(lhal_hostharness::fakeSpiSlave().free_count, 1u);
        }
        EXPECT_EQ(lhal_hostharness::alignedHeapAllocations - allocations, 2u);
        EXPECT_EQ(lhal_hostharness::heapFrees - frees, 2u);
    }
}

TEST(EspidfSpiSlaveLifecycle, InitRejectsInvalidModeAndBitOrder)
{
    lhal_hostharness::resetSpiSlave();
    spi::SpiSlaveBus_espidf bus;
    for (const auto& invalid :
         {busConfig().setSpiMode(static_cast<spi::Mode>(4)), busConfig().setBitOrder(static_cast<spi::BitOrder>(2))}) {
        auto initialized = bus.init(invalid);
        ASSERT_FALSE(initialized.has_value());
        EXPECT_EQ(initialized.error(), error::error_t::INVALID_ARGUMENT);
    }
    auto initialized = bus.init(busConfig());
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
}

TEST(EspidfSpiSlaveLifecycle, OmittedWaitAllowsDelayedWorkerStart)
{
    Harness harness;
    // The first queue submission can only start after begin yields to the worker.
    lhal_hostharness::deferNextCreatedTaskUntilYield();
    auto begun = harness.accessor.startListening();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    EXPECT_TRUE(lhal_hostharness::waitForQueuedTransaction());

    auto ended = harness.accessor.stopListening(bus::WaitFor::ms(1000));
    ASSERT_TRUE(ended.completed()) << error::toString(ended.operation());
}

TEST(EspidfSpiSlaveLifecycle, StartListeningWaitsForDeferredWorkerWithBackendBudget)
{
    Harness harness;
    lhal_hostharness::deferNextCreatedTaskUntilYield();
    auto begun = harness.accessor.startListening();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    EXPECT_TRUE(harness.accessor.isListening());
    ASSERT_TRUE(harness.accessor.stopListening(bus::WaitFor::ms(0)).completed());
}

TEST(EspidfSpiSlaveLifecycle, ByteTransferCompletesAndGracefulEndRegresses)
{
    Harness harness;
    const std::array<uint8_t, 3> tx{0x10, 0x11, 0x12};
    ASSERT_TRUE(harness.accessor.write({tx.data(), tx.size()}).has_value());
    expectBegin(harness);

    const std::array<uint8_t, 4> rx{0x21, 0x22, 0x23, 0x24};
    ASSERT_TRUE(lhal_hostharness::completeSpiTransaction(rx.data(), rx.size()));
    ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
    EXPECT_EQ(harness.accessor.writable(), 64u);
    EXPECT_EQ(harness.accessor.readable(), rx.size());

    std::array<uint8_t, 4> observed{};
    auto read = harness.accessor.read({observed.data(), observed.size()});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, rx.size());
    EXPECT_EQ(observed, rx);
    EXPECT_TRUE(harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(1000)).completed());
    EXPECT_FALSE(harness.accessor.isListening());
}

TEST(EspidfSpiSlaveLifecycle, FrameTransferPreservesFrameBoundaryAndReportsTruncation)
{
    auto config    = byteConfig(3);
    config.tx_mode = slave::QueueMode::Frame;
    config.rx_mode = slave::QueueMode::Frame;
    Harness harness{config};

    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    auto reservation = harness.accessor.txFrames().reserveFrame(tx.size());
    ASSERT_TRUE(reservation.has_value());
    std::copy(tx.begin(), tx.end(), reservation->first.data);
    ASSERT_TRUE(harness.accessor.txFrames().commitFrame(*reservation, {}).has_value());
    expectBegin(harness);

    const std::array<uint8_t, 3> rx{7, 8, 9};
    ASSERT_TRUE(lhal_hostharness::completeSpiTransaction(rx.data(), rx.size()));
    ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
    EXPECT_NE(static_cast<uint32_t>(harness.accessor.txStatus().sticky_events), 0u);
    auto frame = harness.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value());
    EXPECT_EQ(frame->first.size + frame->second.size, rx.size());
    EXPECT_TRUE(harness.accessor.rxFrames().popFrame().has_value());
    EXPECT_TRUE(harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(1000)).completed());
}

TEST(EspidfSpiSlaveLifecycle, InFlightTimeoutDefersDriverCleanupUntilCsIsIdle)
{
    Harness harness;
    expectBegin(harness);
    lhal_hostharness::spiCsLevel = 0;

    auto ended = harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    EXPECT_EQ(ended.endingError(), error::error_t::UNSUPPORTED);
    EXPECT_TRUE(harness.bus.isBroken());
    EXPECT_FALSE(harness.accessor.isListening());
    EXPECT_EQ(lhal_hostharness::fakeSpiSlave().disable_count, 1u);
    EXPECT_EQ(lhal_hostharness::fakeSpiSlave().reset_count, 0u);
    EXPECT_EQ(lhal_hostharness::fakeSpiSlave().free_count, 0u);
    auto blocked = harness.accessor.startListening();
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::INVALID_STATE);

    auto first_close = harness.bus.close();
    ASSERT_FALSE(first_close.has_value());
    EXPECT_EQ(first_close.error(), error::error_t::UNSUPPORTED);
    lhal_hostharness::spiCsLevel = 1;
    ASSERT_TRUE(harness.bus.close().has_value());
    ASSERT_TRUE(harness.bus.init(busConfig()).has_value());
    ASSERT_TRUE(harness.accessor.startListening().has_value());
    ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
    ASSERT_TRUE(harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(1000)).completed());
}

TEST(EspidfSpiSlaveLifecycle, LateCallbackAfterAccessorDestructionDoesNotTouchCallerStorage)
{
    lhal_hostharness::resetSpiSlave();
    lhal_hostharness::spiCsLevel = 0;
    spi::SpiSlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    {
        slave::StaticSlaveQueueStorage<64, 64, 4, 4> storage;
        auto accessor = std::make_unique<spi::SpiSlaveAccessor>(bus, storage.tx(), storage.rx(), byteConfig());
        ASSERT_TRUE(accessor->startListening().has_value());
        ASSERT_TRUE(lhal_hostharness::waitForQueuedTransaction());
        auto ended = accessor->stopListening(lhal::v2::bus::WaitFor::ms(0));
        ASSERT_FALSE(ended.completed());
        EXPECT_EQ(ended.operation(), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
        EXPECT_EQ(ended.endingError(), error::error_t::UNSUPPORTED);
    }

    const std::array<uint8_t, 4> rx{9, 8, 7, 6};
    EXPECT_TRUE(lhal_hostharness::completeSpiTransaction(rx.data(), rx.size()));
    lhal_hostharness::spiCsLevel = 1;
    EXPECT_TRUE(bus.close().has_value());
}

TEST(EspidfSpiSlaveLifecycle, PendingSdkQueueCanOutliveCallerStorage)
{
    lhal_hostharness::resetSpiSlave();
    lhal_hostharness::spiCsLevel = 1;
    spi::SpiSlaveBus_espidf bus;
    auto initialized = bus.init(busConfig());
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    lhal_hostharness::fakeSpiSlave().hold_queue = true;
    {
        slave::StaticSlaveQueueStorage<64, 64, 4, 4> storage;
        spi::SpiSlaveAccessor accessor{bus, storage.tx(), storage.rx(), byteConfig()};
        auto started = accessor.startListening();
        EXPECT_FALSE(started.has_value());
        EXPECT_TRUE(bus.isBroken());
    }
    lhal_hostharness::releaseHeldQueue();
    auto closed = bus.close();
    EXPECT_TRUE(closed.has_value()) << error::toString(closed.error());
}

TEST(EspidfSpiSlaveLifecycle, BeginQueueTimeoutUsesAbortCleanupAndDetachesCaller)
{
    Harness harness;
    // The public wait only controls acquisition. Time out the worker's first
    // queue operation to exercise startup abort without inventing an interval.
    lhal_hostharness::fakeSpiSlave().timeout_queue = true;
    auto begun                                     = harness.accessor.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(harness.accessor.isListening());
    EXPECT_EQ(lhal_hostharness::fakeSpiSlave().free_count, 1u);
    EXPECT_FALSE(lhal_hostharness::fireRetiredCallback());
    EXPECT_EQ(lhal_hostharness::fakeSpiSlave().retired, nullptr);
}

TEST(EspidfSpiSlaveLifecycle, CallbackRacingDeadlineLeavesNoLiveCallerPath)
{
    Harness harness;
    expectBegin(harness);
    lhal_hostharness::spiCsLevel = 0;
    const std::array<uint8_t, 4> rx{1, 2, 3, 4};
    std::thread completion([&] { (void)lhal_hostharness::completeSpiTransaction(rx.data(), rx.size()); });
    auto ended = harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    completion.join();
    EXPECT_FALSE(harness.accessor.isListening());
    if (!ended.completed()) {
        EXPECT_EQ(ended.operation(), error::error_t::TIMEOUT_ERROR);
    }
    (void)lhal_hostharness::fireRetiredCallback();
    lhal_hostharness::spiCsLevel = 1;
    EXPECT_TRUE(harness.bus.close().has_value());
}

TEST(EspidfSpiSlaveLifecycle, DriverFreeFailureStillDetachesAndCloseRetryRecoversWithoutHang)
{
    Harness harness;
    expectBegin(harness);
    lhal_hostharness::spiCsLevel               = 1;
    lhal_hostharness::fakeSpiSlave().fail_free = true;

    auto ended = harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(ended.operation(), error::error_t::OK);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    EXPECT_EQ(ended.endingError(), error::error_t::INVALID_STATE);
    EXPECT_TRUE(harness.bus.isBroken());
    EXPECT_FALSE(harness.accessor.isListening());
    EXPECT_TRUE(lhal_hostharness::fireRetiredCallback());
    EXPECT_EQ(harness.accessor.readable(), 0u);

    auto first_close = harness.bus.close();
    ASSERT_FALSE(first_close.has_value());
    EXPECT_EQ(first_close.error(), error::error_t::INVALID_STATE);

    lhal_hostharness::fakeSpiSlave().fail_free = false;
    const auto started                         = std::chrono::steady_clock::now();
    EXPECT_TRUE(harness.bus.close().has_value());
    EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::seconds(1));
}

TEST(EspidfSpiSlaveLifecycle, StopListeningWithWaitForeverExitsPromptlyWhenCsRises)
{
    Harness harness;
    expectBegin(harness);
    lhal_hostharness::spiCsLevel = 0;

    std::thread release_cs([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        lhal_hostharness::spiCsLevel = 1;
    });
    const auto started = std::chrono::steady_clock::now();
    auto ended         = harness.accessor.stopListening(lhal::v2::bus::WaitForever{});
    release_cs.join();
    EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::seconds(1));
    EXPECT_TRUE(ended.completed());
    EXPECT_FALSE(harness.bus.isBroken());
    EXPECT_FALSE(harness.accessor.isListening());
}

TEST(EspidfSpiSlaveLifecycle, StopListeningPreservesCompletedTransactionAfterCsRises)
{
    Harness harness;
    expectBegin(harness);
    lhal_hostharness::spiCsLevel = 0;

    const std::array<uint8_t, 4> rx{0x11, 0x22, 0x33, 0x44};
    std::thread finish_frame([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        lhal_hostharness::spiCsLevel = 1;
        // Delay ISR callback slightly after CS rises to reproduce the race.
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        (void)lhal_hostharness::completeSpiTransaction(rx.data(), rx.size());
    });
    auto ended = harness.accessor.stopListening(lhal::v2::bus::WaitFor::ms(200));
    finish_frame.join();
    EXPECT_TRUE(ended.completed());
    EXPECT_FALSE(harness.bus.isBroken());
    std::array<uint8_t, 4> got{};
    auto read_res = harness.accessor.read({got.data(), got.size()});
    ASSERT_TRUE(read_res.has_value());
    EXPECT_EQ(read_res.value(), rx.size());
    EXPECT_EQ(got, rx);
}

TEST(EspidfSpiSlaveLifecycle, ControllerIdTracksActiveHostAcrossInitAndClose)
{
    lhal::v2::spi::SpiSlaveBus_espidf bus;
    EXPECT_EQ(bus.controllerId(), -1);

    lhal::v2::spi::SlaveBusConfig cfg{};
    cfg.pin_clk    = 12;
    cfg.pin_mosi   = 11;
    cfg.pin_miso   = 13;
    cfg.pin_cs     = 10;
    cfg.controller = -1;
    auto init0     = bus.init(cfg);
    ASSERT_TRUE(init0.has_value()) << lhal::v2::error::toString(init0.error());
    EXPECT_EQ(bus.controllerId(), 0);
    ASSERT_TRUE(bus.close().has_value());
    EXPECT_EQ(bus.controllerId(), -1);

    cfg.controller = 1;
    auto init1     = bus.init(cfg);
    ASSERT_TRUE(init1.has_value()) << lhal::v2::error::toString(init1.error());
    EXPECT_EQ(bus.controllerId(), 1);
    ASSERT_TRUE(bus.close().has_value());
    EXPECT_EQ(bus.controllerId(), -1);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
