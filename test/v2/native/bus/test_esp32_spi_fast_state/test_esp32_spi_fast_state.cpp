// SPDX-License-Identifier: MIT
// Native unit tests for the ESP32 direct-register SPI TX fast-path state
// machine (fast_state.hpp). Pins ring wraparound, spurious/delayed ISR
// filtering, bounded-spin task handoff, armed-population missed-EOF detection,
// launch/advance conservation, and close-vs-destroy quiesce failure policy.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <lhal/v2/variants/platforms/espressif/esp32/hal/spi/spi.hpp>

#include <cstdint>

namespace {

using lhal::v2::spi::detail_esp32_spi::classifyEmptySource;
using lhal::v2::spi::detail_esp32_spi::EmptyLeaseAction;
using lhal::v2::spi::detail_esp32_spi::FastRingState;
using lhal::v2::spi::detail_esp32_spi::FastStats;
using lhal::v2::spi::detail_esp32_spi::IsrAction;
using lhal::v2::spi::detail_esp32_spi::QuiesceFailureAction;
using lhal::v2::spi::detail_esp32_spi::quiesceFailureAction;
using lhal::v2::spi::detail_esp32_spi::SavedSdkRegs;

TEST(Esp32SpiFastState, DefaultFeatureGateIsDisabledOnHost)
{
    EXPECT_EQ(LHAL_CONFIG_PLATFORM_ESP32_SPI, 0);
    EXPECT_EQ(LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED, 0);
}

TEST(Esp32SpiFastState, RingWraparoundCountsAndInterruptDemand)
{
    FastRingState ring{};
    ring.active    = true;
    ring.reap_head = UINT32_MAX - 1u;
    ring.hw_head   = UINT32_MAX;
    ring.tail      = 1u;  // 2 uncompleted slots, 1 reapable slot, 3 in flight

    EXPECT_EQ(ring.inFlightCount(), 3u);
    EXPECT_EQ(ring.uncompletedCount(), 2u);
    EXPECT_EQ(ring.reapableCount(), 1u);
    EXPECT_FALSE(ring.needInterrupt());  // hw_running is false

    ring.hw_running = true;
    EXPECT_TRUE(ring.needInterrupt());  // uncompleted >= 2

    ring.hw_head = 0u;  // 1 uncompleted slot
    EXPECT_EQ(ring.uncompletedCount(), 1u);
    EXPECT_FALSE(ring.needInterrupt());

    ring.waiter = true;
    EXPECT_TRUE(ring.needInterrupt());  // waiter requires interrupt

    ring.spin_handoff_pending = true;
    EXPECT_FALSE(ring.needInterrupt());  // task owns completion during handoff
}

TEST(Esp32SpiFastState, IsrRejectsSpuriousAndDelayedInterrupts)
{
    FastRingState ring{};
    FastStats stats{};

    // Inactive ring ignores any interrupt.
    EXPECT_EQ(ring.onIsrEntry(true, true, stats), IsrAction::IgnoreSpurious);
    EXPECT_EQ(stats.isr_advances, 0u);

    ring.active = true;
    // Active but no running HW ignores spurious interrupt.
    EXPECT_EQ(ring.onIsrEntry(true, true, stats), IsrAction::IgnoreSpurious);

    ring.hw_running = true;
    // Running HW with no EOF/TRANS_DONE pending ignores stale/delayed interrupt.
    EXPECT_EQ(ring.onIsrEntry(false, true, stats), IsrAction::IgnoreSpurious);
    EXPECT_TRUE(ring.hw_running);
    EXPECT_EQ(ring.hw_head, 0u);
    EXPECT_EQ(stats.isr_advances, 0u);
}

TEST(Esp32SpiFastState, IsrSpinTimeoutHandsOffToTask)
{
    FastRingState ring{};
    FastStats stats{};
    ring.active        = true;
    ring.hw_running    = true;
    ring.tail          = 1u;
    stats.dma_launches = 1u;

    EXPECT_EQ(ring.onIsrEntry(true, false, stats), IsrAction::HandoffToTask);
    EXPECT_TRUE(ring.hw_running);
    EXPECT_TRUE(ring.spin_handoff_pending);
    EXPECT_EQ(stats.spin_handoffs, 1u);
    EXPECT_EQ(stats.isr_advances, 0u);
    EXPECT_TRUE(ring.accountingInvariantHolds(stats));

    // Task poll completes the handed-off slot without falsely counting missed EOF,
    // even when int_was_enabled is true.
    EXPECT_TRUE(ring.onPollCheck(true, /*int_was_enabled=*/true, /*eof_raw_pending=*/false, stats));
    EXPECT_FALSE(ring.hw_running);
    EXPECT_FALSE(ring.spin_handoff_pending);
    EXPECT_EQ(ring.hw_head, 1u);
    EXPECT_EQ(stats.poll_advances, 1u);
    EXPECT_EQ(stats.missed_eof, 0u);
    EXPECT_TRUE(ring.accountingInvariantHolds(stats));
}

TEST(Esp32SpiFastState, ArmedPollWithoutEofCountsMissedInterrupt)
{
    FastRingState ring{};
    FastStats stats{};
    ring.active        = true;
    ring.hw_running    = true;
    ring.tail          = 1u;
    stats.dma_launches = 1u;

    // Classic ESP32 arms trans_inten on every DMA launch; poll observing
    // SPI_USR=0 with trans_done=0 while armed must increment missed_eof.
    EXPECT_TRUE(ring.onPollCheck(true, /*int_was_enabled=*/true, /*eof_raw_pending=*/false, stats));
    EXPECT_EQ(stats.missed_eof, 1u);
    EXPECT_EQ(stats.poll_advances, 1u);
    EXPECT_TRUE(ring.accountingInvariantHolds(stats));
}

TEST(Esp32SpiFastState, ArmedPollWithEofPendingIsNormalRace)
{
    FastRingState ring{};
    FastStats stats{};
    ring.active        = true;
    ring.hw_running    = true;
    ring.tail          = 1u;
    stats.dma_launches = 1u;

    EXPECT_TRUE(ring.onPollCheck(true, /*int_was_enabled=*/true, /*eof_raw_pending=*/true, stats));
    EXPECT_EQ(stats.missed_eof, 0u);
    EXPECT_EQ(stats.poll_advances, 1u);
    EXPECT_TRUE(ring.accountingInvariantHolds(stats));
}

TEST(Esp32SpiFastState, PollWhileUsrBusyDoesNotAdvance)
{
    FastRingState ring{};
    FastStats stats{};
    ring.active        = true;
    ring.hw_running    = true;
    ring.tail          = 1u;
    stats.dma_launches = 1u;

    EXPECT_FALSE(ring.onPollCheck(/*usr_cleared=*/false, true, false, stats));
    EXPECT_TRUE(ring.hw_running);
    EXPECT_EQ(stats.poll_advances, 0u);
    EXPECT_EQ(stats.missed_eof, 0u);
    EXPECT_TRUE(ring.accountingInvariantHolds(stats));
}

TEST(Esp32SpiFastState, MixedIsrAndPollConservesLaunches)
{
    FastRingState ring{};
    FastStats stats{};
    ring.active = true;

    for (uint32_t i = 0; i < 4u; ++i) {
        ++ring.tail;
        ++stats.dma_launches;
        ring.hw_running = true;
        if ((i & 1u) == 0u) {
            EXPECT_EQ(ring.onIsrEntry(true, true, stats), IsrAction::AdvanceComplete);
        } else {
            EXPECT_TRUE(ring.onPollCheck(true, false, true, stats));
        }
        ++ring.reap_head;
        EXPECT_TRUE(ring.accountingInvariantHolds(stats));
    }
    EXPECT_EQ(stats.dma_launches, 4u);
    EXPECT_EQ(stats.isr_advances, 2u);
    EXPECT_EQ(stats.poll_advances, 2u);
    EXPECT_EQ(ring.inFlightCount(), 0u);
}

TEST(Esp32SpiFastState, QuiesceFailurePolicySeparatesCloseFromDestroy)
{
    EXPECT_EQ(quiesceFailureAction(false), QuiesceFailureAction::KeepStuckForRetry);
    EXPECT_EQ(quiesceFailureAction(true), QuiesceFailureAction::AbandonForDestroy);
}

TEST(Esp32SpiFastState, SavedSdkRegsDefaultsInvalidIncludingClassicFields)
{
    SavedSdkRegs saved{};
    EXPECT_FALSE(saved.valid);
    EXPECT_EQ(saved.spi_user1, 0u);
    EXPECT_EQ(saved.spi_user2, 0u);
    EXPECT_EQ(saved.spi_slave, 0u);
    EXPECT_EQ(saved.gdma_out_link, 0u);
}

TEST(Esp32SpiFastState, PostIsrLaunchHandoffState)
{
    FastRingState ring{};
    ring.active               = true;
    ring.reap_head            = 1u;
    ring.hw_head              = 1u;
    ring.tail                 = 2u;
    ring.hw_running           = false;
    ring.spin_handoff_pending = true;

    EXPECT_GT(ring.uncompletedCount(), 0u);
    EXPECT_FALSE(ring.needInterrupt());
}

TEST(Esp32SpiFastState, StreamIdleDoesNotDependOnTxStreamFlag)
{
    FastRingState ring{};
    ring.active     = true;
    ring.tx_stream  = true;
    ring.reap_head  = 5u;
    ring.hw_head    = 5u;
    ring.tail       = 5u;
    ring.hw_running = false;

    EXPECT_TRUE(ring.isStreamIdle(0u));
    EXPECT_FALSE(ring.isStreamIdle(1u));
    ring.hw_running = true;
    EXPECT_FALSE(ring.isStreamIdle(0u));
}

TEST(Esp32SpiFastState, MinFastFreqFloorMatchesMeasuredBoundary)
{
    EXPECT_EQ(lhal::v2::spi::detail_esp32_spi::kMinFastFreqHz, 4000000u);
}

TEST(Esp32SpiFastState, NeedsQuiesceTracksActiveAndUnrestoredSnapshot)
{
    FastRingState ring{};
    SavedSdkRegs saved{};
    EXPECT_FALSE(ring.needsQuiesce(saved));

    ring.active = true;
    EXPECT_TRUE(ring.needsQuiesce(saved));

    // If SPI_USR or SPI_UPDATE timed out after active was cleared, saved.valid
    // stays true so recover/teardown/destroy retries restoreSdkRegs().
    ring.active = false;
    saved.valid = true;
    EXPECT_TRUE(ring.needsQuiesce(saved));

    saved.valid = false;
    EXPECT_FALSE(ring.needsQuiesce(saved));
}

TEST(Esp32SpiFastState, ClassifyEmptySourceDistinguishesEofRefillAndUnderflow)
{
    EXPECT_EQ(classifyEmptySource(/*eof=*/true, /*closed=*/false, /*awaits_refill=*/false),
              EmptyLeaseAction::NaturalEof);
    EXPECT_EQ(classifyEmptySource(/*eof=*/true, /*closed=*/false, /*awaits_refill=*/true),
              EmptyLeaseAction::NaturalEof);
    EXPECT_EQ(classifyEmptySource(/*eof=*/false, /*closed=*/true, /*awaits_refill=*/false),
              EmptyLeaseAction::NaturalEof);
    EXPECT_EQ(classifyEmptySource(/*eof=*/false, /*closed=*/true, /*awaits_refill=*/true),
              EmptyLeaseAction::NaturalEof);
    EXPECT_EQ(classifyEmptySource(/*eof=*/false, /*closed=*/false, /*awaits_refill=*/true),
              EmptyLeaseAction::AwaitRefill);
    EXPECT_EQ(classifyEmptySource(/*eof=*/false, /*closed=*/false, /*awaits_refill=*/false),
              EmptyLeaseAction::Underflow);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
