// SPDX-License-Identifier: MIT
// Native unit tests for the ESP-IDF I2S / PDM per-chunk decision logic
// (chunk_policy.hpp — IDF-free by design so the drain-callable policies stay
// pinned without a fake driver): the request rounding per conversion path,
// the partial-frame completion demand, the physical→logical progress
// conversion with the whole-frames-only consumption on the pairing paths,
// the DMA accounting deltas, the progress-vs-error verdict (streaming 契約
// の正本 = spec/design/uart.md §write semantics), and the DMA descriptor
// geometry shared with the PDM backend.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <lhal/v2/variants/frameworks/espidf/hal/i2s/chunk_policy.hpp>

#include <cstdint>
#include <cstring>

namespace {

namespace policy = lhal::v2::i2s::detail_espidf_i2s;
using policy::ChunkIoStatus;

// -------------------------------------------------------------------------
// judgeStreamChunk — plain 1:1 path (i2s plain 16-bit, pdm PCM RX)
// -------------------------------------------------------------------------
TEST(JudgeStreamChunk, PlainOkCountsEveryPhysicalByteAndContinues)
{
    const auto v = policy::judgeStreamChunk(8, policy::kPlainSample16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 8u);
    EXPECT_EQ(v.accounting_delta, 8u);
    EXPECT_FALSE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, PlainTimeoutIsAShortChunkThatStops)
{
    // A per-chunk timeout must not stack another full timeout window: the
    // progress is reported and the drain ends.
    const auto v = policy::judgeStreamChunk(6, policy::kPlainSample16Shape, ChunkIoStatus::Timeout, 0);
    EXPECT_EQ(v.logical_accepted, 6u);
    EXPECT_EQ(v.accounting_delta, 6u);
    EXPECT_TRUE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, PlainZeroProgressEndsTheDrain)
{
    const auto v = policy::judgeStreamChunk(0, policy::kPlainSample16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_EQ(v.accounting_delta, 0u);
    EXPECT_TRUE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, PlainWedgedOddTailIsNotPublicProgress)
{
    // Four bytes form whole samples. The fifth byte moved physically but
    // cannot be exposed: resuming from it would shift every later sample.
    const auto v = policy::judgeStreamChunk(5, policy::kPlainSample16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 4u);
    EXPECT_EQ(v.accounting_delta, 5u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
}

TEST(JudgeStreamChunk, PlainTailOnlyStillMovesTheAccounting)
{
    // The byte moved through DMA, but no whole logical sample can be
    // consumed/committed and the direction must not resume from this phase.
    const auto v = policy::judgeStreamChunk(1, policy::kPlainSample16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_EQ(v.accounting_delta, 1u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, StereoSwapTailOnlyIsAccountedButNotCommitted)
{
    // whole_frames == 0 on the pairing path: nothing is consumable without
    // desyncing the L/R swap (so the drain ends), but the 3 bytes DID move
    // through the DMA and must leave the accounting.
    const auto v = policy::judgeStreamChunk(3, policy::kStereoSwap16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_EQ(v.accounting_delta, 3u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
}

// -------------------------------------------------------------------------
// judgeStreamChunk — progress-vs-error verdict
// -------------------------------------------------------------------------
TEST(JudgeStreamChunk, FatalAfterChunkProgressReportsShortSuccess)
{
    // The consumed bytes are already on the wire / in the sink span;
    // surfacing the error would make the caller re-send or lose them.
    const auto v = policy::judgeStreamChunk(4, policy::kPlainSample16Shape, ChunkIoStatus::Fatal, 0);
    EXPECT_EQ(v.logical_accepted, 4u);
    EXPECT_TRUE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, FatalWithNoProgressAtAllPropagates)
{
    const auto v = policy::judgeStreamChunk(0, policy::kPlainSample16Shape, ChunkIoStatus::Fatal, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_TRUE(v.propagate_error);
}

TEST(JudgeStreamChunk, FatalWithPriorDrainProgressIsSwallowed)
{
    // RX side: drainSinkStreaming propagates every callable error, so a
    // fatal after earlier chunks' progress must be swallowed here for the
    // transfer to report that progress (the error resurfaces on the next
    // read).
    const auto v = policy::judgeStreamChunk(0, policy::kPlainSample16Shape, ChunkIoStatus::Fatal, 16);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_TRUE(v.stop);
    EXPECT_FALSE(v.propagate_error);
}

TEST(JudgeStreamChunk, FatalPropagationStillAccountsTheTailTheDmaTook)
{
    // Mono-expand TX, wedged with only a sub-frame tail accepted: no logical
    // progress (nothing consumable without desyncing the pairing), so the
    // error propagates — but the 2 physical bytes DID enter the DMA and the
    // in-flight counter must reflect them.
    const auto v = policy::judgeStreamChunk(2, policy::kMonoExpandTxShape, ChunkIoStatus::Fatal, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_EQ(v.accounting_delta, 2u);
    EXPECT_TRUE(v.propagate_error);
}

// -------------------------------------------------------------------------
// judgeStreamChunk — conversion path shapes
// -------------------------------------------------------------------------
TEST(JudgeStreamChunk, MonoExpandTxConsumesTwoLogicalBytesPerStereoFrame)
{
    // 10 physical bytes = 2 whole stereo frames + a wedged 2-byte tail:
    // 4 logical (mono) bytes consumed, all 10 physical bytes in flight.
    const auto v = policy::judgeStreamChunk(10, policy::kMonoExpandTxShape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 4u);
    EXPECT_EQ(v.accounting_delta, 10u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
}

TEST(JudgeStreamChunk, StereoSwapConsumesWholeFramesOnly)
{
    // A frame-straddling resume would desync the L/R swap: the 3-byte tail
    // is not consumed/committed, but it did move through the DMA, so the
    // accounting takes the full physical count.
    const auto v = policy::judgeStreamChunk(7, policy::kStereoSwap16Shape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 4u);
    EXPECT_EQ(v.accounting_delta, 7u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
}

TEST(JudgeStreamChunk, MonoCollapseRxCommitsOneSamplePerPhysicalPair)
{
    const auto v = policy::judgeStreamChunk(8, policy::kMonoCollapseRxShape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 4u);
    EXPECT_EQ(v.accounting_delta, 8u);
    EXPECT_FALSE(v.stop);
}

TEST(JudgeStreamChunk, MonoCollapseRxTailOnlyMovesPhysicalAccounting)
{
    // No whole pair is caller-visible, but every byte returned by the driver
    // has left DMA and therefore leaves the available-byte accounting too.
    for (size_t tail = 1; tail < 4; ++tail) {
        const auto v = policy::judgeStreamChunk(tail, policy::kMonoCollapseRxShape, ChunkIoStatus::Ok, 0);
        EXPECT_EQ(v.logical_accepted, 0u);
        EXPECT_EQ(v.accounting_delta, tail);
        EXPECT_TRUE(v.incomplete_frame);
        EXPECT_TRUE(v.stop);
    }
}

TEST(JudgeStreamChunk, MonoCollapseRxFatalTailIsAccountedBeforeError)
{
    const auto v = policy::judgeStreamChunk(3, policy::kMonoCollapseRxShape, ChunkIoStatus::Fatal, 0);
    EXPECT_EQ(v.logical_accepted, 0u);
    EXPECT_EQ(v.accounting_delta, 3u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.propagate_error);
}

TEST(JudgeStreamChunk, MonoCollapseRxTailAfterWholeFramesIsAccounted)
{
    const auto v = policy::judgeStreamChunk(6, policy::kMonoCollapseRxShape, ChunkIoStatus::Ok, 0);
    EXPECT_EQ(v.logical_accepted, 2u);
    EXPECT_EQ(v.accounting_delta, 6u);
    EXPECT_TRUE(v.incomplete_frame);
    EXPECT_TRUE(v.stop);
}

// -------------------------------------------------------------------------
// frameCompletionRequest — the partial-frame completion demand
// -------------------------------------------------------------------------
TEST(FrameCompletionRequest, DemandsTheMissingFrameRemainder)
{
    EXPECT_EQ(policy::frameCompletionRequest(5, 8, 4), 3u);
    EXPECT_EQ(policy::frameCompletionRequest(6, 8, 4), 2u);
    EXPECT_EQ(policy::frameCompletionRequest(7, 8, 4), 1u);
    EXPECT_EQ(policy::frameCompletionRequest(3, 8, 2), 1u);
}

TEST(FrameCompletionRequest, WholeFrameProgressNeedsNothing)
{
    EXPECT_EQ(policy::frameCompletionRequest(0, 8, 4), 0u);
    EXPECT_EQ(policy::frameCompletionRequest(4, 8, 4), 0u);
    EXPECT_EQ(policy::frameCompletionRequest(8, 8, 4), 0u);
}

TEST(FrameCompletionRequest, FullyAcceptedRequestNeedsNothingEvenMidFrame)
{
    // The helper cannot request beyond the caller's buffer. Production
    // paths therefore round the original request to a whole frame first.
    EXPECT_EQ(policy::frameCompletionRequest(5, 5, 2), 0u);
}

// -------------------------------------------------------------------------
// request planning
// -------------------------------------------------------------------------
TEST(PlanWholeFrameChunk, RoundsDownToWholeFrames)
{
    EXPECT_EQ(policy::planWholeFrameChunk(10, 4), 8u);
    EXPECT_EQ(policy::planWholeFrameChunk(3, 4), 0u);
    EXPECT_EQ(policy::planWholeFrameChunk(7, 2), 6u);
    EXPECT_EQ(policy::planWholeFrameChunk(8, 4), 8u);
}

TEST(PlanWholeFrameChunk, ClampsToTheBounceBuffer)
{
    EXPECT_EQ(policy::planWholeFrameChunk(2000, 4, 960), 960u);
    EXPECT_EQ(policy::planWholeFrameChunk(10, 4, 960), 8u);
}

TEST(DriverProgressWithinRequest, RejectsDriverOverdelivery)
{
    EXPECT_TRUE(policy::driverProgressWithinRequest(8, 0));
    EXPECT_TRUE(policy::driverProgressWithinRequest(8, 8));
    EXPECT_FALSE(policy::driverProgressWithinRequest(8, 9));
}

TEST(PlanMonoConversionSamples, ClampsLogicalSpanToHalfTheBounce)
{
    // The bounce holds the stereo-shaped physical bytes: its logical (mono)
    // capacity is half, in whole 16-bit samples.
    EXPECT_EQ(policy::planMonoConversionSamples(10, 960), 5u);
    EXPECT_EQ(policy::planMonoConversionSamples(1000, 960), 240u);
    EXPECT_EQ(policy::planMonoConversionSamples(3, 960), 1u);
    EXPECT_EQ(policy::planMonoConversionSamples(1, 960), 0u);
}

TEST(Pcm16CaptureViolatesRequest, RejectsOverdeliveryAndTornSamples)
{
    EXPECT_FALSE(policy::pcm16CaptureViolatesRequest(8, 8));
    EXPECT_FALSE(policy::pcm16CaptureViolatesRequest(8, 0));
    EXPECT_TRUE(policy::pcm16CaptureViolatesRequest(8, 10));
    EXPECT_TRUE(policy::pcm16CaptureViolatesRequest(8, 3));
}

// -------------------------------------------------------------------------
// sample transforms
// -------------------------------------------------------------------------
TEST(DuplicateMono16ToStereoPairs, DuplicatesEachSampleIntoBothSlots)
{
    const uint8_t mono[] = {0x10, 0x11, 0x20, 0x21};
    uint8_t stereo[8]    = {};
    const size_t written = policy::duplicateMono16ToStereoPairs(stereo, mono, 2);
    EXPECT_EQ(written, sizeof(stereo));
    const uint8_t expected[] = {0x10, 0x11, 0x10, 0x11, 0x20, 0x21, 0x20, 0x21};
    EXPECT_EQ(0, std::memcmp(stereo, expected, sizeof(expected)));
}

TEST(SwapHalfwords, TransposesThePairsOfEveryWord)
{
    const uint8_t src[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    uint8_t dst[8]      = {};
    policy::swapHalfwords(dst, src, sizeof(src));
    const uint8_t expected[] = {0x03, 0x04, 0x01, 0x02, 0x07, 0x08, 0x05, 0x06};
    EXPECT_EQ(0, std::memcmp(dst, expected, sizeof(expected)));
}

TEST(SwapHalfwords, CopiesAnUnpairedTrailingHalfwordVerbatim)
{
    const uint8_t src[] = {0x01, 0x02, 0x03, 0x04, 0xAA, 0xBB};
    uint8_t dst[6]      = {};
    policy::swapHalfwords(dst, src, sizeof(src));
    const uint8_t expected[] = {0x03, 0x04, 0x01, 0x02, 0xAA, 0xBB};
    EXPECT_EQ(0, std::memcmp(dst, expected, sizeof(expected)));
}

TEST(SwapHalfwords, SwapsInPlace)
{
    uint8_t buf[]            = {0x01, 0x02, 0x03, 0x04};
    const uint8_t expected[] = {0x03, 0x04, 0x01, 0x02};
    policy::swapHalfwords(buf, buf, sizeof(buf));
    EXPECT_EQ(0, std::memcmp(buf, expected, sizeof(expected)));
}

// -------------------------------------------------------------------------
// DMA descriptor geometry (shared with the PDM backend)
// -------------------------------------------------------------------------
TEST(PlanDmaDescriptors, ApproachesTheTargetWithPinnedFrameCount)
{
    // 16-bit stereo default: 8192 B target / (120 frames * 4 B) = 17.07 →
    // 18 descriptors, capacity 18 * 480.
    const auto geometry = policy::planDmaDescriptors(8192, 4);
    EXPECT_EQ(geometry.desc_num, 18u);
    EXPECT_EQ(geometry.frame_num, 120u);
    EXPECT_EQ(geometry.capacity_bytes, 8640u);
}

TEST(PlanDmaDescriptors, PdmMonoFramesUseTheSameGeometryRule)
{
    // PDM 16-bit mono: 8192 B / (120 * 2 B) = 34.1 → 35 descriptors.
    const auto geometry = policy::planDmaDescriptors(8192, 2);
    EXPECT_EQ(geometry.desc_num, 35u);
    EXPECT_EQ(geometry.capacity_bytes, 8400u);
}

TEST(PlanDmaDescriptors, ClampsTheDescriptorCountToTheDriverRange)
{
    const auto tiny = policy::planDmaDescriptors(1, 4);
    EXPECT_EQ(tiny.desc_num, 2u);
    EXPECT_EQ(tiny.capacity_bytes, 960u);

    const auto huge = policy::planDmaDescriptors(1000000000, 4);
    EXPECT_EQ(huge.desc_num, 128u);
    EXPECT_EQ(huge.capacity_bytes, 61440u);
}

TEST(PlanDmaDescriptors, ExtremeTargetsDoNotWrapBeforeClamping)
{
    const auto size_max = policy::planDmaDescriptors(static_cast<size_t>(-1), 4);
    EXPECT_EQ(size_max.desc_num, 128u);
    EXPECT_EQ(size_max.capacity_bytes, 61440u);

    if (sizeof(size_t) > sizeof(uint32_t)) {
        constexpr size_t bytes_per_desc = 120u * 4u;
        const size_t beyond_u32_descs   = static_cast<size_t>(UINT32_MAX) * bytes_per_desc + 1u;
        const auto uint32_boundary      = policy::planDmaDescriptors(beyond_u32_descs, 4);
        EXPECT_EQ(uint32_boundary.desc_num, 128u);
        EXPECT_EQ(uint32_boundary.capacity_bytes, 61440u);
    }
}

// -------------------------------------------------------------------------
// counter math (the CAS loops stay at the call sites)
// -------------------------------------------------------------------------
TEST(ClampedSubtract, NeverUnderflows)
{
    EXPECT_EQ(policy::clampedSubtract(10, 3), 7u);
    EXPECT_EQ(policy::clampedSubtract(3, 10), 0u);
    EXPECT_EQ(policy::clampedSubtract(5, 5), 0u);
    EXPECT_EQ(policy::clampedSubtract(0, 5), 0u);
}

TEST(AccumulateSaturating, CapsAtTheDmaCapacity)
{
    EXPECT_EQ(policy::accumulateSaturating(10, 5, 100), 15u);
    EXPECT_EQ(policy::accumulateSaturating(10, 5, 12), 12u);
    EXPECT_EQ(policy::accumulateSaturating(12, 5, 12), 12u);
    EXPECT_EQ(policy::accumulateSaturating(10, 5, static_cast<size_t>(-1)), 15u);
}

TEST(AccumulateSaturating, ExtremeAddsDoNotWrapBeforeClamping)
{
    constexpr size_t size_max = static_cast<size_t>(-1);
    EXPECT_EQ(policy::accumulateSaturating(size_max - 2, 3, size_max), size_max);
    EXPECT_EQ(policy::accumulateSaturating(10, size_max, size_max), size_max);
    EXPECT_EQ(policy::accumulateSaturating(static_cast<size_t>(UINT32_MAX) - 1, 2, static_cast<size_t>(UINT32_MAX)),
              static_cast<size_t>(UINT32_MAX));
    EXPECT_EQ(policy::accumulateSaturating(20, 1, 10), 10u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
