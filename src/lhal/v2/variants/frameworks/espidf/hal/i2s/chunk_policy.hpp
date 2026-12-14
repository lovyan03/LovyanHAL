// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_CHUNK_POLICY_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_CHUNK_POLICY_HPP

#include <stddef.h>
#include <stdint.h>

/*!
  Per-chunk decision logic for the ESP-IDF I2S / PDM streaming backends.
  Pure functions over byte counts — no IDF types — so the policies the
  drain callables encode (spec/design/i2s.md・pdm.md の streaming 契約、
  弁別の正本 = spec/design/uart.md §write semantics) stay natively
  testable: the request rounding per conversion path, the partial-frame
  completion demand, the physical→logical progress conversion, the DMA
  accounting deltas, and the progress-vs-error verdict.

  The driver calls themselves (i2s_channel_write / i2s_channel_read and
  the completion retries) stay in the .inl behind the ESP guard; the .inl
  classifies each esp_err_t into a ChunkIoStatus and applies the returned
  deltas to its atomic counters (the counters never cross this boundary —
  only deltas do).
 */
namespace lhal::v2::i2s::detail_espidf_i2s {

/*! @brief Driver-call classification (mapped from esp_err_t in the .inl). */
enum class ChunkIoStatus : uint8_t {
    Ok,       //!< ESP_OK
    Timeout,  //!< ESP_ERR_TIMEOUT — a natural short chunk, never an error
    Fatal,    //!< anything else — surfaced or swallowed by progress, see judgeStreamChunk
};

/*!
  @brief Shape of one conversion path's chunk: how physical DMA bytes map
  back to caller-visible logical bytes and to the accounting counter.
 */
struct StreamChunkShape {
    //! Physical granularity a chunk must never straddle (4 = one stereo
    //! frame, 2 = one 16-bit sample).
    size_t frame_bytes = 2;
    //! Logical bytes consumed/committed per whole physical frame (2 when a
    //! mono sample expands to / collapses from a stereo pair, else ==
    //! frame_bytes).
    size_t logical_per_frame = 2;
    //! Whether a wedged sub-frame tail still counts as logical progress.
    //! A 16-bit stream must keep this false: exposing a half sample would
    //! shift every later sample by one byte. The field remains explicit so
    //! the physical-to-logical policy is visible at each shape definition.
    bool tail_is_logical_progress = false;
};

//! plain 16-bit path (TX and RX) and the PDM PCM RX path: 1:1, sample granularity.
constexpr StreamChunkShape kPlainSample16Shape{2, 2, false};
//! HW v1 mono TX: one 2-byte logical sample duplicated into a 4-byte stereo frame.
constexpr StreamChunkShape kMonoExpandTxShape{4, 2, false};
//! HW v1 16-bit stereo (TX and RX): 1:1 but whole 4-byte frames only (L/R swap).
constexpr StreamChunkShape kStereoSwap16Shape{4, 4, false};
//! mono RX: a 4-byte stereo-shaped physical pair collapses to one 2-byte sample.
constexpr StreamChunkShape kMonoCollapseRxShape{4, 2, false};

/*!
  @brief Verdict for one drained chunk, given what the DMA actually moved.

  `physical` is the byte count the driver accepted (TX) or delivered (RX)
  after the completion retries. `prior_done` is the drain loop's running
  logical total before this chunk — pass 0 on the TX side, whose fatal
  short-success conversion lives in drainSourceStreaming itself, and the
  real total on the RX side, where drainSinkStreaming propagates every
  callable error and the callable must swallow a fatal after progress
  (spec/design/uart.md §write semantics).

  - `logical_accepted` → StreamChunkOutcome.accepted (whole frames times
    logical_per_frame; a physical sub-frame tail is never public progress).
  - `accounting_delta` → physical bytes to add to the TX in-flight counter
    or subtract from the RX available counter. Applied even when the
    verdict propagates: those bytes hit the wire / left the DMA either way.
  - `propagate_error` → return the mapped driver error instead of an
    outcome (only a zero-progress fatal with no prior progress).
  - `incomplete_frame` → the DMA moved a physical sub-frame tail. The
    backend must fence that direction until a successful re-initialization;
    resuming would interpret the next byte with the wrong sample/slot phase.
  - `stop` → end the drain after accounting: a timeout must not stack
    another full timeout window per chunk, and a fatal after progress
    prefers reporting the progress (the error resurfaces on the next call).
    When `logical_accepted` is 0 the drain loop ends regardless, so the
    flag's zero-progress value is not observable behavior.
 */
struct StreamChunkVerdict {
    size_t logical_accepted = 0;
    size_t accounting_delta = 0;
    bool stop               = false;
    bool propagate_error    = false;
    bool incomplete_frame   = false;
};

inline StreamChunkVerdict judgeStreamChunk(size_t physical, const StreamChunkShape& shape, ChunkIoStatus status,
                                           size_t prior_done)
{
    StreamChunkVerdict verdict;
    const size_t whole_frames = physical / shape.frame_bytes;
    const size_t tail         = physical % shape.frame_bytes;
    verdict.logical_accepted  = whole_frames * shape.logical_per_frame;
    if (shape.tail_is_logical_progress) {
        verdict.logical_accepted += tail;
    }
    verdict.accounting_delta = physical;
    verdict.incomplete_frame = tail != 0;
    if (status == ChunkIoStatus::Fatal) {
        if (verdict.logical_accepted == 0 && prior_done == 0) {
            verdict.propagate_error = true;
        } else {
            verdict.stop = true;
        }
    } else {
        verdict.stop = (status == ChunkIoStatus::Timeout) || (verdict.logical_accepted == 0);
    }
    verdict.stop = verdict.stop || verdict.incomplete_frame;
    return verdict;
}

/*!
  @brief Physical bytes still needed to finish a straddled frame, or 0.

  Drives the short blocking completion retries: after the main driver call
  accepted `progress` of `requested` bytes, a non-zero return is the next
  (sub-frame) completion request. The retry loop stops when this returns 0
  or when a retry accepts nothing (the DMA is wedged — the caller keeps the
  partial tail decision to the shape's flags above).
 */
inline size_t frameCompletionRequest(size_t progress, size_t requested, size_t frame_bytes)
{
    const size_t partial = progress % frame_bytes;
    if (partial == 0 || progress >= requested) {
        return 0;
    }
    return frame_bytes - partial;
}

/*!
  @brief Round a chunk request down to whole frames, optionally clamped to
  a bounce buffer's capacity.
 */
inline size_t planWholeFrameChunk(size_t span_bytes, size_t frame_bytes, size_t clamp_bytes = static_cast<size_t>(-1))
{
    const size_t bytes = (span_bytes < clamp_bytes) ? span_bytes : clamp_bytes;
    return bytes - bytes % frame_bytes;
}

/*! @brief Driver progress must stay within the buffer passed to that call. */
inline bool driverProgressWithinRequest(size_t requested, size_t progress)
{
    return progress <= requested;
}

/*!
  @brief PDM PCM capture sanity: the driver must never deliver more than
  requested nor a torn 16-bit sample.
 */
inline bool pcm16CaptureViolatesRequest(size_t requested, size_t captured)
{
    return captured > requested || (captured % 2) != 0;
}

/*!
  @brief Sample count for the mono 2-byte↔4-byte conversion paths: the
  logical span clamped to the bounce buffer's logical capacity (half its
  physical size), in whole 16-bit samples.
 */
inline size_t planMonoConversionSamples(size_t logical_span_bytes, size_t bounce_capacity_bytes)
{
    const size_t logical_cap = bounce_capacity_bytes / 2;
    const size_t logical     = (logical_span_bytes < logical_cap) ? logical_span_bytes : logical_cap;
    return logical / 2;
}

/*!
  @brief Duplicate each 16-bit mono sample into both slots of a stereo
  frame (dst must hold sample_count * 4 bytes; no overlap with src).
  Returns the physical byte count written.
 */
inline size_t duplicateMono16ToStereoPairs(uint8_t* dst, const uint8_t* src, size_t sample_count)
{
    for (size_t i = 0; i < sample_count; ++i) {
        dst[i * 4 + 0] = src[i * 2 + 0];
        dst[i * 4 + 1] = src[i * 2 + 1];
        dst[i * 4 + 2] = src[i * 2 + 0];
        dst[i * 4 + 3] = src[i * 2 + 1];
    }
    return sample_count * 4;
}

// Swap the two 16-bit halves of every 32-bit word while copying dst <- src
// (memcpy-like). dst == src does the swap in place; otherwise dst and src must
// not overlap. Both must be >= 2-byte aligned; len need not be a multiple of 4 —
// a trailing 2-byte tail (len % 4 == 2) is copied verbatim (no pair to swap).
// This undoes the I2S HW v1 L/R-slot transpose (see Bus_espidf::_swap16).
//
// The shape — two INDEPENDENT 16-bit loads, then 16-bit stores to the SWAPPED
// offsets (the swap is the addressing, no ALU op in the load->store chain) — is
// deliberate for the Xtensa LX6/LX7 of HW v1 (classic ESP32 / ESP32-S2): an
// l32i + funnel-shift would stall on the 2-cycle load-use latency (the shift
// waits on the load), the two l16ui do not. At -O2/-Os/-O3 GCC compiles this C
// to exactly that (a zero-overhead `loop` + l16ui x2 + s16i x2 — verified by
// disassembly, identical to hand asm), so it stays readable C and portable
// (RISC-V SoCs compile it too, though _swap16 is never set there — one impl, no
// #ifdef). The function attribute pins -O3 LOCALLY: noinline + noclone keep it a
// single standalone copy so optimize() reliably applies even when the caller or
// the whole file is built at -Os / -O0 (i.e. the codegen does not depend on the
// downstream optimization level).
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noclone, optimize("-O3")))
#endif
inline void
swapHalfwords(void* dst, const void* src, size_t len)
{
    uint16_t* d       = static_cast<uint16_t*>(dst);
    const uint16_t* s = static_cast<const uint16_t*>(src);
    size_t words      = len >> 2;
    while (words-- != 0u) {
        const uint16_t a = s[0];  // load both halves before storing -> in-place safe
        const uint16_t b = s[1];
        d[0]             = b;  // store the two halves swapped
        d[1]             = a;
        d += 2;
        s += 2;
    }
    if ((len & 2u) != 0u) {
        *d = *s;  // odd trailing halfword: nothing to pair with
    }
}

// Collapse stereo-shaped 16-bit DMA frames to the physical left slot. I2S HW
// v1 transposes the two halfwords in each DMA word; later hardware does not.
inline size_t collapseStereo16RxPairsToMonoLeft(uint8_t* dst, const uint8_t* src, size_t physical_frame_count,
                                                bool hw_version_1)
{
    const size_t left_offset = hw_version_1 ? 2u : 0u;
    for (size_t i = 0; i < physical_frame_count; ++i) {
        dst[i * 2 + 0] = src[i * 4 + left_offset + 0];
        dst[i * 2 + 1] = src[i * 4 + left_offset + 1];
    }
    return physical_frame_count * 2;
}

/*!
  @brief DMA descriptor geometry so that
    dma_desc_num * dma_frame_num * frame_bytes ≈ target_bytes.

  Constraints: dma_desc_num in [2..128], dma_frame_num in [16..4092]. We pin
  dma_frame_num = 120 (480 B / 3.75 ms at 16-bit stereo) and vary
  dma_desc_num to approach the target. Finer descriptors give the driver
  more top-up granularity (a partially filled tail descriptor is smaller)
  and make the on_sent in-flight tracking proportionally smoother; the
  128-descriptor cap bounds how fine the split can go for large buffers.
 */
struct DmaGeometry {
    uint32_t desc_num     = 0;
    uint32_t frame_num    = 0;
    size_t capacity_bytes = 0;
};

inline DmaGeometry planDmaDescriptors(size_t target_bytes, size_t frame_bytes)
{
    constexpr uint32_t kFrameNum   = 120;
    constexpr uint32_t kMinDescNum = 2;
    constexpr uint32_t kMaxDescNum = 128;
    const size_t bytes_per_desc    = kFrameNum * frame_bytes;
    const size_t full_desc         = target_bytes / bytes_per_desc;
    size_t desc_num                = full_desc + (target_bytes % bytes_per_desc != 0 ? 1u : 0u);
    if (desc_num < static_cast<size_t>(kMinDescNum)) {
        desc_num = static_cast<size_t>(kMinDescNum);
    }
    if (desc_num > static_cast<size_t>(kMaxDescNum)) {
        desc_num = static_cast<size_t>(kMaxDescNum);
    }
    DmaGeometry geometry;
    geometry.desc_num       = static_cast<uint32_t>(desc_num);
    geometry.frame_num      = kFrameNum;
    geometry.capacity_bytes = desc_num * bytes_per_desc;
    return geometry;
}

/*!
  @brief Clamped subtraction for the DMA byte counters (never underflows
  even when the ISR-side producer and the consumer race — the CAS loops
  stay at the call sites; only the next-value math lives here).
 */
inline size_t clampedSubtract(size_t current, size_t amount)
{
    return (amount < current) ? current - amount : 0;
}

/*!
  @brief Saturating addition for the RX available counters: capped at the
  DMA capacity so a reader that falls behind (the driver overwrites the
  oldest descriptor) cannot over-report what the DMA holds. A caller whose
  capacity is not known yet passes an effectively unbounded cap.
 */
inline size_t accumulateSaturating(size_t current, size_t add, size_t cap)
{
    if (current >= cap) {
        return cap;
    }
    const size_t remaining = cap - current;
    return add >= remaining ? cap : current + add;
}

}  // namespace lhal::v2::i2s::detail_espidf_i2s

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_CHUNK_POLICY_HPP
