/* SPDX-License-Identifier: MIT
 *
 * Minimal C-ABI contract for platform-neutral synchronous audio input (capture).
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Layout-fixed for a given LHAL_IF_V2_AUDIO_IN_ABI_ID per target ABI once
 *   published (pre-release ABI is not yet finalized). After publication, do
 *   not append fields to structs under the same ABI ID; extensions use new
 *   struct names and query_ext().
 * - One borrowed handle per input stream. The provider must outlive all calls.
 * - `token == 0` and expired generations return LHAL_IF_V2_CLOSED (stream state
 *   and caller PCM buffers are untouched; out_frames/out_stopped are set to 0
 *   when non-NULL; query_ext returns NULL).
 * - Direction-level single-owner-task contract: get_info() may be called from
 *   any task (point-in-time snapshot). Do not invoke start() concurrently on
 *   the same handle without external synchronization; once start() succeeds,
 *   read(), readable_frames(), and stop() must be called from the same task
 *   that called start(). Capture and playback on duplex hardware may be owned
 *   by different tasks.
 */
#ifndef LHAL_IF_V2_AUDIO_INPUT_H_
#define LHAL_IF_V2_AUDIO_INPUT_H_

#define LHAL_IF_V2_AUDIO_IN_ABI_ID 0x02000001u

#include "format.h"
#if !defined(LHAL_IF_V2_AUDIO_FORMAT_ABI_ID) || (LHAL_IF_V2_AUDIO_FORMAT_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/audio/format.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lhal_if_v2_audio_in_ops_s {
    /*
     * Member requirements: get_info, start, stop, and read are REQUIRED
     * (a valid handle's ops must provide them). readable_frames and query_ext
     * may be NULL; a NULL readable_frames behaves as LHAL_IF_V2_UNSUPPORTED
     * (with CAP_BUFFER_LEVEL cleared) and a NULL query_ext yields NULL for
     * every ID.
     *
     * Query default format, opposite-direction active constraint, capability
     * flags, and current stream state.
     * Returns LHAL_IF_V2_INVALID_ARGUMENT if out_info is NULL.
     */
    lhal_if_v2_status_t (*get_info)(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info);

    /*
     * Start capture with an explicit PCM format (STOPPED -> RUNNING).
     *
     * Contract:
     * - `format` MUST be non-NULL with non-zero sample_rate_hz, valid
     *   sample_format, non-zero channels, and flags == 0; otherwise returns
     *   LHAL_IF_V2_INVALID_ARGUMENT without side effects.
     * - Unsupported sample rate, sample format, or channel count returns
     *   LHAL_IF_V2_UNSUPPORTED without silent resampling or conversion.
     * - If already RUNNING, or if a paired opposite-direction stream on shared
     *   hardware is running with an incompatible format (or any supported
     *   format when LHAL_IF_V2_AUDIO_CAP_HALF_DUPLEX is set), returns
     *   LHAL_IF_V2_INVALID_STATE without disturbing the active stream.
     * - On any failure, the stream remains STOPPED and callers MUST NOT pair
     *   stop() with a failed start().
     */
    lhal_if_v2_status_t (*start)(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format);

    /*
     * Stop capture (RUNNING -> STOPPED) and release underlying stream access.
     *
     * Contract:
     * - `flags` is a bitmask of LHAL_IF_V2_AUDIO_STOP_* (unknown bits return
     *   LHAL_IF_V2_INVALID_ARGUMENT with *out_stopped = 0).
     * - `out_stopped` (optional; ignored when NULL) is set to:
     *   - 1 if this call closed the running session (including when teardown
     *     or an unrecoverable unlock fault returned an error; callers must NOT
     *     retry stop()).
     *   - 0 if no session was closed (invalid token, not running, wrong task,
     *     re-entrant call, or a retryable release step failed and remains
     *     pending).
     * - If a retryable stop step failed (*out_stopped == 0), subsequent read()
     *   calls MUST fail with LHAL_IF_V2_INVALID_STATE until the owning task
     *   retries stop() and observes *out_stopped == 1 (or the provider is
     *   destroyed/ended).
     * - Stopping or failing input MUST NOT stop or invalidate a paired output
     *   handle on duplex hardware.
     */
    lhal_if_v2_status_t (*stop)(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped);

    /*
     * Synchronously read interleaved PCM frames from the input stream.
     *
     * Contract:
     * - `frames` has capacity for `frame_count` interleaved frames in the
     *   active format (1 frame = all channels at one sample instant).
     * - `out_frames` (optional; ignored when NULL) receives the number of whole
     *   frames written to `frames` (set to 0 on early argument/state failure).
     * - `frame_count == 0` returns LHAL_IF_V2_OK with *out_frames = 0 (after
     *   token, running-state, and owning-task checks).
     * - NULL `frames` with frame_count > 0, or byte-length overflow, returns
     *   LHAL_IF_V2_INVALID_ARGUMENT without side effects.
     * - Synchronous buffer lifetime: `frames` is not referenced after read()
     *   returns, regardless of status.
     * - `timeout_us`:
     *   - 0: non-blocking attempt (returns LHAL_IF_V2_WOULD_BLOCK if 0 frames
     *     are captured).
     *   - UINT32_MAX: wait indefinitely (platform tick limits may still return
     *     early with LHAL_IF_V2_TIMEOUT_ERROR on some RTOS targets).
     *   - Other positive values: wait up to timeout_us microseconds (very
     *     large finite values may be clamped to platform tick limits).
     * - For a non-empty request:
     *   - If >= 1 whole frame is captured before expiry, returns LHAL_IF_V2_OK
     *     with *out_frames == captured count (short read is normal).
     *   - If 0 frames are captured: timeout_us == 0 returns
     *     LHAL_IF_V2_WOULD_BLOCK; finite/infinite wait expiry returns
     *     LHAL_IF_V2_TIMEOUT_ERROR. Finite non-streaming sources (e.g. memory
     *     or file buffers without an active producer) may return
     *     LHAL_IF_V2_END_OF_STREAM (or WOULD_BLOCK/TIMEOUT_ERROR immediately)
     *     without waiting when exhausted.
     * - Buffer overruns drop oldest unread frames and continue without error.
     */
    lhal_if_v2_status_t (*read)(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                size_t* out_frames);

    /*
     * Query an estimate of captured frames currently available without
     * blocking. Sets *out_frames = 0 on any failure.
     * - Returns LHAL_IF_V2_UNSUPPORTED when LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL
     *   is unset.
     * - Returns LHAL_IF_V2_INVALID_STATE when not RUNNING or called from a
     *   non-owning task.
     */
    lhal_if_v2_status_t (*readable_frames)(void* ctx, uint64_t token, size_t* out_frames);

    /* Query optional extension table by immutable 32-bit ID (NULL if unsupported). */
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);
} lhal_if_v2_audio_in_ops_t;

/* Value-type borrowed audio input handle (trivially copyable). */
typedef struct lhal_if_v2_audio_in_handle_s {
    void* ctx;
    const lhal_if_v2_audio_in_ops_t* ops;
    uint64_t token;
} lhal_if_v2_audio_in_handle_t;

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_AUDIO_INPUT_H_ */
