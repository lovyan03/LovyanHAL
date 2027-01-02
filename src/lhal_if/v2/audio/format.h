/* SPDX-License-Identifier: MIT
 *
 * Common fixed C-ABI types and extension definitions for lhal_if/v2/audio.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Layout-fixed for a given LHAL_IF_V2_AUDIO_FORMAT_ABI_ID per target ABI once
 *   published (pre-release ABI is not yet finalized). After publication, do
 *   not append fields to structs under the same ABI ID; extensions use new
 *   struct names and query_ext().
 * - No decoding, mixing, resampling, or software volume scaling belongs here.
 * - `token == 0` is always invalid across all lhal_if/v2 handle categories.
 */
#ifndef LHAL_IF_V2_AUDIO_FORMAT_H_
#define LHAL_IF_V2_AUDIO_FORMAT_H_

#define LHAL_IF_V2_AUDIO_FORMAT_ABI_ID 0x02000001u

#include "../common.h"
#if !defined(LHAL_IF_V2_COMMON_ABI_ID) || (LHAL_IF_V2_COMMON_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/common.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Interleaved PCM sample format IDs.
 * Baseline requirement across providers is S16_LE (mono/stereo interleaved).
 * Other IDs are reserved for future/optional support; unsupported formats
 * MUST return LHAL_IF_V2_UNSUPPORTED without silent conversion. */
enum {
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_UNKNOWN = 0x0000u,
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE  = 0x0001u, /* Signed 16-bit little-endian (baseline) */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_U8      = 0x0002u, /* Unsigned 8-bit */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S8      = 0x0003u, /* Signed 8-bit */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_BE  = 0x0004u, /* Signed 16-bit big-endian */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_3LE = 0x0005u, /* Signed 24-bit packed 3-byte LE */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_LE  = 0x0006u, /* Signed 24-bit in 32-bit LE container */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_S32_LE  = 0x0007u, /* Signed 32-bit little-endian */
    LHAL_IF_V2_AUDIO_SAMPLE_FMT_F32_LE  = 0x0008u  /* IEEE-754 32-bit float little-endian */
};

/* Stream lifecycle states reported by get_info(). */
enum { LHAL_IF_V2_AUDIO_STATE_STOPPED = 0u, LHAL_IF_V2_AUDIO_STATE_RUNNING = 1u };

/* Capability flags reported by get_info().
 * Each CAP_EXT_* bit is set if and only if query_ext() for the matching
 * extension ID returns non-NULL for a live handle. */
enum {
    LHAL_IF_V2_AUDIO_CAP_NONE = 0x00u,
    /* writable_frames() / readable_frames() reports a meaningful live estimate.
     * When unset (e.g. remote bus or non-buffered sinks), callers must not
     * spin-wait on level queries and should use write()/read() with timeout_us. */
    LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL = (1u << 0),
    LHAL_IF_V2_AUDIO_CAP_EXT_GAIN     = (1u << 1), /* query_ext(EXT_GAIN) != NULL */
    LHAL_IF_V2_AUDIO_CAP_EXT_POWER    = (1u << 2), /* query_ext(EXT_POWER) != NULL */
    LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN    = (1u << 3), /* Output only: query_ext(EXT_DRAIN) != NULL */
    /* Paired opposite direction shares half-duplex pins/controller: whenever
     * peer_active_format.sample_rate_hz != 0, start() fails with
     * LHAL_IF_V2_INVALID_STATE for any supported format until the peer stops
     * (INVALID_ARGUMENT / UNSUPPORTED validation takes precedence). */
    LHAL_IF_V2_AUDIO_CAP_HALF_DUPLEX = (1u << 4)
};

/* Flags for stop(). Unknown bits MUST return LHAL_IF_V2_INVALID_ARGUMENT. */
enum { LHAL_IF_V2_AUDIO_STOP_NONE = 0x00u };

/* Value-type interleaved PCM format descriptor (8 bytes, no pointers). */
typedef struct lhal_if_v2_audio_format_s {
    uint32_t sample_rate_hz; /* Sample rate in Hz (0 = unset / no peer constraint) */
    uint16_t sample_format;  /* LHAL_IF_V2_AUDIO_SAMPLE_FMT_* */
    uint8_t channels;        /* Logical channel count (1 = mono, 2 = L/R interleaved stereo) */
    uint8_t flags;           /* Reserved; must be 0 */
} lhal_if_v2_audio_format_t;

/* Stream capability and state snapshot returned by get_info() (24 bytes). */
typedef struct lhal_if_v2_audio_info_s {
    /* Native format guaranteed to be valid for standalone start() (resource
     * contention aside). */
    lhal_if_v2_audio_format_t default_format;
    /* Active format of the paired opposite direction on shared hardware
     * (sample_rate_hz == 0 when the peer is stopped or no peer is paired).
     * - Full-duplex (CAP_HALF_DUPLEX unset): start() must match this format.
     * - Half-duplex (CAP_HALF_DUPLEX set): any non-zero sample_rate_hz means
     *   shared hardware is occupied and start() returns INVALID_STATE for any
     *   supported format until the peer stops. */
    lhal_if_v2_audio_format_t peer_active_format;
    uint32_t caps;       /* Bitmask of LHAL_IF_V2_AUDIO_CAP_* */
    uint8_t state;       /* LHAL_IF_V2_AUDIO_STATE_* */
    uint8_t reserved[3]; /* Must be 0 */
} lhal_if_v2_audio_info_t;

/* ============================================================================
 * Pure-C inline helpers (non-ABI convenience functions)
 * ============================================================================ */

/* Bytes per single channel sample for a known format ID (0 if unknown). */
static inline size_t lhal_if_v2_audio_sample_bytes(uint16_t sample_format)
{
    switch (sample_format) {
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_U8:
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S8:
            return 1u;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE:
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_BE:
            return 2u;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_3LE:
            return 3u;
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_LE:
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_S32_LE:
        case LHAL_IF_V2_AUDIO_SAMPLE_FMT_F32_LE:
            return 4u;
        default:
            return 0u;
    }
}

/* Bytes per interleaved frame (all channels at one sample instant), or 0 if invalid. */
static inline size_t lhal_if_v2_audio_frame_bytes(const lhal_if_v2_audio_format_t* fmt)
{
    if (fmt == NULL || fmt->channels == 0u || fmt->flags != 0u) {
        return 0u;
    }
    return lhal_if_v2_audio_sample_bytes(fmt->sample_format) * (size_t)fmt->channels;
}

/* Non-zero if both pointers are non-NULL and represent the exact same format. */
static inline int lhal_if_v2_audio_format_equals(const lhal_if_v2_audio_format_t* a, const lhal_if_v2_audio_format_t* b)
{
    if (a == NULL || b == NULL) {
        return 0;
    }
    return a->sample_rate_hz == b->sample_rate_hz && a->sample_format == b->sample_format &&
           a->channels == b->channels && a->flags == b->flags;
}

/* ============================================================================
 * Optional Extension Contracts (queried via ops->query_ext)
 * ============================================================================ */

/* Reserved for internal extensions shared within a single build.
 * No stable ABI is implied for IDs in this inclusive range. */
#define LHAL_IF_V2_AUDIO_EXT_PRIVATE_BASE 0x4C480000u
#define LHAL_IF_V2_AUDIO_EXT_PRIVATE_END  0x4C48FFFFu

/* --- EXT 1: Hardware Gain / Volume & Mute --- */
#define LHAL_IF_V2_AUDIO_EXT_GAIN 0x41554401u

/* Gain/volume range in 0.01 dB (centi-dB, 0 = unity gain). */
typedef struct lhal_if_v2_audio_gain_range_s {
    int16_t min_centi_db;   /* Minimum supported level in 0.01 dB */
    int16_t max_centi_db;   /* Maximum supported level in 0.01 dB (min <= max) */
    uint16_t step_centi_db; /* Nominal step size in 0.01 dB (0 = continuous / non-uniform) */
    uint16_t step_count;    /* Discrete steps from min to max (0 = unspecified) */
} lhal_if_v2_audio_gain_range_t;

/* Hardware gain/volume and mute control (no software PCM scaling).
 * Individual entries may be NULL or return LHAL_IF_V2_UNSUPPORTED.
 * Threading: not synchronized by default; call from the owning task or under
 * an external lock (matching lhal_if/v2/image/display.h EXT_POWER). */
typedef struct lhal_if_v2_audio_ext_gain_s {
    lhal_if_v2_status_t (*get_range)(void* ctx, uint64_t token, lhal_if_v2_audio_gain_range_t* out_range);
    /* Apply requested gain in 0.01 dB (clamped/quantized to hardware steps).
     * If out_applied_centi_db is non-NULL, writes the actual applied value on OK. */
    lhal_if_v2_status_t (*set_gain)(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied_centi_db);
    lhal_if_v2_status_t (*get_gain)(void* ctx, uint64_t token, int16_t* out_centi_db);
    /* Mute is independent of gain (0 = unmuted, non-zero = muted). */
    lhal_if_v2_status_t (*set_mute)(void* ctx, uint64_t token, uint8_t muted);
    lhal_if_v2_status_t (*get_mute)(void* ctx, uint64_t token, uint8_t* out_muted);
} lhal_if_v2_audio_ext_gain_t;

/* --- EXT 2: Power / Sleep --- */
#define LHAL_IF_V2_AUDIO_EXT_POWER 0x41554402u

/* Individual entries may be NULL or return LHAL_IF_V2_UNSUPPORTED.
 * Shared power on duplex hardware MUST reject powering down while the opposite
 * direction is running (LHAL_IF_V2_INVALID_STATE). */
typedef struct lhal_if_v2_audio_ext_power_s {
    lhal_if_v2_status_t (*set_power)(void* ctx, uint64_t token, uint8_t on);
    lhal_if_v2_status_t (*set_sleep)(void* ctx, uint64_t token, uint8_t sleep);
} lhal_if_v2_audio_ext_power_t;

/* --- EXT 3: Output Drain (only for providers that can verify completion) --- */
#define LHAL_IF_V2_AUDIO_EXT_DRAIN 0x41554403u

typedef struct lhal_if_v2_audio_ext_drain_s {
    /* Wait until all frames previously accepted by write() have been emitted
     * to the output boundary.
     * - timeout_us == 0: non-blocking check (WOULD_BLOCK if still pending).
     * - timeout_us == UINT32_MAX: wait indefinitely.
     * - On TIMEOUT_ERROR / WOULD_BLOCK, stream remains RUNNING so callers may
     *   retry drain(), continue write(), or call stop().
     * - Returns LHAL_IF_V2_INVALID_STATE if not RUNNING or called from a
     *   non-owning task. */
    lhal_if_v2_status_t (*drain)(void* ctx, uint64_t token, uint32_t timeout_us);
} lhal_if_v2_audio_ext_drain_t;

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_AUDIO_FORMAT_H_ */
