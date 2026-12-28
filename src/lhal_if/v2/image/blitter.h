/* SPDX-License-Identifier: MIT
 *
 * Minimal C-ABI contract for synchronous 2D pixel buffer blit and fill.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Layout-fixed for a given LHAL_IF_V2_BLITTER_ABI_ID per target ABI once
 *   published (pre-release ABI is not yet finalized). After publication, do
 *   not append fields to structs under the same ABI ID; extensions (such as
 *   async submission or alpha blending) use new struct names and query_ext().
 * - No node graphs, arbitrary affine DDA, or filter pipelines belong here.
 * - `token == 0` is always invalid across all lhal_if/v2 handle categories.
 * - Providers must NOT silently allocate large bounce buffers behind the
 *   caller's back. Hardware providers that require buffer capacity/alignment
 *   metadata (not carried by `lhal_if_v2_image_view_t`) receive `(base, size)`
 *   registrations at provider construction/configuration time and return
 *   LHAL_IF_V2_UNSUPPORTED without side effects for unregistered or
 *   incompatible views.
 */
#ifndef LHAL_IF_V2_IMAGE_BLITTER_H_
#define LHAL_IF_V2_IMAGE_BLITTER_H_

#define LHAL_IF_V2_BLITTER_ABI_ID 0x02000001u

#include "view.h"
#if !defined(LHAL_IF_V2_IMAGE_VIEW_ABI_ID) || (LHAL_IF_V2_IMAGE_VIEW_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/view.h included"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Capability flags reported by get_info(). */
enum {
    LHAL_IF_V2_BLITTER_CAP_NONE      = 0x00u,
    LHAL_IF_V2_BLITTER_CAP_CONVERT   = (1u << 0), /* Cross-format pixel conversion supported */
    LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP = (1u << 1), /* sibling_endian_id byte-swap supported */
    LHAL_IF_V2_BLITTER_CAP_FILL      = (1u << 2), /* fill_rect() supported */
    LHAL_IF_V2_BLITTER_CAP_TRANSFORM =
        (1u << 3), /* 90-degree rotation / mirror flags supported (not necessarily for every format) */
    LHAL_IF_V2_BLITTER_CAP_SCALE       = (1u << 4), /* Src/dst dimension scaling supported */
    LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE = (1u << 5), /* On OK return, dst writes are visible to DMA/scan-out */
    LHAL_IF_V2_BLITTER_CAP_ASYNC       = (1u << 6)  /* EXT_ASYNC non-blocking submission supported */
};

/* Extension IDs for query_ext(). */
enum {
    LHAL_IF_V2_BLITTER_EXT_ASYNC        = 0x02000001u,
    LHAL_IF_V2_BLITTER_EXT_COMPOSE      = 0x02000002u,
    LHAL_IF_V2_BLITTER_EXT_PRIVATE_BASE = 0x4C480000u, /* Reserved for same-build internal extensions */
    LHAL_IF_V2_BLITTER_EXT_PRIVATE_END  = 0x4C48FFFFu
};

/* Operation flags for blit(). Unknown bits MUST return LHAL_IF_V2_INVALID_ARGUMENT.
 * ROT_* is applied first, then MIRROR_X / MIRROR_Y flip the rotated result along the destination axes.
 * ROT_90 / ROT_270 swap width and height: a blit scales unless dst is src->height wide and src->width high
 * (for the other orientations, unless dst and src have the same size). */
enum {
    LHAL_IF_V2_BLITTER_FLAG_NONE     = 0x00u,
    LHAL_IF_V2_BLITTER_FLAG_ROT_90   = (1u << 0), /* Clockwise 90 degrees */
    LHAL_IF_V2_BLITTER_FLAG_ROT_180  = (1u << 1), /* Clockwise 180 degrees */
    LHAL_IF_V2_BLITTER_FLAG_ROT_270  = ((1u << 0) | (1u << 1)),
    LHAL_IF_V2_BLITTER_FLAG_ROT_MASK = 0x03u,
    LHAL_IF_V2_BLITTER_FLAG_MIRROR_X = (1u << 2),
    LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y = (1u << 3),
    LHAL_IF_V2_BLITTER_FLAG_FAST     = (1u << 4) /* Lower bits of widened channels may be anything (see blit()) */
};

typedef struct lhal_if_v2_blitter_info_s {
    uint32_t caps;           /* Bitmask of LHAL_IF_V2_BLITTER_CAP_* */
    uint16_t dst_addr_align; /* Required destination base-address alignment in bytes (>= 1) */
    uint16_t dst_size_align; /* Required destination allocation-size alignment in bytes (>= 1) */
} lhal_if_v2_blitter_info_t;

typedef struct lhal_if_v2_blitter_ops_s {
    /*
     * Member requirements: get_info and blit are REQUIRED (a valid handle's
     * ops must provide them). fill_rect and query_ext may be NULL; a NULL
     * fill_rect behaves as LHAL_IF_V2_UNSUPPORTED and a NULL query_ext yields
     * NULL for every ID.
     *
     * Query blitter capability flags and destination alignment requirements.
     * Returns LHAL_IF_V2_INVALID_ARGUMENT if out_info is NULL.
     */
    lhal_if_v2_status_t (*get_info)(void* ctx, uint64_t token, lhal_if_v2_blitter_info_t* out_info);

    /*
     * Synchronously copy / convert pixels from `src` view into `dst` view.
     *
     * Contract:
     * - NULL dst/src/data/format, stride_bytes == 0, |stride_bytes| smaller
     *   than required row bytes, or unknown flags return
     *   LHAL_IF_V2_INVALID_ARGUMENT without side effects.
     * - If either view has width == 0 or height == 0: when both views are
     *   empty (0 area), returns LHAL_IF_V2_OK (no-op); when only one view is
     *   empty, returns LHAL_IF_V2_INVALID_ARGUMENT.
     * - Source and destination memory regions must not overlap; overlapping
     *   views are undefined unless explicitly documented by a provider.
     * - Unsupported format pair, unsupported transform/scaling, or hardware
     *   alignment/registration mismatch MUST return LHAL_IF_V2_UNSUPPORTED
     *   without modifying `dst` (so explicit composite fallback providers can
     *   safely retry on CPU).
     * - Conversions without scaling, rotated and mirrored ones included, widen
     *   channels by bit replication (maximum becomes 255) on every provider, so
     *   the result does not depend on which one ran. A provider that widens
     *   differently MUST return LHAL_IF_V2_UNSUPPORTED for them. Channel
     *   widening under scaling is provider-defined.
     * - FLAG_FAST trades that promise for speed: each widened channel only
     *   keeps the upper bits the source format holds (5/6/5 for RGB565), and
     *   the bits below them may differ between providers (white may become
     *   F8 FC F8). Providers without a faster path ignore the flag.
     * - On LHAL_IF_V2_OK return, `dst` writes are complete and `src->data`
     *   may be reused immediately. If CAP_DMA_VISIBLE is reported, `dst`
     *   writes are also guaranteed visible in physical memory to DMA/scan-out.
     */
    lhal_if_v2_status_t (*blit)(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                const lhal_if_v2_image_const_view_t* src, uint32_t flags);

    /*
     * Synchronously fill `dst` view with a single native-format raw pixel value.
     *
     * `raw_color` encoding matches display.h::fill_rect():
     * - Sub-byte formats (1/2/4 bpp): lower `bpp` bits hold pixel/index value.
     * - Byte-multiple formats: `byte[i] = (raw_color >> (8*i)) & 0xFF` matches
     *   `dst->format` in-memory pixel byte order.
     * - `flags` is reserved (must be 0; unknown bits return INVALID_ARGUMENT).
     * - Empty view (width == 0 || height == 0) returns LHAL_IF_V2_OK (no-op)
     *   after pointer/format/stride/flags validation.
     */
    lhal_if_v2_status_t (*fill_rect)(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst, uint32_t raw_color,
                                     uint32_t flags);

    /* Query optional extension table by immutable 32-bit ID (NULL if unsupported). */
    const void* (*query_ext)(void* ctx, uint64_t token, uint32_t ext_id);
} lhal_if_v2_blitter_ops_t;

/*
 * Optional asynchronous blit extension (`LHAL_IF_V2_BLITTER_EXT_ASYNC`).
 *
 * Contract:
 * - Providers returning a non-NULL table MUST populate both `submit_blit` and
 *   `wait_idle` (neither may be NULL), and MUST advertise
 *   `LHAL_IF_V2_BLITTER_CAP_ASYNC` iff this extension is supported.
 * - submit_blit() enqueues a blit without waiting for that blit's hardware
 *   completion (it may block on backpressure if the hardware queue is full
 *   until a slot becomes free). Unknown `flags` return
 *   LHAL_IF_V2_INVALID_ARGUMENT. Caller MUST keep `src->data` immutable until
 *   a subsequent wait_idle() returns LHAL_IF_V2_OK, and must not read/write
 *   `dst` rows touched by pending ops before wait_idle() (DMA blitters may
 *   invalidate/writeback at row and cache-line granularity).
 * - Unsupported format/alignment/transform returns LHAL_IF_V2_UNSUPPORTED
 *   without side effects (same pre-submission guarantee as blit()).
 * - Pixel results follow the same rules as blit(), including channel widening.
 * - Synchronous blit() / fill_rect() / compose() returning LHAL_IF_V2_OK guarantee that
 *   all prior pending async operations on the same handle have completed
 *   (including empty-rect no-ops). Non-OK returns (e.g. UNSUPPORTED) do NOT
 *   guarantee drain; callers falling back to CPU writes MUST call wait_idle()
 *   first.
 * - After wait_idle() returns LHAL_IF_V2_OK, the CPU may also read the written
 *   `dst` pixels (providers invalidate cached lines where needed).
 * - wait_idle(timeout_us == 0) is a non-blocking poll returning
 *   LHAL_IF_V2_BUSY while operations remain in flight; finite `timeout_us`
 *   returns LHAL_IF_V2_TIMEOUT_ERROR on expiry; `UINT32_MAX` waits
 *   indefinitely.
 */
typedef struct lhal_if_v2_blitter_ext_async_s {
    lhal_if_v2_status_t (*submit_blit)(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                       const lhal_if_v2_image_const_view_t* src, uint32_t flags);
    lhal_if_v2_status_t (*wait_idle)(void* ctx, uint64_t token, uint32_t timeout_us);
} lhal_if_v2_blitter_ext_async_t;

/* Additional bits of lhal_if_v2_compose_params_t::flags. Bits 0-7 belong to LHAL_IF_V2_BLITTER_FLAG_*. */
enum {
    LHAL_IF_V2_COMPOSE_FLAG_OPACITY   = (1u << 8), /* `opacity` is valid (otherwise 255) */
    LHAL_IF_V2_COMPOSE_FLAG_COLOR_KEY = (1u << 9)  /* `color_key` is valid (otherwise no key) */
};

/* All zero = draw `src` over `dst` with the alpha of `src`, fully opaque, without a color key. */
typedef struct lhal_if_v2_compose_params_s {
    uint32_t flags;      /* LHAL_IF_V2_BLITTER_FLAG_ROT_* / MIRROR_* | LHAL_IF_V2_COMPOSE_FLAG_* */
    uint32_t color_key;  /* Raw `src` pixel, encoded like fill_rect()'s raw_color; 0 without COLOR_KEY */
    uint8_t opacity;     /* 0 (nothing drawn) - 255 (as is); 0 without OPACITY */
    uint8_t reserved[3]; /* Must be 0 */
} lhal_if_v2_compose_params_t;

/*
 * Optional composition extension (`LHAL_IF_V2_BLITTER_EXT_COMPOSE`). A non-NULL
 * query_ext() result means it is available (there is no capability flag);
 * `compose` is then never NULL.
 *
 * compose() draws `src` over the pixels already in `dst`, which must be
 * readable. Views, sizes, orientation, overlap, completion and DMA visibility
 * follow blit(). For each pixel, in this order:
 * 1. A source pixel whose raw value, alpha bits included, equals `color_key`
 *    leaves `dst` unchanged.
 * 2. A = (alpha * (opacity + 1)) >> 8, with alpha 255 for formats without one.
 *    A == 0 leaves `dst` unchanged.
 * 3. Both pixels are widened by bit replication and mixed. Alpha is straight
 *    (not premultiplied). An opaque `dst` pixel, which includes every format
 *    without alpha, stays opaque and each color channel becomes
 *    round((src * A + dst * (255 - A)) / 255). For a `dst` pixel with alpha D,
 *    using W = 255 * A + D * (255 - A), the alpha becomes round(W / 255) and
 *    each color channel round((src * 255 * A + dst * D * (255 - A)) / W). Halves
 *    round up.
 * 4. The result is stored like a blit() from RGBA8888.
 * Without source alpha and opacity nothing is mixed, so this also copies between
 * equal formats that cannot be widened, such as INDEX8.
 *
 * Contract:
 * - These values are exact: a provider that computes anything else MUST return
 *   LHAL_IF_V2_UNSUPPORTED.
 * - LHAL_IF_V2_INVALID_ARGUMENT: invalid views as for blit(), NULL `params`,
 *   unknown flags, non-zero `reserved`, a non-zero `opacity` / `color_key`
 *   without its flag, or `color_key` bits beyond the source pixel. Two empty
 *   views return LHAL_IF_V2_OK once these checks pass.
 * - LHAL_IF_V2_UNSUPPORTED: scaling, FLAG_FAST, or a format the provider
 *   cannot compose. `dst` is not modified, so retrying elsewhere is safe. After
 *   any other error `dst` may already be drawn; drawing again would mix twice.
 * - To add fields later, define a new extension ID with a new struct.
 */
typedef struct lhal_if_v2_blitter_ext_compose_s {
    lhal_if_v2_status_t (*compose)(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                   const lhal_if_v2_image_const_view_t* src, const lhal_if_v2_compose_params_t* params);
} lhal_if_v2_blitter_ext_compose_t;

/*
 * Value-type borrowed blitter handle (trivially copyable).
 * `token == 0` is always invalid (static/local providers use a non-zero token e.g. 1u).
 */
typedef struct lhal_if_v2_blitter_handle_s {
    void* ctx;
    const lhal_if_v2_blitter_ops_t* ops;
    uint64_t token;
} lhal_if_v2_blitter_handle_t;

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_IMAGE_BLITTER_H_ */
