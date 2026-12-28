/* SPDX-License-Identifier: MIT
 *
 * Open-extensible fixed C-ABI pixel format descriptor for lhal_if/v2/image.
 *
 * Rules:
 * - Header-only, zero external dependencies (C11 / C++17 compatible).
 * - Byte-fixed for a given LHAL_IF_V2_PIXEL_FORMAT_ABI_ID per target ABI.
 *   Never append fields to structs under this ABI ID; conversion or sampling
 *   tables are attached via query_ext(self, ext_id).
 * - Standard descriptors provided by this header are pure metadata with
 *   query_ext == NULL so unused conversion code is never linked.
 * - Same non-zero `format_id` guarantees identical pixel storage layout and
 *   channel semantics across TUs/libraries; extension availability MUST be
 *   queried on the concrete descriptor instance (never cached by format_id).
 */
#ifndef LHAL_IF_V2_IMAGE_PIXEL_FORMAT_H_
#define LHAL_IF_V2_IMAGE_PIXEL_FORMAT_H_

#define LHAL_IF_V2_PIXEL_FORMAT_ABI_ID 0x02000001u

#include "../common.h"
#if !defined(LHAL_IF_V2_COMMON_ABI_ID) || (LHAL_IF_V2_COMMON_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/common.h included"
#endif

#include "pixel_format_ids.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct lhal_if_v2_pixel_format_desc_s lhal_if_v2_pixel_format_desc_t;
typedef const lhal_if_v2_pixel_format_desc_t* lhal_if_v2_pixel_format_t;

/* Bit order for sub-byte horizontally packed formats. */
enum { LHAL_IF_V2_BIT_ORDER_MSB_FIRST = 0u, LHAL_IF_V2_BIT_ORDER_LSB_FIRST = 1u };

/* Byte order for multi-byte formats. */
enum {
    LHAL_IF_V2_BYTE_ORDER_NONE   = 0u, /* 1 byte or sub-byte */
    LHAL_IF_V2_BYTE_ORDER_LITTLE = 1u,
    LHAL_IF_V2_BYTE_ORDER_BIG    = 2u
};

/* Descriptor property flags. */
enum {
    LHAL_IF_V2_PIXEL_FMT_FLAG_NONE       = 0x00u,
    LHAL_IF_V2_PIXEL_FMT_FLAG_HAS_ALPHA  = (1u << 0),
    LHAL_IF_V2_PIXEL_FMT_FLAG_IS_INDEXED = (1u << 1)
};

/*
 * Pure-data pixel format descriptor with a single optional extension hook.
 *
 * Contract for `query_ext`:
 * - Optional (may be NULL; standard descriptors in this header set NULL).
 * - Returned table lifetime MUST be at least as long as `self`.
 * - For a given `(self, ext_id)`, MUST always return the same pointer.
 */
struct lhal_if_v2_pixel_format_desc_s {
    uint32_t format_id;         /* LHAL_IF_V2_PIXEL_FMT_ID_* (0 = custom) */
    uint32_t sibling_endian_id; /* Endian-swapped sibling format_id (0 = none) */
    const char* name;           /* Human-readable ASCII name (e.g. "RGB565_BE") */

    /* Geometry / horizontal packing metadata */
    uint8_t bits_per_pixel;    /* e.g. 1, 2, 4, 8, 12, 16, 24, 32 */
    uint8_t bytes_per_pixel;   /* Ceil bytes per pixel */
    uint8_t pixels_per_unit;   /* Pixels per packing unit (1bpp=8, 12bpp=2, 16bpp=1) */
    uint8_t bytes_per_unit;    /* Bytes per packing unit (1bpp=1, 12bpp=3, 16bpp=2) */
    uint8_t channel_count;     /* Number of channels (1..4) */
    uint8_t bit_order;         /* LHAL_IF_V2_BIT_ORDER_* */
    uint8_t byte_order;        /* LHAL_IF_V2_BYTE_ORDER_* */
    uint8_t flags;             /* Bitmask of LHAL_IF_V2_PIXEL_FMT_FLAG_* */
    uint16_t max_palette_size; /* Max palette entries if indexed (0 otherwise) */
    uint16_t reserved;         /* Must be 0 */

    /* Optional extension table query (conversion / DDA / engine hooks). */
    const void* (*query_ext)(lhal_if_v2_pixel_format_t self, uint32_t ext_id);
};

/* Extension IDs for query_ext(). */
enum { LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT = 0x02000001u };

/*
 * Row conversion to/from RGBA8888 (`LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT`).
 *
 * Contract:
 * - Functions convert `count` consecutive pixels. `dst` and `src` do not
 *   overlap and are NOT guaranteed to be aligned.
 * - `to_rgba8` widens channels by bit replication so the maximum becomes 255,
 *   and writes alpha 255 if the format has none (`to_rgba8_fast` as well).
 *   It may be NULL if the format cannot be a source, as may `from_rgba8` if the
 *   format cannot be a destination.
 * - `to_rgba8_fast` (optional, NULL = use `to_rgba8`) must match `to_rgba8` in
 *   the upper `fast_bits[c]` bits of each channel, and these must cover all bits
 *   the format stores for that channel. Lower bits are unspecified,
 *   so the maximum may be below 255.
 * - `ignored_bits[c]` is how many lower bits of each channel `from_rgba8`
 *   ignores: 0 when the output is rounded or mixes channels, 8 for a channel
 *   that is not read. When these cover every bit the source leaves unspecified
 *   (`fast_bits[c] + ignored_bits[c] >= 8` for all channels), the result cannot
 *   change and `to_rgba8_fast` is used automatically.
 * - Both arrays are in R, G, B, A order with values 0 to 8. Zero is always the
 *   safe choice.
 */
typedef struct lhal_if_v2_pixel_format_ext_convert_s {
    void (*to_rgba8)(uint8_t* dst, const uint8_t* src, uint32_t count);
    void (*to_rgba8_fast)(uint8_t* dst, const uint8_t* src, uint32_t count);
    void (*from_rgba8)(uint8_t* dst, const uint8_t* src, uint32_t count);
    uint8_t fast_bits[4];
    uint8_t ignored_bits[4];
} lhal_if_v2_pixel_format_ext_convert_t;

/* Read-only palette view (for set_palette / conversion inputs). */
typedef struct lhal_if_v2_palette_view_s {
    const void* data;                 /* Palette entry array (non-owning) */
    lhal_if_v2_pixel_format_t format; /* Format of each palette entry */
    uint16_t count;                   /* Number of valid entries */
    uint16_t reserved;                /* Must be 0 */
} lhal_if_v2_palette_view_t;

/* Writable palette buffer view (for get_palette outputs). */
typedef struct lhal_if_v2_palette_mut_view_s {
    void* data;                       /* Caller-owned writable entry buffer */
    lhal_if_v2_pixel_format_t format; /* Requested/actual format of each entry */
    uint16_t capacity;                /* Buffer capacity in entries */
    uint16_t count;                   /* Out: number of entries written */
} lhal_if_v2_palette_mut_view_t;

/* Cross-TU / cross-library format layout equality check. */
static inline int lhal_if_v2_pixel_format_equals(lhal_if_v2_pixel_format_t a, lhal_if_v2_pixel_format_t b)
{
    if (a == b) {
        return 1;
    }
    return (a != NULL && b != NULL && a->format_id != LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM && a->format_id == b->format_id);
}

/* Packed row byte length for `width` pixels (0 if invalid or width == 0). */
static inline uint32_t lhal_if_v2_pixel_row_bytes(lhal_if_v2_pixel_format_t fmt, uint16_t width)
{
    if (fmt == NULL || fmt->pixels_per_unit == 0u || width == 0u) {
        return 0u;
    }
    uint32_t units = ((uint32_t)width + (uint32_t)fmt->pixels_per_unit - 1u) / (uint32_t)fmt->pixels_per_unit;
    return units * (uint32_t)fmt->bytes_per_unit;
}

/* Query optional extension table on a pixel format descriptor. */
static inline const void* lhal_if_v2_pixel_format_query_ext(lhal_if_v2_pixel_format_t fmt, uint32_t ext_id)
{
    if (fmt == NULL || fmt->query_ext == NULL) {
        return NULL;
    }
    return fmt->query_ext(fmt, ext_id);
}

/* ============================================================================
 * Standard pure-data pixel format accessors (query_ext == NULL).
 * Unreferenced accessors emit zero .rodata/.text bytes.
 * ============================================================================ */

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_mono1_msb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_MONO1_MSB,
                                                        0u,
                                                        "MONO1_MSB",
                                                        1u,
                                                        1u,
                                                        8u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_mono1_lsb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_MONO1_LSB,
                                                        0u,
                                                        "MONO1_LSB",
                                                        1u,
                                                        1u,
                                                        8u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_LSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_gray2_msb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_GRAY2_MSB,
                                                        0u,
                                                        "GRAY2_MSB",
                                                        2u,
                                                        1u,
                                                        4u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_gray4_msb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_GRAY4_MSB,
                                                        0u,
                                                        "GRAY4_MSB",
                                                        4u,
                                                        1u,
                                                        2u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_gray8(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_GRAY8,
                                                        0u,
                                                        "GRAY8",
                                                        8u,
                                                        1u,
                                                        1u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_index1_msb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_INDEX1_MSB,
                                                        0u,
                                                        "INDEX1_MSB",
                                                        1u,
                                                        1u,
                                                        8u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_IS_INDEXED,
                                                        2u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_index4_msb(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_INDEX4_MSB,
                                                        0u,
                                                        "INDEX4_MSB",
                                                        4u,
                                                        1u,
                                                        2u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_IS_INDEXED,
                                                        16u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_index8(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_INDEX8,
                                                        0u,
                                                        "INDEX8",
                                                        8u,
                                                        1u,
                                                        1u,
                                                        1u,
                                                        1u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_IS_INDEXED,
                                                        256u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_rgb332(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_RGB332,
                                                        0u,
                                                        "RGB332",
                                                        8u,
                                                        1u,
                                                        1u,
                                                        1u,
                                                        3u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_rgb565_le(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE,
                                                        LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE,
                                                        "RGB565_LE",
                                                        16u,
                                                        2u,
                                                        1u,
                                                        2u,
                                                        3u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_LITTLE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_rgb565_be(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE,
                                                        LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE,
                                                        "RGB565_BE",
                                                        16u,
                                                        2u,
                                                        1u,
                                                        2u,
                                                        3u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_BIG,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_rgb888(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_RGB888,
                                                        0u,
                                                        "RGB888",
                                                        24u,
                                                        3u,
                                                        1u,
                                                        3u,
                                                        3u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_bgr888(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_BGR888,
                                                        0u,
                                                        "BGR888",
                                                        24u,
                                                        3u,
                                                        1u,
                                                        3u,
                                                        3u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_NONE,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_rgba8888(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888,
                                                        0u,
                                                        "RGBA8888",
                                                        32u,
                                                        4u,
                                                        1u,
                                                        4u,
                                                        4u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_HAS_ALPHA,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

static inline lhal_if_v2_pixel_format_t lhal_if_v2_pixel_format_bgra8888(void)
{
    static const lhal_if_v2_pixel_format_desc_t desc = {LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888,
                                                        0u,
                                                        "BGRA8888",
                                                        32u,
                                                        4u,
                                                        1u,
                                                        4u,
                                                        4u,
                                                        LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
                                                        LHAL_IF_V2_BYTE_ORDER_NONE,
                                                        LHAL_IF_V2_PIXEL_FMT_FLAG_HAS_ALPHA,
                                                        0u,
                                                        0u,
                                                        NULL};
    return &desc;
}

#ifdef __cplusplus
}
#endif

#endif /* LHAL_IF_V2_IMAGE_PIXEL_FORMAT_H_ */
