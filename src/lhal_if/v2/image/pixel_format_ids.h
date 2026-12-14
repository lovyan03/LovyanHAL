/* SPDX-License-Identifier: MIT
 *
 * Standard pixel format ID registry for lhal_if/v2/image.
 *
 * Rules:
 * - Pure C11 / C++17 compatible, zero external dependencies.
 * - Intentionally uses per-macro #ifndef guards (no file-wide include guard)
 *   so that coexisting header copies from different minor releases form a
 *   clean union without redefinition or missing-identifier errors.
 * - All IDs are unsigned 32-bit constants (0 is reserved for custom formats).
 * - Multi-byte RGB/BGR/RGBA/BGRA formats are named in memory byte order:
 *     RGB888   -> [R, G, B]
 *     RGBA8888 -> [R, G, B, A]
 *     BGRA8888 -> [B, G, R, A]
 * - 16-bit RGB565 explicitly separates endianness:
 *     RGB565_LE -> memory [G2..0|B4..0, R4..0|G5..3]
 *     RGB565_BE -> memory [R4..0|G5..3, G2..0|B4..0] (byte-swapped, SPI LCD)
 */

#ifndef LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM
#define LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM 0x00000000u
#endif

/* Monochrome / Grayscale (0x01xx) */
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_MONO1_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_MONO1_MSB 0x00000101u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_MONO1_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_MONO1_LSB 0x00000102u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_GRAY2_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_GRAY2_MSB 0x00000103u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_GRAY2_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_GRAY2_LSB 0x00000104u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_GRAY4_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_GRAY4_MSB 0x00000105u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_GRAY4_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_GRAY4_LSB 0x00000106u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_GRAY8
#define LHAL_IF_V2_PIXEL_FMT_ID_GRAY8 0x00000107u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_ALPHA8
#define LHAL_IF_V2_PIXEL_FMT_ID_ALPHA8 0x00000108u
#endif

/* Palette / Indexed (0x02xx) */
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX1_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX1_MSB 0x00000201u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX1_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX1_LSB 0x00000202u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX2_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX2_MSB 0x00000203u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX2_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX2_LSB 0x00000204u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX4_MSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX4_MSB 0x00000205u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX4_LSB
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX4_LSB 0x00000206u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_INDEX8
#define LHAL_IF_V2_PIXEL_FMT_ID_INDEX8 0x00000207u
#endif

/* Direct RGB / RGBA (0x03xx) */
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGB332
#define LHAL_IF_V2_PIXEL_FMT_ID_RGB332 0x00000301u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE
#define LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE 0x00000302u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE
#define LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE 0x00000303u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGB666_24
#define LHAL_IF_V2_PIXEL_FMT_ID_RGB666_24 0x00000304u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGB888
#define LHAL_IF_V2_PIXEL_FMT_ID_RGB888 0x00000305u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_BGR888
#define LHAL_IF_V2_PIXEL_FMT_ID_BGR888 0x00000306u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGBX8888
#define LHAL_IF_V2_PIXEL_FMT_ID_RGBX8888 0x00000307u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_BGRX8888
#define LHAL_IF_V2_PIXEL_FMT_ID_BGRX8888 0x00000308u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888
#define LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888 0x00000309u
#endif
#ifndef LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888
#define LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888 0x0000030Au
#endif
