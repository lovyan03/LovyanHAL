// SPDX-License-Identifier: MIT
// Native unit tests for pixel_convert.hpp (Exact / Fast RGBA8888 widening and path selection).
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/blitter.hpp>
#include <lhal/v2/hal/display/pixel_convert.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

using lhal::v2::display::ConvertQuality;
using lhal::v2::display::CpuBlitter;
using lhal::v2::display::PixelConverter;
using lhal::v2::display::resolveConverter;

namespace {

using Fmt = lhal_if_v2_pixel_format_t;

const std::array<Fmt, 8>& formats()
{
    static const std::array<Fmt, 8> kAll = {lhal_if_v2_pixel_format_gray8(),     lhal_if_v2_pixel_format_rgb332(),
                                            lhal_if_v2_pixel_format_rgb565_le(), lhal_if_v2_pixel_format_rgb565_be(),
                                            lhal_if_v2_pixel_format_rgb888(),    lhal_if_v2_pixel_format_bgr888(),
                                            lhal_if_v2_pixel_format_rgba8888(),  lhal_if_v2_pixel_format_bgra8888()};
    return kAll;
}

uint8_t widen(uint32_t v, unsigned bits)
{
    uint32_t out = 0u;
    for (int shift = 8 - static_cast<int>(bits); shift > -static_cast<int>(bits); shift -= static_cast<int>(bits)) {
        out |= (shift >= 0) ? (v << shift) : (v >> -shift);
    }
    return static_cast<uint8_t>(out);
}

struct Rgba {
    uint8_t r, g, b, a;
};

// Independent per-pixel reference, written from the format definitions.
Rgba decode(Fmt f, const uint8_t* p)
{
    switch (f->format_id) {
        case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
            return {p[0], p[0], p[0], 255u};
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB332:
            return {widen(p[0] >> 5, 3), widen((p[0] >> 2) & 7u, 3), widen(p[0] & 3u, 2), 255u};
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE: {
            const bool be    = f->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE;
            const uint32_t v = be ? (p[0] * 256u + p[1]) : (p[1] * 256u + p[0]);
            return {widen(v >> 11, 5), widen((v >> 5) & 63u, 6), widen(v & 31u, 5), 255u};
        }
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
            return {p[0], p[1], p[2], 255u};
        case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
            return {p[2], p[1], p[0], 255u};
        case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
            return {p[0], p[1], p[2], p[3]};
        default:
            return {p[2], p[1], p[0], p[3]};
    }
}

void encode(Fmt f, uint8_t* p, Rgba c)
{
    const uint32_t v565 = (c.r / 8u) * 2048u + (c.g / 4u) * 32u + c.b / 8u;
    switch (f->format_id) {
        case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
            p[0] = static_cast<uint8_t>((77u * c.r + 150u * c.g + 29u * c.b + 128u) / 256u);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB332:
            p[0] = static_cast<uint8_t>((c.r / 32u) * 32u + (c.g / 32u) * 4u + c.b / 64u);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
            p[0] = static_cast<uint8_t>(v565);
            p[1] = static_cast<uint8_t>(v565 >> 8);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE:
            p[0] = static_cast<uint8_t>(v565 >> 8);
            p[1] = static_cast<uint8_t>(v565);
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
            p[0] = c.r, p[1] = c.g, p[2] = c.b;
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
            p[0] = c.b, p[1] = c.g, p[2] = c.r;
            break;
        case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
            p[0] = c.r, p[1] = c.g, p[2] = c.b, p[3] = c.a;
            break;
        default:
            p[0] = c.b, p[1] = c.g, p[2] = c.r, p[3] = c.a;
            break;
    }
}

// Every 8/16-bit source value; wider formats get a varied byte pattern.
std::vector<uint8_t> sourceRow(Fmt f, uint32_t& count)
{
    count = (f->bytes_per_pixel == 1u) ? 256u : 65536u;
    std::vector<uint8_t> v(static_cast<size_t>(count) * f->bytes_per_pixel);
    for (uint32_t i = 0u; i < count; ++i) {
        for (uint32_t b = 0u; b < f->bytes_per_pixel; ++b) {
            v[i * f->bytes_per_pixel + b] =
                static_cast<uint8_t>(f->bytes_per_pixel <= 2u ? (i >> (8u * b)) : ((i * 2654435761u) >> (8u * b)));
        }
    }
    return v;
}

// Custom format sharing RGB332 storage. Each function leaves its own mark so
// the test can tell which one the resolver picked.
void markExact(uint8_t* d, const uint8_t*, uint32_t n)
{
    std::memset(d, 0xFF, n * 4u);
}
void markFast(uint8_t* d, const uint8_t*, uint32_t n)
{
    std::memset(d, 0x00, n * 4u);
}
const lhal_if_v2_pixel_format_ext_convert_t kMark565{&markExact, &markFast, nullptr, {5u, 6u, 5u, 8u}, {}};
const lhal_if_v2_pixel_format_ext_convert_t kMarkNoAlpha{&markExact, &markFast, nullptr, {8u, 8u, 8u, 7u}, {}};

template <const lhal_if_v2_pixel_format_ext_convert_t* Ext>
const void* queryMark(Fmt, uint32_t id)
{
    return id == LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT ? Ext : nullptr;
}

template <const lhal_if_v2_pixel_format_ext_convert_t* Ext>
Fmt markFormat()
{
    static const lhal_if_v2_pixel_format_desc_t d = {
        LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM, 0u, "MARK", 8u, 1u, 1u, 1u, 3u, 0u, 0u, 0u, 0u, 0u, &queryMark<Ext>};
    return &d;
}

bool pickedFast(Fmt dst, Fmt src, ConvertQuality q)
{
    const PixelConverter c = resolveConverter(dst, src, q);
    EXPECT_TRUE(c.valid());
    uint8_t in = 0u;
    uint8_t out[4]{0x55u, 0x55u, 0x55u, 0x55u};
    c.convertRow(out, &in, 1u);
    EXPECT_TRUE(out[0] == 0x00u || out[0] == 0xFFu);
    return out[0] == 0x00u;
}

}  // namespace

TEST(PixelConvert, ExactMatchesReferenceForEveryPairAndAlignment)
{
    for (Fmt src : formats()) {
        uint32_t count                 = 0u;
        const std::vector<uint8_t> row = sourceRow(src, count);
        for (Fmt dst : formats()) {
            SCOPED_TRACE(std::string(src->name) + " -> " + dst->name);
            const PixelConverter c = resolveConverter(dst, src);
            ASSERT_TRUE(c.valid());
            std::vector<uint8_t> want(static_cast<size_t>(count) * dst->bytes_per_pixel);
            for (uint32_t i = 0u; i < count; ++i) {
                encode(dst, &want[i * dst->bytes_per_pixel], decode(src, &row[i * src->bytes_per_pixel]));
            }
            for (size_t mis = 0u; mis < 4u; ++mis) {
                alignas(4) static uint8_t in[65536u * 4u + 8u];
                alignas(4) static uint8_t out[65536u * 4u + 8u];
                std::memcpy(in + mis, row.data(), row.size());
                std::memset(out, 0xA5, sizeof(out));
                const size_t off = 3u - mis;
                c.convertRow(out + off, in + mis, count);
                EXPECT_EQ(std::memcmp(out + off, want.data(), want.size()), 0) << "misalign " << mis;
                for (size_t i = 0u; i < off; ++i) {
                    EXPECT_TRUE(out[i] == 0xA5u);
                }
                EXPECT_TRUE(out[off + want.size()] == 0xA5u);
            }
        }
    }
}

TEST(PixelConvert, ShortAndChunkBoundaryCounts)
{
    const Fmt src = lhal_if_v2_pixel_format_rgb565_be();
    for (Fmt dst : formats()) {
        const PixelConverter c = resolveConverter(dst, src);
        for (uint32_t n : {0u, 1u, 2u, 3u, 63u, 64u, 65u, 128u, 129u}) {
            std::vector<uint8_t> in(n * 2u + 1u);
            for (size_t i = 0u; i < in.size(); ++i) {
                in[i] = static_cast<uint8_t>(i * 37u + 11u);
            }
            std::vector<uint8_t> out(static_cast<size_t>(n) * dst->bytes_per_pixel + 4u, 0xA5u);
            std::vector<uint8_t> want = out;
            for (uint32_t i = 0u; i < n; ++i) {
                encode(dst, &want[i * dst->bytes_per_pixel], decode(src, &in[i * 2u]));
            }
            c.convertRow(out.data(), in.data(), n);
            EXPECT_EQ(out, want) << dst->name << " n=" << n;
        }
    }
}

TEST(PixelConvert, SwapHandlesEveryAlignmentCountAndInPlace)
{
    const auto c = resolveConverter(lhal_if_v2_pixel_format_rgb565_be(), lhal_if_v2_pixel_format_rgb565_le());
    ASSERT_TRUE(c.valid());
    alignas(4) uint8_t in[96];
    for (size_t i = 0u; i < sizeof(in); ++i) {
        in[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    for (size_t src_off = 0u; src_off < 4u; ++src_off) {
        for (size_t dst_off = 0u; dst_off < 4u; ++dst_off) {
            for (uint32_t count = 0u; count <= 40u; ++count) {
                alignas(4) uint8_t out[96];
                std::memset(out, 0xA5, sizeof(out));
                uint8_t want[96];
                std::memset(want, 0xA5, sizeof(want));
                for (size_t i = 0u; i < count * 2u; ++i) {
                    want[dst_off + i] = in[src_off + (i ^ 1u)];
                }
                c.convertRow(out + dst_off, in + src_off, count);
                EXPECT_EQ(std::memcmp(out, want, sizeof(out)), 0)
                    << "src " << src_off << " dst " << dst_off << " count " << count;
            }
        }
        alignas(4) uint8_t buf[96];
        std::memcpy(buf, in, sizeof(buf));
        c.convertRow(buf + src_off, buf + src_off, 40u);
        c.convertRow(buf + src_off, buf + src_off, 40u);
        EXPECT_EQ(std::memcmp(buf, in, sizeof(buf)), 0) << "in place " << src_off;
    }
}

TEST(PixelConvert, FastKeepsPromisedBitsAndOpaqueAlpha)
{
    for (Fmt src : {lhal_if_v2_pixel_format_rgb565_le(), lhal_if_v2_pixel_format_rgb565_be()}) {
        uint32_t count                 = 0u;
        const std::vector<uint8_t> row = sourceRow(src, count);
        std::vector<uint8_t> exact(count * 4u), fast(count * 4u);
        const Fmt rgba = lhal_if_v2_pixel_format_rgba8888();
        resolveConverter(rgba, src, ConvertQuality::Exact).convertRow(exact.data(), row.data(), count);
        resolveConverter(rgba, src, ConvertQuality::Fast).convertRow(fast.data(), row.data(), count);
        const uint8_t mask[4] = {0xF8u, 0xFCu, 0xF8u, 0xFFu};
        size_t broken         = 0u;
        for (size_t i = 0u; i < exact.size(); ++i) {
            broken += ((exact[i] ^ fast[i]) & mask[i % 4u]) != 0u;
        }
        EXPECT_EQ(broken, 0u);
        EXPECT_NE(exact, fast);  // Otherwise Fast was not selected at all.
    }
}

TEST(PixelConvert, FastIsAutomaticOnlyWhenOutputCannotChange)
{
    const Fmt mark = markFormat<&kMark565>();
    for (Fmt dst : formats()) {
        const uint32_t id   = dst->format_id;
        const bool lossless = id == LHAL_IF_V2_PIXEL_FMT_ID_RGB332 || id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE ||
                              id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE;
        EXPECT_EQ(pickedFast(dst, mark, ConvertQuality::Exact), lossless) << dst->name;
        EXPECT_TRUE(pickedFast(dst, mark, ConvertQuality::Fast)) << dst->name;
    }
    // Alpha counts too: RGB888 ignores it, BGRA8888 stores it.
    const Fmt no_alpha = markFormat<&kMarkNoAlpha>();
    EXPECT_TRUE(pickedFast(lhal_if_v2_pixel_format_rgb888(), no_alpha, ConvertQuality::Exact));
    EXPECT_FALSE(pickedFast(lhal_if_v2_pixel_format_bgra8888(), no_alpha, ConvertQuality::Exact));
}

TEST(PixelConvert, InvalidWithoutUsableTables)
{
    const Fmt mark = markFormat<&kMark565>();  // from_rgba8 == NULL
    EXPECT_FALSE(resolveConverter(mark, lhal_if_v2_pixel_format_rgb888()).valid());
    EXPECT_FALSE(resolveConverter(lhal_if_v2_pixel_format_rgb888(), nullptr).valid());
    EXPECT_FALSE(resolveConverter(nullptr, lhal_if_v2_pixel_format_rgb888()).valid());
    EXPECT_FALSE(resolveConverter(lhal_if_v2_pixel_format_rgb888(), lhal_if_v2_pixel_format_index8()).valid());
    EXPECT_FALSE(resolveConverter(lhal_if_v2_pixel_format_mono1_msb(), lhal_if_v2_pixel_format_mono1_msb()).valid());
    EXPECT_TRUE(resolveConverter(mark, mark).valid());  // Same format needs no table.
    EXPECT_FALSE(PixelConverter{}.valid());
}

namespace {

uint8_t g_marker = 0u;
void fromMark(uint8_t* d, const uint8_t* s, uint32_t n)
{
    g_marker = s[0];
    std::memset(d, 0x3C, n * 2u);
}
// ignored_bits left out, as a careless provider would.
const lhal_if_v2_pixel_format_ext_convert_t kFromOnly{nullptr, nullptr, &fromMark, {}, {}};
const void* queryFromOnly(Fmt, uint32_t id)
{
    return id == LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT ? &kFromOnly : nullptr;
}
const lhal_if_v2_pixel_format_desc_t kCustom16{
    LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM, 0u, "DST16", 16u, 2u, 1u, 2u, 3u, 0u, 0u, 0u, 0u, 0u, &queryFromOnly};

}  // namespace

TEST(PixelConvert, OmittedIgnoredBitsKeepExact)
{
    const uint8_t in = 0u;
    uint8_t out[2]{};
    resolveConverter(&kCustom16, markFormat<&kMark565>()).convertRow(out, &in, 1u);
    EXPECT_EQ(g_marker, 0xFFu);  // markExact ran
}

TEST(PixelConvert, MissingSiblingDoesNotMatchCustomFormat)
{
    // A registered 16-bit format without a sibling (0) and a custom one (ID 0).
    static const lhal_if_v2_pixel_format_desc_t src      = {0x7FFF0001u, 0u, "SRC16", 16u, 2u, 1u, 2u,
                                                            3u,          0u, 0u,      0u,  0u, 0u, &queryMark<&kMark565>};
    static const lhal_if_v2_pixel_format_desc_t no_table = {
        LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM, 0u, "NONE16", 16u, 2u, 1u, 2u, 3u, 0u, 0u, 0u, 0u, 0u, nullptr};
    const uint8_t in[2] = {0x12u, 0x34u};
    uint8_t out[2]{};
    resolveConverter(&kCustom16, &src).convertRow(out, in, 1u);
    EXPECT_EQ(out[0], 0x3Cu);
    EXPECT_FALSE(resolveConverter(&no_table, &src).valid());
}

TEST(PixelConvert, RgbaSideNeedsNoTable)
{
    const Fmt rgba = lhal_if_v2_pixel_format_rgba8888();
    EXPECT_TRUE(resolveConverter(rgba, markFormat<&kMark565>()).valid());
    EXPECT_FALSE(resolveConverter(markFormat<&kMark565>(), rgba).valid());
    EXPECT_TRUE(resolveConverter(&kCustom16, rgba).valid());
    EXPECT_FALSE(resolveConverter(rgba, &kCustom16).valid());
    EXPECT_FALSE(pickedFast(rgba, markFormat<&kMark565>(), ConvertQuality::Exact));
}

TEST(PixelConvert, CpuBlitterUsesCustomTableAndExactWidening)
{
    CpuBlitter cpu;
    uint8_t in[2] = {0xFFu, 0xFFu};
    uint8_t out[3]{};
    lhal_if_v2_image_view_t dst{};
    dst.data = out, dst.format = lhal_if_v2_pixel_format_rgb888(), dst.stride_bytes = 3, dst.width = 1u,
    dst.height = 1u;
    lhal_if_v2_image_const_view_t src{};
    src.data = in, src.format = lhal_if_v2_pixel_format_rgb565_le(), src.stride_bytes = 2, src.width = 1u,
    src.height   = 1u;
    const auto h = cpu.handle().raw();
    EXPECT_EQ(h.ops->blit(h.ctx, h.token, &dst, &src, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(out[0] & out[1] & out[2], 0xFF);

    in[0]            = 0u;
    src.format       = markFormat<&kMark565>();
    src.stride_bytes = 1;
    std::memset(out, 0, sizeof(out));
    EXPECT_EQ(h.ops->blit(h.ctx, h.token, &dst, &src, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(out[0] & out[1] & out[2], 0xFF);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
