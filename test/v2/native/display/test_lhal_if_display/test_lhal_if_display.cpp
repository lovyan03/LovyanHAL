// SPDX-License-Identifier: MIT
// Native gtest for lhal_if/v2/image/{pixel_format_ids,pixel_format,view,display}.{h,hpp}
// and the zero-dependency FramebufferDisplay provider.
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/framebuffer.hpp>
#include <lhal_if/v2/image/display.hpp>
#include <lhal_if/v2/image/display_source.h>

#include <array>
#include <cstdint>
#include <cstring>

extern "C" {
lhal_if_v2_status_t lhal_if_display_c11_probe(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                              uint32_t raw_color);
int lhal_if_display_c11_equals_rgb565_be(lhal_if_v2_pixel_format_t other);
lhal_if_v2_status_t lhal_if_display_source_c11_probe(lhal_if_v2_display_handle_t h, const lhal_if_v2_image_rect_t* rect,
                                                     lhal_if_v2_pixel_format_t fmt);
}

using lhal::v2::display::FramebufferDisplay;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

TEST(FramebufferDisplayTest, RebindDropsPalette)
{
    FramebufferDisplay fb;
    uint8_t px{};
    uint32_t color{};
    const auto fmt = lhal_if_v2_pixel_format_index8();
    ASSERT_EQ(fb.begin(&px, 1, 1, fmt), LHAL_IF_V2_OK);
    ASSERT_EQ(fb.attachPalette(&color, lhal_if_v2_pixel_format_rgba8888(), 1), LHAL_IF_V2_OK);
    ASSERT_NE(fb.handle().extPalette(), nullptr);
    ASSERT_EQ(fb.begin(&px, 1, 1, fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(fb.handle().extPalette(), nullptr);
}

TEST(FramebufferDisplayTest, OverlappingPackedRowsUseForwardPixelOrder)
{
    for (auto fmt : {lhal_if_v2_pixel_format_mono1_msb(), lhal_if_v2_pixel_format_gray2_msb(),
                     lhal_if_v2_pixel_format_gray4_msb()}) {
        const uint16_t unit = fmt->pixels_per_unit;
        std::array<uint8_t, 4> pixels{0x39, 0x42, 0x87, 0x16};
        const std::array<uint8_t, 4> expected{0x39, 0x39, 0x39, 0x39};
        FramebufferDisplay fb;
        ASSERT_EQ(fb.begin(pixels.data(), unit * 4, 1, fmt), LHAL_IF_V2_OK);
        ImageConstView src(pixels.data(), fmt, unit * 3, 1);
        ASSERT_EQ(fb.handle().writeRect(unit, 0, src), LHAL_IF_V2_OK);
        EXPECT_EQ(pixels, expected);
        pixels = {0x39, 0x42, 0x87, 0x16};
        ImageView dst(pixels.data() + 1, fmt, unit * 3, 1);
        ASSERT_EQ(fb.handle().readRect(0, 0, dst), LHAL_IF_V2_OK);
        EXPECT_EQ(pixels, expected);
    }
}

TEST(FramebufferDisplayTest, PackedRowsPreserveNeighbors)
{
    for (auto fmt : {lhal_if_v2_pixel_format_mono1_msb(), lhal_if_v2_pixel_format_mono1_lsb(),
                     lhal_if_v2_pixel_format_gray2_msb(), lhal_if_v2_pixel_format_gray4_msb()}) {
        const uint16_t unit  = fmt->pixels_per_unit;
        const uint16_t width = unit * 4;
        for (uint16_t inset = 0; inset <= 1; ++inset) {
            const uint16_t x = static_cast<uint16_t>(unit + inset);
            const uint16_t w = static_cast<uint16_t>(unit * 3 - 2 * inset);
            std::array<uint8_t, 4> pixels{}, expected{}, out{};
            const std::array<uint8_t, 4> src{0x31, 0x92, 0xAB, 0x7D};
            FramebufferDisplay fb;
            ASSERT_EQ(fb.begin(pixels.data(), width, 1, fmt), LHAL_IF_V2_OK);
            auto h     = fb.handle();
            auto model = [&](bool fill) {
                for (unsigned i = x; i < x + w; ++i) {
                    const unsigned shift =
                        (fmt->bit_order == LHAL_IF_V2_BIT_ORDER_MSB_FIRST ? unit - 1 - i % unit : i % unit) *
                        fmt->bits_per_pixel;
                    const unsigned mask  = ((1u << fmt->bits_per_pixel) - 1u) << shift;
                    const unsigned value = fill ? (1u << shift) : src[i / unit];
                    expected[i / unit]   = static_cast<uint8_t>((expected[i / unit] & ~mask) | (value & mask));
                }
            };
            ASSERT_EQ(h.fillRect({x, 0, w, 1}, 1), LHAL_IF_V2_OK);
            model(true);
            EXPECT_EQ(pixels, expected);
            ImageConstView input(src.data(), fmt, width, 1);
            ASSERT_EQ(h.writeRect(x, 0, input.subView(x, 0, w, 1)), LHAL_IF_V2_OK);
            model(false);
            EXPECT_EQ(pixels, expected);
            ImageView output(out.data(), fmt, width, 1);
            auto view = output.subView(x, 0, w, 1);
            ASSERT_EQ(h.readRect(x, 0, view), LHAL_IF_V2_OK);
            EXPECT_EQ(out, expected);
        }
    }
}

TEST(FillPixels, RepeatsThePixelAndNothingElse)
{
    const uint8_t pixel[4] = {0x12, 0x34, 0x56, 0x78};
    for (size_t bpx = 1; bpx <= 4; ++bpx) {
        for (size_t offset = 0; offset < 4; ++offset) {
            for (size_t count = 0; count <= 70; ++count) {
                uint8_t buf[4 + 70 * 4 + 1];
                std::memset(buf, 0xEE, sizeof(buf));
                lhal::v2::display::fillPixels(buf + offset, pixel, bpx, count);
                for (size_t i = 0; i < sizeof(buf); ++i) {
                    const bool inside = i >= offset && i < offset + count * bpx;
                    ASSERT_EQ(buf[i], inside ? pixel[(i - offset) % bpx] : 0xEE)
                        << "bpx " << bpx << " offset " << offset << " count " << count << " byte " << i;
                }
            }
        }
    }
}

TEST(FillPixels, RowsKeepToTheirRectangle)
{
    const uint8_t pixel[4]   = {0x12, 0x34, 0x56, 0x78};
    constexpr size_t kStride = 80;
    for (size_t bpx = 1; bpx <= 4; ++bpx) {
        for (size_t count : {size_t{1}, size_t{5}, size_t{16}, size_t{17}, size_t{19}}) {
            uint8_t buf[kStride * 4];
            std::memset(buf, 0xEE, sizeof(buf));
            lhal::v2::display::fillPixelRows(buf + kStride + 3, kStride, 2, pixel, bpx, count);
            for (size_t i = 0; i < sizeof(buf); ++i) {
                const size_t row = i / kStride, col = i % kStride;
                const bool inside = (row == 1 || row == 2) && col >= 3 && col < 3 + count * bpx;
                ASSERT_EQ(buf[i], inside ? pixel[(col - 3) % bpx] : 0xEE)
                    << "bpx " << bpx << " count " << count << " byte " << i;
            }
        }
    }
}

TEST(FillPixels, BottomUpRowsKeepToTheirRectangle)
{
    // A framebuffer stored bottom-up starts at its last row and steps back.
    const uint8_t pixel[3]      = {0x12, 0x34, 0x56};
    constexpr ptrdiff_t kStride = 80;
    for (size_t count : {size_t{2}, size_t{17}}) {
        uint8_t buf[kStride * 4];
        std::memset(buf, 0xEE, sizeof(buf));
        lhal::v2::display::fillPixelRows(buf + 2 * kStride + 1, -kStride, 2, pixel, 3, count);
        for (size_t i = 0; i < sizeof(buf); ++i) {
            const size_t row = i / kStride, col = i % kStride;
            const bool inside = (row == 1 || row == 2) && col >= 1 && col < 1 + count * 3;
            ASSERT_EQ(buf[i], inside ? pixel[(col - 1) % 3] : 0xEE) << "count " << count << " byte " << i;
        }
    }

    // Exact buffer edges (row 0 with negative stride, last row with positive stride) must not advance past bounds.
    for (size_t count : {size_t{1}, size_t{17}}) {
        const size_t row_bytes = count * 2u + 2u;
        std::vector<uint8_t> buf(row_bytes * 2u, 0xAAu);
        const uint8_t px2[2] = {0x12u, 0x34u};
        lhal::v2::display::fillPixelRows(buf.data() + row_bytes, -static_cast<ptrdiff_t>(row_bytes), 2u, px2, 2u,
                                         count);
        for (size_t r = 0u; r < 2u; ++r) {
            for (size_t c = 0u; c < row_bytes; ++c) {
                const uint8_t want = (c < count * 2u) ? px2[c % 2u] : 0xAAu;
                ASSERT_EQ(buf[r * row_bytes + c], want);
            }
        }
        std::fill(buf.begin(), buf.end(), 0xBBu);
        lhal::v2::display::fillPixelRows(buf.data() + 2u, static_cast<ptrdiff_t>(row_bytes), 2u, px2, 2u, count);
        for (size_t r = 0u; r < 2u; ++r) {
            for (size_t c = 0u; c < row_bytes; ++c) {
                const uint8_t want = (c >= 2u) ? px2[(c - 2u) % 2u] : 0xBBu;
                ASSERT_EQ(buf[r * row_bytes + c], want);
            }
        }
    }
}

TEST(LhalIfDisplay, Rgb565BeFillWriteReadAndSubView)
{
    std::array<uint8_t, 8 * 4 * 2> fb_mem{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 8u, 4u, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    DisplayHandle h = fb.handle();
    ASSERT_TRUE(h.valid());

    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.width, 8u);
    EXPECT_EQ(info.height, 4u);
    EXPECT_TRUE(lhal_if_v2_pixel_format_equals(info.native_format, lhal_if_v2_pixel_format_rgb565_be()));
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_READ, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB, 0u);

    // RGB565_BE red = [0xF8, 0x00] -> raw_color LSB = byte0 (0xF8), byte1 = 0x00 -> 0x00F8u
    ASSERT_EQ(h.fillRect({0u, 0u, 8u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
    EXPECT_EQ(fb_mem[0], 0xF8u);
    EXPECT_EQ(fb_mem[1], 0x00u);

    // Pure C11 probe writes [0x1F, 0x07] at (2, 1) 2x2
    ASSERT_EQ(lhal_if_display_c11_probe(h, 2u, 1u, 0x071Fu), LHAL_IF_V2_OK);
    const size_t idx = (1u * 8u + 2u) * 2u;
    EXPECT_EQ(fb_mem[idx], 0x1Fu);
    EXPECT_EQ(fb_mem[idx + 1u], 0x07u);

    // Cross-TU format equality check (C11 TU descriptor vs C++ TU descriptor)
    EXPECT_EQ(lhal_if_display_c11_equals_rgb565_be(lhal_if_v2_pixel_format_rgb565_be()), 1);

    // Read back 2x2 rect into a larger buffer's sub-view
    std::array<uint8_t, 4 * 4 * 2> out_mem{};
    ImageView out_full(out_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 4u);
    ImageView out_sub = out_full.subView(1u, 1u, 2u, 2u);
    ASSERT_EQ(h.readRect(2u, 1u, out_sub), LHAL_IF_V2_OK);
    const size_t out_idx = (1u * 4u + 1u) * 2u;
    EXPECT_EQ(out_mem[out_idx], 0x1Fu);
    EXPECT_EQ(out_mem[out_idx + 1u], 0x07u);
}

TEST(LhalIfDisplay, Mono1SubByteNonAlignedSubView)
{
    // 13px wide 1bpp -> 2 bytes/row, 4 rows
    std::array<uint8_t, 2 * 4> fb_mem{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 13u, 4u, lhal_if_v2_pixel_format_mono1_msb()), LHAL_IF_V2_OK);
    DisplayHandle h = fb.handle();

    // Fill x=3..7 (5 pixels) on y=1..2 with 1
    ASSERT_EQ(h.fillRect({3u, 1u, 5u, 2u}, 1u), LHAL_IF_V2_OK);
    // MSB first: bit7=x0, bit6=x1, bit5=x2, bit4..0 = x3..x7 => 0x1F in byte 0, 0x00 in byte 1
    EXPECT_EQ(fb_mem[2], 0x1Fu);
    EXPECT_EQ(fb_mem[3], 0x00u);
    EXPECT_EQ(fb_mem[4], 0x1Fu);

    // Read sub-rect (x=2, y=1, w=6, h=2) into a 13px wide buffer at (x=1, y=0)
    std::array<uint8_t, 2 * 2> read_mem{};
    ImageView dst_root(read_mem.data(), lhal_if_v2_pixel_format_mono1_msb(), 13u, 2u);
    ImageView dst_sub = dst_root.subView(1u, 0u, 6u, 2u);
    ASSERT_EQ(h.readRect(2u, 1u, dst_sub), LHAL_IF_V2_OK);
    // Source x=2..7 was [0,1,1,1,1,1], placed at dst x=1..6 => bits 6..1 = [0,1,1,1,1,1] => 0x3E
    EXPECT_EQ(read_mem[0], 0x3Eu);
    EXPECT_EQ(read_mem[2], 0x3Eu);
}

TEST(LhalIfDisplay, NegativeStrideBottomUp)
{
    // 4x3 GRAY8 buffer stored bottom-up (logical row 0 is physical row 2)
    std::array<uint8_t, 4 * 3> src_buf = {
        20, 21, 22, 23,  // physical row 0 = logical y=2
        10, 11, 12, 13,  // physical row 1 = logical y=1
        0,  1,  2,  3,   // physical row 2 = logical y=0
    };
    std::array<uint8_t, 4 * 3> fb_mem{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 3u, lhal_if_v2_pixel_format_gray8()), LHAL_IF_V2_OK);
    DisplayHandle h = fb.handle();

    ImageConstView bottom_up(src_buf.data() + 8, lhal_if_v2_pixel_format_gray8(), 4u, 3u, -4);
    ASSERT_EQ(h.writeRect(0u, 0u, bottom_up), LHAL_IF_V2_OK);
    EXPECT_EQ(fb_mem[0], 0u);
    EXPECT_EQ(fb_mem[4], 10u);
    EXPECT_EQ(fb_mem[8], 20u);
}

TEST(LhalIfDisplay, ValidationErrorsAndTokenLifecycle)
{
    std::array<uint8_t, 4 * 4> fb_mem{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_gray8()), LHAL_IF_V2_OK);
    DisplayHandle h = fb.handle();

    // token == 0 is invalid
    DisplayHandle bad_zero{lhal_if_v2_display_handle_t{h.raw.ctx, h.raw.ops, 0u}};
    EXPECT_FALSE(bad_zero.valid());
    EXPECT_EQ(bad_zero.flush(), LHAL_IF_V2_CLOSED);

    // stride_bytes == 0 rejected
    std::array<uint8_t, 4> px{};
    lhal_if_v2_image_const_view_t zero_stride{px.data(), lhal_if_v2_pixel_format_gray8(), 0, 2u, 2u, 0u, 0u};
    EXPECT_EQ(h.raw.ops->write_rect(h.raw.ctx, h.raw.token, 0u, 0u, &zero_stride, 0u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Reserved flags rejected (bit 0 is FLUSH_NO_PRESENT)
    EXPECT_EQ(h.fillRect({0u, 0u, 1u, 1u}, 0xFFu, 1u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.flush(nullptr, 0u, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT), LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(nullptr, 0u, 1u << 1), LHAL_IF_V2_INVALID_ARGUMENT);

    // Non-native format & FLAG_ASYNC -> UNSUPPORTED
    ImageConstView wrong_fmt(px.data(), lhal_if_v2_pixel_format_rgb565_le(), 1u, 1u);
    EXPECT_EQ(h.writeRect(0u, 0u, wrong_fmt), LHAL_IF_V2_UNSUPPORTED);
    ImageConstView ok_view(px.data(), lhal_if_v2_pixel_format_gray8(), 1u, 1u);
    EXPECT_EQ(h.writeRect(0u, 0u, ok_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_UNSUPPORTED);

    // end() invalidates copied handle
    fb.end();
    EXPECT_EQ(h.flush(), LHAL_IF_V2_CLOSED);
}

TEST(LhalIfDisplay, DirectFbAndPaletteExtensions)
{
    std::array<uint8_t, 4 * 4> fb_mem{};
    std::array<uint32_t, 16> pal_storage{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_index8()), LHAL_IF_V2_OK);
    ASSERT_EQ(fb.attachPalette(pal_storage.data(), lhal_if_v2_pixel_format_rgba8888(), 16u), LHAL_IF_V2_OK);

    DisplayHandle h    = fb.handle();
    const auto* direct = h.extDirectFb();
    ASSERT_NE(direct, nullptr);

    lhal_if_v2_image_view_t view{};
    ASSERT_EQ(direct->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(direct->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_BUSY);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_BUSY);

    static_cast<uint8_t*>(view.data)[5] = 7u;
    const lhal_if_v2_image_rect_t dirty = {1u, 1u, 1u, 1u};
    ASSERT_EQ(direct->unlock_fb(h.raw.ctx, h.raw.token, &dirty), LHAL_IF_V2_OK);
    EXPECT_TRUE(fb.hasDirtyRect());
    EXPECT_EQ(fb.dirtyRect().x, 1u);
    EXPECT_EQ(fb.dirtyRect().y, 1u);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_OK);

    // EXT_PALETTE set/get with mutable output view
    const auto* pal_ext = h.extPalette();
    ASSERT_NE(pal_ext, nullptr);
    const uint32_t in_colors[2] = {0xFF0000FFu, 0x00FF00FFu};
    const lhal_if_v2_palette_view_t in_view{in_colors, lhal_if_v2_pixel_format_rgba8888(), 2u, 0u};
    ASSERT_EQ(pal_ext->set_palette(h.raw.ctx, h.raw.token, 4u, &in_view), LHAL_IF_V2_OK);

    uint32_t out_colors[4] = {};
    lhal_if_v2_palette_mut_view_t out_view{out_colors, lhal_if_v2_pixel_format_rgba8888(), 4u, 0u};
    ASSERT_EQ(pal_ext->get_palette(h.raw.ctx, h.raw.token, 4u, &out_view), LHAL_IF_V2_OK);
    EXPECT_EQ(out_view.count, 4u);
    EXPECT_EQ(out_colors[0], 0xFF0000FFu);
    EXPECT_EQ(out_colors[1], 0x00FF00FFu);
}

TEST(LhalIfDisplay, CustomPixelFormatAndQueryExt)
{
    static const uint32_t kFakeExtId = 0x54455354u;
    static const int kFakeExtTable   = 42;
    auto query_fn                    = [](lhal_if_v2_pixel_format_t, uint32_t ext_id) -> const void* {
        return (ext_id == kFakeExtId) ? &kFakeExtTable : nullptr;
    };
    const lhal_if_v2_pixel_format_desc_t custom_fmt = {
        LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM,
        0u,
        "CUSTOM_16",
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
        query_fn,
    };

    EXPECT_EQ(lhal_if_v2_pixel_format_query_ext(&custom_fmt, kFakeExtId), &kFakeExtTable);
    EXPECT_EQ(lhal_if_v2_pixel_format_query_ext(&custom_fmt, 0x1234u), nullptr);
    EXPECT_EQ(lhal_if_v2_pixel_format_query_ext(lhal_if_v2_pixel_format_rgb565_le(), kFakeExtId), nullptr);
    EXPECT_EQ(lhal_if_v2_pixel_format_equals(&custom_fmt, &custom_fmt), 1);
    EXPECT_EQ(lhal_if_v2_pixel_format_equals(&custom_fmt, lhal_if_v2_pixel_format_rgb565_le()), 0);
}

TEST(LhalIfDisplay, PaletteClearedOnEndIsLockedAndTokenUniqueness)
{
    std::array<uint8_t, 4 * 4> fb_mem{};
    std::array<uint32_t, 16> pal_storage{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_index8()), LHAL_IF_V2_OK);
    ASSERT_EQ(fb.attachPalette(pal_storage.data(), lhal_if_v2_pixel_format_rgba8888(), 16u), LHAL_IF_V2_OK);
    DisplayHandle h = fb.handle();
    ASSERT_NE(h.extPalette(), nullptr);
    EXPECT_FALSE(fb.isLocked());
    const auto* direct = h.extDirectFb();
    ASSERT_NE(direct, nullptr);
    lhal_if_v2_image_view_t view{};
    ASSERT_EQ(direct->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(fb.isLocked());
    ASSERT_EQ(direct->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);
    EXPECT_FALSE(fb.isLocked());
    const uint64_t old_token = h.raw.token;
    fb.end();
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_index8()), LHAL_IF_V2_OK);
    DisplayHandle h2 = fb.handle();
    EXPECT_EQ(h2.extPalette(), nullptr);  // palette cleared by end()
    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h2.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.caps & LHAL_IF_V2_DISPLAY_CAP_PALETTE, 0u);
    EXPECT_NE(h2.raw.token, old_token);
    // A second live instance gets a different token; the first token does not pass on it.
    FramebufferDisplay other;
    std::array<uint8_t, 4 * 4> other_mem{};
    ASSERT_EQ(other.begin(other_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_index8()), LHAL_IF_V2_OK);
    DisplayHandle oh = other.handle();
    EXPECT_NE(oh.raw.token, h2.raw.token);
    DisplayHandle stale{lhal_if_v2_display_handle_t{oh.raw.ctx, oh.raw.ops, h2.raw.token}};
    EXPECT_EQ(stale.flush(), LHAL_IF_V2_CLOSED);
}

TEST(LhalIfDisplay, InvalidCustomFormatRejected)
{
    const lhal_if_v2_pixel_format_desc_t bad_fmt = {
        LHAL_IF_V2_PIXEL_FMT_ID_CUSTOM, 0u, "BAD_16", 16u, 3u,      1u, 3u, 3u, LHAL_IF_V2_BIT_ORDER_MSB_FIRST,
        LHAL_IF_V2_BYTE_ORDER_LITTLE,   0u, 0u,       0u,  nullptr,
    };
    std::array<uint8_t, 4 * 4 * 3> fb_mem{};
    FramebufferDisplay fb;
    EXPECT_EQ(fb.begin(fb_mem.data(), 4u, 4u, &bad_fmt), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_FALSE(fb.handle().valid());
}

TEST(LhalIfDisplay, SourceExtensionFromPureC)
{
    const lhal_if_v2_image_rect_t rect = {0u, 0u, 2u, 3u};
    std::array<uint8_t, 4 * 4> fb_mem{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), 4u, 4u, lhal_if_v2_pixel_format_gray8()), LHAL_IF_V2_OK);
    // A provider without the extension answers NULL.
    EXPECT_EQ(lhal_if_display_source_c11_probe(fb.handle(), &rect, lhal_if_v2_pixel_format_gray8()),
              LHAL_IF_V2_UNSUPPORTED);

    // A provider that pulls row by row through the C callback.
    static std::array<uint8_t, 6> pulled;
    pulled.fill(0u);
    static const lhal_if_v2_display_ext_source_t ext = {
        [](void*, uint64_t, const lhal_if_v2_image_rect_t* r, lhal_if_v2_pixel_format_t fmt,
           const lhal_if_v2_display_pixel_reader_t* reader, uint32_t) -> lhal_if_v2_status_t {
            const size_t row = lhal_if_v2_pixel_row_bytes(fmt, r->w);
            for (size_t y = 0; y < r->h; ++y) {
                const auto st = reader->read(reader->ctx, pulled.data() + y * row, row);
                if (st != LHAL_IF_V2_OK) return st;
            }
            return LHAL_IF_V2_OK;
        }};
    lhal_if_v2_display_ops_t ops = *fb.handle().raw.ops;
    ops.query_ext                = [](void*, uint64_t, uint32_t id) -> const void* {
        return id == LHAL_IF_V2_DISPLAY_EXT_SOURCE ? &ext : nullptr;
    };
    const lhal_if_v2_display_handle_t h = {fb.handle().raw.ctx, &ops, fb.handle().raw.token};
    EXPECT_EQ(lhal_if_display_source_c11_probe(h, &rect, lhal_if_v2_pixel_format_gray8()), LHAL_IF_V2_OK);
    EXPECT_EQ(pulled, (std::array<uint8_t, 6>{1u, 2u, 3u, 4u, 5u, 6u}));
}

TEST(LhalIfDisplay, NullAccessOpsDisplayHandleAndGuardAreNoOps)
{
    uint8_t buf[4 * 4 * 2] = {};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(buf, 4u, 4u, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);
    auto h = fb.handle();
    ASSERT_EQ(h.raw.ops->begin_access, nullptr);
    ASSERT_EQ(h.raw.ops->end_access, nullptr);
    EXPECT_FALSE(h.hasAccessScope());

    // ABI layout: begin_access / end_access are appended immediately after query_ext.
    static_assert(offsetof(lhal_if_v2_display_ops_t, begin_access) ==
                      offsetof(lhal_if_v2_display_ops_t, query_ext) + sizeof(void*),
                  "begin_access must immediately follow query_ext");
    static_assert(offsetof(lhal_if_v2_display_ops_t, end_access) ==
                      offsetof(lhal_if_v2_display_ops_t, begin_access) + sizeof(void*),
                  "end_access must immediately follow begin_access");

    EXPECT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);

    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        EXPECT_TRUE(guard.ok());
        EXPECT_TRUE(static_cast<bool>(guard));
        EXPECT_EQ(guard.status(), LHAL_IF_V2_OK);
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_OK);
    }

    static_assert(!std::is_copy_constructible<lhal_if::v2::DisplayAccessGuard>::value,
                  "DisplayAccessGuard must not be copy-constructible");
    static_assert(!std::is_copy_assignable<lhal_if::v2::DisplayAccessGuard>::value,
                  "DisplayAccessGuard must not be copy-assignable");
    static_assert(!std::is_move_constructible<lhal_if::v2::DisplayAccessGuard>::value,
                  "DisplayAccessGuard must not be move-constructible");
    static_assert(!std::is_move_assignable<lhal_if::v2::DisplayAccessGuard>::value,
                  "DisplayAccessGuard must not be move-assignable");

    DisplayHandle invalid{};
    EXPECT_FALSE(invalid.hasAccessScope());
    EXPECT_EQ(invalid.beginAccess(), LHAL_IF_V2_CLOSED);
    consumed = true;
    EXPECT_EQ(invalid.endAccess(&consumed), LHAL_IF_V2_CLOSED);
    EXPECT_FALSE(consumed);
    {
        lhal_if::v2::DisplayAccessGuard guard{invalid};
        EXPECT_FALSE(guard.ok());
        EXPECT_EQ(guard.status(), LHAL_IF_V2_CLOSED);
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_CLOSED);
    }
}

TEST(LhalIfDisplay, HalfNullAccessOpsReturnUnsupportedWithoutCalling)
{
    uint8_t buf[4 * 4 * 2] = {};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(buf, 4u, 4u, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    static int calls = 0;
    calls            = 0;
    auto dummy_begin = [](void*, uint64_t) -> lhal_if_v2_status_t {
        ++calls;
        return LHAL_IF_V2_OK;
    };
    auto dummy_end = [](void*, uint64_t, uint8_t* out_consumed) -> lhal_if_v2_status_t {
        ++calls;
        if (out_consumed != nullptr) {
            *out_consumed = 1u;
        }
        return LHAL_IF_V2_OK;
    };

    lhal_if_v2_display_ops_t begin_only = *fb.handle().raw.ops;
    begin_only.begin_access             = dummy_begin;
    begin_only.end_access               = nullptr;
    DisplayHandle h_begin{lhal_if_v2_display_handle_t{fb.handle().raw.ctx, &begin_only, fb.handle().raw.token}};
    EXPECT_FALSE(h_begin.hasAccessScope());
    EXPECT_EQ(h_begin.beginAccess(), LHAL_IF_V2_UNSUPPORTED);
    bool consumed = true;
    EXPECT_EQ(h_begin.endAccess(&consumed), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_FALSE(consumed);
    EXPECT_EQ(calls, 0);

    lhal_if_v2_display_ops_t end_only = *fb.handle().raw.ops;
    end_only.begin_access             = nullptr;
    end_only.end_access               = dummy_end;
    DisplayHandle h_end{lhal_if_v2_display_handle_t{fb.handle().raw.ctx, &end_only, fb.handle().raw.token}};
    EXPECT_FALSE(h_end.hasAccessScope());
    EXPECT_EQ(h_end.beginAccess(), LHAL_IF_V2_UNSUPPORTED);
    consumed = true;
    EXPECT_EQ(h_end.endAccess(&consumed), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_FALSE(consumed);
    EXPECT_EQ(calls, 0);
}

TEST(LhalIfDisplay, DisplayAccessGuardFollowsConsumedOutputAndIsInactiveOnBeginFailure)
{
    uint8_t buf[4 * 4 * 2] = {};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(buf, 4u, 4u, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    struct Probe {
        lhal_if_v2_status_t begin_rv = LHAL_IF_V2_OK;
        lhal_if_v2_status_t end_rv   = LHAL_IF_V2_OK;
        uint8_t end_consumed         = 1u;
        int begin_calls              = 0;
        int end_calls                = 0;
    } probe{};

    lhal_if_v2_display_ops_t ops = *fb.handle().raw.ops;
    ops.begin_access             = [](void* ctx, uint64_t) -> lhal_if_v2_status_t {
        auto* p = static_cast<Probe*>(ctx);
        ++p->begin_calls;
        return p->begin_rv;
    };
    ops.end_access = [](void* ctx, uint64_t, uint8_t* out_consumed) -> lhal_if_v2_status_t {
        auto* p = static_cast<Probe*>(ctx);
        ++p->end_calls;
        if (out_consumed != nullptr) {
            *out_consumed = p->end_consumed;
        }
        return p->end_rv;
    };
    DisplayHandle h{lhal_if_v2_display_handle_t{&probe, &ops, 1u}};
    EXPECT_TRUE(h.hasAccessScope());

    // Begin failure: guard stays inactive and neither finish() nor dtor calls end_access.
    probe.begin_rv = LHAL_IF_V2_BUSY;
    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        EXPECT_FALSE(guard.ok());
        EXPECT_EQ(guard.status(), LHAL_IF_V2_BUSY);
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_BUSY);
    }
    EXPECT_EQ(probe.begin_calls, 1);
    EXPECT_EQ(probe.end_calls, 0);

    // Unconsumed finish (e.g. BUSY from callback): guard retains ownership for retry.
    probe.begin_rv     = LHAL_IF_V2_OK;
    probe.end_rv       = LHAL_IF_V2_BUSY;
    probe.end_consumed = 0u;
    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        ASSERT_TRUE(guard.ok());
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_BUSY);
        EXPECT_EQ(probe.end_calls, 1);
        probe.end_rv       = LHAL_IF_V2_OK;
        probe.end_consumed = 1u;
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_OK);
        EXPECT_EQ(probe.end_calls, 2);
    }
    // Already released on consumed finish(): dtor does not call end_access again.
    EXPECT_EQ(probe.end_calls, 2);

    // If finish() is unconsumed and caller does not retry, dtor retries end_access once.
    probe.end_rv       = LHAL_IF_V2_BUSY;
    probe.end_consumed = 0u;
    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        ASSERT_TRUE(guard.ok());
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_BUSY);
        EXPECT_EQ(probe.end_calls, 3);
        probe.end_rv       = LHAL_IF_V2_OK;
        probe.end_consumed = 1u;
    }
    EXPECT_EQ(probe.end_calls, 4);

    // Consumed finish returning an error (sticky or close error): guard releases
    // ownership immediately, preserves the error on repeat finish(), and dtor does not retry.
    probe.end_rv       = LHAL_IF_V2_IO_ERROR;
    probe.end_consumed = 1u;
    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        ASSERT_TRUE(guard.ok());
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(probe.end_calls, 5);
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(probe.end_calls, 5);
    }
    EXPECT_EQ(probe.end_calls, 5);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
