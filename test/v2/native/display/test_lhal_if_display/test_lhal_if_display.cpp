// SPDX-License-Identifier: MIT
// Native gtest for lhal_if/v2/image/{pixel_format_ids,pixel_format,view,display}.{h,hpp}
// and the zero-dependency FramebufferDisplay provider.
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/framebuffer.hpp>
#include <lhal_if/v2/image/display.hpp>

#include <array>
#include <cstdint>
#include <cstring>

extern "C" {
lhal_if_v2_status_t lhal_if_display_c11_probe(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                              uint32_t raw_color);
int lhal_if_display_c11_equals_rgb565_be(lhal_if_v2_pixel_format_t other);
}

using lhal::v2::display::FramebufferDisplay;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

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

    // Reserved flags rejected
    EXPECT_EQ(h.fillRect({0u, 0u, 1u, 1u}, 0xFFu, 1u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.flush(nullptr, 0u, 1u), LHAL_IF_V2_INVALID_ARGUMENT);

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

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
