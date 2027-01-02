// SPDX-License-Identifier: MIT
// Native unit tests for copyRect().
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/copy_rect.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

using lhal::v2::display::copyRect;

namespace {

constexpr uint16_t kW = 16u;
constexpr uint16_t kH = 9u;

struct Frame {
    Frame(lhal_if_v2_pixel_format_t format, uint16_t x, uint16_t y, bool down)
    {
        const int32_t pitch = static_cast<int32_t>(lhal_if_v2_pixel_row_bytes(format, kW + 8u)) + 3;
        bytes.resize(static_cast<size_t>(pitch) * (kH + 4u));
        for (size_t i = 0u; i < bytes.size(); ++i) {
            bytes[i] = static_cast<uint8_t>((i * 2654435761u) >> 11);
        }
        view.data         = down ? bytes.data() : bytes.data() + pitch * (kH + 3);
        view.format       = format;
        view.stride_bytes = down ? pitch : -pitch;
        view.width        = kW;
        view.height       = kH;
        view.x            = x;
        view.y            = y;
    }
    uint8_t* byteAt(uint32_t x, uint32_t y)  // `x` in packing units
    {
        const auto* f = view.format;
        return static_cast<uint8_t*>(view.data) + static_cast<ptrdiff_t>(view.y + y) * view.stride_bytes +
               (view.x / f->pixels_per_unit + x) * f->bytes_per_unit;
    }
    std::vector<uint8_t> bytes;
    lhal_if_v2_image_view_t view{};
};

}  // namespace

TEST(CopyRect, EveryMoveMatchesACopyThroughATemporary)
{
    const lhal_if_v2_pixel_format_t formats[] = {lhal_if_v2_pixel_format_rgb332(), lhal_if_v2_pixel_format_rgb565_le(),
                                                 lhal_if_v2_pixel_format_rgb888(), lhal_if_v2_pixel_format_rgba8888(),
                                                 lhal_if_v2_pixel_format_gray4_msb()};
    for (const auto format : formats) {
        const uint16_t per_unit = format->pixels_per_unit;
        const uint32_t bytes    = format->bytes_per_unit;
        for (const bool down : {true, false}) {
            Frame original(format, static_cast<uint16_t>(2u * per_unit), 1u, down);
            const lhal_if_v2_image_rect_t src{static_cast<uint16_t>(2u * per_unit), 2u,
                                              static_cast<uint16_t>(5u * per_unit), 5u};
            for (uint16_t dst_y = 0u; dst_y + src.h <= kH; ++dst_y) {
                for (uint16_t dst_x = 0u; dst_x + src.w <= kW; dst_x = static_cast<uint16_t>(dst_x + per_unit)) {
                    Frame got  = original;
                    Frame want = original;
                    got.view.data =
                        got.bytes.data() + (static_cast<uint8_t*>(original.view.data) - original.bytes.data());
                    want.view.data =
                        want.bytes.data() + (static_cast<uint8_t*>(original.view.data) - original.bytes.data());
                    for (uint32_t y = 0u; y < src.h; ++y) {
                        for (uint32_t i = 0u; i < 5u * bytes; ++i) {
                            want.byteAt(dst_x / per_unit, dst_y + y)[i] =
                                original.byteAt(src.x / per_unit, src.y + y)[i];
                        }
                    }
                    ASSERT_EQ(copyRect(got.view, dst_x, dst_y, src), LHAL_IF_V2_OK);
                    ASSERT_TRUE(got.bytes == want.bytes)
                        << "format " << format->format_id << " to " << dst_x << "," << dst_y << " down " << down;
                }
            }
        }
    }
}

TEST(CopyRect, LongRowsMoveSideways)
{
    constexpr uint16_t kLong = 300u;
    std::vector<uint8_t> original(kLong);
    for (size_t i = 0u; i < original.size(); ++i) {
        original[i] = static_cast<uint8_t>((i * 2654435761u) >> 11);
    }
    for (uint16_t width : {uint16_t{127}, uint16_t{128}, uint16_t{129}, uint16_t{256}, uint16_t{280}}) {
        for (uint16_t from = 0u; from + width <= kLong; from = static_cast<uint16_t>(from + 5u)) {
            for (uint16_t to = 0u; to + width <= kLong; to = static_cast<uint16_t>(to + 3u)) {
                std::vector<uint8_t> got  = original;
                std::vector<uint8_t> want = original;
                std::copy(original.begin() + from, original.begin() + from + width, want.begin() + to);
                lhal_if_v2_image_view_t view{};
                view.data         = got.data();
                view.format       = lhal_if_v2_pixel_format_rgb332();
                view.stride_bytes = kLong;
                view.width        = kLong;
                view.height       = 1u;
                ASSERT_EQ(copyRect(view, to, 0u, {from, 0u, width, 1u}), LHAL_IF_V2_OK);
                ASSERT_TRUE(got == want) << width << " from " << from << " to " << to;
            }
        }
    }
}

TEST(CopyRect, RejectsWithoutTouchingPixels)
{
    Frame frame(lhal_if_v2_pixel_format_rgb565_le(), 0u, 0u, true);
    const std::vector<uint8_t> before = frame.bytes;
    EXPECT_EQ(copyRect(frame.view, 1u, 0u, {0u, 0u, kW, 1u}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect(frame.view, 0u, 1u, {0u, 0u, 1u, kH}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect(frame.view, 0u, 0u, {1u, 0u, kW, 1u}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect(frame.view, 0u, 0u, {0u, 1u, 1u, kH}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect(frame.view, 0u, 0u, {65535u, 0u, 2u, 1u}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect({}, 0u, 0u, {0u, 0u, 0u, 0u}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(copyRect(frame.view, 3u, 3u, {0u, 0u, 0u, 2u}), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.bytes, before);

    Frame packed(lhal_if_v2_pixel_format_gray4_msb(), 0u, 0u, true);
    const std::vector<uint8_t> packed_before = packed.bytes;
    EXPECT_EQ(copyRect(packed.view, 1u, 0u, {0u, 0u, 2u, 1u}), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(copyRect(packed.view, 0u, 0u, {1u, 0u, 2u, 1u}), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(copyRect(packed.view, 2u, 0u, {0u, 0u, 3u, 1u}), LHAL_IF_V2_UNSUPPORTED);
    packed.view.x = 1u;  // an odd view offset plus an odd rectangle offset is a byte boundary again
    EXPECT_EQ(copyRect(packed.view, 0u, 0u, {2u, 0u, 2u, 1u}), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(packed.bytes, packed_before);
    EXPECT_EQ(copyRect(packed.view, 1u, 1u, {3u, 0u, 2u, 1u}), LHAL_IF_V2_OK);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
