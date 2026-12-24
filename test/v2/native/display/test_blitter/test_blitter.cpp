// SPDX-License-Identifier: MIT
// Native unit tests for lhal_if/v2/image/blitter.h, CpuBlitter, and FallbackBlitter.
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/blitter.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

using lhal::v2::display::BlitterHandle;
using lhal::v2::display::CpuBlitter;
using lhal::v2::display::FallbackBlitter;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

TEST(BlitterTest, CpuBlitterGetInfoAndValidation)
{
    CpuBlitter cpu;
    BlitterHandle h = cpu.handle();
    ASSERT_TRUE(h.valid());

    lhal_if_v2_blitter_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_BLITTER_CAP_CONVERT, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_BLITTER_CAP_FILL, 0u);
    EXPECT_EQ(info.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE, 0u);
    EXPECT_EQ(info.dst_addr_align, 1u);
    EXPECT_EQ(info.dst_size_align, 1u);

    std::array<uint8_t, 16> buf{};
    ImageView dst(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 2u);
    ImageConstView src(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 2u);

    // Unknown flags -> INVALID_ARGUMENT
    EXPECT_EQ(h.blit(dst, src, 0x80u), LHAL_IF_V2_INVALID_ARGUMENT);
    // Transform not supported on CpuBlitter -> UNSUPPORTED
    EXPECT_EQ(h.blit(dst, src, LHAL_IF_V2_BLITTER_FLAG_ROT_90), LHAL_IF_V2_UNSUPPORTED);
    // Empty both -> OK, empty one -> INVALID_ARGUMENT
    ImageView empty_dst(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 0u, 0u, 8);
    ImageConstView empty_src(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 0u, 0u, 8);
    EXPECT_EQ(h.blit(empty_dst, empty_src), LHAL_IF_V2_OK);
    EXPECT_EQ(h.blit(empty_dst, src), LHAL_IF_V2_INVALID_ARGUMENT);
    // Dimension mismatch -> UNSUPPORTED
    ImageConstView small_src(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
    EXPECT_EQ(h.blit(dst, small_src), LHAL_IF_V2_UNSUPPORTED);
    // x + width > 65535 overflow guard -> INVALID_ARGUMENT
    ImageView wrap_dst(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 30000u, 1u, 8928, 40000u, 0u);
    ImageConstView wrap_src(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 30000u, 1u, 8928, 40000u, 0u);
    EXPECT_EQ(h.blit(wrap_dst, wrap_src), LHAL_IF_V2_INVALID_ARGUMENT);
    // FallbackBlitter with both handles invalid -> CLOSED
    FallbackBlitter invalid_fb(BlitterHandle{}, BlitterHandle{});
    EXPECT_EQ(invalid_fb.handle().blit(dst, src), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(invalid_fb.handle().fillRect(dst, 0u), LHAL_IF_V2_CLOSED);
}

TEST(BlitterTest, CpuBlitterRgb565SwapOddAndUnaligned)
{
    CpuBlitter cpu;
    BlitterHandle h = cpu.handle();

    // 7x2 odd width + unaligned offset (+1 pixel = +2 bytes)
    constexpr uint16_t kW = 7u;
    constexpr uint16_t kH = 2u;
    std::vector<uint8_t> src_mem((kW + 2u) * kH * 2u, 0u);
    std::vector<uint8_t> dst_mem((kW + 2u) * kH * 2u, 0xCCu);

    for (uint16_t y = 0u; y < kH; ++y) {
        for (uint16_t x = 0u; x < kW; ++x) {
            const size_t off  = (static_cast<size_t>(y) * (kW + 2u) + (x + 1u)) * 2u;
            src_mem[off + 0u] = static_cast<uint8_t>(0x10u + x);
            src_mem[off + 1u] = static_cast<uint8_t>(0xA0u + y * 8u + x);
        }
    }

    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), kW, kH, (kW + 2u) * 2, 1u, 0u);
    ImageView dst(dst_mem.data(), lhal_if_v2_pixel_format_rgb565_le(), kW, kH, (kW + 2u) * 2, 1u, 0u);
    ASSERT_EQ(h.blit(dst, src), LHAL_IF_V2_OK);

    for (uint16_t y = 0u; y < kH; ++y) {
        for (uint16_t x = 0u; x < kW; ++x) {
            const size_t off = (static_cast<size_t>(y) * (kW + 2u) + (x + 1u)) * 2u;
            EXPECT_EQ(dst_mem[off + 0u], static_cast<uint8_t>(0xA0u + y * 8u + x));
            EXPECT_EQ(dst_mem[off + 1u], static_cast<uint8_t>(0x10u + x));
        }
    }
}

TEST(BlitterTest, CpuBlitterCrossFormatAcrossChunkBoundary)
{
    CpuBlitter cpu;
    BlitterHandle h = cpu.handle();

    // 100 px > 64 px stack chunk size
    constexpr uint16_t kW = 100u;
    std::vector<uint8_t> rgb888(kW * 3u);
    for (uint16_t x = 0u; x < kW; ++x) {
        rgb888[x * 3u + 0u] = 0xF8u;  // R = 31
        rgb888[x * 3u + 1u] = 0x00u;  // G = 0
        rgb888[x * 3u + 2u] = 0x00u;  // B = 0
    }
    std::vector<uint8_t> rgb565_le(kW * 2u, 0u);
    ImageConstView src(rgb888.data(), lhal_if_v2_pixel_format_rgb888(), kW, 1u);
    ImageView dst(rgb565_le.data(), lhal_if_v2_pixel_format_rgb565_le(), kW, 1u);
    ASSERT_EQ(h.blit(dst, src), LHAL_IF_V2_OK);

    for (uint16_t x = 0u; x < kW; ++x) {
        // Pure red in RGB565_LE: 0xF800 -> [0x00, 0xF8]
        EXPECT_EQ(rgb565_le[x * 2u + 0u], 0x00u);
        EXPECT_EQ(rgb565_le[x * 2u + 1u], 0xF8u);
    }

    // FillRect test
    ASSERT_EQ(h.fillRect(dst, 0x1F00u), LHAL_IF_V2_OK);
    for (uint16_t x = 0u; x < kW; ++x) {
        EXPECT_EQ(rgb565_le[x * 2u + 0u], 0x00u);
        EXPECT_EQ(rgb565_le[x * 2u + 1u], 0x1Fu);
    }
}

namespace {
struct FakeHwBlitter {
    lhal_if_v2_status_t next_status = LHAL_IF_V2_UNSUPPORTED;
    int calls                       = 0;

    BlitterHandle handle() noexcept
    {
        return BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, 1u}};
    }

    static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_blitter_info_t* out) noexcept
    {
        out->caps           = LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP | LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE;
        out->dst_addr_align = 128u;
        out->dst_size_align = 128u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opBlit(void* ctx, uint64_t, const lhal_if_v2_image_view_t*,
                                      const lhal_if_v2_image_const_view_t*, uint32_t) noexcept
    {
        auto* self = static_cast<FakeHwBlitter*>(ctx);
        ++self->calls;
        return self->next_status;
    }

    static constexpr lhal_if_v2_blitter_ops_t kOps{&opGetInfo, &opBlit, nullptr, nullptr};
};
}  // namespace

TEST(BlitterTest, FallbackBlitterOnlyRetriesOnUnsupportedAndRunsSyncCb)
{
    FakeHwBlitter hw;
    CpuBlitter cpu;
    int sync_calls = 0;

    auto sync_cb = [](void* ctx, const lhal_if_v2_image_view_t*) -> lhal_if_v2_status_t {
        ++(*static_cast<int*>(ctx));
        return LHAL_IF_V2_OK;
    };

    FallbackBlitter fb(hw.handle(), cpu.handle(), sync_cb, &sync_calls);
    BlitterHandle h = fb.handle();

    lhal_if_v2_blitter_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE, 0u);

    std::array<uint8_t, 8> src_mem{0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0};
    std::array<uint8_t, 8> dst_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 1u);
    ImageView dst(dst_mem.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 1u);

    // 1. Primary returns UNSUPPORTED -> retries on CPU and runs sync_cb
    hw.next_status = LHAL_IF_V2_UNSUPPORTED;
    ASSERT_EQ(h.blit(dst, src), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.calls, 1);
    EXPECT_EQ(sync_calls, 1);
    EXPECT_EQ(dst_mem[0], 0x34u);
    EXPECT_EQ(dst_mem[1], 0x12u);

    // 2. Primary returns BUSY -> MUST NOT retry on CPU
    dst_mem.fill(0u);
    hw.next_status = LHAL_IF_V2_BUSY;
    EXPECT_EQ(h.blit(dst, src), LHAL_IF_V2_BUSY);
    EXPECT_EQ(hw.calls, 2);
    EXPECT_EQ(sync_calls, 1);
    EXPECT_EQ(dst_mem[0], 0u);

    // 3. Primary returns OK -> does not call CPU or sync_cb
    hw.next_status = LHAL_IF_V2_OK;
    ASSERT_EQ(h.blit(dst, src), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.calls, 3);
    EXPECT_EQ(sync_calls, 1);
}

namespace {
struct FakeAsyncBlitter {
    int submit_calls                = 0;
    int wait_calls                  = 0;
    lhal_if_v2_status_t next_status = LHAL_IF_V2_OK;

    BlitterHandle handle() noexcept
    {
        return BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, 1u}};
    }

    static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_blitter_info_t* out) noexcept
    {
        out->caps           = LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE | LHAL_IF_V2_BLITTER_CAP_ASYNC;
        out->dst_addr_align = 64u;
        out->dst_size_align = 64u;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opBlit(void*, uint64_t, const lhal_if_v2_image_view_t*,
                                      const lhal_if_v2_image_const_view_t*, uint32_t) noexcept
    {
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t extSubmit(void* ctx, uint64_t, const lhal_if_v2_image_view_t*,
                                         const lhal_if_v2_image_const_view_t*, uint32_t) noexcept
    {
        auto* self = static_cast<FakeAsyncBlitter*>(ctx);
        ++self->submit_calls;
        return self->next_status;
    }
    static lhal_if_v2_status_t extWait(void* ctx, uint64_t, uint32_t) noexcept
    {
        auto* self = static_cast<FakeAsyncBlitter*>(ctx);
        ++self->wait_calls;
        return LHAL_IF_V2_OK;
    }
    static const void* opQueryExt(void*, uint64_t, uint32_t ext_id) noexcept
    {
        return (ext_id == LHAL_IF_V2_BLITTER_EXT_ASYNC) ? &kExt : nullptr;
    }
    static constexpr lhal_if_v2_blitter_ext_async_t kExt{&extSubmit, &extWait};
    static constexpr lhal_if_v2_blitter_ops_t kOps{&opGetInfo, &opBlit, nullptr, &opQueryExt};
};
}  // namespace

TEST(BlitterTest, FallbackBlitterForwardsExtAsyncAndDrainsBeforeFallback)
{
    FakeAsyncBlitter hw;
    CpuBlitter cpu;
    int sync_calls = 0;
    auto sync_cb   = [](void* ctx, const lhal_if_v2_image_view_t*) -> lhal_if_v2_status_t {
        ++(*static_cast<int*>(ctx));
        return LHAL_IF_V2_OK;
    };

    FallbackBlitter fb(hw.handle(), cpu.handle(), sync_cb, &sync_calls);
    BlitterHandle h = fb.handle();
    ASSERT_NE(h.extAsync(), nullptr);

    std::array<uint8_t, 8> src_mem{0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0};
    std::array<uint8_t, 8> dst_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 1u);
    ImageView dst(dst_mem.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 1u);

    hw.next_status = LHAL_IF_V2_OK;
    ASSERT_EQ(h.submitBlit(dst, src), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.submit_calls, 1);
    EXPECT_EQ(hw.wait_calls, 0);
    EXPECT_EQ(sync_calls, 0);

    // Unsupported on primary -> drains primary async before CPU fallback + sync_cb
    hw.next_status = LHAL_IF_V2_UNSUPPORTED;
    ASSERT_EQ(h.submitBlit(dst, src), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.submit_calls, 2);
    EXPECT_EQ(hw.wait_calls, 1);
    EXPECT_EQ(sync_calls, 1);
    EXPECT_EQ(dst_mem[0], 0x34u);
    EXPECT_EQ(dst_mem[1], 0x12u);

    ASSERT_EQ(h.waitIdle(), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.wait_calls, 2);

    // M08: primary has fill_rect == nullptr; fillRect must still drain primary async before fallback
    ASSERT_EQ(h.fillRect(dst, 0x1234u), LHAL_IF_V2_OK);
    EXPECT_EQ(hw.wait_calls, 3);
    EXPECT_EQ(sync_calls, 2);

    // M10: CAP_ASYNC must NOT be advertised when only fallback has CAP_ASYNC
    FallbackBlitter fb_sync_primary(cpu.handle(), hw.handle());
    lhal_if_v2_blitter_info_t info{};
    ASSERT_EQ(fb_sync_primary.handle().getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ((info.caps & LHAL_IF_V2_BLITTER_CAP_ASYNC), 0u);
    EXPECT_EQ(fb_sync_primary.handle().extAsync(), nullptr);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
