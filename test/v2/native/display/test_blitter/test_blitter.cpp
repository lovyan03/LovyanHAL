// SPDX-License-Identifier: MIT
// Native unit tests for lhal_if/v2/image/blitter.h, CpuBlitter, and FallbackBlitter.
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/blitter.hpp>

#include <algorithm>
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
    EXPECT_NE(info.caps & LHAL_IF_V2_BLITTER_CAP_TRANSFORM, 0u);
    EXPECT_EQ(info.caps & LHAL_IF_V2_BLITTER_CAP_SCALE, 0u);
    EXPECT_EQ(info.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE, 0u);
    EXPECT_EQ(info.dst_addr_align, 1u);
    EXPECT_EQ(info.dst_size_align, 1u);

    std::array<uint8_t, 16> buf{};
    ImageView dst(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 2u);
    ImageConstView src(buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 4u, 2u);

    // Unknown flags -> INVALID_ARGUMENT
    EXPECT_EQ(h.blit(dst, src, 0x80u), LHAL_IF_V2_INVALID_ARGUMENT);
    // A quarter turn swaps width and height; 4x2 -> 4x2 would need scaling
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

namespace {

// A view into its own guarded buffer. `down` == false stores the rows bottom-up (negative stride).
struct TestImage {
    TestImage(lhal_if_v2_pixel_format_t f, uint32_t w, uint32_t h, uint32_t misalign, uint32_t padding, bool down)
        : format(f), width(w), height(h)
    {
        const uint32_t pitch = (w + kX) * f->bytes_per_pixel + padding;
        bytes.assign(static_cast<size_t>(pitch) * (h + kY) + 64u, 0xA5u);
        stride = down ? static_cast<int32_t>(pitch) : -static_cast<int32_t>(pitch);
        base   = 16u + misalign + (down ? 0u : static_cast<size_t>(pitch) * (h + kY - 1u));
    }
    uint8_t* pixel(uint32_t x, uint32_t y)
    {
        return bytes.data() + static_cast<ptrdiff_t>(base) + static_cast<ptrdiff_t>(y + kY) * stride +
               static_cast<ptrdiff_t>((x + kX) * format->bytes_per_pixel);
    }
    template <typename ViewT>
    ViewT view()
    {
        ViewT v{};
        v.data         = bytes.data() + base;
        v.format       = format;
        v.stride_bytes = stride;
        v.x            = kX;
        v.y            = kY;
        v.width        = static_cast<uint16_t>(width);
        v.height       = static_cast<uint16_t>(height);
        return v;
    }
    static constexpr uint32_t kX = 3u;
    static constexpr uint32_t kY = 2u;
    lhal_if_v2_pixel_format_t format;
    uint32_t width;
    uint32_t height;
    int32_t stride = 0;
    size_t base    = 0u;
    std::vector<uint8_t> bytes;
};

lhal_if_v2_status_t rawBlit(BlitterHandle h, TestImage& dst, TestImage& src, uint32_t flags)
{
    const auto d = dst.view<lhal_if_v2_image_view_t>();
    const auto s = src.view<lhal_if_v2_image_const_view_t>();
    return h.raw().ops->blit(h.raw().ctx, h.raw().token, &d, &s, flags);
}

}  // namespace

TEST(BlitterTest, CpuBlitterRotatesAndMirrorsWithoutScaling)
{
    CpuBlitter cpu;
    struct Pair {
        lhal_if_v2_pixel_format_t dst;
        lhal_if_v2_pixel_format_t src;
    };
    const Pair pairs[] = {
        {lhal_if_v2_pixel_format_rgb332(), lhal_if_v2_pixel_format_rgb332()},
        {lhal_if_v2_pixel_format_rgb565_le(), lhal_if_v2_pixel_format_rgb565_le()},
        {lhal_if_v2_pixel_format_rgb888(), lhal_if_v2_pixel_format_rgb888()},
        {lhal_if_v2_pixel_format_rgba8888(), lhal_if_v2_pixel_format_rgba8888()},
        {lhal_if_v2_pixel_format_rgb565_be(), lhal_if_v2_pixel_format_rgb565_le()},
        {lhal_if_v2_pixel_format_rgb888(), lhal_if_v2_pixel_format_rgb565_le()},
        {lhal_if_v2_pixel_format_rgb565_le(), lhal_if_v2_pixel_format_bgra8888()},
        {lhal_if_v2_pixel_format_rgba8888(), lhal_if_v2_pixel_format_rgb888()},
    };
    const std::array<uint32_t, 2> sizes[] = {{1u, 1u}, {1u, 40u}, {5u, 1u}, {32u, 64u}, {70u, 33u}, {31u, 65u}};
    for (const Pair& p : pairs) {
        for (const auto& size : sizes) {
            for (uint32_t layout = 0u; layout < 8u; ++layout) {
                // Layout bits: misaligned with odd padding, bottom-up source, bottom-up destination.
                const uint32_t odd = layout & 1u;
                TestImage src(p.src, size[0], size[1], odd, odd ? 5u : 4u, (layout & 2u) == 0u);
                for (size_t i = 0u; i < src.bytes.size(); ++i) {
                    src.bytes[i] = static_cast<uint8_t>((i * 2654435761u) >> 13);
                }
                // Colors come from an untransformed blit, positions from turning one step at a time.
                TestImage plain(p.dst, size[0], size[1], 0u, 0u, true);
                ASSERT_EQ(rawBlit(cpu.handle(), plain, src, 0u), LHAL_IF_V2_OK);
                for (uint32_t flags = 0u; flags < 16u; ++flags) {
                    const bool turned = (flags & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;
                    TestImage got(p.dst, turned ? size[1] : size[0], turned ? size[0] : size[1], odd * 3u, odd,
                                  (layout & 4u) == 0u);
                    TestImage want = got;
                    for (uint32_t y = 0u; y < size[1]; ++y) {
                        for (uint32_t x = 0u; x < size[0]; ++x) {
                            uint32_t px = x;
                            uint32_t py = y;
                            uint32_t w  = size[0];
                            uint32_t h  = size[1];
                            for (uint32_t turn = flags & LHAL_IF_V2_BLITTER_FLAG_ROT_MASK; turn != 0u; --turn) {
                                const uint32_t old_x = px;
                                px                   = h - 1u - py;
                                py                   = old_x;
                                std::swap(w, h);
                            }
                            if ((flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_X) != 0u) {
                                px = w - 1u - px;
                            }
                            if ((flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y) != 0u) {
                                py = h - 1u - py;
                            }
                            std::memcpy(want.pixel(px, py), plain.pixel(x, y), p.dst->bytes_per_pixel);
                        }
                    }
                    ASSERT_EQ(rawBlit(cpu.handle(), got, src, flags), LHAL_IF_V2_OK);
                    ASSERT_TRUE(got.bytes == want.bytes)
                        << "formats " << p.src->format_id << " -> " << p.dst->format_id << " size " << size[0] << "x"
                        << size[1] << " layout " << layout << " flags " << flags;
                }
            }
        }
    }
}

TEST(BlitterTest, CpuBlitterTurnsPackedColumnAndKeepsWhite)
{
    CpuBlitter cpu;
    // A 1-pixel-wide column without padding: its stride equals the pixel size.
    const std::array<uint8_t, 6> column{{0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u}};
    const ImageConstView src(column.data(), lhal_if_v2_pixel_format_rgb565_le(), 1u, 3u, 2);
    std::array<uint8_t, 6> row{};
    const ImageView dst(row.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 1u);
    const std::array<uint8_t, 6> reversed{{0x05u, 0x06u, 0x03u, 0x04u, 0x01u, 0x02u}};
    ASSERT_EQ(cpu.handle().blit(dst, src, LHAL_IF_V2_BLITTER_FLAG_ROT_270), LHAL_IF_V2_OK);
    EXPECT_EQ(row, column);
    ASSERT_EQ(cpu.handle().blit(dst, src, LHAL_IF_V2_BLITTER_FLAG_ROT_90), LHAL_IF_V2_OK);
    EXPECT_EQ(row, reversed);

    std::array<uint8_t, 12> white565{};
    white565.fill(0xFFu);
    const ImageConstView white(white565.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 3u);
    std::array<uint8_t, 18> rgb{};
    const ImageView turned(rgb.data(), lhal_if_v2_pixel_format_rgb888(), 3u, 2u);
    ASSERT_EQ(cpu.handle().blit(turned, white, LHAL_IF_V2_BLITTER_FLAG_ROT_90), LHAL_IF_V2_OK);
    for (const uint8_t v : rgb) {
        EXPECT_EQ(v, 0xFFu);
    }
}

TEST(BlitterTest, CpuBlitterTransformRejectsScalingAndSubByteFormats)
{
    CpuBlitter cpu;
    TestImage src(lhal_if_v2_pixel_format_rgb565_le(), 8u, 4u, 0u, 0u, true);
    TestImage same(lhal_if_v2_pixel_format_rgb565_le(), 8u, 4u, 0u, 0u, true);
    TestImage turned(lhal_if_v2_pixel_format_rgb565_le(), 4u, 8u, 0u, 0u, true);
    const std::vector<uint8_t> untouched_same   = same.bytes;
    const std::vector<uint8_t> untouched_turned = turned.bytes;
    EXPECT_EQ(rawBlit(cpu.handle(), same, src, LHAL_IF_V2_BLITTER_FLAG_ROT_90), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(rawBlit(cpu.handle(), turned, src, LHAL_IF_V2_BLITTER_FLAG_ROT_180), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(same.bytes, untouched_same);
    EXPECT_EQ(turned.bytes, untouched_turned);

    std::array<uint8_t, 8> in{};
    std::array<uint8_t, 8> out{};
    ImageConstView s(in.data(), lhal_if_v2_pixel_format_gray4_msb(), 4u, 4u, 2);
    ImageView d(out.data(), lhal_if_v2_pixel_format_gray4_msb(), 4u, 4u, 2);
    EXPECT_EQ(cpu.handle().blit(d, s), LHAL_IF_V2_OK);
    EXPECT_EQ(cpu.handle().blit(d, s, LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y), LHAL_IF_V2_UNSUPPORTED);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
