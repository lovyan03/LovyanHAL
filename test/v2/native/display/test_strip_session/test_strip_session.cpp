// SPDX-License-Identifier: MIT
//
// Unit tests for display::StripSession across:
// - Direct-FB path (FramebufferDisplay via EXT_DIRECT_FB, zero extra allocation,
//   including odd height, padded stride, and 2-thread parallel rendering)
// - Generic DisplayHandle fallback path (writeRect per strip)
// - PortableSpiDisplay taskless pipeline path (multi-frame + finish + uncommitted drop)
// - BlockFIFO non-blocking Reader mode (setNonBlocking + tryPrepareReadyStream)

#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/display.hpp>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

namespace {
namespace v2 = lhal::v2;

using v2::display::DisplayHandle;
using v2::display::FramebufferDisplay;
using v2::display::PortableSpiDisplay;
using v2::display::SpiPanelConfig;
using v2::display::StripSession;

// Wrapper handle that forwards everything to a FramebufferDisplay except
// query_ext(), forcing StripSession into GenericWriteRect mode.
struct NoDirectFbProxy {
    DisplayHandle inner;

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t, lhal_if_v2_display_info_t* out) noexcept
    {
        return static_cast<NoDirectFbProxy*>(ctx)->inner.getInfo(*out);
    }
    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t, uint16_t x, uint16_t y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        return static_cast<NoDirectFbProxy*>(ctx)->inner.writeRect(x, y, lhal_if::v2::ImageConstView{*src}, flags);
    }
    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t* rect, uint32_t timeout_us,
                                       uint32_t flags) noexcept
    {
        return static_cast<NoDirectFbProxy*>(ctx)->inner.flush(rect, timeout_us, flags);
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &opGetInfo, &opWriteRect, nullptr, nullptr, &opFlush, nullptr, nullptr, nullptr,
    };

    DisplayHandle handle() noexcept
    {
        return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, 1u}};
    }
};

constexpr lhal_if_v2_display_ops_t NoDirectFbProxy::kOps;

void fillRowPattern(const lhal_if::v2::ImageView& view, uint16_t y_base)
{
    auto* base = static_cast<uint8_t*>(view.raw.data);
    for (uint16_t r = 0u; r < view.raw.height; ++r) {
        auto* row = reinterpret_cast<uint16_t*>(base + static_cast<intptr_t>(r) * view.raw.stride_bytes);
        for (uint16_t x = 0u; x < view.raw.width; ++x) {
            row[x] = static_cast<uint16_t>(((y_base + r) << 8) | x);
        }
    }
}

TEST(StripSessionTest, DirectFbOddHeightAndPaddedStride)
{
    constexpr uint16_t kW     = 16u;
    constexpr uint16_t kH     = 10u;
    constexpr int32_t kStride = 40;  // 32 B pixels + 8 B padding
    std::vector<uint8_t> fb(static_cast<size_t>(kStride) * kH, 0xAAu);

    FramebufferDisplay disp;
    ASSERT_EQ(disp.begin(fb.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be(), kStride), LHAL_IF_V2_OK);

    StripSession session{disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/6u};
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.stripCount(), 3u);  // 4 + 4 + 2

    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    uint16_t seen = 0u;
    while (auto strip = session.borrow()) {
        EXPECT_EQ(strip.view().raw.stride_bytes, kStride);
        fillRowPattern(strip.view(), strip.y());
        EXPECT_EQ(strip.commit(), LHAL_IF_V2_OK);
        ++seen;
    }
    EXPECT_EQ(seen, 3u);
    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);

    for (uint16_t y = 0u; y < kH; ++y) {
        const auto* row = reinterpret_cast<const uint16_t*>(fb.data() + static_cast<size_t>(y) * kStride);
        for (uint16_t x = 0u; x < kW; ++x) {
            EXPECT_EQ(row[x], static_cast<uint16_t>((y << 8) | x));
        }
        // Padding bytes must remain untouched.
        for (int32_t b = kW * 2; b < kStride; ++b) {
            EXPECT_EQ(fb[static_cast<size_t>(y) * kStride + static_cast<size_t>(b)], 0xAAu);
        }
    }
}

TEST(StripSessionTest, DirectFbTwoThreadParallel)
{
    constexpr uint16_t kW = 32u;
    constexpr uint16_t kH = 64u;
    std::vector<uint16_t> fb(static_cast<size_t>(kW) * kH, 0u);

    FramebufferDisplay disp;
    ASSERT_EQ(disp.begin(fb.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    StripSession session{disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/6u};
    ASSERT_TRUE(session.valid());
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

    auto worker = [&]() {
        while (auto strip = session.borrow()) {
            fillRowPattern(strip.view(), strip.y());
            EXPECT_EQ(strip.commit(), LHAL_IF_V2_OK);
        }
    };
    std::thread t1{worker};
    worker();
    t1.join();

    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);

    for (uint16_t y = 0u; y < kH; ++y) {
        for (uint16_t x = 0u; x < kW; ++x) {
            EXPECT_EQ(fb[static_cast<size_t>(y) * kW + x], static_cast<uint16_t>((y << 8) | x));
        }
    }
}

TEST(StripSessionTest, DirectFramebufferTakesPriorityOverDeferredStream)
{
    uint16_t pixels[4]{};
    FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(pixels, 2u, 2u, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);
    NoDirectFbProxy proxy{fb.handle()};
    auto ops      = proxy.kOps;
    ops.query_ext = [](void* ctx, uint64_t, uint32_t id) -> const void* {
        // Only capability selection is exercised. No streaming operation should run.
        static constexpr v2::display::detail::DeferredStreamExt stream{};
        if (id == v2::display::detail::kPrivateDeferredStreamExtId) return &stream;
        return static_cast<NoDirectFbProxy*>(ctx)->inner.queryExt(id);
    };
    auto handle    = proxy.handle();
    handle.raw.ops = &ops;
    ASSERT_NE(handle.queryExt(v2::display::detail::kPrivateDeferredStreamExtId), nullptr);
    StripSession session{handle, v2::display::StripSessionConfig{}};
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.mode(), StripSession::Mode::DirectFb);
}

TEST(StripSessionTest, GenericWriteRectFallback)
{
    constexpr uint16_t kW = 16u;
    constexpr uint16_t kH = 12u;
    std::vector<uint16_t> fb(static_cast<size_t>(kW) * kH, 0u);

    FramebufferDisplay inner;
    ASSERT_EQ(inner.begin(fb.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    StripSession converted{inner.handle(),
                           v2::display::StripSessionConfig{4u, 2u, lhal_if_v2_pixel_format_rgb565_le()}};
    ASSERT_TRUE(converted.valid());
    EXPECT_EQ(converted.mode(), StripSession::Mode::GenericWriteRect);
    NoDirectFbProxy proxy{inner.handle()};
    StripSession session{proxy.handle(), v2::display::StripSessionConfig{4u, 2u}};
    EXPECT_EQ(session.mode(), StripSession::Mode::GenericWriteRect);
    ASSERT_TRUE(session.valid());

    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    while (auto strip = session.borrow()) {
        fillRowPattern(strip.view(), strip.y());
        EXPECT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);

    for (uint16_t y = 0u; y < kH; ++y) {
        for (uint16_t x = 0u; x < kW; ++x) {
            EXPECT_EQ(fb[static_cast<size_t>(y) * kW + x], static_cast<uint16_t>((y << 8) | x));
        }
    }
}

TEST(StripSessionTest, PortableSpiPipelineMultiFrameAndFinish)
{
    lhal_test_support::beginDefaultHal();
    auto spi = v2::Lovyan_Hal.SPI.acquire(v2::spi::BusConfig{}.setPinClk(1).setPinMosi(2).setPinMiso(-1));
    ASSERT_TRUE(spi.has_value());

    auto cfg                 = SpiPanelConfig::withDcPin(3, 16u, 12u);
    cfg.pin_cs               = 4;
    cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
    cfg.temp_alloc_max_bytes = 0u;

    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi.value(), cfg), LHAL_IF_V2_OK);

    StripSession session{disp, /*strip_rows=*/4u, /*pool_blocks=*/4u};
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.mode(), StripSession::Mode::GenericWriteRect);

    for (int f = 0; f < 3; ++f) {
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        uint16_t borrowed_count = 0u;
        while (auto strip = session.borrow()) {
            ++borrowed_count;
            fillRowPattern(strip.view(), strip.y());
            EXPECT_EQ(strip.commit(), LHAL_IF_V2_OK);
        }
        EXPECT_EQ(borrowed_count, session.stripCount());
        EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    }
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    disp.end();
}

TEST(StripSessionTest, DirectFbUncommittedStripSkipsFlushAndRecordsError)
{
    constexpr uint16_t kW = 16u;
    constexpr uint16_t kH = 8u;
    std::vector<uint8_t> fb(static_cast<size_t>(kW) * 2u * kH, 0u);
    FramebufferDisplay disp;
    ASSERT_EQ(disp.begin(fb.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    StripSession session{disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/6u};
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.mode(), StripSession::Mode::DirectFb);

    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    {
        auto strip = session.borrow();
        ASSERT_TRUE(static_cast<bool>(strip));
        // Destroy without commit().
    }
    EXPECT_EQ(session.lastError(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_BUFFER_UNDERFLOW);
}

TEST(StripSessionTest, FrameStateMachineRejectsInvalidTransitions)
{
    constexpr uint16_t kW = 16u;
    constexpr uint16_t kH = 8u;
    std::vector<uint8_t> fb(static_cast<size_t>(kW) * 2u * kH, 0u);
    FramebufferDisplay disp;
    ASSERT_EQ(disp.begin(fb.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    StripSession session{disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/2u};
    ASSERT_TRUE(session.valid());

    // endFrame() before beginFrame() -> INVALID_STATE.
    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_INVALID_STATE);
    // borrow() before beginFrame() -> empty Strip.
    EXPECT_FALSE(static_cast<bool>(session.borrow()));

    // Double beginFrame() -> INVALID_STATE.
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.beginFrame(), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_INVALID_STATE);

    // Partial frame (1 of 2 strips committed) -> endFrame() records BUFFER_UNDERFLOW.
    StripSession session2{disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/2u};
    ASSERT_TRUE(session2.valid());
    ASSERT_EQ(session2.beginFrame(), LHAL_IF_V2_OK);
    auto s0 = session2.borrow();
    ASSERT_TRUE(static_cast<bool>(s0));
    EXPECT_EQ(s0.commit(), LHAL_IF_V2_OK);
    EXPECT_EQ(session2.endFrame(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(session2.finish(), LHAL_IF_V2_BUFFER_UNDERFLOW);
}

TEST(StripSessionTest, PortableSpiUncommittedStripRecordsError)
{
    lhal_test_support::beginDefaultHal();
    auto spi = v2::Lovyan_Hal.SPI.acquire(v2::spi::BusConfig{}.setPinClk(5).setPinMosi(6).setPinMiso(-1));
    ASSERT_TRUE(spi.has_value());

    auto cfg                 = SpiPanelConfig::withDcPin(7, 16u, 8u);
    cfg.pin_cs               = 8;
    cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
    cfg.temp_alloc_max_bytes = 0u;

    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi.value(), cfg), LHAL_IF_V2_OK);

    StripSession session{disp, /*strip_rows=*/4u, /*pool_blocks=*/2u};
    ASSERT_TRUE(session.valid());
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    {
        auto strip = session.borrow();
        ASSERT_TRUE(static_cast<bool>(strip));
        // Destroy without commit().
    }
    EXPECT_EQ(session.lastError(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    disp.end();
}

TEST(StripSessionTest, BlockFifoNonBlockingReaderMode)
{
    v2::data::BlockFIFO fifo{4u, 64u, 500u};
    ASSERT_TRUE(fifo.valid());
    fifo.reader().setNonBlocking(true);

    // No stream yet -> tryPrepareReadyStream returns false without blocking.
    auto p0 = fifo.reader().tryPrepareReadyStream(128u);
    ASSERT_TRUE(p0.has_value());
    EXPECT_FALSE(p0.value());

    ASSERT_TRUE(fifo.beginStream(128u).has_value());
    auto s0 = fifo.borrow();
    ASSERT_TRUE(s0.has_value() && static_cast<bool>(*s0));
    // Borrowed but not yet committed -> still false.
    auto p1 = fifo.reader().tryPrepareReadyStream(128u);
    ASSERT_TRUE(p1.has_value());
    EXPECT_FALSE(p1.value());

    std::memset(s0->data(), 0x5A, s0->size());
    ASSERT_TRUE(s0->commit().has_value());

    // First block is Ready -> activates immediately.
    auto p2 = fifo.reader().tryPrepareReadyStream(128u);
    ASSERT_TRUE(p2.has_value());
    EXPECT_TRUE(p2.value());

    auto pk0 = fifo.reader().peek(64u);
    ASSERT_TRUE(pk0.has_value());
    EXPECT_EQ(pk0->size, 64u);
    ASSERT_TRUE(fifo.reader().advance(64u).has_value());

    // Second block not yet committed -> non-blocking peek returns empty span immediately.
    auto pk1 = fifo.reader().peek(64u);
    ASSERT_TRUE(pk1.has_value());
    EXPECT_EQ(pk1->size, 0u);
    EXPECT_FALSE(fifo.reader().eof());
    EXPECT_TRUE(v2::data::detail::SourceReadiness::awaitsRefill(fifo.reader()));

    auto s1 = fifo.borrow();
    ASSERT_TRUE(s1.has_value() && static_cast<bool>(*s1));
    std::memset(s1->data(), 0xA5, s1->size());
    ASSERT_TRUE(s1->commit().has_value());

    auto pk2 = fifo.reader().peek(64u);
    ASSERT_TRUE(pk2.has_value());
    EXPECT_EQ(pk2->size, 64u);
    ASSERT_TRUE(fifo.reader().advance(64u).has_value());
    EXPECT_TRUE(fifo.reader().eof());
    fifo.reader().finishStream();

    // After abort(), awaitsRefill() must drop to false so DMA drains cleanly.
    fifo.abort();
    EXPECT_FALSE(v2::data::detail::SourceReadiness::awaitsRefill(fifo.reader()));
}

TEST(StripSessionTest, DirtySubRectGenericAndDirectFb)
{
    constexpr uint16_t kW = 32u;
    constexpr uint16_t kH = 24u;
    std::vector<uint16_t> fb_buf(kW * kH, 0x0000u);
    v2::display::FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_buf.data(), kW, kH, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    // 1. DirectFb mode with dirty sub-rect
    {
        v2::display::StripSession session{fb.handle(), 4u, 2u};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.mode(), v2::display::StripSession::Mode::DirectFb);

        // Out-of-bounds rect must be rejected without latching sticky error
        EXPECT_EQ(session.beginFrame(lhal_if_v2_image_rect_t{20u, 0u, 16u, 8u}), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_OK);

        // Empty rect is a valid no-op frame
        ASSERT_EQ(session.beginFrame(lhal_if_v2_image_rect_t{4u, 4u, 0u, 8u}), LHAL_IF_V2_OK);
        EXPECT_FALSE(static_cast<bool>(session.borrow()));
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);

        // Non-empty sub-rect (x=8, y=6, w=12, h=10 -> 3 strips: 4, 4, 2 rows)
        const lhal_if_v2_image_rect_t dirty{8u, 6u, 12u, 10u};
        ASSERT_EQ(session.beginFrame(dirty), LHAL_IF_V2_OK);
        int strips = 0;
        while (auto s = session.borrow()) {
            EXPECT_EQ(s.x(), 8u);
            EXPECT_EQ(s.width(), 12u);
            EXPECT_EQ(s.y(), static_cast<uint16_t>(6u + strips * 4u));
            for (uint16_t r = 0u; r < s.height(); ++r) {
                auto* row = reinterpret_cast<uint16_t*>(static_cast<uint8_t*>(s.view().raw.data) +
                                                        static_cast<intptr_t>(r) * s.view().raw.stride_bytes);
                for (uint16_t c = 0u; c < s.width(); ++c) {
                    row[s.view().raw.x + c] = 0x1234u;
                }
            }
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
            ++strips;
        }
        EXPECT_EQ(strips, 3);
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        EXPECT_EQ(fb_buf[5u * kW + 8u], 0x0000u);
        EXPECT_EQ(fb_buf[6u * kW + 7u], 0x0000u);
        EXPECT_EQ(fb_buf[6u * kW + 8u], 0x1234u);
        EXPECT_EQ(fb_buf[15u * kW + 19u], 0x1234u);
        EXPECT_EQ(fb_buf[16u * kW + 8u], 0x0000u);
    }

    // 2. GenericWriteRect mode with dirty sub-rect
    std::fill(fb_buf.begin(), fb_buf.end(), 0x0000u);
    {
        v2::display::StripSession session{fb.handle(), 4u, 2u, lhal_if_v2_pixel_format_rgb565_be()};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.mode(), v2::display::StripSession::Mode::GenericWriteRect);

        const lhal_if_v2_image_rect_t dirty{4u, 8u, 10u, 6u};
        ASSERT_EQ(session.beginFrame(dirty), LHAL_IF_V2_OK);
        int strips = 0;
        while (auto s = session.borrow()) {
            EXPECT_EQ(s.x(), 4u);
            EXPECT_EQ(s.width(), 10u);
            auto* px = static_cast<uint16_t*>(s.data());
            for (size_t i = 0u; i < static_cast<size_t>(s.width()) * s.height(); ++i) {
                px[i] = 0x5678u;
            }
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
            ++strips;
        }
        EXPECT_EQ(strips, 2);
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        EXPECT_EQ(fb_buf[7u * kW + 4u], 0x0000u);
        EXPECT_EQ(fb_buf[8u * kW + 4u], 0x5678u);
        EXPECT_EQ(fb_buf[13u * kW + 13u], 0x5678u);
        EXPECT_EQ(fb_buf[14u * kW + 4u], 0x0000u);
        EXPECT_EQ(fb.handle().flush(nullptr, UINT32_MAX, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT), LHAL_IF_V2_OK);
    }

    // 3. H01 regression: PortableSpiDisplay GenericWriteRect with strip_count > pool_blocks
    // triggers flush(FLUSH_NO_PRESENT) to recycle PendingAsync slots.
    {
        auto spi = v2::Lovyan_Hal.SPI.acquire(v2::spi::BusConfig{}.setPinClk(1).setPinMosi(2).setPinMiso(-1));
        ASSERT_TRUE(spi.has_value());
        auto cfg                 = SpiPanelConfig::withDcPin(3, 16u, 12u);
        cfg.pin_cs               = 4;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        PortableSpiDisplay spi_disp;
        ASSERT_EQ(spi_disp.begin(spi.value(), cfg), LHAL_IF_V2_OK);

        // 12 rows / 4 rows = 3 strips > 2 pool_blocks -> must recycle via FLUSH_NO_PRESENT
        StripSession session{spi_disp.handle(), /*strip_rows=*/4u, /*pool_blocks=*/2u};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.mode(), StripSession::Mode::GenericWriteRect);
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        uint16_t count = 0u;
        while (auto s = session.borrow()) {
            ++count;
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        EXPECT_EQ(count, 3u);
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
        spi_disp.end();
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
