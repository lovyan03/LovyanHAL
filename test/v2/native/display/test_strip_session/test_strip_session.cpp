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
#include <mutex>
#include <set>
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

// Async writeRect() display whose transfers finish only when the test says so.
struct ManualAsyncDisplay {
    uint32_t caps                      = 0u;
    bool busy                          = false;  // the latest transfer is still running
    lhal_if_v2_status_t transfer_error = LHAL_IF_V2_OK;
    int writes                         = 0;
    int flushes                        = 0;
    int blocking_flushes               = 0;
    uint32_t last_flush_timeout        = UINT32_MAX;
    uint32_t last_flush_flags          = 0u;
    uint32_t async_depth               = 0u;  // 0 omits PrivateAsyncQueueExt
    const void* in_flight              = nullptr;
    v2::display::detail::PrivateAsyncQueueExt depth_ext{0u};

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t, lhal_if_v2_display_info_t* out) noexcept
    {
        *out = {16u,
                32u,
                lhal_if_v2_pixel_format_rgb565_be(),
                static_cast<ManualAsyncDisplay*>(ctx)->caps | LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE,
                1u,
                1u};
        return LHAL_IF_V2_OK;
    }
    // One transfer at a time: a new one waits for the previous one.
    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t, uint16_t, uint16_t,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<ManualAsyncDisplay*>(ctx);
        EXPECT_EQ(flags, static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC));
        ++self->writes;
        self->busy      = true;
        self->in_flight = src->data;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t timeout_us,
                                       uint32_t flags) noexcept
    {
        auto* self = static_cast<ManualAsyncDisplay*>(ctx);
        ++self->flushes;
        self->last_flush_timeout = timeout_us;
        self->last_flush_flags   = flags;
        if (self->busy && timeout_us == 0u) return LHAL_IF_V2_BUSY;
        if (self->busy) ++self->blocking_flushes;
        self->busy      = false;
        self->in_flight = nullptr;
        return self->transfer_error;
    }
    static const void* opQueryExt(void* ctx, uint64_t, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<ManualAsyncDisplay*>(ctx);
        if (ext_id == v2::display::detail::kPrivateDisplayAsyncQueueExtId && self->async_depth > 0u) {
            self->depth_ext.max_pending = self->async_depth;
            return &self->depth_ext;
        }
        return nullptr;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &opGetInfo, &opWriteRect, nullptr, nullptr, &opFlush, &opQueryExt, nullptr, nullptr,
    };

    DisplayHandle handle() noexcept
    {
        return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, 1u}};
    }
};

constexpr lhal_if_v2_display_ops_t ManualAsyncDisplay::kOps;

TEST(StripSessionTest, AsyncWriteRectReclaimsFinishedStripsWithoutBlocking)
{
    ManualAsyncDisplay disp;
    StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
    ASSERT_TRUE(session.valid());
    ASSERT_EQ(session.mode(), StripSession::Mode::GenericWriteRect);

    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    int strips = 0;
    while (auto strip = session.borrow()) {
        EXPECT_NE(strip.data(), disp.in_flight);
        ++strips;
        disp.busy = false;  // the previous transfer ends while this strip is drawn
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    EXPECT_EQ(strips, 8);
    EXPECT_EQ(disp.writes, 8);
    EXPECT_EQ(disp.blocking_flushes, 0);
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.blocking_flushes, 1);  // without CAP_NO_PRESENT endFrame() waits
    EXPECT_FALSE(disp.busy);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
}

TEST(StripSessionTest, NoPresentDisplayOverlapsFramesAndFinishWaits)
{
    ManualAsyncDisplay disp;
    disp.caps = LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT;
    StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
    ASSERT_TRUE(session.valid());

    for (int frame = 0; frame < 3; ++frame) {
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        while (auto strip = session.borrow()) {
            EXPECT_NE(strip.data(), disp.in_flight);  // also for the tail of the previous frame
            disp.busy = false;
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
        }
        const int flushes_before_end = disp.flushes;
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.flushes, flushes_before_end);
        EXPECT_TRUE(disp.busy);
        EXPECT_EQ(disp.blocking_flushes, 0);
    }
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_FALSE(disp.busy);
    EXPECT_EQ(disp.blocking_flushes, 1);
}

TEST(StripSessionTest, NoPresentDisplayReportsTailErrorFromFinish)
{
    ManualAsyncDisplay disp;
    disp.caps = LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT;
    StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    while (auto strip = session.borrow()) {
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    disp.transfer_error = LHAL_IF_V2_IO_ERROR;
    EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(session.beginFrame(), LHAL_IF_V2_IO_ERROR);
    disp.transfer_error = LHAL_IF_V2_OK;
}

TEST(StripSessionTest, GenericOverlapEndFrameSkipsFlushAndFinishWaits)
{
    ManualAsyncDisplay disp;
    disp.caps = LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT;
    // Use 32-row strips so the frame has 1 strip (commit() never polls either).
    StripSession session{disp.handle(), v2::display::StripSessionConfig{32u, 4u}};
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    while (auto strip = session.borrow()) {
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(disp.flushes, 0);
    // Even if the tail transfer completes with an error before endFrame(),
    // endFrame() skips flush(0) and finish() reports the error.
    disp.busy           = false;
    disp.transfer_error = LHAL_IF_V2_IO_ERROR;
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.flushes, 0);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(disp.flushes, 1);
    EXPECT_EQ(disp.last_flush_timeout, UINT32_MAX);
    EXPECT_EQ(disp.last_flush_flags, static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLUSH_NONE));
}

TEST(StripSessionTest, GenericOverlapConcurrentBorrowAndCommit)
{
    struct ConcurrentAsyncDisplay {
        std::mutex mu;
        std::set<const void*> active;
        bool double_use = false;

        static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_display_info_t* out) noexcept
        {
            *out = {16u,
                    32u,
                    lhal_if_v2_pixel_format_rgb565_be(),
                    LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE | LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT,
                    1u,
                    1u};
            return LHAL_IF_V2_OK;
        }
        static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t, uint16_t, uint16_t,
                                               const lhal_if_v2_image_const_view_t* src, uint32_t) noexcept
        {
            auto* self = static_cast<ConcurrentAsyncDisplay*>(ctx);
            std::lock_guard<std::mutex> lock{self->mu};
            if (!self->active.insert(src->data).second) {
                self->double_use = true;
            }
            return LHAL_IF_V2_OK;
        }
        static lhal_if_v2_status_t opFlush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t,
                                           uint32_t) noexcept
        {
            auto* self = static_cast<ConcurrentAsyncDisplay*>(ctx);
            std::lock_guard<std::mutex> lock{self->mu};
            self->active.clear();
            return LHAL_IF_V2_OK;
        }
        DisplayHandle handle() noexcept
        {
            static constexpr lhal_if_v2_display_ops_t kOps = {
                &opGetInfo, &opWriteRect, nullptr, nullptr, &opFlush, nullptr, nullptr, nullptr,
            };
            return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, 1u}};
        }
    } disp;

    // 4 producers competing for 2 pool buffers forces fast-path, slow-path, and reclaim contention.
    StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 2u}};
    ASSERT_TRUE(session.valid());
    ASSERT_EQ(session.stripCount(), 8u);
    for (int f = 0; f < 40; ++f) {
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        std::vector<std::atomic<int>> seen(8u);
        for (auto& s : seen) s.store(0, std::memory_order_relaxed);
        std::mutex borrow_mu;
        std::set<void*> borrowed_ptrs;
        std::atomic<bool> ok{true};
        auto worker = [&] {
            while (auto strip = session.borrow()) {
                {
                    std::lock_guard<std::mutex> lock{borrow_mu};
                    if (!borrowed_ptrs.insert(strip.data()).second) {
                        ok.store(false, std::memory_order_relaxed);
                    }
                }
                const uint16_t idx = strip.index();
                if (idx >= seen.size() || seen[idx].fetch_add(1, std::memory_order_relaxed) != 0) {
                    ok.store(false, std::memory_order_relaxed);
                }
                std::memset(strip.data(), static_cast<int>((f + idx) & 0xFF),
                            static_cast<size_t>(strip.view().raw.stride_bytes) * strip.height());
                {
                    std::lock_guard<std::mutex> lock{borrow_mu};
                    borrowed_ptrs.erase(strip.data());
                }
                if (strip.commit() != LHAL_IF_V2_OK) {
                    ok.store(false, std::memory_order_relaxed);
                    break;
                }
            }
        };
        std::thread t1{worker};
        std::thread t2{worker};
        std::thread t3{worker};
        worker();
        t1.join();
        t2.join();
        t3.join();
        ASSERT_TRUE(ok.load());
        EXPECT_FALSE(disp.double_use);
        for (size_t i = 0; i < seen.size(); ++i) {
            EXPECT_EQ(seen[i].load(), 1) << "frame=" << f << " strip=" << i;
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_FALSE(disp.double_use);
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

TEST(StripSessionTest, StripRingWaitsForHeadAndReusesOnlyFullyRetiredCells)
{
    using Ring = v2::display::detail::StripRing;
    using Dma  = v2::data::detail::SourceZeroCopy;
    v2::memory::Allocator alloc;
    Ring ring{3u, 64u, alloc};
    ASSERT_TRUE(ring.valid());
    ASSERT_TRUE(ring.beginStream(205u, 64u).has_value());
    Ring::WriteSlot first, second, third, tail;
    ASSERT_TRUE(ring.tryBorrow(first).value() && first);
    const auto* pixels = first.data();
    std::thread other([&] {
        ASSERT_TRUE(ring.tryBorrow(second).value() && second);
        ASSERT_TRUE(second.commit().has_value());
        ASSERT_TRUE(ring.tryBorrow(third).value() && third);
        ASSERT_TRUE(third.commit().has_value());
    });
    other.join();
    ASSERT_FALSE(ring.tryPrepareReadyStream(205u).value());
    ASSERT_TRUE(first.commit().has_value());
    ASSERT_TRUE(ring.tryPrepareReadyStream(205u).value());
    auto a = Dma::acquireDmaLease(ring, 16u);
    auto b = Dma::acquireDmaLease(ring, 64u);
    ASSERT_EQ(a.ptr, pixels);
    ASSERT_EQ(b.ptr, pixels + 16u);
    ASSERT_EQ(b.len, 48u);
    Dma::releaseDmaLease(ring, a, true);
    EXPECT_FALSE(ring.tryBorrow(tail).value());
    Dma::releaseDmaLease(ring, b, true);
    ASSERT_TRUE(ring.tryBorrow(tail).value() && tail);
    EXPECT_EQ(tail.data(), pixels);
    EXPECT_EQ(tail.size(), 13u);
    for (unsigned i = 0; i < 2; ++i) {
        auto lease = Dma::acquireDmaLease(ring, 64u);
        ASSERT_EQ(lease.len, 64u);
        Dma::releaseDmaLease(ring, lease, true);
    }
    EXPECT_EQ(Dma::acquireDmaLease(ring, 64u).len, 0u);
    ASSERT_TRUE(tail.commit().has_value());
    // The fallback for the previous empty probe must not stage the new pixels.
    const auto empty = ring.peek(64u);
    ASSERT_TRUE(empty.has_value());
    EXPECT_EQ(empty->size, 0u);
    auto last = Dma::acquireDmaLease(ring, 64u);
    ASSERT_EQ(last.len, 13u);
    Dma::releaseDmaLease(ring, last, false);
    const auto retry = Dma::acquireDmaLease(ring, 64u);
    ASSERT_EQ(retry.ptr, last.ptr);
    ASSERT_EQ(retry.len, last.len);
    Dma::releaseDmaLease(ring, retry, true);
    EXPECT_TRUE(ring.eof());
    EXPECT_FALSE(ring.hasPendingWork());
}

TEST(StripSessionTest, StripRingPublishesConcurrentStripsInReservationOrder)
{
    using Ring = v2::display::detail::StripRing;
    v2::memory::Allocator alloc;
    Ring ring{5u, 64u, alloc};
    ASSERT_TRUE(ring.valid());
    for (unsigned frame = 0; frame < 16; ++frame) {
        const size_t bytes = frame % 2 ? 195u : 255u;
        ASSERT_TRUE(ring.beginStream(bytes, 64u).has_value());
        // Both producers must participate even when one runs to completion first.
        auto draw = [&] {
            for (unsigned i = 0; i < 2; ++i) {
                Ring::WriteSlot slot;
                auto ready = ring.tryBorrow(slot);
                ASSERT_TRUE(ready.has_value() && *ready);
                ASSERT_TRUE(slot);
                std::memset(slot.data(), static_cast<int>(frame + slot.index()), slot.size());
                ASSERT_TRUE(slot.commit().has_value());
            }
        };
        std::thread worker(draw);
        draw();
        worker.join();
        auto prepared = ring.tryPrepareReadyStream(bytes);
        ASSERT_TRUE(prepared.has_value() && *prepared);
        for (size_t offset = 0; offset < bytes; offset += 64u) {
            auto span = ring.peek(64u);
            ASSERT_TRUE(span.has_value());
            ASSERT_EQ(span->size, std::min<size_t>(64u, bytes - offset));
            EXPECT_EQ(span->data[0], frame + offset / 64u);
            ASSERT_TRUE(ring.advance(span->size).has_value());
        }
        EXPECT_TRUE(ring.eof());
    }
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
            EXPECT_EQ(s.y(), static_cast<uint16_t>(6u + static_cast<unsigned>(strips) * 4u));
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

TEST(StripSessionTest, WindowCachePerAxisPreservesConfigAndMultiFrameSession)
{
    lhal_test_support::beginDefaultHal();
    auto spi = v2::Lovyan_Hal.SPI.acquire(v2::spi::BusConfig{}.setPinClk(1).setPinMosi(2).setPinMiso(-1));
    ASSERT_TRUE(spi.has_value());

    auto cfg = SpiPanelConfig::withDcPin(3, 16u, 12u)
                   .setPinCs(4)
                   .setNativeFormat(lhal_if_v2_pixel_format_rgb565_be())
                   .setTempAllocMaxBytes(0u)
                   .setWindowCache(v2::display::WindowCache::PerAxis);
    EXPECT_EQ(cfg.window_cache, v2::display::WindowCache::PerAxis);

    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi.value(), cfg), LHAL_IF_V2_OK);
    StripSession session{disp, /*strip_rows=*/4u, /*pool_blocks=*/4u};
    ASSERT_TRUE(session.valid());

    for (int f = 0; f < 3; ++f) {
        const lhal_if_v2_image_rect_t rect =
            (f == 1) ? lhal_if_v2_image_rect_t{2u, 2u, 8u, 4u} : lhal_if_v2_image_rect_t{0u, 0u, 16u, 12u};
        ASSERT_EQ(session.beginFrame(rect), LHAL_IF_V2_OK);
        while (auto s = session.borrow()) {
            fillRowPattern(s.view(), s.y());
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    disp.end();
}

TEST(StripSessionTest, GenericAsyncPreReclaimsBeforeWriteAtThreshold)
{
    for (size_t pool_blocks : {2u, 3u, 4u}) {
        ManualAsyncDisplay disp;
        StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, pool_blocks}};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.mode(), StripSession::Mode::GenericWriteRect);
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

        // Keep disp.busy = true so every non-blocking poll returns BUSY.
        // For N = 4, pre-reclaim triggers on commit 3 (pending == 2 == N - 2).
        // For N = 2 and N = 3, pre-reclaim triggers on commit 2 (free_n == 0 / pending >= N - 2).
        const int expect_first_block_at = (pool_blocks >= 4u) ? 3 : 2;
        int expected_blocks             = 0;
        for (int i = 1; i <= expect_first_block_at; ++i) {
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            const int before_writes = disp.writes;
            if (i == expect_first_block_at) {
                ++expected_blocks;
            }
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
            EXPECT_EQ(disp.writes, before_writes + 1);
            EXPECT_EQ(disp.blocking_flushes, expected_blocks) << "pool_blocks=" << pool_blocks << " commit=" << i;
        }
        // After pre-reclaim freed older PendingAsync slots, the next borrow() must not block.
        auto after = session.borrow();
        ASSERT_TRUE(after);
        EXPECT_EQ(disp.blocking_flushes, expected_blocks) << "pool_blocks=" << pool_blocks;
        ASSERT_EQ(after.commit(), LHAL_IF_V2_OK);
        while (auto s = session.borrow()) {
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    }
}

TEST(StripSessionTest, GenericAsyncPreReclaimThreeProducersWhenNoFreeSlot)
{
    ManualAsyncDisplay disp;
    StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
    ASSERT_TRUE(session.valid());
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

    // 1 PendingAsync + 3 Borrowed => free_n == 0 with pending == 1 (< N - 2).
    auto s0 = session.borrow();
    ASSERT_TRUE(s0);
    ASSERT_EQ(s0.commit(), LHAL_IF_V2_OK);
    EXPECT_TRUE(disp.busy);
    EXPECT_EQ(disp.blocking_flushes, 0);

    auto s1 = session.borrow();
    auto s2 = session.borrow();
    auto s3 = session.borrow();
    ASSERT_TRUE(s1);
    ASSERT_TRUE(s2);
    ASSERT_TRUE(s3);

    ASSERT_EQ(s1.commit(), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.blocking_flushes, 1);

    // Borrowing immediately after s1.commit() must find the reclaimed slot without waiting.
    auto s4 = session.borrow();
    ASSERT_TRUE(s4);
    EXPECT_EQ(disp.blocking_flushes, 1);

    ASSERT_EQ(s2.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(s3.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(s4.commit(), LHAL_IF_V2_OK);
    while (auto s = session.borrow()) {
        ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
}

TEST(StripSessionTest, GenericAsyncQueueDepthControlsPreReclaimThreshold)
{
    // Depth 4 with pool_blocks == 4: commit 3 (pending == 2, free_n == 1) must NOT block;
    // commit 4 (pending == 3, free_n == 0) MUST pre-reclaim.
    {
        ManualAsyncDisplay disp;
        disp.async_depth = 4u;
        StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

        for (int i = 1; i <= 3; ++i) {
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
            EXPECT_EQ(disp.blocking_flushes, 0) << "depth=4 commit=" << i;
        }
        auto s4 = session.borrow();
        ASSERT_TRUE(s4);
        ASSERT_EQ(s4.commit(), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.blocking_flushes, 1);

        while (auto s = session.borrow()) {
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    }

    // Depth 2 with pool_blocks == 4: commit 3 (pending == 2 == depth) pre-reclaims.
    {
        ManualAsyncDisplay disp;
        disp.async_depth = 2u;
        StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 4u}};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

        for (int i = 1; i <= 2; ++i) {
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
            EXPECT_EQ(disp.blocking_flushes, 0) << "depth=2 commit=" << i;
        }
        auto s3 = session.borrow();
        ASSERT_TRUE(s3);
        ASSERT_EQ(s3.commit(), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.blocking_flushes, 1);

        while (auto s = session.borrow()) {
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    }
}

struct FailingPreReclaimDisplay {
    bool fail_poll               = false;
    bool fail_block              = false;
    bool fail_finish             = false;
    int writes                   = 0;
    int poll_flushes             = 0;
    int block_flushes            = 0;
    bool busy                    = false;
    lhal_if_v2_status_t err_code = LHAL_IF_V2_IO_ERROR;

    static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_display_info_t* out) noexcept
    {
        *out = {16u, 16u, lhal_if_v2_pixel_format_rgb565_be(), LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE, 1u, 1u};
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t, uint16_t, uint16_t,
                                           const lhal_if_v2_image_const_view_t*, uint32_t) noexcept
    {
        auto* self = static_cast<FailingPreReclaimDisplay*>(ctx);
        ++self->writes;
        self->busy = true;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t timeout_us,
                                       uint32_t) noexcept
    {
        auto* self = static_cast<FailingPreReclaimDisplay*>(ctx);
        if (timeout_us == 0u) {
            ++self->poll_flushes;
            if (self->fail_poll) return self->err_code;
            return self->busy ? LHAL_IF_V2_BUSY : LHAL_IF_V2_OK;
        }
        ++self->block_flushes;
        if (self->fail_block || self->fail_finish) return self->err_code;
        self->busy = false;
        return LHAL_IF_V2_OK;
    }
    static constexpr lhal_if_v2_display_ops_t kOps = {
        &opGetInfo, &opWriteRect, nullptr, nullptr, &opFlush, nullptr, nullptr, nullptr,
    };
    DisplayHandle handle() noexcept
    {
        return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, 1u}};
    }
};

constexpr lhal_if_v2_display_ops_t FailingPreReclaimDisplay::kOps;

TEST(StripSessionTest, GenericAsyncPreReclaimFatalErrorSuppressesWriteAndKeepsPendingSlots)
{
    for (bool fail_on_poll : {true, false}) {
        FailingPreReclaimDisplay disp;
        disp.fail_poll   = fail_on_poll;
        disp.fail_block  = !fail_on_poll;
        disp.fail_finish = true;

        StripSession session{disp.handle(), v2::display::StripSessionConfig{4u, 2u}};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);

        auto s0 = session.borrow();
        ASSERT_TRUE(s0);
        ASSERT_EQ(s0.commit(), LHAL_IF_V2_OK);
        ASSERT_EQ(disp.writes, 1);

        auto s1 = session.borrow();
        ASSERT_TRUE(s1);
        EXPECT_EQ(s1.commit(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(disp.writes, 1);
        EXPECT_EQ(disp.poll_flushes, 1);
        EXPECT_EQ(disp.block_flushes, fail_on_poll ? 0 : 1);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(session.endFrame(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
        // Allow finish() drain before destructor frees buffers.
        disp.fail_finish = false;
        EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
    }
}

TEST(StripSessionTest, GenericAsyncFailedWriteRetainsPendingSlotUntilFlushSucceeds)
{
    struct FailingWriteAsyncDisplay {
        lhal_if_v2_status_t write_ret = LHAL_IF_V2_OK;
        lhal_if_v2_status_t flush_ret = LHAL_IF_V2_OK;
        int writes                    = 0;
        int flushes                   = 0;

        static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_display_info_t* out) noexcept
        {
            *out = {16u, 16u, lhal_if_v2_pixel_format_rgb565_be(), LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE, 1u, 1u};
            return LHAL_IF_V2_OK;
        }
        static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t, uint16_t, uint16_t,
                                               const lhal_if_v2_image_const_view_t*, uint32_t) noexcept
        {
            auto* self = static_cast<FailingWriteAsyncDisplay*>(ctx);
            ++self->writes;
            return self->write_ret;
        }
        static lhal_if_v2_status_t opFlush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t,
                                           uint32_t) noexcept
        {
            auto* self = static_cast<FailingWriteAsyncDisplay*>(ctx);
            ++self->flushes;
            return self->flush_ret;
        }
        DisplayHandle handle() noexcept
        {
            static constexpr lhal_if_v2_display_ops_t kOps = {
                &opGetInfo, &opWriteRect, nullptr, nullptr, &opFlush, nullptr, nullptr, nullptr,
            };
            return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, 1u}};
        }
    };

    // 1) writeRect returns IO_ERROR and flush keeps failing -> slot stays PendingAsync
    //    and is NOT freed on destruction.
    {
        v2::memory::Allocator alloc;
        const size_t rel_before  = alloc.tempReleaseCount();
        const size_t used_before = alloc.usedBlocks();
        FailingWriteAsyncDisplay disp;
        disp.write_ret = LHAL_IF_V2_IO_ERROR;
        disp.flush_ret = LHAL_IF_V2_IO_ERROR;
        {
            StripSession session{disp.handle(), 8u, 2u, lhal_if_v2_pixel_format_rgb565_be(), &alloc};
            ASSERT_TRUE(session.valid());
            ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
            auto s0 = session.borrow();
            ASSERT_TRUE(s0);
            EXPECT_EQ(s0.commit(), LHAL_IF_V2_IO_ERROR);
            EXPECT_EQ(disp.writes, 1);
            EXPECT_EQ(session.endFrame(), LHAL_IF_V2_IO_ERROR);
            EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
        }
        EXPECT_EQ(alloc.tempReleaseCount(), rel_before + 1u);  // Only the untouched slot is freed.
        EXPECT_GT(alloc.usedBlocks(), used_before);
    }

    // 2) Once flush() succeeds, PendingAsync is cleared and all slots are freed.
    {
        v2::memory::Allocator alloc;
        const size_t rel_before  = alloc.tempReleaseCount();
        const size_t used_before = alloc.usedBlocks();
        FailingWriteAsyncDisplay disp;
        disp.write_ret = LHAL_IF_V2_IO_ERROR;
        disp.flush_ret = LHAL_IF_V2_IO_ERROR;
        {
            StripSession session{disp.handle(), 8u, 2u, lhal_if_v2_pixel_format_rgb565_be(), &alloc};
            ASSERT_TRUE(session.valid());
            ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
            auto s0 = session.borrow();
            ASSERT_TRUE(s0);
            EXPECT_EQ(s0.commit(), LHAL_IF_V2_IO_ERROR);
            EXPECT_EQ(session.endFrame(), LHAL_IF_V2_IO_ERROR);
            EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
            disp.flush_ret = LHAL_IF_V2_OK;
            EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
        }
        EXPECT_EQ(alloc.tempReleaseCount(), rel_before + 2u);
        EXPECT_EQ(alloc.usedBlocks(), used_before);
    }

    // 3) writeRect returns CLOSED (no transfer started / handle closed) -> all slots are freed.
    {
        v2::memory::Allocator alloc;
        const size_t rel_before  = alloc.tempReleaseCount();
        const size_t used_before = alloc.usedBlocks();
        FailingWriteAsyncDisplay disp;
        disp.write_ret = LHAL_IF_V2_CLOSED;
        disp.flush_ret = LHAL_IF_V2_CLOSED;
        {
            StripSession session{disp.handle(), 8u, 2u, lhal_if_v2_pixel_format_rgb565_be(), &alloc};
            ASSERT_TRUE(session.valid());
            ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
            auto s0 = session.borrow();
            ASSERT_TRUE(s0);
            EXPECT_EQ(s0.commit(), LHAL_IF_V2_CLOSED);
            EXPECT_EQ(disp.writes, 1);
            EXPECT_EQ(session.endFrame(), LHAL_IF_V2_CLOSED);
            EXPECT_EQ(session.finish(), LHAL_IF_V2_CLOSED);
        }
        EXPECT_EQ(alloc.tempReleaseCount(), rel_before + 2u);
        EXPECT_EQ(alloc.usedBlocks(), used_before);
    }

    // 4) Local Allocator destroyed while a PendingAsync slot could not be drained:
    //    the backing Temp pool stays alive so a late DMA read still sees intact pixels.
    {
        FailingWriteAsyncDisplay disp;
        disp.write_ret         = LHAL_IF_V2_OK;
        disp.flush_ret         = LHAL_IF_V2_IO_ERROR;
        const uint8_t* dma_ptr = nullptr;
        size_t dma_bytes       = 0u;
        {
            v2::memory::Allocator local_alloc;
            StripSession session{disp.handle(), 16u, 2u, lhal_if_v2_pixel_format_rgb565_be(), &local_alloc};
            ASSERT_TRUE(session.valid());
            ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
            auto s0 = session.borrow();
            ASSERT_TRUE(s0);
            auto* bytes = static_cast<uint8_t*>(s0.view().raw.data);
            dma_bytes   = static_cast<size_t>(s0.view().raw.stride_bytes) * static_cast<size_t>(s0.view().raw.height);
            ASSERT_NE(bytes, nullptr);
            ASSERT_GT(dma_bytes, 0u);
            std::memset(bytes, 0x5A, dma_bytes);
            dma_ptr = bytes;
            EXPECT_EQ(s0.commit(), LHAL_IF_V2_OK);
            EXPECT_EQ(session.endFrame(), LHAL_IF_V2_IO_ERROR);
            EXPECT_EQ(session.finish(), LHAL_IF_V2_IO_ERROR);
        }
        // Both StripSession and local_alloc are now destroyed; verify retained storage.
        for (size_t i = 0u; i < dma_bytes; ++i) {
            EXPECT_EQ(dma_ptr[i], 0x5Au);
        }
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
