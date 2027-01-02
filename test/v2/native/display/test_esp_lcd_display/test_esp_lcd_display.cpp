// SPDX-License-Identifier: MIT
// Native fake test for EspLcdDisplay (command-mode + RGB/DPI direct-FB mode).
#include <gtest/gtest.h>
#include <lhal/v2/hal/display/blitter.hpp>
#include <lhal/v2/hal/display/strip_session.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_display.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

// The display maps SDK codes through the mapping shared by the ESP-IDF backends.
namespace esp_err_map_check {
using ::lhal::v2::error::error_t;
using ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon;
static_assert(mapEspErrCommon(ESP_ERR_NOT_SUPPORTED, error_t::IO_ERROR) == error_t::UNSUPPORTED);
static_assert(mapEspErrCommon(ESP_ERR_NO_MEM, error_t::IO_ERROR) == error_t::OUT_OF_RESOURCE);
static_assert(mapEspErrCommon(ESP_ERR_INVALID_STATE, error_t::IO_ERROR, error_t::INVALID_STATE) ==
              error_t::INVALID_STATE);
static_assert(mapEspErrCommon(ESP_FAIL, error_t::IO_ERROR) == error_t::IO_ERROR);
}  // namespace esp_err_map_check

struct esp_lcd_panel_t {
    uint16_t width  = 8u;
    uint16_t height = 4u;
    std::vector<uint8_t> vram;
    int draw_calls   = 0;
    bool swap_xy     = false;
    bool mirror_x    = false;
    bool mirror_y    = false;
    bool disp_on     = true;
    bool sleep_mode  = false;
    bool fail_mirror = false;
    bool fail_draw   = false;
    std::vector<std::array<int, 4>> draw_rects;
};

extern "C" {

esp_err_t esp_lcd_panel_draw_bitmap(esp_lcd_panel_handle_t panel, int x_start, int y_start, int x_end, int y_end,
                                    const void* color_data)
{
    if (!panel || !color_data || x_end <= x_start || y_end <= y_start) {
        return ESP_ERR_INVALID_ARG;
    }
    if (panel->fail_draw) {
        return ESP_FAIL;
    }
    ++panel->draw_calls;
    panel->draw_rects.push_back({x_start, y_start, x_end, y_end});
    const int w          = x_end - x_start;
    const int h          = y_end - y_start;
    const auto* src      = static_cast<const uint8_t*>(color_data);
    const size_t row_len = static_cast<size_t>(w) * 2u;
    for (int y = 0; y < h; ++y) {
        uint8_t* dst =
            panel->vram.data() + (static_cast<size_t>(y_start + y) * panel->width + static_cast<size_t>(x_start)) * 2u;
        std::memcpy(dst, src + static_cast<size_t>(y) * row_len, row_len);
    }
    return ESP_OK;
}

esp_err_t esp_lcd_panel_swap_xy(esp_lcd_panel_handle_t panel, bool swap_axes)
{
    panel->swap_xy = swap_axes;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_mirror(esp_lcd_panel_handle_t panel, bool mirror_x, bool mirror_y)
{
    if (panel->fail_mirror) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    panel->mirror_x = mirror_x;
    panel->mirror_y = mirror_y;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_on_off(esp_lcd_panel_handle_t panel, bool on_off)
{
    panel->disp_on = on_off;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_sleep(esp_lcd_panel_handle_t panel, bool sleep)
{
    panel->sleep_mode = sleep;
    return ESP_OK;
}

}  // extern "C"

using lhal::v2::variants::frameworks::espidf::display::EspLcdDisplay;
using lhal::v2::variants::frameworks::espidf::display::EspLcdDisplayConfig;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

static_assert(!std::is_default_constructible_v<EspLcdDisplayConfig>,
              "EspLcdDisplayConfig requires panel, width, height, and native_format");

static_assert(!std::is_copy_constructible_v<EspLcdDisplay> && !std::is_move_constructible_v<EspLcdDisplay>);

TEST(EspLcdDisplayTest, SubRowAllocationLimit)
{
    using namespace lhal::v2::memory;
    static size_t request;
    Allocator alloc{FallbackOps{[](size_t n, usage_t) -> void* {
                                    request = n;
                                    return nullptr;
                                },
                                [](void*) {}}};
    // The pool combines adjacent blocks. Exceed the entire pool to observe each request.
    constexpr size_t cap     = Allocator::tempPoolSize() + 2;
    constexpr uint16_t width = cap;
    esp_lcd_panel_t panel;
    panel.width = width;
    panel.vram.resize(width * 4);
    EspLcdDisplayConfig cfg(&panel, width, 2, lhal_if_v2_pixel_format_rgb565_be());
    cfg.allocator            = &alloc;
    cfg.temp_alloc_max_bytes = cap;
    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    std::vector<uint8_t> pixels((width + 1) * 4);
    ImageConstView src(pixels.data(), cfg.native_format, width, 2, (width + 1) * 2);
    request = 0;
    ASSERT_EQ(disp.handle().writeRect(0, 0, src), LHAL_IF_V2_OK);
    EXPECT_EQ(request, cap);
    request = 0;
    ASSERT_EQ(disp.handle().fillRect({0, 0, width, 2}, 0), LHAL_IF_V2_OK);
    EXPECT_EQ(request, cap);
    cfg.temp_alloc_max_bytes = 1;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    const auto before = alloc.tempReleaseCount();
    request           = 0;
    ASSERT_EQ(disp.handle().fillRect({0, 0, width, 2}, 0), LHAL_IF_V2_OK);
    EXPECT_EQ(request, 0u);
    EXPECT_EQ(alloc.tempReleaseCount(), before);
}

TEST(EspLcdDisplayTest, TemporaryStageSmallerThanTileFallsBackToStack)
{
    using lhal::v2::display::detail::stagingRequest;
    EXPECT_EQ(stagingRequest(32, 7, 2), 6u);
    EXPECT_EQ(stagingRequest(32, 8, 3), 6u);
    EXPECT_EQ(stagingRequest(32, 1, 2), 0u);
    esp_lcd_panel_t panel;
    panel.vram.resize(64);
    lhal::v2::memory::Allocator alloc;
    EspLcdDisplayConfig cfg(&panel, 8, 4, lhal_if_v2_pixel_format_rgb565_be());
    cfg.align_x              = 2;
    cfg.align_y              = 2;
    cfg.allocator            = &alloc;
    cfg.temp_alloc_max_bytes = 7;
    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    const auto before = alloc.tempReleaseCount();
    auto h            = disp.handle();
    ASSERT_EQ(h.fillRect({0, 0, 8, 4}, 0x1234), LHAL_IF_V2_OK);
    EXPECT_EQ(alloc.tempReleaseCount(), before + 1);
    EXPECT_EQ(panel.vram[62], 0x34);
    std::array<uint8_t, 80> data{};
    ImageConstView src(data.data(), cfg.native_format, 8, 4, 20);
    ASSERT_EQ(h.writeRect(0, 0, src), LHAL_IF_V2_OK);
    EXPECT_EQ(alloc.tempReleaseCount(), before + 2);
    EXPECT_EQ(panel.vram[62], 0);
}

TEST(EspLcdDisplayTest, OneRowStageWithTwoRowAlignment)
{
    esp_lcd_panel_t panel;
    panel.vram.resize(64);
    std::array<uint8_t, 16> stage{};
    EspLcdDisplayConfig cfg(&panel, 8, 4, lhal_if_v2_pixel_format_rgb565_be());
    cfg.align_y           = 2;
    cfg.staging_buf       = stage.data();
    cfg.staging_buf_bytes = stage.size();
    cfg.allow_transform   = false;
    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    auto h = disp.handle();
    ASSERT_NE(h.extTransform(), nullptr);
    EXPECT_EQ(h.extTransform()->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY),
              LHAL_IF_V2_UNSUPPORTED);
    ASSERT_EQ(h.fillRect({0, 0, 8, 4}, 0x1234), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.vram[62], 0x34);
    std::array<uint8_t, 80> data{};
    ImageConstView src(data.data(), cfg.native_format, 8, 4, 20);
    ASSERT_EQ(h.writeRect(0, 0, src), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.vram[62], 0);
}

TEST(EspLcdDisplayTest, CommandModePackedStridedFillAsyncAndExtensions)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);

    struct WaitCtx {
        int waits           = 0;
        uint16_t brightness = 0u;
    } wctx;

    std::array<uint8_t, 64> stage{};
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
    cfg.staging_buf       = stage.data();
    cfg.staging_buf_bytes = stage.size();
    cfg.wait_done_cb      = [](void* c, uint32_t) -> lhal_if_v2_status_t {
        ++static_cast<WaitCtx*>(c)->waits;
        return LHAL_IF_V2_OK;
    };
    cfg.set_brightness_cb = [](void* c, uint16_t lvl) -> lhal_if_v2_status_t {
        static_cast<WaitCtx*>(c)->brightness = lvl;
        return LHAL_IF_V2_OK;
    };
    cfg.user_ctx = &wctx;

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    ASSERT_TRUE(h.valid());

    // Command mode: read_rect & EXT_DIRECT_FB unsupported
    std::array<uint8_t, 8> rbuf{};
    ImageView rview(rbuf.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
    EXPECT_EQ(h.readRect(0u, 0u, rview), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.extDirectFb(), nullptr);

    // Fill 8x4 with RGB565_BE red [0xF8, 0x00] -> raw_color = 0x00F8
    ASSERT_EQ(h.fillRect({0u, 0u, 8u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.vram[0], 0xF8u);
    EXPECT_EQ(fake_panel.vram[1], 0x00u);

    // Tightly packed async write -> deferred wait until flush()
    const int waits_before              = wctx.waits;
    std::array<uint8_t, 2 * 2 * 2> tile = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    ImageConstView tile_view(tile.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
    ASSERT_EQ(h.writeRect(1u, 1u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.waits, waits_before);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.waits, waits_before + 1);
    EXPECT_EQ(fake_panel.vram[(1u * 8u + 1u) * 2u], 0x11u);
    EXPECT_EQ(fake_panel.vram[(2u * 8u + 2u) * 2u + 1u], 0x88u);

    // Strided sub-view write (packs via staging buffer)
    std::array<uint8_t, 4 * 2 * 2> big{};
    big[(0u * 4u + 1u) * 2u]     = 0xAAu;
    big[(0u * 4u + 1u) * 2u + 1] = 0xBBu;
    ImageConstView big_root(big.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 2u);
    ASSERT_EQ(h.writeRect(4u, 0u, big_root.subView(1u, 0u, 1u, 1u)), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.vram[4u * 2u], 0xAAu);
    EXPECT_EQ(fake_panel.vram[4u * 2u + 1u], 0xBBu);

    // EXT_TRANSFORM + rollback on mirror failure
    const auto* tx = h.extTransform();
    ASSERT_NE(tx, nullptr);
    ASSERT_EQ(tx->set_transform(h.raw.ctx, h.raw.token,
                                LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_OK);
    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.width, 4u);
    EXPECT_EQ(info.height, 8u);

    fake_panel.fail_mirror = true;
    EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_NONE), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_TRUE(fake_panel.swap_xy);  // Rolled back cleanly

    // EXT_POWER
    const auto* pwr = h.extPower();
    ASSERT_NE(pwr, nullptr);
    ASSERT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_FALSE(fake_panel.disp_on);
    ASSERT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_TRUE(fake_panel.sleep_mode);
    ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 32768u), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.brightness, 32768u);
}

TEST(EspLcdDisplayTest, BrightnessHandleBehindExtPower)
{
    struct Provider {
        uint16_t level = 1234u;
        uint64_t token = 7u;
        int cb_calls   = 0;
    } out;
    static constexpr lhal::v2::display::BrightnessOps ops{
        [](void* c, uint64_t token, uint16_t level) noexcept -> lhal_if_v2_status_t {
            auto* p = static_cast<Provider*>(c);
            if (p->token != token) return LHAL_IF_V2_CLOSED;
            p->level = level;
            return LHAL_IF_V2_OK;
        },
        nullptr};

    esp_lcd_panel_t fake_panel;
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
    EspLcdDisplay disp;

    // Without an output the call is unsupported.
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    uint16_t level  = 0xBEEFu;
    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    disp.end();

    // Callback-only brightness does not cache a separate value for get_brightness().
    cfg.user_ctx          = &out;
    cfg.set_brightness_cb = [](void* c, uint16_t) -> lhal_if_v2_status_t {
        ++static_cast<Provider*>(c)->cb_calls;
        return LHAL_IF_V2_OK;
    };
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    h = disp.handle();
    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 22222u), LHAL_IF_V2_OK);
    EXPECT_EQ(out.cb_calls, 1);
    EXPECT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_UNSUPPORTED);
    disp.end();
    out.cb_calls = 0;

    // BrightnessHandle without get_level returns UNSUPPORTED.
    cfg.setBrightness({&out, &ops, 7u});
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    h = disp.handle();
    EXPECT_EQ(out.level, 1234u);  // begin() leaves the level alone.
    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 51400u), LHAL_IF_V2_OK);
    EXPECT_EQ(out.level, 51400u);
    EXPECT_EQ(out.cb_calls, 0);
    EXPECT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_UNSUPPORTED);

    // A closed output is an I/O error, not a closed display.
    out.token = 8u;
    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_IO_ERROR);
    out.token = 7u;
    disp.end();
    EXPECT_EQ(h.extPower(), nullptr);
    EXPECT_EQ(out.level, 51400u);

    // With get_level implemented, get_brightness delegates directly to the source.
    static constexpr lhal::v2::display::BrightnessOps ops_rw{
        ops.set_level, [](void* c, uint64_t token, uint16_t* out_level) noexcept -> lhal_if_v2_status_t {
            auto* p = static_cast<Provider*>(c);
            if (p->token != token) return LHAL_IF_V2_CLOSED;
            *out_level = p->level;
            return LHAL_IF_V2_OK;
        }};
    cfg.setBrightness({&out, &ops_rw, 7u});
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    h     = disp.handle();
    level = 0u;
    ASSERT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
    EXPECT_EQ(level, 51400u);
    out.level = 0u;  // Direct change on source is reflected immediately.
    ASSERT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
    EXPECT_EQ(level, 0u);
    out.token = 9u;
    EXPECT_EQ(h.extPower()->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_IO_ERROR);
    disp.end();
}

TEST(EspLcdDisplayTest, DirectFbModeForRgbDpiPanels)
{
    esp_lcd_panel_t fake_panel;
    std::array<uint8_t, 4 * 4 * 2> rgb_fb{};
    int present_calls = 0;

    EspLcdDisplayConfig cfg(&fake_panel, 4u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.direct_fb  = rgb_fb.data();
    cfg.present_cb = [](void* c, const lhal_if_v2_image_rect_t*, uint32_t) -> lhal_if_v2_status_t {
        ++(*static_cast<int*>(c));
        return LHAL_IF_V2_OK;
    };
    cfg.user_ctx = &present_calls;

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    const auto* dfb = h.extDirectFb();
    ASSERT_NE(dfb, nullptr);
    lhal_if_v2_image_view_t view{};
    ASSERT_EQ(dfb->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
    static_cast<uint8_t*>(view.data)[0] = 0x34u;
    static_cast<uint8_t*>(view.data)[1] = 0x12u;
    ASSERT_EQ(dfb->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(present_calls, 1);

    std::array<uint8_t, 2> px{};
    ImageView rview(px.data(), lhal_if_v2_pixel_format_rgb565_le(), 1u, 1u);
    ASSERT_EQ(h.readRect(0u, 0u, rview), LHAL_IF_V2_OK);
    EXPECT_EQ(px[0], 0x34u);
    EXPECT_EQ(px[1], 0x12u);
}

TEST(EspLcdDisplayTest, ZeroTempCapNeverBorrowsFromTheAllocator)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 320u;
    fake_panel.height = 2u;
    fake_panel.vram.assign(320u * 2u * 2u, 0u);

    lhal::v2::memory::Allocator alloc;
    const auto cfg = EspLcdDisplayConfig(&fake_panel, 320u, 2u, lhal_if_v2_pixel_format_rgb565_be())
                         .withAllocator(&alloc)
                         .setTempAllocMaxBytes(0u);

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    const size_t before = alloc.tempReleaseCount();
    ASSERT_EQ(disp.handle().fillRect({0u, 0u, 320u, 2u}, 0x1F00u), LHAL_IF_V2_OK);
    EXPECT_EQ(alloc.tempReleaseCount(), before);
    EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 1u], 0x1Fu);
}

TEST(EspLcdDisplayTest, AllocatorTempStagingAndHorizontalTileFallback)
{
    // 1) lhal::v2::memory::Allocator temp borrow & immediate release
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 320u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(320u * 4u * 2u, 0u);

        lhal::v2::memory::Allocator alloc;
        EspLcdDisplayConfig cfg(&fake_panel, 320u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.allocator = &alloc;

        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 320u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0xF8u);
        EXPECT_EQ(fake_panel.vram[320u * 4u * 2u - 2u], 0xF8u);
        EXPECT_EQ(fake_panel.vram[320u * 4u * 2u - 1u], 0x00u);
    }

    // 2) No staging_buf and no allocator: horizontal tile fallback on 320px wide row (> 256B stack)
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 320u;
        fake_panel.height = 2u;
        fake_panel.vram.assign(320u * 2u * 2u, 0u);

        EspLcdDisplayConfig cfg(&fake_panel, 320u, 2u, lhal_if_v2_pixel_format_rgb565_be());

        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 320u, 2u}, 0x1F00u), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0x00u);
        EXPECT_EQ(fake_panel.vram[1], 0x1Fu);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 2u], 0x00u);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 1u], 0x1Fu);

        // Strided write_rect wider than 256B stack buffer
        std::vector<uint8_t> wide_src(324u * 2u * 2u, 0x5Au);
        ImageConstView root(wide_src.data(), lhal_if_v2_pixel_format_rgb565_be(), 324u, 2u);
        ASSERT_EQ(h.writeRect(0u, 0u, root.subView(2u, 0u, 320u, 2u)), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0x5Au);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 1u], 0x5Au);
    }
}

TEST(EspLcdDisplayTest, AsyncPendingDrainedBeforeSyncOpsAndOnEnd)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    struct WaitCtx {
        int waits = 0;
    } wctx;
    std::array<uint8_t, 64> stage{};
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
    cfg.staging_buf       = stage.data();
    cfg.staging_buf_bytes = stage.size();
    cfg.wait_done_cb      = [](void* c, uint32_t) -> lhal_if_v2_status_t {
        ++static_cast<WaitCtx*>(c)->waits;
        return LHAL_IF_V2_OK;
    };
    cfg.user_ctx = &wctx;
    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h                     = disp.handle();
    std::array<uint8_t, 2 * 2 * 2> tile = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    ImageConstView tile_view(tile.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
    ASSERT_EQ(h.writeRect(0u, 0u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    const int waits_after_async = wctx.waits;
    const int draws_after_async = fake_panel.draw_calls;
    // Sync fill must drain the pending async transfer first, then draw.
    ASSERT_EQ(h.fillRect({4u, 0u, 2u, 2u}, 0x00F8u), LHAL_IF_V2_OK);
    EXPECT_GT(wctx.waits, waits_after_async);
    EXPECT_GT(fake_panel.draw_calls, draws_after_async);
    // Sync packed write likewise drains first.
    ASSERT_EQ(h.writeRect(0u, 2u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    const int waits2 = wctx.waits;
    ASSERT_EQ(h.writeRect(2u, 2u, tile_view), LHAL_IF_V2_OK);
    EXPECT_GT(wctx.waits, waits2);
    // end() drains a still-pending async transfer.
    ASSERT_EQ(h.writeRect(4u, 2u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    const int waits3 = wctx.waits;
    disp.end();
    EXPECT_GT(wctx.waits, waits3);
    const int before_destroy = wctx.waits;
    {
        EspLcdDisplay pending;
        ASSERT_EQ(pending.begin(cfg), LHAL_IF_V2_OK);
        ASSERT_EQ(pending.handle().writeRect(0u, 0u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        EXPECT_EQ(wctx.waits, before_destroy);
    }
    EXPECT_EQ(wctx.waits, before_destroy + 1);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_CLOSED);
}

TEST(EspLcdDisplayTest, ReadRectNullFlushZeroBusyAndAlignAndRebegin)
{
    // readRect(nullptr) and flush(0) BUSY
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.wait_done_cb = [](void*, uint32_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_TIMEOUT_ERROR; };
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        EXPECT_EQ(h.raw.ops->read_rect(h.raw.ctx, h.raw.token, 0u, 0u, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
        std::array<uint8_t, 2 * 2 * 2> tile{};
        ImageConstView tile_view(tile.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
        ASSERT_EQ(h.writeRect(0u, 0u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        EXPECT_EQ(h.flush(nullptr, 0u), LHAL_IF_V2_BUSY);
    }
    // align_x/align_y staging split: 4px wide (8B row), 24B staging -> 3 rows raw, aligned to 2
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 4u;
        fake_panel.height = 6u;
        fake_panel.vram.assign(4u * 6u * 2u, 0u);
        std::array<uint8_t, 24> stage{};
        EspLcdDisplayConfig cfg(&fake_panel, 4u, 6u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.align_x           = 2u;
        cfg.align_y           = 2u;
        cfg.staging_buf       = stage.data();
        cfg.staging_buf_bytes = stage.size();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 4u, 6u}, 0x00F8u), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.draw_calls, 3);  // chunks of 2 rows, not 3+3
    }
    // Re-begin failing in _fb.begin invalidates the old token
    {
        esp_lcd_panel_t fake_panel;
        std::array<uint8_t, 4 * 4 * 2> rgb_fb{};
        EspLcdDisplayConfig cfg(&fake_panel, 4u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.direct_fb = rgb_fb.data();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle old    = disp.handle();
        cfg.direct_fb_stride = 1;  // too small -> _fb.begin fails
        EXPECT_NE(disp.begin(cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(old.flush(), LHAL_IF_V2_CLOSED);
        EXPECT_FALSE(disp.handle().valid());
    }
}

TEST(EspLcdDisplayTest, HorizontalTileAlignYAndOutOfResource)
{
    // fillRect via horizontal tiles: 8x4 panel, staging 12B < packed_row 16B, align 2x2 -> tiles 2 wide x 2 high
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        std::array<uint8_t, 12> stage{};
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.align_x           = 2u;
        cfg.align_y           = 2u;
        cfg.staging_buf       = stage.data();
        cfg.staging_buf_bytes = stage.size();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 8u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
        ASSERT_EQ(fake_panel.draw_rects.size(), 8u);  // (8/2) x (4/2)
        for (const auto& r : fake_panel.draw_rects) {
            EXPECT_EQ((r[2] - r[0]) % 2, 0);
            EXPECT_EQ((r[3] - r[1]) % 2, 0);
            EXPECT_EQ(r[2] - r[0], 2);
            EXPECT_EQ(r[3] - r[1], 2);
            EXPECT_EQ(r[0] % 2, 0);
            EXPECT_EQ(r[1] % 2, 0);
        }
        EXPECT_EQ(fake_panel.vram[0], 0xF8u);
        EXPECT_EQ(fake_panel.vram[(3u * 8u + 7u) * 2u], 0xF8u);
    }
    // strided writeRect via horizontal tiles
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        std::array<uint8_t, 12> stage{};
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.align_x           = 2u;
        cfg.align_y           = 2u;
        cfg.staging_buf       = stage.data();
        cfg.staging_buf_bytes = stage.size();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        std::vector<uint8_t> src_mem(10u * 4u * 2u, 0x5Au);
        ImageConstView root(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 10u, 4u);
        ASSERT_EQ(h.writeRect(0u, 0u, root.subView(1u, 0u, 8u, 4u)), LHAL_IF_V2_OK);
        ASSERT_EQ(fake_panel.draw_rects.size(), 8u);
        for (const auto& r : fake_panel.draw_rects) {
            EXPECT_EQ(r[2] - r[0], 2);
            EXPECT_EQ(r[3] - r[1], 2);
        }
        EXPECT_EQ(fake_panel.vram[0], 0x5Au);
        EXPECT_EQ(fake_panel.vram[(3u * 8u + 7u) * 2u + 1u], 0x5Au);
    }
    // staging smaller than one tile (align_y rows x align_x cols) -> OUT_OF_RESOURCE
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        std::array<uint8_t, 2> stage{};
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.align_x           = 2u;
        cfg.align_y           = 2u;
        cfg.staging_buf       = stage.data();
        cfg.staging_buf_bytes = stage.size();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        EXPECT_EQ(h.fillRect({0u, 0u, 8u, 4u}, 0x00F8u), LHAL_IF_V2_OUT_OF_RESOURCE);
        std::vector<uint8_t> src_mem(10u * 4u * 2u, 0x5Au);
        ImageConstView root(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 10u, 4u);
        EXPECT_EQ(h.writeRect(0u, 0u, root.subView(1u, 0u, 8u, 4u)), LHAL_IF_V2_OUT_OF_RESOURCE);
        EXPECT_EQ(fake_panel.draw_calls, 0);
    }
}

TEST(EspLcdDisplayTest, SetTransformBusyDuringAsyncAndDirectFbLock)
{
    // ASYNC pending -> BUSY
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_be());
        cfg.wait_done_cb = [](void*, uint32_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        std::array<uint8_t, 2 * 2 * 2> tile{};
        ImageConstView tile_view(tile.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
        ASSERT_EQ(h.writeRect(0u, 0u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        const auto* tx = h.extTransform();
        ASSERT_NE(tx, nullptr);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_BUSY);
        EXPECT_FALSE(fake_panel.mirror_x);
        ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_OK);
        EXPECT_TRUE(fake_panel.mirror_x);
    }
    // direct_fb locked -> BUSY
    {
        esp_lcd_panel_t fake_panel;
        std::array<uint8_t, 4 * 4 * 2> rgb_fb{};
        EspLcdDisplayConfig cfg(&fake_panel, 4u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.direct_fb = rgb_fb.data();
        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        const auto* dfb = h.extDirectFb();
        ASSERT_NE(dfb, nullptr);
        lhal_if_v2_image_view_t view{};
        ASSERT_EQ(dfb->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
        const auto* tx = h.extTransform();
        ASSERT_NE(tx, nullptr);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_BUSY);
        EXPECT_FALSE(fake_panel.mirror_x);
        ASSERT_EQ(dfb->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_OK);
    }
}

TEST(EspLcdDisplayTest, MultiFbBlitterAndNoOpSecondFlush)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);

    std::array<uint8_t, 8 * 4 * 2> fb0{};
    std::array<uint8_t, 8 * 4 * 2> fb1{};
    std::array<uint8_t, 8 * 4 * 2> fb2{};
    void* fbs[3] = {fb0.data(), fb1.data(), fb2.data()};

    lhal::v2::display::CpuBlitter cpu;
    int vsync_calls = 0;

    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setFrameBuffers(fbs, 3u)
        .setBlitter(cpu.handle())
        .setUserCtx(&vsync_calls)
        .setWaitVsyncCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            ++(*static_cast<int*>(ctx));
            return LHAL_IF_V2_OK;
        });

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED, 0u);
    EXPECT_EQ(info.caps & LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB, 0u);
    EXPECT_EQ(h.extDirectFb(), nullptr);

    // Use StripSession with explicit non-native input format (RGB565_BE -> RGB565_LE via CpuBlitter)
    lhal::v2::display::StripSession session{h, 2u, 2u, lhal_if_v2_pixel_format_rgb565_be()};
    // Existing StripSession(h, 0) overload must remain unambiguous
    lhal::v2::display::StripSession zero_rows{h, 0};
    EXPECT_FALSE(zero_rows.valid());
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.mode(), lhal::v2::display::StripSession::Mode::GenericWriteRect);

    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    while (auto strip = session.borrow()) {
        auto* p = static_cast<uint8_t*>(strip.view().raw.data);
        for (uint16_t i = 0u; i < strip.height() * 8u; ++i) {
            p[i * 2u + 0u] = 0xABu;
            p[i * 2u + 1u] = 0xCDu;
        }
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    // Frame 1 drew into fb1 and presented once (CpuBlitter is not DMA_VISIBLE -> full height sync)
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(vsync_calls, 1);
    EXPECT_EQ(fake_panel.draw_rects[0][3], 4);
    EXPECT_EQ(fb1[0], 0xCDu);
    EXPECT_EQ(fb1[1], 0xABu);

    // Second flush via finish() with NO writes MUST NOT rotate or re-present
    ASSERT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(vsync_calls, 1);

    // Frame 2 draws into fb2
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    while (auto strip = session.borrow()) {
        auto* p = static_cast<uint8_t*>(strip.view().raw.data);
        std::memset(p, 0x55, strip.height() * 8u * 2u);
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 2);
    EXPECT_EQ(vsync_calls, 2);
    EXPECT_EQ(fb2[0], 0x55u);
}

TEST(EspLcdDisplayTest, MultiFbDmaVisibleBlitterUsesSingleRowPresent)
{
    struct DmaVisibleBlitter {
        lhal::v2::display::CpuBlitter cpu;
        lhal_if::v2::BlitterHandle handle() noexcept
        {
            static const lhal_if_v2_blitter_ops_t kOps{&opGetInfo, &opBlit, nullptr, nullptr};
            return lhal_if::v2::BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, 1u}};
        }
        static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_blitter_info_t* out) noexcept
        {
            out->caps           = LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP | LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE;
            out->dst_addr_align = 1u;
            out->dst_size_align = 1u;
            return LHAL_IF_V2_OK;
        }
        static lhal_if_v2_status_t opBlit(void* ctx, uint64_t, const lhal_if_v2_image_view_t* dst,
                                          const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
        {
            auto* self = static_cast<DmaVisibleBlitter*>(ctx);
            return self->cpu.handle().blit(ImageView{*dst}, ImageConstView{*src}, flags);
        }
    };

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);

    std::array<uint8_t, 8 * 4 * 2> fb0{};
    std::array<uint8_t, 8 * 4 * 2> fb1{};
    void* fbs[2] = {fb0.data(), fb1.data()};

    DmaVisibleBlitter dma_blitter;
    int vsync_calls = 0;

    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setFrameBuffers(fbs, 2u)
        .setBlitter(dma_blitter.handle())
        .setUserCtx(&vsync_calls)
        .setWaitVsyncCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            ++(*static_cast<int*>(ctx));
            return LHAL_IF_V2_OK;
        });

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 8u, 4u);
    ASSERT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);

    // 2-FB waits 2 VSYNCs, and DMA_VISIBLE blitter uses 1-row O(1) present rect
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(fake_panel.draw_rects[0][3], 1);
    EXPECT_EQ(vsync_calls, 2);
}

TEST(EspLcdDisplayTest, MultiFbVsyncSeqSkipsWaitWhenAlreadyFree)
{
    struct VsyncState {
        uint32_t seq   = 10u;
        int wait_calls = 0;
    } vs;

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);

    std::array<uint8_t, 8 * 4 * 2> fb0{}, fb1{}, fb2{};
    void* fbs[3] = {fb0.data(), fb1.data(), fb2.data()};

    lhal::v2::display::CpuBlitter cpu;
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setFrameBuffers(fbs, 3u)
        .setBlitter(cpu.handle())
        .setUserCtx(&vs)
        .setGetVsyncSeqCb([](void* ctx) -> uint32_t { return static_cast<VsyncState*>(ctx)->seq; })
        .setWaitVsyncCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            auto* s = static_cast<VsyncState*>(ctx);
            ++s->wait_calls;
            ++s->seq;
            return LHAL_IF_V2_OK;
        });

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 8u, 4u);

    // Frame 1 (fb1 presented, fb0 released at seq=10): next is fb2 (never released) -> 0 waits
    ASSERT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(vs.wait_calls, 0);

    // Advance 3 VSYNCs (slow 40ms frame); Frame 2 (fb2 presented, fb1 released at seq=13):
    // next is fb0 (released at seq=10, now seq=13, diff=3 >= 2) -> 0 waits!
    vs.seq += 3u;
    ASSERT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(vs.wait_calls, 0);

    // Fast frame (0 VSYNCs elapsed): Frame 3 (fb0 presented, fb2 released at seq=13):
    // next is fb1 (released at seq=13, now seq=13, diff=0 < 2) -> waits 2 VSYNCs!
    ASSERT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(vs.wait_calls, 2);
}

TEST(EspLcdDisplayTest, MultiFbTwoBufferFirstFlushWaitsAndResumeOnBusy)
{
    struct VsyncState {
        uint32_t seq   = 0u;
        int wait_calls = 0;
        bool fail_next = true;
    } vs;

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{}, fb1{};
    void* fbs[2] = {fb0.data(), fb1.data()};

    lhal::v2::display::CpuBlitter cpu;
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setFrameBuffers(fbs, 2u, 0, true)
        .setBlitter(cpu.handle())
        .setUserCtx(&vs)
        .setGetVsyncSeqCb([](void* ctx) -> uint32_t { return static_cast<VsyncState*>(ctx)->seq; })
        .setWaitVsyncCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            auto* s = static_cast<VsyncState*>(ctx);
            ++s->wait_calls;
            if (s->fail_next) {
                s->fail_next = false;
                return LHAL_IF_V2_BUSY;
            }
            ++s->seq;
            return LHAL_IF_V2_OK;
        });

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 8u, 4u);

    // lock_fb held -> blitter writeRect returns BUSY (H06)
    lhal_if_v2_image_view_t locked{};
    ASSERT_EQ(h.extDirectFb()->lock_fb(h.raw.ctx, h.raw.token, &locked, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_BUSY);
    ASSERT_EQ(h.extDirectFb()->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);

    // First flush on 2-FB releases fb0 and must wait 2 VSYNCs (H02).
    // First wait fails with BUSY -> panel already switched (draw_calls=1),
    // subsequent writeRect returns BUSY, retry flush resumes wait without re-presenting (H03).
    ASSERT_EQ(h.flush(), LHAL_IF_V2_BUSY);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_BUSY);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(vs.seq, 2u);
}

namespace {
struct FakeAsyncDisplayBlitter {
    int submit_calls             = 0;
    int wait_calls               = 0;
    uint32_t async_depth         = 0u;  // 0 omits PrivateAsyncQueueExt
    lhal_if_v2_status_t submit_r = LHAL_IF_V2_OK;
    lhal::v2::display::detail::PrivateAsyncQueueExt depth_ext{0u};

    lhal_if::v2::BlitterHandle handle() noexcept
    {
        return lhal_if::v2::BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, 1u}};
    }
    static lhal_if_v2_status_t opGetInfo(void*, uint64_t, lhal_if_v2_blitter_info_t* out) noexcept
    {
        out->caps           = LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE | LHAL_IF_V2_BLITTER_CAP_ASYNC;
        out->dst_addr_align = 1u;
        out->dst_size_align = 1u;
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
        auto* self = static_cast<FakeAsyncDisplayBlitter*>(ctx);
        ++self->submit_calls;
        return self->submit_r;
    }
    static lhal_if_v2_status_t extWait(void* ctx, uint64_t, uint32_t) noexcept
    {
        ++static_cast<FakeAsyncDisplayBlitter*>(ctx)->wait_calls;
        return LHAL_IF_V2_OK;
    }
    static const void* opQueryExt(void* ctx, uint64_t, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<FakeAsyncDisplayBlitter*>(ctx);
        if (ext_id == LHAL_IF_V2_BLITTER_EXT_ASYNC) {
            return &kExt;
        }
        if (ext_id == lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId && self->async_depth > 0u) {
            self->depth_ext.max_pending = self->async_depth;
            return &self->depth_ext;
        }
        return nullptr;
    }
    static constexpr lhal_if_v2_blitter_ext_async_t kExt{&extSubmit, &extWait};
    static constexpr lhal_if_v2_blitter_ops_t kOps{&opGetInfo, &opBlit, nullptr, &opQueryExt};
};
}  // namespace

TEST(EspLcdDisplayTest, NoPresentCapNeedsSingleFramebufferAndDirectAsyncBlitter)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{};
    std::array<uint8_t, 8 * 4 * 2> fb1{};
    void* fbs[2] = {fb0.data(), fb1.data()};
    FakeAsyncDisplayBlitter async_blitter;
    lhal::v2::display::CpuBlitter cpu;

    const auto noPresent = [&](const EspLcdDisplayConfig& cfg) {
        EspLcdDisplay disp;
        EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        lhal_if_v2_display_info_t info{};
        EXPECT_EQ(disp.handle().getInfo(info), LHAL_IF_V2_OK);
        return (info.caps & LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT) != 0u;
    };
    const EspLcdDisplayConfig base(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());

    EXPECT_TRUE(noPresent(EspLcdDisplayConfig(base).setDirectFb(fb0.data()).setBlitter(async_blitter.handle())));
    EXPECT_FALSE(noPresent(EspLcdDisplayConfig(base).setDirectFb(fb0.data()).setBlitter(cpu.handle())));
    EXPECT_FALSE(noPresent(EspLcdDisplayConfig(base).setDirectFb(fb0.data())));
    EXPECT_FALSE(noPresent(EspLcdDisplayConfig(base).setFrameBuffers(fbs, 2u).setBlitter(async_blitter.handle())));
    EXPECT_FALSE(noPresent(EspLcdDisplayConfig(base)
                               .setDirectFb(fb0.data())
                               .setBlitter(async_blitter.handle())
                               .setPresentCb([](void*, const lhal_if_v2_image_rect_t*,
                                                uint32_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; })));
}

TEST(EspLcdDisplayTest, NoPresentCapFallbackWriteRectMakesPixelsVisibleWithoutFlush)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{};
    FakeAsyncDisplayBlitter async_blitter;
    async_blitter.submit_r = LHAL_IF_V2_UNSUPPORTED;

    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setDirectFb(fb0.data()).setBlitter(async_blitter.handle());

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    ASSERT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT, 0u);

    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    for (size_t y = 0u; y < 4u; ++y) {
        for (size_t x = 0u; x < 8u; ++x) {
            const size_t off = (y * 8u + x) * 2u;
            src_mem[off]     = static_cast<uint8_t>(0x20u + y * 0x10u + x);
            src_mem[off + 1] = static_cast<uint8_t>(0xA0u + y * 0x08u + x);
        }
    }
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_le(), 8u, 4u);

    ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(async_blitter.submit_calls, 1);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(std::memcmp(fb0.data(), src_mem.data(), src_mem.size()), 0);
    EXPECT_EQ(std::memcmp(fake_panel.vram.data(), src_mem.data(), src_mem.size()), 0);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 1);

    // Non-msync fallback failure keeps _draw_cpu_dirty across a subsequent
    // successful blitter write so flush() still presents the full buffer.
    std::array<uint8_t, 8 * 4 * 2> src_mem2{};
    src_mem2.fill(0x77u);
    ImageConstView src2(src_mem2.data(), lhal_if_v2_pixel_format_rgb565_le(), 8u, 4u);
    fake_panel.fail_draw = true;
    EXPECT_EQ(h.writeRect(0u, 0u, src2, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_IO_ERROR);
    fake_panel.fail_draw   = false;
    async_blitter.submit_r = LHAL_IF_V2_OK;
    ASSERT_EQ(h.writeRect(0u, 0u, src2, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 2);
    EXPECT_EQ(std::memcmp(fake_panel.vram.data(), src_mem2.data(), src_mem2.size()), 0);
}

TEST(EspLcdDisplayTest, NoPresentCapFallbackWaitsDoneCbAndRetainsDirtyOnWaitFailure)
{
    struct WaitState {
        int calls               = 0;
        lhal_if_v2_status_t ret = LHAL_IF_V2_OK;
    } ws;

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{};
    FakeAsyncDisplayBlitter async_blitter;
    async_blitter.submit_r = LHAL_IF_V2_UNSUPPORTED;

    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setDirectFb(fb0.data())
        .setBlitter(async_blitter.handle())
        .setUserCtx(&ws)
        .setWaitDoneCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            auto* s = static_cast<WaitState*>(ctx);
            ++s->calls;
            return s->ret;
        });

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    src_mem.fill(0x33u);
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_le(), 8u, 4u);

    // Wait failure returns the error, keeps _async_pending and _draw_cpu_dirty.
    ws.ret = LHAL_IF_V2_TIMEOUT_ERROR;
    EXPECT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(ws.calls, 1);
    EXPECT_EQ(fake_panel.draw_calls, 1);

    // Once wait recovers, flush drains the pending draw and presents the dirty FB.
    ws.ret = LHAL_IF_V2_OK;
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(ws.calls, 2);
    EXPECT_EQ(fake_panel.draw_calls, 2);
    EXPECT_EQ(std::memcmp(fake_panel.vram.data(), src_mem.data(), src_mem.size()), 0);
}

TEST(EspLcdDisplayTest, AsyncBlitterFlushNoPresentAndOneVsyncGuard)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{};
    std::array<uint8_t, 8 * 4 * 2> fb1{};
    std::array<uint8_t, 8 * 4 * 2> fb2{};
    void* fbs[3] = {fb0.data(), fb1.data(), fb2.data()};

    struct VsyncState {
        uint32_t seq = 0u;
    } vs;
    FakeAsyncDisplayBlitter blitter;

    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setFrameBuffers(fbs, 3u)
        .setBlitter(blitter.handle())
        .setUserCtx(&vs)
        .setGetVsyncSeqCb([](void* ctx) -> uint32_t { return static_cast<VsyncState*>(ctx)->seq; })
        .setWaitVsyncCb([](void* ctx, uint32_t) -> lhal_if_v2_status_t {
            ++static_cast<VsyncState*>(ctx)->seq;
            return LHAL_IF_V2_OK;
        })
        .setVsyncGuardEdges(1u);

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE, 0u);

    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 8u, 4u);

    // Async writeRect submits without blocking; setTransform must return BUSY while pending
    ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(blitter.submit_calls, 1);
    EXPECT_EQ(blitter.wait_calls, 0);
    const auto* xform = h.extTransform();
    ASSERT_NE(xform, nullptr);
    EXPECT_EQ(xform->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_BUSY);
    ASSERT_EQ(h.flush(nullptr, UINT32_MAX, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT), LHAL_IF_V2_OK);
    EXPECT_EQ(blitter.wait_calls, 1);
    EXPECT_EQ(fake_panel.draw_calls, 0);

    // Full flush presents fb1 (releases fb0 at seq=0); next draw is fb2 (unreleased -> 0 VSYNC waits)
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.draw_calls, 1);
    EXPECT_EQ(vs.seq, 0u);

    // Write fb2 and flush -> releases fb1, next draw is fb0 (guard=1 -> waits only 1 VSYNC)
    ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(blitter.wait_calls, 2);
    EXPECT_EQ(fake_panel.draw_calls, 2);
    EXPECT_EQ(vs.seq, 1u);
}

TEST(EspLcdDisplayTest, PrivateAsyncQueueExtPropagatesThroughFallbackBlitterOnlyWhenDepthGt1)
{
    using lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId;
    using lhal::v2::display::detail::kPrivateDisplayAsyncQueueExtId;
    using lhal::v2::display::detail::PrivateAsyncQueueExt;

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);
    std::array<uint8_t, 8 * 4 * 2> fb0{};

    FakeAsyncDisplayBlitter async_blitter;
    async_blitter.async_depth = 4u;
    lhal::v2::display::CpuBlitter cpu;
    const auto noop_sync = [](void*, const lhal_if_v2_image_view_t*) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
    lhal::v2::display::FallbackBlitter fb_blitter(async_blitter.handle(), cpu.handle(), noop_sync);

    // Depth-4 propagates through DMA-visible FallbackBlitter -> EspLcdDisplay.
    const auto* bq =
        static_cast<const PrivateAsyncQueueExt*>(fb_blitter.handle().queryExt(kPrivateBlitterAsyncQueueExtId));
    ASSERT_NE(bq, nullptr);
    EXPECT_EQ(bq->max_pending, 4u);

    std::array<uint8_t, 8 * 4 * 2> src_mem{};
    ImageConstView src(src_mem.data(), lhal_if_v2_pixel_format_rgb565_be(), 8u, 4u);

    {
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb0.data()).setBlitter(fb_blitter.handle());
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        const auto* dq  = static_cast<const PrivateAsyncQueueExt*>(h.queryExt(kPrivateDisplayAsyncQueueExtId));
        ASSERT_NE(dq, nullptr);
        EXPECT_EQ(dq->max_pending, 4u);
        async_blitter.submit_calls = 0;
        async_blitter.wait_calls   = 0;
        ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        EXPECT_EQ(async_blitter.submit_calls, 2);
        EXPECT_EQ(async_blitter.wait_calls, 0);
        disp.end();
        EXPECT_EQ(h.queryExt(kPrivateDisplayAsyncQueueExtId), nullptr);
    }

    // FallbackBlitter without sync_cb lacks DMA_VISIBLE -> EspLcdDisplay must NOT
    // expose PrivateAsyncQueueExt and serializes consecutive async writes.
    {
        lhal::v2::display::FallbackBlitter non_vis_fb(async_blitter.handle(), cpu.handle());
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb0.data()).setBlitter(non_vis_fb.handle());
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        EXPECT_EQ(h.queryExt(kPrivateDisplayAsyncQueueExtId), nullptr);
        async_blitter.submit_calls = 0;
        async_blitter.wait_calls   = 0;
        ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        ASSERT_EQ(h.writeRect(0u, 0u, src, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        EXPECT_EQ(async_blitter.submit_calls, 2);
        EXPECT_EQ(async_blitter.wait_calls, 1);
    }

    // Depth-1 async blitter must not expose the extension on EspLcdDisplay.
    {
        FakeAsyncDisplayBlitter d1_blitter;
        d1_blitter.async_depth = 1u;
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb0.data()).setBlitter(d1_blitter.handle());
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.handle().queryExt(kPrivateDisplayAsyncQueueExtId), nullptr);
    }

    // Synchronous blitter (even wrapped in FallbackBlitter) must not expose the extension.
    {
        lhal::v2::display::FallbackBlitter sync_fb(cpu.handle(), cpu.handle());
        EXPECT_EQ(sync_fb.handle().queryExt(kPrivateBlitterAsyncQueueExtId), nullptr);
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb0.data()).setBlitter(sync_fb.handle());
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.handle().queryExt(kPrivateDisplayAsyncQueueExtId), nullptr);
    }

    // Non-FB display with depth-4 blitter must not expose the extension.
    {
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setBlitter(fb_blitter.handle());
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.handle().queryExt(kPrivateDisplayAsyncQueueExtId), nullptr);
    }
}

namespace {
struct FakeTransformBlitter {
    lhal::v2::display::CpuBlitter cpu{};
    int submit_calls             = 0;
    uint32_t last_flags          = 0u;
    lhal_if_v2_status_t force_st = LHAL_IF_V2_OK;
    bool advertise_transform     = true;
    bool advertise_async         = true;
    bool advertise_dma_vis       = true;

    lhal_if::v2::BlitterHandle handle() noexcept
    {
        return lhal_if::v2::BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, 1u}};
    }
    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t, lhal_if_v2_blitter_info_t* out) noexcept
    {
        auto* self = static_cast<FakeTransformBlitter*>(ctx);
        uint32_t c = LHAL_IF_V2_BLITTER_CAP_FILL | LHAL_IF_V2_BLITTER_CAP_CONVERT;
        if (self->advertise_transform) c |= LHAL_IF_V2_BLITTER_CAP_TRANSFORM;
        if (self->advertise_async) c |= LHAL_IF_V2_BLITTER_CAP_ASYNC;
        if (self->advertise_dma_vis) c |= LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE;
        out->caps           = c;
        out->dst_addr_align = 1u;
        out->dst_size_align = 1u;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opBlit(void* ctx, uint64_t, const lhal_if_v2_image_view_t* dst,
                                      const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self       = static_cast<FakeTransformBlitter*>(ctx);
        self->last_flags = flags;
        if (self->force_st != LHAL_IF_V2_OK) {
            return self->force_st;
        }
        return self->cpu.handle().raw().ops->blit(self->cpu.handle().raw().ctx, self->cpu.handle().raw().token, dst,
                                                  src, flags);
    }
    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t, const lhal_if_v2_image_view_t* dst, uint32_t raw_color,
                                          uint32_t flags) noexcept
    {
        auto* self = static_cast<FakeTransformBlitter*>(ctx);
        if (self->force_st != LHAL_IF_V2_OK) {
            return self->force_st;
        }
        return self->cpu.handle().raw().ops->fill_rect(self->cpu.handle().raw().ctx, self->cpu.handle().raw().token,
                                                       dst, raw_color, flags);
    }
    static lhal_if_v2_status_t extSubmit(void* ctx, uint64_t, const lhal_if_v2_image_view_t* dst,
                                         const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<FakeTransformBlitter*>(ctx);
        ++self->submit_calls;
        self->last_flags = flags;
        if (self->force_st != LHAL_IF_V2_OK) {
            return self->force_st;
        }
        return self->cpu.handle().raw().ops->blit(self->cpu.handle().raw().ctx, self->cpu.handle().raw().token, dst,
                                                  src, flags);
    }
    static lhal_if_v2_status_t extWait(void*, uint64_t, uint32_t) noexcept
    {
        return LHAL_IF_V2_OK;
    }
    static const void* opQueryExt(void* ctx, uint64_t, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<FakeTransformBlitter*>(ctx);
        if (ext_id == LHAL_IF_V2_BLITTER_EXT_ASYNC && self->advertise_async) {
            return &kExt;
        }
        return nullptr;
    }
    static constexpr lhal_if_v2_blitter_ext_async_t kExt{&extSubmit, &extWait};
    static constexpr lhal_if_v2_blitter_ops_t kOps{&opGetInfo, &opBlit, &opFillRect, &opQueryExt};
};
}  // namespace

TEST(EspLcdDisplayTest, PanelTransformValidation)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    std::vector<uint16_t> fb(8u * 4u, 0u);
    FakeTransformBlitter blitter;
    const uint32_t kRot180 = LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;

    // Unknown transform bit -> INVALID_ARGUMENT.
    {
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data()).setBlitter(blitter.handle()).setPanelTransform(1u << 10);
        EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    }
    // Unsupported combinations containing SWAP_XY -> UNSUPPORTED.
    for (uint32_t t :
         {static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY),
          static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
          static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y)}) {
        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data()).setBlitter(blitter.handle()).setPanelTransform(t);
        EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_UNSUPPORTED);
    }
    // Non-zero mirror/rotate transforms require FB, blitter, and CAP_TRANSFORM.
    for (uint32_t t : {static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
                       static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y), kRot180}) {
        // Without FB -> UNSUPPORTED.
        {
            blitter.advertise_transform = true;
            EspLcdDisplay disp;
            EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
            cfg.setBlitter(blitter.handle()).setPanelTransform(t);
            EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_UNSUPPORTED);
        }
        // Without blitter -> UNSUPPORTED.
        {
            EspLcdDisplay disp;
            EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
            cfg.setDirectFb(fb.data()).setPanelTransform(t);
            EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_UNSUPPORTED);
        }
        // With blitter lacking CAP_TRANSFORM -> UNSUPPORTED.
        {
            blitter.advertise_transform = false;
            EspLcdDisplay disp;
            EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
            cfg.setDirectFb(fb.data()).setBlitter(blitter.handle()).setPanelTransform(t);
            EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_UNSUPPORTED);
        }
    }
}

TEST(EspLcdDisplayTest, PanelTransformRotate180CapsWriteFillReadAndNoUnrotatedFallback)
{
    using lhal_if::v2::DisplayHandle;
    using lhal_if::v2::ImageConstView;
    using lhal_if::v2::ImageView;

    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    std::vector<uint16_t> fb(8u * 4u, 0x0000u);
    FakeTransformBlitter blitter;

    EspLcdDisplay disp;
    EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
    cfg.setDirectFb(fb.data())
        .setBlitter(blitter.handle())
        .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
    cfg.allow_transform = false;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);

    DisplayHandle h = disp.handle();
    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.caps & LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT, 0u);
    EXPECT_EQ(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB), nullptr);

    // Sync writeRect of 2x2 rect at logical (1, 0) lands at physical (5, 2) rotated 180 deg.
    const std::array<uint16_t, 4> patch = {0x1111u, 0x2222u, 0x3333u, 0x4444u};
    ImageConstView src(patch.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
    ASSERT_EQ(h.writeRect(1u, 0u, src, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(blitter.last_flags, LHAL_IF_V2_BLITTER_FLAG_ROT_180);
    EXPECT_EQ(fb[3u * 8u + 6u], 0x1111u);
    EXPECT_EQ(fb[3u * 8u + 5u], 0x2222u);
    EXPECT_EQ(fb[2u * 8u + 6u], 0x3333u);
    EXPECT_EQ(fb[2u * 8u + 5u], 0x4444u);

    // Async writeRect of 2x2 rect at logical (5, 1) lands at physical (1, 1) rotated 180 deg.
    const std::array<uint16_t, 4> patch2 = {0xAAAAu, 0xBBBBu, 0xCCCCu, 0xDDDDu};
    ImageConstView src2(patch2.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
    ASSERT_EQ(h.writeRect(5u, 1u, src2, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(blitter.submit_calls, 1);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(fb[2u * 8u + 2u], 0xAAAAu);
    EXPECT_EQ(fb[2u * 8u + 1u], 0xBBBBu);
    EXPECT_EQ(fb[1u * 8u + 2u], 0xCCCCu);
    EXPECT_EQ(fb[1u * 8u + 1u], 0xDDDDu);

    // readRect round-trips logical coordinates.
    std::array<uint16_t, 4> read_buf{};
    ImageView dst_view(read_buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
    ASSERT_EQ(h.readRect(1u, 0u, dst_view), LHAL_IF_V2_OK);
    EXPECT_EQ(read_buf, patch);
    ASSERT_EQ(h.readRect(5u, 1u, dst_view), LHAL_IF_V2_OK);
    EXPECT_EQ(read_buf, patch2);

    // fillRect rotates physical target rectangle and reads back at logical coordinates.
    const lhal_if_v2_image_rect_t frect{0u, 2u, 3u, 2u};
    ASSERT_EQ(h.fillRect(frect, 0x55AAu, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(fb[0u * 8u + 5u], 0x55AAu);
    EXPECT_EQ(fb[1u * 8u + 7u], 0x55AAu);
    std::array<uint16_t, 6> fill_read{};
    ImageView fill_view(fill_read.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
    ASSERT_EQ(h.readRect(0u, 2u, fill_view), LHAL_IF_V2_OK);
    for (uint16_t px : fill_read) {
        EXPECT_EQ(px, 0x55AAu);
    }

    // Blitter UNSUPPORTED must NOT silently fall back to an unrotated FB write.
    const auto fb_before = fb;
    blitter.force_st     = LHAL_IF_V2_UNSUPPORTED;
    EXPECT_EQ(h.writeRect(0u, 0u, src, 0u), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(fb, fb_before);
}

TEST(EspLcdDisplayTest, PanelTransformMirrorYAndMirrorX)
{
    using lhal_if::v2::DisplayHandle;
    using lhal_if::v2::ImageConstView;
    using lhal_if::v2::ImageView;

    const std::array<uint16_t, 6> asym_patch = {0x1111u, 0x2222u, 0x3333u, 0x4444u, 0x5555u, 0x6666u};

    // MIRROR_Y
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        std::vector<uint16_t> fb(8u * 4u, 0x0000u);
        FakeTransformBlitter blitter;

        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data())
            .setBlitter(blitter.handle())
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
        ASSERT_EQ(cfg.allow_transform, true);
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);

        DisplayHandle h = disp.handle();
        lhal_if_v2_display_info_t info{};
        ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
        EXPECT_EQ(info.caps & LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB, 0u);
        EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT, 0u);
        EXPECT_EQ(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB), nullptr);

        // Runtime non-identity set_transform is locked even when allow_transform is true.
        const auto* tx = h.extTransform();
        ASSERT_NE(tx, nullptr);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
                  LHAL_IF_V2_UNSUPPORTED);

        // Sync writeRect of asymmetric 3x2 patch at logical (1, 0):
        // horizontal order stays intact (x = 1..3), vertical flips (row 0 -> y = 3, row 1 -> y = 2).
        ImageConstView src(asym_patch.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.writeRect(1u, 0u, src, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(blitter.last_flags, LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y);
        EXPECT_EQ(fb[3u * 8u + 1u], 0x1111u);
        EXPECT_EQ(fb[3u * 8u + 2u], 0x2222u);
        EXPECT_EQ(fb[3u * 8u + 3u], 0x3333u);
        EXPECT_EQ(fb[2u * 8u + 1u], 0x4444u);
        EXPECT_EQ(fb[2u * 8u + 2u], 0x5555u);
        EXPECT_EQ(fb[2u * 8u + 3u], 0x6666u);

        // Async writeRect of 2x2 patch at logical (5, 1) + flush() -> physical x = 5..6, y = 2 (row 0), y = 1 (row 1).
        const std::array<uint16_t, 4> patch2 = {0xAAAAu, 0xBBBBu, 0xCCCCu, 0xDDDDu};
        ImageConstView src2(patch2.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        ASSERT_EQ(h.writeRect(5u, 1u, src2, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        EXPECT_EQ(blitter.submit_calls, 1);
        ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
        EXPECT_EQ(fb[2u * 8u + 5u], 0xAAAAu);
        EXPECT_EQ(fb[2u * 8u + 6u], 0xBBBBu);
        EXPECT_EQ(fb[1u * 8u + 5u], 0xCCCCu);
        EXPECT_EQ(fb[1u * 8u + 6u], 0xDDDDu);

        // readRect round-trips both patches in logical coordinates.
        std::array<uint16_t, 6> read_asym{};
        ImageView asym_view(read_asym.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.readRect(1u, 0u, asym_view), LHAL_IF_V2_OK);
        EXPECT_EQ(read_asym, asym_patch);
        std::array<uint16_t, 4> read_p2{};
        ImageView p2_view(read_p2.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        ASSERT_EQ(h.readRect(5u, 1u, p2_view), LHAL_IF_V2_OK);
        EXPECT_EQ(read_p2, patch2);

        // fillRect({0, 2, 3, 2}, 0x55AAu) writes physical x = 0..2, y = 0..1 and leaves x = 5..7 untouched.
        const lhal_if_v2_image_rect_t frect{0u, 2u, 3u, 2u};
        ASSERT_EQ(h.fillRect(frect, 0x55AAu, 0u), LHAL_IF_V2_OK);
        for (uint16_t y = 0u; y <= 1u; ++y) {
            for (uint16_t x = 0u; x <= 2u; ++x) {
                EXPECT_EQ(fb[y * 8u + x], 0x55AAu);
            }
        }
        EXPECT_EQ(fb[1u * 8u + 5u], 0xCCCCu);
        EXPECT_EQ(fb[1u * 8u + 6u], 0xDDDDu);
        EXPECT_EQ(fb[0u * 8u + 5u], 0x0000u);
        std::array<uint16_t, 6> fill_read{};
        ImageView fill_view(fill_read.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.readRect(0u, 2u, fill_view), LHAL_IF_V2_OK);
        for (uint16_t px : fill_read) {
            EXPECT_EQ(px, 0x55AAu);
        }

        // Blitter UNSUPPORTED must NOT mutate fb.
        const auto fb_before = fb;
        blitter.force_st     = LHAL_IF_V2_UNSUPPORTED;
        EXPECT_EQ(h.writeRect(0u, 0u, src, 0u), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(fb, fb_before);
    }

    // MIRROR_X
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        std::vector<uint16_t> fb(8u * 4u, 0x0000u);
        FakeTransformBlitter blitter;

        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data())
            .setBlitter(blitter.handle())
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X);
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);

        DisplayHandle h = disp.handle();
        // Sync writeRect of asymmetric 3x2 patch at logical (1, 0):
        // vertical order stays intact (y = 0..1), horizontal flips (cols 6, 5, 4).
        ImageConstView src(asym_patch.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.writeRect(1u, 0u, src, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(blitter.last_flags, LHAL_IF_V2_BLITTER_FLAG_MIRROR_X);
        EXPECT_EQ(fb[0u * 8u + 6u], 0x1111u);
        EXPECT_EQ(fb[0u * 8u + 5u], 0x2222u);
        EXPECT_EQ(fb[0u * 8u + 4u], 0x3333u);
        EXPECT_EQ(fb[1u * 8u + 6u], 0x4444u);
        EXPECT_EQ(fb[1u * 8u + 5u], 0x5555u);
        EXPECT_EQ(fb[1u * 8u + 4u], 0x6666u);

        // readRect round-trips logical coordinates.
        std::array<uint16_t, 6> read_asym{};
        ImageView asym_view(read_asym.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.readRect(1u, 0u, asym_view), LHAL_IF_V2_OK);
        EXPECT_EQ(read_asym, asym_patch);

        // fillRect({0, 2, 3, 2}, 0x33CCu) lands at physical x = 5..7, y = 2..3.
        const lhal_if_v2_image_rect_t frect{0u, 2u, 3u, 2u};
        ASSERT_EQ(h.fillRect(frect, 0x33CCu, 0u), LHAL_IF_V2_OK);
        for (uint16_t y = 2u; y <= 3u; ++y) {
            for (uint16_t x = 5u; x <= 7u; ++x) {
                EXPECT_EQ(fb[y * 8u + x], 0x33CCu);
            }
        }
        EXPECT_EQ(fb[2u * 8u + 0u], 0x0000u);
        EXPECT_EQ(fb[0u * 8u + 6u], 0x1111u);
    }
}

TEST(EspLcdDisplayTest, PanelTransformReviewRegressions)
{
    using lhal_if::v2::DisplayHandle;
    using lhal_if::v2::ImageConstView;
    using lhal_if::v2::ImageView;

    struct PresentSpy {
        bool called = false;
        bool has_r  = false;
        lhal_if_v2_image_rect_t r{};
        static lhal_if_v2_status_t cb(void* ctx, const lhal_if_v2_image_rect_t* dirty, uint32_t) noexcept
        {
            auto* s   = static_cast<PresentSpy*>(ctx);
            s->called = true;
            s->has_r  = (dirty != nullptr);
            if (dirty != nullptr) {
                s->r = *dirty;
            }
            return LHAL_IF_V2_OK;
        }
    };

    const auto writeFromDummy = [](void*, const lhal_if_v2_image_rect_t*, const lhal_if_v2_display_pixel_reader_t*,
                                   size_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };

    // 1) Single-FB: flush(rect) maps hint to physical coords, OOB -> nullptr,
    //    EXT_SOURCE hidden, set_transform(0) does not touch SDK panel ops,
    //    fillRect CPU fallback, readRect UNSUPPORTED non-mutation, strided/neg-stride writes.
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width       = 8u;
        fake_panel.height      = 4u;
        fake_panel.mirror_x    = true;
        fake_panel.fail_mirror = true;
        std::vector<uint16_t> fb(8u * 4u, 0x0000u);
        FakeTransformBlitter blitter;
        PresentSpy spy;

        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data())
            .setBlitter(blitter.handle())
            .setUserCtx(&spy)
            .setPresentCb(&PresentSpy::cb)
            .setWriteFromCb(writeFromDummy)
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();

        // EXT_SOURCE hidden when panel_transform != NONE.
        EXPECT_EQ(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE), nullptr);

        // set_transform(0) returns OK without invoking esp_lcd_panel_mirror/swap_xy.
        const auto* tx = h.extTransform();
        ASSERT_NE(tx, nullptr);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_NONE), LHAL_IF_V2_OK);
        EXPECT_TRUE(fake_panel.mirror_x);
        uint32_t cur_tx = 0xFFu;
        ASSERT_EQ(tx->get_transform(h.raw.ctx, h.raw.token, &cur_tx), LHAL_IF_V2_OK);
        EXPECT_EQ(cur_tx, LHAL_IF_V2_DISPLAY_TRANSFORM_NONE);
        EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y),
                  LHAL_IF_V2_UNSUPPORTED);

        // flush(rect) maps logical {1, 0, 3, 2} -> physical {1, 2, 3, 2}.
        const lhal_if_v2_image_rect_t log_rect{1u, 0u, 3u, 2u};
        spy = {};
        ASSERT_EQ(h.flush(&log_rect), LHAL_IF_V2_OK);
        ASSERT_TRUE(spy.called);
        ASSERT_TRUE(spy.has_r);
        EXPECT_EQ(spy.r.x, 1u);
        EXPECT_EQ(spy.r.y, 2u);
        EXPECT_EQ(spy.r.w, 3u);
        EXPECT_EQ(spy.r.h, 2u);

        // Out-of-bounds hint falls back to nullptr (full frame).
        const lhal_if_v2_image_rect_t oob_rect{0u, 0u, 9u, 2u};
        spy = {};
        ASSERT_EQ(h.flush(&oob_rect), LHAL_IF_V2_OK);
        ASSERT_TRUE(spy.called);
        EXPECT_FALSE(spy.has_r);

        // fillRect CPU fallback when blitter fillRect returns UNSUPPORTED.
        blitter.force_st = LHAL_IF_V2_UNSUPPORTED;
        const lhal_if_v2_image_rect_t frect{0u, 2u, 3u, 2u};
        ASSERT_EQ(h.fillRect(frect, 0x55AAu, 0u), LHAL_IF_V2_OK);
        blitter.force_st = LHAL_IF_V2_OK;
        for (uint16_t y = 0u; y <= 1u; ++y) {
            for (uint16_t x = 0u; x <= 2u; ++x) {
                EXPECT_EQ(fb[y * 8u + x], 0x55AAu);
            }
        }
        std::array<uint16_t, 6> fill_read{};
        ImageView fill_view(fill_read.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.readRect(0u, 2u, fill_view), LHAL_IF_V2_OK);
        for (uint16_t px : fill_read) {
            EXPECT_EQ(px, 0x55AAu);
        }

        // readRect blitter UNSUPPORTED leaves caller buffer untouched.
        std::array<uint16_t, 4> sentinel = {0x1234u, 0x5678u, 0x9ABCu, 0xDEF0u};
        const auto sentinel_before       = sentinel;
        ImageView sentinel_view(sentinel.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        blitter.force_st = LHAL_IF_V2_UNSUPPORTED;
        EXPECT_EQ(h.readRect(0u, 0u, sentinel_view), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(sentinel, sentinel_before);
        blitter.force_st = LHAL_IF_V2_OK;

        // Strided sub-view writeRect at logical (1, 0).
        std::array<uint16_t, 5 * 3> wide{};
        wide[0u * 5u + 2u] = 0x1010u;
        wide[0u * 5u + 3u] = 0x2020u;
        wide[0u * 5u + 4u] = 0x3030u;
        wide[1u * 5u + 2u] = 0x4040u;
        wide[1u * 5u + 3u] = 0x5050u;
        wide[1u * 5u + 4u] = 0x6060u;
        ImageConstView wide_root(wide.data(), lhal_if_v2_pixel_format_rgb565_le(), 5u, 3u);
        ASSERT_EQ(h.writeRect(1u, 0u, wide_root.subView(2u, 0u, 3u, 2u), 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(fb[3u * 8u + 1u], 0x1010u);
        EXPECT_EQ(fb[3u * 8u + 3u], 0x3030u);
        EXPECT_EQ(fb[2u * 8u + 1u], 0x4040u);
        EXPECT_EQ(fb[2u * 8u + 3u], 0x6060u);
        std::array<uint16_t, 6> sub_read{};
        ImageView sub_view(sub_read.data(), lhal_if_v2_pixel_format_rgb565_le(), 3u, 2u);
        ASSERT_EQ(h.readRect(1u, 0u, sub_view), LHAL_IF_V2_OK);
        const std::array<uint16_t, 6> expected_sub = {0x1010u, 0x2020u, 0x3030u, 0x4040u, 0x5050u, 0x6060u};
        EXPECT_EQ(sub_read, expected_sub);

        // Negative-stride writeRect at logical (5, 0) (row 0 stored at higher address).
        std::array<uint16_t, 2 * 2> neg_buf = {0xCC01u, 0xDD02u, 0xAA01u, 0xBB02u};
        const lhal_if_v2_image_const_view_t neg_raw{
            neg_buf.data() + 2u, lhal_if_v2_pixel_format_rgb565_le(), -4, 2u, 2u, 0u, 0u};
        ASSERT_EQ(h.writeRect(5u, 0u, ImageConstView{neg_raw}, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(fb[3u * 8u + 5u], 0xAA01u);
        EXPECT_EQ(fb[3u * 8u + 6u], 0xBB02u);
        EXPECT_EQ(fb[2u * 8u + 5u], 0xCC01u);
        EXPECT_EQ(fb[2u * 8u + 6u], 0xDD02u);
        std::array<uint16_t, 4> neg_read{};
        ImageView neg_view(neg_read.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        ASSERT_EQ(h.readRect(5u, 0u, neg_view), LHAL_IF_V2_OK);
        const std::array<uint16_t, 4> expected_neg = {0xAA01u, 0xBB02u, 0xCC01u, 0xDD02u};
        EXPECT_EQ(neg_read, expected_neg);
    }

    // 2) 2-FB: flush(rect) maps hint to physical coords; OOB falls back to physical auto-dirty.
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        std::vector<uint16_t> fb0(8u * 4u, 0x0000u);
        std::vector<uint16_t> fb1(8u * 4u, 0x0000u);
        void* fbs[2] = {fb0.data(), fb1.data()};
        FakeTransformBlitter blitter;
        PresentSpy spy;

        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setFrameBuffers(fbs, 2u)
            .setBlitter(blitter.handle())
            .setUserCtx(&spy)
            .setPresentCb(&PresentSpy::cb)
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();

        // Trigger CPU fill fallback on logical {0, 2, 3, 2} -> physical {0, 0, 3, 2}.
        blitter.force_st = LHAL_IF_V2_UNSUPPORTED;
        const lhal_if_v2_image_rect_t frect{0u, 2u, 3u, 2u};
        ASSERT_EQ(h.fillRect(frect, 0x1122u, 0u), LHAL_IF_V2_OK);
        blitter.force_st = LHAL_IF_V2_OK;

        const lhal_if_v2_image_rect_t log_rect{1u, 0u, 3u, 2u};
        spy = {};
        ASSERT_EQ(h.flush(&log_rect), LHAL_IF_V2_OK);
        ASSERT_TRUE(spy.called);
        ASSERT_TRUE(spy.has_r);
        EXPECT_EQ(spy.r.x, 1u);
        EXPECT_EQ(spy.r.y, 2u);
        EXPECT_EQ(spy.r.w, 3u);
        EXPECT_EQ(spy.r.h, 2u);

        // Next frame: OOB explicit rect falls back to physical auto-dirty {0, 0, 3, 2}.
        blitter.force_st = LHAL_IF_V2_UNSUPPORTED;
        ASSERT_EQ(h.fillRect(frect, 0x3344u, 0u), LHAL_IF_V2_OK);
        blitter.force_st = LHAL_IF_V2_OK;
        const lhal_if_v2_image_rect_t oob_rect{0u, 0u, 9u, 2u};
        spy = {};
        ASSERT_EQ(h.flush(&oob_rect), LHAL_IF_V2_OK);
        ASSERT_TRUE(spy.called);
        ASSERT_TRUE(spy.has_r);
        EXPECT_EQ(spy.r.x, 0u);
        EXPECT_EQ(spy.r.y, 0u);
        EXPECT_EQ(spy.r.w, 3u);
        EXPECT_EQ(spy.r.h, 2u);
    }

    // 3) Single-FB non-DMA-visible blitter: writeRect -> readRect -> flush still calls draw_bitmap.
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 8u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(8u * 4u * 2u, 0u);
        std::vector<uint16_t> fb(8u * 4u, 0x0000u);
        FakeTransformBlitter blitter;
        blitter.advertise_dma_vis = false;

        EspLcdDisplay disp;
        EspLcdDisplayConfig cfg(&fake_panel, 8u, 4u, lhal_if_v2_pixel_format_rgb565_le());
        cfg.setDirectFb(fb.data())
            .setBlitter(blitter.handle())
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();

        const std::array<uint16_t, 4> patch = {0x1111u, 0x2222u, 0x3333u, 0x4444u};
        ImageConstView src(patch.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        ASSERT_EQ(h.writeRect(0u, 0u, src, 0u), LHAL_IF_V2_OK);
        std::array<uint16_t, 4> read_buf{};
        ImageView dst(read_buf.data(), lhal_if_v2_pixel_format_rgb565_le(), 2u, 2u);
        ASSERT_EQ(h.readRect(0u, 0u, dst), LHAL_IF_V2_OK);
        EXPECT_EQ(read_buf, patch);
        EXPECT_EQ(fake_panel.draw_calls, 0);
        ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.draw_calls, 1);
    }
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
