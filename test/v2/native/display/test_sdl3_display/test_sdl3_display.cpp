// SPDX-License-Identifier: MIT
// Native compile & contract tests for Sdl3Display using minimal local SDL3 stubs.
#include <gtest/gtest.h>
#include <lhal/v2/variants/frameworks/posix/hal/display/sdl3_display.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

struct SDL_Window {
    uint32_t id = 0u;
    std::string title;
    int w                 = 0;
    int h                 = 0;
    SDL_WindowFlags flags = 0u;
};

struct SDL_Renderer {
    SDL_Window* window       = nullptr;
    int clear_calls          = 0;
    int present_calls        = 0;
    int render_rotated_calls = 0;
    double last_angle        = 0.0;
    SDL_FlipMode last_flip   = SDL_FLIP_NONE;
};

struct SDL_Texture {
    SDL_Renderer* renderer = nullptr;
    int w                  = 0;
    int h                  = 0;
    int update_calls       = 0;
    uint8_t mod_r          = 255u;
    uint8_t mod_g          = 255u;
    uint8_t mod_b          = 255u;
    std::vector<uint8_t> pixels;
};

namespace {

struct FakeSdlState {
    int video_ref_count       = 0;
    uint32_t next_window_id   = 1u;
    bool fail_init            = false;
    bool fail_create_window   = false;
    bool fail_create_renderer = false;
    bool fail_create_texture  = false;
    bool fail_update_texture  = false;
    bool fail_render_present  = false;
    int active_windows        = 0;
    int active_renderers      = 0;
    int active_textures       = 0;
    SDL_Window* last_window   = nullptr;
    SDL_Renderer* last_rend   = nullptr;
    SDL_Texture* last_tex     = nullptr;
    std::deque<SDL_Event> events;

    void reset()
    {
        video_ref_count      = 0;
        next_window_id       = 1u;
        fail_init            = false;
        fail_create_window   = false;
        fail_create_renderer = false;
        fail_create_texture  = false;
        fail_update_texture  = false;
        fail_render_present  = false;
        active_windows       = 0;
        active_renderers     = 0;
        active_textures      = 0;
        last_window          = nullptr;
        last_rend            = nullptr;
        last_tex             = nullptr;
        events.clear();
    }
};

FakeSdlState g_sdl;

}  // namespace

extern "C" {

bool SDL_InitSubSystem(uint32_t flags)
{
    if (g_sdl.fail_init) {
        return false;
    }
    if ((flags & SDL_INIT_VIDEO) != 0u) {
        ++g_sdl.video_ref_count;
    }
    return true;
}

void SDL_QuitSubSystem(uint32_t flags)
{
    if ((flags & SDL_INIT_VIDEO) != 0u && g_sdl.video_ref_count > 0) {
        --g_sdl.video_ref_count;
    }
}

SDL_Window* SDL_CreateWindow(const char* title, int w, int h, SDL_WindowFlags flags)
{
    if (g_sdl.fail_create_window) {
        return nullptr;
    }
    auto* win  = new SDL_Window{};
    win->id    = g_sdl.next_window_id++;
    win->title = title ? title : "";
    win->w     = w;
    win->h     = h;
    win->flags = flags;
    ++g_sdl.active_windows;
    g_sdl.last_window = win;
    return win;
}

void SDL_DestroyWindow(SDL_Window* window)
{
    if (window == nullptr) {
        return;
    }
    if (g_sdl.last_window == window) {
        g_sdl.last_window = nullptr;
    }
    --g_sdl.active_windows;
    delete window;
}

uint32_t SDL_GetWindowID(SDL_Window* window)
{
    return window ? window->id : 0u;
}

bool SDL_GetWindowSize(SDL_Window* window, int* w, int* h)
{
    if (window == nullptr) {
        return false;
    }
    if (w != nullptr) {
        *w = window->w;
    }
    if (h != nullptr) {
        *h = window->h;
    }
    return true;
}

bool SDL_SetWindowSize(SDL_Window* window, int w, int h)
{
    if (window == nullptr) {
        return false;
    }
    window->w = w;
    window->h = h;
    return true;
}

SDL_Renderer* SDL_CreateRenderer(SDL_Window* window, const char*)
{
    if (g_sdl.fail_create_renderer) {
        return nullptr;
    }
    auto* r   = new SDL_Renderer{};
    r->window = window;
    ++g_sdl.active_renderers;
    g_sdl.last_rend = r;
    return r;
}

void SDL_DestroyRenderer(SDL_Renderer* renderer)
{
    if (renderer == nullptr) {
        return;
    }
    if (g_sdl.last_rend == renderer) {
        g_sdl.last_rend = nullptr;
    }
    --g_sdl.active_renderers;
    delete renderer;
}

SDL_Texture* SDL_CreateTexture(SDL_Renderer* renderer, uint32_t, int, int w, int h)
{
    if (g_sdl.fail_create_texture) {
        return nullptr;
    }
    auto* t     = new SDL_Texture{};
    t->renderer = renderer;
    t->w        = w;
    t->h        = h;
    ++g_sdl.active_textures;
    g_sdl.last_tex = t;
    return t;
}

void SDL_DestroyTexture(SDL_Texture* texture)
{
    if (texture == nullptr) {
        return;
    }
    if (g_sdl.last_tex == texture) {
        g_sdl.last_tex = nullptr;
    }
    --g_sdl.active_textures;
    delete texture;
}

bool SDL_SetTextureScaleMode(SDL_Texture*, int)
{
    return true;
}

bool SDL_UpdateTexture(SDL_Texture* texture, const void*, const void* pixels, int pitch)
{
    if (g_sdl.fail_update_texture || texture == nullptr || pixels == nullptr) {
        return false;
    }
    const size_t bytes = static_cast<size_t>(pitch) * static_cast<size_t>(texture->h);
    texture->pixels.resize(bytes);
    std::memcpy(texture->pixels.data(), pixels, bytes);
    ++texture->update_calls;
    return true;
}

bool SDL_SetTextureColorMod(SDL_Texture* texture, uint8_t r, uint8_t g, uint8_t b)
{
    if (texture == nullptr) {
        return false;
    }
    texture->mod_r = r;
    texture->mod_g = g;
    texture->mod_b = b;
    return true;
}

bool SDL_SetRenderDrawColor(SDL_Renderer*, uint8_t, uint8_t, uint8_t, uint8_t)
{
    return true;
}

bool SDL_RenderClear(SDL_Renderer* renderer)
{
    if (renderer == nullptr) {
        return false;
    }
    ++renderer->clear_calls;
    return true;
}

bool SDL_RenderTextureRotated(SDL_Renderer* renderer, SDL_Texture*, const void*, const void*, double angle, const void*,
                              SDL_FlipMode flip)
{
    if (renderer == nullptr) {
        return false;
    }
    renderer->last_angle = angle;
    renderer->last_flip  = flip;
    ++renderer->render_rotated_calls;
    return true;
}

bool SDL_RenderPresent(SDL_Renderer* renderer)
{
    if (g_sdl.fail_render_present || renderer == nullptr) {
        return false;
    }
    ++renderer->present_calls;
    return true;
}

bool SDL_PollEvent(SDL_Event* event)
{
    if (g_sdl.events.empty()) {
        return false;
    }
    if (event != nullptr) {
        *event = g_sdl.events.front();
    }
    g_sdl.events.pop_front();
    return true;
}

}  // extern "C"

namespace {

using lhal::v2::variants::frameworks::posix::display::Sdl3Display;
using lhal::v2::variants::frameworks::posix::display::Sdl3DisplayConfig;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;
using lhal_if::v2::TouchPanelHandle;

class Sdl3DisplayTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        g_sdl.reset();
    }

    void TearDown() override
    {
        EXPECT_EQ(g_sdl.active_windows, 0);
        EXPECT_EQ(g_sdl.active_renderers, 0);
        EXPECT_EQ(g_sdl.active_textures, 0);
        EXPECT_EQ(g_sdl.video_ref_count, 0);
    }
};

TEST_F(Sdl3DisplayTest, BeginValidationFailureRollbackAndLifecycle)
{
    Sdl3Display disp;
    EXPECT_FALSE(disp.handle().valid());
    EXPECT_FALSE(disp.touchPanelHandle().valid());

    // Zero dimensions rejected.
    Sdl3DisplayConfig bad_w{};
    bad_w.width  = 0u;
    bad_w.height = 8u;
    EXPECT_EQ(disp.begin(bad_w), LHAL_IF_V2_INVALID_ARGUMENT);

    // Unsupported pixel format rejected.
    lhal_if_v2_pixel_format_desc_t custom_fmt{};
    custom_fmt.format_id       = 0x7FFFu;
    custom_fmt.bits_per_pixel  = 16u;
    custom_fmt.bytes_per_pixel = 2u;
    Sdl3DisplayConfig bad_fmt{};
    bad_fmt.width         = 8u;
    bad_fmt.height        = 4u;
    bad_fmt.native_format = &custom_fmt;
    EXPECT_EQ(disp.begin(bad_fmt), LHAL_IF_V2_UNSUPPORTED);

    // SDL init failure leaves no leaked state.
    Sdl3DisplayConfig cfg{};
    cfg.width  = 8u;
    cfg.height = 4u;
    cfg.scale  = 2u;
    cfg.hidden = true;

    g_sdl.fail_init = true;
    EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_IO_ERROR);
    g_sdl.fail_init = false;
    EXPECT_EQ(g_sdl.video_ref_count, 0);

    // Window / renderer / texture creation failures roll back cleanly.
    g_sdl.fail_create_window = true;
    EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_OUT_OF_RESOURCE);
    g_sdl.fail_create_window = false;
    EXPECT_EQ(g_sdl.video_ref_count, 0);

    g_sdl.fail_create_renderer = true;
    EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_OUT_OF_RESOURCE);
    g_sdl.fail_create_renderer = false;
    EXPECT_EQ(g_sdl.active_windows, 0);
    EXPECT_EQ(g_sdl.video_ref_count, 0);

    g_sdl.fail_create_texture = true;
    EXPECT_EQ(disp.begin(cfg), LHAL_IF_V2_OUT_OF_RESOURCE);
    g_sdl.fail_create_texture = false;
    EXPECT_EQ(g_sdl.active_windows, 0);
    EXPECT_EQ(g_sdl.active_renderers, 0);
    EXPECT_EQ(g_sdl.video_ref_count, 0);

    // Normal begin with touch disabled.
    cfg.enable_touch = false;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    EXPECT_TRUE(h.valid());
    EXPECT_FALSE(disp.touchPanelHandle().valid());
    ASSERT_NE(g_sdl.last_window, nullptr);
    EXPECT_EQ(g_sdl.last_window->w, 16);
    EXPECT_EQ(g_sdl.last_window->h, 8);
    EXPECT_EQ(g_sdl.last_window->flags, SDL_WINDOW_HIDDEN);

    // Re-begin invalidates old display handle and enables touch.
    cfg.enable_touch = true;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_CLOSED);
    DisplayHandle h2    = disp.handle();
    TouchPanelHandle th = disp.touchPanelHandle();
    EXPECT_TRUE(h2.valid());
    EXPECT_TRUE(th.valid());

    disp.end();
    EXPECT_EQ(h2.flush(), LHAL_IF_V2_CLOSED);
    lhal_if_v2_touch_panel_info_t tinfo{};
    EXPECT_EQ(th.getInfo(tinfo), LHAL_IF_V2_CLOSED);
}

TEST_F(Sdl3DisplayTest, DrawingDirectFbPaletteAndNoPresentFlush)
{
    // RGB565_BE fill, write, read, and flush into RGBA8888 presentation buffer.
    {
        Sdl3Display disp;
        Sdl3DisplayConfig cfg{};
        cfg.width         = 4u;
        cfg.height        = 2u;
        cfg.scale         = 1u;
        cfg.native_format = lhal_if_v2_pixel_format_rgb565_be();
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();

        lhal_if_v2_display_info_t info{};
        ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
        EXPECT_EQ(info.width, 4u);
        EXPECT_EQ(info.height, 2u);
        EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_TRANSFORM, 0u);
        EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_POWER, 0u);

        // Fill with RGB565_BE red [0xF8, 0x00] -> raw_color = 0x00F8u.
        ASSERT_EQ(h.fillRect({0u, 0u, 4u, 2u}, 0x00F8u), LHAL_IF_V2_OK);

        // FLUSH_NO_PRESENT skips SDL presentation.
        ASSERT_EQ(h.flush(nullptr, 0u, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT), LHAL_IF_V2_OK);
        ASSERT_NE(g_sdl.last_rend, nullptr);
        EXPECT_EQ(g_sdl.last_rend->present_calls, 0);

        // Normal flush converts RGB565_BE -> RGBA8888 and presents.
        ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
        EXPECT_EQ(g_sdl.last_rend->present_calls, 1);
        ASSERT_EQ(disp.rgbaFrame().size(), 4u * 2u * 4u);
        EXPECT_EQ(disp.rgbaFrame()[0], 255u);
        EXPECT_EQ(disp.rgbaFrame()[1], 0u);
        EXPECT_EQ(disp.rgbaFrame()[2], 0u);
        EXPECT_EQ(disp.rgbaFrame()[3], 255u);

        // Write a single blue pixel [0x00, 0x1F] at (1, 0) and read it back.
        std::array<uint8_t, 2> blue = {0x00u, 0x1Fu};
        ImageConstView src(blue.data(), cfg.native_format, 1u, 1u);
        ASSERT_EQ(h.writeRect(1u, 0u, src), LHAL_IF_V2_OK);
        std::array<uint8_t, 2> readback{};
        ImageView dst(readback.data(), cfg.native_format, 1u, 1u);
        ASSERT_EQ(h.readRect(1u, 0u, dst), LHAL_IF_V2_OK);
        EXPECT_EQ(readback, blue);

        // Direct FB lock/unlock is supported.
        const auto* dfb = h.extDirectFb();
        ASSERT_NE(dfb, nullptr);
        lhal_if_v2_image_view_t view{};
        ASSERT_EQ(dfb->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(view.data, disp.rawFrame().data());
        ASSERT_EQ(dfb->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);
        EXPECT_EQ(h.extPalette(), nullptr);
    }

    // INDEX8 with EXT_PALETTE.
    {
        Sdl3Display disp;
        Sdl3DisplayConfig cfg{};
        cfg.width            = 2u;
        cfg.height           = 1u;
        cfg.native_format    = lhal_if_v2_pixel_format_index8();
        cfg.palette_capacity = 4u;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();

        const auto* pal = h.extPalette();
        ASSERT_NE(pal, nullptr);
        const std::array<uint8_t, 8> entries = {10u, 20u, 30u, 255u, 40u, 50u, 60u, 200u};
        const lhal_if_v2_palette_view_t pview{entries.data(), lhal_if_v2_pixel_format_rgba8888(), 2u, 0u};
        ASSERT_EQ(pal->set_palette(h.raw.ctx, h.raw.token, 0u, &pview), LHAL_IF_V2_OK);

        const std::array<uint8_t, 2> indices = {0u, 1u};
        ImageConstView src(indices.data(), cfg.native_format, 2u, 1u);
        ASSERT_EQ(h.writeRect(0u, 0u, src), LHAL_IF_V2_OK);
        ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);

        ASSERT_EQ(disp.rgbaFrame().size(), 8u);
        EXPECT_EQ(disp.rgbaFrame()[0], 10u);
        EXPECT_EQ(disp.rgbaFrame()[1], 20u);
        EXPECT_EQ(disp.rgbaFrame()[2], 30u);
        EXPECT_EQ(disp.rgbaFrame()[3], 255u);
        EXPECT_EQ(disp.rgbaFrame()[4], 40u);
        EXPECT_EQ(disp.rgbaFrame()[5], 50u);
        EXPECT_EQ(disp.rgbaFrame()[6], 60u);
        EXPECT_EQ(disp.rgbaFrame()[7], 200u);
    }
}

TEST_F(Sdl3DisplayTest, ExtPowerAndGetBrightnessContract)
{
    Sdl3Display disp;
    Sdl3DisplayConfig cfg{};
    cfg.width  = 4u;
    cfg.height = 4u;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    const auto* pwr = h.extPower();
    ASSERT_NE(pwr, nullptr);
    ASSERT_NE(pwr->get_brightness, nullptr);

    // Initial brightness is 65535u and full color mod (255).
    uint16_t level = 0u;
    ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
    EXPECT_EQ(level, 65535u);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    ASSERT_NE(g_sdl.last_tex, nullptr);
    EXPECT_EQ(g_sdl.last_tex->mod_r, 255u);
    EXPECT_EQ(g_sdl.last_tex->mod_g, 255u);
    EXPECT_EQ(g_sdl.last_tex->mod_b, 255u);

    // Null output pointer rejected.
    EXPECT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);

    // Updating brightness reflects in get_brightness() and SDL color mod.
    ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 0x8000u), LHAL_IF_V2_OK);
    ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
    EXPECT_EQ(level, 0x8000u);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_tex->mod_r, 128u);

    // Power off / sleep blank SDL output while preserving stored brightness.
    ASSERT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_tex->mod_r, 0u);
    ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
    EXPECT_EQ(level, 0x8000u);

    ASSERT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    ASSERT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_tex->mod_r, 0u);

    ASSERT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_tex->mod_r, 128u);

    // Expired handle returns CLOSED.
    disp.end();
    EXPECT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_CLOSED);
}

TEST_F(Sdl3DisplayTest, ExtTransformResizeFlipAndBusyGuard)
{
    Sdl3Display disp;
    Sdl3DisplayConfig cfg{};
    cfg.width  = 8u;
    cfg.height = 4u;
    cfg.scale  = 2u;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    const auto* tx  = h.extTransform();
    const auto* dfb = h.extDirectFb();
    ASSERT_NE(tx, nullptr);
    ASSERT_NE(dfb, nullptr);

    // Invalid transform bits and null out_transform_flags rejected.
    EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, 0x80u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(tx->get_transform(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);

    // Locked FB blocks transform change with BUSY.
    lhal_if_v2_image_view_t view{};
    ASSERT_EQ(dfb->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY), LHAL_IF_V2_BUSY);
    ASSERT_EQ(dfb->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);

    // SWAP_XY swaps logical dimensions and resizes texture/window on flush.
    ASSERT_EQ(tx->set_transform(h.raw.ctx, h.raw.token,
                                LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_OK);
    uint32_t got_tx = 0u;
    ASSERT_EQ(tx->get_transform(h.raw.ctx, h.raw.token, &got_tx), LHAL_IF_V2_OK);
    EXPECT_EQ(got_tx,
              static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X));

    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.width, 4u);
    EXPECT_EQ(info.height, 8u);

    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    ASSERT_NE(g_sdl.last_tex, nullptr);
    ASSERT_NE(g_sdl.last_window, nullptr);
    ASSERT_NE(g_sdl.last_rend, nullptr);
    EXPECT_EQ(g_sdl.last_tex->w, 4);
    EXPECT_EQ(g_sdl.last_tex->h, 8);
    EXPECT_EQ(g_sdl.last_window->w, 8);
    EXPECT_EQ(g_sdl.last_window->h, 16);
    EXPECT_EQ(g_sdl.last_rend->last_angle, 0.0);
    EXPECT_EQ(g_sdl.last_rend->last_flip, SDL_FLIP_HORIZONTAL);

    // SWAP_XY clears active touch and remaps window coordinates back to natural panel coordinates.
    {
        TouchPanelHandle th = disp.touchPanelHandle();
        ASSERT_TRUE(th.valid());
        SDL_Event down{};
        down.type            = SDL_EVENT_MOUSE_BUTTON_DOWN;
        down.button.windowID = disp.windowId();
        down.button.button   = SDL_BUTTON_LEFT;
        down.button.x        = 4.0f;  // logical 4x8 window (8x16 px) -> logical (2, 1) -> natural (1, 2)
        down.button.y        = 2.0f;
        disp.handleEvent(down);
        lhal_if_v2_touch_point_t pt{};
        lhal_if_v2_touch_frame_t frame{};
        ASSERT_EQ(th.read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(frame.count, 1u);
        EXPECT_EQ(pt.x, 1);
        EXPECT_EQ(pt.y, 2);

        // Changing SWAP_XY back to off clears the active touch state.
        ASSERT_EQ(tx->set_transform(h.raw.ctx, h.raw.token,
                                    LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y),
                  LHAL_IF_V2_OK);
        ASSERT_EQ(th.read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(frame.count, 0u);
    }
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_rend->last_angle, 180.0);
    EXPECT_EQ(g_sdl.last_rend->last_flip, SDL_FLIP_NONE);

    // MIRROR_Y alone uses FLIP_VERTICAL.
    ASSERT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.last_rend->last_angle, 0.0);
    EXPECT_EQ(g_sdl.last_rend->last_flip, SDL_FLIP_VERTICAL);
}

TEST_F(Sdl3DisplayTest, MultiWindowEventDispatchAndTouchPanelContract)
{
    Sdl3Display d1;
    Sdl3Display d2;
    Sdl3DisplayConfig cfg1{};
    cfg1.width  = 10u;
    cfg1.height = 6u;
    cfg1.scale  = 2u;
    Sdl3DisplayConfig cfg2{};
    cfg2.width  = 8u;
    cfg2.height = 8u;
    cfg2.scale  = 1u;

    ASSERT_EQ(d1.begin(cfg1), LHAL_IF_V2_OK);
    ASSERT_EQ(d2.begin(cfg2), LHAL_IF_V2_OK);
    ASSERT_NE(d1.windowId(), 0u);
    ASSERT_NE(d2.windowId(), 0u);
    ASSERT_NE(d1.windowId(), d2.windowId());

    TouchPanelHandle t1 = d1.touchPanelHandle();
    TouchPanelHandle t2 = d2.touchPanelHandle();
    ASSERT_TRUE(t1.valid());
    ASSERT_TRUE(t2.valid());

    // TouchPanelInfo and read error guards.
    lhal_if_v2_touch_panel_info_t info1{};
    ASSERT_EQ(t1.getInfo(info1), LHAL_IF_V2_OK);
    EXPECT_EQ(info1.max_x, 9);
    EXPECT_EQ(info1.max_y, 5);
    EXPECT_EQ(info1.max_points, 1u);
    EXPECT_NE(info1.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_HOVER, 0u);
    EXPECT_NE(info1.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT, 0u);

    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};
    EXPECT_EQ(t1.raw().ops->read(t1.raw().ctx, t1.raw().token, &pt, 1u, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(t1.raw().ops->read(t1.raw().ctx, t1.raw().token, nullptr, 1u, &frame), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(t1.raw().ops->read(t1.raw().ctx, t1.raw().token, &pt, 0u, &frame), LHAL_IF_V2_BUFFER_OVERFLOW);

    // Push mouse down on d1 (window pixel (6, 4) with scale=2 -> panel (3, 2))
    // and hover motion on d2 ((5, 7) with scale=1 -> panel (5, 7)).
    SDL_Event ev1{};
    ev1.type            = SDL_EVENT_MOUSE_BUTTON_DOWN;
    ev1.button.windowID = d1.windowId();
    ev1.button.button   = SDL_BUTTON_LEFT;
    ev1.button.x        = 6.5f;
    ev1.button.y        = 4.2f;
    g_sdl.events.push_back(ev1);

    SDL_Event ev2{};
    ev2.type            = SDL_EVENT_MOUSE_MOTION;
    ev2.motion.windowID = d2.windowId();
    ev2.motion.x        = 5.0f;
    ev2.motion.y        = 7.0f;
    g_sdl.events.push_back(ev2);

    // Pumping from d1 dispatches to both d1 and d2.
    EXPECT_TRUE(d1.pollEvents());
    EXPECT_FALSE(d1.quitRequested());
    EXPECT_FALSE(d2.quitRequested());

    ASSERT_EQ(t1.read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);
    EXPECT_EQ(pt.x, 3);
    EXPECT_EQ(pt.y, 2);
    EXPECT_EQ(pt.size, 1u);
    EXPECT_EQ(pt.flags, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE);

    ASSERT_EQ(t2.read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);
    EXPECT_EQ(pt.x, 5);
    EXPECT_EQ(pt.y, 7);
    EXPECT_EQ(pt.size, 0u);
    EXPECT_EQ(pt.flags, LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER);

    // Focus loss while pressed clears d1 touch state; mouse leave clears d2 hover.
    SDL_Event ev_focus{};
    ev_focus.type            = SDL_EVENT_WINDOW_FOCUS_LOST;
    ev_focus.window.windowID = d1.windowId();
    g_sdl.events.push_back(ev_focus);

    SDL_Event ev_leave{};
    ev_leave.type            = SDL_EVENT_WINDOW_MOUSE_LEAVE;
    ev_leave.window.windowID = d2.windowId();
    g_sdl.events.push_back(ev_leave);

    EXPECT_TRUE(d2.pollEvents());
    ASSERT_EQ(t1.read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    ASSERT_EQ(t2.read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);

    // Close requested on d1 only marks d1, leaving d2 alive.
    SDL_Event ev_close{};
    ev_close.type            = SDL_EVENT_WINDOW_CLOSE_REQUESTED;
    ev_close.window.windowID = d1.windowId();
    g_sdl.events.push_back(ev_close);

    EXPECT_FALSE(d1.pollEvents());
    EXPECT_TRUE(d1.quitRequested());
    EXPECT_FALSE(d2.quitRequested());

    // Closing d1 unregisters it safely; d2 continues receiving events and quit.
    d1.end();
    SDL_Event ev_d2_down{};
    ev_d2_down.type            = SDL_EVENT_MOUSE_BUTTON_DOWN;
    ev_d2_down.button.windowID = d2.windowId();
    ev_d2_down.button.button   = SDL_BUTTON_LEFT;
    ev_d2_down.button.x        = 2.0f;
    ev_d2_down.button.y        = 3.0f;
    g_sdl.events.push_back(ev_d2_down);
    EXPECT_TRUE(d2.pollEvents());
    ASSERT_EQ(t2.read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);
    EXPECT_EQ(pt.x, 2);
    EXPECT_EQ(pt.y, 3);

    SDL_Event ev_quit{};
    ev_quit.type = SDL_EVENT_QUIT;
    g_sdl.events.push_back(ev_quit);
    EXPECT_FALSE(d2.pollEvents());
    EXPECT_TRUE(d2.quitRequested());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
