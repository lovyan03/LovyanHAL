// SPDX-License-Identifier: MIT
// WebAssembly (Emscripten) host adapter for the LovyanHAL v2 Web example.
#include "demo.hpp"

#include <LovyanHAL_v2.hpp>
#include <lhal/v2/hal/display/framebuffer.hpp>
#include <lhal/v2/hal/input/touch.hpp>
#include <cstdint>
#include <emscripten.h>

#ifndef SCREEN_W
#define SCREEN_W 320
#endif
#ifndef SCREEN_H
#define SCREEN_H 240
#endif

static_assert(SCREEN_W > 0 && SCREEN_W <= 4096, "SCREEN_W out of range");
static_assert(SCREEN_H > 0 && SCREEN_H <= 4096, "SCREEN_H out of range");

namespace {

// Single-point TouchDevice fed by JS pointer events. Latches a press+release
// occurring between two frames so the pressed state is observed at least once.
class WebTouchDevice final : public lhal::v2::input::TouchDevice<WebTouchDevice, 1u> {
public:
    lhal_if_v2_status_t begin(uint16_t width, uint16_t height) noexcept
    {
        lhal_if_v2_touch_panel_info_t info{};
        info.max_x        = static_cast<int32_t>(width - 1u);
        info.max_y        = static_cast<int32_t>(height - 1u);
        info.max_points   = 1u;
        info.max_size     = 1u;
        info.max_pressure = 1u;
        _down = _latched_press = false;
        _dirty                 = true;
        return TouchDevice::begin(info);
    }

    void onDown(int32_t x, int32_t y) noexcept
    {
        _down = _latched_press = _dirty = true;
        _x = _latched_x = x;
        _y = _latched_y = y;
    }

    void onMove(int32_t x, int32_t y) noexcept
    {
        _x = x;
        _y = y;
        if (_down) {
            _latched_x = x;
            _latched_y = y;
            _dirty     = true;
        }
    }

    void onUp() noexcept
    {
        _down  = false;
        _dirty = true;
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        (void)capacity;
        if (!_dirty) return LHAL_IF_V2_WOULD_BLOCK;
        if (_latched_press) {
            points[0]      = {_latched_x, _latched_y, 0u, 1u, 1u, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE};
            count          = 1u;
            _latched_press = false;
            _dirty         = !_down;
            return LHAL_IF_V2_OK;
        }
        if (_down) {
            points[0] = {_x, _y, 0u, 1u, 1u, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE};
            count     = 1u;
            _dirty    = false;
            return LHAL_IF_V2_OK;
        }
        count  = 0u;
        _dirty = false;
        return LHAL_IF_V2_OK;
    }

private:
    bool _down = false, _latched_press = false, _dirty = true;
    int32_t _x = 0, _y = 0, _latched_x = 0, _latched_y = 0;
};

uint16_t g_fb[static_cast<size_t>(SCREEN_W) * static_cast<size_t>(SCREEN_H)];
lhal::v2::display::FramebufferDisplay g_display;
WebTouchDevice g_touch;
uint32_t g_frame = 0u;

}  // namespace

extern "C" {
EMSCRIPTEN_KEEPALIVE int app_init()
{
    if (!lhal::v2::getDefaultHal().begin().has_value()) return -1;
    if (g_display.begin(g_fb, SCREEN_W, SCREEN_H, lhal_if_v2_pixel_format_rgb565_be()) != LHAL_IF_V2_OK) return -2;
    if (g_touch.begin(SCREEN_W, SCREEN_H) != LHAL_IF_V2_OK) return -3;
    g_frame = 0u;
    return 0;
}
EMSCRIPTEN_KEEPALIVE int app_frame()
{
    const auto rc = web_demo::renderFrame(g_display.handle(), g_touch.handle(), g_frame);
    if (rc == LHAL_IF_V2_OK) ++g_frame;
    return static_cast<int>(rc);
}
EMSCRIPTEN_KEEPALIVE uint16_t* app_fb()
{
    return g_fb;
}
EMSCRIPTEN_KEEPALIVE int app_width()
{
    return SCREEN_W;
}
EMSCRIPTEN_KEEPALIVE int app_height()
{
    return SCREEN_H;
}
EMSCRIPTEN_KEEPALIVE void app_pointer_down(int x, int y)
{
    g_touch.onDown(x, y);
}
EMSCRIPTEN_KEEPALIVE void app_pointer_move(int x, int y)
{
    g_touch.onMove(x, y);
}
EMSCRIPTEN_KEEPALIVE void app_pointer_up()
{
    g_touch.onUp();
}
}  // extern "C"
