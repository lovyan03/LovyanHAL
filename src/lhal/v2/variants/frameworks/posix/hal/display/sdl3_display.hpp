// SPDX-License-Identifier: MIT
//
// PC verification SDL3 concrete provider implementing the fixed
// lhal_if/v2/image/display.h C-ABI contract.
//
// Composes FramebufferDisplay internally in the target device's exact native
// pixel format (e.g. RGB565_BE, MONO1_MSB, INDEX8, RGBA8888) so host testing
// reproduces real-hardware byte order, stride, read_rect, EXT_DIRECT_FB, and
// EXT_PALETTE identically, then converts to RGBA8888 on flush() for SDL3
// presentation.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_DISPLAY_SDL3_DISPLAY_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_DISPLAY_SDL3_DISPLAY_HPP_

#include "../../../../../hal/display/framebuffer.hpp"
#include "../../../../../../../lhal_if/v2/input/touch.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace lhal::v2::variants::frameworks::posix::display {

/// Configuration for creating a PC SDL3 verification display.
struct Sdl3DisplayConfig {
    const char* title                       = "LHAL Display";
    uint16_t width                          = 320u;
    uint16_t height                         = 240u;
    uint8_t scale                           = 2u;  ///< Window pixel scale factor (>= 1)
    lhal_if_v2_pixel_format_t native_format = nullptr;
    uint16_t palette_capacity               = 0u;  ///< > 0 enables EXT_PALETTE (RGBA8888 entries)
    bool hidden                             = false;
    bool enable_touch                       = true;
};

/// PC SDL3 display provider implementing `lhal_if_v2_display_handle_t`.
class Sdl3Display {
public:
    Sdl3Display() noexcept = default;
    ~Sdl3Display() noexcept
    {
        end();
    }

    Sdl3Display(const Sdl3Display&)            = delete;
    Sdl3Display& operator=(const Sdl3Display&) = delete;

    [[nodiscard]] lhal_if_v2_status_t begin(const Sdl3DisplayConfig& cfg)
    {
        end();
        if (cfg.width == 0u || cfg.height == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        lhal_if_v2_pixel_format_t fmt =
            (cfg.native_format != nullptr) ? cfg.native_format : lhal_if_v2_pixel_format_rgb565_be();
        if (!isSupportedFormat(fmt)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(fmt, cfg.width);
        if (row_bytes == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        _cfg         = cfg;
        _cfg.scale   = (cfg.scale == 0u) ? 1u : cfg.scale;
        _format      = fmt;
        _transform   = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
        _power_on    = true;
        _sleeping    = false;
        _brightness  = 65535u;
        _quit_req    = false;
        _window_id   = 0u;
        _touch_token = 0u;
        _touch_seq   = 0u;
        _touch_count = 0u;
        _touch_point = {};
        _mouse_down  = false;

        _fb_mem.assign(static_cast<size_t>(row_bytes) * cfg.height, 0u);
        const lhal_if_v2_status_t fb_st = _fb.begin(_fb_mem.data(), cfg.width, cfg.height, _format);
        if (fb_st != LHAL_IF_V2_OK) {
            return fb_st;
        }
        if (cfg.palette_capacity > 0u) {
            _palette_mem.assign(static_cast<size_t>(cfg.palette_capacity) * 4u, 0u);
            const lhal_if_v2_status_t pal_st =
                _fb.attachPalette(_palette_mem.data(), lhal_if_v2_pixel_format_rgba8888(), cfg.palette_capacity);
            if (pal_st != LHAL_IF_V2_OK) {
                _fb.end();
                return pal_st;
            }
        }
        _rgba_mem.assign(static_cast<size_t>(cfg.width) * cfg.height * 4u, 0u);

        if (!SDL_InitSubSystem(SDL_INIT_VIDEO)) {
            _fb.end();
            return LHAL_IF_V2_IO_ERROR;
        }
        _sdl_video_inited = true;

        const SDL_WindowFlags wflags =
            cfg.hidden ? static_cast<SDL_WindowFlags>(SDL_WINDOW_HIDDEN) : SDL_WindowFlags{0};
        _window = SDL_CreateWindow(cfg.title ? cfg.title : "LHAL Display", static_cast<int>(cfg.width) * _cfg.scale,
                                   static_cast<int>(cfg.height) * _cfg.scale, wflags);
        if (_window == nullptr) {
            end();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }
        _window_id = SDL_GetWindowID(_window);
        _renderer  = SDL_CreateRenderer(_window, nullptr);
        if (_renderer == nullptr) {
            end();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }
        _texture =
            SDL_CreateTexture(_renderer, SDL_PIXELFORMAT_RGBA32, SDL_TEXTUREACCESS_STREAMING, cfg.width, cfg.height);
        if (_texture == nullptr) {
            end();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }
        SDL_SetTextureScaleMode(_texture, SDL_SCALEMODE_NEAREST);
        _tex_w = cfg.width;
        _tex_h = cfg.height;

        _token       = nextToken();
        _touch_token = _cfg.enable_touch ? nextToken() : 0u;
        registerInstance();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        unregisterInstance();
        _token       = 0u;
        _touch_token = 0u;
        _window_id   = 0u;
        _touch_seq   = 0u;
        _touch_count = 0u;
        _touch_point = {};
        _mouse_down  = false;
        _fb.end();
        if (_texture != nullptr) {
            SDL_DestroyTexture(_texture);
            _texture = nullptr;
        }
        if (_renderer != nullptr) {
            SDL_DestroyRenderer(_renderer);
            _renderer = nullptr;
        }
        if (_window != nullptr) {
            SDL_DestroyWindow(_window);
            _window = nullptr;
        }
        if (_sdl_video_inited) {
            SDL_QuitSubSystem(SDL_INIT_VIDEO);
            _sdl_video_inited = false;
        }
        _fb_mem.clear();
        _rgba_mem.clear();
        _palette_mem.clear();
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) {
            return lhal_if::v2::DisplayHandle{};
        }
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

    /// Borrowed touch panel handle fed by mouse events processed in pollEvents() / handleEvent().
    lhal_if::v2::TouchPanelHandle touchPanelHandle() noexcept
    {
        if (_touch_token == 0u) {
            return lhal_if::v2::TouchPanelHandle{};
        }
        return lhal_if::v2::TouchPanelHandle{lhal_if_v2_touch_panel_handle_t{this, &kTouchOps, _touch_token}};
    }

    uint32_t windowId() const noexcept
    {
        return _window_id;
    }

    bool quitRequested() const noexcept
    {
        return _quit_req;
    }

    /// Feed a single SDL event into display quit / pointer state.
    void handleEvent(const SDL_Event& ev) noexcept
    {
        switch (ev.type) {
            case SDL_EVENT_QUIT:
                _quit_req = true;
                break;
            case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
                if (ev.window.windowID == _window_id) {
                    _quit_req = true;
                }
                break;
            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (_cfg.enable_touch && ev.button.windowID == _window_id && ev.button.button == SDL_BUTTON_LEFT) {
                    _mouse_down = true;
                    int32_t px = 0, py = 0;
                    mapWindowPoint(ev.button.x, ev.button.y, px, py);
                    publishTouchPoint(px, py, 1u, 1u, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE);
                }
                break;
            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (_cfg.enable_touch && ev.button.windowID == _window_id && ev.button.button == SDL_BUTTON_LEFT) {
                    _mouse_down = false;
                    int32_t px = 0, py = 0;
                    mapWindowPoint(ev.button.x, ev.button.y, px, py);
                    publishTouchPoint(px, py, 0u, 0u, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE);
                }
                break;
            case SDL_EVENT_MOUSE_MOTION:
                if (_cfg.enable_touch && ev.motion.windowID == _window_id) {
                    int32_t px = 0, py = 0;
                    mapWindowPoint(ev.motion.x, ev.motion.y, px, py);
                    if (_mouse_down) {
                        publishTouchPoint(px, py, 1u, 1u, LHAL_IF_V2_TOUCH_POINT_FLAG_NONE);
                    } else {
                        publishTouchPoint(px, py, 0u, 0u, LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER);
                    }
                }
                break;
            case SDL_EVENT_WINDOW_MOUSE_LEAVE:
                if (_cfg.enable_touch && ev.window.windowID == _window_id && !_mouse_down) {
                    publishTouchEmpty();
                }
                break;
            case SDL_EVENT_WINDOW_FOCUS_LOST:
                if (_cfg.enable_touch && ev.window.windowID == _window_id && _mouse_down) {
                    _mouse_down = false;
                    publishTouchEmpty();
                }
                break;
            default:
                break;
        }
    }

    /// Dispatch one SDL event to all live Sdl3Display instances.
    /// Main-thread only; do not call begin(), end(), destroy any Sdl3Display,
    /// or reenter dispatchEvent()/pollEvents() during dispatch (end/destroy after pollEvents()).
    static void dispatchEvent(const SDL_Event& ev) noexcept
    {
        for (Sdl3Display* d = liveHead(); d != nullptr; d = d->_live_next) {
            d->handleEvent(ev);
        }
    }

    /// Pump SDL events and dispatch to all live Sdl3Display instances.
    /// Returns false once this window has received a quit or close request.
    bool pollEvents() noexcept
    {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            dispatchEvent(ev);
        }
        return !_quit_req;
    }

    /// Access the latest RGBA8888 presented frame (useful for automated golden checks).
    const std::vector<uint8_t>& rgbaFrame() const noexcept
    {
        return _rgba_mem;
    }

    /// Access the raw native-format framebuffer memory.
    const std::vector<uint8_t>& rawFrame() const noexcept
    {
        return _fb_mem;
    }

private:
    static Sdl3Display*& liveHead() noexcept
    {
        static Sdl3Display* head = nullptr;
        return head;
    }

    void registerInstance() noexcept
    {
        if (_registered) {
            return;
        }
        Sdl3Display*& head = liveHead();
        _live_prev         = nullptr;
        _live_next         = head;
        if (head != nullptr) {
            head->_live_prev = this;
        }
        head        = this;
        _registered = true;
    }

    void unregisterInstance() noexcept
    {
        if (!_registered) {
            return;
        }
        if (_live_prev != nullptr) {
            _live_prev->_live_next = _live_next;
        } else {
            liveHead() = _live_next;
        }
        if (_live_next != nullptr) {
            _live_next->_live_prev = _live_prev;
        }
        _live_prev  = nullptr;
        _live_next  = nullptr;
        _registered = false;
    }

    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _texture != nullptr;
    }

    bool checkTouchToken(uint64_t token) const noexcept
    {
        return _touch_token != 0u && token == _touch_token && _texture != nullptr;
    }

    void advanceTouchSeq() noexcept
    {
        _touch_seq = (_touch_seq == UINT32_MAX) ? 1u : (_touch_seq + 1u);
    }

    void publishTouchPoint(int32_t x, int32_t y, uint16_t size, uint16_t pressure, uint16_t flags) noexcept
    {
        _touch_point = lhal_if_v2_touch_point_t{x, y, 0u, size, pressure, flags};
        _touch_count = 1u;
        advanceTouchSeq();
    }

    void publishTouchEmpty() noexcept
    {
        _touch_count = 0u;
        advanceTouchSeq();
    }

    // Reports natural panel coordinates [0, _cfg.width - 1] x [0, _cfg.height - 1],
    // matching the touch specification and hardware boards. Callers apply
    // lhal_if_v2_touch_rotate() for display rotation.
    void mapWindowPoint(float wx, float wy, int32_t& out_x, int32_t& out_y) const noexcept
    {
        const int lw = static_cast<int>(logicalWidth());
        const int lh = static_cast<int>(logicalHeight());
        int win_w = 0, win_h = 0;
        if (_window != nullptr) {
            SDL_GetWindowSize(_window, &win_w, &win_h);
        }
        if (win_w <= 0 || win_h <= 0) {
            win_w = lw * static_cast<int>(_cfg.scale);
            win_h = lh * static_cast<int>(_cfg.scale);
        }
        int px = static_cast<int>(std::floor(static_cast<double>(wx) * lw / win_w));
        int py = static_cast<int>(std::floor(static_cast<double>(wy) * lh / win_h));
        px     = std::clamp(px, 0, lw - 1);
        py     = std::clamp(py, 0, lh - 1);
        if ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) {
            std::swap(px, py);
        }
        out_x = px;
        out_y = py;
    }

    static bool isSupportedFormat(lhal_if_v2_pixel_format_t fmt) noexcept
    {
        if (fmt == nullptr) {
            return false;
        }
        switch (fmt->format_id) {
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE:
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
            case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
            case LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888:
            case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
            case LHAL_IF_V2_PIXEL_FMT_ID_GRAY8:
            case LHAL_IF_V2_PIXEL_FMT_ID_MONO1_MSB:
            case LHAL_IF_V2_PIXEL_FMT_ID_MONO1_LSB:
            case LHAL_IF_V2_PIXEL_FMT_ID_INDEX8:
                return true;
            default:
                return false;
        }
    }

    static uint64_t nextToken() noexcept
    {
        static std::atomic<uint32_t> counter{1u};
        uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
        if (v == 0u) {
            v = counter.fetch_add(1u, std::memory_order_relaxed);
        }
        return static_cast<uint64_t>(v);
    }

    static uint8_t expand5To8(uint8_t v) noexcept
    {
        return static_cast<uint8_t>((v << 3) | (v >> 2));
    }
    static uint8_t expand6To8(uint8_t v) noexcept
    {
        return static_cast<uint8_t>((v << 2) | (v >> 4));
    }

    uint16_t logicalWidth() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.height : _cfg.width;
    }

    uint16_t logicalHeight() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.width : _cfg.height;
    }

    void rebindLogicalFb() noexcept
    {
        const uint16_t lw        = logicalWidth();
        const uint16_t lh        = logicalHeight();
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(_format, lw);
        _fb_mem.assign(static_cast<size_t>(row_bytes) * lh, 0u);
        (void)_fb.begin(_fb_mem.data(), lw, lh, _format);
        if (!_palette_mem.empty()) {
            _fb.attachPalette(_palette_mem.data(), lhal_if_v2_pixel_format_rgba8888(), _cfg.palette_capacity);
        }
        _rgba_mem.assign(static_cast<size_t>(lw) * lh * 4u, 0u);
    }

    void convertFbToRgba8888() noexcept
    {
        const uint16_t w         = logicalWidth();
        const uint16_t h         = logicalHeight();
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(_format, w);
        const uint32_t fid       = _format->format_id;

        for (uint16_t y = 0u; y < h; ++y) {
            const uint8_t* srow = _fb_mem.data() + static_cast<size_t>(y) * row_bytes;
            uint8_t* drow       = _rgba_mem.data() + static_cast<size_t>(y) * w * 4u;

            for (uint16_t x = 0u; x < w; ++x) {
                uint8_t r = 0u, g = 0u, b = 0u, a = 255u;
                if (fid == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE) {
                    const uint16_t v =
                        static_cast<uint16_t>((static_cast<uint16_t>(srow[x * 2u]) << 8) | srow[x * 2u + 1u]);
                    r = expand5To8(static_cast<uint8_t>((v >> 11) & 0x1Fu));
                    g = expand6To8(static_cast<uint8_t>((v >> 5) & 0x3Fu));
                    b = expand5To8(static_cast<uint8_t>(v & 0x1Fu));
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE) {
                    const uint16_t v =
                        static_cast<uint16_t>(srow[x * 2u] | (static_cast<uint16_t>(srow[x * 2u + 1u]) << 8));
                    r = expand5To8(static_cast<uint8_t>((v >> 11) & 0x1Fu));
                    g = expand6To8(static_cast<uint8_t>((v >> 5) & 0x3Fu));
                    b = expand5To8(static_cast<uint8_t>(v & 0x1Fu));
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_RGB888) {
                    r = srow[x * 3u];
                    g = srow[x * 3u + 1u];
                    b = srow[x * 3u + 2u];
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_BGR888) {
                    b = srow[x * 3u];
                    g = srow[x * 3u + 1u];
                    r = srow[x * 3u + 2u];
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_RGBA8888) {
                    r = srow[x * 4u];
                    g = srow[x * 4u + 1u];
                    b = srow[x * 4u + 2u];
                    a = srow[x * 4u + 3u];
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888) {
                    b = srow[x * 4u];
                    g = srow[x * 4u + 1u];
                    r = srow[x * 4u + 2u];
                    a = srow[x * 4u + 3u];
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_GRAY8) {
                    r = g = b = srow[x];
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_MONO1_MSB) {
                    const uint8_t bit = static_cast<uint8_t>((srow[x / 8u] >> (7u - (x % 8u))) & 1u);
                    r = g = b = bit ? 255u : 0u;
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_MONO1_LSB) {
                    const uint8_t bit = static_cast<uint8_t>((srow[x / 8u] >> (x % 8u)) & 1u);
                    r = g = b = bit ? 255u : 0u;
                } else if (fid == LHAL_IF_V2_PIXEL_FMT_ID_INDEX8 && !_palette_mem.empty()) {
                    const uint8_t idx = srow[x];
                    if (idx < _cfg.palette_capacity) {
                        r = _palette_mem[static_cast<size_t>(idx) * 4u + 0u];
                        g = _palette_mem[static_cast<size_t>(idx) * 4u + 1u];
                        b = _palette_mem[static_cast<size_t>(idx) * 4u + 2u];
                        a = _palette_mem[static_cast<size_t>(idx) * 4u + 3u];
                    }
                }
                drow[x * 4u + 0u] = r;
                drow[x * 4u + 1u] = g;
                drow[x * 4u + 2u] = b;
                drow[x * 4u + 3u] = a;
            }
        }
    }

    lhal_if_v2_status_t presentToSdl() noexcept
    {
        convertFbToRgba8888();
        const uint16_t lw = logicalWidth();
        const uint16_t lh = logicalHeight();
        if (_tex_w != lw || _tex_h != lh) {
            SDL_Texture* next_tex =
                SDL_CreateTexture(_renderer, SDL_PIXELFORMAT_RGBA32, SDL_TEXTUREACCESS_STREAMING, lw, lh);
            if (next_tex == nullptr) {
                return LHAL_IF_V2_IO_ERROR;
            }
            if (_texture != nullptr) {
                SDL_DestroyTexture(_texture);
            }
            _texture = next_tex;
            SDL_SetTextureScaleMode(_texture, SDL_SCALEMODE_NEAREST);
            _tex_w = lw;
            _tex_h = lh;
            SDL_SetWindowSize(_window, static_cast<int>(lw) * _cfg.scale, static_cast<int>(lh) * _cfg.scale);
        }
        if (!SDL_UpdateTexture(_texture, nullptr, _rgba_mem.data(), static_cast<int>(lw) * 4)) {
            return LHAL_IF_V2_IO_ERROR;
        }
        const uint8_t mod = (_power_on && !_sleeping) ? static_cast<uint8_t>(_brightness >> 8) : 0u;
        SDL_SetTextureColorMod(_texture, mod, mod, mod);

        SDL_SetRenderDrawColor(_renderer, 0, 0, 0, 255);
        SDL_RenderClear(_renderer);

        double angle     = 0.0;
        SDL_FlipMode flp = SDL_FLIP_NONE;
        const bool mx    = (_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X) != 0u;
        const bool my    = (_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y) != 0u;
        if (mx && my) {
            angle = 180.0;
        } else if (mx) {
            flp = SDL_FLIP_HORIZONTAL;
        } else if (my) {
            flp = SDL_FLIP_VERTICAL;
        }

        if (!SDL_RenderTextureRotated(_renderer, _texture, nullptr, nullptr, angle, nullptr, flp)) {
            return LHAL_IF_V2_IO_ERROR;
        }
        if (!SDL_RenderPresent(_renderer)) {
            return LHAL_IF_V2_IO_ERROR;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out_info) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        auto h                       = self->_fb.handle();
        const lhal_if_v2_status_t st = h.getInfo(*out_info);
        if (st == LHAL_IF_V2_OK) {
            out_info->caps |= LHAL_IF_V2_DISPLAY_CAP_TRANSFORM | LHAL_IF_V2_DISPLAY_CAP_POWER;
        }
        return st;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.raw.ops->write_rect(h.raw.ctx, h.raw.token, dst_x, dst_y, src, flags);
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t src_x, uint16_t src_y,
                                          const lhal_if_v2_image_view_t* dst) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.raw.ops->read_rect(h.raw.ctx, h.raw.token, src_x, src_y, dst);
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.raw.ops->fill_rect(h.raw.ctx, h.raw.token, rect, raw_color, flags);
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                       uint32_t timeout_us, uint32_t flags) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h                       = self->_fb.handle();
        const lhal_if_v2_status_t st = h.raw.ops->flush(h.raw.ctx, h.raw.token, rect, timeout_us, flags);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        if ((flags & LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT) != 0u) {
            return LHAL_IF_V2_OK;
        }
        return self->presentToSdl();
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB) {
            return &kExtDirectFb;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_TRANSFORM) {
            return &kExtTransform;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER) {
            return &kExtPower;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_PALETTE && !self->_palette_mem.empty()) {
            return &kExtPalette;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extLockFb(void* ctx, uint64_t token, lhal_if_v2_image_view_t* out_view,
                                         uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.extDirectFb()->lock_fb(h.raw.ctx, h.raw.token, out_view, timeout_us);
    }

    static lhal_if_v2_status_t extUnlockFb(void* ctx, uint64_t token,
                                           const lhal_if_v2_image_rect_t* dirty_rect) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.extDirectFb()->unlock_fb(h.raw.ctx, h.raw.token, dirty_rect);
    }

    static lhal_if_v2_status_t extSetTransform(void* ctx, uint64_t token, uint32_t transform_flags) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        constexpr uint32_t kAll = LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X |
                                  LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;
        if ((transform_flags & ~kAll) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_fb.isLocked()) {
            return LHAL_IF_V2_BUSY;
        }
        const bool prev_swap = (self->_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u;
        const bool next_swap = (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u;
        self->_transform     = transform_flags;
        if (prev_swap != next_swap) {
            self->rebindLogicalFb();
            self->_mouse_down = false;
            if (self->_cfg.enable_touch) {
                self->publishTouchEmpty();
            }
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetTransform(void* ctx, uint64_t token, uint32_t* out_transform_flags) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_transform_flags == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_transform_flags = self->_transform;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetPower(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        self->_power_on = (on != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        self->_sleeping = (sleep != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        self->_brightness = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetBrightness(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->_brightness;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetPalette(void* ctx, uint64_t token, uint16_t start_index,
                                             const lhal_if_v2_palette_view_t* palette) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.extPalette()->set_palette(h.raw.ctx, h.raw.token, start_index, palette);
    }

    static lhal_if_v2_status_t extGetPalette(void* ctx, uint64_t token, uint16_t start_index,
                                             lhal_if_v2_palette_mut_view_t* out_palette) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        auto h = self->_fb.handle();
        return h.extPalette()->get_palette(h.raw.ctx, h.raw.token, start_index, out_palette);
    }

    static lhal_if_v2_status_t touchGetInfo(void* ctx, uint64_t token, lhal_if_v2_touch_panel_info_t* out_info) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkTouchToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info = lhal_if_v2_touch_panel_info_t{
            0,
            static_cast<int32_t>(self->_cfg.width) - 1,
            0,
            static_cast<int32_t>(self->_cfg.height) - 1,
            LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID | LHAL_IF_V2_TOUCH_PANEL_CAP_HOVER |
                LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT,
            1u,
            1u,
            1u,
            0u,
        };
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t touchRead(void* ctx, uint64_t token, lhal_if_v2_touch_point_t* out_points,
                                         uint16_t capacity, lhal_if_v2_touch_frame_t* out_frame) noexcept
    {
        auto* self = static_cast<Sdl3Display*>(ctx);
        if (self == nullptr || !self->checkTouchToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frame == nullptr || (capacity > 0u && out_points == nullptr)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (capacity < 1u) {
            return LHAL_IF_V2_BUFFER_OVERFLOW;
        }
        *out_frame = lhal_if_v2_touch_frame_t{self->_touch_seq, self->_touch_count, 0u};
        if (self->_touch_count > 0u) {
            out_points[0] = self->_touch_point;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* touchQueryExt(void*, uint64_t, uint32_t) noexcept
    {
        return nullptr;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &Sdl3Display::opGetInfo,
        &Sdl3Display::opWriteRect,
        &Sdl3Display::opReadRect,
        &Sdl3Display::opFillRect,
        &Sdl3Display::opFlush,
        &Sdl3Display::opQueryExt,
        nullptr,
        nullptr,
    };

    static constexpr lhal_if_v2_display_ext_direct_fb_t kExtDirectFb = {
        &Sdl3Display::extLockFb,
        &Sdl3Display::extUnlockFb,
    };

    static constexpr lhal_if_v2_display_ext_transform_t kExtTransform = {
        &Sdl3Display::extSetTransform,
        &Sdl3Display::extGetTransform,
    };

    static constexpr lhal_if_v2_display_ext_power_t kExtPower = {
        &Sdl3Display::extSetPower,
        &Sdl3Display::extSetSleep,
        &Sdl3Display::extSetBrightness,
        &Sdl3Display::extGetBrightness,
    };

    static constexpr lhal_if_v2_display_ext_palette_t kExtPalette = {
        &Sdl3Display::extSetPalette,
        &Sdl3Display::extGetPalette,
    };

    static constexpr lhal_if_v2_touch_panel_ops_t kTouchOps = {
        &Sdl3Display::touchGetInfo,
        &Sdl3Display::touchRead,
        &Sdl3Display::touchQueryExt,
    };

    Sdl3DisplayConfig _cfg{};
    lhal_if_v2_pixel_format_t _format = nullptr;
    lhal::v2::display::FramebufferDisplay _fb{};
    std::vector<uint8_t> _fb_mem;
    std::vector<uint8_t> _rgba_mem;
    std::vector<uint8_t> _palette_mem;
    SDL_Window* _window     = nullptr;
    SDL_Renderer* _renderer = nullptr;
    SDL_Texture* _texture   = nullptr;
    uint32_t _window_id     = 0u;
    uint16_t _tex_w         = 0u;
    uint16_t _tex_h         = 0u;
    uint64_t _token         = 0u;
    uint64_t _touch_token   = 0u;
    uint32_t _touch_seq     = 0u;
    uint16_t _touch_count   = 0u;
    lhal_if_v2_touch_point_t _touch_point{};
    uint32_t _transform     = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
    uint16_t _brightness    = 65535u;
    bool _power_on          = true;
    bool _sleeping          = false;
    bool _sdl_video_inited  = false;
    bool _quit_req          = false;
    bool _mouse_down        = false;
    Sdl3Display* _live_prev = nullptr;
    Sdl3Display* _live_next = nullptr;
    bool _registered        = false;
};

}  // namespace lhal::v2::variants::frameworks::posix::display

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_DISPLAY_SDL3_DISPLAY_HPP_
