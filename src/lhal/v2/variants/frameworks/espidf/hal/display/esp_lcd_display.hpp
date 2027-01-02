// SPDX-License-Identifier: MIT
//
// ESP-IDF `esp_lcd` concrete provider implementing the fixed
// lhal_if/v2/image/display.h C-ABI contract.
//
// Supports both command-based panels (SPI / I2C / 8080 parallel / QSPI via
// esp_lcd_panel_draw_bitmap) and framebuffer-backed panels (RGB / MIPI-DSI
// when `direct_fb` is supplied in EspLcdDisplayConfig).
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_DISPLAY_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_DISPLAY_HPP_

#include "../../../../../hal/display/brightness.hpp"
#include "../../../../../hal/display/detail.hpp"
#include "../../../../../../../lhal_if/v2/image/blitter.hpp"
#include "../../../../../../../lhal_if/v2/image/display_source.h"
#if !defined(LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID) || (LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/display_source.h included"
#endif
#include "../../../../../hal/display/fill_pixels.hpp"
#include "../../../../../hal/display/framebuffer.hpp"
#include "../../../../../hal/memory/allocator.hpp"
#include "../../detail/esp_err_map.hpp"

#include <esp_err.h>
#include <esp_lcd_panel_ops.h>
#if defined(ESP_PLATFORM) && defined(__has_include)
#if __has_include(<esp_cache.h>)
#include <esp_cache.h>
#define LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC 1
#endif
#endif
#ifndef LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC
#define LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC 0
#endif
#if defined(__has_include)
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#endif
#endif

// esp_lcd_panel_disp_sleep() first appears in ESP-IDF 5.2 (absent from 5.1);
// before 5.2 the sleep extension reports UNSUPPORTED.
#if defined(ESP_IDF_VERSION) && defined(ESP_IDF_VERSION_VAL)
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 2, 0)
#define LHAL_V2_ESP_LCD_HAS_DISP_SLEEP 0
#endif
#endif
#ifndef LHAL_V2_ESP_LCD_HAS_DISP_SLEEP
#define LHAL_V2_ESP_LCD_HAS_DISP_SLEEP 1
#endif

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::variants::frameworks::espidf::display {

/// Configuration for wrapping an already-created `esp_lcd_panel_handle_t`.
struct EspLcdDisplayConfig {
    EspLcdDisplayConfig() = delete;

    constexpr EspLcdDisplayConfig(esp_lcd_panel_handle_t panel_, uint16_t width_, uint16_t height_,
                                  lhal_if_v2_pixel_format_t native_format_) noexcept
        : panel(panel_), native_format(native_format_), width(width_), height(height_)
    {
    }

    static constexpr size_t kMaxFrameBuffers = 3u;

    /// Optional brightness output behind EXT_POWER::set_brightness(). It takes precedence over
    /// `set_brightness_cb`, and `begin()` and `end()` leave its level alone.
    lhal::v2::display::BrightnessHandle brightness{};

    /// Optional 2D blitter handle (e.g. `EspPpaBlitter` or `FallbackBlitter`).
    /// When set on a framebuffer-backed display (`direct_fb` or `frame_buffers`),
    /// `write_rect()` routes pixel transfers through the blitter (enabling
    /// non-native formats such as `RGB565_BE -> RGB565_LE`).
    /// Lifetime: the blitter object MUST outlive `EspLcdDisplay` (or `end()`
    /// must be called on `EspLcdDisplay` before destroying the blitter) because
    /// `end()` drains any pending asynchronous blit.
    lhal_if::v2::BlitterHandle blitter{};

    esp_lcd_panel_handle_t panel;             ///< Required non-owning panel handle
    lhal_if_v2_pixel_format_t native_format;  ///< Panel native pixel format descriptor

    /// Optional lhal memory allocator. When `staging_buf` is NULL, temporary
    /// DMA-capable SRAM is borrowed via `usage_t::Temp` per strided/fill
    /// transfer and immediately deallocated upon completion.
    /// (`EspLcdSpiDisplay` fills it from the SPI bus's resource domain.)
    lhal::v2::memory::Allocator* allocator = nullptr;
    /// Cap for one temporary staging allocation. 0 never allocates (stack staging only).
    size_t temp_alloc_max_bytes = 4096u;

    /// Optional DMA-capable staging buffer for strided write_rect / fill_rect.
    /// Falls back to `allocator` (usage_t::Temp) or horizontal-tiled 256-byte
    /// stack staging when NULL.
    void* staging_buf        = nullptr;
    size_t staging_buf_bytes = 0u;

    /// Optional internal framebuffer (e.g. from esp_lcd_rgb_panel_get_frame_buffer /
    /// esp_lcd_dpi_panel_get_frame_buffer). Enables EXT_DIRECT_FB and read_rect.
    void* direct_fb          = nullptr;
    int32_t direct_fb_stride = 0;

    /// Optional completion wait hook (e.g. semaphore signaled by on_color_trans_done).
    /// Enables FLAG_ASYNC on write_rect and synchronous wait after draw_bitmap.
    /// Note: on ESP-IDF SPI panels, `esp_lcd_panel_io_spi` ignores the bool return
    /// value of `on_color_trans_done`; call `portYIELD_FROM_ISR()` directly inside
    /// your callback when `xSemaphoreGiveFromISR` wakes a task to avoid 1-tick stalls.
    lhal_if_v2_status_t (*wait_done_cb)(void* user_ctx, uint32_t timeout_us) = nullptr;

    /// Optional brightness control callback (0..65535 normalized level).
    lhal_if_v2_status_t (*set_brightness_cb)(void* user_ctx, uint16_t level) = nullptr;

    /// Optional cache-sync / present callback invoked on flush() or direct-FB unlock.
    /// `dirty_rect` is in physical framebuffer coordinates (`nullptr` = full frame).
    lhal_if_v2_status_t (*present_cb)(void* user_ctx, const lhal_if_v2_image_rect_t* dirty_rect,
                                      uint32_t timeout_us) = nullptr;

    /// Optional hook that writes `rect` with exactly `total` bytes pulled from
    /// `reader`. Enables EXT_SOURCE; without it callers split the rectangle
    /// over write_rect(). Arguments are already checked, the pixels are in the
    /// native format, `rect` is in logical coordinates, `total` is row bytes *
    /// `rect->h`, and no transfer is pending. The hook follows write_rect_from() in display_source.h: synchronous,
    /// and a failed read() is returned (IO_ERROR if positive).
    lhal_if_v2_status_t (*write_from_cb)(void* user_ctx, const lhal_if_v2_image_rect_t* rect,
                                         const lhal_if_v2_display_pixel_reader_t* reader, size_t total) = nullptr;

    /// Optional hook that fills `rect` by sending `total` bytes made of
    /// repeats of `pattern`, which holds `pattern_bytes` bytes of one color.
    /// Without it fill_rect() draws one bitmap per staging buffer. The same
    /// preconditions as `write_from_cb` hold, and no transfer may still read
    /// `pattern` on return.
    lhal_if_v2_status_t (*fill_from_cb)(void* user_ctx, const lhal_if_v2_image_rect_t* rect, const uint8_t* pattern,
                                        size_t pattern_bytes, size_t total) = nullptr;

    void* user_ctx = nullptr;

    /// Optional multi-framebuffer pool (2..3 non-owning panel framebuffers for
    /// full-frame double/triple buffering). When `num_frame_buffers >= 2`,
    /// `CAP_DOUBLE_BUFFERED` is reported (next draw buffer contents are unspecified
    /// after present) and `flush()` rotates only when a non-empty write occurred.
    /// Supply `wait_vsync_cb` (or custom `present_cb`) for tear-free pacing; note
    /// that 2-FB with 2-VSYNC guard caps throughput at 1/2 refresh rate (use 3-FB
    /// for full refresh rate).
    void* frame_buffers[kMaxFrameBuffers]{};
    int32_t frame_buffer_stride = 0;

    /// Optional VSYNC wait hook for built-in multi-FB presentation (`present_cb == nullptr`).
    /// When `get_vsync_seq_cb` is also set, tracks the VSYNC sequence at which
    /// each buffer was released from scan-out and waits only until
    /// `vsync_guard_edges` VSYNC edges have elapsed before reusing that buffer.
    lhal_if_v2_status_t (*wait_vsync_cb)(void* user_ctx, uint32_t timeout_us) = nullptr;
    uint32_t (*get_vsync_seq_cb)(void* user_ctx)                              = nullptr;

    /// Optional fixed panel mounting transform applied via `blitter` on
    /// framebuffer-backed displays (bitmask of `LHAL_IF_V2_DISPLAY_TRANSFORM_*`).
    /// `NONE`, `MIRROR_X`, `MIRROR_Y`, and 180-degree (`MIRROR_X | MIRROR_Y`)
    /// are supported (`SWAP_XY` is rejected with `UNSUPPORTED`). Non-zero values
    /// require framebuffer backing and a blitter advertising
    /// `LHAL_IF_V2_BLITTER_CAP_TRANSFORM` (and capable of handling all
    /// native-format `writeRect`/`readRect` calls, e.g. `FallbackBlitter` pairing
    /// a hardware blitter with `CpuBlitter`), disable `EXT_DIRECT_FB` and
    /// `EXT_SOURCE`, map `flush()` `present_cb` hints to physical framebuffer
    /// coordinates, and lock runtime `set_transform()` to identity.
    uint32_t panel_transform = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;

    uint16_t width;         ///< Initial panel width (before swap_xy)
    uint16_t height;        ///< Initial panel height (before swap_xy)
    uint16_t align_x = 1u;  ///< Required x & w alignment (>= 1)
    uint16_t align_y = 1u;  ///< Required y & h alignment (>= 1)

    bool allow_transform      = true;  ///< Disable non-identity transforms for fixed panel offsets.
    uint8_t num_frame_buffers = 0u;    ///< Number of entries populated in `frame_buffers` (2..3 enables multi-FB).
    bool expose_direct_fb_on_multi_fb = false;  ///< Expose EXT_DIRECT_FB even when `num_frame_buffers >= 2`.
    /// Minimum VSYNC edges elapsed after a buffer leaves front scan-out before
    /// reusing it (effective only when `get_vsync_seq_cb != nullptr`; `0` uses
    /// default `2`, values >= 2 clamp to `2`). Guard `1` is safe when using
    /// 3 frame buffers or when `on_refresh_done` fires after DMA buffer latch.
    uint8_t vsync_guard_edges = 2u;

    constexpr EspLcdDisplayConfig& setAlign(uint16_t x, uint16_t y) & noexcept
    {
        align_x = x;
        align_y = y;
        return *this;
    }
    constexpr EspLcdDisplayConfig setAlign(uint16_t x, uint16_t y) && noexcept
    {
        align_x = x;
        align_y = y;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setAlignX(uint16_t v) & noexcept
    {
        align_x = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setAlignX(uint16_t v) && noexcept
    {
        align_x = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setAlignY(uint16_t v) & noexcept
    {
        align_y = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setAlignY(uint16_t v) && noexcept
    {
        align_y = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& withAllocator(lhal::v2::memory::Allocator* v) & noexcept
    {
        allocator = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig withAllocator(lhal::v2::memory::Allocator* v) && noexcept
    {
        allocator = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setTempAllocMaxBytes(size_t v) & noexcept
    {
        temp_alloc_max_bytes = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setTempAllocMaxBytes(size_t v) && noexcept
    {
        temp_alloc_max_bytes = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setStagingBuf(void* buf, size_t bytes) & noexcept
    {
        staging_buf       = buf;
        staging_buf_bytes = bytes;
        return *this;
    }
    constexpr EspLcdDisplayConfig setStagingBuf(void* buf, size_t bytes) && noexcept
    {
        staging_buf       = buf;
        staging_buf_bytes = bytes;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setDirectFb(void* fb, int32_t stride = 0) & noexcept
    {
        direct_fb        = fb;
        direct_fb_stride = stride;
        return *this;
    }
    constexpr EspLcdDisplayConfig setDirectFb(void* fb, int32_t stride = 0) && noexcept
    {
        direct_fb        = fb;
        direct_fb_stride = stride;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setFrameBuffers(void* const* fbs, uint8_t count, int32_t stride = 0,
                                                   bool expose_direct_fb = false) & noexcept
    {
        num_frame_buffers            = (count > kMaxFrameBuffers) ? static_cast<uint8_t>(kMaxFrameBuffers) : count;
        frame_buffer_stride          = stride;
        expose_direct_fb_on_multi_fb = expose_direct_fb;
        for (size_t i = 0u; i < kMaxFrameBuffers; ++i) {
            frame_buffers[i] = (fbs != nullptr && i < num_frame_buffers) ? fbs[i] : nullptr;
        }
        return *this;
    }
    constexpr EspLcdDisplayConfig setFrameBuffers(void* const* fbs, uint8_t count, int32_t stride = 0,
                                                  bool expose_direct_fb = false) && noexcept
    {
        (void)setFrameBuffers(fbs, count, stride, expose_direct_fb);
        return *this;
    }

    constexpr EspLcdDisplayConfig& setBlitter(lhal_if::v2::BlitterHandle h) & noexcept
    {
        blitter = h;
        return *this;
    }
    constexpr EspLcdDisplayConfig setBlitter(lhal_if::v2::BlitterHandle h) && noexcept
    {
        blitter = h;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setWaitVsyncCb(lhal_if_v2_status_t (*cb)(void*, uint32_t)) & noexcept
    {
        wait_vsync_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setWaitVsyncCb(lhal_if_v2_status_t (*cb)(void*, uint32_t)) && noexcept
    {
        wait_vsync_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setGetVsyncSeqCb(uint32_t (*cb)(void*)) & noexcept
    {
        get_vsync_seq_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setGetVsyncSeqCb(uint32_t (*cb)(void*)) && noexcept
    {
        get_vsync_seq_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setVsyncGuardEdges(uint8_t v) & noexcept
    {
        vsync_guard_edges = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setVsyncGuardEdges(uint8_t v) && noexcept
    {
        vsync_guard_edges = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setPanelTransform(uint32_t v) & noexcept
    {
        panel_transform = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setPanelTransform(uint32_t v) && noexcept
    {
        panel_transform = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setWaitDoneCb(lhal_if_v2_status_t (*cb)(void*, uint32_t)) & noexcept
    {
        wait_done_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setWaitDoneCb(lhal_if_v2_status_t (*cb)(void*, uint32_t)) && noexcept
    {
        wait_done_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setBrightness(lhal::v2::display::BrightnessHandle v) & noexcept
    {
        brightness = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setBrightness(lhal::v2::display::BrightnessHandle v) && noexcept
    {
        brightness = v;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setBrightnessCb(lhal_if_v2_status_t (*cb)(void*, uint16_t)) & noexcept
    {
        set_brightness_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setBrightnessCb(lhal_if_v2_status_t (*cb)(void*, uint16_t)) && noexcept
    {
        set_brightness_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setSetBrightnessCb(lhal_if_v2_status_t (*cb)(void*, uint16_t)) & noexcept
    {
        return setBrightnessCb(cb);
    }
    constexpr EspLcdDisplayConfig setSetBrightnessCb(lhal_if_v2_status_t (*cb)(void*, uint16_t)) && noexcept
    {
        return setBrightnessCb(cb);
    }

    constexpr EspLcdDisplayConfig& setPresentCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                          uint32_t)) & noexcept
    {
        present_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setPresentCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                         uint32_t)) && noexcept
    {
        present_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setWriteFromCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                            const lhal_if_v2_display_pixel_reader_t*,
                                                                            size_t)) & noexcept
    {
        write_from_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setWriteFromCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                           const lhal_if_v2_display_pixel_reader_t*,
                                                                           size_t)) && noexcept
    {
        write_from_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setFillFromCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                           const uint8_t*, size_t, size_t)) & noexcept
    {
        fill_from_cb = cb;
        return *this;
    }
    constexpr EspLcdDisplayConfig setFillFromCb(lhal_if_v2_status_t (*cb)(void*, const lhal_if_v2_image_rect_t*,
                                                                          const uint8_t*, size_t, size_t)) && noexcept
    {
        fill_from_cb = cb;
        return *this;
    }

    constexpr EspLcdDisplayConfig& setUserCtx(void* v) & noexcept
    {
        user_ctx = v;
        return *this;
    }
    constexpr EspLcdDisplayConfig setUserCtx(void* v) && noexcept
    {
        user_ctx = v;
        return *this;
    }
};

/// ESP-IDF `esp_lcd` provider implementing `lhal_if_v2_display_handle_t`.
class EspLcdDisplay {
public:
    constexpr EspLcdDisplay() = default;
    ~EspLcdDisplay() noexcept
    {
        end();
    }
    EspLcdDisplay(const EspLcdDisplay&)            = delete;
    EspLcdDisplay& operator=(const EspLcdDisplay&) = delete;
    EspLcdDisplay(EspLcdDisplay&&)                 = delete;
    EspLcdDisplay& operator=(EspLcdDisplay&&)      = delete;

    [[nodiscard]] lhal_if_v2_status_t begin(const EspLcdDisplayConfig& cfg) noexcept
    {
        if (cfg.panel == nullptr || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u ||
            cfg.native_format->pixels_per_unit == 0u || cfg.native_format->bytes_per_unit == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint8_t bpp = cfg.native_format->bits_per_pixel;
        if (!(bpp == 8u || bpp == 16u || bpp == 24u || bpp == 32u)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!lhal::v2::display::detail::isFormatConsistent(cfg.native_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        constexpr uint32_t kAllTransform = LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY |
                                           LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X |
                                           LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;
        if ((cfg.panel_transform & ~kAllTransform) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((cfg.panel_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        end();

        _cfg                         = cfg;
        _cfg.align_x                 = (cfg.align_x == 0u) ? 1u : cfg.align_x;
        _cfg.align_y                 = (cfg.align_y == 0u) ? 1u : cfg.align_y;
        _transform                   = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
        _panel_blitter_flags         = 0u;
        _blitter_transform           = false;
        _async_pending               = false;
        _has_direct_fb               = false;
        _has_fb_backing              = false;
        _num_fbs                     = 0u;
        _presented_fb                = 0u;
        _draw_fb                     = 0u;
        _draw_dirty                  = false;
        _draw_cpu_dirty              = false;
        _draw_blitter_dirty          = false;
        _blitter_dma_vis             = false;
        _blitter_async               = false;
        _blitter_async_pending       = false;
        _blitter_async_depth         = 1u;
        _ext_async_queue.max_pending = 1u;
        _pending_vsync_wait          = false;
        _pending_vsync_rem           = 0u;
        _vsync_guard_edges           = (_cfg.vsync_guard_edges == 1u) ? 1u : 2u;
        _fb_stride                   = 0;
        for (size_t i = 0u; i < EspLcdDisplayConfig::kMaxFrameBuffers; ++i) {
            _fb_released_seq[i] = 0u;
            _fb_has_released[i] = false;
        }

        if (_cfg.blitter.valid()) {
            lhal_if_v2_blitter_info_t binfo{};
            if (_cfg.blitter.getInfo(binfo) == LHAL_IF_V2_OK) {
                _blitter_dma_vis   = (binfo.caps & LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE) != 0u;
                _blitter_transform = (binfo.caps & LHAL_IF_V2_BLITTER_CAP_TRANSFORM) != 0u;
            }
            _blitter_async = (_cfg.blitter.extAsync() != nullptr);
            if (_blitter_async) {
                const auto* aq = static_cast<const lhal::v2::display::detail::PrivateAsyncQueueExt*>(
                    _cfg.blitter.queryExt(lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId));
                if (aq != nullptr && aq->max_pending >= 1u) {
                    _blitter_async_depth         = aq->max_pending;
                    _ext_async_queue.max_pending = aq->max_pending;
                }
            }
        }

        if (_cfg.num_frame_buffers >= 2u) {
            if (_cfg.num_frame_buffers > EspLcdDisplayConfig::kMaxFrameBuffers) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
            for (uint8_t i = 0u; i < _cfg.num_frame_buffers; ++i) {
                if (_cfg.frame_buffers[i] == nullptr) {
                    return LHAL_IF_V2_INVALID_ARGUMENT;
                }
            }
            const int32_t stride =
                (_cfg.frame_buffer_stride != 0)
                    ? _cfg.frame_buffer_stride
                    : static_cast<int32_t>(lhal_if_v2_pixel_row_bytes(_cfg.native_format, _cfg.width));
            if (stride < 0) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            // Assume panel initially scans fb[0]; start drawing into fb[1].
            _num_fbs      = _cfg.num_frame_buffers;
            _presented_fb = 0u;
            _draw_fb      = 1u;
            _fb_stride    = stride;
            const lhal_if_v2_status_t st =
                _fb.begin(_cfg.frame_buffers[_draw_fb], _cfg.width, _cfg.height, _cfg.native_format, _fb_stride);
            if (st != LHAL_IF_V2_OK) {
                _num_fbs = 0u;
                return st;
            }
            _has_fb_backing = true;
            _has_direct_fb  = _cfg.expose_direct_fb_on_multi_fb;
        } else if (_cfg.direct_fb != nullptr) {
            const int32_t stride =
                (_cfg.direct_fb_stride != 0)
                    ? _cfg.direct_fb_stride
                    : static_cast<int32_t>(lhal_if_v2_pixel_row_bytes(_cfg.native_format, _cfg.width));
            if (_cfg.blitter.valid() && stride < 0) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            _num_fbs   = 1u;
            _draw_fb   = 0u;
            _fb_stride = stride;
            const lhal_if_v2_status_t st =
                _fb.begin(_cfg.direct_fb, _cfg.width, _cfg.height, _cfg.native_format, _fb_stride);
            if (st != LHAL_IF_V2_OK) {
                _num_fbs = 0u;
                return st;
            }
            _has_fb_backing = true;
            _has_direct_fb  = true;
        }

        if (_cfg.panel_transform != LHAL_IF_V2_DISPLAY_TRANSFORM_NONE) {
            if (!_has_fb_backing || !_blitter_transform) {
                end();
                return LHAL_IF_V2_UNSUPPORTED;
            }
            const bool flip_x = (_cfg.panel_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X) != 0u;
            const bool flip_y = (_cfg.panel_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y) != 0u;
            if (flip_x && flip_y) {
                _panel_blitter_flags = LHAL_IF_V2_BLITTER_FLAG_ROT_180;
            } else if (flip_x) {
                _panel_blitter_flags = LHAL_IF_V2_BLITTER_FLAG_MIRROR_X;
            } else {
                _panel_blitter_flags = LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y;
            }
            _has_direct_fb = false;
        }

        _token = lhal::v2::display::nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token = 0u;
        if (_blitter_async_pending) {
            (void)drainBlitterAsyncIfPending(UINT32_MAX);
        }
        _blitter_async_pending = false;
        if (_async_pending) {
            (void)waitSyncIfNeeded(UINT32_MAX);
        }
        _async_pending = false;
        if (_has_fb_backing) {
            _fb.end();
            _has_fb_backing = false;
        }
        _has_direct_fb               = false;
        _num_fbs                     = 0u;
        _presented_fb                = 0u;
        _draw_fb                     = 0u;
        _draw_dirty                  = false;
        _draw_cpu_dirty              = false;
        _draw_blitter_dirty          = false;
        _blitter_dma_vis             = false;
        _blitter_transform           = false;
        _panel_blitter_flags         = 0u;
        _blitter_async               = false;
        _blitter_async_depth         = 1u;
        _ext_async_queue.max_pending = 1u;
        _pending_vsync_wait          = false;
        _pending_vsync_rem           = 0u;
        _cfg.panel                   = nullptr;
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) {
            return lhal_if::v2::DisplayHandle{};
        }
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

private:
    static lhal_if_v2_status_t mapEspErr(esp_err_t err) noexcept
    {
        // Shared mapping; this backend keeps driver-state conflicts distinct.
        // The cast below relies on HAL error codes and C-ABI status codes
        // sharing their numeric values for every code the mapping can return.
        using error_t = ::lhal::v2::error::error_t;
        static_assert(static_cast<int>(error_t::OK) == LHAL_IF_V2_OK);
        static_assert(static_cast<int>(error_t::INVALID_ARGUMENT) == LHAL_IF_V2_INVALID_ARGUMENT);
        static_assert(static_cast<int>(error_t::INVALID_STATE) == LHAL_IF_V2_INVALID_STATE);
        static_assert(static_cast<int>(error_t::TIMEOUT_ERROR) == LHAL_IF_V2_TIMEOUT_ERROR);
        static_assert(static_cast<int>(error_t::OUT_OF_RESOURCE) == LHAL_IF_V2_OUT_OF_RESOURCE);
        static_assert(static_cast<int>(error_t::UNSUPPORTED) == LHAL_IF_V2_UNSUPPORTED);
        static_assert(static_cast<int>(error_t::IO_ERROR) == LHAL_IF_V2_IO_ERROR);
        return static_cast<lhal_if_v2_status_t>(::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(
            err, ::lhal::v2::error::error_t::IO_ERROR, ::lhal::v2::error::error_t::INVALID_STATE));
    }

    uint8_t* borrowStage(size_t req, size_t bpx) noexcept
    {
        if (req == 0u) {
            return nullptr;
        }
        auto* stage = static_cast<uint8_t*>(_cfg.allocator->allocate(req, lhal::v2::memory::usage_t::Temp));
        // A successful allocation smaller than one aligned tile must not displace the stack buffer.
        if (stage != nullptr && req / bpx / _cfg.align_y < _cfg.align_x) {
            _cfg.allocator->deallocate(stage);
            return nullptr;
        }
        return stage;
    }

    lhal_if_v2_status_t drainAsyncIfPending() noexcept
    {
        if (!_async_pending) {
            return LHAL_IF_V2_OK;
        }
        return waitSyncIfNeeded(UINT32_MAX);
    }

    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _cfg.panel != nullptr;
    }

    uint16_t logicalWidth() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.height : _cfg.width;
    }

    uint16_t logicalHeight() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.width : _cfg.height;
    }

    uint16_t mapPhysX(uint16_t x, uint16_t w) const noexcept
    {
        return ((_cfg.panel_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X) != 0u)
                   ? static_cast<uint16_t>(_cfg.width - x - w)
                   : x;
    }

    uint16_t mapPhysY(uint16_t y, uint16_t h) const noexcept
    {
        return ((_cfg.panel_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y) != 0u)
                   ? static_cast<uint16_t>(_cfg.height - y - h)
                   : y;
    }

    const lhal_if_v2_image_rect_t* mapPresentHint(const lhal_if_v2_image_rect_t* rect,
                                                  lhal_if_v2_image_rect_t& mapped) const noexcept
    {
        if (rect == nullptr || _panel_blitter_flags == 0u) {
            return rect;
        }
        if ((static_cast<uint32_t>(rect->x) + rect->w > _cfg.width) ||
            (static_cast<uint32_t>(rect->y) + rect->h > _cfg.height)) {
            return nullptr;
        }
        mapped = lhal_if_v2_image_rect_t{mapPhysX(rect->x, rect->w), mapPhysY(rect->y, rect->h), rect->w, rect->h};
        return &mapped;
    }

    bool checkRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h) const noexcept
    {
        if ((static_cast<uint32_t>(x) + w > logicalWidth()) || (static_cast<uint32_t>(y) + h > logicalHeight())) {
            return false;
        }
        if ((x % _cfg.align_x) != 0u || (w % _cfg.align_x) != 0u || (y % _cfg.align_y) != 0u ||
            (h % _cfg.align_y) != 0u) {
            return false;
        }
        return true;
    }

    lhal_if_v2_status_t waitSyncIfNeeded(uint32_t timeout_us) noexcept
    {
        if (_cfg.wait_done_cb == nullptr) {
            _async_pending = false;
            return LHAL_IF_V2_OK;
        }
        const lhal_if_v2_status_t st = _cfg.wait_done_cb(_cfg.user_ctx, timeout_us);
        if (st == LHAL_IF_V2_OK) {
            _async_pending = false;
        }
        return st;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out_info) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint32_t caps                = LHAL_IF_V2_DISPLAY_CAP_TRANSFORM | LHAL_IF_V2_DISPLAY_CAP_POWER;
        const bool sync_only_fb_path = (self->_num_fbs >= 2u) || (self->_has_fb_backing && self->_cfg.blitter.valid());
        if ((self->_cfg.wait_done_cb != nullptr && !sync_only_fb_path) ||
            (self->_has_fb_backing && self->_blitter_async)) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE;
        }
        if (self->_has_fb_backing) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_READ;
        }
        if (self->_has_direct_fb) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB;
        }
        if (self->_num_fbs >= 2u) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED;
        } else if (self->advertisesNoPresent()) {
            // The blitter writes straight into the scanned-out framebuffer.
            caps |= LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT;
        }
        out_info->width         = self->logicalWidth();
        out_info->height        = self->logicalHeight();
        out_info->native_format = self->_cfg.native_format;
        out_info->caps          = caps;
        out_info->align_x       = self->_cfg.align_x;
        out_info->align_y       = self->_cfg.align_y;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (src == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool is_async = (flags & LHAL_IF_V2_DISPLAY_FLAG_ASYNC) != 0u;
        const bool can_async_write =
            (self->_cfg.wait_done_cb != nullptr) || (self->_has_fb_backing && self->_blitter_async);
        if (is_async && !can_async_write) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (src->width == 0u || src->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool use_blitter = self->_has_fb_backing && self->_cfg.blitter.valid();
        if (!use_blitter && !lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->checkRect(dst_x, dst_y, src->width, src->height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t req_end = static_cast<uint32_t>(src->x) + src->width;
        if (req_end > 65535u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_src_stride = lhal_if_v2_pixel_row_bytes(src->format, static_cast<uint16_t>(req_end));
        if (lhal::v2::display::absStride(src->stride_bytes) < min_src_stride) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        {
            const lhal_if_v2_status_t dst = self->drainAsyncIfPending();
            if (dst != LHAL_IF_V2_OK) {
                return dst;
            }
        }

        // Framebuffer-backed path with injected 2D blitter (supports non-native conversion).
        if (use_blitter) {
            if (is_async && !self->_blitter_async) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            if (self->_pending_vsync_wait || self->_fb.isLocked()) {
                return LHAL_IF_V2_BUSY;
            }
            void* draw_ptr = self->currentDrawFbPtr();
            // If prior CPU writes remain un-flushed on this draw buffer, flush
            // them before invoking the blitter regardless of CAP_DMA_VISIBLE
            // (a composite blitter without sync_cb may still run PPA SRM, which
            // invalidates full destination row spans without C2M).
            if (self->_draw_cpu_dirty) {
                const lhal_if_v2_status_t dst_drain = self->drainBlitterAsyncIfPending(UINT32_MAX);
                if (dst_drain != LHAL_IF_V2_OK) {
                    return dst_drain;
                }
#if LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC
                const lhal_if_v2_status_t sst = self->syncDrawFbCpuCache(draw_ptr);
                if (sst != LHAL_IF_V2_OK) {
                    return sst;
                }
                self->_draw_cpu_dirty = false;
#endif
            }
            const uint16_t phys_x = self->mapPhysX(dst_x, src->width);
            const uint16_t phys_y = self->mapPhysY(dst_y, src->height);
            lhal_if_v2_image_view_t dst_view{
                draw_ptr, self->_cfg.native_format, self->_fb_stride, src->width, src->height, phys_x, phys_y};
            const lhal_if_v2_status_t st =
                is_async ? self->_cfg.blitter.submitBlit(lhal_if::v2::ImageView{dst_view},
                                                         lhal_if::v2::ImageConstView{*src}, self->_panel_blitter_flags)
                         : self->_cfg.blitter.blit(lhal_if::v2::ImageView{dst_view}, lhal_if::v2::ImageConstView{*src},
                                                   self->_panel_blitter_flags);
            if (st == LHAL_IF_V2_OK) {
                if (is_async) {
                    self->_blitter_async_pending = true;
                } else {
                    self->_blitter_async_pending = false;
                }
                self->_draw_dirty         = true;
                self->_draw_blitter_dirty = true;
                if (!self->_blitter_dma_vis) {
                    self->_draw_cpu_dirty = true;
                }
                return LHAL_IF_V2_OK;
            }
            if (st == LHAL_IF_V2_UNSUPPORTED && self->_panel_blitter_flags == 0u &&
                lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) {
                const lhal_if_v2_status_t dst_drain = self->drainBlitterAsyncIfPending(UINT32_MAX);
                if (dst_drain != LHAL_IF_V2_OK) {
                    return dst_drain;
                }
                const lhal_if_v2_status_t fst =
                    self->_fb.handle().writeRect(dst_x, dst_y, lhal_if::v2::ImageConstView{*src}, 0u);
                if (fst == LHAL_IF_V2_OK) {
                    self->_draw_dirty = true;
                    if (self->advertisesNoPresent()) {
#if LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC
                        const lhal_if_v2_status_t sst = self->syncDrawFbCpuCache(draw_ptr);
                        if (sst != LHAL_IF_V2_OK) {
                            self->_draw_cpu_dirty = true;
                            return sst;
                        }
                        self->_draw_cpu_dirty = false;
#else
                        const esp_err_t err = esp_lcd_panel_draw_bitmap(self->_cfg.panel, 0, 0, self->_cfg.width,
                                                                        self->_cfg.height, self->_cfg.direct_fb);
                        if (err != ESP_OK) {
                            self->_draw_cpu_dirty = true;
                            return mapEspErr(err);
                        }
                        if (self->_cfg.wait_done_cb != nullptr) {
                            self->_async_pending          = true;
                            const lhal_if_v2_status_t wst = self->waitSyncIfNeeded(UINT32_MAX);
                            if (wst != LHAL_IF_V2_OK) {
                                self->_draw_cpu_dirty = true;
                                return wst;
                            }
                        }
                        self->_draw_cpu_dirty = false;
#endif
                    } else {
                        self->_draw_cpu_dirty = true;
                    }
                }
                return fst;
            }
            return st;
        }

        // Multi-FB CPU fallback when no blitter is injected (native format only).
        if (self->_num_fbs >= 2u) {
            if (is_async) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            if (self->_pending_vsync_wait || self->_fb.isLocked()) {
                return LHAL_IF_V2_BUSY;
            }
            const lhal_if_v2_status_t st =
                self->_fb.handle().writeRect(dst_x, dst_y, lhal_if::v2::ImageConstView{*src}, 0u);
            if (st == LHAL_IF_V2_OK) {
                self->_draw_dirty     = true;
                self->_draw_cpu_dirty = true;
            }
            return st;
        }

        const uint32_t packed_row = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, src->width);
        const bool tightly_packed =
            (src->x == 0u) && (src->stride_bytes > 0) && (static_cast<uint32_t>(src->stride_bytes) == packed_row);

        // Fast path: tightly packed source buffer passed straight to draw_bitmap.
        if (tightly_packed) {
            const uint8_t* ptr = static_cast<const uint8_t*>(src->data) +
                                 static_cast<intptr_t>(src->y) * static_cast<intptr_t>(src->stride_bytes);
            const esp_err_t err =
                esp_lcd_panel_draw_bitmap(self->_cfg.panel, dst_x, dst_y, dst_x + src->width, dst_y + src->height, ptr);
            if (err != ESP_OK) {
                return mapEspErr(err);
            }
            if (is_async) {
                self->_async_pending = true;
                return LHAL_IF_V2_OK;
            }
            return self->waitSyncIfNeeded(UINT32_MAX);
        }

        // Strided / sub-view / negative-stride path: pack into staging buffer band-by-band
        // (horizontally tiled if the buffer is smaller than one full row).
        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;
        const size_t bpx   = self->_cfg.native_format->bytes_per_pixel;

        if (self->_cfg.staging_buf != nullptr && self->_cfg.staging_buf_bytes >= bpx) {
            stage       = static_cast<uint8_t*>(self->_cfg.staging_buf);
            stage_bytes = self->_cfg.staging_buf_bytes;
        } else if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const uint64_t want = static_cast<uint64_t>(packed_row) * src->height;
            const size_t req    = lhal::v2::display::detail::stagingRequest(want, self->_cfg.temp_alloc_max_bytes, bpx);
            stage               = self->borrowStage(req, bpx);
            if (stage != nullptr) {
                stage_bytes   = req;
                borrowed_temp = true;
            }
        }
        if (stage == nullptr) {
            stage       = stack_buf;
            stage_bytes = sizeof(stack_buf);
        }

        const auto* src_base   = static_cast<const uint8_t*>(src->data);
        lhal_if_v2_status_t rv = LHAL_IF_V2_OK;
        if (stage_bytes / packed_row >= self->_cfg.align_y) {
            const size_t raw_rows      = stage_bytes / packed_row;
            const uint16_t capped_rows = (raw_rows > 65535u) ? 65535u : static_cast<uint16_t>(raw_rows);
            uint16_t max_rows          = static_cast<uint16_t>((capped_rows / self->_cfg.align_y) * self->_cfg.align_y);
            uint16_t y_off             = 0u;
            while (y_off < src->height) {
                const uint16_t remain = static_cast<uint16_t>(src->height - y_off);
                const uint16_t chunk  = (remain < max_rows) ? remain : max_rows;
                for (uint16_t r = 0u; r < chunk; ++r) {
                    const uint8_t* srow =
                        src_base +
                        static_cast<intptr_t>(src->y + y_off + r) * static_cast<intptr_t>(src->stride_bytes) +
                        static_cast<size_t>(src->x) * bpx;
                    std::memcpy(stage + static_cast<size_t>(r) * packed_row, srow, packed_row);
                }
                const esp_err_t err = esp_lcd_panel_draw_bitmap(self->_cfg.panel, dst_x, dst_y + y_off,
                                                                dst_x + src->width, dst_y + y_off + chunk, stage);
                if (err != ESP_OK) {
                    rv = mapEspErr(err);
                    break;
                }
                rv = self->waitSyncIfNeeded(UINT32_MAX);
                if (rv != LHAL_IF_V2_OK) {
                    break;
                }
                y_off = static_cast<uint16_t>(y_off + chunk);
            }
        } else {
            const size_t tile_row_unit = bpx * self->_cfg.align_y;
            const size_t raw_cols      = (tile_row_unit != 0u) ? (stage_bytes / tile_row_unit) : 0u;
            const uint16_t capped_cols = (raw_cols > 65535u) ? 65535u : static_cast<uint16_t>(raw_cols);
            const uint16_t max_cols    = static_cast<uint16_t>((capped_cols / self->_cfg.align_x) * self->_cfg.align_x);
            if (max_cols == 0u) {
                if (borrowed_temp) {
                    self->_cfg.allocator->deallocate(stage);
                }
                return LHAL_IF_V2_OUT_OF_RESOURCE;
            }
            for (uint16_t y_off = 0u; y_off < src->height && rv == LHAL_IF_V2_OK;
                 y_off          = static_cast<uint16_t>(y_off + self->_cfg.align_y)) {
                uint16_t x_off = 0u;
                while (x_off < src->width) {
                    const uint16_t remain = static_cast<uint16_t>(src->width - x_off);
                    const uint16_t cw     = (remain < max_cols) ? remain : max_cols;
                    for (uint16_t r = 0u; r < self->_cfg.align_y; ++r) {
                        const uint8_t* srow =
                            src_base +
                            static_cast<intptr_t>(src->y + y_off + r) * static_cast<intptr_t>(src->stride_bytes) +
                            static_cast<size_t>(src->x + x_off) * bpx;
                        std::memcpy(stage + static_cast<size_t>(r) * cw * bpx, srow, static_cast<size_t>(cw) * bpx);
                    }
                    const esp_err_t err =
                        esp_lcd_panel_draw_bitmap(self->_cfg.panel, dst_x + x_off, dst_y + y_off, dst_x + x_off + cw,
                                                  static_cast<uint16_t>(dst_y + y_off + self->_cfg.align_y), stage);
                    if (err != ESP_OK) {
                        rv = mapEspErr(err);
                        break;
                    }
                    rv = self->waitSyncIfNeeded(UINT32_MAX);
                    if (rv != LHAL_IF_V2_OK) {
                        break;
                    }
                    x_off = static_cast<uint16_t>(x_off + cw);
                }
            }
        }

        if (borrowed_temp) {
            self->_cfg.allocator->deallocate(stage);
        }
        return rv;
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t src_x, uint16_t src_y,
                                          const lhal_if_v2_image_view_t* dst) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (dst == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_has_fb_backing) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_panel_blitter_flags != 0u) {
            if (dst->width == 0u || dst->height == 0u) {
                return LHAL_IF_V2_OK;
            }
            if (dst->data == nullptr || dst->format == nullptr || dst->stride_bytes == 0) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
            if (!lhal_if_v2_pixel_format_equals(dst->format, self->_cfg.native_format)) {
                return LHAL_IF_V2_UNSUPPORTED;
            }
            if (!self->checkRect(src_x, src_y, dst->width, dst->height)) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
            const lhal_if_v2_status_t adrain = self->drainAsyncIfPending();
            if (adrain != LHAL_IF_V2_OK) {
                return adrain;
            }
            const lhal_if_v2_status_t bdrain = self->drainBlitterAsyncIfPending(UINT32_MAX);
            if (bdrain != LHAL_IF_V2_OK) {
                return bdrain;
            }
            void* draw_ptr = self->currentDrawFbPtr();
            if (self->_draw_cpu_dirty) {
#if LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC
                const lhal_if_v2_status_t sst = self->syncDrawFbCpuCache(draw_ptr);
                if (sst != LHAL_IF_V2_OK) {
                    return sst;
                }
#endif
            }
            const uint16_t phys_x = self->mapPhysX(src_x, dst->width);
            const uint16_t phys_y = self->mapPhysY(src_y, dst->height);
            lhal_if_v2_image_const_view_t fb_src{
                draw_ptr, self->_cfg.native_format, self->_fb_stride, dst->width, dst->height, phys_x, phys_y};
            return self->_cfg.blitter.blit(lhal_if::v2::ImageView{*dst}, lhal_if::v2::ImageConstView{fb_src},
                                           self->_panel_blitter_flags);
        }
        const lhal_if_v2_status_t bdrain = self->drainBlitterAsyncIfPending(UINT32_MAX);
        if (bdrain != LHAL_IF_V2_OK) {
            return bdrain;
        }
        return self->_fb.handle().readRect(src_x, src_y, lhal_if::v2::ImageView{*dst});
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (rect == nullptr || flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (!self->checkRect(rect->x, rect->y, rect->w, rect->h)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        {
            const lhal_if_v2_status_t dst = self->drainAsyncIfPending();
            if (dst != LHAL_IF_V2_OK) {
                return dst;
            }
        }
        if (self->_has_fb_backing) {
            if (self->_pending_vsync_wait || self->_fb.isLocked()) {
                return LHAL_IF_V2_BUSY;
            }
            const lhal_if_v2_status_t bdrain = self->drainBlitterAsyncIfPending(UINT32_MAX);
            if (bdrain != LHAL_IF_V2_OK) {
                return bdrain;
            }
            const lhal_if_v2_image_rect_t phys_rect =
                (self->_panel_blitter_flags != 0u)
                    ? lhal_if_v2_image_rect_t{self->mapPhysX(rect->x, rect->w), self->mapPhysY(rect->y, rect->h),
                                              rect->w, rect->h}
                    : *rect;
            if (self->_cfg.blitter.valid()) {
                void* draw_ptr = self->currentDrawFbPtr();
                lhal_if_v2_image_view_t dst_view{
                    draw_ptr,   self->_cfg.native_format, self->_fb_stride, phys_rect.w, phys_rect.h, phys_rect.x,
                    phys_rect.y};
                const lhal_if_v2_status_t bst =
                    self->_cfg.blitter.fillRect(lhal_if::v2::ImageView{dst_view}, raw_color, 0u);
                if (bst == LHAL_IF_V2_OK) {
                    self->_draw_dirty         = true;
                    self->_draw_blitter_dirty = true;
                    if (!self->_blitter_dma_vis) {
                        self->_draw_cpu_dirty = true;
                    }
                    return LHAL_IF_V2_OK;
                }
                if (bst != LHAL_IF_V2_UNSUPPORTED) {
                    return bst;
                }
            }
            const lhal_if_v2_status_t fst = self->_fb.handle().fillRect(phys_rect, raw_color, 0u);
            if (fst == LHAL_IF_V2_OK) {
                self->_draw_dirty     = true;
                self->_draw_cpu_dirty = true;
            }
            return fst;
        }

        const uint8_t bpx         = self->_cfg.native_format->bytes_per_pixel;
        const uint32_t packed_row = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, rect->w);
        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;

        if (self->_cfg.staging_buf != nullptr && self->_cfg.staging_buf_bytes >= bpx) {
            stage       = static_cast<uint8_t*>(self->_cfg.staging_buf);
            stage_bytes = self->_cfg.staging_buf_bytes;
        } else if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const uint64_t want = static_cast<uint64_t>(packed_row) * rect->h;
            const size_t req    = lhal::v2::display::detail::stagingRequest(want, self->_cfg.temp_alloc_max_bytes, bpx);
            stage               = self->borrowStage(req, bpx);
            if (stage != nullptr) {
                stage_bytes   = req;
                borrowed_temp = true;
            }
        }
        if (stage == nullptr) {
            stage       = stack_buf;
            stage_bytes = sizeof(stack_buf);
        }

        const uint8_t c[4]  = {static_cast<uint8_t>(raw_color & 0xFFu), static_cast<uint8_t>((raw_color >> 8) & 0xFFu),
                               static_cast<uint8_t>((raw_color >> 16) & 0xFFu),
                               static_cast<uint8_t>((raw_color >> 24) & 0xFFu)};
        const size_t max_px = stage_bytes / bpx;
        const size_t total_px = static_cast<size_t>(rect->w) * rect->h;
        const size_t fill_px  = (total_px < max_px) ? total_px : max_px;
        lhal::v2::display::fillPixels(stage, c, bpx, fill_px);

        lhal_if_v2_status_t rv = LHAL_IF_V2_OK;
        if (self->_cfg.fill_from_cb != nullptr && rect->h <= SIZE_MAX / packed_row) {
            rv = self->_cfg.fill_from_cb(self->_cfg.user_ctx, rect, stage, fill_px * bpx,
                                         static_cast<size_t>(packed_row) * rect->h);
        } else if (stage_bytes / packed_row >= self->_cfg.align_y) {
            const size_t raw_rows      = stage_bytes / packed_row;
            const uint16_t capped_rows = (raw_rows > 65535u) ? 65535u : static_cast<uint16_t>(raw_rows);
            uint16_t max_rows          = static_cast<uint16_t>((capped_rows / self->_cfg.align_y) * self->_cfg.align_y);
            uint16_t y_off             = 0u;
            while (y_off < rect->h) {
                const uint16_t remain = static_cast<uint16_t>(rect->h - y_off);
                const uint16_t chunk  = (remain < max_rows) ? remain : max_rows;
                const esp_err_t err   = esp_lcd_panel_draw_bitmap(self->_cfg.panel, rect->x, rect->y + y_off,
                                                                  rect->x + rect->w, rect->y + y_off + chunk, stage);
                if (err != ESP_OK) {
                    rv = mapEspErr(err);
                    break;
                }
                rv = self->waitSyncIfNeeded(UINT32_MAX);
                if (rv != LHAL_IF_V2_OK) {
                    break;
                }
                y_off = static_cast<uint16_t>(y_off + chunk);
            }
        } else {
            const size_t tile_row_unit = bpx * self->_cfg.align_y;
            const size_t raw_cols      = (tile_row_unit != 0u) ? (stage_bytes / tile_row_unit) : 0u;
            const uint16_t capped_cols = (raw_cols > 65535u) ? 65535u : static_cast<uint16_t>(raw_cols);
            const uint16_t max_cols    = static_cast<uint16_t>((capped_cols / self->_cfg.align_x) * self->_cfg.align_x);
            if (max_cols == 0u) {
                if (borrowed_temp) {
                    self->_cfg.allocator->deallocate(stage);
                }
                return LHAL_IF_V2_OUT_OF_RESOURCE;
            }
            for (uint16_t y_off = 0u; y_off < rect->h && rv == LHAL_IF_V2_OK;
                 y_off          = static_cast<uint16_t>(y_off + self->_cfg.align_y)) {
                uint16_t x_off = 0u;
                while (x_off < rect->w) {
                    const uint16_t remain = static_cast<uint16_t>(rect->w - x_off);
                    const uint16_t cw     = (remain < max_cols) ? remain : max_cols;
                    const esp_err_t err   = esp_lcd_panel_draw_bitmap(
                        self->_cfg.panel, rect->x + x_off, rect->y + y_off, rect->x + x_off + cw,
                        static_cast<uint16_t>(rect->y + y_off + self->_cfg.align_y), stage);
                    if (err != ESP_OK) {
                        rv = mapEspErr(err);
                        break;
                    }
                    rv = self->waitSyncIfNeeded(UINT32_MAX);
                    if (rv != LHAL_IF_V2_OK) {
                        break;
                    }
                    x_off = static_cast<uint16_t>(x_off + cw);
                }
            }
        }

        if (borrowed_temp) {
            self->_cfg.allocator->deallocate(stage);
        }
        return rv;
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                       uint32_t timeout_us, uint32_t flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool no_present = (flags & LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT) != 0u;
        if (self->_blitter_async_pending) {
            const lhal_if_v2_status_t bst = self->drainBlitterAsyncIfPending(timeout_us);
            if (bst != LHAL_IF_V2_OK) {
                return bst;
            }
        }
        if (self->_async_pending) {
            const lhal_if_v2_status_t st = self->waitSyncIfNeeded(timeout_us);
            if (st != LHAL_IF_V2_OK) {
                if (timeout_us == 0u && st == LHAL_IF_V2_TIMEOUT_ERROR) {
                    return LHAL_IF_V2_BUSY;
                }
                return st;
            }
        }
        if (no_present) {
            return LHAL_IF_V2_OK;
        }
        if (self->_num_fbs >= 2u) {
            // If a prior present already switched the panel and is still
            // waiting for the next draw buffer to leave scan-out, resume only
            // the VSYNC wait without re-presenting.
            if (self->_pending_vsync_wait) {
                return self->waitForNextDrawFbFree(timeout_us);
            }
            // Contract: a flush with no writes since the last successful present
            // MUST NOT swap/rotate the presented buffer.
            if (!self->_draw_dirty) {
                return LHAL_IF_V2_OK;
            }
            if (self->_fb.isLocked()) {
                return LHAL_IF_V2_BUSY;
            }
            if (self->_cfg.present_cb != nullptr) {
                lhal_if_v2_image_rect_t mapped_rect{};
                const lhal_if_v2_image_rect_t* hint = self->mapPresentHint(rect, mapped_rect);
                lhal_if_v2_image_rect_t fb_dirty{};
                if (hint == nullptr && !self->_draw_blitter_dirty && self->_fb.hasDirtyRect()) {
                    fb_dirty = self->_fb.dirtyRect();
                    hint     = &fb_dirty;
                }
                const lhal_if_v2_status_t pst = self->_cfg.present_cb(self->_cfg.user_ctx, hint, timeout_us);
                if (pst == LHAL_IF_V2_OK) {
                    self->advanceMultiFbAfterPresent();
                }
                return pst;
            }
            // Built-in multi-FB present: switch panel `cur_fb_index` via
            // `esp_lcd_panel_draw_bitmap`. Pass 1 row when writes are already
            // DMA-visible (O(1) swap without full-FB cache writeback), or full
            // height when CPU writes need C2M sync.
            void* present_fb      = self->_cfg.frame_buffers[self->_draw_fb];
            const int sync_height = self->_draw_cpu_dirty ? static_cast<int>(self->_cfg.height) : 1;
            const esp_err_t err =
                esp_lcd_panel_draw_bitmap(self->_cfg.panel, 0, 0, self->_cfg.width, sync_height, present_fb);
            if (err != ESP_OK) {
                return mapEspErr(err);
            }
            // Panel `cur_fb_index` is now committed to `present_fb`. Record
            // when the previously presented FB was released from front scan-out,
            // advance `_draw_fb` immediately so callers can never overwrite the
            // newly presented FB, then wait until the new `_draw_fb` is free.
            const uint8_t prev_presented = self->_presented_fb;
            if (self->_cfg.get_vsync_seq_cb != nullptr) {
                self->_fb_released_seq[prev_presented] = self->_cfg.get_vsync_seq_cb(self->_cfg.user_ctx);
                self->_fb_has_released[prev_presented] = true;
            } else if (self->_cfg.wait_vsync_cb != nullptr) {
                self->_pending_vsync_rem = (self->_num_fbs == 2u) ? 2u : 1u;
            }
            self->advanceMultiFbAfterPresent();
            self->_pending_vsync_wait = (self->_cfg.wait_vsync_cb != nullptr);
            if (!self->_pending_vsync_wait) {
                return LHAL_IF_V2_OK;
            }
            return self->waitForNextDrawFbFree(timeout_us);
        }
        if (self->_cfg.present_cb != nullptr) {
            lhal_if_v2_image_rect_t mapped_rect{};
            const lhal_if_v2_image_rect_t* hint = self->mapPresentHint(rect, mapped_rect);
            lhal_if_v2_image_rect_t fb_dirty{};
            if (hint == nullptr && self->_has_direct_fb && !self->_draw_blitter_dirty && self->_fb.hasDirtyRect()) {
                fb_dirty = self->_fb.dirtyRect();
                hint     = &fb_dirty;
            }
            const lhal_if_v2_status_t pst = self->_cfg.present_cb(self->_cfg.user_ctx, hint, timeout_us);
            if (pst == LHAL_IF_V2_OK && self->_has_fb_backing) {
                self->_fb.clearDirtyRect();
                self->_draw_dirty         = false;
                self->_draw_cpu_dirty     = false;
                self->_draw_blitter_dirty = false;
            }
            return pst;
        }
        if (self->_has_fb_backing && self->_draw_cpu_dirty) {
            const esp_err_t err = esp_lcd_panel_draw_bitmap(self->_cfg.panel, 0, 0, self->_cfg.width, self->_cfg.height,
                                                            self->_cfg.direct_fb);
            if (err != ESP_OK) {
                return mapEspErr(err);
            }
            self->_fb.clearDirtyRect();
            self->_draw_dirty         = false;
            self->_draw_cpu_dirty     = false;
            self->_draw_blitter_dirty = false;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_TRANSFORM) {
            return &kExtTransform;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER) {
            return &kExtPower;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_DIRECT_FB && self->_has_direct_fb) {
            return &kExtDirectFb;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_SOURCE && self->_cfg.write_from_cb != nullptr &&
            self->_panel_blitter_flags == 0u) {
            return &kExtSource;
        }
        if (ext_id == lhal::v2::display::detail::kPrivateDisplayAsyncQueueExtId && self->_has_fb_backing &&
            self->_blitter_async && self->_blitter_dma_vis && self->_blitter_async_depth > 1u) {
            return &self->_ext_async_queue;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extLockFb(void* ctx, uint64_t token, lhal_if_v2_image_view_t* out_view,
                                         uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_has_direct_fb) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_pending_vsync_wait) {
            return LHAL_IF_V2_BUSY;
        }
        const lhal_if_v2_status_t bdrain = self->drainBlitterAsyncIfPending(timeout_us);
        if (bdrain != LHAL_IF_V2_OK) {
            return bdrain;
        }
        auto h = self->_fb.handle();
        return h.extDirectFb()->lock_fb(h.raw.ctx, h.raw.token, out_view, timeout_us);
    }

    static lhal_if_v2_status_t extUnlockFb(void* ctx, uint64_t token,
                                           const lhal_if_v2_image_rect_t* dirty_rect) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_has_direct_fb) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        auto h                       = self->_fb.handle();
        const lhal_if_v2_status_t st = h.extDirectFb()->unlock_fb(h.raw.ctx, h.raw.token, dirty_rect);
        if (st == LHAL_IF_V2_OK && (dirty_rect == nullptr || (dirty_rect->w > 0u && dirty_rect->h > 0u))) {
            self->_draw_dirty     = true;
            self->_draw_cpu_dirty = true;
        }
        return st;
    }

    static lhal_if_v2_status_t extSetTransform(void* ctx, uint64_t token, uint32_t transform_flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        constexpr uint32_t kAll = LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X |
                                  LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;
        if ((transform_flags & ~kAll) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_async_pending || self->_blitter_async_pending || (self->_has_direct_fb && self->_fb.isLocked())) {
            return LHAL_IF_V2_BUSY;
        }
        if (self->_panel_blitter_flags != 0u) {
            return (transform_flags == 0u) ? LHAL_IF_V2_OK : LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->_cfg.allow_transform && transform_flags != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_has_fb_backing && (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const bool swap_xy  = (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u;
        const bool mirror_x = (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X) != 0u;
        const bool mirror_y = (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y) != 0u;

        const esp_err_t e1 = esp_lcd_panel_swap_xy(self->_cfg.panel, swap_xy);
        if (e1 != ESP_OK) {
            return mapEspErr(e1);
        }
        const esp_err_t e2 = esp_lcd_panel_mirror(self->_cfg.panel, mirror_x, mirror_y);
        if (e2 != ESP_OK) {
            // Roll back swap_xy to avoid partial state.
            const bool prev_swap = (self->_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u;
            (void)esp_lcd_panel_swap_xy(self->_cfg.panel, prev_swap);
            return mapEspErr(e2);
        }
        self->_transform = transform_flags;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extGetTransform(void* ctx, uint64_t token, uint32_t* out_transform_flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_transform_flags == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_transform_flags = self->_transform;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extWriteRectFrom(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                                lhal_if_v2_pixel_format_t fmt,
                                                const lhal_if_v2_display_pixel_reader_t* reader,
                                                uint32_t flags) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_panel_blitter_flags != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (rect == nullptr || reader == nullptr || reader->read == nullptr || flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (fmt == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(fmt, self->_cfg.native_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->checkRect(rect->x, rect->y, rect->w, rect->h)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, rect->w);
        if (rect->h > SIZE_MAX / row_bytes) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const lhal_if_v2_status_t bdrained = self->drainBlitterAsyncIfPending(UINT32_MAX);
        if (bdrained != LHAL_IF_V2_OK) {
            return bdrained;
        }
        const lhal_if_v2_status_t drained = self->drainAsyncIfPending();
        if (drained != LHAL_IF_V2_OK) {
            return drained;
        }
        return self->_cfg.write_from_cb(self->_cfg.user_ctx, rect, reader, static_cast<size_t>(row_bytes) * rect->h);
    }

    static lhal_if_v2_status_t extSetPower(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        return mapEspErr(esp_lcd_panel_disp_on_off(self->_cfg.panel, on != 0u));
    }

    static lhal_if_v2_status_t extSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
#if LHAL_V2_ESP_LCD_HAS_DISP_SLEEP
        return mapEspErr(esp_lcd_panel_disp_sleep(self->_cfg.panel, sleep != 0u));
#else
        (void)sleep;
        return LHAL_IF_V2_UNSUPPORTED;
#endif
    }

    static lhal_if_v2_status_t extSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_cfg.brightness.valid()) {
            const lhal_if_v2_status_t st = self->_cfg.brightness.setLevel(level);
            // Do not report provider closure as display-handle closure.
            return st == LHAL_IF_V2_CLOSED ? LHAL_IF_V2_IO_ERROR : st;
        }
        if (self->_cfg.set_brightness_cb == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return self->_cfg.set_brightness_cb(self->_cfg.user_ctx, level);
    }

    static lhal_if_v2_status_t extGetBrightness(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<EspLcdDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->_cfg.brightness.valid()) {
            const lhal_if_v2_status_t st = self->_cfg.brightness.getLevel(*out_level);
            // Do not report provider closure as display-handle closure.
            return st == LHAL_IF_V2_CLOSED ? LHAL_IF_V2_IO_ERROR : st;
        }
        return LHAL_IF_V2_UNSUPPORTED;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &EspLcdDisplay::opGetInfo,
        &EspLcdDisplay::opWriteRect,
        &EspLcdDisplay::opReadRect,
        &EspLcdDisplay::opFillRect,
        &EspLcdDisplay::opFlush,
        &EspLcdDisplay::opQueryExt,
        nullptr,
        nullptr,
    };

    static constexpr lhal_if_v2_display_ext_direct_fb_t kExtDirectFb = {
        &EspLcdDisplay::extLockFb,
        &EspLcdDisplay::extUnlockFb,
    };

    static constexpr lhal_if_v2_display_ext_transform_t kExtTransform = {
        &EspLcdDisplay::extSetTransform,
        &EspLcdDisplay::extGetTransform,
    };

    static constexpr lhal_if_v2_display_ext_power_t kExtPower = {
        &EspLcdDisplay::extSetPower,
        &EspLcdDisplay::extSetSleep,
        &EspLcdDisplay::extSetBrightness,
        &EspLcdDisplay::extGetBrightness,
    };

    static constexpr lhal_if_v2_display_ext_source_t kExtSource = {
        &EspLcdDisplay::extWriteRectFrom,
    };

    bool advertisesNoPresent() const noexcept
    {
        return _num_fbs < 2u && _has_fb_backing && _blitter_async && _blitter_dma_vis && _cfg.present_cb == nullptr;
    }

    void* currentDrawFbPtr() const noexcept
    {
        return (_num_fbs >= 2u) ? _cfg.frame_buffers[_draw_fb] : _cfg.direct_fb;
    }

    lhal_if_v2_status_t syncDrawFbCpuCache(void* draw_ptr) const noexcept
    {
#if LHAL_V2_ESP_LCD_HAS_CACHE_MSYNC
        if (draw_ptr == nullptr || _fb_stride <= 0) {
            return LHAL_IF_V2_OK;
        }
        const size_t bytes = static_cast<size_t>(_fb_stride) * static_cast<size_t>(_cfg.height);
        const esp_err_t err =
            esp_cache_msync(draw_ptr, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
        if (err == ESP_OK || err == ESP_ERR_INVALID_ARG) {
            return LHAL_IF_V2_OK;
        }
        return LHAL_IF_V2_IO_ERROR;
#else
        (void)draw_ptr;
        return LHAL_IF_V2_OK;
#endif
    }

    void advanceMultiFbAfterPresent() noexcept
    {
        _fb.clearDirtyRect();
        _draw_dirty         = false;
        _draw_cpu_dirty     = false;
        _draw_blitter_dirty = false;
        _presented_fb       = _draw_fb;
        _draw_fb            = static_cast<uint8_t>((_draw_fb + 1u) % _num_fbs);
        (void)_fb.begin(_cfg.frame_buffers[_draw_fb], _cfg.width, _cfg.height, _cfg.native_format, _fb_stride);
    }

    lhal_if_v2_status_t waitForNextDrawFbFree(uint32_t timeout_us) noexcept
    {
        if (_cfg.wait_vsync_cb == nullptr) {
            _pending_vsync_wait = false;
            _pending_vsync_rem  = 0u;
            return LHAL_IF_V2_OK;
        }
        if (_cfg.get_vsync_seq_cb != nullptr) {
            if (_fb_has_released[_draw_fb]) {
                while (static_cast<uint32_t>(_cfg.get_vsync_seq_cb(_cfg.user_ctx) - _fb_released_seq[_draw_fb]) <
                       static_cast<uint32_t>(_vsync_guard_edges)) {
                    if (timeout_us == 0u) {
                        return LHAL_IF_V2_BUSY;
                    }
                    const lhal_if_v2_status_t st = _cfg.wait_vsync_cb(_cfg.user_ctx, timeout_us);
                    if (st != LHAL_IF_V2_OK) {
                        return st;
                    }
                }
            }
            _pending_vsync_wait = false;
            return LHAL_IF_V2_OK;
        }
        while (_pending_vsync_rem > 0u) {
            const lhal_if_v2_status_t st = _cfg.wait_vsync_cb(_cfg.user_ctx, timeout_us);
            if (st != LHAL_IF_V2_OK) {
                if (timeout_us == 0u && st == LHAL_IF_V2_TIMEOUT_ERROR) {
                    return LHAL_IF_V2_BUSY;
                }
                return st;
            }
            --_pending_vsync_rem;
        }
        _pending_vsync_wait = false;
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t drainBlitterAsyncIfPending(uint32_t timeout_us) noexcept
    {
        if (!_blitter_async_pending) {
            return LHAL_IF_V2_OK;
        }
        const lhal_if_v2_status_t st = _cfg.blitter.waitIdle(timeout_us);
        if (st == LHAL_IF_V2_OK) {
            _blitter_async_pending = false;
        }
        return st;
    }

    EspLcdDisplayConfig _cfg{nullptr, 0u, 0u, nullptr};
    lhal::v2::display::FramebufferDisplay _fb{};
    uint64_t _token               = 0u;
    uint32_t _transform           = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
    uint32_t _panel_blitter_flags = 0u;
    int32_t _fb_stride            = 0;
    uint32_t _fb_released_seq[EspLcdDisplayConfig::kMaxFrameBuffers]{};
    uint32_t _blitter_async_depth = 1u;
    lhal::v2::display::detail::PrivateAsyncQueueExt _ext_async_queue{1u};
    uint8_t _num_fbs           = 0u;
    uint8_t _presented_fb      = 0u;
    uint8_t _draw_fb           = 0u;
    uint8_t _pending_vsync_rem = 0u;
    uint8_t _vsync_guard_edges = 2u;
    bool _fb_has_released[EspLcdDisplayConfig::kMaxFrameBuffers]{};
    bool _async_pending         = false;
    bool _has_direct_fb         = false;
    bool _has_fb_backing        = false;
    bool _draw_dirty            = false;
    bool _draw_cpu_dirty        = false;
    bool _draw_blitter_dirty    = false;
    bool _blitter_dma_vis       = false;
    bool _blitter_transform     = false;
    bool _blitter_async         = false;
    bool _blitter_async_pending = false;
    bool _pending_vsync_wait    = false;
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_DISPLAY_HPP_
