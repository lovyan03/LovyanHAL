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

#include "../../../../../hal/display/detail.hpp"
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
        : panel(panel_), width(width_), height(height_), native_format(native_format_)
    {
    }

    esp_lcd_panel_handle_t panel;             ///< Required non-owning panel handle
    uint16_t width;                           ///< Initial panel width (before swap_xy)
    uint16_t height;                          ///< Initial panel height (before swap_xy)
    lhal_if_v2_pixel_format_t native_format;  ///< Panel native pixel format descriptor
    uint16_t align_x = 1u;                    ///< Required x & w alignment (>= 1)
    uint16_t align_y = 1u;                    ///< Required y & h alignment (>= 1)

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

    void* user_ctx       = nullptr;
    bool allow_transform = true;  ///< Disable non-identity transforms for fixed panel offsets.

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

        end();

        _cfg           = cfg;
        _cfg.align_x   = (cfg.align_x == 0u) ? 1u : cfg.align_x;
        _cfg.align_y   = (cfg.align_y == 0u) ? 1u : cfg.align_y;
        _transform     = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
        _async_pending = false;
        _has_direct_fb = false;

        if (_cfg.direct_fb != nullptr) {
            const lhal_if_v2_status_t st =
                _fb.begin(_cfg.direct_fb, _cfg.width, _cfg.height, _cfg.native_format, _cfg.direct_fb_stride);
            if (st != LHAL_IF_V2_OK) {
                return st;
            }
            _has_direct_fb = true;
        }

        _token = lhal::v2::display::detail::nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token = 0u;
        if (_async_pending) {
            (void)waitSyncIfNeeded(UINT32_MAX);
        }
        _async_pending = false;
        if (_has_direct_fb) {
            _fb.end();
            _has_direct_fb = false;
        }
        _cfg.panel = nullptr;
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
        uint32_t caps = LHAL_IF_V2_DISPLAY_CAP_TRANSFORM | LHAL_IF_V2_DISPLAY_CAP_POWER;
        if (self->_cfg.wait_done_cb != nullptr) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE;
        }
        if (self->_has_direct_fb) {
            caps |= LHAL_IF_V2_DISPLAY_CAP_READ | LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB;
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
        if (is_async && self->_cfg.wait_done_cb == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (src->width == 0u || src->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) {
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
        if (lhal::v2::display::detail::absStride(src->stride_bytes) < min_src_stride) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        {
            const lhal_if_v2_status_t dst = self->drainAsyncIfPending();
            if (dst != LHAL_IF_V2_OK) {
                return dst;
            }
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
        if (!self->_has_direct_fb) {
            return LHAL_IF_V2_UNSUPPORTED;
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
        if (self->_has_direct_fb) {
            return self->_fb.handle().fillRect(*rect, raw_color, 0u);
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
        lhal::v2::display::detail::fillPixels(stage, c, bpx, fill_px);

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
        if (flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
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
        if (self->_cfg.present_cb != nullptr) {
            const lhal_if_v2_image_rect_t* hint = rect;
            lhal_if_v2_image_rect_t fb_dirty{};
            if (hint == nullptr && self->_has_direct_fb && self->_fb.hasDirtyRect()) {
                fb_dirty = self->_fb.dirtyRect();
                hint     = &fb_dirty;
            }
            const lhal_if_v2_status_t pst = self->_cfg.present_cb(self->_cfg.user_ctx, hint, timeout_us);
            if (pst == LHAL_IF_V2_OK && self->_has_direct_fb) {
                self->_fb.clearDirtyRect();
            }
            return pst;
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
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_SOURCE && self->_cfg.write_from_cb != nullptr) {
            return &kExtSource;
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
        auto h = self->_fb.handle();
        return h.extDirectFb()->unlock_fb(h.raw.ctx, h.raw.token, dirty_rect);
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
        if (self->_async_pending || (self->_has_direct_fb && self->_fb.isLocked())) {
            return LHAL_IF_V2_BUSY;
        }
        if (!self->_cfg.allow_transform && transform_flags != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_has_direct_fb && (transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) {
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
        if (self->_cfg.set_brightness_cb == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return self->_cfg.set_brightness_cb(self->_cfg.user_ctx, level);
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
    };

    static constexpr lhal_if_v2_display_ext_source_t kExtSource = {
        &EspLcdDisplay::extWriteRectFrom,
    };

    EspLcdDisplayConfig _cfg{nullptr, 0u, 0u, nullptr};
    lhal::v2::display::FramebufferDisplay _fb{};
    uint64_t _token     = 0u;
    uint32_t _transform = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
    bool _async_pending = false;
    bool _has_direct_fb = false;
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_DISPLAY_HPP_
