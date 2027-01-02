// SPDX-License-Identifier: MIT
//
// ESP-IDF `esp_lcd` SPI display provider accepting the platform-independent
// `lhal::v2::spi::BusHandle` + `lhal::v2::display::SpiPanelConfig`.
//
// Shares the underlying SPI host initialized by `Hal::SPI.acquire()` with
// other SPI peripherals (e.g. SD card) via ESP-IDF's `spi_device_acquire_bus`
// arbitration, embeds FreeRTOS completion sync (with `portYIELD_FROM_ISR()`),
// and falls back transparently to `PortableSpiDisplay` for software/remote SPI
// buses, 9-bit D/C, custom command tables, or an external `BrightnessHandle`.
// Note: Access-batching scope support (`hasAccessScope()`) depends on the
// active mode: `Mode::EspLcd` exposes NULL `begin_access`/`end_access` ops
// (no scope), whereas `Mode::Portable` delegates to `PortableSpiDisplay` and
// provides a real bus-holding Access scope.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_SPI_DISPLAY_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_SPI_DISPLAY_HPP_

#include "../../../../../hal/display/spi_display.hpp"
#include "../spi/spi.hpp"

#if defined(ESP_PLATFORM) && defined(__has_include)
#if __has_include(<esp_lcd_panel_ops.h>) && __has_include(<esp_lcd_io_spi.h>) && \
    __has_include(<esp_lcd_panel_vendor.h>) && __has_include(<esp_lcd_panel_io.h>)
#define LHAL_V2_HAS_ESP_LCD_SPI_PANEL 1
#endif
#endif

#if defined(LHAL_V2_HAS_ESP_LCD_SPI_PANEL)

#include "esp_lcd_display.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_lcd_io_spi.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_memory_utils.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace lhal::v2::variants::frameworks::espidf::display {

/// High-throughput SPI LCD display sharing an `lhal::v2::spi::BusHandle`.
class EspLcdSpiDisplay {
public:
    constexpr EspLcdSpiDisplay() = default;

    ~EspLcdSpiDisplay() noexcept
    {
        end();
    }

    EspLcdSpiDisplay(const EspLcdSpiDisplay&)            = delete;
    EspLcdSpiDisplay& operator=(const EspLcdSpiDisplay&) = delete;

    /// Returns 0 (LHAL_IF_V2_OK) on success or a negative status on failure.
    [[nodiscard]] lhal_if_v2_status_t begin(spi::BusHandle bus, const lhal::v2::display::SpiPanelConfig& cfg) noexcept
    {
        const bool valid_dc = (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0) || (cfg.dc_mode == spi::DcMode::Bit);
        if (!bus.valid() || !valid_dc || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u ||
            !lhal::v2::display::detail::validPanelBounds(cfg) || (cfg.brightness.valid() && cfg.pin_bl >= 0)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Unset GPIO group / allocator come from the bus's resource domain
        // (see SpiPanelConfig::gpio); never from the default Hal.
        lhal::v2::display::BusResources resources;
        const lhal_if_v2_status_t rst = lhal::v2::display::resolveBusResources(bus, cfg.gpio, cfg.allocator, resources);
        if (rst != LHAL_IF_V2_OK) {
            return rst;
        }
        if ((cfg.pin_rst >= 0 || cfg.pin_bl >= 0) && resources.gpio == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        end();

        // Check whether `bus` is a local ESP-IDF hardware SPI host.
        // Software SPI, remote SPI, 9-bit D/C, custom init_cmds, or an external
        // BrightnessHandle fall back to PortableSpiDisplay.
        ::spi_host_device_t host = SPI2_HOST;
        bool use_esp_lcd         = false;
        if (cfg.dc_mode == spi::DcMode::Pin && cfg.init_cmds == nullptr && !cfg.brightness.valid() &&
            (cfg.native_format->bits_per_pixel == 16u || cfg.native_format->bits_per_pixel == 24u)) {
            auto& reg    = bus::GlobalBusRegistry::instance();
            auto entered = reg.enterAccess(bus.token(), types::bus_kind_t::SPI, bus::BusRole::Master);
            if (entered.has_value()) {
                auto* ibus = static_cast<spi::IBus*>(entered.value());
                if (ibus != nullptr && ibus->backendKind() == types::backend_kind_t::Hardware &&
                    spi::detail_espidf_spi::hostForController(ibus->controllerId(), host)) {
                    use_esp_lcd = true;
                }
                (void)reg.leaveAccess(bus.token());
            }
        }

        if (!use_esp_lcd) {
            const lhal_if_v2_status_t st = _portable.begin(bus, cfg);
            if (st == LHAL_IF_V2_OK) {
                _mode = Mode::Portable;
            }
            return st;
        }

        if (!bus::GlobalBusRegistry::instance().retainWireRef(bus.token()).has_value()) {
            return LHAL_IF_V2_CLOSED;
        }
        _wire_token         = bus.token();
        _wire_retained      = true;
        _resources_lifetime = std::move(resources.lifetime);

        // RST and BL go through lhal's GPIO group, as on the portable path,
        // so a pin on another group (an I/O expander) works on both; esp_lcd
        // gets no reset pin and resets the panel with SWRESET instead.
        gpio::GPIOGroup* gg = resources.gpio;
        if (cfg.pin_rst >= 0 && gg != nullptr) {
            auto pin = lhal::v2::display::panelOutput(*gg, cfg.pin_rst, true);
            if (!pin.has_value()) {
                end();
                return static_cast<lhal_if_v2_status_t>(pin.error());
            }
            (void)pin->write(false);
            lhal::v2::runtime::delayMs(10u);
            (void)pin->write(true);
            lhal::v2::runtime::delayMs(120u);
        }
        _bl_active_high = cfg.bl_active_high;
        _has_bl         = false;
        if (cfg.pin_bl >= 0 && gg != nullptr) {
            auto pin = lhal::v2::display::panelOutput(*gg, cfg.pin_bl, !_bl_active_high);
            if (!pin.has_value()) {
                end();
                return static_cast<lhal_if_v2_status_t>(pin.error());
            }
            _bl_pin   = *pin;
            _has_bl   = true;
            _bl_level = 65535u;
            _bl_token = lhal::v2::display::nextToken();
            (void)_bl_pin.write(_bl_active_high);
        }

        _done_sem = xSemaphoreCreateBinary();
        if (_done_sem == nullptr) {
            end();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }

        esp_lcd_panel_io_spi_config_t io_cfg{};
        io_cfg.cs_gpio_num         = static_cast<decltype(io_cfg.cs_gpio_num)>(cfg.pin_cs >= 0 ? cfg.pin_cs : -1);
        io_cfg.dc_gpio_num         = static_cast<decltype(io_cfg.dc_gpio_num)>(cfg.pin_dc);
        io_cfg.spi_mode            = cfg.spi_mode & 0x03u;
        io_cfg.pclk_hz             = cfg.freq_hz;
        io_cfg.trans_queue_depth   = (cfg.trans_queue_depth == 0u) ? 10u : cfg.trans_queue_depth;
        io_cfg.on_color_trans_done = &EspLcdSpiDisplay::onColorTransDone;
        io_cfg.user_ctx            = this;
        io_cfg.lcd_cmd_bits        = 8;
        io_cfg.lcd_param_bits      = 8;
        // Before the call: a failed one may already have turned D/C off.
        _pin_cs = cfg.pin_cs;
        _pin_dc = cfg.pin_dc;
        if (esp_lcd_new_panel_io_spi(static_cast<esp_lcd_spi_bus_handle_t>(host), &io_cfg, &_io_handle) != ESP_OK) {
            end();
            return LHAL_IF_V2_IO_ERROR;
        }
        // A panel IO whose transfers the bus has to split could fail with part of
        // a face queued and no completion to wait for: keep a face to one transfer.
        size_t max_transfer = 0u;
        if (spi_bus_get_max_transaction_len(host, &max_transfer) != ESP_OK || max_transfer < kStackFaceBytes) {
            end();
            return LHAL_IF_V2_IO_ERROR;
        }

        esp_lcd_panel_dev_config_t panel_cfg{};
        panel_cfg.reset_gpio_num = static_cast<decltype(panel_cfg.reset_gpio_num)>(-1);
        panel_cfg.rgb_ele_order  = cfg.bgr_order ? LCD_RGB_ELEMENT_ORDER_BGR : LCD_RGB_ELEMENT_ORDER_RGB;
        // The SDK driver calls a 3-byte pixel 18 bpp (RGB666, low bits ignored) and rejects 24.
        panel_cfg.bits_per_pixel = (cfg.native_format->bits_per_pixel == 24u) ? 18u : 16u;
        if (esp_lcd_new_panel_st7789(_io_handle, &panel_cfg, &_panel_handle) != ESP_OK) {
            end();
            return LHAL_IF_V2_IO_ERROR;
        }

        if (esp_lcd_panel_reset(_panel_handle) != ESP_OK || esp_lcd_panel_init(_panel_handle) != ESP_OK) {
            end();
            return LHAL_IF_V2_IO_ERROR;
        }
        if (cfg.offset_x != 0u || cfg.offset_y != 0u) {
            (void)esp_lcd_panel_set_gap(_panel_handle, cfg.offset_x, cfg.offset_y);
        }
        (void)esp_lcd_panel_invert_color(_panel_handle, cfg.invert_color);
        (void)esp_lcd_panel_disp_on_off(_panel_handle, true);

        EspLcdDisplayConfig ecfg{_panel_handle, cfg.width, cfg.height, cfg.native_format};
        ecfg.allocator            = resources.allocator;
        ecfg.temp_alloc_max_bytes = cfg.temp_alloc_max_bytes;
        ecfg.allow_transform      = lhal::v2::display::detail::supportsPanelTransform(cfg);
        ecfg.wait_done_cb         = &EspLcdSpiDisplay::waitDone;
        if (_has_bl) {
            ecfg.setBrightness(lhal::v2::display::BrightnessHandle{this, &kBlOps, _bl_token});
        }
        ecfg.write_from_cb = &EspLcdSpiDisplay::writeFrom;
        ecfg.fill_from_cb  = &EspLcdSpiDisplay::fillFrom;
        ecfg.user_ctx      = this;
        _allocator         = resources.allocator;
        _max_face_bytes    = (cfg.temp_alloc_max_bytes < max_transfer) ? cfg.temp_alloc_max_bytes : max_transfer;
        _offset_x          = cfg.offset_x;
        _offset_y          = cfg.offset_y;
        _pixel_bytes       = cfg.native_format->bytes_per_pixel;

        const lhal_if_v2_status_t st = _esp_disp.begin(ecfg);
        if (st != LHAL_IF_V2_OK) {
            // The outer end() only drains the display once its mode is active.
            _esp_disp.end();
            end();
            return st;
        }
        _mode = Mode::EspLcd;
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_mode == Mode::Portable) {
            _portable.end();
        } else if (_mode == Mode::EspLcd) {
            _esp_disp.end();
        }
        _mode = Mode::None;

        if (_panel_handle != nullptr) {
            (void)esp_lcd_panel_del(_panel_handle);
            _panel_handle = nullptr;
        }
        if (_io_handle != nullptr) {
            (void)esp_lcd_panel_io_del(_io_handle);
            _io_handle = nullptr;
        }
        // esp_lcd turned the D/C output off and reset the CS pin. The lhal bus
        // configures a pin only once, so without this every later Access on it
        // would succeed while the panel sees no D/C.
        driveIdle(_pin_cs);
        driveIdle(_pin_dc);
        _pin_cs = -1;
        _pin_dc = -1;
        if (_done_sem != nullptr) {
            vSemaphoreDelete(_done_sem);
            _done_sem = nullptr;
        }
        if (_wire_retained) {
            (void)bus::GlobalBusRegistry::instance().releaseWireRef(_wire_token);
            _wire_retained = false;
        }
        if (_has_bl) {
            (void)_bl_pin.write(!_bl_active_high);
        }
        _bl_token  = 0u;
        _bl_level  = 0u;
        _has_bl    = false;
        _allocator = nullptr;
        _resources_lifetime.reset();
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_mode == Mode::EspLcd) {
            return _esp_disp.handle();
        }
        if (_mode == Mode::Portable) {
            return _portable.handle();
        }
        return lhal_if::v2::DisplayHandle{};
    }

private:
    enum class Mode : uint8_t { None, EspLcd, Portable };

    static constexpr size_t kStackFaceBytes = 256u;

    static void driveIdle(types::gpio_number_t pin) noexcept
    {
        if (pin < 0 || pin >= 64) {
            return;
        }
        (void)::gpio_set_level(static_cast<::gpio_num_t>(pin), 1);
        ::gpio_config_t io_conf = {};
        io_conf.pin_bit_mask    = 1ULL << static_cast<unsigned>(pin);
        io_conf.mode            = GPIO_MODE_INPUT_OUTPUT;
        io_conf.pull_up_en      = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en    = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type       = GPIO_INTR_DISABLE;
        (void)::gpio_config(&io_conf);
    }

    /// Two staging faces: the reader fills one while DMA sends the other. One
    /// is enough to work, and without any the stack serves, waiting each time.
    struct Faces {
        Faces(memory::Allocator* allocator, size_t total, size_t max_bytes, size_t pixel_bytes) noexcept
            : _allocator{allocator}
        {
            bytes = (total < max_bytes) ? total : max_bytes - max_bytes % (64u * pixel_bytes);
            if (allocator != nullptr && bytes != 0u) {
                data[0] = static_cast<uint8_t*>(allocator->allocate(bytes, memory::usage_t::Temp));
                if (data[0] != nullptr && total > bytes) {
                    data[1] = static_cast<uint8_t*>(allocator->allocate(bytes, memory::usage_t::Temp));
                }
            }
            if (data[0] == nullptr) {
                bytes = sizeof(_stack) - sizeof(_stack) % pixel_bytes;
            }
        }
        ~Faces()
        {
            for (uint8_t* p : data) {
                if (p != nullptr) {
                    _allocator->deallocate(p);
                }
            }
        }
        Faces(const Faces&)            = delete;
        Faces& operator=(const Faces&) = delete;

        uint8_t* first() noexcept
        {
            return (data[0] == nullptr) ? _stack : data[0];
        }

        size_t bytes     = 0u;
        uint8_t* data[2] = {nullptr, nullptr};

    private:
        memory::Allocator* _allocator;
        alignas(4) uint8_t _stack[kStackFaceBytes];
    };

    /// Whether the SDK surely sends a face in place. It copies one that DMA
    /// cannot read, or whose address or length misses the alignment it wants:
    /// the cache line or that of the DMA channel, depending on the chip and
    /// the SDK version. Neither exceeds 64 bytes, which `Temp` provides, as
    /// long as the bus keeps the default DMA burst size.
    static bool sentInPlace(const uint8_t* face, size_t n) noexcept
    {
        return ::esp_ptr_dma_capable(face) && ((reinterpret_cast<uintptr_t>(face) | n) & 63u) == 0u;
    }

    static lhal_if_v2_status_t writeFrom(void* user_ctx, const lhal_if_v2_image_rect_t* rect,
                                         const lhal_if_v2_display_pixel_reader_t* reader, size_t total) noexcept
    {
        auto* self = static_cast<EspLcdSpiDisplay*>(user_ctx);
        Faces faces{self->_allocator, total, self->_max_face_bytes, self->_pixel_bytes};
        return self->sendWindow(*rect, total, faces.first(), faces.data[1], faces.bytes, reader);
    }

    static lhal_if_v2_status_t fillFrom(void* user_ctx, const lhal_if_v2_image_rect_t* rect, const uint8_t* pattern,
                                        size_t pattern_bytes, size_t total) noexcept
    {
        auto* self         = static_cast<EspLcdSpiDisplay*>(user_ctx);
        const size_t limit = (self->_max_face_bytes > kStackFaceBytes) ? self->_max_face_bytes : kStackFaceBytes;
        size_t bytes       = (pattern_bytes < limit) ? pattern_bytes : limit;
        if (bytes < total) {
            // Whole pixels, and whole 64-byte lines where that leaves anything.
            const size_t line = size_t{64} * self->_pixel_bytes;
            bytes -= bytes % ((bytes >= line) ? line : self->_pixel_bytes);
        }
        // Without a reader the face is only sent, never written.
        return self->sendWindow(*rect, total, const_cast<uint8_t*>(pattern), nullptr, bytes, nullptr);
    }

    /// One window for the whole rectangle, sent in faces of `bytes`. `face1`
    /// is NULL when there is one face only. Without a `reader`, `face0` is
    /// ready and goes out again and again. The first face goes out with RAMWR
    /// and the others with no command (-1): the panel goes on writing where it
    /// stopped although CS rises in between. RAMWRC (0x3C) is not an option,
    /// as the ILI9342C ignores it.
    lhal_if_v2_status_t sendWindow(const lhal_if_v2_image_rect_t& rect, size_t total, uint8_t* face0, uint8_t* face1,
                                   size_t bytes, const lhal_if_v2_display_pixel_reader_t* reader) noexcept
    {
        const uint32_t x0      = static_cast<uint32_t>(rect.x) + _offset_x;
        const uint32_t y0      = static_cast<uint32_t>(rect.y) + _offset_y;
        const uint8_t caset[4] = {static_cast<uint8_t>(x0 >> 8), static_cast<uint8_t>(x0),
                                  static_cast<uint8_t>((x0 + rect.w - 1u) >> 8),
                                  static_cast<uint8_t>(x0 + rect.w - 1u)};
        const uint8_t raset[4] = {static_cast<uint8_t>(y0 >> 8), static_cast<uint8_t>(y0),
                                  static_cast<uint8_t>((y0 + rect.h - 1u) >> 8),
                                  static_cast<uint8_t>(y0 + rect.h - 1u)};
        esp_err_t err          = esp_lcd_panel_io_tx_param(_io_handle, 0x2A, caset, sizeof(caset));
        if (err == ESP_OK) {
            err = esp_lcd_panel_io_tx_param(_io_handle, 0x2B, raset, sizeof(raset));
        }
        if (err != ESP_OK) {
            return LHAL_IF_V2_IO_ERROR;
        }

        bool sending      = false;
        bool copied       = false;
        const auto settle = [&](bool collect) noexcept -> lhal_if_v2_status_t {
            if (!sending) {
                return LHAL_IF_V2_OK;
            }
            sending                      = false;
            const lhal_if_v2_status_t st = waitDone(this, UINT32_MAX);
            if (st != LHAL_IF_V2_OK || !copied || !collect) {
                return st;  // the SDK collects the result, and frees any copy, with a later call
            }
            // Sends nothing, only collects the finished transfer. Until then the
            // SDK keeps its copy of the face, and tx_color(-1) alone would pile
            // those up to the queue depth. The bus idles meanwhile, so a face
            // sent in place skips this.
            return (esp_lcd_panel_io_tx_param(_io_handle, -1, nullptr, 0u) == ESP_OK)
                       ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                       : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR);
        };
        size_t index = 0u;
        for (size_t done = 0u; done < total; ++index) {
            const size_t n      = (total - done < bytes) ? total - done : bytes;
            uint8_t* const face = (face1 != nullptr && (index & 1u) != 0u) ? face1 : face0;
            lhal_if_v2_status_t st =
                (face1 != nullptr) ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK) : settle(true);
            if (st != LHAL_IF_V2_OK) {
                return st;
            }
            const lhal_if_v2_status_t got = (reader != nullptr) ? reader->read(reader->ctx, face, n)
                                                                : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK);
            st                            = settle(true);  // also after a failed read: DMA still uses the other face
            if (got != LHAL_IF_V2_OK) {
                return (got < 0) ? got : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR);
            }
            if (st != LHAL_IF_V2_OK) {
                return st;
            }
            if (esp_lcd_panel_io_tx_color(_io_handle, (done == 0u) ? 0x2C : -1, face, n) != ESP_OK) {
                return LHAL_IF_V2_IO_ERROR;
            }
            sending = true;
            copied  = !sentInPlace(face, n);
            done += n;
        }
        // At most one copy stays with the SDK until the next call, as after
        // esp_lcd_panel_draw_bitmap(). Collecting it costs a bus round trip.
        return settle(false);
    }

    static bool IRAM_ATTR onColorTransDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void* user_ctx)
    {
        auto* self       = static_cast<EspLcdSpiDisplay*>(user_ctx);
        BaseType_t woken = pdFALSE;
        if (self != nullptr && self->_done_sem != nullptr) {
            xSemaphoreGiveFromISR(self->_done_sem, &woken);
        }
        if (woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
        return false;
    }

    static lhal_if_v2_status_t waitDone(void* user_ctx, uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<EspLcdSpiDisplay*>(user_ctx);
        if (self == nullptr || self->_done_sem == nullptr) {
            return LHAL_IF_V2_OK;
        }
        const uint32_t timeout_ms = timeout_us / 1000u + ((timeout_us % 1000u) != 0u ? 1u : 0u);
        const TickType_t ticks    = (timeout_us == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
        return (xSemaphoreTake(self->_done_sem, ticks) == pdTRUE) ? LHAL_IF_V2_OK : LHAL_IF_V2_TIMEOUT_ERROR;
    }

    static lhal_if_v2_status_t blSetLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<EspLcdSpiDisplay*>(ctx);
        if (self == nullptr || !self->_has_bl || self->_bl_token == 0u || self->_bl_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        const bool on = (level > 0u) ? self->_bl_active_high : !self->_bl_active_high;
        self->_bl_pin.write(on);
        self->_bl_level = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t blGetLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<EspLcdSpiDisplay*>(ctx);
        if (self == nullptr || !self->_has_bl || self->_bl_token == 0u || self->_bl_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->_bl_level;
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal::v2::display::BrightnessOps kBlOps = {
        &EspLcdSpiDisplay::blSetLevel,
        &EspLcdSpiDisplay::blGetLevel,
    };

    EspLcdDisplay _esp_disp{};
    lhal::v2::display::PortableSpiDisplay _portable{};
    bus::BusHandleToken _wire_token{};
    uint64_t _bl_token                   = 0u;
    esp_lcd_panel_io_handle_t _io_handle = nullptr;
    esp_lcd_panel_handle_t _panel_handle = nullptr;
    SemaphoreHandle_t _done_sem          = nullptr;
    gpio::Pin _bl_pin{};
    memory::Allocator* _allocator = nullptr;
    size_t _max_face_bytes        = 0u;
    std::shared_ptr<void> _resources_lifetime;  // the bus domain's resources, while held
    uint16_t _offset_x           = 0u;
    uint16_t _offset_y           = 0u;
    uint16_t _bl_level           = 0u;
    types::gpio_number_t _pin_cs = -1;
    types::gpio_number_t _pin_dc = -1;
    Mode _mode                   = Mode::None;
    bool _has_bl                 = false;
    bool _bl_active_high         = true;
    bool _wire_retained          = false;
    uint8_t _pixel_bytes         = 0u;
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // defined(LHAL_V2_HAS_ESP_LCD_SPI_PANEL)
#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_SPI_DISPLAY_HPP_
