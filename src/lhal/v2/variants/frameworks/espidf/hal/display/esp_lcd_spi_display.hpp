// SPDX-License-Identifier: MIT
//
// ESP-IDF `esp_lcd` SPI display provider accepting the platform-independent
// `lhal::v2::spi::BusHandle` + `lhal::v2::display::SpiPanelConfig`.
//
// Shares the underlying SPI host initialized by `Hal::SPI.acquire()` with
// other SPI peripherals (e.g. SD card) via ESP-IDF's `spi_device_acquire_bus`
// arbitration, embeds FreeRTOS completion sync (with `portYIELD_FROM_ISR()`),
// and falls back transparently to `PortableSpiDisplay` for software/remote SPI
// buses or custom command tables.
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

#include <esp_lcd_io_spi.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_vendor.h>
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

    lhal_if_v2_status_t begin(spi::BusHandle bus, const lhal::v2::display::SpiPanelConfig& cfg) noexcept
    {
        const bool valid_dc = (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0) || (cfg.dc_mode == spi::DcMode::Bit);
        if (!bus.valid() || !valid_dc || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Unset GPIO group / allocator come from the bus's resource domain
        // (see SpiPanelConfig::gpio); never from the default Hal.
        lhal::v2::display::detail::PanelResources resources;
        const lhal_if_v2_status_t rst = lhal::v2::display::detail::resolvePanelResources(bus, cfg, resources);
        if (rst != LHAL_IF_V2_OK) {
            return rst;
        }
        if ((cfg.pin_rst >= 0 || cfg.pin_bl >= 0) && resources.gpio == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        end();

        // Check whether `bus` is a local ESP-IDF hardware SPI host.
        // Software SPI, remote SPI, 9-bit D/C, or custom init_cmds fall back to PortableSpiDisplay.
        ::spi_host_device_t host = SPI2_HOST;
        bool use_esp_lcd         = false;
        if (cfg.dc_mode == spi::DcMode::Pin && cfg.init_cmds == nullptr &&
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
            auto pin = gg->tryGetPin(cfg.pin_rst);
            if (pin.has_value() && pin->setMode(types::gpio_mode_t::Output).has_value()) {
                (void)pin->write(false);
                lhal::v2::runtime::delayMs(10u);
                (void)pin->write(true);
                lhal::v2::runtime::delayMs(120u);
            }
        }
        _bl_active_high = cfg.bl_active_high;
        _has_bl         = false;
        if (cfg.pin_bl >= 0 && gg != nullptr) {
            auto pin = gg->tryGetPin(cfg.pin_bl);
            if (pin.has_value() && pin->setMode(types::gpio_mode_t::Output).has_value()) {
                _bl_pin = *pin;
                _has_bl = true;
                (void)_bl_pin.write(_bl_active_high);
            }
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
        if (esp_lcd_new_panel_io_spi(static_cast<esp_lcd_spi_bus_handle_t>(host), &io_cfg, &_io_handle) != ESP_OK) {
            end();
            return LHAL_IF_V2_IO_ERROR;
        }

        esp_lcd_panel_dev_config_t panel_cfg{};
        panel_cfg.reset_gpio_num = static_cast<decltype(panel_cfg.reset_gpio_num)>(-1);
        panel_cfg.rgb_ele_order  = cfg.bgr_order ? LCD_RGB_ELEMENT_ORDER_BGR : LCD_RGB_ELEMENT_ORDER_RGB;
        panel_cfg.bits_per_pixel = cfg.native_format->bits_per_pixel;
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
        ecfg.wait_done_cb         = &EspLcdSpiDisplay::waitDone;
        ecfg.set_brightness_cb    = _has_bl ? &EspLcdSpiDisplay::setBrightness : nullptr;
        ecfg.user_ctx             = this;

        const lhal_if_v2_status_t st = _esp_disp.begin(ecfg);
        if (st != LHAL_IF_V2_OK) {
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
        _has_bl = false;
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

    static lhal_if_v2_status_t setBrightness(void* user_ctx, uint16_t level) noexcept
    {
        auto* self = static_cast<EspLcdSpiDisplay*>(user_ctx);
        if (self == nullptr || !self->_has_bl) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const bool on = (level > 0u) ? self->_bl_active_high : !self->_bl_active_high;
        self->_bl_pin.write(on);
        return LHAL_IF_V2_OK;
    }

    Mode _mode = Mode::None;
    EspLcdDisplay _esp_disp{};
    lhal::v2::display::PortableSpiDisplay _portable{};
    esp_lcd_panel_io_handle_t _io_handle = nullptr;
    esp_lcd_panel_handle_t _panel_handle = nullptr;
    SemaphoreHandle_t _done_sem          = nullptr;
    gpio::Pin _bl_pin{};
    bool _has_bl         = false;
    bool _bl_active_high = true;
    bus::BusHandleToken _wire_token{};
    bool _wire_retained = false;
    std::shared_ptr<void> _resources_lifetime;  // the bus domain's resources, while held
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // defined(LHAL_V2_HAS_ESP_LCD_SPI_PANEL)
#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_LCD_SPI_DISPLAY_HPP_
