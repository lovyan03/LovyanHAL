// SPDX-License-Identifier: MIT
//
// ESP32-2432S028R (Cheap Yellow Display / CYD) board definition.
// Classic ESP32 (no PSRAM), 240x320 SPI panel (ILI9341 or ST7789) on SPI2,
// XPT2046 resistive touch on SPI3.
#pragma once

#if !defined(LHAL_V2_SELECTED_VARIANT_SPI)
#error "Include the v2 entry header of the library before this board header"
#elif !defined(CONFIG_IDF_TARGET_ESP32) || !CONFIG_IDF_TARGET_ESP32
#error "Esp32_2432S028 requires classic ESP32 (ESP-IDF or Arduino-ESP32)"
#endif

#include <lhal/v2/boards/board.hpp>
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/drivers/display/st7789.hpp>
#include <lhal/v2/hal/hal_core.hpp>
#include <lhal/v2/drivers/touch/xpt2046.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>

#include <cstdio>
#include <optional>

namespace lhal::v2::boards::cyd {

/// ESP32-2432S028R (Cheap Yellow Display): 240x320 upright portrait panel + XPT2046 touch.
///
/// Unit-to-unit differences are configured via `Config`:
/// - Panel controller (`Config::panel`): units ship with either ILI9341 or ST7789.
///   `Panel::Auto` probes RDDID (0x04) over MISO (GPIO12) before init (ST7789 only when
///   ID1 == 0x85; otherwise ILI9341). Set `Panel::Ili9341` or `Panel::St7789` to skip probing.
/// - Colors (`invert_color`, `bgr_order`): optional overrides for `INVON` (0x21) and the
///   `MADCTL` BGR bit (bit 3). When unset, `panelDefaults(detectedPanel())` is used
///   (ILI9341: BGR=true, invert=false; ST7789: BGR=false, invert=false because ST7789V
///   LCMCTRL 0xC0 defaults to 0x2C with XBGR=1/XMX=1 inverting MADCTL RGB and MX).
/// - Touch calibration (`raw_left`, `raw_right`, `raw_top`, `raw_bottom`, `swap_xy`):
///   touch the four screen edges and call `rawTouch().readRawPoint(rx, ry, pressed)` to read
///   the 12-bit medians at left/right/top/bottom, then pass those four values in `Config`.
class Esp32_2432S028 final : public BoardDevices {
public:
    enum class Panel : uint8_t { Auto = 0u, Ili9341 = 1u, St7789 = 2u };

    struct PanelDefaults {
        bool bgr_order     = true;   ///< MADCTL BGR bit (bit 3)
        bool invert_color  = false;  ///< Send INVON (0x21) instead of INVOFF (0x20)
        uint32_t transform = LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X;
    };

    /// Per-panel MADCTL/inversion defaults against IC post-SWRESET register state
    /// (scan direction registers ILI9341 0xB6 and ST7789 0xE4/0xC0 are left at reset defaults).
    /// On ST7789V, LCMCTRL (0xC0) resets to 0x2C (XBGR=1, XMX=1), which XOR-inverts MADCTL RGB
    /// and MX, so MADCTL RGB=0 (`bgr_order=false`) and `TRANSFORM_NONE` match a BGR panel upright.
    static constexpr PanelDefaults panelDefaults(Panel panel) noexcept
    {
        if (panel == Panel::St7789) {
            return PanelDefaults{false, false, LHAL_IF_V2_DISPLAY_TRANSFORM_NONE};
        }
        return PanelDefaults{true, false, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X};
    }

    struct Config {
        Panel panel = Panel::Auto;
        /// Override INVON (0x21); unset uses `panelDefaults(detectedPanel()).invert_color`.
        std::optional<bool> invert_color{};
        /// Override MADCTL BGR bit (bit 3); unset uses `panelDefaults(detectedPanel()).bgr_order`.
        std::optional<bool> bgr_order{};
        int32_t raw_left   = 3700;
        int32_t raw_right  = 200;
        int32_t raw_top    = 200;
        int32_t raw_bottom = 3700;
        bool swap_xy       = false;
    };

    static constexpr uint16_t kScreenW       = 240u;
    static constexpr uint16_t kScreenH       = 320u;
    static constexpr uint32_t kDisplayFreqHz = 40000000u;
    static constexpr uint32_t kProbeFreqHz   = 4000000u;
    static constexpr uint32_t kTouchFreqHz   = 2000000u;

    // Display on SPI2 (HSPI), no hardware reset pin.
    // GPIO12 is a strapping pin (MTDI): keep as input without pull-up.
    static constexpr types::gpio_number_t kPinLcdSclk = 14;
    static constexpr types::gpio_number_t kPinLcdMosi = 13;
    static constexpr types::gpio_number_t kPinLcdMiso = 12;
    static constexpr types::gpio_number_t kPinLcdCs   = 15;
    static constexpr types::gpio_number_t kPinLcdDc   = 2;
    static constexpr types::gpio_number_t kPinBl      = 21;  // Active-high

    // XPT2046 resistive touch on SPI3 (VSPI); GPIO 39 and 36 are input-only.
    static constexpr types::gpio_number_t kPinTouchSclk = 25;
    static constexpr types::gpio_number_t kPinTouchMosi = 32;
    static constexpr types::gpio_number_t kPinTouchMiso = 39;
    static constexpr types::gpio_number_t kPinTouchCs   = 33;
    static constexpr types::gpio_number_t kPinTouchIrq  = 36;  // Active-low

    Esp32_2432S028()                                 = default;
    Esp32_2432S028(const Esp32_2432S028&)            = delete;
    Esp32_2432S028& operator=(const Esp32_2432S028&) = delete;
    ~Esp32_2432S028()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "ESP32-2432S028R (CYD)";
    }

    /// Resolved panel controller after `begin()` (`Panel::Auto` when not started).
    Panel detectedPanel() const noexcept
    {
        return detected_panel_;
    }

    drivers::touch::Xpt2046Touch& rawTouch() noexcept
    {
        return touch_;
    }

    const drivers::touch::Xpt2046Touch& rawTouch() const noexcept
    {
        return touch_;
    }

    result_t<void> begin(Hal& hal = getDefaultHal())
    {
        return begin(hal, Config{});
    }

    result_t<void> begin(Hal& hal, const Config& cfg)
    {
        end();
        hal_              = &hal;
        cfg_              = cfg;
        const auto status = hal.begin();
        if (!status.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "Hal.begin err=%d", static_cast<int>(status.error()));
            hal_ = nullptr;
            return status;
        }
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, true, 0u);
        if (bl_st != LHAL_IF_V2_OK) {
            end();
            std::snprintf(last_error_, sizeof(last_error_), "backlight.begin err=%d", static_cast<int>(bl_st));
            return make_unexpected(static_cast<error::error_t>(bl_st));
        }
        brightness_ = backlight_dev_.handle();

        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            display_ = display_device_.handle();
        }
        touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        return {};
    }

    void end() noexcept
    {
        if (brightness_.valid()) {
            (void)brightness_.setLevel(0u);
        }
        brightness_ = {};
        backlight_dev_.end();
        touch_handle_ = {};
        touch_.end();
        touch_irq_ok_ = false;
        display_      = {};
        display_device_.end();
        // A bus that another user still holds stays open and keeps its MISO.
        const bool lcd_closed = hal_ != nullptr && lcd_spi_owned_ && hal_->SPI.close(lcd_spi_bus_).has_value();
        lcd_spi_owned_        = false;
        lcd_spi_bus_          = {};
        if (hal_ != nullptr && touch_spi_owned_) {
            (void)hal_->SPI.close(touch_spi_bus_);
        }
        touch_spi_owned_ = false;
        touch_spi_bus_   = {};
        if (hal_ != nullptr) {
            // Restore only pins configured by this instance; leave backlight driven low.
            if (lcd_pins_used_) {
                releaseLcdPins(*hal_, lcd_closed);
            }
            if (touch_pins_used_) {
                releaseTouchPins(*hal_);
            }
        }
        lcd_pins_used_   = false;
        touch_pins_used_ = false;
        detected_panel_  = Panel::Auto;
        hal_             = nullptr;
        board_id_        = kBoardIdUnknown;
        pmic_kind_       = PmicKind::Unknown;
        panel_kind_      = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    static bool readTouchIrqActive(void* ctx) noexcept
    {
        return !static_cast<Esp32_2432S028*>(ctx)->touch_irq_.read();
    }

    static void releaseLcdPins(Hal& hal, bool release_miso) noexcept
    {
        for (const types::gpio_number_t p : {kPinLcdCs, kPinLcdDc}) {
            auto pin = hal.Gpio.tryGetPin(p);
            if (pin.has_value()) {
                (void)pin->setMode(types::gpio_mode_t::Input);
            }
        }
        if (release_miso) {
            auto miso = hal.Gpio.tryGetPin(kPinLcdMiso);
            if (miso.has_value()) {
                (void)miso->setMode(types::gpio_mode_t::Input);
            }
        }
    }

    static void releaseTouchPins(Hal& hal) noexcept
    {
        auto pin = hal.Gpio.tryGetPin(kPinTouchCs);
        if (pin.has_value()) {
            (void)pin->setMode(types::gpio_mode_t::Input);
        }
    }

    static Panel probePanel(spi::BusHandle bus) noexcept
    {
        // Single Access closed before display init; read 4 bytes and shift by 1 dummy bit.
        const auto probe_cfg = spi::MasterAccessConfig{}
                                   .setupWithPinDc(kPinLcdDc)
                                   .setPinCs(kPinLcdCs)
                                   .setFreq(kProbeFreqHz)
                                   .setSpiMode(spi::Mode::Mode0)
                                   .setReadDummyCycles(0u);
        uint8_t raw[4]{};
        spi::MasterAccessor dev{bus, probe_cfg};
        const auto res = dev.readCommandData(0x04u, data::DataSpan{raw, sizeof(raw)});
        if (res.has_value() && res.value() == sizeof(raw) && drivers::display::isSt7789Rddid(raw)) {
            return Panel::St7789;
        }
        return Panel::Ili9341;
    }

    Hal* hal_ = nullptr;
    Config cfg_{};
    Panel detected_panel_ = Panel::Auto;
    bool lcd_spi_owned_   = false;
    bool touch_spi_owned_ = false;
    bool lcd_pins_used_   = false;
    bool touch_pins_used_ = false;
    bool touch_irq_ok_    = false;
    spi::BusHandle lcd_spi_bus_{};
    spi::BusHandle touch_spi_bus_{};
    gpio::Pin touch_irq_{};
    display::GpioBacklight backlight_dev_{};
    display::PortableSpiDisplay display_device_{};
    drivers::touch::Xpt2046Touch touch_{};

    bool initDisplay(Hal& hal)
    {
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinLcdSclk).setPinMosi(kPinLcdMosi).setPinMiso(kPinLcdMiso),
            lcd_spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "LCD SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        lcd_spi_bus_   = spi.value();
        lcd_pins_used_ = true;

        detected_panel_      = (cfg_.panel == Panel::Auto) ? probePanel(lcd_spi_bus_) : cfg_.panel;
        const auto panel_def = panelDefaults(detected_panel_);

        auto pcfg                 = display::SpiPanelConfig::withDcPin(kPinLcdDc, kScreenW, kScreenH);
        pcfg.pin_cs               = kPinLcdCs;
        pcfg.freq_hz              = kDisplayFreqHz;
        pcfg.spi_mode             = 0u;
        pcfg.bgr_order            = cfg_.bgr_order.value_or(panel_def.bgr_order);
        pcfg.invert_color         = cfg_.invert_color.value_or(panel_def.invert_color);
        pcfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        pcfg.temp_alloc_max_bytes = 0u;
        pcfg.window_cache         = display::WindowCache::PerAxis;
        pcfg.brightness           = brightness_;

        auto rc = display_device_.attach(lcd_spi_bus_, pcfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "SpiDisplay.attach err=%d", static_cast<int>(rc));
            const bool closed = lcd_spi_owned_ && hal.SPI.close(lcd_spi_bus_).has_value();
            lcd_spi_owned_    = false;
            lcd_spi_bus_      = {};
            releaseLcdPins(hal, closed);
            lcd_pins_used_  = false;
            detected_panel_ = Panel::Auto;
            return false;
        }

        // Scan direction (ILI9341 0xB6 GS/SS, ST7789 0xE4 GS / 0xC0 LCMCTRL) is never written;
        // we rely on IC post-SWRESET defaults, so SWRESET must not be omitted. Orientation bits
        // from other libraries' init sequences are only valid paired with their scan registers —
        // do not copy MADCTL values out of context.
        rc = display_device_.softwareReset();
        if (rc == LHAL_IF_V2_OK) {
            runtime::delayMs(150u);
            rc = display_device_.setSleep(false);
        }
        if (rc == LHAL_IF_V2_OK) {
            runtime::delayMs(120u);
            const auto h      = display_device_.handle();
            const auto* xform = h.extTransform();
            rc                = (xform != nullptr && xform->set_transform != nullptr)
                                    ? xform->set_transform(h.raw.ctx, h.raw.token, panel_def.transform)
                                    : LHAL_IF_V2_UNSUPPORTED;
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.applyConfig();
        }
        if (rc == LHAL_IF_V2_OK) {
            const lhal_if_v2_image_rect_t full{0, 0, kScreenW, kScreenH};
            rc = display_device_.handle().fillRect(full, 0x0000u);
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.handle().flush();
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.setDisplayEnabled(true);
        }
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "CYD panel init err=%d", static_cast<int>(rc));
            display_device_.end();
            const bool closed = lcd_spi_owned_ && hal.SPI.close(lcd_spi_bus_).has_value();
            lcd_spi_owned_    = false;
            lcd_spi_bus_      = {};
            releaseLcdPins(hal, closed);
            lcd_pins_used_  = false;
            detected_panel_ = Panel::Auto;
            return false;
        }
        runtime::delayMs(20u);
        (void)brightness_.setLevel(65535u);
        return true;
    }

    bool initTouch(Hal& hal)
    {
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinTouchSclk).setPinMosi(kPinTouchMosi).setPinMiso(kPinTouchMiso),
            touch_spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "Touch SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        touch_spi_bus_   = spi.value();
        touch_pins_used_ = true;

        auto irq = hal.Gpio.tryGetPin(kPinTouchIrq);
        if (irq.has_value()) {
            touch_irq_    = irq.value();
            touch_irq_ok_ = touch_irq_.setMode(types::gpio_mode_t::Input).has_value();
        }

        drivers::touch::Xpt2046Config tcfg{};
        tcfg.pin_cs          = kPinTouchCs;
        tcfg.freq_hz         = kTouchFreqHz;
        tcfg.width           = kScreenW;
        tcfg.height          = kScreenH;
        tcfg.raw_left        = cfg_.raw_left;
        tcfg.raw_right       = cfg_.raw_right;
        tcfg.raw_top         = cfg_.raw_top;
        tcfg.raw_bottom      = cfg_.raw_bottom;
        tcfg.swap_xy         = cfg_.swap_xy;
        tcfg.read_irq_active = touch_irq_ok_ ? &readTouchIrqActive : nullptr;
        tcfg.gpio_ctx        = this;
        const auto rc        = touch_.begin(touch_spi_bus_, tcfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Xpt2046Touch.begin err=%d", static_cast<int>(rc));
            if (touch_spi_owned_) {
                (void)hal.SPI.close(touch_spi_bus_);
                touch_spi_owned_ = false;
                touch_spi_bus_   = {};
            }
            releaseTouchPins(hal);
            touch_pins_used_ = false;
            touch_irq_ok_    = false;
            return false;
        }
        touch_handle_ = touch_.handle();
        return true;
    }
};

}  // namespace lhal::v2::boards::cyd
