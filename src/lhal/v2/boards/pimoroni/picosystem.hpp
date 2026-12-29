// SPDX-License-Identifier: MIT
//
// Pimoroni PicoSystem board definition (standalone Pico SDK only).
// 240x240 ST7789 panel on SPI0 + 8 GPIO buttons (active-low, internal pull-up).
#pragma once

#if !defined(LHAL_FRAMEWORK_HAS_PICOSDK)
#error "Include the v2 entry header of the library before this board header"
#elif !LHAL_FRAMEWORK_HAS_PICOSDK || (defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO)
#error "PicoSystem requires standalone Pico SDK (arduino-pico SPI only supports default pins)"
#endif

#include <lhal/v2/boards/board.hpp>
#include <lhal/v2/hal/hal_core.hpp>
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/panels/st7789.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#include <lhal/v2/variants/frameworks/picosdk/hal/display/pwm_backlight.hpp>

#include <cstdio>

namespace lhal::v2::boards::pimoroni {

/// Pimoroni PicoSystem (RP2040, 240x240 ST7789, D-pad + A/B/X/Y buttons).
/// Requests 62.5 MHz SPI; actual clock depends on clk_peri (RP2040 default
/// 125 MHz yields up to 62.5 MHz). System clocks are left untouched.
class PicoSystem final : public BoardDevices {
public:
    enum Button : uint8_t {
        BtnUp    = 1u << 0,
        BtnDown  = 1u << 1,
        BtnLeft  = 1u << 2,
        BtnRight = 1u << 3,
        BtnA     = 1u << 4,
        BtnB     = 1u << 5,
        BtnX     = 1u << 6,
        BtnY     = 1u << 7,
    };

    static constexpr uint16_t kScreenW         = 240u;
    static constexpr uint16_t kScreenH         = 240u;
    static constexpr uint32_t kDisplayFreqHz   = 62500000u;
    static constexpr uint32_t kSetupFreqHz     = 8000000u;  // as the PicoSystem SDK sets the panel up
    static constexpr uint32_t kBacklightFreqHz = 20000u;

    static constexpr types::gpio_number_t kPinSclk = 6;
    static constexpr types::gpio_number_t kPinMosi = 7;
    static constexpr types::gpio_number_t kPinCs   = 5;
    static constexpr types::gpio_number_t kPinDc   = 9;
    static constexpr types::gpio_number_t kPinRst  = 4;
    static constexpr types::gpio_number_t kPinBl   = 12;

    static constexpr types::gpio_number_t kPinBtnY     = 16;
    static constexpr types::gpio_number_t kPinBtnX     = 17;
    static constexpr types::gpio_number_t kPinBtnA     = 18;
    static constexpr types::gpio_number_t kPinBtnB     = 19;
    static constexpr types::gpio_number_t kPinBtnDown  = 20;
    static constexpr types::gpio_number_t kPinBtnRight = 21;
    static constexpr types::gpio_number_t kPinBtnLeft  = 22;
    static constexpr types::gpio_number_t kPinBtnUp    = 23;

    PicoSystem()                             = default;
    PicoSystem(const PicoSystem&)            = delete;
    PicoSystem& operator=(const PicoSystem&) = delete;
    ~PicoSystem()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "Pimoroni PicoSystem";
    }

    /// Returns a bitmask of `Button` flags currently pressed (active-low inputs).
    uint8_t readButtons() const noexcept
    {
        if (!buttons_ready_) {
            return 0u;
        }
        uint8_t mask = 0u;
        for (size_t i = 0u; i < 8u; ++i) {
            if (!btn_pins_[i].read()) {
                mask = static_cast<uint8_t>(mask | (1u << i));
            }
        }
        return mask;
    }

    result_t<void> begin(Hal& hal = getDefaultHal())
    {
        end();
        hal_              = &hal;
        const auto status = hal.begin();
        if (!status.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "Hal.begin err=%d", static_cast<int>(status.error()));
            hal_ = nullptr;
            return status;
        }
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, kBacklightFreqHz, true, 0u);
        if (bl_st != LHAL_IF_V2_OK) {
            end();
            std::snprintf(last_error_, sizeof(last_error_), "backlight.begin err=%d", static_cast<int>(bl_st));
            return make_unexpected(static_cast<error::error_t>(bl_st));
        }
        backlight_ = backlight_dev_.handle();

        initButtons(hal);
        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            display_ = display_device_.handle();
        }
        touch_state_ = SlotState::NotStarted;
        return {};
    }

    void end() noexcept
    {
        if (backlight_.valid()) {
            (void)backlight_.setLevel(0u);
        }
        backlight_ = {};
        backlight_dev_.end();
        display_ = {};
        display_device_.end();
        if (hal_ != nullptr && spi_owned_) {
            (void)hal_->SPI.close(spi_bus_);
        }
        spi_owned_ = false;
        spi_bus_   = {};
        if (hal_ != nullptr) {
            // Only pins that this object has set up: when the SPI bus was
            // taken, they may belong to its other user. The backlight pin
            // stays driven off: floating, it could glow.
            if (panel_pins_used_) {
                for (const types::gpio_number_t p : {kPinRst, kPinCs, kPinDc}) {
                    auto pin = hal_->Gpio.tryGetPin(p);
                    if (pin.has_value()) {
                        (void)pin->setMode(types::gpio_mode_t::Input);
                    }
                }
            }
            if (buttons_ready_) {
                for (auto& pin : btn_pins_) {
                    (void)pin.setMode(types::gpio_mode_t::Input);
                }
            }
        }
        buttons_ready_   = false;
        panel_pins_used_ = false;
        hal_             = nullptr;
        board_id_        = kBoardIdUnknown;
        pmic_kind_       = PmicKind::Unknown;
        panel_kind_      = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    static constexpr types::gpio_number_t kButtonPins[8] = {
        kPinBtnUp, kPinBtnDown, kPinBtnLeft, kPinBtnRight, kPinBtnA, kPinBtnB, kPinBtnX, kPinBtnY,
    };

    Hal* hal_             = nullptr;
    bool spi_owned_       = false;
    bool panel_pins_used_ = false;
    bool buttons_ready_   = false;
    spi::BusHandle spi_bus_{};
    gpio::Pin btn_pins_[8]{};
    variants::frameworks::picosdk::display::PwmBacklight backlight_dev_{};
    display::PortableSpiDisplay display_device_{};

    void initButtons(Hal& hal) noexcept
    {
        bool ok = true;
        for (size_t i = 0u; i < 8u; ++i) {
            auto pin = hal.Gpio.tryGetPin(kButtonPins[i]);
            if (!pin.has_value() || !pin->setMode(types::gpio_mode_t::InputPullup).has_value()) {
                ok = false;
                break;
            }
            btn_pins_[i] = *pin;
        }
        buttons_ready_ = ok;
    }

    bool initDisplay(Hal& hal)
    {
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        spi_bus_ = spi.value();

        auto cfg                 = display::SpiPanelConfig::withDcPin(kPinDc, kScreenW, kScreenH);
        cfg.pin_cs               = kPinCs;
        cfg.pin_rst              = kPinRst;
        cfg.freq_hz              = kSetupFreqHz;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = false;
        cfg.invert_color         = true;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        cfg.window_cache         = display::WindowCache::PerAxis;
        cfg.backlight            = backlight_;

        panel_pins_used_ = true;
        auto rc          = display_device_.attach(spi_bus_, cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "SpiDisplay.attach err=%d", static_cast<int>(rc));
            if (spi_owned_) {
                (void)hal.SPI.close(spi_bus_);
                spi_owned_ = false;
                spi_bus_   = {};
            }
            return false;
        }
        // Sequence from PicoSystem SDK hardware.cpp _init_hardware() (some panels stay
        // blank if reordered): RST low 100 ms -> SWRESET + 5 ms -> setup table ->
        // panel config (INVON last) + 115 ms -> SLPOUT -> DISPON -> clear black -> backlight on.
        rc = display_device_.hardwareReset(100u, 0u);
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.softwareReset();
        }
        if (rc == LHAL_IF_V2_OK) {
            runtime::delayMs(5u);
            rc = display_device_.sendCommands(display::panels::st7789::kPicoSystemSetupCmds);
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.applyConfig();
        }
        if (rc == LHAL_IF_V2_OK) {
            runtime::delayMs(115u);
            rc = display_device_.setSleep(false);
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.setDisplayEnabled(true);
        }
        if (rc == LHAL_IF_V2_OK) {
            // attach() sends nothing to the panel: only the clock changes.
            cfg.freq_hz = kDisplayFreqHz;
            rc          = display_device_.attach(spi_bus_, cfg);
        }
        if (rc == LHAL_IF_V2_OK) {
            const lhal_if_v2_image_rect_t full{0, 0, kScreenW, kScreenH};
            rc = display_device_.handle().fillRect(full, 0x0000u);
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.handle().flush();
        }
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "ST7789 init err=%d", static_cast<int>(rc));
            display_device_.end();
            if (spi_owned_) {
                (void)hal.SPI.close(spi_bus_);
                spi_owned_ = false;
                spi_bus_   = {};
            }
            return false;
        }
        (void)backlight_.setLevel(65535u);
        return true;
    }
};

}  // namespace lhal::v2::boards::pimoroni
