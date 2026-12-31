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
#include <lhal/v2/boards/board_support.hpp>
#include <lhal/v2/hal/hal_core.hpp>
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/setup_table.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#include <lhal/v2/variants/frameworks/picosdk/hal/display/pwm_backlight.hpp>

#include <cstdio>

namespace lhal::v2::boards::pimoroni {

/// Setup command table for the Pimoroni PicoSystem (240x240 ST7789).
/// Register values derived from the PicoSystem SDK (`hardware.cpp`
/// `_init_hardware()`). MADCTL and COLMOD come from the panel config, and
/// LCMCTRL (0xC0) stays at its reset default 0x2C, the value the SDK writes.
/// The SDK's MADCTL also sets MH (0x04), which changes only the refresh order.
/// Callers must send SWRESET (0x01) + 5 ms before this table and the panel
/// config (with INVON) + 115 ms -> SLPOUT (0x11) -> DISPON (0x29) afterwards;
/// some PicoSystem panels remain blank if reordered.
/// Format: `[param_len | (0x80 for 120 ms delay), cmd, params...]`, terminated by `0xFF`.
inline constexpr uint8_t kPicoSystemSetupCmds[] = {
    1u,    0x35u, 0x00u,                              // TEON
    5u,    0xB2u, 0x0Cu, 0x0Cu, 0x00u, 0x33u, 0x33u,  // FRMCTR2
    1u,    0x26u, 0x01u,                              // GAMSET
    1u,    0xB7u, 0x14u,                              // GCTRL
    1u,    0xBBu, 0x25u,                              // VCOMS
    1u,    0xC2u, 0x01u,                              // VDVVRHEN
    1u,    0xC3u, 0x12u,                              // VRHS
    1u,    0xC4u, 0x20u,                              // VDVS
    2u,    0xD0u, 0xA4u, 0xA1u,                       // PWRCTRL1
    1u,    0xC6u, 0x1Eu,                              // FRCTRL2
    14u,   0xE0u, 0xD0u, 0x04u, 0x0Du, 0x11u, 0x13u, 0x2Bu, 0x3Fu, 0x54u, 0x4Cu, 0x18u, 0x0Du, 0x0Bu, 0x1Fu, 0x23u, 14u,
    0xE1u, 0xD0u, 0x04u, 0x0Cu, 0x11u, 0x13u, 0x2Cu, 0x3Fu, 0x44u, 0x51u, 0x2Fu, 0x1Fu, 0x1Fu, 0x20u, 0x23u, 0xFFu,
};
// 0xC0: LCMCTRL inverts the MADCTL bits, 0xE4: scan direction.
static_assert(display::leavesPanelConfigAlone(kPicoSystemSetupCmds, 0xC0, 0xE4));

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

    result_t<void> begin()
    {
        auto& hal         = getDefaultHal();
        const auto status = detail::ensureDefaultLocalHalResult(hal);
        if (!status.has_value()) {
            if (hal_ == nullptr) {
                std::snprintf(last_error_, sizeof(last_error_), "%s", detail::localHalErrorText(status.error()));
            }
            return status;
        }
        return begin(hal);
    }

    result_t<void> begin(Hal& hal)
    {
        const auto status = detail::requireLocalHal(hal);
        if (!status.has_value()) {
            if (hal_ == nullptr) {
                std::snprintf(last_error_, sizeof(last_error_), "%s", detail::localHalErrorText(status.error()));
            }
            return status;
        }
        end();
        hal_             = &hal;
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, kBacklightFreqHz, true, 0u);
        if (bl_st != LHAL_IF_V2_OK) {
            end();
            std::snprintf(last_error_, sizeof(last_error_), "backlight.begin err=%d", static_cast<int>(bl_st));
            return make_unexpected(static_cast<error::error_t>(bl_st));
        }
        brightness_ = backlight_dev_.handle();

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
        if (brightness_.valid()) {
            (void)brightness_.setLevel(0u);
        }
        brightness_ = {};
        backlight_dev_.end();
        display_ = {};
        display_device_.end();
        (void)spi_bus_.close();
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
    bool panel_pins_used_ = false;
    bool buttons_ready_   = false;
    bus::OwnedBus<spi::BusHandle> spi_bus_{};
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
        auto spi = spi_bus_.acquire(hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi));
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }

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
        cfg.brightness           = brightness_;

        panel_pins_used_ = true;
        auto rc          = display_device_.attach(spi_bus_.handle(), cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "SpiDisplay.attach err=%d", static_cast<int>(rc));
            (void)spi_bus_.close();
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
            rc = display_device_.sendCommands(kPicoSystemSetupCmds);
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
            rc          = display_device_.attach(spi_bus_.handle(), cfg);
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
            (void)spi_bus_.close();
            return false;
        }
        (void)brightness_.setLevel(65535u);
        return true;
    }
};

}  // namespace lhal::v2::boards::pimoroni
