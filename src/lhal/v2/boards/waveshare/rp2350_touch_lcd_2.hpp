// SPDX-License-Identifier: MIT
//
// Waveshare RP2350-Touch-LCD-2 board definition (standalone Pico SDK only).
// 240x320 ST7789T3 IPS panel on SPI0 + CST816D touch on I2C (shared RST).
#pragma once

#if !defined(LHAL_FRAMEWORK_HAS_PICOSDK)
#error "Include the v2 entry header of the library before this board header"
#elif !LHAL_FRAMEWORK_HAS_PICOSDK || (defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO)
#error "Rp2350TouchLcd2 requires standalone Pico SDK (arduino-pico SPI only supports default pins)"
#endif

#include <lhal/v2/boards/board.hpp>
#include <lhal/v2/hal/hal_core.hpp>
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/setup_table.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/drivers/touch/cst820.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#include <lhal/v2/variants/frameworks/picosdk/hal/display/pwm_backlight.hpp>

#include <hardware/gpio.h>

#include <cstdio>

namespace lhal::v2::boards::waveshare {

/// Setup command table for the Waveshare RP2350-Touch-LCD-2 (240x320 ST7789T3).
/// Register values derived from Waveshare's LCD_2in.c demo (vendor command-set
/// unlock, power/gamma configuration, and lock followed by a 120 ms delay).
/// Callers issue hardware reset, SLPOUT (0x11), the panel config (COLMOD,
/// MADCTL, INVON), and DISPON (0x29) explicitly around this table.
/// Format: `[param_len | (0x80 for 120 ms delay), cmd, params...]`, terminated by `0xFF`.
inline constexpr uint8_t kRp2350TouchLcd2SetupCmds[] = {
    1u,    0xF0u, 0xC3u,  // Command set control unlock
    1u,    0xF0u, 0x96u, 1u,    0xB4u, 0x01u, 1u,    0xB7u, 0xC6u, 2u,    0xC0u, 0x80u, 0x45u, 1u,
    0xC1u, 0x13u, 1u,    0xC2u, 0xA7u, 1u,    0xC5u, 0x0Au, 8u,    0xE8u, 0x40u, 0x8Au, 0x00u, 0x00u,
    0x29u, 0x19u, 0xA5u, 0x33u, 14u,   0xE0u, 0xD0u, 0x08u, 0x0Fu, 0x06u, 0x06u, 0x33u, 0x30u, 0x33u,
    0x47u, 0x17u, 0x13u, 0x13u, 0x2Bu, 0x31u, 14u,   0xE1u, 0xD0u, 0x0Au, 0x11u, 0x0Bu, 0x09u, 0x07u,
    0x2Fu, 0x33u, 0x47u, 0x38u, 0x15u, 0x16u, 0x2Cu, 0x32u, 1u,    0xF0u, 0x3Cu,  // Command set control lock
    0x81u, 0xF0u, 0x69u,                                                          // Lock + 120 ms settle delay
    0xFFu,
};
// 0xE4: scan direction. 0xC0 is allowed: with two parameters behind the 0xF0 unlock,
// it is not the one-parameter LCMCTRL of the ST7789V.
static_assert(display::leavesPanelConfigAlone(kRp2350TouchLcd2SetupCmds, 0xE4));

/// Waveshare RP2350-Touch-LCD-2 (RP2350A, 240x320 ST7789T3, CST816D touch).
/// Requests 62.5 MHz SPI; actual clock depends on clk_peri (37.5 MHz at the
/// RP2350 default 150 MHz). System clocks are left untouched.
///
/// begin() sets the display transform MIRROR_X: the panel is mounted so that
/// portrait needs it to match the touch coordinates. Take it into account
/// when setting another transform.
class Rp2350TouchLcd2 final : public BoardDevices {
public:
    static constexpr uint16_t kScreenW         = 240u;
    static constexpr uint16_t kScreenH         = 320u;
    static constexpr uint32_t kDisplayFreqHz   = 62500000u;
    static constexpr uint32_t kBacklightFreqHz = 20000u;
    static constexpr uint32_t kTouchFreqHz     = 400000u;
    static constexpr uint8_t kAddrTouch        = 0x15u;

    static constexpr types::gpio_number_t kPinSclk     = 18;
    static constexpr types::gpio_number_t kPinMosi     = 19;
    static constexpr types::gpio_number_t kPinCs       = 17;
    static constexpr types::gpio_number_t kPinDc       = 16;
    static constexpr types::gpio_number_t kPinRst      = 20;  // Shared with touch
    static constexpr types::gpio_number_t kPinBl       = 15;
    static constexpr types::gpio_number_t kPinTouchSda = 12;
    static constexpr types::gpio_number_t kPinTouchScl = 13;
    static constexpr types::gpio_number_t kPinTouchInt = 29;

    Rp2350TouchLcd2()                                  = default;
    Rp2350TouchLcd2(const Rp2350TouchLcd2&)            = delete;
    Rp2350TouchLcd2& operator=(const Rp2350TouchLcd2&) = delete;
    ~Rp2350TouchLcd2()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "Waveshare RP2350-Touch-LCD-2";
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
        brightness_ = backlight_dev_.handle();

        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            display_ = display_device_.handle();
        }
        // Touch shares RST with the panel: bring it up only after panel reset,
        // without pulsing RST again. Touch failure leaves the display usable.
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
        display_ = {};
        display_device_.end();
        if (hal_ != nullptr && spi_owned_) {
            (void)hal_->SPI.close(spi_bus_);
        }
        spi_owned_ = false;
        spi_bus_   = {};
        if (hal_ != nullptr && i2c_owned_) {
            (void)hal_->I2C.close(i2c_bus_);
        }
        i2c_owned_ = false;
        i2c_bus_   = {};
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
        }
        panel_pins_used_ = false;
        hal_             = nullptr;
        board_id_        = kBoardIdUnknown;
        pmic_kind_       = PmicKind::Unknown;
        panel_kind_      = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    Hal* hal_             = nullptr;
    bool spi_owned_       = false;
    bool panel_pins_used_ = false;
    bool i2c_owned_       = false;
    spi::BusHandle spi_bus_{};
    i2c::BusHandle i2c_bus_{};
    variants::frameworks::picosdk::display::PwmBacklight backlight_dev_{};
    display::PortableSpiDisplay display_device_{};
    drivers::touch::Cst820Touch touch_{};

    bool initDisplay(Hal& hal)
    {
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        spi_bus_ = spi.value();
        // Pad settings of Waveshare's demo for the 62.5 MHz clock.
        for (const types::gpio_number_t p : {kPinSclk, kPinMosi}) {
            ::gpio_set_slew_rate(static_cast<unsigned int>(p), GPIO_SLEW_RATE_FAST);
            ::gpio_set_drive_strength(static_cast<unsigned int>(p), GPIO_DRIVE_STRENGTH_8MA);
        }
        ::gpio_set_slew_rate(static_cast<unsigned int>(kPinDc), GPIO_SLEW_RATE_FAST);

        auto cfg                 = display::SpiPanelConfig::withDcPin(kPinDc, kScreenW, kScreenH);
        cfg.pin_cs               = kPinCs;
        cfg.pin_rst              = kPinRst;
        cfg.freq_hz              = kDisplayFreqHz;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = true;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        cfg.window_cache         = display::WindowCache::PerAxis;
        cfg.brightness           = brightness_;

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
        // Hardware reset matching Waveshare LCD_2in.c: HIGH 10 ms -> LOW 20 ms -> HIGH 120 ms.
        runtime::delayMs(10u);
        rc = display_device_.hardwareReset(20u, 120u);
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.setSleep(false);
        }
        if (rc == LHAL_IF_V2_OK) {
            runtime::delayMs(120u);
            // Upright portrait requires MX so panel columns align with CST816D x.
            const auto h      = display_device_.handle();
            const auto* xform = h.extTransform();
            rc                = (xform != nullptr && xform->set_transform != nullptr)
                                    ? xform->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X)
                                    : LHAL_IF_V2_UNSUPPORTED;
        }
        if (rc == LHAL_IF_V2_OK) {
            rc = display_device_.sendCommands(kRp2350TouchLcd2SetupCmds);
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
            std::snprintf(last_error_, sizeof(last_error_), "ST7789T3 init err=%d", static_cast<int>(rc));
            display_device_.end();
            if (spi_owned_) {
                (void)hal.SPI.close(spi_bus_);
                spi_owned_ = false;
                spi_bus_   = {};
            }
            return false;
        }
        (void)brightness_.setLevel(65535u);
        return true;
    }

    bool initTouch(Hal& hal)
    {
        auto tp_int = hal.Gpio.tryGetPin(kPinTouchInt);
        if (tp_int.has_value()) {
            (void)tp_int->setMode(types::gpio_mode_t::Input);
        }
        auto i2c = bus::detail::PoolBusAcquisition::acquireOpen(
            hal.I2C, i2c::BusConfig{}.setPinSda(kPinTouchSda).setPinScl(kPinTouchScl), i2c_owned_);
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return false;
        }
        i2c_bus_ = i2c.value();

        i2c::MasterAccessor dev{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(kAddrTouch).setFreq(kTouchFreqHz)};
        bool found = false;
        for (int attempt = 0; attempt < 3 && !found; ++attempt) {
            if (attempt > 0) {
                runtime::delayMs(10u);
            }
            if (dev.probe().has_value()) {
                found = true;
            }
        }
        if (!found) {
            std::snprintf(last_error_, sizeof(last_error_), "CST816D probe failed");
            if (i2c_owned_) {
                (void)hal.I2C.close(i2c_bus_);
                i2c_owned_ = false;
                i2c_bus_   = {};
            }
            return false;
        }

        drivers::touch::Cst820Config cfg{};
        cfg.i2c_addr         = kAddrTouch;
        cfg.freq_hz          = kTouchFreqHz;
        cfg.lock_wait_us     = 50000u;
        cfg.min_x            = 0;
        cfg.max_x            = kScreenW - 1;
        cfg.min_y            = 0;
        cfg.max_y            = kScreenH - 1;
        cfg.allow_sleep_nack = true;
        cfg.pulse_reset      = nullptr;  // Shared RST already pulsed by initDisplay().
        const auto rc        = touch_.begin(i2c_bus_, cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Cst820Touch.begin err=%d", static_cast<int>(rc));
            if (i2c_owned_) {
                (void)hal.I2C.close(i2c_bus_);
                i2c_owned_ = false;
                i2c_bus_   = {};
            }
            return false;
        }
        // CST816D: no auto sleep, or it would not answer until touched and the
        // start of a short touch could be lost.
        (void)dev.writeRegister8(0xFEu, 0x01u);
        touch_handle_ = touch_.handle();
        return true;
    }
};

}  // namespace lhal::v2::boards::waveshare
