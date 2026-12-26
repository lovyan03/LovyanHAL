// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/hal/input/touch_ft5x06.hpp>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdio>

namespace lhal::v2::boards::m5stack {

class Core2 final : public BoardDevices {
public:
    Core2()                        = default;
    Core2(const Core2&)            = delete;
    Core2& operator=(const Core2&) = delete;
    ~Core2()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5Stack Core2";
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        return probeIds(hal, 21, 22, 400000, {{0x34, 0x03, 0x03}});
    }

    result_t<void> begin(Hal& hal = getDefaultHal())
    {
        end();
        hal_              = &hal;
        const auto status = hal.begin();
        if (!status.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "Hal.begin err=%d", static_cast<int>(status.error()));
            return status;
        }
        const auto power = initCore2PowerAndReset(hal);
        if (!power.has_value()) return power;
        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) display_ = display_device_.handle();
        // FT6336U vendor ID reads stabilize after the display has initialized.
        touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        return {};
    }

    void end() noexcept
    {
        touch_handle_ = {};
        display_      = {};
        touch_.end();
        touch_int_ok_ = false;
        display_device_.end();
        if (hal_ && spi_owned_) (void)hal_->SPI.close(spi_bus_);
        spi_owned_ = false;
        spi_bus_   = {};
        if (hal_ && i2c_owned_) (void)hal_->I2C.close(i2c_bus_);
        i2c_owned_   = false;
        i2c_bus_     = {};
        hal_         = nullptr;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    Hal* hal_       = nullptr;
    bool spi_owned_ = false;
    bool i2c_owned_ = false;

    static constexpr int kScreenW = 320;
    static constexpr int kScreenH = 240;
    i2c::BusHandle i2c_bus_{};
    input::Ft5x06Touch touch_{};
    gpio::Pin touch_int_{};
    bool touch_int_ok_ = false;
    spi::BusHandle spi_bus_{};
    display::PortableSpiDisplay display_device_{};

    result_t<void> initCore2PowerAndReset(Hal& hal)
    {
        auto i2c =
            bus::detail::PoolBusAcquisition::acquire(hal.I2C, i2c::BusConfig{}.setPinSda(21).setPinScl(22), i2c_owned_);
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }
        i2c_bus_ = i2c.value();

        // Deselect TF/SD card CS (GPIO 4)
        auto sd_cs = hal.Gpio.tryGetPin(4);
        if (sd_cs.has_value()) {
            (void)sd_cs->setMode(types::gpio_mode_t::Output);
            (void)sd_cs->write(true);
        }

        // AXP192 @ 0x34: enable LDO2 (LCD/Touch 3.3V), DCDC3 (backlight), pulse GPIO4 LCD reset
        i2c::MasterAccessor axp{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
        result_t<void> res{};
        const auto step = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
            if (res.has_value()) res = checkUpdate(last_error_, dev.modifyRegister8(reg, clear_mask, set_mask));
        };
        step(axp, 0x95, 0x8D, 0x84);                                   // GPIO4 output
        step(axp, 0x28, 0x00, 0xF0);                                   // LDO2 3.3V
        step(axp, 0x12, 0x00, 0x06);                                   // LDO2 + DCDC3 enable
        step(axp, 0x27, 0x7F, static_cast<uint8_t>((200 >> 3) + 72));  // DCDC3 backlight
        step(axp, 0x92, 0x07, 0x00);
        step(axp, 0x96, 0x02, 0x00);  // LCD_RST low
        step(axp, 0x94, 0x02, 0x00);
        if (!res.has_value()) return res;
        vTaskDelay(pdMS_TO_TICKS(20));
        step(axp, 0x96, 0x00, 0x02);  // LCD_RST high
        step(axp, 0x94, 0x00, 0x02);
        if (!res.has_value()) return res;
        vTaskDelay(pdMS_TO_TICKS(300));
        return res;
    }

    static bool readTouchIntActive(void* ctx) noexcept
    {
        return !static_cast<Core2*>(ctx)->touch_int_.read();
    }

    bool initTouch(Hal& hal)
    {
        auto int_pin = hal.Gpio.tryGetPin(39);
        if (int_pin.has_value()) {
            touch_int_    = int_pin.value();
            touch_int_ok_ = touch_int_.setMode(types::gpio_mode_t::Input).has_value();
        }
        input::Ft5x06Config cfg{};
        cfg.i2c_addr            = 0x38u;
        cfg.freq_hz             = 400000u;
        cfg.lock_wait_us        = 50000u;
        cfg.min_x               = 0;
        cfg.max_x               = kScreenW - 1;
        cfg.min_y               = 0;
        cfg.max_y               = kScreenH - 1;
        cfg.max_points          = 2u;
        cfg.stable_read_retries = 1u;
        cfg.read_int_active     = touch_int_ok_ ? &readTouchIntActive : nullptr;
        cfg.gpio_ctx            = this;
        const auto rc           = touch_.begin(i2c_bus_, cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Ft5x06Touch.begin err=%d", static_cast<int>(rc));
            return false;
        }
        touch_handle_ = touch_.handle();
        return true;
    }

    bool initDisplay(Hal& hal)
    {
        // Keep MISO wired (GPIO 38): SPI2 is shared with microSD and M-Bus on Core2,
        // so the board must remain usable alongside SD and external libraries.
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(38), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        spi_bus_ = spi.value();

        auto cfg                 = display::SpiPanelConfig::withDcPin(15, kScreenW, kScreenH);
        cfg.pin_cs               = 5;
        cfg.freq_hz              = 40000000u;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = true;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        cfg.window_cache         = display::WindowCache::PerAxis;

        const auto rc = display_device_.begin(spi_bus_, cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "PortableSpiDisplay.begin err=%d", static_cast<int>(rc));
            return false;
        }
        const lhal_if_v2_image_rect_t full{0, 0, kScreenW, kScreenH};
        (void)display_device_.handle().fillRect(full, 0x0000u);

        return true;
    }
};

}  // namespace lhal::v2::boards::m5stack
