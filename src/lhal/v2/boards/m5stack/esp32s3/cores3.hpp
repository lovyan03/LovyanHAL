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

class CoreS3 final : public BoardDevices {
public:
    CoreS3()                         = default;
    CoreS3(const CoreS3&)            = delete;
    CoreS3& operator=(const CoreS3&) = delete;
    ~CoreS3()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5Stack CoreS3";
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        return probeIds(hal, 12, 11, 400000, {{0x58, 0x10, 0x23}, {0x34, 0x03, 0x4A}});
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
        const auto power = initCoreS3PowerAndReset(hal);
        if (!power.has_value()) return power;
        touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) display_ = display_device_.handle();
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

    result_t<void> initCoreS3PowerAndReset(Hal& hal)
    {
        auto i2c =
            bus::detail::PoolBusAcquisition::acquire(hal.I2C, i2c::BusConfig{}.setPinSda(12).setPinScl(11), i2c_owned_);
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }
        i2c_bus_ = i2c.value();

        auto sd_cs = hal.Gpio.tryGetPin(4);
        if (sd_cs.has_value()) {
            (void)sd_cs->setMode(types::gpio_mode_t::Output);
            (void)sd_cs->write(true);
        }

        i2c::MasterAccessor aw{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x58).setFreq(400000)};
        i2c::MasterAccessor axp{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};

        result_t<void> res{};
        const auto upd = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
            if (res.has_value()) res = checkUpdate(last_error_, dev.modifyRegister8(reg, clear_mask, set_mask));
        };
        const auto wr = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t val) {
            if (res.has_value()) res = i2cWrite8(last_error_, dev, reg, val);
        };
        upd(axp, 0x23, 0x1F, 0x00);
        upd(aw, 0x02, 0x00, 0x05);
        upd(aw, 0x03, 0x00, 0x03);
        wr(aw, 0x04, 0x18);
        wr(aw, 0x05, 0x0C);
        wr(aw, 0x11, 0x10);
        wr(aw, 0x12, 0xFF);
        wr(aw, 0x13, 0xFF);
        wr(axp, 0x90, 0x3F);
        wr(axp, 0x94, 28);
        wr(axp, 0x95, 28);
        upd(aw, 0x03, 0x02, 0x00);
        if (!res.has_value()) return res;
        vTaskDelay(pdMS_TO_TICKS(20));
        upd(aw, 0x03, 0x00, 0x02);
        if (!res.has_value()) return res;
        vTaskDelay(pdMS_TO_TICKS(120));
        const uint8_t bl_v = static_cast<uint8_t>((200 + 641) >> 5);
        upd(axp, 0x90, 0x00, 0x80);
        wr(axp, 0x99, bl_v);
        if (!res.has_value()) return res;
        // Clear any latched AW9523B port interrupts so GPIO21 starts idle HIGH
        (void)aw.readRegister8(0x00);
        (void)aw.readRegister8(0x01);
        return res;
    }

    static bool readTouchIntActive(void* ctx) noexcept
    {
        return !static_cast<CoreS3*>(ctx)->touch_int_.read();
    }

    void clearAw9523Int()
    {
        i2c::MasterAccessor aw{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x58).setFreq(400000)};
        (void)aw.readRegister8(0x00);
        (void)aw.readRegister8(0x01);
    }

    static CoreS3* checked(void* ctx, uint64_t token) noexcept
    {
        auto* self = static_cast<CoreS3*>(ctx);
        return self && token && self->touch_handle_.raw().token == token ? self : nullptr;
    }

    static lhal_if_v2_status_t getInfo(void* ctx, uint64_t token, lhal_if_v2_touch_info_t* info) noexcept
    {
        auto* self = checked(ctx, token);
        if (!self) return LHAL_IF_V2_CLOSED;
        if (!info) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->touch_.handle().getInfo(*info);
    }

    static lhal_if_v2_status_t read(void* ctx, uint64_t token, lhal_if_v2_touch_point_t* points, uint16_t capacity,
                                    lhal_if_v2_touch_frame_t* frame) noexcept
    {
        auto* self = checked(ctx, token);
        if (!self) return LHAL_IF_V2_CLOSED;
        if (!frame) return LHAL_IF_V2_INVALID_ARGUMENT;
        auto rc = self->touch_.handle().read(points, capacity, *frame);
        if (rc != LHAL_IF_V2_OK) return rc;
        // Replayed idle frames can also leave the expander interrupt latched.
        for (uint16_t i = 0; i < frame->count; ++i)
            if (lhal_if::v2::isTouchContact(points[i])) return rc;
        if (self->touch_int_ok_ && !self->touch_int_.read()) self->clearAw9523Int();
        return rc;
    }

    static lhal_if_v2_status_t sleepTouch(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = checked(ctx, token);
        if (!self) return LHAL_IF_V2_CLOSED;
        auto inner  = self->touch_.handle();
        auto* power = inner.extPower();
        auto raw    = inner.raw();
        if (!power || !power->set_sleep) return LHAL_IF_V2_UNSUPPORTED;
        return power->set_sleep(raw.ctx, raw.token, sleep);
    }

    static const void* queryExt(void* ctx, uint64_t token, uint32_t id) noexcept
    {
        auto* self = checked(ctx, token);
        if (!self || id != LHAL_IF_V2_TOUCH_EXT_POWER) return nullptr;
        static constexpr lhal_if_v2_touch_ext_power_t power{nullptr, sleepTouch};
        return self->touch_.handle().extPower() ? &power : nullptr;
    }

    bool initTouch(Hal& hal)
    {
        auto int_pin = hal.Gpio.tryGetPin(21);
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
        static constexpr lhal_if_v2_touch_ops_t ops{getInfo, read, queryExt};
        touch_handle_ = lhal_if_v2_touch_handle_t{this, &ops, input::detail::nextTouchToken()};
        clearAw9523Int();
        return true;
    }

    bool initDisplay(Hal& hal)
    {
        // Keep MISO wired (GPIO 35, shared with LCD D/C): SPI2 is shared with microSD
        // and M-Bus on CoreS3. The SPI backend restores the shared pin to High-Z MISO
        // input on endAccess() so SD and external libraries can coexist on the same bus.
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(36).setPinMosi(37).setPinMiso(35), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }
        spi_bus_ = spi.value();

        auto cfg                 = display::SpiPanelConfig::withDcPin(35, kScreenW, kScreenH);
        cfg.pin_cs               = 3;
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
