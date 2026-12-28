// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/panels/ili9342.hpp>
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
        const auto prepared = preparePowerAndIdentify(hal);
        if (!prepared.has_value()) {
            char saved_error[sizeof(last_error_)]{};
            std::snprintf(saved_error, sizeof(saved_error), "%s", last_error_);
            end();
            std::snprintf(last_error_, sizeof(last_error_), "%s", saved_error);
            return prepared;
        }
        initDevices(hal);
        return {};
    }

    void end() noexcept
    {
        if (backlight_.valid()) {
            (void)backlight_.setLevel(0u);
        }
        backlight_       = {};
        backlight_token_ = 0u;
        backlight_level_ = 0u;
        touch_handle_    = {};
        display_         = {};
        touch_.end();
        touch_int_ok_ = false;
        display_device_.end();
        if (hal_ && spi_owned_) (void)hal_->SPI.close(spi_bus_);
        spi_owned_ = false;
        spi_bus_   = {};
        if (hal_ && i2c_owned_) (void)hal_->I2C.close(i2c_bus_);
        i2c_owned_          = false;
        i2c_bus_            = {};
        hal_                = nullptr;
        board_id_           = kBoardIdUnknown;
        pmic_kind_          = PmicKind::Unknown;
        panel_kind_         = PanelKind::Unknown;
        panel_probe_failed_ = false;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    Hal* hal_                 = nullptr;
    bool spi_owned_           = false;
    bool i2c_owned_           = false;
    bool panel_probe_failed_  = false;
    uint64_t backlight_token_ = 0u;
    uint16_t backlight_level_ = 0u;

    static constexpr int kScreenW                    = 320;
    static constexpr int kScreenH                    = 240;
    static constexpr uint16_t kDefaultBacklightLevel = 51400u;  // ~200 / 255
    i2c::BusHandle i2c_bus_{};
    input::Ft5x06Touch touch_{};
    gpio::Pin touch_int_{};
    bool touch_int_ok_ = false;
    spi::BusHandle spi_bus_{};
    display::PortableSpiDisplay display_device_{};

    static lhal_if_v2_status_t opSetBacklightLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<CoreS3*>(ctx);
        if (self == nullptr || self->backlight_token_ == 0u || self->backlight_token_ != token ||
            !self->i2c_bus_.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        i2c::MasterAccessor axp{self->i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
        const uint8_t b = scaleLevelToByte(level);
        result_t<void> res{};
        if (b > 0u) {
            const uint8_t bl_v = static_cast<uint8_t>((b + 641u) >> 5);
            auto wr            = axp.writeRegister8(0x99, bl_v);
            if (!wr.has_value()) res = make_unexpected(wr.error());
            if (res.has_value()) res = axp.modifyRegister8(0x90, 0x00, 0x80);
        } else {
            res = axp.modifyRegister8(0x90, 0x80, 0x00);
        }
        if (!res.has_value()) {
            return static_cast<lhal_if_v2_status_t>(res.error());
        }
        self->backlight_level_ = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetBacklightLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<CoreS3*>(ctx);
        if (self == nullptr || self->backlight_token_ == 0u || self->backlight_token_ != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->backlight_level_;
        return LHAL_IF_V2_OK;
    }

    static constexpr display::BacklightOps kBacklightOps = {
        &CoreS3::opSetBacklightLevel,
        &CoreS3::opGetBacklightLevel,
    };

    // Verify AW9523B + AXP2101 IDs, power up with backlight off, reset panel,
    // probe ILI9342E, and bind the backlight handle.
    result_t<void> preparePowerAndIdentify(Hal& hal)
    {
        auto i2c = bus::detail::PoolBusAcquisition::acquireOpen(hal.I2C, i2c::BusConfig{}.setPinSda(12).setPinScl(11),
                                                                i2c_owned_);
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }
        i2c_bus_ = i2c.value();

        i2c::MasterAccessor aw{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x58).setFreq(400000)};
        i2c::MasterAccessor axp{i2c_bus_, i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};

        // Verify expander and PMIC IDs before issuing any writes.
        auto aw_id = aw.readRegister8(0x10);
        if (!aw_id.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "AW9523B ID read err=%d", static_cast<int>(aw_id.error()));
            return make_unexpected(aw_id.error());
        }
        if (aw_id.value() != 0x23u) {
            std::snprintf(last_error_, sizeof(last_error_), "AW9523B ID mismatch got=0x%02x", aw_id.value());
            return make_unexpected(error::error_t::IO_ERROR);
        }
        auto axp_id = axp.readRegister8(0x03);
        if (!axp_id.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "AXP2101 ID read err=%d", static_cast<int>(axp_id.error()));
            return make_unexpected(axp_id.error());
        }
        if (axp_id.value() != 0x4Au) {
            std::snprintf(last_error_, sizeof(last_error_), "AXP2101 ID mismatch got=0x%02x", axp_id.value());
            return make_unexpected(error::error_t::IO_ERROR);
        }

        auto sd_cs = hal.Gpio.tryGetPin(4);
        if (sd_cs.has_value()) {
            (void)sd_cs->setMode(types::gpio_mode_t::Output);
            (void)sd_cs->write(true);
        }

        result_t<void> res{};
        const auto upd = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
            if (res.has_value()) res = checkUpdate(last_error_, dev.modifyRegister8(reg, clear_mask, set_mask));
        };
        const auto wr = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t val) {
            if (res.has_value()) res = i2cWrite8(last_error_, dev, reg, val);
        };
        // Keep DLDO1 (backlight) off through reset, initialization, and initial clear.
        upd(axp, 0x90, 0x80, 0x00);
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
        // Wait at least 120 ms real elapsed time after reset release before panel probing.
        runtime::delayMs(130u);
        // Clear any latched AW9523B port interrupts so GPIO21 starts idle HIGH.
        (void)aw.readRegister8(0x00);
        (void)aw.readRegister8(0x01);

        // Keep MISO wired (GPIO 35, shared with LCD D/C): SPI2 is shared with microSD
        // and M-Bus on CoreS3. The SPI backend restores the shared pin to High-Z MISO
        // input on endAccess() so SD and external libraries can coexist on the same bus.
        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(36).setPinMosi(37).setPinMiso(35), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            panel_probe_failed_ = true;
        } else {
            spi_bus_ = spi.value();
            prepareSharedSdSpi(hal, spi_bus_, 4, 3);
            auto variant = display::panels::ili9342::probeVariant(spi_bus_, 3, 35);
            if (!variant.has_value()) {
                std::snprintf(last_error_, sizeof(last_error_), "ILI9342 probe err=%d",
                              static_cast<int>(variant.error()));
                panel_probe_failed_ = true;
            } else {
                panel_kind_ = (variant.value() == display::panels::ili9342::Variant::Ili9342E)
                                  ? PanelKind::Ili9342E
                                  : PanelKind::Ili9342Default;
            }
        }

        board_id_        = board_id::kM5StackCoreS3;
        pmic_kind_       = PmicKind::Axp2101;
        backlight_token_ = display::detail::nextToken();
        backlight_level_ = 0u;
        backlight_       = display::BacklightHandle{this, &kBacklightOps, backlight_token_};
        return {};
    }

    void initDevices(Hal& hal)
    {
        touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        panel_state_ = (!panel_probe_failed_ && initDisplay()) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) display_ = display_device_.handle();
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

    bool initDisplay()
    {
        (void)backlight_.setEnabled(false);

        auto cfg                 = display::SpiPanelConfig::withDcPin(35, kScreenW, kScreenH);
        cfg.pin_cs               = 3;
        cfg.freq_hz              = 40000000u;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = true;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        cfg.window_cache         = display::WindowCache::PerAxis;
        cfg.backlight            = backlight_;

        auto rc = display_device_.attach(spi_bus_, cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "PortableSpiDisplay.attach err=%d", static_cast<int>(rc));
            return false;
        }
        // Hardware reset already completed in preparePowerAndIdentify(); skip SWRESET.
        if (panel_kind_ == PanelKind::Ili9342E) {
            rc = display_device_.sendCommands(display::panels::ili9342::kIli9342ESetupCmds);
            if (rc != LHAL_IF_V2_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "ILI9342E setup err=%d", static_cast<int>(rc));
                display_device_.end();
                return false;
            }
        }
        rc = display_device_.setSleep(false);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "SLPOUT err=%d", static_cast<int>(rc));
            display_device_.end();
            return false;
        }
        runtime::delayMs(120u);

        rc = display_device_.applyConfig();
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "applyConfig err=%d", static_cast<int>(rc));
            display_device_.end();
            return false;
        }

        const lhal_if_v2_image_rect_t full{0, 0, kScreenW, kScreenH};
        rc = display_device_.handle().fillRect(full, 0x0000u);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "fillRect clear err=%d", static_cast<int>(rc));
            display_device_.end();
            return false;
        }
        rc = display_device_.handle().flush();
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "flush clear err=%d", static_cast<int>(rc));
            display_device_.end();
            return false;
        }

        rc = display_device_.setDisplayEnabled(true);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "DISPON err=%d", static_cast<int>(rc));
            display_device_.end();
            return false;
        }
        runtime::delayMs(20u);
        const auto bl_rc = backlight_.setLevel(kDefaultBacklightLevel);
        if (bl_rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "backlight setLevel err=%d", static_cast<int>(bl_rc));
        }
        return true;
    }
};

}  // namespace lhal::v2::boards::m5stack
