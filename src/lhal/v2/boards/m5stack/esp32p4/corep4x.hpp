// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"
#include "dpi_vsync.hpp"

#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/drivers/touch/cst3530.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_display.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_ppa_blitter.hpp>
#include <esp_cache.h>
#include <esp_idf_version.h>
#include <esp_lcd_mipi_dsi.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_ldo_regulator.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdio>
#include <cstring>
#include <optional>

namespace lhal::v2::boards::m5stack {

class CoreP4X final : public BoardDevices {
public:
    CoreP4X()                          = default;
    CoreP4X(const CoreP4X&)            = delete;
    CoreP4X& operator=(const CoreP4X&) = delete;
    ~CoreP4X()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5Stack CoreP4X";
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        return probeIds(hal, 11, 9, 100000, {{0x6E, 0x00, 0x50}});
    }

    result_t<void> begin()
    {
        return begin(BoardOptions{});
    }

    result_t<void> begin(const BoardOptions& options)
    {
        auto& hal         = getDefaultHal();
        const auto status = detail::ensureDefaultLocalHalResult(hal);
        if (!status.has_value()) {
            if (hal_ == nullptr) {
                std::snprintf(last_error_, sizeof(last_error_), "%s", detail::localHalErrorText(status.error()));
            }
            return status;
        }
        return begin(hal, options);
    }

    result_t<void> begin(Hal& hal)
    {
        return begin(hal, BoardOptions{});
    }

    result_t<void> begin(Hal& hal, const BoardOptions& options)
    {
        const auto status = detail::requireLocalHal(hal);
        if (!status.has_value()) {
            if (hal_ == nullptr) {
                std::snprintf(last_error_, sizeof(last_error_), "%s", detail::localHalErrorText(status.error()));
            }
            return status;
        }
        if (options.frame_buffer_count > detail::DpiVsyncHelper::kMaxFrameBuffers) {
            if (hal_ == nullptr) {
                std::snprintf(last_error_, sizeof(last_error_), "frame_buffer_count=%u exceeds max %u",
                              static_cast<unsigned>(options.frame_buffer_count),
                              static_cast<unsigned>(detail::DpiVsyncHelper::kMaxFrameBuffers));
            }
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        end();
        hal_             = &hal;
        const auto power = initCoreP4XPowerAndBacklight(hal);
        if (!power.has_value()) {
            char saved_error[sizeof(last_error_)]{};
            std::snprintf(saved_error, sizeof(saved_error), "%s", last_error_);
            end();
            std::snprintf(last_error_, sizeof(last_error_), "%s", saved_error);
            return power;
        }
        touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        panel_state_ = initDisplay(options) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) display_ = display_device_.handle();
        return {};
    }

    void end() noexcept
    {
        if (brightness_.valid()) {
            (void)brightness_.setLevel(0u);
        }
        brightness_      = {};
        backlight_token_ = 0u;
        backlight_level_ = 0u;
        touch_handle_    = {};
        display_         = {};
        touch_.end();
        touch_int_ok_ = false;
        releaseDisplayResources();
        (void)i2c_bus_.close();
        hal_         = nullptr;
        board_id_    = kBoardIdUnknown;
        pmic_kind_   = PmicKind::Unknown;
        panel_kind_  = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    Hal* hal_                 = nullptr;
    uint64_t backlight_token_ = 0u;
    uint16_t backlight_level_ = 0u;

    using EspLcdDisplay       = variants::frameworks::espidf::display::EspLcdDisplay;
    using EspLcdDisplayConfig = variants::frameworks::espidf::display::EspLcdDisplayConfig;
    using EspPpaBlitter       = variants::frameworks::espidf::display::EspPpaBlitter;
    using EspPpaBlitterConfig = variants::frameworks::espidf::display::EspPpaBlitterConfig;

    static constexpr int kScreenW                    = 480;
    static constexpr int kScreenH                    = 480;
    static constexpr uint16_t kDefaultBacklightLevel = 23130u;  // ~90 / 255
    bus::OwnedBus<i2c::BusHandle> i2c_bus_{};
    drivers::touch::Cst3530Touch touch_{};
    gpio::Pin touch_int_{};
    bool touch_int_ok_                  = false;
    esp_ldo_channel_handle_t phy_power_ = nullptr;
    esp_lcd_dsi_bus_handle_t dsi_bus_   = nullptr;
    esp_lcd_panel_io_handle_t dbi_io_   = nullptr;
    esp_lcd_panel_handle_t dpi_panel_   = nullptr;
    void* framebuffers_[detail::DpiVsyncHelper::kMaxFrameBuffers]{};
    detail::DpiVsyncHelper dpi_vsync_{};
    EspPpaBlitter ppa_{};
    display::CpuBlitter cpu_blitter_{};
    std::optional<display::FallbackBlitter> blitter_{};
    EspLcdDisplay display_device_{};

    void releaseDisplayResources() noexcept
    {
        display_device_.end();
        blitter_.reset();
        ppa_.end();
        bool panel_deleted = true;
        if (dpi_panel_ != nullptr) {
            panel_deleted = (esp_lcd_panel_del(dpi_panel_) == ESP_OK);
            dpi_panel_    = nullptr;
        }
        if (panel_deleted) {
            dpi_vsync_.end();
        } else {
            dpi_vsync_.detach();
        }
        if (dbi_io_ != nullptr) {
            (void)esp_lcd_panel_io_del(dbi_io_);
            dbi_io_ = nullptr;
        }
        if (dsi_bus_ != nullptr) {
            (void)esp_lcd_del_dsi_bus(dsi_bus_);
            dsi_bus_ = nullptr;
        }
        if (phy_power_ != nullptr) {
            (void)esp_ldo_release_channel(phy_power_);
            phy_power_ = nullptr;
        }
        for (auto& fb : framebuffers_) {
            fb = nullptr;
        }
    }

    result_t<void> i2cWrite16Le(i2c::MasterAccessor& device, uint8_t reg, uint16_t value)
    {
        const uint8_t bytes[] = {reg, static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8)};
        const auto status     = device.write(bytes, sizeof(bytes));
        if (!status.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C write16 0x%02x=0x%04x err=%d", reg, value,
                          static_cast<int>(status.error()));
            return make_unexpected(status.error());
        }
        return {};
    }

    static lhal_if_v2_status_t opSetBacklightLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<CoreP4X*>(ctx);
        if (self == nullptr || self->backlight_token_ == 0u || self->backlight_token_ != token ||
            !self->i2c_bus_.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        i2c::MasterAccessor ioe1{self->i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x4F).setFreq(100000)};
        const uint8_t b       = scaleLevelToByte(level);
        const uint16_t duty   = static_cast<uint16_t>(0x8000u | (b << 4) | (b >> 4));
        const uint8_t bytes[] = {0x1Bu, static_cast<uint8_t>(duty), static_cast<uint8_t>(duty >> 8)};
        const auto status     = ioe1.write(bytes, sizeof(bytes));
        if (!status.has_value()) {
            return static_cast<lhal_if_v2_status_t>(status.error());
        }
        self->backlight_level_ = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetBacklightLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<CoreP4X*>(ctx);
        if (self == nullptr || self->backlight_token_ == 0u || self->backlight_token_ != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_level == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_level = self->backlight_level_;
        return LHAL_IF_V2_OK;
    }

    static constexpr display::BrightnessOps kBrightnessOps = {
        &CoreP4X::opSetBacklightLevel,
        &CoreP4X::opGetBacklightLevel,
    };

    result_t<void> initCoreP4XPowerAndBacklight(Hal& hal)
    {
        auto i2c = i2c_bus_.acquireOpen(hal.I2C, i2c::BusConfig{}.setPinSda(11).setPinScl(9));
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }

        i2c::MasterAccessor pm1{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x6E).setFreq(100000)};
        i2c::MasterAccessor ioe1{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x4F).setFreq(100000)};

        // Verify PM1 ID before issuing any power writes.
        auto pm1_id = pm1.readRegister8(0x00);
        if (!pm1_id.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "PM1 ID read err=%d", static_cast<int>(pm1_id.error()));
            return make_unexpected(pm1_id.error());
        }
        if (pm1_id.value() != 0x50u) {
            std::snprintf(last_error_, sizeof(last_error_), "PM1 ID mismatch got=0x%02x", pm1_id.value());
            return make_unexpected(error::error_t::IO_ERROR);
        }

        result_t<void> res{};
        const auto upd = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
            if (res.has_value()) res = checkUpdate(last_error_, dev.modifyRegister8(reg, clear_mask, set_mask));
        };
        const auto wr = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t val) {
            if (res.has_value()) res = i2cWrite8(last_error_, dev, reg, val);
        };
        const auto wr16 = [&](i2c::MasterAccessor& dev, uint8_t reg, uint16_t val) {
            if (res.has_value()) res = i2cWrite16Le(dev, reg, val);
        };
        wr(pm1, 0x09, 0x00);
        wr(pm1, 0x0A, 0x00);
        upd(pm1, 0x06, 0x00, 0x08);

        wr(ioe1, 0x23, 0x00);
        upd(ioe1, 0x13, 0x80, 0x00);
        upd(ioe1, 0x14, 0x07, 0x00);
        upd(ioe1, 0x14, 0x08, 0x00);
        upd(ioe1, 0x03, 0x00, 0x80);
        upd(ioe1, 0x04, 0x00, 0x07);
        upd(ioe1, 0x04, 0x00, 0x08);
        upd(ioe1, 0x05, 0x00, 0x80);
        upd(ioe1, 0x06, 0x00, 0x07);
        upd(ioe1, 0x06, 0x00, 0x08);
        wr16(ioe1, 0x25, 1000u);
        // Keep PWM1 enabled (EN=1) at 0% duty so IO9 is not released to its HIGH GPIO latch.
        wr16(ioe1, 0x1B, 0x8000u);
        if (!res.has_value()) return res;
        vTaskDelay(pdMS_TO_TICKS(150));

        board_id_        = board_id::kM5CoreP4X;
        pmic_kind_       = PmicKind::Pm1;
        panel_kind_      = PanelKind::St7102;
        backlight_token_ = display::nextToken();
        backlight_level_ = 0u;
        brightness_      = display::BrightnessHandle{this, &kBrightnessOps, backlight_token_};
        return res;
    }

    static bool readTouchIntActive(void* ctx) noexcept
    {
        return !static_cast<CoreP4X*>(ctx)->touch_int_.read();
    }

    bool initTouch(Hal& hal)
    {
        auto int_pin = hal.Gpio.tryGetPin(1);
        if (int_pin.has_value()) {
            touch_int_    = int_pin.value();
            touch_int_ok_ = touch_int_.setMode(types::gpio_mode_t::Input).has_value();
        }
        drivers::touch::Cst3530Config cfg{};
        cfg.i2c_addr     = 0x58u;
        cfg.freq_hz      = 400000u;
        cfg.lock_wait_us = 50000u;
        cfg.min_x        = 0;
        cfg.max_x        = kScreenW - 1;
        cfg.min_y        = 0;
        cfg.max_y        = kScreenH - 1;
        cfg.max_points   = 5u;
        cfg.axis = {false, false, false};  // ST7102 MADCTL=0x01 + display MIRROR_Y aligns panel and CST3530 upright
        cfg.read_int_active = touch_int_ok_ ? &readTouchIntActive : nullptr;
        cfg.gpio_ctx        = this;
        const auto rc       = touch_.begin(i2c_bus_.handle(), cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Cst3530Touch.begin err=%d", static_cast<int>(rc));
            return false;
        }
        touch_handle_ = touch_.handle();
        return true;
    }

    bool sendSt7102InitList(const uint8_t* params)
    {
        size_t len = 0;
        while (0 != (len = params[0])) {
            const esp_err_t err = esp_lcd_panel_io_tx_param(dbi_io_, params[1], &params[2], len - 1);
            if (err != ESP_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "dsi tx_param 0x%02x err=0x%x", params[1],
                              static_cast<unsigned>(err));
                return false;
            }
            params += len + 1;
        }
        return true;
    }

    bool initDisplay(const BoardOptions& options)
    {
        const uint8_t fb_count = (options.frame_buffer_count == 0u) ? 1u : options.frame_buffer_count;

        esp_ldo_channel_config_t ldo_cfg{};
        ldo_cfg.chan_id    = 3;
        ldo_cfg.voltage_mv = 2500;
        if (esp_ldo_acquire_channel(&ldo_cfg, &phy_power_) != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "esp_ldo_acquire_channel failed");
            return false;
        }

        esp_lcd_dsi_bus_config_t bus_cfg{};
        bus_cfg.bus_id             = 0;
        bus_cfg.num_data_lanes     = 2;
        bus_cfg.lane_bit_rate_mbps = 600;
        if (esp_lcd_new_dsi_bus(&bus_cfg, &dsi_bus_) != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "esp_lcd_new_dsi_bus failed");
            releaseDisplayResources();
            return false;
        }

        esp_lcd_dbi_io_config_t dbi_cfg{};
        dbi_cfg.virtual_channel = 0;
        dbi_cfg.lcd_cmd_bits    = 8;
        dbi_cfg.lcd_param_bits  = 8;
        if (esp_lcd_new_panel_io_dbi(dsi_bus_, &dbi_cfg, &dbi_io_) != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "esp_lcd_new_panel_io_dbi failed");
            releaseDisplayResources();
            return false;
        }

        esp_lcd_dpi_panel_config_t dpi_cfg{};
        dpi_cfg.virtual_channel    = 0;
        dpi_cfg.dpi_clk_src        = MIPI_DSI_DPI_CLK_SRC_DEFAULT;
        dpi_cfg.dpi_clock_freq_mhz = 24;
#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        dpi_cfg.in_color_format  = LCD_COLOR_FMT_RGB565;
        dpi_cfg.out_color_format = LCD_COLOR_FMT_RGB565;
#else
        dpi_cfg.pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565;
#endif
        dpi_cfg.num_fbs                        = fb_count;
        dpi_cfg.video_timing.h_size            = kScreenW;
        dpi_cfg.video_timing.v_size            = kScreenH;
        dpi_cfg.video_timing.hsync_back_porch  = 40;
        dpi_cfg.video_timing.hsync_pulse_width = 2;
        dpi_cfg.video_timing.hsync_front_porch = 40;
        dpi_cfg.video_timing.vsync_back_porch  = 8;
        dpi_cfg.video_timing.vsync_pulse_width = 4;
        dpi_cfg.video_timing.vsync_front_porch = 200;
#if !defined(ESP_IDF_VERSION) || ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
        dpi_cfg.flags.use_dma2d = false;
#endif
        if (esp_lcd_new_panel_dpi(dsi_bus_, &dpi_cfg, &dpi_panel_) != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "esp_lcd_new_panel_dpi failed");
            releaseDisplayResources();
            return false;
        }

        // ST7102 panel initialization sequence. Send it before the video starts: with the video
        // running, every command waits for the next frame.
        static constexpr uint8_t list0[] = {
            4,    0x99, 0x71, 0x02, 0xA2, 4,    0x99, 0x71, 0x02, 0xA3, 4,    0x99, 0x71, 0x02, 0xA4, 2,    0x78, 0x21,
            2,    0x79, 0xCF, 8,    0xB0, 0x22, 0x43, 0x1E, 0x43, 0x2F, 0x57, 0x57, 3,    0xB7, 0x7D, 0x7D, 3,    0xBF,
            0x7A, 0x7A, 38,   0xC8, 0x00, 0x00, 0x13, 0x23, 0x3E, 0x00, 0x6A, 0x03, 0xB0, 0x06, 0x11, 0x0F, 0x07, 0x85,
            0x03, 0x21, 0xD5, 0x01, 0x18, 0x00, 0x22, 0x56, 0x0F, 0x98, 0x0A, 0x32, 0xF8, 0x0D, 0x48, 0x0F, 0xF3, 0x80,
            0x0F, 0xAC, 0xC1, 0x03, 0xC4, 38,   0xC9, 0x00, 0x00, 0x13, 0x23, 0x3E, 0x00, 0x6A, 0x03, 0xB0, 0x06, 0x11,
            0x0F, 0x07, 0x85, 0x03, 0x21, 0xD5, 0x01, 0x18, 0x00, 0x22, 0x56, 0x0F, 0x98, 0x0A, 0x32, 0xF8, 0x0D, 0x48,
            0x0F, 0xF3, 0x80, 0x0F, 0xAC, 0xC1, 0x03, 0xC4, 7,    0xD7, 0x10, 0x0C, 0x02, 0x19, 0x40, 0x40, 33,   0xA3,
            0x40, 0x03, 0x80, 0xCF, 0x44, 0x00, 0x00, 0x00, 0x02, 0x05, 0x6F, 0x6F, 0x00, 0x1A, 0x00, 0x45, 0x05, 0x00,
            0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x02, 0x20, 0x52, 0x00, 0x05, 0x00, 0x00, 0xFF, 45,   0xA6, 0x02, 0x00,
            0x24, 0x55, 0x35, 0x00, 0x38, 0x00, 0x97, 0x97, 0x00, 0x24, 0x55, 0x36, 0x00, 0x37, 0x00, 0x97, 0x97, 0x02,
            0xAC, 0x51, 0x3A, 0x00, 0x00, 0x00, 0x97, 0x97, 0x00, 0xAC, 0x21, 0x00, 0x0B, 0x00, 0x00, 0x97, 0x97, 0x00,
            0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 49,   0xA7, 0x19, 0x19, 0x00, 0x64, 0x40, 0x07, 0x16, 0x40, 0x00, 0x04,
            0x03, 0x97, 0x97, 0x00, 0x64, 0x40, 0x25, 0x34, 0x00, 0x00, 0x02, 0x01, 0x97, 0x97, 0x00, 0x64, 0x40, 0x4B,
            0x5A, 0x00, 0x00, 0x02, 0x01, 0x97, 0x97, 0x00, 0x24, 0x40, 0x69, 0x78, 0x00, 0x00, 0x00, 0x00, 0x97, 0x97,
            0x00, 0x44, 38,   0xAC, 0x11, 0x08, 0x13, 0x0A, 0x18, 0x1A, 0x1B, 0x00, 0x06, 0x03, 0x19, 0x1B, 0x1B, 0x1B,
            0x18, 0x1B, 0x10, 0x09, 0x12, 0x0B, 0x18, 0x1A, 0x1B, 0x02, 0x06, 0x01, 0x19, 0x1B, 0x1B, 0x1B, 0x18, 0x1B,
            0xFF, 0x67, 0xFF, 0x67, 0x00, 8,    0xAD, 0xCC, 0x40, 0x46, 0x11, 0x04, 0x6F, 0x6F, 15,   0xE8, 0x30, 0x07,
            0x00, 0xB3, 0xB3, 0x9C, 0x00, 0xE2, 0x04, 0x00, 0x00, 0x00, 0x00, 0xEF, 3,    0x75, 0x03, 0x04, 34,   0xE7,
            0x8B, 0x3C, 0x00, 0x0C, 0xF0, 0x5D, 0x00, 0x5D, 0x00, 0x5D, 0x00, 0x5D, 0x00, 0xFF, 0x00, 0x08, 0x7B, 0x00,
            0x00, 0xC8, 0x6A, 0x5A, 0x08, 0x1A, 0x3C, 0x00, 0x71, 0x01, 0x8C, 0x01, 0x7F, 0xF0, 0x22, 10,   0xE9, 0x3C,
            0x7F, 0x08, 0x07, 0x1A, 0x7A, 0x22, 0x1A, 0x33, 0,
        };
        static constexpr uint8_t list1[] = {1, 0x11, 0};
        // MADCTL 0x36 = 0x01: bit0=1 keeps ST7102 vertical scan stable while bit1=0
        // makes horizontal upright so EspLcdDisplay only needs MIRROR_Y.
        static constexpr uint8_t list2[] = {2, 0x36, 0x01, 1, 0x29, 0};
        static constexpr uint8_t list3[] = {2, 0x35, 0x00, 1, 0x29, 0};

        if (!sendSt7102InitList(list0) || !sendSt7102InitList(list1)) {
            releaseDisplayResources();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!sendSt7102InitList(list2)) {
            releaseDisplayResources();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!sendSt7102InitList(list3)) {
            releaseDisplayResources();
            return false;
        }
        if (esp_lcd_panel_init(dpi_panel_) != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "esp_lcd_panel_init failed");
            releaseDisplayResources();
            return false;
        }

        if (!detail::DpiVsyncHelper::getFrameBuffers(dpi_panel_, fb_count, framebuffers_)) {
            std::snprintf(last_error_, sizeof(last_error_), "get_frame_buffer(%u) failed",
                          static_cast<unsigned>(fb_count));
            releaseDisplayResources();
            return false;
        }
        constexpr size_t kFbBytes = static_cast<size_t>(kScreenW) * kScreenH * 2u;
        EspPpaBlitterConfig ppa_cfg{};
        for (uint8_t i = 0u; i < fb_count; ++i) {
            std::memset(framebuffers_[i], 0, kFbBytes);
            (void)esp_cache_msync(framebuffers_[i], kFbBytes,
                                  ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
            ppa_cfg.addDstRegion(framebuffers_[i], kFbBytes);
        }

        const lhal_if_v2_status_t pst = ppa_.begin(ppa_cfg);
        if (pst != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "EspPpaBlitter::begin err=%d", static_cast<int>(pst));
            releaseDisplayResources();
            return false;
        }

        blitter_.emplace(ppa_.handle(), cpu_blitter_.handle(),
                         &variants::frameworks::espidf::display::espPpaFallbackCacheSync);

        EspLcdDisplayConfig disp_cfg(dpi_panel_, kScreenW, kScreenH, lhal_if_v2_pixel_format_rgb565_le());
        if (fb_count >= 2u) {
            disp_cfg.setFrameBuffers(framebuffers_, fb_count);
            if (options.vsync_wait) {
                if (!dpi_vsync_.begin(dpi_panel_)) {
                    std::snprintf(last_error_, sizeof(last_error_), "DPI VSYNC callback registration failed");
                    releaseDisplayResources();
                    return false;
                }
                disp_cfg.setUserCtx(&dpi_vsync_)
                    .setWaitVsyncCb(&detail::DpiVsyncHelper::waitVsync)
                    .setGetVsyncSeqCb(&detail::DpiVsyncHelper::getVsyncSeq)
                    .setVsyncGuardEdges((fb_count >= 3u) ? 1u : 2u);
            }
        } else {
            disp_cfg.setDirectFb(framebuffers_[0]);
        }
        disp_cfg.setBlitter(blitter_->handle())
            .setBrightness(brightness_)
            .setPanelTransform(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y);
        disp_cfg.allow_transform      = false;
        const lhal_if_v2_status_t dst = display_device_.begin(disp_cfg);
        if (dst != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "EspLcdDisplay::begin err=%d", static_cast<int>(dst));
            releaseDisplayResources();
            return false;
        }
        const auto bl_rc = brightness_.setLevel(kDefaultBacklightLevel);
        if (bl_rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "backlight setLevel err=%d", static_cast<int>(bl_rc));
        }

        return true;
    }
};

}  // namespace lhal::v2::boards::m5stack
