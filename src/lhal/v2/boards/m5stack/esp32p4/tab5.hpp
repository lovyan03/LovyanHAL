// SPDX-License-Identifier: MIT
//
// M5Stack Tab5 board definition (ESP32-P4, 720x1280 MIPI-DSI, 3 panel variants:
// ILI9881C + GT911, ST7123, ST7121). Tab5X is not verified yet.
#pragma once

#include "../i2c_util.hpp"
#include "dpi_vsync.hpp"
#include "tab5_panels.hpp"

#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/drivers/touch/gt911.hpp>
#include <lhal/v2/drivers/touch/st7123.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_display.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_ledc_backlight.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_ppa_blitter.hpp>
#include <esp_cache.h>
#include <esp_idf_version.h>
#include <esp_lcd_mipi_dsi.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_ldo_regulator.h>

#include <cstdio>
#include <cstring>
#include <optional>

namespace lhal::v2::boards::m5stack {

/// M5Stack Tab5 (ESP32-P4, 720x1280 upright portrait MIPI-DSI).
/// Detects the mounted panel via touch I2C response (ST FW 1=ST7121, 3=ST7123,
/// GT911 ACK=ILI9881C) and never guesses when detection fails.
/// Note: Tab5X has not been verified yet.
class Tab5 final : public BoardDevices {
public:
    static constexpr BoardId kBoardId                = 22u;
    static constexpr uint16_t kScreenW               = 720u;
    static constexpr uint16_t kScreenH               = 1280u;
    static constexpr types::gpio_number_t kPinI2cSda = 31;
    static constexpr types::gpio_number_t kPinI2cScl = 32;
    static constexpr types::gpio_number_t kPinTpInt  = 23;
    static constexpr types::gpio_number_t kPinBl     = 22;
    static constexpr uint32_t kBlFreqHz              = 44100u;
    static constexpr uint8_t kBlLedcChannel          = 7u;
    static constexpr uint16_t kDefaultBacklightLevel = 41120u;  // ~160 / 255
    static constexpr uint8_t kAddrPi4io1             = 0x43u;
    static constexpr uint8_t kAddrPi4io2             = 0x44u;
    static constexpr uint8_t kPi4ioRegChipId         = 0x01u;
    static constexpr uint8_t kPi4ioRegIoDir          = 0x03u;
    static constexpr uint8_t kPi4ioRegOutState       = 0x05u;
    static constexpr uint8_t kPi4ioRegOutHighZ       = 0x07u;
    static constexpr uint8_t kPi4ioMaskLcdTpRst      = 0x30u;  // bit4 = LCD_RST, bit5 = TP_RST
    static constexpr uint32_t kI2cFreqHz             = 100000u;
    static constexpr uint32_t kTouchFreqHz           = 400000u;

    Tab5()                       = default;
    Tab5(const Tab5&)            = delete;
    Tab5& operator=(const Tab5&) = delete;
    ~Tab5()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5Stack Tab5";
    }

    /// Resolved panel variant after `begin()` (`Tab5PanelKind::Unknown` if undetected).
    Tab5PanelKind detectedPanel() const noexcept
    {
        return detected_panel_;
    }

    static bool isPi4ioId(uint8_t val) noexcept
    {
        return (val & 0xE0u) == 0xA0u;
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        if (!detail::requireLocalHal(hal).has_value()) return ProbeResult::Indeterminate;
        const auto line_check = checkI2cLinesIdleBeforeProbe(hal, kPinI2cSda, kPinI2cScl);
        if (line_check != ProbeResult::Match) return line_check;

        auto acquired = hal.I2C.acquireOpen(i2c::BusConfig{}.setPinSda(kPinI2cSda).setPinScl(kPinI2cScl));
        if (!acquired.has_value()) return ProbeResult::Indeterminate;
        const auto bus     = acquired.value().handle;
        const bool created = acquired.value().created;

        auto result = ProbeResult::Match;
        for (const uint8_t addr : {kAddrPi4io1, kAddrPi4io2}) {
            i2c::MasterAccessor dev{bus, i2c::MasterAccessConfig{}.setAddress(addr).setFreq(kI2cFreqHz)};
            const auto ack = dev.probe();
            if (!ack.has_value()) {
                result =
                    (ack.error() == error::error_t::I2C_NO_ACK) ? ProbeResult::NoMatch : ProbeResult::Indeterminate;
                break;
            }
            const auto id = dev.readRegister8(kPi4ioRegChipId);
            if (!id.has_value()) {
                result = (id.error() == error::error_t::I2C_NO_ACK) ? ProbeResult::NoMatch : ProbeResult::Indeterminate;
                break;
            }
            if (!isPi4ioId(id.value())) {
                result = ProbeResult::NoMatch;
                break;
            }
        }
        if (created && !hal.I2C.close(bus).has_value()) return ProbeResult::Indeterminate;
        return result;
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
        hal_            = &hal;
        const auto prep = preparePowerAndDetectPanel(hal);
        if (!prep.has_value()) {
            char saved_error[sizeof(last_error_)]{};
            std::snprintf(saved_error, sizeof(saved_error), "%s", last_error_);
            end();
            std::snprintf(last_error_, sizeof(last_error_), "%s", saved_error);
            return prep;
        }
        if (detected_panel_ == Tab5PanelKind::Unknown) {
            panel_state_ = SlotState::Failed;
            touch_state_ = SlotState::Failed;
            return {};
        }
        panel_state_ = initDisplay(options) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            display_ = display_device_.handle();
        }
        touch_state_ = initTouch() ? SlotState::Ready : SlotState::Failed;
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
        touch_gt911_.end();
        touch_st7123_.end();
        display_ = {};
        releaseDisplayResources();
        (void)i2c_bus_.close();
        if (hal_ != nullptr && tp_int_used_) {
            auto tp_int = hal_->Gpio.tryGetPin(kPinTpInt);
            if (tp_int.has_value()) {
                (void)tp_int->setMode(types::gpio_mode_t::Input);
            }
        }
        // PI4IO reset bits are left released on end(), matching CoreP4X IOE1 behavior,
        // so other shared expander functions are untouched and the next begin() pulses reset cleanly.
        tp_int_used_    = false;
        detected_panel_ = Tab5PanelKind::Unknown;
        hal_            = nullptr;
        board_id_       = kBoardIdUnknown;
        pmic_kind_      = PmicKind::Unknown;
        panel_kind_     = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    using EspLcdDisplay       = variants::frameworks::espidf::display::EspLcdDisplay;
    using EspLcdDisplayConfig = variants::frameworks::espidf::display::EspLcdDisplayConfig;
    using EspPpaBlitter       = variants::frameworks::espidf::display::EspPpaBlitter;
    using EspPpaBlitterConfig = variants::frameworks::espidf::display::EspPpaBlitterConfig;
#if defined(LHAL_V2_HAS_ESP_LEDC_BACKLIGHT)
    using BacklightProvider = variants::frameworks::espidf::display::EspLedcBacklight;
#else
    using BacklightProvider = display::GpioBacklight;
#endif

    struct DsiTiming {
        uint16_t lane_mbps;
        uint8_t dpi_freq_mhz;
        uint16_t hbp, hpw, hfp;
        uint16_t vbp, vpw, vfp;
    };

    static constexpr PanelKind commonPanelKind(Tab5PanelKind kind) noexcept
    {
        switch (kind) {
            case Tab5PanelKind::Ili9881c:
                return PanelKind::Ili9881c;
            case Tab5PanelKind::St7123:
                return PanelKind::St7123;
            case Tab5PanelKind::St7121:
                return PanelKind::St7121;
            default:
                return PanelKind::Unknown;
        }
    }

    static constexpr DsiTiming timingFor(Tab5PanelKind kind) noexcept
    {
        switch (kind) {
            case Tab5PanelKind::St7121:
                return DsiTiming{900u, 70u, 40u, 2u, 40u, 24u, 20u, 200u};
            case Tab5PanelKind::St7123:
                return DsiTiming{1040u, 80u, 40u, 2u, 40u, 8u, 2u, 220u};
            case Tab5PanelKind::Ili9881c:
            default:
                return DsiTiming{1040u, 80u, 140u, 40u, 40u, 20u, 4u, 20u};
        }
    }

    Hal* hal_                     = nullptr;
    bool tp_int_used_             = false;
    Tab5PanelKind detected_panel_ = Tab5PanelKind::Unknown;
    bus::OwnedBus<i2c::BusHandle> i2c_bus_{};
    BacklightProvider backlight_dev_{};
    drivers::touch::Gt911Touch touch_gt911_{};
    drivers::touch::St7123Touch touch_st7123_{};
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

    result_t<void> preparePowerAndDetectPanel(Hal& hal)
    {
        // Keep backlight off during reset, panel detection, init, and initial clear.
#if defined(LHAL_V2_HAS_ESP_LEDC_BACKLIGHT)
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, kBlFreqHz, kBlLedcChannel, true, 0u);
#else
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, true, 0u);
#endif
        if (bl_st != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "backlight.begin err=%d", static_cast<int>(bl_st));
            return make_unexpected(static_cast<error::error_t>(bl_st));
        }
        brightness_ = backlight_dev_.handle();

        auto i2c = i2c_bus_.acquireOpen(hal.I2C, i2c::BusConfig{}.setPinSda(kPinI2cSda).setPinScl(kPinI2cScl));
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }

        i2c::MasterAccessor pi4io1{i2c_bus_.handle(),
                                   i2c::MasterAccessConfig{}.setAddress(kAddrPi4io1).setFreq(kI2cFreqHz)};
        i2c::MasterAccessor pi4io2{i2c_bus_.handle(),
                                   i2c::MasterAccessConfig{}.setAddress(kAddrPi4io2).setFreq(kI2cFreqHz)};
        const auto id1 = pi4io1.readRegister8(kPi4ioRegChipId);
        const auto id2 = pi4io2.readRegister8(kPi4ioRegChipId);
        if (!id1.has_value() || !id2.has_value() || !isPi4ioId(id1.value()) || !isPi4ioId(id2.value())) {
            std::snprintf(last_error_, sizeof(last_error_), "PI4IO ID check failed");
            return make_unexpected(error::error_t::IO_ERROR);
        }

        // Hold TP_INT (GPIO23) high during touch reset release so GT911 latches I2C addr 0x14.
        auto tp_int = hal.Gpio.tryGetPin(kPinTpInt);
        if (tp_int.has_value()) {
            (void)tp_int->write(true);
            (void)tp_int->setMode(types::gpio_mode_t::Output);
            (void)tp_int->write(true);
            tp_int_used_ = true;
        }

        // Modify ONLY bit4 (LCD_RST) and bit5 (TP_RST) on PI4IO #1 (0x43); never write 0x44
        // or other power/peripheral bits. Set output levels before enabling output direction.
        result_t<void> res{};
        const auto upd = [&](uint8_t reg, uint8_t clr, uint8_t set) {
            if (res.has_value()) res = checkUpdate(last_error_, pi4io1.modifyRegister8(reg, clr, set));
        };
        // Do not leave the panel and the touch controller in reset when a step fails.
        const auto fail = [&]() -> result_t<void> {
            (void)pi4io1.modifyRegister8(kPi4ioRegOutState, 0x00u, kPi4ioMaskLcdTpRst);
            if (tp_int.has_value()) (void)tp_int->setMode(types::gpio_mode_t::Input);
            return res;
        };
        upd(kPi4ioRegOutState, kPi4ioMaskLcdTpRst, 0x00u);  // Assert reset (low)
        upd(kPi4ioRegOutHighZ, kPi4ioMaskLcdTpRst, 0x00u);  // Push-pull active
        upd(kPi4ioRegIoDir, 0x00u, kPi4ioMaskLcdTpRst);     // Direction = output
        if (!res.has_value()) return fail();
        runtime::delayMs(10u);
        upd(kPi4ioRegOutState, 0x00u, kPi4ioMaskLcdTpRst);  // Release reset (high)
        if (!res.has_value()) return fail();
        runtime::delayMs(5u);
        if (tp_int.has_value()) {
            (void)tp_int->setMode(types::gpio_mode_t::Input);
        }
        runtime::delayMs(100u);

        board_id_       = kBoardId;
        detected_panel_ = detectPanelViaTouch();
        panel_kind_     = commonPanelKind(detected_panel_);
        if (detected_panel_ == Tab5PanelKind::Unknown) {
            std::snprintf(last_error_, sizeof(last_error_), "Tab5 panel detect failed (no ST FW 1/3 or GT911 ACK)");
        }
        return {};
    }

    // Ask with probe() first. A read from an absent address makes ESP-IDF 5.x reset the
    // bus, and the GT911 does not acknowledge the first transfer after that reset.
    Tab5PanelKind detectPanelViaTouch() noexcept
    {
        i2c::MasterAccessor st_ack{
            i2c_bus_.handle(),
            i2c::MasterAccessConfig{}.setAddress(drivers::touch::St7123Touch::kDefaultAddr).setFreq(kI2cFreqHz)};
        lhal_if::v2::I2cDevice st_dev{};
        (void)st_dev.begin(i2c_bus_.handle(), drivers::touch::St7123Touch::kDefaultAddr, kI2cFreqHz, false, 50000u);
        i2c::MasterAccessor gt_dev{
            i2c_bus_.handle(),
            i2c::MasterAccessConfig{}.setAddress(drivers::touch::Gt911Touch::kDefaultAddr1).setFreq(kI2cFreqHz)};
        static constexpr uint8_t kFwReg[2] = {0x00u, 0x00u};

        for (int attempt = 0; attempt < 60; ++attempt) {
            if (st_ack.probe().has_value()) {
                uint8_t fw_ver  = 0u;
                const bool ok   = st_dev.writeThenRead(kFwReg, sizeof(kFwReg), &fw_ver, 1u) == LHAL_IF_V2_OK;
                const auto kind = classifyTab5Panel(ok, fw_ver, false);
                if (kind != Tab5PanelKind::Unknown) return kind;
            } else if (gt_dev.probe().has_value()) {
                return classifyTab5Panel(false, 0u, true);
            }
            runtime::delayMs(10u);
        }
        return Tab5PanelKind::Unknown;
    }

    bool sendDsiTable(const uint8_t* params)
    {
        size_t len = 0u;
        while ((len = params[0]) != 0u) {
            const esp_err_t err = esp_lcd_panel_io_tx_param(dbi_io_, params[1], &params[2], len - 1u);
            if (err != ESP_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "dsi tx_param 0x%02x err=0x%x", params[1],
                              static_cast<unsigned>(err));
                return false;
            }
            params += len + 1u;
        }
        return true;
    }

    bool sendDsiCmd(uint8_t cmd, const uint8_t* data = nullptr, size_t len = 0u)
    {
        const esp_err_t err = esp_lcd_panel_io_tx_param(dbi_io_, cmd, data, len);
        if (err != ESP_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "dsi cmd 0x%02x err=0x%x", cmd, static_cast<unsigned>(err));
            return false;
        }
        return true;
    }

    bool initPanelController()
    {
        const uint8_t colmod     = 0x55u;  // RGB565, as the DPI stream
        const uint8_t madctl_rgb = 0x00u;  // RGB, upright (all 3 Tab5 panels use rotation_offset=0, rgb_order=1)
        const uint8_t teon_param = 0x00u;

        if (detected_panel_ == Tab5PanelKind::Ili9881c) {
            static constexpr uint8_t kPage0[3] = {0x98u, 0x81u, 0x00u};
            if (!sendDsiTable(kIli9881cInitLane2)) return false;
            if (!sendDsiCmd(0xFFu, kPage0, sizeof(kPage0))) return false;
            if (!sendDsiCmd(0x11u)) return false;  // SLPOUT
            runtime::delayMs(120u);
            if (!sendDsiTable(kIli9881cInitPage3)) return false;
            if (!sendDsiTable(kIli9881cInitPage4And1)) return false;
            if (!sendDsiCmd(0x36u, &madctl_rgb, 1u)) return false;
            if (!sendDsiCmd(0x3Au, &colmod, 1u)) return false;
            if (!sendDsiCmd(0x35u)) return false;
            if (!sendDsiCmd(0xFEu)) return false;
            return sendDsiCmd(0x29u);  // DISPON
        }
        if (detected_panel_ == Tab5PanelKind::St7123) {
            if (!sendDsiTable(kSt7123InitSetup)) return false;
            if (!sendDsiCmd(0x36u, &madctl_rgb, 1u)) return false;
            if (!sendDsiCmd(0x3Au, &colmod, 1u)) return false;
            if (!sendDsiCmd(0x29u)) return false;  // DISPON
            if (!sendDsiCmd(0x35u, &teon_param, 1u)) return false;
            if (!sendDsiCmd(0x11u)) return false;  // SLPOUT
            runtime::delayMs(120u);
            return true;
        }
        if (detected_panel_ == Tab5PanelKind::St7121) {
            if (!sendDsiTable(kSt7121InitSetup)) return false;
            if (!sendDsiCmd(0x36u, &madctl_rgb, 1u)) return false;
            if (!sendDsiCmd(0x3Au, &colmod, 1u)) return false;
            if (!sendDsiCmd(0x35u, &teon_param, 1u)) return false;
            if (!sendDsiCmd(0x11u)) return false;  // SLPOUT
            runtime::delayMs(120u);
            return sendDsiCmd(0x29u);  // DISPON
        }
        return false;
    }

    bool initDisplay(const BoardOptions& options)
    {
#if !defined(CONFIG_SPIRAM) || !CONFIG_SPIRAM
        (void)options;
        std::snprintf(last_error_, sizeof(last_error_), "Tab5 requires PSRAM enabled");
        return false;
#else
#if defined(CONFIG_SPIRAM_SPEED) && CONFIG_SPIRAM_SPEED <= 80
        LHAL_LOGE("tab5", "set the PSRAM speed to 200 MHz: the display cannot be refreshed from a slower one");
#endif
        const uint8_t fb_count = (options.frame_buffer_count == 0u) ? 1u : options.frame_buffer_count;
        const DsiTiming timing = timingFor(detected_panel_);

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
        bus_cfg.lane_bit_rate_mbps = timing.lane_mbps;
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
        dpi_cfg.dpi_clock_freq_mhz = timing.dpi_freq_mhz;
#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        dpi_cfg.in_color_format  = LCD_COLOR_FMT_RGB565;
        dpi_cfg.out_color_format = LCD_COLOR_FMT_RGB565;
#else
        dpi_cfg.pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565;
#endif
        dpi_cfg.num_fbs                        = fb_count;
        dpi_cfg.video_timing.h_size            = kScreenW;
        dpi_cfg.video_timing.v_size            = kScreenH;
        dpi_cfg.video_timing.hsync_back_porch  = timing.hbp;
        dpi_cfg.video_timing.hsync_pulse_width = timing.hpw;
        dpi_cfg.video_timing.hsync_front_porch = timing.hfp;
        dpi_cfg.video_timing.vsync_back_porch  = timing.vbp;
        dpi_cfg.video_timing.vsync_pulse_width = timing.vpw;
        dpi_cfg.video_timing.vsync_front_porch = timing.vfp;
#if !defined(ESP_IDF_VERSION) || ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
        dpi_cfg.flags.use_dma2d = false;
#endif
        // Set up the controller before the video starts: with the video running, every command
        // waits for the next frame (ILI9881C takes about 200 commands).
        if (esp_lcd_new_panel_dpi(dsi_bus_, &dpi_cfg, &dpi_panel_) != ESP_OK || !initPanelController() ||
            esp_lcd_panel_init(dpi_panel_) != ESP_OK) {
            if (last_error_[0] == '\0') {
                std::snprintf(last_error_, sizeof(last_error_), "Tab5 DPI panel init failed");
            }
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
        disp_cfg.setBlitter(blitter_->handle()).setBrightness(brightness_);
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
#endif
    }

    bool initTouch()
    {
        if (detected_panel_ == Tab5PanelKind::Ili9881c) {
            // GT911 loads its configuration only after INT is held low for 50 ms following the reset.
            auto tp_int = hal_->Gpio.tryGetPin(kPinTpInt);
            if (tp_int.has_value()) {
                (void)tp_int->write(false);
                (void)tp_int->setMode(types::gpio_mode_t::Output);
                (void)tp_int->write(false);
                runtime::delayMs(50u);
                (void)tp_int->setMode(types::gpio_mode_t::Input);
            }
            drivers::touch::Gt911Config cfg{};
            cfg.i2c_addr     = drivers::touch::Gt911Touch::kDefaultAddr1;
            cfg.freq_hz      = kTouchFreqHz;
            cfg.lock_wait_us = 50000u;
            cfg.min_x        = 0;
            cfg.max_x        = kScreenW - 1;
            cfg.min_y        = 0;
            cfg.max_y        = kScreenH - 1;
            cfg.max_points   = 5u;
            const auto rc    = touch_gt911_.begin(i2c_bus_.handle(), cfg);
            if (rc != LHAL_IF_V2_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "Gt911Touch.begin err=%d", static_cast<int>(rc));
                return false;
            }
            touch_handle_ = touch_gt911_.handle();
            return true;
        }
        if (detected_panel_ == Tab5PanelKind::St7123 || detected_panel_ == Tab5PanelKind::St7121) {
            drivers::touch::St7123Config cfg{};
            cfg.i2c_addr     = drivers::touch::St7123Touch::kDefaultAddr;
            cfg.freq_hz      = kTouchFreqHz;
            cfg.lock_wait_us = 50000u;
            cfg.min_x        = 0;
            cfg.max_x        = kScreenW - 1;
            cfg.min_y        = 0;
            cfg.max_y        = kScreenH - 1;
            cfg.max_points   = 5u;
            const auto rc    = touch_st7123_.begin(i2c_bus_.handle(), cfg);
            if (rc != LHAL_IF_V2_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "St7123Touch.begin err=%d", static_cast<int>(rc));
                return false;
            }
            touch_handle_ = touch_st7123_.handle();
            return true;
        }
        return false;
    }
};

}  // namespace lhal::v2::boards::m5stack
