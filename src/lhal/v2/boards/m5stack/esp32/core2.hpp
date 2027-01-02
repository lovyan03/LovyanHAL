// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/audio/audio.hpp>
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/drivers/display/ili9342e.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/drivers/touch/chsc6540.hpp>
#include <lhal/v2/drivers/touch/ft6336u.hpp>
#include <esp_timer.h>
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
        return board_name_;
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        return probeAxpPmic(hal);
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
        hal_                = &hal;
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
        if (brightness_.valid()) {
            (void)brightness_.setLevel(0u);
        }
        audio_out_device_.end();
        audio_in_device_.end();
        audio_out_       = {};
        audio_in_        = {};
        spk_pa_token_    = 0u;
        brightness_      = {};
        backlight_token_ = 0u;
        backlight_level_ = 0u;
        touch_handle_    = {};
        display_         = {};
        touch_.end();
        tough_touch_.end();
        touch_int_ok_ = false;
        display_device_.end();
        (void)spi_bus_.close();
        (void)i2c_bus_.close();
        hal_                = nullptr;
        board_id_           = kBoardIdUnknown;
        pmic_kind_          = PmicKind::Unknown;
        panel_kind_         = PanelKind::Unknown;
        panel_probe_failed_ = false;
        board_name_         = "M5Stack Core2";
        panel_state_ = touch_state_ = audio_out_state_ = audio_in_state_ = SlotState::NotStarted;
        last_error_[0]                                                   = 0;
    }

private:
    Hal* hal_                 = nullptr;
    bool panel_probe_failed_  = false;
    const char* board_name_   = "M5Stack Core2";
    uint64_t backlight_token_ = 0u;
    uint16_t backlight_level_ = 0u;
    uint64_t spk_pa_token_    = 0u;

    static constexpr int kScreenW                    = 320;
    static constexpr int kScreenH                    = 240;
    static constexpr uint16_t kDefaultBacklightLevel = 51400u;  // ~200 / 255
    bus::OwnedBus<i2c::BusHandle> i2c_bus_{};
    drivers::touch::Ft6336uTouch touch_{};
    drivers::touch::Chsc6540Touch tough_touch_{};
    gpio::Pin touch_int_{};
    bool touch_int_ok_ = false;
    bus::OwnedBus<spi::BusHandle> spi_bus_{};
    display::PortableSpiDisplay display_device_{};
    // Core2/Tough share GPIO 0 between I2S WS (speaker) and PDM CLK (mic), so
    // playback and capture are mutually exclusive half-duplex streams.
    audio::I2sDuplexCoordinator audio_coord_{true};
    audio::I2sAudioOut audio_out_device_{};
    audio::PdmAudioIn audio_in_device_{};

    static lhal_if_v2_status_t opSetSpeakerPa(void* ctx, uint64_t token, bool on) noexcept
    {
        auto* self = static_cast<Core2*>(ctx);
        if (self == nullptr || self->spk_pa_token_ == 0u || self->spk_pa_token_ != token || !self->i2c_bus_.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        i2c::MasterAccessor axp{self->i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
        result_t<void> res{};
        if (self->pmic_kind_ == PmicKind::Axp192) {
            // AXP192 GPIO2 (reg 0x93): 0x06 = floating/high (PA ON), 0x05 = LOW (PA OFF).
            auto wr = axp.writeRegister8(0x93, on ? 0x06u : 0x05u);
            if (!wr.has_value()) res = make_unexpected(wr.error());
        } else if (self->pmic_kind_ == PmicKind::Axp2101) {
            // AXP2101 ALDO3 (reg 0x94 voltage, reg 0x90 bit 2 enable): 3.3V = 0x1C.
            if (on) {
                auto wr = axp.writeRegister8(0x94, 0x1Cu);
                if (!wr.has_value()) res = make_unexpected(wr.error());
                if (res.has_value()) res = axp.modifyRegister8(0x90, 0x00u, 0x04u);
            } else {
                res = axp.modifyRegister8(0x90, 0x04u, 0x00u);
            }
        } else {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return res.has_value() ? LHAL_IF_V2_OK : static_cast<lhal_if_v2_status_t>(res.error());
    }

    static constexpr audio::PaSwitchOps kSpeakerPaOps = {&Core2::opSetSpeakerPa};

    static lhal_if_v2_status_t opSetBacklightLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<Core2*>(ctx);
        if (self == nullptr || self->backlight_token_ == 0u || self->backlight_token_ != token ||
            !self->i2c_bus_.valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        i2c::MasterAccessor axp{self->i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
        const uint8_t b = scaleLevelToByte(level);
        result_t<void> res{};
        if (self->pmic_kind_ == PmicKind::Axp2101) {
            if (b > 0u) {
                const uint8_t v = static_cast<uint8_t>((b + 641u) >> 5);
                auto wr         = axp.writeRegister8(0x96, v);
                if (!wr.has_value()) res = make_unexpected(wr.error());
                if (res.has_value()) res = axp.modifyRegister8(0x90, 0x00, 0x10);
            } else {
                res = axp.modifyRegister8(0x90, 0x10, 0x00);
            }
        } else if (self->pmic_kind_ == PmicKind::Axp192 && self->board_id_ == board_id::kM5Tough) {
            if (b > 0u) {
                const uint8_t n = static_cast<uint8_t>(7u + (static_cast<uint32_t>(b) * 9u) / 256u);
                res             = axp.modifyRegister8(0x28, 0x0F, n);
                if (res.has_value()) res = axp.modifyRegister8(0x12, 0x00, 0x08);
            } else {
                res = axp.modifyRegister8(0x12, 0x08, 0x00);
            }
        } else if (self->pmic_kind_ == PmicKind::Axp192 && self->board_id_ == board_id::kM5StackCore2) {
            if (b > 0u) {
                const uint8_t v = static_cast<uint8_t>((b >> 3) + 72u);
                auto wr         = axp.writeRegister8(0x27, v);
                if (!wr.has_value()) res = make_unexpected(wr.error());
                if (res.has_value()) res = axp.modifyRegister8(0x12, 0x00, 0x02);
            } else {
                res = axp.modifyRegister8(0x12, 0x02, 0x00);
            }
        } else {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!res.has_value()) {
            return static_cast<lhal_if_v2_status_t>(res.error());
        }
        self->backlight_level_ = level;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetBacklightLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<Core2*>(ctx);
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
        &Core2::opSetBacklightLevel,
        &Core2::opGetBacklightLevel,
    };

    // Power up, identify PMIC / panel variant / Core2 vs Tough, and bind the
    // backlight handle without initializing the display or touch device.
    result_t<void> preparePowerAndIdentify(Hal& hal)
    {
        auto i2c = i2c_bus_.acquireOpen(hal.I2C, i2c::BusConfig{}.setPinSda(21).setPinScl(22));
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }

        // Read PMIC chip ID before issuing any write (AXP192 vs AXP2101 registers differ).
        i2c::MasterAccessor axp{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
        auto ack = axp.probe();
        if (!ack.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "PMIC probe err=%d", static_cast<int>(ack.error()));
            return make_unexpected(ack.error());
        }
        auto id_res = axp.readRegister8(0x03);
        if (!id_res.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "PMIC ID read err=%d", static_cast<int>(id_res.error()));
            return make_unexpected(id_res.error());
        }
        const uint8_t pmic_id = id_res.value();
        if (pmic_id == 0x03u) {
            pmic_kind_ = PmicKind::Axp192;
        } else if (pmic_id == 0x4Au) {
            pmic_kind_ = PmicKind::Axp2101;
        } else {
            std::snprintf(last_error_, sizeof(last_error_), "Unknown PMIC id=0x%02x", pmic_id);
            return make_unexpected(error::error_t::IO_ERROR);
        }

        // Deselect TF/SD card CS (GPIO 4).
        auto sd_cs = hal.Gpio.tryGetPin(4);
        if (sd_cs.has_value()) {
            (void)sd_cs->setMode(types::gpio_mode_t::Output);
            (void)sd_cs->write(true);
        }

        result_t<void> res{};
        const auto step = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
            if (res.has_value()) res = checkUpdate(last_error_, dev.modifyRegister8(reg, clear_mask, set_mask));
        };
        const auto wr = [&](i2c::MasterAccessor& dev, uint8_t reg, uint8_t val) {
            if (res.has_value()) res = i2cWrite8(last_error_, dev, reg, val);
        };

        int64_t rst_release_us = 0;
        if (pmic_kind_ == PmicKind::Axp192) {
            // Keep both DCDC3 (Core2 BL) and LDO3 (Tough BL) off through reset and clear,
            // and keep speaker PA (GPIO2) off until audioOut().start() runs.
            step(axp, 0x12, 0x0A, 0x00);
            wr(axp, 0x93, 0x05);          // GPIO2 LOW (SPK_EN off)
            step(axp, 0x95, 0x8D, 0x84);  // GPIO4 output
            step(axp, 0x28, 0x00, 0xF0);  // LDO2 3.3V
            step(axp, 0x12, 0x00, 0x04);  // LDO2 enable
            step(axp, 0x92, 0x07, 0x00);
            step(axp, 0x96, 0x02, 0x00);  // LCD_RST low
            step(axp, 0x94, 0x02, 0x00);
            if (!res.has_value()) return res;
            vTaskDelay(pdMS_TO_TICKS(20));
            step(axp, 0x96, 0x00, 0x02);  // LCD_RST high
            step(axp, 0x94, 0x00, 0x02);
            if (!res.has_value()) return res;
            rst_release_us = esp_timer_get_time();
        } else {
            // Core2 v1.1 (AXP2101): keep BLDO1 (backlight) and ALDO3 (SPK_EN) off, pulse ALDO2 (LCD_RST).
            step(axp, 0x90, 0x14, 0x00);
            step(axp, 0x23, 0x1F, 0x00);
            step(axp, 0x90, 0x00, 0x08);  // ALDO4
            step(axp, 0x80, 0x00, 0x05);
            wr(axp, 0x82, 0x12);
            wr(axp, 0x84, 0x6A);
            step(axp, 0x90, 0x02, 0x00);  // ALDO2 low
            if (!res.has_value()) return res;
            vTaskDelay(pdMS_TO_TICKS(20));
            step(axp, 0x90, 0x00, 0x02);  // ALDO2 high
            if (!res.has_value()) return res;
            rst_release_us = esp_timer_get_time();
        }

        // Wait at least 120 ms real elapsed time after reset release before panel probing.
        runtime::delayMs(130u);

        // Keep MISO wired (GPIO 38): SPI2 is shared with microSD and M-Bus on Core2/Tough.
        auto spi = spi_bus_.acquire(hal.SPI, spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(38));
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            panel_probe_failed_ = true;
        } else {
            prepareSharedSdSpi(hal, spi_bus_.handle(), 4, 5);
            auto is_e = drivers::display::probeIli9342e(spi_bus_.handle(), 5, 15);
            if (!is_e.has_value()) {
                std::snprintf(last_error_, sizeof(last_error_), "ILI9342 probe err=%d", static_cast<int>(is_e.error()));
                panel_probe_failed_ = true;
            } else {
                panel_kind_ = is_e.value() ? PanelKind::Ili9342E : PanelKind::Ili9342Default;
            }
        }

        // FT6336U Tpon/Trsi requires >= 300 ms after reset release before I2C responds reliably.
        const int64_t elapsed_ms = (esp_timer_get_time() - rst_release_us) / 1000;
        if (elapsed_ms < 320) {
            vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(320 - elapsed_ms)));
        }

        if (pmic_kind_ == PmicKind::Axp2101) {
            board_id_   = board_id::kM5StackCore2;
            board_name_ = "M5Stack Core2";
        } else {
            i2c::MasterAccessor touch38{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x38).setFreq(400000)};
            i2c::MasterAccessor touch2e{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(0x2E).setFreq(400000)};
            const auto res_38   = touch38.probe();
            const auto res_2e   = touch2e.probe();
            const auto out_38   = classifyProbeResult(res_38);
            const auto out_2e   = classifyProbeResult(res_2e);
            const auto detected = classifyAxp192Core2Family(out_38, out_2e);
            if (detected == board_id::kM5Tough) {
                board_id_   = board_id::kM5Tough;
                board_name_ = "M5Tough";
            } else if (detected == board_id::kM5StackCore2) {
                board_id_   = board_id::kM5StackCore2;
                board_name_ = "M5Stack Core2";
            } else if (out_38 == ProbeOutcome::Fault) {
                std::snprintf(last_error_, sizeof(last_error_), "Touch 0x38 probe err=%d",
                              static_cast<int>(res_38.error()));
                return make_unexpected(res_38.error());
            } else if (out_2e == ProbeOutcome::Fault) {
                std::snprintf(last_error_, sizeof(last_error_), "Touch 0x2E probe err=%d",
                              static_cast<int>(res_2e.error()));
                return make_unexpected(res_2e.error());
            } else {
                std::snprintf(last_error_, sizeof(last_error_), "Ambiguous AXP192 touch probe 0x38=%u 0x2E=%u",
                              static_cast<unsigned>(out_38), static_cast<unsigned>(out_2e));
                return make_unexpected(error::error_t::IO_ERROR);
            }
        }

        backlight_token_ = display::nextToken();
        backlight_level_ = 0u;
        brightness_      = display::BrightnessHandle{this, &kBrightnessOps, backlight_token_};
        return {};
    }

    void initDevices(Hal& hal)
    {
        panel_state_ = (!panel_probe_failed_ && initDisplay()) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) display_ = display_device_.handle();
        if (board_id_ == board_id::kM5Tough) {
            touch_state_ = initToughTouch(hal) ? SlotState::Ready : SlotState::Failed;
        } else {
            touch_state_ = initTouch(hal) ? SlotState::Ready : SlotState::Failed;
        }
        initAudio(hal);
    }

    void initAudio(Hal& hal)
    {
        spk_pa_token_ = audio::nextToken();
        audio::I2sAudioOutConfig out_cfg{};
        out_cfg.default_format      = {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        out_cfg.pa_switch           = audio::PaSwitchHandle{this, &kSpeakerPaOps, spk_pa_token_};
        out_cfg.pa_enable_delay_ms  = 20u;
        out_cfg.pa_disable_delay_ms = 5u;
        out_cfg.coordinator         = &audio_coord_;
        const auto i2s_cfg          = i2s::BusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2);
        if (audio_out_device_.begin(hal.I2S, i2s_cfg, out_cfg) == LHAL_IF_V2_OK) {
            audio_out_       = audio_out_device_.handle();
            audio_out_state_ = SlotState::Ready;
        } else {
            audio_out_state_ = SlotState::Failed;
        }

        audio::PdmAudioInConfig in_cfg{};
        in_cfg.default_format = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        in_cfg.coordinator    = &audio_coord_;
        const auto pdm_cfg    = pdm::BusConfig{}.setPinClk(0).setPinDin(34);
        if (audio_in_device_.begin(hal.PDM, pdm_cfg, in_cfg) == LHAL_IF_V2_OK) {
            audio_in_       = audio_in_device_.handle();
            audio_in_state_ = SlotState::Ready;
        } else {
            audio_in_state_ = SlotState::Failed;
        }
    }

    static bool readTouchIntActive(void* ctx) noexcept
    {
        return !static_cast<Core2*>(ctx)->touch_int_.read();
    }

    bool initToughTouch(Hal& hal)
    {
        auto int_pin = hal.Gpio.tryGetPin(39);
        if (int_pin.has_value()) {
            touch_int_    = int_pin.value();
            touch_int_ok_ = touch_int_.setMode(types::gpio_mode_t::Input).has_value();
        }
        drivers::touch::Chsc6540Config cfg{};
        cfg.i2c_addr        = 0x2Eu;
        cfg.freq_hz         = 400000u;
        cfg.lock_wait_us    = 50000u;
        cfg.min_x           = 0;
        cfg.max_x           = kScreenW - 1;
        cfg.min_y           = 0;
        cfg.max_y           = kScreenH - 1;
        cfg.max_points      = 2u;
        cfg.read_int_active = touch_int_ok_ ? &readTouchIntActive : nullptr;
        cfg.gpio_ctx        = this;
        const auto rc       = tough_touch_.begin(i2c_bus_.handle(), cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Chsc6540Touch.begin err=%d", static_cast<int>(rc));
            return false;
        }
        touch_handle_ = tough_touch_.handle();
        return true;
    }

    bool initTouch(Hal& hal)
    {
        auto int_pin = hal.Gpio.tryGetPin(39);
        if (int_pin.has_value()) {
            touch_int_    = int_pin.value();
            touch_int_ok_ = touch_int_.setMode(types::gpio_mode_t::Input).has_value();
        }
        drivers::touch::Ft6336uConfig cfg{};
        cfg.i2c_addr        = 0x38u;
        cfg.freq_hz         = 400000u;
        cfg.lock_wait_us    = 50000u;
        cfg.min_x           = 0;
        cfg.max_x           = kScreenW - 1;
        cfg.min_y           = 0;
        cfg.max_y           = kScreenH - 1;
        cfg.max_points      = 2u;
        cfg.read_int_active = touch_int_ok_ ? &readTouchIntActive : nullptr;
        cfg.gpio_ctx        = this;
        const auto rc       = touch_.begin(i2c_bus_.handle(), cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "Ft6336uTouch.begin err=%d", static_cast<int>(rc));
            return false;
        }
        touch_handle_ = touch_.handle();
        return true;
    }

    bool initDisplay()
    {
        (void)brightness_.setEnabled(false);

        auto cfg                 = display::SpiPanelConfig::withDcPin(15, kScreenW, kScreenH);
        cfg.pin_cs               = 5;
        cfg.freq_hz              = 40000000u;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = true;
        cfg.native_format        = lhal_if_v2_pixel_format_rgb565_be();
        cfg.temp_alloc_max_bytes = 0u;
        cfg.window_cache         = display::WindowCache::PerAxis;
        cfg.brightness           = brightness_;

        auto rc = display_device_.attach(spi_bus_.handle(), cfg);
        if (rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "PortableSpiDisplay.attach err=%d", static_cast<int>(rc));
            return false;
        }
        // Hardware reset already completed in preparePowerAndIdentify(); skip SWRESET.
        if (panel_kind_ == PanelKind::Ili9342E) {
            rc = display_device_.sendCommands(drivers::display::kIli9342eSetupCmds);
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
        const auto bl_rc = brightness_.setLevel(kDefaultBacklightLevel);
        if (bl_rc != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "backlight setLevel err=%d", static_cast<int>(bl_rc));
        }
        return true;
    }
};

}  // namespace lhal::v2::boards::m5stack
