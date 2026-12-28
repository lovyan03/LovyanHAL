// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/panels/ili9342.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_ledc_backlight.hpp>

#include <cstdio>

namespace lhal::v2::boards::m5stack {

/// M5Stack Core (BASIC / GRAY / GO / FIRE, ESP32-D0WDQ6, board_id = 1).
class CoreStack final : public BoardDevices {
public:
    CoreStack()                            = default;
    CoreStack(const CoreStack&)            = delete;
    CoreStack& operator=(const CoreStack&) = delete;
    ~CoreStack()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5Stack";
    }

    bool isIps() const noexcept
    {
        return ips_panel_;
    }

    static ProbeResult probe(Hal& hal) noexcept
    {
        // Exclude Core2 / M5Tough / Station without touching shared SPI/LCD pins.
        const auto axp = probeAxpPmic(hal);
        if (axp == ProbeResult::Match) {
            return ProbeResult::NoMatch;
        }
        if (axp == ProbeResult::Indeterminate) {
            return ProbeResult::Indeterminate;
        }

        // Check whether an SPI bus on these pins is already open before probing pulls:
        // switching active CLK/MOSI pins to GPIO input would break the caller's bus.
        bool spi_owned = false;
        auto spi_res   = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso), spi_owned);
        if (!spi_res.has_value()) {
            return ProbeResult::Indeterminate;
        }
        auto spi_bus = spi_res.value();

        types::gpio_number_t touched[5]{};
        size_t touched_n = 0u;
        auto markTouched = [&](types::gpio_number_t p) noexcept {
            for (size_t i = 0u; i < touched_n; ++i) {
                if (touched[i] == p) return;
            }
            if (touched_n < (sizeof(touched) / sizeof(touched[0]))) {
                touched[touched_n++] = p;
            }
        };
        auto restoreProbePins = [&]() noexcept {
            for (size_t i = 0u; i < touched_n; ++i) {
                auto pin = hal.Gpio.tryGetPin(touched[i]);
                if (pin.has_value()) {
                    (void)pin->setMode(types::gpio_mode_t::Input);
                }
            }
            touched_n = 0u;
        };

        if (spi_owned) {
            if (!hal.SPI.close(spi_bus).has_value()) {
                return ProbeResult::Indeterminate;
            }
            spi_owned = false;
            spi_bus   = {};

            // Hold LCD CS high while checking external SD pull-ups on {4, 18, 23}.
            auto lcd_cs = hal.Gpio.tryGetPin(kPinCs);
            if (!lcd_cs.has_value()) {
                return ProbeResult::Indeterminate;
            }
            markTouched(kPinCs);
            (void)lcd_cs->write(true);
            if (!lcd_cs->setMode(types::gpio_mode_t::Output).has_value()) {
                restoreProbePins();
                return ProbeResult::Indeterminate;
            }
            (void)lcd_cs->write(true);

            for (types::gpio_number_t p : {kPinSdCs, kPinSclk, kPinMosi}) {
                auto pin = hal.Gpio.tryGetPin(p);
                if (!pin.has_value()) {
                    restoreProbePins();
                    return ProbeResult::Indeterminate;
                }
                markTouched(p);
                if (!pin->setMode(types::gpio_mode_t::InputPulldown).has_value()) {
                    restoreProbePins();
                    return ProbeResult::Indeterminate;
                }
                runtime::delayMs(1u);
                const bool pd_high = pin->read();
                if (!pin->setMode(types::gpio_mode_t::InputPullup).has_value()) {
                    restoreProbePins();
                    return ProbeResult::Indeterminate;
                }
                runtime::delayMs(1u);
                const bool pu_high = pin->read();
                if (!pd_high || !pu_high) {
                    restoreProbePins();
                    return ProbeResult::NoMatch;
                }
            }

            spi_res = bus::detail::PoolBusAcquisition::acquire(
                hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso), spi_owned);
            if (!spi_res.has_value()) {
                restoreProbePins();
                return ProbeResult::Indeterminate;
            }
            spi_bus = spi_res.value();
        }

        // Pulse LCD reset (GPIO 33) while leaving backlight (GPIO 32) untouched.
        auto rst = hal.Gpio.tryGetPin(kPinRst);
        if (!rst.has_value()) {
            if (spi_owned) (void)hal.SPI.close(spi_bus);
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        markTouched(kPinRst);
        (void)rst->write(true);
        if (!rst->setMode(types::gpio_mode_t::Output).has_value()) {
            if (spi_owned) (void)hal.SPI.close(spi_bus);
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        (void)rst->write(true);
        runtime::delayMs(1u);
        (void)rst->write(false);
        runtime::delayMs(2u);
        (void)rst->write(true);
        runtime::delayMs(130u);

        markTouched(kPinSdCs);
        markTouched(kPinCs);
        prepareSharedSdSpi(hal, spi_bus, kPinSdCs, kPinCs);

        // MIPI DCS RDDID (0x04) on ILI9342 uses 1 dummy bit (unlike DDh/CBh).
        const auto id_cfg = spi::MasterAccessConfig{}
                                .setupWithPinDc(kPinDc)
                                .setPinCs(kPinCs)
                                .setDataPath(spi::DataPath::HalfDuplexSharedMosi)
                                .setFreq(display::panels::ili9342::kDefaultProbeFreqHz)
                                .setReadDummyCycles(1u);
        uint8_t id04[1]{};
        result_t<size_t> id_res = make_unexpected(error::error_t::IO_ERROR);
        {
            spi::MasterAccessor dev{spi_bus, id_cfg};
            id_res = dev.readCommandData(0x04u, data::DataSpan{id04, 1u});
        }
        if (spi_owned && !hal.SPI.close(spi_bus).has_value()) {
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        if (!id_res.has_value()) {
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        const bool matched = (id_res.value() == 1u && id04[0] == 0xE3u);
        if (!matched) {
            restoreProbePins();
        }
        return matched ? ProbeResult::Match : ProbeResult::NoMatch;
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
        initDevices();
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
        if (hal_ && spi_owned_) {
            (void)hal_->SPI.close(spi_bus_);
        }
        spi_owned_          = false;
        spi_bus_            = {};
        hal_                = nullptr;
        board_id_           = kBoardIdUnknown;
        pmic_kind_          = PmicKind::Unknown;
        panel_kind_         = PanelKind::Unknown;
        panel_probe_failed_ = false;
        ips_panel_          = false;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    static constexpr types::gpio_number_t kPinSclk   = 18;
    static constexpr types::gpio_number_t kPinMosi   = 23;
    static constexpr types::gpio_number_t kPinMiso   = 19;
    static constexpr types::gpio_number_t kPinDc     = 27;
    static constexpr types::gpio_number_t kPinCs     = 14;
    static constexpr types::gpio_number_t kPinRst    = 33;
    static constexpr types::gpio_number_t kPinBl     = 32;
    static constexpr types::gpio_number_t kPinSdCs   = 4;
    static constexpr int kScreenW                    = 320;
    static constexpr int kScreenH                    = 240;
    static constexpr uint16_t kDefaultBacklightLevel = 51400u;  // ~200 / 255

#if defined(LHAL_V2_HAS_ESP_LEDC_BACKLIGHT)
    using BacklightProvider = variants::frameworks::espidf::display::EspLedcBacklight;
#else
    using BacklightProvider = display::GpioBacklight;
#endif

    Hal* hal_                = nullptr;
    bool spi_owned_          = false;
    bool panel_probe_failed_ = false;
    bool ips_panel_          = false;
    spi::BusHandle spi_bus_{};
    BacklightProvider backlight_dev_{};
    display::PortableSpiDisplay display_device_{};

    result_t<void> preparePowerAndIdentify(Hal& hal)
    {
        // Start backlight at level 0 before reset, init, and initial clear.
        // Uses LEDC high-speed channel 7 / timer 3 (timer 3 is shared with channel 6).
#if defined(LHAL_V2_HAS_ESP_LEDC_BACKLIGHT)
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, 44100u, 7u, true, 0u);
#else
        const auto bl_st = backlight_dev_.begin(hal.Gpio, kPinBl, true, 0u);
#endif
        if (bl_st != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "backlight.begin err=%d", static_cast<int>(bl_st));
            return make_unexpected(static_cast<error::error_t>(bl_st));
        }
        backlight_ = backlight_dev_.handle();

        // Deselect shared SD card CS and LCD CS before toggling panel reset.
        for (types::gpio_number_t p : {kPinSdCs, kPinCs}) {
            auto pin = hal.Gpio.tryGetPin(p);
            if (pin.has_value()) {
                (void)pin->write(true);
                (void)pin->setMode(types::gpio_mode_t::Output);
                (void)pin->write(true);
            }
        }

        // Reset panel and sample GPIO 33 pull-up to distinguish IPS (invert=true) vs TN.
        auto rst = hal.Gpio.tryGetPin(kPinRst);
        if (!rst.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "RST pin get err=%d", static_cast<int>(rst.error()));
            return make_unexpected(rst.error());
        }
        (void)rst->write(true);
        auto rst_mode = rst->setMode(types::gpio_mode_t::Output);
        if (!rst_mode.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "RST mode err=%d", static_cast<int>(rst_mode.error()));
            return make_unexpected(rst_mode.error());
        }
        (void)rst->write(true);
        runtime::delayMs(1u);
        (void)rst->write(false);
        runtime::delayMs(2u);
        auto pd_mode = rst->setMode(types::gpio_mode_t::InputPulldown);
        if (!pd_mode.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "RST pulldown err=%d", static_cast<int>(pd_mode.error()));
            return make_unexpected(pd_mode.error());
        }
        (void)rst->write(true);
        ips_panel_ = rst->read();
        (void)rst->setMode(types::gpio_mode_t::Output);
        (void)rst->write(true);
        runtime::delayMs(130u);

        auto spi = bus::detail::PoolBusAcquisition::acquire(
            hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso), spi_owned_);
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            panel_probe_failed_ = true;
        } else {
            spi_bus_ = spi.value();
            prepareSharedSdSpi(hal, spi_bus_, kPinSdCs, kPinCs);
            auto variant = display::panels::ili9342::probeVariant(spi_bus_, kPinCs, kPinDc);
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

        board_id_  = board_id::kM5Stack;
        pmic_kind_ = PmicKind::Unknown;
        return {};
    }

    void initDevices()
    {
        panel_state_ = (!panel_probe_failed_ && initDisplay()) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            display_ = display_device_.handle();
        }
        touch_state_ = SlotState::NotStarted;
    }

    bool initDisplay()
    {
        (void)backlight_.setEnabled(false);

        auto cfg                 = display::SpiPanelConfig::withDcPin(kPinDc, kScreenW, kScreenH);
        cfg.pin_cs               = kPinCs;
        cfg.freq_hz              = 40000000u;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = ips_panel_;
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
