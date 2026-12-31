// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/drivers/display/ili9342e.hpp>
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

    /// Probing sequence: excludes AXP PMIC boards first, checks external pull-ups on
    /// {SD_CS, SCLK, MOSI} when SPI is not already open, ensures LCD_RST (GPIO 33)
    /// is released High (required on early TN panels without an external pull-up)
    /// without issuing a reset pulse or 130 ms wait, and reads MIPI DCS RDDID
    /// (0x04 == 0xE3) after a 1 ms settle. If the initial read succeeds with an
    /// unexpected length or ID (not on SPI I/O error), it runs shared SD SPI
    /// preparation, waits 10 ms for panel reset release settle, and retries RDDID
    /// once. Fast-path Match does not run SD preparation (begin() handles
    /// best-effort SD SPI preparation and full panel init). On NoMatch /
    /// Indeterminate, probe-configured pins ({LCD_CS, SD_CS, SCLK, MOSI, LCD_RST})
    /// are restored to Input; on Match they stay configured for begin().
    static ProbeResult probe(Hal& hal) noexcept
    {
        if (!detail::requireLocalHal(hal).has_value()) {
            return ProbeResult::Indeterminate;
        }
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
        auto spi_res =
            hal.SPI.acquireTracked(spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso));
        if (!spi_res.has_value()) {
            return ProbeResult::Indeterminate;
        }
        auto spi_bus   = spi_res.value().handle;
        bool spi_owned = spi_res.value().created;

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

            spi_res =
                hal.SPI.acquireTracked(spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso));
            if (!spi_res.has_value()) {
                restoreProbePins();
                return ProbeResult::Indeterminate;
            }
            spi_bus   = spi_res.value().handle;
            spi_owned = spi_res.value().created;
        }

        // Ensure LCD reset (GPIO 33) is High while leaving backlight (GPIO 32) untouched.
        // Early TN panels lack an external pull-up on GPIO 33 and boot held in reset;
        // driving High releases reset immediately without pulsing or waiting 130 ms.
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

        // MIPI DCS RDDID (0x04) on ILI9342 uses 1 dummy bit (unlike DDh/CBh).
        markTouched(kPinCs);
        const auto id_cfg = spi::MasterAccessConfig{}
                                .setupWithPinDc(kPinDc)
                                .setPinCs(kPinCs)
                                .setDataPath(spi::DataPath::HalfDuplexSharedMosi)
                                .setFreq(drivers::display::kIli9342eProbeFreqHz)
                                .setReadDummyCycles(1u);
        auto readRddid = [&](uint8_t& id_out) noexcept -> result_t<size_t> {
            uint8_t buf[1]{};
            spi::MasterAccessor dev{spi_bus, id_cfg};
            auto res = dev.readCommandData(0x04u, data::DataSpan{buf, 1u});
            if (res.has_value() && res.value() == 1u) {
                id_out = buf[0];
            }
            return res;
        };

        uint8_t id04            = 0u;
        result_t<size_t> id_res = readRddid(id04);
        bool matched            = (id_res.has_value() && id_res.value() == 1u && id04 == 0xE3u);
        if (id_res.has_value() && !matched) {
            // Fall back only when the immediate SPI read succeeded but did not
            // yield 0xE3 (uninitialized SD card disturbing the bus, or an early
            // TN panel still within its post-reset settle window).
            markTouched(kPinSdCs);
            prepareSharedSdSpi(hal, spi_bus, kPinSdCs, kPinCs);
            runtime::delayMs(10u);
            id04    = 0u;
            id_res  = readRddid(id04);
            matched = (id_res.has_value() && id_res.value() == 1u && id04 == 0xE3u);
        }
        if (spi_owned && !hal.SPI.close(spi_bus).has_value()) {
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        if (!id_res.has_value()) {
            restoreProbePins();
            return ProbeResult::Indeterminate;
        }
        if (!matched) {
            restoreProbePins();
        }
        return matched ? ProbeResult::Match : ProbeResult::NoMatch;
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
        initDevices();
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
    bool panel_probe_failed_ = false;
    bool ips_panel_          = false;
    bus::OwnedBus<spi::BusHandle> spi_bus_{};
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
        brightness_ = backlight_dev_.handle();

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

        auto spi =
            spi_bus_.acquire(hal.SPI, spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso));
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "SPI.acquire err=%d", static_cast<int>(spi.error()));
            panel_probe_failed_ = true;
        } else {
            prepareSharedSdSpi(hal, spi_bus_.handle(), kPinSdCs, kPinCs);
            auto is_e = drivers::display::probeIli9342e(spi_bus_.handle(), kPinCs, kPinDc);
            if (!is_e.has_value()) {
                std::snprintf(last_error_, sizeof(last_error_), "ILI9342 probe err=%d", static_cast<int>(is_e.error()));
                panel_probe_failed_ = true;
            } else {
                panel_kind_ = is_e.value() ? PanelKind::Ili9342E : PanelKind::Ili9342Default;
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
        (void)brightness_.setEnabled(false);

        auto cfg                 = display::SpiPanelConfig::withDcPin(kPinDc, kScreenW, kScreenH);
        cfg.pin_cs               = kPinCs;
        cfg.freq_hz              = 40000000u;
        cfg.spi_mode             = 0u;
        cfg.bgr_order            = true;
        cfg.invert_color         = ips_panel_;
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
