// SPDX-License-Identifier: MIT
#pragma once

#include "../i2c_util.hpp"

#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/display/aligned_framebuffer.hpp>
#include <lhal/v2/hal/display/display.hpp>
#include <lhal/v2/hal/display/setup_table.hpp>
#include <lhal/v2/hal/i2c/c_abi_adapter.hpp>
#include <lhal/v2/drivers/display/co5300.hpp>
#include <lhal/v2/drivers/touch/cst820.hpp>
#include <lhal/v2/drivers/touch/cst9217.hpp>
#include <lhal/v2/hal/runtime/runtime.hpp>
#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

#include <cstdio>

namespace lhal::v2::boards::m5stack {

/// Controller-specific setup command table for M5StopWatch CO5300 in
/// `[param_len | (0x80 for 120 ms delay), cmd, params...]` format, terminated
/// by `0xFF`. Standard DCS commands (SLPOUT, COLMOD, MADCTL, INVOFF, DISPON,
/// brightness 0x51) are intentionally omitted so callers control lifecycle
/// timing explicitly.
inline constexpr uint8_t kStopWatchCo5300SetupCmds[] = {
    1u, 0xC4u, 0x80u, 1u, 0x35u, 0x80u, 2u, 0x44u, 0x01u, 0xD2u, 1u, 0x53u, 0x20u, 0xFFu,
};
static_assert(display::leavesPanelConfigAlone(kStopWatchCo5300SetupCmds));

class StopWatch final : public BoardDevices {
public:
    static constexpr uint16_t kScreenW       = 466u;
    static constexpr uint16_t kScreenH       = 466u;
    static constexpr uint16_t kOffsetX       = 6u;
    static constexpr uint16_t kOffsetY       = 0u;
    static constexpr uint16_t kDefaultLevel  = 41120u;  // ~160 / 255 (0xA0)
    static constexpr uint32_t kI2cFreqHz     = 100000u;
    static constexpr uint32_t kTouchFreqHz   = 400000u;
    static constexpr uint32_t kDisplayFreqHz = 40000000u;
    static constexpr uint32_t kIoe1TimeoutMs = 2000u;
    static constexpr uint8_t kAddrRx8130     = 0x32u;
    static constexpr uint8_t kAddrBmi270     = 0x68u;
    static constexpr uint8_t kAddrPm1        = 0x6Eu;
    static constexpr uint8_t kAddrIoe1       = 0x4Fu;
    static constexpr uint8_t kAddrCst820     = 0x15u;
    static constexpr uint8_t kAddrCst9217    = 0x5Au;
    static constexpr uint8_t kAddrPaperTouch = 0x38u;
    static constexpr uint16_t kPm1DeviceId   = 0x2050u;

    static constexpr types::gpio_number_t kPinI2cSda = 47;
    static constexpr types::gpio_number_t kPinI2cScl = 48;
    static constexpr types::gpio_number_t kPinLcdClk = 40;
    static constexpr types::gpio_number_t kPinLcdIo0 = 41;
    static constexpr types::gpio_number_t kPinLcdIo1 = 42;
    static constexpr types::gpio_number_t kPinLcdIo2 = 46;
    static constexpr types::gpio_number_t kPinLcdIo3 = 45;
    static constexpr types::gpio_number_t kPinLcdCs  = 39;
    static constexpr types::gpio_number_t kPinLcdTe  = 38;
    static constexpr types::gpio_number_t kPinTpInt  = 13;
    static constexpr types::gpio_number_t kPinG12    = 12;

    StopWatch()                            = default;
    StopWatch(const StopWatch&)            = delete;
    StopWatch& operator=(const StopWatch&) = delete;
    ~StopWatch()
    {
        end();
    }

    const char* name() const noexcept
    {
        return "M5StopWatch";
    }

    drivers::display::Co5300QspiDisplay& rawPanel() noexcept
    {
        return panel_;
    }

    const drivers::display::Co5300QspiDisplay& rawPanel() const noexcept
    {
        return panel_;
    }

    /// MCU-based slaves (PM1 0x6E / IOE1 0x4F) can transiently NACK while
    /// processing a command. The ESP-IDF i2c_master driver reports that as
    /// I2C_BUS_ERROR, other backends as I2C_NO_ACK.
    template <typename Fn>
    static auto retryMcuSlaveI2c(Fn&& fn) noexcept -> decltype(fn())
    {
        const uint32_t start = runtime::millis();
        auto r               = fn();
        for (uint8_t attempt = 0u;
             !r.has_value() &&
             (r.error() == error::error_t::I2C_NO_ACK || r.error() == error::error_t::I2C_BUS_ERROR) && attempt < 20u &&
             static_cast<uint32_t>(runtime::millis() - start) < 20u;
             ++attempt) {
            runtime::delayMs(1u);
            r = fn();
        }
        return r;
    }

    /// Cold-boot-safe probe: does NOT require IOE1 (0x4F), which may take
    /// ~700 ms to answer after a cold power-on.
    static ProbeResult probe(Hal& hal) noexcept
    {
        if (!detail::requireLocalHal(hal).has_value()) {
            return ProbeResult::Indeterminate;
        }
        auto acquired = hal.I2C.acquireOpen(i2c::BusConfig{}.setPinSda(kPinI2cSda).setPinScl(kPinI2cScl));
        if (!acquired.has_value()) {
            return ProbeResult::Indeterminate;
        }
        const auto bus         = acquired.value().handle;
        const bool i2c_created = acquired.value().created;

        auto finish = [&](ProbeResult r) noexcept -> ProbeResult {
            if (i2c_created && !hal.I2C.close(bus).has_value()) {
                return ProbeResult::Indeterminate;
            }
            return r;
        };

        auto probeAck = [&](uint8_t addr) noexcept -> ProbeOutcome {
            i2c::MasterAccessor dev{bus, i2c::MasterAccessConfig{}.setAddress(addr).setFreq(kI2cFreqHz)};
            return classifyProbeResult(dev.probe());
        };

        // Shared signature with PaperMono: RX8130 (0x32), BMI270 (0x68), PM1 (0x6E ID 0x2050).
        for (const uint8_t addr : {kAddrRx8130, kAddrBmi270, kAddrPm1}) {
            const auto out = (addr == kAddrPm1) ? classifyProbeResult(retryMcuSlaveI2c([&] {
                i2c::MasterAccessor dev{bus, i2c::MasterAccessConfig{}.setAddress(addr).setFreq(kI2cFreqHz)};
                return dev.probe();
            }))
                                                : probeAck(addr);
            if (out == ProbeOutcome::Fault) return finish(ProbeResult::Indeterminate);
            if (out == ProbeOutcome::NoAck) return finish(ProbeResult::NoMatch);
        }

        i2c::MasterAccessor pm1{bus, i2c::MasterAccessConfig{}.setAddress(kAddrPm1).setFreq(kI2cFreqHz)};
        uint8_t id[2]{};
        const auto id_res = retryMcuSlaveI2c([&] { return pm1.readRegister(0x00u, id, sizeof(id)); });
        if (!id_res.has_value()) {
            return finish(ProbeResult::Indeterminate);
        }
        const uint16_t pm1_id = static_cast<uint16_t>(id[0] | (static_cast<uint16_t>(id[1]) << 8));
        if (pm1_id != kPm1DeviceId) {
            return finish(ProbeResult::NoMatch);
        }

        // Distinguish StopWatch (CST820 0x15 / CST9217 0x5A) from PaperMono (0x38).
        const auto tp15 = probeAck(kAddrCst820);
        if (tp15 == ProbeOutcome::Fault) return finish(ProbeResult::Indeterminate);
        const auto tp5a = probeAck(kAddrCst9217);
        if (tp5a == ProbeOutcome::Fault) return finish(ProbeResult::Indeterminate);
        const auto tp38 = probeAck(kAddrPaperTouch);
        if (tp38 == ProbeOutcome::Fault) return finish(ProbeResult::Indeterminate);

        const bool sw_touch = (tp15 == ProbeOutcome::Ack || tp5a == ProbeOutcome::Ack);
        const bool pm_touch = (tp38 == ProbeOutcome::Ack);
        if (sw_touch && !pm_touch) return finish(ProbeResult::Match);
        if (!sw_touch && pm_touch) return finish(ProbeResult::NoMatch);
        if (sw_touch && pm_touch) return finish(ProbeResult::Indeterminate);

        // Neither touch answered yet: StopWatch leaves GPIO12 floating, whereas
        // PaperMono pulls/drives it.
        auto g12 = hal.Gpio.tryGetPin(kPinG12);
        if (!g12.has_value()) return finish(ProbeResult::Indeterminate);
        if (!g12->setMode(types::gpio_mode_t::InputPulldown).has_value()) {
            return finish(ProbeResult::Indeterminate);
        }
        runtime::delayMs(1u);
        const bool pd_high = g12->read();
        if (!g12->setMode(types::gpio_mode_t::InputPullup).has_value()) {
            (void)g12->setMode(types::gpio_mode_t::Input);
            return finish(ProbeResult::Indeterminate);
        }
        runtime::delayMs(1u);
        const bool pu_high = g12->read();
        (void)g12->setMode(types::gpio_mode_t::Input);
        return finish((!pd_high && pu_high) ? ProbeResult::Match : ProbeResult::NoMatch);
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
        const auto prepared = preparePower(hal);
        if (!prepared.has_value()) {
            char saved_error[sizeof(last_error_)]{};
            std::snprintf(saved_error, sizeof(saved_error), "%s", last_error_);
            end();
            std::snprintf(last_error_, sizeof(last_error_), "%s", saved_error);
            return prepared;
        }
        initTouch(hal);
        panel_state_ = initDisplay(hal) ? SlotState::Ready : SlotState::Failed;
        if (panel_state_ == SlotState::Ready) {
            brightness_ = panel_.brightnessHandle();
        }
        return {};
    }

    void end() noexcept
    {
        if (brightness_.valid()) {
            (void)brightness_.setLevel(0u);
        }
        brightness_   = {};
        touch_handle_ = {};
        display_      = {};
        aligned_fb_.end();
        if (fb_buf_ != nullptr) {
#if defined(ESP_PLATFORM)
            ::heap_caps_free(fb_buf_);
#endif
            fb_buf_ = nullptr;
        }
        panel_.end();
        touch_cst820_.end();
        touch_cst9217_.end();
        (void)spi_bus_.close();
        (void)i2c_bus_.close();
        hal_         = nullptr;
        board_id_    = kBoardIdUnknown;
        pmic_kind_   = PmicKind::Unknown;
        panel_kind_  = PanelKind::Unknown;
        panel_state_ = touch_state_ = SlotState::NotStarted;
        last_error_[0]              = 0;
    }

private:
    Hal* hal_     = nullptr;
    void* fb_buf_ = nullptr;
    bus::OwnedBus<i2c::BusHandle> i2c_bus_{};
    bus::OwnedBus<spi::BusHandle> spi_bus_{};
    drivers::display::Co5300QspiDisplay panel_{};
    display::AlignedFramebufferDisplay aligned_fb_{};
    drivers::touch::Cst820Touch touch_cst820_{};
    drivers::touch::Cst9217Touch touch_cst9217_{};
    bool is_cst9217_  = false;
    bool touch_found_ = false;

    result_t<void> preparePower(Hal& hal)
    {
        auto i2c = i2c_bus_.acquireOpen(hal.I2C, i2c::BusConfig{}.setPinSda(kPinI2cSda).setPinScl(kPinI2cScl));
        if (!i2c.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "I2C.acquire err=%d", static_cast<int>(i2c.error()));
            return make_unexpected(i2c.error());
        }

        i2c::MasterAccessor pm1{i2c_bus_.handle(), i2c::MasterAccessConfig{}.setAddress(kAddrPm1).setFreq(kI2cFreqHz)};
        i2c::MasterAccessor ioe1{i2c_bus_.handle(),
                                 i2c::MasterAccessConfig{}.setAddress(kAddrIoe1).setFreq(kI2cFreqHz)};

        uint8_t id[2]{};
        const auto id_res = retryMcuSlaveI2c([&] { return pm1.readRegister(0x00u, id, sizeof(id)); });
        if (!id_res.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "PM1 ID read err=%d", static_cast<int>(id_res.error()));
            return make_unexpected(id_res.error());
        }
        const uint16_t pm1_id = static_cast<uint16_t>(id[0] | (static_cast<uint16_t>(id[1]) << 8));
        if (pm1_id != kPm1DeviceId) {
            std::snprintf(last_error_, sizeof(last_error_), "PM1 ID mismatch got=0x%04x", pm1_id);
            return make_unexpected(error::error_t::IO_ERROR);
        }

        result_t<void> res{};
        const auto upd = [&](i2c::MasterAccessor& dev, uint8_t addr, uint8_t reg, uint8_t clear_mask,
                             uint8_t set_mask) {
            if (res.has_value()) {
                res = retryMcuSlaveI2c([&] { return dev.modifyRegister8(reg, clear_mask, set_mask); });
                if (!res.has_value()) {
                    std::snprintf(last_error_, sizeof(last_error_), "I2C upd 0x%02x/0x%02x err=%d", addr, reg,
                                  static_cast<int>(res.error()));
                }
            }
        };
        const auto wr = [&](i2c::MasterAccessor& dev, uint8_t addr, uint8_t reg, uint8_t val) {
            if (res.has_value()) {
                auto r = retryMcuSlaveI2c([&] { return dev.writeRegister8(reg, val); });
                if (!r.has_value()) {
                    res = make_unexpected(r.error());
                    std::snprintf(last_error_, sizeof(last_error_), "I2C wr 0x%02x/0x%02x=0x%02x err=%d", addr, reg,
                                  val, static_cast<int>(r.error()));
                }
            }
        };

        wr(pm1, kAddrPm1, 0x09u, 0x00u);
        wr(pm1, kAddrPm1, 0x0Au, 0x00u);
        upd(pm1, kAddrPm1, 0x06u, 0x00u, 0x17u);
        if (!res.has_value()) return res;

        auto cs = hal.Gpio.tryGetPin(kPinLcdCs);
        if (cs.has_value()) {
            (void)cs->write(true);
            (void)cs->setMode(types::gpio_mode_t::Output);
            (void)cs->write(true);
        }

        // IOE1 may take ~700 ms to answer at 0x4F after a cold power-on.
        bool ioe_ready           = false;
        const uint32_t ioe_start = runtime::millis();
        for (;;) {
            const auto pr = ioe1.probe();
            if (pr.has_value()) {
                ioe_ready = true;
                break;
            }
            if (pr.error() != error::error_t::I2C_NO_ACK && pr.error() != error::error_t::I2C_BUS_ERROR) {
                std::snprintf(last_error_, sizeof(last_error_), "IOE1 0x4F probe err=%d", static_cast<int>(pr.error()));
                return make_unexpected(pr.error());
            }
            if (static_cast<uint32_t>(runtime::millis() - ioe_start) >= kIoe1TimeoutMs) {
                break;
            }
            runtime::delayMs(5u);
        }
        if (!ioe_ready) {
            std::snprintf(last_error_, sizeof(last_error_), "IOE1 0x4F timeout");
            return make_unexpected(error::error_t::TIMEOUT_ERROR);
        }

        // Keep IOE1 G1 (bit 0 of reg 0x03/0x05/0x13, USB MUX) untouched until touch detection succeeds.
        wr(ioe1, kAddrIoe1, 0x23u, 0x00u);
        upd(ioe1, kAddrIoe1, 0x13u, 0x9Cu, 0x00u);
        upd(ioe1, kAddrIoe1, 0x03u, 0x00u, 0x9Cu);
        upd(ioe1, kAddrIoe1, 0x05u, 0x00u, 0x98u);
        if (!res.has_value()) return res;
        runtime::delayMs(10u);
        upd(ioe1, kAddrIoe1, 0x05u, 0x18u, 0x00u);
        if (!res.has_value()) return res;
        runtime::delayMs(8u);
        upd(ioe1, kAddrIoe1, 0x05u, 0x00u, 0x18u);
        if (!res.has_value()) return res;
        runtime::delayMs(2u);
        upd(ioe1, kAddrIoe1, 0x14u, 0x02u, 0x00u);
        upd(ioe1, kAddrIoe1, 0x04u, 0x00u, 0x02u);
        upd(ioe1, kAddrIoe1, 0x06u, 0x02u, 0x00u);
        if (!res.has_value()) return res;

        board_id_   = board_id::kM5StopWatch;
        pmic_kind_  = PmicKind::Pm1;
        panel_kind_ = PanelKind::Co5300;
        return {};
    }

    void initTouch(Hal& hal)
    {
        auto te = hal.Gpio.tryGetPin(kPinLcdTe);
        if (te.has_value()) {
            (void)te->setMode(types::gpio_mode_t::InputPullup);
        }
        auto tp_int = hal.Gpio.tryGetPin(kPinTpInt);
        if (tp_int.has_value()) {
            (void)tp_int->setMode(types::gpio_mode_t::Input);
        }

        i2c::MasterAccessor d15{i2c_bus_.handle(),
                                i2c::MasterAccessConfig{}.setAddress(kAddrCst820).setFreq(kI2cFreqHz)};
        i2c::MasterAccessor d5a{i2c_bus_.handle(),
                                i2c::MasterAccessConfig{}.setAddress(kAddrCst9217).setFreq(kI2cFreqHz)};
        touch_found_ = false;
        is_cst9217_  = false;
        for (int retry = 0; retry < 8 && !touch_found_; ++retry) {
            if (retry > 0) runtime::delayMs(10u);
            if (d15.probe().has_value()) {
                touch_found_ = true;
                is_cst9217_  = false;
            } else if (d5a.probe().has_value()) {
                touch_found_ = true;
                is_cst9217_  = true;
            }
        }
        if (!touch_found_) {
            // Preserve IOE1 G1 USB MUX latch when no touch controller responds.
            std::snprintf(last_error_, sizeof(last_error_), "StopWatch touch not found");
            touch_state_ = SlotState::Failed;
            return;
        }

        if (is_cst9217_) {
            drivers::touch::Cst9217Config cfg{};
            cfg.i2c_addr     = kAddrCst9217;
            cfg.freq_hz      = kTouchFreqHz;
            cfg.lock_wait_us = 50000u;
            cfg.min_x        = 0;
            cfg.max_x        = kScreenW - 1;
            cfg.min_y        = 0;
            cfg.max_y        = kScreenH - 1;
            cfg.max_points   = 2u;
            const auto rc    = touch_cst9217_.begin(i2c_bus_.handle(), cfg);
            if (rc != LHAL_IF_V2_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "Cst9217Touch.begin err=%d", static_cast<int>(rc));
                touch_state_ = SlotState::Failed;
                return;
            }
        } else {
            // CST820 emits a 2 ms edge pulse on INT (not level-low while held),
            // so poll over I2C directly without gating on INT level.
            drivers::touch::Cst820Config cfg{};
            cfg.i2c_addr     = kAddrCst820;
            cfg.freq_hz      = kTouchFreqHz;
            cfg.lock_wait_us = 50000u;
            // Production M5StopWatch CST820 reports full-resolution 0..465 coordinates.
            cfg.min_x            = 0;
            cfg.max_x            = kScreenW - 1;
            cfg.min_y            = 0;
            cfg.max_y            = kScreenH - 1;
            cfg.allow_sleep_nack = true;
            const auto rc        = touch_cst820_.begin(i2c_bus_.handle(), cfg);
            if (rc != LHAL_IF_V2_OK) {
                std::snprintf(last_error_, sizeof(last_error_), "Cst820Touch.begin err=%d", static_cast<int>(rc));
                touch_state_ = SlotState::Failed;
                return;
            }
        }

        // Select USB connector only after the mounted touch variant is confirmed:
        // CST820 keeps rear USB High; CST9217 selects built-in Type-C Low.
        // Stop immediately on error so output is never enabled with a stale latch.
        i2c::MasterAccessor ioe1{i2c_bus_.handle(),
                                 i2c::MasterAccessConfig{}.setAddress(kAddrIoe1).setFreq(kI2cFreqHz)};
        const auto g1_out = retryMcuSlaveI2c(
            [&] { return ioe1.modifyRegister8(0x05u, is_cst9217_ ? 0x01u : 0x00u, is_cst9217_ ? 0x00u : 0x01u); });
        if (!g1_out.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "IOE1 G1 0x05 err=%d", static_cast<int>(g1_out.error()));
            touch_state_ = SlotState::Failed;
            return;
        }
        const auto g1_pull = retryMcuSlaveI2c([&] { return ioe1.modifyRegister8(0x13u, 0x01u, 0x00u); });
        if (!g1_pull.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "IOE1 G1 0x13 err=%d", static_cast<int>(g1_pull.error()));
            touch_state_ = SlotState::Failed;
            return;
        }
        const auto g1_dir = retryMcuSlaveI2c([&] { return ioe1.modifyRegister8(0x03u, 0x00u, 0x01u); });
        if (!g1_dir.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "IOE1 G1 0x03 err=%d", static_cast<int>(g1_dir.error()));
            touch_state_ = SlotState::Failed;
            return;
        }

        touch_handle_ = is_cst9217_ ? touch_cst9217_.handle() : touch_cst820_.handle();
        touch_state_  = SlotState::Ready;
    }

    bool initDisplay(Hal& hal)
    {
        auto spi = spi_bus_.acquire(hal.SPI, spi::BusConfig{}
                                                 .setPinClk(kPinLcdClk)
                                                 .setPinMosi(kPinLcdIo0)
                                                 .setPinMiso(kPinLcdIo1)
                                                 .setPinD2(kPinLcdIo2)
                                                 .setPinD3(kPinLcdIo3));
        if (!spi.has_value()) {
            std::snprintf(last_error_, sizeof(last_error_), "QSPI.acquire err=%d", static_cast<int>(spi.error()));
            return false;
        }

        drivers::display::Co5300Config cfg{};
        cfg.setPinCs(kPinLcdCs).setFreqHz(kDisplayFreqHz).setSize(kScreenW, kScreenH).setOffset(kOffsetX, kOffsetY);
        lhal_if_v2_status_t st = panel_.attach(spi_bus_.handle(), cfg);
        if (st == LHAL_IF_V2_OK) st = panel_.setSleep(false);
        if (st == LHAL_IF_V2_OK) {
            runtime::delayMs(150u);
            st = panel_.sendCommands(kStopWatchCo5300SetupCmds);
        }
        if (st == LHAL_IF_V2_OK) st = panel_.applyConfig();
        if (st == LHAL_IF_V2_OK) st = panel_.setBrightness(0u);
        if (st == LHAL_IF_V2_OK) {
            const lhal_if_v2_image_rect_t full{0u, 0u, kScreenW, kScreenH};
            st = panel_.handle().fillRect(full, 0u);
        }
        if (st == LHAL_IF_V2_OK) st = panel_.setDisplayEnabled(true);
        if (st == LHAL_IF_V2_OK) st = panel_.setBrightness(kDefaultLevel);
        if (st != LHAL_IF_V2_OK) {
            std::snprintf(last_error_, sizeof(last_error_), "CO5300 init err=%d", static_cast<int>(st));
            return false;
        }

#if defined(ESP_PLATFORM)
        fb_buf_ =
            ::heap_caps_calloc(1u, static_cast<size_t>(kScreenW) * kScreenH * 2u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (fb_buf_ != nullptr) {
            if (aligned_fb_.begin(panel_.handle(), fb_buf_) == LHAL_IF_V2_OK) {
                display_ = aligned_fb_.handle();
                return true;
            }
            ::heap_caps_free(fb_buf_);
            fb_buf_ = nullptr;
        }
#endif
        display_ = panel_.handle();
        return true;
    }
};

}  // namespace lhal::v2::boards::m5stack
