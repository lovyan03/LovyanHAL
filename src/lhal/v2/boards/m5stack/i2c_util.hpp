// SPDX-License-Identifier: MIT
#pragma once

#include "../board.hpp"
#include "../board_support.hpp"
#include <lhal/v2/hal/bus/bus_view.hpp>
#include <lhal/v2/hal/hal_core.hpp>
#include <lhal/v2/hal/spi/spi.hpp>

#include <cstdio>

namespace lhal::v2::boards::m5stack {

namespace board_id {
inline constexpr BoardId kM5Stack       = 1u;
inline constexpr BoardId kM5StackCore2  = 2u;
inline constexpr BoardId kM5Tough       = 8u;
inline constexpr BoardId kM5StackCoreS3 = 10u;
inline constexpr BoardId kM5StopWatch   = 30u;
inline constexpr BoardId kM5CoreP4X     = 31u;
}  // namespace board_id

struct ChipId {
    uint8_t address, reg, expected;
};

template <size_t N>
ProbeResult probeIds(Hal& hal, types::gpio_number_t sda, types::gpio_number_t scl, uint32_t freq,
                     const ChipId (&ids)[N]) noexcept
{
    if (!detail::requireLocalHal(hal).has_value()) return ProbeResult::Indeterminate;
    // Identical configurations may share a registry entry owned by another caller.
    auto acquired = hal.I2C.acquireOpen(i2c::BusConfig{}.setPinSda(sda).setPinScl(scl));
    if (!acquired.has_value()) return ProbeResult::Indeterminate;
    const auto bus     = acquired.value().handle;
    const bool created = acquired.value().created;
    auto result        = ProbeResult::Match;
    for (auto id : ids) {
        i2c::MasterAccessor dev{bus, i2c::MasterAccessConfig{}.setAddress(id.address).setFreq(freq)};
        // Some controllers distinguish an absent slave from a bus fault
        // only on an independent address probe.
        auto ack = dev.probe();
        if (!ack.has_value()) {
            result = ack.error() == error::error_t::I2C_NO_ACK ? ProbeResult::NoMatch : ProbeResult::Indeterminate;
            break;
        }
        auto value = dev.readRegister8(id.reg);
        if (!value.has_value()) {
            result = value.error() == error::error_t::I2C_NO_ACK ? ProbeResult::NoMatch : ProbeResult::Indeterminate;
            break;
        }
        if (value.value() != id.expected) {
            result = ProbeResult::NoMatch;
            break;
        }
    }
    if (created && !hal.I2C.close(bus).has_value()) return ProbeResult::Indeterminate;
    return result;
}

template <size_t N>
result_t<void> i2cWrite8(char (&error)[N], i2c::MasterAccessor& device, uint8_t reg, uint8_t value)
{
    const auto status = device.writeRegister8(reg, value);
    if (!status.has_value()) {
        std::snprintf(error, N, "I2C write 0x%02x=0x%02x err=%d", reg, value, static_cast<int>(status.error()));
        return make_unexpected(status.error());
    }
    return {};
}

template <size_t N>
result_t<void> checkUpdate(char (&error)[N], const result_t<void>& status)
{
    if (!status.has_value()) std::snprintf(error, N, "I2C update err=%d", static_cast<int>(status.error()));
    return status;
}

enum class ProbeOutcome : uint8_t { Ack, NoAck, Fault };

inline ProbeOutcome classifyProbeResult(const result_t<void>& res) noexcept
{
    if (res.has_value()) {
        return ProbeOutcome::Ack;
    }
    return (res.error() == error::error_t::I2C_NO_ACK) ? ProbeOutcome::NoAck : ProbeOutcome::Fault;
}

inline ProbeResult probeAxpPmic(Hal& hal) noexcept
{
    if (!detail::requireLocalHal(hal).has_value()) {
        return ProbeResult::Indeterminate;
    }
    auto acquired = hal.I2C.acquireOpen(i2c::BusConfig{}.setPinSda(21).setPinScl(22));
    if (!acquired.has_value()) {
        return ProbeResult::Indeterminate;
    }
    const auto bus     = acquired.value().handle;
    const bool created = acquired.value().created;
    ProbeResult result = ProbeResult::NoMatch;
    i2c::MasterAccessor axp{bus, i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
    auto ack = axp.probe();
    if (!ack.has_value()) {
        result = ack.error() == error::error_t::I2C_NO_ACK ? ProbeResult::NoMatch : ProbeResult::Indeterminate;
    } else {
        auto value = axp.readRegister8(0x03);
        if (!value.has_value()) {
            // Address 0x34 already ACKed; a failed ID read must stay Indeterminate
            // so CoreStack::probe() does not touch Core2/Tough pins.
            result = ProbeResult::Indeterminate;
        } else if (value.value() == 0x03u || value.value() == 0x4Au) {
            result = ProbeResult::Match;
        }
    }
    if (created && !hal.I2C.close(bus).has_value()) {
        return ProbeResult::Indeterminate;
    }
    return result;
}

inline BoardId classifyAxp192Core2Family(ProbeOutcome probe_38, ProbeOutcome probe_2e) noexcept
{
    if (probe_38 == ProbeOutcome::Ack && probe_2e == ProbeOutcome::NoAck) {
        return board_id::kM5StackCore2;
    }
    if (probe_38 == ProbeOutcome::NoAck && probe_2e == ProbeOutcome::Ack) {
        return board_id::kM5Tough;
    }
    return kBoardIdUnknown;
}

/// Best-effort transition of an SD card sharing the display SPI bus into SPI
/// mode before panel clocks are toggled. Absent or non-responding cards are
/// expected and are not treated as errors.
inline void prepareSharedSdSpi(Hal& hal, spi::BusHandle spi_bus, types::gpio_number_t pin_sd_cs,
                               types::gpio_number_t pin_other_cs) noexcept
{
    if (!spi_bus.valid() || pin_sd_cs < 0) {
        return;
    }
    auto sd_cs = hal.Gpio.tryGetPin(pin_sd_cs);
    if (sd_cs.has_value()) {
        (void)sd_cs->setMode(types::gpio_mode_t::Output);
        (void)sd_cs->write(true);
    }
    if (pin_other_cs >= 0) {
        auto other_cs = hal.Gpio.tryGetPin(pin_other_cs);
        if (other_cs.has_value()) {
            (void)other_cs->setMode(types::gpio_mode_t::Output);
            (void)other_cs->write(true);
        }
    }

    static constexpr uint8_t kIdleFf[10] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    static constexpr uint8_t kCmd58[8]   = {0x7Au, 0x00u, 0x00u, 0x00u, 0x00u, 0xFDu, 0xFFu, 0xFFu};
    static constexpr uint8_t kCmd0[8]    = {0x40u, 0x00u, 0x00u, 0x00u, 0x00u, 0x95u, 0xFFu, 0xFFu};

    const auto idle_cfg =
        spi::MasterAccessConfig{}.setPinCs(-1).setDataPath(spi::DataPath::FullDuplex).setFreq(400000u);
    const auto sd_cfg =
        spi::MasterAccessConfig{}.setPinCs(pin_sd_cs).setDataPath(spi::DataPath::FullDuplex).setFreq(400000u);
    spi::TransferDesc desc{};
    auto doTransfer = [&](const spi::MasterAccessConfig& cfg, data::ConstDataSpan tx,
                          data::DataSpan rx) noexcept -> result_t<bus::TransferTotals> {
        spi::MasterAccessor dev{spi_bus, cfg};
        auto begun = dev.beginAccess();
        if (!begun.has_value()) {
            return make_unexpected(begun.error());
        }
        auto res = dev.transfer(desc, tx, rx);
        (void)dev.endAccess();
        return res;
    };

    (void)doTransfer(idle_cfg, data::ConstDataSpan{kIdleFf, sizeof(kIdleFf)}, data::DataSpan{});
    uint8_t resp[sizeof(kCmd58)]{};
    const auto cmd58_res =
        doTransfer(sd_cfg, data::ConstDataSpan{kCmd58, sizeof(kCmd58)}, data::DataSpan{resp, sizeof(resp)});
    if (cmd58_res.has_value() && cmd58_res.value().rx == sizeof(kCmd58) && resp[6] == resp[7]) {
        (void)doTransfer(idle_cfg, data::ConstDataSpan{kIdleFf, sizeof(kIdleFf)}, data::DataSpan{});
        (void)doTransfer(sd_cfg, data::ConstDataSpan{kCmd0, sizeof(kCmd0)}, data::DataSpan{});
    }
    if (sd_cs.has_value()) {
        (void)sd_cs->write(true);
    }
}

inline uint8_t scaleLevelToByte(uint16_t level) noexcept
{
    if (level == 0u) {
        return 0u;
    }
    const uint32_t scaled = (static_cast<uint32_t>(level) * 255u + 32767u) / 65535u;
    return static_cast<uint8_t>(scaled == 0u ? 1u : (scaled > 255u ? 255u : scaled));
}

}  // namespace lhal::v2::boards::m5stack
