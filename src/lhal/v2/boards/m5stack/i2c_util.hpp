// SPDX-License-Identifier: MIT
#pragma once

#include "../board.hpp"
#include <lhal/v2/hal/hal_core.hpp>

#include <cstdio>

namespace lhal::v2::boards::m5stack {

struct ChipId {
    uint8_t address, reg, expected;
};

template <size_t N>
ProbeResult probeIds(Hal& hal, types::gpio_number_t sda, types::gpio_number_t scl, uint32_t freq,
                     const ChipId (&ids)[N]) noexcept
{
    if (!hal.begin().has_value()) return ProbeResult::Indeterminate;
    // Identical configurations may share a registry entry owned by another caller.
    bool created = false;
    auto bus     = lhal::v2::bus::detail::PoolBusAcquisition::acquire(
        hal.I2C, i2c::BusConfig{}.setPinSda(sda).setPinScl(scl), created);
    if (!bus.has_value()) return ProbeResult::Indeterminate;
    auto result = ProbeResult::Match;
    for (auto id : ids) {
        i2c::MasterAccessor dev{bus.value(), i2c::MasterAccessConfig{}.setAddress(id.address).setFreq(freq)};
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
    if (created && !hal.I2C.close(bus.value()).has_value()) return ProbeResult::Indeterminate;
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

}  // namespace lhal::v2::boards::m5stack
