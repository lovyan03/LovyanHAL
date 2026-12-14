// SPDX-License-Identifier: MIT
#ifndef LHAL_ESPIDF_I2C_MASTER_STALL_LIMIT_HPP
#define LHAL_ESPIDF_I2C_MASTER_STALL_LIMIT_HPP

#include "../../../../../hal/i2c/i2c.hpp"
#include <optional>

namespace lhal::v2::i2c::stall_detail {

// ESP-IDF v5.5 hal/<soc>/include/hal/i2c_ll.h:
// i2c_ll_calculate_timeout_us_to_reg_val() uses source-clock cycles on
// ESP32/ESP32-S2 and a five-bit power-of-two exponent on newer controllers.
// https://github.com/espressif/esp-idf/tree/v5.5/components/hal
// Keep all arithmetic wider than the vendor's uint32_t multiplication.
struct HardwareLimits {
    uint32_t source_hz        = 0;
    uint32_t maximum_register = 0;
    bool exponent             = false;
};

struct HardwareSetting {
    uint32_t register_value = 0;
    uint32_t vendor_us      = 0;
    bus::WaitFor effective{bus::WaitFor::us(0)};
};

inline result_t<uint64_t> maximumCycles(HardwareLimits limits)
{
    if (limits.source_hz == 0 || limits.maximum_register == 0 || (limits.exponent && limits.maximum_register >= 32)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (limits.exponent) {
        return uint64_t{1} << limits.maximum_register;
    }
    return static_cast<uint64_t>(limits.maximum_register);
}

inline result_t<bus::WaitFor> maximumWait(HardwareLimits limits)
{
    auto cycles = maximumCycles(limits);
    if (!cycles.has_value()) {
        return lhal::v2::make_unexpected(cycles.error());
    }
    return bus::WaitFor::us(*cycles * 1000000u / limits.source_hz);
}

// The setting helpers use an empty request for the maximum register value.
// Keep that representation when clamping so no fractional microseconds are
// lost at the hardware ceiling.
inline std::optional<bus::WaitFor> defaultRequest(HardwareLimits limits)
{
    const auto maximum = maximumWait(limits);
    if (maximum.has_value() && (LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US) < maximum->microseconds()) {
        return bus::WaitFor::us(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US);
    }
    return std::nullopt;
}

inline result_t<HardwareSetting> directSetting(HardwareLimits limits, std::optional<bus::WaitFor> requested)
{
    auto maximum = maximumWait(limits);
    if (!maximum.has_value()) {
        return lhal::v2::make_unexpected(maximum.error());
    }
    uint32_t value = limits.maximum_register;
    if (requested) {
        const uint64_t us = requested->microseconds();
        if (!requested->representable() || us == 0 || us > maximum->microseconds()) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        const uint64_t cycles = (us * limits.source_hz + 999999u) / 1000000u;
        if (limits.exponent) {
            // i2c_set_timeout() rejects zero, including exponent zero.
            value = 1;
            while ((uint64_t{1} << value) < cycles) {
                ++value;
            }
        } else {
            value = static_cast<uint32_t>(cycles);
        }
    }
    const uint64_t cycles = limits.exponent ? uint64_t{1} << value : value;
    return HardwareSetting{value, 0, bus::WaitFor::us(cycles * 1000000u / limits.source_hz)};
}

inline result_t<HardwareSetting> vendorSetting(HardwareLimits limits, std::optional<bus::WaitFor> requested)
{
    auto maximum = maximumWait(limits);
    if (!maximum.has_value()) {
        return lhal::v2::make_unexpected(maximum.error());
    }
    const uint32_t cycles_per_us = limits.source_hz / 1000000u;
    if (cycles_per_us == 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // The exponent SDK uses bit_length(cycles), including at exact powers
    // of two. Its largest safe input is therefore below 2^max_exponent.
    const auto maximum_cycles        = *maximumCycles(limits);
    const uint64_t safe_cycles       = limits.exponent ? maximum_cycles - 1 : maximum_cycles;
    const uint32_t maximum_vendor_us = static_cast<uint32_t>(safe_cycles / cycles_per_us);
    uint32_t vendor_us               = maximum_vendor_us;
    if (requested) {
        const uint64_t us = requested->microseconds();
        if (!requested->representable() || us == 0 || us > maximum->microseconds()) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        const uint64_t cycles    = (us * limits.source_hz + 999999u) / 1000000u;
        const uint64_t converted = (cycles + cycles_per_us - 1) / cycles_per_us;
        vendor_us                = converted > maximum_vendor_us ? maximum_vendor_us : static_cast<uint32_t>(converted);
    }
    if (vendor_us == 0) {
        // Zero means the SDK default, rather than an immediate SCL cutoff.
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const uint64_t cycles     = static_cast<uint64_t>(vendor_us) * cycles_per_us;
    uint32_t value            = static_cast<uint32_t>(cycles);
    uint64_t effective_cycles = cycles;
    if (limits.exponent) {
        value = 0;
        for (uint64_t remaining = cycles; remaining != 0; remaining >>= 1) {
            ++value;
        }
        effective_cycles = uint64_t{1} << value;
    }
    if (value > limits.maximum_register) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const uint64_t effective_us = effective_cycles * 1000000u / limits.source_hz;
    if (requested && effective_us < requested->microseconds()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return HardwareSetting{value, vendor_us, bus::WaitFor::us(effective_us)};
}

// A fixed timer may be looser than a request, but must never cut it short.
// Unknown timers cannot accept an explicit guarantee. This comparison is
// independent of the access interval, which belongs to vendor/OS waits.
inline result_t<bool> fixedSetting(std::optional<bus::WaitFor> requested, const result_t<bus::WaitFor>& effective)
{
    if (!requested) {
        return false;
    }
    if (!requested->representable() || requested->microseconds() == 0 || !effective.has_value() ||
        requested->microseconds() > effective->microseconds()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return requested->microseconds() < effective->microseconds();
}

// Observe a vendor-fixed setting, including register truncation. IDF's
// probe uses 20000 us without a per-device configuration.
inline result_t<bus::WaitFor> fixedVendorWait(HardwareLimits limits, uint32_t nominal_us)
{
    auto maximum                 = maximumCycles(limits);
    const uint32_t cycles_per_us = limits.source_hz / 1000000u;
    if (!maximum.has_value() || cycles_per_us == 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const uint64_t cycles = static_cast<uint64_t>(cycles_per_us) * nominal_us;
    if (cycles == 0 || cycles > UINT32_MAX) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    uint32_t raw = static_cast<uint32_t>(cycles);
    if (limits.exponent) {
        raw = 0;
        for (uint64_t remaining = cycles; remaining != 0; remaining >>= 1) {
            ++raw;
        }
    }
    raw &= limits.maximum_register;
    const uint64_t effective_cycles = limits.exponent ? uint64_t{1} << raw : raw;
    return bus::WaitFor::us(effective_cycles * 1000000u / limits.source_hz);
}

}  // namespace lhal::v2::i2c::stall_detail

#endif
