// SPDX-License-Identifier: MIT
//
// ILITEK ILI9342E LCD controller: setup commands and a 3-wire (shared-MOSI) probe.
// Supported: ILI9342E (run on hardware). The ILI9342C needs no setup commands.
//
// ILI9342C/D and ILI9342E use incompatible extended command sets: C/D unlocks
// with 0xC8(FF,93,42), while E unlocks with 0xDD(01) and maps 0xC8 to VCOM.
// `probeIli9342e()` therefore checks only the E read-back key (0xDD=0x01 and
// 0xCB=0x1C through 0xD9=0x11) and never sends 0xC8(FF,93,42).
#ifndef LHAL_V2_DRIVERS_DISPLAY_ILI9342E_HPP_
#define LHAL_V2_DRIVERS_DISPLAY_ILI9342E_HPP_

#include "../../hal/data.hpp"
#include "../../hal/error.hpp"
#include "../../hal/spi/spi.hpp"
#include "../../hal/types.hpp"
#include "../../hal/display/setup_table.hpp"

#include <cstdint>

namespace lhal::v2::drivers::display {

/// Safe 3-wire readback frequency verified across ESP32 and ESP32-S3 panels
/// with zero extra bit shift (1 MHz can return 0xFF on ESP32-S3 shared D/C+MISO
/// wiring; 8 MHz can introduce a 1-bit shift on some ESP32 panels).
inline constexpr uint32_t kIli9342eProbeFreqHz = 4000000u;

/// Controller-specific setup command table for ILI9342E in
/// `[param_len | (0x80 for 120 ms delay), cmd, params...]` format, terminated
/// by `0xFF`. Standard DCS commands (SWRESET, SLPIN, SLPOUT, INVOFF, INVON,
/// DISPOFF, DISPON, MADCTL, COLMOD) are intentionally omitted so callers
/// control reset, sleep, configuration, and display enable explicitly.
/// MADCTL_EOR (0xD5) inverts the MADCTL bits. It is not written: it read 0x00
/// after a hardware reset on the panels measured. SWRESET did not restore a
/// changed value there, so use the hardware reset.
inline constexpr uint8_t kIli9342eSetupCmds[] = {
    1u,    0xDDu, 0x01u,                       // Enable extended commands
    1u,    0xB1u, 0x22u, 1u,    0xC8u, 0x38u,  // Power control 3 (VCOM)
    1u,    0xCBu, 0x1Cu, 1u,    0xC9u, 0x1Au, 1u,    0xCAu, 0x1Au, 4u,    0xB7u, 0x5Au, 0x41u, 0x11u, 0x19u, 15u,
    0xE4u, 0x04u, 0x08u, 0x11u, 0x06u, 0x12u, 0x07u, 0x3Au, 0x76u, 0x47u, 0x07u, 0x0Fu, 0x0Au, 0x11u, 0x19u,
    0x05u,  // Positive gamma
    15u,   0xE5u, 0x02u, 0x03u, 0x07u, 0x06u, 0x12u, 0x07u, 0x36u, 0x5Fu, 0x48u, 0x06u, 0x10u, 0x0Cu, 0x16u, 0x14u,
    0x09u,         // Negative gamma
    0u,    0x38u,  // IDMOFF
    0xFFu,
};

// 0xB6: scan direction, 0xD5: MADCTL_EOR.
static_assert(v2::display::leavesPanelConfigAlone(kIli9342eSetupCmds, 0xB6, 0xD5));

/// Return true when the attached panel responds to the ILI9342E extended-command
/// read-back key (DDh=01h, CBh=1Ch) over shared-MOSI half-duplex SPI.
///
/// Callers must ensure at least 120 ms have elapsed since hardware reset
/// release (and that any shared SD card CS is deasserted / switched to SPI
/// mode) before calling this function.
///
/// Never transmits 0xC8(FF,93,42). Returns true only when both
/// DDh and CBh read back exactly 1 byte matching 0x01 and 0x1C; returns
/// false otherwise, or an error status on HAL I/O failure.
inline result_t<bool> probeIli9342e(spi::BusHandle spi_bus, types::gpio_number_t pin_cs, types::gpio_number_t pin_dc,
                                    uint32_t freq_hz = kIli9342eProbeFreqHz) noexcept
{
    if (!spi_bus.valid() || pin_dc < 0 || freq_hz == 0u) {
        return make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    const spi::MasterAccessConfig cfg = spi::MasterAccessConfig{}
                                            .setupWithPinDc(pin_dc)
                                            .setPinCs(pin_cs)
                                            .setDataPath(spi::DataPath::HalfDuplexSharedMosi)
                                            .setFreq(freq_hz)
                                            .setReadDummyCycles(0u);

    spi::MasterAccessor dev{spi_bus, cfg};

    auto write1 = [&](uint8_t cmd, uint8_t val) noexcept -> result_t<void> {
        const uint8_t byte[1] = {val};
        auto r                = dev.writeCommandData(cmd, data::ConstDataSpan{byte, 1u});
        if (!r.has_value()) {
            return make_unexpected(r.error());
        }
        return {};
    };

    auto restoreIndex = [&]() noexcept -> result_t<void> {
        const uint8_t zero[1] = {0x00u};
        auto rr               = dev.writeCommandData(0xD9u, data::ConstDataSpan{zero, 1u});
        if (!rr.has_value()) {
            return make_unexpected(rr.error());
        }
        return {};
    };

    auto r = write1(0xD9u, 0x00u);
    if (!r.has_value()) {
        return make_unexpected(r.error());
    }
    r = write1(0xDDu, 0x01u);
    if (!r.has_value()) {
        (void)restoreIndex();
        return make_unexpected(r.error());
    }
    r = write1(0xCBu, 0x1Cu);
    if (!r.has_value()) {
        (void)restoreIndex();
        return make_unexpected(r.error());
    }
    r = write1(0xD9u, 0x11u);
    if (!r.has_value()) {
        (void)restoreIndex();
        return make_unexpected(r.error());
    }

    uint8_t dd[1]{};
    auto dd_res = dev.readCommandData(0xDDu, data::DataSpan{dd, 1u});
    if (!dd_res.has_value()) {
        (void)restoreIndex();
        return make_unexpected(dd_res.error());
    }

    r = write1(0xD9u, 0x11u);
    if (!r.has_value()) {
        (void)restoreIndex();
        return make_unexpected(r.error());
    }

    uint8_t cb[1]{};
    auto cb_res            = dev.readCommandData(0xCBu, data::DataSpan{cb, 1u});
    const auto restore_res = restoreIndex();
    if (!cb_res.has_value()) {
        return make_unexpected(cb_res.error());
    }
    if (!restore_res.has_value()) {
        return make_unexpected(restore_res.error());
    }

    return dd_res.value() == 1u && cb_res.value() == 1u && dd[0] == 0x01u && cb[0] == 0x1Cu;
}

}  // namespace lhal::v2::drivers::display

#endif  // LHAL_V2_DRIVERS_DISPLAY_ILI9342E_HPP_
