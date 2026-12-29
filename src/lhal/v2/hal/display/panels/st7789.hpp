// SPDX-License-Identifier: MIT
//
// ST7789 / ST7789T3 panel setup command tables in
// `[param_len | (0x80 for 120 ms delay), cmd, params...]` format, terminated
// by `0xFF`, matching `PortableSpiDisplay::sendCommands()`.
#ifndef LHAL_V2_HAL_DISPLAY_PANELS_ST7789_HPP_
#define LHAL_V2_HAL_DISPLAY_PANELS_ST7789_HPP_

#include "setup_table.hpp"

#include <cstdint>

namespace lhal::v2::display::panels::st7789 {

/// Setup command table for the Waveshare RP2350-Touch-LCD-2 (240x320 ST7789T3).
/// Register values derived from Waveshare's LCD_2in.c demo (vendor command-set
/// unlock, power/gamma configuration, and lock followed by a 120 ms delay).
/// Callers issue hardware reset, SLPOUT (0x11), the panel config (COLMOD,
/// MADCTL, INVON), and DISPON (0x29) explicitly around this table.
inline constexpr uint8_t kWaveshareRp2350TouchLcd2SetupCmds[] = {
    1u,    0xF0u, 0xC3u,  // Command set control unlock
    1u,    0xF0u, 0x96u, 1u,    0xB4u, 0x01u, 1u,    0xB7u, 0xC6u, 2u,    0xC0u, 0x80u, 0x45u, 1u,
    0xC1u, 0x13u, 1u,    0xC2u, 0xA7u, 1u,    0xC5u, 0x0Au, 8u,    0xE8u, 0x40u, 0x8Au, 0x00u, 0x00u,
    0x29u, 0x19u, 0xA5u, 0x33u, 14u,   0xE0u, 0xD0u, 0x08u, 0x0Fu, 0x06u, 0x06u, 0x33u, 0x30u, 0x33u,
    0x47u, 0x17u, 0x13u, 0x13u, 0x2Bu, 0x31u, 14u,   0xE1u, 0xD0u, 0x0Au, 0x11u, 0x0Bu, 0x09u, 0x07u,
    0x2Fu, 0x33u, 0x47u, 0x38u, 0x15u, 0x16u, 0x2Cu, 0x32u, 1u,    0xF0u, 0x3Cu,  // Command set control lock
    0x81u, 0xF0u, 0x69u,                                                          // Lock + 120 ms settle delay
    0xFFu,
};
// 0xE4: scan direction. 0xC0 is allowed: with two parameters behind the 0xF0 unlock,
// it is not the one-parameter LCMCTRL of the ST7789V.
static_assert(leavesPanelConfigAlone(kWaveshareRp2350TouchLcd2SetupCmds, 0xE4));

/// Setup command table for the Pimoroni PicoSystem (240x240 ST7789).
/// Register values derived from the PicoSystem SDK (`hardware.cpp`
/// `_init_hardware()`). MADCTL and COLMOD come from the panel config, and
/// LCMCTRL (0xC0) stays at its reset default 0x2C, the value the SDK writes.
/// The SDK's MADCTL also sets MH (0x04), which changes only the refresh order.
/// Callers must send SWRESET (0x01) + 5 ms before this table and the panel
/// config (with INVON) + 115 ms -> SLPOUT (0x11) -> DISPON (0x29) afterwards;
/// some PicoSystem panels remain blank if reordered.
inline constexpr uint8_t kPicoSystemSetupCmds[] = {
    1u,    0x35u, 0x00u,                              // TEON
    5u,    0xB2u, 0x0Cu, 0x0Cu, 0x00u, 0x33u, 0x33u,  // FRMCTR2
    1u,    0x26u, 0x01u,                              // GAMSET
    1u,    0xB7u, 0x14u,                              // GCTRL
    1u,    0xBBu, 0x25u,                              // VCOMS
    1u,    0xC2u, 0x01u,                              // VDVVRHEN
    1u,    0xC3u, 0x12u,                              // VRHS
    1u,    0xC4u, 0x20u,                              // VDVS
    2u,    0xD0u, 0xA4u, 0xA1u,                       // PWRCTRL1
    1u,    0xC6u, 0x1Eu,                              // FRCTRL2
    14u,   0xE0u, 0xD0u, 0x04u, 0x0Du, 0x11u, 0x13u, 0x2Bu, 0x3Fu, 0x54u, 0x4Cu, 0x18u, 0x0Du, 0x0Bu, 0x1Fu, 0x23u, 14u,
    0xE1u, 0xD0u, 0x04u, 0x0Cu, 0x11u, 0x13u, 0x2Cu, 0x3Fu, 0x44u, 0x51u, 0x2Fu, 0x1Fu, 0x1Fu, 0x20u, 0x23u, 0xFFu,
};
// 0xC0: LCMCTRL inverts the MADCTL bits, 0xE4: scan direction.
static_assert(leavesPanelConfigAlone(kPicoSystemSetupCmds, 0xC0, 0xE4));

inline constexpr uint8_t kRddidSt7789Id1 = 0x85u;

/// Extract ID1 (first manufacturer byte) from a 4-byte raw 4-wire SPI read of
/// MIPI DCS RDDID (0x04) performed without a hardware dummy clock: MIPI DCS
/// inserts 1 dummy bit before the 24-bit ID, so shifting left by 1 bit recovers
/// ID1 regardless of the dummy bit level or the underlying SPI backend.
inline constexpr uint8_t decodeRddidWithDummyBit(const uint8_t raw[4]) noexcept
{
    return static_cast<uint8_t>((static_cast<unsigned int>(raw[0]) << 1u) | (static_cast<unsigned int>(raw[1]) >> 7u));
}

/// Returns true only when the 4-byte raw RDDID (0x04) read decodes to ST7789 (ID1 = 0x85).
inline constexpr bool isSt7789Rddid(const uint8_t raw[4]) noexcept
{
    return decodeRddidWithDummyBit(raw) == kRddidSt7789Id1;
}

}  // namespace lhal::v2::display::panels::st7789

#endif  // LHAL_V2_HAL_DISPLAY_PANELS_ST7789_HPP_
