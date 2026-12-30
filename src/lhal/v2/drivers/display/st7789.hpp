// SPDX-License-Identifier: MIT
//
// Sitronix ST7789 LCD controller: identification.
// Supported: ST7789 (host tests only).
#ifndef LHAL_V2_DRIVERS_DISPLAY_ST7789_HPP_
#define LHAL_V2_DRIVERS_DISPLAY_ST7789_HPP_

#include <cstdint>

namespace lhal::v2::drivers::display {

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

}  // namespace lhal::v2::drivers::display

#endif  // LHAL_V2_DRIVERS_DISPLAY_ST7789_HPP_
