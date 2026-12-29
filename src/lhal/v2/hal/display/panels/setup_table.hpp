// SPDX-License-Identifier: MIT
//
// Compile-time check of panel setup command tables.
#ifndef LHAL_V2_HAL_DISPLAY_PANELS_SETUP_TABLE_HPP_
#define LHAL_V2_HAL_DISPLAY_PANELS_SETUP_TABLE_HPP_

#include <cstddef>
#include <cstdint>

namespace lhal::v2::display::panels {

/// True when a `[param_len | (0x80 for 120 ms delay), cmd, params...]` table is
/// well formed and leaves color order, inversion, orientation and pixel format
/// to the panel config: it has no MADCTL (0x36), COLMOD (0x3A), INVOFF (0x20)
/// or INVON (0x21). List in `reserved` the vendor commands of the controller
/// that change the scan direction or the meaning of MADCTL.
///
/// An orientation value is only right together with the scan direction it was
/// found with. Keeping both out of the tables lets every panel start from the
/// reset defaults of its controller.
template <size_t N, class... Cmds>
constexpr bool leavesPanelConfigAlone(const uint8_t (&table)[N], Cmds... reserved) noexcept
{
    size_t i = 0u;
    while (i < N) {
        if (table[i] == 0xFFu) {
            return i + 1u == N;
        }
        if (i + 1u >= N) {
            return false;
        }
        const uint8_t cmd = table[i + 1u];
        if (cmd == 0x36u || cmd == 0x3Au || cmd == 0x20u || cmd == 0x21u || ((cmd == reserved) || ...)) {
            return false;
        }
        i += 2u + static_cast<size_t>(table[i] & 0x7Fu);
    }
    return false;
}

}  // namespace lhal::v2::display::panels

#endif  // LHAL_V2_HAL_DISPLAY_PANELS_SETUP_TABLE_HPP_
