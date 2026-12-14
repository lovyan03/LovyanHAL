// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_DETAIL_PORT_LEDGER_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_DETAIL_PORT_LEDGER_HPP

#include <atomic>
#include <cstdint>

// The direct LL slave and both master drivers compete for the same bit.
namespace lhal::v2::i2c::detail_espidf_i2c_slave {
inline std::atomic<uint32_t>& activePortMask()
{
    static std::atomic<uint32_t> mask{0};
    return mask;
}
inline bool tryClaimPort(int8_t port)
{
    if (port < 0 || port >= 32) return false;
    const uint32_t bit = uint32_t{1} << port;
    return (activePortMask().fetch_or(bit, std::memory_order_acq_rel) & bit) == 0;
}

inline void releasePort(int8_t port)
{
    if (port >= 0 && port < 32) activePortMask().fetch_and(~(uint32_t{1} << port), std::memory_order_release);
}
}  // namespace lhal::v2::i2c::detail_espidf_i2c_slave

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_DETAIL_PORT_LEDGER_HPP
