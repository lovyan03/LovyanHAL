// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_SDK_IO_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2S_SDK_IO_HPP

#include "../../../../../hal/bus/wait.hpp"
#include "../../../freertos/hal/runtime/time.hpp"

namespace lhal::v2::i2s::detail_espidf_i2s {

constexpr bool sdkTicksMatch(uint32_t ms, uint32_t rate_hz, uint64_t converted_ticks)
{
    return converted_ticks == (static_cast<uint64_t>(ms) * rate_hz) / 1000u;
}

inline result_t<uint32_t> sdkIoTimeoutMs(bus::Wait wait)
{
    if (wait.forever()) {
        // Use the I2S SDK convention. The SDK still runs pdMS_TO_TICKS
        // on portMAX_DELAY. With 32-bit multiplication this ends a DMA
        // queue wait after about 11.9 h at 100 Hz or 71 min at 1 kHz.
        // TX reports TIMEOUT_ERROR if nothing moved, or a short count.
        // RX reports a short count, including zero.
        return static_cast<uint32_t>(portMAX_DELAY);
    }
    if (!bus::detail::waitFitsMilliseconds(wait)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const auto ms = ::lhal::v2::detail::timeoutMsWithTickPhase(bus::detail::waitMilliseconds(wait));
    if (!ms.has_value()) {
        return ms;
    }
    // Some SDK kernels multiply in TickType_t before dividing, which can
    // overflow even when the resulting tick count would fit.
    if (!sdkTicksMatch(*ms, configTICK_RATE_HZ, pdMS_TO_TICKS(*ms))) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return ms;
}

}  // namespace lhal::v2::i2s::detail_espidf_i2s
#endif
