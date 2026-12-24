// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_READ_AVAILABLE_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_READ_AVAILABLE_HPP

#if defined(ESP_PLATFORM)

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>

#include <cstddef>
#include <cstdint>

namespace lhal::v2::uart::impl_espidf {

/*!
  @brief Wait up to `ticks` for the first byte, then take what is buffered.

  `uart_read_bytes` collects until the whole length has arrived and waits
  `ticks` again for every further chunk. Passing it the request length would
  hold a short packet for another first-byte wait (without end when that wait
  is infinite) and leave the inter-byte wait unused.

  The SDK applies `ticks` to the port's reader lock and to the data in turn, so
  a call that first waits for another reader can take up to twice as long.

  @return Bytes read (0 on timeout), or a negative value on a driver error.
 */
inline int readAvailable(::uart_port_t port, uint8_t* buf, size_t len, ::TickType_t ticks)
{
    const auto request = static_cast<uint32_t>(len < INT32_MAX ? len : INT32_MAX);
    if (request == 0) return 0;
    const int buffered = ::uart_read_bytes(port, buf, request, 0);
    // Without a wait, a port another task is reading also reports -1. Only the
    // waiting call below tells that apart from a driver error.
    if (buffered > 0 || ticks == 0) return buffered;
    const int first = ::uart_read_bytes(port, buf, 1, ticks);
    if (first <= 0 || request == 1) return first;
    const int rest = ::uart_read_bytes(port, buf + 1, request - 1, 0);
    // The first byte is already taken: a failure here shows up on the next read.
    return rest > 0 ? first + rest : first;
}

}  // namespace lhal::v2::uart::impl_espidf

#endif  // ESP_PLATFORM

#endif
