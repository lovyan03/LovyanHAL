// SPDX-License-Identifier: MIT
#ifndef LHAL_UART_BUS_STREAMING_HPP_
#define LHAL_UART_BUS_STREAMING_HPP_

#include "uart.hpp"
#include "../bus/transfer_drain.hpp"

namespace lhal::v2::uart {

/*!
  @brief Base for stream-oriented uart::IBus implementations.

  Provides the Source/Sink loop + first_byte/inter_byte timeout logic
  that every streaming bus (POSIX fd, ESP-IDF UART, USB-JTAG, USB CDC,
  stdio, ...) shares. Subclasses implement only the raw byte I/O:

    rawWrite(data, len, timeout_ms) — push bytes to the transport
    rawRead(buf, len, timeout_ms)   — pull bytes from the transport
    rawReadableBytes()              — bytes available without blocking

  Raw I/O return-value contract (the base loop depends on this):
    - Success: number of bytes transferred (>0).
    - Zero:    no data could be transferred (base loop breaks normally).
    - Error:   make_unexpected(error_t). Timeouts that the caller must
               see MUST be returned as make_unexpected(TIMEOUT_ERROR),
               not as zero (zero means "no data right now", not "timed
               out"). Before any progress the base loop propagates the
               error. After progress it returns the accepted prefix as a
               short success so retry cannot duplicate those bytes.

  Subclasses may override write()/read()/readableBytes() when the
  default loop is insufficient (e.g. applyConfig, post-write drain
  wait, write coalescing).
 */
class Bus_streaming : public IBus {
public:
    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::FullDuplex)
            .build();
    }

protected:
    result_t<size_t> writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len) override;
    result_t<size_t> readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len) override;
    result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>& context) override;

    void resetReadDrainState()
    {
        _rx_state.reset();
    }

    // Internal provider boundary retains checked integer milliseconds.
    virtual result_t<size_t> rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms) = 0;
    virtual result_t<size_t> rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)         = 0;
    virtual result_t<size_t> rawReadableBytes()                                             = 0;

private:
    bus::StreamingRxState _rx_state;
};

}  // namespace lhal::v2::uart

#endif  // LHAL_UART_BUS_STREAMING_HPP_
