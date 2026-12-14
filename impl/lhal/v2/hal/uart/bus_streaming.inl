// SPDX-License-Identifier: MIT
#ifndef LHAL_UART_BUS_STREAMING_INL_
#define LHAL_UART_BUS_STREAMING_INL_

#include "lhal/v2/hal/uart/bus_streaming.hpp"

#include "lhal/v2/hal/bus/transfer_drain.hpp"

#include <utility>

namespace lhal::v2::uart {

result_t<size_t> Bus_streaming::writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src,
                                             size_t len)
{
    const auto& cfg = context.config;
    auto drained =
        bus::drainSourceStreaming(src, len, [&](data::ConstDataSpan span, size_t) -> result_t<bus::StreamChunkOutcome> {
            auto w = rawWrite(span.data, span.size, bus::detail::waitMilliseconds(cfg.write_timeout));
            if (!w.has_value()) {
                return lhal::v2::make_unexpected(w.error());
            }
            if (*w == 0) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            // A partial raw write is not a stop: the next chunk waits its own
            // write_timeout for send-buffer space, and a genuinely full
            // transport reports 0 on that attempt, which ends the drain.
            return bus::StreamChunkOutcome{w.value(), false};
        });
    context.runtime.transfer_progress = drained.sent;
    return drained.publicResult();
}

result_t<size_t> Bus_streaming::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    const auto& cfg                   = context.config;
    auto drained                      = bus::drainSinkStreaming(_rx_state, *localResources().memory, dst, len,
                                                                [&](data::DataSpan span, size_t done) -> result_t<bus::StreamChunkOutcome> {
                                               const uint32_t timeout =
                                                   (done == 0) ? bus::detail::waitMilliseconds(cfg.first_byte_timeout)
                                                                                    : bus::detail::waitMilliseconds(cfg.inter_byte_timeout);
                                               auto r = rawRead(span.data, span.size, timeout);
                                               if (!r.has_value()) {
                                                   return lhal::v2::make_unexpected(r.error());
                                               }
                                               return bus::StreamChunkOutcome{r.value(), false};
                                           });
    context.runtime.transfer_progress = drained.committed;
    return drained.publicResult();
}

result_t<size_t> Bus_streaming::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    auto readable = rawReadableBytes();
    if (!readable.has_value()) {
        return readable;
    }
    const size_t pending = _rx_state.pendingBytes();
    return readable.value() > static_cast<size_t>(-1) - pending ? static_cast<size_t>(-1) : readable.value() + pending;
}

}  // namespace lhal::v2::uart

#endif  // LHAL_UART_BUS_STREAMING_INL_
