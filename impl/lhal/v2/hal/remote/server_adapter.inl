// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_ADAPTER_INL_
#define LHAL_REMOTE_SERVER_ADAPTER_INL_

#include "lhal/v2/hal/remote/server_adapter.hpp"

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/remote/wire_drain.hpp"

namespace lhal::v2::remote {

result_t<size_t> RemoteServerAdapter::service()
{
    if (_external_poll && error::isError(_frame_handler_error)) {
        // Under external poll the wire service pumps the decoder, so
        // decodeWire's recovery boundary never runs: surface the latched
        // handler error here (once) and clear it, or onFrame keeps
        // dropping every later frame forever.
        const auto latched   = _frame_handler_error;
        _frame_handler_error = error::error_t::OK;
        _pending_count       = 0;
        return lhal::v2::make_unexpected(latched);
    }
    // Drain before the first poll: the poll handler writes frames (GPIO
    // events, worker completions) and fails when the encoder output is
    // full, which would otherwise livelock here -- every later service()
    // would fail at the same write before ever reaching drainTx.
    if (!_external_poll) {
        auto drained = drainTx();
        if (!drained.has_value()) {
            return lhal::v2::make_unexpected(drained.error());
        }
    }
    if (_poll_handler != nullptr) {
        auto poll = _poll_handler(_poll_handler_ctx, *_enc);
        if (!poll.has_value()) {
            return lhal::v2::make_unexpected(poll.error());
        }
    }
    if (!_external_poll) {
        auto drained = drainTx();
        if (!drained.has_value()) {
            return lhal::v2::make_unexpected(drained.error());
        }
    }
    if (!_external_poll) {
        auto decoded = decodeWire();
        if (!decoded.has_value()) {
            return lhal::v2::make_unexpected(decoded.error());
        }
    }
    size_t count   = _pending_count;
    _pending_count = 0;
    if (_poll_handler != nullptr) {
        auto poll = _poll_handler(_poll_handler_ctx, *_enc);
        if (!poll.has_value()) {
            return lhal::v2::make_unexpected(poll.error());
        }
    }
    if (!_external_poll) {
        // Advertise credit after _poll_handler() so blocks consumed by a
        // pending stream (e.g. SPI DMA) are reflected in this same cycle.
        sendCreditIfChanged();
        auto flushed = flushTx();
        if (!flushed.has_value()) {
            return lhal::v2::make_unexpected(flushed.error());
        }
    }
    return count;
}

result_t<void> RemoteServerAdapter::decodeWire()
{
    auto drained = drainTx();
    if (!drained.has_value()) {
        return lhal::v2::make_unexpected(drained.error());
    }
    // A decoder pump is the recovery boundary for frame-handler failures:
    // an error latched by an external pumper since the last boundary is
    // surfaced (and cleared) here first, and a fresh failure from this
    // pump is likewise returned once and cleared, so a stored error
    // always means "not yet surfaced to any caller".
    if (error::isError(_frame_handler_error)) {
        const auto latched   = _frame_handler_error;
        _frame_handler_error = error::error_t::OK;
        _pending_count       = 0;
        return lhal::v2::make_unexpected(latched);
    }
    auto decoded = _dec->pump(*_wire_rx);
    if (error::isError(_frame_handler_error)) {
        // service() cannot return a count together with an error. Do not carry
        // successfully handled frames from the failed batch into a later call.
        const auto latched   = _frame_handler_error;
        _frame_handler_error = error::error_t::OK;
        _pending_count       = 0;
        return lhal::v2::make_unexpected(latched);
    }
    if (!decoded.has_value()) {
        return lhal::v2::make_unexpected(decoded.error());
    }
    return {};
}

result_t<void> RemoteServerAdapter::pumpWire()
{
    auto decoded = decodeWire();
    if (!decoded.has_value()) {
        return lhal::v2::make_unexpected(decoded.error());
    }
    sendCreditIfChanged();
    return flushTx();
}

result_t<void> RemoteServerAdapter::flushTx()
{
    auto encoded = _enc->pump();
    if (!encoded.has_value()) {
        return lhal::v2::make_unexpected(encoded.error());
    }
    auto drained = drainTx();
    if (!drained.has_value()) {
        return lhal::v2::make_unexpected(drained.error());
    }
    return {};
}

result_t<detail::DrainProgress> RemoteServerAdapter::drainTx()
{
    return detail::drainToSink(_enc->output(), *_wire_tx);
}

void RemoteServerAdapter::frameHandlerThunk(void* ctx, const frame::View& view)
{
    static_cast<RemoteServerAdapter*>(ctx)->onFrame(view);
}

void RemoteServerAdapter::onFrame(const frame::View& view)
{
    if (view.kind == frame::Kind::Credit) {
        detail::applyCredit(*_enc, view);
        LHAL_DIAG("credit applied free=%u remote=%u", static_cast<unsigned>(view.b3),
                  static_cast<unsigned>(_enc->remoteCredit()));
        return;
    }
    if (error::isError(_frame_handler_error)) {
        return;
    }
    if (view.kind == frame::Kind::HelloReq) {
        // A handshake may come from a new client whose counts start at zero.
        // Re-anchor on its next acknowledged Credit, and advertise ours at
        // once so it can anchor before it sends any Data. The request goes
        // through the decoder: under external poll the Credit is sent by the
        // wire service's notifier, not this adapter's.
        _enc->resyncRemoteCredit();
        _dec->requestCreditReadvertise();
    }
    if (_handler != nullptr) {
        auto handled = _handler(_handler_ctx, view.kind, view.b3, view.payload, *_enc, *_dec);
        if (!handled.has_value()) {
            _frame_handler_error = handled.error();
            return;
        }
    } else {
        LHAL_DIAG("frame dropped kind=%d (no handler installed)", static_cast<int>(view.kind));
    }
    ++_pending_count;
}

void RemoteServerAdapter::sendCreditIfChanged()
{
    _credit.pump(*_enc, *_dec);
}

service::ServicePoll RemoteWireService::serviceImpl(const service::ServiceContext& ctx)
{
    (void)ctx;
    auto drained = drainTx();
    if (!drained.has_value()) {
        return service::ServiceResult::Error;
    }
    auto decoded = _dec->pump(*_wire_rx);
    if (!decoded.has_value()) {
        return service::ServiceResult::Error;
    }
    _credit.pump(*_enc, *_dec);
    auto encoded = _enc->pump();
    if (!encoded.has_value()) {
        return service::ServiceResult::Error;
    }
    drained = drainTx();
    if (!drained.has_value()) {
        return service::ServiceResult::Error;
    }
    return service::ServiceResult::Progress;
}

result_t<detail::DrainProgress> RemoteWireService::drainTx()
{
    return detail::drainToSink(_enc->output(), *_wire_tx);
}

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_ADAPTER_INL_
