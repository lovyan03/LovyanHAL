// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_UART_UART_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_UART_UART_INL_

#include "lhal/v2/variants/frameworks/remote/hal/uart/uart.hpp"

#include "lhal/v2/hal/bytecode/bytecode.hpp"
#include "lhal/v2/hal/data/memory.hpp"
#include "lhal/v2/hal/remote/remote.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"
#include "lhal/v2/variants/frameworks/remote/remote_transfer.hpp"

#include <cstdlib>

namespace lhal::v2::uart {

namespace {

bool sameAccessConfig(const uart::AccessConfig& lhs, const uart::AccessConfig& rhs)
{
    return lhs.baud_rate == rhs.baud_rate && lhs.data_bits == rhs.data_bits && lhs.stop_bits == rhs.stop_bits &&
           lhs.parity == rhs.parity && lhs.invert == rhs.invert;
}

bool sameFullAccessConfig(const uart::AccessConfig& lhs, const uart::AccessConfig& rhs)
{
    return sameAccessConfig(lhs, rhs) && lhs.first_byte_timeout == rhs.first_byte_timeout &&
           lhs.inter_byte_timeout == rhs.inter_byte_timeout && lhs.write_timeout == rhs.write_timeout;
}

uint32_t responseWorkMs(const AccessConfig& cfg, size_t tx, size_t rx)
{
    const auto io_ms = remote::detail::remoteUartTransferResponseTimeoutMs(
        bus::detail::waitMilliseconds(cfg.write_timeout), bus::detail::waitMilliseconds(cfg.first_byte_timeout),
        bus::detail::waitMilliseconds(cfg.inter_byte_timeout), tx, rx);
    const uint32_t frame_bits = 1u + cfg.data_bits + cfg.stop_bits + (cfg.parity == parity_t::None ? 0u : 1u);
    const auto wire_ms        = remote::detail::remoteWireDurationMs(tx, frame_bits, cfg.baud_rate);
    return remote::detail::saturatingAddU32(io_ms, wire_ms);
}

}  // namespace

result_t<void> Bus_remote::init(const IBusConfig& config)
{
    remote::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    (void)config;
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return {};
}

result_t<void> Bus_remote::beginOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    context.runtime.ending = bus::EndState::NotRun;
    auto* accessor         = operationOwner(context);
    if (accessor == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    remote::BusLifecycle::Operation operation{*_lifecycle,
                                              bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto locked = _state_mutex.lock(bus::remainingTimeout(context.runtime, service::sharedNowUs()));
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};

    if (_configured && sameFullAccessConfig(_applied_cfg, context.config)) {
        return {};
    }

    IBus* facade = nullptr;
    QuiescenceGrant grant{};
    const bool requires_reconfigure = _configured && !sameAccessConfig(_applied_cfg, context.config);
    if (requires_reconfigure) {
        facade                = &static_cast<IBus&>(accessor->getBus());
        const Channel entered = context.runtime.mode == bus::OperationMode::Tx ? Channel::Tx : Channel::Rx;
        grant                 = facade->tryAcquireOppositeChannel(accessor, entered);
        if (!grant.granted) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
    }
    auto release_gate = [&] {
        if (facade != nullptr) {
            facade->releaseOppositeChannel(accessor, grant);
        }
    };

    uint8_t cfg_buf[bus::WireCodec<uart::AccessConfig>::kSize];
    auto cfg_bytes = remote::detail::encodeRemoteConfig(cfg_buf, context.config);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto encoded = enc.configure(types::bus_kind_t::UART, _bus_id, cfg_bytes);
    if (encoded.has_value()) {
        encoded = enc.end();
    }
    if (!encoded.has_value()) {
        release_gate();
        return lhal::v2::make_unexpected(encoded.error());
    }
    remote::RemoteSessionHandle::Lease lease{*_session, bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!lease) {
        release_gate();
        return lhal::v2::make_unexpected(lease.error());
    }
    auto& session        = lease.session();
    const auto now       = service::sharedNowUs();
    const auto admission = bus::remainingWait(context.runtime, now);
    if (remote::detail::admissionExpired(context.runtime, admission, now)) {
        release_gate();
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto request = session.request({script_buf, script.written()}, admission);
    if (session.lastRequestEnqueued()) context.runtime.noteRequestEnqueued();
    if (!request.has_value()) {
        _config_cache.invalidate();
        release_gate();
        return lhal::v2::make_unexpected(request.error());
    }
    auto decoded = remote::detail::decodeResponseStatus(session.lastResponse());
    if (!decoded.has_value()) {
        _config_cache.invalidate();
        release_gate();
        return lhal::v2::make_unexpected(decoded.error());
    }
    _config_cache.rememberSent(&session, cfg_bytes);
    _applied_cfg = context.config;
    _configured  = true;
    release_gate();
    return {};
}

result_t<void> Bus_remote::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    // There is no distributed close for this Access. Verify the lifecycle
    // gate that closing failed to acquire. The peer guards its own wire.
    remote::BusLifecycle::Operation operation{*_lifecycle, bus::remainingTimeout(runtime, service::sharedNowUs())};
    if (!operation) return lhal::v2::make_unexpected(operation.error());
    return {};
}

result_t<void> Bus_remote::endOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    auto result = [&]() -> result_t<void> {
        remote::BusLifecycle::Operation operation{*_lifecycle, remote::kRemoteCleanupTimeoutMs};
        if (!operation) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = operation.error();
            return lhal::v2::make_unexpected(operation.error());
        }
        (void)context;
        // UART bytecode currently has no begin/end operation opcodes. The local
        // Access still provides channel exclusion and eager configuration; no
        // distributed close can be emitted until that wire seam is added.
        return {};
    }();
    if (result.has_value()) {
        context.runtime.ending = bus::EndState::NotRun;
    } else if (context.runtime.ending != bus::EndState::Stuck) {
        context.runtime.ending = bus::EndState::Unknown;
    }
    return result;
}

result_t<size_t> Bus_remote::writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                          size_t len)
{
    const auto& cfg = context.config;
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (len != 0 && src == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (len == 0) {
        return static_cast<size_t>(0);
    }

    uint8_t cfg_buf[bus::WireCodec<uart::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = responseWorkMs(cfg, len, 0);
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::UART, _bus_id, cfg_bytes, {}, src, len, nullptr, 0,
                                        timeout_ms, &_config_cache, &context.runtime, &confirmed);
    if (!r.has_value()) {
        context.runtime.transfer_progress = confirmed.tx;
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

result_t<size_t> Bus_remote::readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                         size_t len)
{
    const auto& cfg = context.config;
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (len != 0 && dst == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (len == 0) {
        return static_cast<size_t>(0);
    }

    uint8_t cfg_buf[bus::WireCodec<uart::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = responseWorkMs(cfg, 0, len);
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::UART, _bus_id, cfg_bytes, {}, nullptr, 0, dst, len,
                                        timeout_ms, &_config_cache, &context.runtime, &confirmed);
    if (!r.has_value()) {
        context.runtime.transfer_progress = confirmed.rx;
        return lhal::v2::make_unexpected(r.error());
    }
    return r->rx;
}

result_t<bus::TransferTotals> Bus_remote::transferBackend(bus::OperationContext<uart::AccessConfig>& tx_context,
                                                          bus::OperationContext<uart::AccessConfig>& rx_context,
                                                          data::Source* src, size_t tx_len, data::Sink* dst,
                                                          size_t rx_len)
{
    uart::AccessConfig cfg = tx_context.config;
    cfg.first_byte_timeout = rx_context.config.first_byte_timeout;
    cfg.inter_byte_timeout = rx_context.config.inter_byte_timeout;
    auto interval =
        remote::detail::combinedRemoteInterval(tx_context.runtime, rx_context.runtime, tx_len != 0, rx_len != 0);
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(interval)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if ((tx_len != 0 && src == nullptr) || (rx_len != 0 && dst == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (tx_len == 0 && rx_len == 0) {
        return bus::TransferTotals{};
    }

    uint8_t cfg_buf[bus::WireCodec<uart::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = responseWorkMs(cfg, tx_len, rx_len);
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::UART, _bus_id, cfg_bytes, {}, src, tx_len, dst,
                                        rx_len, timeout_ms, &_config_cache, &interval, &confirmed);
    remote::detail::copyRemoteOutcome(interval, tx_context.runtime);
    remote::detail::copyRemoteOutcome(interval, rx_context.runtime);
    // A paired request carries one peer ending; report it once on close.
    auto& closing    = tx_len != 0 ? tx_context.runtime : rx_context.runtime;
    closing.peer_end = bus::detail::combineEndResults(closing.peer_end, interval.peer_end);
    if (!r.has_value()) {
        tx_context.runtime.transfer_progress = confirmed.tx;
        rx_context.runtime.transfer_progress = confirmed.rx;
        return lhal::v2::make_unexpected(r.error());
    }
    return r.value();
}

result_t<size_t> Bus_remote::readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    (void)context;
    return static_cast<size_t>(0);
}

}  // namespace lhal::v2::uart

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_UART_UART_INL_
