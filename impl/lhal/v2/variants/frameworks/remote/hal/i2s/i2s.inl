// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2S_I2S_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2S_I2S_INL_

#include "lhal/v2/variants/frameworks/remote/hal/i2s/i2s.hpp"

#include "lhal/v2/hal/bytecode/bytecode.hpp"
#include "lhal/v2/hal/data/memory.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"
#include "lhal/v2/variants/frameworks/remote/remote_transfer.hpp"

#include <cstdlib>

namespace lhal::v2::i2s {

namespace {
// Independent finite bound for internal termination bookkeeping.
constexpr uint32_t kRemoteCleanupLockTimeoutMs = 1000;

}  // namespace

result_t<void> Bus_remote::init(const IBusConfig& config)
{
    if (config.pin_bclk < 0 || config.pin_ws < 0 || (config.pin_dout < 0 && config.pin_din < 0)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    remote::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return {};
}

result_t<void> Bus_remote::beginOperationBackend(bus::OperationContext<i2s::AccessConfig>& context)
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
    const bool tx = context.runtime.mode == bus::OperationMode::Tx;
    const bool rx = context.runtime.mode == bus::OperationMode::Rx;
    if (!tx && !rx) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto locked = _operation_mutex.lock(bus::remainingTimeout(context.runtime, service::sharedNowUs()));
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock unlocker{_operation_mutex};
    const bus::IAccessor* opposite = (tx ? _active_rx_owner : _active_tx_owner).load(std::memory_order_acquire);
    if (opposite != nullptr && _operation_configured &&
        (_active_operation_cfg.sample_rate_hz != context.config.sample_rate_hz ||
         _active_operation_cfg.bits_per_sample != context.config.bits_per_sample ||
         _active_operation_cfg.channels != context.config.channels)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (opposite != nullptr && _operation_configured) {
        // TX and RX share one remote I2S format.  The first side has already
        // configured it; opening the matching opposite side must only acquire
        // that side's authority, not emit a duplicate configure request.
        if (tx) {
            _active_tx_owner.store(accessor, std::memory_order_release);
        } else {
            _active_rx_owner.store(accessor, std::memory_order_release);
        }
        return {};
    }
    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    auto cfg_bytes = remote::detail::encodeRemoteConfig(cfg_buf, context.config);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    auto encoded = encoder.configure(types::bus_kind_t::I2S, _bus_id, cfg_bytes);
    if (encoded.has_value()) {
        encoded = encoder.end();
    }
    if (!encoded.has_value()) {
        return lhal::v2::make_unexpected(encoded.error());
    }
    remote::RemoteSessionHandle::Lease lease{*_session, bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!lease) {
        return lhal::v2::make_unexpected(lease.error());
    }
    auto& session        = lease.session();
    const auto now       = service::sharedNowUs();
    const auto admission = bus::remainingWait(context.runtime, now);
    if (remote::detail::admissionExpired(context.runtime, admission, now)) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto requested = session.request({script_buf, script.written()}, admission);
    if (session.lastRequestEnqueued()) context.runtime.noteRequestEnqueued();
    if (!requested.has_value()) {
        _config_cache.invalidate();
        return lhal::v2::make_unexpected(requested.error());
    }
    auto decoded = remote::detail::decodeResponseStatus(session.lastResponse());
    if (!decoded.has_value()) {
        _config_cache.invalidate();
        return lhal::v2::make_unexpected(decoded.error());
    }
    _config_cache.rememberSent(&session, cfg_bytes);
    if (tx) {
        _active_tx_owner.store(accessor, std::memory_order_release);
    } else {
        _active_rx_owner.store(accessor, std::memory_order_release);
    }
    _active_operation_cfg = context.config;
    _operation_configured = true;
    return {};
}

result_t<void> Bus_remote::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    remote::BusLifecycle::Operation operation{*_lifecycle, bus::remainingTimeout(runtime, service::sharedNowUs())};
    if (!operation) return lhal::v2::make_unexpected(operation.error());
    auto locked = _operation_mutex.lock(bus::remainingTimeout(runtime, service::sharedNowUs()));
    if (!locked.has_value()) return locked;
    runtime::ScopedUnlock unlocker{_operation_mutex};
    if (_active_tx_owner.load(std::memory_order_acquire) == nullptr &&
        _active_rx_owner.load(std::memory_order_acquire) == nullptr) {
        _operation_configured = false;
    }
    return {};
}

result_t<void> Bus_remote::endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    auto result = [&]() -> result_t<void> {
        auto* accessor     = operationOwner(context);
        auto& active       = context.runtime.mode == bus::OperationMode::Tx ? _active_tx_owner : _active_rx_owner;
        auto recover_owner = [&] {
            bus::IAccessor* expected = accessor;
            (void)active.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel);
        };
        remote::BusLifecycle::Operation operation{*_lifecycle, remote::kRemoteCleanupTimeoutMs};
        if (!operation) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = operation.error();
            recover_owner();
            return lhal::v2::make_unexpected(operation.error());
        }
        auto locked = _operation_mutex.lock(kRemoteCleanupLockTimeoutMs);
        if (!locked.has_value()) {
            recover_owner();
            // The cleanup mutex is backend housekeeping, not caller I/O.
            if (locked.error() == error::error_t::TIMEOUT_ERROR) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = locked.error();
            }
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock unlocker{_operation_mutex};
        if (active.load(std::memory_order_acquire) != accessor) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        active.store(nullptr, std::memory_order_release);
        if (_active_tx_owner.load(std::memory_order_acquire) == nullptr &&
            _active_rx_owner.load(std::memory_order_acquire) == nullptr) {
            _operation_configured = false;
        }
        return {};
    }();
    if (context.runtime.ending != bus::EndState::Stuck) {
        context.runtime.ending = result.has_value() ? bus::EndState::Released : bus::EndState::Unknown;
    }
    return result;
}

result_t<size_t> Bus_remote::writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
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

    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = remote::detail::remotePcmResponseTimeoutMs(
        cfg.sample_rate_hz, cfg.bits_per_sample, cfg.channels, bus::detail::waitMilliseconds(cfg.write_timeout), len);
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::I2S, _bus_id, cfg_bytes, {}, src, len, nullptr, 0,
                                        timeout_ms, &_config_cache, &context.runtime, &confirmed);
    if (!r.has_value()) {
        context.runtime.transfer_progress = confirmed.tx;
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

result_t<size_t> Bus_remote::writableBytesBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    (void)context;
    return static_cast<size_t>(0);
}

result_t<size_t> Bus_remote::readBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Sink* dst, size_t len)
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

    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = remote::detail::remotePcmResponseTimeoutMs(
        cfg.sample_rate_hz, cfg.bits_per_sample, cfg.channels, bus::detail::waitMilliseconds(cfg.read_timeout), len);
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::I2S, _bus_id, cfg_bytes, {}, nullptr, 0, dst, len,
                                        timeout_ms, &_config_cache, &context.runtime, &confirmed);
    if (!r.has_value()) {
        context.runtime.transfer_progress = confirmed.rx;
        return lhal::v2::make_unexpected(r.error());
    }
    return r->rx;
}

result_t<bus::TransferTotals> Bus_remote::transferBackend(bus::OperationContext<i2s::AccessConfig>& tx_context,
                                                          bus::OperationContext<i2s::AccessConfig>& rx_context,
                                                          data::Source* src, size_t tx_len, data::Sink* dst,
                                                          size_t rx_len)
{
    const auto& tx_cfg = tx_context.config;
    const auto& rx_cfg = rx_context.config;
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

    if (tx_len != 0 && rx_len != 0 &&
        (tx_cfg.sample_rate_hz != rx_cfg.sample_rate_hz || tx_cfg.bits_per_sample != rx_cfg.bits_per_sample ||
         tx_cfg.channels != rx_cfg.channels)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }

    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    auto cfg              = tx_len != 0 ? tx_cfg : rx_cfg;
    cfg.write_timeout     = tx_cfg.write_timeout;
    cfg.read_timeout      = rx_cfg.read_timeout;
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = remote::detail::saturatingAddU32(
        remote::detail::remotePcmResponseTimeoutMs(tx_cfg.sample_rate_hz, tx_cfg.bits_per_sample, tx_cfg.channels,
                                                   bus::detail::waitMilliseconds(tx_cfg.write_timeout), tx_len),
        remote::detail::remotePcmResponseTimeoutMs(rx_cfg.sample_rate_hz, rx_cfg.bits_per_sample, rx_cfg.channels,
                                                   bus::detail::waitMilliseconds(rx_cfg.read_timeout), rx_len));
    bus::TransferTotals confirmed{};
    auto r = remote::remoteTransferWire(_session, types::bus_kind_t::I2S, _bus_id, cfg_bytes, {}, src, tx_len, dst,
                                        rx_len, timeout_ms, &_config_cache, &interval, &confirmed);
    if (!r.has_value()) {
        tx_context.runtime.transfer_progress = confirmed.tx;
        rx_context.runtime.transfer_progress = confirmed.rx;
    }
    remote::detail::copyRemoteOutcome(interval, tx_context.runtime);
    remote::detail::copyRemoteOutcome(interval, rx_context.runtime);
    // A paired request carries one peer ending; report it once on close.
    auto& closing    = tx_len != 0 ? tx_context.runtime : rx_context.runtime;
    closing.peer_end = bus::detail::combineEndResults(closing.peer_end, interval.peer_end);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r.value();
}

result_t<size_t> Bus_remote::readableBytesBackend(bus::OperationContext<i2s::AccessConfig>& context)
{
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    (void)context;
    return static_cast<size_t>(0);
}

}  // namespace lhal::v2::i2s

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2S_I2S_INL_
