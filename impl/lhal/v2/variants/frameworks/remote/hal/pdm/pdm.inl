// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_PDM_PDM_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_PDM_PDM_INL

#include "lhal/v2/variants/frameworks/remote/hal/pdm/pdm.hpp"

#include "lhal/v2/hal/bytecode/bytecode.hpp"
#include "lhal/v2/hal/data/memory.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"

namespace lhal::v2::pdm {

result_t<void> Bus_remote::init(const IBusConfig& config)
{
    if (config.pin_clk < 0 || config.pin_din < 0 || config.rx_buffer_size == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    remote::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    return _session ? result_t<void>{} : lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
}

result_t<void> Bus_remote::beginOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    context.runtime.ending = bus::EndState::NotRun;
    remote::BusLifecycle::Operation operation{*_lifecycle,
                                              bus::remainingTimeout(context.runtime, service::sharedNowUs())};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    if (_session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    uint8_t cfg_buf[bus::WireCodec<pdm::AccessConfig>::kSize];
    auto cfg_bytes = remote::detail::encodeRemoteConfig(cfg_buf, context.config);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    auto encoded = encoder.configure(types::bus_kind_t::PDM, _bus_id, cfg_bytes);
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

result_t<void> Bus_remote::endOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    auto result = [&]() -> result_t<void> {
        (void)context;
        remote::BusLifecycle::Operation operation{*_lifecycle, remote::kRemoteCleanupTimeoutMs};
        if (!operation) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = operation.error();
            return lhal::v2::make_unexpected(operation.error());
        }
        return {};
    }();
    if (result.has_value()) {
        context.runtime.ending = bus::EndState::NotRun;
    } else if (context.runtime.ending != bus::EndState::Stuck) {
        context.runtime.ending = bus::EndState::Unknown;
    }
    return result;
}

result_t<size_t> Bus_remote::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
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
        return size_t{0};
    }
    uint8_t cfg_buf[bus::WireCodec<pdm::AccessConfig>::kSize];
    auto cfg_bytes        = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto timeout_ms = remote::detail::remotePcmResponseTimeoutMs(
        cfg.sample_rate_hz, cfg.bits_per_sample, cfg.channels, bus::detail::waitMilliseconds(cfg.read_timeout), len);
    auto transferred = remote::remoteTransferWire(_session, types::bus_kind_t::PDM, _bus_id, cfg_bytes, {}, nullptr, 0,
                                                  dst, len, timeout_ms, &_config_cache, &context.runtime);
    if (!transferred.has_value()) {
        return lhal::v2::make_unexpected(transferred.error());
    }
    return transferred->rx;
}

result_t<size_t> Bus_remote::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    return size_t{0};
}

}  // namespace lhal::v2::pdm

#endif
