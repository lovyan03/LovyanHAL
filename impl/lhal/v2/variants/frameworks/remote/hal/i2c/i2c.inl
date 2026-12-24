// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2C_I2C_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2C_I2C_INL_

#include "lhal/v2/variants/frameworks/remote/hal/i2c/i2c.hpp"

#include "lhal/v2/variants/frameworks/remote/remote_transfer.hpp"

#include <cstring>

namespace lhal::v2::i2c {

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

result_t<void> Bus_remote::transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                           const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                           data::Sink* dst, size_t rx_len)
{
    context.runtime.ending = bus::EndState::NotRun;
    auto result            = [&]() -> result_t<void> {
        auto* owner     = &bus::OperationSlot::contextOwner(context);
        const auto& cfg = context.config;
        remote::BusLifecycle::Operation operation{*_lifecycle, remote::detail::localRequestLockMs(context.runtime)};
        if (!operation) {
            return lhal::v2::make_unexpected(operation.error());
        }
        (void)owner;
        if (_session == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (cfg.freq == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if ((tx_len != 0 && src == nullptr) || (rx_len != 0 && dst == nullptr)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        // meta_buf only reserves PREFIX_CAPACITY bytes for the prefix; reject an
        // over-length prefix instead of overflowing the stack buffer in encodeI2cMeta.
        if (desc.prefix_len > i2c::TransferDesc::PREFIX_CAPACITY) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }

        uint8_t cfg_buf[bus::WireCodec<i2c::MasterAccessConfig>::kSize];
        auto wire_config = cfg;
        if (desc.isIndependentProbe()) wire_config.stall_limit.reset();
        if (wire_config.stall_limit && !wire_config.stall_limit->representable())
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        auto cfg_bytes = remote::detail::encodeRemoteConfig(cfg_buf, wire_config);
        // A proxy may not know its peer's effective stall limit. Allow the
        // longest supported SCL timer (31-bit exponent at 40 MHz) per pulse.
        const uint64_t bytes                    = remote::detail::saturatingAddU64(tx_len, rx_len);
        const uint64_t phased_bytes             = remote::detail::saturatingAddU64(bytes, desc.prefix_len + 4u);
        const uint64_t pulses                   = remote::detail::saturatingMulU64(phased_bytes, 9u);
        constexpr uint64_t kMaxEffectiveStallUs = 53687091u;
        const uint64_t stall_us                 = wire_config.stall_limit
                                                                 ? remote::detail::saturatingMulU64(wire_config.stall_limit->microseconds(), 2u)
                                                                 : kMaxEffectiveStallUs;
        const uint64_t stall_ms                 = stall_us / 1000 + (stall_us % 1000 != 0);
        const uint64_t budget_ms                = remote::detail::saturatingMulU64(pulses, stall_ms);
        const uint32_t nominal_ms               = remote::detail::remoteWireBitDurationMs(pulses, cfg.freq);
        const auto wire_ms                      = static_cast<uint32_t>(
            std::min<uint64_t>(remote::detail::saturatingAddU64(budget_ms, nominal_ms), types::TIMEOUT_FOREVER - 1));
        result_t<bus::TransferTotals> r;
        const size_t inline_tx_limit = remote::kMaxAtomicI2CTxBase - desc.prefix_len;
        if (rx_len == 0 && tx_len > inline_tx_limit) {
            uint8_t meta[1 + i2c::TransferDesc::PREFIX_CAPACITY];
            const size_t meta_len = encodeI2cMeta(meta, cfg, desc);
            r = remote::remoteTransferWire(_session, types::bus_kind_t::I2C, _bus_id, cfg_bytes, {meta, meta_len}, src,
                                                      tx_len, nullptr, 0, wire_ms, &_config_cache, &context.runtime);
            if (r.has_value() && r->tx != tx_len) {
                _config_cache.invalidate();
                return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            }
        } else {
            r = remote::remoteAtomicTransferWire(_session, _bus_id, cfg_bytes, desc, src, tx_len, dst, rx_len, wire_ms,
                                                            &_config_cache, &context.runtime);
        }
        if (!r.has_value()) {
            return lhal::v2::make_unexpected(r.error());
        }
        _last_totals = r.value();
        _has_totals  = true;
        return {};
    }();
    return result;
}

result_t<bus::TransferTotals> Bus_remote::waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context)
{
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;
    remote::BusLifecycle::Operation operation{*_lifecycle};
    if (!operation) {
        return lhal::v2::make_unexpected(operation.error());
    }
    (void)owner;
    (void)cfg;
    auto out    = _has_totals ? _last_totals : bus::TransferTotals{};
    _has_totals = false;
    _last_totals.clear();
    return out;
}

bool Bus_remote::transferBusyBackend(bus::OperationContext<i2c::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    remote::BusLifecycle::Operation operation{*_lifecycle, 0};
    if (!operation) {
        return false;
    }
    (void)owner;
    return false;
}

size_t Bus_remote::encodeI2cMeta(uint8_t* buf, const i2c::MasterAccessConfig& cfg, const i2c::TransferDesc& desc)
{
    buf[0] = desc.prefix_len;
    if (desc.prefix_len > 0) {
        ::memcpy(buf + 1, desc.prefix, desc.prefix_len);
    }
    (void)cfg;
    return 1 + desc.prefix_len;
}

}  // namespace lhal::v2::i2c

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2C_I2C_INL_
