// SPDX-License-Identifier: MIT

#ifndef LHAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_HPP_
#define LHAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_HPP_

#include "../../../hal/v2/bytecode/bytecode.hpp"
#include "../../../hal/v2/data.hpp"
#include "../../../hal/v2/remote/session_handle.hpp"
#include "./session.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

namespace lhal::v2::remote {

constexpr size_t kMaxRemoteConfigCacheSize = bus::WireCodec<uart::AccessConfig>::kSize;
static_assert(bus::WireCodec<i2c::MasterAccessConfig>::kSize <= kMaxRemoteConfigCacheSize,
              "remote config cache must fit i2c config");
static_assert(bus::WireCodec<spi::MasterAccessConfig>::kSize <= kMaxRemoteConfigCacheSize,
              "remote config cache must fit spi config");
static_assert(bus::WireCodec<i2s::AccessConfig>::kSize <= kMaxRemoteConfigCacheSize,
              "remote config cache must fit i2s config");
static_assert(bus::WireCodec<pdm::AccessConfig>::kSize <= kMaxRemoteConfigCacheSize,
              "remote config cache must fit pdm config");

class RemoteConfigCache {
public:
    data::ConstDataSpan pending(RemoteSession* session, data::ConstDataSpan cfg) const
    {
        if (cfg.size == 0 || matches(session, cfg)) {
            return {};
        }
        return cfg;
    }

    // Only the exclusive session lease can send configuration and replace
    // these bytes. Concurrent leases can compare them or invalidate a match.
    void rememberSent(RemoteSession* session, data::ConstDataSpan cfg)
    {
        if (session == nullptr || cfg.data == nullptr || cfg.size == 0 || cfg.size > sizeof(_bytes)) {
            _valid = false;
            return;
        }
        ::memcpy(_bytes, cfg.data, cfg.size);
        _size       = cfg.size;
        _generation = session->configGeneration();
        _valid      = true;
    }

    void invalidate()
    {
        _valid = false;
    }

private:
    bool matches(RemoteSession* session, data::ConstDataSpan cfg) const
    {
        return session != nullptr && _valid && _generation == session->configGeneration() && _size == cfg.size &&
               cfg.data != nullptr && ::memcmp(_bytes, cfg.data, cfg.size) == 0;
    }

    uint8_t _bytes[kMaxRemoteConfigCacheSize] = {};
    size_t _size                              = 0;
    uint32_t _generation                      = 0;
    std::atomic<bool> _valid{false};
};

inline std::shared_ptr<RemoteSessionHandle> makeBorrowedSessionHandle(RemoteSession& session)
{
    return session.sharedHandle();
}

result_t<bus::TransferTotals> remoteTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                 types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                 data::ConstDataSpan meta, data::Source* src, size_t tx_len,
                                                 data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                 RemoteConfigCache* config_cache       = nullptr,
                                                 bus::OperationRuntime* interval       = nullptr,
                                                 bus::TransferTotals* confirmed_totals = nullptr);

// Transactional buses use the inline BusTransfer opcode so one public
// transfer maps to exactly one backend/wire transaction. The bounded TX/RX
// sizes are part of the remote backend contract; larger atomic transfers are
// rejected instead of silently becoming several transactions.
result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache = nullptr,
                                                       bus::OperationRuntime* interval = nullptr);
result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache = nullptr,
                                                       bus::OperationRuntime* interval = nullptr);

// Compatibility seam for direct session tests and low-level callers. Proxy
// buses retain one shared handle and use the overload above.
result_t<bus::TransferTotals> remoteTransferWire(RemoteSession* session, types::bus_kind_t kind, uint8_t bus_id,
                                                 data::ConstDataSpan cfg_bytes, data::ConstDataSpan meta,
                                                 data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                                 uint32_t timeout_ms, RemoteConfigCache* config_cache = nullptr,
                                                 bus::OperationRuntime* interval       = nullptr,
                                                 bus::TransferTotals* confirmed_totals = nullptr);

namespace detail {

template <class Config>
inline data::ConstDataSpan encodeRemoteConfig(uint8_t* dst, const Config& cfg)
{
    bus::WireCodec<Config>::encode(dst, cfg);
    return {dst, bus::WireCodec<Config>::kSize};
}

}  // namespace detail
}  // namespace lhal::v2::remote

#endif  // LHAL_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_HPP_
