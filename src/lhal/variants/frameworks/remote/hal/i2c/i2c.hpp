// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2C_I2C_HPP
#define LHAL_VARIANTS_FRAMEWORKS_REMOTE_HAL_I2C_I2C_HPP

#include "../../../../../hal/v2/i2c/i2c.hpp"
#include "../../../../../hal/v2/bus/hal_backend.hpp"
#include "../../../../../hal/v2/bus/portable_factory.hpp"
#include "../../bus_lease.hpp"
#include "../../remote_transfer.hpp"

#include <cstddef>
#include <cstdint>

namespace lhal::v2::remote {
class RemoteBackend;
}

namespace lhal::v2::i2c {

using remote::RemoteSession;

class Bus_remote : public i2c::IBus {
public:
    Bus_remote() = default;

    Bus_remote(RemoteSession& session, uint8_t bus_id, const i2c::IBusConfig& cfg)
        : Bus_remote{remote::makeBorrowedSessionHandle(session), bus_id, cfg}
    {
    }

    Bus_remote(std::shared_ptr<remote::RemoteSessionHandle> session, uint8_t bus_id, const i2c::IBusConfig& cfg,
               std::shared_ptr<remote::RemoteBusLease> bus_lease = {})
        : _session{std::move(session)},
          _bus_id{bus_id},
          _lifecycle{bus_lease ? bus_lease->lifecycle() : std::make_shared<remote::BusLifecycle>()},
          _bus_lease{std::move(bus_lease)}
    {
        _config = cfg;
    }

    result_t<void> init(const IBusConfig& config);
    const char* backendName(void) const override
    {
        return "remote";
    }
    bus::BusCapabilities capabilities(void) const override
    {
        return _capabilities;
    }
    result_t<bus::WaitFor> maxStallLimit() const override
    {
        if (_stall_limit) return *_stall_limit;
        return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
    }
    /*! @brief Remote bus_id assigned to this proxy on the peer. */
    uint8_t busId(void) const
    {
        return _bus_id;
    }

    std::shared_ptr<remote::RemoteBusLease> remoteBusLease() const
    {
        return _bus_lease;
    }

protected:
    // A registry close (or closeDomain) of the proxy releases the peer's bus.
    bus::CloseOutcome closeBackend(void) override
    {
        if (_bus_lease) {
            return _bus_lease->closeRemote();
        }
        return bus::CloseOutcome::success();
    }
    result_t<void> recoverAccessBackend(const bus::OperationRuntime&) override
    {
        // The peer owns physical recovery; the next RPC retries its entry.
        return {};
    }

    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override;
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override;
    bool transferBusyBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override;

private:
    friend class remote::RemoteBackend;

    void setRemoteCapabilities(const bus::BusCapabilities& value, std::optional<bus::WaitFor> stall)
    {
        _capabilities = value;
        _stall_limit  = stall;
    }

    static size_t encodeI2cMeta(uint8_t* buf, const i2c::MasterAccessConfig& cfg, const i2c::TransferDesc& desc);

    std::shared_ptr<remote::RemoteSessionHandle> _session;
    uint8_t _bus_id                                  = 0;
    std::shared_ptr<remote::BusLifecycle> _lifecycle = std::make_shared<remote::BusLifecycle>();
    std::shared_ptr<remote::RemoteBusLease> _bus_lease;
    bool _has_totals = false;
    bus::TransferTotals _last_totals;
    remote::RemoteConfigCache _config_cache;
    bus::BusCapabilities _capabilities;
    std::optional<bus::WaitFor> _stall_limit;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_remote(const bus::LocalResourceContext&, const IBusConfig&)
{
    return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
}

}  // namespace lhal::v2::i2c

#endif
