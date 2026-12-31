// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_HPP_

#include "../../../hal/bus/hal_backend.hpp"
#include "../../../hal/data/memory.hpp"
#include "../../../hal/remote/remote.hpp"
#include "bus_lease.hpp"
#include "hal/i2c/i2c.hpp"
#include "hal/i2s/i2s.hpp"
#include "hal/pdm/pdm.hpp"
#include "hal/spi/spi.hpp"
#include "hal/uart/uart.hpp"
#include "session.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace lhal::v2::remote {

// ---- RemoteBackend ---------------------------------------------------------
// IHalBackend implementation for remote (peer MCU) connections.
// Takes an established RemoteSession; transport setup is the caller's concern.
// Platform-independent: builds on ESP32, POSIX, and native test targets.

//
// Proxy buses are published in the global bus registry under an owner domain
// id reserved per backend. Destroying the backend closes every idle proxy of
// that domain without waiting for the session lock: each tries to acquire the
// lock with zero wait, sends a synchronous BusRelease (subject to the
// session's response timeout) when it gets the lock, and is destroyed whether
// or not the release went through (the backend may be destroyed by a task that
// already holds the session lease, and nobody could retry later). A proxy with
// an Access in flight is left in the registry; it keeps the domain id reserved
// until it is closed.
class RemoteBackend : public bus::IHalBackend {
public:
    explicit RemoteBackend(std::shared_ptr<RemoteSessionHandle> session) : _session{std::move(session)}
    {
        auto id = bus::GlobalBusRegistry::instance().allocateDomainId();
        if (id.has_value()) {
            _domain_id = id.value();
        }
    }

    explicit RemoteBackend(RemoteSession& session) : RemoteBackend{makeBorrowedSessionHandle(session)}
    {
    }

    ~RemoteBackend() override
    {
        auto& registry = bus::GlobalBusRegistry::instance();
        if (_bus_ids) {
            _bus_ids->retire();
        }
        if (_domain_id != 0) {
            (void)registry.closeDomainBestEffort(_domain_id);
        }
        registry.releaseDomainId(_domain_id);
    }

    RemoteBackend(const RemoteBackend&)            = delete;
    RemoteBackend& operator=(const RemoteBackend&) = delete;

    void setCapabilities(const Capabilities& caps)
    {
        _caps = caps;
        if (caps.proto_ver == kProtocolVersion && caps.supports_wait_outcome) {
            _negotiated.store(true, std::memory_order_release);
        }
    }
    const Capabilities& capabilities() const
    {
        return _caps;
    }

    uint8_t ownerDomainId(void) const override
    {
        return _domain_id;
    }

    result_t<bus::BusHandleToken> acquireBusPortable(types::bus_kind_t kind, const bus::ResourceKey& id,
                                                     const bus::IBusConfig& cfg) override;
    result_t<bus::BusHandleToken> acquireBusPortableTracked(types::bus_kind_t kind, const bus::ResourceKey& id,
                                                            const bus::IBusConfig& cfg, bool& created) override;
    result_t<bus::ResourceKey> portableRegistryKey(types::bus_kind_t kind, const bus::ResourceKey& id) const override;
    bool portableConfigCompatible(types::bus_kind_t kind, const bus::IBusConfig& current,
                                  const bus::IBusConfig& requested) const override;
    result_t<bus::BusHandleToken> acquireBusLogical(types::bus_kind_t kind, const bus::ResourceKey& id,
                                                    const bus::AllocationRequest& req) override;
    result_t<void> commitBuses(types::bus_kind_t kind, bus::Wait wait) override;

private:
    result_t<void> ensureNegotiated();
    result_t<bus::ResourceKey> sessionResourceKey(types::bus_kind_t kind, const bus::ResourceKey& target) const;
    static bool sameBaseConfig(types::bus_kind_t kind, const bus::IBusConfig& current,
                               const bus::IBusConfig& requested);
    result_t<std::unique_ptr<bus::IBus>> createRemoteBus(types::bus_kind_t kind, data::ConstDataSpan pin_config,
                                                         const bus::IBusConfig& cfg);
    result_t<std::unique_ptr<bus::IBus>> createRemoteBusFromLogical(types::bus_kind_t kind,
                                                                    data::ConstDataSpan pin_config);
    result_t<Capabilities::BusEntry> sendCreateBus(types::bus_kind_t kind, uint8_t bus_id,
                                                   data::ConstDataSpan pin_config);
    void setProxyCapabilities(types::bus_kind_t kind, bus::IBus& proxy, const Capabilities::BusEntry& metadata) const;
    result_t<std::unique_ptr<bus::IBus>> makeProxyBus(types::bus_kind_t kind, uint8_t bus_id,
                                                      const bus::IBusConfig& cfg,
                                                      const std::shared_ptr<RemoteBusLease>& bus_lease);
    result_t<std::unique_ptr<bus::IBus>> makeProxyBusFromPinConfig(types::bus_kind_t kind, uint8_t bus_id,
                                                                   data::ConstDataSpan pin_config,
                                                                   const std::shared_ptr<RemoteBusLease>& bus_lease);
    static result_t<size_t> extractPinConfig(types::bus_kind_t kind, const bus::IBusConfig& cfg, uint8_t* out,
                                             size_t out_size);
    static result_t<size_t> extractPinConfigFromLogical(types::bus_kind_t kind, const void* config, uint8_t* out,
                                                        size_t out_size);
    uint8_t allocateBusId(types::bus_kind_t kind);
    void freeBusId(types::bus_kind_t kind, uint8_t bus_id);

    std::shared_ptr<RemoteSessionHandle> _session;
    // Owner domain id of this connection's proxy buses (0 = none could be reserved).
    uint8_t _domain_id                         = 0;
    std::shared_ptr<RemoteBusIdState> _bus_ids = std::make_shared<RemoteBusIdState>();
    Capabilities _caps;
    // Set (release) only after _caps is fully written under the session
    // lease; read with acquire so early-returning threads observe _caps.
    std::atomic<bool> _negotiated{false};
};

}  // namespace lhal::v2::remote

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_HPP_
