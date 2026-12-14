// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_STREAM_CONNECTION_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_STREAM_CONNECTION_HPP_

#include "connection_core.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>

namespace lhal::v2::remote {

/*! @brief OS-neutral RemoteConnectionState backed by caller-provided streams.

  The caller owns `reader` and `writer` and keeps them valid until `Hal::end()`
  returns success (or the owning `Hal` finishes destruction).
 */
class StreamRemoteConnection final : public RemoteConnectionState {
public:
    static constexpr size_t kDefaultScratchSize = 4096;

    static result_t<StreamRemoteConnection*> create(data::StreamReader& reader, data::StreamWriter& writer,
                                                    const DeviceConfig& cfg, const char* transport_name = "stream")
    {
        std::unique_ptr<StreamRemoteConnection> connection{new (std::nothrow)
                                                               StreamRemoteConnection{reader, writer, transport_name}};
        if (!connection) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto result = connection->initialize(cfg);
        if (!result.has_value()) {
            return lhal::v2::make_unexpected(result.error());
        }
        return connection.release();
    }

    ~StreamRemoteConnection() override
    {
        _core.close();
    }

    StreamRemoteConnection(const StreamRemoteConnection&)            = delete;
    StreamRemoteConnection& operator=(const StreamRemoteConnection&) = delete;

    RemoteSession& session() override
    {
        return _core.session();
    }

    std::shared_ptr<RemoteSessionHandle> sessionHandle() override
    {
        return _core.sessionHandle();
    }

    RemoteBackend& backend() override
    {
        return _core.backend();
    }

    const Capabilities& capabilities() const override
    {
        return _core.capabilities();
    }

    const gpio::IGPIO* gpio() const override
    {
        return _core.gpio();
    }

    std::unique_ptr<RemoteGpioOwner> releaseGpioOwnership() override
    {
        return _core.releaseGpioOwnership();
    }

    service::IService* service() override
    {
        return _core.service();
    }

    void bindGpioEvents(gpio::GPIOGroup& group, types::gpio_slot_t slot) override
    {
        _core.bindGpioEvents(group, slot);
    }

private:
    StreamRemoteConnection(data::StreamReader& reader, data::StreamWriter& writer, const char* transport_name)
        : _core{*this,
                reader,
                writer,
                data::DataSpan{_rx_scratch, sizeof(_rx_scratch)},
                data::DataSpan{_tx_scratch, sizeof(_tx_scratch)},
                transport_name}
    {
    }

    result_t<void> initialize(const DeviceConfig& cfg)
    {
        return _core.initialize(cfg);
    }

    uint8_t _rx_scratch[kDefaultScratchSize];
    uint8_t _tx_scratch[kDefaultScratchSize];
    RemoteConnectionCore _core;
};

}  // namespace lhal::v2::remote

#endif
