// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_CONNECTION_CORE_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_CONNECTION_CORE_HPP

#include "../../../../../hal/data/tap.hpp"
#include "../../../remote/connection_core.hpp"
#include "wire_dump.hpp"

#include <cstdint>
#include <memory>

#if LHAL_FRAMEWORK_HAS_POSIX

namespace lhal::v2::variants::frameworks::posix::hal::remote {

namespace lhal_v2 = ::lhal::v2;

/*! @brief POSIX wrapper around RemoteConnectionCore adding WireDump/Tap
           decoration and 4096-byte host scratch buffers.
 */
class PosixRemoteConnectionCore final {
public:
    PosixRemoteConnectionCore(lhal::v2::remote::RemoteConnectionState& owner, lhal::v2::data::StreamReader& reader,
                              lhal::v2::data::StreamWriter& writer, const char* transport_name)
        : _dump_rx{_dump, transport_name, '<'},
          _dump_tx{_dump, transport_name, '>'},
          _tap_rx{reader, &_dump_rx},
          _tap_tx{writer, &_dump_tx},
          _core{owner,
                _tap_rx,
                _tap_tx,
                lhal::v2::data::DataSpan{_rx_scratch, sizeof(_rx_scratch)},
                lhal::v2::data::DataSpan{_tx_scratch, sizeof(_tx_scratch)},
                transport_name}
    {
    }

    ~PosixRemoteConnectionCore() = default;

    PosixRemoteConnectionCore(const PosixRemoteConnectionCore&)            = delete;
    PosixRemoteConnectionCore& operator=(const PosixRemoteConnectionCore&) = delete;

    lhal::v2::result_t<void> initialize(const lhal::v2::remote::DeviceConfig& cfg)
    {
        return _core.initialize(cfg);
    }

    void close()
    {
        _core.close();
    }

    lhal::v2::remote::RemoteSession& session()
    {
        return _core.session();
    }

    std::shared_ptr<lhal::v2::remote::RemoteSessionHandle> sessionHandle()
    {
        return _core.sessionHandle();
    }

    lhal::v2::remote::RemoteBackend& backend()
    {
        return _core.backend();
    }

    const lhal::v2::remote::Capabilities& capabilities() const
    {
        return _core.capabilities();
    }

    const lhal::v2::gpio::IGPIO* gpio() const
    {
        return _core.gpio();
    }

    std::unique_ptr<lhal::v2::remote::RemoteGpioOwner> releaseGpioOwnership()
    {
        return _core.releaseGpioOwnership();
    }

    lhal::v2::service::IService* service()
    {
        return _core.service();
    }

    void bindGpioEvents(lhal::v2::gpio::GPIOGroup& group, lhal::v2::types::gpio_slot_t slot)
    {
        _core.bindGpioEvents(group, slot);
    }

private:
    uint8_t _rx_scratch[4096];
    uint8_t _tx_scratch[4096];
    WireDump* _dump = WireDump::fromEnv();
    WireDumpWriter _dump_rx;
    WireDumpWriter _dump_tx;
    lhal::v2::data::TapReader _tap_rx;
    lhal::v2::data::TapWriter _tap_tx;
    lhal::v2::remote::RemoteConnectionCore _core;
};

}  // namespace lhal::v2::variants::frameworks::posix::hal::remote

#endif  // LHAL_FRAMEWORK_HAS_POSIX

#endif
