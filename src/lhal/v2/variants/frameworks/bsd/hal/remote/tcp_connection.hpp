// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_BSD_HAL_REMOTE_TCP_CONNECTION_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_BSD_HAL_REMOTE_TCP_CONNECTION_HPP

#include "../tcp/bsd_tcp.hpp"

#if LHAL_DETAIL_BSD_TCP_AVAILABLE

#include "../../../remote/connection_core.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>

namespace lhal::v2::remote {

/*!
  @brief Default RemoteConnectionCore wrapper with 4096-byte scratch buffers
         for BSD-socket transports outside POSIX (e.g. ESP-IDF / lwIP).
 */
class BsdTcpConnectionCore final {
public:
    BsdTcpConnectionCore(RemoteConnectionState& owner, data::StreamReader& reader, data::StreamWriter& writer,
                         const char* transport_name)
        : _core{owner,
                reader,
                writer,
                data::DataSpan{_rx_scratch, sizeof(_rx_scratch)},
                data::DataSpan{_tx_scratch, sizeof(_tx_scratch)},
                transport_name}
    {
    }

    ~BsdTcpConnectionCore() = default;

    BsdTcpConnectionCore(const BsdTcpConnectionCore&)            = delete;
    BsdTcpConnectionCore& operator=(const BsdTcpConnectionCore&) = delete;

    result_t<void> initialize(const DeviceConfig& cfg)
    {
        return _core.initialize(cfg);
    }

    void close()
    {
        _core.close();
    }

    RemoteSession& session()
    {
        return _core.session();
    }

    std::shared_ptr<RemoteSessionHandle> sessionHandle()
    {
        return _core.sessionHandle();
    }

    RemoteBackend& backend()
    {
        return _core.backend();
    }

    const Capabilities& capabilities() const
    {
        return _core.capabilities();
    }

    const gpio::IGPIO* gpio() const
    {
        return _core.gpio();
    }

    std::unique_ptr<RemoteGpioOwner> releaseGpioOwnership()
    {
        return _core.releaseGpioOwnership();
    }

    service::IService* service()
    {
        return _core.service();
    }

    void bindGpioEvents(gpio::GPIOGroup& group, types::gpio_slot_t slot)
    {
        _core.bindGpioEvents(group, slot);
    }

private:
    uint8_t _rx_scratch[4096]{};
    uint8_t _tx_scratch[4096]{};
    RemoteConnectionCore _core;
};

/*!
  @brief Shared BSD-socket RemoteConnectionState parameterized on CoreT so
         POSIX keeps PosixRemoteConnectionCore (WireDump/Tap) while ESP-IDF/lwIP
         uses BsdTcpConnectionCore without duplicating endpoint/handshake logic.

  On ESP-IDF / arduino-esp32, the caller must have initialized the platform
  network stack (e.g. esp_netif / lwIP tcpip task) before calling create().
 */
template <typename CoreT>
class BsdTcpConnectionT : public RemoteConnectionState {
public:
    static result_t<std::unique_ptr<BsdTcpConnectionT>> create(const char* endpoint, const DeviceConfig& cfg)
    {
        if (endpoint == nullptr || endpoint[0] == '\0') {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        char host[256];
        uint16_t port = 0;
        auto parsed   = parseEndpoint(endpoint, host, sizeof(host), port);
        if (!parsed.has_value()) {
            return lhal::v2::make_unexpected(parsed.error());
        }

        std::unique_ptr<BsdTcpConnectionT> connection{new (std::nothrow) BsdTcpConnectionT()};
        if (connection == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto result = connection->connectAndHandshake(host, port, cfg);
        if (!result.has_value()) {
            return lhal::v2::make_unexpected(result.error());
        }
        return connection;
    }

    ~BsdTcpConnectionT() override
    {
        LHAL_DIAG("tcp connection teardown");
        _core.close();
    }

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

    static result_t<void> parseEndpoint(const char* endpoint, char* host, size_t host_size, uint16_t& port)
    {
        if (endpoint == nullptr || host == nullptr || host_size == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }

        const char* host_start = endpoint;
        const char* host_end   = nullptr;
        const char* port_start = nullptr;

        if (endpoint[0] == '[') {
            host_start         = endpoint + 1;
            const char* rbrack = nullptr;
            for (const char* p = host_start; *p != '\0'; ++p) {
                if (*p == ']') {
                    rbrack = p;
                    break;
                }
            }
            if (rbrack == nullptr || rbrack == host_start || rbrack[1] != ':') {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            host_end   = rbrack;
            port_start = rbrack + 2;
        } else {
            const char* colon = nullptr;
            for (const char* p = endpoint; *p != '\0'; ++p) {
                if (*p == ':') {
                    if (colon != nullptr) {
                        // Unbracketed IPv6 literal (e.g. ::1:80) is rejected as ambiguous;
                        // callers must use bracketed form ([::1]:80).
                        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
                    }
                    colon = p;
                }
            }
            if (colon == nullptr || colon == endpoint) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            host_end   = colon;
            port_start = colon + 1;
        }

        const size_t host_length = static_cast<size_t>(host_end - host_start);
        if (host_length == 0 || host_length >= host_size) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        ::memcpy(host, host_start, host_length);
        host[host_length] = '\0';

        if (*port_start == '\0') {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        unsigned long parsed_port = 0;
        for (const char* digit = port_start; *digit != '\0'; ++digit) {
            if (*digit < '0' || *digit > '9') {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            parsed_port = parsed_port * 10 + static_cast<unsigned long>(*digit - '0');
            if (parsed_port > 65535) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
        }
        if (parsed_port == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        port = static_cast<uint16_t>(parsed_port);
        return {};
    }

private:
    BsdTcpConnectionT() : _core{*this, _stream, _stream, "tcp"}
    {
    }

    result_t<void> connectAndHandshake(const char* host, uint16_t port, const DeviceConfig& cfg)
    {
        auto error = _stream.connect(host, port);
        // The session pump paces itself and sleeps only when neither side
        // moved; any first-byte wait here is dead time on every empty poll
        // (the 100 ms default measured ~100 ms per request).
        _stream.read_timeout_ms = 0;
        if (error != error::error_t::OK) {
            return lhal::v2::make_unexpected(error);
        }
        LHAL_DIAG("tcp connect ok host=%s port=%u", host, static_cast<unsigned>(port));
        return _core.initialize(cfg);
    }

    // Declare _stream before _core so _core is destroyed before the stream it borrows.
    ::lhal::v2::detail::BsdTcpStream _stream;
    CoreT _core;
};

using BsdTcpConnection = BsdTcpConnectionT<BsdTcpConnectionCore>;

}  // namespace lhal::v2::remote

#endif  // LHAL_DETAIL_BSD_TCP_AVAILABLE

#endif
