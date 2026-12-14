// SPDX-License-Identifier: MIT

#include "../../LovyanHAL_v2_remote.hpp"

#include <cstring>
#include <limits>
#include "../../../impl/lhal/v2/hal/data/ring.inl"
#include "../../../impl/lhal/v2/hal/data/mux.inl"
#include "../../../impl/lhal/v2/hal/remote/bytecode_remote.inl"
#include "../../../impl/lhal/v2/hal/remote/server.inl"
#include "../../../impl/lhal/v2/hal/remote/server_bus_pool.inl"
#include "../../../impl/lhal/v2/hal/remote/server_adapter.inl"
#include "../../../impl/lhal/v2/hal/remote/server_handler.inl"
#include "../../../impl/lhal/v2/hal/remote/server_connection_wiring.inl"
#include "../../../impl/lhal/v2/hal/remote/remote_connection.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/session.inl"
#include "../../lhal/v2/variants/frameworks/remote/stream_connection.hpp"
#include "../../../impl/lhal/v2/variants/frameworks/remote/backend.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/remote_transfer.inl"
#if LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART
#include "../../lhal/v2/variants/frameworks/posix/hal/remote/uart_connection.hpp"
#endif
#if LHAL_FRAMEWORK_HAS_BSD_SOCKET
#include "../../../impl/lhal/v2/variants/frameworks/bsd/hal/tcp/bsd_tcp.inl"
#include "../../lhal/v2/variants/frameworks/bsd/hal/remote/tcp_connection.hpp"
#if LHAL_FRAMEWORK_HAS_POSIX
#include "../../lhal/v2/variants/frameworks/posix/hal/remote/tcp_connection.hpp"
#endif
#include "../../../impl/lhal/v2/variants/frameworks/bsd/hal/remote/tcp_server.inl"
#endif
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/i2c/i2c.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/i2s/i2s.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/pdm/pdm.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/spi/spi.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/uart/uart.inl"
#include "../../../impl/lhal/v2/variants/frameworks/remote/hal/gpio/gpio.inl"

namespace lhal {
namespace v2 {
namespace remote {
uint64_t nextRemoteSessionGeneration(void)
{
    static runtime::Mutex mutex;
    static uint64_t next = 0;
    if (!mutex.lock(types::TIMEOUT_FOREVER)) {
        return 0;
    }
    const uint64_t result = next == std::numeric_limits<uint64_t>::max() ? 0 : ++next;
    (void)mutex.unlock();
    return result;
}
}  // namespace remote

namespace {
bool isLocalEndpoint(const char* endpoint)
{
    return endpoint == nullptr || endpoint[0] == '\0' || ::strcmp(endpoint, "local") == 0;
}
}  // namespace

// ---- Remote connect / session / capabilities / pump ----
namespace remote {
namespace {

RemoteConnectionState* asRemoteConnection(Hal& hal)
{
    auto* binding = hal.externalBinding();
    if (binding == nullptr || binding->bindingTypeTag() != kRemoteBindingTag) {
        return nullptr;
    }
    return static_cast<RemoteConnectionState*>(binding);
}

const RemoteConnectionState* asRemoteConnection(const Hal& hal)
{
    const auto* binding = hal.externalBinding();
    if (binding == nullptr || binding->bindingTypeTag() != kRemoteBindingTag) {
        return nullptr;
    }
    return static_cast<const RemoteConnectionState*>(binding);
}

result_t<std::unique_ptr<bus::IHalBinding>> createUartBinding(const char* port, const DeviceConfig& cfg)
{
#if LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART
    namespace posix_remote = ::lhal::v2::variants::frameworks::posix::hal::remote;
    auto conn              = posix_remote::PosixUartConnection::create(port, cfg);
    if (!conn.has_value()) {
        return lhal::v2::make_unexpected(conn.error());
    }
    return std::unique_ptr<bus::IHalBinding>{conn.value()};
#else
    (void)port;
    (void)cfg;
    return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
#endif
}

result_t<std::unique_ptr<bus::IHalBinding>> createTcpBinding(const char* endpoint, const DeviceConfig& cfg)
{
#if LHAL_FRAMEWORK_HAS_BSD_SOCKET && LHAL_DETAIL_BSD_TCP_AVAILABLE
#if LHAL_FRAMEWORK_HAS_POSIX
    namespace posix_remote = ::lhal::v2::variants::frameworks::posix::hal::remote;
    auto conn              = posix_remote::PosixTcpConnection::create(endpoint, cfg);
#else
    auto conn = BsdTcpConnection::create(endpoint, cfg);
#endif
    if (!conn.has_value()) {
        return lhal::v2::make_unexpected(conn.error());
    }
    return std::unique_ptr<bus::IHalBinding>{std::move(conn.value())};
#else
    (void)endpoint;
    (void)cfg;
    return lhal::v2::make_unexpected(error::error_t::NOT_IMPLEMENTED);
#endif
}

}  // namespace

bool hasRemoteConnection(const Hal& hal)
{
    return asRemoteConnection(hal) != nullptr;
}

RemoteSession* session(Hal& hal)
{
    auto* conn = asRemoteConnection(hal);
    return conn != nullptr ? &conn->session() : nullptr;
}

const Capabilities* capabilities(const Hal& hal)
{
    const auto* conn = asRemoteConnection(hal);
    return conn != nullptr ? &conn->capabilities() : nullptr;
}

result_t<bool> pump(Hal& hal, const PumpConfig& cfg)
{
    auto* conn = asRemoteConnection(hal);
    if (conn == nullptr || hal.backend() == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    auto keepalive = conn->keepalive(cfg);
    if (!keepalive.has_value()) {
        return lhal::v2::make_unexpected(keepalive.error());
    }
    return hal.Services.runOnce();
}

result_t<void> connect(Hal& hal, const char* endpoint, const DeviceConfig& cfg)
{
    if (isLocalEndpoint(endpoint)) {
        // Naming a device explicitly is a one-time decision: reject if already bound.
        return hal.beginLocalOnce();
    }
    if (::strncmp(endpoint, "uart:", 5) == 0) {
        return hal.bindExternal([&]() { return createUartBinding(endpoint + 5, cfg); });
    }
    if (::strncmp(endpoint, "tcp:", 4) == 0) {
        return hal.bindExternal([&]() { return createTcpBinding(endpoint + 4, cfg); });
    }
    return hal.bindExternal([]() -> result_t<std::unique_ptr<bus::IHalBinding>> {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    });
}

result_t<void> connect(Hal& hal, data::StreamReader& reader, data::StreamWriter& writer, const DeviceConfig& cfg)
{
    return hal.bindExternal([&]() -> result_t<std::unique_ptr<bus::IHalBinding>> {
        auto conn = StreamRemoteConnection::create(reader, writer, cfg);
        if (!conn.has_value()) {
            return lhal::v2::make_unexpected(conn.error());
        }
        return std::unique_ptr<bus::IHalBinding>{conn.value()};
    });
}

}  // namespace remote
}  // namespace v2
}  // namespace lhal

// Per-TU strong provider anchor to prevent silent cross-provider partial extraction.
extern "C" const uint32_t lhal_if_v2_remote_anchor = 0x4C48414Cu;  // "LHAL"
