// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_CONNECTION_WIRING_HPP_
#define LHAL_REMOTE_SERVER_CONNECTION_WIRING_HPP_

#include "server.hpp"
#include "server_adapter.hpp"
#include "server_bus_pool.hpp"
#include "server_handler.hpp"

#include <new>

namespace lhal::v2::remote {

namespace detail {

// Returns a pool or handler to its initial state where it stands. Assigning a
// fresh temporary would put a second copy, several KiB, on the caller's stack,
// and wiring runs on whatever task the application uses (3584 bytes for the
// ESP-IDF main task by default). The constructors only set member values; noexcept
// keeps a throwing one from leaving the object destroyed.
template <class T>
void resetInPlace(T& object) noexcept
{
    object.~T();
    ::new (static_cast<void*>(&object)) T();
}

}  // namespace detail

/*!
  @brief Transport-independent per-connection wiring shared by every server
  backend (UART single-connection, TCP per-slot).

  `server`, `pool`, `handler`, and `adapter` cross-reference each other by
  pointer (pool <-> handler <-> adapter), so wiring them piecemeal at each
  call site risks one transport omitting a hookup the others rely on.

  GPIO exposure is deliberately not a `cfg` field: it is read back from
  `server.gpioGroup()`, so the advertised HelloResp capability and the
  group subscribe/poll actually use always match whatever (if anything)
  the caller passed to `Server::setGPIOGroup()` beforehand — a caller
  cannot advertise GPIO without having registered an allowlist group.
 */
struct ConnectionWiring {
    ServerPhysicalBusPool* phys_pool    = nullptr;
    uint32_t hello_flags                = 0;
    spi::MasterAccessor* static_spi_acc = nullptr;
    uint8_t static_spi_bus_id           = 0;
};

// server/pool/handler/adapter are all caller-owned (static allocation for the
// embedded single-connection case, per-slot placement-new for TCP); this
// function never manages their lifetime.
void wireConnection(Server& server, ServerBusPool& pool, RemoteServerHandler& handler, RemoteServerAdapter& adapter,
                    const ConnectionWiring& cfg);

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_CONNECTION_WIRING_HPP_
