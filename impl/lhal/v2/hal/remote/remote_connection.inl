// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_REMOTE_CONNECTION_INL_
#define LHAL_REMOTE_REMOTE_CONNECTION_INL_

#include "lhal/v2/hal/remote/remote_connection.hpp"
#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/variants/frameworks/remote/backend.hpp"
#include "lhal/v2/variants/frameworks/remote/session.hpp"

namespace lhal::v2::remote {

bus::IHalBackend& RemoteConnectionState::halBackend(void)
{
    return backend();
}

result_t<size_t> RemoteConnectionState::pollSession()
{
    auto handle = sessionHandle();
    if (!handle) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    // Try-lease only: this poll runs on a short periodic cadence, and an
    // unbounded exclusive wait would drain every in-flight concurrent
    // RPC and block new concurrent leases behind the handle mutex on
    // every cycle (a convoy). Concurrent RPCs pump the wire themselves,
    // so skipping a busy cycle loses nothing.
    RemoteSessionHandle::Lease lease{*handle, 0};
    if (!lease) {
        if (lease.error() == error::error_t::TIMEOUT_ERROR) {
            return size_t{0};
        }
        return lhal::v2::make_unexpected(lease.error());
    }
    return lease.session().poll();
}

result_t<void> RemoteConnectionState::keepalive(const PumpConfig& cfg)
{
    if (!cfg.keepalive) {
        return {};
    }
    // A closing or missing session reports CLOSED even when the interval
    // has not expired yet: the early-out below must not hide it.
    auto handle = sessionHandle();
    if (!handle || handle->isClosing()) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    // Interval check first: an unexpired interval returns without taking
    // the exclusive session lease at all.
    const uint32_t now               = runtime::millis();
    const uint32_t last_keepalive_ms = _last_keepalive_ms.load(std::memory_order_acquire);
    if (cfg.keepalive_interval_ms != 0 && last_keepalive_ms != 0 &&
        now - last_keepalive_ms < cfg.keepalive_interval_ms) {
        return {};
    }
    RemoteSessionHandle::Lease lease{*handle};
    if (!lease) {
        return lhal::v2::make_unexpected(lease.error());
    }
    // Re-check under the lease: another task may have pinged while this
    // call waited for it, and the stored timestamp must be the send time.
    const uint32_t send_now               = runtime::millis();
    const uint32_t send_last_keepalive_ms = _last_keepalive_ms.load(std::memory_order_acquire);
    if (cfg.keepalive_interval_ms != 0 && send_last_keepalive_ms != 0 &&
        send_now - send_last_keepalive_ms < cfg.keepalive_interval_ms) {
        return {};
    }
    _last_keepalive_ms.store(send_now, std::memory_order_release);
    LHAL_DIAG("keepalive ping now=%u interval=%u", static_cast<unsigned>(now),
              static_cast<unsigned>(cfg.keepalive_interval_ms));
    return lease.session().ping();
}

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_REMOTE_CONNECTION_INL_
