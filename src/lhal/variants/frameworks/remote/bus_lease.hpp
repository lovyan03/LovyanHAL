// SPDX-License-Identifier: MIT

#ifndef LHAL_VARIANTS_FRAMEWORKS_REMOTE_BUS_LEASE_HPP_
#define LHAL_VARIANTS_FRAMEWORKS_REMOTE_BUS_LEASE_HPP_

#include "../../../hal/v2/bytecode/bytecode.hpp"
#include "../../../hal/v2/bus/bus.hpp"
#include "../../../hal/v2/data/memory.hpp"
#include "../../../hal/v2/remote/remote.hpp"
#include "../../../hal/v2/remote/session_handle.hpp"
#include "bus_lifecycle.hpp"
#include "detail_helpers.hpp"
#include "session.hpp"

#include <atomic>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <utility>

namespace lhal::v2::remote {

class RemoteBusIdState {
public:
    uint8_t reserve(types::bus_kind_t kind)
    {
        Guard guard{_mutex};
        if (!guard.locked) {
            return 0xFF;
        }
        const uint8_t idx = detail::remoteKindIndex(kind);
        if (idx >= 5) {
            return 0xFF;
        }
        for (uint8_t i = 0; i < bytecode::kMaxBusBindings; ++i) {
            if ((_used[idx] & (1u << i)) == 0) {
                _used[idx] |= static_cast<uint8_t>(1u << i);
                return i;
            }
        }
        return 0xFF;
    }

    void release(types::bus_kind_t kind, uint8_t bus_id)
    {
        Guard guard{_mutex};
        if (!guard.locked) {
            return;
        }
        const uint8_t idx = detail::remoteKindIndex(kind);
        if (idx < 5 && bus_id < bytecode::kMaxBusBindings) {
            _used[idx] &= static_cast<uint8_t>(~(1u << bus_id));
        }
    }

    /*!
      @brief Mark the backend that issued these ids as going away.

      From then on a proxy closed through the registry no longer waits for
      the session or for its own operation gate: the backend's destructor may
      run on a task that already holds the session lease, and nobody is left
      to retry a close that fails. See `RemoteBusLease::closeRemote()`.
     */
    void retire(void)
    {
        _retiring.store(true, std::memory_order_release);
    }
    bool retiring(void) const
    {
        return _retiring.load(std::memory_order_acquire);
    }

private:
    struct Guard {
        runtime::Mutex& mutex;
        bool locked;
        explicit Guard(runtime::Mutex& m) : mutex{m}, locked{mutex.lock(types::TIMEOUT_FOREVER).has_value()}
        {
        }
        ~Guard()
        {
            if (locked) {
                if (!mutex.unlock().has_value()) {
                    std::abort();
                }
            }
        }
    };

    runtime::Mutex _mutex;
    uint8_t _used[5] = {};
    std::atomic<bool> _retiring{false};
};

class RemoteBusLease {
public:
    RemoteBusLease(std::shared_ptr<RemoteSessionHandle> handle, std::shared_ptr<RemoteBusIdState> ids,
                   types::bus_kind_t kind, uint8_t bus_id)
        : _handle{std::move(handle)}, _ids{std::move(ids)}, _kind{kind}, _bus_id{bus_id}
    {
    }

    ~RemoteBusLease()
    {
        // Destruction can happen from a RemoteSession callback.  Never wait
        // for either the operation gate or that same non-recursive session
        // mutex in this path; an unsuccessful best-effort release quarantines
        // both the identity tombstone and numeric id instead of risking ABA
        // reuse.
        BusLifecycle::Close closing{*_lifecycle, 0};
        if (!closing) {
            if (_lifecycle->state() != BusLifecycle::State::Closed) {
                _lifecycle->quarantineWithoutLock();
            }
            return;
        }
        if (!_armed) {
            auto committed = closing.commit();
            if (committed.has_value()) {
                releaseId();
            } else {
                _lifecycle->quarantineWithoutLock();
            }
            return;
        }
        bool released = false;
        if (_handle) {
            RemoteSessionHandle::Lease lease{*_handle, 0};
            if (lease) {
                auto result = sendRelease(lease.session());
                if (result.has_value()) {
                    released = true;
                }
            }
        }
        if (released) {
            auto committed = closing.commit();
            if (committed.has_value()) {
                releaseId();
            } else {
                _lifecycle->quarantineWithoutLock();
            }
        } else {
            (void)closing.quarantine();
        }
    }

    RemoteBusLease(const RemoteBusLease&)            = delete;
    RemoteBusLease& operator=(const RemoteBusLease&) = delete;

    void arm()
    {
        _armed = true;
    }

    void disarm()
    {
        _armed = false;
        releaseId();
    }

    /*!
      @brief Release the peer's bus for a registry close of the proxy.

      Runs from the proxy's `closeBackend()`, so `GlobalBusRegistry::close`
      and `closeDomain` share it. Waits for in-flight remote operations and
      for the session, sends BusRelease, and reports what is known about the
      peer afterwards:

      - Released (the peer answered success): the lifecycle is closed and the
        wire id returns to the pool. Success.
      - The session is gone (no session handle, or the lease reports that the
        session was closed): there is no peer bus left to release. The proxy
        is closed locally and the wire id stays reserved, so the registry
        slot is freed instead of holding a dead proxy forever. Success. Only
        the lease can tell this: a `CLOSED` that comes back from sending the
        request or from the peer's answer says nothing about the session
        handle and is treated like any other failure below.
      - Nothing was sent (the session could not be leased, the script could
        not be encoded, or the request never reached the transmit queue): the
        peer is unchanged. The lifecycle is reopened and the proxy stays
        usable; no mutation. A request the session refused to queue is
        reported as an unconfirmed peer (below); the first two are local.
      - The request was queued and then anything failed (transport error,
        response timeout, or an error answer from the peer): the peer may
        have released the bus or may have dropped its binding while failing,
        so the proxy must not be handed out again. Reported as partial so the
        registry quarantines it; the lifecycle is reopened only so that a
        retried close can send the release again (a release of an id that is
        no longer bound succeeds on the peer).

      An outcome that failed because the peer was asked and did not confirm
      (not queued, transport error, timeout, error answer) carries
      `peer_unconfirmed`. A failure of the local gate or of the session lease
      does not: closing the session would not help it.

      When the issuing backend is going away (`RemoteBusIdState::retire()`),
      nothing waits: the session and the operation gate are tried once, as in
      the destructor. The proxy is then closed locally whatever the release
      did, because nobody could retry it; unless the peer confirmed the
      release, the lifecycle is quarantined and the wire id stays reserved.
     */
    bus::CloseOutcome closeRemote()
    {
        const bool retiring    = _ids && _ids->retiring();
        const uint32_t wait_ms = retiring ? 0u : types::TIMEOUT_FOREVER;
        BusLifecycle::Close closing{*_lifecycle, wait_ms};
        if (!closing) {
            return bus::CloseOutcome::noMutation(closing.error());
        }
        PeerRelease peer        = PeerRelease::Released;
        error::error_t failure  = error::error_t::OK;
        const bool needs_remote = _armed;
        if (needs_remote) {
            peer = releasePeer(wait_ms, failure);
        }
        if (peer == PeerRelease::NotSent || peer == PeerRelease::NotQueued || peer == PeerRelease::Unknown) {
            if (retiring) {
                // The proxy goes away with its backend. Keep the identity and
                // the wire id out of circulation: the peer may still hold the bus.
                auto quarantined = closing.quarantine();
                (void)quarantined;
                return bus::CloseOutcome::success();
            }
            auto rolled_back = closing.rollback();
            if (!rolled_back.has_value()) {
                _lifecycle->quarantineWithoutLock();
                return bus::CloseOutcome::partialOrUnknown(rolled_back.error());
            }
            if (peer == PeerRelease::NotSent) {
                return bus::CloseOutcome::noMutation(failure);
            }
            if (peer == PeerRelease::NotQueued) {
                if (failure == error::error_t::CLOSED || failure == error::error_t::IO_ERROR ||
                    failure == error::error_t::NOT_CONNECTED) {
                    return bus::CloseOutcome::peerUnconfirmed(bus::CloseOutcome::noMutation(failure));
                }
                return bus::CloseOutcome::noMutation(failure);
            }
            return bus::CloseOutcome::peerUnconfirmed(bus::CloseOutcome::partialOrUnknown(failure));
        }
        auto committed = closing.commit();
        if (!committed.has_value()) {
            // The lock did not release; the lifecycle quarantined itself.
            return bus::CloseOutcome::partialOrUnknown(committed.error());
        }
        if (peer == PeerRelease::SessionClosed) {
            _armed = false;
        } else {
            disarm();
        }
        return bus::CloseOutcome::success();
    }

    std::shared_ptr<BusLifecycle> lifecycle() const
    {
        return _lifecycle;
    }

    using Operation = BusLifecycle::Operation;
    using Close     = BusLifecycle::Close;

private:
    // What is known about the peer's bus after a release attempt.
    enum class PeerRelease : uint8_t {
        Released,       // the peer answered success
        SessionClosed,  // the session is gone; no peer bus is left
        NotSent,        // the session was not asked (no lease, or no script); the peer is unchanged
        NotQueued,      // the session refused the request before queueing it; the peer is unchanged
        Unknown,        // queued, then failed; the peer's state is not known
    };

    PeerRelease releasePeer(uint32_t wait_ms, error::error_t& failure)
    {
        if (!_handle) {
            failure = error::error_t::CLOSED;
            return PeerRelease::SessionClosed;
        }
        RemoteSessionHandle::Lease lease{*_handle, wait_ms};
        if (!lease) {
            failure = lease.error();
            // Lease::error() is CLOSED only when the session itself is gone.
            return failure == error::error_t::CLOSED ? PeerRelease::SessionClosed : PeerRelease::NotSent;
        }
        RemoteSession& session = lease.session();
        uint8_t script_buf[kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder enc{script};
        auto encoded = enc.busRelease(_kind, _bus_id);
        if (encoded.has_value()) {
            encoded = enc.end();
        }
        if (!encoded.has_value()) {
            failure = encoded.error();
            return PeerRelease::NotSent;
        }
        auto requested = session.request({script_buf, script.written()});
        if (!requested.has_value()) {
            failure = requested.error();
            return session.lastRequestEnqueued() ? PeerRelease::Unknown : PeerRelease::NotQueued;
        }
        auto answered = session.checkResponse();
        if (!answered.has_value()) {
            failure = answered.error();
            return PeerRelease::Unknown;
        }
        return PeerRelease::Released;
    }

    result_t<void> sendRelease(RemoteSession& session)
    {
        uint8_t script_buf[kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder enc{script};
        auto r = enc.busRelease(_kind, _bus_id);
        if (r.has_value()) {
            r = enc.end();
        }
        if (!r.has_value()) {
            return m5::stl::make_unexpected(r.error());
        }
        auto req = session.request({script_buf, script.written()});
        if (!req.has_value()) {
            return m5::stl::make_unexpected(req.error());
        }
        return session.checkResponse();
    }

    void releaseId()
    {
        if (_ids) {
            _ids->release(_kind, _bus_id);
            _ids.reset();
        }
    }

    std::shared_ptr<RemoteSessionHandle> _handle;
    std::shared_ptr<RemoteBusIdState> _ids;
    types::bus_kind_t _kind                  = types::bus_kind_t::Unknown;
    uint8_t _bus_id                          = 0xFF;
    bool _armed                              = false;
    std::shared_ptr<BusLifecycle> _lifecycle = std::make_shared<BusLifecycle>();
};

}  // namespace lhal::v2::remote

#endif  // LHAL_VARIANTS_FRAMEWORKS_REMOTE_BUS_LEASE_HPP_
