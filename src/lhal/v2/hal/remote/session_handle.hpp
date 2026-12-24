// SPDX-License-Identifier: MIT

#ifndef LHAL_REMOTE_SESSION_HANDLE_HPP_
#define LHAL_REMOTE_SESSION_HANDLE_HPP_

#include "../error.hpp"
#include "../runtime/runtime.hpp"
#include "../types.hpp"

#include <atomic>
#include <cstdlib>
#include <cstdint>

namespace lhal::v2::remote {

class RemoteSession;
uint64_t nextRemoteSessionGeneration(void);

/*!
  @brief Shared lifetime and serialization gate for one remote session.

  A connection binds its session before publishing this handle to a backend.
  Proxies keep the handle alive, not the connection or transport. Closing the
  handle waits for the current lease, then makes every later lease fail with
  `CLOSED`, so a proxy may safely outlive a Hal connection.
 */
class RemoteSessionHandle {
public:
    RemoteSessionHandle() : _generation{nextRemoteSessionGeneration()}
    {
    }
    RemoteSessionHandle(const RemoteSessionHandle&)            = delete;
    RemoteSessionHandle& operator=(const RemoteSessionHandle&) = delete;
    RemoteSessionHandle(RemoteSessionHandle&&)                 = delete;
    RemoteSessionHandle& operator=(RemoteSessionHandle&&)      = delete;

    using abort_fn_t = void (*)(void*);

    // Construction-time operation. Call before sharing the handle.
    void bind(RemoteSession& session, abort_fn_t abort_fn = nullptr)
    {
        _abort_fn = abort_fn;
        _session  = &session;
        _session_atomic.store(&session, std::memory_order_release);
    }

    uint64_t generation(void) const
    {
        return _generation;
    }

    bool valid(void) const
    {
        return _generation != 0;
    }

    /*!
      @brief Exclusive access to the bound session.

      A lease covers a complete logical RPC, including stream attachment and
      response parsing. It is deliberately neither copyable nor movable so its
      lock ownership cannot escape the declaring scope accidentally.
     */
    class Lease {
    public:
        explicit Lease(RemoteSessionHandle& handle, uint32_t timeout_ms = types::TIMEOUT_FOREVER) : _handle{&handle}
        {
            const auto self = runtime::currentTaskId();
            if (self != nullptr && handle._owner_task.load(std::memory_order_acquire) == self) {
                _error = error::error_t::TIMEOUT_ERROR;
                return;
            }
            if (handle._closing.load(std::memory_order_acquire)) {
                _error = error::error_t::CLOSED;
                return;
            }
            const uint32_t started_ms = runtime::millis();
            const auto locked         = handle._mutex.lock(timeout_ms);
            _locked                   = locked.has_value();
            _error                    = locked.has_value() ? error::error_t::OK : locked.error();
            if (_locked) {
                if (handle._closing.load(std::memory_order_acquire) || handle._session == nullptr) {
                    (void)handle._mutex.unlock();
                    _locked = false;
                    _error  = error::error_t::CLOSED;
                    return;
                }
                while (handle._concurrent_leases.load(std::memory_order_acquire) != 0) {
                    if (handle._closing.load(std::memory_order_acquire) || handle._session == nullptr) {
                        (void)handle._mutex.unlock();
                        _locked = false;
                        _error  = error::error_t::CLOSED;
                        return;
                    }
                    if (timeout_ms != types::TIMEOUT_FOREVER &&
                        (timeout_ms == 0 || static_cast<uint32_t>(runtime::millis() - started_ms) >= timeout_ms)) {
                        (void)handle._mutex.unlock();
                        _locked = false;
                        _error  = error::error_t::TIMEOUT_ERROR;
                        return;
                    }
                    runtime::delayMs(1);
                }
                if (handle._closing.load(std::memory_order_acquire) || handle._session == nullptr) {
                    (void)handle._mutex.unlock();
                    _locked = false;
                    _error  = error::error_t::CLOSED;
                    return;
                }
                handle._owner_task.store(self, std::memory_order_release);
                _session = handle._session;
            }
        }

        ~Lease()
        {
            if (_locked) {
                _handle->_owner_task.store(nullptr, std::memory_order_release);
                if (!_handle->_mutex.unlock().has_value()) {
                    std::abort();
                }
            }
        }

        Lease(const Lease&)            = delete;
        Lease& operator=(const Lease&) = delete;
        Lease(Lease&&)                 = delete;
        Lease& operator=(Lease&&)      = delete;

        explicit operator bool() const
        {
            return _locked && _session != nullptr;
        }

        error::error_t error() const
        {
            return _locked ? error::error_t::OK : _error;
        }

        RemoteSession& session() const
        {
            return *_session;
        }

    private:
        RemoteSessionHandle* _handle = nullptr;
        RemoteSession* _session      = nullptr;
        bool _locked                 = false;
        error::error_t _error        = error::error_t::OK;
    };

    /*!
      @brief Shared concurrent access to a bound session that supports multiple
             in-flight requests (coordinated internally by the session's wire
             mutex). Blocks only against close() and exclusive Lease().
     */
    class ConcurrentLease {
    public:
        explicit ConcurrentLease(RemoteSessionHandle& handle, uint32_t timeout_ms = types::TIMEOUT_FOREVER)
            : _handle{&handle}
        {
            const auto self = runtime::currentTaskId();
            if (self != nullptr && handle._owner_task.load(std::memory_order_acquire) == self) {
                _error = error::error_t::TIMEOUT_ERROR;
                return;
            }
            if (handle._closing.load(std::memory_order_acquire)) {
                _error = error::error_t::CLOSED;
                return;
            }
            const auto locked = handle._mutex.lock(timeout_ms);
            if (!locked.has_value()) {
                _error = locked.error();
                return;
            }
            if (handle._closing.load(std::memory_order_acquire) || handle._session == nullptr) {
                _error = error::error_t::CLOSED;
                (void)handle._mutex.unlock();
                return;
            }
            handle._concurrent_leases.fetch_add(1, std::memory_order_acq_rel);
            _session = handle._session;
            _active  = true;
            (void)handle._mutex.unlock();
        }

        ~ConcurrentLease()
        {
            if (_active) {
                _handle->_concurrent_leases.fetch_sub(1, std::memory_order_acq_rel);
            }
        }

        ConcurrentLease(const ConcurrentLease&)            = delete;
        ConcurrentLease& operator=(const ConcurrentLease&) = delete;
        ConcurrentLease(ConcurrentLease&&)                 = delete;
        ConcurrentLease& operator=(ConcurrentLease&&)      = delete;

        explicit operator bool() const
        {
            return _active && _session != nullptr;
        }

        error::error_t error() const
        {
            return _active ? error::error_t::OK : _error;
        }

        RemoteSession& session() const
        {
            return *_session;
        }

    private:
        RemoteSessionHandle* _handle = nullptr;
        RemoteSession* _session      = nullptr;
        bool _active                 = false;
        error::error_t _error        = error::error_t::OK;
    };

    bool isClosing() const
    {
        return _closing.load(std::memory_order_acquire);
    }

    /*!
      @brief Invalidate the session after all current work has completed.

      Idempotent. The connection must call this before destroying objects the
      session borrows (encoder, decoder, wire source, and wire sink).
     */
    [[nodiscard]] result_t<void> close()
    {
        _closing.store(true, std::memory_order_release);
        // Trigger abort outside _mutex so an exclusive Lease waiting for
        // _concurrent_leases to drain cannot block close() from waking
        // concurrent waiters.
        auto* sess    = _session_atomic.load(std::memory_order_acquire);
        auto abort_fn = _abort_fn;
        if (sess != nullptr && abort_fn != nullptr) {
            abort_fn(sess);
        }
        auto locked = _mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        if (_session != nullptr && _abort_fn != nullptr) {
            _abort_fn(_session);
        }
        while (_concurrent_leases.load(std::memory_order_acquire) != 0) {
            runtime::delayMs(1);
        }
        _session = nullptr;
        _session_atomic.store(nullptr, std::memory_order_release);
        _owner_task.store(nullptr, std::memory_order_release);
        return _mutex.unlock();
    }

private:
    runtime::Mutex _mutex;
    std::atomic<void*> _owner_task{nullptr};
    std::atomic<bool> _closing{false};
    std::atomic<uint32_t> _concurrent_leases{0};
    RemoteSession* _session = nullptr;
    std::atomic<RemoteSession*> _session_atomic{nullptr};
    abort_fn_t _abort_fn = nullptr;
    uint64_t _generation = 0;
};

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SESSION_HANDLE_HPP_
