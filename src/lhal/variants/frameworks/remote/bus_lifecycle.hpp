// SPDX-License-Identifier: MIT

#ifndef LHAL_VARIANTS_FRAMEWORKS_REMOTE_BUS_LIFECYCLE_HPP_
#define LHAL_VARIANTS_FRAMEWORKS_REMOTE_BUS_LIFECYCLE_HPP_

#include "../../../hal/v2/bus/bus.hpp"
#include "../../../hal/v2/error.hpp"
#include "../../../hal/v2/runtime/runtime.hpp"
#include "../../../hal/v2/types.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::remote {

/*!
  @brief Shared operation/close gate for a remote proxy bus whose external
         identity may outlive its concrete proxy.

  Operations hold an `Operation` for their complete use of the external
  resource.  Operations are shared: several may be active at once (full-duplex
  channel pairs rely on this).  A close first changes Open -> Releasing,
  excluding later operations, then waits for the active count to drain.  A failed
  close rolls back to Open; a successful close leaves a permanent Closed
  tombstone.
 */
class BusLifecycle {
public:
    enum class State : uint8_t { Open, Releasing, Quarantined, Closed };

    struct OwnerSlot {
        void* task     = nullptr;
        uint32_t count = 0;
    };

    // A shared operation gate: any number of Operations may be active at
    // once (e.g. UART TX and RX on different tasks), each holding only a
    // counted reference. Close is the exclusive side: it flips Open ->
    // Releasing (rejecting new Operations) and waits for the active
    // count to drain before it may commit.
    class Operation {
    public:
        explicit Operation(BusLifecycle& lifecycle, uint32_t timeout_ms = types::TIMEOUT_FOREVER)
            : _lifecycle{&lifecycle}
        {
            const auto locked = lifecycle._mutex.lock(timeout_ms);
            if (!locked.has_value()) {
                _error = locked.error();
                return;
            }
            if (lifecycle._state.load(std::memory_order_acquire) != State::Open) {
                _error        = error::error_t::CLOSED;
                auto unlocked = lifecycle._mutex.unlock();
                if (!unlocked.has_value()) {
                    lifecycle.quarantineWithoutLock();
                    _error = unlocked.error();
                }
                return;
            }
            const auto self = runtime::currentTaskId();
            for (auto& owner : lifecycle._owners) {
                if (owner.count != 0 && owner.task == self) {
                    ++owner.count;
                    _owner = &owner;
                    break;
                }
            }
            if (_owner == nullptr) {
                for (auto& owner : lifecycle._owners) {
                    if (owner.count == 0) {
                        owner.task  = self;
                        owner.count = 1;
                        _owner      = &owner;
                        break;
                    }
                }
            }
            if (_owner == nullptr) {
                _error        = error::error_t::OUT_OF_RESOURCE;
                auto unlocked = lifecycle._mutex.unlock();
                if (!unlocked.has_value()) {
                    lifecycle.quarantineWithoutLock();
                    _error = unlocked.error();
                }
                return;
            }
            ++lifecycle._shared_ops;
            _locked       = true;
            auto unlocked = lifecycle._mutex.unlock();
            if (!unlocked.has_value()) {
                lifecycle.quarantineWithoutLock();
                _error  = unlocked.error();
                _locked = false;
                _owner  = nullptr;
            }
        }
        ~Operation()
        {
            if (_locked) {
                bool drained = false;
                {
                    runtime::MutexGuard lk(_lifecycle->_mutex);
                    if (_owner != nullptr && _owner->count != 0) {
                        --_owner->count;
                    }
                    if (_lifecycle->_shared_ops != 0) {
                        --_lifecycle->_shared_ops;
                    }
                    drained = _lifecycle->_shared_ops == 0;
                }
                if (drained) {
                    _lifecycle->_drained.notify();
                }
            }
        }
        Operation(const Operation&)            = delete;
        Operation& operator=(const Operation&) = delete;

        explicit operator bool() const
        {
            return _locked;
        }
        error::error_t error() const
        {
            return _error;
        }

    private:
        BusLifecycle* _lifecycle = nullptr;
        // Pointer into the lifecycle's fixed owner table; only the task
        // that incremented the slot reads/writes it, under _mutex.
        OwnerSlot* _owner     = nullptr;
        bool _locked          = false;
        error::error_t _error = error::error_t::OK;
    };

    class Close {
    public:
        explicit Close(BusLifecycle& lifecycle, uint32_t timeout_ms = types::TIMEOUT_FOREVER) : _lifecycle{&lifecycle}
        {
            const auto start_ms = runtime::millis();
            auto remaining      = [&] { return bus::remainingTimeout(start_ms, timeout_ms, runtime::millis()); };
            const auto locked   = lifecycle._mutex.lock(timeout_ms);
            if (!locked.has_value()) {
                _error = locked.error();
                return;
            }

            const auto self = runtime::currentTaskId();
            // A task cannot drain its own operation. A zero-budget close
            // cannot drain another task either. Keep admission open in both cases.
            if (lifecycle._shared_ops != 0) {
                bool cannot_drain = timeout_ms == 0;
                for (const auto& owner : lifecycle._owners) {
                    cannot_drain |= owner.count != 0 && owner.task == self;
                }
                if (cannot_drain) {
                    _error = error::error_t::BUSY;
                    (void)unlock();
                    return;
                }
            }

            State expected = State::Open;
            if (!lifecycle._state.compare_exchange_strong(expected, State::Releasing, std::memory_order_acq_rel)) {
                _error = error::error_t::BUSY;
                (void)unlock();
                return;
            }
            while (lifecycle._shared_ops != 0) {
                if (!unlock().has_value()) return;
                const auto waited = lifecycle._drained.wait(remaining());
                if (!waited.has_value()) {
                    _error = waited.error();
                    restoreAdmission();
                    return;
                }
                const auto relocked = lifecycle._mutex.lock(remaining());
                if (!relocked.has_value()) {
                    _error = relocked.error();
                    restoreAdmission();
                    return;
                }
                if (lifecycle.state() != State::Releasing) {
                    _error = error::error_t::INVALID_STATE;
                    (void)unlock();
                    return;
                }
            }
            _locked = true;
        }
        ~Close()
        {
            if (_locked) (void)rollback();
        }
        Close(const Close&)            = delete;
        Close& operator=(const Close&) = delete;

        explicit operator bool() const
        {
            return _locked;
        }
        error::error_t error() const
        {
            return _locked ? error::error_t::OK
                           : (_error == error::error_t::TIMEOUT_ERROR ? error::error_t::BUSY : _error);
        }
        result_t<void> rollback()
        {
            return finish(State::Open);
        }
        result_t<void> commit()
        {
            return finish(State::Closed);
        }
        result_t<void> quarantine()
        {
            return finish(State::Quarantined);
        }

    private:
        // Only this close can roll Releasing back to Open. No second mutex
        // acquisition is needed after its wait budget has expired.
        void restoreAdmission()
        {
            State expected = State::Releasing;
            (void)_lifecycle->_state.compare_exchange_strong(expected, State::Open, std::memory_order_acq_rel);
        }
        result_t<void> unlock()
        {
            auto result = _lifecycle->_mutex.unlock();
            if (!result.has_value()) {
                _lifecycle->quarantineWithoutLock();
                _error = result.error();
            }
            return result;
        }
        result_t<void> finish(State state)
        {
            if (!_locked) return {};
            _locked            = false;
            State expected     = State::Releasing;
            const bool changed = _lifecycle->_state.compare_exchange_strong(expected, state, std::memory_order_acq_rel);
            auto released      = unlock();
            if (!released.has_value()) return released;
            if (!changed && expected != state) return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
            return {};
        }
        BusLifecycle* _lifecycle = nullptr;
        bool _locked             = false;
        error::error_t _error    = error::error_t::OK;
    };

    State state() const
    {
        return _state.load(std::memory_order_acquire);
    }

    // Destruction-time escape when the current callback already owns the
    // non-recursive operation gate. No id may be reused after this path.
    void quarantineWithoutLock()
    {
        _state.store(State::Quarantined, std::memory_order_release);
    }

private:
    mutable runtime::Mutex _mutex;
    runtime::Event _drained;
    OwnerSlot _owners[8]{};
    uint32_t _shared_ops = 0;
    std::atomic<State> _state{State::Open};
};

}  // namespace lhal::v2::remote

#endif
