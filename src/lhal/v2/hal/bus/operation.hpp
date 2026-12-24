// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_OPERATION_HPP_
#define LHAL_HAL_V2_BUS_OPERATION_HPP_

#include "../error.hpp"
#include "../types.hpp"
#include "wait.hpp"
#include "transfer_result.hpp"

#include <stddef.h>
#include <stdint.h>
#include <utility>

namespace lhal::v2::bus {

struct IAccessor;

enum class OperationMode : uint8_t {
    Control,
    Tx,
    Rx,
    TxRx,
    Slave,
};

enum class OperationStateFlags : uint16_t {
    None                 = 0,
    BackendStarted       = 1u << 0,
    Closing              = 1u << 1,
    Broken               = 1u << 2,
    ReservationCancelled = 1u << 3,
};

constexpr OperationStateFlags operator|(OperationStateFlags lhs, OperationStateFlags rhs)
{
    return static_cast<OperationStateFlags>(static_cast<uint16_t>(lhs) | static_cast<uint16_t>(rhs));
}

constexpr OperationStateFlags operator&(OperationStateFlags lhs, OperationStateFlags rhs)
{
    return static_cast<OperationStateFlags>(static_cast<uint16_t>(lhs) & static_cast<uint16_t>(rhs));
}

constexpr OperationStateFlags& operator|=(OperationStateFlags& lhs, OperationStateFlags rhs)
{
    lhs = lhs | rhs;
    return lhs;
}

struct OperationRuntime {
    // Start of the current budget. It can stay 0 while the budget is
    // unbounded and on a failed begin, so never subtract it directly: take
    // elapsed and remaining time from remainingWait() / remainingTimeout().
    uint64_t started_us = 0;
    Wait budget{WaitFor::us(0)};
    // A one-shot call can carry its local acquisition deadline up to the
    // first remote queue admission. Keep it separate from wire/peer timing.
    uint64_t queue_started_us = 0;
    Wait queue_wait{WaitForever{}};
    bool stop_on_rx_backpressure = false;
    bool request_enqueued        = false;
    EndState ending              = EndState::Unknown;
    error::error_t ending_error  = error::error_t::OK;
    TransferStage stage          = TransferStage::Unknown;
    uint32_t generation          = 0;
    size_t transfer_progress     = 0;
    EndResult peer_end           = EndResult::notRun();
    OperationStateFlags state    = OperationStateFlags::None;
    OperationMode mode           = OperationMode::Control;
    uint8_t backend_slot         = 0xFF;

    void begin(uint64_t now_us, Wait wait, OperationMode operation_mode)
    {
        started_us        = now_us;
        budget            = wait;
        queue_wait        = WaitForever{};
        request_enqueued  = false;
        ending            = EndState::NotRun;
        ending_error      = error::error_t::OK;
        stage             = TransferStage::Unknown;
        mode              = operation_mode;
        state             = OperationStateFlags::None;
        backend_slot      = 0xFF;
        transfer_progress = 0;
        peer_end          = EndResult::notRun();
        ++generation;
        if (generation == 0) {
            ++generation;
        }
    }

    void beginTransfer()
    {
        transfer_progress = 0;
        ending            = EndState::Unknown;
        ending_error      = error::error_t::OK;
        stage             = TransferStage::Unknown;
    }

    void limitQueueWait(uint64_t started, Wait wait)
    {
        if (request_enqueued) return;
        queue_started_us = started;
        queue_wait       = wait;
    }

    void noteRequestEnqueued()
    {
        request_enqueued = true;
        queue_wait       = WaitForever{};
    }

    void beginClose()
    {
        state |= OperationStateFlags::Closing;
    }
};

constexpr uint32_t remainingTimeout(uint32_t started_ms, uint32_t timeout_ms, uint32_t now_ms)
{
    if (timeout_ms == types::TIMEOUT_FOREVER) {
        return types::TIMEOUT_FOREVER;
    }
    const uint32_t elapsed = now_ms - started_ms;  // unsigned wrap-safe
    return elapsed < timeout_ms ? timeout_ms - elapsed : 0;
}

constexpr Wait remainingWait(Wait budget, uint64_t started_us, uint64_t now_us)
{
    if (!budget.representable() || budget.forever()) return budget;
    const uint64_t elapsed = now_us - started_us;
    return WaitFor::us(elapsed < budget.microseconds() ? budget.microseconds() - elapsed : 0);
}
constexpr Wait remainingWait(const OperationRuntime& runtime, uint64_t now_us)
{
    return remainingWait(runtime.budget, runtime.started_us, now_us);
}
constexpr Wait remainingQueueWait(const OperationRuntime& runtime, uint64_t now_us)
{
    return remainingWait(runtime.queue_wait, runtime.queue_started_us, now_us);
}
constexpr bool queueWaitExpired(const OperationRuntime& runtime, uint64_t now_us)
{
    return !runtime.queue_wait.forever() && runtime.queue_wait.microseconds() != 0 &&
           remainingQueueWait(runtime, now_us).microseconds() == 0;
}
constexpr uint32_t remainingTimeout(const OperationRuntime& runtime, uint64_t now_us)
{
    return detail::waitMilliseconds(remainingWait(runtime, now_us));
}

template <class Config>
class OperationContext {
public:
    Config config;
    OperationRuntime runtime{};

    OperationContext()                                   = delete;
    OperationContext(const OperationContext&)            = delete;
    OperationContext& operator=(const OperationContext&) = delete;
    OperationContext(OperationContext&&)                 = delete;
    OperationContext& operator=(OperationContext&&)      = delete;

private:
    friend struct IAccessor;
    friend class OperationSlot;

    explicit OperationContext(IAccessor& owner, const Config& requested) : config{requested}, _owner{&owner}
    {
    }

    IAccessor* _owner      = nullptr;
    const void* _bus       = nullptr;
    uint32_t _generation   = 0;
    OperationMode _mode    = OperationMode::Control;
    bool _authority_active = false;
};

/*!
  @brief Bounded proof that one accessor context owns an active bus operation.

  A bus stores one slot per independently concurrent channel. Registration and
  validation use only pointer and integer comparisons; no ownership or
  allocation operation occurs on the transfer path.
 */
class OperationSlot {
public:
    template <class Config>
    result_t<void> registerContext(OperationContext<Config>& context, const void* bus, IAccessor* active_owner)
    {
        if (_context != nullptr || context._authority_active || context._owner == nullptr || bus == nullptr ||
            context.runtime.generation == 0 || active_owner != context._owner) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        context._bus              = bus;
        context._generation       = context.runtime.generation;
        context._mode             = context.runtime.mode;
        context._authority_active = true;
        _context                  = &context;
        _owner                    = context._owner;
        _generation               = context._generation;
        return {};
    }

    template <class Config>
    bool valid(const OperationContext<Config>& context, const void* bus, const IAccessor* active_owner) const
    {
        return _context == &context && _owner == context._owner && _owner == active_owner && _generation != 0 &&
               _generation == context._generation && _generation == context.runtime.generation &&
               context._mode == context.runtime.mode && context._authority_active && context._bus == bus;
    }

    template <class Config>
    bool registered(const OperationContext<Config>& context, const void* bus) const
    {
        return _context == &context && _owner == context._owner && context._authority_active && context._bus == bus;
    }

    template <class Config>
    bool restoreRegisteredRuntime(OperationContext<Config>& context, const void* bus,
                                  const IAccessor* active_owner) const
    {
        if (!registered(context, bus) || _owner != active_owner || _generation == 0) {
            return false;
        }
        context.runtime.generation = _generation;
        context.runtime.mode       = context._mode;
        return true;
    }

    template <class Config>
    void invalidate(OperationContext<Config>& context)
    {
        if (_context == &context) {
            _context    = nullptr;
            _owner      = nullptr;
            _generation = 0;
        }
        context._authority_active = false;
        context._bus              = nullptr;
        context._mode             = OperationMode::Control;
    }

    template <class Config>
    static IAccessor& contextOwner(const OperationContext<Config>& context)
    {
        return *context._owner;
    }

    template <class Config>
    static OperationMode registeredMode(const OperationContext<Config>& context)
    {
        return context._mode;
    }

private:
    const void* _context = nullptr;
    IAccessor* _owner    = nullptr;
    uint32_t _generation = 0;
};

struct TransferTotals {
    size_t tx = 0;
    size_t rx = 0;

    void clear()
    {
        tx = 0;
        rx = 0;
    }

    void add(const TransferTotals& other)
    {
        tx += other.tx;
        rx += other.rx;
    }
};

enum class CompletionLevel : uint8_t {
    None,
    Accepted,
    Partial,
    Complete,
    Aborted,
};

/*! @brief Return a stable string name for a CompletionLevel enumerator. */
constexpr const char* toString(CompletionLevel level) noexcept
{
    switch (level) {
        case CompletionLevel::None:
            return "None";
        case CompletionLevel::Accepted:
            return "Accepted";
        case CompletionLevel::Partial:
            return "Partial";
        case CompletionLevel::Complete:
            return "Complete";
        case CompletionLevel::Aborted:
            return "Aborted";
        default:
            return "Unknown";
    }
}

/*! @brief Return a stable string name for a TransferStage enumerator. */
constexpr const char* toString(TransferStage stage) noexcept
{
    switch (stage) {
        case TransferStage::Lock:
            return "Lock";
        case TransferStage::Begin:
            return "Begin";
        case TransferStage::Address:
            return "Address";
        case TransferStage::Data:
            return "Data";
        case TransferStage::Terminate:
            return "Terminate";
        case TransferStage::Recover:
            return "Recover";
        case TransferStage::End:
            return "End";
        case TransferStage::Unknown:
        default:
            return "Unknown";
    }
}

struct TransferStatus {
    TransferTotals totals{};
    uint32_t transfer_id       = 0;
    error::error_t error       = error::error_t::OK;
    CompletionLevel completion = CompletionLevel::None;
    TransferStage stage        = TransferStage::Unknown;
};

}  // namespace lhal::v2::bus

#endif  // LHAL_HAL_V2_BUS_OPERATION_HPP_
