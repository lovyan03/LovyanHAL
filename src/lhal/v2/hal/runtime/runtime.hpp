// SPDX-License-Identifier: MIT
#ifndef LHAL_RUNTIME_HPP_
#define LHAL_RUNTIME_HPP_

#include "../../../lhal_config.hpp"  // LHAL_INLINE_V2

// Lock in the inline-ness of `lhal::v2` (see the HAL entry header): this
// header is the first to open the namespace when a kind header is
// included standalone.
namespace lhal {
namespace v2 {
}  // namespace v2
}  // namespace lhal

/*!
  @namespace lhal::v2::runtime
  @brief Environment facilities (time + mutex + task + event) injected
         from the selected variant. Authoritative contract:
         spec/design/runtime.md.

  The runtime kind has no abstract base. Unlike the bus kinds (whose
  winners bind through type aliases), runtime keeps the `using
  namespace` injection because its contract is free functions and one
  concrete class instead of Bus / Accessor:

      uint32_t millis(void);        // wall-clock ms since start, wraps
      uint32_t micros(void);        // wall-clock µs since start, wraps
      void     delayMs(uint32_t);   // at least ms; yields the task
      void     delayUs(uint32_t);   // busy-wait precision, short delays
      // Internal OS boundary retains integer milliseconds.
      class    Mutex;               // result_t<void> lock(uint32_t timeout_ms);
                                    // result_t<void> unlock();
      class    Task;                // result_t<void> start(entry_fn_t, void*, ...);
                                    // void join(); bool joinable() const;
      class    Event;               // result_t<void> wait(uint32_t timeout_ms);
                                    // void notify();
      void*    currentTaskId(void); // opaque per-task identity, ==-only

  Event semantics: a latching binary event for task-context
  wait/notify pairs (single waiter, at most one notify latched;
  repeated notifies may merge). `wait` blocks up to timeout_ms for a
  notify and consumes it (success); timeout returns TIMEOUT_ERROR;
  0 = non-blocking check,
  `types::TIMEOUT_FOREVER` = block until notified (the stub fake
  fails immediately instead, same documented exception as Mutex).
  A notify that arrives BEFORE the wait is not lost — the next wait
  consumes it immediately. Writes made before notify() are visible
  after the wait() that consumes it (release/acquire pairing). Task
  context only; destroy only when no waiter exists and no concurrent
  notify can occur. Full contract: spec/design/runtime.md.

  Mutex semantics: `lock` waits up to timeout_ms and returns success
  when acquired or TIMEOUT_ERROR when the budget expires. FreeRTOS returns
  UNSUPPORTED when a finite wait reaches the tick sentinel and INVALID_STATE
  when the mutex has no handle. A POSIX lock failure can return IO_ERROR.
  Zero is an immediate try-lock. `types::TIMEOUT_FOREVER` blocks until
  acquired (the stub fake is
  the documented exception: with no second task to release the lock
  it returns TIMEOUT_ERROR immediately instead of hanging). Non-recursive:
  re-lock by the owning task is a contract violation. `unlock` must be
  called by that same task; a backend-detectable invalid state is reported
  as INVALID_STATE, but wrong-owner detection is not guaranteed. Task
  context only; never call from an ISR. Timeout granularity
  follows the variant (one FreeRTOS tick — 10 ms by default — on the
  embedded targets).

  Task semantics: `start` creates one task/thread for a plain
  `void (*)(void*)` entry point and returns result_t<void>. Invalid
  input/state, resource exhaustion, unsupported thread creation and
  host OS errors remain distinguishable; see spec/design/runtime.md.
  The task stays joinable until the idempotent void `join` observes
  the entry point return; the destructor joins if needed. Self-join
  and destruction from the running task are contract violations.
  Cancellation and stop flags belong to the user's argument object,
  not to runtime::Task.

  currentTaskId semantics: returns an opaque `void*` identifying the
  calling task/thread. The only defined operation is same-value
  comparison (never dereference it); it never returns null in a running
  task context. A null value outside a running task is unknown, not an
  identity: ownership comparisons must skip it. It follows the variant
  that provides the matching Mutex owner identity (freertos/posix when
  selected for RUNTIME_TASK, picosdk when selected for RUNTIME_MUTEX,
  otherwise stub). The stub returns a single fixed id when threadless,
  consistent with its single-task fake.

  EARLY SCAN: unlike the bus kinds, runtime is resolved HERE rather
  than at the end of the HAL entry header, because bus::IBus embeds
  runtime::Mutex by value and therefore needs the complete type. The
  passes below mirror the main scan's framework order (freertos ->
  arduino -> espidf -> picosdk -> posix -> stub; software does not offer
  runtime) and ride the same dispatch block in offer_all.inl with the
  non-runtime kinds masked (_macro/offer_runtime_only.inl). Platform
  variants do not currently offer runtime; when one does, add its pass
  FIRST here so the documented platform-before-framework scan order
  keeps holding for this kind too.
 */

#include "../../variants/ids.hpp"
#include "../../variants/frameworks/_checker.hpp"

#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT is a read-only output and must not be predefined"
#endif

// FreeRTOS framework variant: provides Mutex and Task. Scanned FIRST
// so it wins RUNTIME_MUTEX / RUNTIME_TASK before arduino/espidf
// (which win RUNTIME = time functions).
#if LHAL_FRAMEWORK_HAS_FREERTOS
#include "../../variants/frameworks/freertos/hal/runtime/mutex.hpp"
#include "../../variants/frameworks/freertos/hal/runtime/event.hpp"
#include "../../variants/frameworks/freertos/hal/runtime/task_id.hpp"
#if !defined(ARDUINO) || defined(ESP_PLATFORM)
#include "../../variants/frameworks/freertos/hal/runtime/task.hpp"
#endif
#include "../../variants/frameworks/freertos/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"
#endif

#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "../../variants/frameworks/arduino/hal/runtime/runtime.hpp"
#include "../../variants/frameworks/arduino/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"
#endif

#if LHAL_FRAMEWORK_HAS_ESPIDF
#include "../../variants/frameworks/espidf/hal/runtime/runtime.hpp"
#include "../../variants/frameworks/espidf/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"
#endif

#if LHAL_FRAMEWORK_HAS_PICOSDK
#include "../../variants/frameworks/picosdk/hal/runtime/runtime.hpp"
#include "../../variants/frameworks/picosdk/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"
#endif

#if LHAL_FRAMEWORK_HAS_POSIX
#include "../../variants/frameworks/posix/hal/runtime/runtime.hpp"
#include "../../variants/frameworks/posix/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"
#endif

#include "../../variants/frameworks/stub/hal/runtime/runtime.hpp"
#include "../../variants/frameworks/stub/_offer.hpp"
#include "../../_macro/offer_runtime_only.inl"

// An explicit provider must participate in this build and offer the requested
// runtime sub-kind. Keep these diagnostics ahead of the fallback invariants so
// configuration errors name the rejected input directly.
#if LHAL_CONFIG_VARIANT_RUNTIME != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_)
#error "LHAL_CONFIG_VARIANT_RUNTIME selects an unavailable variant or one that does not offer RUNTIME"
#endif
#if LHAL_CONFIG_VARIANT_RUNTIME_MUTEX != LHAL_V2_VARIANT_ID_NONE && \
    !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_)
#error "LHAL_CONFIG_VARIANT_RUNTIME_MUTEX selects an unavailable variant or one that does not offer RUNTIME_MUTEX"
#endif
#if LHAL_CONFIG_VARIANT_RUNTIME_TASK != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_)
#error "LHAL_CONFIG_VARIANT_RUNTIME_TASK selects an unavailable variant or one that does not offer RUNTIME_TASK"
#endif
#if LHAL_CONFIG_VARIANT_RUNTIME_EVENT != LHAL_V2_VARIANT_ID_NONE && \
    !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_)
#error "LHAL_CONFIG_VARIANT_RUNTIME_EVENT selects an unavailable variant or one that does not offer RUNTIME_EVENT"
#endif

// The stub fallback always offers runtime, so unlike the bus kinds
// the selected-variant marker can never stay NONE — bus::IBus depends
// on the type existing. Fail loudly if the invariant ever breaks.
#ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_
#error "runtime: no variant offered the runtime kind (the stub fallback must always offer it)"
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_
#error "runtime: no variant offered runtime::Mutex (the stub fallback must always offer it)"
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_
#error "runtime: no variant offered runtime::Task (the stub fallback must always offer it)"
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_
#error "runtime: no variant offered runtime::Event (the stub fallback must always offer it)"
#endif

// currentTaskId(): a free function that follows the variant supplying
// the matching Mutex owner identity (FreeRTOS task handle / POSIX
// thread_local address / Pico SDK lock_get_caller_owner_id / stub).
// It is a single name (not a namespace of functions), so it rides a
// using-declaration here rather than the RUNTIME `using namespace`
// block (which is won by arduino/espidf for time functions).
namespace lhal {
namespace v2 {
namespace runtime {
#if LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
using ::lhal::v2::variants::frameworks::freertos::hal::runtime::currentTaskId;
#elif LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
using ::lhal::v2::variants::frameworks::posix::hal::runtime::currentTaskId;
#elif LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
using ::lhal::v2::variants::frameworks::freertos::hal::runtime::currentTaskId;
#elif LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
using ::lhal::v2::variants::frameworks::picosdk::hal::runtime::currentTaskId;
#elif LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
using ::lhal::v2::variants::frameworks::stub::hal::runtime::currentTaskId;
#else
#error "runtime: currentTaskId has no mapping for the selected RUNTIME_TASK variant"
#endif
}  // namespace runtime
}  // namespace v2
}  // namespace lhal

#include "../types.hpp"  // types::TIMEOUT_FOREVER

#include <cstdlib>

namespace lhal {
namespace v2 {
namespace runtime {

/*!
  @brief Unlock-or-abort scope guard adopting an already-locked Mutex.

  The caller lock()s (and handles the lock error) first; the guard only
  releases on scope exit. An unlock() failure means the lock state is
  corrupted (wrong owner / backend fault) and no caller can continue
  safely, so it aborts — the policy every call site previously
  hand-rolled as a local struct.
 */
class ScopedUnlock {
public:
    explicit ScopedUnlock(Mutex& mutex) : _mutex{mutex}
    {
    }
    ~ScopedUnlock()
    {
        if (!_mutex.unlock().has_value()) {
            std::abort();
        }
    }
    ScopedUnlock(const ScopedUnlock&)            = delete;
    ScopedUnlock& operator=(const ScopedUnlock&) = delete;

private:
    Mutex& _mutex;
};

/*!
  @brief Lock-forever critical-section guard: aborts when lock() or
         unlock() fails.

  For internal tables whose critical sections are short and whose lock
  can only fail on a corrupted mutex — there is no caller-visible error
  path to report into (previously duplicated as a private `Guard` in the
  bus registry/pool headers). Use ScopedUnlock instead when the caller
  has a real timeout or wants to propagate the lock error.
 */
class MutexGuard {
public:
    explicit MutexGuard(Mutex& mutex) : _mutex{mutex}
    {
        if (!_mutex.lock(types::TIMEOUT_FOREVER).has_value()) {
            std::abort();
        }
    }
    ~MutexGuard()
    {
        if (!_mutex.unlock().has_value()) {
            std::abort();
        }
    }
    MutexGuard(const MutexGuard&)            = delete;
    MutexGuard& operator=(const MutexGuard&) = delete;

private:
    Mutex& _mutex;
};

}  // namespace runtime
}  // namespace v2
}  // namespace lhal

#endif
