// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_UART_WRITE_DRAIN_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_UART_WRITE_DRAIN_HPP

#include "../../../../../hal/types.hpp"

#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::uart::posix_detail {

enum class WriteAttemptKind : uint8_t {
    Accepted,
    Interrupted,
    WouldBlock,
    Failed,
};

struct WriteAttempt {
    WriteAttemptKind kind = WriteAttemptKind::Failed;
    size_t accepted       = 0;
};

enum class WaitOutcome : uint8_t {
    Ready,
    TimedOut,
    Failed,
};

struct WriteDrainOutcome {
    size_t accepted = 0;
    bool failed     = false;
};

/*!
  @brief Drain one non-blocking POSIX write span under a single timeout budget.

  `write_fn(offset, remaining)` maps one write(2) attempt to WriteAttempt,
  `wait_fn(remaining_ms)` maps the readiness wait to WaitOutcome, and
  `now_fn()` supplies a wrapping uint32 millisecond clock. Keeping these seams
  outside the syscall wrapper makes ready->EAGAIN races and deadline rollover
  deterministic in native tests.
 */
template <class WriteFn, class WaitFn, class NowFn>
WriteDrainOutcome drainWrite(size_t len, uint32_t timeout_ms, WriteFn&& write_fn, WaitFn&& wait_fn, NowFn&& now_fn)
{
    WriteDrainOutcome result{};
    const uint32_t started_ms = now_fn();

    while (result.accepted < len) {
        const size_t remaining     = len - result.accepted;
        const WriteAttempt attempt = write_fn(result.accepted, remaining);
        switch (attempt.kind) {
            case WriteAttemptKind::Accepted:
                if (attempt.accepted > remaining) {
                    result.failed = true;
                    return result;
                }
                if (attempt.accepted == 0) {
                    return result;
                }
                result.accepted += attempt.accepted;
                break;

            case WriteAttemptKind::Interrupted:
                break;

            case WriteAttemptKind::WouldBlock: {
                uint32_t wait_ms = types::TIMEOUT_FOREVER;
                if (timeout_ms != types::TIMEOUT_FOREVER) {
                    const uint32_t elapsed_ms = now_fn() - started_ms;
                    if (elapsed_ms >= timeout_ms) {
                        return result;
                    }
                    wait_ms = timeout_ms - elapsed_ms;
                }
                const WaitOutcome waited = wait_fn(wait_ms);
                if (waited == WaitOutcome::Ready) {
                    break;
                }
                if (waited == WaitOutcome::Failed && result.accepted == 0) {
                    result.failed = true;
                }
                return result;
            }

            case WriteAttemptKind::Failed:
                if (result.accepted == 0) {
                    result.failed = true;
                }
                return result;
        }
    }
    return result;
}

}  // namespace lhal::v2::uart::posix_detail

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_UART_WRITE_DRAIN_HPP
