// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_FAST_STATE_HPP
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_FAST_STATE_HPP

// Host-testable state machine, accounting counters, saved-register snapshot,
// and teardown failure policy for the ESP32-family direct-register SPI TX
// fast path. Kept free of ESP-IDF headers so native unit tests verify every
// invariant without a hardware target or fake SDK.

#if defined(ESP_PLATFORM) && __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#include <cstddef>
#include <cstdint>

namespace lhal::v2::spi::detail_esp32_spi {

// Minimum SPI clock for the direct-register fast path. Below 4 MHz (measured
// at 1 MHz on ESP32-S3), last-word wire drain can exceed the 10 us bounded
// ISR spin ceiling and hand every slot off to task polling (vTaskDelay(1)).
inline constexpr uint32_t kMinFastFreqHz = 4000000u;

// Diagnostic/verification counters for the direct-register fast path.
struct FastStats {
    uint32_t fast_tx_ops      = 0;
    uint32_t fast_fifo_ops    = 0;
    uint32_t sdk_fallback_ops = 0;
    uint32_t dma_launches     = 0;
    uint32_t isr_advances     = 0;
    uint32_t poll_advances    = 0;
    uint32_t spin_handoffs    = 0;
    uint32_t missed_eof       = 0;
    uint32_t wait_timeouts    = 0;
    uint32_t quiesce_failures = 0;
};

// Snapshot of persistent SDK-shared SPI/DMA registers taken on every
// fast-path entry and restored unconditionally in _regQuiesce() (including
// before falling back to spi_device_queue_trans inside the same Access).
// Target-only fields stay conditionally compiled so ESP32-S3 RegState keeps
// zero byte growth while host tests exercise all fields.
struct SavedSdkRegs {
    uint32_t spi_user     = 0;
    uint32_t spi_misc     = 0;  // SPI_MISC_REG (S3) / SPI_PIN_REG (ESP32)
    uint32_t spi_clock    = 0;
    uint32_t spi_dma_conf = 0;
#if defined(CONFIG_IDF_TARGET_ESP32S3) || !defined(ESP_PLATFORM)
    uint32_t spi_dma_int_ena  = 0;
    uint32_t gdma_out_conf0   = 0;
    uint32_t gdma_out_int_ena = 0;
    uint32_t gdma_out_link    = 0;
#endif
#if defined(CONFIG_IDF_TARGET_ESP32) || !defined(ESP_PLATFORM)
    uint32_t spi_user1 = 0;
    uint32_t spi_user2 = 0;
    uint32_t spi_slave = 0;
#endif
    bool valid = false;
};

enum class IsrAction : uint8_t {
    IgnoreSpurious,
    AdvanceComplete,
    HandoffToTask,
};

enum class EmptyLeaseAction : uint8_t {
    NaturalEof,
    AwaitRefill,
    Underflow,
};

inline constexpr EmptyLeaseAction classifyEmptySource(bool eof, bool closed, bool awaits_refill)
{
    if (eof || closed) {
        return EmptyLeaseAction::NaturalEof;
    }
    if (awaits_refill) {
        return EmptyLeaseAction::AwaitRefill;
    }
    return EmptyLeaseAction::Underflow;
}

enum class QuiesceFailureAction : uint8_t {
    KeepStuckForRetry,
    AbandonForDestroy,
};

inline constexpr QuiesceFailureAction quiesceFailureAction(bool final_destroy)
{
    return final_destroy ? QuiesceFailureAction::AbandonForDestroy : QuiesceFailureAction::KeepStuckForRetry;
}

// Ring indices and interrupt-handoff state for direct TX DMA slots.
// Kept strictly separate from Bus_espidf::_queued_count.
struct FastRingState {
    uint32_t reap_head        = 0;
    uint32_t hw_head          = 0;
    uint32_t tail             = 0;
    bool active               = false;
    bool tx_stream            = false;
    bool hw_running           = false;
    bool waiter               = false;
    bool spin_handoff_pending = false;

    void resetIndices()
    {
        reap_head            = 0;
        hw_head              = 0;
        tail                 = 0;
        tx_stream            = false;
        hw_running           = false;
        waiter               = false;
        spin_handoff_pending = false;
    }

    uint32_t inFlightCount() const
    {
        return static_cast<uint32_t>(tail - reap_head);
    }
    uint32_t uncompletedCount() const
    {
        return static_cast<uint32_t>(tail - hw_head);
    }
    uint32_t reapableCount() const
    {
        return static_cast<uint32_t>(hw_head - reap_head);
    }
    bool needInterrupt() const
    {
        return hw_running && (uncompletedCount() >= 2u || waiter) && !spin_handoff_pending;
    }

    // Intentionally ignores tx_stream: transferBusyBackend() must return false
    // once all queued descriptors are reaped and tx_remaining reaches zero so
    // callers (e.g. StripSession) join promptly without waiting for an extra
    // transfer round-trip.
    bool isStreamIdle(size_t tx_remaining) const
    {
        return reap_head == tail && !hw_running && tx_remaining == 0u;
    }

    // Keep quiesce/restore retryable until both active is cleared AND any
    // previously saved SDK register snapshot has been successfully restored.
    bool needsQuiesce(const SavedSdkRegs& saved) const
    {
        return active || saved.valid;
    }

    // Called inside the critical section on DMA TX EOF interrupt entry.
    // Checking eof_raw_pending prevents a delayed ISR from consuming or
    // waiting on a subsequent slot's transfer.
    IsrAction onIsrEntry(bool eof_raw_pending, bool usr_cleared, FastStats& stats)
    {
        if (!active || !hw_running || !eof_raw_pending) {
            return IsrAction::IgnoreSpurious;
        }
        if (!usr_cleared) {
            spin_handoff_pending = true;
            ++stats.spin_handoffs;
            return IsrAction::HandoffToTask;
        }
        hw_running           = false;
        spin_handoff_pending = false;
        ++hw_head;
        ++stats.isr_advances;
        return IsrAction::AdvanceComplete;
    }

    // Called inside the critical section when task-side polling observes
    // hw_running. Distinguishes a normal poll race (eof_raw_pending == true)
    // from a missing EOF signal (int_was_enabled && !eof_raw_pending &&
    // !spin_handoff_pending).
    bool onPollCheck(bool usr_cleared, bool int_was_enabled, bool eof_raw_pending, FastStats& stats)
    {
        if (!hw_running || !usr_cleared) {
            return false;
        }
        if (int_was_enabled && !eof_raw_pending && !spin_handoff_pending) {
            ++stats.missed_eof;
        }
        hw_running           = false;
        spin_handoff_pending = false;
        ++hw_head;
        ++stats.poll_advances;
        return true;
    }

    // Conservation invariant on a quiesced or active ring:
    // launches == isr_advances + poll_advances + (hw_running ? 1 : 0).
    bool accountingInvariantHolds(const FastStats& stats) const
    {
        const uint32_t accounted = stats.isr_advances + stats.poll_advances + (hw_running ? 1u : 0u);
        return stats.dma_launches == accounted;
    }
};

}  // namespace lhal::v2::spi::detail_esp32_spi

#endif
