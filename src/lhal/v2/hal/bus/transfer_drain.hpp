// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_TRANSFER_DRAIN_HPP_
#define LHAL_HAL_V2_BUS_TRANSFER_DRAIN_HPP_

#include "../data.hpp"
#include "../error.hpp"
#include "../memory/allocator.hpp"

#include <stddef.h>
#include <algorithm>
#include <cstring>

/*!
  Kind-agnostic Source/Sink drain engine for staged backend seams
  (spec/design/bus_accessor.md §backend hook の段階実装). A kind's
  tier-A default implementation composes these helpers with its own
  hook bracket (begin/end ordering, error priority, abort semantics),
  which stay kind-local.

  Two policy families share this file:

  - Transactional (I2C/SPI, the drain*Transactional / lendSinkOnce
    group): a stalled producer aborts instead of truncating, and
    per-chunk hand-off is all-or-nothing.
  - Streaming (UART family / I2S / PDM, the drain*Streaming group):
    a producer that runs dry is a NATURAL short transfer (no closed()
    distinction, no BUFFER_UNDERFLOW), per-chunk hand-off is partial
    (the callee reports how much it accepted), and chunks execute
    immediately (no staging).
 */
namespace lhal::v2::bus {

/*!
  @brief Bus-owned staging for bytes already consumed from a streaming RX
  backend but not yet accepted by its caller's Sink.

  The buffer persists across read calls. This is required because a Sink lend
  expires at commit(), including a failing commit, while the transport bytes
  cannot be put back.
 */
class StreamingRxState {
public:
    size_t pendingBytes() const
    {
        return _pending_size;
    }

    void reset()
    {
        _stage.reset();
        _pending_offset = 0;
        _pending_size   = 0;
    }

    result_t<void> ensureStage(memory::Allocator& allocator, size_t max_len)
    {
        if (_stage) {
            return {};
        }
        if (max_len == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        const size_t capacity = memory::Allocator::tempBlockSize();
        _stage                = memory::TempBuffer{allocator, capacity};
        if (!_stage) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        return {};
    }

    size_t stageCapacity() const
    {
        return _stage.size();
    }

    uint8_t* stageBytes()
    {
        return static_cast<uint8_t*>(_stage.data());
    }

    const uint8_t* pendingData() const
    {
        return static_cast<const uint8_t*>(_stage.data()) + _pending_offset;
    }

    void setPending(size_t size)
    {
        _pending_offset = 0;
        _pending_size   = size;
    }

    void consumePending(size_t size)
    {
        const size_t consumed = std::min(size, _pending_size);
        _pending_offset += consumed;
        _pending_size -= consumed;
        if (_pending_size == 0) {
            _pending_offset = 0;
        }
    }

private:
    memory::TempBuffer _stage;
    size_t _pending_offset = 0;
    size_t _pending_size   = 0;
};

/*! @brief Progress and error from one streaming Source drain. */
struct StreamingSourceDrainResult {
    /*! Bytes advanced past the Source cursor (physically handed to the transport). */
    size_t sent                = 0;
    error::error_t first_error = error::error_t::OK;

    result_t<size_t> publicResult() const
    {
        if (error::isError(first_error)) {
            return lhal::v2::make_unexpected(first_error);
        }
        return sent;
    }
};

/*! @brief Progress and error from one streaming Sink drain. */
struct StreamingSinkDrainResult {
    /*! Bytes accepted by the Sink during this call, including a partial commit prefix. */
    size_t committed = 0;
    /*! New bytes irreversibly consumed from the transport/DMA during this call. */
    size_t drained_from_backend = 0;
    error::error_t first_error  = error::error_t::OK;

    result_t<size_t> publicResult() const
    {
        if (error::isError(first_error)) {
            return lhal::v2::make_unexpected(first_error);
        }
        return committed;
    }
};

/*! @brief Outcome of draining a Source through per-chunk hand-off. */
struct SourceDrainResult {
    /*! Bytes handed to the chunk callable (including a deferred final chunk). */
    size_t sent = 0;
    /*! Size of a final stable chunk whose advance was left to the caller. */
    size_t deferred_advance    = 0;
    error::error_t first_error = error::error_t::OK;
};

/*!
  @brief Drain up to `len` bytes from `src`, handing each contiguous
  span to `write(span, final_stable)`.

  `write` must return a `result_t<void>`-compatible value and is
  all-or-nothing: its error stops the drain and becomes `first_error`.

  Transactional underflow policy: an empty peek while the source is
  not closed() is a stalled producer, not a natural short transfer —
  completing a transaction there would put a silently truncated write
  on the wire and report success, so the drain stops with
  `BUFFER_UNDERFLOW` (data.hpp §Source: no-progress vs EOF is
  distinguished by closed(), not by the empty span).

  When a span covers the whole remainder, it is handed over with
  `final_stable == true` and its advance is deferred: the span stays
  borrowed from the Source so the callee may hold it downstream
  without copying. The caller must advance the Source by
  `deferred_advance` once downstream execution no longer needs the
  bytes.
 */
template <class WriteChunk>
SourceDrainResult drainSourceTransactional(data::Source& src, size_t len, WriteChunk&& write)
{
    SourceDrainResult result{};
    size_t remaining = len;
    while (remaining > 0 && !src.eof()) {
        auto peeked = src.peek(remaining);
        if (!peeked.has_value()) {
            result.first_error = peeked.error();
            break;
        }
        auto span = peeked.value().first(remaining);
        if (span.size == 0) {
            if (!src.closed()) {
                result.first_error = error::error_t::BUFFER_UNDERFLOW;
            }
            break;
        }
        const bool final_stable = (span.size == remaining);
        auto wrote              = write(span, final_stable);
        if (!wrote.has_value()) {
            result.first_error = wrote.error();
            break;
        }
        result.sent += span.size;
        remaining -= span.size;
        if (final_stable) {
            result.deferred_advance = span.size;
            break;
        }
        auto advanced = src.advance(span.size);
        if (!advanced.has_value()) {
            result.first_error = advanced.error();
            break;
        }
    }
    return result;
}

/*! @brief Outcome of draining a Source and a Sink through paired chunks. */
struct PairedDrainResult {
    /*! Bytes handed to (and consumed by) the chunk callable on the TX side. */
    size_t sent = 0;
    /*! Bytes filled by the chunk callable and committed on the RX side. */
    size_t received            = 0;
    error::error_t first_error = error::error_t::OK;
};

/*!
  @brief Drain up to `tx_len` bytes from `src` and `rx_len` bytes into
  `dst` as PAIRED chunks, handing each pair to `xfer(tx_span, rx_span)`.

  For full-duplex kinds (SPI) where TX and RX advance on the same clock:
  while both sides are active, each chunk is clipped to the shorter of
  the two contiguous lends so the spans cover the same wire window; once
  one side is exhausted the remainder continues as single-sided chunks
  (the other span empty). `src` / `dst` are nullable (`nullptr` = that
  side absent).

  `xfer` must return a `result_t<void>`-compatible value and is
  synchronous per chunk: on return the spans have been consumed, so the
  TX advance and RX commit happen immediately (no deferred advance —
  a callee must copy anything it needs past the call).

  Policies shared with @ref drainSourceTransactional: a stalled TX
  producer (empty peek, not closed()) aborts with `BUFFER_UNDERFLOW`;
  EOF is a natural short transfer. A sink that lends nothing ends the
  RX side (the transfer degrades rather than over-reading bytes the
  sink cannot absorb); the TX side still completes.
 */
template <class TransferChunk>
PairedDrainResult drainPairedTransactional(data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                           TransferChunk&& xfer)
{
    PairedDrainResult result{};
    size_t tx_remaining = (src != nullptr) ? tx_len : 0;
    size_t rx_remaining = (dst != nullptr) ? rx_len : 0;
    while (tx_remaining > 0 || rx_remaining > 0) {
        data::ConstDataSpan tx_span{};
        if (tx_remaining > 0) {
            if (src->eof()) {
                tx_remaining = 0;
            } else {
                auto peeked = src->peek(tx_remaining);
                if (!peeked.has_value()) {
                    result.first_error = peeked.error();
                    break;
                }
                tx_span = peeked.value().first(tx_remaining);
                if (tx_span.size == 0) {
                    if (!src->closed()) {
                        result.first_error = error::error_t::BUFFER_UNDERFLOW;
                        break;
                    }
                    tx_remaining = 0;
                }
            }
        }
        data::DataSpan rx_span{};
        if (rx_remaining > 0) {
            auto reserved = dst->reserve(rx_remaining);
            if (!reserved.has_value()) {
                result.first_error = reserved.error();
                break;
            }
            rx_span = reserved.value().first(rx_remaining);
            if (rx_span.size == 0) {
                rx_remaining = 0;
            }
        }
        if (tx_span.size == 0 && rx_span.size == 0) {
            break;
        }
        if (tx_span.size > 0 && rx_span.size > 0) {
            const size_t step = (tx_span.size < rx_span.size) ? tx_span.size : rx_span.size;
            tx_span           = tx_span.first(step);
            rx_span           = rx_span.first(step);
        }
        auto transferred = xfer(tx_span, rx_span);
        if (!transferred.has_value()) {
            result.first_error = transferred.error();
            break;
        }
        // TX advance runs before the RX commit: once xfer returned, the TX
        // bytes are on the wire (per-chunk synchronous contract), so the
        // Source cursor must consume them even when the sink then fails to
        // commit — otherwise a long-lived streaming Source re-sends
        // already-transmitted bytes on the next transfer (matches the I2C
        // tier-A default, which advances the wire-handed bytes on error too).
        if (tx_span.size > 0) {
            auto advanced = src->advance(tx_span.size);
            if (!advanced.has_value()) {
                result.first_error = advanced.error();
                break;
            }
            result.sent += tx_span.size;
            tx_remaining -= tx_span.size;
        }
        if (rx_span.size > 0) {
            auto committed = dst->commit(rx_span.size);
            if (!committed.has_value()) {
                result.first_error = committed.error();
                break;
            }
            result.received += rx_span.size;
            rx_remaining -= rx_span.size;
        }
    }
    return result;
}

/*! @brief Outcome of a single contiguous Sink lend. */
struct SinkLendResult {
    /*! Bytes read and committed (0 when the sink lent nothing). */
    size_t received            = 0;
    error::error_t first_error = error::error_t::OK;
};

/*!
  @brief Reserve up to `len` contiguous bytes from `dst`, hand the lent
  span to `read(span)`, and commit on success.

  A sink that lends nothing produces `received == 0` without calling
  `read` — the caller decides how the transfer degrades. A short lend
  truncates the read to the lent size instead of over-reading bytes the
  sink cannot absorb (an over-read is device-visible on FIFO-style
  targets).
 */
template <class ReadChunk>
SinkLendResult lendSinkOnce(data::Sink& dst, size_t len, ReadChunk&& read)
{
    SinkLendResult result{};
    auto reserved = dst.reserve(len);
    if (!reserved.has_value()) {
        result.first_error = reserved.error();
        return result;
    }
    auto span = reserved.value().first(len);
    if (span.size == 0) {
        return result;
    }
    auto readed = read(span);
    if (!readed.has_value()) {
        result.first_error = readed.error();
        return result;
    }
    auto committed = dst.commit(span.size);
    if (!committed.has_value()) {
        result.first_error = committed.error();
        return result;
    }
    result.received = span.size;
    return result;
}

/*!
  @brief Per-chunk verdict from a streaming drain callable.

  `accepted` counts bytes in the CALLER-VISIBLE unit: bytes consumed
  from the Source span (TX) or filled into the Sink span (RX). Any
  physical-byte conversion (sample expansion, frame transposition,
  DMA accounting) stays inside the callable. `stop` ends the drain
  after this chunk is accounted — for backends whose per-chunk timeout
  windows must not stack (looping again would exceed the caller's
  overall-timeout contract), or that prefer reporting progress over
  surfacing a transport error (swallow it and stop).
 */
struct StreamChunkOutcome {
    size_t accepted = 0;
    bool stop       = false;
};

/*!
  @brief Drain up to `len` bytes from `src` as immediate streaming
  chunks, handing each contiguous span to `write(span, done)`.

  `write` receives the peeked span and the running total of accepted
  bytes (`done`, e.g. to pick a first-byte vs inter-byte timeout) and
  returns `result_t<StreamChunkOutcome>`. The Source is advanced by
  `accepted` after each chunk.

  Streaming policies (extracted verbatim from the uart Bus_streaming
  loop; spec/design/uart.md §転送契約):
  - An empty peek is a natural short transfer: stop and report the
    accepted total as success. No closed() distinction, no
    BUFFER_UNDERFLOW (contrast with @ref drainSourceTransactional).
  - Source-side errors (peek/advance) always propagate: the Source
    itself is broken, and a short-success would misreport bytes the
    cursor did not actually move past.
  - A transport error from `write` after progress returns the accepted
    prefix as a short success — the consumed bytes are already on the
    wire, and surfacing the error would make the caller re-send them.
    Before any progress the error propagates.
  - A callable that reports more than its lent span violates the backend
    seam and fails with `IO_ERROR` before advancing the Source.
  - `accepted == 0` or `stop` ends the drain normally.

  The returned `StreamingSourceDrainResult` keeps the advanced total and
  the first error as independent values: the error paths that fire after
  progress (Source peek/advance faults, the overdelivery guard) still
  report an error publicly, but `sent` lets the caller surface the
  already-transmitted prefix through TransferStatus and
  `partialWriteAccepted()` so an upstream retry never re-sends it.
 */
template <class WriteChunk>
StreamingSourceDrainResult drainSourceStreaming(data::Source* src, size_t len, WriteChunk&& write)
{
    StreamingSourceDrainResult result{};
    while (src != nullptr && !src->eof() && result.sent < len) {
        auto peeked = src->peek(len - result.sent);
        if (!peeked.has_value()) {
            result.first_error = peeked.error();
            break;
        }
        auto span = peeked.value().first(len - result.sent);
        if (span.size == 0) {
            break;
        }
        auto outcome = write(span, result.sent);
        if (!outcome.has_value()) {
            // Transport error after progress stays a short SUCCESS: the
            // consumed bytes are already on the wire and surfacing the
            // error would make the caller re-send them.
            if (result.sent == 0) {
                result.first_error = outcome.error();
            }
            break;
        }
        if (outcome.value().accepted > span.size) {
            result.first_error = error::error_t::IO_ERROR;
            break;
        }
        if (outcome.value().accepted > 0) {
            auto advanced = src->advance(outcome.value().accepted);
            if (!advanced.has_value()) {
                result.first_error = advanced.error();
                break;
            }
            result.sent += outcome.value().accepted;
        }
        if (outcome.value().accepted == 0 || outcome.value().stop) {
            break;
        }
    }
    return result;
}

/*!
  @brief Drain up to `len` bytes into `dst` as immediate streaming
  chunks, handing each reserved span to `read(span, done)`.

  `read` receives the lent span and the running committed total and
  returns `result_t<StreamChunkOutcome>`; the Sink commit runs for
  `accepted` bytes after each chunk. The returned
  `StreamingSinkDrainResult` keeps Sink progress, newly drained backend
  bytes, and the first error as independent values.

  Streaming policies (extracted verbatim from the uart Bus_streaming
  loop; spec/design/uart.md §転送契約):
  - A sink that lends nothing ends the drain: the transfer degrades
    instead of reading bytes the sink cannot absorb.
  - Sink-side errors (reserve/commit) always propagate. A failing commit's
    accepted prefix is counted from `partialCommitAccepted()`.
  - For a Sink that cannot promise `commitNeverFails()`, bytes are copied
    into bus-owned persistent staging before commit. Its unaccepted suffix
    is delivered before any later backend read, including when the later
    call supplies a different Sink.
  - A transport error from `read` propagates regardless of progress:
    committed bytes already live in the Sink, so no data is lost and
    re-reading cannot duplicate them — hiding a transport fault has no
    re-send hazard to justify it. A backend that prefers reporting
    progress (e.g. captured audio) swallows the error inside `read`
    and returns `stop` instead.
  - `accepted == 0` or `stop` ends the drain normally.
 */
template <class ReadChunk>
StreamingSinkDrainResult drainSinkStreaming(StreamingRxState& state, memory::Allocator& allocator, data::Sink* dst,
                                            size_t len, ReadChunk&& read)
{
    StreamingSinkDrainResult result{};
    while (dst != nullptr && !dst->closed() && result.committed < len) {
        const size_t remaining = len - result.committed;
        auto reserved = dst->reserve(std::min(remaining, state.pendingBytes() != 0 ? state.pendingBytes() : remaining));
        if (!reserved.has_value()) {
            result.first_error = reserved.error();
            break;
        }
        auto span = reserved.value().first(remaining);
        if (span.size == 0) {
            break;
        }

        if (state.pendingBytes() != 0) {
            span = span.first(state.pendingBytes());
            std::memcpy(span.data, state.pendingData(), span.size);
            auto committed = dst->commit(span.size);
            if (!committed.has_value()) {
                const size_t accepted = dst->partialCommitAccepted();
                if (accepted > span.size) {
                    result.first_error = error::error_t::IO_ERROR;
                    break;
                }
                state.consumePending(accepted);
                result.committed += accepted;
                result.first_error = committed.error();
                break;
            }
            state.consumePending(span.size);
            result.committed += span.size;
            continue;
        }

        const bool needs_stage = !dst->commitNeverFails();
        if (needs_stage) {
            auto staged = state.ensureStage(allocator, span.size);
            if (!staged.has_value()) {
                result.first_error = staged.error();
                break;
            }
            span = span.first(state.stageCapacity());
        }

        auto outcome = read(span, result.committed);
        if (!outcome.has_value()) {
            result.first_error = outcome.error();
            break;
        }
        if (outcome.value().accepted > span.size) {
            result.first_error = error::error_t::IO_ERROR;
            break;
        }
        if (outcome.value().accepted > 0) {
            const size_t accepted = outcome.value().accepted;
            result.drained_from_backend += accepted;
            if (needs_stage) {
                std::memcpy(state.stageBytes(), span.data, accepted);
                state.setPending(accepted);
            }
            auto committed = dst->commit(accepted);
            if (!committed.has_value()) {
                const size_t partial = dst->partialCommitAccepted();
                if (partial > accepted) {
                    result.first_error = error::error_t::IO_ERROR;
                    break;
                }
                if (needs_stage) {
                    state.consumePending(partial);
                }
                result.committed += partial;
                result.first_error = committed.error();
                break;
            }
            if (needs_stage) {
                state.consumePending(accepted);
            }
            result.committed += accepted;
        }
        if (outcome.value().accepted == 0 || outcome.value().stop) {
            break;
        }
    }
    return result;
}

}  // namespace lhal::v2::bus

#endif
