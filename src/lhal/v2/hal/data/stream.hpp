// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_STREAM_HPP_
#define LHAL_DATA_STREAM_HPP_

#include "../data.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Minimal byte-stream interfaces (`StreamReader` / `StreamWriter`) and
// the adapters (`StreamSource` / `StreamSink`) that lift them into the
// Source / Sink model. Authoritative spec lives at spec/design/data_io.md
// (§Stream adapters). The parent namespace `lhal::v2::data` is
// declared in hal/data.hpp.
//
// Use cases:
//   - Feed a frame codec (or any Source consumer) from a UART RX
//     accessor: `StreamSource src{&dev.rx(), DataSpan{buf, sizeof buf}};`
//   - Let a producer (frame encoder, ...) push into a UART TX accessor
//     through the Sink contract: `StreamSink snk{&dev.tx(), ...};`
//   - Any future transport (TCP, remote, ...) that implements the two
//     reader methods / one writer method gets the same adapters for free.
//
// Why adapters instead of making accessors derive from Source/Sink:
// `Source::peek` is a borrowing API (repeated peeks keep the prefix
// stable), which requires a scratch buffer the underlying consume-only
// stream cannot provide. Keeping that buffer (and the non-trivial
// contract: no-progress vs EOF, skip reservations) in one decorator
// avoids per-transport re-implementations and keeps accessors buffer-free.
namespace lhal::v2::data {

/*!
  @brief Abstract pull-side byte stream (the raw capability behind
         `StreamSource`).

  - `read(dst)` blocks according to the implementation's own timeout
    policy (for UART accessors: first-byte / inter-byte timeouts from
    the access config) and returns the number of bytes stored. Zero
    means "nothing arrived in time"; it does NOT distinguish a timeout
    from a peer hang-up.
  - `readableBytes()` returns the number of bytes that can be read
    without blocking. The count may be a lower bound, but it must not
    be zero while bytes have arrived: consumers (`StreamSource::peek`
    and `readyBytes`, and the frame pump above them) size their reads
    and decide whether to keep pumping from it: `peek` and
    `readyBytes` treat an error the same as zero, so throttling
    happens either way when arrived bytes are hidden, while the
    non-blocking skip (`StreamSource::advance` draining through
    `drainSkip`) returns the error as-is. A reader with no means of counting
    without waiting reads without waiting instead, holds what it
    got, and counts that (as `Bus_espidf_usb_jtag` and the
    RemoteServer example's JTAG reader do). The remote backends
    (UART, I2S, PDM) do not meet this contract yet: they cannot know
    how much the remote device has received.
 */
struct StreamReader {
    virtual ~StreamReader() = default;

    [[nodiscard]] virtual lhal::v2::result_t<size_t> read(DataSpan dst)  = 0;
    [[nodiscard]] virtual lhal::v2::result_t<size_t> readableBytes(void) = 0;
};

/*!
  @brief Abstract push-side byte stream (the raw capability behind
         `StreamSink`).

  `write(src)` blocks according to the implementation's own timeout
  policy and returns the number of bytes accepted (possibly fewer than
  `src.size` on a write timeout).
 */
struct StreamWriter {
    virtual ~StreamWriter() = default;

    virtual lhal::v2::result_t<size_t> write(ConstDataSpan src) = 0;

    // Bytes accepted before the most recent failing write(). Writers whose
    // hard-error path is all-or-nothing keep the default zero.
    virtual size_t partialWriteAccepted() const
    {
        return 0;
    }
};

/*!
  @brief Read from `reader` until a delimiter byte is stored.

  Fills `dst` one byte at a time until `delim` is stored, `dst` is
  full, or the reader's own timeout policy expires (a zero-byte read).
  Line-oriented protocols (NMEA sentences, AT command responses, ...)
  are the target: the loop, the bound, and the termination test live
  here once instead of in every sketch.

  Contract:
  - The return value is the number of bytes stored. **The delimiter is
    included** when it arrived, so completion is decided from the data
    alone: `n > 0 && dst.data[n - 1] == delim` = a complete line,
    anything else = a partial read (timeout or a full `dst`). This is
    deliberately unlike Arduino's `readBytesUntil`, which strips the
    delimiter and leaves complete and cut-off lines indistinguishable.
  - A timeout is NOT an error: the partial bytes are stored and their
    count is returned (possibly 0). Timeout pacing follows the
    reader's policy (for UART accessors: first-byte / inter-byte
    timeouts from the access config).
  - A hard reader error is returned as that error; bytes stored before
    the failure are in `dst` but the caller should not trust them.

  Works on any `StreamReader`; `uart::RxAccessor::readUntil` wraps this
  in a single RX channel-lock window.
 */
[[nodiscard]] lhal::v2::result_t<size_t> readUntil(StreamReader& reader, uint8_t delim, DataSpan dst);

/*!
  @brief Adapter that exposes a `StreamReader` as a `Source`.

  The caller supplies a non-owning scratch buffer; peeked-but-not-yet-
  advanced bytes live there, which is what makes the borrowing `peek`
  contract (monotonic non-decreasing prefix) possible on top of a
  consume-only stream. `peek` can return at most `scratch.size` bytes
  per call; consumers must be written against short peeks anyway.

  Blocking policy:
  - request not yet satisfied (`max_len` > buffered): one blocking
    `read` for the missing bytes, bounded by the reader's own timeout
    policy (UART: first-byte / inter-byte timeouts). Bytes that have
    already arrived beyond them are taken along up to the scratch
    capacity, but are never waited for. After the timeout
    the caller gets what did arrive - a short peek - and a still-empty
    buffer reports a successful zero-length span. That is a recoverable
    no-progress state, not end-of-stream.
  - request already buffered: returns immediately without touching the
    reader. Callers that must never block check `readableBytes()`
    first and peek no more than that.

  `advance` past the buffered bytes stores the excess as a skip
  reservation (spec/design/data_io.md §Source): readable bytes are
  discarded immediately, the rest is consumed automatically by later
  `peek` / `advance` calls.

  `eof()` is true only for a detached adapter (null reader), and
  `closed()` keeps its default (= eof()): an attached stream may always
  produce more bytes. Hard stream errors are reported through the error
  path and never latch EOF; an idle timeout is represented by an empty
  successful peek. A reader that reports more bytes than the supplied
  destination can hold violates the stream contract: debug builds assert,
  release builds return `IO_ERROR`, and the adapter remains faulted until it
  is reconstructed.
 */
class StreamSource : public Source {
public:
    StreamSource(StreamReader& reader, DataSpan scratch);
    StreamSource(StreamReader* reader, DataSpan scratch);

    lhal::v2::result_t<ConstDataSpan> peek(size_t max_len) override;

    lhal::v2::result_t<void> advance(size_t N) override;

    /*! @brief True only when the adapter was constructed detached
        (null reader); a live stream never reaches EOF on its own. */
    bool eof() const override;

    /*! @brief Bytes currently buffered in scratch (debug / verification). */
    size_t buffered(void) const;

    /*! @brief Skip bytes still owed to `advance` (debug / verification). */
    size_t pendingSkip(void) const;

    /*!
      @brief Drop everything buffered in the adapter (and any pending
             skip reservation).

      Connection-start flush: discards stale bytes (e.g. a peer's boot
      noise) so the next `peek` starts from fresh input. Only the
      adapter's own buffer is affected — bytes still queued in the
      underlying transport are NOT touched; flush those at the
      transport level (e.g. `tcflush`) when a full flush is needed.
      Any span borrowed from a previous `peek` is invalidated.
     */
    void discardBuffered(void);

private:
    size_t readyBytes(size_t max_len) override;
    // Consume the skip reservation. `blocking` selects one reader-paced
    // blocking read per missing chunk (peek path) vs. draining only what
    // is already readable (advance path). The scratch buffer doubles as
    // the discard area: a reservation only exists while the buffer is
    // empty (`advance` always consumes buffered bytes first).
    lhal::v2::result_t<void> drainSkip(bool blocking);

    StreamReader* _reader = nullptr;
    DataSpan _scratch{};
    size_t _head         = 0;
    size_t _filled       = 0;
    size_t _pending_skip = 0;
    bool _faulted        = false;
};

/*!
  @brief Adapter that exposes a `StreamWriter` as a `Sink`.

  `reserve` lends out the caller-supplied scratch buffer (stable across
  repeated calls, capped at `scratch.size`); `commit(N)` pushes the
  first N scratch bytes through `StreamWriter::write`. A short write -
  the writer accepted fewer bytes than committed (write timeout, ...) -
  is reported as `TIMEOUT_ERROR`; the accepted prefix length (which may
  be 0) is recorded and readable back via `partialCommitAccepted()`, so
  a caller pumping bytes out of some upstream `Source` can advance that
  source by exactly the accepted prefix instead of by 0 (re-sending
  already-written bytes) or by N (silently dropping the remainder).

  `closed()` is true only for a detached adapter (null writer);
  committing while detached returns `CLOSED` instead of silently
  dropping bytes. A writer (including `partialWriteAccepted()`) that reports
  more than the offered byte count causes a debug assertion; release builds
  return `IO_ERROR` and permanently fault the adapter.
 */
class StreamSink : public Sink {
public:
    StreamSink(StreamWriter& writer, DataSpan scratch);
    StreamSink(StreamWriter* writer, DataSpan scratch);

    lhal::v2::result_t<DataSpan> reserve(size_t max_len) override;

    lhal::v2::result_t<void> commit(size_t N) override;

    bool closed() const override;

    /*! @brief Bytes the underlying writer actually accepted during the
        most recent `commit()` call (updated on both success and
        failure; see the class doc for the short-write case). */
    size_t partialCommitAccepted() const override
    {
        return _last_accepted;
    }

private:
    StreamWriter* _writer = nullptr;
    DataSpan _scratch{};
    size_t _last_accepted = 0;
    bool _faulted         = false;
};

}  // namespace lhal::v2::data

#endif
