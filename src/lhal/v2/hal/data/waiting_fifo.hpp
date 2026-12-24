// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_WAITING_FIFO_HPP_
#define LHAL_DATA_WAITING_FIFO_HPP_

#include "../data.hpp"
#include "../runtime/runtime.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::data {

/*!
  @brief Byte FIFO between two tasks whose ends wait for each other.

  The consumer end is a Source whose peek() waits while the FIFO is empty,
  and the producer end is a Sink whose reserve() waits while it is full. Use
  it to push data into an API that pulls from a Source and treats an empty
  peek() as a failure. RingFIFO is the variant that never waits.

  A stream has one Writer and one Reader:
  - Each end is taken once. A further writer() / reader() call returns an end
    whose operations fail with INVALID_STATE. Once both ends were taken and
    destroyed, the FIFO is empty again and the next stream can start. If only
    one end was taken, take and destroy the other one too.
  - The stream ends at Writer::close(), or by itself once `total` bytes were
    written. The Reader still gets the remaining bytes, then empty spans with
    eof() == true. Writing past `total` is BUFFER_OVERFLOW.
  - Destroying the Writer before either of these means that the producer gave
    up: after the remaining bytes, the Reader gets BUFFER_UNDERFLOW.
    eof() stays false then, as after abort(), so a loop on it sees the error.
  - Destroying the Reader wakes a waiting Writer at once, and the Writer gets
    CLOSED from then on. Bytes committed before that still report success.
    After a failed or partial read, destroy the Reader: the FIFO does not
    look for the start of the next record.
  - abort() wakes both ends, which fail with CLOSED.

  peek() returns as soon as one byte is there, and a span also ends where the
  buffer wraps. Consume short spans as they come, as writeRect() does. Code
  that peeks again until a whole record is visible, such as
  frame::FrameReader, can wait forever on the same short span.

  `timeout_ms` limits one wait without progress, not the whole stream. An
  expired wait in peek() or reserve() is TIMEOUT_ERROR and changes nothing,
  so that call may be repeated. runtime::Event sets the precision: FreeRTOS
  may wait up to two ticks longer, and refuses times too long for its tick
  type with UNSUPPORTED.
  Zero means "do not wait". TIMEOUT_FOREVER is refused, as is an empty
  buffer: every operation then fails with INVALID_ARGUMENT.

  Task context only. Each end belongs to one task at a time. Destroy both
  ends, and join the task that held the other one, before the FIFO or its
  buffer goes away. Without a second task nothing can end a wait, so on
  targets without an RTOS the wait fails at once; write a Source that makes
  its bytes in peek() there.

  The Reader's user may hold a lock or a bus while it waits. The producer
  must not need that same resource, or both wait until the timeout.
 */
class WaitingFIFO {
public:
    /// `total` for a stream that only Writer::close() ends. Such a stream is
    /// not counted, so it may carry more bytes than size_t can hold.
    static constexpr size_t kUnlimited = SIZE_MAX;

    /// `total` is the length of each stream in bytes.
    WaitingFIFO(uint8_t* buf, size_t capacity, uint32_t timeout_ms, size_t total = kUnlimited)
        : _buf{buf}, _capacity{capacity}, _timeout_ms{timeout_ms}, _total{total}
    {
    }

    WaitingFIFO(const WaitingFIFO&)            = delete;
    WaitingFIFO& operator=(const WaitingFIFO&) = delete;

    class Reader final : public Source {
    public:
        ~Reader() override
        {
            if (_attached) {
                _owner.closeReader();
            }
        }
        Reader(const Reader&)            = delete;
        Reader& operator=(const Reader&) = delete;

        /// Waits while the FIFO is empty. An empty span means end of stream.
        result_t<ConstDataSpan> peek(size_t max_len) override
        {
            if (!_attached) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            return _owner.peek(max_len);
        }

        /// Does not wait. More than the buffered bytes is INVALID_ARGUMENT.
        result_t<void> advance(size_t n) override
        {
            if (!_attached) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            return _owner.advance(n);
        }

        bool eof() const override
        {
            return _attached && _owner.drained();
        }

        bool closed() const override
        {
            return _attached && _owner.endedNormally();
        }

    private:
        friend class WaitingFIFO;
        Reader(WaitingFIFO& owner, bool attached) : _owner{owner}, _attached{attached}
        {
        }
        size_t readyBytes(size_t max_len) override
        {
            return _attached ? _owner.readyBytes(max_len) : max_len;
        }

        WaitingFIFO& _owner;
        const bool _attached;
    };

    class Writer final : public Sink {
    public:
        ~Writer() override
        {
            if (_attached) {
                _owner.releaseWriter();
            }
        }
        Writer(const Writer&)            = delete;
        Writer& operator=(const Writer&) = delete;

        /// Copy all `len` bytes in, waiting for space as needed. After an
        /// error a prefix of unknown length may already have been handed over:
        /// do not repeat the call, even after TIMEOUT_ERROR. Let the Writer go
        /// without close() instead. reserve() and commit() can be resumed.
        /// `len` == 0 does nothing and always succeeds.
        result_t<void> write(const void* data, size_t len)
        {
            const auto* from = static_cast<const uint8_t*>(data);
            while (len != 0u) {
                auto space = reserve(len);
                if (!space.has_value()) {
                    return make_unexpected(space.error());
                }
                const size_t n = space->size;
                std::memcpy(space->data, from, n);
                auto committed = commit(n);
                if (!committed.has_value()) {
                    return committed;
                }
                from += n;
                len -= n;
            }
            return {};
        }

        /// End the stream here. Not needed once `total` bytes were written.
        void close()
        {
            if (_attached) {
                _owner.closeWriter();
            }
        }

        /// Waits while the FIFO is full. Never returns an empty span.
        result_t<DataSpan> reserve(size_t max_len) override
        {
            if (!_attached) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            return _owner.reserve(max_len);
        }

        /// All or nothing. CLOSED if the stream ended after reserve().
        result_t<void> commit(size_t n) override
        {
            if (!_attached) {
                return make_unexpected(error::error_t::INVALID_STATE);
            }
            return _owner.commit(n);
        }

        bool closed() const override
        {
            return !_attached || _owner.writeRefused();
        }

    private:
        friend class WaitingFIFO;
        Writer(WaitingFIFO& owner, bool attached) : _owner{owner}, _attached{attached}
        {
        }

        WaitingFIFO& _owner;
        const bool _attached;
    };

    /// Take the producer end of the current stream.
    Writer writer()
    {
        return Writer{*this, take(_writer)};
    }

    /// Take the consumer end. Keep it for the whole stream, not per record.
    Reader reader()
    {
        return Reader{*this, take(_reader)};
    }

    /// Fail both ends of the current stream. Any task may call this.
    void abort()
    {
        {
            runtime::MutexGuard lock{_mutex};
            if (_writer == End::Free && _reader == End::Free) {
                return;
            }
            _aborted = true;
        }
        _readable.notify();
        _writable.notify();
    }

private:
    enum class End : uint8_t { Free, Taken, Gone };

    bool take(End& end)
    {
        runtime::MutexGuard lock{_mutex};
        if (end != End::Free) {
            return false;
        }
        end = End::Taken;
        return true;
    }

    bool usable() const
    {
        return _buf != nullptr && _capacity != 0u && _timeout_ms != types::TIMEOUT_FOREVER;
    }

    // Block until `ready()` is true; it runs under _mutex. The lock is free
    // while waiting. Events may carry a stale notification, so every wake
    // re-checks, and only the original deadline counts.
    template <typename Ready>
    result_t<void> waitUntil(runtime::Event& event, bool& waiting, Ready ready)
    {
        const uint32_t start = runtime::millis();
        uint32_t left        = _timeout_ms;
        bool expired         = false;
        error::error_t why   = error::error_t::TIMEOUT_ERROR;
        for (;;) {
            {
                runtime::MutexGuard lock{_mutex};
                waiting = false;
                if (ready()) {
                    return {};
                }
                if (expired || left == 0u) {
                    return make_unexpected(why);
                }
                waiting = true;
            }
            auto woke = event.wait(left);
            if (!woke.has_value()) {
                // One more look: the other end may have moved just now.
                expired = true;
                why     = woke.error();
                continue;
            }
            const uint32_t elapsed = runtime::millis() - start;
            left                   = (elapsed < _timeout_ms) ? _timeout_ms - elapsed : 0u;
        }
    }

    // Zero only while peek() would wait; it answers at once after the end of
    // the stream or an error.
    size_t readyBytes(size_t max_len)
    {
        if (!usable()) {
            return max_len;
        }
        runtime::MutexGuard lock{_mutex};
        return noMoreBytesLocked() ? max_len : std::min(max_len, _buffered);
    }

    result_t<ConstDataSpan> peek(size_t max_len)
    {
        if (!usable()) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        ConstDataSpan span;
        bool aborted = false;
        bool cut     = false;
        auto waited  = waitUntil(_readable, _reader_waiting, [&] {
            aborted = _aborted;
            cut     = _cut;
            span    = ConstDataSpan{_buf + _tail, std::min({_buffered, _capacity - _tail, max_len})};
            return _buffered != 0u || noMoreBytesLocked();
        });
        if (!waited.has_value()) {
            return make_unexpected(waited.error());
        }
        if (aborted) {
            return make_unexpected(error::error_t::CLOSED);
        }
        if (cut && span.empty()) {
            return make_unexpected(error::error_t::BUFFER_UNDERFLOW);
        }
        return span;
    }

    result_t<void> advance(size_t n)
    {
        if (!usable()) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        bool wake = false;
        {
            runtime::MutexGuard lock{_mutex};
            if (_aborted) {
                return make_unexpected(error::error_t::CLOSED);
            }
            if (n > _buffered) {
                return make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            if (n == 0u) {
                return {};
            }
            _tail = wrap(_tail, n);
            _buffered -= n;
            wake            = _writer_waiting;
            _writer_waiting = false;
        }
        if (wake) {
            _writable.notify();
        }
        return {};
    }

    result_t<DataSpan> reserve(size_t max_len)
    {
        if (!usable()) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        DataSpan span;
        auto refusal = error::error_t::OK;
        auto waited  = waitUntil(_writable, _writer_waiting, [&] {
            refusal   = refusalLocked();
            _reserved = 0u;
            if (refusal != error::error_t::OK) {
                return true;
            }
            _reserved = std::min({_capacity - _buffered, _capacity - _head, _left, max_len});
            span      = DataSpan{_buf + _head, _reserved};
            return _buffered != _capacity;
        });
        if (!waited.has_value()) {
            return make_unexpected(waited.error());
        }
        if (refusal != error::error_t::OK) {
            return make_unexpected(refusal);
        }
        return span;
    }

    result_t<void> commit(size_t n)
    {
        if (!usable()) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        bool wake = false;
        {
            runtime::MutexGuard lock{_mutex};
            const size_t reserved = _reserved;
            _reserved             = 0u;
            const auto refusal    = refusalLocked();
            if (refusal != error::error_t::OK) {
                return make_unexpected(refusal);
            }
            if (n > reserved) {
                return make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
            if (n == 0u) {
                return {};
            }
            _head = wrap(_head, n);
            _buffered += n;
            if (_total != kUnlimited) {
                _left -= n;
            }
            wake            = _reader_waiting;
            _reader_waiting = false;
        }
        if (wake) {
            _readable.notify();
        }
        return {};
    }

    void closeWriter()
    {
        {
            runtime::MutexGuard lock{_mutex};
            _closed = true;
        }
        _readable.notify();
    }

    void releaseWriter()
    {
        {
            runtime::MutexGuard lock{_mutex};
            _cut    = !endedLocked();
            _writer = End::Gone;
            restartIfBothGone();
        }
        _readable.notify();
    }

    void closeReader()
    {
        {
            runtime::MutexGuard lock{_mutex};
            _reader = End::Gone;
            restartIfBothGone();
        }
        _writable.notify();
    }

    void restartIfBothGone()
    {
        if (_writer != End::Gone || _reader != End::Gone) {
            return;
        }
        _writer = _reader = End::Free;
        _head = _tail = _buffered = _reserved = 0u;
        _left                                 = _total;
        _closed = _cut = _aborted = false;
        _reader_waiting = _writer_waiting = false;
    }

    // The stream reached its intended end.
    bool endedLocked() const
    {
        return _closed || _left == 0u;
    }

    bool noMoreBytesLocked() const
    {
        return _aborted || _cut || endedLocked();
    }

    // Why the Writer cannot add bytes, or OK.
    error::error_t refusalLocked() const
    {
        if (_aborted || _reader == End::Gone) {
            return error::error_t::CLOSED;
        }
        if (_left == 0u) {
            return error::error_t::BUFFER_OVERFLOW;
        }
        return _closed ? error::error_t::CLOSED : error::error_t::OK;
    }

    bool writeRefused()
    {
        runtime::MutexGuard lock{_mutex};
        return refusalLocked() != error::error_t::OK;
    }

    bool endedNormally()
    {
        runtime::MutexGuard lock{_mutex};
        return !_aborted && endedLocked();
    }

    bool drained()
    {
        runtime::MutexGuard lock{_mutex};
        return !_aborted && endedLocked() && _buffered == 0u;
    }

    // `pos + n` without overflow; n <= _capacity.
    size_t wrap(size_t pos, size_t n) const
    {
        const size_t to_end = _capacity - pos;
        return (n < to_end) ? pos + n : n - to_end;
    }

    uint8_t* const _buf;
    const size_t _capacity;
    const uint32_t _timeout_ms;
    const size_t _total;

    // Everything below is guarded by _mutex. The bytes themselves are not:
    // the Writer owns the reserved range and the Reader the buffered one.
    runtime::Mutex _mutex;
    size_t _head         = 0;
    size_t _tail         = 0;
    size_t _buffered     = 0;
    size_t _reserved     = 0;
    size_t _left         = _total;  // Stays kUnlimited when not counted.
    End _writer          = End::Free;
    End _reader          = End::Free;
    bool _closed         = false;
    bool _cut            = false;
    bool _aborted        = false;
    bool _reader_waiting = false;
    bool _writer_waiting = false;

    runtime::Event _readable;
    runtime::Event _writable;
};

}  // namespace lhal::v2::data

#endif  // LHAL_DATA_WAITING_FIFO_HPP_
