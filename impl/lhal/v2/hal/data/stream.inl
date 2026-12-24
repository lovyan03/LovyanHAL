// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_DATA_STREAM_INL_
#define LHAL_HAL_V2_DATA_STREAM_INL_

#include "lhal/v2/hal/data/stream.hpp"

namespace lhal::v2::data {

lhal::v2::result_t<size_t> readUntil(StreamReader& reader, uint8_t delim, DataSpan dst)
{
    if (dst.data == nullptr || dst.size == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    size_t total = 0;
    while (total < dst.size) {
        uint8_t b = 0;
        auto r    = reader.read(DataSpan{&b, 1});
        if (!r.has_value()) {
            return lhal::v2::make_unexpected(r.error());
        }
        if (r.value() > 1) {
            LHAL_ASSERT(false, "StreamReader returned more bytes than requested");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        if (r.value() == 0) {
            break;  // the reader's timeout expired: a partial read is normal
        }
        dst.data[total++] = b;
        if (b == delim) {
            break;
        }
    }
    return total;
}

StreamSource::StreamSource(StreamReader& reader, DataSpan scratch) : _reader{&reader}, _scratch{scratch}
{
}

StreamSource::StreamSource(StreamReader* reader, DataSpan scratch) : _reader{reader}, _scratch{scratch}
{
}

lhal::v2::result_t<ConstDataSpan> StreamSource::peek(size_t max_len)
{
    if (_faulted) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    if (_reader == nullptr) {
        return ConstDataSpan{};
    }
    if (_scratch.data == nullptr || _scratch.size == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    // A pending skip means the buffer is empty and the cursor sits
    // beyond data that has not arrived yet; it must be consumed
    // before any byte can be exposed.
    if (_pending_skip > 0) {
        auto drained = drainSkip(true);
        if (!drained.has_value()) {
            return lhal::v2::make_unexpected(drained.error());
        }
        if (_pending_skip > 0) {
            return ConstDataSpan{};
        }
    }
    // Compaction only ever runs right after `advance` consumed a
    // prefix, so the bytes a previous `peek` lent out are gone and
    // the monotonic-prefix guarantee is preserved.
    if (_head > 0) {
        ::memmove(_scratch.data, _scratch.data + _head, _filled - _head);
        _filled -= _head;
        _head = 0;
    }
    // Top up whenever the request is not yet satisfied: one blocking
    // read, bounded by the reader's own timeout policy. After the
    // timeout the caller gets whatever did arrive (a short peek);
    // a still-empty buffer returns an empty successful span (idle,
    // not an error). Callers that must not block check
    // `readableBytes()` first.
    const size_t want = std::min(max_len, _scratch.size);
    if (want > buffered() && _filled < _scratch.size) {
        // Ask for the missing bytes plus whatever has already arrived, never
        // for the whole free scratch: a reader that collects until its
        // request is filled (UART) would otherwise hold complete frames back
        // while a steady stream fills the buffer. `_head` is 0 here, so the
        // missing part always fits. A count of zero while bytes have
        // arrived is not harmless: this read then asks only for the
        // missing bytes, so throttling happens (see the contract in
        // stream.hpp). A failed count is treated as zero here; a real
        // stream error is reported by the read itself.
        const size_t missing  = want - buffered();
        auto readable         = _reader->readableBytes();
        const size_t arrived  = readable.has_value() ? readable.value() : size_t{0};
        const size_t capacity = std::min(_scratch.size - _filled, std::max(missing, arrived));
        auto got              = _reader->read(DataSpan{_scratch.data + _filled, capacity});
        if (!got.has_value()) {
            return lhal::v2::make_unexpected(got.error());
        }
        if (got.value() > capacity) {
            _faulted = true;
            LHAL_ASSERT(false, "StreamReader returned more bytes than requested");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        _filled += got.value();
    }
    if (buffered() == 0) {
        return ConstDataSpan{};
    }
    return ConstDataSpan{_scratch.data, std::min(buffered(), max_len)};
}

lhal::v2::result_t<void> StreamSource::advance(size_t N)
{
    if (_faulted) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    if (_reader == nullptr) {
        return {};
    }
    const size_t take = std::min(N, buffered());
    // The skip reservation is capped at SIZE_MAX total: an unchecked
    // `_pending_skip += N - take` would wrap and silently expose bytes the
    // caller asked to discard. Reject before mutating any cursor so the
    // failed call is a no-op (spec/design/data_io.md §Source).
    if (N - take > SIZE_MAX - _pending_skip) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    _head += take;
    if (_head == _filled) {
        _head = _filled = 0;
    }
    if (N > take) {
        _pending_skip += N - take;
    }
    if (_pending_skip > 0) {
        return drainSkip(false);
    }
    return {};
}

size_t StreamSource::readyBytes(size_t max_len)
{
    if (_faulted || _reader == nullptr) {
        return max_len;  // peek() answers at once
    }
    if (_pending_skip > 0) {
        return 0;
    }
    const size_t limit = std::min(max_len, _scratch.size);
    if (buffered() >= limit) {
        return limit;
    }
    auto readable = _reader->readableBytes();
    // A failed count is left for the next read to report.
    return readable.has_value() ? std::min(limit, buffered() + std::min(limit, readable.value())) : buffered();
}

bool StreamSource::eof() const
{
    return _reader == nullptr;
}

size_t StreamSource::buffered(void) const
{
    return _filled - _head;
}

size_t StreamSource::pendingSkip(void) const
{
    return _pending_skip;
}

void StreamSource::discardBuffered(void)
{
    _head = _filled = 0;
    _pending_skip   = 0;
}

lhal::v2::result_t<void> StreamSource::drainSkip(bool blocking)
{
    if (_faulted) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    while (_pending_skip > 0) {
        size_t want = std::min(_pending_skip, _scratch.size);
        if (!blocking) {
            auto avail = _reader->readableBytes();
            if (!avail.has_value()) {
                return lhal::v2::make_unexpected(avail.error());
            }
            want = std::min(want, avail.value());
            if (want == 0) {
                return {};
            }
        }
        auto got = _reader->read(DataSpan{_scratch.data, want});
        if (!got.has_value()) {
            return lhal::v2::make_unexpected(got.error());
        }
        if (got.value() > want) {
            _faulted = true;
            LHAL_ASSERT(false, "StreamReader returned more bytes than requested");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        if (got.value() == 0) {
            return {};
        }
        _pending_skip -= got.value();
    }
    return {};
}

StreamSink::StreamSink(StreamWriter& writer, DataSpan scratch) : _writer{&writer}, _scratch{scratch}
{
}

StreamSink::StreamSink(StreamWriter* writer, DataSpan scratch) : _writer{writer}, _scratch{scratch}
{
}

lhal::v2::result_t<DataSpan> StreamSink::reserve(size_t max_len)
{
    if (_faulted) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    if (_writer == nullptr) {
        return DataSpan{};
    }
    if (_scratch.data == nullptr || _scratch.size == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    return DataSpan{_scratch.data, std::min(max_len, _scratch.size)};
}

lhal::v2::result_t<void> StreamSink::commit(size_t N)
{
    // Reset first so the early-error returns below can never leave a stale
    // accepted count from a previous commit() for callers that consult
    // partialCommitAccepted() after ANY failing commit.
    _last_accepted = 0;
    if (_faulted) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    if (_writer == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::CLOSED);
    }
    if (N > _scratch.size) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::BUFFER_OVERFLOW);
    }
    if (N == 0) {
        _last_accepted = 0;
        return {};
    }
    auto wrote = _writer->write(ConstDataSpan{_scratch.data, N});
    if (!wrote.has_value()) {
        const size_t accepted = _writer->partialWriteAccepted();
        if (accepted > N) {
            _faulted = true;
            LHAL_ASSERT(false, "StreamWriter partial count exceeds the offered byte count");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        _last_accepted = accepted;
        return lhal::v2::make_unexpected(wrote.error());
    }
    if (wrote.value() > N) {
        _faulted = true;
        LHAL_ASSERT(false, "StreamWriter returned more bytes than offered");
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
    _last_accepted = wrote.value();
    if (wrote.value() != N) {
        // A short write's dominant cause is the writer's own write
        // timeout — classify it as TIMEOUT_ERROR (retryable), symmetric
        // with the read side, instead of a fatal-looking IO_ERROR.
        // The accepted prefix is recorded in _last_accepted (readable
        // via partialCommitAccepted()) so a caller pumping bytes from
        // an upstream Source can advance by that prefix instead of
        // resending it (0) or silently dropping the remainder (N).
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::TIMEOUT_ERROR);
    }
    return {};
}

bool StreamSink::closed() const
{
    return _writer == nullptr;
}

}  // namespace lhal::v2::data

#endif  // LHAL_HAL_V2_DATA_STREAM_INL_
