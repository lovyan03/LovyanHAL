// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_
#define LHAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_

#include "../assert.hpp"
#include "../data/block.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::remote::detail {

// The mux receive queue can refill after it reports EOF. The request's
// declared length and explicit closure define this source's lifetime.
// The queue must outlive this wrapper, which is its sole consumer.
class StreamReceiveSource final : public data::Source {
public:
    StreamReceiveSource(data::BlockSource& source, size_t length) : _source{&source}, _remaining{length}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t count = std::min(max_len, _remaining);
        if (count == 0) {
            return data::ConstDataSpan{};
        }
        return _source->peek(count);
    }

    result_t<void> advance(size_t count) override
    {
        // The SPI backend advances exactly what it peeked and staged. An
        // overshoot cannot reserve a skip against future Data frames.
        const size_t step = std::min({count, _remaining, _source->totalBuffered()});
        auto result       = _source->advance(step);
        if (result.has_value()) {
            _remaining -= step;
            _consumed += step;
        }
        return result;
    }

    bool eof() const override
    {
        return _remaining == 0;
    }

    bool closed() const override
    {
        return _closed || _remaining == 0;
    }

    // Graceful close retains buffered bytes. Cancellation drains only DMA
    // already submitted by excluding bytes still owned by the mux queue.
    // Discarding the queue afterwards keeps the bytes on loan, so they stay
    // valid until the backend releases or detaches the lease.
    void close(bool drain_buffered = true)
    {
        _remaining = drain_buffered ? std::min(_remaining, _source->totalBuffered()) : 0;
        _closed    = true;
    }

    size_t consumed() const
    {
        return _consumed;
    }

    //! Bytes handed to the backend: consumed, or queued for DMA and not
    //! yet released. A copy consumes bytes when it stages them, while DMA
    //! commits them only when the descriptor comes back. Watching this
    //! instead of consumed() makes both paths report progress at the same
    //! point, when the bytes leave the queue.
    size_t handedOver() const
    {
        return _consumed + _on_loan;
    }

private:
    bool awaitsRefill() const override
    {
        return !closed();
    }

    data::detail::DmaLease acquireDmaLease(size_t max_len) override
    {
        if (_source == nullptr || max_len == 0 || _remaining == 0) {
            return {};
        }
        const size_t capped = max_len < _remaining ? max_len : _remaining;
        auto lease          = data::detail::SourceZeroCopy::acquireDmaLease(*_source, capped);
        if (lease.len == 0 || lease.len > _remaining) {
            if (lease.len != 0) {
                data::detail::SourceZeroCopy::releaseDmaLease(*_source, lease, false);
            }
            return {};
        }
        _remaining -= lease.len;
        _on_loan += lease.len;
        return lease;
    }

    void releaseDmaLease(data::detail::DmaLease lease, bool committed) override
    {
        if (_source == nullptr || lease.len == 0) {
            return;
        }
        data::detail::SourceZeroCopy::releaseDmaLease(*_source, lease, committed);
        _on_loan -= std::min(_on_loan, lease.len);
        if (committed) {
            _consumed += lease.len;
        } else if (_remaining <= SIZE_MAX - lease.len) {
            _remaining += lease.len;
        }
    }

    // The detached bytes were never consumed; they leave with the failed
    // transfer.
    data::detail::DetachedDmaStorage detachDmaLease(data::detail::DmaLease lease) override
    {
        if (_source == nullptr) {
            return {};
        }
        _on_loan -= std::min(_on_loan, lease.len);
        return data::detail::SourceZeroCopy::detachDmaLease(*_source, lease);
    }

    data::BlockSource* _source;
    size_t _remaining;
    size_t _consumed = 0;
    size_t _on_loan  = 0;
    bool _closed     = false;
};

}  // namespace lhal::v2::remote::detail

#endif  // LHAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_
