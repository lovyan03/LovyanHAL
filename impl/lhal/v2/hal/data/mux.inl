// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_DATA_MUX_INL_
#define LHAL_HAL_V2_DATA_MUX_INL_

#include "lhal/v2/hal/data/mux.hpp"

#include <algorithm>

namespace lhal::v2::data {

MuxFrameEncoder::MuxFrameEncoder() : MuxFrameEncoder{memory::defaultAllocator()}
{
}

// The output queue is read only through BlockSource itself, so a DMA
// transport may send its frames in place.
MuxFrameEncoder::MuxFrameEncoder(memory::Allocator& alloc) : _output{alloc, BlockSource::DmaLending::On}, _alloc{&alloc}
{
}

bool MuxFrameEncoder::attach(uint8_t stream_id, Source& src)
{
    if (stream_id >= kMaxStreams) {
        return false;
    }
    _streams[stream_id].source     = &src;
    _peer_stream_queued[stream_id] = 0;
    return true;
}

void MuxFrameEncoder::detach(uint8_t stream_id)
{
    if (stream_id < kMaxStreams) {
        _streams[stream_id].source     = nullptr;
        _peer_stream_queued[stream_id] = 0;
    }
}

Source* MuxFrameEncoder::stream(uint8_t stream_id) const
{
    if (stream_id < kMaxStreams) {
        return _streams[stream_id].source;
    }
    return nullptr;
}

void MuxFrameEncoder::updateRemoteCredit(uint8_t blocks)
{
    _remote_credit = blocks;
    _credit_gated  = true;
    _peer_uses_ack = false;
}

void MuxFrameEncoder::updateRemoteCredit(uint8_t free_blocks, uint16_t consumed_ack)
{
    // Both differences below are taken modulo 2^16 and read as negative from
    // 0x8000 up, which keeps them exact across a 0xFFFF -> 0x0000 wrap while
    // fewer than 2^15 frames are in flight. 0x8000 itself counts as negative:
    // read as positive, a peer count that restarts from exactly half the
    // range away would hold the grant at zero.
    if (_has_ack_base && static_cast<uint16_t>(consumed_ack - _last_ack) >= 0x8000u) {
        // On an ordered wire the peer's count never goes backwards; it did, so
        // the peer restarted counting. Without this a count that restarts
        // below the old one reads as a large in-flight count and holds the
        // grant at zero, and no further Credit comes while nothing is sent.
        _has_ack_base     = false;
        _anchor_at_resync = false;
    }
    _last_ack = consumed_ack;
    if (!_has_ack_base) {
        // The peer's count may include frames of an earlier connection, so it
        // is anchored to this encoder's count instead of being used as is.
        // After a resync that held pump() (_anchor_at_resync), the anchor is
        // the sent count at that point: only writeFrame() Data can have been
        // queued since, and it is in flight below. Otherwise (first Credit of
        // an encoder that sent ungated, or a peer restart) it is the current
        // count, with nothing in flight: this report may already include
        // every frame sent so far, and anchoring them as unconsumed would
        // hold a grant that no later report could release.
        // Frames taken as consumed but still in flight make the estimate run
        // ahead of the peer by that many until it would pass
        // _data_frames_sent, where the re-anchor below takes over.
        const uint16_t anchor = _anchor_at_resync ? _sent_at_resync : _data_frames_sent;
        _ack_base             = static_cast<uint16_t>(consumed_ack - anchor);
        _has_ack_base         = true;
        _anchor_at_resync     = false;
    }
    const uint16_t peer_consumed = static_cast<uint16_t>(consumed_ack - _ack_base);
    uint16_t in_flight           = static_cast<uint16_t>(_data_frames_sent - peer_consumed);
    if (in_flight >= 0x8000u) {
        // The peer reports more frames consumed than were sent: it restarted
        // its count, or the base was anchored with frames in flight. Re-anchor
        // on this report rather than keep a negative in-flight count, which
        // would read as a huge one and hold the grant at zero for good.
        _ack_base = static_cast<uint16_t>(consumed_ack - _data_frames_sent);
        in_flight = 0;
    }
    _remote_credit = free_blocks > in_flight ? static_cast<uint8_t>(free_blocks - in_flight) : uint8_t{0};
    _credit_gated  = true;
    _peer_uses_ack = true;
}

void MuxFrameEncoder::updatePeerStreamQueued(const uint8_t* stream_ids, const uint8_t* queued, size_t count)
{
    const bool has_depths = stream_ids != nullptr && queued != nullptr && count > 0 && count <= kMaxStreams;
    // A stream omitted from a depth report may be discarding data. Give
    // ready streams with a reported depth the first chance to use credit.
    for (auto& depth : _peer_stream_queued) {
        depth = has_depths ? 0xFFFFu : 0u;
    }
    if (!has_depths) return;
    for (size_t i = 0; i < count; ++i) {
        if (stream_ids[i] < kMaxStreams) {
            _peer_stream_queued[stream_ids[i]] = queued[i];
        }
    }
}

void MuxFrameEncoder::resyncRemoteCredit()
{
    _has_ack_base = false;
    // Hold Data until the anchoring Credit arrives: a frame queued now would
    // be anchored as consumed and granted a second time. Only a peer known to
    // send acknowledged Credit is held. An encoder that has never seen a
    // Credit stays ungated, so a peer that sends none is not stalled; and a
    // peer that sends the older form readvertises only when its own state
    // changes, so its last grant is kept rather than dropped to a zero that
    // nothing would lift.
    if (_credit_gated && _peer_uses_ack) {
        _remote_credit    = 0;
        _sent_at_resync   = _data_frames_sent;
        _anchor_at_resync = true;
    } else {
        _anchor_at_resync = false;
    }
}

void MuxFrameEncoder::countDataFrameSent()
{
    // Every Data frame takes one receive slot at the peer whichever path
    // queued it, so writeFrame() Data is counted too: leaving it out would
    // make the peer's consumed count run ahead of this one.
    _data_frames_sent = static_cast<uint16_t>(_data_frames_sent + 1u);
    if (_credit_gated && _remote_credit > 0) {
        --_remote_credit;
    }
}

uint8_t MuxFrameEncoder::remoteCredit() const
{
    return _remote_credit;
}

bool MuxFrameEncoder::creditGated() const
{
    return _credit_gated;
}

memory::Allocator* MuxFrameEncoder::allocator() const
{
    return _alloc;
}

lhal::v2::result_t<size_t> MuxFrameEncoder::pump()
{
    if (_alloc == nullptr) {
        return size_t{0};
    }
    // Drain attached sources until credit, allocation, or data runs out.
    // Pick the ready stream with the lowest estimated peer receive queue depth
    // (ties broken round-robin from _rr_cursor), so a near-underrun stream
    // (e.g. I2S audio) naturally preempts a bulk stream (e.g. SPI LCD) until
    // its peer queue builds backpressure.
    size_t frames = 0;
    for (;;) {
        if (_credit_gated && _remote_credit == 0) {
            return frames;
        }
        // buildDataFrame() consumes the source, so make sure the output
        // queue can take the block *before* building — a post-build
        // addBlock failure would silently drop consumed payload.
        // Reserve 2 output slots for control frames (Request/Ping/Credit)
        // so concurrent RPCs can interleave immediately between Data
        // packets without stalling behind a saturated stream.
        if (!detail::hasMuxOutputRoom(_output)) {
            return frames;
        }

        uint8_t chosen      = kMaxStreams;
        uint16_t best_depth = 0xFFFFu;
        for (uint8_t step = 0; step < kMaxStreams; ++step) {
            const uint8_t i = static_cast<uint8_t>((_rr_cursor + step) % kMaxStreams);
            auto* src       = _streams[i].source;
            if (src == nullptr || src->eof()) {
                continue;
            }
            // Skip open-but-idle sources before spending credit checks or a
            // Temp block on them: pre-peek is safe (peek is idempotent and
            // borrows only until buildDataFrame's own peek replaces it), and
            // it stops a per-pump allocate/free churn on every idle stream.
            auto peeked = src->peek(1);
            if (!peeked.has_value()) {
                return lhal::v2::make_unexpected(peeked.error());
            }
            if (peeked->size == 0) {
                continue;
            }
            if (chosen >= kMaxStreams || _peer_stream_queued[i] < best_depth) {
                best_depth = _peer_stream_queued[i];
                chosen     = i;
            }
        }
        if (chosen >= kMaxStreams) {
            return frames;
        }
        auto* block = static_cast<uint8_t*>(_alloc->allocate(frame::kMaxFrameSize, memory::usage_t::Temp));
        if (block == nullptr) {
            return frames;
        }
        auto frame_size = frame::buildDataFrame(block, chosen, *_streams[chosen].source);
        if (!frame_size.has_value()) {
            _alloc->deallocate(block);
            return lhal::v2::make_unexpected(frame_size.error());
        }
        if (frame_size.value() == 0) {
            _alloc->deallocate(block);
            return frames;
        }
        if (!_output.addBlock(block, frame_size.value())) {
            _alloc->deallocate(block);
            return frames;
        }
        ++frames;
        if (_peer_stream_queued[chosen] < 0xFFFFu) {
            ++_peer_stream_queued[chosen];
        }
        _rr_cursor = static_cast<uint8_t>((chosen + 1u) % kMaxStreams);
        countDataFrameSent();
    }
}

lhal::v2::result_t<void> MuxFrameEncoder::writeFrame(frame::Kind kind, uint8_t b3, ConstDataSpan payload)
{
    if (_alloc == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
    }
    auto* block = static_cast<uint8_t*>(_alloc->allocate(frame::kMaxFrameSize, memory::usage_t::Temp));
    if (block == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    auto encoded = frame::encodeChecked({block, frame::kMaxFrameSize}, kind, b3, payload);
    if (!encoded.has_value()) {
        _alloc->deallocate(block);
        return lhal::v2::make_unexpected(encoded.error());
    }
    if (!_output.addBlock(block, encoded.value())) {
        _alloc->deallocate(block);
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    if (kind == frame::Kind::Data) {
        countDataFrameSent();
    }
    return {};
}

lhal::v2::result_t<void> MuxFrameEncoder::writeFrameWithOptionalPrefix(frame::Kind prefix_kind, uint8_t prefix_b3,
                                                                       ConstDataSpan prefix_payload,
                                                                       frame::Kind required_kind, uint8_t required_b3,
                                                                       ConstDataSpan required_payload,
                                                                       bool* prefix_written)
{
    if (prefix_written != nullptr) {
        *prefix_written = false;
    }
    if (_alloc == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
    }
    if (_output.blockCount() >= BlockSource::kMaxBlocks) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }

    // Reserve the required frame's memory before attempting the optional
    // prefix. This is the response-priority boundary under allocator pressure.
    auto* required_block = static_cast<uint8_t*>(_alloc->allocate(frame::kMaxFrameSize, memory::usage_t::Temp));
    if (required_block == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    auto required_encoded =
        frame::encodeChecked({required_block, frame::kMaxFrameSize}, required_kind, required_b3, required_payload);
    if (!required_encoded.has_value()) {
        _alloc->deallocate(required_block);
        return lhal::v2::make_unexpected(required_encoded.error());
    }

    if (_output.blockCount() + 1 < BlockSource::kMaxBlocks) {
        auto* prefix_block = static_cast<uint8_t*>(_alloc->allocate(frame::kMaxFrameSize, memory::usage_t::Temp));
        if (prefix_block != nullptr) {
            auto prefix_encoded =
                frame::encodeChecked({prefix_block, frame::kMaxFrameSize}, prefix_kind, prefix_b3, prefix_payload);
            if (prefix_encoded.has_value() && _output.addBlock(prefix_block, prefix_encoded.value())) {
                if (prefix_kind == frame::Kind::Data) {
                    countDataFrameSent();
                }
                if (prefix_written != nullptr) {
                    *prefix_written = true;
                }
            } else {
                _alloc->deallocate(prefix_block);
            }
        }
    }

    // The capacity check above reserved this queue slot. addBlock can only
    // fail here if its structural contract changes.
    if (!_output.addBlock(required_block, required_encoded.value())) {
        _alloc->deallocate(required_block);
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    if (required_kind == frame::Kind::Data) {
        countDataFrameSent();
    }
    return {};
}

lhal::v2::result_t<void> MuxFrameEncoder::writeDelimiter()
{
    if (_alloc == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
    }
    auto* block = static_cast<uint8_t*>(_alloc->allocate(frame::kMaxFrameSize, memory::usage_t::Temp));
    if (block == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    auto encoded = frame::encodeDelimiter({block, frame::kMaxFrameSize});
    if (!encoded.has_value()) {
        _alloc->deallocate(block);
        return lhal::v2::make_unexpected(encoded.error());
    }
    if (!_output.addBlock(block, encoded.value())) {
        _alloc->deallocate(block);
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
    return {};
}

BlockSource& MuxFrameEncoder::output()
{
    return _output;
}

void MuxFrameEncoder::releaseAll()
{
    _output.releaseAll();
    // Dropped queued Data never reaches the peer, and a reused encoder may
    // next face a different peer: re-anchor on the next acknowledged Credit.
    resyncRemoteCredit();
    for (auto& s : _streams) {
        s.source = nullptr;
    }
}

MuxFrameDecoder::MuxFrameDecoder() : MuxFrameDecoder{memory::defaultAllocator()}
{
}

MuxFrameDecoder::MuxFrameDecoder(memory::Allocator& alloc) : _alloc{&alloc}
{
}

void MuxFrameDecoder::setFrameHandler(frame_handler_t fn, void* ctx)
{
    _handler     = fn;
    _handler_ctx = ctx;
}

void MuxFrameDecoder::setStaleDataObserver(stale_data_fn fn, void* ctx)
{
    _stale_data_fn  = fn;
    _stale_data_ctx = ctx;
}

bool MuxFrameDecoder::clearFrameHandler(void* ctx)
{
    if (_handler_ctx != ctx) {
        return false;
    }
    _handler     = nullptr;
    _handler_ctx = nullptr;
    return true;
}

bool MuxFrameDecoder::clearStaleDataObserver(void* ctx)
{
    if (_stale_data_ctx != ctx) {
        return false;
    }
    _stale_data_fn  = nullptr;
    _stale_data_ctx = nullptr;
    return true;
}

Source* MuxFrameDecoder::createStream(uint8_t stream_id, uint8_t* buf, size_t buf_size)
{
    if (stream_id >= kMaxStreams) {
        return nullptr;
    }
    auto& s = _streams[stream_id];
    if (s.active) {
        return s.block_mode ? static_cast<Source*>(s.blocks.get()) : static_cast<Source*>(&s.ring.source());
    }
    s.ring.setBuf(buf, buf_size);
    s.direct_sink = nullptr;
    s.block_mode  = false;
    s.active      = true;
    return &s.ring.source();
}

Source* MuxFrameDecoder::createStream(uint8_t stream_id, size_t buf_size)
{
    if (_alloc == nullptr || stream_id >= kMaxStreams) {
        return nullptr;
    }
    // Decide BEFORE allocating. The raw-buffer overload hands an already
    // active stream its existing Source without adopting the buffer, so
    // allocating first meant overwriting owned_buf with a buffer the ring
    // never used: the previously owned buffer lost its only owner and
    // destroyStream() went on to free the unused new one instead.
    auto& s = _streams[stream_id];
    if (s.active) {
        return s.block_mode ? static_cast<Source*>(s.blocks.get()) : static_cast<Source*>(&s.ring.source());
    }
    auto* buf = static_cast<uint8_t*>(_alloc->allocate(buf_size, memory::usage_t::Persistent));
    if (buf == nullptr) {
        return nullptr;
    }
    auto* src = createStream(stream_id, buf, buf_size);
    if (src != nullptr) {
        s.owned_buf = buf;
    } else {
        _alloc->deallocate(buf);
    }
    return src;
}

Source* MuxFrameDecoder::createBlockStream(uint8_t stream_id)
{
    if (_alloc == nullptr || stream_id >= kMaxStreams) {
        return nullptr;
    }
    auto& s = _streams[stream_id];
    if (s.active) {
        return s.block_mode ? static_cast<Source*>(s.blocks.get()) : static_cast<Source*>(&s.ring.source());
    }
    if (!_alloc->hasTempPool()) {
        return nullptr;
    }
    // Keep the Source address and release counter stable across destroy/recreate.
    if (!s.blocks) {
        s.blocks.reset(new (std::nothrow) BlockSource{*_alloc, BlockSource::DmaLending::On});
        if (!s.blocks) return nullptr;
    }
    s.direct_sink = nullptr;
    s.block_mode  = true;
    s.active      = true;
    return s.blocks.get();
}

void MuxFrameDecoder::discardBlockStream(uint8_t stream_id)
{
    if (stream_id >= kMaxStreams) return;
    auto& s = _streams[stream_id];
    if (!s.active || !s.block_mode) return;
    s.discarding = true;
    s.blocks->releaseAll();
}

void MuxFrameDecoder::destroyStream(uint8_t stream_id)
{
    if (stream_id >= kMaxStreams) {
        return;
    }
    auto& s = _streams[stream_id];
    if (!s.active) {
        return;
    }
    if (s.blocks) s.blocks->releaseAll();
    // Unbind (not just reset) the ring BEFORE freeing its backing buffer:
    // reset() keeps the buffer bound, so a Source/Sink view held across
    // destroyStream() would still look open and could lend out freed
    // memory. Unbound views report eof()/closed() and lend nothing.
    s.ring.setBuf(nullptr, 0);
    if (s.owned_buf != nullptr && _alloc != nullptr) {
        _alloc->deallocate(s.owned_buf);
    }
    s.direct_sink    = nullptr;
    s.owned_buf      = nullptr;
    s.block_mode     = false;
    s.discarding     = false;
    s.active         = false;
    s.partial_offset = 0;
}

bool MuxFrameDecoder::setSink(uint8_t stream_id, Sink& sink)
{
    if (stream_id >= kMaxStreams) {
        return false;
    }
    auto& s = _streams[stream_id];
    if (s.active && s.block_mode) {
        s.blocks->releaseAll();
        s.block_mode = false;
    }
    s.direct_sink = &sink;
    s.active      = true;
    // A new destination invalidates any in-progress resume point for the
    // previous one.
    s.partial_offset = 0;
    return true;
}

void MuxFrameDecoder::clearSink(uint8_t stream_id)
{
    if (stream_id < kMaxStreams) {
        _streams[stream_id].direct_sink    = nullptr;
        _streams[stream_id].partial_offset = 0;
    }
}

Source* MuxFrameDecoder::source(uint8_t stream_id)
{
    if (stream_id >= kMaxStreams || !_streams[stream_id].active) {
        return nullptr;
    }
    auto& s = _streams[stream_id];
    return s.block_mode ? static_cast<Source*>(s.blocks.get()) : static_cast<Source*>(&s.ring.source());
}

memory::Allocator* MuxFrameDecoder::allocator() const
{
    return _alloc;
}

size_t MuxFrameDecoder::blockStreamFreeSlots() const
{
    size_t min_slots = SIZE_MAX;
    for (const auto& s : _streams) {
        if (s.active && s.block_mode && !s.discarding) {
            const size_t remaining = kStreamBlocks - s.blocks->blockCount();
            if (remaining < min_slots) {
                min_slots = remaining;
            }
        }
    }
    return min_slots;
}

size_t MuxFrameDecoder::blockStreamReleasedTotal() const
{
    // Monotonic across stream destroy/recreate: the BlockSource members are
    // retained by their stream slots and never reset their counter.
    size_t total = 0;
    for (const auto& s : _streams) {
        if (s.blocks) total += s.blocks->releasedTotal();
    }
    return total;
}

size_t MuxFrameDecoder::dataFramesConsumedTotal() const
{
    return _data_frames_consumed;
}

size_t MuxFrameDecoder::receiveProgressTotal() const
{
    return _rx_progress;
}

lhal::v2::result_t<size_t> MuxFrameDecoder::pump(Source& wire_in)
{
    size_t count = 0;
    for (size_t iter = 0; iter < kPumpMaxFramesPerCall; ++iter) {
        frame::View view;
        frame::DecodeResult result;
        bool pending = _pending_len != 0;
        // Only the first iteration may wait for the wire.
        const bool may_wait = iter == 0;
        const auto arrived  = [&](size_t len) { return detail::SourceReadiness::readyBytes(wire_in, len) >= len; };
        if (!may_wait && !arrived(1)) {
            break;
        }

        if (pending) {
            auto filled = fillPendingFrame(wire_in, may_wait);
            if (!filled.has_value()) {
                return lhal::v2::make_unexpected(filled.error());
            }
            if (!filled.value()) {
                break;
            }
            if (finishSplitDelimiter(_pending_frame[0])) {
                consumePendingFrame(1);
                _after_zero = false;
                continue;
            }
            result = frame::decode({_pending_frame, _pending_len}, view);
        } else {
            // Look at what is there. Asking for a longest-possible frame up
            // front would sit out a read timeout behind every shorter one.
            const size_t ready = detail::SourceReadiness::readyBytes(wire_in, frame::kMaxFrameSize);
            auto peeked        = wire_in.peek(ready != 0 ? ready : size_t{1});
            if (!peeked.has_value()) {
                return lhal::v2::make_unexpected(peeked.error());
            }
            if (peeked.value().size == 0) {
                break;
            }
            if (finishSplitDelimiter(peeked.value().data[0])) {
                auto advanced = wire_in.advance(1);
                if (!advanced.has_value()) {
                    // Still owed: the retry sees the same 0x55 again.
                    return lhal::v2::make_unexpected(advanced.error());
                }
                _after_zero = false;
                ++_rx_progress;
                continue;
            }
            result = frame::decode(peeked.value(), view);
            // The length byte tells how much is missing, so this takes two
            // rounds at most: the prefix, then the rest of the frame.
            while (result.status == frame::DecodeStatus::NeedMore) {
                const size_t need = frameBytesNeeded(peeked.value());
                if (!may_wait && !arrived(need)) {
                    return count;
                }
                peeked = wire_in.peek(need);
                if (!peeked.has_value()) {
                    return lhal::v2::make_unexpected(peeked.error());
                }
                if (peeked.value().size < need) {
                    break;
                }
                result = frame::decode(peeked.value(), view);
            }
            if (result.status == frame::DecodeStatus::NeedMore) {
                auto begun = beginPendingFrame(wire_in, peeked.value());
                if (!begun.has_value()) {
                    return lhal::v2::make_unexpected(begun.error());
                }
                if (!begun.value()) {
                    break;
                }
                continue;
            }
        }

        switch (result.status) {
            case frame::DecodeStatus::NeedMore:
                return count;
            case frame::DecodeStatus::Padding:
            case frame::DecodeStatus::Delimiter:
                if (pending) {
                    consumePendingFrame(result.consumed);
                } else {
                    auto advanced = wire_in.advance(result.consumed);
                    if (!advanced.has_value()) {
                        return lhal::v2::make_unexpected(advanced.error());
                    }
                    _rx_progress += result.consumed;
                }
                // A zero byte that ended the input may be the first half
                // of a Delimiter whose 0x55 has not arrived yet.
                _after_zero = result.status == frame::DecodeStatus::Padding;
                continue;
            case frame::DecodeStatus::InvalidPrefix:
            case frame::DecodeStatus::InvalidSize:
            case frame::DecodeStatus::InvalidCheck:
                if (pending) {
                    consumePendingFrame(result.consumed);
                } else {
                    auto advanced = wire_in.advance(result.consumed);
                    if (!advanced.has_value()) {
                        return lhal::v2::make_unexpected(advanced.error());
                    }
                    _rx_progress += result.consumed;
                }
                continue;
            case frame::DecodeStatus::Ok:
                break;
        }

        const bool is_data = view.kind == frame::Kind::Data;
        if (is_data) {
            if (!deliverData(view.b3, view.payload)) {
                return count;
            }
        } else if (_handler != nullptr) {
            _handler(_handler_ctx, view);
        }

        if (pending) {
            consumePendingFrame(result.consumed);
        } else {
            auto advanced = wire_in.advance(result.consumed);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
            _rx_progress += result.consumed;
        }
        if (is_data) {
            // Counted only once the frame is fully delivered or dropped and
            // has left the wire: a Sink that took part of it, or a failed
            // advance, retries the same frame next pump(), and the Credit
            // acknowledgement must not count it twice.
            ++_data_frames_consumed;
        }
        ++count;
    }
    return count;
}

lhal::v2::result_t<bool> MuxFrameDecoder::beginPendingFrame(Source& wire_in, ConstDataSpan bytes)
{
    if (bytes.data == nullptr || bytes.size == 0 || bytes.size > sizeof(_pending_frame)) {
        return false;
    }
    ::memcpy(_pending_frame, bytes.data, bytes.size);
    auto advanced = wire_in.advance(bytes.size);
    if (!advanced.has_value()) {
        clearPendingFrame();
        return lhal::v2::make_unexpected(advanced.error());
    }
    _pending_len = bytes.size;
    _rx_progress += bytes.size;
    updatePendingFrameNeed();
    return true;
}

lhal::v2::result_t<bool> MuxFrameDecoder::fillPendingFrame(Source& wire_in, bool may_wait)
{
    updatePendingFrameNeed();
    while (_pending_len < _pending_need) {
        size_t want = _pending_need - _pending_len;
        if (!may_wait) {
            want = detail::SourceReadiness::readyBytes(wire_in, want);
            if (want == 0) {
                return false;
            }
        }
        auto peeked = wire_in.peek(want);
        if (!peeked.has_value()) {
            return lhal::v2::make_unexpected(peeked.error());
        }
        if (peeked.value().size == 0) {
            return false;
        }
        size_t n = peeked.value().size;
        if (n > _pending_need - _pending_len) {
            n = _pending_need - _pending_len;
        }
        ::memcpy(_pending_frame + _pending_len, peeked.value().data, n);
        auto advanced = wire_in.advance(n);
        if (!advanced.has_value()) {
            clearPendingFrame();
            return lhal::v2::make_unexpected(advanced.error());
        }
        _pending_len += n;
        _rx_progress += n;
        updatePendingFrameNeed();
    }
    return true;
}

size_t MuxFrameDecoder::frameBytesNeeded(ConstDataSpan head)
{
    if (head.size == 0) {
        return 1;
    }
    const uint8_t len_byte = head.data[0];
    if (len_byte == 0) {
        return (head.size >= 2 && head.data[1] == static_cast<uint8_t>(frame::Kind::Delimiter)) ? 2 : 1;
    }
    // An oversize LEN is rejected by decode() from the header alone;
    // waiting for a full buffer first would stall every following frame
    // behind bytes that can never complete a valid frame.
    if (head.size < frame::kPrefixSize || len_byte > frame::kMaxLen) {
        return frame::kPrefixSize;
    }
    return std::min(frame::kPrefixSize + static_cast<size_t>(len_byte), frame::kMaxFrameSize);
}

void MuxFrameDecoder::updatePendingFrameNeed()
{
    _pending_need = frameBytesNeeded({_pending_frame, _pending_len});
}

void MuxFrameDecoder::consumePendingFrame(size_t consumed)
{
    if (consumed >= _pending_len) {
        clearPendingFrame();
        return;
    }
    if (consumed == 0) {
        return;
    }
    ::memmove(_pending_frame, _pending_frame + consumed, _pending_len - consumed);
    _pending_len -= consumed;
    updatePendingFrameNeed();
}

void MuxFrameDecoder::clearPendingFrame()
{
    _pending_len  = 0;
    _pending_need = 0;
}

bool MuxFrameDecoder::finishSplitDelimiter(uint8_t first)
{
    if (!_after_zero) {
        return false;
    }
    if (first == static_cast<uint8_t>(frame::Kind::Delimiter)) {
        // The caller clears the flag once it has consumed this byte.
        return true;
    }
    _after_zero = false;
    return false;
}

void MuxFrameDecoder::releaseAll()
{
    clearPendingFrame();
    _after_zero        = false;
    _held_stream_mask  = 0;
    _held_block_active = false;
    for (uint8_t i = 0; i < kMaxStreams; ++i) {
        destroyStream(i);
    }
}

void MuxFrameDecoder::setHeldStreamMask(uint16_t mask, bool block_active)
{
    _held_stream_mask  = mask;
    _held_block_active = block_active;
}

MuxFrameDecoder::~MuxFrameDecoder()
{
    releaseAll();
}

bool MuxFrameDecoder::deliverData(uint8_t stream_id, ConstDataSpan payload)
{
    if (stream_id >= kMaxStreams) {
        return true;
    }
    if (_held_block_active && (_held_stream_mask & (uint16_t{1} << stream_id)) != 0) {
        // The old destination survives until the queued Hello runs.
        return false;
    }
    if (!_streams[stream_id].active) {
        if ((_held_stream_mask & (uint16_t{1} << stream_id)) != 0) {
            // The request that creates this stream has not run yet. The
            // frame is its payload, not stale Data: leave it on the wire.
            return false;
        }
        // A Data frame with nowhere to go: `active` is only set by
        // setSink()/createStream()/createBlockStream(), so this is the
        // normal case for a stream_id that was attached without a Sink
        // (e.g. a tx-only transfer) or never attached at all. It is also
        // what a quarantined tx-only/no-sink stream_id looks like on this
        // path, since quarantineStream() detaches without ever having set a
        // Sink for it. Report it so RemoteSession can treat it as evidence
        // the peer is still producing for that id and keep its insurance
        // timer alive instead of expiring on a fixed deadline.
        if (payload.size > 0 && _stale_data_fn != nullptr) {
            _stale_data_fn(_stale_data_ctx, stream_id);
        }
        return true;
    }
    if (payload.size == 0) {
        return true;
    }
    auto& s = _streams[stream_id];
    if (s.discarding) return true;
    if (s.block_mode) {
        return deliverBlockData(s, payload);
    }
    Sink* dst = s.direct_sink != nullptr ? s.direct_sink : (s.ring.capacity() > 0 ? &s.ring.sink() : nullptr);
    if (dst == nullptr) {
        // Reachable only for a stream whose direct Sink was later removed by
        // clearSink() (setSink() always installs one and `active` stays set):
        // this is what a quarantined rx-bearing stream_id looks like, so it
        // must feed the same staleness evidence as the !active branch above
        // or the insurance timer would expire under an alive producer.
        if (_stale_data_fn != nullptr) {
            _stale_data_fn(_stale_data_ctx, stream_id);
        }
        return true;
    }
    // Resume from wherever the previous attempt at *this same* frame left
    // off. pump() only advances past a Data frame once this function
    // returns true, so a call that returns false here is retried on the
    // next pump() with the identical payload bytes (same stream_id, same
    // content) — restarting from offset 0 would recommit the already-
    // delivered prefix and duplicate it on the sink. An all-or-nothing
    // pre-check (require free() >= payload.size before committing
    // anything) was considered instead but rejected: a payload larger
    // than the ring's total capacity would then never be deliverable,
    // permanently stalling that stream.
    // An offset at the end means a failing commit() had accepted the rest:
    // the frame is delivered, so it is consumed rather than written again.
    // Whoever owns the Sink has to keep that failure; no retry repeats it.
    size_t offset = s.partial_offset <= payload.size ? s.partial_offset : 0;
    while (offset < payload.size) {
        auto rsv = dst->reserve(payload.size - offset);
        if (!rsv.has_value() || rsv.value().size == 0) {
            s.partial_offset = offset;
            return false;
        }
        size_t n = rsv.value().size;
        if (n > payload.size - offset) {
            n = payload.size - offset;
        }
        ::memcpy(rsv.value().data, payload.data + offset, n);
        auto c = dst->commit(n);
        if (!c.has_value()) {
            // A failing commit() may still have accepted a prefix (a
            // StreamSink direct sink whose transport short-writes). Count
            // that prefix as delivered, or the retry would recommit it.
            size_t accepted = dst->partialCommitAccepted();
            if (accepted > n) {
                accepted = n;
            }
            s.partial_offset = offset + accepted;
            _rx_progress += accepted;
            return false;
        }
        offset += n;
        _rx_progress += n;
    }
    s.partial_offset = 0;
    return true;
}

bool MuxFrameDecoder::deliverBlockData(MuxFrameDecoder::Stream& s, ConstDataSpan payload)
{
    if (_alloc == nullptr) {
        return false;
    }
    if constexpr (kStreamBlocks < BlockSource::kMaxBlocks) {
        if (s.blocks->blockCount() >= kStreamBlocks) return false;
    }
    return s.blocks->appendPayload(payload.data, payload.size);
}

}  // namespace lhal::v2::data

#endif  // LHAL_HAL_V2_DATA_MUX_INL_
