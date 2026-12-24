// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_CREDIT_NOTIFIER_HPP_
#define LHAL_REMOTE_CREDIT_NOTIFIER_HPP_

#include "../data/mux.hpp"
#include "../diag.hpp"

namespace lhal::v2::remote::detail {

// ---- CreditNotifier — shared credit advertisement logic --------------------
//
// Advertises the local receive capacity as an absolute Credit frame
// (B3 = free frame count) on the first pump, whenever the value
// changes, and whenever block-stream runs were released or Data frames
// consumed since the last successful advertisement. The sender spends one
// credit per Data frame whatever its destination, but a frame written to a
// direct Sink or a ring, dropped, or packed into an existing run leaves the
// free count unchanged; without the consumed signal the sender would sit at
// zero while pool blocks are still free. A Credit frame the encoder cannot
// queue is retried on the next pump.
// The grant is the minimum of the independently allocatable pool blocks and the
// remaining queue slots of the most congested block-mode stream,
// saturated at 255. Heap-fallback allocations never count (the pool is
// the hard bound).
//
// Each Credit payload starts with a 2-byte little-endian acknowledgement: the low 16 bits
// of the Data frames consumed when the free count was sampled. The sender
// subtracts the frames it queued after that point (still in flight) from
// the free count, so a burst of reports within one round trip cannot grant
// the same in-flight frames twice. Reports stay absolute and therefore
// loss-tolerant: a dropped Credit frame is corrected by the next one. A peer
// that ignores the payload falls back to the plain free count, which can
// transiently over-grant while frames are in flight; the wire-stall
// backpressure in MuxFrameDecoder::pump() remains the hard limit there.
struct CreditNotifier {
    // Send on the next pump even if nothing changed (e.g. a new session
    // handshake, so the peer can anchor its consumed count right away).
    void readvertise()
    {
        _sent = false;
    }

    void pump(data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
    {
        // Leave the last slot free, but allow Credit into the other control
        // slot. If Data keeps 30 slots occupied, waiting for a third free
        // slot would prevent the peer from resuming transmission.
        if (enc.output().blockCount() + 1 >= data::BlockSource::kMaxBlocks) return;
        auto* alloc = dec.allocator();
        if (alloc == nullptr) {
            return;
        }
        size_t free        = alloc->freeTempBlocks();
        const size_t slots = dec.blockStreamFreeSlots();
        if (slots < free) {
            free = slots;
        }
        if (free > 255) {
            free = 255;
        }
        const uint8_t credit = static_cast<uint8_t>(free);
        // Progress signal = blocks consumed out of the decoder's own block
        // streams. An allocator-wide free counter would also tick for this
        // side's outgoing frames (including the Credit frame itself), turning
        // the resend condition into a self-triggering endless Credit loop.
        const size_t release_count  = dec.blockStreamReleasedTotal();
        const size_t consumed_count = dec.dataFramesConsumedTotal();
        // A handshake seen by whichever frame handler runs on this decoder.
        const size_t readvertise_epoch = dec.creditReadvertiseEpoch();
        if (!_sent || credit != _last || release_count != _last_release_count ||
            consumed_count != _last_consumed_count || readvertise_epoch != _last_readvertise_epoch) {
            const uint16_t ack = static_cast<uint16_t>(consumed_count & 0xFFFFu);
            uint8_t payload[2 + 1 + 2 * data::MuxFrameDecoder::kMaxStreams];
            payload[0]      = static_cast<uint8_t>(ack & 0xFFu);
            payload[1]      = static_cast<uint8_t>((ack >> 8) & 0xFFu);
            uint8_t s_count = 0;
            for (uint8_t sid = 0; sid < data::MuxFrameDecoder::kMaxStreams; ++sid) {
                uint8_t queued = 0;
                if (dec.blockStreamQueued(sid, queued)) {
                    payload[3 + s_count * 2]     = sid;
                    payload[3 + s_count * 2 + 1] = queued;
                    ++s_count;
                }
            }
            size_t payload_len = 2;
            if (s_count > 0) {
                payload[2]  = s_count;
                payload_len = static_cast<size_t>(3u) + static_cast<size_t>(s_count) * 2u;
            }
            if (enc.writeFrame(frame::Kind::Credit, credit, {payload, payload_len}).has_value()) {
                LHAL_DIAG("credit advertise free=%u ack=%u prev_last=%u release_count=%zu",
                          static_cast<unsigned>(credit), static_cast<unsigned>(ack), static_cast<unsigned>(_last),
                          release_count);
                _last                   = credit;
                _last_release_count     = release_count;
                _last_consumed_count    = consumed_count;
                _last_readvertise_epoch = readvertise_epoch;
                _sent                   = true;
            }
        }
    }

private:
    bool _sent                  = false;
    uint8_t _last               = 0;
    size_t _last_release_count  = 0;
    size_t _last_consumed_count = 0;
    // A request made before this notifier's first pump is answered by that
    // first advertisement, which also records the epoch.
    size_t _last_readvertise_epoch = 0;
};

// Bytes after the consumed acknowledgement optionally report a count and
// (stream ID, queued blocks) pairs. Every grant replaces the depth hints;
// a missing or truncated list restores round-robin scheduling.
inline void applyCredit(data::MuxFrameEncoder& enc, const frame::View& view)
{
    if (view.payload.size >= 2) {
        const uint16_t ack =
            static_cast<uint16_t>(view.payload.data[0] | (static_cast<uint16_t>(view.payload.data[1]) << 8));
        enc.updateRemoteCredit(view.b3, ack);
        if (view.payload.size >= 3) {
            const uint8_t count = view.payload.data[2];
            if (count <= data::MuxFrameEncoder::kMaxStreams &&
                view.payload.size >= static_cast<size_t>(3u) + static_cast<size_t>(count) * 2u) {
                uint8_t ids[data::MuxFrameEncoder::kMaxStreams];
                uint8_t depths[data::MuxFrameEncoder::kMaxStreams];
                for (uint8_t i = 0; i < count; ++i) {
                    ids[i]    = view.payload.data[3 + i * 2];
                    depths[i] = view.payload.data[3 + i * 2 + 1];
                }
                enc.updatePeerStreamQueued(ids, depths, count);
                return;
            }
        }
    } else {
        enc.updateRemoteCredit(view.b3);
    }
    enc.updatePeerStreamQueued(nullptr, nullptr, 0);
}

}  // namespace lhal::v2::remote::detail

#endif  // LHAL_REMOTE_CREDIT_NOTIFIER_HPP_
