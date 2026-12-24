// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_MUX_HPP_
#define LHAL_DATA_MUX_HPP_

#include "lhal/lhal_config.hpp"
#include <memory>
#include <new>
#include "../data.hpp"
#include "../frame/frame.hpp"
#include "../memory/allocator.hpp"
#include "./block.hpp"
#include "./ring.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::data {

namespace detail {
// Keep control traffic flowing while the sink is blocked. Stream data
// and asynchronous responses can retry on the next poll.
inline constexpr size_t kReservedControlBlocks = 2;
inline bool hasMuxOutputRoom(const BlockSource& output)
{
    return output.blockCount() + kReservedControlBlocks < BlockSource::kMaxBlocks;
}
}  // namespace detail

// ---------------------------------------------------------------------------
// MuxFrameEncoder — Source-pull model encoder using the new frame format.
//
// attach(Source&) registers a data Source under a stream_id. pump()
// pulls data from attached Sources, builds frames via
// frame::buildDataFrame into TempBuffer blocks, and queues them into
// an internal BlockSource. output() returns that BlockSource.
//
//
// ---------------------------------------------------------------------------
class MuxFrameEncoder {
public:
    static constexpr size_t kMaxStreams = LHAL_CONFIG_MUX_MAX_STREAMS;
    static_assert(kMaxStreams > 0 && kMaxStreams <= 16);

    MuxFrameEncoder();

    explicit MuxFrameEncoder(memory::Allocator& alloc);

    bool attach(uint8_t stream_id, Source& src);

    void detach(uint8_t stream_id);

    Source* stream(uint8_t stream_id) const;

    /// Legacy Credit (empty payload): `blocks` is taken as the grant as is.
    void updateRemoteCredit(uint8_t blocks);

    /*!
      @brief Apply a Credit that carries the peer's cumulative consumed count.

      `free_blocks` is the peer's free receive capacity and `consumed_ack`
      the low 16 bits of the Data frames it had taken off the wire when it
      sampled `free_blocks`. Frames this encoder queued that the peer had
      not consumed yet are still in flight and will each take one of those
      free blocks, so the grant is `max(0, free_blocks - in_flight)`.
      A burst of Credit frames sent within one round trip therefore no
      longer grants the same in-flight frames twice.
     */
    void updateRemoteCredit(uint8_t free_blocks, uint16_t consumed_ack);
    void updatePeerStreamQueued(const uint8_t* stream_ids, const uint8_t* queued, size_t count);

    /*!
      @brief Forget the consumed-count base; the next acknowledged Credit re-syncs it.

      When the last Credit carried an acknowledgement, the grant drops to
      zero and the base is re-anchored at the Data frame count of this call,
      so pump() holds Data until the next acknowledged Credit (a frame
      queued in between would be anchored as consumed and granted twice).
      Control frames, and Data queued through writeFrame(), are not held.
      An encoder that has not yet seen a Credit stays ungated, and one whose
      peer sends the older absolute-only Credit keeps its grant: that peer
      readvertises only when its own state changes. Otherwise the next
      acknowledged Credit anchors at the count it arrives at.
     */
    void resyncRemoteCredit();

    uint8_t remoteCredit() const;

    bool creditGated() const;

    memory::Allocator* allocator() const;

    lhal::v2::result_t<size_t> pump();

    // Failure modes: INVALID_STATE (no allocator bound), OUT_OF_RESOURCE
    // (allocator exhausted or the bounded block queue is full), or the
    // frame::encodeChecked error for a payload that violates the wire format.
    [[nodiscard]] lhal::v2::result_t<void> writeFrame(frame::Kind kind, uint8_t b3, ConstDataSpan payload = {});

    // Queue `required` while adding `prefix` first only when both queue and
    // allocator capacity permit it. The required frame block is allocated
    // before the optional prefix, so best-effort traffic cannot consume the
    // resource needed by a terminal response.
    [[nodiscard]] lhal::v2::result_t<void> writeFrameWithOptionalPrefix(frame::Kind prefix_kind, uint8_t prefix_b3,
                                                                        ConstDataSpan prefix_payload,
                                                                        frame::Kind required_kind, uint8_t required_b3,
                                                                        ConstDataSpan required_payload,
                                                                        bool* prefix_written = nullptr);

    [[nodiscard]] lhal::v2::result_t<void> writeDelimiter();

    BlockSource& output();

    /*!
      @brief Drop queued frames and detach every source.

      Also calls resyncRemoteCredit(): the dropped Data never reaches the
      peer, so the consumed-count base is re-anchored, and an encoder whose
      peer sends acknowledged Credit holds Data (grant zero) until the next
      Credit. The peer readvertises
      only when its own state changes or on a new handshake (HelloReq), so
      a caller that reuses the encoder starts a new session with hello().
     */
    void releaseAll();

private:
    struct Stream {
        Source* source = nullptr;
    };

    void countDataFrameSent();

    BlockSource _output;
    memory::Allocator* const _alloc;
    Stream _streams[kMaxStreams];
    uint8_t _remote_credit = 0;
    bool _credit_gated     = false;
    // Data frames queued by this encoder (pump() and writeFrame*()), modulo
    // 2^16 to match the peer's 16-bit consumed acknowledgement.
    uint16_t _data_frames_sent = 0;
    // Peer consumed count that corresponds to zero frames sent by this
    // encoder. Fixed by the first acknowledged Credit after construction,
    // releaseAll() or resyncRemoteCredit(), because the peer's count may
    // already include frames from an earlier connection.
    uint16_t _ack_base = 0;
    // Last acknowledgement applied, to detect a peer whose count restarted.
    uint16_t _last_ack = 0;
    // _data_frames_sent when resyncRemoteCredit() last held pump() Data;
    // the next acknowledged Credit anchors there while _anchor_at_resync.
    uint16_t _sent_at_resync = 0;
    bool _anchor_at_resync   = false;
    // The last Credit carried an acknowledgement (as opposed to the older
    // absolute-only form).
    bool _peer_uses_ack = false;
    bool _has_ack_base  = false;
    uint16_t _peer_stream_queued[kMaxStreams]{};
    uint8_t _rr_cursor = 0;
};

// ---------------------------------------------------------------------------
// MuxFrameDecoder — frame-pull model decoder using the new frame format.
//
// pump(wire_in) reads frames from a wire Source, strips headers, and
// deposits data payloads into per-stream RingFIFO buffers. Upper
// layers read those buffers through source(stream_id).
//
// Non-data frames (credit, control, etc.) are passed to an optional
// frame handler callback for upper-layer processing.
//
// This is the only mux transport used by the frame-based remote layer.
// ---------------------------------------------------------------------------
class MuxFrameDecoder {
public:
    static constexpr size_t kMaxStreams = LHAL_CONFIG_MUX_MAX_STREAMS;
    static_assert(kMaxStreams > 0 && kMaxStreams <= 16);

    // Upper bound of decode iterations per pump() call. Without a bound a
    // peer that keeps the wire busy (e.g. a GPIO event flood arriving faster
    // than the transport read timeout) livelocks the caller: response flags
    // set by the frame handler are only observable between pump() calls.
    static constexpr size_t kPumpMaxFramesPerCall = 32;

    using frame_handler_t = void (*)(void* ctx, const frame::View& view);

    // Fires when a Data frame arrives for a stream_id that currently has no
    // registered destination (stream_id < kMaxStreams, inactive, non-empty
    // payload) — i.e. the frame is about to be silently dropped. Upper
    // layers (RemoteSession) use this to detect straggling Data for a
    // timed-out-but-quarantined stream_id and keep its insurance timer
    // alive for as long as the peer is still producing for it.
    using stale_data_fn = void (*)(void* ctx, uint8_t stream_id);

    MuxFrameDecoder();

    explicit MuxFrameDecoder(memory::Allocator& alloc);

    void setFrameHandler(frame_handler_t fn, void* ctx);

    void setStaleDataObserver(stale_data_fn fn, void* ctx);

    /*!
      @brief Unregister a callback, but only while `ctx` is still the registered one.
      @return true when this call cleared the registration.

      Registrants that hand the decoder a raw `this` (RemoteSession,
      RemoteServerAdapter) call these from their destructors: a decoder that
      outlives them would otherwise pump straight into freed storage. The
      match on `ctx` is what makes that safe to do unconditionally -- a
      successor that has already registered itself keeps its registration
      instead of being silently unhooked by its predecessor's teardown.
     */
    bool clearFrameHandler(void* ctx);

    bool clearStaleDataObserver(void* ctx);

    Source* createStream(uint8_t stream_id, uint8_t* buf, size_t buf_size);

    Source* createStream(uint8_t stream_id, size_t buf_size);

    Source* createBlockStream(uint8_t stream_id);

    /// Drop buffered and subsequent Data. Keep the block source and ID alive until destroyStream().
    void discardBlockStream(uint8_t stream_id);

    void destroyStream(uint8_t stream_id);

    bool setSink(uint8_t stream_id, Sink& sink);

    void clearSink(uint8_t stream_id);

    Source* source(uint8_t stream_id);

    memory::Allocator* allocator() const;

    /*!
      @brief Remaining queue slots of the most congested block-mode stream.

      Returns SIZE_MAX when no block-mode stream is active. The credit
      notifier caps the advertised credit with this value so a peer is
      never granted more frames than a block stream can actually queue
      (LHAL_CONFIG_MUX_STREAM_MAX_BLOCKS). This limit does not resize
      the fixed 32-entry BlockSource array.
     */
    size_t blockStreamFreeSlots() const;
    bool blockStreamQueued(uint8_t stream_id, uint8_t& out_blocks) const
    {
        if (stream_id >= kMaxStreams || !_streams[stream_id].active || !_streams[stream_id].block_mode ||
            _streams[stream_id].discarding) {
            return false;
        }
        const size_t n = _streams[stream_id].blocks->blockCount();
        out_blocks     = n > 255 ? uint8_t{255} : static_cast<uint8_t>(n);
        return true;
    }

    size_t blockStreamReleasedTotal() const;
    /*!
      @brief Monotonic count of Data frames taken off the wire.

      Counts every Data frame that pump() consumed, whatever its
      destination: a block stream, a ring, a direct Sink, or nowhere (an
      unknown or discarded stream). The sender spends one credit per Data
      frame, so the credit notifier readvertises on this count. A frame
      that a Sink took only in part is counted once, when it is consumed.
     */
    size_t dataFramesConsumedTotal() const;

    /*!
      @brief Monotonic count of bytes pump() moved: wire bytes it consumed
      plus Data payload bytes it wrote to a direct Sink or ring.

      Changes whenever a pump() call made any progress, including a frame
      split across reads or a payload a Sink took only in part, both of
      which complete no frame.
     */
    size_t receiveProgressTotal() const;

    /*!
      @brief Ask every credit notifier pumped on this decoder to advertise again.

      The frame handler that sees a handshake is not always the one whose
      notifier sends Credit (a server adapter under external poll leaves
      that to the wire service). The request is a counter, so any number of
      notifiers each see it once.
     */
    void requestCreditReadvertise()
    {
        ++_credit_readvertise_epoch;
    }

    size_t creditReadvertiseEpoch() const
    {
        return _credit_readvertise_epoch;
    }

    /*!
      @brief Decode the frames that have arrived and return how many.

      Waits (as the Source's own timeout allows) at most for the first frame,
      and only for its missing bytes. Once it has made progress it returns
      instead of waiting for more: the caller's other work, such as sending
      Credit and responses, happens between calls.
     */
    lhal::v2::result_t<size_t> pump(Source& wire_in);

    void releaseAll();

    /*!
      @brief Hold Data for streams that are about to be created.

      One bit per stream ID. A Data frame for a set bit whose stream has
      no destination yet stays on the wire, and pump() stops in front of
      it, instead of being dropped as stale. The owner of a request that
      will create the stream sets the bit while the request waits and
      clears it afterwards. Set block_active across a session change to
      hold Data even if the old session still owns the destination. Cleared by releaseAll().
     */
    void setHeldStreamMask(uint16_t mask, bool block_active = false);

    ~MuxFrameDecoder();

    MuxFrameDecoder(const MuxFrameDecoder&)            = delete;
    MuxFrameDecoder& operator=(const MuxFrameDecoder&) = delete;
    MuxFrameDecoder(MuxFrameDecoder&&)                 = delete;
    MuxFrameDecoder& operator=(MuxFrameDecoder&&)      = delete;

private:
    static constexpr size_t kStreamBlocks = LHAL_CONFIG_MUX_STREAM_MAX_BLOCKS;
    static_assert(kStreamBlocks > 0 && kStreamBlocks <= BlockSource::kMaxBlocks);
    struct Stream {
        RingFIFO ring;
        std::unique_ptr<BlockSource> blocks;
        Sink* direct_sink  = nullptr;
        uint8_t* owned_buf = nullptr;
        bool active        = false;
        bool block_mode    = false;
        bool discarding    = false;
        // Bytes of the current (not-yet-fully-delivered) Data frame's
        // payload already committed to the sink. deliverData() resumes
        // from here instead of offset 0 when the sink backpressures
        // mid-payload (pump() does not consume the frame in that case, so
        // the next pump() call is handed the identical payload again).
        size_t partial_offset = 0;
    };

    bool deliverData(uint8_t stream_id, ConstDataSpan payload);

    bool deliverBlockData(Stream& s, ConstDataSpan payload);

    lhal::v2::result_t<bool> beginPendingFrame(Source& wire_in, ConstDataSpan bytes);
    lhal::v2::result_t<bool> fillPendingFrame(Source& wire_in, bool may_wait);
    void updatePendingFrameNeed();
    static size_t frameBytesNeeded(ConstDataSpan head);
    void consumePendingFrame(size_t consumed);
    void clearPendingFrame();
    // True when the previous byte was a lone zero (consumed as Padding) and
    // `first` is the 0x55 that completes a Delimiter split across reads.
    // The caller consumes that byte and then clears _after_zero.
    bool finishSplitDelimiter(uint8_t first);

    memory::Allocator* const _alloc;
    frame_handler_t _handler     = nullptr;
    void* _handler_ctx           = nullptr;
    stale_data_fn _stale_data_fn = nullptr;
    void* _stale_data_ctx        = nullptr;
    Stream _streams[kMaxStreams];
    uint8_t _pending_frame[frame::kMaxFrameSize]{};
    size_t _pending_len  = 0;
    size_t _pending_need = 0;
    // Not reset by releaseAll(): the credit notifier compares snapshots.
    size_t _data_frames_consumed = 0;
    // Not reset by releaseAll(): the session compares snapshots.
    size_t _rx_progress = 0;
    // Not reset by releaseAll(): credit notifiers compare snapshots.
    size_t _credit_readvertise_epoch = 0;
    // The last byte consumed was a zero taken as Padding. A read without a
    // wait can return the 0x00 of a Delimiter alone; its 0x55, arriving in
    // a later read, must not then start a frame of length 85.
    bool _after_zero = false;
    static_assert(kMaxStreams <= 16, "_held_stream_mask has one bit per stream ID");
    uint16_t _held_stream_mask = 0;
    bool _held_block_active    = false;
};

}  // namespace lhal::v2::data

#endif
