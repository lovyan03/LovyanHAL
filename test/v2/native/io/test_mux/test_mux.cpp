// SPDX-License-Identifier: MIT
// Native gtest for MuxFrameEncoder / MuxFrameDecoder.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL_remote.hpp>
#include <lhal/v2/hal/data/waiting_fifo.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace {

namespace data   = lhal::v2::data;
namespace frame  = lhal::v2::frame;
namespace memory = lhal::v2::memory;
using error_t    = lhal::v2::error::error_t;

size_t pumpValue(data::MuxFrameEncoder& enc)
{
    auto r = enc.pump();
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameEncoder::pump failed: " << lhal::v2::error::toString(r.error());
        return 0;
    }
    return r.value();
}

TEST(MuxAllocatorBinding, ConstructorsFixAllocatorForLifetime)
{
    memory::Allocator custom;
    data::MuxFrameEncoder default_encoder;
    data::MuxFrameDecoder default_decoder;
    data::MuxFrameEncoder custom_encoder{custom};
    data::MuxFrameDecoder custom_decoder{custom};

    EXPECT_EQ(default_encoder.allocator(), &memory::defaultAllocator());
    EXPECT_EQ(default_decoder.allocator(), &memory::defaultAllocator());
    EXPECT_EQ(custom_encoder.allocator(), &custom);
    EXPECT_EQ(custom_decoder.allocator(), &custom);
}

size_t pumpValue(data::MuxFrameDecoder& dec, data::Source& src)
{
    auto r = dec.pump(src);
    if (!r.has_value()) {
        ADD_FAILURE() << "MuxFrameDecoder::pump failed: " << lhal::v2::error::toString(r.error());
        return 0;
    }
    return r.value();
}

class ErrorOnPeekSource : public data::Source {
public:
    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        (void)max_len;
        return lhal::v2::make_unexpected(error_t::IO_ERROR);
    }

    lhal::v2::result_t<void> advance(size_t N) override
    {
        (void)N;
        return {};
    }

    bool eof() const override
    {
        return false;
    }
};

class ErrorOnAdvanceSource : public data::Source {
public:
    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        (void)max_len;
        return data::ConstDataSpan{_bytes, sizeof(_bytes)};
    }

    lhal::v2::result_t<void> advance(size_t N) override
    {
        (void)N;
        return lhal::v2::make_unexpected(error_t::IO_ERROR);
    }

    bool eof() const override
    {
        return false;
    }

private:
    uint8_t _bytes[1] = {0x00};  // valid padding for decoder; payload for encoder
};

TEST(MuxFrameEncoder, AttachAndDetach)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    uint8_t dummy_data[] = {1, 2, 3};
    data::MemorySource src{dummy_data, sizeof(dummy_data)};

    ASSERT_TRUE(enc.attach(0, src));
    uint8_t id = 0;
    EXPECT_LT(id, data::MuxFrameEncoder::kMaxStreams);
    EXPECT_EQ(enc.stream(id), &src);

    enc.detach(id);
    EXPECT_EQ(enc.stream(id), nullptr);
}

TEST(MuxFrameEncoder, PumpProducesFramesInOutput)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    const uint8_t raw[] = {0xAA, 0xBB, 0xCC, 0xDD};
    data::MemorySource src{raw, sizeof(raw)};
    ASSERT_TRUE(enc.attach(0, src));
    uint8_t stream_id = 0;

    size_t frames = pumpValue(enc);
    EXPECT_EQ(frames, 1u);
    EXPECT_TRUE(src.eof());

    auto& out   = enc.output();
    auto peeked = out.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_GT(peeked.value().size, 0u);

    frame::View view;
    auto result = frame::decode(peeked.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, stream_id);
    ASSERT_EQ(view.payload.size, sizeof(raw));
    EXPECT_EQ(::memcmp(view.payload.data, raw, sizeof(raw)), 0);

    enc.releaseAll();
}

TEST(MuxFrameEncoder, LargeSourceProducesMultipleFrames)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    std::array<uint8_t, 600> big{};
    for (size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource src{big.data(), big.size()};
    ASSERT_TRUE(enc.attach(0, src));
    uint8_t stream_id = 0;

    size_t total_frames = 0;
    while (!src.eof()) {
        total_frames += pumpValue(enc);
    }
    EXPECT_EQ(total_frames, 3u);  // 252 + 252 + 96

    auto& out       = enc.output();
    size_t verified = 0;
    while (!out.eof()) {
        auto peeked = out.peek(256);
        ASSERT_TRUE(peeked.has_value());
        if (peeked.value().size == 0) {
            break;
        }

        frame::View view;
        auto result = frame::decode(peeked.value(), view);
        ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
        EXPECT_EQ(view.b3, stream_id);

        for (size_t i = 0; i < view.payload.size; ++i) {
            EXPECT_EQ(view.payload.data[i], static_cast<uint8_t>((verified + i) & 0xFF));
        }
        verified += view.payload.size;
        ASSERT_TRUE(out.advance(result.consumed).has_value());
    }
    EXPECT_EQ(verified, big.size());

    enc.releaseAll();
}

TEST(MuxFrameEncoder, MultipleStreams)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    const uint8_t d0[] = {0x10, 0x11};
    const uint8_t d1[] = {0x20, 0x21, 0x22};
    data::MemorySource s0{d0, sizeof(d0)};
    data::MemorySource s1{d1, sizeof(d1)};
    ASSERT_TRUE(enc.attach(0, s0));
    uint8_t id0 = 0;
    ASSERT_TRUE(enc.attach(1, s1));
    uint8_t id1 = 1;
    EXPECT_NE(id0, id1);

    size_t frames = pumpValue(enc);
    EXPECT_EQ(frames, 2u);

    auto& out = enc.output();
    frame::View view;

    auto peeked = out.peek(256);
    auto result = frame::decode(peeked.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.b3, id0);
    ASSERT_EQ(view.payload.size, sizeof(d0));
    ASSERT_TRUE(out.advance(result.consumed).has_value());

    peeked = out.peek(256);
    result = frame::decode(peeked.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.b3, id1);
    ASSERT_EQ(view.payload.size, sizeof(d1));

    enc.releaseAll();
}

TEST(MuxFrameEncoder, EmptySourceNoFrames)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    data::MemorySource empty{nullptr, 0};
    enc.attach(0, empty);

    size_t frames = pumpValue(enc);
    EXPECT_EQ(frames, 0u);
    EXPECT_TRUE(enc.output().eof());
}

// An open source with nothing to send right now (streaming idle state):
// peek() lends nothing but eof() stays false.
class IdleOpenSource : public data::Source {
public:
    lhal::v2::result_t<data::ConstDataSpan> peek(size_t) override
    {
        return data::ConstDataSpan{};
    }
    lhal::v2::result_t<void> advance(size_t) override
    {
        return {};
    }
    bool eof() const override
    {
        return false;
    }
};

size_t g_fallback_allocs = 0;
void* countingMalloc(size_t size, memory::usage_t)
{
    ++g_fallback_allocs;
    return std::malloc(size);
}
void countingFree(void* p)
{
    std::free(p);
}

memory::Allocator* g_pool_change_alloc = nullptr;
void* g_pool_change_held               = nullptr;
size_t g_pool_change_fallback_allocs   = 0;
size_t g_pool_change_fallback_frees    = 0;

void* poolChangingMalloc(size_t size, memory::usage_t)
{
    ++g_pool_change_fallback_allocs;
    if (g_pool_change_alloc != nullptr && g_pool_change_held != nullptr) {
        g_pool_change_alloc->deallocate(g_pool_change_held);
        g_pool_change_held = nullptr;
    }
    return std::malloc(size);
}

void poolChangingFree(void* p)
{
    ++g_pool_change_fallback_frees;
    std::free(p);
}

TEST(MuxFrameEncoder, IdleOpenStreamPumpDoesNotAllocate)
{
    // Regression anchor: pump() used to allocate (and free) one Temp block
    // per idle stream on every call before discovering there was nothing
    // to send — steady-state churn on every open-but-quiet stream.
    static memory::Allocator alloc{memory::FallbackOps{countingMalloc, countingFree}};
    data::MuxFrameEncoder enc{alloc};

    IdleOpenSource idle;
    ASSERT_TRUE(enc.attach(0, idle));

    // Fill the fixed Temp pool so any allocation inside pump() must go
    // through the counting fallback (an Allocator without hooks falls back
    // to std::malloc, so "allocate until nullptr" would never terminate;
    // the first counted fallback call is the "pool is full" signal).
    g_fallback_allocs = 0;
    std::vector<void*> held;
    while (g_fallback_allocs == 0) {
        void* p = alloc.allocate(64);
        ASSERT_NE(p, nullptr);
        if (g_fallback_allocs > 0) {
            alloc.deallocate(p);  // came from the fallback: pool is now full
            break;
        }
        held.push_back(p);
        ASSERT_LT(held.size(), 4096u);  // safety bound
    }

    g_fallback_allocs = 0;
    EXPECT_EQ(pumpValue(enc), 0u);
    EXPECT_EQ(g_fallback_allocs, 0u);

    for (void* p : held) {
        alloc.deallocate(p);
    }
}

TEST(MuxFrameDecoder, DestroyStreamUnbindsHeldSourceView)
{
    // Regression anchor: destroyStream() freed the owned buffer but only
    // reset() the ring, leaving it bound to the freed storage — a Source
    // view held across the destroy still looked open and could lend out
    // freed memory.
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    auto* src = dec.createStream(2, 64);
    ASSERT_NE(src, nullptr);
    EXPECT_FALSE(src->eof());

    dec.destroyStream(2);

    EXPECT_TRUE(src->eof());
    EXPECT_TRUE(src->closed());
    auto peeked = src->peek(8);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked->size, 0u);
}

TEST(MuxFrameEncoder, WriteControlFrame)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    const uint8_t payload[] = {0x01, 0x02};
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Request, 0x07, {payload, sizeof(payload)}).has_value());

    auto& out   = enc.output();
    auto peeked = out.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_GT(peeked.value().size, 0u);

    frame::View view;
    auto result = frame::decode(peeked.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Request);
    EXPECT_EQ(view.b3, 0x07);
    ASSERT_EQ(view.payload.size, sizeof(payload));
    EXPECT_EQ(::memcmp(view.payload.data, payload, sizeof(payload)), 0);

    enc.releaseAll();
}

TEST(MuxFrameEncoder, SourceAdvanceErrorPropagates)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    ErrorOnAdvanceSource src;
    ASSERT_TRUE(enc.attach(0, src));

    auto pumped = enc.pump();
    ASSERT_FALSE(pumped.has_value());
    EXPECT_EQ(pumped.error(), error_t::IO_ERROR);

    enc.releaseAll();
}

TEST(MuxFrameEncoder, MixedDataAndControlFrames)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    const uint8_t d[] = {0xAA};
    data::MemorySource src{d, sizeof(d)};
    ASSERT_TRUE(enc.attach(0, src));
    uint8_t stream_id = 0;

    ASSERT_TRUE(enc.writeFrame(frame::Kind::HelloReq, 0, {}).has_value());
    pumpValue(enc);

    auto& out = enc.output();
    frame::View view;

    auto p      = out.peek(256);
    auto result = frame::decode(p.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::HelloReq);
    ASSERT_TRUE(out.advance(result.consumed).has_value());

    p      = out.peek(256);
    result = frame::decode(p.value(), view);
    ASSERT_EQ(result.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, stream_id);

    enc.releaseAll();
}

TEST(MuxFrameEncoder, CreditGateLimitsDataFrames)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    std::array<uint8_t, frame::kMaxDataPayload * 3> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource src{raw.data(), raw.size()};
    ASSERT_TRUE(enc.attach(0, src));

    EXPECT_FALSE(enc.creditGated());
    enc.updateRemoteCredit(2);
    EXPECT_TRUE(enc.creditGated());
    EXPECT_EQ(enc.remoteCredit(), 2u);

    // pump() batches: one call drains until the credit gate closes.
    EXPECT_EQ(pumpValue(enc), 2u);
    EXPECT_EQ(enc.remoteCredit(), 0u);
    EXPECT_EQ(pumpValue(enc), 0u);
    EXPECT_FALSE(src.eof());
    EXPECT_EQ(enc.output().blockCount(), 2u);

    ASSERT_TRUE(enc.writeFrame(frame::Kind::Ping, 0x44, {}).has_value());
    EXPECT_EQ(enc.output().blockCount(), 3u);
    EXPECT_EQ(pumpValue(enc), 0u);

    enc.updateRemoteCredit(1);
    EXPECT_EQ(pumpValue(enc), 1u);
    EXPECT_EQ(enc.remoteCredit(), 0u);
    EXPECT_TRUE(src.eof());

    enc.releaseAll();
}

// Drop everything the encoder queued, as if it had left on the wire.
void drainOutput(data::MuxFrameEncoder& enc)
{
    auto& out = enc.output();
    for (;;) {
        auto p = out.peek(frame::kMaxFrameSize);
        if (!p.has_value() || p.value().size == 0) {
            return;
        }
        ASSERT_TRUE(out.advance(p.value().size).has_value());
    }
}

// Queue `n` Data frames through pump(), drained between rounds so the
// bounded output queue never limits the count.
size_t pumpDataFrames(data::MuxFrameEncoder& enc, size_t n)
{
    std::vector<uint8_t> raw(n * frame::kMaxDataPayload, 0x3c);
    data::MemorySource src{raw.data(), raw.size()};
    EXPECT_TRUE(enc.attach(0, src));
    size_t total = 0;
    for (;;) {
        const size_t frames = pumpValue(enc);
        total += frames;
        drainOutput(enc);
        if (frames == 0) {
            break;
        }
    }
    enc.detach(0);
    return total;
}

TEST(MuxFrameEncoder, CreditAckSubtractsFramesStillInFlight)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    EXPECT_TRUE(enc.creditGated());
    EXPECT_EQ(enc.remoteCredit(), 10u);
    EXPECT_EQ(pumpDataFrames(enc, 12), 10u);
    EXPECT_EQ(enc.remoteCredit(), 0u);

    // A second report sent before the peer took any of the ten frames must
    // not grant them again; neither must one that saw only one of them.
    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(enc.remoteCredit(), 0u);
    enc.updateRemoteCredit(9, 1);
    EXPECT_EQ(enc.remoteCredit(), 0u);

    // Four consumed, six still in flight: four of the ten free blocks remain.
    enc.updateRemoteCredit(10, 4);
    EXPECT_EQ(enc.remoteCredit(), 4u);
    EXPECT_EQ(pumpDataFrames(enc, 12), 4u);
    EXPECT_EQ(enc.remoteCredit(), 0u);
}

TEST(MuxFrameEncoder, CreditAckAnchorsToAPeerCountFromAnEarlierConnection)
{
    // The peer has already consumed 500 frames of an earlier client.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(20, 500);
    EXPECT_EQ(enc.remoteCredit(), 20u);
    EXPECT_EQ(pumpDataFrames(enc, 5), 5u);
    EXPECT_EQ(enc.remoteCredit(), 15u);

    enc.updateRemoteCredit(20, 500);
    EXPECT_EQ(enc.remoteCredit(), 15u);
    enc.updateRemoteCredit(20, 505);
    EXPECT_EQ(enc.remoteCredit(), 20u);
}

TEST(MuxFrameEncoder, CreditAckIsExactAcrossTheSixteenBitWrap)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    // Ungated (no Credit yet): bring the sent count to 0xFFFA.
    const uint8_t byte = 0x7e;
    for (uint32_t i = 0; i < 0xFFFAu; ++i) {
        ASSERT_TRUE(enc.writeFrame(frame::Kind::Data, 0, {&byte, 1}).has_value());
        drainOutput(enc);
    }

    // The first report anchors with nothing in flight, the peer's count
    // just below its wrap.
    enc.updateRemoteCredit(20, 0xFFFE);
    EXPECT_EQ(enc.remoteCredit(), 20u);

    // Ten more frames carry the sent count past 0xFFFF to 0x0004.
    EXPECT_EQ(pumpDataFrames(enc, 10), 10u);
    EXPECT_EQ(enc.remoteCredit(), 10u);

    // Three consumed: the peer's count wrapped to 0x0001, seven in flight.
    enc.updateRemoteCredit(20, 0x0001);
    EXPECT_EQ(enc.remoteCredit(), 13u);
    // All ten consumed.
    enc.updateRemoteCredit(20, 0x0008);
    EXPECT_EQ(enc.remoteCredit(), 20u);
}

TEST(MuxFrameEncoder, CreditAckRecoversFromALostCreditOnTheNextOne)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(pumpDataFrames(enc, 10), 10u);
    // Credit(10, 5) is lost. The next report alone gives the exact grant.
    enc.updateRemoteCredit(10, 8);
    EXPECT_EQ(enc.remoteCredit(), 8u);
}

TEST(MuxFrameEncoder, CreditAckReanchorsWhenThePeerCountGoesBackwards)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 100);
    EXPECT_EQ(pumpDataFrames(enc, 5), 5u);
    // The peer restarted and counts from zero again. Read against the old
    // base this is 102 frames in flight, which would hold the grant at zero.
    enc.updateRemoteCredit(10, 3);
    EXPECT_EQ(enc.remoteCredit(), 10u);
    EXPECT_EQ(pumpDataFrames(enc, 2), 2u);
    enc.updateRemoteCredit(10, 3);
    EXPECT_EQ(enc.remoteCredit(), 8u);
}

TEST(MuxFrameEncoder, CreditAckReanchorsWhenThePeerCountPassesTheSentCount)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    // Three frames are still in flight at the resync point, and the first
    // report after it predates them: the anchor takes them as consumed, so
    // the peer count runs three ahead and passes the sent count once they
    // arrive.
    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(pumpDataFrames(enc, 3), 3u);
    enc.resyncRemoteCredit();
    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(enc.remoteCredit(), 10u);
    enc.updateRemoteCredit(10, 3);
    EXPECT_EQ(enc.remoteCredit(), 10u);
    EXPECT_EQ(pumpDataFrames(enc, 4), 4u);
    enc.updateRemoteCredit(10, 3);
    EXPECT_EQ(enc.remoteCredit(), 6u);
}

TEST(MuxFrameEncoder, CreditAckFirstReportAfterUngatedDataTakesItAsConsumed)
{
    // An ungated encoder sent two frames, and the peer consumed both before
    // its first report. Taking them as still in flight would hold the grant
    // at zero with nothing left to change the peer's next report.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    EXPECT_EQ(pumpDataFrames(enc, 2), 2u);
    enc.updateRemoteCredit(2, 2);
    EXPECT_EQ(enc.remoteCredit(), 2u);
    EXPECT_EQ(pumpDataFrames(enc, 3), 2u);
}

TEST(MuxFrameEncoder, ResyncKeepsTheGrantOfAPeerWithoutAck)
{
    // A peer that sends the older absolute-only Credit readvertises only
    // when its own state changes, so a grant dropped at a handshake would
    // never come back. The last report's form decides.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    enc.updateRemoteCredit(4);
    enc.resyncRemoteCredit();
    EXPECT_EQ(enc.remoteCredit(), 4u);
    EXPECT_EQ(pumpDataFrames(enc, 6), 4u);
}

TEST(MuxFrameEncoder, ResyncHoldsPumpDataUntilTheAnchoringCredit)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(pumpDataFrames(enc, 4), 4u);
    EXPECT_EQ(enc.remoteCredit(), 6u);
    enc.resyncRemoteCredit();
    EXPECT_TRUE(enc.creditGated());
    EXPECT_EQ(enc.remoteCredit(), 0u);
    EXPECT_EQ(pumpDataFrames(enc, 4), 0u);

    // writeFrame() Data is not held; it is in flight against the resync
    // point. The new peer count 5 maps to the four frames sent before it.
    const uint8_t byte = 0x24;
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Data, 0, {&byte, 1}).has_value());
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Data, 0, {&byte, 1}).has_value());
    drainOutput(enc);
    enc.updateRemoteCredit(10, 5);
    EXPECT_EQ(enc.remoteCredit(), 8u);
    enc.updateRemoteCredit(10, 7);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

TEST(MuxFrameEncoder, ResyncLeavesAnUngatedEncoderUngated)
{
    // A peer that never sends Credit must not be stalled by a handshake.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.resyncRemoteCredit();
    EXPECT_FALSE(enc.creditGated());
    EXPECT_EQ(pumpDataFrames(enc, 3), 3u);
}

TEST(MuxFrameEncoder, ResyncAndReleaseAllReanchorOnTheNextCreditAck)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(pumpDataFrames(enc, 4), 4u);
    // A new peer whose count is 2 with none of ours in flight. Against the
    // old base that reads as two consumed and two in flight, which neither
    // the backwards check nor the passed-the-sent-count check can tell.
    enc.resyncRemoteCredit();
    enc.updateRemoteCredit(10, 2);
    EXPECT_EQ(enc.remoteCredit(), 10u);

    // Queued frames dropped by releaseAll() never reach the peer. Without the
    // re-anchor they would stay four frames in flight.
    std::vector<uint8_t> raw(4 * frame::kMaxDataPayload, 0x11);
    data::MemorySource src{raw.data(), raw.size()};
    ASSERT_TRUE(enc.attach(0, src));
    EXPECT_EQ(pumpValue(enc), 4u);
    EXPECT_EQ(enc.remoteCredit(), 6u);
    enc.releaseAll();
    EXPECT_EQ(enc.remoteCredit(), 0u);
    enc.updateRemoteCredit(10, 2);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

// Queue `n` one-byte Data frames through writeFrame(), which credit does not
// gate, to build in-flight counts near half the 16-bit range.
void writeDataFrames(data::MuxFrameEncoder& enc, uint32_t n)
{
    const uint8_t byte = 0x5e;
    for (uint32_t i = 0; i < n; ++i) {
        ASSERT_TRUE(enc.writeFrame(frame::Kind::Data, 0, {&byte, 1}).has_value());
        drainOutput(enc);
    }
}

TEST(MuxFrameEncoder, CreditAckReanchorsAPeerCountThatRestartsHalfTheRangeBack)
{
    // In sync with nothing in flight, the peer count restarts from 0x8000
    // to 0. Both differences are then exactly 0x8000.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0x8000);
    EXPECT_EQ(enc.remoteCredit(), 10u);
    enc.updateRemoteCredit(10, 0x0000);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

TEST(MuxFrameEncoder, CreditAckTakesABackwardsStepOfHalfTheRangeAsARestart)
{
    // 0x8001 frames in flight make the in-flight estimate small (1) when the
    // peer count steps back by 0x8000, so only the backwards check sees it.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0x8000);
    writeDataFrames(enc, 0x8001u);
    enc.updateRemoteCredit(10, 0x0000);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

TEST(MuxFrameEncoder, CreditAckTakesHalfTheRangeInFlightAsPassed)
{
    // 0x8000 frames sent and none acknowledged, the peer count unchanged:
    // only the in-flight check can see it, and 2^15 is past the range in
    // which in-flight is exact.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    writeDataFrames(enc, 0x8000u);
    enc.updateRemoteCredit(10, 0);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

TEST(MuxFrameEncoder, WriteFrameDataCountsAsSentAndSpendsCredit)
{
    // A peer counts every Data frame it consumes, so Data queued through
    // writeFrame() must be in flight here too.
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10, 0);
    const uint8_t byte = 0x42;
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Data, 1, {&byte, 1}).has_value());
    ASSERT_TRUE(enc.writeFrameWithOptionalPrefix(frame::Kind::Data, 1, {&byte, 1}, frame::Kind::Data, 1, {&byte, 1})
                    .has_value());
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Ping, 0, {}).has_value());
    EXPECT_EQ(enc.remoteCredit(), 7u);
    drainOutput(enc);

    enc.updateRemoteCredit(10, 1);
    EXPECT_EQ(enc.remoteCredit(), 8u);
}

TEST(MuxFrameEncoder, LegacyCreditWithoutAckIsTakenAsTheGrant)
{
    data::MuxFrameEncoder enc{memory::defaultAllocator()};

    enc.updateRemoteCredit(10);
    EXPECT_EQ(pumpDataFrames(enc, 10), 10u);
    enc.updateRemoteCredit(10);
    EXPECT_EQ(enc.remoteCredit(), 10u);
}

TEST(MuxFrameEncoder, WriteDelimiter)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};

    ASSERT_TRUE(enc.writeDelimiter().has_value());

    auto& out   = enc.output();
    auto peeked = out.peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_GE(peeked.value().size, 2u);
    EXPECT_EQ(peeked.value().data[0], 0x00);
    EXPECT_EQ(peeked.value().data[1], 0x55);

    enc.releaseAll();
}

TEST(MuxFrameEncoder, OptionalPrefixCannotConsumeRequiredFrameAllocation)
{
    memory::Allocator alloc{
        memory::FallbackOps{+[](size_t, memory::usage_t) -> void* { return nullptr; }, +[](void*) {}}};
    data::MuxFrameEncoder enc{alloc};
    std::array<void*, memory::Allocator::tempBlockCount() - 1> held{};
    for (auto& block : held) {
        block = alloc.allocate(frame::kMaxFrameSize, memory::usage_t::Temp);
        ASSERT_NE(block, nullptr);
    }

    const uint8_t event_payload[]    = {0x11};
    const uint8_t response_payload[] = {0x22};
    bool prefix_written              = true;
    ASSERT_TRUE(enc.writeFrameWithOptionalPrefix(frame::Kind::Event, 1, {event_payload, sizeof(event_payload)},
                                                 frame::Kind::Response, 2, {response_payload, sizeof(response_payload)},
                                                 &prefix_written)
                    .has_value());
    EXPECT_FALSE(prefix_written);
    ASSERT_EQ(enc.output().blockCount(), 1u);

    auto bytes = enc.output().peek(frame::kMaxFrameSize);
    ASSERT_TRUE(bytes.has_value());
    frame::View view;
    auto decoded = frame::decode(bytes.value(), view);
    ASSERT_EQ(decoded.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Response);
    EXPECT_EQ(view.b3, 2u);
    ASSERT_EQ(view.payload.size, sizeof(response_payload));
    EXPECT_EQ(view.payload.data[0], response_payload[0]);

    enc.releaseAll();
    for (auto* block : held) {
        alloc.deallocate(block);
    }
}

// ============================================================================
// MuxFrameDecoder (frame-pull model, new frame format)
// ============================================================================

TEST(MuxFrameDecoder, CreateStreamAndReceiveData)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    auto* src = dec.createStream(3, 512);
    ASSERT_NE(src, nullptr);
    EXPECT_EQ(dec.source(3), src);

    const uint8_t payload[] = {0xAA, 0xBB, 0xCC};
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, 3, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());

    data::MemorySource wire_src{wire, encoded.value()};
    size_t count = pumpValue(dec, wire_src);
    EXPECT_EQ(count, 1u);

    auto peeked = src->peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, sizeof(payload));
    EXPECT_EQ(::memcmp(peeked.value().data, payload, sizeof(payload)), 0);

    dec.releaseAll();
}

TEST(MuxFrameDecoder, SourceErrorsPropagate)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    ErrorOnPeekSource peek_error;
    auto pumped = dec.pump(peek_error);
    ASSERT_FALSE(pumped.has_value());
    EXPECT_EQ(pumped.error(), error_t::IO_ERROR);

    ErrorOnAdvanceSource advance_error;
    pumped = dec.pump(advance_error);
    ASSERT_FALSE(pumped.has_value());
    EXPECT_EQ(pumped.error(), error_t::IO_ERROR);
}

// Regression for a partial-delivery bug: when the destination ring is too
// small to take a Data frame's whole payload in one go, deliverData() used
// to leave the frame unconsumed and restart from payload offset 0 on the
// next pump() -- duplicating the prefix already committed to the ring. The
// fix threads a per-stream resume offset through the decoder so a retried
// pump() continues where the previous attempt left off; the frame is only
// consumed off the wire once its payload is fully delivered. Spec:
// spec/design/remote.md (MuxFrameDecoder) / spec/design/data_io.md, Sink
// contract section.
TEST(MuxFrameDecoder, DeliverDataResumesFromPartialOffsetAcrossPumps)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    const uint8_t stream_id = 5;
    uint8_t ring_buf[8];  // smaller than the payload below on purpose
    auto* stream_src = dec.createStream(stream_id, ring_buf, sizeof(ring_buf));
    ASSERT_NE(stream_src, nullptr);

    uint8_t payload[20];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = static_cast<uint8_t>(0x50 + i);
    }
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, stream_id, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());

    data::MemorySource wire_src{wire, encoded.value()};

    std::vector<uint8_t> received;
    size_t pumps = 0;
    while (received.size() < sizeof(payload)) {
        pumpValue(dec, wire_src);
        ++pumps;
        ASSERT_LT(pumps, 20u) << "no progress -- deliverData looped without draining the ring";

        // Drain whatever made it into the ring so the next pump() (if any)
        // has room again, exactly as a real consumer would between polls.
        for (;;) {
            auto peeked = stream_src->peek(64);
            if (!peeked.has_value() || peeked.value().size == 0) {
                break;
            }
            received.insert(received.end(), peeked.value().data, peeked.value().data + peeked.value().size);
            (void)stream_src->advance(peeked.value().size);
        }
    }

    // 8 + 8 + 4 bytes across three ring-full/drain rounds.
    EXPECT_EQ(pumps, 3u);
    ASSERT_EQ(received.size(), sizeof(payload));
    EXPECT_EQ(::memcmp(received.data(), payload, sizeof(payload)), 0);

    // The frame is only consumed once fully delivered: nothing is left to
    // decode afterward, and no leftover/duplicated bytes are still queued.
    EXPECT_EQ(pumpValue(dec, wire_src), 0u);
    auto trailing = stream_src->peek(64);
    ASSERT_TRUE(trailing.has_value());
    EXPECT_EQ(trailing.value().size, 0u);

    dec.releaseAll();
}

// A direct sink whose commit() accepts only a bounded prefix and reports it
// via partialCommitAccepted() -- the StreamSink-over-a-congested-transport
// shape. deliverData() must count that accepted prefix as delivered so the
// retried pump() resumes after it instead of recommitting it (the direct-sink
// twin of the ring backpressure regression above).
class PartialCommitSink : public data::Sink {
public:
    explicit PartialCommitSink(size_t max_accept) : _max_accept{max_accept}
    {
    }
    lhal::v2::result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return data::DataSpan{_scratch, max_len < sizeof(_scratch) ? max_len : sizeof(_scratch)};
    }
    lhal::v2::result_t<void> commit(size_t N) override
    {
        _last_accepted = N < _max_accept ? N : _max_accept;
        _bytes.insert(_bytes.end(), _scratch, _scratch + _last_accepted);
        if (_last_accepted != N) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::TIMEOUT_ERROR);
        }
        return {};
    }
    bool closed() const override
    {
        return false;
    }
    size_t partialCommitAccepted() const override
    {
        return _last_accepted;
    }
    const std::vector<uint8_t>& bytes() const
    {
        return _bytes;
    }

private:
    uint8_t _scratch[64];
    size_t _max_accept;
    size_t _last_accepted = 0;
    std::vector<uint8_t> _bytes;
};

// Accepts every byte and still reports a failure, as a buffered writer does
// when its flush fails.
class FailAfterAcceptSink : public PartialCommitSink {
public:
    using PartialCommitSink::PartialCommitSink;
    lhal::v2::result_t<void> commit(size_t N) override
    {
        (void)PartialCommitSink::commit(N);
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
    }
};

TEST(MuxFrameDecoder, FullyAcceptedFrameIsNotWrittenAgainAfterCommitError)
{
    data::MuxFrameDecoder dec{memory::defaultAllocator()};
    FailAfterAcceptSink sink{64};
    ASSERT_TRUE(dec.setSink(3, sink));
    const uint8_t payload[4] = {1, 2, 3, 4};
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, 3, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());
    data::MemorySource wire_src{wire, encoded.value()};
    for (int i = 0; i < 4; ++i) {
        pumpValue(dec, wire_src);
    }
    EXPECT_EQ(sink.bytes(), (std::vector<uint8_t>{1, 2, 3, 4}));
    EXPECT_EQ(dec.dataFramesConsumedTotal(), 1u);
}

TEST(MuxFrameDecoder, DeliverDataCountsPartiallyAcceptedCommitPrefix)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    const uint8_t stream_id = 3;
    PartialCommitSink sink{5};  // accepts at most 5 bytes per commit, then errors
    ASSERT_TRUE(dec.setSink(stream_id, sink));

    uint8_t payload[16];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = static_cast<uint8_t>(0xA0 + i);
    }
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, stream_id, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());
    data::MemorySource wire_src{wire, encoded.value()};

    size_t pumps = 0;
    while (sink.bytes().size() < sizeof(payload)) {
        // A frame still being retried is not counted as consumed yet.
        EXPECT_EQ(dec.dataFramesConsumedTotal(), 0u);
        pumpValue(dec, wire_src);
        ++pumps;
        ASSERT_LT(pumps, 20u) << "no progress -- accepted prefix not counted as delivered";
    }

    // 5 + 5 + 5 + 1: three partially accepted commits, then a full one.
    EXPECT_EQ(pumps, 4u);
    ASSERT_EQ(sink.bytes().size(), sizeof(payload));
    EXPECT_EQ(::memcmp(sink.bytes().data(), payload, sizeof(payload)), 0);
    EXPECT_EQ(dec.dataFramesConsumedTotal(), 1u);

    // Fully delivered -> the frame is consumed, nothing is redelivered.
    EXPECT_EQ(pumpValue(dec, wire_src), 0u);
    EXPECT_EQ(sink.bytes().size(), sizeof(payload));
    EXPECT_EQ(dec.dataFramesConsumedTotal(), 1u);

    dec.releaseAll();
}

// Hands over one chunk per pump(): after a chunk is read up, the next peek
// finds nothing, and the peek after that sees the next chunk. This is how a
// transport that reads without waiting splits the bytes on the wire.
class ChunkedSource : public data::Source {
public:
    void add(std::vector<uint8_t> chunk)
    {
        _chunks.push_back(std::move(chunk));
    }
    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (_offset >= _current.size()) {
            if (!_open || _next >= _chunks.size()) {
                _open = true;
                return data::ConstDataSpan{};
            }
            _current = _chunks[_next++];
            _offset  = 0;
            _open    = false;
        }
        const size_t left = _current.size() - _offset;
        return data::ConstDataSpan{_current.data() + _offset, left < max_len ? left : max_len};
    }
    lhal::v2::result_t<void> advance(size_t n) override
    {
        if (fail_advances_at_delimiter > 0 && _offset < _current.size() &&
            _current[_offset] == static_cast<uint8_t>(frame::Kind::Delimiter)) {
            // Fails without moving, as a transport error the caller retries.
            --fail_advances_at_delimiter;
            return lhal::v2::make_unexpected(error_t::IO_ERROR);
        }
        _offset += n;
        return {};
    }
    bool eof() const override
    {
        return false;
    }

    size_t fail_advances_at_delimiter = 0;

private:
    std::vector<std::vector<uint8_t>> _chunks;
    std::vector<uint8_t> _current;
    size_t _next   = 0;
    size_t _offset = 0;
    bool _open     = true;
};

std::vector<uint8_t> pongFrame(uint8_t seq)
{
    uint8_t buf[frame::kMaxFrameSize];
    auto n = frame::encodeChecked({buf, sizeof(buf)}, frame::Kind::Pong, seq, {});
    return n.has_value() ? std::vector<uint8_t>(buf, buf + n.value()) : std::vector<uint8_t>{};
}

struct PongCounter {
    size_t pongs     = 0;
    uint8_t last_seq = 0xFF;
    static void onFrame(void* ctx, const frame::View& view)
    {
        if (view.kind == frame::Kind::Pong) {
            auto* self = static_cast<PongCounter*>(ctx);
            ++self->pongs;
            self->last_seq = view.b3;
        }
    }
};

TEST(MuxFrameDecoder, DelimiterSplitAcrossReadsIsNotTakenForAFrameLength)
{
    // The 0x00 of a Delimiter arrives alone. Its 0x55 must finish the
    // Delimiter, not start a frame of length 0x55 that swallows the Pong.
    data::MuxFrameDecoder dec{memory::defaultAllocator()};
    PongCounter counter;
    dec.setFrameHandler(&PongCounter::onFrame, &counter);
    ChunkedSource wire;
    wire.add({0x00});
    auto rest = pongFrame(7);
    rest.insert(rest.begin(), static_cast<uint8_t>(frame::Kind::Delimiter));
    wire.add(rest);

    EXPECT_EQ(pumpValue(dec, wire), 0u);
    EXPECT_EQ(pumpValue(dec, wire), 1u);
    EXPECT_EQ(counter.pongs, 1u);
    EXPECT_EQ(counter.last_seq, 7u);
}

TEST(MuxFrameDecoder, SplitDelimiterTailIsRetriedAfterAFailedAdvance)
{
    // Consuming the 0x55 fails once. The retry must still treat it as the
    // end of the Delimiter, not as the length of a frame.
    data::MuxFrameDecoder dec{memory::defaultAllocator()};
    PongCounter counter;
    dec.setFrameHandler(&PongCounter::onFrame, &counter);
    ChunkedSource wire;
    wire.fail_advances_at_delimiter = 1;
    wire.add({0x00});
    auto rest = pongFrame(9);
    rest.insert(rest.begin(), static_cast<uint8_t>(frame::Kind::Delimiter));
    wire.add(rest);

    EXPECT_EQ(pumpValue(dec, wire), 0u);
    auto failed = dec.pump(wire);
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error_t::IO_ERROR);
    EXPECT_EQ(pumpValue(dec, wire), 1u);
    EXPECT_EQ(counter.pongs, 1u);
    EXPECT_EQ(counter.last_seq, 9u);
}

TEST(MuxFrameDecoder, LonePaddingBeforeAFrameInTheNextReadStaysPadding)
{
    data::MuxFrameDecoder dec{memory::defaultAllocator()};
    PongCounter counter;
    dec.setFrameHandler(&PongCounter::onFrame, &counter);
    ChunkedSource wire;
    wire.add({0x00});
    wire.add(pongFrame(3));
    wire.add({0x00, 0x00});
    wire.add(pongFrame(4));

    for (int i = 0; i < 4; ++i) {
        pumpValue(dec, wire);
    }
    EXPECT_EQ(counter.pongs, 2u);
    EXPECT_EQ(counter.last_seq, 4u);
}

// A byte stream that, like a UART, waits whenever a read asks for more than
// has arrived. The decoder's caller does nothing else during such a wait.
class WaitingReader : public data::StreamReader {
public:
    void feed(const uint8_t* bytes, size_t len)
    {
        _pending.insert(_pending.end(), bytes, bytes + len);
    }
    lhal::v2::result_t<size_t> read(data::DataSpan dst) override
    {
        const size_t n = std::min(dst.size, _pending.size());
        if (n < dst.size) {
            ++waits;
            last_missing = dst.size - n;
        }
        std::memcpy(dst.data, _pending.data(), n);
        _pending.erase(_pending.begin(), _pending.begin() + static_cast<ptrdiff_t>(n));
        return n;
    }
    lhal::v2::result_t<size_t> readableBytes() override
    {
        return _pending.size();
    }

    size_t waits        = 0;
    size_t last_missing = 0;

private:
    std::vector<uint8_t> _pending;
};

class MuxDecoderOnWaitingStream : public ::testing::Test {
protected:
    MuxDecoderOnWaitingStream()
    {
        dec.setFrameHandler(
            [](void* ctx, const frame::View& view) { static_cast<std::vector<uint8_t>*>(ctx)->push_back(view.b3); },
            &seen);
    }
    static std::vector<uint8_t> ping(uint8_t seq, size_t payload_size = 0)
    {
        std::vector<uint8_t> payload(payload_size, 0xA5);
        std::vector<uint8_t> wire(frame::kMaxFrameSize);
        auto len =
            frame::encodeChecked({wire.data(), wire.size()}, frame::Kind::Ping, seq, {payload.data(), payload.size()});
        EXPECT_TRUE(len.has_value());
        wire.resize(len.has_value() ? len.value() : 0);
        return wire;
    }
    void feed(const std::vector<uint8_t>& bytes)
    {
        reader.feed(bytes.data(), bytes.size());
    }

    WaitingReader reader;
    std::array<uint8_t, 1024> scratch{};
    data::StreamSource wire{reader, data::DataSpan{scratch.data(), scratch.size()}};
    data::MuxFrameDecoder dec;
    std::vector<uint8_t> seen;
};

// Short frames queue up behind one another while the caller is busy. Waiting
// for a longest-possible frame each time would add a read timeout to each.
TEST_F(MuxDecoderOnWaitingStream, FramesThatHaveArrivedAreHandledWithoutWaiting)
{
    for (uint8_t i = 1; i <= 5; ++i) feed(ping(i, 2));

    EXPECT_EQ(pumpValue(dec, wire), 5u);
    EXPECT_EQ(seen, (std::vector<uint8_t>{1, 2, 3, 4, 5}));
    EXPECT_EQ(reader.waits, 0u);
}

// Under a steady stream the next frame has usually arrived in part. Waiting for
// it would keep the caller from answering the one it already has.
TEST_F(MuxDecoderOnWaitingStream, PumpReturnsRatherThanWaitForTheRestOfTheNextFrame)
{
    const auto second = ping(2, 200);
    for (size_t arrived : {size_t{1}, size_t{2}, size_t{100}, second.size() - 1}) {
        seen.clear();
        reader.waits = 0;
        feed(ping(1, 200));
        reader.feed(second.data(), arrived);
        EXPECT_EQ(pumpValue(dec, wire), 1u) << arrived;
        EXPECT_EQ(reader.waits, 0u) << arrived;

        reader.feed(second.data() + arrived, second.size() - arrived);
        EXPECT_EQ(pumpValue(dec, wire), 1u) << arrived;
        EXPECT_EQ(seen, (std::vector<uint8_t>{1, 2})) << arrived;
        EXPECT_EQ(reader.waits, 0u) << arrived;
    }
}

TEST_F(MuxDecoderOnWaitingStream, FirstWaitAsksOnlyForTheMissingPartOfTheFrame)
{
    const auto wire_bytes = ping(7, 20);
    reader.feed(wire_bytes.data(), 5);
    EXPECT_EQ(pumpValue(dec, wire), 0u);
    EXPECT_EQ(reader.last_missing, wire_bytes.size() - 5);

    reader.feed(wire_bytes.data() + 5, wire_bytes.size() - 5);
    EXPECT_EQ(pumpValue(dec, wire), 1u);
    EXPECT_EQ(seen, (std::vector<uint8_t>{7}));
}

TEST_F(MuxDecoderOnWaitingStream, ScratchSmallerThanTheFrameDoesNotWaitAgainAfterProgress)
{
    std::array<uint8_t, 64> small{};
    data::StreamSource narrow{reader, data::DataSpan{small.data(), small.size()}};
    const auto bytes = ping(9, 200);
    for (size_t i = 0; i < 2; ++i) {
        seen.clear();
        reader.waits = 0;
        feed(ping(1));
        reader.feed(bytes.data(), small.size() + 1);
        while (pumpValue(dec, narrow) != 0) {
        }
        EXPECT_LE(reader.waits, 1u);
        reader.feed(bytes.data() + small.size() + 1, bytes.size() - small.size() - 1);
        while (seen.size() < 2 && pumpValue(dec, narrow) != 0) {
        }
        EXPECT_EQ(seen, (std::vector<uint8_t>{1, 9}));
    }
}

TEST_F(MuxDecoderOnWaitingStream, LimitedSourcePassesOnWhatHasArrived)
{
    data::LimitedSource limited{wire, 1000};
    feed(ping(3, 2));
    EXPECT_EQ(pumpValue(dec, limited), 1u);
    EXPECT_EQ(seen, (std::vector<uint8_t>{3}));
    EXPECT_EQ(reader.waits, 0u);
}

// The frame has been handled; an error from waiting for the next one would hide it.
TEST_F(MuxDecoderOnWaitingStream, WaitingFifoIsNotWaitedOnAfterProgress)
{
    std::array<uint8_t, 64> buf{};
    data::WaitingFIFO fifo{buf.data(), buf.size(), 1};
    auto in          = fifo.reader();
    auto out         = fifo.writer();
    const auto bytes = ping(5, 2);
    ASSERT_TRUE(out.write(bytes.data(), bytes.size()).has_value());
    EXPECT_EQ(pumpValue(dec, in), 1u);
    EXPECT_EQ(seen, (std::vector<uint8_t>{5}));
    out.close();
}

TEST_F(MuxDecoderOnWaitingStream, AnIdleWireIsStillWaitedForOnce)
{
    EXPECT_EQ(pumpValue(dec, wire), 0u);
    EXPECT_EQ(reader.waits, 1u);
}

TEST(MuxFrameDecoder, MultipleStreams)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    auto* s0 = dec.createStream(0, 512);
    auto* s1 = dec.createStream(1, 512);
    ASSERT_NE(s0, nullptr);
    ASSERT_NE(s1, nullptr);

    uint8_t wire[frame::kMaxFrameSize * 2];
    size_t used        = 0;
    const uint8_t d0[] = {0x10, 0x11};
    const uint8_t d1[] = {0x20, 0x21, 0x22};
    used += frame::encodeData({wire, sizeof(wire)}, 0, {d0, sizeof(d0)}).value();
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 1, {d1, sizeof(d1)}).value();

    data::MemorySource wire_src{wire, used};
    size_t count = pumpValue(dec, wire_src);
    EXPECT_EQ(count, 2u);

    auto p0 = s0->peek(256);
    ASSERT_EQ(p0.value().size, sizeof(d0));
    EXPECT_EQ(::memcmp(p0.value().data, d0, sizeof(d0)), 0);

    auto p1 = s1->peek(256);
    ASSERT_EQ(p1.value().size, sizeof(d1));
    EXPECT_EQ(::memcmp(p1.value().data, d1, sizeof(d1)), 0);

    dec.releaseAll();
}

size_t g_owned_stream_allocs = 0;
size_t g_owned_stream_frees  = 0;
void* ownedStreamMalloc(size_t size, memory::usage_t)
{
    ++g_owned_stream_allocs;
    return std::malloc(size);
}
void ownedStreamFree(void* p)
{
    ++g_owned_stream_frees;
    std::free(p);
}

TEST(MuxFrameDecoder, RecreatingAnActiveOwnedStreamKeepsTheBufferItAlreadyUses)
{
    // The owned overload used to allocate before asking whether the stream
    // was already active. The raw overload then returned the existing Source
    // without adopting the new buffer, but owned_buf was overwritten anyway:
    // the buffer the ring actually uses lost its only owner, and
    // destroyStream() freed the unused replacement instead.
    static memory::Allocator alloc{memory::FallbackOps{ownedStreamMalloc, ownedStreamFree}};
    data::MuxFrameDecoder dec{alloc};
    const size_t base_allocs = g_owned_stream_allocs;
    const size_t base_frees  = g_owned_stream_frees;

    auto* first = dec.createStream(0, 256);
    ASSERT_NE(first, nullptr);
    const size_t after_first = g_owned_stream_allocs;
    EXPECT_GT(after_first, base_allocs);

    auto* again = dec.createStream(0, 1024);
    EXPECT_EQ(again, first) << "re-create handed out a different Source";
    EXPECT_EQ(g_owned_stream_allocs, after_first) << "re-create allocated a buffer the ring never adopts";

    dec.destroyStream(0);
    EXPECT_EQ(g_owned_stream_frees - base_frees, g_owned_stream_allocs - base_allocs)
        << "destroyStream left an owned buffer unfreed";
}

TEST(MuxFrameDecoder, UnknownStreamIdIsDropped)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    dec.createStream(0, 256);

    const uint8_t payload[] = {0xFF};
    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({wire, sizeof(wire)}, 5, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value());

    data::MemorySource wire_src{wire, encoded.value()};
    size_t count = pumpValue(dec, wire_src);
    EXPECT_EQ(count, 1u);

    auto* s0    = dec.source(0);
    auto peeked = s0->peek(256);
    EXPECT_EQ(peeked.value().size, 0u);

    dec.releaseAll();
}

TEST(MuxFrameDecoder, SkipsPaddingAndDelimiter)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    auto* src = dec.createStream(1, 256);
    ASSERT_NE(src, nullptr);

    uint8_t wire[64];
    size_t used             = 0;
    wire[used++]            = 0x00;  // padding
    wire[used++]            = 0x00;  // delimiter prefix
    wire[used++]            = 0x55;  // delimiter
    const uint8_t payload[] = {0x42};
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 1, {payload, sizeof(payload)}).value();

    data::MemorySource wire_src{wire, used};
    size_t count = pumpValue(dec, wire_src);
    EXPECT_EQ(count, 1u);

    auto peeked = src->peek(256);
    ASSERT_EQ(peeked.value().size, sizeof(payload));
    EXPECT_EQ(peeked.value().data[0], 0x42);

    dec.releaseAll();
}

TEST(MuxFrameDecoder, FrameHandlerCalledForNonData)
{
    auto& alloc = memory::defaultAllocator();
    data::MuxFrameDecoder dec{alloc};

    struct Ctx {
        int calls        = 0;
        frame::Kind kind = frame::Kind::Padding;
        uint8_t b3       = 0;
    } ctx;

    dec.setFrameHandler(
        [](void* c, const frame::View& v) {
            auto* p = static_cast<Ctx*>(c);
            p->calls++;
            p->kind = v.kind;
            p->b3   = v.b3;
        },
        &ctx);

    uint8_t wire[frame::kMaxFrameSize];
    auto encoded = frame::encodeChecked({wire, sizeof(wire)}, frame::Kind::Ping, 0x07, {});
    ASSERT_TRUE(encoded.has_value());

    data::MemorySource wire_src{wire, encoded.value()};
    size_t count = pumpValue(dec, wire_src);
    EXPECT_EQ(count, 1u);
    EXPECT_EQ(ctx.calls, 1);
    EXPECT_EQ(ctx.kind, frame::Kind::Ping);
    EXPECT_EQ(ctx.b3, 0x07);
}

TEST(MuxFrameDecoder, BlockStreamUsesTempBlocksUntilConsumed)
{
    memory::Allocator alloc;
    data::MuxFrameDecoder dec{alloc};

    auto* src = dec.createBlockStream(2);
    ASSERT_NE(src, nullptr);
    EXPECT_EQ(dec.source(2), src);

    uint8_t wire[frame::kMaxFrameSize * 3];
    size_t used        = 0;
    const uint8_t d0[] = {0x10, 0x11};
    const uint8_t d1[] = {0x20, 0x21, 0x22};
    const uint8_t d2[] = {0x30, 0x31, 0x32, 0x33};
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 2, {d0, sizeof(d0)}).value();
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 2, {d1, sizeof(d1)}).value();
    used += frame::encodeData({wire + used, sizeof(wire) - used}, 2, {d2, sizeof(d2)}).value();

    const size_t before = alloc.usedBlocks();
    data::MemorySource wire_src{wire, used};
    EXPECT_EQ(pumpValue(dec, wire_src), 3u);
    // Payloads share one one-block Temp run, so the first bytes do not free a block.
    EXPECT_EQ(alloc.usedBlocks(), before + 1u);

    uint8_t packed[sizeof(d0) + sizeof(d1) + sizeof(d2)];
    ::memcpy(packed, d0, sizeof(d0));
    ::memcpy(packed + sizeof(d0), d1, sizeof(d1));
    ::memcpy(packed + sizeof(d0) + sizeof(d1), d2, sizeof(d2));
    auto p = src->peek(sizeof(packed));
    ASSERT_TRUE(p.has_value());
    ASSERT_EQ(p.value().size, sizeof(packed));
    EXPECT_EQ(::memcmp(p.value().data, packed, sizeof(packed)), 0);
    EXPECT_EQ(alloc.usedBlocks(), before + 1u);
    ASSERT_TRUE(src->advance(p.value().size).has_value());
    EXPECT_EQ(alloc.usedBlocks(), before);

    dec.releaseAll();
}

TEST(MuxFrameDecoder, BlockStreamRejectsFallbackDespiteIndependentPoolUsageChange)
{
    memory::Allocator alloc{memory::FallbackOps{poolChangingMalloc, poolChangingFree}};
    data::MuxFrameDecoder dec{alloc};

    auto* src = dec.createBlockStream(2);
    ASSERT_NE(src, nullptr);

    uint8_t wire[frame::kMaxFrameSize];
    const uint8_t payload[] = {0x42};
    auto encoded            = frame::encodeData({wire, sizeof(wire)}, 2, {payload, sizeof(payload)});
    ASSERT_TRUE(encoded.has_value()) << "err=" << lhal::v2::error::toString(encoded.error());
    const size_t used = encoded.value();
    data::MemorySource wire_src{wire, used};

    void* held = alloc.allocate(memory::Allocator::tempPoolSize());
    ASSERT_NE(held, nullptr);
    ASSERT_TRUE(alloc.isTempPoolAllocation(held));
    g_pool_change_alloc           = &alloc;
    g_pool_change_held            = held;
    g_pool_change_fallback_allocs = 0;
    g_pool_change_fallback_frees  = 0;

    // A full pool cannot start a run. The decoder must refuse the payload
    // without adopting a fallback buffer, even though the hook would free
    // a pool block if fallback malloc ran.
    const size_t pumped  = pumpValue(dec, wire_src);
    void* remaining_held = g_pool_change_held;
    g_pool_change_alloc  = nullptr;
    g_pool_change_held   = nullptr;
    if (remaining_held != nullptr) {
        alloc.deallocate(remaining_held);
    }

    EXPECT_EQ(pumped, 0u);
    EXPECT_EQ(g_pool_change_fallback_allocs, 0u);
    EXPECT_EQ(g_pool_change_fallback_frees, 0u);
    EXPECT_EQ(alloc.usedBlocks(), 0u);
    auto peeked = src->peek(1);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_EQ(peeked.value().size, 0u);

    dec.releaseAll();
}

// ============================================================================
// MuxFrameEncoder + MuxFrameDecoder roundtrip
// ============================================================================

TEST(MuxFrameRoundtrip, EncodeDecodeEndToEnd)
{
    auto& alloc = memory::defaultAllocator();

    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};

    const uint8_t raw[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    data::MemorySource input{raw, sizeof(raw)};
    ASSERT_TRUE(enc.attach(0, input));
    uint8_t stream_id = 0;

    auto* rx_src = dec.createStream(stream_id, 512);
    ASSERT_NE(rx_src, nullptr);

    pumpValue(enc);
    size_t decoded = pumpValue(dec, enc.output());
    EXPECT_EQ(decoded, 1u);

    auto peeked = rx_src->peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, sizeof(raw));
    EXPECT_EQ(::memcmp(peeked.value().data, raw, sizeof(raw)), 0);

    enc.releaseAll();
    dec.releaseAll();
}

TEST(MuxFrameRoundtrip, LargeDataMultiFrame)
{
    auto& alloc = memory::defaultAllocator();

    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};

    std::array<uint8_t, 700> big{};
    for (size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource input{big.data(), big.size()};
    ASSERT_TRUE(enc.attach(0, input));
    uint8_t stream_id = 0;

    auto* rx_src = dec.createStream(stream_id, 1024);
    ASSERT_NE(rx_src, nullptr);

    while (!input.eof()) {
        pumpValue(enc);
        pumpValue(dec, enc.output());
    }

    size_t verified = 0;
    while (verified < big.size()) {
        auto peeked = rx_src->peek(1024);
        ASSERT_TRUE(peeked.has_value());
        if (peeked.value().size == 0) {
            break;
        }
        for (size_t i = 0; i < peeked.value().size; ++i) {
            EXPECT_EQ(peeked.value().data[i], static_cast<uint8_t>((verified + i) & 0xFF))
                << "at byte " << (verified + i);
        }
        verified += peeked.value().size;
        ASSERT_TRUE(rx_src->advance(peeked.value().size).has_value());
    }
    EXPECT_EQ(verified, big.size());

    enc.releaseAll();
    dec.releaseAll();
}

TEST(MuxFrameRoundtrip, ControlFrameEndToEnd)
{
    auto& alloc = memory::defaultAllocator();

    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};

    struct Ctx {
        int calls        = 0;
        frame::Kind kind = frame::Kind::Padding;
        uint8_t b3       = 0;
        size_t payload   = 0;
    } ctx;

    dec.setFrameHandler(
        [](void* c, const frame::View& v) {
            auto* p = static_cast<Ctx*>(c);
            p->calls++;
            p->kind    = v.kind;
            p->b3      = v.b3;
            p->payload = v.payload.size;
        },
        &ctx);

    const uint8_t body[] = {0xDE, 0xAD};
    ASSERT_TRUE(enc.writeFrame(frame::Kind::Request, 0x03, {body, sizeof(body)}).has_value());

    pumpValue(dec, enc.output());
    EXPECT_EQ(ctx.calls, 1);
    EXPECT_EQ(ctx.kind, frame::Kind::Request);
    EXPECT_EQ(ctx.b3, 0x03);
    EXPECT_EQ(ctx.payload, sizeof(body));

    enc.releaseAll();
    dec.releaseAll();
}

// A wire whose next advance() fails once, then behaves normally.
class FailFirstAdvanceSource : public data::Source {
public:
    explicit FailFirstAdvanceSource(data::Source& inner) : _inner{inner}
    {
    }

    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        return _inner.peek(max_len);
    }

    lhal::v2::result_t<void> advance(size_t n) override
    {
        if (_fail) {
            _fail = false;
            return lhal::v2::make_unexpected(error_t::IO_ERROR);
        }
        return _inner.advance(n);
    }

    bool eof() const override
    {
        return _inner.eof();
    }

private:
    data::Source& _inner;
    bool _fail = true;
};

TEST(MuxFrameDecoder, DataLeftOnTheWireByAFailedAdvanceIsCountedOnce)
{
    // The consumed count is the Credit acknowledgement. The same frame read
    // again after a failed advance must not be acknowledged twice.
    data::MuxFrameDecoder dec{memory::defaultAllocator()};
    uint8_t buf[frame::kMaxFrameSize];
    const uint8_t byte = 0x61;
    auto n             = frame::encodeData({buf, sizeof(buf)}, 9, {&byte, 1});
    ASSERT_TRUE(n.has_value());
    data::MemorySource wire{buf, n.value()};
    FailFirstAdvanceSource failing{wire};

    auto first = dec.pump(failing);
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(dec.dataFramesConsumedTotal(), 0u);
    EXPECT_EQ(pumpValue(dec, failing), 1u);
    EXPECT_EQ(dec.dataFramesConsumedTotal(), 1u);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
