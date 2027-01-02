// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"
#include "lhal/v2/variants/frameworks/remote/hal/gpio/gpio.hpp"

using namespace test_mux_remote;

namespace {

TEST(MuxRemoteRequest, HostPrependsOptionalWaitWithoutReencodingScript)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    static constexpr uint8_t table[]{2, 0x81, 9, 0};
    ASSERT_TRUE(session.request({table, sizeof(table)}).has_value());
    ASSERT_TRUE(session.request({table, sizeof(table)}, bus::WaitFor::us(0x12345678)).has_value());
    ASSERT_TRUE(session.request({table, sizeof(table)}, bus::WaitFor::us(0)).has_value());
    ASSERT_EQ(peer.request_payloads.size(), 3u);
    EXPECT_EQ(peer.request_payloads[0], (std::vector<uint8_t>{0, 2, 0x81, 9, 0}));
    EXPECT_EQ(peer.request_payloads[1], (std::vector<uint8_t>{1, 0x78, 0x56, 0x34, 0x12, 2, 0x81, 9, 0}));
    EXPECT_EQ(peer.request_payloads[2], (std::vector<uint8_t>{1, 0, 0, 0, 0, 2, 0x81, 9, 0}));
}

TEST(MuxRemoteCallbackLifetime, SessionAndAdapterUnregisterFromALongerLivedDecoder)
{
    // Both classes hand the decoder a raw `this` at construction. The decoder
    // belongs to the caller and can outlive them, so a registration left
    // behind is a pump() away from calling into freed storage. clearing is
    // observable without touching dead memory: nothing may still answer to
    // the destroyed object's address.
    SessionPair pair;
    uintptr_t session_addr_val = 0;
    {
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        void* const session_addr = &session;
        session_addr_val         = reinterpret_cast<uintptr_t>(session_addr);
        // The constructor registered; prove that before relying on it below.
        EXPECT_TRUE(pair.dec_a.clearFrameHandler(session_addr)) << "the session did not register itself";
        EXPECT_TRUE(pair.dec_a.clearStaleDataObserver(session_addr));
        pair.dec_a.setFrameHandler([](void*, const frame::View&) {}, session_addr);
        pair.dec_a.setStaleDataObserver([](void*, uint8_t) {}, session_addr);
    }
    // Comparing the address is safe; dereferencing it would not be. A `true`
    // here means the decoder would still have dispatched into dead storage.
    void* const dead_session_addr = reinterpret_cast<void*>(session_addr_val);
    EXPECT_FALSE(pair.dec_a.clearFrameHandler(dead_session_addr))
        << "the decoder still holds the destroyed session as its frame-handler context";
    EXPECT_FALSE(pair.dec_a.clearStaleDataObserver(dead_session_addr))
        << "the decoder still holds the destroyed session as its stale-data context";

    uintptr_t adapter_addr_val = 0;
    {
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        void* const adapter_addr = &adapter;
        adapter_addr_val         = reinterpret_cast<uintptr_t>(adapter_addr);
        EXPECT_TRUE(pair.dec_b.clearFrameHandler(adapter_addr)) << "the adapter did not register itself";
        pair.dec_b.setFrameHandler([](void*, const frame::View&) {}, adapter_addr);
    }
    void* const dead_adapter_addr = reinterpret_cast<void*>(adapter_addr_val);
    EXPECT_FALSE(pair.dec_b.clearFrameHandler(dead_adapter_addr))
        << "the decoder still holds the destroyed adapter as its frame-handler context";
}

TEST(MuxRemoteCallbackLifetime, TeardownKeepsASuccessorRegistration)
{
    // Why the clear is conditional: an unconditional one would unhook whoever
    // registered after the dying object, which is exactly the handover a
    // reconnect performs.
    SessionPair pair;
    struct Successor {
        uint32_t frames = 0;
    } successor;

    {
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        pair.dec_a.setFrameHandler([](void* ctx, const frame::View&) { ++static_cast<Successor*>(ctx)->frames; },
                                   &successor);
        pair.dec_a.setStaleDataObserver([](void*, uint8_t) {}, &successor);
    }

    // The successor is still the registered context after the session died.
    const uint8_t payload[] = {0x01, 0x02};
    ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Response, 0, {payload, sizeof(payload)}).has_value());
    pair.pump();
    EXPECT_EQ(successor.frames, 1u) << "the destructor unhooked a registration it did not own";
    EXPECT_TRUE(pair.dec_a.clearStaleDataObserver(&successor));
}

// A receive wire that hands over its frames one per decoder pass, as a
// transport whose read never waits delivers them: after a frame is read,
// the next peek finds nothing, and only the peek after that sees the next
// frame. `idle_reads` empty reads come before the first frame.
class TrickleWire : public data::Source {
public:
    size_t idle_reads = 0;
    size_t reads      = 0;

    void add(frame::Kind kind, uint8_t b3)
    {
        uint8_t buf[frame::kMaxFrameSize];
        auto n = frame::encodeChecked({buf, sizeof(buf)}, kind, b3, {});
        ASSERT_TRUE(n.has_value());
        _frames.emplace_back(buf, buf + n.value());
    }
    // Any bytes, handed over as one read.
    void addRaw(std::vector<uint8_t> bytes)
    {
        _frames.push_back(std::move(bytes));
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        ++reads;
        if (idle_reads > 0) {
            --idle_reads;
            return data::ConstDataSpan{};
        }
        if (_offset >= _current.size()) {
            if (!_open || _frames.empty()) {
                _open = true;
                return data::ConstDataSpan{};
            }
            _current = std::move(_frames.front());
            _frames.pop_front();
            _offset = 0;
            _open   = false;
        }
        const size_t left = _current.size() - _offset;
        return data::ConstDataSpan{_current.data() + _offset, left < max_len ? left : max_len};
    }
    result_t<void> advance(size_t n) override
    {
        _offset += n;
        return {};
    }
    bool eof() const override
    {
        return false;
    }

private:
    std::deque<std::vector<uint8_t>> _frames;
    std::vector<uint8_t> _current;
    size_t _offset = 0;
    bool _open     = true;
};

TEST(MuxRemoteSession, AwaitWithoutPeerPollPausesWhileTheWireIsIdle)
{
    // Without an in-process peer the transport reads without waiting, so
    // a pass in which nothing moved must pause instead of spinning.
    SessionPair pair;
    TrickleWire rx;
    rx.idle_reads = 50;
    rx.add(frame::Kind::Pong, 0);  // the first seq of a fresh session
    remote::RemoteSession session{pair.enc_a, pair.dec_a, rx, pair.wire_ab.sink()};

    ASSERT_TRUE(session.ping().has_value());
    // The first pass sends the initial Credit, so it is not idle; each of
    // the other 49 empty reads is.
    EXPECT_EQ(session.idleWaitCount(), 49u);
}

TEST(MuxRemoteSession, AwaitWithoutPeerPollDoesNotPauseWhileFramesArrive)
{
    // Each pass decodes one frame that is not the awaited answer. Received
    // frames are progress, so no pass may pause.
    constexpr size_t kFrames = 300;
    SessionPair pair;
    TrickleWire rx;
    for (size_t i = 0; i < kFrames; ++i) {
        rx.add(frame::Kind::Credit, 8);
    }
    rx.add(frame::Kind::Pong, 0);
    remote::RemoteSession session{pair.enc_a, pair.dec_a, rx, pair.wire_ab.sink()};

    ASSERT_TRUE(session.ping().has_value());
    EXPECT_EQ(session.idleWaitCount(), 0u);
    EXPECT_GE(rx.reads, kFrames);
}

TEST(MuxRemoteSession, AwaitReadsAnAnswerAfterADelimiterSplitAcrossReads)
{
    // A read that does not wait can return the 0x00 of a Delimiter alone.
    // The 0x55 in the next read must finish it, not start a frame of
    // length 0x55 that swallows the Pong.
    SessionPair pair;
    TrickleWire rx;
    rx.addRaw({0x00});
    uint8_t pong[frame::kMaxFrameSize];
    auto n = frame::encodeChecked({pong, sizeof(pong)}, frame::Kind::Pong, 0, {});
    ASSERT_TRUE(n.has_value());
    std::vector<uint8_t> rest{static_cast<uint8_t>(frame::Kind::Delimiter)};
    rest.insert(rest.end(), pong, pong + n.value());
    rx.addRaw(rest);
    remote::RemoteSession session{pair.enc_a, pair.dec_a, rx, pair.wire_ab.sink()};
    session.setConfig([] {
        remote::RemoteSession::Config cfg;
        cfg.response_timeout_ms = 200;
        return cfg;
    }());

    EXPECT_TRUE(session.ping().has_value());
}

TEST(MuxRemoteSession, AwaitDoesNotPauseWhileASinkTakesAPayloadInParts)
{
    // The Sink takes one byte per pump, so each pass completes no frame but
    // still moves bytes. Those passes must not pause.
    class OneBytePerPumpSink : public data::Sink {
    public:
        std::vector<uint8_t> bytes;
        result_t<data::DataSpan> reserve(size_t max_len) override
        {
            _ready = !_ready;
            if (!_ready || max_len == 0) {
                return data::DataSpan{};
            }
            return data::DataSpan{&_slot, 1};
        }
        result_t<void> commit(size_t n) override
        {
            if (n > 0) bytes.push_back(_slot);
            return {};
        }
        bool closed() const override
        {
            return false;
        }

    private:
        uint8_t _slot = 0;
        bool _ready   = false;
    };

    SessionPair pair;
    TrickleWire rx;
    OneBytePerPumpSink sink;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, rx, pair.wire_ab.sink()};
    const uint8_t id = session.attachStream(nullptr, &sink);
    ASSERT_NE(id, 0xFF);
    uint8_t payload[24];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = static_cast<uint8_t>(0x60 + i);
    uint8_t data_frame[frame::kMaxFrameSize];
    auto n = frame::encodeData({data_frame, sizeof(data_frame)}, id, {payload, sizeof(payload)});
    ASSERT_TRUE(n.has_value());
    rx.addRaw(std::vector<uint8_t>(data_frame, data_frame + n.value()));
    rx.add(frame::Kind::Pong, 0);

    ASSERT_TRUE(session.ping().has_value());
    ASSERT_EQ(sink.bytes.size(), sizeof(payload));
    EXPECT_EQ(::memcmp(sink.bytes.data(), payload, sizeof(payload)), 0);
    EXPECT_EQ(session.idleWaitCount(), 0u);
}

// Data frames on a wire, decoded from its current contents.
static std::vector<std::vector<uint8_t>> dataPayloadsOn(data::Source& wire)
{
    std::vector<std::vector<uint8_t>> payloads;
    for (;;) {
        auto bytes = wire.peek(frame::kMaxFrameSize);
        if (!bytes.has_value() || bytes.value().size == 0) break;
        frame::View view;
        auto decoded = frame::decode(bytes.value(), view);
        if (decoded.consumed == 0) break;
        if (decoded.status == frame::DecodeStatus::Ok && view.kind == frame::Kind::Data) {
            payloads.emplace_back(view.payload.data, view.payload.data + view.payload.size);
        }
        (void)wire.advance(decoded.consumed);
    }
    return payloads;
}

static std::vector<uint8_t> encodedFrame(frame::Kind kind, uint8_t b3)
{
    uint8_t buf[frame::kMaxFrameSize];
    auto n = frame::encodeChecked({buf, sizeof(buf)}, kind, b3, {});
    return n.has_value() ? std::vector<uint8_t>(buf, buf + n.value()) : std::vector<uint8_t>{};
}

static void putOnWire(data::Sink& wire, const std::vector<uint8_t>& bytes)
{
    auto rsv = wire.reserve(bytes.size());
    ASSERT_TRUE(rsv.has_value());
    ASSERT_GE(rsv.value().size, bytes.size());
    ::memcpy(rsv.value().data, bytes.data(), bytes.size());
    ASSERT_TRUE(wire.commit(bytes.size()).has_value());
}

TEST(MuxRemoteSession, PollReadsTheAdvertisedCreditBeforeEncodingData)
{
    // One credit is left, and the peer's Credit(2) is already on the wire.
    // Encoding before reading would send one frame on the old count and
    // two more on the new one: three, against a grant of two.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    pair.enc_a.updateRemoteCredit(1);
    std::vector<uint8_t> raw(3 * frame::kMaxDataPayload, 0x5a);
    data::MemorySource tx{raw.data(), raw.size()};
    ASSERT_NE(session.attachStream(&tx, nullptr), 0xFF);
    putOnWire(pair.wire_ba.sink(), encodedFrame(frame::Kind::Credit, 2));

    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(dataPayloadsOn(pair.wire_ab.source()).size(), 2u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
}

TEST(MuxRemoteSession, DataSentAfterTheAnswerLeavesBeforeTheWaitReturns)
{
    // The answer arrives with the Credit that lets the waiting Data go.
    // That Data is written after the read, so a transport that holds
    // writes until its next read must still be pushed before returning.
    SessionPair pair;
    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};
    pair.enc_a.updateRemoteCredit(0);
    const uint8_t payload[8]{1, 2, 3, 4, 5, 6, 7, 8};
    data::MemorySource tx{payload, sizeof(payload)};
    ASSERT_NE(session.attachStream(&tx, nullptr), 0xFF);
    auto answer = encodedFrame(frame::Kind::Credit, 1);
    auto pong   = encodedFrame(frame::Kind::Pong, 0);
    answer.insert(answer.end(), pong.begin(), pong.end());
    putOnWire(pair.wire_ba.sink(), answer);

    ASSERT_TRUE(session.ping().has_value());
    auto sent = dataPayloadsOn(pair.wire_ab.source());
    ASSERT_EQ(sent.size(), 1u);
    EXPECT_EQ(sent[0], std::vector<uint8_t>(payload, payload + sizeof(payload)));
}

static std::vector<uint8_t> encodedCredit(uint8_t free_blocks, std::vector<uint8_t> payload)
{
    uint8_t buf[frame::kMaxFrameSize];
    auto n =
        frame::encodeChecked({buf, sizeof(buf)}, frame::Kind::Credit, free_blocks, {payload.data(), payload.size()});
    return n.has_value() ? std::vector<uint8_t>(buf, buf + n.value()) : std::vector<uint8_t>{};
}

static std::vector<uint8_t> encodedCreditAck(uint8_t free_blocks, uint16_t ack)
{
    return encodedCredit(free_blocks, {static_cast<uint8_t>(ack & 0xFF), static_cast<uint8_t>(ack >> 8)});
}

struct WireCredit {
    uint8_t free_blocks;
    std::vector<uint8_t> payload;
};

// Credit frames on a wire, decoded from its current contents.
static std::vector<WireCredit> creditsOn(data::Source& wire)
{
    std::vector<WireCredit> credits;
    for (;;) {
        auto bytes = wire.peek(frame::kMaxFrameSize);
        if (!bytes.has_value() || bytes.value().size == 0) break;
        frame::View view;
        auto decoded = frame::decode(bytes.value(), view);
        if (decoded.consumed == 0) break;
        if (decoded.status == frame::DecodeStatus::Ok && view.kind == frame::Kind::Credit) {
            credits.push_back(
                {view.b3, std::vector<uint8_t>(view.payload.data, view.payload.data + view.payload.size)});
        }
        (void)wire.advance(decoded.consumed);
    }
    return credits;
}

TEST(MuxRemoteSession, CreditAckKeepsFramesInFlightOutOfTheNextGrant)
{
    // Two reports of the same free count arrive within one round trip. The
    // second must not grant the ten frames the first one already allowed.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    std::vector<uint8_t> raw(14 * frame::kMaxDataPayload, 0x5a);
    data::MemorySource tx{raw.data(), raw.size()};
    ASSERT_NE(session.attachStream(&tx, nullptr), 0xFF);

    putOnWire(pair.wire_ba.sink(), encodedCreditAck(10, 0));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(dataPayloadsOn(pair.wire_ab.source()).size(), 10u);

    putOnWire(pair.wire_ba.sink(), encodedCreditAck(10, 0));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(dataPayloadsOn(pair.wire_ab.source()).size(), 0u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);

    // Four consumed and six still in flight leave four of the ten.
    putOnWire(pair.wire_ba.sink(), encodedCreditAck(10, 4));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(dataPayloadsOn(pair.wire_ab.source()).size(), 4u);
}

TEST(MuxRemoteSession, CreditWithoutAFullAckIsTakenAsTheGrant)
{
    // An empty payload is the older form; a 1-byte one cannot hold the
    // acknowledgement and is applied the same way rather than dropped.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    putOnWire(pair.wire_ba.sink(), encodedCredit(3, {0x05}));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_TRUE(pair.enc_a.creditGated());
    EXPECT_EQ(pair.enc_a.remoteCredit(), 3u);

    putOnWire(pair.wire_ba.sink(), encodedCredit(6, {}));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(pair.enc_a.remoteCredit(), 6u);
}

TEST(MuxRemoteSession, HelloHoldsDataUntilTheAnchoringCredit)
{
    // hello() re-anchors the Credit acknowledgement: the server may have
    // restarted and count from zero again. A stream that has data when
    // hello() runs must not send it on the old grant before the anchoring
    // Credit arrives, or those frames would be taken as consumed and granted
    // a second time.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    putOnWire(pair.wire_ba.sink(), encodedCreditAck(10, 0));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(pair.enc_a.remoteCredit(), 10u);

    std::vector<uint8_t> raw(4 * frame::kMaxDataPayload, 0x5a);
    data::MemorySource tx{raw.data(), raw.size()};
    ASSERT_NE(session.attachStream(&tx, nullptr), 0xFF);
    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    EXPECT_EQ(pair.dec_b.dataFramesConsumedTotal(), 0u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);

    // A restarted server whose count is 2 anchors the base; the stream then
    // goes out against the full grant.
    putOnWire(pair.wire_ba.sink(), encodedCreditAck(10, 2));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(pair.dec_b.dataFramesConsumedTotal(), 4u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 6u);
}

TEST(MuxRemoteSession, HelloSendsItsCreditAgainAfterHelloReq)
{
    // The server re-anchors on HelloReq and holds its Data at zero until a
    // Credit from this side arrives. If the last one was lost, nothing in
    // this side's state changes, so only hello() itself can resend it. A
    // decoder without a temp pool keeps the advertised count fixed at zero.
    mem::Allocator no_pool;
    data::MuxFrameDecoder dec{no_pool};
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, dec, pair.wire_ba.source(), pair.wire_ab.sink()};
    struct Peer {
        ScriptCapturePeer inner;
        bool hello_seen          = false;
        int credits_after_hello  = 0;
        int credits_before_hello = 0;
    } peer{ScriptCapturePeer{pair.enc_b}};
    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* p = static_cast<Peer*>(ctx);
            if (view.kind == frame::Kind::Credit) {
                ++(p->hello_seen ? p->credits_after_hello : p->credits_before_hello);
            }
            if (view.kind == frame::Kind::HelloReq) {
                p->hello_seen = true;
            }
            p->inner.handle(view);
        },
        &peer);
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            pumpValue(p->dec_b, p->wire_ab.source());
            pumpValue(p->enc_b);
            SessionPair::transfer(p->enc_b.output(), p->wire_ba.sink());
        },
        &pair);

    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(peer.credits_before_hello, 1);
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(peer.credits_before_hello, 1);

    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(peer.credits_after_hello, 1);
}

TEST(MuxRemoteSession, HelloKeepsTheGrantOfAPeerWithoutAck)
{
    // A server that sends the older absolute-only Credit does not send one
    // again for a handshake; the grant it last gave must survive hello().
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    putOnWire(pair.wire_ba.sink(), encodedCredit(4, {}));
    ASSERT_TRUE(session.poll().has_value());
    EXPECT_EQ(pair.enc_a.remoteCredit(), 4u);

    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    EXPECT_EQ(pair.enc_a.remoteCredit(), 4u);
}

TEST(MuxRemoteServerAdapter, HelloReqUnderExternalPollReadvertisesThroughTheWireService)
{
    // With the adapter under external poll, the wire service decodes and
    // advertises with its own notifier; the adapter only handles frames.
    // The readvertise asked for by HelloReq must reach that notifier.
    SessionPair pair;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setExternalPoll(true);
    remote::RemoteWireService wire_service{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    lhal::v2::service::ServiceRunner runner;
    ASSERT_TRUE(runner.add(wire_service).has_value());
    const lhal::v2::service::ServiceContext ctx{0, 0};
    auto run = [&] {
        auto r = runner.runOnce(ctx);
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    };

    run();
    EXPECT_EQ(creditsOn(pair.wire_ba.source()).size(), 1u);
    run();
    EXPECT_EQ(creditsOn(pair.wire_ba.source()).size(), 0u);

    putOnWire(pair.wire_ab.sink(), encodedFrame(frame::Kind::HelloReq, 1));
    run();
    auto readvertised = creditsOn(pair.wire_ba.source());
    ASSERT_EQ(readvertised.size(), 1u);
    EXPECT_EQ(readvertised[0].payload.size(), 2u);
    ASSERT_TRUE(runner.remove(wire_service).has_value());
}

TEST(MuxRemoteServerAdapter, AdvertisesTheConsumedCountAsAnAck)
{
    SessionPair pair;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};

    ASSERT_TRUE(adapter.service().has_value());
    auto first = creditsOn(pair.wire_ba.source());
    ASSERT_EQ(first.size(), 1u);
    EXPECT_EQ(first[0].payload, (std::vector<uint8_t>{0x00, 0x00}));

    // Data for a stream nobody opened is still consumed (and dropped).
    const uint8_t byte = 0x33;
    for (int i = 0; i < 3; ++i) {
        uint8_t data_frame[frame::kMaxFrameSize];
        auto n = frame::encodeData({data_frame, sizeof(data_frame)}, 9, {&byte, 1});
        ASSERT_TRUE(n.has_value());
        putOnWire(pair.wire_ab.sink(), std::vector<uint8_t>(data_frame, data_frame + n.value()));
    }
    ASSERT_TRUE(adapter.service().has_value());
    auto later = creditsOn(pair.wire_ba.source());
    ASSERT_FALSE(later.empty());
    EXPECT_EQ(pair.dec_b.dataFramesConsumedTotal(), 3u);
    EXPECT_EQ(later.back().payload, (std::vector<uint8_t>{0x03, 0x00}));
}

TEST(MuxRemoteServerAdapter, AppliesTheCreditAckAndReanchorsOnHelloReq)
{
    SessionPair pair;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    ASSERT_TRUE(adapter.service().has_value());
    (void)creditsOn(pair.wire_ba.source());

    putOnWire(pair.wire_ab.sink(), encodedCreditAck(10, 0));
    ASSERT_TRUE(adapter.service().has_value());
    EXPECT_EQ(pair.enc_b.remoteCredit(), 10u);

    // Stream responses are queued with writeFrame() and stay in flight.
    const uint8_t byte = 0x44;
    for (int i = 0; i < 6; ++i) {
        ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Data, 1, {&byte, 1}).has_value());
    }
    EXPECT_EQ(pair.enc_b.remoteCredit(), 4u);
    putOnWire(pair.wire_ab.sink(), encodedCreditAck(10, 0));
    ASSERT_TRUE(adapter.service().has_value());
    EXPECT_EQ(pair.enc_b.remoteCredit(), 4u);
    (void)dataPayloadsOn(pair.wire_ba.source());

    // A new client says hello; its count starts over. Against the old base
    // Credit(10, 1) would read as five in flight.
    putOnWire(pair.wire_ab.sink(), encodedFrame(frame::Kind::HelloReq, 1));
    ASSERT_TRUE(adapter.service().has_value());
    // Data waits for the anchoring Credit.
    EXPECT_EQ(pair.enc_b.remoteCredit(), 0u);
    auto readvertised = creditsOn(pair.wire_ba.source());
    ASSERT_EQ(readvertised.size(), 1u);
    EXPECT_EQ(readvertised[0].payload.size(), 2u);

    putOnWire(pair.wire_ab.sink(), encodedCreditAck(10, 1));
    ASSERT_TRUE(adapter.service().has_value());
    EXPECT_EQ(pair.enc_b.remoteCredit(), 10u);
}

TEST(MuxRemoteSession, ResetLeavesBeforeAFailingStreamSourceIsEncoded)
{
    // A queued Reset goes to the wire before the encoder reads the stream
    // sources, so a source that fails cannot hold the Reset back.
    class FailingSource : public data::Source {
    public:
        result_t<data::ConstDataSpan> peek(size_t) override
        {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        result_t<void> advance(size_t) override
        {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        bool eof() const override
        {
            return false;
        }
    };

    SessionPair pair;
    FailingSource failing;
    // A transport that holds writes until its next read, like the POSIX
    // UART: the Reset must also get past that buffer before the error.
    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};
    ASSERT_NE(session.attachStream(&failing, nullptr), 0xFF);

    auto reset = session.reset();
    EXPECT_FALSE(reset.has_value());  // the source error is still reported

    auto sent = pair.wire_ab.source().peek(frame::kMaxFrameSize);
    ASSERT_TRUE(sent.has_value());
    frame::View view;
    auto decoded = frame::decode(sent.value(), view);
    ASSERT_EQ(decoded.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Control);
}

TEST(MuxRemoteSession, AwaitWithPeerPollCollectsTheAnswerInTheSameIteration)
{
    // The in-process peer answers inside its poll; the second pump of the
    // same iteration reads that answer, so the peer is polled once.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    struct Peer {
        SessionPair* pair = nullptr;
        size_t polls      = 0;
    } peer{&pair};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<Peer*>(ctx);
            ++p->polls;
            // Server side only: the session's own decoder is left to the
            // session.
            pumpValue(p->pair->dec_b, p->pair->wire_ab.source());
            pumpValue(p->pair->enc_b);
            SessionPair::transfer(p->pair->enc_b.output(), p->pair->wire_ba.sink());
        },
        &peer);
    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Ping) {
                (void)static_cast<data::MuxFrameEncoder*>(ctx)->writeFrame(frame::Kind::Pong, view.b3, {});
            }
        },
        &pair.enc_b);

    ASSERT_TRUE(session.ping().has_value());
    EXPECT_EQ(peer.polls, 1u);
}

TEST(MuxRemoteSession, RequestResponseRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::Request) {
                uint8_t resp[] = {0xDE, 0xAD};
                (void)s->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
            }
        },
        &server_ctx);

    const uint8_t script[] = {0x00};
    auto r                 = session.request({script, sizeof(script)});
    ASSERT_TRUE(r.has_value());

    auto resp = session.lastResponse();
    ASSERT_EQ(resp.size, 2u);
    EXPECT_EQ(resp.data[0], 0xDE);
    EXPECT_EQ(resp.data[1], 0xAD);
}

TEST(MuxRemoteSession, RequestNoResponseFlushesCoalescingTransport)
{
    SessionPair pair;

    // Wrap A's outgoing wire (wire_ab) and incoming wire (wire_ba) with a
    // coalescing transport so this test reproduces the real POSIX UART
    // pairing: reading flushes pending writes on the same connection.
    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};

    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};

    const uint8_t script[] = {0x00};
    auto r                 = session.requestNoResponse({script, sizeof(script)});
    ASSERT_TRUE(r.has_value());

    // The frame must reach the peer's wire on its own. A regression here
    // (a bare flushTx() with no read-side pump) leaves fire-and-forget
    // writes stranded in the coalescing buffer until some unrelated later
    // read happens to flush them — this is what made plain `gpio wr`
    // silently never reach the device on a generic-server Core2
    // (HIL finding; `gpio mode`/`gpio rawrd` use request(),
    // which always follows with a blocking read and so never hit this).
    auto peeked = pair.wire_ab.source().peek(64);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_GT(peeked.value().size, 0u);
}

TEST(MuxRemoteSession, ResetFlushesCoalescingTransport)
{
    SessionPair pair;

    CoalescingWire wire{pair.wire_ab.sink(), pair.wire_ba.source()};
    CoalescingSink coalescing_sink{wire};
    CoalescingSource coalescing_source{wire};

    remote::RemoteSession session{pair.enc_a, pair.dec_a, coalescing_source, coalescing_sink};

    auto r = session.reset();
    ASSERT_TRUE(r.has_value());

    // Reset is also fire-and-forget. It must not be stranded in the same
    // coalescing buffer path that previously broke requestNoResponse().
    auto peeked = pair.wire_ab.source().peek(64);
    ASSERT_TRUE(peeked.has_value());
    EXPECT_GT(peeked.value().size, 0u);
}

TEST(MuxRemoteSession, HelloRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::HelloReq) {
                uint8_t caps[] = {remote::kProtocolVersion,
                                  remote::kHelloFlagWaitAndOutcome,
                                  0,
                                  6,
                                  remote::kHelloExtensionWaitAndOutcome,
                                  4,
                                  0xe8,
                                  3,
                                  0,
                                  0};
                (void)s->enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            }
        },
        &server_ctx);

    auto r = session.hello();
    ASSERT_TRUE(r.has_value());

    auto resp = session.lastResponse();
    ASSERT_EQ(resp.size, 10u);
    EXPECT_EQ(resp.data[0], remote::kProtocolVersion);
    EXPECT_TRUE(session.peerWaitOutcome());
    EXPECT_EQ(session.peerIntervalLimitMs(), 1000u);
}

TEST(MuxRemoteSession, PingRoundtrip)
{
    SessionPair pair;

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);

    struct ServerCtx {
        data::MuxFrameEncoder* enc = nullptr;
    } server_ctx;
    server_ctx.enc = &pair.enc_b;

    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* s = static_cast<ServerCtx*>(ctx);
            if (view.kind == frame::Kind::Ping) {
                (void)s->enc->writeFrame(frame::Kind::Pong, view.b3, {});
            }
        },
        &server_ctx);

    auto r = session.ping();
    ASSERT_TRUE(r.has_value());
}

TEST(RemoteTransferWire, BusRemoteScriptsMatchLegacyOpcodeBytes)
{
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        cfg.freq                   = 400000;
        cfg.stall_limit            = ::lhal::v2::bus::WaitFor::ms(33);
        cfg.address                = 0x52;
        cfg.use_restart            = true;
        cfg.register_address_bytes = 1;
        i2c::TransferDesc desc;
        desc.prefix_len = 2;
        desc.prefix[0]  = 0x10;
        desc.prefix[1]  = 0x20;
        uint8_t tx[]    = {0xA1, 0xA2, 0xA3};
        uint8_t rx[4]   = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        auto r = transferI2cThroughAccessor(bus, cfg, desc, &src, sizeof(tx), &dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_EQ(peer.requests[0], expectedConfigScript(0, cfg));
        EXPECT_EQ(peer.requests[1], expectedAtomicTransferScript(0, desc, {tx, sizeof(tx)}, sizeof(rx)));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        spi::Bus_remote bus{session, 1};
        spi::MasterAccessConfig cfg{};
        spi::TransferDesc desc;
        desc.dc_level_valid = true;
        desc.dc_level       = false;
        desc.command        = 0x11223344;
        desc.address        = 0x55667788;
        desc.command_bytes  = 2;
        desc.address_bytes  = 3;
        desc.dummy_cycles   = 5;
        uint8_t tx[]        = {0x01, 0x02};
        uint8_t rx[2]       = {};
        spi::MasterAccessor accessor{bus, cfg};
        auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
        ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
        auto r = accessor.transfer(desc, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        auto ended = accessor.endAccess();
        ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
            << "err=" << error::toString(lhal_test_support::resultOperation(ended));
        ASSERT_EQ(peer.requests.size(), 3u);
        EXPECT_EQ(peer.requests[0], expectedSpiBeginScript(1, cfg));
        EXPECT_EQ(peer.requests[1], expectedAtomicTransferScript(1, desc, {tx, sizeof(tx)}, sizeof(rx)));
        EXPECT_EQ(peer.requests[2], expectedSpiEndScript(1));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2s::Bus_remote bus{session, 2};
        i2s::AccessConfig cfg{};
        cfg.sample_rate_hz  = 44100;
        cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(91);
        cfg.read_timeout    = lhal::v2::bus::WaitFor::ms(92);
        cfg.bits_per_sample = 16;
        cfg.channels        = 2;
        uint8_t tx[]        = {0x31, 0x32, 0x33, 0x34};
        uint8_t rx[3]       = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        i2s::Accessor accessor{bus, cfg};
        auto r = accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        EXPECT_EQ(r->tx, sizeof(tx));
        EXPECT_EQ(r->rx, sizeof(rx));
        EXPECT_EQ(rx[0], 0x80);
        EXPECT_EQ(rx[1], 0x81);
        EXPECT_EQ(rx[2], 0x82);
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote bus{session, 3, uart::IBusConfig{}};
        uart::AccessConfig cfg{};
        cfg.baud_rate          = 115200;
        cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(21);
        cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(22);
        cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(23);
        cfg.data_bits          = 7;
        cfg.stop_bits          = 2;
        cfg.parity             = uart::parity_t::Even;
        cfg.invert             = true;
        uint8_t tx[]           = {0x51, 0x52, 0x53};
        uint8_t rx[6]          = {};
        data::MemorySource src{tx, sizeof(tx)};
        data::MemorySink dst{rx, sizeof(rx)};

        uart::Accessor accessor{bus, cfg};
        auto r = accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
        EXPECT_EQ(r->tx, sizeof(tx));
        EXPECT_EQ(r->rx, sizeof(rx));
        EXPECT_EQ(rx[0], 0x80);
        EXPECT_EQ(rx[sizeof(rx) - 1], static_cast<uint8_t>(0x80 + sizeof(rx) - 1));
        ASSERT_EQ(peer.requests.size(), 2u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    }
}

TEST(RemoteTransferWire, SPIAccessKeepsLegacyB4TransferB5Sequence)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    spi::Bus_remote bus{session, 1};
    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = 5;
    spi::MasterAccessor accessor{bus, cfg};
    spi::TransferDesc desc;
    const uint8_t tx[] = {0x11, 0x22};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000)).has_value());
    auto transferred = accessor.transfer(desc, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_TRUE(transferred.has_value()) << "err=" << error::toString(transferred.error());
    ASSERT_TRUE(accessor.endAccess().has_value());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_EQ(peer.requests[0], expectedSpiBeginScript(1, cfg));
    EXPECT_EQ(peer.requests[1], expectedAtomicTransferScript(1, desc, {tx, sizeof(tx)}, 0));
    EXPECT_EQ(peer.requests[2], expectedSpiEndScript(1));
}

TEST(RemoteTransferWire, UartI2sProxiesRejectUnboundSessionAndNullArguments)
{
    uart::AccessConfig ucfg{};
    i2s::AccessConfig icfg{};
    uint8_t buf[4] = {};
    data::MemorySource src{buf, sizeof(buf)};
    data::MemorySink dst{buf, sizeof(buf)};

    {
        // A proxy without a session must fail loudly, not report success.
        uart::Bus_remote uart_bus;
        i2s::Bus_remote i2s_bus;
        uart::TxAccessor uart_tx{uart_bus, ucfg};
        uart::RxAccessor uart_rx{uart_bus, ucfg};
        i2s::TxAccessor i2s_tx{i2s_bus, icfg};
        i2s::RxAccessor i2s_rx{i2s_bus, icfg};
        auto uw = uart_tx.write(src, sizeof(buf));
        ASSERT_FALSE(uw.has_value());
        EXPECT_EQ(uw.error(), error::error_t::INVALID_STATE);
        auto ur = uart_rx.read(dst, sizeof(buf));
        ASSERT_FALSE(ur.has_value());
        EXPECT_EQ(ur.error(), error::error_t::INVALID_STATE);
        auto iw = i2s_tx.write(src, sizeof(buf));
        ASSERT_FALSE(iw.has_value());
        EXPECT_EQ(iw.error(), error::error_t::INVALID_STATE);
        auto ir = i2s_rx.read(dst, sizeof(buf));
        ASSERT_FALSE(ir.has_value());
        EXPECT_EQ(ir.error(), error::error_t::INVALID_STATE);
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote uart_bus{session, 0, uart::IBusConfig{}};
        i2s::Bus_remote i2s_bus{session, 1};
        uart::TxAccessor uart_tx{uart_bus, ucfg};
        uart::RxAccessor uart_rx{uart_bus, ucfg};
        i2s::TxAccessor i2s_tx{i2s_bus, icfg};
        i2s::RxAccessor i2s_rx{i2s_bus, icfg};

        // A nonzero length with a null Source/Sink is an API contract
        // violation, not an empty transfer.
        auto uw = uart_tx.write(static_cast<const uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(uw.has_value());
        EXPECT_EQ(uw.error(), error::error_t::INVALID_ARGUMENT);
        auto ur = uart_rx.read(static_cast<uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(ur.has_value());
        EXPECT_EQ(ur.error(), error::error_t::INVALID_ARGUMENT);
        auto iw = i2s_tx.write(static_cast<const uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(iw.has_value());
        EXPECT_EQ(iw.error(), error::error_t::INVALID_ARGUMENT);
        auto ir = i2s_rx.read(static_cast<uint8_t*>(nullptr), sizeof(buf));
        ASSERT_FALSE(ir.has_value());
        EXPECT_EQ(ir.error(), error::error_t::INVALID_ARGUMENT);

        // Zero length stays a no-op success and puts nothing on the wire.
        auto uz = uart_tx.write(src, 0);
        ASSERT_TRUE(uz.has_value());
        EXPECT_EQ(uz.value(), 0u);
        auto iz = i2s_rx.read(dst, 0);
        ASSERT_TRUE(iz.has_value());
        EXPECT_EQ(iz.value(), 0u);
        EXPECT_EQ(peer.requests.size(), 2u);
    }
}

TEST(RemoteTransferWire, ClosedSessionHandleMakesExistingProxyReturnClosed)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    auto handle = std::make_shared<remote::RemoteSessionHandle>();
    handle->bind(session);
    uart::Bus_remote bus{handle, 0, uart::IBusConfig{}};

    ASSERT_TRUE(handle->close().has_value());
    uart::AccessConfig cfg{};
    uint8_t byte = 0x5A;
    data::MemorySource src{&byte, 1};
    uart::TxAccessor accessor{bus, cfg};
    auto written = accessor.write(src, 1);
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::CLOSED);
    EXPECT_FALSE(src.eof());

    i2c::Bus_remote i2c_bus{handle, 1, i2c::IBusConfig{}};
    i2c::MasterAccessConfig i2c_cfg{};
    i2c::TransferDesc desc;
    data::MemorySource i2c_src{&byte, 1};
    auto transferred = transferI2cThroughAccessor(i2c_bus, i2c_cfg, desc, &i2c_src, 1, nullptr, 0);
    ASSERT_FALSE(transferred.has_value());
    EXPECT_EQ(transferred.error(), error::error_t::CLOSED);
    EXPECT_FALSE(i2c_src.eof());
}

TEST(RemoteTransferWire, HeterogeneousProxiesSerializeOneInflightSession)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    auto handle = std::make_shared<remote::RemoteSessionHandle>();
    handle->bind(session);
    uart::Bus_remote uart_bus{handle, 0, uart::IBusConfig{}};
    i2s::Bus_remote i2s_bus{handle, 1, i2s::IBusConfig{}};
    uart::AccessConfig uart_cfg{};
    i2s::AccessConfig i2s_cfg{};
    std::atomic<bool> start{false};
    std::atomic<bool> uart_ok{false};
    std::atomic<bool> i2s_ok{false};

    std::thread uart_thread{[&] {
        uint8_t payload[] = {0x11, 0x12};
        data::MemorySource src{payload, sizeof(payload)};
        uart::TxAccessor accessor{uart_bus, uart_cfg};
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        uart_ok.store(accessor.write(src, sizeof(payload)).has_value(), std::memory_order_release);
    }};
    std::thread i2s_thread{[&] {
        uint8_t payload[] = {0x21, 0x22};
        data::MemorySource src{payload, sizeof(payload)};
        i2s::TxAccessor accessor{i2s_bus, i2s_cfg};
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        i2s_ok.store(accessor.write(src, sizeof(payload)).has_value(), std::memory_order_release);
    }};

    start.store(true, std::memory_order_release);
    uart_thread.join();
    i2s_thread.join();
    EXPECT_TRUE(uart_ok.load(std::memory_order_acquire));
    EXPECT_TRUE(i2s_ok.load(std::memory_order_acquire));
    ASSERT_EQ(peer.requests.size(), 4u);
    size_t stream_requests = 0;
    for (const auto& request : peer.requests) {
        stream_requests += scriptContainsOpcode(request, bytecode::OpCode::BusStreamTransfer) ? 1u : 0u;
    }
    EXPECT_EQ(stream_requests, 2u);
}

TEST(RemoteI2cLock, UsesCommonTimedMutexContract)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor first{bus, cfg};
    i2c::MasterAccessor second{bus, cfg};
    std::atomic<bool> first_locked{false};
    std::atomic<bool> release_first{false};
    std::atomic<bool> holder_ok{false};

    std::thread holder{[&] {
        auto locked = first.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
        holder_ok.store(locked.has_value(), std::memory_order_release);
        first_locked.store(true, std::memory_order_release);
        while (!release_first.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        if (locked.has_value()) {
            holder_ok.store(first.endAccess().has_value(), std::memory_order_release);
        }
    }};

    while (!first_locked.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    EXPECT_TRUE(holder_ok.load(std::memory_order_acquire));
    auto blocked                 = second.beginAccess(::lhal::v2::bus::WaitFor::ms(10));
    const bool timed_out         = !blocked.has_value();
    error::error_t blocked_error = timed_out ? blocked.error() : error::error_t::OK;
    if (blocked.has_value()) {
        (void)second.endAccess();
    }
    release_first.store(true, std::memory_order_release);
    holder.join();
    EXPECT_TRUE(timed_out);
    EXPECT_EQ(blocked_error, error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(holder_ok.load(std::memory_order_acquire));

    auto acquired = second.beginAccess(::lhal::v2::bus::WaitFor::ms(50));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto unlocked = second.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(unlocked))
        << "err=" << error::toString(lhal_test_support::resultOperation(unlocked));
}

TEST(RemoteBackend, DomainCloseReleasesPeerBus)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    ASSERT_EQ(h.peer.create_count, 1u);
    ASSERT_EQ(h.peer.release_count, 0u);
    const auto legacy_caps = lhal_test_support::peekBus(acquired.value())->capabilities();
    EXPECT_FALSE(legacy_caps.supports(bus::BusFeature::MasterTransfer));
    EXPECT_GT(legacy_caps.generation(), 0u);

    // Dropping the handle releases nothing; closing the backend's domain (as
    // the backend's destructor does) releases the peer bus.
    ASSERT_TRUE(bus::GlobalBusRegistry::instance().closeDomain(h.backend.ownerDomainId()).has_value());
    EXPECT_EQ(h.peer.release_count, 1u);
    EXPECT_EQ(lhal_test_support::peekBus(acquired.value()), nullptr);
}

TEST(RemoteBackend, LegacyDiscardBusCreateGetsNoCapabilityStoreFromNewRunner)
{
    SessionPair pair;
    CapabilityBusCreatePeer peer{pair};
    auto stored = peer.runLegacyDiscardCreate(0);
    ASSERT_TRUE(stored.has_value()) << "err=" << error::toString(stored.error());
    EXPECT_EQ(stored.value(), 0u);
}

TEST(RemoteBackend, CurrentServerMayAdvertiseEmptyInstanceCapabilities)
{
    // A current peer may have no optional instance limits to advertise.
    // Empty capabilities must not cause the host to invent provider limits.
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    const auto caps = lhal_test_support::peekBus(acquired.value())->capabilities();
    EXPECT_FALSE(caps.supports(bus::BusFeature::MasterTransfer));
    EXPECT_FALSE(caps.limit(bus::BusLimit::MaxFrequencyHz).has_value());
    // With no provider Receive feature, the host leaves the RX limit unknown
    // instead of assuming that the framing maximum is executable.
    EXPECT_FALSE(caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());
    EXPECT_GT(caps.generation(), 0u);
}

class IntervalOutcomeI2cBus : public i2c::IBus {
public:
    result_t<bus::WaitFor> maxStallLimit() const override
    {
        return bus::WaitFor::us(uint64_t{1} << 40);
    }
    size_t calls = 0;
    bus::Wait last_wait{bus::WaitForever{}};
    std::optional<bus::WaitFor> last_stall;
    bus::EndState ending        = bus::EndState::Released;
    error::error_t operation    = error::error_t::OK;
    error::error_t ending_error = error::error_t::OK;
    std::function<void()> on_wire;

protected:
    bus::CloseOutcome closeBackend() override
    {
        return bus::CloseOutcome::success();
    }
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& ctx, const i2c::TransferDesc&,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        ++calls;
        last_wait                = ctx.runtime.budget;
        last_stall               = ctx.config.stall_limit;
        ctx.runtime.ending       = ending;
        ctx.runtime.ending_error = ending_error;
        ctx.runtime.stage = ending == bus::EndState::Stuck ? bus::TransferStage::Recover : bus::TransferStage::Data;
        _totals.clear();
        if (on_wire) on_wire();
        if (error::isError(operation)) return lhal::v2::make_unexpected(operation);
        while (src && _totals.tx < tx_len) {
            auto span = src->peek(tx_len - _totals.tx);
            if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
            if (span->size == 0) break;
            auto advanced = src->advance(span->size);
            if (!advanced.has_value()) return lhal::v2::make_unexpected(advanced.error());
            _totals.tx += span->size;
        }
        if (dst && rx_len != 0) {
            auto span = dst->reserve(rx_len);
            if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
            const auto count = std::min(rx_len, span->size);
            std::memset(span->data, 0x5a, count);
            auto committed = dst->commit(count);
            if (!committed.has_value()) return lhal::v2::make_unexpected(committed.error());
            _totals.rx = count;
        }
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return _totals;
    }

private:
    bus::TransferTotals _totals{};
};
struct RemoteIntervalHarness {
    IntervalOutcomeI2cBus physical;
    i2c::MasterAccessor physical_accessor{physical, i2c::MasterAccessConfig{}};
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    static remote::Server::Config config(uint32_t maximum)
    {
        remote::Server::Config cfg;
        cfg.max_bus_timeout_ms = maximum;
        return cfg;
    }
    explicit RemoteIntervalHarness(uint32_t maximum = 1000) : server{{scratch, sizeof(scratch)}, config(maximum)}
    {
        attachRealServer(session, adapter, handler, server);
        server.setBusCreateHandler(
            [](void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan) -> result_t<void> {
                auto& h = *static_cast<RemoteIntervalHarness*>(ctx);
                if (kind != types::bus_kind_t::I2C) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
                if (create) return h.server.runner().registerI2C(id, h.physical_accessor);
                h.server.runner().unregisterI2C(id);
                return {};
            },
            this);
    }
    auto acquire()
    {
        return hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    }
};
class RemoteIntervalAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};

TEST(RemoteInterval, I2cGatherCannotEnqueueAfterTheLocalWaitExpires)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    cfg.lock_wait = bus::WaitFor::ms(500);
    cfg.address   = 0x3C;
    RemoteIntervalAccessor accessor{*acquired, cfg};

    // Let the first case expire before configure. Prime the cache before
    // the second case so that its first outbound request would transfer data.
    for (bool warmed : {false, true}) {
        if (warmed) {
            const uint8_t value = 0x42;
            auto first          = accessor.write(&value, 1);
            ASSERT_TRUE(first.has_value()) << error::toString(first.error());
        }
        class ExpiringSource : public data::MemorySource {
        public:
            ExpiringSource(data::ConstDataSpan span, bus::OperationRuntime& runtime)
                : data::MemorySource{span}, _runtime{runtime}
            {
            }

            result_t<data::ConstDataSpan> peek(size_t count) override
            {
                _runtime.queue_started_us -= 1000000;
                return data::MemorySource::peek(count);
            }

        private:
            bus::OperationRuntime& _runtime;
        };
        const uint8_t value = 0x43;
        ExpiringSource source{{&value, 1}, accessor.context().runtime};
        const size_t calls = h.physical.calls;
        auto expired       = accessor.write(source, 1);
        ASSERT_FALSE(expired.has_value());
        EXPECT_EQ(expired.error(), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(h.physical.calls, calls);
    }
}

TEST(RemoteInterval, PeerAdmissionAndHostCompletionHaveSeparateBudgets)
{
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(5000)}}) {
        RemoteIntervalHarness h{20};
        auto acquired = h.acquire();
        ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait   = wait;
        cfg.stall_limit = bus::WaitFor::us(100003);
        cfg.address     = 0x42;
        i2c::MasterAccessor accessor{acquired.value(), cfg};
        uint32_t response_timeout = 0;
        h.physical.on_wire        = [&] { response_timeout = h.session.getConfig().response_timeout_ms; };
        uint8_t received[2]{};
        auto result = accessor.read(received, sizeof(received));
        ASSERT_TRUE(lhal_test_support::resultCompleted(result)) << lhal_test_support::resultDescription(result);
        EXPECT_EQ(h.physical.calls, 1u);
        EXPECT_FALSE(h.physical.last_wait.forever());
        EXPECT_LE(h.physical.last_wait.microseconds(), 20000u);
        ASSERT_TRUE(h.physical.last_stall.has_value());
        EXPECT_EQ(h.physical.last_stall->microseconds(), 100003u);
        EXPECT_GT(response_timeout, 270u);
        EXPECT_LT(response_timeout, lhal::v2::types::TIMEOUT_FOREVER);
        EXPECT_EQ(received[0], 0x5a);
    }
}

TEST(RemoteInterval, PreservesAuthoritativeEndingAndUsableDataWhenOnlyEndingFails)
{
    for (auto ending : {bus::EndState::Released, bus::EndState::NotRun, bus::EndState::Unknown, bus::EndState::Stuck}) {
        RemoteIntervalHarness h;
        auto acquired = h.acquire();
        ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
        h.physical.ending       = ending;
        h.physical.ending_error = ending == bus::EndState::Stuck ? error::error_t::IO_ERROR : error::error_t::OK;
        i2c::MasterAccessConfig cfg{};
        i2c::MasterAccessor accessor{acquired.value(), cfg};
        bus::ScopedAccess access{accessor};
        ASSERT_TRUE(access.has_value()) << error::toString(access.error());
        uint8_t received[2]{};
        auto result = accessor.read(received, sizeof(received));
        EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::OK);
        auto ended = access.finish();
        EXPECT_EQ(lhal_test_support::resultError(ended), h.physical.ending_error);
        ASSERT_NE(lhal_test_support::resultValuePointer(result), nullptr)
            << lhal_test_support::resultDescription(result);
        EXPECT_EQ(*lhal_test_support::resultValuePointer(result), 2u);
        EXPECT_EQ(received[1], 0x5a);
    }
}

TEST(RemoteInterval, ConfigurationRoundTripConsumesBudgetBeforeExecutionRequest)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    RemoteIntervalAccessor accessor{acquired.value(), cfg};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = bus::WaitFor::ms(100);
    std::pair<RemoteIntervalHarness*, RemoteIntervalAccessor*> state{&h, &accessor};
    h.session.setPeerPoll(
        [](void* ctx) {
            auto& s = *static_cast<std::pair<RemoteIntervalHarness*, RemoteIntervalAccessor*>*>(ctx);
            (void)s.first->adapter.service();
            s.second->context().runtime.started_us -= 1000000;
        },
        &state);
    auto result = accessor.write(data::ConstDataSpan{});
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::NotRun);
    EXPECT_EQ(h.physical.calls, 0u);
    EXPECT_TRUE(accessor.endAccess().has_value());
    attachRealServer(h.session, h.adapter, h.handler, h.server);
}

TEST(RemoteInterval, CachedConfigurationStillSendsCurrentRemainder)
{
    RemoteIntervalHarness h;
    auto acquired = h.acquire();
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::MasterAccessConfig cfg{};
    RemoteIntervalAccessor accessor{acquired.value(), cfg};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    accessor.context().runtime.budget = bus::WaitFor::ms(1000);
    auto first                        = accessor.write(data::ConstDataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(first)) << lhal_test_support::resultDescription(first);
    accessor.context().runtime.started_us -= 500000;
    auto second = accessor.write(data::ConstDataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(second)) << lhal_test_support::resultDescription(second);
    EXPECT_EQ(h.physical.calls, 2u);
    EXPECT_LE(h.physical.last_wait.microseconds(), 500000u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(RemoteInterval, StaticRegistrationAcceptsLongAndInfiniteAccessWaits)
{
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(5000)}}) {
        IntervalOutcomeI2cBus physical;
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        i2c::MasterAccessor accessor{physical, cfg};
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{{scratch, sizeof(scratch)}};
        auto registered = server.registerI2C(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    }
}

TEST(RemoteBackend, RealServerCarriesWideI2cStallLimitToAcquiredBus)
{
    class WideStallBus : public PatternI2CBus {
    public:
        WideStallBus() : PatternI2CBus{0x42, 64}
        {
        }
        result_t<bus::WaitFor> maxStallLimit() const override
        {
            return bus::WaitFor::us(uint64_t{1} << 40);
        }
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{PatternI2CBus::capabilities()}
                .enable(bus::BusFeature::MasterStallLimitConfigurable)
                .build();
        }
    } physical;
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    i2c::MasterAccessor accessor{physical, i2c::MasterAccessConfig{}};
    struct Registration {
        remote::Server* server;
        i2c::MasterAccessor* accessor;
    } registration{&server, &accessor};
    server.setBusCreateHandler(
        [](void* ctx, bool create, types::bus_kind_t kind, uint8_t id, data::ConstDataSpan) -> result_t<void> {
            auto& r = *static_cast<Registration*>(ctx);
            if (kind != types::bus_kind_t::I2C) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            if (create) return r.server->runner().registerI2C(id, *r.accessor);
            r.server->runner().unregisterI2C(id);
            return {};
        },
        &registration);
    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto maximum = lhal_test_support::peekBus(acquired.value())->maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), uint64_t{1} << 40);
    EXPECT_TRUE(lhal_test_support::peekBus(acquired.value())
                    ->capabilities()
                    .supports(bus::BusFeature::MasterStallLimitConfigurable));
}

#if LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART
// A native resource belongs to this process; the peer cannot adopt it. The
// policy is refused before the session is asked to send anything.
TEST(RemoteBackend, NativePolicyIsUnsupportedBeforeAnyWireIo)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    unsigned polls = 0;
    session.setPeerPoll([](void* ctx) { ++*static_cast<unsigned*>(ctx); }, &polls);
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    auto by_path = hal.UART.acquire(uart::BusConfig{}, lhal::v2::native::managed(uart::NativePath{"/dev/null"}));
    ASSERT_FALSE(by_path.has_value());
    EXPECT_EQ(by_path.error(), error::error_t::UNSUPPORTED);
    uart::NativeFd not_open{-1};
    auto by_fd = hal.UART.acquire(uart::BusConfig{}, lhal::v2::native::borrowed(not_open));
    ASSERT_FALSE(by_fd.has_value());
    EXPECT_EQ(by_fd.error(), error::error_t::UNSUPPORTED);
    // A native type no framework of this build accepts takes the same answer.
    int not_a_bus = 0;
    auto unknown = hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21), lhal::v2::native::borrowed(not_a_bus));
    ASSERT_FALSE(unknown.has_value());
    EXPECT_EQ(unknown.error(), error::error_t::UNSUPPORTED);

    // Nothing was queued for the peer: flushing the encoder puts no byte on
    // the wire, and the session never waited for an answer.
    const auto flushed_to_wire = [&pair]() {
        pumpValue(pair.enc_a);
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        return pair.wire_ab.buffered();
    };
    EXPECT_EQ(flushed_to_wire(), 0u);
    EXPECT_EQ(polls, 0u);
    EXPECT_FALSE(session.lastRequestEnqueued());
    // The same probe does see a frame once one is queued.
    const uint8_t payload = 0;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 1, data::ConstDataSpan{&payload, 1}).has_value());
    EXPECT_GT(flushed_to_wire(), 0u);
}
#endif

TEST(RemoteBackend, DynamicBusCreateBindsInstanceCapabilityToSessionAndTransportLimits)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    CapabilityBusCreatePeer peer{pair, 400000, 64};
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    i2c::LogicalBusConfig logical = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired                 = hal.I2C.acquire(logical);
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    i2c::IBusConfig portable = i2c::IBusConfig{}.setPinScl(22).setPinSda(21);
    auto reused              = hal.I2C.acquire(portable);
    ASSERT_TRUE(reused.has_value()) << error::toString(reused.error());
    EXPECT_EQ(acquired.value(), reused.value());
    const auto snapshot            = lhal_test_support::peekBus(acquired.value())->capabilities();
    const auto snapshot_generation = snapshot.generation();
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::MasterTransfer));
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::Receive));
    EXPECT_GT(snapshot.generation(), 0u);
    auto frequency = snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(frequency.has_value());
    EXPECT_EQ(frequency.value(), 400000u);
    auto tx = snapshot.limit(bus::BusLimit::MaxAtomicTxBytes);
    auto rx = snapshot.limit(bus::BusLimit::MaxAtomicRxBytes);
    ASSERT_TRUE(tx.has_value());
    ASSERT_TRUE(rx.has_value());
    EXPECT_EQ(tx.value(), remote::kMaxAtomicI2CTxBase);
    EXPECT_EQ(rx.value(), 64u);

    ASSERT_TRUE(hal.I2C.close(acquired.value()).has_value());
    // Snapshot is an owned value and remains usable after remote release.
    EXPECT_TRUE(snapshot.supports(bus::BusFeature::MasterTransfer));
    EXPECT_EQ(snapshot.generation(), snapshot_generation);
}

TEST(RemoteServer, CapabilityRegistrationFailureCompensatesApplicationCreate)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    struct Handler {
        size_t creates  = 0;
        size_t releases = 0;

        static result_t<void> call(void* ctx, bool create, types::bus_kind_t, uint8_t, data::ConstDataSpan)
        {
            auto& self = *static_cast<Handler*>(ctx);
            create ? ++self.creates : ++self.releases;
            // Deliberately do not register a runner binding. The Server's
            // capability-record step must fail and compensate this success.
            return {};
        }
    } handler;
    server.setBusCreateHandler(&Handler::call, &handler);

    uint8_t script_buf[64];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    ASSERT_TRUE(encoder.busCreate(types::bus_kind_t::I2C, 0, bytecode::kDiscardStoreId, {}).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    uint8_t response_buf[64];
    data::MemorySink response{response_buf, sizeof(response_buf)};

    auto processed = server.processScript({script_buf, script.written()}, response);
    ASSERT_TRUE(processed.has_value()) << "err=" << error::toString(processed.error());
    EXPECT_EQ(processed.value(), error::error_t::INVALID_STATE);
    EXPECT_EQ(handler.creates, 1u);
    EXPECT_EQ(handler.releases, 1u);
    EXPECT_EQ(server.capabilityCount(), 0u);
}

TEST(RemoteServer, IncompleteI2cWaitReadyIsNotChargedAsAValidDelay)
{
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    // A complete timeout but no poll interval: the instruction has no valid delay estimate.
    const uint8_t script[] = {6, static_cast<uint8_t>(bytecode::OpCode::I2cWaitReady), 0, 0xFF, 0xFF, 0, 0};
    uint8_t response_buf[32]{};
    data::MemorySink response{response_buf, sizeof(response_buf)};
    auto processed = server.processScript({script, sizeof(script)}, response);
    ASSERT_TRUE(processed.has_value()) << error::toString(processed.error());
    EXPECT_EQ(processed.value(), error::error_t::PROTOCOL_ERROR);
}

TEST(RemoteBackend, ReconnectPublishesNewGenerationAndKeepsOldSnapshotImmutable)
{
    i2c::BusHandle old_bus;
    bus::BusCapabilities old_snapshot;

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        CapabilityBusCreatePeer peer{pair, 400000};
        session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
        remote::RemoteBackend backend{session};
        RemoteTestHal hal{&backend};

        auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
        ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
        old_bus      = acquired.value();
        old_snapshot = lhal_test_support::peekBus(old_bus)->capabilities();
        ASSERT_TRUE(session.sharedHandle()->close().has_value());
    }
    // The backend's destructor closed its domain. With the session already
    // gone there was no peer bus to release, so the proxy closed locally and
    // freed its registry slot.
    EXPECT_EQ(lhal_test_support::peekBus(old_bus), nullptr);

    auto old_frequency = old_snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(old_frequency.has_value());
    EXPECT_EQ(old_frequency.value(), 400000u);

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;
    auto stale = transferI2cThroughAccessor(old_bus, cfg, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::CLOSED);

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    CapabilityBusCreatePeer peer{pair, 100000};
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    const auto new_snapshot = lhal_test_support::peekBus(acquired.value())->capabilities();
    auto new_frequency      = new_snapshot.limit(bus::BusLimit::MaxFrequencyHz);
    ASSERT_TRUE(new_frequency.has_value());
    EXPECT_EQ(new_frequency.value(), 100000u);
    EXPECT_NE(new_snapshot.generation(), old_snapshot.generation());

    // A reconnect publishes a new value; it never mutates snapshots already handed out.
    EXPECT_EQ(old_snapshot.limit(bus::BusLimit::MaxFrequencyHz).value(), 400000u);
    EXPECT_NE(old_snapshot.generation(), new_snapshot.generation());
}

TEST(RemoteBackend, SpiFeatureIntentIsRejectedBeforeBusCreate)
{
    RemoteConfigCompatHarness h;
    spi::LogicalBusConfig cfg =
        spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setIntent(spi::requireMosiSharedRx());

    auto acquired = h.hal.SPI.acquire(cfg);
    ASSERT_FALSE(acquired.has_value());
    EXPECT_EQ(acquired.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 0u);
}

TEST(RemoteBackend, FailedDomainCloseReleaseQuarantinesBusAndKeepsItsWireId)
{
    RemoteConfigCompatHarness h;
    h.peer.fail_release = true;
    auto first          = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    ASSERT_EQ(h.peer.last_bus_id, 0u);

    auto& registry = bus::GlobalBusRegistry::instance();
    auto closed    = registry.closeDomain(h.backend.ownerDomainId());
    ASSERT_FALSE(closed.has_value());
    EXPECT_EQ(closed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(registry.occupiedCount(h.backend.ownerDomainId()), 1u);

    h.peer.fail_release = false;
    auto blocked        = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::BUSY);

    auto second = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(32).setPinSda(33));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_EQ(h.peer.last_bus_id, 1u);
}

TEST(RemoteBackend, ExplicitCloseHidesTheProxyFromHandlesDuringAndAfterRelease)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    const i2c::BusHandle copy = acquired.value();
    i2c::MasterAccessor dormant{copy, i2c::MasterAccessConfig{}};
    bool seen_during_release = true;
    h.peer.release_hook      = [&]() { seen_during_release = lhal_test_support::peekBus(copy) != nullptr; };
    auto closed              = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
    EXPECT_FALSE(seen_during_release);

    i2c::TransferDesc desc;
    auto operation = transferI2cThroughAccessor(dormant, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(operation.has_value());
    EXPECT_EQ(operation.error(), error::error_t::CLOSED);
}

// The peer answered the release with an error. It may have dropped its side
// of the binding while failing, so the proxy is not handed out again: the
// registry quarantines it, and a retried close sends the release once more.
TEST(RemoteBackend, ExplicitClosePeerErrorQuarantinesTheProxyAndCanRetry)
{
    RemoteConfigCompatHarness h;
    const auto cfg = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired  = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto& registry       = bus::GlobalBusRegistry::instance();
    const uint8_t domain = h.backend.ownerDomainId();

    h.peer.fail_release = true;
    auto failed         = h.hal.I2C.close(acquired.value());
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(lhal_test_support::peekBus(acquired.value()), nullptr);
    EXPECT_EQ(registry.occupiedCount(domain), 1u);
    auto blocked = h.hal.I2C.acquire(cfg);
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::BUSY);

    h.peer.fail_release = false;
    auto retried        = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_EQ(h.peer.release_count, 1u);
    EXPECT_EQ(registry.occupiedCount(domain), 0u);
    // The identity and its wire id are free again.
    auto again = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(again.has_value()) << "err=" << error::toString(again.error());
    EXPECT_EQ(h.peer.last_bus_id, 0u);
}

// A CLOSED status in the peer's answer says nothing about the session handle:
// only a session that is really gone lets the proxy be closed locally.
TEST(RemoteBackend, ClosedAnswerFromThePeerIsNotTakenForAClosedSession)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto& registry       = bus::GlobalBusRegistry::instance();
    const uint8_t domain = h.backend.ownerDomainId();

    h.peer.fail_release  = true;
    h.peer.release_error = error::error_t::CLOSED;
    auto failed          = h.hal.I2C.close(acquired.value());
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::CLOSED);
    // Not freed as "nothing left to release": the proxy stays, quarantined.
    EXPECT_EQ(registry.occupiedCount(domain), 1u);
    EXPECT_EQ(h.peer.release_count, 0u);

    h.peer.fail_release = false;
    ASSERT_TRUE(h.hal.I2C.close(acquired.value()).has_value());
    EXPECT_EQ(h.peer.release_count, 1u);
    EXPECT_EQ(registry.occupiedCount(domain), 0u);
}

// The request left for the peer and no answer came back: the peer may or may
// not have released the bus, so the proxy must not stay usable.
TEST(RemoteBackend, ExplicitCloseTimeoutAfterTheRequestWasSentQuarantinesTheProxy)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto& registry       = bus::GlobalBusRegistry::instance();
    const uint8_t domain = h.backend.ownerDomainId();

    const auto original           = h.session.getConfig();
    auto impatient                = original;
    impatient.response_timeout_ms = 5;
    h.session.setConfig(impatient);
    h.session.setPeerPoll(nullptr, nullptr);
    auto failed = h.hal.I2C.close(acquired.value());
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.session.lastRequestEnqueued());
    EXPECT_EQ(lhal_test_support::peekBus(acquired.value()), nullptr);
    EXPECT_EQ(registry.occupiedCount(domain), 1u);

    h.session.setConfig(original);
    h.session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &h.pair);
    auto retried = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_GE(h.peer.release_count, 1u);
    EXPECT_EQ(registry.occupiedCount(domain), 0u);
}

// The release never reached the transmit queue, so the peer is unchanged:
// the proxy stays usable and the close can simply be tried again.
TEST(RemoteBackend, ExplicitCloseThatCouldNotBeSentLeavesTheProxyUsable)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    auto& registry       = bus::GlobalBusRegistry::instance();
    const uint8_t domain = h.backend.ownerDomainId();

    // Fill the transmit queue with frames the peer has no use for.
    size_t filled = 0;
    while (h.pair.enc_a.writeFrame(frame::Kind::Pong, 0, {}).has_value()) {
        ++filled;
        ASSERT_LT(filled, 1000u);
    }
    ASSERT_GT(filled, 0u);
    auto failed = h.hal.I2C.close(acquired.value());
    ASSERT_FALSE(failed.has_value());
    EXPECT_FALSE(h.session.lastRequestEnqueued());
    EXPECT_NE(lhal_test_support::peekBus(acquired.value()), nullptr);
    EXPECT_EQ(registry.occupiedCount(domain), 1u);
    EXPECT_EQ(h.peer.release_count, 0u);

    h.pair.pump();
    auto retried = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(retried.has_value()) << "err=" << error::toString(retried.error());
    EXPECT_EQ(h.peer.release_count, 1u);
    EXPECT_EQ(registry.occupiedCount(domain), 0u);
}

TEST(RemoteBackend, ExplicitCloseAfterTheSessionWasClosedFreesTheProxyLocally)
{
    RemoteConfigCompatHarness h;
    auto acquired = h.hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
    ASSERT_TRUE(h.session.sharedHandle()->close().has_value());

    auto closed = h.hal.I2C.close(acquired.value());
    ASSERT_TRUE(closed.has_value()) << "err=" << error::toString(closed.error());
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(h.backend.ownerDomainId()), 0u);
}

// A backend that can be destroyed in the middle of a test.
struct OwnedRemoteBackendHarness {
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    DynamicBusCreatePeer peer{pair};
    std::unique_ptr<remote::RemoteBackend> backend;
    uint8_t domain = 0;

    OwnedRemoteBackendHarness()
    {
        session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);
        backend.reset(new remote::RemoteBackend(session));
        domain = backend->ownerDomainId();
    }
    i2c::BusHandle acquireI2c(types::gpio_number_t scl, types::gpio_number_t sda)
    {
        RemoteTestHal hal{backend.get()};
        auto acquired = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(scl).setPinSda(sda));
        EXPECT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());
        return acquired.has_value() ? acquired.value() : i2c::BusHandle{};
    }
};

// The backend may be destroyed by a task that already holds the session
// lease (from a session callback, or while it tears a connection down). Its
// destructor must not wait for that lease: the release is skipped, and the
// proxy is still destroyed so that no registry slot or domain id is left
// behind without an owner.
TEST(RemoteBackend, DestroyingTheBackendInsideASessionLeaseDoesNotDeadlockAndFreesItsProxies)
{
    OwnedRemoteBackendHarness h;
    const auto handle = h.acquireI2c(22, 21);
    ASSERT_TRUE(handle.valid());
    auto& registry = bus::GlobalBusRegistry::instance();
    ASSERT_NE(h.domain, 0u);
    {
        remote::RemoteSessionHandle::Lease session_lease{*h.session.sharedHandle()};
        ASSERT_TRUE(session_lease);
        h.backend.reset();
    }
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(lhal_test_support::peekBus(handle), nullptr);
    EXPECT_EQ(registry.occupiedCount(h.domain), 0u);
    EXPECT_FALSE(registry.domainIdAllocated(h.domain));
}

// One proxy in an Access must not keep the idle ones from being released
// when their backend goes away.
TEST(RemoteBackend, DestroyingTheBackendReleasesIdleProxiesWhileAnotherIsInAnAccess)
{
    OwnedRemoteBackendHarness h;
    const auto idle = h.acquireI2c(22, 21);
    const auto busy = h.acquireI2c(32, 33);
    ASSERT_TRUE(idle.valid() && busy.valid());
    auto& registry = bus::GlobalBusRegistry::instance();
    // An Access in flight on the second proxy.
    ASSERT_TRUE(registry.enterAccess(busy.token(), types::bus_kind_t::I2C, bus::BusRole::Master).has_value());

    h.backend.reset();
    EXPECT_EQ(h.peer.release_count, 1u);
    EXPECT_EQ(lhal_test_support::peekBus(idle), nullptr);
    EXPECT_EQ(registry.occupiedCount(h.domain), 1u);
    // The id stays reserved for as long as a bus of the domain exists.
    EXPECT_TRUE(registry.domainIdAllocated(h.domain));

    ASSERT_TRUE(registry.leaveAccess(busy.token()).has_value());
    // The remaining proxy has no owner left; a registry close releases the
    // peer bus without waiting and frees the slot and the domain id.
    ASSERT_TRUE(registry.close(busy.token()).has_value());
    EXPECT_EQ(h.peer.release_count, 2u);
    EXPECT_EQ(registry.occupiedCount(h.domain), 0u);
    EXPECT_FALSE(registry.domainIdAllocated(h.domain));
}

// Nobody can retry a release once the backend is gone, so a proxy whose
// release fails is destroyed all the same instead of staying quarantined.
TEST(RemoteBackend, DestroyingTheBackendDropsAProxyWhoseReleaseFails)
{
    OwnedRemoteBackendHarness h;
    const auto handle = h.acquireI2c(22, 21);
    ASSERT_TRUE(handle.valid());
    auto& registry      = bus::GlobalBusRegistry::instance();
    h.peer.fail_release = true;
    h.backend.reset();
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(lhal_test_support::peekBus(handle), nullptr);
    EXPECT_EQ(registry.occupiedCount(h.domain), 0u);
    EXPECT_FALSE(registry.domainIdAllocated(h.domain));
}

// A proxy destroyed without a close (its registry make step failed after the
// lease was armed, ...) releases best-effort: a session lease already held on
// the same thread makes it skip the release instead of deadlocking, and the
// wire id stays reserved.
TEST(RemoteBackend, UnclosedLeaseInsideSessionLeaseDoesNotDeadlockAndKeepsItsWireId)
{
    RemoteConfigCompatHarness h;
    auto ids         = std::make_shared<remote::RemoteBusIdState>();
    const uint8_t id = ids->reserve(types::bus_kind_t::I2C);
    ASSERT_EQ(id, 0u);
    std::shared_ptr<remote::BusLifecycle> lifecycle;
    auto handle = h.session.sharedHandle();
    {
        remote::RemoteSessionHandle::Lease session_lease{*handle};
        ASSERT_TRUE(session_lease);
        auto lease = std::unique_ptr<remote::RemoteBusLease>{
            new remote::RemoteBusLease(handle, ids, types::bus_kind_t::I2C, id)};
        lease->arm();
        lifecycle = lease->lifecycle();
        lease.reset();
    }
    EXPECT_EQ(h.peer.release_count, 0u);
    EXPECT_EQ(lifecycle->state(), remote::BusLifecycle::State::Quarantined);
    EXPECT_EQ(ids->reserve(types::bus_kind_t::I2C), 1u);
}

TEST(RemoteBackend, CloseKeepsIdentityBusyThroughPeerCallback)
{
    RemoteConfigCompatHarness h;
    const i2c::LogicalBusConfig cfg = i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21);
    auto acquired                   = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(acquired.has_value()) << "err=" << error::toString(acquired.error());

    error::error_t callback_error = error::error_t::OK;
    h.peer.release_hook           = [&]() {
        auto during_release = h.hal.I2C.acquire(cfg);
        ASSERT_FALSE(during_release.has_value());
        callback_error = during_release.error();
    };
    ASSERT_TRUE(h.hal.I2C.close(acquired.value()).has_value());
    EXPECT_EQ(callback_error, error::error_t::BUSY);
    EXPECT_EQ(h.peer.release_count, 1u);

    h.peer.release_hook = {};
    auto reacquired     = h.hal.I2C.acquire(cfg);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(h.peer.last_bus_id, 0u);
}

TEST(RemoteSessionHandle, BorrowedHandlesShareCanonicalGate)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    auto first  = remote::makeBorrowedSessionHandle(session);
    auto second = remote::makeBorrowedSessionHandle(session);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.get(), second.get());
}

TEST(RemoteTransferWire, RepeatedUartWriteOmitsUnchangedConfigure)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate            = 115200;
    uint8_t first_payload[]  = {0x11, 0x12};
    uint8_t second_payload[] = {0x21, 0x22};
    data::MemorySource first_src{first_payload, sizeof(first_payload)};
    data::MemorySource second_src{second_payload, sizeof(second_payload)};
    uart::TxAccessor accessor{bus, cfg};

    auto first = accessor.write(first_src, sizeof(first_payload));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = accessor.write(second_src, sizeof(second_payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusStreamTransfer));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusStreamTransfer));
}

TEST(RemoteTransferWire, ConfigChangeResendsConfigure)
{
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
        uart::AccessConfig cfg{};
        cfg.baud_rate     = 115200;
        uint8_t payload[] = {0x31};
        data::MemorySource first_src{payload, sizeof(payload)};
        data::MemorySource second_src{payload, sizeof(payload)};
        uart::TxAccessor accessor{bus, cfg};

        auto first = accessor.write(first_src, sizeof(payload));
        ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
        cfg.baud_rate = 230400;
        ASSERT_TRUE(accessor.setConfig(cfg).has_value());
        auto second = accessor.write(second_src, sizeof(payload));
        ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

        ASSERT_EQ(peer.requests.size(), 4u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusConfigure));
    }

    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        ScriptCapturePeer peer{pair.enc_b};
        attachScriptCapturePeer(pair, peer, session);

        i2c::Bus_remote bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        cfg.address = 0x52;
        i2c::TransferDesc desc;

        auto first = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
        auto same = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(same.has_value()) << "err=" << error::toString(same.error());
        cfg.address  = 0x53;
        auto changed = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, nullptr, 0);
        ASSERT_TRUE(changed.has_value()) << "err=" << error::toString(changed.error());

        ASSERT_EQ(peer.requests.size(), 5u);
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusTransfer));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusTransfer));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[3], bytecode::OpCode::BusConfigure));
        EXPECT_TRUE(scriptContainsOpcode(peer.requests[4], bytecode::OpCode::BusTransfer));
    }
}

TEST(RemoteTransferWire, HelloInvalidatesConfigCache)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate     = 115200;
    uint8_t payload[] = {0x41};
    data::MemorySource first_src{payload, sizeof(payload)};
    data::MemorySource second_src{payload, sizeof(payload)};
    data::MemorySource third_src{payload, sizeof(payload)};
    uart::TxAccessor accessor{bus, cfg};

    auto first = accessor.write(first_src, sizeof(payload));
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    auto second = accessor.write(second_src, sizeof(payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    auto third = accessor.write(third_src, sizeof(payload));
    ASSERT_TRUE(third.has_value()) << "err=" << error::toString(third.error());

    ASSERT_EQ(peer.requests.size(), 4u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[3], bytecode::OpCode::BusConfigure));
}

TEST(RemoteTransferWire, ExclusiveStreamCachesConfigurationForItsHelloGeneration)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    remote::RemoteConfigCache cache;
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    const auto config      = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const uint8_t sample[] = {0x12, 0x34};
    auto write             = [&] {
        data::MemorySource source{sample, sizeof(sample)};
        return remote::remoteTransferWire(&session, types::bus_kind_t::I2S, 0, config, {}, &source, sizeof(sample),
                                                      nullptr, 0, 500, &cache);
    };
    ASSERT_TRUE(write().has_value());
    ASSERT_TRUE(write().has_value());
    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(write().has_value());
    ASSERT_EQ(peer.requests.size(), 3u);
    for (const auto& request : peer.requests)
        EXPECT_TRUE(scriptContainsOpcode(request, bytecode::OpCode::BusStreamTransfer));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_FALSE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[2], bytecode::OpCode::BusConfigure));
}

TEST(RemoteTransferWire, ConcurrentStreamFailureInvalidatesConfigurationDuringLookup)
{
    struct FailingI2SBus : RecordingI2SBus {
        using RecordingI2SBus::RecordingI2SBus;
        bool fail = false;
        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            if (fail) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            return RecordingI2SBus::writeBackend(context, src, len);
        }
    } device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    i2s::TxAccessor accessor{device, cfg};
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2S(0, accessor).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler{};
    handler.advertise_liveness = true;
    handler.max_inflight       = 2;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    remote::RemoteConfigCache cache;
    uint8_t cfg_buf[bus::WireCodec<i2s::AccessConfig>::kSize];
    const auto config = remote::detail::encodeRemoteConfig(cfg_buf, cfg);
    const auto handle = session.sharedHandle();
    auto write        = [&] {
        const uint8_t sample[] = {0x12, 0x34};
        data::MemorySource source{sample, sizeof(sample)};
        return remote::remoteTransferWire(handle, types::bus_kind_t::I2S, 0, config, {}, &source, sizeof(sample),
                                                 nullptr, 0, 500, &cache);
    };
    ASSERT_TRUE(write().has_value());
    device.fail = true;
    std::thread writer;
    error::error_t status = error::error_t::OK;
    {
        remote::RemoteSessionHandle::ConcurrentLease reader{*handle};
        ASSERT_TRUE(reader);
        ASSERT_EQ(cache.pending(&reader.session(), config).size, 0u);
        writer              = std::thread([&] {
            auto result = write();
            if (!result.has_value()) status = result.error();
        });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (cache.pending(&reader.session(), config).size == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::yield();
        }
        EXPECT_EQ(cache.pending(&reader.session(), config).size, config.size);
    }
    writer.join();
    EXPECT_EQ(status, error::error_t::IO_ERROR);
}

TEST(RemoteSessionHandle, ExclusiveLeaseRejectedOnceCloseStarts)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    const auto handle = session.sharedHandle();
    ASSERT_NE(handle, nullptr);

    static std::atomic<bool> abort_entered{false};
    static std::atomic<bool> release_abort{false};
    abort_entered.store(false, std::memory_order_release);
    release_abort.store(false, std::memory_order_release);
    remote::RemoteSessionHandle closing_handle;
    closing_handle.bind(session, [](void*) {
        abort_entered.store(true, std::memory_order_release);
        while (!release_abort.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
    });

    std::thread closer([&] { (void)closing_handle.close(); });
    while (!abort_entered.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }

    // While close() is between _closing=true / abort_fn() and _mutex.lock(),
    // a new exclusive Lease must be rejected with CLOSED immediately instead
    // of slipping in ahead of close(). Scope the lease inside a block so even
    // on a regression it releases _mutex before closer.join().
    {
        remote::RemoteSessionHandle::Lease exclusive{closing_handle, 500};
        EXPECT_FALSE(static_cast<bool>(exclusive));
        EXPECT_EQ(exclusive.error(), error::error_t::CLOSED);
    }

    release_abort.store(true, std::memory_order_release);
    closer.join();
}

TEST(RemoteSessionHandle, SuccessfulLeaseReportsOkAndConcurrentLeaseRejectsReentry)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    const auto handle = session.sharedHandle();
    ASSERT_NE(handle, nullptr);

    remote::RemoteSessionHandle::Lease lease{*handle, 500};
    ASSERT_TRUE(static_cast<bool>(lease));
    // A held lease reports OK, not CLOSED.
    EXPECT_EQ(lease.error(), error::error_t::OK);

    // Re-entering through a concurrent lease from the task that holds the
    // exclusive lease must fail at once instead of deadlocking on the
    // handle mutex.
    remote::RemoteSessionHandle::ConcurrentLease concurrent{*handle, 500};
    EXPECT_FALSE(static_cast<bool>(concurrent));
    EXPECT_EQ(concurrent.error(), error::error_t::TIMEOUT_ERROR);
}

TEST(RemoteTransferWire, ErrorResponseDoesNotUpdateConfigCache)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 0, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate            = 115200;
    uint8_t first_payload[]  = {0x51};
    uint8_t second_payload[] = {0x52};
    data::MemorySource first_src{first_payload, sizeof(first_payload)};
    data::MemorySource second_src{second_payload, sizeof(second_payload)};
    uart::TxAccessor accessor{bus, cfg};

    peer.fail_next_request = true;
    auto first             = accessor.write(first_src, sizeof(first_payload));
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    auto second = accessor.write(second_src, sizeof(second_payload));
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());

    ASSERT_EQ(peer.requests.size(), 3u);
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[0], bytecode::OpCode::BusConfigure));
    EXPECT_TRUE(scriptContainsOpcode(peer.requests[1], bytecode::OpCode::BusConfigure));
}

TEST(RemoteConfigCompat, LogicalSpiThenPortableRejectsWireOmittedDc)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.SPI.acquire(spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    spi::IBusConfig portable;
    portable.pin_clk  = 18;
    portable.pin_mosi = 23;
    portable.pin_miso = 19;
    portable.pin_dc   = 5;

    const auto unsupported = h.hal.SPI.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_dc = -1;
    auto reacquired = h.hal.SPI.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value(), reacquired.value());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, LogicalUartThenPortableRejectsWireOmittedFlowControl)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.UART.acquire(uart::LogicalBusConfig{}.setPinTx(17).setPinRx(16));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    uart::IBusConfig portable;
    portable.pin_tx  = 17;
    portable.pin_rx  = 16;
    portable.pin_rts = 4;

    const auto unsupported = h.hal.UART.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_rts = -1;
    auto reacquired  = h.hal.UART.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value(), reacquired.value());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, LogicalI2sThenPortableRejectsMclkAndNormalizesBuffers)
{
    RemoteConfigCompatHarness h;

    auto logical = h.hal.I2S.acquire(i2s::LogicalBusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2).setPinDin(34));
    ASSERT_TRUE(logical.has_value()) << "err=" << error::toString(logical.error());

    i2s::IBusConfig portable;
    portable.pin_bclk       = 12;
    portable.pin_ws         = 0;
    portable.pin_dout       = 2;
    portable.pin_din        = 34;
    portable.pin_mclk       = 3;
    portable.tx_buffer_size = 8000;
    portable.rx_buffer_size = 8191;

    const auto unsupported = h.hal.I2S.acquire(portable);
    ASSERT_FALSE(unsupported.has_value());
    EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(h.peer.create_count, 1u);

    portable.pin_mclk = -1;
    auto reacquired   = h.hal.I2S.acquire(portable);
    ASSERT_TRUE(reacquired.has_value()) << "err=" << error::toString(reacquired.error());
    EXPECT_EQ(logical.value(), reacquired.value());
    EXPECT_EQ(h.peer.create_count, 1u);
}

TEST(RemoteConfigCompat, UnsupportedBusPinsAreRejectedBeforeNegotiation)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};
    unsigned polls = 0;
    session.setPeerPoll([](void* ctx) { ++*static_cast<unsigned*>(ctx); }, &polls);

    const auto spi = hal.SPI.acquire(spi::BusConfig{}.setPinClk(18).setPinD2(5));
    ASSERT_FALSE(spi.has_value());
    EXPECT_EQ(spi.error(), error::error_t::UNSUPPORTED);
    const auto uart = hal.UART.acquire(uart::BusConfig{}.setPinTx(17).setPinCts(16));
    ASSERT_FALSE(uart.has_value());
    EXPECT_EQ(uart.error(), error::error_t::UNSUPPORTED);
    const auto i2s = hal.I2S.acquire(i2s::BusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2).setPinMclk(3));
    ASSERT_FALSE(i2s.has_value());
    EXPECT_EQ(i2s.error(), error::error_t::UNSUPPORTED);
    // The logical form must not drop the data pins either: the peer would open
    // another wiring than the one asked for.
    for (const auto& cfg :
         {spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19).setPinD2(5),
          spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19).setPinD3(4),
          spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19).setPinD2(5).setPinD3(4)}) {
        const auto logical = hal.SPI.acquire(cfg);
        ASSERT_FALSE(logical.has_value());
        EXPECT_EQ(logical.error(), error::error_t::UNSUPPORTED);
    }
    EXPECT_EQ(polls, 0u);
}

TEST(RemoteTransferWire, NonemptyStreamSuccessRequiresValidActualTotals)
{
    using remote::detail::decodeStreamTotals;
    const uint8_t totals[]{3, 0, 0, 0, 2, 0, 0, 0};
    const auto actual = decodeStreamTotals({totals, sizeof(totals)}, {4, 3}, true);
    ASSERT_TRUE(actual.has_value()) << error::toString(actual.error());
    EXPECT_EQ(actual->tx, 3u);
    EXPECT_EQ(actual->rx, 2u);
    for (const data::ConstDataSpan stored : {data::ConstDataSpan{}, data::ConstDataSpan{totals, 7}}) {
        const auto malformed = decodeStreamTotals(stored, {4, 3}, true);
        ASSERT_FALSE(malformed.has_value());
        EXPECT_EQ(malformed.error(), error::error_t::PROTOCOL_ERROR);
    }
    const auto exceeds_request = decodeStreamTotals({totals, sizeof(totals)}, {2, 3}, true);
    ASSERT_FALSE(exceeds_request.has_value());
    EXPECT_EQ(exceeds_request.error(), error::error_t::PROTOCOL_ERROR);

    const auto rejected = decodeStreamTotals({}, {4, 3}, false);
    ASSERT_TRUE(rejected.has_value()) << error::toString(rejected.error());
    const auto empty = decodeStreamTotals({}, {}, true);
    ASSERT_TRUE(empty.has_value()) << error::toString(empty.error());
}

TEST(RemoteConfigCompat, PortableI2sRejectsIncompleteStandardWiringBeforeBusCreate)
{
    RemoteConfigCompatHarness h;
    const auto expect_invalid = [&h](i2s::IBusConfig cfg) {
        auto acquired = h.hal.I2S.acquire(cfg);
        ASSERT_FALSE(acquired.has_value());
        EXPECT_EQ(acquired.error(), error::error_t::INVALID_ARGUMENT) << "err=" << error::toString(acquired.error());
        EXPECT_EQ(h.peer.create_count, 0u);
    };

    i2s::IBusConfig missing_bclk;
    missing_bclk.pin_ws   = 0;
    missing_bclk.pin_dout = 2;
    expect_invalid(missing_bclk);

    i2s::IBusConfig missing_ws;
    missing_ws.pin_bclk = 12;
    missing_ws.pin_din  = 34;
    expect_invalid(missing_ws);

    i2s::IBusConfig missing_data;
    missing_data.pin_bclk = 12;
    missing_data.pin_ws   = 0;
    expect_invalid(missing_data);
}

TEST(RemoteConfigCompat, PortableUartRejectsDifferentWireBufferUnit)
{
    RemoteConfigCompatHarness h;

    uart::IBusConfig cfg_a;
    cfg_a.pin_tx         = 25;
    cfg_a.pin_rx         = 26;
    cfg_a.rx_buffer_size = 512;

    auto first = h.hal.UART.acquire(cfg_a);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());

    uart::IBusConfig cfg_b = cfg_a;
    cfg_b.rx_buffer_size   = 1024;

    auto second = h.hal.UART.acquire(cfg_b);
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), error::error_t::INVALID_STATE) << "err=" << error::toString(second.error());
    EXPECT_EQ(h.peer.create_count, 1u);
}

// An oversize LEN must be rejected from its header: waiting for a full
// pending buffer first would stall the valid frame queued behind it.
TEST(MuxRemoteServerAdapter, OversizeLengthDoesNotStallFollowingFrame)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_b.setFrameHandler(&MuxFrameCapture::onFrame, &capture);

    // The oversize LEN arrives alone first, so the decoder parks it in
    // the pending-frame buffer; the valid frame only arrives after.
    putOnWire(pair.wire_ab.sink(), std::vector<uint8_t>{0xFF});
    pair.pump();
    const uint8_t script[] = {0x42};
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 0x07, {script, sizeof(script)}).has_value());
    pair.pump();

    ASSERT_FALSE(capture.frames.empty());
    EXPECT_EQ(capture.frames.back().kind, frame::Kind::Request);
    EXPECT_EQ(capture.frames.back().seq, 0x07);
}

TEST(MuxRemoteServerAdapter, DispatchesRequestToHandler)
{
    SessionPair pair;

    struct HandlerCtx {
        int calls             = 0;
        frame::Kind last_kind = frame::Kind::Padding;
        uint8_t last_seq      = 0;
        size_t last_payload   = 0;
    } handler_ctx;

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ab.sink()};
    adapter.setExternalPoll(true);
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) -> result_t<void> {
            (void)dec;
            auto* h = static_cast<HandlerCtx*>(ctx);
            h->calls++;
            h->last_kind    = kind;
            h->last_seq     = seq;
            h->last_payload = payload.size;
            if (kind == frame::Kind::Request) {
                (void)enc.writeFrame(frame::Kind::Response, seq, payload);
            }
            return {};
        },
        &handler_ctx);

    const uint8_t script[] = {0x42, 0x43};
    (void)pair.enc_a.writeFrame(frame::Kind::Request, 0x07, {script, sizeof(script)});
    pair.pump();

    adapter.pumpWire();
    auto r = adapter.service();
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), 1u);
    EXPECT_EQ(handler_ctx.calls, 1);
    EXPECT_EQ(handler_ctx.last_kind, frame::Kind::Request);
    EXPECT_EQ(handler_ctx.last_seq, 0x07);
    EXPECT_EQ(handler_ctx.last_payload, sizeof(script));
}

TEST(MuxRemoteServerAdapter, LatchesFirstHandlerErrorAndRecoversOnNextPump)
{
    SessionPair pair;

    struct HandlerCtx {
        size_t calls = 0;
        bool fail    = true;
    } handler_ctx;

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setExternalPoll(true);
    adapter.setHandler(
        [](void* ctx, frame::Kind, uint8_t, data::ConstDataSpan, data::MuxFrameEncoder&,
           data::MuxFrameDecoder&) -> result_t<void> {
            auto* h = static_cast<HandlerCtx*>(ctx);
            ++h->calls;
            if (h->fail) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return {};
        },
        &handler_ctx);

    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 1, {}).has_value());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 2, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto failed = adapter.pumpWire();
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE) << "err=" << error::toString(failed.error());
    EXPECT_EQ(handler_ctx.calls, 1u);

    auto count_after_error = adapter.service();
    ASSERT_TRUE(count_after_error.has_value()) << "err=" << error::toString(count_after_error.error());
    EXPECT_EQ(count_after_error.value(), 0u);

    handler_ctx.fail = false;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 3, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto recovered = adapter.pumpWire();
    ASSERT_TRUE(recovered.has_value()) << "err=" << error::toString(recovered.error());
    EXPECT_EQ(handler_ctx.calls, 2u);
    auto recovered_count = adapter.service();
    ASSERT_TRUE(recovered_count.has_value()) << "err=" << error::toString(recovered_count.error());
    EXPECT_EQ(recovered_count.value(), 1u);

    adapter.setExternalPoll(false);
    handler_ctx.fail = true;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 4, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto service_failed = adapter.service();
    ASSERT_FALSE(service_failed.has_value());
    EXPECT_EQ(service_failed.error(), error::error_t::OUT_OF_RESOURCE)
        << "err=" << error::toString(service_failed.error());
    EXPECT_EQ(handler_ctx.calls, 3u);

    handler_ctx.fail = false;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 5, {}).has_value());
    pumpValue(pair.enc_a);
    SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());

    auto service_recovered = adapter.service();
    ASSERT_TRUE(service_recovered.has_value()) << "err=" << error::toString(service_recovered.error());
    EXPECT_EQ(service_recovered.value(), 1u);
    EXPECT_EQ(handler_ctx.calls, 4u);
}

TEST(RemoteServerHandler, GpioPollReadsSubscribedPortOnceAndEmitsPinEvents)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 1), types::makeGpioNumber(0, 3)};
    auto sub                          = remote::RemoteServerHandler::gpioSubscribe(&handler, true, pins, 2);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    for (const auto pin : pins) {
        auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
        ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    }

    device.port.read_pin_calls  = 0;
    device.port.read_port_calls = 0;
    device.port.value           = (1u << 1) | (1u << 3);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.port.read_port_calls, 1u);
    EXPECT_EQ(device.port.read_pin_calls, 0u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto run =
        remote::EventDecoder::decode({event_body.data(), event_body.size()}, &GpioEventCapture::onEvent, &capture);
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_TRUE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioPollRetriesOnceAfterControlSlotsAreReleased)
{
    for (size_t free = 0; free <= 2; ++free) {
        SCOPED_TRACE(free);
        PortMaskGPIO device;
        gpio::GPIOGroup group{&device};
        remote::RemoteServerHandler handler;
        handler.gpio_group = &group;
        const auto pin     = types::makeGpioNumber(0, 1);
        auto subscribed    = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
        ASSERT_TRUE(subscribed.has_value()) << error::toString(subscribed.error());
        auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
        ASSERT_TRUE(mode.has_value()) << error::toString(mode.error());
        device.port.value = 1u << 1;

        SessionPair pair;
        MuxFrameCapture capture;
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
        for (size_t i = free; i < data::BlockSource::kMaxBlocks; ++i) {
            auto queued = pair.enc_b.writeDelimiter();
            ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        }
        for (int i = 0; i < 4; ++i) {
            if (i == 2) pair.enc_b.releaseAll();
            auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
            ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
            EXPECT_EQ(handler.gpio_event_seq, i < 2 ? 0u : 1u);
        }
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_EQ(capture.frames.size(), 1u);
        EXPECT_EQ(capture.frames[0].kind, frame::Kind::Event);
        EXPECT_EQ(capture.frames[0].seq, 0u);
    }
}

TEST(RemoteServerHandler, GpioSubscriptionUsesIGPIOPortOrdinal)
{
    ReorderedPortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const auto pin = types::makeGpioNumber(0, 0);  // local 0 belongs to port ordinal 1
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());

    device.ports[0].read_port_calls = 0;
    device.ports[1].read_port_calls = 0;
    device.ports[1].value           = 1u;

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));
    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Event) {
                auto* body = static_cast<std::vector<uint8_t>*>(ctx);
                body->assign(view.payload.data, view.payload.data + view.payload.size);
            }
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.ports[0].read_port_calls, 0u);
    EXPECT_EQ(device.ports[1].read_port_calls, 1u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto run =
        remote::EventDecoder::decode({event_body.data(), event_body.size()}, &GpioEventCapture::onEvent, &capture);
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_TRUE(capture.events[0].level);
}

TEST(RemoteServerHandler, GpioPollHandlesSubscribedPortOnePins)
{
    TwoPortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 32), types::makeGpioNumber(0, 33)};
    auto sub                          = remote::RemoteServerHandler::gpioSubscribe(&handler, true, pins, 2);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    for (const auto pin : pins) {
        auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
        ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    }

    device.ports[0].read_port_calls = 0;
    device.ports[1].read_port_calls = 0;
    device.ports[1].read_pin_calls  = 0;
    device.ports[1].value           = (1u << 0) | (1u << 1);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    std::vector<uint8_t> event_body;
    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind != frame::Kind::Event) {
                return;
            }
            auto* body = static_cast<std::vector<uint8_t>*>(ctx);
            body->assign(view.payload.data, view.payload.data + view.payload.size);
        },
        &event_body);

    auto poll = remote::RemoteServerHandler::poll(&handler, enc);
    ASSERT_TRUE(poll.has_value()) << "err=" << error::toString(poll.error());
    EXPECT_EQ(device.ports[0].read_port_calls, 0u);
    EXPECT_EQ(device.ports[1].read_port_calls, 1u);
    EXPECT_EQ(device.ports[1].read_pin_calls, 0u);

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto run =
        remote::EventDecoder::decode({event_body.data(), event_body.size()}, &GpioEventCapture::onEvent, &capture);
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_TRUE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioChangeEventsRequireModeOptInAndHelloResetsMask)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    const auto pin = types::makeGpioNumber(0, 2);
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());

    std::vector<uint8_t> event_body;
    device.port.value = 1u << 2;
    auto masked_poll  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(masked_poll.has_value()) << "err=" << error::toString(masked_poll.error());
    EXPECT_TRUE(event_body.empty());

    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value = 0;
    auto opt_in_poll  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(opt_in_poll.has_value()) << "err=" << error::toString(opt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto decoded = decodeGpioEventBody(event_body, capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_FALSE(capture.events[0].level);

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 1, {}, enc, dec);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());

    sub = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());
    device.port.value = 1u << 2;
    auto after_hello  = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(after_hello.has_value()) << "err=" << error::toString(after_hello.error());
    EXPECT_TRUE(event_body.empty());
}

TEST(RemoteServerHandler, GpioPinsClaimedClearsModeOptInUntilModeIsSetAgain)
{
    PortMaskGPIO device;
    gpio::GPIOGroup group{&device};
    remote::RemoteServerHandler handler;
    handler.gpio_group = &group;

    remote::ServerBusPool pool;
    pool.pins_claimed_fn  = &remote::RemoteServerHandler::gpioPinsClaimed;
    pool.pins_claimed_ctx = &handler;

    const auto pin = types::makeGpioNumber(0, 2);
    auto sub       = remote::RemoteServerHandler::gpioSubscribe(&handler, true, &pin, 1);
    ASSERT_TRUE(sub.has_value()) << "err=" << error::toString(sub.error());

    auto mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value = 1u << 2;

    std::vector<uint8_t> event_body;
    auto opt_in_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(opt_in_poll.has_value()) << "err=" << error::toString(opt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture capture;
    auto decoded = decodeGpioEventBody(event_body, capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(capture.events.size(), 1u);
    EXPECT_EQ(capture.events[0].pin, pin);
    EXPECT_TRUE(capture.events[0].level);

    ASSERT_NE(pool.pins_claimed_fn, nullptr);
    const types::gpio_number_t claimed[] = {pin};
    pool.pins_claimed_fn(pool.pins_claimed_ctx, claimed, 1);

    device.port.value = 0;
    auto claimed_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(claimed_poll.has_value()) << "err=" << error::toString(claimed_poll.error());
    EXPECT_TRUE(event_body.empty());

    mode = remote::RemoteServerHandler::gpioModeSet(&handler, pin, types::gpio_mode_t::Input);
    ASSERT_TRUE(mode.has_value()) << "err=" << error::toString(mode.error());
    device.port.value  = 1u << 2;
    auto reopt_in_poll = pollGpioEventBody(handler, event_body);
    ASSERT_TRUE(reopt_in_poll.has_value()) << "err=" << error::toString(reopt_in_poll.error());
    ASSERT_FALSE(event_body.empty());

    GpioEventCapture reopt_capture;
    decoded = decodeGpioEventBody(event_body, reopt_capture);
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    ASSERT_EQ(reopt_capture.events.size(), 1u);
    EXPECT_EQ(reopt_capture.events[0].pin, pin);
    EXPECT_TRUE(reopt_capture.events[0].level);
}

TEST(RemoteServerHandler, GpioSubscribeRequestEmitsInitialSnapshotEvent)
{
    TwoPortMaskGPIO device;
    device.ports[1].value = 1u << 0;
    gpio::GPIOGroup group{&device};

    uint8_t server_scratch[remote::kMaxScriptSize];
    remote::Server srv{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    srv.setGPIOGroup(group);

    remote::RemoteServerHandler handler;
    handler.server     = &srv;
    handler.gpio_group = &group;
    remote::detail::RunnerAccess::setGpioSubscribeHandler(srv.runner(), &remote::RemoteServerHandler::gpioSubscribe,
                                                          &handler);
    remote::detail::RunnerAccess::setGpioModeHandler(srv.runner(), &remote::RemoteServerHandler::gpioModeSet, &handler);

    const types::gpio_number_t pins[] = {types::makeGpioNumber(0, 32), types::makeGpioNumber(0, 33)};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder script_enc{script};
    auto enc_sub = script_enc.gpioSubscribe(pins, 2);
    ASSERT_TRUE(enc_sub.has_value());
    auto enc_end = script_enc.end();
    ASSERT_TRUE(enc_end.has_value());

    mem::Allocator& alloc = mem::defaultAllocator();
    data::MuxFrameEncoder enc{alloc};
    data::MuxFrameDecoder dec{alloc};
    uint8_t frame_buf[1024];
    data::RingFIFO frames;
    frames.setBuf(frame_buf, sizeof(frame_buf));

    struct Capture {
        std::vector<frame::Kind> kinds;
        std::vector<uint8_t> event_body;
        size_t response_count = 0;
    } capture_frames;

    dec.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* cap = static_cast<Capture*>(ctx);
            cap->kinds.push_back(view.kind);
            if (view.kind == frame::Kind::Event) {
                cap->event_body.assign(view.payload.data, view.payload.data + view.payload.size);
            } else if (view.kind == frame::Kind::Response) {
                ++cap->response_count;
            }
        },
        &capture_frames);

    auto handled = handleScript(handler, 7, {script_buf, script.written()}, enc, dec);
    ASSERT_TRUE(handled.has_value());

    pumpValue(enc);
    SessionPair::transfer(enc.output(), frames.sink());
    pumpValue(dec, frames.source());

    ASSERT_GE(capture_frames.kinds.size(), 2u);
    EXPECT_EQ(capture_frames.kinds[0], frame::Kind::Event);
    EXPECT_EQ(capture_frames.kinds[1], frame::Kind::Response);
    EXPECT_EQ(capture_frames.response_count, 1u);
    ASSERT_FALSE(capture_frames.event_body.empty());

    GpioEventCapture capture;
    auto run = remote::EventDecoder::decode({capture_frames.event_body.data(), capture_frames.event_body.size()},
                                            &GpioEventCapture::onEvent, &capture);
    ASSERT_TRUE(run.has_value());

    ASSERT_EQ(capture.events.size(), 2u);
    EXPECT_EQ(capture.events[0].pin, pins[0]);
    EXPECT_TRUE(capture.events[0].level);
    EXPECT_EQ(capture.events[1].pin, pins[1]);
    EXPECT_FALSE(capture.events[1].level);
}

TEST(RemoteServerHandler, GpioSnapshotYieldsLastEncoderSlotToResponse)
{
    TwoPortMaskGPIO device;
    device.ports[1].value = 1u << 0;
    gpio::GPIOGroup group{&device};

    uint8_t server_scratch[remote::kMaxScriptSize];
    remote::Server srv{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    srv.setGPIOGroup(group);

    remote::RemoteServerHandler handler;
    handler.server     = &srv;
    handler.gpio_group = &group;
    remote::detail::RunnerAccess::setGpioSubscribeHandler(srv.runner(), &remote::RemoteServerHandler::gpioSubscribe,
                                                          &handler);

    const types::gpio_number_t pin = types::makeGpioNumber(0, 32);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder script_enc{script};
    auto encoded = script_enc.gpioSubscribe(&pin, 1);
    if (encoded.has_value()) {
        encoded = script_enc.end();
    }
    ASSERT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());

    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    for (size_t i = 0; i + 1 < data::BlockSource::kMaxBlocks; ++i) {
        ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Ping, static_cast<uint8_t>(i), {}).has_value());
    }
    ASSERT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - 1);

    auto handled = handleScript(handler, 7, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks);

    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    size_t event_count    = 0;
    size_t response_count = 0;
    for (const auto& captured : capture.frames) {
        event_count += captured.kind == frame::Kind::Event ? 1u : 0u;
        response_count += captured.kind == frame::Kind::Response && captured.seq == 7 ? 1u : 0u;
    }
    EXPECT_EQ(event_count, 0u);
    EXPECT_EQ(response_count, 1u);
}

// A fire-and-forget request has no response budget to protect: failing
// to write its best-effort GPIO snapshot must not turn the successful
// script into a handler failure (which the adapter would then latch,
// suppressing the rest of the pump batch).
TEST(RemoteServerHandler, NorespSnapshotFailureDoesNotFailHandler)
{
    TwoPortMaskGPIO device;
    device.ports[1].value = 1u << 0;
    gpio::GPIOGroup group{&device};

    uint8_t server_scratch[remote::kMaxScriptSize];
    remote::Server srv{data::DataSpan{server_scratch, sizeof(server_scratch)}};
    srv.setGPIOGroup(group);

    remote::RemoteServerHandler handler;
    handler.server     = &srv;
    handler.gpio_group = &group;
    remote::detail::RunnerAccess::setGpioSubscribeHandler(srv.runner(), &remote::RemoteServerHandler::gpioSubscribe,
                                                          &handler);

    const types::gpio_number_t pin = types::makeGpioNumber(0, 32);
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder script_enc{script};
    auto encoded = script_enc.gpioSubscribe(&pin, 1);
    if (encoded.has_value()) {
        encoded = script_enc.end();
    }
    ASSERT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());

    SessionPair pair;
    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) {
        ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Ping, static_cast<uint8_t>(i), {}).has_value());
    }
    ASSERT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks);

    auto handled = handleScript(handler, 0x87, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    EXPECT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
}

// Two tasks racing the first lazy negotiation must hello() exactly
// once: a second Hello resets the server and would destroy the dynamic
// bus the first task just created (visible here as a release).
TEST(RemoteBackend, ConcurrentFirstAcquireNegotiatesOnce)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    DynamicBusCreatePeer peer{pair};
    remote::RemoteBackend backend{session};
    RemoteTestHal hal{&backend};

    std::atomic<bool> gate_open{false};
    std::pair<SessionPair*, std::atomic<bool>*> poll_ctx{&pair, &gate_open};
    session.setPeerPoll(
        [](void* ctx) {
            auto* self = static_cast<std::pair<SessionPair*, std::atomic<bool>*>*>(ctx);
            if (self->second->load(std::memory_order_acquire)) {
                self->first->pump();
            }
        },
        &poll_ctx);

    std::optional<decltype(hal.I2C.acquire(i2c::LogicalBusConfig{}))> first;
    std::optional<decltype(hal.I2C.acquire(i2c::LogicalBusConfig{}))> second;
    std::thread t1{[&] { first = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21)); }};
    // Let t1 reach the gated Hello, then start the racing acquire so it
    // observes the unnegotiated state before blocking on the lease.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::thread t2{[&] { second = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(24).setPinSda(23)); }};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    gate_open.store(true, std::memory_order_release);
    t1.join();
    t2.join();

    ASSERT_TRUE(first.has_value() && first->has_value()) << "first acquire failed";
    ASSERT_TRUE(second.has_value() && second->has_value())
        << "second acquire failed err="
        << (second.has_value() && !second->has_value() ? error::toString(second->error()) : "none");
    EXPECT_EQ(peer.create_count, 2u);
    EXPECT_EQ(peer.release_count, 0u) << "a second Hello reset the first dynamic bus";
    EXPECT_EQ(peer.hello_count, 1u) << "concurrent first acquires negotiated more than once";
}

// A UART combined transfer whose TX source runs dry early must still
// perform the read, like the common UART transfer does after a short
// write, instead of succeeding with rx == 0.
TEST(RemoteTransferWire, UartShortSourceStillReads)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    uart::Bus_remote bus{session, 3, uart::IBusConfig{}};
    uart::AccessConfig cfg{};
    cfg.baud_rate = 115200;
    uart::Accessor accessor{bus, cfg};
    uint8_t tx[]  = {0x51, 0x52};
    uint8_t rx[3] = {};
    data::MemorySource src{tx, sizeof(tx)};
    data::MemorySink dst{rx, sizeof(rx)};

    auto r = accessor.transfer(src, 4, dst, sizeof(rx));
    ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    EXPECT_EQ(r->tx, sizeof(tx));
    EXPECT_EQ(r->rx, sizeof(rx));
    EXPECT_EQ(rx[0], 0x80);
    EXPECT_EQ(rx[2], 0x82);
}

TEST(RemoteTransferWire, ZeroFreqRejectedBeforeSendingRequest)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    i2c::Bus_remote i2c_bus{session, 1, i2c::IBusConfig{}};
    i2c::MasterAccessConfig i2c_cfg{};
    i2c_cfg.address = 0x3C;
    i2c_cfg.freq    = 0;
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c_cfg};
    uint8_t byte = 0xAA;
    auto i2c_res = i2c_acc.write(&byte, 1);
    ASSERT_FALSE(i2c_res.has_value());
    EXPECT_EQ(i2c_res.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(peer.request_payloads.empty());

    spi::Bus_remote spi_bus{session, 2, spi::IBusConfig{}};
    spi::MasterAccessConfig spi_cfg{};
    spi_cfg.freq = 0;
    spi::MasterAccessor spi_acc{spi_bus, spi_cfg};
    auto spi_res = spi_acc.beginAccess(bus::WaitFor::ms(0));
    ASSERT_FALSE(spi_res.has_value());
    EXPECT_EQ(spi_res.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(peer.request_payloads.empty());
}

TEST(RemoteGpio, WritePortMaskedSetWinsOverClearAndEventFiltersByDeviceSlot)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);

    constexpr types::gpio_slot_t kPeerSlot  = 2;
    constexpr types::gpio_slot_t kLocalSlot = 5;
    gpio::GPIO_remote remote_gpio{session, kPeerSlot, 1, 8};

    auto* port = static_cast<gpio::Port_remote*>(remote_gpio.getPort(0));
    ASSERT_NE(port, nullptr);
    port->setCachedValue(0x04u);
    // Bit 1 is in both set_mask and clear_mask; set must win (matching ESP32/stub).
    port->writePort(0x03u, 0x06u);
    EXPECT_EQ(port->readPort(), 0x03u);

    // Event filtering: only events targeting kPeerSlot update cache and notify GPIOGroup.
    gpio::GPIOGroup group;
    ASSERT_TRUE(group.addGPIO(&remote_gpio, kLocalSlot).has_value());
    remote_gpio.bindEventGroup(&group, kLocalSlot);

    struct Observed {
        size_t count                  = 0;
        types::gpio_number_t last_pin = -1;
        bool last_level               = false;
    } observed;
    ASSERT_TRUE(group
                    .setWatchSink(
                        [](void* ctx, types::gpio_number_t pin, bool level, gpio::GPIOGroup::Edge) {
                            auto* o       = static_cast<Observed*>(ctx);
                            o->last_pin   = pin;
                            o->last_level = level;
                            ++o->count;
                        },
                        &observed)
                    .has_value());
    ASSERT_TRUE(group.watch(types::makeGpioNumber(kLocalSlot, 3)).has_value());

    port->setCachedValue(0u);
    // Foreign peer slot (and even the local slot number when != peer slot) must be ignored.
    gpio::GPIO_remote::onGpioEvent(&remote_gpio, types::makeGpioNumber(1, 3), true);
    gpio::GPIO_remote::onGpioEvent(&remote_gpio, types::makeGpioNumber(kLocalSlot, 3), true);
    EXPECT_EQ(port->readPort(), 0u);
    EXPECT_EQ(observed.count, 0u);

    // Matching peer slot updates cache and notifies using local _event_slot.
    gpio::GPIO_remote::onGpioEvent(&remote_gpio, types::makeGpioNumber(kPeerSlot, 3), true);
    EXPECT_EQ(port->readPort(), 1u << 3);
    EXPECT_EQ(observed.count, 1u);
    EXPECT_EQ(observed.last_pin, types::makeGpioNumber(kLocalSlot, 3));
    EXPECT_TRUE(observed.last_level);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
