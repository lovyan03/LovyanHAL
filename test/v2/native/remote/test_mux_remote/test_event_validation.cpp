// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"

using namespace test_mux_remote;

namespace {

struct RawEventCapture {
    size_t calls = 0;
    uint8_t kind = 0;

    static void onEvent(void* ctx, uint8_t, data::ConstDataSpan body)
    {
        auto& self = *static_cast<RawEventCapture*>(ctx);
        ++self.calls;
        self.kind = body.size != 0 ? body.data[0] : 0;
    }
};

result_t<void> queuePeerFrame(SessionPair& pair, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload)
{
    auto queued = pair.enc_b.writeFrame(kind, seq, payload);
    if (!queued.has_value()) return lhal::v2::make_unexpected(queued.error());
    auto pumped = pair.enc_b.pump();
    if (!pumped.has_value()) return lhal::v2::make_unexpected(pumped.error());
    SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
    return {};
}

TEST(MuxRemoteEventValidation, KnownMalformedEventFailsPollWithoutCallingHandler)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    RawEventCapture capture;
    session.setEventHandler(&RawEventCapture::onEvent, &capture);

    const uint8_t malformed[]{remote::kEventGpioState, 1, 7, 0, 2};
    auto queued = queuePeerFrame(pair, frame::Kind::Event, 3, {malformed, sizeof(malformed)});
    ASSERT_TRUE(queued.has_value()) << "err=" << error::toString(queued.error());

    auto polled = session.poll();
    ASSERT_FALSE(polled.has_value());
    EXPECT_EQ(polled.error(), error::error_t::PROTOCOL_ERROR);
    EXPECT_EQ(capture.calls, 0u);
}

TEST(MuxRemoteEventValidation, DecoderReadErrorDoesNotCarryEventErrorIntoNextPoll)
{
    class FailsAfterFrame : public FragmentedMemorySource {
    public:
        using FragmentedMemorySource::FragmentedMemorySource;

        result_t<data::ConstDataSpan> peek(size_t max_len) override
        {
            if (eof() && !failed) {
                failed = true;
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return FragmentedMemorySource::peek(max_len);
        }

    private:
        bool failed = false;
    };
    const uint8_t body[]{remote::kEventGpioState, 1};
    uint8_t wire[frame::kMaxFrameSize]{};
    auto encoded = frame::encodeChecked({wire, sizeof(wire)}, frame::Kind::Event, 0, {body, sizeof(body)});
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    FailsAfterFrame source{{wire, encoded.value()}, sizeof(wire)};
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, source, pair.wire_ab.sink()};
    auto first = session.poll();
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    auto next = session.poll();
    EXPECT_TRUE(next.has_value()) << error::toString(next.error());
}

TEST(MuxRemoteEventValidation, KnownMalformedEventFailsActiveRequest)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    RawEventCapture capture;
    session.setEventHandler(&RawEventCapture::onEvent, &capture);

    const uint8_t malformed[]{remote::kEventGpioState, 1, 7, 0, 2};
    auto queued = queuePeerFrame(pair, frame::Kind::Event, 5, {malformed, sizeof(malformed)});
    ASSERT_TRUE(queued.has_value()) << "err=" << error::toString(queued.error());
    const uint8_t script[]{0};

    auto requested = session.request({script, sizeof(script)});
    ASSERT_FALSE(requested.has_value());
    EXPECT_EQ(requested.error(), error::error_t::PROTOCOL_ERROR);
    EXPECT_EQ(capture.calls, 0u);
}

TEST(MuxRemoteEventValidation, UnknownEventIsForwardCompatibleAndDeliveredRaw)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    RawEventCapture capture;
    session.setEventHandler(&RawEventCapture::onEvent, &capture);

    const uint8_t unknown[]{0x7F, 0xAA, 0x55};
    auto queued = queuePeerFrame(pair, frame::Kind::Event, 4, {unknown, sizeof(unknown)});
    ASSERT_TRUE(queued.has_value()) << "err=" << error::toString(queued.error());

    auto polled = session.poll();
    ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
    EXPECT_EQ(capture.calls, 1u);
    EXPECT_EQ(capture.kind, 0x7F);
}

TEST(MuxRemoteEventValidation, UnsolicitedTerminalFramesDoNotPoisonSession)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t response[]{static_cast<uint8_t>(error::error_t::OK), 0, 0};
    auto queued_response = queuePeerFrame(pair, frame::Kind::Response, 42, {response, sizeof(response)});
    ASSERT_TRUE(queued_response.has_value()) << "err=" << error::toString(queued_response.error());
    auto response_poll = session.poll();
    ASSERT_TRUE(response_poll.has_value()) << "err=" << error::toString(response_poll.error());
    EXPECT_EQ(session.lastResponse().size, 0u);

    const uint8_t control[]{static_cast<uint8_t>(error::error_t::IO_ERROR)};
    auto queued_control = queuePeerFrame(pair, frame::Kind::Control, 43, {control, sizeof(control)});
    ASSERT_TRUE(queued_control.has_value()) << "err=" << error::toString(queued_control.error());
    auto control_poll = session.poll();
    ASSERT_TRUE(control_poll.has_value()) << "err=" << error::toString(control_poll.error());
    EXPECT_EQ(session.lastRemoteError(), error::error_t::OK);
}

}  // namespace
