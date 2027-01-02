// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"

using namespace test_mux_remote;

namespace {

class StreamRxDeadline : public ::testing::Test {
protected:
    static constexpr size_t bytes    = 10 * frame::kMaxDataPayload;
    static constexpr uint32_t budget = 350;
    SessionPair pair;
    EchoUARTBus device;
    uart::Accessor accessor;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    uint8_t other_bytes[32]{};
    data::MemorySink other{other_bytes, sizeof(other_bytes)};
    uint8_t other_id = 0xFF;
    size_t polls     = 0;
    size_t chunks    = 10;
    size_t pings     = 0;
    bool drop_pong   = false;
    bool fail_last   = false;

    struct TimedSink : data::MemorySink {
        using MemorySink::MemorySink;
        std::optional<uint32_t> last_rx_ms;
        size_t fail_at  = SIZE_MAX;
        size_t accepted = 0;
        result_t<void> commit(size_t n) override
        {
            auto r = MemorySink::commit(n);
            if (r.has_value() && n) last_rx_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
            accepted = r.has_value() ? n : 0;
            // Keeps the bytes and still fails, like a writer whose flush fails.
            if (written() == fail_at) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            return r;
        }
        size_t partialCommitAccepted() const override
        {
            return accepted;
        }
        bool commitNeverFails() const override
        {
            return false;
        }
    };

    void pump()
    {
        auto serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
        if (!server.hasPendingStreams()) return;
        // One real UART chunk per tick. Ten ticks exceed the call budget
        // while each gap stays well below it. Keep servicing Ping throughout.
        // The first chunk goes at once: a sleep that overruns on a slow machine
        // must not use up the first-byte budget.
        if (polls != 0) std::this_thread::sleep_for(std::chrono::milliseconds(65));
        ++polls;
        if (polls <= chunks || polls > 16) {
            auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
            ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
        } else if (other_id != 0xFF) {
            const uint8_t value = 42;
            auto sent           = pair.enc_b.writeFrame(frame::Kind::Data, other_id, {&value, 1});
            ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
        }
        serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
    }

    void run(bool live, bool concurrent)
    {
        uart::AccessConfig cfg{};
        cfg.baud_rate          = 921600;
        cfg.first_byte_timeout = bus::WaitFor::ms(100);
        auto bound             = accessor.bind(device);
        ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
        auto configured = accessor.setConfig(cfg);
        ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
        auto registered = server.registerUART(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.rx_queue.assign(bytes, 0x53);
        handler.server             = &server;
        handler.advertise_liveness = live;
        handler.max_inflight       = concurrent ? 2 : 1;
        adapter.setHandler(
            [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
               data::MuxFrameDecoder& dec) -> result_t<void> {
                auto& self = *static_cast<StreamRxDeadline*>(ctx);
                if (kind == frame::Kind::Ping) {
                    ++self.pings;
                    if (self.drop_pong) return {};
                }
                return remote::RemoteServerHandler::handler(&self.handler, kind, seq, payload, enc, dec);
            },
            this);
        session.setPeerPoll([](void* ctx) { static_cast<StreamRxDeadline*>(ctx)->pump(); }, this);
        auto config                = session.getConfig();
        config.response_timeout_ms = 160;
        session.setConfig(config);
        auto hello = session.hello();
        ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
        ASSERT_EQ(session.peerSupportsLiveness(), live);
        ASSERT_EQ(session.peerSupportsConcurrent(), live && concurrent);
        if (chunks < 10) {
            other_id = session.attachStream(nullptr, &other);
            ASSERT_NE(other_id, 0xFF);
        }
        uint8_t buf[bytes]{};
        TimedSink dst{buf, sizeof(buf)};
        if (fail_last) dst.fail_at = bytes;
        const uint32_t start = static_cast<uint32_t>(lhal::v2::runtime::millis());
        if (concurrent && !live) {
            // The transfer helper negotiates concurrency only with live peers.
            // Exercise the unmonitored session branch directly.
            auto encode = [](void*, uint8_t id, data::DataSpan out) -> result_t<size_t> {
                data::MemorySink script{out};
                bytecode::BytecodeEncoder encoder{script};
                auto r = encoder.streamTransfer(types::bus_kind_t::UART, 0, id, 0, bytes, {});
                if (r.has_value()) r = encoder.end();
                if (!r.has_value()) return lhal::v2::make_unexpected(r.error());
                return script.written();
            };
            uint8_t response[frame::kMaxPayload];
            auto r = session.requestStreamConcurrent(encode, nullptr, nullptr, &dst, {response, sizeof(response)},
                                                     budget, nullptr, nullptr, nullptr, nullptr,
                                                     types::bus_kind_t::UART, 0, nullptr, &dst.last_rx_ms);
            ASSERT_TRUE(r.has_value()) << error::toString(r.error());
        } else {
            auto r = remote::remoteTransferWire(session.sharedHandle(), types::bus_kind_t::UART, 0, {}, {}, nullptr, 0,
                                                &dst, bytes, 100);
            if (chunks < 10 || drop_pong) {
                ASSERT_FALSE(r.has_value());
                EXPECT_EQ(r.error(), error::error_t::TIMEOUT_ERROR);
            } else if (fail_last) {
                ASSERT_FALSE(r.has_value());
                EXPECT_EQ(r.error(), error::error_t::IO_ERROR);
            } else {
                ASSERT_TRUE(r.has_value()) << error::toString(r.error());
                EXPECT_EQ(r->rx, bytes);
            }
        }
        const uint32_t now = static_cast<uint32_t>(lhal::v2::runtime::millis());
        if (live) {
            EXPECT_GT(pings, 0u);
        }
        if (drop_pong) {
            EXPECT_GT(dst.written(), 0u);
            EXPECT_LT(dst.written(), bytes);
        } else if (chunks < 10) {
            EXPECT_EQ(dst.written(), chunks * frame::kMaxDataPayload);
            EXPECT_GT(other.written(), 0u);
            const auto idle = now - dst.last_rx_ms.value_or(start);
            EXPECT_GE(idle, budget - 2);
            // No upper bound: a slow machine only stretches it. Were other
            // traffic to extend the deadline, the transfer would resume and
            // succeed, which the checks above reject.
            session.detachStream(other_id);
        } else {
            EXPECT_GT(now - start, budget);
            EXPECT_EQ(dst.written(), bytes);
            EXPECT_TRUE(std::all_of(buf, buf + bytes, [](uint8_t b) { return b == 0x53; }));
        }
    }
};

TEST_F(StreamRxDeadline, Unmonitored)
{
    run(false, false);
}

TEST_F(StreamRxDeadline, Monitored)
{
    run(true, false);
}

TEST_F(StreamRxDeadline, ConcurrentMonitored)
{
    run(true, true);
}

TEST_F(StreamRxDeadline, ConcurrentUnmonitored)
{
    run(false, true);
}

TEST_F(StreamRxDeadline, StalledAfterProgress)
{
    chunks = 4;
    run(true, true);
}

TEST_F(StreamRxDeadline, OtherDataAndPongCannotExtendFirstByteWait)
{
    chunks = 0;
    run(true, false);
}

TEST_F(StreamRxDeadline, MissingPongStillTimesOut)
{
    drop_pong = true;
    run(true, true);
}

TEST_F(StreamRxDeadline, SinkFailureAfterTakingTheLastBytesIsReported)
{
    fail_last = true;
    run(true, true);
}

class BlockedServerOutput : public ::testing::Test {
protected:
    SessionPair pair;
    EchoUARTBus device;
    uart::AccessConfig cfg{};
    uart::Accessor accessor;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    MuxFrameCapture capture;
    uint8_t received[4]{};
    data::MemorySink rx{received, sizeof(received)};

    void SetUp() override
    {
        handler.server = &server;
        adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
        adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
        ASSERT_TRUE(pair.dec_a.setSink(2, rx));
        auto full = pair.wire_ba.sink().reserve(pair.wire_ba.free());
        ASSERT_TRUE(full.has_value()) << error::toString(full.error());
        auto committed = pair.wire_ba.sink().commit(full->size);
        ASSERT_TRUE(committed.has_value()) << error::toString(committed.error());
        ASSERT_EQ(pair.wire_ba.free(), 0u);
    }

    void fill(size_t free)
    {
        for (size_t i = free; i < data::BlockSource::kMaxBlocks; ++i) {
            auto queued = pair.enc_b.writeDelimiter();
            ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        }
    }

    void ping(uint8_t seq)
    {
        auto queued = pair.enc_a.writeFrame(frame::Kind::Ping, seq, {});
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        auto serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
        EXPECT_EQ(pair.wire_ab.buffered(), 0u);
    }

    void drain()
    {
        for (int i = 0; i < 2; ++i) {
            auto serviced = adapter.service();
            ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
            pumpValue(pair.dec_a, pair.wire_ba.source());
        }
        EXPECT_EQ(pair.enc_b.output().blockCount(), 0u);
    }

    void receiveUnderPressure(size_t free)
    {
        cfg.baud_rate          = 921600;
        cfg.first_byte_timeout = bus::WaitFor::ms(100);
        auto bound             = accessor.bind(device);
        ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
        auto configured = accessor.setConfig(cfg);
        ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
        auto registered = server.registerUART(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.rx_queue = {0x53};
        uint8_t buf[remote::kMaxScriptSize];
        data::MemorySink script{buf, sizeof(buf)};
        bytecode::BytecodeEncoder encoder{script};
        auto encoded = encoder.streamTransfer(types::bus_kind_t::UART, 0, 2, 0, 1, {});
        if (encoded.has_value()) encoded = encoder.end();
        ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        auto handled = handleScript(handler, 7, {buf, script.written()}, pair.enc_b, pair.dec_b);
        ASSERT_TRUE(handled.has_value()) << error::toString(handled.error());
        fill(free);
        ping(9);
        EXPECT_EQ(device.read_calls, free == 3 ? 1u : 0u);
        EXPECT_TRUE(server.hasPendingStreams());
        pair.wire_ba.reset();
        drain();
        EXPECT_FALSE(server.hasPendingStreams());
        uint8_t seq;
        EXPECT_EQ(handler.encodeActiveSeqs(&seq, 1), 0u);
        EXPECT_EQ(device.read_calls, 1u);
        ASSERT_EQ(rx.written(), 1u);
        EXPECT_EQ(received[0], 0x53);
        size_t pongs = 0, responses = 0;
        for (const auto& f : capture.frames) {
            if (f.kind == frame::Kind::Pong) {
                ++pongs;
                EXPECT_EQ(f.seq, 9);
                EXPECT_EQ(f.payload, (std::vector<uint8_t>{7}));
            } else if (f.kind == frame::Kind::Response) {
                ++responses;
                EXPECT_EQ(f.seq, 7);
                remote::ResponseDecoder decoder;
                auto decoded = decoder.decode({f.payload.data(), f.payload.size()});
                ASSERT_TRUE(decoded.has_value()) << error::toString(decoded.error());
                EXPECT_EQ(decoder.reportedStatus(), error::error_t::OK);
            }
        }
        EXPECT_EQ(pongs, 1u);
        EXPECT_EQ(responses, 1u);
    }
};

TEST_F(BlockedServerOutput, DataWaitsBeforeReading)
{
    receiveUnderPressure(2);
}

TEST_F(BlockedServerOutput, CompletedReadDefersResponseAcrossPing)
{
    receiveUnderPressure(3);
}

TEST_F(BlockedServerOutput, PongCanUseEitherControlSlot)
{
    fill(2);
    ping(8);
    // Credit must leave the last slot for the next Pong.
    ASSERT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - 1);
    ping(9);
    pair.wire_ba.reset();
    drain();
    std::vector<uint8_t> pongs;
    for (const auto& f : capture.frames) {
        if (f.kind == frame::Kind::Pong) pongs.push_back(f.seq);
    }
    EXPECT_EQ(pongs, (std::vector<uint8_t>{8, 9}));
}

TEST_F(BlockedServerOutput, FullQueueDropsOnlyCurrentPong)
{
    fill(0);
    ping(8);
    pair.wire_ba.reset();
    drain();
    ping(9);
    drain();
    size_t pongs = 0;
    for (const auto& f : capture.frames) {
        if (f.kind != frame::Kind::Pong) continue;
        ++pongs;
        EXPECT_EQ(f.seq, 9);
    }
    EXPECT_EQ(pongs, 1u);
}

TEST(RemoteServerStreamTransfer, I2SWriteReachesRegisteredBusAndCompletes)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    std::array<uint8_t, 513> payload{};
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 13u + 7u) & 0xFFu);
    }
    data::MemorySource src{payload.data(), payload.size()};
    const uint8_t stream_id = session.attachStream(&src, nullptr);
    ASSERT_NE(stream_id, 0xFF);

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.i2sConfig(0, cfg);
    if (e.has_value()) {
        e = enc.streamTransfer(types::bus_kind_t::I2S, 0, stream_id, static_cast<uint32_t>(payload.size()), 0, {});
    }
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto req = session.request({script_buf, script.written()});
    session.detachStream(stream_id);
    ASSERT_TRUE(req.has_value()) << "err=" << error::toString(req.error());
    auto chk = session.checkResponse();
    ASSERT_TRUE(chk.has_value()) << "err=" << error::toString(chk.error());

    EXPECT_GT(bus.write_calls, 1u);
    ASSERT_EQ(bus.bytes.size(), payload.size());
    EXPECT_EQ(0, ::memcmp(bus.bytes.data(), payload.data(), payload.size()));
    EXPECT_TRUE(src.eof());
}

TEST(RemoteServerStreamTransfer, I2SNonBlockingChunkPreservesSplitConfigInsideBorrowedAccess)
{
    RecordingI2SBus device{64};
    i2s::AccessConfig tx_cfg{};
    tx_cfg.sample_rate_hz  = 16000;
    tx_cfg.bits_per_sample = 16;
    tx_cfg.channels        = 1;
    tx_cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::Accessor accessor{device, tx_cfg};
    auto rx_cfg          = tx_cfg;
    rx_cfg.read_timeout  = bus::WaitFor::ms(731);
    rx_cfg.write_timeout = bus::WaitFor::ms(947);
    ASSERT_TRUE(accessor.rx().setConfig(rx_cfg).has_value());

    bytecode::BytecodeRunner runner;
    auto registered = runner.registerI2S(0, accessor);
    ASSERT_TRUE(registered.has_value()) << "err=" << error::toString(registered.error());
    auto begun = accessor.beginAccess(bus::WaitFor::ms(100));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const uint8_t payload[] = {1, 2, 3, 4};
    size_t actual_tx        = 0;
    auto written =
        remote::detail::RunnerAccess::i2sWriteNonBlockingChunk(runner, 0, {payload, sizeof(payload)}, actual_tx);
    auto ended = accessor.endAccess();

    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
    ASSERT_TRUE(ended.has_value()) << "err=" << error::toString(ended.error());
    EXPECT_EQ(actual_tx, sizeof(payload));
    EXPECT_EQ(device.last_cfg.write_timeout.microseconds(), 0u);
    EXPECT_EQ(accessor.tx().getConfig().write_timeout, tx_cfg.write_timeout);
    EXPECT_EQ(accessor.rx().getConfig().read_timeout, rx_cfg.read_timeout);
    EXPECT_EQ(accessor.rx().getConfig().write_timeout, rx_cfg.write_timeout);
}

TEST(RemoteServerStreamTransfer, I2SNonBlockingChunkReportsPartialTimeoutAndEndingFailure)
{
    class PartialTimeoutI2SBus final : public RecordingI2SBus {
    public:
        PartialTimeoutI2SBus() : RecordingI2SBus{64}
        {
        }

        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            last_cfg = context.config;
            if (!context.config.write_timeout.forever() && context.config.write_timeout.microseconds() == 0) {
                const size_t accepted = std::min<size_t>(3, len);
                auto bytes_in         = src->peek(accepted);
                if (!bytes_in.has_value()) return lhal::v2::make_unexpected(bytes_in.error());
                bytes.insert(bytes.end(), bytes_in->data, bytes_in->data + bytes_in->size);
                auto advanced = src->advance(bytes_in->size);
                if (!advanced.has_value()) return lhal::v2::make_unexpected(advanced.error());
                context.runtime.transfer_progress = bytes_in->size;
                failed_non_blocking               = true;
                return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            return RecordingI2SBus::writeBackend(context, src, len);
        }

        result_t<void> endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context) override
        {
            if (failed_non_blocking) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = error::error_t::IO_ERROR;
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return RecordingI2SBus::endOperationBackend(context);
        }

        bool failed_non_blocking = false;
    } device;

    RecordingI2SBus other_device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::TxAccessor accessor{device, cfg};
    i2s::TxAccessor other_accessor{other_device, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server  = &server;
    auto registered = server.registerI2S(0, accessor);
    ASSERT_TRUE(registered.has_value()) << "err=" << error::toString(registered.error());
    registered = server.registerI2S(1, other_accessor);
    ASSERT_TRUE(registered.has_value()) << "err=" << error::toString(registered.error());

    MuxFrameCapture responses;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &responses);
    auto start = [&](uint8_t seq, uint8_t bus_id, uint8_t stream_id) {
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder encoder{script};
        auto encoded = encoder.streamTransfer(types::bus_kind_t::I2S, bus_id, stream_id, 6, 0, {});
        if (encoded.has_value()) encoded = encoder.end();
        EXPECT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());
        if (!encoded.has_value()) return;
        auto handled = handleScript(handler, seq, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
        EXPECT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    };
    start(21, 0, 1);
    start(22, 1, 2);
    ASSERT_TRUE(server.hasPendingStreams());

    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 1, {payload, sizeof(payload)}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    auto polled = server.poll(pair.enc_b, 1);
    ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);

    ASSERT_EQ(responses.frames.size(), 1u);
    EXPECT_EQ(responses.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(responses.frames[0].seq, 21u);
    remote::ResponseDecoder response;
    auto decoded = remote::detail::decodeResponseStatus(
        {responses.frames[0].payload.data(), responses.frames[0].payload.size()}, &response);
    EXPECT_EQ(lhal_test_support::resultError(decoded), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(response.outcomeReported());
    EXPECT_EQ(response.reportedOutcome().operation(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(response.reportedOutcome().ending(), bus::EndState::Stuck);
    EXPECT_EQ(response.reportedOutcome().endingError(), error::error_t::IO_ERROR);
    const auto totals = response.storedData(0);
    ASSERT_EQ(totals.size, 8u);
    EXPECT_EQ(totals.data[0], 3u);
    for (size_t i = 1; i < totals.size; ++i) EXPECT_EQ(totals.data[i], 0u);
    EXPECT_EQ(device.bytes, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(accessor.getConfig().write_timeout, cfg.write_timeout);
    EXPECT_TRUE(server.hasPendingStreams());
}

TEST(RemoteServerStreamTransfer, I2SNonBlockingDmaStallUsesWriteTimeoutAfterLastProgress)
{
    class StallAfterPartialI2SBus final : public RecordingI2SBus {
    public:
        StallAfterPartialI2SBus() : RecordingI2SBus{64}
        {
        }

        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            if (!context.config.write_timeout.forever() && context.config.write_timeout.microseconds() == 0) {
                ++non_blocking_calls;
                if (non_blocking_calls == 2) {
                    const size_t accepted = std::min<size_t>(2, len);
                    auto bytes_in         = src->peek(accepted);
                    if (!bytes_in.has_value()) return lhal::v2::make_unexpected(bytes_in.error());
                    bytes.insert(bytes.end(), bytes_in->data, bytes_in->data + bytes_in->size);
                    auto advanced = src->advance(bytes_in->size);
                    if (!advanced.has_value()) return lhal::v2::make_unexpected(advanced.error());
                    context.runtime.transfer_progress = bytes_in->size;
                }
                return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            return RecordingI2SBus::writeBackend(context, src, len);
        }

        size_t non_blocking_calls = 0;
    } device;

    RecordingI2SBus other_device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = bus::WaitFor::ms(30);
    i2s::TxAccessor accessor{device, cfg};
    i2s::TxAccessor other_accessor{other_device, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server  = &server;
    auto registered = server.registerI2S(0, accessor);
    ASSERT_TRUE(registered.has_value()) << "err=" << error::toString(registered.error());
    registered = server.registerI2S(1, other_accessor);
    ASSERT_TRUE(registered.has_value()) << "err=" << error::toString(registered.error());

    MuxFrameCapture responses;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &responses);
    auto start = [&](uint8_t seq, uint8_t bus_id, uint8_t stream_id) {
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder encoder{script};
        auto encoded = encoder.streamTransfer(types::bus_kind_t::I2S, bus_id, stream_id, 6, 0, {});
        if (encoded.has_value()) encoded = encoder.end();
        EXPECT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());
        if (!encoded.has_value()) return;
        auto handled = handleScript(handler, seq, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
        EXPECT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    };
    start(31, 0, 1);
    start(32, 1, 2);

    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 1, {payload, sizeof(payload)}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    // The partial write at 100 clears the stall that began at 80. The
    // subsequent zero-byte write starts a new 30 ms deadline at 101.
    for (uint32_t now : {80u, 100u, 101u}) {
        auto polled = server.poll(pair.enc_b, now);
        ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
        EXPECT_EQ(pair.enc_b.output().blockCount(), 0u) << "now=" << now;
    }
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 2, {payload, sizeof(payload)}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    auto polled = server.poll(pair.enc_b, 110);
    ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(responses.frames.size(), 1u);
    EXPECT_EQ(responses.frames[0].seq, 32u);
    responses.frames.clear();
    polled = server.poll(pair.enc_b, 130);
    ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
    EXPECT_EQ(pair.enc_b.output().blockCount(), 0u);
    polled = server.poll(pair.enc_b, 131);
    ASSERT_TRUE(polled.has_value()) << "err=" << error::toString(polled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);

    ASSERT_EQ(responses.frames.size(), 1u);
    EXPECT_EQ(responses.frames[0].seq, 31u);
    remote::ResponseDecoder response;
    auto decoded = remote::detail::decodeResponseStatus(
        {responses.frames[0].payload.data(), responses.frames[0].payload.size()}, &response);
    EXPECT_EQ(lhal_test_support::resultError(decoded), error::error_t::TIMEOUT_ERROR);
    const auto totals = response.storedData(remote::kDefaultStoreId);
    ASSERT_EQ(totals.size, 8u);
    EXPECT_EQ(totals.data[0], 2u);
    for (size_t i = 1; i < totals.size; ++i) EXPECT_EQ(totals.data[i], 0u);
    EXPECT_EQ(device.bytes, (std::vector<uint8_t>{1, 2}));
    EXPECT_FALSE(server.hasPendingStreams());

    auto check_stall_limit = [&](bus::Wait timeout, uint32_t elapsed) {
        cfg.write_timeout = timeout;
        ASSERT_TRUE(accessor.setConfig(cfg).has_value());
        server.setPendingStreamTimeout(20);
        responses.frames.clear();
        start(33, 0, 1);
        start(34, 1, 2);
        ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 1, {payload, sizeof(payload)}).has_value());
        pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
        ASSERT_TRUE(server.poll(pair.enc_b, 200).has_value());
        if (elapsed != 0) {
            ASSERT_TRUE(server.poll(pair.enc_b, 200 + elapsed - 1).has_value());
            EXPECT_EQ(pair.enc_b.output().blockCount(), 0u);
            ASSERT_TRUE(server.poll(pair.enc_b, 200 + elapsed).has_value());
        }
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        auto reply = std::find_if(responses.frames.begin(), responses.frames.end(),
                                  [](const auto& frame) { return frame.seq == 33; });
        ASSERT_NE(reply, responses.frames.end());
        auto status = remote::detail::decodeResponseStatus({reply->payload.data(), reply->payload.size()});
        EXPECT_EQ(lhal_test_support::resultError(status), error::error_t::TIMEOUT_ERROR);
        server.abortPendingStream();
    };
    check_stall_limit(bus::WaitFor::ms(0), 0);
    check_stall_limit(bus::WaitForever{}, 21);
}

TEST(RemoteTransferWire, OverlongSourceIsCappedAtRequestedTxLen)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus device_bus{64};
    i2s::TxAccessor tx{device_bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    std::array<uint8_t, 20> payload{};
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(i + 1);
    }
    data::MemorySource src{payload.data(), payload.size()};
    i2s::Bus_remote host_bus{session, 0};
    i2s::TxAccessor host_tx{host_bus, cfg};

    auto written = host_tx.write(src, 8);
    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error());
    EXPECT_EQ(written.value(), 8u);

    ASSERT_EQ(device_bus.bytes.size(), 8u);
    EXPECT_EQ(0, ::memcmp(device_bus.bytes.data(), payload.data(), 8));
    EXPECT_FALSE(src.eof());
    auto rest = src.peek(payload.size());
    ASSERT_TRUE(rest.has_value()) << "err=" << error::toString(rest.error());
    ASSERT_EQ(rest.value().size, payload.size() - 8);
    EXPECT_EQ(rest.value().data[0], payload[8]);
}

TEST(RemoteTransferWire, I2SShortReadsReturnAfterOnePhysicalRead)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    i2s::AccessConfig cfg{};
    cfg.lock_wait    = bus::WaitFor::ms(0);
    cfg.read_timeout = bus::WaitFor::ms(0);
    RecordingI2SBus device_bus{64};
    i2s::RxAccessor device_rx{device_bus, cfg};
    auto registered = server.registerI2S(0, device_rx);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll([](void* ctx) { (void)static_cast<remote::RemoteServerAdapter*>(ctx)->service(); }, &adapter);

    i2s::Bus_remote host_bus{session, 0};
    i2s::RxAccessor host_rx{host_bus, cfg};
    uint8_t bytes[8]          = {};
    device_bus.read_available = 2;
    auto partial              = host_rx.read(bytes, sizeof(bytes));
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(*partial, 2u);
    EXPECT_EQ(device_bus.read_calls, 1u);
    EXPECT_EQ(bytes[1], 0x39);

    device_bus.read_available = 0;
    auto empty                = host_rx.read(bytes, sizeof(bytes));
    ASSERT_TRUE(empty.has_value()) << error::toString(empty.error());
    EXPECT_EQ(*empty, 0u);
    EXPECT_EQ(device_bus.read_calls, 2u);
}

TEST(RemoteTransferWire, UARTHostTransferRoundtripThroughServer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.baud_rate          = 921600;
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(100);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(20);
    cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(100);
    EchoUARTBus device_bus;
    uart::Accessor acc{device_bus, cfg};
    auto reg = server.registerUART(0, acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    uint8_t tx[]           = {0xE1, 0xE2, 0xE3, 0xE4, 0xE5};
    uint8_t rx[sizeof(tx)] = {};
    data::MemorySource src{tx, sizeof(tx)};
    data::MemorySink dst{rx, sizeof(rx)};
    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::Accessor host_accessor{host_bus, cfg};

    auto result = host_accessor.transfer(src, sizeof(tx), dst, sizeof(rx));
    ASSERT_TRUE(result.has_value()) << "err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, sizeof(tx));
    EXPECT_EQ(result->rx, sizeof(rx));
    EXPECT_TRUE(src.eof());
    EXPECT_EQ(0, ::memcmp(rx, tx, sizeof(tx)));
    EXPECT_EQ(device_bus.last_cfg.baud_rate, 921600u);

    device_bus.max_write_per_call   = 2;
    device_bus.timeout_after_writes = device_bus.write_calls + 1;
    data::MemorySource partial_source{tx, sizeof(tx)};
    auto partial = host_accessor.write(partial_source, sizeof(tx));
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(*partial, 2u);
    auto remaining = partial_source.peek(sizeof(tx));
    ASSERT_TRUE(remaining.has_value()) << error::toString(remaining.error());
    ASSERT_EQ(remaining->size, sizeof(tx) - 2u);
    EXPECT_EQ(remaining->data[0], tx[2]);

    auto empty = host_accessor.write(partial_source, remaining->size);
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::TIMEOUT_ERROR);
    device_bus.timeout_after_writes = SIZE_MAX;
    device_bus.max_write_per_call   = SIZE_MAX;
    auto rest                       = host_accessor.write(partial_source, remaining->size);
    ASSERT_TRUE(rest.has_value()) << error::toString(rest.error());
    EXPECT_EQ(*rest, sizeof(tx) - 2u);
    EXPECT_TRUE(partial_source.eof());

    device_bus.tx_end_error = error::error_t::TIMEOUT_ERROR;
    auto one_shot           = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(one_shot.has_value()) << error::toString(one_shot.error());
    EXPECT_EQ(*one_shot, sizeof(tx));
    bus::ScopedAccess scope{host_accessor.tx(), bus::WaitFor::ms(0)};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    auto written = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    auto ended = scope.finish();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), error::error_t::TIMEOUT_ERROR);
    device_bus.tx_end_error = error::error_t::OK;
    auto resumed            = host_accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(resumed.has_value()) << error::toString(resumed.error());
    EXPECT_EQ(*resumed, sizeof(tx));
}

TEST(RemoteTransferWire, UARTReadTimeoutReturnsActualShortLengthThroughServer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(30);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(5);
    EchoUARTBus device_bus;
    device_bus.rx_queue = {0x31, 0x32, 0x33};
    uart::Accessor device_acc{device_bus, cfg};
    ASSERT_TRUE(server.registerUART(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::RxAccessor host_rx{host_bus, cfg};
    uint8_t rx[8] = {};
    data::MemorySink dst{rx, sizeof(rx)};
    auto read = host_rx.read(dst, sizeof(rx));

    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(read.value(), 3u);
    EXPECT_EQ(dst.written(), 3u);
    EXPECT_EQ(device_bus.read_calls, 1u);
    EXPECT_EQ(rx[0], 0x31);
    EXPECT_EQ(rx[1], 0x32);
    EXPECT_EQ(rx[2], 0x33);
}

TEST(RemoteTransferWire, UARTLargeReadUsesInterByteTimeoutForContinuationChunk)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig cfg{};
    cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(100);
    cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(20);
    EchoUARTBus device_bus;
    device_bus.rx_queue.resize(frame::kMaxDataPayload + 8, 0x5A);
    uart::Accessor device_acc{device_bus, cfg};
    ASSERT_TRUE(server.registerUART(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    uart::Bus_remote host_bus{session, 0, uart::IBusConfig{}};
    uart::RxAccessor host_rx{host_bus, cfg};
    std::array<uint8_t, frame::kMaxDataPayload + 32> rx{};
    data::MemorySink dst{rx.data(), rx.size()};
    auto read = host_rx.read(dst, rx.size());

    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(read.value(), frame::kMaxDataPayload + 8);
    ASSERT_EQ(device_bus.read_first_timeouts.size(), 2u);
    EXPECT_EQ(device_bus.read_first_timeouts[0], bus::detail::waitMilliseconds(cfg.first_byte_timeout));
    EXPECT_EQ(device_bus.read_first_timeouts[1], bus::detail::waitMilliseconds(cfg.inter_byte_timeout));
    EXPECT_EQ(device_acc.rx().getConfig().first_byte_timeout, cfg.first_byte_timeout);
}

TEST(RemoteUARTTimeout, ResponseDeadlineIncludesConfiguredNominalTimeouts)
{
    EXPECT_EQ(remote::detail::remoteUartWriteResponseTimeoutMs(100, 5), 750u);
    EXPECT_EQ(remote::detail::remoteUartReadResponseTimeoutMs(100, 20, 5), 430u);
    EXPECT_EQ(remote::detail::remoteUartTransferResponseTimeoutMs(100, 100, 20, 5, 5), 930u);
    EXPECT_EQ(remote::detail::remoteUartTransferResponseTimeoutMs(100, 100, 20, 0, 5), 430u);
}

TEST(RemoteBusTimeout, ResponseDeadlineDerivesFromAccessConfig)
{
    // I2C: ceil(10 bytes * 9 bits / 100 kHz) = 1 ms wire + 1000 ms stall
    // allowance + 250 ms margin.
    auto interval = remote::detail::remoteIntervalResponseTimeoutMs(bus::WaitFor::ms(1000), 5000);
    ASSERT_TRUE(interval.has_value()) << error::toString(interval.error());
    EXPECT_EQ(*interval, 1250u);
    auto capped = remote::detail::remoteIntervalResponseTimeoutMs(bus::WaitForever{}, 1000);
    ASSERT_TRUE(capped.has_value()) << error::toString(capped.error());
    EXPECT_EQ(*capped, 1250u);
    // SPI payload only: ceil(1000 bytes * 8 bits * 1000 / 1 MHz) = 8 ms wire
    // + 250 ms margin.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000000, 500, 500, 0, 0, 0), 258u);
    // Descriptor phases are also on the wire: 1 payload byte + 4 command
    // bytes + 4 address bytes + 255 dummy clocks = 327 clocks at 1 kHz.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000, 1, 0, 4, 4, 255), 577u);
    // Payload and phase clocks share one ceil operation.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1000000, 1000, 0, 2, 3, 7), 259u);
    // Independent lengths must saturate instead of wrapping their size_t sum.
    EXPECT_EQ(remote::detail::remoteSpiResponseTimeoutMs(1, SIZE_MAX, SIZE_MAX, UINT8_MAX, UINT8_MAX, UINT8_MAX),
              types::TIMEOUT_FOREVER - 1);
    EXPECT_EQ(remote::detail::remoteWireBitDurationMs(UINT32_MAX - 1u, 1000), UINT32_MAX - 1u);
    EXPECT_EQ(remote::detail::remoteWireBitDurationMs(UINT32_MAX, 1000), UINT32_MAX);
    // PCM: 3200 bytes of 16-bit mono @ 16 kHz = 1600 frames = 100 ms.
    EXPECT_EQ(remote::detail::remotePcmDurationMs(16000, 16, 1, 3200), 100u);
    // 16-bit stereo @ 44.1 kHz: 4-byte frames.
    EXPECT_EQ(remote::detail::remotePcmDurationMs(44100, 16, 2, 4410 * 4), 100u);
    EXPECT_EQ(remote::detail::remotePcmResponseTimeoutMs(16000, 16, 1, 1000, 3200), 1350u);
    // Saturation must clamp below the TIMEOUT_FOREVER sentinel.
    EXPECT_EQ(remote::detail::remotePcmResponseTimeoutMs(16000, 16, 1, UINT32_MAX, 0), types::TIMEOUT_FOREVER - 1);
}

TEST(RemoteAtomicTransfer, OversizeI2CReadIsRejectedBeforeWireActivity)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    attachRealServer(session, adapter, handler, server);

    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote host_bus{session, 0, bus_cfg};
    i2c::MasterAccessConfig cfg{};
    cfg.address     = 0x42;
    cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(100);
    i2c::MasterAccessor host_acc{host_bus, cfg};

    std::array<uint8_t, remote::kMaxTransferRx + 1> rx{};
    data::MemorySink dst{rx.data(), rx.size()};

    auto read = host_acc.read(dst, rx.size());
    ASSERT_FALSE(lhal_test_support::resultCompleted(read));
    EXPECT_EQ(lhal_test_support::resultOperation(read), error::error_t::UNSUPPORTED);
    EXPECT_EQ(dst.written(), 0u);
    EXPECT_EQ(device_bus.transfer_calls, 0u);
}

TEST(RemoteAtomicTransfer, FragmentedHostSourceStillProducesOneI2CTransaction)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, remote::kMaxTransferRx};
    i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x42;
    i2c::TransferDesc desc;
    desc.prefix_len = 2;
    desc.prefix[0]  = 0x12;
    desc.prefix[1]  = 0x34;
    std::array<uint8_t, 200> tx{};
    for (size_t i = 0; i < tx.size(); ++i) {
        tx[i] = static_cast<uint8_t>(i);
    }
    FragmentedMemorySource src{{tx.data(), tx.size()}, 17};

    auto transferred = transferI2cThroughAccessor(host_bus, cfg, desc, &src, tx.size(), nullptr, 0);
    ASSERT_TRUE(transferred.has_value()) << "err=" << error::toString(transferred.error());
    EXPECT_TRUE(src.eof());
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    EXPECT_EQ(device_bus.tx_bytes, std::vector<uint8_t>(tx.begin(), tx.end()));
}

TEST(RemoteServer, RejectsUnconfiguredButAcceptsIntervalsAboveServerCap)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    i2c::IBus backend;
    remote::I2CSlot slot;
    EXPECT_FALSE(slot.acc_cfg.configured());
    i2c::MasterAccessor unset{backend, slot.acc_cfg};
    auto rejected = server.registerI2C(0, unset);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_STATE);
    i2c::MasterAccessConfig cfg{};
    cfg.stall_limit = bus::WaitFor::ms(17);
    i2c::MasterAccessor infinite{backend, cfg};
    auto infinite_registered = server.registerI2C(0, infinite);
    ASSERT_TRUE(infinite_registered.has_value()) << error::toString(infinite_registered.error());
    cfg.lock_wait = bus::WaitFor::ms(1001);
    i2c::MasterAccessor over{backend, cfg};
    auto over_registered = server.registerI2C(1, over);
    ASSERT_TRUE(over_registered.has_value()) << error::toString(over_registered.error());
    cfg.lock_wait = bus::WaitFor::ms(123);
    i2c::MasterAccessor allowed{backend, cfg};
    auto registered = server.registerI2C(2, allowed);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    EXPECT_EQ(allowed.getConfig().lock_wait.microseconds(), 123000u);
}

TEST(RemoteServer, ManualUartChecksRxWriteTimeoutUsedByCoalescedFlush)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    uart::IBus backend;
    uart::Accessor acc{backend, uart::AccessConfig{}};
    auto rx_cfg          = acc.rx().getConfig();
    rx_cfg.write_timeout = lhal::v2::bus::WaitFor::ms(1001);
    auto changed         = acc.rx().setConfig(rx_cfg);
    ASSERT_TRUE(changed.has_value()) << error::toString(changed.error());
    auto rejected = server.registerUART(0, acc);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    rx_cfg.write_timeout = lhal::v2::bus::WaitFor::ms(1000);
    changed              = acc.rx().setConfig(rx_cfg);
    ASSERT_TRUE(changed.has_value()) << error::toString(changed.error());
    auto accepted = server.registerUART(0, acc);
    ASSERT_TRUE(accepted.has_value()) << error::toString(accepted.error());
}

TEST(RemoteServer, AllManualKindsAcceptTheirAcquisitionWait)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    spi::IBus spi_bus;
    uart::IBus uart_bus;
    i2s::IBus i2s_bus;
    pdm::IBus pdm_bus;
    spi::MasterAccessor unset_spi;
    uart::Accessor unset_uart;
    i2s::Accessor unset_i2s;
    pdm::RxAccessor unset_pdm;
    EXPECT_EQ(server.registerSPI(0, unset_spi).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerUART(0, unset_uart).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerI2S(0, unset_i2s).error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(server.registerPDM(0, unset_pdm).error(), error::error_t::INVALID_STATE);
    uint8_t id = 0;
    for (bus::Wait wait : {bus::Wait{bus::WaitForever{}}, bus::Wait{bus::WaitFor::ms(1001)}}) {
        spi::MasterAccessConfig spi_cfg;
        uart::AccessConfig uart_cfg;
        i2s::AccessConfig i2s_cfg;
        pdm::AccessConfig pdm_cfg;
        spi_cfg.lock_wait  = wait;
        uart_cfg.lock_wait = wait;
        i2s_cfg.lock_wait  = wait;
        pdm_cfg.lock_wait  = wait;
        spi::MasterAccessor spi_acc{spi_bus, spi_cfg};
        uart::Accessor uart_acc{uart_bus, uart_cfg};
        i2s::Accessor i2s_acc{i2s_bus, i2s_cfg};
        pdm::RxAccessor pdm_acc{pdm_bus, pdm_cfg};
        // Keep independent policy cases separate from the runner's eight-slot capacity.
        uint8_t branch_scratch[remote::kMaxScriptSize];
        remote::Server branch_server{{branch_scratch, sizeof(branch_scratch)}};
        auto spi_registered = branch_server.registerSPI(id, spi_acc);
        ASSERT_TRUE(spi_registered.has_value()) << error::toString(spi_registered.error());
        auto uart_registered = branch_server.registerUART(id, uart_acc);
        ASSERT_TRUE(uart_registered.has_value()) << error::toString(uart_registered.error());
        auto i2s_registered = branch_server.registerI2S(id, i2s_acc);
        ASSERT_TRUE(i2s_registered.has_value()) << error::toString(i2s_registered.error());
        auto pdm_registered = branch_server.registerPDM(id, pdm_acc);
        ASSERT_TRUE(pdm_registered.has_value()) << error::toString(pdm_registered.error());
        ++id;
    }
    uart::Accessor uart_acc{uart_bus, uart::AccessConfig{}};
    i2s::Accessor i2s_acc{i2s_bus, i2s::AccessConfig{}};
    uart::AccessConfig uart_cfg;
    uart_cfg.lock_wait = bus::WaitFor::ms(456);
    i2s::AccessConfig i2s_cfg;
    i2s_cfg.lock_wait = bus::WaitFor::ms(456);
    ASSERT_TRUE(uart_acc.rx().setConfig(uart_cfg).has_value());
    ASSERT_TRUE(i2s_acc.rx().setConfig(i2s_cfg).has_value());
    EXPECT_TRUE(server.registerUART(2, uart_acc).has_value());
    EXPECT_TRUE(server.registerI2S(2, i2s_acc).has_value());
    EXPECT_EQ(uart_acc.rx().getConfig().lock_wait.microseconds(), 456000u);
    EXPECT_EQ(i2s_acc.rx().getConfig().lock_wait.microseconds(), 456000u);
}

class UnopenedRemoteSpiBus : public spi::Bus_remote {
public:
    using spi::Bus_remote::Bus_remote;
    using spi::Bus_remote::endOperationBackend;
};
class RemoteSpiContext : public spi::MasterAccessor {
public:
    RemoteSpiContext(spi::IBus& bus, const spi::MasterAccessConfig& cfg)
        : spi::MasterAccessor{bus, cfg}, _probe_context{makeOperationContext(cfg)}
    {
    }
    auto& context()
    {
        return _probe_context;
    }

private:
    bus::OperationContext<spi::MasterAccessConfig> _probe_context;
};
TEST(RemoteAtomicTransfer, UnopenedSpiCloseOwnsNoTermination)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    UnopenedRemoteSpiBus backend{session, 0};
    RemoteSpiContext accessor{backend, spi::MasterAccessConfig{}};
    accessor.context().runtime.ending = bus::EndState::Unknown;
    auto ended                        = backend.endOperationBackend(accessor.context());
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::NotRun);
}

TEST(RemoteAtomicTransfer, SpiEndReportsLocalTransportAndPeerTimeouts)
{
    for (bool local_transport_timeout : {false, true}) {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        SplitRxSPIBus device_bus{64};
        spi::MasterAccessor device_acc{device_bus, spi::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerSPI(0, device_acc).has_value());
        attachRealServer(session, adapter, handler, server);
        spi::Bus_remote host_bus{session, 0};
        spi::MasterAccessor host{host_bus, spi::MasterAccessConfig{}};
        auto begun = host.beginAccess();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        // Stop polling the real server only after opening the remote transaction.
        if (local_transport_timeout) {
            auto cfg                = session.getConfig();
            cfg.response_timeout_ms = 5;
            session.setConfig(cfg);
            session.setPeerPoll(nullptr, nullptr);
        } else {
            device_bus.end_error = error::error_t::TIMEOUT_ERROR;
        }
        auto ended = host.endAccess();
        EXPECT_EQ(lhal_test_support::resultOperation(ended), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);
        if (local_transport_timeout) {
            EXPECT_TRUE(device_acc.inAccess());
            attachRealServer(session, adapter, handler, server);
            auto reopened = host.beginAccess(bus::WaitFor::ms(1000));
            ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
            auto finished = host.endAccess();
            ASSERT_TRUE(finished.has_value()) << error::toString(finished.error());
            EXPECT_FALSE(device_acc.inAccess());
        }
    }
}

TEST(RemoteAtomicTransfer, EmptySourceDistinguishesWouldBlockFromFinalUnderflow)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    spi::Bus_remote bus{session, 0};
    spi::MasterAccessConfig cfg{};
    spi::TransferDesc desc;
    spi::MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    peer.requests.clear();

    EmptyStateSource open{false};
    auto waiting = accessor.transfer(desc, &open, 1, nullptr, 0);
    ASSERT_FALSE(waiting.has_value());
    EXPECT_EQ(waiting.error(), error::error_t::WOULD_BLOCK);
    EXPECT_TRUE(peer.requests.empty());

    EmptyStateSource closed{true};
    auto drained = accessor.transfer(desc, &closed, 1, nullptr, 0);
    ASSERT_FALSE(drained.has_value());
    EXPECT_EQ(drained.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_TRUE(peer.requests.empty());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "err=" << error::toString(lhal_test_support::resultOperation(ended));
}

TEST(RemoteAtomicTransfer, PartialChunkThenEmptySourceReturnsUnderflowNotWouldBlock)
{
    struct PartialThenEmptySource final : public data::Source {
        uint8_t byte = 0x5A;
        bool sent    = false;
        result_t<data::ConstDataSpan> peek(size_t max_len) override
        {
            if (!sent && max_len > 0) {
                return data::ConstDataSpan{&byte, 1};
            }
            return data::ConstDataSpan{nullptr, 0};
        }
        result_t<void> advance(size_t n) override
        {
            if (n > 0) sent = true;
            return {};
        }
        bool eof() const override
        {
            return false;
        }
        bool closed() const override
        {
            return false;
        }
    };

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    ScriptCapturePeer peer{pair.enc_b};
    attachScriptCapturePeer(pair, peer, session);
    spi::Bus_remote bus{session, 0};
    spi::MasterAccessConfig cfg{};
    spi::TransferDesc desc;
    spi::MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    peer.requests.clear();

    PartialThenEmptySource partial;
    auto res = accessor.transfer(desc, &partial, 2, nullptr, 0);
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_TRUE(peer.requests.empty());

    auto ended = accessor.endAccess();
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "err=" << error::toString(lhal_test_support::resultOperation(ended));
}

TEST(RemoteServerStreamTransfer, SPIProxySelectsInlineAndStreamsAFullDisplayUnderOneAccess)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor accessor{proxy, spi::MasterAccessConfig{}};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    const auto limit              = remote::kMaxAtomicSPITx;
    constexpr size_t screen_bytes = 320 * 240 * 2;
    std::vector<uint8_t> tx;
    spi::TransferDesc desc{};
    size_t writes = 0;
    for (const auto count : {limit, limit + 1, screen_bytes}) {
        SCOPED_TRACE(count);
        const size_t offset = tx.size();
        tx.resize(offset + count);
        for (size_t i = offset; i < tx.size(); ++i) {
            tx[i] = static_cast<uint8_t>(23 * i + i / 32768);
        }
        desc.command          = static_cast<uint32_t>(0x2A + writes);
        desc.command_bytes    = 1;
        desc.address          = 0x1234;
        desc.address_bytes    = 2;
        desc.dummy_cycles     = 3;
        desc.command_dc_level = 0;
        desc.address_dc_level = 1;
        desc.data_dc_level    = 1;
        auto result           = accessor.transfer(desc, {tx.data() + offset, count}, {});
        ASSERT_TRUE(result.has_value()) << error::toString(result.error());
        EXPECT_EQ(result->tx, count);
        EXPECT_EQ(device_bus.transfer_calls, ++writes);
        EXPECT_EQ(device_bus.stream_calls, writes - 1);
        EXPECT_TRUE(device.inAccess());
    }
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_FALSE(device.inAccess());
    EXPECT_TRUE(device_bus.tx_bytes == tx);
    ASSERT_EQ(device_bus.commands.size(), 3u);
    for (size_t i = 0; i < device_bus.commands.size(); ++i) {
        const auto& command = device_bus.commands[i];
        EXPECT_EQ(command.command, 0x2Au + i);
        EXPECT_EQ(command.command_bytes, 1u);
        EXPECT_EQ(command.address, 0x1234u);
        EXPECT_EQ(command.address_bytes, 2u);
        EXPECT_EQ(command.dummy_cycles, 3u);
        EXPECT_EQ(command.command_dc_level, 0);
        EXPECT_EQ(command.address_dc_level, 1);
        EXPECT_EQ(command.data_dc_level, 1);
    }
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::Begin), 1);
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::End), 1);
}

TEST(RemoteServerStreamTransfer, SPILineWidthOverrideReachesTheDeviceOnBothPaths)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    // Multi-lane phases are structurally valid only on the HalfDuplex path.
    const auto proxy_cfg = spi::MasterAccessConfig{}.setDataPath(spi::DataPath::HalfDuplex);
    spi::MasterAccessor accessor{proxy, proxy_cfg};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    const spi::PhaseWidths widths{spi::LaneWidth::Single, spi::LaneWidth::Dual, spi::LaneWidth::Quad};
    // The first write fits the atomic BusTransfer; the second takes BusStreamTransfer.
    for (const auto count : {remote::kMaxAtomicSPITx, remote::kMaxAtomicSPITx + 1}) {
        SCOPED_TRACE(count);
        std::vector<uint8_t> tx(count, 0x5A);
        spi::TransferDesc desc{};
        desc.command       = 0x32;
        desc.command_bytes = 1;
        desc.setLineWidths(widths);
        auto result = accessor.transfer(desc, {tx.data(), tx.size()}, {});
        ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    }
    // An inheriting descriptor stays inheriting on the server.
    {
        std::vector<uint8_t> tx(4, 0xA5);
        auto result = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
        ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    }
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    ASSERT_EQ(device_bus.commands.size(), 3u);
    EXPECT_EQ(device_bus.stream_calls, 1u);
    for (size_t i = 0; i < 2; ++i) {
        SCOPED_TRACE(i);
        EXPECT_TRUE(device_bus.commands[i].override_line_widths);
        EXPECT_EQ(device_bus.commands[i].line_widths, widths);
    }
    EXPECT_FALSE(device_bus.commands[2].override_line_widths);
    EXPECT_EQ(device.getConfig().data_path, spi::DataPath::HalfDuplex);
}

TEST(RemoteServerStreamTransfer, RawI2CStreamTransferIsRejectedWithoutBusActivity)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    handler.server = &server;

    static constexpr uint8_t kStreamId = 1;
    uint8_t meta[]                     = {0};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 0, 1, {meta, sizeof(meta)});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = handleScript(handler, 11, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_FALSE(server.hasPendingStreams());
    ASSERT_EQ(capture.frames.size(), 1u);
    remote::ResponseDecoder response;
    auto decoded = response.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(response.reportedStatus(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(device_bus.transfer_calls, 0u);
}

TEST(RemoteTransferWire, ZeroLengthI2CProbeReachesRemoteBus)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    auto reg = server.registerI2C(0, device_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};

    auto ack = host_bus.probe(0x42, ::lhal::v2::bus::WaitFor::ms(50), 100000);
    ASSERT_TRUE(lhal_test_support::resultCompleted(ack))
        << "err=" << error::toString(lhal_test_support::resultError(ack));
    EXPECT_EQ(device_bus.probe_calls, 1u);
    EXPECT_EQ(device_bus.last_addr, 0x42u);

    auto nack = host_bus.probe(0x21, ::lhal::v2::bus::WaitFor::ms(50), 100000);
    ASSERT_FALSE(lhal_test_support::resultCompleted(nack));
    EXPECT_EQ(lhal_test_support::resultError(nack), error::error_t::I2C_NO_ACK)
        << "err=" << error::toString(lhal_test_support::resultError(nack));
    EXPECT_EQ(device_bus.last_addr, 0x21u);
}

TEST(RemoteTransferWire, IndependentI2cProbeIgnoresUnrepresentableStallLimit)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PatternI2CBus device_bus{0x42, frame::kMaxDataPayload};
    i2c::MasterAccessor device{device_bus, i2c::MasterAccessConfig{}};
    const auto registered = server.registerI2C(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote proxy{session, 0, i2c::IBusConfig{}};
    const auto cfg = i2c::MasterAccessConfig{}
                         .setAddress(0x42)
                         .setLockWait(bus::WaitFor::ms(50))
                         .setStallLimit(bus::WaitFor::ms(UINT64_MAX));
    i2c::MasterAccessor host{proxy, cfg};
    auto probe = host.probe();
    ASSERT_TRUE(probe.has_value()) << error::toString(probe.error());
    EXPECT_EQ(device_bus.probe_calls, 1u);

    const auto begun = host.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const auto empty = host.transfer(i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    const auto ended = host.endAccess();
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    EXPECT_EQ(device_bus.probe_calls, 1u);
}

// Reading a full output queue before returning would leave the wire idle for
// as long as the bus takes to deliver it.
TEST(RemoteServerStreamTransfer, ReceivedDataIsHandedOverInSmallBatches)
{
    RecordingI2SBus device{64};
    device.read_available = SIZE_MAX;
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    i2s::RxAccessor accessor{device, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(server.registerI2S(0, accessor).has_value());

    constexpr size_t kChunks = 14;
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    ASSERT_TRUE(
        encoder.streamTransfer(types::bus_kind_t::I2S, 0, 1, 0, kChunks * frame::kMaxDataPayload, {}).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    ASSERT_TRUE(handleScript(handler, 21, {script_buf, script.written()}, pair.enc_b, pair.dec_b).has_value());

    for (const size_t chunks_so_far : {size_t{6}, size_t{12}, kChunks}) {
        EXPECT_TRUE(server.hasPendingStreams());
        ASSERT_TRUE(server.poll(pair.enc_b, 1).has_value());
        EXPECT_EQ(device.read_calls, chunks_so_far);
    }
    EXPECT_FALSE(server.hasPendingStreams());
}

// Streams sharing the link take turns in smaller batches than a lone one.
TEST(RemoteServerStreamTransfer, ConcurrentReceivesTakeTurnsEveryFourFrames)
{
    RecordingI2SBus device_a{64};
    RecordingI2SBus device_b{64};
    device_a.read_available = SIZE_MAX;
    device_b.read_available = SIZE_MAX;
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    i2s::RxAccessor accessor_a{device_a, cfg};
    i2s::RxAccessor accessor_b{device_b, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(server.registerI2S(0, accessor_a).has_value());
    ASSERT_TRUE(server.registerI2S(1, accessor_b).has_value());

    constexpr size_t kChunks = 8;
    for (uint8_t id = 0; id < 2; ++id) {
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder encoder{script};
        ASSERT_TRUE(encoder
                        .streamTransfer(types::bus_kind_t::I2S, id, static_cast<uint8_t>(id + 1), 0,
                                        kChunks * frame::kMaxDataPayload, {})
                        .has_value());
        ASSERT_TRUE(encoder.end().has_value());
        ASSERT_TRUE(
            handleScript(handler, static_cast<uint8_t>(21 + id), {script_buf, script.written()}, pair.enc_b, pair.dec_b)
                .has_value());
    }

    for (const size_t chunks_so_far : {size_t{4}, kChunks}) {
        ASSERT_TRUE(server.poll(pair.enc_b, 1).has_value());
        EXPECT_EQ(device_a.read_calls, chunks_so_far);
        EXPECT_EQ(device_b.read_calls, chunks_so_far);
    }
    EXPECT_FALSE(server.hasPendingStreams());
}

TEST(RemoteServerStreamTransfer, HelloAbortsPendingStream)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.streamTransfer(types::bus_kind_t::I2S, 0, 1, 8, 0, {});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto first = handleScript(handler, 3, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    EXPECT_TRUE(server.hasPendingStreams());

    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 4, {}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::HelloResp);
    capture.frames.clear();

    auto second = handleScript(handler, 5, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(RemoteServerStreamTransfer, PendingStreamStallTimesOut)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    server.setPendingStreamTimeout(10);

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.streamTransfer(types::bus_kind_t::I2S, 0, 2, 8, 0, {});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = handleScript(handler, 6, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_TRUE(server.hasPendingStreams());

    auto first_poll = server.poll(pair.enc_b, 100);
    ASSERT_TRUE(first_poll.has_value()) << "err=" << error::toString(first_poll.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    auto edge_poll = server.poll(pair.enc_b, 110);
    ASSERT_TRUE(edge_poll.has_value()) << "err=" << error::toString(edge_poll.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) {
        auto queued = pair.enc_b.writeDelimiter();
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    }
    auto timed_out = server.poll(pair.enc_b, 111);
    ASSERT_TRUE(timed_out.has_value()) << error::toString(timed_out.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    auto replied = server.poll(pair.enc_b, 112);
    ASSERT_TRUE(replied.has_value()) << error::toString(replied.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 6);

    remote::ResponseDecoder runner;
    auto run = runner.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_TRUE(runner.statusReported());
    EXPECT_EQ(runner.reportedStatus(), error::error_t::TIMEOUT_ERROR);
    capture.frames.clear();

    auto second = handleScript(handler, 7, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(RemoteServerStreamTransfer, RawSPIStreamTransferIsRejectedWithoutBusActivity)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    SplitRxSPIBus bus{2};
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor acc{bus, cfg};
    auto reg = server.registerSPI(0, acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    uint8_t spi_meta[bytecode::detail::kSPIMetaSize] = {};
    auto e = enc.streamTransfer(types::bus_kind_t::SPI, 0, 2, 3, 5, {spi_meta, sizeof(spi_meta)});
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = handleScript(handler, 10, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_FALSE(server.hasPendingStreams());
    ASSERT_EQ(capture.frames.size(), 1u);
    remote::ResponseDecoder response;
    auto decoded = response.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(response.reportedStatus(), error::error_t::UNSUPPORTED);
    EXPECT_TRUE(bus.tx_bytes.empty());
    EXPECT_EQ(bus.rx_cursor, 0u);
}

class SPIStreamRequests {
public:
    static constexpr uint8_t stream_id = 1;

    SPIStreamRequests()
    {
        handler.server = &server;
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &responses);
    }

    ~SPIStreamRequests()
    {
        (void)handler.resetConnection();
    }

    template <class Build>
    result_t<void> request(Build build, std::optional<uint32_t> wait_us = {})
    {
        uint8_t buffer[remote::kMaxScriptSize];
        data::MemorySink sink{buffer, sizeof(buffer)};
        bytecode::BytecodeEncoder encoder{sink};
        auto encoded = build(encoder);
        if (encoded.has_value()) encoded = encoder.end();
        if (!encoded.has_value()) return encoded;
        return handleScript(handler, ++_seq, {buffer, sink.written()}, pair.enc_b, pair.dec_b, wait_us);
    }

    result_t<void> start(size_t count, uint8_t bus_id = 0, std::optional<uint32_t> wait_us = {})
    {
        return request(
            [&](auto& encoder) -> result_t<void> {
                const uint8_t meta[bytecode::detail::kSPIMetaSize] = {0,    0,    1, 1, 0x2c, 0, 0, 0,
                                                                      0x12, 0x34, 0, 0, 1,    2, 3, 0};
                return encoder.streamTransfer(types::bus_kind_t::SPI, bus_id, stream_id, static_cast<uint32_t>(count),
                                              0, {meta, sizeof(meta)});
            },
            wait_us);
    }

    result_t<void> begin()
    {
        return request(
            [](auto& encoder) -> result_t<void> { return encoder.busAccessBegin(types::bus_kind_t::SPI, 0); });
    }

    result_t<void> end()
    {
        return request([](auto& encoder) { return encoder.busAccessEnd(types::bus_kind_t::SPI, 0); });
    }

    void receive(data::ConstDataSpan bytes, uint8_t id = stream_id)
    {
        auto queued = pair.enc_a.writeFrame(frame::Kind::Data, id, bytes);
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    }

    void poll(uint32_t now)
    {
        auto pumped = server.poll(pair.enc_b, now);
        ASSERT_TRUE(pumped.has_value()) << error::toString(pumped.error());
    }

    void expectResponse(error::error_t expected, std::optional<bus::EndState> ending = std::nullopt,
                        error::error_t ending_error             = error::error_t::OK,
                        std::optional<bus::TransferStage> stage = std::nullopt)
    {
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_EQ(responses.frames.size(), 1u);
        const auto& frame = responses.frames.front();
        EXPECT_EQ(frame.kind, frame::Kind::Response);
        EXPECT_EQ(frame.seq, _seq);
        remote::ResponseDecoder response;
        auto status = remote::detail::decodeResponseStatus({frame.payload.data(), frame.payload.size()}, &response);
        EXPECT_EQ(lhal_test_support::resultError(status), expected);
        if (ending.has_value()) {
            ASSERT_TRUE(response.outcomeReported());
            EXPECT_EQ(response.reportedOutcome().operation(), expected);
            EXPECT_EQ(response.reportedOutcome().ending(), *ending);
            EXPECT_EQ(response.reportedOutcome().endingError(), ending_error);
            if (stage.has_value()) {
                EXPECT_EQ(response.reportedOutcome().stage(), *stage);
            }
        }
        responses.frames.clear();
    }

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    MuxFrameCapture responses;

private:
    uint8_t _seq = 0;
};

TEST(RemoteServerStreamTransfer, WorkerPollKeepsPendingStreamAliveAfterBusyBusRelease)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    ASSERT_TRUE(rig.handler.startWorkers(1, 8).has_value());

    uint8_t lifecycle_script[remote::kMaxScriptSize];
    data::MemorySink lifecycle_sink{lifecycle_script, sizeof(lifecycle_script)};
    bytecode::BytecodeEncoder lifecycle{lifecycle_sink};
    auto encoded = lifecycle.busRelease(types::bus_kind_t::SPI, 0);
    if (encoded.has_value()) encoded = lifecycle.end();
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    EXPECT_TRUE(remote::Server::scriptRequiresWireSync({lifecycle_script, lifecycle_sink.written()}));
    uint8_t create_script[remote::kMaxScriptSize];
    data::MemorySink create_sink{create_script, sizeof(create_script)};
    bytecode::BytecodeEncoder create{create_sink};
    encoded = create.busCreate(types::bus_kind_t::SPI, 1, bytecode::kDiscardStoreId, {});
    if (encoded.has_value()) encoded = create.end();
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    EXPECT_TRUE(remote::Server::scriptRequiresWireSync({create_script, create_sink.written()}));

    auto started = rig.start(4);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_TRUE(rig.server.hasPendingStreams());
    auto release = rig.request([](auto& encoder) { return encoder.busRelease(types::bus_kind_t::SPI, 0); });
    ASSERT_TRUE(release.has_value()) << error::toString(release.error());
    rig.expectResponse(error::error_t::BUSY);
    EXPECT_TRUE(rig.server.hasPendingStreams());

    const uint8_t payload[]{1, 2, 3, 4};
    rig.receive({payload, sizeof(payload)});
    for (size_t i = 0; i < 4 && rig.server.hasPendingStreams(); ++i) {
        auto polled = remote::RemoteServerHandler::poll(&rig.handler, rig.pair.enc_b);
        ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    }
    pumpEncoderToDecoder(rig.pair.enc_b, rig.pair.wire_ba, rig.pair.dec_a);
    ASSERT_EQ(rig.responses.frames.size(), 1u);
    EXPECT_EQ(rig.responses.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(rig.responses.frames[0].seq, 1u);
    remote::ResponseDecoder response;
    auto status = remote::detail::decodeResponseStatus(
        {rig.responses.frames[0].payload.data(), rig.responses.frames[0].payload.size()}, &response);
    EXPECT_EQ(lhal_test_support::resultError(status), error::error_t::OK);
    EXPECT_FALSE(rig.server.hasPendingStreams());
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(payload), std::end(payload)));
    rig.handler.stopWorkers();
}

TEST(RemoteServerStreamTransfer, TimedOutUnstartedStreamKeepsItsOwnNotRunOutcome)
{
    class StuckEndingI2SBus final : public RecordingI2SBus {
    public:
        StuckEndingI2SBus() : RecordingI2SBus{64}
        {
        }
        result_t<void> endOperationBackend(bus::OperationContext<i2s::AccessConfig>& context) override
        {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::INVALID_ARGUMENT;
            return {};
        }
    } stuck_bus;

    RecordingI2SBus waiting_bus{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = bus::WaitFor::ms(100);
    i2s::TxAccessor waiting{waiting_bus, cfg};
    i2s::TxAccessor stuck{stuck_bus, cfg};
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    server.setPendingStreamTimeout(5);
    ASSERT_TRUE(server.registerI2S(0, waiting).has_value());
    ASSERT_TRUE(server.registerI2S(1, stuck).has_value());

    auto start = [&](uint8_t seq, uint8_t bus_id, uint8_t stream_id) {
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink sink{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder encoder{sink};
        auto result = encoder.streamTransfer(types::bus_kind_t::I2S, bus_id, stream_id, 4, 0, {});
        if (result.has_value()) result = encoder.end();
        EXPECT_TRUE(result.has_value()) << error::toString(result.error());
        return handleScript(handler, seq, {script_buf, sink.written()}, pair.enc_b, pair.dec_b);
    };

    ASSERT_TRUE(start(10, 0, 1).has_value());
    ASSERT_TRUE(start(11, 1, 2).has_value());
    const uint8_t payload[]{4, 3, 2, 1};
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, 2, {payload, sizeof(payload)}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    ASSERT_TRUE(server.poll(pair.enc_b, 100).has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_TRUE(server.poll(pair.enc_b, 106).has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 2u);

    remote::ResponseDecoder stuck_response;
    remote::ResponseDecoder timeout_response;
    for (const auto& response_frame : capture.frames) {
        remote::ResponseDecoder* response = response_frame.seq == 10 ? &timeout_response : &stuck_response;
        auto decoded = response->decode({response_frame.payload.data(), response_frame.payload.size()});
        ASSERT_TRUE(decoded.has_value()) << error::toString(decoded.error());
        ASSERT_TRUE(response->outcomeReported());
    }
    EXPECT_EQ(stuck_response.reportedOutcome().ending(), bus::EndState::Stuck);
    EXPECT_EQ(stuck_response.reportedOutcome().stage(), bus::TransferStage::Data);
    EXPECT_EQ(stuck_response.reportedOutcome().endingError(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(timeout_response.reportedStatus(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(timeout_response.reportedOutcome().operation(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(timeout_response.reportedOutcome().ending(), bus::EndState::NotRun);
    EXPECT_EQ(timeout_response.reportedOutcome().stage(), bus::TransferStage::Unknown);
    EXPECT_EQ(timeout_response.reportedOutcome().endingError(), error::error_t::OK);
}

TEST(RemoteServerStreamTransfer, DirectRunnerBusReleaseKeepsPendingStreamAndReturnsBusy)
{
    struct ReleaseProbe {
        static result_t<void> handle(void* ctx, bool create, types::bus_kind_t, uint8_t, data::ConstDataSpan)
        {
            auto& self = *static_cast<ReleaseProbe*>(ctx);
            if (!create) ++self.release_count;
            return {};
        }

        size_t release_count = 0;
    } probe;

    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    auto started = rig.start(4);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder encoder{script};
    auto encoded = encoder.busRelease(types::bus_kind_t::SPI, 0);
    if (encoded.has_value()) encoded = encoder.end();
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());

    rig.server.setBusCreateHandler(nullptr, nullptr);
    auto released = rig.server.runner().run({script_buf, script.written()});
    EXPECT_EQ(lhal_test_support::resultError(released), error::error_t::BUSY);
    rig.server.setBusCreateHandler(&ReleaseProbe::handle, &probe);
    released = rig.server.runner().run({script_buf, script.written()});
    EXPECT_EQ(lhal_test_support::resultError(released), error::error_t::BUSY);
    EXPECT_EQ(probe.release_count, 0u);
    EXPECT_TRUE(rig.server.hasPendingStreams());
}

TEST(RemoteServerStreamTransfer, SPIGapAllowsAnotherStreamAndRejectsCompetingSPIRequest)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

    auto started = rig.start(8);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_TRUE(rig.server.hasPendingStreams());
    rig.poll(0);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_EQ(device.transfer_calls, 1u);
    ASSERT_EQ(device.commands.size(), 1u);
    EXPECT_EQ(device.commands[0].command, 0x2cu);

    uint8_t aux_buffer[3]{};
    data::MemorySink aux{aux_buffer, sizeof(aux_buffer)};
    ASSERT_TRUE(rig.pair.dec_b.setSink(2, aux));
    const uint8_t other[]{7, 3, 2};
    rig.receive({other, sizeof(other)}, 2);
    rig.poll(100);
    EXPECT_EQ(aux.written(), sizeof(other));
    EXPECT_TRUE(std::equal(std::begin(other), std::end(other), aux_buffer));
    EXPECT_TRUE(accessor.inAccess());

    auto competing = rig.request([](auto& encoder) { return encoder.transfer(0, spi::TransferDesc{}, {}, 0); }, 0u);
    ASSERT_TRUE(competing.has_value()) << error::toString(competing.error());
    rig.expectResponse(error::error_t::BUSY);
    EXPECT_EQ(device.transfer_calls, 1u);

    const uint8_t payload[]{1, 4, 9, 16, 25, 36, 49, 64};
    rig.receive({payload, 3});
    rig.poll(101);
    rig.poll(102);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 4, 9}));
    EXPECT_TRUE(accessor.inAccess());
    rig.receive({payload + 3, 5});
    rig.poll(103);
    rig.poll(104);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(payload), std::end(payload)));
    EXPECT_EQ(device.transfer_calls, 1u);
    EXPECT_EQ(device.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                              PacedSPIBus::Event::Drain, PacedSPIBus::Event::Drain,
                                                              PacedSPIBus::Event::End}));
    rig.pair.dec_b.clearSink(2);
}

TEST(RemoteServerStreamTransfer, SPIIdleTimeoutDrainsAndTheSameBusIsReusable)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    rig.poll(10);
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));

    auto again = rig.start(3);
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(12);
    rig.poll(13);
    rig.expectResponse(error::error_t::OK);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3, 1, 2, 3}));
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPIZeroCopyCountsQueuedBytesAsProgress)
{
    // DMA commits lent bytes only when the descriptor returns. Queuing them
    // is progress already, so the idle limit runs from the queuing, as it
    // does when a copy stages the bytes.
    PacedSPIBus device;
    device.zero_copy = true;
    device.hold_dma  = true;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(10);
    auto started = rig.start(6);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.poll(0);

    const uint8_t payload[]{1, 2, 3, 4, 5, 6};
    rig.receive({payload, 3});
    rig.poll(9);
    EXPECT_EQ(device.dmaBytes(), 3u);
    // 11 ms after the start but 2 ms after the queuing: not idle.
    rig.poll(11);
    EXPECT_TRUE(accessor.inAccess());

    device.hold_dma = false;
    rig.poll(12);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    rig.receive({payload + 3, 3});
    rig.poll(13);
    rig.poll(14);
    rig.expectResponse(error::error_t::OK);
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(payload), std::end(payload)));
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPIZeroCopyCompletionRestartsTheIdleLimit)
{
    // Completion moves bytes from on loan to consumed without changing the
    // handed-over total. It is still progress: the idle limit runs from it.
    PacedSPIBus device;
    device.zero_copy       = true;
    device.zero_copy_depth = 2;
    device.complete_limit  = 0;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(10);
    auto started = rig.start(6);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());

    // Two transfers queue at 0 ms; the first run is on loan, so the second
    // payload starts its own run and its own lease.
    const uint8_t payload[]{1, 2, 3, 4, 5, 6};
    rig.receive({payload, 3});
    rig.poll(0);
    rig.receive({payload + 3, 3});
    rig.poll(0);
    ASSERT_EQ(device.dmaBytes(), 6u);

    device.complete_limit = 1;
    rig.poll(9);
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    // 11 ms after the queuing but 2 ms after the completion: not idle.
    rig.poll(11);
    EXPECT_TRUE(accessor.inAccess());

    device.complete_limit = SIZE_MAX;
    rig.poll(12);
    rig.poll(13);
    rig.expectResponse(error::error_t::OK);
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(payload), std::end(payload)));
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPITimeoutClearsNestedProtocolTransaction)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    for (int i = 0; i < 2; ++i) {
        const auto begun = rig.begin();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        rig.expectResponse(error::error_t::OK);
    }
    ASSERT_TRUE(accessor.inAccess());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.poll(4);
    rig.poll(10);
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());

    const auto again = rig.begin();
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.expectResponse(error::error_t::OK);
    EXPECT_TRUE(accessor.inAccess());
    const auto ended = rig.end();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(std::count(device.events.begin(), device.events.end(), PacedSPIBus::Event::Begin), 2);
}

TEST(RemoteServerStreamTransfer, SPIProxyRequiresNewAccessAfterPeerRelease)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    server.setPendingStreamTimeout(100);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const std::array<uint8_t, 300> prefix{};
    data::MemorySource source{prefix.data(), prefix.size()};
    const auto failed = host.transfer(spi::TransferDesc{}, &source, 1000, nullptr, 0);
    EXPECT_EQ(lhal_test_support::resultError(failed), error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.tx_bytes.size(), prefix.size());

    const uint8_t small[10]{};
    const auto calls    = device_bus.transfer_calls;
    const auto rejected = host.transfer(spi::TransferDesc{}, {small, sizeof(small)}, {});
    EXPECT_EQ(lhal_test_support::resultError(rejected), error::error_t::INVALID_STATE);
    EXPECT_EQ(device_bus.transfer_calls, calls);
    auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));

    device_bus.events.clear();
    const auto again = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_TRUE(device.inAccess());
    for (int i = 0; i < 2; ++i) {
        const auto sent = host.transfer(spi::TransferDesc{}, {small, sizeof(small)}, {});
        ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
        EXPECT_TRUE(device.inAccess());
    }
    ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::Begin), 1);
    EXPECT_EQ(std::count(device_bus.events.begin(), device_bus.events.end(), PacedSPIBus::Event::End), 1);
}

TEST(RemoteServerStreamTransfer, SPIProxyFencesDataWhenTerminalResponseIsLost)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server::Config config;
    config.max_bus_timeout_ms = 250;
    remote::Server server{{scratch, sizeof(scratch)}, config};
    server.setPendingStreamTimeout(60);
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    auto session_config                 = session.getConfig();
    session_config.stream_quarantine_ms = 250;
    session.setConfig(session_config);

    struct Peer {
        remote::RemoteServerAdapter& adapter;
        remote::RemoteServerHandler& handler;
        data::Source& response_wire;
        data::MuxFrameDecoder discard{mem::defaultAllocator()};
        bool drop                = false;
        size_t requests          = 0;
        size_t dropped_responses = 0;
    } peer{adapter, handler, pair.wire_ba.source()};
    peer.discard.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            if (view.kind == frame::Kind::Response) ++static_cast<Peer*>(ctx)->dropped_responses;
        },
        &peer);
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) {
            auto& p = *static_cast<Peer*>(ctx);
            if (kind == frame::Kind::Request) ++p.requests;
            return remote::RemoteServerHandler::handler(&p.handler, kind, seq, payload, enc, dec);
        },
        &peer);
    session.setPeerPoll(
        [](void* ctx) {
            auto& p = *static_cast<Peer*>(ctx);
            (void)p.adapter.service();
            if (p.drop) (void)p.discard.pump(p.response_wire);
        },
        &peer);

    const auto hello = session.hello();
    ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    const uint8_t prefix[]{1, 2, 3};
    data::MemorySource source{prefix, sizeof(prefix)};
    peer.drop            = true;
    const auto timed_out = host.transfer(spi::TransferDesc{}, &source, 1000, nullptr, 0);
    peer.drop            = false;
    EXPECT_EQ(lhal_test_support::resultError(timed_out), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(peer.dropped_responses, 1u);
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));

    const auto requests = peer.requests;
    const auto rejected = host.transfer(spi::TransferDesc{}, {prefix, 1}, {});
    EXPECT_EQ(lhal_test_support::resultError(rejected), error::error_t::INVALID_STATE);
    EXPECT_EQ(peer.requests, requests);
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    const auto released = host.endAccess();
    EXPECT_EQ(lhal_test_support::resultError(released), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(peer.requests, requests + 1);
    EXPECT_FALSE(host.inAccess());
    const auto again = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    const auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
}

TEST(RemoteServerStreamTransfer, SPIProxyKeepsAccessAfterLocalAndUnsupportedStreamFailures)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    PacedSPIBus device_bus;
    device_bus.supported = false;
    spi::MasterAccessor device{device_bus, spi::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler;
    attachRealServer(session, adapter, handler, server);
    const auto registered = server.registerSPI(0, device);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    spi::Bus_remote proxy{session, 0};
    spi::MasterAccessor host{proxy, spi::MasterAccessConfig{}};
    const auto begun = host.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());

    std::array<uint8_t, remote::kMaxAtomicSPITx + 1> bytes{};
    std::array<uint8_t, data::MuxFrameEncoder::kMaxStreams> slots{};
    for (auto& id : slots) {
        id = session.attachStream(nullptr, nullptr);
        ASSERT_NE(id, 0xff);
    }
    const auto no_slot = host.transfer(spi::TransferDesc{}, {bytes.data(), bytes.size()}, {});
    EXPECT_EQ(lhal_test_support::resultError(no_slot), error::error_t::OUT_OF_RESOURCE);
    for (auto id : slots) session.detachStream(id);
    const auto unsupported = host.transfer(spi::TransferDesc{}, {bytes.data(), bytes.size()}, {});
    EXPECT_EQ(lhal_test_support::resultError(unsupported), error::error_t::UNSUPPORTED);
    EXPECT_TRUE(device.inAccess());
    const auto sent = host.transfer(spi::TransferDesc{}, {bytes.data(), 1}, {});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    EXPECT_EQ(sent->tx, 1u);
    EXPECT_TRUE(device.inAccess());
    const auto ended = host.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_FALSE(device.inAccess());
    EXPECT_EQ(device_bus.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                                  PacedSPIBus::Event::End}));
}

TEST(RemoteServerStreamTransfer, SPIRejectsAnAccessorRegisteredUnderAnotherBusId)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_EQ(lhal_test_support::resultError(rig.server.registerSPI(1, accessor)), error::error_t::INVALID_STATE);
    EXPECT_FALSE(remote::detail::RunnerAccess::hasBinding(rig.server.runner(), types::bus_kind_t::SPI, 1));
    EXPECT_EQ(device.transfer_calls, 1u);
}

TEST(RemoteServerStreamTransfer, SPITimeoutLetsAnotherStreamProgressWhileDmaDrains)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    device.hold_dma = true;
    auto* cancelled = static_cast<data::BlockSource*>(rig.pair.dec_b.source(SPIStreamRequests::stream_id));
    ASSERT_NE(cancelled, nullptr);
    rig.receive({prefix, sizeof(prefix)});
    ASSERT_EQ(cancelled->totalBuffered(), sizeof(prefix));
    rig.poll(10);
    rig.poll(11);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_FALSE(device.waited_before_dma_returned);
    EXPECT_EQ(rig.pair.enc_b.output().blockCount(), 0u);
    EXPECT_EQ(cancelled->totalBuffered(), 0u);
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), cancelled);
    // A full window of in-flight Data must leave credit for a live stream.
    for (size_t i = 0; i < data::BlockSource::kMaxBlocks; ++i) rig.receive({prefix, 1});
    auto* other = rig.pair.dec_b.createBlockStream(2);
    ASSERT_NE(other, nullptr);
    EXPECT_EQ(rig.pair.dec_b.blockStreamFreeSlots(), data::BlockSource::kMaxBlocks);
    EXPECT_EQ(cancelled->totalBuffered(), 0u);
    rig.receive({prefix, sizeof(prefix)}, 2);
    rig.poll(12);
    auto received = other->peek(sizeof(prefix));
    ASSERT_TRUE(received.has_value()) << error::toString(received.error());
    EXPECT_EQ(received->size, sizeof(prefix));
    rig.pair.dec_b.destroyStream(2);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_TRUE(device.tx_bytes.empty());
    // Late SPI data must not stage any new DMA during cancellation.
    rig.receive({prefix, sizeof(prefix)});
    device.hold_dma = false;
    rig.poll(13);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
}

TEST(RemoteServerStreamTransfer, SPIPersistentDmaReapErrorRespondsAndLetsAnotherBusStream)
{
    PacedSPIBus device, other_device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    spi::MasterAccessor other{other_device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    registered = rig.server.registerSPI(1, other);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    rig.server.setPendingStreamTimeout(5);
    auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const uint8_t prefix[]{1, 2, 3};
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(4);
    device.hold_dma = true;
    rig.poll(10);
    device.reap_error = error::error_t::IO_ERROR;
    rig.poll(11);
    rig.expectResponse(error::error_t::TIMEOUT_ERROR, bus::EndState::Stuck, error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));
    EXPECT_EQ(device.events.back(), PacedSPIBus::Event::Start);
    EXPECT_FALSE(device.waited_before_dma_returned);
    const auto end = rig.end();
    ASSERT_TRUE(end.has_value()) << error::toString(end.error());
    rig.expectResponse(error::error_t::IO_ERROR);
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));

    started = rig.start(sizeof(prefix), 1);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.receive({prefix, sizeof(prefix)});
    rig.poll(12);
    rig.poll(13);
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_EQ(other_device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(device.dmaBytes(), sizeof(prefix));
}

TEST(RemoteServerStreamTransfer, SPIStreamWithZeroAdmissionAttemptsFreeBusImmediately)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    ASSERT_TRUE(rig.server.registerSPI(0, accessor).has_value());
    ASSERT_TRUE(rig.start(1, 0, 0).has_value());
    ASSERT_TRUE(accessor.inAccess());
    const uint8_t data[]{0xab};
    rig.receive({data, sizeof(data)});
    rig.poll(10);
    rig.poll(11);
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>{0xab});
}

TEST(RemoteServerStreamTransfer, SPIChecksDeferredSupportUnderAccessLockBeforePhysicalBegin)
{
    PacedSPIBus device;
    device.lose_deferred_on_lock = true;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::UNSUPPORTED, bus::EndState::NotRun, error::error_t::OK,
                       bus::TransferStage::Begin);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_TRUE(device.events.empty());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
}

TEST(RemoteServerStreamTransfer, SPIBeginFailureReportsStuckAndAllowsEndRecovery)
{
    for (bool explicit_begin : {false, true}) {
        SCOPED_TRACE(explicit_begin);
        PacedSPIBus device;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        const auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.begin_error = error::error_t::IO_ERROR;
        device.end_stuck   = true;
        const auto started = explicit_begin ? rig.begin() : rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        rig.expectResponse(error::error_t::IO_ERROR, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT,
                           bus::TransferStage::Begin);
        EXPECT_FALSE(accessor.inAccess());
        EXPECT_EQ(device.transfer_calls, 0u);

        const auto retry = explicit_begin ? rig.begin() : rig.start(12);
        ASSERT_TRUE(retry.has_value()) << error::toString(retry.error());
        rig.expectResponse(error::error_t::INVALID_ARGUMENT, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT,
                           bus::TransferStage::Begin);
        EXPECT_EQ(device.recoveries, 1u);
        device.end_stuck = false;
        const auto ended = rig.end();
        ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
        rig.expectResponse(error::error_t::OK, bus::EndState::Released);
        EXPECT_EQ(device.recoveries, 2u);
    }
}

TEST(RemoteServerStreamTransfer, SPIStartErrorKeepsReleasedAndStuckOutcomes)
{
    for (bool stuck : {false, true}) {
        SCOPED_TRACE(stuck);
        PacedSPIBus device;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        const auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.start_error = error::error_t::IO_ERROR;
        device.end_stuck   = stuck;
        const auto started = rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        rig.expectResponse(error::error_t::IO_ERROR, stuck ? bus::EndState::Stuck : bus::EndState::Released,
                           stuck ? error::error_t::INVALID_ARGUMENT : error::error_t::OK);
        EXPECT_FALSE(accessor.inAccess());
        EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
        if (stuck) {
            device.end_stuck = false;
            const auto ended = rig.end();
            ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
            rig.expectResponse(error::error_t::OK, bus::EndState::Released);
            EXPECT_EQ(device.recoveries, 1u);
        }
    }
}

TEST(RemoteServerStreamTransfer, SPIUnconfiguredAccessorCannotStartStream)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor;
    const auto bound = accessor.bind(device);
    ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
    SPIStreamRequests rig;
    const auto registered = rig.server.runner().registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    EXPECT_TRUE(device.events.empty());
    EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
}

TEST(RemoteServerStreamTransfer, SPIStuckTransactionAllowsEndToRetryRecovery)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    SPIStreamRequests rig;
    const auto registered = rig.server.registerSPI(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    const auto begun = rig.begin();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    rig.expectResponse(error::error_t::OK);

    device.start_error = error::error_t::IO_ERROR;
    device.end_stuck   = true;
    const auto started = rig.start(12);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    rig.expectResponse(error::error_t::IO_ERROR, bus::EndState::Stuck, error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(accessor.inAccess());
    const auto rejected = rig.begin();
    ASSERT_TRUE(rejected.has_value()) << error::toString(rejected.error());
    rig.expectResponse(error::error_t::INVALID_STATE);

    device.end_stuck = false;
    const auto ended = rig.end();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_EQ(device.recoveries, 1u);
    const auto again = rig.begin();
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    rig.expectResponse(error::error_t::OK);
    EXPECT_TRUE(accessor.inAccess());
    const auto closed = rig.end();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    rig.expectResponse(error::error_t::OK, bus::EndState::Released);
    EXPECT_FALSE(accessor.inAccess());
}

TEST(RemoteServerStreamTransfer, SPIServerDestructionClosesPendingAccess)
{
    PacedSPIBus device;
    spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
    {
        SPIStreamRequests rig;
        device.observed_decoder   = &rig.pair.dec_b;
        device.observed_stream_id = SPIStreamRequests::stream_id;
        const auto registered     = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        const auto started = rig.start(12);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        const uint8_t prefix[]{1, 2, 3};
        rig.receive({prefix, sizeof(prefix)});
        rig.poll(4);
        EXPECT_TRUE(accessor.inAccess());
    }
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(device.tx_bytes, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(device.events.back(), PacedSPIBus::Event::End);
}

TEST(RemoteServerStreamTransfer, SPIResetDrainsBeforeDestroyingStreamAndReleasingBus)
{
    enum class Cancel { Hello, Disconnect, BusRelease };
    for (auto cancel : {Cancel::Hello, Cancel::Disconnect, Cancel::BusRelease}) {
        SCOPED_TRACE(static_cast<int>(cancel));
        PacedSPIBus device;
        remote::ServerPhysicalBusPool physical_pool;
        remote::ServerBusPool pool;
        SPIStreamRequests rig;
        pool.server      = &rig.server;
        pool.phys        = &physical_pool;
        rig.handler.pool = &pool;
        rig.server.setBusCreateHandler(&remote::ServerBusPool::handler, &pool);
        auto& slot      = pool.spi[0];
        slot.acc        = new (slot.acc_buf) spi::MasterAccessor{device, spi::MasterAccessConfig{}};
        slot.used       = true;
        auto registered = rig.server.registerSPI(0, *slot.acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        device.observed_binding   = &slot;
        device.observed_decoder   = &rig.pair.dec_b;
        device.observed_stream_id = SPIStreamRequests::stream_id;

        auto started = rig.start(8);
        ASSERT_TRUE(started.has_value()) << error::toString(started.error());
        const uint8_t prefix[]{0x11, 0x22, 0x33};
        rig.receive({prefix, sizeof(prefix)});
        rig.poll(1);
        EXPECT_TRUE(device.tx_bytes.empty());
        const uint8_t buffered[]{0x44, 0x55};
        rig.receive({buffered, sizeof(buffered)});

        result_t<void> stopped;
        if (cancel == Cancel::Hello) {
            stopped = remote::RemoteServerHandler::handler(&rig.handler, frame::Kind::HelloReq, 11, {}, rig.pair.enc_b,
                                                           rig.pair.dec_b);
        } else if (cancel == Cancel::Disconnect) {
            stopped = rig.handler.resetConnection();
        } else {
            auto release = rig.request([](auto& encoder) { return encoder.busRelease(types::bus_kind_t::SPI, 0); });
            ASSERT_TRUE(release.has_value()) << error::toString(release.error());
            rig.expectResponse(error::error_t::BUSY);
            EXPECT_TRUE(slot.used);
            EXPECT_TRUE(rig.server.hasPendingStreams());
            EXPECT_TRUE(remote::detail::RunnerAccess::hasBinding(rig.server.runner(), types::bus_kind_t::SPI, 0));
            stopped = rig.handler.resetConnection();
        }
        ASSERT_TRUE(stopped.has_value()) << error::toString(stopped.error());
        EXPECT_EQ(device.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                                  PacedSPIBus::Event::Drain, PacedSPIBus::Event::End}));
        EXPECT_EQ(device.tx_bytes, std::vector<uint8_t>(std::begin(prefix), std::end(prefix)));
        EXPECT_EQ(rig.pair.dec_b.source(SPIStreamRequests::stream_id), nullptr);
        EXPECT_FALSE(slot.used);
        EXPECT_FALSE(remote::detail::RunnerAccess::hasBinding(rig.server.runner(), types::bus_kind_t::SPI, 0));
    }
}

TEST(RemoteServerStreamTransfer, SPIPrescanRejectsUnsupportedStreamsBeforeEarlierInstructionsRun)
{
    struct Case {
        types::bus_kind_t kind;
        bool supported;
        uint32_t tx_len;
        uint32_t rx_len;
    };
    const Case cases[] = {{types::bus_kind_t::SPI, false, 3, 0},
                          {types::bus_kind_t::SPI, true, 3, 5},
                          {types::bus_kind_t::SPI, true, 0, 5},
                          {types::bus_kind_t::I2C, true, 3, 0}};
    for (const auto& c : cases) {
        SCOPED_TRACE(c.rx_len);
        PacedSPIBus device;
        device.supported = c.supported;
        spi::MasterAccessor accessor{device, spi::MasterAccessConfig{}};
        SPIStreamRequests rig;
        auto registered = rig.server.registerSPI(0, accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        auto requested = rig.request([&](auto& encoder) -> result_t<void> {
            auto encoded = encoder.transfer(0, spi::TransferDesc{}, {}, 0);

            if (!encoded.has_value()) return encoded;
            const uint8_t meta[bytecode::detail::kSPIMetaSize]{};
            return encoder.streamTransfer(c.kind, 0, SPIStreamRequests::stream_id, c.tx_len, c.rx_len,
                                          {meta, sizeof(meta)});
        });
        ASSERT_TRUE(requested.has_value()) << error::toString(requested.error());
        rig.expectResponse(error::error_t::UNSUPPORTED);
        EXPECT_TRUE(device.events.empty());
        EXPECT_FALSE(accessor.inAccess());
    }
}

TEST(RemoteServerStreamTransfer, StreamTransferMustBeTerminal)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = lhal::v2::bus::WaitFor::ms(100);
    RecordingI2SBus bus{37};
    i2s::TxAccessor tx{bus, cfg};
    auto reg = server.registerI2S(0, tx);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e                        = enc.streamTransfer(types::bus_kind_t::I2S, 0, 3, 8, 0, {});
    const size_t configure_offset = script.written();
    if (e.has_value()) {
        e = enc.i2sConfig(0, cfg);
    }
    if (e.has_value()) {
        e = enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto handled = handleScript(handler, 8, {script_buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << "err=" << error::toString(handled.error());
    EXPECT_FALSE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 8);
    EXPECT_EQ(bus.write_calls, 0u);

    remote::ResponseDecoder runner;
    auto run = runner.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(run.has_value()) << "err=" << error::toString(run.error());
    ASSERT_TRUE(runner.statusReported());
    EXPECT_EQ(runner.reportedStatus(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(runner.reportedOffset(), configure_offset);
    capture.frames.clear();

    // rx-only stream transfers defer the response the same way, so the
    // terminal rule applies to them too: a later instruction's stored
    // slots would be dropped from the deferred Response.
    data::MemorySink rx_script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder rx_enc{rx_script};
    e                           = rx_enc.streamTransfer(types::bus_kind_t::I2S, 0, 5, 0, 8, {});
    const size_t rx_only_offset = rx_script.written();
    if (e.has_value()) {
        e = rx_enc.i2sConfig(0, cfg);
    }
    if (e.has_value()) {
        e = rx_enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto rx_handled = handleScript(handler, 10, {script_buf, rx_script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(rx_handled.has_value()) << "err=" << error::toString(rx_handled.error());
    EXPECT_FALSE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Response);
    EXPECT_EQ(capture.frames[0].seq, 10);
    remote::ResponseDecoder rx_runner;
    auto rx_run = rx_runner.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()});
    ASSERT_TRUE(rx_run.has_value()) << "err=" << error::toString(rx_run.error());
    ASSERT_TRUE(rx_runner.statusReported());
    EXPECT_EQ(rx_runner.reportedStatus(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(rx_runner.reportedOffset(), rx_only_offset);
    capture.frames.clear();

    data::MemorySink second_script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder second_enc{second_script};
    e = second_enc.streamTransfer(types::bus_kind_t::I2S, 0, 4, 8, 0, {});
    if (e.has_value()) {
        e = second_enc.end();
    }
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());

    auto second = handleScript(handler, 9, {script_buf, second_script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_TRUE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    EXPECT_TRUE(capture.frames.empty());

    server.abortPendingStream();
}

TEST(MuxRemoteSession, AttachStreamTxOnly)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t raw[] = {0x11, 0x22, 0x33};
    data::MemorySource src{raw, sizeof(raw)};

    uint8_t id = session.attachStream(&src, nullptr);
    EXPECT_NE(id, 0xFF);

    session.detachStream(id);
}

TEST(MuxRemoteSession, AttachStreamRxOnly)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    uint8_t rx_buf[64] = {};
    data::MemorySink sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session.attachStream(nullptr, &sink);
    EXPECT_NE(id, 0xFF);

    session.detachStream(id);
}

TEST(MuxRemoteSession, AttachStreamBidirectional)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t tx_data[] = {0xAA, 0xBB};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session.attachStream(&tx_src, &rx_sink);
    EXPECT_NE(id, 0xFF);

    EXPECT_EQ(session.encoder().stream(id), &tx_src);

    session.detachStream(id);
    EXPECT_EQ(session.encoder().stream(id), nullptr);
}

TEST(MuxRemoteSession, AttachStreamDataRoundtrip)
{
    SessionPair pair;
    remote::RemoteSession session_a{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    const uint8_t tx_data[] = {0xDE, 0xAD, 0xBE, 0xEF};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};

    uint8_t id = session_a.attachStream(&tx_src, &rx_sink);

    auto* server_rx = pair.dec_b.createStream(id, 512);
    ASSERT_NE(server_rx, nullptr);

    pumpValue(pair.enc_a);
    pair.pump();

    auto peeked = server_rx->peek(256);
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked.value().size, sizeof(tx_data));
    EXPECT_EQ(::memcmp(peeked.value().data, tx_data, sizeof(tx_data)), 0);

    const uint8_t reply[] = {0xCA, 0xFE};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id, {reply, sizeof(reply)});
    pair.pump();

    EXPECT_EQ(rx_buf[0], 0xCA);
    EXPECT_EQ(rx_buf[1], 0xFE);

    session_a.detachStream(id);
}

// ---- RemoteSession stream_id quarantine (host-timeout resync) -------------
//
// A peer that captures a Request's seq/b3 but withholds its Response,
// standing in for a device that is still mid-transfer when the host gives up
// waiting (spec/design/remote.md §timeout / resync). sendPendingResponse()
// releases it later on demand so tests can control exactly when the
// "delayed terminal frame" arrives.
struct DelayedResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool captured              = false;
    uint8_t seq                = 0;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<DelayedResponsePeer*>(ctx);
        if (view.kind == frame::Kind::Request) {
            p->captured = true;
            p->seq      = view.b3;
        }
    }

    void sendPendingResponse()
    {
        const uint8_t payload[] = {0x00};
        (void)enc->writeFrame(frame::Kind::Response, seq, {payload, sizeof(payload)});
    }
};

// Answers the current Request normally, but first (once) replays a stale
// Response for an earlier, already-quarantined seq — reproducing the
// "mismatched frame observed while awaitResponse() is waiting on a *later*
// request" release path.
struct StaleThenCurrentResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool has_stale             = false;
    uint8_t stale_seq          = 0;

    void queueStale(uint8_t seq)
    {
        has_stale = true;
        stale_seq = seq;
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<StaleThenCurrentResponsePeer*>(ctx);
        if (view.kind != frame::Kind::Request) {
            return;
        }
        if (p->has_stale) {
            const uint8_t stale_payload[] = {0x01};
            (void)p->enc->writeFrame(frame::Kind::Response, p->stale_seq, {stale_payload, sizeof(stale_payload)});
            p->has_stale = false;
        }
        const uint8_t resp[] = {0x02};
        (void)p->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
    }
};

// Answers every normal Request immediately (same seq echoed back), but
// never answers a NORESP request (bit7 of B3 set) — matching the real
// protocol contract for requestNoResponse() (spec/design/remote.md
// "NORESP request").
struct NorespAwareEchoPeer {
    data::MuxFrameEncoder* enc = nullptr;

    static void onFrame(void* ctx, const frame::View& view)
    {
        auto* p = static_cast<NorespAwareEchoPeer*>(ctx);
        if (view.kind != frame::Kind::Request || (view.b3 & 0x80) != 0) {
            return;
        }
        const uint8_t resp[] = {0x00};
        (void)p->enc->writeFrame(frame::Kind::Response, view.b3, {resp, sizeof(resp)});
    }
};

// A Source whose peek()/advance() always fail. Used to force a pumpWire()
// error strictly after a Request has already been enqueued/flushed to a
// separate, real TX sink — reproducing the "post-enqueue, non-timeout
// pump error" case without needing a peer at all.
class AlwaysFailingSource : public data::Source {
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

class AlwaysFailingSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    result_t<void> commit(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    bool closed() const override
    {
        return false;
    }
};

static void setPairPeerPoll(SessionPair& pair, remote::RemoteSession& session)
{
    session.setPeerPoll(
        [](void* ctx) {
            auto* p = static_cast<SessionPair*>(ctx);
            p->pump();
        },
        &pair);
}

TEST(MuxRemoteSession, TxDrainHardErrorIsReturnedBeforeResponseTimeout)
{
    SessionPair pair;
    AlwaysFailingSink failing_tx;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), failing_tx};
    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 1000;
    session.setConfig(cfg);

    const uint8_t script[] = {0x00};
    auto result            = session.request({script, sizeof(script)});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::IO_ERROR);
    EXPECT_TRUE(session.lastRequestEnqueued());
}

TEST(MuxRemoteSession, TimedOutStreamIsNotImmediatelyReused)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);

    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    EXPECT_EQ(timed_out.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(peer.captured);
    session.quarantineStream(id0, seq0);

    // The quarantined id must not come back out of allocateStreamId() while
    // its release condition is still unmet.
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, DelayedResponseObservedViaPollReleasesQuarantineForReuse)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Fill the rest of the pool so id0 is the only slot that a subsequent
    // allocateStreamId() could hand out once released.
    std::array<uint8_t, remote::RemoteSession::kMaxStreams> filled{};
    size_t filled_count = 0;
    for (;;) {
        const uint8_t id = session.attachStream(nullptr, nullptr);
        if (id == 0xFF) {
            break;
        }
        filled[filled_count++] = id;
    }
    EXPECT_EQ(session.attachStream(nullptr, nullptr), 0xFF);

    // The delayed terminal Response arrives and is observed purely through
    // poll() — no awaitResponse() is pending at this point.
    peer.sendPendingResponse();
    auto polled = session.poll();
    ASSERT_TRUE(polled.has_value());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);

    for (size_t i = 0; i < filled_count; ++i) {
        session.detachStream(filled[i]);
    }
}

TEST(MuxRemoteSession, MismatchedFrameDuringAwaitResponseReleasesQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer stall_peer;
    stall_peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &stall_peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // The next request's peer replays the stale Response for the timed-out
    // seq before answering the new one, so awaitResponse() must observe the
    // mismatch (b3 != its own awaiting seq) and still release id0.
    StaleThenCurrentResponsePeer peer2;
    peer2.enc = &pair.enc_b;
    peer2.queueStale(stall_peer.seq);
    pair.dec_b.setFrameHandler(&StaleThenCurrentResponsePeer::onFrame, &peer2);

    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    const uint8_t script2[] = {0x01};
    auto ok                 = session.request({script2, sizeof(script2)});
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, ShortQuarantineTimerExpiresWithoutAnyResponse)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                 = session.getConfig();
    cfg.response_timeout_ms  = 5;
    cfg.stream_quarantine_ms = 5;  // shortened insurance timer
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // No Response ever arrives for this seq — only the insurance timer can
    // release the entry.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, AllStreamsQuarantinedExhaustsAttachPool)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t script[] = {0x00};
    for (uint8_t i = 0; i < remote::RemoteSession::kMaxStreams; ++i) {
        const uint8_t id = session.attachStream(nullptr, nullptr);
        ASSERT_EQ(id, i);
        uint8_t seq    = 0xFF;
        auto timed_out = session.request({script, sizeof(script)}, &seq);
        ASSERT_FALSE(timed_out.has_value());
        session.quarantineStream(id, seq);
    }

    EXPECT_EQ(session.attachStream(nullptr, nullptr), 0xFF);
}

TEST(MuxRemoteSession, QuarantinedStreamDataFrameDoesNotLeakIntoNewSink)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    uint8_t rx_buf[64] = {};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    const uint8_t id1 = session.attachStream(nullptr, &rx_sink);
    ASSERT_EQ(id1, 1u);

    // Stray Data for the still-quarantined id must not surface anywhere —
    // it targets a stream whose Sink was cleared by quarantineStream(), so
    // the decoder has to drop it (mux.inl deliverData() null-Sink path).
    const uint8_t stray[] = {0xEE, 0xEE};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});

    // Legitimate Data for the new transfer's id, in the same pump batch.
    const uint8_t good[] = {0x01, 0x02};
    (void)pair.enc_b.writeFrame(frame::Kind::Data, id1, {good, sizeof(good)});

    pair.pump();

    EXPECT_EQ(rx_buf[0], 0x01);
    EXPECT_EQ(rx_buf[1], 0x02);
    EXPECT_EQ(rx_buf[2], 0x00);  // untouched — the stray Data never reached this sink
    session.detachStream(id1);
}

TEST(MuxRemoteSession, HelloClearsAllQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Switch the peer to answer HelloReq so hello() can succeed.
    pair.dec_b.setFrameHandler(
        [](void* ctx, const frame::View& view) {
            auto* enc = static_cast<data::MuxFrameEncoder*>(ctx);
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
                (void)enc->writeFrame(frame::Kind::HelloResp, view.b3, {caps, sizeof(caps)});
            }
        },
        &pair.enc_b);

    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    auto hr = session.hello();
    ASSERT_TRUE(hr.has_value()) << "err=" << error::toString(hr.error());

    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, ResetDoesNotClearQuarantine)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // reset() is fire-and-forget: the host never waits for the device's
    // reset Response, so a successful send proves nothing about whether
    // the device has stopped the old transfer (spec/design/remote.md
    // §timeout / resync, item 3). Only a terminal-frame match, the
    // insurance timer, or hello() may release the entry.
    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);
    auto reset_result = session.reset();
    ASSERT_TRUE(reset_result.has_value()) << "err=" << error::toString(reset_result.error());

    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, StaleDataRefreshesQuarantineInactivityTimer)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    // Margins are deliberately wide (50ms refresh vs 250ms window): a loaded
    // CI host can stall this thread for tens of ms, which must not read as
    // "the producer went quiet".
    cfg.stream_quarantine_ms = 250;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    // Keep delivering stray Data for the quarantined id across more wall
    // time than one insurance-timer window (8 * 50ms > 250ms). Each arrival
    // must reset the "last activity seen" clock via the stale-Data observer
    // — mirroring the server's own inactivity semantics
    // (Config::stream_quarantine_ms) instead of expiring on a fixed
    // deadline.
    const uint8_t stray[] = {0xEE};
    for (int i = 0; i < 8; ++i) {
        (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});
        pair.pump();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint8_t still_quarantined = session.attachStream(nullptr, nullptr);
    ASSERT_NE(still_quarantined, 0xFF);
    EXPECT_NE(still_quarantined, id0);
    session.detachStream(still_quarantined);

    // Once the stray Data stops, the insurance timer runs its course from
    // its last refresh.
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

TEST(MuxRemoteSession, StaleDataRefreshesQuarantineForRxBearingStream)
{
    // Same as above but the quarantined stream HAD an rx Sink (the common
    // shape for the contamination hazard): after quarantineStream() the
    // decoder stream stays `active` with its direct Sink cleared, which is
    // a different deliverData() branch than the never-had-a-Sink case — it
    // must feed the inactivity timer all the same.
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    // Same wide margins as the tx-only variant above (load tolerance).
    cfg.stream_quarantine_ms = 250;
    session.setConfig(cfg);

    uint8_t rx_buf[32];
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    const uint8_t id0 = session.attachStream(nullptr, &rx_sink);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    session.quarantineStream(id0, seq0);

    const uint8_t stray[] = {0xEE};
    for (int i = 0; i < 8; ++i) {
        (void)pair.enc_b.writeFrame(frame::Kind::Data, id0, {stray, sizeof(stray)});
        pair.pump();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint8_t still_quarantined = session.attachStream(nullptr, nullptr);
    ASSERT_NE(still_quarantined, 0xFF);
    EXPECT_NE(still_quarantined, id0);
    session.detachStream(still_quarantined);

    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    const uint8_t reused = session.attachStream(nullptr, nullptr);
    EXPECT_EQ(reused, id0);
    session.detachStream(reused);
}

// Calls remoteTransferWire() directly (the actual production integration
// branch every Bus_remote::transfer()/write()/read() runs through) instead
// of manually invoking quarantineStream() the way the RemoteSession-level
// quarantine tests do. Reverting remote_transfer.inl's quarantine-vs-detach
// decision to an unconditional detach would leave those tests green, but
// must fail this one.
TEST(RemoteTransferWire, TimedOutRequestAutoQuarantinesStreamIdThroughProductionPath)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    // Captures the Request but never answers it — the peer's device-side
    // processing is still "in flight" from the host's point of view.
    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    uint8_t tx[]  = {0x01, 0x02, 0x03};
    uint8_t rx[4] = {};
    data::MemorySource src{tx, sizeof(tx)};
    data::MemorySink dst{rx, sizeof(rx)};

    auto r = remote::remoteTransferWire(&session, types::bus_kind_t::UART, 0, {}, {}, &src, sizeof(tx), &dst,
                                        sizeof(rx), cfg.response_timeout_ms);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(peer.captured);

    // remoteTransferWire() attached stream_id 0 (fresh session) and must
    // have quarantined it on this timeout, not freed it for immediate
    // reuse.
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, 0u);
    session.detachStream(next);
}

TEST(MuxRemoteSession, SeqWrapDuringQuarantineDoesNotMisreleaseIt)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    setPairPeerPoll(pair, session);

    DelayedResponsePeer peer;
    peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&DelayedResponsePeer::onFrame, &peer);

    auto cfg                = session.getConfig();
    cfg.response_timeout_ms = 5;
    session.setConfig(cfg);

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);
    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto timed_out         = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(timed_out.has_value());
    ASSERT_EQ(seq0, 0u);  // first seq issued by a fresh session
    session.quarantineStream(id0, seq0);

    // Switch to a peer that answers normal requests immediately (echoing
    // their seq) but stays silent for NORESP ones, matching the protocol.
    NorespAwareEchoPeer echo_peer;
    echo_peer.enc = &pair.enc_b;
    pair.dec_b.setFrameHandler(&NorespAwareEchoPeer::onFrame, &echo_peer);
    cfg.response_timeout_ms = 2000;
    session.setConfig(cfg);

    // Cycle the seq counter across the full 7 bit space (128 values) via
    // NORESP requests. Without nextSeq() skipping the quarantined seq
    // the 128th call here would land back on seq 0 — id0's own
    // quarantined seq — and a later unrelated Response for that reused seq
    // would incorrectly release id0's quarantine.
    const uint8_t norresp_script[] = {0x01};
    for (int i = 0; i < 127; ++i) {
        auto r = session.requestNoResponse({norresp_script, sizeof(norresp_script)});
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error()) << " i=" << i;
    }

    // This normal request must NOT have been assigned seq 0 (skipped
    // because it is still quarantined), and its Response must not release
    // id0's entry.
    const uint8_t script2[] = {0x02};
    uint8_t seq1            = 0xFF;
    auto ok                 = session.request({script2, sizeof(script2)}, &seq1);
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());
    EXPECT_NE(seq1, 0u);

    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

TEST(MuxRemoteSession, NonTimeoutPumpErrorAfterEnqueueAlsoQuarantines)
{
    SessionPair pair;
    AlwaysFailingSource failing_rx;
    // wire_tx is a real, working sink (pair.wire_ab.sink()) so writeFrame()
    // + flushTx() genuinely enqueue and drain the Request before the
    // always-failing RX source is ever touched — reproducing "the Request
    // left the host, but the failure that follows has nothing to do with a
    // response timeout", the simplest peer-free form of this case.
    remote::RemoteSession session{pair.enc_a, pair.dec_a, failing_rx, pair.wire_ab.sink()};

    const uint8_t id0 = session.attachStream(nullptr, nullptr);
    ASSERT_EQ(id0, 0u);

    const uint8_t script[] = {0x00};
    uint8_t seq0           = 0xFF;
    auto req               = session.request({script, sizeof(script)}, &seq0);
    ASSERT_FALSE(req.has_value());
    EXPECT_NE(req.error(), error::error_t::TIMEOUT_ERROR);
    ASSERT_TRUE(session.lastRequestEnqueued());

    session.quarantineStream(id0, seq0);
    const uint8_t next = session.attachStream(nullptr, nullptr);
    ASSERT_NE(next, 0xFF);
    EXPECT_NE(next, id0);
    session.detachStream(next);
}

}  // namespace
