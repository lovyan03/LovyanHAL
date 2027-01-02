// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"

#include <algorithm>

using namespace test_mux_remote;

namespace {

TEST(MuxRemote, Stage1LivenessHelloTlvAndFallback)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    // Single-threaded fallback (worker_count == 0): no liveness TLV advertised.
    ASSERT_TRUE(session.hello().has_value());
    EXPECT_FALSE(session.peerSupportsLiveness());
    EXPECT_EQ(session.peerMaxWorkers(), 1u);
    EXPECT_EQ(session.peerMaxInflight(), 1u);

    // Worker-enabled server (K=1): advertises liveness TLV cleanly.
    ASSERT_TRUE(handler.startWorkers(1, 1).has_value());
    ASSERT_TRUE(session.hello().has_value());
    EXPECT_TRUE(session.peerSupportsLiveness());
    EXPECT_EQ(session.peerMaxWorkers(), 1u);
    EXPECT_EQ(session.peerMaxInflight(), 1u);
    handler.stopWorkers();
}

TEST(MuxRemote, Stage1WorkerAnswersPingDuringBlockingBusIo)
{
    struct SlowI2cBus : public i2c::IBus {
        std::atomic<uint32_t> delay_ms{120};
        std::atomic<size_t> calls{0};
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink*,
                                       size_t) override
        {
            ++calls;
            std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
            _totals                = bus::TransferTotals{tx_len, 0};
            context.runtime.ending = bus::EndState::Released;
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return _totals;
        }
        bus::TransferTotals _totals{};
    };

    SessionPair pair;
    SlowI2cBus slow_bus;
    i2c::MasterAccessor dev_acc;
    ASSERT_TRUE(dev_acc.bind(slow_bus).has_value());
    i2c::MasterAccessConfig dcfg{};
    dcfg.address = 0x48;
    dcfg.freq    = 100000;
    ASSERT_TRUE(dev_acc.setConfig(dcfg).has_value());

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev_acc).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 1).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 60;  // Shorter than the 120 ms I2C transfer!
    session.setConfig(scfg);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        },
        &adapter);

    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());

    // Build a normal I2C transfer script; worker blocks for 120 ms while wire
    // keeps answering Ping with Pong(active_seqs), so 60 ms session timeout succeeds.
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    const uint8_t tx[2] = {0x11, 0x22};

    ASSERT_TRUE(enc.transfer(0, i2c::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(enc.end().has_value());

    auto res = session.request({script_buf, script.written()});
    EXPECT_TRUE(res.has_value()) << error::toString(res.error());
    EXPECT_EQ(slow_bus.calls.load(), 1u);
    handler.stopWorkers();
}

TEST(MuxRemote, ExclusiveWaitLetsAdmittedWorkerPublishRecoveryAndRetire)
{
    struct GatedI2cBus : public i2c::IBus {
        std::atomic<bool> started{false};
        std::atomic<bool> release{false};
        bus::TransferTotals totals{};

        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink*,
                                       size_t) override
        {
            started.store(true, std::memory_order_release);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!release.load(std::memory_order_acquire)) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                std::this_thread::yield();
            }
            totals                 = bus::TransferTotals{tx_len, 0};
            context.runtime.ending = bus::EndState::Released;
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return totals;
        }
    } device;

    i2c::MasterAccessConfig config{};
    config.address = 0x48;
    config.freq    = 100000;
    i2c::MasterAccessor accessor{device, config};
    SessionPair pair;
    RecordingI2SBus stream_bus{64};
    i2s::AccessConfig stream_config{};
    stream_config.sample_rate_hz  = 16000;
    stream_config.bits_per_sample = 16;
    stream_config.channels        = 1;
    i2s::TxAccessor stream_accessor{stream_bus, stream_config};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, accessor).has_value());

    // Keep a separate stream pending so the production poll path needs
    // exclusive access while the I2C worker is finishing its request.
    remote::RemoteServerHandler handler{};
    handler.server  = &server;
    auto registered = server.registerI2S(0, stream_accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    uint8_t stream_bytes[remote::kMaxScriptSize];
    data::MemorySink stream_script{stream_bytes, sizeof(stream_bytes)};
    bytecode::BytecodeEncoder stream_encoder{stream_script};
    result_t<void> encoded = {};
    if (encoded.has_value()) encoded = stream_encoder.streamTransfer(types::bus_kind_t::I2S, 0, 1, 6, 0, {});
    if (encoded.has_value()) encoded = stream_encoder.end();
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    auto pending = handleScript(handler, 1, {stream_bytes, stream_script.written()}, pair.enc_b, pair.dec_b, 1000000);
    ASSERT_TRUE(pending.has_value()) << error::toString(pending.error());
    ASSERT_TRUE(server.hasPendingStreams());
    auto started = handler.startWorkers(1, 2);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());

    uint8_t script_bytes[remote::kMaxScriptSize];
    data::MemorySink script{script_bytes, sizeof(script_bytes)};
    bytecode::BytecodeEncoder encoder{script};
    const uint8_t tx = 0x42;

    ASSERT_TRUE(encoder.transfer(0, i2c::TransferDesc{}, {&tx, 1}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(encoder.end().has_value());

    std::atomic<bool> worker_done{false};
    std::atomic<bool> exclusive_called{false};
    std::atomic<bool> exclusive_done{false};
    std::thread worker{[&] {
        uint8_t response_bytes[remote::kMaxScriptSize];
        data::MemorySink response{response_bytes, sizeof(response_bytes)};
        auto result = server.processScriptConcurrent({script_bytes, script.written()}, response);
        worker_done.store(result.has_value() && *result == error::error_t::OK, std::memory_order_release);
    }};
    for (int i = 0; i < 2000 && !device.started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(device.started.load(std::memory_order_acquire));

    std::thread exclusive{[&] {
        exclusive_called.store(true, std::memory_order_release);
        auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
        exclusive_done.store(polled.has_value(), std::memory_order_release);
    }};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!exclusive_called.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    EXPECT_TRUE(exclusive_called.load(std::memory_order_acquire));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    device.release.store(true, std::memory_order_release);
    worker.join();
    exclusive.join();
    handler.stopWorkers();

    EXPECT_TRUE(worker_done.load(std::memory_order_acquire));
    EXPECT_TRUE(exclusive_done.load(std::memory_order_acquire));
}

TEST(MuxRemote, WireReleaseWaitsForQueuedFireAndForgetWork)
{
    struct OrderedI2cBus : public i2c::IBus {
        std::atomic<bool> first_started{false};
        std::atomic<bool> release_first{false};
        std::atomic<size_t> calls{0};
        std::atomic<size_t> completed{0};
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink*,
                                       size_t) override
        {
            const size_t call = calls.fetch_add(1, std::memory_order_acq_rel);
            if (call == 0) {
                first_started.store(true, std::memory_order_release);
                while (!release_first.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
            }
            _totals                = bus::TransferTotals{tx_len, 0};
            context.runtime.ending = bus::EndState::Released;
            completed.fetch_add(1, std::memory_order_release);
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return _totals;
        }
        bus::TransferTotals _totals{};
    };

    SessionPair pair;
    OrderedI2cBus ordered_bus;
    i2c::MasterAccessor dev_acc;
    ASSERT_TRUE(dev_acc.bind(ordered_bus).has_value());
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    ASSERT_TRUE(dev_acc.setConfig(cfg).has_value());

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev_acc).has_value());
    struct ReleaseProbe {
        OrderedI2cBus* bus = nullptr;
        std::atomic<size_t> completed_when_released{0};
        std::atomic<bool> called{false};
    } release_probe{&ordered_bus};
    server.setBusCreateHandler(
        [](void* ctx, bool create, types::bus_kind_t, uint8_t, data::ConstDataSpan) -> result_t<void> {
            auto* probe = static_cast<ReleaseProbe*>(ctx);
            if (!create) {
                probe->completed_when_released.store(probe->bus->completed.load(std::memory_order_acquire),
                                                     std::memory_order_release);
                probe->called.store(true, std::memory_order_release);
            }
            return {};
        },
        &release_probe);
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());

    struct ReleaseOnExit {
        std::atomic<bool>& flag;
        ~ReleaseOnExit()
        {
            flag.store(true, std::memory_order_release);
        }
    } release_on_exit{ordered_bus.release_first};

    uint8_t transfer_buf[remote::kMaxScriptSize];
    data::MemorySink transfer_script{transfer_buf, sizeof(transfer_buf)};
    bytecode::BytecodeEncoder transfer_enc{transfer_script};
    const uint8_t tx[] = {0x51};

    ASSERT_TRUE(
        transfer_enc.transfer(0, i2c::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(transfer_enc.end().has_value());

    ASSERT_TRUE(
        handleScript(handler, 0x81, {transfer_buf, transfer_script.written()}, pair.enc_b, pair.dec_b).has_value());
    for (int i = 0; i < 1000 && !ordered_bus.first_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(ordered_bus.first_started.load(std::memory_order_acquire));
    ASSERT_TRUE(
        handleScript(handler, 0x82, {transfer_buf, transfer_script.written()}, pair.enc_b, pair.dec_b).has_value());

    uint8_t release_buf[remote::kMaxScriptSize];
    data::MemorySink release_script{release_buf, sizeof(release_buf)};
    bytecode::BytecodeEncoder release_enc{release_script};
    ASSERT_TRUE(release_enc.busRelease(types::bus_kind_t::I2C, 0).has_value());
    ASSERT_TRUE(release_enc.end().has_value());

    std::atomic<bool> wire_done{false};
    std::atomic<bool> wire_ok{false};
    std::thread wire_thread{[&] {
        auto result = handleScript(handler, 3, {release_buf, release_script.written()}, pair.enc_b, pair.dec_b);
        wire_ok.store(result.has_value(), std::memory_order_release);
        wire_done.store(true, std::memory_order_release);
    }};
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EXPECT_FALSE(wire_done.load(std::memory_order_acquire));
    ordered_bus.release_first.store(true, std::memory_order_release);
    wire_thread.join();

    EXPECT_TRUE(wire_ok.load(std::memory_order_acquire));
    EXPECT_EQ(ordered_bus.completed.load(std::memory_order_acquire), 2u);
    EXPECT_TRUE(release_probe.called.load(std::memory_order_acquire));
    EXPECT_EQ(release_probe.completed_when_released.load(std::memory_order_acquire), 2u);
    handler.stopWorkers();
}

TEST(RemoteServerWorkerPool, DoneCapacityAllowsWireDrainAndRetryFront)
{
    remote::RemoteServerWorkerPool pool;
    auto execute = [](void*, uint8_t, const remote::RemoteServerWorkerPool::WorkItem& work,
                      remote::RemoteServerWorkerPool::DoneItem& done) {
        done.wants_response = work.wants_response;
        done.status         = error::error_t::OK;
    };
    ASSERT_TRUE(pool.start(1, execute, nullptr).has_value());

    remote::RemoteServerWorkerPool::WorkItem item{};
    item.epoch          = pool.epoch();
    item.wants_response = true;
    for (size_t i = 0; i < remote::RemoteServerWorkerPool::kQueueCap; ++i) {
        item.seq = static_cast<uint8_t>(i + 1);
        ASSERT_TRUE(pool.enqueue(item).has_value());
    }
    for (int i = 0; i < 1000 && pool.outstandingWorkCount() != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(pool.outstandingWorkCount(), 0u);

    item.seq      = 17;
    auto at_limit = pool.enqueue(item);
    ASSERT_FALSE(at_limit.has_value());
    EXPECT_EQ(at_limit.error(), error::error_t::BUSY);

    const auto* wire_head = pool.peekDone();
    ASSERT_NE(wire_head, nullptr);
    EXPECT_EQ(wire_head->seq, 1u);
    pool.consumeDone();
    ASSERT_TRUE(pool.enqueue(item).has_value());
    for (int i = 0; i < 1000 && pool.outstandingWorkCount() != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(pool.outstandingWorkCount(), 0u);

    remote::RemoteServerWorkerPool::DoneItem retry{};
    ASSERT_TRUE(pool.popDone(retry));
    pool.pushDoneFront(retry);
    remote::RemoteServerWorkerPool::DoneItem restored{};
    ASSERT_TRUE(pool.popDone(restored));
    EXPECT_EQ(restored.seq, retry.seq);
    item.seq = 18;
    ASSERT_TRUE(pool.enqueue(item).has_value());
    for (int i = 0; i < 1000 && pool.outstandingWorkCount() != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(pool.outstandingWorkCount(), 0u);
    pool.stop();
}

TEST(RemoteServerWorkerPool, EnqueueRejectsOversizePayloadAndClampsOrderKey)
{
    remote::RemoteServerWorkerPool pool;
    std::atomic<uint32_t> executed_order_key{UINT32_MAX};
    auto execute = [](void* raw, uint8_t, const remote::RemoteServerWorkerPool::WorkItem& work,
                      remote::RemoteServerWorkerPool::DoneItem& done) {
        static_cast<std::atomic<uint32_t>*>(raw)->store(work.order_key, std::memory_order_release);
        done.wants_response = work.wants_response;
        done.status         = error::error_t::OK;
    };
    ASSERT_TRUE(pool.start(1, execute, &executed_order_key).has_value());

    remote::RemoteServerWorkerPool::WorkItem item{};
    item.epoch          = pool.epoch();
    item.wants_response = true;

    item.payload_len = sizeof(item.payload) + 1;
    auto oversize    = pool.enqueue(item);
    ASSERT_FALSE(oversize.has_value());
    EXPECT_EQ(oversize.error(), error::error_t::INVALID_ARGUMENT);

    // An order_key above 32 is clamped to unordered (0), never shifted.
    item.payload_len = 0;
    item.order_key   = 100;
    item.seq         = 42;
    ASSERT_TRUE(pool.enqueue(item).has_value());
    for (int i = 0; i < 1000 && pool.outstandingWorkCount() != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(pool.outstandingWorkCount(), 0u);
    EXPECT_EQ(executed_order_key.load(std::memory_order_acquire), 0u);
    pool.stop();
}

TEST(MuxRemote, FullDoneQueueRejectsWorkWithoutBlockingWireRelease)
{
    struct CountingI2cBus : public i2c::IBus {
        std::atomic<size_t> completed{0};
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink*,
                                       size_t) override
        {
            _totals                = bus::TransferTotals{tx_len, 0};
            context.runtime.ending = bus::EndState::Released;
            completed.fetch_add(1, std::memory_order_release);
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return _totals;
        }
        bus::TransferTotals _totals{};
    };

    SessionPair pair;
    CountingI2cBus counting_bus;
    i2c::MasterAccessor dev_acc;
    ASSERT_TRUE(dev_acc.bind(counting_bus).has_value());
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    ASSERT_TRUE(dev_acc.setConfig(cfg).has_value());

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev_acc).has_value());
    std::atomic<bool> release_called{false};
    server.setBusCreateHandler(
        [](void* ctx, bool create, types::bus_kind_t, uint8_t, data::ConstDataSpan) -> result_t<void> {
            if (!create) {
                static_cast<std::atomic<bool>*>(ctx)->store(true, std::memory_order_release);
            }
            return {};
        },
        &release_called);
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, remote::RemoteServerWorkerPool::kQueueCap).has_value());

    uint8_t transfer_buf[remote::kMaxScriptSize];
    data::MemorySink transfer_script{transfer_buf, sizeof(transfer_buf)};
    bytecode::BytecodeEncoder transfer_enc{transfer_script};
    const uint8_t tx[] = {0x52};

    ASSERT_TRUE(
        transfer_enc.transfer(0, i2c::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(transfer_enc.end().has_value());

    for (size_t i = 0; i < remote::RemoteServerWorkerPool::kQueueCap; ++i) {
        ASSERT_TRUE(handleScript(handler, static_cast<uint8_t>(i + 1), {transfer_buf, transfer_script.written()},
                                 pair.enc_b, pair.dec_b)
                        .has_value());
    }
    for (int i = 0;
         i < 1000 && counting_bus.completed.load(std::memory_order_acquire) < remote::RemoteServerWorkerPool::kQueueCap;
         ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(counting_bus.completed.load(std::memory_order_acquire), remote::RemoteServerWorkerPool::kQueueCap);

    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    ASSERT_TRUE(
        handleScript(handler, 17, {transfer_buf, transfer_script.written()}, pair.enc_b, pair.dec_b).has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_EQ(capture.frames[0].kind, frame::Kind::Control);
    EXPECT_EQ(capture.frames[0].seq, 17u);
    ASSERT_EQ(capture.frames[0].payload.size(), 1u);
    EXPECT_EQ(static_cast<int8_t>(capture.frames[0].payload[0]), static_cast<int8_t>(error::error_t::BUSY));

    uint8_t release_buf[remote::kMaxScriptSize];
    data::MemorySink release_script{release_buf, sizeof(release_buf)};
    bytecode::BytecodeEncoder release_enc{release_script};
    ASSERT_TRUE(release_enc.busRelease(types::bus_kind_t::I2C, 0).has_value());
    ASSERT_TRUE(release_enc.end().has_value());
    ASSERT_TRUE(handleScript(handler, 18, {release_buf, release_script.written()}, pair.enc_b, pair.dec_b).has_value());
    EXPECT_TRUE(release_called.load(std::memory_order_acquire));
    handler.stopWorkers();
}

TEST(MuxRemote, Stage1PongSeqListDetectsDroppedRequest)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server             = &server;
    handler.advertise_liveness = true;

    // Custom peer that answers Hello and Ping normally, but silently drops Request.
    struct DropReqCtx {
        remote::RemoteServerHandler* h;
        remote::RemoteServerAdapter* a;
    };
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    DropReqCtx dctx{&handler, &adapter};
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) -> result_t<void> {
            auto* c = static_cast<DropReqCtx*>(ctx);
            if (kind == frame::Kind::Request) {
                return {};  // Simulate dropped Request frame!
            }
            return remote::RemoteServerHandler::handler(c->h, kind, seq, payload, enc, dec);
        },
        &dctx);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 80;
    session.setConfig(scfg);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        },
        &adapter);

    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());

    uint8_t script_buf[16];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    ASSERT_TRUE(enc.end().has_value());

    auto res = session.request({script_buf, script.written()});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), error::error_t::IO_ERROR);
}

TEST(MuxRemote, Stage1UnidirectionalEventDoesNotMaskLinkLoss)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server             = &server;
    handler.advertise_liveness = true;

    struct EventOnlyCtx {
        remote::RemoteServerHandler* h;
        data::MuxFrameEncoder* enc;
        bool drop_after_hello = false;
        uint8_t ev_seq        = 1;
    };
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    EventOnlyCtx ectx{&handler, &pair.enc_b, false, 1};
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) -> result_t<void> {
            auto* c = static_cast<EventOnlyCtx*>(ctx);
            if (kind == frame::Kind::HelloReq) {
                auto r              = remote::RemoteServerHandler::handler(c->h, kind, seq, payload, enc, dec);
                c->drop_after_hello = true;
                return r;
            }
            // Drop both Request and Ping to simulate host->device unidirectional loss.
            return {};
        },
        &ectx);
    adapter.setPollHandler(
        [](void* ctx, data::MuxFrameEncoder& enc) -> result_t<void> {
            auto* c = static_cast<EventOnlyCtx*>(ctx);
            if (c->drop_after_hello && enc.output().blockCount() + 2 < data::BlockSource::kMaxBlocks) {
                const uint8_t ev[1] = {0x77};
                (void)enc.writeFrame(frame::Kind::Event, c->ev_seq++, {ev, sizeof(ev)});
            }
            return {};
        },
        &ectx);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 60;
    session.setConfig(scfg);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        },
        &adapter);

    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());

    uint8_t script_buf[16];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    ASSERT_TRUE(enc.end().has_value());

    auto res = session.request({script_buf, script.written()});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), error::error_t::TIMEOUT_ERROR);
}

TEST(MuxRemote, Stage1ReconnectHelloAdvancesEpochAndDropsStaleCompletion)
{
    struct GateI2cBus : public i2c::IBus {
        std::atomic<bool> started{false};
        std::atomic<bool> release{false};
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink*,
                                       size_t) override
        {
            started.store(true, std::memory_order_release);
            while (!release.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            _totals                = bus::TransferTotals{tx_len, 0};
            context.runtime.ending = bus::EndState::Released;
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return _totals;
        }
        bus::TransferTotals _totals{};
    };

    SessionPair pair;
    GateI2cBus gate_bus;
    i2c::MasterAccessor dev_acc;
    ASSERT_TRUE(dev_acc.bind(gate_bus).has_value());
    i2c::MasterAccessConfig dcfg{};
    dcfg.address = 0x48;
    dcfg.freq    = 100000;
    ASSERT_TRUE(dev_acc.setConfig(dcfg).has_value());

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev_acc).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 1).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    // Enqueue a blocking request directly to the server adapter.
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    const uint8_t tx[1] = {0xAB};

    ASSERT_TRUE(enc.transfer(0, i2c::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(enc.end().has_value());
    uint8_t request_buf[remote::kMaxScriptSize + 1]{};
    std::memcpy(request_buf + 1, script_buf, script.written());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 1, {request_buf, script.written() + 1}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    while (!gate_bus.started.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // While the worker is blocked, send HelloReq: HelloResp must return immediately
    // without waiting for the worker, advancing the server epoch.
    const uint32_t old_epoch = handler.epoch();
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::HelloReq, 2, {}).has_value());
    ASSERT_TRUE(pair.enc_a.pump().has_value());
    (void)remote::detail::drainToSink(pair.enc_a.output(), pair.wire_ab.sink());
    ASSERT_TRUE(adapter.service().has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);

    struct ReleaseOnExit {
        std::atomic<bool>& flag;
        ~ReleaseOnExit()
        {
            flag.store(true, std::memory_order_release);
        }
    } release_on_exit{gate_bus.release};

    EXPECT_GT(handler.epoch(), old_epoch);
    size_t hello_count    = 0;
    size_t response_count = 0;
    for (const auto& f : capture.frames) {
        if (f.kind == frame::Kind::HelloResp) ++hello_count;
        if (f.kind == frame::Kind::Response) ++response_count;
    }
    EXPECT_EQ(hello_count, 1u);
    EXPECT_EQ(response_count, 0u);

    // Release the old worker: its stale completion must be dropped, never emitted.
    gate_bus.release.store(true, std::memory_order_release);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(adapter.service().has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    response_count = 0;
    for (const auto& f : capture.frames) {
        if (f.kind == frame::Kind::Response) ++response_count;
    }
    EXPECT_EQ(response_count, 0u);
    handler.stopWorkers();
}

struct SilentConcurrentPeer {
    remote::RemoteServerHandler handler{};
    std::atomic<size_t> requests{0};
    remote::RemoteServerAdapter* adapter = nullptr;
    data::MuxFrameEncoder* encoder       = nullptr;
    uint8_t delayed_seq                  = 0;
    uint8_t request_seqs[8]              = {};
    size_t request_seq_count             = 0;
    std::chrono::steady_clock::time_point delayed_at{};
    bool delayed_pending       = false;
    bool emit_delayed_response = true;
    bool answer_pings          = true;

    static result_t<void> onFrame(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                  data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
    {
        auto* self = static_cast<SilentConcurrentPeer*>(ctx);
        if (kind == frame::Kind::HelloReq) {
            return remote::RemoteServerHandler::handler(&self->handler, kind, seq, payload, enc, dec);
        }
        if (kind == frame::Kind::Request) {
            if (self->request_seq_count < 8) {
                self->request_seqs[self->request_seq_count++] = seq;
            }
            if (self->requests.fetch_add(1, std::memory_order_acq_rel) == 0 && self->emit_delayed_response) {
                self->encoder         = &enc;
                self->delayed_seq     = seq;
                self->delayed_at      = std::chrono::steady_clock::now();
                self->delayed_pending = true;
            }
        } else if (kind == frame::Kind::Ping && self->answer_pings) {
            // Behave as a conforming liveness peer: answer with the seqs
            // still held. Silence is now judged by missing Pongs on the
            // session bound, so a peer that never Pongs reads as dead no
            // matter how large a call's total timeout is.
            return enc.writeFrame(frame::Kind::Pong, seq, {self->request_seqs, self->request_seq_count});
        }
        return {};
    }

    void poll()
    {
        (void)adapter->service();
        if (delayed_pending && std::chrono::steady_clock::now() - delayed_at >= std::chrono::milliseconds(220)) {
            (void)encoder->writeFrame(frame::Kind::Response, delayed_seq, {});
            delayed_pending = false;
        }
    }
};

static void attachSilentConcurrentPeer(remote::RemoteSession& session, remote::RemoteServerAdapter& adapter,
                                       SilentConcurrentPeer& peer, remote::Server& server)
{
    peer.handler.server             = &server;
    peer.handler.advertise_liveness = true;
    peer.handler.max_inflight       = 2;
    peer.adapter                    = &adapter;
    adapter.setHandler(&SilentConcurrentPeer::onFrame, &peer);
    session.setPeerPoll([](void* ctx) { static_cast<SilentConcurrentPeer*>(ctx)->poll(); }, &peer);
}

TEST(MuxRemote, ConcurrentStreamQueueDeadlineExpiresBeforeSlotRelease)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    SilentConcurrentPeer peer;
    // Keep both holder slots occupied until abortAllInflight(); the shared
    // peer's 220 ms auto-response would otherwise free a slot under load
    // before the 30 ms queue deadline expires.
    peer.emit_delayed_response = false;
    attachSilentConcurrentPeer(session, adapter, peer, server);
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 200;
    session.setConfig(scfg);
    ASSERT_TRUE(session.hello().has_value());

    uint8_t end_script_buf[8];
    data::MemorySink end_script{end_script_buf, sizeof(end_script_buf)};
    bytecode::BytecodeEncoder end_enc{end_script};
    ASSERT_TRUE(end_enc.end().has_value());

    std::atomic<int> entered{0};
    auto hold_slot = [&] {
        remote::RemoteSessionHandle::ConcurrentLease lease{*session.sharedHandle()};
        ASSERT_TRUE(static_cast<bool>(lease));
        entered.fetch_add(1, std::memory_order_acq_rel);
        uint8_t response[frame::kMaxPayload];
        (void)lease.session().requestConcurrent({end_script_buf, end_script.written()}, {response, sizeof(response)},
                                                2000);
    };
    std::thread holder0{hold_slot};
    std::thread holder1{hold_slot};
    const auto holders_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while ((entered.load(std::memory_order_acquire) != 2 || peer.requests.load(std::memory_order_acquire) != 2) &&
           std::chrono::steady_clock::now() < holders_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (entered.load(std::memory_order_acquire) != 2 || peer.requests.load(std::memory_order_acquire) != 2) {
        session.abortAllInflight();
        holder0.join();
        holder1.join();
        FAIL() << "holder streams were not enqueued";
    }

    bus::OperationRuntime interval;
    const auto started_us = service::sharedNowUs();
    interval.begin(started_us, bus::WaitFor::ms(500), bus::OperationMode::Tx);
    interval.limitQueueWait(started_us, bus::WaitFor::ms(30));
    const uint8_t tx_byte = 0xA5;
    data::MemorySource tx{&tx_byte, 1};
    const auto started = std::chrono::steady_clock::now();
    auto result = remote::remoteTransferWire(session.sharedHandle(), types::bus_kind_t::I2C, 0, {}, {}, &tx, 1, nullptr,
                                             0, 50, nullptr, &interval);
    const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - started);
    EXPECT_FALSE(result.has_value());
    EXPECT_EQ(lhal_test_support::resultError(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(interval.request_enqueued);
    EXPECT_LT(elapsed.count(), 1500);
    EXPECT_EQ(peer.requests.load(std::memory_order_acquire), 2u);
    EXPECT_FALSE(tx.eof());

    session.abortAllInflight();
    holder0.join();
    holder1.join();
}

TEST(MuxRemote, ConcurrentLivenessUsesEachCallTimeout)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    SilentConcurrentPeer peer;
    attachSilentConcurrentPeer(session, adapter, peer, server);
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 50;
    session.setConfig(scfg);
    ASSERT_TRUE(session.hello().has_value());

    std::atomic<bool> short_done{false};
    std::atomic<bool> long_done{false};
    error::error_t short_error = error::error_t::OK;
    error::error_t long_error  = error::error_t::OK;
    auto encode_end            = [](void*, uint8_t, data::DataSpan out) -> result_t<size_t> {
        data::MemorySink sink{out.data, out.size};
        bytecode::BytecodeEncoder response{sink};
        auto encoded = response.end();
        if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
        return sink.written();
    };
    auto run = [&](uint32_t timeout_ms, std::atomic<bool>& done, error::error_t& out_error) {
        remote::RemoteSessionHandle::ConcurrentLease lease{*session.sharedHandle()};
        ASSERT_TRUE(static_cast<bool>(lease));
        uint8_t response[frame::kMaxPayload];
        auto result = lease.session().requestStreamConcurrent(encode_end, nullptr, nullptr, nullptr,
                                                              {response, sizeof(response)}, timeout_ms);
        out_error   = result.has_value() ? error::error_t::OK : result.error();
        done.store(true, std::memory_order_release);
    };
    std::thread long_call{run, 1200, std::ref(long_done), std::ref(long_error)};
    auto wait_until = [](auto&& predicate, std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!predicate() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return predicate();
    };
    bool reached =
        wait_until([&] { return peer.requests.load(std::memory_order_acquire) == 1; }, std::chrono::milliseconds(500));
    if (!reached) {
        session.abortAllInflight();
        long_call.join();
        FAIL() << "long stream was not enqueued";
    }
    std::thread short_call{run, 150, std::ref(short_done), std::ref(short_error)};
    reached = wait_until([&] { return short_done.load(std::memory_order_acquire); }, std::chrono::milliseconds(800));
    EXPECT_TRUE(reached);
    reached = wait_until([&] { return long_done.load(std::memory_order_acquire); }, std::chrono::milliseconds(1500));
    if (!reached) session.abortAllInflight();
    short_call.join();
    long_call.join();
    EXPECT_EQ(short_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(reached);
    EXPECT_EQ(long_error, error::error_t::OK);
}

TEST(MuxRemote, ConcurrentSilenceIgnoresLargeCallTimeout)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    SilentConcurrentPeer peer;
    peer.emit_delayed_response = false;
    peer.answer_pings          = false;  // advertises liveness but never Pongs
    attachSilentConcurrentPeer(session, adapter, peer, server);
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 50;
    session.setConfig(scfg);
    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());

    auto encode_end = [](void*, uint8_t, data::DataSpan out) -> result_t<size_t> {
        data::MemorySink sink{out.data, out.size};
        bytecode::BytecodeEncoder response{sink};
        auto encoded = response.end();
        if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
        return sink.written();
    };
    std::atomic<bool> done{false};
    error::error_t call_error = error::error_t::OK;
    long long elapsed_ms      = -1;
    std::thread call{[&] {
        remote::RemoteSessionHandle::ConcurrentLease lease{*session.sharedHandle()};
        if (!lease) {
            call_error = lease.error();
            done.store(true, std::memory_order_release);
            return;
        }
        uint8_t response[frame::kMaxPayload];
        const auto t0 = std::chrono::steady_clock::now();
        auto result   = lease.session().requestStreamConcurrent(encode_end, nullptr, nullptr, nullptr,
                                                                {response, sizeof(response)}, 5000);
        elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        call_error = result.has_value() ? error::error_t::OK : result.error();
        done.store(true, std::memory_order_release);
    }};
    bool finished = false;
    for (int i = 0; i < 2000 && !finished; ++i) {
        finished = done.load(std::memory_order_acquire);
        if (!finished) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if (!finished) {
        session.abortAllInflight();
        call.join();
        FAIL() << "peer that never Pongs was not detected within 2 s despite a 50 ms session timeout";
    }
    call.join();
    EXPECT_EQ(call_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_GE(elapsed_ms, 100);
    EXPECT_LT(elapsed_ms, 2000);
}

struct LostPongPeer {
    remote::RemoteServerHandler handler{};
    std::atomic<size_t> requests{0};
    uint8_t request_seqs[2]{};
    size_t pings             = 0;
    uint8_t first_ping_seq   = 0;
    size_t polls_after_stale = 0;
    bool answered            = false;

    static result_t<void> onFrame(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                  data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
    {
        auto& peer = *static_cast<LostPongPeer*>(ctx);
        if (kind == frame::Kind::HelloReq) {
            return remote::RemoteServerHandler::handler(&peer.handler, kind, seq, payload, enc, dec);
        }
        if (kind == frame::Kind::Request) {
            const auto index = peer.requests.fetch_add(1);
            if (index < 2) peer.request_seqs[index] = seq;
        } else if (kind == frame::Kind::Ping) {
            ++peer.pings;
            if (peer.pings == 1) {
                peer.first_ping_seq = seq;
            } else if (peer.pings == 2) {
                // An empty snapshot with the old seq must not cancel either request.
                return enc.writeFrame(frame::Kind::Pong, peer.first_ping_seq, {});
            }
        }
        return {};
    }

    // Answers a few polls after the stale Pong: the session judges a Pong at
    // the end of the pass that read it, so a Response in the same pass would
    // hide a wrong cancellation. Waiting for a third Ping is no option, since
    // the silence limit tolerates one lost Pong and expires right then.
    static result_t<void> onPoll(void* ctx, data::MuxFrameEncoder& enc)
    {
        auto& peer = *static_cast<LostPongPeer*>(ctx);
        if (peer.answered || peer.pings < 2 || peer.requests != 2 || ++peer.polls_after_stale < 4) return {};
        peer.answered = true;
        auto sent     = enc.writeFrame(frame::Kind::Response, peer.request_seqs[0], {});
        if (!sent.has_value()) return sent;
        return enc.writeFrame(frame::Kind::Response, peer.request_seqs[1], {});
    }
};

static result_t<size_t> encodeEmptyConcurrentStream(void*, uint8_t, data::DataSpan out)
{
    data::MemorySink sink{out.data, out.size};
    bytecode::BytecodeEncoder enc{sink};
    auto encoded = enc.end();
    if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
    return sink.written();
}

template <class Predicate>
static bool waitForRemoteCondition(Predicate&& predicate, uint32_t timeout_ms)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return predicate();
}

TEST(MuxRemote, ConcurrentI2sTxRxSameTargetBothSucceed)
{
    class SlowRecordingI2SBus : public RecordingI2SBus {
    public:
        using RecordingI2SBus::RecordingI2SBus;
        std::atomic<bool> write_started{false};
        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            write_started.store(true, std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            return RecordingI2SBus::writeBackend(context, src, len);
        }
    };

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    SlowRecordingI2SBus device{16};
    device.read_available = 2048;
    i2s::AccessConfig access_config{};
    access_config.sample_rate_hz  = 16000;
    access_config.bits_per_sample = 16;
    access_config.channels        = 1;
    access_config.write_timeout   = bus::WaitFor::ms(500);
    access_config.read_timeout    = bus::WaitFor::ms(500);
    i2s::Accessor device_accessor{device, access_config};
    ASSERT_TRUE(server.registerI2S(0, device_accessor).has_value());

    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(2, 8).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    i2s::Bus_remote remote_bus{session, 0};
    i2s::Accessor accessor{remote_bus, access_config};
    const uint8_t prime[] = {1, 2, 3, 4};
    uint8_t prime_rx[sizeof(prime)]{};
    ASSERT_TRUE(accessor.tx().write(prime, sizeof(prime)).has_value());
    ASSERT_TRUE(accessor.rx().read(prime_rx, sizeof(prime_rx)).has_value());
    device.bytes.clear();
    device.write_started.store(false, std::memory_order_release);

    std::vector<uint8_t> tx(2048);
    std::vector<uint8_t> rx(2048);
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xFFu);
    result_t<size_t> tx_result = lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    result_t<size_t> rx_result = lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    std::thread tx_thread([&] { tx_result = accessor.tx().write(tx.data(), tx.size()); });
    const bool tx_started =
        waitForRemoteCondition([&] { return device.write_started.load(std::memory_order_acquire); }, 100);
    if (!tx_started) {
        session.abortAllInflight();
        tx_thread.join();
        handler.stopWorkers();
        FAIL() << "I2S TX did not enter the device backend";
    }
    std::thread rx_thread([&] { rx_result = accessor.rx().read(rx.data(), rx.size()); });
    tx_thread.join();
    rx_thread.join();

    ASSERT_TRUE(tx_result.has_value()) << "err=" << error::toString(tx_result.error());
    ASSERT_TRUE(rx_result.has_value()) << "err=" << error::toString(rx_result.error());
    EXPECT_EQ(*tx_result, tx.size());
    EXPECT_EQ(*rx_result, rx.size());
    EXPECT_EQ(device.bytes, tx);
    EXPECT_TRUE(std::all_of(rx.begin(), rx.end(), [](uint8_t value) { return value == 0x39; }));
    EXPECT_FALSE(server.hasPendingStreams());
    handler.stopWorkers();
}

TEST(MuxRemote, ConcurrentLivenessRetriesLostPingAndIgnoresLateOldPong)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    LostPongPeer peer;
    peer.handler.advertise_liveness = true;
    peer.handler.max_inflight       = 2;
    attachRealServer(session, adapter, peer.handler, server);
    adapter.setHandler(&LostPongPeer::onFrame, &peer);
    adapter.setPollHandler(&LostPongPeer::onPoll, &peer);
    remote::RemoteSession::Config config{};
    config.response_timeout_ms = 400;
    session.setConfig(config);
    ASSERT_TRUE(session.hello().has_value());

    result_t<size_t> first_result = lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    result_t<size_t> other_result = lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    auto run                      = [&](types::bus_kind_t kind, result_t<size_t>& result) {
        remote::RemoteSessionHandle::ConcurrentLease lease{*session.sharedHandle()};
        if (!lease) {
            result = lhal::v2::make_unexpected(lease.error());
            return;
        }
        uint8_t response[frame::kMaxPayload];
        result = lease.session().requestStreamConcurrent(&encodeEmptyConcurrentStream, nullptr, nullptr, nullptr,
                                                                              {response, sizeof(response)}, 2000, nullptr, nullptr, nullptr,
                                                                              nullptr, kind, 0);
    };
    std::thread first{run, types::bus_kind_t::I2C, std::ref(first_result)};
    const bool first_enqueued =
        waitForRemoteCondition([&] { return peer.requests.load(std::memory_order_acquire) == 1; }, 500);
    if (!first_enqueued) {
        session.abortAllInflight();
        first.join();
        FAIL() << "first liveness stream was not enqueued";
    }
    std::thread other{run, types::bus_kind_t::SPI, std::ref(other_result)};
    first.join();
    other.join();

    ASSERT_TRUE(first_result.has_value()) << "err=" << error::toString(first_result.error());
    ASSERT_TRUE(other_result.has_value()) << "err=" << error::toString(other_result.error());
    EXPECT_EQ(peer.pings, 2u);
}

TEST(MuxRemote, Stage2ConcurrentMultiBusParallelExecution)
{
    struct BarrierI2cBus : public i2c::IBus {
        std::atomic<int>& active_count;
        std::atomic<int>& max_active;
        std::atomic<bool>& wait_for_overlap;
        uint8_t reply_byte;
        BarrierI2cBus(std::atomic<int>& active, std::atomic<int>& peak, std::atomic<bool>& overlap, uint8_t reply)
            : active_count{active}, max_active{peak}, wait_for_overlap{overlap}, reply_byte{reply}
        {
        }
        bus::BusCapabilities capabilities() const override
        {
            return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                .enable(bus::BusFeature::MasterTransfer)
                .enable(bus::BusFeature::Transmit)
                .enable(bus::BusFeature::Receive)
                .build();
        }
        result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                       const i2c::TransferDesc&, data::Source*, size_t tx_len, data::Sink* dst,
                                       size_t rx_len) override
        {
            const int cur = active_count.fetch_add(1, std::memory_order_acq_rel) + 1;
            int prev      = max_active.load(std::memory_order_acquire);
            while (cur > prev && !max_active.compare_exchange_weak(prev, cur, std::memory_order_acq_rel)) {
            }
            if (wait_for_overlap.load(std::memory_order_acquire)) {
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
                while (max_active.load(std::memory_order_acquire) < 2 && std::chrono::steady_clock::now() < deadline) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            if (dst != nullptr && rx_len > 0) {
                auto buf = dst->reserve(rx_len);
                if (buf.has_value() && buf->size >= rx_len) {
                    ::memset(buf->data, reply_byte, rx_len);
                    (void)dst->commit(rx_len);
                }
            }
            active_count.fetch_sub(1, std::memory_order_acq_rel);
            _totals                = bus::TransferTotals{tx_len, rx_len};
            context.runtime.ending = bus::EndState::Released;
            return {};
        }
        result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return _totals;
        }
        bus::TransferTotals _totals{};
    };

    std::atomic<int> active_count{0};
    std::atomic<int> max_active{0};
    std::atomic<bool> wait_for_overlap{false};

    SessionPair pair;
    BarrierI2cBus bus0{active_count, max_active, wait_for_overlap, 0xA1};
    BarrierI2cBus bus1{active_count, max_active, wait_for_overlap, 0xB2};
    BarrierI2cBus bus2{active_count, max_active, wait_for_overlap, 0xC3};

    i2c::MasterAccessConfig dcfg{};
    dcfg.address = 0x48;
    dcfg.freq    = 100000;
    i2c::MasterAccessor dev0{bus0, dcfg};
    i2c::MasterAccessor dev1{bus1, dcfg};
    i2c::MasterAccessor dev2{bus2, dcfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev0).has_value());
    ASSERT_TRUE(server.registerI2C(1, dev1).has_value());
    ASSERT_TRUE(server.registerI2C(2, dev2).has_value());

    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(3, 8).has_value());

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());
    EXPECT_EQ(session.peerMaxWorkers(), 3u);
    EXPECT_EQ(session.peerMaxInflight(), 8u);

    i2c::Bus_remote rbus0{session, 0, i2c::IBusConfig{}};
    i2c::Bus_remote rbus1{session, 1, i2c::IBusConfig{}};
    i2c::Bus_remote rbus2{session, 2, i2c::IBusConfig{}};
    i2c::MasterAccessor racc0{rbus0, dcfg};
    i2c::MasterAccessor racc1{rbus1, dcfg};
    i2c::MasterAccessor racc2{rbus2, dcfg};

    // Prime config cache on each bus once so subsequent transfers hit the
    // Stage 2 concurrent fast path directly.
    uint8_t prime = 0;
    ASSERT_TRUE(racc0.read(&prime, 1).has_value());
    EXPECT_EQ(prime, 0xA1);
    ASSERT_TRUE(racc1.read(&prime, 1).has_value());
    EXPECT_EQ(prime, 0xB2);
    ASSERT_TRUE(racc2.read(&prime, 1).has_value());
    EXPECT_EQ(prime, 0xC3);

    max_active.store(0, std::memory_order_release);
    wait_for_overlap.store(true, std::memory_order_release);

    // Run 3 host threads simultaneously against 3 distinct buses over 1 link!
    std::atomic<bool> ok0{false}, ok1{false}, ok2{false};
    uint8_t got0 = 0, got1 = 0, got2 = 0;
    std::thread t0([&] {
        auto r = racc0.read(&got0, 1);
        ok0.store(r.has_value(), std::memory_order_release);
    });
    std::thread t1([&] {
        auto r = racc1.read(&got1, 1);
        ok1.store(r.has_value(), std::memory_order_release);
    });
    std::thread t2([&] {
        auto r = racc2.read(&got2, 1);
        ok2.store(r.has_value(), std::memory_order_release);
    });
    t0.join();
    t1.join();
    t2.join();

    EXPECT_TRUE(ok0.load());
    EXPECT_TRUE(ok1.load());
    EXPECT_TRUE(ok2.load());
    EXPECT_EQ(got0, 0xA1);
    EXPECT_EQ(got1, 0xB2);
    EXPECT_EQ(got2, 0xC3);
    // At least 2 (typically all 3) buses must have overlapped concurrently!
    EXPECT_GE(max_active.load(), 2);
    handler.stopWorkers();
}

TEST(MuxRemote, Stage2ConcurrentCloseAbortsAllInflight)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::RemoteServerHandler handler{};
    handler.server             = &server;
    handler.advertise_liveness = true;
    handler.max_inflight       = 4;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(
        [](void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload, data::MuxFrameEncoder& enc,
           data::MuxFrameDecoder& dec) -> result_t<void> {
            auto* h = static_cast<remote::RemoteServerHandler*>(ctx);
            if (kind == frame::Kind::HelloReq) {
                return remote::RemoteServerHandler::handler(h, kind, seq, payload, enc, dec);
            }
            return {};  // Never answer Requests so inflight threads stay blocked.
        },
        &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    ASSERT_TRUE(session.hello().has_value());
    auto handle = session.sharedHandle();

    uint8_t script_buf[16];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    ASSERT_TRUE(enc.end().has_value());

    std::atomic<int> entered{0};
    error::error_t err0 = error::error_t::OK;
    error::error_t err1 = error::error_t::OK;

    auto run_one = [&](error::error_t& out_err) {
        remote::RemoteSessionHandle::ConcurrentLease lease{*handle};
        if (!lease) {
            out_err = lease.error();
            return;
        }
        entered.fetch_add(1, std::memory_order_acq_rel);
        uint8_t resp[frame::kMaxPayload];
        auto r  = lease.session().requestConcurrent({script_buf, script.written()}, {resp, sizeof(resp)}, 5000);
        out_err = r.has_value() ? error::error_t::OK : r.error();
    };

    std::thread t0(run_one, std::ref(err0));
    std::thread t1(run_one, std::ref(err1));
    while (entered.load(std::memory_order_acquire) < 2) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_TRUE(handle->close().has_value());
    t0.join();
    t1.join();
    EXPECT_EQ(err0, error::error_t::CLOSED);
    EXPECT_EQ(err1, error::error_t::CLOSED);
}

TEST(MuxRemote, Stage3ConcurrentSpiAndI2sStreamsOnSingleLink)
{
    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    PacedSPIBus spi_dev;
    spi::MasterAccessConfig spi_cfg{};
    spi::MasterAccessor spi_acc{spi_dev, spi_cfg};
    ASSERT_TRUE(server.registerSPI(0, spi_acc).has_value());

    RecordingI2SBus i2s_dev{64};
    i2s::AccessConfig i2s_cfg{};
    i2s_cfg.sample_rate_hz  = 16000;
    i2s_cfg.bits_per_sample = 16;
    i2s_cfg.channels        = 1;
    i2s_cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::TxAccessor i2s_acc{i2s_dev, i2s_cfg};
    ASSERT_TRUE(server.registerI2S(0, i2s_acc).has_value());

    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(2, 8).has_value());

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    ASSERT_TRUE(session.peerSupportsLiveness());
    ASSERT_EQ(session.peerMaxInflight(), 8u);

    spi::Bus_remote rspi{session, 0};
    spi::MasterAccessor rspi_acc{rspi, spi_cfg};
    i2s::Bus_remote ri2s{session, 0};
    i2s::TxAccessor ri2s_acc{ri2s, i2s_cfg};

    // Prime config caches once so both streams take the concurrent path.
    const uint8_t prime_spi[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    const uint8_t prime_i2s[4] = {0x11, 0x22, 0x33, 0x44};
    ASSERT_TRUE(rspi_acc.write(prime_spi, sizeof(prime_spi)).has_value());
    ASSERT_TRUE(ri2s_acc.write(prime_i2s, sizeof(prime_i2s)).has_value());
    spi_dev.tx_bytes.clear();
    i2s_dev.bytes.clear();

    constexpr size_t kStreamBytes = 2048;
    std::vector<uint8_t> spi_payload(kStreamBytes);
    std::vector<uint8_t> i2s_payload(kStreamBytes);
    for (size_t i = 0; i < kStreamBytes; ++i) {
        spi_payload[i] = static_cast<uint8_t>((i * 3u + 1u) & 0xFFu);
        i2s_payload[i] = static_cast<uint8_t>((i * 5u + 7u) & 0xFFu);
    }

    std::atomic<bool> spi_ok{false};
    std::atomic<bool> i2s_ok{false};
    error::error_t spi_err = error::error_t::OK;
    error::error_t i2s_err = error::error_t::OK;

    std::thread t_spi([&] {
        auto begun = rspi_acc.beginAccess(bus::WaitFor::ms(1000));
        if (!begun.has_value()) {
            spi_err = begun.error();
            return;
        }
        data::MemorySource src{spi_payload.data(), spi_payload.size()};
        auto r     = rspi_acc.transfer(spi::TransferDesc{}, &src, spi_payload.size(), nullptr, 0);
        auto ended = rspi_acc.endAccess();
        if (r.has_value() && ended.has_value()) {
            spi_ok.store(true, std::memory_order_release);
        } else {
            spi_err = !r.has_value() ? r.error() : ended.error();
        }
    });
    std::thread t_i2s([&] {
        auto r = ri2s_acc.write(i2s_payload.data(), i2s_payload.size());
        if (r.has_value() && r.value() == i2s_payload.size()) {
            i2s_ok.store(true, std::memory_order_release);
        } else if (!r.has_value()) {
            i2s_err = r.error();
        }
    });
    t_spi.join();
    t_i2s.join();

    EXPECT_TRUE(spi_ok.load()) << "spi_err=" << error::toString(spi_err);
    EXPECT_TRUE(i2s_ok.load()) << "i2s_err=" << error::toString(i2s_err);
    EXPECT_EQ(spi_dev.tx_bytes, spi_payload);
    EXPECT_EQ(i2s_dev.bytes, i2s_payload);
    EXPECT_FALSE(server.hasPendingStreams());
    handler.stopWorkers();
}

TEST(MuxRemote, CreditPrioritizesAListedStreamOverADiscardingStream)
{
    data::MuxFrameDecoder receiver;
    ASSERT_NE(receiver.createBlockStream(1), nullptr);
    ASSERT_NE(receiver.createBlockStream(2), nullptr);
    receiver.discardBlockStream(1);
    const uint8_t sample = 0x7E;
    uint8_t raw[frame::kMaxFrameSize];
    auto encoded = frame::encodeData({raw, sizeof(raw)}, 2, {&sample, 1});
    ASSERT_TRUE(encoded.has_value());
    data::MemorySource wire{raw, encoded.value()};
    ASSERT_TRUE(receiver.pump(wire).has_value());

    data::MuxFrameEncoder credit_sender;
    remote::detail::CreditNotifier notifier;
    notifier.pump(credit_sender, receiver);
    auto credit = credit_sender.output().peek(frame::kMaxFrameSize);
    ASSERT_TRUE(credit.has_value());
    frame::View view{};
    ASSERT_EQ(frame::decode(credit.value(), view).status, frame::DecodeStatus::Ok);
    ASSERT_EQ(view.kind, frame::Kind::Credit);
    ASSERT_EQ(view.payload.size, 5u);
    EXPECT_EQ(view.payload.data[2], 1u);
    EXPECT_EQ(view.payload.data[3], 2u);
    EXPECT_EQ(view.payload.data[4], 1u);

    data::MemorySource discarded{&sample, 1};
    data::MemorySource live{&sample, 1};
    data::MuxFrameEncoder sender;
    ASSERT_TRUE(sender.attach(1, discarded));
    ASSERT_TRUE(sender.attach(2, live));
    remote::detail::applyCredit(sender, view);
    ASSERT_TRUE(sender.pump().has_value());
    auto first = sender.output().peek(frame::kMaxFrameSize);
    ASSERT_TRUE(first.has_value());
    ASSERT_EQ(frame::decode(first.value(), view).status, frame::DecodeStatus::Ok);
    EXPECT_EQ(view.kind, frame::Kind::Data);
    EXPECT_EQ(view.b3, 2u);
}

TEST(MuxRemote, LegacyAndMalformedCreditsClearPreviousStreamDepths)
{
    const uint8_t listed[]                               = {0, 0, 2, 1, 9, 2, 1};
    const std::vector<std::vector<uint8_t>> replacements = {{}, {0}, {0, 0}, {0, 0, 0}, {0, 0, 17}, {0, 0, 2, 2, 1}};
    for (const auto& payload : replacements) {
        SCOPED_TRACE(::testing::PrintToString(payload));
        data::MemorySource s1{listed, 1};
        data::MemorySource s2{listed, 1};
        data::MuxFrameEncoder sender;
        ASSERT_TRUE(sender.attach(1, s1));
        ASSERT_TRUE(sender.attach(2, s2));
        frame::View view{};
        view.kind    = frame::Kind::Credit;
        view.b3      = 1;
        view.payload = {listed, sizeof(listed)};
        remote::detail::applyCredit(sender, view);
        view.payload = {payload.data(), payload.size()};
        remote::detail::applyCredit(sender, view);
        auto pumped = sender.pump();
        ASSERT_TRUE(pumped.has_value());
        ASSERT_EQ(pumped.value(), 1u);
        EXPECT_TRUE(s1.eof());
        EXPECT_FALSE(s2.eof());
    }
}

TEST(MuxRemote, CreditPiggybacksPerStreamDepthAndPrioritizesLowerBufferedStream)
{
    // Build a receiver decoder with two active block streams at different queue
    // depths (stream 1 has 3 queued blocks, stream 2 has 1 queued block).
    data::MuxFrameDecoder dec;
    ASSERT_NE(dec.createBlockStream(1), nullptr);
    ASSERT_NE(dec.createBlockStream(2), nullptr);

    auto push_data_frame = [&](uint8_t sid, uint8_t fill_byte) {
        uint8_t payload[frame::kMaxDataPayload];
        std::memset(payload, fill_byte, sizeof(payload));
        uint8_t raw[frame::kMaxFrameSize];
        auto sz = frame::encodeData({raw, sizeof(raw)}, sid, {payload, sizeof(payload)});
        ASSERT_TRUE(sz.has_value());
        data::MemorySource wire{raw, sz.value()};
        ASSERT_TRUE(dec.pump(wire).has_value());
    };
    uint8_t q1 = 0;
    for (int guard = 0; guard < 32 && q1 < 3; ++guard) {
        push_data_frame(1, static_cast<uint8_t>(0xA0 + guard));
        ASSERT_TRUE(dec.blockStreamQueued(1, q1));
    }
    push_data_frame(2, 0xB1);

    uint8_t q2 = 0;
    uint8_t q3 = 99;
    ASSERT_TRUE(dec.blockStreamQueued(1, q1));
    ASSERT_TRUE(dec.blockStreamQueued(2, q2));
    EXPECT_FALSE(dec.blockStreamQueued(3, q3));
    EXPECT_EQ(q1, 3u);
    EXPECT_EQ(q2, 1u);

    // Advertise Credit through CreditNotifier and verify the wire payload
    // carries [ack_lo, ack_hi, count=2, (1, 3), (2, 1)].
    data::MuxFrameEncoder rx_enc;
    remote::detail::CreditNotifier notifier;
    notifier.pump(rx_enc, dec);

    auto credit_peek = rx_enc.output().peek(frame::kMaxFrameSize);
    ASSERT_TRUE(credit_peek.has_value());
    ASSERT_GT(credit_peek->size, 0u);
    frame::View parsed{};
    auto dec_res = frame::decode(credit_peek.value(), parsed);
    ASSERT_EQ(dec_res.status, frame::DecodeStatus::Ok);
    EXPECT_EQ(parsed.kind, frame::Kind::Credit);
    ASSERT_EQ(parsed.payload.size, 7u);
    EXPECT_EQ(parsed.payload.data[2], 2u);
    EXPECT_EQ(parsed.payload.data[3], 1u);
    EXPECT_EQ(parsed.payload.data[4], 3u);
    EXPECT_EQ(parsed.payload.data[5], 2u);
    EXPECT_EQ(parsed.payload.data[6], 1u);

    // Apply that Credit to a sender encoder with both streams ready and check
    // that pump() schedules stream 2 first until its estimated depth catches up
    // to stream 1 (depth 1 -> 2 -> 3), then alternates fairly.
    data::MuxFrameEncoder tx_enc;
    std::vector<uint8_t> s1_buf(frame::kMaxDataPayload * 4, 0x11);
    std::vector<uint8_t> s2_buf(frame::kMaxDataPayload * 4, 0x22);
    data::MemorySource s1_src{s1_buf.data(), s1_buf.size()};
    data::MemorySource s2_src{s2_buf.data(), s2_buf.size()};
    ASSERT_TRUE(tx_enc.attach(1, s1_src));
    ASSERT_TRUE(tx_enc.attach(2, s2_src));
    remote::detail::applyCredit(tx_enc, parsed);

    auto pumped = tx_enc.pump();
    ASSERT_TRUE(pumped.has_value());
    ASSERT_GE(pumped.value(), 4u);

    std::vector<uint8_t> order;
    while (order.size() < 4) {
        auto p = tx_enc.output().peek(frame::kMaxFrameSize);
        ASSERT_TRUE(p.has_value());
        ASSERT_GT(p->size, 0u);
        frame::View fv{};
        auto r = frame::decode(p.value(), fv);
        ASSERT_EQ(r.status, frame::DecodeStatus::Ok);
        EXPECT_EQ(fv.kind, frame::Kind::Data);
        order.push_back(fv.b3);
        ASSERT_TRUE(tx_enc.output().advance(r.consumed).has_value());
    }
    // Stream 2 (depth 1) must preempt stream 1 (depth 3) for the first two
    // frames (1->2, 2->3), then tie at depth 3 and alternate with stream 1.
    EXPECT_EQ(order[0], 2u);
    EXPECT_EQ(order[1], 2u);
    EXPECT_NE(order[2], order[3]);

    // A legacy 2-byte Credit clears peer depths and falls back to round-robin.
    const uint8_t legacy_payload[2] = {0, 0};
    frame::View legacy_view{};
    legacy_view.kind    = frame::Kind::Credit;
    legacy_view.b3      = 8;
    legacy_view.payload = {legacy_payload, sizeof(legacy_payload)};
    remote::detail::applyCredit(tx_enc, legacy_view);

    dec.destroyStream(1);
    dec.destroyStream(2);
}

TEST(MuxRemote, Stage3ConcurrentI2sNonBlockingYieldsWhenDmaFull)
{
    class SimulatedFullDmaI2SBus final : public RecordingI2SBus {
    public:
        explicit SimulatedFullDmaI2SBus(size_t max_write) : RecordingI2SBus{max_write}
        {
        }

        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            if (!context.config.write_timeout.forever() && context.config.write_timeout.microseconds() == 0) {
                ++non_blocking_calls;
                // Simulate DMA full (0 bytes accepted + TIMEOUT_ERROR) on every
                // other non-blocking poll to exercise yield-without-stalling.
                if ((non_blocking_calls % 2u) == 1u) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
            }
            return RecordingI2SBus::writeBackend(context, src, len);
        }

        size_t non_blocking_calls = 0;
    };

    class GatedSPIBus final : public PacedSPIBus {
    public:
        bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
        {
            if (release_dma.load(std::memory_order_acquire)) {
                hold_dma = false;
            }
            const bool busy = PacedSPIBus::transferBusyBackend(context);
            if (hold_dma && busy) {
                dma_held.store(true, std::memory_order_release);
            }
            return busy;
        }

        std::atomic<bool> dma_held{false};
        std::atomic<bool> release_dma{false};
    };

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    GatedSPIBus spi_dev;
    spi::MasterAccessConfig spi_cfg{};
    spi::MasterAccessor spi_acc{spi_dev, spi_cfg};
    ASSERT_TRUE(server.registerSPI(0, spi_acc).has_value());

    SimulatedFullDmaI2SBus i2s_dev{64};
    i2s::AccessConfig i2s_cfg{};
    i2s_cfg.sample_rate_hz  = 16000;
    i2s_cfg.bits_per_sample = 16;
    i2s_cfg.channels        = 1;
    i2s_cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::Accessor i2s_acc{i2s_dev, i2s_cfg};
    auto i2s_rx_cfg         = i2s_cfg;
    i2s_rx_cfg.read_timeout = bus::WaitFor::ms(731);
    ASSERT_TRUE(server.registerI2S(0, i2s_acc).has_value());

    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(2, 8).has_value());

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    spi::Bus_remote rspi{session, 0};
    spi::MasterAccessor rspi_acc{rspi, spi_cfg};
    i2s::Bus_remote ri2s{session, 0};
    i2s::TxAccessor ri2s_acc{ri2s, i2s_cfg};

    const uint8_t prime_spi[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    const uint8_t prime_i2s[4] = {0x11, 0x22, 0x33, 0x44};
    ASSERT_TRUE(rspi_acc.write(prime_spi, sizeof(prime_spi)).has_value());
    ASSERT_TRUE(ri2s_acc.write(prime_i2s, sizeof(prime_i2s)).has_value());
    spi_dev.tx_bytes.clear();
    i2s_dev.bytes.clear();
    spi_dev.hold_dma = true;

    constexpr size_t kStreamBytes = 2048;
    std::vector<uint8_t> spi_payload(kStreamBytes);
    std::vector<uint8_t> i2s_payload(kStreamBytes);
    for (size_t i = 0; i < kStreamBytes; ++i) {
        spi_payload[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xFFu);
        i2s_payload[i] = static_cast<uint8_t>((i * 11u + 5u) & 0xFFu);
    }

    ASSERT_TRUE(ri2s_acc.beginAccess(bus::WaitFor::ms(1000)).has_value());
    // Install the independent RX timeout after the host has configured the bus.
    ASSERT_TRUE(i2s_acc.rx().setConfig(i2s_rx_cfg).has_value());

    std::atomic<bool> spi_ok{false};
    std::atomic<bool> i2s_ok{false};
    error::error_t spi_err = error::error_t::OK;
    error::error_t i2s_err = error::error_t::OK;

    std::thread t_spi([&] {
        auto begun = rspi_acc.beginAccess(bus::WaitFor::ms(1000));
        if (!begun.has_value()) {
            spi_err = begun.error();
            return;
        }
        data::MemorySource src{spi_payload.data(), spi_payload.size()};
        auto r     = rspi_acc.transfer(spi::TransferDesc{}, &src, spi_payload.size(), nullptr, 0);
        auto ended = rspi_acc.endAccess();
        if (r.has_value() && ended.has_value()) {
            spi_ok.store(true, std::memory_order_release);
        } else {
            spi_err = !r.has_value() ? r.error() : ended.error();
        }
    });
    std::thread t_i2s([&] {
        // Wait until SPI stream is held active on the server so both streams
        // deterministically overlap (multiple_active == true).
        for (int i = 0; i < 500 && !spi_dev.dma_held.load(std::memory_order_acquire); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        auto r = ri2s_acc.write(i2s_payload.data(), i2s_payload.size());
        spi_dev.release_dma.store(true, std::memory_order_release);
        if (r.has_value() && r.value() == i2s_payload.size()) {
            i2s_ok.store(true, std::memory_order_release);
        } else if (!r.has_value()) {
            i2s_err = r.error();
        }
    });
    t_spi.join();
    t_i2s.join();
    ASSERT_TRUE(ri2s_acc.endAccess().has_value());

    EXPECT_TRUE(spi_ok.load()) << "spi_err=" << error::toString(spi_err);
    EXPECT_TRUE(i2s_ok.load()) << "i2s_err=" << error::toString(i2s_err);
    EXPECT_EQ(spi_dev.tx_bytes, spi_payload);
    EXPECT_EQ(i2s_dev.bytes, i2s_payload);
    EXPECT_GT(i2s_dev.non_blocking_calls, 0u);
    EXPECT_EQ(i2s_acc.getConfig().write_timeout.microseconds(), 500000u);
    EXPECT_EQ(i2s_acc.rx().getConfig().read_timeout, i2s_rx_cfg.read_timeout);
    EXPECT_FALSE(server.hasPendingStreams());
    handler.stopWorkers();
}

TEST(RemoteServerWorkerPool, MultiWorkerBurstAndRestartReuse)
{
    struct Ctx {
        std::atomic<size_t> ran{0};
        std::atomic<uint8_t> worker_mask{0};
        std::atomic<uint8_t> barrier_count{0};
        std::atomic<bool> use_barrier{true};
    } ctx;

    auto execute = [](void* raw, uint8_t worker_idx, const remote::RemoteServerWorkerPool::WorkItem& work,
                      remote::RemoteServerWorkerPool::DoneItem& done) {
        auto* c = static_cast<Ctx*>(raw);
        c->worker_mask.fetch_or(static_cast<uint8_t>(1u << worker_idx), std::memory_order_acq_rel);
        if (c->use_barrier.load(std::memory_order_acquire) && work.seq <= 3) {
            c->barrier_count.fetch_add(1, std::memory_order_acq_rel);
            for (int w = 0; w < 1000 && c->barrier_count.load(std::memory_order_acquire) < 3; ++w) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        c->ran.fetch_add(1, std::memory_order_acq_rel);
        done.status   = error::error_t::OK;
        done.resp_len = work.payload_len;
        if (work.payload_len > 0) {
            ::memcpy(done.resp, work.payload, work.payload_len);
        }
    };

    remote::RemoteServerWorkerPool pool;
    // Argument validation fences.
    EXPECT_EQ(pool.start(0, execute, &ctx).error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(pool.start(remote::RemoteServerWorkerPool::kMaxWorkers + 1, execute, &ctx).error(),
              error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(pool.start(1, nullptr, &ctx).error(), error::error_t::INVALID_ARGUMENT);

    ASSERT_TRUE(pool.start(3, execute, &ctx).has_value());

    constexpr size_t kBurst = 12;
    for (size_t i = 0; i < kBurst; ++i) {
        remote::RemoteServerWorkerPool::WorkItem item{};
        item.epoch          = 1;
        item.seq            = static_cast<uint8_t>(i + 1);
        item.wants_response = true;
        item.payload[0]     = static_cast<uint8_t>(0xA0u + i);
        item.payload_len    = 1;
        ASSERT_TRUE(pool.enqueue(item).has_value());
    }

    bool seen[kBurst]{};
    size_t popped = 0;
    for (int wait = 0; wait < 2000 && popped < kBurst; ++wait) {
        remote::RemoteServerWorkerPool::DoneItem done{};
        while (pool.popDone(done)) {
            EXPECT_EQ(done.status, error::error_t::OK);
            EXPECT_EQ(done.epoch, 1u);
            ASSERT_EQ(done.resp_len, 1u);
            ASSERT_GE(done.seq, 1u);
            ASSERT_LE(done.seq, kBurst);
            const size_t idx = done.seq - 1;
            EXPECT_FALSE(seen[idx]);
            seen[idx] = true;
            EXPECT_EQ(done.resp[0], static_cast<uint8_t>(0xA0u + idx));
            ++popped;
        }
        if (popped < kBurst) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    EXPECT_EQ(popped, kBurst);
    EXPECT_EQ(ctx.ran.load(std::memory_order_acquire), kBurst);
    EXPECT_EQ(ctx.worker_mask.load(std::memory_order_acquire), 0x07u);
    EXPECT_EQ(ctx.barrier_count.load(std::memory_order_acquire), 3u);

    pool.stop();
    EXPECT_FALSE(pool.running());

    // Restart with 1 worker and exercise repeated idle -> claimIdleWorkerLocked -> notify cycles
    // plus zero-payload boundary (payload_len == 0).
    ctx.use_barrier.store(false, std::memory_order_release);
    ctx.ran.store(0, std::memory_order_release);
    ASSERT_TRUE(pool.start(1, execute, &ctx).has_value());
    for (size_t i = 0; i < 10; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        remote::RemoteServerWorkerPool::WorkItem item{};
        item.epoch          = 2;
        item.seq            = static_cast<uint8_t>(i + 100);
        item.wants_response = true;
        item.payload_len    = 0;
        ASSERT_TRUE(pool.enqueue(item).has_value());
        remote::RemoteServerWorkerPool::DoneItem done{};
        bool got = false;
        for (int wait = 0; wait < 1000 && !got; ++wait) {
            got = pool.popDone(done);
            if (!got) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        ASSERT_TRUE(got);
        EXPECT_EQ(done.status, error::error_t::OK);
        EXPECT_EQ(done.epoch, 2u);
        EXPECT_EQ(done.seq, static_cast<uint8_t>(i + 100));
        EXPECT_EQ(done.resp_len, 0u);
    }
    EXPECT_EQ(ctx.ran.load(std::memory_order_acquire), 10u);

    // Enqueue work and stop immediately without draining first to verify stop() drains and joins.
    for (size_t i = 0; i < 4; ++i) {
        remote::RemoteServerWorkerPool::WorkItem item{};
        item.epoch          = 2;
        item.seq            = static_cast<uint8_t>(i + 200);
        item.wants_response = true;
        ASSERT_TRUE(pool.enqueue(item).has_value());
    }
    pool.stop();
    pool.stop();  // Idempotent stop.
    EXPECT_FALSE(pool.running());
    EXPECT_EQ(ctx.ran.load(std::memory_order_acquire), 14u);
}

// Same-key work runs strictly in enqueue order even with several
// workers, while other keys still progress beside a gated item.
TEST(RemoteServerWorkerPool, SameKeyWorkExecutesInEnqueueOrder)
{
    struct Ctx {
        std::mutex mu;
        std::vector<uint8_t> started;
        std::atomic<bool> first_started{false};
        std::atomic<bool> release_first{false};
        std::atomic<size_t> done{0};
    } ctx;
    remote::RemoteServerWorkerPool pool;
    auto execute = [](void* raw, uint8_t, const remote::RemoteServerWorkerPool::WorkItem& work,
                      remote::RemoteServerWorkerPool::DoneItem&) {
        auto* self = static_cast<Ctx*>(raw);
        {
            std::lock_guard<std::mutex> lk(self->mu);
            self->started.push_back(work.seq);
        }
        if (work.seq == 1) {
            self->first_started.store(true, std::memory_order_release);
            while (!self->release_first.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
        }
        self->done.fetch_add(1, std::memory_order_release);
    };
    if (!pool.start(2, execute, &ctx).has_value()) {
        GTEST_SKIP() << "worker pool unsupported on this runtime";
    }
    auto enqueue = [&](uint8_t seq, uint32_t key) {
        remote::RemoteServerWorkerPool::WorkItem item{};
        item.epoch          = 1;
        item.seq            = seq;
        item.wants_response = false;
        item.order_key      = key;
        ASSERT_TRUE(pool.enqueue(item).has_value());
    };
    enqueue(1, 1);
    enqueue(2, 1);
    enqueue(3, 2);
    enqueue(4, 1);
    for (int i = 0; i < 2000 && !ctx.first_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(ctx.first_started.load(std::memory_order_acquire));
    // The other key may proceed; the gated key's followers must not.
    for (int i = 0; i < 2000 && ctx.done.load(std::memory_order_acquire) < 1; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::vector<uint8_t> before_release;
    {
        std::lock_guard<std::mutex> lk(ctx.mu);
        before_release = ctx.started;
    }
    // Release before the checks: a failed ASSERT would leave the worker spinning.
    ctx.release_first.store(true, std::memory_order_release);
    // Items 1 and 3 have different keys and run on two workers, so either may
    // record its start first.
    std::sort(before_release.begin(), before_release.end());
    ASSERT_EQ(before_release, (std::vector<uint8_t>{1, 3}));
    for (int i = 0; i < 5000 && ctx.done.load(std::memory_order_acquire) < 4; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(ctx.done.load(std::memory_order_acquire), 4u);
    {
        std::lock_guard<std::mutex> lk(ctx.mu);
        ASSERT_EQ(ctx.started.size(), 4u);
        EXPECT_EQ(ctx.started[2], 2);
        EXPECT_EQ(ctx.started[3], 4);
    }
    pool.stop();
}

// I2C bus whose first transfer blocks until the test releases it, so a
// Hello can be interposed while worker work is outstanding.
struct GatedFirstI2cBus : public i2c::IBus {
    std::atomic<bool> first_started{false};
    std::atomic<bool> release_first{false};
    std::atomic<size_t> calls{0};
    std::atomic<size_t> completed{0};
    bus::BusCapabilities capabilities() const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .build();
    }
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context, const i2c::TransferDesc&,
                                   data::Source*, size_t tx_len, data::Sink*, size_t) override
    {
        const size_t call = calls.fetch_add(1, std::memory_order_acq_rel);
        if (call == 0) {
            first_started.store(true, std::memory_order_release);
            while (!release_first.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
        }
        _totals                = bus::TransferTotals{tx_len, 0};
        context.runtime.ending = bus::EndState::Released;
        completed.fetch_add(1, std::memory_order_release);
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return _totals;
    }
    bus::TransferTotals _totals{};
};

struct ReleaseGateOnExit {
    std::atomic<bool>& flag;
    ~ReleaseGateOnExit()
    {
        flag.store(true, std::memory_order_release);
    }
};

inline std::vector<uint8_t> makeI2cTxScript(uint8_t bus_id)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink script{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{script};
    const uint8_t tx[] = {0x51};

    EXPECT_TRUE(enc.transfer(bus_id, i2c::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    EXPECT_TRUE(enc.end().has_value());
    return {buf, buf + script.written()};
}

inline const CapturedMuxFrame* findFrame(const MuxFrameCapture& capture, frame::Kind kind, uint8_t seq)
{
    for (const auto& f : capture.frames) {
        if (f.kind == kind && f.seq == seq) {
            return &f;
        }
    }
    return nullptr;
}

inline void waitForCompleted(const std::atomic<size_t>& completed, size_t want)
{
    for (int i = 0; i < 2000 && completed.load(std::memory_order_acquire) < want; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GE(completed.load(std::memory_order_acquire), want);
}

TEST(MuxRemote, CreditUsesPenultimateSlotAndRetriesWhenBlocked)
{
    for (size_t free = 0; free <= 2; ++free) {
        SCOPED_TRACE(free);
        SessionPair pair;
        // Keep the advertised value constant as the output queue drains.
        mem::Allocator independent;
        data::MuxFrameDecoder receiver{independent};
        remote::detail::CreditNotifier notifier;
        MuxFrameCapture capture;
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
        const size_t used = data::BlockSource::kMaxBlocks - free;
        for (size_t i = 0; i < used; ++i) {
            auto queued = pair.enc_b.writeDelimiter();
            ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        }
        notifier.pump(pair.enc_b, receiver);
        EXPECT_EQ(pair.enc_b.output().blockCount(), used + (free == 2 ? 1u : 0u));
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        EXPECT_EQ(capture.frames.size(), free == 2 ? 1u : 0u);
        notifier.pump(pair.enc_b, receiver);
        notifier.pump(pair.enc_b, receiver);
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_EQ(capture.frames.size(), 1u);
        EXPECT_EQ(capture.frames.front().kind, frame::Kind::Credit);
    }
}

TEST(MuxRemote, BlockedStreamReplyDoesNotWaitForWorker)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    GatedFirstI2cBus device;
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    i2c::MasterAccessor accessor{device, cfg};
    EchoUARTBus uart_device;
    uart_device.rx_queue = {0x53};
    uart::AccessConfig uart_cfg{};
    uart_cfg.baud_rate          = 921600;
    uart_cfg.first_byte_timeout = bus::WaitFor::ms(100);
    uart::Accessor uart_accessor{uart_device, uart_cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    auto registered = server.registerI2C(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    registered = server.registerUART(0, uart_accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    auto started   = handler.startWorkers(1, 2);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    ReleaseGateOnExit release{device.release_first};

    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink script{buf, sizeof(buf)};
    bytecode::BytecodeEncoder encoder{script};
    auto encoded = encoder.streamTransfer(types::bus_kind_t::UART, 0, 2, 0, 1, {});
    if (encoded.has_value()) encoded = encoder.end();
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    auto sent = handleScript(handler, 7, {buf, script.written()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    for (size_t i = 3; i < data::BlockSource::kMaxBlocks; ++i) {
        auto queued = pair.enc_b.writeDelimiter();
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    }
    auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    ASSERT_EQ(uart_device.read_calls, 1u);
    ASSERT_TRUE(server.hasPendingStreams());

    const auto work = makeI2cTxScript(0);
    sent            = handleScript(handler, 0x83, {work.data(), work.size()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!device.first_started.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    ASSERT_TRUE(device.first_started.load());

    // Hold the worker inside the bus until all three polls return. The
    // deadline only breaks a deadlock if poll regresses to taking the lock.
    std::atomic<bool> finished{false};
    std::thread polling{[&] {
        for (size_t free : {2u, 1u, 0u}) {
            if (free != 2) {
                auto queued = pair.enc_b.writeDelimiter();
                EXPECT_TRUE(queued.has_value()) << error::toString(queued.error());
            }
            auto r = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
            EXPECT_TRUE(r.has_value()) << error::toString(r.error());
            EXPECT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - free);
            EXPECT_TRUE(server.hasPendingStreams());
        }
        finished.store(true);
    }};
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!finished.load() && std::chrono::steady_clock::now() < limit) std::this_thread::yield();
    EXPECT_TRUE(finished.load());
    device.release_first.store(true);
    polling.join();
    waitForCompleted(device.completed, 1);
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    EXPECT_FALSE(server.hasPendingStreams());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_NE(findFrame(capture, frame::Kind::Response, 7), nullptr);
}

TEST(MuxRemote, WorkerCompletionLeavesTwoControlSlots)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    GatedFirstI2cBus device;
    device.release_first.store(true);
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    i2c::MasterAccessor accessor{device, cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    auto registered = server.registerI2C(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    auto started   = handler.startWorkers(1, 3);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    const auto script = makeI2cTxScript(0);
    // The single worker must publish both completions before running the third request.
    for (uint8_t seq : {uint8_t{1}, uint8_t{2}, uint8_t{0x83}}) {
        auto sent = handleScript(handler, seq, {script.data(), script.size()}, pair.enc_b, pair.dec_b);
        ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    }
    waitForCompleted(device.completed, 3);
    for (size_t i = 3; i < data::BlockSource::kMaxBlocks; ++i) {
        auto queued = pair.enc_b.writeDelimiter();
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    }
    for (int i = 0; i < 3; ++i) {
        auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
        ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
        EXPECT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - 2);
        uint8_t seqs[2]{};
        ASSERT_EQ(handler.encodeActiveSeqs(seqs, 2), 1u);
        EXPECT_EQ(seqs[0], 2);
    }
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    EXPECT_NE(findFrame(capture, frame::Kind::Response, 1), nullptr);
    auto resumed = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    ASSERT_TRUE(resumed.has_value()) << error::toString(resumed.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 2u);
    EXPECT_NE(findFrame(capture, frame::Kind::Response, 2), nullptr);
    uint8_t seq;
    EXPECT_EQ(handler.encodeActiveSeqs(&seq, 1), 0u);
    handler.stopWorkers();
}

TEST(MuxRemote, HelloDeferredResetKeepsNewSessionWorkerResponse)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    GatedFirstI2cBus gated_bus;
    ReleaseGateOnExit release_on_exit{gated_bus.release_first};
    i2c::MasterAccessor dev_acc;
    ASSERT_TRUE(dev_acc.bind(gated_bus).has_value());
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    ASSERT_TRUE(dev_acc.setConfig(cfg).has_value());

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev_acc).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());

    const auto script = makeI2cTxScript(0);
    // Old session: worker transfer that stays outstanding.
    ASSERT_TRUE(handleScript(handler, 1, {script.data(), script.size()}, pair.enc_b, pair.dec_b).has_value());
    for (int i = 0; i < 2000 && !gated_bus.first_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(gated_bus.first_started.load(std::memory_order_acquire));

    // Reconnect while the old worker transfer is still running.
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 2, {}, pair.enc_b, pair.dec_b)
                    .has_value());

    // First request of the new session, before any poll serviced the handler.
    std::atomic<bool> new_req_ok{false};
    std::thread new_req{[&] {
        auto result = handleScript(handler, 3, {script.data(), script.size()}, pair.enc_b, pair.dec_b);
        new_req_ok.store(result.has_value(), std::memory_order_release);
    }};
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    gated_bus.release_first.store(true, std::memory_order_release);
    new_req.join();
    EXPECT_TRUE(new_req_ok.load(std::memory_order_acquire));
    waitForCompleted(gated_bus.completed, 2);

    const CapturedMuxFrame* new_response = nullptr;
    for (int i = 0; i < 500 && new_response == nullptr; ++i) {
        ASSERT_TRUE(remote::RemoteServerHandler::poll(&handler, pair.enc_b).has_value());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        new_response = findFrame(capture, frame::Kind::Response, 3);
        if (new_response == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    ASSERT_NE(new_response, nullptr) << "new session worker response was discarded by the deferred reset";
    auto status = remote::detail::decodeResponseStatus({new_response->payload.data(), new_response->payload.size()});
    EXPECT_TRUE(status.has_value()) << "err=" << error::toString(status.error());
    // The old epoch must not emit its response into the new session.
    EXPECT_EQ(findFrame(capture, frame::Kind::Response, 1), nullptr);
    EXPECT_NE(findFrame(capture, frame::Kind::HelloResp, 2), nullptr);
    handler.stopWorkers();
}

TEST(MuxRemote, HelloDeferredResetReleasesOldBusBeforeBusCreate)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    GatedFirstI2cBus gated_bus;
    ReleaseGateOnExit release_on_exit{gated_bus.release_first};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    remote::ServerPhysicalBusPool phys;
    remote::ServerBusPool pool;
    pool.server = &server;
    pool.phys   = &phys;
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    handler.pool   = &pool;
    server.setBusCreateHandler(&remote::ServerBusPool::handler, &pool);

    // Seed a dynamic bus owned by the old session (same pattern as the
    // stream reset test): pool slot + runner binding for bus_id 0.
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    auto& slot  = pool.i2c[0];
    slot.acc    = new (slot.acc_buf) i2c::MasterAccessor{gated_bus, cfg};
    slot.used   = true;
    ASSERT_TRUE(server.registerI2C(0, *slot.acc).has_value());
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());

    const auto script = makeI2cTxScript(0);
    ASSERT_TRUE(handleScript(handler, 1, {script.data(), script.size()}, pair.enc_b, pair.dec_b).has_value());
    for (int i = 0; i < 2000 && !gated_bus.first_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(gated_bus.first_started.load(std::memory_order_acquire));
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 2, {}, pair.enc_b, pair.dec_b)
                    .has_value());

    // New session re-creates the same bus_id. The old binding must be
    // released before this request runs, not by a later poll.
    uint8_t create_buf[remote::kMaxScriptSize];
    data::MemorySink create_script{create_buf, sizeof(create_buf)};
    bytecode::BytecodeEncoder create_enc{create_script};
    const uint8_t pins[] = {22, 0, 21, 0};  // scl=22, sda=21 (i16 LE each)
    ASSERT_TRUE(
        create_enc.busCreate(types::bus_kind_t::I2C, 0, bytecode::kDiscardStoreId, {pins, sizeof(pins)}).has_value());
    ASSERT_TRUE(create_enc.end().has_value());
    const std::vector<uint8_t> create_bytes{create_buf, create_buf + create_script.written()};

    std::atomic<bool> create_ok{false};
    std::thread create_req{[&] {
        auto result = handleScript(handler, 3, {create_bytes.data(), create_bytes.size()}, pair.enc_b, pair.dec_b);
        create_ok.store(result.has_value(), std::memory_order_release);
    }};
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    gated_bus.release_first.store(true, std::memory_order_release);
    create_req.join();
    EXPECT_TRUE(create_ok.load(std::memory_order_acquire));

    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    const auto* create_response = findFrame(capture, frame::Kind::Response, 3);
    ASSERT_NE(create_response, nullptr);
    auto status =
        remote::detail::decodeResponseStatus({create_response->payload.data(), create_response->payload.size()});
    EXPECT_TRUE(status.has_value()) << "err=" << error::toString(status.error());
    EXPECT_TRUE(remote::detail::RunnerAccess::hasBinding(server.runner(), types::bus_kind_t::I2C, 0));
    (void)handler.resetConnection();
    handler.stopWorkers();
}

// Instant I2C device for the silent-peer tests below.
struct InstantI2cBus : public i2c::IBus {
    bus::BusCapabilities capabilities() const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .build();
    }
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context, const i2c::TransferDesc&,
                                   data::Source*, size_t tx_len, data::Sink*, size_t rx_len) override
    {
        _totals                = bus::TransferTotals{tx_len, rx_len};
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return _totals;
    }
    bus::TransferTotals _totals{};
};

struct SilentPeerGate {
    remote::RemoteServerAdapter* adapter = nullptr;
    std::atomic<bool> silent{false};
    static void poll(void* ctx)
    {
        auto* gate = static_cast<SilentPeerGate*>(ctx);
        if (!gate->silent.load(std::memory_order_acquire)) {
            (void)gate->adapter->service();
        }
    }
};

// A 256-byte I2C write with the default (omitted) stall_limit takes the
// stream path with a huge wire-time estimate. When the peer goes silent
// mid-transfer, detection must still happen near the session
// response_timeout_ms (150 ms here), not on the wire estimate.
void runSilentPeerStreamCase(uint8_t inflight, bool prime_config)
{
    SessionPair pair;
    InstantI2cBus device;
    i2c::MasterAccessConfig dcfg{};
    dcfg.address = 0x48;
    dcfg.freq    = 100000;  // stall_limit stays omitted on purpose
    i2c::MasterAccessor dev{device, dcfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, inflight).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 150;
    session.setConfig(scfg);
    SilentPeerGate gate{&adapter};
    session.setPeerPoll(&SilentPeerGate::poll, &gate);

    ASSERT_TRUE(session.hello().has_value());
    ASSERT_TRUE(session.peerSupportsLiveness());
    ASSERT_EQ(session.peerMaxInflight(), inflight);

    i2c::Bus_remote rbus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessor racc{rbus, dcfg};
    if (prime_config) {
        const uint8_t one = 0x42;
        data::MemorySource prime_src{&one, 1};
        auto primed = transferI2cThroughAccessor(racc, i2c::TransferDesc{}, &prime_src, 1, nullptr, 0);
        ASSERT_TRUE(primed.has_value()) << "err=" << error::toString(primed.error());
    }

    std::array<uint8_t, 256> payload{};
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(i);
    }
    auto begun = racc.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());

    gate.silent.store(true, std::memory_order_release);
    std::atomic<bool> done{false};
    error::error_t transfer_error = error::error_t::OK;
    long long elapsed_ms          = -1;
    std::thread writer{[&] {
        data::MemorySource src{payload.data(), payload.size()};
        const auto t0 = std::chrono::steady_clock::now();
        auto r        = racc.transfer(i2c::TransferDesc{}, &src, payload.size(), nullptr, 0);
        elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        transfer_error = r.has_value() ? error::error_t::OK : r.error();
        done.store(true, std::memory_order_release);
    }};
    bool finished = false;
    for (int i = 0; i < 4000 && !finished; ++i) {
        finished = done.load(std::memory_order_acquire);
        if (!finished) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if (!finished) {
        // Unblock the stuck transfer so the failure stays a failure of this
        // test instead of a hang of the whole suite.
        gate.silent.store(false, std::memory_order_release);
        writer.join();
        (void)racc.endAccess();
        handler.stopWorkers();
        FAIL() << "silent peer was not detected within 4 s (session timeout is 150 ms)";
    }
    writer.join();
    gate.silent.store(false, std::memory_order_release);
    (void)racc.endAccess();
    handler.stopWorkers();

    EXPECT_EQ(transfer_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_GE(elapsed_ms, 100);
    EXPECT_LT(elapsed_ms, 3000) << "silence detection took " << elapsed_ms << " ms with a 150 ms session timeout";
}

TEST(MuxRemote, SilentPeerStreamWriteTimesOutNearSessionBoundExclusive)
{
    // inflight == 1 keeps the stream on the exclusive lease path.
    runSilentPeerStreamCase(1, false);
}

TEST(MuxRemote, SilentPeerStreamWriteTimesOutNearSessionBoundConcurrent)
{
    // inflight >= 2 plus a primed config cache selects the concurrent
    // stream path.
    runSilentPeerStreamCase(2, true);
}

inline std::vector<uint8_t> makeBeginEndScript(types::bus_kind_t kind, uint8_t bus_id, bool begin)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink script{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{script};
    result_t<void> encoded = {};
    EXPECT_TRUE(encoded.has_value());
    encoded = begin ? enc.busAccessBegin(kind, bus_id) : enc.busAccessEnd(kind, bus_id);
    EXPECT_TRUE(encoded.has_value());
    EXPECT_TRUE(enc.end().has_value());
    return {buf, buf + script.written()};
}

inline std::vector<uint8_t> makeTransferScript(types::bus_kind_t kind, uint8_t bus_id)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink script{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{script};

    result_t<void> encoded;
    if (kind == types::bus_kind_t::SPI) {
        encoded = enc.transfer(bus_id, spi::TransferDesc{}, {}, 0);
    } else {
        encoded = lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    EXPECT_TRUE(encoded.has_value());
    EXPECT_TRUE(enc.end().has_value());
    return {buf, buf + script.written()};
}

inline std::vector<uint8_t> makeSpiCommandListScript(uint8_t bus_id)
{
    uint8_t buf[remote::kMaxScriptSize];
    data::MemorySink script{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{script};
    const uint8_t entries[] = {1, 0x2A, 0};
    EXPECT_TRUE(enc.spiWriteCmdList(bus_id, 1, 0, true, {entries, sizeof(entries)}).has_value());
    EXPECT_TRUE(enc.end().has_value());
    return {buf, buf + script.written()};
}

// A script aimed at a different bus_id that resolves to the same physical
// bus as an open explicit transaction must not be dispatched to a worker:
// the worker would queue on the physical bus lock while the wire thread
// waits for outstanding work before it can run the End.
TEST(MuxRemote, SharedPhysicalBusOpenTransactionRoutesToWire)
{
    SessionPair pair;
    InstantI2cBus i2c_device;
    i2c::MasterAccessConfig icfg{};
    icfg.address = 0x48;
    icfg.freq    = 100000;
    i2c::MasterAccessor i2c_a{i2c_device, icfg};
    i2c::MasterAccessor i2c_b{i2c_device, icfg};
    PacedSPIBus spi_device;
    spi::MasterAccessConfig scfg{};
    spi::MasterAccessor spi_a{spi_device, scfg};
    spi::MasterAccessor spi_b{spi_device, scfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, i2c_a).has_value());
    ASSERT_TRUE(server.registerI2C(1, i2c_b).has_value());
    ASSERT_TRUE(server.registerSPI(0, spi_a).has_value());
    ASSERT_TRUE(server.registerSPI(1, spi_b).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(2, 4).has_value());

    auto run = [&](uint8_t seq, const std::vector<uint8_t>& script) {
        return handleScript(handler, seq, {script.data(), script.size()}, pair.enc_b, pair.dec_b);
    };

    // The two I2C ids share one physical bus (same device object), which
    // the sharing mask must reflect even though I2C has no explicit
    // protocol transaction to route on.
    EXPECT_NE(
        remote::detail::RunnerAccess::sharingSlotMask(server.runner(), types::bus_kind_t::I2C, 0) &
            (uint32_t{1} << remote::detail::RunnerAccess::findBindingSlot(server.runner(), types::bus_kind_t::I2C, 1)),
        0u);

    const auto spi_wait_other = makeTransferScript(types::bus_kind_t::SPI, 1);
    const auto spi_commands   = makeSpiCommandListScript(0);
    EXPECT_FALSE(server.shouldRunOnWireThread({spi_wait_other.data(), spi_wait_other.size()}));
    EXPECT_FALSE(server.shouldRunOnWireThread({spi_commands.data(), spi_commands.size()}));
    EXPECT_NE(server.scriptOrderKey({spi_commands.data(), spi_commands.size()}), 0u);
    ASSERT_TRUE(run(3, makeBeginEndScript(types::bus_kind_t::SPI, 0, true)).has_value());
    EXPECT_TRUE(server.shouldRunOnWireThread({spi_wait_other.data(), spi_wait_other.size()}))
        << "SPI transfer sharing the open transaction's physical bus must run on the wire thread";
    EXPECT_TRUE(server.shouldRunOnWireThread({spi_commands.data(), spi_commands.size()}))
        << "SPI command list inside an explicit Access must stay on the owning wire thread";
    ASSERT_TRUE(run(4, spi_commands).has_value());
    ASSERT_TRUE(run(5, makeBeginEndScript(types::bus_kind_t::SPI, 0, false)).has_value());
    EXPECT_EQ(spi_device.events, (std::vector<PacedSPIBus::Event>{PacedSPIBus::Event::Begin, PacedSPIBus::Event::Start,
                                                                  PacedSPIBus::Event::End}));
    handler.stopWorkers();
}

// With the encoder output already full, service() must drain it before
// the first poll so a poll-side frame write can succeed; otherwise the
// poll fails forever and drainTx is never reached.
TEST(MuxRemote, ServiceDrainsFullOutputBeforePolling)
{
    SessionPair pair;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    struct PollProbe {
        size_t tries = 0;
        size_t wrote = 0;
    } probe;
    adapter.setPollHandler(
        [](void* ctx, data::MuxFrameEncoder& enc) -> result_t<void> {
            auto* self = static_cast<PollProbe*>(ctx);
            ++self->tries;
            const uint8_t body = 0x5A;
            auto written       = enc.writeFrame(frame::Kind::Event, 9, {&body, 1});
            if (written.has_value()) {
                ++self->wrote;
            }
            return written;
        },
        &probe);

    // Fill every encoder output block without draining anything.
    std::array<uint8_t, frame::kMaxPayload> payload{};
    size_t filled = 0;
    for (;;) {
        auto written = pair.enc_b.writeFrame(frame::Kind::Response, 3, {payload.data(), payload.size()});
        if (!written.has_value()) {
            break;
        }
        ++filled;
        ASSERT_LT(filled, 1000u);
    }
    ASSERT_GT(filled, 0u);
    ASSERT_GE(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks - 1);

    auto serviced = adapter.service();
    ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
    EXPECT_GT(probe.wrote, 0u);
}

// An encoder with one output block free but no frame memory behind it,
// so its next writeFrame() fails. A queue with no free block no longer
// reaches the write at all (the request is held until a block frees up),
// and the default allocator never runs dry on a host: it falls back to
// the heap. This one has a pool and nothing else.
struct ExhaustedFrameMemory {
    mem::Allocator alloc{mem::FallbackOps{[](size_t, mem::usage_t) -> void* { return nullptr; }, [](void*) {}}};
    data::MuxFrameEncoder enc{alloc};
    std::vector<void*> held;

    explicit ExhaustedFrameMemory(bool exhaust_now = true)
    {
        if (exhaust_now) {
            fillTo(data::BlockSource::kMaxBlocks - 1);
            holdRemainingMemory();
        }
    }

    void fillTo(size_t blocks)
    {
        std::array<uint8_t, frame::kMaxPayload> payload{};
        while (enc.output().blockCount() < blocks) {
            auto written = enc.writeFrame(frame::Kind::Response, 3, {payload.data(), payload.size()});
            if (!written.has_value()) {
                ADD_FAILURE() << "filler: " << error::toString(written.error());
                break;
            }
        }
    }

    // Call with one output block free: the next writeFrame() then fails
    // for lack of memory, not for lack of a block.
    void holdRemainingMemory()
    {
        for (size_t i = 0; i < 4 * mem::Allocator::tempBlockCount(); ++i) {
            void* block = alloc.allocate(frame::kMaxFrameSize, mem::usage_t::Temp);
            if (block == nullptr) break;
            held.push_back(block);
        }
        EXPECT_EQ(enc.output().blockCount(), data::BlockSource::kMaxBlocks - 1);
        EXPECT_FALSE(enc.writeFrame(frame::Kind::Ping, 0, {}).has_value()) << "frame memory is not exhausted";
    }

    void release()
    {
        for (void* block : held) alloc.deallocate(block);
        held.clear();
    }

    ~ExhaustedFrameMemory()
    {
        release();
    }
};

// A synchronous response that cannot be written must still retire its
// active seq: keeping it registered would make every later Pong vouch
// for a request whose response will never arrive, so the host waits
// forever instead of observing the loss.
TEST(MuxRemote, FailedSyncResponseUnregistersActiveSeq)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    InstantI2cBus device;
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    i2c::MasterAccessor dev{device, cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;

    // Exhaust frame memory so the synchronous Response cannot be written.
    ExhaustedFrameMemory exhausted;
    const auto script = makeI2cTxScript(0);
    auto handled      = handleScript(handler, 1, {script.data(), script.size()}, exhausted.enc, pair.dec_b);
    ASSERT_FALSE(handled.has_value());
    EXPECT_EQ(handler.pendingIncomingCount(), 0u);
    exhausted.release();

    // Only the filler frames are on the wire; drain them (the wire FIFO
    // is smaller than the filled output, so pump until empty), then
    // Ping: the Pong must not list seq 1.
    for (int i = 0; i < 100 && exhausted.enc.output().blockCount() != 0; ++i) {
        pumpEncoderToDecoder(exhausted.enc, pair.wire_ba, pair.dec_a);
    }
    capture.frames.clear();
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::Ping, 7, {}, exhausted.enc, pair.dec_b)
                    .has_value());
    const CapturedMuxFrame* pong = nullptr;
    for (int i = 0; i < 100 && pong == nullptr; ++i) {
        pumpEncoderToDecoder(exhausted.enc, pair.wire_ba, pair.dec_a);
        pong = findFrame(capture, frame::Kind::Pong, 7);
    }
    ASSERT_NE(pong, nullptr);
    EXPECT_EQ(std::count(pong->payload.begin(), pong->payload.end(), uint8_t{1}), 0)
        << "seq of the failed response is still advertised as active";
}

// Under external poll the wire service pumps the decoder, so no
// decodeWire() call ever clears a latched handler error: adapter
// service() must surface and clear it, or every later frame is dropped.
TEST(MuxRemote, ExternalPollHandlerErrorSurfacesAndRecoversViaService)
{
    SessionPair pair;
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setExternalPoll(true);
    remote::RemoteWireService wire_service{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    lhal::v2::service::ServiceRunner runner;
    ASSERT_TRUE(runner.add(wire_service).has_value());
    const lhal::v2::service::ServiceContext ctx{0, 0};

    struct HandlerCtx {
        size_t calls = 0;
        bool fail    = true;
    } handler_ctx;
    adapter.setHandler(
        [](void* handler_arg, frame::Kind, uint8_t, data::ConstDataSpan, data::MuxFrameEncoder&,
           data::MuxFrameDecoder&) -> result_t<void> {
            auto* h = static_cast<HandlerCtx*>(handler_arg);
            ++h->calls;
            if (h->fail) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return {};
        },
        &handler_ctx);

    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 1, {}).has_value());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 2, {}).has_value());
    pair.pump();
    ASSERT_TRUE(runner.runOnce(ctx).has_value());
    EXPECT_EQ(handler_ctx.calls, 1u);  // second frame suppressed by the latched error

    auto surfaced = adapter.service();
    ASSERT_FALSE(surfaced.has_value());
    EXPECT_EQ(surfaced.error(), error::error_t::OUT_OF_RESOURCE);

    handler_ctx.fail = false;
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Request, 3, {}).has_value());
    pair.pump();
    ASSERT_TRUE(runner.runOnce(ctx).has_value());
    EXPECT_EQ(handler_ctx.calls, 2u) << "handler never recovered after the latched error";
    ASSERT_TRUE(runner.remove(wire_service).has_value());
}

// The periodic session poll must not take the exclusive lease with an
// unbounded wait: while concurrent RPCs are in flight that drains them
// all and blocks new concurrent leases behind the handle mutex (a
// convoy on every poll cycle). Polling skips a busy cycle instead.
TEST(MuxRemote, PollSessionSkipsWhileConcurrentLeaseHeld)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteBackend backend{session};
    struct State : remote::RemoteConnectionState {
        remote::RemoteSession& sess;
        remote::RemoteBackend& be;
        remote::Capabilities caps{};
        State(remote::RemoteSession& s, remote::RemoteBackend& b) : sess{s}, be{b}
        {
        }
        remote::RemoteSession& session() override
        {
            return sess;
        }
        std::shared_ptr<remote::RemoteSessionHandle> sessionHandle() override
        {
            return sess.sharedHandle();
        }
        remote::RemoteBackend& backend() override
        {
            return be;
        }
        const remote::Capabilities& capabilities() const override
        {
            return caps;
        }
    } state{session, backend};

    std::optional<remote::RemoteSessionHandle::ConcurrentLease> concurrent;
    concurrent.emplace(*session.sharedHandle());
    ASSERT_TRUE(static_cast<bool>(*concurrent));

    std::atomic<bool> returned{false};
    std::thread poller{[&] {
        auto polled = state.pollSession();
        EXPECT_TRUE(polled.has_value()) << error::toString(polled.error());
        returned.store(true, std::memory_order_release);
    }};
    bool prompt = false;
    for (int i = 0; i < 2000 && !prompt; ++i) {
        prompt = returned.load(std::memory_order_acquire);
        if (!prompt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if (!prompt) {
        // Release the lease so the blocked poll can finish, then fail.
        concurrent.reset();
        poller.join();
        FAIL() << "pollSession blocked behind a held ConcurrentLease";
    }
    poller.join();
}

TEST(MuxRemote, KeepaliveReportsClosedAfterHandleCloseDespiteInterval)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteBackend backend{session};
    struct KeepaliveState : remote::RemoteConnectionState {
        remote::RemoteSession& sess;
        remote::RemoteBackend& be;
        remote::Capabilities caps{};
        KeepaliveState(remote::RemoteSession& s, remote::RemoteBackend& b) : sess{s}, be{b}
        {
        }
        remote::RemoteSession& session() override
        {
            return sess;
        }
        std::shared_ptr<remote::RemoteSessionHandle> sessionHandle() override
        {
            return sess.sharedHandle();
        }
        remote::RemoteBackend& backend() override
        {
            return be;
        }
        const remote::Capabilities& capabilities() const override
        {
            return caps;
        }
    } state{session, backend};

    remote::PumpConfig cfg{};
    cfg.keepalive             = true;
    cfg.keepalive_interval_ms = 60000;
    // The first call records the keepalive timestamp under the lease;
    // its ping result itself is not what this test exercises.
    (void)state.keepalive(cfg);

    ASSERT_TRUE(session.sharedHandle()->close().has_value());

    // The interval has not expired, but a closed session must surface
    // CLOSED instead of being hidden by the interval early-out.
    auto second = state.keepalive(cfg);
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), error::error_t::CLOSED);
}

TEST(MuxRemote, SessionLeaseSelfReentryFailsWithoutWaitingForTimeout)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    class EndingSPIBus : public PacedSPIBus {
    public:
        size_t end_calls = 0;
        result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
        {
            ++end_calls;
            return PacedSPIBus::endOperationBackend(context);
        }
    } device;
    spi::MasterAccessor device_accessor{device, spi::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerSPI(0, device_accessor).has_value());
    remote::RemoteServerHandler handler{};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    attachRealServer(session, adapter, handler, server);

    spi::Bus_remote host_bus{session, 0};
    auto host = std::make_unique<spi::MasterAccessor>(host_bus, spi::MasterAccessConfig{});
    ASSERT_TRUE(host->beginAccess(bus::WaitFor::ms(500)).has_value());
    auto handle = session.sharedHandle();
    remote::RemoteSessionHandle::Lease outer{*handle, 0};
    ASSERT_TRUE(static_cast<bool>(outer));

    const auto started = std::chrono::steady_clock::now();
    host.reset();
    const auto elapsed = std::chrono::steady_clock::now() - started;

    EXPECT_LT(elapsed, std::chrono::milliseconds(100));
    EXPECT_EQ(device.end_calls, 0u) << "peer transaction was unexpectedly released through a recursive lease";
}

// A Data frame corrupted on the wire is dropped by the decoder while
// the terminal Response still arrives and claims the full RX count.
// The transfer must fail instead of reporting success over a hole.
TEST(MuxRemote, CorruptedRxDataFrameFailsInsteadOfSilentSuccess)
{
    SessionPair pair;
    RecordingI2SBus device{64};
    device.read_available = 2048;
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.read_timeout    = bus::WaitFor::ms(500);
    i2s::Accessor device_accessor{device, cfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2S(0, device_accessor).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    bool corrupted = false;
    CorruptFirstLargeDataFrameSink corrupt_sink{pair.wire_ba.sink(), corrupted};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), corrupt_sink};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    session.setPeerPoll([](void* ctx) { (void)static_cast<remote::RemoteServerAdapter*>(ctx)->service(); }, &adapter);
    ASSERT_TRUE(session.hello().has_value());

    i2s::Bus_remote rbus{session, 0};
    i2s::Accessor accessor{rbus, cfg};
    std::array<uint8_t, 2048> rx{};
    auto read = accessor.rx().read(rx.data(), rx.size());
    EXPECT_TRUE(corrupted) << "test never corrupted a frame in flight";
    ASSERT_FALSE(read.has_value()) << "corrupted RX stream reported success";
    EXPECT_EQ(read.error(), error::error_t::PROTOCOL_ERROR) << "err=" << error::toString(read.error());
}

TEST(MuxRemote, CorruptedCombinedRxStillAdvancesPeerConfirmedTx)
{
    SessionPair pair;
    EchoUARTBus device;
    uart::AccessConfig cfg{};
    cfg.baud_rate          = 921600;
    cfg.first_byte_timeout = bus::WaitFor::ms(500);
    cfg.inter_byte_timeout = bus::WaitFor::ms(20);
    cfg.write_timeout      = bus::WaitFor::ms(500);
    uart::Accessor device_accessor{device, cfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerUART(0, device_accessor).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;

    bool corrupted = false;
    CorruptFirstLargeDataFrameSink corrupt_sink{pair.wire_ba.sink(), corrupted};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), corrupt_sink};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    session.setPeerPoll([](void* ctx) { (void)static_cast<remote::RemoteServerAdapter*>(ctx)->service(); }, &adapter);
    ASSERT_TRUE(session.hello().has_value());

    uart::Bus_remote remote_bus{session, 0, uart::IBusConfig{}};
    uart::Accessor accessor{remote_bus, cfg};
    std::array<uint8_t, 512> tx{};
    std::array<uint8_t, 512> rx{};
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>(i);
    data::MemorySource src{tx.data(), tx.size()};
    data::MemorySink dst{rx.data(), rx.size()};

    auto transferred = accessor.transfer(src, tx.size(), dst, rx.size());
    EXPECT_TRUE(corrupted) << "test never corrupted a frame in flight";
    ASSERT_FALSE(transferred.has_value());
    EXPECT_EQ(transferred.error(), error::error_t::PROTOCOL_ERROR) << "err=" << error::toString(transferred.error());
    EXPECT_TRUE(src.eof());
}

// A worker's implicit SPI begin that ends Stuck latches recovery-pending
// on its borrowed binding copy. The flag must return to the primary
// runner, or the later explicit End refuses recovery as INVALID_STATE.
TEST(MuxRemote, WorkerImplicitBeginStuckKeepsRecoveryForExplicitEnd)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    PacedSPIBus device;
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor dev{device, cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerSPI(0, dev).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());

    auto run = [&](uint8_t seq, const std::vector<uint8_t>& script) {
        return handleScript(handler, seq, {script.data(), script.size()}, pair.enc_b, pair.dec_b);
    };
    auto wait_response = [&](uint8_t seq) -> const CapturedMuxFrame* {
        for (int i = 0; i < 2000; ++i) {
            (void)remote::RemoteServerHandler::poll(&handler, pair.enc_b);
            pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
            if (const auto* frame = findFrame(capture, frame::Kind::Response, seq)) {
                return frame;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return nullptr;
    };

    // Worker transfer whose implicit begin fails with a Stuck ending.
    device.begin_error = error::error_t::IO_ERROR;
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script_sink{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script_sink};

    const uint8_t tx[] = {0x42};
    ASSERT_TRUE(enc.transfer(0, spi::TransferDesc{}, {tx, sizeof(tx)}, 0, remote::kDefaultStoreId).has_value());
    ASSERT_TRUE(enc.end().has_value());
    const std::vector<uint8_t> transfer_script{script_buf, script_buf + script_sink.written()};
    ASSERT_TRUE(run(5, transfer_script).has_value());
    ASSERT_NE(wait_response(5), nullptr);

    // The device would recover now; the explicit End must reach recovery
    // instead of being refused for a depth it never saw.
    device.begin_error = error::error_t::OK;
    device.end_stuck   = false;
    capture.frames.clear();
    ASSERT_TRUE(run(6, makeBeginEndScript(types::bus_kind_t::SPI, 0, false)).has_value());
    const auto* end_response = wait_response(6);
    ASSERT_NE(end_response, nullptr);
    auto status = remote::detail::decodeResponseStatus({end_response->payload.data(), end_response->payload.size()});
    EXPECT_TRUE(status.has_value()) << "err=" << error::toString(status.error());
    EXPECT_GE(device.recoveries, 1u);
    handler.stopWorkers();
}

// A Control error frame for a different seq arriving in the same pump
// batch must not rewrite the error of the request being awaited.
TEST(MuxRemote, ForeignSeqControlDoesNotOverwriteAwaitedError)
{
    SessionPair pair;
    MuxFrameCapture peer_capture;
    pair.dec_b.setFrameHandler(&MuxFrameCapture::onFrame, &peer_capture);
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 2000;
    session.setConfig(scfg);

    struct PeerCtx {
        SessionPair* pair;
        MuxFrameCapture* capture;
        bool answered = false;
    } peer{&pair, &peer_capture};
    session.setPeerPoll(
        [](void* ctx) {
            auto* self = static_cast<PeerCtx*>(ctx);
            pumpEncoderToDecoder(self->pair->enc_a, self->pair->wire_ab, self->pair->dec_b);
            if (self->answered) {
                return;
            }
            for (const auto& frame : self->capture->frames) {
                if (frame.kind != frame::Kind::Request) {
                    continue;
                }
                self->answered       = true;
                const int8_t wanted  = static_cast<int8_t>(error::error_t::PROTOCOL_ERROR);
                const int8_t foreign = static_cast<int8_t>(error::error_t::IO_ERROR);
                (void)self->pair->enc_b.writeFrame(frame::Kind::Control, frame.seq,
                                                   {reinterpret_cast<const uint8_t*>(&wanted), 1});
                (void)self->pair->enc_b.writeFrame(frame::Kind::Control, static_cast<uint8_t>(frame.seq ^ 0x55),
                                                   {reinterpret_cast<const uint8_t*>(&foreign), 1});
                pumpValue(self->pair->enc_b);
                SessionPair::transfer(self->pair->enc_b.output(), self->pair->wire_ba.sink());
            }
        },
        &peer);

    const uint8_t script[] = {0x01};
    auto requested         = session.request({script, sizeof(script)});
    ASSERT_FALSE(requested.has_value());
    EXPECT_EQ(requested.error(), error::error_t::PROTOCOL_ERROR) << "err=" << error::toString(requested.error());
}

// When the terminal Control for a stream request was already observed,
// quarantining its stream id is pointless insurance: the FIFO wire
// guarantees no Data for that id can still be in flight, so the id is
// reusable at once.
TEST(MuxRemote, TerminalSeenStreamSkipsQuarantine)
{
    SessionPair pair;
    MuxFrameCapture peer_capture;
    pair.dec_b.setFrameHandler(&MuxFrameCapture::onFrame, &peer_capture);
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 2000;
    session.setConfig(scfg);

    struct PeerCtx {
        SessionPair* pair;
        MuxFrameCapture* capture;
        bool answered = false;
    } peer{&pair, &peer_capture};
    session.setPeerPoll(
        [](void* ctx) {
            auto* self = static_cast<PeerCtx*>(ctx);
            pumpEncoderToDecoder(self->pair->enc_a, self->pair->wire_ab, self->pair->dec_b);
            if (self->answered) {
                return;
            }
            for (const auto& frame : self->capture->frames) {
                if (frame.kind != frame::Kind::Request) {
                    continue;
                }
                self->answered      = true;
                const int8_t wanted = static_cast<int8_t>(error::error_t::IO_ERROR);
                (void)self->pair->enc_b.writeFrame(frame::Kind::Control, frame.seq,
                                                   {reinterpret_cast<const uint8_t*>(&wanted), 1});
                pumpValue(self->pair->enc_b);
                SessionPair::transfer(self->pair->enc_b.output(), self->pair->wire_ba.sink());
            }
        },
        &peer);

    data::MemorySink rx_sink{nullptr, 0};
    const uint8_t stream_id = session.attachStream(nullptr, &rx_sink);
    ASSERT_NE(stream_id, 0xFF);
    const uint8_t script[] = {0x01};
    uint8_t seq            = 0;
    auto requested         = session.request({script, sizeof(script)}, &seq);
    ASSERT_FALSE(requested.has_value());
    EXPECT_EQ(requested.error(), error::error_t::IO_ERROR);

    session.quarantineStream(stream_id, seq);
    const uint8_t reused = session.attachStream(nullptr, &rx_sink);
    EXPECT_EQ(reused, stream_id) << "stream id stayed quarantined after its terminal frame was seen";
    session.detachStream(stream_id);
}

// A terminal remembered for an earlier exclusive request must not release a
// new stream request merely because the 7-bit sequence number was reused.
TEST(MuxRemote, PastExclusiveTerminalDoesNotReleaseCurrentStreamQuarantine)
{
    SessionPair pair;
    MuxFrameCapture peer_capture;
    pair.dec_b.setFrameHandler(&MuxFrameCapture::onFrame, &peer_capture);
    struct ToggleFailSink : data::Sink {
        data::Sink& inner;
        bool fail = false;
        explicit ToggleFailSink(data::Sink& sink) : inner{sink}
        {
        }
        result_t<data::DataSpan> reserve(size_t max_len) override
        {
            if (fail) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            return inner.reserve(max_len);
        }
        result_t<void> commit(size_t n) override
        {
            return inner.commit(n);
        }
        bool closed() const override
        {
            return inner.closed();
        }
    } wire_tx{pair.wire_ab.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), wire_tx};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 2000;
    session.setConfig(scfg);

    struct PeerCtx {
        SessionPair* pair;
        MuxFrameCapture* capture;
        bool answered = false;
    } peer{&pair, &peer_capture};
    session.setPeerPoll(
        [](void* ctx) {
            auto* self = static_cast<PeerCtx*>(ctx);
            pumpEncoderToDecoder(self->pair->enc_a, self->pair->wire_ab, self->pair->dec_b);
            if (self->answered) return;
            for (const auto& frame : self->capture->frames) {
                if (frame.kind != frame::Kind::Request) continue;
                self->answered      = true;
                const int8_t wanted = static_cast<int8_t>(error::error_t::IO_ERROR);
                (void)self->pair->enc_b.writeFrame(frame::Kind::Control, frame.seq,
                                                   {reinterpret_cast<const uint8_t*>(&wanted), 1});
                pumpValue(self->pair->enc_b);
                SessionPair::transfer(self->pair->enc_b.output(), self->pair->wire_ba.sink());
            }
        },
        &peer);

    const uint8_t script[] = {0x01};
    uint8_t old_seq        = 0;
    auto requested         = session.request({script, sizeof(script)}, &old_seq);
    ASSERT_FALSE(requested.has_value());
    EXPECT_EQ(requested.error(), error::error_t::IO_ERROR);

    const uint8_t no_response[] = {0x01};
    for (int i = 0; i < 127; ++i) {
        auto advanced = session.requestNoResponse({no_response, sizeof(no_response)});
        ASSERT_TRUE(advanced.has_value()) << "err=" << error::toString(advanced.error()) << " i=" << i;
    }
    uint8_t old_rx[4]{};
    data::MemorySink old_sink{old_rx, sizeof(old_rx)};
    uint8_t response[frame::kMaxPayload]{};
    uint8_t current_seq = 0xFF;
    bool enqueued       = false;
    wire_tx.fail        = true;
    auto current        = session.requestStreamConcurrent(&encodeEmptyConcurrentStream, nullptr, nullptr, &old_sink,
                                                          {response, sizeof(response)}, 100, &current_seq, &enqueued);
    ASSERT_FALSE(current.has_value());
    EXPECT_EQ(current.error(), error::error_t::IO_ERROR);
    EXPECT_TRUE(enqueued);
    EXPECT_EQ(current_seq, old_seq) << "sequence did not wrap onto the old exclusive request";
    wire_tx.fail = false;

    uint8_t current_rx[4]{};
    data::MemorySink current_sink{current_rx, sizeof(current_rx)};
    const uint8_t next_id = session.attachStream(nullptr, &current_sink);
    ASSERT_NE(next_id, 0xFF);
    EXPECT_NE(next_id, 0u) << "past terminal released the current stream quarantine";
    const uint8_t delayed[] = {0xA5};
    ASSERT_TRUE(pair.enc_b.writeFrame(frame::Kind::Data, 0, {delayed, sizeof(delayed)}).has_value());
    pair.pump();
    EXPECT_EQ(current_sink.written(), 0u) << "delayed Data from the old stream reached the new Sink";
    session.detachStream(next_id);
}

// Error-path sibling of the test above: processing itself fails and the
// error frame also cannot be written. The seq must still retire.
TEST(MuxRemote, FailedWriteErrorAlsoUnregistersActiveSeq)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    const auto script = makeI2cTxScript(0);

    // A handler without a server answers through writeError(). Control
    // run, with frame memory available: the Control frame arrives.
    {
        remote::RemoteServerHandler control{};
        auto handled = handleScript(control, 1, {script.data(), script.size()}, pair.enc_b, pair.dec_b);
        ASSERT_TRUE(handled.has_value()) << error::toString(handled.error());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_NE(findFrame(capture, frame::Kind::Control, 1), nullptr) << "this path does not reach writeError";
        capture.frames.clear();
    }

    // Now the same reply with no memory for its frame. The request is
    // held first (full queue), which is what registers its seq.
    remote::RemoteServerHandler handler{};
    ExhaustedFrameMemory exhausted{false};
    exhausted.fillTo(data::BlockSource::kMaxBlocks);
    auto handled = handleScript(handler, 1, {script.data(), script.size()}, exhausted.enc, pair.dec_b);
    ASSERT_TRUE(handled.has_value()) << error::toString(handled.error());
    ASSERT_EQ(handler.pendingIncomingCount(), 1u);
    uint8_t active[4]{};
    ASSERT_EQ(handler.encodeActiveSeqs(active, sizeof(active)), 1u);
    EXPECT_EQ(active[0], 1);

    pumpEncoderToDecoder(exhausted.enc, pair.wire_ba, pair.dec_a);
    ASSERT_LT(exhausted.enc.output().blockCount(), data::BlockSource::kMaxBlocks - 1);
    exhausted.fillTo(data::BlockSource::kMaxBlocks - 1);
    exhausted.holdRemainingMemory();
    auto polled = remote::RemoteServerHandler::poll(&handler, exhausted.enc);
    ASSERT_FALSE(polled.has_value()) << "the error report was written after all";
    EXPECT_EQ(handler.pendingIncomingCount(), 0u);
    EXPECT_EQ(handler.encodeActiveSeqs(active, sizeof(active)), 0u);
    exhausted.release();

    for (int i = 0; i < 100 && exhausted.enc.output().blockCount() != 0; ++i) {
        pumpEncoderToDecoder(exhausted.enc, pair.wire_ba, pair.dec_a);
    }
    capture.frames.clear();
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::Ping, 7, {}, exhausted.enc, pair.dec_b)
                    .has_value());
    const CapturedMuxFrame* pong = nullptr;
    for (int i = 0; i < 100 && pong == nullptr; ++i) {
        pumpEncoderToDecoder(exhausted.enc, pair.wire_ba, pair.dec_a);
        pong = findFrame(capture, frame::Kind::Pong, 7);
    }
    ASSERT_NE(pong, nullptr);
    EXPECT_EQ(std::count(pong->payload.begin(), pong->payload.end(), uint8_t{1}), 0)
        << "seq of the failed error report is still advertised as active";
    EXPECT_EQ(findFrame(capture, frame::Kind::Control, 1), nullptr);
}

// With workers running, a request held for an output block also holds
// the ones behind it, including work a worker could take at once: letting
// those through would reorder the host's requests.
TEST(MuxRemote, HeldRequestKeepsWorkerRequestsBehindIt)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    GatedFirstI2cBus device;
    device.release_first.store(true);
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x48;
    cfg.freq    = 100000;
    i2c::MasterAccessor accessor{device, cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    auto registered = server.registerI2C(0, accessor);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    auto started   = handler.startWorkers(1, 2);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());

    // Explicit Begin/End runs on the wire task and replies from there.
    const auto wire_script = [] {
        uint8_t buf[remote::kMaxScriptSize];
        data::MemorySink sink{buf, sizeof(buf)};
        bytecode::BytecodeEncoder encoder{sink};
        EXPECT_TRUE(encoder.busAccessBegin(types::bus_kind_t::I2C, 0).has_value());
        EXPECT_TRUE(encoder.busAccessEnd(types::bus_kind_t::I2C, 0).has_value());
        EXPECT_TRUE(encoder.end().has_value());
        return std::vector<uint8_t>{buf, buf + sink.written()};
    }();
    const auto worker_script = makeI2cTxScript(0);
    ASSERT_TRUE(server.shouldRunOnWireThread({wire_script.data(), wire_script.size()}));
    ASSERT_FALSE(server.shouldRunOnWireThread({worker_script.data(), worker_script.size()}));

    while (pair.enc_b.output().blockCount() < data::BlockSource::kMaxBlocks) {
        auto queued = pair.enc_b.writeDelimiter();
        ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
    }
    auto sent = handleScript(handler, 1, {wire_script.data(), wire_script.size()}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    ASSERT_EQ(handler.pendingIncomingCount(), 1u);
    for (uint8_t seq : {uint8_t{2}, uint8_t{0x83}}) {
        sent = handleScript(handler, seq, {worker_script.data(), worker_script.size()}, pair.enc_b, pair.dec_b);
        ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    }
    EXPECT_EQ(handler.pendingIncomingCount(), 3u);
    uint8_t seqs[8]{};
    ASSERT_EQ(handler.encodeActiveSeqs(seqs, sizeof(seqs)), 2u);
    EXPECT_EQ(seqs[0], 1);
    EXPECT_EQ(seqs[1], 2);
    // An overtaking worker item would start within this window.
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EXPECT_EQ(device.calls.load(), 0u) << "worker request overtook the held one";
    auto polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    EXPECT_EQ(handler.pendingIncomingCount(), 3u);
    EXPECT_EQ(device.calls.load(), 0u);

    for (int i = 0; i < 100 && pair.enc_b.output().blockCount() != 0; ++i) {
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    }
    polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    EXPECT_EQ(handler.pendingIncomingCount(), 0u);
    waitForCompleted(device.completed, 2);
    for (int i = 0; i < 500 && findFrame(capture, frame::Kind::Response, 2) == nullptr; ++i) {
        polled = remote::RemoteServerHandler::poll(&handler, pair.enc_b);
        ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        if (findFrame(capture, frame::Kind::Response, 2) == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    // The held wire request replied first, then the worker's.
    size_t first_reply  = capture.frames.size();
    size_t worker_reply = capture.frames.size();
    for (size_t i = 0; i < capture.frames.size(); ++i) {
        const auto& f = capture.frames[i];
        if (f.seq == 1 && (f.kind == frame::Kind::Response || f.kind == frame::Kind::Control) &&
            first_reply == capture.frames.size()) {
            first_reply = i;
        }
        if (f.seq == 2 && f.kind == frame::Kind::Response && worker_reply == capture.frames.size()) {
            worker_reply = i;
        }
    }
    ASSERT_LT(first_reply, capture.frames.size()) << "held request never replied";
    ASSERT_LT(worker_reply, capture.frames.size()) << "worker request never replied";
    EXPECT_LT(first_reply, worker_reply);
    EXPECT_EQ(device.calls.load(), 2u);
    uint8_t seq;
    EXPECT_EQ(handler.encodeActiveSeqs(&seq, 1), 0u);
    handler.stopWorkers();
}

// One accessor object must not be registered under two bus ids: the
// slots would share its config/access state while looking independent.
TEST(MuxRemote, SameAccessorCannotRegisterUnderTwoBusIds)
{
    InstantI2cBus device;
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor dev{device, cfg};
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, dev).has_value());
    auto again = server.registerI2C(1, dev);
    ASSERT_FALSE(again.has_value());
    EXPECT_EQ(again.error(), error::error_t::INVALID_STATE);
    // A distinct accessor over the same physical bus stays legal.
    i2c::MasterAccessor other{device, cfg};
    EXPECT_TRUE(server.registerI2C(1, other).has_value());
}

// Lifecycle operations are shared: a second task's operation (the
// opposite channel's end) must be admitted while the first task's I/O
// operation is still in flight, and Close must wait for both to drain
// instead of expiring against a mutex the first operation holds.
TEST(BusLifecycleGate, OppositeChannelOperationIsAdmittedDuringLongIo)
{
    remote::BusLifecycle lifecycle;
    std::atomic<bool> io_started{false};
    std::atomic<bool> release_io{false};
    std::atomic<bool> io_done{false};
    std::thread io{[&] {
        remote::BusLifecycle::Operation op{lifecycle};
        if (!op) {
            return;
        }
        io_started.store(true, std::memory_order_release);
        while (!release_io.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        io_done.store(true, std::memory_order_release);
    }};
    for (int i = 0; i < 2000 && !io_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(io_started.load(std::memory_order_acquire));

    const auto begin = std::chrono::steady_clock::now();
    {
        remote::BusLifecycle::Operation opposite{lifecycle, 1000};
        EXPECT_TRUE(static_cast<bool>(opposite)) << "err=" << error::toString(opposite.error());
    }
    EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count(),
              500);

    // Close drains: it must block until the I/O operation leaves, then commit.
    std::atomic<bool> closed{false};
    std::thread closer{[&] {
        remote::BusLifecycle::Close close{lifecycle, 5000};
        if (close) {
            EXPECT_TRUE(close.commit().has_value());
            closed.store(true, std::memory_order_release);
        }
    }};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_FALSE(closed.load(std::memory_order_acquire));
    release_io.store(true, std::memory_order_release);
    closer.join();
    io.join();
    EXPECT_TRUE(io_done.load(std::memory_order_acquire));
    EXPECT_TRUE(closed.load(std::memory_order_acquire));
    EXPECT_EQ(lifecycle.state(), remote::BusLifecycle::State::Closed);
}

// A normal (non-nonblocking) I2S chunk that fails after accepting part
// of its payload must still have that part in the totals the server
// reports, so the host does not resend bytes the device consumed.
TEST(MuxRemote, I2sStreamErrorChunkPartialsReachTotals)
{
    struct PartialFailI2SBus : RecordingI2SBus {
        using RecordingI2SBus::RecordingI2SBus;
        size_t calls = 0;
        result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Source* src,
                                      size_t len) override
        {
            ++calls;
            if (calls >= 2) {
                const size_t half = len / 2;
                if (src != nullptr && half != 0) {
                    (void)src->advance(half);
                }
                context.runtime.transfer_progress = half;
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return RecordingI2SBus::writeBackend(context, src, len);
        }
    } device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::TxAccessor device_accessor{device, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2S(0, device_accessor).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    i2s::Bus_remote rbus{session, 0};
    i2s::TxAccessor accessor{rbus, cfg};
    std::array<uint8_t, 1024> payload{};
    auto written = accessor.write(payload.data(), payload.size());
    EXPECT_FALSE(written.has_value());
    // More than the first backend call's 64 bytes: the failing chunk's
    // accepted partial must be included (pre-fix this reads exactly 64).
    EXPECT_GT(accessor.partialWriteAccepted(), 64u);
    handler.stopWorkers();
}

TEST(MuxRemote, I2sRxOnlyErrorChunkPartialsReachTotals)
{
    struct PartialFailI2SBus : RecordingI2SBus {
        using RecordingI2SBus::RecordingI2SBus;
        result_t<size_t> readBackend(bus::OperationContext<i2s::AccessConfig>& context, data::Sink* dst,
                                     size_t len) override
        {
            const size_t partial = std::min<size_t>(7, len);
            auto reserved        = dst->reserve(partial);
            if (!reserved.has_value()) return lhal::v2::make_unexpected(reserved.error());
            std::memset(reserved->data, 0x6A, reserved->size);
            auto committed = dst->commit(reserved->size);
            if (!committed.has_value()) return lhal::v2::make_unexpected(committed.error());
            context.runtime.transfer_progress = reserved->size;
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
    } device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    cfg.read_timeout    = bus::WaitFor::ms(500);
    i2s::RxAccessor device_accessor{device, cfg};

    SessionPair pair;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2S(0, device_accessor).has_value());
    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteSession::Config scfg{};
    scfg.response_timeout_ms = 5000;
    session.setConfig(scfg);
    attachRealServer(session, adapter, handler, server);
    ASSERT_TRUE(session.hello().has_value());

    i2s::Bus_remote remote_bus{session, 0};
    i2s::RxAccessor accessor{remote_bus, cfg};

    std::array<uint8_t, 32> bytes{};
    data::MemorySink sink{bytes.data(), bytes.size()};
    auto result = accessor.read(sink, bytes.size());

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::IO_ERROR);
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << "err=" << error::toString(status.error());
    EXPECT_EQ(status->totals.rx, 7u);
    EXPECT_EQ(sink.written(), 7u);
    EXPECT_EQ(bytes[0], 0x6A);
    EXPECT_EQ(bytes[6], 0x6A);
    handler.stopWorkers();
}

// Asking a TX-only I2S binding to receive is a runtime capability
// absence on this instance (UNSUPPORTED), not a build absence
// (NOT_IMPLEMENTED is reserved for "no implementation path in this
// build" per spec/design/errors.md).
TEST(MuxRemote, TxOnlyI2sBindingRejectsReadAsUnsupported)
{
    RecordingI2SBus device{64};
    i2s::AccessConfig cfg{};
    cfg.sample_rate_hz  = 16000;
    cfg.bits_per_sample = 16;
    cfg.channels        = 1;
    i2s::TxAccessor tx_only{device, cfg};
    bytecode::BytecodeRunner runner{memory::defaultAllocator()};
    ASSERT_TRUE(runner.registerI2S(0, tx_only).has_value());
    uint8_t dst_buf[8] = {};
    size_t actual_tx = 0, actual_rx = 0;
    auto r = remote::detail::RunnerAccess::streamTransferChunk(
        runner, types::bus_kind_t::I2S, 0, {}, {}, {dst_buf, sizeof(dst_buf)}, actual_tx, actual_rx, nullptr);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::UNSUPPORTED);
}

// While a Hello reset is deferred behind an active worker, an old-session
// stream remains active on the decoder. A held new-session TX request using
// the same stream ID must still keep its Data on the wire until the deferred
// reset destroys the old stream.
TEST(MuxRemote, DeferredHelloResetHoldsNewSessionStreamDataOverOldActiveStream)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);

    GatedFirstI2cBus i2c_device;
    i2c::MasterAccessConfig i2c_cfg{};
    i2c_cfg.address = 0x48;
    i2c_cfg.freq    = 100000;
    i2c::MasterAccessor i2c_acc{i2c_device, i2c_cfg};

    RecordingI2SBus i2s_device{64};
    i2s::AccessConfig i2s_cfg{};
    i2s_cfg.sample_rate_hz  = 16000;
    i2s_cfg.bits_per_sample = 16;
    i2s_cfg.channels        = 1;
    i2s_cfg.write_timeout   = bus::WaitFor::ms(500);
    i2s::TxAccessor i2s_acc{i2s_device, i2s_cfg};

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{{scratch, sizeof(scratch)}};
    ASSERT_TRUE(server.registerI2C(0, i2c_acc).has_value());
    ASSERT_TRUE(server.registerI2S(0, i2s_acc).has_value());

    remote::RemoteServerHandler handler{};
    handler.server = &server;
    ASSERT_TRUE(handler.startWorkers(1, 2).has_value());
    struct WorkerGuard {
        GatedFirstI2cBus& bus;
        remote::RemoteServerHandler& h;
        ~WorkerGuard()
        {
            bus.release_first.store(true, std::memory_order_release);
            h.stopWorkers();
        }
    } guard{i2c_device, handler};

    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

    // 1. Open an old-session I2S TX stream on stream_id 2 first (while no
    //    worker is blocking lockWireExclusive) so dec_b has it active.
    constexpr uint8_t kStreamId = 2;
    auto makeI2sTxStreamPayload = [](uint8_t sid, uint32_t tx_len) {
        uint8_t buf[remote::kMaxScriptSize];
        buf[0] = 0;
        data::MemorySink sink{buf + 1, sizeof(buf) - 1};
        bytecode::BytecodeEncoder enc{sink};
        EXPECT_TRUE(enc.streamTransfer(types::bus_kind_t::I2S, 0, sid, tx_len, 0, {}).has_value());
        EXPECT_TRUE(enc.end().has_value());
        return std::vector<uint8_t>{buf, buf + 1 + sink.written()};
    };
    const auto old_stream_req = makeI2sTxStreamPayload(kStreamId, 8);
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, 1,
                                                     {old_stream_req.data(), old_stream_req.size()}, pair.enc_b,
                                                     pair.dec_b)
                    .has_value());
    ASSERT_NE(pair.dec_b.source(kStreamId), nullptr);

    // 2. Occupy the worker so Hello defers resetSession().
    const auto worker_script = makeI2cTxScript(0);
    ASSERT_TRUE(
        handleScript(handler, 2, {worker_script.data(), worker_script.size()}, pair.enc_b, pair.dec_b).has_value());
    for (int i = 0; i < 500 && !i2c_device.first_started.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(i2c_device.first_started.load(std::memory_order_acquire));

    // 3. Fill output to 31 blocks and send HelloReq: handleHello() runs immediately,
    //    defers resetSession() behind the active worker, and fills the 32nd block.
    while (pair.enc_b.output().blockCount() + 1 < data::BlockSource::kMaxBlocks) {
        ASSERT_TRUE(pair.enc_b.writeDelimiter().has_value());
    }
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 3, {}, pair.enc_b, pair.dec_b)
                    .has_value());
    ASSERT_EQ(pair.enc_b.output().blockCount(), data::BlockSource::kMaxBlocks);
    ASSERT_NE(pair.dec_b.source(kStreamId), nullptr);

    // 4. Pipeline a new-session TX stream Request + Data on the same stream_id while
    //    the output is full and the Hello reset is still deferred.
    const auto new_stream_req    = makeI2sTxStreamPayload(kStreamId, 6);
    const uint8_t new_payload[6] = {'N', 'E', 'W', 'D', 'A', 'T'};
    ASSERT_TRUE(
        pair.enc_a.writeFrame(frame::Kind::Request, 4, {new_stream_req.data(), new_stream_req.size()}).has_value());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {new_payload, sizeof(new_payload)}).has_value());
    ASSERT_TRUE(pair.enc_a.pump().has_value());
    ASSERT_TRUE(remote::detail::drainToSink(pair.enc_a.output(), pair.wire_ab.sink()).has_value());

    // Pump decoder: Request is held, and Data must stay on the wire instead of
    // being absorbed by the old active stream.
    auto pumped = pair.dec_b.pump(pair.wire_ab.source());
    ASSERT_TRUE(pumped.has_value()) << error::toString(pumped.error());
    ASSERT_EQ(handler.pendingIncomingCount(), 1u);
    auto old_peek = pair.dec_b.source(kStreamId)->peek(1);
    ASSERT_TRUE(old_peek.has_value());
    EXPECT_EQ(old_peek->size, 0u) << "new-session Data was absorbed into the old active stream";

    // 5. Release the old worker, drain output, and service until the new TX finishes.
    i2c_device.release_first.store(true, std::memory_order_release);
    waitForCompleted(i2c_device.completed, 1);

    for (int i = 0; i < 200 && findFrame(capture, frame::Kind::Response, 4) == nullptr; ++i) {
        ASSERT_TRUE(adapter.service().has_value());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        if (findFrame(capture, frame::Kind::Response, 4) == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    ASSERT_NE(findFrame(capture, frame::Kind::Response, 4), nullptr) << "new-session TX stream never replied";
    EXPECT_EQ(i2s_device.bytes, (std::vector<uint8_t>{'N', 'E', 'W', 'D', 'A', 'T'}));
}

}  // namespace
