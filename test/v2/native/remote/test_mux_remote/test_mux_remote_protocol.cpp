// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"
#include <lhal/v2/hal/bytecode/bytecode_constexpr.hpp>

#include <algorithm>

using namespace test_mux_remote;

namespace {

struct CreditFlowPair {
    mem::Allocator alloc_a;
    mem::Allocator alloc_b;
    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc_a}, enc_b{alloc_b};
    data::MuxFrameDecoder dec_a{alloc_a}, dec_b{alloc_b};

    CreditFlowPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }
};

result_t<size_t> encodeEmptyAdmissionStream(void*, uint8_t, data::DataSpan out)
{
    data::MemorySink sink{out.data, out.size};
    bytecode::BytecodeEncoder encoder{sink};
    auto encoded = encoder.end();
    if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
    return sink.written();
}

TEST(MuxRemoteCreditFlow, SenderStopsAtCreditAndResumesAfterBlockConsumption)
{
    CreditFlowPair pair;
    constexpr size_t target_credit = 3;
    std::array<void*, mem::Allocator::tempBlockCount()> held{};
    for (size_t i = 0; i < mem::Allocator::tempBlockCount() - target_credit; ++i) {
        held[i] = pair.alloc_b.allocate(frame::kMaxFrameSize, mem::usage_t::Temp);
        ASSERT_NE(held[i], nullptr);
    }

    std::array<uint8_t, frame::kMaxDataPayload * 5> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{raw.data(), raw.size()};
    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value());
    EXPECT_TRUE(pair.enc_a.creditGated());
    EXPECT_EQ(pair.enc_a.remoteCredit(), target_credit);

    ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    // The three granted frames share one Temp run, so the queue depth is 1.
    EXPECT_EQ(rx_blocks->blockCount(), 1u);
    EXPECT_EQ(rx_blocks->totalBuffered(), target_credit * frame::kMaxDataPayload);
    EXPECT_FALSE(tx_src.eof());

    auto first = rx_src->peek(frame::kMaxDataPayload);
    ASSERT_TRUE(first.has_value());
    ASSERT_EQ(first.value().size, frame::kMaxDataPayload);
    ASSERT_TRUE(rx_src->advance(first.value().size).has_value());
    EXPECT_EQ(rx_blocks->blockCount(), 1u);
    EXPECT_EQ(rx_blocks->totalBuffered(), (target_credit - 1) * frame::kMaxDataPayload);

    while (rx_blocks->totalBuffered() > 0) {
        auto more = rx_src->peek(frame::kMaxDataPayload);
        ASSERT_TRUE(more.has_value()) << "err=" << error::toString(more.error());
        ASSERT_GT(more.value().size, 0u);
        ASSERT_TRUE(rx_src->advance(more.value().size).has_value());
    }
    EXPECT_EQ(rx_blocks->blockCount(), 0u);

    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    const size_t frames_left = raw.size() / frame::kMaxDataPayload - target_credit;
    EXPECT_EQ(rx_blocks->blockCount(), 1u);
    EXPECT_EQ(rx_blocks->totalBuffered(), frames_left * frame::kMaxDataPayload);
    EXPECT_TRUE(tx_src.eof());
    // The run grows one block per payload, so the pool block that no frame
    // needed is advertised again.
    const size_t run_blocks =
        (frames_left * frame::kMaxDataPayload + mem::Allocator::tempBlockSize() - 1) / mem::Allocator::tempBlockSize();
    EXPECT_EQ(pair.enc_a.remoteCredit(), target_credit - run_blocks);

    pair.enc_a.releaseAll();
    pair.dec_b.releaseAll();
    for (void* p : held) {
        if (p != nullptr) {
            pair.alloc_b.deallocate(p);
        }
    }
}

TEST(MuxRemoteCreditFlow, PayloadPackedIntoARunIsReadvertisedSoAnotherStreamCanSend)
{
    // Stream A's second short frame packs into A's run: no pool block is
    // taken or freed, yet the sender spent a credit on it. The receiver
    // must advertise again, or stream B waits for A to be read although a
    // pool block is free.
    CreditFlowPair pair;
    remote::detail::CreditNotifier credit_b;
    struct CreditHandler {
        static void onFrame(void* ctx, const frame::View& view)
        {
            if (view.kind == frame::Kind::Credit) {
                static_cast<data::MuxFrameEncoder*>(ctx)->updateRemoteCredit(view.b3);
            }
        }
    };
    pair.dec_a.setFrameHandler(&CreditHandler::onFrame, &pair.enc_a);

    std::vector<void*> held;
    while (pair.alloc_b.freeTempBlocks() > 2) {
        held.push_back(pair.alloc_b.allocate(1, mem::usage_t::Temp));
        ASSERT_NE(held.back(), nullptr);
    }
    auto* a_src = pair.dec_b.createBlockStream(0);
    auto* b_src = pair.dec_b.createBlockStream(1);
    ASSERT_NE(a_src, nullptr);
    ASSERT_NE(b_src, nullptr);
    auto* a_blocks = static_cast<data::BlockSource*>(a_src);

    auto advertise = [&]() {
        credit_b.pump(pair.enc_b, pair.dec_b);
        SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
        return pumpValue(pair.dec_a, pair.wire_ba.source());
    };
    const uint8_t payload[8]{1, 2, 3, 4, 5, 6, 7, 8};
    auto send = [&](uint8_t stream) {
        data::MemorySource tx{payload, sizeof(payload)};
        if (!pair.enc_a.attach(stream, tx)) return size_t{0};
        const size_t frames = pumpValue(pair.enc_a);
        pair.enc_a.detach(stream);
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        return frames == 0 ? 0 : pumpValue(pair.dec_b, pair.wire_ab.source());
    };

    ASSERT_EQ(advertise(), 1u);
    ASSERT_EQ(pair.enc_a.remoteCredit(), 2u);
    ASSERT_EQ(send(0), 1u);
    ASSERT_EQ(advertise(), 1u);
    ASSERT_EQ(pair.enc_a.remoteCredit(), 1u);

    ASSERT_EQ(send(0), 1u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_EQ(a_blocks->blockCount(), 1u);
    EXPECT_EQ(pair.alloc_b.freeTempBlocks(), 1u);
    EXPECT_EQ(advertise(), 1u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 1u);

    // A is never read, and B's first frame takes the free block.
    EXPECT_EQ(send(1), 1u);
    EXPECT_EQ(b_src->peek(16)->size, sizeof(payload));
    EXPECT_EQ(a_blocks->totalBuffered(), 2 * sizeof(payload));

    pair.enc_a.releaseAll();
    pair.enc_b.releaseAll();
    pair.dec_b.releaseAll();
    for (void* p : held) pair.alloc_b.deallocate(p);
}

TEST(MuxRemoteCreditFlow, DataForADirectSinkIsReadvertisedSoABlockStreamCanSend)
{
    // The sender spends its last credit on a frame for a direct Sink. That
    // frame takes no pool block, so the free count, the released runs and
    // the block-stream contents all stay as they were. The receiver must
    // still advertise again, or the block stream waits with a block free.
    CreditFlowPair pair;
    remote::detail::CreditNotifier credit_b;
    struct CreditHandler {
        static void onFrame(void* ctx, const frame::View& view)
        {
            if (view.kind == frame::Kind::Credit) {
                static_cast<data::MuxFrameEncoder*>(ctx)->updateRemoteCredit(view.b3);
            }
        }
    };
    pair.dec_a.setFrameHandler(&CreditHandler::onFrame, &pair.enc_a);

    std::vector<void*> held;
    while (pair.alloc_b.freeTempBlocks() > 1) {
        held.push_back(pair.alloc_b.allocate(1, mem::usage_t::Temp));
        ASSERT_NE(held.back(), nullptr);
    }
    auto* block_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(block_src, nullptr);
    uint8_t direct_buf[16]{};
    data::MemorySink direct{direct_buf, sizeof(direct_buf)};
    ASSERT_TRUE(pair.dec_b.setSink(1, direct));

    auto advertise = [&]() {
        credit_b.pump(pair.enc_b, pair.dec_b);
        SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
        return pumpValue(pair.dec_a, pair.wire_ba.source());
    };
    const uint8_t payload[8]{1, 2, 3, 4, 5, 6, 7, 8};
    auto send = [&](uint8_t stream) {
        data::MemorySource tx{payload, sizeof(payload)};
        if (!pair.enc_a.attach(stream, tx)) return size_t{0};
        const size_t frames = pumpValue(pair.enc_a);
        pair.enc_a.detach(stream);
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        return frames == 0 ? 0 : pumpValue(pair.dec_b, pair.wire_ab.source());
    };

    ASSERT_EQ(advertise(), 1u);
    ASSERT_EQ(pair.enc_a.remoteCredit(), 1u);

    ASSERT_EQ(send(1), 1u);
    EXPECT_EQ(::memcmp(direct_buf, payload, sizeof(payload)), 0);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_EQ(pair.alloc_b.freeTempBlocks(), 1u);
    EXPECT_EQ(advertise(), 1u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 1u);

    EXPECT_EQ(send(0), 1u);
    auto got = block_src->peek(16);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got.value().size, sizeof(payload));

    pair.enc_a.releaseAll();
    pair.enc_b.releaseAll();
    pair.dec_b.releaseAll();
    for (void* p : held) pair.alloc_b.deallocate(p);
}

TEST(MuxRemoteCreditFlow, CreditResentAfterTempReleaseEvenWhenAbsoluteValueIsUnchanged)
{
    CreditFlowPair pair;
    remote::detail::CreditNotifier credit_b;

    struct CreditHandler {
        static void onFrame(void* ctx, const frame::View& view)
        {
            if (view.kind == frame::Kind::Credit) {
                static_cast<data::MuxFrameEncoder*>(ctx)->updateRemoteCredit(view.b3);
            }
        }
    };
    pair.dec_a.setFrameHandler(&CreditHandler::onFrame, &pair.enc_a);

    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    credit_b.pump(pair.enc_b, pair.dec_b);
    SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
    EXPECT_EQ(pumpValue(pair.dec_a, pair.wire_ba.source()), 1u);
    ASSERT_TRUE(pair.enc_a.creditGated());
    const uint8_t advertised = pair.enc_a.remoteCredit();
    ASSERT_GT(advertised, 0u);

    constexpr size_t kCycles = 48;
    std::array<uint8_t, frame::kMaxDataPayload * kCycles> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }

    size_t consumed            = 0;
    size_t last_release_count  = pair.alloc_b.tempReleaseCount();
    size_t restored_credit_sum = 0;
    for (size_t cycle = 0; cycle < kCycles; ++cycle) {
        // Attach exactly one frame's worth per cycle: pump() batches until
        // its source runs dry, and this test needs the one-frame-per-cycle
        // cadence to sample the notifier when the absolute value recycles.
        data::MemorySource tx_src{raw.data() + cycle * frame::kMaxDataPayload, frame::kMaxDataPayload};
        ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
        ASSERT_EQ(pair.enc_a.remoteCredit(), advertised) << "cycle=" << cycle;
        EXPECT_EQ(pumpValue(pair.enc_a), 1u) << "cycle=" << cycle;
        SessionPair::transfer(pair.enc_a.output(), pair.wire_ab.sink());
        EXPECT_EQ(pumpValue(pair.dec_b, pair.wire_ab.source()), 1u) << "cycle=" << cycle;
        ASSERT_EQ(rx_blocks->blockCount(), 1u) << "cycle=" << cycle;

        auto p = rx_src->peek(frame::kMaxDataPayload);
        ASSERT_TRUE(p.has_value()) << "cycle=" << cycle;
        ASSERT_GT(p.value().size, 0u) << "cycle=" << cycle;
        consumed += p.value().size;
        ASSERT_TRUE(rx_src->advance(p.value().size).has_value()) << "cycle=" << cycle;
        ASSERT_EQ(rx_blocks->blockCount(), 0u) << "cycle=" << cycle;
        ASSERT_GT(pair.alloc_b.tempReleaseCount(), last_release_count) << "cycle=" << cycle;
        last_release_count = pair.alloc_b.tempReleaseCount();

        credit_b.pump(pair.enc_b, pair.dec_b);
        SessionPair::transfer(pair.enc_b.output(), pair.wire_ba.sink());
        EXPECT_EQ(pumpValue(pair.dec_a, pair.wire_ba.source()), 1u) << "cycle=" << cycle;
        EXPECT_EQ(pair.enc_a.remoteCredit(), advertised) << "cycle=" << cycle;
        restored_credit_sum += pair.enc_a.remoteCredit();
    }

    EXPECT_EQ(consumed, raw.size());
    EXPECT_EQ(restored_credit_sum, static_cast<size_t>(advertised) * kCycles);

    pair.enc_a.releaseAll();
    pair.enc_b.releaseAll();
    pair.dec_b.releaseAll();
}

// Regression: the advertised credit must not exceed the block-stream
// queue capacity (BlockSource::kMaxBlocks = 32, matching the default
// 32-block temp pool).
TEST(MuxRemoteCreditFlow, AdvertisedCreditCappedByBlockStreamSlots)
{
    CreditFlowPair pair;
    ASSERT_EQ(mem::Allocator::tempBlockCount(), data::BlockSource::kMaxBlocks);

    std::array<uint8_t, frame::kMaxDataPayload*(data::BlockSource::kMaxBlocks + 8)> raw{};
    for (size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{raw.data(), raw.size()};
    auto* rx_src = pair.dec_b.createBlockStream(0);
    ASSERT_NE(rx_src, nullptr);
    auto* rx_blocks = static_cast<data::BlockSource*>(rx_src);

    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value());
    EXPECT_TRUE(pair.enc_a.creditGated());
    EXPECT_EQ(pair.enc_a.remoteCredit(), data::BlockSource::kMaxBlocks);

    // Without consumption the receiver queues at most kMaxBlocks frames.
    ASSERT_TRUE(pair.enc_a.attach(0, tx_src));
    for (int i = 0; i < 24; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    const size_t bytes_per_run  = mem::Allocator::tempBlockSize() * data::BlockSource::kMaxRunBlocks;
    const size_t frames_per_run = bytes_per_run / frame::kMaxDataPayload;
    const size_t queued_frames  = data::BlockSource::kMaxBlocks;
    const size_t queued_runs    = (queued_frames + frames_per_run - 1) / frames_per_run;
    EXPECT_EQ(rx_blocks->blockCount(), queued_runs);
    EXPECT_EQ(rx_blocks->totalBuffered(), queued_frames * frame::kMaxDataPayload);
    EXPECT_EQ(pair.alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(pair.enc_a.remoteCredit(), 0u);
    EXPECT_FALSE(tx_src.eof());

    // Consuming everything recovers credit and lets the transfer finish.
    size_t consumed = 0;
    for (int i = 0; i < 200 && (consumed < raw.size() || !tx_src.eof()); ++i) {
        auto p = rx_src->peek(frame::kMaxDataPayload);
        if (p.has_value() && p.value().size > 0) {
            consumed += p.value().size;
            ASSERT_TRUE(rx_src->advance(p.value().size).has_value());
        }
        auto r = session.poll();
        ASSERT_TRUE(r.has_value());
    }
    EXPECT_EQ(consumed, raw.size());
    EXPECT_TRUE(tx_src.eof());

    pair.enc_a.releaseAll();
    pair.dec_b.releaseAll();
}

size_t g_credit_exhaust_fallback_allocs = 0;
size_t g_credit_exhaust_fallback_frees  = 0;

void* creditExhaustFallbackMalloc(size_t size, mem::usage_t)
{
    ++g_credit_exhaust_fallback_allocs;
    return std::malloc(size);
}

void creditExhaustFallbackFree(void* ptr)
{
    if (ptr != nullptr) {
        ++g_credit_exhaust_fallback_frees;
    }
    std::free(ptr);
}

TEST(MuxRemoteCreditFlow, Full32BlockStreamLetsOtherStreamWaitAndControlResponseFallbackToHeap)
{
    g_credit_exhaust_fallback_allocs = 0;
    g_credit_exhaust_fallback_frees  = 0;

    struct CheckReleased {
        ~CheckReleased()
        {
            EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);
        }
    } check_released;
    mem::Allocator alloc_a;
    mem::Allocator alloc_b{mem::FallbackOps{creditExhaustFallbackMalloc, creditExhaustFallbackFree}};
    ASSERT_EQ(data::BlockSource::kMaxBlocks, 32u);
    ASSERT_EQ(mem::Allocator::tempBlockCount(), data::BlockSource::kMaxBlocks);

    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
    wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    data::MuxFrameEncoder enc_a{alloc_a}, enc_b{alloc_b};
    data::MuxFrameDecoder dec_a{alloc_a}, dec_b{alloc_b};

    auto* rx_src_0 = dec_b.createBlockStream(0);
    auto* rx_src_1 = dec_b.createBlockStream(1);
    ASSERT_NE(rx_src_0, nullptr);
    ASSERT_NE(rx_src_1, nullptr);
    auto* rx_blocks_0 = static_cast<data::BlockSource*>(rx_src_0);
    auto* rx_blocks_1 = static_cast<data::BlockSource*>(rx_src_1);

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, remote::Server::Config{}, alloc_b};
    PatternI2CBus i2c_bus{0, remote::kMaxTransferRx};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c::MasterAccessConfig{}};
    auto reg = server.registerI2C(0, i2c_acc);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    remote::RemoteServerHandler handler;
    handler.server = &server;
    remote::RemoteSession session{enc_a, dec_a, wire_ba.source(), wire_ab.sink()};
    remote::RemoteServerAdapter adapter{enc_b, dec_b, wire_ab.source(), wire_ba.sink()};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    auto initial_poll = session.poll();
    ASSERT_TRUE(initial_poll.has_value()) << "err=" << error::toString(initial_poll.error());
    EXPECT_TRUE(enc_a.creditGated());
    EXPECT_EQ(enc_a.remoteCredit(), 32u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, 0u);

    // 1. Stream 0 consumes all 32 blocks of the 8 KiB temp pool.
    std::array<uint8_t, frame::kMaxDataPayload * data::BlockSource::kMaxBlocks> raw_0{};
    for (size_t i = 0; i < raw_0.size(); ++i) {
        raw_0[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src_0{raw_0.data(), raw_0.size()};
    ASSERT_TRUE(enc_a.attach(0, tx_src_0));
    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_TRUE(tx_src_0.eof());
    const size_t bytes_per_run  = mem::Allocator::tempBlockSize() * data::BlockSource::kMaxRunBlocks;
    const size_t frames_per_run = bytes_per_run / frame::kMaxDataPayload;
    const size_t queued_runs    = (data::BlockSource::kMaxBlocks + frames_per_run - 1) / frames_per_run;
    EXPECT_EQ(rx_blocks_0->blockCount(), queued_runs);
    EXPECT_EQ(rx_blocks_0->totalBuffered(), raw_0.size());
    EXPECT_EQ(alloc_b.usedBlocks(), 32u);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(enc_a.remoteCredit(), 0u);
    // Advertising Credit(0) while all 32 pool blocks were held used the heap fallback and freed it.
    EXPECT_GT(g_credit_exhaust_fallback_allocs, 0u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees);

    // 2. Another stream (stream 1) waits at credit 0 without advancing or using heap fallback.
    std::array<uint8_t, frame::kMaxDataPayload * 2> raw_1{};
    for (size_t i = 0; i < raw_1.size(); ++i) {
        raw_1[i] = static_cast<uint8_t>((0xA0 + i) & 0xFF);
    }
    data::MemorySource tx_src_1{raw_1.data(), raw_1.size()};
    ASSERT_TRUE(enc_a.attach(1, tx_src_1));
    const size_t fallback_before_wait = g_credit_exhaust_fallback_allocs;
    for (int i = 0; i < 4; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_EQ(enc_a.remoteCredit(), 0u);
    EXPECT_EQ(rx_blocks_1->blockCount(), 0u);
    EXPECT_FALSE(tx_src_1.eof());
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, fallback_before_wait);

    // 3. While all 32 pool blocks remain occupied by stream 0, control (Ping/Pong, Hello)
    // and request/response (including runner TempBuffer store) succeed via heap fallback.
    const size_t fallback_before_rpc = g_credit_exhaust_fallback_allocs;
    auto ping_res                    = session.ping();
    ASSERT_TRUE(ping_res.has_value()) << "err=" << error::toString(ping_res.error());

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script_sink{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder bc_enc{script_sink};
    const uint8_t i2c_tx[] = {0x11, 0x22};
    result_t<void> enc_r   = {};
    if (enc_r.has_value()) {
        enc_r = bc_enc.transfer(0, i2c::TransferDesc{}, {i2c_tx, sizeof(i2c_tx)}, 4, remote::kDefaultStoreId);
    }
    if (enc_r.has_value()) {
        enc_r = bc_enc.end();
    }
    ASSERT_TRUE(enc_r.has_value()) << "err=" << error::toString(enc_r.error());

    auto req_res = session.request({script_buf, script_sink.written()});
    ASSERT_TRUE(req_res.has_value()) << "err=" << error::toString(req_res.error());
    auto chk_res = session.checkResponse();
    ASSERT_TRUE(chk_res.has_value()) << "err=" << error::toString(chk_res.error());
    // One fallback allocation stays cached until the runner is destroyed.
    server.runner().clearStored();
    const auto before_reuse = g_credit_exhaust_fallback_allocs;
    auto rerun              = server.runner().run(data::ConstDataSpan{script_buf, script_sink.written()});
    ASSERT_TRUE(rerun.has_value()) << error::toString(rerun.error());
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, before_reuse);
    server.runner().clearStored();

    EXPECT_GT(g_credit_exhaust_fallback_allocs, fallback_before_rpc);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees + 1u);
    EXPECT_EQ(rx_blocks_0->blockCount(), queued_runs);
    EXPECT_EQ(alloc_b.freeTempBlocks(), 0u);
    EXPECT_EQ(rx_blocks_1->blockCount(), 0u);

    // 4. Releasing one full run restores its pool blocks and lets stream 1 complete.
    for (size_t i = 0; i < frames_per_run; ++i) {
        auto p = rx_src_0->peek(frame::kMaxDataPayload);
        ASSERT_TRUE(p.has_value()) << "err=" << error::toString(p.error());
        ASSERT_EQ(p.value().size, frame::kMaxDataPayload);
        ASSERT_TRUE(rx_src_0->advance(p.value().size).has_value());
    }
    EXPECT_EQ(rx_blocks_0->blockCount(), queued_runs - 1);
    EXPECT_EQ(alloc_b.freeTempBlocks(), frames_per_run);

    for (int i = 0; i < 8; ++i) {
        auto r = session.poll();
        ASSERT_TRUE(r.has_value()) << "err=" << error::toString(r.error());
    }
    EXPECT_TRUE(tx_src_1.eof());
    EXPECT_EQ(rx_blocks_1->blockCount(), 1u);
    EXPECT_EQ(rx_blocks_1->totalBuffered(), raw_1.size());
    // Stream 1's run holds only the blocks its two payloads need.
    const size_t freed_blocks = (frames_per_run * frame::kMaxDataPayload + mem::Allocator::tempBlockSize() - 1) /
                                mem::Allocator::tempBlockSize();
    const size_t stream1_blocks =
        (raw_1.size() + mem::Allocator::tempBlockSize() - 1) / mem::Allocator::tempBlockSize();
    EXPECT_EQ(alloc_b.usedBlocks(), 32u - freed_blocks + stream1_blocks);
    EXPECT_EQ(alloc_b.freeTempBlocks(), freed_blocks - stream1_blocks);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees + 1u);

    enc_a.releaseAll();
    enc_b.releaseAll();
    dec_a.releaseAll();
    dec_b.releaseAll();
    EXPECT_EQ(alloc_b.usedBlocks(), 0u);
    EXPECT_EQ(g_credit_exhaust_fallback_allocs, g_credit_exhaust_fallback_frees + 1u);
}

// ============================================================================
// E2E: Bus_remote stream transfer over virtual wire
//
// Server side uses a simple frame handler that processes Request frames
// by running the bytecode and pumping data streams manually. This avoids
// the complexity of RemoteServerAdapter and focuses on testing the
// attachStream + BusStreamTransfer data path.
// ============================================================================

struct E2EServer;

static E2EServer* g_active_e2e_server = nullptr;

struct E2EServer {
    data::MuxFrameEncoder* enc = nullptr;
    data::MuxFrameDecoder* dec = nullptr;
    PatternI2CBus i2c_bus{0, remote::kMaxTransferRx};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c::MasterAccessConfig{}};
    SplitRxSPIBus spi_bus{remote::kMaxTransferRx};
    spi::MasterAccessor spi_acc{spi_bus, spi::MasterAccessConfig{}};
    bytecode::BytecodeRunner runner;

    struct PendingTransfer {
        bool active           = false;
        uint8_t seq           = 0;
        error::error_t status = error::error_t::OK;
        remote::detail::RunnerAccess::StreamTransferDesc desc{};
        data::Source* rx_src = nullptr;
        size_t tx_consumed   = 0;
    };

    PendingTransfer pending;

    E2EServer(data::MuxFrameEncoder& e, data::MuxFrameDecoder& d) : enc{&e}, dec{&d}
    {
        g_active_e2e_server = this;
        (void)runner.registerI2C(0, i2c_acc);
        (void)runner.registerSPI(0, spi_acc);
        remote::detail::RunnerAccess::setStreamTransferHandler(runner, onStreamTransfer, this);

        dec->setFrameHandler(
            [](void* ctx, const frame::View& view) {
                auto* s = static_cast<E2EServer*>(ctx);
                if (view.kind == frame::Kind::Request) {
                    s->handleRequest(view.b3, view.payload);
                }
            },
            this);
    }

    ~E2EServer()
    {
        if (g_active_e2e_server == this) {
            g_active_e2e_server = nullptr;
        }
    }

    void handleRequest(uint8_t seq, data::ConstDataSpan payload)
    {
        result_t<size_t> status = lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        if (payload.size >= 1 && (payload.data[0] & 0xFEu) == 0) {
            size_t envelope_size = 1;
            bool envelope_valid  = true;
            remote::detail::RunnerAccess::setRequestWait(runner, bus::WaitForever{});
            if ((payload.data[0] & remote::kReqFlagHasWait) != 0) {
                if (payload.size >= 5) {
                    const uint32_t wait_us =
                        static_cast<uint32_t>(payload.data[1]) | (static_cast<uint32_t>(payload.data[2]) << 8) |
                        (static_cast<uint32_t>(payload.data[3]) << 16) | (static_cast<uint32_t>(payload.data[4]) << 24);
                    remote::detail::RunnerAccess::setRequestWait(runner, bus::WaitFor::us(wait_us));
                    envelope_size = 5;
                } else {
                    envelope_valid = false;
                }
            }
            if (envelope_valid && payload.size >= envelope_size) {
                status = runner.run({payload.data + envelope_size, payload.size - envelope_size});
            }
        }

        auto err = status.has_value() ? error::error_t::OK : status.error();
        if (pending.active) {
            pending.seq    = seq;
            pending.status = err;
            if (error::isError(err)) {
                completePending();
            }
            return;
        }
        writeResponse(seq, err);
    }

    void processPending()
    {
        if (!pending.active || error::isError(pending.status)) {
            return;
        }

        while (pending.tx_consumed < pending.desc.tx_len && pending.rx_src != nullptr) {
            const size_t remaining = static_cast<size_t>(pending.desc.tx_len) - pending.tx_consumed;
            auto p                 = pending.rx_src->peek(remaining);
            if (!p.has_value() || p.value().size == 0) {
                return;
            }

            const size_t n = p.value().size;
            writeEcho(p.value(), n);
            (void)pending.rx_src->advance(n);
            pending.tx_consumed += n;
        }

        if (pending.tx_consumed >= pending.desc.tx_len) {
            completePending();
        }
    }

    void writeResponse(uint8_t seq, error::error_t err)
    {
        // Mirror RemoteServerHandler: bit 7 of seq suppresses the Response.
        if ((seq & 0x80) != 0) {
            return;
        }
        uint8_t resp_buf[frame::kMaxPayload];
        data::MemorySink resp_sink(resp_buf, sizeof(resp_buf));
        (void)remote::detail::RunnerAccess::writeResponse(runner, resp_sink, err);
        (void)enc->writeFrame(frame::Kind::Response, seq, {resp_buf, resp_sink.written()});
    }

    void writeEcho(data::ConstDataSpan bytes, size_t n)
    {
        if (pending.desc.rx_len == 0) {
            return;
        }

        uint8_t echo[252];
        size_t echo_remaining =
            pending.desc.rx_len > pending.tx_consumed ? pending.desc.rx_len - pending.tx_consumed : 0;
        size_t echo_total  = n < echo_remaining ? n : echo_remaining;
        size_t echo_offset = 0;
        while (echo_offset < echo_total) {
            size_t echo_n = (echo_total - echo_offset) < sizeof(echo) ? (echo_total - echo_offset) : sizeof(echo);
            ::memcpy(echo, bytes.data + echo_offset, echo_n);
            for (size_t i = 0; i < echo_n; ++i) {
                echo[i] ^= 0xFF;
            }
            (void)enc->writeFrame(frame::Kind::Data, pending.desc.stream_id, {echo, echo_n});
            echo_offset += echo_n;
        }
    }

    void completePending()
    {
        if (!pending.active) {
            return;
        }
        dec->destroyStream(pending.desc.stream_id);
        writeResponse(pending.seq, pending.status);
        pending = PendingTransfer{};
    }

    static result_t<void> onStreamTransfer(void* ctx, const remote::detail::RunnerAccess::StreamTransferDesc& desc)
    {
        auto* s = static_cast<E2EServer*>(ctx);

        if (desc.tx_len > 0) {
            if (s->pending.active) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            auto* rx_src = s->dec->createStream(desc.stream_id, 4096);
            if (rx_src == nullptr) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            s->pending.active = true;
            s->pending.desc   = desc;
            s->pending.rx_src = rx_src;
            return {};
        }

        if (desc.rx_len > 0 && desc.tx_len == 0) {
            uint8_t fill[252];
            size_t remaining = desc.rx_len;
            uint8_t val      = 0x42;
            while (remaining > 0) {
                size_t chunk = remaining < sizeof(fill) ? remaining : sizeof(fill);
                ::memset(fill, val++, chunk);
                (void)s->enc->writeFrame(frame::Kind::Data, desc.stream_id, {fill, chunk});
                remaining -= chunk;
            }
        }

        return {};
    }
};

// E2E with two threads: client and server each pump their own encoder/decoder.

struct TwoThreadWire {
    mem::Allocator& alloc = mem::defaultAllocator();
    uint8_t wire_ab_buf[8192], wire_ba_buf[8192];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};
    std::atomic<bool> server_running{true};

    TwoThreadWire()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }

    void clientPump()
    {
        pumpValue(enc_a);
        SessionPair::transfer(enc_a.output(), wire_ab.sink());
        pumpValue(dec_a, wire_ba.source());
    }

    void serverPump()
    {
        pumpValue(enc_b);
        SessionPair::transfer(enc_b.output(), wire_ba.sink());
        pumpValue(dec_b, wire_ab.source());
        if (g_active_e2e_server != nullptr) {
            g_active_e2e_server->processPending();
        }
    }
};

static void runServerLoop(TwoThreadWire* w)
{
    while (w->server_running.load(std::memory_order_acquire)) {
        w->serverPump();
        std::this_thread::yield();
    }
}

TEST(E2EStreamTransfer, I2CWriteOnly)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0x10, 0x20, 0x30, 0x40, 0x50};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, sizeof(tx_data), nullptr, 0);
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
}

TEST(E2EStreamTransfer, OversizeAtomicTransferIsRejectedWithoutConsumingSource)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, 1000> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    uint8_t rx_buf[1]{};
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    // Combined write+read stays on the inline atomic path; oversized TX must be rejected without consuming Source.
    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), &rx_sink, sizeof(rx_buf));
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::UNSUPPORTED);
    EXPECT_FALSE(tx_src.eof());
    EXPECT_EQ(server.i2c_bus.transfer_calls, 0u);
}

// Regression: repeated small stream transfers on one session must not exhaust
// a peer resource — a leak per transfer cycle surfaces as a late TIMEOUT after
// ~100 cycles (observed on hardware at ~230 KB cumulative with 2 KiB writes).
TEST(E2EStreamTransfer, RepeatedTransfersSoakDoesNotWedge)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, 64> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};
    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    for (int cycle = 0; cycle < 100; ++cycle) {
        data::MemorySource tx_src{tx_data.data(), tx_data.size()};
        auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), nullptr, 0);
        if (!r.has_value()) {
            w.server_running.store(false, std::memory_order_release);
            srv.join();
            FAIL() << "transfer failed at cycle " << cycle << ": " << error::toString(r.error())
                   << " src_eof=" << tx_src.eof() << " credit_gated=" << w.enc_a.creditGated()
                   << " remote_credit=" << static_cast<int>(w.enc_a.remoteCredit());
        }
        EXPECT_TRUE(tx_src.eof()) << "cycle " << cycle;
    }
    w.server_running.store(false, std::memory_order_release);
    srv.join();
    EXPECT_EQ(server.i2c_bus.transfer_calls, 100u);
}

TEST(E2EStreamTransfer, I2CWriteReadEchoMatches)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0x10, 0x20, 0x30, 0x40, 0x50};
    uint8_t rx_buf[sizeof(tx_data)]{};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, sizeof(tx_data), &rx_sink, sizeof(rx_buf));
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(tx_data); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(i)) << "i=" << i;
    }
}

TEST(E2EStreamTransfer, I2CReadOnlyFillPattern)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    uint8_t rx_buf[200]{};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, nullptr, 0, &rx_sink, sizeof(rx_buf));
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(rx_buf); ++i) {
        const uint8_t expected = static_cast<uint8_t>(i);
        EXPECT_EQ(rx_buf[i], expected) << "i=" << i;
    }
}

TEST(E2EStreamTransfer, MaximumPracticalBidirectionalAtomicTransferStaysSingle)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    std::array<uint8_t, remote::kMaxAtomicI2CTxBase> tx_data;
    std::array<uint8_t, remote::kMaxTransferRx> rx_buf{};
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    data::MemorySink rx_sink{rx_buf.data(), rx_buf.size()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    auto r = transferI2cThroughAccessor(bus, cfg, desc, &tx_src, tx_data.size(), &rx_sink, rx_buf.size());
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), rx_buf.size());
    for (size_t i = 0; i < rx_buf.size(); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(i & 0xFF)) << "i=" << i;
    }
    EXPECT_EQ(server.i2c_bus.transfer_calls, 1u);
}

TEST(E2EStreamTransfer, SPIFullDuplexEchoMatches)
{
    TwoThreadWire w;
    E2EServer server{w.enc_b, w.dec_b};
    std::thread srv{runServerLoop, &w};

    remote::RemoteSession session{w.enc_a, w.dec_a, w.wire_ba.source(), w.wire_ab.sink()};
    session.setPeerPoll([](void* ctx) { static_cast<TwoThreadWire*>(ctx)->clientPump(); }, &w);

    const uint8_t tx_data[] = {0xA5, 0x5A, 0x00, 0xFF, 0x11, 0x22, 0x33, 0x44,
                               0x55, 0x66, 0x77, 0x88, 0x99, 0xAB, 0xCD, 0xEF};
    uint8_t rx_buf[sizeof(tx_data)]{};
    data::MemorySource tx_src{tx_data, sizeof(tx_data)};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    spi::Bus_remote bus{session, 0};

    spi::MasterAccessConfig cfg{};
    spi::TransferDesc desc;
    spi::MasterAccessor accessor{bus, cfg};
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    auto r     = accessor.transfer(desc, &tx_src, sizeof(tx_data), &rx_sink, sizeof(rx_buf));
    auto ended = accessor.endAccess();
    w.server_running.store(false, std::memory_order_release);
    srv.join();

    ASSERT_TRUE(r.has_value()) << "transfer failed: " << error::toString(r.error());
    ASSERT_TRUE(lhal_test_support::resultCompleted(ended))
        << "end failed: " << error::toString(lhal_test_support::resultOperation(ended));
    EXPECT_TRUE(tx_src.eof());
    ASSERT_EQ(rx_sink.written(), sizeof(rx_buf));
    for (size_t i = 0; i < sizeof(tx_data); ++i) {
        EXPECT_EQ(rx_buf[i], static_cast<uint8_t>(0xA0u + (i & 0x0Fu))) << "i=" << i;
    }
    EXPECT_EQ(server.spi_bus.transfer_calls, 1u);
}

// A peer that answers every Request with a truncated or empty Response.
struct NoReportResponsePeer {
    data::MuxFrameEncoder* enc = nullptr;
    bool empty_response        = false;

    void handle(const frame::View& view)
    {
        if (view.kind != frame::Kind::Request) {
            return;
        }
        if (empty_response) {
            (void)enc->writeFrame(frame::Kind::Response, view.b3, {});
            return;
        }
        const uint8_t truncated[] = {static_cast<uint8_t>(error::error_t::OK), 0};
        (void)enc->writeFrame(frame::Kind::Response, view.b3, {truncated, sizeof(truncated)});
    }

    static void onFrame(void* ctx, const frame::View& view)
    {
        static_cast<NoReportResponsePeer*>(ctx)->handle(view);
    }
};

static void runNoReportCase(bool empty_response)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    NoReportResponsePeer peer;
    peer.enc            = &pair.enc_b;
    peer.empty_response = empty_response;
    pair.dec_b.setFrameHandler(&NoReportResponsePeer::onFrame, &peer);
    session.setPeerPoll([](void* ctx) { static_cast<SessionPair*>(ctx)->pump(); }, &pair);

    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto e = enc.end();
    ASSERT_TRUE(e.has_value()) << "err=" << error::toString(e.error());
    auto req = session.request({script_buf, script.written()});
    ASSERT_TRUE(req.has_value()) << "err=" << error::toString(req.error());

    auto chk = session.checkResponse();
    ASSERT_FALSE(chk.has_value()) << "expected PROTOCOL_ERROR for a report-less response";
    EXPECT_EQ(chk.error(), error::error_t::PROTOCOL_ERROR);
}

TEST(RemoteSessionCheckResponse, MissingReportIsProtocolError)
{
    runNoReportCase(/*empty_response=*/false);
}

TEST(RemoteSessionCheckResponse, EmptyResponseIsProtocolError)
{
    runNoReportCase(/*empty_response=*/true);
}

// The remote I2C proxy encodes the transfer prefix into a fixed
// meta_buf[1 + PREFIX_CAPACITY]; a prefix_len beyond capacity must be rejected
// up front instead of overflowing the stack buffer in encodeI2cMeta.
TEST(RemoteI2cProxy, TransferRejectsOverlongPrefix)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote host_bus{session, 0, bus_cfg};

    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;
    desc.prefix_len = static_cast<uint8_t>(i2c::TransferDesc::PREFIX_CAPACITY + 1);

    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(r.has_value()) << "expected INVALID_ARGUMENT for an over-length I2C prefix";
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT);
}

// HelloResp must serialize the server's statically registered bus capabilities
// as [proto_ver][flags][n]([bus_kind][bus_id])*n, and the host decoder must see
// them (spec/design/remote.md §hello).
static result_t<remote::Capabilities> decodeBaselineV1Hello(data::ConstDataSpan body)
{
    remote::Capabilities caps;
    if (body.size == 0) {
        caps.proto_ver           = 1;
        caps.supports_bus_create = true;
        return caps;
    }
    if (body.size < 3) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.proto_ver = body.data[0];
    if (caps.proto_ver != 1) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    caps.has_gpio            = (body.data[1] & 0x01u) != 0;
    caps.supports_bus_create = (body.data[1] & 0x02u) != 0;
    const size_t count       = body.data[2];
    const size_t prefix_size = 3 + count * 2;
    if (count > remote::Capabilities::kMaxEntries || body.size < prefix_size) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.bus_count = count;
    for (size_t i = 0; i < count; ++i) {
        caps.buses[i].kind   = static_cast<types::bus_kind_t>(body.data[3 + i * 2]);
        caps.buses[i].bus_id = body.data[4 + i * 2];
    }
    if (caps.has_gpio && body.size >= prefix_size + 3) {
        caps.gpio_port_count = body.data[prefix_size];
        caps.gpio_pin_count  = static_cast<uint16_t>(static_cast<uint16_t>(body.data[prefix_size + 1]) |
                                                     (static_cast<uint16_t>(body.data[prefix_size + 2]) << 8));
    }
    // The baseline decoder intentionally ignores every byte after its v1 prefix.
    return caps;
}

TEST(RemoteHelloCompatibility, BaselineV1DecoderPreservesEmptyAndVersionMismatchBehavior)
{
    auto empty = decodeBaselineV1Hello({});
    ASSERT_TRUE(empty.has_value()) << "err=" << error::toString(empty.error());
    EXPECT_EQ(empty->proto_ver, 1);
    EXPECT_TRUE(empty->supports_bus_create);
    EXPECT_EQ(empty->bus_count, 0u);

    const uint8_t future_body[] = {static_cast<uint8_t>(remote::kProtocolVersion + 1), 0, 0};
    auto future                 = decodeBaselineV1Hello({future_body, sizeof(future_body)});
    ASSERT_FALSE(future.has_value());
    EXPECT_EQ(future.error(), error::error_t::UNSUPPORTED);
}

TEST(RemoteHelloCompatibility, BaselineV1DecoderSilentlyDefaultsATruncatedOptionalGpioTail)
{
    const uint8_t baseline_body[] = {1, 0x03, 0};
    auto decoded                  = decodeBaselineV1Hello({baseline_body, sizeof(baseline_body)});
    ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
    EXPECT_TRUE(decoded->has_gpio);
    EXPECT_TRUE(decoded->supports_bus_create);
    EXPECT_EQ(decoded->gpio_port_count, 0u);
    EXPECT_EQ(decoded->gpio_pin_count, 0u);
}

TEST(RemoteServerHandler, HelloRespReportsCapabilitiesAndRejectsBaselineV1Host)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server::Config server_config;
    server_config.max_transfer_rx = 64;
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, server_config};

    PatternI2CBus i2c_bus{0x42, 16};
    i2c::MasterAccessConfig i2c_cfg{};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c_cfg};
    ASSERT_TRUE(server.registerI2C(0, i2c_acc).has_value());

    uart::AccessConfig uart_cfg{};
    EchoUARTBus uart_bus;
    uart::Accessor uart_acc{uart_bus, uart_cfg};
    ASSERT_TRUE(server.registerUART(2, uart_acc).has_value());

    handler.server = &server;

    auto hello = remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 7, {}, pair.enc_b, pair.dec_b);
    ASSERT_TRUE(hello.has_value()) << "err=" << error::toString(hello.error());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    ASSERT_EQ(capture.frames[0].kind, frame::Kind::HelloResp);

    const auto& body = capture.frames[0].payload;
    // Baseline v1 hosts consume only this prefix and ignore the tail.
    ASSERT_GE(body.size(), 3u + 2u * 2u);
    EXPECT_EQ(body[0], remote::kProtocolVersion);
    EXPECT_EQ(body[2], 2u);
    EXPECT_EQ(body[3], static_cast<uint8_t>(types::bus_kind_t::I2C));
    EXPECT_EQ(body[4], 0u);
    EXPECT_EQ(body[5], static_cast<uint8_t>(types::bus_kind_t::UART));
    EXPECT_EQ(body[6], 2u);
    EXPECT_GT(body.size(), 7u);
    auto baseline = decodeBaselineV1Hello(data::ConstDataSpan{body.data(), body.size()});
    ASSERT_FALSE(baseline.has_value());
    EXPECT_EQ(baseline.error(), error::error_t::UNSUPPORTED);

    auto caps = remote::detail::decodeHelloCaps(data::ConstDataSpan{body.data(), body.size()});
    ASSERT_TRUE(caps.has_value()) << "err=" << error::toString(caps.error());
    EXPECT_EQ(caps->proto_ver, remote::kProtocolVersion);
    ASSERT_EQ(caps->bus_count, 2u);

    bool saw_i2c = false, saw_uart = false;
    for (size_t i = 0; i < caps->bus_count; ++i) {
        if (caps->buses[i].kind == types::bus_kind_t::I2C && caps->buses[i].bus_id == 0) {
            saw_i2c = true;
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::MasterTransfer));
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::Transmit));
            auto frequency = caps->buses[i].capabilities.limit(bus::BusLimit::MaxFrequencyHz);
            ASSERT_TRUE(frequency.has_value());
            EXPECT_EQ(frequency.value(), 400000u);
            auto rx = caps->buses[i].capabilities.limit(bus::BusLimit::MaxAtomicRxBytes);
            ASSERT_TRUE(rx.has_value());
            EXPECT_EQ(rx.value(), 64u);
        }
        if (caps->buses[i].kind == types::bus_kind_t::UART && caps->buses[i].bus_id == 2) {
            saw_uart = true;
            EXPECT_TRUE(caps->buses[i].capabilities.supports(bus::BusFeature::FullDuplex));
        }
    }
    EXPECT_TRUE(saw_i2c) << "I2C(0) capability missing from HelloResp";
    EXPECT_TRUE(saw_uart) << "UART(2) capability missing from HelloResp";
    EXPECT_FALSE(caps->has_gpio);
    EXPECT_TRUE(caps->has_bus_capabilities);
}

TEST(RemoteServerCapabilities, DirectionalI2SRegistrationMasksPhysicalBusSurface)
{
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    RecordingI2SBus physical_bus{64};
    i2s::AccessConfig cfg{};
    i2s::TxAccessor tx{physical_bus, cfg};
    i2s::RxAccessor rx{physical_bus, cfg};

    ASSERT_TRUE(server.registerI2S(0, tx).has_value());
    ASSERT_TRUE(server.registerI2S(1, rx).has_value());
    ASSERT_EQ(server.capabilityCount(), 2u);

    const auto tx_caps = server.capabilityAt(0).capabilities;
    EXPECT_TRUE(tx_caps.supports(bus::BusFeature::Transmit));
    EXPECT_FALSE(tx_caps.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(tx_caps.supports(bus::BusFeature::FullDuplex));
    EXPECT_TRUE(tx_caps.limit(bus::BusLimit::MaxAtomicTxBytes).has_value());
    EXPECT_FALSE(tx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());

    const auto rx_caps = server.capabilityAt(1).capabilities;
    EXPECT_FALSE(rx_caps.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(rx_caps.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(rx_caps.supports(bus::BusFeature::FullDuplex));
    EXPECT_FALSE(rx_caps.limit(bus::BusLimit::MaxAtomicTxBytes).has_value());
    ASSERT_TRUE(rx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).has_value());
    EXPECT_EQ(rx_caps.limit(bus::BusLimit::MaxAtomicRxBytes).value(), remote::kMaxTransferRx);
}

TEST(RemoteHelloCompatibility, NewDecoderRequiresVersionFlagAndIntervalTlv)
{
    const uint8_t current[] = {remote::kProtocolVersion, 8, 0, 6, 2, 4, 0xe8, 3, 0, 0};
    std::array<uint8_t, sizeof(current)> body{};
    std::copy(std::begin(current), std::end(current), body.begin());
    auto good = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_TRUE(good.has_value()) << error::toString(good.error());
    EXPECT_TRUE(good->supports_wait_outcome);
    EXPECT_EQ(good->server_max_interval_ms, 1000u);
    body[0]  = 1;
    auto old = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_FALSE(old.has_value());
    EXPECT_EQ(old.error(), error::error_t::UNSUPPORTED);
    body[0]      = remote::kProtocolVersion;
    body[1]      = 0;
    auto no_flag = remote::detail::decodeHelloCaps({body.data(), body.size()});
    ASSERT_FALSE(no_flag.has_value());
    EXPECT_EQ(no_flag.error(), error::error_t::UNSUPPORTED);
    const uint8_t no_tlv[] = {remote::kProtocolVersion, 8, 0, 0};
    auto missing           = remote::detail::decodeHelloCaps({no_tlv, sizeof(no_tlv)});
    ASSERT_FALSE(missing.has_value());
    EXPECT_EQ(missing.error(), error::error_t::PROTOCOL_ERROR);
    auto empty = remote::detail::decodeHelloCaps({});
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), error::error_t::UNSUPPORTED);
}

TEST(RemoteHelloCompatibility, LivenessWithoutConcurrentBitDoesNotAdvertiseParallel)
{
    // tag 3 with only the SEQ-list bit: liveness monitoring is fine, but
    // parallel in-flight was not advertised even though the inflight
    // count alone would suggest it.
    const uint8_t seq_only[] = {remote::kProtocolVersion, 8, 0, 11, 2, 4, 0xe8, 3, 0, 0, 3, 3, 0x01, 1, 8};
    auto caps                = remote::detail::decodeHelloCaps({seq_only, sizeof(seq_only)});
    ASSERT_TRUE(caps.has_value()) << error::toString(caps.error());
    EXPECT_TRUE(caps->supports_liveness);
    EXPECT_FALSE(caps->supports_concurrent);
    EXPECT_EQ(caps->max_inflight, 8u);

    const uint8_t parallel[] = {remote::kProtocolVersion, 8, 0, 11, 2, 4, 0xe8, 3, 0, 0, 3, 3, 0x03, 2, 8};
    auto caps2               = remote::detail::decodeHelloCaps({parallel, sizeof(parallel)});
    ASSERT_TRUE(caps2.has_value()) << error::toString(caps2.error());
    EXPECT_TRUE(caps2->supports_liveness);
    EXPECT_TRUE(caps2->supports_concurrent);
}

TEST(RemoteHelloCompatibility, UnknownNegativeReportedStatusIsRemoteFault)
{
    // A status byte outside this build's error_t range (a newer server):
    // the decoder folds it into REMOTE_FAULT instead of surfacing a raw pseudo-error.
    const uint8_t response[] = {0x80, 0, 0, 0};
    auto decoded             = remote::detail::decodeResponseStatus({response, sizeof(response)});
    ASSERT_FALSE(decoded.has_value());
    EXPECT_EQ(decoded.error(), error::error_t::REMOTE_FAULT);
}

TEST(RemoteHelloCompatibility, UnknownPositiveReportedStatusIsRemoteFault)
{
    const uint8_t response[] = {0x7F, 0, 0, 0};
    auto decoded             = remote::detail::decodeResponseStatus({response, sizeof(response)});
    ASSERT_FALSE(decoded.has_value());
    EXPECT_EQ(decoded.error(), error::error_t::REMOTE_FAULT);
}

TEST(RemoteHelloCompatibility, UnknownExtensionTagIsSkippedAndAdvertisedTruncationIsRejected)
{
    const uint8_t unknown[] = {remote::kProtocolVersion, 0x08, 0, 9, 2, 4, 0xe8, 3, 0, 0, 0x7F, 1, 0xA5};
    auto skipped            = remote::detail::decodeHelloCaps({unknown, sizeof(unknown)});
    ASSERT_TRUE(skipped.has_value()) << "err=" << error::toString(skipped.error());
    EXPECT_TRUE(skipped->supports_wait_outcome);

    const uint8_t truncated[] = {remote::kProtocolVersion, 0x08, 0, 10, 2, 4, 0xe8, 3, 0, 0, 0x7F, 1, 0xA5};
    auto rejected             = remote::detail::decodeHelloCaps({truncated, sizeof(truncated)});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::PROTOCOL_ERROR);
}

}  // namespace

TEST(RemoteAtomicTransfer, SpiEndUsesTheSamePublicProjectionAsThePeer)
{
    class EndingSPIBus : public SplitRxSPIBus {
    public:
        EndingSPIBus() : SplitRxSPIBus{64}
        {
        }
        bus::EndState ending     = bus::EndState::Unknown;
        error::error_t operation = error::error_t::OK, ending_error = error::error_t::OK;
        result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
        {
            context.runtime.ending       = ending;
            context.runtime.ending_error = ending_error;
            if (operation != error::error_t::OK) return lhal::v2::make_unexpected(operation);
            return {};
        }
    };
    using E = error::error_t;
    struct Case {
        bus::EndState ending;
        E operation;
        E ending_error;
        E expected;
    };
    const Case cases[] = {
        {bus::EndState::Unknown, E::OK, E::OK, E::OK},
        {bus::EndState::Released, E::OK, E::OK, E::OK},
        {bus::EndState::Released, E::IO_ERROR, E::OK, E::IO_ERROR},
        {bus::EndState::Stuck, E::OK, E::OK, E::UNKNOWN_ERROR},
        {bus::EndState::Unknown, E::ASYNC_RUNNING, E::OK, E::UNKNOWN_ERROR},
        {bus::EndState::Stuck, E::TIMEOUT_ERROR, E::IO_ERROR, E::TIMEOUT_ERROR},
    };
    for (const auto& item : cases) {
        SCOPED_TRACE(::testing::Message()
                     << "operation=" << static_cast<int>(item.operation) << " ending=" << static_cast<int>(item.ending)
                     << " ending_error=" << static_cast<int>(item.ending_error));
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        EndingSPIBus device_bus;
        device_bus.ending       = item.ending;
        device_bus.operation    = item.operation;
        device_bus.ending_error = item.ending_error;
        spi::MasterAccessor device_acc{device_bus, spi::MasterAccessConfig{}};
        auto registered = server.registerSPI(0, device_acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        attachRealServer(session, adapter, handler, server);
        spi::Bus_remote host_bus{session, 0};
        spi::MasterAccessor host{host_bus, spi::MasterAccessConfig{}};
        auto begun = host.beginAccess();
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        const auto observed = bus::detail::AccessEnd::finish(host);
        EXPECT_EQ(observed.ending(), item.ending);
        auto ended = bus::detail::accessEndResult(observed);
        EXPECT_EQ(ended.has_value(), item.expected == E::OK);
        if (!ended.has_value()) {
            EXPECT_EQ(ended.error(), item.expected);
        }
        EXPECT_FALSE(host.inAccess());
    }
}

namespace {

class RecordingNonStreamI2CBus : public i2c::IBus {
public:
    size_t transfer_calls         = 0;
    uint32_t last_lock_timeout_ms = UINT32_MAX;
    // Runs once, from inside the next transfer.
    std::function<void()> on_transfer;
    std::vector<uint8_t> last_prefix;
    std::vector<uint8_t> last_tx;
    std::optional<uint32_t> max_atomic_tx;
    error::error_t next_error = error::error_t::OK;

    result_t<void> acquireAccessLock(bus::IAccessor& owner, uint32_t timeout_ms) override
    {
        last_lock_timeout_ms = timeout_ms;
        return i2c::IBus::acquireAccessLock(owner, timeout_ms);
    }

    bus::BusCapabilities capabilities() const override
    {
        auto b = bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
                     .enable(bus::BusFeature::MasterTransfer)
                     .enable(bus::BusFeature::Transmit)
                     .enable(bus::BusFeature::Receive);
        if (max_atomic_tx.has_value()) {
            b.setLimit(bus::BusLimit::MaxAtomicTxBytes, *max_atomic_tx);
        }
        return b.build();
    }

protected:
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        (void)dst;
        (void)rx_len;
        ++transfer_calls;
        if (on_transfer) {
            auto hook   = std::move(on_transfer);
            on_transfer = nullptr;
            hook();
        }
        last_prefix.assign(desc.prefix, desc.prefix + desc.prefix_len);
        last_tx.clear();
        if (next_error != error::error_t::OK) {
            const auto err         = next_error;
            next_error             = error::error_t::OK;
            context.runtime.ending = bus::EndState::Released;
            return lhal::v2::make_unexpected(err);
        }
        if (src != nullptr && tx_len > 0) {
            size_t got = 0;
            while (got < tx_len) {
                auto p = src->peek(tx_len - got);
                if (!p.has_value()) return lhal::v2::make_unexpected(p.error());
                if (p->size == 0) return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
                const size_t n = std::min(p->size, tx_len - got);
                last_tx.insert(last_tx.end(), p->data, p->data + n);
                auto adv = src->advance(n);
                if (!adv.has_value()) return lhal::v2::make_unexpected(adv.error());
                got += n;
            }
        }
        _totals                = bus::TransferTotals{last_tx.size(), 0};
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return _totals;
    }

    bus::TransferTotals _totals{};
};

TEST(RemoteRequestEnvelope, RejectsReservedFlagsAndTruncatedWaitWithoutRunning)
{
    SessionPair pair;
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    handler.server = &server;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);

    const auto check = [&](uint8_t seq, data::ConstDataSpan request) {
        ASSERT_TRUE(
            remote::RemoteServerHandler::handler(&handler, frame::Kind::Request, seq, request, pair.enc_b, pair.dec_b)
                .has_value());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        ASSERT_FALSE(capture.frames.empty());
        const auto& frame = capture.frames.back();
        ASSERT_EQ(frame.kind, frame::Kind::Response);
        remote::ResponseDecoder response;
        ASSERT_TRUE(response.decode({frame.payload.data(), frame.payload.size()}).has_value());
        EXPECT_EQ(response.reportedStatus(), error::error_t::PROTOCOL_ERROR);
        ASSERT_TRUE(response.outcomeReported());
        EXPECT_EQ(response.reportedOutcome().ending(), bus::EndState::NotRun);
    };

    const uint8_t reserved[] = {0x02, 0x00};
    check(1, {reserved, sizeof(reserved)});
    const uint8_t truncated[] = {remote::kReqFlagHasWait, 0x34, 0x12};
    check(2, {truncated, sizeof(truncated)});
}

TEST(RemoteRequestEnvelope, AdmissionWaitIsClampedDefaultedAndAllowsImmediateTry)
{
    SessionPair pair;
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server::Config config;
    config.max_bus_timeout_ms = 7;
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, config};
    handler.server = &server;
    RecordingNonStreamI2CBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerI2C(0, accessor).has_value());

    uint8_t script[64]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.transfer(0, i2c::TransferDesc{}, {}, 0).has_value());
    ASSERT_TRUE(encoder.end().has_value());

    ASSERT_TRUE(handleScript(handler, 1, {script, sink.written()}, pair.enc_b, pair.dec_b).has_value());
    EXPECT_EQ(bus.last_lock_timeout_ms, 7u);
    ASSERT_TRUE(handleScript(handler, 2, {script, sink.written()}, pair.enc_b, pair.dec_b, 500000).has_value());
    EXPECT_EQ(bus.last_lock_timeout_ms, 7u);
    ASSERT_TRUE(handleScript(handler, 3, {script, sink.written()}, pair.enc_b, pair.dec_b, 0).has_value());
    EXPECT_EQ(bus.last_lock_timeout_ms, 0u);
    EXPECT_EQ(bus.transfer_calls, 3u);
}

TEST(RemoteRequestEnvelope, ExpiredConcurrentAdmissionDoesNotEnqueueRequest)
{
    SessionPair pair;
    MuxFrameCapture capture;
    pair.dec_b.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};

    bus::OperationRuntime admission;
    const auto now = service::sharedNowUs();
    admission.begin(now - 10, bus::WaitFor::us(1), bus::OperationMode::Control);
    admission.limitQueueWait(now, bus::WaitFor::ms(100));
    uint8_t response[frame::kMaxPayload]{};
    bool enqueued = false;
    auto requested =
        session.requestStreamConcurrent(&encodeEmptyAdmissionStream, nullptr, nullptr, nullptr,
                                        {response, sizeof(response)}, 100, nullptr, &enqueued, nullptr, &admission);

    ASSERT_FALSE(requested.has_value());
    EXPECT_EQ(requested.error(), error::error_t::TIMEOUT_ERROR) << "err=" << error::toString(requested.error());
    EXPECT_FALSE(enqueued);
    EXPECT_EQ(admission.ending, bus::EndState::NotRun);
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    const auto request_count = std::count_if(capture.frames.begin(), capture.frames.end(),
                                             [](const auto& frame) { return frame.kind == frame::Kind::Request; });
    EXPECT_EQ(request_count, 0);
}

TEST(RemoteRequestEnvelope, ExplicitZeroConcurrentAdmissionIsSentAsImmediateTry)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server server{{scratch, sizeof(scratch)}};
    attachRealServer(session, adapter, handler, server);

    bus::OperationRuntime admission;
    const auto now = service::sharedNowUs();
    admission.begin(now, bus::WaitFor::us(0), bus::OperationMode::Control);
    admission.limitQueueWait(now, bus::WaitFor::us(0));
    uint8_t response[frame::kMaxPayload]{};
    bool enqueued = false;
    auto requested =
        session.requestStreamConcurrent(&encodeEmptyAdmissionStream, nullptr, nullptr, nullptr,
                                        {response, sizeof(response)}, 100, nullptr, &enqueued, nullptr, &admission);

    ASSERT_TRUE(requested.has_value()) << "err=" << error::toString(requested.error());
    EXPECT_TRUE(enqueued);
}

TEST(RemoteRequestEnvelope, ScriptBytesAndErrorOffsetsExcludeEnvelope)
{
    SessionPair pair;
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    handler.server = &server;
    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);

    static constexpr auto kConstScript = bytecode::cx::makeScript(bytecode::cx::delayMs<0>());
    const auto before                  = kConstScript.bytes;
    ASSERT_TRUE(handleScript(handler, 1, kConstScript.span(), pair.enc_b, pair.dec_b, 100).has_value());
    EXPECT_EQ(kConstScript.bytes, before);
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    remote::ResponseDecoder ok_response;
    ASSERT_TRUE(ok_response.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()}).has_value());
    EXPECT_EQ(ok_response.reportedStatus(), error::error_t::OK);

    const uint8_t malformed[] = {2, static_cast<uint8_t>(bytecode::OpCode::DelayMs), 0, 2,
                                 static_cast<uint8_t>(bytecode::OpCode::DelayMs)};
    ASSERT_TRUE(handleScript(handler, 2, {malformed, sizeof(malformed)}, pair.enc_b, pair.dec_b, 100).has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_GE(capture.frames.size(), 2u);
    const auto& frame = capture.frames.back();
    remote::ResponseDecoder response;
    ASSERT_TRUE(response.decode({frame.payload.data(), frame.payload.size()}).has_value());
    EXPECT_EQ(response.reportedStatus(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(response.reportedOffset(), 3u);
}

// Minimal virtual open-drain I2C port + passive ACK slave for verifying
// Bus_software single-START..STOP streaming without external test headers.
class VirtualI2CWirePort : public gpio::IPort {
public:
    static constexpr types::gpio_local_pin_t kSclPin = 0;
    static constexpr types::gpio_local_pin_t kSdaPin = 1;

    uint32_t start_count    = 0;
    uint32_t stop_count     = 0;
    size_t nack_after_bytes = SIZE_MAX;
    std::vector<uint8_t> captured_bytes;

protected:
    bool _readPinEncoded(uint32_t pin) override
    {
        if (pin == kSclPin) return _master_scl;
        if (pin == kSdaPin) return _master_sda && _slave_sda;
        return true;
    }
    void _writePinEncoded(uint32_t pin, bool level) override
    {
        const bool prev_scl = _master_scl;
        const bool prev_sda = _master_sda && _slave_sda;
        if (pin == kSclPin) {
            _master_scl = level;
        } else if (pin == kSdaPin) {
            _master_sda = level;
        }
        const bool cur_scl = _master_scl;
        const bool cur_sda = _master_sda && _slave_sda;

        // START: SDA falling while SCL high
        if (prev_scl && cur_scl && prev_sda && !cur_sda) {
            ++start_count;
            _active    = true;
            _bit_idx   = 0;
            _cur_byte  = 0;
            _slave_sda = true;
            return;
        }
        // STOP: SDA rising while SCL high
        if (prev_scl && cur_scl && !prev_sda && cur_sda) {
            ++stop_count;
            _active    = false;
            _slave_sda = true;
            return;
        }
        if (!_active) return;

        // Rising edge of SCL: sample data bit (bits 0..7)
        if (!prev_scl && cur_scl) {
            if (_bit_idx < 8) {
                _cur_byte = static_cast<uint8_t>((static_cast<unsigned>(_cur_byte) << 1) | (cur_sda ? 1u : 0u));
                ++_bit_idx;
            }
        }
        // Falling edge of SCL: drive ACK on 9th clock or release after ACK
        if (prev_scl && !cur_scl) {
            if (_bit_idx == 8) {
                captured_bytes.push_back(_cur_byte);
                _slave_sda = (captured_bytes.size() > nack_after_bytes);  // false = ACK, true = NACK
                _bit_idx   = 9;
            } else if (_bit_idx == 9) {
                _slave_sda = true;  // release SDA after ACK
                _bit_idx   = 0;
                _cur_byte  = 0;
            }
        }
    }
    result_t<void> _setPinModeEncoded(uint32_t, types::gpio_mode_t) override
    {
        return {};
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<types::gpio_local_pin_t>(encoded_num);
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin_index) const override
    {
        return static_cast<uint32_t>(pin_index);
    }

private:
    bool _master_scl  = true;
    bool _master_sda  = true;
    bool _slave_sda   = true;
    bool _active      = false;
    uint8_t _bit_idx  = 0;
    uint8_t _cur_byte = 0;
};

class VirtualI2CGpio : public gpio::IGPIO {
public:
    mutable VirtualI2CWirePort wire;

    uint8_t getPortCount() const override
    {
        return 1;
    }
    gpio::IPort* getPort(uint8_t port) const override
    {
        return port == 0 ? &wire : nullptr;
    }
    uint16_t getPinCount() const override
    {
        return 2;
    }
    gpio::IPort* portForPin(types::gpio_local_pin_t pin) const override
    {
        return pin < 2 ? &wire : nullptr;
    }
};

// Source that offers a short prefix and then stalls open (awaits refill)
// without reaching EOF, to exercise server-side stream timeout and cleanup.
class StallingShortSource : public data::Source {
public:
    StallingShortSource(const uint8_t* data, size_t len) : _data{data}, _len{len}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t rem = _len - _pos;
        const size_t n   = std::min(rem, max_len);
        return data::ConstDataSpan{n ? (_data + _pos) : nullptr, n};
    }
    result_t<void> advance(size_t count) override
    {
        _pos += std::min(count, _len - _pos);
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

private:
    const uint8_t* _data;
    size_t _len;
    size_t _pos = 0;
};

}  // namespace

TEST(RemoteI2CStream, BufferedLargeTxWithPrefixExecutesAsSingleTransaction)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    RecordingNonStreamI2CBus device_bus;
    i2c::MasterAccessConfig device_cfg{};
    i2c::MasterAccessor device_acc{device_bus, device_cfg};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    std::array<uint8_t, 1024> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>((i * 37u + 11u) & 0xFFu);
    }
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    i2c::IBusConfig bus_cfg;
    i2c::Bus_remote host_bus{session, 0, bus_cfg};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x3C;
    i2c::TransferDesc desc;
    desc.prefix[0]  = 0x40;
    desc.prefix_len = 1;

    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &tx_src, tx_data.size(), nullptr, 0);
    ASSERT_TRUE(r.has_value()) << error::toString(r.error());
    EXPECT_EQ(r->tx, tx_data.size());
    EXPECT_EQ(r->rx, 0u);
    EXPECT_TRUE(tx_src.eof());
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    ASSERT_EQ(device_bus.last_prefix.size(), 1u);
    EXPECT_EQ(device_bus.last_prefix[0], 0x40u);
    ASSERT_EQ(device_bus.last_tx.size(), tx_data.size());
    EXPECT_EQ(0, ::memcmp(device_bus.last_tx.data(), tx_data.data(), tx_data.size()));
}

TEST(RemoteI2CStream, BufferedLargeTxRejectsExceedingServerAndBackendLimits)
{
    // (a) Server::Config::max_i2c_stream_tx ceiling (including prefix_len)
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server::Config scfg;
        scfg.max_i2c_stream_tx = 512;
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, scfg};

        RecordingNonStreamI2CBus device_bus;
        i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
        attachRealServer(session, adapter, handler, server);

        i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        cfg.address = 0x3C;

        // prefix_len(2) + tx_len(511) = 513 > 512 -> UNSUPPORTED before touching bus
        std::array<uint8_t, 511> over{};
        data::MemorySource over_src{over.data(), over.size()};
        i2c::TransferDesc desc;
        desc.prefix[0]  = 0x00;
        desc.prefix[1]  = 0x40;
        desc.prefix_len = 2;
        auto r          = transferI2cThroughAccessor(host_bus, cfg, desc, &over_src, over.size(), nullptr, 0);
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), error::error_t::UNSUPPORTED);
        EXPECT_EQ(device_bus.transfer_calls, 0u);

        // Exact boundary: prefix_len(2) + tx_len(510) = 512 -> succeeds
        std::array<uint8_t, 510> exact{};
        data::MemorySource exact_src{exact.data(), exact.size()};
        auto ok = transferI2cThroughAccessor(host_bus, cfg, desc, &exact_src, exact.size(), nullptr, 0);
        ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
        EXPECT_EQ(device_bus.transfer_calls, 1u);
    }

    // (b) Backend MaxAtomicTxBytes ceiling lower than Server::Config::max_i2c_stream_tx
    {
        SessionPair pair;
        remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
        remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

        RecordingNonStreamI2CBus device_bus;
        device_bus.max_atomic_tx = 300;
        i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
        attachRealServer(session, adapter, handler, server);

        i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
        i2c::MasterAccessConfig cfg{};
        i2c::TransferDesc desc;

        std::array<uint8_t, 301> over{};
        data::MemorySource over_src{over.data(), over.size()};
        auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &over_src, over.size(), nullptr, 0);
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), error::error_t::UNSUPPORTED);
        EXPECT_EQ(device_bus.transfer_calls, 0u);
    }
}

TEST(RemoteI2CStream, BufferedTimeoutDoesNotTouchBusAndRecovers)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    server.setPendingStreamTimeout(30);

    RecordingNonStreamI2CBus device_bus;
    i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    std::array<uint8_t, 64> partial{};
    StallingShortSource stalling{partial.data(), partial.size()};
    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &stalling, 400, nullptr, 0);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(device_bus.transfer_calls, 0u);

    // Follow-up normal transfer succeeds cleanly (buffer released, stream slot free).
    std::array<uint8_t, 300> good{};
    good.fill(0x5A);
    data::MemorySource good_src{good.data(), good.size()};
    auto ok = transferI2cThroughAccessor(host_bus, cfg, desc, &good_src, good.size(), nullptr, 0);
    ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
    EXPECT_EQ(device_bus.transfer_calls, 1u);
    EXPECT_EQ(device_bus.last_tx.size(), good.size());
}

TEST(RemoteI2CStream, BufferedNackPropagatesAndRecovers)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    RecordingNonStreamI2CBus device_bus;
    device_bus.next_error = error::error_t::I2C_NO_ACK;
    i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    i2c::TransferDesc desc;

    std::array<uint8_t, 400> tx{};
    data::MemorySource src1{tx.data(), tx.size()};
    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &src1, tx.size(), nullptr, 0);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(device_bus.transfer_calls, 1u);

    data::MemorySource src2{tx.data(), tx.size()};
    auto ok = transferI2cThroughAccessor(host_bus, cfg, desc, &src2, tx.size(), nullptr, 0);
    ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
    EXPECT_EQ(device_bus.transfer_calls, 2u);
}

TEST(RemoteI2CStream, SoftwareI2CStreamsBeyondServerBufferLimitInSingleStartStop)
{
    VirtualI2CGpio vgpio;
    gpio::GPIOGroup group{&vgpio};
    service::ServiceRunner services;
    auto lifetime = std::make_shared<int>(0);
    bus::LocalResourceContext resources{&group, &services, &mem::defaultAllocator(), lifetime};

    i2c::Bus_software sw_bus;
    sw_bus.bindLocalResources(resources);
    i2c::IBusConfig sw_cfg;
    sw_cfg.pin_scl = types::makeGpioNumber(0, VirtualI2CWirePort::kSclPin);
    sw_cfg.pin_sda = types::makeGpioNumber(0, VirtualI2CWirePort::kSdaPin);
    ASSERT_TRUE(sw_bus.init(sw_cfg).has_value());
    vgpio.wire.start_count = 0;
    vgpio.wire.stop_count  = 0;
    vgpio.wire.captured_bytes.clear();

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    // Deliberately set max_i2c_stream_tx smaller than payload (1024 B) to prove
    // Bus_software uses the direct streamable path rather than server buffering.
    remote::Server::Config scfg;
    scfg.max_i2c_stream_tx = 256;
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}, scfg};

    i2c::MasterAccessConfig device_cfg{};
    device_cfg.address = 0x3C;
    device_cfg.freq    = 400000;
    i2c::MasterAccessor device_acc{sw_bus, device_cfg};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    std::array<uint8_t, 1024> tx_data;
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>((i * 19u + 7u) & 0xFFu);
    }
    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x3C;
    cfg.freq    = 400000;
    i2c::TransferDesc desc;
    desc.prefix[0]  = 0x40;
    desc.prefix_len = 1;

    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &tx_src, tx_data.size(), nullptr, 0);
    ASSERT_TRUE(r.has_value()) << error::toString(r.error());
    EXPECT_EQ(r->tx, tx_data.size());
    EXPECT_TRUE(tx_src.eof());

    // Exactly one START and one STOP on the wire; captured = [ADDR|W, 0x40, tx_data...].
    EXPECT_EQ(vgpio.wire.start_count, 1u);
    EXPECT_EQ(vgpio.wire.stop_count, 1u);
    ASSERT_EQ(vgpio.wire.captured_bytes.size(), 2u + tx_data.size());
    EXPECT_EQ(vgpio.wire.captured_bytes[0], static_cast<uint8_t>((0x3Cu << 1) | 0u));
    EXPECT_EQ(vgpio.wire.captured_bytes[1], 0x40u);
    EXPECT_EQ(0, ::memcmp(vgpio.wire.captured_bytes.data() + 2, tx_data.data(), tx_data.size()));
}

TEST(RemoteI2CStream, SoftwareI2CStreamTimeoutEmitsStopAndRecovers)
{
    VirtualI2CGpio vgpio;
    gpio::GPIOGroup group{&vgpio};
    service::ServiceRunner services;
    auto lifetime = std::make_shared<int>(0);
    bus::LocalResourceContext resources{&group, &services, &mem::defaultAllocator(), lifetime};

    i2c::Bus_software sw_bus;
    sw_bus.bindLocalResources(resources);
    i2c::IBusConfig sw_cfg;
    sw_cfg.pin_scl = types::makeGpioNumber(0, VirtualI2CWirePort::kSclPin);
    sw_cfg.pin_sda = types::makeGpioNumber(0, VirtualI2CWirePort::kSdaPin);
    ASSERT_TRUE(sw_bus.init(sw_cfg).has_value());
    vgpio.wire.start_count = 0;
    vgpio.wire.stop_count  = 0;
    vgpio.wire.captured_bytes.clear();

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    server.setPendingStreamTimeout(30);

    i2c::MasterAccessConfig device_cfg{};
    device_cfg.address = 0x3C;
    device_cfg.freq    = 400000;
    i2c::MasterAccessor device_acc{sw_bus, device_cfg};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x3C;
    cfg.freq    = 400000;
    i2c::TransferDesc desc;

    std::array<uint8_t, 64> partial{};
    partial.fill(0xAA);
    StallingShortSource stalling{partial.data(), partial.size()};
    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &stalling, 400, nullptr, 0);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::TIMEOUT_ERROR);
    // Bus_software emitted STOP to release the bus on cancellation.
    EXPECT_EQ(vgpio.wire.start_count, 1u);
    EXPECT_EQ(vgpio.wire.stop_count, 1u);

    // Subsequent normal transfer succeeds cleanly.
    server.setPendingStreamTimeout(1000);
    vgpio.wire.captured_bytes.clear();
    std::array<uint8_t, 300> good{};
    good.fill(0x33);
    data::MemorySource good_src{good.data(), good.size()};
    auto ok = transferI2cThroughAccessor(host_bus, cfg, desc, &good_src, good.size(), nullptr, 0);
    ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
    EXPECT_EQ(vgpio.wire.start_count, 2u);
    EXPECT_EQ(vgpio.wire.stop_count, 2u);
    ASSERT_EQ(vgpio.wire.captured_bytes.size(), 1u + good.size());
    EXPECT_EQ(0, ::memcmp(vgpio.wire.captured_bytes.data() + 1, good.data(), good.size()));
}

TEST(RemoteI2CStream, SoftwareI2CAbortMidChunkEmitsStopWithoutUafAndRecovers)
{
    VirtualI2CGpio vgpio;
    gpio::GPIOGroup group{&vgpio};
    service::ServiceRunner services;
    auto lifetime = std::make_shared<int>(0);
    bus::LocalResourceContext resources{&group, &services, &mem::defaultAllocator(), lifetime};

    i2c::Bus_software sw_bus;
    sw_bus.bindLocalResources(resources);
    i2c::IBusConfig sw_cfg;
    sw_cfg.pin_scl = types::makeGpioNumber(0, VirtualI2CWirePort::kSclPin);
    sw_cfg.pin_sda = types::makeGpioNumber(0, VirtualI2CWirePort::kSdaPin);
    ASSERT_TRUE(sw_bus.init(sw_cfg).has_value());
    vgpio.wire.start_count = 0;
    vgpio.wire.stop_count  = 0;
    vgpio.wire.captured_bytes.clear();

    SessionPair pair;
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    handler.server = &server;

    i2c::MasterAccessConfig device_cfg{};
    device_cfg.address = 0x3C;
    device_cfg.freq    = 100000;
    i2c::MasterAccessor device_acc{sw_bus, device_cfg};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());

    // Start a 500 B stream, feed one 128 B Data frame, step poll once so
    // Bus_software is mid-chunk in Phase::Tx, then issue Hello (abortPendingStream).
    constexpr uint8_t kStreamId = 2;
    uint8_t meta[]              = {0};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};

    ASSERT_TRUE(enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 500, 0, {meta, sizeof(meta)}).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(handleScript(handler, 1, {script_buf, script.written()}, pair.enc_b, pair.dec_b, 500000).has_value());
    ASSERT_TRUE(server.hasPendingStreams());

    std::array<uint8_t, 128> chunk{};
    chunk.fill(0x55);
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {chunk.data(), chunk.size()}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);

    // Advance one poll step so Bus_software begins clocking out the peeked chunk.
    ASSERT_TRUE(server.poll(pair.enc_b, 10).has_value());
    ASSERT_TRUE(server.hasPendingStreams());

    // Simulate Hello / reconnect mid-chunk: must finish STOP cleanly without UAF or hang.
    ASSERT_TRUE(remote::RemoteServerHandler::handler(&handler, frame::Kind::HelloReq, 2, {}, pair.enc_b, pair.dec_b)
                    .has_value());
    EXPECT_FALSE(server.hasPendingStreams());
    EXPECT_EQ(vgpio.wire.start_count, 1u);
    EXPECT_EQ(vgpio.wire.stop_count, 1u);
}

TEST(RemoteI2CStream, SoftwareI2CNackMidStreamPropagatesAndRecovers)
{
    VirtualI2CGpio vgpio;
    gpio::GPIOGroup group{&vgpio};
    service::ServiceRunner services;
    auto lifetime = std::make_shared<int>(0);
    bus::LocalResourceContext resources{&group, &services, &mem::defaultAllocator(), lifetime};

    i2c::Bus_software sw_bus;
    sw_bus.bindLocalResources(resources);
    i2c::IBusConfig sw_cfg;
    sw_cfg.pin_scl = types::makeGpioNumber(0, VirtualI2CWirePort::kSclPin);
    sw_cfg.pin_sda = types::makeGpioNumber(0, VirtualI2CWirePort::kSdaPin);
    ASSERT_TRUE(sw_bus.init(sw_cfg).has_value());
    vgpio.wire.start_count = 0;
    vgpio.wire.stop_count  = 0;
    vgpio.wire.captured_bytes.clear();

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    i2c::MasterAccessConfig device_cfg{};
    device_cfg.address = 0x3C;
    device_cfg.freq    = 400000;
    i2c::MasterAccessor device_acc{sw_bus, device_cfg};
    ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());
    attachRealServer(session, adapter, handler, server);

    i2c::Bus_remote host_bus{session, 0, i2c::IBusConfig{}};
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x3C;
    cfg.freq    = 400000;
    i2c::TransferDesc desc;

    vgpio.wire.nack_after_bytes = 50;
    std::array<uint8_t, 300> tx{};
    tx.fill(0x77);
    data::MemorySource src1{tx.data(), tx.size()};
    auto r = transferI2cThroughAccessor(host_bus, cfg, desc, &src1, tx.size(), nullptr, 0);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(vgpio.wire.start_count, 1u);
    EXPECT_EQ(vgpio.wire.stop_count, 1u);

    vgpio.wire.nack_after_bytes = SIZE_MAX;
    vgpio.wire.captured_bytes.clear();
    data::MemorySource src2{tx.data(), tx.size()};
    auto ok = transferI2cThroughAccessor(host_bus, cfg, desc, &src2, tx.size(), nullptr, 0);
    ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
    EXPECT_EQ(vgpio.wire.start_count, 2u);
    EXPECT_EQ(vgpio.wire.stop_count, 2u);
    ASSERT_EQ(vgpio.wire.captured_bytes.size(), 1u + tx.size());
}

TEST(RemoteI2CStream, BufferedSurvivesInterleavedRequestAndHonorsAdmissionTimeout)
{
    // (a) Interleaved non-conflicting Request while I2cBuffered is staging does not wipe its BusWait.
    {
        SessionPair pair;
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        handler.server = &server;

        RecordingNonStreamI2CBus device_bus;
        i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());

        constexpr uint8_t kStreamId = 3;
        uint8_t meta[]              = {0};
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder enc{script};

        ASSERT_TRUE(enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 300, 0, {meta, sizeof(meta)}).has_value());
        ASSERT_TRUE(enc.end().has_value());

        ASSERT_TRUE(
            handleScript(handler, 1, {script_buf, script.written()}, pair.enc_b, pair.dec_b, 500000).has_value());
        ASSERT_TRUE(server.hasPendingStreams());

        // Interleave an unrelated Request (DelayMs 0) that runs through BytecodeRunner::run().
        uint8_t noop_buf[remote::kMaxScriptSize];
        data::MemorySink noop{noop_buf, sizeof(noop_buf)};
        bytecode::BytecodeEncoder noop_enc{noop};
        ASSERT_TRUE(noop_enc.delayMs(0).has_value());
        ASSERT_TRUE(noop_enc.end().has_value());
        ASSERT_TRUE(handleScript(handler, 2, {noop_buf, noop.written()}, pair.enc_b, pair.dec_b).has_value());

        // Now deliver all 300 bytes in two Data frames and poll.
        std::array<uint8_t, 300> payload{};
        payload.fill(0xAB);
        ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {payload.data(), 150}).has_value());
        ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {payload.data() + 150, 150}).has_value());
        pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);

        ASSERT_TRUE(server.poll(pair.enc_b, 10).has_value());
        EXPECT_EQ(device_bus.transfer_calls, 1u);
        EXPECT_EQ(device_bus.last_tx.size(), 300u);
    }

    // (b) Admission timeout expires before first Data arrives -> TIMEOUT_ERROR without touching bus.
    {
        SessionPair pair;
        remote::RemoteServerHandler handler;
        uint8_t scratch[remote::kMaxScriptSize];
        remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
        server.setPendingStreamTimeout(5000);
        handler.server = &server;

        RecordingNonStreamI2CBus device_bus;
        i2c::MasterAccessor device_acc{device_bus, i2c::MasterAccessConfig{}};
        ASSERT_TRUE(server.registerI2C(0, device_acc).has_value());

        constexpr uint8_t kStreamId = 4;
        uint8_t meta[]              = {0};
        uint8_t script_buf[remote::kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder enc{script};

        ASSERT_TRUE(enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 300, 0, {meta, sizeof(meta)}).has_value());
        ASSERT_TRUE(enc.end().has_value());

        ASSERT_TRUE(
            handleScript(handler, 5, {script_buf, script.written()}, pair.enc_b, pair.dec_b, 10000).has_value());
        ASSERT_TRUE(server.hasPendingStreams());

        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        ASSERT_TRUE(server.poll(pair.enc_b, 25).has_value());
        EXPECT_FALSE(server.hasPendingStreams());
        EXPECT_EQ(device_bus.transfer_calls, 0u);
    }
}

TEST(RemoteI2CStream, AliasBusIdOnSamePhysicalBusReturnsBusyWhileStreamPending)
{
    VirtualI2CGpio vgpio;
    gpio::GPIOGroup group{&vgpio};
    service::ServiceRunner services;
    auto lifetime = std::make_shared<int>(0);
    bus::LocalResourceContext resources{&group, &services, &mem::defaultAllocator(), lifetime};

    i2c::Bus_software sw_bus;
    sw_bus.bindLocalResources(resources);
    i2c::IBusConfig sw_cfg;
    sw_cfg.pin_scl = types::makeGpioNumber(0, VirtualI2CWirePort::kSclPin);
    sw_cfg.pin_sda = types::makeGpioNumber(0, VirtualI2CWirePort::kSdaPin);
    ASSERT_TRUE(sw_bus.init(sw_cfg).has_value());
    vgpio.wire.start_count = 0;
    vgpio.wire.stop_count  = 0;
    vgpio.wire.captured_bytes.clear();

    SessionPair pair;
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    handler.server = &server;

    // Register two accessors on the same physical Bus_software under bus_id 0 and 1.
    i2c::MasterAccessConfig cfg0{};
    cfg0.address = 0x3C;
    cfg0.freq    = 400000;
    i2c::MasterAccessor acc0{sw_bus, cfg0};
    i2c::MasterAccessConfig cfg1{};
    cfg1.address = 0x3D;
    cfg1.freq    = 400000;
    i2c::MasterAccessor acc1{sw_bus, cfg1};
    ASSERT_TRUE(server.registerI2C(0, acc0).has_value());
    ASSERT_TRUE(server.registerI2C(1, acc1).has_value());

    constexpr uint8_t kStreamId = 5;
    uint8_t meta[]              = {0};
    uint8_t script_buf[remote::kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};

    ASSERT_TRUE(enc.streamTransfer(types::bus_kind_t::I2C, 0, kStreamId, 260, 0, {meta, sizeof(meta)}).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(handleScript(handler, 1, {script_buf, script.written()}, pair.enc_b, pair.dec_b, 500000).has_value());
    ASSERT_TRUE(server.hasPendingStreams());

    // Inline transfer on alias bus_id 1 must be rejected immediately with BUSY in prescan.
    uint8_t alias_buf[remote::kMaxScriptSize];
    data::MemorySink alias_script{alias_buf, sizeof(alias_buf)};
    bytecode::BytecodeEncoder alias_enc{alias_script};
    const uint8_t one_byte[] = {0x99};

    ASSERT_TRUE(alias_enc.transfer(1, i2c::TransferDesc{}, {one_byte, sizeof(one_byte)}, 0, remote::kDefaultStoreId)
                    .has_value());
    ASSERT_TRUE(alias_enc.end().has_value());

    MuxFrameCapture capture;
    pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &capture);
    ASSERT_TRUE(
        handleScript(handler, 2, {alias_buf, alias_script.written()}, pair.enc_b, pair.dec_b, 500000).has_value());
    pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    ASSERT_EQ(capture.frames.size(), 1u);
    remote::ResponseDecoder resp;
    ASSERT_TRUE(resp.decode({capture.frames[0].payload.data(), capture.frames[0].payload.size()}).has_value());
    EXPECT_EQ(resp.reportedStatus(), error::error_t::BUSY);

    // Original stream on bus_id 0 still completes cleanly once its data arrives.
    std::array<uint8_t, 260> payload{};
    payload.fill(0x42);
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {payload.data(), 130}).has_value());
    ASSERT_TRUE(pair.enc_a.writeFrame(frame::Kind::Data, kStreamId, {payload.data() + 130, 130}).has_value());
    pumpEncoderToDecoder(pair.enc_a, pair.wire_ab, pair.dec_b);
    for (int i = 0; i < 2000 && capture.frames.size() < 2u; ++i) {
        ASSERT_TRUE(server.poll(pair.enc_b, static_cast<uint32_t>(i)).has_value());
        pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
    }
    ASSERT_EQ(capture.frames.size(), 2u);
    EXPECT_EQ(vgpio.wire.start_count, 1u);
    EXPECT_EQ(vgpio.wire.stop_count, 1u);
    ASSERT_EQ(vgpio.wire.captured_bytes.size(), 1u + payload.size());
}

namespace {

// A wire TX that accepts nothing while closed, so the server's output
// queue stays full across RemoteServerAdapter::service().
class GatedWireSink : public data::Sink {
public:
    explicit GatedWireSink(data::Sink& inner) : _inner{inner}
    {
    }

    bool open = false;

    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        if (!open) return data::DataSpan{};
        return _inner.reserve(max_len);
    }

    result_t<void> commit(size_t n) override
    {
        return _inner.commit(n);
    }

    bool closed() const override
    {
        return _inner.closed();
    }

private:
    data::Sink& _inner;
};

// Real Server + RemoteServerHandler in front of a bus whose transfer count
// stands for a side effect that must not happen twice (or zero times).
struct HeldRequestRig {
    SessionPair pair;
    MuxFrameCapture host_frames;
    RecordingNonStreamI2CBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
    uint8_t scratch[remote::kMaxScriptSize]{};
    remote::Server server;
    remote::RemoteServerHandler handler;
    std::vector<uint8_t> script;

    explicit HeldRequestRig(remote::Server::Config config = {})
        : server{data::DataSpan{scratch, sizeof(scratch)}, config}
    {
        handler.server = &server;
        pair.dec_a.setFrameHandler(&MuxFrameCapture::onFrame, &host_frames);
        auto registered = server.registerI2C(0, accessor);
        EXPECT_TRUE(registered.has_value()) << error::toString(registered.error());
        uint8_t buf[64]{};
        data::MemorySink sink{buf, sizeof(buf)};
        bytecode::BytecodeEncoder encoder{sink};
        auto encoded = encoder.transfer(0, i2c::TransferDesc{}, {}, 0);
        if (encoded.has_value()) encoded = encoder.end();
        EXPECT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        script.assign(buf, buf + sink.written());
    }

    // Only the block count matters to the handler; delimiters fill the
    // queue without putting frames in front of the host.
    void fillOutput(size_t blocks)
    {
        while (pair.enc_b.output().blockCount() < blocks) {
            auto queued = pair.enc_b.writeDelimiter();
            ASSERT_TRUE(queued.has_value()) << error::toString(queued.error());
        }
    }

    size_t outputBlocks()
    {
        return pair.enc_b.output().blockCount();
    }

    result_t<void> request(uint8_t seq, std::optional<uint32_t> wait_us = {})
    {
        return handleScript(handler, seq, {script.data(), script.size()}, pair.enc_b, pair.dec_b, wait_us);
    }

    result_t<void> frame(frame::Kind kind, uint8_t seq)
    {
        return remote::RemoteServerHandler::handler(&handler, kind, seq, {}, pair.enc_b, pair.dec_b);
    }

    result_t<void> poll()
    {
        return remote::RemoteServerHandler::poll(&handler, pair.enc_b);
    }

    void drainToHost()
    {
        for (int i = 0; i < 100 && pair.enc_b.output().blockCount() != 0; ++i) {
            pumpEncoderToDecoder(pair.enc_b, pair.wire_ba, pair.dec_a);
        }
        ASSERT_EQ(pair.enc_b.output().blockCount(), 0u);
    }

    size_t hostCount(frame::Kind kind, uint8_t seq) const
    {
        size_t n = 0;
        for (const auto& f : host_frames.frames) {
            n += (f.kind == kind && f.seq == seq) ? 1u : 0u;
        }
        return n;
    }

    std::vector<uint8_t> activeSeqs() const
    {
        uint8_t seqs[128]{};
        const size_t n = handler.encodeActiveSeqs(seqs, sizeof(seqs));
        return {seqs, seqs + n};
    }

    // Seqs of the Response frames the host received, in arrival order.
    std::vector<uint8_t> responseOrder() const
    {
        std::vector<uint8_t> order;
        for (const auto& f : host_frames.frames) {
            if (f.kind == frame::Kind::Response) order.push_back(f.seq);
        }
        return order;
    }
};

std::vector<uint8_t> requestPayload(const std::vector<uint8_t>& script)
{
    std::vector<uint8_t> payload{0x00};
    payload.insert(payload.end(), script.begin(), script.end());
    return payload;
}

}  // namespace

// A Request that meets a full output queue used to run and then fail to
// write its Response, which dropped the connection after the side effect.
// It must wait instead, and run exactly once when a block frees up.
TEST(RemotePendingIncoming, FullOutputHoldsSyncRequestUntilServiceDrains)
{
    HeldRequestRig rig;
    GatedWireSink wire_tx{rig.pair.wire_ba.sink()};
    remote::RemoteServerAdapter adapter{rig.pair.enc_b, rig.pair.dec_b, rig.pair.wire_ab.source(), wire_tx};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &rig.handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &rig.handler);

    rig.fillOutput(data::BlockSource::kMaxBlocks);
    const auto payload = requestPayload(rig.script);
    ASSERT_TRUE(rig.pair.enc_a.writeFrame(frame::Kind::Request, 5, {payload.data(), payload.size()}).has_value());
    pumpValue(rig.pair.enc_a);
    SessionPair::transfer(rig.pair.enc_a.output(), rig.pair.wire_ab.sink());

    for (int i = 0; i < 3; ++i) {
        auto serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << "i=" << i << " err=" << error::toString(serviced.error());
        EXPECT_EQ(rig.bus.transfer_calls, 0u) << "ran without an output block for its reply";
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 1u);
        EXPECT_EQ(rig.outputBlocks(), data::BlockSource::kMaxBlocks);
    }

    wire_tx.open = true;
    for (int i = 0; i < 100 && rig.hostCount(frame::Kind::Response, 5) == 0; ++i) {
        auto serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << "i=" << i << " err=" << error::toString(serviced.error());
        pumpValue(rig.pair.dec_a, rig.pair.wire_ba.source());
    }
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 5), 1u);
    EXPECT_EQ(rig.bus.transfer_calls, 1u);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
    EXPECT_TRUE(rig.activeSeqs().empty());
}

// HelloReq also needs a block for HelloResp. It ends the old session at
// once, so a Request still held for that session is dropped, not run.
TEST(RemotePendingIncoming, FullOutputHoldsHelloAndDropsOldHeldRequest)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    const uint32_t old_epoch = rig.handler.epoch();

    auto held = rig.request(1);
    ASSERT_TRUE(held.has_value()) << error::toString(held.error());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);

    auto hello = rig.frame(frame::Kind::HelloReq, 2);
    ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 1u) << "only the HelloReq stays held";
    EXPECT_NE(rig.handler.epoch(), old_epoch);
    EXPECT_TRUE(rig.activeSeqs().empty());

    auto polled = rig.poll();
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 1u);

    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 2), 0u);
    polled = rig.poll();
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    rig.drainToHost();

    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 2), 1u);
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 1), 0u);
    EXPECT_EQ(rig.hostCount(frame::Kind::Control, 1), 0u);
    EXPECT_EQ(rig.bus.transfer_calls, 0u) << "a request of the ended session ran";
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
}

// Data stops at 30 blocks and Credit at 31, so a queue can sit at 31 for
// as long as the wire is slow. The last block belongs to replies: neither
// a Request nor a HelloReq may wait for the Data ceiling to clear.
TEST(RemotePendingIncoming, LastOutputBlockServesRequestAndHelloAtDataCeiling)
{
    const auto fill_to_ceiling = [](HeldRequestRig& rig) {
        const uint8_t byte = 0x5A;
        for (size_t i = 0; i < data::BlockSource::kMaxBlocks - data::detail::kReservedControlBlocks; ++i) {
            ASSERT_TRUE(rig.pair.enc_b.writeFrame(frame::Kind::Data, 9, {&byte, 1}).has_value());
        }
        ASSERT_FALSE(data::detail::hasMuxOutputRoom(rig.pair.enc_b.output()));
        ASSERT_TRUE(rig.pair.enc_b.writeFrame(frame::Kind::Credit, 4, {}).has_value());
        ASSERT_EQ(rig.outputBlocks(), data::BlockSource::kMaxBlocks - 1);
    };

    {
        HeldRequestRig rig;
        fill_to_ceiling(rig);
        auto handled = rig.request(3);
        ASSERT_TRUE(handled.has_value()) << error::toString(handled.error());
        EXPECT_EQ(rig.bus.transfer_calls, 1u);
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
        EXPECT_EQ(rig.outputBlocks(), data::BlockSource::kMaxBlocks);
        rig.drainToHost();
        EXPECT_EQ(rig.hostCount(frame::Kind::Response, 3), 1u);
    }
    {
        HeldRequestRig rig;
        fill_to_ceiling(rig);
        auto handled = rig.frame(frame::Kind::HelloReq, 4);
        ASSERT_TRUE(handled.has_value()) << error::toString(handled.error());
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
        EXPECT_EQ(rig.outputBlocks(), data::BlockSource::kMaxBlocks);
        rig.drainToHost();
        EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 4), 1u);
    }
    {
        // Held first, then released by a single freed block while the
        // queue is back at the Data/Credit ceiling.
        HeldRequestRig rig;
        rig.fillOutput(data::BlockSource::kMaxBlocks);
        ASSERT_TRUE(rig.request(6).has_value());
        ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
        rig.drainToHost();
        fill_to_ceiling(rig);
        auto polled = rig.poll();
        ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
        EXPECT_EQ(rig.bus.transfer_calls, 1u);
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
        rig.drainToHost();
        EXPECT_EQ(rig.hostCount(frame::Kind::Response, 6), 1u);
    }
}

// Holding a Request must not hold the decoder: Credit is what lets the
// wire drain again, and stream Data and Ping belong to other work.
TEST(RemotePendingIncoming, HeldRequestDoesNotStopCreditDataOrPingDecode)
{
    HeldRequestRig rig;
    GatedWireSink wire_tx{rig.pair.wire_ba.sink()};
    remote::RemoteServerAdapter adapter{rig.pair.enc_b, rig.pair.dec_b, rig.pair.wire_ab.source(), wire_tx};
    adapter.setHandler(&remote::RemoteServerHandler::handler, &rig.handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &rig.handler);
    // A direct Sink, not a block stream: the full output queue holds the
    // shared block pool, and this test is about the decoder, not memory.
    constexpr uint8_t kStream = 7;
    uint8_t rx_buf[8]{};
    data::MemorySink rx_sink{rx_buf, sizeof(rx_buf)};
    ASSERT_TRUE(rig.pair.dec_b.setSink(kStream, rx_sink));

    rig.fillOutput(data::BlockSource::kMaxBlocks);
    const auto payload = requestPayload(rig.script);
    ASSERT_TRUE(rig.pair.enc_a.writeFrame(frame::Kind::Request, 5, {payload.data(), payload.size()}).has_value());
    pumpValue(rig.pair.enc_a);
    SessionPair::transfer(rig.pair.enc_a.output(), rig.pair.wire_ab.sink());
    auto serviced = adapter.service();
    ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);

    const uint8_t data_bytes[] = {0x11, 0x22, 0x33};
    ASSERT_TRUE(rig.pair.enc_a.writeFrame(frame::Kind::Ping, 0x21, {}).has_value());
    ASSERT_TRUE(rig.pair.enc_a.writeFrame(frame::Kind::Credit, 5, {}).has_value());
    ASSERT_TRUE(rig.pair.enc_a.writeFrame(frame::Kind::Data, kStream, {data_bytes, sizeof(data_bytes)}).has_value());
    pumpValue(rig.pair.enc_a);
    SessionPair::transfer(rig.pair.enc_a.output(), rig.pair.wire_ab.sink());

    serviced = adapter.service();
    ASSERT_TRUE(serviced.has_value()) << error::toString(serviced.error());
    EXPECT_EQ(rig.pair.enc_b.remoteCredit(), 5u) << "Credit behind a held Request was not applied";
    ASSERT_EQ(rx_sink.written(), sizeof(data_bytes)) << "Data behind a held Request was not delivered";
    EXPECT_EQ(std::memcmp(rx_buf, data_bytes, sizeof(data_bytes)), 0);
    auto unread = rig.pair.wire_ab.source().peek(1);
    EXPECT_TRUE(unread.has_value() && unread.value().size == 0) << "decoder stopped behind a held Request";
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 1u);
    EXPECT_EQ(rig.bus.transfer_calls, 0u);

    wire_tx.open = true;
    for (int i = 0; i < 100 && rig.hostCount(frame::Kind::Response, 5) == 0; ++i) {
        serviced = adapter.service();
        ASSERT_TRUE(serviced.has_value()) << "i=" << i << " err=" << error::toString(serviced.error());
        pumpValue(rig.pair.dec_a, rig.pair.wire_ba.source());
    }
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 5), 1u);
    EXPECT_EQ(rig.bus.transfer_calls, 1u);
}

// A held Request is delayed, not lost: Pong has to keep listing its seq
// or the host reads the silence as a dropped request and gives up.
TEST(RemotePendingIncoming, PongListsHeldRequestSeq)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    ASSERT_TRUE(rig.request(9).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
    EXPECT_EQ(rig.activeSeqs(), std::vector<uint8_t>{9});

    // Free the queue without polling, so the request is still held when
    // the Ping arrives.
    rig.drainToHost();
    ASSERT_TRUE(rig.frame(frame::Kind::Ping, 0x31).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
    rig.drainToHost();
    const CapturedMuxFrame* pong = nullptr;
    for (const auto& f : rig.host_frames.frames) {
        if (f.kind == frame::Kind::Pong && f.seq == 0x31) pong = &f;
    }
    ASSERT_NE(pong, nullptr);
    EXPECT_EQ(pong->payload, std::vector<uint8_t>{9});

    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 9), 1u);
    EXPECT_TRUE(rig.activeSeqs().empty());
}

// The wait budget of a held Request runs from its arrival, like one
// queued for a worker: the host's deadline does not stretch by however
// long the server's output stayed full. Held past the whole budget, the
// request must come back expired instead of starting a fresh wait.
TEST(RemotePendingIncoming, HeldRequestWaitBudgetCountsFromArrival)
{
    remote::Server::Config config;
    config.max_bus_timeout_ms  = 1000;
    constexpr uint32_t kWaitMs = 100;
    constexpr uint32_t kHeldMs = 150;

    const auto reply_status = [](const HeldRequestRig& rig, uint8_t seq) -> result_t<void> {
        for (const auto& f : rig.host_frames.frames) {
            if (f.kind == frame::Kind::Response && f.seq == seq) {
                return remote::detail::decodeResponseStatus({f.payload.data(), f.payload.size()});
            }
        }
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    };

    {
        HeldRequestRig rig{config};
        rig.fillOutput(data::BlockSource::kMaxBlocks);
        ASSERT_TRUE(rig.request(1, kWaitMs * 1000u).has_value());
        ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
        // Sleeping longer only makes the budget more expired, so load
        // cannot fail this.
        std::this_thread::sleep_for(std::chrono::milliseconds(kHeldMs));
        rig.drainToHost();
        ASSERT_TRUE(rig.poll().has_value());
        rig.drainToHost();

        ASSERT_EQ(rig.hostCount(frame::Kind::Response, 1), 1u);
        auto status = reply_status(rig, 1);
        ASSERT_FALSE(status.has_value()) << "a request held past its budget still ran";
        EXPECT_EQ(status.error(), error::error_t::TIMEOUT_ERROR) << error::toString(status.error());
        EXPECT_EQ(rig.bus.transfer_calls, 0u);
        EXPECT_TRUE(rig.activeSeqs().empty());
    }
    {
        // Control: the same request without a hold runs within its budget.
        HeldRequestRig rig{config};
        ASSERT_TRUE(rig.request(1, kWaitMs * 1000u).has_value());
        rig.drainToHost();
        auto status = reply_status(rig, 1);
        EXPECT_TRUE(status.has_value()) << error::toString(status.error());
        EXPECT_EQ(rig.bus.transfer_calls, 1u);
        EXPECT_GT(rig.bus.last_lock_timeout_ms, 0u);
        EXPECT_LE(rig.bus.last_lock_timeout_ms, kWaitMs);
    }
}

// Once anything is held, later requests queue behind it even when they
// could run without an output block (no-response requests).
TEST(RemotePendingIncoming, LaterRequestsDoNotOvertakeHeldRequest)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    ASSERT_TRUE(rig.request(1).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);

    // A no-response request alone would run right away at a full queue.
    ASSERT_TRUE(rig.request(0x82).has_value());
    EXPECT_EQ(rig.bus.transfer_calls, 0u) << "no-response request overtook the held one";
    ASSERT_TRUE(rig.request(3).has_value());
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 3u);
    EXPECT_EQ(rig.activeSeqs(), (std::vector<uint8_t>{1, 3}));

    // One free block: seq 1 runs and takes it, the no-response request
    // needs none, and seq 3 waits again without being skipped.
    rig.drainToHost();
    rig.fillOutput(data::BlockSource::kMaxBlocks - 1);
    ASSERT_TRUE(rig.poll().has_value());
    EXPECT_EQ(rig.bus.transfer_calls, 2u);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 1u);
    EXPECT_EQ(rig.activeSeqs(), std::vector<uint8_t>{3});

    rig.drainToHost();
    EXPECT_EQ(rig.responseOrder(), std::vector<uint8_t>{1});
    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.bus.transfer_calls, 3u);
    EXPECT_EQ(rig.responseOrder(), (std::vector<uint8_t>{1, 3}));
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
}

// The hold queue is fixed-size. A request past its end is refused, and
// must not stay listed in Pong as if a reply were still coming.
TEST(RemotePendingIncoming, OverflowIsRefusedWithoutLeakingActiveSeq)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    std::vector<uint8_t> expected;
    for (uint8_t seq = 1; seq <= remote::RemoteServerHandler::kMaxPendingIncoming; ++seq) {
        auto held = rig.request(seq);
        ASSERT_TRUE(held.has_value()) << "seq=" << static_cast<int>(seq) << " " << error::toString(held.error());
        expected.push_back(seq);
    }
    ASSERT_EQ(rig.handler.pendingIncomingCount(), remote::RemoteServerHandler::kMaxPendingIncoming);

    auto refused = rig.request(40);
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(rig.activeSeqs(), expected);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), remote::RemoteServerHandler::kMaxPendingIncoming);
    EXPECT_EQ(rig.bus.transfer_calls, 0u);

    // The held ones are intact and still run in order.
    rig.drainToHost();
    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.responseOrder(), expected);
    EXPECT_EQ(rig.bus.transfer_calls, expected.size());
    EXPECT_TRUE(rig.activeSeqs().empty());

    // resetConnection() empties the queue along with the active seqs.
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    ASSERT_TRUE(rig.request(50).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
    ASSERT_TRUE(rig.handler.resetConnection().has_value());
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
    EXPECT_TRUE(rig.activeSeqs().empty());
}

// A stream request is followed on the wire by the Data it consumes. Held,
// it has not created its stream yet, and the decoder used to drop that
// Data as stale: the transfer then waited for bytes that were gone. The
// Data has to stay on the wire until the request has run.
TEST(RemotePendingIncoming, HeldStreamRequestKeepsItsDataOnTheWire)
{
    enum class Prior { None, Request, Hello };
    for (const auto prior_kind : {Prior::None, Prior::Request, Prior::Hello}) {
        SCOPED_TRACE(static_cast<int>(prior_kind));
        HeldRequestRig rig;
        RecordingI2SBus i2s_bus{64};
        i2s::AccessConfig i2s_config{};
        i2s_config.sample_rate_hz  = 16000;
        i2s_config.bits_per_sample = 16;
        i2s_config.channels        = 1;
        i2s::TxAccessor i2s_accessor{i2s_bus, i2s_config};
        auto registered = rig.server.registerI2S(0, i2s_accessor);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

        GatedWireSink wire_tx{rig.pair.wire_ba.sink()};
        remote::RemoteServerAdapter adapter{rig.pair.enc_b, rig.pair.dec_b, rig.pair.wire_ab.source(), wire_tx};
        adapter.setHandler(&remote::RemoteServerHandler::handler, &rig.handler);
        adapter.setPollHandler(&remote::RemoteServerHandler::poll, &rig.handler);

        constexpr uint8_t kStream = 3;
        const uint8_t tx[]        = {0x10, 0x21, 0x32, 0x43, 0x54, 0x65};
        std::vector<uint8_t> stream_payload{0x00};
        {
            uint8_t buf[64]{};
            data::MemorySink sink{buf, sizeof(buf)};
            bytecode::BytecodeEncoder encoder{sink};
            auto encoded = encoder.streamTransfer(types::bus_kind_t::I2S, 0, kStream, sizeof(tx), 0, {});
            if (encoded.has_value()) encoded = encoder.end();
            ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
            stream_payload.insert(stream_payload.end(), buf, buf + sink.written());
        }

        if (prior_kind == Prior::Hello) {
            // Start the same transfer in the old session and leave it waiting for Data.
            auto old = handleScript(rig.handler, 5, {stream_payload.data() + 1, stream_payload.size() - 1},
                                    rig.pair.enc_b, rig.pair.dec_b, 500000);
            ASSERT_TRUE(old.has_value()) << error::toString(old.error());
            ASSERT_TRUE(rig.server.hasPendingStreams());
        }
        rig.fillOutput(data::BlockSource::kMaxBlocks);
        auto& host = rig.pair.enc_a;
        if (prior_kind == Prior::Hello) {
            auto hello = host.writeFrame(frame::Kind::HelloReq, 6, {});
            ASSERT_TRUE(hello.has_value()) << error::toString(hello.error());
        } else if (prior_kind == Prior::Request) {
            const auto prior = requestPayload(rig.script);
            ASSERT_TRUE(host.writeFrame(frame::Kind::Request, 6, {prior.data(), prior.size()}).has_value());
        }
        ASSERT_TRUE(
            host.writeFrame(frame::Kind::Request, 7, {stream_payload.data(), stream_payload.size()}).has_value());
        ASSERT_TRUE(host.writeFrame(frame::Kind::Data, kStream, {tx, 4}).has_value());
        ASSERT_TRUE(host.writeFrame(frame::Kind::Data, kStream, {tx + 4, sizeof(tx) - 4}).has_value());
        pumpValue(host);
        SessionPair::transfer(host.output(), rig.pair.wire_ab.sink());

        for (int i = 0; i < 3; ++i) {
            auto serviced = adapter.service();
            ASSERT_TRUE(serviced.has_value()) << "i=" << i << " err=" << error::toString(serviced.error());
        }
        ASSERT_EQ(rig.handler.pendingIncomingCount(), prior_kind == Prior::None ? 1u : 2u);
        EXPECT_TRUE(i2s_bus.bytes.empty());
        auto unread = rig.pair.wire_ab.source().peek(1);
        ASSERT_TRUE(unread.has_value());
        EXPECT_NE(unread.value().size, 0u) << "Data for the stream of a held request was taken off the wire";

        wire_tx.open = true;
        for (int i = 0; i < 500 && rig.hostCount(frame::Kind::Response, 7) == 0; ++i) {
            auto serviced = adapter.service();
            ASSERT_TRUE(serviced.has_value()) << "i=" << i << " err=" << error::toString(serviced.error());
            pumpValue(rig.pair.dec_a, rig.pair.wire_ba.source());
        }
        ASSERT_EQ(rig.hostCount(frame::Kind::Response, 7), 1u) << "stream transfer never completed";
        EXPECT_EQ(i2s_bus.bytes, std::vector<uint8_t>(tx, tx + sizeof(tx)));
        for (const auto& f : rig.host_frames.frames) {
            if (f.kind == frame::Kind::Response && f.seq == 7) {
                auto status = remote::detail::decodeResponseStatus({f.payload.data(), f.payload.size()});
                EXPECT_TRUE(status.has_value()) << error::toString(status.error());
            }
        }
        if (prior_kind == Prior::Hello) {
            EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 6), 1u);
            EXPECT_EQ(rig.responseOrder(), std::vector<uint8_t>{7});
        } else if (prior_kind == Prior::Request) {
            EXPECT_EQ(rig.responseOrder(), (std::vector<uint8_t>{6, 7}));
            EXPECT_EQ(rig.bus.transfer_calls, 1u);
        }
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
        // Nothing is held any more, so Data for an unknown stream is
        // dropped again instead of stalling the decoder.
        ASSERT_TRUE(host.writeFrame(frame::Kind::Data, kStream, {tx, 2}).has_value());
        ASSERT_TRUE(host.writeFrame(frame::Kind::Ping, 0x44, {}).has_value());
        pumpValue(host);
        SessionPair::transfer(host.output(), rig.pair.wire_ab.sink());
        for (int i = 0; i < 100 && rig.hostCount(frame::Kind::Pong, 0x44) == 0; ++i) {
            ASSERT_TRUE(adapter.service().has_value());
            pumpValue(rig.pair.dec_a, rig.pair.wire_ba.source());
        }
        EXPECT_EQ(rig.hostCount(frame::Kind::Pong, 0x44), 1u) << "decoder still stalls on the stream";
    }
}

TEST(RemotePendingIncoming, DirectScriptDefersNestedRequestsAndPoll)
{
    HeldRequestRig rig;
    rig.bus.on_transfer = [&] {
        auto nested = rig.request(2);
        ASSERT_TRUE(nested.has_value()) << error::toString(nested.error());
        auto silent = rig.request(0x83);
        ASSERT_TRUE(silent.has_value()) << error::toString(silent.error());
        auto polled = rig.poll();
        ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
        EXPECT_EQ(rig.handler.pendingIncomingCount(), 2u);
        EXPECT_EQ(rig.bus.transfer_calls, 1u);
        EXPECT_EQ(rig.outputBlocks(), 0u);
    };
    auto outer = rig.request(1);
    ASSERT_TRUE(outer.has_value()) << error::toString(outer.error());
    ASSERT_EQ(rig.bus.transfer_calls, 1u);
    auto polled = rig.poll();
    ASSERT_TRUE(polled.has_value()) << error::toString(polled.error());
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
    EXPECT_EQ(rig.bus.transfer_calls, 3u);
    rig.drainToHost();
    EXPECT_EQ(rig.responseOrder(), (std::vector<uint8_t>{1, 2}));
}

TEST(RemotePendingIncoming, NestedPingLeavesLastBlockForDirectScript)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks - 1);
    rig.bus.on_transfer = [&] {
        auto ping = rig.frame(frame::Kind::Ping, 2);
        ASSERT_TRUE(ping.has_value()) << error::toString(ping.error());
        EXPECT_EQ(rig.outputBlocks(), data::BlockSource::kMaxBlocks - 1);
    };
    auto outer = rig.request(1);
    ASSERT_TRUE(outer.has_value()) << error::toString(outer.error());
    ASSERT_EQ(rig.bus.transfer_calls, 1u);
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Pong, 2), 0u);
    ASSERT_EQ(rig.hostCount(frame::Kind::Response, 1), 1u);
    for (const auto& f : rig.host_frames.frames) {
        if (f.kind != frame::Kind::Response || f.seq != 1) continue;
        auto status = remote::detail::decodeResponseStatus({f.payload.data(), f.payload.size()});
        EXPECT_TRUE(status.has_value()) << error::toString(status.error());
    }
}

// A wire service pumped from inside a bus transfer can deliver frames, and
// call poll(), while a script is running. A HelloReq arriving that way
// ends the session but must not reset it under the running script, and
// poll() must not run queue entries a second time.
TEST(RemotePendingIncoming, HelloAndPollFromInsideRunningScriptAreDeferred)
{
    HeldRequestRig rig;
    size_t held_inside  = SIZE_MAX;
    bool hello_ok       = false;
    bool poll_ok        = false;
    rig.bus.on_transfer = [&] {
        hello_ok    = rig.frame(frame::Kind::HelloReq, 9).has_value();
        poll_ok     = rig.poll().has_value();
        held_inside = rig.handler.pendingIncomingCount();
    };
    // The output has room: only the running script keeps the Hello back.
    ASSERT_TRUE(rig.request(1).has_value());
    EXPECT_TRUE(hello_ok);
    EXPECT_TRUE(poll_ok);
    EXPECT_EQ(held_inside, 1u) << "Hello ran (or was run by poll) under the script";
    EXPECT_EQ(rig.bus.transfer_calls, 1u);
    EXPECT_TRUE(rig.activeSeqs().empty());
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 1), 0u) << "reply of the ended session leaked";
    EXPECT_EQ(rig.hostCount(frame::Kind::Control, 1), 0u);
    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 9), 0u);

    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 9), 1u);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
}

// The same from the queue: the entry being run survives the Hello that
// ends its session, the entries behind it do not, and a request of the new
// session that reuses the running seq keeps its place in Pong.
TEST(RemotePendingIncoming, HelloDuringHeldRequestRunKeepsNewSessionSeq)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    ASSERT_TRUE(rig.request(1).has_value());
    ASSERT_TRUE(rig.request(2).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 2u);
    rig.drainToHost();

    bool inside_ok = false;
    std::vector<uint8_t> active_inside;
    rig.bus.on_transfer = [&] {
        inside_ok = rig.frame(frame::Kind::HelloReq, 9).has_value();
        // New session, same seq as the request that is still running.
        inside_ok     = rig.request(1).has_value() && inside_ok;
        inside_ok     = rig.poll().has_value() && inside_ok;
        active_inside = rig.activeSeqs();
        // Keep the Hello held when the script returns, so the state in
        // between can be observed.
        rig.fillOutput(data::BlockSource::kMaxBlocks);
    };
    ASSERT_TRUE(rig.poll().has_value());
    EXPECT_TRUE(inside_ok);
    EXPECT_EQ(active_inside, std::vector<uint8_t>{1});
    EXPECT_EQ(rig.bus.transfer_calls, 1u) << "the old held request behind the running one ran";
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 2u) << "expected the Hello and the new request";
    EXPECT_EQ(rig.activeSeqs(), std::vector<uint8_t>{1}) << "the finished old request retired the new seq";

    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 1), 0u) << "reply of the ended session leaked";
    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 9), 0u);
    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();

    EXPECT_EQ(rig.hostCount(frame::Kind::HelloResp, 9), 1u);
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 1), 1u);
    EXPECT_EQ(rig.hostCount(frame::Kind::Response, 2), 0u);
    EXPECT_EQ(rig.bus.transfer_calls, 2u);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
    EXPECT_TRUE(rig.activeSeqs().empty());
    size_t hello_at = 0, reply_at = 0;
    for (size_t i = 0; i < rig.host_frames.frames.size(); ++i) {
        const auto& f = rig.host_frames.frames[i];
        if (f.kind == frame::Kind::HelloResp && f.seq == 9) hello_at = i;
        if (f.kind == frame::Kind::Response && f.seq == 1) reply_at = i;
    }
    EXPECT_LT(hello_at, reply_at);
}

// A handler with no server answers INVALID_STATE. Held, that request is
// registered as active like any other, and its reply has to retire it; a
// no-response request gets no reply at all.
TEST(RemotePendingIncoming, MissingServerReplyRetiresHeldSeq)
{
    HeldRequestRig rig;
    rig.handler.server = nullptr;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    ASSERT_TRUE(rig.request(4).has_value());
    ASSERT_EQ(rig.handler.pendingIncomingCount(), 1u);
    EXPECT_EQ(rig.activeSeqs(), std::vector<uint8_t>{4});

    rig.drainToHost();
    ASSERT_TRUE(rig.poll().has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Control, 4), 1u);
    EXPECT_TRUE(rig.activeSeqs().empty()) << "seq of an answered request is still listed";

    ASSERT_TRUE(rig.request(0x85).has_value());
    rig.drainToHost();
    EXPECT_EQ(rig.hostCount(frame::Kind::Control, 0x85), 0u);
    EXPECT_EQ(rig.handler.pendingIncomingCount(), 0u);
}

// A request refused because the hold queue is full shares its seq with
// one that is running or held. Refusing it must not retire that one.
TEST(RemotePendingIncoming, RefusedDuplicateSeqKeepsTheHeldOneActive)
{
    HeldRequestRig rig;
    rig.fillOutput(data::BlockSource::kMaxBlocks);
    for (uint8_t seq = 1; seq <= remote::RemoteServerHandler::kMaxPendingIncoming; ++seq) {
        ASSERT_TRUE(rig.request(seq).has_value());
    }
    const auto before = rig.activeSeqs();
    auto refused      = rig.request(2);
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(rig.activeSeqs(), before);
}
