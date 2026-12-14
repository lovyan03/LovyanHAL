// SPDX-License-Identifier: MIT
#include "test_mux_remote_fixture.hpp"

#include <lhal/v2/hal/bytecode/bytecode_constexpr.hpp>

using namespace test_mux_remote;

namespace {

class RecordingSPIBus : public SplitRxSPIBus {
public:
    RecordingSPIBus() : SplitRxSPIBus{0}
    {
    }

    error::error_t next_error = error::error_t::OK;
    std::vector<uint32_t> commands;

protected:
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        commands.push_back(desc.command);
        if (next_error != error::error_t::OK) {
            const auto result = next_error;
            next_error        = error::error_t::OK;
            return lhal::v2::make_unexpected(result);
        }
        return SplitRxSPIBus::transferBackend(context, desc, src, tx_len, dst, rx_len);
    }
};

struct CountingServer {
    remote::RemoteServerHandler handler;
    size_t requests = 0;

    static result_t<void> handle(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                 data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
    {
        auto& self = *static_cast<CountingServer*>(ctx);
        if (kind == frame::Kind::Request) ++self.requests;
        return remote::RemoteServerHandler::handler(&self.handler, kind, seq, payload, enc, dec);
    }
};

struct RunScriptRig {
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    uint8_t scratch[remote::kMaxScriptSize]{};
    RecordingSPIBus spi_bus;
    spi::MasterAccessor spi_accessor{spi_bus, spi::MasterAccessConfig{}};
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};
    CountingServer counted;

    RunScriptRig()
    {
        counted.handler.server = &server;
        EXPECT_TRUE(server.registerSPI(0, spi_accessor).has_value());
        adapter.setHandler(&CountingServer::handle, &counted);
        adapter.setPollHandler(&remote::RemoteServerHandler::poll, &counted.handler);
        session.setPeerPoll(
            [](void* ctx) {
                auto& a = *static_cast<remote::RemoteServerAdapter*>(ctx);
                (void)a.service();
            },
            &adapter);
    }
};

uint32_t g_host_delay_ms  = 0;
size_t g_host_delay_calls = 0;

void recordHostDelay(uint32_t ms)
{
    g_host_delay_ms += ms;
    ++g_host_delay_calls;
}

TEST(MuxRemoteRunScript, SplitsLongConstDelayAndPreservesInput)
{
    namespace cx                  = bytecode::cx;
    static constexpr auto kScript = cx::makeScript(cx::spiSeq(0, cx::cmd(0x11), cx::delayMs<130>(), cx::cmd(0x29)));
    const auto original           = kScript.bytes;
    RunScriptRig rig;
    g_host_delay_ms    = 0;
    g_host_delay_calls = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript(kScript.span(), config);
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(kScript.bytes, original);
    EXPECT_EQ(rig.counted.requests, 2u);
    EXPECT_EQ(g_host_delay_calls, 1u);
    EXPECT_EQ(g_host_delay_ms, 130u);
    EXPECT_EQ(rig.spi_bus.commands, (std::vector<uint32_t>{0x11, 0x29}));
}

TEST(MuxRemoteRunScript, StopsBeforeHostDelayAndLaterChunksWhenAnEarlierRequestFails)
{
    namespace cx                  = bytecode::cx;
    static constexpr auto kScript = cx::makeScript(cx::spiSeq(0, cx::cmd(0x11), cx::delayMs<130>(), cx::cmd(0x29)));
    RunScriptRig rig;
    rig.spi_bus.next_error = error::error_t::IO_ERROR;
    g_host_delay_ms        = 0;
    g_host_delay_calls     = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript(kScript.span(), config);
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(rig.counted.requests, 1u);
    EXPECT_EQ(rig.spi_bus.commands, (std::vector<uint32_t>{0x11}));
    EXPECT_EQ(g_host_delay_calls, 0u);
}

TEST(MuxRemoteRunScript, KeepsShortDelaysInOneRemoteRequest)
{
    namespace cx                  = bytecode::cx;
    static constexpr auto kScript = cx::makeScript(cx::delayMs<10>(), cx::delayUs<50>());
    RunScriptRig rig;
    g_host_delay_ms    = 0;
    g_host_delay_calls = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript(kScript.span(), config);
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(rig.counted.requests, 1u);
    EXPECT_EQ(g_host_delay_calls, 0u);
    EXPECT_EQ(g_host_delay_ms, 0u);
}

TEST(MuxRemoteRunScript, SplitsWhenCumulativeRemoteDelayExceedsBudget)
{
    namespace cx                  = bytecode::cx;
    static constexpr auto kScript = cx::makeScript(cx::delayMs<30>(), cx::delayMs<30>());
    RunScriptRig rig;
    g_host_delay_calls = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript(kScript.span(), config);
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(rig.counted.requests, 2u);
    EXPECT_EQ(g_host_delay_calls, 0u);
}

template <size_t N>
std::array<uint8_t, N> makeUnknownScript()
{
    static_assert(N >= 3 && (N % 2) == 1, "odd scripts use one three-byte instruction");
    std::array<uint8_t, N> script{};
    size_t at    = 0;
    script[at++] = 2;
    script[at++] = 0x01;
    script[at++] = 0xA5;
    while (at < N) {
        script[at++] = 1;
        script[at++] = 0x01;
    }
    return script;
}

TEST(MuxRemoteRunScript, UsesFullRequestPayloadForUnterminatedScriptAndSplitsBeyondIt)
{
    auto boundary = makeUnknownScript<251>();
    RunScriptRig exact;
    auto run = exact.session.runScript({boundary.data(), boundary.size()});
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(exact.counted.requests, 1u);

    std::array<uint8_t, 252> oversized{};
    for (size_t at = 0; at < oversized.size(); at += 2) {
        oversized[at]     = 1;
        oversized[at + 1] = 0x01;
    }
    RunScriptRig split;
    run = split.session.runScript({oversized.data(), oversized.size()});
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(split.counted.requests, 2u);
}

TEST(MuxRemoteRunScript, PrevalidatesTheWholeScriptBeforeSending)
{
    // The long delay would flush the first chunk and call the host before
    // discovering the final truncated instruction in a single-pass replay.
    const uint8_t truncated_after_valid[] = {2, static_cast<uint8_t>(bytecode::OpCode::DelayMs), 10,
                                             2, static_cast<uint8_t>(bytecode::OpCode::DelayMs), 130,
                                             2, static_cast<uint8_t>(bytecode::OpCode::DelayMs)};
    RunScriptRig truncated;
    remote::ScriptRunConfig config;
    config.delay_fn    = &recordHostDelay;
    g_host_delay_calls = 0;
    auto run           = truncated.session.runScript({truncated_after_valid, sizeof(truncated_after_valid)}, config);
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(truncated.counted.requests, 0u);
    EXPECT_EQ(g_host_delay_calls, 0u);

    const uint8_t short_lenvar[] = {0xFD, 0x01};
    RunScriptRig short_prefix;
    run = short_prefix.session.runScript({short_lenvar, sizeof(short_lenvar)});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(short_prefix.counted.requests, 0u);

    const uint8_t reserved_lenvar[] = {0xFF};
    RunScriptRig reserved_prefix;
    run = reserved_prefix.session.runScript({reserved_lenvar, sizeof(reserved_lenvar)});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::PROTOCOL_ERROR);
    EXPECT_EQ(reserved_prefix.counted.requests, 0u);
}

TEST(MuxRemoteRunScript, RejectsOversizedInstructionAndRemoteOnlyDelayBeforeSending)
{
    std::array<uint8_t, 252> oversized_instruction{};
    oversized_instruction[0] = 0xFD;
    oversized_instruction[1] = 249;
    oversized_instruction[2] = 0;
    oversized_instruction[3] = 0x01;
    RunScriptRig oversized;
    auto run = oversized.session.runScript({oversized_instruction.data(), oversized_instruction.size()});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(oversized.counted.requests, 0u);

    uint8_t delay_script[32]{};
    data::MemorySink delay_sink{delay_script, sizeof(delay_script)};
    bytecode::BytecodeEncoder delay_encoder{delay_sink};
    ASSERT_TRUE(delay_encoder.delayUs(60000).has_value());
    ASSERT_TRUE(delay_encoder.end().has_value());
    RunScriptRig delay;
    run = delay.session.runScript({delay_script, delay_sink.written()});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(delay.counted.requests, 0u);

    uint8_t wait_script[32]{};
    data::MemorySink wait_sink{wait_script, sizeof(wait_script)};
    bytecode::BytecodeEncoder wait_encoder{wait_sink};
    ASSERT_TRUE(wait_encoder.i2cWaitReady(0, 60000, 100).has_value());
    ASSERT_TRUE(wait_encoder.end().has_value());
    RunScriptRig wait;
    run = wait.session.runScript({wait_script, wait_sink.written()});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(wait.counted.requests, 0u);
}

TEST(MuxRemoteRunScript, RejectsSplitInsideOpenBusAccess)
{
    uint8_t script[64]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(encoder.delayMs(100).has_value());
    ASSERT_TRUE(encoder.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    RunScriptRig rig;
    g_host_delay_ms    = 0;
    g_host_delay_calls = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript({script, sink.written()}, config);
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(rig.counted.requests, 0u);
    EXPECT_EQ(g_host_delay_calls, 0u);
}

TEST(MuxRemoteRunScript, TracksOpenBusAccessByBusId)
{
    uint8_t script[64]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(encoder.busAccessEnd(types::bus_kind_t::SPI, 1).has_value());
    ASSERT_TRUE(encoder.delayMs(100).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    RunScriptRig rig;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript({script, sink.written()}, config);
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(rig.counted.requests, 0u);
}

TEST(MuxRemoteRunScript, RejectsUnclosedBusAccessAtEndOfScript)
{
    uint8_t script[16]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    RunScriptRig rig;

    auto run = rig.session.runScript({script, sink.written()});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(rig.counted.requests, 0u);
}

TEST(MuxRemoteRunScript, IgnoresBytesAfterExplicitTerminator)
{
    const uint8_t script[] = {2, static_cast<uint8_t>(bytecode::OpCode::DelayMs), 10, 0,
                              2, static_cast<uint8_t>(bytecode::OpCode::DelayMs), 100};
    RunScriptRig rig;
    g_host_delay_calls = 0;
    remote::ScriptRunConfig config;
    config.max_remote_delay_ms = 50;
    config.delay_fn            = &recordHostDelay;

    auto run = rig.session.runScript({script, sizeof(script)}, config);
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    EXPECT_EQ(rig.counted.requests, 1u);
    EXPECT_EQ(g_host_delay_calls, 0u);
}

}  // namespace
