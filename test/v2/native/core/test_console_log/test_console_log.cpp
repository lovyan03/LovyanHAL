// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <LovyanHAL.hpp>
#include <lhal/v2/hal/diag.hpp>

#include <algorithm>
#include <string>
#include <thread>
#include <vector>

namespace {
namespace hal     = lhal::v2;
namespace console = hal::console;
namespace log     = hal::log;

using Output = std::vector<std::string>;

void capture(const uint8_t* bytes, size_t size, void* context)
{
    static_cast<Output*>(context)->emplace_back(reinterpret_cast<const char*>(bytes), size);
}

TEST(ConsoleDefault, NoOutputUntilEnabledAndStdoutAfterBegin)
{
    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    console::printf("hidden");
    console::print("hidden");
    LHAL_LOGE("test", "hidden");
    hal::detail::diagLog("test.cpp", 1, "test", "hidden");
    EXPECT_EQ(::testing::internal::GetCapturedStdout(), "");
    EXPECT_EQ(::testing::internal::GetCapturedStderr(), "");

    auto ready = console::begin();
    ASSERT_TRUE(ready.has_value()) << hal::error::toString(ready.error());
    ::testing::internal::CaptureStdout();
    console::printf("stdout");
    console::end();
    console::printf("hidden");
    EXPECT_EQ(::testing::internal::GetCapturedStdout(), "stdout");
}

class ConsoleLog : public ::testing::Test {
protected:
    void TearDown() override
    {
        console::end();
        log::setLevel(log::Level::Info);
        log::setRecordHandler(nullptr);
        hal::diag::setSink(nullptr);
    }
};

TEST_F(ConsoleLog, WritesExactBytesAndAddsNoLineEnding)
{
    Output output;
    console::setOutput(capture, &output);
    const uint8_t raw[] = {'a', 0, 'b'};
    console::write(raw, sizeof(raw));
    console::printf("%s:%d", "result", 42);
    ASSERT_EQ(output.size(), 2u);
    EXPECT_EQ(output[0], std::string("a\0b", 3));
    EXPECT_EQ(output[1], "result:42");
}

TEST_F(ConsoleLog, PrintWritesVerbatimUntilNulAndSkipsEmptyInput)
{
    Output output;
    console::setOutput(capture, &output);
    console::print(nullptr);
    console::print("");
    console::print("100%%");
    console::print("first\0ignored");
    ASSERT_EQ(output.size(), 2u);
    EXPECT_EQ(output[0], "100%%");
    EXPECT_EQ(output[1], "first");
}

TEST_F(ConsoleLog, RuntimeAndCompileTimeLevelsSuppressEvaluation)
{
    Output output;
    console::setOutput(capture, &output);
    EXPECT_EQ(log::level(), log::Level::Info);
    log::setLevel(log::Level::Warn);
    int evaluations = 0;
    LHAL_LOGI("test", "%d", ++evaluations);
    LHAL_LOGW("test", "%d", ++evaluations);
    log::setLevel(log::Level::Verbose);
    LHAL_LOGD("test", "%d", ++evaluations);
    LHAL_LOGV("test", "%d", ++evaluations);
    ASSERT_EQ(output.size(), 1u);
    EXPECT_EQ(output[0], "[W][test] 1\n");
    EXPECT_EQ(evaluations, 1);
}

struct Recorded {
    log::Level level = log::Level::None;
    std::string tag;
    std::string message;
    const char* file = nullptr;
    int line         = 0;
    size_t calls     = 0;
};

void record(const log::Record& event, void* context)
{
    auto& value = *static_cast<Recorded*>(context);
    value.level = event.level;
    value.tag   = event.tag;
    EXPECT_EQ(event.message[event.size], '\0');
    value.message.assign(event.message, event.size);
    value.file = event.file;
    value.line = event.line;
    ++value.calls;
    console::printf("handler");
}

TEST_F(ConsoleLog, RecordHandlerCanWriteAndNullRestoresDefault)
{
    Output output;
    Recorded recorded;
    console::setOutput(capture, &output);
    log::setRecordHandler(record, &recorded);
    LHAL_LOGE("tag", "a%cb", 0);
    EXPECT_EQ(recorded.level, log::Level::Error);
    EXPECT_EQ(recorded.tag, "tag");
    EXPECT_EQ(recorded.message, std::string("a\0b", 3));
    EXPECT_EQ(recorded.file, nullptr);
    EXPECT_EQ(recorded.line, 0);
    EXPECT_EQ(recorded.calls, 1u);
    log::setRecordHandler(nullptr);
    LHAL_LOGI("tag", "restored");
    ASSERT_EQ(output.size(), 2u);
    EXPECT_EQ(output[0], "handler");
    EXPECT_EQ(output[1], "[I][tag] restored\n");
}

TEST_F(ConsoleLog, UserCallbacksCanChangeTheirOwnRegistration)
{
    Output output;
    console::setOutput(capture, &output);
    // Install a handler that replaces itself and the active byte callback.
    log::setRecordHandler(
        [](const log::Record&, void* context) {
            log::setRecordHandler(nullptr);
            console::setOutput(
                [](const uint8_t* bytes, size_t size, void* out_ctx) {
                    capture(bytes, size, out_ctx);
                    console::end();
                },
                context);
        },
        &output);
    LHAL_LOGI("test", "intercepted");
    LHAL_LOGI("test", "restored");
    LHAL_LOGI("test", "hidden");
    ASSERT_EQ(output.size(), 1u);
    EXPECT_EQ(output[0], "[I][test] restored\n");
}

TEST_F(ConsoleLog, EndStopsBytesAndRecords)
{
    Output output;
    Recorded recorded;
    console::setOutput(capture, &output);
    log::setRecordHandler(record, &recorded);
    console::end();
    int evaluations = 0;
    console::printf("hidden");
    const uint8_t byte = 'x';
    console::write(&byte, 1);
    LHAL_LOGE("test", "%d", ++evaluations);
    hal::detail::diagLog("test.cpp", 1, "test", "hidden");
    EXPECT_TRUE(output.empty());
    EXPECT_EQ(recorded.calls, 0u);
    EXPECT_EQ(evaluations, 0);
    console::setOutput(capture, &output);
    LHAL_LOGE("test", "visible");
    EXPECT_EQ(recorded.calls, 1u);
}

class ChunkSink : public hal::data::Sink {
public:
    hal::result_t<hal::data::DataSpan> reserve(size_t size) override
    {
        if (!accepting) return hal::data::DataSpan{};
        if (reenter) {
            LHAL_LOGE("test", "nested log");
            hal::detail::diagLog("test.cpp", 2, "test", "nested diagnostic");
            console::printf("nested display");
            console::print("nested text");
        }
        return hal::data::DataSpan{scratch, std::min(size, sizeof(scratch))};
    }

    hal::result_t<void> commit(size_t size) override
    {
        committed.append(reinterpret_cast<const char*>(scratch), size);
        return {};
    }

    bool closed() const override
    {
        return false;
    }

    bool accepting = true;
    bool reenter   = false;
    uint8_t scratch[3]{};
    std::string committed;
};

TEST_F(ConsoleLog, SinkDropsSameTaskReentryForAllOutput)
{
    ChunkSink sink;
    sink.reenter = true;
    console::setOutput(sink);
    LHAL_LOGI("test", "normal");
    EXPECT_EQ(sink.committed, "[I][test] normal\n");
}

class UartOutputBus : public hal::uart::IBus {
public:
    std::string sent;

protected:
    hal::result_t<size_t> writeBackend(hal::bus::OperationContext<hal::uart::AccessConfig>&, hal::data::Source* source,
                                       size_t size) override
    {
        hal::detail::diagLog("uart.cpp", 1, "write", "nested diagnostic");
        LHAL_LOGW("uart", "nested warning");
        auto span = source->peek(size);
        if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
        sent.append(reinterpret_cast<const char*>(span->data), span->size);
        auto advanced = source->advance(span->size);
        if (!advanced.has_value()) return lhal::v2::make_unexpected(advanced.error());
        return span->size;
    }
};

TEST_F(ConsoleLog, UartWritesBytesAndDropsNestedDiagnostics)
{
    UartOutputBus bus;
    hal::uart::TxAccessor accessor{bus, hal::uart::AccessConfig{}};
    console::setOutput(accessor);
    const uint8_t bytes[] = {'u', 0, 'a'};
    console::write(bytes, sizeof(bytes));
    EXPECT_EQ(bus.sent, std::string("u\0a", 3));
    EXPECT_FALSE(accessor.inAccess());
}

TEST_F(ConsoleLog, UartReentryStillDeliversCustomRecords)
{
    UartOutputBus bus;
    hal::uart::TxAccessor accessor{bus, hal::uart::AccessConfig{}};
    Recorded recorded;
    console::setOutput(accessor);
    log::setRecordHandler(record, &recorded);
    console::printf("data");
    EXPECT_EQ(bus.sent, "data");
    EXPECT_EQ(recorded.calls, 1u);
    EXPECT_EQ(recorded.tag, "uart");
    EXPECT_EQ(recorded.message, "nested warning");
}

class DegradingI2cBus : public hal::i2c::IBus {
public:
    void transferDegraded()
    {
        recordTimeoutDegradation(true, true);
    }
};

TEST_F(ConsoleLog, I2cWarnsOnlyOnceAfterAnOutputActuallyAcceptsTheWarning)
{
    DegradingI2cBus bus;
    bus.transferDegraded();
    ChunkSink sink;
    console::setOutput(sink);
    log::setLevel(log::Level::Error);
    bus.transferDegraded();
    log::setLevel(log::Level::Warn);
    sink.accepting = false;
    bus.transferDegraded();
    EXPECT_TRUE(sink.committed.empty());

    log::setLevel(log::Level::Info);
    sink.accepting = true;
    bus.transferDegraded();
    bus.transferDegraded();
    EXPECT_EQ(bus.timeoutDegradations(), 5u);
    EXPECT_EQ(sink.committed,
              "[W][i2c] I2C fixed SCL stall timer is looser than requested; inspect maxStallLimit() and "
              "timeoutDegradations()\n");
}

TEST_F(ConsoleLog, SinkSerializesWholeRecordsAcrossThreads)
{
    ChunkSink sink;
    console::setOutput(sink);
    const auto write = [](const char* message) {
        for (int i = 0; i < 20; ++i) LHAL_LOGI("test", "%s", message);
    };
    std::thread first(write, "first");
    std::thread second(write, "second");
    first.join();
    second.join();

    size_t first_count  = 0;
    size_t second_count = 0;
    size_t at           = 0;
    while (at < sink.committed.size()) {
        const auto newline = sink.committed.find('\n', at);
        ASSERT_NE(newline, std::string::npos);
        auto line = sink.committed.substr(at, newline - at);
        if (line == "[I][test] first") ++first_count;
        if (line == "[I][test] second") ++second_count;
        at = newline + 1;
    }
    EXPECT_EQ(first_count, 20u);
    EXPECT_EQ(second_count, 20u);
}

TEST_F(ConsoleLog, PreservesLongTextAndFormatsOneLogLine)
{
    Output output;
    console::setOutput(capture, &output);
    const std::string message(512, 'x');
    console::printf("%s", message.c_str());
    LHAL_LOGW("test", "%s\r\nsecond\n", message.c_str());
    ASSERT_EQ(output.size(), 2u);
    EXPECT_EQ(output[0], message);
    EXPECT_EQ(output[1], "[W][test] " + message + "  second\n");
}

TEST_F(ConsoleLog, DefaultFormatterIncludesSuppliedSourceLocation)
{
    Output output;
    console::setOutput(capture, &output);
    log::detail::emit(log::Level::Info, "test.cpp", 12, "test", "message");
    ASSERT_EQ(output.size(), 1u);
    EXPECT_EQ(output[0], "[I][test][test.cpp:12] message\n");
}

TEST_F(ConsoleLog, DiagnosticUsesConsoleIndependentlyOfLogLevel)
{
    Output output;
    console::setOutput(capture, &output);
    log::setLevel(log::Level::None);
    hal::detail::diagLog("test.cpp", 8, "test", "value %d", 7);
    ASSERT_EQ(output.size(), 1u);
    EXPECT_EQ(output[0], "[D][test.cpp:8] test(): value 7\n");
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
