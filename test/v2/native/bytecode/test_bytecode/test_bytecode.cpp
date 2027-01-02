// SPDX-License-Identifier: MIT
// Native gtest for the bytecode encoder + runner (lhal/v2/hal/bytecode/).
//
// Mechanically verifies the wire contract of spec/design/bytecode.md:
// LenVar boundaries, encode -> run roundtrips for every core opcode
// against capture buses and a recording GPIO, store-slot semantics,
// forward compatibility (skippable unknown opcodes, critical-bit
// abort), truncation diagnostics, and streaming execution through a
// StreamSource with chunked arrival.

#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include <lhal/v2/hal/bytecode/bytecode_constexpr.hpp>
#include <lhal/v2/hal/remote/runner_access.hpp>
#include "../../../../../examples/v2/Advanced/BytecodeAsync/scripts.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>
#include <thread>
#include <chrono>

using ::lhal::v2::result_t;

namespace {

namespace bytecode = ::lhal::v2::bytecode;
namespace bus      = ::lhal::v2::bus;
namespace data     = ::lhal::v2::data;
namespace error    = ::lhal::v2::error;
using RunnerAccess = ::lhal::v2::remote::detail::RunnerAccess;
namespace gpio     = ::lhal::v2::gpio;
namespace i2c      = ::lhal::v2::i2c;
namespace spi      = ::lhal::v2::spi;
namespace types    = ::lhal::v2::types;
namespace uart     = ::lhal::v2::uart;
using error_t      = error::error_t;

// ---- capture fakes ----------------------------------------------------------

// Drain helper shared by the capture buses: pull everything from `tx`,
// then feed `rx_script` into `rx` until it stops accepting.
template <typename Vec>
result_t<size_t> drainAndFeed(data::Source* tx, data::Sink* rx, Vec& tx_log, const std::vector<uint8_t>& rx_script)
{
    size_t done = 0;
    while (tx != nullptr && !tx->eof()) {
        auto span = tx->peek(64);
        if (!span.has_value()) {
            return lhal::v2::make_unexpected(span.error());
        }
        if (span->size == 0) {
            break;
        }
        tx_log.insert(tx_log.end(), span->data, span->data + span->size);
        auto advanced = tx->advance(span->size);
        if (!advanced.has_value()) {
            return lhal::v2::make_unexpected(advanced.error());
        }
        done += span->size;
    }
    size_t fed = 0;
    while (rx != nullptr && !rx->closed() && fed < rx_script.size()) {
        auto span = rx->reserve(rx_script.size() - fed);
        if (!span.has_value()) {
            return lhal::v2::make_unexpected(span.error());
        }
        if (span->size == 0) {
            break;
        }
        std::memcpy(span->data, rx_script.data() + fed, span->size);
        auto committed = rx->commit(span->size);
        if (!committed.has_value()) {
            return lhal::v2::make_unexpected(committed.error());
        }
        fed += span->size;
        done += span->size;
    }
    return done;
}

class CaptureI2cBus : public i2c::IBus {
public:
    uint32_t lock_delay_ms = 0;
    uint32_t last_lock_ms  = 0;
    result_t<void> acquireAccessLock(bus::IAccessor& owner, uint32_t timeout_ms) override
    {
        last_lock_ms = timeout_ms;
        auto locked  = bus::IBus::acquireAccessLock(owner, timeout_ms);
        if (locked.has_value() && lock_delay_ms != 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(lock_delay_ms));
        return locked;
    }
    result_t<void> init(const i2c::IBusConfig&)
    {
        return {};
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* tx, size_t, data::Sink* rx,
                                   size_t) override
    {
        auto result = [&]() -> result_t<void> {
            const auto& cfg = context.config;
            ++transfer_count;
            last_interval = context.runtime.budget;
            last_addr     = cfg.address;
            last_freq     = cfg.freq;
            prefix.assign(desc.prefix, desc.prefix + desc.prefix_len);
            if (nack_remaining != 0) {
                --nack_remaining;
                return lhal::v2::make_unexpected(error_t::I2C_NO_ACK);
            }
            auto tx_before = tx_bytes.size();
            auto drained   = drainAndFeed(tx, rx, tx_bytes, rx_script);
            if (!drained.has_value()) {
                return lhal::v2::make_unexpected(drained.error());
            }
            last_totals.tx = tx_bytes.size() - tx_before;
            last_totals.rx = *drained - last_totals.tx;
            return {};
        }();
        context.runtime.ending       = result.has_value() ? reported_ending : ::lhal::v2::bus::EndState::Unknown;
        context.runtime.ending_error = reported_ending_error;
        return result;
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<bus::TransferTotals> {
            auto totals = last_totals;
            last_totals.clear();
            if (rx_report_override != 0) {
                totals.rx = rx_report_override;  // model a backend over-reporting rx
            }
            return totals;
        }();
        context.runtime.ending       = result.has_value() ? reported_ending : ::lhal::v2::bus::EndState::Unknown;
        context.runtime.ending_error = reported_ending_error;
        return result;
    }

public:
    bus::EndState reported_ending = bus::EndState::Released;
    error_t reported_ending_error = error_t::OK;
    bus::Wait last_interval{bus::WaitForever{}};
    size_t transfer_count     = 0;
    uint16_t last_addr        = 0;
    uint32_t last_freq        = 0;
    size_t rx_report_override = 0;
    size_t nack_remaining     = 0;
    std::vector<uint8_t> prefix;
    std::vector<uint8_t> tx_bytes;
    std::vector<uint8_t> rx_script;
    bus::TransferTotals last_totals{};
};

class CaptureSpiBus : public spi::IBus {
public:
    result_t<void> init(const spi::IBusConfig&)
    {
        return {};
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        ++begin_count;
        operation_active = true;
        return {};
    }
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<void> {
            ++end_count;
            operation_active = false;
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>&, const spi::TransferDesc& desc,
                                   data::Source* tx, size_t, data::Sink* rx, size_t) override
    {
        ++transfer_count;
        transfer_saw_active = operation_active;
        last_desc           = desc;
        if (deferred_tx_limit != 0 && tx != nullptr && rx == nullptr) {
            pending_tx = tx;
            return {};
        }
        auto tx_before = tx_bytes.size();
        auto drained   = drainAndFeed(tx, rx, tx_bytes, rx_script);
        if (!drained.has_value()) {
            return lhal::v2::make_unexpected(drained.error());
        }
        last_totals.tx = tx_bytes.size() - tx_before;
        last_totals.rx = *drained - last_totals.tx;
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        if (auto* source = std::exchange(pending_tx, nullptr)) {
            auto bytes = source->peek(deferred_tx_limit);
            if (!bytes.has_value()) {
                return lhal::v2::make_unexpected(bytes.error());
            }
            tx_bytes.insert(tx_bytes.end(), bytes->data, bytes->data + bytes->size);
            auto advanced = source->advance(bytes->size);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
            return bus::TransferTotals{bytes->size, 0};
        }
        auto totals = last_totals;
        last_totals.clear();
        return totals;
    }
    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        return pending_tx != nullptr;
    }

public:
    size_t transfer_count    = 0;
    size_t begin_count       = 0;
    size_t end_count         = 0;
    bool operation_active    = false;
    bool transfer_saw_active = false;
    size_t deferred_tx_limit = 0;
    data::Source* pending_tx = nullptr;
    spi::TransferDesc last_desc{};
    std::vector<uint8_t> tx_bytes;
    std::vector<uint8_t> rx_script;
    bus::TransferTotals last_totals{};
};

class CaptureUartBus : public uart::IBus {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::uart::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>&, data::Source* tx, size_t len) override
    {
        const size_t limit = std::min(len, max_write_per_call);
        size_t done        = 0;
        while (done < limit && tx != nullptr && !tx->eof()) {
            auto span = tx->peek(limit - done);
            if (!span.has_value()) {
                return lhal::v2::make_unexpected(span.error());
            }
            if (span->size == 0) {
                break;
            }
            const size_t n = std::min(span->size, limit - done);
            tx_bytes.insert(tx_bytes.end(), span->data, span->data + n);
            auto advanced = tx->advance(n);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
            done += n;
        }
        return done;
    }
    result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>&, data::Sink* rx, size_t len) override
    {
        std::vector<uint8_t> ignored;
        std::vector<uint8_t> chunk{rx_script.begin(),
                                   rx_script.begin() + static_cast<ptrdiff_t>(std::min(len, rx_script.size()))};
        return drainAndFeed(nullptr, rx, ignored, chunk);
    }
    result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>&) override
    {
        return rx_script.size();
    }

    std::vector<uint8_t> tx_bytes;
    std::vector<uint8_t> rx_script;
    size_t max_write_per_call = static_cast<size_t>(-1);
};

// Stream-bus fake: accepts at most `accept_limit` bytes per write (the
// rest is "dropped" so the runner sees a short accept), logs config, and
// reports a programmable writableBytes.
;

// Recording GPIO port: scripted read levels, logged writes / modes.
class RecordingPort : public gpio::IPort {
public:
    std::array<bool, 8> levels{};
    std::vector<std::pair<uint8_t, bool>> writes;
    std::vector<std::pair<uint8_t, uint8_t>> modes;

protected:
    void _writePinEncoded(uint32_t num, bool v) override
    {
        writes.push_back({static_cast<uint8_t>(num), v});
    }
    bool _readPinEncoded(uint32_t num) override
    {
        return levels[num % levels.size()];
    }
    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t num, types::gpio_mode_t mode) override
    {
        modes.push_back({static_cast<uint8_t>(num), static_cast<uint8_t>(mode)});
        return {};
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t num) const override
    {
        return static_cast<types::gpio_local_pin_t>(num);
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin) const override
    {
        return pin;
    }
};

struct RecordingGPIO : public gpio::IGPIO {
    gpio::IPort* portForPin(types::gpio_local_pin_t) const override
    {
        return &port;
    }
    gpio::IPort* getPort(uint8_t) const override
    {
        return &port;
    }
    uint16_t getPinCount() const override
    {
        return pin_count;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }
    uint16_t pin_count = 8;
    mutable RecordingPort port;
};

// Chunked stream feeder (same shape as test_stream_adapter, plus a
// per-read cap so the runner's grow-the-peek loop is exercised).
class FakeStreamReader : public data::StreamReader {
public:
    void feed(const uint8_t* bytes, size_t len)
    {
        _pending.insert(_pending.end(), bytes, bytes + len);
    }
    result_t<size_t> read(data::DataSpan dst) override
    {
        ++read_calls;
        const size_t n = std::min({dst.size, _pending.size(), max_chunk});
        std::memcpy(dst.data, _pending.data(), n);
        _pending.erase(_pending.begin(), _pending.begin() + static_cast<ptrdiff_t>(n));
        return n;
    }
    result_t<size_t> readableBytes(void) override
    {
        return std::min(_pending.size(), max_chunk);
    }

    size_t max_chunk  = static_cast<size_t>(-1);
    size_t read_calls = 0;  // each call models one (possibly timeout-long) blocking read

private:
    std::vector<uint8_t> _pending;
};

uint32_t g_delay_total = 0;
void countDelay(uint32_t ms)
{
    g_delay_total += ms;
}

void ignoreDelay(uint32_t)
{
}

// ============================================================================
// LenVar
// ============================================================================

TEST(BytecodeLenVar, RoundtripAcrossBoundaries)
{
    const uint32_t values[] = {0, 1, 0xFC, 0xFD, 0x1234, 0xFFFF, 0x10000, 0xABCDEF};
    for (uint32_t v : values) {
        uint8_t buf[5] = {};
        const size_t n = bytecode::detail::encodeLenVar(buf, v);
        EXPECT_EQ(n, bytecode::detail::lenVarSize(v)) << v;
        auto decoded = bytecode::decodeLenVar({buf, n});
        EXPECT_TRUE(decoded.valid) << v;
        EXPECT_EQ(decoded.consumed, n) << v;
        EXPECT_EQ(decoded.value, v) << v;
    }
}

TEST(BytecodeLenVar, ShortInputAndReservedMarker)
{
    uint8_t wide[5] = {};
    (void)bytecode::detail::encodeLenVar(wide, 0x1234);  // 3-byte form
    auto partial = bytecode::decodeLenVar({wide, 2});
    EXPECT_TRUE(partial.valid);
    EXPECT_EQ(partial.consumed, 0u);  // needs more bytes

    const uint8_t reserved[] = {0xFF};
    auto bad                 = bytecode::decodeLenVar({reserved, 1});
    EXPECT_FALSE(bad.valid);
}

TEST(BytecodeWireV2, OpcodeAssignments)
{
    using O = bytecode::OpCode;
    EXPECT_EQ(static_cast<uint8_t>(O::DelayMs), 0x81);
    EXPECT_EQ(static_cast<uint8_t>(O::DelayUs), 0x82);
    EXPECT_EQ(static_cast<uint8_t>(O::BusConfigure), 0x90);
    EXPECT_EQ(static_cast<uint8_t>(O::BusTransfer), 0x91);
    EXPECT_EQ(static_cast<uint8_t>(O::BusAccessBegin), 0x92);
    EXPECT_EQ(static_cast<uint8_t>(O::BusAccessEnd), 0x93);
    EXPECT_EQ(static_cast<uint8_t>(O::I2cMaskedWrite), 0x94);
    EXPECT_EQ(static_cast<uint8_t>(O::I2cWaitReady), 0x95);
    EXPECT_EQ(static_cast<uint8_t>(O::SpiWriteCmdList), 0x96);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioSetMode), 0xA0);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioWriteHigh), 0xA1);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioWriteLow), 0xA2);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioRead), 0xA3);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioPortRead), 0xA4);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioPortWrite), 0xA5);
    EXPECT_EQ(static_cast<uint8_t>(O::BusCreate), 0xC0);
    EXPECT_EQ(static_cast<uint8_t>(O::BusRelease), 0xC1);
    EXPECT_EQ(static_cast<uint8_t>(O::BusStreamTransfer), 0xC2);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioSubscribe), 0xC8);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioUnsubscribe), 0xC9);
    EXPECT_EQ(static_cast<uint8_t>(O::GpioAllowlist), 0x4A);
}

TEST(BytecodeReceiveProperty, SeededInputsAreDeterministicWithoutActuation)
{
    uint32_t state = 0xB17EC0DEu;
    auto next      = [&state]() {
        state = state * 1103515245u + 12345u;
        return state;
    };
    std::array<uint8_t, 128> script{};
    bytecode::BytecodeRunner runner;
    runner.setDelayFn(&ignoreDelay);
    runner.setDelayUsFn(&ignoreDelay);

    for (size_t iteration = 0; iteration < 512; ++iteration) {
        const size_t size = next() % (script.size() + 1u);
        for (size_t i = 0; i < size; ++i) {
            script[i] = static_cast<uint8_t>(next());
        }

        const auto first       = runner.run({script.data(), size});
        const size_t first_at  = runner.lastOffset();
        const auto second      = runner.run({script.data(), size});
        const size_t second_at = runner.lastOffset();
        EXPECT_EQ(first.has_value(), second.has_value()) << iteration;
        if (!first.has_value() && !second.has_value()) {
            EXPECT_EQ(first.error(), second.error()) << iteration;
        }
        EXPECT_EQ(first_at, second_at) << iteration;
        EXPECT_LE(second_at, size) << iteration;
    }
}

// ============================================================================
// Encoder + Runner roundtrips
// ============================================================================

struct Rig {
    CaptureI2cBus i2c_bus;
    CaptureSpiBus spi_bus;
    CaptureUartBus uart_bus;
    RecordingGPIO gpio_dev;
    gpio::GPIOGroup gpio_group{&gpio_dev};

    i2c::MasterAccessConfig i2c_cfg{};
    spi::MasterAccessConfig spi_cfg{};
    uart::AccessConfig uart_cfg{};
    i2c::MasterAccessor i2c_acc{i2c_bus, i2c_cfg};
    spi::MasterAccessor spi_acc{spi_bus, spi_cfg};
    uart::Accessor uart_acc{uart_bus, uart_cfg};

    bytecode::BytecodeRunner runner;

    Rig()
    {
        EXPECT_TRUE(runner.registerI2C(0, i2c_acc).has_value());
        EXPECT_TRUE(runner.registerSPI(0, spi_acc).has_value());
        EXPECT_TRUE(runner.registerUART(0, uart_acc).has_value());
        runner.setGPIOGroup(gpio_group);
        runner.setDelayFn(&countDelay);
    }
};

TEST(BytecodeRunnerBinding, UnregisteredBusIsRejectedBeforeAllocatingTheReceiveBuffer)
{
    bytecode::BytecodeRunner runner;
    // rx_len is the largest u32; kind 1, bus 0 has no binding.
    for (const uint8_t store_id : {uint8_t{0x00}, bytecode::kDiscardStoreId}) {
        const uint8_t script[] = {0x0A,     static_cast<uint8_t>(bytecode::OpCode::BusTransfer),
                                  0x01,     0x00,
                                  store_id, 0xFE,
                                  0xFF,     0xFF,
                                  0xFF,     0xFF,
                                  0x00,     0x00};
        const auto result      = runner.run({script, sizeof(script)});
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), error_t::INVALID_STATE);
        // A store slot would show that the buffer was allocated first.
        EXPECT_EQ(runner.storedCount(), 0u);
    }
}

TEST(BytecodeExample, RunsTheArduinoSketchScripts)
{
    Rig rig;
    rig.gpio_dev.pin_count = 64;
    rig.i2c_bus.rx_script  = {0xA5};
    auto run               = [&](auto build) {
        uint8_t script[192];
        data::MemorySink sink{script, sizeof(script)};
        bytecode::BytecodeEncoder encoder{sink};
        auto encoded = build(encoder);
        ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        auto executed = rig.runner.run({script, sink.written()});
        ASSERT_TRUE(executed.has_value()) << error::toString(executed.error()) << " at " << rig.runner.lastOffset();
    };

    run(bytecode_example::encodeBlink);
    EXPECT_EQ(rig.gpio_dev.port.writes.size(), 6u);
    run(bytecode_example::encodeI2cRead);
    EXPECT_EQ(rig.i2c_bus.last_addr, 0x75u);
    EXPECT_EQ(rig.i2c_bus.last_freq, 400000u);
    EXPECT_EQ(rig.i2c_bus.prefix, (std::vector<uint8_t>{0x70}));
    auto stored = rig.runner.storedData(1);
    ASSERT_EQ(stored.size, 1u);
    EXPECT_EQ(stored.data[0], 0xA5);

    run(bytecode_example::encodeLcdInit);
    EXPECT_EQ(rig.spi_bus.transfer_count, 4u);
    EXPECT_EQ(rig.spi_acc.getConfig().pin_cs, bytecode_example::kLcdCs);
    EXPECT_EQ(rig.spi_acc.getConfig().pin_dc, bytecode_example::kLcdDc);
    EXPECT_EQ(rig.spi_acc.getConfig().freq, 10000000u);
    EXPECT_EQ(rig.spi_acc.getConfig().dc_mode, spi::DcMode::Pin);
    EXPECT_EQ(rig.spi_acc.getConfig().data_path, spi::DataPath::HalfDuplex);
    EXPECT_EQ(rig.spi_bus.last_desc.command, 0x21u);
    run([](auto& encoder) { return bytecode_example::encodeLcdInversion(encoder, false); });
    EXPECT_EQ(rig.spi_bus.last_desc.command, 0x20u);
}

TEST(BytecodeRunner, I2sConfigurePreservesEachDirectionConfiguredStateAndWait)
{
    namespace i2s = ::lhal::v2::i2s;
    for (bool configure_tx : {true, false}) {
        i2s::IBus backend;
        i2s::Accessor acc;
        auto bound = acc.bind(backend);
        ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
        i2s::AccessConfig finite{};
        finite.lock_wait = bus::WaitFor::ms(37);
        auto configured  = configure_tx ? acc.tx().setConfig(finite) : acc.rx().setConfig(finite);
        ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
        bytecode::BytecodeRunner runner;
        auto registered = runner.registerI2S(0, acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        uint8_t bytes[64]{};
        data::MemorySink sink{bytes, sizeof(bytes)};
        bytecode::BytecodeEncoder encoder{sink};
        finite.sample_rate_hz = 22050;
        auto encoded          = encoder.i2sConfig(0, finite);
        ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        encoded = encoder.end();
        ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        auto ran = runner.run({bytes, sink.written()});
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(acc.tx().getConfig().configured(), configure_tx);
        EXPECT_EQ(acc.rx().getConfig().configured(), !configure_tx);
        const auto& valid = configure_tx ? acc.tx().getConfig() : acc.rx().getConfig();
        const auto& unset = configure_tx ? acc.rx().getConfig() : acc.tx().getConfig();
        EXPECT_EQ(valid.lock_wait.microseconds(), 37000u);
        EXPECT_FALSE(valid.lock_wait.forever());
        EXPECT_TRUE(unset.lock_wait.forever());
        EXPECT_EQ(acc.tx().getConfig().sample_rate_hz, 22050u);
        EXPECT_EQ(acc.rx().getConfig().sample_rate_hz, 22050u);
    }
}

TEST(BytecodeRunner, DelayDispatchesToInjectedFn)
{
    Rig rig;
    uint8_t buf[32] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.delayMs(12).has_value());
    ASSERT_TRUE(enc.delayMs(30).has_value());
    ASSERT_TRUE(enc.end().has_value());

    g_delay_total = 0;
    auto consumed = rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)});
    ASSERT_TRUE(consumed.has_value());
    EXPECT_EQ(g_delay_total, 42u);
}

TEST(BytecodeRunner, RequestWaitCapsAccessAcquisition)
{
    for (bus::Wait wait : {bus::Wait{bus::WaitFor::ms(1000)}, bus::Wait{bus::WaitFor::ms(500)}}) {
        Rig rig;
        RunnerAccess::setRequestWait(rig.runner, wait);
        uint8_t script[128]{};
        data::MemorySink sink{script, sizeof(script)};
        bytecode::BytecodeEncoder encoder{sink};
        auto t = encoder.transfer(0, i2c::TransferDesc{}, {}, 0);
        ASSERT_TRUE(t.has_value()) << error::toString(t.error());
        auto e = encoder.end();
        ASSERT_TRUE(e.has_value()) << error::toString(e.error());
        auto ran = rig.runner.run({script, sink.written()});
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(rig.i2c_bus.transfer_count, 1u);
        EXPECT_FALSE(rig.i2c_bus.last_interval.forever());
        EXPECT_LE(rig.i2c_bus.last_interval.microseconds(), wait.microseconds());
        EXPECT_FALSE(rig.i2c_acc.getConfig().stall_limit.has_value());
    }
}

TEST(BytecodeRunner, ZeroRequestWaitIsAnImmediateAcquisitionAttempt)
{
    Rig rig;
    RunnerAccess::setRequestWait(rig.runner, bus::WaitFor::us(0));
    rig.i2c_bus.lock_delay_ms = 1;
    uint8_t script[128]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.transfer(0, i2c::TransferDesc{}, {}, 0).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    auto ran = rig.runner.run({script, sink.written()});
    ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
    EXPECT_EQ(rig.i2c_bus.last_lock_ms, 0u);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 1u);
}

TEST(BytecodeRunner, InlineSpiTxCollectsActualTotalsBeforeReturningWithBorrowedAccess)
{
    Rig rig;
    RunnerAccess::setRequestWait(rig.runner, bus::WaitFor::ms(1000));
    rig.spi_bus.deferred_tx_limit = 2;
    const auto kind               = types::bus_kind_t::SPI;
    const uint8_t payload[]{0x12, 0x34, 0x56};
    uint8_t script[128];
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.busAccessBegin(kind, 0).has_value());
    ASSERT_TRUE(encoder.transfer(0, spi::TransferDesc{}, {payload, sizeof(payload)}, 0).has_value());
    ASSERT_TRUE(encoder.end().has_value());

    auto ran = rig.runner.run({script, sink.written()});
    ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
    EXPECT_TRUE(rig.spi_acc.inAccess());
    ASSERT_EQ(rig.spi_bus.pending_tx, nullptr);
    EXPECT_EQ(rig.spi_bus.tx_bytes, (std::vector<uint8_t>{0x12, 0x34}));
    auto status = rig.spi_acc.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(status->totals.tx, 2u);
    EXPECT_TRUE(rig.spi_acc.endAccess().has_value());
}

TEST(BytecodeRunner, I2cWireConfigPreservesAbsentZeroAndMicrosecondsAboveU32)
{
    for (std::optional<bus::WaitFor> stall :
         {std::optional<bus::WaitFor>{}, std::optional<bus::WaitFor>{bus::WaitFor::us(0)},
          std::optional<bus::WaitFor>{bus::WaitFor::us((uint64_t{1} << 40) + 3)}}) {
        Rig rig;
        i2c::MasterAccessConfig config{};
        config.stall_limit = stall;
        uint8_t script[64]{};
        data::MemorySink sink{script, sizeof(script)};
        bytecode::BytecodeEncoder encoder{sink};
        auto c = encoder.configure(0, config);
        ASSERT_TRUE(c.has_value()) << error::toString(c.error());
        auto e = encoder.end();
        ASSERT_TRUE(e.has_value()) << error::toString(e.error());
        auto run = rig.runner.run({script, sink.written()});
        ASSERT_TRUE(run.has_value()) << error::toString(run.error());
        const auto& decoded = rig.i2c_acc.getConfig().stall_limit;
        ASSERT_EQ(decoded.has_value(), stall.has_value());
        if (stall) {
            EXPECT_EQ(decoded->microseconds(), stall->microseconds());
        }
    }
}

TEST(BytecodeRunner, ConfigureReachesAccessor)
{
    Rig rig;
    i2c::MasterAccessConfig cfg{};
    cfg.freq             = 400000;
    cfg.address          = 0x42;
    cfg.address_is_10bit = true;
    cfg.use_restart      = false;

    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.configure(0, cfg).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    const auto& applied = static_cast<const i2c::MasterAccessConfig&>(rig.i2c_acc.getConfig());
    EXPECT_EQ(applied.freq, 400000u);
    EXPECT_TRUE(applied.configured());
    EXPECT_TRUE(applied.lock_wait.forever());
    EXPECT_EQ(applied.address, 0x42);
    EXPECT_TRUE(applied.address_is_10bit);
    EXPECT_FALSE(applied.use_restart);
}

// When either config layout changes, review every poisoned field below:
// non-wire fields must return to defaults, except the registered wait.
static_assert(sizeof(bus::IWaitAccessConfig) == 32, "Update I2C decode coverage for base config fields");
// WaitFor also preserves whether construction overflowed; decode must keep
// the registered wait and this representability state together.
static_assert(sizeof(i2c::MasterAccessConfig) == 64, "Update I2C decode coverage for master config fields");

TEST(BytecodeRunner, I2CConfigSeparatesWireStallFromRegisteredAccessWait)
{
    for (bool finite : {false, true}) {
        Rig rig;
        i2c::MasterAccessConfig registered{};
        registered.bus_kind               = ::lhal::v2::types::bus_kind_t::SPI;
        registered.lock_wait              = bus::WaitFor::ms(37);
        registered.freq                   = 321000;
        registered.stall_limit            = bus::WaitFor::ms(98);
        registered.address                = 0x03FF;
        registered.address_is_10bit       = true;
        registered.register_address_bytes = 2;
        registered.use_restart            = false;
        ASSERT_TRUE(rig.i2c_acc.setConfig(registered).has_value());
        i2c::MasterAccessConfig sent{};
        sent.freq                   = 200000;
        sent.address                = 0x23;
        sent.register_address_bytes = 1;
        if (finite) {
            sent.stall_limit = bus::WaitFor::ms(17);
        }
        uint8_t buf[64] = {};
        data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
        bytecode::BytecodeEncoder enc{sink};
        ASSERT_TRUE(enc.configure(0, sent).has_value());
        ASSERT_TRUE(enc.end().has_value());
        auto run = rig.runner.run({buf, sink.written()});
        ASSERT_TRUE(run.has_value()) << error::toString(run.error());
        const auto& cfg = rig.i2c_acc.getConfig();
        EXPECT_TRUE(cfg.configured());
        EXPECT_EQ(cfg.getBusKind(), ::lhal::v2::types::bus_kind_t::I2C);
        EXPECT_EQ(cfg.lock_wait.microseconds(), 37000u);
        EXPECT_EQ(cfg.freq, sent.freq);
        EXPECT_EQ(cfg.address, sent.address);
        EXPECT_EQ(cfg.address_is_10bit, sent.address_is_10bit);
        EXPECT_EQ(cfg.register_address_bytes, sent.register_address_bytes);
        EXPECT_EQ(cfg.use_restart, sent.use_restart);
        EXPECT_EQ(cfg.stall_limit.has_value(), finite);
        if (finite) {
            EXPECT_EQ(cfg.stall_limit->microseconds(), 17000u);
        }
    }
}

TEST(BytecodeRunner, UnconfiguredAccessorCannotAcquireBudgetFromWireScript)
{
    for (bool includes_config : {false, true}) {
        Rig rig;
        i2c::MasterAccessor unset;
        ASSERT_TRUE(unset.bind(rig.i2c_bus).has_value());
        rig.runner.unregisterI2C(0);
        ASSERT_TRUE(rig.runner.registerI2C(0, unset).has_value());
        uint8_t buf[64] = {};
        data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
        bytecode::BytecodeEncoder enc{sink};
        if (includes_config) {
            i2c::MasterAccessConfig sent{};
            ASSERT_TRUE(enc.configure(0, sent).has_value());
        }
        const uint8_t byte = 0x12;
        ASSERT_TRUE(enc.transfer(0, i2c::TransferDesc{}, {&byte, 1}, 0, 0).has_value());
        ASSERT_TRUE(enc.end().has_value());
        auto run = rig.runner.run({buf, sink.written()});
        ASSERT_FALSE(run.has_value());
        EXPECT_EQ(run.error(), error_t::INVALID_STATE);
        EXPECT_EQ(rig.i2c_bus.transfer_count, 0u);
    }
}

TEST(BytecodeRunner, I2CConfigurationRequiresTheWireWaitField)
{
    Rig rig;
    const uint8_t incomplete_config[] = {0xA0, 0x86, 0x01, 0x00};
    uint8_t buf[32]                   = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.configure(types::bus_kind_t::I2C, 0, {incomplete_config, sizeof(incomplete_config)}).has_value());
    ASSERT_TRUE(enc.end().has_value());
    const auto run = rig.runner.run({buf, sink.written()});
    ASSERT_FALSE(run.has_value());
    EXPECT_EQ(run.error(), error_t::PROTOCOL_ERROR);
}

TEST(BytecodeRunner, DiscardAndReleasePoolAcrossRuns)
{
    Rig rig;
    rig.i2c_bus.rx_script.assign(137, 0xa5);
    const auto releases = ::lhal::v2::memory::defaultAllocator().tempReleaseCount();
    for (uint8_t id : {uint8_t{7}, bytecode::kDiscardStoreId, uint8_t{8}}) {
        uint8_t buf[64] = {};
        data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
        bytecode::BytecodeEncoder enc{sink};
        auto encoded = enc.transfer(0, i2c::TransferDesc{uint8_t{0xd0}}, {}, 137, id);
        ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
        auto end = enc.end();
        ASSERT_TRUE(end.has_value()) << error::toString(end.error());
        auto run = rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)});
        ASSERT_TRUE(run.has_value()) << error::toString(run.error());
        if (id == bytecode::kDiscardStoreId) {
            EXPECT_EQ(rig.runner.storedCount(), 0u);
            EXPECT_EQ(rig.runner.storedData(7).size, 0u);
        } else {
            auto span = rig.runner.storedData(id);
            ASSERT_EQ(span.size, 137u);
            EXPECT_EQ(span.data[136], 0xa5);
            EXPECT_TRUE(::lhal::v2::memory::defaultAllocator().isTempPoolAllocation(span.data));
        }
    }
    EXPECT_EQ(rig.i2c_bus.transfer_count, 3u);
    EXPECT_EQ(::lhal::v2::memory::defaultAllocator().tempReleaseCount(), releases + 1);
    rig.runner.clearStored();
    EXPECT_EQ(::lhal::v2::memory::defaultAllocator().tempReleaseCount(), releases + 2);
}

TEST(BytecodeRunner, I2CTransferRoundtrip)
{
    Rig rig;
    rig.i2c_bus.rx_script = {0xC0, 0xC1, 0xC2};

    i2c::TransferDesc desc{uint8_t{0xD0}};  // 1-byte register prefix
    const uint8_t tx[] = {0x10, 0x20};

    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.transfer(0, desc, {tx, sizeof(tx)}, 3, 7).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    EXPECT_EQ(rig.i2c_bus.transfer_count, 1u);
    ASSERT_EQ(rig.i2c_bus.prefix.size(), 1u);
    EXPECT_EQ(rig.i2c_bus.prefix[0], 0xD0);
    ASSERT_EQ(rig.i2c_bus.tx_bytes.size(), sizeof(tx));
    EXPECT_EQ(std::memcmp(rig.i2c_bus.tx_bytes.data(), tx, sizeof(tx)), 0);

    auto stored = rig.runner.storedData(7);
    ASSERT_EQ(stored.size, 3u);
    EXPECT_EQ(stored.data[0], 0xC0);
    EXPECT_EQ(stored.data[2], 0xC2);
}

TEST(BytecodeRunner, TransferClampsOverReportedRxToAllocatedStore)
{
    // Regression anchor: opBusTransfer recorded the backend's rx claim
    // verbatim as the store-slot length; an over-reporting backend made a
    // later StoreData read past the slot's allocation.
    Rig rig;
    rig.i2c_bus.rx_script          = {0xC0, 0xC1, 0xC2};
    rig.i2c_bus.rx_report_override = 100;  // way past the 3-byte allocation

    i2c::TransferDesc desc{uint8_t{0xD0}};
    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.transfer(0, desc, data::ConstDataSpan{}, 3, 7).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    EXPECT_EQ(rig.runner.storedData(7).size, 3u);  // clamped to the allocation
}

TEST(BytecodeRunner, SPITransferCarriesDescriptor)
{
    Rig rig;
    rig.spi_bus.rx_script = {0xAA};

    spi::TransferDesc desc;
    desc.command        = 0x0B;
    desc.command_bytes  = 1;
    desc.address        = 0x123456;
    desc.address_bytes  = 3;
    desc.dummy_cycles   = 8;
    desc.dc_level_valid = true;
    desc.dc_level       = false;

    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.transfer(0, desc, data::ConstDataSpan{}, 1, 2).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    EXPECT_EQ(rig.spi_bus.transfer_count, 1u);
    EXPECT_EQ(rig.spi_bus.last_desc.command, 0x0Bu);
    EXPECT_EQ(rig.spi_bus.last_desc.command_bytes, 1);
    EXPECT_EQ(rig.spi_bus.last_desc.address, 0x123456u);
    EXPECT_EQ(rig.spi_bus.last_desc.address_bytes, 3);
    EXPECT_EQ(rig.spi_bus.last_desc.dummy_cycles, 8);
    EXPECT_TRUE(rig.spi_bus.last_desc.dc_level_valid);
    EXPECT_FALSE(rig.spi_bus.last_desc.dc_level);
    EXPECT_EQ(rig.runner.storedData(2).size, 1u);
}

TEST(BytecodeRunner, SPITransferCarriesLineWidthOverride)
{
    Rig rig;
    // Multi-lane phases are structurally valid only on the HalfDuplex path.
    auto cfg      = rig.spi_acc.getConfig();
    cfg.data_path = spi::DataPath::HalfDuplex;
    ASSERT_TRUE(rig.spi_acc.setConfig(cfg).has_value());
    const spi::PhaseWidths widths{spi::LaneWidth::Octal, spi::LaneWidth::Quad, spi::LaneWidth::Dual};
    for (const bool override_widths : {true, false}) {
        SCOPED_TRACE(override_widths);
        spi::TransferDesc desc;
        desc.command       = 0xEB;
        desc.command_bytes = 1;
        desc.line_widths   = widths;
        // The flag travels on its own: widths alone do not turn the override on.
        desc.override_line_widths = override_widths;

        uint8_t buf[64] = {};
        data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
        bytecode::BytecodeEncoder enc{sink};
        ASSERT_TRUE(enc.transfer(0, desc, data::ConstDataSpan{}, 0, bytecode::kDiscardStoreId).has_value());
        ASSERT_TRUE(enc.end().has_value());

        ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
        EXPECT_EQ(rig.spi_bus.last_desc.command, 0xEBu);
        EXPECT_EQ(rig.spi_bus.last_desc.override_line_widths, override_widths);
        EXPECT_EQ(rig.spi_bus.last_desc.line_widths, widths);
    }
}

TEST(BytecodeEncoder, SPIConfigureRejectsStructurallyInvalidDataShape)
{
    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    const auto full_duplex_quad =
        spi::MasterAccessConfig{}.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
    auto rejected = enc.configure(0, full_duplex_quad);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(sink.written(), 0u);
}

TEST(BytecodeEncoder, SPITransferRejectsOutOfRangeLineWidthOverride)
{
    // The meta packs each width into 2 bits, so an out-of-range width must be
    // rejected before encoding instead of being masked into a valid one.
    for (int phase = 0; phase < 3; ++phase) {
        SCOPED_TRACE(phase);
        spi::TransferDesc desc;
        desc.override_line_widths = true;
        const auto bad            = static_cast<spi::LaneWidth>(4);
        if (phase == 0) desc.line_widths.command = bad;
        if (phase == 1) desc.line_widths.address = bad;
        if (phase == 2) desc.line_widths.data = bad;

        uint8_t buf[64] = {};
        data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
        bytecode::BytecodeEncoder enc{sink};
        auto rejected = enc.transfer(0, desc, data::ConstDataSpan{}, 0, bytecode::kDiscardStoreId);
        ASSERT_FALSE(rejected.has_value());
        EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(sink.written(), 0u);
    }

    // Without the override flag the receiver inherits the accessor's widths and
    // ignores the width bits in meta, so the encoder skips range-checking them.
    spi::TransferDesc inherited;
    inherited.line_widths.data = static_cast<spi::LaneWidth>(4);
    uint8_t buf[64]            = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    EXPECT_TRUE(enc.transfer(0, inherited, data::ConstDataSpan{}, 0, bytecode::kDiscardStoreId).has_value());
}

TEST(BytecodeRunner, SPIExplicitWireScopeBorrowsOnePhysicalAccess)
{
    Rig rig;
    rig.spi_bus.rx_script = {0xA5};
    spi::TransferDesc desc;

    uint8_t buf[96] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.transfer(0, desc, data::ConstDataSpan{}, 1, 3).has_value());
    ASSERT_TRUE(enc.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    EXPECT_EQ(rig.spi_bus.begin_count, 1u);
    EXPECT_EQ(rig.spi_bus.end_count, 1u);
    EXPECT_EQ(rig.spi_bus.transfer_count, 1u);
    EXPECT_TRUE(rig.spi_bus.transfer_saw_active);
    EXPECT_FALSE(rig.spi_bus.operation_active);
    EXPECT_EQ(rig.runner.storedData(3).size, 1u);
    EXPECT_EQ(static_cast<uint8_t>(bytecode::OpCode::BusAccessBegin), 0x92u);
    EXPECT_EQ(static_cast<uint8_t>(bytecode::OpCode::BusAccessEnd), 0x93u);
}

TEST(BytecodeRunner, SPILegacyNestedWireDepthIsAbsorbedByAdapter)
{
    Rig rig;
    uint8_t buf[96] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    EXPECT_EQ(rig.spi_bus.begin_count, 1u);
    EXPECT_EQ(rig.spi_bus.end_count, 1u);
    EXPECT_FALSE(rig.spi_bus.operation_active);
}

TEST(BytecodeRunner, SPIUnregisterClosesAnOpenLegacyWireScope)
{
    Rig rig;
    uint8_t buf[32] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.end().has_value());
    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    ASSERT_TRUE(rig.spi_bus.operation_active);

    rig.runner.unregisterSPI(0);
    EXPECT_EQ(rig.spi_bus.end_count, 1u);
    EXPECT_FALSE(rig.spi_bus.operation_active);
    EXPECT_FALSE(RunnerAccess::hasBinding(rig.runner, types::bus_kind_t::SPI, 0));
}

TEST(BytecodeRunner, UARTTransferTracksActualReadCount)
{
    Rig rig;
    rig.uart_bus.rx_script = {0x01, 0x02};  // fewer than requested

    const uint8_t tx[] = {0x55, 0x66, 0x77};
    uint8_t buf[64]    = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.uartTransfer(0, {tx, sizeof(tx)}, 8, 4).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());
    ASSERT_EQ(rig.uart_bus.tx_bytes.size(), sizeof(tx));
    EXPECT_EQ(std::memcmp(rig.uart_bus.tx_bytes.data(), tx, sizeof(tx)), 0);
    EXPECT_EQ(rig.runner.storedData(4).size, 2u);  // short read keeps the actual count
}

TEST(BytecodeRunner, UARTOneDirectionBindingsRejectTheMissingDirectionBeforeIo)
{
    auto script = [](uint8_t* buf, size_t cap, auto build) {
        data::MemorySink sink{data::DataSpan{buf, cap}};
        bytecode::BytecodeEncoder enc{sink};
        auto built = build(enc);
        EXPECT_TRUE(built.has_value()) << error::toString(built.error());
        auto ended = enc.end();
        EXPECT_TRUE(ended.has_value()) << error::toString(ended.error());
        return data::ConstDataSpan{buf, sink.written()};
    };
    const uint8_t tx[] = {0x55, 0x66, 0x77};

    {
        CaptureUartBus bus;
        bus.rx_script = {0x01, 0x02};
        uart::TxAccessor tx_acc{bus, uart::AccessConfig{}};
        bytecode::BytecodeRunner runner;
        auto registered = runner.registerUART(0, tx_acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        auto caps = RunnerAccess::busCapabilities(runner, types::bus_kind_t::UART, 0);
        ASSERT_TRUE(caps.has_value()) << error::toString(caps.error());
        EXPECT_FALSE(caps->supports(bus::BusFeature::Receive));

        uint8_t buf[64] = {};
        auto ran        = runner.run(script(buf, sizeof(buf), [&](auto& enc) {
            return enc.uartTransfer(0, {tx, sizeof(tx)}, 0, bytecode::kDiscardStoreId);
        }));
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(bus.tx_bytes, (std::vector<uint8_t>{0x55, 0x66, 0x77}));

        // A read on the TX-only binding fails without sending the TX part.
        bus.tx_bytes.clear();
        ran = runner.run(
            script(buf, sizeof(buf), [&](auto& enc) { return enc.uartTransfer(0, {tx, sizeof(tx)}, 2, 4); }));
        ASSERT_FALSE(ran.has_value());
        EXPECT_EQ(ran.error(), error_t::UNSUPPORTED);
        EXPECT_TRUE(bus.tx_bytes.empty());

        // BusConfigure reaches the single registered direction.
        ran = runner.run(script(buf, sizeof(buf),
                                [&](auto& enc) { return enc.configure(0, uart::AccessConfig{}.setBaudRate(9600)); }));
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(tx_acc.getConfig().baud_rate, 9600u);
    }
    {
        CaptureUartBus bus;
        bus.rx_script = {0x01, 0x02};
        uart::RxAccessor rx_acc{bus, uart::AccessConfig{}};
        bytecode::BytecodeRunner runner;
        auto registered = runner.registerUART(0, rx_acc);
        ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());
        auto caps = RunnerAccess::busCapabilities(runner, types::bus_kind_t::UART, 0);
        ASSERT_TRUE(caps.has_value()) << error::toString(caps.error());
        EXPECT_FALSE(caps->supports(bus::BusFeature::Transmit));

        uint8_t buf[64] = {};
        auto ran = runner.run(script(buf, sizeof(buf), [&](auto& enc) { return enc.uartTransfer(0, {}, 2, 4); }));
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(runner.storedData(4).size, 2u);

        ran = runner.run(script(buf, sizeof(buf), [&](auto& enc) {
            return enc.uartTransfer(0, {tx, sizeof(tx)}, 0, bytecode::kDiscardStoreId);
        }));
        ASSERT_FALSE(ran.has_value());
        EXPECT_EQ(ran.error(), error_t::UNSUPPORTED);
        EXPECT_TRUE(bus.tx_bytes.empty());

        ran = runner.run(script(buf, sizeof(buf),
                                [&](auto& enc) { return enc.configure(0, uart::AccessConfig{}.setBaudRate(9600)); }));
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        EXPECT_EQ(rx_acc.getConfig().baud_rate, 9600u);
    }
}

// nextInstruction() is constexpr, so its framing rules are checked at compile time.
namespace next_instruction_check {
using bytecode::InstructionStatus;
using bytecode::nextInstruction;
constexpr uint8_t kOne[]       = {0x03, 0x12, 0xAA, 0xBB, 0x00};
constexpr uint8_t kReserved[]  = {0xFF, 0x00};
constexpr uint8_t kShortLen[]  = {0xFD, 0x01};
constexpr uint8_t kShortBody[] = {0x03, 0x12, 0xAA};
constexpr auto kFirst          = nextInstruction({kOne, sizeof(kOne)});
static_assert(kFirst.status == InstructionStatus::Ok && kFirst.opcode == 0x12 && kFirst.size == 4);
static_assert(kFirst.payload.data == kOne + 2 && kFirst.payload.size == 2);
constexpr auto kTerminator = nextInstruction({kOne + 4, 1});
static_assert(kTerminator.status == InstructionStatus::End && kTerminator.size == 1);
static_assert(nextInstruction({kReserved, sizeof(kReserved)}).status == InstructionStatus::Malformed);
static_assert(nextInstruction({kShortLen, sizeof(kShortLen)}).status == InstructionStatus::Truncated);
static_assert(nextInstruction({kShortBody, sizeof(kShortBody)}).status == InstructionStatus::Truncated);
}  // namespace next_instruction_check

TEST(BytecodeRunner, UARTOneDirectionEmptyTransferStillOpensAnAccess)
{
    CaptureUartBus bus;
    uart::TxAccessor tx_acc{bus, uart::AccessConfig{}};
    uart::TxAccessor holder{bus, uart::AccessConfig{}};
    bytecode::BytecodeRunner runner;
    auto registered = runner.registerUART(0, tx_acc);
    ASSERT_TRUE(registered.has_value()) << error::toString(registered.error());

    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    auto built = enc.uartTransfer(0, {}, 0, bytecode::kDiscardStoreId);
    ASSERT_TRUE(built.has_value()) << error::toString(built.error());
    auto ended = enc.end();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    const data::ConstDataSpan script{buf, sink.written()};

    auto ran = runner.run(script);
    EXPECT_TRUE(ran.has_value()) << error::toString(ran.error());

    // While another accessor holds the bus, the empty transfer reports the
    // failed acquisition instead of succeeding without touching the bus.
    auto held = holder.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(held.has_value()) << error::toString(held.error());
    RunnerAccess::setRequestWait(runner, bus::WaitFor::us(0));
    ran = runner.run(script);
    EXPECT_FALSE(ran.has_value());
    auto released = holder.endAccess();
    EXPECT_TRUE(released.has_value()) << error::toString(released.error());
}

TEST(BytecodeEncoder, I2sAndPdmConfigureOverloadsMatchTheOlderSpellings)
{
    uint8_t typed[64]{};
    uint8_t named[64]{};
    data::MemorySink typed_sink{typed, sizeof(typed)};
    data::MemorySink named_sink{named, sizeof(named)};
    bytecode::BytecodeEncoder typed_encoder{typed_sink};
    bytecode::BytecodeEncoder named_encoder{named_sink};
    lhal::v2::i2s::AccessConfig i2s_cfg{};
    i2s_cfg.sample_rate_hz = 22050;
    lhal::v2::pdm::AccessConfig pdm_cfg{};
    auto encoded = typed_encoder.configure(0, i2s_cfg);
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    encoded = typed_encoder.configure(1, pdm_cfg);
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    encoded = named_encoder.i2sConfig(0, i2s_cfg);
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    encoded = named_encoder.pdmConfig(1, pdm_cfg);
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    ASSERT_GT(typed_sink.written(), 0u);
    ASSERT_EQ(typed_sink.written(), named_sink.written());
    EXPECT_EQ(std::memcmp(typed, named, typed_sink.written()), 0);
}

TEST(BytecodeRunner, UARTStreamTransferChunkReportsShortWriteForCarry)
{
    Rig rig;
    rig.uart_bus.max_write_per_call = 3;

    const uint8_t tx[] = {0x10, 0x11, 0x12, 0x13, 0x14};
    size_t actual_tx   = 0;
    size_t actual_rx   = 0;
    auto first = RunnerAccess::streamTransferChunk(rig.runner, types::bus_kind_t::UART, 0, data::ConstDataSpan{},
                                                   {tx, sizeof(tx)}, data::DataSpan{}, actual_tx, actual_rx);
    ASSERT_TRUE(first.has_value()) << "err=" << error::toString(first.error());
    EXPECT_EQ(actual_tx, 3u);
    EXPECT_EQ(actual_rx, 0u);
    ASSERT_EQ(rig.uart_bus.tx_bytes.size(), 3u);
    EXPECT_EQ(std::memcmp(rig.uart_bus.tx_bytes.data(), tx, 3), 0);

    auto second = RunnerAccess::streamTransferChunk(rig.runner, types::bus_kind_t::UART, 0, data::ConstDataSpan{},
                                                    {tx + actual_tx, 2}, data::DataSpan{}, actual_tx, actual_rx);
    ASSERT_TRUE(second.has_value()) << "err=" << error::toString(second.error());
    EXPECT_EQ(actual_tx, 2u);
    EXPECT_EQ(actual_rx, 0u);
    ASSERT_EQ(rig.uart_bus.tx_bytes.size(), sizeof(tx));
    EXPECT_EQ(std::memcmp(rig.uart_bus.tx_bytes.data(), tx, sizeof(tx)), 0);
}

// ============================================================================
// Stream credit (I2S)
// ============================================================================

TEST(BytecodeRunner, GpioOpsReachThePins)
{
    Rig rig;
    rig.gpio_dev.port.levels = {true, false, true, false, false, false, false, false};

    const types::gpio_number_t write_pins[] = {1, 3};
    const types::gpio_number_t mode_pins[]  = {2};
    const types::gpio_number_t read_pins[]  = {0, 1, 2};

    uint8_t buf[64] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.gpioSetMode(types::gpio_mode_t::Output, mode_pins, 1).has_value());
    ASSERT_TRUE(enc.gpioWriteHigh(write_pins, 2).has_value());
    ASSERT_TRUE(enc.gpioWriteLow(write_pins, 1).has_value());
    ASSERT_TRUE(enc.gpioRead(5, read_pins, 3).has_value());
    ASSERT_TRUE(enc.end().has_value());

    ASSERT_TRUE(rig.runner.run(data::ConstDataSpan{buf, sizeof(buf)}).has_value());

    ASSERT_EQ(rig.gpio_dev.port.modes.size(), 1u);
    EXPECT_EQ(rig.gpio_dev.port.modes[0].first, 2);
    ASSERT_EQ(rig.gpio_dev.port.writes.size(), 3u);
    EXPECT_EQ(rig.gpio_dev.port.writes[0], (std::pair<uint8_t, bool>{1, true}));
    EXPECT_EQ(rig.gpio_dev.port.writes[1], (std::pair<uint8_t, bool>{3, true}));
    EXPECT_EQ(rig.gpio_dev.port.writes[2], (std::pair<uint8_t, bool>{1, false}));

    auto stored = rig.runner.storedData(5);
    ASSERT_EQ(stored.size, 1u);
    EXPECT_EQ(stored.data[0], 0b101);  // pins 0,2 high, pin 1 low (LSB first)
}

TEST(BytecodeRunner, GpioReadWithNoPinsStoresAnEmptyResult)
{
    Rig rig;
    uint8_t buf[16]{};
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto read = enc.gpioRead(5, nullptr, 0);
    ASSERT_TRUE(read.has_value()) << error::toString(read.error());
    auto run = rig.runner.run({buf, sink.written()});
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    ASSERT_EQ(rig.runner.storedCount(), 1u);
    EXPECT_EQ(rig.runner.storedIdAt(0), 5u);
    EXPECT_EQ(rig.runner.storedData(5).size, 0u);
}

TEST(BytecodeRunner, BusCreateStoresEmptyCapabilityRecord)
{
    Rig rig;
    // The application's callback publishes its existing I2C binding.
    RunnerAccess::setBusCreateHandler(
        rig.runner, [](void*, bool, types::bus_kind_t, uint8_t, data::ConstDataSpan) -> result_t<void> { return {}; },
        nullptr);
    RunnerAccess::setBusCapabilitiesEncoder(
        rig.runner,
        [](void*, const bus::BusCapabilities&, data::DataSpan, std::optional<bus::WaitFor>) -> result_t<size_t> {
            return size_t{0};
        },
        nullptr);
    uint8_t buf[16]{};
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    auto encoded = enc.busCreate(types::bus_kind_t::I2C, 0, 7, {});
    ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
    auto run = rig.runner.run({buf, sink.written()});
    ASSERT_TRUE(run.has_value()) << error::toString(run.error());
    ASSERT_EQ(rig.runner.storedCount(), 1u);
    EXPECT_EQ(rig.runner.storedIdAt(0), 7u);
    EXPECT_EQ(rig.runner.storedData(7).size, 0u);
}

TEST(BytecodeRunner, GpioOpsWithoutGroupIsInvalidState)
{
    bytecode::BytecodeRunner runner;
    const types::gpio_number_t pin = 0;

    uint8_t buf[32] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.gpioWriteHigh(&pin, 1).has_value());
    ASSERT_TRUE(enc.end().has_value());

    auto r = runner.run(data::ConstDataSpan{buf, sink.written()});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error_t::INVALID_STATE);
}

// ============================================================================
// Store slots
// ============================================================================

TEST(BytecodeRunner, StoreSlotsOverwriteAndExhaust)
{
    Rig rig;
    rig.i2c_bus.rx_script = {0x01};
    rig.spi_bus.rx_script = {0x02, 0x03};
    uint8_t script[256]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    ASSERT_TRUE(encoder.transfer(0, i2c::TransferDesc{}, {}, 1, 9).has_value());
    ASSERT_TRUE(encoder.transfer(0, spi::TransferDesc{}, {}, 2, 9).has_value());
    ASSERT_TRUE(encoder.end().has_value());
    ASSERT_TRUE(rig.runner.run({script, sink.written()}).has_value());
    auto stored = rig.runner.storedData(9);
    ASSERT_EQ(stored.size, 2u);
    EXPECT_EQ(stored.data[1], 0x03);

    data::MemorySink full_sink{script, sizeof(script)};
    bytecode::BytecodeEncoder full{full_sink};
    for (uint8_t id = 0; id <= bytecode::kMaxStoreSlots; ++id) {
        ASSERT_TRUE(full.transfer(0, i2c::TransferDesc{}, {}, 1, id).has_value());
    }
    ASSERT_TRUE(full.end().has_value());
    auto overflow = rig.runner.run({script, full_sink.written()});
    ASSERT_FALSE(overflow.has_value());
    EXPECT_EQ(overflow.error(), error_t::OUT_OF_RESOURCE);
}

TEST(BytecodeRunner, BusCreateRollsBackWhenCapabilityStoreCannotBeAllocatedAndPrioritizesReleaseFailure)
{
    CaptureI2cBus bus;
    bus.rx_script = {0xA5};
    i2c::MasterAccessConfig access_config{};
    access_config.address = 0x3C;
    i2c::MasterAccessor prefill_accessor{bus, access_config};
    i2c::MasterAccessor created_accessor{bus, access_config};
    bytecode::BytecodeRunner runner;
    RunnerAccess::setRequestWait(runner, bus::WaitFor::ms(100));
    ASSERT_TRUE(runner.registerI2C(0, prefill_accessor).has_value());
    struct Handler {
        bytecode::BytecodeRunner* runner;
        i2c::MasterAccessor* accessor;
        size_t creates    = 0;
        size_t releases   = 0;
        bool fail_release = false;

        static result_t<void> call(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan)
        {
            auto& self = *static_cast<Handler*>(ctx);
            if (kind != types::bus_kind_t::I2C) return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
            if (create) {
                ++self.creates;
                return self.runner->registerI2C(bus_id, *self.accessor);
            }
            ++self.releases;
            if (self.fail_release) return lhal::v2::make_unexpected(error_t::IO_ERROR);
            self.runner->unregisterI2C(bus_id);
            return {};
        }
    } handler{&runner, &created_accessor};
    RunnerAccess::setBusCreateHandler(runner, &Handler::call, &handler);
    RunnerAccess::setBusCapabilitiesEncoder(
        runner,
        [](void*, const bus::BusCapabilities&, data::DataSpan out, std::optional<bus::WaitFor>) -> result_t<size_t> {
            if (out.size < 4) return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
            out.data[0] = 1;
            out.data[1] = 2;
            out.data[2] = 3;
            out.data[3] = 4;
            return size_t{4};
        },
        nullptr);

    uint8_t buf[256]{};
    data::MemorySink sink{buf, sizeof(buf)};
    bytecode::BytecodeEncoder enc{sink};
    for (uint8_t id = 0; id < bytecode::kMaxStoreSlots; ++id) {
        ASSERT_TRUE(enc.transfer(0, i2c::TransferDesc{}, {}, 1, id).has_value());
    }
    ASSERT_TRUE(enc.busCreate(types::bus_kind_t::I2C, 1, 9, {}).has_value());
    ASSERT_TRUE(enc.end().has_value());

    auto result = runner.run({buf, sink.written()});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(handler.creates, 1u);
    EXPECT_EQ(handler.releases, 1u);
    EXPECT_FALSE(RunnerAccess::hasBinding(runner, types::bus_kind_t::I2C, 1));

    handler.fail_release = true;
    result               = runner.run({buf, sink.written()});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error_t::IO_ERROR);
    EXPECT_EQ(handler.creates, 2u);
    EXPECT_EQ(handler.releases, 2u);
    EXPECT_TRUE(RunnerAccess::hasBinding(runner, types::bus_kind_t::I2C, 1));
    runner.unregisterI2C(1);
}

// ============================================================================
// Forward compatibility / diagnostics
// ============================================================================

TEST(BytecodeRunner, UnknownOpcodeSkipsOrAborts)
{
    Rig rig;
    g_delay_total = 0;
    // [size 3][opcode 0x30 unknown, non-critical][2 payload bytes],
    // then a known delay instruction.
    const uint8_t script[] = {3, 0x30, 0xAA, 0xBB, 2, 0x81, 7, 0};
    auto consumed          = rig.runner.run(data::ConstDataSpan{script, sizeof(script)});
    ASSERT_TRUE(consumed.has_value());
    EXPECT_EQ(rig.runner.unknownSkipped(), 1u);
    EXPECT_EQ(g_delay_total, 7u);

    // Critical bit set -> abort with PROTOCOL_ERROR at that offset.
    const uint8_t critical[] = {2, 0x81, 1, 3, 0xBF, 0xAA, 0xBB};
    auto aborted             = rig.runner.run(data::ConstDataSpan{critical, sizeof(critical)});
    ASSERT_FALSE(aborted.has_value());
    EXPECT_EQ(aborted.error(), error_t::PROTOCOL_ERROR);
    EXPECT_EQ(rig.runner.lastOffset(), 3u);
}

TEST(BytecodeRunner, HostileLenVarDoesNotWrap)
{
    Rig rig;
    // u32 LenVar claiming a 0xFFFFFFFF-byte instruction. On 32-bit
    // targets `consumed + value` would wrap without the overflow guard
    // (PROTOCOL_ERROR); on 64-bit hosts the size simply can never be
    // satisfied (BUFFER_UNDERFLOW). Either way: an error, no crash, no
    // out-of-bounds read.
    const uint8_t hostile[] = {0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0xAA, 0xBB};
    auto result             = rig.runner.run(data::ConstDataSpan{hostile, sizeof(hostile)});
    ASSERT_FALSE(result.has_value());
    EXPECT_TRUE(result.error() == error_t::PROTOCOL_ERROR || result.error() == error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(rig.runner.lastOffset(), 0u);

    // Reserved LenVar marker (0xFF) is rejected outright.
    const uint8_t reserved[] = {0xFF, 0x01};
    auto rejected            = rig.runner.run(data::ConstDataSpan{reserved, sizeof(reserved)});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error_t::PROTOCOL_ERROR);
}

#if defined(NDEBUG)
TEST(BytecodeEncoder, RejectsPayloadSizeOverflowBeforeReserve)
{
    uint8_t buf[32] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};

    uint8_t byte = 0;
    auto uart_overflow =
        enc.uartTransfer(0, data::ConstDataSpan{&byte, static_cast<size_t>(-1)}, 0, bytecode::kDiscardStoreId);
    ASSERT_FALSE(uart_overflow.has_value());
    EXPECT_EQ(uart_overflow.error(), error_t::INVALID_ARGUMENT);

    auto spi_overflow = enc.transfer(0, spi::TransferDesc{}, data::ConstDataSpan{&byte, static_cast<size_t>(-1)}, 0,
                                     bytecode::kDiscardStoreId);
    ASSERT_FALSE(spi_overflow.has_value());
    EXPECT_EQ(spi_overflow.error(), error_t::INVALID_ARGUMENT);

    auto i2c_overflow = enc.transfer(0, i2c::TransferDesc{}, data::ConstDataSpan{&byte, static_cast<size_t>(-1)}, 0,
                                     bytecode::kDiscardStoreId);
    ASSERT_FALSE(i2c_overflow.has_value());
    EXPECT_EQ(i2c_overflow.error(), error_t::INVALID_ARGUMENT);

    auto create_overflow = enc.busCreate(types::bus_kind_t::I2C, 0, bytecode::kDiscardStoreId,
                                         data::ConstDataSpan{&byte, static_cast<size_t>(-1)});
    ASSERT_FALSE(create_overflow.has_value());
    EXPECT_EQ(create_overflow.error(), error_t::INVALID_ARGUMENT);

    auto create_null =
        enc.busCreate(types::bus_kind_t::I2C, 0, bytecode::kDiscardStoreId, data::ConstDataSpan{nullptr, 1});
    ASSERT_FALSE(create_null.has_value());
    EXPECT_EQ(create_null.error(), error_t::INVALID_ARGUMENT);

    const types::gpio_number_t pin = 0;
    const size_t too_many_pins     = (static_cast<size_t>(-1) / 2) + 1;
    auto gpio_overflow             = enc.gpioWriteHigh(&pin, too_many_pins);
    ASSERT_FALSE(gpio_overflow.has_value());
    EXPECT_EQ(gpio_overflow.error(), error_t::INVALID_ARGUMENT);
}
#else
TEST(BytecodeEncoderDeathTest, RejectsWireLengthNarrowing)
{
    uint8_t buf[32] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};
    const size_t too_wide = static_cast<size_t>(UINT32_MAX) + 1u;

    EXPECT_DEATH({ (void)enc.uartTransfer(0, {}, too_wide, bytecode::kDiscardStoreId); }, "rx_len exceeds the u32");
}
#endif

// streamTransfer writes meta.size into a single u8 wire field. A meta span
// larger than 255 (or an incoherent null-with-size span) must be rejected up
// front rather than silently truncated into a malformed instruction.
TEST(BytecodeEncoder, StreamTransferRejectsOversizedOrIncoherentMeta)
{
    uint8_t buf[512] = {};
    data::MemorySink sink{data::DataSpan{buf, sizeof(buf)}};
    bytecode::BytecodeEncoder enc{sink};

    std::array<uint8_t, 256> meta{};
    auto oversized =
        enc.streamTransfer(types::bus_kind_t::I2C, 0, 0, 0, 0, data::ConstDataSpan{meta.data(), meta.size()});
    ASSERT_FALSE(oversized.has_value());
    EXPECT_EQ(oversized.error(), error_t::INVALID_ARGUMENT);

    auto null_with_size = enc.streamTransfer(types::bus_kind_t::I2C, 0, 0, 0, 0, data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(null_with_size.has_value());
    EXPECT_EQ(null_with_size.error(), error_t::INVALID_ARGUMENT);

    // The 255-byte boundary is still accepted.
    auto ok = enc.streamTransfer(types::bus_kind_t::I2C, 0, 0, 0, 0, data::ConstDataSpan{meta.data(), 255});
    ASSERT_TRUE(ok.has_value()) << "err=" << error::toString(ok.error());
}

TEST(BytecodeRunner, TruncationAndTerminator)
{
    Rig rig;
    // Instruction claims 5 bytes of body but the script ends early.
    const uint8_t truncated[] = {5, 0x81, 1, 0};
    auto result               = rig.runner.run(data::ConstDataSpan{truncated, sizeof(truncated)});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error_t::BUFFER_UNDERFLOW);

    // Terminator stops execution before trailing garbage.
    g_delay_total          = 0;
    const uint8_t script[] = {2, 0x81, 3, 0x00, 0xFF, 0xFF};
    auto consumed          = rig.runner.run(data::ConstDataSpan{script, sizeof(script)});
    ASSERT_TRUE(consumed.has_value());
    EXPECT_EQ(consumed.value(), 4u);  // delay (3) + terminator (1)
    EXPECT_EQ(g_delay_total, 3u);

    // An empty script is a clean no-op.
    auto empty = rig.runner.run(data::ConstDataSpan{});
    ASSERT_TRUE(empty.has_value());
    EXPECT_EQ(empty.value(), 0u);
}

TEST(BytecodeRunner, StreamTransferRejectsShortPayloadAsProtocolError)
{
    bytecode::BytecodeRunner runner;
    const uint8_t script[] = {1, static_cast<uint8_t>(bytecode::OpCode::BusStreamTransfer), 0};

    auto result = runner.run(data::ConstDataSpan{script, sizeof(script)});
    ASSERT_FALSE(result.has_value()) << "unexpected success";
    EXPECT_EQ(result.error(), error_t::PROTOCOL_ERROR) << "err=" << error::toString(result.error());
}

TEST(BytecodeRunner, StreamTransferRejectsTruncatedMetaAsProtocolError)
{
    bytecode::BytecodeRunner runner;
    // The fixed 12-byte payload claims one metadata byte but carries none.
    const uint8_t script[] = {13,
                              static_cast<uint8_t>(bytecode::OpCode::BusStreamTransfer),
                              static_cast<uint8_t>(types::bus_kind_t::I2C),
                              0,
                              0,
                              1,
                              0,
                              0,
                              0,
                              0,
                              0,
                              0,
                              0,
                              0,
                              0};

    auto result = runner.run(data::ConstDataSpan{script, sizeof(script)});
    ASSERT_FALSE(result.has_value()) << "unexpected success";
    EXPECT_EQ(result.error(), error_t::PROTOCOL_ERROR) << "err=" << error::toString(result.error());
}

TEST(BytecodeRunner, StreamTransferWithoutHandlerIsUnsupported)
{
    bytecode::BytecodeRunner runner;
    uint8_t script[32] = {};
    data::MemorySink sink{data::DataSpan{script, sizeof(script)}};
    bytecode::BytecodeEncoder enc{sink};
    auto encoded = enc.streamTransfer(types::bus_kind_t::I2C, 0, 0, 0, 0, {});
    ASSERT_TRUE(encoded.has_value()) << "err=" << error::toString(encoded.error());
    auto ended = enc.end();
    ASSERT_TRUE(ended.has_value()) << "err=" << error::toString(ended.error());

    auto result = runner.run(data::ConstDataSpan{script, sink.written()});
    ASSERT_FALSE(result.has_value()) << "unexpected success";
    EXPECT_EQ(result.error(), error_t::UNSUPPORTED) << "err=" << error::toString(result.error());
}

// ============================================================================
// Symmetric response pipeline
// ============================================================================

TEST(BytecodeRunner, BufferedScriptRunsWithoutExtraBlockingReads)
{
    // Latency regression guard: a fully buffered script must execute
    // without further blocking reads (each read models a potential
    // full-timeout wait on a real stream). The 1-byte LenVar peek keeps
    // already-arrived instructions executing immediately.
    Rig rig;
    uint8_t script[32] = {};
    data::MemorySink sink{data::DataSpan{script, sizeof(script)}};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.delayMs(1).has_value());
    ASSERT_TRUE(enc.delayMs(2).has_value());
    ASSERT_TRUE(enc.end().has_value());
    const size_t script_len = sink.written();

    FakeStreamReader stream;
    stream.feed(script, script_len);
    uint8_t scratch[64] = {};
    data::StreamSource source{stream, data::DataSpan{scratch, sizeof(scratch)}};

    g_delay_total = 0;
    auto consumed = rig.runner.run(source);
    ASSERT_TRUE(consumed.has_value());
    EXPECT_EQ(consumed.value(), script_len);
    EXPECT_EQ(g_delay_total, 3u);
    EXPECT_EQ(stream.read_calls, 1u);  // one read filled the buffer; the rest ran from it
}

TEST(BytecodeRunner, RunsFromChunkedStream)
{
    Rig rig;
    rig.i2c_bus.rx_script = {0x77};

    uint8_t script[64] = {};
    data::MemorySink sink{data::DataSpan{script, sizeof(script)}};
    bytecode::BytecodeEncoder enc{sink};
    const uint8_t tx[] = {0x01, 0x02, 0x03, 0x04, 0x05};
    ASSERT_TRUE(enc.delayMs(1).has_value());
    ASSERT_TRUE(enc.transfer(0, i2c::TransferDesc{}, {tx, sizeof(tx)}, 1, 3).has_value());
    ASSERT_TRUE(enc.end().has_value());
    // Recover the encoded length: find it via a MemorySink-independent
    // counter - encode again into a sized probe is overkill; instead use
    // the fact that the script is terminator-delimited and feed it all.

    FakeStreamReader stream;
    stream.max_chunk = 3;  // force the grow-the-peek loop
    stream.feed(script, sizeof(script));

    uint8_t scratch[64] = {};
    data::StreamSource source{stream, data::DataSpan{scratch, sizeof(scratch)}};

    g_delay_total = 0;
    auto consumed = rig.runner.run(source);
    ASSERT_TRUE(consumed.has_value());
    EXPECT_EQ(g_delay_total, 1u);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 1u);
    ASSERT_EQ(rig.i2c_bus.tx_bytes.size(), sizeof(tx));
    EXPECT_EQ(std::memcmp(rig.i2c_bus.tx_bytes.data(), tx, sizeof(tx)), 0);
    EXPECT_EQ(rig.runner.storedData(3).size, 1u);
}

// ---- Symmetric trust boundary -----------------------------------------

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}

TEST(BytecodeEncoder, TypedIoWaitsRoundUpAndRejectUnrepresentableFiniteValuesBeforeEmission)
{
    uint8_t buffer[128]{};
    data::MemorySink sink{buffer, sizeof(buffer)};
    bytecode::BytecodeEncoder encoder{sink};
    uart::AccessConfig uart_cfg{};
    uart_cfg.first_byte_timeout = bus::WaitFor::us(1001);
    ASSERT_TRUE(encoder.configure(0, uart_cfg).has_value());
    // Instruction header + kind/id, then baud, then first-byte wait.
    const auto encoded = static_cast<uint32_t>(buffer[8]) | (static_cast<uint32_t>(buffer[9]) << 8);
    EXPECT_EQ(encoded, 2u);
    const auto written     = sink.written();
    uart_cfg.write_timeout = bus::WaitFor::ms(uint64_t{UINT32_MAX});
    auto invalid_uart      = encoder.configure(0, uart_cfg);
    EXPECT_FALSE(invalid_uart.has_value());
    if (!invalid_uart.has_value()) {
        EXPECT_EQ(invalid_uart.error(), error::error_t::UNSUPPORTED);
    }
    EXPECT_EQ(sink.written(), written);
    lhal::v2::i2s::AccessConfig i2s_cfg{};
    i2s_cfg.read_timeout = bus::WaitFor::ms(UINT64_MAX);
    auto invalid_i2s     = encoder.i2sConfig(0, i2s_cfg);
    EXPECT_FALSE(invalid_i2s.has_value());
    if (!invalid_i2s.has_value()) {
        EXPECT_EQ(invalid_i2s.error(), error::error_t::UNSUPPORTED);
    }
    lhal::v2::pdm::AccessConfig pdm_cfg{};
    pdm_cfg.read_timeout = bus::WaitFor::ms(uint64_t{UINT32_MAX});
    auto invalid_pdm     = encoder.pdmConfig(0, pdm_cfg);
    EXPECT_FALSE(invalid_pdm.has_value());
    if (!invalid_pdm.has_value()) {
        EXPECT_EQ(invalid_pdm.error(), error::error_t::UNSUPPORTED);
    }
    EXPECT_EQ(sink.written(), written);
}

TEST(BytecodeRunner, RequestWaitStillExpiresDuringAcquisition)
{
    Rig rig;
    RunnerAccess::setRequestWait(rig.runner, bus::WaitFor::ms(20));
    rig.i2c_bus.lock_delay_ms = 40;
    uint8_t script[128]{};
    data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    auto t = encoder.transfer(0, i2c::TransferDesc{}, {}, 0);
    ASSERT_TRUE(t.has_value()) << error::toString(t.error());
    auto e = encoder.end();
    ASSERT_TRUE(e.has_value()) << error::toString(e.error());
    auto ran = rig.runner.run({script, sink.written()});
    ASSERT_FALSE(ran.has_value());
    EXPECT_EQ(ran.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 0u);
    rig.i2c_bus.lock_delay_ms = 0;
    auto acquired             = rig.i2c_acc.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    EXPECT_TRUE(rig.i2c_acc.endAccess().has_value());
}

TEST(BytecodeRunner, LocalTransferWithoutBusWaitUsesTheConfiguredAcquisitionWait)
{
    for (bool finite : {false, true}) {
        Rig rig;
        auto config = rig.i2c_acc.getConfig();
        if (finite) config.lock_wait = bus::WaitFor::ms(7);
        auto configured = rig.i2c_acc.setConfig(config);
        ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
        uint8_t script[128]{};
        data::MemorySink sink{script, sizeof(script)};
        bytecode::BytecodeEncoder encoder{sink};
        auto t = encoder.transfer(0, i2c::TransferDesc{}, {}, 0);
        ASSERT_TRUE(t.has_value()) << error::toString(t.error());
        auto e = encoder.end();
        ASSERT_TRUE(e.has_value()) << error::toString(e.error());
        auto ran = rig.runner.run({script, sink.written()});
        ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
        if (finite)
            EXPECT_LE(rig.i2c_bus.last_lock_ms, 7u);
        else
            EXPECT_EQ(rig.i2c_bus.last_lock_ms, types::TIMEOUT_FOREVER);
        EXPECT_TRUE(rig.i2c_bus.last_interval.forever());
    }
}

TEST(BytecodeRunner, I2cDataSuccessPreservesEndingForTemporaryAndBorrowedAccess)
{
    for (bool borrowed : {false, true}) {
        for (auto ending : {bus::EndState::Released, bus::EndState::Unknown, bus::EndState::Stuck}) {
            Rig rig;
            rig.i2c_bus.reported_ending = ending;
            rig.i2c_bus.reported_ending_error =
                ending == bus::EndState::Stuck ? error::error_t::IO_ERROR : error::error_t::OK;
            rig.i2c_bus.rx_script = {0xA5};
            if (borrowed) {
                auto begun = rig.i2c_acc.beginAccess(bus::WaitFor::ms(1000));
                ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
            }
            uint8_t script[128]{};
            data::MemorySink sink{script, sizeof(script)};
            bytecode::BytecodeEncoder encoder{sink};
            auto encoded = encoder.transfer(0, i2c::TransferDesc{}, {}, 1, 0);
            ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
            encoded = encoder.end();
            ASSERT_TRUE(encoded.has_value()) << error::toString(encoded.error());
            auto ran = rig.runner.run({script, sink.written()});
            ASSERT_TRUE(ran.has_value()) << error::toString(ran.error());
            auto outcome = RunnerAccess::executionOutcome(rig.runner, error::error_t::OK);
            EXPECT_EQ(outcome.operation(), error::error_t::OK);
            EXPECT_EQ(outcome.ending(), ending);
            EXPECT_EQ(outcome.endingError(), rig.i2c_bus.reported_ending_error);
            ASSERT_EQ(rig.runner.storedData(0).size, 1u);
            EXPECT_EQ(rig.runner.storedData(0).data[0], 0xA5);
            EXPECT_EQ(rig.i2c_acc.inAccess(), borrowed);
            if (borrowed) {
                (void)rig.i2c_acc.endAccess();
            }
        }
    }
}

TEST(BytecodeRunner, PhysicalBusIdentityIsStableWhileDifferentHandleAccessesRun)
{
    auto& hal         = lhal::v2::getLovyan_Hal();
    auto first_handle = hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(first_handle.has_value()) << "err=" << error::toString(first_handle.error());
    auto second_handle = hal.I2C.acquire(i2c::BusConfig{}.setPinScl(19).setPinSda(18));
    ASSERT_TRUE(second_handle.has_value()) << "err=" << error::toString(second_handle.error());

    {
        i2c::MasterAccessConfig config{};
        config.address = 0x48;
        config.freq    = 100000;
        i2c::MasterAccessor first{*first_handle, config};
        i2c::MasterAccessor second{*second_handle, config};
        bytecode::BytecodeRunner runner;
        ASSERT_TRUE(runner.registerI2C(0, first).has_value());
        ASSERT_TRUE(runner.registerI2C(1, second).has_value());
        const int first_slot  = RunnerAccess::findBindingSlot(runner, types::bus_kind_t::I2C, 0);
        const int second_slot = RunnerAccess::findBindingSlot(runner, types::bus_kind_t::I2C, 1);
        ASSERT_GE(first_slot, 0);
        ASSERT_GE(second_slot, 0);

        std::atomic<bool> stop{false};
        std::atomic<bool> access_ok{true};
        std::atomic<unsigned> started{0};
        auto exercise = [&](i2c::MasterAccessor& accessor) {
            started.fetch_add(1, std::memory_order_release);
            while (!stop.load(std::memory_order_acquire)) {
                auto begun = accessor.beginAccess(bus::WaitFor::ms(100));
                if (!begun.has_value()) {
                    access_ok.store(false, std::memory_order_release);
                    return;
                }
                auto ended = accessor.endAccess();
                if (!ended.has_value()) {
                    access_ok.store(false, std::memory_order_release);
                    return;
                }
            }
        };
        std::thread first_access{exercise, std::ref(first)};
        std::thread second_access{exercise, std::ref(second)};
        while (started.load(std::memory_order_acquire) != 2) std::this_thread::yield();
        for (size_t i = 0; i < 10000; ++i) {
            const uint32_t mask = RunnerAccess::sharingSlotMask(runner, types::bus_kind_t::I2C, 0);
            EXPECT_NE(mask & (uint32_t{1} << static_cast<size_t>(first_slot)), 0u);
            EXPECT_EQ(mask & (uint32_t{1} << static_cast<size_t>(second_slot)), 0u);
        }
        stop.store(true, std::memory_order_release);
        first_access.join();
        second_access.join();
        EXPECT_TRUE(access_ok.load(std::memory_order_acquire));
    }

    auto first_closed = hal.I2C.close(*first_handle);
    EXPECT_TRUE(first_closed.has_value()) << "err=" << error::toString(first_closed.error());
    auto second_closed = hal.I2C.close(*second_handle);
    EXPECT_TRUE(second_closed.has_value()) << "err=" << error::toString(second_closed.error());
}

TEST(BytecodeExtension, ExtensionHandlerDispatchesAndFallsBack)
{
    struct ExtState {
        uint8_t last_opcode = 0;
        size_t last_len     = 0;
        size_t handled      = 0;
    } state{};

    auto handler = [](void* ctx, uint8_t opcode,
                      data::ConstDataSpan payload) -> lhal::v2::result_t<bytecode::BytecodeRunner::ExtensionStatus> {
        auto& s = *static_cast<ExtState*>(ctx);
        if (opcode == 0x7Au) {
            s.last_opcode = opcode;
            s.last_len    = payload.size;
            ++s.handled;
            return bytecode::BytecodeRunner::ExtensionStatus::Handled;
        }
        if (opcode == 0xFAu) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return bytecode::BytecodeRunner::ExtensionStatus::Unhandled;
    };

    bytecode::BytecodeRunner runner;
    runner.setExtensionHandler(handler, &state);

    // 1. Handled custom opcode (0x7A, 2-byte payload) + unhandled non-critical (0x7B, 0-byte payload)
    const uint8_t script_ok[] = {
        0x03, 0x7A, 0x11, 0x22, 0x01, 0x7B, 0x00,
    };
    auto r1 = runner.run(data::ConstDataSpan{script_ok, sizeof(script_ok)});
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(state.handled, 1u);
    EXPECT_EQ(state.last_opcode, 0x7Au);
    EXPECT_EQ(state.last_len, 2u);
    EXPECT_EQ(runner.unknownSkipped(), 1u);

    // 2. Unhandled critical opcode still aborts with PROTOCOL_ERROR.
    const uint8_t script_crit[] = {0x01, 0xFB, 0x00};
    auto r2                     = runner.run(data::ConstDataSpan{script_crit, sizeof(script_crit)});
    ASSERT_FALSE(r2.has_value());
    EXPECT_EQ(r2.error(), error::error_t::PROTOCOL_ERROR);

    // 3. Extension error propagates directly.
    const uint8_t script_err[] = {0x01, 0xFA, 0x00};
    auto r3                    = runner.run(data::ConstDataSpan{script_err, sizeof(script_err)});
    ASSERT_FALSE(r3.has_value());
    EXPECT_EQ(r3.error(), error::error_t::INVALID_ARGUMENT);
}

TEST(BytecodeLocalExt, DelayUsAndVariableDelayMs)
{
    uint8_t encoded_delay[16]{};
    data::MemorySink encoded_sink{encoded_delay, sizeof(encoded_delay)};
    bytecode::BytecodeEncoder encoded{encoded_sink};
    ASSERT_TRUE(encoded.delayMs(130).has_value());
    ASSERT_EQ(encoded_sink.written(), 3u);
    EXPECT_EQ(encoded_delay[0], 2u);
    EXPECT_EQ(encoded_delay[1], static_cast<uint8_t>(bytecode::OpCode::DelayMs));
    EXPECT_EQ(encoded_delay[2], 130u);

    namespace bc                  = bytecode::cx;
    static constexpr auto kScript = bc::makeScript(bc::delayUs<10>(), bc::delayUs<500>(), bc::delayMs<130>());
    // [2,0x82,10] (3B) + [3,0x82,0xF4,0x01] (4B) + [2,0x81,130] (3B) + [0] (1B) = 11B
    static_assert(kScript.size() == 11, "variable-width LE delay encoding must be exact size");

    static std::vector<uint32_t> us_log;
    static std::vector<uint32_t> ms_log;
    us_log.clear();
    ms_log.clear();

    bytecode::BytecodeRunner runner;
    runner.setDelayUsFn([](uint32_t us) { us_log.push_back(us); });
    runner.setDelayFn([](uint32_t ms) { ms_log.push_back(ms); });

    auto r = runner.run(kScript.span());
    ASSERT_TRUE(r.has_value()) << error::toString(r.error());
    ASSERT_EQ(us_log.size(), 2u);
    EXPECT_EQ(us_log[0], 10u);
    EXPECT_EQ(us_log[1], 500u);
    ASSERT_EQ(ms_log.size(), 1u);
    EXPECT_EQ(ms_log[0], 130u);

    // Invalid 0-byte or 5-byte DelayUs payload is rejected.
    const uint8_t bad_empty[] = {0x01, static_cast<uint8_t>(bytecode::OpCode::DelayUs), 0x00};
    EXPECT_EQ(runner.run({bad_empty, sizeof(bad_empty)}).error(), error::error_t::PROTOCOL_ERROR);
    const uint8_t bad_wide[] = {0x06, static_cast<uint8_t>(bytecode::OpCode::DelayUs), 1, 2, 3, 4, 5, 0x00};
    EXPECT_EQ(runner.run({bad_wide, sizeof(bad_wide)}).error(), error::error_t::PROTOCOL_ERROR);
}

TEST(BytecodeLocalExt, I2cMaskedWriteRmw1BAnd2B)
{
    namespace bc = bytecode::cx;
    Rig rig;
    rig.i2c_bus.rx_script = {0x5Au};

    static constexpr auto kRmw1 = bc::makeScript(bc::i2cMaskedWrite8(0, 0x16, 0x0F, 0x03));
    auto r1                     = rig.runner.run(kRmw1.span());
    ASSERT_TRUE(r1.has_value()) << error::toString(r1.error());
    EXPECT_EQ(rig.i2c_bus.transfer_count, 2u);  // 1 read + 1 write
    ASSERT_EQ(rig.i2c_bus.prefix.size(), 1u);
    EXPECT_EQ(rig.i2c_bus.prefix[0], 0x16u);
    ASSERT_EQ(rig.i2c_bus.tx_bytes.size(), 1u);
    EXPECT_EQ(rig.i2c_bus.tx_bytes[0], 0x53u);  // (0x5A & ~0x0F) | (0x03 & 0x0F)

    // 2-byte register address RMW
    rig.i2c_bus.tx_bytes.clear();
    rig.i2c_bus.rx_script       = {0xF0u};
    static constexpr auto kRmw2 = bc::makeScript(bc::i2cMaskedWrite16(0, 0x01, 0x23, 0x0F, 0x05));
    auto r2                     = rig.runner.run(kRmw2.span());
    ASSERT_TRUE(r2.has_value()) << error::toString(r2.error());
    ASSERT_EQ(rig.i2c_bus.prefix.size(), 2u);
    EXPECT_EQ(rig.i2c_bus.prefix[0], 0x01u);
    EXPECT_EQ(rig.i2c_bus.prefix[1], 0x23u);
    ASSERT_EQ(rig.i2c_bus.tx_bytes.size(), 1u);
    EXPECT_EQ(rig.i2c_bus.tx_bytes[0], 0xF5u);

    // mask == 0 must fail with PROTOCOL_ERROR.
    const uint8_t bad_mask[] = {0x06, static_cast<uint8_t>(bytecode::OpCode::I2cMaskedWrite), 0, 1, 0x10, 0x00, 0xFF,
                                0x00};
    EXPECT_EQ(rig.runner.run({bad_mask, sizeof(bad_mask)}).error(), error::error_t::PROTOCOL_ERROR);
}

TEST(BytecodeLocalExt, I2cWaitReadyStepNonBlockingAndTransactionGuard)
{
    namespace bc = bytecode::cx;
    Rig rig;
    rig.i2c_bus.nack_remaining = 2;

    static constexpr auto kWait = bc::makeScript(bc::i2cWaitReady(0, 5000, 1000));
    bytecode::BytecodeExecution exec;
    rig.runner.start(exec, kWait.span());

    // t=0: probe #1 -> NACK, yields Pending(1000us) with I2C access released.
    auto s1 = rig.runner.step(exec, 0);
    ASSERT_EQ(s1.state, bytecode::StepState::Pending);
    EXPECT_EQ(s1.wait_us, 1000u);
    EXPECT_FALSE(rig.i2c_acc.inAccess());

    // t=500: not yet next probe -> still Pending(500us), no extra probe.
    auto s2 = rig.runner.step(exec, 500);
    ASSERT_EQ(s2.state, bytecode::StepState::Pending);
    EXPECT_EQ(s2.wait_us, 500u);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 1u);

    // t=1000: probe #2 -> NACK, yields Pending(1000us).
    auto s3 = rig.runner.step(exec, 1000);
    ASSERT_EQ(s3.state, bytecode::StepState::Pending);
    EXPECT_EQ(s3.wait_us, 1000u);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 2u);

    // t=2000: probe #3 -> ACK -> Done!
    auto s4 = rig.runner.step(exec, 2000);
    ASSERT_EQ(s4.state, bytecode::StepState::Done);
    EXPECT_EQ(rig.i2c_bus.transfer_count, 3u);

    // Timeout case: NACK until deadline.
    rig.i2c_bus.nack_remaining = 10;
    bytecode::BytecodeExecution exec_to;
    rig.runner.start(exec_to, kWait.span());
    EXPECT_EQ(rig.runner.step(exec_to, 0).state, bytecode::StepState::Pending);
    auto st = rig.runner.step(exec_to, 5000);
    ASSERT_EQ(st.state, bytecode::StepState::Error);
    EXPECT_EQ(st.error, error::error_t::TIMEOUT_ERROR);

    // Pending inside an open SPI protocol transaction is rejected with INVALID_STATE.
    uint8_t tx_buf[32]{};
    data::MemorySink sink{tx_buf, sizeof(tx_buf)};
    bytecode::BytecodeEncoder enc{sink};
    ASSERT_TRUE(enc.busAccessBegin(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.delayUs(100).has_value());
    ASSERT_TRUE(enc.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(enc.end().has_value());
    bytecode::BytecodeExecution exec_cs;
    rig.runner.start(exec_cs, {tx_buf, sink.written()});
    auto scs = rig.runner.step(exec_cs, 0);
    ASSERT_EQ(scs.state, bytecode::StepState::Error);
    EXPECT_EQ(scs.error, error::error_t::INVALID_STATE);
    // Clean up open transaction left by the aborted script.
    uint8_t end_buf[8]{};
    data::MemorySink end_sink{end_buf, sizeof(end_buf)};
    bytecode::BytecodeEncoder end_enc{end_sink};
    ASSERT_TRUE(end_enc.busAccessEnd(types::bus_kind_t::SPI, 0).has_value());
    ASSERT_TRUE(end_enc.end().has_value());
    ASSERT_TRUE(rig.runner.run({end_buf, end_sink.written()}).has_value());
}

TEST(BytecodeLocalExt, ConstexprSt7789InitAutoGroupedAndStep)
{
    namespace bc = bytecode::cx;
    // Exact ST7789 list0 (13 commands + 130ms delay after SLPOUT).
    static constexpr auto kSt7789Init = bc::makeScript(bc::spiSeq(
        0, bc::cmd(0xB7, 0x35), bc::cmd(0xBB, 0x28), bc::cmd(0xC0, 0x0C), bc::cmd(0xC2, 0x01, 0xFF),
        bc::cmd(0xC3, 0x10), bc::cmd(0xC4, 0x20), bc::cmd(0xD0, 0xA4, 0xA1), bc::cmd(0xB0, 0x00, 0xC0),
        bc::cmd(0xE0, 0xD0, 0x00, 0x02, 0x07, 0x0A, 0x28, 0x32, 0x44, 0x42, 0x06, 0x0E, 0x12, 0x14, 0x17),
        bc::cmd(0xE1, 0xD0, 0x00, 0x02, 0x07, 0x0A, 0x28, 0x31, 0x54, 0x47, 0x0E, 0x1C, 0x17, 0x1B, 0x1E),
        bc::cmd(0x11),  // SLPOUT
        bc::delayMs<130>(),
        bc::cmd(0x38),  // IDMOFF
        bc::cmd(0x29)   // DISPON
        ));
    // Batch1: 4B hdr + 61B entries + 1B term = 66B; DelayMs<130>: 3B; Batch2: 4B hdr + 4B entries + 1B term = 9B; end:
    // 1B => 79B
    static_assert(kSt7789Init.size() == 79, "ST7789 init bytecode must be compact (79B vs M5GFX 76B)");

    Rig rig;
    bytecode::BytecodeExecution exec;
    rig.runner.start(exec, kSt7789Init.span());

    // Step 1 at t=0: executes first 11 SPI commands, then yields Pending(130000us) for DelayMs<130>.
    auto s1 = rig.runner.step(exec, 0);
    ASSERT_EQ(s1.state, bytecode::StepState::Pending);
    EXPECT_EQ(s1.wait_us, 130000u);
    EXPECT_EQ(rig.spi_bus.transfer_count, 11u);
    EXPECT_EQ(rig.spi_bus.last_desc.command, 0x11u);
    EXPECT_EQ(rig.spi_bus.last_desc.command_bytes, 1u);
    EXPECT_EQ(rig.spi_bus.last_desc.command_dc_level, 0);
    EXPECT_EQ(rig.spi_bus.last_desc.data_dc_level, 1);
    EXPECT_FALSE(rig.spi_acc.inAccess());

    // Step 2 at t=130000: executes remaining 2 SPI commands (IDMOFF, DISPON) and finishes.
    auto s2 = rig.runner.step(exec, 130000);
    ASSERT_EQ(s2.state, bytecode::StepState::Done);
    EXPECT_EQ(rig.spi_bus.transfer_count, 13u);
    EXPECT_EQ(rig.spi_bus.last_desc.command, 0x29u);
    EXPECT_EQ(rig.spi_bus.begin_count, 13u);
    EXPECT_EQ(rig.spi_bus.end_count, 13u);
}

TEST(BytecodeLocalExt, ConstexprPmicStopwatchPowerOnAndStep)
{
    namespace bc = bytecode::cx;
    // M5GFX pmic_ops::stopwatch_power_on equivalent (19 ops: 2 I2C devices on bus_id 0 & 1, GPIO39, wait_ready, 3
    // delays).
    static constexpr auto kPowerOn =
        bc::makeScript(bc::i2cWrite8(0, 0x09, 0x00), bc::i2cWrite8(0, 0x0A, 0x00), bc::i2cBitOn(0, 0x06, 0x17),
                       bc::gpioSetMode(types::gpio_mode_t::Output, 5), bc::gpioWriteHigh(5),
                       bc::i2cWaitReady(1, 500000, 1000), bc::i2cWrite8(1, 0x23, 0x00), bc::i2cBitOff(1, 0x13, 0x9C),
                       bc::i2cBitOn(1, 0x03, 0x9C), bc::i2cBitOn(1, 0x05, 0x98), bc::delayMs<10>(),
                       bc::i2cBitOff(1, 0x05, 0x18), bc::delayMs<8>(), bc::i2cBitOn(1, 0x05, 0x18), bc::delayMs<2>(),
                       bc::i2cBitOff(1, 0x14, 0x02), bc::i2cBitOn(1, 0x04, 0x02), bc::i2cBitOff(1, 0x06, 0x02));
    // Compact ROM table: 123B (vs M5GFX ops::op_t 228B).
    static_assert(kPowerOn.size() == 123, "stopwatch_power_on bytecode must be exact 123B");

    Rig rig;
    // Register second I2C device (IOE1) on bus_id=1 sharing the same capture bus.
    i2c::MasterAccessConfig ioe1_cfg{};
    ioe1_cfg.address = 0x4F;
    ioe1_cfg.freq    = 100000;
    i2c::MasterAccessor ioe1_acc{rig.i2c_bus, ioe1_cfg};
    ASSERT_TRUE(rig.runner.registerI2C(1, ioe1_acc).has_value());
    rig.i2c_bus.rx_script = {0x00u};

    bytecode::BytecodeExecution exec;
    rig.runner.start(exec, kPowerOn.span());

    uint64_t now  = 0;
    size_t yields = 0;
    for (;;) {
        auto sr = rig.runner.step(exec, now);
        if (sr.state == bytecode::StepState::Done) {
            break;
        }
        ASSERT_EQ(sr.state, bytecode::StepState::Pending) << error::toString(sr.error);
        now += sr.wait_us;
        ++yields;
        ASSERT_LE(yields, 10u);
    }
    EXPECT_EQ(yields, 3u);   // 3 delays (10ms + 8ms + 2ms); wait_ready ACKed immediately
    EXPECT_EQ(now, 20000u);  // 20ms total simulated wait
}

TEST(BytecodeLocalExt, BorrowBindingsCopiesDelayUsFn)
{
    static uint32_t captured_us = 0;
    captured_us                 = 0;

    bytecode::BytecodeRunner primary;
    primary.setDelayUsFn([](uint32_t us) { captured_us += us; });

    bytecode::BytecodeRunner worker;
    RunnerAccess::borrowBindingsFrom(worker, primary);

    namespace bc                 = bytecode::cx;
    static constexpr auto kDelay = bc::makeScript(bc::delayUs<42>());
    auto res                     = worker.run(kDelay.span());
    ASSERT_TRUE(res.has_value());
    EXPECT_EQ(captured_us, 42u);
}

TEST(BytecodeLocalExt, StepRejectsOverflowingLenVar)
{
    bytecode::BytecodeRunner runner;
    // FE FF FF FF FF encodes LenVar value = 0xFFFFFFFF (would wrap consumed+value on 32-bit size_t).
    static constexpr uint8_t kHostile[] = {0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0x01};
    bytecode::BytecodeExecution exec;
    runner.start(exec, data::ConstDataSpan{kHostile, sizeof(kHostile)});
    auto sr = runner.step(exec, 0);
    ASSERT_EQ(sr.state, bytecode::StepState::Error);
    EXPECT_TRUE(sr.error == error::error_t::PROTOCOL_ERROR || sr.error == error::error_t::BUFFER_UNDERFLOW);
    EXPECT_FALSE(exec.active());
}
