// SPDX-License-Identifier: MIT
// Software SPI tier-A seam-policy conformance (spec/design/spi.md §backend
// 実装 seam): transactional underflow on a stalled Source, full-duplex
// paired clipping to the shorter contiguous lend (a short RX lend must not
// drop overlap bytes nor run extra clocks), zero-lend RX degradation, and
// TX-advance-before-RX-commit ordering. The wire itself is observed through
// the same recording gpio::IPort rig as test_software_spi_wire_order.

#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace {
namespace v2    = lhal::v2;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
using lhal::v2::result_t;

struct PinEvent {
    uint32_t pin = 0;
    bool level   = false;
};

class RecordingPort : public v2::gpio::IPort {
public:
    explicit RecordingPort(std::vector<PinEvent>& log) : _log(log)
    {
    }

protected:
    void _writePinEncoded(uint32_t encoded_num, bool value) override
    {
        _log.push_back({encoded_num, value});
        if (encoded_num < 32) {
            _levels = value ? (_levels | (1u << encoded_num)) : (_levels & ~(1u << encoded_num));
        }
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        return encoded_num < 32 && ((_levels >> encoded_num) & 1u) != 0;
    }
    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t, v2::types::gpio_mode_t) override
    {
        return {};
    }
    v2::types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<v2::types::gpio_local_pin_t>(encoded_num);
    }
    uint32_t _fromLocalPin(v2::types::gpio_local_pin_t pin_index) const override
    {
        return static_cast<uint32_t>(pin_index);
    }

private:
    std::vector<PinEvent>& _log;
    uint32_t _levels = 0;
};

class RecordingGPIO : public v2::gpio::IGPIO {
public:
    explicit RecordingGPIO(RecordingPort& port) : _port(port)
    {
    }
    v2::gpio::IPort* portForPin(v2::types::gpio_local_pin_t) const override
    {
        return &_port;
    }
    v2::gpio::IPort* getPort(uint8_t) const override
    {
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return 5;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }

private:
    RecordingPort& _port;
};

constexpr v2::types::gpio_slot_t kSlot = 2;
constexpr uint32_t kPinClk             = 0;
constexpr uint32_t kPinMosi            = 1;
constexpr uint32_t kPinMiso            = 2;
constexpr uint32_t kPinCs              = 3;

// CLK transitions inside the CS-low window. 16 per exchanged byte, plus at
// most a couple of idle-park edges at the end of a transfer.
size_t clkTransitionsInCsWindow(const std::vector<PinEvent>& log)
{
    bool clk     = false;
    bool cs      = true;
    size_t count = 0;
    for (const auto& ev : log) {
        if (ev.pin == kPinCs) {
            cs = ev.level;
        } else if (ev.pin == kPinClk) {
            const bool transitioned = ev.level != clk;
            clk                     = ev.level;
            if (transitioned && !cs) {
                ++count;
            }
        }
    }
    return count;
}

// Source that yields `avail` bytes and then stalls (empty peek while
// eof()/closed() stay false).
class StallingSource : public data::Source {
public:
    StallingSource(const uint8_t* bytes, size_t avail) : _bytes{bytes}, _avail{avail}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(_avail - _pos, max_len);
        return data::ConstDataSpan{(n > 0) ? _bytes + _pos : nullptr, n};
    }
    result_t<void> advance(size_t n) override
    {
        _pos = std::min(_avail, _pos + n);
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
    const uint8_t* _bytes;
    size_t _avail;
    size_t _pos = 0;
};

// Source whose producer detached after `avail` bytes: peek goes empty with
// closed() == true while eof() stays false — the natural-short side of the
// stalled-producer distinction.
class ClosedShortSource : public data::Source {
public:
    ClosedShortSource(const uint8_t* bytes, size_t avail) : _bytes{bytes}, _avail{avail}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(_avail - _pos, max_len);
        return data::ConstDataSpan{(n > 0) ? _bytes + _pos : nullptr, n};
    }
    result_t<void> advance(size_t n) override
    {
        _pos = std::min(_avail, _pos + n);
        return {};
    }
    bool eof() const override
    {
        return false;
    }
    bool closed() const override
    {
        return true;
    }

private:
    const uint8_t* _bytes;
    size_t _avail;
    size_t _pos = 0;
};

// Source lending fixed-size chunks with a consumption counter.
class ChunkedSource : public data::Source {
public:
    ChunkedSource(const uint8_t* bytes, size_t len, size_t chunk) : _bytes{bytes}, _len{len}, _chunk{chunk}
    {
    }
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(std::min(_chunk, _len - _pos), max_len);
        return data::ConstDataSpan{_bytes + _pos, n};
    }
    result_t<void> advance(size_t n) override
    {
        _pos = std::min(_len, _pos + n);
        return {};
    }
    bool eof() const override
    {
        return _pos >= _len;
    }
    size_t consumed() const
    {
        return _pos;
    }

private:
    const uint8_t* _bytes;
    size_t _len;
    size_t _chunk;
    size_t _pos = 0;
};

// Sink lending at most `lend` bytes per reserve.
class ShortLendSink : public data::Sink {
public:
    explicit ShortLendSink(size_t lend) : _lend{lend}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return data::DataSpan{_buffer + _committed, std::min(_lend, max_len)};
    }
    result_t<void> commit(size_t n) override
    {
        _committed += n;
        return {};
    }
    bool closed() const override
    {
        return false;
    }

    uint8_t _buffer[64] = {};
    size_t _committed   = 0;

private:
    size_t _lend;
};

// Sink that lends normally but fails the commit.
class FailingCommitSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        return data::DataSpan{_buffer, std::min(sizeof(_buffer), max_len)};
    }
    result_t<void> commit(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    bool closed() const override
    {
        return false;
    }

private:
    uint8_t _buffer[16] = {};
};

class SoftwareSpiPolicy : public ::testing::Test {
protected:
    void SetUp() override
    {
        auto added = v2::Lovyan_Hal.Gpio.addGPIO(&_gpio, kSlot);
        ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());

        v2::spi::BusConfig cfg;
        cfg.pin_clk  = v2::types::makeGpioNumber(kSlot, kPinClk);
        cfg.pin_mosi = v2::types::makeGpioNumber(kSlot, kPinMosi);
        cfg.pin_miso = v2::types::makeGpioNumber(kSlot, kPinMiso);
        ASSERT_TRUE(_bus.init(cfg).has_value());

        _mcfg.pin_cs = v2::types::makeGpioNumber(kSlot, kPinCs);
        _mcfg.freq   = 1000000;
    }
    void TearDown() override
    {
        ASSERT_TRUE(_bus.close().has_value());
        ASSERT_TRUE(v2::Lovyan_Hal.Gpio.removeGPIO(kSlot).has_value());
    }

    std::vector<PinEvent> _log;
    RecordingPort _port{_log};
    RecordingGPIO _gpio{_port};
    v2::spi::Bus_software _bus;
    v2::spi::MasterAccessConfig _mcfg{};
};

TEST_F(SoftwareSpiPolicy, StalledSourceAbortsWithUnderflow)
{
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {1, 2};
    StallingSource source{payload, sizeof(payload)};  // stalls after 2 of 5 bytes

    auto written = dev.write(source, 5);
    ASSERT_FALSE(written.has_value());
    EXPECT_EQ(written.error(), error::error_t::BUFFER_UNDERFLOW);
}

TEST_F(SoftwareSpiPolicy, ClosedShortSourceIsANaturalShortWrite)
{
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {1, 2};
    ClosedShortSource source{payload, sizeof(payload)};  // detached producer, 2 of 5 bytes

    // The other pole of the stalled-producer distinction: a closed() source
    // that runs dry is a natural short transfer, not an underflow.
    auto written = dev.write(source, 5);
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(written.value(), sizeof(payload));
}

TEST_F(SoftwareSpiPolicy, HalfDuplexZeroLendSinkDegradesToWriteOnly)
{
    _mcfg.data_path = v2::spi::DataPath::HalfDuplex;
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {0x5A, 0xA5};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{0};

    // The zero-lend degrade fires right at the half-duplex tx->rx phase
    // boundary (enterRxPhase happens inside the same acquireChunk call).
    v2::bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(v2::spi::TransferDesc{}, &source, sizeof(payload), &sink, 4);
    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, 0u);
    EXPECT_EQ(sink._committed, 0u);

    const size_t transitions = clkTransitionsInCsWindow(_log);
    EXPECT_GE(transitions, sizeof(payload) * 16u);
    EXPECT_LE(transitions, sizeof(payload) * 16u + 1u);
}

TEST_F(SoftwareSpiPolicy, FullDuplexShortLendSinkReceivesAllOverlapBytes)
{
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{2};

    v2::bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(v2::spi::TransferDesc{}, &source, sizeof(payload), &sink, sizeof(payload));
    ASSERT_TRUE(totals.has_value());
    // Paired clipping: the short lend re-reserves per chunk, so the sink
    // absorbs every overlap byte instead of dropping what it could not hold.
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, sizeof(payload));
    EXPECT_EQ(sink._committed, sizeof(payload));

    // ...and no clocks ran beyond the paired 6-byte exchange (16 transitions
    // per byte; mode-0 enterDone parks the line with at most 1 extra
    // transition). The pre-clip behavior clocked extra RX-only bytes after
    // the exchange.
    const size_t transitions = clkTransitionsInCsWindow(_log);
    EXPECT_GE(transitions, sizeof(payload) * 16u);
    EXPECT_LE(transitions, sizeof(payload) * 16u + 1u);
}

TEST_F(SoftwareSpiPolicy, FullDuplexZeroLendSinkDegradesToWriteOnly)
{
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {0x5A, 0xA5, 0x3C};
    ChunkedSource source{payload, sizeof(payload), sizeof(payload)};
    ShortLendSink sink{0};

    v2::bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(v2::spi::TransferDesc{}, &source, sizeof(payload), &sink, sizeof(payload));
    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(payload));
    EXPECT_EQ(totals->rx, 0u);
    EXPECT_EQ(sink._committed, 0u);

    const size_t transitions = clkTransitionsInCsWindow(_log);
    EXPECT_GE(transitions, sizeof(payload) * 16u);
    EXPECT_LE(transitions, sizeof(payload) * 16u + 1u);
}

TEST_F(SoftwareSpiPolicy, CommitErrorStillAdvancesClockedTx)
{
    v2::spi::MasterAccessor dev{_bus, _mcfg};
    const uint8_t payload[] = {1, 2, 3, 4};
    ChunkedSource source{payload, sizeof(payload), 2};
    FailingCommitSink sink;

    v2::bus::ScopedAccess access{dev};
    ASSERT_TRUE(access.has_value()) << lhal::v2::error::toString(access.error());
    auto totals = dev.transfer(v2::spi::TransferDesc{}, &source, sizeof(payload), &sink, sizeof(payload));
    ASSERT_FALSE(totals.has_value());
    EXPECT_EQ(totals.error(), error::error_t::IO_ERROR);
    // Tier-A default parity: the first chunk's TX bytes were clocked out, so
    // the Source consumed them even though the sink failed to commit.
    EXPECT_EQ(source.consumed(), 2u);
}

TEST_F(SoftwareSpiPolicy, ZeroFreqRejectedBeforeLoweringCs)
{
    auto zero_cfg = _mcfg;
    zero_cfg.freq = 0;
    v2::spi::MasterAccessor dev{_bus, zero_cfg};

    _log.clear();
    auto begun = dev.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), error::error_t::INVALID_ARGUMENT);
    for (const auto& ev : _log) {
        EXPECT_FALSE(ev.pin == kPinCs && !ev.level) << "CS was lowered despite freq == 0";
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
