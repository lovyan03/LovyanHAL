// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <new>
#include <utility>
#include <vector>

// software SPI wire-order invariant: MOSI is valid on BOTH edges of its bit
// cell, i.e. the MOSI update is written before the launch edge, not after it.
//
// Why this matters (measured on real hardware): a classic ESP32 slave in
// CPHA=1 samples MOSI within tens of ns of the launch edge. A master that
// writes CLK first and MOSI second delays the data by one GPIO write gap,
// which such a slave reads as the PREVIOUS bit — the whole stream arrives
// shifted 1 bit late. Canonical doc = spec/design/spi.md wire-timing
// invariants.
//
// The rig records every pin write in program order through a recording
// gpio::IPort registered into the Lovyan_Hal.Gpio group (same slot mechanism as
// the virtual I2C harness), then replays CLK transitions inside the CS-low
// window and asserts the MOSI level at EVERY transition of a bit cell equals
// that cell's TX bit. The old CLK-then-MOSI order fails this at each launch
// edge; the MOSI-then-CLK order passes.

namespace {
namespace v2 = lhal::v2;

struct PinEvent {
    uint32_t pin = 0;
    bool level   = false;
    std::chrono::steady_clock::time_point at{};
};

// Single port serving all recorded pins; writes append to the shared log,
// reads return the last written level (MISO floats low: never written).
class RecordingPort : public v2::gpio::IPort {
public:
    explicit RecordingPort(std::vector<PinEvent>& log) : _log(log)
    {
    }

protected:
    void _writePinEncoded(uint32_t encoded_num, bool value) override
    {
        _log.push_back({encoded_num, value, std::chrono::steady_clock::now()});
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
constexpr uint32_t kPinDc              = 4;

bool bitAt(const uint8_t* bytes, size_t bit_index)
{
    return (bytes[bit_index >> 3] & (0x80u >> (bit_index & 7u))) != 0;
}

size_t dcWriteCount(const std::vector<PinEvent>& log)
{
    size_t count = 0;
    for (const auto& event : log) {
        if (event.pin == kPinDc) {
            ++count;
        }
    }
    return count;
}

// Walks the recorded write log and asserts that within the CS-low window,
// the MOSI level observed at every CLK transition matches the TX bit of the
// cell the transition belongs to. The bit index advances after each sample
// transition (CPHA=0: 1st, 3rd, ... transition; CPHA=1: 2nd, 4th, ...).
// Transitions after the last bit (the idle-park edge) are not asserted.
void assertMosiValidOnEveryEdge(const std::vector<PinEvent>& log, uint8_t spi_mode, const uint8_t* tx, size_t tx_len)
{
    const bool cpol = (spi_mode & 0x02) != 0;
    const bool cpha = (spi_mode & 0x01) != 0;

    bool clk               = cpol;
    bool mosi              = false;
    bool cs                = true;
    size_t transition      = 0;  // CLK transitions seen inside the CS window
    size_t bit_index       = 0;
    const size_t bit_count = tx_len * 8;

    for (const auto& ev : log) {
        switch (ev.pin) {
            case kPinMosi:
                mosi = ev.level;
                break;
            case kPinCs:
                cs = ev.level;
                break;
            case kPinClk: {
                const bool transitioned = ev.level != clk;
                clk                     = ev.level;
                if (!transitioned || cs) {
                    break;
                }
                ++transition;
                if (bit_index >= bit_count) {
                    break;  // trailing idle-park edge after the data
                }
                EXPECT_EQ(bitAt(tx, bit_index), mosi) << "MOSI not valid at CLK transition " << transition << " (mode "
                                                      << unsigned(spi_mode) << ", bit " << bit_index << ")";
                // CPHA=0 samples on odd transitions, CPHA=1 on even ones;
                // the cell is consumed once its sample transition passed.
                const bool sample_transition = cpha ? (transition % 2 == 0) : (transition % 2 == 1);
                if (sample_transition) {
                    ++bit_index;
                }
                break;
            }
            default:
                break;
        }
    }
    EXPECT_EQ(bit_count, bit_index) << "not all bits were clocked out (mode " << unsigned(spi_mode) << ")";
}

TEST(SoftwareSpiWireOrder, MosiValidOnLaunchAndSampleEdgesAllModes)
{
    std::vector<PinEvent> log;
    RecordingPort port{log};
    RecordingGPIO gpio{port};
    auto added = v2::Lovyan_Hal.Gpio.addGPIO(&gpio, kSlot);
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());

    const uint8_t tx[2] = {0xA5, 0x3C};

    for (uint8_t mode = 0; mode < 4; ++mode) {
        v2::spi::Bus_software bus;
        v2::spi::BusConfig cfg;
        cfg.pin_clk  = v2::types::makeGpioNumber(kSlot, kPinClk);
        cfg.pin_mosi = v2::types::makeGpioNumber(kSlot, kPinMosi);
        cfg.pin_miso = v2::types::makeGpioNumber(kSlot, kPinMiso);
        ASSERT_TRUE(bus.init(cfg).has_value()) << "mode " << unsigned(mode);

        v2::spi::MasterAccessConfig mcfg{};
        mcfg.pin_cs   = v2::types::makeGpioNumber(kSlot, kPinCs);
        mcfg.freq     = 1000000;
        mcfg.spi_mode = static_cast<v2::spi::Mode>(mode);
        v2::spi::MasterAccessor dev{bus, mcfg};

        log.clear();
        ASSERT_TRUE(dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value()) << "mode " << unsigned(mode);
        uint8_t rx[2] = {0, 0};
        auto start    = dev.transfer(v2::spi::TransferDesc{}, lhal::v2::data::ConstDataSpan{tx, sizeof(tx)},
                                     lhal::v2::data::DataSpan{rx, sizeof(rx)});
        ASSERT_TRUE(start.has_value()) << "mode " << unsigned(mode);
        ASSERT_TRUE(dev.endAccess().has_value()) << "mode " << unsigned(mode);

        assertMosiValidOnEveryEdge(log, mode, tx, sizeof(tx));
        ASSERT_TRUE(bus.close().has_value());
    }

    ASSERT_TRUE(v2::Lovyan_Hal.Gpio.removeGPIO(kSlot).has_value());
}

TEST(SoftwareSpiWireOrder, PhaseSpecificDcOverridesLegacyLevel)
{
    std::vector<PinEvent> log;
    RecordingPort port{log};
    RecordingGPIO gpio{port};
    ASSERT_TRUE(v2::Lovyan_Hal.Gpio.addGPIO(&gpio, kSlot).has_value());

    v2::spi::Bus_software bus;
    v2::spi::BusConfig cfg;
    cfg.pin_clk      = v2::types::makeGpioNumber(kSlot, kPinClk);
    cfg.pin_mosi     = v2::types::makeGpioNumber(kSlot, kPinMosi);
    cfg.pin_miso     = v2::types::makeGpioNumber(kSlot, kPinMiso);
    cfg.pin_dc       = v2::types::makeGpioNumber(kSlot, kPinDc);
    auto initialized = bus.init(cfg);
    ASSERT_TRUE(initialized.has_value()) << "err=" << v2::error::toString(initialized.error());

    v2::spi::MasterAccessConfig mcfg{};
    mcfg.pin_cs  = v2::types::makeGpioNumber(kSlot, kPinCs);
    mcfg.freq    = 1000000;
    mcfg.dc_mode = v2::spi::DcMode::Pin;
    v2::spi::MasterAccessor dev{bus, mcfg};

    v2::spi::TransferDesc desc;
    desc.command          = 0x2A;
    desc.command_bytes    = 1;
    desc.command_dc_level = 0;
    desc.data_dc_level    = -1;
    desc.dc_level_valid   = true;
    desc.dc_level         = false;  // Legacy value must not override a phase-specific directive.

    const uint8_t tx = 0xA5;
    log.clear();
    auto begun = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());
    auto result = dev.transfer(desc, v2::data::ConstDataSpan{&tx, 1}, v2::data::DataSpan{});
    ASSERT_TRUE(result.has_value()) << "err=" << v2::error::toString(result.error());
    auto ended = dev.endAccess();
    ASSERT_TRUE(ended.has_value()) << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));

    std::vector<bool> dc_levels;
    for (const auto& event : log) {
        if (event.pin == kPinDc) {
            dc_levels.push_back(event.level);
        }
    }
    ASSERT_GE(dc_levels.size(), 2u) << "recorded D/C writes=" << dc_levels.size();
    EXPECT_FALSE(dc_levels.front());  // command phase (idle High was already cached by init)
    EXPECT_TRUE(dc_levels.back());    // unspecified data phase falls back to High

    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    auto removed = v2::Lovyan_Hal.Gpio.removeGPIO(kSlot);
    ASSERT_TRUE(removed.has_value()) << "err=" << v2::error::toString(removed.error());
}

TEST(SoftwareSpiWireOrder, DcLevelStateIsPerBusWithoutCapacityLimit)
{
    std::vector<PinEvent> log;
    RecordingPort port{log};
    RecordingGPIO gpio{port};
    auto added = v2::Lovyan_Hal.Gpio.addGPIO(&gpio, kSlot);
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());

    v2::spi::BusConfig cfg;
    cfg.pin_clk  = v2::types::makeGpioNumber(kSlot, kPinClk);
    cfg.pin_mosi = v2::types::makeGpioNumber(kSlot, kPinMosi);
    cfg.pin_miso = v2::types::makeGpioNumber(kSlot, kPinMiso);
    cfg.pin_dc   = v2::types::makeGpioNumber(kSlot, kPinDc);
    std::array<v2::spi::Bus_software, 10> buses;
    for (auto& bus : buses) {
        auto initialized = bus.init(cfg);
        ASSERT_TRUE(initialized.has_value()) << "err=" << v2::error::toString(initialized.error());
    }

    v2::spi::MasterAccessConfig mcfg{};
    mcfg.pin_cs  = v2::types::makeGpioNumber(kSlot, kPinCs);
    mcfg.freq    = 1000000;
    mcfg.dc_mode = v2::spi::DcMode::Pin;
    for (auto& bus : buses) {
        v2::spi::MasterAccessor accessor{bus, mcfg};
        log.clear();
        auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());
        auto ended = accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));
        EXPECT_EQ(dcWriteCount(log), 0u) << "init already established D/C High for every bus instance";
    }

    v2::spi::MasterAccessor first{buses[0], mcfg};
    v2::spi::TransferDesc low;
    low.dc_level_valid = true;
    low.dc_level       = false;
    const uint8_t tx   = 0x5A;
    auto first_opened  = first.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(first_opened.has_value()) << "err=" << v2::error::toString(first_opened.error());
    auto sent = first.transfer(low, v2::data::ConstDataSpan{&tx, 1}, v2::data::DataSpan{});
    ASSERT_TRUE(sent.has_value()) << "err=" << v2::error::toString(sent.error());
    auto first_closed = first.endAccess();
    ASSERT_TRUE(first_closed.has_value())
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(first_closed));

    log.clear();
    v2::spi::MasterAccessor second{buses[1], mcfg};
    auto second_begun = second.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(second_begun.has_value()) << "err=" << v2::error::toString(second_begun.error());
    EXPECT_EQ(dcWriteCount(log), 0u) << "one bus's Low state must not change another bus's High state";
    auto second_ended = second.endAccess();
    ASSERT_TRUE(second_ended.has_value())
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(second_ended));

    log.clear();
    auto first_begun = first.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(first_begun.has_value()) << "err=" << v2::error::toString(first_begun.error());
    EXPECT_EQ(dcWriteCount(log), 1u) << "the bus that ended Low must restore D/C High";
    auto first_ended = first.endAccess();
    ASSERT_TRUE(first_ended.has_value()) << "err="
                                         << v2::error::toString(lhal_test_support::resultOperation(first_ended));

    for (auto& bus : buses) {
        auto closed = bus.close();
        ASSERT_TRUE(closed.has_value()) << "err=" << v2::error::toString(closed.error());
    }
    auto reinitialized = buses[0].init(cfg);
    ASSERT_TRUE(reinitialized.has_value()) << "err=" << v2::error::toString(reinitialized.error());
    log.clear();
    v2::spi::MasterAccessor reinit_accessor{buses[0], mcfg};
    auto reinit_begun = reinit_accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(reinit_begun.has_value()) << "err=" << v2::error::toString(reinit_begun.error());
    EXPECT_EQ(dcWriteCount(log), 0u) << "reinit must establish a fresh D/C High state";
    auto reinit_ended = reinit_accessor.endAccess();
    ASSERT_TRUE(reinit_ended.has_value())
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(reinit_ended));
    auto reclosed = buses[0].close();
    ASSERT_TRUE(reclosed.has_value()) << "err=" << v2::error::toString(reclosed.error());

    auto removed = v2::Lovyan_Hal.Gpio.removeGPIO(kSlot);
    ASSERT_TRUE(removed.has_value()) << "err=" << v2::error::toString(removed.error());
}

TEST(SoftwareSpiWireOrder, ReusedBusAddressStartsWithFreshDcState)
{
    std::vector<PinEvent> log;
    RecordingPort port{log};
    RecordingGPIO gpio{port};
    auto added = v2::Lovyan_Hal.Gpio.addGPIO(&gpio, kSlot);
    ASSERT_TRUE(added.has_value()) << "err=" << v2::error::toString(added.error());

    v2::spi::BusConfig cfg;
    cfg.pin_clk = v2::types::makeGpioNumber(kSlot, kPinClk);
    cfg.pin_dc  = v2::types::makeGpioNumber(kSlot, kPinDc);
    v2::spi::MasterAccessConfig mcfg{};
    mcfg.pin_cs  = v2::types::makeGpioNumber(kSlot, kPinCs);
    mcfg.freq    = 1000000;
    mcfg.dc_mode = v2::spi::DcMode::Pin;

    using SoftwareBus = v2::spi::Bus_software;
    alignas(SoftwareBus) unsigned char storage[sizeof(SoftwareBus)];
    auto* first      = new (storage) SoftwareBus();
    auto initialized = first->init(cfg);
    ASSERT_TRUE(initialized.has_value()) << "err=" << v2::error::toString(initialized.error());
    v2::spi::TransferDesc low;
    low.dc_level_valid = true;
    low.dc_level       = false;
    v2::spi::MasterAccessor first_device{*first, mcfg};
    auto first_opened = first_device.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(first_opened.has_value()) << "err=" << v2::error::toString(first_opened.error());
    auto lowered = first_device.transfer(low, v2::data::ConstDataSpan{}, v2::data::DataSpan{});
    ASSERT_TRUE(lowered.has_value()) << "err=" << v2::error::toString(lowered.error());
    auto first_closed = first_device.endAccess();
    ASSERT_TRUE(first_closed.has_value())
        << "err=" << v2::error::toString(lhal_test_support::resultOperation(first_closed));
    first->~SoftwareBus();

    auto* second = new (storage) SoftwareBus();
    initialized  = second->init(cfg);
    ASSERT_TRUE(initialized.has_value()) << "err=" << v2::error::toString(initialized.error());
    log.clear();
    v2::spi::MasterAccessor second_device{*second, mcfg};
    auto begun = second_device.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << v2::error::toString(begun.error());
    EXPECT_EQ(dcWriteCount(log), 0u) << "new instance must use its initialized High state, not address history";
    auto ended = second_device.endAccess();
    ASSERT_TRUE(ended.has_value()) << "err=" << v2::error::toString(lhal_test_support::resultOperation(ended));
    second->~SoftwareBus();

    auto removed = v2::Lovyan_Hal.Gpio.removeGPIO(kSlot);
    ASSERT_TRUE(removed.has_value()) << "err=" << v2::error::toString(removed.error());
}

// ---- Dummy cycles and the end of a transfer ------------------------------------

// What a device sees on the wire while CS is low. Levels come from the log
// itself, including what was written before CS fell.
struct CsWindow {
    bool clk_at_fall   = false;
    bool clk_at_rise   = false;
    bool complete      = false;
    size_t transitions = 0;
    std::vector<bool> sampled;  // MOSI at each sample edge
    std::chrono::steady_clock::time_point last_transition{};
    std::chrono::steady_clock::time_point last_sample{};
    std::chrono::steady_clock::time_point rise{};
};

bool sampleLevel(uint8_t mode)
{
    return mode == 0 || mode == 3;  // rising edge for CPOL == CPHA
}

bool idleLevel(uint8_t mode)
{
    return (mode & 0x02) != 0;
}

CsWindow firstCsWindow(const std::vector<PinEvent>& log, uint8_t mode)
{
    CsWindow window;
    bool clk  = false;
    bool mosi = false;
    bool cs   = true;
    for (const auto& event : log) {
        if (event.pin == kPinMosi) {
            mosi = event.level;
        } else if (event.pin == kPinCs && event.level != cs) {
            cs = event.level;
            if (cs) {
                window.clk_at_rise = clk;
                window.rise        = event.at;
                window.complete    = true;
                break;
            }
            window.clk_at_fall = clk;
        } else if (event.pin == kPinClk && event.level != clk) {
            clk = event.level;
            if (cs) continue;
            ++window.transitions;
            window.last_transition = event.at;
            if (clk == sampleLevel(mode)) {
                window.sampled.push_back(mosi);
                window.last_sample = event.at;
            }
        }
    }
    return window;
}

// A device on MISO: presents bit k of `answer` to the read that follows
// sample edge `skip + k`, and Low before that.
class AnsweringPort : public RecordingPort {
public:
    explicit AnsweringPort(std::vector<PinEvent>& log) : RecordingPort(log), _events(log)
    {
    }
    void answerAfter(uint8_t mode, size_t skip, std::vector<uint8_t> answer)
    {
        _mode   = mode;
        _skip   = skip;
        _answer = std::move(answer);
    }

protected:
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        if (encoded_num != kPinMiso) return RecordingPort::_readPinEncoded(encoded_num);
        const size_t edges = firstCsWindow(_events, _mode).sampled.size();
        if (edges <= _skip || edges > _skip + _answer.size() * 8) return false;
        return bitAt(_answer.data(), edges - 1 - _skip);
    }

private:
    std::vector<PinEvent>& _events;
    std::vector<uint8_t> _answer;
    size_t _skip  = 0;
    uint8_t _mode = 0;
};

class SoftwareSpiClock : public ::testing::TestWithParam<uint8_t> {
protected:
    std::vector<PinEvent> log;
    AnsweringPort port{log};
    RecordingGPIO gpio{port};
    v2::spi::Bus_software bus;
    v2::spi::MasterAccessConfig access;

    void SetUp() override
    {
        ASSERT_TRUE(v2::Lovyan_Hal.Gpio.addGPIO(&gpio, kSlot).has_value());
        v2::spi::BusConfig cfg;
        cfg.pin_clk      = v2::types::makeGpioNumber(kSlot, kPinClk);
        cfg.pin_mosi     = v2::types::makeGpioNumber(kSlot, kPinMosi);
        cfg.pin_miso     = v2::types::makeGpioNumber(kSlot, kPinMiso);
        auto initialized = bus.init(cfg);
        ASSERT_TRUE(initialized.has_value()) << v2::error::toString(initialized.error());
        access.pin_cs   = v2::types::makeGpioNumber(kSlot, kPinCs);
        access.freq     = 1000000;
        access.spi_mode = static_cast<v2::spi::Mode>(GetParam());
        log.clear();
    }
    void TearDown() override
    {
        EXPECT_TRUE(bus.close().has_value());
        EXPECT_TRUE(v2::Lovyan_Hal.Gpio.removeGPIO(kSlot).has_value());
    }

    // Exactly `cycles` clocks, starting and ending at the idle level.
    CsWindow expectClocks(size_t cycles)
    {
        const auto window = firstCsWindow(log, GetParam());
        EXPECT_TRUE(window.complete);
        EXPECT_EQ(window.clk_at_fall, idleLevel(GetParam()));
        EXPECT_EQ(window.clk_at_rise, idleLevel(GetParam()));
        EXPECT_EQ(window.sampled.size(), cycles);
        EXPECT_EQ(window.transitions, cycles * 2);
        return window;
    }
    static std::vector<bool> bitsOf(uint8_t byte)
    {
        std::vector<bool> bits;
        for (size_t i = 0; i < 8; ++i) bits.push_back(bitAt(&byte, i));
        return bits;
    }
};

TEST_P(SoftwareSpiClock, EachDummyCycleIsOneSampleEdgeBetweenCommandAndData)
{
    for (const uint8_t dummies : {uint8_t{0}, uint8_t{1}, uint8_t{3}, uint8_t{8}, uint8_t{13}}) {
        SCOPED_TRACE(unsigned(dummies));
        log.clear();
        v2::spi::TransferDesc desc;
        desc.command       = 0x9A;
        desc.command_bytes = 1;
        desc.dummy_cycles  = dummies;
        const uint8_t tx   = 0x65;
        {
            v2::spi::MasterAccessor dev{bus, access};
            ASSERT_TRUE(dev.beginAccess().has_value());
            ASSERT_TRUE(dev.transfer(desc, v2::data::ConstDataSpan{&tx, 1}, v2::data::DataSpan{}).has_value());
            ASSERT_TRUE(dev.endAccess().has_value());
        }
        const auto window = expectClocks(8u + dummies + 8u);
        ASSERT_GE(window.sampled.size(), 16u);
        EXPECT_EQ(std::vector<bool>(window.sampled.begin(), window.sampled.begin() + 8), bitsOf(0x9A));
        EXPECT_EQ(std::vector<bool>(window.sampled.end() - 8, window.sampled.end()), bitsOf(tx));
    }
}

TEST_P(SoftwareSpiClock, DummyOnlyTransferHasExactlyTheRequestedClocks)
{
    for (const size_t dummies : {size_t{0}, size_t{1}, size_t{7}, size_t{255}}) {
        SCOPED_TRACE(dummies);
        log.clear();
        {
            v2::spi::MasterAccessor dev{bus, access};
            auto sent = dev.sendDummyClock(dummies);
            ASSERT_TRUE(sent.has_value()) << v2::error::toString(sent.error());
        }
        expectClocks(dummies);
    }
}

TEST_P(SoftwareSpiClock, ReadAfterDummyCyclesStaysBitAligned)
{
    access.command_bits      = 8;
    access.read_dummy_cycles = 5;
    port.answerAfter(GetParam(), 8 + 5, {0xC5, 0x3A});
    uint8_t rx[2] = {};
    {
        v2::spi::MasterAccessor dev{bus, access};
        auto read = dev.readCommandData(uint32_t{0x0B}, v2::data::DataSpan{rx, sizeof(rx)});
        ASSERT_TRUE(read.has_value()) << v2::error::toString(read.error());
    }
    EXPECT_EQ(rx[0], 0xC5);
    EXPECT_EQ(rx[1], 0x3A);
    expectClocks(8 + 5 + 16);
}

// Between two transfers of one Access the clock returns to idle without
// adding or losing a clock.
TEST_P(SoftwareSpiClock, ConsecutiveTransfersInOneAccessAddNoClock)
{
    const uint8_t tx[2] = {0x81, 0x7E};
    v2::spi::TransferDesc with_dummy;
    with_dummy.dummy_cycles = 3;
    {
        v2::spi::MasterAccessor dev{bus, access};
        ASSERT_TRUE(dev.beginAccess().has_value());
        for (const auto& desc : {v2::spi::TransferDesc{}, with_dummy}) {
            ASSERT_TRUE(dev.transfer(desc, v2::data::ConstDataSpan{tx, 2}, v2::data::DataSpan{}).has_value());
        }
        ASSERT_TRUE(dev.endAccess().has_value());
    }
    expectClocks(16 + 3 + 16);
}

// The final sample level keeps its half period, the clock then rests at idle
// for another one, and only then CS rises. A preempted host thread can
// distort single runs in either direction, so the median is checked.
TEST_P(SoftwareSpiClock, IdleClockSettlesForHalfAPeriodBeforeCsRises)
{
    using std::chrono::microseconds;
    access.freq = 10000;  // half period = 50 us
    std::vector<microseconds> settle, tail;
    for (int i = 0; i < 9; ++i) {
        log.clear();
        {
            v2::spi::MasterAccessor dev{bus, access};
            const uint8_t tx = 0xA5;
            ASSERT_TRUE(dev.write(v2::data::ConstDataSpan{&tx, 1}).has_value());
        }
        const auto window = expectClocks(8);
        settle.push_back(std::chrono::duration_cast<microseconds>(window.rise - window.last_transition));
        tail.push_back(std::chrono::duration_cast<microseconds>(window.rise - window.last_sample));
    }
    std::sort(settle.begin(), settle.end());
    std::sort(tail.begin(), tail.end());
    EXPECT_GE(settle[4].count(), 45);
    EXPECT_GE(tail[4].count(), 90);
}

INSTANTIATE_TEST_SUITE_P(AllModes, SoftwareSpiClock, ::testing::Values(uint8_t{0}, uint8_t{1}, uint8_t{2}, uint8_t{3}));

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
