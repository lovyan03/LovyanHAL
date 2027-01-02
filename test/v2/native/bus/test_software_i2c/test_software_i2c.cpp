// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Scaffolding for the software (bit-bang) I2C bus native gtest.
// `RecordingPort` (a minimal `gpio::IPort` that records caller events
// in order) plus tests that confirm `software::Bus::init` and the
// Source / Sink based transfer path. Protocol-level checks live in
// the latter half of this file and run `SlaveBus_software` over a
// virtual open-drain bus.
//
// Observation hooks live at the `IPort` layer, not at the `Pin`
// layer, because `Pin` is a POD-ish value type that cannot be
// subclassed.

#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include <lhal/v2/hal/data/ring.hpp>

#include "i2c_virtual_bus.hpp"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <vector>

// tsan's instrumentation slowdown (plus a fully loaded host during a parallel
// full-CI run) can push a long virtual-wire transfer past a 100 ms wire
// timeout even though nothing is wedged (observed on the 200-byte
// continuation read). Give the success-path wire timeout the same kind of
// tsan headroom the per-test watchdog takes (gtest_watchdog.hpp, 30 s ->
// 120 s). Timeout-EXPECTING tests scale with it harmlessly: the timeout
// still fires, just later, and nothing asserts on the elapsed time.
#if defined(__SANITIZE_THREAD__)
#define LHAL_TEST_WIRE_TIMEOUT_MS 1000
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define LHAL_TEST_WIRE_TIMEOUT_MS 1000
#else
#define LHAL_TEST_WIRE_TIMEOUT_MS 100
#endif
#else
#define LHAL_TEST_WIRE_TIMEOUT_MS 100
#endif

namespace {

#define ASSERT_SERVICE_OK(expression)                                                        \
    do {                                                                                     \
        const auto result_ = (expression);                                                   \
        ASSERT_TRUE(lhal_test_support::resultCompleted(result_))                             \
            << "err=" << lhal::v2::error::toString(lhal_test_support::resultError(result_)); \
    } while (false)

#define EXPECT_SERVICE_OK(expression)                                                        \
    do {                                                                                     \
        const auto result_ = (expression);                                                   \
        EXPECT_TRUE(lhal_test_support::resultCompleted(result_))                             \
            << "err=" << lhal::v2::error::toString(lhal_test_support::resultError(result_)); \
    } while (false)

#define EXPECT_SERVICE_RUN(expression, expected_progress)                                         \
    do {                                                                                          \
        const auto result_ = (expression);                                                        \
        ASSERT_TRUE(result_.has_value()) << "err=" << lhal::v2::error::toString(result_.error()); \
        EXPECT_EQ(result_.value(), (expected_progress));                                          \
    } while (false)

// Field-assignment helper: the positional pin ctor is gone (SCL/SDA
// share one integer type, so swapped arguments would compile).
lhal::v2::i2c::BusConfig makeSoftwareBusConfig(lhal::v2::types::gpio_number_t scl, lhal::v2::types::gpio_number_t sda)
{
    lhal::v2::i2c::BusConfig cfg;
    cfg.pin_scl = scl;
    cfg.pin_sda = sda;
    return cfg;
}

lhal::v2::result_t<lhal::v2::bus::TransferTotals> transferThroughAccessor(
    lhal::v2::i2c::IBus& bus, const lhal::v2::i2c::MasterAccessConfig& config, const lhal::v2::i2c::TransferDesc& desc,
    lhal::v2::data::Source* src, size_t tx_len, lhal::v2::data::Sink* dst, size_t rx_len)
{
    lhal::v2::i2c::MasterAccessor accessor{bus, config};
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        return lhal::v2::make_unexpected(begun.error());
    }
    auto transferred = accessor.transfer(desc, src, tx_len, dst, rx_len);
    (void)accessor.endAccess();
    return transferred;
}

class ScopedServiceRunnerClear {
public:
    ScopedServiceRunnerClear()
    {
        (void)lhal::v2::Lovyan_Hal.Services.clear();
    }
    ~ScopedServiceRunnerClear()
    {
        (void)lhal::v2::Lovyan_Hal.Services.clear();
    }
};

class IdleService : public lhal::v2::service::IService {
public:
    lhal::v2::service::ServicePoll serviceImpl(const lhal::v2::service::ServiceContext&) override
    {
        return lhal::v2::service::ServiceResult::Idle;
    }
};

std::vector<std::unique_ptr<IdleService>> fillGlobalServiceRunner()
{
    std::vector<std::unique_ptr<IdleService>> services;
    services.reserve(lhal::v2::service::ServiceRunner::kMaxServices);
    for (size_t i = 0; i < lhal::v2::service::ServiceRunner::kMaxServices; ++i) {
        services.emplace_back(new IdleService());
        const auto added = lhal::v2::Lovyan_Hal.Services.add(*services.back());
        EXPECT_TRUE(added.has_value()) << "index=" << i << " err=" << lhal::v2::error::toString(added.error());
    }
    return services;
}

class RecordingPort : public lhal::v2::gpio::IPort {
public:
    enum class EventKind : uint8_t { Write, Read, SetMode };
    struct Event {
        lhal::v2::types::gpio_number_t gpio_num;
        EventKind kind;
        bool value;                         // Carried by Write / Read events.
        lhal::v2::types::gpio_mode_t mode;  // Carried by SetMode events.
    };

    void setReadValue(bool value)
    {
        _read_value = value;
    }
    const std::vector<Event>& events(void) const
    {
        return _events;
    }

protected:
    void _writePinEncoded(uint32_t encoded_num, bool v) override
    {
        _events.push_back({static_cast<lhal::v2::types::gpio_number_t>(encoded_num), EventKind::Write, v,
                           lhal::v2::types::gpio_mode_t::Input});
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        _events.push_back({static_cast<lhal::v2::types::gpio_number_t>(encoded_num), EventKind::Read, _read_value,
                           lhal::v2::types::gpio_mode_t::Input});
        return _read_value;
    }
    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t encoded_num, lhal::v2::types::gpio_mode_t mode) override
    {
        _events.push_back({static_cast<lhal::v2::types::gpio_number_t>(encoded_num), EventKind::SetMode, false, mode});
        return {};
    }
    lhal::v2::types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<lhal::v2::types::gpio_local_pin_t>(encoded_num);
    }
    uint32_t _fromLocalPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
    {
        return static_cast<uint32_t>(pin_index);
    }

private:
    // I2C idle is SDA/SCL high (open-drain pulled up). Default to true so
    // the bit-bang state machine sees a quiet bus rather than a hung slave.
    bool _read_value = true;
    std::vector<Event> _events;
};

// Helper IGPIO that bundles two RecordingPorts (SCL, SDA). When
// registered to `GPIOGroup` at a chosen slot, this restores the
// "observe the bit-bang activity through RecordingPort" path even
// after `BusConfig` collapsed to the single `gpio_number_t` entry
// (Pin value-type direct assignment is no longer supported); it is
// the escape hatch tests use for that observation.
class RecordingGPIO : public lhal::v2::gpio::IGPIO {
public:
    RecordingGPIO(RecordingPort& scl, RecordingPort& sda) : _scl(scl), _sda(sda)
    {
    }

    lhal::v2::gpio::IPort* portForPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
    {
        return (pin_index == 0) ? &_scl : &_sda;
    }
    lhal::v2::gpio::IPort* getPort(uint8_t port_index) const override
    {
        return (port_index == 0) ? &_scl : &_sda;
    }
    uint16_t getPinCount() const override
    {
        return 2;
    }
    uint8_t getPortCount() const override
    {
        return 2;
    }

private:
    RecordingPort& _scl;
    RecordingPort& _sda;
};

// RAII helper that registers / unregisters a `RecordingGPIO` at
// slot 1 of `Lovyan_Hal.Gpio` (the singleton `GPIOGroup`). Slot 0 is
// reserved for the MCU GPIO, so the test-side expander analogue
// pins itself to slot 1. `scl()` / `sda()` build the global
// `gpio_number_t` for local pin 0 / 1 inside slot 1 via
// `makeGpioNumber`.
//
// The singleton ownership raises the cost of a missed fixture
// teardown, so this wrapper asserts `r.has_value()` on every
// add / remove for fail-fast diagnostics — the older
// `(void)r` style is intentionally avoided.
struct ScopedRecordingGPIO {
    static constexpr lhal::v2::types::gpio_slot_t kSlot = 1;

    ScopedRecordingGPIO(RecordingPort& scl, RecordingPort& sda) : _gpio(scl, sda)
    {
        auto r = lhal::v2::Lovyan_Hal.Gpio.addGPIO(&_gpio, kSlot);
        assert(r.has_value() && "ScopedRecordingGPIO: slot 1 add failed (singleton slot pollution?)");
        (void)r;  // Silences the [[nodiscard]] warning when asserts are disabled in release.
    }
    ~ScopedRecordingGPIO()
    {
        auto r = lhal::v2::Lovyan_Hal.Gpio.removeGPIO(kSlot);
        assert(r.has_value() && "ScopedRecordingGPIO: slot 1 remove failed (fixture teardown drift)");
        (void)r;
    }

    lhal::v2::types::gpio_number_t scl() const
    {
        return lhal::v2::types::makeGpioNumber(kSlot, 0);
    }
    lhal::v2::types::gpio_number_t sda() const
    {
        return lhal::v2::types::makeGpioNumber(kSlot, 1);
    }

private:
    RecordingGPIO _gpio;
};

class FakeMasterLineDriver : public lhal::v2::variants::frameworks::software::hal::i2c::detail::MasterLineDriver {
public:
    enum class EventKind : uint8_t { SCL, SDA };
    struct Event {
        EventKind kind;
        bool high;
    };

    void writeSclHigh() override
    {
        scl_high = true;
        events.push_back({EventKind::SCL, true});
    }
    void writeSclLow() override
    {
        scl_high = false;
        events.push_back({EventKind::SCL, false});
    }
    void writeSda(bool high) override
    {
        sda_high = high;
        events.push_back({EventKind::SDA, high});
    }
    bool readScl() const override
    {
        return scl_read_high;
    }
    bool readSda() const override
    {
        return sda_read_high;
    }

    bool scl_high      = true;
    bool sda_high      = true;
    bool scl_read_high = true;
    bool sda_read_high = true;
    std::vector<Event> events;
};

TEST(SoftwareI2CMasterTiming, ConvertsFreqToNsecHalfPeriod)
{
    using lhal::v2::variants::frameworks::software::hal::i2c::detail::MasterTiming;

    lhal::v2::i2c::MasterAccessConfig cfg{};

    cfg.freq      = 100000;
    auto standard = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(standard.has_value());
    EXPECT_EQ(standard->half_period, 5000u);

    cfg.freq  = 400000;
    auto fast = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(fast.has_value());
    EXPECT_EQ(fast->half_period, 1250u);

    cfg.freq       = 1000000;
    auto fast_plus = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(fast_plus.has_value());
    EXPECT_EQ(fast_plus->half_period, 500u);
}

TEST(SoftwareI2CMasterTiming, RejectsInvalidFreqAndStoresTimeoutUsec)
{
    using lhal::v2::variants::frameworks::software::hal::i2c::detail::MasterTiming;

    lhal::v2::i2c::MasterAccessConfig cfg{};

    cfg.freq          = 0;
    auto invalid_freq = MasterTiming::fromConfig(cfg);
    ASSERT_FALSE(invalid_freq.has_value());
    EXPECT_EQ(invalid_freq.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);

    cfg.freq          = 100000;
    cfg.stall_limit   = ::lhal::v2::bus::WaitFor::ms(5000);
    auto long_timeout = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(long_timeout.has_value());
    EXPECT_EQ(long_timeout->timeout, 5000000u);

    cfg.stall_limit  = ::lhal::v2::bus::WaitFor::ms(0xFFFFFFFFu);
    auto max_timeout = MasterTiming::fromConfig(cfg);
    ASSERT_FALSE(max_timeout.has_value());
    EXPECT_EQ(max_timeout.error(), lhal::v2::error::error_t::UNSUPPORTED);
}

TEST(SoftwareI2CMasterTiming, StallLimitIsIndependentAndOmissionDefaultsToThirtyFiveMilliseconds)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;
    namespace bus = lhal::v2::bus;
    lhal::v2::i2c::Bus_software backend;
    auto maximum = backend.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << lhal::v2::error::toString(maximum.error());
    lhal::v2::i2c::MasterAccessConfig cfg{};
    cfg.stall_limit = *maximum;
    auto equal      = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(equal.has_value()) << lhal::v2::error::toString(equal.error());
    EXPECT_EQ(equal->timeout, maximum->microseconds());
    cfg.stall_limit = bus::WaitFor::us(maximum->microseconds() + 1);
    auto above      = MasterTiming::fromConfig(cfg);
    ASSERT_FALSE(above.has_value());
    EXPECT_EQ(above.error(), lhal::v2::error::error_t::UNSUPPORTED);
    cfg.stall_limit.reset();
    auto omitted = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(omitted.has_value()) << lhal::v2::error::toString(omitted.error());
    // Omitted stall_limit follows the SMBus tTIMEOUT upper bound (35 ms).
    constexpr uint32_t kDefaultUs = LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US;
    static_assert(kDefaultUs == 35000u, "native tests build with the shipped default");
    EXPECT_EQ(omitted->timeout, kDefaultUs);
    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterServiceTiming clock;
    clock.reset(0);
    EXPECT_EQ(clock.waitClockHigh(lines, *omitted, kDefaultUs - 1), MasterServiceTiming::ClockWaitResult::Waiting);
    EXPECT_EQ(clock.waitClockHigh(lines, *omitted, kDefaultUs), MasterServiceTiming::ClockWaitResult::Timeout);
    cfg.stall_limit = bus::WaitFor::us(0);
    auto immediate  = MasterTiming::fromConfig(cfg);
    ASSERT_TRUE(immediate.has_value()) << lhal::v2::error::toString(immediate.error());
    EXPECT_EQ(clock.waitClockHigh(lines, *immediate, 0), MasterServiceTiming::ClockWaitResult::Timeout);
}

TEST(SoftwareI2CMasterStartCondition, AdvancesByNsecTicks)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 100;

    StartConditionService start;
    start.begin(lines, timing, 1000);

    EXPECT_EQ(start.service(1000), lhal::v2::service::ServiceResult::Progress);
    ASSERT_EQ(lines.events.size(), size_t{1});
    EXPECT_EQ(lines.events[0].kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_TRUE(lines.events[0].high);
    EXPECT_EQ(start.dueTick(), 1100u);

    EXPECT_EQ(start.service(1099), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(lines.events.size(), size_t{1});

    EXPECT_EQ(start.service(1100), lhal::v2::service::ServiceResult::Progress);
    ASSERT_EQ(lines.events.size(), size_t{2});
    EXPECT_EQ(lines.events[1].kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_FALSE(lines.events[1].high);
    EXPECT_EQ(start.dueTick(), 1200u);

    EXPECT_EQ(start.service(1200), lhal::v2::service::ServiceResult::Done);
    ASSERT_EQ(lines.events.size(), size_t{3});
    EXPECT_EQ(lines.events[2].kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_FALSE(lines.events[2].high);
    EXPECT_TRUE(start.done());
}

TEST(SoftwareI2CMasterStartCondition, WaitsForClockStretchRelease)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterTiming timing;
    timing.half_period = 100;
    timing.timeout     = 1000;

    StartConditionService start;
    start.begin(lines, timing, 2000);

    EXPECT_EQ(start.service(2000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(start.state(), StartConditionService::State::WaitClockHigh);
    ASSERT_EQ(lines.events.size(), size_t{1});
    EXPECT_EQ(lines.events.back().kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_TRUE(lines.events.back().high);

    EXPECT_EQ(start.service(2500), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(lines.events.size(), size_t{1});

    lines.scl_read_high = true;
    EXPECT_EQ(start.service(2600), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(start.state(), StartConditionService::State::PullSdaLow);
    EXPECT_EQ(start.dueTick(), 2700u);
}

TEST(SoftwareI2CMasterStartCondition, ReportsTimeoutWhenSclStaysLow)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;
    timing.timeout     = 30;

    StartConditionService start;
    start.begin(lines, timing, 3000);

    EXPECT_EQ(start.service(3000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(start.state(), StartConditionService::State::WaitClockHigh);

    EXPECT_EQ(start.service(3029), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(start.service(3030), lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(start.state(), StartConditionService::State::Timeout);
    EXPECT_EQ(start.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(start.done());
}

TEST(SoftwareI2CMasterWriteByte, SendsBitsMsbFirstAndSamplesAck)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = false;  // slave ACK
    MasterTiming timing;
    timing.half_period = 10;

    WriteByteService writer;
    writer.begin(lines, timing, 0xA5, 1000);

    EXPECT_EQ(writer.service(999), lhal::v2::service::ServiceResult::Idle);
    ASSERT_EQ(lines.events.size(), size_t{1});
    EXPECT_EQ(lines.events[0].kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_TRUE(lines.events[0].high);

    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    for (size_t i = 0; i < 32 && result != lhal::v2::service::ServiceResult::Done; ++i) {
        result = writer.service(writer.dueTick());
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Done);
    EXPECT_TRUE(writer.done());
    EXPECT_TRUE(writer.acked());
    EXPECT_EQ(writer.bitIndex(), 7u);

    std::vector<bool> sda_bits;
    size_t scl_rise_count = 0;
    size_t scl_fall_count = 0;
    for (const auto& event : lines.events) {
        if (event.kind == FakeMasterLineDriver::EventKind::SDA && sda_bits.size() < 8) {
            sda_bits.push_back(event.high);
        }
        if (event.kind == FakeMasterLineDriver::EventKind::SCL) {
            if (event.high) {
                ++scl_rise_count;
            } else {
                ++scl_fall_count;
            }
        }
    }

    const std::vector<bool> expected_bits{true, false, true, false, false, true, false, true};
    EXPECT_EQ(sda_bits, expected_bits);
    EXPECT_EQ(scl_rise_count, size_t{9});
    EXPECT_EQ(scl_fall_count, size_t{9});
    ASSERT_FALSE(lines.events.empty());
    auto last_sda = lines.events.end();
    do {
        --last_sda;
    } while (last_sda != lines.events.begin() && last_sda->kind != FakeMasterLineDriver::EventKind::SDA);
    ASSERT_EQ(last_sda->kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_TRUE(last_sda->high);
    EXPECT_EQ(lines.events.back().kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_FALSE(lines.events.back().high);
}

TEST(SoftwareI2CMasterWriteByte, KeepsClockPhaseWhenServiceRunsLate)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 10;

    WriteByteService writer;
    writer.begin(lines, timing, 0x80, 1000);

    EXPECT_EQ(writer.dueTick(), 1010u);
    EXPECT_EQ(writer.service(1013), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::LowerClock);
    EXPECT_EQ(writer.dueTick(), 1020u);

    EXPECT_EQ(writer.service(1024), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::RaiseClock);
    EXPECT_EQ(writer.dueTick(), 1030u);
}

TEST(SoftwareI2CMasterWriteByte, ResyncsClockPhaseWhenServiceRunsTooLate)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 10;

    WriteByteService writer;
    writer.begin(lines, timing, 0x80, 1000);

    EXPECT_EQ(writer.service(1055), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::LowerClock);
    EXPECT_EQ(writer.dueTick(), 1065u);
}

TEST(SoftwareI2CMasterWriteByte, ReportsNackAfterReturningClockLow)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = true;  // slave NACK
    MasterTiming timing;
    timing.half_period = 10;

    WriteByteService writer;
    writer.begin(lines, timing, 0x00, 2000);

    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    for (size_t i = 0; i < 32 && result != lhal::v2::service::ServiceResult::Error; ++i) {
        result = writer.service(writer.dueTick());
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Error);
    EXPECT_FALSE(writer.done());
    EXPECT_FALSE(writer.acked());
    EXPECT_EQ(writer.state(), WriteByteService::State::Nack);
    EXPECT_EQ(writer.error(), lhal::v2::error::error_t::I2C_NO_ACK);
    ASSERT_FALSE(lines.events.empty());
    EXPECT_EQ(lines.events.back().kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_FALSE(lines.events.back().high);
}

TEST(SoftwareI2CMasterWriteByte, WaitsForClockStretchRelease)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    lines.sda_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;
    timing.timeout     = 100;

    WriteByteService writer;
    writer.begin(lines, timing, 0x80, 1000);

    EXPECT_EQ(writer.service(1000), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(writer.service(1010), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::WaitClockHigh);
    ASSERT_EQ(lines.events.size(), size_t{2});
    EXPECT_EQ(lines.events.back().kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_TRUE(lines.events.back().high);

    EXPECT_EQ(writer.service(1050), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(lines.events.size(), size_t{2});

    lines.scl_read_high = true;
    EXPECT_EQ(writer.service(1060), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::LowerClock);
    EXPECT_EQ(writer.dueTick(), 1070u);
}

TEST(SoftwareI2CMasterWriteByte, ReportsTimeoutWhenClockStretchDoesNotRelease)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;
    timing.timeout     = 30;

    WriteByteService writer;
    writer.begin(lines, timing, 0x80, 2000);

    EXPECT_EQ(writer.service(2000), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(writer.service(2010), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(writer.state(), WriteByteService::State::WaitClockHigh);

    EXPECT_EQ(writer.service(2039), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(writer.service(2040), lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(writer.state(), WriteByteService::State::Timeout);
    EXPECT_EQ(writer.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(writer.done());
}

TEST(SoftwareI2CMasterStopCondition, ReleasesSdaWhileSclHigh)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = true;
    MasterTiming timing;
    timing.half_period = 10;

    StopConditionService stop;
    stop.begin(lines, timing, 1000);

    EXPECT_EQ(stop.service(1000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(stop.service(1010), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(stop.service(1020), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(stop.service(1030), lhal::v2::service::ServiceResult::Done);

    ASSERT_EQ(lines.events.size(), size_t{3});
    EXPECT_EQ(lines.events[0].kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_FALSE(lines.events[0].high);
    EXPECT_EQ(lines.events[1].kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_TRUE(lines.events[1].high);
    EXPECT_EQ(lines.events[2].kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_TRUE(lines.events[2].high);
    EXPECT_TRUE(stop.done());
}

TEST(SoftwareI2CMasterStopCondition, ReportsBusErrorWhenSdaStaysLow)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;

    StopConditionService stop;
    stop.begin(lines, timing, 2000);

    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    for (size_t i = 0; i < 8 && result != lhal::v2::service::ServiceResult::Error; ++i) {
        result = stop.service(stop.dueTick());
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(stop.state(), StopConditionService::State::BusError);
    EXPECT_EQ(stop.error(), lhal::v2::error::error_t::I2C_BUS_ERROR);
}

TEST(SoftwareI2CMasterStopCondition, ReportsTimeoutWhenSclStaysLow)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;
    timing.timeout     = 30;

    StopConditionService stop;
    stop.begin(lines, timing, 3000);

    EXPECT_EQ(stop.service(3000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(stop.service(3010), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(stop.state(), StopConditionService::State::WaitClockHigh);

    EXPECT_EQ(stop.service(3039), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(stop.service(3040), lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(stop.state(), StopConditionService::State::Timeout);
    EXPECT_EQ(stop.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
}

TEST(SoftwareI2CMasterReadByte, SamplesBitsMsbFirstAndSendsAck)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 10;

    ReadByteService reader;
    reader.begin(lines, timing, true, 1000);

    const bool bits[]                       = {true, false, true, false, false, true, false, true};
    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    size_t sampled_bits                     = 0;
    for (size_t i = 0; i < 64 && result != lhal::v2::service::ServiceResult::Done; ++i) {
        if (reader.state() == ReadByteService::State::SampleBit && sampled_bits < sizeof(bits)) {
            lines.sda_read_high = bits[sampled_bits++];
        }
        result = reader.service(reader.dueTick());
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Done);
    EXPECT_TRUE(reader.done());
    EXPECT_EQ(reader.byte(), 0xA5);
    EXPECT_EQ(sampled_bits, size_t{8});
    ASSERT_FALSE(lines.events.empty());
    EXPECT_EQ(lines.events.back().kind, FakeMasterLineDriver::EventKind::SCL);
    EXPECT_FALSE(lines.events.back().high);

    auto last_sda = lines.events.end();
    do {
        --last_sda;
    } while (last_sda != lines.events.begin() && last_sda->kind != FakeMasterLineDriver::EventKind::SDA);
    ASSERT_EQ(last_sda->kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_FALSE(last_sda->high);
}

TEST(SoftwareI2CMasterReadByte, SendsNackAfterFinalByte)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = true;
    MasterTiming timing;
    timing.half_period = 10;

    ReadByteService reader;
    reader.begin(lines, timing, false, 2000);

    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    for (size_t i = 0; i < 64 && result != lhal::v2::service::ServiceResult::Done; ++i) {
        result = reader.service(reader.dueTick());
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Done);
    EXPECT_EQ(reader.byte(), 0xFF);

    auto last_sda = lines.events.end();
    do {
        --last_sda;
    } while (last_sda != lines.events.begin() && last_sda->kind != FakeMasterLineDriver::EventKind::SDA);
    ASSERT_EQ(last_sda->kind, FakeMasterLineDriver::EventKind::SDA);
    EXPECT_TRUE(last_sda->high);
}

TEST(SoftwareI2CMasterReadByte, KeepsClockPhaseWhenServiceRunsLate)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 10;

    ReadByteService reader;
    reader.begin(lines, timing, true, 1000);

    EXPECT_EQ(reader.dueTick(), 1000u);
    EXPECT_EQ(reader.service(1003), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::RaiseClock);
    EXPECT_EQ(reader.dueTick(), 1013u);

    EXPECT_EQ(reader.service(1016), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::SampleBit);
    EXPECT_EQ(reader.dueTick(), 1023u);

    EXPECT_EQ(reader.service(1028), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::RaiseClock);
    EXPECT_EQ(reader.dueTick(), 1033u);
}

TEST(SoftwareI2CMasterReadByte, ResyncsClockPhaseWhenServiceRunsTooLate)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    MasterTiming timing;
    timing.half_period = 10;

    ReadByteService reader;
    reader.begin(lines, timing, true, 1000);

    EXPECT_EQ(reader.service(1000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::RaiseClock);
    EXPECT_EQ(reader.dueTick(), 1010u);

    EXPECT_EQ(reader.service(1055), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::SampleBit);
    EXPECT_EQ(reader.dueTick(), 1065u);
}

TEST(SoftwareI2CMasterReadByte, ReportsTimeoutWhenClockStretchDoesNotRelease)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.scl_read_high = false;
    MasterTiming timing;
    timing.half_period = 10;
    timing.timeout     = 30;

    ReadByteService reader;
    reader.begin(lines, timing, true, 3000);

    EXPECT_EQ(reader.service(3000), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.service(3010), lhal::v2::service::ServiceResult::Progress);
    EXPECT_EQ(reader.state(), ReadByteService::State::WaitClockHigh);
    EXPECT_EQ(reader.service(3039), lhal::v2::service::ServiceResult::Idle);
    EXPECT_EQ(reader.service(3040), lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(reader.state(), ReadByteService::State::Timeout);
    EXPECT_EQ(reader.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
}

TEST(SoftwareI2CMasterTransaction, PropagatesAddressErrors)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = true;  // NACK for write byte
    MasterTiming timing;
    timing.half_period = 10;

    MasterTransactionService transaction;
    transaction.beginAddress(lines, timing, 0x68 << 1, 1000);

    lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
    for (size_t i = 0; i < 64 && result != lhal::v2::service::ServiceResult::Error; ++i) {
        result = transaction.service(1000 + static_cast<uint32_t>(i * 10));
    }

    EXPECT_EQ(result, lhal::v2::service::ServiceResult::Error);
    EXPECT_EQ(transaction.operation(), MasterTransactionService::Operation::Idle);
    EXPECT_EQ(transaction.error(), lhal::v2::error::error_t::I2C_NO_ACK);
}

TEST(SoftwareI2CMasterTransaction, RunsAddressAndBufferSequences)
{
    using namespace lhal::v2::variants::frameworks::software::hal::i2c::detail;

    FakeMasterLineDriver lines;
    lines.sda_read_high = false;  // ACK for address/data bytes
    MasterTiming timing;
    timing.half_period = 10;

    auto run_until_done = [](MasterTransactionService& transaction, uint32_t now_tick) {
        lhal::v2::service::ServiceResult result = lhal::v2::service::ServiceResult::Idle;
        for (size_t i = 0; i < 128 && result != lhal::v2::service::ServiceResult::Done; ++i) {
            result = transaction.service(now_tick);
            now_tick += 10;
        }
        return result;
    };

    MasterTransactionService transaction;
    transaction.beginAddress(lines, timing, 0x68 << 1, 1000);
    EXPECT_EQ(run_until_done(transaction, 1000), lhal::v2::service::ServiceResult::Done);
    EXPECT_EQ(transaction.operation(), MasterTransactionService::Operation::Idle);
    EXPECT_EQ(transaction.transferred(), size_t{0});

    const uint8_t tx[] = {0x12, 0x34, 0x56};
    transaction.beginWriteBuffer(lines, timing, tx, sizeof(tx), 3000);
    EXPECT_EQ(run_until_done(transaction, 3000), lhal::v2::service::ServiceResult::Done);
    EXPECT_EQ(transaction.transferred(), sizeof(tx));

    uint8_t rx[2]       = {};
    lines.sda_read_high = true;
    transaction.beginReadBuffer(lines, timing, rx, sizeof(rx), true, 6000);
    EXPECT_EQ(run_until_done(transaction, 6000), lhal::v2::service::ServiceResult::Done);
    EXPECT_EQ(transaction.transferred(), sizeof(rx));
    EXPECT_EQ(rx[0], 0xFF);
    EXPECT_EQ(rx[1], 0xFF);
}

TEST(SoftwareIBus, InitClocksTargetOffHeldSda)
{
    struct SharedBusState {
        size_t clocks_needed = 4;
        size_t scl_clocks    = 0;
        bool scl_level       = true;
        std::vector<std::pair<bool, bool>> writes;  // (is_scl, value)
    } state;

    class HeldSdaLinePort : public lhal::v2::gpio::IPort {
    public:
        HeldSdaLinePort(SharedBusState& st, bool is_scl) : _st(st), _is_scl(is_scl)
        {
        }

    protected:
        void _writePinEncoded(uint32_t, bool v) override
        {
            if (_is_scl) {
                if (!_st.scl_level && v) ++_st.scl_clocks;
                _st.scl_level = v;
            }
            _st.writes.emplace_back(_is_scl, v);
        }
        bool _readPinEncoded(uint32_t) override
        {
            if (_is_scl) return _st.scl_level;
            return _st.scl_clocks >= _st.clocks_needed;
        }
        lhal::v2::result_t<void> _setPinModeEncoded(uint32_t, lhal::v2::types::gpio_mode_t) override
        {
            return {};
        }
        lhal::v2::types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
        {
            return static_cast<lhal::v2::types::gpio_local_pin_t>(encoded_num);
        }
        uint32_t _fromLocalPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
        {
            return static_cast<uint32_t>(pin_index);
        }

    private:
        SharedBusState& _st;
        bool _is_scl;
    };

    class HeldSdaGPIO : public lhal::v2::gpio::IGPIO {
    public:
        HeldSdaGPIO(lhal::v2::gpio::IPort& scl, lhal::v2::gpio::IPort& sda) : _scl(scl), _sda(sda)
        {
        }
        lhal::v2::gpio::IPort* portForPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
        {
            return (pin_index == 0) ? &_scl : &_sda;
        }
        lhal::v2::gpio::IPort* getPort(uint8_t port_index) const override
        {
            return (port_index == 0) ? &_scl : &_sda;
        }
        uint16_t getPinCount() const override
        {
            return 2;
        }
        uint8_t getPortCount() const override
        {
            return 2;
        }

    private:
        lhal::v2::gpio::IPort& _scl;
        lhal::v2::gpio::IPort& _sda;
    };

    HeldSdaLinePort scl_port{state, true};
    HeldSdaLinePort sda_port{state, false};
    HeldSdaGPIO gpio{scl_port, sda_port};
    struct ScopedSlot {
        bool added = false;
        explicit ScopedSlot(lhal::v2::gpio::IGPIO* g) : added(lhal::v2::Lovyan_Hal.Gpio.addGPIO(g, 1).has_value())
        {
        }
        ~ScopedSlot()
        {
            if (added) (void)lhal::v2::Lovyan_Hal.Gpio.removeGPIO(1);
        }
    } slot{&gpio};
    ASSERT_TRUE(slot.added);

    lhal::v2::i2c::Bus_software bus;
    const auto scl = lhal::v2::types::makeGpioNumber(1, 0);
    const auto sda = lhal::v2::types::makeGpioNumber(1, 1);
    auto r         = bus.init(makeSoftwareBusConfig(scl, sda));
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(state.scl_clocks, 4u);
    ASSERT_GE(state.writes.size(), 3u);
    EXPECT_EQ(state.writes[state.writes.size() - 3], (std::pair<bool, bool>{true, true}));
    EXPECT_EQ(state.writes[state.writes.size() - 2], (std::pair<bool, bool>{false, false}));
    EXPECT_EQ(state.writes[state.writes.size() - 1], (std::pair<bool, bool>{false, true}));
}

TEST(SoftwareIBus, InitStopsWithoutStopWhenSclDropsMidRelease)
{
    struct SequenceState {
        size_t scl_reads = 0;
        size_t sda_reads = 0;
        std::vector<std::pair<bool, bool>> writes;  // (is_scl, value)
    } state;

    class SequencePort : public lhal::v2::gpio::IPort {
    public:
        SequencePort(SequenceState& st, bool is_scl) : _st(st), _is_scl(is_scl)
        {
        }

    protected:
        void _writePinEncoded(uint32_t, bool v) override
        {
            _st.writes.emplace_back(_is_scl, v);
        }
        bool _readPinEncoded(uint32_t) override
        {
            if (_is_scl) {
                static constexpr bool kSclSeq[] = {true, false, true};
                const size_t idx                = _st.scl_reads++;
                return idx < 3u ? kSclSeq[idx] : true;
            }
            static constexpr bool kSdaSeq[] = {false, false, true};
            const size_t idx                = _st.sda_reads++;
            return idx < 3u ? kSdaSeq[idx] : true;
        }
        lhal::v2::result_t<void> _setPinModeEncoded(uint32_t, lhal::v2::types::gpio_mode_t) override
        {
            return {};
        }
        lhal::v2::types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
        {
            return static_cast<lhal::v2::types::gpio_local_pin_t>(encoded_num);
        }
        uint32_t _fromLocalPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
        {
            return static_cast<uint32_t>(pin_index);
        }

    private:
        SequenceState& _st;
        bool _is_scl;
    };

    class SequenceGPIO : public lhal::v2::gpio::IGPIO {
    public:
        SequenceGPIO(lhal::v2::gpio::IPort& scl, lhal::v2::gpio::IPort& sda) : _scl(scl), _sda(sda)
        {
        }
        lhal::v2::gpio::IPort* portForPin(lhal::v2::types::gpio_local_pin_t pin_index) const override
        {
            return (pin_index == 0) ? &_scl : &_sda;
        }
        lhal::v2::gpio::IPort* getPort(uint8_t port_index) const override
        {
            return (port_index == 0) ? &_scl : &_sda;
        }
        uint16_t getPinCount() const override
        {
            return 2;
        }
        uint8_t getPortCount() const override
        {
            return 2;
        }

    private:
        lhal::v2::gpio::IPort& _scl;
        lhal::v2::gpio::IPort& _sda;
    };

    SequencePort scl_port{state, true};
    SequencePort sda_port{state, false};
    SequenceGPIO gpio{scl_port, sda_port};
    struct ScopedSlot {
        bool added = false;
        explicit ScopedSlot(lhal::v2::gpio::IGPIO* g) : added(lhal::v2::Lovyan_Hal.Gpio.addGPIO(g, 1).has_value())
        {
        }
        ~ScopedSlot()
        {
            if (added) (void)lhal::v2::Lovyan_Hal.Gpio.removeGPIO(1);
        }
    } slot{&gpio};
    ASSERT_TRUE(slot.added);

    lhal::v2::i2c::Bus_software bus;
    const auto scl = lhal::v2::types::makeGpioNumber(1, 0);
    const auto sda = lhal::v2::types::makeGpioNumber(1, 1);
    auto r         = bus.init(makeSoftwareBusConfig(scl, sda));
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());

    size_t sda_low_writes = 0;
    for (const auto& [is_scl, value] : state.writes) {
        if (!is_scl && !value) ++sda_low_writes;
    }
    EXPECT_EQ(sda_low_writes, 0u);
}

TEST(SoftwareIBus, InitLeavesHealthyLinesAlone)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    auto init_result = bus.init(makeSoftwareBusConfig(rec.scl(), rec.sda()));
    ASSERT_TRUE(init_result.has_value()) << lhal::v2::error::toString(init_result.error());

    size_t scl_low_writes = 0;
    for (const auto& ev : scl_port.events()) {
        if (ev.kind == RecordingPort::EventKind::Write && !ev.value) ++scl_low_writes;
    }
    size_t sda_low_writes = 0;
    for (const auto& ev : sda_port.events()) {
        if (ev.kind == RecordingPort::EventKind::Write && !ev.value) ++sda_low_writes;
    }
    EXPECT_EQ(scl_low_writes, 0u);
    EXPECT_EQ(sda_low_writes, 0u);
}

TEST(SoftwareIBus, InitSkipsClockingWhenSclHeldLow)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    scl_port.setReadValue(false);
    sda_port.setReadValue(false);
    ScopedRecordingGPIO rec{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    auto init_result = bus.init(makeSoftwareBusConfig(rec.scl(), rec.sda()));
    ASSERT_TRUE(init_result.has_value()) << lhal::v2::error::toString(init_result.error());

    size_t scl_low_writes = 0;
    for (const auto& ev : scl_port.events()) {
        if (ev.kind == RecordingPort::EventKind::Write && !ev.value) ++scl_low_writes;
    }
    size_t sda_low_writes = 0;
    for (const auto& ev : sda_port.events()) {
        if (ev.kind == RecordingPort::EventKind::Write && !ev.value) ++sda_low_writes;
    }
    EXPECT_EQ(scl_low_writes, 0u);
    EXPECT_EQ(sda_low_writes, 0u);
}

TEST(SoftwareIBus, TransferRecordsPinEventsViaPrefix)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    auto bus_cfg = makeSoftwareBusConfig(rec.scl(), rec.sda());

    lhal::v2::i2c::Bus_software bus;
    auto init_result = bus.init(bus_cfg);
    EXPECT_TRUE(init_result.has_value());

    // init() drives both pins to set up the idle state, so events must exist.
    EXPECT_FALSE(scl_port.events().empty());
    EXPECT_FALSE(sda_port.events().empty());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x68;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    // The prefix bytes go directly into the `TransferDesc` inline buffer.
    lhal::v2::i2c::TransferDesc desc;
    desc.prefix[0]  = 0xAA;
    desc.prefix_len = 1;

    const size_t baseline_scl = scl_port.events().size();
    const size_t baseline_sda = sda_port.events().size();

    // We don't care whether transfer succeeds — the simulated slave (a
    // fixed-value RecordingPin) cannot acknowledge correctly. All this
    // skeleton asserts is that transfer drove SCL/SDA, i.e. the bit-bang
    // state machine actually ran. Protocol-level checks below use
    // SlaveBus_software on VirtualOpenDrainBus.
    //
    // The helper constructs a real accessor, so the checked operation context
    // and lock-owner contract remain active even though wire ACK is irrelevant here.
    (void)transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, nullptr, 0);
    EXPECT_GT(scl_port.events().size(), baseline_scl);
    EXPECT_GT(sda_port.events().size(), baseline_sda);
}

TEST(SoftwareIBus, TransferRejectsInvalidFrequency)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(rec.scl(), rec.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address = 0x68;
    acc_cfg.freq    = 0;

    auto r = transferThroughAccessor(bus, acc_cfg, lhal::v2::i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(SoftwareIBus, TransferRecordsPinEventsViaSource)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    auto bus_cfg = makeSoftwareBusConfig(rec.scl(), rec.sda());

    lhal::v2::i2c::Bus_software bus;
    auto init_result = bus.init(bus_cfg);
    EXPECT_TRUE(init_result.has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x68;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    // Push tx bytes through a MemorySource to exercise the Source path.
    const uint8_t tx_bytes[] = {0xBB, 0xCC};
    lhal::v2::data::MemorySource tx_src{lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}};

    const size_t baseline_scl = scl_port.events().size();
    const size_t baseline_sda = sda_port.events().size();

    lhal::v2::i2c::TransferDesc desc;  // No prefix.
    (void)transferThroughAccessor(bus, acc_cfg, desc, &tx_src, SIZE_MAX, nullptr, 0);
    EXPECT_GT(scl_port.events().size(), baseline_scl);
    EXPECT_GT(sda_port.events().size(), baseline_sda);
}

// `probe` (an all-empty transfer) must travel through the variant's
// "send address+W + check ACK" path and actually drive SCL / SDA
// waveforms (an earlier implementation just returned success without
// doing anything). This recording-pin test only confirms that
// waveforms appear on the wire. ACK and read / write semantics are
// pinned down later by the SlaveBusSoftware + VirtualOpenDrainBus tests.
TEST(SoftwareIBus, ProbeProducesWireActivity)
{
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    auto bus_cfg = makeSoftwareBusConfig(rec.scl(), rec.sda());

    lhal::v2::i2c::Bus_software bus;
    auto init_result = bus.init(bus_cfg);
    EXPECT_TRUE(init_result.has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const size_t baseline_scl = scl_port.events().size();
    const size_t baseline_sda = sda_port.events().size();

    // `probe()` internally issues an empty transfer (prefix / tx / rx
    // all empty). The bit-bang variant has to emit address+W
    // (one byte = 8 SCL clocks + 1 ACK clock). RecordingPin's SDA
    // read defaults to `true` (NACK), so `probe` will surface an
    // error; the point of this test is just "did a waveform happen".
    (void)accessor.probe();
    EXPECT_GT(scl_port.events().size(), baseline_scl);
    EXPECT_GT(sda_port.events().size(), baseline_sda);
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareAcksProbe)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};
    auto r = accessor.probe();
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
}

TEST(SoftwareIBus, AccessorTransferWaitsForItsOwnCompletion)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    ServiceRunner slave_runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}, 0, true};
    EXPECT_SERVICE_OK(slave_runner.add(slave.service()));
    EXPECT_SERVICE_OK(slave_runner.add(responder));
    lines.setRunner(&slave_runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t tx[] = {0x10, 0x11, 0x12, 0x13};
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto totals = accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{tx, sizeof(tx)},
                                    lhal::v2::data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(totals));
    EXPECT_EQ(lhal_test_support::resultValuePointer(totals)->tx, sizeof(tx));
    EXPECT_EQ(lhal_test_support::resultValuePointer(totals)->rx, size_t{0});
    EXPECT_FALSE(accessor.transferBusy());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(responder.received(), std::vector<uint8_t>({0x10, 0x11, 0x12, 0x13}));
}

TEST(SoftwareIBus, AccessorTransferFailsWhenServiceRunnerIsFull)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    auto fillers = fillGlobalServiceRunner();
    VirtualOpenDrainBus lines;
    ServiceRunner slave_runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}, 0, true};
    EXPECT_SERVICE_OK(slave_runner.add(slave.service()));
    EXPECT_SERVICE_OK(slave_runner.add(responder));
    lines.setRunner(&slave_runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t tx[] = {0x10, 0x11, 0x12, 0x13};
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto started = accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{tx, sizeof(tx)},
                                     lhal::v2::data::DataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(started));
    EXPECT_EQ(lhal_test_support::resultOperation(started), lhal::v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(accessor.transferBusy());

    (void)accessor.endAccess();
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), lhal::v2::service::ServiceRunner::kMaxServices);
    (void)fillers;
}

TEST(SoftwareIBus, ConsecutiveAccessorTransfersReturnIndividualTotals)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    ServiceRunner slave_runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}, 0, true};
    EXPECT_SERVICE_OK(slave_runner.add(slave.service()));
    EXPECT_SERVICE_OK(slave_runner.add(responder));
    lines.setRunner(&slave_runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t first[]  = {0x20, 0x21};
    const uint8_t second[] = {0x30};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto first_totals = accessor.transfer(
        lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{first, sizeof(first)}, lhal::v2::data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(first_totals));
    EXPECT_EQ(lhal_test_support::resultValuePointer(first_totals)->tx, sizeof(first));
    auto second_totals =
        accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{second, sizeof(second)},
                          lhal::v2::data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(second_totals));
    EXPECT_EQ(lhal_test_support::resultValuePointer(second_totals)->tx, sizeof(second));
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
    EXPECT_EQ(responder.received(), std::vector<uint8_t>({0x20, 0x21, 0x30}));
}

// Source that yields `avail` bytes and then stalls (empty peek while
// eof()/closed() stay false) -- the stalled-producer pole of the
// transactional underflow policy (spec/design/i2c.md §backend 実装 seam).
class StallingSource : public lhal::v2::data::Source {
public:
    StallingSource(const uint8_t* bytes, size_t avail) : _bytes{bytes}, _avail{avail}
    {
    }
    lhal::v2::result_t<lhal::v2::data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t n = std::min(_avail - _pos, max_len);
        return lhal::v2::data::ConstDataSpan{(n > 0) ? _bytes + _pos : nullptr, n};
    }
    lhal::v2::result_t<void> advance(size_t n) override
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
// closed() == true while eof() stays false -- the natural-short pole of the
// stalled-producer distinction.
class ClosedShortSource : public StallingSource {
public:
    using StallingSource::StallingSource;
    bool closed() const override
    {
        return true;
    }
};

TEST(SoftwareIBus, StalledSourceAbortsWithUnderflowAfterStop)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    ServiceRunner slave_runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}, 0, true};
    EXPECT_SERVICE_OK(slave_runner.add(slave.service()));
    EXPECT_SERVICE_OK(slave_runner.add(responder));
    lines.setRunner(&slave_runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t payload[] = {0x51, 0x52};
    StallingSource source{payload, sizeof(payload)};  // stalls after 2 of 5 bytes

    const size_t stops_before = slave.stopCount();
    auto written              = accessor.write(source, 5);
    ASSERT_FALSE(lhal_test_support::resultCompleted(written));
    EXPECT_EQ(lhal_test_support::resultOperation(written), lhal::v2::error::error_t::BUFFER_UNDERFLOW);
    // The stall was detected mid-transaction (ADDR|W and the first chunk
    // already clocked out), so the abort must still terminate the open
    // transaction with STOP (§master 側の終端責務) -- the slave observes
    // the two clocked bytes followed by a STOP, not a wedged bus.
    EXPECT_GT(slave.stopCount(), stops_before);
    EXPECT_EQ(responder.received(), std::vector<uint8_t>({0x51, 0x52}));
}

TEST(SoftwareIBus, ClosedShortSourceIsANaturalShortWrite)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    ServiceRunner slave_runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}, 0, true};
    EXPECT_SERVICE_OK(slave_runner.add(slave.service()));
    EXPECT_SERVICE_OK(slave_runner.add(responder));
    lines.setRunner(&slave_runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t payload[] = {0x61, 0x62};
    ClosedShortSource source{payload, sizeof(payload)};  // detached producer, 2 of 5 bytes

    // The other pole of the stalled-producer distinction: a closed() source
    // that runs dry is a natural short transfer -- success with the actual
    // sent count, mirroring test_i2c_seam's ShortSourceTruncatesTotals.
    auto written = accessor.write(source, 5);
    ASSERT_TRUE(lhal_test_support::resultCompleted(written));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(written)), sizeof(payload));
    EXPECT_EQ(responder.received(), std::vector<uint8_t>({0x61, 0x62}));
}

TEST(SlaveBusSoftware, IdleBeforeInit)
{
    lhal::v2::i2c::SlaveBus_software slave;
    auto& svc = static_cast<lhal::v2::service::IService&>(slave);
    EXPECT_EQ(lhal::v2::service::ServiceRunner::run(svc, lhal::v2::service::ServiceContext{0, 0}),
              lhal::v2::service::ServiceResult::Idle);
}

TEST(SlaveBusSoftware, Rejects10BitAddressUntilImplemented)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    lhal::v2::i2c::SlaveBus_software slave;
    lhal::v2::i2c::SlaveBusConfig cfg;
    cfg.address          = 0x120;
    cfg.address_is_10bit = true;

    auto r = slave.init(lines, cfg);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(SlaveBusSoftware, SdaRiseWhileSclFallsIsNotStop)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    ASSERT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    // Start followed by address 0x42 + write. The final low phase releases
    // the slave ACK and leaves an open transaction with both lines released.
    lines.masterWriteSda(false);
    lines.masterWriteScl(false);
    constexpr uint8_t address_write = 0x42u << 1;
    for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
        lines.masterWriteSda((address_write & mask) != 0);
        lines.masterWriteScl(true);
        lines.masterWriteScl(false);
    }
    lines.masterWriteSda(true);
    lines.masterWriteScl(true);
    lines.masterWriteScl(false);

    EXPECT_EQ(slave.stopCount(), 0u);

    // Make the previous observation SCL=high/SDA=low, then change both
    // physical lines while polling is paused. The next poll observes
    // SCL=low/SDA=high: SDA rose, but not while SCL was high.
    lines.setRunner(nullptr);
    lines.masterWriteScl(true);
    lines.masterWriteSda(false);
    lines.setRunner(&runner);
    (void)lines.masterReadScl();

    lines.setRunner(nullptr);
    lines.masterWriteScl(false);
    lines.masterWriteSda(true);
    lines.setRunner(&runner);
    (void)lines.masterReadScl();

    EXPECT_EQ(slave.stopCount(), 0u);

    // A normal SDA rise sampled while SCL remains high is still STOP.
    lines.masterWriteSda(false);
    lines.masterWriteScl(true);
    lines.masterWriteSda(true);

    EXPECT_EQ(slave.stopCount(), 1u);
}

TEST(SlaveBusSoftwareRegistration, RegistersAndRemovesBusService)
{
    class CountingService : public lhal::v2::service::IService {
    public:
        lhal::v2::service::ServicePoll serviceImpl(const lhal::v2::service::ServiceContext&) override
        {
            ++calls;
            return lhal::v2::service::ServiceResult::Progress;
        }
        size_t calls = 0;
    };
    class StubSlaveBus : public lhal::v2::i2c::ISlaveBus {
    public:
        explicit StubSlaveBus(lhal::v2::service::IService* service_ptr) : svc{service_ptr}
        {
        }
        lhal::v2::result_t<void> init(const lhal::v2::i2c::SlaveBusConfig&) override
        {
            return {};
        }

    protected:
        lhal::v2::bus::CloseOutcome closeBackend(void) override
        {
            return lhal::v2::bus::CloseOutcome::success();
        }

    public:
        lhal::v2::service::IService* service() override
        {
            return svc;
        }
        lhal::v2::service::IService* svc = nullptr;
    };

    CountingService service;
    StubSlaveBus driver{&service};
    lhal::v2::service::ServiceRunner runner;

    {
        lhal::v2::i2c::ScopedSlaveServiceRegistration registration;
        auto r = registration.registerTo(runner, driver);
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(registration.registered());
        EXPECT_EQ(runner.size(), size_t{1});
        EXPECT_SERVICE_RUN(runner.runOnce(lhal::v2::service::ServiceContext{0, 0}), true);
        EXPECT_EQ(service.calls, size_t{1});
    }

    EXPECT_EQ(runner.size(), size_t{0});
    EXPECT_SERVICE_RUN(runner.runOnce(lhal::v2::service::ServiceContext{0, 0}), false);
    EXPECT_EQ(service.calls, size_t{1});
}

TEST(SlaveBusSoftwareRegistration, RejectsNullOrDuplicateService)
{
    class IdleServiceLocal : public lhal::v2::service::IService {
    public:
        lhal::v2::service::ServicePoll serviceImpl(const lhal::v2::service::ServiceContext&) override
        {
            return lhal::v2::service::ServiceResult::Idle;
        }
    };
    class StubSlaveBus : public lhal::v2::i2c::ISlaveBus {
    public:
        explicit StubSlaveBus(lhal::v2::service::IService* service_ptr) : svc{service_ptr}
        {
        }
        lhal::v2::result_t<void> init(const lhal::v2::i2c::SlaveBusConfig&) override
        {
            return {};
        }

    protected:
        lhal::v2::bus::CloseOutcome closeBackend(void) override
        {
            return lhal::v2::bus::CloseOutcome::success();
        }

    public:
        lhal::v2::service::IService* service() override
        {
            return svc;
        }
        lhal::v2::service::IService* svc = nullptr;
    };

    IdleServiceLocal service;
    StubSlaveBus null_driver{nullptr};
    StubSlaveBus driver{&service};
    lhal::v2::service::ServiceRunner runner;
    lhal::v2::i2c::ScopedSlaveServiceRegistration registration;

    auto null_result = registration.registerTo(runner, null_driver);
    ASSERT_FALSE(null_result.has_value());
    EXPECT_EQ(null_result.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);

    ASSERT_SERVICE_OK(runner.add(service));
    auto duplicate_result = registration.registerTo(runner, driver);
    ASSERT_FALSE(duplicate_result.has_value());
    EXPECT_EQ(duplicate_result.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_FALSE(registration.registered());
    EXPECT_EQ(runner.size(), size_t{1});
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareReceivesWriteBytes)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    const uint8_t tx_bytes[] = {0x12, 0x34};
    lhal::v2::data::MemorySource tx_src{lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}};

    lhal::v2::i2c::TransferDesc desc{uint8_t{0xAB}};
    auto r = transferThroughAccessor(bus, acc_cfg, desc, &tx_src, SIZE_MAX, nullptr, 0);
    ASSERT_TRUE(r.has_value());
    EXPECT_TRUE(tx_src.eof());

    const std::vector<uint8_t> expected{0xAB, 0x12, 0x34};
    EXPECT_EQ(slave.received(), expected);
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareSupportsWriteThenReadWithRestart)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xDE, 0xAD}, 1};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    acc_cfg.use_restart = true;

    uint8_t rx_bytes[2] = {};
    lhal::v2::data::MemorySink rx_sink{lhal::v2::data::DataSpan{rx_bytes, sizeof(rx_bytes)}};

    lhal::v2::i2c::TransferDesc desc{uint8_t{0x10}};
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.written(), size_t{2});

    const std::vector<uint8_t> expected_written{0x10};
    EXPECT_EQ(responder.received(), expected_written);
    EXPECT_EQ(rx_bytes[0], 0xDE);
    EXPECT_EQ(rx_bytes[1], 0xAD);
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareSupportsReadOnly)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xA5, 0x5A}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    uint8_t rx_bytes[2] = {};
    lhal::v2::data::MemorySink rx_sink{lhal::v2::data::DataSpan{rx_bytes, sizeof(rx_bytes)}};

    lhal::v2::i2c::TransferDesc desc;
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.written(), size_t{2});

    EXPECT_TRUE(responder.received().empty());
    EXPECT_EQ(rx_bytes[0], 0xA5);
    EXPECT_EQ(rx_bytes[1], 0x5A);

    const std::vector<bool> expected_master_acks{true, false};
    EXPECT_EQ(slave.masterAcks(), expected_master_acks);
}

// A Sink whose first reserve calls lend nothing (backpressure, not
// closed) must not end the read as a silent short success: the master
// waits in RxReserve and reads once the sink lends.
TEST(SoftwareIBus, ReadWaitsForSinkThatLendsNothingAtFirst)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xA5, 0x5A}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    struct DelayedSink : lhal::v2::data::Sink {
        lhal::v2::data::MemorySink inner;
        size_t reserve_calls = 0;
        explicit DelayedSink(lhal::v2::data::DataSpan span) : inner{span}
        {
        }
        lhal::v2::result_t<lhal::v2::data::DataSpan> reserve(size_t max_len) override
        {
            if (++reserve_calls <= 3) {
                return lhal::v2::data::DataSpan{};
            }
            return inner.reserve(max_len);
        }
        lhal::v2::result_t<void> commit(size_t n) override
        {
            return inner.commit(n);
        }
        bool closed() const override
        {
            return inner.closed();
        }
    };
    uint8_t rx_bytes[2] = {};
    DelayedSink rx_sink{lhal::v2::data::DataSpan{rx_bytes, sizeof(rx_bytes)}};

    lhal::v2::i2c::TransferDesc desc;
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.inner.written(), size_t{2});
    EXPECT_EQ(rx_bytes[0], 0xA5);
    EXPECT_EQ(rx_bytes[1], 0x5A);
}

TEST(SoftwareIBus, SynchronousReadStopsAtOpenSinkBackpressure)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xA5, 0x5A}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    struct LimitedOpenSink : lhal::v2::data::Sink {
        uint8_t byte{};
        size_t available = 0;
        size_t accepted  = 0;
        lhal::v2::result_t<lhal::v2::data::DataSpan> reserve(size_t) override
        {
            return lhal::v2::data::DataSpan{&byte, available};
        }
        lhal::v2::result_t<void> commit(size_t count) override
        {
            accepted += count;
            available -= count;
            return {};
        }
        bool closed() const override
        {
            return false;
        }
    } sink;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};
    auto empty = accessor.read(sink, 2);
    ASSERT_FALSE(empty.has_value());
    EXPECT_EQ(empty.error(), lhal::v2::error::error_t::WOULD_BLOCK);
    sink.available = 1;
    auto partial   = accessor.read(sink, 2);
    ASSERT_TRUE(partial.has_value()) << lhal::v2::error::toString(partial.error());
    EXPECT_EQ(*partial, 1u);
    EXPECT_EQ(sink.accepted, 1u);
    EXPECT_EQ(sink.byte, 0xa5);
    EXPECT_EQ(slave.masterAcks(), std::vector<bool>{false});
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareSupportsWriteThenReadWithoutRestart)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xBE, 0xEF}, 0, true};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    acc_cfg.use_restart = false;

    uint8_t rx_bytes[2] = {};
    lhal::v2::data::MemorySink rx_sink{lhal::v2::data::DataSpan{rx_bytes, sizeof(rx_bytes)}};

    lhal::v2::i2c::TransferDesc desc{uint8_t{0x20}};
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.written(), size_t{2});

    const std::vector<uint8_t> expected_written{0x20};
    EXPECT_EQ(responder.received(), expected_written);
    EXPECT_EQ(rx_bytes[0], 0xBE);
    EXPECT_EQ(rx_bytes[1], 0xEF);
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareNacksAddressMismatch)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x43;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.probe();
    ASSERT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultOperation(r), lhal::v2::error::error_t::I2C_NO_ACK);
    EXPECT_TRUE(slave.received().empty());
}

TEST(SoftwareIBus, VirtualSlaveBusesShareBusByAddress)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    VirtualOpenDrainSlaveLineDriver slave42_lines{lines, 0};
    VirtualOpenDrainSlaveLineDriver slave43_lines{lines, 1};
    SlaveEndpoint slave42{slave42_lines, 0x42};
    SlaveEndpoint slave43{slave43_lines, 0x43};
    EXPECT_SERVICE_OK(runner.add(slave42.service()));
    EXPECT_SERVICE_OK(runner.add(slave43.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x43;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    const uint8_t tx_bytes[] = {0x33, 0x44};
    lhal::v2::data::MemorySource tx_src{lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}};

    lhal::v2::i2c::TransferDesc desc{uint8_t{0x22}};
    auto r = transferThroughAccessor(bus, acc_cfg, desc, &tx_src, SIZE_MAX, nullptr, 0);
    ASSERT_TRUE(r.has_value());
    EXPECT_TRUE(tx_src.eof());

    EXPECT_TRUE(slave42.received().empty());
    const std::vector<uint8_t> expected43{0x22, 0x33, 0x44};
    EXPECT_EQ(slave43.received(), expected43);
    EXPECT_GE(slave42.stopCount(), size_t{1});
    EXPECT_GE(slave43.stopCount(), size_t{1});
}

TEST(SoftwareIBus, VirtualSlaveBusSoftwareObservesFinalReadNack)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0x11, 0x22}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    uint8_t rx_bytes[2] = {};
    lhal::v2::data::MemorySink rx_sink{lhal::v2::data::DataSpan{rx_bytes, sizeof(rx_bytes)}};

    lhal::v2::i2c::TransferDesc desc;
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.written(), size_t{2});

    const std::vector<bool> expected_master_acks{true, false};
    EXPECT_EQ(slave.masterAcks(), expected_master_acks);
    EXPECT_EQ(rx_bytes[0], 0x11);
    EXPECT_EQ(rx_bytes[1], 0x22);
}

// The native software-I2C master drives its bit-bang timing and whole-transfer
// deadline from wall-clock (fastTick() = micros() off-target). A long transfer
// (hundreds-to-1024 bytes at 100 kHz) is tens of ms on the wire, so under heavy
// parallel CI load OS scheduling delay can push it past a tight 100 ms deadline
// and trip a spurious TIMEOUT mid-stream -- the historical "high-load native
// software-I2C flaky" failure. These streaming / ring tests assert a CORRECTNESS
// property (byte counts round-trip, no overflow), not timing, so they use a
// generous deadline; the short tests keep the tight 100 ms timeout. Keep this
// value unchanged: it is the verified long-stream margin, independent of the
// timeout representation used by MasterTiming.
constexpr uint32_t kStreamWireTimeoutMs = 2000;

TEST(QueuedSoftwareI2cSlave, LongMasterWriteRoundTripsThroughQueuedRx)
{
    using namespace service_proto;

    // Foundational queued-RX check: the master streams a 256-byte sequence in a
    // single transaction and the responder, draining read() every tick, must
    // accumulate the EXACT same bytes. The 64-byte RX queue bounds only the
    // unread backlog -- with a draining consumer a single transaction carries
    // far more than the storage losslessly.
    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}};  // empty reply: pure RX capture
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(kStreamWireTimeoutMs);

    // 256 distinct-ish bytes (value != index so a misordered/wrapped store is
    // caught positionally).
    std::vector<uint8_t> payload(256);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(i * 7 + 1);
    }
    lhal::v2::data::MemorySource tx_src{lhal::v2::data::ConstDataSpan{payload.data() + 1, payload.size() - 1}};
    ASSERT_TRUE(
        transferThroughAccessor(bus, acc_cfg, lhal::v2::i2c::TransferDesc{payload[0]}, &tx_src, SIZE_MAX, nullptr, 0)
            .has_value());

    EXPECT_EQ(responder.received(), payload);
}

TEST(QueuedSoftwareI2cSlave, VeryLongMasterWriteHasNoPerTransactionLimit)
{
    using namespace service_proto;

    // The queued RX storage imposes NO per-transaction byte limit: it bounds
    // only the unread backlog. This streams 1024 bytes (16x the 64-byte
    // storage, well past the 256-byte 8-bit coincidence) and requires every
    // byte back, lossless, with the consumer draining each tick.
    constexpr size_t kStreamLen = 1024;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {}};  // empty reply: pure RX capture
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(kStreamWireTimeoutMs);

    std::vector<uint8_t> payload(kStreamLen);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(i * 31 + 7);  // value != index, period > 256
    }
    lhal::v2::data::MemorySource tx_src{lhal::v2::data::ConstDataSpan{payload.data() + 1, payload.size() - 1}};
    ASSERT_TRUE(
        transferThroughAccessor(bus, acc_cfg, lhal::v2::i2c::TransferDesc{payload[0]}, &tx_src, SIZE_MAX, nullptr, 0)
            .has_value());

    EXPECT_EQ(responder.received().size(), kStreamLen);
    EXPECT_EQ(responder.received(), payload);
}

TEST(QueuedSoftwareI2cSlave, LongMasterReadStreamsReplyThroughQueuedTx)
{
    using namespace service_proto;

    // TX counterpart of the RX round-trip: the master reads 256 bytes in one
    // transaction and the responder STREAMS a 256-byte reply, writing more as
    // the master consumes (the TX queue frees up). With tx_underrun=Stretch
    // the master is held whenever the queue momentarily empties, so a reply
    // far larger than the 64-byte storage is delivered intact.
    constexpr size_t kReplyLen = 256;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42, lhal::v2::i2c::TxUnderrun::Stretch};

    std::vector<uint8_t> reply(kReplyLen);
    for (size_t i = 0; i < reply.size(); ++i) {
        reply[i] = static_cast<uint8_t>(i * 11 + 3);  // value != index, period > 256
    }
    SlaveStreamReplyResponder responder{slave, reply};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(kStreamWireTimeoutMs);

    std::vector<uint8_t> rx(kReplyLen);
    lhal::v2::data::MemorySink rx_sink{lhal::v2::data::DataSpan{rx.data(), rx.size()}};
    lhal::v2::i2c::TransferDesc desc;  // pure read, no register prefix
    auto r = transferThroughAccessor(bus, acc_cfg, desc, nullptr, 0, &rx_sink, SIZE_MAX);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(rx_sink.written(), kReplyLen);
    EXPECT_EQ(rx, reply);
}

// ===========================================================================
// MasterAccessor Source/Sink overloads
//
// Behavioral tests for write(Source&, len), read(Sink&, len) and the
// Source/Sink register overloads.  All tests run through the full
// virtual-bus stack (VirtualOpenDrainBus + SlaveBus_software) so the
// assertions cover actual on-wire behavior, not just stub dispatch.
// ===========================================================================

TEST(SoftwareI2CMasterSourceSink, WriteSourceSendsBytes)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t tx_bytes[] = {0x12, 0x34};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}};

    auto r = accessor.write(src, sizeof(tx_bytes));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));  // result_t<size_t>: this test only needs success.

    const std::vector<uint8_t> expected{0x12, 0x34};
    EXPECT_EQ(slave.received(), expected);
}

TEST(SoftwareI2CMasterSourceSink, ReadSinkReceivesBytes)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xDE, 0xAD}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    uint8_t rx_buf[2] = {};
    lhal::v2::data::MemorySink sink{lhal::v2::data::DataSpan{rx_buf, sizeof(rx_buf)}};

    auto r = accessor.read(sink, sizeof(rx_buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(*lhal_test_support::resultValuePointer(r), size_t{2});
    EXPECT_EQ(rx_buf[0], 0xDE);
    EXPECT_EQ(rx_buf[1], 0xAD);
}

TEST(SoftwareI2CMasterSourceSink, WriteRegisterTypedSourceSendsPrefix)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG = 0xF4;
    const uint8_t payload[]      = {0xAA, 0xBB};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}};

    auto r = accessor.writeRegister(REG, src, sizeof(payload));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));  // result_t<size_t>: this test only needs success.

    // Wire carries: register prefix then payload bytes.
    const std::vector<uint8_t> expected{REG, 0xAA, 0xBB};
    EXPECT_EQ(slave.received(), expected);
}

TEST(SoftwareI2CMasterSourceSink, WriteRegisterLiteralSourceSendsPrefix)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t payload[] = {0xCC, 0xDD};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}};

    // Signed-literal overload: address width from register_address_bytes (default 0 → 1 byte).
    auto r = accessor.writeRegister(0xA0, src, sizeof(payload));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));

    const std::vector<uint8_t> expected{0xA0, 0xCC, 0xDD};
    EXPECT_EQ(slave.received(), expected);
}

TEST(SoftwareI2CMasterSourceSink, ReadRegisterTypedSinkReceivesData)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    // min_rx_bytes_before_write=1: wait for the register prefix byte before replying.
    SlaveTransactionResponder responder{slave, {0x5A, 0x3C}, 1};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    acc_cfg.use_restart = true;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG = 0x10;
    uint8_t rx_buf[2]            = {};
    lhal::v2::data::MemorySink sink{lhal::v2::data::DataSpan{rx_buf, sizeof(rx_buf)}};

    auto r = accessor.readRegister(REG, sink, sizeof(rx_buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(*lhal_test_support::resultValuePointer(r), size_t{2});

    // Responder observes the register address byte in the write phase.
    const std::vector<uint8_t> expected_written{REG};
    EXPECT_EQ(responder.received(), expected_written);
    EXPECT_EQ(rx_buf[0], 0x5A);
    EXPECT_EQ(rx_buf[1], 0x3C);
}

TEST(SoftwareI2CMasterSourceSink, ReadRegisterLiteralSinkReceivesData)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    SlaveTransactionResponder responder{slave, {0xBE, 0xEF}, 1};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    acc_cfg.use_restart = true;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    uint8_t rx_buf[2] = {};
    lhal::v2::data::MemorySink sink{lhal::v2::data::DataSpan{rx_buf, sizeof(rx_buf)}};

    // Signed-literal overload: address width from register_address_bytes (default 0 → 1 byte).
    auto r = accessor.readRegister(0x20, sink, sizeof(rx_buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(*lhal_test_support::resultValuePointer(r), size_t{2});

    const std::vector<uint8_t> expected_written{0x20};
    EXPECT_EQ(responder.received(), expected_written);
    EXPECT_EQ(rx_buf[0], 0xBE);
    EXPECT_EQ(rx_buf[1], 0xEF);
}

TEST(SoftwareI2CMasterSourceSink, WriteCapsBytesAtLen)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    // Source has 8 bytes; the len cap must limit the wire to exactly 4.
    const uint8_t tx_bytes[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}};

    auto r = accessor.write(src, 4);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));

    // Only the first 4 bytes reach the wire; the remaining 4 are not sent.
    const std::vector<uint8_t> expected{0x00, 0x01, 0x02, 0x03};
    EXPECT_EQ(slave.received(), expected);
}

TEST(SoftwareI2CMasterSourceSink, ReadCapsBytesAtLen)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    // Responder offers 8 bytes; the master's capped Sink must accept only 4.
    SlaveTransactionResponder responder{slave, {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7}};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    // Sink has 8-byte backing; the len cap must stop the master after 4 bytes.
    uint8_t rx_buf[8] = {};
    lhal::v2::data::MemorySink sink{lhal::v2::data::DataSpan{rx_buf, sizeof(rx_buf)}};

    auto r = accessor.read(sink, 4);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(*lhal_test_support::resultValuePointer(r), size_t{4});

    // Exactly 4 bytes committed into the backing buffer.
    EXPECT_EQ(sink.written(), size_t{4});
    EXPECT_EQ(rx_buf[0], 0xA0);
    EXPECT_EQ(rx_buf[1], 0xA1);
    EXPECT_EQ(rx_buf[2], 0xA2);
    EXPECT_EQ(rx_buf[3], 0xA3);
    // Bytes 4-7 must remain zero (not written by the capped read).
    EXPECT_EQ(rx_buf[4], 0x00);
    EXPECT_EQ(rx_buf[5], 0x00);
    EXPECT_EQ(rx_buf[6], 0x00);
    EXPECT_EQ(rx_buf[7], 0x00);
}

TEST(SoftwareI2CMasterSourceSink, ReadWithShortReserveSinkReceivesAllBytesAcrossChunks)
{
    // Regression for a two-part chunking bug in TransferState::beginReadChunk:
    // (1) it used to overwrite `_rx_remaining` with the (possibly short)
    // reserved span size, so the "more to read" loop in advanceAfterDone
    // could never trigger; (2) `last_nack` was hardcoded true, so the
    // master NACKed at the end of every chunk, not just the final one.
    // A MemorySink always reserves the full remainder contiguously and
    // never exercises either bug. A RingFIFO sink does: reserve() only
    // returns the contiguous run up to its backing buffer's physical end,
    // which is shorter than the request whenever the write cursor sits
    // mid-buffer -- exactly the "short reserve" Sink shape called out in
    // the task spec.
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    const std::vector<uint8_t> tx_bytes{0x10, 0x11, 0x12, 0x13, 0x14, 0x15};
    SlaveTransactionResponder responder{slave, tx_bytes};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    EXPECT_SERVICE_OK(runner.add(responder));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    // 8-byte backing buffer for a RingFIFO sink. Pre-position the write
    // cursor (`head`) at offset 5 by committing and then fully draining 5
    // bytes, so the buffer holds no data but its *physical* layout has
    // only 3 contiguous bytes left before wrapping to the start.
    uint8_t ring_buf[8] = {};
    lhal::v2::data::RingFIFO ring{ring_buf, sizeof(ring_buf)};
    {
        auto primed = ring.sink().reserve(5);
        ASSERT_TRUE(primed.has_value());
        ASSERT_EQ(primed.value().size, size_t{5});
        ASSERT_TRUE(ring.sink().commit(5).has_value());
        ASSERT_TRUE(ring.source().advance(5).has_value());
    }
    ASSERT_EQ(ring.buffered(), size_t{0});
    ASSERT_EQ(ring.free(), size_t{8});

    // Request 6 bytes: the first reserve() call can only return the 3
    // contiguous bytes remaining before the ring wraps (a "short
    // reserve"), forcing TransferState into a second chunk.
    auto r = accessor.read(ring.sink(), tx_bytes.size());
    ASSERT_TRUE(lhal_test_support::resultCompleted(r))
        << "err=" << lhal::v2::error::toString(lhal_test_support::resultError(r));
    EXPECT_EQ(*lhal_test_support::resultValuePointer(r), tx_bytes.size());

    // Drain the ring and confirm every requested byte arrived, in order,
    // across the (necessarily two) chunks.
    std::vector<uint8_t> received;
    for (;;) {
        auto peeked = ring.source().peek(64);
        ASSERT_TRUE(peeked.has_value());
        if (peeked.value().size == 0) {
            break;
        }
        received.insert(received.end(), peeked.value().data, peeked.value().data + peeked.value().size);
        ASSERT_TRUE(ring.source().advance(peeked.value().size).has_value());
    }
    EXPECT_EQ(received, tx_bytes);
}

// ===========================================================================
// SlaveRegMapAccessor
//
// Two layers of coverage, matching the execution-model split:
//   * SlaveRegMapAccessorLogic -- the pure register-map step API (beginExchange
//     / ingest / composeReply / get/setRegister / hooks) exercised directly,
//     with no bus. Fully deterministic; this is where pointer / auto-increment
//     / wrap / hook semantics are pinned.
//   * Wire semantics (WTR / SPLIT / pre-write compose / the clock matrix) are
//     covered by the espidf host harness and HIL -- the software backend does
//     not serve the register map on the wire (beginAccess: UNSUPPORTED).
// ===========================================================================

}  // namespace

namespace {

uint8_t regMapOnReadInvert(uint8_t reg, void* ctx)
{
    (void)ctx;
    return static_cast<uint8_t>(~reg);
}

struct OnWriteLog {
    uint8_t regs[16] = {};
    uint8_t vals[16] = {};
    size_t count     = 0;
};

void regMapOnWriteLog(uint8_t reg, uint8_t val, void* ctx)
{
    auto* log = static_cast<OnWriteLog*>(ctx);
    if (log->count < 16) {
        log->regs[log->count] = reg;
        log->vals[log->count] = val;
        ++log->count;
    }
}

TEST(SlaveRegMapAccessorLogic, FirstByteOfExchangeSetsPointer)
{
    uint8_t reg_file[256] = {};
    lhal::v2::i2c::SlaveBus_software bus;  // never initialised: the step API touches no bus.
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    const uint8_t ptr_frame[] = {0x10};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});
    EXPECT_EQ(rm.pointer(), 0x10);
}

TEST(SlaveRegMapAccessorLogic, WriteBytesAutoIncrementFromPointer)
{
    uint8_t reg_file[256] = {};
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    const uint8_t frame[] = {0x10, 0xAA, 0xBB, 0xCC};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{frame, sizeof(frame)});

    EXPECT_EQ(rm.pointer(), 0x10);
    EXPECT_EQ(rm.getRegister(0x10), 0xAA);
    EXPECT_EQ(rm.getRegister(0x11), 0xBB);
    EXPECT_EQ(rm.getRegister(0x12), 0xCC);
    EXPECT_EQ(rm.getRegister(0x13), 0x00);
}

TEST(SlaveRegMapAccessorLogic, ReadWindowAutoIncrementsFromPointer)
{
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    const uint8_t ptr_frame[] = {0x10};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});

    uint8_t tx[4] = {};
    EXPECT_EQ(rm.composeReply(lhal::v2::data::DataSpan{tx, sizeof(tx)}), size_t{4});
    EXPECT_EQ(tx[0], 0x10);
    EXPECT_EQ(tx[1], 0x11);
    EXPECT_EQ(tx[2], 0x12);
    EXPECT_EQ(tx[3], 0x13);
}

TEST(SlaveRegMapAccessorLogic, PointerPersistsAcrossExchanges)
{
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    // Exchange 1: a pointer-only write (SPLIT's first transaction).
    const uint8_t ptr_frame[] = {0x20};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});

    // Exchange 2: a pure read (no bytes received) resolves against the pointer.
    rm.beginExchange();
    EXPECT_EQ(rm.pointer(), 0x20);
    uint8_t tx[3] = {};
    rm.composeReply(lhal::v2::data::DataSpan{tx, sizeof(tx)});
    EXPECT_EQ(tx[0], 0x20);
    EXPECT_EQ(tx[1], 0x21);
    EXPECT_EQ(tx[2], 0x22);
}

TEST(SlaveRegMapAccessorLogic, ReadWindowWrapsAtEightBits)
{
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    const uint8_t ptr_frame[] = {0xFE};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});

    uint8_t tx[4] = {};
    rm.composeReply(lhal::v2::data::DataSpan{tx, sizeof(tx)});
    EXPECT_EQ(tx[0], 0xFE);
    EXPECT_EQ(tx[1], 0xFF);
    EXPECT_EQ(tx[2], 0x00);
    EXPECT_EQ(tx[3], 0x01);
}

TEST(SlaveRegMapAccessorLogic, ComposeReplyOffsetContinuesWindowWithoutMovingPointer)
{
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    const uint8_t ptr_frame[] = {0xF0};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});

    // Chunked continuation: offset picks up exactly where the previous chunk
    // ended, wrapping at 8 bits (0xF0 + 16 -> 0x00).
    uint8_t a[8] = {}, b[8] = {}, c[8] = {};
    EXPECT_EQ(rm.composeReply(lhal::v2::data::DataSpan{a, sizeof(a)}), size_t{8});
    EXPECT_EQ(rm.composeReply(lhal::v2::data::DataSpan{b, sizeof(b)}, 8), size_t{8});
    EXPECT_EQ(rm.composeReply(lhal::v2::data::DataSpan{c, sizeof(c)}, 16), size_t{8});
    EXPECT_EQ(a[0], 0xF0);
    EXPECT_EQ(a[7], 0xF7);
    EXPECT_EQ(b[0], 0xF8);
    EXPECT_EQ(b[7], 0xFF);
    EXPECT_EQ(c[0], 0x00);  // continuation wrapped past 0xFF
    EXPECT_EQ(c[7], 0x07);

    // Offset composes never advance the pointer: a fresh offset-0 compose
    // re-serves the same base (repeat-read semantics).
    EXPECT_EQ(rm.pointer(), 0xF0);
    uint8_t again[2] = {};
    rm.composeReply(lhal::v2::data::DataSpan{again, sizeof(again)});
    EXPECT_EQ(again[0], 0xF0);
}

TEST(SlaveRegMapAccessorLogic, GetSetRegisterTouchBackingStore)
{
    uint8_t reg_file[256] = {};
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    rm.setRegister(0x05, 0x99);
    EXPECT_EQ(rm.getRegister(0x05), 0x99);
    EXPECT_EQ(reg_file[0x05], 0x99);
}

TEST(SlaveRegMapAccessorLogic, OnReadOverridesWindowWithoutTouchingStore)
{
    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};
    ASSERT_SERVICE_OK(rm.setOnRead(&regMapOnReadInvert, nullptr));

    const uint8_t ptr_frame[] = {0x10};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{ptr_frame, sizeof(ptr_frame)});

    uint8_t tx[2] = {};
    rm.composeReply(lhal::v2::data::DataSpan{tx, sizeof(tx)});
    EXPECT_EQ(tx[0], static_cast<uint8_t>(~0x10));
    EXPECT_EQ(tx[1], static_cast<uint8_t>(~0x11));
    // The backing store is untouched: onRead is a live view, not a cache.
    EXPECT_EQ(rm.getRegister(0x10), 0x10);
}

TEST(SlaveRegMapAccessorLogic, OnWriteFiresWithStoredBytes)
{
    uint8_t reg_file[256] = {};
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};
    OnWriteLog log;
    ASSERT_SERVICE_OK(rm.setOnWrite(&regMapOnWriteLog, &log));

    const uint8_t frame[] = {0x30, 0x01, 0x02};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{frame, sizeof(frame)});

    ASSERT_EQ(log.count, size_t{2});
    EXPECT_EQ(log.regs[0], 0x30);
    EXPECT_EQ(log.vals[0], 0x01);
    EXPECT_EQ(log.regs[1], 0x31);
    EXPECT_EQ(log.vals[1], 0x02);
    // The pointer byte (0x30) is not a write and must not fire onWrite.
    EXPECT_EQ(rm.getRegister(0x30), 0x01);
    EXPECT_EQ(rm.getRegister(0x31), 0x02);
}

TEST(SlaveRegMapAccessorLogic, OutOfRangeRegisterFileIsGuarded)
{
    uint8_t reg_file[4] = {0, 1, 2, 3};
    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{reg_file, sizeof(reg_file)}};

    // Pointer past the backing store: writes are dropped, reads return 0, no UB.
    const uint8_t frame[] = {0x80, 0xAB};
    rm.beginExchange();
    rm.ingest(lhal::v2::data::ConstDataSpan{frame, sizeof(frame)});
    EXPECT_EQ(rm.getRegister(0x80), 0x00);

    uint8_t tx[2] = {0x55, 0x55};
    rm.composeReply(lhal::v2::data::DataSpan{tx, sizeof(tx)});
    EXPECT_EQ(tx[0], 0x00);
    EXPECT_EQ(tx[1], 0x00);
}
TEST(SoftwareIBus, VirtualOpenDrainBusReportsTimeoutWhenSclHeldLow)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    lines.slavePullSclLow(true);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(1);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto begun = accessor.beginAccess();
    ASSERT_TRUE(begun.has_value()) << ::lhal::v2::error::toString(begun.error());
    auto r = accessor.write(lhal::v2::data::ConstDataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultError(r), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(accessor.transferBusy());
    auto ended = accessor.endAccess();
    EXPECT_EQ(lhal_test_support::resultError(ended), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
}

TEST(SoftwareIBus, DefaultStallStillBoundsWireAndStopCleanup)
{
    using namespace service_proto;

    ScopedServiceRunnerClear clear_services;
    VirtualOpenDrainBus lines;
    lines.slavePullSclLow(true);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address = 0x42;
    acc_cfg.freq    = 100000;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto begun = accessor.beginAccess();
    ASSERT_TRUE(begun.has_value()) << ::lhal::v2::error::toString(begun.error());
    auto r = accessor.write(lhal::v2::data::ConstDataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultError(r), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(accessor.transferBusy());
    auto ended = accessor.endAccess();
    EXPECT_EQ(lhal_test_support::resultError(ended), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
}

TEST(SoftwareIBus, VirtualOpenDrainBusReportsBusErrorWhenSdaHeldLowAtStop)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    lines.slavePullSdaLow(true);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus_software bus;
    ASSERT_TRUE(bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto begun = accessor.beginAccess();
    ASSERT_TRUE(begun.has_value()) << lhal::v2::error::toString(begun.error());
    uint8_t value = 0xFF;
    auto r        = accessor.read(&value, 1);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(r.value(), 1u);
    EXPECT_EQ(value, 0u);
    auto ended = accessor.endAccess();
    EXPECT_EQ(lhal_test_support::resultError(ended), lhal::v2::error::error_t::I2C_BUS_ERROR);
    lhal::v2::i2c::MasterAccessor next{bus, acc_cfg};
    const auto blocked = next.beginAccess(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), lhal::v2::error::error_t::I2C_BUS_ERROR);
    lines.slavePullSdaLow(false);
    const auto recovered = next.beginAccess(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(recovered.has_value()) << lhal::v2::error::toString(recovered.error());
    const auto finished = next.endAccess();
    ASSERT_TRUE(finished.has_value()) << lhal::v2::error::toString(finished.error());
}

// ---------------------------------------------------------------------------
// Behaviour of the internal Access lock seam, the public
// `Accessor::beginAccess` / `endAccess`, and `ScopedAccess`.
// ---------------------------------------------------------------------------

namespace stage2 {

// `StubBus` is a minimal `IBus`. `transfer` records the arguments
// so tests can observe them, and writes one byte (`fake_rx_byte`)
// into the rx sink for `readRegister`-style tests. The lock owner
// is exposed through a getter so the test can observe lock / unlock
// directly.
class StubBus : public lhal::v2::i2c::IBus {
public:
    const lhal::v2::i2c::IBusConfig& getConfig(void) const override
    {
        return _config;
    }
    lhal::v2::result_t<void> transferBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2c::MasterAccessConfig>& context,
        const lhal::v2::i2c::TransferDesc& desc, lhal::v2::data::Source* tx, size_t tx_len, lhal::v2::data::Sink* rx,
        size_t rx_len) override
    {
        auto result = [&]() -> lhal::v2::result_t<void> {
            auto* owner     = &lhal::v2::bus::OperationSlot::contextOwner(context);
            const auto& cfg = context.config;
            ++transfer_count;
            last_cfg                        = cfg;
            last_desc                       = desc;
            last_tx_was_set                 = (tx != nullptr);
            last_rx_was_set                 = (rx != nullptr);
            last_owner_in_transaction       = false;
            last_owner_in_transaction_known = (owner != nullptr);
            if (owner != nullptr) {
                last_owner_in_transaction = static_cast<const lhal::v2::i2c::MasterAccessor*>(owner)->inAccess();
            }
            last_totals.clear();
            if (tx) {
                // Drain the tx source and stash the bytes into the observation buffer.
                size_t remaining = tx_len;
                while (!tx->eof() && remaining > 0) {
                    auto peeked = tx->peek(remaining);
                    if (!peeked.has_value() || peeked.value().size == 0) break;
                    auto span = peeked.value().first(remaining);
                    for (size_t i = 0; i < span.size && tx_recorded.size() < 32; ++i) {
                        tx_recorded.push_back(span.data[i]);
                    }
                    auto adv = tx->advance(span.size);
                    if (!adv.has_value()) break;
                    remaining -= span.size;
                    last_totals.tx += span.size;
                }
            }
            if (rx && rx_len > 0) {
                auto rsv = rx->reserve(rx_len);
                if (rsv.has_value() && rsv.value().size > 0) {
                    auto span = rsv.value().first(rx_len);
                    if (fake_rx.data != nullptr) span = span.first(fake_rx.size);
                    for (size_t i = 0; i < span.size; ++i) {
                        span.data[i] = fake_rx.data != nullptr ? fake_rx.data[i] : fake_rx_byte;
                    }
                    (void)rx->commit(span.size);
                    last_totals.rx += span.size;
                }
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
    lhal::v2::result_t<lhal::v2::bus::TransferTotals> waitTransferBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> lhal::v2::result_t<lhal::v2::bus::TransferTotals> {
            (void)context;
            auto totals = last_totals;
            last_totals.clear();
            return totals;
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    const lhal::v2::bus::IAccessor* lockOwner(void) const
    {
        return _lock_owner;
    }
    lhal::v2::result_t<void> testAcquire(lhal::v2::bus::IAccessor& owner,
                                         uint32_t timeout_ms = lhal::v2::types::TIMEOUT_FOREVER)
    {
        return acquireAccessLock(owner, timeout_ms);
    }
    lhal::v2::result_t<void> testRelease(lhal::v2::bus::IAccessor& owner)
    {
        return releaseAccessLock(owner);
    }
    size_t transfer_count = 0;
    lhal::v2::i2c::MasterAccessConfig last_cfg{};
    lhal::v2::i2c::TransferDesc last_desc;
    bool last_tx_was_set                 = false;
    bool last_rx_was_set                 = false;
    bool last_owner_in_transaction       = false;
    bool last_owner_in_transaction_known = false;
    lhal::v2::bus::TransferTotals last_totals;
    std::vector<uint8_t> tx_recorded;
    uint8_t fake_rx_byte = 0;
    lhal::v2::data::ConstDataSpan fake_rx{};
};

lhal::v2::i2c::MasterAccessConfig makeAcc(uint16_t addr)
{
    lhal::v2::i2c::MasterAccessConfig acc{};
    acc.address     = addr;
    acc.freq        = 100000;
    acc.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    return acc;
}

TEST(BusLock, LockSetsOwnerUnlockClears)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    EXPECT_EQ(bus.lockOwner(), nullptr);
    auto lk = bus.testAcquire(accessor);
    EXPECT_TRUE(lk.has_value());
    EXPECT_EQ(bus.lockOwner(), &accessor);

    auto ul = bus.testRelease(accessor);
    EXPECT_TRUE(ul.has_value());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(BusLock, SameTaskSecondLockIsRejected)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor a1{bus, acc_cfg};
    lhal::v2::i2c::MasterAccessor a2{bus, acc_cfg};

    ASSERT_TRUE(bus.testAcquire(a1).has_value());

    // A task cannot wait for the lock it already owns through another accessor.
    auto r = bus.testAcquire(a2, 10);
    EXPECT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.lockOwner(), &a1);  // The owner is unchanged.

    (void)bus.testRelease(a1);
}

TEST(BusLock, UnlockByWrongOwnerFails)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor a1{bus, acc_cfg};
    lhal::v2::i2c::MasterAccessor a2{bus, acc_cfg};

    ASSERT_TRUE(bus.testAcquire(a1).has_value());

    auto r = bus.testRelease(a2);
    EXPECT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.lockOwner(), &a1);  // The owner is unchanged.

    (void)bus.testRelease(a1);
}

TEST(AccessorAccess, BeginEndManageBusLock)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    EXPECT_FALSE(accessor.inAccess());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_EQ(bus.lockOwner(), &accessor);

    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(AccessorAccess, NestedBeginIsRejectedAndOneEndUnlocks)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto nested = accessor.beginAccess();
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_EQ(bus.lockOwner(), &accessor);

    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(AccessorAccess, EndAccessWithoutBeginFails)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.endAccess();
    EXPECT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultOperation(r), lhal::v2::error::error_t::INVALID_STATE);
}

TEST(AccessorAccess, TransfersInsideAccessKeepLockAndReturnPerIoTotals)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t tx[] = {0x12, 0x34};
    uint8_t rx[3]      = {};
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_EQ(bus.lockOwner(), &accessor);

    auto w = accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{tx, sizeof(tx)},
                               lhal::v2::data::DataSpan{});
    auto r = accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{},
                               lhal::v2::data::DataSpan{rx, sizeof(rx)});
    EXPECT_TRUE(lhal_test_support::resultCompleted(w));
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.transfer_count, 2u);
    EXPECT_EQ(bus.lockOwner(), &accessor);
    EXPECT_TRUE(accessor.inAccess());

    ASSERT_TRUE(lhal_test_support::resultCompleted(w));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultValuePointer(w)->tx, sizeof(tx));
    EXPECT_EQ(lhal_test_support::resultValuePointer(w)->rx, 0u);
    EXPECT_EQ(lhal_test_support::resultValuePointer(r)->tx, 0u);
    EXPECT_EQ(lhal_test_support::resultValuePointer(r)->rx, sizeof(rx));
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

// ---- Unbound construction + typed bind --------------------------------

TEST(AccessorBind, UnboundThenBindRunsNormally)
{
    StubBus bus;
    lhal::v2::i2c::MasterAccessor accessor{makeAcc(0x10)};  // unbound

    EXPECT_FALSE(accessor.isBound());
    ASSERT_TRUE(accessor.bind(bus).has_value());
    EXPECT_TRUE(accessor.isBound());

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(10)).has_value());
    EXPECT_EQ(bus.lockOwner(), &accessor);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(AccessorBind, RebindMovesToTheNewBus)
{
    StubBus bus_a;
    StubBus bus_b;
    lhal::v2::i2c::MasterAccessor accessor{makeAcc(0x10)};

    ASSERT_TRUE(accessor.bind(bus_a).has_value());
    ASSERT_TRUE(accessor.bind(bus_b).has_value());  // rebind outside a window is fine

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(10)).has_value());
    EXPECT_EQ(bus_b.lockOwner(), &accessor);
    EXPECT_EQ(bus_a.lockOwner(), nullptr);
    (void)accessor.endAccess();
}

TEST(AccessorBind, BindIsRejectedWhileAWindowIsOpen)
{
    StubBus bus_a;
    StubBus bus_b;
    lhal::v2::i2c::MasterAccessor accessor{bus_a, makeAcc(0x10)};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(10)).has_value());
    auto r = accessor.bind(bus_b);
    EXPECT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(bus_a.lockOwner(), &accessor);  // still on the original bus
    (void)accessor.endAccess();
}

// `EXPECT_DEATH` is only meaningful in debug builds (NDEBUG undefined),
// which is what the native test env runs; release builds return
// INVALID_ARGUMENT from the same gate instead.
TEST(AccessorBindDeathTest, UnboundWindowOpenAssertsInDebug)
{
    lhal::v2::i2c::MasterAccessor accessor{makeAcc(0x10)};  // never bound
    EXPECT_DEATH({ (void)accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(10)); }, "not bound to a bus");
}

TEST(ScopedAccess, AcquiresAndReleasesAtScopeExit)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    {
        lhal::v2::bus::ScopedAccess scope{accessor};
        EXPECT_TRUE(scope.has_value());
        EXPECT_EQ(bus.lockOwner(), &accessor);
        EXPECT_TRUE(accessor.inAccess());
    }
    EXPECT_EQ(bus.lockOwner(), nullptr);
    EXPECT_FALSE(accessor.inAccess());
}

TEST(ScopedAccess, FailureLeavesBusUnlocked)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor blocker{bus, acc_cfg};
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    ASSERT_TRUE(blocker.beginAccess(::lhal::v2::bus::WaitFor::ms(10)).has_value());

    {
        // Same-task ownership conflicts fail immediately, including through RAII.
        lhal::v2::bus::ScopedAccess scope{accessor, ::lhal::v2::bus::WaitFor::ms(10)};
        EXPECT_FALSE(scope.has_value());
        EXPECT_EQ(scope.error(), lhal::v2::error::error_t::INVALID_STATE);
        EXPECT_FALSE(accessor.inAccess());
    }
    // The blocker's lock must not be unlocked accidentally by the failed scope's dtor.
    EXPECT_EQ(bus.lockOwner(), &blocker);

    (void)blocker.endAccess();
}

TEST(AccessorCoreTransfer, RequiresOpenAccess)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    EXPECT_EQ(bus.lockOwner(), nullptr);
    auto r =
        accessor.transfer(lhal::v2::i2c::TransferDesc{}, lhal::v2::data::ConstDataSpan{}, lhal::v2::data::DataSpan{});
    EXPECT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultOperation(r), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.transfer_count, 0u);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(AccessorSugar, WriteLocksDuringCallAndReturnsTx)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t tx[] = {0x12, 0x34};
    EXPECT_EQ(bus.lockOwner(), nullptr);
    auto r = accessor.write(lhal::v2::data::ConstDataSpan{tx, sizeof(tx)});
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.transfer_count, 1u);
    EXPECT_TRUE(bus.last_owner_in_transaction_known);
    EXPECT_TRUE(bus.last_owner_in_transaction);
    EXPECT_FALSE(accessor.inAccess());
    EXPECT_EQ(bus.tx_recorded, (std::vector<uint8_t>{0x12, 0x34}));
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

TEST(AccessorSugar, ReadReturnsItsRxCount)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    uint8_t rx[3] = {};
    auto r        = accessor.read(lhal::v2::data::DataSpan{rx, sizeof(rx)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(r)), sizeof(rx));
    EXPECT_EQ(bus.transfer_count, 1u);
    EXPECT_TRUE(bus.last_owner_in_transaction_known);
    EXPECT_TRUE(bus.last_owner_in_transaction);
    EXPECT_FALSE(accessor.inAccess());
}

TEST(AccessorSugar, WriteInsideScopedAccessOnlyLocksOnce)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    {
        lhal::v2::bus::ScopedAccess scope{accessor};
        ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
        EXPECT_EQ(bus.lockOwner(), &accessor);

        // The sugar borrows the outer access and keeps the bus lock alive.
        const uint8_t tx1[] = {0x12};
        const uint8_t tx2[] = {0x34};
        auto r1             = accessor.write(lhal::v2::data::ConstDataSpan{tx1, sizeof(tx1)});
        auto r2             = accessor.write(lhal::v2::data::ConstDataSpan{tx2, sizeof(tx2)});
        EXPECT_TRUE(lhal_test_support::resultCompleted(r1));
        EXPECT_TRUE(lhal_test_support::resultCompleted(r2));
        EXPECT_EQ(bus.transfer_count, 2u);
        EXPECT_TRUE(bus.last_owner_in_transaction_known);
        EXPECT_TRUE(bus.last_owner_in_transaction);
        EXPECT_TRUE(accessor.inAccess());
        EXPECT_EQ(bus.lockOwner(), &accessor);  // Stays locked until the scope exits.
    }
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

}  // namespace stage2

// ---------------------------------------------------------------------------
// Behaviour of the `TransferDesc` convenience ctors,
// `writeRegister` / `readRegister`, and the `probe` sugar. We reuse
// `StubBus` from above, so the helpers live in their own namespace
// to avoid name collisions.
// ---------------------------------------------------------------------------

namespace stage3alpha {

using stage2::makeAcc;
using stage2::StubBus;

TEST(TransferDesc, CtorOneByteFromUint8)
{
    // The 1-argument ctor is template + SFINAE. `uint8_t` (sizeof = 1)
    // expands to a 1-byte prefix. Bare-literal construction
    // (`TransferDesc d{0xD0}`) is rejected by SFINAE because the
    // literal type is `int`.
    lhal::v2::i2c::TransferDesc d{uint8_t{0xD0}};
    EXPECT_EQ(d.prefix_len, 1);
    EXPECT_EQ(d.prefix[0], 0xD0);
}

TEST(TransferDesc, CtorTwoByteFromUint16IsBigEndian)
{
    // `uint16_t` (sizeof = 2) expands to a 2-byte big-endian (MSB first) prefix.
    lhal::v2::i2c::TransferDesc d{uint16_t{0x1234}};
    EXPECT_EQ(d.prefix_len, 2);
    EXPECT_EQ(d.prefix[0], 0x12);
    EXPECT_EQ(d.prefix[1], 0x34);
}

TEST(TransferDesc, CtorFourByteFromUint32IsBigEndian)
{
    // `uint32_t` (sizeof = 4) expands to a 4-byte big-endian (MSB first) prefix.
    lhal::v2::i2c::TransferDesc d{uint32_t{0xDEADBEEF}};
    EXPECT_EQ(d.prefix_len, 4);
    EXPECT_EQ(d.prefix[0], 0xDE);
    EXPECT_EQ(d.prefix[1], 0xAD);
    EXPECT_EQ(d.prefix[2], 0xBE);
    EXPECT_EQ(d.prefix[3], 0xEF);
}

TEST(TransferDesc, CtorTwoByteFromExplicitBytes)
{
    // The 2-argument ctor takes two `uint8_t`s for byte-by-byte
    // construction (for example, when the caller wants
    // little-endian on the wire). This is a separate use case from
    // the template 1-argument ctor.
    lhal::v2::i2c::TransferDesc d{uint8_t{0xAA}, uint8_t{0xBB}};
    EXPECT_EQ(d.prefix_len, 2);
    EXPECT_EQ(d.prefix[0], 0xAA);
    EXPECT_EQ(d.prefix[1], 0xBB);
}

TEST(TransferDesc, CtorFourByteFromExplicitBytes)
{
    lhal::v2::i2c::TransferDesc d{uint8_t{0x01}, uint8_t{0x02}, uint8_t{0x03}, uint8_t{0x04}};
    EXPECT_EQ(d.prefix_len, 4);
    EXPECT_EQ(d.prefix[0], 0x01);
    EXPECT_EQ(d.prefix[3], 0x04);
}

TEST(TransferDesc, DefaultCtorIsEmpty)
{
    lhal::v2::i2c::TransferDesc d;
    EXPECT_EQ(d.prefix_len, 0);
}

TEST(AccessorRegister, WriteRegisterSendsPrefixAndValue)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    // The accessor config determines the register address width.
    static constexpr uint8_t REG_CTRL = 0xF4;
    static constexpr uint8_t VAL_MODE = 0x27;

    auto r = accessor.writeRegister8(REG_CTRL, VAL_MODE);
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 1);
    EXPECT_EQ(bus.last_desc.prefix[0], REG_CTRL);
    EXPECT_TRUE(bus.last_tx_was_set);
    EXPECT_FALSE(bus.last_rx_was_set);
    ASSERT_EQ(bus.tx_recorded.size(), 1u);
    EXPECT_EQ(bus.tx_recorded[0], VAL_MODE);
}

TEST(AccessorRegister, NamedWritesCheckRangeBeforeTransferAndEncodeByteOrder)
{
    namespace v2 = lhal::v2;
    StubBus bus;
    auto cfg = makeAcc(0x10).setRegisterAddressBytes(2).setLockWait(v2::bus::WaitFor::ms(50));
    v2::i2c::MasterAccessor accessor{bus, cfg};

    for (auto rejected : {accessor.writeRegister8(0x1234, 0x1234), accessor.writeRegister8(0x1234, -1),
                          accessor.writeRegister8(0x1234, 0x100u), accessor.writeRegister16BE(0x1234, 0x10000),
                          accessor.writeRegister32LE(0x1234, -1)}) {
        ASSERT_FALSE(rejected.has_value());
        EXPECT_EQ(rejected.error(), v2::error::error_t::INVALID_ARGUMENT);
    }
    EXPECT_EQ(bus.transfer_count, 0u);

    const auto check = [&](auto result, std::initializer_list<uint8_t> encoded) {
        ASSERT_TRUE(result.has_value()) << v2::error::toString(result.error());
        EXPECT_EQ(*result, encoded.size());
        EXPECT_EQ(bus.tx_recorded, std::vector<uint8_t>(encoded));
        EXPECT_EQ(bus.last_desc.prefix_len, 2);
        EXPECT_EQ(bus.last_desc.prefix[0], 0x12);
        EXPECT_EQ(bus.last_desc.prefix[1], 0x34);
        bus.tx_recorded.clear();
    };
    check(accessor.writeRegister8(0x1234, 0x1C), {0x1C});
    check(accessor.writeRegister8(0x1234, 0x1Cu), {0x1C});
    const unsigned int status = 0x1255u;
    check(accessor.writeRegister8(0x1234, status & 0xFF), {0x55});
    check(accessor.writeRegister8(0x1234, 'M'), {static_cast<uint8_t>('M')});
    check(accessor.writeRegister(0x1234, v2::data::ConstDataSpan{}), {});
    const uint8_t byte = 0xE9;
    check(accessor.writeRegister8(0x1234, byte), {0xE9});
    check(accessor.writeRegister16BE(0x1234, 0xABCD), {0xAB, 0xCD});
    check(accessor.writeRegister16LE(0x1234, uint16_t{0xABCD}), {0xCD, 0xAB});
    check(accessor.writeRegister32BE(0x1234, uint32_t{0xFEDCBA98}), {0xFE, 0xDC, 0xBA, 0x98});
    check(accessor.writeRegister32LE(0x1234, uint32_t{0xFEDCBA98}), {0x98, 0xBA, 0xDC, 0xFE});
    check(accessor.writeRegister32BE(0x1234, 3000000000U), {0xB2, 0xD0, 0x5E, 0x00});
}

TEST(AccessorRegister, NamedReadsDecodeByteOrderAndRejectShortValues)
{
    namespace v2 = lhal::v2;
    StubBus bus;
    const uint8_t bytes[] = {0xFE, 0xDC, 0xBA, 0x98};
    bus.fake_rx           = {bytes, sizeof(bytes)};
    auto cfg              = makeAcc(0x10).setLockWait(v2::bus::WaitFor::ms(50));
    v2::i2c::MasterAccessor accessor{bus, cfg};
    const auto check = [&](auto result, auto expected) {
        static_assert(std::is_same_v<std::decay_t<decltype(*result)>, decltype(expected)>);
        ASSERT_TRUE(result.has_value()) << v2::error::toString(result.error());
        EXPECT_EQ(*result, expected);
    };
    check(accessor.readRegister8(0x12), uint8_t{0xFE});
    check(accessor.readRegister16BE(0x12), uint16_t{0xFEDC});
    check(accessor.readRegister16LE(0x12), uint16_t{0xDCFE});
    check(accessor.readRegister32BE(0x12), uint32_t{0xFEDCBA98});
    check(accessor.readRegister32LE(0x12), uint32_t{0x98BADCFE});
    bus.fake_rx         = {bytes, 1};
    const auto rejected = accessor.readRegister16BE(0x12);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), v2::error::error_t::IO_ERROR);
}

TEST(AccessorRegister, ReadRegisterReturnsSinkContents)
{
    StubBus bus;
    bus.fake_rx_byte = 0x60;  // BME280 chip id
    auto acc_cfg     = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG_ID = 0xD0;
    auto r                          = accessor.readRegister8(REG_ID);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(r)), 0x60);
    EXPECT_EQ(bus.last_desc.prefix_len, 1);
    EXPECT_EQ(bus.last_desc.prefix[0], REG_ID);
    EXPECT_FALSE(bus.last_tx_was_set);
    EXPECT_TRUE(bus.last_rx_was_set);
}

TEST(AccessorRegister, ReadRegisterSpanFillsSink)
{
    StubBus bus;
    bus.fake_rx_byte = 0xAB;
    auto acc_cfg     = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG_DATA = 0xF7;
    uint8_t buf[4]                    = {0, 0, 0, 0};
    auto r                            = accessor.readRegister(REG_DATA, lhal::v2::data::DataSpan{buf, sizeof(buf)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    for (auto b : buf) {
        EXPECT_EQ(b, 0xAB);
    }
}

TEST(AccessorRegister, LiteralReadRegisterUsesOneByteByDefault)
{
    StubBus bus;
    bus.fake_rx_byte = 0x60;
    auto acc_cfg     = makeAcc(0x76);
    // The default register_address_bytes value is 0, which falls back
    // to the historical 1-byte register address behavior.
    EXPECT_EQ(acc_cfg.register_address_bytes, 0);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.readRegister8(0xD0);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(r)), 0x60);
    EXPECT_EQ(bus.last_desc.prefix_len, 1);
    EXPECT_EQ(bus.last_desc.prefix[0], 0xD0);
}

TEST(AccessorRegister, LiteralWriteRegisterUsesConfiguredTwoByteAddress)
{
    StubBus bus;
    auto acc_cfg                       = makeAcc(0x50);
    acc_cfg.register_address_bytes     = 2;
    static constexpr uint8_t VAL_WRITE = 0xA5;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.writeRegister8(0x1234, VAL_WRITE);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0x12);
    EXPECT_EQ(bus.last_desc.prefix[1], 0x34);
    ASSERT_EQ(bus.tx_recorded.size(), 1u);
    EXPECT_EQ(bus.tx_recorded[0], VAL_WRITE);
}

TEST(AccessorRegister, LiteralReadRegisterRejectsValueTooLargeForConfiguredWidth)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.readRegister8(0x1234);
    ASSERT_FALSE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(lhal_test_support::resultError(r), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

// 2-byte register addresses (think large-capacity devices such as
// EEPROMs). Verifies that the wire convention stays big-endian
// (MSB first).
TEST(AccessorRegister, WriteRegisterUsesBigEndianTwoByteAddress)
{
    StubBus bus;
    auto acc_cfg                   = makeAcc(0x50);  // Imaginary EEPROM target at 0x50.
    acc_cfg.register_address_bytes = 2;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint16_t REG_PAGE = 0x1234;
    static constexpr uint8_t VAL       = 0xAB;

    auto r = accessor.writeRegister8(REG_PAGE, VAL);
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0x12);  // MSB first
    EXPECT_EQ(bus.last_desc.prefix[1], 0x34);
    ASSERT_EQ(bus.tx_recorded.size(), 1u);
    EXPECT_EQ(bus.tx_recorded[0], VAL);
}

TEST(AccessorRegister, ReadRegisterUsesBigEndianTwoByteAddress)
{
    StubBus bus;
    bus.fake_rx_byte               = 0x5A;
    auto acc_cfg                   = makeAcc(0x50);
    acc_cfg.register_address_bytes = 2;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint16_t REG_PAGE = 0xABCD;
    auto r                             = accessor.readRegister8(REG_PAGE);
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(r)), 0x5A);
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0xAB);  // MSB first
    EXPECT_EQ(bus.last_desc.prefix[1], 0xCD);
}

TEST(AccessorRegister, ReadRegister16SpanFillsSink)
{
    StubBus bus;
    bus.fake_rx_byte               = 0xEE;
    auto acc_cfg                   = makeAcc(0x50);
    acc_cfg.register_address_bytes = 2;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint16_t REG_PAGE = 0x0100;
    uint8_t buf[3]                     = {};
    auto r                             = accessor.readRegister(REG_PAGE, lhal::v2::data::DataSpan{buf, sizeof(buf)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0x01);
    EXPECT_EQ(bus.last_desc.prefix[1], 0x00);
    for (auto b : buf) {
        EXPECT_EQ(b, 0xEE);
    }
}

TEST(AccessorProbe, ProbeSendsEmptyTransfer)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    auto r = accessor.probe();
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 0);
    EXPECT_FALSE(bus.last_tx_was_set);
    EXPECT_FALSE(bus.last_rx_was_set);
    EXPECT_EQ(bus.transfer_count, 1u);
}

}  // namespace stage3alpha

// ---------------------------------------------------------------------------
// Raw `uint8_t* + size_t` overloads. They sit alongside the
// existing span overloads and forward straight to them; the wire
// behaviour is identical because both routes feed the same
// `MemorySource` / `MemorySink`.
// ---------------------------------------------------------------------------

namespace spec_polish_a3 {

using stage2::makeAcc;
using stage2::StubBus;

TEST(AccessorRaw, WriteRawSendsTxBytes)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
    auto r                  = accessor.write(payload, sizeof(payload));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 0);
    EXPECT_TRUE(bus.last_tx_was_set);
    EXPECT_FALSE(bus.last_rx_was_set);
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    for (size_t i = 0; i < sizeof(payload); ++i) {
        EXPECT_EQ(bus.tx_recorded[i], payload[i]);
    }
}

TEST(AccessorRaw, ReadRawFillsBuffer)
{
    StubBus bus;
    bus.fake_rx_byte = 0x5A;
    auto acc_cfg     = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    uint8_t buf[5] = {0, 0, 0, 0, 0};
    auto r         = accessor.read(buf, sizeof(buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 0);
    EXPECT_FALSE(bus.last_tx_was_set);
    EXPECT_TRUE(bus.last_rx_was_set);
    for (auto b : buf) {
        EXPECT_EQ(b, 0x5A);
    }
}

TEST(AccessorRaw, WriteRegisterRawSendsPrefixAndValues)
{
    StubBus bus;
    auto acc_cfg = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG_DATA = 0xF7;
    const uint8_t payload[]           = {0x10, 0x20, 0x30};
    auto r                            = accessor.writeRegister(REG_DATA, payload, sizeof(payload));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 1);
    EXPECT_EQ(bus.last_desc.prefix[0], REG_DATA);
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    for (size_t i = 0; i < sizeof(payload); ++i) {
        EXPECT_EQ(bus.tx_recorded[i], payload[i]);
    }
}

TEST(AccessorRaw, ReadRegisterRawFillsBuffer)
{
    StubBus bus;
    bus.fake_rx_byte = 0xC3;
    auto acc_cfg     = makeAcc(0x76);
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint8_t REG_DATA = 0xF7;
    uint8_t buf[6]                    = {};
    auto r                            = accessor.readRegister(REG_DATA, buf, sizeof(buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 1);
    EXPECT_EQ(bus.last_desc.prefix[0], REG_DATA);
    for (auto b : buf) {
        EXPECT_EQ(b, 0xC3);
    }
}

// Confirm the raw overload preserves the big-endian wire convention for 2-byte register addresses too.
TEST(AccessorRaw, WriteRegister16RawIsBigEndian)
{
    StubBus bus;
    auto acc_cfg                   = makeAcc(0x50);  // Imaginary EEPROM target.
    acc_cfg.register_address_bytes = 2;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint16_t REG_PAGE = 0xABCD;
    const uint8_t payload[]            = {0x11, 0x22};
    auto r                             = accessor.writeRegister(REG_PAGE, payload, sizeof(payload));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0xAB);  // MSB first
    EXPECT_EQ(bus.last_desc.prefix[1], 0xCD);
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.tx_recorded[0], 0x11);
    EXPECT_EQ(bus.tx_recorded[1], 0x22);
}

TEST(AccessorRaw, ReadRegister16RawIsBigEndian)
{
    StubBus bus;
    bus.fake_rx_byte               = 0x77;
    auto acc_cfg                   = makeAcc(0x50);
    acc_cfg.register_address_bytes = 2;
    lhal::v2::i2c::MasterAccessor accessor{bus, acc_cfg};

    static constexpr uint16_t REG_PAGE = 0x0100;
    uint8_t buf[3]                     = {};
    auto r                             = accessor.readRegister(REG_PAGE, buf, sizeof(buf));
    ASSERT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.last_desc.prefix_len, 2);
    EXPECT_EQ(bus.last_desc.prefix[0], 0x01);
    EXPECT_EQ(bus.last_desc.prefix[1], 0x00);
    for (auto b : buf) {
        EXPECT_EQ(b, 0x77);
    }
}

// Side-by-side check that the raw and span overloads agree on the
// wire (regression guard: both routes must reach the same internal
// transfer target).
TEST(AccessorRaw, RawAndSpanOverloadsAreEquivalentForWriteRegister)
{
    static constexpr uint8_t REG = 0xF4;
    const uint8_t payload[]      = {0x55, 0xAA};

    // raw overload
    StubBus bus_raw;
    {
        auto acc_cfg = makeAcc(0x10);
        lhal::v2::i2c::MasterAccessor accessor{bus_raw, acc_cfg};
        ASSERT_TRUE(accessor.writeRegister(REG, payload, sizeof(payload)).has_value());
    }

    // Span overload
    StubBus bus_span;
    {
        auto acc_cfg = makeAcc(0x10);
        lhal::v2::i2c::MasterAccessor accessor{bus_span, acc_cfg};
        ASSERT_TRUE(accessor.writeRegister(REG, lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}).has_value());
    }

    EXPECT_EQ(bus_raw.last_desc.prefix_len, bus_span.last_desc.prefix_len);
    EXPECT_EQ(bus_raw.last_desc.prefix[0], bus_span.last_desc.prefix[0]);
    EXPECT_EQ(bus_raw.tx_recorded, bus_span.tx_recorded);
}

}  // namespace spec_polish_a3

// ---------------------------------------------------------------------------
// `IBusConfig` exposes a single gpio_number_t path: `pin_scl` /
// `pin_sda` default to `-1`. Callers fill in gpio_number values via
// the 2-argument ctor or field assignment, and `init()` resolves a
// `Pin` from `lhal::v2::Lovyan_Hal.Gpio.tryGetPin(num)` through the
// singleton `GPIOGroup`. Coverage axes:
//   1. Both pins default to -1.
//   2. Calling `init` while pins are -1 returns INVALID_ARGUMENT.
//   3. The 2-argument ctor stores the gpio_numbers into
//      `pin_scl` / `pin_sda`.
//   4. Registering a `RecordingGPIO` into `Lovyan_Hal.Gpio` at a chosen
//      slot makes expander-style targets share the same global
//      gpio_number_t path through the singleton `GPIOGroup`.
// ---------------------------------------------------------------------------

namespace spec_polish_a1 {

TEST(IBusConfig, DefaultCtorLeavesPinsInvalid)
{
    lhal::v2::i2c::BusConfig cfg;
    EXPECT_LT(cfg.pin_scl, 0);
    EXPECT_LT(cfg.pin_sda, 0);
}

TEST(IBusConfig, SoftwareVariantRejectsInvalidPins)
{
    lhal::v2::i2c::BusConfig cfg;
    // `pin_scl` / `pin_sda` keep their default value (-1).

    lhal::v2::i2c::Bus_software bus;
    auto err = bus.init(cfg);
    ASSERT_FALSE(err.has_value());
    EXPECT_EQ(err.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(IBusConfig, FieldAssignedGpioNumbersResolveViaGPIOGroup)
{
    // Field-assigned gpio_numbers land in `pin_scl` / `pin_sda`.
    // `init()` calls `lhal::v2::Lovyan_Hal.Gpio.tryGetPin(num)`, which
    // resolves to a `stub::Port` Pin in the native build via
    // `Lovyan_Hal.Gpio` -> `stub::GPIO`.
    auto cfg = makeSoftwareBusConfig(/*scl=*/21, /*sda=*/22);
    EXPECT_EQ(cfg.pin_scl, 21);
    EXPECT_EQ(cfg.pin_sda, 22);

    lhal::v2::i2c::Bus_software bus;
    auto err = bus.init(cfg);
    EXPECT_TRUE(err.has_value());
    ASSERT_TRUE(bus.close().has_value());
    ASSERT_TRUE(bus.init(cfg).has_value());
    ASSERT_TRUE(bus.close().has_value());
}

TEST(IBusConfig, SoftwareVariantAcceptsRecordingGPIOViaGPIOGroup)
{
    // The expander-style path (driving SCL / SDA from a Port that
    // lives outside the variant) is reached by registering a
    // `RecordingGPIO` into the singleton `Lovyan_Hal.Gpio` at a chosen
    // slot. Resolution then funnels through the same single
    // gpio_number path — this is the supported escape hatch after
    // Pin value-type direct assignment was retired.
    RecordingPort scl_port;
    RecordingPort sda_port;
    ScopedRecordingGPIO rec{scl_port, sda_port};

    auto cfg = makeSoftwareBusConfig(rec.scl(), rec.sda());

    lhal::v2::i2c::Bus_software bus;
    auto err = bus.init(cfg);
    EXPECT_TRUE(err.has_value());
    (void)bus.close();
}

}  // namespace spec_polish_a1

// ---------------------------------------------------------------------------
// `setConfig` (replace an accessor's cfg) and `IBus::probe(addr)`
// (the accessor-less probe sugar). Reuses `StubBus` from earlier.
// ---------------------------------------------------------------------------

namespace spec_polish_a2 {

using stage2::makeAcc;
using stage2::StubBus;

TEST(AccessorSetConfig, ReplacesConfigOutsideAccess)
{
    StubBus bus;
    auto cfg1 = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, cfg1};

    auto cfg2 = makeAcc(0x20);
    auto r    = accessor.setConfig(cfg2);
    EXPECT_TRUE(r.has_value());

    // The next transfer must observe the new cfg (`probe` internally
    // follows `accessor.transfer` -> `bus.transfer`).
    (void)accessor.probe();
    EXPECT_EQ(bus.last_cfg.address, 0x20);
}

TEST(AccessorSetConfig, RejectsWhenInAccess)
{
    StubBus bus;
    auto cfg1 = makeAcc(0x10);
    lhal::v2::i2c::MasterAccessor accessor{bus, cfg1};

    auto ba = accessor.beginAccess();
    ASSERT_TRUE(ba.has_value());

    auto cfg2 = makeAcc(0x20);
    auto r    = accessor.setConfig(cfg2);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), lhal::v2::error::error_t::INVALID_STATE);

    // After `endAccess`, the transfer should still see the old cfg
    // (the rejected `setConfig` must leave the config untouched).
    (void)accessor.endAccess();
    (void)accessor.probe();
    EXPECT_EQ(bus.last_cfg.address, 0x10);
}

TEST(BusProbe, SendsEmptyTransferWithGivenAddress)
{
    StubBus bus;
    auto r = bus.probe(0x42, ::lhal::v2::bus::WaitFor::ms(50));
    EXPECT_TRUE(lhal_test_support::resultCompleted(r));
    EXPECT_EQ(bus.transfer_count, 1u);
    EXPECT_EQ(bus.last_desc.prefix_len, 0);
    EXPECT_FALSE(bus.last_tx_was_set);
    EXPECT_FALSE(bus.last_rx_was_set);
    EXPECT_EQ(bus.last_cfg.address, 0x42);
}

TEST(BusProbe, UsesDefaultFreqAndShortTimeout)
{
    StubBus bus;
    (void)bus.probe(0x42, ::lhal::v2::bus::WaitFor::ms(50));
    // The argument limits acquisition; line-stall handling is backend-specific.
    EXPECT_EQ(bus.last_cfg.freq, 100000u);
    EXPECT_EQ(bus.last_cfg.lock_wait.microseconds(), 50000u);
}

TEST(BusProbe, AcceptsCustomFreqAndTimeout)
{
    StubBus bus;
    (void)bus.probe(0x42, ::lhal::v2::bus::WaitFor::ms(200), 400000);
    EXPECT_EQ(bus.last_cfg.freq, 400000u);
    EXPECT_EQ(bus.last_cfg.lock_wait.microseconds(), 200000u);
}

TEST(BusProbe, ReleasesLockAfterCall)
{
    // `probe(addr)` internally builds a stack-local sentinel
    // accessor and walks `beginAccess` -> `transfer` -> `endAccess`.
    // By the time `probe` returns, `bus.lockOwner()` must be
    // `nullptr` (the sentinel's dtor has released the lock); if this
    // breaks, every subsequent caller times out.
    StubBus bus;
    (void)bus.probe(0x42, ::lhal::v2::bus::WaitFor::ms(50));
    EXPECT_EQ(bus.lockOwner(), nullptr);
}

}  // namespace spec_polish_a2

// ---------------------------------------------------------------------------
// Pin setters can build configurations at compile time.
namespace config_setters {
namespace i2c   = lhal::v2::i2c;
namespace types = lhal::v2::types;

static_assert(!std::is_constructible_v<i2c::IBusConfig, int, int>);

TEST(IBusConfig, PinSettersCanChainInEitherOrder)
{
    constexpr i2c::IBusConfig a = i2c::IBusConfig{}.setPinScl(22).setPinSda(21);
    constexpr i2c::IBusConfig b = i2c::IBusConfig{}.setPinSda(21).setPinScl(22);
    EXPECT_EQ(a.pin_scl, 22);
    EXPECT_EQ(a.pin_sda, 21);
    EXPECT_EQ(b.pin_scl, 22);
    EXPECT_EQ(b.pin_sda, 21);
}

TEST(IBusConfig, PinSettersKeepTheBusKind)
{
    constexpr i2c::IBusConfig cfg = i2c::IBusConfig{}.setPinScl(22).setPinSda(21);
    EXPECT_EQ(cfg.getBusKind(), types::bus_kind_t::I2C);
}

TEST(IBusConfig, SetterConfiguredPortableConfigInitsTheBus)
{
    i2c::BusConfig cfg = i2c::BusConfig{}.setPinScl(21).setPinSda(22);
    EXPECT_EQ(cfg.pin_scl, 21);
    EXPECT_EQ(cfg.pin_sda, 22);

    i2c::Bus_software bus;
    auto err = bus.init(cfg);
    EXPECT_TRUE(err.has_value());
    (void)bus.close();
}

}  // namespace config_setters

// ===========================================================================
// SlaveRegMapAccessor Access lifecycle on the software backend
// ===========================================================================
namespace regmap_access {

TEST(SlaveRegMapAccessorAccess, SoftwareCapabilitiesDoNotDeclareRxBackPressure)
{
    lhal::v2::i2c::SlaveBus_software bus;
    auto caps = bus.capabilities();
    EXPECT_FALSE(caps.supports(lhal::v2::bus::BusFeature::SlaveRxBackPressure))
        << "software drops backlog overflow (64B ring) and must not claim back-pressure";
    EXPECT_FALSE(caps.supports(lhal::v2::bus::BusFeature::IsrRegMap));
}

// A backend without the ISR fast path must FAIL the regmap Access instead of
// silently degrading: there is no task-context give-way surface to fall back
// to, so an armed-but-unanswered slave would otherwise be the failure mode.
TEST(SlaveRegMapAccessorAccess, BeginAccessWithoutFastPathFailsInsteadOfSilentFallback)
{
    lhal::v2::i2c::SlaveBus_software bus;
    uint8_t regs[16] = {};
    lhal::v2::i2c::SlaveRegMapAccessor rm{bus, lhal::v2::data::DataSpan{regs, sizeof(regs)}};
    auto begun = rm.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::UNSUPPORTED);
    EXPECT_FALSE(rm.isListening());
}

}  // namespace regmap_access

// ===========================================================================
// i2c::Bus runtime facade
//
// `i2c::Bus` is now a runtime facade that owns the lock + accessor binding and
// delegates transfer to the provider backend selected by portable `init()`.
// Driving the facade through the normal accessor path over the virtual
// open-drain bus proves that init() created the software backend, the accessor
// locked the FACADE, and transfer was delegated to the backend's wire.
// ===========================================================================

TEST(I2cBusFacade, DelegatesAccessorTransferToBackend)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus facade;  // the runtime facade, not Bus_software directly
    ASSERT_TRUE(facade.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    // getConfig is served from the facade's own cached config.
    EXPECT_EQ(facade.getConfig().pin_scl, gpio.scl());
    EXPECT_EQ(facade.getConfig().pin_sda, gpio.sda());

    lhal::v2::i2c::MasterAccessConfig acc_cfg{};
    acc_cfg.address     = 0x42;
    acc_cfg.freq        = 100000;
    acc_cfg.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);

    // Accessor binds to the FACADE; the transaction locks the facade and
    // transfer delegates to the backend.
    lhal::v2::i2c::MasterAccessor dev{facade, acc_cfg};
    const uint8_t tx_bytes[] = {0x12, 0x34};
    ASSERT_TRUE(dev.beginAccess().has_value());
    auto transfer = dev.transfer(lhal::v2::i2c::TransferDesc{uint8_t{0xAB}},
                                 lhal::v2::data::ConstDataSpan{tx_bytes, sizeof(tx_bytes)}, lhal::v2::data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transfer));
    EXPECT_EQ(lhal_test_support::resultValuePointer(transfer)->tx, sizeof(tx_bytes));
    EXPECT_EQ(lhal_test_support::resultValuePointer(transfer)->rx, 0u);
    ASSERT_TRUE(dev.endAccess().has_value());

    // The slave received prefix + payload -> the wire was driven through the
    // delegated backend (the queued RX drain observes the same bytes).
    uint8_t rx[3] = {};
    auto read     = slave.accessor().read(lhal::v2::data::DataSpan{rx, sizeof(rx)});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(read.value(), sizeof(rx));
    EXPECT_EQ(rx[0], 0xAB);
    EXPECT_EQ(rx[1], 0x12);
    EXPECT_EQ(rx[2], 0x34);
}

TEST(I2cBusFacade, ProbeRoutesThroughFacade)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus facade;
    ASSERT_TRUE(facade.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());

    // probe() is inherited from i2c::IBus: it builds a stack accessor bound to
    // the facade, so it goes through the facade's lock + delegated transfer.
    EXPECT_TRUE(facade.probe(0x42, ::lhal::v2::bus::WaitFor::ms(50)).has_value());   // slave ACKs
    EXPECT_FALSE(facade.probe(0x21, ::lhal::v2::bus::WaitFor::ms(50)).has_value());  // no device -> NACK
}

TEST(I2cBusFacade, RepeatedCloseReportsClosedWithoutRepeatingTeardown)
{
    using namespace service_proto;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    SlaveEndpoint slave{lines, 0x42};
    EXPECT_SERVICE_OK(runner.add(slave.service()));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};

    lhal::v2::i2c::Bus facade;
    ASSERT_TRUE(facade.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    EXPECT_TRUE(facade.close().has_value());
    auto repeated = facade.close();
    ASSERT_FALSE(repeated.has_value());
    EXPECT_EQ(repeated.error(), lhal::v2::error::error_t::CLOSED);
    // dtor runs here with a null backend -> safe.
}

template <size_t TxBytes, size_t RxBytes, size_t TxFrames, size_t RxFrames, size_t Segments>
class QueuedSoftwareSlaveEndpoint {
public:
    QueuedSoftwareSlaveEndpoint(lhal::v2::i2c::SlaveLineDriver& lines, uint8_t address,
                                const lhal::v2::i2c::SlaveAccessConfig& access_config = {})
        : accessor{bus, queues.tx(), queues.rx(), segment_storage.storage(), access_config}
    {
        lhal::v2::i2c::SlaveBusConfig config;
        config.address   = address;
        auto initialized = bus.init(lines, config);
        assert(initialized.has_value() && "queued software slave init failed");
        (void)initialized;
    }

    lhal::v2::i2c::SlaveBus_software bus;
    lhal::v2::slave::StaticSlaveQueueStorage<TxBytes, RxBytes, TxFrames, RxFrames> queues;
    lhal::v2::i2c::StaticI2cSegmentStorage<Segments> segment_storage;
    lhal::v2::i2c::SlaveAccessor accessor;
};

class AtomicIdleSlaveLines : public lhal::v2::i2c::SlaveLineDriver {
public:
    bool readScl() const override
    {
        return true;
    }
    bool readSda() const override
    {
        return true;
    }
    void pullSdaLow(bool pull_low) override
    {
        sda_low.store(pull_low, std::memory_order_relaxed);
    }
    void pullSclLow(bool pull_low) override
    {
        scl_low.store(pull_low, std::memory_order_relaxed);
    }

    std::atomic<bool> sda_low{false};
    std::atomic<bool> scl_low{false};
};

TEST(QueuedSoftwareI2cSlave, WireAcceptanceIsScopedToAccess)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    QueuedSoftwareSlaveEndpoint<2, 2, 0, 1, 1> slave{lines, 0x42};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    lines.setRunner(&runner);

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};
    v2::i2c::Bus_software master_bus;
    ASSERT_TRUE(master_bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    v2::i2c::MasterAccessConfig master_config{};
    master_config.address     = 0x42;
    master_config.freq        = 100000;
    master_config.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    v2::i2c::MasterAccessor master{master_bus, master_config};

    EXPECT_FALSE(master.probe().has_value());
    ASSERT_TRUE(slave.accessor.startListening().has_value());
    EXPECT_TRUE(master.probe().has_value());
    ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_FALSE(master.probe().has_value());
}

TEST(QueuedSoftwareI2cSlave, LifecycleIsSerializedAgainstAutoRunPoll)
{
    using namespace service_proto;

    AtomicIdleSlaveLines lines;
    ServiceRunner runner;
    QueuedSoftwareSlaveEndpoint<2, 2, 0, 1, 1> slave{lines, 0x42};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    ASSERT_SERVICE_OK(runner.startAutoRun());
    for (size_t i = 0; i < 100; ++i) {
        ASSERT_TRUE(slave.accessor.startListening().has_value());
        ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    }
    EXPECT_SERVICE_OK(runner.stopAutoRun());
    EXPECT_FALSE(lines.sda_low.load(std::memory_order_relaxed));
    EXPECT_FALSE(lines.scl_low.load(std::memory_order_relaxed));
}

TEST(QueuedSoftwareI2cSlave, ExactWriteRestartReadFramePersistsAfterEnd)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    v2::i2c::SlaveAccessConfig slave_config;
    slave_config.rx_mode = v2::slave::QueueMode::Frame;
    QueuedSoftwareSlaveEndpoint<8, 8, 0, 2, 4> slave{lines, 0x42, slave_config};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    lines.setRunner(&runner);
    ASSERT_TRUE(slave.accessor.startListening().has_value());
    const uint8_t reply[] = {0xDE, 0xAD};
    ASSERT_TRUE(slave.accessor.write({reply, sizeof(reply)}).has_value());

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};
    v2::i2c::Bus_software master_bus;
    ASSERT_TRUE(master_bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    v2::i2c::MasterAccessConfig master_config{};
    master_config.address     = 0x42;
    master_config.freq        = 100000;
    master_config.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    master_config.use_restart = true;
    v2::i2c::MasterAccessor master{master_bus, master_config};
    uint8_t received[2] = {};
    ASSERT_TRUE(master.beginAccess().has_value());
    auto transfer = master.transfer(v2::i2c::TransferDesc{uint8_t{0x10}}, {}, {received, sizeof(received)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transfer))
        << v2::error::toString(lhal_test_support::resultError(transfer));
    EXPECT_EQ(received[0], 0xDE);
    EXPECT_EQ(received[1], 0xAD);
    ASSERT_TRUE(master.endAccess().has_value());
    ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());

    auto frame = slave.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << v2::error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.wire_bytes, 3u);
    EXPECT_EQ(frame->frame.metadata.stored_bytes, 1u);
    EXPECT_EQ(frame->frame.metadata.segment_count, 2u);
    ASSERT_EQ(frame->segments.first.size + frame->segments.second.size, 2u);
    const auto& write_segment = frame->segments.first.data[0];
    const auto& read_segment  = frame->segments.first.data[1];
    EXPECT_EQ(write_segment.offset, 0u);
    EXPECT_EQ(write_segment.length, 1u);
    EXPECT_EQ(write_segment.direction, v2::i2c::I2cFrameDirection::Write);
    EXPECT_EQ(read_segment.offset, 1u);
    EXPECT_EQ(read_segment.length, 2u);
    EXPECT_EQ(read_segment.direction, v2::i2c::I2cFrameDirection::Read);
    EXPECT_TRUE(v2::i2c::any(read_segment.flags & v2::i2c::I2cSegmentFlags::RepeatedStart));
    ASSERT_TRUE(slave.accessor.rxFrames().popFrame().has_value());

    auto stopped_probe = master.probe();
    EXPECT_FALSE(lhal_test_support::resultCompleted(stopped_probe));
}

TEST(QueuedSoftwareI2cSlave, FrameOverflowPreservesPrefixAndExactWireLength)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    v2::i2c::SlaveAccessConfig slave_config;
    slave_config.rx_mode = v2::slave::QueueMode::Frame;
    QueuedSoftwareSlaveEndpoint<1, 1, 0, 1, 1> slave{lines, 0x42, slave_config};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    lines.setRunner(&runner);
    ASSERT_TRUE(slave.accessor.startListening().has_value());

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};
    v2::i2c::Bus_software master_bus;
    ASSERT_TRUE(master_bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    v2::i2c::MasterAccessConfig master_config{};
    master_config.address     = 0x42;
    master_config.freq        = 100000;
    master_config.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    v2::i2c::MasterAccessor master{master_bus, master_config};
    const uint8_t tail[] = {0xA1, 0xA2};
    ASSERT_TRUE(master.beginAccess().has_value());
    auto transfer = master.transfer(v2::i2c::TransferDesc{uint8_t{0xA0}}, {tail, sizeof(tail)}, {});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transfer))
        << v2::error::toString(lhal_test_support::resultError(transfer));
    ASSERT_TRUE(master.endAccess().has_value());
    ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());

    auto frame = slave.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << v2::error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.wire_bytes, 3u);
    EXPECT_EQ(frame->frame.metadata.stored_bytes, 1u);
    EXPECT_EQ(frame->frame.metadata.dropped_bytes, 2u);
    EXPECT_TRUE(v2::slave::any(frame->frame.metadata.flags & v2::slave::FrameFlags::Overflow));
    EXPECT_EQ(frame->frame.first.data[0], 0xA0);
    EXPECT_EQ(frame->segments.first.data[0].length, 3u);
    EXPECT_EQ(slave.accessor.rxStatus().dropped_bytes, 2u);
}

TEST(QueuedSoftwareI2cSlave, ByteRxModeUsesLocalReadWithoutFrameCursor)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    v2::i2c::SlaveAccessConfig slave_config;
    slave_config.rx_mode = v2::slave::QueueMode::Byte;
    QueuedSoftwareSlaveEndpoint<1, 4, 0, 0, 0> slave{lines, 0x42, slave_config};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    lines.setRunner(&runner);
    ASSERT_TRUE(slave.accessor.startListening().has_value());

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};
    v2::i2c::Bus_software master_bus;
    ASSERT_TRUE(master_bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    v2::i2c::MasterAccessConfig master_config{};
    master_config.address     = 0x42;
    master_config.freq        = 100000;
    master_config.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    v2::i2c::MasterAccessor master{master_bus, master_config};
    const uint8_t payload[] = {1, 2, 3};
    ASSERT_TRUE(master.beginAccess().has_value());
    auto transfer = master.transfer({}, {payload, sizeof(payload)}, {});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transfer))
        << v2::error::toString(lhal_test_support::resultError(transfer));
    ASSERT_TRUE(master.endAccess().has_value());
    ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    uint8_t drained[3] = {};
    auto read          = slave.accessor.read({drained, sizeof(drained)});
    ASSERT_TRUE(read.has_value()) << v2::error::toString(read.error());
    EXPECT_EQ(*read, 3u);
    EXPECT_EQ(std::vector<uint8_t>(drained, drained + 3), (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(slave.accessor.rxFrames().peekFrame().error(), v2::error::error_t::INVALID_STATE);
}

TEST(QueuedSoftwareI2cSlave, ReadUnderrunUsesFillAndMarksObservedFrame)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    ServiceRunner runner;
    v2::i2c::SlaveAccessConfig slave_config;
    slave_config.rx_mode = v2::slave::QueueMode::Frame;
    QueuedSoftwareSlaveEndpoint<2, 1, 0, 1, 1> slave{lines, 0x42, slave_config};
    ASSERT_SERVICE_OK(runner.add(slave.bus));
    lines.setRunner(&runner);
    ASSERT_TRUE(slave.accessor.startListening().has_value());

    VirtualI2CPort scl_port{lines, VirtualI2CPort::Line::SCL};
    VirtualI2CPort sda_port{lines, VirtualI2CPort::Line::SDA};
    ScopedVirtualI2CGPIO gpio{scl_port, sda_port};
    v2::i2c::Bus_software master_bus;
    ASSERT_TRUE(master_bus.init(makeSoftwareBusConfig(gpio.scl(), gpio.sda())).has_value());
    v2::i2c::MasterAccessConfig master_config{};
    master_config.address     = 0x42;
    master_config.freq        = 100000;
    master_config.stall_limit = ::lhal::v2::bus::WaitFor::ms(LHAL_TEST_WIRE_TIMEOUT_MS);
    v2::i2c::MasterAccessor master{master_bus, master_config};
    uint8_t received[2] = {};
    ASSERT_TRUE(master.beginAccess().has_value());
    auto transfer = master.transfer({}, {}, {received, sizeof(received)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(transfer))
        << v2::error::toString(lhal_test_support::resultError(transfer));
    ASSERT_TRUE(master.endAccess().has_value());
    ASSERT_TRUE(slave.accessor.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_EQ(received[0], 0xFF);
    EXPECT_EQ(received[1], 0xFF);
    EXPECT_GT(slave.accessor.txStatus().underrun_count, 0u);
    auto frame = slave.accessor.rxFrames().peekFrame();
    ASSERT_TRUE(frame.has_value()) << v2::error::toString(frame.error());
    EXPECT_EQ(frame->frame.metadata.wire_bytes, 2u);
    EXPECT_EQ(frame->segments.first.data[0].direction, v2::i2c::I2cFrameDirection::Read);
    EXPECT_EQ(frame->segments.first.data[0].length, 2u);
    EXPECT_TRUE(v2::slave::any(frame->frame.metadata.flags & v2::slave::FrameFlags::Underrun));
}

TEST(QueuedSoftwareI2cSlave, TxFrameModeFailsExplicitlyBeforeAcceptance)
{
    using namespace service_proto;
    namespace v2 = lhal::v2;

    VirtualOpenDrainBus lines;
    v2::i2c::SlaveAccessConfig config;
    config.tx_mode = v2::slave::QueueMode::Frame;
    QueuedSoftwareSlaveEndpoint<2, 2, 1, 1, 1> slave{lines, 0x42, config};
    auto begun = slave.accessor.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), v2::error::error_t::UNSUPPORTED);
    EXPECT_FALSE(slave.accessor.isListening());
}

}  // namespace

#undef ASSERT_SERVICE_OK
#undef EXPECT_SERVICE_OK
#undef EXPECT_SERVICE_RUN

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
