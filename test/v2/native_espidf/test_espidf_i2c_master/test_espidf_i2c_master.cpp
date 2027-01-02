// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <algorithm>
#include <gtest/gtest.h>
#include <memory>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/no_local_domain_backend.hpp"
#include <LovyanHAL.hpp>
#include "lhal/v2/variants/frameworks/espidf/detail/espidf_version.hpp"
#include <soc/soc_caps.h>

// Only the real master backend is compiled against this SDK edge. Gen4 models
// classic ESP32/APB; gen5 models ESP32-C2/XTAL (a real master-only SoC).
#define ESP_IDF_VERSION_VAL(major, minor, patch) ((major) * 10000 + (minor) * 100 + (patch))
#define ESP_PLATFORM                             1
#undef LHAL_ESPIDF_I2C_HAS_MASTER
#undef LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
#undef LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
#undef LHAL_ESPIDF_I2C_LP_POOL
#define LHAL_ESPIDF_I2C_HAS_MASTER 1
#define LHAL_ESPIDF_I2C_LP_POOL    0
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4)
#define ESP_IDF_VERSION                 ESP_IDF_VERSION_VAL(4, 4, 5)
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN4 1
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 0
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_C3)
#define CONFIG_IDF_TARGET_ESP32C3 1
#define SOC_I2C_SUPPORT_XTAL      1
#elif defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
#define CONFIG_IDF_TARGET_ESP32S3 1
#define SOC_I2C_SUPPORT_XTAL      1
#else
#define CONFIG_IDF_TARGET_ESP32 1
#define SOC_I2C_SUPPORT_APB     1
#endif
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/backend_master_gen4.inl"
#else
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_NO_QUERY)
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5, 3, 1)
#elif defined(LHAL_TEST_ESPIDF_I2C_MASTER_IDF6)
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(6, 1, 0)
#else
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5, 5, 0)
#endif
#undef LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_
#define LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_ LHAL_DETAIL_ESPIDF_VERSION_HAS_BUS_QUERY_(ESP_IDF_VERSION)
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN4            0
#define LHAL_ESPIDF_I2C_HAS_MASTER_GEN5            1
#define SOC_I2C_SUPPORT_XTAL                       1
#define SOC_I2C_SUPPORT_10BIT_ADDR                 1
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_TWO_HP)
#define CONFIG_IDF_TARGET_ESP32S3 1
#define SOC_HP_I2C_NUM            2
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/backend_master_gen5.inl"
#else
#define CONFIG_IDF_TARGET_ESP32C2 1
#define SOC_HP_I2C_NUM            1
#undef SOC_I2C_SUPPORT_SLAVE
#undef SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/i2c.inl"
#endif
#endif
#undef ESP_PLATFORM
#include <i2c_master_trace.hpp>
#include <driver/gpio.h>

namespace {
namespace bus   = lhal::v2::bus;
namespace i2c   = lhal::v2::i2c;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
using lhal::v2::result_t;
using lhal_hostharness::i2cMaster;

class InspectableAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};
struct Harness {
    i2c::Bus_espidf backend;
    InspectableAccessor accessor;
    static i2c::MasterAccessConfig config()
    {
        i2c::MasterAccessConfig cfg{};
        cfg.address     = 0x3c;
        cfg.use_restart = false;
        return cfg;
    }
    Harness() : accessor{backend, config()}
    {
        i2cMaster                      = {};
        lhal_hostharness::i2cLineLevel = 1;
        i2c::IBusConfig cfg;
        cfg.pin_scl      = 1;
        cfg.pin_sda      = 2;
        auto initialized = backend.init(cfg);
        EXPECT_TRUE(initialized.has_value()) << error::toString(initialized.error());
        auto begun = accessor.beginAccess(bus::WaitFor::ms(1000));
        EXPECT_TRUE(begun.has_value()) << error::toString(begun.error());
    }
    ~Harness()
    {
        if (accessor.inAccess()) (void)accessor.endAccess();
    }
    auto transfer(bool receive = false)
    {
        static const uint8_t byte = 0x12;
        static uint8_t received;
        return accessor.transfer(i2c::TransferDesc{}, data::ConstDataSpan{&byte, 1},
                                 data::DataSpan{receive ? &received : nullptr, receive ? 1u : 0u});
    }
};

TEST(EspidfI2cMaster, OmittedStallClampsAndExplicitBoundsRejectBeforeWire)
{
    Harness h;
    auto maximum = h.backend.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    EXPECT_EQ(maximum->microseconds(), 53687091u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 21u);
#elif defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4)
    EXPECT_EQ(maximum->microseconds(), 13107u);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 0xfffffu);
#else
    EXPECT_EQ(maximum->microseconds(), 53687091u);
#endif
    auto omitted = h.transfer();
    ASSERT_TRUE(lhal_test_support::resultCompleted(omitted))
        << error::toString(lhal_test_support::resultOperation(omitted));
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 1u);
    EXPECT_EQ(i2cMaster.stall_settings[0], 35000u);
    ASSERT_EQ(i2cMaster.waits.size(), 1u);
    EXPECT_LT(i2cMaster.waits[0], 5000u);
#else
    EXPECT_EQ(i2cMaster.stall_settings.size(), 1u);
#endif
    h.accessor.context().config.stall_limit = *maximum;
    auto equal                              = h.transfer();
    ASSERT_TRUE(lhal_test_support::resultCompleted(equal))
        << error::toString(lhal_test_support::resultOperation(equal));
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings[1], 53687091u);
#elif defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings[1], 31u);
    h.accessor.context().config.stall_limit.reset();
    auto default_again = h.transfer();
    ASSERT_TRUE(lhal_test_support::resultCompleted(default_again))
        << lhal_test_support::resultDescription(default_again);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
#endif
    const auto calls = i2cMaster.waits.size();
    for (auto requested :
         {bus::WaitFor::us(0), bus::WaitFor::us(maximum->microseconds() + 1), bus::WaitFor::us(UINT64_MAX)}) {
        h.accessor.context().config.stall_limit = requested;
        auto rejected                           = h.transfer();
        EXPECT_EQ(lhal_test_support::resultOperation(rejected), error::error_t::UNSUPPORTED);
        EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::NotRun);
        EXPECT_EQ(i2cMaster.waits.size(), calls);
    }
}

TEST(EspidfI2cMaster, IndependentProbeIgnoresTheAccessStallLimit)
{
    Harness h;
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    auto maximum = h.backend.maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    h.accessor.context().config.stall_limit = *maximum;
    auto configured                         = h.transfer();
    ASSERT_TRUE(lhal_test_support::resultCompleted(configured)) << lhal_test_support::resultDescription(configured);
    ASSERT_EQ(i2cMaster.stall_settings.size(), 2u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 31u);
#endif
    h.accessor.context().config.stall_limit = bus::WaitFor::us(0);
    auto probed                             = h.accessor.probe();
    ASSERT_TRUE(probed.has_value()) << error::toString(probed.error());
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4_XTAL)
    ASSERT_EQ(i2cMaster.stall_settings.size(), 3u);
    EXPECT_EQ(i2cMaster.stall_settings.back(), 21u);
    h.accessor.context().config.stall_limit.reset();
    auto omitted = h.transfer();
    ASSERT_TRUE(lhal_test_support::resultCompleted(omitted)) << lhal_test_support::resultDescription(omitted);
    EXPECT_EQ(i2cMaster.stall_settings.size(), 3u);
    EXPECT_EQ(i2cMaster.stall_register, 21u);
#elif defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN5)
    EXPECT_TRUE(i2cMaster.stall_settings.empty());
    ASSERT_EQ(i2cMaster.calls.size(), 1u);
    EXPECT_EQ(i2cMaster.calls[0], "probe");
#endif
}

TEST(EspidfI2cMaster, StopSeparatedReadUsesBackendCompletionPolicy)
{
    Harness h;
    i2cMaster.wire_hook = [&] {
        if (i2cMaster.waits.size() == 1) h.accessor.context().runtime.started_us -= 500000;
    };
    auto result = h.transfer(true);
    ASSERT_TRUE(lhal_test_support::resultCompleted(result))
        << error::toString(lhal_test_support::resultOperation(result));
    ASSERT_EQ(i2cMaster.waits.size(), 2u);
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4)
    EXPECT_EQ(i2cMaster.waits[0], portMAX_DELAY);
    EXPECT_EQ(i2cMaster.waits[1], portMAX_DELAY);
#else
    EXPECT_EQ(i2cMaster.waits[0], i2cMaster.waits[1]);
    EXPECT_GT(i2cMaster.waits[1], 0);
#endif
}

TEST(EspidfI2cMaster, StartWaitExpiresDuringStopSeparatedTransfer)
{
    Harness h;
    h.accessor.context().runtime.budget = bus::WaitFor::ms(100);
    i2cMaster.wire_hook                 = [&] { h.accessor.context().runtime.started_us -= 1000000; };
    auto result                         = h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(i2cMaster.waits.size(), 2u);
}

TEST(EspidfI2cMaster, ExpiredBeforeFirstPhaseNeverCallsVendor)
{
    Harness h;
    h.accessor.context().runtime.budget = bus::WaitFor::ms(100);
    h.accessor.context().runtime.started_us -= 1000000;
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::NotRun);
    EXPECT_TRUE(i2cMaster.waits.empty());
}

#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN5)
TEST(EspidfI2cMaster, SdkCompletionWatchdogReportsIoError)
{
    Harness h;
    h.accessor.context().config.stall_limit = bus::WaitFor::us(10);
    i2cMaster.wire_error                    = ESP_ERR_INVALID_STATE;
    i2cMaster.wire_hook                     = [&] {
        ASSERT_GT(i2cMaster.waits.back(), 0);
        ASSERT_LE(i2cMaster.waits.back(), 100);
        lhal::v2::runtime::delayMs(static_cast<uint32_t>(i2cMaster.waits.back()));
    };
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::IO_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
}

TEST(EspidfI2cMaster, FailedResetIsStuckWithSeparateEndingError)
{
    Harness h;
    i2cMaster.wire_error  = ESP_ERR_TIMEOUT;
    i2cMaster.reset_error = ESP_ERR_INVALID_STATE;
    auto result           = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::INVALID_STATE);
    EXPECT_EQ(h.accessor.context().runtime.stage, bus::TransferStage::Recover);
    auto ended = h.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_STATE);
    const auto wires = i2cMaster.waits.size();
    auto blocked     = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(i2cMaster.waits.size(), wires);
    i2cMaster.reset_error = ESP_OK;
    auto recovered        = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    auto transferred = h.transfer();
    ASSERT_TRUE(transferred.has_value()) << error::toString(transferred.error());
    EXPECT_GT(i2cMaster.waits.size(), wires);
    auto finished = h.accessor.endAccess();
    EXPECT_TRUE(finished.has_value()) << error::toString(finished.error());
}

TEST(EspidfI2cMaster, FailedRebuildIsStuckAndExhaustedRecoveryDoesNotWaitPastInterval)
{
    Harness h;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        h.accessor.context().runtime.started_us -= 1000000;
        i2cMaster.new_bus_error = ESP_ERR_NO_MEM;
    };
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::OUT_OF_RESOURCE);
    i2cMaster.wire_hook            = {};
    i2cMaster.new_bus_error        = ESP_OK;
    lhal_hostharness::i2cLineLevel = 0;
    const auto wires               = i2cMaster.waits.size();
    auto blocked                   = h.transfer();
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::TIMEOUT_ERROR);
    auto still_blocked = h.transfer();
    ASSERT_FALSE(still_blocked.has_value());
    EXPECT_EQ(still_blocked.error(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(i2cMaster.waits.size(), wires);
    lhal_hostharness::i2cLineLevel = 1;
    auto recovered                 = h.transfer();
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    EXPECT_GT(i2cMaster.waits.size(), wires);
}

TEST(EspidfI2cMaster, DeferredRebuildAlsoEndsWithTheEmptyProbe)
{
    Harness h;
    i2cMaster.wire_error    = ESP_ERR_TIMEOUT;
    i2cMaster.new_bus_error = ESP_ERR_NO_MEM;
    EXPECT_FALSE(h.transfer().has_value());
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);

    i2cMaster.new_bus_error = ESP_OK;
    i2cMaster.calls.clear();
    auto recovered = h.transfer();
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    ASSERT_EQ(i2cMaster.calls.size(), 2u);
    EXPECT_EQ(i2cMaster.calls[0], "probe");
    EXPECT_EQ(i2cMaster.calls[1], "write");
}

// What the driver returns for every transfer that did not reach DONE.
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_IDF6)
constexpr esp_err_t kUnfinished = ESP_ERR_INVALID_RESPONSE;
#else
constexpr esp_err_t kUnfinished = ESP_ERR_INVALID_STATE;
#endif

TEST(EspidfI2cMaster, UnfinishedTransferIsABusErrorAndRecovers)
{
    for (const bool receive : {false, true}) {
        Harness h;
        i2cMaster.calls.clear();
        i2cMaster.wire_error = kUnfinished;
        uint8_t byte         = 0;
        auto result          = h.accessor.transfer(i2c::TransferDesc{}, data::ConstDataSpan{&byte, receive ? 0u : 1u},
                                                   data::DataSpan{&byte, receive ? 1u : 0u});
        EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::I2C_BUS_ERROR);
        EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
        EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{receive ? "read" : "write", "reset", "probe"}));
    }
}

TEST(EspidfI2cMaster, ProbeAfterAnUnfinishedReadFirstClearsTheDriverPosition)
{
    Harness h;
    uint8_t received = 0;
    auto read        = [&] {
        return h.accessor.transfer(i2c::TransferDesc{}, data::ConstDataSpan{}, data::DataSpan{&received, 1});
    };
    // An error that starts no recovery by itself.
    i2cMaster.wire_error = ESP_ERR_NO_MEM;
    EXPECT_FALSE(lhal_test_support::resultCompleted(read()));
    i2cMaster.calls.clear();
    EXPECT_TRUE(h.accessor.probe().has_value());
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"reset", "probe", "probe"}));
    i2cMaster.calls.clear();
    EXPECT_TRUE(h.accessor.probe().has_value());
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"probe"}));

    // The driver's probe is not called while the position cannot be cleared.
    i2cMaster.wire_error = ESP_ERR_NO_MEM;
    EXPECT_FALSE(lhal_test_support::resultCompleted(read()));
    i2cMaster.reset_error = ESP_ERR_INVALID_STATE;
    i2cMaster.calls.clear();
    EXPECT_FALSE(h.accessor.probe().has_value());
    EXPECT_EQ(std::count(i2cMaster.calls.begin(), i2cMaster.calls.end(), "probe"), 0);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    i2cMaster.reset_error = ESP_OK;
    EXPECT_TRUE(h.accessor.probe().has_value());
}

TEST(EspidfI2cMaster, UnfinishedEmptyProbeIsStuckAndTheNextAccessRecovers)
{
    Harness h;
    i2cMaster.wire_error = kUnfinished;
    i2cMaster.wire_hook  = [&] {
        if (i2cMaster.calls.back() != "probe") i2cMaster.wire_error = ESP_ERR_TIMEOUT;  // for the probe
    };
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::I2C_BUS_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::TIMEOUT_ERROR);

    i2cMaster.wire_hook = {};
    i2cMaster.calls.clear();
    EXPECT_TRUE(h.transfer().has_value());
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"reset", "probe", "write"}));
}

TEST(EspidfI2cMaster, ExhaustedRecoveryWithLowLinesIsStuck)
{
    Harness h;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        h.accessor.context().runtime.started_us -= 1000000;
        lhal_hostharness::i2cLineLevel = 0;
    };
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::TIMEOUT_ERROR);
    // No probe on a line that is held low: it would only wait for its timeout.
    EXPECT_EQ(std::count(i2cMaster.calls.begin(), i2cMaster.calls.end(), "probe"), 0);
}

// A target in the middle of a read keeps SDA low until it has seen `clocks_needed` clocks.
struct HeldSda {
    static inline size_t clocks_needed  = 0;
    static inline size_t scl_held_after = SIZE_MAX;  // Clocks after which something holds SCL low.
    static size_t clocks()                           // Rising edges of SCL.
    {
        const auto& t = lhal_hostharness::gpioLevelTrace;
        size_t n      = 0;
        uint32_t scl  = 1;
        for (size_t i = 0; i < t.count; ++i) {
            if (t.writes[i].pin != 1) continue;
            if (scl == 0 && t.writes[i].level == 1) ++n;
            scl = t.writes[i].level;
        }
        return n;
    }
    explicit HeldSda(size_t needed)
    {
        clocks_needed  = needed;
        scl_held_after = SIZE_MAX;
        lhal_hostharness::gpioLevelTrace.arm();
        lhal_hostharness::i2cLineHook = [](int pin) {
            return (pin == 2 ? clocks() < clocks_needed : clocks() >= scl_held_after) ? 0 : 1;
        };
    }
    ~HeldSda()
    {
        lhal_hostharness::i2cLineHook = nullptr;
        lhal_hostharness::gpioLevelTrace.disarm();
    }
};

TEST(EspidfI2cMaster, RebuildClocksATargetOffSda)
{
    Harness h;
    std::unique_ptr<HeldSda> held;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        if (held == nullptr) held = std::make_unique<HeldSda>(4);
    };
    auto result = h.transfer(true);
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_EQ(HeldSda::clocks(), 4u);
    // The last two writes are START and STOP: SDA moves while SCL stays high.
    const auto& t = lhal_hostharness::gpioLevelTrace;
    ASSERT_FALSE(t.overflowed);
    ASSERT_GE(t.count, 3u);
    EXPECT_EQ(t.writes[t.count - 3], (lhal_hostharness::GpioLevelWrite{1, 1, false}));
    EXPECT_EQ(t.writes[t.count - 2], (lhal_hostharness::GpioLevelWrite{2, 0, false}));
    EXPECT_EQ(t.writes[t.count - 1], (lhal_hostharness::GpioLevelWrite{2, 1, false}));
}

TEST(EspidfI2cMaster, SdaThatStaysLowIsStuckAfterNineClocks)
{
    Harness h;
    std::unique_ptr<HeldSda> held;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        if (held == nullptr) held = std::make_unique<HeldSda>(1000);
    };
    (void)h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(HeldSda::clocks(), 9u);
}

TEST(EspidfI2cMaster, ClockingStopsWithoutAStopWhenSclIsHeldLow)
{
    Harness h;
    std::unique_ptr<HeldSda> held;
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] {
        if (held != nullptr) return;
        held                    = std::make_unique<HeldSda>(3);
        HeldSda::scl_held_after = 3;
    };
    (void)h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(HeldSda::clocks(), 3u);
    const auto& t = lhal_hostharness::gpioLevelTrace;
    ASSERT_GE(t.count, 1u);
    EXPECT_EQ(t.writes[t.count - 1], (lhal_hostharness::GpioLevelWrite{1, 1, false}));
}

TEST(EspidfI2cMaster, DeferredRebuildAlsoClocksATargetOffSda)
{
    Harness h;
    i2cMaster.wire_error    = ESP_ERR_TIMEOUT;
    i2cMaster.new_bus_error = ESP_ERR_NO_MEM;
    // Both lines are low now, so nothing can be clocked, and the rebuild fails.
    i2cMaster.wire_hook = [] { lhal_hostharness::i2cLineLevel = 0; };
    (void)h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);

    // SCL came back, but the target still waits for clocks.
    i2cMaster.wire_hook     = {};
    i2cMaster.new_bus_error = ESP_OK;
    i2cMaster.calls.clear();
    HeldSda held{4};
    EXPECT_TRUE(h.transfer().has_value());
    EXPECT_EQ(HeldSda::clocks(), 4u);
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"probe", "write"}));
}

TEST(EspidfI2cMaster, RebuildLeavesReleasedLinesAlone)
{
    Harness h;
    lhal_hostharness::gpioLevelTrace.arm();
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    (void)h.transfer(true);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
    lhal_hostharness::gpioLevelTrace.disarm();
}

TEST(EspidfI2cMaster, RecoveryEndsWithOneEmptyProbeThatNeedsNoAck)
{
    Harness h;
    i2cMaster.wire_error = ESP_ERR_INVALID_STATE;  // ESP-IDF 5.x: a NACK or a bus error
    i2cMaster.wire_hook  = [&] {
        if (i2cMaster.calls.back() != "probe") i2cMaster.wire_error = ESP_ERR_NOT_FOUND;  // for the probe
    };
    auto result = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::I2C_BUS_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    ASSERT_GE(i2cMaster.calls.size(), 2u);
    EXPECT_EQ(i2cMaster.calls.back(), "probe");
    EXPECT_EQ(i2cMaster.probe_addresses, (std::vector<uint16_t>{0x7F}));
    EXPECT_EQ(std::count(i2cMaster.calls.begin(), i2cMaster.calls.end(), "probe"), 1);

    i2cMaster.wire_hook = {};
    i2cMaster.calls.clear();
    EXPECT_TRUE(lhal_test_support::resultCompleted(h.transfer()));
    EXPECT_EQ(std::count(i2cMaster.calls.begin(), i2cMaster.calls.end(), "probe"), 0);
}

i2c::BusConfig wiring(int scl, int sda)
{
    i2c::BusConfig cfg;
    cfg.pin_scl = static_cast<lhal::v2::types::gpio_number_t>(scl);
    cfg.pin_sda = static_cast<lhal::v2::types::gpio_number_t>(sda);
    return cfg;
}

TEST(EspidfI2cMaster, InitClocksTargetOffHeldSda)
{
    i2cMaster = {};
    HeldSda held{4};
    i2c::Bus_espidf bus;
    auto initialized = bus.init(wiring(1, 2));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    EXPECT_EQ(HeldSda::clocks(), 4u);
    const auto& t = lhal_hostharness::gpioLevelTrace;
    ASSERT_FALSE(t.overflowed);
    ASSERT_GE(t.count, 3u);
    EXPECT_EQ(t.writes[t.count - 3], (lhal_hostharness::GpioLevelWrite{1, 1, false}));
    EXPECT_EQ(t.writes[t.count - 2], (lhal_hostharness::GpioLevelWrite{2, 0, false}));
    EXPECT_EQ(t.writes[t.count - 1], (lhal_hostharness::GpioLevelWrite{2, 1, false}));
    EXPECT_TRUE(bus.close().has_value());
}

TEST(EspidfI2cMaster, InitLeavesReleasedLinesAlone)
{
    i2cMaster                      = {};
    lhal_hostharness::i2cLineLevel = 1;
    lhal_hostharness::gpioLevelTrace.arm();
    i2c::Bus_espidf bus;
    auto initialized = bus.init(wiring(1, 2));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
    lhal_hostharness::gpioLevelTrace.disarm();
    EXPECT_TRUE(bus.close().has_value());
}

TEST(EspidfI2cMaster, InitSkipsClockingWhenSclHeldLow)
{
    i2cMaster                      = {};
    lhal_hostharness::i2cLineLevel = 0;
    lhal_hostharness::gpioLevelTrace.arm();
    i2c::Bus_espidf bus;
    auto initialized = bus.init(wiring(1, 2));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
    lhal_hostharness::gpioLevelTrace.disarm();
    lhal_hostharness::i2cLineLevel = 1;
    EXPECT_TRUE(bus.close().has_value());
}

TEST(EspidfI2cMaster, InitRejectsExpanderAndInputOnlyPinsBeforeGpioTouch)
{
    i2cMaster                           = {};
    size_t dir_calls                    = 0;
    lhal_hostharness::gpioDirectionHook = [](int, gpio_mode_t) {};
    static size_t* s_dir_calls          = nullptr;
    s_dir_calls                         = &dir_calls;
    lhal_hostharness::gpioDirectionHook = [](int, gpio_mode_t) { ++(*s_dir_calls); };
    lhal_hostharness::gpioLevelTrace.arm();

    {
        i2c::Bus_espidf bus;
        auto expander = bus.init(wiring(1, lhal::v2::types::makeGpioNumber(1, 0)));
        ASSERT_FALSE(expander.has_value());
        EXPECT_EQ(expander.error(), error::error_t::INVALID_ARGUMENT);
    }
    {
        lhal_hostharness::gpioInputOnlyMask = 1ULL << 34;
        i2c::Bus_espidf bus;
        auto input_only = bus.init(wiring(1, 34));
        ASSERT_FALSE(input_only.has_value());
        EXPECT_EQ(input_only.error(), error::error_t::INVALID_ARGUMENT);
        lhal_hostharness::gpioInputOnlyMask = 0;
    }

    EXPECT_EQ(dir_calls, 0u);
    EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
    lhal_hostharness::gpioDirectionHook = nullptr;
    lhal_hostharness::gpioLevelTrace.disarm();
}

TEST(EspidfI2cMaster, InitSkipsStopWhenSclDropsBeforeLoop)
{
    i2cMaster                     = {};
    static size_t scl_reads       = 0;
    static size_t sda_reads       = 0;
    scl_reads                     = 0;
    sda_reads                     = 0;
    lhal_hostharness::i2cLineHook = [](int pin) {
        if (pin == 1) {
            const size_t n = scl_reads++;
            return n == 0 ? 1 : 0;  // SCL High on initial sample, then Low before loop.
        }
        const size_t n = sda_reads++;
        return n == 0 ? 0 : 1;  // SDA Low on initial sample, then High before loop.
    };
    lhal_hostharness::gpioLevelTrace.arm();
    i2c::Bus_espidf bus;
    auto initialized = bus.init(wiring(1, 2));
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    lhal_hostharness::i2cLineHook = nullptr;
    const auto& t                 = lhal_hostharness::gpioLevelTrace;
    size_t sda_low_writes         = 0;
    for (size_t i = 0; i < t.count; ++i) {
        if (t.writes[i].pin == 2 && t.writes[i].level == 0) ++sda_low_writes;
    }
    EXPECT_EQ(sda_low_writes, 0u);
    lhal_hostharness::gpioLevelTrace.disarm();
    EXPECT_TRUE(bus.close().has_value());
}

#if !defined(LHAL_TEST_ESPIDF_I2C_MASTER_TWO_HP)
// ---- Borrowed master-bus handle ---------------------------------------------
// The host's portable I2C provider is not the ESP-IDF one; the borrowed
// handle reaches the ESP-IDF backend by its native type.
namespace native = lhal::v2::native;

struct BorrowFixture {
    lhal::v2::ResourceDomain domain;
    bus::LocalBackend local{domain};
    i2c::BusView view{&local};

    BorrowFixture()
    {
        // No hook or injected error of an earlier test reaches this one.
        i2cMaster                      = {};
        lhal_hostharness::i2cLineLevel = 1;
    }
    ~BorrowFixture()
    {
        lhal_test_support::closeDomainBuses(local.ownerDomainId());
    }
    size_t occupied() const
    {
        return bus::GlobalBusRegistry::instance().occupiedCount(local.ownerDomainId());
    }
    // Whether anybody besides this probe holds the identity of `handle`: the
    // interner hands out a new generation only once nobody holds the entry.
    bool identityHeld(::i2c_master_bus_handle_t handle)
    {
        auto identity  = bus::NativeIdentity::make(bus::NativeIdentityKind::ObjectAddress,
                                                   {static_cast<uint64_t>(reinterpret_cast<uintptr_t>(handle))});
        auto& interner = domain.nativeInterner();
        auto first     = interner.intern(identity.value());
        (void)interner.release(first.value());
        auto second = interner.intern(identity.value());
        (void)interner.release(second.value());
        return first.value().generation == second.value().generation;
    }
};

template <class T>
error::error_t errorOf(const result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

TEST(EspidfI2cNative, BorrowedHandleWithPinsIsKeyedByThePins)
{
    ::i2c_master_bus_t sdk_bus;
    ::i2c_master_bus_t other_sdk_bus;
    i2c::NativeMasterBus lent{&sdk_bus};
    i2c::NativeMasterBus other{&other_sdk_bus};
    BorrowFixture f;
    auto acquired = f.view.acquire(wiring(22, 21), native::borrowed(lent));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    EXPECT_TRUE(f.identityHeld(&sdk_bus));

    auto again = f.view.acquire(wiring(22, 21), native::borrowed(lent));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());
    EXPECT_EQ(f.occupied(), 1u);

    // One bus per wiring: the portable and logical paths and another handle.
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21))),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(other))), error::error_t::INVALID_STATE);
    EXPECT_FALSE(f.identityHeld(&other_sdk_bus));
    // One bus per handle: other pins, or no pins.
    EXPECT_EQ(errorOf(f.view.acquire(wiring(32, 33), native::borrowed(lent))), error::error_t::INVALID_STATE);
    EXPECT_EQ(errorOf(f.view.acquire(i2c::BusConfig{}, native::borrowed(lent))), error::error_t::INVALID_STATE);
    EXPECT_EQ(f.occupied(), 1u);

    ASSERT_TRUE(f.view.close(acquired.value()).has_value());
    EXPECT_FALSE(f.identityHeld(&sdk_bus));
    auto moved = f.view.acquire(wiring(32, 33), native::borrowed(lent));
    ASSERT_TRUE(moved.has_value()) << error::toString(moved.error());
}

// Without pins the bus is keyed by the handle: the handle already owns its
// pins, so a config that names none is complete.
TEST(EspidfI2cNative, BorrowedHandleWithoutPinsIsKeyedByTheHandle)
{
    ::i2c_master_bus_t sdk_bus;
    ::i2c_master_bus_t other_sdk_bus;
    i2c::NativeMasterBus lent{&sdk_bus};
    i2c::NativeMasterBus other{&other_sdk_bus};
    BorrowFixture f;
    auto acquired = f.view.acquire(i2c::BusConfig{}, native::borrowed(lent));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto again = f.view.acquire(i2c::BusConfig{}, native::borrowed(lent));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    EXPECT_EQ(again.value(), acquired.value());
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(lent))), error::error_t::INVALID_STATE);

    auto second = f.view.acquire(i2c::BusConfig{}, native::borrowed(other));
    ASSERT_TRUE(second.has_value()) << error::toString(second.error());
    EXPECT_NE(second.value(), acquired.value());
    EXPECT_EQ(f.occupied(), 2u);

    i2c::MasterAccessConfig access{};
    access.address = 0x40;
    access.freq    = 100000;
    InspectableAccessor accessor{acquired.value(), access};
    const uint8_t byte = 0;
    auto written       = accessor.write(data::ConstDataSpan{&byte, 1});
    EXPECT_TRUE(lhal_test_support::resultCompleted(written)) << lhal_test_support::resultDescription(written);
}

// A borrowed bus may be asynchronous (trans_queue_depth > 0) behind the
// handle: every borrowed transfer must wait for queued completion before
// reporting success, so caller buffers are never released early.
TEST(EspidfI2cNative, BorrowedTransferWaitsForQueuedCompletion)
{
    ::i2c_master_bus_t sdk_bus;
    i2c::NativeMasterBus lent{&sdk_bus};
    BorrowFixture f;
    auto acquired = f.view.acquire(i2c::BusConfig{}, native::borrowed(lent));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());

    i2c::MasterAccessConfig access{};
    access.address = 0x40;
    access.freq    = 100000;
    InspectableAccessor accessor{acquired.value(), access};
    const uint8_t byte = 0;
    i2cMaster.calls.clear();
    auto written = accessor.write(data::ConstDataSpan{&byte, 1});
    EXPECT_TRUE(lhal_test_support::resultCompleted(written)) << lhal_test_support::resultDescription(written);
    ASSERT_EQ(i2cMaster.calls.size(), 2u);
    EXPECT_EQ(i2cMaster.calls[0], "write");
    EXPECT_EQ(i2cMaster.calls[1], "wait_all_done");

    // A wait that times out surfaces as the transfer's error and triggers bus
    // recovery; a healthy recovery leaves EndState::Released while a failed
    // recovery escalates to EndState::Stuck.
    i2cMaster.calls.clear();
    i2cMaster.wait_all_done_error = ESP_ERR_TIMEOUT;
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(1000)).has_value());
    auto timed_out = accessor.write(data::ConstDataSpan{&byte, 1});
    EXPECT_FALSE(lhal_test_support::resultCompleted(timed_out));
    EXPECT_EQ(lhal_test_support::resultOperation(timed_out), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::Released);
    // The recovery of a borrowed bus ends with an empty write, not with a probe: a probe would
    // use the position of an unfinished read that the driver still holds.
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"write", "wait_all_done", "reset", "write"}));
    EXPECT_EQ(i2cMaster.write_sizes.back(), 0u);
    EXPECT_EQ(i2cMaster.device_addresses.back(), 0x7Fu);
    EXPECT_EQ(i2cMaster.removed_devices, i2cMaster.device_addresses.size());
    EXPECT_TRUE(accessor.endAccess().has_value());

    // The empty write needs no ACK, but it must have started.
    std::vector<std::pair<esp_err_t, bus::EndState>> cases{{kUnfinished, bus::EndState::Released},
                                                           {ESP_ERR_TIMEOUT, bus::EndState::Stuck}};
#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_IDF6)
    cases.push_back({ESP_ERR_INVALID_STATE, bus::EndState::Stuck});  // the clear-bus before the start failed
#endif
    for (const auto& [error, ending] : cases) {
        i2cMaster.calls.clear();
        i2cMaster.wire_hook = [&, err = error] {
            if (i2cMaster.calls.back() == "write" && i2cMaster.calls.size() == 1) i2cMaster.wire_error = err;
        };
        ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(1000)).has_value());
        (void)accessor.write(data::ConstDataSpan{&byte, 1});
        EXPECT_EQ(accessor.context().runtime.ending, ending);
        EXPECT_EQ(i2cMaster.removed_devices, i2cMaster.device_addresses.size());
        i2cMaster.wire_hook = {};
        (void)accessor.endAccess();
        // The next access recovers from a stuck ending.
        ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(1000)).has_value());
        EXPECT_TRUE(accessor.endAccess().has_value());
    }

    i2cMaster.calls.clear();
    i2cMaster.reset_error = ESP_ERR_INVALID_STATE;
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(1000)).has_value());
    auto stuck = accessor.write(data::ConstDataSpan{&byte, 1});
    EXPECT_FALSE(lhal_test_support::resultCompleted(stuck));
    EXPECT_EQ(lhal_test_support::resultOperation(stuck), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(accessor.context().runtime.ending_error, error::error_t::INVALID_STATE);
    EXPECT_EQ(accessor.context().runtime.stage, bus::TransferStage::Recover);
    EXPECT_EQ(i2cMaster.calls, (std::vector<std::string>{"write", "wait_all_done", "reset"}));
    auto ended = accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_STATE);
}

TEST(EspidfI2cNative, PartialWiringAndNullHandleAreRejected)
{
    ::i2c_master_bus_t sdk_bus;
    i2c::NativeMasterBus lent{&sdk_bus};
    i2c::NativeMasterBus null_handle{nullptr};
    BorrowFixture f;
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, -1), native::borrowed(lent))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(-1, 21), native::borrowed(lent))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(errorOf(f.view.acquire(wiring(22, 21), native::borrowed(null_handle))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(f.occupied(), 0u);
    EXPECT_FALSE(f.identityHeld(&sdk_bus));
}

// A borrowed driver handle resolves no pin of the device, so a bus adopts
// it whether or not the default Hal is bound. Opening the same bus by its
// pins does need the binding.
TEST(EspidfI2cNative, BorrowedHandleNeedsNoBoundHal)
{
    ::i2c_master_bus_t sdk_bus;
    auto& default_hal = lhal::v2::getLovyan_Hal();
    ASSERT_TRUE(default_hal.end().has_value());
    {
        i2c::Bus_espidf by_handle;
        EXPECT_EQ(errorOf(by_handle.adoptBorrowedNative(&sdk_bus, i2c::BusConfig{})), error::error_t::OK);
        EXPECT_TRUE(by_handle.close().has_value());
        i2c::Bus_espidf by_pins;
        EXPECT_EQ(errorOf(by_pins.init(wiring(22, 21))), error::error_t::NOT_CONNECTED);
    }
    ASSERT_TRUE(default_hal.begin().has_value());
}

// A backend without a local domain (a remote one) cannot adopt a handle of
// this process: refused before the backend is asked for anything.
TEST(EspidfI2cNative, BackendWithoutALocalDomainIsUnsupported)
{
    ::i2c_master_bus_t sdk_bus;
    i2c::NativeMasterBus lent{&sdk_bus};
    lhal_test_support::NoLocalDomainBackend remote_like;
    auto acquired = i2c::NativeProvider<native::Borrowed<i2c::NativeMasterBus>>::acquire(remote_like, wiring(22, 21),
                                                                                         native::borrowed(lent));
    EXPECT_EQ(errorOf(acquired), error::error_t::UNSUPPORTED);
    EXPECT_EQ(remote_like.calls, 0u);
}

TEST(EspidfI2cNative, BorrowedAttachLeavesHeldSdaAlone)
{
    i2cMaster = {};
    ::i2c_master_bus_t sdk_bus;
    HeldSda held{4};
    i2c::Bus_espidf by_handle;
    ASSERT_EQ(errorOf(by_handle.adoptBorrowedNative(&sdk_bus, wiring(1, 2))), error::error_t::OK);
    EXPECT_EQ(HeldSda::clocks(), 0u);
    EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
    EXPECT_TRUE(by_handle.close().has_value());
}
#endif
#endif
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}

#if !defined(LHAL_TEST_ESPIDF_I2C_MASTER_GEN4)
TEST(EspidfI2cMasterWait, DriverRecoveryPreservesAccessorAcquisitionWait)
{
    Harness h;
    auto ended = h.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
    auto config     = h.accessor.getConfig();
    auto configured = h.accessor.setConfig(config.setLockWait(bus::WaitFor::ms(23)));
    ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
    auto begun = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    auto transferred     = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(transferred), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
    EXPECT_EQ(h.accessor.getConfig().lock_wait.microseconds(), 23000u);
}

#if defined(LHAL_TEST_ESPIDF_I2C_MASTER_TWO_HP)
TEST(EspidfI2cMaster, OccupiedCandidateIsPreservedAcrossSelectionAndReconfiguration)
{
    i2c_master_bus_t outside;
    fakeActiveI2cBus[0] = &outside;
    i2c::Bus_espidf bus;
    auto initialized = bus.init(wiring(22, 21));
    EXPECT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    EXPECT_EQ(bus.controllerId(), 1);
    i2c::Bus_espidf peer;
    auto exhausted = peer.init(wiring(19, 18));
    EXPECT_FALSE(exhausted.has_value());
    if (!exhausted.has_value()) {
        EXPECT_EQ(exhausted.error(), error::error_t::OUT_OF_RESOURCE);
    }
    auto reconfigured = bus.init(wiring(19, 18));
    EXPECT_TRUE(reconfigured.has_value()) << error::toString(reconfigured.error());
    EXPECT_EQ(bus.controllerId(), 1);
    auto rejected = bus.init(wiring(99, 18));
    EXPECT_FALSE(rejected.has_value());
    EXPECT_EQ(bus.controllerId(), 1);
    EXPECT_NE(fakeActiveI2cBus[1], nullptr);
    EXPECT_EQ(fakeActiveI2cBus[0], &outside);
    fakeActiveI2cBus[0] = nullptr;
}

TEST(EspidfI2cMaster, PendingRebuildRetriesItsControllerWhileAnotherPortIsFree)
{
    namespace ports = i2c::detail_espidf_i2c_slave;
    ASSERT_TRUE(ports::tryClaimPort(0));
    Harness h;
    EXPECT_EQ(h.backend.controllerId(), 1);
    EXPECT_FALSE(ports::tryClaimPort(1));
    ports::releasePort(0);
    i2cMaster.wire_error = ESP_ERR_TIMEOUT;
    i2cMaster.wire_hook  = [&] { i2cMaster.new_bus_error = ESP_ERR_NO_MEM; };
    auto failed          = h.transfer();
    EXPECT_FALSE(failed.has_value());
    i2cMaster.wire_hook     = {};
    i2cMaster.wire_error    = ESP_OK;
    i2cMaster.new_bus_error = ESP_OK;
    ASSERT_TRUE(ports::tryClaimPort(1));
    auto blocked = h.transfer();
    EXPECT_FALSE(blocked.has_value());
    EXPECT_EQ(fakeActiveI2cBus[0], nullptr);
    ports::releasePort(1);
    auto recovered = h.transfer();
    EXPECT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    EXPECT_EQ(h.backend.controllerId(), 1);
}

#endif

TEST(EspidfI2cMaster, PortableAutoInitRecordsResolvedControllerId)
{
    i2c::Bus_espidf bus;
    ASSERT_TRUE(bus.init(wiring(22, 21)).has_value());
    EXPECT_EQ(bus.controllerId(), 0);
    ASSERT_TRUE(bus.close().has_value());
}

TEST(EspidfI2cMaster, NonRecoverableErrorVerifiesLinesAndNeverLeavesUnknown)
{
    Harness h;
    lhal_hostharness::i2cLineLevel = 1;
    i2cMaster.wire_error           = ESP_ERR_NO_MEM;
    auto result                    = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);

    lhal_hostharness::i2cLineLevel = 0;
    i2cMaster.wire_error           = ESP_ERR_NO_MEM;
    auto stuck                     = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(stuck), error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.stage, bus::TransferStage::Recover);
    lhal_hostharness::i2cLineLevel = 1;
}
#else
TEST(EspidfI2cMaster, Gen4FaultVerifiesLinesAndRecoversOnNextAccess)
{
    Harness h;
    lhal_hostharness::i2cLineLevel = 1;
    i2cMaster.wire_error           = ESP_FAIL;
    auto nack                      = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(nack), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);

    lhal_hostharness::i2cLineLevel = 0;
    i2cMaster.wire_error           = ESP_FAIL;
    auto stuck                     = h.transfer();
    EXPECT_EQ(lhal_test_support::resultOperation(stuck), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Stuck);
    EXPECT_EQ(h.accessor.context().runtime.ending_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(h.accessor.context().runtime.stage, bus::TransferStage::Recover);

    auto ended = h.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);

    auto blocked = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), error::error_t::TIMEOUT_ERROR);

    lhal_hostharness::i2cLineLevel = 1;
    i2cMaster.wire_error           = ESP_OK;
    auto recovered                 = h.accessor.beginAccess(bus::WaitFor::ms(1000));
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    auto ok = h.transfer();
    EXPECT_TRUE(ok.has_value()) << error::toString(lhal_test_support::resultOperation(ok));
    EXPECT_EQ(h.accessor.context().runtime.ending, bus::EndState::Released);
}

TEST(EspidfI2cMaster, Gen4InitClocksTargetOffHeldSdaAndSkipsIdleOrLowScl)
{
    i2cMaster                      = {};
    lhal_hostharness::i2cLineLevel = 1;
    lhal_hostharness::gpioLevelTrace.arm();
    i2c::BusConfig cfg;
    cfg.pin_scl = static_cast<lhal::v2::types::gpio_number_t>(1);
    cfg.pin_sda = static_cast<lhal::v2::types::gpio_number_t>(2);
    {
        i2c::Bus_espidf idle_bus;
        ASSERT_TRUE(idle_bus.init(cfg).has_value());
        EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
        ASSERT_TRUE(idle_bus.close().has_value());
    }
    {
        lhal_hostharness::i2cLineLevel = 0;
        i2c::Bus_espidf low_scl_bus;
        ASSERT_TRUE(low_scl_bus.init(cfg).has_value());
        EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, 0u);
        ASSERT_TRUE(low_scl_bus.close().has_value());
    }
    {
        lhal_hostharness::i2cLineLevel = 1;
        lhal_hostharness::i2cLineHook  = [](int pin) {
            if (pin != 2) return 1;
            size_t clocks = 0;
            uint32_t scl  = 1;
            const auto& t = lhal_hostharness::gpioLevelTrace;
            for (size_t i = 0; i < t.count; ++i) {
                if (t.writes[i].pin != 1) continue;
                if (scl == 0 && t.writes[i].level == 1) ++clocks;
                scl = t.writes[i].level;
            }
            return clocks < 3u ? 0 : 1;
        };
        i2c::Bus_espidf held_bus;
        ASSERT_TRUE(held_bus.init(cfg).has_value());
        lhal_hostharness::i2cLineHook = nullptr;
        const auto& t                 = lhal_hostharness::gpioLevelTrace;
        size_t clocks                 = 0;
        uint32_t scl                  = 1;
        for (size_t i = 0; i < t.count; ++i) {
            if (t.writes[i].pin != 1) continue;
            if (scl == 0 && t.writes[i].level == 1) ++clocks;
            scl = t.writes[i].level;
        }
        EXPECT_EQ(clocks, 3u);
        ASSERT_GE(t.count, 3u);
        EXPECT_EQ(t.writes[t.count - 3], (lhal_hostharness::GpioLevelWrite{1, 1, false}));
        EXPECT_EQ(t.writes[t.count - 2], (lhal_hostharness::GpioLevelWrite{2, 0, false}));
        EXPECT_EQ(t.writes[t.count - 1], (lhal_hostharness::GpioLevelWrite{2, 1, false}));
        ASSERT_TRUE(held_bus.close().has_value());
    }
    {
        size_t dir_calls                    = 0;
        static size_t* s_dir_calls          = nullptr;
        s_dir_calls                         = &dir_calls;
        lhal_hostharness::gpioDirectionHook = [](int, gpio_mode_t) { ++(*s_dir_calls); };
        const size_t base_writes            = lhal_hostharness::gpioLevelTrace.count;
        i2c::BusConfig exp_cfg;
        exp_cfg.pin_scl = static_cast<lhal::v2::types::gpio_number_t>(1);
        exp_cfg.pin_sda = lhal::v2::types::makeGpioNumber(1, 0);
        i2c::Bus_espidf exp_bus;
        auto exp_res = exp_bus.init(exp_cfg);
        ASSERT_FALSE(exp_res.has_value());
        EXPECT_EQ(exp_res.error(), error::error_t::INVALID_ARGUMENT);
        lhal_hostharness::gpioInputOnlyMask = 1ULL << 34;
        i2c::BusConfig in_cfg;
        in_cfg.pin_scl = static_cast<lhal::v2::types::gpio_number_t>(1);
        in_cfg.pin_sda = static_cast<lhal::v2::types::gpio_number_t>(34);
        i2c::Bus_espidf in_bus;
        auto in_res = in_bus.init(in_cfg);
        ASSERT_FALSE(in_res.has_value());
        EXPECT_EQ(in_res.error(), error::error_t::INVALID_ARGUMENT);
        lhal_hostharness::gpioInputOnlyMask = 0;
        lhal_hostharness::gpioDirectionHook = nullptr;
        EXPECT_EQ(dir_calls, 0u);
        EXPECT_EQ(lhal_hostharness::gpioLevelTrace.count, base_writes);
    }
    lhal_hostharness::gpioLevelTrace.disarm();
}
#endif
