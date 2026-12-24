// SPDX-License-Identifier: MIT
// Host tests of the unmodified Arduino SPI backend: the order of SPIClass
// calls, CS and D/C writes, and what is refused before the wire is touched.
// test_arduino_spi_esp32 builds the same file for the Arduino-ESP32 surface.
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>

#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

// Arduino is enabled only after the native types have been declared; the
// include below compiles the real backend against the fake SPIClass.
#define ARDUINO 10819
#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
#define ESP_PLATFORM 1
#else
#define ARDUINO_ARCH_SAMD 1
#endif
#include "lhal/v2/variants/frameworks/arduino/hal/spi/spi.inl"

#include <string>
#include <vector>

namespace {
namespace bus    = lhal::v2::bus;
namespace data   = lhal::v2::data;
namespace error  = lhal::v2::error;
namespace native = lhal::v2::native;
namespace spi    = lhal::v2::spi;

constexpr int kCs = 5;
constexpr int kDc = 6;

template <class T>
error::error_t errorOf(const lhal::v2::result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

class ArduinoSpi : public ::testing::Test {
protected:
    static inline SPIClass* recorder = nullptr;
    SPIClass lent;
    spi::Bus_arduino backend;
    spi::MasterAccessConfig access;

    void SetUp() override
    {
        SPI                              = {};
        recorder                         = &lent;
        lhal_hostharness::onDigitalWrite = [](uint8_t pin, uint8_t level) {
            recorder->add((pin == kCs ? "CS" : pin == kDc ? "DC" : "P?") + std::to_string(level));
        };
        access.pin_cs = kCs;
        access.freq   = 1000000;
    }
    void TearDown() override
    {
        lhal_hostharness::onDigitalWrite = nullptr;
    }
    void borrow(bool with_dc = false)
    {
        spi::BusConfig cfg;
        if (with_dc) {
            cfg.pin_dc     = kDc;
            access.dc_mode = spi::DcMode::Pin;
        }
        auto initialized = backend.init(cfg, native::borrowed(lent));
        ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    }
    // One transfer inside its own Access; returns the recorded calls.
    std::string record(const spi::TransferDesc& desc, data::ConstDataSpan tx, data::DataSpan rx,
                       error::error_t expected = error::error_t::OK)
    {
        lent.log.clear();
        spi::MasterAccessor dev{backend, access};
        auto begun = dev.beginAccess();
        EXPECT_TRUE(begun.has_value()) << error::toString(begun.error());
        EXPECT_EQ(errorOf(dev.transfer(desc, tx, rx)), expected);
        EXPECT_TRUE(dev.endAccess().has_value());
        return lent.log;
    }
};

TEST_F(ArduinoSpi, AccessConfiguresTheClockBeforeCsFallsAndReleasesAfterItRises)
{
    borrow();
    const uint8_t tx[] = {0x7B, 0x3C};
    EXPECT_EQ(record({}, {tx, 2}, {}), "open(1000000,M,0) CS0 7B 3C CS1 close");
    access.freq      = 250000;
    access.bit_order = spi::BitOrder::LsbFirst;
    for (int mode = 1; mode < 4; ++mode) {
        access.spi_mode = static_cast<spi::Mode>(mode);
        EXPECT_EQ(record({}, {tx, 1}, {}), "open(250000,L," + std::to_string(mode) + ") CS0 7B CS1 close");
    }
}

TEST_F(ArduinoSpi, PhasesAreSentInOrderWithTheirDcLevels)
{
    borrow(true);
    spi::TransferDesc desc;
    desc.command          = 0x2A;
    desc.command_bytes    = 1;
    desc.command_dc_level = 0;
    desc.address          = 0x010203;
    desc.address_bytes    = 3;
    desc.address_dc_level = 1;
    desc.dummy_cycles     = 40;
    const uint8_t tx      = 0x77;
#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
    const std::string dummy = "bits32 bits8";
#else
    const std::string dummy = "FF FF FF FF FF";
#endif
    EXPECT_EQ(record(desc, {&tx, 1}, {}),
              "open(1000000,M,0) CS0 DC1 DC0 2A DC1 01 02 03 " + dummy + " DC1 77 CS1 close");
}

TEST_F(ArduinoSpi, SubByteDummyIsHonoredOrRefusedBeforeAnyClock)
{
    borrow();
    spi::TransferDesc desc;
    desc.command       = 0x0B;
    desc.command_bytes = 1;
    desc.dummy_cycles  = 5;
    uint8_t rx         = 0;
#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
    EXPECT_EQ(record(desc, {}, {&rx, 1}), "open(1000000,M,0) CS0 0B bits5 FF CS1 close");
#else
    EXPECT_EQ(record(desc, {}, {&rx, 1}, error::error_t::INVALID_ARGUMENT), "open(1000000,M,0) CS0 CS1 close");
#endif
}

TEST_F(ArduinoSpi, FullDuplexPairsTheOverlapAndContinuesTheLongerSide)
{
    borrow();
    const uint8_t tx[] = {1, 2, 3};
    uint8_t rx[4]      = {};
    lent.rx            = {0x11, 0x22, 0x33, 0x44};
    EXPECT_EQ(record({}, {tx, 1}, {rx, 3}), "open(1000000,M,0) CS0 01 FF FF CS1 close");
    EXPECT_EQ(std::vector<uint8_t>(rx, rx + 4), (std::vector<uint8_t>{0x11, 0x22, 0x33, 0}));
    lent.rx = {0x55, 0x66, 0x77};
    EXPECT_EQ(record({}, {tx, 3}, {rx, 1}), "open(1000000,M,0) CS0 01 02 03 CS1 close");
    EXPECT_EQ(std::vector<uint8_t>(rx, rx + 4), (std::vector<uint8_t>{0x55, 0x22, 0x33, 0}));
}

TEST_F(ArduinoSpi, UnsupportedShapesNeverReachTheWire)
{
    borrow();
    const std::string untouched = "open(1000000,M,0) CS0 CS1 close";
    const uint8_t tx            = 0x12;
    uint8_t rx                  = 0;
    access.data_path            = spi::DataPath::HalfDuplexSharedMosi;
    EXPECT_EQ(record({}, {}, {&rx, 1}, error::error_t::UNSUPPORTED), untouched);
    access.data_path = spi::DataPath::HalfDuplex;
    EXPECT_EQ(record({}, {&tx, 1}, {&rx, 1}, error::error_t::UNSUPPORTED), untouched);
    access.data_path = spi::DataPath::FullDuplex;
    access.dc_mode   = spi::DcMode::Pin;  // no D/C pin is wired
    EXPECT_EQ(record({}, {&tx, 1}, {}, error::error_t::UNSUPPORTED), untouched);
    access.dc_mode = {};
    spi::TransferDesc too_long;
    too_long.command_bytes = 5;
    EXPECT_EQ(record(too_long, {&tx, 1}, {}, error::error_t::INVALID_ARGUMENT), untouched);
}

TEST_F(ArduinoSpi, BorrowedObjectIsNeitherBegunNorEnded)
{
    borrow();
    ASSERT_TRUE(backend.close().has_value());
    EXPECT_EQ(lent.log, "");
}

TEST_F(ArduinoSpi, BorrowedInitConfiguresDcPinAsHighOutput)
{
    lhal_hostharness::gpioMode[kDc]  = INPUT;
    lhal_hostharness::gpioLatch[kDc] = LOW;
    borrow(true);
    EXPECT_EQ(lhal_hostharness::gpioMode[kDc], OUTPUT);
    EXPECT_EQ(lhal_hostharness::gpioLatch[kDc], HIGH);
}

TEST_F(ArduinoSpi, AccessorDcPinIsConfiguredAgainAfterReinit)
{
    access.dc_mode      = spi::DcMode::Pin;
    access.pin_dc       = kDc;
    const uint8_t tx[1] = {0x55};
    for (int round = 0; round < 2; ++round) {
        // Something else used the pin while the bus was closed.
        lhal_hostharness::gpioMode[kDc] = INPUT;
        borrow();
        (void)record(spi::TransferDesc{}, data::ConstDataSpan{tx, 1}, {});
        EXPECT_EQ(lhal_hostharness::gpioMode[kDc], OUTPUT) << "round " << round;
        ASSERT_TRUE(backend.close().has_value());
    }
}

TEST_F(ArduinoSpi, OwnedDefaultObjectIsBegunOnceAndEndedOnClose)
{
    recorder         = &SPI;
    auto initialized = backend.init(spi::BusConfig{});
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    ASSERT_TRUE(backend.close().has_value());
#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
    EXPECT_EQ(SPI.log, "begin(-1,-1,-1,-1) end");
#else
    EXPECT_EQ(SPI.log, "begin end");
#endif
}

TEST_F(ArduinoSpi, RequestedPinsAreAppliedOrRefused)
{
    recorder = &SPI;
    spi::BusConfig cfg;
    cfg.pin_mosi = 12;
    EXPECT_EQ(errorOf(backend.init(cfg)), error::error_t::INVALID_ARGUMENT);
    cfg.pin_clk  = 10;
    cfg.pin_miso = 11;
#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
    ASSERT_EQ(errorOf(backend.init(cfg)), error::error_t::OK);
    EXPECT_EQ(SPI.log, "begin(10,11,12,-1)");
#else
    EXPECT_EQ(errorOf(backend.init(cfg)), error::error_t::UNSUPPORTED);
    EXPECT_EQ(SPI.log, "");
#endif
}

#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
TEST_F(ArduinoSpi, FailedBeginIsReportedAndLeavesNoBus)
{
    recorder           = &SPI;
    SPI.begin_succeeds = false;
    EXPECT_EQ(errorOf(backend.init(spi::BusConfig{})), error::error_t::IO_ERROR);
    EXPECT_EQ(backend.nativeHandle(), nullptr);
    // end() releases the pins a partly failed begin() attached.
    EXPECT_EQ(SPI.log, "begin(-1,-1,-1,-1) end");
    SPI.begin_succeeds = true;
    EXPECT_EQ(errorOf(backend.init(spi::BusConfig{})), error::error_t::OK);
}
#endif
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
