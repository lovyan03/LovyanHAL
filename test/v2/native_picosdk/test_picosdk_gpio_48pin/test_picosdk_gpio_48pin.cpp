// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include "support/gtest_watchdog.hpp"
#include "LovyanHAL_v2.hpp"

namespace {

namespace gpio = lhal::v2::gpio;
using Error    = lhal::v2::error::error_t;

static_assert(NUM_BANK0_GPIOS == 48, "this suite tests the 48-pin RP2350B GPIO layout");
static_assert(LHAL_FRAMEWORK_HAS_PICOSDK == 1, "RP2350B env must detect picosdk");
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK, "picosdk must win GPIO");

}  // namespace

TEST(PicoSdkGpio48Pin, LocatePinIndividualIoAndBoundaryReject)
{
    lhal_fake_pico::resetGpio();
    const auto* mcu_gpio = gpio::getGPIO_picosdk();
    ASSERT_NE(mcu_gpio, nullptr);
    EXPECT_EQ(mcu_gpio->getPinCount(), 48u);
    EXPECT_EQ(mcu_gpio->getPortCount(), 2u);

    const auto loc31 = mcu_gpio->locatePin(31u);
    EXPECT_EQ(loc31.port_index, 0u);
    EXPECT_EQ(loc31.bit_index, 31u);

    const auto loc32 = mcu_gpio->locatePin(32u);
    EXPECT_EQ(loc32.port_index, 1u);
    EXPECT_EQ(loc32.bit_index, 0u);

    const auto loc47 = mcu_gpio->locatePin(47u);
    EXPECT_EQ(loc47.port_index, 1u);
    EXPECT_EQ(loc47.bit_index, 15u);

    for (const uint16_t pin_num : {uint16_t{31u}, uint16_t{32u}, uint16_t{47u}}) {
        auto* port = mcu_gpio->portForPin(static_cast<lhal::v2::types::gpio_local_pin_t>(pin_num));
        ASSERT_NE(port, nullptr);
        auto pin = port->getPin(static_cast<lhal::v2::types::gpio_local_pin_t>(pin_num));
        ASSERT_TRUE(pin.isValid());
        auto r = pin.setMode(lhal::v2::types::gpio_mode_t::Output);
        ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
        pin.write(true);
        EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[pin_num].dir_out);
        EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[pin_num].out_level);
        lhal_fake_pico::fakeGpioPins()[pin_num].in_level = true;
        EXPECT_TRUE(pin.read());
    }

    // Pin 48 is out of range and must be rejected.
    struct ExposedPort : public gpio::Port_picosdk {
        using gpio::Port_picosdk::_readPinEncoded;
        using gpio::Port_picosdk::_setPinModeEncoded;
        using gpio::Port_picosdk::_writePinEncoded;
    };
    ExposedPort raw_port;
    auto oob = raw_port._setPinModeEncoded(48u, lhal::v2::types::gpio_mode_t::Output);
    ASSERT_FALSE(oob.has_value());
    EXPECT_EQ(oob.error(), Error::INVALID_ARGUMENT);
    raw_port._writePinEncoded(48u, true);
    EXPECT_FALSE(raw_port._readPinEncoded(48u));
}

TEST(PicoSdkSpi48Pin, HighBankPinsValidAndInvalid)
{
    lhal_fake_pico::resetGpio();
    lhal_fake_pico::resetSpi();
    lhal_fake_pico::resetDma();

    // RP2350B high pins: SPI1 (CLK=30, MOSI=31, MISO=28) and SPI0 (CLK=34, MOSI=35, MISO=32) and SPI1 (CLK=46, MOSI=47,
    // MISO=44).
    lhal::v2::spi::Bus_picosdk bus;
    auto r1 = bus.init(lhal::v2::spi::BusConfig{}.setPinClk(30).setPinMosi(31).setPinMiso(28));
    ASSERT_TRUE(r1.has_value()) << lhal::v2::error::toString(r1.error());
    EXPECT_EQ(bus.controllerId(), 1);
    EXPECT_TRUE(bus.close().has_value());

    auto r0 = bus.init(lhal::v2::spi::BusConfig{}.setPinClk(34).setPinMosi(35).setPinMiso(32));
    ASSERT_TRUE(r0.has_value()) << lhal::v2::error::toString(r0.error());
    EXPECT_EQ(bus.controllerId(), 0);
    EXPECT_TRUE(bus.close().has_value());

    auto r1_hi = bus.init(lhal::v2::spi::BusConfig{}.setPinClk(46).setPinMosi(47).setPinMiso(44));
    ASSERT_TRUE(r1_hi.has_value()) << lhal::v2::error::toString(r1_hi.error());
    EXPECT_EQ(bus.controllerId(), 1);
    EXPECT_TRUE(bus.close().has_value());

    // Mismatched high pins (SPI0 CLK=34 + SPI1 MOSI=47) and out-of-range (48) rejected.
    auto bad_cross = bus.init(lhal::v2::spi::BusConfig{}.setPinClk(34).setPinMosi(47));
    ASSERT_FALSE(bad_cross.has_value());
    EXPECT_EQ(bad_cross.error(), Error::INVALID_ARGUMENT);

    auto bad_oob = bus.init(lhal::v2::spi::BusConfig{}.setPinClk(48));
    ASSERT_FALSE(bad_oob.has_value());
    EXPECT_EQ(bad_oob.error(), Error::INVALID_ARGUMENT);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
