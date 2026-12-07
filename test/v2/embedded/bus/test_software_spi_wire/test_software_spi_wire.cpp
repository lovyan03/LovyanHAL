// SPDX-License-Identifier: MIT
//
// On-target wire self-test for the software (bit-bang) SPI variant.
// Capture rig and assert helpers live in ../spi_wire_capture.hpp;
// expected clock counts assume the wire contract documented in
// spec/design/spi.md (dummy cycles clock like data bits, the clock
// parks at idle before CS deassert, DC rides the half-period grid).
#include <Arduino.h>
#include <LovyanHAL.hpp>
#include <unity.h>

#include "../spi_wire_capture.hpp"

#ifndef LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK
#define LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK 18
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_PIN_MOSI
#define LHAL_TEST_SOFTWARE_SPI_PIN_MOSI 23
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_PIN_DC
#define LHAL_TEST_SOFTWARE_SPI_PIN_DC 2
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_PIN_CS
#define LHAL_TEST_SOFTWARE_SPI_PIN_CS 5
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK
#define LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI
#define LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI LHAL_TEST_SOFTWARE_SPI_PIN_MOSI
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC
#define LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC LHAL_TEST_SOFTWARE_SPI_PIN_DC
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS
#define LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS LHAL_TEST_SOFTWARE_SPI_PIN_CS
#endif

#ifndef LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ
#define LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ 2000
#endif

namespace {

namespace cap = ::wire_capture;

using SoftwareSpiBus = ::lhal::v2::spi::Bus_software;

// Init a caller-owned bus in place. A Bus embeds a runtime Mutex and is
// therefore non-copyable/non-movable, so it cannot be returned by value.
void initBus(SoftwareSpiBus& bus)
{
    // Direct providers and the facade share the same portable BusConfig.
    ::lhal::v2::spi::BusConfig bus_config;
    bus_config.pin_clk  = LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK;
    bus_config.pin_mosi = LHAL_TEST_SOFTWARE_SPI_PIN_MOSI;
    bus_config.pin_miso = -1;
    bus_config.pin_dc   = LHAL_TEST_SOFTWARE_SPI_PIN_DC;
    auto init           = bus.init(bus_config);
    TEST_ASSERT_TRUE_MESSAGE(init.has_value(), "software SPI bus init failed");
}

::lhal::v2::spi::MasterAccessConfig makeAccessConfig(uint8_t mode = 0, uint8_t order = 0)
{
    ::lhal::v2::spi::MasterAccessConfig cfg{};
    cfg.pin_cs             = LHAL_TEST_SOFTWARE_SPI_PIN_CS;
    cfg.freq               = LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ;
    cfg.spi_mode           = static_cast<lhal::v2::spi::Mode>(mode & 0x03);
    cfg.bit_order          = order ? lhal::v2::spi::BitOrder::LsbFirst : lhal::v2::spi::BitOrder::MsbFirst;
    cfg.command_bits       = 8;
    cfg.dc_mode            = ::lhal::v2::spi::DcMode::Pin;  // the capture checks the bus D/C windows
    cfg.address_bits       = 24;
    cfg.read_dummy_cycles  = 8;
    cfg.write_dummy_cycles = 4;
    return cfg;
}

void configureCapturePins()
{
    if (LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK != LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK) {
        pinMode(LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK, INPUT);
    }
    if (LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI != LHAL_TEST_SOFTWARE_SPI_PIN_MOSI) {
        pinMode(LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI, INPUT);
    }
    if (LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC != LHAL_TEST_SOFTWARE_SPI_PIN_DC) {
        pinMode(LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC, INPUT);
    }
    if (LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS != LHAL_TEST_SOFTWARE_SPI_PIN_CS) {
        pinMode(LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS, INPUT_PULLUP);
    }
}

void printWiring()
{
    Serial.println("Software SPI wire self-test wiring:");
    Serial.printf("  CLK  out GPIO%d -> capture GPIO%d\n", LHAL_TEST_SOFTWARE_SPI_PIN_CLOCK,
                  LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK);
    Serial.printf("  MOSI out GPIO%d -> capture GPIO%d\n", LHAL_TEST_SOFTWARE_SPI_PIN_MOSI,
                  LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI);
    Serial.printf("  DC   out GPIO%d -> capture GPIO%d\n", LHAL_TEST_SOFTWARE_SPI_PIN_DC,
                  LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC);
    Serial.printf("  CS   out GPIO%d -> capture GPIO%d\n", LHAL_TEST_SOFTWARE_SPI_PIN_CS,
                  LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS);
    Serial.printf("  freq=%u Hz mode=0 order=MSB first\n", static_cast<unsigned>(LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ));
}

void testWriteCommandAddressDataWirePhases()
{
    SoftwareSpiBus bus;
    initBus(bus);
    auto cfg = makeAccessConfig();
    ::lhal::v2::spi::MasterAccessor spi{bus, cfg};

    const uint8_t tx[] = {0xDE, 0xAD};
    cap::start();
    auto result = spi.writeCommandAddressData(0x02, 0x001234, ::lhal::v2::data::ConstDataSpan{tx, sizeof(tx)});
    cap::stop();

    TEST_ASSERT_TRUE_MESSAGE(result.has_value(), "writeCommandAddressData failed");
    TEST_ASSERT_FALSE_MESSAGE(cap::capture_overflow, "capture buffer overflow");

    uint8_t edges[80]{};
    const size_t edge_count = cap::collectActiveRisingEdges(edges, sizeof(edges));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(52, edge_count, "unexpected write transfer clock count");

    const uint8_t command_address[] = {0x02, 0x00, 0x12, 0x34};
    cap::assertBits(edges, 0, command_address, 32);
    cap::assertBits(edges, 36, tx, 16);
    cap::assertDcRange(edges, 0, 8, false);
    cap::assertDcRange(edges, 8, 44, true);
    cap::assertClockNeverFasterThanConfigured(LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ);
}

void testReadCommandAddressDataWirePhases()
{
    SoftwareSpiBus bus;
    initBus(bus);
    auto cfg = makeAccessConfig();
    ::lhal::v2::spi::MasterAccessor spi{bus, cfg};

    uint8_t rx[4]{};
    cap::start();
    auto result = spi.readCommandAddressData(0x0B, 0x001234, ::lhal::v2::data::DataSpan{rx, sizeof(rx)});
    cap::stop();

    TEST_ASSERT_TRUE_MESSAGE(result.has_value(), "readCommandAddressData failed");
    TEST_ASSERT_FALSE_MESSAGE(cap::capture_overflow, "capture buffer overflow");

    uint8_t edges[96]{};
    const size_t edge_count = cap::collectActiveRisingEdges(edges, sizeof(edges));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(72, edge_count, "unexpected read transfer clock count");

    const uint8_t command_address[] = {0x0B, 0x00, 0x12, 0x34};
    cap::assertBits(edges, 0, command_address, 32);
    cap::assertDcRange(edges, 0, 8, false);
    cap::assertDcRange(edges, 8, 64, true);
    cap::assertClockNeverFasterThanConfigured(LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ);
}

void testWriteUsesLsbFirstBitOrder()
{
    SoftwareSpiBus bus;
    initBus(bus);
    auto cfg = makeAccessConfig(0, 1);
    ::lhal::v2::spi::MasterAccessor spi{bus, cfg};

    const uint8_t tx[] = {0x96};
    cap::start();
    auto result = spi.write(::lhal::v2::data::ConstDataSpan{tx, sizeof(tx)});
    cap::stop();

    TEST_ASSERT_TRUE_MESSAGE(result.has_value(), "LSB first write failed");
    TEST_ASSERT_FALSE_MESSAGE(cap::capture_overflow, "capture buffer overflow");

    uint8_t edges[16]{};
    const size_t edge_count = cap::collectActiveRisingEdges(edges, sizeof(edges));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(8, edge_count, "unexpected LSB first clock count");
    cap::assertBits(edges, 0, tx, 8, true);
    cap::assertClockNeverFasterThanConfigured(LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ);
}

void testSpiModesSetExpectedClockEdges()
{
    const uint8_t tx[] = {0xA5};

    for (uint8_t mode = 0; mode < 4; ++mode) {
        SoftwareSpiBus bus;
        initBus(bus);
        auto cfg = makeAccessConfig(mode, 0);
        ::lhal::v2::spi::MasterAccessor spi{bus, cfg};

        cap::start();
        auto result = spi.write(::lhal::v2::data::ConstDataSpan{tx, sizeof(tx)});
        cap::stop();

        TEST_ASSERT_TRUE_MESSAGE(result.has_value(), "mode write failed");
        TEST_ASSERT_FALSE_MESSAGE(cap::capture_overflow, "capture buffer overflow");

        uint8_t edge_states[24]{};
        bool rising_edges[24]{};
        const size_t edge_count = cap::collectActiveClockEdges(edge_states, rising_edges, 24);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(16, edge_count, "unexpected mode clock edge count");

        const bool cpol = (mode & 0x02) != 0;
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(cpol ? 0 : 1, rising_edges[0] ? 1 : 0, "first active edge polarity mismatch");
        for (size_t i = 0; i < edge_count; ++i) {
            const bool expected_rising = ((i & 1u) == 0) ? !cpol : cpol;
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(expected_rising ? 1 : 0, rising_edges[i] ? 1 : 0,
                                            "clock edge alternation mismatch");
        }
        cap::assertClockNeverFasterThanConfigured(LHAL_TEST_SOFTWARE_SPI_FREQUENCY_HZ);
    }
}

}  // namespace

void setup()
{
    delay(1000);
    Serial.begin(115200);
    delay(200);
    printWiring();
    cap::setPins(LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CLOCK, LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_MOSI,
                 LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_DC, LHAL_TEST_SOFTWARE_SPI_CAPTURE_PIN_CS);
    configureCapturePins();

    UNITY_BEGIN();
    RUN_TEST(testWriteCommandAddressDataWirePhases);
    RUN_TEST(testReadCommandAddressDataWirePhases);
    RUN_TEST(testWriteUsesLsbFirstBitOrder);
    RUN_TEST(testSpiModesSetExpectedClockEdges);
    UNITY_END();
}

void loop()
{
}
