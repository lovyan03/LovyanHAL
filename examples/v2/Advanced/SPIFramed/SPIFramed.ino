// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseSPI
//
// Minimal SPI Bus / Accessor sketch. It does not require an SPI slave: plain
// write, command+data, dummy clocks, and a ScopedAccess transaction all
// produce wire activity that can be observed with a logic analyzer.
//
// Pin defaults match M5Stack Core BASIC LCD (ILI9342C) wiring:
//   SCLK=18, MOSI=23, MISO=19, D/C=27, CS=14
//
// When LHAL_EXAMPLE_SPI_LCD_DEMO=1 (default on ESP32), the sketch
// also initialises the ILI9342C panel and paints colour bars — a visual
// confirmation that writeCommand / writeCommandData / writeCommandAddress
// actually reach the display. Define LHAL_EXAMPLE_SPI_LCD_DEMO=0 to skip
// the LCD part (e.g. when running on a board without an ILI9342C).
//
// BusConfig is portable and uses the provider selected by this build. To force
// one, define LHAL_CONFIG_VARIANT_SPI to its LHAL_V2_VARIANT_ID_* value (see
// spec/design/configuration.md).
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>

namespace lhal_ns = lhal::v2;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr int PIN_SPI_CLK  = 12;
constexpr int PIN_SPI_MOSI = 11;
constexpr int PIN_SPI_MISO = 13;
constexpr int PIN_SPI_DC   = 9;
constexpr int PIN_SPI_CS   = 10;
#else
constexpr int PIN_SPI_CLK  = 18;
constexpr int PIN_SPI_MOSI = 23;
constexpr int PIN_SPI_MISO = 19;
constexpr int PIN_SPI_DC   = 27;
constexpr int PIN_SPI_CS   = 14;
#endif

#ifndef LHAL_EXAMPLE_SPI_FREQUENCY_HZ
#define LHAL_EXAMPLE_SPI_FREQUENCY_HZ 40000000
#endif

#ifndef LHAL_EXAMPLE_SPI_LCD_DEMO
#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32
#define LHAL_EXAMPLE_SPI_LCD_DEMO 1
#else
#define LHAL_EXAMPLE_SPI_LCD_DEMO 0
#endif
#endif

#if LHAL_EXAMPLE_SPI_LCD_DEMO
constexpr int PIN_LCD_RST = 33;
constexpr int PIN_LCD_BL  = 32;
constexpr int LCD_WIDTH   = 320;
constexpr int LCD_HEIGHT  = 240;
#endif

// Handle of the acquired bus, assigned in setup().
// For ownership model details, see HowToUse/I2C and README.
lhal::v2::spi::BusHandle spi_bus;

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

static void demoPlainWrite(lhal::v2::spi::MasterAccessor& dev)
{
    static constexpr uint8_t payload[] = {0xA5, 0x5A, 0x3C, 0xC3};
    auto r                             = dev.write(payload, sizeof(payload));
    if (!r.has_value()) {
        printError("plain write", r.error());
        return;
    }
    // To observe CS release, use a ScopedAccess and check finish().
    lhal::v2::console::printf("plain write: %u bytes\n", static_cast<unsigned>(r.value()));
}

static void demoCommandData(lhal::v2::spi::MasterAccessor& dev)
{
    static constexpr uint8_t data[] = {0x11, 0x22, 0x33};
    auto r                          = dev.writeCommandData(0x9F, lhal::v2::data::ConstDataSpan{data, sizeof(data)});
    if (!r.has_value()) {
        printError("command+data", r.error());
        return;
    }
    lhal::v2::console::print("command+data: sent\n");
}

static void demoDummyClock(lhal::v2::spi::MasterAccessor& dev)
{
    auto r = dev.sendDummyClock(16);
    if (!r.has_value()) {
        printError("dummy clock", r.error());
        return;
    }
    lhal::v2::console::print("dummy clock: 16 cycles\n");
}

static void demoReadCommand(lhal::v2::spi::MasterAccessor& dev)
{
    uint8_t rx[4] = {};
    auto r        = dev.readCommandData(0x04, lhal::v2::data::DataSpan{rx, sizeof(rx)});
    if (!r.has_value()) {
        printError("read command (RDDID 0x04)", r.error());
        return;
    }
    lhal::v2::console::printf("RDDID (0x04): %02X %02X %02X %02X (%u bytes)\n", rx[0], rx[1], rx[2], rx[3],
                           static_cast<unsigned>(r.value()));
}

static void demoScopedAccess(lhal::v2::spi::MasterAccessor& dev)
{
    // The device configuration supplies the acquisition wait. CS stays
    // asserted until the scope closes, including on an early return.
    lhal::v2::bus::ScopedAccess scope{dev};
    if (!scope.has_value()) {
        printError("ScopedAccess", scope.error());
        return;
    }

    static constexpr uint8_t first[]  = {0x01, 0x02};
    static constexpr uint8_t second[] = {0x03, 0x04};
    auto a                            = dev.write(first, sizeof(first));
    bool writes_ok                    = false;
    if (!a.has_value()) {
        printError("scoped write A", a.error());
    } else {
        auto b    = dev.write(second, sizeof(second));
        writes_ok = b.has_value();
        if (!writes_ok) printError("scoped write B", b.error());
    }
    auto ended = scope.finish();
    if (!ended.has_value()) {
        printError("ScopedAccess finish", ended.error());
    } else if (writes_ok) {
        lhal::v2::console::print("scoped access: two writes under one CS assertion\n");
    }
}

#if LHAL_EXAMPLE_SPI_LCD_DEMO
static void demoLcdDraw(lhal::v2::spi::MasterAccessor& dev)
{
    lhal::v2::console::print("LCD demo: init + colour bars\n");

    auto ok = [](const char* label, auto&& r) {
        if (!r.has_value()) {
            printError(label, r.error());
            return false;
        }
        return true;
    };

    auto& gpio     = lhal::v2::Lovyan_Hal.Gpio;
    auto backlight = gpio.tryGetPin(PIN_LCD_BL);
    auto reset     = gpio.tryGetPin(PIN_LCD_RST);
    if (!ok("LCD backlight pin", backlight) || !ok("LCD reset pin", reset) ||
        !ok("LCD backlight mode", backlight->setMode(lhal::v2::types::gpio_mode_t::Output)) ||
        !ok("LCD reset mode", reset->setMode(lhal::v2::types::gpio_mode_t::Output))) {
        return;
    }
    reset->writeLow();
    lhal::v2::runtime::delayMs(20);
    reset->writeHigh();
    lhal::v2::runtime::delayMs(120);

    if (!ok("SWRESET (0x01)", dev.writeCommand(0x01))) {
        return;
    }
    lhal::v2::runtime::delayMs(120);
    if (!ok("SLPOUT (0x11)", dev.writeCommand(0x11))) {
        return;
    }
    lhal::v2::runtime::delayMs(120);
    uint8_t colmod = 0x55;
    if (!ok("INVON (0x21)", dev.writeCommand(0x21)) ||
        !ok("COLMOD (0x3A)", dev.writeCommandData(0x3A, lhal::v2::data::ConstDataSpan{&colmod, 1})) ||
        !ok("DISPON (0x29)", dev.writeCommand(0x29))) {
        return;
    }

    backlight->writeHigh();

    static constexpr uint16_t COLORS[] = {
        0xF800, 0x07E0, 0x001F, 0xFFE0, 0xF81F, 0x07FF, 0xFFFF, 0x0000,
    };
    constexpr int BAR_H = LCD_HEIGHT / 8;

    for (int bar = 0; bar < 8; ++bar) {
        int y0          = bar * BAR_H;
        int y1          = y0 + BAR_H - 1;
        uint8_t caset[] = {0, 0, static_cast<uint8_t>((LCD_WIDTH - 1) >> 8),
                           static_cast<uint8_t>((LCD_WIDTH - 1) & 0xFF)};
        uint8_t raset[] = {static_cast<uint8_t>(y0 >> 8), static_cast<uint8_t>(y0 & 0xFF),
                           static_cast<uint8_t>(y1 >> 8), static_cast<uint8_t>(y1 & 0xFF)};
        if (!ok("CASET (0x2A)", dev.writeCommandData(0x2A, lhal::v2::data::ConstDataSpan{caset, sizeof(caset)})) ||
            !ok("RASET (0x2B)", dev.writeCommandData(0x2B, lhal::v2::data::ConstDataSpan{raset, sizeof(raset)}))) {
            return;
        }

        uint16_t c   = COLORS[bar];
        uint16_t cbe = static_cast<uint16_t>((c >> 8) | (c << 8));
        static uint16_t tile[LCD_WIDTH * BAR_H];
        for (int i = 0; i < LCD_WIDTH * BAR_H; ++i) {
            tile[i] = cbe;
        }
        // One CS window for RAMWR and its pixel rows. ScopedAccess closes it
        // even when a write inside fails and we return early.
        lhal::v2::bus::ScopedAccess scope{dev};
        if (!scope.has_value()) {
            printError("ScopedAccess", scope.error());
            return;
        }
        if (!ok("RAMWR (0x2C)", dev.writeCommand(0x2C))) {
            return;
        }
        auto pixels = reinterpret_cast<const uint8_t*>(tile);
        for (int row = 0; row < BAR_H; ++row) {
            if (!ok("pixel write", dev.write(pixels + row * LCD_WIDTH * 2, LCD_WIDTH * 2))) {
                return;
            }
        }
        auto ended = scope.finish();
        if (!ended.has_value()) {
            printError("ScopedAccess finish", ended.error());
            return;
        }
    }

    lhal::v2::console::print("LCD demo: colour bars drawn\n");
}
#endif

void setup()
{
    (void)lhal::v2::console::begin();
    // Bind Lovyan_Hal to this device; buses and pins are refused before this.
    auto hal_begun = lhal::v2::Lovyan_Hal.begin();
    if (!hal_begun.has_value()) {
        printError("Lovyan_Hal.begin", hal_begun.error());
        return;
    }
    lhal::v2::runtime::delayMs(500);

    lhal::v2::console::print("LovyanHAL HowToUseSPI\n");
    lhal::v2::console::printf("pins: SCLK=%d MOSI=%d MISO=%d DC=%d CS=%d freq=%u\n", PIN_SPI_CLK, PIN_SPI_MOSI,
                           PIN_SPI_MISO, PIN_SPI_DC, PIN_SPI_CS, static_cast<unsigned>(LHAL_EXAMPLE_SPI_FREQUENCY_HZ));

    // BusConfig is portable; provider selection is independent of its C++ type.
    lhal::v2::spi::BusConfig bus_cfg =
        lhal::v2::spi::BusConfig{}.setPinClk(PIN_SPI_CLK).setPinMosi(PIN_SPI_MOSI).setPinMiso(PIN_SPI_MISO);

    auto acquired = lhal::v2::Lovyan_Hal.SPI.acquire(bus_cfg);
    if (!acquired.has_value()) {
        printError("SPI bus acquire", acquired.error());
        return;
    }
    spi_bus = acquired.value();

    // setupWithPinDc: the display-class preset — sets the device D/C pin
    // with DcMode::Pin, the half-duplex data path (receive on MISO), and the
    // 8-bit command phase that writeCommand* expects, in one call.
    auto acc_cfg = lhal::v2::spi::MasterAccessConfig{}
                       .setupWithPinDc(PIN_SPI_DC)
                       .setPinCs(PIN_SPI_CS)
                       .setFreq(LHAL_EXAMPLE_SPI_FREQUENCY_HZ)
                       .setSpiMode(lhal::v2::spi::Mode::Mode0)          // (default; shown for clarity)
                       .setBitOrder(lhal::v2::spi::BitOrder::MsbFirst)  // MSB first is the default
                       .setAddressBits(24)
                       .setReadDummyCycles(8)
                       .setWriteDummyCycles(0);  // (default; shown for clarity)

    lhal::v2::spi::MasterAccessor dev{spi_bus, acc_cfg};  // binds to the acquired bus by handle

    // The bus behind a handle is reachable only inside an Access.
    if (dev.beginAccess().has_value()) {
        lhal::v2::console::printf("backend: %s\n", dev.getBus().backendKind() == lhal::v2::types::backend_kind_t::Hardware
                                                    ? "Hardware (dedicated SPI controller)"
                                                    : "Software (bit-bang)");
        (void)dev.endAccess();
    }

    demoPlainWrite(dev);
    demoCommandData(dev);
    demoDummyClock(dev);
    demoReadCommand(dev);
    demoScopedAccess(dev);

#if LHAL_EXAMPLE_SPI_LCD_DEMO
    demoLcdDraw(dev);
#endif

    lhal::v2::console::print("HowToUseSPI done.\n");
}

void loop()
{
    lhal::v2::runtime::delayMs(1000);
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
extern "C" {
void loopTask(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

void app_main()
{
    constexpr auto loop_core = portNUM_PROCESSORS > 1 ? 1 : 0;
    if (xTaskCreatePinnedToCore(loopTask, "loopTask", 8192, nullptr, 1, nullptr, loop_core) != pdPASS) {
        (void)lhal::v2::console::begin();
        printError("xTaskCreatePinnedToCore", lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
}
}
#elif LHAL_FRAMEWORK_HAS_POSIX
int main()
{
    setup();
    for (;;) {
        loop();
    }
}
#endif
