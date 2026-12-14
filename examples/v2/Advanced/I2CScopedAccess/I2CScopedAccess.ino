// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseI2C
//
// Minimal I2C Bus / Accessor sketch. It does not assume a specific sensor:
// the sketch scans the bus, uses the first responding device, then demonstrates
// probe, readRegister8, burst read, ScopedAccess, and write-wait-read.
//
// Pin defaults match M5Stack Core (Basic / Gray / Fire) style wiring:
//   SDA=21, SCL=22
//
// The portable BusConfig uses the build's selected I2C provider.
// The default POSIX configuration has no physical local I2C adapter.
//
// acquire() returns a handle to the LovyanHAL bus. The bus stays open until
// Lovyan_Hal.I2C.close(handle); the handle is a small value that can be copied.
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>

namespace lhal_ns = lhal::v2;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;
#else
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;
#endif

// Register constants keep the intended register-address width visible.
static constexpr uint8_t REG_PROBE_R  = 0x00;
static constexpr uint8_t REG_PROBE_R2 = 0x01;

#ifndef LHAL_EXAMPLE_I2C_FREQUENCY_HZ
#define LHAL_EXAMPLE_I2C_FREQUENCY_HZ 100000
#endif

// Handle of the acquired bus, assigned in setup().
lhal::v2::i2c::BusHandle i2c_bus;

// -------------------------------------------------------------------------

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

static uint16_t scanFirst(const lhal::v2::i2c::BusHandle& bus)
{
    lhal::v2::console::print("I2C scan:\n");
    uint16_t found = 0xFFFF;
    for (uint16_t addr = 0x08; addr < 0x78; ++addr) {
        if (bus.probe(addr).has_value()) {
            lhal::v2::console::printf("  found device at 0x%02X\n", addr);
            if (found == 0xFFFF) {
                found = addr;
            }
        }
    }
    return found;
}

// -------------------------------------------------------------------------

static void demoReadRegister(lhal::v2::i2c::MasterAccessor& dev)
{
    auto v = dev.readRegister8(REG_PROBE_R);  // 1-byte register-address default
    if (!v.has_value()) {
        printError("readRegister8(REG_PROBE_R)", v.error());
        return;
    }
    lhal::v2::console::printf("register 0x00 = 0x%02X\n", v.value());
}

// -------------------------------------------------------------------------

static void demoBurstRead(lhal::v2::i2c::MasterAccessor& dev)
{
    uint8_t buf[4] = {};
    auto r         = dev.readRegister(REG_PROBE_R, buf, sizeof(buf));
    if (!r.has_value()) {
        printError("burst read", r.error());
        return;
    }
    lhal::v2::console::printf("registers 0x00..0x03 = %02X %02X %02X %02X\n", buf[0], buf[1], buf[2], buf[3]);
}

// -------------------------------------------------------------------------

static void demoScopedAccess(lhal::v2::i2c::MasterAccessor& dev)
{
    // The device configuration supplies the wait for acquiring the bus.
    lhal::v2::bus::ScopedAccess scope{dev};
    if (!scope.has_value()) {
        printError("ScopedAccess", scope.error());
        return;
    }
    // These two transfers run while the bus lock is held.
    auto a = dev.readRegister8(REG_PROBE_R);
    auto b = dev.readRegister8(REG_PROBE_R2);
    if (a.has_value() && b.has_value()) {
        lhal::v2::console::printf("atomic read: 0x%02X 0x%02X\n", a.value(), b.value());
    }
    auto ended = scope.finish();
    if (!ended.has_value()) {
        printError("ScopedAccess finish", ended.error());
    }
}  // scope destructor unlocks the bus

// -------------------------------------------------------------------------

// Some devices need time between selecting a register (or sending a command)
// and reading the result, e.g. a measurement that takes a few milliseconds.
// readRegister() cannot wait in between, so write, wait, and read as three
// calls. The STOP after write lets other tasks use the bus while we wait.
static void demoWriteWaitRead(lhal::v2::i2c::MasterAccessor& dev)
{
    const uint8_t reg = REG_PROBE_R;
    auto w            = dev.write(&reg, 1);  // ends with STOP
    if (!w.has_value()) {
        printError("write", w.error());
        return;
    }
    lhal::v2::runtime::delayMs(10);  // the device's conversion / preparation time
    uint8_t buf[2] = {};
    auto r         = dev.read(buf, sizeof(buf));
    if (!r.has_value()) {
        printError("read", r.error());
        return;
    }
    lhal::v2::console::printf("write-wait-read: %02X %02X\n", buf[0], buf[1]);
}

// -------------------------------------------------------------------------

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

    lhal::v2::console::print("LovyanHAL HowToUseI2C\n");
    lhal::v2::console::printf("pins: SDA=%d SCL=%d freq=%u\n", PIN_SDA, PIN_SCL,
                           static_cast<unsigned>(LHAL_EXAMPLE_I2C_FREQUENCY_HZ));

    auto bus_cfg = lhal::v2::i2c::BusConfig{}.setPinScl(PIN_SCL).setPinSda(PIN_SDA);
    // To share Wire with another library, call Wire.begin() before acquire(bus_cfg, lhal::v2::native::borrowed(Wire)).
    auto acquired = lhal::v2::Lovyan_Hal.I2C.acquire(bus_cfg);
    if (!acquired.has_value()) {
        printError("Bus acquire", acquired.error());
        return;
    }
    i2c_bus = acquired.value();

    auto addr = scanFirst(i2c_bus);
    if (addr == 0xFFFF) {
        lhal::v2::console::print("No I2C device found, abort.\n");
        return;
    }
    lhal::v2::console::printf("Using device at 0x%02X for demo.\n", addr);

    // Give up if another task keeps the shared bus for more than 1 ms.
    auto acc_cfg = lhal::v2::i2c::MasterAccessConfig{}
                       .setLockWait(lhal::v2::bus::WaitFor::ms(1))
                       .setAddress(addr)
                       .setFreq(LHAL_EXAMPLE_I2C_FREQUENCY_HZ);
    // readRegister() joins the register write and the read with a repeated
    // START by default. For a device that needs STOP + START between them,
    // call acc_cfg.setUseRestart(false).
    lhal::v2::i2c::MasterAccessor dev{i2c_bus, acc_cfg};  // binds to the acquired bus by handle

    demoReadRegister(dev);
    demoBurstRead(dev);
    demoScopedAccess(dev);
    demoWriteWaitRead(dev);

    lhal::v2::console::print("HowToUseI2C done.\n");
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
