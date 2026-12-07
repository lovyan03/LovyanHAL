// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseI2CRegistry
//
// HowToUse/I2C shows basic shared acquisition (acquire(cfg) -> one accessor).
// This sketch layers the two features that registry interning unlocks:
//
//  1. Lovyan_Hal.I2C.acquire(cfg): get a bus by its WIRING (pins). The same pins
//     always return a handle to the SAME bus -- one physical bus, one lock --
//     so a board-support layer and user code that name the same pins cooperate
//     instead of fighting over the wire with two separate locks.
//
//  2. Set the pins and intent on a LogicalBusConfig, then call acquire(cfg)
//     and commitBuses(wait) to choose how each bus runs (must be hardware / prefer hardware / either / force
//     software) and let LovyanHAL bin-pack the limited hardware controllers across
//     all your buses, then query the result on each bus. This is how a
//     board with more I2C buses than hardware controllers (e.g. M5StickC's
//     internal + PortA + HAT on a 2-controller ESP32) decides which run in
//     hardware and which fall back to software.
//
// Nothing here needs a real device: probes just NACK and the allocation/query
// is what the demo shows.
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>

namespace lhal_ns = lhal::v2;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr int MAIN_SCL = 9, MAIN_SDA = 8;
constexpr int AUX_SCL = 11, AUX_SDA = 10;
constexpr int EXTRA_SCL = 13, EXTRA_SDA = 12;
#else
constexpr int MAIN_SCL = 22, MAIN_SDA = 21;
constexpr int AUX_SCL = 26, AUX_SDA = 25;
constexpr int EXTRA_SCL = 19, EXTRA_SDA = 18;
#endif

// -------------------------------------------------------------------------

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

// --- 1. acquire: one wiring, one bus ----------------------------------------

static void demoAcquireSharing()
{
    lhal::v2::console::print("== acquire: same wiring -> one shared bus ==\n");

    // The bus is closed at the end, so the selected provider's resources are
    // available again before the intent demo below.
    lhal::v2::i2c::BusConfig cfg = lhal::v2::i2c::BusConfig{}.setPinScl(MAIN_SCL).setPinSda(MAIN_SDA);

    auto a = lhal::v2::Lovyan_Hal.I2C.acquire(cfg);
    if (!a) {
        printError("acquire", a.error());
        return;
    }
    // A second acquire of the SAME pins hands back a handle to the SAME bus, so
    // two independent code paths can each keep a handle and share the lock.
    auto b = lhal::v2::Lovyan_Hal.I2C.acquire(cfg);
    if (!b) {
        printError("second acquire", b.error());
        return;
    }
    lhal::v2::console::printf("  two acquires of (SCL%d,SDA%d) -> %s instance\n", MAIN_SCL, MAIN_SDA,
                           (a.value() == b.value()) ? "the SAME" : "DIFFERENT");

    // Bound the time spent acquiring the shared bus for this probe.
    auto detected      = a.value().probe(0x68, lhal::v2::bus::WaitFor::ms(50));
    const char* status = "ACK";
    if (!detected.has_value()) {
        const auto error = detected.error();
        // A NACK is expected when no peripheral is attached.
        status = error == lhal::v2::error::error_t::I2C_NO_ACK ? "no device" : lhal::v2::error::toString(error);
    }
    lhal::v2::console::printf("  probe 0x68 over the shared bus: %s\n", status);

    // The bus stays open until it is closed; dropping a handle does not close
    // it. Closing through either handle closes the one bus, and every copy of
    // the handle then reports CLOSED.
    auto closed = lhal::v2::Lovyan_Hal.I2C.close(a.value());
    if (!closed.has_value()) {
        printError("close", closed.error());
    }
}

// --- 2. intent: declare HOW, then commit + query --------------------------

static void report(const char* name, const lhal::v2::i2c::BusHandle& handle)
{
    // The bus behind a handle is reachable only inside an Access.
    lhal::v2::i2c::MasterAccessor dev{handle, lhal::v2::i2c::MasterAccessConfig{}};
    auto begun = dev.beginAccess(lhal::v2::bus::WaitFor::ms(50));
    if (!begun.has_value()) {
        printError(name, begun.error());
        return;
    }
    const auto& bus = dev.getBus();
    const bool hw   = bus.backendKind() == lhal::v2::types::BackendKind::Hardware;
    lhal::v2::console::printf("  %-14s -> %-8s controller=%2d maxFreq=%luHz\n", name, hw ? "HARDWARE" : "software",
                           (int)bus.controllerId(), (unsigned long)bus.maxFrequency());
    (void)dev.endAccess();
}

static void demoIntent()
{
    lhal::v2::console::print("== intent: declare HOW, then commit + query ==\n");
    namespace i2c = lhal::v2::i2c;

    // M5StickC-style: three I2C buses, but an ESP32 has only two I2C controllers,
    // so one must run in software. Declare the wiring and the intent together in
    // one LogicalBusConfig, built with an intent helper: must-be-hardware /
    // hardware-if-free / either.
#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER
    const auto principal_intent = i2c::requireHardware();
#else
    const auto principal_intent = i2c::software();
#endif
    auto internal = lhal::v2::Lovyan_Hal.I2C.acquire(
        i2c::LogicalBusConfig{}.setPinScl(MAIN_SCL).setPinSda(MAIN_SDA).setIntent(principal_intent));
    auto portA = lhal::v2::Lovyan_Hal.I2C.acquire(
        i2c::LogicalBusConfig{}.setPinScl(AUX_SCL).setPinSda(AUX_SDA).setIntent(i2c::preferHardware()));
    auto hat = lhal::v2::Lovyan_Hal.I2C.acquire(
        i2c::LogicalBusConfig{}.setPinScl(EXTRA_SCL).setPinSda(EXTRA_SDA).setIntent(i2c::automatic()));
    if (!internal || !portA || !hat) {
        printError("acquire", !internal ? internal.error() : (!portA ? portA.error() : hat.error()));
        return;
    }

    // Resolve the whole set at once: require/prefer-hardware buses take the
    // controllers first, the rest fall back to software. commitBuses(wait) returns
    // OUT_OF_RESOURCE only if a require-hardware bus cannot get a controller.
    if (auto r = lhal::v2::Lovyan_Hal.I2C.commitBuses(lhal::v2::bus::WaitFor::ms(1000)); !r) {
        printError("commitBuses", r.error());
        return;
    }

    report("primary", internal.value());
    report("portA(Prefer)", portA.value());
    report("hat(Auto)", hat.value());

    // To change the plan later, re-acquire a bus with a stronger intent and
    // commit again: the factory hot-swaps backends under the bus lock so a
    // lower-priority bus yields its controller (see spec/design/i2c.md).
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
    lhal::v2::console::print("LovyanHAL HowToUseI2CRegistry\n");

    demoAcquireSharing();
    demoIntent();

    lhal::v2::console::print("HowToUseI2CRegistry done.\n");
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
