// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — RemoteClient
//
// Minimal PC host-side example: connect to an ESP32 running the
// RemoteServer firmware and drive its I2C / GPIO through the Hal
// facade — the same API used for local hardware.
//
// Build & run (PlatformIO):
//   pio run -e RemoteClient_host
//   .pio/build/RemoteClient_host/program [uart:<path>|tcp:<host>:<port>]
//
// If no endpoint argument is given, the program picks the first USB serial
// candidate (name heuristic, not a hello probe) and connects to uart:<path>.
//
// remote::connect(...) decides once which device the Hal talks to. end() closes
// the buses of that device and drops the connection; the same Hal can then
// begin again, with another endpoint if needed.
//
// Device firmware (3 Mbaud, matching the default DeviceConfig):
//     pio run -e RemoteServer_esp32    -t upload  (Core2 / UART0 3Mbaud)
//     pio run -e RemoteServer_esp32s3  -t upload  (CoreS3 / USB-JTAG)
//
// This example is POSIX-only (macOS / Linux). It is not an Arduino
// sketch; the device side uses RemoteServer, not this file.
// =============================================================================

#include <LovyanHAL_remote.hpp>

#if LHAL_FRAMEWORK_HAS_POSIX

#include <stdio.h>
#include <stdlib.h>

namespace m5hal      = lhal::v2;
namespace posix_uart = lhal::variants::frameworks::posix::hal::v2::uart;

// ---------------------------------------------------------------------------
// Auto-discover: pick the best USB serial candidate by name heuristic.
// This does NOT probe (hello); begin() in main() does the handshake.
// ---------------------------------------------------------------------------
static bool autoDiscover(const char** out_path)
{
    static posix_uart::SerialPortInfo ports[8];
    size_t n = posix_uart::listSerialPorts(ports, sizeof(ports) / sizeof(ports[0]));
    if (n == 0) {
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        if (ports[i].rank <= 1) {
            *out_path = ports[i].path;
            return true;
        }
    }
    *out_path = ports[0].path;
    return true;
}

// ---------------------------------------------------------------------------
// I2C bus scan: probe addresses 0x08..0x77.
// ---------------------------------------------------------------------------
static void scanI2C(lhal::v2::Hal& hal)
{
    auto cfg = lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    auto bus = hal.I2C.acquire(cfg);
    if (!bus.has_value()) {
        ::printf("  I2C acquire failed: %s (%d)\n", lhal::v2::error::toString(bus.error()), static_cast<int>(bus.error()));
        return;
    }

    // Hal::capabilities() describes the connection advertisement. This
    // snapshot describes this acquired I2C bus and its session. The bus behind
    // a handle is reachable only inside an Access.
    lhal::v2::bus::BusCapabilities instance_caps;
    {
        lhal::v2::i2c::MasterAccessor acc{bus.value(), lhal::v2::i2c::MasterAccessConfig{}};
        auto begun = acc.beginAccess();
        if (!begun.has_value()) {
            ::printf("  I2C access failed: %s\n", lhal::v2::error::toString(begun.error()));
            return;
        }
        instance_caps = acc.getBus().capabilities();
        (void)acc.endAccess();
    }
    ::printf("I2C instance: master=%s tx=%s rx=%s generation=%u\n",
             instance_caps.supports(lhal::v2::bus::BusFeature::MasterTransfer) ? "yes" : "no",
             instance_caps.supports(lhal::v2::bus::BusFeature::Transmit) ? "yes" : "no",
             instance_caps.supports(lhal::v2::bus::BusFeature::Receive) ? "yes" : "no",
             static_cast<unsigned>(instance_caps.generation()));

    ::printf("I2C scan (SCL=22, SDA=21):\n");
    int found_count     = 0;
    uint16_t first_addr = 0xFFFF;
    for (uint16_t addr = 0x08; addr < 0x78; ++addr) {
        if (bus.value().probe(addr).has_value()) {
            ::printf("  0x%02X  ACK\n", addr);
            if (first_addr == 0xFFFF) {
                first_addr = addr;
            }
            ++found_count;
        }
    }
    ::printf("  %d device(s) found.\n", found_count);

    if (first_addr == 0xFFFF) {
        return;
    }

    // Read register 0x00 from the first device. Target address and clock live
    // in the accessor config; readRegister8 wraps its own bus transaction (the
    // same pattern as the local I2C example).
    {
        auto acc_cfg = lhal::v2::i2c::MasterAccessConfig{}.setAddress(first_addr).setFreq(100000);
        lhal::v2::i2c::MasterAccessor acc{bus.value(), acc_cfg};

        auto reg = acc.readRegister8(0x00);  // 1-byte register-address default
        if (reg.has_value()) {
            ::printf("  [0x%02X] reg 0x00 = 0x%02X\n", first_addr, reg.value());
        } else {
            ::printf("  [0x%02X] readRegister8 failed: %s\n", first_addr, lhal::v2::error::toString(reg.error()));
        }
    }

    // Explicitly close the bus. For remote backends this sends
    // BusRelease to the peer so the device frees the hardware resource. No
    // Access may be open; an accessor still bound to the handle reports
    // CLOSED afterwards.
    auto rel = hal.I2C.close(bus.value());
    if (rel.has_value()) {
        ::printf("  I2C bus closed.\n");
    } else {
        ::printf("  I2C close failed: %s\n", lhal::v2::error::toString(rel.error()));
    }
}

// ---------------------------------------------------------------------------
// GPIO port read (if the remote device exposes GPIO).
// Current implementation returns host-side cached values seeded at
// connection time. Live push updates use GpioSubscribe / Event (kEventGpioState)
// (see spec/design/remote.md, push events) and are not demonstrated here.
// ---------------------------------------------------------------------------
static void readGPIO(lhal::v2::Hal& hal)
{
    // The pins of the device the Hal talks to are slot 0, as on a local
    // Hal: `hal.Gpio.tryGetPin(5)` is pin 5 of the remote device.
    const auto* igp = hal.Gpio.getGPIO(0);
    if (igp == nullptr) {
        ::printf("GPIO: not available on this device.\n");
        return;
    }

    ::printf("GPIO (%u pin(s), %u port(s)):\n", igp->getPinCount(), igp->getPortCount());

    for (uint8_t p = 0; p < igp->getPortCount(); ++p) {
        auto pa = hal.Gpio.getPort(0, p);
        if (!pa.has_value()) {
            continue;
        }
        uint32_t val = pa.value().port->readPort();
        ::printf("  port[%u] = 0x%08X  (", p, val);
        for (int b = 31; b >= 0; --b) {
            ::putchar((val & (1u << b)) ? '1' : '0');
            if (b > 0 && (b % 8) == 0) {
                ::putchar('_');
            }
        }
        ::printf(")\n");
    }
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char* argv[])
{
    const char* endpoint = nullptr;
    char auto_endpoint[512];

    if (argc > 1) {
        endpoint = argv[1];
    } else {
        const char* port = nullptr;
        ::printf("No serial port specified; auto-discovering...\n");
        if (!autoDiscover(&port)) {
            ::fprintf(stderr, "No serial port found. Pass an endpoint as argument.\n");
            return 1;
        }
        int n = ::snprintf(auto_endpoint, sizeof(auto_endpoint), "uart:%s", port);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(auto_endpoint)) {
            ::fprintf(stderr, "Discovered serial endpoint is too long: %s\n", port);
            return 1;
        }
        endpoint = auto_endpoint;
        ::printf("Trying %s\n", endpoint);
    }

    // ---- Connect ----
    lhal::v2::Hal remote;
    auto r = lhal::v2::remote::connect(remote, endpoint);
    if (!r.has_value()) {
        ::fprintf(stderr, "begin(%s) failed: %s (%d)\n", endpoint, lhal::v2::error::toString(r.error()),
                  static_cast<int>(r.error()));
        return 1;
    }

    // Print capabilities.
    const auto* caps = lhal::v2::remote::capabilities(remote);
    if (caps != nullptr) {
        ::printf("Connected to %s  (GPIO: %s, buses: %u)\n", endpoint, caps->has_gpio ? "yes" : "no",
                 static_cast<unsigned>(caps->bus_count));
    } else {
        ::printf("Connected to %s\n", endpoint);
    }

    // ---- Demo operations ----
    scanI2C(remote);
    readGPIO(remote);

    // ---- Disconnect ----
    // Every bus is closed by now, so end() has nothing to refuse.
    auto ended = remote.end();
    if (!ended.has_value()) {
        ::fprintf(stderr, "end() failed: %s (%d)\n", lhal::v2::error::toString(ended.error()),
                  static_cast<int>(ended.error()));
        return 1;
    }

    ::printf("Done.\n");
    return 0;
}

#endif  // LHAL_FRAMEWORK_HAS_POSIX
