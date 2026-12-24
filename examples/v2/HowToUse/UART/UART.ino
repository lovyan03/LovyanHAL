// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUse / UART
//
// Minimal UART example: acquires the bus, writes a line, and reads back any
// available bytes (jumper TX=17 to RX=16 for loopback).
// For peer echo and streaming adapters, see examples/v2/Advanced/UARTEcho/.
// =============================================================================

#if defined(ARDUINO)
#include <Arduino.h>
#elif defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>
#include <string.h>

namespace lhal_ns = lhal::v2;

constexpr int PIN_UART_TX = 17;
constexpr int PIN_UART_RX = 16;

#ifndef LHAL_EXAMPLE_UART_DEVICE
#define LHAL_EXAMPLE_UART_DEVICE "/dev/ttyUSB0"
#endif

lhal::v2::uart::Accessor uart;
bool uart_ready = false;

void setup()
{
    (void)lhal::v2::console::begin();
    if (!lhal::v2::Lovyan_Hal.begin().has_value()) {
        LHAL_LOGE("app", "Lovyan_Hal.begin failed");
        return;
    }

    lhal::v2::uart::BusConfig bus_cfg;
#if defined(ARDUINO) || defined(ESP_PLATFORM)
    bus_cfg.setPinTx(PIN_UART_TX).setPinRx(PIN_UART_RX);
#endif  // A POSIX device path has no pins to configure.
#if defined(ARDUINO)
#if defined(ARDUINO_ARCH_ESP32)
    Serial1.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
#else
    Serial1.begin(115200, SERIAL_8N1);
#endif
    auto bus = lhal::v2::Lovyan_Hal.UART.acquire(bus_cfg, lhal::v2::native::borrowed(Serial1));
#elif LHAL_FRAMEWORK_HAS_POSIX
    auto bus = lhal::v2::Lovyan_Hal.UART.acquire(
        bus_cfg, lhal::v2::native::managed(lhal::v2::uart::NativePath{LHAL_EXAMPLE_UART_DEVICE}));
#else
    auto bus =
        lhal::v2::Lovyan_Hal.UART.acquire(bus_cfg, lhal::v2::native::managed(lhal::v2::uart::NativePort{UART_NUM_1}));
#endif
    if (!bus.has_value()) {
        LHAL_LOGE("app", "UART.acquire failed: %s", lhal::v2::error::toString(bus.error()));
        return;
    }

    auto acc_cfg = lhal::v2::uart::AccessConfig{}.setBaudRate(115200);
    uart.setConfig(acc_cfg);
    if (auto bound = uart.bind(*bus); !bound.has_value()) {
        LHAL_LOGE("app", "uart.bind failed: %s", lhal::v2::error::toString(bound.error()));
        return;
    }
    uart_ready = true;
    lhal::v2::console::print("UART ready\n");
}

void loop()
{
    if (!uart_ready) {
        lhal::v2::runtime::delayMs(1000);
        return;
    }

    static constexpr char kMsg[] = "hello from LovyanHAL\n";
    if (auto sent = uart.write(reinterpret_cast<const uint8_t*>(kMsg), strlen(kMsg)); !sent.has_value()) {
        LHAL_LOGE("app", "uart.write failed: %s", lhal::v2::error::toString(sent.error()));
    } else if (sent.value() != strlen(kMsg)) {
        LHAL_LOGE("app", "uart.write: only %u B accepted", static_cast<unsigned>(sent.value()));
    }
    lhal::v2::runtime::delayMs(50);

    uint8_t rx[64] = {};
    if (auto avail = uart.readableBytes(); avail.has_value() && avail.value() > 0) {
        const size_t want = avail.value() < sizeof(rx) ? avail.value() : sizeof(rx);
        if (auto r = uart.read(rx, want); r.has_value()) {
            lhal::v2::console::printf("UART rx (%u B): ", static_cast<unsigned>(r.value()));
            lhal::v2::console::write(rx, r.value());
        }
    }
    lhal::v2::runtime::delayMs(1000);
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
static void example_task(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

extern "C" void app_main(void)
{
#if defined(CONFIG_FREERTOS_UNICORE) && CONFIG_FREERTOS_UNICORE
    xTaskCreate(example_task, "example", 4096, nullptr, 1, nullptr);
#else
    xTaskCreatePinnedToCore(example_task, "example", 4096, nullptr, 1, nullptr, 1);
#endif
}
#elif !defined(ARDUINO)
int main(void)
{
    setup();
    if (!uart_ready) {
        return 1;
    }
    loop();
    return 0;
}
#endif
