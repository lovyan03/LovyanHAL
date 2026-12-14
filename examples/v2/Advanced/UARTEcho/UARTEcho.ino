// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseUARTEcho
//
// UART echo through the Stream adapters: everything received on RX is sent
// straight back out of TX. The whole echo path is one call —
//
//   StreamSink echo{uart_tx, DataSpan{scratch, sizeof(scratch)}};
//   uart_rx.read(echo, sizeof(scratch));
//
// `read(Sink&, len)` pushes received bytes into any Sink; `StreamSink`
// is the adapter that turns the TX accessor into such a Sink, so each
// received chunk is transmitted as soon as it is committed. The same
// adapters work for any byte transport that implements the small
// `data::StreamReader` / `data::StreamWriter` interfaces (see
// spec/design/data_io.md, "Stream adapters").
//
// Wiring: connect an external UART peer (USB-serial adapter, another
// board, ...) — peer TX -> RX=16, peer RX <- TX=17, GND shared. Type
// into the peer's terminal and the characters come back.
// Do NOT jumper TX to RX on this board: the echo would feed itself and
// loop forever.
//
// On Arduino, USB Serial is used for logs only.
// =============================================================================

#if defined(ARDUINO)
#include <Arduino.h>
#elif defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif
#include <LovyanHAL.hpp>

namespace lhal_ns = lhal::v2;

constexpr int PIN_UART_TX = 17;
constexpr int PIN_UART_RX = 16;

#ifndef LHAL_EXAMPLE_UART_DEVICE
#define LHAL_EXAMPLE_UART_DEVICE "/dev/ttyUSB0"
#endif

#ifndef LHAL_EXAMPLE_UART_ECHO_BAUD_RATE
#define LHAL_EXAMPLE_UART_ECHO_BAUD_RATE 115200
#endif

// An acquired bus is owned by Lovyan_Hal; the accessors bind to it by handle.
// For ownership model details, see HowToUse/I2C and README.
lhal::v2::uart::AccessConfig acc_cfg{};

// Accessors constructed once, reused (preferred for frequent I/O).
lhal::v2::uart::TxAccessor uart_tx;
lhal::v2::uart::RxAccessor uart_rx;

bool uart_ready     = false;
uint32_t echo_total = 0;

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

void setup()
{
    (void)lhal::v2::console::begin();
    // Bind Lovyan_Hal to this device; buses and pins are refused before this.
    auto hal_begun = lhal::v2::Lovyan_Hal.begin();
    if (!hal_begun.has_value()) {
        printError("Lovyan_Hal.begin", hal_begun.error());
        return;
    }
    lhal::v2::runtime::delayMs(300);
    lhal::v2::console::print("\n");
    lhal::v2::console::print("LovyanHAL HowToUseUARTEcho\n");
#if LHAL_FRAMEWORK_HAS_POSIX
    lhal::v2::console::printf("device=%s baud=%u\n", LHAL_EXAMPLE_UART_DEVICE,
                           static_cast<unsigned>(LHAL_EXAMPLE_UART_ECHO_BAUD_RATE));
#else
    lhal::v2::console::printf("TX=%d RX=%d baud=%u\n", PIN_UART_TX, PIN_UART_RX,
                           static_cast<unsigned>(LHAL_EXAMPLE_UART_ECHO_BAUD_RATE));
#endif
    lhal::v2::console::print("Connect an external UART peer; its bytes are echoed back.\n");

    lhal::v2::uart::BusConfig bus_cfg;
#if !LHAL_FRAMEWORK_HAS_POSIX
    bus_cfg.setPinTx(PIN_UART_TX).setPinRx(PIN_UART_RX);
#endif

#if defined(ARDUINO)
    // The lending code configures the native UART before sharing it.
#if defined(ARDUINO_ARCH_ESP32)
    Serial1.begin(LHAL_EXAMPLE_UART_ECHO_BAUD_RATE, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
#else
    Serial1.begin(LHAL_EXAMPLE_UART_ECHO_BAUD_RATE, SERIAL_8N1);
#endif
    auto acquired = lhal::v2::Lovyan_Hal.UART.acquire(bus_cfg, lhal::v2::native::borrowed(Serial1));
#elif LHAL_FRAMEWORK_HAS_POSIX
    auto acquired =
        lhal::v2::Lovyan_Hal.UART.acquire(bus_cfg, lhal::v2::native::managed(lhal::v2::uart::NativePath{LHAL_EXAMPLE_UART_DEVICE}));
#else
    // Name the controller: the portable acquire(bus_cfg) uses UART0, which
    // stays with the ESP-IDF console here.
    auto acquired = lhal::v2::Lovyan_Hal.UART.acquire(bus_cfg, lhal::v2::native::managed(lhal::v2::uart::NativePort{UART_NUM_1}));
#endif
    if (!acquired.has_value()) {
        printError("uart bus acquire", acquired.error());
        return;
    }
    const auto& uart_bus = acquired.value();

    acc_cfg.setBaudRate(LHAL_EXAMPLE_UART_ECHO_BAUD_RATE)
        .setFirstByteTimeout(lhal::v2::bus::WaitFor::ms(20))
        .setInterByteTimeout(lhal::v2::bus::WaitFor::ms(5))
        .setWriteTimeout(lhal::v2::bus::WaitFor::ms(100));

    // Bind the reused accessors to the acquired bus once, reporting the exact
    // setup stage if the bus or configuration is rejected.
    auto tx_bind = uart_tx.bind(uart_bus);
    if (!tx_bind.has_value()) {
        printError("uart TX bind", tx_bind.error());
        return;
    }
    auto tx_config = uart_tx.setConfig(acc_cfg);
    if (!tx_config.has_value()) {
        printError("uart TX config", tx_config.error());
        return;
    }
    auto rx_bind = uart_rx.bind(uart_bus);
    if (!rx_bind.has_value()) {
        printError("uart RX bind", rx_bind.error());
        return;
    }
    auto rx_config = uart_rx.setConfig(acc_cfg);
    if (!rx_config.has_value()) {
        printError("uart RX config", rx_config.error());
        return;
    }

    uart_ready = true;
}

void loop()
{
    if (!uart_ready) {
        lhal::v2::runtime::delayMs(1000);
        return;
    }

    // The TX accessor implements data::StreamWriter, so StreamSink can
    // lift it into a Sink. scratch is the staging buffer the Sink lends
    // out to the receiver; each committed chunk goes out immediately.
    uint8_t scratch[64];
    lhal::v2::data::StreamSink echo{uart_tx, lhal::v2::data::DataSpan{scratch, sizeof(scratch)}};

    // RX -> TX in one call. Returns after up to sizeof(scratch) bytes,
    // or earlier when the first byte is late (first_byte_timeout) or the
    // line goes idle after receiving data (inter_byte_timeout).
    auto n = uart_rx.read(echo, sizeof(scratch));
    if (!n.has_value()) {
        printError("uart echo", n.error());
        lhal::v2::runtime::delayMs(100);
        return;
    }
    if (n.value() > 0) {
        echo_total += n.value();
        lhal::v2::console::printf("echoed %u bytes (total %lu)\n", static_cast<unsigned>(n.value()),
                               static_cast<unsigned long>(echo_total));
    }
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
