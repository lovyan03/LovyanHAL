// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUse / SPI
//
// Minimal SPI example: acquires the bus, creates a MasterAccessor, and sends
// a plain write and a command+data transfer.
// For framed transfers, dummy clocks, ScopedAccess, and LCD demos, see
// examples/v2/Advanced/SPIFramed/.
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

lhal::v2::spi::BusHandle spi_bus;

void setup()
{
    (void)lhal::v2::console::begin();
    if (!lhal::v2::Lovyan_Hal.begin().has_value()) {
        LHAL_LOGE("app", "Lovyan_Hal.begin failed");
        return;
    }

    auto bus = lhal::v2::Lovyan_Hal.SPI.acquire(
        lhal::v2::spi::BusConfig{}.setPinClk(PIN_SPI_CLK).setPinMosi(PIN_SPI_MOSI).setPinMiso(PIN_SPI_MISO));
    if (!bus.has_value()) {
        LHAL_LOGE("app", "SPI.acquire failed: %s", lhal::v2::error::toString(bus.error()));
        return;
    }
    spi_bus = *bus;

    auto cfg = lhal::v2::spi::MasterAccessConfig{}.setupWithPinDc(PIN_SPI_DC).setPinCs(PIN_SPI_CS).setFreq(10000000);
    lhal::v2::spi::MasterAccessor dev{spi_bus, cfg};

    static constexpr uint8_t payload[] = {0xA5, 0x5A, 0x3C, 0xC3};
    if (auto r = dev.write(payload, sizeof(payload)); r.has_value()) {
        lhal::v2::console::printf("SPI write: %u bytes\n", static_cast<unsigned>(r.value()));
    } else {
        LHAL_LOGE("app", "SPI write failed: %s", lhal::v2::error::toString(r.error()));
    }

    static constexpr uint8_t data[] = {0x11, 0x22, 0x33};
    if (auto r = dev.writeCommandData(0x9F, lhal::v2::data::ConstDataSpan{data, sizeof(data)}); r.has_value()) {
        lhal::v2::console::print("SPI command+data: sent\n");
    } else {
        LHAL_LOGE("app", "SPI command+data failed: %s", lhal::v2::error::toString(r.error()));
    }
}

void loop()
{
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
    return 0;
}
#endif
