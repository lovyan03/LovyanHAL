// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUse / Display
//
// Platform-independent SPI LCD example:
//   1. Acquire a shared SPI bus (`Lovyan_Hal.SPI.acquire(spi::BusConfig)`).
//      Other SPI devices (e.g. SD card) can share the same `spi::BusHandle`.
//   2. Configure the LCD device separately (`display::SpiPanelConfig`).
//   3. Draw exclusively through `lhal_if::v2::DisplayHandle`.
//
// On ESP-IDF / Arduino-ESP32 3.x, `display::SpiDisplay` automatically uses
// `esp_lcd` on the shared SPI host; on other MCUs (or when switching to
// `display::PortableSpiDisplay` / `-DLHAL_V2_DISABLE_ESP_LCD`), the exact same
// setup and drawing code runs over `lhal::v2::spi::MasterAccessor`.
//
// Wiring (defaults match M5Stack Core BASIC / ST7789-compatible 320x240 LCD):
//   SCLK=18, MOSI=23, MISO=19, CS=14, D/C=27, RST=33, Backlight=32
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif
#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

#include <LovyanHAL.hpp>

#include <cstdint>

namespace {

constexpr uint16_t kWidth  = 320u;
constexpr uint16_t kHeight = 240u;

// SPI bus pins (shared with other SPI peripherals on the same bus)
constexpr lhal::v2::types::gpio_number_t kPinSclk = 18;
constexpr lhal::v2::types::gpio_number_t kPinMosi = 23;
constexpr lhal::v2::types::gpio_number_t kPinMiso = 19;

// LCD device-specific pins
constexpr lhal::v2::types::gpio_number_t kPinCs  = 14;
constexpr lhal::v2::types::gpio_number_t kPinDc  = 27;
constexpr lhal::v2::types::gpio_number_t kPinRst = 33;
constexpr lhal::v2::types::gpio_number_t kPinBl  = 32;

// Pack 8-bit RGB into big-endian RGB565 (native wire order for SPI LCDs).
inline uint16_t rgb565Be(uint8_t r8, uint8_t g8, uint8_t b8)
{
    const uint16_t v =
        static_cast<uint16_t>((static_cast<uint16_t>(r8 & 0xF8u) << 8) | (static_cast<uint16_t>(g8 & 0xFCu) << 3) |
                              (static_cast<uint16_t>(b8) >> 3));
    return static_cast<uint16_t>((v >> 8) | (v << 8));
}

// Backend-neutral drawing: depends ONLY on `display::DisplayHandle` (`lhal_if::v2::DisplayHandle`).
void drawStaticScene(lhal::v2::display::DisplayHandle& disp)
{
    const uint16_t kBg = rgb565Be(20, 26, 40);
    (void)disp.fillRect({0, 0, kWidth, kHeight}, kBg, 0u);

    const uint16_t kBars[8] = {
        rgb565Be(220, 40, 40),    // Red
        rgb565Be(40, 200, 40),    // Green
        rgb565Be(40, 90, 230),    // Blue
        rgb565Be(220, 200, 40),   // Yellow
        rgb565Be(40, 200, 210),   // Cyan
        rgb565Be(210, 50, 200),   // Magenta
        rgb565Be(210, 210, 210),  // Light Gray
        rgb565Be(70, 70, 80),     // Dark Gray
    };
    const uint16_t bar_w = kWidth / 8u;
    for (uint16_t i = 0u; i < 8u; ++i) {
        (void)disp.fillRect({static_cast<uint16_t>(i * bar_w), 0u, bar_w, 96u}, kBars[i], 0u);
    }

    (void)disp.fillRect({0u, 104u, kWidth, 2u}, rgb565Be(140, 160, 200), 0u);
    (void)disp.flush();
}

void drawAnimatedTile(lhal::v2::display::DisplayHandle& disp, uint32_t frame)
{
    constexpr uint16_t kTileW = 48u;
    constexpr uint16_t kTileH = 48u;
    constexpr uint16_t kTileY = 140u;
    constexpr uint16_t kSpan  = kWidth - kTileW - 16u;

    static uint16_t tile_buf[kTileW * kTileH];
    static bool tile_ready = false;
    static uint16_t prev_x = 8u;

    if (!tile_ready) {
        for (uint16_t y = 0u; y < kTileH; ++y) {
            for (uint16_t x = 0u; x < kTileW; ++x) {
                const bool border = (x < 3u || x >= kTileW - 3u || y < 3u || y >= kTileH - 3u);
                const bool chk    = (((x / 8u) + (y / 8u)) & 1u) != 0u;
                tile_buf[y * kTileW + x] =
                    border ? rgb565Be(255, 255, 255) : (chk ? rgb565Be(60, 210, 180) : rgb565Be(36, 52, 82));
            }
        }
        tile_ready = true;
    }

    const uint32_t pos = (frame * 4u) % (kSpan * 2u);
    const uint16_t x   = static_cast<uint16_t>(8u + ((pos < kSpan) ? pos : (kSpan * 2u - pos)));
    if (x != prev_x) {
        (void)disp.fillRect({prev_x, kTileY, kTileW, kTileH}, rgb565Be(20, 26, 40), 0u);
    }

    const lhal::v2::display::ImageConstView view(tile_buf, lhal_if_v2_pixel_format_rgb565_be(), kTileW, kTileH);
    (void)disp.writeRect(x, kTileY, view, 0u);
    (void)disp.flush();
    prev_x = x;
}

void logMemorySummary()
{
#if defined(ESP_PLATFORM)
    const size_t int_free   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dma_free   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    const size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    auto& alloc             = lhal::v2::memory::defaultAllocator();
    LHAL_LOGI("app", "Memory: internal=%u B (dma=%u B), psram=%u B, temp_pool=%s (%u/%u blocks free)",
              static_cast<unsigned>(int_free), static_cast<unsigned>(dma_free), static_cast<unsigned>(psram_free),
              alloc.hasTempPool() ? "ready" : "none", static_cast<unsigned>(alloc.freeTempBlocks()),
              static_cast<unsigned>(lhal::v2::memory::Allocator::tempBlockCount()));
#endif
}

lhal::v2::spi::BusHandle g_spi_bus{};
// Swap to `lhal::v2::display::PortableSpiDisplay` (or build with
// `-DLHAL_V2_DISABLE_ESP_LCD`) to use the pure lhal::v2::spi path with zero
// other code changes.
lhal::v2::display::SpiDisplay g_disp{};
lhal::v2::display::DisplayHandle g_handle{};
uint32_t g_frame = 0u;

}  // namespace

void setup()
{
    (void)lhal::v2::console::begin();
    if (!lhal::v2::Lovyan_Hal.begin().has_value()) {
        LHAL_LOGE("app", "Lovyan_Hal.begin failed");
        return;
    }

    // 1) Acquire the shared SPI bus
    auto bus = lhal::v2::Lovyan_Hal.SPI.acquire(
        lhal::v2::spi::BusConfig{}.setPinClk(kPinSclk).setPinMosi(kPinMosi).setPinMiso(kPinMiso));
    if (!bus.has_value()) {
        LHAL_LOGE("app", "SPI.acquire failed: %s", lhal::v2::error::toString(bus.error()));
        return;
    }
    g_spi_bus = *bus;

    // 2) Configure the LCD panel device on that shared bus
    //    (gpio / allocator left NULL inherit the SPI bus's resource domain)
    const auto cfg = lhal::v2::display::SpiPanelConfig::withDcPin(kPinDc, kWidth, kHeight)
                         .setPinCs(kPinCs)
                         .setPinRst(kPinRst)
                         .setPinBl(kPinBl)
                         .setFreqHz(40000000u)
                         .setBgrOrder(true)
                         .setInvertColor(true);

    if (g_disp.begin(g_spi_bus, cfg) != LHAL_IF_V2_OK) {
        LHAL_LOGE("app", "SpiDisplay::begin failed");
        return;
    }

    g_handle = g_disp.handle();
    drawStaticScene(g_handle);
    lhal::v2::console::print("Display initialized (320x240 RGB565_BE @ 40 MHz)\n");
    logMemorySummary();
}

void loop()
{
    if (g_handle.valid()) {
        drawAnimatedTile(g_handle, g_frame++);
    }
    lhal::v2::runtime::delayMs(33);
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
