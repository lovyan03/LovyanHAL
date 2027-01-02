// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUse / BoardAutoDetect
//
// Auto-detects the current M5Stack board at runtime using `m5stack::AutoBoard`,
// initializes its display and touch controller, fills the screen with a solid
// color, and logs touch points in `loop()`.
//
// Supported targets (via `m5stack::Candidates`):
//   - ESP32    : M5Stack Core (BASIC / GRAY / GO / FIRE), Core2, Tough
//   - ESP32-S3 : M5Stack CoreS3, StopWatch
//   - ESP32-P4 : M5Stack CoreP4X
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif
#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

#include <LovyanHAL.hpp>
#include <lhal/v2/boards/m5stack/candidates.hpp>

#include <cstdint>

namespace {

constexpr uint16_t kMaxTouchPoints = 5u;

lhal::v2::boards::m5stack::AutoBoard g_board;
lhal::v2::display::DisplayHandle g_display{};
lhal::v2::input::TouchPanelHandle g_touch{};

inline uint16_t rgb565ForFormat(lhal_if_v2_pixel_format_t fmt, uint8_t r8, uint8_t g8, uint8_t b8)
{
    const uint16_t le =
        static_cast<uint16_t>((static_cast<uint16_t>(r8 & 0xF8u) << 8) | (static_cast<uint16_t>(g8 & 0xFCu) << 3) |
                              (static_cast<uint16_t>(b8) >> 3));
    if (lhal_if_v2_pixel_format_equals(fmt, lhal_if_v2_pixel_format_rgb565_be())) {
        return static_cast<uint16_t>((le >> 8) | (le << 8));
    }
    return le;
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

}  // namespace

void setup()
{
    (void)lhal::v2::console::begin();

    const auto status = g_board.begin();
    if (status != lhal::v2::boards::AutoDetectStatus::Ok) {
        LHAL_LOGE("app", "AutoBoard::begin failed (status=%d): %s", static_cast<int>(status), g_board.lastError());
        return;
    }

    LHAL_LOGI("app", "Detected board: %s (displays=%u, touches=%u)", g_board.name(),
              static_cast<unsigned>(g_board.displayCount()), static_cast<unsigned>(g_board.touchPanelCount()));

    g_display = g_board.display(0);
    g_touch   = g_board.touchPanelForDisplay(0);
    if (g_touch.valid()) {
        lhal_if_v2_touch_panel_info_t tinfo{};
        const auto trc = g_touch.getInfo(tinfo);
        if (trc != LHAL_IF_V2_OK) {
            LHAL_LOGW("app", "Touch disabled (getInfo err=%d)", static_cast<int>(trc));
            g_touch = {};
        } else if (tinfo.max_points > kMaxTouchPoints) {
            LHAL_LOGW("app", "Touch disabled (max_points=%u exceeds buffer=%u)",
                      static_cast<unsigned>(tinfo.max_points), static_cast<unsigned>(kMaxTouchPoints));
            g_touch = {};
        }
    }

    if (g_display.valid()) {
        lhal_if_v2_display_info_t info{};
        if (g_display.getInfo(info) == LHAL_IF_V2_OK) {
            const uint16_t bg = rgb565ForFormat(info.native_format, 24, 64, 128);
            (void)g_display.fillRect({0, 0, info.width, info.height}, bg, 0u);
            (void)g_display.flush();
            LHAL_LOGI("app", "Display ready: %ux%u", static_cast<unsigned>(info.width),
                      static_cast<unsigned>(info.height));
        }
    }
    logMemorySummary();
}

void loop()
{
    if (g_touch.valid()) {
        lhal_if_v2_touch_point_t points[kMaxTouchPoints]{};
        lhal_if_v2_touch_frame_t frame{};
        if (g_touch.read(points, frame) == LHAL_IF_V2_OK) {
            if (const auto* contact = lhal_if::v2::firstTouchContact(points, frame.count)) {
                LHAL_LOGI("app", "Touch: (%d, %d) count=%u", static_cast<int>(contact->x), static_cast<int>(contact->y),
                          static_cast<unsigned>(frame.count));
            }
        }
    }
    lhal::v2::runtime::delayMs(50);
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
