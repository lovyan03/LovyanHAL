// SPDX-License-Identifier: MIT
//
// Standalone Pico SDK board demo: draws a moving square strip-by-strip via
// StripSession (single core) and changes its color on touch or button press.
//
// Select the target board by defining one of:
//   - LHAL_BOARD_RP2350_TOUCH_LCD_2  (Waveshare RP2350-Touch-LCD-2)
//   - LHAL_BOARD_PICOSYSTEM          (Pimoroni PicoSystem)
#include <LovyanHAL_v2.hpp>
#include <lhal/v2/hal/display/strip_session.hpp>

#if defined(LHAL_BOARD_PICOSYSTEM) || (!defined(LHAL_BOARD_RP2350_TOUCH_LCD_2) && defined(PIMORONI_PICOSYSTEM))
#include <lhal/v2/boards/pimoroni/picosystem.hpp>
#define LHAL_DEMO_IS_PICOSYSTEM 1
#else
#include <lhal/v2/boards/waveshare/rp2350_touch_lcd_2.hpp>
#define LHAL_DEMO_IS_PICOSYSTEM 0
#endif

#include <cstdint>

namespace {

constexpr uint16_t kBoxSize = 40u;

// RGB565 colors stored in big-endian byte order for ST7789 native_format.
constexpr uint16_t kPaletteBe[] = {
    0x00F8u,  // Red
    0xE007u,  // Green
    0x1F00u,  // Blue
    0xE0FFu,  // Yellow
    0x1FF8u,  // Magenta
    0xFF07u,  // Cyan
};
constexpr uint16_t kBgBe = 0x0800u;  // Dark navy

void renderStrip(const lhal_if::v2::ImageView& view, uint16_t strip_y, int box_x, int box_y, uint16_t box_color_be)
{
    auto* base           = static_cast<uint8_t*>(view.raw.data);
    const int32_t stride = view.raw.stride_bytes;
    const uint16_t w     = view.raw.width;
    const uint16_t h     = view.raw.height;
    for (uint16_t dy = 0u; dy < h; ++dy) {
        const int y    = static_cast<int>(strip_y) + static_cast<int>(dy);
        auto* row      = reinterpret_cast<uint16_t*>(base + static_cast<int32_t>(dy) * stride);
        const bool iny = (y >= box_y && y < box_y + static_cast<int>(kBoxSize));
        for (uint16_t x = 0u; x < w; ++x) {
            const bool inx =
                iny && (static_cast<int>(x) >= box_x && static_cast<int>(x) < box_x + static_cast<int>(kBoxSize));
            row[x] = inx ? box_color_be : kBgBe;
        }
    }
}

}  // namespace

int main()
{
    auto& hal = lhal::v2::getDefaultHal();
#if LHAL_DEMO_IS_PICOSYSTEM
    lhal::v2::boards::pimoroni::PicoSystem board{};
#else
    lhal::v2::boards::waveshare::Rp2350TouchLcd2 board{};
#endif

    if (!board.begin(hal).has_value() || board.displayCount() == 0u) {
        for (;;) {
            lhal::v2::runtime::delayMs(100u);
        }
    }

    auto disp = board.display(0u);
    lhal_if_v2_display_info_t info{};
    if (disp.getInfo(info) != LHAL_IF_V2_OK) {
        for (;;) {
            lhal::v2::runtime::delayMs(100u);
        }
    }

    lhal::v2::display::StripSessionConfig scfg{};
    scfg.strip_rows  = 8u;
    scfg.pool_blocks = 4u;
    lhal::v2::display::StripSession session{disp, scfg};
    if (!session) {
        for (;;) {
            lhal::v2::runtime::delayMs(100u);
        }
    }

    int box_x         = 16;
    int box_y         = 16;
    int vx            = 3;
    int vy            = 2;
    size_t color_idx  = 0u;
    bool prev_touched = false;
    uint8_t prev_btns = 0u;
    (void)prev_touched;
    (void)prev_btns;

    for (;;) {
#if LHAL_DEMO_IS_PICOSYSTEM
        const uint8_t btns = board.readButtons();
        if ((btns & static_cast<uint8_t>(~prev_btns)) != 0u) {
            color_idx = (color_idx + 1u) % (sizeof(kPaletteBe) / sizeof(kPaletteBe[0]));
        }
        prev_btns = btns;
#else
        if (board.touchCount() > 0u) {
            lhal_if_v2_touch_point_t pt{};
            lhal_if_v2_touch_frame_t frame{};
            if (board.touch(0u).read(&pt, 1u, frame) == LHAL_IF_V2_OK) {
                const bool touched = (frame.count > 0u);
                if (touched && !prev_touched) {
                    color_idx = (color_idx + 1u) % (sizeof(kPaletteBe) / sizeof(kPaletteBe[0]));
                }
                prev_touched = touched;
            }
        }
#endif

        box_x += vx;
        box_y += vy;
        if (box_x <= 0 || box_x + static_cast<int>(kBoxSize) >= static_cast<int>(info.width)) {
            vx = -vx;
        }
        if (box_y <= 0 || box_y + static_cast<int>(kBoxSize) >= static_cast<int>(info.height)) {
            vy = -vy;
        }

        if (session.beginFrame() == LHAL_IF_V2_OK) {
            while (auto strip = session.borrow()) {
                renderStrip(strip.view(), strip.y(), box_x, box_y, kPaletteBe[color_idx]);
                if (strip.commit() != LHAL_IF_V2_OK) {
                    break;
                }
            }
            (void)session.endFrame();
        }
        // An error stays in the session: stop here instead of drawing nothing.
        if (session.lastError() != LHAL_IF_V2_OK) {
            break;
        }
        lhal::v2::runtime::delayMs(16u);
    }
    (void)session.finish();
    for (;;) {
        lhal::v2::runtime::delayMs(100u);
    }
}
