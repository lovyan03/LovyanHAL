// SPDX-License-Identifier: MIT
// Portable update and strip-rendering scene using only DisplayHandle,
// StripSession, and TouchPanelHandle (no Web/Emscripten dependencies).
// The pixels are RGB565 big endian. For a display with another native format,
// change packRgb565Be() and the pixel type in renderStrip().
#ifndef LHAL_EXAMPLE_WEB_DEMO_HPP_
#define LHAL_EXAMPLE_WEB_DEMO_HPP_

#include <lhal/v2/hal/display/strip_session.hpp>
#include <lhal_if/v2/image/display.hpp>
#include <lhal_if/v2/input/touch.hpp>
#include <cstdint>

namespace web_demo {

constexpr uint16_t kStripRows    = 8u;
constexpr size_t kPoolBlocks     = 4u;
constexpr int32_t kBoxSize       = 36;
constexpr int32_t kBoxSpeed      = 3;
constexpr int32_t kTouchRadius   = 14;
constexpr int32_t kTouchRadiusSq = kTouchRadius * kTouchRadius;

constexpr uint16_t packRgb565Be(uint8_t r5, uint8_t g6, uint8_t b5) noexcept
{
    const uint16_t v = static_cast<uint16_t>((uint16_t(r5) << 11) | (uint16_t(g6) << 5) | b5);
    return static_cast<uint16_t>((v << 8) | (v >> 8));
}

constexpr uint16_t kColorBg    = packRgb565Be(3u, 8u, 7u);
constexpr uint16_t kColorBox   = packRgb565Be(30u, 48u, 4u);
constexpr uint16_t kColorTouch = packRgb565Be(31u, 14u, 14u);

struct SceneState {
    int32_t box_x = 0, box_y = 0;
    bool touch_down = false;
    int32_t touch_x = 0, touch_y = 0;
};

inline SceneState computeState(uint16_t width, uint16_t height, uint32_t frame, lhal_if::v2::TouchPanelHandle touch) noexcept
{
    SceneState s{};
    const int32_t span = (width > kBoxSize) ? (static_cast<int32_t>(width) - kBoxSize) : 1;
    const int32_t p    = span * 2;
    const int32_t pos  = static_cast<int32_t>((frame * static_cast<uint32_t>(kBoxSpeed)) % static_cast<uint32_t>(p));
    s.box_x            = (pos < span) ? pos : (p - pos);
    s.box_y            = (static_cast<int32_t>(height) - kBoxSize) / 2;
    if (touch) {
        // read() refuses a buffer smaller than the panel's max_points.
        lhal_if_v2_touch_point_t pt[10]{};
        lhal_if_v2_touch_frame_t tf{};
        if (touch.read(pt, tf) == LHAL_IF_V2_OK) {
            if (const auto* c = lhal_if::v2::firstTouchContact(pt, tf.count)) {
                s.touch_down = true;
                s.touch_x    = c->x;
                s.touch_y    = c->y;
            }
        }
    }
    return s;
}

inline void renderStrip(const lhal::v2::display::StripSession::Strip& strip, const SceneState& s) noexcept
{
    auto* base           = static_cast<uint8_t*>(strip.data());
    const int32_t stride = strip.view().raw.stride_bytes;
    const uint16_t x_off = strip.view().raw.x;
    const int32_t ox = strip.x(), oy = strip.y();
    for (uint16_t dy = 0u; dy < strip.height(); ++dy) {
        const int32_t y  = oy + dy;
        auto* row        = reinterpret_cast<uint16_t*>(base + static_cast<int32_t>(dy) * stride) + x_off;
        const bool in_by = (y >= s.box_y) && (y < s.box_y + kBoxSize);
        const int32_t t2 = (y - s.touch_y) * (y - s.touch_y);
        for (uint16_t dx = 0u; dx < strip.width(); ++dx) {
            const int32_t x = ox + dx;
            uint16_t px     = (in_by && x >= s.box_x && x < s.box_x + kBoxSize) ? kColorBox : kColorBg;
            if (s.touch_down && ((x - s.touch_x) * (x - s.touch_x) + t2 <= kTouchRadiusSq)) px = kColorTouch;
            row[dx] = px;
        }
    }
}

inline lhal_if_v2_status_t renderFrame(lhal_if::v2::DisplayHandle display, lhal_if::v2::TouchPanelHandle touch,
                                       uint32_t frame) noexcept
{
    lhal_if_v2_display_info_t info{};
    if (const auto rc = display.getInfo(info); rc != LHAL_IF_V2_OK) return rc;
    const SceneState state = computeState(info.width, info.height, frame, touch);
    lhal::v2::display::StripSession session{display, lhal::v2::display::StripSessionConfig{kStripRows, kPoolBlocks}};
    if (!session) return LHAL_IF_V2_INVALID_STATE;
    if (const auto rc = session.beginFrame(); rc != LHAL_IF_V2_OK) return rc;
    while (auto strip = session.borrow()) {
        renderStrip(strip, state);
        if (const auto rc = strip.commit(); rc != LHAL_IF_V2_OK) {
            (void)session.finish();
            return rc;
        }
    }
    const auto end_rc = session.endFrame();
    const auto fin_rc = session.finish();
    return (end_rc != LHAL_IF_V2_OK) ? end_rc : fin_rc;
}

}  // namespace web_demo
#endif
