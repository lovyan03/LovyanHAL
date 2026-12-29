// SPDX-License-Identifier: MIT
//
// Standalone Pico SDK dual-core strip-rendering demo:
// - Core 0 owns StripSession and SPI exclusively.
// - Core 0 borrows 2 strips, hands the upper strip's pixel buffer to core 1,
//   renders the lower strip itself, waits for core 1, and commits both strips
//   strictly top-to-bottom.
// - Core 1 only writes pixels into the buffer passed to it and never touches
//   StripSession, SPI, or any HAL object. Core 1 runs for the lifetime of the
//   demo (not stopped).
// - Inter-core handoff uses the Pico SDK SIO FIFO rather than runtime::Event:
//   this bare-metal example has no RTOS or flash-lockout contention on the
//   FIFO, so SIO FIFO provides minimal per-strip handoff latency with hardware
//   SEV/WFE wakeups and zero spinlock overhead.
//
// Build options:
//   - LHAL_BOARD_RP2350_TOUCH_LCD_2  (Waveshare RP2350-Touch-LCD-2)
//   - LHAL_BOARD_PICOSYSTEM          (Pimoroni PicoSystem)
//   - LHAL_DUAL_CORE_STRIPS_USE_CORE1=1 (2 cores, default) or 0 (1 core)
#include <LovyanHAL_v2.hpp>
#include <lhal/v2/hal/display/strip_session.hpp>

#if defined(LHAL_BOARD_PICOSYSTEM) || (!defined(LHAL_BOARD_RP2350_TOUCH_LCD_2) && defined(PIMORONI_PICOSYSTEM))
#include <lhal/v2/boards/pimoroni/picosystem.hpp>
#define LHAL_DEMO_IS_PICOSYSTEM 1
#else
#include <lhal/v2/boards/waveshare/rp2350_touch_lcd_2.hpp>
#define LHAL_DEMO_IS_PICOSYSTEM 0
#endif

#ifndef LHAL_DUAL_CORE_STRIPS_USE_CORE1
#define LHAL_DUAL_CORE_STRIPS_USE_CORE1 1
#endif

#include <hardware/timer.h>
#include <pico/multicore.h>
#include <pico/stdio.h>

#include <atomic>
#include <cstdint>
#include <cstdio>

namespace {

constexpr uint16_t kStripRows      = 8u;
constexpr size_t kPoolBlocks       = 6u;
constexpr uint32_t kPrintEvery     = 30u;
constexpr uint32_t kFifoReadyToken = 0x52445931u;
constexpr uint32_t kFifoCmdRender  = 0x524E4452u;
constexpr uint32_t kFifoDoneToken  = 0x444F4E45u;

// 64-entry unsigned triangle-smoothed wave (0..31) for integer RGB565 shading.
inline uint8_t wave31(uint32_t phase) noexcept
{
    const uint32_t p = phase & 63u;
    return static_cast<uint8_t>((p < 32u) ? p : (63u - p));
}

// Convert 5/6/5 channel values to big-endian RGB565 for ST7789 native_format.
inline uint16_t packRgb565Be(uint8_t r5, uint8_t g6, uint8_t b5) noexcept
{
    const uint16_t v = static_cast<uint16_t>((static_cast<uint16_t>(r5) << 11) | (static_cast<uint16_t>(g6) << 5) | b5);
    return static_cast<uint16_t>((v << 8) | (v >> 8));
}

void renderStrip(void* data, int32_t stride_bytes, uint16_t width, uint16_t height, uint16_t strip_y,
                 uint32_t frame) noexcept
{
    auto* base = static_cast<uint8_t*>(data);
    for (uint16_t dy = 0u; dy < height; ++dy) {
        const uint32_t y = static_cast<uint32_t>(strip_y) + dy;
        auto* row        = reinterpret_cast<uint16_t*>(base + static_cast<int32_t>(dy) * stride_bytes);
        const uint32_t w = wave31(y / 3u + frame);
        for (uint16_t x = 0u; x < width; ++x) {
            const uint32_t t1 = wave31((static_cast<uint32_t>(x) >> 2) + frame);
            const uint32_t t2 = wave31(((static_cast<uint32_t>(x) + y) >> 2) + frame * 2u);
            const uint8_t r5  = static_cast<uint8_t>((t1 + w) >> 1);
            const uint8_t g6  = static_cast<uint8_t>(t2 + w);
            const uint8_t b5  = static_cast<uint8_t>(31u - ((t1 + t2) >> 1));
            row[x]            = packRgb565Be(r5, g6, b5);
        }
    }
}

#if LHAL_DUAL_CORE_STRIPS_USE_CORE1
struct StripJob {
    void* data           = nullptr;
    int32_t stride_bytes = 0;
    uint16_t width       = 0u;
    uint16_t height      = 0u;
    uint16_t strip_y     = 0u;
    uint32_t frame       = 0u;
};

// Explicit core 1 stack (2048 bytes). The SDK does not align it: Arm needs 8 bytes, RISC-V 16.
alignas(16) uint32_t g_core1_stack[512]{};
StripJob g_core1_job{};

void core1Entry()
{
    multicore_fifo_push_blocking(kFifoReadyToken);
    for (;;) {
        const uint32_t cmd = multicore_fifo_pop_blocking();
        if (cmd != kFifoCmdRender) {
            continue;
        }
        std::atomic_thread_fence(std::memory_order_acquire);
        const StripJob job = g_core1_job;
        renderStrip(job.data, job.stride_bytes, job.width, job.height, job.strip_y, job.frame);
        std::atomic_thread_fence(std::memory_order_release);
        multicore_fifo_push_blocking(kFifoDoneToken);
    }
}
#endif

}  // namespace

int main()
{
    stdio_init_all();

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
    scfg.strip_rows  = kStripRows;
    scfg.pool_blocks = kPoolBlocks;
    lhal::v2::display::StripSession session{disp, scfg};
    if (!session) {
        for (;;) {
            lhal::v2::runtime::delayMs(100u);
        }
    }

#if LHAL_DUAL_CORE_STRIPS_USE_CORE1
    multicore_launch_core1_with_stack(&core1Entry, g_core1_stack, sizeof(g_core1_stack));
    (void)multicore_fifo_pop_blocking();
#endif

    uint32_t frame = 0u;
    for (;;) {
        const uint64_t t0 = time_us_64();
        if (session.beginFrame() == LHAL_IF_V2_OK) {
#if LHAL_DUAL_CORE_STRIPS_USE_CORE1
            while (auto top = session.borrow()) {
                if (auto bot = session.borrow()) {
                    g_core1_job = StripJob{
                        top.data(), top.view().raw.stride_bytes, top.width(), top.height(), top.y(), frame,
                    };
                    std::atomic_thread_fence(std::memory_order_release);
                    multicore_fifo_push_blocking(kFifoCmdRender);

                    renderStrip(bot.data(), bot.view().raw.stride_bytes, bot.width(), bot.height(), bot.y(), frame);

                    (void)multicore_fifo_pop_blocking();
                    std::atomic_thread_fence(std::memory_order_acquire);

                    if (top.commit() != LHAL_IF_V2_OK) {
                        break;
                    }
                    if (bot.commit() != LHAL_IF_V2_OK) {
                        break;
                    }
                } else {
                    renderStrip(top.data(), top.view().raw.stride_bytes, top.width(), top.height(), top.y(), frame);
                    if (top.commit() != LHAL_IF_V2_OK) {
                        break;
                    }
                }
            }
#else
            while (auto strip = session.borrow()) {
                renderStrip(strip.data(), strip.view().raw.stride_bytes, strip.width(), strip.height(), strip.y(),
                            frame);
                if (strip.commit() != LHAL_IF_V2_OK) {
                    break;
                }
            }
#endif
            (void)session.endFrame();
        }
        if (session.lastError() != LHAL_IF_V2_OK) {
            break;
        }
        const uint32_t frame_us = static_cast<uint32_t>(time_us_64() - t0);
        if ((frame % kPrintEvery) == 0u) {
            std::printf("[DualCoreStrips] cores=%d frame=%lu frame_us=%lu\n", LHAL_DUAL_CORE_STRIPS_USE_CORE1 ? 2 : 1,
                        static_cast<unsigned long>(frame), static_cast<unsigned long>(frame_us));
        }
        ++frame;
    }

    (void)session.finish();
    for (;;) {
        lhal::v2::runtime::delayMs(100u);
    }
}
