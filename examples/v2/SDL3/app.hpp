// SPDX-License-Identifier: MIT
// Portable media demo taking only lhal::v2::boards::BoardDevices& (no SDL3 or
// MCU headers), runnable on PC (Sdl3Board) and embedded hardware boards alike.
#ifndef LHAL_EXAMPLE_SDL3_APP_HPP_
#define LHAL_EXAMPLE_SDL3_APP_HPP_

#include <lhal/v2/boards/board.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

namespace sdl3_media_demo {

constexpr uint16_t kWidth        = 320u;
constexpr uint16_t kHeight       = 240u;
constexpr uint32_t kDefaultOutHz = 48000u;
constexpr uint32_t kDefaultInHz  = 16000u;
constexpr size_t kNumZones       = 8u;
constexpr double kTwoPi          = 6.28318530717958647692;

constexpr std::array<double, kNumZones> kNoteHz = {
    523.25,   // C5
    587.33,   // D5
    659.25,   // E5
    698.46,   // F5
    783.99,   // G5
    880.00,   // A5
    987.77,   // B5
    1046.50,  // C6
};

constexpr std::array<uint16_t, kNumZones> kZoneColors = {
    0xD986u, 0xEC84u, 0xE685u, 0x2E8Au, 0x25B7u, 0x337Eu, 0x927Eu, 0xD9F4u,
};

constexpr std::array<uint16_t, kNumZones> kZoneColorsDim = {
    0x58E2u, 0x61C1u, 0x5A21u, 0x1243u, 0x11C8u, 0x114Bu, 0x390Bu, 0x58A8u,
};

struct AppOptions {
    uint32_t frame_delay_ms = 16u;
    bool verbose            = true;
};

struct AppStats {
    uint64_t frames              = 0u;
    uint64_t audio_frames        = 0u;
    uint64_t mic_frames          = 0u;
    uint64_t mic_nonzero_samples = 0u;
    uint64_t touch_active_frames = 0u;
    int32_t mic_max_abs          = 0;
};

inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) noexcept
{
    return static_cast<uint16_t>(((static_cast<uint16_t>(r) & 0xF8u) << 8) | ((static_cast<uint16_t>(g) & 0xFCu) << 3) |
                                 (static_cast<uint16_t>(b) >> 3));
}

inline void putPixelBe(uint8_t* fb, uint16_t x, uint16_t y, uint16_t color) noexcept
{
    if (x >= kWidth || y >= kHeight) {
        return;
    }
    const size_t idx = (static_cast<size_t>(y) * kWidth + x) * 2u;
    fb[idx]          = static_cast<uint8_t>(color >> 8);
    fb[idx + 1u]     = static_cast<uint8_t>(color & 0xFFu);
}

inline void fillRectBe(uint8_t* fb, int x0, int y0, int w, int h, uint16_t color) noexcept
{
    const int x1     = std::min(static_cast<int>(kWidth), x0 + w);
    const int y1     = std::min(static_cast<int>(kHeight), y0 + h);
    const int sx     = std::max(0, x0);
    const int sy     = std::max(0, y0);
    const uint8_t hi = static_cast<uint8_t>(color >> 8);
    const uint8_t lo = static_cast<uint8_t>(color & 0xFFu);
    for (int y = sy; y < y1; ++y) {
        uint8_t* row = fb + static_cast<size_t>(y) * kWidth * 2u;
        for (int x = sx; x < x1; ++x) {
            const size_t off = static_cast<size_t>(x) * 2u;
            row[off]         = hi;
            row[off + 1u]    = lo;
        }
    }
}

template <typename PollFn>
int runMediaApp(lhal::v2::boards::BoardDevices& board, const AppOptions& opts, PollFn&& poll_continue, AppStats& stats)
{
    auto disp = board.display(0);
    if (!disp.valid()) {
        std::printf("display(0) invalid\n");
        return 10;
    }
    auto touch = board.touchPanelForDisplay(0);
    auto out   = board.audioOut(0);
    if (!out.valid()) {
        std::printf("audioOut(0) invalid\n");
        return 11;
    }

    if (const auto* gain = out.extGain(); gain != nullptr) {
        int16_t applied = 0;
        if (gain->set_gain(out.raw.ctx, out.raw.token, -1800, &applied) != LHAL_IF_V2_OK) {
            std::printf("set_gain failed\n");
            return 12;
        }
        if (opts.verbose) {
            std::printf("Audio OUT EXT_GAIN set to %.1f dB\n", static_cast<double>(applied) / 100.0);
        }
    }

    lhal_if_v2_audio_info_t out_info{};
    if (out.getInfo(out_info) != LHAL_IF_V2_OK) {
        std::printf("audioOut getInfo failed\n");
        return 13;
    }
    lhal_if_v2_audio_format_t out_fmt = out_info.default_format;
    out_fmt.sample_format             = LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE;
    lhal_if::v2::AudioOutSession out_session(out, out_fmt);
    if (!out_session.active()) {
        std::printf("AudioOutSession start failed: %d\n", static_cast<int>(out_session.status()));
        return 14;
    }
    const uint32_t out_rate = out_fmt.sample_rate_hz;
    const size_t out_ch     = std::max<size_t>(1u, out_fmt.channels);

    // Optional live microphone capture (visualized only; no speaker loopback).
    auto in = board.audioIn(0);
    lhal_if_v2_audio_info_t in_info{};
    bool mic_ready = false;
    lhal_if_v2_audio_format_t mic_fmt{kDefaultInHz, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    if (in.valid() && in.getInfo(in_info) == LHAL_IF_V2_OK) {
        mic_fmt               = in_info.default_format;
        mic_fmt.sample_format = LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE;
        mic_ready             = true;
    } else if (opts.verbose) {
        std::printf("Mic unavailable (playback-only mode)\n");
    }
    lhal_if::v2::AudioInSession in_session(mic_ready ? in : lhal_if::v2::AudioInHandle{}, mic_fmt);
    const bool mic_active = mic_ready && in_session.active();
    if (opts.verbose) {
        if (mic_active) {
            std::printf("Mic started: %u Hz %u ch S16_LE (no loopback)\n",
                        static_cast<unsigned>(mic_fmt.sample_rate_hz), static_cast<unsigned>(mic_fmt.channels));
        } else if (mic_ready) {
            std::printf("AudioInSession start failed: %d (playback-only mode)\n",
                        static_cast<int>(in_session.status()));
        }
    }

    constexpr size_t kOutChunkFrames    = 512u;
    const lhal_if_v2_pixel_format_t fmt = lhal_if_v2_pixel_format_rgb565_be();
    std::vector<uint8_t> fb(static_cast<size_t>(kWidth) * kHeight * 2u, 0u);
    std::vector<int16_t> pcm(kOutChunkFrames * out_ch, 0);
    size_t pcm_frames = 0u;
    size_t pcm_offset = 0u;
    std::vector<int16_t> mic_buf(512u * std::max<size_t>(1u, mic_fmt.channels), 0);
    std::array<int16_t, kWidth> out_wave{};
    std::array<int16_t, kWidth> mic_wave{};

    double phase          = 0.0;
    double current_hz     = kNoteHz[0];
    double env            = 0.0;
    double mic_peak       = 0.0;
    size_t out_cursor     = 0u;
    size_t mic_cursor     = 0u;
    bool printed_nonzero  = false;
    auto last_report_time = std::chrono::steady_clock::now();

    const uint16_t bg_color   = rgb565(18, 22, 32);
    const uint16_t bar_bg     = rgb565(34, 40, 56);
    const uint16_t bar_fg     = rgb565(80, 210, 255);
    const uint16_t wave_bg    = rgb565(12, 16, 24);
    const uint16_t wave_mid   = rgb565(42, 52, 72);
    const uint16_t out_fg     = rgb565(110, 245, 165);
    const uint16_t mic_fg     = rgb565(90, 215, 255);
    const uint16_t mic_hot_fg = rgb565(255, 195, 70);
    const uint16_t meter_ok   = rgb565(75, 225, 130);
    const uint16_t meter_mid  = rgb565(250, 205, 65);
    const uint16_t meter_hot  = rgb565(255, 90, 90);
    const uint16_t white      = rgb565(255, 255, 255);
    const uint16_t border_dim = rgb565(64, 72, 92);

    if (opts.verbose) {
        std::printf("Demo running: click/drag pitch zones (C5-C6), speak/clap for MIC meter. Close window to quit.\n");
    }

    while (poll_continue()) {
        bool touched  = false;
        int32_t tx    = 0;
        int32_t ty    = 0;
        int touch_idx = -1;

        if (touch.valid()) {
            lhal_if_v2_touch_point_t pt{};
            lhal_if_v2_touch_frame_t tf{};
            if (touch.read(&pt, 1u, tf) == LHAL_IF_V2_OK && tf.count > 0u && pt.pressure > 0u) {
                touched   = true;
                tx        = std::clamp<int32_t>(pt.x, 0, static_cast<int32_t>(kWidth - 1u));
                ty        = std::clamp<int32_t>(pt.y, 0, static_cast<int32_t>(kHeight - 1u));
                touch_idx = std::clamp<int>(static_cast<int>(tx) / static_cast<int>(kWidth / kNumZones), 0,
                                            static_cast<int>(kNumZones - 1u));
                ++stats.touch_active_frames;
            }
        }

        // Feed audio output stream without blocking the UI loop (silent when idle).
        // Uses non-blocking write() directly so providers without CAP_BUFFER_LEVEL work too.
        for (size_t iter = 0u; iter < 8u; ++iter) {
            if (pcm_offset >= pcm_frames) {
                for (size_t i = 0u; i < kOutChunkFrames; ++i) {
                    double target_env = 0.0;
                    double target_hz  = current_hz;
                    if (touched && touch_idx >= 0) {
                        target_hz  = kNoteHz[static_cast<size_t>(touch_idx)];
                        target_env = 0.45;
                    }
                    current_hz = target_hz;
                    env += (target_env - env) * 0.015;
                    phase += (kTwoPi * current_hz) / static_cast<double>(out_rate);
                    if (phase >= kTwoPi) {
                        phase -= kTwoPi;
                    }
                    const double s    = std::sin(phase) * env;
                    const auto sample = static_cast<int16_t>(std::clamp(s * 32767.0, -32767.0, 32767.0));
                    for (size_t ch = 0u; ch < out_ch; ++ch) {
                        pcm[i * out_ch + ch] = sample;
                    }
                    if ((i % 4u) == 0u) {
                        out_wave[out_cursor] = sample;
                        out_cursor           = (out_cursor + 1u) % out_wave.size();
                    }
                }
                pcm_frames = kOutChunkFrames;
                pcm_offset = 0u;
            }
            size_t written = 0u;
            const auto wst = out_session.write(pcm.data() + pcm_offset * out_ch, pcm_frames - pcm_offset, 0u, &written);
            if (wst != LHAL_IF_V2_OK || written == 0u) {
                break;
            }
            pcm_offset += written;
            stats.audio_frames += written;
            if (pcm_offset < pcm_frames) {
                break;
            }
        }

        // Drain live microphone samples non-blockingly for waveform + peak meter.
        // Uses non-blocking read() directly so providers without CAP_BUFFER_LEVEL work too.
        mic_peak *= 0.88;
        if (mic_active) {
            int32_t frame_peak = 0;
            for (size_t iter = 0u; iter < 8u; ++iter) {
                size_t got     = 0u;
                const auto rst = in_session.read(mic_buf.data(), 512u, 0u, &got);
                if (rst != LHAL_IF_V2_OK || got == 0u) {
                    break;
                }
                stats.mic_frames += got;
                const size_t ch = std::max<size_t>(1u, mic_fmt.channels);
                for (size_t i = 0u; i < got; ++i) {
                    const int16_t s = mic_buf[i * ch];
                    const int32_t a = std::abs(static_cast<int32_t>(s));
                    if (s != 0) {
                        ++stats.mic_nonzero_samples;
                    }
                    if (a > frame_peak) {
                        frame_peak = a;
                    }
                    if (a > stats.mic_max_abs) {
                        stats.mic_max_abs = a;
                    }
                    if ((i % 2u) == 0u) {
                        mic_wave[mic_cursor] = s;
                        mic_cursor           = (mic_cursor + 1u) % mic_wave.size();
                    }
                }
            }
            const double norm_peak = std::min(1.0, static_cast<double>(frame_peak) / 32767.0);
            if (norm_peak > mic_peak) {
                mic_peak = norm_peak;
            }
            if (opts.verbose) {
                const auto now = std::chrono::steady_clock::now();
                if ((!printed_nonzero && stats.mic_nonzero_samples > 0u) ||
                    std::chrono::duration_cast<std::chrono::milliseconds>(now - last_report_time).count() >= 2000) {
                    if (stats.mic_nonzero_samples > 0u) {
                        printed_nonzero = true;
                    }
                    std::printf("MIC status: frames=%llu peak=%.3f nonzero=%llu max_abs=%d\n",
                                static_cast<unsigned long long>(stats.mic_frames), mic_peak,
                                static_cast<unsigned long long>(stats.mic_nonzero_samples),
                                static_cast<int>(stats.mic_max_abs));
                    last_report_time = now;
                }
            }
        }

        // Draw RGB565_BE frame.
        fillRectBe(fb.data(), 0, 0, static_cast<int>(kWidth), static_cast<int>(kHeight), bg_color);

        // Animated progress bar at top (y = 6..18).
        fillRectBe(fb.data(), 8, 6, static_cast<int>(kWidth) - 16, 12, bar_bg);
        const int bar_pos = static_cast<int>((stats.frames * 3u) % static_cast<uint64_t>(kWidth - 16u - 48u));
        fillRectBe(fb.data(), 8 + bar_pos, 6, 48, 12, bar_fg);

        // 8 touchable pitch zones (y = 24..116).
        const int zone_w = static_cast<int>(kWidth / kNumZones);
        for (size_t z = 0u; z < kNumZones; ++z) {
            const bool active = (touched && static_cast<int>(z) == touch_idx);
            const int x       = static_cast<int>(z) * zone_w + 2;
            fillRectBe(fb.data(), x, 24, zone_w - 4, 92, active ? kZoneColors[z] : kZoneColorsDim[z]);
            fillRectBe(fb.data(), x, 24, zone_w - 4, 2, active ? white : border_dim);
            fillRectBe(fb.data(), x, 114, zone_w - 4, 2, active ? white : border_dim);
        }

        // OUT waveform strip (y = 122..166).
        fillRectBe(fb.data(), 0, 122, static_cast<int>(kWidth), 44, wave_bg);
        fillRectBe(fb.data(), 0, 144, static_cast<int>(kWidth), 1, wave_mid);
        for (uint16_t x = 0u; x < kWidth; ++x) {
            const size_t idx = (out_cursor + x) % out_wave.size();
            const int dy     = (static_cast<int>(out_wave[idx]) * 18) / 32767;
            const int y      = std::clamp(144 - dy, 123, 164);
            putPixelBe(fb.data(), x, static_cast<uint16_t>(y), out_fg);
            putPixelBe(fb.data(), x, static_cast<uint16_t>(std::min(164, y + 1)), out_fg);
        }

        // MIC live waveform strip (y = 172..222).
        fillRectBe(fb.data(), 0, 172, static_cast<int>(kWidth), 50, wave_bg);
        fillRectBe(fb.data(), 0, 197, static_cast<int>(kWidth), 1, wave_mid);
        const uint16_t active_mic_color = (mic_peak > 0.6) ? mic_hot_fg : mic_fg;
        for (uint16_t x = 0u; x < kWidth; ++x) {
            const size_t idx = (mic_cursor + x) % mic_wave.size();
            const int scaled = std::clamp(static_cast<int>(mic_wave[idx]) * 2, -32767, 32767);
            const int dy     = (scaled * 22) / 32767;
            const int y      = std::clamp(197 - dy, 173, 220);
            putPixelBe(fb.data(), x, static_cast<uint16_t>(y), active_mic_color);
            putPixelBe(fb.data(), x, static_cast<uint16_t>(std::min(220, y + 1)), active_mic_color);
        }

        // MIC peak level meter bar (y = 226..236).
        const int meter_max = static_cast<int>(kWidth) - 16;
        fillRectBe(fb.data(), 8, 226, meter_max, 10, bar_bg);
        const int meter_w = static_cast<int>(std::clamp(mic_peak * 1.5, 0.0, 1.0) * static_cast<double>(meter_max));
        if (meter_w > 0) {
            const int g_w = std::min(meter_w, (meter_max * 60) / 100);
            fillRectBe(fb.data(), 8, 226, g_w, 10, meter_ok);
            if (meter_w > g_w) {
                const int y_end = (meter_max * 85) / 100;
                const int y_w   = std::min(meter_w, y_end) - g_w;
                fillRectBe(fb.data(), 8 + g_w, 226, y_w, 10, meter_mid);
                if (meter_w > y_end) {
                    fillRectBe(fb.data(), 8 + y_end, 226, meter_w - y_end, 10, meter_hot);
                }
            }
        }

        // Touch cursor indicator.
        if (touched) {
            fillRectBe(fb.data(), static_cast<int>(tx) - 8, static_cast<int>(ty) - 1, 17, 3, white);
            fillRectBe(fb.data(), static_cast<int>(tx) - 1, static_cast<int>(ty) - 8, 3, 17, white);
        }

        const lhal_if::v2::ImageConstView view(fb.data(), fmt, kWidth, kHeight);
        if (disp.writeRect(0u, 0u, view) != LHAL_IF_V2_OK || disp.flush() != LHAL_IF_V2_OK) {
            std::printf("display update failed\n");
            return 15;
        }
        ++stats.frames;
        if (opts.frame_delay_ms > 0u) {
            std::this_thread::sleep_for(std::chrono::milliseconds(opts.frame_delay_ms));
        }
    }

    (void)out_session.drain(500000u);
    return 0;
}

}  // namespace sdl3_media_demo

#endif  // LHAL_EXAMPLE_SDL3_APP_HPP_
