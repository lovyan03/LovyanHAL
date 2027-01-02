// SPDX-License-Identifier: MIT
// PC host adapter running the portable BoardDevices media app on Sdl3Board.
#include "app.hpp"

#include <lhal/v2/variants/frameworks/posix/boards/sdl3_board.hpp>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

using lhal::v2::boards::SlotState;
using lhal::v2::variants::frameworks::posix::boards::Sdl3Board;
using lhal::v2::variants::frameworks::posix::boards::Sdl3BoardConfig;

bool parseU64(const char* text, uint64_t* out) noexcept
{
    if (text == nullptr || *text == '\0' || out == nullptr) {
        return false;
    }
    errno        = 0;
    char* end    = nullptr;
    const auto v = std::strtoull(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || v == 0u) {
        return false;
    }
    *out = static_cast<uint64_t>(v);
    return true;
}

void printUsage(const char* prog)
{
    std::fprintf(stderr, "Usage: %s [--headless] [--frames <N>]\n", prog);
}

}  // namespace

int main(int argc, char** argv)
{
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    bool headless       = false;
    uint64_t max_frames = 0u;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--headless") == 0) {
            headless = true;
        } else if (std::strcmp(argv[i], "--frames") == 0) {
            if (i + 1 >= argc || !parseU64(argv[++i], &max_frames)) {
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            printUsage(argv[0]);
            return 2;
        }
    }

    if (headless && max_frames == 0u) {
        max_frames = 5u;
    }

    Sdl3Board board;
    Sdl3BoardConfig cfg{};
    cfg.display.title            = "LovyanHAL SDL3 Media Demo";
    cfg.display.width            = sdl3_media_demo::kWidth;
    cfg.display.height           = sdl3_media_demo::kHeight;
    cfg.display.scale            = 2u;
    cfg.display.hidden           = headless;
    cfg.enable_display           = true;
    cfg.enable_audio_out         = true;
    cfg.enable_audio_in          = true;
    cfg.audio_out.buffer_ms      = 80u;
    cfg.audio_out.default_format = {sdl3_media_demo::kDefaultOutHz, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    cfg.audio_in.buffer_ms       = 120u;
    cfg.audio_in.default_format  = {sdl3_media_demo::kDefaultInHz, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};

    const auto st = board.begin(cfg);
    if (st != LHAL_IF_V2_OK) {
        std::fprintf(stderr, "Sdl3Board::begin failed: %d (%s)\n", static_cast<int>(st), board.lastError());
        return 1;
    }
    if (board.panelState() != SlotState::Ready || board.audioOutState() != SlotState::Ready) {
        std::fprintf(stderr, "Sdl3Board display/audioOut not ready: %s\n", board.lastError());
        board.end();
        return 4;
    }
    if (!headless && board.audioInState() != SlotState::Ready) {
        std::printf("Sdl3Board audioIn not ready: %s\n", board.lastError());
    }

    sdl3_media_demo::AppOptions opts{};
    opts.frame_delay_ms = headless ? 1u : 16u;
    opts.verbose        = !headless;

    sdl3_media_demo::AppStats stats{};
    uint64_t iter = 0u;
    int rc        = sdl3_media_demo::runMediaApp(
        board, opts,
        [&board, &iter, max_frames]() {
            board.pollEvents();
            if (board.quitRequested()) {
                return false;
            }
            if (max_frames > 0u && iter >= max_frames) {
                return false;
            }
            ++iter;
            return true;
        },
        stats);
    board.end();

    if (headless && rc == 0 && (stats.frames != max_frames || stats.audio_frames == 0u)) {
        std::fprintf(stderr, "headless check failed: frames=%llu expected=%llu audio_frames=%llu\n",
                     static_cast<unsigned long long>(stats.frames), static_cast<unsigned long long>(max_frames),
                     static_cast<unsigned long long>(stats.audio_frames));
        rc = 3;
    }

    std::printf(
        "SDL3_DEMO_EXIT rc=%d frames=%llu out_frames=%llu mic_frames=%llu mic_nonzero=%llu mic_max_abs=%d "
        "touch_active_frames=%llu\n",
        rc, static_cast<unsigned long long>(stats.frames), static_cast<unsigned long long>(stats.audio_frames),
        static_cast<unsigned long long>(stats.mic_frames), static_cast<unsigned long long>(stats.mic_nonzero_samples),
        static_cast<int>(stats.mic_max_abs), static_cast<unsigned long long>(stats.touch_active_frames));
    return rc;
}
