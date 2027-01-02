// SPDX-License-Identifier: MIT
// Native compile & contract tests for Sdl3AudioOut, Sdl3AudioIn, and Sdl3Board
// using minimal local SDL3 stubs.
#include <gtest/gtest.h>
#include <lhal/v2/variants/frameworks/posix/boards/sdl3_board.hpp>
#include <lhal/v2/variants/frameworks/posix/hal/audio/sdl3_audio.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct SDL_Window {
    uint32_t id = 0u;
    std::string title;
    int w                 = 0;
    int h                 = 0;
    SDL_WindowFlags flags = 0u;
};

struct SDL_Renderer {
    SDL_Window* window = nullptr;
    int present_calls  = 0;
};

struct SDL_Texture {
    SDL_Renderer* renderer = nullptr;
    int w                  = 0;
    int h                  = 0;
    int update_calls       = 0;
    std::vector<uint8_t> pixels;
};

struct SDL_AudioStream {
    std::recursive_mutex mtx;
    SDL_AudioDeviceID devid         = 0u;
    SDL_AudioSpec spec              = {};
    bool paused                     = true;
    bool flushed                    = false;
    float gain                      = 1.0f;
    SDL_AudioStreamCallback get_cb  = nullptr;
    void* get_ud                    = nullptr;
    SDL_AudioStreamCallback put_cb  = nullptr;
    void* put_ud                    = nullptr;
    bool cleared_get_before_destroy = false;
    bool cleared_put_before_destroy = false;
    std::deque<uint8_t> data;
    std::deque<uint8_t> flushed_pending;
};

namespace {

constexpr SDL_AudioDeviceID kFakePlaybackId  = 100u;
constexpr SDL_AudioDeviceID kFakeRecordingId = 200u;

struct FakeSdlAudioState {
    std::mutex mtx;
    int audio_ref_count     = 0;
    int video_ref_count     = 0;
    uint32_t next_window_id = 1u;
    int active_windows      = 0;
    int active_renderers    = 0;
    int active_textures     = 0;
    int active_streams      = 0;
    int destroyed_streams   = 0;
    int flushed_count       = 0;
    bool last_cleared_get   = false;
    bool last_cleared_put   = false;
    float last_gain         = 1.0f;

    bool fail_init_audio  = false;
    bool fail_init_video  = false;
    bool fail_open_stream = false;
    bool fail_set_gain    = false;
    bool fail_resume      = false;
    bool fail_put         = false;
    bool fail_get         = false;
    bool fail_queued      = false;
    bool fail_available   = false;
    bool fail_flush       = false;

    SDL_AudioStream* last_out_stream = nullptr;
    SDL_AudioStream* last_in_stream  = nullptr;
    std::deque<SDL_Event> events;
    std::function<void(SDL_AudioStream*)> on_get_queued;
    std::function<void(SDL_AudioStream*)> on_get_available;

    void reset()
    {
        std::lock_guard<std::mutex> lock(mtx);
        audio_ref_count   = 0;
        video_ref_count   = 0;
        next_window_id    = 1u;
        active_windows    = 0;
        active_renderers  = 0;
        active_textures   = 0;
        active_streams    = 0;
        destroyed_streams = 0;
        flushed_count     = 0;
        last_cleared_get  = false;
        last_cleared_put  = false;
        last_gain         = 1.0f;
        fail_init_audio   = false;
        fail_init_video   = false;
        fail_open_stream  = false;
        fail_set_gain     = false;
        fail_resume       = false;
        fail_put          = false;
        fail_get          = false;
        fail_queued       = false;
        fail_available    = false;
        fail_flush        = false;
        last_out_stream   = nullptr;
        last_in_stream    = nullptr;
        events.clear();
        on_get_queued    = nullptr;
        on_get_available = nullptr;
    }
};

FakeSdlAudioState g_sdl;

// Match real SDL3: hold stream recursive mutex across callback; invoke get_cb
// before consuming bytes.
void simulateConsume(SDL_AudioStream* stream, size_t max_bytes, bool trigger_cb = true)
{
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    if (trigger_cb && stream->get_cb != nullptr) {
        stream->get_cb(stream->get_ud, stream, static_cast<int>(max_bytes), static_cast<int>(max_bytes));
    }
    const size_t n = (max_bytes < stream->data.size()) ? max_bytes : stream->data.size();
    for (size_t i = 0u; i < n; ++i) {
        stream->data.pop_front();
    }
    const size_t rem = max_bytes - n;
    const size_t nf  = (rem < stream->flushed_pending.size()) ? rem : stream->flushed_pending.size();
    for (size_t i = 0u; i < nf; ++i) {
        stream->flushed_pending.pop_front();
    }
    // Notify once more after bytes actually drained so waiters never rely solely on 5ms polling.
    if (trigger_cb && stream->get_cb != nullptr) {
        stream->get_cb(stream->get_ud, stream, 0, 0);
    }
}

void simulateProduce(SDL_AudioStream* stream, const uint8_t* bytes, size_t len, bool trigger_cb = true)
{
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->data.insert(stream->data.end(), bytes, bytes + len);
    if (trigger_cb && stream->put_cb != nullptr) {
        stream->put_cb(stream->put_ud, stream, static_cast<int>(len), static_cast<int>(len));
    }
}

void pushFlushedPending(SDL_AudioStream* stream, size_t bytes)
{
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    for (size_t i = 0u; i < bytes; ++i) {
        stream->flushed_pending.push_back(0u);
    }
}

}  // namespace

extern "C" {

bool SDL_InitSubSystem(uint32_t flags)
{
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    if ((flags & SDL_INIT_AUDIO) != 0u) {
        if (g_sdl.fail_init_audio) {
            return false;
        }
        ++g_sdl.audio_ref_count;
    }
    if ((flags & SDL_INIT_VIDEO) != 0u) {
        if (g_sdl.fail_init_video) {
            return false;
        }
        ++g_sdl.video_ref_count;
    }
    return true;
}

void SDL_QuitSubSystem(uint32_t flags)
{
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    if ((flags & SDL_INIT_AUDIO) != 0u && g_sdl.audio_ref_count > 0) {
        --g_sdl.audio_ref_count;
    }
    if ((flags & SDL_INIT_VIDEO) != 0u && g_sdl.video_ref_count > 0) {
        --g_sdl.video_ref_count;
    }
}

SDL_Window* SDL_CreateWindow(const char* title, int w, int h, SDL_WindowFlags flags)
{
    auto* win  = new SDL_Window{};
    win->title = title ? title : "";
    win->w     = w;
    win->h     = h;
    win->flags = flags;
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    win->id = g_sdl.next_window_id++;
    ++g_sdl.active_windows;
    return win;
}

void SDL_DestroyWindow(SDL_Window* window)
{
    if (window != nullptr) {
        std::lock_guard<std::mutex> lock(g_sdl.mtx);
        --g_sdl.active_windows;
    }
    delete window;
}

uint32_t SDL_GetWindowID(SDL_Window* window)
{
    return window ? window->id : 0u;
}

bool SDL_GetWindowSize(SDL_Window* window, int* w, int* h)
{
    if (window == nullptr) return false;
    if (w != nullptr) *w = window->w;
    if (h != nullptr) *h = window->h;
    return true;
}

bool SDL_SetWindowSize(SDL_Window* window, int w, int h)
{
    if (window == nullptr) return false;
    window->w = w;
    window->h = h;
    return true;
}

SDL_Renderer* SDL_CreateRenderer(SDL_Window* window, const char* /*name*/)
{
    auto* r   = new SDL_Renderer{};
    r->window = window;
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    ++g_sdl.active_renderers;
    return r;
}

void SDL_DestroyRenderer(SDL_Renderer* renderer)
{
    if (renderer != nullptr) {
        std::lock_guard<std::mutex> lock(g_sdl.mtx);
        --g_sdl.active_renderers;
    }
    delete renderer;
}

SDL_Texture* SDL_CreateTexture(SDL_Renderer* renderer, uint32_t /*format*/, int /*access*/, int w, int h)
{
    auto* t     = new SDL_Texture{};
    t->renderer = renderer;
    t->w        = w;
    t->h        = h;
    t->pixels.assign(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u, 0u);
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    ++g_sdl.active_textures;
    return t;
}

void SDL_DestroyTexture(SDL_Texture* texture)
{
    if (texture != nullptr) {
        std::lock_guard<std::mutex> lock(g_sdl.mtx);
        --g_sdl.active_textures;
    }
    delete texture;
}

bool SDL_SetTextureScaleMode(SDL_Texture* texture, int /*scaleMode*/)
{
    return texture != nullptr;
}

bool SDL_UpdateTexture(SDL_Texture* texture, const void* /*rect*/, const void* pixels, int pitch)
{
    if (texture == nullptr || pixels == nullptr || pitch <= 0) return false;
    const auto* src = static_cast<const uint8_t*>(pixels);
    const size_t rb = static_cast<size_t>(texture->w) * 4u;
    for (int y = 0; y < texture->h; ++y) {
        std::memcpy(texture->pixels.data() + static_cast<size_t>(y) * rb,
                    src + static_cast<size_t>(y) * static_cast<size_t>(pitch), rb);
    }
    ++texture->update_calls;
    return true;
}

bool SDL_SetTextureColorMod(SDL_Texture* texture, uint8_t /*r*/, uint8_t /*g*/, uint8_t /*b*/)
{
    return texture != nullptr;
}

bool SDL_SetRenderDrawColor(SDL_Renderer* renderer, uint8_t /*r*/, uint8_t /*g*/, uint8_t /*b*/, uint8_t /*a*/)
{
    return renderer != nullptr;
}

bool SDL_RenderClear(SDL_Renderer* renderer)
{
    return renderer != nullptr;
}

bool SDL_RenderTextureRotated(SDL_Renderer* renderer, SDL_Texture* texture, const void* /*srcrect*/,
                              const void* /*dstrect*/, double /*angle*/, const void* /*center*/, SDL_FlipMode /*flip*/)
{
    return renderer != nullptr && texture != nullptr;
}

bool SDL_RenderPresent(SDL_Renderer* renderer)
{
    if (renderer == nullptr) return false;
    ++renderer->present_calls;
    return true;
}

bool SDL_PollEvent(SDL_Event* event)
{
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    if (g_sdl.events.empty()) return false;
    if (event != nullptr) *event = g_sdl.events.front();
    g_sdl.events.pop_front();
    return true;
}

bool SDL_IsAudioDevicePlayback(SDL_AudioDeviceID devid)
{
    return devid == SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK || devid == kFakePlaybackId;
}

SDL_AudioStream* SDL_OpenAudioDeviceStream(SDL_AudioDeviceID devid, const SDL_AudioSpec* spec,
                                           SDL_AudioStreamCallback callback, void* userdata)
{
    std::lock_guard<std::mutex> lock(g_sdl.mtx);
    if (g_sdl.fail_open_stream || spec == nullptr) {
        return nullptr;
    }
    auto* s  = new SDL_AudioStream{};
    s->devid = devid;
    s->spec  = *spec;
    if (SDL_IsAudioDevicePlayback(devid)) {
        s->get_cb             = callback;
        s->get_ud             = userdata;
        g_sdl.last_out_stream = s;
    } else {
        s->put_cb            = callback;
        s->put_ud            = userdata;
        g_sdl.last_in_stream = s;
    }
    ++g_sdl.active_streams;
    return s;
}

bool SDL_SetAudioStreamGetCallback(SDL_AudioStream* stream, SDL_AudioStreamCallback callback, void* userdata)
{
    if (stream == nullptr) return false;
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    if (callback == nullptr && stream->get_cb != nullptr) {
        stream->cleared_get_before_destroy = true;
    }
    stream->get_cb = callback;
    stream->get_ud = userdata;
    return true;
}

bool SDL_SetAudioStreamPutCallback(SDL_AudioStream* stream, SDL_AudioStreamCallback callback, void* userdata)
{
    if (stream == nullptr) return false;
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    if (callback == nullptr && stream->put_cb != nullptr) {
        stream->cleared_put_before_destroy = true;
    }
    stream->put_cb = callback;
    stream->put_ud = userdata;
    return true;
}

void SDL_DestroyAudioStream(SDL_AudioStream* stream)
{
    if (stream == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(g_sdl.mtx);
        g_sdl.last_cleared_get = stream->cleared_get_before_destroy;
        g_sdl.last_cleared_put = stream->cleared_put_before_destroy;
        if (g_sdl.last_out_stream == stream) g_sdl.last_out_stream = nullptr;
        if (g_sdl.last_in_stream == stream) g_sdl.last_in_stream = nullptr;
        --g_sdl.active_streams;
        ++g_sdl.destroyed_streams;
    }
    delete stream;
}

bool SDL_ResumeAudioStreamDevice(SDL_AudioStream* stream)
{
    if (stream == nullptr) return false;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_resume) return false;
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->paused = false;
    return true;
}

bool SDL_PauseAudioStreamDevice(SDL_AudioStream* stream)
{
    if (stream == nullptr) return false;
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->paused = true;
    return true;
}

bool SDL_SetAudioStreamGain(SDL_AudioStream* stream, float gain)
{
    if (stream == nullptr) return false;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_set_gain) return false;
        g_sdl.last_gain = gain;
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->gain = gain;
    return true;
}

float SDL_GetAudioStreamGain(SDL_AudioStream* stream)
{
    if (stream == nullptr) return -1.0f;
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    return stream->gain;
}

bool SDL_PutAudioStreamData(SDL_AudioStream* stream, const void* buf, int len)
{
    if (stream == nullptr || (len > 0 && buf == nullptr) || len < 0) return false;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_put) return false;
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    const auto* bytes = static_cast<const uint8_t*>(buf);
    stream->data.insert(stream->data.end(), bytes, bytes + static_cast<size_t>(len));
    return true;
}

int SDL_GetAudioStreamData(SDL_AudioStream* stream, void* buf, int len)
{
    if (stream == nullptr || (len > 0 && buf == nullptr) || len < 0) return -1;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_get) return -1;
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    const size_t want = static_cast<size_t>(len);
    const size_t n    = (want < stream->data.size()) ? want : stream->data.size();
    auto* dst         = static_cast<uint8_t*>(buf);
    for (size_t i = 0u; i < n; ++i) {
        dst[i] = stream->data.front();
        stream->data.pop_front();
    }
    return static_cast<int>(n);
}

int SDL_GetAudioStreamQueued(SDL_AudioStream* stream)
{
    if (stream == nullptr) return -1;
    std::function<void(SDL_AudioStream*)> hook;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_queued) return -1;
        hook = g_sdl.on_get_queued;
    }
    if (hook) {
        hook(stream);
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    return static_cast<int>(stream->data.size());
}

int SDL_GetAudioStreamAvailable(SDL_AudioStream* stream)
{
    if (stream == nullptr) return -1;
    std::function<void(SDL_AudioStream*)> hook;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_available) return -1;
        hook = g_sdl.on_get_available;
    }
    if (hook) {
        hook(stream);
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    return static_cast<int>(stream->data.size() + stream->flushed_pending.size());
}

bool SDL_FlushAudioStream(SDL_AudioStream* stream)
{
    if (stream == nullptr) return false;
    {
        std::lock_guard<std::mutex> glock(g_sdl.mtx);
        if (g_sdl.fail_flush) return false;
        ++g_sdl.flushed_count;
    }
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->flushed = true;
    return true;
}

bool SDL_ClearAudioStream(SDL_AudioStream* stream)
{
    if (stream == nullptr) return false;
    std::lock_guard<std::recursive_mutex> lock(stream->mtx);
    stream->data.clear();
    stream->flushed_pending.clear();
    return true;
}

}  // extern "C"

namespace {

using lhal::v2::boards::BoardDevices;
using lhal::v2::boards::SlotState;
using lhal::v2::variants::frameworks::posix::audio::Sdl3AudioIn;
using lhal::v2::variants::frameworks::posix::audio::Sdl3AudioInConfig;
using lhal::v2::variants::frameworks::posix::audio::Sdl3AudioOut;
using lhal::v2::variants::frameworks::posix::audio::Sdl3AudioOutConfig;
using lhal::v2::variants::frameworks::posix::boards::Sdl3Board;
using lhal::v2::variants::frameworks::posix::boards::Sdl3BoardConfig;

class Sdl3AudioTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        g_sdl.reset();
    }
    void TearDown() override
    {
        EXPECT_EQ(g_sdl.active_streams, 0);
        EXPECT_EQ(g_sdl.active_windows, 0);
        EXPECT_EQ(g_sdl.active_renderers, 0);
        EXPECT_EQ(g_sdl.active_textures, 0);
        EXPECT_EQ(g_sdl.audio_ref_count, 0);
        EXPECT_EQ(g_sdl.video_ref_count, 0);
    }
};

// Shared user-code path taking only BoardDevices& (identical on hardware and SDL3).
lhal_if_v2_status_t runCommonMediaApp(BoardDevices& board)
{
    auto disp = board.display(0);
    if (!disp.valid()) return LHAL_IF_V2_NOT_CONNECTED;
    auto st = disp.fillRect(lhal_if_v2_image_rect_t{0u, 0u, 16u, 16u}, 0x12345678u);
    if (st != LHAL_IF_V2_OK) return st;
    st = disp.flush();
    if (st != LHAL_IF_V2_OK) return st;

    auto touch = board.touchPanelForDisplay(0);
    if (!touch.valid()) return LHAL_IF_V2_NOT_CONNECTED;
    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};
    st = touch.read(&pt, 1u, frame);
    if (st != LHAL_IF_V2_OK) return st;

    auto out = board.audioOut(0);
    if (!out.valid()) return LHAL_IF_V2_NOT_CONNECTED;
    lhal_if_v2_audio_info_t out_info{};
    st = out.getInfo(out_info);
    if (st != LHAL_IF_V2_OK) return st;
    {
        lhal_if::v2::AudioOutSession session(out, out_info.default_format);
        if (!session.active()) return session.status();
        int16_t tone[8] = {100, -100, 200, -200, 300, -300, 400, -400};
        size_t written  = 0u;
        st              = session.write(tone, 4u, 0u, &written);
        if (st != LHAL_IF_V2_OK || written != 4u) return LHAL_IF_V2_IO_ERROR;
    }

    auto in = board.audioIn(0);
    if (!in.valid()) return LHAL_IF_V2_NOT_CONNECTED;
    lhal_if_v2_audio_info_t in_info{};
    st = in.getInfo(in_info);
    if (st != LHAL_IF_V2_OK) return st;
    {
        lhal_if::v2::AudioInSession session(in, in_info.default_format);
        if (!session.active()) return session.status();
        int16_t buf[4]{};
        size_t got = 0u;
        st         = session.read(buf, 4u, 0u, &got);
        if (st != LHAL_IF_V2_WOULD_BLOCK) return st;
    }
    return LHAL_IF_V2_OK;
}

TEST_F(Sdl3AudioTest, OutConfigAndDirectionValidation)
{
    Sdl3AudioOut out;
    Sdl3AudioOutConfig cfg{};
    cfg.device_id = 0u;
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_FALSE(out.handle().valid());

    // Wrong-direction default and concrete device IDs rejected cleanly.
    cfg.device_id = SDL_AUDIO_DEVICE_DEFAULT_RECORDING;
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(g_sdl.audio_ref_count, 0);

    cfg.device_id = kFakeRecordingId;
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(g_sdl.audio_ref_count, 0);

    // Concrete playback ID accepted and opens playback stream (get_cb).
    cfg.device_id = kFakePlaybackId;
    ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
    auto h = out.handle();
    ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
    EXPECT_NE(g_sdl.last_out_stream, nullptr);
    EXPECT_EQ(g_sdl.last_in_stream, nullptr);
    bool stopped = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    out.end();

    cfg.device_id = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    cfg.buffer_ms = 0u;
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);

    cfg.buffer_ms                    = 50u;
    cfg.default_format.sample_format = LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_3LE;
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_UNSUPPORTED);

    g_sdl.fail_init_audio = true;
    cfg.default_format    = {48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    EXPECT_EQ(out.begin(cfg), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(g_sdl.audio_ref_count, 0);

    // Input direction checks.
    g_sdl.fail_init_audio = false;
    Sdl3AudioIn in;
    Sdl3AudioInConfig icfg{};
    icfg.device_id = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    EXPECT_EQ(in.begin(icfg), LHAL_IF_V2_INVALID_ARGUMENT);
    icfg.device_id = kFakePlaybackId;
    EXPECT_EQ(in.begin(icfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(g_sdl.audio_ref_count, 0);
    icfg.device_id = kFakeRecordingId;
    ASSERT_EQ(in.begin(icfg), LHAL_IF_V2_OK);
    auto ih = in.handle();
    ASSERT_EQ(ih.start(icfg.default_format), LHAL_IF_V2_OK);
    EXPECT_NE(g_sdl.last_in_stream, nullptr);
    EXPECT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
    in.end();
}

TEST_F(Sdl3AudioTest, OutStartRollbackAndContractBoundaries)
{
    Sdl3AudioOut out;
    Sdl3AudioOutConfig cfg{};
    cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    cfg.buffer_ms      = 10u;  // 10 frames = 40 bytes
    ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
    auto h = out.handle();
    ASSERT_TRUE(h.valid());

    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    EXPECT_EQ(info.caps, static_cast<uint32_t>(LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN |
                                               LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN));

    // STOPPED state rejects write/writableFrames/drain/stop.
    size_t out_n = 77u;
    int16_t pcm[4]{};
    EXPECT_EQ(h.write(pcm, 1u, 0u, &out_n), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(out_n, 0u);
    out_n = 77u;
    EXPECT_EQ(h.writableFrames(out_n), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(out_n, 0u);
    const auto* drain = h.extDrain();
    ASSERT_NE(drain, nullptr);
    EXPECT_EQ(drain->drain(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_INVALID_STATE);
    bool stopped = true;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(stopped);

    // Invalid and unsupported formats leave STOPPED.
    EXPECT_EQ(h.raw.ops->start(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    lhal_if_v2_audio_format_t bad_fmt{48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S24_LE, 2u, 0u};
    EXPECT_EQ(h.start(bad_fmt), LHAL_IF_V2_UNSUPPORTED);
    lhal_if_v2_audio_format_t bad_ch{48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 9u, 0u};
    EXPECT_EQ(h.start(bad_ch), LHAL_IF_V2_UNSUPPORTED);

    // Open / gain / resume failures roll back cleanly.
    g_sdl.fail_open_stream = true;
    EXPECT_EQ(h.start(cfg.default_format), LHAL_IF_V2_IO_ERROR);
    g_sdl.fail_open_stream = false;

    g_sdl.fail_set_gain = true;
    EXPECT_EQ(h.start(cfg.default_format), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(g_sdl.active_streams, 0);
    g_sdl.fail_set_gain = false;

    g_sdl.fail_resume = true;
    EXPECT_EQ(h.start(cfg.default_format), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(g_sdl.active_streams, 0);
    g_sdl.fail_resume = false;

    ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
    EXPECT_EQ(h.start(cfg.default_format), LHAL_IF_V2_INVALID_STATE);

    // NULL frames with non-zero count and mulOverflow return INVALID_ARGUMENT.
    out_n = 77u;
    EXPECT_EQ(h.write(nullptr, 2u, 0u, &out_n), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(out_n, 0u);
    out_n = 77u;
    EXPECT_EQ(h.write(pcm, std::numeric_limits<size_t>::max(), 0u, &out_n), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(out_n, 0u);

    stopped = true;
    EXPECT_EQ(h.stop(&stopped, 0x1u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_FALSE(stopped);

    EXPECT_EQ(h.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    EXPECT_TRUE(g_sdl.last_cleared_get);

    // Stale token after end() returns CLOSED and zeros out_frames/out_stopped.
    out.end();
    EXPECT_EQ(h.getInfo(info), LHAL_IF_V2_CLOSED);
    out_n = 55u;
    EXPECT_EQ(h.write(pcm, 1u, 0u, &out_n), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(out_n, 0u);
    out_n = 55u;
    EXPECT_EQ(h.writableFrames(out_n), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(out_n, 0u);
    uint8_t raw_stopped = 1u;
    EXPECT_EQ(h.raw.ops->stop(h.raw.ctx, h.raw.token, LHAL_IF_V2_AUDIO_STOP_NONE, &raw_stopped), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(raw_stopped, 0u);
    EXPECT_EQ(h.queryExt(LHAL_IF_V2_AUDIO_EXT_GAIN), nullptr);
}

TEST_F(Sdl3AudioTest, OutWriteBlockingAndDrainAndGain)
{
    Sdl3AudioOut out;
    Sdl3AudioOutConfig cfg{};
    cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    cfg.buffer_ms      = 10u;  // 10 frames (40 bytes)
    ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
    auto h = out.handle();

    // EXT_GAIN works before start() and persists into start().
    const auto* gain = h.extGain();
    ASSERT_NE(gain, nullptr);
    lhal_if_v2_audio_gain_range_t range{};
    ASSERT_EQ(gain->get_range(h.raw.ctx, h.raw.token, &range), LHAL_IF_V2_OK);
    EXPECT_EQ(range.min_centi_db, -6000);
    EXPECT_EQ(range.max_centi_db, 0);

    int16_t applied = 123;
    ASSERT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, -7000, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, -6000);
    ASSERT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, 500, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, 0);
    ASSERT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, -600, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, -600);

    ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
    EXPECT_NEAR(static_cast<double>(g_sdl.last_gain), static_cast<double>(std::pow(10.0f, -600.0f / 2000.0f)), 1e-4);

    // Failed set_gain/set_mute must not mutate cached state.
    g_sdl.fail_set_gain = true;
    EXPECT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, -1200, &applied), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(gain->set_mute(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_IO_ERROR);
    g_sdl.fail_set_gain = false;
    int16_t cur_gain    = 0;
    uint8_t cur_mute    = 1u;
    EXPECT_EQ(gain->get_gain(h.raw.ctx, h.raw.token, &cur_gain), LHAL_IF_V2_OK);
    EXPECT_EQ(cur_gain, -600);
    EXPECT_EQ(gain->get_mute(h.raw.ctx, h.raw.token, &cur_mute), LHAL_IF_V2_OK);
    EXPECT_EQ(cur_mute, 0u);

    // Mute sets SDL gain to 0.0f.
    ASSERT_EQ(gain->set_mute(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_FLOAT_EQ(g_sdl.last_gain, 0.0f);

    // drain(0) on empty stream returns OK without calling SDL_FlushAudioStream.
    const auto* drain = h.extDrain();
    ASSERT_NE(drain, nullptr);
    EXPECT_EQ(drain->drain(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(g_sdl.flushed_count, 0);

    // drain(0) with queued==0 && flushed_pending>0 returns WOULD_BLOCK without flushing.
    SDL_AudioStream* s = g_sdl.last_out_stream;
    ASSERT_NE(s, nullptr);
    pushFlushedPending(s, 8u);
    EXPECT_EQ(drain->drain(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(g_sdl.flushed_count, 0);
    simulateConsume(s, 8u, false);

    // Zero-frame write returns OK.
    size_t written = 99u;
    EXPECT_EQ(h.write(nullptr, 0u, 0u, &written), LHAL_IF_V2_OK);
    EXPECT_EQ(written, 0u);

    // Short write fills up to 10-frame cap, next non-blocking write returns WOULD_BLOCK.
    std::vector<int16_t> samples(16u * 2u, 42);
    ASSERT_EQ(h.write(samples.data(), 16u, 0u, &written), LHAL_IF_V2_OK);
    EXPECT_EQ(written, 10u);

    size_t writable = 99u;
    ASSERT_EQ(h.writableFrames(writable), LHAL_IF_V2_OK);
    EXPECT_EQ(writable, 0u);
    EXPECT_EQ(h.write(samples.data(), 2u, 0u, &written), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(h.write(samples.data(), 2u, 15000u, &written), LHAL_IF_V2_TIMEOUT_ERROR);

    // Blocking write woken by simulated consumer thread (join BEFORE ASSERT).
    std::thread consumer([s]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        simulateConsume(s, 16u);  // 4 frames
    });
    const auto w_st = h.write(samples.data(), 8u, 500000u, &written);
    consumer.join();
    ASSERT_EQ(w_st, LHAL_IF_V2_OK);
    EXPECT_EQ(written, 4u);

    // EXT_DRAIN: flushes once when queued > 0, timeout leaves RUNNING, consumer wakes drain.
    EXPECT_EQ(drain->drain(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(g_sdl.flushed_count, 1);
    EXPECT_EQ(drain->drain(h.raw.ctx, h.raw.token, 15000u), LHAL_IF_V2_TIMEOUT_ERROR);
    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_RUNNING);

    std::thread drainer([s]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        simulateConsume(s, 40u);
    });
    const auto d_st = drain->drain(h.raw.ctx, h.raw.token, 500000u);
    drainer.join();
    EXPECT_EQ(d_st, LHAL_IF_V2_OK);

    bool stopped = false;
    EXPECT_EQ(h.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
}

TEST_F(Sdl3AudioTest, InReadBlockingAndOverrunDropOldest)
{
    Sdl3AudioIn in;
    Sdl3AudioInConfig cfg{};
    cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    cfg.buffer_ms      = 4u;  // 4 frames (8 bytes)
    ASSERT_EQ(in.begin(cfg), LHAL_IF_V2_OK);
    auto h = in.handle();

    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.caps, static_cast<uint32_t>(LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN));
    EXPECT_EQ(h.queryExt(LHAL_IF_V2_AUDIO_EXT_DRAIN), nullptr);

    // STOPPED state rejects read/readableFrames.
    int16_t rx[8]{};
    size_t got = 77u;
    EXPECT_EQ(h.read(rx, 4u, 0u, &got), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(got, 0u);
    got = 77u;
    EXPECT_EQ(h.readableFrames(got), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(got, 0u);

    {
        lhal_if::v2::AudioInSession session(h, cfg.default_format);
        ASSERT_TRUE(session.active());

        // NULL frames and mulOverflow checks.
        got = 77u;
        EXPECT_EQ(session.read(nullptr, 2u, 0u, &got), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(got, 0u);
        got = 77u;
        EXPECT_EQ(session.read(rx, std::numeric_limits<size_t>::max(), 0u, &got), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(got, 0u);

        got = 99u;
        EXPECT_EQ(session.read(rx, 4u, 0u, &got), LHAL_IF_V2_WOULD_BLOCK);
        EXPECT_EQ(got, 0u);
        EXPECT_EQ(session.read(rx, 4u, 15000u, &got), LHAL_IF_V2_TIMEOUT_ERROR);

        SDL_AudioStream* s = g_sdl.last_in_stream;
        ASSERT_NE(s, nullptr);

        // Push 6 frames [10, 20, 30, 40, 50, 60] into 4-frame cap under recursive lock:
        // callback must discard oldest 2 frames [10, 20], keeping [30, 40, 50, 60].
        const int16_t seq_frames[6] = {10, 20, 30, 40, 50, 60};
        simulateProduce(s, reinterpret_cast<const uint8_t*>(seq_frames), sizeof(seq_frames));

        size_t readable = 0u;
        ASSERT_EQ(h.readableFrames(readable), LHAL_IF_V2_OK);
        EXPECT_EQ(readable, 4u);

        ASSERT_EQ(session.read(rx, 8u, 0u, &got), LHAL_IF_V2_OK);
        EXPECT_EQ(got, 4u);
        EXPECT_EQ(rx[0], 30);
        EXPECT_EQ(rx[1], 40);
        EXPECT_EQ(rx[2], 50);
        EXPECT_EQ(rx[3], 60);

        // Blocking read woken by producer thread (join BEFORE ASSERT).
        const int16_t late[2] = {77, 88};
        std::thread producer([s, &late]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            simulateProduce(s, reinterpret_cast<const uint8_t*>(late), sizeof(late));
        });
        const auto r_st = session.read(rx, 2u, 500000u, &got);
        producer.join();
        ASSERT_EQ(r_st, LHAL_IF_V2_OK);
        EXPECT_EQ(got, 2u);
        EXPECT_EQ(rx[0], 77);
        EXPECT_EQ(rx[1], 88);
    }
    EXPECT_TRUE(g_sdl.last_cleared_put);
}

TEST_F(Sdl3AudioTest, ConcurrentEndUnblocksInfiniteWaits)
{
    // Output write(UINT32_MAX) unblocked by end() -> CLOSED.
    {
        Sdl3AudioOut out;
        Sdl3AudioOutConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        cfg.buffer_ms      = 4u;  // 4 frames
        ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
        auto h = out.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        std::vector<int16_t> samples(16u, 1);
        size_t written = 0u;
        ASSERT_EQ(h.write(samples.data(), 4u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 4u);

        lhal_if_v2_status_t w_st = LHAL_IF_V2_OK;
        std::thread closer([&out]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            out.end();
        });
        w_st = h.write(samples.data(), 4u, std::numeric_limits<uint32_t>::max(), &written);
        closer.join();
        EXPECT_EQ(w_st, LHAL_IF_V2_CLOSED);
        EXPECT_EQ(written, 0u);
    }

    // Output drain(UINT32_MAX) unblocked by end() -> CLOSED.
    {
        Sdl3AudioOut out;
        Sdl3AudioOutConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        cfg.buffer_ms      = 4u;
        ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
        auto h = out.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        std::vector<int16_t> samples(16u, 1);
        size_t written = 0u;
        ASSERT_EQ(h.write(samples.data(), 4u, 0u, &written), LHAL_IF_V2_OK);
        const auto* drain = h.extDrain();
        ASSERT_NE(drain, nullptr);

        std::thread closer([&out]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            out.end();
        });
        const auto d_st = drain->drain(h.raw.ctx, h.raw.token, std::numeric_limits<uint32_t>::max());
        closer.join();
        EXPECT_EQ(d_st, LHAL_IF_V2_CLOSED);
    }

    // Input read(UINT32_MAX) unblocked by end() -> CLOSED.
    {
        Sdl3AudioIn in;
        Sdl3AudioInConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        cfg.buffer_ms      = 4u;
        ASSERT_EQ(in.begin(cfg), LHAL_IF_V2_OK);
        auto h = in.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        int16_t rx[4]{};
        size_t got = 0u;

        std::thread closer([&in]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            in.end();
        });
        const auto r_st = h.read(rx, 4u, std::numeric_limits<uint32_t>::max(), &got);
        closer.join();
        EXPECT_EQ(r_st, LHAL_IF_V2_CLOSED);
        EXPECT_EQ(got, 0u);
    }
}

TEST_F(Sdl3AudioTest, BoardFullCommonAppAndFailureCombos)
{
    Sdl3Board board;
    Sdl3BoardConfig cfg{};
    cfg.display.width  = 64u;
    cfg.display.height = 48u;
    cfg.display.hidden = true;
    ASSERT_EQ(board.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_STREQ(Sdl3Board::name(), "SDL3");
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_EQ(board.touchPanelCount(), 1u);
    EXPECT_EQ(board.audioOutCount(), 1u);
    EXPECT_EQ(board.audioInCount(), 1u);
    EXPECT_EQ(board.panelState(), SlotState::Ready);
    EXPECT_EQ(board.touchPanelState(), SlotState::Ready);
    EXPECT_EQ(board.audioOutState(), SlotState::Ready);
    EXPECT_EQ(board.audioInState(), SlotState::Ready);

    EXPECT_EQ(runCommonMediaApp(board), LHAL_IF_V2_OK);

    // Raw accessors are const references (cannot accidentally call begin/end).
    EXPECT_FALSE(board.rawDisplay().quitRequested());
    static_assert(std::is_const_v<std::remove_reference_t<decltype(board.rawDisplay())>>);
    static_assert(std::is_const_v<std::remove_reference_t<decltype(board.rawAudioOut())>>);
    static_assert(std::is_const_v<std::remove_reference_t<decltype(board.rawAudioIn())>>);

    // Event polling and quit flag pass through Sdl3Board; re-begin clears quitRequested.
    {
        SDL_Event q{};
        q.type = SDL_EVENT_QUIT;
        std::lock_guard<std::mutex> lock(g_sdl.mtx);
        g_sdl.events.push_back(q);
    }
    board.pollEvents();
    EXPECT_TRUE(board.quitRequested());
    ASSERT_EQ(board.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_FALSE(board.quitRequested());
    EXPECT_EQ(board.lastError()[0], '\0');
    board.end();

    // Display-only failure leaves audio Ready and touch Failed; pollEvents is safe.
    g_sdl.fail_init_video = true;
    ASSERT_EQ(board.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_EQ(board.panelState(), SlotState::Failed);
    EXPECT_EQ(board.touchPanelState(), SlotState::Failed);
    EXPECT_EQ(board.audioOutState(), SlotState::Ready);
    EXPECT_EQ(board.audioInState(), SlotState::Ready);
    EXPECT_NE(std::strstr(board.lastError(), "display"), nullptr);
    board.pollEvents();
    EXPECT_FALSE(board.quitRequested());
    g_sdl.fail_init_video = false;

    // Re-begin clears previous lastError().
    ASSERT_EQ(board.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_EQ(board.lastError()[0], '\0');
    board.end();

    // Partial failure: audio init fails, display remains Ready and lastError is populated.
    g_sdl.fail_init_audio = true;
    ASSERT_EQ(board.begin(cfg), LHAL_IF_V2_OK);
    EXPECT_EQ(board.panelState(), SlotState::Ready);
    EXPECT_EQ(board.touchPanelState(), SlotState::Ready);
    EXPECT_EQ(board.audioOutState(), SlotState::Failed);
    EXPECT_EQ(board.audioInState(), SlotState::Failed);
    EXPECT_FALSE(board.audioOut(0).valid());
    EXPECT_FALSE(board.audioIn(0).valid());
    EXPECT_NE(std::strstr(board.lastError(), "audio_out"), nullptr);
    EXPECT_NE(std::strstr(board.lastError(), "audio_in"), nullptr);
    board.end();

    // All-failed rollback preserves lastError() with all failed slot names in order.
    g_sdl.fail_init_video = true;
    EXPECT_EQ(board.begin(cfg), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(board.panelState(), SlotState::NotStarted);
    EXPECT_EQ(board.audioOutState(), SlotState::NotStarted);
    EXPECT_EQ(board.audioInState(), SlotState::NotStarted);
    const char* disp_pos = std::strstr(board.lastError(), "display");
    const char* out_pos  = std::strstr(board.lastError(), "audio_out");
    const char* in_pos   = std::strstr(board.lastError(), "audio_in");
    EXPECT_NE(disp_pos, nullptr);
    EXPECT_NE(out_pos, nullptr);
    EXPECT_NE(in_pos, nullptr);
    if (disp_pos && out_pos && in_pos) {
        EXPECT_LT(disp_pos, out_pos);
        EXPECT_LT(out_pos, in_pos);
    }
    g_sdl.fail_init_audio = false;
    g_sdl.fail_init_video = false;

    // Invalid audio_in config rolls back previously initialized display and audio_out.
    cfg.audio_in.device_id = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    EXPECT_EQ(board.begin(cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_NE(std::strstr(board.lastError(), "audio_in"), nullptr);
    EXPECT_EQ(board.panelState(), SlotState::NotStarted);
    EXPECT_EQ(board.audioOutState(), SlotState::NotStarted);
    EXPECT_EQ(g_sdl.active_windows, 0);
    EXPECT_EQ(g_sdl.audio_ref_count, 0);
}

TEST_F(Sdl3AudioTest, FiniteTimeoutRejectsPostDeadlineArrival)
{
    // 1. Sdl3AudioIn::read: wakeup arrives before deadline, data becomes visible strictly after deadline.
    {
        Sdl3AudioIn in;
        Sdl3AudioInConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        cfg.buffer_ms      = 10u;
        ASSERT_EQ(in.begin(cfg), LHAL_IF_V2_OK);
        auto h = in.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        SDL_AudioStream* s = g_sdl.last_in_stream;
        ASSERT_NE(s, nullptr);

        std::atomic<int> calls{0};
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_available = [&calls](SDL_AudioStream* st) {
                if (calls.fetch_add(1, std::memory_order_acq_rel) == 1) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(18));
                    const int16_t late_frames[2] = {333, 444};
                    simulateProduce(st, reinterpret_cast<const uint8_t*>(late_frames), sizeof(late_frames), false);
                }
            };
        }

        std::thread waker([s]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            simulateProduce(s, nullptr, 0u, true);
        });
        int16_t rx[4]{};
        size_t got    = 99u;
        const auto st = h.read(rx, 2u, 10000u, &got);
        waker.join();
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_available = nullptr;
        }
        EXPECT_EQ(st, LHAL_IF_V2_TIMEOUT_ERROR);
        EXPECT_EQ(got, 0u);

        // Post-deadline data must remain unconsumed in the stream.
        ASSERT_EQ(h.read(rx, 2u, 0u, &got), LHAL_IF_V2_OK);
        EXPECT_EQ(got, 2u);
        EXPECT_EQ(rx[0], 333);
        EXPECT_EQ(rx[1], 444);
        in.end();
    }

    // 2. Sdl3AudioOut::write: wakeup arrives before deadline, free space becomes visible strictly after deadline.
    {
        Sdl3AudioOut out;
        Sdl3AudioOutConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        cfg.buffer_ms      = 4u;  // 4 frames (16 bytes)
        ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
        auto h = out.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        SDL_AudioStream* s = g_sdl.last_out_stream;
        ASSERT_NE(s, nullptr);

        std::vector<int16_t> samples(16u, 7);
        size_t written = 0u;
        ASSERT_EQ(h.write(samples.data(), 4u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 4u);

        std::atomic<int> calls{0};
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_queued = [&calls](SDL_AudioStream* st) {
                if (calls.fetch_add(1, std::memory_order_acq_rel) == 1) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(18));
                    simulateConsume(st, 8u, false);  // free 2 frames after deadline
                }
            };
        }

        std::thread waker([s]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            simulateConsume(s, 0u, true);
        });
        written       = 99u;
        const auto st = h.write(samples.data(), 2u, 10000u, &written);
        waker.join();
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_queued = nullptr;
        }
        EXPECT_EQ(st, LHAL_IF_V2_TIMEOUT_ERROR);
        EXPECT_EQ(written, 0u);

        size_t writable = 0u;
        ASSERT_EQ(h.writableFrames(writable), LHAL_IF_V2_OK);
        EXPECT_EQ(writable, 2u);
        out.end();
    }

    // 3. Sdl3AudioOut::opDrain: stream empties strictly after deadline -> TIMEOUT_ERROR.
    {
        Sdl3AudioOut out;
        Sdl3AudioOutConfig cfg{};
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        cfg.buffer_ms      = 4u;
        ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
        auto h = out.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);
        SDL_AudioStream* s = g_sdl.last_out_stream;
        ASSERT_NE(s, nullptr);

        std::vector<int16_t> samples(16u, 9);
        size_t written = 0u;
        ASSERT_EQ(h.write(samples.data(), 4u, 0u, &written), LHAL_IF_V2_OK);
        const auto* drain = h.extDrain();
        ASSERT_NE(drain, nullptr);

        std::atomic<int> calls{0};
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_available = [&calls](SDL_AudioStream* st) {
                // call 0: initial check (triggers flush); call 1: pre-wait check; call 2: post-wait check.
                if (calls.fetch_add(1, std::memory_order_acq_rel) == 2) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(18));
                    simulateConsume(st, 16u, false);
                }
            };
        }

        std::thread waker([s]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            simulateConsume(s, 0u, true);
        });
        const auto st = drain->drain(h.raw.ctx, h.raw.token, 10000u);
        waker.join();
        {
            std::lock_guard<std::mutex> lock(g_sdl.mtx);
            g_sdl.on_get_available = nullptr;
        }
        EXPECT_EQ(st, LHAL_IF_V2_TIMEOUT_ERROR);
        out.end();
    }
}

TEST_F(Sdl3AudioTest, RebeginWithWrongDirectionConcreteIdPreservesRunningSession)
{
    // Sdl3AudioOut preserves RUNNING playback session when re-begin receives concrete recording ID.
    {
        Sdl3AudioOut out;
        Sdl3AudioOutConfig cfg{};
        cfg.device_id      = kFakePlaybackId;
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        cfg.buffer_ms      = 10u;
        ASSERT_EQ(out.begin(cfg), LHAL_IF_V2_OK);
        auto h = out.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);

        int16_t pcm[4]{1, 2, 3, 4};
        size_t written = 0u;
        ASSERT_EQ(h.write(pcm, 2u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 2u);

        Sdl3AudioOutConfig bad_cfg = cfg;
        bad_cfg.device_id          = kFakeRecordingId;
        EXPECT_EQ(out.begin(bad_cfg), LHAL_IF_V2_INVALID_ARGUMENT);

        lhal_if_v2_audio_info_t info{};
        ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
        EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_RUNNING);
        EXPECT_EQ(g_sdl.active_streams, 1);
        EXPECT_EQ(g_sdl.audio_ref_count, 1);
        ASSERT_EQ(h.write(pcm, 2u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 2u);

        bool stopped = false;
        EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
        EXPECT_TRUE(stopped);
        out.end();
    }

    // Sdl3AudioIn preserves RUNNING recording session when re-begin receives concrete playback ID.
    {
        Sdl3AudioIn in;
        Sdl3AudioInConfig cfg{};
        cfg.device_id      = kFakeRecordingId;
        cfg.default_format = {1000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        cfg.buffer_ms      = 10u;
        ASSERT_EQ(in.begin(cfg), LHAL_IF_V2_OK);
        auto h = in.handle();
        ASSERT_EQ(h.start(cfg.default_format), LHAL_IF_V2_OK);

        Sdl3AudioInConfig bad_cfg = cfg;
        bad_cfg.device_id         = kFakePlaybackId;
        EXPECT_EQ(in.begin(bad_cfg), LHAL_IF_V2_INVALID_ARGUMENT);

        lhal_if_v2_audio_info_t info{};
        ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
        EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_RUNNING);
        EXPECT_EQ(g_sdl.active_streams, 1);
        EXPECT_EQ(g_sdl.audio_ref_count, 1);
        size_t readable = 99u;
        ASSERT_EQ(h.readableFrames(readable), LHAL_IF_V2_OK);
        EXPECT_EQ(readable, 0u);

        bool stopped = false;
        EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
        EXPECT_TRUE(stopped);
        in.end();
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
