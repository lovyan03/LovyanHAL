// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/boards/board.hpp>
#include <lhal/v2/hal/audio/audio.hpp>
#include <lhal/v2/hal/bus/local_backend.hpp>
#include "support/gtest_watchdog.hpp"

#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

extern "C" lhal_if_v2_status_t audio_c11_probe(lhal_if_v2_audio_out_handle_t out, lhal_if_v2_audio_in_handle_t in);

namespace {

using namespace lhal::v2;
using namespace lhal::v2::audio;

class FakeI2sBus final : public i2s::IBus {
public:
    types::backend_kind_t kind = types::backend_kind_t::Hardware;
    const char* name_override  = "fake_i2s";
    std::vector<std::string> events;
    std::vector<uint8_t> tx_captured;
    std::deque<uint8_t> rx_queue;
    size_t max_write_bytes_per_call = 1024u;
    size_t max_read_bytes_per_call  = 1024u;
    size_t reported_writable_bytes  = 256u;
    size_t reported_readable_bytes  = 256u;
    bool fail_begin_tx              = false;
    bool fail_unlock_tx             = false;
    bool fail_unlock_rx             = false;
    bool force_tx_timeout           = false;
    bool force_rx_timeout           = false;
    size_t fail_tx_after_bytes      = 0u;
    bus::Wait last_write_timeout{bus::WaitFor::ms(0u)};
    bus::Wait last_read_timeout{bus::WaitFor::ms(0u)};
    i2s::AccessConfig last_tx_cfg{};
    i2s::AccessConfig last_rx_cfg{};
    i2s::IBusConfig _config_override{};

    FakeI2sBus()
    {
        _config = i2s::IBusConfig{}.setPinBclk(1).setPinWs(2).setPinDout(3).setPinDin(4);
    }

    void applyConfigOverride()
    {
        _config = _config_override;
    }

    types::backend_kind_t backendKind() const override
    {
        return kind;
    }

    const char* backendName() const override
    {
        return name_override;
    }

protected:
    result_t<void> unlockChannel(bus::IAccessor& owner, i2s::Channel ch) override
    {
        if (ch == i2s::Channel::Tx && fail_unlock_tx) {
            events.push_back("i2s_unlock_tx_fail");
            return make_unexpected(error::error_t::IO_ERROR);
        }
        if (ch == i2s::Channel::Rx && fail_unlock_rx) {
            events.push_back("i2s_unlock_rx_fail");
            return make_unexpected(error::error_t::IO_ERROR);
        }
        return i2s::IBus::unlockChannel(owner, ch);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<i2s::AccessConfig>& ctx) override
    {
        if (ctx.runtime.mode == bus::OperationMode::Tx) {
            events.push_back("i2s_begin_tx");
            if (fail_begin_tx) {
                return make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            last_tx_cfg = ctx.config;
        } else {
            events.push_back("i2s_begin_rx");
            last_rx_cfg = ctx.config;
        }
        return {};
    }

    result_t<void> endOperationBackend(bus::OperationContext<i2s::AccessConfig>& ctx) override
    {
        events.push_back(ctx.runtime.mode == bus::OperationMode::Tx ? "i2s_end_tx" : "i2s_end_rx");
        ctx.runtime.ending = bus::EndState::Released;
        return {};
    }

    result_t<size_t> writeBackend(bus::OperationContext<i2s::AccessConfig>& ctx, data::Source* src,
                                  size_t len) override
    {
        last_write_timeout = ctx.config.write_timeout;
        if (force_tx_timeout) {
            return make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        if (fail_tx_after_bytes != 0u) {
            const size_t n     = (len < fail_tx_after_bytes) ? len : fail_tx_after_bytes;
            size_t transferred = 0u;
            while (transferred < n) {
                auto span = src->peek(n - transferred);
                if (!span.has_value()) return make_unexpected(span.error());
                if (span.value().size == 0u) break;
                const size_t take = (span.value().size < (n - transferred)) ? span.value().size : (n - transferred);
                tx_captured.insert(tx_captured.end(), span.value().data, span.value().data + take);
                auto adv = src->advance(take);
                if (!adv.has_value()) return make_unexpected(adv.error());
                transferred += take;
            }
            ctx.runtime.transfer_progress = transferred;
            fail_tx_after_bytes           = 0u;
            return make_unexpected(error::error_t::IO_ERROR);
        }
        const size_t limit = (len < max_write_bytes_per_call) ? len : max_write_bytes_per_call;
        size_t total       = 0u;
        while (total < limit) {
            auto span = src->peek(limit - total);
            if (!span.has_value()) {
                return make_unexpected(span.error());
            }
            if (span.value().size == 0u) {
                break;
            }
            const size_t take = (span.value().size < (limit - total)) ? span.value().size : (limit - total);
            tx_captured.insert(tx_captured.end(), span.value().data, span.value().data + take);
            auto adv = src->advance(take);
            if (!adv.has_value()) {
                return make_unexpected(adv.error());
            }
            total += take;
        }
        return total;
    }

    result_t<size_t> writableBytesBackend(bus::OperationContext<i2s::AccessConfig>&) override
    {
        return reported_writable_bytes;
    }

    result_t<size_t> readBackend(bus::OperationContext<i2s::AccessConfig>& ctx, data::Sink* dst, size_t len) override
    {
        last_read_timeout = ctx.config.read_timeout;
        if (force_rx_timeout || rx_queue.empty()) {
            return static_cast<size_t>(0u);
        }
        size_t limit = (len < max_read_bytes_per_call) ? len : max_read_bytes_per_call;
        if (limit > rx_queue.size()) {
            limit = rx_queue.size();
        }
        size_t total = 0u;
        while (total < limit) {
            auto span = dst->reserve(limit - total);
            if (!span.has_value()) {
                return make_unexpected(span.error());
            }
            if (span.value().size == 0u) {
                break;
            }
            const size_t take = (span.value().size < (limit - total)) ? span.value().size : (limit - total);
            for (size_t i = 0; i < take; ++i) {
                span.value().data[i] = rx_queue.front();
                rx_queue.pop_front();
            }
            auto com = dst->commit(take);
            if (!com.has_value()) {
                return make_unexpected(com.error());
            }
            total += take;
        }
        return total;
    }

    result_t<size_t> readableBytesBackend(bus::OperationContext<i2s::AccessConfig>&) override
    {
        return reported_readable_bytes;
    }
};

class FakePdmBus final : public pdm::IBus {
public:
    std::deque<uint8_t> rx_queue;
    size_t reported_readable_bytes = 64u;
    bus::Wait last_read_timeout{bus::WaitFor::ms(0u)};
    pdm::AccessConfig last_cfg{};

    FakePdmBus()
    {
        _config = pdm::IBusConfig{}.setPinClk(10).setPinDin(11);
    }

    types::backend_kind_t backendKind() const override
    {
        return types::backend_kind_t::Hardware;
    }

    const char* backendName() const override
    {
        return "fake_pdm";
    }

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<pdm::AccessConfig>& ctx) override
    {
        last_cfg = ctx.config;
        return {};
    }

    result_t<void> endOperationBackend(bus::OperationContext<pdm::AccessConfig>& ctx) override
    {
        ctx.runtime.ending = bus::EndState::Released;
        return {};
    }

    result_t<size_t> readBackend(bus::OperationContext<pdm::AccessConfig>& ctx, data::Sink* dst, size_t len) override
    {
        last_read_timeout = ctx.config.read_timeout;
        if (rx_queue.empty()) {
            return static_cast<size_t>(0u);
        }
        const size_t limit = (len < rx_queue.size()) ? len : rx_queue.size();
        size_t total       = 0u;
        while (total < limit) {
            auto span = dst->reserve(limit - total);
            if (!span.has_value()) return make_unexpected(span.error());
            const size_t take = (span.value().size < (limit - total)) ? span.value().size : (limit - total);
            for (size_t i = 0; i < take; ++i) {
                span.value().data[i] = rx_queue.front();
                rx_queue.pop_front();
            }
            auto com = dst->commit(take);
            if (!com.has_value()) return make_unexpected(com.error());
            total += take;
        }
        return total;
    }

    result_t<size_t> readableBytesBackend(bus::OperationContext<pdm::AccessConfig>&) override
    {
        return reported_readable_bytes;
    }
};

struct RecordingPaSwitch {
    std::vector<std::string>* events = nullptr;
    bool fail_on                     = false;
    bool fail_on_mutates_hw          = false;
    bool fail_off                    = false;
    lhal_if_v2_status_t off_error    = LHAL_IF_V2_I2C_NO_ACK;
    bool is_on                       = false;
    uint64_t token                   = nextToken();

    static lhal_if_v2_status_t opSetEnabled(void* ctx, uint64_t tok, bool on) noexcept
    {
        auto* self = static_cast<RecordingPaSwitch*>(ctx);
        if (self == nullptr || tok == 0u || self->token != tok) return LHAL_IF_V2_CLOSED;
        if (on) {
            if (self->events) self->events->push_back(self->fail_on ? "pa_on_fail" : "pa_on");
            if (self->fail_on) {
                if (self->fail_on_mutates_hw) self->is_on = true;
                return LHAL_IF_V2_I2C_NO_ACK;
            }
            self->is_on = true;
            return LHAL_IF_V2_OK;
        }
        if (self->events) self->events->push_back(self->fail_off ? "pa_off_fail" : "pa_off");
        if (self->fail_off) return self->off_error;
        self->is_on = false;
        return LHAL_IF_V2_OK;
    }

    PaSwitchHandle handle() noexcept
    {
        static constexpr PaSwitchOps kOps{&RecordingPaSwitch::opSetEnabled};
        return PaSwitchHandle{this, &kOps, token};
    }
};

TEST(AudioC11, MemoryRoundTripViaC11)
{
    const int16_t src_samples[8] = {100, -100, 200, -200, 300, -300, 400, -400};
    uint8_t dst_buf[16]{};

    MemoryAudioIn in;
    MemoryAudioOut out;
    ASSERT_EQ(in.begin(reinterpret_cast<const uint8_t*>(src_samples), sizeof(src_samples),
                       {48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}),
              LHAL_IF_V2_OK);
    ASSERT_EQ(out.begin(dst_buf, sizeof(dst_buf), {48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}),
              LHAL_IF_V2_OK);

    EXPECT_EQ(audio_c11_probe(out.handle(), in.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(out.writtenBytes(), sizeof(src_samples));
    EXPECT_EQ(std::memcmp(dst_buf, src_samples, sizeof(src_samples)), 0);
}

TEST(MemoryAudio, ValidationTimeoutsEofAndSessionGuard)
{
    uint8_t buf[12]{};  // 3 stereo S16_LE frames
    MemoryAudioOut out;
    ASSERT_EQ(out.begin(buf, sizeof(buf)), LHAL_IF_V2_OK);
    auto h = out.handle();

    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    EXPECT_NE(info.caps & LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN, 0u);
    EXPECT_EQ(info.caps & LHAL_IF_V2_AUDIO_CAP_EXT_GAIN, 0u);
    EXPECT_NE(h.extDrain(), nullptr);
    EXPECT_EQ(h.extGain(), nullptr);

    // Invalid start arguments
    EXPECT_EQ(h.raw.ops->start(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.start({0u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.start({44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 1u}), LHAL_IF_V2_INVALID_ARGUMENT);

    // Operations while stopped fail with INVALID_STATE
    const int16_t frames[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    size_t written          = 99u;
    EXPECT_EQ(h.write(frames, 4u, 0u, &written), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(written, 0u);
    bool stopped = true;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(stopped);

    // RAII session guard
    {
        AudioOutSession sess{h, {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}};
        ASSERT_TRUE(sess.ok());
        EXPECT_EQ(h.start({44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}), LHAL_IF_V2_INVALID_STATE);

        // Zero frames is a valid no-op
        EXPECT_EQ(sess.write(nullptr, 0u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 0u);
        // NULL with non-zero frames rejected
        EXPECT_EQ(sess.write(nullptr, 1u, 0u, &written), LHAL_IF_V2_INVALID_ARGUMENT);
        // Overflow frame count rejected
        EXPECT_EQ(sess.write(frames, std::numeric_limits<size_t>::max(), 0u, &written), LHAL_IF_V2_INVALID_ARGUMENT);

        // Short write accepts 3 of 4 frames
        EXPECT_EQ(sess.write(frames, 4u, 0u, &written), LHAL_IF_V2_OK);
        EXPECT_EQ(written, 3u);

        // Full buffer: 0 us -> WOULD_BLOCK, >0 us -> TIMEOUT_ERROR
        EXPECT_EQ(sess.write(frames, 1u, 0u, &written), LHAL_IF_V2_WOULD_BLOCK);
        EXPECT_EQ(written, 0u);
        EXPECT_EQ(sess.write(frames, 1u, 1000u, &written), LHAL_IF_V2_TIMEOUT_ERROR);
        EXPECT_EQ(written, 0u);

        EXPECT_EQ(sess.drain(0u), LHAL_IF_V2_OK);
        // Unknown stop flag rejected without closing
        EXPECT_EQ(sess.finish(0x01u), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_TRUE(sess.active());
        EXPECT_EQ(sess.finish(), LHAL_IF_V2_OK);
        EXPECT_FALSE(sess.active());
    }

    // EOF mode
    ASSERT_EQ(out.begin(buf, sizeof(buf), {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}, true), LHAL_IF_V2_OK);
    auto h2 = out.handle();
    // Old token must be CLOSED
    EXPECT_EQ(h.getInfo(info), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(h.queryExt(LHAL_IF_V2_AUDIO_EXT_DRAIN), nullptr);

    AudioOutSession sess2{h2, {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}};
    ASSERT_TRUE(sess2.ok());
    EXPECT_EQ(sess2.write(frames, 3u, 0u, &written), LHAL_IF_V2_OK);
    EXPECT_EQ(written, 3u);
    EXPECT_EQ(sess2.write(frames, 1u, 0u, &written), LHAL_IF_V2_END_OF_STREAM);
}

TEST(I2sAudio, PaSequencingRollbackAndPendingReleaseRetry)
{
    FakeI2sBus bus;
    RecordingPaSwitch pa{&bus.events};

    I2sAudioOut out;
    I2sAudioOutConfig cfg{};
    cfg.pa_switch = pa.handle();
    ASSERT_EQ(out.begin(bus, cfg), LHAL_IF_V2_OK);
    auto h = out.handle();

    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.caps & LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN, 0u);
    EXPECT_EQ(h.extDrain(), nullptr);
    EXPECT_NE(info.caps & LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL, 0u);

    const lhal_if_v2_audio_format_t fmt{44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};

    // 1. PA ON failure after hardware mutation attempts PA OFF before stopping I2S.
    pa.fail_on            = true;
    pa.fail_on_mutates_hw = true;
    EXPECT_EQ(h.start(fmt), LHAL_IF_V2_I2C_NO_ACK);
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    EXPECT_FALSE(pa.is_on);
    ASSERT_EQ(bus.events.size(), 4u);
    EXPECT_EQ(bus.events[0], "i2s_begin_tx");
    EXPECT_EQ(bus.events[1], "pa_on_fail");
    EXPECT_EQ(bus.events[2], "pa_off");
    EXPECT_EQ(bus.events[3], "i2s_end_tx");

    // 1b. If PA OFF rollback also fails transiently, keep clocks active and
    //     recover on the next start() once PA OFF succeeds.
    bus.events.clear();
    pa.fail_off = true;
    EXPECT_EQ(h.start(fmt), LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_TRUE(pa.is_on);
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    ASSERT_EQ(bus.events.size(), 3u);
    EXPECT_EQ(bus.events[0], "i2s_begin_tx");
    EXPECT_EQ(bus.events[1], "pa_on_fail");
    EXPECT_EQ(bus.events[2], "pa_off_fail");

    bus.events.clear();
    pa.fail_on            = false;
    pa.fail_on_mutates_hw = false;
    pa.fail_off           = false;
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    ASSERT_EQ(bus.events.size(), 4u);
    EXPECT_EQ(bus.events[0], "pa_off");
    EXPECT_EQ(bus.events[1], "i2s_end_tx");
    EXPECT_EQ(bus.events[2], "i2s_begin_tx");
    EXPECT_EQ(bus.events[3], "pa_on");
    EXPECT_TRUE(pa.is_on);

    // 2. Permanent PA OFF failure (CLOSED/UNSUPPORTED) proceeds to teardown
    //    without wedging the stream.
    bus.events.clear();
    pa.fail_off  = true;
    pa.off_error = LHAL_IF_V2_CLOSED;
    bool stopped = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_CLOSED);
    EXPECT_TRUE(stopped);
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    pa.fail_off  = false;
    pa.off_error = LHAL_IF_V2_I2C_NO_ACK;
    pa.is_on     = false;

    // 2b. Normal start -> PA ON happens after I2S begin.
    bus.events.clear();
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    ASSERT_EQ(bus.events.size(), 2u);
    EXPECT_EQ(bus.events[0], "i2s_begin_tx");
    EXPECT_EQ(bus.events[1], "pa_on");
    EXPECT_TRUE(pa.is_on);

    // 3. Transient PA OFF failure leaves *out_stopped == false, latches pending
    //    PA off, and blocks further writes while keeping clocks intact for retry.
    bus.events.clear();
    pa.fail_off = true;
    stopped     = true;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_FALSE(stopped);
    EXPECT_TRUE(pa.is_on);
    const int16_t sample[2] = {10, 20};
    size_t sent             = 99u;
    EXPECT_EQ(h.write(sample, 1u, 0u, &sent), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(sent, 0u);

    // 4. Retry stop after PA recovers -> closes cleanly and sets *out_stopped = true.
    pa.fail_off = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    EXPECT_FALSE(pa.is_on);
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);

    // 5. If underlying unlock fails during endAccess(), Accessor marks bus broken:
    //    stop() surfaces IO_ERROR with *out_stopped == true and latches fault so
    //    subsequent start() returns IO_ERROR instead of silently reusing a stuck bus.
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    bus.fail_unlock_tx = true;
    stopped            = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_IO_ERROR);
    EXPECT_TRUE(stopped);
    EXPECT_FALSE(pa.is_on);
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_STOPPED);
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(stopped);
    EXPECT_EQ(h.start(fmt), LHAL_IF_V2_IO_ERROR);
}

TEST(I2sAudio, StereoHalfFramePreservesAlignmentAcrossCalls)
{
    FakeI2sBus bus;
    I2sAudioOut out;
    I2sAudioIn in;
    ASSERT_EQ(out.begin(bus), LHAL_IF_V2_OK);
    ASSERT_EQ(in.begin(bus), LHAL_IF_V2_OK);

    const lhal_if_v2_audio_format_t stereo{48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    AudioOutSession out_sess{out.handle(), stereo};
    AudioInSession in_sess{in.handle(), stereo};
    ASSERT_TRUE(out_sess.ok());
    ASSERT_TRUE(in_sess.ok());

    // Simulate a backend returning only 2 bytes (left sample of frame 0).
    bus.max_write_bytes_per_call = 2u;
    const int16_t tx_frames[4]   = {0x1111, 0x2222, 0x3333, 0x4444};
    size_t sent                  = 0u;
    ASSERT_EQ(out_sess.write(tx_frames, 2u, 1000u, &sent), LHAL_IF_V2_OK);
    EXPECT_EQ(sent, 1u);  // Frame 0 accepted; right sample buffered internally.

    // Next write flushes right sample first, then frame 1 cleanly.
    bus.max_write_bytes_per_call = 64u;
    ASSERT_EQ(out_sess.write(tx_frames + 2, 1u, 1000u, &sent), LHAL_IF_V2_OK);
    EXPECT_EQ(sent, 1u);
    ASSERT_EQ(bus.tx_captured.size(), sizeof(tx_frames));
    EXPECT_EQ(std::memcmp(bus.tx_captured.data(), tx_frames, sizeof(tx_frames)), 0);

    // Mirror on RX: 2-byte partial read held until right half arrives.
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(tx_frames);
    bus.rx_queue.assign(raw, raw + sizeof(tx_frames));
    bus.max_read_bytes_per_call = 2u;
    int16_t rx_frames[4]{};
    size_t got = 99u;
    EXPECT_EQ(in_sess.read(rx_frames, 2u, 0u, &got), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(got, 0u);

    bus.max_read_bytes_per_call = 64u;
    ASSERT_EQ(in_sess.read(rx_frames, 2u, 1000u, &got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 2u);
    EXPECT_EQ(std::memcmp(rx_frames, tx_frames, sizeof(tx_frames)), 0);
}

TEST(I2sAudio, DuplexCoordinatorPeerInfoAndIsolation)
{
    FakeI2sBus bus;
    I2sDuplexCoordinator coord;
    I2sAudioOut out;
    I2sAudioIn in;
    I2sAudioOutConfig out_cfg{};
    out_cfg.coordinator = &coord;
    I2sAudioInConfig in_cfg{};
    in_cfg.coordinator = &coord;
    ASSERT_EQ(out.begin(bus, out_cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(in.begin(bus, in_cfg), LHAL_IF_V2_OK);

    const lhal_if_v2_audio_format_t f48{48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    const lhal_if_v2_audio_format_t f44{44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};

    auto oh = out.handle();
    auto ih = in.handle();

    ASSERT_EQ(ih.start(f48), LHAL_IF_V2_OK);

    // Output sees peer_active_format == f48 before calling start().
    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(oh.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_TRUE(lhal_if_v2_audio_format_equals(&info.peer_active_format, &f48));

    // Mismatched format rejected before touching I2S bus.
    bus.events.clear();
    EXPECT_EQ(oh.start(f44), LHAL_IF_V2_INVALID_STATE);
    EXPECT_TRUE(bus.events.empty());

    // Matching format starts cleanly, and stopping TX does not stop RX.
    ASSERT_EQ(oh.start(f48), LHAL_IF_V2_OK);
    bool stopped = false;
    ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    ASSERT_EQ(ih.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.state, LHAL_IF_V2_AUDIO_STATE_RUNNING);
    EXPECT_EQ(info.peer_active_format.sample_rate_hz, 0u);
    ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
}

TEST(I2sAudio, HalfDuplexExclusiveCoordinatorBlocksSimultaneousI2sAndPdm)
{
    FakeI2sBus i2s_bus;
    FakePdmBus pdm_bus;
    I2sDuplexCoordinator coord{true};  // Shared-pin half-duplex exclusion (e.g. GPIO 0).

    I2sAudioOut out;
    I2sAudioOutConfig out_cfg{};
    out_cfg.coordinator = &coord;
    ASSERT_EQ(out.begin(i2s_bus, out_cfg), LHAL_IF_V2_OK);

    PdmAudioIn in;
    PdmAudioInConfig in_cfg{};
    in_cfg.coordinator = &coord;
    ASSERT_EQ(in.begin(pdm_bus, in_cfg), LHAL_IF_V2_OK);

    const lhal_if_v2_audio_format_t mono16{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    auto oh = out.handle();
    auto ih = in.handle();

    // Even with identical format, half-duplex exclusive rejects simultaneous capture
    // and advertises CAP_HALF_DUPLEX so callers know matching format will not succeed.
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(ih.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_AUDIO_CAP_HALF_DUPLEX, 0u);
    EXPECT_TRUE(lhal_if_v2_audio_format_equals(&info.peer_active_format, &mono16));
    EXPECT_EQ(ih.start(mono16), LHAL_IF_V2_INVALID_STATE);

    // After stopping output, input can start cleanly; output is then rejected until input stops.
    bool stopped = false;
    ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    ASSERT_EQ(ih.start(mono16), LHAL_IF_V2_OK);
    EXPECT_EQ(oh.start(mono16), LHAL_IF_V2_INVALID_STATE);
    ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    // If TX unlock fails on stop(), coordinator stays reserved so half-duplex
    // peer (PDM) cannot touch shared pins while TX bus is stuck.
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    i2s_bus.fail_unlock_tx = true;
    EXPECT_EQ(oh.stop(&stopped), LHAL_IF_V2_IO_ERROR);
    EXPECT_TRUE(stopped);
    EXPECT_EQ(ih.start(mono16), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(oh.start(mono16), LHAL_IF_V2_IO_ERROR);
}

TEST(I2sAudio, PerCallTimeoutsRemoteCapAndOwnerTaskEnforcement)
{
    FakeI2sBus bus;
    bus.name_override = "remote";
    I2sAudioOut out;
    ASSERT_EQ(out.begin(bus), LHAL_IF_V2_OK);
    auto h = out.handle();

    lhal_if_v2_audio_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.caps & LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL, 0u);
    size_t wf = 77u;
    EXPECT_EQ(h.writableFrames(wf), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(wf, 0u);

    const lhal_if_v2_audio_format_t mono{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    AudioOutSession sess{h, mono};
    ASSERT_TRUE(sess.ok());
    wf = 77u;
    EXPECT_EQ(h.writableFrames(wf), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(wf, 0u);

    const int16_t s[2] = {1, 2};
    size_t sent        = 0u;
    bus.force_tx_timeout = true;
    EXPECT_EQ(sess.write(s, 2u, 0u, &sent), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus.last_write_timeout), 0u);
    EXPECT_EQ(sess.write(s, 2u, 500u, &sent), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus.last_write_timeout), 1u);  // sub-ms rounds up to 1 ms
    EXPECT_EQ(sess.write(s, 2u, UINT32_MAX - 1u, &sent), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus.last_write_timeout), 4000000u);  // clamped for 32-bit tick safety
    EXPECT_EQ(sess.write(s, 2u, UINT32_MAX, &sent), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_TRUE(bus.last_write_timeout.forever());

    // Wrong task cannot write or stop; active session stays intact.
    lhal_if_v2_status_t other_write = LHAL_IF_V2_OK;
    lhal_if_v2_status_t other_stop  = LHAL_IF_V2_OK;
    bool other_stopped              = true;
    std::thread worker([&]() {
        size_t out_n = 99u;
        other_write  = h.write(s, 1u, 0u, &out_n);
        other_stop   = h.stop(&other_stopped);
    });
    worker.join();
    EXPECT_EQ(other_write, LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(other_stop, LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(other_stopped);

    EXPECT_EQ(sess.finish(), LHAL_IF_V2_OK);
}

TEST(PdmAudio, MonoCaptureTimeoutAndRejection)
{
    FakePdmBus bus;
    PdmAudioIn in;
    ASSERT_EQ(in.begin(bus), LHAL_IF_V2_OK);
    auto h = in.handle();

    // Reject stereo and non-S16_LE
    EXPECT_EQ(h.start({16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u}), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.start({16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S32_LE, 1u, 0u}), LHAL_IF_V2_UNSUPPORTED);

    AudioInSession sess{h, {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u}};
    ASSERT_TRUE(sess.ok());

    int16_t dst[4]{};
    size_t got = 99u;
    // Empty queue: 0 us -> WOULD_BLOCK, >0 us -> TIMEOUT_ERROR
    EXPECT_EQ(sess.read(dst, 4u, 0u, &got), LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus.last_read_timeout), 0u);
    EXPECT_EQ(sess.read(dst, 4u, 2500u, &got), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus.last_read_timeout), 3u);

    const int16_t src[3] = {11, -22, 33};
    const auto* raw      = reinterpret_cast<const uint8_t*>(src);
    bus.rx_queue.assign(raw, raw + sizeof(src));
    ASSERT_EQ(sess.read(dst, 4u, 0u, &got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 3u);
    EXPECT_EQ(dst[0], 11);
    EXPECT_EQ(dst[1], -22);
    EXPECT_EQ(dst[2], 33);

    size_t avail = 0u;
    ASSERT_EQ(h.readableFrames(avail), LHAL_IF_V2_OK);
    EXPECT_EQ(avail, 32u);

    EXPECT_EQ(sess.finish(), LHAL_IF_V2_OK);
}

TEST(BoardDevicesAudio, DefaultAndPopulatedSlots)
{
    struct DummyBoard : boards::BoardDevices {
        void attach(lhal_if::v2::AudioOutHandle out, lhal_if::v2::AudioInHandle in)
        {
            audio_out_       = out;
            audio_in_        = in;
            audio_out_state_ = boards::SlotState::Ready;
            audio_in_state_  = boards::SlotState::Ready;
        }
    };

    DummyBoard b;
    EXPECT_EQ(b.audioOutCount(), 0u);
    EXPECT_EQ(b.audioInCount(), 0u);
    EXPECT_FALSE(b.audioOut(0).valid());
    EXPECT_FALSE(b.audioIn(0).valid());
    EXPECT_EQ(b.audioOutState(), boards::SlotState::NotStarted);
    EXPECT_EQ(b.audioInState(), boards::SlotState::NotStarted);

    uint8_t buf[16]{};
    MemoryAudioOut out;
    MemoryAudioIn in;
    ASSERT_EQ(out.begin(buf, sizeof(buf)), LHAL_IF_V2_OK);
    ASSERT_EQ(in.begin(buf, sizeof(buf)), LHAL_IF_V2_OK);
    b.attach(out.handle(), in.handle());

    EXPECT_EQ(b.audioOutCount(), 1u);
    EXPECT_EQ(b.audioInCount(), 1u);
    EXPECT_TRUE(b.audioOut(0).valid());
    EXPECT_FALSE(b.audioOut(1).valid());
    EXPECT_TRUE(b.audioIn(0).valid());
    EXPECT_FALSE(b.audioIn(1).valid());
    EXPECT_EQ(b.audioOutState(), boards::SlotState::Ready);
    EXPECT_EQ(b.audioInState(), boards::SlotState::Ready);
}

TEST(AudioReviewFixes, MemoryUnalignedRestartGpioPaOrderAndPdmOddByteCarry)
{
    // 1. MemoryAudioOut/In reject unaligned cursor restart across format change
    //    and return INVALID_STATE with out_frames=0 from level queries while stopped.
    uint8_t buf[16]{};
    MemoryAudioOut out;
    ASSERT_EQ(out.begin(buf, sizeof(buf)), LHAL_IF_V2_OK);
    auto oh     = out.handle();
    size_t lvl  = 99u;
    EXPECT_EQ(oh.writableFrames(lvl), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(lvl, 0u);

    const lhal_if_v2_audio_format_t mono16{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    const lhal_if_v2_audio_format_t stereo16{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    const int16_t one_sample = 1234;
    size_t written           = 0u;
    ASSERT_EQ(oh.write(&one_sample, 1u, 0u, &written), LHAL_IF_V2_OK);
    ASSERT_EQ(written, 1u);  // 2 bytes written (not a multiple of 4-byte stereo frame)
    ASSERT_EQ(oh.stop(), LHAL_IF_V2_OK);
    EXPECT_EQ(oh.start(stereo16), LHAL_IF_V2_INVALID_ARGUMENT);
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    ASSERT_EQ(oh.write(&one_sample, 1u, 0u, &written), LHAL_IF_V2_OK);  // now 4 bytes (aligned)
    ASSERT_EQ(oh.stop(), LHAL_IF_V2_OK);
    ASSERT_EQ(oh.start(stereo16), LHAL_IF_V2_OK);
    ASSERT_EQ(oh.stop(), LHAL_IF_V2_OK);

    // 2. GpioPaSwitch::begin() validates pin before invalidating previous state.
    GpioPaSwitch sw;
    EXPECT_EQ(sw.begin(gpio::Pin{}), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_FALSE(sw.handle().valid());

    // 3. PdmAudioIn preserves odd-byte carry across reads without shifting S16_LE phase.
    FakePdmBus pdm_bus;
    PdmAudioIn pdm_in;
    ASSERT_EQ(pdm_in.begin(pdm_bus), LHAL_IF_V2_OK);
    auto ph = pdm_in.handle();
    lvl     = 99u;
    EXPECT_EQ(ph.readableFrames(lvl), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(lvl, 0u);

    AudioInSession psess{ph, mono16};
    ASSERT_TRUE(psess.ok());
    const int16_t expected[2] = {static_cast<int16_t>(0x1234), static_cast<int16_t>(0x5678)};
    const auto* bytes         = reinterpret_cast<const uint8_t*>(expected);
    // Feed 3 bytes first -> 1 complete sample + 1 carried byte.
    pdm_bus.rx_queue.assign(bytes, bytes + 3);
    int16_t dst[2]{};
    size_t got = 0u;
    ASSERT_EQ(psess.read(dst, 2u, 0u, &got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 1u);
    EXPECT_EQ(dst[0], expected[0]);
    // Feed final 1 byte -> completes second sample with carried byte.
    pdm_bus.rx_queue.push_back(bytes[3]);
    ASSERT_EQ(psess.read(dst + 1, 1u, 0u, &got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 1u);
    EXPECT_EQ(dst[1], expected[1]);
    EXPECT_EQ(psess.finish(), LHAL_IF_V2_OK);
}

TEST(AudioReviewFixes, HalfDuplexOnDemandRejectsPreOpenedBusAndFencesUnlockFault)
{
    static FakeI2sBus* g_last_bus = nullptr;
    auto factory                  = [](const bus::LocalResourceContext&,
                      const i2s::IBusConfig& cfg) -> result_t<std::unique_ptr<i2s::IBus>> {
        auto b = std::unique_ptr<FakeI2sBus>(new (std::nothrow) FakeI2sBus());
        if (!b) return make_unexpected(error::error_t::OUT_OF_RESOURCE);
        b->_config_override = cfg;
        b->applyConfigOverride();
        g_last_bus = b.get();
        return std::unique_ptr<i2s::IBus>(std::move(b));
    };

    bus::LocalBackend backend;
    bus::LocalPortableProvider<i2s::BusTraits> provider{factory};
    backend.registerPortableProvider(provider);
    i2s::BusView i2s_view{&backend};

    const auto bus_cfg = i2s::BusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2);
    I2sDuplexCoordinator coord{true};  // Shared-pin half-duplex (like Core2 GPIO 0)

    I2sAudioOut out;
    I2sAudioOutConfig out_cfg{};
    out_cfg.coordinator = &coord;
    ASSERT_EQ(out.begin(i2s_view, bus_cfg, out_cfg), LHAL_IF_V2_OK);
    auto oh = out.handle();

    FakePdmBus pdm_bus;
    PdmAudioIn in;
    PdmAudioInConfig in_cfg{};
    in_cfg.coordinator = &coord;
    ASSERT_EQ(in.begin(pdm_bus, in_cfg), LHAL_IF_V2_OK);
    auto ih = in.handle();

    const lhal_if_v2_audio_format_t mono16{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};

    // 1. Pre-open a compatible I2S bus externally: half-duplex on-demand start()
    //    must reject reusing an unowned bus (BUSY) and release the coordinator.
    auto external = i2s_view.acquire(bus_cfg);
    ASSERT_TRUE(external.has_value());
    EXPECT_EQ(oh.start(mono16), LHAL_IF_V2_BUSY);
    // Coordinator must have been released so peer can still start.
    ASSERT_EQ(ih.start(mono16), LHAL_IF_V2_OK);
    ASSERT_EQ(ih.stop(), LHAL_IF_V2_OK);

    // 2. Once external handle is closed, on-demand start() owns the bus and
    //    stop() closes it cleanly.
    ASSERT_TRUE(i2s_view.close(external.value()).has_value());
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    bool stopped = false;
    ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    // 3. If OwnedBus::close() returns BUSY during stop() (e.g., another handle
    //    temporarily holds an in-flight gate on the owned bus), stop() surfaces
    //    BUSY and retains the half-duplex coordinator so the peer stays blocked
    //    until the bus is actually closed on a subsequent start() or end().
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    auto borrowed = i2s_view.acquireOpen(bus_cfg);
    ASSERT_TRUE(borrowed.has_value());
    ASSERT_FALSE(borrowed.value().created);
    i2s::RxAccessor blocker;
    ASSERT_TRUE(blocker.bind(borrowed.value().handle).has_value());
    i2s::AccessConfig rx_acfg{};
    rx_acfg.setSampleRateHz(16000u).setBitsPerSample(16u).setChannels(1u);
    ASSERT_TRUE(blocker.setConfig(rx_acfg).has_value());
    ASSERT_TRUE(blocker.beginAccess().has_value());

    EXPECT_EQ(oh.stop(&stopped), LHAL_IF_V2_BUSY);
    EXPECT_TRUE(stopped);
    EXPECT_EQ(ih.start(mono16), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(oh.start(mono16), LHAL_IF_V2_BUSY);

    // Re-calling begin() while the owned bus is still BUSY must fail with BUSY
    // and retain the coordinator reservation rather than stranding it.
    EXPECT_EQ(out.begin(i2s_view, bus_cfg, out_cfg), LHAL_IF_V2_BUSY);
    EXPECT_EQ(ih.start(mono16), LHAL_IF_V2_INVALID_STATE);

    // Once the blocker releases the bus, begin() closes the old bus, releases
    // the old coordinator reservation, and succeeds cleanly.
    ASSERT_TRUE(blocker.endAccess().has_value());
    ASSERT_TRUE(blocker.unbind().has_value());
    ASSERT_EQ(out.begin(i2s_view, bus_cfg, out_cfg), LHAL_IF_V2_OK);
    oh = out.handle();
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    // And after clean stop + close, the half-duplex peer can now start.
    ASSERT_EQ(ih.start(mono16), LHAL_IF_V2_OK);
    ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    // 4. Non-owner end()/begin() while streaming defers unlock without releasing
    //    the owning task's mutex; owner end() cleans up safely.
    ASSERT_EQ(oh.start(mono16), LHAL_IF_V2_OK);
    lhal_if_v2_status_t other_rebegin = LHAL_IF_V2_OK;
    std::thread non_owner([&]() {
        out.end();
        out.end();  // Second non-owner end() must still defer unlock.
        other_rebegin = out.begin(i2s_view, bus_cfg, out_cfg);
    });
    non_owner.join();
    EXPECT_EQ(other_rebegin, LHAL_IF_V2_INVALID_STATE);
    // Owner task end() releases cleanly and allows re-begin.
    out.end();
    ASSERT_EQ(out.begin(i2s_view, bus_cfg, out_cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(ih.start(mono16), LHAL_IF_V2_OK);
    ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);

    // 5. Confirmed partial write prefix on error returns short OK without
    //    dropping accepted frames (prevents replay/duplication).
    FakeI2sBus partial_bus;
    I2sAudioOut partial_out;
    ASSERT_EQ(partial_out.begin(partial_bus), LHAL_IF_V2_OK);
    auto poh = partial_out.handle();
    ASSERT_EQ(poh.start(mono16), LHAL_IF_V2_OK);
    partial_bus.fail_tx_after_bytes = 2u;  // 1 mono S16_LE frame confirmed before IO_ERROR
    const int16_t two_samples[2]    = {0x1234, 0x5678};
    size_t sent                     = 0u;
    EXPECT_EQ(poh.write(two_samples, 2u, 1000u, &sent), LHAL_IF_V2_OK);
    EXPECT_EQ(sent, 1u);
    ASSERT_EQ(poh.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
