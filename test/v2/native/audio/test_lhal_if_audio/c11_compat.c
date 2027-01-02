/* SPDX-License-Identifier: MIT */
#include <lhal_if/v2/audio/format.h>
#include <lhal_if/v2/audio/input.h>
#include <lhal_if/v2/audio/output.h>

_Static_assert(LHAL_IF_V2_AUDIO_FORMAT_ABI_ID == 0x02000001u, "audio format ABI");
_Static_assert(LHAL_IF_V2_AUDIO_OUT_ABI_ID == 0x02000001u, "audio out ABI");
_Static_assert(LHAL_IF_V2_AUDIO_IN_ABI_ID == 0x02000001u, "audio in ABI");

_Static_assert(sizeof(lhal_if_v2_audio_format_t) == 8, "audio format layout");
_Static_assert(sizeof(lhal_if_v2_audio_info_t) == 24, "audio info layout");
_Static_assert(sizeof(lhal_if_v2_audio_gain_range_t) == 8, "audio gain range layout");

_Static_assert(offsetof(lhal_if_v2_audio_format_t, sample_rate_hz) == 0, "rate offset");
_Static_assert(offsetof(lhal_if_v2_audio_format_t, sample_format) == 4, "fmt offset");
_Static_assert(offsetof(lhal_if_v2_audio_format_t, channels) == 6, "ch offset");
_Static_assert(offsetof(lhal_if_v2_audio_format_t, flags) == 7, "flags offset");

_Static_assert(offsetof(lhal_if_v2_audio_info_t, default_format) == 0, "info default_format offset");
_Static_assert(offsetof(lhal_if_v2_audio_info_t, peer_active_format) == 8, "info peer_active_format offset");
_Static_assert(offsetof(lhal_if_v2_audio_info_t, caps) == 16, "info caps offset");
_Static_assert(offsetof(lhal_if_v2_audio_info_t, state) == 20, "info state offset");
_Static_assert(offsetof(lhal_if_v2_audio_info_t, reserved) == 21, "info reserved offset");

_Static_assert(offsetof(lhal_if_v2_audio_gain_range_t, min_centi_db) == 0, "gain min offset");
_Static_assert(offsetof(lhal_if_v2_audio_gain_range_t, max_centi_db) == 2, "gain max offset");
_Static_assert(offsetof(lhal_if_v2_audio_gain_range_t, step_centi_db) == 4, "gain step offset");
_Static_assert(offsetof(lhal_if_v2_audio_gain_range_t, step_count) == 6, "gain count offset");

_Static_assert(LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE == 1u, "S16_LE enum");
_Static_assert(LHAL_IF_V2_AUDIO_STATE_STOPPED == 0u, "STOPPED enum");
_Static_assert(LHAL_IF_V2_AUDIO_STATE_RUNNING == 1u, "RUNNING enum");
_Static_assert(LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL == (1u << 0), "CAP_BUFFER_LEVEL");
_Static_assert(LHAL_IF_V2_AUDIO_CAP_EXT_GAIN == (1u << 1), "CAP_EXT_GAIN");
_Static_assert(LHAL_IF_V2_AUDIO_CAP_EXT_POWER == (1u << 2), "CAP_EXT_POWER");
_Static_assert(LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN == (1u << 3), "CAP_EXT_DRAIN");
_Static_assert(LHAL_IF_V2_AUDIO_CAP_HALF_DUPLEX == (1u << 4), "CAP_HALF_DUPLEX");
_Static_assert(LHAL_IF_V2_AUDIO_STOP_NONE == 0u, "STOP_NONE");

lhal_if_v2_status_t audio_c11_probe(lhal_if_v2_audio_out_handle_t out, lhal_if_v2_audio_in_handle_t in)
{
    lhal_if_v2_audio_info_t out_info;
    lhal_if_v2_audio_info_t in_info;
    if (out.ops->get_info(out.ctx, out.token, &out_info) != LHAL_IF_V2_OK) return LHAL_IF_V2_IO_ERROR;
    if (in.ops->get_info(in.ctx, in.token, &in_info) != LHAL_IF_V2_OK) return LHAL_IF_V2_IO_ERROR;
    if (out_info.state != LHAL_IF_V2_AUDIO_STATE_STOPPED || in_info.state != LHAL_IF_V2_AUDIO_STATE_STOPPED) {
        return LHAL_IF_V2_INVALID_STATE;
    }

    const lhal_if_v2_audio_format_t fmt = {48000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    if (lhal_if_v2_audio_sample_bytes(fmt.sample_format) != 2u) return LHAL_IF_V2_IO_ERROR;
    if (lhal_if_v2_audio_frame_bytes(&fmt) != 4u) return LHAL_IF_V2_IO_ERROR;
    if (!lhal_if_v2_audio_format_equals(&fmt, &fmt)) return LHAL_IF_V2_IO_ERROR;

    if (in.ops->start(in.ctx, in.token, &fmt) != LHAL_IF_V2_OK) return LHAL_IF_V2_IO_ERROR;
    if (out.ops->start(out.ctx, out.token, &fmt) != LHAL_IF_V2_OK) return LHAL_IF_V2_IO_ERROR;

    int16_t buf[8] = {0};
    size_t got     = 0;
    lhal_if_v2_status_t st = in.ops->read(in.ctx, in.token, buf, 4u, 0u, &got);
    if (st != LHAL_IF_V2_OK || got != 4u) return LHAL_IF_V2_IO_ERROR;

    size_t sent = 0;
    st          = out.ops->write(out.ctx, out.token, buf, got, 0u, &sent);
    if (st != LHAL_IF_V2_OK || sent != 4u) return LHAL_IF_V2_IO_ERROR;

    if ((out_info.caps & LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN) != 0u && out.ops->query_ext != NULL) {
        const lhal_if_v2_audio_ext_drain_t* d =
            (const lhal_if_v2_audio_ext_drain_t*)out.ops->query_ext(out.ctx, out.token, LHAL_IF_V2_AUDIO_EXT_DRAIN);
        if (d == NULL || d->drain == NULL) return LHAL_IF_V2_IO_ERROR;
        if (d->drain(out.ctx, out.token, 0u) != LHAL_IF_V2_OK) return LHAL_IF_V2_IO_ERROR;
    }

    uint8_t out_stopped = 0u;
    uint8_t in_stopped  = 0u;
    if (out.ops->stop(out.ctx, out.token, LHAL_IF_V2_AUDIO_STOP_NONE, &out_stopped) != LHAL_IF_V2_OK ||
        out_stopped != 1u) {
        return LHAL_IF_V2_IO_ERROR;
    }
    if (in.ops->stop(in.ctx, in.token, LHAL_IF_V2_AUDIO_STOP_NONE, &in_stopped) != LHAL_IF_V2_OK || in_stopped != 1u) {
        return LHAL_IF_V2_IO_ERROR;
    }
    return LHAL_IF_V2_OK;
}
