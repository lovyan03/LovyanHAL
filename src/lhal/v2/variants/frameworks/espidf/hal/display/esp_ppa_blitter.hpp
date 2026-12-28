// SPDX-License-Identifier: MIT
//
// ESP32-P4 (SOC_PPA_SUPPORTED) hardware 2D blitter provider implementing
// <lhal_if/v2/image/blitter.h> on top of ESP-IDF `driver/ppa.h`.
//
// Design invariants (verified against ESP-IDF v5.5.4 `ppa_srm.c` / `ppa_fill.c`):
// - Zero internal pixel buffers: operates directly on caller views.
// - Destination buffers MUST be pre-registered via `(base, size)` because
//   `lhal_if_v2_image_view_t` does not carry backing allocation capacity, while
//   PPA requires `out.buffer` and `out.buffer_size` aligned to cache line size.
// - Unregistered or hardware-incompatible views return `LHAL_IF_V2_UNSUPPORTED`
//   without side effects so `FallbackBlitter` can safely retry on CPU.
// - SRM client is registered on `begin()`; FILL client (which acquires the
//   separate `PPA_ENGINE_TYPE_BLEND` engine) is registered only when
//   `enable_fill` is true.
// - `ppa_do_scale_rotate_mirror()` performs `C2M` on input and `M2C` (invalidate
//   only, without `C2M`) on the full row span of the destination extended window
//   (expanded to cache line boundaries); callers must not leave un-flushed CPU
//   writes on destination rows overlapped by PPA SRM writes.
// - `ppa_do_fill()` takes ARGB8888 components (`fill_argb_color`) regardless of
//   `out.fill_cm` and converts to the output pixel format in hardware.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_PPA_BLITTER_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_PPA_BLITTER_HPP_

#if defined(ESP_PLATFORM) && defined(__has_include)
#if __has_include(<soc/soc_caps.h>) && __has_include(<driver/ppa.h>)

#include <soc/soc_caps.h>

#if defined(SOC_PPA_SUPPORTED) && SOC_PPA_SUPPORTED

#include "../../../../../hal/display/blitter.hpp"
#include "../../../../../hal/runtime/runtime.hpp"
#include "../../detail/esp_err_map.hpp"

#include <driver/ppa.h>
#include <esp_attr.h>
#include <esp_cache.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_memory_utils.h>
#include <esp_private/esp_cache_private.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <cstddef>
#include <cstdint>

namespace lhal::v2::variants::frameworks::espidf::display {

/// Destination backing buffer registration for ESP-IDF PPA (`out.buffer`, `out.buffer_size`).
struct EspPpaBufferRegion {
    void* base  = nullptr;
    size_t size = 0u;
};

struct EspPpaBlitterConfig {
    static constexpr size_t kMaxRegions = 4u;

    EspPpaBufferRegion dst_regions[kMaxRegions]{};
    size_t dst_region_count                = 0u;
    bool enable_fill                       = false;  ///< Also register PPA FILL client (acquires BLEND engine)
    ppa_data_burst_length_t data_burst_len = PPA_DATA_BURST_LENGTH_128;

    constexpr EspPpaBlitterConfig& addDstRegion(void* base, size_t size) & noexcept
    {
        if (dst_region_count < kMaxRegions && base != nullptr && size > 0u) {
            dst_regions[dst_region_count++] = EspPpaBufferRegion{base, size};
        }
        return *this;
    }
    constexpr EspPpaBlitterConfig& setEnableFill(bool v) & noexcept
    {
        enable_fill = v;
        return *this;
    }
    constexpr EspPpaBlitterConfig& setDataBurstLength(ppa_data_burst_length_t v) & noexcept
    {
        data_burst_len = v;
        return *this;
    }
};

/// Post-fallback CPU cache writeback helper for `FallbackBlitter` on ESP-IDF.
/// Flushes the written destination row span (`DIR_C2M | UNALIGNED`) so
/// `LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE` holds even when an edge/unaligned rect
/// falls back to `CpuBlitter`.
inline lhal_if_v2_status_t espPpaFallbackCacheSync(void* /*user_ctx*/, const lhal_if_v2_image_view_t* dst) noexcept
{
    if (dst == nullptr || dst->data == nullptr || dst->width == 0u || dst->height == 0u) {
        return LHAL_IF_V2_OK;
    }
#if !defined(SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE) || !SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    if (!esp_ptr_external_ram(dst->data)) {
        return LHAL_IF_V2_OK;
    }
#endif
    const int64_t first_row_off = static_cast<int64_t>(dst->y) * static_cast<int64_t>(dst->stride_bytes);
    const int64_t last_row_off =
        static_cast<int64_t>(static_cast<int32_t>(dst->y) + static_cast<int32_t>(dst->height) - 1) *
        static_cast<int64_t>(dst->stride_bytes);
    const int64_t lo_off  = (first_row_off <= last_row_off) ? first_row_off : last_row_off;
    const int64_t hi_off  = (first_row_off <= last_row_off) ? last_row_off : first_row_off;
    const size_t row_span = static_cast<size_t>(lhal::v2::display::detail::absStride(dst->stride_bytes));
    uint8_t* start        = static_cast<uint8_t*>(dst->data) + static_cast<ptrdiff_t>(lo_off);
    const size_t len      = static_cast<size_t>(hi_off - lo_off) + row_span;
    const esp_err_t err   = esp_cache_msync(start, len, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    if (err == ESP_OK || err == ESP_ERR_INVALID_ARG) {
        return LHAL_IF_V2_OK;
    }
    return LHAL_IF_V2_IO_ERROR;
}

class EspPpaBlitter {
public:
    EspPpaBlitter() noexcept = default;
    ~EspPpaBlitter() noexcept
    {
        end();
    }

    EspPpaBlitter(const EspPpaBlitter&)            = delete;
    EspPpaBlitter& operator=(const EspPpaBlitter&) = delete;

    lhal_if_v2_status_t begin(const EspPpaBlitterConfig& cfg) noexcept
    {
        lhal::v2::runtime::MutexGuard lock(_mutex);
        endLocked();
        size_t align = 0u;
        if (esp_cache_get_alignment(MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA, &align) != ESP_OK || align == 0u) {
            align = 64u;
        }
        _buf_align = align;

        _region_count = 0u;
        for (size_t i = 0u; i < cfg.dst_region_count && i < EspPpaBlitterConfig::kMaxRegions; ++i) {
            const auto& r = cfg.dst_regions[i];
            if (r.base != nullptr && r.size > 0u) {
                _regions[_region_count++] = r;
            }
        }

        ppa_client_config_t srm_cfg{};
        srm_cfg.oper_type             = PPA_OPERATION_SRM;
        srm_cfg.max_pending_trans_num = kMaxPendingSrm;
        srm_cfg.data_burst_length     = cfg.data_burst_len;
        esp_err_t err                 = ppa_register_client(&srm_cfg, &_srm_client);
        if (err != ESP_OK) {
            _srm_client = nullptr;
            return (err == ESP_ERR_NO_MEM) ? LHAL_IF_V2_OUT_OF_RESOURCE : LHAL_IF_V2_IO_ERROR;
        }
        _srm_done_sem = xSemaphoreCreateCounting(kMaxPendingSrm, 0u);
        if (_srm_done_sem == nullptr) {
            endLocked();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }
        ppa_event_callbacks_t cbs{};
        cbs.on_trans_done = &EspPpaBlitter::onSrmTransDone;
        err               = ppa_client_register_event_callbacks(_srm_client, &cbs);
        if (err != ESP_OK) {
            endLocked();
            return LHAL_IF_V2_IO_ERROR;
        }

        if (cfg.enable_fill) {
            ppa_client_config_t fill_cfg{};
            fill_cfg.oper_type             = PPA_OPERATION_FILL;
            fill_cfg.max_pending_trans_num = 1u;
            fill_cfg.data_burst_length     = cfg.data_burst_len;
            err                            = ppa_register_client(&fill_cfg, &_fill_client);
            if (err != ESP_OK) {
                endLocked();
                return (err == ESP_ERR_NO_MEM) ? LHAL_IF_V2_OUT_OF_RESOURCE : LHAL_IF_V2_IO_ERROR;
            }
        }

        _token = lhal::v2::display::detail::nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        lhal::v2::runtime::MutexGuard lock(_mutex);
        endLocked();
    }

    bool addDstRegion(void* base, size_t size) noexcept
    {
        lhal::v2::runtime::MutexGuard lock(_mutex);
        if (_region_count >= EspPpaBlitterConfig::kMaxRegions || base == nullptr || size == 0u) {
            return false;
        }
        _regions[_region_count++] = EspPpaBufferRegion{base, size};
        return true;
    }

    lhal::v2::display::BlitterHandle handle() noexcept
    {
        if (_token == 0u) {
            return {};
        }
        return lhal::v2::display::BlitterHandle{lhal_if_v2_blitter_handle_t{this, &kOps, _token}};
    }

private:
    // ESP-IDF <= v6.1.0 (`v5.5.4`, `v6.0.2`, `v6.1.0`) `ppa_core.c` releases
    // `engine_base->spinlock` between checking `next_start_trans == NULL` and
    // calling `xSemaphoreGiveFromISR(engine_base->sem)`, so enqueueing a second
    // NON_BLOCKING op concurrently with the completion ISR can strand the new op
    // in `trans_stailq` forever. Keep depth-1 there (still overlaps ~130 us/strip
    // with CPU rendering).
    // ESP-IDF >= v6.1.1 (release v6.1.1+; pre-fix 6.2.0-dev snapshots cannot
    // be distinguished via ESP_IDF_VERSION and are unsupported) replaces
    // `engine_base->sem` with `engine_base->busy`
    // checked/updated inside `engine_base->spinlock`, and recycles non-blocking
    // transactions via `ppa_recycle_transaction()` before invoking `done_cb`,
    // making queued depth > 1 safe when this blitter owns the SRM engine.
#if defined(ESP_IDF_VERSION) && defined(ESP_IDF_VERSION_VAL) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 1)
    static constexpr uint32_t kMaxPendingSrm = 4u;
#else
    static constexpr uint32_t kMaxPendingSrm = 1u;
#endif

    static bool IRAM_ATTR onSrmTransDone(ppa_client_handle_t /*client*/, ppa_event_data_t* /*edata*/,
                                         void* user_data) noexcept
    {
        auto* sem = static_cast<SemaphoreHandle_t>(user_data);
        if (sem == nullptr) {
            return false;
        }
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(sem, &woken);
        return woken == pdTRUE;
    }

    lhal_if_v2_status_t waitIdleLocked(uint32_t timeout_us) noexcept
    {
        if (_srm_pending == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (_srm_done_sem == nullptr) {
            _srm_pending = 0u;
            return LHAL_IF_V2_IO_ERROR;
        }
        if (timeout_us == 0u) {
            while (_srm_pending > 0u) {
                if (xSemaphoreTake(_srm_done_sem, 0u) != pdTRUE) {
                    return LHAL_IF_V2_BUSY;
                }
                --_srm_pending;
            }
            return LHAL_IF_V2_OK;
        }
        if (timeout_us == UINT32_MAX) {
            while (_srm_pending > 0u) {
                if (xSemaphoreTake(_srm_done_sem, portMAX_DELAY) != pdTRUE) {
                    return LHAL_IF_V2_IO_ERROR;
                }
                --_srm_pending;
            }
            return LHAL_IF_V2_OK;
        }
        const uint64_t ticks =
            (static_cast<uint64_t>(timeout_us) * static_cast<uint64_t>(configTICK_RATE_HZ) + 999999ULL) / 1000000ULL;
        // Add 1 tick to cover the partial tick currently in progress so a
        // finite non-zero timeout never expires before `timeout_us`.
        const uint64_t clamped  = (ticks == 0ULL) ? 1ULL : (ticks + 1ULL);
        const uint64_t max_b    = static_cast<uint64_t>(portMAX_DELAY / 2u);
        const TickType_t budget = (clamped > max_b) ? static_cast<TickType_t>(max_b) : static_cast<TickType_t>(clamped);
        const TickType_t start  = xTaskGetTickCount();
        while (_srm_pending > 0u) {
            const TickType_t elapsed = xTaskGetTickCount() - start;
            const TickType_t rem     = (elapsed >= budget) ? 0u : static_cast<TickType_t>(budget - elapsed);
            if (xSemaphoreTake(_srm_done_sem, rem) != pdTRUE) {
                return LHAL_IF_V2_TIMEOUT_ERROR;
            }
            --_srm_pending;
        }
        return LHAL_IF_V2_OK;
    }

    void endLocked() noexcept
    {
        _token                        = 0u;
        const lhal_if_v2_status_t wst = waitIdleLocked(UINT32_MAX);
        bool srm_unreg_ok             = (_srm_client == nullptr);
        if (_fill_client != nullptr) {
            (void)ppa_unregister_client(_fill_client);
            _fill_client = nullptr;
        }
        if (_srm_client != nullptr) {
            srm_unreg_ok = (ppa_unregister_client(_srm_client) == ESP_OK);
            _srm_client  = nullptr;
        }
        if (_srm_done_sem != nullptr) {
            // Only delete the semaphore when all in-flight SRM ops drained and
            // unregister succeeded; otherwise detach without deleting so a late
            // completion ISR cannot trigger use-after-delete.
            if (wst == LHAL_IF_V2_OK && _srm_pending == 0u && srm_unreg_ok) {
                vSemaphoreDelete(_srm_done_sem);
            }
            _srm_done_sem = nullptr;
        }
        _srm_pending  = 0u;
        _region_count = 0u;
    }

    static EspPpaBlitter* selfFrom(void* ctx, uint64_t token) noexcept
    {
        if (ctx == nullptr || token == 0u) {
            return nullptr;
        }
        auto* self = static_cast<EspPpaBlitter*>(ctx);
        return (self->_token == token) ? self : nullptr;
    }

    const EspPpaBufferRegion* findDstRegion(const void* base) const noexcept
    {
        for (size_t i = 0u; i < _region_count; ++i) {
            if (_regions[i].base == base) {
                return &_regions[i];
            }
        }
        return nullptr;
    }

    static bool mapSrmInFormat(uint32_t fmt_id, ppa_srm_color_mode_t& out_cm, bool& out_byte_swap,
                               bool& out_rgb_swap) noexcept
    {
        out_byte_swap = false;
        out_rgb_swap  = false;
        switch (fmt_id) {
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
                out_cm = PPA_SRM_COLOR_MODE_RGB565;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_BE:
                out_cm        = PPA_SRM_COLOR_MODE_RGB565;
                out_byte_swap = true;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
                out_cm = PPA_SRM_COLOR_MODE_RGB888;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB888:
                out_cm       = PPA_SRM_COLOR_MODE_RGB888;
                out_rgb_swap = true;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
                out_cm = PPA_SRM_COLOR_MODE_ARGB8888;
                return true;
            default:
                return false;
        }
    }

    static bool mapSrmOutFormat(uint32_t fmt_id, ppa_srm_color_mode_t& out_cm) noexcept
    {
        switch (fmt_id) {
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
                out_cm = PPA_SRM_COLOR_MODE_RGB565;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
                out_cm = PPA_SRM_COLOR_MODE_RGB888;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
                out_cm = PPA_SRM_COLOR_MODE_ARGB8888;
                return true;
            default:
                return false;
        }
    }

    static bool mapFillOutFormat(uint32_t fmt_id, ppa_fill_color_mode_t& out_cm) noexcept
    {
        switch (fmt_id) {
            case LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE:
                out_cm = PPA_FILL_COLOR_MODE_RGB565;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGR888:
                out_cm = PPA_FILL_COLOR_MODE_RGB888;
                return true;
            case LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888:
                out_cm = PPA_FILL_COLOR_MODE_ARGB8888;
                return true;
            default:
                return false;
        }
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_blitter_info_t* out_info) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint32_t caps = LHAL_IF_V2_BLITTER_CAP_CONVERT | LHAL_IF_V2_BLITTER_CAP_BYTE_SWAP |
                        LHAL_IF_V2_BLITTER_CAP_TRANSFORM | LHAL_IF_V2_BLITTER_CAP_SCALE |
                        LHAL_IF_V2_BLITTER_CAP_DMA_VISIBLE | LHAL_IF_V2_BLITTER_CAP_ASYNC;
        if (self->_fill_client != nullptr) {
            caps |= LHAL_IF_V2_BLITTER_CAP_FILL;
        }
        out_info->caps           = caps;
        out_info->dst_addr_align = static_cast<uint16_t>(self->_buf_align);
        out_info->dst_size_align = static_cast<uint16_t>(self->_buf_align);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t runBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                       const lhal_if_v2_image_const_view_t* src, uint32_t flags,
                                       bool non_blocking) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if ((flags & ~lhal::v2::display::blitter_detail::kAllBlitterFlags) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal::v2::display::blitter_detail::isViewValid(dst) ||
            !lhal::v2::display::blitter_detail::isViewValid(src)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool dst_empty = (dst->width == 0u || dst->height == 0u);
        const bool src_empty = (src->width == 0u || src->height == 0u);
        if (dst_empty && src_empty) {
            if (!non_blocking) {
                lhal::v2::runtime::MutexGuard lock(self->_mutex);
                if (self->_token != token || self->_srm_client == nullptr) {
                    return LHAL_IF_V2_CLOSED;
                }
                return self->waitIdleLocked(UINT32_MAX);
            }
            return LHAL_IF_V2_OK;
        }
        if (dst_empty != src_empty) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        // PPA requires positive strides aligned to bytes_per_pixel.
        if (dst->stride_bytes <= 0 || src->stride_bytes <= 0 || dst->format->bits_per_pixel < 8u ||
            src->format->bits_per_pixel < 8u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const uint32_t src_bpp = src->format->bytes_per_pixel;
        const uint32_t dst_bpp = dst->format->bytes_per_pixel;
        if ((static_cast<uint32_t>(src->stride_bytes) % src_bpp) != 0u ||
            (static_cast<uint32_t>(dst->stride_bytes) % dst_bpp) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        ppa_srm_color_mode_t in_cm{};
        ppa_srm_color_mode_t out_cm{};
        bool byte_swap = false;
        bool rgb_swap  = false;
        if (!mapSrmInFormat(src->format->format_id, in_cm, byte_swap, rgb_swap) ||
            !mapSrmOutFormat(dst->format->format_id, out_cm)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        // PPA widens RGB565 by a left shift (0xFFFF becomes F8 FC F8), while
        // blit() promises bit replication unless it scales or FLAG_FAST is set.
        // Leave those to the CPU; scaled copies have no CPU path and stay on PPA.
        const bool swap_wh       = (flags & LHAL_IF_V2_BLITTER_FLAG_ROT_90) != 0u;
        const uint32_t eff_dst_w = swap_wh ? dst->height : dst->width;
        const uint32_t eff_dst_h = swap_wh ? dst->width : dst->height;
        if ((flags & LHAL_IF_V2_BLITTER_FLAG_FAST) == 0u && in_cm == PPA_SRM_COLOR_MODE_RGB565 &&
            out_cm != PPA_SRM_COLOR_MODE_RGB565 && eff_dst_w == src->width && eff_dst_h == src->height) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        // Destination must be a pre-registered RAM buffer aligned to cache line size.
        if (!esp_ptr_internal(dst->data) && !esp_ptr_external_ram(dst->data)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const size_t align = self->_buf_align;
        if ((reinterpret_cast<uintptr_t>(dst->data) & (align - 1u)) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        lhal::v2::runtime::MutexGuard lock(self->_mutex);
        if (self->_token != token || self->_srm_client == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        const EspPpaBufferRegion* region = self->findDstRegion(dst->data);
        if (region == nullptr || (region->size & (align - 1u)) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        const uint32_t dst_pic_w = static_cast<uint32_t>(dst->stride_bytes) / dst_bpp;
        const uint32_t dst_pic_h = static_cast<uint32_t>(dst->y) + static_cast<uint32_t>(dst->height);
        const uint64_t min_bytes = static_cast<uint64_t>(dst_pic_w) * static_cast<uint64_t>(dst_pic_h) * dst_bpp;
        if (min_bytes > static_cast<uint64_t>(region->size) ||
            (static_cast<uint32_t>(dst->x) + dst->width) > dst_pic_w) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        const uint32_t src_pic_w = static_cast<uint32_t>(src->stride_bytes) / src_bpp;
        const uint32_t src_pic_h = static_cast<uint32_t>(src->y) + static_cast<uint32_t>(src->height);

        // PPA rotates first and then mirrors along the output axes, which is the
        // order blitter.h defines, so rotation and mirror flags map one to one.
        ppa_srm_rotation_angle_t rot = PPA_SRM_ROTATION_ANGLE_0;
        switch (flags & LHAL_IF_V2_BLITTER_FLAG_ROT_MASK) {
            case LHAL_IF_V2_BLITTER_FLAG_ROT_90:
                rot = PPA_SRM_ROTATION_ANGLE_270;  // PPA angle is CCW; C-ABI flag is CW
                break;
            case LHAL_IF_V2_BLITTER_FLAG_ROT_180:
                rot = PPA_SRM_ROTATION_ANGLE_180;
                break;
            case LHAL_IF_V2_BLITTER_FLAG_ROT_270:
                rot = PPA_SRM_ROTATION_ANGLE_90;
                break;
            default:
                break;
        }

        // PPA SRM quantizes scale factors to 1/16 steps (truncating fractional bits).
        // Reject ratios that cannot be represented exactly so dst is never partially written.
        if (((eff_dst_w * 16u) % src->width) != 0u || ((eff_dst_h * 16u) % src->height) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const float scale_x = static_cast<float>(eff_dst_w) / static_cast<float>(src->width);
        const float scale_y = static_cast<float>(eff_dst_h) / static_cast<float>(src->height);

        if (!non_blocking) {
            const lhal_if_v2_status_t wst = self->waitIdleLocked(UINT32_MAX);
            if (wst != LHAL_IF_V2_OK) {
                return wst;
            }
        } else if (self->_srm_pending >= kMaxPendingSrm) {
            if (xSemaphoreTake(self->_srm_done_sem, portMAX_DELAY) != pdTRUE) {
                return LHAL_IF_V2_IO_ERROR;
            }
            --self->_srm_pending;
        }

        ppa_srm_oper_config_t srm{};
        srm.in.buffer         = src->data;
        srm.in.pic_w          = src_pic_w;
        srm.in.pic_h          = src_pic_h;
        srm.in.block_w        = src->width;
        srm.in.block_h        = src->height;
        srm.in.block_offset_x = src->x;
        srm.in.block_offset_y = src->y;
        srm.in.srm_cm         = in_cm;

        srm.out.buffer         = dst->data;
        srm.out.buffer_size    = region->size;
        srm.out.pic_w          = dst_pic_w;
        srm.out.pic_h          = dst_pic_h;
        srm.out.block_offset_x = dst->x;
        srm.out.block_offset_y = dst->y;
        srm.out.srm_cm         = out_cm;

        srm.rotation_angle = rot;
        srm.scale_x        = scale_x;
        srm.scale_y        = scale_y;
        srm.mirror_x       = (flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_X) != 0u;
        srm.mirror_y       = (flags & LHAL_IF_V2_BLITTER_FLAG_MIRROR_Y) != 0u;
        srm.rgb_swap       = rgb_swap;
        srm.byte_swap      = byte_swap;
        if ((src->format->flags & LHAL_IF_V2_PIXEL_FMT_FLAG_HAS_ALPHA) == 0u &&
            dst->format->format_id == LHAL_IF_V2_PIXEL_FMT_ID_BGRA8888) {
            srm.alpha_update_mode = PPA_ALPHA_FIX_VALUE;
            srm.alpha_fix_val     = 0xFFu;
        }
        // Always submit SRM via NON_BLOCKING + `_srm_done_sem` (and drain
        // immediately for synchronous calls) so every completion synchronizes
        // via `done_cb`. On IDF <= v6.1.0, `done_cb` fires after `ppa_core.c`
        // releases `engine_base->sem` (avoiding the SMP race between BLOCKING
        // completion and a subsequent NON_BLOCKING submit). On IDF >= v6.1.1,
        // `done_cb` fires after `ppa_recycle_transaction()` has returned the
        // transaction element to `trans_elm_ptr_queue`, so waiting on
        // `_srm_done_sem` also guarantees the slot is reusable.
        srm.mode      = PPA_TRANS_MODE_NON_BLOCKING;
        srm.user_data = static_cast<void*>(self->_srm_done_sem);

        const esp_err_t err = ppa_do_scale_rotate_mirror(self->_srm_client, &srm);
        if (err == ESP_OK) {
            ++self->_srm_pending;
            if (!non_blocking) {
                return self->waitIdleLocked(UINT32_MAX);
            }
            return LHAL_IF_V2_OK;
        }
        if (err == ESP_ERR_INVALID_ARG) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return LHAL_IF_V2_IO_ERROR;
    }

    static lhal_if_v2_status_t opBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                      const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        return runBlit(ctx, token, dst, src, flags, false);
    }

    static lhal_if_v2_status_t extSubmitBlit(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                             const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        return runBlit(ctx, token, dst, src, flags, true);
    }

    static lhal_if_v2_status_t extWaitIdle(void* ctx, uint64_t token, uint32_t timeout_us) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        lhal::v2::runtime::MutexGuard lock(self->_mutex);
        if (self->_token != token || self->_srm_client == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->waitIdleLocked(timeout_us);
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_BLITTER_EXT_ASYNC) {
            return &kExtAsync;
        }
        if (ext_id == lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId) {
            return &kExtAsyncQueue;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_view_t* dst,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = selfFrom(ctx, token);
        if (self == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_BLITTER_FLAG_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal::v2::display::blitter_detail::isViewValid(dst)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (dst->width == 0u || dst->height == 0u) {
            lhal::v2::runtime::MutexGuard lock(self->_mutex);
            if (self->_token != token) {
                return LHAL_IF_V2_CLOSED;
            }
            return self->waitIdleLocked(UINT32_MAX);
        }
        if (self->_fill_client == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (dst->stride_bytes <= 0 || dst->format->bits_per_pixel < 8u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const uint32_t dst_bpp = dst->format->bytes_per_pixel;
        if ((static_cast<uint32_t>(dst->stride_bytes) % dst_bpp) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        ppa_fill_color_mode_t out_cm{};
        if (!mapFillOutFormat(dst->format->format_id, out_cm)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!esp_ptr_internal(dst->data) && !esp_ptr_external_ram(dst->data)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const size_t align = self->_buf_align;
        if ((reinterpret_cast<uintptr_t>(dst->data) & (align - 1u)) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        lhal::v2::runtime::MutexGuard lock(self->_mutex);
        if (self->_token != token) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_fill_client == nullptr) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const EspPpaBufferRegion* region = self->findDstRegion(dst->data);
        if (region == nullptr || (region->size & (align - 1u)) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        const uint32_t dst_pic_w = static_cast<uint32_t>(dst->stride_bytes) / dst_bpp;
        const uint32_t dst_pic_h = static_cast<uint32_t>(dst->y) + static_cast<uint32_t>(dst->height);
        const uint64_t min_bytes = static_cast<uint64_t>(dst_pic_w) * static_cast<uint64_t>(dst_pic_h) * dst_bpp;
        if (min_bytes > static_cast<uint64_t>(region->size) ||
            (static_cast<uint32_t>(dst->x) + dst->width) > dst_pic_w) {
            return LHAL_IF_V2_UNSUPPORTED;
        }

        const lhal_if_v2_status_t wst = self->waitIdleLocked(UINT32_MAX);
        if (wst != LHAL_IF_V2_OK) {
            return wst;
        }

        ppa_fill_oper_config_t fill{};
        fill.out.buffer         = dst->data;
        fill.out.buffer_size    = region->size;
        fill.out.pic_w          = dst_pic_w;
        fill.out.pic_h          = dst_pic_h;
        fill.out.block_offset_x = dst->x;
        fill.out.block_offset_y = dst->y;
        fill.out.fill_cm        = out_cm;
        fill.fill_block_w       = dst->width;
        fill.fill_block_h       = dst->height;
        // PPA fill always interprets fill_argb_color as 8-bit A/R/G/B and converts
        // to out.fill_cm in hardware.
        if (dst->format->format_id == LHAL_IF_V2_PIXEL_FMT_ID_RGB565_LE) {
            const uint16_t p       = static_cast<uint16_t>(raw_color & 0xFFFFu);
            const uint8_t r5       = static_cast<uint8_t>((p >> 11) & 0x1Fu);
            const uint8_t g6       = static_cast<uint8_t>((p >> 5) & 0x3Fu);
            const uint8_t b5       = static_cast<uint8_t>(p & 0x1Fu);
            fill.fill_argb_color.r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
            fill.fill_argb_color.g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
            fill.fill_argb_color.b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
            fill.fill_argb_color.a = 0xFFu;
        } else if (dst->format->format_id == LHAL_IF_V2_PIXEL_FMT_ID_BGR888) {
            fill.fill_argb_color.b = static_cast<uint8_t>(raw_color & 0xFFu);
            fill.fill_argb_color.g = static_cast<uint8_t>((raw_color >> 8) & 0xFFu);
            fill.fill_argb_color.r = static_cast<uint8_t>((raw_color >> 16) & 0xFFu);
            fill.fill_argb_color.a = 0xFFu;
        } else {
            fill.fill_color_val = raw_color;
        }
        fill.mode = PPA_TRANS_MODE_BLOCKING;

        const esp_err_t err = ppa_do_fill(self->_fill_client, &fill);
        if (err == ESP_OK) {
            return LHAL_IF_V2_OK;
        }
        if (err == ESP_ERR_INVALID_ARG) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        return LHAL_IF_V2_IO_ERROR;
    }

    static constexpr lhal_if_v2_blitter_ext_async_t kExtAsync{
        &EspPpaBlitter::extSubmitBlit,
        &EspPpaBlitter::extWaitIdle,
    };

    static constexpr lhal::v2::display::detail::PrivateAsyncQueueExt kExtAsyncQueue{kMaxPendingSrm};
    static_assert(lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId >= LHAL_IF_V2_BLITTER_EXT_PRIVATE_BASE &&
                  lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId <= LHAL_IF_V2_BLITTER_EXT_PRIVATE_END &&
                  lhal::v2::display::detail::kPrivateBlitterAsyncQueueExtId != LHAL_IF_V2_BLITTER_EXT_ASYNC);

    static constexpr lhal_if_v2_blitter_ops_t kOps{
        &EspPpaBlitter::opGetInfo,
        &EspPpaBlitter::opBlit,
        &EspPpaBlitter::opFillRect,
        &EspPpaBlitter::opQueryExt,
    };

    lhal::v2::runtime::Mutex _mutex{};
    EspPpaBufferRegion _regions[EspPpaBlitterConfig::kMaxRegions]{};
    size_t _region_count             = 0u;
    size_t _buf_align                = 64u;
    ppa_client_handle_t _srm_client  = nullptr;
    ppa_client_handle_t _fill_client = nullptr;
    SemaphoreHandle_t _srm_done_sem  = nullptr;
    uint32_t _srm_pending            = 0u;
    uint64_t _token                  = 0u;
};

}  // namespace lhal::v2::variants::frameworks::espidf::display

#endif  // defined(SOC_PPA_SUPPORTED) && SOC_PPA_SUPPORTED
#endif  // __has_include(<soc/soc_caps.h>) && __has_include(<driver/ppa.h>)
#endif  // defined(ESP_PLATFORM) && defined(__has_include)

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_DISPLAY_ESP_PPA_BLITTER_HPP_
