// SPDX-License-Identifier: MIT
#pragma once

#include <lhal_if/v2/common.h>
#include <esp_attr.h>
#include <esp_lcd_mipi_dsi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace lhal::v2::boards::detail {

template <typename Cbs, typename = void>
struct HasOnFrameBufComplete : std::false_type {};

template <typename Cbs>
struct HasOnFrameBufComplete<Cbs, std::void_t<decltype(std::declval<Cbs&>().on_frame_buf_complete)>> : std::true_type {
};

template <typename Cbs, typename Cb>
inline void setDpiRefreshCb(Cbs& cbs, Cb cb) noexcept
{
    if constexpr (HasOnFrameBufComplete<Cbs>::value) {
        cbs.on_frame_buf_complete = cb;
    } else {
        cbs.on_refresh_done = cb;
    }
}

/// Shared MIPI-DSI DPI VSYNC sequence + semaphore helper for ESP32-P4 boards.
/// Lifecycle contract: callers MUST delete the DPI panel (`esp_lcd_panel_del`)
/// before calling `end()` so the `on_refresh_done` ISR cannot touch `sem_` or
/// `seq_` after destruction.
class DpiVsyncHelper {
public:
    static constexpr uint8_t kMaxFrameBuffers = 3u;

    DpiVsyncHelper()                                 = default;
    DpiVsyncHelper(const DpiVsyncHelper&)            = delete;
    DpiVsyncHelper& operator=(const DpiVsyncHelper&) = delete;
    ~DpiVsyncHelper()
    {
        end();
    }

    bool begin(esp_lcd_panel_handle_t dpi_panel) noexcept
    {
        end();
        if (dpi_panel == nullptr) {
            return false;
        }
        sem_ = xSemaphoreCreateBinary();
        if (sem_ == nullptr) {
            return false;
        }
        seq_.store(0u, std::memory_order_relaxed);

        esp_lcd_dpi_panel_event_callbacks_t cbs{};
        setDpiRefreshCb(cbs, &DpiVsyncHelper::onRefreshDone);
        if (esp_lcd_dpi_panel_register_event_callbacks(dpi_panel, &cbs, this) != ESP_OK) {
            end();
            return false;
        }
        return true;
    }

    /// Release semaphore resources. Must only be called after `dpi_panel` has
    /// been deleted (or if callback registration failed).
    void end() noexcept
    {
        if (sem_ != nullptr) {
            vSemaphoreDelete(sem_);
            sem_ = nullptr;
        }
        seq_.store(0u, std::memory_order_relaxed);
    }

    /// Detach without deleting the semaphore when `esp_lcd_panel_del` failed and
    /// the DPI ISR may still fire, avoiding ISR use-after-delete.
    void detach() noexcept
    {
        sem_ = nullptr;
        seq_.store(0u, std::memory_order_relaxed);
    }

    static uint32_t getVsyncSeq(void* user_ctx) noexcept
    {
        auto* self = static_cast<DpiVsyncHelper*>(user_ctx);
        return (self != nullptr) ? self->seq_.load(std::memory_order_acquire) : 0u;
    }

    static lhal_if_v2_status_t waitVsync(void* user_ctx, uint32_t timeout_us) noexcept
    {
        auto* self = static_cast<DpiVsyncHelper*>(user_ctx);
        if (self == nullptr || self->sem_ == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (timeout_us == 0u) {
            return LHAL_IF_V2_TIMEOUT_ERROR;
        }

        const uint32_t start_seq = self->seq_.load(std::memory_order_acquire);
        if (timeout_us == UINT32_MAX) {
            while (self->seq_.load(std::memory_order_acquire) == start_seq) {
                (void)xSemaphoreTake(self->sem_, portMAX_DELAY);
            }
            return LHAL_IF_V2_OK;
        }

        const uint32_t ms = (timeout_us > (UINT32_MAX - 999u)) ? (UINT32_MAX / 1000u) : ((timeout_us + 999u) / 1000u);
        TickType_t remaining = pdMS_TO_TICKS(ms);
        if (remaining == 0u) {
            remaining = 1u;
        }
        const TickType_t start_tick = xTaskGetTickCount();
        while (self->seq_.load(std::memory_order_acquire) == start_seq) {
            const TickType_t elapsed = xTaskGetTickCount() - start_tick;
            if (elapsed >= remaining) {
                return (self->seq_.load(std::memory_order_acquire) != start_seq) ? LHAL_IF_V2_OK
                                                                                 : LHAL_IF_V2_TIMEOUT_ERROR;
            }
            if (xSemaphoreTake(self->sem_, remaining - elapsed) != pdTRUE) {
                return (self->seq_.load(std::memory_order_acquire) != start_seq) ? LHAL_IF_V2_OK
                                                                                 : LHAL_IF_V2_TIMEOUT_ERROR;
            }
        }
        return LHAL_IF_V2_OK;
    }

    static bool getFrameBuffers(esp_lcd_panel_handle_t dpi_panel, uint8_t count, void** out_fbs) noexcept
    {
        if (dpi_panel == nullptr || out_fbs == nullptr || count < 1u || count > kMaxFrameBuffers) {
            return false;
        }
        esp_err_t err = ESP_ERR_INVALID_ARG;
        switch (count) {
            case 1u:
                err = esp_lcd_dpi_panel_get_frame_buffer(dpi_panel, 1, &out_fbs[0]);
                break;
            case 2u:
                err = esp_lcd_dpi_panel_get_frame_buffer(dpi_panel, 2, &out_fbs[0], &out_fbs[1]);
                break;
            case 3u:
                err = esp_lcd_dpi_panel_get_frame_buffer(dpi_panel, 3, &out_fbs[0], &out_fbs[1], &out_fbs[2]);
                break;
            default:
                return false;
        }
        if (err != ESP_OK) {
            return false;
        }
        for (uint8_t i = 0u; i < count; ++i) {
            if (out_fbs[i] == nullptr) {
                return false;
            }
        }
        return true;
    }

private:
    static bool IRAM_ATTR onRefreshDone(esp_lcd_panel_handle_t /*panel*/, esp_lcd_dpi_panel_event_data_t* /*edata*/,
                                        void* user_ctx)
    {
        auto* self = static_cast<DpiVsyncHelper*>(user_ctx);
        self->seq_.fetch_add(1u, std::memory_order_release);
        BaseType_t woken = pdFALSE;
        if (self->sem_ != nullptr) {
            (void)xSemaphoreGiveFromISR(self->sem_, &woken);
        }
        return woken == pdTRUE;
    }

    SemaphoreHandle_t sem_ = nullptr;
    std::atomic<uint32_t> seq_{0u};
};

}  // namespace lhal::v2::boards::detail
