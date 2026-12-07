// SPDX-License-Identifier: MIT
#pragma once
#include <cstddef>
#include <cstdint>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
using tinyusb_cdcacm_itf_t      = int;
constexpr int TINYUSB_CDC_ACM_0 = 0, TINYUSB_CDC_ACM_MAX = 2, CDC_EVENT_RX = 0;
struct cdcacm_event_t {};
struct tinyusb_config_cdcacm_t {
    int cdc_port;
    void (*callback_rx)(int, cdcacm_event_t*);
};
inline esp_err_t m5hal_fake_cdc_drain_error = ESP_OK;
inline esp_err_t tusb_cdc_acm_init(const tinyusb_config_cdcacm_t*)
{
    return ESP_OK;
}
inline esp_err_t tusb_cdc_acm_deinit(int)
{
    return ESP_OK;
}
inline esp_err_t tinyusb_cdcacm_unregister_callback(int, int)
{
    return ESP_OK;
}
inline size_t tinyusb_cdcacm_write_queue(int, const void*, size_t n)
{
    return n;
}
inline esp_err_t tinyusb_cdcacm_write_flush(int, TickType_t)
{
    return m5hal_fake_cdc_drain_error;
}
inline esp_err_t tinyusb_cdcacm_read(int, uint8_t* p, size_t n, size_t* received)
{
    *received = n ? 1 : 0;
    if (n) p[0] = 0x42;
    return ESP_OK;
}
inline uint32_t tud_cdc_n_available(uint8_t)
{
    return 1;
}
