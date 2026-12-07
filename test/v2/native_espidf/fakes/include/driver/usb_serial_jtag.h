// SPDX-License-Identifier: MIT
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
struct usb_serial_jtag_driver_config_t {
    size_t tx_buffer_size;
    size_t rx_buffer_size;
};
inline esp_err_t m5hal_fake_usb_drain_error  = ESP_OK;
inline TickType_t m5hal_fake_usb_drain_ticks = 0;
inline esp_err_t usb_serial_jtag_driver_install(const usb_serial_jtag_driver_config_t*)
{
    return ESP_OK;
}
inline esp_err_t usb_serial_jtag_driver_uninstall()
{
    return ESP_OK;
}
inline int usb_serial_jtag_write_bytes(const void*, size_t n, TickType_t)
{
    return static_cast<int>(n);
}
inline int usb_serial_jtag_read_bytes(void* p, size_t n, TickType_t)
{
    if (n) {
        static_cast<uint8_t*>(p)[0] = 0x42;
        return 1;
    }
    return 0;
}
inline esp_err_t usb_serial_jtag_wait_tx_done(TickType_t t)
{
    m5hal_fake_usb_drain_ticks = t;
    return m5hal_fake_usb_drain_error;
}
