// SPDX-License-Identifier: MIT
#pragma once

#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include <cstddef>
#include <cstdint>

enum uart_port_t { UART_NUM_0, UART_NUM_1, UART_NUM_MAX };
enum uart_word_length_t { UART_DATA_5_BITS, UART_DATA_6_BITS, UART_DATA_7_BITS, UART_DATA_8_BITS };
enum uart_stop_bits_t { UART_STOP_BITS_1, UART_STOP_BITS_2 };
enum uart_parity_t { UART_PARITY_DISABLE, UART_PARITY_EVEN, UART_PARITY_ODD };
enum uart_hw_flowcontrol_t { UART_HW_FLOWCTRL_DISABLE };
enum { UART_SIGNAL_TXD_INV = 1, UART_SIGNAL_RXD_INV = 2 };

struct uart_config_t {
    int baud_rate;
    uart_word_length_t data_bits;
    uart_parity_t parity;
    uart_stop_bits_t stop_bits;
    uart_hw_flowcontrol_t flow_ctrl;
};

using QueueHandle_t = void*;
namespace lhal_hostharness {
inline esp_err_t uartInstallStatus = ESP_OK;
// One driver per controller, as in the SDK: a second install on a port fails.
inline bool uartInstalled[UART_NUM_MAX] = {};
inline unsigned uartInstallCalls        = 0;
}  // namespace lhal_hostharness

inline esp_err_t uart_driver_install(uart_port_t port, int, int, int, QueueHandle_t*, int)
{
    using namespace lhal_hostharness;
    ++uartInstallCalls;
    if (uartInstallStatus != ESP_OK) return uartInstallStatus;
    if (port < UART_NUM_0 || port >= UART_NUM_MAX || uartInstalled[port]) return ESP_FAIL;
    uartInstalled[port] = true;
    return ESP_OK;
}
inline esp_err_t uart_driver_delete(uart_port_t port)
{
    using namespace lhal_hostharness;
    if (port < UART_NUM_0 || port >= UART_NUM_MAX || !uartInstalled[port]) return ESP_FAIL;
    uartInstalled[port] = false;
    return ESP_OK;
}
inline esp_err_t uart_set_rx_full_threshold(uart_port_t, int)
{
    return ESP_OK;
}
inline esp_err_t uart_wait_tx_done(uart_port_t, TickType_t)
{
    return ESP_OK;
}
inline esp_err_t uart_param_config(uart_port_t, const uart_config_t*)
{
    return ESP_OK;
}
inline esp_err_t uart_set_pin(uart_port_t, int, int, int, int)
{
    return ESP_OK;
}
inline esp_err_t uart_set_line_inverse(uart_port_t, uint32_t)
{
    return ESP_OK;
}
inline int uart_write_bytes(uart_port_t, const void*, size_t len)
{
    return static_cast<int>(len);
}
inline int uart_tx_chars(uart_port_t, const char*, uint32_t len)
{
    return static_cast<int>(len);
}
inline int uart_read_bytes(uart_port_t, void*, uint32_t, TickType_t)
{
    return 0;
}
inline esp_err_t uart_get_buffered_data_len(uart_port_t, size_t* size)
{
    *size = 0;
    return ESP_OK;
}
