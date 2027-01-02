// SPDX-License-Identifier: MIT
#pragma once

#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

enum uart_port_t : int { UART_NUM_0, UART_NUM_1, UART_NUM_LP, UART_NUM_MAX };
enum uart_word_length_t { UART_DATA_5_BITS, UART_DATA_6_BITS, UART_DATA_7_BITS, UART_DATA_8_BITS };
enum uart_stop_bits_t { UART_STOP_BITS_1, UART_STOP_BITS_2 };
enum uart_parity_t { UART_PARITY_DISABLE, UART_PARITY_EVEN, UART_PARITY_ODD };
enum uart_hw_flowcontrol_t {
    UART_HW_FLOWCTRL_DISABLE = 0x0,
    UART_HW_FLOWCTRL_RTS     = 0x1,
    UART_HW_FLOWCTRL_CTS     = 0x2,
    UART_HW_FLOWCTRL_CTS_RTS = 0x3,
    UART_HW_FLOWCTRL_MAX     = 0x4,
};
enum { UART_SIGNAL_TXD_INV = 1, UART_SIGNAL_RXD_INV = 2 };

#ifndef SOC_UART_HP_NUM
#define SOC_UART_HP_NUM 2
#endif
#ifndef SOC_UART_FIFO_LEN
#define SOC_UART_FIFO_LEN 128
#endif
#ifndef SOC_LP_UART_FIFO_LEN
#define SOC_LP_UART_FIFO_LEN 16
#endif
#ifndef UART_HW_FIFO_LEN
#define UART_HW_FIFO_LEN(uart_num) ((uart_num < SOC_UART_HP_NUM) ? SOC_UART_FIFO_LEN : SOC_LP_UART_FIFO_LEN)
#endif

struct uart_config_t {
    int baud_rate;
    uart_word_length_t data_bits;
    uart_parity_t parity;
    uart_stop_bits_t stop_bits;
    uart_hw_flowcontrol_t flow_ctrl;
    uint8_t rx_flow_ctrl_thresh;
};

using QueueHandle_t = void*;
namespace lhal_hostharness {
inline esp_err_t uartInstallStatus = ESP_OK;
// One driver per controller, as in the SDK: a second install on a port fails.
inline bool uartInstalled[UART_NUM_MAX] = {};
inline unsigned uartInstallCalls        = 0;

// One chunk the line delivers `delay` ticks after the previous one.
struct UartArrival {
    TickType_t delay;
    std::vector<uint8_t> bytes;
};

// Data path and line settings of the driver under test. Time is virtual: a
// wait advances `elapsed` and never sleeps. A default-constructed state
// accepts every write, has nothing to read, and completes every drain.
struct UartIo {
    std::deque<UartArrival> arrivals;
    std::deque<uint8_t> rx;
    TickType_t elapsed     = 0;
    bool blocked_forever   = false;  // an infinite wait had nothing left to wake it
    bool read_fails        = false;
    TickType_t rx_mux_held = 0;  // another reader holds the port for this long
    esp_err_t len_status   = ESP_OK;

    std::vector<uint8_t> tx;
    std::deque<int> tx_accept;        // scripted uart_tx_chars results; unlimited once empty
    int tx_accept_default = -2;       // result once the script is used up (-2: all)
    std::vector<size_t> write_sizes;  // lengths given to uart_write_bytes
    bool write_fails = false;
    std::deque<size_t> tx_free;   // scripted free sizes; unlimited once empty
    std::deque<esp_err_t> drain;  // scripted uart_wait_tx_done results; ESP_OK once empty
    std::vector<TickType_t> drain_waits;

    uart_config_t line{};
    unsigned line_calls      = 0;
    int pins[4]              = {};
    uint32_t inverse         = 0;
    esp_err_t line_status    = ESP_OK;
    esp_err_t pin_status     = ESP_OK;
    esp_err_t inverse_status = ESP_OK;

    // Hardware flow-control state and CTS-stalled TX simulation.
    uart_hw_flowcontrol_t active_flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uint8_t active_rx_thresh               = 0;
    unsigned flow_ctrl_calls               = 0;
    std::vector<uart_hw_flowcontrol_t> flow_ctrl_history;
    std::deque<esp_err_t> flow_ctrl_status;
    // When true and CTS is enabled in active_flow_ctrl, uart_wait_tx_done never
    // finishes until CTS is suspended (or cts_stalled is cleared). While CTS is
    // suspended, cts_drain_polls_remaining models wire drain time: a finite/zero
    // wait decrements it and returns ESP_ERR_TIMEOUT until it reaches 0;
    // portMAX_DELAY drains immediately because the wire runs at baud rate.
    bool cts_stalled                   = false;
    unsigned cts_drain_polls_remaining = 0;

    template <class T>
    static T next(std::deque<T>& script, T otherwise)
    {
        if (script.empty()) return otherwise;
        const T value = script.front();
        script.pop_front();
        return value;
    }
    // Wait for the next chunk for at most `ticks`.
    bool receive(TickType_t ticks)
    {
        if (!rx.empty()) return true;
        if (arrivals.empty()) {
            if (ticks == portMAX_DELAY) {
                blocked_forever = true;
            } else {
                elapsed += ticks;
            }
            return false;
        }
        auto& head = arrivals.front();
        if (head.delay > ticks) {
            elapsed += ticks;
            head.delay -= ticks;
            return false;
        }
        elapsed += head.delay;
        rx.insert(rx.end(), head.bytes.begin(), head.bytes.end());
        arrivals.pop_front();
        // Chunks without a gap are already in the ring buffer.
        while (!arrivals.empty() && arrivals.front().delay == 0) {
            rx.insert(rx.end(), arrivals.front().bytes.begin(), arrivals.front().bytes.end());
            arrivals.pop_front();
        }
        return true;
    }
};
inline UartIo uartIo;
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
inline esp_err_t uart_wait_tx_done(uart_port_t, TickType_t ticks)
{
    auto& io = lhal_hostharness::uartIo;
    io.drain_waits.push_back(ticks);
    if (io.cts_stalled) {
        const bool cts_enabled =
            io.active_flow_ctrl == UART_HW_FLOWCTRL_CTS || io.active_flow_ctrl == UART_HW_FLOWCTRL_CTS_RTS;
        if (cts_enabled) {
            if (ticks == portMAX_DELAY) {
                io.blocked_forever = true;
            }
            return ESP_ERR_TIMEOUT;
        }
        if (ticks == portMAX_DELAY || io.cts_drain_polls_remaining == 0) {
            io.cts_drain_polls_remaining = 0;
            io.cts_stalled               = false;
            return ESP_OK;
        }
        --io.cts_drain_polls_remaining;
        return ESP_ERR_TIMEOUT;
    }
    return io.next(io.drain, static_cast<esp_err_t>(ESP_OK));
}
inline esp_err_t uart_set_hw_flow_ctrl(uart_port_t port, uart_hw_flowcontrol_t flow_ctrl, uint8_t rx_thresh)
{
    auto& io = lhal_hostharness::uartIo;
    ++io.flow_ctrl_calls;
    io.flow_ctrl_history.push_back(flow_ctrl);
    if (rx_thresh >= UART_HW_FIFO_LEN(port) || flow_ctrl >= UART_HW_FLOWCTRL_MAX) {
        return ESP_FAIL;
    }
    const esp_err_t st = io.next(io.flow_ctrl_status, static_cast<esp_err_t>(ESP_OK));
    if (st == ESP_OK) {
        io.active_flow_ctrl = flow_ctrl;
        io.active_rx_thresh = rx_thresh;
    }
    return st;
}
inline esp_err_t uart_param_config(uart_port_t port, const uart_config_t* config)
{
    auto& io = lhal_hostharness::uartIo;
    ++io.line_calls;
    if (config->rx_flow_ctrl_thresh >= UART_HW_FIFO_LEN(port) || config->flow_ctrl >= UART_HW_FLOWCTRL_MAX) {
        return ESP_FAIL;
    }
    if (io.line_status == ESP_OK) {
        io.line             = *config;
        io.active_flow_ctrl = config->flow_ctrl;
        io.active_rx_thresh = config->rx_flow_ctrl_thresh;
    }
    return io.line_status;
}
inline esp_err_t uart_set_pin(uart_port_t, int tx, int rx, int rts, int cts)
{
    auto& io = lhal_hostharness::uartIo;
    if (io.pin_status != ESP_OK) return io.pin_status;
    io.pins[0] = tx;
    io.pins[1] = rx;
    io.pins[2] = rts;
    io.pins[3] = cts;
    return ESP_OK;
}
inline esp_err_t uart_set_line_inverse(uart_port_t, uint32_t mask)
{
    auto& io = lhal_hostharness::uartIo;
    if (io.inverse_status == ESP_OK) io.inverse = mask;
    return io.inverse_status;
}
// Blocks in the SDK until the whole length is queued, so the result is all or error.
inline int uart_write_bytes(uart_port_t, const void* src, size_t len)
{
    auto& io = lhal_hostharness::uartIo;
    io.write_sizes.push_back(len);
    if (io.write_fails) return -1;
    const auto* bytes = static_cast<const uint8_t*>(src);
    io.tx.insert(io.tx.end(), bytes, bytes + len);
    return static_cast<int>(len);
}
// Takes what fits in the hardware FIFO and never waits for room.
inline int uart_tx_chars(uart_port_t, const char* src, uint32_t len)
{
    auto& io       = lhal_hostharness::uartIo;
    const int room = io.next(io.tx_accept, io.tx_accept_default);
    if (room == -1) return -1;
    const uint32_t accepted = room < 0 ? len : std::min(len, static_cast<uint32_t>(room));
    const auto* bytes       = reinterpret_cast<const uint8_t*>(src);
    io.tx.insert(io.tx.end(), bytes, bytes + accepted);
    return static_cast<int>(accepted);
}
inline esp_err_t uart_get_tx_buffer_free_size(uart_port_t, size_t* size)
{
    auto& io = lhal_hostharness::uartIo;
    *size    = io.next(io.tx_free, static_cast<size_t>(-1));
    return ESP_OK;
}
// As in the SDK: collects until the whole length is there, and every further
// chunk gets the full `ticks` again.
inline int uart_read_bytes(uart_port_t, void* dst, uint32_t len, TickType_t ticks)
{
    auto& io = lhal_hostharness::uartIo;
    if (io.read_fails) return -1;
    // The wait also covers the reader lock; running out of it is -1, not 0.
    const TickType_t lock_wait = std::min(io.rx_mux_held, ticks);
    io.elapsed += lock_wait;
    io.rx_mux_held -= lock_wait;
    if (io.rx_mux_held != 0) return -1;
    auto* out       = static_cast<uint8_t*>(dst);
    uint32_t copied = 0;
    while (copied < len && io.receive(ticks)) {
        while (copied < len && !io.rx.empty()) {
            out[copied++] = io.rx.front();
            io.rx.pop_front();
        }
    }
    return static_cast<int>(copied);
}
inline esp_err_t uart_get_buffered_data_len(uart_port_t, size_t* size)
{
    auto& io = lhal_hostharness::uartIo;
    *size    = io.rx.size();
    return io.len_status;
}
