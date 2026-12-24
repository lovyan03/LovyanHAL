// SPDX-License-Identifier: MIT
#pragma once

// Fake esp_lcd SPI panel IO with the parts of the SDK contract that
// EspLcdSpiDisplay relies on:
// - tx_color() only starts a transfer. Its bytes are read when the transfer
//   completes, so a buffer touched too early corrupts the captured stream.
// - A transfer completes when the caller waits for it or issues the next IO.
//   Its result stays with the SDK until a command or tx_param() collects it,
//   and so does the copy made of a buffer that DMA cannot read in place.
// - Deleting the IO turns the D/C output off and resets the CS pin.

#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_memory_utils.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

struct esp_lcd_panel_io_t {};
using esp_lcd_panel_io_handle_t = esp_lcd_panel_io_t*;
struct esp_lcd_panel_t {};
using esp_lcd_panel_handle_t   = esp_lcd_panel_t*;
using esp_lcd_spi_bus_handle_t = int;
struct esp_lcd_panel_io_event_data_t {};

struct esp_lcd_panel_io_spi_config_t {
    int cs_gpio_num;
    int dc_gpio_num;
    int spi_mode;
    unsigned int pclk_hz;
    size_t trans_queue_depth;
    bool (*on_color_trans_done)(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void*);
    void* user_ctx;
    int lcd_cmd_bits;
    int lcd_param_bits;
};

enum lcd_rgb_element_order_t { LCD_RGB_ELEMENT_ORDER_RGB, LCD_RGB_ELEMENT_ORDER_BGR };
struct esp_lcd_panel_dev_config_t {
    int reset_gpio_num;
    lcd_rgb_element_order_t rgb_ele_order;
    unsigned int bits_per_pixel;
};

namespace lhal_hostharness {

struct FakeEspLcd {
    struct Command {
        int cmd;
        std::vector<uint8_t> bytes;
    };
    esp_lcd_panel_io_t io;
    esp_lcd_panel_t panel;
    esp_lcd_panel_io_spi_config_t config{};
    std::vector<Command> commands;  ///< In completion order; cmd -1 = data without a command.
    const uint8_t* sending = nullptr;
    size_t sending_bytes   = 0;
    int sending_cmd        = 0;
    size_t color_calls     = 0;
    size_t fail_color_call = 0;
    bool fail_next_io      = false;
    std::vector<bool> uncollected;  ///< Transfers whose result the SDK still holds; true = with a DMA copy.
    size_t max_copies    = 0;
    size_t collect_calls = 0;  ///< tx_param() calls that send nothing.

    size_t copies() const
    {
        return static_cast<size_t>(std::count(uncollected.begin(), uncollected.end(), true));
    }

    /// What both esp_lcd_panel_io_del() and a failed creation do to the pins.
    void dropPins() const
    {
        for (int pin : {config.cs_gpio_num, config.dc_gpio_num}) {
            if (pin < 0) continue;
            gpioConfiguredMask &= ~(1ULL << pin);
            gpioHighMask &= ~(1ULL << pin);
        }
    }

    void complete()
    {
        if (sending == nullptr) return;
        commands.push_back({sending_cmd, {sending, sending + sending_bytes}});
        sending = nullptr;
        config.on_color_trans_done(&io, nullptr, config.user_ctx);
    }
};

inline FakeEspLcd& fakeEspLcd()
{
    static FakeEspLcd state;
    return state;
}

}  // namespace lhal_hostharness

inline esp_err_t esp_lcd_new_panel_io_spi(esp_lcd_spi_bus_handle_t, const esp_lcd_panel_io_spi_config_t* cfg,
                                          esp_lcd_panel_io_handle_t* out)
{
    auto& lcd       = lhal_hostharness::fakeEspLcd();
    const bool fail = lcd.fail_next_io;
    lcd             = {};
    lcd.config      = *cfg;
    if (fail) {
        lcd.dropPins();
        return ESP_ERR_NO_MEM;
    }
    *out                                  = &lcd.io;
    lhal_hostharness::beforeSemaphoreTake = [] { lhal_hostharness::fakeEspLcd().complete(); };
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_io_del(esp_lcd_panel_io_handle_t)
{
    auto& lcd = lhal_hostharness::fakeEspLcd();
    lcd.complete();
    lcd.uncollected.clear();  // the SDK collects every result before it lets the device go
    lhal_hostharness::beforeSemaphoreTake = nullptr;
    lcd.dropPins();
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_io_tx_param(esp_lcd_panel_io_handle_t, int cmd, const void* param, size_t size)
{
    auto& lcd = lhal_hostharness::fakeEspLcd();
    lcd.complete();
    lcd.uncollected.clear();
    if (cmd < 0 && size == 0) {
        ++lcd.collect_calls;
        return ESP_OK;
    }
    const auto* bytes = static_cast<const uint8_t*>(param);
    lcd.commands.push_back({cmd, {bytes, bytes + size}});
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_io_tx_color(esp_lcd_panel_io_handle_t, int cmd, const void* color, size_t size)
{
    auto& lcd = lhal_hostharness::fakeEspLcd();
    lcd.complete();
    if (++lcd.color_calls == lcd.fail_color_call) return ESP_ERR_NO_MEM;
    if (cmd >= 0) lcd.uncollected.clear();
    if (lcd.uncollected.size() == lcd.config.trans_queue_depth) lcd.uncollected.erase(lcd.uncollected.begin());
    // The strictest chip: both the address and the length on a 64-byte cache line.
    lcd.uncollected.push_back(!esp_ptr_dma_capable(color) || ((reinterpret_cast<uintptr_t>(color) | size) & 63u) != 0u);
    lcd.max_copies    = std::max(lcd.max_copies, lcd.copies());
    lcd.sending       = static_cast<const uint8_t*>(color);
    lcd.sending_bytes = size;
    lcd.sending_cmd   = cmd;
    return ESP_OK;
}

inline esp_err_t esp_lcd_new_panel_st7789(esp_lcd_panel_io_handle_t, const esp_lcd_panel_dev_config_t* cfg,
                                          esp_lcd_panel_handle_t* out)
{
    // The SDK driver knows RGB565 and RGB666 only; the latter takes 3 bytes per pixel.
    if (cfg->bits_per_pixel != 16 && cfg->bits_per_pixel != 18) return ESP_ERR_NOT_SUPPORTED;
    *out = &lhal_hostharness::fakeEspLcd().panel;
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_del(esp_lcd_panel_handle_t)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_reset(esp_lcd_panel_handle_t)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_init(esp_lcd_panel_handle_t)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_set_gap(esp_lcd_panel_handle_t, int, int)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_invert_color(esp_lcd_panel_handle_t, bool)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_disp_on_off(esp_lcd_panel_handle_t, bool)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_disp_sleep(esp_lcd_panel_handle_t, bool)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_mirror(esp_lcd_panel_handle_t, bool, bool)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_swap_xy(esp_lcd_panel_handle_t, bool)
{
    return ESP_OK;
}
inline esp_err_t esp_lcd_panel_draw_bitmap(esp_lcd_panel_handle_t, int, int, int, int, const void* color)
{
    return esp_lcd_panel_io_tx_color(nullptr, 0x2C, color, 2);
}
