// SPDX-License-Identifier: MIT
#pragma once
#include <hal/i2c_types.h>
#include <freertos/FreeRTOS.h>
#include <i2c_master_trace.hpp>
#include <cstddef>

enum i2c_mode_t { I2C_MODE_MASTER = 1 };
constexpr int I2C_MASTER_WRITE = 0;
struct i2c_config_t {
    i2c_mode_t mode;
    int sda_io_num;
    int scl_io_num;
    bool sda_pullup_en;
    bool scl_pullup_en;
    struct {
        uint32_t clk_speed;
    } master;
    uint32_t clk_flags;
};
using i2c_cmd_handle_t = void*;
inline esp_err_t i2c_param_config(i2c_port_t, const i2c_config_t*)
{
    return ESP_OK;
}
inline esp_err_t i2c_driver_install(i2c_port_t, i2c_mode_t, size_t, size_t, int)
{
    return ESP_OK;
}
inline esp_err_t i2c_driver_delete(i2c_port_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_set_timeout(i2c_port_t, int value)
{
    lhal_hostharness::i2cMaster.stall_register = static_cast<uint32_t>(value);
    lhal_hostharness::i2cMaster.stall_settings.push_back(lhal_hostharness::i2cMaster.stall_register);
    return ESP_OK;
}
inline i2c_cmd_handle_t i2c_cmd_link_create()
{
    static int command;
    return &command;
}
inline void i2c_cmd_link_delete(i2c_cmd_handle_t)
{
}
inline esp_err_t i2c_master_start(i2c_cmd_handle_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_master_stop(i2c_cmd_handle_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_master_write_byte(i2c_cmd_handle_t, uint8_t, bool)
{
    return ESP_OK;
}
inline esp_err_t i2c_master_cmd_begin(i2c_port_t, i2c_cmd_handle_t, TickType_t ticks)
{
    return lhal_hostharness::completeI2c("probe", ticks);
}
inline esp_err_t i2c_master_write_to_device(i2c_port_t, uint8_t, const uint8_t*, size_t, TickType_t ticks)
{
    return lhal_hostharness::completeI2c("write", ticks);
}
inline esp_err_t i2c_master_read_from_device(i2c_port_t, uint8_t, uint8_t*, size_t, TickType_t ticks)
{
    return lhal_hostharness::completeI2c("read", ticks);
}
inline esp_err_t i2c_master_write_read_device(i2c_port_t, uint8_t, const uint8_t*, size_t, uint8_t*, size_t,
                                              TickType_t ticks)
{
    return lhal_hostharness::completeI2c("restart", ticks);
}
inline esp_err_t i2c_reset_tx_fifo(i2c_port_t)
{
    return ESP_OK;
}
inline esp_err_t i2c_reset_rx_fifo(i2c_port_t)
{
    return ESP_OK;
}
