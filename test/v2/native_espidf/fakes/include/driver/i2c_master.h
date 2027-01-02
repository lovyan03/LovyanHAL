// SPDX-License-Identifier: MIT
#pragma once
#include <hal/i2c_types.h>
#include <driver/gpio.h>
#include <i2c_master_trace.hpp>
#include <cstddef>

struct i2c_master_bus_t {};
struct i2c_master_dev_t {};
using i2c_master_bus_handle_t = i2c_master_bus_t*;
using i2c_master_dev_handle_t = i2c_master_dev_t*;
struct i2c_master_bus_config_t {
    int i2c_port;
    gpio_num_t sda_io_num;
    gpio_num_t scl_io_num;
    i2c_clock_source_t clk_source;
    uint8_t glitch_ignore_cnt;
    size_t trans_queue_depth;
    struct {
        unsigned enable_internal_pullup : 1;
    } flags;
};
struct i2c_device_config_t {
    i2c_addr_bit_len_t dev_addr_length;
    uint16_t device_address;
    uint32_t scl_speed_hz;
    uint32_t scl_wait_us;
};
struct i2c_master_transmit_multi_buffer_info_t {
    uint8_t* write_buffer;
    size_t buffer_size;
};
inline i2c_master_bus_handle_t fakeActiveI2cBus[2]{};
inline esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t* cfg, i2c_master_bus_handle_t* out)
{
    if (lhal_hostharness::i2cMaster.new_bus_error != ESP_OK) return lhal_hostharness::i2cMaster.new_bus_error;
    if (cfg->scl_io_num > 48 || cfg->sda_io_num > 48) return ESP_ERR_INVALID_ARG;
    if (cfg->i2c_port < 0 || cfg->i2c_port >= 2) return ESP_ERR_INVALID_ARG;
    if (fakeActiveI2cBus[cfg->i2c_port]) return ESP_ERR_INVALID_STATE;
    static i2c_master_bus_t buses[2];
    *out = fakeActiveI2cBus[cfg->i2c_port] = &buses[cfg->i2c_port];
    return ESP_OK;
}
inline esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t handle)
{
    for (auto& bus : fakeActiveI2cBus) {
        if (bus == handle) bus = nullptr;
    }
    return ESP_OK;
}
#if !defined(LHAL_TEST_ESPIDF_I2C_MASTER_NO_QUERY)
inline esp_err_t i2c_master_get_bus_handle(i2c_port_t port, i2c_master_bus_handle_t* out)
{
    if (static_cast<int>(port) < 0 || static_cast<int>(port) >= 2) return ESP_ERR_INVALID_ARG;
    *out = fakeActiveI2cBus[port];
    return *out ? ESP_OK : ESP_ERR_INVALID_STATE;
}
#endif
inline esp_err_t i2c_master_bus_wait_all_done(i2c_master_bus_handle_t, int)
{
    lhal_hostharness::i2cMaster.calls.emplace_back("wait_all_done");
    return lhal_hostharness::i2cMaster.wait_all_done_error;
}
inline esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t* cfg,
                                           i2c_master_dev_handle_t* out)
{
    lhal_hostharness::i2cMaster.stall_settings.push_back(cfg->scl_wait_us);
    lhal_hostharness::i2cMaster.device_addresses.push_back(cfg->device_address);
    static i2c_master_dev_t dev;
    *out = &dev;
    return ESP_OK;
}
inline esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t)
{
    ++lhal_hostharness::i2cMaster.removed_devices;
    return ESP_OK;
}
inline esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t)
{
    lhal_hostharness::i2cMaster.calls.emplace_back("reset");
    return lhal_hostharness::i2cMaster.reset_error;
}
inline esp_err_t i2c_master_probe(i2c_master_bus_handle_t, uint16_t address, int ms)
{
    lhal_hostharness::i2cMaster.probe_addresses.push_back(address);
    return lhal_hostharness::completeI2c("probe", ms);
}
inline esp_err_t i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t*, size_t size, int ms)
{
    lhal_hostharness::i2cMaster.write_sizes.push_back(size);
    return lhal_hostharness::completeI2c("write", ms);
}
inline esp_err_t i2c_master_receive(i2c_master_dev_handle_t, uint8_t*, size_t, int ms)
{
    return lhal_hostharness::completeI2c("read", ms);
}
inline esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t*, size_t, uint8_t*, size_t, int ms)
{
    return lhal_hostharness::completeI2c("restart", ms);
}
inline esp_err_t i2c_master_multi_buffer_transmit(i2c_master_dev_handle_t,
                                                  i2c_master_transmit_multi_buffer_info_t* info, size_t count, int ms)
{
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) total += info[i].buffer_size;
    lhal_hostharness::i2cMaster.write_sizes.push_back(total);
    return lhal_hostharness::completeI2c("write", ms);
}
