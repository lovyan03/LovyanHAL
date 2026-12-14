// SPDX-License-Identifier: MIT
#pragma once
#include <esp_err.h>
struct tinyusb_config_t {};
inline esp_err_t tinyusb_driver_install(const tinyusb_config_t*)
{
    return ESP_OK;
}
inline esp_err_t tinyusb_driver_uninstall()
{
    return ESP_OK;
}
