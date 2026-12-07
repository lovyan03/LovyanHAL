// SPDX-License-Identifier: MIT
#pragma once
#include <esp_err.h>
#include <cstdint>
enum soc_module_clk_t : int {};
enum esp_clk_tree_src_freq_precision_t { ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX };
inline int esp_clk_tree_src_get_freq_hz(soc_module_clk_t, esp_clk_tree_src_freq_precision_t, uint32_t* hz)
{
    *hz = 40000000;
    return ESP_OK;
}
