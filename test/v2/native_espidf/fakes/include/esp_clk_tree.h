// SPDX-License-Identifier: MIT
#pragma once
#include <i2c_master_trace.hpp>
enum soc_module_clk_t : int {};
enum esp_clk_tree_src_freq_precision_t { ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX };
inline esp_err_t esp_clk_tree_src_get_freq_hz(soc_module_clk_t, esp_clk_tree_src_freq_precision_t, uint32_t* hz)
{
    *hz = lhal_hostharness::i2cMaster.source_hz;
    return ESP_OK;
}
