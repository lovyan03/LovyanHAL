// SPDX-License-Identifier: MIT
#pragma once
#include <i2c_master_trace.hpp>
inline int esp_clk_apb_freq()
{
    return static_cast<int>(lhal_hostharness::i2cMaster.apb_hz);
}
inline int esp_clk_xtal_freq()
{
    return static_cast<int>(lhal_hostharness::i2cMaster.source_hz);
}
