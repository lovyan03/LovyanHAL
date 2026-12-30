// SPDX-License-Identifier: MIT
#pragma once

#include <esp_err.h>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// Synchronous SDK edge only: captures timeout arguments and injects completion
// errors. It does not model the peripheral FSM or claim to measure silicon H.
namespace lhal_hostharness {
struct I2cMasterTrace {
    std::vector<std::string> calls;
    std::vector<int64_t> waits;
    std::vector<uint16_t> probe_addresses;
    std::vector<uint16_t> device_addresses;
    size_t removed_devices = 0;
    std::vector<size_t> write_sizes;
    std::vector<uint32_t> stall_settings;
    uint32_t stall_register       = 0;
    uint32_t source_hz            = 40000000;
    uint32_t apb_hz               = 80000000;
    esp_err_t wire_error          = ESP_OK;
    esp_err_t reset_error         = ESP_OK;
    esp_err_t new_bus_error       = ESP_OK;
    esp_err_t wait_all_done_error = ESP_OK;
    std::function<void()> wire_hook;
};
inline I2cMasterTrace i2cMaster;
inline esp_err_t completeI2c(const char* call, int64_t wait)
{
    i2cMaster.calls.emplace_back(call);
    i2cMaster.waits.push_back(wait);
    const auto result    = i2cMaster.wire_error;
    i2cMaster.wire_error = ESP_OK;
    if (i2cMaster.wire_hook) {
        i2cMaster.wire_hook();
    }
    return result;
}
}  // namespace lhal_hostharness
