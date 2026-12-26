// SPDX-License-Identifier: MIT
// Minimal consumer verifying idf_component.yml path dependency resolution.
#include <LovyanHAL.hpp>

extern "C" void app_main(void)
{
    auto& hal = lhal::v2::getLovyan_Hal();
    (void)hal;
}
