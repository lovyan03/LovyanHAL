// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_HARDWARE_CLOCKS_H_
#define LHAL_TEST_FAKE_HARDWARE_CLOCKS_H_

#include <cstdint>

enum clock_handle_t { clk_sys = 5, clk_peri = 6 };

namespace lhal_fake_pico {
inline uint32_t& clockHz()
{
    static uint32_t s_hz = 125000000u;
    return s_hz;
}
inline uint64_t& busyWaitCycles()
{
    static uint64_t s_cycles = 0;
    return s_cycles;
}
}  // namespace lhal_fake_pico

inline uint32_t clock_get_hz(clock_handle_t)
{
    return lhal_fake_pico::clockHz();
}

inline void busy_wait_at_least_cycles(uint32_t cycles)
{
    lhal_fake_pico::busyWaitCycles() += cycles;
}

#endif  // LHAL_TEST_FAKE_HARDWARE_CLOCKS_H_
