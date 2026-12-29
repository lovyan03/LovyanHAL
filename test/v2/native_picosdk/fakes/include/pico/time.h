// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_PICO_TIME_H_
#define LHAL_TEST_FAKE_PICO_TIME_H_

#include <cstdint>

using absolute_time_t = uint64_t;

namespace lhal_fake_pico {

inline uint64_t& fakeTimeUs()
{
    static uint64_t s_time_us = 0;
    return s_time_us;
}

inline uint32_t& fakeSleepMsCount()
{
    static uint32_t s_count = 0;
    return s_count;
}

inline uint32_t& fakeBusyWaitUsCount()
{
    static uint32_t s_count = 0;
    return s_count;
}

inline unsigned int& threadCoreNum()
{
    thread_local unsigned int s_core = 0;
    return s_core;
}

inline void resetTime()
{
    fakeTimeUs()          = 0;
    fakeSleepMsCount()    = 0;
    fakeBusyWaitUsCount() = 0;
}

inline void setCoreNum(unsigned int core)
{
    threadCoreNum() = core;
}

}  // namespace lhal_fake_pico

inline unsigned int get_core_num(void)
{
    return lhal_fake_pico::threadCoreNum();
}

inline absolute_time_t get_absolute_time(void)
{
    return lhal_fake_pico::fakeTimeUs();
}

inline uint32_t to_ms_since_boot(absolute_time_t t)
{
    return static_cast<uint32_t>(t / 1000ull);
}

inline uint32_t time_us_32(void)
{
    return static_cast<uint32_t>(lhal_fake_pico::fakeTimeUs());
}

inline void sleep_ms(uint32_t ms)
{
    ++lhal_fake_pico::fakeSleepMsCount();
    lhal_fake_pico::fakeTimeUs() += static_cast<uint64_t>(ms) * 1000ull;
}

inline void busy_wait_us_32(uint32_t us)
{
    ++lhal_fake_pico::fakeBusyWaitUsCount();
    lhal_fake_pico::fakeTimeUs() += static_cast<uint64_t>(us);
}

inline void tight_loop_contents(void)
{
}

#endif  // LHAL_TEST_FAKE_PICO_TIME_H_
