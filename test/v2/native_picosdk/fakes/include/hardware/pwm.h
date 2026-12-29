// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_HARDWARE_PWM_H_
#define LHAL_TEST_FAKE_HARDWARE_PWM_H_

#include <hardware/dma.h>  // hw_clear_bits()

#include <cstdint>

#define PWM_CH0_CSR_A_INV_BITS 0x00000004u
#define PWM_CH0_CSR_B_INV_BITS 0x00000008u

enum pwm_clkdiv_mode {
    PWM_DIV_FREE_RUNNING = 0,
    PWM_DIV_B_HIGH       = 1,
    PWM_DIV_B_RISING     = 2,
    PWM_DIV_B_FALLING    = 3,
};

enum pwm_chan {
    PWM_CHAN_A = 0,
    PWM_CHAN_B = 1,
};

namespace lhal_fake_pico {

static constexpr unsigned int kFakePwmSliceCount = 12u;

struct FakePwmSlice {
    bool enabled             = false;
    bool phase_correct       = false;
    pwm_clkdiv_mode div_mode = PWM_DIV_FREE_RUNNING;
    uint8_t div_int          = 1u;
    uint8_t div_frac4        = 0u;
    uint16_t top             = 0xFFFFu;
    uint16_t cc[2]           = {0u, 0u};
    uint32_t enable_calls    = 0u;
    uint32_t disable_calls   = 0u;
    uint32_t level_calls[2]  = {0u, 0u};
};

inline FakePwmSlice* fakePwmSlices()
{
    static FakePwmSlice s_slices[kFakePwmSliceCount]{};
    return s_slices;
}

// Only the inversion bits of csr are modeled.
struct FakePwmHw {
    struct {
        uint32_t csr = 0u;
    } slice[kFakePwmSliceCount];
};
inline FakePwmHw* fakePwmHw()
{
    static FakePwmHw s_hw{};
    return &s_hw;
}

using PwmLevelHook = void (*)(unsigned int slice, unsigned int chan, uint16_t level);

inline PwmLevelHook& pwmLevelHook()
{
    static PwmLevelHook s_hook = nullptr;
    return s_hook;
}

inline void resetPwm()
{
    pwmLevelHook() = nullptr;
    auto* slices   = fakePwmSlices();
    for (unsigned int i = 0u; i < kFakePwmSliceCount; ++i) {
        slices[i]                 = FakePwmSlice{};
        fakePwmHw()->slice[i].csr = 0u;
    }
}

}  // namespace lhal_fake_pico

#define pwm_hw (lhal_fake_pico::fakePwmHw())

inline unsigned int pwm_gpio_to_slice_num(unsigned int gpio)
{
    return (gpio < 32u) ? ((gpio >> 1u) & 7u) : (8u + ((gpio >> 1u) & 3u));
}

inline unsigned int pwm_gpio_to_channel(unsigned int gpio)
{
    return gpio & 1u;
}

inline void pwm_set_phase_correct(unsigned int slice_num, bool phase_correct)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount) {
        lhal_fake_pico::fakePwmSlices()[slice_num].phase_correct = phase_correct;
    }
}

inline void pwm_set_clkdiv_mode(unsigned int slice_num, pwm_clkdiv_mode mode)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount) {
        lhal_fake_pico::fakePwmSlices()[slice_num].div_mode = mode;
    }
}

inline void pwm_set_clkdiv_int_frac4(unsigned int slice_num, uint8_t div_int, uint8_t div_frac4)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount) {
        auto& s     = lhal_fake_pico::fakePwmSlices()[slice_num];
        s.div_int   = div_int;
        s.div_frac4 = div_frac4;
    }
}

inline void pwm_set_wrap(unsigned int slice_num, uint16_t wrap)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount) {
        lhal_fake_pico::fakePwmSlices()[slice_num].top = wrap;
    }
}

inline void pwm_set_chan_level(unsigned int slice_num, unsigned int chan, uint16_t level)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount && chan < 2u) {
        auto& s    = lhal_fake_pico::fakePwmSlices()[slice_num];
        s.cc[chan] = level;
        s.level_calls[chan]++;
        if (auto* hook = lhal_fake_pico::pwmLevelHook()) {
            hook(slice_num, chan, level);
        }
    }
}

inline void pwm_set_enabled(unsigned int slice_num, bool enabled)
{
    if (slice_num < lhal_fake_pico::kFakePwmSliceCount) {
        auto& s   = lhal_fake_pico::fakePwmSlices()[slice_num];
        s.enabled = enabled;
        if (enabled) {
            ++s.enable_calls;
        } else {
            ++s.disable_calls;
        }
    }
}

#endif  // LHAL_TEST_FAKE_HARDWARE_PWM_H_
