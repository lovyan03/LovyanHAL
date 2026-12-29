// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_HARDWARE_GPIO_H_
#define LHAL_TEST_FAKE_HARDWARE_GPIO_H_

#include <cstdint>

#ifndef NUM_BANK0_GPIOS
#define NUM_BANK0_GPIOS 30
#endif

enum gpio_function_t {
    GPIO_FUNC_SPI  = 1,
    GPIO_FUNC_PWM  = 4,
    GPIO_FUNC_SIO  = 5,
    GPIO_FUNC_NULL = 0x1f,
};

namespace lhal_fake_pico {

struct FakeGpioPin {
    gpio_function_t func    = GPIO_FUNC_NULL;
    bool dir_out            = false;
    bool out_level          = false;
    bool in_level           = false;
    bool pull_up            = false;
    bool pull_down          = false;
    uint32_t set_func_calls = 0;
    uint32_t put_calls      = 0;
    uint32_t dir_calls      = 0;
    bool saw_high_glitch    = false;
    bool saw_low_while_out  = false;
    bool fast_slew          = false;
    bool input_enabled      = false;
    bool oe_forced          = false;  // GPIO_OVERRIDE_HIGH on the output enable
};

inline FakeGpioPin* fakeGpioPins()
{
    static FakeGpioPin s_pins[NUM_BANK0_GPIOS]{};
    return s_pins;
}

using PinEventHook = void (*)(unsigned int gpio, bool is_put, bool value, bool dir_out);
using PinFuncHook  = void (*)(unsigned int gpio, gpio_function_t fn);

inline PinEventHook& gpioEventHook()
{
    static PinEventHook s_hook = nullptr;
    return s_hook;
}

inline PinFuncHook& gpioFuncHook()
{
    static PinFuncHook s_hook = nullptr;
    return s_hook;
}

inline void resetGpio()
{
    gpioEventHook() = nullptr;
    gpioFuncHook()  = nullptr;
    auto* pins      = fakeGpioPins();
    for (unsigned int i = 0; i < NUM_BANK0_GPIOS; ++i) {
        pins[i] = FakeGpioPin{};
    }
}

}  // namespace lhal_fake_pico

inline gpio_function_t gpio_get_function(unsigned int gpio)
{
    if (gpio >= NUM_BANK0_GPIOS) return GPIO_FUNC_NULL;
    return lhal_fake_pico::fakeGpioPins()[gpio].func;
}

inline void gpio_set_function(unsigned int gpio, gpio_function_t fn)
{
    if (gpio >= NUM_BANK0_GPIOS) return;
    auto& p = lhal_fake_pico::fakeGpioPins()[gpio];
    p.func  = fn;
    // As the SDK: enables the pad input and clears the overrides.
    p.input_enabled = true;
    p.oe_forced     = false;
    ++p.set_func_calls;
    if (auto* hook = lhal_fake_pico::gpioFuncHook()) {
        hook(gpio, fn);
    }
}

inline bool gpio_get_out_level(unsigned int gpio)
{
    return gpio < NUM_BANK0_GPIOS && lhal_fake_pico::fakeGpioPins()[gpio].out_level;
}

enum gpio_slew_rate { GPIO_SLEW_RATE_SLOW = 0, GPIO_SLEW_RATE_FAST = 1 };
enum gpio_drive_strength { GPIO_DRIVE_STRENGTH_4MA = 1, GPIO_DRIVE_STRENGTH_8MA = 2 };

inline void gpio_set_slew_rate(unsigned int gpio, gpio_slew_rate slew)
{
    if (gpio < NUM_BANK0_GPIOS) lhal_fake_pico::fakeGpioPins()[gpio].fast_slew = slew == GPIO_SLEW_RATE_FAST;
}

inline void gpio_set_drive_strength(unsigned int, gpio_drive_strength)
{
}

inline void gpio_deinit(unsigned int gpio)
{
    gpio_set_function(gpio, GPIO_FUNC_NULL);
}

inline void gpio_set_dir(unsigned int gpio, bool out)
{
    if (gpio >= NUM_BANK0_GPIOS) return;
    auto& p = lhal_fake_pico::fakeGpioPins()[gpio];
    if (out && !p.dir_out && p.out_level) {
        p.saw_high_glitch = true;
    }
    p.dir_out = out;
    ++p.dir_calls;
    if (auto* hook = lhal_fake_pico::gpioEventHook()) {
        hook(gpio, false, p.out_level, p.dir_out);
    }
}

inline void gpio_put(unsigned int gpio, bool value)
{
    if (gpio >= NUM_BANK0_GPIOS) return;
    auto& p = lhal_fake_pico::fakeGpioPins()[gpio];
    if ((p.dir_out || p.oe_forced) && p.func == GPIO_FUNC_SIO && p.out_level && !value) {
        p.saw_low_while_out = true;
    }
    p.out_level = value;
    ++p.put_calls;
    if (auto* hook = lhal_fake_pico::gpioEventHook()) {
        hook(gpio, true, p.out_level, p.dir_out);
    }
}

// Mirrors real hardware/gpio.h: gpio_get reads the pad input state, not the
// output latch directly.
inline bool gpio_get(unsigned int gpio)
{
    if (gpio >= NUM_BANK0_GPIOS) return false;
    return lhal_fake_pico::fakeGpioPins()[gpio].in_level;
}

inline void gpio_set_pulls(unsigned int gpio, bool up, bool down)
{
    if (gpio >= NUM_BANK0_GPIOS) return;
    auto& p     = lhal_fake_pico::fakeGpioPins()[gpio];
    p.pull_up   = up;
    p.pull_down = down;
}

#endif  // LHAL_TEST_FAKE_HARDWARE_GPIO_H_
