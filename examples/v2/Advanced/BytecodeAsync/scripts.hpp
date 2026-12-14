// SPDX-License-Identifier: MIT
#ifndef LHAL_EXAMPLE_BYTECODE_SCRIPTS_HPP
#define LHAL_EXAMPLE_BYTECODE_SCRIPTS_HPP

#include <LovyanHAL.hpp>

namespace bytecode_example {

namespace hal = lhal::v2;
using hal::bytecode::BytecodeEncoder;

constexpr hal::types::gpio_number_t kBacklight = 32;
constexpr hal::types::gpio_number_t kLcdReset  = 33;
constexpr hal::types::gpio_number_t kLcdCs     = 14;
constexpr hal::types::gpio_number_t kLcdDc     = 27;

inline hal::result_t<void> encodeBlink(BytecodeEncoder& encoder)
{
    if (auto r = encoder.gpioSetMode(hal::types::gpio_mode_t::Output, &kBacklight, 1); !r.has_value()) return r;
    for (unsigned blink = 0; blink < 3; ++blink) {
        if (auto r = encoder.gpioWriteLow(&kBacklight, 1); !r.has_value()) return r;
        if (auto r = encoder.delayMs(150); !r.has_value()) return r;
        if (auto r = encoder.gpioWriteHigh(&kBacklight, 1); !r.has_value()) return r;
        if (blink != 2) {
            if (auto r = encoder.delayMs(350); !r.has_value()) return r;
        }
    }
    return encoder.end();
}

inline hal::result_t<void> encodeI2cRead(BytecodeEncoder& encoder)
{
    auto cfg = hal::i2c::MasterAccessConfig{}.setFreq(400000).setAddress(0x75).setRegisterAddressBytes(1);
    if (auto r = encoder.configure(0, cfg); !r.has_value()) return r;

    hal::i2c::TransferDesc transfer{};
    transfer.prefix[0]  = 0x70;
    transfer.prefix_len = 1;
    if (auto r = encoder.transfer(0, transfer, {}, 1, 1); !r.has_value()) return r;
    return encoder.end();
}

inline hal::result_t<void> lcdCommand(BytecodeEncoder& encoder, uint8_t command)
{
    hal::spi::TransferDesc transfer{};
    transfer.command       = command;
    transfer.command_bytes = 1;
    return encoder.transfer(0, transfer, {}, 0);
}

inline hal::result_t<void> encodeLcdInit(BytecodeEncoder& encoder)
{
    const hal::types::gpio_number_t pins[] = {kLcdReset, kBacklight};
    if (auto r = encoder.gpioSetMode(hal::types::gpio_mode_t::Output, pins, 2); !r.has_value()) return r;
    if (auto r = encoder.gpioWriteHigh(&kBacklight, 1); !r.has_value()) return r;
    if (auto r = encoder.gpioWriteLow(&kLcdReset, 1); !r.has_value()) return r;
    if (auto r = encoder.delayMs(20); !r.has_value()) return r;
    if (auto r = encoder.gpioWriteHigh(&kLcdReset, 1); !r.has_value()) return r;
    if (auto r = encoder.delayMs(120); !r.has_value()) return r;

    auto cfg = hal::spi::MasterAccessConfig{}.setupWithPinDc(kLcdDc).setPinCs(kLcdCs).setFreq(10000000);
    if (auto r = encoder.configure(0, cfg); !r.has_value()) return r;

    if (auto r = lcdCommand(encoder, 0x01); !r.has_value()) return r;  // SWRESET
    if (auto r = encoder.delayMs(150); !r.has_value()) return r;
    if (auto r = lcdCommand(encoder, 0x11); !r.has_value()) return r;  // SLPOUT
    if (auto r = encoder.delayMs(120); !r.has_value()) return r;
    if (auto r = lcdCommand(encoder, 0x29); !r.has_value()) return r;  // DISPON
    if (auto r = lcdCommand(encoder, 0x21); !r.has_value()) return r;  // INVON
    return encoder.end();
}

inline hal::result_t<void> encodeLcdInversion(BytecodeEncoder& encoder, bool inverted)
{
    if (auto r = lcdCommand(encoder, inverted ? 0x21 : 0x20); !r.has_value()) return r;
    return encoder.end();
}

}  // namespace bytecode_example

#endif
