// SPDX-License-Identifier: MIT
//
// Board-internal power amplifier (PA) switch handle for audio providers.
// Mirrors `lhal::v2::display::BrightnessHandle`: boards wire GPIO, PMIC, or
// IO-expander enable lines into an audio provider so start()/stop() sequences
// clock stabilization and pop-free PA switching without exposing raw pins to
// callers.
#ifndef LHAL_V2_HAL_AUDIO_PA_SWITCH_HPP_
#define LHAL_V2_HAL_AUDIO_PA_SWITCH_HPP_

#include "../../../../lhal_if/v2/common.h"
#include "../gpio/gpio.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::audio {

/// Allocates a process-wide non-zero generation token for audio providers and
/// PA switches. Uses a 32-bit atomic counter to avoid 64-bit libatomic
/// dependencies on 32-bit MCUs, skipping zero on wraparound.
inline uint64_t nextToken() noexcept
{
    static std::atomic<uint32_t> counter{1u};
    uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
    if (v == 0u) {
        v = counter.fetch_add(1u, std::memory_order_relaxed);
    }
    return static_cast<uint64_t>(v);
}

/// Function table for an external amplifier enable switch bound to `PaSwitchHandle`.
struct PaSwitchOps {
    lhal_if_v2_status_t (*set_enabled)(void* ctx, uint64_t token, bool on) noexcept = nullptr;
};

/// Non-owning value handle for wiring an external PA enable line (GPIO, PMIC,
/// or IO expander) into an audio output provider. Not synchronized; invoked by
/// the audio provider on its owning task inside start()/stop()/end().
class PaSwitchHandle {
public:
    constexpr PaSwitchHandle() noexcept = default;
    constexpr PaSwitchHandle(void* ctx_, const PaSwitchOps* ops_, uint64_t token_) noexcept
        : ctx(ctx_), ops(ops_), token(token_)
    {
    }

    constexpr bool valid() const noexcept
    {
        return ops != nullptr && ops->set_enabled != nullptr && token != 0u;
    }

    constexpr explicit operator bool() const noexcept
    {
        return valid();
    }

    lhal_if_v2_status_t setEnabled(bool on) const noexcept
    {
        if (!valid()) {
            return LHAL_IF_V2_CLOSED;
        }
        return ops->set_enabled(ctx, token, on);
    }

    void* ctx              = nullptr;
    const PaSwitchOps* ops = nullptr;
    uint64_t token         = 0u;
};

/// GPIO-backed PA enable switch helper. Holds a borrowed `gpio::Pin` and
/// configures it as output with the off level on `begin()`.
class GpioPaSwitch {
public:
    GpioPaSwitch()                               = default;
    GpioPaSwitch(const GpioPaSwitch&)            = delete;
    GpioPaSwitch& operator=(const GpioPaSwitch&) = delete;
    ~GpioPaSwitch()
    {
        end();
    }

    lhal_if_v2_status_t begin(gpio::Pin pin, bool active_high = true) noexcept
    {
        if (!pin.isValid()) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const auto mode_rc = pin.setMode(types::gpio_mode_t::Output);
        if (!mode_rc.has_value()) {
            return static_cast<lhal_if_v2_status_t>(mode_rc.error());
        }
        end();
        pin.write(!active_high);
        _pin         = pin;
        _active_high = active_high;
        _token       = nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_token != 0u && _pin.isValid()) {
            _pin.write(!_active_high);
        }
        _token = 0u;
        _pin   = {};
    }

    PaSwitchHandle handle() noexcept
    {
        static constexpr PaSwitchOps kOps{&GpioPaSwitch::opSetEnabled};
        return PaSwitchHandle{this, &kOps, _token};
    }

private:
    static lhal_if_v2_status_t opSetEnabled(void* ctx, uint64_t token, bool on) noexcept
    {
        auto* self = static_cast<GpioPaSwitch*>(ctx);
        if (self == nullptr || token == 0u || self->_token != token || !self->_pin.isValid()) {
            return LHAL_IF_V2_CLOSED;
        }
        const bool level = on ? self->_active_high : !self->_active_high;
        self->_pin.write(level);
        return LHAL_IF_V2_OK;
    }

    gpio::Pin _pin{};
    bool _active_high = true;
    uint64_t _token   = 0u;
};

}  // namespace lhal::v2::audio

#endif  // LHAL_V2_HAL_AUDIO_PA_SWITCH_HPP_
