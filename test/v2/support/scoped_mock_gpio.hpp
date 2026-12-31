// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_V2_SUPPORT_SCOPED_MOCK_GPIO_HPP
#define LHAL_TEST_V2_SUPPORT_SCOPED_MOCK_GPIO_HPP

// 64-pin mock IGPIO and RAII device-slot guard for native board/driver tests.
//
// Host `GPIO_stub` provides 32 pins (0..31), which cannot cover boards using
// GPIO >= 32 (e.g. ESP32 GPIO 33, ESP32-S3 GPIO 47/48, ESP32-P4 GPIO 53/54,
// RP2350 48-pin). This header provides a 2-bank (up to 64-pin) mock IGPIO with
// mode/write-edge recording and external pull resistor simulation, paired with
// an RAII guard over `gpio::detail::DeviceSlotAccess`.

#include <lhal/v2/hal/gpio/group.hpp>
#include <lhal/v2/hal/gpio/port.hpp>

#include <cstdint>

namespace lhal_test_support {

enum class ExternalPull : uint8_t {
    None = 0,
    Up   = 1,
    Down = 2,
};

class MockGpioPort final : public lhal::v2::gpio::IPort {
public:
    MockGpioPort(uint8_t width, lhal::v2::types::gpio_local_pin_t base) : _width{width}, _base{base}
    {
    }

    lhal::v2::types::gpio_mode_t mode(uint8_t idx) const noexcept
    {
        return (idx < 32u) ? _modes[idx] : lhal::v2::types::gpio_mode_t::Input;
    }

    bool level(uint8_t idx) const noexcept
    {
        return (idx < 32u) && ((_state & (1u << idx)) != 0u);
    }

    bool wroteLow(uint8_t idx) const noexcept
    {
        return (idx < 32u) && ((_wrote_low_mask & (1u << idx)) != 0u);
    }

    bool wroteHigh(uint8_t idx) const noexcept
    {
        return (idx < 32u) && ((_wrote_high_mask & (1u << idx)) != 0u);
    }

    void clearWriteFlags() noexcept
    {
        _wrote_low_mask  = 0u;
        _wrote_high_mask = 0u;
    }

    void setMode(uint8_t idx, lhal::v2::types::gpio_mode_t m) noexcept
    {
        if (idx < 32u) {
            _modes[idx] = m;
        }
    }

    void setLevel(uint8_t idx, bool v) noexcept
    {
        if (idx < 32u) {
            const uint32_t bit = 1u << idx;
            _state             = v ? (_state | bit) : (_state & ~bit);
        }
    }

    void setExternalPull(uint8_t idx, ExternalPull pull) noexcept
    {
        if (idx < 32u) {
            _ext_pull[idx] = pull;
        }
    }

protected:
    void _writePinEncoded(uint32_t idx, bool v) override
    {
        if (idx >= _width) {
            return;
        }
        const uint32_t bit = 1u << idx;
        if (v) {
            _state |= bit;
            _wrote_high_mask |= bit;
        } else {
            _state &= ~bit;
            _wrote_low_mask |= bit;
        }
    }

    bool _readPinEncoded(uint32_t idx) override
    {
        if (idx >= _width) {
            return false;
        }
        const auto m     = _modes[idx];
        const bool latch = (_state & (1u << idx)) != 0u;
        if (m == lhal::v2::types::gpio_mode_t::Output) {
            return latch;
        }
        if (m == lhal::v2::types::gpio_mode_t::OutputOpenDrain) {
            if (!latch) {
                return false;
            }
            return _ext_pull[idx] != ExternalPull::Down;
        }
        if (_ext_pull[idx] == ExternalPull::Up) {
            return true;
        }
        if (_ext_pull[idx] == ExternalPull::Down) {
            return false;
        }
        if (m == lhal::v2::types::gpio_mode_t::InputPullup) {
            return true;
        }
        if (m == lhal::v2::types::gpio_mode_t::InputPulldown) {
            return false;
        }
        return latch;
    }

    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t idx, lhal::v2::types::gpio_mode_t m) override
    {
        if (idx >= _width) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
        }
        _modes[idx] = m;
        return {};
    }

    lhal::v2::types::gpio_local_pin_t _toLocalPin(uint32_t idx) const override
    {
        return static_cast<lhal::v2::types::gpio_local_pin_t>(_base + idx);
    }

    uint32_t _fromLocalPin(lhal::v2::types::gpio_local_pin_t pin) const override
    {
        return static_cast<uint32_t>(pin - _base);
    }

    uint32_t _readPortAll() override
    {
        return _state;
    }

    void _writePortMasked(uint32_t set_mask, uint32_t clear_mask) override
    {
        _state = (_state & ~clear_mask) | set_mask;
        _wrote_high_mask |= set_mask;
        _wrote_low_mask |= clear_mask;
    }

private:
    uint8_t _width                                = 32u;
    lhal::v2::types::gpio_local_pin_t _base       = 0u;
    uint32_t _state                               = 0u;
    uint32_t _wrote_low_mask                      = 0u;
    uint32_t _wrote_high_mask                     = 0u;
    lhal::v2::types::gpio_mode_t _modes[32]{};
    ExternalPull _ext_pull[32]{};
};

class MockGpio final : public lhal::v2::gpio::IGPIO {
public:
    explicit MockGpio(uint16_t pin_count = 64u)
        : _pin_count{(pin_count > 64u) ? uint16_t{64u} : pin_count}
        , _low{static_cast<uint8_t>(_pin_count < 32u ? _pin_count : 32u), 0u}
        , _high{static_cast<uint8_t>(_pin_count > 32u ? (_pin_count - 32u) : 0u), 32u}
    {
    }

    lhal::v2::gpio::IPort* portForPin(lhal::v2::types::gpio_local_pin_t local_pin) const override
    {
        if (local_pin >= _pin_count) {
            return nullptr;
        }
        return (local_pin < 32u) ? static_cast<lhal::v2::gpio::IPort*>(&_low)
                                 : static_cast<lhal::v2::gpio::IPort*>(&_high);
    }

    lhal::v2::gpio::IPort* getPort(uint8_t port_index) const override
    {
        if (port_index == 0u) {
            return &_low;
        }
        if (port_index == 1u && _pin_count > 32u) {
            return &_high;
        }
        return nullptr;
    }

    uint16_t getPinCount() const override
    {
        return _pin_count;
    }

    uint8_t getPortCount() const override
    {
        return (_pin_count > 32u) ? 2u : 1u;
    }

    lhal::v2::types::gpio_mode_t mode(uint8_t pin) const noexcept
    {
        return (pin < 32u) ? _low.mode(pin) : _high.mode(static_cast<uint8_t>(pin - 32u));
    }

    bool level(uint8_t pin) const noexcept
    {
        return (pin < 32u) ? _low.level(pin) : _high.level(static_cast<uint8_t>(pin - 32u));
    }

    bool wroteLow(uint8_t pin) const noexcept
    {
        return (pin < 32u) ? _low.wroteLow(pin) : _high.wroteLow(static_cast<uint8_t>(pin - 32u));
    }

    bool wroteHigh(uint8_t pin) const noexcept
    {
        return (pin < 32u) ? _low.wroteHigh(pin) : _high.wroteHigh(static_cast<uint8_t>(pin - 32u));
    }

    void clearWriteFlags() noexcept
    {
        _low.clearWriteFlags();
        _high.clearWriteFlags();
    }

    void setMode(uint8_t pin, lhal::v2::types::gpio_mode_t m) noexcept
    {
        if (pin < 32u) {
            _low.setMode(pin, m);
        } else if (pin < _pin_count) {
            _high.setMode(static_cast<uint8_t>(pin - 32u), m);
        }
    }

    void setLevel(uint8_t pin, bool v) noexcept
    {
        if (pin < 32u) {
            _low.setLevel(pin, v);
        } else if (pin < _pin_count) {
            _high.setLevel(static_cast<uint8_t>(pin - 32u), v);
        }
    }

    void setExternalPull(uint8_t pin, ExternalPull pull) noexcept
    {
        if (pin < 32u) {
            _low.setExternalPull(pin, pull);
        } else if (pin < _pin_count) {
            _high.setExternalPull(static_cast<uint8_t>(pin - 32u), pull);
        }
    }

private:
    uint16_t _pin_count;
    mutable MockGpioPort _low;
    mutable MockGpioPort _high;
};

class ScopedDeviceGpio final {
public:
    ScopedDeviceGpio(lhal::v2::gpio::GPIOGroup& group, const lhal::v2::gpio::IGPIO& gpio) : _group{group}
    {
        (void)lhal::v2::gpio::detail::DeviceSlotAccess::detach(_group);
        _attached = lhal::v2::gpio::detail::DeviceSlotAccess::attach(_group, &gpio).has_value();
    }

    ScopedDeviceGpio(const ScopedDeviceGpio&)            = delete;
    ScopedDeviceGpio& operator=(const ScopedDeviceGpio&) = delete;

    ~ScopedDeviceGpio()
    {
        if (_attached) {
            (void)lhal::v2::gpio::detail::DeviceSlotAccess::detach(_group);
        }
    }

    bool attached() const noexcept
    {
        return _attached;
    }

private:
    lhal::v2::gpio::GPIOGroup& _group;
    bool _attached = false;
};

}  // namespace lhal_test_support

#endif
