// SPDX-License-Identifier: MIT
#ifndef LHAL_GPIO_PORT_HPP_
#define LHAL_GPIO_PORT_HPP_

// Pin / IPort — value-type facade plus abstract base for a GPIO bank.
// Authoritative spec: spec/design/gpio.md.

#include "../assert.hpp"
#include "../error.hpp"
#include "../types.hpp"

#include <stdint.h>

/*!
  @namespace lhal::v2::gpio
  @brief GPIO abstractions (Pin, IPort, IGPIO, GPIOGroup).
 */
namespace lhal::v2::gpio {

namespace detail {

constexpr bool validPinMode(types::gpio_mode_t mode)
{
    namespace bits       = types::gpio_mode_bits;
    const auto value     = static_cast<uint8_t>(mode);
    constexpr auto known = bits::output | bits::open_drain | bits::pull_up | bits::pull_down;
    return (value & ~known) == 0 && ((value & bits::open_drain) == 0 || (value & bits::output) != 0);
}

}  // namespace detail

class IPort;

/*!
  @brief Value-type handle to a single GPIO pin.

  Holds a back-pointer to the owning `IPort` plus an encoded pin
  number. Constructed via `IPort::getPin`; default-constructed `Pin`
  objects are invalid. Operations on an invalid `Pin` assert via
  `LHAL_ASSERT`.
 */
class Pin {
public:
    Pin() : _owner{nullptr}, _encoded_num{0}
    {
    }

    void write(bool v) const;
    void writeHigh() const;
    void writeLow() const;
    [[nodiscard]] bool read() const;
    [[nodiscard]] result_t<void> setMode(::lhal::v2::types::gpio_mode_t mode) const;

    /*! @brief Return the local pin index inside the owning `IPort`. */
    ::lhal::v2::types::gpio_local_pin_t getLocalPin() const;

    /*! @brief Return the owning `IPort`, or `nullptr` if the pin is invalid. */
    IPort* getPort() const
    {
        return _owner;
    }
    bool isValid() const
    {
        return _owner != nullptr;
    }

private:
    Pin(IPort* owner, uint32_t encoded_num) : _owner{owner}, _encoded_num{encoded_num}
    {
    }

    IPort* _owner;
    uint32_t _encoded_num;

    friend class IPort;
};

/*!
  @brief Abstract base for a GPIO port (a bank of pins).

  Public operations accept a `gpio_local_pin_t`; concrete variants
  implement the `_xxxPinEncoded` hooks. Pin index validity is a
  contract: `_fromLocalPin` asserts on an out-of-range input.
 */
class IPort {
public:
    void write(::lhal::v2::types::gpio_local_pin_t pin_index, bool v)
    {
        _writePinEncoded(_fromLocalPin(pin_index), v);
    }
    void writeHigh(::lhal::v2::types::gpio_local_pin_t pin_index)
    {
        _writePinEncodedHigh(_fromLocalPin(pin_index));
    }
    void writeLow(::lhal::v2::types::gpio_local_pin_t pin_index)
    {
        _writePinEncodedLow(_fromLocalPin(pin_index));
    }
    [[nodiscard]] bool read(::lhal::v2::types::gpio_local_pin_t pin_index)
    {
        return _readPinEncoded(_fromLocalPin(pin_index));
    }
    [[nodiscard]] result_t<void> setMode(::lhal::v2::types::gpio_local_pin_t pin_index,
                                         ::lhal::v2::types::gpio_mode_t mode)
    {
        if (!detail::validPinMode(mode)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        return _setPinModeEncoded(_fromLocalPin(pin_index), mode);
    }

    /*!
      @brief `Pin` factory.

      Invalid `pin_index` triggers an assert inside `_fromLocalPin`.
     */
    Pin getPin(::lhal::v2::types::gpio_local_pin_t pin_index)
    {
        return Pin{this, _fromLocalPin(pin_index)};
    }

    [[nodiscard]] uint32_t readPort()
    {
        return _readPortAll();
    }

    void writePort(uint32_t set_mask, uint32_t clear_mask)
    {
        _writePortMasked(set_mask, clear_mask);
    }

protected:
    // Encoded hooks (variants MUST override).
    virtual void _writePinEncoded(uint32_t encoded_num, bool v)                                          = 0;
    virtual bool _readPinEncoded(uint32_t encoded_num)                                                   = 0;
    virtual result_t<void> _setPinModeEncoded(uint32_t encoded_num, ::lhal::v2::types::gpio_mode_t mode) = 0;

    // Fast-path overrides: if the variant overrides these, the high /
    // low writes go straight to a value-less hardware register (e.g.
    // ESP32 W1TS / W1TC).
    virtual void _writePinEncodedHigh(uint32_t encoded_num)
    {
        _writePinEncoded(encoded_num, true);
    }
    virtual void _writePinEncodedLow(uint32_t encoded_num)
    {
        _writePinEncoded(encoded_num, false);
    }

    virtual uint32_t _readPortAll()
    {
        return 0;
    }
    virtual void _writePortMasked(uint32_t set_mask, uint32_t clear_mask)
    {
        (void)set_mask;
        (void)clear_mask;
    }

    // Encoded <-> local-pin conversion (out-of-range inputs assert
    // inside the variant — contract-based).
    virtual ::lhal::v2::types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const = 0;
    virtual uint32_t _fromLocalPin(::lhal::v2::types::gpio_local_pin_t pin_index) const = 0;

    // Protected non-virtual dtor (forbids polymorphic delete, allows
    // constexpr-eligible derivations).
    ~IPort() = default;

    friend class Pin;
};

// Pin operations live out-of-class because they need the full IPort
// definition to call the encoded hooks (granted via friendship).
inline void Pin::write(bool v) const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    _owner->_writePinEncoded(_encoded_num, v);
}
inline void Pin::writeHigh() const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    _owner->_writePinEncodedHigh(_encoded_num);
}
inline void Pin::writeLow() const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    _owner->_writePinEncodedLow(_encoded_num);
}
inline bool Pin::read() const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    return _owner->_readPinEncoded(_encoded_num);
}
inline result_t<void> Pin::setMode(::lhal::v2::types::gpio_mode_t mode) const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    if (!detail::validPinMode(mode)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return _owner->_setPinModeEncoded(_encoded_num, mode);
}
inline ::lhal::v2::types::gpio_local_pin_t Pin::getLocalPin() const
{
    LHAL_ASSERT(_owner != nullptr, "Pin is invalid");
    return _owner->_toLocalPin(_encoded_num);
}

}  // namespace lhal::v2::gpio

#endif
