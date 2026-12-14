// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_WAIT_HPP
#define LHAL_HAL_V2_BUS_WAIT_HPP

#include "../types.hpp"
#include "../error.hpp"
#include <stdint.h>

namespace lhal::v2::bus {

/*! @brief Finite relative wait; rounding never expires before the requested duration.
    Backend granularity may add at most one backend time unit. */
class WaitFor {
public:
    /*! @brief Build a finite microsecond duration. */
    static constexpr WaitFor us(uint64_t n)
    {
        return WaitFor{n};
    }
    /*! @brief Build a finite millisecond duration.
        An overflowing duration remains unrepresentable and is rejected by
        operations with UNSUPPORTED; it is never shortened or made infinite. */
    static constexpr WaitFor ms(uint64_t n)
    {
        return n > UINT64_MAX / 1000 ? WaitFor{0, false} : WaitFor{n * 1000};
    }
    /*! @brief Return the finite duration in microseconds. */
    constexpr uint64_t microseconds() const
    {
        return _us;
    }

    /*! @brief Whether the requested duration fits the internal microsecond representation. */
    constexpr bool representable() const
    {
        return _representable;
    }

private:
    explicit constexpr WaitFor(uint64_t n, bool representable = true) : _us{n}, _representable{representable}
    {
    }
    uint64_t _us;
    bool _representable;
};

/*! @brief Explicit request to wait without a deadline. */
struct WaitForever {};

/*! @brief A finite or explicitly infinite wait; integers do not convert. */
class Wait {
public:
    /*! @brief Accept an explicitly constructed finite duration. */
    constexpr Wait(WaitFor duration)
        : _us{duration.microseconds()}, _forever{false}, _representable{duration.representable()}
    {
    }
    /*! @brief Accept an explicitly infinite wait. */
    constexpr Wait(WaitForever) : _us{0}, _forever{true}, _representable{true}
    {
    }
    /*! @brief Return whether the caller explicitly requested no deadline. */
    constexpr bool forever() const
    {
        return _forever;
    }
    /*! @brief Return the finite budget in microseconds (zero when infinite). */
    constexpr uint64_t microseconds() const
    {
        return _us;
    }

    /*! @brief Whether the finite duration could be represented without shortening. */
    constexpr bool representable() const
    {
        return _representable;
    }

    friend constexpr bool operator==(Wait lhs, Wait rhs)
    {
        return lhs._representable == rhs._representable && lhs._forever == rhs._forever && lhs._us == rhs._us;
    }
    friend constexpr bool operator!=(Wait lhs, Wait rhs)
    {
        return !(lhs == rhs);
    }

private:
    uint64_t _us;
    bool _forever;
    bool _representable;
};

namespace detail {
inline constexpr Wait kDefaultLockWait{WaitForever{}};
constexpr Wait shorterWait(Wait first, Wait second)
{
    if (!first.representable()) {
        return first;
    }
    if (!second.representable()) {
        return second;
    }
    if (first.forever()) {
        return second;
    }
    if (second.forever()) {
        return first;
    }
    return first.microseconds() <= second.microseconds() ? first : second;
}
constexpr bool waitFitsMilliseconds(Wait wait)
{
    return wait.representable() &&
           (wait.forever() || wait.microseconds() <= static_cast<uint64_t>(types::TIMEOUT_FOREVER - 1) * 1000u);
}

inline result_t<uint32_t> checkedWaitMilliseconds(Wait wait)
{
    if (!waitFitsMilliseconds(wait)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (wait.forever()) {
        return types::TIMEOUT_FOREVER;
    }
    const auto us = wait.microseconds();
    return static_cast<uint32_t>(us / 1000 + (us % 1000 != 0));
}

// Internal bounded conversion for remainders of an already validated wait.
// Public operations must reject an unrepresentable explicit duration first.
template <class T>
constexpr T waitUnits(Wait wait, uint64_t unit_us, T finite_max, T forever)
{
    if (wait.forever()) {
        return forever;
    }
    const uint64_t us    = wait.microseconds();
    const uint64_t units = us / unit_us + (us % unit_us != 0);
    return units > static_cast<uint64_t>(finite_max) ? finite_max : static_cast<T>(units);
}
constexpr uint32_t waitMilliseconds(Wait wait)
{
    return waitUnits<uint32_t>(wait, 1000, types::TIMEOUT_FOREVER - 1, types::TIMEOUT_FOREVER);
}

}  // namespace detail
}  // namespace lhal::v2::bus
#endif
