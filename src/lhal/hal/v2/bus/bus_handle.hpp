// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_BUS_HANDLE_HPP_
#define LHAL_BUS_BUS_HANDLE_HPP_

#include "../types.hpp"

#include <stdint.h>
#include <type_traits>

/*!
  @file bus_handle.hpp
  @brief Opaque 8-byte value handles naming a bus owned by the global bus registry.

  A handle names a registry slot and the generation that slot had when the
  bus was published. It never owns the bus and never exposes `IBus`: copying,
  destroying, or unbinding a handle does not change hardware state, and every
  use goes through the registry's lifetime gate, which rejects a handle whose
  bus has been closed with `error_t::CLOSED`.
 */
namespace lhal::v2::bus {

/*! @brief Role of a bus instance. A slave bus is a different registry entry from a master bus. */
enum class BusRole : uint8_t {
    Master = 0,
    Slave  = 1,
};

/*!
  @brief Kind-erased 8-byte handle value.

  Layout: slot (1 B), kind (1 B), role (1 B), flags (1 B, reserved, always 0),
  generation (4 B). The value is trivially copyable, so copies need no atomic
  operation and no reference count. The default value is invalid.
 */
struct BusHandleToken {
    static constexpr uint8_t kInvalidSlot = 0xFF;

    uint8_t slot        = kInvalidSlot;
    uint8_t kind        = 0;
    uint8_t role        = 0;
    uint8_t flags       = 0;
    uint32_t generation = 0;

    /*!
      @brief Whether the value has the shape of an issued handle.

      The reserved flags must be zero. This does not prove that the bus is
      still open; only the registry can answer that, at the moment the
      handle is used.
     */
    constexpr bool valid(void) const
    {
        return slot != kInvalidSlot && kind != 0 && flags == 0 && generation != 0;
    }
    constexpr explicit operator bool(void) const
    {
        return valid();
    }
    constexpr types::bus_kind_t busKind(void) const
    {
        return static_cast<types::bus_kind_t>(kind);
    }
    constexpr BusRole busRole(void) const
    {
        return static_cast<BusRole>(role);
    }

    friend constexpr bool operator==(const BusHandleToken& lhs, const BusHandleToken& rhs)
    {
        return lhs.slot == rhs.slot && lhs.kind == rhs.kind && lhs.role == rhs.role && lhs.flags == rhs.flags &&
               lhs.generation == rhs.generation;
    }
    friend constexpr bool operator!=(const BusHandleToken& lhs, const BusHandleToken& rhs)
    {
        return !(lhs == rhs);
    }
};

static_assert(sizeof(BusHandleToken) == 8u, "BusHandleToken must remain an 8-byte value");
static_assert(std::is_trivially_copyable<BusHandleToken>::value, "BusHandleToken must remain trivially copyable");

/*!
  @brief Kind- and role-typed handle.

  Passing an SPI handle where an I2C handle is expected is a compile error.
  Construction from a kind-erased token checks the token's kind and role; a
  mismatching token yields an invalid handle.

  Per-kind headers name these as `i2c::BusHandle`, `spi::BusHandle`, ... A
  kind may derive from this template to add bus-wide operations that go
  through the registry's lifetime gate (e.g. `i2c::BusHandle::probe`); such a
  derivation must not add data members.
 */
template <types::bus_kind_t Kind, BusRole Role>
class TypedBusHandle {
public:
    static constexpr types::bus_kind_t kKind = Kind;
    static constexpr BusRole kRole           = Role;

    constexpr TypedBusHandle(void) = default;
    constexpr explicit TypedBusHandle(const BusHandleToken& token) : _token{accepts(token) ? token : BusHandleToken{}}
    {
    }

    constexpr bool valid(void) const
    {
        return _token.valid();
    }
    constexpr explicit operator bool(void) const
    {
        return valid();
    }
    /*! @brief Kind-erased value of this handle (for registry calls). */
    constexpr const BusHandleToken& token(void) const
    {
        return _token;
    }

    friend constexpr bool operator==(const TypedBusHandle& lhs, const TypedBusHandle& rhs)
    {
        return lhs._token == rhs._token;
    }
    friend constexpr bool operator!=(const TypedBusHandle& lhs, const TypedBusHandle& rhs)
    {
        return !(lhs == rhs);
    }

private:
    static constexpr bool accepts(const BusHandleToken& token)
    {
        return token.valid() && token.busKind() == Kind && token.busRole() == Role;
    }

    BusHandleToken _token{};
};

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_BUS_HANDLE_HPP_
