// SPDX-License-Identifier: MIT
#ifndef LHAL_I2C_I2C_HPP_
#define LHAL_I2C_I2C_HPP_

#include "../../../../lhal_if/v2/bus/i2c.hpp"
#include "../bus/wire_codec.hpp"
#include "../assert.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/bus_view.hpp"
#include "../bus/hal_backend.hpp"
#include "../bus/hw_pool.hpp"
#include "../bus/managed_bus.hpp"
#include "../bus/managed_facade.hpp"
#include "../data.hpp"
#include "../data/memory.hpp"
#include "../gpio/gpio.hpp"
#include "../memory/allocator.hpp"
#include "./master_clock_limit.hpp"

#include <atomic>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <type_traits>
#include <utility>

// A shared SCL stall default keeps a stuck device from consuming the entire
// hardware range, which can also inflate the SDK's per-transfer watchdog.
// 35 ms is the upper end of the SMBus clock-low timeout.
#if defined(LHAL_CONFIG_I2C_SOFTWARE_STALL_LIMIT_DEFAULT_US)
#error "Use LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US instead of LHAL_CONFIG_I2C_SOFTWARE_STALL_LIMIT_DEFAULT_US"
#endif
#ifndef LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US
#define LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US 35000u
#endif
static_assert(std::is_integral_v<std::decay_t<decltype(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US)>> &&
                  !std::is_same_v<std::decay_t<decltype(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US)>, bool> &&
                  (LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US) > 0,
              "LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US must be a positive integer in microseconds");
static_assert(static_cast<unsigned long long>(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US) <= 0xFFFFFFFFull,
              "LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US must fit in uint32_t");

/*!
  @namespace lhal::v2::i2c
  @brief I2C bus, master accessor, transfer descriptor, and register sugar.

  ## Getting a bus (entry point)

  Buses are obtained from a `Hal` facade instance — `DefaultHal` (the local
  device) or a user-constructed remote `Hal` — never by naming a concrete
  backend type yourself. A `Hal` hands out buses once it is bound:
  `begin()` binds it to the local device, `remote::connect(hal, endpoint)`
  to a remote one; see hal_core.hpp.

  @code
  auto begun = lhal::v2::DefaultHal.begin();  // once, before the first acquire
  lhal::v2::i2c::BusConfig cfg = lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
  auto bus = lhal::v2::DefaultHal.I2C.acquire(cfg);  // result_t<BusHandle>
  if (!bus.has_value()) {
      // handle bus.error()
  }
  @endcode

  Acquiring the same wiring twice returns a handle to the same bus (identity
  acquire; see spec/design/bus_accessor.md). The bus stays open until
  `DefaultHal.I2C.close(handle)`. The concrete backend is
  selected by the build variant for portable acquisition. Direct
  construction (`i2c::Bus bus; bus.init(cfg);`) remains the advanced path.
 */
namespace lhal::v2::i2c {

namespace detail {
struct TransferOutcomeObserver;
enum class StreamTxPollState : uint8_t { Active, WaitingForInput, Drained };
struct StreamTx;
}  // namespace detail

/*!
  @brief Bus-level configuration for I2C.

  Pin fields are global `gpio_number_t` values (`int16_t` opaque IDs).
  The default `-1` is the invalid sentinel; variants resolve a non-
  negative value through the singleton `GPIOGroup` using a checked lookup
  (e.g. `lhal::v2::DefaultHal.Gpio.tryGetPin(num)`).

  For MCU-internal pins, callers can still pass plain literals such as
  `PIN_SCL = 21` because slot 0 is reserved for the MCU GPIO and its
  high bits are zero.

  To route SCL / SDA through an I/O expander, register the expander's
  `IGPIO` to a slot on `DefaultHal.Gpio` and build the global
  `gpio_number_t` with `makeGpioNumber(slot, local)`:
  @code
  constexpr lhal::v2::types::gpio_slot_t EXPANDER_SLOT = 1;
  lhal::v2::DefaultHal.Gpio.addGPIO(&expander, EXPANDER_SLOT);
  auto bus_cfg = i2c::BusConfig{}
      .setPinScl(lhal::v2::types::makeGpioNumber(EXPANDER_SLOT, 0))
      .setPinSda(lhal::v2::types::makeGpioNumber(EXPANDER_SLOT, 1));
  @endcode

  Set the pin roles by name:
  @code
  i2c::BusConfig cfg = i2c::BusConfig{}.setPinScl(22).setPinSda(21);
  @endcode
 */
struct IBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_scl = -1;  ///< Global GPIO number for SCL.
    types::gpio_number_t pin_sda = -1;  ///< Global GPIO number for SDA.

    constexpr IBusConfig(void) : bus::IBusConfig{types::bus_kind_t::I2C}
    {
    }

    /*! @brief Set the SCL pin. */
    constexpr IBusConfig& setPinScl(types::gpio_number_t value) &
    {
        pin_scl = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinScl(types::gpio_number_t value) &&
    {
        return std::move(setPinScl(value));
    }

    /*! @brief Set the SDA pin. */
    constexpr IBusConfig& setPinSda(types::gpio_number_t value) &
    {
        pin_sda = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinSda(types::gpio_number_t value) &&
    {
        return std::move(setPinSda(value));
    }
};

}  // namespace lhal::v2::i2c

namespace lhal::v2::bus {

template <>
struct WireCodec<i2c::IBusConfig> {
    using Config                  = i2c::IBusConfig;
    static constexpr size_t kSize = 4;

    static result_t<size_t> encode(data::DataSpan dst, const Config& cfg)
    {
        if (dst.data == nullptr || dst.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        wire::putI16(dst.data, cfg.pin_scl);
        wire::putI16(dst.data + 2, cfg.pin_sda);
        return kSize;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        cfg.pin_scl = wire::getI16(src.data);
        cfg.pin_sda = wire::getI16(src.data + 2);
        return {};
    }

private:
    // This tracks both wire fields and fields intentionally kept local.
    struct ConfigLayout : IBusConfig {
        decltype(Config::pin_scl) pin_scl;
        decltype(Config::pin_sda) pin_sda;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::i2c {

/*! @brief Variant-independent portable I2C bus configuration. */
using BusConfig = IBusConfig;

/*!
  @brief Pin + intent acquire request for the logical acquire path.

  Portable acquire uses the build-selected provider. Logical acquire
  gives the wiring and an
  `AllocationIntent` (built through the kind helpers below, e.g.
  `i2c::requireHardware()`) and lets the factory pick hardware vs software at
  commit time. Identity is still the pins alone; the intent's `max_freq` hint
  is NOT an identity field, so the same wiring at a different frequency is
  still one bus.
 */
struct LogicalBusConfig {
    types::gpio_number_t pin_scl = -1;
    types::gpio_number_t pin_sda = -1;
    types::AllocationIntent intent{};  ///< Capability-based allocation request (HW/SW tier + controller).

    constexpr LogicalBusConfig()
    {
    }

    /*! @brief Set the SCL pin. */
    constexpr LogicalBusConfig& setPinScl(types::gpio_number_t value) &
    {
        pin_scl = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinScl(types::gpio_number_t value) &&
    {
        return std::move(setPinScl(value));
    }

    /*! @brief Set the SDA pin. */
    constexpr LogicalBusConfig& setPinSda(types::gpio_number_t value) &
    {
        pin_sda = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinSda(types::gpio_number_t value) &&
    {
        return std::move(setPinSda(value));
    }

    /*! @brief Set the bus allocation intent. */
    constexpr LogicalBusConfig& setIntent(types::AllocationIntent value) &
    {
        intent = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setIntent(types::AllocationIntent value) &&
    {
        return std::move(setIntent(value));
    }
};

/*!
  @namespace lhal::v2::i2c::caps
  @brief i2c-local backend capability bits. Bits 0-1 (HARDWARE, LOW_POWER) are
         the cross-kind reserved bits; kind-specific caps (DMA, ...) would
         start at bit 2.
 */
namespace caps {
constexpr types::backend_caps_t HARDWARE  = types::backend_caps::HARDWARE;
constexpr types::backend_caps_t LOW_POWER = types::backend_caps::LOW_POWER;
}  // namespace caps

// --- Allocation-intent helpers (shared builders, defined in bus::) -----------
// Re-export the kind-agnostic intent builders so callers write
// i2c::requireHardware() etc.; the capability masks stay internal.
using bus::automatic;
using bus::preferController;
using bus::preferHardware;
using bus::preferLowPower;
using bus::requireController;
using bus::requireHardware;
using bus::requireLowPower;
using bus::software;

/*!
  @brief Accessor-level configuration for an I2C master target.
 */
struct MasterAccessConfig : public bus::IWaitAccessConfig {
    /*!
      @brief Bus clock frequency in Hz.
      @note On ESP targets the value is clamped to a fail-safe ceiling
      (@c LHAL_CONFIG_I2C_MASTER_MAX_CLOCK_HZ, see master_clock_limit.hpp) so an
      over-high request can never drive the master peripheral into abnormal
      operation; the closest achievable clock is used instead of failing.
     */
    uint32_t freq = 100000;
    /*! @brief Minimum tolerated duration of one continuous SCL stop.
        This applies to each stretch and is independent of bus acquisition.
        Omission uses @c LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US up to the
        effective ceiling. Fixed timers and unknown borrowed settings keep
        their vendor defaults.
        Values beyond maxStallLimit(), unknown fixed limits, and zero on hardware
        unable to stop immediately are rejected before wire. Fixed limits above
        a requested value contribute to timeoutDegradations(). */
    std::optional<bus::WaitFor> stall_limit;
    /*!
      @brief I2C slave address (target).

      A 7-bit address (`0..0x7F`, not left-shifted) unless 10-bit mode is
      enabled with `address_is_10bit` (`0..0x3FF`). An out-of-range value is
      rejected with `INVALID_ARGUMENT` when a transfer starts.

      The default `0` is also the memory-zero initial value. Most callers
      should call `setAddress` before issuing a transfer; a deliberate
      general-call transfer may intentionally keep it at `0`.
     */
    uint16_t address      = 0;
    bool address_is_10bit = false;
    /*!
      @brief Register-address width -- the single source of truth for
             ALL register sugar (`writeRegister` / `readRegister`).

      `0` and `1` both mean the default 1-byte register address.
      Specify `2` only for devices with 2-byte register addresses (sent
      big-endian). Other values are outside the HAL sugar contract:
      debug builds assert, release builds return `INVALID_ARGUMENT`.

      The C++ type of the register argument (a literal, a `uint8_t` or
      `uint16_t` constant) does NOT affect the wire width -- width comes
      from this field alone. So a 2-byte-address device must set this to
      `2`; the register address is range-checked against the width.
     */
    uint8_t register_address_bytes = 0;
    /*!
      @brief Whether to emit a repeated start before the next transfer.

      Defaults to `true` so existing call sites keep their behavior.
      Concrete bus implementations are free to ignore this flag when
      the underlying hardware always emits a restart.
     */
    bool use_restart = true;

    constexpr MasterAccessConfig() : bus::IWaitAccessConfig{types::bus_kind_t::I2C}
    {
    }

    /*! @brief Set the bus or channel acquisition wait. */
    constexpr MasterAccessConfig& setLockWait(bus::Wait value) &
    {
        lock_wait = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setLockWait(bus::Wait value) &&
    {
        return std::move(setLockWait(value));
    }

    /*! @brief Set the bus clock frequency in Hz. */
    constexpr MasterAccessConfig& setFreq(uint32_t value) &
    {
        freq = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setFreq(uint32_t value) &&
    {
        return std::move(setFreq(value));
    }

    /*! @brief Set the tolerated duration of one continuous SCL stop.
        @note Runtime only because older C++17 libraries lack constexpr optional assignment. */
    MasterAccessConfig& setStallLimit(std::optional<bus::WaitFor> value) &
    {
        stall_limit = value;
        return *this;
    }

    /*! @overload */
    MasterAccessConfig setStallLimit(std::optional<bus::WaitFor> value) &&
    {
        return std::move(setStallLimit(value));
    }

    /*! @brief Set the I2C address: 7-bit (`0..0x7F`, not left-shifted) unless
        10-bit mode is enabled. */
    constexpr MasterAccessConfig& setAddress(uint16_t value) &
    {
        address = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setAddress(uint16_t value) &&
    {
        return std::move(setAddress(value));
    }

    /*! @brief Select 10-bit I2C addressing. */
    constexpr MasterAccessConfig& setAddressIs10Bit(bool value) &
    {
        address_is_10bit = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setAddressIs10Bit(bool value) &&
    {
        return std::move(setAddressIs10Bit(value));
    }

    /*! @brief Set the register address width in bytes. */
    constexpr MasterAccessConfig& setRegisterAddressBytes(uint8_t value) &
    {
        register_address_bytes = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setRegisterAddressBytes(uint8_t value) &&
    {
        return std::move(setRegisterAddressBytes(value));
    }

    /*! @brief Select whether to issue a repeated start. */
    constexpr MasterAccessConfig& setUseRestart(bool value) &
    {
        use_restart = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setUseRestart(bool value) &&
    {
        return std::move(setUseRestart(value));
    }
};

}  // namespace lhal::v2::i2c

namespace lhal::v2::bus {

template <>
struct WireCodec<i2c::MasterAccessConfig> {
    using Config                         = i2c::MasterAccessConfig;
    static constexpr size_t kSize        = 16;
    static constexpr size_t kStallOffset = 4;
    static_assert(kStallOffset + 8 <= kSize, "i2c field must fit the config payload");

    // The destination must have room for kSize bytes.
    static void encode(uint8_t* dst, const Config& cfg)
    {
        wire::putU32(dst + 0, cfg.freq);
        wire::putU64(dst + kStallOffset, cfg.stall_limit ? cfg.stall_limit->microseconds() : 0);
        wire::putU16(dst + 12, cfg.address);
        dst[14] = static_cast<uint8_t>((cfg.address_is_10bit ? 0x01 : 0x00) | (cfg.use_restart ? 0x02 : 0x00) |
                                       (cfg.stall_limit ? 0x04 : 0x00));
        dst[15] = cfg.register_address_bytes;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        wire::FieldReader r{src};
        uint32_t freq     = 0;
        uint64_t stall_us = 0;
        uint16_t address  = 0;
        uint8_t flags = 0, width = 0;
        if (!r.u32(freq) || !r.u64(stall_us) || !r.u16(address) || !r.u8(flags) || !r.u8(width) ||
            (flags & ~0x07u) != 0) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        // Preserve the registered acquisition wait. Wire fields are restored
        // below; avoid copying an empty optional's inactive storage through a
        // temporary config (GCC can diagnose that copy as maybe-uninitialized).
        cfg.bus_kind = types::bus_kind_t::I2C;
        cfg.stall_limit.reset();
        if ((flags & 0x04u) != 0) {
            cfg.stall_limit = bus::WaitFor::us(stall_us);
        }
        cfg.freq                   = freq;
        cfg.address                = address;
        cfg.address_is_10bit       = (flags & 0x01) != 0;
        cfg.use_restart            = (flags & 0x02) != 0;
        cfg.register_address_bytes = width;
        return {};
    }

private:
    // Revisit this codec if the config grows. This mirrors the current ABI
    // with the target's member types and alignment, including local base state.
    struct ConfigLayout : IWaitAccessConfig {
        decltype(Config::freq) freq;
        decltype(Config::stall_limit) stall_limit;
        decltype(Config::address) address;
        decltype(Config::address_is_10bit) address_is_10bit;
        decltype(Config::register_address_bytes) register_address_bytes;
        decltype(Config::use_restart) use_restart;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::i2c {

/*!
  @brief Primary short name for the master access config.

  `AccessConfig` is an alias for `MasterAccessConfig`. Both name the
  same type.

  Specify the device address and bus frequency with setters.
  @code
  auto dev_cfg = lhal::v2::i2c::AccessConfig{}
      .setAddress(0x76)
      .setFreq(400000);
  @endcode
 */
using AccessConfig = MasterAccessConfig;

/*!
  @brief Per-call I2C transfer descriptor.

  Holds an inline prefix buffer that carries the register address (or
  any leading byte sequence). The inline buffer spares callers the
  need to build a local array and pass a pointer. A prefix longer
  than `PREFIX_CAPACITY` is out of contract — push the excess into
  the `src` Source instead.
 */
struct TransferDesc : public bus::ITransferDesc {
    static constexpr size_t PREFIX_CAPACITY = 8;
    uint8_t prefix[PREFIX_CAPACITY]         = {};
    uint8_t prefix_len                      = 0;

    /*! @brief No-prefix descriptor for `probe` and the `write` / `read` sugars. */
    constexpr TransferDesc() = default;

    /*! @brief Internal independent-probe marker; ordinary empty transfers are data operations. */
    constexpr bool isIndependentProbe() const
    {
        return _independent_probe;
    }

    /*!
      @brief Build a prefix from an unsigned integral register address.

      The address is serialized into `prefix` MSB first (big-endian
      wire convention). `sizeof(T) <= 4` and unsigned-integral are
      enforced by SFINAE. Callers MUST spell the type explicitly:
      `TransferDesc{0x12}` is rejected because `0x12` is an `int`;
      use `TransferDesc{uint8_t{0x12}}`.

      Examples:
      @code
      TransferDesc{uint8_t{0xD0}}        // 1-byte prefix
      TransferDesc{uint16_t{0x1234}}     // 2-byte prefix [0x12, 0x34]
      TransferDesc{uint32_t{0xDEADBEEF}} // 4-byte prefix [0xDE, 0xAD, 0xBE, 0xEF]
      @endcode
     */
    template <typename T,
              typename std::enable_if<std::is_integral<T>::value && std::is_unsigned<T>::value && sizeof(T) <= 4,
                                      int>::type = 0>
    constexpr explicit TransferDesc(T reg) : prefix{}, prefix_len{static_cast<uint8_t>(sizeof(T))}
    {
        // Big-endian (MSB first): for N = sizeof(T),
        //   prefix[i] = (reg >> ((N - 1 - i) * 8)) & 0xFF
        constexpr size_t N = sizeof(T);
        for (size_t i = 0; i < N; ++i) {
            prefix[i] = static_cast<uint8_t>((reg >> ((N - 1 - i) * 8)) & 0xFF);
        }
    }

    /*!
      @brief Per-byte prefix ctors for callers that want to compose
             bytes manually (e.g. little-endian register addresses, or
             bit patterns that no integral type expresses cleanly).
     */
    constexpr TransferDesc(uint8_t b0, uint8_t b1) : prefix{b0, b1}, prefix_len{2}
    {
    }
    constexpr TransferDesc(uint8_t b0, uint8_t b1, uint8_t b2) : prefix{b0, b1, b2}, prefix_len{3}
    {
    }
    constexpr TransferDesc(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) : prefix{b0, b1, b2, b3}, prefix_len{4}
    {
    }

private:
    friend struct MasterAccessor;
    bool _independent_probe = false;
};

// Forward declaration — MasterAccessor takes IBus& in its ctor;
// the full IBus definition lives below.
struct IBus;

/*!
  @brief Opaque 8-byte handle to an I2C master bus owned by the global bus registry.

  Copying or destroying a handle never changes the bus. Bus-wide operations
  (`probe`) pass through the registry's lifetime gate: after the bus is
  closed they return `CLOSED` instead of touching freed state.
 */
class BusHandle : public bus::TypedBusHandle<types::bus_kind_t::I2C, bus::BusRole::Master> {
public:
    using bus::TypedBusHandle<types::bus_kind_t::I2C, bus::BusRole::Master>::TypedBusHandle;

    /*!
      @brief Probe one address at 100 kHz with an unbounded acquisition wait.
      @return Address ACK success, `CLOSED` when the bus has been closed, or the operation error.
     */
    lhal::v2::result_t<void> probe(uint16_t address) const;
    /*!
      @brief Probe one address using the supplied acquisition wait.
      @param address Target address.
      @param wait Bus acquisition wait.
      @param freq SCL frequency in Hz. Defaults to 100 kHz.
     */
    lhal::v2::result_t<void> probe(uint16_t address, bus::Wait wait, uint32_t freq = 100000) const;

    /*! @brief Export this handle as a brand-neutral fixed C-ABI handle (value copy, no lifetime dependency). */
    inline lhal_if_v2_i2c_handle_t toCAbi(void) const noexcept;
    /*! @brief Implicit conversion to the brand-neutral C++ handle wrapper (`lhal_if::v2::I2cHandle`). */
    inline operator lhal_if::v2::I2cHandle(void) const noexcept;
};
static_assert(sizeof(BusHandle) == 8u, "i2c::BusHandle must remain an 8-byte value");
static_assert(std::is_trivially_copyable<BusHandle>::value, "i2c::BusHandle must remain trivially copyable");

/*! @brief Handle type reserved for an I2C slave bus owned by the global bus registry. */
using SlaveBusHandle = bus::TypedBusHandle<types::bus_kind_t::I2C, bus::BusRole::Slave>;

/*!
  @brief Master-side accessor for an I2C bus.

  Holds per-target configuration (slave address, frequency, timeout)
  and serializes transfers against the underlying bus via
  lock / unlock. Convenience sugars (`write`, `read`, register
  helpers, `probe`) all wrap a single `transfer` call.
 */
struct MasterAccessor : public bus::IAccessor {
    friend struct detail::TransferOutcomeObserver;
    friend struct detail::StreamTx;
    /*!
      @brief Construct an accessor bound to an I2C bus.

      The ctor takes `IBus&` directly so kind mismatch is rejected
      at compile time; the previous `bus::IBus&` signature would have
      let an SPI bus through.
     */
    MasterAccessor(IBus& bus, const MasterAccessConfig& access_config);

    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: the accessor
      shares ownership so the bus outlives it. `DefaultHal.I2C.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
      Kind-typed (`i2c::IBus`) so a non-I2C bus is a compile error.
     */
    MasterAccessor(std::shared_ptr<IBus> bus, const MasterAccessConfig& access_config);

    /*!
      @brief Construct an accessor bound to a registry-owned bus through its handle.

      The accessor keeps only the handle. Each Access enters the registry's
      lifetime gate before taking the bus lock and leaves it after releasing
      the lock, so a dormant accessor never pins or dangles the bus: once the
      bus is closed, `beginAccess()` and every one-shot sugar return `CLOSED`.
     */
    MasterAccessor(const BusHandle& bus, const MasterAccessConfig& access_config);

    /*!
      @brief Ends an Access still open on a handle-bound accessor.

      Without this, the registry would keep counting the Access and refuse to
      close the bus forever. Reference-bound accessors keep their previous
      behavior.
     */
    ~MasterAccessor() override;

    /*!
      @name Unbound construction + typed bind.

      The "global driver object" pattern: construct without a bus
      (optionally with the target's config) and bind in `setup()`.
      Until `bind()` succeeds, opening an access window asserts in
      debug builds and returns `INVALID_ARGUMENT` in release builds.

      NOTE: the config ctor **copies the config by value here and does
      not follow later changes**. Passing a config and mutating the original variable
      afterwards (e.g. filling `address` in `setup()` after a global
      `MasterAccessor dev{cfg};` at file scope) does NOT reach the
      accessor — it keeps the values captured at construction (default
      `address == 0`), which compiles cleanly but talks to the wrong
      address at runtime. For deferred configuration, default-construct
      and call `setConfig()` once the values are ready.
      @{
     */
    MasterAccessor(void)
        : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<MasterAccessConfig>())}
    {
    }
    explicit MasterAccessor(const MasterAccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
    }
    /*!
      @brief Bind (or rebind) the accessor to an I2C bus.

      Kind-typed on purpose: passing a non-I2C bus is a compile error.
      Rejected with `INVALID_STATE` while an access window is open
      (the window holds the previous bus's lock).
     */
    [[nodiscard]] lhal::v2::result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) the accessor to a registry-owned bus through its handle.

      Only the handle is stored; the bus is looked up through the registry's
      lifetime gate at every `beginAccess()`. Binding does not check whether
      the bus is still open (a closed bus is reported as `CLOSED` at the next
      Access). Returns `INVALID_ARGUMENT` for an invalid handle and
      `INVALID_STATE` while an access window is open.
     */
    [[nodiscard]] lhal::v2::result_t<void> bind(const BusHandle& bus);
    /*!
      @brief Drop the binding (handle or reference) without touching the bus.

      Returns `INVALID_STATE` while an access window is open.
     */
    [[nodiscard]] lhal::v2::result_t<void> unbind(void);
    /*! @brief The bound handle, or an invalid handle when bound by reference or unbound. */
    BusHandle handle(void) const
    {
        return BusHandle{_handle};
    }
    /*! @} */

    /*! @brief Covariant override: every accessor returns its concrete config. */
    const MasterAccessConfig& getConfig(void) const override
    {
        return _context.config;
    }
    /*!
      @brief Return the underlying bus as `IBus&`.

      The kind is fixed at ctor time, so the static_cast is safe. This
      replaces ad-hoc `static_cast<IBus*>(&getBus())` at call sites.
      A handle-bound accessor has a bus only while an Access is open.
     */
    IBus& getBus(void) const;

    /*!
      @brief Replace the per-target configuration.

      Sugar for the "build one accessor, swap its config in a loop"
      scan pattern: callers no longer rebuild an `AccessConfig` and a
      fresh `Accessor` per address (e.g. an I2C scan goes from 112
      accessor constructions to 1 + 112 `setConfig` calls).

      Rejected with `INVALID_STATE` while an access window is open
      (`inAccess() == true`), because changing the config mid-transfer
      would leave callers observing an undefined snapshot. Call it
      outside any `ScopedAccess` / explicit `beginAccess`.

      The arduino variant re-issues `setClock` on transfer when
      `cfg.freq != _last_freq`, so this entry point needs no extra
      invalidation logic — transparent to the caller.
     */
    [[nodiscard]] lhal::v2::result_t<void> setConfig(const MasterAccessConfig& cfg);

    /*!
      @brief Core transfer API for an active Access.

      Internally constructs `MemorySource` / `MemorySink` and dispatches
      to `bus->transfer(TransferDesc, Source*, Sink*)`. Callers write
      register addresses (or any leading bytes) directly into
      `desc.prefix`.

      `beginAccess()` must already be active. The call waits for this individual
      transfer and returns its TX/RX totals. Termination failures are retained
      for endAccess(); they do not discard successfully exchanged data.
      Public sugar opens a temporary
      Access when inactive and borrows an already-active Access without nesting.
     */
    [[nodiscard]] result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                                         data::DataSpan dst_bytes);

    /*!
      @brief Source/Sink overload for streaming callers.

      `tx_len` and `rx_len` bound the caller data bytes for this transfer.
      `src` / `dst` are nullable; descriptor prefix bytes are metadata and
      are not counted into either length.
     */
    [[nodiscard]] result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                         data::Sink* dst, size_t rx_len);

    /*!
      @brief Open a bus-ownership Access.

      For I2C this represents a bus ownership/configuration window. Wire-level
      START / STOP remain owned by each `transfer` call.
     */
    [[nodiscard]] lhal::v2::result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    bus::EndResult endAccessInternal();

public:
    bool transferBusy(void);
    [[nodiscard]] lhal::v2::result_t<bus::TransferStatus> getLastTransferStatus(void) const;

    /*!
      @name Source/Sink write / read — the canonical data-exchange form.

      `write` pulls up to `len` bytes from `src`; `read` fills up to
      `len` bytes into `dst`. These delegate to `transfer` (the Source/
      Sink core) with an empty `TransferDesc`. The span and raw-pointer
      overloads below are SUGAR that wrap a `MemorySource` / `MemorySink`
      and reach the same core, so `write(Source&, len)` / `read(Sink&,
      len)` carry the same shape here as on `spi` / `uart`.
      @{
     */
    result_t<size_t> write(data::Source& src, size_t len);
    [[nodiscard]] result_t<size_t> read(data::Sink& dst, size_t len);
    /*! @} */

    /*!
      @name Span-based write / read sugars.

      Internally open a temporary Access when needed, call `transfer` with an
      empty `TransferDesc`, then close that Access and use the per-I/O totals.
      @{
     */
    result_t<size_t> write(data::ConstDataSpan src_bytes);
    [[nodiscard]] result_t<size_t> read(data::DataSpan dst_bytes);
    /*! @} */

    /*!
      @name Raw `uint8_t* + size_t` overloads.

      Save the caller a span construction when handing in a C array.
      These forward to the span overload. There is no overload-resolution
      ambiguity because `uint8_t*` and the `data::DataSpan` /
      `data::ConstDataSpan` value types are distinct.
      @{
     */
    result_t<size_t> write(const uint8_t* src, size_t len);
    [[nodiscard]] result_t<size_t> read(uint8_t* dst, size_t len);
    /*! @} */

    /*!
      @name Register read / write sugars.

      Read or write N bytes anchored at a register address. The register
      number is just a value -- `readRegister8(0x00)` and a
      `static constexpr uint8_t REG = 0xD0;` both work, and the C++ TYPE
      of the argument does NOT affect the wire width.

      Address width has a SINGLE source of truth:
      `MasterAccessConfig::register_address_bytes` (`0` / `1` = 1 byte,
      `2` = 2 bytes), set once when the device is configured -- it is a
      fixed property of the device's register map. A 2-byte width is
      transmitted MSB first (big-endian), per the I2C convention. The
      register address is range-checked against the width (a register
      `> 0xFF` on a 1-byte device returns `INVALID_ARGUMENT`); an
      unsupported width asserts in debug and returns `INVALID_ARGUMENT`
      in release.

      A 2-byte-address device (some EEPROMs / sensors) MUST therefore set
      `register_address_bytes = 2`; the majority use the 1-byte default.
      There is no type-driven or per-call width, so width can never be
      silently wrong or inconsistent between call styles.

      Unsuffixed overloads transfer byte sequences. The named value helpers
      select the exact data width and byte order independently of the
      register address. Writes return the number of data bytes accepted. A
      negative or out-of-range value returns `INVALID_ARGUMENT` before
      any transfer. The value type of a named write must be deduced.
      Reads return the decoded value, or `IO_ERROR` for a short read.
      @{
     */
    result_t<size_t> writeRegister(uint32_t reg, data::ConstDataSpan value)
    {
        auto desc = makeLiteralRegisterDesc(reg);
        if (!desc.has_value()) {
            return lhal::v2::make_unexpected(desc.error());
        }
        auto r = transferSync(desc.value(), value, data::DataSpan{});
        if (r.has_value()) return r->tx;
        return lhal::v2::make_unexpected(r.error());
    }
    // Keep an empty brace argument from silently becoming an empty span.
    result_t<size_t> writeRegister(uint32_t reg, uint8_t value) = delete;

    result_t<size_t> writeRegister(uint32_t reg, const uint8_t* src, size_t len)
    {
        return writeRegister(reg, data::ConstDataSpan{src, len});
    }
    [[nodiscard]] result_t<size_t> readRegister(uint32_t reg, data::DataSpan dst)
    {
        auto desc = makeLiteralRegisterDesc(reg);
        if (!desc.has_value()) {
            return lhal::v2::make_unexpected(desc.error());
        }
        auto totals = transferSync(desc.value(), data::ConstDataSpan{}, dst);
        if (totals.has_value()) return totals->rx;
        return lhal::v2::make_unexpected(totals.error());
    }
    [[nodiscard]] result_t<size_t> readRegister(uint32_t reg, uint8_t* dst, size_t len)
    {
        return readRegister(reg, data::DataSpan{dst, len});
    }
    /*!
      @brief Source/Sink register overloads (streaming address).

      Stream up to `len` bytes to / from a register; the address width
      comes from `register_address_bytes`, as with the other register
      overloads.
     */
    result_t<size_t> writeRegister(uint32_t reg, data::Source& src, size_t len)
    {
        auto desc = makeLiteralRegisterDesc(reg);
        if (!desc.has_value()) {
            return lhal::v2::make_unexpected(desc.error());
        }
        auto r = transferSync(desc.value(), &src, len, nullptr, 0);
        if (r.has_value()) return r->tx;
        return lhal::v2::make_unexpected(r.error());
    }
    [[nodiscard]] result_t<size_t> readRegister(uint32_t reg, data::Sink& dst, size_t len)
    {
        auto desc = makeLiteralRegisterDesc(reg);
        if (!desc.has_value()) {
            return lhal::v2::make_unexpected(desc.error());
        }
        auto totals = transferSync(desc.value(), nullptr, 0, &dst, len);
        if (totals.has_value()) return totals->rx;
        return lhal::v2::make_unexpected(totals.error());
    }

    // The leading pack rejects explicit template arguments. An explicit value
    // type would allow narrowing before the helper can check the value.
    /*! @brief Write a register value as one byte. */
    template <typename... Explicit, typename Value, std::enable_if_t<sizeof...(Explicit) == 0, int> = 0>
    result_t<size_t> writeRegister8(uint32_t reg, Value value)
    {
        return writeRegisterValue<uint8_t, false>(reg, value);
    }
    /*! @brief Read a register value as one byte. */
    [[nodiscard]] result_t<uint8_t> readRegister8(uint32_t reg)
    {
        return readRegisterValue<uint8_t, false>(reg);
    }

    /// Write (old & ~clear_mask) | set_bits under one Access, borrowing
    /// an active Access. This excludes peers on the same bus instance but
    /// does not guarantee wire-level atomicity against other masters.
    /// A borrowed Access remains open even on error. The register may already
    /// have changed if the write or endAccess() reports a failure.
    [[nodiscard]] result_t<void> modifyRegister8(uint32_t reg, uint8_t clear_mask, uint8_t set_bits)
    {
        const bool borrowed = _inOperationAccess();
        if (!borrowed) {
            auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
            if (!begun.has_value()) return begun;
        }
        auto old = readRegister8(reg);
        result_t<void> result{};
        if (old.has_value()) {
            auto written = writeRegister8(reg, static_cast<uint8_t>((*old & ~clear_mask) | set_bits));
            if (!written.has_value()) result = lhal::v2::make_unexpected(written.error());
        } else {
            result = lhal::v2::make_unexpected(old.error());
        }
        if (!borrowed) {
            auto ended = endAccess();
            if (result.has_value()) return ended;
        }
        return result;
    }

    /*! @brief Write a register value as two bytes, most significant byte first. */
    template <typename... Explicit, typename Value, std::enable_if_t<sizeof...(Explicit) == 0, int> = 0>
    result_t<size_t> writeRegister16BE(uint32_t reg, Value value)
    {
        return writeRegisterValue<uint16_t, true>(reg, value);
    }
    /*! @brief Read a register value as two bytes, most significant byte first. */
    [[nodiscard]] result_t<uint16_t> readRegister16BE(uint32_t reg)
    {
        return readRegisterValue<uint16_t, true>(reg);
    }

    /*! @brief Write a register value as two bytes, least significant byte first. */
    template <typename... Explicit, typename Value, std::enable_if_t<sizeof...(Explicit) == 0, int> = 0>
    result_t<size_t> writeRegister16LE(uint32_t reg, Value value)
    {
        return writeRegisterValue<uint16_t, false>(reg, value);
    }
    /*! @brief Read a register value as two bytes, least significant byte first. */
    [[nodiscard]] result_t<uint16_t> readRegister16LE(uint32_t reg)
    {
        return readRegisterValue<uint16_t, false>(reg);
    }

    /*! @brief Write a register value as four bytes, most significant byte first. */
    template <typename... Explicit, typename Value, std::enable_if_t<sizeof...(Explicit) == 0, int> = 0>
    result_t<size_t> writeRegister32BE(uint32_t reg, Value value)
    {
        return writeRegisterValue<uint32_t, true>(reg, value);
    }
    /*! @brief Read a register value as four bytes, most significant byte first. */
    [[nodiscard]] result_t<uint32_t> readRegister32BE(uint32_t reg)
    {
        return readRegisterValue<uint32_t, true>(reg);
    }

    /*! @brief Write a register value as four bytes, least significant byte first. */
    template <typename... Explicit, typename Value, std::enable_if_t<sizeof...(Explicit) == 0, int> = 0>
    result_t<size_t> writeRegister32LE(uint32_t reg, Value value)
    {
        return writeRegisterValue<uint32_t, false>(reg, value);
    }
    /*! @brief Read a register value as four bytes, least significant byte first. */
    [[nodiscard]] result_t<uint32_t> readRegister32LE(uint32_t reg)
    {
        return readRegisterValue<uint32_t, false>(reg);
    }
    /*! @} */

    /*!
      @brief Probe for the presence of the configured slave.

      Sends a zero-byte write: `OK` if the target ACKs, `I2C_NO_ACK`
      (or another bus error) otherwise. Promotes the legacy
      "empty-write" idiom to a named API. The independent probe uses the
      configured frequency and acquisition wait. `stall_limit` applies to
      ordinary transfers, including zero-length transfers.
     */
    result_t<void> probe(void);

private:
    template <typename Word, bool BigEndian, typename Value>
    result_t<size_t> writeRegisterValue(uint32_t reg, Value value)
    {
        static_assert(std::is_integral_v<Value> && !std::is_same_v<Value, bool>,
                      "Register values must have a non-bool integer type");
        // C++17 cannot distinguish integer literals or promoted expressions
        // from variables of the same type.
        constexpr bool expression_type =
            std::is_same_v<Value, int> || std::is_same_v<Value, unsigned int> ||
            (sizeof(long) == sizeof(uint32_t) && (std::is_same_v<Value, long> || std::is_same_v<Value, unsigned long>));
        static_assert(expression_type || sizeof(Value) <= sizeof(Word),
                      "Register value type is too wide. Match the device register width and use the corresponding "
                      "integer type if the value fits. For wider device registers, use writeRegister16BE/16LE "
                      "or writeRegister32BE/32LE.");
        if constexpr (std::is_signed_v<Value>) {
            if (value < 0) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
        }
        const auto bits = static_cast<uint64_t>(value);
        if (bits > std::numeric_limits<Word>::max()) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        uint8_t bytes[sizeof(Word)];
        for (size_t index = 0; index < sizeof(Word); ++index) {
            const size_t position = BigEndian ? sizeof(Word) - 1 - index : index;
            bytes[position]       = static_cast<uint8_t>(bits >> (8 * index));
        }
        return writeRegister(reg, data::ConstDataSpan{bytes, sizeof(bytes)});
    }

    template <typename Word, bool BigEndian>
    result_t<Word> readRegisterValue(uint32_t reg)
    {
        uint8_t bytes[sizeof(Word)]{};
        const auto read = readRegister(reg, data::DataSpan{bytes, sizeof(bytes)});
        if (!read.has_value()) return lhal::v2::make_unexpected(read.error());
        if (*read != sizeof(bytes)) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);

        uint32_t bits = 0;
        for (size_t index = 0; index < sizeof(Word); ++index) {
            const size_t position = BigEndian ? sizeof(Word) - 1 - index : index;
            bits |= static_cast<uint32_t>(bytes[position]) << (8 * index);
        }
        return static_cast<Word>(bits);
    }

protected:
    void rememberTransferEnding();
    bus::EndResult _access_ending = bus::EndResult::notRun();
    result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                               data::DataSpan dst_bytes);
    result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                               data::Sink* dst, size_t rx_len);
    result_t<bus::TransferTotals> startTransfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                data::Sink* dst, size_t rx_len);

    lhal::v2::result_t<TransferDesc> makeLiteralRegisterDesc(uint32_t reg) const
    {
        // `reg` is a fixed-width unsigned type so that 0x8000..0xFFFF stays
        // positive where `int` is 16 bits wide. A negative `int` argument
        // converts to a value above 0xFFFF (the conversion targets 32 bits
        // whatever the width of `int`) and fails the range checks below. A
        // negative value of a type wider than 32 bits is not covered: its
        // conversion keeps only the low 32 bits.
        const uint8_t width = _context.config.register_address_bytes == 0 ? 1 : _context.config.register_address_bytes;
        if (width == 1) {
            if (reg > 0xFF) {
                return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
            }
            return TransferDesc{static_cast<uint8_t>(reg)};
        }
        if (width == 2) {
            if (reg > 0xFFFF) {
                return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
            }
            return TransferDesc{static_cast<uint16_t>(reg)};
        }
        LHAL_ASSERT(false, "MasterAccessConfig::register_address_bytes supports only 0, 1, or 2");
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }

    bus::OperationContext<MasterAccessConfig> _context;
    bus::TransferStatus _last_transfer_status;
    data::MemorySource _span_src;
    data::MemorySink _span_dst;
    uint32_t _next_transfer_id = 0;
};

namespace detail {
// The wire protocol carries termination separately from the public data result,
// including when bytecode borrows an Access it must leave open.
struct TransferOutcomeObserver {
    static bus::EndResult ending(const MasterAccessor& accessor)
    {
        return bus::detail::observedEnd(error::error_t::OK, accessor._context.runtime.ending,
                                        accessor._context.runtime.ending_error);
    }
};
}  // namespace detail

//-------------------------------------------------------------------------

/*!
  @brief Concrete I2C bus base.

  Variants derive from `IBus` and implement exactly ONE of the three
  protected backend tiers (see spec/design/i2c.md §backend 実装 seam):
  tier A `transferBackend` (streaming Source/Sink), tier B chunk hooks
  (`beginTransferBackend` / `writeChunkBackend` / `readChunkBackend` /
  `endTransferBackend`), or tier C `transferContiguousBackend`
  (whole-buffer vendor APIs). Each un-overridden tier has a default
  implementation that bridges to the tier below. The inline
  `probe` sugar uses a stack-local accessor so callers can check for
  a device without building one themselves.
 */
struct IBus : public bus::IBus {
    const IBusConfig& getConfig(void) const override
    {
        return _config;
    }

    /*!
      @brief Probe one address at the default frequency with an unbounded acquisition wait.
      @param address Target address.
      @return Address ACK success, or the operation error.
     */
    lhal::v2::result_t<void> probe(uint16_t address);
    /*!
      @brief Probe one address using the supplied acquisition wait.
      @param address Target address.
      @param wait Bus acquisition wait.
      @param freq SCL frequency in Hz. Defaults to 100 kHz.
     */
    lhal::v2::result_t<void> probe(uint16_t address, bus::Wait wait, uint32_t freq = 100000);

    /*! @brief Largest selectable SCL stall allowance, or a known fixed timer.
        UNSUPPORTED means the effective timer cannot be determined. The
        software provider's limit depends on its current fast-clock frequency. */
    virtual result_t<bus::WaitFor> maxStallLimit() const
    {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    /*! @brief Physical transactions with limited vendor completion or SCL-stall enforcement.
        Both kinds share this counter; one transaction is counted at most once. */
    uint32_t timeoutDegradations() const
    {
        return _timeout_diagnostics->count.load(std::memory_order_relaxed);
    }

    lhal::v2::result_t<void> beginOperation(bus::OperationContext<MasterAccessConfig>& context);
    lhal::v2::result_t<void> endOperation(bus::OperationContext<MasterAccessConfig>& context);

    /*!
      @brief Core I2C transfer entry point.

      Per-call metadata travels through `TransferDesc`. Leading bytes
      (register address, ...) live in the inline `desc.prefix` /
      `desc.prefix_len` buffer, sparing callers a local array and a
      pointer hand-off.

      `src` and `dst` are nullable: `nullptr` means "no data for this
      segment" (write-only or read-only).

      Probe (empty transfer) contract: when `desc.prefix_len == 0`,
      `src == nullptr` (or `src` is already EOF), and `dst == nullptr`,
      this issues a single address+W on the wire and inspects the ACK
      bit. ACK -> `OK`; NACK -> `I2C_NO_ACK`. Every variant
      implementation MUST honor this path because `Accessor::probe`
      depends on it. An ordinary zero-length data transfer still honors
      stall_limit. The independent probe operation does not accept that setting.

      `context` is the active accessor-owned capability. The non-virtual entry
      validates its bus, owner, address, and generation before dispatching to
      the provider hook.

      `tx_len` / `rx_len` bound the caller data phases independently.

      The return value reports start/completion success for the backend.
      The Accessor waits through `waitTransfer()` and returns per-I/O totals;
      `desc.prefix` bytes are driven on the wire but not counted. The default implementation returns
      `UNSUPPORTED`; every functional variant overrides `transferBackend`.
     */
    lhal::v2::result_t<void> transfer(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                      data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len);
    [[nodiscard]] lhal::v2::result_t<bus::TransferTotals> waitTransfer(
        bus::OperationContext<MasterAccessConfig>& context);
    bool transferBusy(bus::OperationContext<MasterAccessConfig>& context);

protected:
    void recordTimeoutDegradation(bool completion_degraded, bool stall_degraded);

    // A provider with a clock-dependent limit may supply a static callback.
    // It must not reference the provider object: facades retain it across swaps.
    using StallLimitQuery = result_t<bus::WaitFor> (*)();
    virtual StallLimitQuery dynamicStallLimitQuery() const
    {
        return nullptr;
    }

    virtual lhal::v2::result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual lhal::v2::result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    /*!
      @brief Tier A (streaming) backend hook.

      The default implementation drains `src` / `dst` and drives the
      tier-B chunk protocol below in a deterministic order:
      `beginTransferBackend` -> `writeChunkBackend` x N ->
      `readChunkBackend` x 0..1 -> `endTransferBackend`. Once
      `beginTransferBackend` succeeds, `endTransferBackend` is called
      exactly once even when an intermediate step fails (the first
      error wins over the end error). Providers that can consume
      Source/Sink directly (bit-bang, remote proxy) override this hook
      and ignore the tiers below.
     */
    virtual lhal::v2::result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                     const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                     data::Sink* dst, size_t rx_len);
    /*!
      @name Tier B (chunk protocol) backend hooks.

      For byte/FIFO-grade sequential drivers. `tx_total` / `rx_total`
      are upper bounds (a Source may EOF early); the presence of a
      write phase is determined by `desc.prefix_len > 0` or the first
      `writeChunkBackend` arriving, not by `tx_total` alone. Chunk
      spans are valid only for the duration of the hook call — a
      backend that needs the bytes later must copy them. The first
      `readChunkBackend` call marks the write->read transition (the
      backend terminates the write phase per `config.use_restart`);
      a transfer with no read phase terminates in
      `endTransferBackend`. An all-empty transfer (no prefix, no
      chunks, `rx_total == 0`) is the probe path and must still put
      `ADDR|W` on the wire.

      The default implementations accumulate write chunks into a
      bus-owned staging buffer (zero-copy pass-through when a single
      chunk covers the whole payload) and call tier C exactly once.
      @{
     */
    virtual lhal::v2::result_t<void> beginTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                          const TransferDesc& desc, size_t tx_total, size_t rx_total);
    virtual lhal::v2::result_t<void> writeChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                       data::ConstDataSpan chunk);
    virtual lhal::v2::result_t<void> readChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                      data::DataSpan chunk);
    /*!
      @brief End-of-protocol hook. `aborted == true` means an intermediate
      step failed: terminate whatever wire state this backend opened (per
      the master-termination duty) but do NOT start new wire activity —
      in particular, a probe-shaped transfer that aborted before any
      chunk must not emit its `ADDR|W` here. Without the flag a tier-B
      backend cannot tell that case apart from a legitimate probe.
     */
    virtual lhal::v2::result_t<void> endTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                        bool aborted);
    /*! @} */
    /*!
      @brief Tier C (contiguous whole-buffer) backend hook.

      One call = one atomic START..STOP transaction handed over as
      contiguous spans. Phases are determined by the non-empty spans
      (all empty = probe path). By default the base merges
      `desc.prefix` and the payload into a single contiguous `tx`
      (`prefix` arrives empty); a backend that can chain multiple raw
      buffers after `ADDR|W` (e.g. multi-buffer transmit) declares
      `splitPrefixSupportedBackend() == true` and receives them
      separately, copy-free. The default returns `UNSUPPORTED`.
     */
    virtual lhal::v2::result_t<void> transferContiguousBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                               const TransferDesc& desc, data::ConstDataSpan prefix,
                                                               data::ConstDataSpan tx, data::DataSpan rx);
    /*! @brief Whether tier C accepts a split (non-merged) prefix span. Default: false. */
    virtual bool splitPrefixSupportedBackend(void) const;
    virtual lhal::v2::result_t<bus::TransferTotals> waitTransferBackend(
        bus::OperationContext<MasterAccessConfig>& context);
    virtual bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual bool supportsStreamTx(void) const
    {
        return false;
    }
    virtual lhal::v2::result_t<void> startStreamTxBackend(bus::OperationContext<MasterAccessConfig>&,
                                                          const TransferDesc&, data::Source*, size_t)
    {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    virtual lhal::v2::result_t<detail::StreamTxPollState> streamTxPollBackend(
        bus::OperationContext<MasterAccessConfig>&)
    {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    static result_t<void> beginOperationOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.beginOperationBackend(context);
    }
    static result_t<void> endOperationOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.endOperationBackend(context);
    }
    static result_t<void> transferOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context,
                                     const TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                     size_t rx_len)
    {
        return backend.transferBackend(context, desc, src, tx_len, dst, rx_len);
    }
    static result_t<bus::TransferTotals> waitTransferOn(IBus& backend,
                                                        bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.waitTransferBackend(context);
    }
    static bool transferBusyOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.transferBusyBackend(context);
    }
    static bool supportsStreamTxOn(const IBus& backend)
    {
        return backend.supportsStreamTx();
    }
    static lhal::v2::result_t<void> startStreamTxOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context,
                                                    const TransferDesc& desc, data::Source* src, size_t tx_len)
    {
        return backend.startStreamTxBackend(context, desc, src, tx_len);
    }
    static lhal::v2::result_t<detail::StreamTxPollState> streamTxPollOn(
        IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.streamTxPollBackend(context);
    }

    void rememberTermination(const bus::OperationRuntime& runtime);
    IBusConfig _config;
    bus::OperationSlot _operation_slot;

private:
    /*!
      @brief Per-transfer state shared by the tier-A/B default implementations.

      Lives on the bus (transfers are serialized under the access
      lock, so one instance suffices) and is base-internal: overriding
      backends never see it. The staging buffer's capacity persists
      across transfers so the dominant register-write path does not
      re-allocate per call; an oversized buffer is released at the end
      of the transfer that grew it.
     */
    struct TransferSeamState {
        const TransferDesc* desc = nullptr;
        size_t tx_total          = 0;
        size_t rx_total          = 0;
        bool merge_prefix        = false;
        bool executed            = false;
        bool base_staging        = false;
        bool base_chunk          = false;
        bool final_chunk_stable  = false;
        size_t write_chunks      = 0;
        size_t staged_len        = 0;
        data::ConstDataSpan held_tx{};
        bus::TransferTotals totals{};
        memory::TempBuffer stage;  // capacity persists across transfers

        void resetForTransfer(void)
        {
            desc               = nullptr;
            tx_total           = 0;
            rx_total           = 0;
            merge_prefix       = false;
            executed           = false;
            base_staging       = false;
            base_chunk         = false;
            final_chunk_stable = false;
            write_chunks       = 0;
            staged_len         = 0;
            held_tx            = data::ConstDataSpan{};
            totals             = bus::TransferTotals{};
        }
    };

    lhal::v2::result_t<void> seamStageAppend(data::ConstDataSpan span);
    lhal::v2::result_t<void> seamExecute(bus::OperationContext<MasterAccessConfig>& context, data::DataSpan rx);

    TransferSeamState _seam;

private:
    friend struct Bus;
    friend struct detail::StreamTx;
    struct TimeoutDiagnostics {
        std::atomic<uint32_t> count{0};
        std::atomic<uint32_t> warnings{0};
        std::atomic<uint32_t> reporting{0};
    };
    TimeoutDiagnostics _owned_timeout_diagnostics;
    TimeoutDiagnostics* _timeout_diagnostics = &_owned_timeout_diagnostics;

    void shareTimeoutDiagnostics(IBus& facade)
    {
        if (_timeout_diagnostics == facade._timeout_diagnostics) {
            return;
        }
        facade._timeout_diagnostics->count.fetch_add(_timeout_diagnostics->count.load(std::memory_order_relaxed),
                                                     std::memory_order_relaxed);
        const uint32_t merged_warnings = _timeout_diagnostics->warnings.load(std::memory_order_relaxed);
        auto current_warnings          = facade._timeout_diagnostics->warnings.load(std::memory_order_relaxed);
        while (!facade._timeout_diagnostics->warnings.compare_exchange_weak(
            current_warnings, current_warnings | merged_warnings, std::memory_order_relaxed,
            std::memory_order_relaxed)) {
        }
        _timeout_diagnostics = facade._timeout_diagnostics;
    }
};

namespace detail {
struct StreamTx {
    static bool supported(const IBus& bus)
    {
        return bus.supportsStreamTx();
    }
    static result_t<void> requireSupport(MasterAccessor& accessor);
    static result_t<void> start(MasterAccessor& accessor, const TransferDesc& desc, data::Source& source,
                                size_t tx_len);
    static result_t<StreamTxPollState> poll(MasterAccessor& accessor);
    static void finishTransfer(MasterAccessor& accessor);
};
}  // namespace detail

/*!
  @brief Provider behind `BusView::acquire(cfg, native::borrowed(...))` and
         `BusView::acquire(cfg, native::managed(...))`.

  Chosen by the type of the native resource alone, not by the provider that
  serves the portable `acquire(cfg)`. Every framework header enabled in the
  build specializes this template for the native types it accepts, so the
  native resources of several frameworks can be acquired in one build. A
  policy that no enabled framework accepts uses this definition and returns
  `UNSUPPORTED`.
 */
template <class Policy>
struct NativeProvider {
    /*! @brief Present only on this primary template: a policy that has it is one no framework accepts. */
    using primary_template = void;
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, Policy, bool* = nullptr)
    {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
};

/*!
  @brief Per-kind Traits for the shared facade and local backend adapter.

  Supplies the concrete I2C types, kind tag, capability, backend selector, and
  the 2-pin (SCL/SDA) projection that the kind-neutral `bus::ManagedBusFacade`
  and `bus::LocalKindAdapter` consume.
  `Bus` is forward-declared at namespace scope so `BusType` names the public
  `i2c::Bus`, not a nested type.
 */
struct Bus;  // the facade, defined just below

struct BusTraits {
    using IBus               = i2c::IBus;
    using BusHandle          = i2c::BusHandle;
    using IBusConfig         = i2c::IBusConfig;
    using LogicalBusConfig   = i2c::LogicalBusConfig;
    using MasterAccessConfig = i2c::MasterAccessConfig;
    using MasterAccessor     = i2c::MasterAccessor;
    using TransferDesc       = i2c::TransferDesc;
    using BusType            = Bus;

    static constexpr types::bus_kind_t KIND              = types::bus_kind_t::I2C;
    static constexpr types::backend_caps_t CAPS_HARDWARE = caps::HARDWARE;
    /*! @brief I2C uses the managed policy: `BusView::hardwareInUse()` forwards
               to the backend (see spec/design/bus_accessor.md §managed policy). */
    static constexpr bool MANAGED_ALLOCATION = true;

    template <class Policy>
    using NativeProvider = i2c::NativeProvider<Policy>;

    static void applyAdopt(IBusConfig& cfg, const LogicalBusConfig& logical)
    {
        cfg.pin_scl = logical.pin_scl;
        cfg.pin_sda = logical.pin_sda;
    }
    static void fillLogical(LogicalBusConfig& out, const IBusConfig& cfg)
    {
        out.pin_scl = cfg.pin_scl;
        out.pin_sda = cfg.pin_sda;
    }
    static bus::ResourceKey identityFromConfig(const IBusConfig& cfg)
    {
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_scl, cfg.pin_sda});
    }
    static bus::ResourceKey identityFromLogical(const LogicalBusConfig& req)
    {
        return bus::ResourceKey::fromPins(KIND, {req.pin_scl, req.pin_sda});
    }
    /*! @brief Wiring rule for native policies: SCL and SDA are given
               together or not at all (`-1`); a pin below `-1` is invalid. */
    static bus::NativeWiring nativeWiring(const IBusConfig& cfg)
    {
        if (bus::detail::anyPinBelowUnset({cfg.pin_scl, cfg.pin_sda})) {
            return bus::NativeWiring::Invalid;
        }
        if (cfg.pin_scl >= 0 && cfg.pin_sda >= 0) {
            return bus::NativeWiring::Pins;
        }
        if (cfg.pin_scl < 0 && cfg.pin_sda < 0) {
            return bus::NativeWiring::Omitted;
        }
        return bus::NativeWiring::Invalid;
    }
    static bool configCompatible(const IBusConfig& current, const IBusConfig& requested)
    {
        return current.pin_scl == requested.pin_scl && current.pin_sda == requested.pin_sda;
    }
    /*! @brief Pull-registration hooks: install each axis independently into a
               LocalBackend on first use (defined in the library TU; see
               `IHalBackend::ensureKindRegistered`). */
    static result_t<void> registerLocalPortable(bus::LocalBackend& backend);
    static result_t<void> registerLocalLogical(bus::LocalBackend& backend);
    static result_t<void> registerLocalSlave(bus::LocalBackend& backend);
};

/*!
  @brief Runtime facade for an I2C bus (the unsuffixed `i2c::Bus`).

  All machinery lives in `bus::ManagedBusFacade<BusTraits>`: the mutex +
  lock/unlock, the accessor binding, `getConfig`/`probe`, the swappable backend
  behind a `unique_ptr`, the query mirror, and the hot-swap seam.
  This thin derived type just fixes the public name `i2c::Bus` and the I2C
  Traits. Portable `init` selects the offered provider independently of the
  config's concrete C++ type.
 */
struct Bus : public bus::ManagedBusFacade<BusTraits> {
    [[nodiscard]] result_t<void> init(const IBusConfig& config);

    result_t<bus::WaitFor> maxStallLimit() const override
    {
        uint32_t retries = 0;
        for (;;) {
            const auto before = _stall_sequence.load(std::memory_order_acquire);
            if ((before & 1u) != 0) {
                bus::detail::backoffSnapshotReader(retries);
                continue;
            }
            const auto query  = _stall_query.load(std::memory_order_acquire);
            const auto known  = _stall_known.load(std::memory_order_acquire);
            const uint64_t us = static_cast<uint64_t>(_stall_high.load(std::memory_order_acquire)) << 32 |
                                _stall_low.load(std::memory_order_acquire);
            if (before != _stall_sequence.load(std::memory_order_acquire)) {
                bus::detail::backoffSnapshotReader(retries);
                continue;
            }
            if (query != nullptr) {
                return query();
            }
            if (!known) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
            return bus::WaitFor::us(us);
        }
    }

protected:
    void cacheKindBackendMetadata(IBus* backend) override
    {
        uint64_t us           = 0;
        bool known            = false;
        StallLimitQuery query = nullptr;
        if (backend != nullptr) {
            backend->shareTimeoutDiagnostics(*this);
            query        = backend->dynamicStallLimitQuery();
            auto maximum = backend->maxStallLimit();
            if (maximum.has_value()) {
                us    = maximum->microseconds();
                known = true;
            }
        }
        _stall_sequence.fetch_add(1, std::memory_order_release);
        _stall_query.store(query, std::memory_order_release);
        _stall_known.store(known, std::memory_order_release);
        _stall_low.store(static_cast<uint32_t>(us), std::memory_order_release);
        _stall_high.store(static_cast<uint32_t>(us >> 32), std::memory_order_release);
        _supports_stream_tx.store(backend != nullptr && supportsStreamTxOn(*backend), std::memory_order_release);
        _stall_sequence.fetch_add(1, std::memory_order_release);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return beginOperationOn(backend, context); });
    }

    result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return endOperationOn(backend, context); });
    }

    result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        return this->forwardBackend(
            [&](IBus& backend) { return transferOn(backend, context, desc, src, tx_len, dst, rx_len); });
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return waitTransferOn(backend, context); });
    }

    bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        auto* backend = this->backend();
        return backend != nullptr && transferBusyOn(*backend, context);
    }

    bool supportsStreamTx(void) const override
    {
        return _supports_stream_tx.load(std::memory_order_acquire);
    }

    lhal::v2::result_t<void> startStreamTxBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                  const TransferDesc& desc, data::Source* src, size_t tx_len) override
    {
        return this->forwardBackend(
            [&](IBus& backend) { return startStreamTxOn(backend, context, desc, src, tx_len); });
    }

    lhal::v2::result_t<detail::StreamTxPollState> streamTxPollBackend(
        bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return streamTxPollOn(backend, context); });
    }

private:
    std::atomic<uint32_t> _stall_sequence{0};
    std::atomic<uint32_t> _stall_low{0};
    std::atomic<uint32_t> _stall_high{0};
    std::atomic<bool> _stall_known{false};
    std::atomic<StallLimitQuery> _stall_query{nullptr};
    std::atomic<bool> _supports_stream_tx{false};
};

//-------------------------------------------------------------------------
// bind() is defined below the concrete IBus: at the accessor's point of
// declaration the kind IBus is still an incomplete type, so the
// derived-to-base conversion _bindBus needs is not visible yet.
inline lhal::v2::result_t<void> MasterAccessor::bind(IBus& bus)
{
    // Same refusal as the handle paths, including a handle-bound Access that
    // is still being opened (a backend begin hook re-entering this accessor).
    auto unbound = _unbindAny();
    if (!unbound.has_value()) {
        return unbound;
    }
    _bindBus(bus);
    return {};
}

/*!
  @brief I2C view delegating registry and allocation to the HAL backend.

  Shares the acquire / logical-acquire / commit / close spine with every
  other kind through `bus::BusViewCore<BusTraits>` (see bus/bus_view.hpp);
  portable and logical acquire plus commit delegate through
  `bus::IHalBackend`,
  allowing the same BusView surface to point at local or future remote
  backends.
 */
struct SlaveBusConfig;

class BusView : public bus::BusViewCore<BusTraits> {
public:
    using bus::BusViewCore<BusTraits>::BusViewCore;
    using bus::BusViewCore<BusTraits>::close;
    using bus::BusViewCore<BusTraits>::isBroken;
    using bus::BusViewCore<BusTraits>::backendName;
    using bus::BusViewCore<BusTraits>::backendKind;

    /*! @brief Acquire a registry-owned I2C slave bus handle. */
    [[nodiscard]] result_t<SlaveBusHandle> acquireSlave(const SlaveBusConfig& cfg);

    /*! @brief Close a slave bus acquired via acquireSlave(). */
    [[nodiscard]] result_t<void> close(SlaveBusHandle handle);

    /*! @brief Query whether a slave bus is quarantined as broken. */
    [[nodiscard]] result_t<bool> isBroken(SlaveBusHandle handle) const;

    /*! @brief Return the backend identifier for a slave bus handle. */
    [[nodiscard]] result_t<const char*> backendName(SlaveBusHandle handle) const;

    /*! @brief Return the backend category for a slave bus handle. */
    [[nodiscard]] result_t<types::BackendKind> backendKind(SlaveBusHandle handle) const;
};

/*! @brief Non-owning I2C bus group (same alias as the other bus kinds). */
using BusGroup = bus::BusGroup<IBus>;

}  // namespace lhal::v2::i2c

#endif
