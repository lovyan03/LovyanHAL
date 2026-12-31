// SPDX-License-Identifier: MIT
#ifndef LHAL_SPI_SPI_HPP_
#define LHAL_SPI_SPI_HPP_

#include "types.hpp"
#include "../bus/wire_codec.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/bus_view.hpp"
#include "../bus/hal_backend.hpp"
#include "../bus/managed_bus.hpp"
#include "../bus/managed_facade.hpp"
#include "../data.hpp"
#include "../data/memory.hpp"
#include "../types.hpp"

#include <atomic>
#include <memory>
#include <new>
#include <utility>

/*!
  @namespace lhal::v2::spi
  @brief SPI bus, master accessor, transfer descriptor, command/address sugars.

  ## Getting a bus (entry point)

  Buses are obtained from a `Hal` facade instance — `DefaultHal` (the local
  device) or a user-constructed remote `Hal` — never by naming a concrete
  backend type yourself. A `Hal` hands out buses once it is bound:
  `begin()` binds it to the local device, `remote::connect(hal, endpoint)`
  to a remote one; see hal_core.hpp.

  @code
  auto begun = lhal::v2::DefaultHal.begin();  // once, before the first acquire
  lhal::v2::spi::BusConfig cfg = lhal::v2::spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19);
  auto bus = lhal::v2::DefaultHal.SPI.acquire(cfg);  // result_t<BusHandle>
  if (!bus.has_value()) {
      // handle bus.error()
  }
  @endcode

  Acquiring the same wiring twice returns a handle to the same bus (identity
  acquire; see spec/design/bus_accessor.md). The bus stays open until
  `DefaultHal.SPI.close(handle)`. `BusConfig` is portable: it
  names the wiring only, and the build variant selects the concrete backend
  for it. Direct
  construction (`spi::Bus bus; bus.init(cfg);`) remains the advanced path.
 */
namespace lhal::v2::spi {

/*! @brief Opaque 8-byte handle to an SPI bus owned by the global bus registry. */
using BusHandle = bus::TypedBusHandle<types::bus_kind_t::SPI, bus::BusRole::Master>;
/*! @brief Handle type reserved for an SPI slave bus owned by the global bus registry. */
using SlaveBusHandle = bus::TypedBusHandle<types::bus_kind_t::SPI, bus::BusRole::Slave>;

namespace detail {
struct TransferCompletion;
struct DeferredTx;

class TransferProgressScope {
public:
    explicit TransferProgressScope(bool& advancing) : _advancing{advancing}, _previous{std::exchange(advancing, true)}
    {
    }
    ~TransferProgressScope()
    {
        _advancing = _previous;
    }

private:
    bool& _advancing;
    const bool _previous;
};
}  // namespace detail

/*!
  @brief Bus-level configuration for SPI.

  Covers plain SPI as well as QSPI / OSPI configurations. Every pin
  is a `gpio_number_t` (`int16_t`); the default `-1` is the invalid
  sentinel. Variants resolve a non-negative value during `init()`
  via the checked creation-domain `GPIOGroup::tryGetPin(num)` lookup (the default
  domain is `DefaultHal.Gpio`; the same
  `GPIOGroup` convention as `IBusConfig`).

  QSPI / OSPI use `pin_mosi` / `pin_miso` / `pin_d2..d7` as the data
  lines. They are kept as named fields rather than a union with an
  anonymous array because the aliasing rules around such a union
  multiply edge cases. If indexed access becomes useful, add a helper
  (`gpio_number_t dataPin(uint8_t idx) const`) instead.
 */
struct IBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_clk = -1;
    types::gpio_number_t pin_dc  = -1;  ///< Bus-wide D/C default; `MasterAccessConfig::pin_dc` overrides it per device.
    types::gpio_number_t pin_mosi = -1;  ///< data0
    types::gpio_number_t pin_miso = -1;  ///< data1
    types::gpio_number_t pin_d2   = -1;  ///< data2
    types::gpio_number_t pin_d3   = -1;  ///< data3
    types::gpio_number_t pin_d4   = -1;  ///< data4
    types::gpio_number_t pin_d5   = -1;  ///< data5
    types::gpio_number_t pin_d6   = -1;  ///< data6
    types::gpio_number_t pin_d7   = -1;  ///< data7

    constexpr IBusConfig(void) : bus::IBusConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the clock pin. */
    constexpr IBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the D/C pin. */
    constexpr IBusConfig& setPinDc(types::gpio_number_t value) &
    {
        pin_dc = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinDc(types::gpio_number_t value) &&
    {
        return std::move(setPinDc(value));
    }

    /*! @brief Set the MOSI pin. */
    constexpr IBusConfig& setPinMosi(types::gpio_number_t value) &
    {
        pin_mosi = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinMosi(types::gpio_number_t value) &&
    {
        return std::move(setPinMosi(value));
    }

    /*! @brief Set the MISO pin. */
    constexpr IBusConfig& setPinMiso(types::gpio_number_t value) &
    {
        pin_miso = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinMiso(types::gpio_number_t value) &&
    {
        return std::move(setPinMiso(value));
    }

    /*! @brief Set the D2 pin. */
    constexpr IBusConfig& setPinD2(types::gpio_number_t value) &
    {
        pin_d2 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD2(types::gpio_number_t value) &&
    {
        return std::move(setPinD2(value));
    }

    /*! @brief Set the D3 pin. */
    constexpr IBusConfig& setPinD3(types::gpio_number_t value) &
    {
        pin_d3 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD3(types::gpio_number_t value) &&
    {
        return std::move(setPinD3(value));
    }

    /*! @brief Set the D4 pin. */
    constexpr IBusConfig& setPinD4(types::gpio_number_t value) &
    {
        pin_d4 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD4(types::gpio_number_t value) &&
    {
        return std::move(setPinD4(value));
    }

    /*! @brief Set the D5 pin. */
    constexpr IBusConfig& setPinD5(types::gpio_number_t value) &
    {
        pin_d5 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD5(types::gpio_number_t value) &&
    {
        return std::move(setPinD5(value));
    }

    /*! @brief Set the D6 pin. */
    constexpr IBusConfig& setPinD6(types::gpio_number_t value) &
    {
        pin_d6 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD6(types::gpio_number_t value) &&
    {
        return std::move(setPinD6(value));
    }

    /*! @brief Set the D7 pin. */
    constexpr IBusConfig& setPinD7(types::gpio_number_t value) &
    {
        pin_d7 = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinD7(types::gpio_number_t value) &&
    {
        return std::move(setPinD7(value));
    }
};

}  // namespace lhal::v2::spi

namespace lhal::v2::bus {

template <>
struct WireCodec<spi::IBusConfig> {
    using Config                  = spi::IBusConfig;
    static constexpr size_t kSize = 6;

    static result_t<size_t> encode(data::DataSpan dst, const Config& cfg)
    {
        if (dst.data == nullptr || dst.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        wire::putI16(dst.data, cfg.pin_clk);
        wire::putI16(dst.data + 2, cfg.pin_mosi);
        wire::putI16(dst.data + 4, cfg.pin_miso);
        return kSize;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        cfg.pin_clk  = wire::getI16(src.data);
        cfg.pin_mosi = wire::getI16(src.data + 2);
        cfg.pin_miso = wire::getI16(src.data + 4);
        return {};
    }

private:
    // This tracks both wire fields and fields intentionally kept local.
    struct ConfigLayout : IBusConfig {
        decltype(Config::pin_clk) pin_clk;
        decltype(Config::pin_dc) pin_dc;
        decltype(Config::pin_mosi) pin_mosi;
        decltype(Config::pin_miso) pin_miso;
        decltype(Config::pin_d2) pin_d2;
        decltype(Config::pin_d3) pin_d3;
        decltype(Config::pin_d4) pin_d4;
        decltype(Config::pin_d5) pin_d5;
        decltype(Config::pin_d6) pin_d6;
        decltype(Config::pin_d7) pin_d7;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::spi {

/*! @brief Variant-independent portable SPI bus configuration. */
using BusConfig = IBusConfig;

/*!
  @brief Pin + intent acquire request for the logical acquire path.

  Portable acquire uses the build-selected provider. Logical acquire
  gives the wiring (CLK / MOSI / MISO, plus optional `pin_d2` / `pin_d3` for
  QSPI) plus an `AllocationIntent` (built through
  the kind helpers below, e.g. `spi::requireHardware()`) and lets the factory
  pick hardware vs software at commit time. Identity uses the 3 core pins when
  both `pin_d2` and `pin_d3` are unset (`< 0`), or 5 pins when either is set;
  the intent is not an identity field, so the same wiring with a different
  intent is still one bus.
 */
struct LogicalBusConfig {
    types::gpio_number_t pin_clk  = -1;
    types::gpio_number_t pin_mosi = -1;
    types::gpio_number_t pin_miso = -1;
    types::gpio_number_t pin_d2   = -1;  ///< Optional QSPI data2 (WP).
    types::gpio_number_t pin_d3   = -1;  ///< Optional QSPI data3 (HD).
    types::AllocationIntent intent{};    ///< Capability-based allocation request (HW/SW tier + controller).

    constexpr LogicalBusConfig()
    {
    }

    /*! @brief Set the clock pin. */
    constexpr LogicalBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the MOSI pin. */
    constexpr LogicalBusConfig& setPinMosi(types::gpio_number_t value) &
    {
        pin_mosi = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinMosi(types::gpio_number_t value) &&
    {
        return std::move(setPinMosi(value));
    }

    /*! @brief Set the MISO pin. */
    constexpr LogicalBusConfig& setPinMiso(types::gpio_number_t value) &
    {
        pin_miso = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinMiso(types::gpio_number_t value) &&
    {
        return std::move(setPinMiso(value));
    }

    /*! @brief Set the QSPI data2 pin. */
    constexpr LogicalBusConfig& setPinD2(types::gpio_number_t value) &
    {
        pin_d2 = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinD2(types::gpio_number_t value) &&
    {
        return std::move(setPinD2(value));
    }

    /*! @brief Set the QSPI data3 pin. */
    constexpr LogicalBusConfig& setPinD3(types::gpio_number_t value) &
    {
        pin_d3 = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinD3(types::gpio_number_t value) &&
    {
        return std::move(setPinD3(value));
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
  @namespace lhal::v2::spi::caps
  @brief SPI backend capability bits. Bits 0-1 are reserved across kinds;
         SPI-local capabilities start at bit 2.
 */
namespace caps {
constexpr types::backend_caps_t HARDWARE = types::backend_caps::HARDWARE;
/*! @brief Backend can receive on MOSI (`DataPath::HalfDuplexSharedMosi`). */
constexpr types::backend_caps_t MOSI_SHARED_RX = 1u << 2;
}  // namespace caps

// --- Allocation-intent helpers (shared builders, defined in bus::) -----------
// Re-export the kind-agnostic intent builders so callers write
// spi::requireHardware() etc.; the capability masks stay internal.
using bus::automatic;
using bus::preferController;
using bus::preferHardware;
using bus::requireController;
using bus::requireHardware;
using bus::software;

/*!
  @brief Require half-duplex RX on the MOSI pin (`DataPath::HalfDuplexSharedMosi`).

  Composes with the ordinary allocation helpers. For example,
  `requireMosiSharedRx(preferHardware())` prefers a capable hardware
  controller and falls back to software, while
  `requireMosiSharedRx(requireHardware())` forbids that fallback.

  This requirement must be declared when the bus is acquired. Discovering it
  from an accessor after `commitBuses(lhal::v2::bus::WaitForever{})` would be too late to choose a backend
  without replaying a transfer that may already have changed the wire.
 */
constexpr types::AllocationIntent requireMosiSharedRx(types::AllocationIntent intent = {})
{
    intent.require |= caps::MOSI_SHARED_RX;
    return intent;
}

/*!
  @brief Data path of an SPI transfer: which lines carry TX and RX, and whether
         they run at the same time.

  The receive line is part of the device contract, not inferred from the bus
  wiring: a bus without MISO does not silently turn `HalfDuplex` into a
  MOSI-shared receive. Name `HalfDuplexSharedMosi` explicitly for a device that
  answers on its data-in line.
 */
enum class DataPath : uint8_t {
    FullDuplex           = 0,  ///< MOSI TX + MISO RX simultaneously (Single lane only).
    HalfDuplex           = 1,  ///< Sequential TX then RX (MISO for Single, shared lanes for Dual/Quad/Octal).
    HalfDuplexSharedMosi = 2,  ///< Half-duplex with bidirectional RX on MOSI (ESP-IDF SPI_DEVICE_3WIRE; Single only).
};

/*!
  @brief How the device separates command bytes from data bytes.

  Only `Pin` drives a D/C line. `None` and `Bit` leave both the accessor and
  the bus-default `pin_dc` untouched, so a device without D/C cannot disturb
  the D/C level of a display sharing the bus.
 */
enum class DcMode : uint8_t {
    None = 0,  ///< No D/C signaling; never drives bus-default pin_dc.
    Pin  = 1,  ///< Dedicated D/C pin (accessor pin_dc overrides bus pin_dc).
    Bit  = 2,  ///< In-band 9th D/C bit (Single lane only).
};

/*! @brief Number of data lines one phase uses per clock. */
enum class LaneWidth : uint8_t {
    Single = 0,  ///< 1 bit/clk (SDR).
    Dual   = 1,  ///< 2 bit/clk (SDR, HalfDuplex only).
    Quad   = 2,  ///< 4 bit/clk (SDR, HalfDuplex only).
    Octal  = 3,  ///< 8 bit/clk (SDR, HalfDuplex only).
};

/*!
  @brief Lane width of each transfer phase.

  Flash-style command sets mix widths per phase (for example 1-1-4 or 1-4-4),
  so the three phases are independent. The set travels as one unit: a
  `TransferDesc` either inherits all three or overrides all three.
 */
struct PhaseWidths {
    LaneWidth command = LaneWidth::Single;
    LaneWidth address = LaneWidth::Single;
    LaneWidth data    = LaneWidth::Single;

    constexpr bool operator==(const PhaseWidths& o) const
    {
        return command == o.command && address == o.address && data == o.data;
    }
    constexpr bool operator!=(const PhaseWidths& o) const
    {
        return !(*this == o);
    }
    constexpr bool allSingle() const
    {
        return command == LaneWidth::Single && address == LaneWidth::Single && data == LaneWidth::Single;
    }
};

namespace detail {

constexpr bool validLaneWidths(const PhaseWidths& widths)
{
    return widths.command <= LaneWidth::Octal && widths.address <= LaneWidth::Octal && widths.data <= LaneWidth::Octal;
}

/*!
  @brief Structural check of the data-path axes.

  Rejects values outside each enum and combinations no backend could honor:
  multi-lane phases need the sequential multi-line `HalfDuplex` path, and the
  in-band D/C bit is a single-lane framing. Missing wires and unimplemented
  shapes are a backend's `UNSUPPORTED`, not a structural error.
 */
constexpr bool validDataShape(DataPath data_path, DcMode dc_mode, const PhaseWidths& widths)
{
    if (data_path > DataPath::HalfDuplexSharedMosi || dc_mode > DcMode::Bit || !validLaneWidths(widths)) {
        return false;
    }
    return widths.allSingle() || (data_path == DataPath::HalfDuplex && dc_mode != DcMode::Bit);
}

}  // namespace detail

/*!
  @brief Accessor-level configuration for an SPI master target.
 */
struct MasterAccessConfig : public bus::IWaitAccessConfig {
    /*!
      @brief Chip-select pin driven around each access.

      With the default `-1` no CS pin is driven and transfers still succeed,
      so the device receives no select edge from the HAL. Leave it at `-1`
      only when CS is wired externally (tied active, or driven by other
      hardware).
     */
    types::gpio_number_t pin_cs = -1;
    /*!
      @brief Per-device D/C pin override, used only with `DcMode::Pin`.

      `-1` (the default) falls back to the bus-level `pin_dc` — the
      common single-display wiring. Set a non-negative pin to give this
      device its own D/C line, so two display-class devices with
      different D/C wiring can share one bus. Other `dc_mode` values
      ignore both pins.
     */
    types::gpio_number_t pin_dc = -1;
    uint32_t freq               = 1000000;               ///< Bus clock frequency in Hz. Default 1 MHz.
    DataPath data_path          = DataPath::FullDuplex;  ///< TX/RX line usage.
    DcMode dc_mode              = DcMode::None;          ///< D/C signaling; only `Pin` drives a D/C line.
    PhaseWidths line_widths{};                           ///< Lane width of each phase; all Single by default.
    // Keep the full enum values so the access boundary can reject invalid casts.
    Mode spi_mode              = Mode::Mode0;         ///< Clock polarity and phase.
    BitOrder bit_order         = BitOrder::MsbFirst;  ///< Bit transmission order.
    uint8_t command_bits       = 0;                   ///< Command-phase length in bits.
    uint8_t address_bits       = 0;                   ///< Address-phase length in bits.
    uint8_t read_dummy_cycles  = 0;                   ///< Dummy cycles inserted before the read data phase.
    uint8_t write_dummy_cycles = 0;                   ///< Dummy cycles inserted before the write data phase.

    constexpr MasterAccessConfig() : bus::IWaitAccessConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the bus or channel acquisition wait.

        On ESP-IDF a bounded wait also means the Access does not hold the
        host against devices that do not go through the HAL: their
        transmissions may land between ours while CS is low. Keep the
        default (unbounded) when the host is shared with such drivers. */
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

    /*! @brief Set the chip-select pin. `-1` drives no CS pin; see `pin_cs`. */
    constexpr MasterAccessConfig& setPinCs(types::gpio_number_t value) &
    {
        pin_cs = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setPinCs(types::gpio_number_t value) &&
    {
        return std::move(setPinCs(value));
    }

    /*! @brief Set the D/C pin. */
    constexpr MasterAccessConfig& setPinDc(types::gpio_number_t value) &
    {
        pin_dc = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setPinDc(types::gpio_number_t value) &&
    {
        return std::move(setPinDc(value));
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

    /*! @brief Set the TX/RX data path. */
    constexpr MasterAccessConfig& setDataPath(DataPath value) &
    {
        data_path = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setDataPath(DataPath value) &&
    {
        return std::move(setDataPath(value));
    }

    /*! @brief Set how D/C is signaled. */
    constexpr MasterAccessConfig& setDcMode(DcMode value) &
    {
        dc_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setDcMode(DcMode value) &&
    {
        return std::move(setDcMode(value));
    }

    /*! @brief Set the lane width of every phase. */
    constexpr MasterAccessConfig& setLineWidths(PhaseWidths value) &
    {
        line_widths = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setLineWidths(PhaseWidths value) &&
    {
        return std::move(setLineWidths(value));
    }

    /*! @brief Set the command, address and data lane widths. */
    constexpr MasterAccessConfig& setLineWidths(LaneWidth command, LaneWidth address, LaneWidth data) &
    {
        line_widths = PhaseWidths{command, address, data};
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setLineWidths(LaneWidth command, LaneWidth address, LaneWidth data) &&
    {
        return std::move(setLineWidths(command, address, data));
    }

    /*! @brief Set the SPI clock polarity and phase mode. */
    constexpr MasterAccessConfig& setSpiMode(Mode value) &
    {
        spi_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setSpiMode(Mode value) &&
    {
        return std::move(setSpiMode(value));
    }

    /*! @brief Set the SPI bit transmission order. */
    constexpr MasterAccessConfig& setBitOrder(BitOrder value) &
    {
        bit_order = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setBitOrder(BitOrder value) &&
    {
        return std::move(setBitOrder(value));
    }

    /*! @brief Set the command phase width in bits. */
    constexpr MasterAccessConfig& setCommandBits(uint8_t value) &
    {
        command_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setCommandBits(uint8_t value) &&
    {
        return std::move(setCommandBits(value));
    }

    /*! @brief Set the address phase width in bits. */
    constexpr MasterAccessConfig& setAddressBits(uint8_t value) &
    {
        address_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setAddressBits(uint8_t value) &&
    {
        return std::move(setAddressBits(value));
    }

    /*! @brief Set the number of dummy cycles before read data. */
    constexpr MasterAccessConfig& setReadDummyCycles(uint8_t value) &
    {
        read_dummy_cycles = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setReadDummyCycles(uint8_t value) &&
    {
        return std::move(setReadDummyCycles(value));
    }

    /*! @brief Set the number of dummy cycles before write data. */
    constexpr MasterAccessConfig& setWriteDummyCycles(uint8_t value) &
    {
        write_dummy_cycles = value;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setWriteDummyCycles(uint8_t value) &&
    {
        return std::move(setWriteDummyCycles(value));
    }

    /*!
      @name Display-style setup presets.
      @code
      auto cfg = spi::AccessConfig{}
          .setupWithPinDc(PIN_DC)
          .setPinCs(PIN_CS)
          .setFreq(40000000);
      @endcode
      @{
     */
    /*! @brief D/C on a dedicated pin (datasheet: 4-wire / 4-line serial).
               Sets the per-device D/C pin, `DcMode::Pin`, the half-duplex
               data path and the 8-bit command phase `writeCommand` expects.
               Receive stays on MISO; add
               `.setDataPath(DataPath::HalfDuplexSharedMosi)` for a panel
               that answers on its data-in line. */
    constexpr MasterAccessConfig& setupWithPinDc(types::gpio_number_t pin_dc_) &
    {
        pin_dc       = pin_dc_;
        dc_mode      = DcMode::Pin;
        data_path    = DataPath::HalfDuplex;
        command_bits = 8;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setupWithPinDc(types::gpio_number_t pin_dc_) &&
    {
        return std::move(setupWithPinDc(pin_dc_));
    }
    /*! @brief D/C as the 9th in-band bit (datasheet: 3-wire / 3-line
               serial). No D/C pin is driven, including the bus default. */
    constexpr MasterAccessConfig& setupWithDcBit(void) &
    {
        pin_dc       = -1;
        dc_mode      = DcMode::Bit;
        data_path    = DataPath::HalfDuplex;
        command_bits = 8;
        return *this;
    }

    /*! @overload */
    constexpr MasterAccessConfig setupWithDcBit(void) &&
    {
        return std::move(setupWithDcBit());
    }
    /*! @} */
};

namespace detail {

/*! @brief Structural check of every enumerated access setting. */
constexpr bool validAccessConfig(const MasterAccessConfig& cfg)
{
    return validModeAndBitOrder(cfg.spi_mode, cfg.bit_order) &&
           validDataShape(cfg.data_path, cfg.dc_mode, cfg.line_widths);
}

}  // namespace detail

}  // namespace lhal::v2::spi

namespace lhal::v2::bus {

template <>
struct WireCodec<spi::MasterAccessConfig> {
    using Config                  = spi::MasterAccessConfig;
    static constexpr size_t kSize = 14;

    // The destination must have room for kSize bytes.
    static void encode(uint8_t* dst, const Config& cfg)
    {
        wire::putU16(dst + 0, static_cast<uint16_t>(cfg.pin_cs));
        wire::putU16(dst + 2, static_cast<uint16_t>(cfg.pin_dc));
        wire::putU32(dst + 4, cfg.freq);
        // dst[8]: command/address/data lane widths and D/C mode, 2 bits each.
        dst[8] = static_cast<uint8_t>((static_cast<uint8_t>(cfg.line_widths.command) & 0x03) |
                                      ((static_cast<uint8_t>(cfg.line_widths.address) & 0x03) << 2) |
                                      ((static_cast<uint8_t>(cfg.line_widths.data) & 0x03) << 4) |
                                      ((static_cast<uint8_t>(cfg.dc_mode) & 0x03) << 6));
        // dst[9]: SPI mode (bits 0-1), LSB-first (bit 2), data path (bits 3-4).
        dst[9]  = static_cast<uint8_t>((static_cast<uint8_t>(cfg.spi_mode) & 0x03) |
                                       (cfg.bit_order == spi::BitOrder::LsbFirst ? 0x04 : 0x00) |
                                       ((static_cast<uint8_t>(cfg.data_path) & 0x03) << 3));
        dst[10] = cfg.command_bits;
        dst[11] = cfg.address_bits;
        dst[12] = cfg.read_dummy_cycles;
        dst[13] = cfg.write_dummy_cycles;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        decodePrefix(src, cfg);
        return {};
    }

    // BusConfigure historically applies only the fields present in a short payload.
    static void decodePrefix(data::ConstDataSpan src, Config& cfg)
    {
        wire::FieldReader r{src};
        uint8_t shape_bits = 0;
        uint8_t mode_bits  = 0;
        // pin_cs/pin_dc default to the registered (server-side) values: the remote
        // SPI proxy sends -1 because it does not know the device's physical wiring
        // (spec/design/remote.md §SPI — CS is realized server-side). A host that
        // sets them explicitly (>= 0) still overrides.
        int16_t pin_cs = -1;
        if (!r.i16(pin_cs)) {
            return;
        }
        if (pin_cs >= 0) {
            cfg.pin_cs = static_cast<types::gpio_number_t>(pin_cs);
        }
        int16_t pin_dc = -1;
        if (!r.i16(pin_dc)) {
            return;
        }
        if (pin_dc >= 0) {
            cfg.pin_dc = static_cast<types::gpio_number_t>(pin_dc);
        }
        if (!r.u32(cfg.freq) || !r.u8(shape_bits)) {
            return;
        }
        // Every 2-bit LaneWidth value is defined (Octal == 3). A 2-bit DcMode
        // or DataPath can still carry the undefined value 3; the receiving
        // accessor's structural check rejects it.
        cfg.line_widths.command = static_cast<spi::LaneWidth>(shape_bits & 0x03);
        cfg.line_widths.address = static_cast<spi::LaneWidth>((shape_bits >> 2) & 0x03);
        cfg.line_widths.data    = static_cast<spi::LaneWidth>((shape_bits >> 4) & 0x03);
        cfg.dc_mode             = static_cast<spi::DcMode>((shape_bits >> 6) & 0x03);
        // A prefix that ends after the shape byte still applies the shape
        // (and the pins before it), like every other field present.
        if (!r.u8(mode_bits)) {
            return;
        }
        cfg.spi_mode  = static_cast<spi::Mode>(mode_bits & 0x03);
        cfg.bit_order = (mode_bits & 0x04) ? spi::BitOrder::LsbFirst : spi::BitOrder::MsbFirst;
        cfg.data_path = static_cast<spi::DataPath>((mode_bits >> 3) & 0x03);
        if (!r.u8(cfg.command_bits) || !r.u8(cfg.address_bits)) {
            return;
        }
        if (!r.u8(cfg.read_dummy_cycles)) {
            return;
        }
        (void)r.u8(cfg.write_dummy_cycles);
    }

private:
    // Revisit this codec if the config grows. This mirrors the current ABI
    // with the target's member types and alignment, including local base state.
    struct ConfigLayout : IWaitAccessConfig {
        decltype(Config::pin_cs) pin_cs;
        decltype(Config::pin_dc) pin_dc;
        decltype(Config::freq) freq;
        decltype(Config::data_path) data_path;
        decltype(Config::dc_mode) dc_mode;
        decltype(Config::line_widths) line_widths;
        decltype(Config::spi_mode) spi_mode;
        decltype(Config::bit_order) bit_order;
        decltype(Config::command_bits) command_bits;
        decltype(Config::address_bits) address_bits;
        decltype(Config::read_dummy_cycles) read_dummy_cycles;
        decltype(Config::write_dummy_cycles) write_dummy_cycles;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::spi {

/*!
  @brief Primary short name for the master access config.

  Master is the overwhelmingly common role, so it owns the short name;
  spell out `MasterAccessConfig` only where the contrast with a slave
  configuration matters.
 */
using AccessConfig = MasterAccessConfig;

/*!
  @brief Per-call SPI transfer descriptor.

  Inherits the empty `bus::ITransferDesc` marker and adds SPI-specific
  per-call directives: D/C pin levels, command / address phases, and
  dummy clock counts. Concrete variants decide which directives they
  can honor, but software SPI already consumes this full vocabulary.

  Portability of `dummy_cycles`: it counts clocks (bits), not bytes.
  Bit-granular paths honor any value: software bit-bang, ESP-IDF
  `SPI_TRANS_VARIABLE_DUMMY`, and the Arduino variant on ESP32 (which
  clocks the remainder via `SPIClass::transferBits`). Stock byte-oriented
  Arduino `SPIClass` (non-ESP32) only honors multiples of 8 and rejects
  the remainder with `INVALID_ARGUMENT`. Specify multiples of 8 to stay
  portable across every backend.
 */
struct TransferDesc : public bus::ITransferDesc {
    bool dc_level_valid     = false;
    bool dc_level           = true;
    uint32_t command        = 0;
    uint32_t address        = 0;
    uint8_t command_bytes   = 0;
    uint8_t address_bytes   = 0;
    uint8_t dummy_cycles    = 0;  ///< Dummy clocks (bits) before data; see portability note above.
    int8_t command_dc_level = -1;
    int8_t address_dc_level = -1;
    int8_t data_dc_level    = -1;
    /*!
      @brief Replace the accessor's `line_widths` for this call only.

      `false` (the default) inherits `MasterAccessConfig::line_widths` as a
      whole. There is no per-phase inherit: a phase set is overridden as one
      unit so the effective shape is always a set the caller wrote down.
     */
    bool override_line_widths = false;
    PhaseWidths line_widths{};  ///< Used only when `override_line_widths` is true.

    /*! @brief Override all three phase widths for this call. */
    constexpr TransferDesc& setLineWidths(PhaseWidths value) &
    {
        override_line_widths = true;
        line_widths          = value;
        return *this;
    }

    /*! @overload */
    constexpr TransferDesc setLineWidths(PhaseWidths value) &&
    {
        return std::move(setLineWidths(value));
    }

    /*! @overload */
    constexpr TransferDesc& setLineWidths(LaneWidth command_width, LaneWidth address_width, LaneWidth data_width) &
    {
        override_line_widths = true;
        line_widths          = PhaseWidths{command_width, address_width, data_width};
        return *this;
    }

    /*! @overload */
    constexpr TransferDesc setLineWidths(LaneWidth command_width, LaneWidth address_width, LaneWidth data_width) &&
    {
        return std::move(setLineWidths(command_width, address_width, data_width));
    }
};

namespace detail {

/*! @brief Phase widths a transfer actually uses after the per-call override. */
constexpr PhaseWidths effectiveLineWidths(const MasterAccessConfig& cfg, const TransferDesc& desc)
{
    return desc.override_line_widths ? desc.line_widths : cfg.line_widths;
}

/*! @brief Structural check of a transfer against its accessor configuration. */
constexpr bool validTransferShape(const MasterAccessConfig& cfg, const TransferDesc& desc)
{
    return validDataShape(cfg.data_path, cfg.dc_mode, effectiveLineWidths(cfg, desc));
}

/*!
  @brief Shapes that a backend without multi-lane support must reject.

  Multi-lane phases and the in-band D/C bit are valid shapes; a backend that
  does not drive them must fail with `UNSUPPORTED` before any clock.
 */
constexpr bool unimplementedTransferShape(const MasterAccessConfig& cfg, const TransferDesc& desc)
{
    return cfg.dc_mode == DcMode::Bit || !effectiveLineWidths(cfg, desc).allSingle();
}

/*!
  @brief Resolve the D/C pin a transfer drives.

  Returns `-1` unless the accessor selected `DcMode::Pin`; with `Pin`, a
  non-negative accessor `pin_dc` beats the bus default.
 */
constexpr types::gpio_number_t resolveDcPin(const MasterAccessConfig& cfg, types::gpio_number_t bus_pin_dc)
{
    if (cfg.dc_mode != DcMode::Pin) {
        return -1;
    }
    return cfg.pin_dc >= 0 ? cfg.pin_dc : bus_pin_dc;
}

struct MasterAccessorTestAccess;

}  // namespace detail

struct IBus;

/*!
  @brief Master-side accessor for an SPI bus.

  Holds per-target configuration (CS pin, frequency, mode, dummy
  cycles), maps `beginAccess` / `endAccess` to the physical CS scope,
  and exposes the `write` / `read` / `writeCommand*` / `read*` sugars
  that all funnel into a single `transfer` call.
 */
struct MasterAccessor : public bus::IAccessor {
    MasterAccessor(IBus& bus, const MasterAccessConfig& access_config);

    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: the accessor
      shares ownership so the bus outlives it. `DefaultHal.SPI.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
      Kind-typed (`spi::IBus`) so a non-SPI bus is a compile error.
     */
    MasterAccessor(std::shared_ptr<IBus> bus, const MasterAccessConfig& access_config);

    /*!
      @brief Construct an accessor bound to a registry-owned bus through its handle.

      Same contract as the I2C accessor: only the handle is kept, and every
      Access enters the registry's lifetime gate, so after the bus is closed
      `beginAccess()` returns `CLOSED`, and so does every one-shot sugar that
      passes its own argument and command checks and reaches the Access open.
      The CS pin is set to its idle level if the bus is still open.
     */
    MasterAccessor(const BusHandle& bus, const MasterAccessConfig& access_config);

    /*! @brief Ends an Access still open on a handle-bound accessor (see the I2C accessor). */
    ~MasterAccessor() override;

    /*!
      @name Unbound construction + typed bind.

      Same contract as the I2C accessor: the unbound gate sits on the
      Access opener (`beginAccess`).
      @{
     */
    MasterAccessor(void)
        : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<MasterAccessConfig>())}
    {
        updateConfigCache();
    }
    explicit MasterAccessor(const MasterAccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
        updateConfigCache();
    }
    /*! @brief Bind (or rebind) to an SPI bus; rejected while a window is open. */
    [[nodiscard]] lhal::v2::result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) to a registry-owned bus through its handle.

      `INVALID_ARGUMENT` for an invalid handle, `INVALID_STATE` while a window
      is open. A closed bus is reported as `CLOSED` at the next Access.
     */
    [[nodiscard]] lhal::v2::result_t<void> bind(const BusHandle& bus);
    /*! @brief Drop the binding (handle or reference); `INVALID_STATE` while a window is open. */
    [[nodiscard]] lhal::v2::result_t<void> unbind(void);
    /*! @brief The bound handle, or an invalid handle when bound by reference or unbound. */
    BusHandle handle(void) const
    {
        return BusHandle{_handle};
    }
    /*! @} */

    const MasterAccessConfig& getConfig(void) const override
    {
        return _context.config;
    }
    /*! @brief Return the underlying bus as `IBus&` (kind fixed at ctor). */
    IBus& getBus(void) const;

    /*!
      @brief Replace the per-target configuration.

      Fails with `INVALID_STATE` while an Access
      window is open — swapping the config mid-transfer would leave
      the active Access undefined (same contract as the I2C
      accessor).
     */
    [[nodiscard]] lhal::v2::result_t<void> setConfig(const MasterAccessConfig& cfg);

    /*!
      @brief Transfer one I/O within an open Access.
      @see The Source/Sink overload for completion and buffer lifetime.
     */
    [[nodiscard]] lhal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc,
                                                                   data::ConstDataSpan src_bytes,
                                                                   data::DataSpan dst_bytes);
    /*!
      @brief Source/Sink overload for streaming callers.
      @param tx_len  Caller TX bytes requested from `src`.
      @param rx_len  Caller RX bytes requested into `dst`.

      Call within an active Access. An asynchronous TX-only transfer returns
      its accepted length before completion. Keep the TX buffer alive and
      unchanged, and keep the Source and any backing storage alive until the
      transfer is joined (the next `transfer()`, `transferBusy()` returning
      `false`, or `endAccess()`). If the join succeeds, the Source and buffer
      are no longer referenced; if the join returns an error, keep the buffer
      alive until `endAccess()` returns without error (or do not free it if
      that cannot be ensured). When joining via `transferBusy()`, check
      `getLastTransferStatus()` (`Aborted`) or the next operation's return
      status to detect a join error. Transfers with RX wait and return the
      actual totals. A synchronous backend returns completed totals
      immediately. A helper that opens a temporary Access waits for completion
      before returning.

      Call `transfer`, `transferBusy()` and `endAccess()` from task context
      with interrupts enabled.

      From a Source or Sink callback on this accessor, `transfer`, the
      convenience methods and `endAccess()` return `BUSY`. A convenience
      method that rejects its own arguments returns that error first.
      `transferBusy()` returns true.
     */
    [[nodiscard]] lhal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::Source* src,
                                                                   size_t tx_len, data::Sink* dst, size_t rx_len);
    [[nodiscard]] lhal::v2::result_t<bus::TransferTotals> transfer(const TransferDesc& desc, data::Source* src,
                                                                   data::Sink* dst, size_t len)
    {
        return transfer(desc, src, src != nullptr ? len : 0, dst, dst != nullptr ? len : 0);
    }
    /*!
      @name Access lifecycle (bus ownership + configuration + CS scope).
      @{
     */
    [[nodiscard]] lhal::v2::result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    friend struct detail::TransferCompletion;
    friend struct detail::DeferredTx;
    friend struct detail::MasterAccessorTestAccess;
    result_t<void> beginAccessInternal(bus::Wait wait, bool deferred_tx);
    bus::EndResult endAccessInternal();
    // Drives CS to its idle level through a brief registry gate entry when
    // handle-bound and outside an Access; a closed bus is skipped.
    void initIdlePinThroughHandle(void);
    result_t<bus::TransferTotals> finishTransfer();
    result_t<void> finishPendingTransfer();
    // startTransfer() for a caller that has already joined the pending transfer.
    result_t<bus::TransferTotals> startJoinedTransfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                      data::Sink* dst, size_t rx_len);
    void updateConfigCache();
    bool _completion_error_pending = false;
    bool _advancing_transfer       = false;
    bool _config_valid             = false;
    uint8_t _command_bytes         = 0;
    uint8_t _address_bytes         = 0;

public:
    /*! @brief Advance outstanding TX and update its status when complete.
        Source/Sink callbacks can run and may block. Check the transfer status
        after this returns false. A completion error observed here is returned
        once by the next transfer or `endAccess()`, whichever is called first. */
    bool transferBusy(void);
    [[nodiscard]] lhal::v2::result_t<bus::TransferStatus> getLastTransferStatus(void) const;
    /*! @} */

    /*!
      @name Plain write / read sugars (span, Source/Sink, raw pointer).
      A pending write returns the accepted length. Keep TX buffers and Sources
      alive until the transfer is joined without error; if a join fails, keep
      the buffer alive until `endAccess()` returns without error (or do not
      free it). See `transfer()` for completion and lifetime.
      @{
     */
    lhal::v2::result_t<size_t> write(data::ConstDataSpan src_bytes);
    lhal::v2::result_t<size_t> write(data::Source& src, size_t len);
    [[nodiscard]] lhal::v2::result_t<size_t> read(data::DataSpan dst_bytes);
    [[nodiscard]] lhal::v2::result_t<size_t> read(data::Sink& dst, size_t len);
    lhal::v2::result_t<size_t> write(const uint8_t* src, size_t len);
    [[nodiscard]] lhal::v2::result_t<size_t> read(uint8_t* dst, size_t len);
    /*! @} */

    /*!
      @name Command / address sugars for display-like SPI peripherals.
      TX follows the accepted-count and buffer lifetime rules of `transfer()`.
      @{
     */
    lhal::v2::result_t<size_t> writeCommand(data::ConstDataSpan src_bytes);
    lhal::v2::result_t<size_t> writeCommand(uint32_t command);
    lhal::v2::result_t<size_t> writeCommandAddress(uint32_t command, uint32_t address);
    lhal::v2::result_t<size_t> writeCommandData(data::ConstDataSpan src_bytes);
    lhal::v2::result_t<size_t> writeCommandData(uint32_t command, data::ConstDataSpan src_bytes);
    lhal::v2::result_t<size_t> writeCommandData(uint32_t command, data::Source& src, size_t len);
    lhal::v2::result_t<size_t> writeCommandAddressData(uint32_t command, uint32_t address,
                                                       data::ConstDataSpan src_bytes);
    lhal::v2::result_t<size_t> writeCommandAddressData(uint32_t command, uint32_t address, data::Source& src,
                                                       size_t len);
    [[nodiscard]] lhal::v2::result_t<size_t> readCommandData(uint32_t command, data::DataSpan dst_bytes);
    [[nodiscard]] lhal::v2::result_t<size_t> readCommandData(uint32_t command, data::Sink& dst, size_t len);
    [[nodiscard]] lhal::v2::result_t<size_t> readCommandAddressData(uint32_t command, uint32_t address,
                                                                    data::DataSpan dst_bytes);
    [[nodiscard]] lhal::v2::result_t<size_t> readCommandAddressData(uint32_t command, uint32_t address, data::Sink& dst,
                                                                    size_t len);
    /*! @brief Drive `count` dummy clock cycles (`count` <= 255,
               larger values fail with `INVALID_ARGUMENT`). */
    lhal::v2::result_t<size_t> sendDummyClock(size_t count);
    /*! @} */

protected:
    lhal::v2::result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                                         data::DataSpan dst_bytes);
    lhal::v2::result_t<bus::TransferTotals> transferSync(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                         data::Sink* dst, size_t rx_len);
    lhal::v2::result_t<bus::TransferTotals> startTransfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                          data::Sink* dst, size_t rx_len);
    const bus::OperationContext<MasterAccessConfig>& operationContext(void) const
    {
        return _context;
    }

    bus::TransferStatus _last_transfer_status;
    data::MemorySource _span_src;
    uint32_t _next_transfer_id = 0;

private:
    // Kept private so derived accessors cannot write _context.config outside
    // construction and setConfig() (and backends are contracted to treat
    // context.config as read-only), keeping precomputed fields in sync.
    bus::OperationContext<MasterAccessConfig> _context;
};

namespace detail {
// Inline bytecode holds frame-backed spans until this internal join returns.
struct TransferCompletion {
    static result_t<bus::TransferTotals> transfer(MasterAccessor& accessor, const TransferDesc& desc,
                                                  data::ConstDataSpan src, data::DataSpan dst)
    {
        auto started = accessor.transfer(desc, src, dst);
        if (started.has_value() && accessor._last_transfer_status.completion == bus::CompletionLevel::Accepted) {
            return accessor.finishTransfer();
        }
        return started;
    }
};
}  // namespace detail

//-------------------------------------------------------------------------

/*!
  @brief Concrete SPI bus base.

  Signature is aligned with `IBus` so accessor sugars converge here. Public
  entries validate the Context and concrete variants implement exactly ONE
  of the two protected backend tiers (see spec/design/spi.md §backend 実装
  seam): tier A `transferBackend` (streaming Source/Sink, the natural home
  for async DMA and remote proxies) or the tier-B chunk hooks
  (`beginTransferBackend` / `transferChunkBackend` / `endTransferBackend`,
  for synchronous vendor APIs). The tier-A default drains Source/Sink as
  paired chunks and drives tier B; tier B is the lowest tier and has no
  functional default (`beginTransferBackend` rejects with `UNSUPPORTED`
  before any Source byte is consumed).
 */
struct IBus : public bus::IBus {
    const IBusConfig& getConfig(void) const override
    {
        return _config;
    }
    /*! @brief Whether CS idle-high pre-init belongs to this host's local GPIO. */
    virtual bool managesLocalCsPin(void) const
    {
        return true;
    }

    lhal::v2::result_t<void> beginOperation(bus::OperationContext<MasterAccessConfig>& context);
    lhal::v2::result_t<void> endOperation(bus::OperationContext<MasterAccessConfig>& context);
    /*!
      @brief Core SPI transfer entry point.

      The bus reports whether the transfer was accepted or started. The Accessor
      collects per-I/O totals through `waitTransfer()`. The totals count data
      bytes only.

      Read-family accessor sugars (`read` / `readCommandData` /
      `readCommandAddressData`) surface this received count. Write-family
      sugars (`write` / `writeCommand*` / `writeCommandAddressData*`)
      return the accepted data count for an asynchronous TX inside an open
      Access. A completed operation returns the actual count. A Source that
      reaches EOF early can complete with a short count, and a stalled Source
      fails with `BUFFER_UNDERFLOW`.

      `src` / `dst` are nullable (`nullptr` = no data for that direction).
      `tx_len` / `rx_len` bound the caller data phases independently.
      A bus that implements neither backend tier reports `UNSUPPORTED`
      (surfaced by the tier-B `beginTransferBackend` default before any
      Source byte is consumed).
     */
    lhal::v2::result_t<void> transfer(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                      data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len);
    [[nodiscard]] lhal::v2::result_t<bus::TransferTotals> waitTransfer(
        bus::OperationContext<MasterAccessConfig>& context);
    bool transferBusy(bus::OperationContext<MasterAccessConfig>& context);

protected:
    // Backend hooks receive a mutable OperationContext for runtime state, but
    // must treat context.config as read-only: MasterAccessor caches derived
    // properties of _context.config across construction and setConfig().
    virtual lhal::v2::result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual lhal::v2::result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context);
    virtual bool supportsDeferredTx() const
    {
        return false;
    }
    /*!
      @brief Tier A (streaming) backend hook.

      The default implementation drains `src` / `dst` as PAIRED chunks
      and drives the tier-B protocol below in a deterministic order:
      `beginTransferBackend` -> `transferChunkBackend` x N ->
      `endTransferBackend`. Once `beginTransferBackend` succeeds,
      `endTransferBackend` is called exactly once even when an
      intermediate step fails (the first error wins over the end error),
      and the base records the TX/RX totals that the
      `waitTransferBackend` default returns. Providers that consume
      Source/Sink directly or complete asynchronously (ESP-IDF DMA,
      remote proxy) override this hook — and then own
      `waitTransferBackend` / `transferBusyBackend` for the join.
     */
    virtual lhal::v2::result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                     const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                     data::Sink* dst, size_t rx_len);
    /*!
      @name Tier B (paired chunk protocol) backend hooks.

      For synchronous vendor APIs (byte/FIFO/whole-buffer alike: CS is
      held by the Access, so repeated vendor calls stay one wire
      transfer). `tx_total` / `rx_total` are upper bounds (a Source may
      EOF early; a Sink lend may truncate the read). The meta phases
      encoded by `desc` (command / address / dummy cycles, D/C
      transitions) are driven in `beginTransferBackend`; begin -> end
      runs even when no data chunk follows (`sendDummyClock` and other
      data-less transfers still emit their meta phases). Each
      `transferChunkBackend` call is synchronous-complete: full-duplex
      overlap arrives as equal-length span pairs, the `tx_len != rx_len`
      remainder as single-sided chunks (the other span empty). Chunk
      spans are valid only for the duration of the hook call — a backend
      that needs the bytes later must copy them.

      `beginTransferBackend` has no functional default: it rejects with
      `UNSUPPORTED` before the tier-A default consumes any Source byte,
      so a bus implementing neither tier degrades to the pre-seam
      `UNSUPPORTED` shape. On `endTransferBackend(aborted == true)` the
      backend terminates only the wire activity it opened and must not
      start new emission; CS stays untouched (Access owns it).
      @{
     */
    virtual lhal::v2::result_t<void> beginTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                          const TransferDesc& desc, size_t tx_total, size_t rx_total);
    virtual lhal::v2::result_t<void> transferChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                          data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk);
    virtual lhal::v2::result_t<void> endTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                        bool aborted);
    /*! @} */
    virtual lhal::v2::result_t<bus::TransferTotals> waitTransferBackend(
        bus::OperationContext<MasterAccessConfig>& context);
    virtual bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context);
    // Nonblocking drain check for deferred TX. A terminal transfer error
    // does not prove that the driver has returned its descriptors. An error
    // here means reaping failed and the backend has detached caller buffers.
    virtual result_t<bool> deferredTxDrainedBackend(bus::OperationContext<MasterAccessConfig>& context);
    // Advance a deferred transfer by blocking at most once for an in-flight
    // DMA chunk and draining any already-completed chunks, returning true if
    // the transfer still has work remaining. Deferred-TX backends override this
    // to block until a queued descriptor completes; the default implementation
    // does not block and delegates to transferBusyBackend().
    virtual result_t<bool> waitTransferStepBackend(bus::OperationContext<MasterAccessConfig>& context)
    {
        return transferBusyBackend(context);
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
    static result_t<bool> deferredTxDrainedOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.deferredTxDrainedBackend(context);
    }
    static result_t<bool> waitTransferStepOn(IBus& backend, bus::OperationContext<MasterAccessConfig>& context)
    {
        return backend.waitTransferStepBackend(context);
    }

    IBusConfig _config;
    bus::OperationSlot _operation_slot;

private:
    friend struct detail::DeferredTx;
    friend struct MasterAccessor;
    // beginOperation() for the accessor, which checks its configuration
    // before it enters the registry gate and waits for the bus lock.
    lhal::v2::result_t<void> beginValidatedOperation(bus::OperationContext<MasterAccessConfig>& context);
    // transfer() for MasterAccessor, whose _context is private so its base
    // configuration was validated at construction/setConfig and cannot change
    // while an Access is open (backends are contracted not to mutate it).
    // Only a per-transfer line-width override needs validTransferShape() here.
    lhal::v2::result_t<void> transferValidated(bus::OperationContext<MasterAccessConfig>& context,
                                               const TransferDesc& desc, data::Source* src, size_t tx_len,
                                               data::Sink* dst, size_t rx_len);
    // transferBusy() and waitTransfer() for the accessor's join of the
    // transfer that transfer() has just accepted. transfer() checked the
    // operation slot, and nothing that runs before this join can end or
    // replace the operation: from a Source or Sink callback, the accessor's
    // end and transfer return BUSY, another accessor cannot take the bus
    // lock, and close and backend replacement need that lock too.
    bool acceptedTransferBusy(bus::OperationContext<MasterAccessConfig>& context)
    {
        return transferBusyBackend(context);
    }
    lhal::v2::result_t<bus::TransferTotals> waitAcceptedTransfer(bus::OperationContext<MasterAccessConfig>& context)
    {
        return waitTransferBackend(context);
    }
    /*!
      @brief Totals recorded by the tier-A default for the
      `waitTransferBackend` default to return. Lives on the bus
      (transfers are serialized under the access lock, so one instance
      suffices) and is base-internal: overriding backends never see it.
     */
    bus::TransferTotals _seam_totals{};
};

namespace detail {
// Narrow test-only access to MasterAccessor's runtime slot without exposing a
// mutable reference to _context or _context.config.
struct MasterAccessorTestAccess {
    static bus::OperationRuntime& runtime(MasterAccessor& accessor)
    {
        return accessor._context.runtime;
    }
    static result_t<void> beginOn(IBus& bus, MasterAccessor& accessor)
    {
        return bus.beginOperation(accessor._context);
    }
    static result_t<void> transferOn(IBus& bus, MasterAccessor& accessor, const TransferDesc& desc)
    {
        return bus.transfer(accessor._context, desc, nullptr, 0, nullptr, 0);
    }
};

struct DeferredTx {
    static bool supported(const IBus& bus)
    {
        return bus.supportsDeferredTx();
    }
    /*!
      @brief Whether the accessor's bus supports deferred TX, callable outside an Access.

      A handle-bound accessor has no bus outside an Access, so this passes
      the registry's lifetime gate for the check. `UNSUPPORTED` when the bus
      lacks deferred TX or nothing is bound, `CLOSED` when the handle's bus
      has been closed. The answer may change before the Access opens;
      `begin(accessor, true, ...)` checks again under the bus lock.
     */
    static result_t<void> requireSupport(MasterAccessor& accessor);
    static result_t<void> begin(MasterAccessor& accessor, bool deferred_tx, bus::EndResult& ending);
    static result_t<void> begin(MasterAccessor& accessor, bool deferred_tx, bus::EndResult& ending, bus::Wait wait);
    static result_t<bool> poll(MasterAccessor& accessor);
    // Wait for one queued DMA descriptor to complete and advance the queue.
    // Returns true if the transfer is still active, false when finished.
    static result_t<bool> waitStep(MasterAccessor& accessor);
    static bus::EndResult finishStuck(MasterAccessor& accessor, error::error_t error);
    static bus::EndResult recover(MasterAccessor& accessor);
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

  Supplies the concrete SPI types, kind tag, capability, backend selector, and
  the 3-pin (CLK/MOSI/MISO) projection that the kind-neutral
  `bus::ManagedBusFacade` and `bus::LocalKindAdapter` consume.
  `Bus` is forward-declared at
  namespace scope so `BusType` names the public `spi::Bus`, not a nested type.
 */
struct Bus;  // the facade, defined just below

struct BusTraits {
    using IBus               = spi::IBus;
    using BusHandle          = spi::BusHandle;
    using IBusConfig         = spi::IBusConfig;
    using LogicalBusConfig   = spi::LogicalBusConfig;
    using MasterAccessConfig = spi::MasterAccessConfig;
    using MasterAccessor     = spi::MasterAccessor;
    using TransferDesc       = spi::TransferDesc;
    using BusType            = Bus;

    static constexpr types::bus_kind_t KIND = types::bus_kind_t::SPI;
    // The current poolable hardware factory is ESP-IDF SPI master; every host
    // it exposes supports SPI_DEVICE_3WIRE. A future factory that differs must
    // supply per-controller caps through LocalKindAdapter::Topology.
    static constexpr types::backend_caps_t CAPS_HARDWARE = caps::HARDWARE | caps::MOSI_SHARED_RX;
    /*! @brief SPI uses the managed policy: `BusView::hardwareInUse()` forwards
               to the backend (see spec/design/bus_accessor.md §managed policy). */
    static constexpr bool MANAGED_ALLOCATION = true;

    template <class Policy>
    using NativeProvider = spi::NativeProvider<Policy>;

    static void applyAdopt(IBusConfig& cfg, const LogicalBusConfig& logical)
    {
        cfg.pin_clk  = logical.pin_clk;
        cfg.pin_mosi = logical.pin_mosi;
        cfg.pin_miso = logical.pin_miso;
        cfg.pin_d2   = logical.pin_d2;
        cfg.pin_d3   = logical.pin_d3;
    }
    static void fillLogical(LogicalBusConfig& out, const IBusConfig& cfg)
    {
        out.pin_clk  = cfg.pin_clk;
        out.pin_mosi = cfg.pin_mosi;
        out.pin_miso = cfg.pin_miso;
        out.pin_d2   = cfg.pin_d2;
        out.pin_d3   = cfg.pin_d3;
    }
    static bus::ResourceKey identityFromConfig(const IBusConfig& cfg)
    {
        if (cfg.pin_d2 < 0 && cfg.pin_d3 < 0) {
            return bus::ResourceKey::fromPins(KIND, {cfg.pin_clk, cfg.pin_mosi, cfg.pin_miso});
        }
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_clk, cfg.pin_mosi, cfg.pin_miso, cfg.pin_d2, cfg.pin_d3});
    }
    static bus::ResourceKey identityFromLogical(const LogicalBusConfig& req)
    {
        if (req.pin_d2 < 0 && req.pin_d3 < 0) {
            return bus::ResourceKey::fromPins(KIND, {req.pin_clk, req.pin_mosi, req.pin_miso});
        }
        return bus::ResourceKey::fromPins(KIND, {req.pin_clk, req.pin_mosi, req.pin_miso, req.pin_d2, req.pin_d3});
    }
    /*! @brief Wiring rule for native policies: the clock pin names the
               wiring (data pins are optional); any data pin (`pin_mosi`,
               `pin_miso`, `pin_d2`..`pin_d7`) without a clock pin is not a
               wiring. `pin_dc` is driven by the HAL and is not part of the
               bus wiring, so it may be given alone. A pin below `-1` is
               invalid. */
    static bus::NativeWiring nativeWiring(const IBusConfig& cfg)
    {
        if (bus::detail::anyPinBelowUnset({cfg.pin_clk, cfg.pin_dc, cfg.pin_mosi, cfg.pin_miso, cfg.pin_d2, cfg.pin_d3,
                                           cfg.pin_d4, cfg.pin_d5, cfg.pin_d6, cfg.pin_d7})) {
            return bus::NativeWiring::Invalid;
        }
        if (cfg.pin_clk >= 0) {
            return bus::NativeWiring::Pins;
        }
        if (cfg.pin_mosi < 0 && cfg.pin_miso < 0 && cfg.pin_d2 < 0 && cfg.pin_d3 < 0 && cfg.pin_d4 < 0 &&
            cfg.pin_d5 < 0 && cfg.pin_d6 < 0 && cfg.pin_d7 < 0) {
            return bus::NativeWiring::Omitted;
        }
        return bus::NativeWiring::Invalid;
    }
    static bool configCompatible(const IBusConfig& current, const IBusConfig& requested)
    {
        return current.pin_clk == requested.pin_clk && current.pin_dc == requested.pin_dc &&
               current.pin_mosi == requested.pin_mosi && current.pin_miso == requested.pin_miso &&
               current.pin_d2 == requested.pin_d2 && current.pin_d3 == requested.pin_d3 &&
               current.pin_d4 == requested.pin_d4 && current.pin_d5 == requested.pin_d5 &&
               current.pin_d6 == requested.pin_d6 && current.pin_d7 == requested.pin_d7;
    }
    /*! @brief Pull-registration hooks (see `i2c::BusTraits::registerLocal*`). */
    static result_t<void> registerLocalPortable(bus::LocalBackend& backend);
    static result_t<void> registerLocalLogical(bus::LocalBackend& backend);
    static result_t<void> registerLocalSlave(bus::LocalBackend& backend);
};

/*!
  @brief Runtime facade for an SPI bus (the unsuffixed `spi::Bus`).

  Shares all of `bus::ManagedBusFacade<BusTraits>` (lock + accessor binding,
  swappable backend, query mirror, the hot-swap seam). The only
  SPI-specific addition is the physical operation scope: `beginOperation` /
  `endOperation` are forwarded to the live backend, where they apply the
  device configuration and assert/deassert CS.
 */
struct Bus : public bus::ManagedBusFacade<BusTraits> {
    [[nodiscard]] result_t<void> init(const IBusConfig& config);

protected:
    bool supportsDeferredTx() const override
    {
        return _supports_deferred_tx.load(std::memory_order_acquire);
    }

    void cacheKindBackendMetadata(IBus* backend) override
    {
        _supports_deferred_tx.store(backend != nullptr && detail::DeferredTx::supported(*backend),
                                    std::memory_order_release);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return this->forwardBackend([&](IBus& backend) { return beginOperationOn(backend, context); });
    }

    // The remaining operation-scoped hooks only run while the bus lock holds
    // an operation that beginOperationBackend() accepted (and backend swap
    // needs that lock), so the live backend is already non-null.
    result_t<void> endOperationBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return endOperationOn(*this->backend(), context);
    }

    result_t<void> transferBackend(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                   data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        return transferOn(*this->backend(), context, desc, src, tx_len, dst, rx_len);
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return waitTransferOn(*this->backend(), context);
    }

    bool transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        return transferBusyOn(*this->backend(), context);
    }

    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        auto* backend = this->backend();
        if (backend == nullptr) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        return deferredTxDrainedOn(*backend, context);
    }

    result_t<bool> waitTransferStepBackend(bus::OperationContext<MasterAccessConfig>& context) override
    {
        auto* backend = this->backend();
        if (backend == nullptr) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        return waitTransferStepOn(*backend, context);
    }

private:
    std::atomic<bool> _supports_deferred_tx{false};
};

/*!
  @brief SPI view delegating registry and allocation to the HAL backend.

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

    /*! @brief Acquire a registry-owned SPI slave bus handle. */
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

/*!
  @brief Non-owning SPI bus group; retained for test_bus_group and kinds that
         still use the slot-based publish/lookup table.
 */
using BusGroup = bus::BusGroup<IBus>;

}  // namespace lhal::v2::spi

#endif
