// SPDX-License-Identifier: MIT
#ifndef LHAL_UART_UART_HPP_
#define LHAL_UART_UART_HPP_

#include "../bus/wire_codec.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/bus_view.hpp"
#include "../bus/hal_backend.hpp"
#include "../bus/managed_facade.hpp"
#include "../data.hpp"
#include "../data/stream.hpp"
#include "../types.hpp"

#include <stddef.h>
#include <stdint.h>
#include <atomic>
#include <memory>
#include <new>
#include <utility>

/*!
  @namespace lhal::v2::uart
  @brief UART bus, TX/RX accessors, and stream-style byte I/O.

  ## Getting a bus (entry point)

  Acquire buses through `DefaultHal` on the local device or through a connected
  remote `Hal`, after `begin()` has bound it. A concrete backend can be
  constructed when direct access to a particular native controller is needed.

  @code
  auto begun = lhal::v2::DefaultHal.begin();  // once, before the first acquire
  lhal::v2::uart::BusConfig cfg = lhal::v2::uart::BusConfig{}.setPinTx(17).setPinRx(16);
  #if defined(ARDUINO) && defined(ARDUINO_ARCH_ESP32)
  Serial1.begin(115200, SERIAL_8N1, 16, 17);
  auto bus = lhal::v2::DefaultHal.UART.acquire(cfg, lhal::v2::native::borrowed(Serial1));
  #elif defined(ARDUINO)
  Serial1.begin(115200, SERIAL_8N1);
  auto bus = lhal::v2::DefaultHal.UART.acquire(cfg, lhal::v2::native::borrowed(Serial1));
  #elif LHAL_FRAMEWORK_HAS_POSIX
  auto bus = lhal::v2::DefaultHal.UART.acquire(lhal::v2::uart::BusConfig{},
      lhal::v2::native::managed(lhal::v2::uart::NativePath{"/dev/ttyUSB0"}));
  #else
  auto bus = lhal::v2::DefaultHal.UART.acquire(cfg);
  #endif
  if (!bus.has_value()) {
      // handle bus.error()
  }
  @endcode

  Acquiring the same wiring
  twice returns the same instance (identity acquire; see
  spec/design/bus_accessor.md). Direct construction
  (`uart::Bus bus; bus.init(cfg);`) remains the advanced path.
 */
namespace lhal::v2::uart {

/*! @brief Opaque 8-byte handle to a UART bus owned by the global bus registry. */
using BusHandle = bus::TypedBusHandle<types::bus_kind_t::UART, bus::BusRole::Master>;

enum class Parity : uint8_t {
    None = 0,
    Even = 1,
    Odd  = 2,
};
using parity_t = Parity;

enum class Channel : uint8_t {
    None = 0,
    Tx   = 1u << 0,
    Rx   = 1u << 1,
    TxRx = (1u << 0) | (1u << 1),
};
using channel_t = Channel;

constexpr Channel operator|(Channel lhs, Channel rhs)
{
    return static_cast<Channel>(static_cast<uint8_t>(lhs) | static_cast<uint8_t>(rhs));
}

constexpr Channel operator&(Channel lhs, Channel rhs)
{
    return static_cast<Channel>(static_cast<uint8_t>(lhs) & static_cast<uint8_t>(rhs));
}

constexpr bool hasChannel(Channel value, Channel bit)
{
    return (static_cast<uint8_t>(value) & static_cast<uint8_t>(bit)) == static_cast<uint8_t>(bit);
}

/*!
  @brief Bus-level UART configuration.

  Pin fields take global `gpio_number_t` numbers; -1 = the line is not
  used (RTS/CTS default to unused). Buffer sizes are in bytes and are
  handed to the backend driver; 0 keeps the backend's default behavior
  (e.g. ESP-IDF installs no TX ring buffer, so writes block until the
  bytes are queued).

  Set the pin roles by name:
  @code
  uart::BusConfig cfg = uart::BusConfig{}.setPinTx(17).setPinRx(16);
  @endcode
  Configure optional flow control and buffer capacity with `setPinRts`,
  `setPinCts`, `setRxBufferSize` and `setTxBufferSize`.

  Native endpoints such as
  a POSIX device path are supplied separately through an explicit native
  ownership policy; they are not part of the shared-registry bus identity
  (which is the TX/RX pin pair — see `identityFromConfig` below).
 */
struct IBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_tx  = -1;
    types::gpio_number_t pin_rx  = -1;
    types::gpio_number_t pin_rts = -1;
    types::gpio_number_t pin_cts = -1;
    size_t rx_buffer_size        = 256;
    size_t tx_buffer_size        = 0;

    constexpr IBusConfig(void) : bus::IBusConfig{types::bus_kind_t::UART}
    {
    }

    /*! @brief Set the TX pin. */
    constexpr IBusConfig& setPinTx(types::gpio_number_t value) &
    {
        pin_tx = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinTx(types::gpio_number_t value) &&
    {
        return std::move(setPinTx(value));
    }

    /*! @brief Set the RX pin. */
    constexpr IBusConfig& setPinRx(types::gpio_number_t value) &
    {
        pin_rx = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinRx(types::gpio_number_t value) &&
    {
        return std::move(setPinRx(value));
    }

    /*! @brief Set the RTS pin. */
    constexpr IBusConfig& setPinRts(types::gpio_number_t value) &
    {
        pin_rts = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinRts(types::gpio_number_t value) &&
    {
        return std::move(setPinRts(value));
    }

    /*! @brief Set the CTS pin. */
    constexpr IBusConfig& setPinCts(types::gpio_number_t value) &
    {
        pin_cts = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinCts(types::gpio_number_t value) &&
    {
        return std::move(setPinCts(value));
    }

    /*! @brief Set the receive buffer size in bytes. */
    constexpr IBusConfig& setRxBufferSize(size_t value) &
    {
        rx_buffer_size = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setRxBufferSize(size_t value) &&
    {
        return std::move(setRxBufferSize(value));
    }

    /*! @brief Set the transmit buffer size in bytes. */
    constexpr IBusConfig& setTxBufferSize(size_t value) &
    {
        tx_buffer_size = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setTxBufferSize(size_t value) &&
    {
        return std::move(setTxBufferSize(value));
    }
};

}  // namespace lhal::v2::uart

namespace lhal::v2::bus {

template <>
struct WireCodec<uart::IBusConfig> {
    using Config                        = uart::IBusConfig;
    static constexpr size_t kSize       = 7;
    static constexpr size_t kBufferUnit = 256;

    static result_t<size_t> encode(data::DataSpan dst, const Config& cfg, uint8_t port = 0)
    {
        if (dst.data == nullptr || dst.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        wire::putI16(dst.data, cfg.pin_tx);
        wire::putI16(dst.data + 2, cfg.pin_rx);
        dst.data[4] = port;
        dst.data[5] = wire::bufferUnits<kBufferUnit>(cfg.rx_buffer_size);
        dst.data[6] = wire::bufferUnits<kBufferUnit>(cfg.tx_buffer_size);
        return kSize;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg, uint8_t* port = nullptr)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        cfg.pin_tx = wire::getI16(src.data);
        cfg.pin_rx = wire::getI16(src.data + 2);
        if (port != nullptr) *port = src.data[4];
        cfg.rx_buffer_size = static_cast<size_t>(src.data[5]) * kBufferUnit;
        cfg.tx_buffer_size = static_cast<size_t>(src.data[6]) * kBufferUnit;
        return {};
    }

private:
    // This tracks both wire fields and fields intentionally kept local.
    struct ConfigLayout : IBusConfig {
        decltype(Config::pin_tx) pin_tx;
        decltype(Config::pin_rx) pin_rx;
        decltype(Config::pin_rts) pin_rts;
        decltype(Config::pin_cts) pin_cts;
        decltype(Config::rx_buffer_size) rx_buffer_size;
        decltype(Config::tx_buffer_size) tx_buffer_size;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::uart {

/*! @brief Variant-independent portable UART bus configuration. */
using BusConfig = IBusConfig;

/*!
  @brief Pin + intent acquire request for the unified BusView surface.

  Compatible intents use the provider's static backend. On a local HAL,
  logical pins are translated to the portable `BusConfig`.
 */
struct LogicalBusConfig {
    types::gpio_number_t pin_tx = -1;
    types::gpio_number_t pin_rx = -1;
    types::AllocationIntent intent{};

    constexpr LogicalBusConfig()
    {
    }

    /*! @brief Set the TX pin. */
    constexpr LogicalBusConfig& setPinTx(types::gpio_number_t value) &
    {
        pin_tx = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinTx(types::gpio_number_t value) &&
    {
        return std::move(setPinTx(value));
    }

    /*! @brief Set the RX pin. */
    constexpr LogicalBusConfig& setPinRx(types::gpio_number_t value) &
    {
        pin_rx = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinRx(types::gpio_number_t value) &&
    {
        return std::move(setPinRx(value));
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
  @brief Accessor-level UART configuration with millisecond I/O timeouts.

  Reads wait `first_byte_timeout` for the first byte and
  `inter_byte_timeout` between subsequent bytes; expiry is a normal
  short read. `write_timeout` is the wait for space in the transmit buffer.
  An expired space wait yields TIMEOUT_ERROR if the write accepted zero bytes.
  Accepted bytes may still be draining. The backend completes that work
  at Access close. `lock_wait` controls channel acquisition and defaults
  to infinity; `beginAccess(bus::Wait)` overrides only that acquisition.
 */
struct AccessConfig : public bus::IWaitAccessConfig {
    uint32_t baud_rate           = 115200;
    bus::Wait first_byte_timeout = bus::WaitFor::ms(100);
    bus::Wait inter_byte_timeout = bus::WaitFor::ms(20);
    bus::Wait write_timeout      = bus::WaitFor::ms(1000);
    uint8_t data_bits            = 8;
    uint8_t stop_bits            = 1;
    parity_t parity              = parity_t::None;
    bool invert                  = false;

    // Checked before configuring a backend; finite waits never saturate.
    constexpr bool ioWaitsRepresentable() const
    {
        return bus::detail::waitFitsMilliseconds(first_byte_timeout) &&
               bus::detail::waitFitsMilliseconds(inter_byte_timeout) &&
               bus::detail::waitFitsMilliseconds(write_timeout);
    }

    constexpr AccessConfig() : bus::IWaitAccessConfig{types::bus_kind_t::UART}
    {
    }

    /*! @brief Set the bus or channel acquisition wait. */
    constexpr AccessConfig& setLockWait(bus::Wait value) &
    {
        lock_wait = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setLockWait(bus::Wait value) &&
    {
        return std::move(setLockWait(value));
    }

    /*! @brief Set the UART baud rate. */
    constexpr AccessConfig& setBaudRate(uint32_t value) &
    {
        baud_rate = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setBaudRate(uint32_t value) &&
    {
        return std::move(setBaudRate(value));
    }

    /*! @brief Set the wait for the first received byte. */
    constexpr AccessConfig& setFirstByteTimeout(bus::Wait value) &
    {
        first_byte_timeout = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setFirstByteTimeout(bus::Wait value) &&
    {
        return std::move(setFirstByteTimeout(value));
    }

    /*! @brief Set the wait between received bytes. */
    constexpr AccessConfig& setInterByteTimeout(bus::Wait value) &
    {
        inter_byte_timeout = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setInterByteTimeout(bus::Wait value) &&
    {
        return std::move(setInterByteTimeout(value));
    }

    /*! @brief Set the wait for transmit buffer space. */
    constexpr AccessConfig& setWriteTimeout(bus::Wait value) &
    {
        write_timeout = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setWriteTimeout(bus::Wait value) &&
    {
        return std::move(setWriteTimeout(value));
    }

    /*! @brief Set the number of UART data bits per frame. */
    constexpr AccessConfig& setDataBits(uint8_t value) &
    {
        data_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setDataBits(uint8_t value) &&
    {
        return std::move(setDataBits(value));
    }

    /*! @brief Set the number of UART stop bits per frame. */
    constexpr AccessConfig& setStopBits(uint8_t value) &
    {
        stop_bits = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setStopBits(uint8_t value) &&
    {
        return std::move(setStopBits(value));
    }

    /*! @brief Set the UART parity mode. */
    constexpr AccessConfig& setParity(parity_t value) &
    {
        parity = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setParity(parity_t value) &&
    {
        return std::move(setParity(value));
    }

    /*! @brief Select whether to invert the UART signal. */
    constexpr AccessConfig& setInvert(bool value) &
    {
        invert = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setInvert(bool value) &&
    {
        return std::move(setInvert(value));
    }
};

}  // namespace lhal::v2::uart

namespace lhal::v2::bus {

template <>
struct WireCodec<uart::AccessConfig> {
    using Config                                    = uart::AccessConfig;
    static constexpr size_t kSize                   = 20;
    static constexpr size_t kFirstByteTimeoutOffset = 4;
    static constexpr size_t kInterByteTimeoutOffset = 8;
    static constexpr size_t kWriteTimeoutOffset     = 12;
    static_assert(kFirstByteTimeoutOffset + 4 <= kSize, "uart field must fit the config payload");
    static_assert(kInterByteTimeoutOffset + 4 <= kSize, "uart field must fit the config payload");
    static_assert(kWriteTimeoutOffset + 4 <= kSize, "uart field must fit the config payload");

    // The destination must have room for kSize bytes.
    static void encode(uint8_t* dst, const Config& cfg)
    {
        wire::putU32(dst + 0, cfg.baud_rate);
        wire::putU32(dst + kFirstByteTimeoutOffset, bus::detail::waitMilliseconds(cfg.first_byte_timeout));
        wire::putU32(dst + kInterByteTimeoutOffset, bus::detail::waitMilliseconds(cfg.inter_byte_timeout));
        wire::putU32(dst + kWriteTimeoutOffset, bus::detail::waitMilliseconds(cfg.write_timeout));
        dst[16] = cfg.data_bits;
        dst[17] = cfg.stop_bits;
        dst[18] = static_cast<uint8_t>(cfg.parity);
        dst[19] = cfg.invert ? 1 : 0;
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
        uint8_t parity = 0;
        if (!r.u32(cfg.baud_rate) || !r.u32(cfg.first_byte_timeout) || !r.u32(cfg.inter_byte_timeout) ||
            !r.u32(cfg.write_timeout)) {
            return;
        }
        if (!r.u8(cfg.data_bits) || !r.u8(cfg.stop_bits) || !r.u8(parity)) {
            return;
        }
        cfg.parity = static_cast<uart::parity_t>(parity);
        (void)r.boolean(cfg.invert);
    }

    static bool timeoutsExceed(data::ConstDataSpan src, uint32_t limit)
    {
        return wire::u32FieldExceeds(src, kFirstByteTimeoutOffset, limit) ||
               wire::u32FieldExceeds(src, kInterByteTimeoutOffset, limit) ||
               wire::u32FieldExceeds(src, kWriteTimeoutOffset, limit);
    }

private:
    // Revisit this codec if the config grows. This mirrors the current ABI
    // with the target's member types and alignment, including local base state.
    struct ConfigLayout : IWaitAccessConfig {
        decltype(Config::baud_rate) baud_rate;
        decltype(Config::first_byte_timeout) first_byte_timeout;
        decltype(Config::inter_byte_timeout) inter_byte_timeout;
        decltype(Config::write_timeout) write_timeout;
        decltype(Config::data_bits) data_bits;
        decltype(Config::stop_bits) stop_bits;
        decltype(Config::parity) parity;
        decltype(Config::invert) invert;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::uart {

struct IBus;

/*!
  @brief TX-side accessor; locks only the TX channel.

  TX and RX are independent channel locks, so one owner can write while
  another reads. An Access is non-nestable. `beginAccess` locks the TX
  channel and invokes the backend operation-start hook; `endAccess` invokes
  the matching operation-end hook and releases the channel. Write sugars
  borrow an active Access or open and close a temporary one.
 */
struct TxAccessor : public bus::IAccessor, public data::StreamWriter {
    TxAccessor(IBus& bus, const AccessConfig& access_config);
    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: the accessor
      shares ownership so the bus outlives it. `DefaultHal.UART.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
     */
    TxAccessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config);
    /*!
      @brief Construct bound to a registry-owned bus through its handle.

      Same contract as `i2c::MasterAccessor`: only the handle is kept, and each
      Access enters the registry's lifetime gate for its own channel, so after
      the bus is closed `beginAccess()` returns `CLOSED`, and so does every
      one-shot sugar that reaches the Access open.
     */
    TxAccessor(const BusHandle& bus, const AccessConfig& access_config);
    /*! @brief Ends an Access still open on a handle-bound accessor. */
    ~TxAccessor() override;

    /*! @name Unbound construction + typed bind (gate: `beginAccess` on TX channel). @{ */
    TxAccessor(void) : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<AccessConfig>())}
    {
    }
    explicit TxAccessor(const AccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
    }
    /*! @brief Bind (or rebind) to a UART bus; rejected while the TX window is open. */
    [[nodiscard]] result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) through a handle; `INVALID_ARGUMENT` for an invalid
             handle, `INVALID_STATE` while the TX window is open.
     */
    [[nodiscard]] result_t<void> bind(const BusHandle& bus);
    /*! @brief Drop the binding (handle or reference); `INVALID_STATE` while the TX window is open. */
    [[nodiscard]] result_t<void> unbind(void);
    /*! @brief The bound handle, or an invalid handle when bound by reference or unbound. */
    BusHandle handle(void) const
    {
        return BusHandle{_handle};
    }
    /*! @} */

    // Non-copyable: an accessor carries operation state and (as one half of
    // a combined `Accessor`) a lock-peer identity; a copy would alias both.
    TxAccessor(const TxAccessor&)            = delete;
    TxAccessor& operator=(const TxAccessor&) = delete;

    const AccessConfig& getConfig(void) const override
    {
        return _context.config;
    }
    IBus& getBus(void) const;

    [[nodiscard]] result_t<void> setConfig(const AccessConfig& cfg);
    [[nodiscard]] result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    bus::EndResult endAccessInternal();

public:
    bool inAccess(void) const
    {
        return _inOperationAccess();
    }

    [[nodiscard]] result_t<bus::TransferStatus> getLastTransferStatus(void) const;

    result_t<size_t> write(data::ConstDataSpan src_bytes) override;
    size_t partialWriteAccepted() const override
    {
        return _last_write_accepted;
    }
    result_t<size_t> write(data::Source& src, size_t len);
    result_t<size_t> write(const uint8_t* src, size_t len);

private:
    friend struct Accessor;
    result_t<void> beginWithin(const bus::OperationRuntime& interval);
    result_t<void> beginWithInterval(bus::Wait wait, const bus::OperationRuntime* interval);
    // Whether the current task holds this channel; a handle-bound accessor
    // outside an Access looks through a brief registry gate entry.
    bool channelHeldByCurrentTask(void);
    void beginTransferStatus(void);
    void finishTransferStatus(result_t<size_t>& result, size_t requested);

    bus::OperationContext<AccessConfig> _context;
    bus::TransferStatus _last_transfer_status;
    size_t _last_write_accepted = 0;
    uint32_t _next_transfer_id  = 0;
};

/*!
  @brief RX-side accessor; locks only the RX channel.

  The mirror of `TxAccessor`: a non-nestable operation scope on the RX
  channel. Read sugars borrow an active Access or open and close a temporary
  one. `setConfig` fails while an Access is active.
 */
struct RxAccessor : public bus::IAccessor, public data::StreamReader {
    RxAccessor(IBus& bus, const AccessConfig& access_config);
    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: the accessor
      shares ownership so the bus outlives it. `DefaultHal.UART.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
     */
    RxAccessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config);
    /*!
      @brief Construct bound to a registry-owned bus through its handle.

      Same contract as `i2c::MasterAccessor`: only the handle is kept, and each
      Access enters the registry's lifetime gate for its own channel, so after
      the bus is closed `beginAccess()` returns `CLOSED`, and so does every
      one-shot sugar that reaches the Access open.
     */
    RxAccessor(const BusHandle& bus, const AccessConfig& access_config);
    /*! @brief Ends an Access still open on a handle-bound accessor. */
    ~RxAccessor() override;

    /*! @name Unbound construction + typed bind (gate: `beginAccess` on RX channel). @{ */
    RxAccessor(void) : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<AccessConfig>())}
    {
    }
    explicit RxAccessor(const AccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
    }
    /*! @brief Bind (or rebind) to a UART bus; rejected while the RX window is open. */
    [[nodiscard]] result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) through a handle; `INVALID_ARGUMENT` for an invalid
             handle, `INVALID_STATE` while the RX window is open.
     */
    [[nodiscard]] result_t<void> bind(const BusHandle& bus);
    /*! @brief Drop the binding (handle or reference); `INVALID_STATE` while the RX window is open. */
    [[nodiscard]] result_t<void> unbind(void);
    /*! @brief The bound handle, or an invalid handle when bound by reference or unbound. */
    BusHandle handle(void) const
    {
        return BusHandle{_handle};
    }
    /*! @} */

    // Non-copyable: see TxAccessor.
    RxAccessor(const RxAccessor&)            = delete;
    RxAccessor& operator=(const RxAccessor&) = delete;

    const AccessConfig& getConfig(void) const override
    {
        return _context.config;
    }
    IBus& getBus(void) const;

    [[nodiscard]] result_t<void> setConfig(const AccessConfig& cfg);
    [[nodiscard]] result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    bus::EndResult endAccessInternal();

public:
    bool inAccess(void) const
    {
        return _inOperationAccess();
    }

    [[nodiscard]] result_t<bus::TransferStatus> getLastTransferStatus(void) const;

    [[nodiscard]] result_t<size_t> read(data::DataSpan dst_bytes) override;
    [[nodiscard]] result_t<size_t> read(data::Sink& dst, size_t len);
    [[nodiscard]] result_t<size_t> read(uint8_t* dst, size_t len);

    /*!
      @brief Read until `delim` is stored (line-oriented sugar).

      `data::readUntil` run inside ONE RX channel-lock window, so a
      line costs one lock acquisition instead of one per byte. The
      return value is the byte count with **the delimiter included**;
      `n > 0 && dst[n - 1] == delim` decides completion, a short
      count is a timeout-bounded partial read (not an error). See
      `data::readUntil` for the full contract.
     */
    [[nodiscard]] result_t<size_t> readUntil(uint8_t delim, uint8_t* dst, size_t max_len);

    [[nodiscard]] result_t<size_t> readableBytes(void) override;

private:
    friend struct Accessor;
    result_t<void> beginWithin(const bus::OperationRuntime& interval);
    result_t<void> beginWithInterval(bus::Wait wait, const bus::OperationRuntime* interval);
    // Whether the current task holds this channel; a handle-bound accessor
    // outside an Access looks through a brief registry gate entry.
    bool channelHeldByCurrentTask(void);
    void beginTransferStatus(void);
    void finishTransferStatus(result_t<size_t>& result, size_t requested);

    bus::OperationContext<AccessConfig> _context;
    bus::TransferStatus _last_transfer_status;
    uint32_t _next_transfer_id = 0;
};

/*!
  @brief Convenience facade bundling one TX and one RX accessor.

  `beginAccess` opens both channels in TX -> RX order, spending the
  remaining timeout budget on the second lock (an infinite budget stays
  infinite); if the RX lock fails, the already-acquired TX lock is
  rolled back. The split accessors are the primary API — the facade
  keeps simple command-response code short.
 */
struct Accessor {
    Accessor(IBus& bus, const AccessConfig& access_config);
    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: both channels
      share ownership so the bus outlives them. `DefaultHal.UART.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
     */
    Accessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config);
    /*! @brief Both channels bound through the same handle; each enters the registry gate on its own. */
    Accessor(const BusHandle& bus, const AccessConfig& access_config);

    /*! @name Unbound construction + typed bind (delegates to both channels). @{ */
    Accessor(void)
    {
        wireLockPeers();
    }
    explicit Accessor(const AccessConfig& access_config) : _tx{access_config}, _rx{access_config}
    {
        wireLockPeers();
    }
    /*! @brief Bind (or rebind) both channel accessors; rejected while either window is open. */
    [[nodiscard]] result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) both channels through a handle.

      `INVALID_ARGUMENT` for an invalid handle and `INVALID_STATE` while either
      window is open; neither channel changes on failure.
     */
    [[nodiscard]] result_t<void> bind(const BusHandle& bus);
    /*! @brief Drop both channels' bindings; `INVALID_STATE` while either window is open. */
    [[nodiscard]] result_t<void> unbind(void);
    /*! @brief The handle both channels share; invalid when they differ or are not handle-bound. */
    BusHandle handle(void) const
    {
        const auto tx = _tx.handle();
        if (tx != _rx.handle()) {
            return BusHandle{};
        }
        return tx;
    }
    /*! @} */

    // Non-copyable: the TX/RX children point at EACH OTHER through
    // `bus::IAccessor::lockPeer`; a copy's children would keep pointing at
    // the ORIGINAL's children, letting the reconfiguration gate falsely
    // treat the original's channel holds as the copy's own.
    Accessor(const Accessor&)            = delete;
    Accessor& operator=(const Accessor&) = delete;

    const AccessConfig& getConfig(void) const
    {
        return _tx.getConfig();
    }
    IBus& getBus(void) const;

    TxAccessor& tx(void)
    {
        return _tx;
    }
    const TxAccessor& tx(void) const
    {
        return _tx;
    }
    RxAccessor& rx(void)
    {
        return _rx;
    }
    const RxAccessor& rx(void) const
    {
        return _rx;
    }

    [[nodiscard]] result_t<void> setConfig(const AccessConfig& cfg);
    [[nodiscard]] result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    bus::EndResult endAccessInternal();

public:
    bool inAccess(void) const
    {
        return _tx.inAccess() || _rx.inAccess();
    }

    [[nodiscard]] result_t<bus::TransferStatus> getLastTransferStatus(void) const;

    result_t<size_t> write(data::ConstDataSpan src_bytes);
    result_t<size_t> write(data::Source& src, size_t len);
    result_t<size_t> write(const uint8_t* src, size_t len);

    [[nodiscard]] result_t<size_t> read(data::DataSpan dst_bytes);
    [[nodiscard]] result_t<size_t> read(data::Sink& dst, size_t len);
    [[nodiscard]] result_t<size_t> read(uint8_t* dst, size_t len);

    [[nodiscard]] result_t<bus::TransferTotals> transfer(data::Source& src, size_t tx_len, data::Sink& dst,
                                                         size_t rx_len);
    [[nodiscard]] result_t<bus::TransferTotals> transfer(data::ConstDataSpan src_bytes, data::DataSpan dst_bytes);

    /*! @brief Line-oriented sugar; forwards to the RX accessor's `readUntil`. */
    [[nodiscard]] result_t<size_t> readUntil(uint8_t delim, uint8_t* dst, size_t max_len);

    [[nodiscard]] result_t<size_t> readableBytes(void);

private:
    void adoptTransferStatus(const result_t<bus::TransferStatus>& before, const result_t<bus::TransferStatus>& after);

    /*!
      @brief Cross-wire `_tx` / `_rx` as each other's lock peer
             (bus::IAccessor::lockPeer) so the reconfiguration gate can
             recognize a peer hold and reject a divergent config without a
             same-task try-lock. Called from every ctor (the bus-ref / shared_ptr
             ctors below call it from their .inl bodies).
     */
    void wireLockPeers(void)
    {
        _tx.setLockPeer(&_rx);
        _rx.setLockPeer(&_tx);
    }

protected:
    TxAccessor _tx;
    RxAccessor _rx;
    bool _combined_active = false;
    bus::TransferStatus _last_transfer_status;
    uint32_t _next_transfer_id = 0;
};

/*!
  @brief Result of `IBus::tryAcquireOppositeChannel` (the reconfiguration
         quiescence gate a variant backend consults before re-applying a
         changed `AccessConfig` — see spec/design/uart.md).
 */
struct QuiescenceGrant {
    bool granted     = false;  //!< both channels are quiescent for the owner
    bool must_unlock = false;  //!< true = pass back to releaseOppositeChannel
    Channel opposite = Channel::Tx;
};

struct IBus : public bus::IBus {
    const IBusConfig& getConfig(void) const override
    {
        return _config;
    }

    result_t<void> beginOperation(bus::OperationContext<AccessConfig>& context);
    result_t<void> endOperation(bus::OperationContext<AccessConfig>& context);

    result_t<size_t> write(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len);
    [[nodiscard]] result_t<size_t> read(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len);
    /*!
      @brief Transfer bytes in both independent UART directions.

      The contract is direction-independent concurrent progress: TX consumes
      up to `tx_len` bytes while RX produces up to `rx_len` bytes. The default
      implementation approximates this for local backends by running `write`
      first and then `read`; a backend with true full-duplex DMA may override
      it. If either step fails, the error is returned immediately, and bytes
      from the earlier step may already have moved.
     */
    [[nodiscard]] result_t<bus::TransferTotals> transfer(bus::OperationContext<AccessConfig>& tx_context,
                                                         bus::OperationContext<AccessConfig>& rx_context,
                                                         data::Source* src, size_t tx_len, data::Sink* dst,
                                                         size_t rx_len);
    [[nodiscard]] result_t<size_t> readableBytes(bus::OperationContext<AccessConfig>& context);

protected:
    virtual result_t<void> beginOperationBackend(bus::OperationContext<AccessConfig>& context);
    /*! @brief Complete this call's ending steps and report runtime.ending explicitly.
        A backend that leaves it unreported produces Unknown, even on operation success. */
    virtual result_t<void> endOperationBackend(bus::OperationContext<AccessConfig>& context);
    virtual result_t<size_t> writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len);
    virtual result_t<size_t> readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len);
    virtual result_t<bus::TransferTotals> transferBackend(bus::OperationContext<AccessConfig>& tx_context,
                                                          bus::OperationContext<AccessConfig>& rx_context,
                                                          data::Source* src, size_t tx_len, data::Sink* dst,
                                                          size_t rx_len);
    virtual result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>& context);

    static result_t<void> beginOperationOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.beginOperationBackend(context);
    }
    static result_t<void> endOperationOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.endOperationBackend(context);
    }
    static result_t<size_t> writeOn(IBus& backend, bus::OperationContext<AccessConfig>& context, data::Source* src,
                                    size_t len)
    {
        return backend.writeBackend(context, src, len);
    }
    static result_t<size_t> readOn(IBus& backend, bus::OperationContext<AccessConfig>& context, data::Sink* dst,
                                   size_t len)
    {
        return backend.readBackend(context, dst, len);
    }
    static result_t<bus::TransferTotals> transferOn(IBus& backend, bus::OperationContext<AccessConfig>& tx_context,
                                                    bus::OperationContext<AccessConfig>& rx_context, data::Source* src,
                                                    size_t tx_len, data::Sink* dst, size_t rx_len)
    {
        return backend.transferBackend(tx_context, rx_context, src, tx_len, dst, rx_len);
    }
    static result_t<size_t> readableBytesOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.readableBytesBackend(context);
    }

    bus::OperationSlot* operationSlot(bus::OperationContext<AccessConfig>& context);
    const bus::OperationSlot* operationSlot(const bus::OperationContext<AccessConfig>& context) const;
    bus::IAccessor* operationOwner(bus::OperationContext<AccessConfig>& context);

    friend struct TxAccessor;
    friend struct RxAccessor;
    friend struct Accessor;
    bool channelOwnedByCurrentTask(Channel ch) const;
    result_t<void> acquireAccessLock(bus::IAccessor& owner, uint32_t timeout_ms = types::TIMEOUT_FOREVER) override;
    result_t<void> releaseAccessLock(bus::IAccessor& owner) override;
    virtual result_t<void> lockChannel(bus::IAccessor& owner, Channel ch, uint32_t timeout_ms = types::TIMEOUT_FOREVER);
    virtual result_t<void> unlockChannel(bus::IAccessor& owner, Channel ch);
    result_t<void> tryAcquireCloseBarrier(void) override;
    result_t<void> releaseCloseBarrier(void) override;

public:
    /*!
      @brief Reconfiguration quiescence gate: try to prove BOTH channels are
             idle for `owner` before a variant backend re-applies a changed
             `AccessConfig` over the one already in effect.

      Call this only for a RE-configuration (the first `AccessConfig` applied
      on a fresh bus needs no gate — see spec/design/uart.md). `entered` is
      the single channel `owner` already holds (`Channel::Tx` or
      `Channel::Rx`); `Channel::TxRx` / `Channel::None` is never granted, and
      neither is a `nullptr` owner.

      Granted means that the opposite channel was unheld and this call took
      it through a non-blocking try-lock. Any existing holder, including
      `owner` itself or its combined-accessor lock peer, is not quiescent for
      a line reconfiguration and is therefore not granted.

      Implementation note (not caller-visible, but load-bearing): the checks
      run in this order:
        1. Self/peer hold: the opposite channel's lock owner equals `owner`
           or `owner->lockPeer()` -- not granted, and no try-lock attempted.
        2. Same-task guard: the opposite channel's lock TASK equals the
           calling task (via `runtime::currentTaskId()`), but its owner is
           neither `owner` nor `owner`'s peer (some unrelated accessor on
           this same thread holds it) -- not granted, and no try-lock is
           attempted here.
        3. Non-blocking `lockChannel(owner, opposite, 0)` -- granted with
           `must_unlock = true` on success, not granted otherwise.
      Steps 1 and 2 must run before step 3: a try-lock issued by a thread
      that already holds the mutex is undefined behavior on POSIX
      `std::timed_mutex`, and step 2 is what rules that case out once step 1
      has failed to recognize the holder as self/peer (a task id can only
      match the CALLING task's own id -- another task can never have
      written it -- so the same-task read is never stale). This gate is the
      sole sanctioned exception to the channel-lock -> state-mutex ordering
      below (a variant's internal state mutex may stay held while this
      touches a channel mutex), but only through the non-blocking attempt,
      so it can never deadlock.

      On a granted result the caller MUST call `releaseOppositeChannel`
      after the (re)configuration completes -- on every exit path, including
      error returns.
     */
    QuiescenceGrant tryAcquireOppositeChannel(bus::IAccessor* owner, Channel entered);
    /*!
      @brief Pair with `tryAcquireOppositeChannel`; releases the opposite
             channel lock it took, or does nothing when `grant.must_unlock`
             is false.
     */
    void releaseOppositeChannel(bus::IAccessor* owner, const QuiescenceGrant& grant);

protected:
    IBusConfig _config;
    // UART splits the bus lock into independent TX / RX channels, so it
    // carries one runtime::Mutex per channel (the composite txrx lock
    // takes both, TX first); the base Bus mutex stays unused here. Lock
    // semantics per channel match IBus::acquireAccessLock: wait up to timeout_ms,
    // TIMEOUT_ERROR on expiry, non-recursive, task context only.
    //
    // Variant backends (Bus_espidf / Bus_posix / Bus_arduino) additionally
    // carry their own internal state mutex -- a `runtime::Mutex` leaf NOT
    // declared here -- guarding config/coalesce state shared by both
    // channels (see spec/design/uart.md). The mandated acquisition order is
    // channel lock -> state mutex, one direction only; the sole exception is
    // `tryAcquireOppositeChannel`'s non-blocking probe of the opposite
    // channel while a state mutex is held (see its doc comment above).
    runtime::Mutex _tx_mutex;
    runtime::Mutex _rx_mutex;
    // Bookkeeping only (which accessor currently holds each channel);
    // atomic so `tryAcquireOppositeChannel`'s self-hold check never tears a
    // read against the store this same class does right after taking the
    // real lock. relaxed is enough: the mutex acquire/release already
    // supplies the ordering that matters for the guarded data itself.
    std::atomic<bus::IAccessor*> _tx_lock_owner{nullptr};
    std::atomic<bus::IAccessor*> _rx_lock_owner{nullptr};
    // Task identity of the current channel holder (nullptr when unlocked).
    // Same bookkeeping-only / relaxed rationale as the owner slots above;
    // lets `tryAcquireOppositeChannel` recognize "some OTHER, unrelated
    // accessor on THIS SAME task holds the opposite channel" and skip
    // rather than issue a same-thread try_lock (UB on POSIX
    // std::timed_mutex -- see that method's doc comment).
    std::atomic<void*> _tx_lock_task{nullptr};
    std::atomic<void*> _rx_lock_task{nullptr};
    bus::OperationSlot _tx_operation_slot;
    bus::OperationSlot _rx_operation_slot;
};

//-------------------------------------------------------------------------
// bind() is defined below the concrete IBus: at the accessors' point of
// declaration the kind IBus is still an incomplete type, so the
// derived-to-base conversion _bindBus needs is not visible yet.
inline result_t<void> TxAccessor::bind(IBus& bus)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Same refusal as the handle paths: a gate entry that is still open (an
    // Access being opened, or kept after a failed unlock) must not be dropped.
    auto unbound = _unbindAny();
    if (!unbound.has_value()) {
        return unbound;
    }
    _bindBus(bus);
    return {};
}
inline result_t<void> RxAccessor::bind(IBus& bus)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Same refusal as the handle paths: a gate entry that is still open (an
    // Access being opened, or kept after a failed unlock) must not be dropped.
    auto unbound = _unbindAny();
    if (!unbound.has_value()) {
        return unbound;
    }
    _bindBus(bus);
    return {};
}
inline result_t<void> Accessor::bind(IBus& bus)
{
    if (!_tx._canRebind() || !_rx._canRebind()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto tx_res = _tx.bind(bus);
    if (!tx_res.has_value()) {
        return tx_res;
    }
    auto rx_res = _rx.bind(bus);
    if (!rx_res.has_value()) {
        return rx_res;
    }
    return {};
}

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

struct Bus;  // the facade, defined just below

/*!
  @brief Per-kind Traits for the shared `bus::FacadeCore` and BusView.

  UART's `Bus` shares the base spine (backend ownership + `init` +
  `close` + the query mirror). Its plain `BusView` uses the same traits for
  portable acquire identity: concrete kind `IBus`, the bus-level config base,
  the public `BusType`, kind tag, and the 2-pin
  (TX/RX) identity projection. UART has no intent / hot-swap surface,
  so the master-only Traits members are intentionally absent.
  `Bus` is forward-declared at namespace scope so `BusType` names the public
  `uart::Bus`, not a nested type.
 */
struct BusTraits {
    using IBus             = uart::IBus;
    using BusHandle        = uart::BusHandle;
    using IBusConfig       = uart::IBusConfig;
    using LogicalBusConfig = uart::LogicalBusConfig;
    using BusType          = Bus;
    template <class Policy>
    using NativeProvider = uart::NativeProvider<Policy>;

    static constexpr types::bus_kind_t KIND = types::bus_kind_t::UART;
    /*! @brief UART uses the static-backend policy: `BusView::hardwareInUse()`
               is always 0 (see spec/design/bus_accessor.md §static-backend
               policy). */
    static constexpr bool MANAGED_ALLOCATION = false;

    // The identity of a UART bus acquired by config alone is its TX/RX pin
    // pair; the controller is the provider's choice and is not part of it.
    // UART is a pins-keyed static view that does not participate in the
    // managed controller allocator.
    //
    // A controller or device is named with a native policy instead
    // (`acquire(cfg, native::managed(...))`). Such a bus has the same pin
    // key when `cfg` gives the wiring, and its binding records the native
    // resource: asking for the same pins on another controller, or for the
    // same controller on other pins, is refused with `INVALID_STATE` rather
    // than answered with the bus that happens to exist.
    static bus::ResourceKey identityFromConfig(const IBusConfig& cfg)
    {
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_tx, cfg.pin_rx});
    }
    static IBusConfig portableConfig(const LogicalBusConfig& req)
    {
        return IBusConfig{}.setPinTx(req.pin_tx).setPinRx(req.pin_rx);
    }
    static bus::ResourceKey identityFromLogical(const LogicalBusConfig& req)
    {
        return bus::ResourceKey::fromPins(KIND, {req.pin_tx, req.pin_rx});
    }
    /*! @brief Wiring rule for native policies: TX or RX (a one-way link is
               valid) names the wiring; flow-control pins alone do not. A pin
               below `-1` is invalid. */
    static bus::NativeWiring nativeWiring(const IBusConfig& cfg)
    {
        if (bus::detail::anyPinBelowUnset({cfg.pin_tx, cfg.pin_rx, cfg.pin_rts, cfg.pin_cts})) {
            return bus::NativeWiring::Invalid;
        }
        if (cfg.pin_tx >= 0 || cfg.pin_rx >= 0) {
            return bus::NativeWiring::Pins;
        }
        if (cfg.pin_rts < 0 && cfg.pin_cts < 0) {
            return bus::NativeWiring::Omitted;
        }
        return bus::NativeWiring::Invalid;
    }
    static bool configCompatible(const IBusConfig& current, const IBusConfig& requested)
    {
        return current.pin_tx == requested.pin_tx && current.pin_rx == requested.pin_rx &&
               current.pin_rts == requested.pin_rts && current.pin_cts == requested.pin_cts &&
               current.rx_buffer_size == requested.rx_buffer_size && current.tx_buffer_size == requested.tx_buffer_size;
    }
    /*! @brief Pull-registration hook (see `i2c::BusTraits::registerLocalPortable`). */
    static result_t<void> registerLocalPortable(bus::LocalBackend& backend);
};

/*!
  @brief Runtime facade for a UART bus (the unsuffixed uart::Bus).

  All of the backend spine -- the `unique_ptr`-held backend, `init`, `close`,
  and the lock-free backend-query mirror -- lives in
  `bus::FacadeCore<BusTraits>`. This derived type adds only the UART data-path
  forwards (write / read / readableBytes). The TX / RX channel locks
  (lock / unlock / lockChannel / unlockChannel and the two channel mutexes) are
  INHERITED from uart::IBus and stay on THIS facade -- the accessors contend on
  the facade's channel mutexes, the backend's stay dormant. So the 2-mutex
  channel model needs no special handling here: only the data path is delegated.
  Mirrors the i2c::Bus design without the intent / hot-swap
  extensions.
 */
struct Bus : public bus::FacadeCore<BusTraits> {
    [[nodiscard]] result_t<void> init(const IBusConfig& config);

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& b) { return beginOperationOn(b, context); });
    }

    result_t<void> endOperationBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& b) { return endOperationOn(b, context); });
    }

    result_t<size_t> writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len) override
    {
        return forwardBackend([&](IBus& b) { return writeOn(b, context, src, len); });
    }

    result_t<size_t> readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len) override
    {
        return forwardBackend([&](IBus& b) { return readOn(b, context, dst, len); });
    }

    result_t<bus::TransferTotals> transferBackend(bus::OperationContext<AccessConfig>& tx_context,
                                                  bus::OperationContext<AccessConfig>& rx_context, data::Source* src,
                                                  size_t tx_len, data::Sink* dst, size_t rx_len) override
    {
        return forwardBackend([&](IBus& b) { return transferOn(b, tx_context, rx_context, src, tx_len, dst, rx_len); });
    }

    result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& b) { return readableBytesOn(b, context); });
    }
};

/*!
  @brief Typed UART view delegating registry access to the HAL backend.

  Shares the acquire / logical-acquire / commit / close spine with every
  other kind through `bus::BusViewCore<BusTraits>` (see bus/bus_view.hpp);
  UART buses are interned by the HAL
  backend's registry keyed by physical wiring (the TX / RX pins).
  acquire(cfg) returns the bus for those pins, creating it (the facade + the
  backend selected by the build) on the first call and sharing it on later
  calls for the same wiring. The TX/RX pair identifies the bus. A single direction or backend-default routing
  may be used when supported by the provider. The public view uses the static-backend policy:
  `commitBuses(wait)` is a no-op. Logical acquire accepts hardware-compatible
  intents and follows the provider's portable acquisition contract.
 */
class BusView : public bus::BusViewCore<BusTraits> {
public:
    using bus::BusViewCore<BusTraits>::BusViewCore;
};

/*!
  @brief Non-owning UART bus group; retained for the slot-based publish/lookup
         table and the bus::BusGroup tests.
 */
using BusGroup = bus::BusGroup<IBus>;

}  // namespace lhal::v2::uart

#endif
