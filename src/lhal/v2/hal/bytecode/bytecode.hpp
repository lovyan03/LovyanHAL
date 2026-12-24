// SPDX-License-Identifier: MIT
#ifndef LHAL_BYTECODE_BYTECODE_HPP_
#define LHAL_BYTECODE_BYTECODE_HPP_

#include "bytecode_wire.hpp"
#include "../data.hpp"
#include "../data/memory.hpp"
#include "../gpio/group.hpp"
#include "../i2c/i2c.hpp"
#include "../i2s/i2s.hpp"
#include "../memory/allocator.hpp"
#include "../pdm/pdm.hpp"
#include "../spi/spi.hpp"
#include "../types.hpp"
#include "../uart/uart.hpp"

#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::remote {
class Server;
namespace detail {
class RunnerAccess;
}
}  // namespace lhal::v2::remote

// =============================================================================
// Bytecode: a compact, self-describing instruction stream that drives the
// v2 HAL (bus transfers, GPIO, delays). The authoritative spec lives in
// spec/design/bytecode.md.
//
// Primary use case: executing a script straight from a local byte array
// (e.g. a const init table) - `runner.run(ConstDataSpan{table, len})`.
// The same scripts travel over the frame codec for remote execution.
//
// Wire format ("LHAL bytecode v2"):
//   instruction : [LenVar size][opcode:1][payload:size-1]   (size includes opcode)
//   terminator  : LenVar 0 (a single 0x00); end-of-input is also a clean end
//   LenVar (LE) : 0x00-0xFC = 1 byte | 0xFD + u16 LE | 0xFE + u32 LE | 0xFF reserved
//
// Every instruction is length-prefixed and therefore skippable: an
// unknown opcode with bit7 clear is skipped (forward compatibility);
// bit7 set marks a "critical" instruction the runner must understand,
// so an unknown critical opcode aborts with PROTOCOL_ERROR.
//
// =============================================================================

/*!
  @namespace lhal::v2::bytecode
  @brief Self-describing HAL instruction stream: encoder + runner.
 */
namespace lhal::v2::bytecode {

enum class OpCode : uint8_t {
    DelayMs           = 0x81,  ///< [ms:1..4 LE]
    DelayUs           = 0x82,  ///< [us:1..4 LE]
    BusConfigure      = 0x90,  ///< [kind:1][bus_id:1][cfg payload]
    BusTransfer       = 0x91,  ///< [kind:1][bus_id:1][store_id:1][rx_len:LenVar][meta_size:1][meta][tx...]
    BusAccessBegin    = 0x92,  ///< [kind:1][bus_id:1]
    BusAccessEnd      = 0x93,  ///< [kind:1][bus_id:1]
    I2cMaskedWrite    = 0x94,  ///< [bus_id:1][reg_len:1(1..2)][reg...][mask:1][value:1] (critical)
    I2cWaitReady      = 0x95,  ///< [bus_id:1][timeout_us:u32 LE][interval_us:u32 LE]    (critical)
    SpiWriteCmdList   = 0x96,  ///< [bus_id:1][flags:1]([len:LenVar][cmd][addr][data])*[0x00] (critical)
    GpioSetMode       = 0xA0,  ///< [mode:1]([gpio_num:u16])*
    GpioWriteHigh     = 0xA1,  ///< ([gpio_num:u16])*
    GpioWriteLow      = 0xA2,  ///< ([gpio_num:u16])*
    GpioRead          = 0xA3,  ///< [store_id:1]([gpio_num:u16])*
    GpioPortRead      = 0xA4,  ///< [store_id:1][slot:1][port_index:1]
    GpioPortWrite     = 0xA5,  ///< [slot:1][port_index:1][set_mask:u32 LE][clear_mask:u32 LE]
    BusCreate         = 0xC0,  ///< [kind:1][bus_id:1][store_id:1][pin_config...]
    BusRelease        = 0xC1,  ///< [kind:1][bus_id:1]
    BusStreamTransfer = 0xC2,  ///< [kind:1][bus_id:1][stream_id:1][meta_size:1][tx_len:4LE][rx_len:4LE][meta]
    GpioSubscribe     = 0xC8,  ///< ([gpio_num:u16])*
    GpioUnsubscribe   = 0xC9,  ///< ([gpio_num:u16])*; empty = all
    GpioAllowlist     = 0x4A,  ///< ([gpio_num:u16])*
};

/*! @brief Opcode bit7: an unknown critical opcode aborts instead of being skipped. */
constexpr uint8_t kCriticalOpcodeBit = 0x80;

/*! @brief `store_id` that discards the read data instead of storing it. */
constexpr uint8_t kDiscardStoreId = 0xFF;

constexpr size_t kMaxStoreSlots = 8;  ///< Labeled response slots per runner.
constexpr size_t kMaxBusBindings =
    4;  ///< Valid bus_id range per bus kind (0..kMaxBusBindings-1); total across all kinds <= kMaxBindingSlots.

// Public BusConfigure layout constants retain their existing names.
constexpr size_t kI2CConfigSize  = bus::WireCodec<i2c::MasterAccessConfig>::kSize;
constexpr size_t kSPIConfigSize  = bus::WireCodec<spi::MasterAccessConfig>::kSize;
constexpr size_t kUARTConfigSize = bus::WireCodec<uart::AccessConfig>::kSize;
constexpr size_t kI2SConfigSize  = bus::WireCodec<i2s::AccessConfig>::kSize;
constexpr size_t kPDMConfigSize  = bus::WireCodec<pdm::AccessConfig>::kSize;

constexpr size_t kI2CConfigStallOffset             = bus::WireCodec<i2c::MasterAccessConfig>::kStallOffset;
constexpr size_t kUARTConfigFirstByteTimeoutOffset = bus::WireCodec<uart::AccessConfig>::kFirstByteTimeoutOffset;
constexpr size_t kUARTConfigInterByteTimeoutOffset = bus::WireCodec<uart::AccessConfig>::kInterByteTimeoutOffset;
constexpr size_t kUARTConfigWriteTimeoutOffset     = bus::WireCodec<uart::AccessConfig>::kWriteTimeoutOffset;
constexpr size_t kI2SConfigWriteTimeoutOffset      = bus::WireCodec<i2s::AccessConfig>::kWriteTimeoutOffset;
constexpr size_t kI2SConfigReadTimeoutOffset       = bus::WireCodec<i2s::AccessConfig>::kReadTimeoutOffset;
constexpr size_t kPDMConfigReadTimeoutOffset       = bus::WireCodec<pdm::AccessConfig>::kReadTimeoutOffset;

namespace detail {

struct RunnerBusBinding;

struct RunnerBusOps {
    lhal::v2::result_t<void> (*configure)(RunnerBusBinding& binding, data::ConstDataSpan cfg)              = nullptr;
    lhal::v2::result_t<void> (*transfer)(RunnerBusBinding& binding, data::ConstDataSpan meta, data::ConstDataSpan src,
                                         data::DataSpan dst, size_t& actual_tx_len, size_t& actual_rx_len) = nullptr;
    lhal::v2::result_t<void> (*begin_transaction)(RunnerBusBinding& binding)                               = nullptr;
    lhal::v2::result_t<void> (*end_transaction)(RunnerBusBinding& binding)                                 = nullptr;
};

struct RunnerBusBinding {
    types::bus_kind_t kind = types::bus_kind_t::Unknown;
    uint8_t bus_id         = 0;
    void* main             = nullptr;
    void* tx               = nullptr;
    void* rx               = nullptr;
    bus::IBus* bus         = nullptr;
    // Valid when the accessor is bound by a registry handle: one wire
    // reference keeps that bus from being closed while it is registered, so
    // `bus` stays valid outside an Access. Released on unregistration.
    bus::BusHandleToken pin             = {};
    const RunnerBusOps* ops             = nullptr;
    uint32_t protocol_transaction_depth = 0;
    bool spi_recovery_pending           = false;
    bus::OperationRuntime pending_interval;
    bool has_pending_interval         = false;
    bool require_pending_interval     = false;
    bool request_wait_immediate       = false;
    bool has_outcome                  = false;
    bus::TransferResult<void> outcome = bus::TransferResult<void>::success(bus::EndState::NotRun);

    bool registered() const
    {
        return ops != nullptr;
    }
    bool matches(types::bus_kind_t k, uint8_t b) const
    {
        return registered() && kind == k && bus_id == b;
    }
    void clear()
    {
        kind                       = types::bus_kind_t::Unknown;
        bus_id                     = 0;
        main                       = nullptr;
        tx                         = nullptr;
        rx                         = nullptr;
        bus                        = nullptr;
        pin                        = {};
        ops                        = nullptr;
        protocol_transaction_depth = 0;
        spi_recovery_pending       = false;
        has_pending_interval       = false;
        require_pending_interval   = false;
        request_wait_immediate     = false;
        has_outcome                = false;
        outcome                    = bus::TransferResult<void>::success(bus::EndState::NotRun);
    }
};

}  // namespace detail

namespace detail {

/*!
  @brief Size of the SPI transfer meta carried by `BusTransfer` and
         `BusStreamTransfer`.

  Byte 15 carries the per-call phase-width override (bit 7 = override,
  bits 0-5 = command/address/data widths, 2 bits each) so a server applies
  the same effective widths as the caller.
 */
constexpr size_t kSPIMetaSize = 16;

/*! @brief Encode SPI transfer meta. `dst` must have room for `kSPIMetaSize` bytes. */
void encodeSpiMeta(uint8_t* dst, const spi::TransferDesc& desc);

}  // namespace detail

/*!
  @brief Builds bytecode instructions into a `data::Sink`.

  One Sink target covers both shapes: a `MemorySink` builds a local
  byte array, a `StreamSink` (over a UART TX accessor) streams the
  script out as it is encoded. Each instruction is reserved, built in
  place, and committed as a unit; a Sink that cannot lend the whole
  instruction yields `CLOSED` (sink closed) or `BUFFER_OVERFLOW`.
 */
class BytecodeEncoder {
public:
    explicit BytecodeEncoder(data::Sink& dst) : _sink{&dst}
    {
    }

    lhal::v2::result_t<void> delayMs(uint32_t ms);
    lhal::v2::result_t<void> delayUs(uint32_t us);
    lhal::v2::result_t<void> i2cMaskedWrite(uint8_t bus_id, data::ConstDataSpan reg, uint8_t mask, uint8_t value);
    lhal::v2::result_t<void> i2cWaitReady(uint8_t bus_id, uint32_t timeout_us, uint32_t interval_us);
    lhal::v2::result_t<void> spiWriteCmdList(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs,
                                             data::ConstDataSpan entries);

    [[nodiscard]] lhal::v2::result_t<void> configure(uint8_t bus_id, const i2c::MasterAccessConfig& cfg);
    [[nodiscard]] lhal::v2::result_t<void> configure(uint8_t bus_id, const spi::MasterAccessConfig& cfg);
    [[nodiscard]] lhal::v2::result_t<void> configure(uint8_t bus_id, const uart::AccessConfig& cfg);
    /*! @brief Raw form: `cfg_bytes` is an already-serialized config blob for `kind`. */
    [[nodiscard]] lhal::v2::result_t<void> configure(types::bus_kind_t kind, uint8_t bus_id,
                                                     data::ConstDataSpan cfg_bytes);
    /*! @brief Configure registered I2S stream accessors (TX/RX). */
    [[nodiscard]] lhal::v2::result_t<void> configure(uint8_t bus_id, const i2s::AccessConfig& cfg);
    [[nodiscard]] lhal::v2::result_t<void> configure(uint8_t bus_id, const pdm::AccessConfig& cfg);
    /*! @brief Older spellings of the I2S / PDM `configure` overloads. */
    lhal::v2::result_t<void> i2sConfig(uint8_t bus_id, const i2s::AccessConfig& cfg)
    {
        return configure(bus_id, cfg);
    }
    lhal::v2::result_t<void> pdmConfig(uint8_t bus_id, const pdm::AccessConfig& cfg)
    {
        return configure(bus_id, cfg);
    }

    lhal::v2::result_t<void> transfer(uint8_t bus_id, const i2c::TransferDesc& desc, data::ConstDataSpan src,
                                      size_t rx_len, uint8_t store_id = kDiscardStoreId);
    lhal::v2::result_t<void> transfer(uint8_t bus_id, const spi::TransferDesc& desc, data::ConstDataSpan src,
                                      size_t rx_len, uint8_t store_id = kDiscardStoreId);
    /*! @brief UART transfer: write `src`, then read up to `rx_len` bytes. */
    lhal::v2::result_t<void> uartTransfer(uint8_t bus_id, data::ConstDataSpan src, size_t rx_len,
                                          uint8_t store_id = kDiscardStoreId);

    lhal::v2::result_t<void> streamTransfer(types::bus_kind_t kind, uint8_t bus_id, uint8_t stream_id, uint32_t tx_len,
                                            uint32_t rx_len, data::ConstDataSpan meta);

    lhal::v2::result_t<void> gpioSetMode(types::gpio_mode_t mode, const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> gpioWriteHigh(const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> gpioWriteLow(const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> gpioRead(uint8_t store_id, const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> gpioPortRead(uint8_t store_id, types::gpio_slot_t slot, uint8_t port_index);
    lhal::v2::result_t<void> gpioPortWrite(types::gpio_slot_t slot, uint8_t port_index, uint32_t set_mask,
                                           uint32_t clear_mask);
    lhal::v2::result_t<void> gpioSubscribe(const types::gpio_number_t* pins, size_t count);
    /*! @brief `count == 0` encodes "unsubscribe all". */
    lhal::v2::result_t<void> gpioUnsubscribe(const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> busCreate(types::bus_kind_t kind, uint8_t bus_id, uint8_t store_id,
                                       data::ConstDataSpan pin_config);
    lhal::v2::result_t<void> busRelease(types::bus_kind_t kind, uint8_t bus_id);

    lhal::v2::result_t<void> busAccessBegin(types::bus_kind_t kind, uint8_t bus_id);
    lhal::v2::result_t<void> busAccessEnd(types::bus_kind_t kind, uint8_t bus_id);

    /*! @brief Write the explicit script terminator (LenVar 0). */
    lhal::v2::result_t<void> end(void);

private:
    // Reserve one whole instruction, write the size prefix + opcode,
    // and expose the payload area. Committed by emit().
    lhal::v2::result_t<data::DataSpan> beginInstruction(OpCode opcode, size_t payload_size);
    lhal::v2::result_t<void> emit(void);

    data::Sink* _sink  = nullptr;
    size_t _instr_size = 0;
};

/*! @brief Outcome of one non-blocking `BytecodeRunner::step()` call. */
enum class StepState : uint8_t {
    Done,
    Pending,
    Error,
};

struct StepResult {
    StepState state      = StepState::Done;
    error::error_t error = error::error_t::OK;
    uint64_t wait_us     = 0;
    size_t consumed      = 0;
};

/*!
  @brief Non-copyable execution cursor for non-blocking `BytecodeRunner::step()`.

  Separating cursor state from `BytecodeRunner` keeps the runner reusable and
  avoids carrying per-script timing state on synchronous paths.
 */
struct BytecodeExecution {
    enum class WaitKind : uint8_t { None, Delay, I2cWaitReady };

    BytecodeExecution()                                    = default;
    BytecodeExecution(const BytecodeExecution&)            = delete;
    BytecodeExecution& operator=(const BytecodeExecution&) = delete;

    bool active() const
    {
        return active_;
    }

    size_t offset() const
    {
        return offset_;
    }

private:
    friend class BytecodeRunner;

    data::ConstDataSpan script_{};
    size_t offset_          = 0;
    size_t next_offset_     = 0;
    WaitKind wait_kind_     = WaitKind::None;
    uint64_t deadline_us_   = 0;
    uint64_t next_probe_us_ = 0;
    uint32_t interval_us_   = 0;
    uint8_t wait_bus_id_    = 0;
    bool active_            = false;
};

/*!
  @brief Executes a bytecode script against registered v2 HAL targets.

  Local execution is the primary path: `run(ConstDataSpan)` executes a
  script straight out of a byte array. `run(data::Source&)` executes from
  any Source. Dispatch targets are registered up front. Read results land
  in labeled store slots and are cleared at the start of each `run`.

  The runner stops at the first failing instruction. `lastOffset()` identifies
  that instruction. Unknown non-critical opcodes are skipped and counted,
  while unknown critical opcodes fail with `PROTOCOL_ERROR`.
 */
class BytecodeRunner {
public:
    using delay_fn_t = void (*)(uint32_t ms);

    explicit BytecodeRunner(memory::Allocator& alloc = memory::defaultAllocator()) : _alloc{&alloc}
    {
    }
    //! Drops the registry references held for handle-bound accessors (see `registerI2C`).
    ~BytecodeRunner();
    BytecodeRunner(const BytecodeRunner&)            = delete;
    BytecodeRunner& operator=(const BytecodeRunner&) = delete;

    /*!
      @name Bus accessor registration.

      The accessor must outlive its registration. An accessor bound to a bus
      by reference must stay bound to a live bus for as long as it is
      registered. An accessor bound by a registry handle is registered only
      while that handle names an open bus (`CLOSED` / `INVALID_ARGUMENT`
      otherwise); the runner then holds one registry reference on the bus, so
      closing it returns `BUSY` until the accessor is unregistered or the
      runner is destroyed. Rebinding a registered accessor is not supported:
      unregister it first.
      @{
     */
    lhal::v2::result_t<void> registerI2C(uint8_t bus_id, i2c::MasterAccessor& acc);
    /// Each connection needs its own SPI accessor, even for a shared bus.
    lhal::v2::result_t<void> registerSPI(uint8_t bus_id, spi::MasterAccessor& acc);
    [[nodiscard]] lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::Accessor& acc);
    /// One-direction UART bindings: the missing direction returns `UNSUPPORTED`.
    [[nodiscard]] lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::TxAccessor& acc);
    [[nodiscard]] lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::RxAccessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::Accessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::TxAccessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::RxAccessor& acc);
    lhal::v2::result_t<void> registerPDM(uint8_t bus_id, pdm::RxAccessor& acc);
    /*! @} */
    void setGPIOGroup(gpio::GPIOGroup& group)
    {
        _gpio_group = &group;
    }
    /*! @brief Replace the delay backend (default: `lhal::v2::runtime::delayMs`). */
    void setDelayFn(delay_fn_t fn)
    {
        _delay_fn = fn;
    }
    /*! @brief Replace the microsecond delay backend (default: `lhal::v2::runtime::delayUs`). */
    void setDelayUsFn(delay_fn_t fn)
    {
        _delay_us_fn = fn;
    }

    void unregisterI2C(uint8_t bus_id);
    void unregisterSPI(uint8_t bus_id);
    void unregisterUART(uint8_t bus_id);
    void unregisterI2S(uint8_t bus_id);
    void unregisterPDM(uint8_t bus_id);

    /*! @brief Execute from any Source. Returns the consumed byte count. */
    lhal::v2::result_t<size_t> run(data::Source& script);
    /*! @brief Execute straight from a local byte array. */
    lhal::v2::result_t<size_t> run(data::ConstDataSpan script);
    /*! @brief Initialize non-blocking execution over a borrowed local byte array. */
    void start(BytecodeExecution& exec, data::ConstDataSpan script);
    /*! @brief Advance non-blocking execution until completion, failure, or a timed wait. */
    StepResult step(BytecodeExecution& exec, uint64_t now_us);

    /*! @brief Stored bytes for `store_id`; empty span when the slot is unused. */
    data::ConstDataSpan storedData(uint8_t store_id) const;
    size_t storedCount(void) const;
    /*! @brief store_id of the i-th used slot (i < storedCount()). */
    uint8_t storedIdAt(size_t index) const;
    void clearStored(void);
    /*! @brief Byte offset of the most recently dispatched or failed instruction. */
    size_t lastOffset(void) const
    {
        return _last_offset;
    }
    /*! @brief Unknown non-critical instructions skipped by the last run. */
    size_t unknownSkipped(void) const
    {
        return _unknown_skipped;
    }

    enum class ExtensionStatus : uint8_t { Unhandled, Handled };
    using opcode_ext_fn_t = lhal::v2::result_t<ExtensionStatus> (*)(void* ctx, uint8_t opcode,
                                                                    data::ConstDataSpan payload);
    void setExtensionHandler(opcode_ext_fn_t fn, void* ctx)
    {
        _opcode_ext_fn  = fn;
        _opcode_ext_ctx = ctx;
    }

private:
    friend class lhal::v2::remote::Server;
    friend class lhal::v2::remote::detail::RunnerAccess;

    /*!
      @name Subscription / event hooks (the remote push machinery).

      The runner carries no subscription state itself; it only routes
      the opcodes. `GpioSubscribe` / `GpioUnsubscribe` dispatch to the
      subscribe handler (`subscribe` argument tells which; pins may be
      empty for "unsubscribe all") and fail with `UNSUPPORTED` when no
      handler is installed.
      @{
     */
    using gpio_subscribe_fn_t = lhal::v2::result_t<void> (*)(void* ctx, bool subscribe,
                                                             const types::gpio_number_t* pins, size_t count);
    using gpio_mode_fn_t = lhal::v2::result_t<void> (*)(void* ctx, types::gpio_number_t pin, types::gpio_mode_t mode);

    void setGpioSubscribeHandler(gpio_subscribe_fn_t fn, void* ctx)
    {
        _gpio_subscribe_fn  = fn;
        _gpio_subscribe_ctx = ctx;
    }
    void setGpioModeHandler(gpio_mode_fn_t fn, void* ctx)
    {
        _gpio_mode_fn  = fn;
        _gpio_mode_ctx = ctx;
    }

    /*!
      @name Dynamic bus lifecycle hooks (BusCreate / BusRelease opcodes).

      The handler receives `create=true` for BusCreate (pin_config carries
      the kind-specific payload) and `create=false` for BusRelease
      (pin_config is empty). Returns `UNSUPPORTED` when no handler is
      installed. The handler is expected to call `registerI2C` / etc. on
      success (and `unregisterI2C` / etc. on release).
      @{
     */
    using bus_create_fn_t = lhal::v2::result_t<void> (*)(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                                         data::ConstDataSpan pin_config);

    void setBusCreateHandler(bus_create_fn_t fn, void* ctx)
    {
        _bus_create_fn  = fn;
        _bus_create_ctx = ctx;
    }

    static constexpr size_t kMaxBusCapabilitiesRecordSize = 128;
    using bus_caps_encode_fn_t = lhal::v2::result_t<size_t> (*)(void* ctx, const bus::BusCapabilities& caps,
                                                                data::DataSpan out,
                                                                std::optional<bus::WaitFor> i2c_max_stall);
    void setBusCapabilitiesEncoder(bus_caps_encode_fn_t fn, void* ctx)
    {
        _bus_caps_encode_fn  = fn;
        _bus_caps_encode_ctx = ctx;
    }

    struct StreamTransferDesc {
        types::bus_kind_t kind;
        uint8_t bus_id;
        uint8_t stream_id;
        uint32_t tx_len;
        uint32_t rx_len;
        data::ConstDataSpan meta;
    };

    using stream_transfer_fn_t = lhal::v2::result_t<void> (*)(void* ctx, const StreamTransferDesc& desc);

    void setStreamTransferHandler(stream_transfer_fn_t fn, void* ctx)
    {
        _stream_transfer_fn  = fn;
        _stream_transfer_ctx = ctx;
    }

    /*!
      @brief Clamp receive limits reported for registered buses.

      A transport owner uses this to project its own per-request ceiling into
      both static and dynamically-created capability records. The runner does
      not impose a ceiling unless this is called.
     */
    void setCapabilityRxCeiling(uint32_t bytes)
    {
        _capability_rx_ceiling     = bytes;
        _has_capability_rx_ceiling = true;
    }

    using gpio_allowlist_fn_t = lhal::v2::result_t<void> (*)(void* ctx, const types::gpio_number_t* pins, size_t count);

    void setGpioAllowlistHandler(gpio_allowlist_fn_t fn, void* ctx)
    {
        _gpio_allowlist_fn  = fn;
        _gpio_allowlist_ctx = ctx;
    }
    /*! @} */

    // Borrow non-owning bus bindings from a primary Server runner so a worker
    // can execute independent bus transfers concurrently without duplicating
    // registry handle pins.
    void borrowBindingsFrom(const BytecodeRunner& primary)
    {
        for (size_t i = 0; i < kMaxBindingSlots; ++i) {
            _bindings[i].clear();
            const auto& src = primary._bindings[i];
            if (!src.registered()) continue;
            _bindings[i].kind                       = src.kind;
            _bindings[i].bus_id                     = src.bus_id;
            _bindings[i].main                       = src.main;
            _bindings[i].tx                         = src.tx;
            _bindings[i].rx                         = src.rx;
            _bindings[i].bus                        = src.bus;
            _bindings[i].ops                        = src.ops;
            _bindings[i].protocol_transaction_depth = src.protocol_transaction_depth;
            _bindings[i].spi_recovery_pending       = src.spi_recovery_pending;
            _bindings[i].require_pending_interval   = src.require_pending_interval;
            // Deliberately keep pin invalid: primary retains registry ownership.
        }
        _gpio_group                = primary._gpio_group;
        _delay_fn                  = primary._delay_fn;
        _delay_us_fn               = primary._delay_us_fn;
        _interval_cap              = primary._interval_cap;
        _capability_rx_ceiling     = primary._capability_rx_ceiling;
        _has_capability_rx_ceiling = primary._has_capability_rx_ceiling;
    }

    int findBindingSlot(types::bus_kind_t kind, uint8_t bus_id) const
    {
        for (size_t i = 0; i < kMaxBindingSlots; ++i) {
            if (_bindings[i].matches(kind, bus_id)) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    bool hasOpenTransaction(types::bus_kind_t kind, uint8_t bus_id) const
    {
        const int slot = findBindingSlot(kind, bus_id);
        return slot >= 0 && _bindings[static_cast<size_t>(slot)].protocol_transaction_depth > 0;
    }

    /*! @brief True when any binding sharing this target's physical bus (itself included) has an open transaction. */
    bool hasOpenTransactionOnSharedBus(types::bus_kind_t kind, uint8_t bus_id) const;
    /*! @brief Bit i set for each binding slot sharing this target's physical bus (itself included); 0 when
     * unregistered. */
    uint32_t sharingSlotMask(types::bus_kind_t kind, uint8_t bus_id) const;
    /*! @brief Adopt a worker-local runner's SPI recovery flag for one binding.
     *
     * The worker's implicit begin is the only place a Stuck ending can
     * latch recovery-pending; the borrowed binding copy would otherwise
     * discard it with the local runner, and a later explicit End on this
     * (primary) runner would refuse recovery as INVALID_STATE.
     */
    void adoptRecoveryStateFrom(const BytecodeRunner& worker, types::bus_kind_t kind, uint8_t bus_id)
    {
        const int slot = findBindingSlot(kind, bus_id);
        if (slot < 0) {
            return;
        }
        const int worker_slot = worker.findBindingSlot(kind, bus_id);
        if (worker_slot < 0) {
            return;
        }
        _bindings[static_cast<size_t>(slot)].spi_recovery_pending =
            worker._bindings[static_cast<size_t>(worker_slot)].spi_recovery_pending;
    }
    /*! @brief True when both registered targets resolve to one physical bus. */
    bool sharesPhysicalBus(types::bus_kind_t kind, uint8_t lhs_bus_id, uint8_t rhs_bus_id) const
    {
        if (lhs_bus_id == rhs_bus_id) {
            return findBindingSlot(kind, lhs_bus_id) >= 0;
        }
        const int rhs_slot = findBindingSlot(kind, rhs_bus_id);
        return rhs_slot >= 0 && ((sharingSlotMask(kind, lhs_bus_id) >> rhs_slot) & 1u) != 0;
    }

    void setIntervalCap(bus::WaitFor cap)
    {
        _interval_cap = cap;
    }
    void setRequestWait(bus::Wait wait);
    void setRequestWait(bus::Wait wait, uint64_t received_us);

    /*!
      @brief Emit the current store slots and execution result as a response.
     */
    lhal::v2::result_t<void> writeResponse(data::Sink& dst, lhal::v2::error::error_t status);
    bool hasBinding(types::bus_kind_t kind, uint8_t bus_id) const;
    /*! @brief Allocation-free capability snapshot of one registered Bus. */
    lhal::v2::result_t<bus::BusCapabilities> busCapabilities(types::bus_kind_t kind, uint8_t bus_id) const;
    result_t<bus::WaitFor> i2cMaxStallLimit(uint8_t bus_id) const;
    result_t<bus::Wait> pendingInterval(types::bus_kind_t kind, uint8_t bus_id) const;
    result_t<bus::Wait> i2sWriteTimeout(uint8_t bus_id) const;
    bus::TransferResult<void> executionOutcome(error::error_t status) const;
    lhal::v2::result_t<void> streamTransferChunk(types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan meta,
                                                 data::ConstDataSpan src, data::DataSpan dst, size_t& actual_tx_len,
                                                 size_t& actual_rx_len, const bus::Wait* continuation_wait = nullptr,
                                                 bool wait_immediate = false);
    /*! @brief Read a later UART stream chunk using inter-byte timeout as its initial wait. */
    lhal::v2::result_t<void> uartReadContinuationChunk(uint8_t bus_id, data::DataSpan dst, size_t& actual_rx_len,
                                                       const bus::Wait* continuation_wait = nullptr,
                                                       bool wait_immediate                = false);
    /*! @brief Non-blocking I2S TX chunk write (write_timeout = 0) so shared wire polling never blocks on full DMA. */
    lhal::v2::result_t<void> i2sWriteNonBlockingChunk(uint8_t bus_id, data::ConstDataSpan src, size_t& actual_tx_len,
                                                      const bus::Wait* continuation_wait = nullptr,
                                                      bool wait_immediate                = false);

    static constexpr size_t kMaxBindingSlots = 8;  ///< Total registered bindings shared across all bus kinds.

    // Stream transport seam used by higher-level streaming servers.
    spi::MasterAccessor* spiStreamAccessor(uint8_t bus_id) const;
    result_t<spi::MasterAccessor*> startSpiStream(uint8_t bus_id, data::ConstDataSpan meta, data::Source& source,
                                                  size_t tx_len, bool& owned_access);
    bus::EndResult finishSpiStream(uint8_t bus_id, spi::MasterAccessor& accessor, error::error_t drain_error);
    i2c::MasterAccessor* i2cStreamAccessor(uint8_t bus_id) const;
    bool hasPendingInterval(types::bus_kind_t kind, uint8_t bus_id) const;
    result_t<i2c::MasterAccessor*> startI2cStream(uint8_t bus_id, data::ConstDataSpan meta, data::Source& source,
                                                  size_t tx_len, bool& owned_access);
    bus::EndResult finishI2cStream(i2c::MasterAccessor& accessor, bool owned_access);
    result_t<void> executeI2cBufferedStream(uint8_t bus_id, data::ConstDataSpan meta, data::ConstDataSpan tx,
                                            bus::Wait admission_wait, bool has_receipt, bool admission_wait_immediate,
                                            size_t& actual_tx_len);

    bool bindingsSharePhysicalBus(const detail::RunnerBusBinding& lhs, const detail::RunnerBusBinding& rhs) const;

    struct Slot {
        uint8_t id = kDiscardStoreId;
        size_t len = 0;
        memory::TempBuffer buf;
    };

    lhal::v2::result_t<Slot*> allocStore(uint8_t store_id, size_t size);

    lhal::v2::result_t<void> dispatch(uint8_t opcode, data::ConstDataSpan payload);
    lhal::v2::result_t<void> opDelay(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opDelayUs(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opI2cMaskedWrite(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opI2cWaitReady(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opSpiWriteCmdList(data::ConstDataSpan payload);
    bool hasAnyOpenTransaction() const;
    result_t<bool> probeI2cAckOnce(uint8_t bus_id);
    lhal::v2::result_t<void> opBusConfigure(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusTransfer(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusStreamTransfer(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opGpio(uint8_t opcode, data::ConstDataSpan payload);
    lhal::v2::result_t<void> opGpioSubscribe(uint8_t opcode, data::ConstDataSpan payload);
    lhal::v2::result_t<void> opGpioAllowlist(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opGpioPortRead(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opGpioPortWrite(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusCreate(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusRelease(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusAccessBegin(data::ConstDataSpan payload);
    lhal::v2::result_t<void> opBusAccessEnd(data::ConstDataSpan payload);

    // Shared instruction loop behind run(); state resets stay in the entry point.
    lhal::v2::result_t<size_t> runLoop(data::Source& script);
    detail::RunnerBusBinding* binding(types::bus_kind_t kind, uint8_t bus_id);
    const detail::RunnerBusBinding* binding(types::bus_kind_t kind, uint8_t bus_id) const;
    // Takes over `pin` (a wire reference already counted, or an invalid
    // token): released here when the registration fails.
    lhal::v2::result_t<void> registerBinding(types::bus_kind_t kind, uint8_t bus_id, const detail::RunnerBusOps& ops,
                                             void* main, void* tx, void* rx, bus::IBus* bus, bus::BusHandleToken pin);
    void unregisterBinding(types::bus_kind_t kind, uint8_t bus_id);

    memory::Allocator* _alloc                            = nullptr;
    detail::RunnerBusBinding _bindings[kMaxBindingSlots] = {};
    gpio::GPIOGroup* _gpio_group                         = nullptr;
    delay_fn_t _delay_fn                                 = nullptr;  // nullptr -> lhal::v2::runtime::delayMs
    delay_fn_t _delay_us_fn                              = nullptr;  // nullptr -> lhal::v2::runtime::delayUs
    gpio_subscribe_fn_t _gpio_subscribe_fn               = nullptr;
    void* _gpio_subscribe_ctx                            = nullptr;
    gpio_mode_fn_t _gpio_mode_fn                         = nullptr;
    void* _gpio_mode_ctx                                 = nullptr;

    bus_create_fn_t _bus_create_fn           = nullptr;
    void* _bus_create_ctx                    = nullptr;
    bus_caps_encode_fn_t _bus_caps_encode_fn = nullptr;
    void* _bus_caps_encode_ctx               = nullptr;
    stream_transfer_fn_t _stream_transfer_fn = nullptr;
    void* _stream_transfer_ctx               = nullptr;
    uint32_t _capability_rx_ceiling          = 0;
    bool _has_capability_rx_ceiling          = false;
    gpio_allowlist_fn_t _gpio_allowlist_fn   = nullptr;
    void* _gpio_allowlist_ctx                = nullptr;
    opcode_ext_fn_t _opcode_ext_fn           = nullptr;
    void* _opcode_ext_ctx                    = nullptr;

    Slot _slots[kMaxStoreSlots];
    std::optional<bus::WaitFor> _interval_cap;
    std::optional<bus::Wait> _request_wait;
    uint64_t _request_received_us                = 0;
    bool _request_wait_immediate                 = false;
    bool _has_execution_outcome                  = false;
    bus::TransferResult<void> _execution_outcome = bus::TransferResult<void>::success(bus::EndState::NotRun);
    size_t _last_offset                          = 0;
    size_t _unknown_skipped                      = 0;
};

}  // namespace lhal::v2::bytecode

#endif
