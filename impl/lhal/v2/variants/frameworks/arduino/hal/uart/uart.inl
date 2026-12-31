// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL

#include "lhal/v2/variants/frameworks/arduino/hal/uart/uart.hpp"

#if defined(ARDUINO)

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/resource_domain.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstdint>
#include <new>
#include <type_traits>
#include <utility>

namespace lhal::v2::uart {

namespace {
namespace impl_arduino {

constexpr uint16_t kNativeStreamProvider         = 0x0301;
constexpr uint16_t kNativeHardwareSerialProvider = 0x0302;

bus::BindingDescriptor makeNativeBinding(const IBusConfig& cfg, bus::NativeToken token, uint16_t provider)
{
    bus::BindingDescriptor binding;
    binding.provider    = provider;
    binding.ownership   = bus::Ownership::Borrowed;
    binding.native_kind = bus::NativeBindingKind::Native;
    binding.native      = token;
    binding.config_primary =
        static_cast<uint16_t>(cfg.pin_tx) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_rx)) << 16u);
    binding.config_secondary =
        static_cast<uint16_t>(cfg.pin_rts) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_cts)) << 16u);
    return binding;
}

bool borrowedSerialReady(::Stream& stream, bool hardware_serial)
{
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266)
    if (hardware_serial) {
        return static_cast<bool>(static_cast<::HardwareSerial&>(stream));
    }
#else
    (void)stream;
    (void)hardware_serial;
#endif
    return true;
}

template <class Port, class = void>
constexpr bool hasWriteCapacity = false;

template <class Port>
constexpr bool
    hasWriteCapacity<Port, std::void_t<decltype(static_cast<int>(std::declval<Port&>().availableForWrite()))>> = true;

// Whether `Port` declares the query itself instead of inheriting a default one.
template <class Class, class Result>
Class* declaringClass(Result (Class::*)());
template <class Class, class Result>
Class* declaringClass(Result (Class::*)() const);

template <class Port, class = void>
constexpr bool declaresWriteSpace = false;

template <class Port>
constexpr bool declaresWriteSpace<Port, std::void_t<decltype(declaringClass(&Port::availableForWrite))>> =
    std::is_same_v<decltype(declaringClass(&Port::availableForWrite)), Port*>;

// Free TX space as the port reports it. Print's default implementation returns
// 0 at all times, so 0 alone does not tell a full buffer from a port that does
// not report its space (TCP clients, files, the UARTs of some cores).
// The port types are template parameters so that a core without the query on
// one of them never instantiates the call.
template <class StreamType = ::Stream, class SerialType = ::HardwareSerial>
int reportedWriteSpace(StreamType& stream, bool hardware_serial)
{
    if constexpr (hasWriteCapacity<StreamType>) {
        return stream.availableForWrite();
    } else if constexpr (hasWriteCapacity<SerialType>) {
        // Some cores only expose the buffer query on the hardware UART type.
        if (hardware_serial) return static_cast<SerialType&>(stream).availableForWrite();
    }
    (void)stream;
    (void)hardware_serial;
    return 0;
}

}  // namespace impl_arduino
}  // namespace

result_t<void> Bus_arduino::teardown(void)
{
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};

    _serial        = nullptr;
    _hw_serial     = false;
    _reports_space = false;
    resetReadDrainState();
    return {};
}

bus::CloseOutcome Bus_arduino::closeBackend(void)
{
    auto closed = teardown();
    if (!closed.has_value()) {
        return bus::CloseOutcome::noMutation(closed.error());
    }
    return bus::CloseOutcome::success();
}

uint32_t Bus_arduino::reconfigSkips()
{
    return 0;  // All Arduino UART resources are configured by their owners.
}

result_t<void> Bus_arduino::adoptBorrowedNative(::Stream& stream, bool hardware_serial, const IBusConfig& config)
{
    auto initialized = initBorrowedDirect(config, stream, hardware_serial);
    if (!initialized.has_value()) {
        return initialized;
    }
    return {};
}

result_t<void> Bus_arduino::initBorrowedDirect(const IBusConfig& config, ::Stream& stream, bool hardware_serial)
{
    // The borrowed stream was set up by its owner: no pin of the local device
    // is resolved here, so this entry does not wait for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!impl_arduino::borrowedSerialReady(stream, hardware_serial)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    _config    = config;
    _serial    = &stream;
    _hw_serial = hardware_serial;
    // A UART type with its own query reports its space even if it is full of
    // earlier output now. Otherwise only a positive value tells.
    _reports_space = (hardware_serial && impl_arduino::declaresWriteSpace<::HardwareSerial>) ||
                     impl_arduino::reportedWriteSpace(stream, hardware_serial) > 0;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        _serial = nullptr;
        return initialized;
    }
    return {};
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::HardwareSerial> policy)
{
    return initBorrowedDirect(config, policy.resource(), true);
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::Stream> policy)
{
    return initBorrowedDirect(config, policy.resource(), false);
}

result_t<bus::BusHandleToken> Bus_arduino::acquireBorrowed(bus::IHalBackend& backend, const IBusConfig& cfg,
                                                           ::Stream& stream, bool hardware_serial, uint16_t provider,
                                                           bool* created)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // One pin of a required pair (or a similar partial wiring) is a caller
    // error; reject it before looking at the native object.
    if (BusTraits::nativeWiring(cfg) == bus::NativeWiring::Invalid) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!impl_arduino::borrowedSerialReady(stream, hardware_serial)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto claimed = domain->claimNative(bus::NativeIdentity::single(
        bus::NativeIdentityKind::ObjectAddress, static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&stream))));
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus.
    bus::NativeClaim claim = std::move(claimed.value());
    auto key = bus::detail::nativePrimaryKey<BusTraits>(cfg, claim.token(), bus::NativeIdentityKind::ObjectAddress);
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    const auto binding = impl_arduino::makeNativeBinding(cfg, claim.token(), provider);
    auto acquired      = bus::detail::acquireInBackendDomain(
        backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() {
            return bus::makeNativeFacade<Bus, Bus_arduino, IBus, IBusConfig>(
                backend.localResources(), cfg,
                [&](Bus_arduino& concrete) { return concrete.adoptBorrowedNative(stream, hardware_serial, cfg); });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::HardwareSerial>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Borrowed<::HardwareSerial> policy, bool* created)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), true,
                                        impl_arduino::kNativeHardwareSerialProvider, created);
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::Stream>>::acquire(bus::IHalBackend& backend,
                                                                                  const IBusConfig& cfg,
                                                                                  native::Borrowed<::Stream> policy,
                                                                                  bool* created)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), false, impl_arduino::kNativeStreamProvider,
                                        created);
}

result_t<void> Bus_arduino::beginOperationBackend(bus::OperationContext<uart::AccessConfig>&)
{
    // The lending code owns the line configuration. Read and write waits
    // are enforced by the HAL without changing the Stream timeout.
    if (_serial == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return {};
}

result_t<void> Bus_arduino::endOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    if (context.runtime.mode != bus::OperationMode::Tx) {
        context.runtime.ending = bus::EndState::NotRun;
        return {};
    }

    if (_serial != nullptr) {
        _serial->flush();
    }
    context.runtime.ending = bus::EndState::Released;
    return {};
}

result_t<size_t> Bus_arduino::rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    if (len == 0) return size_t{0};
    if (timeout_ms == types::TIMEOUT_FOREVER) {
        // The core may wait for space itself, so it gets everything at once.
        size_t written = _serial->write(data, len);
        while (written == 0) {
            delay(1);
            written = _serial->write(data, len);
        }
        return written;
    }

    const uint32_t started_ms = millis();
    do {
        const int available = impl_arduino::reportedWriteSpace(*_serial, _hw_serial);
        if (available > 0) {
            _reports_space       = true;
            const size_t written = _serial->write(data, std::min(len, static_cast<size_t>(available)));
            if (written != 0) return written;
        } else if (!_reports_space) {
            // Waiting for a space report that never comes would fail every
            // write, so the core owns the wait on such a port.
            const size_t written = _serial->write(data, len);
            if (written != 0) return written;
        }
        if (bus::remainingTimeout(started_ms, timeout_ms, millis()) == 0) break;
        delay(1);
    } while (bus::remainingTimeout(started_ms, timeout_ms, millis()) != 0);
    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
}

result_t<size_t> Bus_arduino::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    const uint32_t start = millis();
    // TIMEOUT_FOREVER is not a finite deadline (as in rawWrite above).
    const bool forever = timeout_ms == types::TIMEOUT_FOREVER;
    int available      = _serial->available();
    while (available <= 0) {
        if (!forever && millis() - start >= timeout_ms) {
            return static_cast<size_t>(0);
        }
        delay(1);
        available = _serial->available();
    }
    // Read only the snapshot that is already available: Stream offers no
    // portable non-blocking bulk read, so this keeps the wait out of the
    // copy loop without calling methods a core may not provide.
    const size_t snapshot = static_cast<size_t>(available);
    const size_t target   = len < snapshot ? len : snapshot;
    size_t count          = 0;
    while (count < target) {
        const int value = _serial->read();
        if (value < 0) {
            break;
        }
        buf[count++] = static_cast<uint8_t>(value);
    }
    return count;
}

result_t<size_t> Bus_arduino::rawReadableBytes()
{
    // Some ports report a negative count while they are not started.
    const int available = _serial->available();
    return available > 0 ? static_cast<size_t>(available) : size_t{0};
}

result_t<size_t> Bus_arduino::writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                           size_t len)
{
    auto result = Bus_streaming::writeBackend(context, src, len);
    return result;
}

result_t<size_t> Bus_arduino::readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                          size_t len)
{
    return Bus_streaming::readBackend(context, dst, len);
}

result_t<size_t> Bus_arduino::readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    return Bus_streaming::readableBytesBackend(context);
}

}  // namespace lhal::v2::uart

#endif

#endif
