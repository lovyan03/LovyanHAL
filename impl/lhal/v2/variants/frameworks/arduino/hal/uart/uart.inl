// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_INL

#include "lhal/v2/variants/frameworks/arduino/hal/uart/uart.hpp"

#if defined(ARDUINO)

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/resource_domain.hpp"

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

template <class Port>
result_t<size_t> writeWithTimeout(Port& serial, const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    auto& stream = static_cast<::Stream&>(serial);
    if constexpr (hasWriteCapacity<Port>) {
        const uint32_t started_ms = millis();
        do {
            const int available = serial.availableForWrite();
            if (available > 0) {
                const size_t written = stream.write(data, std::min(len, static_cast<size_t>(available)));
                if (written != 0) return written;
            }
            if (bus::remainingTimeout(started_ms, timeout_ms, millis()) == 0) break;
            delay(1);
        } while (bus::remainingTimeout(started_ms, timeout_ms, millis()) != 0);
    } else {
        // The core owns the wait when its stream cannot report TX buffer space.
        const size_t written = stream.write(data, len);
        if (written != 0) return written;
    }
    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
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

    _serial    = nullptr;
    _hw_serial = false;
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
    _config          = config;
    _serial          = &stream;
    _hw_serial       = hardware_serial;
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
                                                           ::Stream& stream, bool hardware_serial, uint16_t provider)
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
        });
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::HardwareSerial>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Borrowed<::HardwareSerial> policy)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), true,
                                        impl_arduino::kNativeHardwareSerialProvider);
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::Stream>>::acquire(bus::IHalBackend& backend,
                                                                                  const IBusConfig& cfg,
                                                                                  native::Borrowed<::Stream> policy)
{
    return Bus_arduino::acquireBorrowed(backend, cfg, policy.resource(), false, impl_arduino::kNativeStreamProvider);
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
    if (timeout_ms == types::TIMEOUT_FOREVER) return _serial->write(data, len);

    if constexpr (!impl_arduino::hasWriteCapacity<::Stream>) {
        // Some cores only expose the buffer query on the hardware UART type.
        if (_hw_serial) {
            return impl_arduino::writeWithTimeout(*static_cast<::HardwareSerial*>(_serial), data, len, timeout_ms);
        }
    }
    return impl_arduino::writeWithTimeout(*_serial, data, len, timeout_ms);
}

result_t<size_t> Bus_arduino::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    const uint32_t start = millis();
    while (_serial->available() <= 0) {
        if (millis() - start >= timeout_ms) {
            return static_cast<size_t>(0);
        }
        delay(1);
    }
    size_t count = 0;
    while (count < len && _serial->available() > 0) {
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
    return static_cast<size_t>(_serial->available());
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
