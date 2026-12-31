// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_I2C_I2C_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_I2C_I2C_INL

#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/variants/frameworks/arduino/hal/i2c/i2c.hpp"
#include "lhal/v2/variants/frameworks/arduino/detail/begin_result.hpp"
#include "lhal/v2/hal/bus/bus.hpp"
#include "lhal/v2/hal/resource_domain.hpp"
#include "lhal/v2/hal/runtime/runtime.hpp"

#include <algorithm>
#include <cstdint>
#include <new>
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/master_stall_limit.hpp"
#if defined(ESP_PLATFORM)
#include <esp_idf_version.h>
// Arduino-ESP32 selects the command-link driver below ESP-IDF 5.4.
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 4, 0)
#define LHAL_ARDUINO_I2C_LEGACY_DRIVER
#endif
#endif
#if defined(ESP_PLATFORM) && __has_include(<soc/i2c_reg.h>)
#include <soc/i2c_reg.h>
#endif
#if defined(ESP_PLATFORM) && __has_include(<soc/i2c_caps.h>)
#include <soc/i2c_caps.h>
#endif
#if defined(ESP_PLATFORM) && __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
// Older LL headers contain C-only inline bodies. Only new cores need their
// clock-source enum; register masks suffice for the legacy timer range.
#if defined(ESP_PLATFORM) && !defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && __has_include(<hal/i2c_ll.h>)
#include <hal/i2c_ll.h>
#endif
#if defined(ESP_PLATFORM) && __has_include(<soc/soc.h>)
#include <soc/soc.h>
#endif
#if defined(ESP_PLATFORM) && __has_include(<esp_clk_tree.h>)
#include <esp_clk_tree.h>
#endif
#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
#include <driver/gpio.h>
#include "../../../espidf/hal/i2c/backend_master_sda_release.inl"
#endif
#if defined(ESP_PLATFORM) && __has_include(<esp_private/esp_clk.h>)
#include <esp_private/esp_clk.h>
#endif

#if __has_include(<Arduino.h>)
#include <Arduino.h>
#include <Wire.h>
#endif

#if defined(ARDUINO)

#if defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && !defined(I2C_TIME_OUT_REG_V) && !defined(I2C_TIME_OUT_VALUE_V)
#error "Legacy I2C timeout register metadata is unavailable."
#endif
#if defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && __has_include(<driver/i2c.h>)
#include <driver/i2c.h>
#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"
#endif
#if defined(ARDUINO_ARCH_ESP8266)
#include <PolledTimeout.h>
#endif

#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
#include <esp32-hal-i2c.h>
#endif

namespace lhal::v2::i2c {

namespace {
namespace impl_arduino {

using arduino_i2c_capability_detail::HasTimeout;
template <class Wire>
void applyTimeout(Wire& wire, uint32_t milliseconds)
{
    if constexpr (HasTimeout<Wire>::value) {
        wire.setTimeOut(static_cast<uint16_t>(milliseconds));
    }
}

template <class Wire>
class RestoreBorrowedTimeout {
public:
    RestoreBorrowedTimeout(Wire& wire, bool borrowed) : _wire{wire}, _restore{borrowed}
    {
        if constexpr (HasTimeout<Wire>::value && arduino_i2c_capability_detail::HasGetTimeout<Wire>::value) {
            if (_restore) _saved = wire.getTimeOut();
        }
    }
    ~RestoreBorrowedTimeout()
    {
        if constexpr (HasTimeout<Wire>::value && arduino_i2c_capability_detail::HasGetTimeout<Wire>::value) {
            if (_restore) _wire.setTimeOut(_saved);
        }
    }

private:
    Wire& _wire;
    bool _restore;
    uint16_t _saved = 0;
};

uint32_t ownedSourceClockHz()
{
#if defined(ESP_PLATFORM) && !defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && \
    __has_include(<esp_clk_tree.h>) && __has_include(<hal/i2c_ll.h>)
    uint32_t hz = 0;
    if (::esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(I2C_CLK_SRC_DEFAULT),
                                       ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &hz) == ESP_OK)
        return hz;
#elif defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER)
#if __has_include(<esp_private/esp_clk.h>) && SOC_I2C_SUPPORT_APB
    return static_cast<uint32_t>(::esp_clk_apb_freq());
#elif __has_include(<esp_private/esp_clk.h>) && SOC_I2C_SUPPORT_XTAL
    return static_cast<uint32_t>(::esp_clk_xtal_freq());
#elif SOC_I2C_SUPPORT_APB && defined(ARDUINO_ARCH_ESP32)
    return ::getApbFrequency();
#elif SOC_I2C_SUPPORT_XTAL && defined(XTAL_CLK_FREQ)
    return XTAL_CLK_FREQ;
#endif
#endif
    return 0;
}

#if defined(ESP_PLATFORM) && \
    (defined(I2C_TIME_OUT_REG_V) || defined(I2C_TIME_OUT_VALUE_V) || defined(I2C_LL_MAX_TIMEOUT))
stall_detail::HardwareLimits ownedStallLimits(uint32_t source_hz)
{
#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S2)
    constexpr bool exponent = false;
#else
    constexpr bool exponent = true;
#endif
#if defined(I2C_TIME_OUT_REG_V)
    constexpr uint32_t maximum = I2C_TIME_OUT_REG_V;
#elif defined(I2C_TIME_OUT_VALUE_V)
    constexpr uint32_t maximum = I2C_TIME_OUT_VALUE_V;
#else
    constexpr uint32_t maximum = I2C_LL_MAX_TIMEOUT;
#endif
    return {source_hz, maximum, exponent};
}
#endif

// Map TwoWire::endTransmission() return code to LHAL error_t.
// 0 = success, 1 = data too long, 2 = NACK on address, 3 = NACK on data,
// 4 = other error, 5 = timeout (ESP32 extension). Other codes are
// collapsed into the generic bus error.
error::error_t mapWireEndTransmission(uint8_t code)
{
    switch (code) {
        case 0:
            return error::error_t::OK;
        case 2:
        case 3:
            return error::error_t::I2C_NO_ACK;
        case 5:
            return error::error_t::TIMEOUT_ERROR;
        default:
            return error::error_t::I2C_BUS_ERROR;
    }
}

constexpr uint16_t kNativeProvider = 0x0101;

// The identity of a TwoWire object in a domain: the portable path (the
// default Wire) and the borrowed path must name one object the same way.
bus::NativeIdentity wireIdentity(::TwoWire& wire)
{
    return bus::NativeIdentity::single(bus::NativeIdentityKind::ObjectAddress,
                                       static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&wire)));
}

bus::BindingDescriptor makeNativeBinding(const IBusConfig& cfg, bus::NativeToken token)
{
    bus::BindingDescriptor binding;
    binding.provider    = kNativeProvider;
    binding.ownership   = bus::Ownership::Borrowed;
    binding.native_kind = bus::NativeBindingKind::Native;
    binding.native      = token;
    binding.config_primary =
        static_cast<uint16_t>(cfg.pin_scl) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_sda)) << 16u);
    return binding;
}

// The ESP8266 core's TwoWire has no end() — the peripheral cannot be
// deinitialized there and teardown leaves it configured (begin() re-inits).
void wireEnd(::TwoWire& wire)
{
#if !defined(ARDUINO_ARCH_ESP8266)
    wire.end();
#else
    (void)wire;
#endif
}

#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
// Arduino-ESP32 2.x/3.x expose the buffer members to derived classes.
// A pointer to a base member can read the original object without a downcast.
struct WireState : ::TwoWire {
    static size_t capacity(const ::TwoWire& wire)
    {
        return wire.*(&WireState::rxBuffer) && wire.*(&WireState::txBuffer) ? wire.*(&WireState::bufferSize) : 0;
    }

    static bool controllerStarted(const ::TwoWire& wire)
    {
        return ::i2cIsInit(wire.*(&WireState::num));
    }
};
#endif

bool borrowedWireReady(const ::TwoWire& wire)
{
#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
    // Another object on the same controller can make i2cIsInit() true.
    // A master begin also has to allocate this particular object's buffers.
    return WireState::capacity(wire) != 0 && WireState::controllerStarted(wire);
#else
    (void)wire;
    return true;
#endif
}

bool ensureWireBufferCapacity(::TwoWire& wire)
{
#if defined(WIRE_HAS_BUFFER_SIZE)
    const size_t required = std::max(arduino_i2c_capability_detail::wireTxBufferLength(),
                                     arduino_i2c_capability_detail::wireRxBufferLength());
    return wire.setBufferSize(required) >= required;
#else
    (void)wire;
    return true;
#endif
}

}  // namespace impl_arduino
}  // namespace

size_t Bus_arduino::txBufferCapacity() const
{
    if (!_owns_wire) {
#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
        return _borrowed_capacity.load();
#elif defined(WIRE_HAS_BUFFER_SIZE)
        return 32u;
#endif
    }
    return arduino_i2c_capability_detail::wireTxBufferLength();
}

size_t Bus_arduino::rxBufferCapacity() const
{
#if (defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)) || defined(WIRE_HAS_BUFFER_SIZE)
    if (!_owns_wire) {
        return txBufferCapacity();
    }
#endif
    return arduino_i2c_capability_detail::wireRxBufferLength();
}

result_t<void> Bus_arduino::adoptBorrowedNative(::TwoWire& wire, const IBusConfig& config)
{
    // The borrowed object was set up by its owner: no pin of the local device
    // is resolved here, so this entry does not wait for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!impl_arduino::borrowedWireReady(wire)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    _config = config;
    _wire   = &wire;
#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
    _borrowed_capacity = impl_arduino::WireState::capacity(wire);
#endif
    _owns_wire       = false;
    _stall_source_hz = 0;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
}

bus::NativeIdentity Bus_arduino::portableNativeIdentity(const IBusConfig& config)
{
    (void)config;
#if ((defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)) && defined(NO_GLOBAL_INSTANCES)) || \
    (defined(ESP_PLATFORM) && defined(NO_GLOBAL_WIRE)) ||                                         \
    (defined(ARDUINO_ARCH_ESP8266) && defined(NO_GLOBAL_TWOWIRE))
    return {};
#else
    // init(config) below always begins the default Wire.
    return impl_arduino::wireIdentity(Wire);
#endif
}

result_t<void> Bus_arduino::init(const IBusConfig& config)
{
#if ((defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)) && defined(NO_GLOBAL_INSTANCES)) || \
    (defined(ESP_PLATFORM) && defined(NO_GLOBAL_WIRE)) ||                                         \
    (defined(ARDUINO_ARCH_ESP8266) && defined(NO_GLOBAL_TWOWIRE))
    // The application can still pass its own native object to the explicit overload.
    (void)config;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#else
    if ((config.pin_scl < 0) != (config.pin_sda < 0)) {
        // Either use the board defaults or specify both pins of the pair.
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto* wire        = &Wire;
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    if (!impl_arduino::ensureWireBufferCapacity(*wire)) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    bool began = false;

#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
    if (config.pin_sda >= 0 && config.pin_scl >= 0) {
        if (!::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::isValidOutputMcuPin(config.pin_scl) ||
            !::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::isValidOutputMcuPin(config.pin_sda)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        ::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::ScopedSdaReleaseGuard sda_guard;
        // Default to safe side (assume started) when esp32-hal-i2c.h is absent.
        bool already_started = true;
#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
        already_started = impl_arduino::WireState::controllerStarted(*wire);
#endif
        if (!already_started) {
            sda_guard.release(config.pin_scl, config.pin_sda);
        }
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin(
            [&] { return wire->begin(static_cast<int>(config.pin_sda), static_cast<int>(config.pin_scl)); });
        if (began) {
            sda_guard.dismiss();
        } else {
            impl_arduino::wireEnd(*wire);
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
    } else {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return wire->begin(); });
    }
#elif defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)
    // TwoWire::begin(sda, scl) is an Espressif extension (arduino-esp32 and
    // the ESP8266 core both have the int-pin overload); no other supported
    // Arduino core (see _checker.hpp) has a matching overload —
    // TwoWire::begin(uint8_t) means "start as I2C slave at this address" on
    // the portable Arduino Wire API, not pin selection.
    if (config.pin_sda >= 0 && config.pin_scl >= 0) {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin(
            [&] { return wire->begin(static_cast<int>(config.pin_sda), static_cast<int>(config.pin_scl)); });
    } else {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return wire->begin(); });
    }
#else
    // Portable cores fix SDA/SCL per Wire instance (board variant file);
    // a configured pin pair cannot be honored here and is ignored.
    began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return wire->begin(); });
#endif

    if (!began) {
        impl_arduino::wireEnd(*wire);
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }

    _config    = config;
    _wire      = wire;
    _owns_wire = true;
#if !defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER)
    _stall_source_hz = impl_arduino::ownedSourceClockHz();
#endif
    _last_freq             = 0;
    _last_timeout_ms       = 0;
    _timeout_applied       = false;
    _last_stretch_limit_us = 0;
    auto initialized       = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
#endif
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::TwoWire> policy)
{
    // Delegate to adoptBorrowedNative so a failed initialization rolls
    // the borrowed pointer back instead of leaving it installed.
    return adoptBorrowedNative(policy.resource(), config);
}

result_t<void> Bus_arduino::teardown(void)
{
    if (_wire && _owns_wire) {
        impl_arduino::wireEnd(*_wire);
    }
    _wire              = nullptr;
    _borrowed_capacity = 0;
    _owns_wire         = false;
    _rebuild_pending   = false;
    _stall_source_hz   = 0;
    _last_freq         = 0;
    recordEffectiveFrequency(0);
    _last_timeout_ms       = 0;
    _timeout_applied       = false;
    _last_stretch_limit_us = 0;
    return {};
}

bool Bus_arduino::linesIdle() const
{
#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
    if (_config.pin_scl >= 0 && _config.pin_sda >= 0) {
        return ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_scl)) != 0 &&
               ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_sda)) != 0;
    }
#endif
    return true;
}

result_t<void> Bus_arduino::confirmBusIdle()
{
    if (linesIdle()) return {};
    constexpr uint32_t kIdleWaitBudgetUs = 15000;
    constexpr uint32_t kIdlePollStepUs   = 50;
    const uint64_t idle_started          = service::sharedNowUs();
    while (!linesIdle()) {
        if (service::sharedNowUs() - idle_started >= kIdleWaitBudgetUs) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        runtime::yield();
        runtime::delayUs(kIdlePollStepUs);
    }
    return {};
}

result_t<void> Bus_arduino::recoverWireAfterFault(error::error_t fault)
{
    if (_wire == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
    const bool observable = _config.pin_scl >= 0 && _config.pin_sda >= 0;
#else
    const bool observable = false;
#endif
    if (!_rebuild_pending) {
        if (fault == error::error_t::I2C_NO_ACK) {
            // Normal NACK (e.g. absent address during scan) is not a wire fault;
            // skip GPIO line-idle polling and Wire rebuild (matches Bus_espidf gen5).
            return {};
        }
        if (observable) {
            if (confirmBusIdle().has_value()) {
                return {};
            }
        } else if (!_owns_wire) {
            // Unobservable borrowed Wire cannot be inspected or reinitialized
            // safely; do not quarantine it into an unrecoverable Stuck state.
            return {};
        }
    }
    if (!_owns_wire) {
        // Observable borrowed Wire stayed low past the idle wait budget.
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }

    impl_arduino::wireEnd(*_wire);
    bool began = false;
#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)
    if (_config.pin_sda >= 0 && _config.pin_scl >= 0) {
        ::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::ScopedSdaReleaseGuard sda_guard;
        // Default to safe side (assume started) when esp32-hal-i2c.h is absent.
        bool already_started = true;
#if defined(ARDUINO_ARCH_ESP32) && __has_include(<esp32-hal-i2c.h>)
        already_started = impl_arduino::WireState::controllerStarted(*_wire);
#endif
        if (!already_started) {
            sda_guard.release(_config.pin_scl, _config.pin_sda);
        }
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin(
            [&] { return _wire->begin(static_cast<int>(_config.pin_sda), static_cast<int>(_config.pin_scl)); });
        if (began) {
            sda_guard.dismiss();
        }
    } else {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return _wire->begin(); });
    }
#elif defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)
    if (_config.pin_sda >= 0 && _config.pin_scl >= 0) {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin(
            [&] { return _wire->begin(static_cast<int>(_config.pin_sda), static_cast<int>(_config.pin_scl)); });
    } else {
        began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return _wire->begin(); });
    }
#else
    began = ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { return _wire->begin(); });
#endif
    _last_freq             = 0;
    _last_timeout_ms       = 0;
    _timeout_applied       = false;
    _last_stretch_limit_us = 0;
    recordEffectiveFrequency(0);
    if (!began) {
        _rebuild_pending = true;
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    _rebuild_pending = false;
    return confirmBusIdle();
}

result_t<void> Bus_arduino::recoverAccessBackend(const bus::OperationRuntime&)
{
    return recoverWireAfterFault(error::error_t::I2C_BUS_ERROR);
}

bus::CloseOutcome Bus_arduino::closeBackend(void)
{
    auto closed = teardown();
    if (!closed.has_value()) {
        return bus::CloseOutcome::noMutation(closed.error());
    }
    return bus::CloseOutcome::success();
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::TwoWire>>::acquire(bus::IHalBackend& backend,
                                                                                   const IBusConfig& cfg,
                                                                                   native::Borrowed<::TwoWire> policy,
                                                                                   bool* created)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        // A remote backend has no local domain. Reject before touching the
        // caller's native object or issuing any transport request.
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // One pin of a required pair (or a similar partial wiring) is a caller
    // error; reject it before looking at the native object.
    if (BusTraits::nativeWiring(cfg) == bus::NativeWiring::Invalid) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto claimed = domain->claimNative(impl_arduino::wireIdentity(policy.resource()));
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus.
    bus::NativeClaim claim = std::move(claimed.value());
    auto key = bus::detail::nativePrimaryKey<BusTraits>(cfg, claim.token(), bus::NativeIdentityKind::ObjectAddress);
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    const auto binding = impl_arduino::makeNativeBinding(cfg, claim.token());
    auto acquired      = bus::detail::acquireInBackendDomain(
        backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() -> result_t<std::unique_ptr<bus::IBus>> {
            // Check readiness only after the registry has reserved the slot,
            // so a concurrent portable Wire.begin()/end() reports BUSY or
            // INVALID_STATE from the registry instead of racing on Wire buffers.
            if (!impl_arduino::borrowedWireReady(policy.resource())) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return bus::makeNativeFacade<Bus, Bus_arduino, IBus, IBusConfig>(
                backend.localResources(), cfg,
                [&](Bus_arduino& concrete) { return concrete.adoptBorrowedNative(policy.resource(), cfg); });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

result_t<bus::WaitFor> Bus_arduino::maxStallLimit() const
{
    return fixedStallLimit(false);
}

result_t<bus::WaitFor> Bus_arduino::fixedStallLimit(bool empty_transfer) const
{
    if (!_owns_wire) {
        // A borrowed Wire may have been configured outside this facade. Its
        // clock and hardware timer cannot be inferred from setTimeOut().
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#if defined(ESP_PLATFORM) && \
    (defined(I2C_TIME_OUT_REG_V) || defined(I2C_TIME_OUT_VALUE_V) || defined(I2C_LL_MAX_TIMEOUT))
#if defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER)
    (void)empty_transfer;
    return stall_detail::maximumWait(impl_arduino::ownedStallLimits(impl_arduino::ownedSourceClockHz()));
#else
    // esp32-hal-i2c-ng.c creates devices with scl_wait_us=0
    // (IDF's nominal 2000 us default), while zero-length writes use IDF probe's
    // fixed 20000 us. Apply the actual SoC register quantization/truncation.
    return stall_detail::fixedVendorWait(impl_arduino::ownedStallLimits(_stall_source_hz),
                                         empty_transfer ? 20000u : 2000u);
#endif
#endif
    (void)empty_transfer;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<void> Bus_arduino::beginTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                 const i2c::TransferDesc& desc, size_t tx_total, size_t rx_total)
{
    context.runtime.ending = bus::EndState::NotRun;
    const auto& cfg        = context.config;
    if (_wire == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // `Wire` drives 7-bit addressing only: reject a 10-bit request
    // instead of silently truncating the address (which would address
    // the wrong device). Same degradation as the espidf gen4 backend.
    if (cfg.freq == 0 || cfg.address > (cfg.address_is_10bit ? 0x03ffu : 0x007fu)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (cfg.address_is_10bit) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    // Preserve the tier-B default's staging state. No TwoWire transaction is
    // opened here: Source stall and Sink reserve failures must abort without
    // any new wire activity.
    return IBus::beginTransferBackend(context, desc, tx_total, rx_total);
}

bool Bus_arduino::splitPrefixSupportedBackend(void) const
{
    return true;
}

result_t<void> Bus_arduino::prepareWire(const i2c::MasterAccessConfig& cfg, uint32_t stall_register)
{
    constexpr bool can_set     = impl_arduino::HasTimeout<::TwoWire>::value;
    constexpr bool can_restore = arduino_i2c_capability_detail::HasGetTimeout<::TwoWire>::value;
    const bool change_timeout  = can_set && (_owns_wire || can_restore);
    bool clamped               = false;
    const uint32_t freq        = clampMasterClockHz(cfg.freq, &clamped);
    if (!_owns_wire || freq != _last_freq) {
        if (clamped) {
            LHAL_LOGW("i2c", "I2C master clock %u Hz exceeds the peripheral ceiling; clamped to %u Hz",
                      static_cast<unsigned>(cfg.freq), static_cast<unsigned>(freq));
        }
        _wire->setClock(freq);
        _last_freq             = freq;
        _last_stretch_limit_us = 0;
        recordEffectiveFrequency(freq);
    }
#if defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && __has_include(<driver/i2c.h>)
    // The core can reset the timer in setClock(), and other Bus instances
    // can change it on the same global Wire. Program it before each transfer.
    if (stall_register != 0) {
        const auto status = ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(
            ::i2c_set_timeout(I2C_NUM_0, static_cast<int>(stall_register)), error::error_t::I2C_BUS_ERROR);
        if (error::isError(status)) return lhal::v2::make_unexpected(status);
    }
#elif defined(ARDUINO_ARCH_ESP8266)
    (void)stall_register;
    if (_owns_wire) {
        // The ESP8266 Wire core implements stretching with a polled timer.
        const uint32_t setting = std::min<uint32_t>(LHAL_CONFIG_I2C_STALL_LIMIT_DEFAULT_US,
                                                    esp8266::polledTimeout::oneShotFastUs::timeMax());
        if (_last_stretch_limit_us != setting) {
            _wire->setClockStretchLimit(setting);
            _last_stretch_limit_us = setting;
        }
    }
#else
    (void)stall_register;
#endif
    // Wire imposes a 16-bit completion deadline on started I/O. Use the
    // largest supported window and report that backend limitation.
    constexpr uint32_t timeout_ms = UINT16_MAX;
    if (change_timeout && (!_owns_wire || !_timeout_applied || timeout_ms != _last_timeout_ms)) {
        impl_arduino::applyTimeout(*_wire, timeout_ms);
        _last_timeout_ms = timeout_ms;
        _timeout_applied = _owns_wire;
    }
    return {};
}

result_t<void> Bus_arduino::transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                      const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                                      data::ConstDataSpan tx, data::DataSpan rx)
{
    context.runtime.ending   = bus::EndState::NotRun;
    const auto& cfg          = context.config;
    const size_t tx_capacity = txBufferCapacity();
    if (prefix.size > tx_capacity || tx.size > tx_capacity - prefix.size) {
        return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
    }
    // Same code as the TX side: the request is valid, the Wire buffer is short.
    if (rx.size > rxBufferCapacity()) {
        return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
    }
    const bool has_write      = prefix.size > 0 || tx.size > 0;
    const bool empty_transfer = !has_write && rx.size == 0;
    auto requested            = desc.isIndependentProbe() ? std::nullopt : cfg.stall_limit;
    uint32_t stall_register   = 0;
    bool stall_degraded       = false;
#if defined(LHAL_ARDUINO_I2C_LEGACY_DRIVER) && __has_include(<driver/i2c.h>)
    const auto source_hz = _owns_wire ? impl_arduino::ownedSourceClockHz() : 0;
    if (source_hz != 0) {
        const auto limits = impl_arduino::ownedStallLimits(source_hz);
        if (!requested) requested = stall_detail::defaultRequest(limits);
        auto setting = stall_detail::directSetting(limits, requested);
        if (!setting.has_value()) return lhal::v2::make_unexpected(setting.error());
        stall_register = setting->register_value;
    } else
#endif
    {
        auto stall = stall_detail::fixedSetting(requested, fixedStallLimit(empty_transfer));
        if (!stall.has_value()) return lhal::v2::make_unexpected(stall.error());
        stall_degraded = *stall;
    }
    const auto admission = bus::remainingWait(context.runtime, service::sharedNowUs());
    if (!admission.forever() && admission.microseconds() == 0) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    impl_arduino::RestoreBorrowedTimeout<::TwoWire> restore{*_wire, !_owns_wire};
    auto prepared = prepareWire(cfg, stall_register);
    if (!prepared.has_value()) return prepared;
    if (has_write || empty_transfer) {
        _wire->beginTransmission(static_cast<uint8_t>(cfg.address));
        // A short local write must not be flushed as a partial transaction.
        if ((prefix.size > 0 && _wire->write(prefix.data, prefix.size) != prefix.size) ||
            (tx.size > 0 && _wire->write(tx.data, tx.size) != tx.size)) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        recordTimeoutDegradation(true, stall_degraded);
        context.runtime.ending = bus::EndState::Unknown;
        const bool stop        = rx.size == 0 || !cfg.use_restart;
        const auto mapped      = impl_arduino::mapWireEndTransmission(_wire->endTransmission(stop));
        if (error::isError(mapped)) {
            auto recovered = recoverWireAfterFault(mapped);
            if (!recovered.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = recovered.error();
                context.runtime.stage        = bus::TransferStage::Recover;
            } else {
                context.runtime.ending = bus::EndState::Released;
            }
            return lhal::v2::make_unexpected(mapped);
        }
        if (stop) context.runtime.ending = bus::EndState::Released;
        if (rx.size == 0) return {};
    }
    // A successful non-STOP write owns an unfinished transaction (and on
    // ESP32 a core-internal lock). Admission is checked only before its begin;
    // even if the interval expires now, requestFrom must finish read + STOP.
    if (!has_write || !cfg.use_restart) {
        recordTimeoutDegradation(true, stall_degraded);
    }
    context.runtime.ending = bus::EndState::Unknown;
    // Some Wire cores offer both uint8_t and int overloads. An integer STOP
    // argument avoids a bool-to-int promotion making that overload set ambiguous.
    const size_t got = _wire->requestFrom(static_cast<uint8_t>(cfg.address), rx.size, static_cast<size_t>(true));
    if (got != rx.size) {
        const auto mapped = got == 0 ? error::error_t::I2C_NO_ACK : error::error_t::I2C_BUS_ERROR;
        auto recovered    = recoverWireAfterFault(mapped);
        if (!recovered.has_value()) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = recovered.error();
            context.runtime.stage        = bus::TransferStage::Recover;
        } else {
            context.runtime.ending = bus::EndState::Released;
        }
        return lhal::v2::make_unexpected(mapped);
    }
    context.runtime.ending = bus::EndState::Released;
    for (size_t i = 0; i < rx.size; ++i) {
        const int byte = _wire->read();
        if (byte < 0) return lhal::v2::make_unexpected(error::error_t::I2C_BUS_ERROR);
        rx.data[i] = static_cast<uint8_t>(byte);
    }
    return {};
}

}  // namespace lhal::v2::i2c

#endif

#undef LHAL_ARDUINO_I2C_LEGACY_DRIVER

#endif
