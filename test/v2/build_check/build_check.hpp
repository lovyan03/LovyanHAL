// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_V2_BUILD_CHECK_BUILD_CHECK_HPP_
#define LHAL_TEST_V2_BUILD_CHECK_BUILD_CHECK_HPP_

#include <LovyanHAL.hpp>
#include <lhal/hal/v2/data/limited.hpp>
#include <lhal/hal/v2/data/ring.hpp>
#include <lhal/hal/v0/build_support.hpp>

#if defined(ARDUINO)
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#endif

#if defined(ESP_PLATFORM)
#include <lhal/variants/frameworks/espidf/detail/espidf_version.hpp>
#endif

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace m5hal_build_check::v2 {
namespace detail {

namespace bus   = ::lhal::v2::bus;
namespace data  = ::lhal::v2::data;
namespace error = ::lhal::v2::error;
namespace i2c   = ::lhal::v2::i2c;
namespace i2s   = ::lhal::v2::i2s;
namespace pdm   = ::lhal::v2::pdm;
namespace spi   = ::lhal::v2::spi;
namespace types = ::lhal::v2::types;
namespace uart  = ::lhal::v2::uart;

template <typename Config, typename, typename... Args>
struct accepts_positional_braces : std::false_type {};

template <typename Config, typename... Args>
struct accepts_positional_braces<Config, std::void_t<decltype(Config{std::declval<Args>()...})>, Args...>
    : std::true_type {};

static_assert(
    !accepts_positional_braces<i2c::LogicalBusConfig, void, types::gpio_number_t, types::gpio_number_t>::value);
static_assert(!accepts_positional_braces<spi::LogicalBusConfig, void, types::gpio_number_t, types::gpio_number_t,
                                         types::gpio_number_t>::value);
static_assert(
    !accepts_positional_braces<uart::LogicalBusConfig, void, types::gpio_number_t, types::gpio_number_t>::value);
static_assert(!accepts_positional_braces<i2s::LogicalBusConfig, void, types::gpio_number_t, types::gpio_number_t,
                                         types::gpio_number_t, types::gpio_number_t>::value);
static_assert(
    !accepts_positional_braces<pdm::LogicalBusConfig, void, types::gpio_number_t, types::gpio_number_t>::value);

#if defined(__cpp_lib_is_aggregate)
static_assert(!std::is_aggregate_v<i2c::BusConfig> && !std::is_aggregate_v<i2c::LogicalBusConfig> &&
              !std::is_aggregate_v<i2c::MasterAccessConfig> && !std::is_aggregate_v<i2c::SlaveBusConfig> &&
              !std::is_aggregate_v<i2c::SlaveAccessConfig>);
static_assert(!std::is_aggregate_v<spi::BusConfig> && !std::is_aggregate_v<spi::LogicalBusConfig> &&
              !std::is_aggregate_v<spi::MasterAccessConfig> && !std::is_aggregate_v<spi::SlaveBusConfig> &&
              !std::is_aggregate_v<spi::SlaveAccessConfig>);
static_assert(!std::is_aggregate_v<uart::BusConfig> && !std::is_aggregate_v<uart::LogicalBusConfig> &&
              !std::is_aggregate_v<uart::AccessConfig>);
static_assert(!std::is_aggregate_v<i2s::BusConfig> && !std::is_aggregate_v<i2s::LogicalBusConfig> &&
              !std::is_aggregate_v<i2s::AccessConfig>);
static_assert(!std::is_aggregate_v<pdm::BusConfig> && !std::is_aggregate_v<pdm::LogicalBusConfig> &&
              !std::is_aggregate_v<pdm::AccessConfig>);
#endif

static_assert(std::is_same_v<decltype(std::declval<i2c::BusConfig&>().setPinScl(22)), i2c::BusConfig&>);
static_assert(std::is_same_v<decltype(i2c::BusConfig{}.setPinScl(22)), i2c::BusConfig>);
static_assert(std::is_same_v<decltype(spi::MasterAccessConfig{}.setupWithDcBit()), spi::MasterAccessConfig>);
static_assert(
    std::is_same_v<decltype(i2c::MasterAccessConfig{}.setStallLimit(bus::WaitFor::ms(1))), i2c::MasterAccessConfig>);
constexpr auto kSpiConfig = spi::MasterAccessConfig{}.setupWithPinDc(5).setPinCs(12).setCommandBits(16);
static_assert(kSpiConfig.pin_cs == 12 && kSpiConfig.pin_dc == 5 && kSpiConfig.command_bits == 16);

template <typename Config, typename = void>
struct has_lock_wait : std::false_type {};

template <typename Config>
struct has_lock_wait<Config, std::void_t<decltype(std::declval<Config>().lock_wait)>> : std::true_type {};

static_assert(!has_lock_wait<bus::IBusConfig>::value);
static_assert(!has_lock_wait<i2c::LogicalBusConfig>::value);
static_assert(has_lock_wait<bus::IWaitAccessConfig>::value);

template <typename T, typename = void>
struct has_kind_generic_init : std::false_type {};

template <typename T>
struct has_kind_generic_init<T, std::void_t<decltype(std::declval<T&>().init(std::declval<const bus::IBusConfig&>()))>>
    : std::true_type {};

template <typename T, typename = void>
struct shared_pointer_has_public_close : std::false_type {};

template <typename T>
struct shared_pointer_has_public_close<T, std::void_t<decltype(std::declval<std::shared_ptr<T>&>()->close())>>
    : std::true_type {};

static_assert(!has_kind_generic_init<bus::IBus>::value, "bus::IBus must not expose a kind-generic init(IBusConfig)");
// The negative form of this expression is not portable: several embedded GCC
// versions diagnose protected-member access instead of treating it as a
// substitution failure.  The public API spelling checker enforces that
// bus::IBus::close remains non-public; this cross-target fence retains the
// portable positive half for directly owned facades.
static_assert(shared_pointer_has_public_close<i2c::Bus>::value,
              "a directly owned facade must expose its guarded close wrapper");
// Public spellings reproduced in spec/design/{memory,i2c_slave,bus_accessor}.md.
// Keeping them in the common build fence makes a declaration rename fail every
// target instead of leaving a stale, plausible-looking snippet in the spec.
constexpr auto kSpecMemoryTemp       = ::lhal::v2::memory::usage_t::Temp;
constexpr auto kSpecMemoryPersistent = ::lhal::v2::memory::usage_t::Persistent;
constexpr auto kSpecMemorySlow       = ::lhal::v2::memory::usage_t::PersistentSlow;
constexpr auto kSpecI2cFill          = ::lhal::v2::i2c::TxUnderrun::Fill;
constexpr auto kSpecI2cStretch       = ::lhal::v2::i2c::TxUnderrun::Stretch;

class DummyI2cBus : public i2c::IBus {
public:
    // The fake uses the same portable kind config as production providers.
    ::lhal::v2::result_t<void> init(const i2c::IBusConfig& config)
    {
        _config = config;
        return {};
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    ::lhal::v2::result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                  const i2c::TransferDesc& desc, data::Source* tx, size_t,
                                                  data::Sink* rx, size_t) override
    {
        auto result = [&]() -> ::lhal::v2::result_t<void> {
            (void)context;
            (void)desc;
            size_t done = 0;  // data phase only
            while (tx != nullptr && !tx->eof()) {
                auto span = tx->peek(16);
                if (!span.has_value()) {
                    return ::m5::stl::make_unexpected(span.error());
                }
                if (span->size == 0) {
                    break;
                }
                done += span->size;
                auto advanced = tx->advance(span->size);
                if (!advanced.has_value()) {
                    return ::m5::stl::make_unexpected(advanced.error());
                }
            }
            while (rx != nullptr && !rx->closed()) {
                auto span = rx->reserve(16);
                if (!span.has_value()) {
                    return ::m5::stl::make_unexpected(span.error());
                }
                if (span->size == 0) {
                    break;
                }
                done += span->size;
                auto committed = rx->commit(span->size);
                if (!committed.has_value()) {
                    return ::m5::stl::make_unexpected(committed.error());
                }
            }
            (void)done;
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
};

class DummySpiBus : public spi::IBus {
public:
    ::lhal::v2::result_t<void> init(const spi::IBusConfig& config)
    {
        _config = config;
        return {};
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    ::lhal::v2::result_t<void> beginOperationBackend(
        bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        (void)context;
        return {};
    }

    ::lhal::v2::result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> ::lhal::v2::result_t<void> {
            (void)context;
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    ::lhal::v2::result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                                  const spi::TransferDesc& desc, data::Source* tx, size_t,
                                                  data::Sink* rx, size_t) override
    {
        (void)context;
        (void)desc;
        size_t done = 0;
        while (tx != nullptr && !tx->eof()) {
            auto span = tx->peek(16);
            if (!span.has_value()) {
                return ::m5::stl::make_unexpected(span.error());
            }
            if (span->size == 0) {
                break;
            }
            done += span->size;
            auto advanced = tx->advance(span->size);
            if (!advanced.has_value()) {
                return ::m5::stl::make_unexpected(advanced.error());
            }
        }
        while (rx != nullptr && !rx->closed()) {
            auto span = rx->reserve(16);
            if (!span.has_value()) {
                return ::m5::stl::make_unexpected(span.error());
            }
            if (span->size == 0) {
                break;
            }
            done += span->size;
            auto committed = rx->commit(span->size);
            if (!committed.has_value()) {
                return ::m5::stl::make_unexpected(committed.error());
            }
        }
        (void)done;
        return {};
    }
};

class DummyUartBus : public uart::IBus {
public:
    ::lhal::v2::result_t<void> init(const uart::IBusConfig& config)
    {
        _config = config;
        return {};
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    ::lhal::v2::result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* tx,
                                                 size_t len) override
    {
        (void)context;
        size_t done = 0;
        while (tx != nullptr && !tx->eof() && done < len) {
            auto span = tx->peek(len - done);
            if (!span.has_value()) {
                return ::m5::stl::make_unexpected(span.error());
            }
            if (span->size == 0) {
                break;
            }
            done += span->size;
            auto advanced = tx->advance(span->size);
            if (!advanced.has_value()) {
                return ::m5::stl::make_unexpected(advanced.error());
            }
        }
        return done;
    }

    ::lhal::v2::result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* rx,
                                                size_t len) override
    {
        (void)context;
        size_t done = 0;
        while (rx != nullptr && !rx->closed() && done < len) {
            auto span = rx->reserve(len - done);
            if (!span.has_value()) {
                return ::m5::stl::make_unexpected(span.error());
            }
            if (span->size == 0) {
                break;
            }
            done += span->size;
            auto committed = rx->commit(span->size);
            if (!committed.has_value()) {
                return ::m5::stl::make_unexpected(committed.error());
            }
        }
        return done;
    }

    ::lhal::v2::result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        (void)context;
        return size_t{0};
    }
};

template <typename T>
inline void useResult(const T& value)
{
    (void)value;
}

// Keeps a reference to `function` in the object file: a declared function
// whose out-of-line definition is missing from the library then fails the link.
template <typename Fn>
inline void linkFunction(Fn* function)
{
    Fn* volatile kept = function;
    (void)kept;
}

// Whether a framework specializes the kind's NativeProvider for this policy.
// A policy nobody specializes still compiles (the primary template answers
// UNSUPPORTED at run time), so the type of `acquire(cfg, policy)` alone does
// not show that a specialization was picked up.
template <class Provider, class = void>
struct IsNativeProviderSpecialized : std::true_type {};
template <class Provider>
struct IsNativeProviderSpecialized<Provider, std::void_t<typename Provider::primary_template>> : std::false_type {};

}  // namespace detail

// The check itself: a native type nobody accepts is reported as unspecialized.
static_assert(!detail::IsNativeProviderSpecialized<
                  ::lhal::v2::i2c::NativeProvider<::lhal::v2::native::Borrowed<int>>>::value,
              "a native type no framework accepts must fall back to the primary NativeProvider");

// ---- Selected-variant markers -----------------------------------
// Fences for the scan-order assumptions, demonstrating both diagnosis
// idioms: the integer marker (usable in #if AND static_assert) and the
// entity-identity check (flat injection is a using-directive, so the flat
// name and the variant alias denote the same type).
// Facade bus kinds expose one variant-independent BusConfig. Scan order now
// selects a provider factory, not a public config type.
static_assert(std::is_same<::lhal::v2::i2c::BusConfig, ::lhal::v2::i2c::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::spi::BusConfig, ::lhal::v2::spi::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::uart::BusConfig, ::lhal::v2::uart::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::i2s::BusConfig, ::lhal::v2::i2s::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::pdm::BusConfig, ::lhal::v2::pdm::IBusConfig>::value);
static_assert(LHAL_V2_SELECTED_VARIANT_I2C != LHAL_V2_VARIANT_ID_NONE, "some variant must provide I2C");
// BusView::acquire returns a handle; the process-wide bus registry owns the bus.
static_assert(std::is_same<decltype(std::declval<::lhal::v2::i2c::BusView&>().acquire(
                               std::declval<const ::lhal::v2::i2c::BusConfig&>())),
                           ::lhal::v2::result_t<::lhal::v2::i2c::BusHandle>>::value);
static_assert(std::is_same<decltype(std::declval<::lhal::v2::spi::BusView&>().acquire(
                               std::declval<const ::lhal::v2::spi::BusConfig&>())),
                           ::lhal::v2::result_t<::lhal::v2::spi::BusHandle>>::value);
static_assert(std::is_same<decltype(std::declval<::lhal::v2::uart::BusView&>().close(
                               std::declval<::lhal::v2::uart::BusHandle>())),
                           ::lhal::v2::result_t<void>>::value);
#if defined(ARDUINO)
static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino wins the I2C BusConfig alias when present");
static_assert(std::is_same<decltype(std::declval<::lhal::v2::i2c::BusView&>().acquire(
                               std::declval<const ::lhal::v2::i2c::BusConfig&>(),
                               ::lhal::v2::native::borrowed(std::declval<::TwoWire&>()))),
                           ::lhal::v2::result_t<::lhal::v2::i2c::BusHandle>>::value);
#elif defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER
static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf wins the I2C BusConfig alias on a plain IDF build");
#elif !defined(ESP_PLATFORM)
static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE,
              "scan order: software provides I2C on a plain host build");
#endif

#if defined(ARDUINO)
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino wins SPI when present");
static_assert(std::is_same<decltype(std::declval<::lhal::v2::spi::BusView&>().acquire(
                               std::declval<const ::lhal::v2::spi::BusConfig&>(),
                               ::lhal::v2::native::borrowed(std::declval<::SPIClass&>()))),
                           ::lhal::v2::result_t<::lhal::v2::spi::BusHandle>>::value);
#elif defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf wins SPI on a plain IDF build");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE,
              "scan order: software provides the SPI fallback");
#endif

#if defined(ARDUINO)
static_assert(std::is_same<decltype(std::declval<::lhal::v2::uart::BusView&>().acquire(
                               std::declval<const ::lhal::v2::uart::BusConfig&>(),
                               ::lhal::v2::native::borrowed(std::declval<::HardwareSerial&>()))),
                           ::lhal::v2::result_t<::lhal::v2::uart::BusHandle>>::value);
static_assert(std::is_same<decltype(std::declval<::lhal::v2::uart::BusView&>().acquire(
                               std::declval<const ::lhal::v2::uart::BusConfig&>(),
                               ::lhal::v2::native::borrowed(std::declval<::Stream&>()))),
                           ::lhal::v2::result_t<::lhal::v2::uart::BusHandle>>::value);
static_assert(detail::IsNativeProviderSpecialized<
                  ::lhal::v2::i2c::NativeProvider<::lhal::v2::native::Borrowed<::TwoWire>>>::value,
              "Arduino must specialize the I2C NativeProvider for a borrowed TwoWire");
static_assert(detail::IsNativeProviderSpecialized<
                  ::lhal::v2::spi::NativeProvider<::lhal::v2::native::Borrowed<::SPIClass>>>::value,
              "Arduino must specialize the SPI NativeProvider for a borrowed SPIClass");
static_assert(detail::IsNativeProviderSpecialized<
                  ::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::HardwareSerial>>>::value,
              "Arduino must specialize the UART NativeProvider for a borrowed HardwareSerial");
static_assert(detail::IsNativeProviderSpecialized<
                  ::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::Stream>>>::value,
              "Arduino must specialize the UART NativeProvider for a borrowed Stream");
#endif

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
static_assert(::lhal::v2::i2c::detail_espidf_i2c::kPortableControllerAuto == -1,
              "gen5 portable I2C must retain ESP-IDF HP-controller auto selection");
static_assert(std::is_same<decltype(std::declval<::lhal::v2::i2c::BusView&>().acquire(
                               std::declval<const ::lhal::v2::i2c::BusConfig&>(),
                               ::lhal::v2::native::borrowed(std::declval<::lhal::v2::i2c::NativeMasterBus&>()))),
                           ::lhal::v2::result_t<::lhal::v2::i2c::BusHandle>>::value);
// Also where Arduino provides the portable I2C (Arduino-ESP32): the handle
// is dispatched by its type.
static_assert(detail::IsNativeProviderSpecialized<::lhal::v2::i2c::NativeProvider<
                  ::lhal::v2::native::Borrowed<::lhal::v2::i2c::NativeMasterBus>>>::value,
              "ESP-IDF must specialize the I2C NativeProvider for a borrowed master-bus handle");
#endif

#if defined(ESP_PLATFORM)
// The UART controller policy belongs to the ESP-IDF backend and is dispatched
// by its native type, so it is also available where Arduino provides the
// portable UART (Arduino-ESP32).
static_assert(std::is_same<decltype(std::declval<::lhal::v2::uart::BusView&>().acquire(
                               std::declval<const ::lhal::v2::uart::BusConfig&>(),
                               ::lhal::v2::native::managed(::lhal::v2::uart::NativePort{}))),
                           ::lhal::v2::result_t<::lhal::v2::uart::BusHandle>>::value);
static_assert(
    detail::IsNativeProviderSpecialized<
        ::lhal::v2::uart::NativeProvider<::lhal::v2::native::Managed<::lhal::v2::uart::NativePort>>>::value,
    "ESP-IDF must specialize the UART NativeProvider for a managed NativePort");
#endif

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2S_HAS_STD
static_assert(LHAL_V2_SELECTED_VARIANT_I2S == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf provides I2S when supported by this IDF target");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_I2S == LHAL_V2_VARIANT_ID_NONE,
              "standard builds without an ESP-IDF I2S provider leave I2S unselected");
#endif

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_PDM_HAS_RX_PCM
static_assert(LHAL_V2_SELECTED_VARIANT_PDM == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf provides PDM when supported by this IDF target");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_PDM == LHAL_V2_VARIANT_ID_NONE,
              "standard builds without an ESP-IDF PDM provider leave PDM unselected");
#endif

#if defined(ARDUINO)
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino wins UART when present");
#elif defined(ESP_PLATFORM)
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf wins UART on a plain IDF build");
#elif LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "scan order: posix provides UART on a plain host build");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_NONE,
              "a standard build without a UART offer must report NONE");
#endif

#if defined(ESP_PLATFORM)
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_PLATFORM_ESP32,
              "scan order: the platform variant wins GPIO on the ESP32 family");
// Detection and selection share one id registry, so the cross
// comparison is direct: the detected platform's variant wins GPIO.
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_DETECTED_PLATFORM_VARIANT_ID,
              "the detected platform's variant should win GPIO on ESP32");
#elif defined(ARDUINO)
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino provides GPIO on non-ESP Arduino targets");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: the stub fallback provides GPIO on a plain host build");
#endif

// ---- runtime kind -----------------------------------------------------
// runtime resolves in the EARLY scan (hal/v2/runtime/runtime.hpp) and can
// never be NONE — the stub fallback always offers it; the expectations
// below pin the per-environment winner and the flat/alias identity.
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME != LHAL_V2_VARIANT_ID_NONE,
              "some variant must provide runtime (time functions)");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX != LHAL_V2_VARIANT_ID_NONE,
              "some variant must provide runtime::Mutex (bus::IBus embeds it)");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK != LHAL_V2_VARIANT_ID_NONE,
              "some variant must provide runtime::Task");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT != LHAL_V2_VARIANT_ID_NONE,
              "some variant must provide runtime::Event (the ServiceRunner idle wait blocks on it)");
using selected_runtime_task_t = ::lhal::v2::runtime::Task;
static_assert(std::is_same<decltype(std::declval<selected_runtime_task_t&>().start(nullptr, nullptr)),
                           ::lhal::v2::result_t<void>>::value,
              "runtime::Task::start must report launch failures as result_t<void>");
static_assert(std::is_same<decltype(std::declval<selected_runtime_task_t&>().join()), void>::value,
              "runtime::Task::join remains an idempotent void completion command");
static_assert(std::is_same<decltype(std::declval<const selected_runtime_task_t&>().joinable()), bool>::value,
              "runtime::Task::joinable remains a plain state query");
#if defined(ARDUINO) && defined(ESP_PLATFORM)
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino wins the runtime time injection when present");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Mutex on arduino (FreeRTOS-hosted)");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Task on arduino (FreeRTOS-hosted)");
static_assert(
    std::is_same<::lhal::v2::runtime::Mutex, ::lhal::variants::frameworks::freertos::hal::v2::runtime::Mutex>::value,
    "the unsuffixed name and the freertos variant type must be the same entity");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Event on arduino (a stub win here would turn the "
              "idle runner into a busy loop)");
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::freertos::hal::v2::runtime::Event>::value,
    "the unsuffixed name and the freertos variant type must be the same entity");
#elif defined(ARDUINO)
// Allowlisted non-ESP32 Arduino core (see _checker.hpp): no detected FreeRTOS
// or <thread> — arduino still wins the time
// injection, but Mutex/Event fall through to the stub fallback (single-task
// fakes; see stub/hal/runtime/runtime.hpp).
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "scan order: arduino wins the runtime time injection when present");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: no freertos/posix here, so the stub fake backs runtime::Mutex");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: no freertos/posix here, so the stub fake backs runtime::Task");
static_assert(LHAL_DETAIL_V0_IMPLEMENTATION_SUPPORTED_ == 0,
              "the installed library must compile v0 as an empty TU on non-ESP Arduino cores");
static_assert(
    std::is_same<::lhal::v2::runtime::Mutex, ::lhal::variants::frameworks::stub::hal::v2::runtime::Mutex>::value,
    "the unsuffixed name and the stub variant type must be the same entity");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: no freertos/posix here, so the stub fake backs runtime::Event");
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::stub::hal::v2::runtime::Event>::value,
    "the unsuffixed name and the stub variant type must be the same entity");
#elif defined(ESP_PLATFORM)
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF,
              "scan order: espidf wins the runtime time injection on a plain IDF build");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Mutex on espidf (FreeRTOS-hosted)");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Task on espidf (FreeRTOS-hosted)");
static_assert(
    std::is_same<::lhal::v2::runtime::Mutex, ::lhal::variants::frameworks::freertos::hal::v2::runtime::Mutex>::value,
    "the unsuffixed name and the freertos variant type must be the same entity");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "scan order: freertos wins runtime::Event on espidf (a stub win here would turn the "
              "idle runner into a busy loop)");
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::freertos::hal::v2::runtime::Event>::value,
    "the unsuffixed name and the freertos variant type must be the same entity");
#elif LHAL_FRAMEWORK_HAS_POSIX
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "scan order: posix provides runtime on a plain host build");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "scan order: posix provides runtime::Mutex on a plain host build");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "scan order: posix provides runtime::Task on a plain host build");
static_assert(
    std::is_same<::lhal::v2::runtime::Mutex, ::lhal::variants::frameworks::posix::hal::v2::runtime::Mutex>::value,
    "the unsuffixed name and the posix variant type must be the same entity");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX,
              "scan order: posix provides runtime::Event on a plain host build");
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::posix::hal::v2::runtime::Event>::value,
    "the unsuffixed name and the posix variant type must be the same entity");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: the stub fake backs runtime when no other variant offers it");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: the stub fake backs runtime::Mutex when no other variant offers it");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: the stub fake backs runtime::Task when no other variant offers it");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "scan order: the stub fake backs runtime::Event when no other variant offers it");
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::stub::hal::v2::runtime::Event>::value,
    "the unsuffixed name and the stub variant type must be the same entity");
#endif

// ---- Typed registry mirror ------------------------------------
// The enum and name table derive from the ids.hpp X-macro list; pin the
// PP face and the typed face to the same values / spellings.
static_assert(static_cast<uint16_t>(::lhal::v2::variant_id_t::PLATFORM_ESP32) == LHAL_V2_VARIANT_ID_PLATFORM_ESP32,
              "variant_id_t must mirror the PP registry values");
static_assert(::lhal::v2::variantIdName(::lhal::v2::variant_id_t::FRAMEWORK_ARDUINO)[0] == 'F',
              "variantIdName must resolve registry names");
static_assert(::lhal::v2::variantIdName(static_cast<uint16_t>(0xFFFFu))[0] == 'U',
              "variantIdName must answer UNKNOWN for unregistered values");

inline void compileCommonApiSurface(void)
{
    uint8_t tx[]  = {0x10, 0x20, 0x30, 0x40};
    uint8_t rx[4] = {};

    // Explicit local namespace: tests/VSim may share one domain across Hal
    // facades or construct another domain with the same pin numbers.
    ::lhal::v2::ResourceDomain isolated_domain;
    ::lhal::v2::Hal isolated_hal{isolated_domain};
    detail::useResult(isolated_hal.resourceDomain().sharesStateWith(isolated_domain));

    detail::DummyI2cBus i2c_bus;
    detail::i2c::IBusConfig i2c_bus_cfg;
    i2c_bus_cfg.pin_scl = 22;
    i2c_bus_cfg.pin_sda = 21;
    detail::useResult(i2c_bus.init(i2c_bus_cfg));
    static_assert(sizeof(detail::bus::BusCapabilities) <= 32, "BusCapabilities must remain a small bounded snapshot");
    static_assert(std::is_trivially_copyable<detail::bus::BusCapabilities>::value,
                  "BusCapabilities must remain allocation-free and value-like");
    const auto direct_caps = i2c_bus.capabilities();
    static_assert(std::is_same<decltype(std::declval<const detail::i2c::IBus&>().capabilities()),
                               detail::bus::BusCapabilities>::value &&
                      std::is_same<decltype(std::declval<const detail::spi::IBus&>().capabilities()),
                                   detail::bus::BusCapabilities>::value &&
                      std::is_same<decltype(std::declval<const detail::uart::IBus&>().capabilities()),
                                   detail::bus::BusCapabilities>::value &&
                      std::is_same<decltype(std::declval<const detail::i2s::IBus&>().capabilities()),
                                   detail::bus::BusCapabilities>::value &&
                      std::is_same<decltype(std::declval<const detail::pdm::IBus&>().capabilities()),
                                   detail::bus::BusCapabilities>::value,
                  "every acquired Bus kind must expose the same value snapshot type");
    detail::useResult(direct_caps.supports(detail::bus::BusFeature::MasterTransfer));
    detail::useResult(direct_caps.limit(detail::bus::BusLimit::MaxFrequencyHz));
    detail::useResult(direct_caps.generation());
    // Pin setters support either order without positional construction.
    detail::useResult(i2c_bus.init(detail::i2c::IBusConfig{}.setPinScl(22).setPinSda(21)));
    detail::useResult(i2c_bus.init(detail::i2c::IBusConfig{}.setPinSda(21).setPinScl(22)));
    static_assert(!std::is_constructible<detail::i2c::IBusConfig, int, int>::value,
                  "no untagged positional pin ctor (I2C)");
    static_assert(!std::is_constructible<detail::uart::IBusConfig, int, int>::value,
                  "no untagged positional pin ctor (UART)");
    detail::i2c::MasterAccessConfig i2c_cfg{};
    i2c_cfg.address                = 0x3C;
    i2c_cfg.freq                   = 400000;
    i2c_cfg.register_address_bytes = 2;
    detail::i2c::MasterAccessor i2c_dev{i2c_bus, i2c_cfg};
    detail::useResult(i2c_dev.setConfig(i2c_cfg));
    detail::useResult(i2c_dev.transfer(detail::i2c::TransferDesc{uint8_t{0x00}},
                                       detail::data::ConstDataSpan{tx, sizeof(tx)},
                                       detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(i2c_dev.write(detail::data::ConstDataSpan{tx, sizeof(tx)}));
    detail::useResult(i2c_dev.read(detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(i2c_dev.write(tx, sizeof(tx)));
    detail::useResult(i2c_dev.read(rx, sizeof(rx)));
    detail::useResult(i2c_dev.writeRegister8(uint8_t{0x01}, uint8_t{0x55}));
    detail::useResult(i2c_dev.writeRegister16BE(0x12, uint16_t{0x34}));
    detail::useResult(i2c_dev.writeRegister16LE(0x12, uint16_t{0x34}));
    detail::useResult(i2c_dev.writeRegister32BE(0x12, uint32_t{0x34}));
    detail::useResult(i2c_dev.writeRegister32LE(0x12, uint32_t{0x34}));
    detail::useResult(i2c_dev.writeRegister(uint16_t{0x1234}, tx, sizeof(tx)));
    detail::useResult(i2c_dev.readRegister(uint8_t{0x02}, rx, sizeof(rx)));
    detail::useResult(i2c_dev.readRegister(0x1234, detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(i2c_dev.readRegister8(0x1234));
    detail::useResult(i2c_dev.readRegister16BE(0x12));
    detail::useResult(i2c_dev.readRegister16LE(0x12));
    detail::useResult(i2c_dev.readRegister32BE(0x12));
    detail::useResult(i2c_dev.readRegister32LE(0x12));
    detail::useResult(i2c_dev.probe());
    detail::useResult(i2c_bus.probe(0x3C, lhal::v2::bus::WaitFor::ms(10), 400000));

    detail::DummySpiBus spi_bus;
    detail::spi::IBusConfig spi_bus_cfg;
    spi_bus_cfg.pin_clk  = 18;
    spi_bus_cfg.pin_mosi = 23;
    spi_bus_cfg.pin_miso = 19;
    detail::useResult(spi_bus.init(spi_bus_cfg));
    detail::spi::MasterAccessConfig spi_cfg{};
    spi_cfg.pin_cs             = 5;
    spi_cfg.freq               = 40000000;
    spi_cfg.spi_mode           = lhal::v2::spi::Mode::Mode0;
    spi_cfg.bit_order          = lhal::v2::spi::BitOrder::MsbFirst;
    spi_cfg.command_bits       = 8;
    spi_cfg.address_bits       = 16;
    spi_cfg.read_dummy_cycles  = 8;
    spi_cfg.write_dummy_cycles = 0;
    spi_cfg.data_path          = detail::spi::DataPath::FullDuplex;
    spi_cfg.dc_mode            = detail::spi::DcMode::None;
    spi_cfg.line_widths        = detail::spi::PhaseWidths{};
    detail::spi::MasterAccessor spi_dev{spi_bus, spi_cfg};
    detail::useResult(spi_dev.setConfig(spi_cfg));
    using lhal::v2::spi::BitOrder;
    using lhal::v2::spi::Mode;
    detail::useResult(spi_dev.setConfig(detail::spi::MasterAccessConfig{}
                                            .setSpiMode(Mode::Mode1)
                                            .setSpiMode(Mode::Mode2)
                                            .setSpiMode(Mode::Mode3)
                                            .setBitOrder(BitOrder::LsbFirst)));
    detail::useResult(spi_dev.beginAccess());
    detail::useResult(spi_dev.transfer(detail::spi::TransferDesc{}, detail::data::ConstDataSpan{tx, sizeof(tx)},
                                       detail::data::DataSpan{rx, sizeof(rx)}));
    detail::data::MemorySource spi_source{detail::data::ConstDataSpan{tx, sizeof(tx)}};
    detail::data::MemorySink spi_sink{detail::data::DataSpan{rx, sizeof(rx)}};
    detail::data::LimitedSource limited_source{&spi_source, sizeof(tx)};
    detail::data::LimitedSink limited_sink{&spi_sink, sizeof(rx)};
    detail::useResult(
        i2c_dev.transfer(detail::i2c::TransferDesc{}, &limited_source, sizeof(tx), &limited_sink, sizeof(rx)));
    detail::useResult(spi_dev.transfer(detail::spi::TransferDesc{}, &limited_source, &limited_sink, sizeof(tx)));
    detail::useResult(spi_dev.write(detail::data::ConstDataSpan{tx, sizeof(tx)}));
    detail::useResult(spi_dev.read(detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(spi_dev.write(tx, sizeof(tx)));
    detail::useResult(spi_dev.read(rx, sizeof(rx)));
    detail::useResult(spi_dev.writeCommand(uint32_t{0x2C}));
    detail::useResult(spi_dev.writeCommand(detail::data::ConstDataSpan{tx, 1}));
    detail::useResult(spi_dev.writeCommandAddress(uint32_t{0x0B}, uint32_t{0x001234}));
    detail::useResult(spi_dev.writeCommandData(uint32_t{0x2C}, detail::data::ConstDataSpan{tx, sizeof(tx)}));
    detail::useResult(spi_dev.writeCommandAddressData(uint32_t{0x0C}, uint32_t{0x001234},
                                                      detail::data::ConstDataSpan{tx, sizeof(tx)}));
    detail::useResult(spi_dev.readCommandData(uint32_t{0x0F}, detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(
        spi_dev.readCommandAddressData(uint32_t{0x0F}, uint32_t{0x001234}, detail::data::DataSpan{rx, sizeof(rx)}));
    detail::useResult(spi_dev.sendDummyClock(8));
    detail::useResult(spi_dev.endAccess());

    detail::DummyUartBus uart_bus;
    detail::uart::IBusConfig uart_bus_cfg;
    uart_bus_cfg.pin_tx = 17;
    uart_bus_cfg.pin_rx = 16;
    detail::useResult(uart_bus.init(uart_bus_cfg));
    // Pin setters support either order.
    detail::useResult(uart_bus.init(detail::uart::IBusConfig{}.setPinTx(17).setPinRx(16)));
    detail::useResult(uart_bus.init(detail::uart::IBusConfig{}.setPinRx(16).setPinTx(17)));
    detail::uart::AccessConfig uart_cfg{};
    uart_cfg.baud_rate          = 921600;
    uart_cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(10);
    uart_cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(2);
    uart_cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(10);
    uart_cfg.data_bits          = 8;
    uart_cfg.stop_bits          = 1;
    uart_cfg.parity             = detail::uart::parity_t::None;
    detail::uart::Accessor uart_dev{uart_bus, uart_cfg};
    detail::useResult(uart_dev.setConfig(uart_cfg));
    detail::useResult(uart_dev.beginAccess());
    detail::useResult(uart_dev.endAccess());
    detail::useResult(uart_dev.write(detail::data::ConstDataSpan{tx, sizeof(tx)}));
    detail::useResult(uart_dev.read(detail::data::DataSpan{rx, sizeof(rx)}));
    detail::data::MemorySource uart_source{detail::data::ConstDataSpan{tx, sizeof(tx)}};
    detail::data::MemorySink uart_sink{detail::data::DataSpan{rx, sizeof(rx)}};
    detail::useResult(uart_dev.write(uart_source, sizeof(tx)));
    detail::useResult(uart_dev.read(uart_sink, sizeof(rx)));
    detail::useResult(uart_dev.write(tx, sizeof(tx)));
    detail::useResult(uart_dev.read(rx, sizeof(rx)));
    detail::useResult(uart_dev.readableBytes());

    detail::uart::TxAccessor uart_tx{uart_bus, uart_cfg};
    detail::uart::RxAccessor uart_rx{uart_bus, uart_cfg};
    detail::useResult(uart_tx.setConfig(uart_cfg));
    detail::useResult(uart_rx.setConfig(uart_cfg));
    detail::useResult(uart_tx.beginAccess());
    detail::useResult(uart_tx.endAccess());
    detail::useResult(uart_rx.beginAccess());
    detail::useResult(uart_rx.endAccess());
    detail::useResult(uart_tx.write(tx, sizeof(tx)));
    detail::useResult(uart_rx.read(rx, sizeof(rx)));
    detail::useResult(uart_rx.readableBytes());

    // Stream adapters: the RX/TX accessors bind to the minimal stream
    // interfaces, and the adapters lift them into Source / Sink.
    detail::data::StreamReader& stream_reader = uart_rx;
    detail::data::StreamWriter& stream_writer = uart_tx;
    uint8_t stream_scratch[8];
    detail::data::StreamSource stream_source{stream_reader, detail::data::DataSpan{stream_scratch, 0}};
    detail::data::StreamSink stream_sink{stream_writer, detail::data::DataSpan{stream_scratch, 0}};
    detail::data::Source& stream_as_source = stream_source;
    detail::data::Sink& stream_as_sink     = stream_sink;
    // peek/reserve use max_len 1 (0 is a contract violation); the size-0
    // scratch makes both return INVALID_ARGUMENT before any I/O happens.
    detail::useResult(stream_as_source.peek(1));
    detail::useResult(stream_as_source.advance(0));
    (void)stream_as_source.eof();
    (void)stream_source.buffered();
    (void)stream_source.pendingSkip();
    detail::useResult(stream_as_sink.reserve(1));
    detail::useResult(stream_as_sink.commit(0));
    (void)stream_as_sink.closed();

    // BlockSource: block-queue Source backed by Allocator.
    {
        detail::data::BlockSource block_src{::lhal::v2::memory::defaultAllocator()};
        (void)block_src.eof();
        (void)block_src.blockCount();
        (void)block_src.totalBuffered();
        detail::useResult(block_src.peek(1));
        detail::useResult(block_src.advance(0));
    }

    // Frame codec: pure encode/decode plus the Source/Sink-driven
    // reader/writer. All calls below stay I/O-free (empty inputs).
    namespace frame = ::lhal::v2::frame;
    uint8_t frame_buf[frame::checkedFrameWireSize(1)];
    detail::useResult(frame::encodeDelimiter(detail::data::DataSpan{frame_buf, sizeof(frame_buf)}));
    detail::useResult(frame::encodeChecked(detail::data::DataSpan{frame_buf, sizeof(frame_buf)}, frame::Kind::Control,
                                           0, detail::data::ConstDataSpan{}));
    detail::useResult(
        frame::encodeData(detail::data::DataSpan{frame_buf, sizeof(frame_buf)}, 0, detail::data::ConstDataSpan{}));
    (void)frame::crc8AtmUpdate(0x00, 0x00);
    (void)frame::check8(0x04, 0x01);
    (void)frame::isCheckedKind(frame::Kind::Data);
    (void)frame::isKnownKind(0x01);
    (void)frame::isDelimiter(detail::data::ConstDataSpan{});
    frame::View frame_view;
    (void)frame::decode(detail::data::ConstDataSpan{}, frame_view);  // need_more, no I/O
    detail::data::MemorySource frame_src{detail::data::ConstDataSpan{}};
    detail::data::MemorySink frame_snk{detail::data::DataSpan{}};
    frame::FrameReader frame_reader{frame_src};
    frame::FrameWriter frame_writer{frame_snk};
    detail::useResult(frame_reader.next(frame_view));  // empty source -> END_OF_STREAM
    detail::useResult(frame_writer.writeDelimiter());  // closed sink -> CLOSED

    // Bytecode: encoder + runner surface. All calls stay I/O-free
    // (closed sinks, empty scripts, no registered targets touched).
    namespace bytecode = ::lhal::v2::bytecode;
    (void)bytecode::decodeLenVar(detail::data::ConstDataSpan{});
    detail::data::MemorySink bytecode_snk{detail::data::DataSpan{}};  // closed sink
    bytecode::BytecodeEncoder bytecode_enc{bytecode_snk};
    detail::useResult(bytecode_enc.delayMs(0));
    detail::useResult(bytecode_enc.gpioWriteHigh(nullptr, 0));
    detail::useResult(bytecode_enc.end());
    bytecode::BytecodeRunner bytecode_runner;
    detail::useResult(bytecode_runner.registerI2C(0, i2c_dev));
    detail::useResult(bytecode_runner.registerUART(0, uart_dev));
    detail::useResult(bytecode_runner.run(detail::data::ConstDataSpan{}));  // empty script -> no-op
    (void)bytecode_runner.storedData(0);
    (void)bytecode_runner.storedCount();
    (void)bytecode_runner.lastOffset();
    (void)bytecode_runner.unknownSkipped();
}

#if defined(ARDUINO)
inline void compileArduinoApiSurface(void)
{
    ::lhal::v2::i2c::BusConfig i2c_cfg;
    i2c_cfg.pin_scl = 22;
    i2c_cfg.pin_sda = 21;
    ::lhal::v2::spi::BusConfig spi_cfg;
    ::lhal::v2::uart::BusConfig uart_cfg;

    // Portable pin setters are independent of provider selection.
    ::lhal::v2::i2c::BusConfig i2c_pin_cfg   = ::lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    ::lhal::v2::uart::BusConfig uart_pin_cfg = ::lhal::v2::uart::BusConfig{}.setPinRx(16).setPinTx(17);
#if defined(NO_GLOBAL_INSTANCES) && defined(ESP_PLATFORM)
    TwoWire wire{0};
    (void)wire.begin();
    auto wire_policy = ::lhal::v2::native::borrowed(wire);
#elif defined(NO_GLOBAL_INSTANCES) && defined(ARDUINO_ARCH_ESP8266)
    TwoWire wire;
    (void)wire.begin();
    auto wire_policy = ::lhal::v2::native::borrowed(wire);
#else
    (void)Wire.begin();
    auto wire_policy = ::lhal::v2::native::borrowed(Wire);
#endif
#if defined(NO_GLOBAL_INSTANCES) && (defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266))
    SPIClass spi;
    spi.begin();
    auto spi_policy = ::lhal::v2::native::borrowed(spi);
#else
    SPI.begin();
    auto spi_policy = ::lhal::v2::native::borrowed(SPI);
#endif
#if (defined(ESP_PLATFORM) && (defined(NO_GLOBAL_INSTANCES) || defined(NO_GLOBAL_SERIAL))) || \
    (defined(ARDUINO_ARCH_ESP8266) && defined(NO_GLOBAL_INSTANCES))
    HardwareSerial serial_port{1};
    auto& serial = serial_port;
#elif defined(ARDUINO_ARCH_STM32)
    // STM32 may declare Serial1 even when the board only links another instance.
    HardwareSerial serial_port{PA10, PA9};
    auto& serial = serial_port;
#elif defined(ARDUINO_ARCH_RENESAS_UNO) && defined(NO_USB)
    // Disabling USB moves the board's hardware UART from Serial1 to Serial.
    auto& serial = Serial;
#else
    auto& serial = Serial1;
#endif
#if defined(ARDUINO_ARCH_ESP32)
    serial.begin(115200, SERIAL_8N1, 16, 17);
#else
    serial.begin(115200);
#endif
    auto serial_policy = ::lhal::v2::native::borrowed(serial);

    // Keep both routes linked when the Arduino core omits its default port.
    class Output : public Print {
        size_t write(uint8_t) override
        {
            return 1;
        }
    } output;
    detail::useResult(::lhal::v2::console::begin());
    ::lhal::v2::console::setOutput(output);
    ::lhal::v2::console::printf("build check");
    ::lhal::v2::console::end();

    // The specializations are declared in the framework headers and defined in
    // the library: link each one, so a build that enables Arduino next to
    // another framework cannot lose a definition unnoticed.
    detail::linkFunction(&::lhal::v2::i2c::NativeProvider<::lhal::v2::native::Borrowed<::TwoWire>>::acquire);
    detail::linkFunction(&::lhal::v2::spi::NativeProvider<::lhal::v2::native::Borrowed<::SPIClass>>::acquire);
    detail::linkFunction(
        &::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::HardwareSerial>>::acquire);
    detail::linkFunction(&::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::Stream>>::acquire);

    static_assert(sizeof(::lhal::v2::i2c::Bus_arduino) > 0, "Arduino I2C Bus type must be visible");
    static_assert(sizeof(::lhal::v2::spi::Bus_arduino) > 0, "Arduino SPI Bus type must be visible");
    static_assert(sizeof(::lhal::v2::uart::Bus_arduino) > 0, "Arduino UART Bus type must be visible");
    detail::useResult(i2c_cfg);
    detail::useResult(spi_cfg);
    detail::useResult(uart_cfg);
    detail::useResult(i2c_pin_cfg);
    detail::useResult(uart_pin_cfg);
    detail::useResult(wire_policy);
    detail::useResult(spi_policy);
    detail::useResult(serial_policy);
}
#endif

#if defined(ESP_PLATFORM)
inline void compileEspidfApiSurface(void)
{
#if LHAL_ESPIDF_I2C_HAS_MASTER
    ::lhal::v2::i2c::BusConfig i2c_cfg;
    i2c_cfg.pin_scl = 22;
    i2c_cfg.pin_sda = 21;
    static_assert(sizeof(::lhal::v2::i2c::Bus_espidf) > 0, "ESP-IDF I2C Bus type must be visible");
    detail::useResult(i2c_cfg);

    // BusConfig exposes the portable pin setters.
    ::lhal::v2::i2c::BusConfig i2c_pin_cfg = ::lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    detail::useResult(i2c_pin_cfg);
#endif

#if LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE
    // Keep the direct ISR backend linked into the official component-build ELF
    // so the post-link IRAM audit verifies every target instead of accepting a
    // backend discarded by section GC.
    ::lhal::v2::i2c::SlaveBus_espidf slave_bus;
    ::lhal::v2::i2c::SlaveBusConfig slave_cfg;
    slave_cfg.pin_scl = 22;
    slave_cfg.pin_sda = 21;
    detail::useResult(slave_bus.init(slave_cfg));
    detail::useResult(slave_bus.close());
#endif

#if LHAL_ESPIDF_SPI_HAS_MASTER
    ::lhal::v2::spi::BusConfig spi_cfg;
    static_assert(sizeof(::lhal::v2::spi::Bus_espidf) > 0, "ESP-IDF SPI Bus type must be visible");
    detail::useResult(spi_cfg);
#endif

    ::lhal::v2::uart::BusConfig uart_cfg;
    static_assert(sizeof(::lhal::v2::uart::Bus_espidf) > 0, "ESP-IDF UART Bus type must be visible");
    detail::useResult(uart_cfg);

    // Linked on every ESP build, Arduino-ESP32 included (see compileArduinoApiSurface).
    detail::linkFunction(
        &::lhal::v2::uart::NativeProvider<::lhal::v2::native::Managed<::lhal::v2::uart::NativePort>>::acquire);
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
    detail::linkFunction(&::lhal::v2::i2c::NativeProvider<
                         ::lhal::v2::native::Borrowed<::lhal::v2::i2c::NativeMasterBus>>::acquire);
#endif

    // Controller selection remains provider-owned.
    ::lhal::v2::uart::BusConfig uart_pin_cfg = ::lhal::v2::uart::BusConfig{}.setPinTx(17).setPinRx(16);
    detail::useResult(uart_pin_cfg);
}
#endif

#if defined(ESP_PLATFORM)
// Chip-level GPIO capabilities (PinBackup / ScopedPinBackup) are exposed under
// the public `lhal::v2::gpio` namespace directly from the platform layer,
// independent of which variant wins the GPIO HAL flat injection. Referencing
// them here via the public flat name keeps CI honest about that exposure
// (it would catch a regression where the symbols stop resolving).
inline void compileGpioCapabilityApiSurface(void)
{
    namespace gpio  = ::lhal::v2::gpio;
    namespace types = ::lhal::v2::types;

    static_assert(sizeof(gpio::PinBackup) > 0, "PinBackup must be visible under lhal::v2::gpio");
    static_assert(sizeof(gpio::ScopedPinBackup) > 0, "ScopedPinBackup must be visible under lhal::v2::gpio");

    gpio::PinBackup backup{types::gpio_number_t{21}};
    backup.setPin(types::gpio_number_t{22});
    detail::useResult(backup.getPin());
    backup.backup();
    backup.backup(types::gpio_number_t{23});
    detail::useResult(backup.captured());
    backup.restore();

    gpio::ScopedPinBackup guard{types::gpio_number_t{21}};
    detail::useResult(guard.getPin());
    detail::useResult(guard.armed());
    detail::useResult(guard.captured());
    gpio::ScopedPinBackup moved{static_cast<gpio::ScopedPinBackup&&>(guard)};  // move-only
    moved.dismiss();
}
#endif

#if LHAL_FRAMEWORK_HAS_POSIX
// Host POSIX UART variant surface. On a plain POSIX host build posix is the
// flat-injected UART provider; this references its suffixed variant type to
// keep CI honest about the exposure. Compile/surface only: it never opens a
// device, so it is safe to run in CI.
inline void compilePosixApiSurface(void)
{
    static_assert(sizeof(::lhal::v2::uart::Bus_posix) > 0, "POSIX UART Bus type must be visible");

    ::lhal::v2::uart::Bus_posix bus;
    ::lhal::v2::uart::BusConfig uart_cfg;
    detail::useResult(bus.init(uart_cfg));
    detail::useResult(bus.nativeHandle());

    static_assert(detail::IsNativeProviderSpecialized<::lhal::v2::uart::NativeProvider<
                      ::lhal::v2::native::Managed<::lhal::v2::uart::NativePath>>>::value,
                  "POSIX must specialize the UART NativeProvider for a managed NativePath");
    static_assert(
        detail::IsNativeProviderSpecialized<::lhal::v2::uart::NativeProvider<::lhal::v2::native::Managed<
            ::lhal::v2::uart::NativePath, ::lhal::v2::uart::NativeOptions>>>::value,
        "POSIX must specialize the UART NativeProvider for a managed NativePath with options");
    static_assert(
        detail::IsNativeProviderSpecialized<
            ::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::lhal::v2::uart::NativeFd>>>::value,
        "POSIX must specialize the UART NativeProvider for a borrowed NativeFd");
    detail::linkFunction(
        &::lhal::v2::uart::NativeProvider<::lhal::v2::native::Managed<::lhal::v2::uart::NativePath>>::acquire);
    detail::linkFunction(&::lhal::v2::uart::NativeProvider<::lhal::v2::native::Managed<
                             ::lhal::v2::uart::NativePath, ::lhal::v2::uart::NativeOptions>>::acquire);
    detail::linkFunction(
        &::lhal::v2::uart::NativeProvider<::lhal::v2::native::Borrowed<::lhal::v2::uart::NativeFd>>::acquire);
}
#endif

// runtime kind surface: free functions + the mutex contract, all
// through the flat-injected names so every target proves its variant
// (FreeRTOS detail on device, std::timed_mutex on the posix host,
// the fake on a bare native build) actually compiles.
inline void compileRuntimeApiSurface(void)
{
    namespace runtime = ::lhal::v2::runtime;
    detail::useResult(runtime::millis());
    detail::useResult(runtime::micros());
    runtime::delayMs(0);
    runtime::delayUs(0);
    runtime::Mutex mutex;
    auto locked = mutex.lock(0);
    detail::useResult(locked);
    if (locked) {
        detail::useResult(mutex.unlock());
    }
    runtime::Event event;
    static_assert(std::is_same_v<decltype(event.wait(0)), ::lhal::v2::result_t<void>>,
                  "runtime::Event::wait must return result_t<void>");
    static_assert(std::is_same_v<decltype(event.notify()), void>, "runtime::Event::notify must remain infallible void");
    event.notify();
    detail::useResult(event.wait(0));
}

inline void compileApiSurface(void)
{
    compileCommonApiSurface();
    compileRuntimeApiSurface();
#if defined(ARDUINO)
    compileArduinoApiSurface();
#endif
#if defined(ESP_PLATFORM)
    compileEspidfApiSurface();
    compileGpioCapabilityApiSurface();
#endif
#if LHAL_FRAMEWORK_HAS_POSIX
    compilePosixApiSurface();
#endif
}

}  // namespace m5hal_build_check::v2

#endif
