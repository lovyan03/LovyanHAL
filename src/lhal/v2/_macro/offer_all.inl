// SPDX-License-Identifier: MIT
// clang-format off
//
// Re-includable. the HAL entry header re-includes this after every _offer.hpp
// during variant scanning: consumes the LHAL_VARIANT_CURRENT_*_ macros,
// emits the winner aliases for offered HALs (via offer_kind.inl), then
// undefs every consumed macro so the next pass starts clean.
//
// Inputs (from the just-included _offer.hpp):
//   LHAL_VARIANT_CURRENT_ALIAS_   — variant short name (e.g. arduino), also
//                                    the provider-symbol suffix
//   LHAL_VARIANT_CURRENT_BASE_NS_ — variant base namespace path (e.g.
//                                    frameworks::arduino; runtime kind only)
//   LHAL_VARIANT_CURRENT_ID_      — variant identity constant (variants/ids.hpp)
//   LHAL_VARIANT_CURRENT_HAS_HAL_*_ — capability flag(s)
//   LHAL_CONFIG_VARIANT_<KIND>    — NONE for ordered first-hit, or the exact
//                                    stable id eligible to win that kind
//
// Winner binding (emitted by offer_kind.inl on the first hit per kind):
//   facade bus kinds: selected portable factory;
//   gpio:       using Port / GPIO aliases + getMCUGPIO() / getGPIO() wrappers
//   runtime:    using namespace (time free functions only)
//   runtime_mutex: using Mutex = Mutex_<variant>;
//   runtime_task:  using Task  = Task_<variant>;
// Variants define provider concrete types directly in lhal::v2::<kind>
// with the `_<variant>` suffix. Public BusConfig remains the portable kind
// config; winner selection binds only the portable factory. Native policies
// are dispatched by the native type through each variant's own
// `<kind>::NativeProvider` specializations, independent of the winner.
//
// The first eligible hit also burns the winner's identity into
// LHAL_V2_SELECTED_VARIANT_<KIND> — a plain integer macro usable in
// both #if and static_assert (values: LHAL_V2_VARIANT_ID_*,
// variants/ids.hpp; the HAL entry header defaults unoffered kinds to NONE) —
// and that marker doubles as the kind's first-hit guard. #define does
// not expand its replacement list, so the value cannot be forwarded
// from the (later-undeffed) LHAL_VARIANT_CURRENT_ID_; the explicit
// #elif chain per variant id is the only way to fix the value at
// first-hit time, and it cannot be shared across kinds because the
// marker NAME is kind-specific. When adding a VARIANT, extend
// every chain (the #else makes a miss a compile error); when adding a
// KIND, copy one dispatch block and adjust the kind tokens.
//
// Note: v0/v2 coexistence — target / source namespaces both pass through
// the explicit ::v2:: sub namespace. The shared bus base classes live in
// lhal::v2::bus::*. v0 (when offered via
// inline namespace v0) provides its own legacy structure and is not
// touched by this scan.

// ---------------------------------------------------------------------
// hal/runtime (time functions only: millis / micros / delayMs / delayUs / yield)
//
// Split from the old monolithic runtime block: Mutex and Task are now
// independent sub-kinds (RUNTIME_MUTEX / RUNTIME_TASK below) so that
// FreeRTOS can win OS primitives while arduino/espidf win time.
// The RUNTIME block retains the `using namespace` injection for the
// time free functions. Burned by the EARLY scan in
// lhal/v2/hal/runtime/runtime.hpp (same as before).
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_) && LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_ && \
    ((LHAL_CONFIG_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_RUNTIME == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ runtime
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_
#    define LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_RUNTIME_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the runtime selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_

// ---------------------------------------------------------------------
// runtime::Mutex (sub-kind)
//
// Type alias injection: the first variant to offer RUNTIME_MUTEX wins
// `using Mutex = Mutex_<variant>;` in lhal::v2::runtime. FreeRTOS
// wins on embedded; posix/stub provide host/test fallbacks. Handled
// inline (not through offer_kind.inl) because the emit pattern differs
// from bus kinds and the monolithic runtime injection.
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_) && LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_ && \
    ((LHAL_CONFIG_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_RUNTIME_MUTEX == LHAL_VARIANT_CURRENT_ID_))

#  ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_
#    define LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the runtime_mutex selected-marker chain"
#    endif
namespace lhal { namespace v2 { namespace runtime {
using Mutex = ::lhal::v2::LHAL_VARIANT_CURRENT_BASE_NS_::hal::runtime::Mutex;
} } }
#  endif

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_

// ---------------------------------------------------------------------
// runtime::Task (sub-kind)
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_) && LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_ && \
    ((LHAL_CONFIG_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_RUNTIME_TASK == LHAL_VARIANT_CURRENT_ID_))

#  ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_
#    define LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the runtime_task selected-marker chain"
#    endif
namespace lhal { namespace v2 { namespace runtime {
using Task = ::lhal::v2::LHAL_VARIANT_CURRENT_BASE_NS_::hal::runtime::Task;
} } }
#  endif

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_

// ---------------------------------------------------------------------
// runtime::Event (sub-kind)
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_) && LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_ && \
    ((LHAL_CONFIG_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_RUNTIME_EVENT == LHAL_VARIANT_CURRENT_ID_))

#  ifndef LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_
#    define LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the runtime_event selected-marker chain"
#    endif
namespace lhal { namespace v2 { namespace runtime {
using Event = ::lhal::v2::LHAL_VARIANT_CURRENT_BASE_NS_::hal::runtime::Event;
} } }
#  endif

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_

// ---------------------------------------------------------------------
// hal/gpio
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_) && LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_ && \
    ((LHAL_CONFIG_VARIANT_GPIO == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_GPIO == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ gpio
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_GPIO_
#    define LHAL_DETAIL_VARIANT_SELECTED_GPIO_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_GPIO_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_GPIO LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the gpio selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_

// ---------------------------------------------------------------------
// hal/i2c
//
// Variants define their provider concrete types directly in lhal::v2::i2c
// (`Bus_<variant>` / `makePortableBackend_<variant>`, plus `NativeProvider`
// specializations for their native types). `i2c::BusConfig` is always the
// portable kind config; the winner binds the portable factory only.
// `i2c::Bus` is the shared runtime
// facade. The shared bus base classes live in
// lhal::v2::bus::*; the kind bases are i2c::IBus / i2c::IBusConfig.
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_I2C_) && LHAL_VARIANT_CURRENT_HAS_HAL_I2C_ && \
    ((LHAL_CONFIG_VARIANT_I2C == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_I2C == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ i2c
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_I2C_
#    define LHAL_DETAIL_VARIANT_SELECTED_I2C_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_FACADE_ 1  // i2c::Bus is a runtime facade; emit only BusConfig alias
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_I2C LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the i2c selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_I2C_

// ---------------------------------------------------------------------
// hal/spi
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_SPI_) && LHAL_VARIANT_CURRENT_HAS_HAL_SPI_ && \
    ((LHAL_CONFIG_VARIANT_SPI == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_SPI == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ spi
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_SPI_
#    define LHAL_DETAIL_VARIANT_SELECTED_SPI_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_FACADE_ 1  // spi::Bus is a runtime facade; emit only BusConfig alias
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_SPI LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the spi selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_SPI_

// ---------------------------------------------------------------------
// hal/i2s
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_I2S_) && LHAL_VARIANT_CURRENT_HAS_HAL_I2S_ && \
    ((LHAL_CONFIG_VARIANT_I2S == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_I2S == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ i2s
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_I2S_
#    define LHAL_DETAIL_VARIANT_SELECTED_I2S_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_FACADE_ 1  // i2s::Bus is a runtime facade; emit only BusConfig alias
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_I2S LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the i2s selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_I2S_

// ---------------------------------------------------------------------
// hal/pdm
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_PDM_) && LHAL_VARIANT_CURRENT_HAS_HAL_PDM_ && \
    ((LHAL_CONFIG_VARIANT_PDM == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_PDM == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ pdm
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_PDM_
#    define LHAL_DETAIL_VARIANT_SELECTED_PDM_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_FACADE_ 1
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_PDM LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the pdm selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_PDM_

// ---------------------------------------------------------------------
// hal/uart
// ---------------------------------------------------------------------
#if defined(LHAL_VARIANT_CURRENT_HAS_HAL_UART_) && LHAL_VARIANT_CURRENT_HAS_HAL_UART_ && \
    ((LHAL_CONFIG_VARIANT_UART == LHAL_V2_VARIANT_ID_NONE) ||                 \
     (LHAL_CONFIG_VARIANT_UART == LHAL_VARIANT_CURRENT_ID_))

#  define LHAL_OFFER_KIND_NS_ uart
#  ifndef LHAL_DETAIL_VARIANT_SELECTED_UART_
#    define LHAL_DETAIL_VARIANT_SELECTED_UART_ 1
#    define LHAL_OFFER_KIND_EMIT_FLAT_ 1
#    define LHAL_OFFER_KIND_FACADE_ 1  // uart::Bus is a runtime facade; emit only BusConfig alias
#    if LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_PLATFORM_ESP32
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_ESPIDF
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_POSIX
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK
#    elif LHAL_VARIANT_CURRENT_ID_ == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#      define LHAL_V2_SELECTED_VARIANT_UART LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#    else
#      error "offer_all.inl: LHAL_VARIANT_CURRENT_ID_ missing from the uart selected-marker chain"
#    endif
#  endif
#  include "./offer_kind.inl"

#endif  // LHAL_VARIANT_CURRENT_HAS_HAL_UART_

// ---------------------------------------------------------------------
// cleanup: undef every macro the just-completed _offer.hpp may have
// declared, so the next pass starts clean.
// ---------------------------------------------------------------------
#undef LHAL_VARIANT_CURRENT_ALIAS_
#undef LHAL_VARIANT_CURRENT_BASE_NS_
#undef LHAL_VARIANT_CURRENT_ID_
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_GPIO_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_I2C_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_I2C_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_SPI_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_SPI_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_I2S_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_I2S_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_PDM_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_PDM_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_UART_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_UART_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_MUTEX_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_TASK_
#endif
#ifdef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_
#  undef LHAL_VARIANT_CURRENT_HAS_HAL_RUNTIME_EVENT_
#endif
