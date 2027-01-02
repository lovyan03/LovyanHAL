// SPDX-License-Identifier: MIT
//
// LovyanHAL v2 entry header. Include this ONE header to opt into the v2 API;
// it wires up variant selection and pulls in every kind. This file is
// mostly variant plumbing (macros + winner-alias generation) and does
// NOT define the user-facing API itself. The documented call surface —
// Bus / Accessor / config types and their usage — lives in the per-kind
// namespace Doxygen at `lhal/v2/hal/<kind>/<kind>.hpp` (e.g.
// `lhal/v2/hal/i2c/i2c.hpp`). Read those for signatures; read the
// top-level README for a minimal runnable example.
#ifndef LOVYAN_HAL_V2_HPP_
#define LOVYAN_HAL_V2_HPP_

// The v2 API is written in C++17 (`constexpr` config,
// `if constexpr` variant selection). Fail loudly and early here instead
// of drowning the user in ~80 unexplained `constexpr` errors from deep
// inside the headers. A PlatformIO consumer on espressif32@6.x (Arduino
// core 2.x) defaults to gnu++11 and must opt in with `-std=gnu++17`;
// arduino-esp32 3.x and the Arduino IDE already default to C++17.
//
// The whole body is wrapped in the `#else` branch on purpose: GCC's
// `#error` is only a diagnostic and does NOT stop the compile, so without
// the wrap the user would still get this line PLUS the ~80 downstream
// C++17-syntax errors. Skipping the body keeps it to exactly one message.
#if !defined(__cplusplus)

#error \
    "LovyanHAL_v2.hpp requires C++17. From C, include <lhal_if/v2/common.h>, <lhal_if/v2/bus/i2c.h>, or <lhal_if/v2/image/display.h>."

#elif __cplusplus < 201703L

#error \
    "LovyanHAL v2 requires C++17. Add -std=gnu++17 to your build flags (PlatformIO: build_flags = -std=gnu++17 / build_unflags = -std=gnu++11)."

#else  // __cplusplus >= 201703L

#include "./lhal/lhal_config.hpp"  // LHAL_INLINE_V2

// Core v2 implementation lives in the brand-neutral `lhal::v2` / `lhal::v2::variants`
// namespaces. When LHAL_V2_INLINE is enabled, `lhal::*` exposes `::lhal::v2`
// without requiring callers to write `v2::`. The brand namespace below uses
// each brand's inline-namespace switch macro so callers can opt in
// independently while preserving `v2` in symbol mangling and explicit `::v2::`
// qualification.
#if LHAL_V2_INLINE
namespace lhal {
using namespace ::lhal::v2;
}  // namespace lhal
#endif

namespace lovyan {
namespace hal {
LHAL_INLINE_V2 namespace v2
{
    using namespace ::lhal::v2;
}
}  // namespace hal
namespace variants {
LHAL_INLINE_V2 namespace v2
{
    using namespace ::lhal::v2::variants;
}
}  // namespace variants
}  // namespace lovyan

// Guard the brand-neutral entry body once per TU so two distinct brand entry
// headers sharing the lhal core can coexist in the same translation unit
// without tripping the read-only output `#error` checks or re-running the
// variant scan. User predefinitions before the first entry header are still
// rejected on the initial pass.
#ifndef LHAL_DETAIL_V2_ENTRY_COMMON_INCLUDED_
#define LHAL_DETAIL_V2_ENTRY_COMMON_INCLUDED_ 1

#include "./lhal/v2/variants/ids.hpp"
#include "./lhal/v2/variants/platforms/_checker.hpp"
#include "./lhal/v2/variants/frameworks/_checker.hpp"

#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_MUTEX_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_TASK_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT) && !defined(LHAL_DETAIL_VARIANT_SELECTED_RUNTIME_EVENT_)
#error "LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_GPIO) && !defined(LHAL_DETAIL_VARIANT_SELECTED_GPIO_)
#error "LHAL_V2_SELECTED_VARIANT_GPIO is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_I2C) && !defined(LHAL_DETAIL_VARIANT_SELECTED_I2C_)
#error "LHAL_V2_SELECTED_VARIANT_I2C is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_SPI) && !defined(LHAL_DETAIL_VARIANT_SELECTED_SPI_)
#error "LHAL_V2_SELECTED_VARIANT_SPI is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_I2S) && !defined(LHAL_DETAIL_VARIANT_SELECTED_I2S_)
#error "LHAL_V2_SELECTED_VARIANT_I2S is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_PDM) && !defined(LHAL_DETAIL_VARIANT_SELECTED_PDM_)
#error "LHAL_V2_SELECTED_VARIANT_PDM is a read-only output and must not be predefined"
#endif
#if defined(LHAL_V2_SELECTED_VARIANT_UART) && !defined(LHAL_DETAIL_VARIANT_SELECTED_UART_)
#error "LHAL_V2_SELECTED_VARIANT_UART is a read-only output and must not be predefined"
#endif

// Validate selectors as C++ integer constant expressions as well as in the
// preprocessor scan. In a #if expression an undefined identifier becomes 0,
// which would otherwise turn a misspelled named ID into the NONE default.
static_assert(LHAL_CONFIG_VARIANT_RUNTIME == LHAL_CONFIG_VARIANT_RUNTIME,
              "LHAL_CONFIG_VARIANT_RUNTIME must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_RUNTIME_MUTEX == LHAL_CONFIG_VARIANT_RUNTIME_MUTEX,
              "LHAL_CONFIG_VARIANT_RUNTIME_MUTEX must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_RUNTIME_TASK == LHAL_CONFIG_VARIANT_RUNTIME_TASK,
              "LHAL_CONFIG_VARIANT_RUNTIME_TASK must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_RUNTIME_EVENT == LHAL_CONFIG_VARIANT_RUNTIME_EVENT,
              "LHAL_CONFIG_VARIANT_RUNTIME_EVENT must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_GPIO == LHAL_CONFIG_VARIANT_GPIO,
              "LHAL_CONFIG_VARIANT_GPIO must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_I2C == LHAL_CONFIG_VARIANT_I2C,
              "LHAL_CONFIG_VARIANT_I2C must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_SPI == LHAL_CONFIG_VARIANT_SPI,
              "LHAL_CONFIG_VARIANT_SPI must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_I2S == LHAL_CONFIG_VARIANT_I2S,
              "LHAL_CONFIG_VARIANT_I2S must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_PDM == LHAL_CONFIG_VARIANT_PDM,
              "LHAL_CONFIG_VARIANT_PDM must expand to a defined integer constant expression");
static_assert(LHAL_CONFIG_VARIANT_UART == LHAL_CONFIG_VARIANT_UART,
              "LHAL_CONFIG_VARIANT_UART must expand to a defined integer constant expression");

// runtime kinds (time + mutex + task + event): resolved EARLY, before any bus header —
// bus::IBus embeds runtime::Mutex by value, so the winning variant must
// be known here. The header below runs its own runtime-only scan pass
// (same dispatch block in offer_all.inl, other kinds masked); the main
// scan further down only re-emits the runtime variant aliases.
#include "./lhal/v2/hal/runtime/runtime.hpp"
#include "./lhal/v2/hal/console.hpp"
#include "./lhal/v2/hal/log.hpp"
#include "./lhal/v2/hal/diag.hpp"
#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "./lhal/v2/variants/frameworks/arduino/hal/console.hpp"
#endif

#include "./lhal/v2/hal/i2c/i2c.hpp"
#include "./lhal/v2/hal/i2c/c_abi_adapter.hpp"
#include "./lhal/v2/hal/i2c/slave.hpp"
#include "./lhal/v2/hal/i2c/slave_frame.hpp"
#include "./lhal/v2/hal/i2c/slave_accessor.hpp"
#include "./lhal/v2/hal/spi/spi.hpp"
#include "./lhal/v2/hal/spi/slave.hpp"
#include "./lhal/v2/hal/uart/uart.hpp"
#include "./lhal/v2/hal/i2s/i2s.hpp"
#include "./lhal/v2/hal/pdm/pdm.hpp"

#include "./lhal/v2/hal/bus/bus.hpp"
#include "./lhal/v2/hal/bus/bus_handle.hpp"
#include "./lhal/v2/hal/bus/global_registry.hpp"
#include "./lhal/v2/hal/gpio/gpio.hpp"
#include "./lhal/v2/hal/gpio/group.hpp"
#include "./lhal/v2/hal/service/service.hpp"
#include "./lhal/v2/hal/memory/allocator.hpp"
#include "./lhal/v2/hal/data.hpp"
#include "./lhal/v2/hal/data/memory.hpp"
#include "./lhal/v2/hal/data/stream.hpp"
#include "./lhal/v2/hal/data/block.hpp"
#include "./lhal/v2/hal/frame/frame.hpp"
#include "./lhal/v2/hal/slave/event.hpp"
#include "./lhal/v2/hal/slave/queue.hpp"
#include "./lhal/v2/hal/bytecode/bytecode.hpp"

#define LHAL_STATIC_MACRO_STRING(x) #x
// clang-format off
#define LHAL_STATIC_MACRO_CONCAT(x, y) LHAL_STATIC_MACRO_STRING(x/y)
#define LHAL_STATIC_MACRO_CONCAT3(x, y, z) LHAL_STATIC_MACRO_STRING(x/y/z)
// clang-format on

#define LHAL_STATIC_MACRO_PATH_HEADER LHAL_STATIC_MACRO_CONCAT(LHAL_V2_DETECTED_PLATFORM_VARIANT_PATH, hal.hpp)

#if LHAL_V2_DETECTED_PLATFORM_VARIANT_ID != LHAL_V2_VARIANT_ID_NONE
#include LHAL_STATIC_MACRO_PATH_HEADER
#endif

#undef LHAL_STATIC_MACRO_PATH_HEADER

// Pull in the Arduino framework variant when available.
#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "./lhal/v2/variants/frameworks/arduino/hal.hpp"
#endif

// ESP-IDF framework variant: active whenever ESP_PLATFORM exposes the
// ESP-IDF API surface. Arduino-on-IDF may therefore have both arduino and
// espidf variants; scan order decides the default flat injection.
#if LHAL_FRAMEWORK_HAS_ESPIDF
#include "./lhal/v2/variants/frameworks/espidf/hal.hpp"
#endif

// Raspberry Pi Pico SDK framework variant: supplies runtime time/GPIO on
// standalone Pico SDK and multicore Mutex/Event on Pico SDK and arduino-pico.
#if LHAL_FRAMEWORK_HAS_PICOSDK
#include "./lhal/v2/variants/frameworks/picosdk/hal.hpp"
#endif

// POSIX host framework variant: real serial port via termios. Active on a
// plain POSIX host build (see frameworks/_checker.hpp). Offers UART only.
#if LHAL_FRAMEWORK_HAS_POSIX
#include "./lhal/v2/variants/frameworks/posix/hal.hpp"
#endif

// Remote framework variant: proxy buses (I2C/SPI/UART/I2S/PDM) that forward to a
// peer MCU over RemoteSession. Opt-in via LHAL_CONFIG_REMOTE_VARIANT. The
// umbrella contributes the remote provider used by the selection scan below,
// so it must precede that scan.
#if LHAL_FRAMEWORK_HAS_REMOTE
#include "./lhal/v2/variants/frameworks/remote/hal.hpp"
#endif

// software variant: bit-banged HAL implementations always available as a
// fallback when no platform/framework variant offers a hardware version
// of the same HAL kind. Always included.
#include "./lhal/v2/variants/frameworks/software/hal.hpp"

// The selected variant backs the public facades (for example,
// lovyan::hal::v2::i2c::Bus). The scan below selects providers and emits
// aliases for kinds that expose their concrete variant directly.

// === variant scan and winner alias generation ===
//
// Scan order: platform -> freertos framework -> arduino framework ->
// espidf framework -> picosdk framework -> posix framework -> remote
// framework -> software framework -> stub fallback.
// Each pass includes the variant's _offer.hpp followed by
// offer_all.inl, which on the first eligible hit per kind binds the winner's
// suffixed types (`Bus_<variant>` etc., defined directly in
// lovyan::hal::v2::<kind>) to the unsuffixed names (`using Bus =
// Bus_<variant>;`) and undefs the LHAL_VARIANT_CURRENT_*_ macros.
// Non-winning variants stay addressable by their suffixed names.
// Eligibility is every offer when LHAL_CONFIG_VARIANT_<KIND> is NONE,
// otherwise only the offer whose stable variant id matches that input.

#include "./lhal/v2/variants/frameworks/stub/hal.hpp"
// offer_kind.inl binds the winner's portable factory and its fixed native identity.
#include "./lhal/v2/hal/bus/portable_factory.hpp"

// 1. platform _offer.hpp scan
#define LHAL_STATIC_MACRO_PATH_OFFER LHAL_STATIC_MACRO_CONCAT(LHAL_V2_DETECTED_PLATFORM_VARIANT_PATH, _offer.hpp)
#if LHAL_V2_DETECTED_PLATFORM_VARIANT_ID != LHAL_V2_VARIANT_ID_NONE
#include LHAL_STATIC_MACRO_PATH_OFFER
#include "./lhal/v2/_macro/offer_all.inl"
#endif
#undef LHAL_STATIC_MACRO_PATH_OFFER

// 2. freertos framework _offer.hpp scan (OS primitives: Mutex, Task).
//    Scanned before arduino/espidf so it wins RUNTIME_MUTEX/RUNTIME_TASK.
#if LHAL_FRAMEWORK_HAS_FREERTOS
#include "./lhal/v2/variants/frameworks/freertos/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 3. arduino framework _offer.hpp scan
#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "./lhal/v2/variants/frameworks/arduino/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 4. espidf framework _offer.hpp scan
#if LHAL_FRAMEWORK_HAS_ESPIDF
#include "./lhal/v2/variants/frameworks/espidf/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 4b. picosdk framework _offer.hpp scan
#if LHAL_FRAMEWORK_HAS_PICOSDK
#include "./lhal/v2/variants/frameworks/picosdk/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 5. posix host framework _offer.hpp scan (host serial; offers UART). Placed
//    before software/stub so it wins the host UART slot, which no other host
//    variant fills.
#if LHAL_FRAMEWORK_HAS_POSIX
#include "./lhal/v2/variants/frameworks/posix/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 6. remote framework _offer.hpp scan (proxy buses that forward operations to
//    a peer MCU via RemoteSession). Opt-in via
//    LHAL_CONFIG_REMOTE_VARIANT=1 build flag.
//    Scanned after posix so posix wins UART (the host serial transport), while
//    remote wins I2C / SPI / I2S / PDM (the tunnelled bus kinds) on host builds
//    where no higher-priority variant offers them.
#if LHAL_FRAMEWORK_HAS_REMOTE
#include "./lhal/v2/variants/frameworks/remote/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"
#endif

// 7. software framework _offer.hpp scan (always present, between hardware
//    variants and stub: provides bit-bang fallback for platforms / frameworks
//    that do not offer a hardware implementation of the HAL kind)
#include "./lhal/v2/variants/frameworks/software/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"

// 8. stub fallback _offer.hpp scan (always last)
#include "./lhal/v2/variants/frameworks/stub/_offer.hpp"
#include "./lhal/v2/_macro/offer_all.inl"

// Selected-variant markers: the scan passes above burned the winner's id
// into LHAL_V2_SELECTED_VARIANT_<KIND> for every offered kind. Default
// the unoffered kinds to NONE so `#if LHAL_V2_SELECTED_VARIANT_<KIND>
// == ...` comparisons are always well-formed. RUNTIME has no NONE
// default on purpose: bus::IBus depends on the type existing, so the
// early scan in lhal/v2/hal/runtime/runtime.hpp #errors instead when no
// variant offers it (the stub fallback always does).
#if LHAL_CONFIG_VARIANT_GPIO != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_GPIO_)
#error "LHAL_CONFIG_VARIANT_GPIO selects an unavailable variant or one that does not offer GPIO"
#endif
#if LHAL_CONFIG_VARIANT_I2C != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_I2C_)
#error "LHAL_CONFIG_VARIANT_I2C selects an unavailable variant or one that does not offer I2C"
#endif
#if LHAL_CONFIG_VARIANT_SPI != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_SPI_)
#error "LHAL_CONFIG_VARIANT_SPI selects an unavailable variant or one that does not offer SPI"
#endif
#if LHAL_CONFIG_VARIANT_I2S != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_I2S_)
#error "LHAL_CONFIG_VARIANT_I2S selects an unavailable variant or one that does not offer I2S"
#endif
#if LHAL_CONFIG_VARIANT_PDM != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_PDM_)
#error "LHAL_CONFIG_VARIANT_PDM selects an unavailable variant or one that does not offer PDM"
#endif
#if LHAL_CONFIG_VARIANT_UART != LHAL_V2_VARIANT_ID_NONE && !defined(LHAL_DETAIL_VARIANT_SELECTED_UART_)
#error "LHAL_CONFIG_VARIANT_UART selects an unavailable variant or one that does not offer UART"
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_GPIO_
#define LHAL_DETAIL_VARIANT_SELECTED_GPIO_ 1
#define LHAL_V2_SELECTED_VARIANT_GPIO      LHAL_V2_VARIANT_ID_NONE
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_I2C_
#define LHAL_DETAIL_VARIANT_SELECTED_I2C_ 1
#define LHAL_V2_SELECTED_VARIANT_I2C      LHAL_V2_VARIANT_ID_NONE
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_SPI_
#define LHAL_DETAIL_VARIANT_SELECTED_SPI_ 1
#define LHAL_V2_SELECTED_VARIANT_SPI      LHAL_V2_VARIANT_ID_NONE
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_I2S_
#define LHAL_DETAIL_VARIANT_SELECTED_I2S_ 1
#define LHAL_V2_SELECTED_VARIANT_I2S      LHAL_V2_VARIANT_ID_NONE
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_PDM_
#define LHAL_DETAIL_VARIANT_SELECTED_PDM_ 1
#define LHAL_V2_SELECTED_VARIANT_PDM      LHAL_V2_VARIANT_ID_NONE
#endif
#ifndef LHAL_DETAIL_VARIANT_SELECTED_UART_
#define LHAL_DETAIL_VARIANT_SELECTED_UART_ 1
#define LHAL_V2_SELECTED_VARIANT_UART      LHAL_V2_VARIANT_ID_NONE
#endif

// Bind the pool's SPI hardware factory now that LHAL_V2_SELECTED_VARIANT_SPI
// is finalized.
#if defined(LHAL_DETAIL_SPI_HAS_HARDWARE_BACKEND_) && LHAL_FRAMEWORK_HAS_ESPIDF && LHAL_ESPIDF_SPI_HAS_MASTER
#include "./lhal/v2/variants/frameworks/espidf/hal/spi/hardware_factory.hpp"
#endif

// ----- LHAL_V2_TARGET_IS_PC convenience macro -----
//
// True when the build targets a POSIX host (PC), not an MCU.
// User code can branch on `#if LHAL_V2_TARGET_IS_PC` instead of
// `#if !defined(ESP_PLATFORM)` for dual-target sources.
#ifdef LHAL_V2_TARGET_IS_PC
#error "LHAL_V2_TARGET_IS_PC is a read-only output and must not be predefined"
#endif
#define LHAL_V2_TARGET_IS_PC LHAL_FRAMEWORK_HAS_POSIX

// ----- HalCore (singleton HAL object layer) -----
//
// Declare the `HalCore` class in a context where every flat-injection
// scan has already happened. The placement is an exception to the
// 1:1 namespace/filename rule (see spec/architecture.md, namespace-rules
// section). Callers reach sub-objects via `lovyan::hal::v2::Lovyan_Hal.Gpio.*`.
#include "./lhal/v2/hal/hal_core.hpp"
#include "./lhal/v2/hal/display/display.hpp"
#include "./lhal/v2/hal/audio/audio.hpp"

#endif  // LHAL_DETAIL_V2_ENTRY_COMMON_INCLUDED_

namespace lhal {
namespace v2 {
inline Hal& getLovyan_Hal()
{
    return getDefaultHal();
}
// Eager-initialized convenience alias for setup()/loop() and function-local scopes.
// From namespace-scope initializers or another library's global constructor, ALWAYS
// call getLovyan_Hal() instead to avoid the static initialization order fiasco.
extern Hal& Lovyan_Hal;
}  // namespace v2
}  // namespace lhal

#endif  // __cplusplus >= 201703L

#endif  // LOVYAN_HAL_V2_HPP_
