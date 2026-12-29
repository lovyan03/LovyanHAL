// SPDX-License-Identifier: MIT
#ifndef LHAL_FRAMEWORK_CHECKER_HPP
#define LHAL_FRAMEWORK_CHECKER_HPP

// ARDUINO / FREERTOS / SDL are also defined, with the SAME names, by the
// legacy hal/v0/framework_checker.hpp. Identical-token redefinition is
// well-formed, so sharing is intentional — but any edit here that changes
// those three definitions breaks the contract and shows up as a
// redefinition warning in the coexist fences (test_coexist_include,
// v0v2_check_*). v2-only additions (ESPIDF, POSIX, ...) are free.
// See spec/design/v0_v2_coexistence.md §制約.

#if defined(ARDUINO)
#define LHAL_FRAMEWORK_HAS_ARDUINO 1
#else
#define LHAL_FRAMEWORK_HAS_ARDUINO 0
#endif

// The arduino variant targets arduino-esp32 plus a short allowlist of other
// Arduino cores that the variant's ESP_PLATFORM-gated fallback paths (Wire /
// SPI begin() overloads, runtime::Mutex) have been written against: RP2040 /
// RP2350 (arduino-pico), UNO R4 Minima (ArduinoCore-renesas), SAMD51
// (Adafruit/Arduino SAMD core), STM32 (official ST core / STM32duino),
// nRF52840 (Adafruit nRF52 core), ESP8266 (official ESP8266 Arduino core),
// and Sony SPRESENSE. ESP8266 is Espressif silicon but NOT ESP_PLATFORM;
// it takes the generic paths except where noted per call site. None is
// HIL-verified (build-check only, see spec/design/variants.md); other
// Arduino cores still fail loudly here instead of dying deep inside a
// variant header. Widen this allowlist only after adding the matching
// fallback path.
//
// ARDUINO_ARCH_MBED is excluded explicitly: ArduinoCore-mbed's RP2040 boards
// also define ARDUINO_ARCH_RP2040, but that core is a different, unverified
// surface (Mbed OS underneath, its own GCC toolchain whose <chrono> the
// Arduino.h abs()/round() macros corrupt) — only earlephilhower's
// arduino-pico core has been written against here.
#if defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_MBED) && !defined(PICO_RISCV) && !defined(__riscv)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ARDUINO_ARCH_RENESAS_UNO) && defined(ARDUINO_UNOR4_MINIMA) && defined(ARDUINO_MINIMA)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ARDUINO_ARCH_SAMD) && defined(__SAMD51__)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ARDUINO_ARCH_STM32)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
// Adafruit nRF52 core only: the sandeepmistry core (ARDUINO_ARCH_NRF5, no
// ARDUINO_NRF52_ADAFRUIT) and Arduino's mbed-based nRF boards (Nano 33 BLE:
// ARDUINO_ARCH_MBED) are different, unverified surfaces.
#elif defined(ARDUINO_ARCH_NRF52) && defined(ARDUINO_NRF52_ADAFRUIT)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ARDUINO_ARCH_ESP8266)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ARDUINO_ARCH_SPRESENSE) && !defined(SUBCORE)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#elif defined(ESP_PLATFORM)
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 1
#else
#define LHAL_ARDUINO_VARIANT_SUPPORTED_ 0
#endif

#if defined(ARDUINO) && !LHAL_ARDUINO_VARIANT_SUPPORTED_
#error \
    "LHAL's arduino variant supports arduino-esp32, RP2040/RP2350 ARM (arduino-pico), UNO R4 Minima, SAMD51, STM32 (official ST core), nRF52840 (Adafruit nRF52 core), ESP8266, and SPRESENSE MainCore only; this Arduino core/configuration is not yet supported."
#endif

#undef LHAL_ARDUINO_VARIANT_SUPPORTED_

// ESP-IDF detection. ESP_PLATFORM means the ESP-IDF API surface is
// available, including Arduino-on-IDF and ESP-IDF projects that add
// Arduino as a component. When multiple framework variants offer the same
// HAL kind, scan order in the HAL entry header decides the default flat injection.
#if defined(ESP_PLATFORM)
#define LHAL_FRAMEWORK_HAS_ESPIDF 1
#else
#define LHAL_FRAMEWORK_HAS_ESPIDF 0
#endif

// FreeRTOS detection: the freertos framework variant provides
// runtime::Mutex and runtime::Task. Currently gated to the ESP-IDF
// include layout (<freertos/FreeRTOS.h>) because the Task implementation
// uses Espressif extensions (xTaskCreatePinnedToCore). When a portable
// FreeRTOS backend is added, widen this to also match <FreeRTOS.h>.
// The header alone does not identify ESP-IDF: arduino-pico ships one at the
// same path that is an #error unless the sketch opts in to FreeRTOS
// (__FREERTOS). When it does, only the Mutex, Event and task identity are
// used; see frameworks/freertos/_offer.hpp.
#if (!defined(ARDUINO) || defined(ESP_PLATFORM) || (defined(ARDUINO_ARCH_RP2040) && defined(__FREERTOS))) && \
    __has_include(<freertos/FreeRTOS.h>)
#define LHAL_FRAMEWORK_HAS_FREERTOS 1
#else
#define LHAL_FRAMEWORK_HAS_FREERTOS 0
#endif

// Raspberry Pi Pico SDK detection: active on RP2040 / RP2350 device builds
// (both standalone Pico SDK and earlephilhower's arduino-pico core, including
// 4.6.0 where PICO_ON_DEVICE is not defined on RP2040). Pico SDK host builds
// (PICO_ON_DEVICE == 0), ESP-IDF, and ArduinoCore-mbed are excluded.
#if (defined(PICO_RP2040) || defined(PICO_RP2350)) && (!defined(PICO_ON_DEVICE) || PICO_ON_DEVICE) && \
    !defined(ESP_PLATFORM) && !defined(ARDUINO_ARCH_MBED)
#if !__has_include(<pico/mutex.h>) || !__has_include(<pico/sem.h>)
#error "LHAL on RP2040 / RP2350 requires Pico SDK pico_sync (<pico/mutex.h> and <pico/sem.h>)"
#endif
// Without this, neither variant would offer a Mutex and the single-task fake
// would be used under a preemptive scheduler.
#if defined(__FREERTOS) && !LHAL_FRAMEWORK_HAS_FREERTOS
#error "LHAL with FreeRTOS on RP2040 / RP2350 requires an arduino-pico core that provides <freertos/FreeRTOS.h>"
#endif
#define LHAL_FRAMEWORK_HAS_PICOSDK 1
#else
#define LHAL_FRAMEWORK_HAS_PICOSDK 0
#endif

// POSIX host framework variant: active on a plain POSIX host (no Arduino /
// ESP-IDF / Pico SDK in the build). Offers UART (termios serial) and runtime
// (CLOCK_MONOTONIC time + std::timed_mutex). UART is opt-out, not opt-in:
// the host serial port is what a real application wants, so posix is the
// default UART provider there; set LHAL_CONFIG_POSIX_UART=0 to leave UART
// unprovided (e.g. a host test). The opt-out is scoped to the UART kind —
// it must not deactivate the variant, or every Bus on the host would
// silently fall back to the stub fake mutex. stub keeps no-op'ing the
// HAL kinds that have no host implementation.
#ifndef LHAL_CONFIG_POSIX_UART
#define LHAL_CONFIG_POSIX_UART 1
#endif
#if !defined(ESP_PLATFORM) && !defined(ARDUINO) && !LHAL_FRAMEWORK_HAS_PICOSDK && __has_include(<termios.h>)
#define LHAL_FRAMEWORK_HAS_POSIX 1
#else
#define LHAL_FRAMEWORK_HAS_POSIX 0
#endif

// BSD socket API: available on POSIX hosts (macOS / Linux) and on
// ESP-IDF targets (lwIP exposes <sys/socket.h> through the VFS).
// The bsd framework variant backs the TCP transport for the remote bus.
// SPRESENSE's NuttX SDK and Pico SDK/lwIP are excluded until verified.
#if defined(ARDUINO_ARCH_SPRESENSE) || LHAL_FRAMEWORK_HAS_PICOSDK
#define LHAL_FRAMEWORK_HAS_BSD_SOCKET 0
#elif __has_include(<sys/socket.h>) && __has_include(<netinet/tcp.h>) && __has_include(<netdb.h>)
#define LHAL_FRAMEWORK_HAS_BSD_SOCKET 1
#else
#define LHAL_FRAMEWORK_HAS_BSD_SOCKET 0
#endif

// Remote framework variant: proxy buses that forward operations to a peer
// MCU over RemoteSession (mux transport). Opt-in via build flag; when
// enabled, remote wins bus kinds not already claimed by a higher-priority
// variant. Scanned after posix and before software in the HAL entry header.
#ifndef LHAL_CONFIG_REMOTE_VARIANT
#define LHAL_CONFIG_REMOTE_VARIANT 0
#endif
#if LHAL_CONFIG_REMOTE_VARIANT
#define LHAL_FRAMEWORK_HAS_REMOTE 1
#else
#define LHAL_FRAMEWORK_HAS_REMOTE 0
#endif

#if __has_include(<SDL2/SDL.h>) || __has_include(<SDL.h>)
#define LHAL_FRAMEWORK_HAS_SDL 1
#else
#define LHAL_FRAMEWORK_HAS_SDL 0
#endif

#endif
