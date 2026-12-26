// SPDX-License-Identifier: MIT
// Compile-only check of the LovyanHAL v2 public API (not a runnable example).
//
// The checks, setup() and loop() live in BuildTest.cpp next to this file,
// which the Arduino IDE / arduino-cli compiles as part of this sketch. The
// same BuildTest.cpp is also built by the official ESP-IDF component build
// (test/idf_component_build) and the PlatformIO core 2.x build check.
// See examples/v2/HowToUse for runnable tutorials.

#if defined(ARDUINO) && defined(ESP_PLATFORM)
#include <esp_arduino_version.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
// Arduino-ESP32 3.0.x defines lwip_hook_ip6_input (referenced by liblwip.a when
// BSD sockets are linked) in its bundled Network library.
#include <Network.h>
#endif
#endif
