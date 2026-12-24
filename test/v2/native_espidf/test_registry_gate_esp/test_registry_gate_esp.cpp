// SPDX-License-Identifier: MIT
// The registry gate suite (test/v2/native/bus/test_registry_gate) on the
// FreeRTOS critical-section branch of the gate, the one ESP targets build.
// The registry's dependencies are read first on the host runtime; then the
// registry header itself is read with ESP_PLATFORM defined, so only its own
// switches take the ESP side: the short lock is portENTER_CRITICAL /
// portEXIT_CRITICAL from the fake FreeRTOS headers (a real lock under
// LHAL_TEST_ESPIDF_REGISTRY_GATE_HOST_HARNESS).

#include "lhal/v2/hal/bus/bus.hpp"
#include "lhal/v2/hal/bus/bus_handle.hpp"
#include "lhal/v2/hal/bus/native_binding.hpp"
#include "lhal/v2/hal/bus/resource_key.hpp"

#define ESP_PLATFORM 1
#include "lhal/v2/hal/bus/global_registry.hpp"
#undef ESP_PLATFORM

static_assert(LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_ == 1, "the FreeRTOS critical-section branch must be built");
static_assert(LHAL_REGISTRY_GATE_SHORTLOCK == 1, "the short-lock gate must be built");

#include "../../native/bus/test_registry_gate/test_registry_gate.cpp"

// Out-of-line definitions the suite links against: this env builds no src/,
// so the library's aggregate translation units are compiled here, after the
// registry header, with the same (host) settings. The env names them
// (LHAL_TEST_CORE_TU / LHAL_TEST_PERIPHERALS_TU): their directory carries the
// distribution's name.
#include LHAL_TEST_CORE_TU
#include LHAL_TEST_PERIPHERALS_TU
