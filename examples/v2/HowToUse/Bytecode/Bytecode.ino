// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUse / Bytecode
//
// Minimal Bytecode example: defines a static constexpr ROM script with
// `lhal::v2::bytecode::cx::makeScript()` and runs it directly with
// `BytecodeRunner::run()`.
// For dynamic encoding (BytecodeEncoder), I2C/SPI sequences, and non-blocking
// `step()` execution, see examples/v2/Advanced/BytecodeAsync/.
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>
#include <lhal/hal/v2/bytecode/bytecode_constexpr.hpp>

namespace lhal_ns = lhal::v2;
namespace bc    = lhal::v2::bytecode;
namespace bcx   = lhal::v2::bytecode::cx;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr lhal::v2::types::gpio_number_t PIN_LED = 2;
#else
constexpr lhal::v2::types::gpio_number_t PIN_LED = 32;  // e.g. Core BASIC backlight
#endif

// Compiled into .rodata with zero runtime encoding overhead.
static constexpr auto kBlinkScript = bcx::makeScript(
    bcx::gpioSetMode(lhal::v2::types::gpio_mode_t::Output, PIN_LED), bcx::gpioWriteHigh(PIN_LED), bcx::delayMs<200>(),
    bcx::gpioWriteLow(PIN_LED), bcx::delayMs<200>(), bcx::gpioWriteHigh(PIN_LED));

bc::BytecodeRunner runner;
bool hal_ready = false;

void setup()
{
    (void)lhal::v2::console::begin();
    if (!lhal::v2::Lovyan_Hal.begin().has_value()) {
        LHAL_LOGE("app", "Lovyan_Hal.begin failed");
        return;
    }
    runner.setGPIOGroup(lhal::v2::Lovyan_Hal.Gpio);
    hal_ready = true;
    lhal::v2::console::printf("Bytecode ROM script ready (%u bytes)\n", static_cast<unsigned>(kBlinkScript.size()));
}

void loop()
{
    if (!hal_ready) {
        lhal::v2::runtime::delayMs(1000);
        return;
    }

    auto res = runner.run(kBlinkScript.span());
    if (res.has_value()) {
        lhal::v2::console::printf("Bytecode ran %u bytes\n", static_cast<unsigned>(res.value()));
    } else {
        LHAL_LOGE("app", "Bytecode failed (%s) at offset %u", lhal::v2::error::toString(res.error()),
                   static_cast<unsigned>(runner.lastOffset()));
    }
    lhal::v2::runtime::delayMs(1000);
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
static void example_task(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

extern "C" void app_main(void)
{
#if defined(CONFIG_FREERTOS_UNICORE) && CONFIG_FREERTOS_UNICORE
    xTaskCreate(example_task, "example", 4096, nullptr, 1, nullptr);
#else
    xTaskCreatePinnedToCore(example_task, "example", 4096, nullptr, 1, nullptr, 1);
#endif
}
#elif !defined(ARDUINO)
int main(void)
{
    setup();
    return 0;
}
#endif
