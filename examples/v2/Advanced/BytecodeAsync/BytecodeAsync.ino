// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseBytecode
//
// Encodes GPIO, I2C, and SPI scripts with BytecodeEncoder, then runs
// the written bytes locally with BytecodeRunner. USB Serial shows the
// result of each script and any error offset.
//
// Target hardware: M5Stack Core BASIC (no external wiring needed).
//   Button A (GPIO39) : GPIO script  - blinks the LCD backlight (GPIO32)
//   Button B (GPIO38) : I2C script   - reads an IP5306 power IC register
//                       (addr 0x75, reg 0x70) into store slot 1
//   Button C (GPIO37) : SPI script   - first press resets + wakes the LCD
//                       (ILI9342C: SWRESET/SLPOUT/DISPON), later presses
//                       toggle display inversion (INVON/INVOFF)
//
// =============================================================================

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include <LovyanHAL.hpp>
#include "scripts.hpp"

namespace lhal_ns  = lhal::v2;
namespace bytecode = lhal::v2::bytecode;

// ---- M5Stack Core BASIC pin map ---------------------------------------------
constexpr int PIN_BTN_A = 39;
constexpr int PIN_BTN_B = 38;
constexpr int PIN_BTN_C = 37;

constexpr int PIN_I2C_SCL = 22;  // internal I2C (IP5306 power IC)
constexpr int PIN_I2C_SDA = 21;

constexpr int PIN_SPI_CLK  = 18;  // LCD SPI
constexpr int PIN_SPI_MOSI = 23;
constexpr int PIN_SPI_MISO = 19;
// ---- HAL objects + runner -----------------------------------------------------

lhal::v2::i2c::Bus i2c_bus;
lhal::v2::spi::Bus spi_bus;
lhal::v2::i2c::MasterAccessConfig i2c_acc_cfg{};  // overwritten by bus_configure scripts
lhal::v2::spi::MasterAccessConfig spi_acc_cfg{};
lhal::v2::i2c::MasterAccessor i2c_dev{i2c_bus, i2c_acc_cfg};
lhal::v2::spi::MasterAccessor spi_dev{spi_bus, spi_acc_cfg};

bytecode::BytecodeRunner runner;

bool hal_ready    = false;
bool lcd_started  = false;
bool lcd_inverted = true;  // The init script leaves the panel inverted.

// Edge-detected active-low button (Core BASIC buttons have external pull-ups).
struct Button {
    lhal::v2::types::gpio_number_t number;
    lhal::v2::gpio::Pin pin;
    bool last = true;

    lhal::v2::result_t<void> configure(lhal::v2::gpio::GPIOGroup& gpio)
    {
        auto resolved = gpio.tryGetPin(number);
        if (!resolved.has_value()) {
            return lhal::v2::make_unexpected(resolved.error());
        }
        pin = *resolved;
        return pin.setMode(lhal::v2::types::gpio_mode_t::Input);
    }

    bool pressed(void)
    {
        const bool now = pin.read();
        const bool hit = last && !now;
        last           = now;
        return hit;
    }
};

Button btn_a{PIN_BTN_A, {}};
Button btn_b{PIN_BTN_B, {}};
Button btn_c{PIN_BTN_C, {}};

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

// A generic lambda rather than a function template: the Arduino IDE
// preprocessor emits prototypes for sketch functions and drops the template
// header, which breaks a template function defined in a .ino file.
const auto runScript = [](const char* label, auto build) -> bool {
    uint8_t script[192];
    lhal::v2::data::MemorySink sink{script, sizeof(script)};
    bytecode::BytecodeEncoder encoder{sink};
    if (auto encoded = build(encoder); !encoded.has_value()) {
        printError(label, encoded.error());
        return false;
    }
    auto result = runner.run({script, sink.written()});
    if (!result.has_value()) {
        LHAL_LOGE("app", "%s: error %d at offset %u", label, static_cast<int>(result.error()),
                   static_cast<unsigned>(runner.lastOffset()));
        return false;
    }
    lhal::v2::console::printf("%s: ok (%u bytes executed)\n", label, static_cast<unsigned>(result.value()));
    return true;
};

void setup()
{
    (void)lhal::v2::console::begin();
    // Bind Lovyan_Hal to this device; buses and pins are refused before this.
    auto hal_begun = lhal::v2::Lovyan_Hal.begin();
    if (!hal_begun.has_value()) {
        printError("Lovyan_Hal.begin", hal_begun.error());
        return;
    }
    lhal::v2::runtime::delayMs(300);
    lhal::v2::console::print("\n");
    lhal::v2::console::print("LovyanHAL HowToUseBytecode (M5Stack Core BASIC)\n");
    lhal::v2::console::print("A: GPIO backlight blink / B: I2C IP5306 read / C: SPI LCD init + invert\n");

    for (auto* button : {&btn_a, &btn_b, &btn_c}) {
        auto configured = button->configure(lhal::v2::Lovyan_Hal.Gpio);
        if (!configured.has_value()) {
            printError("button mode", configured.error());
            return;
        }
    }

    lhal::v2::i2c::BusConfig i2c_cfg = lhal::v2::i2c::BusConfig{}.setPinScl(PIN_I2C_SCL).setPinSda(PIN_I2C_SDA);
    if (auto r = i2c_bus.init(i2c_cfg); !r.has_value()) {
        printError("i2c bus init", r.error());
        return;
    }

    auto spi_cfg = lhal::v2::spi::BusConfig{}
                       .setPinClk(PIN_SPI_CLK)
                       .setPinMosi(PIN_SPI_MOSI)
                       .setPinMiso(PIN_SPI_MISO)
                       .setPinDc(bytecode_example::kLcdDc);
    if (auto r = spi_bus.init(spi_cfg); !r.has_value()) {
        printError("spi bus init", r.error());
        return;
    }

    // Everything the scripts may address gets registered up front; the
    // scripts themselves carry the per-target configuration.
    (void)runner.registerI2C(0, i2c_dev);
    (void)runner.registerSPI(0, spi_dev);
    runner.setGPIOGroup(lhal::v2::Lovyan_Hal.Gpio);

    hal_ready = true;
    lhal::v2::console::print("ready.\n");
}

void loop()
{
    if (!hal_ready) {
        lhal::v2::runtime::delayMs(1000);
        return;
    }

    if (btn_a.pressed()) {
        runScript("GPIO blink", bytecode_example::encodeBlink);
    }

    if (btn_b.pressed() && runScript("I2C read", bytecode_example::encodeI2cRead)) {
        auto stored = runner.storedData(1);
        if (stored.size > 0) {
            lhal::v2::console::printf("  IP5306 reg 0x70 = 0x%02X\n", stored.data[0]);
        }
    }

    if (btn_c.pressed()) {
        if (!lcd_started) {
            lcd_started  = runScript("LCD init", bytecode_example::encodeLcdInit);
            lcd_inverted = true;
        } else {
            const bool next = !lcd_inverted;
            if (runScript(next ? "LCD invert on" : "LCD invert off",
                          [next](auto& encoder) { return bytecode_example::encodeLcdInversion(encoder, next); })) {
                lcd_inverted = next;
            }
        }
    }

    lhal::v2::runtime::delayMs(10);  // light debounce for the edge detector
}

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
extern "C" {
void loopTask(void*)
{
    setup();
    for (;;) {
        loop();
    }
}

void app_main()
{
    constexpr auto loop_core = portNUM_PROCESSORS > 1 ? 1 : 0;
    if (xTaskCreatePinnedToCore(loopTask, "loopTask", 8192, nullptr, 1, nullptr, loop_core) != pdPASS) {
        (void)lhal::v2::console::begin();
        printError("xTaskCreatePinnedToCore", lhal::v2::error::error_t::OUT_OF_RESOURCE);
    }
}
}
#elif LHAL_FRAMEWORK_HAS_POSIX
int main()
{
    setup();
    for (;;) {
        loop();
    }
}
#endif
