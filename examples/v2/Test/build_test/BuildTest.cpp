// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — BuildTest
//
// CI build verification: exercises public v2 API types and calls so that a
// successful compile and link proves the API surface across targets and SDK
// versions has not broken. This file is NOT a runnable example — see
// examples/v2/HowToUse for working tutorials.
//
// Build:
//   Arduino IDE / arduino-cli: this sketch folder (build_test.ino + this file)
//   ESP-IDF component check  : test/idf_component_build
//   PlatformIO core 2.x      : build_unflags = -std=gnu++11, build_flags = -std=gnu++17
// =============================================================================

// Checked before the library headers fill in the defaults.
#if !defined(LHAL_CONFIG_PLATFORM_ESP32_SPI) && !defined(LHAL_CONFIG_VARIANT_SPI)
#define LHAL_BUILD_TEST_DEFAULT_SPI 1
#else
#define LHAL_BUILD_TEST_DEFAULT_SPI 0
#endif

#include <LovyanHAL_v2_remote.hpp>
#include <lhal/v2/boards/m5stack/candidates.hpp>
#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32
#include <lhal/v2/boards/cyd/esp32_2432s028.hpp>
#endif
#include <lhal/v2/hal/data/waiting_fifo.hpp>
#include <lhal/v2/hal/display/strip_session.hpp>
#include <lhal/v2/hal/input/touch.hpp>
#include <lhal/v2/drivers/touch/gt911.hpp>
#include <lhal/v2/drivers/touch/st7123.hpp>
#include <lhal/v2/drivers/touch/xpt2046.hpp>
#include <lhal_if/v2/input/touch_transform.h>

#include <cstdint>
#include <type_traits>

namespace lhal_bt = lhal::v2;

// Dual-core ESP32 / ESP32-S3 use the register-level SPI backend by default. The
// condition is spelled out here instead of reusing the backend's own macros so
// that an accidental change of the default is caught.
#if LHAL_BUILD_TEST_DEFAULT_SPI && defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER && \
    !defined(CONFIG_FREERTOS_UNICORE) && (defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3))
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_PLATFORM_ESP32,
              "the register-level SPI backend is the default on dual-core ESP32 / ESP32-S3");
#endif

#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kScreenW == 240u);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kScreenH == 320u);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kDisplayFreqHz == 40000000u);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kProbeFreqHz == 4000000u);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kTouchFreqHz == 2000000u);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinLcdSclk == 14);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinLcdMosi == 13);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinLcdMiso == 12);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinLcdCs == 15);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinLcdDc == 2);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinBl == 21);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinTouchSclk == 25);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinTouchMosi == 32);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinTouchMiso == 39);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinTouchCs == 33);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::kPinTouchIrq == 36);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::Ili9341)
                  .bgr_order == true);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::Ili9341)
                  .invert_color == false);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::Ili9341)
                  .transform == LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::St7789)
                  .bgr_order == false);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::St7789)
                  .invert_color == false);
static_assert(lhal_bt::boards::cyd::Esp32_2432S028::panelDefaults(lhal_bt::boards::cyd::Esp32_2432S028::Panel::St7789)
                  .transform == LHAL_IF_V2_DISPLAY_TRANSFORM_NONE);
#endif

// Verify default variant selection on RP2040 / RP2350 (Pico SDK and arduino-pico).
#if (defined(PICO_RP2040) || defined(PICO_RP2350)) && (!defined(PICO_ON_DEVICE) || PICO_ON_DEVICE) && \
    !defined(ESP_PLATFORM) && !defined(ARDUINO_ARCH_MBED)
static_assert(LHAL_FRAMEWORK_HAS_PICOSDK == 1, "Pico SDK variant must be detected on RP2040 / RP2350 device builds");
static_assert(LHAL_FRAMEWORK_HAS_POSIX == 0, "POSIX variant must stay disabled on Pico SDK builds");
static_assert(LHAL_FRAMEWORK_HAS_BSD_SOCKET == 0, "BSD socket must stay disabled on Pico SDK builds");
static_assert(LHAL_CONFIG_BUS_REGISTRY_CAPACITY == 16, "RP2040 / RP2350 must use MCU bus registry capacity (16)");
#if LHAL_FRAMEWORK_HAS_ARDUINO
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "arduino-pico must keep the Arduino runtime clock");
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_ARDUINO,
              "arduino-pico must keep the Arduino GPIO backend");
#if !defined(__FREERTOS)
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "arduino-pico without FreeRTOS must use the Pico SDK Mutex");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "arduino-pico without FreeRTOS must use the Pico SDK Event");
#else
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "arduino-pico with FreeRTOS must use the FreeRTOS Mutex");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_FREERTOS,
              "arduino-pico with FreeRTOS must use the FreeRTOS Event");
#endif
#else
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "standalone Pico SDK must select the Pico SDK runtime clock");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "standalone Pico SDK must select the Pico SDK Mutex");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "standalone Pico SDK must select the Pico SDK Event");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "standalone Pico SDK must leave RUNTIME_TASK on stub");
static_assert(
    std::is_same_v<lhal_bt::runtime::Task, lhal::v2::variants::frameworks::stub::hal::runtime::ThreadlessTask>,
    "standalone Pico SDK must use ThreadlessTask");
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "standalone Pico SDK must select the Pico SDK GPIO backend");
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "standalone Pico SDK must select the Pico SDK SPI backend");
#endif
#endif

// Prevent dead-code elimination so the linker verifies out-of-line API symbols.
static volatile bool kExecuteChecks = false;

static void checkErrorAndResult()
{
    const lhal_bt::error::error_t ok = lhal_bt::error::error_t::OK;
    (void)lhal_bt::error::isOk(ok);
    (void)lhal_bt::error::isError(lhal_bt::error::error_t::TIMEOUT_ERROR);
    (void)lhal_bt::error::toString(lhal_bt::error::error_t::INVALID_ARGUMENT);
    (void)lhal_bt::error::error_t::NOT_IMPLEMENTED;
    (void)lhal_bt::error::error_t::BUSY;
    (void)lhal_bt::error::error_t::IO_ERROR;
    (void)lhal_bt::error::error_t::CLOSED;
    (void)lhal_bt::error::error_t::OUT_OF_RESOURCE;
    (void)lhal_bt::error::error_t::BUFFER_OVERFLOW;

    lhal_bt::result_t<int> ok_val{42};
    (void)ok_val.has_value();
    (void)ok_val.value();
    (void)static_cast<bool>(ok_val);
    const int deref = *ok_val;
    (void)deref;
}

static void checkRuntimeAndMemory()
{
    auto& alloc = lhal_bt::memory::defaultAllocator();
    (void)alloc.hasTempPool();
    (void)alloc.freeTempBlocks();
    (void)lhal_bt::memory::Allocator::tempBlockCount();

    (void)sizeof(lhal_bt::runtime::Mutex);
    (void)sizeof(lhal_bt::runtime::Event);
    (void)sizeof(lhal_bt::runtime::Task);

    if (kExecuteChecks) {
        (void)lhal_bt::console::begin();
        lhal_bt::console::print("ok\n");
        LHAL_LOGI("bt", "millis=%lu", static_cast<unsigned long>(lhal_bt::runtime::millis()));
        (void)lhal_bt::runtime::micros();
        lhal_bt::runtime::delayMs(1);
        lhal_bt::runtime::delayUs(1);
    }
}

static void checkGpio()
{
    (void)sizeof(lhal_bt::gpio::Pin);
    if (kExecuteChecks) {
        auto pin = lhal_bt::Lovyan_Hal.Gpio.tryGetPin(0);
        if (pin.has_value()) {
            (void)pin->setMode(lhal_bt::types::gpio_mode_t::Output);
            (void)pin->write(true);
            (void)pin->read();
        }
    }
}

static void checkI2C()
{
    (void)sizeof(lhal_bt::i2c::BusConfig);
    (void)sizeof(lhal_bt::i2c::LogicalBusConfig);
    (void)sizeof(lhal_bt::i2c::SlaveBusConfig);
    (void)sizeof(lhal_bt::i2c::BusHandle);
    (void)sizeof(lhal_bt::i2c::SlaveBusHandle);

    if (kExecuteChecks) {
        auto& hal = lhal_bt::getLovyan_Hal();
        auto cfg  = lhal_bt::i2c::BusConfig{}.setPinSda(21).setPinScl(22);
        auto bus  = hal.I2C.acquire(cfg);
        if (bus.has_value()) {
            (void)bus->probe(0x50);
            auto acfg = lhal_bt::i2c::MasterAccessConfig{}.setAddress(0x50).setFreq(100000);
            lhal_bt::i2c::MasterAccessor dev{*bus, acfg};
            (void)dev.readRegister8(uint8_t{0x00});
            (void)dev.writeRegister8(uint8_t{0x00}, uint8_t{0x01});
            (void)hal.I2C.close(*bus);
        }
        lhal_bt::i2c::LogicalBusConfig lcfg{};
        auto lbus = hal.I2C.acquire(lcfg);
        if (lbus.has_value()) {
            (void)hal.I2C.close(*lbus);
        }
        auto scfg = lhal_bt::i2c::SlaveBusConfig{}.setPinSda(21).setPinScl(22).setAddress(0x42);
        auto sbus = hal.I2C.acquireSlave(scfg);
        if (sbus.has_value()) {
            (void)hal.I2C.close(*sbus);
        }
        (void)hal.I2C.commitBuses(lhal_bt::bus::WaitFor::ms(0));
    }
}

static void checkSPI()
{
    (void)sizeof(lhal_bt::spi::BusConfig);
    (void)sizeof(lhal_bt::spi::LogicalBusConfig);
    (void)sizeof(lhal_bt::spi::SlaveBusConfig);
    (void)sizeof(lhal_bt::spi::BusHandle);
    (void)sizeof(lhal_bt::spi::SlaveBusHandle);

    if (kExecuteChecks) {
        auto& hal = lhal_bt::getLovyan_Hal();
        auto cfg  = lhal_bt::spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19);
        auto bus  = hal.SPI.acquire(cfg);
        if (bus.has_value()) {
            auto acfg = lhal_bt::spi::MasterAccessConfig{}.setupWithPinDc(27).setPinCs(14).setFreq(10000000);
            lhal_bt::spi::MasterAccessor dev{*bus, acfg};
            static constexpr uint8_t kTx[] = {0x9F, 0x00};
            (void)dev.write(kTx, sizeof(kTx));
            (void)dev.writeCommandData(0x9F, lhal_bt::data::ConstDataSpan{kTx, sizeof(kTx)});
            (void)hal.SPI.close(*bus);
        }
        lhal_bt::spi::LogicalBusConfig lcfg{};
        auto lbus = hal.SPI.acquire(lcfg);
        if (lbus.has_value()) {
            (void)hal.SPI.close(*lbus);
        }
        auto scfg = lhal_bt::spi::SlaveBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19).setPinCs(14);
        auto sbus = hal.SPI.acquireSlave(scfg);
        if (sbus.has_value()) {
            (void)hal.SPI.close(*sbus);
        }
        (void)hal.SPI.commitBuses(lhal_bt::bus::WaitFor::ms(0));
    }
}

static void checkUART()
{
    (void)sizeof(lhal_bt::uart::BusConfig);
    (void)sizeof(lhal_bt::uart::BusHandle);
    (void)sizeof(lhal_bt::uart::Accessor);

    if (kExecuteChecks) {
        auto& hal = lhal_bt::getLovyan_Hal();
        auto cfg  = lhal_bt::uart::BusConfig{}.setPinTx(17).setPinRx(16);
        auto bus  = hal.UART.acquire(cfg);
        if (bus.has_value()) {
            lhal_bt::uart::Accessor acc;
            (void)acc.setConfig(lhal_bt::uart::AccessConfig{}.setBaudRate(115200));
            if (acc.bind(*bus).has_value()) {
                uint8_t buf[4]{};
                (void)acc.write(buf, sizeof(buf));
                (void)acc.readableBytes();
                (void)acc.read(buf, sizeof(buf));
            }
            (void)hal.UART.close(*bus);
        }
    }
}

static void checkI2SAndPDM()
{
    (void)sizeof(lhal_bt::i2s::BusConfig);
    (void)sizeof(lhal_bt::i2s::BusHandle);
    (void)sizeof(lhal_bt::pdm::IBusConfig);
    (void)sizeof(lhal_bt::pdm::BusHandle);

    if (kExecuteChecks) {
        auto& hal = lhal_bt::getLovyan_Hal();
        auto ibus = hal.I2S.acquire(lhal_bt::i2s::BusConfig{}.setPinBclk(12).setPinWs(0).setPinDout(2));
        if (ibus.has_value()) {
            (void)hal.I2S.close(*ibus);
        }
        auto pbus = hal.PDM.acquire(lhal_bt::pdm::IBusConfig{}.setPinClk(1).setPinDin(2));
        if (pbus.has_value()) {
            (void)hal.PDM.close(*pbus);
        }
    }
}

static void checkDataFrameBytecode()
{
    (void)sizeof(lhal_bt::data::LimitedSource);
    (void)sizeof(lhal_bt::data::RingFIFO);
    (void)sizeof(lhal_bt::data::BlockSource);
    (void)sizeof(lhal_bt::data::BlockFIFO);
    (void)sizeof(lhal_bt::data::WaitingFIFO);
    (void)sizeof(lhal_bt::frame::View);
    (void)sizeof(lhal_bt::bytecode::BytecodeEncoder);
    (void)sizeof(lhal_bt::bytecode::BytecodeRunner);

    if (kExecuteChecks) {
        const uint8_t bytes[4]{};
        lhal_bt::frame::View view{};
        (void)lhal_bt::frame::decode({bytes, sizeof(bytes)}, view);
        lhal_bt::bytecode::BytecodeRunner runner;
        (void)runner.run(lhal_bt::data::ConstDataSpan{bytes, sizeof(bytes)});

        uint8_t fifo_buf[16]{};
        lhal_bt::data::WaitingFIFO fifo{fifo_buf, sizeof(fifo_buf), 10u};
        auto writer = fifo.writer();
        auto reader = fifo.reader();
        (void)writer.reserve(4u);
        (void)reader.peek(4u);
        fifo.abort();

        lhal_bt::slave::SlaveEventEndpoint slave_events;
        (void)slave_events.begin(1u);
        (void)slave_events.dispatchEvents();
        slave_events.end(1u);
    }
}

static void checkDisplayBoardsAndTouch()
{
    (void)sizeof(lhal_bt::display::SpiPanelConfig);
    (void)sizeof(lhal_bt::display::SpiDisplay);
    (void)sizeof(lhal_bt::display::DisplayHandle);
    (void)sizeof(lhal_bt::display::StripSession);
    (void)sizeof(lhal_bt::display::StripSessionConfig);
    (void)sizeof(lhal_bt::boards::m5stack::AutoBoard);
    (void)sizeof(lhal_bt::input::TouchPanelHandle);

    if (kExecuteChecks) {
        auto cfg    = lhal_bt::display::SpiPanelConfig::withDcPin(27, 320u, 240u).setPinBl(32).setBgrOrder(true);
        auto cfg_3w = lhal_bt::display::SpiPanelConfig::withDcBit(320u, 240u);
        (void)cfg_3w;
        auto bus = lhal_bt::getLovyan_Hal().SPI.acquire(lhal_bt::spi::BusConfig{}.setPinClk(18).setPinMosi(23));
        if (bus.has_value()) {
            lhal_bt::display::SpiDisplay disp;
            (void)disp.begin(bus.value(), cfg);
            lhal_bt::display::DisplayHandle h = disp.handle();
            lhal_bt::display::StripSession strips{h, lhal_bt::display::StripSessionConfig{8u, 4u}};
            if (strips.valid() && strips.beginFrame() == LHAL_IF_V2_OK) {
                while (auto strip = strips.borrow()) {
                    if (strip.commit() != LHAL_IF_V2_OK) {
                        break;
                    }
                }
                (void)strips.endFrame();
                (void)strips.finish();
            }
            disp.end();
        }

        // Exercises the board definitions of the target chip (see m5stack/candidates.hpp),
        // including EspLcdDisplay and EspPpaBlitter on esp32p4.
        lhal_bt::boards::m5stack::AutoBoard board;
        (void)board.begin();
        (void)board.begin(lhal_bt::boards::BoardOptions{}.setFrameBufferCount(3u).setVsyncWait(true));
        if (board.begin(lhal_bt::Lovyan_Hal) == lhal_bt::boards::AutoDetectStatus::Ok) {
            auto panel = board.display(0);
            auto touch = board.touchPanelForDisplay(0);
            if (panel.valid()) {
                (void)panel.fillRect({0, 0, 8, 8}, 0u, 0u);
                (void)panel.flush();
            }
            if (touch.valid()) {
                lhal_if_v2_touch_point_t points[5]{};
                lhal_if_v2_touch_frame_t frame{};
                if (touch.read(points, frame) == LHAL_IF_V2_OK) {
                    (void)lhal_if::v2::firstTouchContact(points, frame.count);
                }
            }
        }

        const lhal_if_v2_touch_affine_t affine{1, 0, 0, 0, 1, 0, 0, {0, 0, 0}};
        lhal_if_v2_touch_point_t tp{};
        (void)lhal_if_v2_touch_apply_affine(&affine, &tp);
        (void)lhal_if_v2_touch_rotate(&tp, 320, 240, 90);

#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32
        lhal_bt::boards::cyd::Esp32_2432S028 cyd;
        (void)cyd.begin();
        (void)cyd.begin(lhal_bt::boards::cyd::Esp32_2432S028::Config{});
        if (cyd.begin(lhal_bt::Lovyan_Hal).has_value()) {
            (void)cyd.name();
            (void)cyd.detectedPanel();
            int32_t rx = 0, ry = 0;
            bool down = false;
            (void)cyd.rawTouch().readRawPoint(rx, ry, down);
            cyd.end();
        }
#endif
#if defined(CONFIG_IDF_TARGET_ESP32P4) && CONFIG_IDF_TARGET_ESP32P4
        lhal_bt::boards::m5stack::Tab5 tab5;
        (void)tab5.begin();
        if (tab5.begin(lhal_bt::Lovyan_Hal).has_value()) {
            (void)tab5.name();
            (void)tab5.detectedPanel();
            tab5.end();
        }
#endif
    }
}

static void checkRemote()
{
    auto& hal = lhal_bt::getLovyan_Hal();
    (void)lhal_bt::remote::hasRemoteConnection(hal);
    (void)hal.resourceDomain().binding();
    (void)lhal_bt::DomainBinding::Unbound;
    (void)lhal_bt::DomainBinding::Local;
    (void)lhal_bt::DomainBinding::Remote;
    (void)lhal_bt::DomainBinding::Ending;

    lhal_bt::remote::DeviceConfig remote_cfg;
    if (kExecuteChecks) {
        (void)hal.begin();
        (void)lhal_bt::remote::connect(hal, nullptr);
        (void)lhal_bt::remote::connect(hal, "local", remote_cfg);
        (void)hal.end();
        (void)lhal_bt::remote::pump(hal);
        (void)lhal_bt::remote::session(hal);
        (void)lhal_bt::remote::capabilities(hal);
    }
}

static void runAllChecks()
{
    checkErrorAndResult();
    checkRuntimeAndMemory();
    checkGpio();
    checkI2C();
    checkSPI();
    checkUART();
    checkI2SAndPDM();
    checkDataFrameBytecode();
    checkDisplayBoardsAndTouch();
    checkRemote();
}

#if defined(ARDUINO)
void setup()
{
    runAllChecks();
}
void loop()
{
}
#elif defined(ESP_PLATFORM)
#if !defined(LHAL_BUILD_TEST_NO_APP_MAIN)
extern "C" void app_main(void)
{
    runAllChecks();
}
#endif
#else
int main(void)
{
    runAllChecks();
    return 0;
}
#endif
