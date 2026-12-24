// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — HowToUseI2SAudio
//
// Plays a 440 Hz sine wave (16-bit / 44.1 kHz) continuously through the
// built-in speaker. Only LovyanHAL v2 is used (no M5Unified dependency).
//
// Supported boards:
//   - M5Stack Core2 V1.1 (ESP32): AXP2101 PMIC speaker enable over external I2C.
//                                  Verified on hardware.
//                                  NOTE: Core2 V1.0 (AXP192) is NOT supported here.
//                                  (AXP192 uses a different register map.)
//   - M5Stack CoreS3  (ESP32-S3): AW9523 + AW88298 amplifier over internal I2C.
//                                  NOTE: currently UNVERIFIED on hardware (no sound
//                                  in the first trial; the amplifier prerequisites
//                                  may be incomplete).
//
// Pin / register sources:
//   M5Unified's public board definitions and speaker bring-up implementations.
//   - CoreS3: AW9523 / AW88298 initialization; internal I2C uses SCL=GPIO11,
//             SDA=GPIO12; I2S uses BCK=GPIO34, WS=GPIO33, DOUT=GPIO13.
//   - Core2 V1.1: AXP2101 ALDO3 speaker power; external I2C uses SCL=GPIO22,
//             SDA=GPIO21; I2S uses BCK=GPIO12, WS=GPIO0, DOUT=GPIO2.
//
// Audio configuration:
//   - 44100 Hz sample rate, 16-bit stereo, Philips standard
//   - 440 Hz sine wave, chunk size = 512 samples per channel = 2048 bytes
//
// Framework compatibility:
//   - Arduino (Arduino IDE / PlatformIO arduino framework)
//   - ESP-IDF (PlatformIO espidf framework, build-check only)
// =============================================================================

#include <LovyanHAL.hpp>

#include <cmath>

#if !defined(ARDUINO) && defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif
#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

namespace lhal_ns = lhal::v2;

// ---------------------------------------------------------------------------
// Board detection / pin constants
// ---------------------------------------------------------------------------

#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ---- CoreS3 ----
static constexpr int PIN_I2C_SCL      = 11;  // internal I2C (AW9523, AW88298)
static constexpr int PIN_I2C_SDA      = 12;
static constexpr int PIN_I2S_BCK      = 34;
static constexpr int PIN_I2S_WS       = 33;
static constexpr int PIN_I2S_DOUT     = 13;
static constexpr uint8_t AW9523_ADDR  = 0x58;
static constexpr uint8_t AW88298_ADDR = 0x36;
#define BOARD_NAME "CoreS3"

#elif defined(CONFIG_IDF_TARGET_ESP32)
// ---- Core2 V1.1 (AXP2101) ----
// Core2 V1.0 (AXP192) is NOT supported here (see file header).
static constexpr int PIN_I2C_SCL      = 22;  // external I2C shared with PMIC
static constexpr int PIN_I2C_SDA      = 21;
static constexpr int PIN_I2S_BCK      = 12;
static constexpr int PIN_I2S_WS       = 0;
static constexpr int PIN_I2S_DOUT     = 2;
static constexpr uint8_t AXP2101_ADDR = 0x34;
#define BOARD_NAME "Core2 V1.1"

#else
#error "I2SAudio: unsupported target. Build for esp32 (Core2 V1.1) or esp32s3 (CoreS3)."
#endif

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

// I2S bus: a handle to the acquired bus (espidf variant via IDF gen5 driver).
// The bus stays open for the lifetime of playback. (I2C is needed only to
// bring up the speaker amplifier; it is closed after initAmplifier below.)
static lhal::v2::i2s::BusHandle i2s_bus;
static lhal::v2::i2s::BusConfig i2s_bus_cfg;
static lhal::v2::i2s::AccessConfig i2s_acc_cfg{};

static bool audio_ready = false;

// ---------------------------------------------------------------------------
// Error helper
// ---------------------------------------------------------------------------

static void logMemorySummary()
{
#if defined(ESP_PLATFORM)
    const size_t int_free   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t dma_free   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    const size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    auto& alloc             = lhal::v2::memory::defaultAllocator();
    LHAL_LOGI("app", "Memory: internal=%u B (dma=%u B), psram=%u B, temp_pool=%s (%u/%u blocks free)",
              static_cast<unsigned>(int_free), static_cast<unsigned>(dma_free), static_cast<unsigned>(psram_free),
              alloc.hasTempPool() ? "ready" : "none", static_cast<unsigned>(alloc.freeTempBlocks()),
              static_cast<unsigned>(lhal::v2::memory::Allocator::tempBlockCount()));
#endif
}

static void printError(const char* label, lhal::v2::error::error_t error)
{
    LHAL_LOGE("app", "%s failed: %s (%d)", label, lhal::v2::error::toString(error), static_cast<int>(error));
}

// ---------------------------------------------------------------------------
// Amplifier init (CoreS3: AW9523 port + AW88298 / Core2: AXP2101 ALDO3)
//
// I2C lives here only: one MasterAccessor per device (reused across that
// device's register writes) and the fixed-width register helpers keep
// the amplifier bring-up out of the audio path's way.
// ---------------------------------------------------------------------------

#if defined(CONFIG_IDF_TARGET_ESP32S3)

// This register sequence follows M5Unified's CoreS3 AW9523/AW88298
// speaker bring-up.
// sample_rate=44100 → rate index 7 in rate_tbl {4,5,6,8,10,11,15,20,22,44}
// → reg 0x06 = 7 | 0x14C0 (BCK mode 16*2) = 0x14C7.
static bool initAmplifier(const lhal::v2::i2c::BusHandle& i2c)
{
    // AW9523: enable speaker power (port-1 output reg 0x02, bit 2).
    lhal::v2::i2c::MasterAccessor aw9523{i2c, lhal::v2::i2c::MasterAccessConfig{}.setFreq(400000).setAddress(AW9523_ADDR)};
    auto port1 = aw9523.readRegister8(0x02);
    if (!port1.has_value()) {
        printError("AW9523 read port 1", port1.error());
        return false;
    }
    auto power = aw9523.writeRegister8(0x02, *port1 | 0b00000100);
    if (!power.has_value()) {
        printError("AW9523 enable speaker power", power.error());
        return false;
    }

    // AW88298: 44.1 kHz / 16-bit BCK config. Registers are 16-bit, MSB first.
    lhal::v2::i2c::MasterAccessor aw88298{i2c, lhal::v2::i2c::MasterAccessConfig{}.setFreq(400000).setAddress(AW88298_ADDR)};
    struct RegisterValue {
        uint8_t address;
        uint16_t value;
    };
    constexpr RegisterValue settings[] = {
        {0x61, 0x0673},  // boost disabled
        {0x04, 0x4040},  // I2SEN=1, AMPPD=0, PWDN=0
        {0x05, 0x0008},  // unmute
        {0x06, 0x14C7},  // BCK=16*2, rate index 7 (44100 Hz)
        {0x0C, 0x0064},  // full volume
    };
    for (const auto& setting : settings) {
        auto written = aw88298.writeRegister16BE(setting.address, setting.value);
        if (!written.has_value()) {
            LHAL_LOGE("app", "AW88298 register 0x%02X write failed: %s", static_cast<unsigned>(setting.address),
                       lhal::v2::error::toString(written.error()));
            return false;
        }
    }
    return true;
}

#elif defined(CONFIG_IDF_TARGET_ESP32)

// Core2 V1.1 amplifier init: AXP2101 ALDO3 → 3300 mV to power the speaker.
// The voltage encoding follows M5Unified's AXP2101_Class::_set_LDO(2, 3300): reg 0x94 =
// (3300 - 500) / 100 = 0x1C, reg 0x90 bit 2 = ALDO3 enable.
static bool initAmplifier(const lhal::v2::i2c::BusHandle& i2c)
{
    auto cfg = lhal::v2::i2c::MasterAccessConfig{}.setAddress(AXP2101_ADDR).setFreq(400000);
    lhal::v2::i2c::MasterAccessor axp{i2c, cfg};

    // ALDO3 = 3300 mV (0.5 V base + 0x1C * 100 mV).
    auto voltage = axp.writeRegister8(0x94, 0x1C);
    if (!voltage.has_value()) {
        printError("AXP2101 set ALDO3 voltage", voltage.error());
        return false;
    }
    auto enables = axp.readRegister8(0x90);
    if (!enables.has_value()) {
        printError("AXP2101 read regulator enables", enables.error());
        return false;
    }
    auto power = axp.writeRegister8(0x90, *enables | 0x04);
    if (!power.has_value()) {
        printError("AXP2101 enable ALDO3", power.error());
        return false;
    }
    return true;
}

#endif

// ---------------------------------------------------------------------------
// Sine-wave audio generation
// ---------------------------------------------------------------------------

static constexpr uint32_t SAMPLE_RATE  = 44100;
static constexpr uint32_t SINE_FREQ_HZ = 440;
static constexpr size_t CHUNK_SAMPLES  = 512;  // samples per channel per chunk

static uint32_t s_sine_phase = 0;

// Fill one chunk with stereo 16-bit 440 Hz sine at -6 dBFS.
static void fillSineChunk(int16_t* samples)
{
    for (size_t i = 0; i < CHUNK_SAMPLES; ++i) {
        const float angle = 2.0f * static_cast<float>(M_PI) * static_cast<float>(SINE_FREQ_HZ) *
                            static_cast<float>(s_sine_phase) / static_cast<float>(SAMPLE_RATE);
        const int16_t sample = static_cast<int16_t>(16383.0f * sinf(angle));  // -6 dBFS
        samples[i * 2 + 0]   = sample;                                        // left
        samples[i * 2 + 1]   = sample;                                        // right
        ++s_sine_phase;
        if (s_sine_phase >= SAMPLE_RATE) {
            s_sine_phase = 0;
        }
    }
}

// ---------------------------------------------------------------------------
// Core init/loop logic (shared between Arduino and ESP-IDF entry points)
// ---------------------------------------------------------------------------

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
    lhal::v2::console::print("LovyanHAL HowToUseI2SAudio — board: " BOARD_NAME "\n");

    // ---- Amplifier init (acquire I2C just for bring-up, then let go) ----
    lhal::v2::i2c::BusConfig i2c_bus_cfg = lhal::v2::i2c::BusConfig{}.setPinScl(PIN_I2C_SCL).setPinSda(PIN_I2C_SDA);
    auto acquired                     = lhal::v2::Lovyan_Hal.I2C.acquire(i2c_bus_cfg);
    if (!acquired.has_value()) {
        printError("I2C acquire", acquired.error());
        return;
    }
    const bool amplifier_ok = initAmplifier(acquired.value());
    // Playback uses I2S only: close the I2C bus once the amplifier is set up.
    auto i2c_closed = lhal::v2::Lovyan_Hal.I2C.close(acquired.value());
    if (!i2c_closed.has_value()) {
        printError("I2C close", i2c_closed.error());
    }
    if (!amplifier_ok) return;
    lhal::v2::console::print("Amplifier init OK\n");

    // ---- I2S bus init ----
    i2s_bus_cfg.setPinBclk(PIN_I2S_BCK).setPinWs(PIN_I2S_WS).setPinDout(PIN_I2S_DOUT).setTxBufferSize(8192);

    auto i2s_acquired = lhal::v2::Lovyan_Hal.I2S.acquire(i2s_bus_cfg);
    if (!i2s_acquired.has_value()) {
        printError("I2S bus acquire", i2s_acquired.error());
        return;
    }
    i2s_bus = i2s_acquired.value();
    lhal::v2::console::print("I2S bus init OK\n");

    // ---- I2S access config ----
    i2s_acc_cfg.setSampleRateHz(SAMPLE_RATE)
        .setBitsPerSample(16)
        .setChannels(2)
        .setWriteTimeout(lhal::v2::bus::WaitFor::ms(200));

    audio_ready = true;
    logMemorySummary();
    lhal::v2::console::print("Playing 440 Hz sine wave...\n");
}

static void i2sAudioLoop(void)
{
    static int16_t chunk[CHUNK_SAMPLES * 2];  // stereo
    static size_t offset = sizeof(chunk);
    if (offset == sizeof(chunk)) {
        fillSineChunk(chunk);
        offset = 0;
    }

    // Limit the accessor to this iteration so other writers can use the bus.
    lhal::v2::i2s::TxAccessor acc{i2s_bus, i2s_acc_cfg};
    const auto* bytes = reinterpret_cast<const uint8_t*>(chunk);
    auto written      = acc.write(bytes + offset, sizeof(chunk) - offset);
    if (!written.has_value()) {
        printError("I2S write", written.error());
        audio_ready = false;
        return;
    }
    // Keep the unwritten suffix for the next iteration.
    offset += *written;
}

// ---------------------------------------------------------------------------
void loop()
{
    if (!audio_ready) {
        lhal::v2::runtime::delayMs(1000);
        return;
    }
    i2sAudioLoop();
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
#endif
