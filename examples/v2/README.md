# examples/v2 — LovyanHAL v2 examples

Examples are organized into seven directories by scope:

- **[`HowToUse/`](HowToUse/)** — minimal starter sketches (Arduino IDE / ESP-IDF compatible `.ino`), one basic flow per peripheral.
- **[`Advanced/`](Advanced/)** — multi-pattern and advanced API sketches (`ScopedAccess`, backend selection, bus registry, framed SPI, UART echo, dynamic `BytecodeEncoder` scripts).
- **[`PicoSdk/`](PicoSdk/)** — standalone Raspberry Pi Pico SDK (CMake) demos (`BoardDemo` and `DualCoreStrips` for Waveshare RP2350-Touch-LCD-2 and Pimoroni PicoSystem).
- **[`SDL3/`](SDL3/)** — PC host SDL3 media demo running portable `BoardDevices&` display + touch + audio output + optional mic input code on `Sdl3Board` (`make`, `make check`, `make run`).
- **[`Web/`](Web/)** — browser WebAssembly (Emscripten) display + touch demo using `DisplayHandle`, `StripSession`, `FramebufferDisplay`, and `TouchPanelHandle` (`make`, `make check`, `make serve`).
- **[`Remote/`](Remote/)** — PC host clients (`RemoteClient`, `RemoteI2S`), device-side firmware (`RemoteServer`, `RemoteServerTCP`), and protocol test harness (`RemoteTest`).
- **[`Test/`](Test/)** — CI build-verification fixture (not a runnable user example).

For API contracts, start at the [specification map](https://github.com/m5stack/M5HAL/blob/v2/spec/README.md) (written for M5HAL, which ships this same core).

## HowToUse (minimal starters)

| Example | Required hardware / wiring | Expected result |
|---|---|---|
| [GPIO](HowToUse/GPIO/) | ESP32 (OUT=32, IN=39) or ESP32-S3 (OUT=2, IN=0) | Toggles an output pin and logs input pin state |
| [I2C](HowToUse/I2C/) | I2C device; ESP32 SDA=21, SCL=22 or ESP32-S3 SDA=8, SCL=9 | Scans the bus and reads register `0x00` from the first responder |
| [SPI](HowToUse/SPI/) | ESP32 SCLK=18, MOSI=23, MISO=19, D/C=27, CS=14; ESP32-S3 12/11/13/9/10 | Sends a plain write and a command+data transfer |
| [UART](HowToUse/UART/) | ESP32; jumper TX=17 to RX=16 | Writes a line and reads loopback bytes |
| [I2SAudio](HowToUse/I2SAudio/) | M5Stack Core2 V1.1 / CoreS3 speaker (no sound confirmed on CoreS3 yet) | Plays a 440 Hz sine wave |
| [Bytecode](HowToUse/Bytecode/) | ESP32 / ESP32-S3 (no external wiring) | Runs a `constexpr` ROM script (`cx::makeScript`) with `BytecodeRunner::run()` |
| [Display](HowToUse/Display/) | ESP32 SPI LCD (SCLK=18, MOSI=23, MISO=19, CS=14, D/C=27, RST=33, BL=32) | Sets up `SpiDisplay` on a shared SPI bus (`esp_lcd` when its headers are available, portable SPI otherwise) and draws via `DisplayHandle` |
| [BoardAutoDetect](HowToUse/BoardAutoDetect/) | M5Stack Core (BASIC / GRAY / GO / FIRE), Core2 or Tough (ESP32), CoreS3 or StopWatch (ESP32-S3), or CoreP4X (ESP32-P4) | Auto-detects the board via `AutoBoard<m5stack::Candidates>`, fills the screen, and logs touch coordinates |

## Advanced (multi-pattern & advanced APIs)

| Example | Topic |
|---|---|
| [I2CScopedAccess](Advanced/I2CScopedAccess/) | Burst reads, `ScopedAccess`, and write-wait-read transactions |
| [I2CBackendSelect](Advanced/I2CBackendSelect/) | Portable, logical, borrowed, and direct I2C provider selection |
| [I2CRegistry](Advanced/I2CRegistry/) | Shared-bus identity and intent-driven HW allocation |
| [SPIFramed](Advanced/SPIFramed/) | Framed transfers, dummy clocks, `ScopedAccess`, and ILI9342C color-bar demo |
| [UARTEcho](Advanced/UARTEcho/) | External UART peer echo with byte counter |
| [BytecodeAsync](Advanced/BytecodeAsync/) | Dynamic `BytecodeEncoder` for GPIO / I2C / SPI on M5Stack Core BASIC |

## Remote (host clients & device servers)

| Example | Role |
|---|---|
| [RemoteClient](Remote/RemoteClient/) | POSIX host connecting to `RemoteServer` over serial (I2C scan + GPIO read) |
| [RemoteI2S](Remote/RemoteI2S/) | POSIX host streaming I2S audio to `RemoteServer` / `RemoteServerTCP` |
| [RemoteServer](Remote/RemoteServer/) | ESP32 device firmware exposing buses/GPIO over UART or USB-Serial-JTAG |
| [RemoteServerTCP](Remote/RemoteServerTCP/) | ESP32 device firmware exposing buses/GPIO over WiFi/TCP |
| [RemoteTest](Remote/RemoteTest/) | Automated protocol verification harness (not a user starter) |
