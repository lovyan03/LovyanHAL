# examples/v2/HowToUse — minimal v2 starter sketches

Each sketch here demonstrates one minimal end-to-end flow (acquire → configure → one operation).
For multi-pattern and advanced usage, see [`../Advanced/`](../Advanced/); for remote host/device examples, see [`../Remote/`](../Remote/); for the full index, see [`../README.md`](../README.md).

| Example | Required hardware / wiring | Expected result |
|---|---|---|
| [GPIO](GPIO/) | ESP32 (OUT=32, IN=39) or ESP32-S3 (OUT=2, IN=0) | Toggles an output pin and logs input pin state |
| [I2C](I2C/) | I2C device; ESP32 SDA=21, SCL=22 or ESP32-S3 SDA=8, SCL=9 | Scans the bus and reads register `0x00` from the first responder |
| [SPI](SPI/) | ESP32 SCLK=18, MOSI=23, MISO=19, D/C=27, CS=14; ESP32-S3 12/11/13/9/10 | Sends a plain write and a command+data transfer |
| [UART](UART/) | ESP32; jumper TX=17 to RX=16 | Writes a line and reads loopback bytes |
| [I2SAudio](I2SAudio/) | M5Stack Core2 V1.1 / CoreS3 speaker (no sound confirmed on CoreS3 yet) | Plays a 440 Hz sine wave |
| [Bytecode](Bytecode/) | ESP32 / ESP32-S3 (no external wiring) | Runs a `constexpr` ROM script (`cx::makeScript`) directly from flash |
| [Display](Display/) | ESP32 SPI LCD (SCLK=18, MOSI=23, MISO=19, CS=14, D/C=27, RST=33, BL=32) | Sets up `SpiDisplay` on a shared SPI bus (`esp_lcd` when its headers are available, portable SPI otherwise) and draws color bars + animated tile via `DisplayHandle` |
| [BoardAutoDetect](BoardAutoDetect/) | M5Stack Core (BASIC / GRAY / GO / FIRE), Core2 or Tough (ESP32), CoreS3 or StopWatch (ESP32-S3), or CoreP4X (ESP32-P4) | Auto-detects the board via `AutoBoard<m5stack::Candidates>`, fills the screen, and logs touch coordinates |

For API contracts, start at the [specification map](https://github.com/m5stack/M5HAL/blob/v2/spec/README.md) (written for M5HAL, which ships this same core).
