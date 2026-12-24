# LovyanHAL (v2)

Zero-dependency portable C++17 Hardware Abstraction Layer (GPIO / I2C / SPI / UART / I2S / PDM / Remote) with a fixed C-ABI (`src/lhal_if/v2/`) for safe cross-library bus sharing.

> **Status**: `2.0.0-dev` (active v2 development branch; legacy v0 is preserved at tag `archive/v0`).

## Directory Layout

- `src/LovyanHAL_v2.hpp`, `src/LovyanHAL_v2_remote.hpp` — Version-pinned v2 public entry headers
- `src/LovyanHAL.hpp`, `src/LovyanHAL_remote.hpp` — Default entry headers (currently forward to v2)
- `src/lhal_if/v2/` — Fixed C-ABI (`common.h`, `bus/i2c.h`, `image/{pixel_format_ids,pixel_format,view,display,display_source}.h`) and header-only C++ convenience wrappers (`bus/i2c.hpp`, `image/display.hpp`)
- `src/lhal/v2/` — Core public headers in `namespace lhal::v2` / `lhal::v2::variants` (the 8 `.inl` files remaining under `src/lhal/v2/` are header-included inline/macro bodies, not TU-only sources)
- `src/lovyan_hal/v2/` — Implementation translation units (`core.cpp`, `peripherals.cpp`, `bytecode.cpp`, `remote.cpp`)
- `impl/lhal/v2/` — Internal `.inl` implementation bodies (kept outside `src/` so Arduino include scanning does not expose internal implementation files)

## Supported Build Systems & Packaging Notes

- **Supported**: Arduino IDE / `arduino-cli` (`esp32` core), PlatformIO (`arduino` / `espidf`), and ESP-IDF component (`idf.py`). Standalone non-IDF host CMake (`add_subdirectory` / `find_package`) is not supported.
  - **C++17 required**: C++ entry headers require C++17 (`__cplusplus >= 201703L`). On Arduino-ESP32 2.x the default is `gnu++11`; in PlatformIO (e.g. `espressif32@6.x`) add `build_flags = -std=gnu++17` and `build_unflags = -std=gnu++11`. Arduino-ESP32 3.x already defaults to C++17 or later, also in Arduino IDE. Arduino IDE with core 2.x is not supported.
  - **ESP-IDF target floor**: `idf >= 5.0` for standard ESP32 family targets; `esp32h4` requires ESP-IDF `>= 6.0` (rejected at compile time on older IDF).
- **Keep `src/` and `impl/` together**: The translation units under `src/lovyan_hal/v2/` include implementation bodies from `impl/lhal/v2/` via relative paths. Do not vendor `src/` alone without `impl/`.
- **Public API Guarantee**: Only the documented types/functions under `lhal::v2` (and `lovyan::hal` / `lovyan::variants` aliases), the C-ABI under `src/lhal_if/v2/`, and the `LHAL_CONFIG_*` input macros are part of the public contract. Symbols under any `detail` namespace and internal variant-selection macros (`_macro/offer_*.inl`, winner-selection macros) are internal and subject to change without notice.
- **C-ABI (`src/lhal_if/v2/`) Rules**:
  - Each `*_ABI_ID` value is permanently bound to the exact byte sequence of its header once distributed; any byte-level change to an existing header requires bumping to an unused ID (`0x02000002u` or later). Introduce new `query_ext()` extensions or additional format accessors in separate headers rather than modifying already-distributed headers.
  - `src/lhal_if/v2/image/display.h` is a **borrowed-handle contract** for pure-C drawing consumers: it intentionally omits a generic pure-C `acquire`/`close` (panel wiring and initialization vary widely). The board/application side owns the concrete display provider and its lifetime, and passes the borrowed `lhal_if_v2_display_handle_t` to C consumers.
- **ESP-IDF `i2c_master` Stack Note**: On ESP-IDF 5.x, the `i2c_master` driver (`driver/i2c_master.h`) NACK path (including IDF error logging) consumes ~4.4 KB of stack, exceeding the default `app_main` stack (3584 B). Set `CONFIG_ESP_MAIN_TASK_STACK_SIZE >= 6144` or invoke I2C from a task with at least 6 KB stack.

## Minimal Example

```cpp
#include <LovyanHAL.hpp>

void setup() {
    auto& hal = lovyan::hal::Lovyan_Hal;
    (void)hal.begin();
    auto cfg = lovyan::hal::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    auto bus = hal.I2C.acquire(cfg);
}

void loop() {}
```

## Drawing Without a Full-Size Buffer

`lhal::v2::display::writeRect()` writes one rectangle with pixels pulled from a `data::Source`. It works on every display handle; local hardware SPI panels (`PortableSpiDisplay`, `EspLcdSpiDisplay`) send it as one window from two small staging buffers, other displays (software and remote SPI, other `esp_lcd` panels, framebuffers) receive it in bands of about 4 KB.

```cpp
// `src` implements data::Source (peek / advance) and supplies packed rows in
// the display's native format, in spans of any length.
auto status = lhal::v2::display::writeRect(display.handle(), 0, 0, 320, 240,
                                           lhal_if_v2_pixel_format_rgb565_be(), src);
```

The call is synchronous. It returns `END_OF_STREAM` without drawing when the Source had already ended, and `BUFFER_UNDERFLOW` when the pixels run out inside the rectangle, so a Source fed by another task has to wait inside `peek()`. Pure-C callers query `LHAL_IF_V2_DISPLAY_EXT_SOURCE` (`image/display_source.h`) and fall back to `write_rect()` when it is NULL.

Larger staging buffers draw faster and leave more CPU time, at the cost of memory while the call runs: `SpiPanelConfig::setTempAllocMaxBytes()` sets the size of one buffer (4096 bytes by default), and up to two are in use at a time. On an ESP32 filling a 320x240 RGB565 panel over 40 MHz SPI, going from 4096 to 8192 brought `EspLcdSpiDisplay` from 33.0 to 32.0 ms per frame and `PortableSpiDisplay` from 32.0 to 31.6 ms; the wire alone takes 30.7 ms.

When another task produces the pixels, put a `data::WaitingFIFO` (`lhal/v2/hal/data/waiting_fifo.hpp`) between the two. Both ends wait for each other, up to a limit without progress.

```cpp
lhal::v2::data::WaitingFIFO fifo{buf, sizeof(buf), /*timeout_ms=*/1000};

// Producer task
{
    auto out = fifo.writer();
    bool ok  = true;
    while (ok && decodeNext(pixels, len)) ok = out.write(pixels, len).has_value();
    if (ok) out.close();  // the stream ends here; after a failure, just leave
}

// Drawing task. Make the reader once, outside the frame loop.
{
    auto in = fifo.reader();
    lhal_if_v2_status_t status;
    while ((status = lhal::v2::display::writeRect(handle, 0, 0, 320, 240, fmt, in)) == LHAL_IF_V2_OK) {}
    // END_OF_STREAM: every frame was drawn.
}  // Destroying the reader also wakes the producer.
```

If the length is known, pass it as the fourth constructor argument (`total`, in bytes) and the stream ends by itself after that many bytes. A producer that leaves with neither `close()` nor `total` bytes written makes the drawing side fail with `BUFFER_UNDERFLOW`.

`PortableSpiDisplay` keeps the SPI bus while it waits for pixels inside a frame. The producer must not read from a device on the same bus, such as an SD card; read one strip at a time and draw it with the plain `writeRect()` instead.

## License

MIT License — see [LICENSE](LICENSE).
