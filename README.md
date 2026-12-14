# LovyanHAL (v2)

Zero-dependency portable C++17 Hardware Abstraction Layer (GPIO / I2C / SPI / UART / I2S / PDM / Remote) with a frozen C-ABI (`src/lhal_if/v2/`) for safe cross-library bus sharing.

> **Status**: `2.0.0-dev` (active v2 development branch; legacy v0 is preserved at tag `archive/v0`).

## Directory Layout

- `src/LovyanHAL_v2.hpp`, `src/LovyanHAL_v2_remote.hpp` — Version-pinned v2 public entry headers
- `src/LovyanHAL.hpp`, `src/LovyanHAL_remote.hpp` — Default entry headers (currently forward to v2)
- `src/lhal_if/v2/` — Frozen C-ABI (`common.h`, `bus/i2c.h`, `image/{pixel_format_ids,pixel_format,view,display}.h`) and header-only C++ convenience wrappers (`bus/i2c.hpp`, `image/display.hpp`)
- `src/lhal/v2/` — Core public headers in `namespace lhal::v2` / `lhal::v2::variants` (the 8 `.inl` files remaining under `src/lhal/v2/` are header-included inline/macro bodies, not TU-only sources)
- `src/lovyan_hal/v2/` — Implementation translation units (`core.cpp`, `peripherals.cpp`, `bytecode.cpp`, `remote.cpp`)
- `impl/lhal/v2/` — Internal `.inl` implementation bodies (kept outside `src/` so Arduino include scanning does not expose internal implementation files)

## Supported Build Systems & Packaging Notes

- **Supported**: Arduino IDE / `arduino-cli` (`esp32` core), PlatformIO (`arduino` / `espidf`), and ESP-IDF component (`idf.py`). Standalone non-IDF host CMake (`add_subdirectory` / `find_package`) is not supported.
  - **C++17 required**: C++ entry headers require C++17 (`__cplusplus >= 201703L`). On Arduino-ESP32 2.x (e.g. PlatformIO `espressif32@6.x`, which defaults to `gnu++11`), add `build_flags = -std=gnu++17` and `build_unflags = -std=gnu++11` (Arduino-ESP32 3.x and Arduino IDE already default to C++17).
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

## License

MIT License — see [LICENSE](LICENSE).
