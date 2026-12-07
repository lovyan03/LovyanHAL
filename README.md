# LovyanHAL (v2)

Portable C++17 Hardware Abstraction Layer (GPIO / I2C / SPI / UART / I2S / PDM / Remote) with a frozen C-ABI (`src/lhal_if/v2/`) for safe cross-library bus sharing.

> **Status**: `2.0.0-dev` (active v2 development branch; legacy v0 is preserved at tag `archive/v0`).

## Directory Layout

- `src/LovyanHAL.hpp`, `src/LovyanHAL_remote.hpp` — Public entry headers
- `src/lhal_if/v2/` — Frozen C-ABI (`common.h`, `i2c.h`) and header-only C++ convenience wrapper (`i2c.hpp`)
- `src/lhal/` — Core public headers in `namespace lhal::v2` / `lhal::variants`
- `src/lovyan_hal/` — Implementation translation units (`LovyanHAL_v2*.cpp`)
- `impl/lhal/` — Internal `.inl` implementation bodies (kept outside `src/` so Arduino include scanning does not expose internal implementation files)

## Minimal Example

```cpp
#include <LovyanHAL.hpp>

void setup() {
    auto& hal = lovyan::hal::Lovyan_Hal;
    (void)hal.begin();
    auto cfg = lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    auto bus = hal.I2C.acquire(cfg);
}

void loop() {}
```

## License

MIT License — see [LICENSE](LICENSE).
