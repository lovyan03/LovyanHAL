# LovyanHAL for coding agents

This file is for an agent **building an application or driver on top of LovyanHAL v2**.
For build requirements, packaging rules, C-ABI guarantees, and platform-specific pitfalls,
read [README.md](README.md) first (it is the source of truth for those rules).

LovyanHAL is a zero-dependency C++17 Hardware Abstraction Layer (GPIO / I2C / SPI / UART /
I2S / PDM / Display / Touch / Remote) with a fixed C-ABI (`src/lhal_if/v2/`) for safe
cross-library bus and device sharing.

## What LovyanHAL does NOT do

Do not look for these in this repository; handle them in your application or another library.

- **No 2D/3D software renderer, font engine, image decoder, or UI framework.**
  LovyanHAL provides display transport (`DisplayHandle`, `StripSession`, `writeRect(Source)`),
  hardware 2D blitters (`BlitterHandle`), and touch input (`TouchPanelHandle`). Drawing pixels,
  fonts, and layout belong to your renderer or application.
- **No application frame loop, networking stack, or filesystem.**
  Wi-Fi, HTTP, SNTP, NVS, and FAT/LittleFS come from the target SDK.
- **No automatic global initialization.**
  Call `lhal::v2::Lovyan_Hal.begin()` before acquiring buses or pins; acquisitions before
  `begin()` fail. For boards, parameterless `board.begin()` starts the default local `Hal`
  if not yet connected, while `board.begin(hal)` and candidate boards' static `probe(hal)`
  borrow an already-connected local `Hal` and reject unbound, ending, or external bindings
  before I/O.
- **No standalone non-IDF host CMake build.**
  Supported build systems and C++17 requirements are in [README.md](README.md#supported-build-systems--packaging-notes).

## Start from an example

Look at `examples/v2/` before writing boilerplate from scratch:

- `examples/v2/HowToUse/` — minimal single-peripheral starters (`.ino`, Arduino and ESP-IDF compatible).
- `examples/v2/Advanced/` — `ScopedAccess`, backend selection, bus registry, framed SPI, dynamic bytecode.
- `examples/v2/Remote/` — POSIX host clients and ESP32 device servers.

> **Packaging note**: `idf_component.yml` excludes `examples/**` from ESP-IDF Component Registry
> packages. If you are working from an installed IDF component without `examples/`, refer to
> the matching version/branch of `https://github.com/lovyan03/LovyanHAL`.

## Where to read

| To do this | Read |
|---|---|
| Acquire GPIO / I2C / SPI / UART / I2S / PDM | `src/LovyanHAL.hpp`, `examples/v2/HowToUse/` |
| Auto-detect a supported board (display + touch) | `src/lhal/v2/boards/m5stack/candidates.hpp` (`m5stack::AutoBoard`), `src/lhal/v2/boards/auto_detect.hpp`, `examples/v2/HowToUse/BoardAutoDetect/` |
| Control the brightness of a display (backlight by GPIO, PWM or PMIC, or an OLED) | `DisplayHandle::extPower()` after display init (outside `begin_access()`/`end_access()`, from the drawing task); `BrightnessHandle` in `src/lhal/v2/hal/display/brightness.hpp` for board/driver wiring and pre-init/failure cleanup |
| Drive an SPI or `esp_lcd` display | `src/lhal_if/v2/image/display.hpp`, `examples/v2/HowToUse/Display/` |
| Drive a CO5300 QSPI AMOLED, or a panel that needs aligned windows | `src/lhal/v2/drivers/display/co5300.hpp`, `src/lhal/v2/hal/display/aligned_framebuffer.hpp` |
| Preview on a PC window with mouse input as touch (SDL3) | `src/lhal/v2/variants/frameworks/posix/hal/display/sdl3_display.hpp` |
| Stream strips or draw without a full framebuffer | [README.md](README.md#drawing-without-a-full-size-buffer), `src/lhal/v2/hal/display/strip_session.hpp`, `src/lhal/v2/hal/display/strip_ring.hpp`, `src/lhal/v2/hal/data/waiting_fifo.hpp` |
| Use a hardware 2D blitter (e.g. ESP32-P4 PPA) | `src/lhal_if/v2/image/blitter.h`, `src/lhal_if/v2/image/blitter.hpp` |
| Convert pixel rows between formats (or add a custom format) | `src/lhal/v2/hal/display/pixel_convert.hpp`, `LHAL_IF_V2_PIXEL_FMT_EXT_CONVERT` in `src/lhal_if/v2/image/pixel_format.h` |
| Draw with alpha, opacity or a color key (`BlitterHandle::compose()`) | `CpuBlitter::handleWithCompose()` in `src/lhal/v2/hal/display/blitter.hpp`, contract `LHAL_IF_V2_BLITTER_EXT_COMPOSE` in `src/lhal_if/v2/image/blitter.h` |
| Scroll or move an overlapping area inside a framebuffer | `src/lhal/v2/hal/display/copy_rect.hpp` |
| Read touch input and apply axis transforms | `src/lhal_if/v2/input/touch.h`, `src/lhal_if/v2/input/touch.hpp`, `src/lhal_if/v2/input/touch_transform.h` |
| Find or add a driver for a display or touch IC | `src/lhal/v2/drivers/README.md` |
| Share buses/displays/touch across libraries via C-ABI | `src/lhal_if/v2/common.h`, `src/lhal_if/v2/bus/i2c.h`, `src/lhal_if/v2/image/display.h`, `src/lhal_if/v2/input/touch.h` |
| Control remote devices over serial or TCP | `src/LovyanHAL_remote.hpp`, `examples/v2/Remote/` |
| Inspect or configure the temporary DMA memory pool | `src/lhal/v2/hal/memory/allocator.hpp`, `src/lhal/lhal_config.hpp` |
| Override compile-time behavior knobs (`LHAL_CONFIG_*`) | `src/lhal/lhal_config.hpp` |

## Key rules and pitfalls

- **Read the platform pitfalls in [README.md](README.md#supported-build-systems--packaging-notes) before writing ESP-IDF code**,
  especially the `i2c_master` stack requirement (~4.4 KB on NACK paths; default `app_main`
  stack of 3584 B overflows) and the C-ABI borrowed-handle ownership model.
- **Read [README.md](README.md#drawing-without-a-full-size-buffer) before combining SPI LCD streaming with other SPI devices**:
  `PortableSpiDisplay::writeRect(Source)` holds the SPI bus while waiting for pixels, so the
  producer must not read from an SD card on the same SPI bus.
- **Public surface only**: depend only on `lhal::v2` (and `lovyan::hal` / `lovyan::variants`
  aliases), `src/lhal_if/v2/`, and `LHAL_CONFIG_*` macros. Never depend on `detail` namespaces
  or `_macro/offer_*.inl` internals.
- **Release what you acquire**: close buses with `close()` when they are only needed for
  bring-up (see `examples/v2/HowToUse/I2SAudio/`), and scope `ScopedAccess` / accessors tightly
  so other peripherals on a shared bus are not starved.
- **Check `AutoBoard::begin()` vs individual board `begin()`**: `AutoBoard::begin()` returns
  `AutoDetectStatus` (`Ok`, `NotFound`, `Ambiguous`, `Indeterminate`, `InitFailed`,
  `NotConnected`, or `UnsupportedBinding`; `NotRun` before `begin()` / after `end()`), while
  concrete boards (e.g. `Core2::begin()`) return `lhal::v2::result_t<void>` matching other
  LovyanHAL APIs. Parameterless `begin()` ensures the default local `Hal` is connected;
  `begin(hal)` borrows an already-connected local `Hal` without calling `hal.begin()`.
  `AutoBoard` pins the detected type to the first local `Hal` instance (`UnsupportedBinding`
  covers both external bindings and switching to a different `Hal`; inspect `lastError()`
  for details). `end()` never calls `hal.end()`. Inspect `lastError()` on failure, and even
  on success check `panelState()`, `touchPanelState()`, and handle `valid()` because display and touch
  initialize independently (see `src/lhal/v2/boards/auto_detect.hpp`).
- **Share a board's internal I2C bus with ESP-IDF drivers** (camera SCCB, codecs): create it with
  `i2c_new_master_bus()` and `trans_queue_depth = 0`, keep the handle in an `i2c::NativeMasterBus`
  variable, and lend it before `begin()` with `I2C.acquire(cfg, native::borrowed(variable))`, where
  `cfg` names the board's SDA / SCL pins. Board probing and `begin()` then use that bus and never
  close it. Keep it open while the board is in use, and do not let a driver use it from another
  task during HAL calls that access it (probing, `begin()`, touch, backlight, `end()`): after a
  timeout or bus error the HAL resets the bus, which would break the other transfer.
- **Touch `read()` buffer contract**: `TouchPanelHandle::read()` requires `capacity >= info.max_points`
  (smaller buffers return `LHAL_IF_V2_BUFFER_OVERFLOW` before I/O). Check `getInfo()` once and
  use `TouchPanelHandle::read(points, frame)` with `firstTouchContact(points, frame.count)` for
  single-touch apps (see `src/lhal_if/v2/input/touch.hpp`).
- **ESP32-P4 `esp_lcd` component `REQUIRES`**: in ESP-IDF on ESP32-P4, `CMakeLists.txt`
  automatically adds `esp_lcd` (and PPA/MM helpers when present) to public `REQUIRES`, which
  makes `SpiDisplay` default to `EspLcdSpiDisplay` unless `LHAL_CONFIG_DISPLAY_ESP_LCD=0`
  (see `src/lhal/v2/hal/display/display.hpp` and `CMakeLists.txt`).

## Check your work

- **Build first, then distinguish build-only from hardware-verified.**
  If no target board is attached, stop after verifying the build and explicitly state that the
  firmware was built and not run on hardware.
- **Check boot and memory logs on the first hardware run.**
  Verify that initialization completed cleanly and check internal RAM, internal DMA RAM,
  PSRAM, and temp-pool status printed at startup (see `Display`, `BoardAutoDetect`, and
  `I2SAudio` under `examples/v2/HowToUse/`; printed only on `ESP_PLATFORM` after successful
  initialization when `INFO` logging is enabled).
- **Do not treat host compilation as hardware proof** for bus timing, DMA placement, stack
  depth, or peripheral sharing.
