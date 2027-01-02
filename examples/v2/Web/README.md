# LovyanHAL v2 Web (Emscripten) Example

Runs a LovyanHAL v2 display + touch scene in a web browser (WebAssembly) without modifying the library.

## Structure

- `demo.hpp` — portable update and strip-rendering logic using only `DisplayHandle`, `StripSession`, and `TouchPanelHandle` (no Web/Emscripten headers; reusable on hardware targets).
- `main.cpp` — WebAssembly host adapter owning the RGB565 (BE) framebuffer, `FramebufferDisplay`, and a single-point `input::TouchDevice` that latches tap (press+release between frames) so the pressed state is delivered for at least one frame.
- `index.html`, `app.js` — zero-dependency browser page that blits the RGB565 (BE) framebuffer to a `<canvas>` (recreating the typed-array view every frame so `ALLOW_MEMORY_GROWTH` never uses a detached buffer) and maps pointer coordinates across arbitrary non-integer scaling.
- `check.js` — headless Node.js pixel and coordinate verification script.

## Build, check, and serve

Requires Emscripten (`emcc`) and Node.js (`node`); `make serve` also needs Python 3:

```bash
make                  # builds build/app.wasm (default 320x240) and copies page assets
make check            # runs headless pixel + touch + coordinate checks in Node.js (screen >= 160x200)
make serve            # serves build/ at http://localhost:8000/ (override with PORT=...)
```

To change the logical screen size:

```bash
make clean && make SCREEN_W=240 SCREEN_H=240
```

## Runtime constraints on WebAssembly

- **Do not block inside `app_frame()`**: `requestAnimationFrame` runs on the browser main thread, so sleeping or spinning (`delayMs`, blocking waits) freezes rendering and input.
- **No threads**: this build targets single-threaded standalone WebAssembly (`-sSTANDALONE_WASM=1`, without `-pthread`).
- **`lhal::v2::runtime::Task::start()`**: Emscripten selects the POSIX runtime variant (`StdThreadTask`), which constructs `std::thread`. In this standalone build (`emcc 4.0.22`, default exception handling without `-pthread`), `__cpp_exceptions` is defined while exception catching is disabled, so calling `runtime::Task::start()` throws inside `std::thread` and traps immediately with `RuntimeError: unreachable` instead of returning an error `result_t`. Do not start `runtime::Task` in this configuration.
