# LovyanHAL v2 SDL3 Media Example

Runs a display, touch, speaker output, and optional microphone input demo on a desktop host using `Sdl3Board`, driven strictly through the portable `lhal::v2::boards::BoardDevices&` interface.

## Structure

- `app.hpp` — portable media app taking only `BoardDevices&` (no SDL3 or MCU headers; the same `runMediaApp()` function can run on embedded boards such as `AutoBoard`).
- `main.cpp` — PC host adapter owning `Sdl3Board` and handling `--headless` / `--frames <N>` command-line options.
- `Makefile` — builds against system SDL3 via `pkg-config sdl3` with strict C++17 warnings (`-Werror`).

## Prerequisites

- SDL3 development files discoverable by `pkg-config sdl3`.

## Build, check, and run

```bash
make                  # builds build/sdl3_media_demo
make check            # runs 5 hidden frames using dummy video/audio drivers (no speaker sound)
make run              # opens the interactive window (click/drag C5-C6 pitch zones, live mic meter)
make clean            # removes build/
```

## Notes

- Output gain is set to `-18 dB` via `EXT_GAIN` when supported.
- Microphone capture is visualized only (no loopback to the speaker) and degrades gracefully to playback-only mode if no input device is available.
- Reusing `runMediaApp()` from `app.hpp` on another board requires a `>= 320x240` RGB565 (big-endian) display, `S16_LE` audio support, and a standard library with C++17 `<thread>`.
