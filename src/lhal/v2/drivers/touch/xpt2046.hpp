// SPDX-License-Identifier: MIT
//
// Supported: XPT2046 (host tests only).
//
// Chip- and board-independent resistive touch driver for XPT2046 over SPI.
// Single-point, pressure-gated (Z1/Z2), 3-sample median (discarding the first
// conversion), with post-sample press re-check and integer edge calibration.
#ifndef LHAL_V2_DRIVERS_TOUCH_XPT2046_HPP_
#define LHAL_V2_DRIVERS_TOUCH_XPT2046_HPP_

#include "../../hal/input/touch.hpp"
#include "../../hal/data.hpp"
#include "../../hal/spi/spi.hpp"
#include "../../hal/types.hpp"

#include <algorithm>
#include <cstdint>

namespace lhal::v2::drivers::touch {

/// Configuration for `Xpt2046Touch`.
/// `raw_left`/`raw_right` and `raw_top`/`raw_bottom` may be in ascending or
/// descending order; `swap_xy` swaps raw X and Y before mapping.
/// The SPI bus and `gpio_ctx` must outlive the open panel.
struct Xpt2046Config {
    types::gpio_number_t pin_cs = -1;
    uint32_t freq_hz            = 2000000u;  // XPT2046 max 2.5 MHz
    int32_t width               = 240;
    int32_t height              = 320;
    int32_t raw_left            = 3700;
    int32_t raw_right           = 200;
    int32_t raw_top             = 200;
    int32_t raw_bottom          = 3700;
    bool swap_xy                = false;
    int32_t pressure_min        = 300;  // Minimum z1 + (4095 - z2) when pressed
    /// Optional PENIRQ callback returning true while pressed (active-low pin).
    /// When provided and false, SPI traffic is skipped.
    bool (*read_irq_active)(void*) noexcept = nullptr;
    void* gpio_ctx                          = nullptr;
};

class Xpt2046Touch final : public input::TouchDevice<Xpt2046Touch, 1> {
public:
    static constexpr uint32_t kMaxFreqHz = 2500000u;
    // Control bytes: Start=1, 12-bit, differential, power down with PENIRQ enabled.
    static constexpr uint8_t kCmdX  = 0xD0u;
    static constexpr uint8_t kCmdY  = 0x90u;
    static constexpr uint8_t kCmdZ1 = 0xB0u;
    static constexpr uint8_t kCmdZ2 = 0xC0u;

    lhal_if_v2_status_t begin(spi::BusHandle bus, const Xpt2046Config& cfg = {}) noexcept
    {
        if (!bus.valid() || cfg.freq_hz == 0u || cfg.freq_hz > kMaxFreqHz || cfg.width <= 0 || cfg.height <= 0 ||
            cfg.raw_left == cfg.raw_right || cfg.raw_top == cfg.raw_bottom || cfg.pressure_min <= 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        _bus        = bus;
        _cfg        = cfg;
        _access_cfg = spi::MasterAccessConfig{}.setPinCs(cfg.pin_cs).setFreq(cfg.freq_hz).setSpiMode(spi::Mode::Mode0);

        // Initial conversion powers down ADC and enables PENIRQ.
        {
            spi::MasterAccessor dev{_bus, _access_cfg};
            bus::ScopedAccess scoped{dev};
            if (!scoped.has_value()) {
                return normalizeBusStatus(static_cast<lhal_if_v2_status_t>(scoped.error()));
            }
            uint16_t dummy = 0u;
            auto st        = convert(dev, kCmdX, dummy);
            auto fin       = scoped.finish();
            if (st != LHAL_IF_V2_OK) return st;
            if (!fin.has_value()) return normalizeBusStatus(static_cast<lhal_if_v2_status_t>(fin.error()));
        }

        _observed        = false;
        _last_had_active = false;
        _active          = true;
        return TouchDevice::begin({0, cfg.width - 1, 0, cfg.height - 1, 0u, 1u, 1u, 1u, 0u}, {});
    }

    void end() noexcept
    {
        _active = false;
        _bus    = spi::BusHandle{};
        TouchDevice::end();
    }

    /// Read a raw 12-bit median sample (before calibration) for caller-side calibration.
    lhal_if_v2_status_t readRawPoint(int32_t& raw_x, int32_t& raw_y, bool& pressed) noexcept
    {
        pressed = false;
        if (!_active) {
            return LHAL_IF_V2_CLOSED;
        }
        if (_cfg.read_irq_active != nullptr && !_cfg.read_irq_active(_cfg.gpio_ctx)) {
            return LHAL_IF_V2_OK;
        }
        return sampleRaw(raw_x, raw_y, pressed);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        if (_cfg.read_irq_active != nullptr && !_cfg.read_irq_active(_cfg.gpio_ctx)) {
            if (_observed && !_last_had_active) {
                return LHAL_IF_V2_WOULD_BLOCK;
            }
            count            = 0u;
            _last_had_active = false;
            _observed        = true;
            return LHAL_IF_V2_OK;
        }

        int32_t rx    = 0;
        int32_t ry    = 0;
        bool pressed  = false;
        const auto st = sampleRaw(rx, ry, pressed);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        if (pressed && capacity >= 1u) {
            const int32_t ax   = _cfg.swap_xy ? ry : rx;
            const int32_t ay   = _cfg.swap_xy ? rx : ry;
            points[0].x        = mapAxis(ax, _cfg.raw_left, _cfg.raw_right, _cfg.width - 1);
            points[0].y        = mapAxis(ay, _cfg.raw_top, _cfg.raw_bottom, _cfg.height - 1);
            points[0].id       = 0u;
            points[0].size     = 1u;
            points[0].pressure = 1u;
            points[0].flags    = 0u;
            count              = 1u;
            _last_had_active   = true;
        } else {
            count            = 0u;
            _last_had_active = false;
        }
        _observed = true;
        return LHAL_IF_V2_OK;
    }

private:
    static int32_t median3(int32_t a, int32_t b, int32_t c) noexcept
    {
        return std::max(std::min(a, b), std::min(std::max(a, b), c));
    }

    static int32_t mapAxis(int32_t raw, int32_t raw_start, int32_t raw_end, int32_t span) noexcept
    {
        if (span <= 0) {
            return 0;
        }
        int64_t num = (static_cast<int64_t>(raw) - raw_start) * static_cast<int64_t>(span);
        int64_t den = static_cast<int64_t>(raw_end) - raw_start;
        if (den < 0) {
            num = -num;
            den = -den;
        }
        if (num <= 0) {
            return 0;
        }
        const int64_t max_num = den * static_cast<int64_t>(span);
        if (num >= max_num) {
            return span;
        }
        return static_cast<int32_t>((num + (den / 2)) / den);
    }

    static lhal_if_v2_status_t convert(spi::MasterAccessor& dev, uint8_t cmd, uint16_t& out) noexcept
    {
        // The result is in rx[1] and rx[2]. The fourth byte is discarded: full-duplex
        // DMA on ESP32 may overwrite the last received byte with 0x00.
        const uint8_t tx[4] = {cmd, 0x00u, 0x00u, 0x00u};
        uint8_t rx[4]{};
        auto res =
            dev.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
        if (!res.has_value()) {
            return normalizeBusStatus(static_cast<lhal_if_v2_status_t>(res.error()));
        }
        out = static_cast<uint16_t>((((static_cast<uint32_t>(rx[1]) << 8u) | rx[2]) >> 3u) & 0x0FFFu);
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t checkPressed(spi::MasterAccessor& dev, bool& pressed) const noexcept
    {
        uint16_t z1 = 0u;
        uint16_t z2 = 0u;
        auto st     = convert(dev, kCmdZ1, z1);
        if (st != LHAL_IF_V2_OK) return st;
        st = convert(dev, kCmdZ2, z2);
        if (st != LHAL_IF_V2_OK) return st;
        const int32_t pressure = static_cast<int32_t>(z1) + (4095 - static_cast<int32_t>(z2));
        pressed                = (pressure >= _cfg.pressure_min);
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t sampleRaw(int32_t& raw_x, int32_t& raw_y, bool& pressed) noexcept
    {
        pressed = false;
        spi::MasterAccessor dev{_bus, _access_cfg};
        bus::ScopedAccess scoped{dev};
        if (!scoped.has_value()) {
            return normalizeBusStatus(static_cast<lhal_if_v2_status_t>(scoped.error()));
        }

        auto finishWith = [&](lhal_if_v2_status_t st) noexcept -> lhal_if_v2_status_t {
            auto fin = scoped.finish();
            if (st != LHAL_IF_V2_OK) return st;
            if (!fin.has_value()) return normalizeBusStatus(static_cast<lhal_if_v2_status_t>(fin.error()));
            return LHAL_IF_V2_OK;
        };

        bool down = false;
        auto st   = checkPressed(dev, down);
        if (st != LHAL_IF_V2_OK || !down) {
            return finishWith(st);
        }

        // Discard first conversion (settling) and take median of 3 X/Y pairs.
        uint16_t discard = 0u;
        st               = convert(dev, kCmdX, discard);
        if (st != LHAL_IF_V2_OK) return finishWith(st);

        int32_t xs[3]{};
        int32_t ys[3]{};
        for (int i = 0; i < 3; ++i) {
            uint16_t vx = 0u;
            uint16_t vy = 0u;
            st          = convert(dev, kCmdX, vx);
            if (st != LHAL_IF_V2_OK) return finishWith(st);
            st = convert(dev, kCmdY, vy);
            if (st != LHAL_IF_V2_OK) return finishWith(st);
            xs[i] = static_cast<int32_t>(vx);
            ys[i] = static_cast<int32_t>(vy);
        }

        // Re-check pressure after sampling in case the stylus lifted mid-read.
        bool still_down = false;
        st              = checkPressed(dev, still_down);
        if (st != LHAL_IF_V2_OK) return finishWith(st);

        st = finishWith(LHAL_IF_V2_OK);
        if (st != LHAL_IF_V2_OK) return st;

        if (still_down) {
            raw_x   = median3(xs[0], xs[1], xs[2]);
            raw_y   = median3(ys[0], ys[1], ys[2]);
            pressed = true;
        }
        return LHAL_IF_V2_OK;
    }

    spi::BusHandle _bus{};
    spi::MasterAccessConfig _access_cfg{};
    Xpt2046Config _cfg{};
    bool _active          = false;
    bool _observed        = false;
    bool _last_had_active = false;
};

}  // namespace lhal::v2::drivers::touch

#endif  // LHAL_V2_DRIVERS_TOUCH_XPT2046_HPP_
