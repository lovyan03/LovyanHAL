// SPDX-License-Identifier: MIT
//
// Supported: CST3530 (run on hardware).
#ifndef LHAL_V2_DRIVERS_TOUCH_CST3530_HPP_
#define LHAL_V2_DRIVERS_TOUCH_CST3530_HPP_
#include "../../hal/input/touch.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"
#include "../../hal/runtime/runtime.hpp"

namespace lhal::v2::drivers::touch {
// The bus and gpio_ctx must outlive the open panel. INT signals a pending report.
struct Cst3530Config {
    uint16_t i2c_addr     = 0x58u;
    uint32_t freq_hz      = 400000u;
    uint32_t lock_wait_us = UINT32_MAX;
    int32_t min_x = 0, max_x = 479, min_y = 0, max_y = 479;
    uint16_t max_points = 5u;
    input::TouchAxisConfig axis{};
    void (*delay_ms)(void*, uint32_t) noexcept = nullptr;
    bool (*read_int_active)(void*) noexcept    = nullptr;
    void (*pulse_reset)(void*) noexcept        = nullptr;
    void* gpio_ctx                             = nullptr;
};

class Cst3530Touch final : public input::TouchDevice<Cst3530Touch, 5> {
public:
    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, const Cst3530Config& cfg = {}) noexcept
    {
        if (!bus.valid() || !cfg.max_points || cfg.max_points > 5 || cfg.min_x > cfg.max_x || cfg.min_y > cfg.max_y ||
            cfg.i2c_addr > 0x7f)
            return LHAL_IF_V2_INVALID_ARGUMENT;
        // Invalid arguments preserve the live panel. Hardware setup invalidates it.
        end();
        _resync_needed = false;
        auto status    = _device.begin(bus, cfg.i2c_addr, cfg.freq_hz, false, cfg.lock_wait_us);
        if (status != LHAL_IF_V2_OK) return status;
        _cfg = cfg;
        if (cfg.pulse_reset) cfg.pulse_reset(cfg.gpio_ctx);
        constexpr uint32_t commands[] = {0xd0000400, 0xd0000400, 0xd0000000, 0xd0000c00, 0xd0000100};
        for (auto cmd : commands) {
            status = command(cmd);
            if (status != LHAL_IF_V2_OK) return status;
            if (cmd == 0xd0000400) {
                if (cfg.delay_ms)
                    cfg.delay_ms(cfg.gpio_ctx, 20);
                else
                    runtime::delayMs(20);
            }
        }
        uint32_t caps = LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID | LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT;
        if (cfg.max_points > 1) caps |= LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH;
        return TouchDevice::begin({cfg.min_x, cfg.max_x, cfg.min_y, cfg.max_y, caps, cfg.max_points, 1, 1, 0},
                                  cfg.axis);
    }

    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* points, uint16_t capacity, uint16_t& count) noexcept
    {
        if (!_resync_needed && _cfg.read_int_active && !_cfg.read_int_active(_cfg.gpio_ctx))
            return LHAL_IF_V2_WOULD_BLOCK;
        uint8_t data[54];
        size_t received = 9;
        auto status     = command(0xd0070000, data, received);
        if (status != LHAL_IF_V2_OK) return status;
        const size_t fingers = data[3] & 15;
        const size_t keys    = data[3] >> 4;
        const size_t total   = keys + fingers;
        // ACK can clear INT even when a release could not be decoded.
        // Force a fresh read until a complete report replaces the snapshot.
        if (total > 10) {
            status = LHAL_IF_V2_PROTOCOL_ERROR;
        } else if (total > 1) {
            const size_t extra = (total - 1) * 5;
            status             = normalizeBusStatus(_device.read(data + received, extra));
            received += extra;
        }
        const auto ack = command(0xd00002ab);
        if (status != LHAL_IF_V2_OK) {
            _resync_needed = true;
            return status;
        }
        if (ack != LHAL_IF_V2_OK) {
            // The controller may have cleared INT despite the failed write.
            _resync_needed = true;
            return ack;
        }
        count = 0;
        for (size_t i = 0; i < fingers && count < capacity && count < _cfg.max_points; ++i) {
            const size_t index = (keys + i) * 5;
            if (index + 8u >= received) {
                _resync_needed = true;
                return LHAL_IF_V2_PROTOCOL_ERROR;
            }
            const auto* d        = data + index + 4;
            const int32_t x      = d[0] | ((d[3] & 15) << 8);
            const int32_t y      = d[1] | ((d[3] & 0xf0) << 4);
            const unsigned event = d[4] >> 4;
            // Idle reports may repeat the last coordinates with event 0. Drop only a lone all-zero record.
            if (fingers == 1 && d[0] == 0 && d[1] == 0 && d[2] == 0 && d[3] == 0 && d[4] == 0) continue;
            auto& p    = points[count++];
            p.x        = x;
            p.y        = y;
            p.id       = d[4] & 15;
            p.size     = event ? 1 : 0;
            p.pressure = p.size;  // Unmeasured like size: binary, 1 in contact and 0 on lift-up.
            p.flags    = 0;
        }
        _resync_needed = false;
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if_v2_status_t command(uint32_t cmd, uint8_t* data = nullptr, size_t len = 0) noexcept
    {
        const uint8_t bytes[] = {static_cast<uint8_t>(cmd >> 24), static_cast<uint8_t>(cmd >> 16),
                                 static_cast<uint8_t>(cmd >> 8), static_cast<uint8_t>(cmd)};
        if (data) return normalizeBusStatus(_device.writeThenRead(bytes, sizeof(bytes), data, len));
        return normalizeBusStatus(_device.write(bytes, sizeof(bytes)));
    }
    lhal_if::v2::I2cDevice _device{};
    Cst3530Config _cfg{};
    bool _resync_needed = false;
};
}  // namespace lhal::v2::drivers::touch
#endif
