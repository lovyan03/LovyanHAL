// SPDX-License-Identifier: MIT
//
// Portable CO5300 QSPI AMOLED display provider implementing the fixed
// lhal_if/v2/image/display.h C-ABI contract over `lhal::v2::spi::MasterAccessor`
// (1-line 0x02 command framing, 1-1-4 0x32 QSPI pixel framing, in-band 0x51
// brightness control, and internal DMA staging buffer).
#ifndef LHAL_V2_HAL_DISPLAY_PANELS_CO5300_HPP_
#define LHAL_V2_HAL_DISPLAY_PANELS_CO5300_HPP_

#include "../backlight.hpp"
#include "../detail.hpp"
#include "../fill_pixels.hpp"
#include "../../../../../lhal_if/v2/image/display.hpp"
#include "../../data.hpp"
#include "../../gpio/group.hpp"
#include "../../memory/allocator.hpp"
#include "../../runtime/runtime.hpp"
#include "../../spi/spi.hpp"
#include "../../types.hpp"
#include "setup_table.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>

namespace lhal::v2::display::panels::co5300 {

/// Controller-specific setup command table for M5StopWatch CO5300 in
/// `[param_len | (0x80 for 120 ms delay), cmd, params...]` format, terminated
/// by `0xFF`. Standard DCS commands (SLPOUT, COLMOD, MADCTL, INVOFF, DISPON,
/// brightness 0x51) are intentionally omitted so callers control lifecycle
/// timing explicitly.
inline constexpr uint8_t kCo5300StopWatchSetupCmds[] = {
    1u, 0xC4u, 0x80u, 1u, 0x35u, 0x80u, 2u, 0x44u, 0x01u, 0xD2u, 1u, 0x53u, 0x20u, 0xFFu,
};
static_assert(leavesPanelConfigAlone(kCo5300StopWatchSetupCmds));

struct Co5300Config {
    types::gpio_number_t pin_cs             = -1;
    types::gpio_number_t pin_rst            = -1;
    uint32_t freq_hz                        = 40000000u;
    uint8_t spi_mode                        = 0u;
    uint16_t width                          = 466u;
    uint16_t height                         = 466u;
    uint16_t offset_x                       = 6u;
    uint16_t offset_y                       = 0u;
    lhal_if_v2_pixel_format_t native_format = lhal_if_v2_pixel_format_rgb565_be();
    bool invert_color                       = false;
    bool bgr_order                          = false;
    memory::Allocator* allocator            = nullptr;
    gpio::GPIOGroup* gpio                   = nullptr;
    size_t temp_alloc_max_bytes             = 16384u;

    Co5300Config& setPinCs(types::gpio_number_t v) & noexcept
    {
        pin_cs = v;
        return *this;
    }
    Co5300Config& setPinRst(types::gpio_number_t v) & noexcept
    {
        pin_rst = v;
        return *this;
    }
    Co5300Config& setFreqHz(uint32_t v) & noexcept
    {
        freq_hz = v;
        return *this;
    }
    Co5300Config& setSpiMode(uint8_t v) & noexcept
    {
        spi_mode = v;
        return *this;
    }
    Co5300Config& setSize(uint16_t w, uint16_t h) & noexcept
    {
        width  = w;
        height = h;
        return *this;
    }
    Co5300Config& setOffset(uint16_t x, uint16_t y) & noexcept
    {
        offset_x = x;
        offset_y = y;
        return *this;
    }
    Co5300Config& setNativeFormat(lhal_if_v2_pixel_format_t v) & noexcept
    {
        native_format = v;
        return *this;
    }
    Co5300Config& setInvertColor(bool v) & noexcept
    {
        invert_color = v;
        return *this;
    }
    Co5300Config& setBgrOrder(bool v) & noexcept
    {
        bgr_order = v;
        return *this;
    }
    // Intentionally named withAllocator (not set-prefixed) to stay distinct
    // from removed runtime allocator-rebind hooks.
    Co5300Config& withAllocator(memory::Allocator* v) & noexcept
    {
        allocator = v;
        return *this;
    }
    Co5300Config& setGpio(gpio::GPIOGroup* v) & noexcept
    {
        gpio = v;
        return *this;
    }
    Co5300Config& setTempAllocMaxBytes(size_t v) & noexcept
    {
        temp_alloc_max_bytes = v;
        return *this;
    }
};

/// CO5300 QSPI AMOLED panel controller.
/// X coordinates (`CASET 0x2A`) must be even-aligned (`x` even, `w` even);
/// Y coordinates (`RASET 0x2B`) accept 1-pixel granularity.
class Co5300QspiDisplay {
public:
    // No explicit noexcept: GCC 8 deletes the constructor when a member's differs.
    constexpr Co5300QspiDisplay() = default;
    ~Co5300QspiDisplay() noexcept
    {
        end();
    }
    Co5300QspiDisplay(const Co5300QspiDisplay&)            = delete;
    Co5300QspiDisplay& operator=(const Co5300QspiDisplay&) = delete;

    /// Bind bus, staging buffer, and optional reset GPIO without sending any
    /// panel commands.
    [[nodiscard]] lhal_if_v2_status_t attach(spi::BusHandle bus, const Co5300Config& cfg = {}) noexcept
    {
        if (!bus.valid() || cfg.pin_cs < 0 || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u ||
            cfg.freq_hz == 0u || (cfg.width & 1u) != 0u || (cfg.offset_x & 1u) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint8_t bpp = cfg.native_format->bits_per_pixel;
        if (bpp != 16u && bpp != 24u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (static_cast<uint32_t>(cfg.offset_x) + cfg.width > 65536u ||
            static_cast<uint32_t>(cfg.offset_y) + cfg.height > 65536u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        gpio::GPIOGroup* gg          = cfg.gpio;
        memory::Allocator* allocator = cfg.allocator;
        std::shared_ptr<void> lifetime{};
        {
            auto& reg    = bus::GlobalBusRegistry::instance();
            auto entered = reg.enterAccess(bus.token(), types::bus_kind_t::SPI, bus::BusRole::Master);
            if (!entered.has_value()) {
                return (entered.error() == error::error_t::INVALID_ARGUMENT) ? LHAL_IF_V2_INVALID_ARGUMENT
                                                                             : LHAL_IF_V2_CLOSED;
            }
            bus::IBus* ibus = entered.value();
            if (ibus->hasBoundLocalResources()) {
                const auto& res = ibus->localResourceContext();
                if (gg == nullptr) gg = res.gpio;
                if (allocator == nullptr) allocator = res.memory;
                if (cfg.gpio == nullptr || cfg.allocator == nullptr) lifetime = res.lifetime;
            }
            (void)reg.leaveAccess(bus.token());
        }
        if (cfg.pin_rst >= 0 && gg == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        end();

        _cfg                = cfg;
        _cfg.allocator      = allocator;
        _cfg.gpio           = gg;
        _pixel_bytes        = static_cast<size_t>(bpp / 8u);
        _resources_lifetime = std::move(lifetime);

        if (cfg.pin_rst >= 0 && gg != nullptr) {
            auto pin = display::detail::panelOutput(*gg, cfg.pin_rst, true);
            if (!pin.has_value()) {
                end();
                return static_cast<lhal_if_v2_status_t>(pin.error());
            }
            _rst_pin = *pin;
            _has_rst = true;
        }

        if (allocator != nullptr && cfg.temp_alloc_max_bytes >= _pixel_bytes * 2u) {
            const size_t desired = static_cast<size_t>(cfg.width) * _pixel_bytes * 16u;
            size_t cap           = (desired < cfg.temp_alloc_max_bytes) ? desired : cfg.temp_alloc_max_bytes;
            const size_t unit    = _pixel_bytes * 2u;
            cap -= cap % unit;
            if (cap >= unit) {
                void* p = allocator->allocate(cap, memory::usage_t::Temp);
                if (p != nullptr) {
                    _stage          = static_cast<uint8_t*>(p);
                    _stage_capacity = cap;
                }
            }
        }

        const spi::MasterAccessConfig access_cfg = spi::MasterAccessConfig{}
                                                       .setPinCs(cfg.pin_cs)
                                                       .setDataPath(spi::DataPath::HalfDuplex)
                                                       .setDcMode(spi::DcMode::None)
                                                       .setFreq(cfg.freq_hz)
                                                       .setSpiMode(static_cast<spi::Mode>(cfg.spi_mode & 0x03u));
        _bus = bus;
        _dev.emplace(bus, access_cfg);
        _brightness = 0u;
        _token      = display::detail::nextToken();
        _bl_token   = display::detail::nextToken();
        return LHAL_IF_V2_OK;
    }

    [[nodiscard]] lhal_if_v2_status_t hardwareReset(uint32_t low_ms = 10u, uint32_t wait_ms = 120u) noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        if (!_has_rst) return LHAL_IF_V2_UNSUPPORTED;
        (void)_rst_pin.write(false);
        if (low_ms > 0u) runtime::delayMs(low_ms);
        (void)_rst_pin.write(true);
        if (wait_ms > 0u) runtime::delayMs(wait_ms);
        return LHAL_IF_V2_OK;
    }

    [[nodiscard]] lhal_if_v2_status_t softwareReset() noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        return sendCmd(0x01u, nullptr, 0u);
    }

    /// Send a command list formatted as
    /// `[param_len | (0x80 for 120 ms delay), cmd, params...]`, terminated by `0xFF`.
    [[nodiscard]] lhal_if_v2_status_t sendCommands(const uint8_t* cmds) noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        if (cmds == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        const uint8_t* p = cmds;
        while (*p != 0xFFu) {
            const bool need_delay = (*p & 0x80u) != 0u;
            const uint8_t plen    = static_cast<uint8_t>(*p & 0x7Fu);
            const uint8_t cmd     = p[1];
            const uint8_t* data   = (plen > 0u) ? &p[2] : nullptr;
            const auto st         = sendCmd(cmd, data, plen);
            if (st != LHAL_IF_V2_OK) return st;
            if (need_delay) runtime::delayMs(120u);
            p += static_cast<size_t>(2u + plen);
        }
        return LHAL_IF_V2_OK;
    }

    [[nodiscard]] lhal_if_v2_status_t applyConfig() noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        const uint8_t colmod   = (_pixel_bytes == 3u) ? 0x66u : 0x55u;
        lhal_if_v2_status_t st = sendCmd(0x3Au, &colmod, 1u);
        if (st != LHAL_IF_V2_OK) return st;
        const uint8_t madctl = _cfg.bgr_order ? 0x08u : 0x00u;
        st                   = sendCmd(0x36u, &madctl, 1u);
        if (st != LHAL_IF_V2_OK) return st;
        return sendCmd(_cfg.invert_color ? 0x21u : 0x20u, nullptr, 0u);
    }

    /// Send SLPIN (0x10) or SLPOUT (0x11). Single-purpose API: after
    /// `setSleep(false)`, the caller waits >= 120 ms before issuing display writes.
    [[nodiscard]] lhal_if_v2_status_t setSleep(bool sleep) noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        return sendCmd(sleep ? 0x10u : 0x11u, nullptr, 0u);
    }

    [[nodiscard]] lhal_if_v2_status_t setDisplayEnabled(bool enabled) noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        return sendCmd(enabled ? 0x29u : 0x28u, nullptr, 0u);
    }

    [[nodiscard]] lhal_if_v2_status_t setBrightness(uint16_t level) noexcept
    {
        if (_token == 0u) return LHAL_IF_V2_CLOSED;
        uint8_t b = 0u;
        if (level != 0u) {
            const uint32_t scaled = (static_cast<uint32_t>(level) * 255u + 32767u) / 65535u;
            b                     = static_cast<uint8_t>(scaled == 0u ? 1u : (scaled > 255u ? 255u : scaled));
        }
        const auto st = sendCmd(0x51u, &b, 1u);
        if (st == LHAL_IF_V2_OK) {
            _brightness = level;
        }
        return st;
    }

    uint16_t brightness() const noexcept
    {
        return _brightness;
    }

    /// Shares `_dev` with display transfers; call from the same task as drawing.
    BacklightHandle backlightHandle() noexcept
    {
        if (_bl_token == 0u) return BacklightHandle{};
        return BacklightHandle{this, &kBacklightOps, _bl_token};
    }

    [[nodiscard]] lhal_if_v2_status_t begin(spi::BusHandle bus, const Co5300Config& cfg = {},
                                            const uint8_t* setup_cmds = kCo5300StopWatchSetupCmds) noexcept
    {
        lhal_if_v2_status_t st = attach(bus, cfg);
        if (st != LHAL_IF_V2_OK) return st;
        if (_has_rst) {
            st = hardwareReset(10u, 120u);
            if (st != LHAL_IF_V2_OK) {
                end();
                return st;
            }
        }
        st = setSleep(false);
        if (st == LHAL_IF_V2_OK) {
            runtime::delayMs(150u);
            if (setup_cmds != nullptr) st = sendCommands(setup_cmds);
        }
        if (st == LHAL_IF_V2_OK) st = applyConfig();
        if (st == LHAL_IF_V2_OK) st = setDisplayEnabled(true);
        if (st == LHAL_IF_V2_OK) st = setBrightness(41120u);  // ~0xA0 / 255
        if (st != LHAL_IF_V2_OK) {
            end();
            return st;
        }
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token    = 0u;
        _bl_token = 0u;
        if (_dev.has_value() && _dev->inAccess()) {
            (void)_dev->endAccess();
        }
        _dev.reset();
        if (_stage != nullptr && _cfg.allocator != nullptr) {
            _cfg.allocator->deallocate(_stage);
        }
        _stage          = nullptr;
        _stage_capacity = 0u;
        _bus            = spi::BusHandle{};
        _has_rst        = false;
        _brightness     = 0u;
        _resources_lifetime.reset();
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) return lhal_if::v2::DisplayHandle{};
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

private:
    static constexpr size_t kStackStageBytes = 256u;

    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _dev.has_value();
    }

    uint8_t* stagePtr() noexcept
    {
        return (_stage != nullptr) ? _stage : _stack;
    }

    size_t stageCap() const noexcept
    {
        return (_stage != nullptr) ? _stage_capacity : kStackStageBytes;
    }

    lhal_if_v2_status_t sendCmd(uint8_t cmd, const uint8_t* params, size_t len) noexcept
    {
        if (!_dev.has_value()) return LHAL_IF_V2_CLOSED;
        auto begun = _dev->beginAccess();
        if (!begun.has_value()) return static_cast<lhal_if_v2_status_t>(begun.error());
        spi::TransferDesc desc{};
        desc.command_bytes = 1u;
        desc.command       = 0x02u;
        desc.address_bytes = 3u;
        desc.address       = static_cast<uint32_t>(cmd) << 8;
        desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Single);
        const data::ConstDataSpan tx{(len > 0u) ? params : nullptr, len};
        const auto tx_res = _dev->transfer(desc, tx, data::DataSpan{});
        const auto end_r  = _dev->endAccess();
        if (!tx_res.has_value()) return static_cast<lhal_if_v2_status_t>(tx_res.error());
        if (!end_r.has_value()) return static_cast<lhal_if_v2_status_t>(end_r.error());
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t setWindow(uint16_t xs, uint16_t ys, uint16_t xe, uint16_t ye) noexcept
    {
        const uint8_t caset[4] = {
            static_cast<uint8_t>(xs >> 8),
            static_cast<uint8_t>(xs & 0xFFu),
            static_cast<uint8_t>(xe >> 8),
            static_cast<uint8_t>(xe & 0xFFu),
        };
        const uint8_t raset[4] = {
            static_cast<uint8_t>(ys >> 8),
            static_cast<uint8_t>(ys & 0xFFu),
            static_cast<uint8_t>(ye >> 8),
            static_cast<uint8_t>(ye & 0xFFu),
        };
        lhal_if_v2_status_t st = sendCmd(0x2Au, caset, sizeof(caset));
        if (st != LHAL_IF_V2_OK) return st;
        return sendCmd(0x2Bu, raset, sizeof(raset));
    }

    template <typename FillChunkFn>
    lhal_if_v2_status_t streamWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h, FillChunkFn fill_chunk) noexcept
    {
        const uint16_t xs      = static_cast<uint16_t>(_cfg.offset_x + x);
        const uint16_t ys      = static_cast<uint16_t>(_cfg.offset_y + y);
        const uint16_t xe      = static_cast<uint16_t>(xs + w - 1u);
        const uint16_t ye      = static_cast<uint16_t>(ys + h - 1u);
        lhal_if_v2_status_t st = setWindow(xs, ys, xe, ye);
        if (st != LHAL_IF_V2_OK) return st;

        auto begun = _dev->beginAccess();
        if (!begun.has_value()) return static_cast<lhal_if_v2_status_t>(begun.error());

        const size_t total = static_cast<size_t>(w) * h * _pixel_bytes;
        uint8_t* buf       = stagePtr();
        size_t cap         = stageCap();
        cap -= cap % _pixel_bytes;
        if (cap == 0u) {
            (void)_dev->endAccess();
            return LHAL_IF_V2_OUT_OF_RESOURCE;
        }

        size_t sent = 0u;
        bool first  = true;
        while (sent < total) {
            if (!first) {
                // Join the previous async TX-only transfer before fill_chunk()
                // overwrites the shared staging buffer.
                while (_dev->transferBusy()) {
                    runtime::yield();
                }
            }
            const size_t chunk_bytes = fill_chunk(buf, cap, sent, total);
            if (chunk_bytes == 0u) {
                st = LHAL_IF_V2_IO_ERROR;
                break;
            }
            spi::TransferDesc desc{};
            if (first) {
                desc.command_bytes = 1u;
                desc.command       = 0x32u;
                desc.address_bytes = 3u;
                desc.address       = 0x002C00u;
                first              = false;
            }
            desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
            const auto tx_res = _dev->transfer(desc, data::ConstDataSpan{buf, chunk_bytes}, data::DataSpan{});
            if (!tx_res.has_value()) {
                st = static_cast<lhal_if_v2_status_t>(tx_res.error());
                break;
            }
            sent += chunk_bytes;
        }
        const auto end_r = _dev->endAccess();
        if (st != LHAL_IF_V2_OK) return st;
        if (!end_r.has_value()) return static_cast<lhal_if_v2_status_t>(end_r.error());
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if (out == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        out->width         = self->_cfg.width;
        out->height        = self->_cfg.height;
        out->native_format = self->_cfg.native_format;
        out->caps          = LHAL_IF_V2_DISPLAY_CAP_POWER;
        out->align_x       = 2u;
        out->align_y       = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if (src == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC)) != 0u) return LHAL_IF_V2_INVALID_ARGUMENT;
        if ((flags & LHAL_IF_V2_DISPLAY_FLAG_ASYNC) != 0u) return LHAL_IF_V2_UNSUPPORTED;
        if (src->width == 0u || src->height == 0u) return LHAL_IF_V2_OK;
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0)
            return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) return LHAL_IF_V2_UNSUPPORTED;
        if ((dst_x & 1u) != 0u || (src->width & 1u) != 0u) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (static_cast<uint32_t>(dst_x) + src->width > self->_cfg.width ||
            static_cast<uint32_t>(dst_y) + src->height > self->_cfg.height) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t req_end = static_cast<uint32_t>(src->x) + src->width;
        if (req_end > 65535u) return LHAL_IF_V2_INVALID_ARGUMENT;
        const uint32_t min_stride = lhal_if_v2_pixel_row_bytes(src->format, static_cast<uint16_t>(req_end));
        if (display::detail::absStride(src->stride_bytes) < min_stride) return LHAL_IF_V2_INVALID_ARGUMENT;

        const size_t row_bytes = static_cast<size_t>(src->width) * self->_pixel_bytes;
        const auto* base       = static_cast<const uint8_t*>(src->data);
        const size_t src_x_off = static_cast<size_t>(src->x) * self->_pixel_bytes;

        return self->streamWindow(
            dst_x, dst_y, src->width, src->height, [&](uint8_t* dst, size_t cap, size_t sent, size_t total) -> size_t {
                const size_t rem   = total - sent;
                const size_t chunk = (rem < cap) ? rem : cap;
                size_t written     = 0u;
                while (written < chunk) {
                    const size_t pos    = sent + written;
                    const size_t r      = pos / row_bytes;
                    const size_t col    = pos % row_bytes;
                    const size_t to_end = row_bytes - col;
                    const size_t left   = chunk - written;
                    const size_t n      = (to_end < left) ? to_end : left;
                    const uint8_t* sp = base + static_cast<intptr_t>(src->y + r) * src->stride_bytes + src_x_off + col;
                    std::memcpy(dst + written, sp, n);
                    written += n;
                }
                return written;
            });
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if (rect == nullptr || flags != 0u) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (rect->w == 0u || rect->h == 0u) return LHAL_IF_V2_OK;
        if ((rect->x & 1u) != 0u || (rect->w & 1u) != 0u) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (static_cast<uint32_t>(rect->x) + rect->w > self->_cfg.width ||
            static_cast<uint32_t>(rect->y) + rect->h > self->_cfg.height) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint8_t color_bytes[4] = {
            static_cast<uint8_t>(raw_color & 0xFFu),
            static_cast<uint8_t>((raw_color >> 8) & 0xFFu),
            static_cast<uint8_t>((raw_color >> 16) & 0xFFu),
            static_cast<uint8_t>((raw_color >> 24) & 0xFFu),
        };
        bool prepared = false;
        return self->streamWindow(rect->x, rect->y, rect->w, rect->h,
                                  [&](uint8_t* dst, size_t cap, size_t sent, size_t total) -> size_t {
                                      const size_t rem   = total - sent;
                                      const size_t chunk = (rem < cap) ? rem : cap;
                                      if (!prepared) {
                                          const size_t px_count = chunk / self->_pixel_bytes;
                                          display::detail::fillPixels(dst, color_bytes, self->_pixel_bytes, px_count);
                                          prepared = true;
                                      }
                                      return chunk;
                                  });
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                       uint32_t timeout_us, uint32_t flags) noexcept
    {
        (void)rect;
        (void)timeout_us;
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        return self->setBrightness(level);
    }

    static lhal_if_v2_status_t opSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return LHAL_IF_V2_CLOSED;
        return self->setSleep(sleep != 0u);
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) return nullptr;
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER) return &kExtPower;
        return nullptr;
    }

    static lhal_if_v2_status_t blSetLevel(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || self->_bl_token == 0u || self->_bl_token != token) return LHAL_IF_V2_CLOSED;
        return self->setBrightness(level);
    }

    static lhal_if_v2_status_t blGetLevel(void* ctx, uint64_t token, uint16_t* out_level) noexcept
    {
        auto* self = static_cast<Co5300QspiDisplay*>(ctx);
        if (self == nullptr || self->_bl_token == 0u || self->_bl_token != token) return LHAL_IF_V2_CLOSED;
        if (out_level == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_level = self->_brightness;
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal_if_v2_display_ext_power_t kExtPower = {
        nullptr,
        opSetSleep,
        opSetBrightness,
    };

    static constexpr lhal_if_v2_display_ops_t kOps = {
        opGetInfo, opWriteRect, nullptr, opFillRect, opFlush, opQueryExt, nullptr, nullptr,
    };

    static constexpr BacklightOps kBacklightOps = {
        blSetLevel,
        blGetLevel,
    };

    Co5300Config _cfg{};
    spi::BusHandle _bus{};
    std::optional<spi::MasterAccessor> _dev{};
    gpio::Pin _rst_pin{};
    bool _has_rst          = false;
    size_t _pixel_bytes    = 2u;
    uint16_t _brightness   = 0u;
    uint64_t _token        = 0u;
    uint64_t _bl_token     = 0u;
    uint8_t* _stage        = nullptr;
    size_t _stage_capacity = 0u;
    uint8_t _stack[kStackStageBytes]{};
    std::shared_ptr<void> _resources_lifetime{};
};

}  // namespace lhal::v2::display::panels::co5300

#endif  // LHAL_V2_HAL_DISPLAY_PANELS_CO5300_HPP_
