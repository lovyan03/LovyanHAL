// SPDX-License-Identifier: MIT
//
// Portable, platform-independent SPI LCD provider implementing the frozen
// lhal_if/v2/image/display.h C-ABI contract purely on top of
// `lhal::v2::spi::MasterAccessor` and `lhal::v2::gpio`.
//
// Works on any MCU / framework supported by lhal (ESP-IDF, Arduino,
// RP2350, UNO R4, STM32, remote SPI, etc.) while sharing the underlying
// `spi::BusHandle` with other SPI peripherals.
#ifndef LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_
#define LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_

#include "../../../../lhal_if/v2/image/display.hpp"
#include "../hal_core.hpp"
#include "../runtime/runtime.hpp"
#include "../spi/spi.hpp"
#include "spi_panel_config.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>

namespace lhal::v2::display {

namespace detail {

/// GPIO group and allocator a panel on `bus` uses: the ones `SpiPanelConfig`
/// names, and for each it leaves NULL, the one of the resource domain the bus
/// belongs to. `lifetime` keeps that domain's resources alive while the panel
/// holds them.
struct PanelResources {
    gpio::GPIOGroup* gpio        = nullptr;
    memory::Allocator* allocator = nullptr;
    bool is_local_hw             = false;
    std::shared_ptr<void> lifetime;
};

inline lhal_if_v2_status_t resolvePanelResources(spi::BusHandle bus, const SpiPanelConfig& cfg,
                                                 PanelResources& out) noexcept
{
    out           = PanelResources{};
    out.gpio      = cfg.gpio;
    out.allocator = cfg.allocator;
    auto& reg     = bus::GlobalBusRegistry::instance();
    auto entered  = reg.enterAccess(bus.token(), types::bus_kind_t::SPI, bus::BusRole::Master);
    if (!entered.has_value()) {
        return (entered.error() == error::error_t::INVALID_ARGUMENT) ? LHAL_IF_V2_INVALID_ARGUMENT : LHAL_IF_V2_CLOSED;
    }
    bus::IBus* ibus = entered.value();
    // A bus without bound resources (a remote proxy) would report the
    // default Hal's, whose pins are not on the bus's device: leave unset
    // ones unset (RST / BL then need an explicit group, as before).
    if (ibus->hasBoundLocalResources()) {
        out.is_local_hw                      = (ibus->backendKind() == types::backend_kind_t::Hardware);
        const bus::LocalResourceContext& res = ibus->localResourceContext();
        if (out.gpio == nullptr) {
            out.gpio = res.gpio;
        }
        if (out.allocator == nullptr) {
            out.allocator = res.memory;
        }
        if (cfg.gpio == nullptr || cfg.allocator == nullptr) {
            out.lifetime = res.lifetime;
        }
    }
    (void)reg.leaveAccess(bus.token());
    return LHAL_IF_V2_OK;
}

}  // namespace detail

/// Portable SPI command-mode LCD display backed by `lhal::v2::spi::MasterAccessor`.
class PortableSpiDisplay {
public:
    // Not noexcept: some members' default constructors are not, and older
    // GCC deletes a defaulted constructor whose exception spec differs.
    constexpr PortableSpiDisplay() = default;

    ~PortableSpiDisplay() noexcept
    {
        end();
    }

    PortableSpiDisplay(const PortableSpiDisplay&)            = delete;
    PortableSpiDisplay& operator=(const PortableSpiDisplay&) = delete;

    lhal_if_v2_status_t begin(spi::BusHandle bus, const SpiPanelConfig& cfg) noexcept
    {
        const bool valid_dc = (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0) || (cfg.dc_mode == spi::DcMode::Bit);
        if (!bus.valid() || !valid_dc || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u ||
            cfg.native_format->pixels_per_unit == 0u || cfg.native_format->bytes_per_unit == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint8_t bpp = cfg.native_format->bits_per_pixel;
        if (!(bpp == 16u || bpp == 24u)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!isFormatConsistent(cfg.native_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (static_cast<uint32_t>(cfg.offset_x) + cfg.width > 65535u ||
            static_cast<uint32_t>(cfg.offset_y) + cfg.height > 65535u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        // Unset GPIO group / allocator come from the bus's resource domain,
        // never from the default Hal: RST / BL then resolve on the same
        // device as the SPI pins, also for a bus of another domain.
        detail::PanelResources resources;
        const lhal_if_v2_status_t rst = detail::resolvePanelResources(bus, cfg, resources);
        if (rst != LHAL_IF_V2_OK) {
            return rst;
        }
        if ((cfg.pin_rst >= 0 || cfg.pin_bl >= 0) && resources.gpio == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        end();

        _bus                = bus;
        _cfg                = cfg;
        _cfg.gpio           = resources.gpio;
        _cfg.allocator      = resources.allocator;
        _use_stream_fill    = resources.is_local_hw;
        _resources_lifetime = std::move(resources.lifetime);
        _transform          = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
        _gpio               = _cfg.gpio;

        // Configure optional RST / BL pins through lhal's GPIO group.
        _has_rst = false;
        if (_cfg.pin_rst >= 0 && _gpio != nullptr) {
            auto pin = _gpio->tryGetPin(_cfg.pin_rst);
            if (pin.has_value() && pin->setMode(types::gpio_mode_t::Output).has_value()) {
                _rst_pin = *pin;
                _has_rst = true;
                (void)_rst_pin.write(false);
                runtime::delayMs(10u);
                (void)_rst_pin.write(true);
                runtime::delayMs(120u);
            }
        }
        _has_bl = false;
        if (_cfg.pin_bl >= 0 && _gpio != nullptr) {
            auto pin = _gpio->tryGetPin(_cfg.pin_bl);
            if (pin.has_value() && pin->setMode(types::gpio_mode_t::Output).has_value()) {
                _bl_pin = *pin;
                _has_bl = true;
                (void)_bl_pin.write(_cfg.bl_active_high);
            }
        }

        _access_cfg = spi::MasterAccessConfig{};
        if (_cfg.dc_mode == spi::DcMode::Bit) {
            _access_cfg.setupWithDcBit();
        } else {
            _access_cfg.setupWithPinDc(_cfg.pin_dc);
        }
        _access_cfg.setPinCs(_cfg.pin_cs)
            .setFreq(_cfg.freq_hz)
            .setSpiMode(static_cast<spi::Mode>(_cfg.spi_mode & 0x03u));
        _dev.emplace(_bus, _access_cfg);

        const lhal_if_v2_status_t ist = initPanel();
        if (ist != LHAL_IF_V2_OK) {
            end();
            return ist;
        }

        _token = nextToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        _token = 0u;
        _dev.reset();
        if (_has_bl) {
            (void)_bl_pin.write(!_cfg.bl_active_high);
        }
        _bus             = spi::BusHandle{};
        _has_rst         = false;
        _has_bl          = false;
        _use_stream_fill = false;
        _gpio            = nullptr;
        _resources_lifetime.reset();
    }

    lhal_if::v2::DisplayHandle handle() noexcept
    {
        if (_token == 0u) {
            return lhal_if::v2::DisplayHandle{};
        }
        return lhal_if::v2::DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, _token}};
    }

private:
    static constexpr uint8_t kCmdSwReset = 0x01u;
    static constexpr uint8_t kCmdSlpIn   = 0x10u;
    static constexpr uint8_t kCmdSlpOut  = 0x11u;
    static constexpr uint8_t kCmdInvOff  = 0x20u;
    static constexpr uint8_t kCmdInvOn   = 0x21u;
    static constexpr uint8_t kCmdDispOff = 0x28u;
    static constexpr uint8_t kCmdDispOn  = 0x29u;
    static constexpr uint8_t kCmdCaset   = 0x2Au;
    static constexpr uint8_t kCmdRaset   = 0x2Bu;
    static constexpr uint8_t kCmdRamWr   = 0x2Cu;
    static constexpr uint8_t kCmdMadCtl  = 0x36u;
    static constexpr uint8_t kCmdColMod  = 0x3Au;

    static uint32_t absStride(int32_t s) noexcept
    {
        return (s < 0) ? static_cast<uint32_t>(-static_cast<int64_t>(s)) : static_cast<uint32_t>(s);
    }

    static bool isFormatConsistent(lhal_if_v2_pixel_format_t format) noexcept
    {
        if (format == nullptr) {
            return false;
        }
        const uint8_t bpp = format->bits_per_pixel;
        if (bpp >= 8u) {
            return format->pixels_per_unit == 1u && format->bytes_per_unit == format->bytes_per_pixel &&
                   static_cast<uint32_t>(format->bytes_per_pixel) * 8u == static_cast<uint32_t>(bpp);
        }
        if (bpp == 0u || (8u % bpp) != 0u) {
            return false;
        }
        return format->bytes_per_unit == 1u && format->pixels_per_unit == static_cast<uint8_t>(8u / bpp);
    }

    static uint64_t nextToken() noexcept
    {
        static std::atomic<uint32_t> counter{1u};
        uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
        if (v == 0u) {
            v = counter.fetch_add(1u, std::memory_order_relaxed);
        }
        return static_cast<uint64_t>(v);
    }

    bool checkToken(uint64_t token) const noexcept
    {
        return _token != 0u && token == _token && _bus.valid();
    }

    uint16_t logicalWidth() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.height : _cfg.width;
    }

    uint16_t logicalHeight() const noexcept
    {
        return ((_transform & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) ? _cfg.width : _cfg.height;
    }

    bool checkRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h) const noexcept
    {
        return (static_cast<uint32_t>(x) + w <= logicalWidth()) && (static_cast<uint32_t>(y) + h <= logicalHeight());
    }

    uint8_t buildMadCtl(uint32_t transform_flags) const noexcept
    {
        uint8_t v = _cfg.bgr_order ? 0x08u : 0x00u;
        if ((transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY) != 0u) {
            v |= 0x20u;  // MV
        }
        if ((transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X) != 0u) {
            v |= 0x40u;  // MX
        }
        if ((transform_flags & LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y) != 0u) {
            v |= 0x80u;  // MY
        }
        return v;
    }

    // Non-owning data::Source allowing zero-copy DMA leases. Caller MUST keep
    // this object and `ptr` alive until the owning Access finishes (`endAccess()`
    // or `!dev.transferBusy()`). When `repeat_period > 0`, the `[ptr, ptr + repeat_period)`
    // pattern repeats up to `total_len` bytes (used by fillRect to feed the SPI
    // DMA queue back-to-back without per-chunk CPU/command overhead).
    class BorrowedDmaSource final : public data::Source {
    public:
        BorrowedDmaSource(const uint8_t* ptr, size_t total_len, size_t repeat_period = 0u) noexcept
            : _ptr(ptr), _total_len(total_len), _period((repeat_period > 0u) ? repeat_period : total_len)
        {
        }

        result_t<data::ConstDataSpan> peek(size_t max_len) override
        {
            const size_t rem = (_cursor < _total_len) ? (_total_len - _cursor) : 0u;
            if (rem == 0u || _period == 0u) {
                return data::ConstDataSpan{nullptr, 0u};
            }
            const size_t off        = _cursor % _period;
            const size_t contig_rem = _period - off;
            size_t n                = (max_len < rem) ? max_len : rem;
            if (n > contig_rem) {
                n = contig_rem;
            }
            return data::ConstDataSpan{_ptr + off, n};
        }

        result_t<void> advance(size_t n) override
        {
            const size_t rem = (_cursor < _total_len) ? (_total_len - _cursor) : 0u;
            _cursor += (n < rem) ? n : rem;
            return {};
        }

        bool eof() const override
        {
            return _cursor >= _total_len;
        }

        bool closed() const override
        {
            return true;
        }

        data::detail::DmaLease acquireDmaLease(size_t max_len) override
        {
            const size_t unlent = (_cursor + _leased < _total_len) ? (_total_len - _cursor - _leased) : 0u;
            if (unlent == 0u || max_len == 0u || _ptr == nullptr || _period == 0u) {
                return {};
            }
            const size_t pos        = _cursor + _leased;
            const size_t off        = pos % _period;
            const size_t contig_rem = _period - off;
            size_t take             = (unlent < max_len) ? unlent : max_len;
            if (take > contig_rem) {
                take = contig_rem;
            }
            _leased += take;
            return data::detail::DmaLease{_ptr + off, take};
        }

        void releaseDmaLease(data::detail::DmaLease lease, bool committed) override
        {
            if (lease.ptr == nullptr || lease.len == 0u) {
                return;
            }
            if (committed) {
                _cursor += lease.len;
            }
            _leased = (_leased >= lease.len) ? (_leased - lease.len) : 0u;
        }

    private:
        const uint8_t* _ptr = nullptr;
        size_t _total_len   = 0u;
        size_t _period      = 0u;
        size_t _cursor      = 0u;
        size_t _leased      = 0u;
    };

    lhal_if_v2_status_t sendCmd(spi::MasterAccessor& dev, uint8_t cmd, const uint8_t* params, size_t len) noexcept
    {
        auto r = dev.writeCommandData(cmd, data::ConstDataSpan{params, len});
        return r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                             : static_cast<lhal_if_v2_status_t>(r.error());
    }

    lhal_if_v2_status_t sendData(spi::MasterAccessor& dev, const uint8_t* bytes, size_t len) noexcept
    {
        spi::TransferDesc desc{};
        desc.dc_level_valid = true;
        desc.dc_level       = true;
        desc.data_dc_level  = 1;
        auto r              = dev.transfer(desc, data::ConstDataSpan{bytes, len}, data::DataSpan{});
        return r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                             : static_cast<lhal_if_v2_status_t>(r.error());
    }

    lhal_if_v2_status_t initPanel() noexcept
    {
        spi::MasterAccessor& dev = *_dev;
        if (_cfg.init_cmds != nullptr) {
            const uint8_t* p = _cfg.init_cmds;
            while (*p != 0xFFu) {
                const bool need_delay = (*p & 0x80u) != 0u;
                const uint8_t plen    = static_cast<uint8_t>(*p & 0x7Fu);
                const uint8_t cmd     = p[1];
                const uint8_t* data   = (plen > 0u) ? &p[2] : nullptr;
                const auto st         = sendCmd(dev, cmd, data, plen);
                if (st != LHAL_IF_V2_OK) {
                    return st;
                }
                if (need_delay) {
                    runtime::delayMs(120u);
                }
                p += static_cast<size_t>(2u + plen);
            }
            return LHAL_IF_V2_OK;
        }

        // Standard MIPI DCS minimal initialization (ST7789 / ILI9342C / ILI9341 compatible).
        lhal_if_v2_status_t st = sendCmd(dev, kCmdSwReset, nullptr, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(120u);

        st = sendCmd(dev, kCmdSlpOut, nullptr, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(120u);

        const uint8_t colmod = (_cfg.native_format->bits_per_pixel == 24u) ? 0x66u : 0x55u;
        st                   = sendCmd(dev, kCmdColMod, &colmod, 1u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        const uint8_t madctl = buildMadCtl(_transform);
        st                   = sendCmd(dev, kCmdMadCtl, &madctl, 1u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        const uint8_t inv_cmd = _cfg.invert_color ? kCmdInvOn : kCmdInvOff;
        st                    = sendCmd(dev, inv_cmd, nullptr, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        st = sendCmd(dev, kCmdDispOn, nullptr, 0u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(20u);
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t beginWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h) noexcept
    {
        const uint16_t x0 = static_cast<uint16_t>(x + _cfg.offset_x);
        const uint16_t x1 = static_cast<uint16_t>(x0 + w - 1u);
        const uint16_t y0 = static_cast<uint16_t>(y + _cfg.offset_y);
        const uint16_t y1 = static_cast<uint16_t>(y0 + h - 1u);

        _caset_buf[0] = static_cast<uint8_t>(x0 >> 8);
        _caset_buf[1] = static_cast<uint8_t>(x0 & 0xFFu);
        _caset_buf[2] = static_cast<uint8_t>(x1 >> 8);
        _caset_buf[3] = static_cast<uint8_t>(x1 & 0xFFu);
        _raset_buf[0] = static_cast<uint8_t>(y0 >> 8);
        _raset_buf[1] = static_cast<uint8_t>(y0 & 0xFFu);
        _raset_buf[2] = static_cast<uint8_t>(y1 >> 8);
        _raset_buf[3] = static_cast<uint8_t>(y1 & 0xFFu);

        spi::MasterAccessor& dev = *_dev;
        auto begun               = dev.beginAccess();
        if (!begun.has_value()) {
            return static_cast<lhal_if_v2_status_t>(begun.error());
        }
        lhal_if_v2_status_t st = sendCmd(dev, kCmdCaset, _caset_buf, 4u);
        if (st == LHAL_IF_V2_OK) {
            st = sendCmd(dev, kCmdRaset, _raset_buf, 4u);
        }
        if (st == LHAL_IF_V2_OK) {
            while (dev.transferBusy()) {
            }
        } else {
            return endWindow(st);
        }
        return st;
    }

    lhal_if_v2_status_t endWindow(lhal_if_v2_status_t rv, bool* out_end_failed = nullptr) noexcept
    {
        auto ended            = _dev->endAccess();
        const bool end_failed = !ended.has_value();
        if (out_end_failed != nullptr) {
            *out_end_failed = end_failed;
        }
        if (rv == LHAL_IF_V2_OK && end_failed) {
            return static_cast<lhal_if_v2_status_t>(ended.error());
        }
        return rv;
    }

    lhal_if_v2_status_t sendWindowAndPixels(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t* pixels,
                                            size_t bytes) noexcept
    {
        lhal_if_v2_status_t st = beginWindow(x, y, w, h);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        // Keep `src` alive until endWindow() calls endAccess() and drains DMA.
        BorrowedDmaSource src{pixels, bytes};
        auto r = _dev->writeCommandData(kCmdRamWr, src, bytes);
        st     = r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                               : static_cast<lhal_if_v2_status_t>(r.error());
        return endWindow(st);
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out_info) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        out_info->width         = self->logicalWidth();
        out_info->height        = self->logicalHeight();
        out_info->native_format = self->_cfg.native_format;
        out_info->caps          = LHAL_IF_V2_DISPLAY_CAP_TRANSFORM | LHAL_IF_V2_DISPLAY_CAP_POWER;
        out_info->align_x       = 1u;
        out_info->align_y       = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (src == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC)) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((flags & LHAL_IF_V2_DISPLAY_FLAG_ASYNC) != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (src->width == 0u || src->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!self->checkRect(dst_x, dst_y, src->width, src->height)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t req_end = static_cast<uint32_t>(src->x) + src->width;
        if (req_end > 65535u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint32_t min_src_stride = lhal_if_v2_pixel_row_bytes(src->format, static_cast<uint16_t>(req_end));
        if (absStride(src->stride_bytes) < min_src_stride) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const uint32_t packed_row = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, src->width);
        const bool tightly_packed =
            (src->x == 0u) && (src->stride_bytes > 0) && (static_cast<uint32_t>(src->stride_bytes) == packed_row);

        if (tightly_packed) {
            const uint64_t total_bytes = static_cast<uint64_t>(packed_row) * static_cast<uint64_t>(src->height);
            if (total_bytes > SIZE_MAX) {
                return LHAL_IF_V2_INVALID_ARGUMENT;
            }
            const uint8_t* ptr = static_cast<const uint8_t*>(src->data) +
                                 static_cast<intptr_t>(src->y) * static_cast<intptr_t>(src->stride_bytes);
            return self->sendWindowAndPixels(dst_x, dst_y, src->width, src->height, ptr,
                                             static_cast<size_t>(total_bytes));
        }

        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;
        const size_t bpx   = self->_cfg.native_format->bytes_per_pixel;

        if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const size_t want = static_cast<size_t>(packed_row) * src->height;
            const size_t cap =
                (self->_cfg.temp_alloc_max_bytes >= packed_row) ? self->_cfg.temp_alloc_max_bytes : packed_row;
            const size_t req = (want < cap) ? want : cap;
            void* p          = self->_cfg.allocator->allocate(req, memory::usage_t::Temp);
            if (p != nullptr) {
                stage         = static_cast<uint8_t*>(p);
                stage_bytes   = req;
                borrowed_temp = true;
            }
        }
        if (stage == nullptr) {
            stage       = stack_buf;
            stage_bytes = sizeof(stack_buf);
        }

        const auto* src_base   = static_cast<const uint8_t*>(src->data);
        bool end_failed        = false;
        lhal_if_v2_status_t rv = self->beginWindow(dst_x, dst_y, src->width, src->height);
        if (rv == LHAL_IF_V2_OK) {
            bool first_chunk = true;
            if (stage_bytes >= packed_row) {
                const uint16_t max_rows = static_cast<uint16_t>(stage_bytes / packed_row);
                uint16_t y_off          = 0u;
                while (y_off < src->height) {
                    const uint16_t remain = static_cast<uint16_t>(src->height - y_off);
                    const uint16_t chunk  = (remain < max_rows) ? remain : max_rows;
                    for (uint16_t r = 0u; r < chunk; ++r) {
                        const uint8_t* srow =
                            src_base +
                            static_cast<intptr_t>(src->y + y_off + r) * static_cast<intptr_t>(src->stride_bytes) +
                            static_cast<size_t>(src->x) * bpx;
                        std::memcpy(stage + static_cast<size_t>(r) * packed_row, srow, packed_row);
                    }
                    const size_t nbytes = static_cast<size_t>(chunk) * packed_row;
                    rv                  = first_chunk ? self->sendCmd(*self->_dev, kCmdRamWr, stage, nbytes)
                                                      : self->sendData(*self->_dev, stage, nbytes);
                    first_chunk         = false;
                    if (rv != LHAL_IF_V2_OK) {
                        break;
                    }
                    // Wait for TX DMA to finish reading `stage` before the next iteration overwrites it.
                    while (self->_dev->transferBusy()) {
                    }
                    y_off = static_cast<uint16_t>(y_off + chunk);
                }
            } else {
                const uint16_t max_cols = static_cast<uint16_t>(stage_bytes / bpx);
                for (uint16_t y_off = 0u; y_off < src->height && rv == LHAL_IF_V2_OK; ++y_off) {
                    const uint8_t* srow_base =
                        src_base + static_cast<intptr_t>(src->y + y_off) * static_cast<intptr_t>(src->stride_bytes);
                    uint16_t x_off = 0u;
                    while (x_off < src->width) {
                        const uint16_t remain = static_cast<uint16_t>(src->width - x_off);
                        const uint16_t cw     = (remain < max_cols) ? remain : max_cols;
                        const size_t nbytes   = static_cast<size_t>(cw) * bpx;
                        std::memcpy(stage, srow_base + static_cast<size_t>(src->x + x_off) * bpx, nbytes);
                        rv          = first_chunk ? self->sendCmd(*self->_dev, kCmdRamWr, stage, nbytes)
                                                  : self->sendData(*self->_dev, stage, nbytes);
                        first_chunk = false;
                        if (rv != LHAL_IF_V2_OK) {
                            break;
                        }
                        while (self->_dev->transferBusy()) {
                        }
                        x_off = static_cast<uint16_t>(x_off + cw);
                    }
                }
            }
            rv = self->endWindow(rv, &end_failed);
        }

        if (borrowed_temp && !end_failed) {
            self->_cfg.allocator->deallocate(stage);
        }
        return rv;
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t, uint16_t,
                                          const lhal_if_v2_image_view_t*) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        return LHAL_IF_V2_UNSUPPORTED;
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (rect == nullptr || flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (!self->checkRect(rect->x, rect->y, rect->w, rect->h)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        const uint8_t bpx         = self->_cfg.native_format->bytes_per_pixel;
        const uint32_t packed_row = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, rect->w);
        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;

        const uint64_t total_px_u64    = static_cast<uint64_t>(rect->w) * static_cast<uint64_t>(rect->h);
        const uint64_t total_bytes_u64 = total_px_u64 * static_cast<uint64_t>(bpx);
        if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const size_t cap =
                (self->_cfg.temp_alloc_max_bytes >= packed_row) ? self->_cfg.temp_alloc_max_bytes : packed_row;
            const size_t req = (total_bytes_u64 < cap) ? static_cast<size_t>(total_bytes_u64) : cap;
            void* p          = self->_cfg.allocator->allocate(req, memory::usage_t::Temp);
            if (p != nullptr) {
                stage         = static_cast<uint8_t*>(p);
                stage_bytes   = req;
                borrowed_temp = true;
            }
        }
        if (stage == nullptr) {
            stage       = stack_buf;
            stage_bytes = sizeof(stack_buf);
        }

        const uint8_t c[4]   = {static_cast<uint8_t>(raw_color & 0xFFu), static_cast<uint8_t>((raw_color >> 8) & 0xFFu),
                                static_cast<uint8_t>((raw_color >> 16) & 0xFFu),
                                static_cast<uint8_t>((raw_color >> 24) & 0xFFu)};
        const size_t max_px  = stage_bytes / bpx;
        const size_t fill_px = (total_px_u64 < max_px) ? static_cast<size_t>(total_px_u64) : max_px;
        if (bpx == 2u) {
            uint16_t px16 = 0u;
            std::memcpy(&px16, c, 2u);
            const uint32_t pair32 = static_cast<uint32_t>(px16) | (static_cast<uint32_t>(px16) << 16);
            uint8_t* p            = stage;
            size_t i              = 0u;
            for (; i + 1u < fill_px; i += 2u) {
                std::memcpy(p + i * 2u, &pair32, 4u);
            }
            if (i < fill_px) {
                std::memcpy(p + i * 2u, &px16, 2u);
            }
        } else {
            uint8_t* p = stage;
            for (size_t i = 0u; i < fill_px; ++i) {
                for (uint8_t b = 0u; b < bpx; ++b) {
                    p[b] = c[b];
                }
                p += bpx;
            }
        }

        const size_t period_bytes = fill_px * bpx;
        bool end_failed           = false;
        lhal_if_v2_status_t rv    = self->beginWindow(rect->x, rect->y, rect->w, rect->h);
        if (rv == LHAL_IF_V2_OK) {
            if (self->_use_stream_fill && total_bytes_u64 <= SIZE_MAX) {
                const size_t total_bytes = static_cast<size_t>(total_bytes_u64);
                // Keep `src` alive inside this block until endWindow() drains DMA via endAccess().
                BorrowedDmaSource src{stage, total_bytes, period_bytes};
                auto r = self->_dev->writeCommandData(kCmdRamWr, src, total_bytes);
                rv     = r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                                       : static_cast<lhal_if_v2_status_t>(r.error());
                rv     = self->endWindow(rv, &end_failed);
            } else {
                // Chunked path for remote/software SPI (avoids exceeding remote
                // atomic limits on sync peers) and >SIZE_MAX rects on 32-bit targets.
                uint64_t rem     = total_bytes_u64;
                bool first_chunk = true;
                while (rem > 0u) {
                    const size_t nbytes = (rem < period_bytes) ? static_cast<size_t>(rem) : period_bytes;
                    rv                  = first_chunk ? self->sendCmd(*self->_dev, kCmdRamWr, stage, nbytes)
                                                      : self->sendData(*self->_dev, stage, nbytes);
                    first_chunk         = false;
                    if (rv != LHAL_IF_V2_OK) {
                        break;
                    }
                    while (self->_dev->transferBusy()) {
                    }
                    rem -= nbytes;
                }
                rv = self->endWindow(rv, &end_failed);
            }
        }

        // If endAccess() failed (driver stuck with queued descriptors), do not
        // free `stage` while DMA may still reference it.
        if (borrowed_temp && !end_failed) {
            self->_cfg.allocator->deallocate(stage);
        }
        return rv;
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t*, uint32_t,
                                       uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return nullptr;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_TRANSFORM) {
            return &kExtTransform;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER) {
            return &kExtPower;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extSetTransform(void* ctx, uint64_t token, uint32_t transform_flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        constexpr uint32_t kAll = LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X |
                                  LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;
        if ((transform_flags & ~kAll) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if ((self->_cfg.offset_x != 0u || self->_cfg.offset_y != 0u) && transform_flags != 0u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const uint8_t madctl         = self->buildMadCtl(transform_flags);
        const lhal_if_v2_status_t st = self->sendCmd(*self->_dev, kCmdMadCtl, &madctl, 1u);
        if (st == LHAL_IF_V2_OK) {
            self->_transform = transform_flags;
        }
        return st;
    }

    static lhal_if_v2_status_t extGetTransform(void* ctx, uint64_t token, uint32_t* out_transform_flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_transform_flags == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_transform_flags = self->_transform;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t extSetPower(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->sendCmd(*self->_dev, (on != 0u) ? kCmdDispOn : kCmdDispOff, nullptr, 0u);
    }

    static lhal_if_v2_status_t extSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->sendCmd(*self->_dev, (sleep != 0u) ? kCmdSlpIn : kCmdSlpOut, nullptr, 0u);
    }

    static lhal_if_v2_status_t extSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_has_bl) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        const bool on = (level > 0u) ? self->_cfg.bl_active_high : !self->_cfg.bl_active_high;
        self->_bl_pin.write(on);
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &PortableSpiDisplay::opGetInfo,  &PortableSpiDisplay::opWriteRect, &PortableSpiDisplay::opReadRect,
        &PortableSpiDisplay::opFillRect, &PortableSpiDisplay::opFlush,     &PortableSpiDisplay::opQueryExt,
    };

    static constexpr lhal_if_v2_display_ext_transform_t kExtTransform = {
        &PortableSpiDisplay::extSetTransform,
        &PortableSpiDisplay::extGetTransform,
    };

    static constexpr lhal_if_v2_display_ext_power_t kExtPower = {
        &PortableSpiDisplay::extSetPower,
        &PortableSpiDisplay::extSetSleep,
        &PortableSpiDisplay::extSetBrightness,
    };

    spi::BusHandle _bus{};
    spi::MasterAccessConfig _access_cfg{};
    std::optional<spi::MasterAccessor> _dev{};
    SpiPanelConfig _cfg = SpiPanelConfig::withDcBit(0u, 0u);
    uint8_t _caset_buf[4]{};
    uint8_t _raset_buf[4]{};
    gpio::GPIOGroup* _gpio = nullptr;
    std::shared_ptr<void> _resources_lifetime;  // the bus domain's resources, while held
    gpio::Pin _rst_pin{};
    gpio::Pin _bl_pin{};
    bool _has_rst         = false;
    bool _has_bl          = false;
    bool _use_stream_fill = false;
    uint64_t _token       = 0u;
    uint32_t _transform   = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_
