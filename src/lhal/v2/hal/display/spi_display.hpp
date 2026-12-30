// SPDX-License-Identifier: MIT
//
// Portable, platform-independent SPI LCD provider implementing the fixed
// lhal_if/v2/image/display.h C-ABI contract purely on top of
// `lhal::v2::spi::MasterAccessor` and `lhal::v2::gpio`.
//
// Works on any MCU / framework supported by lhal (ESP-IDF, Arduino,
// RP2350, UNO R4, STM32, remote SPI, etc.) while sharing the underlying
// `spi::BusHandle` with other SPI peripherals.
#ifndef LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_
#define LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_

#include "detail.hpp"
#include "deferred_stream.hpp"
#include "../../../../lhal_if/v2/image/display.hpp"
#include "../../../../lhal_if/v2/image/display_source.h"
#if !defined(LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID) || (LHAL_IF_V2_DISPLAY_SOURCE_ABI_ID != 0x02000001u)
#error "Incompatible lhal_if/v2/image/display_source.h included"
#endif
#include "../data.hpp"
#include "../data/block_fifo.hpp"
#include "../hal_core.hpp"
#include "../memory/allocator.hpp"
#include "../runtime/runtime.hpp"
#include "../spi/spi.hpp"
#include "fill_pixels.hpp"
#include "spi_panel_config.hpp"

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

// Explicit RST and BL pins must be usable outputs on either backend.
// Pre-loads the latch before enabling output (and writes again afterwards)
// so active-low BL or active-low RST pins do not glitch during mode switch.
inline result_t<gpio::Pin> panelOutput(gpio::GPIOGroup& group, types::gpio_number_t number, bool initial_level) noexcept
{
    auto pin = group.tryGetPin(number);
    if (!pin.has_value()) {
        return pin;
    }
    (void)pin->write(initial_level);
    auto mode = pin->setMode(types::gpio_mode_t::Output);
    if (!mode.has_value()) {
        return make_unexpected(mode.error());
    }
    (void)pin->write(initial_level);
    return pin;
}

/// Source that stages the pixels of a lhal_if_v2_display_pixel_reader_t in up
/// to two faces: while DMA sends one, the reader fills the other. It serves
/// both ways a SPI backend takes data, DMA leases and peek() / advance(), and
/// a lease the backend returns unused is sent again through either.
///
/// Stream positions are absolute byte offsets with done <= lent <= filled.
/// Every fill starts at a multiple of `_face_bytes`, so a position alone
/// tells its face; a face is refilled only once all its bytes are done.
///
/// Everything runs on the task that owns the Access, reader calls included;
/// DMA only reads leased bytes. A backend that cannot get its descriptors
/// back detaches the leases, and the faces behind them then belong to it.
class StagedReaderSource final : public data::Source {
public:
    static constexpr size_t kStackBytes = 256u;
    // Leases that do not end the stream keep cache-line sized boundaries:
    // some DMA masters refuse other addresses and lengths.
    static constexpr size_t kFaceAlignment = 64u;

    StagedReaderSource(const lhal_if_v2_display_pixel_reader_t& reader, size_t total, size_t pixel_bytes,
                       memory::Allocator* allocator, size_t max_face_bytes) noexcept
        : _reader{reader}, _allocator{allocator}, _total{total}
    {
        size_t face = total;
        if (total > max_face_bytes) {
            size_t unit = kFaceAlignment;
            while ((unit % pixel_bytes) != 0u) {
                unit += kFaceAlignment;
            }
            face = max_face_bytes - max_face_bytes % unit;
        }
        if (allocator != nullptr && face != 0u) {
            _faces[0].data = static_cast<uint8_t*>(allocator->allocate(face, memory::usage_t::Temp));
            if (_faces[0].data != nullptr) {
                _face_bytes       = face;
                _face_count       = 1u;
                _lendable         = true;
                const size_t rest = total - face;
                if (rest != 0u) {
                    // One face still works: it is refilled after its DMA ends.
                    _faces[1].data =
                        static_cast<uint8_t*>(allocator->allocate((rest < face) ? rest : face, memory::usage_t::Temp));
                    if (_faces[1].data != nullptr) {
                        _face_count = 2u;
                    }
                }
            }
        }
        if (_face_count == 0u) {
            // Never lent: DMA could outlive this frame after a failure.
            _faces[0].data = _stack;
            _face_bytes    = kStackBytes - kStackBytes % pixel_bytes;
            _face_count    = 1u;
        }
    }

    ~StagedReaderSource() override
    {
        if (!_lendable) {
            return;
        }
        for (Face& face : _faces) {
            // A face still on loan may be under DMA: losing it is the safe side.
            if (face.data != nullptr && face.leases == 0u) {
                _allocator->deallocate(face.data);
            }
        }
    }

    StagedReaderSource(const StagedReaderSource&)            = delete;
    StagedReaderSource& operator=(const StagedReaderSource&) = delete;

    /// First non-OK value the reader returned, else LHAL_IF_V2_OK. The
    /// transport sees only a generic error, so read the cause from here.
    lhal_if_v2_status_t readStatus() const noexcept
    {
        return _read_status;
    }

    /// Returns IO_ERROR once the reader has failed, and INVALID_STATE once a
    /// lease was detached: the faces may be gone then.
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (_detached) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (_done == _total) {
            return data::ConstDataSpan{};
        }
        if (_done == _filled && !fillNextFace()) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        return data::ConstDataSpan{at(_done), contiguous(_done, max_len)};
    }

    /// Consumes staged bytes only. The cursor is unchanged after an error.
    result_t<void> advance(size_t n) override
    {
        if (_detached || _lent != _done) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (n > _filled - _done) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        _done += n;
        _lent = _done;
        return {};
    }

    bool eof() const override
    {
        return _done == _total;
    }

private:
    struct Face {
        uint8_t* data   = nullptr;
        uint32_t leases = 0u;
    };

    data::detail::DmaLease acquireDmaLease(size_t max_len) override
    {
        if (!_lendable || _detached || max_len == 0u || _lent == _total) {
            return {};
        }
        if (_lent == _filled && !fillNextFace()) {
            return {};
        }
        const data::detail::DmaLease lease{at(_lent), contiguous(_lent, max_len)};
        ++faceAt(_lent).leases;
        _lent += lease.len;
        return lease;
    }

    void releaseDmaLease(data::detail::DmaLease lease, bool committed) override
    {
        if (lease.ptr == nullptr || lease.len == 0u) {
            return;
        }
        // Committed leases come back oldest first; only the newest one can
        // come back unused, and its bytes are then lent or peeked again.
        if (committed) {
            --faceAt(_done).leases;
            _done += lease.len;
        } else {
            _lent -= lease.len;
            --faceAt(_lent).leases;
        }
    }

    // Called newest lease first, after a failed transfer. The first lease of
    // a face to come here takes the face along: its descriptor is the last
    // one to use it. The stream cannot continue after that.
    data::detail::DetachedDmaStorage detachDmaLease(data::detail::DmaLease lease) override
    {
        if (lease.ptr == nullptr || lease.len == 0u) {
            return {};
        }
        _detached = true;
        _lent -= lease.len;
        Face& face = faceAt(_lent);
        --face.leases;
        if (face.data == nullptr) {
            return {};
        }
        data::detail::DetachedDmaStorage storage{face.data, _allocator->share()};
        face.data = nullptr;
        return storage;
    }

    Face& faceAt(size_t pos) noexcept
    {
        return _faces[(pos / _face_bytes) % _face_count];
    }

    const uint8_t* at(size_t pos) noexcept
    {
        return faceAt(pos).data + pos % _face_bytes;
    }

    size_t contiguous(size_t pos, size_t max_len) const noexcept
    {
        size_t n             = _filled - pos;
        const size_t in_face = _face_bytes - pos % _face_bytes;
        n                    = (n < in_face) ? n : in_face;
        return (n < max_len) ? n : max_len;
    }

    bool fillNextFace() noexcept
    {
        if (_read_status != LHAL_IF_V2_OK || _filled == _total) {
            return false;
        }
        const size_t oldest_face_start = _done - _done % _face_bytes;
        if ((_filled - oldest_face_start) / _face_bytes >= _face_count) {
            return false;  // every face still holds bytes that are not done
        }
        const size_t left = _total - _filled;
        const size_t n    = (left < _face_bytes) ? left : _face_bytes;
        _read_status      = _reader.read(_reader.ctx, faceAt(_filled).data, n);
        if (_read_status != LHAL_IF_V2_OK) {
            // A positive code would pass a caller's status < 0 test as success.
            if (_read_status > 0) {
                _read_status = LHAL_IF_V2_IO_ERROR;
            }
            return false;
        }
        _filled += n;
        return true;
    }

    const lhal_if_v2_display_pixel_reader_t _reader;
    memory::Allocator* const _allocator;
    const size_t _total;
    size_t _face_bytes               = 0u;
    size_t _face_count               = 0u;
    size_t _filled                   = 0u;
    size_t _lent                     = 0u;
    size_t _done                     = 0u;
    lhal_if_v2_status_t _read_status = LHAL_IF_V2_OK;
    bool _lendable                   = false;
    bool _detached                   = false;
    Face _faces[2]{};
    alignas(4) uint8_t _stack[kStackBytes];
};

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

    /// Bind the SPI bus, optional RST/BL GPIO pins, and allocator without
    /// pulsing RST, enabling the backlight, or sending any SPI command.
    ///
    /// Note: `attach()` and the single-purpose helpers (`hardwareReset()`,
    /// `softwareReset()`, `sendCommands()`, `applyConfig()`, `setSleep()`,
    /// `setDisplayEnabled()`) are specific to `PortableSpiDisplay` (use this
    /// type explicitly rather than the `SpiDisplay` alias when calling them).
    /// `handle()` becomes valid after `attach()` even before panel init.
    /// `cfg.init_cmds` is only executed by `begin()`; call `sendCommands()`
    /// explicitly when orchestrating init manually. Recommended DCS delays
    /// match `begin()`: 120 ms after `softwareReset()`, 120 ms after
    /// `setSleep(false)`, and 20 ms after `setDisplayEnabled(true)`.
    /// Call `applyConfig()` after a reset to re-sync MADCTL with `_transform`.
    /// `cfg.brightness` and `cfg.pin_bl >= 0` are mutually exclusive.
    /// Returns 0 (LHAL_IF_V2_OK) on success or a negative status on failure.
    [[nodiscard]] lhal_if_v2_status_t attach(spi::BusHandle bus, const SpiPanelConfig& cfg) noexcept
    {
        const bool valid_dc = (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0) || (cfg.dc_mode == spi::DcMode::Bit);
        if (!bus.valid() || !valid_dc || cfg.native_format == nullptr || cfg.width == 0u || cfg.height == 0u ||
            cfg.native_format->pixels_per_unit == 0u || cfg.native_format->bytes_per_unit == 0u ||
            (cfg.brightness.valid() && cfg.pin_bl >= 0)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const uint8_t bpp = cfg.native_format->bits_per_pixel;
        if (!(bpp == 16u || bpp == 24u)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (!detail::isFormatConsistent(cfg.native_format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!detail::validPanelBounds(cfg)) {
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
        // RST is left unpulsed and BL starts disabled so callers can keep the
        // backlight off through reset, initialization, and initial clear.
        _has_rst = false;
        if (_cfg.pin_rst >= 0 && _gpio != nullptr) {
            auto pin = detail::panelOutput(*_gpio, _cfg.pin_rst, true);
            if (!pin.has_value()) {
                end();
                return static_cast<lhal_if_v2_status_t>(pin.error());
            }
            _rst_pin = *pin;
            _has_rst = true;
        }
        _has_bl = false;
        if (_cfg.pin_bl >= 0 && _gpio != nullptr) {
            auto pin = detail::panelOutput(*_gpio, _cfg.pin_bl, !_cfg.bl_active_high);
            if (!pin.has_value()) {
                end();
                return static_cast<lhal_if_v2_status_t>(pin.error());
            }
            _bl_pin = *pin;
            _has_bl = true;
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

        _token = detail::nextToken();
        return LHAL_IF_V2_OK;
    }

    /// Pulse the configured hardware RST GPIO pin (`pin_rst >= 0`).
    /// Drains any pending async transfer inside an Access scope before pulling
    /// RST low. Returns `LHAL_IF_V2_UNSUPPORTED` when no GPIO reset pin is
    /// configured. Call `applyConfig()` afterwards to resync MADCTL with `_transform`.
    [[nodiscard]] lhal_if_v2_status_t hardwareReset(uint32_t low_ms = 10u, uint32_t wait_ms = 120u) noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (!_has_rst) {
            return recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        if (const lhal_if_v2_status_t dst = drainAsyncIfPending(); dst != LHAL_IF_V2_OK) {
            return dst;
        }
        invalidateWindowCache();
        (void)_rst_pin.write(false);
        if (low_ms > 0u) {
            runtime::delayMs(low_ms);
        }
        (void)_rst_pin.write(true);
        if (wait_ms > 0u) {
            runtime::delayMs(wait_ms);
        }
        return LHAL_IF_V2_OK;
    }

    /// Send MIPI DCS SWRESET (0x01) without blocking delay (callers typically wait 120 ms).
    /// Call `applyConfig()` afterwards to resync MADCTL with `_transform`.
    [[nodiscard]] lhal_if_v2_status_t softwareReset() noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        return sendCmdChecked(kCmdSwReset, nullptr, 0u);
    }

    /// Send a command list formatted as
    /// `[param_len | (0x80 for 120 ms delay), cmd, params...]`, terminated by `0xFF`.
    [[nodiscard]] lhal_if_v2_status_t sendCommands(const uint8_t* cmds) noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (cmds == nullptr) {
            return recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const uint8_t* p = cmds;
        while (*p != 0xFFu) {
            const bool need_delay = (*p & 0x80u) != 0u;
            const uint8_t plen    = static_cast<uint8_t>(*p & 0x7Fu);
            const uint8_t cmd     = p[1];
            const uint8_t* data   = (plen > 0u) ? &p[2] : nullptr;
            const auto st         = sendCmdChecked(cmd, data, plen);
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

    /// Send COLMOD, MADCTL, and INVON/INVOFF from the current config and transform.
    [[nodiscard]] lhal_if_v2_status_t applyConfig() noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        const uint8_t colmod   = (_cfg.native_format->bits_per_pixel == 24u) ? 0x66u : 0x55u;
        lhal_if_v2_status_t st = sendCmdChecked(kCmdColMod, &colmod, 1u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        const uint8_t madctl = buildMadCtl(_transform);
        st                   = sendCmdChecked(kCmdMadCtl, &madctl, 1u);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        const uint8_t inv_cmd = _cfg.invert_color ? kCmdInvOn : kCmdInvOff;
        return sendCmdChecked(inv_cmd, nullptr, 0u);
    }

    /// Send MIPI DCS SLPIN (true) or SLPOUT (false) without blocking delay.
    [[nodiscard]] lhal_if_v2_status_t setSleep(bool sleep) noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        return sendCmdChecked(sleep ? kCmdSlpIn : kCmdSlpOut, nullptr, 0u);
    }

    /// Send MIPI DCS DISPON (true) or DISPOFF (false) without blocking delay.
    [[nodiscard]] lhal_if_v2_status_t setDisplayEnabled(bool enabled) noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        return sendCmdChecked(enabled ? kCmdDispOn : kCmdDispOff, nullptr, 0u);
    }

    /// Returns 0 (LHAL_IF_V2_OK) on success or a negative status on failure.
    [[nodiscard]] lhal_if_v2_status_t begin(spi::BusHandle bus, const SpiPanelConfig& cfg) noexcept
    {
        lhal_if_v2_status_t st = attach(bus, cfg);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        if (_has_rst) {
            st = hardwareReset(10u, 120u);
            if (st != LHAL_IF_V2_OK) {
                end();
                return st;
            }
        }
        if (_has_bl) {
            (void)_bl_pin.write(_cfg.bl_active_high);
        }
        st = initPanel();
        if (st != LHAL_IF_V2_OK) {
            end();
            return st;
        }
        return LHAL_IF_V2_OK;
    }

    // Calling begin(), end(), or destroying the display from a transfer
    // callback on the same display is a contract violation.
    void end() noexcept
    {
        _token               = 0u;
        _access_depth        = 0u;
        _access_sticky_error = LHAL_IF_V2_OK;
        invalidateWindowCache();
        bool closed_cleanly = false;
        if (_dev.has_value() && _dev->inAccess()) {
            auto ended     = _dev->endAccess();
            closed_cleanly = ended.has_value() && !_dev->inAccess();
        }
        _dev.reset();
        _async_src.reset();
        if (_stage) _cfg.allocator->deallocate(_stage);
        _stage          = nullptr;
        _stage_capacity = 0;
        if (closed_cleanly) {
            releaseDeferredStage();
        } else {
            // Cannot confirm DMA released the stashed stage without acquiring a
            // new Access (which may block in a destructor): drop without freeing.
            _deferred_stage = nullptr;
        }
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

    /// Write a rectangle zero-copy from a HAL-owned BlockFIFO::Reader.
    /// Non-empty calls that fail consistently abort the reader so producers do
    /// not stall waiting on an unconsumed generation, except when
    /// prepareStream() fails with BUSY (do not abort another active transfer)
    /// or TIMEOUT_ERROR (no stream generation has arrived yet, so idling across
    /// scene loads / pauses keeps the FIFO usable).
    lhal_if_v2_status_t writeRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, lhal_if_v2_pixel_format_t fmt,
                                  data::BlockFIFO::Reader& reader) noexcept
    {
        if (_token == 0u) {
            if (w != 0u && h != 0u) {
                reader.abort();
            }
            return LHAL_IF_V2_CLOSED;
        }
        if (w == 0u || h == 0u) {
            return stickyAccessError();
        }
        if (const lhal_if_v2_status_t sticky = stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            reader.abort();
            return sticky;
        }
        if (fmt == nullptr) {
            reader.abort();
            return recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (!lhal_if_v2_pixel_format_equals(fmt, _cfg.native_format)) {
            reader.abort();
            return recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        if (!checkRect(x, y, w, h)) {
            reader.abort();
            return recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(_cfg.native_format, w);
        if (row_bytes == 0u || h > SIZE_MAX / row_bytes) {
            reader.abort();
            return recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const size_t total = static_cast<size_t>(row_bytes) * h;

        auto prep = reader.prepareStream(total);
        if (!prep.has_value()) {
            const auto st = static_cast<lhal_if_v2_status_t>(prep.error());
            if (prep.error() != error::error_t::BUSY && prep.error() != error::error_t::TIMEOUT_ERROR) {
                reader.abort();
            }
            return recordAccessError((st < 0) ? st : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_IO_ERROR));
        }

        lhal_if_v2_status_t st = beginWindow(x, y, w, h);
        if (st == LHAL_IF_V2_OK) {
            auto r = _dev->writeCommandData(kCmdRamWr, reader, total);
            st     = r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                                   : static_cast<lhal_if_v2_status_t>(r.error());
            st     = endWindow(st, nullptr, /*record_sticky=*/false);
            if (st == LHAL_IF_V2_OK && !reader.eof()) {
                st = LHAL_IF_V2_BUFFER_UNDERFLOW;
            }
        }
        if (st != LHAL_IF_V2_OK) {
            reader.abort();
        }
        reader.finishStream();
        return recordAccessError(st);
    }

private:
    static PortableSpiDisplay* checkedStream(void* ctx, uint64_t token) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        return self && self->checkToken(token) ? self : nullptr;
    }

    // Precondition: caller (`StripSession`) has validated non-zero w/h within
    // display bounds and `total_bytes == row_bytes(native_format, w) * h`.
    lhal_if_v2_status_t streamStartWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h, data::Source& src,
                                          size_t total_bytes) noexcept
    {
        if (_token == 0u) {
            return LHAL_IF_V2_CLOSED;
        }
        if (_access_depth == 0u) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (const lhal_if_v2_status_t sticky = stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        lhal_if_v2_status_t st = beginWindow(x, y, w, h);
        if (st != LHAL_IF_V2_OK) {
            return recordAccessError(st);
        }
        auto r = _dev->writeCommandData(kCmdRamWr, src, total_bytes);
        if (!r.has_value()) {
            return recordAccessError(static_cast<lhal_if_v2_status_t>(r.error()));
        }
        return LHAL_IF_V2_OK;
    }

    bool streamPumpBusy() noexcept
    {
        return _dev.has_value() && _dev->transferBusy();
    }

    result_t<bool> streamWaitStep() noexcept
    {
        if (!_dev.has_value()) {
            return false;
        }
        auto r = spi::detail::DeferredTx::waitStep(*_dev);
        if (!r.has_value()) {
            // Defensive invalidation if an outer Access stays open after failure.
            invalidateWindowCache();
        }
        return r;
    }

    lhal_if_v2_status_t streamLastError() noexcept
    {
        if (!_dev.has_value()) {
            return LHAL_IF_V2_CLOSED;
        }
        auto last = _dev->getLastTransferStatus();
        if (last.has_value() && last->completion == bus::CompletionLevel::Aborted && error::isError(last->error)) {
            return recordAccessError(static_cast<lhal_if_v2_status_t>(last->error));
        }
        return stickyAccessError();
    }

    bool streamSupportsDeferred() noexcept
    {
        return _dev.has_value() && spi::detail::DeferredTx::requireSupport(*_dev).has_value();
    }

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
    // this object and `ptr` alive until the transfer is joined without error;
    // if a join fails, keep `ptr` alive until `endAccess()` returns without
    // error (or do not free it if that cannot be ensured). When
    // `repeat_period > 0`, the `[ptr, ptr + repeat_period)` pattern repeats up
    // to `total_len` bytes (used by fillRect to feed the SPI DMA queue
    // back-to-back without per-chunk CPU/command overhead).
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
        if (_cfg.init_cmds != nullptr) {
            return sendCommands(_cfg.init_cmds);
        }

        // Standard MIPI DCS minimal initialization (ST7789 / ILI9342C / ILI9341 compatible).
        lhal_if_v2_status_t st = softwareReset();
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(120u);

        st = setSleep(false);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(120u);

        st = applyConfig();
        if (st != LHAL_IF_V2_OK) {
            return st;
        }

        st = setDisplayEnabled(true);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        runtime::delayMs(20u);
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t stickyAccessError() const noexcept
    {
        return (_access_depth > 0u) ? _access_sticky_error : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK);
    }

    void invalidateWindowCache() noexcept
    {
        _window_valid = false;
    }

    lhal_if_v2_status_t recordAccessError(lhal_if_v2_status_t st) noexcept
    {
        if (st != LHAL_IF_V2_OK) {
            // Defensive invalidation for non-OK results; BUSY remains non-sticky.
            invalidateWindowCache();
        }
        if (_access_depth > 0u && st != LHAL_IF_V2_OK && st != LHAL_IF_V2_BUSY &&
            _access_sticky_error == LHAL_IF_V2_OK) {
            _access_sticky_error = st;
        }
        return st;
    }

    void releaseDeferredStage() noexcept
    {
        if (_deferred_stage != nullptr && _cfg.allocator != nullptr) {
            _cfg.allocator->deallocate(_deferred_stage);
        }
        _deferred_stage = nullptr;
    }

    void* acquireStage(size_t bytes) noexcept
    {
        if (bytes > _stage_capacity) {
            auto* p = _cfg.allocator->reallocate(_stage, 0, bytes, memory::usage_t::Temp);
            if (!p) return nullptr;
            _stage          = p;
            _stage_capacity = bytes;
        }
        return _stage;
    }
    // Reuse `stage` only when DMA is confirmed done. On a failed endWindow()
    // (inside or outside a scope), stash it in the single slot so a later
    // successful endAccess() or beginAccess() (after recoverAccess()) reclaims
    // it. Note: if transferBusy() already reaped a completion error, the
    // outermost endAccess() may still surface it and defer reclamation until
    // the next successful beginAccess(). If the slot is occupied, drop `stage`
    // without freeing (losing one block is safer than freeing active DMA).
    void finishStageBuffer(bool borrowed_temp, void* stage, bool end_failed, bool success) noexcept
    {
        if (!borrowed_temp) {
            return;
        }
        // Only fallback storage can be cached without reducing Mux credit.
        if (success && !end_failed && !_cfg.allocator->isTempPoolAllocation(stage)) return;
        _stage          = nullptr;
        _stage_capacity = 0;
        if (!end_failed) {
            _cfg.allocator->deallocate(stage);
        } else if (_deferred_stage == nullptr) {
            _deferred_stage = stage;
        }
    }

    // Drain any in-flight TX DMA inside a batched Access scope so caller/stack
    // buffers stay valid on return, and surface any deferred completion error.
    lhal_if_v2_status_t drainInScope(lhal_if_v2_status_t rv, bool* out_failed = nullptr,
                                     bool record_sticky = true) noexcept
    {
        bool failed = false;
        if (_dev->transferBusy()) {
            // A zero-length transfer inside the active Access triggers
            // MasterAccessor's blocking finishPendingTransfer() (waitTransfer)
            // without busy-spinning and returns any completion error directly.
            auto joined = _dev->transfer(spi::TransferDesc{}, data::ConstDataSpan{}, data::DataSpan{});
            if (!joined.has_value()) {
                if (joined.error() != error::error_t::BUSY) {
                    failed = true;
                }
                if (rv == LHAL_IF_V2_OK) {
                    rv = static_cast<lhal_if_v2_status_t>(joined.error());
                }
            }
        }
        auto last = _dev->getLastTransferStatus();
        if (last.has_value() && last->completion == bus::CompletionLevel::Aborted && error::isError(last->error)) {
            failed = true;
            if (rv == LHAL_IF_V2_OK) {
                rv = static_cast<lhal_if_v2_status_t>(last->error);
            }
        }
        if (out_failed != nullptr) {
            *out_failed = failed;
        }
        if (record_sticky) {
            recordAccessError(rv);
        }
        return rv;
    }

    lhal_if_v2_status_t drainAsyncIfPending() noexcept
    {
        if (!_async_src.has_value()) {
            return LHAL_IF_V2_OK;
        }
        bool failed                  = false;
        const lhal_if_v2_status_t st = drainInScope(LHAL_IF_V2_OK, &failed, /*record_sticky=*/true);
        if (!failed) {
            _async_src.reset();
        }
        return st;
    }

    lhal_if_v2_status_t sendCmdChecked(uint8_t cmd, const uint8_t* params, size_t len) noexcept
    {
        if (_access_depth > 0u && _access_sticky_error != LHAL_IF_V2_OK) {
            return _access_sticky_error;
        }
        if (const lhal_if_v2_status_t dst = drainAsyncIfPending(); dst != LHAL_IF_V2_OK) {
            return dst;
        }
        // Required invalidation before any control command (MADCTL/SLEEP/POWER),
        // regardless of outcome (BUSY is non-sticky and wire delivery may be unknown).
        invalidateWindowCache();
        lhal_if_v2_status_t st = sendCmd(*_dev, cmd, params, len);
        if (_access_depth > 0u) {
            st = drainInScope(st);
        }
        return st;
    }

    lhal_if_v2_status_t beginWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h) noexcept
    {
        if (_access_depth > 0u && _access_sticky_error != LHAL_IF_V2_OK) {
            return _access_sticky_error;
        }
        if (const lhal_if_v2_status_t dst = drainAsyncIfPending(); dst != LHAL_IF_V2_OK) {
            return dst;
        }
        const uint16_t x0 = static_cast<uint16_t>(x + _cfg.offset_x);
        const uint16_t x1 = static_cast<uint16_t>(x0 + w - 1u);
        const uint16_t y0 = static_cast<uint16_t>(y + _cfg.offset_y);
        const uint16_t y1 = static_cast<uint16_t>(y0 + h - 1u);

        const uint8_t new_caset[4] = {
            static_cast<uint8_t>(x0 >> 8),
            static_cast<uint8_t>(x0 & 0xFFu),
            static_cast<uint8_t>(x1 >> 8),
            static_cast<uint8_t>(x1 & 0xFFu),
        };
        const uint8_t new_raset[4] = {
            static_cast<uint8_t>(y0 >> 8),
            static_cast<uint8_t>(y0 & 0xFFu),
            static_cast<uint8_t>(y1 >> 8),
            static_cast<uint8_t>(y1 & 0xFFu),
        };

        const bool cache_enabled = (_cfg.window_cache == WindowCache::PerAxis) && (_access_depth > 0u);
        const bool send_caset    = !(cache_enabled && _window_valid && std::memcmp(_caset_buf, new_caset, 4u) == 0);
        const bool send_raset    = !(cache_enabled && _window_valid && std::memcmp(_raset_buf, new_raset, 4u) == 0);

        spi::MasterAccessor& dev = *_dev;
        if (_access_depth == 0u) {
            auto begun = dev.beginAccess();
            if (!begun.has_value()) {
                return static_cast<lhal_if_v2_status_t>(begun.error());
            }
            // beginAccess() runs recoverAccess() first and fails if any Stuck
            // descriptors could not be drained, confirming DMA released `_deferred_stage`.
            releaseDeferredStage();
        }

        if (!send_caset && !send_raset) {
            // Both axes match the active window inside an open Access scope; no new
            // coordinate command is emitted, so no coordinate-phase drain is needed.
            return LHAL_IF_V2_OK;
        }

        // Required invalidation before emitting coordinates; only mark valid after
        // every required command and drainInScope() succeed.
        invalidateWindowCache();
        lhal_if_v2_status_t st = LHAL_IF_V2_OK;
        if (send_caset) {
            std::memcpy(_caset_buf, new_caset, 4u);
            st = sendCmd(dev, kCmdCaset, _caset_buf, 4u);
        }
        if (st == LHAL_IF_V2_OK && send_raset) {
            std::memcpy(_raset_buf, new_raset, 4u);
            st = sendCmd(dev, kCmdRaset, _raset_buf, 4u);
        }
        if (st == LHAL_IF_V2_OK) {
            st = drainInScope(st);
            if (st == LHAL_IF_V2_OK) {
                if (cache_enabled) {
                    _window_valid = true;
                }
                return st;
            }
            if (_access_depth > 0u) {
                return st;
            }
        }
        return endWindow(st);
    }

    lhal_if_v2_status_t endWindow(lhal_if_v2_status_t rv, bool* out_end_failed = nullptr,
                                  bool record_sticky = true) noexcept
    {
        if (_access_depth > 0u) {
            return drainInScope(rv, out_end_failed, record_sticky);
        }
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
                                            size_t bytes, bool async = false) noexcept
    {
        lhal_if_v2_status_t st = beginWindow(x, y, w, h);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        if (async && _access_depth > 0u) {
            // Start synchronously (prior async transfer was joined in beginWindow),
            // return without draining so DMA overlaps caller work until next op / flush / endAccess.
            _async_src.emplace(pixels, bytes);
            auto r = _dev->writeCommandData(kCmdRamWr, *_async_src, bytes);
            if (!r.has_value()) {
                st = static_cast<lhal_if_v2_status_t>(r.error());
                if (!_dev->transferBusy()) {
                    _async_src.reset();
                }
                return recordAccessError(st);
            }
            return LHAL_IF_V2_OK;
        }
        // Keep `src` alive until endWindow() joins the transfer (draining DMA or ending the Access).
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
        out_info->caps =
            LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE | LHAL_IF_V2_DISPLAY_CAP_TRANSFORM | LHAL_IF_V2_DISPLAY_CAP_POWER;
        out_info->align_x = 1u;
        out_info->align_y = 1u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWriteRect(void* ctx, uint64_t token, uint16_t dst_x, uint16_t dst_y,
                                           const lhal_if_v2_image_const_view_t* src, uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (src == nullptr) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLAG_ASYNC)) != 0u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const bool is_async = (flags & LHAL_IF_V2_DISPLAY_FLAG_ASYNC) != 0u;
        if (src->width == 0u || src->height == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (src->data == nullptr || src->format == nullptr || src->stride_bytes == 0) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (!lhal_if_v2_pixel_format_equals(src->format, self->_cfg.native_format)) {
            return self->recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        if (!self->checkRect(dst_x, dst_y, src->width, src->height)) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const uint32_t req_end = static_cast<uint32_t>(src->x) + src->width;
        if (req_end > 65535u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const uint32_t min_src_stride = lhal_if_v2_pixel_row_bytes(src->format, static_cast<uint16_t>(req_end));
        if (detail::absStride(src->stride_bytes) < min_src_stride) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }

        const uint32_t packed_row = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, src->width);
        const bool tightly_packed =
            (src->x == 0u) && (src->stride_bytes > 0) && (static_cast<uint32_t>(src->stride_bytes) == packed_row);

        if (tightly_packed) {
            const uint64_t total_bytes = static_cast<uint64_t>(packed_row) * static_cast<uint64_t>(src->height);
            if (total_bytes > SIZE_MAX) {
                return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
            }
            const uint8_t* ptr = static_cast<const uint8_t*>(src->data) +
                                 static_cast<intptr_t>(src->y) * static_cast<intptr_t>(src->stride_bytes);
            return self->sendWindowAndPixels(dst_x, dst_y, src->width, src->height, ptr,
                                             static_cast<size_t>(total_bytes), is_async);
        }

        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;
        const size_t bpx   = self->_cfg.native_format->bytes_per_pixel;

        if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const uint64_t want = static_cast<uint64_t>(packed_row) * src->height;
            const size_t req    = detail::stagingRequest(want, self->_cfg.temp_alloc_max_bytes, bpx);
            void* p             = req != 0u ? self->acquireStage(req) : nullptr;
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
                    // Join before reusing the staging buffer.
                    if (rv == LHAL_IF_V2_OK) {
                        rv = self->drainInScope(rv);
                    }
                    if (rv != LHAL_IF_V2_OK) {
                        break;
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
                        // Join before reusing the staging buffer.
                        if (rv == LHAL_IF_V2_OK) {
                            rv = self->drainInScope(rv);
                        }
                        if (rv != LHAL_IF_V2_OK) {
                            break;
                        }
                        x_off = static_cast<uint16_t>(x_off + cw);
                    }
                }
            }
            rv = self->endWindow(rv, &end_failed);
        }

        self->finishStageBuffer(borrowed_temp, stage, end_failed, rv == LHAL_IF_V2_OK);
        return rv;
    }

    static lhal_if_v2_status_t opReadRect(void* ctx, uint64_t token, uint16_t, uint16_t,
                                          const lhal_if_v2_image_view_t*) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        return self->recordAccessError(LHAL_IF_V2_UNSUPPORTED);
    }

    static lhal_if_v2_status_t opFillRect(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                          uint32_t raw_color, uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (rect == nullptr || flags != 0u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (!self->checkRect(rect->x, rect->y, rect->w, rect->h)) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }

        const uint8_t bpx = self->_cfg.native_format->bytes_per_pixel;
        uint8_t stack_buf[256];
        uint8_t* stage     = nullptr;
        size_t stage_bytes = 0u;
        bool borrowed_temp = false;

        const uint64_t total_px_u64    = static_cast<uint64_t>(rect->w) * static_cast<uint64_t>(rect->h);
        const uint64_t total_bytes_u64 = total_px_u64 * static_cast<uint64_t>(bpx);
        if (self->_cfg.allocator != nullptr && self->_cfg.temp_alloc_max_bytes != 0u) {
            const size_t req = detail::stagingRequest(total_bytes_u64, self->_cfg.temp_alloc_max_bytes, bpx);
            void* p          = req != 0u ? self->acquireStage(req) : nullptr;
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
        detail::fillPixels(stage, c, bpx, fill_px);

        const size_t period_bytes = fill_px * bpx;
        bool end_failed           = false;
        lhal_if_v2_status_t rv    = self->beginWindow(rect->x, rect->y, rect->w, rect->h);
        if (rv == LHAL_IF_V2_OK) {
            if (self->_use_stream_fill && total_bytes_u64 <= SIZE_MAX) {
                const size_t total_bytes = static_cast<size_t>(total_bytes_u64);
                // Keep `src` alive inside this block until endWindow() joins the transfer.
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
                    // Join before reusing the staging buffer.
                    if (rv == LHAL_IF_V2_OK) {
                        rv = self->drainInScope(rv);
                    }
                    if (rv != LHAL_IF_V2_OK) {
                        break;
                    }
                    rem -= nbytes;
                }
                rv = self->endWindow(rv, &end_failed);
            }
        }

        self->finishStageBuffer(borrowed_temp, stage, end_failed, rv == LHAL_IF_V2_OK);
        return rv;
    }

    static lhal_if_v2_status_t opFlush(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t*, uint32_t timeout_us,
                                       uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if ((flags & ~static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT)) != 0u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (!self->_async_src.has_value()) {
            return LHAL_IF_V2_OK;
        }
        if (timeout_us == 0u) {
            if (self->_dev->transferBusy()) {
                return LHAL_IF_V2_BUSY;
            }
            return self->drainAsyncIfPending();
        }
        if (timeout_us != UINT32_MAX) {
            const uint32_t start = runtime::micros();
            while (self->_dev->transferBusy()) {
                if (static_cast<uint32_t>(runtime::micros() - start) >= timeout_us) {
                    return LHAL_IF_V2_TIMEOUT_ERROR;
                }
            }
        }
        return self->drainAsyncIfPending();
    }

    static lhal_if_v2_status_t opBeginAccess(void* ctx, uint64_t token) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_access_depth > 0u) {
            if (self->_access_sticky_error != LHAL_IF_V2_OK) {
                return self->_access_sticky_error;
            }
            if (self->_access_depth == UINT32_MAX) {
                return LHAL_IF_V2_BUSY;
            }
            ++self->_access_depth;
            return LHAL_IF_V2_OK;
        }
        // Acquire with the accessor's configured wait/exclusion policy (same as
        // a single draw outside a scope).
        auto begun = self->_dev->beginAccess();
        if (!begun.has_value()) {
            return static_cast<lhal_if_v2_status_t>(begun.error());
        }
        // beginAccess() runs recoverAccess() first and fails if any Stuck
        // descriptors could not be drained, confirming DMA released `_deferred_stage`
        // and any retained `_async_src`.
        self->releaseDeferredStage();
        self->_async_src.reset();
        self->_access_depth        = 1u;
        self->_access_sticky_error = LHAL_IF_V2_OK;
        // Required invalidation on outermost Access open: window registers are
        // not assumed preserved across separate Access scopes.
        self->invalidateWindowCache();
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opEndAccess(void* ctx, uint64_t token, uint8_t* out_consumed) noexcept
    {
        if (out_consumed != nullptr) {
            *out_consumed = 0u;
        }
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (self->_access_depth == 0u) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (self->_access_depth > 1u) {
            --self->_access_depth;
            if (out_consumed != nullptr) {
                *out_consumed = 1u;
            }
            return LHAL_IF_V2_OK;
        }
        auto ended = self->_dev->endAccess();
        // Defensive invalidation on outermost Access close (including failed close).
        self->invalidateWindowCache();
        if (self->_dev->inAccess()) {
            // The underlying Access is still open (e.g. called from a Source/Sink
            // callback): keep the nesting count and sticky error so the scope can
            // still be closed later.
            return ended.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_BUSY)
                                     : static_cast<lhal_if_v2_status_t>(ended.error());
        }
        self->_access_depth              = 0u;
        const lhal_if_v2_status_t sticky = self->_access_sticky_error;
        self->_access_sticky_error       = LHAL_IF_V2_OK;
        if (out_consumed != nullptr) {
            *out_consumed = 1u;
        }
        if (ended.has_value()) {
            self->releaseDeferredStage();
            self->_async_src.reset();
        }
        // Prefer the first error observed in the scope over a later close error.
        if (sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        return ended.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                                 : static_cast<lhal_if_v2_status_t>(ended.error());
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return nullptr;
        }
        if (ext_id == detail::kPrivateDeferredStreamExtId && self->streamSupportsDeferred()) {
            static constexpr detail::DeferredStreamExt kDeferredStream{
                [](void* c, uint64_t t) noexcept {
                    auto* disp = checkedStream(c, t);
                    return disp ? disp->_cfg.allocator : nullptr;
                },
                [](void* c, uint64_t t, const lhal_if_v2_image_rect_t& r, data::Source& src,
                   size_t bytes) noexcept -> lhal_if_v2_status_t {
                    auto* disp = checkedStream(c, t);
                    if (!disp) return LHAL_IF_V2_CLOSED;
                    return disp->streamStartWindow(r.x, r.y, r.w, r.h, src, bytes);
                },
                [](void* c, uint64_t t) noexcept {
                    auto* disp = checkedStream(c, t);
                    return disp && disp->streamPumpBusy();
                },
                [](void* c, uint64_t t) noexcept -> result_t<bool> {
                    auto* disp = checkedStream(c, t);
                    if (!disp) return lhal::v2::make_unexpected(error::error_t::CLOSED);
                    return disp->streamWaitStep();
                },
                [](void* c, uint64_t t) noexcept -> lhal_if_v2_status_t {
                    auto* disp = checkedStream(c, t);
                    if (!disp) return LHAL_IF_V2_CLOSED;
                    return disp->streamLastError();
                },
            };

            return &kDeferredStream;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_TRANSFORM) {
            return &kExtTransform;
        }
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_POWER) {
            return &kExtPower;
        }
        // Software and remote buses gain nothing from staged DMA: callers
        // split the rectangle over write_rect() there.
        if (ext_id == LHAL_IF_V2_DISPLAY_EXT_SOURCE && self->_use_stream_fill) {
            return &kExtSource;
        }
        return nullptr;
    }

    static lhal_if_v2_status_t extWriteRectFrom(void* ctx, uint64_t token, const lhal_if_v2_image_rect_t* rect,
                                                lhal_if_v2_pixel_format_t fmt,
                                                const lhal_if_v2_display_pixel_reader_t* reader,
                                                uint32_t flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (rect == nullptr || reader == nullptr || reader->read == nullptr || flags != 0u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (rect->w == 0u || rect->h == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (fmt == nullptr) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (!lhal_if_v2_pixel_format_equals(fmt, self->_cfg.native_format)) {
            return self->recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        if (!self->checkRect(rect->x, rect->y, rect->w, rect->h)) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(self->_cfg.native_format, rect->w);
        if (rect->h > SIZE_MAX / row_bytes) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        const size_t total = static_cast<size_t>(row_bytes) * rect->h;

        // Must outlive endWindow(): the transfer pulls from it until endWindow() joins.
        detail::StagedReaderSource src{*reader, total, self->_cfg.native_format->bytes_per_pixel, self->_cfg.allocator,
                                       self->_cfg.temp_alloc_max_bytes};
        lhal_if_v2_status_t st = self->beginWindow(rect->x, rect->y, rect->w, rect->h);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        auto r                       = self->_dev->writeCommandData(kCmdRamWr, src, total);
        st                           = r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                                                     : static_cast<lhal_if_v2_status_t>(r.error());
        st                           = self->endWindow(st, nullptr, /*record_sticky=*/false);
        lhal_if_v2_status_t final_st = st;
        if (src.readStatus() != LHAL_IF_V2_OK) {
            final_st = src.readStatus();
        } else if (st == LHAL_IF_V2_OK && !src.eof()) {
            final_st = LHAL_IF_V2_BUFFER_UNDERFLOW;
        }
        return self->recordAccessError(final_st);
    }

    static lhal_if_v2_status_t extSetTransform(void* ctx, uint64_t token, uint32_t transform_flags) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        constexpr uint32_t kAll = LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X |
                                  LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y;
        if ((transform_flags & ~kAll) != 0u) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
        }
        if (!detail::supportsPanelTransform(self->_cfg) && transform_flags != 0u) {
            return self->recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        const uint8_t madctl         = self->buildMadCtl(transform_flags);
        const lhal_if_v2_status_t st = self->sendCmdChecked(kCmdMadCtl, &madctl, 1u);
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
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (out_transform_flags == nullptr) {
            return self->recordAccessError(LHAL_IF_V2_INVALID_ARGUMENT);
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
        return self->setDisplayEnabled(on != 0u);
    }

    static lhal_if_v2_status_t extSetSleep(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        return self->setSleep(sleep != 0u);
    }

    static lhal_if_v2_status_t extSetBrightness(void* ctx, uint64_t token, uint16_t level) noexcept
    {
        auto* self = static_cast<PortableSpiDisplay*>(ctx);
        if (self == nullptr || !self->checkToken(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (const lhal_if_v2_status_t sticky = self->stickyAccessError(); sticky != LHAL_IF_V2_OK) {
            return sticky;
        }
        if (self->_cfg.brightness.valid()) {
            const lhal_if_v2_status_t st = self->_cfg.brightness.setLevel(level);
            if (st == LHAL_IF_V2_OK) {
                return st;
            }
            // Do not report provider closure as display-handle closure.
            const lhal_if_v2_status_t mapped = (st == LHAL_IF_V2_CLOSED) ? LHAL_IF_V2_IO_ERROR : st;
            return self->recordAccessError(mapped);
        }
        if (!self->_has_bl) {
            return self->recordAccessError(LHAL_IF_V2_UNSUPPORTED);
        }
        const bool on = (level > 0u) ? self->_cfg.bl_active_high : !self->_cfg.bl_active_high;
        self->_bl_pin.write(on);
        return LHAL_IF_V2_OK;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &PortableSpiDisplay::opGetInfo,     &PortableSpiDisplay::opWriteRect, &PortableSpiDisplay::opReadRect,
        &PortableSpiDisplay::opFillRect,    &PortableSpiDisplay::opFlush,     &PortableSpiDisplay::opQueryExt,
        &PortableSpiDisplay::opBeginAccess, &PortableSpiDisplay::opEndAccess,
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

    static constexpr lhal_if_v2_display_ext_source_t kExtSource = {
        &PortableSpiDisplay::extWriteRectFrom,
    };

    spi::BusHandle _bus{};
    spi::MasterAccessConfig _access_cfg{};
    std::optional<spi::MasterAccessor> _dev{};
    SpiPanelConfig _cfg = SpiPanelConfig::withDcBit(0u, 0u);
    uint8_t _caset_buf[4]{};
    uint8_t _raset_buf[4]{};
    bool _window_valid     = false;
    gpio::GPIOGroup* _gpio = nullptr;
    std::shared_ptr<void> _resources_lifetime;  // the bus domain's resources, while held
    gpio::Pin _rst_pin{};
    gpio::Pin _bl_pin{};
    bool _has_rst                            = false;
    bool _has_bl                             = false;
    bool _use_stream_fill                    = false;
    uint64_t _token                          = 0u;
    uint32_t _transform                      = LHAL_IF_V2_DISPLAY_TRANSFORM_NONE;
    uint32_t _access_depth                   = 0u;
    lhal_if_v2_status_t _access_sticky_error = LHAL_IF_V2_OK;
    void* _stage                             = nullptr;
    size_t _stage_capacity                   = 0;
    void* _deferred_stage                    = nullptr;
    std::optional<BorrowedDmaSource> _async_src{};
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_SPI_DISPLAY_HPP_
