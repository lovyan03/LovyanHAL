// SPDX-License-Identifier: MIT
//
// Platform-independent SPI display device configuration.
// Separate from SPI bus configuration (`lhal::v2::spi::BusConfig`) so a single
// `lhal::v2::spi::BusHandle` can be shared across a display and other SPI
// peripherals (SD card, sensors, etc.).
#ifndef LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_
#define LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_

#include "../../../../lhal_if/v2/image/display.hpp"
#include "backlight.hpp"
#include "../gpio/group.hpp"
#include "../memory/allocator.hpp"
#include "../spi/spi.hpp"
#include "../types.hpp"

#include <cstddef>
#include <cstdint>

namespace lhal::v2::display {

/// Window coordinate (CASET/RASET) caching policy inside an Access scope.
/// Any value other than `PerAxis` disables caching.
enum class WindowCache : uint8_t {
    /// Always emit both CASET and RASET on every window. Safe default for panels
    /// or custom `init_cmds` controllers that require full window setup every time.
    Disabled = 0u,
    /// Within an open Access scope, omit CASET or RASET independently when that
    /// axis matches the previous window. Requires MIPI DCS controllers that retain
    /// CASET/RASET and reset the address pointer to `(SC, SP)` on each RAMWR
    /// (e.g. ILI9341 / ILI9342 / ST7789).
    PerAxis = 1u,
};

/// Device-level configuration for a command-mode SPI LCD panel (MIPI DCS /
/// ST7789 / ILI9342C / ILI9341 compatible).
///
/// The SPI bus itself (SCLK/MOSI/MISO) is configured and acquired separately via
/// `Hal::SPI.acquire(spi::BusConfig)` and passed to `begin(bus, cfg)`.
///
/// Construct with `SpiPanelConfig::withDcPin(pin_dc, width, height)` for a
/// 4-wire panel (dedicated D/C GPIO), or with
/// `SpiPanelConfig::withDcBit(width, height)` for a 3-wire panel that carries
/// D/C in-band as the 9th data bit.
struct SpiPanelConfig {
    SpiPanelConfig() = delete;

    /// 4-wire SPI panel configuration (dedicated D/C GPIO pin).
    static SpiPanelConfig withDcPin(types::gpio_number_t pin_dc_, uint16_t width_, uint16_t height_) noexcept
    {
        return SpiPanelConfig(pin_dc_, spi::DcMode::Pin, width_, height_);
    }

    /// 3-wire SPI panel configuration (D/C carried in-band as the 9th bit; no D/C pin).
    static SpiPanelConfig withDcBit(uint16_t width_, uint16_t height_) noexcept
    {
        return SpiPanelConfig(-1, spi::DcMode::Bit, width_, height_);
    }

    types::gpio_number_t pin_cs = -1;   ///< Chip select GPIO (-1 if tied low / external)
    types::gpio_number_t pin_dc;        ///< Data/Command GPIO (required when `dc_mode == spi::DcMode::Pin`; -1 for Bit)
    spi::DcMode dc_mode;                ///< D/C signaling mode (`Pin` for 4-wire, `Bit` for 9-bit 3-wire)
    types::gpio_number_t pin_rst = -1;  ///< Hardware reset GPIO (-1 if unused)
    types::gpio_number_t pin_bl  = -1;  ///< Backlight enable GPIO (-1 if unused)

    uint32_t freq_hz = 40000000u;  ///< SPI clock frequency in Hz
    uint8_t spi_mode = 0u;         ///< SPI mode (0..3)

    uint16_t width;                                                                 ///< Physical panel width in pixels
    uint16_t height;                                                                ///< Physical panel height in pixels
    uint16_t offset_x                       = 0u;                                   ///< Panel GRAM column offset
    uint16_t offset_y                       = 0u;                                   ///< Panel GRAM row offset
    lhal_if_v2_pixel_format_t native_format = lhal_if_v2_pixel_format_rgb565_be();  ///< RGB565 BE red is raw 0x00F8.

    bool bgr_order      = false;  ///< True for BGR subpixel order (MADCTL bit 3)
    bool invert_color   = false;  ///< True to issue INVON (0x21) instead of INVOFF (0x20)
    bool bl_active_high = true;   ///< True if backlight turns on with logic HIGH

    /// Optional custom initialization command table (NULL uses default MIPI DCS
    /// sequence: SWRESET -> SLPOUT -> COLMOD -> MADCTL -> INV -> DISPON).
    /// Format per entry: [param_len, cmd, param0, ..., param_{len-1}]; terminated
    /// by param_len == 0xFF. (param_len bit 7 = 0x80 requests a 120 ms delay after).
    const uint8_t* init_cmds = nullptr;

    /// Allocator for temporary DMA/packing staging (`usage_t::Temp`).
    /// An explicit allocator must remain alive through end() or display destruction.
    /// NULL selects the allocator of the resource domain the bus passed to
    /// `begin()` belongs to (none for a remote bus). Staging falls back to a
    /// small stack buffer when an allocation fails or when
    /// `temp_alloc_max_bytes` is 0.
    lhal::v2::memory::Allocator* allocator = nullptr;
    /// Cap for one temporary staging allocation. 0 never allocates (stack staging only).
    /// Drawing from a data::Source holds up to two of them at a time.
    size_t temp_alloc_max_bytes = 4096u;

    /// GPIO group that drives RST / BL. NULL selects the GPIO group of the
    /// resource domain the bus passed to `begin()` belongs to, so the panel's
    /// control pins resolve on the same device as its SPI pins (never on the
    /// default Hal's when the bus belongs to another domain). Set it when
    /// RST / BL sit on another group (an I/O expander, for example), and for
    /// a remote bus, which carries no local resources: there `begin()` returns
    /// INVALID_ARGUMENT for RST / BL without a group.
    lhal::v2::gpio::GPIOGroup* gpio = nullptr;

    /// Optional independent backlight handle wired through EXT_POWER::set_brightness().
    /// Mutually exclusive with `pin_bl >= 0` (setting both returns INVALID_ARGUMENT).
    /// When used, `begin()` does not turn the backlight on and `end()` does not turn it
    /// off; callers control power-on/off timing directly or via EXT_POWER::set_brightness().
    BacklightHandle backlight{};

    /// Hint for async-capable backends (e.g. ESP-IDF esp_lcd SPI transaction queue depth).
    uint8_t trans_queue_depth = 10u;

    /// Window coordinate (CASET/RASET) caching policy inside an Access scope.
    /// Defaults to Disabled for compatibility with controllers that require
    /// full window re-issue on every write.
    WindowCache window_cache = WindowCache::Disabled;

    SpiPanelConfig& setPinCs(types::gpio_number_t v) & noexcept
    {
        pin_cs = v;
        return *this;
    }
    SpiPanelConfig setPinCs(types::gpio_number_t v) && noexcept
    {
        pin_cs = v;
        return *this;
    }

    SpiPanelConfig& setPinRst(types::gpio_number_t v) & noexcept
    {
        pin_rst = v;
        return *this;
    }
    SpiPanelConfig setPinRst(types::gpio_number_t v) && noexcept
    {
        pin_rst = v;
        return *this;
    }

    SpiPanelConfig& setPinBl(types::gpio_number_t v) & noexcept
    {
        pin_bl = v;
        return *this;
    }
    SpiPanelConfig setPinBl(types::gpio_number_t v) && noexcept
    {
        pin_bl = v;
        return *this;
    }

    SpiPanelConfig& setFreqHz(uint32_t v) & noexcept
    {
        freq_hz = v;
        return *this;
    }
    SpiPanelConfig setFreqHz(uint32_t v) && noexcept
    {
        freq_hz = v;
        return *this;
    }

    SpiPanelConfig& setSpiMode(uint8_t v) & noexcept
    {
        spi_mode = v;
        return *this;
    }
    SpiPanelConfig setSpiMode(uint8_t v) && noexcept
    {
        spi_mode = v;
        return *this;
    }

    SpiPanelConfig& setOffset(uint16_t x, uint16_t y) & noexcept
    {
        offset_x = x;
        offset_y = y;
        return *this;
    }
    SpiPanelConfig setOffset(uint16_t x, uint16_t y) && noexcept
    {
        offset_x = x;
        offset_y = y;
        return *this;
    }

    SpiPanelConfig& setOffsetX(uint16_t v) & noexcept
    {
        offset_x = v;
        return *this;
    }
    SpiPanelConfig setOffsetX(uint16_t v) && noexcept
    {
        offset_x = v;
        return *this;
    }

    SpiPanelConfig& setOffsetY(uint16_t v) & noexcept
    {
        offset_y = v;
        return *this;
    }
    SpiPanelConfig setOffsetY(uint16_t v) && noexcept
    {
        offset_y = v;
        return *this;
    }

    SpiPanelConfig& setNativeFormat(lhal_if_v2_pixel_format_t v) & noexcept
    {
        native_format = v;
        return *this;
    }
    SpiPanelConfig setNativeFormat(lhal_if_v2_pixel_format_t v) && noexcept
    {
        native_format = v;
        return *this;
    }

    SpiPanelConfig& setBgrOrder(bool v) & noexcept
    {
        bgr_order = v;
        return *this;
    }
    SpiPanelConfig setBgrOrder(bool v) && noexcept
    {
        bgr_order = v;
        return *this;
    }

    SpiPanelConfig& setInvertColor(bool v) & noexcept
    {
        invert_color = v;
        return *this;
    }
    SpiPanelConfig setInvertColor(bool v) && noexcept
    {
        invert_color = v;
        return *this;
    }

    SpiPanelConfig& setBlActiveHigh(bool v) & noexcept
    {
        bl_active_high = v;
        return *this;
    }
    SpiPanelConfig setBlActiveHigh(bool v) && noexcept
    {
        bl_active_high = v;
        return *this;
    }

    SpiPanelConfig& setInitCmds(const uint8_t* v) & noexcept
    {
        init_cmds = v;
        return *this;
    }
    SpiPanelConfig setInitCmds(const uint8_t* v) && noexcept
    {
        init_cmds = v;
        return *this;
    }

    // Intentionally named withAllocator (not set-prefixed) to stay distinct
    // from removed runtime allocator-rebind hooks.
    SpiPanelConfig& withAllocator(lhal::v2::memory::Allocator* v) & noexcept
    {
        allocator = v;
        return *this;
    }
    SpiPanelConfig withAllocator(lhal::v2::memory::Allocator* v) && noexcept
    {
        allocator = v;
        return *this;
    }

    SpiPanelConfig& setTempAllocMaxBytes(size_t v) & noexcept
    {
        temp_alloc_max_bytes = v;
        return *this;
    }
    SpiPanelConfig setTempAllocMaxBytes(size_t v) && noexcept
    {
        temp_alloc_max_bytes = v;
        return *this;
    }

    SpiPanelConfig& setGpio(lhal::v2::gpio::GPIOGroup* v) & noexcept
    {
        gpio = v;
        return *this;
    }
    SpiPanelConfig setGpio(lhal::v2::gpio::GPIOGroup* v) && noexcept
    {
        gpio = v;
        return *this;
    }

    SpiPanelConfig& setBacklight(BacklightHandle v) & noexcept
    {
        backlight = v;
        return *this;
    }
    SpiPanelConfig setBacklight(BacklightHandle v) && noexcept
    {
        backlight = v;
        return *this;
    }

    SpiPanelConfig& setTransQueueDepth(uint8_t v) & noexcept
    {
        trans_queue_depth = v;
        return *this;
    }
    SpiPanelConfig setTransQueueDepth(uint8_t v) && noexcept
    {
        trans_queue_depth = v;
        return *this;
    }

    SpiPanelConfig& setWindowCache(WindowCache v) & noexcept
    {
        window_cache = v;
        return *this;
    }
    SpiPanelConfig setWindowCache(WindowCache v) && noexcept
    {
        window_cache = v;
        return *this;
    }

private:
    SpiPanelConfig(types::gpio_number_t pin_dc_, spi::DcMode dc_mode_, uint16_t width_, uint16_t height_) noexcept
        : pin_dc(pin_dc_), dc_mode(dc_mode_), width(width_), height(height_)
    {
    }
};

namespace detail {
inline bool validPanelBounds(const SpiPanelConfig& cfg) noexcept
{
    return cfg.width <= 65535u - cfg.offset_x && cfg.height <= 65535u - cfg.offset_y;
}

// A fixed GRAM gap cannot be remapped without the rotated panel geometry.
inline bool supportsPanelTransform(const SpiPanelConfig& cfg) noexcept
{
    return cfg.offset_x == 0u && cfg.offset_y == 0u;
}
}  // namespace detail
}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_SPI_PANEL_CONFIG_HPP_
