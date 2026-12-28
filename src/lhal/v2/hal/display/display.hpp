// SPDX-License-Identifier: MIT
//
// Platform-independent display entry header.
// Selects the highest-throughput backend available on the current platform
// while exposing an identical `SpiDisplay::begin(spi::BusHandle, SpiPanelConfig)`
// interface across ESP-IDF (`esp_lcd`) and non-ESP-IDF MCUs (`PortableSpiDisplay`).
#ifndef LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_
#define LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_

#include "aligned_framebuffer.hpp"
#include "backlight.hpp"
#include "blitter.hpp"
#include "copy_rect.hpp"
#include "framebuffer.hpp"
#include "spi_display.hpp"
#include "spi_panel_config.hpp"
#include "strip_session.hpp"
#include "write_rect_source.hpp"

// When defined, LHAL_CONFIG_DISPLAY_ESP_LCD must have a numeric value of 0 or 1.
#ifndef LHAL_CONFIG_DISPLAY_ESP_LCD
#define LHAL_CONFIG_DISPLAY_ESP_LCD 1
#endif

// The esp_lcd backend is used only when the application's build provides the
// esp_lcd component (an ESP-IDF component that does not REQUIRE it, for one,
// does not); otherwise SpiDisplay is the portable provider. Note that on
// ESP32-P4, the HAL component's CMakeLists.txt automatically adds `esp_lcd` to
// `REQUIRES` (for MIPI-DSI board support), so `SpiDisplay` defaults to
// `EspLcdSpiDisplay` on ESP32-P4 unless `LHAL_CONFIG_DISPLAY_ESP_LCD` is set
// to 0 or `LHAL_V2_DISABLE_ESP_LCD` is defined. The choice is made per
// translation unit: when several components share a type that holds a
// SpiDisplay, give them all esp_lcd or set LHAL_CONFIG_DISPLAY_ESP_LCD to 0 for
// all, so the type has one layout.
#if defined(ESP_PLATFORM) && LHAL_CONFIG_DISPLAY_ESP_LCD && !defined(LHAL_V2_DISABLE_ESP_LCD) && defined(__has_include)
#if __has_include(<esp_lcd_panel_ops.h>) && __has_include(<esp_lcd_io_spi.h>) && \
    __has_include(<esp_lcd_panel_vendor.h>) && __has_include(<esp_lcd_panel_io.h>)
#include "../../variants/frameworks/espidf/hal/display/esp_lcd_spi_display.hpp"
#endif
#endif

namespace lhal::v2::display {

using lhal_if::v2::BlitterHandle;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

#if defined(LHAL_V2_HAS_ESP_LCD_SPI_PANEL) && LHAL_CONFIG_DISPLAY_ESP_LCD && !defined(LHAL_V2_DISABLE_ESP_LCD)
/// Platform-default SPI display (ESP-IDF `esp_lcd` sharing `spi::BusHandle`).
using SpiDisplay = lhal::v2::variants::frameworks::espidf::display::EspLcdSpiDisplay;
#else
/// Platform-default SPI display (portable `lhal::v2::spi::MasterAccessor`).
using SpiDisplay = PortableSpiDisplay;
#endif

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_DISPLAY_HPP_
