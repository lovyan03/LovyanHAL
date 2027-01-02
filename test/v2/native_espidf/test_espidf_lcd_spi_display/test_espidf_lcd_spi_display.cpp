// SPDX-License-Identifier: MIT
// Native fake tests for EspLcdSpiDisplay (Mode::EspLcd and Mode::Portable paths).
#include <LovyanHAL_v2.hpp>
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "support/gtest_watchdog.hpp"

// Enable the ESP-IDF esp_lcd SPI panel header locally after the native public
// surface has been loaded so the product TU layout is untouched.
#define ESP_PLATFORM 1
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_spi_display.hpp>
#undef ESP_PLATFORM

struct esp_lcd_panel_io_t {
    esp_lcd_spi_bus_handle_t bus = 0;
    esp_lcd_panel_io_spi_config_t cfg{};
};

struct esp_lcd_panel_t {
    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_dev_config_t cfg{};
    bool reset_called = false;
    bool init_called  = false;
    bool disp_on      = false;
    bool sleep_mode   = false;
    bool invert_color = false;
    int gap_x         = 0;
    int gap_y         = 0;
    bool swap_xy      = false;
    bool mirror_x     = false;
    bool mirror_y     = false;
};

namespace {

struct FakeEspLcdSpiState {
    int io_created           = 0;
    int io_active            = 0;
    int panel_created        = 0;
    int panel_active         = 0;
    bool fail_new_io         = false;
    bool fail_new_panel      = false;
    bool fail_panel_init     = false;
    bool fail_tx_param       = false;
    bool fail_tx_color       = false;
    bool auto_complete_color = true;
    uint32_t last_panel_bpp  = 0u;
    int tx_param_calls       = 0;
    int tx_color_calls       = 0;
    std::vector<int> tx_param_cmds;
    std::vector<int> tx_color_cmds;
    std::vector<uint8_t> color_bytes;

    void reset()
    {
        io_created          = 0;
        io_active           = 0;
        panel_created       = 0;
        panel_active        = 0;
        fail_new_io         = false;
        fail_new_panel      = false;
        fail_panel_init     = false;
        fail_tx_param       = false;
        fail_tx_color       = false;
        auto_complete_color = true;
        last_panel_bpp      = 0u;
        tx_param_calls      = 0;
        tx_color_calls      = 0;
        tx_param_cmds.clear();
        tx_color_cmds.clear();
        color_bytes.clear();
    }
};

FakeEspLcdSpiState g_esp;

}  // namespace

extern "C" {

esp_err_t esp_lcd_new_panel_io_spi(esp_lcd_spi_bus_handle_t bus, const esp_lcd_panel_io_spi_config_t* io_config,
                                   esp_lcd_panel_io_handle_t* ret_io)
{
    if (g_esp.fail_new_io || io_config == nullptr || ret_io == nullptr) {
        return ESP_FAIL;
    }
    auto* io = new esp_lcd_panel_io_t{};
    io->bus  = bus;
    io->cfg  = *io_config;
    *ret_io  = io;
    ++g_esp.io_created;
    ++g_esp.io_active;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_io_del(esp_lcd_panel_io_handle_t io)
{
    if (io != nullptr) {
        --g_esp.io_active;
        delete io;
    }
    return ESP_OK;
}

esp_err_t esp_lcd_panel_io_tx_param(esp_lcd_panel_io_handle_t, int lcd_cmd, const void*, size_t)
{
    if (g_esp.fail_tx_param) {
        return ESP_FAIL;
    }
    ++g_esp.tx_param_calls;
    g_esp.tx_param_cmds.push_back(lcd_cmd);
    return ESP_OK;
}

esp_err_t esp_lcd_panel_io_tx_color(esp_lcd_panel_io_handle_t io, int lcd_cmd, const void* color, size_t color_size)
{
    if (g_esp.fail_tx_color || io == nullptr) {
        return ESP_FAIL;
    }
    ++g_esp.tx_color_calls;
    g_esp.tx_color_cmds.push_back(lcd_cmd);
    if (color != nullptr && color_size > 0u) {
        const auto* bytes = static_cast<const uint8_t*>(color);
        g_esp.color_bytes.insert(g_esp.color_bytes.end(), bytes, bytes + color_size);
    }
    if (g_esp.auto_complete_color && io->cfg.on_color_trans_done != nullptr) {
        esp_lcd_panel_io_event_data_t ev{};
        io->cfg.on_color_trans_done(io, &ev, io->cfg.user_ctx);
    }
    return ESP_OK;
}

esp_err_t esp_lcd_new_panel_st7789(const esp_lcd_panel_io_handle_t io,
                                   const esp_lcd_panel_dev_config_t* panel_dev_config,
                                   esp_lcd_panel_handle_t* ret_panel)
{
    if (g_esp.fail_new_panel || io == nullptr || panel_dev_config == nullptr || ret_panel == nullptr) {
        return ESP_FAIL;
    }
    auto* p              = new esp_lcd_panel_t{};
    p->io                = io;
    p->cfg               = *panel_dev_config;
    g_esp.last_panel_bpp = panel_dev_config->bits_per_pixel;
    *ret_panel           = p;
    ++g_esp.panel_created;
    ++g_esp.panel_active;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_reset(esp_lcd_panel_handle_t panel)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->reset_called = true;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_init(esp_lcd_panel_handle_t panel)
{
    if (panel == nullptr || g_esp.fail_panel_init) {
        return ESP_FAIL;
    }
    panel->init_called = true;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_del(esp_lcd_panel_handle_t panel)
{
    if (panel != nullptr) {
        --g_esp.panel_active;
        delete panel;
    }
    return ESP_OK;
}

esp_err_t esp_lcd_panel_draw_bitmap(esp_lcd_panel_handle_t panel, int x_start, int y_start, int x_end, int y_end,
                                    const void* color_data)
{
    if (panel == nullptr || panel->io == nullptr || x_end <= x_start || y_end <= y_start) {
        return ESP_ERR_INVALID_ARG;
    }
    const size_t bpp_bytes = (panel->cfg.bits_per_pixel == 18u) ? 3u : 2u;
    const size_t total     = static_cast<size_t>(x_end - x_start) * static_cast<size_t>(y_end - y_start) * bpp_bytes;
    return esp_lcd_panel_io_tx_color(panel->io, 0x2C, color_data, total);
}

esp_err_t esp_lcd_panel_mirror(esp_lcd_panel_handle_t panel, bool mirror_x, bool mirror_y)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->mirror_x = mirror_x;
    panel->mirror_y = mirror_y;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_swap_xy(esp_lcd_panel_handle_t panel, bool swap_axes)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->swap_xy = swap_axes;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_set_gap(esp_lcd_panel_handle_t panel, int x_gap, int y_gap)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->gap_x = x_gap;
    panel->gap_y = y_gap;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_invert_color(esp_lcd_panel_handle_t panel, bool invert_color_data)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->invert_color = invert_color_data;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_on_off(esp_lcd_panel_handle_t panel, bool on_off)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->disp_on = on_off;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_sleep(esp_lcd_panel_handle_t panel, bool sleep)
{
    if (panel == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->sleep_mode = sleep;
    return ESP_OK;
}

}  // extern "C"

namespace {

namespace v2 = lhal::v2;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using v2::display::BrightnessHandle;
using v2::display::BrightnessOps;
using v2::display::SpiPanelConfig;
using v2::variants::frameworks::espidf::display::EspLcdSpiDisplay;

constexpr v2::types::gpio_number_t kPinCs  = 7;
constexpr v2::types::gpio_number_t kPinDc  = 8;
constexpr v2::types::gpio_number_t kPinBl  = 9;
constexpr v2::types::gpio_number_t kPinRst = 10;

class FakeHardwareSpiBus final : public v2::spi::IBus {
    using Context = v2::bus::OperationContext<v2::spi::MasterAccessConfig>;

public:
    explicit FakeHardwareSpiBus(int8_t controller_id) : _controller_id(controller_id)
    {
        _config.setPinClk(18).setPinMosi(23).setPinMiso(19);
    }

    v2::types::backend_kind_t backendKind() const override
    {
        return v2::types::backend_kind_t::Hardware;
    }

    const char* backendName() const override
    {
        return "fake_espidf_hw_spi";
    }

    int8_t controllerId() const override
    {
        return _controller_id;
    }

protected:
    v2::bus::CloseOutcome closeBackend() override
    {
        return v2::bus::CloseOutcome::success();
    }

    v2::result_t<void> beginOperationBackend(Context&) override
    {
        return {};
    }

    v2::result_t<void> endOperationBackend(Context& ctx) override
    {
        ctx.runtime.ending = v2::bus::EndState::Released;
        return {};
    }

    v2::result_t<void> transferBackend(Context& ctx, const v2::spi::TransferDesc&, v2::data::Source* src, size_t tx_len,
                                       v2::data::Sink*, size_t) override
    {
        ctx.runtime.ending = v2::bus::EndState::Released;
        if (src != nullptr && tx_len > 0u) {
            auto span = src->peek(tx_len);
            if (!span.has_value()) {
                return v2::make_unexpected(span.error());
            }
            (void)src->advance(span->size);
        }
        _totals = {tx_len, 0u};
        return {};
    }

    v2::result_t<v2::bus::TransferTotals> waitTransferBackend(Context&) override
    {
        return _totals;
    }

private:
    int8_t _controller_id = 0;
    v2::bus::TransferTotals _totals{};
};

v2::spi::BusHandle registerFakeHwBus(v2::ResourceDomain& domain, int8_t controller_id, v2::types::gpio_number_t clk_pin,
                                     bool bind_resources = true)
{
    auto& reg      = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(
        v2::types::bus_kind_t::SPI, {clk_pin, static_cast<int16_t>(clk_pin + 1), static_cast<int16_t>(clk_pin + 2)});
    auto res = reg.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                                 [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                     auto b = std::make_unique<FakeHardwareSpiBus>(controller_id);
                                     if (bind_resources) {
                                         b->bindLocalResources(domain.localResources());
                                     }
                                     return std::unique_ptr<v2::bus::IBus>(std::move(b));
                                 });
    EXPECT_TRUE(res.has_value());
    return v2::spi::BusHandle{res.value()};
}

bool pinLevel(v2::gpio::GPIOGroup& group, v2::types::gpio_number_t num)
{
    auto pin = group.tryGetPin(num);
    return pin.has_value() && pin->read();
}

SpiPanelConfig baseConfig()
{
    return SpiPanelConfig::withDcPin(kPinDc, 8u, 4u).setPinCs(kPinCs).setPinBl(kPinBl).setPinRst(kPinRst);
}

class EspLcdSpiDisplayTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        g_esp.reset();
        lhal_hostharness::resetSpiMaster();
        lhal_hostharness::fakeSpiMaster().device_added     = true;
        lhal_hostharness::fakeSpiMaster().bus_max_transfer = 4096u;
        lhal_hostharness::gpioHighMask                     = 0u;
    }

    void TearDown() override
    {
        EXPECT_EQ(g_esp.io_active, 0);
        EXPECT_EQ(g_esp.panel_active, 0);
    }
};

TEST_F(EspLcdSpiDisplayTest, ArgumentValidationRejectsConflictingOrIncompleteConfig)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    v2::spi::BusHandle hw_bus      = registerFakeHwBus(domain, 0, 10);
    v2::spi::BusHandle unbound_bus = registerFakeHwBus(domain, 0, 20, /*bind_resources=*/false);

    struct DummyBl {
        uint16_t level = 0u;
    } bl;
    static constexpr BrightnessOps kDummyOps{
        [](void* ctx, uint64_t, uint16_t lvl) noexcept -> lhal_if_v2_status_t {
            static_cast<DummyBl*>(ctx)->level = lvl;
            return LHAL_IF_V2_OK;
        },
        nullptr,
    };

    EspLcdSpiDisplay disp;

    // Both pin_bl and external BrightnessHandle is rejected.
    SpiPanelConfig both_bl = baseConfig();
    both_bl.brightness     = BrightnessHandle{&bl, &kDummyOps, 1u};
    EXPECT_EQ(disp.begin(hw_bus, both_bl), LHAL_IF_V2_INVALID_ARGUMENT);

    // pin_bl >= 0 without any GPIO group (unbound bus + cfg.gpio == nullptr) is rejected.
    EXPECT_EQ(disp.begin(unbound_bus, baseConfig()), LHAL_IF_V2_INVALID_ARGUMENT);

    // Zero dimension and DcMode::None are rejected.
    SpiPanelConfig zero_w = SpiPanelConfig::withDcPin(kPinDc, 0u, 4u);
    EXPECT_EQ(disp.begin(hw_bus, zero_w), LHAL_IF_V2_INVALID_ARGUMENT);
    SpiPanelConfig bad_dc = baseConfig();
    bad_dc.dc_mode        = v2::spi::DcMode::None;
    EXPECT_EQ(disp.begin(hw_bus, bad_dc), LHAL_IF_V2_INVALID_ARGUMENT);

    EXPECT_EQ(g_esp.io_created, 0);
    EXPECT_TRUE(hal.SPI.close(hw_bus).has_value());
    EXPECT_TRUE(hal.SPI.close(unbound_bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST_F(EspLcdSpiDisplayTest, EspLcdModeOwnedBacklightGetSetAndLifecycle)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    v2::spi::BusHandle hw_bus = registerFakeHwBus(domain, 0, 30);

    // 1) Active-high owned pin_bl in Mode::EspLcd.
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = baseConfig();
        cfg.bl_active_high = true;

        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.io_created, 1);
        EXPECT_EQ(g_esp.panel_created, 1);
        EXPECT_EQ(g_esp.last_panel_bpp, 16u);
        EXPECT_TRUE(pinLevel(domain.gpio(), kPinBl));

        DisplayHandle h = disp.handle();
        ASSERT_TRUE(h.valid());
        EXPECT_FALSE(h.hasAccessScope());

        const auto* pwr = h.extPower();
        ASSERT_NE(pwr, nullptr);
        ASSERT_NE(pwr->get_brightness, nullptr);

        uint16_t level = 0u;
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 65535u);
        EXPECT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);

        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 12345u), LHAL_IF_V2_OK);
        EXPECT_TRUE(pinLevel(domain.gpio(), kPinBl));
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 12345u);

        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 0u);

        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 40000u), LHAL_IF_V2_OK);
        EXPECT_TRUE(pinLevel(domain.gpio(), kPinBl));
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 40000u);

        lhal_hostharness::gpioConfigCalledMask = 0u;
        disp.end();
        EXPECT_FALSE(disp.handle().valid());
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));
        EXPECT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_CLOSED);
        EXPECT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_CLOSED);
        EXPECT_EQ(g_esp.io_active, 0);
        EXPECT_EQ(g_esp.panel_active, 0);
        // CS and DC pins were restored to idle output HIGH on end().
        const uint64_t expected_idle_mask =
            (1ULL << static_cast<unsigned>(kPinCs)) | (1ULL << static_cast<unsigned>(kPinDc));
        EXPECT_EQ(lhal_hostharness::gpioConfigCalledMask & expected_idle_mask, expected_idle_mask);
        EXPECT_EQ(lhal_hostharness::gpioHighMask & expected_idle_mask, expected_idle_mask);
    }

    // 2) Active-low owned pin_bl in Mode::EspLcd.
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = baseConfig();
        cfg.bl_active_high = false;

        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));  // active-low ON -> LOW

        DisplayHandle h = disp.handle();
        const auto* pwr = h.extPower();
        ASSERT_NE(pwr, nullptr);
        uint16_t level = 0u;
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 65535u);

        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
        EXPECT_TRUE(pinLevel(domain.gpio(), kPinBl));  // active-low OFF -> HIGH
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_OK);
        EXPECT_EQ(level, 0u);

        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 100u), LHAL_IF_V2_OK);
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));

        disp.end();
        EXPECT_TRUE(pinLevel(domain.gpio(), kPinBl));  // turned off on end()
    }

    // 3) No pin_bl -> set_brightness / get_brightness report UNSUPPORTED.
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = SpiPanelConfig::withDcPin(kPinDc, 8u, 4u).setPinCs(kPinCs);
        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        const auto* pwr = h.extPower();
        ASSERT_NE(pwr, nullptr);
        uint16_t level = 0xBEEFu;
        EXPECT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 1000u), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &level), LHAL_IF_V2_UNSUPPORTED);
        disp.end();
    }

    EXPECT_TRUE(hal.SPI.close(hw_bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST_F(EspLcdSpiDisplayTest, EspLcdModeTransfer24BitAndInitFailureRollback)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    v2::spi::BusHandle hw_bus = registerFakeHwBus(domain, 0, 40);

    // 24-bit format maps to 18 bpp for ST7789 and transfers via sendWindow().
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = baseConfig().setNativeFormat(lhal_if_v2_pixel_format_rgb888());
        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.last_panel_bpp, 18u);

        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 4u, 2u}, 0x112233u), LHAL_IF_V2_OK);
        ASSERT_GE(g_esp.tx_param_cmds.size(), 2u);
        EXPECT_EQ(g_esp.tx_param_cmds[0], 0x2A);
        EXPECT_EQ(g_esp.tx_param_cmds[1], 0x2B);
        ASSERT_GE(g_esp.tx_color_cmds.size(), 1u);
        EXPECT_EQ(g_esp.tx_color_cmds[0], 0x2C);
        EXPECT_EQ(g_esp.color_bytes.size(), 4u * 2u * 3u);

        std::array<uint8_t, 2 * 2 * 3> px{};
        px.fill(0x5Au);
        ImageConstView view(px.data(), lhal_if_v2_pixel_format_rgb888(), 2u, 2u);
        g_esp.color_bytes.clear();
        ASSERT_EQ(h.writeRect(1u, 1u, view), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.color_bytes.size(), px.size());
        disp.end();
    }

    // Rollback on SDK initialization failures leaves no active resources or lit BL.
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = baseConfig();

        g_esp.fail_new_io = true;
        EXPECT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_IO_ERROR);
        g_esp.fail_new_io = false;
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));

        lhal_hostharness::fakeSpiMaster().bus_max_transfer = 128u;  // < kStackFaceBytes (256)
        EXPECT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_IO_ERROR);
        lhal_hostharness::fakeSpiMaster().bus_max_transfer = 4096u;
        EXPECT_EQ(g_esp.io_active, 0);

        g_esp.fail_new_panel = true;
        EXPECT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_IO_ERROR);
        g_esp.fail_new_panel = false;
        EXPECT_EQ(g_esp.io_active, 0);
        EXPECT_EQ(g_esp.panel_active, 0);

        g_esp.fail_panel_init = true;
        EXPECT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_IO_ERROR);
        g_esp.fail_panel_init = false;
        EXPECT_EQ(g_esp.io_active, 0);
        EXPECT_EQ(g_esp.panel_active, 0);
        EXPECT_FALSE(pinLevel(domain.gpio(), kPinBl));
    }

    EXPECT_TRUE(hal.SPI.close(hw_bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST_F(EspLcdSpiDisplayTest, PortableFallbackConditions)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    v2::spi::BusHandle hw_bus = registerFakeHwBus(domain, 0, 50);

    // 1) External BrightnessHandle falls back to Mode::Portable and delegates get_brightness().
    {
        struct ExtBl {
            uint16_t level = 7777u;
        } ext_bl;
        static constexpr BrightnessOps kExtOps{
            [](void* ctx, uint64_t, uint16_t lvl) noexcept -> lhal_if_v2_status_t {
                static_cast<ExtBl*>(ctx)->level = lvl;
                return LHAL_IF_V2_OK;
            },
            [](void* ctx, uint64_t, uint16_t* out_lvl) noexcept -> lhal_if_v2_status_t {
                if (out_lvl == nullptr) {
                    return LHAL_IF_V2_INVALID_ARGUMENT;
                }
                *out_lvl = static_cast<ExtBl*>(ctx)->level;
                return LHAL_IF_V2_OK;
            },
        };

        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = SpiPanelConfig::withDcPin(kPinDc, 8u, 4u)
                                 .setPinCs(kPinCs)
                                 .setBrightness(BrightnessHandle{&ext_bl, &kExtOps, 1u});
        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.io_created, 0);
        DisplayHandle h = disp.handle();
        ASSERT_TRUE(h.valid());
        EXPECT_TRUE(h.hasAccessScope());

        const auto* pwr = h.extPower();
        ASSERT_NE(pwr, nullptr);
        uint16_t got = 0u;
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &got), LHAL_IF_V2_OK);
        EXPECT_EQ(got, 7777u);
        ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 55555u), LHAL_IF_V2_OK);
        ASSERT_EQ(pwr->get_brightness(h.raw.ctx, h.raw.token, &got), LHAL_IF_V2_OK);
        EXPECT_EQ(got, 55555u);
        disp.end();
    }

    // 2) Custom init_cmds falls back to Mode::Portable ({len, cmd, ..., 0xFF}).
    {
        static const uint8_t kCustomInit[] = {0x00u, 0x01u, 0xFFu};
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = baseConfig().setInitCmds(kCustomInit);
        ASSERT_EQ(disp.begin(hw_bus, cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.io_created, 0);
        EXPECT_TRUE(disp.handle().hasAccessScope());
        disp.end();
    }

    // 3) Software SPI bus (non-Hardware backend) falls back to Mode::Portable.
    {
        v2::spi::BusConfig sw_cfg{};
        sw_cfg.pin_clk  = 4;
        sw_cfg.pin_mosi = 5;
        sw_cfg.pin_miso = 6;
        auto sw_bus     = hal.SPI.acquire(sw_cfg);
        ASSERT_TRUE(sw_bus.has_value());

        EspLcdSpiDisplay disp;
        ASSERT_EQ(disp.begin(sw_bus.value(), baseConfig()), LHAL_IF_V2_OK);
        EXPECT_EQ(g_esp.io_created, 0);
        EXPECT_TRUE(disp.handle().hasAccessScope());
        disp.end();
        EXPECT_TRUE(hal.SPI.close(sw_bus.value()).has_value());
    }

    // 4) DcMode::Bit bypasses Mode::EspLcd (delegated to PortableSpiDisplay).
    {
        EspLcdSpiDisplay disp;
        SpiPanelConfig cfg = SpiPanelConfig::withDcBit(8u, 4u).setPinCs(kPinCs);
        const auto st      = disp.begin(hw_bus, cfg);
        EXPECT_EQ(g_esp.io_created, 0);
        if (st == LHAL_IF_V2_OK) {
            EXPECT_TRUE(disp.handle().hasAccessScope());
            disp.end();
        }
    }

    EXPECT_TRUE(hal.SPI.close(hw_bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
