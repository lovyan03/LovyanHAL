// SPDX-License-Identifier: MIT
//
// SpiPanelConfig leaves `gpio` / `allocator` NULL by default: the panel then
// uses the GPIO group and allocator of the resource domain its SPI bus
// belongs to (never the default Hal's when the bus belongs to another one).
// The native software SPI backend drives the stub GPIO port, so the panel's
// command traffic succeeds without a device. Every locally bound domain
// reaches the same stub pins, so which domain a panel uses is told apart by
// its allocator's temp-release count.
#include <LovyanHAL_v2.hpp>
#include <lhal/v2/hal/display/aligned_framebuffer.hpp>
#include <lhal/v2/drivers/display/co5300.hpp>
#include <lhal/v2/drivers/display/ili9342e.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <type_traits>

static_assert(!std::is_default_constructible_v<lhal::v2::display::SpiPanelConfig>,
              "SpiPanelConfig requires explicit D/C mode and dimensions");
static_assert(!std::is_constructible_v<lhal::v2::display::SpiPanelConfig, int, int, int>,
              "SpiPanelConfig must not allow ambiguous 3-arg positional construction");
static_assert(std::is_same_v<lhal::v2::display::DisplayHandle, lhal_if::v2::DisplayHandle>,
              "display::DisplayHandle must re-export lhal_if::v2::DisplayHandle");
static_assert(std::is_same_v<lhal::v2::display::ImageView, lhal_if::v2::ImageView>,
              "display::ImageView must re-export lhal_if::v2::ImageView");
static_assert(std::is_same_v<lhal::v2::display::ImageConstView, lhal_if::v2::ImageConstView>,
              "display::ImageConstView must re-export lhal_if::v2::ImageConstView");

namespace {
namespace v2 = lhal::v2;
using v2::display::PortableSpiDisplay;
using v2::display::SpiPanelConfig;

constexpr v2::types::gpio_number_t kBl  = 9;
constexpr v2::types::gpio_number_t kRst = 10;

v2::spi::BusConfig busPins(void)
{
    v2::spi::BusConfig cfg;
    cfg.pin_clk  = 4;
    cfg.pin_mosi = 5;
    cfg.pin_miso = 6;
    return cfg;
}

SpiPanelConfig panel(void)
{
    return SpiPanelConfig::withDcPin(8, 4u, 4u).setPinCs(7).setPinBl(kBl).setPinRst(kRst);
}

bool level(v2::gpio::GPIOGroup& group, v2::types::gpio_number_t num)
{
    auto pin = group.tryGetPin(num);
    return pin.has_value() && pin->read();
}

// A strided (non-tightly packed) write goes through the staging buffer.
lhal_if_v2_status_t stridedWrite(PortableSpiDisplay& disp)
{
    std::array<uint8_t, 4u * 2u * 8u> px{};
    lhal_if::v2::ImageConstView view(px.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 4u, 8u * 2u);
    return disp.handle().writeRect(0u, 0u, view);
}

}  // namespace

TEST(SpiPanelResources, PanelGapBoundsAndTransforms)
{
    auto cfg = panel();
    EXPECT_TRUE(v2::display::detail::supportsPanelTransform(cfg));
    cfg.setOffset(65531u, 65531u);
    EXPECT_TRUE(v2::display::detail::validPanelBounds(cfg));
    EXPECT_FALSE(v2::display::detail::supportsPanelTransform(cfg));
    EXPECT_FALSE(v2::display::detail::validPanelBounds(cfg.setOffset(65532u, 0u)));
    EXPECT_FALSE(v2::display::detail::validPanelBounds(cfg.setOffset(0u, 65532u)));
}

TEST(SpiPanelResources, UnsetGpioAndAllocatorComeFromTheBusDomain)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    const size_t releases_before = domain.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), panel()), LHAL_IF_V2_OK);

    // RST / BL without a GPIO group used to be INVALID_ARGUMENT.
    EXPECT_TRUE(level(domain.gpio(), kBl));

    const size_t default_before = v2::getLovyan_Hal().Memory.tempReleaseCount();
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_EQ(domain.memory().tempReleaseCount(), releases_before + 1);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_EQ(domain.memory().tempReleaseCount(), releases_before + 2);
    disp.end();
    EXPECT_EQ(domain.memory().tempReleaseCount(), releases_before + 2);
    EXPECT_EQ(v2::getLovyan_Hal().Memory.tempReleaseCount(), default_before);
    EXPECT_FALSE(level(domain.gpio(), kBl));
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, ExplicitAllocatorIsKept)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    v2::ResourceDomain other;
    v2::Hal other_hal{other};
    ASSERT_TRUE(other_hal.begin().has_value());

    SpiPanelConfig cfg        = panel();
    cfg.allocator             = &other.memory();
    const size_t bus_before   = domain.memory().tempReleaseCount();
    const size_t other_before = other.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_EQ(other.memory().tempReleaseCount(), other_before + 1);
    disp.end();
    EXPECT_EQ(other.memory().tempReleaseCount(), other_before + 1);
    EXPECT_EQ(domain.memory().tempReleaseCount(), bus_before);
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
    EXPECT_TRUE(other_hal.end().has_value());
}

TEST(SpiPanelResources, FallbackStageReusedUntilEnd)
{
    static size_t allocated, freed;
    allocated = freed = 0;
    v2::memory::Allocator alloc{v2::memory::FallbackOps{[](size_t size, v2::memory::usage_t) {
                                                            ++allocated;
                                                            return std::malloc(size);
                                                        },
                                                        [](void* p) {
                                                            if (p) ++freed;
                                                            std::free(p);
                                                        }}};
    v2::memory::TempBuffer held{alloc, alloc.tempPoolSize()};
    ASSERT_TRUE(alloc.isTempPoolAllocation(held.data()));
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    auto begun = hal.begin();
    ASSERT_TRUE(begun.has_value()) << v2::error::toString(begun.error());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value()) << v2::error::toString(bus.error());
    auto cfg      = panel();
    cfg.allocator = &alloc;
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
    EXPECT_EQ(allocated, 1u);
    EXPECT_EQ(freed, 0u);
    disp.end();
    EXPECT_EQ(freed, 1u);
    auto closed = hal.SPI.close(bus.value());
    EXPECT_TRUE(closed.has_value()) << v2::error::toString(closed.error());
    auto ended = hal.end();
    EXPECT_TRUE(ended.has_value()) << v2::error::toString(ended.error());
}

TEST(SpiPanelResources, SubRowCapsBorrowOnlyForWholePixels)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    SpiPanelConfig cfg           = panel();
    const size_t releases_before = domain.memory().tempReleaseCount();
    PortableSpiDisplay disp;
    for (size_t cap : {0u, 1u, 3u}) {
        cfg.temp_alloc_max_bytes = cap;
        ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
        ASSERT_EQ(stridedWrite(disp), LHAL_IF_V2_OK);
        ASSERT_EQ(disp.handle().fillRect({0, 0, 4, 4}, 0x00F8u), LHAL_IF_V2_OK);
        disp.end();
        if (cap < 2u) {
            EXPECT_EQ(domain.memory().tempReleaseCount(), releases_before);
        } else {
            EXPECT_GT(domain.memory().tempReleaseCount(), releases_before);
        }
    }

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, ExplicitGpioGroupIsKept)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    // Neither requested pin can be resolved through the explicit group.
    v2::gpio::GPIOGroup empty{nullptr};
    SpiPanelConfig cfg = panel();
    cfg.gpio           = &empty;
    PortableSpiDisplay disp;
    cfg.pin_bl = -1;
    EXPECT_LT(disp.begin(bus.value(), cfg), 0);
    cfg.pin_rst = -1;
    cfg.pin_bl  = kBl;
    EXPECT_LT(disp.begin(bus.value(), cfg), 0);
    cfg.pin_bl = -1;
    ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

// A bus without bound resources (as a remote proxy is) must not lend the
// default Hal's: RST / BL without an explicit group stay INVALID_ARGUMENT.
TEST(SpiPanelResources, BusWithoutBoundResourcesLendsNone)
{
    auto& registry = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {40, 41, 42});
    const auto made =
        registry.acquireOrFind(v2::getLovyan_Hal().resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI,
                               v2::bus::BusRole::Master, key, []() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(new v2::spi::Bus());
                               });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    PortableSpiDisplay disp;
    EXPECT_EQ(disp.begin(bus, panel()), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(v2::getLovyan_Hal().SPI.close(bus).has_value());
}

TEST(SpiPanelResources, ClosedBusIsRejected)
{
    auto& hal = v2::getLovyan_Hal();
    auto bus  = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());
    ASSERT_TRUE(hal.SPI.close(bus.value()).has_value());

    PortableSpiDisplay disp;
    EXPECT_EQ(disp.begin(bus.value(), panel()), LHAL_IF_V2_CLOSED);
}

TEST(SpiPanelResources, DcBitModeAllowsNoDcPinAndInvalidDcModesFail)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(busPins());
    ASSERT_TRUE(bus.has_value());

    // 3-wire (9th in-band D/C bit): pin_dc is -1 and passes config validation;
    // the current local software SPI backend reports UNSUPPORTED (not INVALID_ARGUMENT).
    auto dc_bit_cfg   = SpiPanelConfig::withDcBit(4u, 4u);
    dc_bit_cfg.pin_cs = 7;
    EXPECT_EQ(dc_bit_cfg.pin_dc, -1);
    EXPECT_EQ(dc_bit_cfg.dc_mode, v2::spi::DcMode::Bit);
    PortableSpiDisplay disp;
    EXPECT_EQ(disp.begin(bus.value(), dc_bit_cfg), LHAL_IF_V2_UNSUPPORTED);

    // 4-wire (DcMode::Pin) with negative pin_dc is rejected.
    auto bad_pin = SpiPanelConfig::withDcPin(-1, 4u, 4u);
    EXPECT_EQ(disp.begin(bus.value(), bad_pin), LHAL_IF_V2_INVALID_ARGUMENT);

    // DcMode::None is rejected for command-mode SPI panels.
    auto bad_mode    = SpiPanelConfig::withDcPin(8, 4u, 4u);
    bad_mode.dc_mode = v2::spi::DcMode::None;
    EXPECT_EQ(disp.begin(bus.value(), bad_mode), LHAL_IF_V2_INVALID_ARGUMENT);

    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

namespace {
class RecordingSpiBus final : public v2::spi::IBus {
    using Context = v2::bus::OperationContext<v2::spi::MasterAccessConfig>;

public:
    struct CmdRecord {
        uint8_t cmd = 0;
        std::vector<uint8_t> tx;
        bool is_read = false;
    };

    RecordingSpiBus()
    {
        _config.setPinClk(18).setPinMosi(23).setPinMiso(38);
    }

    std::vector<CmdRecord> records;
    uint8_t dd_resp                        = 0xFFu;
    uint8_t cb_resp                        = 0xFFu;
    uint8_t sd_resp_byte                   = 0xFFu;
    size_t read_limit                      = 1u;
    v2::error::error_t io_error            = v2::error::error_t::OK;
    int fail_on_op                         = -1;
    int op_count                           = 0;
    bool delay_async                       = false;
    bool waited_async                      = false;
    v2::gpio::GPIOGroup* watch_gpio        = nullptr;
    v2::types::gpio_number_t watch_rst_pin = -1;
    std::vector<bool> rst_levels_at_wait;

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
    v2::result_t<void> transferBackend(Context& ctx, const v2::spi::TransferDesc& desc, v2::data::Source* src,
                                       size_t tx_len, v2::data::Sink* dst, size_t rx_len) override
    {
        ctx.runtime.ending = v2::bus::EndState::Released;
        ++op_count;
        if (io_error != v2::error::error_t::OK && (fail_on_op < 0 || op_count == fail_on_op)) {
            return v2::make_unexpected(io_error);
        }
        CmdRecord rec{};
        rec.cmd     = static_cast<uint8_t>(desc.command & 0xFFu);
        rec.is_read = rx_len > 0u;
        if (src != nullptr && tx_len > 0u) {
            auto span = src->peek(tx_len);
            if (!span.has_value()) return v2::make_unexpected(span.error());
            rec.tx.assign(span->data, span->data + span->size);
            (void)src->advance(span->size);
        }
        records.push_back(std::move(rec));
        totals_ = {tx_len, 0u};
        if (dst != nullptr && rx_len > 0u) {
            const size_t n = std::min(rx_len, read_limit);
            if (n > 0u) {
                auto buf = dst->reserve(n);
                if (!buf.has_value()) return v2::make_unexpected(buf.error());
                if (rec.cmd == 0xDDu) {
                    std::fill_n(buf->data, n, dd_resp);
                } else if (rec.cmd == 0xCBu) {
                    std::fill_n(buf->data, n, cb_resp);
                } else {
                    std::fill_n(buf->data, n, sd_resp_byte);
                }
                auto c = dst->commit(n);
                if (!c.has_value()) return c;
            }
            totals_.rx = n;
        }
        return {};
    }
    v2::result_t<v2::bus::TransferTotals> waitTransferBackend(Context&) override
    {
        if (delay_async) {
            waited_async = true;
            if (watch_gpio != nullptr && watch_rst_pin >= 0) {
                auto pin = watch_gpio->tryGetPin(watch_rst_pin);
                rst_levels_at_wait.push_back(pin.has_value() ? pin->read() : false);
            }
        }
        return totals_;
    }
    bool transferBusyBackend(Context&) override
    {
        return delay_async && !waited_async;
    }

private:
    v2::bus::TransferTotals totals_{};
};
}  // namespace

TEST(SpiPanelResources, GpioBacklightHandleLifecycle)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    v2::display::BrightnessHandle empty;
    uint16_t lvl = 123u;
    EXPECT_FALSE(empty.valid());
    EXPECT_EQ(empty.setLevel(100u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(empty.getLevel(lvl), LHAL_IF_V2_CLOSED);

    v2::display::GpioBacklight bl;
    EXPECT_EQ(bl.begin(domain.gpio(), -1), LHAL_IF_V2_INVALID_ARGUMENT);
    ASSERT_EQ(bl.begin(domain.gpio(), kBl, /*active_high=*/true, /*initial_level=*/0u), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));
    auto h = bl.handle();
    EXPECT_TRUE(h.valid());
    ASSERT_EQ(h.setLevel(32768u), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kBl));
    ASSERT_EQ(h.getLevel(lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(lvl, 32768u);
    ASSERT_EQ(h.setEnabled(false), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));
    bl.end();
    EXPECT_FALSE(bl.handle().valid());
    EXPECT_EQ(h.setLevel(65535u), LHAL_IF_V2_CLOSED);
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, AttachAndSinglePurposeApisAndBacklightDelegation)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    auto& registry = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
    auto fake      = std::make_unique<RecordingSpiBus>();
    auto* wire     = fake.get();
    const auto made =
        registry.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                               });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    v2::display::GpioBacklight bl;
    ASSERT_EQ(bl.begin(domain.gpio(), kBl, /*active_high=*/true, /*initial_level=*/0u), LHAL_IF_V2_OK);

    SpiPanelConfig cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    cfg.setPinCs(5)
        .setPinRst(kRst)
        .setGpio(&domain.gpio())
        .setBgrOrder(true)
        .setInvertColor(true)
        .setBrightness(bl.handle());

    PortableSpiDisplay disp;
    EXPECT_EQ(disp.softwareReset(), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(disp.sendCommands(nullptr), LHAL_IF_V2_CLOSED);
    ASSERT_EQ(disp.attach(bus, cfg), LHAL_IF_V2_OK);
    EXPECT_TRUE(wire->records.empty());
    EXPECT_TRUE(level(domain.gpio(), kRst));
    EXPECT_FALSE(level(domain.gpio(), kBl));

    ASSERT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.softwareReset(), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.sendCommands(nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    ASSERT_EQ(disp.sendCommands(v2::drivers::display::kIli9342eSetupCmds), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.setSleep(false), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.applyConfig(), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.setDisplayEnabled(true), LHAL_IF_V2_OK);

    ASSERT_GE(wire->records.size(), 6u);
    EXPECT_EQ(wire->records.front().cmd, 0x01u);
    EXPECT_EQ(wire->records.back().cmd, 0x29u);
    EXPECT_EQ(wire->records[wire->records.size() - 2u].cmd, 0x21u);  // INVON
    EXPECT_EQ(wire->records[wire->records.size() - 3u].cmd, 0x36u);  // MADCTL
    EXPECT_EQ(wire->records[wire->records.size() - 4u].cmd, 0x3Au);  // COLMOD
    EXPECT_EQ(wire->records[wire->records.size() - 5u].cmd, 0x11u);  // SLPOUT

    auto* power = disp.handle().extPower();
    ASSERT_NE(power, nullptr);
    ASSERT_NE(power->set_brightness, nullptr);
    ASSERT_NE(power->get_brightness, nullptr);
    auto raw = disp.handle().raw;
    ASSERT_EQ(power->set_brightness(raw.ctx, raw.token, 51400u), LHAL_IF_V2_OK);
    uint16_t got_lvl = 0u;
    ASSERT_EQ(bl.handle().getLevel(got_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(got_lvl, 51400u);
    uint16_t ext_lvl = 0u;
    ASSERT_EQ(power->get_brightness(raw.ctx, raw.token, &ext_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(ext_lvl, 51400u);
    // Direct change through BrightnessHandle is reflected immediately by get_brightness().
    ASSERT_EQ(bl.handle().setLevel(0u), LHAL_IF_V2_OK);
    ASSERT_EQ(power->get_brightness(raw.ctx, raw.token, &ext_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(ext_lvl, 0u);
    EXPECT_EQ(power->get_brightness(raw.ctx, raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_FALSE(level(domain.gpio(), kBl));
    ASSERT_EQ(power->set_brightness(raw.ctx, raw.token, 51400u), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kBl));

    disp.end();
    bl.end();
    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, Ili9342SetupTableOmitsStandardDcsCommands)
{
    const uint8_t* p = v2::drivers::display::kIli9342eSetupCmds;
    size_t count     = 0u;
    while (*p != 0xFFu) {
        const uint8_t plen = static_cast<uint8_t>(*p & 0x7Fu);
        const uint8_t cmd  = p[1];
        EXPECT_NE(cmd, 0x01u);  // SWRESET
        EXPECT_NE(cmd, 0x10u);  // SLPIN
        EXPECT_NE(cmd, 0x11u);  // SLPOUT
        EXPECT_NE(cmd, 0x20u);  // INVOFF
        EXPECT_NE(cmd, 0x21u);  // INVON
        EXPECT_NE(cmd, 0x28u);  // DISPOFF
        EXPECT_NE(cmd, 0x29u);  // DISPON
        EXPECT_NE(cmd, 0x36u);  // MADCTL
        EXPECT_NE(cmd, 0x3Au);  // COLMOD
        p += static_cast<size_t>(2u + plen);
        ++count;
    }
    EXPECT_GT(count, 0u);
}

TEST(SpiPanelResources, SetupTableCheckRejectsPanelConfigCommands)
{
    using v2::display::leavesPanelConfigAlone;
    static constexpr uint8_t ok[]        = {1u, 0xB1u, 0x36u, 0x82u, 0xC1u, 0x3Au, 0x21u, 0u, 0x38u, 0xFFu};
    static constexpr uint8_t madctl[]    = {0u, 0x38u, 1u, 0x36u, 0x00u, 0xFFu};
    static constexpr uint8_t colmod[]    = {1u, 0x3Au, 0x55u, 0xFFu};
    static constexpr uint8_t inv_off[]   = {0u, 0x20u, 0xFFu};
    static constexpr uint8_t inv_on[]    = {0x80u, 0x21u, 0xFFu};
    static constexpr uint8_t no_end[]    = {1u, 0xB1u, 0x00u};
    static constexpr uint8_t too_short[] = {3u, 0xB1u, 0x00u, 0xFFu};
    static_assert(leavesPanelConfigAlone(ok));  // Parameters are not commands.
    static_assert(!leavesPanelConfigAlone(ok, 0xC1));
    static_assert(!leavesPanelConfigAlone(ok, 0xD5, 0xB1));
    static_assert(!leavesPanelConfigAlone(madctl));
    static_assert(!leavesPanelConfigAlone(colmod));
    static_assert(!leavesPanelConfigAlone(inv_off));
    static_assert(!leavesPanelConfigAlone(inv_on));
    static_assert(!leavesPanelConfigAlone(no_end));
    static_assert(!leavesPanelConfigAlone(too_short));
}

TEST(SpiPanelResources, Ili9342eProbeChecksKeyWithoutSendingC8)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    auto& registry = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
    auto fake      = std::make_unique<RecordingSpiBus>();
    auto* wire     = fake.get();
    const auto made =
        registry.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                               });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    auto checkNoC8AndRestoredD9 = [&]() {
        for (const auto& rec : wire->records) {
            EXPECT_NE(rec.cmd, 0xC8u);
        }
        ASSERT_FALSE(wire->records.empty());
        EXPECT_EQ(wire->records.back().cmd, 0xD9u);
        ASSERT_EQ(wire->records.back().tx.size(), 1u);
        EXPECT_EQ(wire->records.back().tx[0], 0x00u);
    };

    using v2::drivers::display::probeIli9342e;

    EXPECT_FALSE(probeIli9342e(v2::spi::BusHandle{}, 5, 15).has_value());

    // Exact E match.
    wire->records.clear();
    wire->dd_resp = 0x01u;
    wire->cb_resp = 0x1Cu;
    auto r        = probeIli9342e(bus, 5, 15);
    ASSERT_TRUE(r.has_value());
    EXPECT_TRUE(r.value());
    checkNoC8AndRestoredD9();

    // Partial mismatch.
    wire->records.clear();
    wire->dd_resp = 0x01u;
    wire->cb_resp = 0xFFu;
    r             = probeIli9342e(bus, 5, 15);
    ASSERT_TRUE(r.has_value());
    EXPECT_FALSE(r.value());
    checkNoC8AndRestoredD9();

    // Idle 0x00 and 0xFF.
    for (uint8_t idle : {uint8_t{0x00u}, uint8_t{0xFFu}}) {
        wire->records.clear();
        wire->dd_resp = idle;
        wire->cb_resp = idle;
        r             = probeIli9342e(bus, 5, 15);
        ASSERT_TRUE(r.has_value());
        EXPECT_FALSE(r.value());
        checkNoC8AndRestoredD9();
    }

    // Short read.
    wire->records.clear();
    wire->dd_resp    = 0x01u;
    wire->cb_resp    = 0x1Cu;
    wire->read_limit = 0u;
    r                = probeIli9342e(bus, 5, 15);
    ASSERT_TRUE(r.has_value());
    EXPECT_FALSE(r.value());
    checkNoC8AndRestoredD9();

    // HAL I/O error on read returns error and still restores D9=0x00.
    wire->records.clear();
    wire->read_limit = 1u;
    wire->op_count   = 0;
    wire->fail_on_op = 5;
    wire->io_error   = v2::error::error_t::IO_ERROR;
    r                = probeIli9342e(bus, 5, 15);
    EXPECT_FALSE(r.has_value());
    wire->io_error = v2::error::error_t::OK;
    checkNoC8AndRestoredD9();

    // Failure on the final D9=0x00 index restore must propagate even after valid readback.
    wire->records.clear();
    wire->dd_resp    = 0x01u;
    wire->cb_resp    = 0x1Cu;
    wire->read_limit = 1u;
    wire->op_count   = 0;
    wire->fail_on_op = 8;
    wire->io_error   = v2::error::error_t::IO_ERROR;
    r                = probeIli9342e(bus, 5, 15);
    EXPECT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), v2::error::error_t::IO_ERROR);
    wire->io_error   = v2::error::error_t::OK;
    wire->fail_on_op = -1;

    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, ActiveLowBacklightAndMutualExclusionAndClosedMapping)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    // Active-low GpioBacklight: level 0 drives HIGH (off), non-zero drives LOW (on).
    v2::display::GpioBacklight bl;
    ASSERT_EQ(bl.begin(domain.gpio(), kBl, /*active_high=*/false, /*initial_level=*/0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kBl));
    auto h = bl.handle();
    ASSERT_EQ(h.setLevel(12345u), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));
    ASSERT_EQ(h.setEnabled(false), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kBl));

    auto& registry = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
    auto fake      = std::make_unique<RecordingSpiBus>();
    auto* wire     = fake.get();
    const auto made =
        registry.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                               });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    // Reject specifying both pin_bl and BrightnessHandle.
    SpiPanelConfig both_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    both_cfg.setPinCs(5).setPinBl(kBl).setBrightness(h);
    PortableSpiDisplay disp;
    EXPECT_EQ(disp.attach(bus, both_cfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(disp.begin(bus, both_cfg), LHAL_IF_V2_INVALID_ARGUMENT);

    // pin_bl starts OFF on attach(), turns ON after begin().
    SpiPanelConfig pin_bl_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    pin_bl_cfg.setPinCs(5).setPinRst(kRst).setPinBl(kBl).setGpio(&domain.gpio()).setBlActiveHigh(false);
    ASSERT_EQ(disp.attach(bus, pin_bl_cfg), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kBl));  // off (active-low)
    disp.end();
    ASSERT_EQ(disp.begin(bus, pin_bl_cfg), LHAL_IF_V2_OK);
    EXPECT_FALSE(level(domain.gpio(), kBl));  // on (active-low)
    {
        auto* pwr_bl = disp.handle().extPower();
        ASSERT_NE(pwr_bl, nullptr);
        auto raw_bl      = disp.handle().raw;
        uint16_t pin_lvl = 0u;
        ASSERT_EQ(pwr_bl->get_brightness(raw_bl.ctx, raw_bl.token, &pin_lvl), LHAL_IF_V2_OK);
        EXPECT_EQ(pin_lvl, 65535u);
        ASSERT_EQ(pwr_bl->set_brightness(raw_bl.ctx, raw_bl.token, 12345u), LHAL_IF_V2_OK);
        ASSERT_EQ(pwr_bl->get_brightness(raw_bl.ctx, raw_bl.token, &pin_lvl), LHAL_IF_V2_OK);
        EXPECT_EQ(pin_lvl, 12345u);
    }
    disp.end();
    EXPECT_TRUE(level(domain.gpio(), kBl));  // off after end()
    // Re-attaching after end() resets cached level to 0 (no stale 12345 left behind).
    ASSERT_EQ(disp.attach(bus, pin_bl_cfg), LHAL_IF_V2_OK);
    {
        auto* pwr_bl     = disp.handle().extPower();
        auto raw_bl      = disp.handle().raw;
        uint16_t pin_lvl = 0xBEEFu;
        ASSERT_EQ(pwr_bl->get_brightness(raw_bl.ctx, raw_bl.token, &pin_lvl), LHAL_IF_V2_OK);
        EXPECT_EQ(pin_lvl, 0u);
    }
    disp.end();

    // No backlight source: get_brightness() returns UNSUPPORTED and latches inside beginAccess().
    SpiPanelConfig no_bl_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    no_bl_cfg.setPinCs(5);
    ASSERT_EQ(disp.attach(bus, no_bl_cfg), LHAL_IF_V2_OK);
    {
        auto h_nobl      = disp.handle();
        auto* pwr_nobl   = h_nobl.extPower();
        uint16_t out_lvl = 0u;
        ASSERT_NE(pwr_nobl, nullptr);
        EXPECT_EQ(pwr_nobl->get_brightness(h_nobl.raw.ctx, h_nobl.raw.token, &out_lvl), LHAL_IF_V2_UNSUPPORTED);
        ASSERT_EQ(h_nobl.beginAccess(), LHAL_IF_V2_OK);
        EXPECT_EQ(pwr_nobl->get_brightness(h_nobl.raw.ctx, h_nobl.raw.token, &out_lvl), LHAL_IF_V2_UNSUPPORTED);
        // Existing sticky error takes precedence over nullptr argument validation.
        EXPECT_EQ(pwr_nobl->get_brightness(h_nobl.raw.ctx, h_nobl.raw.token, nullptr), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(h_nobl.flush(), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(h_nobl.endAccess(), LHAL_IF_V2_UNSUPPORTED);
    }
    disp.end();

    // With an injected source, a prior sticky error skips get_level() and leaves out_level untouched.
    {
        struct CountingBl {
            uint16_t level = 4242u;
            int get_calls  = 0;
        } cnt_bl;
        static constexpr v2::display::BrightnessOps kCountingOps{
            [](void* ctx, uint64_t, uint16_t lvl) noexcept -> lhal_if_v2_status_t {
                static_cast<CountingBl*>(ctx)->level = lvl;
                return LHAL_IF_V2_OK;
            },
            [](void* ctx, uint64_t, uint16_t* out) noexcept -> lhal_if_v2_status_t {
                auto* b = static_cast<CountingBl*>(ctx);
                ++b->get_calls;
                *out = b->level;
                return LHAL_IF_V2_OK;
            },
        };
        SpiPanelConfig cnt_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
        cnt_cfg.setPinCs(5).setBrightness({&cnt_bl, &kCountingOps, 1u});
        ASSERT_EQ(disp.attach(bus, cnt_cfg), LHAL_IF_V2_OK);
        auto h_cnt = disp.handle();
        ASSERT_EQ(h_cnt.beginAccess(), LHAL_IF_V2_OK);
        // Latch INVALID_ARGUMENT inside scope via NULL out_level, then verify get_level is not invoked.
        EXPECT_EQ(h_cnt.extPower()->get_brightness(h_cnt.raw.ctx, h_cnt.raw.token, nullptr),
                  LHAL_IF_V2_INVALID_ARGUMENT);
        uint16_t out_lvl = 0xBEEFu;
        EXPECT_EQ(h_cnt.extPower()->get_brightness(h_cnt.raw.ctx, h_cnt.raw.token, &out_lvl),
                  LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(cnt_bl.get_calls, 0);
        EXPECT_EQ(out_lvl, 0xBEEFu);
        EXPECT_EQ(h_cnt.endAccess(), LHAL_IF_V2_INVALID_ARGUMENT);
        disp.end();
    }

    // BrightnessHandle without get_level returns UNSUPPORTED (no duplicate caching).
    struct WriteOnlyBl {
        uint16_t level = 0u;
    } wo_bl;
    static constexpr v2::display::BrightnessOps kWriteOnlyOps{
        [](void* ctx, uint64_t, uint16_t lvl) noexcept -> lhal_if_v2_status_t {
            static_cast<WriteOnlyBl*>(ctx)->level = lvl;
            return LHAL_IF_V2_OK;
        },
        nullptr,
    };
    SpiPanelConfig wo_bl_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    wo_bl_cfg.setPinCs(5).setBrightness({&wo_bl, &kWriteOnlyOps, 1u});
    ASSERT_EQ(disp.attach(bus, wo_bl_cfg), LHAL_IF_V2_OK);
    {
        auto* pwr_wo     = disp.handle().extPower();
        auto raw_wo      = disp.handle().raw;
        uint16_t out_lvl = 0xBEEFu;
        ASSERT_EQ(pwr_wo->set_brightness(raw_wo.ctx, raw_wo.token, 30000u), LHAL_IF_V2_OK);
        EXPECT_EQ(wo_bl.level, 30000u);
        EXPECT_EQ(pwr_wo->get_brightness(raw_wo.ctx, raw_wo.token, &out_lvl), LHAL_IF_V2_UNSUPPORTED);
        EXPECT_EQ(out_lvl, 0xBEEFu);
    }
    disp.end();

    // Ended BrightnessHandle maps CLOSED -> IO_ERROR through EXT_POWER::set_brightness() / get_brightness().
    SpiPanelConfig ext_bl_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    ext_bl_cfg.setPinCs(5).setBrightness(h);
    ASSERT_EQ(disp.attach(bus, ext_bl_cfg), LHAL_IF_V2_OK);
    bl.end();
    auto* power = disp.handle().extPower();
    ASSERT_NE(power, nullptr);
    auto raw         = disp.handle().raw;
    uint16_t out_lvl = 0u;
    EXPECT_EQ(power->set_brightness(raw.ctx, raw.token, 1000u), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(power->get_brightness(raw.ctx, raw.token, &out_lvl), LHAL_IF_V2_IO_ERROR);

    disp.end();
    wire->records.clear();
    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(SpiPanelResources, HardwareResetInvalidatesWindowChecksStickyAndDrainsAsync)
{
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());

    auto& registry      = v2::bus::GlobalBusRegistry::instance();
    const auto key      = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
    auto fake           = std::make_unique<RecordingSpiBus>();
    auto* wire          = fake.get();
    wire->watch_gpio    = &domain.gpio();
    wire->watch_rst_pin = kRst;
    const auto made =
        registry.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                               });
    ASSERT_TRUE(made.has_value());
    const v2::spi::BusHandle bus{made.value()};

    SpiPanelConfig cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    cfg.setPinCs(5).setPinRst(kRst).setGpio(&domain.gpio()).setWindowCache(v2::display::WindowCache::PerAxis);
    PortableSpiDisplay disp;
    ASSERT_EQ(disp.attach(bus, cfg), LHAL_IF_V2_OK);

    // Draw a 1x1 pixel to populate the CASET/RASET window cache.
    const uint16_t px = 0x1234u;
    lhal_if_v2_image_const_view_t view{};
    view.data         = &px;
    view.width        = 1u;
    view.height       = 1u;
    view.stride_bytes = static_cast<int32_t>(sizeof(px));
    view.format       = lhal_if_v2_pixel_format_rgb565_be();
    ASSERT_EQ(disp.handle().writeRect(0u, 0u, view), LHAL_IF_V2_OK);
    const size_t before_reset = wire->records.size();
    ASSERT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(level(domain.gpio(), kRst));
    // Re-writing the same coordinates must re-emit CASET (0x2A) and RASET (0x2B).
    ASSERT_EQ(disp.handle().writeRect(0u, 0u, view), LHAL_IF_V2_OK);
    bool saw_caset = false;
    bool saw_raset = false;
    for (size_t i = before_reset; i < wire->records.size(); ++i) {
        if (wire->records[i].cmd == 0x2Au) saw_caset = true;
        if (wire->records[i].cmd == 0x2Bu) saw_raset = true;
    }
    EXPECT_TRUE(saw_caset);
    EXPECT_TRUE(saw_raset);

    // Inside an Access scope, async writeRect followed by hardwareReset drains before pulling RST low.
    ASSERT_EQ(disp.handle().beginAccess(), LHAL_IF_V2_OK);
    wire->delay_async  = true;
    wire->waited_async = false;
    wire->rst_levels_at_wait.clear();
    ASSERT_EQ(disp.handle().writeRect(0u, 0u, view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(wire->waited_async);
    if (!wire->rst_levels_at_wait.empty()) {
        EXPECT_TRUE(wire->rst_levels_at_wait.front());
    }
    wire->delay_async = false;
    ASSERT_EQ(disp.handle().endAccess(), LHAL_IF_V2_OK);

    // First UNSUPPORTED / INVALID_ARGUMENT inside an Access scope becomes sticky.
    SpiPanelConfig no_rst_cfg = SpiPanelConfig::withDcPin(15, 320u, 240u);
    no_rst_cfg.setPinCs(5);
    disp.end();
    ASSERT_EQ(disp.attach(bus, no_rst_cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(disp.handle().beginAccess(), LHAL_IF_V2_OK);
    const size_t before_err = wire->records.size();
    EXPECT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(disp.setDisplayEnabled(true), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(disp.handle().endAccess(), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(wire->records.size(), before_err);

    ASSERT_EQ(disp.handle().beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.sendCommands(nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(disp.setDisplayEnabled(true), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(disp.handle().endAccess(), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(wire->records.size(), before_err);

    // Sticky error is returned before UNSUPPORTED / INVALID_ARGUMENT.
    ASSERT_EQ(disp.handle().beginAccess(), LHAL_IF_V2_OK);
    wire->fail_on_op = -1;
    wire->io_error   = v2::error::error_t::IO_ERROR;
    EXPECT_EQ(disp.softwareReset(), LHAL_IF_V2_IO_ERROR);
    wire->io_error = v2::error::error_t::OK;
    EXPECT_EQ(disp.hardwareReset(0u, 0u), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(disp.sendCommands(nullptr), LHAL_IF_V2_IO_ERROR);
    (void)disp.handle().endAccess();

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(Co5300AndAlignedFb, FramingAlignmentAndBacklight)
{
    struct QspiRec {
        uint8_t cmd_bytes  = 0u;
        uint32_t cmd       = 0u;
        uint8_t addr_bytes = 0u;
        uint32_t addr      = 0u;
        v2::spi::PhaseWidths widths{};
        std::vector<uint8_t> tx;
    };
    struct QspiBus final : v2::spi::IBus {
        std::vector<QspiRec> recs;
        bool fail_next = false;
        v2::bus::CloseOutcome closeBackend() override
        {
            return v2::bus::CloseOutcome::success();
        }
        v2::result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
        {
            return {};
        }
        v2::result_t<void> recoverAccessBackend(const v2::bus::OperationRuntime&) override
        {
            return {};
        }
        v2::result_t<void> endOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
        {
            return {};
        }
        v2::result_t<void> transferBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& ctx,
                                           const v2::spi::TransferDesc& desc, v2::data::Source* src, size_t tx_len,
                                           v2::data::Sink*, size_t) override
        {
            if (fail_next) {
                fail_next = false;
                return v2::make_unexpected(v2::error::error_t::IO_ERROR);
            }
            QspiRec r{};
            r.cmd_bytes  = desc.command_bytes;
            r.cmd        = desc.command;
            r.addr_bytes = desc.address_bytes;
            r.addr       = desc.address;
            r.widths     = desc.override_line_widths ? desc.line_widths : ctx.config.line_widths;
            if (src != nullptr && tx_len > 0u) {
                while (r.tx.size() < tx_len) {
                    auto p = src->peek(tx_len - r.tx.size());
                    if (!p.has_value()) return v2::make_unexpected(p.error());
                    if (p->size == 0u) break;
                    r.tx.insert(r.tx.end(), p->data, p->data + p->size);
                    (void)src->advance(p->size);
                }
            }
            recs.push_back(std::move(r));
            return {};
        }
        v2::result_t<v2::bus::TransferTotals> waitTransferBackend(
            v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
        {
            return v2::bus::TransferTotals{};
        }
        bool transferBusyBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
        {
            return false;
        }
        const char* backendName() const override
        {
            return "mock_qspi";
        }
    };

    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    auto& reg      = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {40, 41, 42, 46, 45});
    auto fake      = std::make_unique<QspiBus>();
    auto* wire     = fake.get();
    auto token = reg.acquireOrFind(domain.ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
                                   [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                       return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                                   });
    ASSERT_TRUE(token.has_value());
    v2::spi::BusHandle bus{token.value()};

    using v2::display::AlignedFramebufferDisplay;
    using v2::drivers::display::Co5300Config;
    using v2::drivers::display::Co5300QspiDisplay;

    Co5300QspiDisplay panel;
    Co5300Config cfg{};
    cfg.setPinCs(39).setSize(16u, 16u).setOffset(6u, 0u).withAllocator(&domain.memory());
    ASSERT_EQ(panel.begin(bus, cfg, nullptr), LHAL_IF_V2_OK);

    lhal_if_v2_display_info_t pinfo{};
    ASSERT_EQ(panel.handle().getInfo(pinfo), LHAL_IF_V2_OK);
    EXPECT_EQ(pinfo.align_x, 2u);
    EXPECT_EQ(pinfo.align_y, 1u);
    EXPECT_NE(pinfo.caps & LHAL_IF_V2_DISPLAY_CAP_POWER, 0u);

    // Odd X / odd W rejected on direct Co5300QspiDisplay.
    EXPECT_EQ(panel.handle().fillRect({1u, 0u, 4u, 4u}, 0xFFFFu), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(panel.handle().fillRect({0u, 0u, 3u, 4u}, 0xFFFFu), LHAL_IF_V2_INVALID_ARGUMENT);

    // BrightnessHandle emits 0x51 with scaled byte. Initial brightness set by begin() (~0xA0 / 255).
    {
        uint16_t init_lvl = 0xBEEFu;
        ASSERT_EQ(
            panel.handle().extPower()->get_brightness(panel.handle().raw.ctx, panel.handle().raw.token, &init_lvl),
            LHAL_IF_V2_OK);
        EXPECT_EQ(init_lvl, 41120u);
    }
    auto bl = panel.brightnessHandle();
    ASSERT_TRUE(bl.valid());
    wire->recs.clear();
    ASSERT_EQ(bl.setLevel(41120u), LHAL_IF_V2_OK);  // ~0xA0
    ASSERT_EQ(wire->recs.size(), 1u);
    EXPECT_EQ(wire->recs[0].cmd, 0x02u);
    EXPECT_EQ(wire->recs[0].addr, 0x005100u);
    ASSERT_EQ(wire->recs[0].tx.size(), 1u);
    EXPECT_EQ(wire->recs[0].tx[0], 0xA0u);
    uint16_t got_lvl = 0u;
    EXPECT_EQ(bl.getLevel(got_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(got_lvl, 41120u);

    // AlignedFramebufferDisplay exposes align_x=1, align_y=1 and expands X only on flush.
    std::vector<uint8_t> fb_mem(16u * 16u * 2u, 0u);
    AlignedFramebufferDisplay afb;
    ASSERT_EQ(afb.begin(panel.handle(), fb_mem.data()), LHAL_IF_V2_OK);
    lhal_if_v2_display_info_t ainfo{};
    ASSERT_EQ(afb.handle().getInfo(ainfo), LHAL_IF_V2_OK);
    EXPECT_EQ(ainfo.align_x, 1u);
    EXPECT_EQ(ainfo.align_y, 1u);
    EXPECT_NE(ainfo.caps & LHAL_IF_V2_DISPLAY_CAP_DIRECT_FB, 0u);
    EXPECT_NE(ainfo.caps & LHAL_IF_V2_DISPLAY_CAP_POWER, 0u);

    // Fill odd X=3, odd W=3, odd Y=5, odd H=3 -> flush expands X to [2..5] (w=4), keeps Y [5..7] (h=3).
    ASSERT_EQ(afb.handle().fillRect({3u, 5u, 3u, 3u}, 0x00F8u), LHAL_IF_V2_OK);
    wire->recs.clear();
    ASSERT_EQ(afb.handle().flush(), LHAL_IF_V2_OK);
    ASSERT_GE(wire->recs.size(), 3u);
    // CASET (0x2A) = offset_x(6)+2 .. 6+5 = 8..11
    EXPECT_EQ(wire->recs[0].addr, 0x002A00u);
    EXPECT_EQ(wire->recs[0].tx, (std::vector<uint8_t>{0x00u, 8u, 0x00u, 11u}));
    // RASET (0x2B) = 5..7 (unexpanded on Y)
    EXPECT_EQ(wire->recs[1].addr, 0x002B00u);
    EXPECT_EQ(wire->recs[1].tx, (std::vector<uint8_t>{0x00u, 5u, 0x00u, 7u}));
    // Pixel write uses 1-1-4 QSPI (0x32, 0x002C00, Quad data).
    EXPECT_EQ(wire->recs[2].cmd, 0x32u);
    EXPECT_EQ(wire->recs[2].addr, 0x002C00u);
    EXPECT_EQ(wire->recs[2].widths.command, v2::spi::LaneWidth::Single);
    EXPECT_EQ(wire->recs[2].widths.address, v2::spi::LaneWidth::Single);
    EXPECT_EQ(wire->recs[2].widths.data, v2::spi::LaneWidth::Quad);
    EXPECT_EQ(wire->recs[2].tx.size(), 4u * 3u * 2u);

    // EXT_POWER forwarded through AlignedFramebufferDisplay.
    auto* pwr = afb.handle().extPower();
    ASSERT_NE(pwr, nullptr);
    ASSERT_NE(pwr->get_brightness, nullptr);
    uint16_t br_lvl = 0xBEEFu;
    ASSERT_EQ(pwr->get_brightness(afb.handle().raw.ctx, afb.handle().raw.token, &br_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(br_lvl, 41120u);  // Matches level previously set via BrightnessHandle.
    EXPECT_EQ(pwr->get_brightness(afb.handle().raw.ctx, afb.handle().raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    wire->recs.clear();
    EXPECT_EQ(pwr->set_brightness(afb.handle().raw.ctx, afb.handle().raw.token, 40000u), LHAL_IF_V2_OK);
    ASSERT_EQ(pwr->get_brightness(afb.handle().raw.ctx, afb.handle().raw.token, &br_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(br_lvl, 40000u);
    // Failed set_brightness leaves the last succeeded brightness level intact.
    wire->fail_next = true;
    EXPECT_EQ(pwr->set_brightness(afb.handle().raw.ctx, afb.handle().raw.token, 12345u), LHAL_IF_V2_IO_ERROR);
    ASSERT_EQ(pwr->get_brightness(afb.handle().raw.ctx, afb.handle().raw.token, &br_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(br_lvl, 40000u);
    wire->recs.clear();
    EXPECT_EQ(pwr->set_brightness(afb.handle().raw.ctx, afb.handle().raw.token, 0u), LHAL_IF_V2_OK);
    ASSERT_EQ(wire->recs.size(), 1u);
    EXPECT_EQ(wire->recs[0].addr, 0x005100u);
    EXPECT_EQ(wire->recs[0].tx, (std::vector<uint8_t>{0x00u}));
    ASSERT_EQ(pwr->get_brightness(afb.handle().raw.ctx, afb.handle().raw.token, &br_lvl), LHAL_IF_V2_OK);
    EXPECT_EQ(br_lvl, 0u);
    EXPECT_EQ(panel.handle().extPower()->get_brightness(panel.handle().raw.ctx, panel.handle().raw.token, nullptr),
              LHAL_IF_V2_INVALID_ARGUMENT);

    // AlignedFramebufferDisplay reports UNSUPPORTED when the underlying EXT_POWER omits get_brightness.
    {
        static constexpr lhal_if_v2_display_ext_power_t kNoGetPower{nullptr, nullptr, nullptr, nullptr};
        static const auto kDummyGetInfo = [](void*, uint64_t,
                                             lhal_if_v2_display_info_t* out) noexcept -> lhal_if_v2_status_t {
            *out = {8u, 8u, lhal_if_v2_pixel_format_rgb565_be(), LHAL_IF_V2_DISPLAY_CAP_POWER, 1u, 1u};
            return LHAL_IF_V2_OK;
        };
        static const auto kDummyWrite = [](void*, uint64_t, uint16_t, uint16_t, const lhal_if_v2_image_const_view_t*,
                                           uint32_t) noexcept -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
        static const auto kDummyFlush = [](void*, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t,
                                           uint32_t) noexcept -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
        static const auto kDummyQuery = [](void*, uint64_t, uint32_t id) noexcept -> const void* {
            return id == LHAL_IF_V2_DISPLAY_EXT_POWER ? &kNoGetPower : nullptr;
        };
        static constexpr lhal_if_v2_display_ops_t kDummyOps{
            kDummyGetInfo, kDummyWrite, nullptr, nullptr, kDummyFlush, kDummyQuery, nullptr, nullptr,
        };
        std::vector<uint8_t> dummy_buf(8u * 8u * 2u);
        v2::display::AlignedFramebufferDisplay dummy_afb;
        ASSERT_EQ(dummy_afb.begin(lhal_if::v2::DisplayHandle{{nullptr, &kDummyOps, 1u}}, dummy_buf.data(), 16),
                  LHAL_IF_V2_OK);
        uint16_t dummy_lvl = 0u;
        auto dh            = dummy_afb.handle();
        EXPECT_EQ(dh.extPower()->get_brightness(dh.raw.ctx, dh.raw.token, &dummy_lvl), LHAL_IF_V2_UNSUPPORTED);
        dummy_afb.end();
    }

    // FLUSH_NO_PRESENT drains target without presenting or clearing dirty rect.
    ASSERT_EQ(afb.handle().fillRect({2u, 2u, 2u, 2u}, 0xFFFFu), LHAL_IF_V2_OK);
    ASSERT_TRUE(afb.hasDirtyRect());
    wire->recs.clear();
    EXPECT_EQ(afb.handle().flush(nullptr, 0u, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT), LHAL_IF_V2_OK);
    EXPECT_TRUE(wire->recs.empty());
    EXPECT_TRUE(afb.hasDirtyRect());

    // Negative CS pin is rejected by attach().
    Co5300QspiDisplay bad_panel;
    Co5300Config bad_cfg{};
    bad_cfg.setPinCs(-1).setFreqHz(40000000u).setSize(16u, 16u);
    EXPECT_EQ(bad_panel.attach(bus, bad_cfg), LHAL_IF_V2_INVALID_ARGUMENT);

    afb.end();
    panel.end();
    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
