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

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
