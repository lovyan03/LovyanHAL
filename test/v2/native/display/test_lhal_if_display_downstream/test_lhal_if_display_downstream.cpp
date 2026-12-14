// SPDX-License-Identifier: MIT
//
// Cross-TU downstream integration test for lhal_if/v2/image/display.h:
// Passes both FramebufferDisplay and PortableSpiDisplay handles into a C
// (C11-compatible) downstream graphics adapter TU that includes only
// <lhal_if/v2/image/display.h>, verifying (against synchronous host/bus mocks)
// that synchronous write_rect() preserves a multi-color stripe image even when
// the caller immediately clobbers its single shared row buffer after every
// write_rect() call.
#include <LovyanHAL_v2.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

extern "C" {
lhal_if_v2_status_t downstream_draw_stripes_reusing_row_buf(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                                            uint16_t w, uint16_t h_rows, const uint16_t* row_colors_be);
lhal_if_v2_status_t downstream_stream_or_fallback_stripes(lhal_if_v2_display_handle_t h, uint16_t x, uint16_t y,
                                                          uint16_t w, uint16_t h_rows, const uint16_t* row_colors_be,
                                                          int* out_used_ext_stream);
}

namespace {
namespace v2 = lhal::v2;

constexpr uint16_t kWidth  = 16u;
constexpr uint16_t kHeight = 8u;

constexpr std::array<uint16_t, kHeight> kStripeColorsBe = {
    0xF800u,  // row 0: red
    0x07E0u,  // row 1: green
    0x001Fu,  // row 2: blue
    0xFFE0u,  // row 3: yellow
    0xF81Fu,  // row 4: magenta
    0x07FFu,  // row 5: cyan
    0xFFFFu,  // row 6: white
    0x4208u,  // row 7: dark gray
};

// Minimal ST7789-compatible SPI bus mock that decodes CASET (0x2A), RASET (0x2B),
// and RAMWR (0x2C) into an in-memory RGB565_BE GRAM buffer.
class VirtualLcdSpiBus final : public v2::spi::IBus {
public:
    std::array<uint8_t, kWidth * kHeight * 2u> gram{};

    VirtualLcdSpiBus(void) = default;

protected:
    v2::result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context) override
    {
        (void)context;
        return {};
    }

    v2::result_t<void> endOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context) override
    {
        (void)context;
        return {};
    }

    v2::result_t<void> beginTransferBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context,
                                            const v2::spi::TransferDesc& desc, size_t tx_total,
                                            size_t rx_total) override
    {
        (void)context;
        (void)tx_total;
        (void)rx_total;
        _in_cmd_phase = (desc.dc_level_valid && !desc.dc_level);
        if (desc.command_bytes == 1u) {
            _last_cmd  = static_cast<uint8_t>(desc.command & 0xFFu);
            _param_pos = 0u;
            if (_last_cmd == 0x2Cu) {
                _cur_x    = _xs;
                _cur_y    = _ys;
                _px_phase = 0u;
            }
        }
        return {};
    }

    v2::result_t<void> transferChunkBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context,
                                            v2::data::ConstDataSpan tx, v2::data::DataSpan rx) override
    {
        (void)context;
        (void)rx;
        for (size_t i = 0; i < tx.size; ++i) {
            const uint8_t b = tx.data[i];
            if (_in_cmd_phase) {
                _last_cmd     = b;
                _param_pos    = 0u;
                _in_cmd_phase = false;
                if (_last_cmd == 0x2Cu) {
                    _cur_x    = _xs;
                    _cur_y    = _ys;
                    _px_phase = 0u;
                }
                continue;
            }
            if (_last_cmd == 0x2Au && _param_pos < 4u) {
                _caset[_param_pos++] = b;
                if (_param_pos == 4u) {
                    _xs = static_cast<uint16_t>((static_cast<uint16_t>(_caset[0]) << 8u) | _caset[1]);
                    _xe = static_cast<uint16_t>((static_cast<uint16_t>(_caset[2]) << 8u) | _caset[3]);
                }
            } else if (_last_cmd == 0x2Bu && _param_pos < 4u) {
                _raset[_param_pos++] = b;
                if (_param_pos == 4u) {
                    _ys = static_cast<uint16_t>((static_cast<uint16_t>(_raset[0]) << 8u) | _raset[1]);
                    _ye = static_cast<uint16_t>((static_cast<uint16_t>(_raset[2]) << 8u) | _raset[3]);
                }
            } else if (_last_cmd == 0x2Cu) {
                if (_cur_x < kWidth && _cur_y < kHeight) {
                    const size_t idx = (static_cast<size_t>(_cur_y) * kWidth + _cur_x) * 2u + _px_phase;
                    gram[idx]        = b;
                }
                if (_px_phase == 0u) {
                    _px_phase = 1u;
                } else {
                    _px_phase = 0u;
                    if (_cur_x < _xe) {
                        ++_cur_x;
                    } else {
                        _cur_x = _xs;
                        if (_cur_y < _ye) {
                            ++_cur_y;
                        }
                    }
                }
            }
        }
        return {};
    }

    v2::result_t<void> endTransferBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context,
                                          bool aborted) override
    {
        (void)context;
        (void)aborted;
        return {};
    }

private:
    bool _in_cmd_phase = false;
    uint8_t _last_cmd  = 0u;
    size_t _param_pos  = 0u;
    uint8_t _caset[4]{};
    uint8_t _raset[4]{};
    uint16_t _xs     = 0u;
    uint16_t _xe     = 0u;
    uint16_t _ys     = 0u;
    uint16_t _ye     = 0u;
    uint16_t _cur_x  = 0u;
    uint16_t _cur_y  = 0u;
    size_t _px_phase = 0u;
};

void expectStripePattern(const std::array<uint8_t, kWidth * kHeight * 2u>& mem)
{
    for (uint16_t r = 0u; r < kHeight; ++r) {
        const uint8_t exp_hi = static_cast<uint8_t>(kStripeColorsBe[r] >> 8u);
        const uint8_t exp_lo = static_cast<uint8_t>(kStripeColorsBe[r] & 0xFFu);
        for (uint16_t c = 0u; c < kWidth; ++c) {
            const size_t idx = (static_cast<size_t>(r) * kWidth + c) * 2u;
            ASSERT_EQ(mem[idx], exp_hi) << "mismatch hi at (" << c << "," << r << ")";
            ASSERT_EQ(mem[idx + 1u], exp_lo) << "mismatch lo at (" << c << "," << r << ")";
        }
    }
}

}  // namespace

TEST(LhalIfDisplayDownstream, FramebufferDisplayStripesAndRowBufReuse)
{
    std::array<uint8_t, kWidth * kHeight * 2u> fb_mem{};
    v2::display::FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(fb_mem.data(), kWidth, kHeight, lhal_if_v2_pixel_format_rgb565_be()), LHAL_IF_V2_OK);

    const lhal_if_v2_status_t st =
        downstream_draw_stripes_reusing_row_buf(fb.handle().raw, 0u, 0u, kWidth, kHeight, kStripeColorsBe.data());
    ASSERT_EQ(st, LHAL_IF_V2_OK);
    expectStripePattern(fb_mem);

    fb.end();
}

TEST(LhalIfDisplayDownstream, PortableSpiDisplayStripesAndRowBufReuse)
{
    auto& hal = v2::getLovyan_Hal();
    ASSERT_TRUE(hal.begin().has_value());

    auto& registry            = v2::bus::GlobalBusRegistry::instance();
    const auto key            = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {51, 52, 53});
    VirtualLcdSpiBus* raw_bus = nullptr;
    auto made =
        registry.acquireOrFind(hal.resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI,
                               v2::bus::BusRole::Master, key, [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   auto b  = std::unique_ptr<VirtualLcdSpiBus>(new VirtualLcdSpiBus());
                                   raw_bus = b.get();
                                   return std::unique_ptr<v2::bus::IBus>(std::move(b));
                               });
    ASSERT_TRUE(made.has_value());
    ASSERT_NE(raw_bus, nullptr);
    v2::spi::BusHandle bus{made.value()};

    v2::display::PortableSpiDisplay disp;
    const auto cfg = v2::display::SpiPanelConfig::withDcPin(54, kWidth, kHeight).setPinCs(55);
    ASSERT_EQ(disp.begin(bus, cfg), LHAL_IF_V2_OK);

    int used_ext_stream          = -1;
    const lhal_if_v2_status_t st = downstream_stream_or_fallback_stripes(disp.handle().raw, 0u, 0u, kWidth, kHeight,
                                                                         kStripeColorsBe.data(), &used_ext_stream);
    ASSERT_EQ(st, LHAL_IF_V2_OK);
    EXPECT_EQ(used_ext_stream, 0);
    expectStripePattern(raw_bus->gram);

    disp.end();
    EXPECT_TRUE(hal.SPI.close(bus).has_value());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
