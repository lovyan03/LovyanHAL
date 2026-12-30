// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <LovyanHAL_v2.hpp>
#include <lhal/v2/drivers/display/st7789.hpp>
#include <lhal/v2/drivers/touch/xpt2046.hpp>

#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace {

using namespace lhal::v2;
using namespace lhal::v2::drivers::touch;
using namespace lhal::v2::input;

struct XptStep {
    uint8_t expected_cmd = 0u;
    uint16_t raw12       = 0u;
    uint8_t noise_hi     = 0u;  // Bit 7 (BUSY bit) noise in rx[1]
    uint8_t noise_lo     = 0u;  // Lower 3 bits noise in rx[2]
    error::error_t err   = error::error_t::OK;
};

class FakeXptSpiBus final : public spi::IBus {
public:
    std::deque<XptStep> steps;
    std::vector<uint8_t> seen_cmds;
    uint32_t begin_ops  = 0u;
    uint32_t end_ops    = 0u;
    uint32_t last_freq  = 0u;
    int32_t last_pin_cs = -1;

    void push(uint8_t cmd, uint16_t raw12, error::error_t err = error::error_t::OK, uint8_t noise_hi = 0x80u,
              uint8_t noise_lo = 0x07u)
    {
        steps.push_back(XptStep{cmd, static_cast<uint16_t>(raw12 & 0x0FFFu), noise_hi, noise_lo, err});
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        ++begin_ops;
        last_freq   = context.config.freq;
        last_pin_cs = context.config.pin_cs;
        return spi::IBus::beginOperationBackend(context);
    }

    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        ++end_ops;
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    result_t<void> beginTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                        const spi::TransferDesc& desc, size_t tx_total, size_t rx_total) override
    {
        (void)context;
        (void)desc;
        (void)tx_total;
        (void)rx_total;
        return {};
    }

    result_t<void> transferChunkBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                        data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk) override
    {
        (void)context;
        EXPECT_EQ(tx_chunk.size, rx_chunk.size);
        if (tx_chunk.size < 3u || rx_chunk.size != tx_chunk.size) {
            return make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        seen_cmds.push_back(tx_chunk.data[0]);
        if (steps.empty()) {
            ADD_FAILURE() << "Unexpected SPI transfer cmd=0x" << std::hex << static_cast<int>(tx_chunk.data[0]);
            return make_unexpected(error::error_t::IO_ERROR);
        }
        const XptStep step = steps.front();
        steps.pop_front();
        EXPECT_EQ(tx_chunk.data[0], step.expected_cmd);
        EXPECT_EQ(tx_chunk.data[1], 0x00u);
        EXPECT_EQ(tx_chunk.data[2], 0x00u);
        if (step.err != error::error_t::OK) {
            return make_unexpected(step.err);
        }
        rx_chunk.data[0] = 0xFFu;  // Ignored during command byte
        rx_chunk.data[1] =
            static_cast<uint8_t>(((static_cast<unsigned int>(step.raw12) >> 5u) & 0x7Fu) | (step.noise_hi & 0x80u));
        rx_chunk.data[2] =
            static_cast<uint8_t>(((static_cast<unsigned int>(step.raw12) << 3u) & 0xF8u) | (step.noise_lo & 0x07u));
        rx_chunk.data[rx_chunk.size - 1u] = 0x00u;  // As full-duplex DMA on ESP32 may do.
        return {};
    }

    result_t<void> endTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context, bool aborted) override
    {
        (void)context;
        (void)aborted;
        return {};
    }
};

struct XptFixture : public testing::Test {
    spi::BusHandle bus{};
    FakeXptSpiBus* fake = nullptr;
    bool irq_active     = true;

    static bool readIrq(void* ctx) noexcept
    {
        return static_cast<XptFixture*>(ctx)->irq_active;
    }

    void SetUp() override
    {
        static uint8_t s_domain = 90u;
        auto res                = bus::GlobalBusRegistry::instance().acquireOrFind(
            ++s_domain, spi::BusHandle::kKind, bus::BusRole::Master,
            bus::ResourceKey::fromPins(spi::BusHandle::kKind, {25, 32, 39}),
            [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                auto ptr = std::make_unique<FakeXptSpiBus>();
                fake     = ptr.get();
                return std::unique_ptr<bus::IBus>(std::move(ptr));
            });
        ASSERT_TRUE(res.has_value());
        bus = spi::BusHandle{res.value()};
    }

    void TearDown() override
    {
        if (fake != nullptr) {
            EXPECT_TRUE(fake->steps.empty());
        }
        if (bus.valid()) {
            (void)bus::GlobalBusRegistry::instance().close(bus.token());
        }
    }

    void pushFullSample(uint16_t z1_a, uint16_t z2_a, uint16_t discard_x, uint16_t x0, uint16_t y0, uint16_t x1,
                        uint16_t y1, uint16_t x2, uint16_t y2, uint16_t z1_b, uint16_t z2_b)
    {
        fake->push(Xpt2046Touch::kCmdZ1, z1_a);
        fake->push(Xpt2046Touch::kCmdZ2, z2_a);
        fake->push(Xpt2046Touch::kCmdX, discard_x);
        fake->push(Xpt2046Touch::kCmdX, x0);
        fake->push(Xpt2046Touch::kCmdY, y0);
        fake->push(Xpt2046Touch::kCmdX, x1);
        fake->push(Xpt2046Touch::kCmdY, y1);
        fake->push(Xpt2046Touch::kCmdX, x2);
        fake->push(Xpt2046Touch::kCmdY, y2);
        fake->push(Xpt2046Touch::kCmdZ1, z1_b);
        fake->push(Xpt2046Touch::kCmdZ2, z2_b);
    }
};

TEST_F(XptFixture, InvalidArgumentsAndMaxFreq)
{
    Xpt2046Touch touch{};
    int32_t rx = 0, ry = 0;
    bool down = false;
    EXPECT_EQ(touch.readRawPoint(rx, ry, down), LHAL_IF_V2_CLOSED);

    EXPECT_EQ(touch.begin(spi::BusHandle{}, Xpt2046Config{}), LHAL_IF_V2_INVALID_ARGUMENT);

    Xpt2046Config bad{};
    bad.freq_hz = 0u;
    EXPECT_EQ(touch.begin(bus, bad), LHAL_IF_V2_INVALID_ARGUMENT);

    bad         = Xpt2046Config{};
    bad.freq_hz = 2500001u;
    EXPECT_EQ(touch.begin(bus, bad), LHAL_IF_V2_INVALID_ARGUMENT);

    bad       = Xpt2046Config{};
    bad.width = 0;
    EXPECT_EQ(touch.begin(bus, bad), LHAL_IF_V2_INVALID_ARGUMENT);

    bad          = Xpt2046Config{};
    bad.raw_left = bad.raw_right = 1000;
    EXPECT_EQ(touch.begin(bus, bad), LHAL_IF_V2_INVALID_ARGUMENT);

    bad              = Xpt2046Config{};
    bad.pressure_min = 0;
    EXPECT_EQ(touch.begin(bus, bad), LHAL_IF_V2_INVALID_ARGUMENT);

    // 2.5 MHz exact boundary succeeds.
    Xpt2046Config ok{};
    ok.pin_cs  = 33;
    ok.freq_hz = 2500000u;
    fake->push(Xpt2046Touch::kCmdX, 0u);
    ASSERT_EQ(touch.begin(bus, ok), LHAL_IF_V2_OK);
    EXPECT_EQ(fake->last_freq, 2500000u);
    EXPECT_EQ(fake->last_pin_cs, 33);
    touch.end();
}

TEST_F(XptFixture, CommandOrder12BitDecodeMedianAndSingleAccess)
{
    Xpt2046Touch touch{};
    Xpt2046Config cfg{};
    cfg.raw_left   = 0;
    cfg.raw_right  = 4095;
    cfg.raw_top    = 0;
    cfg.raw_bottom = 4095;
    cfg.width      = 4096;
    cfg.height     = 4096;

    fake->push(Xpt2046Touch::kCmdX, 0u);
    ASSERT_EQ(touch.begin(bus, cfg), LHAL_IF_V2_OK);
    fake->begin_ops = 0u;
    fake->end_ops   = 0u;
    fake->seen_cmds.clear();

    // Discard X=4095, samples X={3000, 1200, 2000} -> median 2000, Y={500, 3500, 1500} -> median 1500.
    pushFullSample(500u, 3800u, 4095u, 3000u, 500u, 1200u, 3500u, 2000u, 1500u, 500u, 3800u);

    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    ASSERT_EQ(frame.count, 1u);
    EXPECT_EQ(pt.x, 2000);
    EXPECT_EQ(pt.y, 1500);
    EXPECT_EQ(fake->begin_ops, 1u);
    EXPECT_EQ(fake->end_ops, 1u);
    const std::vector<uint8_t> expected_cmds = {
        Xpt2046Touch::kCmdZ1, Xpt2046Touch::kCmdZ2, Xpt2046Touch::kCmdX,  Xpt2046Touch::kCmdX,
        Xpt2046Touch::kCmdY,  Xpt2046Touch::kCmdX,  Xpt2046Touch::kCmdY,  Xpt2046Touch::kCmdX,
        Xpt2046Touch::kCmdY,  Xpt2046Touch::kCmdZ1, Xpt2046Touch::kCmdZ2,
    };
    EXPECT_EQ(fake->seen_cmds, expected_cmds);

    // Public raw sample reader returns median 12-bit coordinates before calibration.
    pushFullSample(600u, 3700u, 0u, 111u, 3333u, 2222u, 444u, 999u, 888u, 600u, 3700u);
    int32_t rx = 0, ry = 0;
    bool pressed = false;
    ASSERT_EQ(touch.readRawPoint(rx, ry, pressed), LHAL_IF_V2_OK);
    EXPECT_TRUE(pressed);
    EXPECT_EQ(rx, 999);
    EXPECT_EQ(ry, 888);
    touch.end();
}

TEST_F(XptFixture, PressureThresholdAndMidReadRelease)
{
    Xpt2046Touch touch{};
    Xpt2046Config cfg{};
    cfg.pressure_min = 300;
    fake->push(Xpt2046Touch::kCmdX, 0u);
    ASSERT_EQ(touch.begin(bus, cfg), LHAL_IF_V2_OK);

    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};

    // Pressure = 100 + (4095 - 3896) = 299 < 300 -> not pressed, stops after Z1/Z2.
    fake->push(Xpt2046Touch::kCmdZ1, 100u);
    fake->push(Xpt2046Touch::kCmdZ2, 3896u);
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);

    // Pressure = 100 + (4095 - 3895) = 300 >= 300 -> pressed.
    pushFullSample(100u, 3895u, 0u, 1950u, 1950u, 1950u, 1950u, 1950u, 1950u, 100u, 3895u);
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);

    // Mid-read release: pressed before sampling, released on post-sample Z1/Z2 re-check.
    pushFullSample(400u, 3700u, 0u, 1950u, 1950u, 1950u, 1950u, 1950u, 1950u, 50u, 4000u);
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    touch.end();
}

TEST_F(XptFixture, IrqGatingSkipsSpiWhenIdleAndPublishesRelease)
{
    Xpt2046Touch touch{};
    Xpt2046Config cfg{};
    cfg.read_irq_active = &readIrq;
    cfg.gpio_ctx        = this;
    fake->push(Xpt2046Touch::kCmdX, 0u);
    ASSERT_EQ(touch.begin(bus, cfg), LHAL_IF_V2_OK);
    fake->begin_ops = 0u;

    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};

    // Idle IRQ: zero SPI traffic; second read returns cached snapshot (same seq).
    irq_active = false;
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    const uint32_t idle_seq = frame.seq;
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    EXPECT_EQ(frame.seq, idle_seq);
    EXPECT_EQ(fake->begin_ops, 0u);

    // Active IRQ: runs SPI and reports contact.
    irq_active = true;
    pushFullSample(500u, 3800u, 0u, 1950u, 1950u, 1950u, 1950u, 1950u, 1950u, 500u, 3800u);
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);
    EXPECT_EQ(fake->begin_ops, 1u);

    // Release observed via IRQ without SPI traffic; subsequent idle read keeps same seq.
    irq_active = false;
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    const uint32_t rel_seq = frame.seq;
    ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    EXPECT_EQ(frame.seq, rel_seq);
    EXPECT_EQ(fake->begin_ops, 1u);
    touch.end();
}

TEST_F(XptFixture, CalibrationReverseBoundsAndSwapXY)
{
    // Reversed X (3700 -> 200), normal Y (200 -> 3700), 240x320.
    {
        Xpt2046Touch touch{};
        Xpt2046Config cfg{};
        cfg.width      = 240;
        cfg.height     = 320;
        cfg.raw_left   = 3700;
        cfg.raw_right  = 200;
        cfg.raw_top    = 200;
        cfg.raw_bottom = 3700;
        fake->push(Xpt2046Touch::kCmdX, 0u);
        ASSERT_EQ(touch.begin(bus, cfg), LHAL_IF_V2_OK);

        lhal_if_v2_touch_point_t pt{};
        lhal_if_v2_touch_frame_t frame{};

        // Top-left edge (raw_x=3700, raw_y=200) -> (0, 0)
        pushFullSample(500u, 3800u, 0u, 3700u, 200u, 3700u, 200u, 3700u, 200u, 500u, 3800u);
        ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(pt.x, 0);
        EXPECT_EQ(pt.y, 0);

        // Bottom-right edge (raw_x=200, raw_y=3700) -> (239, 319)
        pushFullSample(500u, 3800u, 0u, 200u, 3700u, 200u, 3700u, 200u, 3700u, 500u, 3800u);
        ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(pt.x, 239);
        EXPECT_EQ(pt.y, 319);

        // Out-of-range clamping: raw_x=4050 -> 0, raw_y=4050 -> 319; raw_x=50 -> 239, raw_y=50 -> 0.
        pushFullSample(500u, 3800u, 0u, 4050u, 4050u, 4050u, 4050u, 4050u, 4050u, 500u, 3800u);
        ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(pt.x, 0);
        EXPECT_EQ(pt.y, 319);

        pushFullSample(500u, 3800u, 0u, 50u, 50u, 50u, 50u, 50u, 50u, 500u, 3800u);
        ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(pt.x, 239);
        EXPECT_EQ(pt.y, 0);
        touch.end();
    }

    // swap_xy = true with reversed Y (3700 -> 200) on 320x240 landscape.
    {
        Xpt2046Touch touch{};
        Xpt2046Config cfg{};
        cfg.width      = 320;
        cfg.height     = 240;
        cfg.raw_left   = 200;
        cfg.raw_right  = 3700;
        cfg.raw_top    = 3700;
        cfg.raw_bottom = 200;
        cfg.swap_xy    = true;
        fake->push(Xpt2046Touch::kCmdX, 0u);
        ASSERT_EQ(touch.begin(bus, cfg), LHAL_IF_V2_OK);

        lhal_if_v2_touch_point_t pt{};
        lhal_if_v2_touch_frame_t frame{};
        // raw_x=3700 (mapped to y=0), raw_y=3700 (mapped to x=319).
        pushFullSample(500u, 3800u, 0u, 3700u, 3700u, 3700u, 3700u, 3700u, 3700u, 500u, 3800u);
        ASSERT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_OK);
        EXPECT_EQ(pt.x, 319);
        EXPECT_EQ(pt.y, 0);
        touch.end();
    }
}

TEST_F(XptFixture, SpiErrorsAreReturnedNotTreatedAsReleased)
{
    Xpt2046Touch touch{};

    // Error during begin() initial conversion fails begin().
    fake->push(Xpt2046Touch::kCmdX, 0u, error::error_t::IO_ERROR);
    EXPECT_EQ(touch.begin(bus, Xpt2046Config{}), LHAL_IF_V2_IO_ERROR);

    fake->push(Xpt2046Touch::kCmdX, 0u);
    ASSERT_EQ(touch.begin(bus, Xpt2046Config{}), LHAL_IF_V2_OK);

    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};

    // Error on Z1 check.
    fake->push(Xpt2046Touch::kCmdZ1, 0u, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_TIMEOUT_ERROR);

    // Error mid-sampling on second Y conversion.
    fake->push(Xpt2046Touch::kCmdZ1, 500u);
    fake->push(Xpt2046Touch::kCmdZ2, 3800u);
    fake->push(Xpt2046Touch::kCmdX, 0u);
    fake->push(Xpt2046Touch::kCmdX, 1000u);
    fake->push(Xpt2046Touch::kCmdY, 1000u);
    fake->push(Xpt2046Touch::kCmdX, 1000u);
    fake->push(Xpt2046Touch::kCmdY, 0u, error::error_t::IO_ERROR);
    EXPECT_EQ(touch.handle().read(&pt, 1u, frame), LHAL_IF_V2_IO_ERROR);
    touch.end();
}

TEST(CydPanelDetect, DecodeRddid1BitShiftAndFallback)
{
    using namespace lhal::v2::drivers::display;

    // ST7789 ID1=0x85 shifted right by 1 dummy bit:
    //   dummy=0 -> 0_1000010 1_... = {0x42, 0xC2, 0xA9, 0x00}
    //   dummy=1 -> 1_1000010 1_... = {0xC2, 0xC2, 0xA9, 0x00}
    const uint8_t st7789_dummy0[4] = {0x42u, 0xC2u, 0xA9u, 0x00u};
    const uint8_t st7789_dummy1[4] = {0xC2u, 0xC2u, 0xA9u, 0x00u};
    EXPECT_EQ(decodeRddidWithDummyBit(st7789_dummy0), 0x85u);
    EXPECT_EQ(decodeRddidWithDummyBit(st7789_dummy1), 0x85u);
    EXPECT_TRUE(isSt7789Rddid(st7789_dummy0));
    EXPECT_TRUE(isSt7789Rddid(st7789_dummy1));

    // ILI9341 (ID1=0x00), all-zero, all-ones, and other IDs -> not ST7789 (fall back to ILI9341).
    const uint8_t all_zero[4] = {0x00u, 0x00u, 0x00u, 0x00u};
    const uint8_t all_ones[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
    const uint8_t ili_id[4]   = {0x00u, 0x00u, 0x49u, 0x80u};
    const uint8_t other_id[4] = {0x49u, 0x80u, 0x00u, 0x00u};  // Decodes to 0x93
    EXPECT_EQ(decodeRddidWithDummyBit(all_zero), 0x00u);
    EXPECT_EQ(decodeRddidWithDummyBit(all_ones), 0xFFu);
    EXPECT_EQ(decodeRddidWithDummyBit(other_id), 0x93u);
    EXPECT_FALSE(isSt7789Rddid(all_zero));
    EXPECT_FALSE(isSt7789Rddid(all_ones));
    EXPECT_FALSE(isSt7789Rddid(ili_id));
    EXPECT_FALSE(isSt7789Rddid(other_id));

    // Unshifted 0x85 in raw[0] must NOT match (verifies the 1-bit dummy shift is applied).
    const uint8_t unshifted_85[4] = {0x85u, 0x00u, 0x00u, 0x00u};
    EXPECT_EQ(decodeRddidWithDummyBit(unshifted_85), 0x0Au);
    EXPECT_FALSE(isSt7789Rddid(unshifted_85));
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
