// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <lhal/v2/hal/display/panels/ili9881c.hpp>
#include <lhal/v2/hal/display/panels/st7121.hpp>
#include <lhal/v2/hal/display/panels/st7123.hpp>
#include <lhal/v2/hal/input/touch_gt911.hpp>
#include <lhal/v2/hal/input/touch_st7123.hpp>

#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

namespace {

using namespace lhal::v2::input;
using Bytes = std::vector<uint8_t>;

struct I2cStep {
    uint16_t addr = 0u;
    Bytes tx;
    Bytes rx;
    lhal_if_v2_status_t status = LHAL_IF_V2_OK;
};

class Tab5TouchTest : public testing::Test {
protected:
    std::deque<I2cStep> steps;

    static lhal_if_v2_status_t transfer(void* ctx, uint64_t token, const lhal_if_v2_i2c_target_t* target,
                                        const lhal_if_v2_i2c_msg_t* msgs, size_t count) noexcept
    {
        auto& q = static_cast<Tab5TouchTest*>(ctx)->steps;
        if (q.empty()) {
            ADD_FAILURE() << "Unexpected I2C transfer to 0x" << std::hex << target->addr;
            return LHAL_IF_V2_IO_ERROR;
        }
        const I2cStep step = q.front();
        q.pop_front();
        EXPECT_EQ(token, 91u);
        EXPECT_EQ(target->addr, step.addr);
        const bool combined = !step.tx.empty() && !step.rx.empty();
        if (count != (combined ? 2u : 1u)) {
            ADD_FAILURE() << "Unexpected segment count " << count;
            return LHAL_IF_V2_IO_ERROR;
        }
        if (!step.tx.empty()) {
            EXPECT_EQ(Bytes(msgs[0].data, msgs[0].data + msgs[0].len), step.tx);
            ++msgs;
        }
        if (!step.rx.empty()) {
            if (msgs[0].len != step.rx.size()) {
                ADD_FAILURE() << "Read len " << msgs[0].len << " != expected " << step.rx.size();
                return LHAL_IF_V2_IO_ERROR;
            }
            if (step.status == LHAL_IF_V2_OK) {
                std::memcpy(msgs[0].data, step.rx.data(), msgs[0].len);
            }
        }
        return step.status;
    }

    lhal_if::v2::I2cHandle bus() noexcept
    {
        static constexpr lhal_if_v2_i2c_ops_t ops{transfer, nullptr};
        return lhal_if_v2_i2c_handle_t{this, &ops, 91u};
    }

    void TearDown() override
    {
        EXPECT_TRUE(steps.empty());
    }
};

TEST_F(Tab5TouchTest, Gt911MultiTouchReleaseClearAndErrors)
{
    Gt911Touch touch{};
    Gt911Config cfg{};
    cfg.i2c_addr     = 0x14u;
    cfg.lock_wait_us = 0u;

    // It answers, but its configuration is empty: it would never report a touch.
    steps.push_back({0x14u, {0x80u, 0x48u}, {0x00u, 0x00u, 0x00u, 0x00u}});
    EXPECT_EQ(touch.begin(bus(), cfg), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(touch.handle().valid());

    // begin() checks the configuration, then clears 0x814E = 0x00.
    steps.push_back({0x14u, {0x80u, 0x48u}, {0xD0u, 0x02u, 0x00u, 0x05u}});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}});
    ASSERT_EQ(touch.begin(bus(), cfg), LHAL_IF_V2_OK);

    lhal_if_v2_touch_point_t pts[5]{};
    lhal_if_v2_touch_frame_t frame{};

    // Buffer not ready (bit 7 = 0): returns WOULD_BLOCK (cached empty), no clear write.
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x00u}});
    EXPECT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);

    // 2 points (little-endian): pt0=(id=1, x=0x0123=291, y=0x0345=837, size=16),
    //                           pt1=(id=2, x=719, y=1279, size=0->1).
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x82u}});
    steps.push_back({0x14u,
                     {0x81u, 0x4Fu},
                     {
                         0x01u,
                         0x23u,
                         0x01u,
                         0x45u,
                         0x03u,
                         0x10u,
                         0x00u,
                         0x00u,
                         0x02u,
                         0xCFu,
                         0x02u,
                         0xFFu,
                         0x04u,
                         0x00u,
                         0x00u,
                         0x00u,
                     }});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    ASSERT_EQ(frame.count, 2u);
    EXPECT_EQ(pts[0].id, 1u);
    EXPECT_EQ(pts[0].x, 291);
    EXPECT_EQ(pts[0].y, 837);
    EXPECT_EQ(pts[0].size, 16u);
    EXPECT_EQ(pts[1].id, 2u);
    EXPECT_EQ(pts[1].x, 719);
    EXPECT_EQ(pts[1].y, 1279);
    EXPECT_EQ(pts[1].size, 1u);

    // Release (status=0x80, 0 points): publishes count=0 and clears 0x814E.
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x80u}});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);

    const Bytes one_point{0x01u, 0x23u, 0x01u, 0x45u, 0x03u, 0x10u, 0x00u, 0x00u};
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x81u}});
    steps.push_back({0x14u, {0x81u, 0x4Fu}, one_point});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    ASSERT_EQ(frame.count, 1u);

    // Out-of-range point count (>5) is an error, not a release: the contact stays.
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x8Fu}});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}});
    EXPECT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_PROTOCOL_ERROR);
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x00u}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 1u);

    // A failed clear does not lose the release that was read.
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x80u}});
    steps.push_back({0x14u, {0x81u, 0x4Eu, 0x00u}, {}, LHAL_IF_V2_I2C_BUS_ERROR});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);

    // Communication errors on the status read are propagated.
    steps.push_back({0x14u, {0x81u, 0x4Eu}, {0x00u}, LHAL_IF_V2_I2C_NO_ACK});
    EXPECT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_I2C_NO_ACK);
    touch.end();
}

TEST_F(Tab5TouchTest, St7123BigEndianMultiTouchReleaseAndErrors)
{
    St7123Touch touch{};
    St7123Config cfg{};
    cfg.i2c_addr     = 0x55u;
    cfg.lock_wait_us = 0u;

    // Zero FW version + zero max_touches -> DEVICE_MISMATCH.
    steps.push_back({0x55u, {0x00u, 0x00u}, {0x00u}});
    steps.push_back({0x55u, {0x00u, 0x09u}, {0x00u}});
    EXPECT_EQ(touch.begin(bus(), cfg), LHAL_IF_V2_DEVICE_MISMATCH);

    // Valid begin (FW version 3 = ST7123, max_touches = 5).
    steps.push_back({0x55u, {0x00u, 0x00u}, {0x03u}});
    steps.push_back({0x55u, {0x00u, 0x09u}, {0x05u}});
    ASSERT_EQ(touch.begin(bus(), cfg), LHAL_IF_V2_OK);
    EXPECT_EQ(touch.fwVersion(), 3u);

    lhal_if_v2_touch_point_t pts[5]{};
    lhal_if_v2_touch_frame_t frame{};

    // Multi-touch (big-endian): slot0 valid (x=0x01AB=427, y=0x03CD=973, area=20, int=40),
    //                           slot1 invalid,
    //                           slot2 valid (x=700=0x02BC, y=1200=0x04B0, area=0->1, int=0->1).
    steps.push_back({0x55u, {0x00u, 0x10u}, {0x08u}});  // with_coord = 1
    steps.push_back({0x55u, {0x00u, 0x09u}, {0x03u}});  // hw_max = 3
    steps.push_back({0x55u,
                     {0x00u, 0x14u},
                     {
                         0x81u, 0xABu, 0x03u, 0xCDu, 0x14u, 0x28u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
                         0x00u, 0x00u, 0x00u, 0x82u, 0xBCu, 0x04u, 0xB0u, 0x00u, 0x00u, 0x00u,
                     }});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    ASSERT_EQ(frame.count, 2u);
    EXPECT_EQ(pts[0].id, 0u);
    EXPECT_EQ(pts[0].x, 427);
    EXPECT_EQ(pts[0].y, 973);
    EXPECT_EQ(pts[0].size, 20u);
    EXPECT_EQ(pts[0].pressure, 40u);
    EXPECT_EQ(pts[1].id, 2u);
    EXPECT_EQ(pts[1].x, 700);
    EXPECT_EQ(pts[1].y, 1200);
    EXPECT_EQ(pts[1].size, 1u);
    EXPECT_EQ(pts[1].pressure, 1u);

    // Release (with_coord = 0): reports count=0, next idle keeps same seq.
    steps.push_back({0x55u, {0x00u, 0x10u}, {0x00u}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    const uint32_t rel_seq = frame.seq;

    steps.push_back({0x55u, {0x00u, 0x10u}, {0x00u}});
    ASSERT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_OK);
    EXPECT_EQ(frame.count, 0u);
    EXPECT_EQ(frame.seq, rel_seq);

    // Communication error is returned.
    steps.push_back({0x55u, {0x00u, 0x10u}, {0x00u}, LHAL_IF_V2_TIMEOUT_ERROR});
    EXPECT_EQ(touch.handle().read(pts, 5u, frame), LHAL_IF_V2_TIMEOUT_ERROR);
    touch.end();
}

TEST(Tab5PanelClassify, PureClassificationRules)
{
    EXPECT_EQ(classifyTab5Panel(true, 1u, false), Tab5PanelKind::St7121);
    EXPECT_EQ(classifyTab5Panel(true, 3u, false), Tab5PanelKind::St7123);
    EXPECT_EQ(classifyTab5Panel(true, 0u, false), Tab5PanelKind::Unknown);
    EXPECT_EQ(classifyTab5Panel(true, 2u, true), Tab5PanelKind::Unknown);
    EXPECT_EQ(classifyTab5Panel(true, 0xFFu, false), Tab5PanelKind::Unknown);
    EXPECT_EQ(classifyTab5Panel(false, 0u, true), Tab5PanelKind::Ili9881c);
    EXPECT_EQ(classifyTab5Panel(false, 0u, false), Tab5PanelKind::Unknown);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
