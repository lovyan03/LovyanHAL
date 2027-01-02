// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/drivers/touch/chsc6540.hpp>
#include <lhal/v2/drivers/touch/cst3530.hpp>
#include <lhal/v2/drivers/touch/cst820.hpp>
#include <lhal/v2/drivers/touch/cst9217.hpp>
#include <lhal/v2/drivers/touch/ft6336u.hpp>
#include "support/gtest_watchdog.hpp"
#include <deque>
#include <vector>
#include <cstring>

namespace {
using namespace lhal::v2::drivers::touch;
using namespace lhal::v2::input;
using Bytes = std::vector<uint8_t>;
struct Step {
    uint16_t address;
    Bytes tx, rx;
    lhal_if_v2_status_t result = LHAL_IF_V2_OK;
};

class Drivers : public testing::Test {
protected:
    std::deque<Step> steps;
    Ft6336uTouch ft;
    Chsc6540Touch chsc;
    Cst3530Touch cst;
    Ft6336uConfig fc;
    Chsc6540Config chcfg;
    Cst3530Config cc;
    bool active        = true;
    size_t reset_steps = 0, wake_steps = 0;
    int resets = 0, wakes = 0, delays = 0;
    lhal_if_v2_touch_point_t p[5]{};
    lhal_if_v2_touch_frame_t f{};
    lhal_if_v2_touch_panel_info_t info{};

    static lhal_if_v2_status_t transfer(void* ctx, uint64_t token, const lhal_if_v2_i2c_target_t* target,
                                        const lhal_if_v2_i2c_msg_t* m, size_t n)
    {
        auto& q = static_cast<Drivers*>(ctx)->steps;
        if (q.empty()) {
            ADD_FAILURE() << "unexpected I2C transaction";
            return LHAL_IF_V2_IO_ERROR;
        }
        const auto step = q.front();
        q.pop_front();
        EXPECT_EQ(token, 73u);
        EXPECT_EQ(target->addr, step.address);
        EXPECT_EQ(target->addr_10bit, 0);
        EXPECT_EQ(target->freq_hz, 400000u);
        EXPECT_EQ(target->lock_wait_us, 0u);
        const bool combined = !step.tx.empty() && !step.rx.empty();
        if (n != (combined ? 2u : 1u)) {
            ADD_FAILURE() << "segment count " << n;
            return LHAL_IF_V2_IO_ERROR;
        }
        if (!step.tx.empty()) {
            EXPECT_EQ(m->flags, combined ? LHAL_IF_V2_I2C_FLAG_NO_STOP : LHAL_IF_V2_I2C_FLAG_WRITE);
            EXPECT_EQ(Bytes(m->data, m->data + m->len), step.tx);
            ++m;
        }
        if (!step.rx.empty()) {
            EXPECT_EQ(m->flags, LHAL_IF_V2_I2C_FLAG_READ);
            if (m->len != step.rx.size()) {
                ADD_FAILURE() << "read length " << m->len << " expected " << step.rx.size();
                return LHAL_IF_V2_IO_ERROR;
            }
            if (step.result == LHAL_IF_V2_OK) std::memcpy(m->data, step.rx.data(), m->len);
        }
        return step.result;
    }
    lhal_if::v2::I2cHandle bus()
    {
        static constexpr lhal_if_v2_i2c_ops_t ops{transfer, nullptr};
        return lhal_if_v2_i2c_handle_t{this, &ops, 73};
    }
    static bool ready(void* ctx) noexcept
    {
        return static_cast<Drivers*>(ctx)->active;
    }
    void SetUp() override
    {
        fc.lock_wait_us = chcfg.lock_wait_us = cc.lock_wait_us = 0;
        fc.gpio_ctx = chcfg.gpio_ctx = cc.gpio_ctx = this;
        fc.pulse_reset = chcfg.pulse_reset = cc.pulse_reset = [](void* ctx) noexcept {
            auto* self = static_cast<Drivers*>(ctx);
            ++self->resets;
            self->reset_steps = self->steps.size();
        };
        fc.pulse_wake = [](void* ctx) noexcept {
            auto* self = static_cast<Drivers*>(ctx);
            ++self->wakes;
            self->wake_steps = self->steps.size();
        };
        cc.delay_ms = [](void* ctx, uint32_t ms) noexcept {
            EXPECT_EQ(ms, 20u);
            ++static_cast<Drivers*>(ctx)->delays;
        };
    }
    void TearDown() override
    {
        EXPECT_TRUE(steps.empty());
    }
    void ftInit()
    {
        steps.push_back({0x38, {0, 0}, {}});
        steps.push_back({0x38, {0xa3}, {0, 0, 0, 0, 0, 0x11}});
        steps.push_back({0x38, {0xa4, 0}, {}});
    }
    void chscInit()
    {
        steps.push_back({0x2E, {0x5A, 0x5A}, {}});
    }
    void chscSample(Bytes b, lhal_if_v2_status_t status = LHAL_IF_V2_OK)
    {
        b.resize(static_cast<size_t>(6u * chcfg.max_points - 1u));
        steps.push_back({0x2E, {0x02}, b, status});
    }
    void cstInit()
    {
        for (uint8_t cmd : Bytes{4, 4, 0, 12, 1}) steps.push_back({0x58, {0xd0, 0, cmd, 0}, {}});
    }
    void ftSample(Bytes b, lhal_if_v2_status_t status = LHAL_IF_V2_OK)
    {
        b.resize(1u + 6u * fc.max_points);
        steps.push_back({0x38, {2}, b, status});
    }
    void header(Bytes b, lhal_if_v2_status_t status = LHAL_IF_V2_OK)
    {
        b.resize(9);
        steps.push_back({0x58, {0xd0, 7, 0, 0}, b, status});
    }
    void ack(lhal_if_v2_status_t status = LHAL_IF_V2_OK)
    {
        steps.push_back({0x58, {0xd0, 0, 2, 0xab}, {}, status});
    }
    lhal_if_v2_status_t read(TouchPanelHandle h)
    {
        return h.read(p, 5, f);
    }
};

TEST_F(Drivers, BeginFailures)
{
    EXPECT_EQ(ft.begin({}, fc), LHAL_IF_V2_INVALID_ARGUMENT);
    fc.max_points = 3;
    EXPECT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_INVALID_ARGUMENT);
    cc.min_y = 480;
    EXPECT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(resets, 0);
    fc.max_points = 2;
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    auto old = ft.handle();
    steps.push_back({0x38, {0, 0}, {}});
    steps.push_back({0x38, {0xa3}, {1, 1, 1, 1, 1, 0}});
    EXPECT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_DEVICE_MISMATCH);
    EXPECT_FALSE(ft.handle());
    EXPECT_EQ(read(old), LHAL_IF_V2_CLOSED);
    steps.push_back({0x38, {0, 0}, {}, LHAL_IF_V2_I2C_NO_ACK});
    EXPECT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_FALSE(ft.handle());
    cc.min_y = 0;
    steps.push_back({0x58, {0xd0, 0, 4, 0}, {}});
    steps.push_back({0x58, {0xd0, 0, 4, 0}, {}, LHAL_IF_V2_WOULD_BLOCK});
    EXPECT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_BUSY);
    EXPECT_FALSE(cst.handle());
    EXPECT_EQ(delays, 1);
}

TEST_F(Drivers, FtEvents)
{
    ftInit();
    fc.read_int_active = ready;
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    auto h = ft.handle();
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 2);
    EXPECT_NE(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_POWER, 0u);
    // Unmeasured size and pressure are binary: full scale 1, no CAP bit.
    EXPECT_EQ(info.caps & (LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE | LHAL_IF_V2_TOUCH_PANEL_CAP_PRESSURE), 0u);
    EXPECT_EQ(info.max_size, 1);
    EXPECT_EQ(info.max_pressure, 1);
    active = false;
    ftSample({});
    Bytes two{2, 1, 0x23, 0x94, 0x56, 0, 0, 0x80, 5, 0x30, 6, 0, 0};
    ftSample(two);
    ftSample(two);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 2);
    EXPECT_EQ(p[0].x, 0x123);
    EXPECT_EQ(p[0].y, 0x456);
    EXPECT_EQ(p[0].id, 9);
    EXPECT_EQ(p[0].size, 1);
    EXPECT_EQ(p[0].pressure, 1);
    EXPECT_EQ(p[1].id, 3);
    EXPECT_EQ(p[1].size, 1);
    EXPECT_EQ(p[1].pressure, 1);
    two[1] = 0x41;
    ftSample(two);
    ftSample(two);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 2);
    EXPECT_EQ(p[0].size, 0);
    EXPECT_EQ(p[0].pressure, 0);
    EXPECT_EQ(p[0].id, 9);
    EXPECT_EQ(p[0].flags, 0);
    EXPECT_EQ(p[1].size, 1);
    EXPECT_EQ(p[1].pressure, 1);
    EXPECT_EQ(p[1].id, 3);
    ftSample({}, LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_EQ(read(h), LHAL_IF_V2_I2C_NO_ACK);
    ftSample({});
    ftSample({});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.seq, 3u);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 3u);
    active = true;
    ftSample({0x0f, 0xc0, 0, 0, 0, 0, 0, 0x80, 5, 0x30, 6});
    ftSample({0x0f, 0xc0, 0, 0, 0, 0, 0, 0x80, 5, 0x30, 6});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(p[0].id, 3);
}

TEST_F(Drivers, FtUpdateBetweenTheReadsStillReturnsThePoint)
{
    // The default: the controller updates its report between the first two reads.
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    ftSample({1, 0x80, 10, 0x20, 20});
    ftSample({1, 0x80, 12, 0x20, 21});
    ftSample({1, 0x80, 12, 0x20, 21});
    ASSERT_EQ(read(ft.handle()), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1);
    EXPECT_EQ(p[0].x, 12);
    EXPECT_EQ(p[0].y, 21);
}

TEST_F(Drivers, FtUnstable)
{
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    ftSample({1});
    ftSample({0});
    ftSample({1});
    EXPECT_EQ(read(ft.handle()), LHAL_IF_V2_BUSY);
    ftSample({1});
    ftSample({}, LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(read(ft.handle()), LHAL_IF_V2_BUSY);
}

TEST_F(Drivers, FtRepeatedWake)
{
    fc.stable_read_retries = 0;
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    const auto h = ft.handle();
    const auto r = h.raw();
    ASSERT_NE(h.extPower(), nullptr);
    ASSERT_NE(h.extPower()->set_sleep, nullptr);
    ftSample({1, 0, 3, 0x40, 4});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1);
    ASSERT_EQ(f.seq, 1u);
    ASSERT_EQ(h.extPower()->set_sleep(r.ctx, r.token, 0), LHAL_IF_V2_OK);
    EXPECT_EQ(wakes, 0);
    // A real observation must follow immediately, without an intervening empty frame.
    ftSample({1, 0, 3, 0x40, 4});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 2u);
    ASSERT_EQ(f.count, 1);
    EXPECT_EQ(p[0].id, 4);
    EXPECT_EQ(p[0].size, 1);
    steps.push_back({0x38, {0xa5, 3}, {}});
    ASSERT_EQ(h.extPower()->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_OK);
    ASSERT_EQ(h.extPower()->set_sleep(r.ctx, r.token, 2), LHAL_IF_V2_OK);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 3u);
    EXPECT_EQ(f.count, 0);
}

TEST_F(Drivers, FtSleep)
{
    fc.stable_read_retries = 0;
    fc.read_int_active     = ready;
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    EXPECT_EQ(reset_steps, 3u);
    auto h            = ft.handle();
    const auto r      = h.raw();
    const auto* power = h.extPower();
    ASSERT_NE(power, nullptr);
    EXPECT_EQ(power->set_power, nullptr);
    ASSERT_NE(power->set_sleep, nullptr);
    ftSample({1, 0, 3, 0, 4});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1);
    steps.push_back({0x38, {0xa5, 3}, {}, LHAL_IF_V2_I2C_NO_ACK});
    EXPECT_EQ(power->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_I2C_NO_ACK);
    for (auto failure :
         {LHAL_IF_V2_CLOSED, LHAL_IF_V2_INVALID_ARGUMENT, LHAL_IF_V2_BUFFER_OVERFLOW, LHAL_IF_V2_ASYNC_RUNNING}) {
        steps.push_back({0x38, {0xa5, 3}, {}, static_cast<lhal_if_v2_status_t>(failure)});
        EXPECT_EQ(power->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_IO_ERROR);
    }
    ftSample({1, 0, 3, 0, 4});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(f.seq, 2u);
    steps.push_back({0x38, {0xa5, 3}, {}});
    ASSERT_EQ(power->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_OK);
    // No read while asleep. INT is already active on wake.
    steps.push_back({0x38, {0xa5, 1}, {}});
    ASSERT_EQ(power->set_sleep(r.ctx, r.token, 0), LHAL_IF_V2_OK);
    EXPECT_EQ(wakes, 1);
    EXPECT_EQ(wake_steps, 1u);
    ftSample({1, 0, 9, 0, 6});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.seq, 4u);
    EXPECT_EQ(steps.size(), 1u);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(f.seq, 5u);
    EXPECT_EQ(p[0].x, 9);
    ft.end();
    EXPECT_EQ(power->set_sleep(r.ctx, r.token, 0), LHAL_IF_V2_CLOSED);
}

TEST_F(Drivers, CstRecords)
{
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    EXPECT_EQ(reset_steps, 5u);
    EXPECT_EQ(delays, 2);
    auto h = cst.handle();
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 5);
    EXPECT_EQ(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_POWER, 0u);
    EXPECT_EQ(info.caps & (LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE | LHAL_IF_V2_TOUCH_PANEL_CAP_PRESSURE), 0u);
    EXPECT_EQ(info.max_size, 1);
    EXPECT_EQ(info.max_pressure, 1);
    EXPECT_EQ(h.extPower(), nullptr);
    header({0, 0, 0, 0x12});
    steps.push_back({0x58, {}, {0x23, 0x56, 0, 0x41, 0x09, 5, 6, 0, 0, 0x23}});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 2);
    EXPECT_EQ(p[0].x, 0x123);
    EXPECT_EQ(p[0].y, 0x456);
    EXPECT_EQ(p[0].size, 0);
    EXPECT_EQ(p[0].pressure, 0);
    EXPECT_EQ(p[0].id, 9);
    EXPECT_EQ(p[1].size, 1);
    EXPECT_EQ(p[1].pressure, 1);
    EXPECT_EQ(p[1].id, 3);
    header({0, 0, 0, 1});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    header({0, 0, 0, 1, 0, 1, 0, 0, 7});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(p[0].size, 0);
    EXPECT_EQ(p[0].id, 7);
    header({});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
}

TEST_F(Drivers, CstBounds)
{
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    Bytes extra(45);
    extra[44] = 0x1b;
    header({0, 0, 0, 0x91});
    steps.push_back({0x58, {}, extra});
    ack();
    ASSERT_EQ(read(cst.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(p[0].id, 11);
    header({0, 0, 0, 0xa1});
    ack();
    EXPECT_EQ(read(cst.handle()), LHAL_IF_V2_PROTOCOL_ERROR);
}

TEST_F(Drivers, CstResync)
{
    cc.max_points      = 1;
    cc.read_int_active = ready;
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    auto h = cst.handle();
    for (bool malformed : {false, true}) {
        active = true;
        header({0, 0, 0, 1, 7, 8, 0, 0, 0x13});
        ack();
        ASSERT_EQ(read(h), LHAL_IF_V2_OK);
        ASSERT_EQ(f.count, 1);
        if (malformed) {
            header({0, 0, 0, 11});
        } else {
            header({0, 0, 0, 2});
            steps.push_back({0x58, {}, Bytes(5), LHAL_IF_V2_TIMEOUT_ERROR});
        }
        ack();
        EXPECT_EQ(read(h), malformed ? LHAL_IF_V2_PROTOCOL_ERROR : LHAL_IF_V2_TIMEOUT_ERROR);
        active = false;
        header({}, LHAL_IF_V2_I2C_NO_ACK);
        EXPECT_EQ(read(h), LHAL_IF_V2_I2C_NO_ACK);
        header({});
        ack();
        ASSERT_EQ(read(h), LHAL_IF_V2_OK);
        EXPECT_EQ(f.count, 0);
        const auto seq = f.seq;
        ASSERT_EQ(read(h), LHAL_IF_V2_OK);
        EXPECT_EQ(f.seq, seq);
    }
    active = true;
    for (auto record : {Bytes{0, 0, 0, 1, 0, 0, 0, 0, 7}, Bytes{0, 0, 0, 1, 0, 0, 1, 0, 0}}) {
        header(record);
        ack();
        ASSERT_EQ(read(h), LHAL_IF_V2_OK);
        ASSERT_EQ(f.count, 1);
        EXPECT_EQ(p[0].id, record[8]);
        EXPECT_EQ(p[0].size, 0);
    }
}

TEST_F(Drivers, InvalidBeginPreservesHandles)
{
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    auto a = ft.handle(), b = cst.handle();
    EXPECT_EQ(ft.begin({}, fc), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(cst.begin({}, cc), LHAL_IF_V2_INVALID_ARGUMENT);
    fc.max_points = 0;
    cc.i2c_addr   = 128;
    EXPECT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(a.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(b.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(resets, 2);
}

TEST_F(Drivers, TwoFtPanels)
{
    Ft6336uTouch second;
    fc.stable_read_retries = 0;
    ftInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    fc.i2c_addr = 0x39;
    ftInit();
    for (auto& step : steps) step.address = 0x39;
    ASSERT_EQ(second.begin(bus(), fc), LHAL_IF_V2_OK);
    const auto h = ft.handle();
    const auto r = h.raw();
    ASSERT_NE(h.extPower(), nullptr);
    ASSERT_NE(h.extPower()->set_sleep, nullptr);
    steps.push_back({0x38, {0xa5, 3}, {}});
    ASSERT_EQ(h.extPower()->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_OK);
    for (unsigned seq = 1; seq <= 2; ++seq) {
        ftSample({1, 0, 8, 0, 7});
        steps.back().address = 0x39;
        ASSERT_EQ(read(second.handle()), LHAL_IF_V2_OK);
        EXPECT_EQ(f.seq, seq);
        EXPECT_EQ(f.count, 1);
        if (seq == 1) {
            ASSERT_EQ(read(h), LHAL_IF_V2_OK);
            EXPECT_EQ(f.count, 0);
            ASSERT_EQ(read(h), LHAL_IF_V2_OK);
            EXPECT_EQ(f.count, 0);
            ft.end();
        }
    }
}

TEST_F(Drivers, CstAckResync)
{
    cc.read_int_active = ready;
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    const auto h = cst.handle();
    header({0, 0, 0, 1, 7, 8, 0, 0, 0x13});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1);
    header({});
    ack(LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_EQ(read(h), LHAL_IF_V2_I2C_NO_ACK);
    active = false;
    header({});
    ack();
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.seq, 2u);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 2u);
}

TEST_F(Drivers, CstErrors)
{
    cstInit();
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    auto h = cst.handle();
    header({}, LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_EQ(read(h), LHAL_IF_V2_I2C_NO_ACK);
    header({0, 0, 0, 2});
    steps.push_back({0x58, {}, Bytes(5), LHAL_IF_V2_TIMEOUT_ERROR});
    ack(LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_EQ(read(h), LHAL_IF_V2_TIMEOUT_ERROR);
    header({});
    ack(LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(read(h), LHAL_IF_V2_BUSY);
}

TEST_F(Drivers, IndependentPanels)
{
    fc.max_points          = 1;
    fc.stable_read_retries = 0;
    fc.axis.swap_xy        = true;
    cc.read_int_active     = ready;
    ftInit();
    cstInit();
    ASSERT_EQ(ft.begin(bus(), fc), LHAL_IF_V2_OK);
    ASSERT_EQ(cst.begin(bus(), cc), LHAL_IF_V2_OK);
    EXPECT_EQ(resets, 2);
    ftSample({1, 0, 5, 0x30, 6});
    ASSERT_EQ(read(ft.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(p[0].x, 6);
    EXPECT_EQ(p[0].y, 5);
    header({0, 0, 0, 1, 7, 8, 0, 0, 0x1a});
    ack();
    ASSERT_EQ(read(cst.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(p[0].id, 10);
    active = false;
    ftSample({});
    ASSERT_EQ(read(ft.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 2u);
    ft.end();
    ASSERT_EQ(read(cst.handle()), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(p[0].id, 10);
}

TEST_F(Drivers, Chsc6540BeginAndFailures)
{
    EXPECT_EQ(chsc.begin({}, chcfg), LHAL_IF_V2_INVALID_ARGUMENT);
    chcfg.max_points = 3;
    EXPECT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_INVALID_ARGUMENT);
    chcfg.max_points = 2;
    chcfg.min_x      = 320;
    EXPECT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_INVALID_ARGUMENT);
    chcfg.min_x = 0;
    EXPECT_EQ(resets, 0);

    chscInit();
    ASSERT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_OK);
    EXPECT_EQ(resets, 1);
    auto old = chsc.handle();
    ASSERT_EQ(old.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 2u);
    EXPECT_EQ(info.caps, LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH);
    EXPECT_EQ(info.max_size, 1u);
    EXPECT_EQ(info.max_pressure, 1u);

    // Invalid args preserve live instance.
    chcfg.max_points = 0;
    EXPECT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(chsc.handle().valid());
    chcfg.max_points = 2;

    // Hardware init failure invalidates old handle.
    steps.push_back({0x2E, {0x5A, 0x5A}, {}, LHAL_IF_V2_I2C_NO_ACK});
    EXPECT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_I2C_NO_ACK);
    EXPECT_FALSE(chsc.handle().valid());
    EXPECT_EQ(read(old), LHAL_IF_V2_CLOSED);
}

TEST_F(Drivers, Chsc6540DecodeIntRetriesAndAxis)
{
    chcfg.read_int_active     = ready;
    chcfg.stable_read_retries = 2u;
    chcfg.axis.mirror_x       = true;
    chscInit();
    ASSERT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_OK);
    auto h = chsc.handle();

    // Initial idle observation emits empty frame without I2C read, then stays quiet.
    active = false;
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);
    EXPECT_EQ(f.seq, 1u);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);
    EXPECT_EQ(f.seq, 1u);

    // Active 2-point stable read decodes coordinates and applies mirror_x.
    active = true;
    Bytes two{2, 0x00, 0x10, 0x00, 0x20, 0, 0, 0x01, 0x23, 0x00, 0xEF};
    chscSample(two);
    chscSample(two);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 2u);
    EXPECT_EQ(p[0].x, 319 - 0x010);
    EXPECT_EQ(p[0].y, 0x020);
    EXPECT_EQ(p[0].id, 0u);
    EXPECT_EQ(p[0].size, 1u);
    EXPECT_EQ(p[0].pressure, 1u);
    EXPECT_EQ(p[1].x, 319 - 0x123);
    EXPECT_EQ(p[1].y, 0x0EF);
    EXPECT_EQ(p[1].id, 1u);

    // Moving finger exhausts retries and keeps latest valid read.
    Bytes m1{1, 0x00, 0x30, 0x00, 0x40};
    Bytes m2{1, 0x00, 0x32, 0x00, 0x42};
    Bytes m3{1, 0x00, 0x35, 0x00, 0x44};
    chscSample(m1);
    chscSample(m2);
    chscSample(m3);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1u);
    EXPECT_EQ(p[0].x, 319 - 0x035);
    EXPECT_EQ(p[0].y, 0x044);

    // Lift-up transition emits count=0 without I2C read.
    active = false;
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);

    // Transient count=0 while INT is active must match on retry; matching contact wins.
    active = true;
    chscSample({0});
    Bytes held{1, 0x00, 0x50, 0x00, 0x60};
    chscSample(held);
    chscSample(held);
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1u);
    EXPECT_EQ(p[0].x, 319 - 0x050);
    EXPECT_EQ(p[0].y, 0x060);

    // Two matching count=0 reads while INT is active confirm release.
    chscSample({0});
    chscSample({0});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);

    // Invalid count > 2 on every attempt returns PROTOCOL_ERROR.
    chscSample({5});
    chscSample({4});
    chscSample({3});
    EXPECT_EQ(read(h), LHAL_IF_V2_PROTOCOL_ERROR);

    // Bus error is normalized (WOULD_BLOCK -> BUSY).
    chscSample({}, LHAL_IF_V2_WOULD_BLOCK);
    EXPECT_EQ(read(h), LHAL_IF_V2_BUSY);

    chsc.end();
    EXPECT_EQ(read(h), LHAL_IF_V2_CLOSED);
}

TEST_F(Drivers, Chsc6540SinglePointWithoutIntCallback)
{
    chcfg.max_points          = 1u;
    chcfg.stable_read_retries = 0u;
    chcfg.read_int_active     = nullptr;
    chscInit();
    ASSERT_EQ(chsc.begin(bus(), chcfg), LHAL_IF_V2_OK);
    auto h = chsc.handle();
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 1u);
    EXPECT_EQ(info.caps, 0u);

    chscSample({1, 0x00, 0x22, 0x00, 0x33});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1u);
    EXPECT_EQ(p[0].x, 0x022);
    EXPECT_EQ(p[0].y, 0x033);
    chsc.end();
}

TEST_F(Drivers, Cst820SleepNackAndContactDecode)
{
    Cst820Touch cst8;
    Cst820Config cfg{};
    cfg.lock_wait_us     = 0u;
    cfg.max_x            = 233;
    cfg.max_y            = 233;
    cfg.allow_sleep_nack = true;

    // Sleep NACK during begin() is allowed when allow_sleep_nack is true.
    steps.push_back({0x15u, {0x00u, 0x00u}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(cst8.begin(bus(), cfg), LHAL_IF_V2_OK);
    auto h = cst8.handle();
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 1u);
    EXPECT_EQ(info.max_x, 233);

    // First idle NACK emits count=0; second becomes WOULD_BLOCK. While it sleeps, an empty write is enough.
    steps.push_back({0x15u, {}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);
    steps.push_back({0x15u, {}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);

    // Wake up: lazy init succeeds, then retries invalid count > 1 and decodes valid point.
    steps.push_back({0x15u, {}, {}});
    steps.push_back({0x15u, {0x00u, 0x00u}, {}});
    steps.push_back({0x15u, {0xA7u}, {0xB7u, 0x77u, 0x02u}});
    steps.push_back({0x15u, {0xFAu, 0x20u}, {}});
    steps.push_back({0x15u, {0xEDu, 20u}, {}});
    steps.push_back({0x15u, {0x02u}, {2u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u}});
    steps.push_back({0x15u, {0x02u}, {1u, 0x00u, 100u, 0x00u, 150u, 0x00u}});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1u);
    EXPECT_EQ(p[0].x, 100);
    EXPECT_EQ(p[0].y, 150);
    EXPECT_EQ(p[0].size, 1u);

    // Transient NACK during active contact returns error instead of synthesizing a lift.
    steps.push_back({0x15u, {0x02u}, Bytes(6u, 0u), LHAL_IF_V2_I2C_NO_ACK});
    EXPECT_EQ(read(h), LHAL_IF_V2_I2C_NO_ACK);
    cst8.end();
}

TEST_F(Drivers, Cst820SleepBehindABusError)
{
    Cst820Touch cst8;
    Cst820Config cfg{};
    cfg.lock_wait_us = 0u;

    // ESP-IDF reports a missing ACK as a bus error; the empty write tells the two apart.
    steps.push_back({0x15u, {0x00u, 0x00u}, {}, LHAL_IF_V2_I2C_BUS_ERROR});
    steps.push_back({0x15u, {}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(cst8.begin(bus(), cfg), LHAL_IF_V2_OK);
    auto h = cst8.handle();
    steps.push_back({0x15u, {}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);

    // Awake, then asleep again.
    steps.push_back({0x15u, {}, {}});
    steps.push_back({0x15u, {0x00u, 0x00u}, {}});
    steps.push_back({0x15u, {0xA7u}, {0xB7u, 0x77u, 0x02u}});
    steps.push_back({0x15u, {0xFAu, 0x20u}, {}});
    steps.push_back({0x15u, {0xEDu, 20u}, {}});
    steps.push_back({0x15u, {0x02u}, Bytes(6u, 0u)});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0u);
    steps.push_back({0x15u, {0x02u}, Bytes(6u, 0u), LHAL_IF_V2_I2C_BUS_ERROR});
    steps.push_back({0x15u, {}, {}, LHAL_IF_V2_I2C_NO_ACK});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);

    // A device that answers the empty write is not asleep: keep the error.
    steps.push_back({0x15u, {}, {}});
    steps.push_back({0x15u, {0x02u}, Bytes(6u, 0u), LHAL_IF_V2_I2C_BUS_ERROR});
    steps.push_back({0x15u, {}, {}});
    EXPECT_EQ(read(h), LHAL_IF_V2_I2C_BUS_ERROR);
    cst8.end();

    steps.push_back({0x15u, {0x00u, 0x00u}, {}, LHAL_IF_V2_I2C_BUS_ERROR});
    steps.push_back({0x15u, {}, {}});
    EXPECT_EQ(cst8.begin(bus(), cfg), LHAL_IF_V2_I2C_BUS_ERROR);
}

TEST_F(Drivers, Cst9217InitDecodeAndAck)
{
    Cst9217Touch cst9;
    Cst9217Config cfg{};
    cfg.lock_wait_us = 0u;
    cfg.delay_ms     = [](void*, uint32_t) noexcept {};

    steps.push_back({0x5Au, {0xD1u, 0x01u}, {}});
    steps.push_back({0x5Au, {0xD1u, 0xFCu}, {0x00u, 0x00u, 0xCAu, 0xCAu}});
    steps.push_back({0x5Au, {0xD2u, 0x04u}, {0x00u, 0x00u, 0x17u, 0x92u}});
    steps.push_back({0x5Au, {0xD1u, 0x09u}, {}});
    ASSERT_EQ(cst9.begin(bus(), cfg), LHAL_IF_V2_OK);

    auto h = cst9.handle();
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.max_points, 2u);
    EXPECT_NE(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH, 0u);
    EXPECT_NE(info.caps & LHAL_IF_V2_TOUCH_PANEL_CAP_TRACKING_ID, 0u);

    // 2 valid points: p0 id=0 (x=0x123=291, y=0x145=325), p1 id=1 (x=0x050=80, y=0x060=96).
    Bytes report(15u, 0u);
    report[0]  = 0x06u;  // id=0, pressed
    report[1]  = 0x12u;
    report[2]  = 0x14u;
    report[3]  = 0x35u;
    report[5]  = 2u;     // slots = 2
    report[6]  = 0xABu;  // valid marker
    report[7]  = 0x16u;  // id=1, pressed
    report[8]  = 0x05u;
    report[9]  = 0x06u;
    report[10] = 0x00u;
    steps.push_back({0x5Au, {0xD0u, 0x00u}, report});
    steps.push_back({0x5Au, {0xD0u, 0x00u, 0xABu}, {}});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 2u);
    EXPECT_EQ(p[0].id, 0u);
    EXPECT_EQ(p[0].x, 0x123);
    EXPECT_EQ(p[0].y, 0x145);
    EXPECT_EQ(p[1].id, 1u);
    EXPECT_EQ(p[1].x, 0x050);
    EXPECT_EQ(p[1].y, 0x060);

    // Duplicate ID is filtered out.
    report[7] = 0x06u;  // duplicate id=0
    steps.push_back({0x5Au, {0xD0u, 0x00u}, report});
    steps.push_back({0x5Au, {0xD0u, 0x00u, 0xABu}, {}});
    ASSERT_EQ(read(h), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1u);
    EXPECT_EQ(p[0].id, 0u);

    // Chip mismatch exits debug mode (0xD109) and returns DEVICE_MISMATCH.
    steps.push_back({0x5Au, {0xD1u, 0x01u}, {}});
    steps.push_back({0x5Au, {0xD1u, 0xFCu}, {0x00u, 0x00u, 0xCAu, 0xCAu}});
    steps.push_back({0x5Au, {0xD2u, 0x04u}, {0x00u, 0x00u, 0x99u, 0x99u}});
    steps.push_back({0x5Au, {0xD1u, 0x09u}, {}});
    EXPECT_EQ(cst9.begin(bus(), cfg), LHAL_IF_V2_DEVICE_MISMATCH);
    cst9.end();
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
