// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/hal/input/touch.hpp>
#include <lhal_if/v2/image/display.h>
#include <lhal_if/v2/input/touch_transform.h>
#include "support/gtest_watchdog.hpp"

extern "C" lhal_if_v2_status_t touch_c11_probe(lhal_if_v2_touch_panel_handle_t);

namespace {
using namespace lhal::v2::input;
constexpr lhal_if_v2_touch_panel_info_t info{-10, 30, 100, 199, LHAL_IF_V2_TOUCH_PANEL_CAP_MULTI_TOUCH, 2, 1, 1, 0};

struct Panel : TouchDevice<Panel, 2> {
    lhal_if_v2_touch_panel_info_t _info{};  // Deliberately hide the base member.
    uint16_t size              = 1;
    uint16_t flags             = 0;
    uint16_t last_capacity     = 0;
    int calls                  = 0;
    uint16_t count             = 2;
    lhal_if_v2_status_t status = LHAL_IF_V2_OK;
    int32_t x                  = 5;
    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* p, uint16_t capacity, uint16_t& n) noexcept
    {
        ++calls;
        last_capacity = capacity;
        n             = count;
        p[0]          = {x, 205, 7, size, size, flags};
        if (capacity >= 2) p[1] = {10, 110, 8, 0, 0, 0};
        return status;
    }
};
struct Powered : TouchDevice<Powered, 1> {
    bool sleeping = false;
    static lhal_if_v2_status_t sleep(void* ctx, uint64_t token, uint8_t value) noexcept
    {
        auto* self = static_cast<Powered*>(ctx);
        if (!self || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        self->sleeping = value != 0;
        self->publishEmpty();
        return LHAL_IF_V2_OK;
    }
    lhal_if_v2_status_t readRaw(lhal_if_v2_touch_point_t* p, uint16_t, uint16_t& n) noexcept
    {
        if (sleeping) return LHAL_IF_V2_WOULD_BLOCK;
        p[0] = {1, 100, 0, 1, 1, 0};
        n    = 1;
        return LHAL_IF_V2_OK;
    }
    bool powered = false;
    static lhal_if_v2_status_t setPower(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Powered*>(ctx);
        if (!self || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        self->powered = on != 0;
        return LHAL_IF_V2_OK;
    }
    const void* queryExtRaw(uint32_t id) noexcept
    {
        static constexpr lhal_if_v2_touch_panel_ext_power_t power{setPower, sleep};
        return id == LHAL_IF_V2_TOUCH_PANEL_EXT_POWER ? &power : nullptr;
    }
};

class Touch : public testing::Test {
protected:
    Panel a;
    TouchPanelHandle h;
    lhal_if_v2_touch_point_t p[2]{};
    lhal_if_v2_touch_frame_t f{};
    void SetUp() override
    {
        ASSERT_EQ(a.begin(info), LHAL_IF_V2_OK);
        h = a.handle();
    }
};

TEST_F(Touch, ValidationBeforeIO)
{
    auto r = h.raw();
    p[0].x = 42;
    f      = {9, 1, 0};
    EXPECT_EQ(r.ops->get_info(r.ctx, r.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(r.ops->read(r.ctx, r.token, p, 2, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.read(nullptr, 2, f), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.read(nullptr, 1, f), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.read(nullptr, 0, f), LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(h.read(p, 1, f), LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(p[0].x, 42);
    EXPECT_EQ(f.seq, 9u);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(a.calls, 0);
    EXPECT_EQ(touch_c11_probe(r), LHAL_IF_V2_OK);
    EXPECT_EQ(a.calls, 1);
}

TEST_F(Touch, Lifecycle)
{
    Panel b;
    EXPECT_FALSE(b.handle());
    EXPECT_FALSE(TouchPanelHandle{});
    for (auto bad : {0, 3, 4, 5}) {
        auto i = info;
        if (bad == 4)
            i.min_x = 31;
        else if (bad == 5)
            i.min_y = 200;
        else
            i.max_points = static_cast<uint16_t>(bad);
        EXPECT_EQ(b.begin(i), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_FALSE(b.handle());
        EXPECT_EQ(a.begin(i), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(a.handle().raw().token, h.raw().token);
    }
    ASSERT_TRUE(h);
    EXPECT_EQ(h.extPower(), nullptr);
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    a.end();
    EXPECT_FALSE(a.handle());
    EXPECT_EQ(h.read(p, 2, f), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(a.handle().read(p, 2, f), LHAL_IF_V2_CLOSED);
    auto i = info;
    ASSERT_EQ(a.begin(info), LHAL_IF_V2_OK);
    EXPECT_EQ(h.getInfo(i), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(h.read(p, 2, f), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(a.calls, 1);
    a.status = LHAL_IF_V2_WOULD_BLOCK;
    ASSERT_EQ(a.handle().read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 0u);
    EXPECT_EQ(f.count, 0);
}

TEST_F(Touch, ScaleReferences)
{
    constexpr uint32_t size = LHAL_IF_V2_TOUCH_PANEL_CAP_SIZE, pressure = LHAL_IF_V2_TOUCH_PANEL_CAP_PRESSURE;
    struct Case {
        uint32_t caps;
        uint16_t max_size, max_pressure;
        bool ok;
    };
    for (auto c :
         {Case{0, 1, 1, true}, Case{0, 0, 1, false}, Case{0, 1, 0, false}, Case{0, 2, 1, false}, Case{0, 1, 2, false},
          Case{size | pressure, 0, 255, false}, Case{size | pressure, 255, 0, false}, Case{size, 255, 2, false},
          Case{pressure, 2, 4095, false}, Case{size, 255, 1, true}, Case{pressure, 1, 4095, true},
          Case{size | pressure, 1, 1, true}, Case{size | pressure, 255, UINT16_MAX, true}}) {
        SCOPED_TRACE(testing::Message() << "caps=" << c.caps << " max_size=" << c.max_size
                                        << " max_pressure=" << c.max_pressure);
        Panel b;
        auto i         = info;
        i.caps         = info.caps | c.caps;
        i.max_size     = c.max_size;
        i.max_pressure = c.max_pressure;
        ASSERT_EQ(b.begin(i), c.ok ? LHAL_IF_V2_OK : LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(static_cast<bool>(b.handle()), c.ok);
        if (!c.ok) continue;
        // The declared scale is reported as given, never normalized.
        lhal_if_v2_touch_panel_info_t out{};
        ASSERT_EQ(b.handle().getInfo(out), LHAL_IF_V2_OK);
        EXPECT_EQ(out.max_size, c.max_size);
        EXPECT_EQ(out.max_pressure, c.max_pressure);
    }
    // A rejected scale keeps the live panel, like the other argument checks.
    auto i     = info;
    i.max_size = 0;
    EXPECT_EQ(a.begin(i), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(a.handle().raw().token, h.raw().token);
}

TEST_F(Touch, Extensions)
{
    Powered b;
    auto i       = info;
    i.max_points = 1;
    i.caps       = LHAL_IF_V2_TOUCH_PANEL_CAP_POWER;
    ASSERT_EQ(b.begin(i), LHAL_IF_V2_OK);
    auto handle       = b.handle();
    const auto* power = handle.extPower();
    ASSERT_NE(power, nullptr);
    ASSERT_NE(power->set_power, nullptr);
    const auto r = handle.raw();
    EXPECT_EQ(power->set_power(nullptr, r.token, 1), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(power->set_power(r.ctx, 0, 1), LHAL_IF_V2_CLOSED);
    EXPECT_FALSE(b.powered);
    EXPECT_EQ(power->set_power(r.ctx, r.token, 1), LHAL_IF_V2_OK);
    EXPECT_TRUE(b.powered);
    ASSERT_EQ(handle.read(p, 1, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    ASSERT_NE(power->set_sleep, nullptr);
    ASSERT_EQ(power->set_sleep(r.ctx, r.token, 1), LHAL_IF_V2_OK);
    ASSERT_EQ(handle.read(p, 1, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.seq, 2u);
    ASSERT_EQ(power->set_sleep(r.ctx, r.token, 0), LHAL_IF_V2_OK);
    EXPECT_EQ(handle.read(p, 0, f), LHAL_IF_V2_BUFFER_OVERFLOW);
    ASSERT_EQ(handle.read(p, 1, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.seq, 3u);
    ASSERT_EQ(handle.read(p, 1, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(f.seq, 4u);
    ASSERT_EQ(power->set_sleep(r.ctx, r.token, 0), LHAL_IF_V2_OK);
    ASSERT_EQ(b.begin(i), LHAL_IF_V2_OK);
    ASSERT_EQ(b.handle().read(p, 1, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.count, 1);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(handle.queryExt(0), nullptr);
    b.end();
    EXPECT_EQ(power->set_power(r.ctx, r.token, 0), LHAL_IF_V2_CLOSED);
    EXPECT_TRUE(b.powered);
    EXPECT_EQ(handle.extPower(), nullptr);
    auto ops      = *h.raw().ops;
    ops.query_ext = nullptr;
    auto raw      = h.raw();
    raw.ops       = &ops;
    EXPECT_TRUE(TouchPanelHandle{raw});
    EXPECT_EQ(TouchPanelHandle{raw}.extPower(), nullptr);
    ops.read = nullptr;
    EXPECT_FALSE(TouchPanelHandle{raw});
}

TEST_F(Touch, ConfiguredCapacity)
{
    auto i       = info;
    i.max_points = 1;
    i.caps       = 0;
    a.count      = 1;
    ASSERT_EQ(a.begin(i), LHAL_IF_V2_OK);
    h = a.handle();
    EXPECT_EQ(h.read(p, 0, f), LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(a.calls, 0);
    ASSERT_EQ(h.read(p, 1, f), LHAL_IF_V2_OK);
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(a.last_capacity, 1);
}

TEST_F(Touch, InvalidBackendStatus)
{
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    for (auto status :
         {LHAL_IF_V2_ASYNC_RUNNING, LHAL_IF_V2_CLOSED, LHAL_IF_V2_INVALID_ARGUMENT, LHAL_IF_V2_BUFFER_OVERFLOW}) {
        a.status = static_cast<lhal_if_v2_status_t>(status);
        a.x      = 19;
        f        = {23, 1, 7};
        EXPECT_EQ(h.read(p, 2, f), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(f.seq, 23u);
        EXPECT_EQ(f.count, 1);
        EXPECT_EQ(f.reserved, 7);
        a.status = LHAL_IF_V2_WOULD_BLOCK;
        ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
        EXPECT_EQ(f.seq, 1u);
        EXPECT_EQ(f.count, 2);
        EXPECT_EQ(p[0].x, 5);
    }
}

TEST_F(Touch, ShrinkAndReplay)
{
    auto i = info;
    i.caps |= LHAL_IF_V2_TOUCH_PANEL_CAP_HOVER | LHAL_IF_V2_TOUCH_PANEL_CAP_RELEASE_POINT;
    ASSERT_EQ(a.begin(i), LHAL_IF_V2_OK);
    h = a.handle();
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 2);
    EXPECT_FALSE(isTouchContact(p[1]));
    EXPECT_FALSE(isTouchHover(p[1]));
    a.count = 1;
    a.size  = 0;
    a.flags = LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 1);
    EXPECT_TRUE(isTouchHover(p[0]));
    a.status = LHAL_IF_V2_WOULD_BLOCK;
    a.size   = 1;
    a.flags  = 0;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 2u);
    EXPECT_EQ(f.count, 1);
    EXPECT_TRUE(isTouchHover(p[0]));
}

TEST_F(Touch, Snapshot)
{
    a.status = LHAL_IF_V2_WOULD_BLOCK;
    p[0].x   = 42;
    f        = {42, 2, 1};
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 0u);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(f.reserved, 0);
    EXPECT_EQ(p[0].x, 42);
    a.status = LHAL_IF_V2_OK;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(f.count, 2);
    a.x = 18;
    for (auto error : {LHAL_IF_V2_I2C_NO_ACK, LHAL_IF_V2_BUSY, LHAL_IF_V2_TIMEOUT_ERROR, LHAL_IF_V2_IO_ERROR}) {
        a.status = static_cast<lhal_if_v2_status_t>(error);
        f        = {42, 1, 9};
        EXPECT_EQ(h.read(p, 2, f), error);
        EXPECT_EQ(f.seq, 42u);
        EXPECT_EQ(f.count, 1);
        EXPECT_EQ(f.reserved, 9);
    }
    a.status = LHAL_IF_V2_OK;
    a.count  = 3;
    EXPECT_EQ(h.read(p, 2, f), LHAL_IF_V2_IO_ERROR);
    a.status = LHAL_IF_V2_WOULD_BLOCK;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(f.count, 2);
    EXPECT_EQ(p[0].x, 5);
    EXPECT_EQ(p[1].id, 8);
    a.status = LHAL_IF_V2_OK;
    a.count  = 0;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 2u);
    EXPECT_EQ(f.count, 0);
    EXPECT_EQ(lhal::v2::input::detail::nextTouchSequence(UINT32_MAX), 1u);
}

TEST_F(Touch, IndependentPanels)
{
    Panel b;
    auto early = b.handle();
    b.x        = 12;
    ASSERT_EQ(b.begin(info, {true, true, true}), LHAL_IF_V2_OK);
    auto i = info;
    EXPECT_NE(h.raw().token, b.handle().raw().token);
    EXPECT_EQ(early.read(p, 2, f), LHAL_IF_V2_CLOSED);
    ASSERT_EQ(b.handle().getInfo(i), LHAL_IF_V2_OK);
    EXPECT_EQ(i.min_x, 100);
    EXPECT_EQ(i.max_x, 199);
    EXPECT_EQ(i.min_y, -10);
    EXPECT_EQ(i.max_y, 30);
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    ASSERT_EQ(b.handle().read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(f.seq, 1u);
    EXPECT_EQ(p[0].x, 94);
    EXPECT_EQ(p[0].y, 8);
    EXPECT_EQ(p[1].x, 189);
    EXPECT_EQ(p[1].y, 10);
    b.end();
    a.status = LHAL_IF_V2_WOULD_BLOCK;
    ASSERT_EQ(h.read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(p[0].x, 5);
    EXPECT_EQ(p[0].y, 205);
    EXPECT_EQ(f.seq, 1u);
}

TEST_F(Touch, MirrorWide)
{
    auto i  = info;
    i.min_x = INT32_MIN;
    i.max_x = INT32_MAX;
    a.x     = INT32_MIN;
    ASSERT_EQ(a.begin(i, {false, true, false}), LHAL_IF_V2_OK);
    ASSERT_EQ(a.handle().read(p, 2, f), LHAL_IF_V2_OK);
    EXPECT_EQ(p[0].x, INT32_MAX);
    EXPECT_EQ(p[0].y, 205);
}

TEST_F(Touch, Contact)
{
    EXPECT_FALSE(isTouchContact(p[0]));
    EXPECT_FALSE(isTouchHover(p[0]));
    p[0].flags = LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER;
    EXPECT_TRUE(isTouchHover(p[0]));
    p[0].size = 1;
    EXPECT_TRUE(isTouchContact(p[0]));
    EXPECT_FALSE(isTouchHover(p[0]));
}

TEST_F(Touch, ArrayReadAndFirstTouchContact)
{
    using lhal_if::v2::firstTouchContact;
    EXPECT_EQ(firstTouchContact(nullptr, 2), nullptr);
    EXPECT_EQ(firstTouchContact(p, 0), nullptr);

    lhal_if_v2_touch_point_t small_buf[1]{};
    EXPECT_EQ(h.read(small_buf, f), LHAL_IF_V2_BUFFER_OVERFLOW);

    lhal_if_v2_touch_point_t buf[2]{};
    ASSERT_EQ(h.read(buf, f), LHAL_IF_V2_OK);
    ASSERT_EQ(f.count, 2);
    const auto* first = firstTouchContact(buf, f.count);
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(first, &buf[0]);

    buf[0].size        = 0;
    buf[0].flags       = LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER;
    buf[1].size        = 1;
    const auto* second = firstTouchContact(buf, 2);
    ASSERT_NE(second, nullptr);
    EXPECT_EQ(second, &buf[1]);

    buf[1].size  = 0;
    buf[1].flags = LHAL_IF_V2_TOUCH_POINT_FLAG_HOVER;
    EXPECT_EQ(firstTouchContact(buf, 2), nullptr);
}

TEST(TouchTransform, FloorBeforeRotation)
{
    const lhal_if_v2_touch_affine_t m{0, 1, -1, 1, 0, 1, 1, {}};
    lhal_if_v2_touch_point_t point{18, 0, 7, 1, 1, 0};
    ASSERT_EQ(lhal_if_v2_touch_apply_affine(&m, &point), LHAL_IF_V2_OK);
    EXPECT_EQ(point.x, -1);
    EXPECT_EQ(point.y, 9);
    struct Case {
        uint16_t degrees;
        int x, y;
    };
    for (auto c : {Case{0, -1, 9}, Case{90, 0, -1}, Case{180, 20, 0}, Case{270, 9, 20}}) {
        auto q = point;
        ASSERT_EQ(lhal_if_v2_touch_rotate(&q, 20, 10, c.degrees), LHAL_IF_V2_OK);
        EXPECT_EQ(q.x, c.x);
        EXPECT_EQ(q.y, c.y);
        EXPECT_EQ(q.id, 7);
    }
    EXPECT_EQ(lhal_if_v2_touch_rotate(&point, 20, 10, 45), LHAL_IF_V2_INVALID_ARGUMENT);
}
TEST(TouchTransform, Overflow)
{
    lhal_if_v2_touch_affine_t m{INT32_MIN, INT32_MIN, 1, 0, 0, 0, 31, {}};
    lhal_if_v2_touch_point_t point{INT32_MIN, INT32_MIN, 0, 0, 0, 0};
    EXPECT_EQ(lhal_if_v2_touch_apply_affine(&m, &point), LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(lhal_if_v2_touch_rotate(&point, 20, 10, 90), LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(point.x, INT32_MIN);
    m.shift = 32;
    EXPECT_EQ(lhal_if_v2_touch_apply_affine(&m, &point), LHAL_IF_V2_INVALID_ARGUMENT);
}
TEST(TouchTransform, ApplyTransformFlags)
{
    static_assert(static_cast<uint32_t>(LHAL_IF_V2_TOUCH_TRANSFORM_NONE) ==
                  static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_NONE));
    static_assert(static_cast<uint32_t>(LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY) ==
                  static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY));
    static_assert(static_cast<uint32_t>(LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X) ==
                  static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X));
    static_assert(static_cast<uint32_t>(LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y) ==
                  static_cast<uint32_t>(LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_Y));

    constexpr int32_t w = 20;
    constexpr int32_t h = 10;
    const lhal_if_v2_touch_point_t base{3, 2, 7, 1, 1, 0};
    struct Case {
        uint32_t flags;
        int32_t x;
        int32_t y;
    };
    for (auto c : {
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_NONE, 3, 2},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY, 2, 3},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X, 16, 2},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y, 3, 7},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X, 7, 3},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y, 2, 16},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y, 16, 7},
             Case{LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X |
                      LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y,
                  7, 16},
         }) {
        auto q = base;
        ASSERT_EQ(lhal_if_v2_touch_apply_transform(&q, w, h, c.flags), LHAL_IF_V2_OK);
        EXPECT_EQ(q.x, c.x);
        EXPECT_EQ(q.y, c.y);
        EXPECT_EQ(q.id, 7);
    }

    // Matches lhal_if_v2_touch_rotate() for 0/90/180/270 degrees.
    struct RotCase {
        uint16_t deg;
        uint32_t flags;
    };
    for (auto rc : {
             RotCase{0u, LHAL_IF_V2_TOUCH_TRANSFORM_NONE},
             RotCase{90u, LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X},
             RotCase{180u, LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y},
             RotCase{270u, LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y},
         }) {
        for (auto pt :
             {base, lhal_if_v2_touch_point_t{0, 0, 1, 1, 1, 0}, lhal_if_v2_touch_point_t{w - 1, h - 1, 2, 1, 1, 0}}) {
            auto r = pt;
            auto t = pt;
            ASSERT_EQ(lhal_if_v2_touch_rotate(&r, w, h, rc.deg), LHAL_IF_V2_OK);
            ASSERT_EQ(lhal_if_v2_touch_apply_transform(&t, w, h, rc.flags), LHAL_IF_V2_OK);
            EXPECT_EQ(t.x, r.x);
            EXPECT_EQ(t.y, r.y);
        }
    }

    // Errors leave point unchanged.
    auto p_err = base;
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(nullptr, w, h, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(&p_err, 0, h, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(&p_err, w, -1, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(&p_err, w, h, 1u << 3), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(p_err.x, base.x);
    EXPECT_EQ(p_err.y, base.y);

    lhal_if_v2_touch_point_t p_ovf{INT32_MIN, 0, 0, 0, 0, 0};
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(&p_ovf, w, h, LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(p_ovf.x, INT32_MIN);

    lhal_if_v2_touch_point_t p_ovf_y{0, INT32_MIN, 0, 0, 0, 0};
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(&p_ovf_y, w, h, LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_Y),
              LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(p_ovf_y.y, INT32_MIN);

    lhal_if_v2_touch_point_t p_ovf_swap{0, INT32_MIN, 0, 0, 0, 0};
    EXPECT_EQ(lhal_if_v2_touch_apply_transform(
                  &p_ovf_swap, w, h, LHAL_IF_V2_TOUCH_TRANSFORM_SWAP_XY | LHAL_IF_V2_TOUCH_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_BUFFER_OVERFLOW);
    EXPECT_EQ(p_ovf_swap.x, 0);
    EXPECT_EQ(p_ovf_swap.y, INT32_MIN);
}
}  // namespace
int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
