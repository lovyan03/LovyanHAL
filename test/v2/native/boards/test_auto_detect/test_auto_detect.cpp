// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/boards/auto_detect.hpp>
#include <lhal/v2/boards/m5stack/candidates.hpp>
#include <lhal/v2/boards/m5stack/i2c_util.hpp>
#include <lhal/v2/hal/i2c/virtual_bus.hpp>
#include "support/gtest_watchdog.hpp"
#include <memory>
#include <string>
#include <cstdio>
#include <type_traits>
#include <vector>

namespace {
using namespace lhal::v2::boards;
using lhal::v2::Hal;
using Status = AutoDetectStatus;
using Result = ProbeResult;

std::string events;
struct Counts {
    Result result = Result::NoMatch;
    int probes = 0, begins = 0, ends = 0, destroyed = 0;
    bool fail       = false;
    bool panel      = false;
    Hal* probed     = nullptr;
    Hal* started    = nullptr;
    void (*onEnd)() = nullptr;
    bool touch      = true;
};
template <int I>
struct alignas(32) Fake : BoardDevices {
    inline static Counts calls{};
    static Result probe(Hal& hal)
    {
        events += static_cast<char>('A' + I);
        calls.probed = &hal;
        ++calls.probes;
        return calls.result;
    }
    const char* name() const
    {
        return I == 0 ? "A" : I == 1 ? "B" : "C";
    }
    lhal::v2::result_t<void> begin(Hal& hal)
    {
        events += static_cast<char>('a' + I);
        calls.started = &hal;
        ++calls.begins;
        if (calls.fail) {
            std::snprintf(last_error_, sizeof last_error_, "power");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        if (calls.touch) {
            static const lhal_if_v2_touch_ops_t ops{
                [](void*, uint64_t, lhal_if_v2_touch_info_t*) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; },
                [](void*, uint64_t, lhal_if_v2_touch_point_t*, uint16_t,
                   lhal_if_v2_touch_frame_t*) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; },
                nullptr};
            touch_handle_ = lhal_if_v2_touch_handle_t{this, &ops, 1};
            touch_state_  = SlotState::Ready;
        } else {
            touch_handle_ = {};
            touch_state_  = SlotState::NotStarted;
        }
        panel_state_ = SlotState::Failed;
        if (calls.panel) {
            static const auto displayOps = [] {
                lhal_if_v2_display_ops_t d{};
                d.get_info = [](void*, uint64_t, lhal_if_v2_display_info_t*) -> lhal_if_v2_status_t {
                    return LHAL_IF_V2_OK;
                };
                d.write_rect = [](void*, uint64_t, uint16_t, uint16_t, const lhal_if_v2_image_const_view_t*,
                                  uint32_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
                d.flush      = [](void*, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t,
                             uint32_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; };
                return d;
            }();
            display_     = lhal_if_v2_display_handle_t{this, &displayOps, 2};
            panel_state_ = SlotState::Ready;
        }
        return {};
    }
    void end()
    {
        ++calls.ends;
        if (calls.onEnd) calls.onEnd();
    }
    ~Fake()
    {
        ++calls.destroyed;
    }
};
using A   = Fake<0>;
using B   = Fake<1>;
using C   = Fake<2>;
using All = ConcatBoardLists<BoardList<A>, BoardList<>, BoardList<B, C>>;
static_assert(std::is_same_v<All, BoardList<A, B, C>>);
static_assert(!std::is_copy_constructible_v<AutoBoard<All>>);
static_assert(std::is_same_v<lhal::v2::boards::m5stack::AutoBoard, AutoBoard<lhal::v2::boards::m5stack::Candidates>>);
class Detection : public testing::Test {
    void SetUp() override
    {
        events.clear();
        A::calls = B::calls = C::calls = Counts{};
    }
};

TEST_F(Detection, EvaluatesEveryCandidateBeforeStartingAny)
{
    constexpr Result values[] = {Result::Match, Result::NoMatch, Result::Indeterminate};
    for (auto a : values)
        for (auto b : values)
            for (auto c : values) {
                A::calls       = {a};
                B::calls       = {b};
                C::calls       = {c};
                int matches    = (a == Result::Match) + (b == Result::Match) + (c == Result::Match);
                bool uncertain = a == Result::Indeterminate || b == Result::Indeterminate || c == Result::Indeterminate;
                Status expected = uncertain      ? Status::Indeterminate
                                  : matches == 0 ? Status::NotFound
                                  : matches == 1 ? Status::Ok
                                                 : Status::Ambiguous;
                AutoBoard<All> first;
                AutoBoard<BoardList<C, B, A>> reversed;
                EXPECT_EQ(first.detectStatus(), Status::NotRun);
                EXPECT_EQ(first.begin(), expected);
                EXPECT_EQ(reversed.begin(), expected);
                EXPECT_EQ(first.detectStatus(), expected);
                EXPECT_STREQ(first.name(), reversed.name());
                for (auto calls : {A::calls, B::calls, C::calls}) {
                    EXPECT_EQ(calls.probes, 2);
                    EXPECT_EQ(calls.begins, expected == Status::Ok && calls.result == Result::Match ? 2 : 0);
                }
            }
}
TEST_F(Detection, RetryUntilSelectedThenKeepTypeEvenOnInitFailure)
{
    AutoBoard<All> board;
    EXPECT_EQ(board.begin(), Status::NotFound);
    B::calls.result = Result::Match;
    B::calls.fail   = true;
    EXPECT_EQ(board.begin(), Status::InitFailed);
    EXPECT_STREQ(board.lastError(), "power");
    EXPECT_EQ(board.detectStatus(), Status::InitFailed);
    EXPECT_EQ(board.panelState(), SlotState::NotStarted);
    EXPECT_EQ(board.touchState(), SlotState::NotStarted);
    EXPECT_EQ(board.displayCount(), 0u);
    EXPECT_EQ(board.touchCount(), 0u);
    B::calls.fail   = false;
    B::calls.result = Result::NoMatch;
    A::calls.result = Result::Match;
    EXPECT_EQ(board.begin(), Status::Ok);
    EXPECT_STREQ(board.name(), "B");
    EXPECT_EQ(B::calls.probes, 2);
    EXPECT_EQ(B::calls.destroyed, 1);
    EXPECT_EQ(A::calls.begins, 0);
}
TEST_F(Detection, RestartAndPartialDiscovery)
{
    A::calls.result = Result::Match;
    {
        AutoBoard<All> board;
        ASSERT_EQ(board.begin(), Status::Ok);
        EXPECT_EQ(board.displayCount(), 0u);
        EXPECT_FALSE(board.display(0).valid());
        EXPECT_EQ(board.panelState(), SlotState::Failed);
        EXPECT_EQ(board.touchState(), SlotState::Ready);
        EXPECT_EQ(board.touchCount(), 1u);
        EXPECT_TRUE(board.touch(0).valid());
        EXPECT_FALSE(board.touch(1).valid());
        EXPECT_FALSE(board.touchForDisplay(0).valid());
        board.end();
        board.end();
        EXPECT_EQ(board.touchCount(), 0u);
        EXPECT_EQ(board.touchState(), SlotState::NotStarted);
        A::calls.result = Result::NoMatch;
        C::calls.result = Result::Match;
        ASSERT_EQ(board.begin(), Status::Ok);
        EXPECT_STREQ(board.name(), "A");
        EXPECT_EQ(A::calls.probes, 1);
        EXPECT_EQ(C::calls.probes, 1);
        EXPECT_EQ(A::calls.begins, 2);
    }
    EXPECT_EQ(A::calls.ends, 2);
    EXPECT_EQ(A::calls.destroyed, 2);
}
TEST_F(Detection, RetriesUncertainAndAmbiguousBeforeStartingOnExplicitHal)
{
    Hal hal;
    AutoBoard<All> board;
    EXPECT_STREQ(board.lastError(), "");
    A::calls.result = Result::Match;
    B::calls.result = Result::Indeterminate;
    EXPECT_EQ(board.begin(hal), Status::Indeterminate);
    EXPECT_STREQ(board.lastError(), "Board probe inconclusive");
    B::calls.result = Result::Match;
    EXPECT_EQ(board.begin(hal), Status::Ambiguous);
    EXPECT_STREQ(board.lastError(), "Multiple matching boards");
    B::calls.result = Result::NoMatch;
    A::calls.panel  = true;
    ASSERT_EQ(board.begin(hal), Status::Ok);
    EXPECT_EQ(events, "ABCABCABCa");
    EXPECT_EQ(A::calls.started, &hal);
    for (auto calls : {A::calls, B::calls, C::calls}) EXPECT_EQ(calls.probed, &hal);
    EXPECT_STREQ(board.lastError(), "");
    EXPECT_EQ(board.panelState(), SlotState::Ready);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_FALSE(board.display(1).valid());
    EXPECT_TRUE(board.touchForDisplay(0).valid());
    EXPECT_FALSE(board.touchForDisplay(1).valid());
    static AutoBoard<All>* current;
    current        = &board;
    A::calls.onEnd = []() { current->end(); };
    board.end();
    EXPECT_EQ(A::calls.ends, 1);
    EXPECT_EQ(A::calls.destroyed, 1);
    EXPECT_EQ(board.detectStatus(), Status::NotRun);
    EXPECT_STREQ(board.lastError(), "");
}
TEST_F(Detection, DisplayOnlyBoardHasInvalidTouchForDisplay)
{
    Hal hal;
    AutoBoard<All> board;
    A::calls.result = Result::Match;
    A::calls.panel  = true;
    A::calls.touch  = false;
    ASSERT_EQ(board.begin(hal), Status::Ok);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_EQ(board.touchCount(), 0u);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_FALSE(board.touch(0).valid());
    EXPECT_FALSE(board.touchForDisplay(0).valid());
    EXPECT_EQ(board.panelState(), SlotState::Ready);
    EXPECT_EQ(board.touchState(), SlotState::NotStarted);
}
TEST_F(Detection, Empty)
{
    static_assert(std::is_same_v<m5stack::Candidates, BoardList<>>);
    AutoBoard<BoardList<>> empty;
    EXPECT_EQ(empty.begin(), Status::NotFound);
    EXPECT_STREQ(empty.lastError(), "No matching board");
    EXPECT_FALSE(empty.touch(0).valid());
    EXPECT_FALSE(empty.display(0).valid());
    empty.end();
}
namespace v2 = lhal::v2;
using Error  = v2::error::error_t;
class ProbeBus final : public v2::i2c::IBus {
    using Context = v2::bus::OperationContext<v2::i2c::MasterAccessConfig>;
    v2::bus::TransferTotals totals{};

public:
    struct Op {
        bool probe       = false;
        uint16_t address = 0;
        uint32_t freq    = 0;
        uint8_t reg      = 0;
    };

    ProbeBus()
    {
        _config.setPinScl(22).setPinSda(21);
    }
    Error addressError = Error::OK;
    Error readError    = Error::OK;
    uint16_t nackAddr  = 0xFFFFu;
    int probes = 0, reads = 0;
    int* closeCount = nullptr;
    std::vector<Op> ops;

protected:
    v2::bus::CloseOutcome closeBackend() override
    {
        if (closeCount) ++(*closeCount);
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
    v2::result_t<void> transferBackend(Context& ctx, const v2::i2c::TransferDesc& desc, v2::data::Source*, size_t,
                                       v2::data::Sink* dst, size_t len) override
    {
        ctx.runtime.ending = v2::bus::EndState::Released;
        totals             = {};
        if (desc.isIndependentProbe()) {
            ++probes;
            EXPECT_EQ(len, 0u);
            ops.push_back({true, ctx.config.address, ctx.config.freq, 0});
            if (ctx.config.address == nackAddr) return v2::make_unexpected(Error::I2C_NO_ACK);
            if (addressError != Error::OK) return v2::make_unexpected(addressError);
            return {};
        }
        ++reads;
        EXPECT_EQ(desc.prefix_len, 1u);
        const uint8_t reg = desc.prefix_len > 0 ? desc.prefix[0] : 0;
        ops.push_back({false, ctx.config.address, ctx.config.freq, reg});
        if (readError != Error::OK) return v2::make_unexpected(readError);
        if (!dst || len != 1) return v2::make_unexpected(Error::INVALID_ARGUMENT);
        auto buffer = dst->reserve(1);
        if (!buffer.has_value()) return v2::make_unexpected(buffer.error());
        uint8_t val = 0x00;
        if (ctx.config.address == 0x58 && reg == 0x10) {
            val = 0x23;
        } else if (ctx.config.address == 0x34 && reg == 0x03) {
            val = 0x4A;
        }
        buffer->data[0] = val;
        totals          = {0, 1};
        return dst->commit(1);
    }
    v2::result_t<v2::bus::TransferTotals> waitTransferBackend(Context&) override
    {
        return totals;
    }
    bool transferBusyBackend(Context&) override
    {
        return false;
    }
};

TEST(BoardProbe, IndependentAddressCheckAndSharedBusLifetime)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry    = v2::bus::GlobalBusRegistry::instance();
    const auto domain = hal.resourceDomain().ownerDomainId();
    const auto kind   = v2::types::bus_kind_t::I2C;
    const auto key    = v2::bus::ResourceKey::fromPins(kind, {22, 21});
    int closes        = 0;
    auto fake         = std::make_unique<ProbeBus>();
    auto* wire        = fake.get();
    wire->closeCount  = &closes;
    auto token        = registry.acquireOrFind(domain, kind, v2::bus::BusRole::Master, key,
                                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                            return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                                        });
    ASSERT_TRUE(token.has_value());
    auto run           = [&] { return m5stack::probeIds(hal, 21, 22, 400000, {{0x58, 0x10, 0x23}}); };
    wire->addressError = Error::I2C_NO_ACK;
    EXPECT_EQ(run(), Result::NoMatch);
    ASSERT_EQ(registry.occupiedCount(domain), 1u);
    EXPECT_EQ(closes, 0);
    wire->addressError = Error::I2C_BUS_ERROR;
    EXPECT_EQ(run(), Result::Indeterminate);
    EXPECT_EQ(wire->probes, 2);
    EXPECT_EQ(wire->reads, 0);
    wire->addressError = Error::OK;
    wire->readError    = Error::I2C_NO_ACK;
    EXPECT_EQ(run(), Result::NoMatch);
    wire->readError = Error::I2C_BUS_ERROR;
    EXPECT_EQ(run(), Result::Indeterminate);
    wire->readError = Error::OK;
    wire->ops.clear();
    EXPECT_EQ(run(), Result::Match);
    ASSERT_EQ(wire->ops.size(), 2u);
    EXPECT_TRUE(wire->ops[0].probe);
    EXPECT_EQ(wire->ops[0].address, 0x58u);
    EXPECT_EQ(wire->ops[0].freq, 400000u);
    EXPECT_FALSE(wire->ops[1].probe);
    EXPECT_EQ(wire->ops[1].address, 0x58u);
    EXPECT_EQ(wire->ops[1].freq, 400000u);
    EXPECT_EQ(wire->ops[1].reg, 0x10u);

    // Multi-ID full match verifies address, register, and frequency per entry.
    wire->ops.clear();
    EXPECT_EQ(m5stack::probeIds(hal, 21, 22, 100000, {{0x58, 0x10, 0x23}, {0x34, 0x03, 0x4A}}), Result::Match);
    ASSERT_EQ(wire->ops.size(), 4u);
    EXPECT_EQ(wire->ops[0].address, 0x58u);
    EXPECT_EQ(wire->ops[0].freq, 100000u);
    EXPECT_EQ(wire->ops[1].reg, 0x10u);
    EXPECT_EQ(wire->ops[2].address, 0x34u);
    EXPECT_EQ(wire->ops[2].freq, 100000u);
    EXPECT_EQ(wire->ops[3].address, 0x34u);
    EXPECT_EQ(wire->ops[3].reg, 0x03u);

    // Second ID value mismatch stops before third ID.
    wire->probes = wire->reads = 0;
    wire->ops.clear();
    EXPECT_EQ(m5stack::probeIds(hal, 21, 22, 400000, {{0x58, 0x10, 0x23}, {0x34, 0x03, 0x99}, {0x35, 0x03, 0x23}}),
              Result::NoMatch);
    EXPECT_EQ(wire->probes, 2);
    EXPECT_EQ(wire->reads, 2);
    ASSERT_EQ(wire->ops.size(), 4u);
    EXPECT_EQ(wire->ops[2].address, 0x34u);
    EXPECT_EQ(wire->ops[3].reg, 0x03u);

    // Second ID address NACK stops before reading its register.
    wire->probes = wire->reads = 0;
    wire->ops.clear();
    wire->nackAddr = 0x34;
    EXPECT_EQ(m5stack::probeIds(hal, 21, 22, 400000, {{0x58, 0x10, 0x23}, {0x34, 0x03, 0x4A}}), Result::NoMatch);
    EXPECT_EQ(wire->probes, 2);
    EXPECT_EQ(wire->reads, 1);
    ASSERT_EQ(wire->ops.size(), 3u);
    EXPECT_TRUE(wire->ops[2].probe);
    EXPECT_EQ(wire->ops[2].address, 0x34u);
    wire->nackAddr = 0xFFFFu;

    // Invalid pins fail bus acquisition and report Indeterminate.
    EXPECT_EQ(m5stack::probeIds(hal, -1, -1, 400000, {{0x58, 0x10, 0x23}}), Result::Indeterminate);

    EXPECT_EQ(closes, 0);
    EXPECT_TRUE(hal.I2C.close(v2::i2c::BusHandle{token.value()}).has_value());
    EXPECT_EQ(closes, 1);
}
TEST(BoardProbe, NewlyAcquiredBusIsClosed)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry    = v2::bus::GlobalBusRegistry::instance();
    const auto domain = hal.resourceDomain().ownerDomainId();
    v2::i2c::VirtualOpenDrainBus wire;
    v2::i2c::VirtualI2CPort scl{wire, v2::i2c::VirtualI2CPort::Line::SCL};
    v2::i2c::VirtualI2CPort sda{wire, v2::i2c::VirtualI2CPort::Line::SDA};
    v2::i2c::ScopedVirtualI2CGPIO gpio{scl, sda, hal.Gpio};
    EXPECT_EQ(m5stack::probeIds(hal, gpio.sda(), gpio.scl(), 400000, {{0x58, 0x10, 0x23}}), Result::NoMatch);
    EXPECT_EQ(registry.occupiedCount(domain), 0u);
}
}  // namespace
int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
