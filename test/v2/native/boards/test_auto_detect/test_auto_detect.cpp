// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/boards/auto_detect.hpp>
#include <lhal/v2/boards/m5stack/candidates.hpp>
#include <lhal/v2/boards/m5stack/esp32/core.hpp>
#include <lhal/v2/boards/m5stack/esp32s3/stopwatch.hpp>
#include <lhal/v2/boards/m5stack/i2c_util.hpp>
#include <lhal/v2/hal/i2c/virtual_bus.hpp>
#include "support/gtest_watchdog.hpp"
#include "support/scoped_mock_gpio.hpp"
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
            static const lhal_if_v2_touch_panel_ops_t ops{
                [](void*, uint64_t, lhal_if_v2_touch_panel_info_t*) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; },
                [](void*, uint64_t, lhal_if_v2_touch_point_t*, uint16_t,
                   lhal_if_v2_touch_frame_t*) -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; },
                nullptr};
            touch_handle_ = lhal_if_v2_touch_panel_handle_t{this, &ops, 1};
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
            display_ = lhal_if_v2_display_handle_t{this, &displayOps, 2};
            static const lhal::v2::display::BrightnessOps blOps{
                [](void*, uint64_t, uint16_t) noexcept -> lhal_if_v2_status_t { return LHAL_IF_V2_OK; },
                nullptr,
            };
            brightness_  = lhal::v2::display::BrightnessHandle{this, &blOps, 3};
            board_id_    = 2u;
            pmic_kind_   = PmicKind::Axp192;
            panel_kind_  = PanelKind::Ili9342E;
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
    EXPECT_EQ(board.touchPanelState(), SlotState::NotStarted);
    EXPECT_EQ(board.displayCount(), 0u);
    EXPECT_EQ(board.touchPanelCount(), 0u);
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
        EXPECT_EQ(board.touchPanelState(), SlotState::Ready);
        EXPECT_EQ(board.touchPanelCount(), 1u);
        EXPECT_TRUE(board.touchPanel(0).valid());
        EXPECT_FALSE(board.touchPanel(1).valid());
        EXPECT_FALSE(board.touchPanelForDisplay(0).valid());
        board.end();
        board.end();
        EXPECT_EQ(board.touchPanelCount(), 0u);
        EXPECT_EQ(board.touchPanelState(), SlotState::NotStarted);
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
    ASSERT_TRUE(hal.begin().has_value());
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
    EXPECT_TRUE(board.touchPanelForDisplay(0).valid());
    EXPECT_FALSE(board.touchPanelForDisplay(1).valid());
    static AutoBoard<All>* current;
    current        = &board;
    A::calls.onEnd = []() { current->end(); };
    board.end();
    EXPECT_EQ(A::calls.ends, 1);
    EXPECT_EQ(A::calls.destroyed, 1);
    EXPECT_EQ(board.detectStatus(), Status::NotRun);
    EXPECT_STREQ(board.lastError(), "");
    EXPECT_TRUE(hal.end().has_value());
}
TEST_F(Detection, DisplayOnlyBoardHasInvalidTouchPanelForDisplay)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    AutoBoard<All> board;
    A::calls.result = Result::Match;
    A::calls.panel  = true;
    A::calls.touch  = false;
    ASSERT_EQ(board.begin(hal), Status::Ok);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_EQ(board.touchPanelCount(), 0u);
    EXPECT_EQ(board.boardId(), 2u);
    EXPECT_EQ(board.pmicKind(), PmicKind::Axp192);
    EXPECT_EQ(board.panelKind(), PanelKind::Ili9342E);
    EXPECT_EQ(board.brightnessCount(), 1u);
    EXPECT_TRUE(board.brightness(0).valid());
    EXPECT_FALSE(board.brightness(1).valid());
    EXPECT_TRUE(board.brightnessForDisplay(0).valid());
    EXPECT_FALSE(board.brightnessForDisplay(1).valid());
    EXPECT_EQ(board.brightness(0).setLevel(1000u), LHAL_IF_V2_OK);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_FALSE(board.touchPanel(0).valid());
    EXPECT_FALSE(board.touchPanelForDisplay(0).valid());
    EXPECT_EQ(board.panelState(), SlotState::Ready);
    EXPECT_EQ(board.touchPanelState(), SlotState::NotStarted);
    board.end();
    EXPECT_TRUE(hal.end().has_value());
}
TEST_F(Detection, Empty)
{
    static_assert(std::is_same_v<m5stack::Candidates, BoardList<>>);
    AutoBoard<BoardList<>> empty;
    EXPECT_EQ(empty.begin(), Status::NotFound);
    EXPECT_STREQ(empty.lastError(), "No matching board");
    EXPECT_FALSE(empty.touchPanel(0).valid());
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
    uint8_t axpId      = 0x4Au;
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
            val = axpId;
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

// An application may lend a bus it created itself (native::borrowed), which acquire(cfg)
// refuses. Boards use it and leave it open.
TEST(BoardProbe, UsesABusLentByTheApplication)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry    = v2::bus::GlobalBusRegistry::instance();
    const auto domain = hal.resourceDomain().ownerDomainId();
    const auto kind   = v2::types::bus_kind_t::I2C;
    int closes        = 0;
    auto fake         = std::make_unique<ProbeBus>();
    auto* wire        = fake.get();
    wire->closeCount  = &closes;
    v2::bus::BindingDescriptor lent{};
    lent.provider  = 1u;
    lent.ownership = v2::bus::Ownership::Borrowed;
    auto token     = registry.acquireOrFind(
        domain, kind, v2::bus::BusRole::Master, v2::bus::ResourceKey::fromPins(kind, {22, 21}), lent,
        [](v2::bus::IBus&) -> v2::result_t<void> { return {}; },
        [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
            return std::unique_ptr<v2::bus::IBus>(std::move(fake));
        });
    ASSERT_TRUE(token.has_value());

    const auto cfg = v2::i2c::BusConfig{}.setPinSda(21).setPinScl(22);
    auto plain     = hal.I2C.acquire(cfg);
    ASSERT_FALSE(plain.has_value());
    EXPECT_EQ(plain.error(), Error::INVALID_STATE);

    auto tracked = hal.I2C.acquireTracked(cfg);
    ASSERT_FALSE(tracked.has_value());
    EXPECT_EQ(tracked.error(), Error::INVALID_STATE);

    auto open = hal.I2C.acquireOpen(cfg);
    ASSERT_TRUE(open.has_value());
    EXPECT_TRUE(open.value().handle.token() == token.value());
    EXPECT_FALSE(open.value().created);

    EXPECT_EQ(m5stack::probeIds(hal, 21, 22, 400000, {{0x58, 0x10, 0x23}}), Result::Match);
    EXPECT_EQ(closes, 0);
    EXPECT_TRUE(registry.isLive(token.value()));
    ASSERT_TRUE(registry.close(token.value()).has_value());
}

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

TEST(BoardHelpers, Axp192Core2FamilyClassificationCoversAllOutcomes)
{
    using m5stack::classifyAxp192Core2Family;
    using m5stack::classifyProbeResult;
    using m5stack::ProbeOutcome;

    EXPECT_EQ(classifyProbeResult({}), ProbeOutcome::Ack);
    EXPECT_EQ(classifyProbeResult(v2::make_unexpected(Error::I2C_NO_ACK)), ProbeOutcome::NoAck);
    EXPECT_EQ(classifyProbeResult(v2::make_unexpected(Error::I2C_BUS_ERROR)), ProbeOutcome::Fault);
    EXPECT_EQ(classifyProbeResult(v2::make_unexpected(Error::TIMEOUT_ERROR)), ProbeOutcome::Fault);

    constexpr ProbeOutcome all[] = {ProbeOutcome::Ack, ProbeOutcome::NoAck, ProbeOutcome::Fault};
    for (auto p38 : all) {
        for (auto p2e : all) {
            BoardId expected = kBoardIdUnknown;
            if (p38 == ProbeOutcome::Ack && p2e == ProbeOutcome::NoAck) {
                expected = m5stack::board_id::kM5StackCore2;
            } else if (p38 == ProbeOutcome::NoAck && p2e == ProbeOutcome::Ack) {
                expected = m5stack::board_id::kM5Tough;
            }
            EXPECT_EQ(classifyAxp192Core2Family(p38, p2e), expected);
        }
    }
}

class RecordingRawSpiBus final : public v2::spi::IBus {
    using Context = v2::bus::OperationContext<v2::spi::MasterAccessConfig>;

public:
    RecordingRawSpiBus()
    {
        _config.setPinClk(18).setPinMosi(23).setPinMiso(38);
    }

    std::vector<std::vector<uint8_t>> tx_log;
    bool fail_cmd58  = false;
    uint8_t resp_b6  = 0xFFu;
    uint8_t resp_b7  = 0xFFu;
    size_t rx_commit = 8u;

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
                                       v2::data::Sink* dst, size_t rx_len) override
    {
        ctx.runtime.ending = v2::bus::EndState::Released;
        std::vector<uint8_t> tx;
        if (src != nullptr && tx_len > 0u) {
            auto sp = src->peek(tx_len);
            if (!sp.has_value()) return v2::make_unexpected(sp.error());
            tx.assign(sp->data, sp->data + sp->size);
            (void)src->advance(sp->size);
        }
        const bool is_cmd58 = !tx.empty() && tx[0] == 0x7Au;
        tx_log.push_back(std::move(tx));
        if (is_cmd58 && fail_cmd58) {
            return v2::make_unexpected(Error::IO_ERROR);
        }
        totals_ = {tx_len, 0u};
        if (dst != nullptr && rx_len > 0u) {
            const size_t n = std::min(rx_len, rx_commit);
            if (n > 0u) {
                auto buf = dst->reserve(n);
                if (!buf.has_value()) return v2::make_unexpected(buf.error());
                std::fill_n(buf->data, n, uint8_t{0xAAu});
                if (n > 6u) buf->data[6] = resp_b6;
                if (n > 7u) buf->data[7] = resp_b7;
                auto c = dst->commit(n);
                if (!c.has_value()) return c;
            }
            totals_.rx = n;
        }
        return {};
    }
    v2::result_t<v2::bus::TransferTotals> waitTransferBackend(Context&) override
    {
        return totals_;
    }
    bool transferBusyBackend(Context&) override
    {
        return false;
    }

private:
    v2::bus::TransferTotals totals_{};
};

TEST(BoardHelpers, PrepareSharedSdSpiSkipsCmd0OnCmd58Failure)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry = v2::bus::GlobalBusRegistry::instance();
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
    auto fake      = std::make_unique<RecordingRawSpiBus>();
    auto* wire     = fake.get();
    auto token =
        registry.acquireOrFind(hal.resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI,
                               v2::bus::BusRole::Master, key, [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                   return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                               });
    ASSERT_TRUE(token.has_value());
    const v2::spi::BusHandle bus{token.value()};

    auto sawCmd = [&](uint8_t opcode) {
        for (const auto& t : wire->tx_log) {
            if (!t.empty() && t[0] == opcode) return true;
        }
        return false;
    };

    // CMD58 transfer error must NOT fall through to CMD0 on zero-initialized buffer.
    wire->tx_log.clear();
    wire->fail_cmd58 = true;
    m5stack::prepareSharedSdSpi(hal, bus, 4, 5);
    EXPECT_TRUE(sawCmd(0x7Au));
    EXPECT_FALSE(sawCmd(0x40u));

    // Short read must NOT trigger CMD0.
    wire->tx_log.clear();
    wire->fail_cmd58 = false;
    wire->rx_commit  = 6u;
    m5stack::prepareSharedSdSpi(hal, bus, 4, 5);
    EXPECT_TRUE(sawCmd(0x7Au));
    EXPECT_FALSE(sawCmd(0x40u));

    // Successful CMD58 with matching tail bytes (e.g. idle 0xFF/0xFF) sends CMD0.
    wire->tx_log.clear();
    wire->rx_commit = 8u;
    wire->resp_b6   = 0xFFu;
    wire->resp_b7   = 0xFFu;
    m5stack::prepareSharedSdSpi(hal, bus, 4, 5);
    EXPECT_TRUE(sawCmd(0x7Au));
    EXPECT_TRUE(sawCmd(0x40u));

    // Successful CMD58 with differing tail bytes skips CMD0.
    wire->tx_log.clear();
    wire->resp_b6 = 0x01u;
    wire->resp_b7 = 0xFFu;
    m5stack::prepareSharedSdSpi(hal, bus, 4, 5);
    EXPECT_TRUE(sawCmd(0x7Au));
    EXPECT_FALSE(sawCmd(0x40u));

    EXPECT_TRUE(hal.SPI.close(bus).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(BoardHelpers, ProbeAxpPmicClassifiesIdsAndPreservesSharedBus)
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

    wire->axpId = 0x03u;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::Match);
    wire->axpId = 0x4Au;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::Match);
    wire->axpId = 0x99u;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::NoMatch);
    wire->addressError = Error::I2C_NO_ACK;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::NoMatch);
    wire->addressError = Error::OK;
    wire->readError    = Error::I2C_NO_ACK;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::Indeterminate);
    wire->readError    = Error::OK;
    wire->addressError = Error::I2C_BUS_ERROR;
    EXPECT_EQ(m5stack::probeAxpPmic(hal), Result::Indeterminate);

    EXPECT_EQ(closes, 0);
    EXPECT_TRUE(hal.I2C.close(v2::i2c::BusHandle{token.value()}).has_value());
    EXPECT_EQ(closes, 1);
    EXPECT_TRUE(hal.end().has_value());
}

TEST(BoardHelpers, StopWatchProbeColdBootSafeWithoutIoe1)
{
    struct SwI2cBus final : v2::i2c::IBus {
        SwI2cBus()
        {
            _config.setPinScl(48).setPinSda(47);
        }
        bool ack_32       = true;
        bool ack_68       = true;
        bool ack_6e       = true;
        bool ack_15       = true;
        bool ack_5a       = false;
        bool ack_38       = false;
        uint16_t pm1      = 0x2050u;
        int pm1_nack_once = 0;
        int* closeCnt     = nullptr;

        v2::bus::CloseOutcome closeBackend() override
        {
            if (closeCnt) ++(*closeCnt);
            return v2::bus::CloseOutcome::success();
        }
        v2::result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return {};
        }
        v2::result_t<void> recoverAccessBackend(const v2::bus::OperationRuntime&) override
        {
            return {};
        }
        v2::result_t<void> endOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            return {};
        }
        v2::result_t<void> transferBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx,
                                           const v2::i2c::TransferDesc& desc, v2::data::Source*, size_t,
                                           v2::data::Sink* dst, size_t rx_len) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            totals             = {};
            if (desc.isIndependentProbe()) {
                bool ack = false;
                switch (ctx.config.address) {
                    case 0x32u:
                        ack = ack_32;
                        break;
                    case 0x68u:
                        ack = ack_68;
                        break;
                    case 0x6Eu:
                        if (pm1_nack_once > 0) {
                            --pm1_nack_once;
                            ack = false;
                        } else {
                            ack = ack_6e;
                        }
                        break;
                    case 0x15u:
                        ack = ack_15;
                        break;
                    case 0x5Au:
                        ack = ack_5a;
                        break;
                    case 0x38u:
                        ack = ack_38;
                        break;
                    default:
                        ack = false;
                        break;  // IOE1 (0x4F) absent during cold boot!
                }
                if (!ack) return v2::make_unexpected(Error::I2C_NO_ACK);
                return {};
            }
            if (ctx.config.address == 0x6Eu && dst != nullptr && rx_len == 2u) {
                auto buf = dst->reserve(2u);
                if (!buf.has_value()) return v2::make_unexpected(buf.error());
                buf->data[0] = static_cast<uint8_t>(pm1 & 0xFFu);
                buf->data[1] = static_cast<uint8_t>(pm1 >> 8);
                totals       = {0, 2};
                return dst->commit(2u);
            }
            return {};
        }
        v2::result_t<v2::bus::TransferTotals> waitTransferBackend(
            v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return totals;
        }
        v2::bus::TransferTotals totals{};
        bool transferBusyBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return false;
        }
        const char* backendName() const override
        {
            return "mock_sw_i2c";
        }
    };

    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry    = v2::bus::GlobalBusRegistry::instance();
    const auto domain = hal.resourceDomain().ownerDomainId();
    const auto kind   = v2::types::bus_kind_t::I2C;
    const auto key    = v2::bus::ResourceKey::fromPins(kind, {48, 47});
    int closes        = 0;
    auto fake         = std::make_unique<SwI2cBus>();
    auto* wire        = fake.get();
    wire->closeCnt    = &closes;
    auto token        = registry.acquireOrFind(domain, kind, v2::bus::BusRole::Master, key,
                                               [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                            return std::unique_ptr<v2::bus::IBus>(std::move(fake));
                                        });
    ASSERT_TRUE(token.has_value());

    // CST820 (0x15) matches even without IOE1 (0x4F) responding.
    EXPECT_EQ(m5stack::StopWatch::probe(hal), Result::Match);
    // Transient NACK on initial PM1 (0x6E) probe is retried and still matches.
    wire->pm1_nack_once = 1;
    EXPECT_EQ(m5stack::StopWatch::probe(hal), Result::Match);
    EXPECT_EQ(wire->pm1_nack_once, 0);
    // CST9217 (0x5A) matches too.
    wire->ack_15 = false;
    wire->ack_5a = true;
    EXPECT_EQ(m5stack::StopWatch::probe(hal), Result::Match);
    // PaperMono (0x38) is NoMatch.
    wire->ack_5a = false;
    wire->ack_38 = true;
    EXPECT_EQ(m5stack::StopWatch::probe(hal), Result::NoMatch);
    // Wrong PM1 ID is NoMatch.
    wire->ack_38 = false;
    wire->ack_15 = true;
    wire->pm1    = 0x1234u;
    EXPECT_EQ(m5stack::StopWatch::probe(hal), Result::NoMatch);

    EXPECT_EQ(closes, 0);
    EXPECT_TRUE(hal.I2C.close(v2::i2c::BusHandle{token.value()}).has_value());
    EXPECT_EQ(closes, 1);
    EXPECT_TRUE(hal.end().has_value());
}

struct CountingExternalBackend final : v2::bus::IHalBackend {
    int calls = 0;

    uint8_t ownerDomainId() const override
    {
        return 0;
    }
    v2::result_t<v2::bus::BusHandleToken> acquireBusPortable(v2::types::bus_kind_t, const v2::bus::ResourceKey&,
                                                             const v2::bus::IBusConfig&) override
    {
        ++calls;
        return v2::make_unexpected(Error::UNSUPPORTED);
    }
    v2::result_t<v2::bus::BusHandleToken> acquireBusPortableTracked(v2::types::bus_kind_t, const v2::bus::ResourceKey&,
                                                                    const v2::bus::IBusConfig&, bool& created) override
    {
        ++calls;
        created = false;
        return v2::make_unexpected(Error::UNSUPPORTED);
    }
    v2::result_t<v2::bus::BusHandleToken> acquireBusLogical(v2::types::bus_kind_t, const v2::bus::ResourceKey&,
                                                            const v2::bus::AllocationRequest&) override
    {
        ++calls;
        return v2::make_unexpected(Error::UNSUPPORTED);
    }
    v2::result_t<void> commitBuses(v2::types::bus_kind_t, v2::bus::Wait) override
    {
        ++calls;
        return {};
    }
};

struct CountingExternalBinding final : v2::bus::IHalBinding {
    CountingExternalBackend backend{};
    v2::bus::IHalBackend& halBackend() override
    {
        return backend;
    }
};

TEST_F(Detection, ParameterlessBeginStartsDefaultHalAndEndDoesNotCloseIt)
{
    auto& def = v2::getDefaultHal();
    ASSERT_TRUE(def.end().has_value());
    ASSERT_EQ(def.backend(), nullptr);

    A::calls.result = Result::Match;
    AutoBoard<All> board;
    EXPECT_EQ(board.begin(), Status::Ok);
    EXPECT_NE(def.backend(), nullptr);
    EXPECT_EQ(A::calls.started, &def);

    board.end();
    EXPECT_NE(def.backend(), nullptr);
    EXPECT_EQ(board.detectStatus(), Status::NotRun);
    ASSERT_TRUE(def.end().has_value());
}

TEST_F(Detection, ExplicitHalRejectsUnboundAndExternalBeforeIo)
{
    A::calls.result = Result::Match;

    // Unbound explicit Hal must be rejected with zero probes/begins and remain unbound.
    Hal unbound;
    AutoBoard<All> board;
    EXPECT_EQ(board.begin(unbound), Status::NotConnected);
    EXPECT_STREQ(board.lastError(), "HAL not connected");
    EXPECT_EQ(unbound.backend(), nullptr);
    EXPECT_EQ(A::calls.probes, 0);
    EXPECT_EQ(A::calls.begins, 0);

    AutoBoard<BoardList<>> empty;
    EXPECT_EQ(empty.begin(unbound), Status::NotConnected);
    EXPECT_EQ(unbound.backend(), nullptr);

    EXPECT_EQ(m5stack::probeIds(unbound, 21, 22, 400000, {{0x58, 0x10, 0x23}}), Result::Indeterminate);
    EXPECT_EQ(m5stack::probeAxpPmic(unbound), Result::Indeterminate);
    EXPECT_EQ(m5stack::StopWatch::probe(unbound), Result::Indeterminate);
    EXPECT_EQ(unbound.backend(), nullptr);

    // Externally bound Hal must be rejected with zero I/O.
    Hal remote;
    CountingExternalBackend* raw_backend = nullptr;
    ASSERT_TRUE(remote
                    .bindExternal([&]() -> v2::result_t<std::unique_ptr<v2::bus::IHalBinding>> {
                        auto b      = std::make_unique<CountingExternalBinding>();
                        raw_backend = &b->backend;
                        return std::unique_ptr<v2::bus::IHalBinding>(std::move(b));
                    })
                    .has_value());
    ASSERT_TRUE(remote.hasExternalBinding());

    EXPECT_EQ(board.begin(remote), Status::UnsupportedBinding);
    EXPECT_STREQ(board.lastError(), "External HAL binding not supported");
    EXPECT_EQ(A::calls.probes, 0);
    EXPECT_EQ(A::calls.begins, 0);
    EXPECT_EQ(raw_backend->calls, 0);

    EXPECT_EQ(m5stack::probeIds(remote, 21, 22, 400000, {{0x58, 0x10, 0x23}}), Result::Indeterminate);
    EXPECT_EQ(m5stack::probeAxpPmic(remote), Result::Indeterminate);
    EXPECT_EQ(m5stack::StopWatch::probe(remote), Result::Indeterminate);
    EXPECT_EQ(raw_backend->calls, 0);
    EXPECT_TRUE(remote.end().has_value());

    // Parameterless begin() also rejects an externally bound default Hal before I/O.
    auto& def = v2::getDefaultHal();
    ASSERT_TRUE(def.end().has_value());
    CountingExternalBackend* def_backend = nullptr;
    ASSERT_TRUE(def.bindExternal([&]() -> v2::result_t<std::unique_ptr<v2::bus::IHalBinding>> {
                       auto b      = std::make_unique<CountingExternalBinding>();
                       def_backend = &b->backend;
                       return std::unique_ptr<v2::bus::IHalBinding>(std::move(b));
                   })
                    .has_value());
    EXPECT_EQ(board.begin(), Status::UnsupportedBinding);
    EXPECT_EQ(A::calls.probes, 0);
    EXPECT_EQ(A::calls.begins, 0);
    EXPECT_EQ(def_backend->calls, 0);
    ASSERT_TRUE(def.end().has_value());
}

TEST_F(Detection, SingleCandidateAlwaysRunsProbe)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());

    AutoBoard<BoardList<A>> single;
    A::calls.result = Result::NoMatch;
    EXPECT_EQ(single.begin(hal), Status::NotFound);
    EXPECT_EQ(A::calls.probes, 1);
    EXPECT_EQ(A::calls.begins, 0);

    A::calls.result = Result::Match;
    EXPECT_EQ(single.begin(hal), Status::Ok);
    EXPECT_EQ(A::calls.probes, 2);
    EXPECT_EQ(A::calls.begins, 1);

    // Once selected, restarting on the same local Hal reuses the type without re-probing.
    single.end();
    A::calls.result = Result::NoMatch;
    EXPECT_EQ(single.begin(hal), Status::Ok);
    EXPECT_EQ(A::calls.probes, 2);
    EXPECT_EQ(A::calls.begins, 2);

    single.end();
    EXPECT_TRUE(hal.end().has_value());
}

TEST_F(Detection, RejectedBeginPreservesActiveBoard)
{
    Hal hal1;
    Hal hal2;
    Hal unbound;
    Hal remote;
    ASSERT_TRUE(hal1.begin().has_value());
    ASSERT_TRUE(hal2.begin().has_value());
    ASSERT_TRUE(remote
                    .bindExternal([]() -> v2::result_t<std::unique_ptr<v2::bus::IHalBinding>> {
                        return std::unique_ptr<v2::bus::IHalBinding>(std::make_unique<CountingExternalBinding>());
                    })
                    .has_value());

    A::calls.result = Result::Match;
    A::calls.panel  = true;
    AutoBoard<All> board;
    ASSERT_EQ(board.begin(hal1), Status::Ok);
    ASSERT_EQ(board.displayCount(), 1u);
    ASSERT_TRUE(board.display(0).valid());

    // Rejected calls must not end() or destroy the active board, while surfacing the rejection reason via lastError().
    EXPECT_EQ(board.begin(unbound), Status::NotConnected);
    EXPECT_STREQ(board.lastError(), "HAL not connected");
    EXPECT_EQ(board.detectStatus(), Status::Ok);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_EQ(A::calls.ends, 0);
    EXPECT_EQ(A::calls.probes, 1);

    EXPECT_EQ(board.begin(remote), Status::UnsupportedBinding);
    EXPECT_STREQ(board.lastError(), "External HAL binding not supported");
    EXPECT_EQ(board.detectStatus(), Status::Ok);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_EQ(A::calls.ends, 0);

    EXPECT_EQ(board.begin(hal2), Status::UnsupportedBinding);
    EXPECT_STREQ(board.lastError(), "Board cannot switch to a different HAL");
    EXPECT_EQ(board.detectStatus(), Status::Ok);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_EQ(A::calls.ends, 0);

    auto& def = v2::getDefaultHal();
    ASSERT_TRUE(def.end().has_value());
    EXPECT_EQ(board.begin(), Status::UnsupportedBinding);
    EXPECT_STREQ(board.lastError(), "Board cannot switch to a different HAL");
    EXPECT_EQ(def.backend(), nullptr);
    EXPECT_EQ(board.detectStatus(), Status::Ok);
    EXPECT_TRUE(board.display(0).valid());
    EXPECT_EQ(A::calls.ends, 0);

    board.end();
    EXPECT_STREQ(board.lastError(), "");
    EXPECT_EQ(A::calls.ends, 1);
    EXPECT_TRUE(remote.end().has_value());
    EXPECT_TRUE(hal2.end().has_value());
    EXPECT_TRUE(hal1.end().has_value());
}

TEST_F(Detection, ConcreteBoardAndSharedDomainRemoteAndEndingStates)
{
    // Concrete board (StopWatch) rejects unbound and externally bound Hal before I/O.
    Hal unbound;
    m5stack::StopWatch sw;
    auto unbound_res = sw.begin(unbound);
    ASSERT_FALSE(unbound_res.has_value());
    EXPECT_EQ(unbound_res.error(), Error::NOT_CONNECTED);
    EXPECT_EQ(unbound.backend(), nullptr);

    // Shared domain bound to Remote on hal_a: unjoined hal_b reports UnsupportedBinding / UNSUPPORTED.
    v2::ResourceDomain shared_dom;
    Hal hal_a{shared_dom};
    Hal hal_b{shared_dom};
    CountingExternalBackend* raw_backend = nullptr;
    ASSERT_TRUE(hal_a
                    .bindExternal([&]() -> v2::result_t<std::unique_ptr<v2::bus::IHalBinding>> {
                        auto b      = std::make_unique<CountingExternalBinding>();
                        raw_backend = &b->backend;
                        return std::unique_ptr<v2::bus::IHalBinding>(std::move(b));
                    })
                    .has_value());

    AutoBoard<All> board;
    EXPECT_EQ(board.begin(hal_b), Status::UnsupportedBinding);
    EXPECT_EQ(m5stack::StopWatch::probe(hal_b), Result::Indeterminate);
    auto remote_sw = sw.begin(hal_b);
    ASSERT_FALSE(remote_sw.has_value());
    EXPECT_EQ(remote_sw.error(), Error::UNSUPPORTED);
    auto remote_direct = sw.begin(hal_a);
    ASSERT_FALSE(remote_direct.has_value());
    EXPECT_EQ(remote_direct.error(), Error::UNSUPPORTED);
    EXPECT_EQ(raw_backend->calls, 0);
    ASSERT_TRUE(hal_a.end().has_value());

    // Partial Hal::end() leaving DomainBinding::Ending returns BUSY for concrete boards
    // and NotConnected with an ending diagnostic on AutoBoard.
    struct ToggleCloseBus final : v2::i2c::IBus {
        bool fail_close = false;
        ToggleCloseBus(v2::types::gpio_number_t sda, v2::types::gpio_number_t scl)
        {
            _config.setPinSda(sda).setPinScl(scl);
        }
        v2::bus::CloseOutcome closeBackend() override
        {
            if (fail_close) {
                return v2::bus::CloseOutcome::noMutation(Error::IO_ERROR);
            }
            return v2::bus::CloseOutcome::success();
        }
        v2::result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return {};
        }
        v2::result_t<void> endOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            return {};
        }
        v2::result_t<void> transferBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx,
                                           const v2::i2c::TransferDesc&, v2::data::Source*, size_t, v2::data::Sink*,
                                           size_t) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            return {};
        }
        v2::result_t<v2::bus::TransferTotals> waitTransferBackend(
            v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return {};
        }
        bool transferBusyBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return false;
        }
    };

    Hal ending_hal;
    ASSERT_TRUE(ending_hal.begin().has_value());
    auto& registry       = v2::bus::GlobalBusRegistry::instance();
    const auto domain    = ending_hal.resourceDomain().ownerDomainId();
    auto ok_bus          = std::make_unique<ToggleCloseBus>(1, 2);
    auto fail_bus        = std::make_unique<ToggleCloseBus>(3, 4);
    auto* fail_ptr       = fail_bus.get();
    fail_ptr->fail_close = true;
    ASSERT_TRUE(registry
                    .acquireOrFind(domain, v2::types::bus_kind_t::I2C, v2::bus::BusRole::Master,
                                   v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2C, {2, 1}),
                                   [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                       return std::unique_ptr<v2::bus::IBus>(std::move(ok_bus));
                                   })
                    .has_value());
    ASSERT_TRUE(registry
                    .acquireOrFind(domain, v2::types::bus_kind_t::I2C, v2::bus::BusRole::Master,
                                   v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2C, {4, 3}),
                                   [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                       return std::unique_ptr<v2::bus::IBus>(std::move(fail_bus));
                                   })
                    .has_value());
    auto partial_end = ending_hal.end();
    ASSERT_FALSE(partial_end.has_value());
    ASSERT_EQ(ending_hal.resourceDomain().binding(), v2::DomainBinding::Ending);

    EXPECT_EQ(detail::checkLocalHal(ending_hal), detail::HalBindingCheck::Ending);
    auto ending_sw = sw.begin(ending_hal);
    ASSERT_FALSE(ending_sw.has_value());
    EXPECT_EQ(ending_sw.error(), Error::BUSY);
    EXPECT_EQ(board.begin(ending_hal), Status::NotConnected);
    EXPECT_STREQ(board.lastError(), "HAL is ending; finish Hal::end() first");

    fail_ptr->fail_close = false;
    ASSERT_TRUE(ending_hal.end().has_value());
}

TEST_F(Detection, StartReuseRestrictedToSameLocalHal)
{
    Hal hal1;
    Hal hal2;
    ASSERT_TRUE(hal1.begin().has_value());
    ASSERT_TRUE(hal2.begin().has_value());

    A::calls.result = Result::Match;
    AutoBoard<All> board;
    ASSERT_EQ(board.begin(hal1), Status::Ok);
    EXPECT_EQ(A::calls.probes, 1);
    EXPECT_EQ(A::calls.begins, 1);

    // Same Hal after local rebind (bindingGeneration increases) reuses selected type without re-probing.
    const uint64_t gen_before = hal1.bindingGeneration();
    board.end();
    ASSERT_TRUE(hal1.end().has_value());
    ASSERT_TRUE(hal1.begin().has_value());
    EXPECT_GT(hal1.bindingGeneration(), gen_before);
    A::calls.result = Result::NoMatch;
    B::calls.result = Result::Match;
    EXPECT_EQ(board.begin(hal1), Status::Ok);
    EXPECT_STREQ(board.name(), "A");
    EXPECT_EQ(A::calls.probes, 1);
    EXPECT_EQ(A::calls.begins, 2);

    // Different locally bound Hal must be rejected without probing or starting.
    board.end();
    EXPECT_EQ(board.begin(hal2), Status::UnsupportedBinding);
    EXPECT_NE(board.lastError()[0], '\0');
    EXPECT_EQ(A::calls.probes, 1);
    EXPECT_EQ(A::calls.begins, 2);

    // Parameterless begin() targets default Hal (!= &hal1) and must not bind default Hal.
    auto& def = v2::getDefaultHal();
    ASSERT_TRUE(def.end().has_value());
    EXPECT_EQ(board.begin(), Status::UnsupportedBinding);
    EXPECT_EQ(def.backend(), nullptr);
    EXPECT_EQ(A::calls.begins, 2);

    // Same Hal when unbound or externally bound is rejected before starting.
    ASSERT_TRUE(hal1.end().has_value());
    EXPECT_EQ(board.begin(hal1), Status::NotConnected);
    EXPECT_EQ(A::calls.begins, 2);

    ASSERT_TRUE(hal1.bindExternal([]() -> v2::result_t<std::unique_ptr<v2::bus::IHalBinding>> {
                        return std::unique_ptr<v2::bus::IHalBinding>(std::make_unique<CountingExternalBinding>());
                    })
                    .has_value());
    EXPECT_EQ(board.begin(hal1), Status::UnsupportedBinding);
    EXPECT_EQ(A::calls.begins, 2);

    EXPECT_TRUE(hal1.end().has_value());
    EXPECT_TRUE(hal2.end().has_value());
}

TEST(BoardHelpers, OwnedBusRetainsOwnershipAcrossBusyCloseAndReacquire)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto& registry    = v2::bus::GlobalBusRegistry::instance();
    const auto domain = hal.resourceDomain().ownerDomainId();
    v2::i2c::VirtualOpenDrainBus wire;
    v2::i2c::VirtualI2CPort scl{wire, v2::i2c::VirtualI2CPort::Line::SCL};
    v2::i2c::VirtualI2CPort sda{wire, v2::i2c::VirtualI2CPort::Line::SDA};
    v2::i2c::ScopedVirtualI2CGPIO gpio{scl, sda, hal.Gpio};
    const auto cfg = v2::i2c::BusConfig{}.setPinSda(gpio.sda()).setPinScl(gpio.scl());

    // Unbound view fails pre-flight without touching state.
    Hal unbound_hal;
    v2::bus::OwnedBus<v2::i2c::BusHandle> slot;
    auto not_conn = slot.acquireOpen(unbound_hal.I2C, cfg);
    ASSERT_FALSE(not_conn.has_value());
    EXPECT_EQ(not_conn.error(), Error::NOT_CONNECTED);
    EXPECT_FALSE(slot.valid());
    EXPECT_FALSE(slot.owned());
    auto empty_close = slot.close();
    ASSERT_TRUE(empty_close.has_value());
    EXPECT_FALSE(empty_close.value());

    auto bus = slot.acquireOpen(hal.I2C, cfg);
    ASSERT_TRUE(bus.has_value());
    EXPECT_TRUE(slot.valid());
    EXPECT_TRUE(slot.owned());
    EXPECT_EQ(registry.occupiedCount(domain), 1u);

    // Pre-flight NOT_CONNECTED on an already-active slot preserves active handle and ownership.
    auto preflight_fail = slot.acquireOpen(unbound_hal.I2C, cfg);
    ASSERT_FALSE(preflight_fail.has_value());
    EXPECT_EQ(preflight_fail.error(), Error::NOT_CONNECTED);
    EXPECT_TRUE(slot.valid());
    EXPECT_TRUE(slot.owned());
    EXPECT_TRUE(slot.handle() == bus.value());

    // Another caller holds an active Access on the owned bus.
    v2::i2c::MasterAccessor other{bus.value(), v2::i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
    auto begun = other.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << v2::error::toString(begun.error());

    // First close fails with BUSY: active handle clears, but ownership stays retained.
    auto busy_close = slot.close();
    ASSERT_FALSE(busy_close.has_value());
    EXPECT_EQ(busy_close.error(), Error::BUSY);
    EXPECT_FALSE(slot.valid());
    EXPECT_TRUE(slot.owned());
    EXPECT_EQ(registry.occupiedCount(domain), 1u);

    // Different Hal cannot overwrite the busy owned slot.
    Hal hal2;
    ASSERT_TRUE(hal2.begin().has_value());
    auto busy_other = slot.acquireOpen(hal2.I2C, cfg);
    ASSERT_FALSE(busy_other.has_value());
    EXPECT_EQ(busy_other.error(), Error::BUSY);
    EXPECT_TRUE(slot.owned());

    // Different bus on the same Hal is rejected with BUSY without creating a second bus.
    v2::i2c::VirtualOpenDrainBus wire_alt;
    v2::i2c::VirtualI2CPort scl_alt{wire_alt, v2::i2c::VirtualI2CPort::Line::SCL};
    v2::i2c::VirtualI2CPort sda_alt{wire_alt, v2::i2c::VirtualI2CPort::Line::SDA};
    v2::i2c::ScopedVirtualI2CGPIO gpio_alt{scl_alt, sda_alt, hal.Gpio, 3};
    const auto cfg_alt = v2::i2c::BusConfig{}.setPinSda(gpio_alt.sda()).setPinScl(gpio_alt.scl());
    auto busy_alt      = slot.acquireOpen(hal.I2C, cfg_alt);
    ASSERT_FALSE(busy_alt.has_value());
    EXPECT_EQ(busy_alt.error(), Error::BUSY);
    EXPECT_FALSE(slot.valid());
    EXPECT_TRUE(slot.owned());
    EXPECT_EQ(registry.occupiedCount(domain), 1u);

    // Re-acquiring the same bus on the same Hal while still BUSY preserves ownership.
    auto reacquired = slot.acquireOpen(hal.I2C, cfg);
    ASSERT_TRUE(reacquired.has_value());
    EXPECT_TRUE(reacquired.value() == bus.value());
    EXPECT_TRUE(slot.valid());
    EXPECT_TRUE(slot.owned());

    // Still BUSY on second close.
    auto busy_close2 = slot.close();
    ASSERT_FALSE(busy_close2.has_value());
    EXPECT_EQ(busy_close2.error(), Error::BUSY);
    EXPECT_FALSE(slot.valid());
    EXPECT_TRUE(slot.owned());

    // Once the other caller finishes its Access, a retry of close() frees the bus.
    ASSERT_TRUE(other.endAccess().has_value());
    auto ok_close = slot.close();
    ASSERT_TRUE(ok_close.has_value());
    EXPECT_TRUE(ok_close.value());
    EXPECT_FALSE(slot.valid());
    EXPECT_FALSE(slot.owned());
    EXPECT_EQ(registry.occupiedCount(domain), 0u);

    // Clearing stale tracking when the bus was already closed externally.
    auto bus_ext = slot.acquireOpen(hal.I2C, cfg);
    ASSERT_TRUE(bus_ext.has_value());
    EXPECT_TRUE(slot.owned());
    ASSERT_TRUE(hal.I2C.close(bus_ext.value()).has_value());
    auto gone_close = slot.close();
    ASSERT_TRUE(gone_close.has_value());
    EXPECT_FALSE(gone_close.value());
    EXPECT_FALSE(slot.owned());

    // Clearing stale tracking when the owner Hal has been unbound.
    {
        Hal hal3;
        ASSERT_TRUE(hal3.begin().has_value());
        v2::bus::OwnedBus<v2::i2c::BusHandle> slot3;
        {
            v2::i2c::VirtualOpenDrainBus wire3;
            v2::i2c::VirtualI2CPort scl3{wire3, v2::i2c::VirtualI2CPort::Line::SCL};
            v2::i2c::VirtualI2CPort sda3{wire3, v2::i2c::VirtualI2CPort::Line::SDA};
            v2::i2c::ScopedVirtualI2CGPIO gpio3{scl3, sda3, hal3.Gpio};
            const auto cfg3 = v2::i2c::BusConfig{}.setPinSda(gpio3.sda()).setPinScl(gpio3.scl());
            auto bus3       = slot3.acquireOpen(hal3.I2C, cfg3);
            ASSERT_TRUE(bus3.has_value());
            EXPECT_TRUE(slot3.owned());
        }
        ASSERT_TRUE(hal3.end().has_value());
        auto unbound_close = slot3.close();
        ASSERT_TRUE(unbound_close.has_value());
        EXPECT_FALSE(unbound_close.value());
        EXPECT_FALSE(slot3.owned());
    }

    // Slot outliving its Hal after a BUSY close must close safely via domain ID without touching the gone Hal.
    {
        v2::bus::OwnedBus<v2::i2c::BusHandle> outer_slot;
        uint8_t saved_domain = 0u;
        {
            Hal inner_hal;
            ASSERT_TRUE(inner_hal.begin().has_value());
            saved_domain = inner_hal.resourceDomain().ownerDomainId();
            v2::i2c::VirtualOpenDrainBus wire4;
            v2::i2c::VirtualI2CPort scl4{wire4, v2::i2c::VirtualI2CPort::Line::SCL};
            v2::i2c::VirtualI2CPort sda4{wire4, v2::i2c::VirtualI2CPort::Line::SDA};
            v2::i2c::ScopedVirtualI2CGPIO gpio4{scl4, sda4, inner_hal.Gpio};
            const auto cfg4 = v2::i2c::BusConfig{}.setPinSda(gpio4.sda()).setPinScl(gpio4.scl());
            auto bus4       = outer_slot.acquireOpen(inner_hal.I2C, cfg4);
            ASSERT_TRUE(bus4.has_value());
            v2::i2c::MasterAccessor holder{bus4.value(),
                                           v2::i2c::MasterAccessConfig{}.setAddress(0x34).setFreq(400000)};
            auto lock = holder.beginAccess(v2::bus::WaitFor::ms(0));
            ASSERT_TRUE(lock.has_value()) << v2::error::toString(lock.error());
            auto busy4 = outer_slot.close();
            ASSERT_FALSE(busy4.has_value());
            EXPECT_EQ(busy4.error(), Error::BUSY);
            EXPECT_TRUE(outer_slot.owned());
            ASSERT_TRUE(holder.endAccess().has_value());
            // inner_hal is destroyed here without calling inner_hal.end() or outer_slot.close().
        }
        EXPECT_EQ(registry.occupiedCount(saved_domain), 1u);
        auto delayed_close = outer_slot.close();
        ASSERT_TRUE(delayed_close.has_value());
        EXPECT_TRUE(delayed_close.value());
        EXPECT_FALSE(outer_slot.owned());
        EXPECT_EQ(registry.occupiedCount(saved_domain), 0u);
    }

    // Shared local domain: ending one Hal leaves the bus live, and slot.close() still closes it by domain ID.
    {
        v2::ResourceDomain shared;
        Hal hal_a{shared};
        Hal hal_b{shared};
        ASSERT_TRUE(hal_a.begin().has_value());
        ASSERT_TRUE(hal_b.begin().has_value());
        v2::bus::OwnedBus<v2::i2c::BusHandle> shared_slot;
        {
            v2::i2c::VirtualOpenDrainBus wire5;
            v2::i2c::VirtualI2CPort scl5{wire5, v2::i2c::VirtualI2CPort::Line::SCL};
            v2::i2c::VirtualI2CPort sda5{wire5, v2::i2c::VirtualI2CPort::Line::SDA};
            v2::i2c::ScopedVirtualI2CGPIO gpio5{scl5, sda5, hal_a.Gpio};
            const auto cfg5 = v2::i2c::BusConfig{}.setPinSda(gpio5.sda()).setPinScl(gpio5.scl());
            auto bus5       = shared_slot.acquireOpen(hal_a.I2C, cfg5);
            ASSERT_TRUE(bus5.has_value());
            EXPECT_EQ(registry.occupiedCount(shared.ownerDomainId()), 1u);
            ASSERT_TRUE(hal_a.end().has_value());
            EXPECT_EQ(registry.occupiedCount(shared.ownerDomainId()), 1u);
            auto shared_close = shared_slot.close();
            ASSERT_TRUE(shared_close.has_value());
            EXPECT_TRUE(shared_close.value());
            EXPECT_FALSE(shared_slot.owned());
            EXPECT_EQ(registry.occupiedCount(shared.ownerDomainId()), 0u);
        }
        ASSERT_TRUE(hal_b.end().has_value());
    }

    EXPECT_TRUE(hal2.end().has_value());

    // SPI OwnedBus path: acquire on a pre-registered SPI bus borrows without owning or closing it.
    {
        Hal spi_hal;
        ASSERT_TRUE(spi_hal.begin().has_value());
        const auto spi_domain = spi_hal.resourceDomain().ownerDomainId();
        const auto spi_key    = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {18, 23, 38});
        auto spi_tok =
            registry.acquireOrFind(spi_domain, v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, spi_key,
                                   []() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                       return std::unique_ptr<v2::bus::IBus>(std::make_unique<RecordingRawSpiBus>());
                                   });
        ASSERT_TRUE(spi_tok.has_value());
        v2::bus::OwnedBus<v2::spi::BusHandle> spi_slot;
        auto got = spi_slot.acquire(spi_hal.SPI, v2::spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(38));
        ASSERT_TRUE(got.has_value());
        EXPECT_TRUE(spi_slot.valid());
        EXPECT_FALSE(spi_slot.owned());
        auto borrowed_close = spi_slot.close();
        ASSERT_TRUE(borrowed_close.has_value());
        EXPECT_FALSE(borrowed_close.value());
        EXPECT_FALSE(spi_slot.valid());
        EXPECT_TRUE(registry.isLive(spi_tok.value()));
        ASSERT_TRUE(spi_hal.SPI.close(v2::spi::BusHandle{spi_tok.value()}).has_value());
        ASSERT_TRUE(spi_hal.end().has_value());
    }
}

TEST(BoardHelpers, PublicProviderSupportHelpersWorkIndependently)
{
    const uint64_t dt1 = v2::display::nextToken();
    const uint64_t dt2 = v2::display::nextToken();
    EXPECT_NE(dt1, 0u);
    EXPECT_NE(dt2, 0u);
    EXPECT_NE(dt1, dt2);

    const uint64_t tt1 = v2::input::nextTouchToken();
    const uint64_t tt2 = v2::input::nextTouchToken();
    EXPECT_NE(tt1, 0u);
    EXPECT_NE(tt2, 0u);
    EXPECT_NE(tt1, tt2);

    EXPECT_EQ(v2::display::absStride(0), 0u);
    EXPECT_EQ(v2::display::absStride(320), 320u);
    EXPECT_EQ(v2::display::absStride(-320), 320u);
    EXPECT_EQ(v2::display::absStride(INT32_MIN), 2147483648u);

    // acquireTracked reports created=true on first acquire and created=false on hit.
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    {
        v2::i2c::VirtualOpenDrainBus wire;
        v2::i2c::VirtualI2CPort scl{wire, v2::i2c::VirtualI2CPort::Line::SCL};
        v2::i2c::VirtualI2CPort sda{wire, v2::i2c::VirtualI2CPort::Line::SDA};
        v2::i2c::ScopedVirtualI2CGPIO gpio{scl, sda, hal.Gpio};
        const auto cfg = v2::i2c::BusConfig{}.setPinSda(gpio.sda()).setPinScl(gpio.scl());

        auto first = hal.I2C.acquireTracked(cfg);
        ASSERT_TRUE(first.has_value());
        EXPECT_TRUE(first.value().created);
        auto second = hal.I2C.acquireTracked(cfg);
        ASSERT_TRUE(second.has_value());
        EXPECT_FALSE(second.value().created);
        EXPECT_TRUE(second.value().handle == first.value().handle);
        ASSERT_TRUE(hal.I2C.close(first.value().handle).has_value());
    }

    // resolveBusResources and panelOutput work through public display provider support.
    {
        auto spi = hal.SPI.acquireTracked(v2::spi::BusConfig{}.setPinClk(4).setPinMosi(5).setPinMiso(6));
        ASSERT_TRUE(spi.has_value());
        EXPECT_TRUE(spi.value().created);
        v2::display::BusResources res{};
        ASSERT_EQ(v2::display::resolveBusResources(spi.value().handle, nullptr, nullptr, res), LHAL_IF_V2_OK);
        EXPECT_EQ(res.gpio, &hal.Gpio);
        EXPECT_EQ(res.allocator, &hal.Memory);
        EXPECT_NE(res.lifetime, nullptr);
        auto pin = v2::display::panelOutput(*res.gpio, 9, true);
        ASSERT_TRUE(pin.has_value());
        EXPECT_TRUE(pin->read());

        // Caller-supplied overrides take precedence and avoid holding domain lifetime.
        v2::gpio::GPIOGroup custom_gpio{nullptr};
        v2::memory::Allocator custom_alloc{};
        v2::display::BusResources overridden{};
        ASSERT_EQ(v2::display::resolveBusResources(spi.value().handle, &custom_gpio, &custom_alloc, overridden),
                  LHAL_IF_V2_OK);
        EXPECT_EQ(overridden.gpio, &custom_gpio);
        EXPECT_EQ(overridden.allocator, &custom_alloc);
        EXPECT_EQ(overridden.lifetime, nullptr);

        // acquireOpen rejects incompatible config (different pin_dc) and malformed wiring.
        auto bad_cfg = hal.SPI.acquireOpen(v2::spi::BusConfig{}.setPinClk(4).setPinMosi(5).setPinMiso(6).setPinDc(15));
        ASSERT_FALSE(bad_cfg.has_value());
        EXPECT_EQ(bad_cfg.error(), Error::INVALID_STATE);
        auto bad_pin = hal.SPI.acquireOpen(v2::spi::BusConfig{}.setPinClk(-2).setPinMosi(5).setPinMiso(6));
        ASSERT_FALSE(bad_pin.has_value());
        EXPECT_EQ(bad_pin.error(), Error::INVALID_ARGUMENT);

        ASSERT_TRUE(hal.SPI.close(spi.value().handle).has_value());
    }

    // Bus without bound local resources (remote proxy equivalent) leaves unset pointers null.
    {
        auto& registry = v2::bus::GlobalBusRegistry::instance();
        const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {40, 41, 42});
        const auto tok =
            registry.acquireOrFind(hal.resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI,
                                   v2::bus::BusRole::Master, key, []() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                       return std::unique_ptr<v2::bus::IBus>(std::make_unique<RecordingRawSpiBus>());
                                   });
        ASSERT_TRUE(tok.has_value());
        const v2::spi::BusHandle unbound_spi{tok.value()};
        v2::display::BusResources res{};
        ASSERT_EQ(v2::display::resolveBusResources(unbound_spi, nullptr, nullptr, res), LHAL_IF_V2_OK);
        EXPECT_EQ(res.gpio, nullptr);
        EXPECT_EQ(res.allocator, nullptr);
        EXPECT_FALSE(res.is_local_hw);
        EXPECT_EQ(res.lifetime, nullptr);
        ASSERT_TRUE(hal.SPI.close(unbound_spi).has_value());
    }
    ASSERT_TRUE(hal.end().has_value());
}

TEST(BoardHelpers, OwnedBusRetainsOwnershipOnTeardownClosedAndInvalidArgument)
{
    struct FaultyCloseBus final : v2::i2c::IBus {
        enum class Mode { Ok, NoMutationClosed, PartialInvalidArg } mode = Mode::Ok;

        FaultyCloseBus()
        {
            _config.setPinSda(21).setPinScl(22);
        }

    protected:
        v2::bus::CloseOutcome closeBackend() override
        {
            if (mode == Mode::NoMutationClosed) {
                return v2::bus::CloseOutcome::noMutation(Error::CLOSED);
            }
            if (mode == Mode::PartialInvalidArg) {
                return v2::bus::CloseOutcome::partialOrUnknown(Error::INVALID_ARGUMENT);
            }
            return v2::bus::CloseOutcome::success();
        }
        v2::result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return {};
        }
        v2::result_t<void> endOperationBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            return {};
        }
        v2::result_t<void> transferBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>& ctx,
                                           const v2::i2c::TransferDesc&, v2::data::Source*, size_t, v2::data::Sink*,
                                           size_t) override
        {
            ctx.runtime.ending = v2::bus::EndState::Released;
            return {};
        }
        v2::result_t<v2::bus::TransferTotals> waitTransferBackend(
            v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return v2::bus::TransferTotals{};
        }
        bool transferBusyBackend(v2::bus::OperationContext<v2::i2c::MasterAccessConfig>&) override
        {
            return false;
        }
    };

    struct FaultyCloseBackend final : v2::bus::IHalBackend {
        uint8_t domain_id                 = 0u;
        FaultyCloseBus* last_bus          = nullptr;
        FaultyCloseBus::Mode initial_mode = FaultyCloseBus::Mode::Ok;
        int acquire_calls                 = 0;

        uint8_t ownerDomainId() const override
        {
            return domain_id;
        }
        v2::result_t<v2::bus::BusHandleToken> acquireBusPortableTracked(v2::types::bus_kind_t kind,
                                                                        const v2::bus::ResourceKey& id,
                                                                        const v2::bus::IBusConfig&,
                                                                        bool& created) override
        {
            ++acquire_calls;
            created = false;
            v2::bus::NativeClaim none;
            return v2::bus::GlobalBusRegistry::instance().acquireOrFind(
                domain_id, kind, v2::bus::BusRole::Master, id, v2::bus::BindingDescriptor{}, none,
                [](v2::bus::IBus&) -> v2::result_t<void> { return {}; },
                [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                    auto b   = std::make_unique<FaultyCloseBus>();
                    b->mode  = initial_mode;
                    last_bus = b.get();
                    return std::unique_ptr<v2::bus::IBus>(std::move(b));
                },
                &created);
        }
        v2::result_t<v2::bus::BusHandleToken> acquireBusLogical(v2::types::bus_kind_t, const v2::bus::ResourceKey&,
                                                                const v2::bus::AllocationRequest&) override
        {
            return v2::make_unexpected(Error::NOT_IMPLEMENTED);
        }
        v2::result_t<void> commitBuses(v2::types::bus_kind_t, v2::bus::Wait) override
        {
            return {};
        }
        bool portableConfigCompatible(v2::types::bus_kind_t, const v2::bus::IBusConfig& current,
                                      const v2::bus::IBusConfig& requested) const override
        {
            return v2::i2c::BusTraits::configCompatible(static_cast<const v2::i2c::IBusConfig&>(current),
                                                        static_cast<const v2::i2c::IBusConfig&>(requested));
        }
    };

    auto& registry = v2::bus::GlobalBusRegistry::instance();
    auto dom_res   = registry.allocateDomainId();
    ASSERT_TRUE(dom_res.has_value());
    FaultyCloseBackend backend;
    backend.domain_id = dom_res.value();
    v2::i2c::BusView view{&backend};
    const auto cfg = v2::i2c::BusConfig{}.setPinSda(21).setPinScl(22);

    // 1) NoMutation(CLOSED): bus stays Live, OwnedBus must retain ownership and return CLOSED error.
    {
        backend.initial_mode = FaultyCloseBus::Mode::NoMutationClosed;
        v2::bus::OwnedBus<v2::i2c::BusHandle> slot;
        auto h = slot.acquire(view, cfg);
        ASSERT_TRUE(h.has_value());
        ASSERT_TRUE(slot.owned());
        auto failed = slot.close();
        ASSERT_FALSE(failed.has_value());
        EXPECT_EQ(failed.error(), Error::CLOSED);
        EXPECT_TRUE(slot.owned());
        EXPECT_TRUE(registry.isLive(h.value().token()));

        // Re-acquiring the same live bus succeeds without invoking backend acquire again.
        const int calls_before = backend.acquire_calls;
        auto re                = slot.acquire(view, cfg);
        ASSERT_TRUE(re.has_value());
        EXPECT_TRUE(re.value() == h.value());
        EXPECT_EQ(backend.acquire_calls, calls_before);
        EXPECT_TRUE(slot.owned());

        // Once teardown succeeds, retry close() returns true and clears ownership.
        backend.last_bus->mode = FaultyCloseBus::Mode::Ok;
        auto retried           = slot.close();
        ASSERT_TRUE(retried.has_value());
        EXPECT_TRUE(retried.value());
        EXPECT_FALSE(slot.owned());
        EXPECT_EQ(registry.occupiedCount(backend.domain_id), 0u);
    }

    // 2) PartialOrUnknown(INVALID_ARGUMENT): bus is Quarantined, OwnedBus retains ownership until retry succeeds.
    {
        backend.initial_mode = FaultyCloseBus::Mode::PartialInvalidArg;
        v2::bus::OwnedBus<v2::i2c::BusHandle> slot;
        auto h = slot.acquire(view, cfg);
        ASSERT_TRUE(h.has_value());
        ASSERT_TRUE(slot.owned());
        auto failed = slot.close();
        ASSERT_FALSE(failed.has_value());
        EXPECT_EQ(failed.error(), Error::INVALID_ARGUMENT);
        EXPECT_TRUE(slot.owned());
        EXPECT_TRUE(registry.contains(h.value().token()));
        EXPECT_FALSE(registry.isLive(h.value().token()));

        // While quarantined, re-acquire on same or different pins reports BUSY without calling backend acquire.
        const int calls_before = backend.acquire_calls;
        auto blocked           = slot.acquire(view, cfg);
        ASSERT_FALSE(blocked.has_value());
        EXPECT_EQ(blocked.error(), Error::BUSY);
        auto blocked_alt = slot.acquire(view, v2::i2c::BusConfig{}.setPinSda(19).setPinScl(18));
        ASSERT_FALSE(blocked_alt.has_value());
        EXPECT_EQ(blocked_alt.error(), Error::BUSY);
        EXPECT_EQ(backend.acquire_calls, calls_before);
        EXPECT_EQ(registry.occupiedCount(backend.domain_id), 1u);
        EXPECT_TRUE(slot.owned());

        backend.last_bus->mode = FaultyCloseBus::Mode::Ok;
        auto retried           = slot.close();
        ASSERT_TRUE(retried.has_value());
        EXPECT_TRUE(retried.value());
        EXPECT_FALSE(slot.owned());
        EXPECT_EQ(registry.occupiedCount(backend.domain_id), 0u);
    }

    registry.releaseDomainId(backend.domain_id);
}

TEST(BoardHelpers, CoreStackProbeFastPathAndSdFallback)
{
    struct CoreProbeSpiBus final : v2::spi::IBus {
        using Context = v2::bus::OperationContext<v2::spi::MasterAccessConfig>;

        enum class Op : uint8_t { Rddid, SdIdle, SdCmd58, SdCmd0, Other };

        uint8_t first_id        = 0xE3u;
        uint8_t retry_id        = 0xE3u;
        size_t first_rx_len     = 1u;
        size_t retry_rx_len     = 1u;
        Error first_rddid_error = Error::OK;
        Error retry_rddid_error = Error::OK;
        int rddid_reads         = 0;
        int sd_prep_transfers   = 0;
        std::vector<Op> ops;
        v2::bus::TransferTotals t_{};

        CoreProbeSpiBus()
        {
            _config.setPinClk(18).setPinMosi(23).setPinMiso(19);
        }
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
            std::vector<uint8_t> tx;
            if (src != nullptr && tx_len > 0u) {
                auto sp = src->peek(tx_len);
                if (!sp.has_value()) return v2::make_unexpected(sp.error());
                tx.assign(sp->data, sp->data + sp->size);
                (void)src->advance(sp->size);
            }
            const bool is_rddid =
                (desc.command_bytes > 0u && desc.command == 0x04u) || (!tx.empty() && tx[0] == 0x04u && rx_len == 1u);
            if (is_rddid) {
                ops.push_back(Op::Rddid);
                ++rddid_reads;
                if (rddid_reads == 1 && first_rddid_error != Error::OK) {
                    return v2::make_unexpected(first_rddid_error);
                }
                if (rddid_reads >= 2 && retry_rddid_error != Error::OK) {
                    return v2::make_unexpected(retry_rddid_error);
                }
                t_ = {tx_len, 0u};
                if (dst != nullptr && rx_len > 0u) {
                    const size_t n = std::min(rx_len, (rddid_reads == 1) ? first_rx_len : retry_rx_len);
                    if (n > 0u) {
                        auto buf = dst->reserve(n);
                        if (!buf.has_value()) return v2::make_unexpected(buf.error());
                        buf->data[0] = (rddid_reads == 1) ? first_id : retry_id;
                        auto c       = dst->commit(n);
                        if (!c.has_value()) return c;
                        t_.rx = n;
                    }
                }
                return {};
            }
            ++sd_prep_transfers;
            if (!tx.empty() && tx[0] == 0xFFu && ctx.config.pin_cs < 0) {
                ops.push_back(Op::SdIdle);
            } else if (!tx.empty() && tx[0] == 0x7Au && ctx.config.pin_cs == 4) {
                ops.push_back(Op::SdCmd58);
            } else if (!tx.empty() && tx[0] == 0x40u && ctx.config.pin_cs == 4) {
                ops.push_back(Op::SdCmd0);
            } else {
                ops.push_back(Op::Other);
            }
            t_ = {tx_len, 0u};
            if (dst != nullptr && rx_len > 0u) {
                auto buf = dst->reserve(rx_len);
                if (!buf.has_value()) return v2::make_unexpected(buf.error());
                std::fill_n(buf->data, rx_len, uint8_t{0xFFu});
                auto c = dst->commit(rx_len);
                if (!c.has_value()) return c;
                t_.rx = rx_len;
            }
            return {};
        }
        v2::result_t<v2::bus::TransferTotals> waitTransferBackend(Context&) override
        {
            return t_;
        }
        bool transferBusyBackend(Context&) override
        {
            return false;
        }
    };

    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    lhal_test_support::MockGpio probe_gpio{40u};
    {
        lhal_test_support::ScopedDeviceGpio gpio_guard{hal.Gpio, probe_gpio};
        ASSERT_TRUE(gpio_guard.attached());
        auto& registry    = v2::bus::GlobalBusRegistry::instance();
        const auto domain = hal.resourceDomain().ownerDomainId();

        // Register absent AXP PMIC on internal I2C (21/22).
        auto i2c_fake          = std::make_unique<ProbeBus>();
        i2c_fake->addressError = Error::I2C_NO_ACK;
        auto i2c_tok           = registry.acquireOrFind(domain, v2::types::bus_kind_t::I2C, v2::bus::BusRole::Master,
                                                        v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2C, {22, 21}),
                                                        [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                                  return std::unique_ptr<v2::bus::IBus>(std::move(i2c_fake));
                                              });
        ASSERT_TRUE(i2c_tok.has_value());

        // Pre-register Core SPI bus (18/23/19) so probe uses it without host pull-up probing.
        auto spi_fake = std::make_unique<CoreProbeSpiBus>();
        auto* spi     = spi_fake.get();
        const auto spi_key =
            v2::spi::BusTraits::identityFromConfig(v2::spi::BusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19));
        auto spi_tok = registry.acquireOrFind(domain, v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, spi_key,
                                              [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                                  return std::unique_ptr<v2::bus::IBus>(std::move(spi_fake));
                                              });
        ASSERT_TRUE(spi_tok.has_value());

        // 1) Immediate 0xE3 skips SD preparation and releases LCD_RST High without pulsing Low.
        spi->first_id          = 0xE3u;
        spi->retry_id          = 0x00u;
        spi->first_rddid_error = Error::OK;
        spi->retry_rddid_error = Error::OK;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        spi->ops.clear();
        probe_gpio.clearWriteFlags();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::Match);
        EXPECT_EQ(spi->rddid_reads, 1);
        EXPECT_EQ(spi->sd_prep_transfers, 0);
        ASSERT_EQ(spi->ops.size(), 1u);
        EXPECT_EQ(spi->ops[0], CoreProbeSpiBus::Op::Rddid);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Output);
        EXPECT_TRUE(probe_gpio.level(33));
        EXPECT_FALSE(probe_gpio.wroteLow(33));

        // 2) Non-0xE3 initial read runs SD preparation (idle -> CMD58 -> ...) BEFORE retrying RDDID.
        spi->first_id          = 0x00u;
        spi->retry_id          = 0xE3u;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        spi->ops.clear();
        probe_gpio.clearWriteFlags();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::Match);
        EXPECT_EQ(spi->rddid_reads, 2);
        EXPECT_GE(spi->sd_prep_transfers, 2);
        ASSERT_GE(spi->ops.size(), 4u);
        EXPECT_EQ(spi->ops.front(), CoreProbeSpiBus::Op::Rddid);
        EXPECT_EQ(spi->ops[1], CoreProbeSpiBus::Op::SdIdle);
        EXPECT_EQ(spi->ops[2], CoreProbeSpiBus::Op::SdCmd58);
        EXPECT_EQ(spi->ops.back(), CoreProbeSpiBus::Op::Rddid);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Output);
        EXPECT_FALSE(probe_gpio.wroteLow(33));

        // 3) Persistent non-0xE3 after SD fallback returns NoMatch and restores GPIO 33, LCD_CS (14), SD_CS (4) to
        // Input.
        spi->first_id          = 0xFFu;
        spi->retry_id          = 0xFFu;
        spi->first_rx_len      = 1u;
        spi->retry_rx_len      = 1u;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        spi->ops.clear();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::NoMatch);
        EXPECT_EQ(spi->rddid_reads, 2);
        EXPECT_GE(spi->sd_prep_transfers, 2);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(14), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Input);

        // 4) SPI I/O error on initial read returns Indeterminate without SD prep, restores GPIO 33 & 14, preserves
        // SD_CS (4).
        probe_gpio.setMode(14, v2::types::gpio_mode_t::Output);
        probe_gpio.setMode(4, v2::types::gpio_mode_t::Output);
        probe_gpio.setLevel(4, true);
        spi->first_rddid_error = Error::IO_ERROR;
        spi->retry_rddid_error = Error::OK;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        spi->ops.clear();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::Indeterminate);
        EXPECT_EQ(spi->rddid_reads, 1);
        EXPECT_EQ(spi->sd_prep_transfers, 0);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(14), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Output);

        // 5) Retry I/O error after SD fallback returns Indeterminate (not NoMatch) and restores GPIO 33, 14, and 4.
        spi->first_id          = 0x00u;
        spi->first_rddid_error = Error::OK;
        spi->retry_rddid_error = Error::IO_ERROR;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        spi->ops.clear();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::Indeterminate);
        EXPECT_EQ(spi->rddid_reads, 2);
        EXPECT_GE(spi->sd_prep_transfers, 2);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(14), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Input);

        // 6) Short-length success (0 bytes) triggers SD fallback and recovers on retry; persistent short read returns
        // NoMatch.
        spi->first_id          = 0xE3u;
        spi->retry_id          = 0xE3u;
        spi->first_rx_len      = 0u;
        spi->retry_rx_len      = 1u;
        spi->first_rddid_error = Error::OK;
        spi->retry_rddid_error = Error::OK;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::Match);
        EXPECT_EQ(spi->rddid_reads, 2);
        EXPECT_GE(spi->sd_prep_transfers, 2);

        spi->first_rx_len      = 0u;
        spi->retry_rx_len      = 0u;
        spi->rddid_reads       = 0;
        spi->sd_prep_transfers = 0;
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::NoMatch);
        EXPECT_EQ(spi->rddid_reads, 2);
        EXPECT_GE(spi->sd_prep_transfers, 2);
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Input);

        EXPECT_TRUE(hal.SPI.close(v2::spi::BusHandle{spi_tok.value()}).has_value());
        EXPECT_TRUE(hal.I2C.close(v2::i2c::BusHandle{i2c_tok.value()}).has_value());
    }
    EXPECT_TRUE(hal.end().has_value());
}

TEST(BoardHelpers, CoreStackProbeOwnedSpiPullUpPaths)
{
    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    lhal_test_support::MockGpio probe_gpio{40u};
    {
        lhal_test_support::ScopedDeviceGpio gpio_guard{hal.Gpio, probe_gpio};
        ASSERT_TRUE(gpio_guard.attached());
        auto& registry    = v2::bus::GlobalBusRegistry::instance();
        const auto domain = hal.resourceDomain().ownerDomainId();

        // Register absent AXP PMIC on internal I2C (21/22).
        auto i2c_fake          = std::make_unique<ProbeBus>();
        i2c_fake->addressError = Error::I2C_NO_ACK;
        auto i2c_tok           = registry.acquireOrFind(domain, v2::types::bus_kind_t::I2C, v2::bus::BusRole::Master,
                                                        v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2C, {22, 21}),
                                                        [&]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                                  return std::unique_ptr<v2::bus::IBus>(std::move(i2c_fake));
                                              });
        ASSERT_TRUE(i2c_tok.has_value());
        ASSERT_EQ(registry.occupiedCount(domain), 1u);

        // 1) Missing external pull-up on SCLK (18) rejects as NoMatch before touching LCD_RST (33),
        //    restores touched pins {14, 4, 18} to Input, and leaves no owned SPI bus open.
        probe_gpio.setExternalPull(4, lhal_test_support::ExternalPull::Up);
        probe_gpio.setExternalPull(18, lhal_test_support::ExternalPull::None);
        probe_gpio.setExternalPull(23, lhal_test_support::ExternalPull::Up);
        probe_gpio.clearWriteFlags();
        EXPECT_EQ(m5stack::CoreStack::probe(hal), Result::NoMatch);
        EXPECT_FALSE(probe_gpio.wroteHigh(33));
        EXPECT_FALSE(probe_gpio.wroteLow(33));
        EXPECT_EQ(probe_gpio.mode(14), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(18), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(registry.occupiedCount(domain), 1u);

        // 2) External pull-ups on {4, 18, 23} pass pull-up check, re-acquire SPI, release LCD_RST High
        //    without pulsing Low, and close the owned SPI bus cleanly (no leak) on non-Core host SPI.
        probe_gpio.setExternalPull(18, lhal_test_support::ExternalPull::Up);
        probe_gpio.clearWriteFlags();
        const auto res = m5stack::CoreStack::probe(hal);
        EXPECT_NE(res, Result::Match);
        EXPECT_TRUE(probe_gpio.wroteHigh(33));
        EXPECT_FALSE(probe_gpio.wroteLow(33));
        EXPECT_EQ(probe_gpio.mode(33), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(14), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(4), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(18), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(probe_gpio.mode(23), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(registry.occupiedCount(domain), 1u);

        EXPECT_TRUE(hal.I2C.close(v2::i2c::BusHandle{i2c_tok.value()}).has_value());
    }
    EXPECT_TRUE(hal.end().has_value());
}

struct OptionsAwareFake : BoardDevices {
    inline static Result probe_result = Result::NoMatch;
    inline static int begins          = 0;
    inline static BoardOptions last_opts{};

    static Result probe(Hal&) noexcept
    {
        return probe_result;
    }
    const char* name() const noexcept
    {
        return "OptBoard";
    }
    lhal::v2::result_t<void> begin(Hal& hal)
    {
        return begin(hal, BoardOptions{});
    }
    lhal::v2::result_t<void> begin(Hal&, const BoardOptions& opts)
    {
        ++begins;
        last_opts = opts;
        if (opts.frame_buffer_count > 3u) {
            std::snprintf(last_error_, sizeof(last_error_), "frame_buffer_count=%u exceeds max 3",
                          static_cast<unsigned>(opts.frame_buffer_count));
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
        }
        panel_state_ = SlotState::Ready;
        return {};
    }
    void end() noexcept
    {
    }
};

TEST_F(Detection, BoardOptionsDefaultsAndForwarding)
{
    constexpr BoardOptions def{};
    static_assert(def.frame_buffer_count == 1u);
    static_assert(!def.vsync_wait);

    constexpr auto built = BoardOptions{}.setFrameBufferCount(3u).setVsyncWait(true);
    static_assert(built.frame_buffer_count == 3u);
    static_assert(built.vsync_wait);

    BoardOptions mut{};
    mut.setFrameBufferCount(2u).setVsyncWait(true);
    EXPECT_EQ(mut.frame_buffer_count, 2u);
    EXPECT_TRUE(mut.vsync_wait);

    Hal hal;
    ASSERT_TRUE(hal.begin().has_value());

    // 1) Board without begin(Hal&, BoardOptions) ignores options and starts normally.
    A::calls.result = Result::Match;
    AutoBoard<BoardList<A, OptionsAwareFake>> legacy_board;
    OptionsAwareFake::probe_result = Result::NoMatch;
    EXPECT_EQ(legacy_board.begin(hal, built), Status::Ok);
    EXPECT_EQ(A::calls.begins, 1);
    legacy_board.end();

    // 2) Board with begin(Hal&, BoardOptions) receives options on initial start and restart.
    A::calls.result                = Result::NoMatch;
    OptionsAwareFake::probe_result = Result::Match;
    OptionsAwareFake::begins       = 0;
    OptionsAwareFake::last_opts    = BoardOptions{};
    AutoBoard<BoardList<A, OptionsAwareFake>> opt_board;
    EXPECT_EQ(opt_board.begin(hal), Status::Ok);
    EXPECT_EQ(OptionsAwareFake::begins, 1);
    EXPECT_EQ(OptionsAwareFake::last_opts.frame_buffer_count, 1u);
    EXPECT_FALSE(OptionsAwareFake::last_opts.vsync_wait);

    EXPECT_EQ(opt_board.begin(hal, built), Status::Ok);
    EXPECT_EQ(OptionsAwareFake::begins, 2);
    EXPECT_EQ(OptionsAwareFake::last_opts.frame_buffer_count, 3u);
    EXPECT_TRUE(OptionsAwareFake::last_opts.vsync_wait);

    // 3) Invalid options propagate InitFailed and lastError().
    EXPECT_EQ(opt_board.begin(hal, BoardOptions{}.setFrameBufferCount(4u)), Status::InitFailed);
    EXPECT_STREQ(opt_board.lastError(), "frame_buffer_count=4 exceeds max 3");
    opt_board.end();

    // 4) probeIds rejects lines held Low under pull-up as NoMatch without leaving a bus open.
    lhal_test_support::MockGpio stuck_gpio{40u};
    {
        lhal_test_support::ScopedDeviceGpio gpio_guard{hal.Gpio, stuck_gpio};
        ASSERT_TRUE(gpio_guard.attached());
        stuck_gpio.setExternalPull(11, lhal_test_support::ExternalPull::Down);
        stuck_gpio.setExternalPull(9, lhal_test_support::ExternalPull::None);
        EXPECT_EQ(m5stack::probeIds(hal, 11, 9, 100000, {{0x6E, 0x00, 0x50}}), Result::NoMatch);
        EXPECT_EQ(stuck_gpio.mode(11), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(stuck_gpio.mode(9), v2::types::gpio_mode_t::Input);
        EXPECT_EQ(v2::bus::GlobalBusRegistry::instance().occupiedCount(hal.resourceDomain().ownerDomainId()), 0u);
    }

    EXPECT_TRUE(hal.end().has_value());
}
}  // namespace
int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
