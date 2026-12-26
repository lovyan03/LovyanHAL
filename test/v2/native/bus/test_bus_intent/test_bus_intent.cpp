// SPDX-License-Identifier: MIT
#include "../managed_bus_view_contract.hpp"

#include <LovyanHAL.hpp>
#include <lhal/v2/hal/bus/local_backend.hpp>
#include <lhal/v2/hal/bus/managed_facade.hpp>
#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// intent-driven hardware allocation. These tests drive the
// resolver (i2c::BusView::commitBuses) over a LOCAL registry with injected fake
// factories + a 2-controller silicon budget, reproducing the M5StickC
// three-bus case (internal / PortA / HAT) without real hardware. The assertions
// are on allocation, the controller assignments, and the swap generations; the
// real software backend's wire path is covered by the test_bus_registry
// software-I2C tests, so the fakes here perform no I/O and keep the resolver
// test independent of GPIO pin resolution.

namespace {
namespace v2 = lhal::v2;

// A fake backend with a fixed kind + controller, no I/O. As hardware it reports
// its leased controller; as software it has none -- enough for the resolver and
// the facade's query API to treat it correctly.
class FakeBackend : public v2::i2c::IBus {
public:
    FakeBackend(v2::types::backend_kind_t kind, int8_t controller) : _kind{kind}, _controller{controller}
    {
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return _kind;
    }
    int8_t controllerId(void) const override
    {
        return _kind == v2::types::backend_kind_t::Hardware ? _controller : static_cast<int8_t>(-1);
    }
    uint32_t maxFrequency(void) const override
    {
        return _kind == v2::types::backend_kind_t::Hardware ? 400000u : 0u;
    }

private:
    v2::types::backend_kind_t _kind;
    int8_t _controller;
};

// Factories injected into the test BusView. The hardware factory plays the role
// espidf fills in a real build; the software factory plays the always-present
// bit-bang fallback. Neither touches GPIO (this test is about allocation).
v2::result_t<v2::i2c::IBus*> fakeSwFactory(const v2::bus::LocalResourceContext& /*resources*/,
                                           const v2::i2c::LogicalBusConfig& /*logical*/)
{
    return new (std::nothrow) FakeBackend(v2::types::backend_kind_t::Software, -1);
}
v2::i2c::IBus* fakeHwFactory(const v2::bus::LocalResourceContext& /*resources*/,
                             const v2::i2c::LogicalBusConfig& /*logical*/, int8_t controller)
{
    return new (std::nothrow) FakeBackend(v2::types::backend_kind_t::Hardware, controller);
}

v2::i2c::LogicalBusConfig req(v2::types::gpio_number_t scl, v2::types::gpio_number_t sda,
                              v2::types::AllocationIntent intent)
{
    return v2::i2c::LogicalBusConfig{}.setPinScl(scl).setPinSda(sda).setIntent(intent);
}

constexpr auto kHw = v2::types::backend_kind_t::Hardware;
constexpr auto kSw = v2::types::backend_kind_t::Software;

v2::i2c::LogicalBusConfig reqByIndex(size_t index, v2::types::AllocationIntent intent)
{
    static constexpr v2::types::gpio_number_t pins[][2] = {
        {22, 21},
        {33, 32},
        {44, 43},
    };
    return req(pins[index][0], pins[index][1], intent);
}

struct I2cIntentHarness {
    using Adapter = v2::bus::LocalKindAdapter<v2::i2c::BusTraits>;

    v2::bus::LocalBackend backend;
    Adapter adapter;
    v2::i2c::BusView view;

    I2cIntentHarness(Adapter::SwFactory sw, Adapter::HwFactory hw = nullptr, uint8_t hw_capacity = 0,
                     Adapter::Topology topo = {})
        : adapter{v2::bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), sw, hw, hw_capacity, topo},
          view{&backend}
    {
        backend.registerKind(adapter);
    }
    ~I2cIntentHarness()
    {
        lhal_test_support::closeDomainBuses(backend.ownerDomainId());
    }
};

}  // namespace

TEST(I2cBusIntent, ThreeBusAllocationThenHatPromotion)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectThreeBusAllocationThenThirdPromotion(h.view, &reqByIndex);
}

TEST(I2cBusIntent, RequireOverSubscriptionFailsWithoutHalfChange)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectRequireOverSubscriptionFailsWithoutHalfChange(h.view, &reqByIndex);
}

TEST(I2cBusIntent, NoHardwareFactoryKeepsEverythingSoftware)
{
    // A software-only / host build: no hardware factory, zero silicon budget.
    I2cIntentHarness h{&fakeSwFactory};
    v2::test::bus_contract::expectNoHardwareFactoryKeepsEverythingSoftware(h.view, &reqByIndex);
}

// Every owner domain id is in use, so this backend got none. Id 0 is the one
// direct registry users share: the backend must refuse before it reaches the
// registry instead of committing or closing a bus that is not its own (a
// direct user's bus is not one of this backend's managed facades).
TEST(I2cBusIntent, BackendWithoutADomainIdRefusesBeforeTouchingDirectUsersBuses)
{
    auto& registry = v2::bus::GlobalBusRegistry::instance();
    std::vector<uint8_t> ids;
    for (;;) {
        auto id = registry.allocateDomainId();
        if (!id.has_value()) break;
        ids.push_back(id.value());
        ASSERT_LE(ids.size(), 255u);
    }
    const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2C, {22, 21});
    auto direct    = registry.acquireOrFind(0, v2::types::bus_kind_t::I2C, v2::bus::BusRole::Master, key,
                                            []() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
                                             return std::unique_ptr<v2::bus::IBus>(new v2::i2c::IBus());
                                         });
    ASSERT_TRUE(direct.has_value());
    const v2::i2c::BusHandle direct_handle{direct.value()};
    {
        I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
        ASSERT_EQ(h.backend.ownerDomainId(), 0u);

        auto committed = h.view.commitBuses(v2::bus::WaitForever{});
        ASSERT_FALSE(committed.has_value());
        EXPECT_EQ(committed.error(), v2::error::error_t::OUT_OF_RESOURCE);
        auto claimed = h.view.claimController();
        ASSERT_FALSE(claimed.has_value());
        EXPECT_EQ(claimed.error(), v2::error::error_t::OUT_OF_RESOURCE);
        auto closed = h.view.close(direct_handle);
        ASSERT_FALSE(closed.has_value());
        EXPECT_EQ(closed.error(), v2::error::error_t::OUT_OF_RESOURCE);
        auto acquired = h.view.acquire(reqByIndex(1, v2::bus::automatic()));
        ASSERT_FALSE(acquired.has_value());
        EXPECT_EQ(acquired.error(), v2::error::error_t::OUT_OF_RESOURCE);
        EXPECT_NE(lhal_test_support::peekBus(direct_handle), nullptr);
    }
    for (auto id : ids) {
        registry.releaseDomainId(id);
    }
    ASSERT_TRUE(registry.close(direct.value()).has_value());
}

TEST(I2cBusIntent, RequireControllerClaimsSpecificController)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectRequireControllerClaimsSpecificController(h.view, &reqByIndex);
}

TEST(I2cBusIntent, SameWiringCanBeReacquiredWithDifferentAccessorWaits)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/1};
    const auto requested = reqByIndex(0, v2::bus::automatic());
    auto first           = h.view.acquire(requested);
    ASSERT_TRUE(first.has_value()) << v2::error::toString(first.error());
    const auto first_wait  = v2::bus::WaitFor::ms(11);
    const auto second_wait = v2::bus::WaitFor::ms(7);
    v2::i2c::MasterAccessor first_device{*first, v2::i2c::MasterAccessConfig{}.setLockWait(first_wait)};
    auto reused = h.view.acquire(requested);
    ASSERT_TRUE(reused.has_value()) << v2::error::toString(reused.error());
    v2::i2c::MasterAccessor second_device{*reused, v2::i2c::MasterAccessConfig{}.setLockWait(second_wait)};

    EXPECT_EQ(first.value(), reused.value());
    EXPECT_EQ(first_device.getConfig().lock_wait, first_wait);
    EXPECT_EQ(second_device.getConfig().lock_wait, second_wait);
}

TEST(I2cBusIntent, CustomAdapterCanRejectLogicalReuseBeforeRetag)
{
    using Adapter = I2cIntentHarness::Adapter;
    struct CheckingAdapter : Adapter {
        using Adapter::Adapter;
        mutable unsigned checks = 0;
        unsigned retags         = 0;

        v2::result_t<void> checkLogicalReuse(const v2::bus::IBus&, const v2::bus::AllocationRequest&) const override
        {
            ++checks;
            return lhal::v2::make_unexpected(v2::error::error_t::INVALID_STATE);
        }

        void retagIntent(v2::bus::IBus& bus, const v2::bus::AllocationRequest& req) override
        {
            ++retags;
            Adapter::retagIntent(bus, req);
        }
    };
    v2::bus::LocalBackend backend;
    CheckingAdapter adapter{v2::bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &fakeSwFactory};
    backend.registerKind(adapter);
    v2::i2c::BusView view{&backend};

    const auto first = view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(first.has_value()) << v2::error::toString(first.error());
    EXPECT_EQ(adapter.checks, 0u);
    EXPECT_EQ(adapter.retags, 1u);
    const auto second = view.acquire(reqByIndex(0, v2::bus::preferHardware()));
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(adapter.checks, 1u);
    EXPECT_EQ(adapter.retags, 1u);
}

// The logical acquire passes the lifetime gate to retag the bus. A retag that
// throws must leave the gate: an entry left counted would make the bus
// impossible to close.
TEST(I2cBusIntent, RetagThatThrowsLeavesTheAcquiredBusClosable)
{
    using Adapter = I2cIntentHarness::Adapter;
    struct ThrowingAdapter : Adapter {
        using Adapter::Adapter;
        bool throw_on_retag = false;

        void retagIntent(v2::bus::IBus& bus, const v2::bus::AllocationRequest& req) override
        {
            if (throw_on_retag) throw std::runtime_error("retag");
            Adapter::retagIntent(bus, req);
        }
    };
    v2::bus::LocalBackend backend;
    ThrowingAdapter adapter{v2::bus::GlobalBusRegistry::instance(), backend.ownerDomainId(), &fakeSwFactory};
    backend.registerKind(adapter);
    v2::i2c::BusView view{&backend};

    const auto first = view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(first.has_value()) << v2::error::toString(first.error());
    adapter.throw_on_retag = true;
    EXPECT_THROW((void)view.acquire(reqByIndex(0, v2::bus::automatic())), std::runtime_error);
    adapter.throw_on_retag = false;

    auto closed = view.close(first.value());
    ASSERT_TRUE(closed.has_value()) << v2::error::toString(closed.error());
}

TEST(I2cBusIntent, ConcurrentLogicalRetagAndCommitAreSerialized)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/1};
    auto bus = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    constexpr size_t kIterations = 256;
    std::atomic<bool> start{false};
    std::atomic<size_t> failures{0};
    std::thread retagger{[&]() {
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        for (size_t i = 0; i < kIterations; ++i) {
            const auto intent = (i & 1u) != 0 ? v2::i2c::software() : v2::i2c::requireHardware();
            auto same         = h.view.acquire(reqByIndex(0, intent));
            if (!same.has_value() || same.value() != bus.value()) {
                failures.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }};
    std::thread committer{[&]() {
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        for (size_t i = 0; i < kIterations; ++i) {
            if (!h.view.commitBuses(lhal::v2::bus::WaitFor::ms(1000)).has_value()) {
                failures.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }};
    start.store(true, std::memory_order_release);
    retagger.join();
    committer.join();
    ASSERT_EQ(failures.load(std::memory_order_relaxed), 0u);

    // Once a re-acquire returns, a later commit must observe that intent.
    auto same = h.view.acquire(reqByIndex(0, v2::i2c::software()));
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    auto committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(committed.has_value()) << "err=" << v2::error::toString(committed.error());
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kSw);
    same = h.view.acquire(reqByIndex(0, v2::i2c::requireHardware()));
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(committed.has_value()) << "err=" << v2::error::toString(committed.error());
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kHw);
}

namespace {
struct SnapshotOverlapState {
    std::atomic<bool> eligibility_entered{false};
    std::atomic<bool> release_eligibility{false};
    std::atomic<v2::types::backend_caps_t> factory_forbid{0xffffu};
};

SnapshotOverlapState* g_snapshot_overlap = nullptr;

v2::types::backend_caps_t snapshotControllerCaps(int8_t /*controller*/)
{
    return v2::i2c::caps::HARDWARE;
}

bool blockSnapshotEligibility(const v2::i2c::LogicalBusConfig& /*logical*/, int8_t /*controller*/)
{
    g_snapshot_overlap->eligibility_entered.store(true, std::memory_order_release);
    while (!g_snapshot_overlap->release_eligibility.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    return true;
}

v2::i2c::IBus* captureSnapshotHwFactory(const v2::bus::LocalResourceContext& /*resources*/,
                                        const v2::i2c::LogicalBusConfig& logical, int8_t controller)
{
    g_snapshot_overlap->factory_forbid.store(logical.intent.forbid, std::memory_order_relaxed);
    return new (std::nothrow) FakeBackend(v2::types::backend_kind_t::Hardware, controller);
}
}  // namespace

TEST(I2cBusIntent, RetagAfterSnapshotDoesNotChangeInFlightCommit)
{
    SnapshotOverlapState state;
    g_snapshot_overlap = &state;
    I2cIntentHarness::Adapter::Topology topo;
    topo.controller_caps = &snapshotControllerCaps;  // select the eligibility hook path
    topo.pins_allowed    = &blockSnapshotEligibility;
    I2cIntentHarness h{&fakeSwFactory, &captureSnapshotHwFactory, /*hw_capacity=*/1, topo};

    auto bus = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    std::atomic<v2::error::error_t> commit_error{v2::error::error_t::UNKNOWN_ERROR};
    std::thread committer{[&]() {
        auto committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
        commit_error.store(committed.has_value() ? v2::error::error_t::OK : committed.error(),
                           std::memory_order_release);
    }};
    while (!state.eligibility_entered.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }

    // The commit already owns its immutable automatic-intent snapshot. This
    // later retag must return without waiting for the commit's bus swap, and
    // becomes input to the next commit instead.
    auto same = h.view.acquire(reqByIndex(0, v2::i2c::software()));
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    state.release_eligibility.store(true, std::memory_order_release);
    committer.join();

    EXPECT_EQ(commit_error.load(std::memory_order_acquire), v2::error::error_t::OK);
    EXPECT_EQ(state.factory_forbid.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kHw);

    auto committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(committed.has_value()) << "err=" << v2::error::toString(committed.error());
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kSw);
    g_snapshot_overlap = nullptr;
}

// --- New capability-model behaviours (Phase A) -------------------------------

TEST(I2cBusIntent, SoftwareForbidKeepsHardwareOff)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectSoftwareForbidKeepsHardwareOff(h.view, &reqByIndex);
}

TEST(I2cBusIntent, PreferControllerTakesRequestedWhenFree)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectPreferControllerTakesRequestedWhenFree(h.view, &reqByIndex);
}

TEST(I2cBusIntent, PreferControllerFallsBackWhenTaken)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectPreferControllerFallsBackWhenTaken(h.view, &reqByIndex);
}

TEST(I2cBusIntent, RequireAndForbidConflictIsInvalid)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectRequireAndForbidConflictIsInvalid(h.view, &reqByIndex);
}

TEST(I2cBusIntent, NegativeSpecificControllerIsInvalid)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectNegativeSpecificControllerIsInvalid(h.view, &reqByIndex);
}

TEST(I2cBusIntent, DeterministicTieBreakLowestController)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::test::bus_contract::expectDeterministicTieBreakLowestController(h.view, &reqByIndex);
}

// --- External claim x commitBuses (a caller outside the intent resolver,
// e.g. a standalone slave, claims a controller through
// AllocationCore::claimController -- the resolver must treat it as occupied
// across commits, exactly like an unmanaged hardware bus's controller). ---

TEST(I2cBusIntent, ExternalClaimSurvivesCommitAndMasterAutoAvoidsIt)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto* core = h.adapter.allocationCore();
    auto claim = core->claimController(v2::bus::automatic());
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    EXPECT_EQ(claim.value(), 0);  // Auto: lowest free controller

    auto bus = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    // The claim must survive commitBuses(lhal::v2::bus::WaitForever{})'s pool rebuild (_syncPoolFromLive
    // -> releaseAll) and keep the master's automatic request off controller 0.
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->controllerId(), 1);
}

TEST(I2cBusIntent, MasterRequireClaimedControllerFailsOutOfResource)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto* core = h.adapter.allocationCore();
    auto claim = core->claimController(v2::bus::automatic());
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    ASSERT_EQ(claim.value(), 0);

    auto bus = h.view.acquire(reqByIndex(0, v2::i2c::requireController(0)));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    auto res = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
}

TEST(I2cBusIntent, BusViewClaimControllerSurfaceRoundTrips)
{
    // Exercises the public BusView::claimController/releaseClaimedController
    // surface (BusViewCore -> IHalBackend -> LocalBackend -> AllocationCore)
    // rather than reaching into AllocationCore directly, matching how a real
    // consumer (e.g. a standalone slave) would call it.
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto claim = h.view.claimController();  // omitted intent = Auto
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    EXPECT_EQ(claim.value(), 0);

    auto claim2 = h.view.claimController();
    ASSERT_TRUE(claim2.has_value()) << "err=" << v2::error::toString(claim2.error());
    EXPECT_EQ(claim2.value(), 1);

    // Pool exhausted: a third Auto claim fails.
    auto claim3 = h.view.claimController();
    ASSERT_FALSE(claim3.has_value());
    EXPECT_EQ(claim3.error(), v2::error::error_t::OUT_OF_RESOURCE);

    ASSERT_TRUE(h.view.releaseClaimedController(claim.value()).has_value());
    auto claim4 = h.view.claimController();
    ASSERT_TRUE(claim4.has_value()) << "err=" << v2::error::toString(claim4.error());
    EXPECT_EQ(claim4.value(), 0);  // freed index reused
}

// --- Claim x a master acquired with a plain BusConfig ------------------------
// Such a bus takes its controller without the intent resolver, so the claim has
// to look at the live buses instead of only at the resolver's own leases.
namespace {

// A portable factory that always lands on controller 0, like a first plain
// acquire on a real chip.
v2::result_t<std::unique_ptr<v2::i2c::IBus>> fakePortableOnController0(const v2::bus::LocalResourceContext&,
                                                                       const v2::i2c::IBusConfig&)
{
    return std::unique_ptr<v2::i2c::IBus>{new (std::nothrow) FakeBackend(v2::types::backend_kind_t::Hardware, 0)};
}

struct PlainMasterHarness : public I2cIntentHarness {
    v2::bus::LocalPortableProvider<v2::i2c::BusTraits> provider{&fakePortableOnController0};

    explicit PlainMasterHarness(uint8_t hw_capacity) : I2cIntentHarness{&fakeSwFactory, &fakeHwFactory, hw_capacity}
    {
        backend.registerPortableProvider(provider);
    }
    ~PlainMasterHarness()
    {
        lhal_test_support::closeDomainBuses(backend.ownerDomainId());
    }
    v2::result_t<v2::i2c::BusHandle> acquirePlain()
    {
        return view.acquire(v2::i2c::IBusConfig{}.setPinScl(22).setPinSda(21));
    }
};

}  // namespace

TEST(I2cBusIntent, AutoClaimSkipsTheControllerOfAPlainMaster)
{
    PlainMasterHarness h{/*hw_capacity=*/2};
    auto bus = h.acquirePlain();
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    ASSERT_EQ(lhal_test_support::peekBus(bus.value())->controllerId(), 0);

    auto claim = h.view.claimController();
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    EXPECT_EQ(claim.value(), 1);
}

TEST(I2cBusIntent, PreferredClaimFallsBackWhenAPlainMasterHoldsTheController)
{
    PlainMasterHarness h{/*hw_capacity=*/2};
    auto bus = h.acquirePlain();
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    auto preferred = h.view.claimController(v2::i2c::preferController(0));
    ASSERT_TRUE(preferred.has_value()) << "err=" << v2::error::toString(preferred.error());
    EXPECT_EQ(preferred.value(), 1);
}

namespace {

// Claims from inside the construction of a master, when its registry slot is
// reserved but the controller it will take is not known yet.
struct ClaimDuringConstruction {
    static v2::i2c::BusView* view;
    static v2::result_t<int8_t> automatic;
    static v2::result_t<int8_t> out_of_range;

    static v2::result_t<std::unique_ptr<v2::i2c::IBus>> make(const v2::bus::LocalResourceContext& resources,
                                                             const v2::i2c::IBusConfig& config)
    {
        automatic    = view->claimController();
        out_of_range = view->claimController(v2::i2c::requireController(2));
        return fakePortableOnController0(resources, config);
    }
};
v2::i2c::BusView* ClaimDuringConstruction::view = nullptr;
v2::result_t<int8_t> ClaimDuringConstruction::automatic{int8_t{0}};
v2::result_t<int8_t> ClaimDuringConstruction::out_of_range{int8_t{0}};

}  // namespace

TEST(I2cBusIntent, ClaimIsBusyWhileAMasterIsBeingConstructed)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    v2::bus::LocalPortableProvider<v2::i2c::BusTraits> provider{&ClaimDuringConstruction::make};
    h.backend.registerPortableProvider(provider);
    // A claim made earlier must survive the refused one.
    auto earlier = h.view.claimController(v2::i2c::requireController(1));
    ASSERT_TRUE(earlier.has_value()) << "err=" << v2::error::toString(earlier.error());

    ClaimDuringConstruction::view = &h.view;
    auto bus                      = h.view.acquire(v2::i2c::IBusConfig{}.setPinScl(22).setPinSda(21));
    ClaimDuringConstruction::view = nullptr;
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    ASSERT_FALSE(ClaimDuringConstruction::automatic.has_value());
    EXPECT_EQ(ClaimDuringConstruction::automatic.error(), v2::error::error_t::BUSY);
    // A controller that does not exist is a configuration error at any time.
    ASSERT_FALSE(ClaimDuringConstruction::out_of_range.has_value());
    EXPECT_EQ(ClaimDuringConstruction::out_of_range.error(), v2::error::error_t::INVALID_ARGUMENT);

    // Settled: 0 belongs to the master, 1 to the earlier claim.
    auto after = h.view.claimController();
    ASSERT_FALSE(after.has_value());
    EXPECT_EQ(after.error(), v2::error::error_t::OUT_OF_RESOURCE);
    ASSERT_TRUE(h.view.close(bus.value()).has_value());
    EXPECT_TRUE(h.view.releaseClaimedController(1).has_value());
}

TEST(I2cBusIntent, ClaimOfAPlainMastersControllerIsAShortage)
{
    PlainMasterHarness h{/*hw_capacity=*/1};
    auto bus = h.acquirePlain();
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    auto required = h.view.claimController(v2::i2c::requireController(0));
    ASSERT_FALSE(required.has_value());
    EXPECT_EQ(required.error(), v2::error::error_t::OUT_OF_RESOURCE);
    auto any = h.view.claimController();
    ASSERT_FALSE(any.has_value());
    EXPECT_EQ(any.error(), v2::error::error_t::OUT_OF_RESOURCE);

    ASSERT_TRUE(h.view.close(bus.value()).has_value());
    auto after = h.view.claimController();
    ASSERT_TRUE(after.has_value()) << "err=" << v2::error::toString(after.error());
    EXPECT_EQ(after.value(), 0);
}

TEST(I2cBusIntent, ClaimReusesTheControllerOfAClosedManagedMaster)
{
    // No commit runs between the close and the claim, so the lease the last
    // commit recorded must not outlive the bus.
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/1};
    auto bus = h.view.acquire(reqByIndex(0, v2::i2c::requireHardware()));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    ASSERT_TRUE(h.view.commitBuses(v2::bus::WaitForever{}).has_value());
    ASSERT_FALSE(h.view.claimController().has_value());

    ASSERT_TRUE(h.view.close(bus.value()).has_value());
    auto claim = h.view.claimController();
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    EXPECT_EQ(claim.value(), 0);
}

TEST(I2cBusIntent, ReleaseClaimedControllerAllowsMasterToUseIt)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto* core = h.adapter.allocationCore();
    auto claim = core->claimController(v2::bus::automatic());
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    ASSERT_EQ(claim.value(), 0);
    ASSERT_TRUE(core->releaseClaimedController(claim.value()).has_value());

    auto bus = h.view.acquire(reqByIndex(0, v2::i2c::requireController(0)));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->controllerId(), 0);
}

TEST(I2cBusIntent, ClaimControllerRequireSeparatesConfigErrorFromShortage)
{
    // Require(id) error taxonomy: naming a controller that does not exist is
    // a configuration error (INVALID_ARGUMENT), while naming one that exists
    // but is already held is a resource shortage (OUT_OF_RESOURCE).
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto* core = h.adapter.allocationCore();

    auto oor = core->claimController(v2::i2c::requireController(2));  // capacity is 2: ids are 0..1
    ASSERT_FALSE(oor.has_value());
    EXPECT_EQ(oor.error(), v2::error::error_t::INVALID_ARGUMENT);

    auto first = core->claimController(v2::i2c::requireController(1));
    ASSERT_TRUE(first.has_value()) << "err=" << v2::error::toString(first.error());
    EXPECT_EQ(first.value(), 1);
    auto busy = core->claimController(v2::i2c::requireController(1));
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), v2::error::error_t::OUT_OF_RESOURCE);
}

// --- Shared-core seam paths that i2c never reaches (Phase B) ------------------
// A software-LESS, NON-uniform-capability fake kind drives the AllocationCore
// branches i2c leaves dead: a null placeholder (demote -> swapPending -> pending)
// and the capability eligibility filter. This validates the seam with a second
// kind before a real i2s backend exists.
namespace {

constexpr v2::types::backend_caps_t kFakeDac = 1u << 1;  // a kind-local capability bit

struct FakeCoreConfig : public v2::bus::IBusConfig {
    FakeCoreConfig(void) : v2::bus::IBusConfig{v2::types::bus_kind_t::I2S}
    {
    }
};

// The hardware backend the fake kind's factory hands back (reports its controller).
class FakeCoreHwBackend : public v2::bus::IBus {
public:
    explicit FakeCoreHwBackend(int8_t controller) : _controller{controller}
    {
    }
    const v2::bus::IBusConfig& getConfig(void) const override
    {
        return _cfg;
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return v2::types::backend_kind_t::Hardware;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }

private:
    FakeCoreConfig _cfg;
    int8_t _controller;
};

// A managed bus that is both the query surface (IBus) and the resolver surface
// (IManagedBus); it tracks its backend state across swaps so the resolver reads
// the right kind/controller. A software-less kind's demote lands it pending.
class FakeManagedBus : public v2::bus::IBus, public v2::bus::IManagedBus {
public:
    // `wiring` is a fake stand-in for pins (this generic seam has no
    // per-kind pin model): a pin-domain-restricted kind's
    // `controllerAcceptsBus()` compares it against a fixed value instead of
    // real GPIO numbers. Defaulted so every pre-existing call site (which
    // does not care about pin domains) is unaffected.
    explicit FakeManagedBus(v2::types::AllocationIntent intent, int wiring = 0) : _intent{intent}, _wiring{wiring}
    {
    }
    int wiring(void) const
    {
        return _wiring;
    }
    const v2::bus::IBusConfig& getConfig(void) const override
    {
        return _cfg;
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return _kind;
    }
    int8_t controllerId(void) const override
    {
        return _controller;
    }
    uint32_t backendGeneration(void) const override
    {
        return _generation;
    }
    v2::types::AllocationIntent intent(void) const override
    {
        return _intent;
    }
    bool managed(void) const override
    {
        return true;
    }
    void retagIntent(const v2::types::AllocationIntent& intent) override
    {
        _intent = intent;
    }
    v2::result_t<void> swapBackend(std::unique_ptr<v2::bus::IBus> backend, v2::bus::Wait) override
    {
        _kind       = backend->backendKind();
        _controller = backend->controllerId();
        ++_generation;
        if (_fail_next_swap_backend_after_apply) {
            _fail_next_swap_backend_after_apply = false;
            return lhal::v2::make_unexpected(v2::error::error_t::IO_ERROR);
        }
        return {};
    }
    v2::result_t<void> swapPending(lhal::v2::bus::Wait) override
    {
        _kind       = v2::types::backend_kind_t::Software;
        _controller = -1;
        ++_generation;
        return {};
    }
    void failNextSwapBackendAfterApply(void)
    {
        _fail_next_swap_backend_after_apply = true;
    }

private:
    FakeCoreConfig _cfg;
    v2::types::AllocationIntent _intent;
    int _wiring                              = 0;
    v2::types::backend_kind_t _kind          = v2::types::backend_kind_t::Software;
    int8_t _controller                       = -1;
    uint32_t _generation                     = 0;
    bool _fail_next_swap_backend_after_apply = false;
};

// A kind with NO software placeholder and NON-equivalent controllers: only
// controller 0 offers the (fake) DAC capability.
class FakeSwlessKind : public v2::bus::IAllocationKind {
public:
    explicit FakeSwlessKind(uint8_t capacity) : _capacity{capacity}
    {
    }
    v2::types::bus_kind_t kind(void) const override
    {
        return v2::types::bus_kind_t::I2S;
    }
    uint8_t controllerCapacity(void) const override
    {
        return _capacity;
    }
    bool hasHardware(void) const override
    {
        return true;
    }
    v2::bus::IManagedBus& toManaged(v2::bus::IBus& bus) const override
    {
        return static_cast<FakeManagedBus&>(bus);
    }
    // Fake commit*: this stub has no real facade lock, so it just builds + swaps
    // (the production AllocationKind builds under the lock via swapBackendWith).
    // The fake bus's swapBackend/swapPending still record the result, so the
    // allocation-logic assertions (and failNextSwapBackendAfterApply) are intact.
    v2::result_t<void> commitPlaceholder(v2::bus::IManagedBus& mb, const v2::types::AllocationIntent&,
                                         uint32_t timeout_ms) const override
    {
        return mb.swapPending(timeout_ms == lhal::v2::types::TIMEOUT_FOREVER
                                  ? lhal::v2::bus::Wait{lhal::v2::bus::WaitForever{}}
                                  : lhal::v2::bus::Wait{lhal::v2::bus::WaitFor::ms(timeout_ms)});
    }
    v2::result_t<void> commitHardware(v2::bus::IManagedBus& mb, const v2::types::AllocationIntent&, int8_t controller,
                                      uint32_t timeout_ms) const override
    {
        std::unique_ptr<v2::bus::IBus> backend{new (std::nothrow) FakeCoreHwBackend(controller)};
        if (!backend) {
            return lhal::v2::make_unexpected(v2::error::error_t::OUT_OF_RESOURCE);
        }
        return mb.swapBackend(std::move(backend), v2::bus::WaitFor::ms(timeout_ms));
    }
    bool uniformControllers(void) const override
    {
        return false;  // controllers differ -> the eligibility filter is consulted
    }
    v2::types::backend_caps_t controllerCaps(int8_t controller) const override
    {
        return controller == 0 ? (v2::types::backend_caps::HARDWARE | kFakeDac) : v2::types::backend_caps::HARDWARE;
    }

private:
    uint8_t _capacity;
};

// An owner domain of the global registry for one test; closes its buses and
// returns the id on destruction.
struct TestDomain {
    v2::bus::GlobalBusRegistry& registry = v2::bus::GlobalBusRegistry::instance();
    uint8_t id                           = 0;

    TestDomain()
    {
        auto allocated = registry.allocateDomainId();
        EXPECT_TRUE(allocated.has_value());
        if (allocated.has_value()) {
            id = allocated.value();
        }
    }
    ~TestDomain()
    {
        (void)registry.closeDomain(id);
        registry.releaseDomainId(id);
    }
    TestDomain(const TestDomain&)            = delete;
    TestDomain& operator=(const TestDomain&) = delete;
};

FakeManagedBus* internFake(TestDomain& domain, v2::bus::BusHandleToken& hold, v2::types::gpio_number_t pin,
                           v2::types::AllocationIntent intent, int wiring = 0)
{
    auto id = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::I2S,
                                             {pin, static_cast<v2::types::gpio_number_t>(pin + 100)});
    auto r  = domain.registry.acquireOrFind(
        domain.id, v2::types::bus_kind_t::I2S, v2::bus::BusRole::Master, id,
        [&intent, wiring]() -> v2::result_t<std::unique_ptr<v2::bus::IBus>> {
            return std::unique_ptr<v2::bus::IBus>(new (std::nothrow) FakeManagedBus(intent, wiring));
        });
    EXPECT_TRUE(r.has_value());
    if (!r.has_value()) {
        return nullptr;
    }
    hold         = r.value();
    auto entered = domain.registry.enterAccess(hold, v2::types::bus_kind_t::I2S, v2::bus::BusRole::Master);
    if (!entered.has_value()) {
        return nullptr;
    }
    (void)domain.registry.leaveAccess(hold);
    return static_cast<FakeManagedBus*>(entered.value());
}

v2::types::AllocationIntent autoIntent(void)
{
    return v2::types::AllocationIntent{};
}
v2::types::AllocationIntent requireHw(void)
{
    v2::types::AllocationIntent a;
    a.require = v2::types::backend_caps::HARDWARE;
    return a;
}
v2::types::AllocationIntent requireHwDac(void)
{
    v2::types::AllocationIntent a;
    a.require = v2::types::backend_caps::HARDWARE | kFakeDac;
    return a;
}
v2::types::AllocationIntent requireCtrl(int8_t c)
{
    v2::types::AllocationIntent a;
    a.require         = v2::types::backend_caps::HARDWARE;
    a.controller_id   = c;
    a.controller_mode = v2::types::ControllerMode::Require;
    return a;
}

}  // namespace

TEST(AllocationCoreSeam, SoftwareLessDemoteGoesPending)
{
    TestDomain reg;
    FakeSwlessKind kind{/*capacity=*/1};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // Bus A (automatic) takes the only controller.
    v2::bus::BusHandleToken ha;
    auto* a = internFake(reg, ha, 10, autoIntent());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(a->backendKind(), kHw);
    EXPECT_EQ(a->controllerId(), 0);

    // Bus B requires controller 0; A must yield it. With no software placeholder,
    // A becomes PENDING (Software / -1), not a software backend.
    v2::bus::BusHandleToken hb;
    auto* b = internFake(reg, hb, 20, requireCtrl(0));
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(b->backendKind(), kHw);
    EXPECT_EQ(b->controllerId(), 0);
    EXPECT_EQ(a->backendKind(), kSw);  // pending: detached, no controller
    EXPECT_EQ(a->controllerId(), -1);
    EXPECT_EQ(core.hardwareInUse(), 1u);
}

TEST(AllocationCoreSeam, CapabilityFilterRoutesAndLimits)
{
    TestDomain reg;
    FakeSwlessKind kind{/*capacity=*/2};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // X needs DAC (only controller 0 has it); Y just needs hardware.
    v2::bus::BusHandleToken hx, hy;
    auto* x = internFake(reg, hx, 30, requireHwDac());
    auto* y = internFake(reg, hy, 40, requireHw());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(x->controllerId(), 0);  // the eligibility filter routes DAC to controller 0
    EXPECT_EQ(y->controllerId(), 1);

    // A second DAC bus cannot be satisfied (only one DAC controller, held by X).
    v2::bus::BusHandleToken hz;
    auto* z = internFake(reg, hz, 50, requireHwDac());
    (void)z;
    auto r = core.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(x->controllerId(), 0);  // incumbent DAC bus kept its controller
}

TEST(AllocationCoreSeam, PoolResyncsAfterPartialPromoteError)
{
    TestDomain reg;
    FakeSwlessKind kind{/*capacity=*/1};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    v2::bus::BusHandleToken hold;
    auto* bus = internFake(reg, hold, 60, requireHw());
    bus->failNextSwapBackendAfterApply();

    auto r = core.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), v2::error::error_t::IO_ERROR);
    EXPECT_EQ(bus->backendKind(), kHw);
    EXPECT_EQ(bus->controllerId(), 0);
    EXPECT_EQ(core.hardwareInUse(), 1u);
}

// --- Opt-in capability filtering (low-power domain controllers) -------------
// A kind can mark a capability bit "opt-in": a controller offering it is
// excluded from automatic allocation, and only chosen when an intent names
// the bit (require/prefer) or the controller itself (ControllerMode). This
// models a controller that lives in a restricted domain (e.g. a low-power
// peripheral instance) and must never be handed out to a generic request.
namespace {

// Non-uniform, 3-controller kind: controllers 0/1 offer plain HARDWARE,
// controller 2 additionally offers the opt-in LOW_POWER bit.
class FakeOptInKind : public v2::bus::IAllocationKind {
public:
    explicit FakeOptInKind(uint8_t capacity) : _capacity{capacity}
    {
    }
    v2::types::bus_kind_t kind(void) const override
    {
        return v2::types::bus_kind_t::I2S;
    }
    uint8_t controllerCapacity(void) const override
    {
        return _capacity;
    }
    bool hasHardware(void) const override
    {
        return true;
    }
    v2::bus::IManagedBus& toManaged(v2::bus::IBus& bus) const override
    {
        return static_cast<FakeManagedBus&>(bus);
    }
    v2::result_t<void> commitPlaceholder(v2::bus::IManagedBus& mb, const v2::types::AllocationIntent&,
                                         uint32_t timeout_ms) const override
    {
        return mb.swapPending(timeout_ms == lhal::v2::types::TIMEOUT_FOREVER
                                  ? lhal::v2::bus::Wait{lhal::v2::bus::WaitForever{}}
                                  : lhal::v2::bus::Wait{lhal::v2::bus::WaitFor::ms(timeout_ms)});
    }
    v2::result_t<void> commitHardware(v2::bus::IManagedBus& mb, const v2::types::AllocationIntent&, int8_t controller,
                                      uint32_t timeout_ms) const override
    {
        std::unique_ptr<v2::bus::IBus> backend{new (std::nothrow) FakeCoreHwBackend(controller)};
        if (!backend) {
            return lhal::v2::make_unexpected(v2::error::error_t::OUT_OF_RESOURCE);
        }
        return mb.swapBackend(std::move(backend), v2::bus::WaitFor::ms(timeout_ms));
    }
    bool uniformControllers(void) const override
    {
        return false;
    }
    v2::types::backend_caps_t controllerCaps(int8_t controller) const override
    {
        return controller == 2 ? (v2::types::backend_caps::HARDWARE | v2::types::backend_caps::LOW_POWER)
                               : v2::types::backend_caps::HARDWARE;
    }
    v2::types::backend_caps_t optInCaps(void) const override
    {
        return v2::types::backend_caps::LOW_POWER;
    }

private:
    uint8_t _capacity;
};

}  // namespace

TEST(AllocationCoreSeam, AutomaticIntentNeverPicksOptInController)
{
    TestDomain reg;
    FakeOptInKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    v2::bus::BusHandleToken hp, hq, hr;
    auto* p = internFake(reg, hp, 70, autoIntent());
    auto* q = internFake(reg, hq, 80, autoIntent());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(p->controllerId(), 0);
    EXPECT_EQ(q->controllerId(), 1);

    // Controllers 0 and 1 are both taken; the opt-in controller 2 is free but
    // must not be handed to a plain automatic request.
    auto* r = internFake(reg, hr, 90, autoIntent());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(r->backendKind(), kSw);  // stays on the placeholder, not controller 2
    EXPECT_EQ(r->controllerId(), -1);
    EXPECT_EQ(p->controllerId(), 0);
    EXPECT_EQ(q->controllerId(), 1);
}

TEST(AllocationCoreSeam, PlainRequireHardwareFailsRatherThanPickingOptInController)
{
    TestDomain reg;
    FakeOptInKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    v2::bus::BusHandleToken hp, hq, hr;
    auto* p = internFake(reg, hp, 70, requireHw());
    auto* q = internFake(reg, hq, 80, requireHw());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(p->controllerId(), 0);
    EXPECT_EQ(q->controllerId(), 1);

    // Controller 2 is free but opt-in only: a plain requireHardware() request
    // must fail exactly as it would if no hardware controller were free at all.
    auto* r = internFake(reg, hr, 90, requireHw());
    (void)r;
    auto res = core.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(p->controllerId(), 0);
    EXPECT_EQ(q->controllerId(), 1);
}

TEST(AllocationCoreSeam, RequireLowPowerClaimsOptInController)
{
    TestDomain reg;
    FakeOptInKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    v2::bus::BusHandleToken hs;
    auto* s = internFake(reg, hs, 70, v2::bus::requireLowPower());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(s->backendKind(), kHw);
    EXPECT_EQ(s->controllerId(), 2);  // the only controller offering LOW_POWER
}

TEST(AllocationCoreSeam, RequireLowPowerFailsWhenOptInControllerBusy)
{
    TestDomain reg;
    FakeOptInKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    v2::bus::BusHandleToken hs, ht;
    auto* s = internFake(reg, hs, 70, v2::bus::requireLowPower());
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(s->controllerId(), 2);

    // A second low-power request cannot be satisfied: same failure shape as
    // an ordinary over-subscribed requireHardware().
    auto* t = internFake(reg, ht, 80, v2::bus::requireLowPower());
    (void)t;
    auto res = core.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(s->controllerId(), 2);  // incumbent kept its controller
}

TEST(AllocationCoreSeam, PreferLowPowerTakesOptInWhenFreeAndFallsBackWhenBusy)
{
    {
        TestDomain reg;
        FakeOptInKind kind{/*capacity=*/3};
        v2::bus::AllocationCore core{reg.registry, reg.id, kind};

        v2::bus::BusHandleToken hu;
        auto* u = internFake(reg, hu, 70, v2::bus::preferLowPower());
        ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
        EXPECT_EQ(u->controllerId(), 2);  // free opt-in controller wins when preferred
    }
    {
        TestDomain reg;
        FakeOptInKind kind{/*capacity=*/3};
        v2::bus::AllocationCore core{reg.registry, reg.id, kind};

        v2::bus::BusHandleToken hs, hv;
        auto* s = internFake(reg, hs, 70, v2::bus::requireLowPower());
        ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
        EXPECT_EQ(s->controllerId(), 2);

        auto* v = internFake(reg, hv, 80, v2::bus::preferLowPower());
        ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
        EXPECT_EQ(v->backendKind(), kHw);
        EXPECT_NE(v->controllerId(), 2);  // opt-in controller busy: falls back to plain hardware
    }
}

TEST(AllocationCoreSeam, RequireSpecificOptInControllerWithoutCapsDeclared)
{
    TestDomain reg;
    FakeOptInKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // No LOW_POWER declared in require/prefer, but ControllerMode::Require
    // names controller 2 directly: that is opt-in enough on its own.
    v2::bus::BusHandleToken hw_ctrl2;
    auto* w = internFake(reg, hw_ctrl2, 70, requireCtrl(2));
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(w->backendKind(), kHw);
    EXPECT_EQ(w->controllerId(), 2);
}

// --- Uniform-kind caps check no longer bypassed by the short-circuit -------
// Before this change, `_eligible()` returned true for EVERY controller of a
// uniform kind before even looking at caps -- an unmet require bit (e.g.
// LOW_POWER on a plain-hardware-only build) silently succeeded onto a
// controller that cannot actually offer it. The caps check now runs first
// for uniform kinds too, so this fails exactly like an over-subscribed
// requireHardware().
TEST(I2cBusIntent, UniformKindRequireLowPowerFailsInsteadOfSilentSuccess)
{
    I2cIntentHarness h{&fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    auto bus = h.view.acquire(reqByIndex(0, v2::i2c::requireLowPower()));
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());

    auto res = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kSw);
}

// --- Pin-domain eligibility ---------------------------------------------
// Models a low-power-domain controller (e.g. LP_I2C) whose wiring is
// restricted to one fixed candidate: non-uniform caps (only controller 2
// offers the opt-in LOW_POWER bit, same as FakeOptInKind above) PLUS a
// pin-domain restriction enforced through `controllerAcceptsBus()`. This
// generic seam has no per-kind pin model, so `FakeManagedBus::wiring()` (an
// arbitrary int) stands in for "the candidate pin pair"; the real per-pin
// check is exercised separately by the i2c LP integration tests below.
namespace {

constexpr int kFixedWiring = 42;

class FakePinDomainKind : public FakeOptInKind {
public:
    using FakeOptInKind::FakeOptInKind;

    bool controllerAcceptsBus(const v2::bus::IManagedBus& bus, const v2::types::AllocationIntent&,
                              int8_t controller) const override
    {
        if (controller != 2) {
            return true;  // plain hardware controllers accept any wiring
        }
        return static_cast<const FakeManagedBus&>(bus).wiring() == kFixedWiring;
    }
};

}  // namespace

TEST(AllocationCoreSeam, PinDomainRequireControllerRejectsWrongWiring)
{
    TestDomain reg;
    FakePinDomainKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // requireCtrl(2) is tier 0 (named controller, no fallback): caps pass
    // (controller 2 offers LOW_POWER and is named, so the opt-in bypass
    // applies), but the wiring does not match the fixed pin domain -- this
    // says this is a configuration error (INVALID_ARGUMENT), not a resource
    // shortage (OUT_OF_RESOURCE).
    v2::bus::BusHandleToken hold;
    (void)internFake(reg, hold, 70, requireCtrl(2), /*wiring=*/999);
    auto res = core.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::INVALID_ARGUMENT);
}

TEST(AllocationCoreSeam, PinDomainSkipsWrongWiringForAutomaticAndPrefer)
{
    TestDomain reg;
    FakePinDomainKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // preferLowPower(): controller 2 is capability-eligible (opt-in bit
    // named via require/prefer) but pin-domain-ineligible (wrong wiring), so
    // it must be skipped in favour of a plain hardware controller -- not
    // left on the software placeholder (that would conflate a pin-domain
    // reject with a capability-only opt-in reject).
    v2::bus::BusHandleToken hold;
    auto* bus = internFake(reg, hold, 70, v2::bus::preferLowPower(), /*wiring=*/999);
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(bus->backendKind(), kHw);
    EXPECT_NE(bus->controllerId(), 2);
}

TEST(AllocationCoreSeam, IncumbencyYieldsWrongWiringController)
{
    TestDomain reg;
    FakePinDomainKind kind{/*capacity=*/3};
    v2::bus::AllocationCore core{reg.registry, reg.id, kind};

    // Force the bus onto controller 2 directly (bypassing the resolver) to
    // simulate an already-incumbent hardware assignment, with wiring that
    // does NOT match controller 2's fixed pin domain. preferController(2)
    // names the controller (so the opt-in cap bypass applies) without being
    // tier 0, so this exercises the INCUMBENCY branch specifically.
    v2::bus::BusHandleToken hold;
    auto* bus = internFake(reg, hold, 70, v2::bus::preferController(2), /*wiring=*/999);
    ASSERT_TRUE(bus->swapBackend(std::unique_ptr<v2::bus::IBus>(new (std::nothrow) FakeCoreHwBackend(2)),
                                 v2::bus::WaitFor::ms(0))
                    .has_value());
    ASSERT_EQ(bus->controllerId(), 2);

    // The pin-domain check applies to the incumbent controller too: wrong
    // wiring means it cannot keep controller 2, and it is reassigned to a
    // plain controller instead of clinging to its current one.
    ASSERT_TRUE(core.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(bus->backendKind(), kHw);
    EXPECT_NE(bus->controllerId(), 2);
}

// --- LocalKindAdapter<Traits>::Topology --------------------------------------

TEST(I2cBusIntent, DefaultTopologyIsUniformNoOptIn)
{
    // The default (omitted) Topology argument must reproduce the original
    // uniform / no-opt-in behaviour exactly -- every existing
    // I2cIntentHarness-based test above already exercises this implicitly;
    // this asserts it directly against the IAllocationKind surface.
    TestDomain reg;
    using Adapter = v2::bus::LocalKindAdapter<v2::i2c::BusTraits>;
    Adapter adapter{reg.registry, reg.id, &fakeSwFactory, &fakeHwFactory, /*hw_capacity=*/2};
    const v2::bus::IAllocationKind& k = adapter;
    EXPECT_TRUE(k.uniformControllers());
    EXPECT_EQ(k.optInCaps(), 0u);
    EXPECT_EQ(k.controllerCaps(0), v2::i2c::caps::HARDWARE);
    EXPECT_EQ(k.controllerCaps(1), v2::i2c::caps::HARDWARE);
}

// --- i2c LP integration: LocalKindAdapter + LocalBackend + BusView ----------
// Exercises the real i2c logical-acquire path (BusView::acquire(LogicalBusConfig)
// -> IHalBackend::completeLogicalRequest -> ILocalKindAdapter::completeLogical)
// with a Topology modeling a fixed-pin low-power controller (the C5/C6 shape:
// controller 1 accepts only one SDA/SCL pair, auto-filled when omitted).
namespace {

constexpr v2::types::gpio_number_t kLpFixedScl = 9;
constexpr v2::types::gpio_number_t kLpFixedSda = 8;

v2::result_t<void> fakeCompleteLogicalFixedPin(v2::i2c::LogicalBusConfig& cfg)
{
    if ((cfg.intent.require & v2::i2c::caps::LOW_POWER) == 0) {
        // Only requireLowPower() triggers auto-fill: preferLowPower()
        // may still fall back to HP at commit time, after this identity is
        // already fixed.
        return {};
    }
    if (cfg.pin_scl < 0 && cfg.pin_sda < 0) {
        cfg.pin_scl = kLpFixedScl;
        cfg.pin_sda = kLpFixedSda;
        return {};
    }
    if (cfg.pin_scl != kLpFixedScl || cfg.pin_sda != kLpFixedSda) {
        return lhal::v2::make_unexpected(v2::error::error_t::INVALID_ARGUMENT);
    }
    return {};
}

v2::types::backend_caps_t fakeLpControllerCaps(int8_t controller)
{
    return controller == 1 ? (v2::i2c::caps::HARDWARE | v2::i2c::caps::LOW_POWER) : v2::i2c::caps::HARDWARE;
}

bool fakeLpPinsAllowed(const v2::i2c::LogicalBusConfig& cfg, int8_t controller)
{
    if (controller != 1) {
        return true;
    }
    return cfg.pin_scl == kLpFixedScl && cfg.pin_sda == kLpFixedSda;
}

v2::bus::LocalKindAdapter<v2::i2c::BusTraits>::Topology fakeLpTopology(void)
{
    v2::bus::LocalKindAdapter<v2::i2c::BusTraits>::Topology topo;
    topo.controller_caps  = &fakeLpControllerCaps;
    topo.opt_in           = v2::i2c::caps::LOW_POWER;
    topo.complete_logical = &fakeCompleteLogicalFixedPin;
    topo.pins_allowed     = &fakeLpPinsAllowed;
    return topo;
}

struct I2cLpHarness {
    using Adapter = v2::bus::LocalKindAdapter<v2::i2c::BusTraits>;

    v2::bus::LocalBackend backend;
    Adapter adapter;
    v2::i2c::BusView view;

    I2cLpHarness()
        : adapter{v2::bus::GlobalBusRegistry::instance(),
                  backend.ownerDomainId(),
                  &fakeSwFactory,
                  &fakeHwFactory,
                  /*hw_capacity=*/2,
                  fakeLpTopology()},
          view{&backend}
    {
        backend.registerKind(adapter);
    }
    ~I2cLpHarness()
    {
        lhal_test_support::closeDomainBuses(backend.ownerDomainId());
    }
};

}  // namespace

TEST(I2cBusIntent, LowPowerLogicalAcquireAutoFillsFixedPins)
{
    I2cLpHarness h;
    v2::i2c::LogicalBusConfig req =
        v2::i2c::LogicalBusConfig{}.setPinScl(-1).setPinSda(-1).setIntent(v2::i2c::requireLowPower());
    auto bus = h.view.acquire(req);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    const auto& cfg = static_cast<const v2::i2c::IBusConfig&>(lhal_test_support::peekBus(bus.value())->getConfig());
    EXPECT_EQ(cfg.pin_scl, kLpFixedScl);
    EXPECT_EQ(cfg.pin_sda, kLpFixedSda);

    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(bus.value())->controllerId(), 1);
}

TEST(I2cBusIntent, LowPowerLogicalAcquireRejectsMismatchedExplicitPins)
{
    I2cLpHarness h;
    v2::i2c::LogicalBusConfig req =
        v2::i2c::LogicalBusConfig{}.setPinScl(7).setPinSda(6).setIntent(v2::i2c::requireLowPower());
    auto bus = h.view.acquire(req);
    ASSERT_FALSE(bus.has_value());
    EXPECT_EQ(bus.error(), v2::error::error_t::INVALID_ARGUMENT);
}

TEST(I2cBusIntent, NonLowPowerLogicalAcquirePreservesUnsetPins)
{
    // requireHardware() never triggers auto-fill. Identity preserves the
    // omitted roles and this test backend deliberately accepts them; a real
    // backend may instead reject the same config during initialization.
    I2cLpHarness h;
    v2::i2c::LogicalBusConfig req =
        v2::i2c::LogicalBusConfig{}.setPinScl(-1).setPinSda(-1).setIntent(v2::i2c::requireHardware());
    auto bus = h.view.acquire(req);
    ASSERT_TRUE(bus.has_value()) << "err=" << v2::error::toString(bus.error());
    const auto& cfg = static_cast<const v2::i2c::IBusConfig&>(lhal_test_support::peekBus(bus.value())->getConfig());
    EXPECT_EQ(cfg.pin_scl, -1);
    EXPECT_EQ(cfg.pin_sda, -1);
}

TEST(I2cBusIntent, AutoClaimAvoidsOptInLowPowerController)
{
    // Same opt-in exclusion rule claimController shares with the resolver's
    // _eligible: an Auto claim must never land on a controller that offers
    // an opt-in-only capability (LOW_POWER) unless the intent names it.
    I2cLpHarness h;
    auto claim = h.adapter.allocationCore()->claimController(v2::types::AllocationIntent{});
    ASSERT_TRUE(claim.has_value()) << "err=" << v2::error::toString(claim.error());
    EXPECT_EQ(claim.value(), 0);  // controller 1 is the opt-in LOW_POWER port
}

TEST(I2cBusIntent, ClaimControllerHonorsCapabilityPreference)
{
    // The resolver's preferred-capability pass, mirrored by claimController:
    // preferLowPower() lands on the LP controller while it is free, and
    // falls back to a plain HP controller once it is taken (a preference,
    // unlike a require, may go unmet).
    I2cLpHarness h;
    auto* core = h.adapter.allocationCore();
    auto lp    = core->claimController(v2::bus::preferLowPower());
    ASSERT_TRUE(lp.has_value()) << "err=" << v2::error::toString(lp.error());
    EXPECT_EQ(lp.value(), 1);  // controller 1 is the opt-in LOW_POWER port

    auto fallback = core->claimController(v2::bus::preferLowPower());
    ASSERT_TRUE(fallback.has_value()) << "err=" << v2::error::toString(fallback.error());
    EXPECT_EQ(fallback.value(), 0);
}

// --- Backend hot-swap order + rollback (close-before-make) ------------------
// Exercises the REAL LocalKindAdapter<Traits>::commitPlaceholder /
// commitHardware (managed_facade.hpp's swapBackendWith rollback overload),
// unlike the AllocationCoreSeam fakes above (FakeSwlessKind / FakeOptInKind
// implement their own commitPlaceholder/commitHardware and never call
// swapBackendWith). LocalKindAdapter's SwFactory/HwFactory are plain
// function pointers (no captures), so the order log and one-shot failure
// injection a test wants the factories to see live behind a namespace-scope
// pointer; ScopedFakeState installs it on construction and clears it on
// destruction (including on an early ASSERT_* return), so a failing
// assertion in one test can never leave a dangling pointer for the next.
namespace {

// A fake backend that records "make"/"close" events (tagged by kind and
// controller) into a shared log and performs no real I/O.
class OrderedFakeBackend : public v2::i2c::IBus {
public:
    OrderedFakeBackend(std::vector<std::string>* log, v2::types::backend_kind_t kind, int8_t controller)
        : _log{log}, _kind{kind}, _controller{controller}
    {
        if (_log != nullptr) {
            _log->push_back(_tag("make"));
        }
    }
    v2::types::backend_kind_t backendKind(void) const override
    {
        return _kind;
    }
    int8_t controllerId(void) const override
    {
        return _kind == v2::types::backend_kind_t::Hardware ? _controller : static_cast<int8_t>(-1);
    }

protected:
    v2::bus::CloseOutcome closeBackend(void) override
    {
        if (_log != nullptr) {
            _log->push_back(_tag("close"));
        }
        return v2::bus::CloseOutcome::success();
    }

private:
    std::string _tag(const char* verb) const
    {
        std::string s = verb;
        s += _kind == v2::types::backend_kind_t::Hardware ? (":hw" + std::to_string(_controller)) : ":sw";
        return s;
    }
    std::vector<std::string>* _log;
    v2::types::backend_kind_t _kind;
    int8_t _controller;
};

struct FakeState {
    std::vector<std::string> log;
    bool fail_next_sw = false;  // next placeholder build returns null (consumed on use)
    bool fail_next_hw = false;  // next hardware build returns null (consumed on use)
};
FakeState* g_state = nullptr;

struct ScopedFakeState {
    FakeState state;
    ScopedFakeState(void)
    {
        g_state = &state;
    }
    ~ScopedFakeState(void)
    {
        g_state = nullptr;
    }
    ScopedFakeState(const ScopedFakeState&)            = delete;
    ScopedFakeState& operator=(const ScopedFakeState&) = delete;
};

v2::result_t<v2::i2c::IBus*> orderedSwFactory(const v2::bus::LocalResourceContext& /*resources*/,
                                              const v2::i2c::LogicalBusConfig&)
{
    if (g_state->fail_next_sw) {
        g_state->fail_next_sw = false;
        return nullptr;
    }
    return new (std::nothrow) OrderedFakeBackend(&g_state->log, v2::types::backend_kind_t::Software, -1);
}
v2::i2c::IBus* orderedHwFactory(const v2::bus::LocalResourceContext& /*resources*/, const v2::i2c::LogicalBusConfig&,
                                int8_t controller)
{
    if (g_state->fail_next_hw) {
        g_state->fail_next_hw = false;
        return nullptr;
    }
    return new (std::nothrow) OrderedFakeBackend(&g_state->log, v2::types::backend_kind_t::Hardware, controller);
}

}  // namespace

TEST(I2cBusIntentSwapRollback, DemoteClosesOldHardwareBeforeBuildingPlaceholder)
{
    // guard is declared before h so its dtor (clearing g_state) runs AFTER
    // h's dtor -- g_state stays valid for every backend h creates/destroys.
    ScopedFakeState guard;
    // hw_capacity=1 forces a full demote (nowhere to hop) rather than a
    // demote immediately followed by a same-pass re-promote elsewhere.
    I2cIntentHarness h{&orderedSwFactory, &orderedHwFactory, /*hw_capacity=*/1};

    auto a = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(a.has_value()) << "err=" << v2::error::toString(a.error());
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(a.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(a.value())->controllerId(), 0);

    // B requires controller 0: with hw_capacity=1, A has nowhere to hop and
    // must fully demote to its software placeholder.
    auto b = h.view.acquire(reqByIndex(1, v2::i2c::requireController(0)));
    ASSERT_TRUE(b.has_value()) << "err=" << v2::error::toString(b.error());
    // Clear AFTER acquiring B: acquire itself builds B's initial software
    // backend ("make:sw"), which is not part of the swap under test.
    guard.state.log.clear();
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(b.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(b.value())->controllerId(), 0);
    EXPECT_EQ(lhal_test_support::peekBus(a.value())->backendKind(), kSw);

    ASSERT_GE(guard.state.log.size(), 2u);
    EXPECT_EQ(guard.state.log[0], "close:hw0");  // A's old hardware closes FIRST
    EXPECT_EQ(guard.state.log[1], "make:sw");    // ... then the placeholder is built
}

TEST(I2cBusIntentSwapRollback, DemoteFailureRollsBackToSameHardwareController)
{
    ScopedFakeState guard;
    I2cIntentHarness h{&orderedSwFactory, &orderedHwFactory, /*hw_capacity=*/1};

    auto a = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(a.has_value()) << "err=" << v2::error::toString(a.error());
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    ASSERT_EQ(lhal_test_support::peekBus(a.value())->controllerId(), 0);

    auto b = h.view.acquire(reqByIndex(1, v2::i2c::requireController(0)));
    ASSERT_TRUE(b.has_value()) << "err=" << v2::error::toString(b.error());

    // A's demote needs a placeholder build; make it fail once. swapBackendWith
    // rolls back to a freshly-made hardware backend on the SAME controller
    // instead of leaving A without a backend.
    guard.state.fail_next_sw = true;
    auto res                 = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::peekBus(a.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(a.value())->controllerId(), 0);  // rolled back onto the same controller

    // B never got promoted: the resolver's demote step (still holding
    // controller 0 in its pool bookkeeping because the release-on-failure
    // path is skipped for a failed demote) leaves no free controller for
    // B's promote this pass -- not a double lease, just no controller freed.
    EXPECT_EQ(lhal_test_support::peekBus(b.value())->backendKind(), kSw);
    EXPECT_EQ(h.adapter.allocationCore()->hardwareInUse(), 1u);  // only A's controller 0
}

TEST(I2cBusIntentSwapRollback, DemoteRollbackAlsoFailingLeavesPendingAndReleasesController)
{
    ScopedFakeState guard;
    I2cIntentHarness h{&orderedSwFactory, &orderedHwFactory, /*hw_capacity=*/1};

    auto x = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(x.has_value()) << "err=" << v2::error::toString(x.error());
    auto committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(committed.has_value()) << "err=" << v2::error::toString(committed.error());
    ASSERT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kHw);
    ASSERT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), 0);

    // Retag the same logical bus for software so this commit demotes it. Both
    // the placeholder build and the old-hardware reconstruction then fail:
    // the facade must report the error and settle on pending, while the final
    // live-state resync returns controller 0 to the pool.
    auto same = h.view.acquire(reqByIndex(0, v2::i2c::software()));
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    ASSERT_EQ(same.value(), x.value());
    guard.state.fail_next_sw = true;
    guard.state.fail_next_hw = true;
    auto res                 = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(),
              kSw);  // safe default query answer for "no backend"
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), -1);
    EXPECT_EQ(h.adapter.allocationCore()->hardwareInUse(), 0u);

    // A later hardware request rebuilds the backend normally after the
    // one-shot failures have been consumed.
    same = h.view.acquire(reqByIndex(0, v2::i2c::requireHardware()));
    ASSERT_TRUE(same.has_value()) << "err=" << v2::error::toString(same.error());
    committed = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_TRUE(committed.has_value()) << "err=" << v2::error::toString(committed.error());
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), 0);
}

TEST(I2cBusIntentSwapRollback, PromoteFailureKeepsPlaceholderAndControllerIsNotLeaked)
{
    ScopedFakeState guard;
    I2cIntentHarness h{&orderedSwFactory, &orderedHwFactory, /*hw_capacity=*/1};

    auto x = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(x.has_value()) << "err=" << v2::error::toString(x.error());
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kSw);  // software until commit

    // The hardware build the promote needs fails once. swapBackendWith
    // rolls back to a freshly-made placeholder instead of leaving X without
    // a backend, and the resolver returns the claimed controller to the pool.
    guard.state.fail_next_hw = true;
    auto res                 = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kSw);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), -1);
    EXPECT_EQ(h.adapter.allocationCore()->hardwareInUse(), 0u);  // controller 0 not leaked

    // The controller is obtainable on a later commit once the build works.
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), 0);
}

TEST(I2cBusIntentSwapRollback, PromoteRollbackAlsoFailingLeavesPendingWithLoudError)
{
    ScopedFakeState guard;
    I2cIntentHarness h{&orderedSwFactory, &orderedHwFactory, /*hw_capacity=*/1};

    auto x = h.view.acquire(reqByIndex(0, v2::bus::automatic()));
    ASSERT_TRUE(x.has_value()) << "err=" << v2::error::toString(x.error());

    // Both the hardware build AND the placeholder rollback fail on the same
    // swap: swapBackendWith's fallback adopts null ("pending") rather than
    // leaving a stale pointer, and the failure is still reported.
    guard.state.fail_next_hw = true;
    guard.state.fail_next_sw = true;
    auto res                 = h.view.commitBuses(lhal::v2::bus::WaitForever{});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), v2::error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(),
              kSw);  // safe default query answer for "no backend"
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), -1);
    EXPECT_EQ(h.adapter.allocationCore()->hardwareInUse(), 0u);

    // The next commit (both factories healthy again) recovers normally.
    ASSERT_TRUE(h.view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->backendKind(), kHw);
    EXPECT_EQ(lhal_test_support::peekBus(x.value())->controllerId(), 0);
}

// The seqlock reader must stay live and consistent while a writer holds
// the sequence odd: each snapshot it returns pairs the limit written in
// the same generation, and the reader finishes once the writer settles.
// (The single-core fixed-priority starvation this guards cannot be staged
// on a hosted OS; there the reader now yields and briefly sleeps instead
// of spinning on the odd sequence.)
TEST(FacadeCapabilitiesSnapshot, ReaderStaysConsistentWhileWriterHoldsSequenceOdd)
{
    using lhal::v2::bus::BusLimit;
    std::atomic<uint32_t> sequence{0};
    std::atomic<uint32_t> features{0};
    std::atomic<uint32_t> present{1};  // limit 0 always present
    std::atomic<uint32_t> limits[static_cast<size_t>(BusLimit::Count)]{};
    std::atomic<uint32_t> generation{0};
    constexpr uint32_t kGenerations = 2000;

    std::thread writer{[&] {
        for (uint32_t gen = 1; gen <= kGenerations; ++gen) {
            sequence.fetch_add(1, std::memory_order_acq_rel);  // odd: write in progress
            limits[0].store(gen, std::memory_order_relaxed);
            generation.store(gen, std::memory_order_relaxed);
            if (gen % 64 == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            sequence.fetch_add(1, std::memory_order_release);  // even: publish
        }
    }};

    uint32_t seen = 0;
    while (seen < kGenerations) {
        auto caps = lhal::v2::bus::detail::snapshotFacadeCapabilities(sequence, features, present, limits, generation);
        seen      = caps.generation();
        if (seen != 0) {
            auto limit = caps.limit(static_cast<BusLimit>(0));
            ASSERT_TRUE(limit.has_value());
            EXPECT_EQ(*limit, seen);
        }
    }
    writer.join();
}

TEST(LocalBackendPullRegistration, AllSixAxisOrdersRegisterIndependently)
{
    using Axis = lhal::v2::bus::KindRegistrationAxis;
    struct State {
        int portable = 0;
        int logical  = 0;
        int slave    = 0;
    };
    static State* s_state = nullptr;
    auto reg_p            = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_state->portable;
        return {};
    };
    auto reg_l = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_state->logical;
        return {};
    };
    auto reg_s = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_state->slave;
        return {};
    };

    std::array<int, 3> order{0, 1, 2};
    do {
        State st{};
        s_state = &st;
        lhal::v2::bus::LocalBackend backend;
        for (int idx : order) {
            const Axis axis = idx == 0 ? Axis::Portable : (idx == 1 ? Axis::Logical : Axis::Slave);
            auto fn         = idx == 0 ? reg_p : (idx == 1 ? reg_l : reg_s);
            ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, axis, fn).has_value());
            ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, axis, fn).has_value());
        }
        EXPECT_EQ(st.portable, 1);
        EXPECT_EQ(st.logical, 1);
        EXPECT_EQ(st.slave, 1);
    } while (std::next_permutation(order.begin(), order.end()));
    s_state = nullptr;
}

TEST(LocalBackendPullRegistration, OomRetryIsPerAxisAndPreservesOtherAxes)
{
    using Axis = lhal::v2::bus::KindRegistrationAxis;
    struct State {
        int portable  = 0;
        int logical   = 0;
        bool fail_log = true;
    };
    static State* s_state = nullptr;
    auto reg_p            = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_state->portable;
        return {};
    };
    auto reg_l = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_state->logical;
        if (s_state->fail_log) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
        }
        return {};
    };

    State st{};
    s_state = &st;
    lhal::v2::bus::LocalBackend backend;
    ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Portable, reg_p).has_value());
    auto first = backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Logical, reg_l);
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), lhal::v2::error::error_t::OUT_OF_RESOURCE);
    st.fail_log = false;
    ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Logical, reg_l).has_value());
    ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Portable, reg_p).has_value());
    ASSERT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Logical, reg_l).has_value());
    EXPECT_EQ(st.portable, 1);
    EXPECT_EQ(st.logical, 2);
    s_state = nullptr;
}

TEST(LocalBackendPullRegistration, NullRegistrarIsNoopAndInvalidAxisRejected)
{
    using Axis = lhal::v2::bus::KindRegistrationAxis;
    lhal::v2::bus::LocalBackend backend;

    // nullptr on a valid axis succeeds without latching that axis.
    auto noop = backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Portable, nullptr);
    EXPECT_TRUE(noop.has_value());

    static int s_portable_calls = 0;
    s_portable_calls            = 0;
    auto reg_p                  = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        ++s_portable_calls;
        return {};
    };
    EXPECT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, Axis::Portable, reg_p).has_value());
    EXPECT_EQ(s_portable_calls, 1);

    // Zero and multi-bit axes are rejected even when registrar is nullptr.
    auto zero_null = backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, static_cast<Axis>(0u), nullptr);
    ASSERT_FALSE(zero_null.has_value());
    EXPECT_EQ(zero_null.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);

    auto zero_fn = backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, static_cast<Axis>(0u), reg_p);
    ASSERT_FALSE(zero_fn.has_value());
    EXPECT_EQ(zero_fn.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);

    auto multi_bit = backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, static_cast<Axis>(3u), reg_p);
    ASSERT_FALSE(multi_bit.has_value());
    EXPECT_EQ(multi_bit.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(s_portable_calls, 1);
}

TEST(LocalBackendPullRegistration, BorrowedRegistrationsSurviveAdopt)
{
    struct FakeSlaveProvider final : public lhal::v2::bus::ILocalSlaveProvider {
        int calls = 0;
        lhal::v2::types::bus_kind_t kind(void) const override
        {
            return lhal::v2::types::bus_kind_t::SPI;
        }
        lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquire(lhal::v2::bus::LocalBackend&,
                                                                  const lhal::v2::bus::ResourceKey&,
                                                                  const lhal::v2::bus::IBusConfig&) override
        {
            ++calls;
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
        }
    };

    lhal::v2::bus::LocalBackend backend;
    FakeSlaveProvider borrowed_slave;
    backend.registerSlaveProvider(borrowed_slave);
    std::unique_ptr<lhal::v2::bus::ILocalSlaveProvider> owned_slave{new (std::nothrow) FakeSlaveProvider{}};
    ASSERT_TRUE(owned_slave != nullptr);
    backend.adoptSlaveProvider(std::move(owned_slave));

    const auto key = lhal::v2::bus::ResourceKey::fromPins(lhal::v2::types::bus_kind_t::SPI, {1, 2, 3});
    lhal::v2::spi::BusConfig cfg{};
    auto res = backend.acquireSlaveBus(lhal::v2::types::bus_kind_t::SPI, key, cfg);
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(borrowed_slave.calls, 1);
}

TEST(LocalBackendPullRegistration, CloseSkipsEnsure)
{
    struct CountingBackend final : public lhal::v2::bus::IHalBackend {
        int ensure_calls = 0;
        int close_calls  = 0;
        uint8_t ownerDomainId(void) const override
        {
            return 1;
        }
        lhal::v2::result_t<void> ensureKindRegistered(lhal::v2::types::bus_kind_t, lhal::v2::bus::KindRegistrationAxis,
                                                      KindRegistrarFn) override
        {
            ++ensure_calls;
            return {};
        }
        lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireBusLogical(
            lhal::v2::types::bus_kind_t, const lhal::v2::bus::ResourceKey&,
            const lhal::v2::bus::AllocationRequest&) override
        {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
        }
        lhal::v2::result_t<void> commitBuses(lhal::v2::types::bus_kind_t, lhal::v2::bus::Wait) override
        {
            return {};
        }
        lhal::v2::result_t<void> closeBus(lhal::v2::types::bus_kind_t, lhal::v2::bus::BusHandleToken) override
        {
            ++close_calls;
            return {};
        }
    };

    CountingBackend counting;
    lhal::v2::spi::BusView spi_view{&counting};
    lhal::v2::bus::BusHandleToken spi_tok{0, static_cast<uint8_t>(lhal::v2::types::bus_kind_t::SPI),
                                          static_cast<uint8_t>(lhal::v2::bus::BusRole::Master), 0, 1};
    lhal::v2::spi::BusHandle valid_spi{spi_tok};
    EXPECT_TRUE(spi_view.close(valid_spi).has_value());
    EXPECT_EQ(counting.ensure_calls, 0);
    EXPECT_EQ(counting.close_calls, 1);

    lhal::v2::i2c::BusView i2c_view{&counting};
    lhal::v2::bus::BusHandleToken i2c_tok{0, static_cast<uint8_t>(lhal::v2::types::bus_kind_t::I2C),
                                          static_cast<uint8_t>(lhal::v2::bus::BusRole::Master), 0, 1};
    lhal::v2::i2c::BusHandle valid_i2c{i2c_tok};
    EXPECT_TRUE(i2c_view.close(valid_i2c).has_value());
    EXPECT_EQ(counting.ensure_calls, 0);
    EXPECT_EQ(counting.close_calls, 2);
}

TEST(LocalBackendPullRegistration, ConcurrentFirstEnsureRunsEachAxisOnce)
{
    using Axis = lhal::v2::bus::KindRegistrationAxis;
    static std::atomic<int> s_counts[3];
    for (auto& c : s_counts) {
        c.store(0, std::memory_order_relaxed);
    }
    auto reg_p = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        s_counts[0].fetch_add(1, std::memory_order_relaxed);
        return {};
    };
    auto reg_l = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        s_counts[1].fetch_add(1, std::memory_order_relaxed);
        return {};
    };
    auto reg_s = [](lhal::v2::bus::LocalBackend&) -> lhal::v2::result_t<void> {
        s_counts[2].fetch_add(1, std::memory_order_relaxed);
        return {};
    };

    constexpr int kThreads = 6;
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    lhal::v2::bus::LocalBackend backend;
    std::vector<std::thread> threads;
    for (int i = 0; i < kThreads; ++i) {
        threads.emplace_back([&, i] {
            ready.fetch_add(1, std::memory_order_release);
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            // Start every thread on the same axis to maximize contention on the
            // first unlatched bit before sweeping the remaining axes.
            for (int step = 0; step < 3; ++step) {
                const int idx   = (step == 0) ? 0 : ((i + step) % 3);
                const Axis axis = idx == 0 ? Axis::Portable : (idx == 1 ? Axis::Logical : Axis::Slave);
                auto fn         = idx == 0 ? reg_p : (idx == 1 ? reg_l : reg_s);
                EXPECT_TRUE(backend.ensureKindRegistered(lhal::v2::types::bus_kind_t::SPI, axis, fn).has_value());
            }
        });
    }
    while (ready.load(std::memory_order_acquire) < kThreads) {
        std::this_thread::yield();
    }
    go.store(true, std::memory_order_release);
    for (auto& t : threads) {
        t.join();
    }
    EXPECT_EQ(s_counts[0].load(), 1);
    EXPECT_EQ(s_counts[1].load(), 1);
    EXPECT_EQ(s_counts[2].load(), 1);
}

TEST(LocalBackendPullRegistration, BusViewAxisMappingAndSlaveOrder)
{
    using Axis = lhal::v2::bus::KindRegistrationAxis;
    using Kind = lhal::v2::types::bus_kind_t;
    struct EnsureRecord {
        Kind kind;
        Axis axis;
        lhal::v2::bus::IHalBackend::KindRegistrarFn registrar;
    };
    struct RecordingBackend final : public lhal::v2::bus::IHalBackend {
        std::vector<EnsureRecord> ensures;
        std::vector<std::string> events;
        Axis fail_axis      = static_cast<Axis>(0u);
        int fail_calls      = 0;
        int slave_acq_calls = 0;
        int close_calls     = 0;
        void reset()
        {
            ensures.clear();
            events.clear();
            fail_axis       = static_cast<Axis>(0u);
            fail_calls      = 0;
            slave_acq_calls = 0;
            close_calls     = 0;
        }
        uint8_t ownerDomainId(void) const override
        {
            return 1;
        }
        lhal::v2::result_t<void> ensureKindRegistered(Kind kind, Axis axis, KindRegistrarFn registrar) override
        {
            ensures.push_back({kind, axis, registrar});
            if (axis == Axis::Portable) {
                events.push_back("ensure:P");
            } else if (axis == Axis::Logical) {
                events.push_back("ensure:L");
            } else if (axis == Axis::Slave) {
                events.push_back("ensure:S");
            }
            if (axis == fail_axis) {
                ++fail_calls;
                return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
            }
            return {};
        }
        lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireBusPortable(Kind, const lhal::v2::bus::ResourceKey&,
                                                                             const lhal::v2::bus::IBusConfig&) override
        {
            events.push_back("acq:P");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
        }
        lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireBusLogical(
            Kind, const lhal::v2::bus::ResourceKey&, const lhal::v2::bus::AllocationRequest&) override
        {
            events.push_back("acq:L");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
        }
        lhal::v2::result_t<void> commitBuses(Kind, lhal::v2::bus::Wait) override
        {
            events.push_back("commit");
            return {};
        }
        lhal::v2::result_t<int8_t> claimController(Kind, const lhal::v2::types::AllocationIntent&) override
        {
            events.push_back("claim");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
        }
        lhal::v2::result_t<void> releaseClaimedController(Kind, int8_t) override
        {
            events.push_back("release");
            return {};
        }
        uint8_t hardwareInUse(Kind) const override
        {
            return 0;
        }
        lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireSlaveBus(Kind, const lhal::v2::bus::ResourceKey&,
                                                                          const lhal::v2::bus::IBusConfig&) override
        {
            ++slave_acq_calls;
            events.push_back("acq:S");
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
        }
        lhal::v2::result_t<void> closeBus(Kind, lhal::v2::bus::BusHandleToken) override
        {
            ++close_calls;
            events.push_back("close");
            return {};
        }
    };

    RecordingBackend rb;

    // SPI managed view axis mapping.
    lhal::v2::spi::BusView spi_view{&rb};
    (void)spi_view.acquire(lhal::v2::spi::BusConfig{}.setPinClk(1).setPinMosi(2).setPinMiso(3));
    ASSERT_EQ(rb.ensures.size(), 1u);
    EXPECT_EQ(rb.ensures[0].kind, Kind::SPI);
    EXPECT_EQ(rb.ensures[0].axis, Axis::Portable);
    EXPECT_EQ(rb.ensures[0].registrar, &lhal::v2::spi::BusTraits::registerLocalPortable);

    rb.reset();
    (void)spi_view.acquire(lhal::v2::spi::LogicalBusConfig{}.setPinClk(1).setPinMosi(2).setPinMiso(3));
    (void)spi_view.commitBuses(lhal::v2::bus::WaitForever{});
    (void)spi_view.claimController();
    (void)spi_view.releaseClaimedController(0);
    (void)spi_view.hardwareInUse();
    ASSERT_EQ(rb.ensures.size(), 5u);
    for (const auto& e : rb.ensures) {
        EXPECT_EQ(e.kind, Kind::SPI);
        EXPECT_EQ(e.axis, Axis::Logical);
        EXPECT_EQ(e.registrar, &lhal::v2::spi::BusTraits::registerLocalLogical);
    }

    // I2C managed view axis mapping.
    rb.reset();
    lhal::v2::i2c::BusView i2c_view{&rb};
    (void)i2c_view.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(1).setPinSda(2));
    ASSERT_EQ(rb.ensures.size(), 1u);
    EXPECT_EQ(rb.ensures[0].kind, Kind::I2C);
    EXPECT_EQ(rb.ensures[0].axis, Axis::Portable);
    EXPECT_EQ(rb.ensures[0].registrar, &lhal::v2::i2c::BusTraits::registerLocalPortable);

    rb.reset();
    (void)i2c_view.acquire(lhal::v2::i2c::LogicalBusConfig{}.setPinScl(1).setPinSda(2));
    (void)i2c_view.commitBuses(lhal::v2::bus::WaitForever{});
    (void)i2c_view.claimController();
    (void)i2c_view.releaseClaimedController(0);
    (void)i2c_view.hardwareInUse();
    ASSERT_EQ(rb.ensures.size(), 5u);
    for (const auto& e : rb.ensures) {
        EXPECT_EQ(e.kind, Kind::I2C);
        EXPECT_EQ(e.axis, Axis::Logical);
        EXPECT_EQ(e.registrar, &lhal::v2::i2c::BusTraits::registerLocalLogical);
    }

    // Non-managed kinds do not ensure Logical on commitBuses / claimController.
    rb.reset();
    lhal::v2::uart::BusView uart_view{&rb};
    lhal::v2::i2s::BusView i2s_view{&rb};
    lhal::v2::pdm::BusView pdm_view{&rb};
    (void)uart_view.commitBuses(lhal::v2::bus::WaitForever{});
    (void)uart_view.claimController();
    (void)i2s_view.commitBuses(lhal::v2::bus::WaitForever{});
    (void)i2s_view.claimController();
    (void)pdm_view.commitBuses(lhal::v2::bus::WaitForever{});
    (void)pdm_view.claimController();
    EXPECT_TRUE(rb.ensures.empty());

    // acquireSlave order: Logical -> Slave -> acquireSlaveBus, and early stop on failure.
    lhal::v2::spi::SlaveBusConfig spi_scfg{};
    spi_scfg.pin_clk  = 1;
    spi_scfg.pin_mosi = 2;
    spi_scfg.pin_miso = 3;
    rb.reset();
    auto sr_ok = spi_view.acquireSlave(spi_scfg);
    EXPECT_FALSE(sr_ok.has_value());
    EXPECT_EQ(sr_ok.error(), lhal::v2::error::error_t::INVALID_STATE);
    ASSERT_EQ(rb.events.size(), 3u);
    EXPECT_EQ(rb.events[0], "ensure:L");
    EXPECT_EQ(rb.events[1], "ensure:S");
    EXPECT_EQ(rb.events[2], "acq:S");
    EXPECT_EQ(rb.ensures[0].registrar, &lhal::v2::spi::BusTraits::registerLocalLogical);
    EXPECT_EQ(rb.ensures[1].registrar, &lhal::v2::spi::BusTraits::registerLocalSlave);

    rb.reset();
    rb.fail_axis = Axis::Logical;
    auto sr_fl   = spi_view.acquireSlave(spi_scfg);
    ASSERT_FALSE(sr_fl.has_value());
    EXPECT_EQ(sr_fl.error(), lhal::v2::error::error_t::OUT_OF_RESOURCE);
    ASSERT_EQ(rb.events.size(), 1u);
    EXPECT_EQ(rb.events[0], "ensure:L");
    EXPECT_EQ(rb.slave_acq_calls, 0);

    rb.reset();
    rb.fail_axis = Axis::Slave;
    auto sr_fs   = spi_view.acquireSlave(spi_scfg);
    ASSERT_FALSE(sr_fs.has_value());
    EXPECT_EQ(sr_fs.error(), lhal::v2::error::error_t::OUT_OF_RESOURCE);
    ASSERT_EQ(rb.events.size(), 2u);
    EXPECT_EQ(rb.events[0], "ensure:L");
    EXPECT_EQ(rb.events[1], "ensure:S");
    EXPECT_EQ(rb.slave_acq_calls, 0);

    lhal::v2::i2c::SlaveBusConfig i2c_scfg{};
    i2c_scfg.pin_scl = 1;
    i2c_scfg.pin_sda = 2;
    rb.reset();
    auto ir_ok = i2c_view.acquireSlave(i2c_scfg);
    EXPECT_FALSE(ir_ok.has_value());
    ASSERT_EQ(rb.events.size(), 3u);
    EXPECT_EQ(rb.events[0], "ensure:L");
    EXPECT_EQ(rb.events[1], "ensure:S");
    EXPECT_EQ(rb.events[2], "acq:S");
    EXPECT_EQ(rb.ensures[0].registrar, &lhal::v2::i2c::BusTraits::registerLocalLogical);
    EXPECT_EQ(rb.ensures[1].registrar, &lhal::v2::i2c::BusTraits::registerLocalSlave);

    rb.reset();
    lhal::v2::bus::BusHandleToken spi_stok{0, static_cast<uint8_t>(Kind::SPI),
                                           static_cast<uint8_t>(lhal::v2::bus::BusRole::Slave), 0, 1};
    lhal::v2::bus::BusHandleToken i2c_stok{0, static_cast<uint8_t>(Kind::I2C),
                                           static_cast<uint8_t>(lhal::v2::bus::BusRole::Slave), 0, 1};
    EXPECT_TRUE(spi_view.close(lhal::v2::spi::SlaveBusHandle{spi_stok}).has_value());
    EXPECT_TRUE(i2c_view.close(lhal::v2::i2c::SlaveBusHandle{i2c_stok}).has_value());
    EXPECT_TRUE(rb.ensures.empty());
    EXPECT_EQ(rb.close_calls, 2);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    return RUN_ALL_TESTS();
}
