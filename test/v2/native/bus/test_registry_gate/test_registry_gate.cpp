// SPDX-License-Identifier: MIT
// Native gtest for the Access gate of the global bus registry under real
// threads: enterAccess / leaveAccess against close, closeDomain, acquire, and
// queries running at the same time, and gate calls that arrive while another
// registry operation holds the registry.
//
// The suite runs in several builds:
// - test_native: the default host build; the gate keeps the registry mutex.
// - test_native_registry_gate (+ _tsan): LHAL_REGISTRY_GATE_SHORTLOCK=1, the
//   ESP shape (managing flag + a short lock; an atomic_flag on the host), with
//   the test observation points (LHAL_TEST_REGISTRY_GATE_HOOKS), so the fast
//   path, the slow path, and the flag protocol are checked step by step.
// - test_native_espidf_fake_registry_gate: the same with the FreeRTOS
//   critical-section branch against the fake FreeRTOS headers.
// Tests that need the flag or the hooks are compiled only where they exist.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#if LHAL_REGISTRY_GATE_SHORTLOCK && defined(LHAL_TEST_REGISTRY_GATE_HOOKS)
#define LHAL_TEST_GATE_STEPS 1
#else
#define LHAL_TEST_GATE_STEPS 0
#endif

namespace lhal::v2::bus {
struct GlobalBusRegistryTestAccess {
    static std::unique_ptr<GlobalBusRegistry> makeIsolated(void)
    {
        return std::unique_ptr<GlobalBusRegistry>(new GlobalBusRegistry());
    }
    // Holds the registry the way every registry operation other than the gate
    // does (mutex, then managing flag), until destroyed on the same thread.
    class Hold {
    public:
        explicit Hold(GlobalBusRegistry& registry) : _guard{registry}
        {
        }

    private:
        GlobalBusRegistry::ManageGuard _guard;
    };
    // Holds only the registry mutex, with the flag left down.
    class MutexOnly {
    public:
        explicit MutexOnly(GlobalBusRegistry& registry) : _guard{registry._mutex}
        {
        }

    private:
        GlobalBusRegistry::Guard _guard;
    };
    static uint32_t inflight(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        GlobalBusRegistry::ManageGuard guard{registry};
        return registry._slots[token.slot].inflight_count;
    }
    // The first step of close() on a live bus, done under a Hold the caller
    // already has: the slot becomes Closing and its generation advances, so
    // every handle issued for it is stale from here on.
    static void beginCloseHeld(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        auto& s = registry._slots[token.slot];
        s.state = GlobalBusRegistry::SlotState::Closing;
        ++s.generation;
    }
    // Undo beginCloseHeld the way close() restores a bus whose teardown
    // changed nothing.
    static void restoreHeld(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        auto& s = registry._slots[token.slot];
        --s.generation;
        s.state = GlobalBusRegistry::SlotState::Live;
    }
#if LHAL_REGISTRY_GATE_SHORTLOCK
    static bool managing(GlobalBusRegistry& registry)
    {
        registry._gate.lock();
        const bool up = registry._managing;
        registry._gate.unlock();
        return up;
    }
    // Holds the short lock itself, so whatever needs it stops there.
    static void lockGate(GlobalBusRegistry& registry)
    {
        registry._gate.lock();
    }
    static void unlockGate(GlobalBusRegistry& registry)
    {
        registry._gate.unlock();
    }
    // Read while the caller holds the short lock (lockGate).
    static uint32_t inflightGated(GlobalBusRegistry& registry, const BusHandleToken& token)
    {
        return registry._slots[token.slot].inflight_count;
    }
    static bool managingGated(GlobalBusRegistry& registry)
    {
        return registry._managing;
    }
    // Raises or lowers the flag under the short lock without taking the
    // mutex: gate calls go to the slow path while the mutex stays free.
    static void forceManaging(GlobalBusRegistry& registry, bool up)
    {
        registry._gate.lock();
        registry._managing = up;
        registry._gate.unlock();
    }
    // Whether the short lock is held at this moment (by anyone). Only the
    // atomic_flag short lock can be probed; the fake FreeRTOS critical
    // section is a recursive mutex and always reports held.
    static bool gateHeld(GlobalBusRegistry& registry)
    {
#if LHAL_REGISTRY_GATE_FREERTOS_CRITICAL_
        (void)registry;
        return true;
#else
        if (!registry._gate._flag.test_and_set(std::memory_order_acquire)) {
            registry._gate._flag.clear(std::memory_order_release);
            return false;
        }
        return true;
#endif
    }
    // Whether the registry mutex is free right now (taken and given back).
    static bool mutexIsFree(GlobalBusRegistry& registry)
    {
        if (!registry._mutex.lock(0).has_value()) return false;
        (void)registry._mutex.unlock();
        return true;
    }
#endif
};
}  // namespace lhal::v2::bus

namespace {

namespace v2    = lhal::v2;
namespace bus   = lhal::v2::bus;
namespace error = lhal::v2::error;
namespace i2c   = lhal::v2::i2c;
using bus::BusHandleToken;
using bus::BusRole;
using bus::GlobalBusRegistry;
using TA = bus::GlobalBusRegistryTestAccess;
using v2::result_t;
using v2::types::bus_kind_t;
using namespace std::chrono_literals;

// Long enough for a thread that does not block to finish its call; the
// assertions using it only fail when the call did NOT block.
constexpr auto kBlockedWindow = 50ms;
// Upper bound for a released waiter to come back, or for a thread to reach a
// step (hang = failure).
constexpr auto kReturnLimit = 5000ms;

bool waitUntil(const std::function<bool()>& condition, std::chrono::milliseconds limit)
{
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!condition()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(1ms);
    }
    return true;
}
bool waitUntil(const std::atomic<bool>& flag, std::chrono::milliseconds limit)
{
    return waitUntil([&] { return flag.load(); }, limit);
}

// A thread that is always joined, also when an ASSERT leaves the test early:
// `unblock` runs before every join (also the normal one, so it must be
// harmless then) and must release whatever the thread may wait for.
class ScopedThread {
public:
    ScopedThread(std::function<void()> body, std::function<void()> unblock = {})
        : _unblock{std::move(unblock)}, _thread{std::move(body)}
    {
    }
    ~ScopedThread()
    {
        join();
    }
    void join(void)
    {
        if (_thread.joinable()) {
            if (_unblock) _unblock();
            _thread.join();
        }
    }
    ScopedThread(const ScopedThread&)            = delete;
    ScopedThread& operator=(const ScopedThread&) = delete;

private:
    std::function<void()> _unblock;
    std::thread _thread;
};

//--------------------------------------------------------------------------
// Observation points (LHAL_TEST_REGISTRY_GATE_HOOKS)

#if LHAL_TEST_GATE_STEPS
using Point                   = bus::detail::RegistryGatePoint;
constexpr size_t kPointCount  = 8;
thread_local bool t_op_thread = false;

struct Steps {
    std::atomic<int> reached[kPointCount]{};
    std::atomic<int> op_raises{0};
    // Park: the thread that reaches `park_point` (the `park_nth` time on the
    // op thread, or any thread when park_nth == 0) waits there until unpark.
    std::atomic<int> park_point{-1};
    std::atomic<int> park_nth{0};
    std::atomic<bool> parked{false};
    std::atomic<bool> unpark{false};
    // Count changes made without the short lock held.
    GlobalBusRegistry* check_gate = nullptr;
    std::atomic<int> unlocked_count_changes{0};
};
Steps* g_steps = nullptr;

void onPoint(Point point)
{
    Steps& st   = *g_steps;
    const int p = static_cast<int>(point);
    if (point == Point::CountChange) {
        if (st.check_gate != nullptr && !TA::gateHeld(*st.check_gate)) ++st.unlocked_count_changes;
        ++st.reached[p];
        return;
    }
    if (point == Point::ManageRaise && t_op_thread) {
        ++st.op_raises;
    }
    if (p == st.park_point.load()) {
        const int nth  = st.park_nth.load();
        const bool hit = nth == 0 || (t_op_thread && point == Point::ManageRaise && st.op_raises.load() == nth);
        if (hit && !st.parked.exchange(true)) {
            ++st.reached[p];
            while (!st.unpark.load()) {
                std::this_thread::sleep_for(1ms);
            }
            return;
        }
    }
    ++st.reached[p];
}

// Installs the observation hook for one test; uninstalled after every
// thread of the test has been joined (declare it first).
class StepScope {
public:
    StepScope(void)
    {
        g_steps                               = &_steps;
        bus::detail::registry_gate_test_point = &onPoint;
    }
    ~StepScope()
    {
        _steps.unpark                         = true;
        bus::detail::registry_gate_test_point = nullptr;
        g_steps                               = nullptr;
    }
    Steps& operator*(void)
    {
        return _steps;
    }
    Steps* operator->(void)
    {
        return &_steps;
    }
    bool waitReached(Point point, std::chrono::milliseconds limit = kReturnLimit)
    {
        return waitUntil([&] { return _steps.reached[static_cast<int>(point)].load() > 0; }, limit);
    }
    void parkAt(Point point, int nth = 0)
    {
        _steps.parked     = false;
        _steps.unpark     = false;
        _steps.park_nth   = nth;
        _steps.park_point = static_cast<int>(point);
    }
    void release(void)
    {
        _steps.unpark = true;
    }

private:
    Steps _steps;
};
#define STEP_SCOPE(name)           StepScope name
#define WAIT_REACHED(scope, point) EXPECT_TRUE((scope).waitReached(Point::point)) << "never reached " #point
#else
// Without the hooks the waits fall back to the fixed window alone.
#define STEP_SCOPE(name) \
    do {                 \
    } while (0)
#define WAIT_REACHED(scope, point) \
    do {                           \
    } while (0)
#endif

//--------------------------------------------------------------------------
// Fakes

// Live buses, as seen by the test. A gate call that hands out a bus not in
// this set, or a bus destroyed while a caller is inside, is a gate failure.
struct BusLedger {
    std::mutex mutex;
    std::set<const void*> live;
    std::vector<std::string> violations;

    void violation(const std::string& what)
    {
        std::lock_guard<std::mutex> lock{mutex};
        if (violations.size() < 16) violations.push_back(what);
    }
};

class GateFakeBus : public i2c::IBus {
public:
    explicit GateFakeBus(BusLedger& ledger) : _ledger{ledger}
    {
        std::lock_guard<std::mutex> lock{_ledger.mutex};
        _ledger.live.insert(this);
    }
    ~GateFakeBus() override
    {
        if (users.load() != 0) {
            _ledger.violation("bus destroyed while a gate caller was inside");
        }
        std::lock_guard<std::mutex> lock{_ledger.mutex};
        _ledger.live.erase(this);
    }
    // Counted by gate callers between a successful enterAccess and the
    // matching leaveAccess.
    std::atomic<int> users{0};
    bool throw_on_close = false;

    uint32_t maxFrequency() const override
    {
        return frequency_hook ? frequency_hook() : 0;
    }
    std::function<uint32_t()> frequency_hook;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        if (throw_on_close) throw std::runtime_error("teardown");
        return bus::CloseOutcome::success();
    }

private:
    BusLedger& _ledger;
};

bus::ResourceKey keyFor(int n)
{
    return bus::ResourceKey::fromPins(bus_kind_t::I2C, {static_cast<v2::types::gpio_number_t>(2 * n),
                                                        static_cast<v2::types::gpio_number_t>(2 * n + 1)});
}

result_t<BusHandleToken> acquire(GlobalBusRegistry& registry, BusLedger& ledger, uint8_t domain, int key,
                                 GateFakeBus** made_out = nullptr)
{
    return registry.acquireOrFind(domain, bus_kind_t::I2C, BusRole::Master, keyFor(key),
                                  [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                                      auto* made = new GateFakeBus(ledger);
                                      if (made_out != nullptr) *made_out = made;
                                      return std::unique_ptr<bus::IBus>(made);
                                  });
}

result_t<v2::bus::IBus*> enter(GlobalBusRegistry& registry, const BusHandleToken& token)
{
    return registry.enterAccess(token, bus_kind_t::I2C, BusRole::Master);
}

std::string errText(error::error_t e)
{
    return error::toString(e);
}

error::error_t errorOf(const result_t<void>& r)
{
    return r.has_value() ? error::error_t::OK : r.error();
}

TEST(RegistryQueryDomain, ConcurrentQueriesAndClose)
{
    BusLedger ledger;
    auto registry     = lhal::v2::bus::GlobalBusRegistryTestAccess::makeIsolated();
    GateFakeBus* made = nullptr;
    auto token        = acquire(*registry, ledger, 1, 77, &made);
    ASSERT_TRUE(token.has_value()) << errText(token.error());
    std::atomic<bool> querying{false}, resume{false};
    made->frequency_hook = [&] {
        querying = true;
        EXPECT_TRUE(waitUntil(resume, kReturnLimit));
        return 123u;
    };
    ScopedThread reader{[&] {
                            auto r = registry->maxFrequency(*token, bus_kind_t::I2C, BusRole::Master, 1);
                            ASSERT_TRUE(r.has_value()) << errText(r.error());
                            EXPECT_EQ(*r, 123u);
                        },
                        [&] { resume = true; }};
    ASSERT_TRUE(waitUntil(querying, kReturnLimit));
    auto busy = registry->close(*token);
    resume    = true;
    reader.join();
    ASSERT_FALSE(busy.has_value());
    EXPECT_EQ(busy.error(), error::error_t::BUSY);
    auto closed = registry->close(*token);
    ASSERT_TRUE(closed.has_value()) << errText(closed.error());
    auto stale = registry->isBroken(*token, bus_kind_t::I2C, BusRole::Master, 1);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::CLOSED);
}
TEST(RegistryQueryDomain, LiveBusQueriesRejectAnotherDomain)
{
    BusLedger ledger;
    auto registry_owner = lhal::v2::bus::GlobalBusRegistryTestAccess::makeIsolated();
    auto& registry      = *registry_owner;
    auto token          = acquire(registry, ledger, 1, 77);
    ASSERT_TRUE(token.has_value()) << errText(token.error());

    auto own = registry.isBroken(*token, bus_kind_t::I2C, BusRole::Master, 1);
    ASSERT_TRUE(own.has_value()) << errText(own.error());
    EXPECT_FALSE(*own);

    auto unrestricted = registry.isBroken(*token, bus_kind_t::I2C, BusRole::Master);
    ASSERT_TRUE(unrestricted.has_value()) << errText(unrestricted.error());

    auto foreign = registry.isBroken(*token, bus_kind_t::I2C, BusRole::Master, 2);
    ASSERT_FALSE(foreign.has_value());
    EXPECT_EQ(foreign.error(), error::error_t::INVALID_ARGUMENT);

    auto foreign_name = registry.backendName(*token, bus_kind_t::I2C, BusRole::Master, 2);
    ASSERT_FALSE(foreign_name.has_value());
    EXPECT_EQ(foreign_name.error(), error::error_t::INVALID_ARGUMENT);
}

//--------------------------------------------------------------------------
// The flag (short-lock builds only)

#if LHAL_REGISTRY_GATE_SHORTLOCK
// The flag exists only in this build, so this test also shows which build ran.
TEST(RegistryGate, ManagingFlagIsUpExactlyWhileARegistryOperationHoldsTheRegistry)
{
    auto registry = TA::makeIsolated();
    EXPECT_FALSE(TA::managing(*registry));
    {
        TA::Hold hold{*registry};
        EXPECT_TRUE(TA::managing(*registry));
    }
    EXPECT_FALSE(TA::managing(*registry));
    (void)registry->occupiedCount();
    EXPECT_FALSE(TA::managing(*registry));
}

// With the flag down the gate must not need the mutex: a thread that holds
// only the mutex does not stop enterAccess / leaveAccess. (A gate that always
// took the slow path would still be correct, but would lose the point of the
// flag.)
TEST(RegistryGate, GateCallsPassWhileOnlyTheMutexIsHeldAndTheFlagIsDown)
{
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());

    std::atomic<bool> done{false};
    error::error_t entered = error::error_t::OK;
    error::error_t left    = error::error_t::OK;
    bool done_while_held   = false;
    {
        std::optional<TA::MutexOnly> mutex_only;
        mutex_only.emplace(*registry);
        ScopedThread caller{[&] {
                                auto query = registry->isBroken(*token, bus_kind_t::I2C, BusRole::Master, 1);
                                EXPECT_TRUE(query.has_value()) << errText(query.error());
                                auto e  = enter(*registry, token.value());
                                entered = e.has_value() ? error::error_t::OK : e.error();
                                if (e.has_value()) left = errorOf(registry->leaveAccess(token.value()));
                                done = true;
                            },
                            [&] { mutex_only.reset(); }};
        done_while_held = waitUntil(done, 2000ms);
        mutex_only.reset();
        caller.join();
    }
    EXPECT_TRUE(done_while_held) << "the gate waited for the mutex with the flag down";
    EXPECT_EQ(entered, error::error_t::OK) << "err=" << errText(entered);
    EXPECT_EQ(left, error::error_t::OK) << "err=" << errText(left);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

// The flag is lowered while the registry is still held: a holder stopped at
// lowering the flag (the test holds the short lock) still owns the mutex. If
// it released the mutex first, the next holder could run with the flag down.
TEST(RegistryGate, ARegistryOperationLowersTheFlagBeforeReleasingTheRegistry)
{
    STEP_SCOPE(steps);
    auto registry = TA::makeIsolated();
    std::atomic<bool> held{false};
    std::atomic<bool> release{false};
    std::atomic<bool> done{false};
    bool gate_locked = false;
    ScopedThread holder{[&] {
                            {
                                TA::Hold hold{*registry};
                                held = true;
                                while (!release.load()) {
                                    std::this_thread::sleep_for(1ms);
                                }
                            }
                            done = true;
                        },
                        [&] {
                            release = true;
                            if (gate_locked) TA::unlockGate(*registry);
                            gate_locked = false;
                        }};
    ASSERT_TRUE(waitUntil(held, kReturnLimit));
    TA::lockGate(*registry);
    gate_locked = true;
    release     = true;
    WAIT_REACHED(steps, ManageLower);
    std::this_thread::sleep_for(kBlockedWindow);  // the holder is now stopped at lowering the flag
    EXPECT_FALSE(done.load());
    const bool free_while_lowering = TA::mutexIsFree(*registry);
    TA::unlockGate(*registry);
    gate_locked = false;
    EXPECT_FALSE(free_while_lowering) << "the registry was released before the flag was lowered";
    ASSERT_TRUE(waitUntil(done, kReturnLimit));
    holder.join();
    EXPECT_FALSE(TA::managing(*registry));
    EXPECT_TRUE(TA::mutexIsFree(*registry));
}
#endif

//--------------------------------------------------------------------------
// Count changes happen inside the short lock (step-checked builds)

#if LHAL_TEST_GATE_STEPS
// The test holds the short lock: a fast-path enter / leave stops before it
// changes the count, and finishes with the count changed once released.
TEST(RegistryGate, FastPathChangesTheCountOnlyInsideTheShortLock)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());
    steps->check_gate = registry.get();

    for (int leave = 0; leave < 2; ++leave) {
        std::atomic<bool> done{false};
        error::error_t got = error::error_t::OK;
        bool gate_locked   = false;
        TA::lockGate(*registry);
        gate_locked = true;
        ScopedThread caller{[&] {
                                if (leave == 0) {
                                    auto e = enter(*registry, token.value());
                                    got    = e.has_value() ? error::error_t::OK : e.error();
                                } else {
                                    got = errorOf(registry->leaveAccess(token.value()));
                                }
                                done = true;
                            },
                            [&] {
                                if (gate_locked) TA::unlockGate(*registry);
                                gate_locked = false;
                            }};
        std::this_thread::sleep_for(kBlockedWindow);
        const bool passed    = done.load();
        const uint32_t count = TA::inflightGated(*registry, token.value());
        TA::unlockGate(*registry);
        gate_locked = false;
        EXPECT_FALSE(passed) << (leave ? "leaveAccess" : "enterAccess") << " passed the held short lock";
        EXPECT_EQ(count, leave ? 1u : 0u) << "the count changed while the test held the short lock";
        ASSERT_TRUE(waitUntil(done, kReturnLimit));
        caller.join();
        EXPECT_EQ(got, error::error_t::OK) << "err=" << errText(got);
        EXPECT_EQ(TA::inflight(*registry, token.value()), leave ? 0u : 1u);
    }
    EXPECT_EQ(steps->unlocked_count_changes.load(), 0) << "a count changed without the short lock";
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

// The slow path (flag up) holds the mutex, then still changes the count only
// inside the short lock: stopped there by the test, the count stays put.
TEST(RegistryGate, SlowPathChangesTheCountOnlyInsideTheShortLock)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());
    steps->check_gate = registry.get();

    for (int leave = 0; leave < 2; ++leave) {
        const Point locked = leave ? Point::LeaveSlowLocked : Point::EnterSlowLocked;
        steps.parkAt(locked);
        TA::forceManaging(*registry, true);
        std::atomic<bool> done{false};
        error::error_t got = error::error_t::OK;
        bool gate_locked   = false;
        ScopedThread caller{[&] {
                                if (leave == 0) {
                                    auto e = enter(*registry, token.value());
                                    got    = e.has_value() ? error::error_t::OK : e.error();
                                } else {
                                    got = errorOf(registry->leaveAccess(token.value()));
                                }
                                done = true;
                            },
                            [&] {
                                steps.release();
                                if (gate_locked) TA::unlockGate(*registry);
                                gate_locked = false;
                            }};
        ASSERT_TRUE(steps.waitReached(locked)) << "the call never took the slow path";
        TA::lockGate(*registry);
        gate_locked = true;
        steps.release();
        std::this_thread::sleep_for(kBlockedWindow);
        const bool passed    = done.load();
        const uint32_t count = TA::inflightGated(*registry, token.value());
        TA::unlockGate(*registry);
        gate_locked = false;
        EXPECT_FALSE(passed) << "the slow path passed the held short lock";
        EXPECT_EQ(count, leave ? 1u : 0u) << "the slow path changed the count without the short lock";
        ASSERT_TRUE(waitUntil(done, kReturnLimit));
        caller.join();
        TA::forceManaging(*registry, false);
        EXPECT_EQ(got, error::error_t::OK) << "err=" << errText(got);
        EXPECT_EQ(TA::inflight(*registry, token.value()), leave ? 0u : 1u);
    }
    EXPECT_EQ(steps->unlocked_count_changes.load(), 0) << "a count changed without the short lock";
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

//--------------------------------------------------------------------------
// Every registry operation raises the flag under the short lock

struct OpCase {
    const char* name;
    int raises;  // ManageGuard sections the operation runs (each raises the flag once)
    std::function<void(GlobalBusRegistry&, BusLedger&, BusHandleToken)> prepare;
    std::function<void(GlobalBusRegistry&, BusLedger&, BusHandleToken)> op;
};

constexpr uint8_t kDomain = 1;

std::vector<OpCase> opCases(void)
{
    using R   = GlobalBusRegistry;
    using L   = BusLedger;
    using T   = BusHandleToken;
    auto none = [](R&, L&, T) {};
    auto make = [](L& ledger) {
        return [&ledger]() -> result_t<std::unique_ptr<bus::IBus>> {
            return std::unique_ptr<bus::IBus>(new GateFakeBus(ledger));
        };
    };
    const auto I2C = bus_kind_t::I2C;
    const auto M   = BusRole::Master;
    return {
        {"acquireOrFind (new bus)", 2, none,
         [=](R& r, L& l, T) { (void)r.acquireOrFind(kDomain, I2C, M, keyFor(9), make(l)); }},
        {"acquireOrFind (hit)", 1, none,
         [=](R& r, L& l, T) { (void)r.acquireOrFind(kDomain, I2C, M, keyFor(1), make(l)); }},
        {"acquireOrFind (factory fails)", 2, none,
         [=](R& r, L&, T) {
             (void)r.acquireOrFind(kDomain, I2C, M, keyFor(9), []() -> result_t<std::unique_ptr<bus::IBus>> {
                 return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
             });
         }},
        {"acquireOrFind (factory throws: ReservationRollback)", 2, none,
         [=](R& r, L&, T) {
             try {
                 (void)r.acquireOrFind(kDomain, I2C, M, keyFor(9), []() -> result_t<std::unique_ptr<bus::IBus>> {
                     throw std::runtime_error("make");
                 });
             } catch (const std::runtime_error&) {
             }
         }},
        {"close", 2, none, [](R& r, L&, T t) { (void)r.close(t); }},
        {"close (teardown throws: TeardownGuard)", 2, none,
         [](R& r, L&, T t) {
             try {
                 (void)r.close(t);
             } catch (const std::runtime_error&) {
             }
         }},
        {"closeInDomain", 2, none, [](R& r, L&, T t) { (void)r.closeInDomain(kDomain, t); }},
        {"closeDomain (with DomainTeardownGuard)", 4, none, [](R& r, L&, T) { (void)r.closeDomain(kDomain); }},
        {"closeDomainBestEffort", 4, none, [](R& r, L&, T) { (void)r.closeDomainBestEffort(kDomain); }},
        {"closeDomainDetailed", 4, none, [](R& r, L&, T) { (void)r.closeDomainDetailed(kDomain); }},

        {"retainWireRef", 1, none, [](R& r, L&, T t) { (void)r.retainWireRef(t); }},
        {"releaseWireRef", 1, [](R& r, L&, T t) { (void)r.retainWireRef(t); },
         [](R& r, L&, T t) { (void)r.releaseWireRef(t); }},
        {"isLive", 1, none, [](R& r, L&, T t) { (void)r.isLive(t); }},
        {"contains", 1, none, [](R& r, L&, T t) { (void)r.contains(t); }},
        {"occupiedCount()", 1, none, [](R& r, L&, T) { (void)r.occupiedCount(); }},
        {"occupiedCount(domain)", 1, none, [](R& r, L&, T) { (void)r.occupiedCount(kDomain); }},
        {"domainUsage", 1, none, [](R& r, L&, T) { (void)r.domainUsage(kDomain); }},
        {"domainIdAllocated", 1, none, [](R& r, L&, T) { (void)r.domainIdAllocated(kDomain); }},
        {"allocateDomainId", 1, none, [](R& r, L&, T) { (void)r.allocateDomainId(); }},
        {"releaseDomainId", 1, [](R& r, L&, T) { (void)r.allocateDomainId(); },
         [](R& r, L&, T) { r.releaseDomainId(kDomain + 1); }},
        {"LiveSnapshot", 1, none, [=](R& r, L&, T) { GlobalBusRegistry::LiveSnapshot snapshot{r, kDomain, I2C, M}; }},
    };
}

// Fresh registry with one live bus (key 1) in kDomain for each run.
struct OpRun {
    BusLedger ledger;
    std::unique_ptr<GlobalBusRegistry> registry = TA::makeIsolated();
    GateFakeBus* made                           = nullptr;
    BusHandleToken token{};

    bool setUp(const OpCase& c)
    {
        auto t = acquire(*registry, ledger, kDomain, 1, &made);
        if (!t.has_value()) return false;
        token = t.value();
        if (std::string{c.name}.find("teardown throws") != std::string::npos) made->throw_on_close = true;
        c.prepare(*registry, ledger, token);
        return true;
    }
    void tearDown(void)
    {
        bool alive = false;
        {
            std::lock_guard<std::mutex> lock{ledger.mutex};
            alive = made != nullptr && ledger.live.count(made) != 0;
        }
        if (alive) made->throw_on_close = false;
        (void)registry->closeDomain(kDomain);
    }
};

// For each operation: run it once to count the flag raises on its thread
// (each ManageGuard section raises once; a section left on the bare mutex
// does not), then stop it at every raise in turn with the short lock held by
// the test: it must stop there with the flag still down. An operation that
// raised the flag without the short lock, or skipped the flag, is caught.
TEST(RegistryGate, EveryRegistryOperationRaisesTheFlagUnderTheShortLock)
{
    for (const auto& c : opCases()) {
        SCOPED_TRACE(c.name);
        {
            STEP_SCOPE(steps);
            OpRun run;
            ASSERT_TRUE(run.setUp(c));
            ScopedThread t{[&] {
                t_op_thread = true;
                c.op(*run.registry, run.ledger, run.token);
                t_op_thread = false;
            }};
            t.join();
            EXPECT_EQ(steps->op_raises.load(), c.raises) << "flag raises of " << c.name;
            run.tearDown();
        }
        for (int nth = 1; nth <= c.raises; ++nth) {
            SCOPED_TRACE("raise " + std::to_string(nth));
            STEP_SCOPE(steps);
            OpRun run;
            ASSERT_TRUE(run.setUp(c));
            steps.parkAt(Point::ManageRaise, nth);
            std::atomic<bool> done{false};
            bool gate_locked = false;
            ScopedThread t{[&] {
                               t_op_thread = true;
                               c.op(*run.registry, run.ledger, run.token);
                               t_op_thread = false;
                               done        = true;
                           },
                           [&] {
                               steps.release();
                               if (gate_locked) TA::unlockGate(*run.registry);
                               gate_locked = false;
                           }};
            const bool reached = waitUntil(
                [&] { return steps->reached[static_cast<int>(Point::ManageRaise)].load() > 0 && steps->parked.load(); },
                kReturnLimit);
            ASSERT_TRUE(reached) << c.name << " never reached flag raise " << nth;
            TA::lockGate(*run.registry);
            gate_locked = true;
            steps.release();
            std::this_thread::sleep_for(kBlockedWindow);
            const bool flag_up = TA::managingGated(*run.registry);
            TA::unlockGate(*run.registry);
            gate_locked = false;
            EXPECT_FALSE(flag_up) << c.name << " raised the flag while the test held the short lock";
            ASSERT_TRUE(waitUntil(done, kReturnLimit));
            t.join();
            run.tearDown();
        }
    }
}
#endif

//--------------------------------------------------------------------------
// Gate calls that meet a registry operation in progress (every build)

TEST(RegistryGate, EnterWaitsForARegistryOperationAndThenSucceeds)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());

    std::atomic<bool> done{false};
    error::error_t got = error::error_t::OK;
    {
        std::optional<TA::Hold> hold;
        hold.emplace(*registry);
        ScopedThread entrant{[&] {
                                 auto e = enter(*registry, token.value());
                                 got    = e.has_value() ? error::error_t::OK : e.error();
                                 done   = true;
                             },
                             [&] { hold.reset(); }};
        WAIT_REACHED(steps, EnterSlow);
        std::this_thread::sleep_for(kBlockedWindow);
        EXPECT_FALSE(done.load()) << "enterAccess passed while a registry operation held the registry";
        hold.reset();
        ASSERT_TRUE(waitUntil(done, kReturnLimit)) << "enterAccess did not return after the registry was released";
    }
    ASSERT_EQ(got, error::error_t::OK) << "err=" << errText(got);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 1u);
    auto left = registry->leaveAccess(token.value());
    ASSERT_TRUE(left.has_value()) << "err=" << errText(left.error());
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

TEST(RegistryGate, EnterThatWaitedReportsClosedWhenTheBusWasClosedMeanwhile)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());

    std::atomic<bool> done{false};
    error::error_t got = error::error_t::OK;
    {
        std::optional<TA::Hold> hold;
        hold.emplace(*registry);
        ScopedThread entrant{[&] {
                                 auto e = enter(*registry, token.value());
                                 got    = e.has_value() ? error::error_t::OK : e.error();
                                 if (e.has_value()) (void)registry->leaveAccess(token.value());
                                 done = true;
                             },
                             [&] { hold.reset(); }};
        // The entrant is on the slow path before the close runs, so it must
        // check the slot again after the wait.
        WAIT_REACHED(steps, EnterSlow);
        std::this_thread::sleep_for(kBlockedWindow);
        EXPECT_FALSE(done.load()) << "enterAccess passed while a registry operation held the registry";
        TA::beginCloseHeld(*registry, token.value());
        hold.reset();
        ASSERT_TRUE(waitUntil(done, kReturnLimit)) << "enterAccess did not return after the registry was released";
    }
    EXPECT_EQ(got, error::error_t::CLOSED) << "err=" << errText(got);
    {
        TA::Hold hold{*registry};
        TA::restoreHeld(*registry, token.value());
    }
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

TEST(RegistryGate, LeaveWaitsForARegistryOperationAndThenSucceeds)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());
    auto entered = enter(*registry, token.value());
    ASSERT_TRUE(entered.has_value()) << "err=" << errText(entered.error());

    std::atomic<bool> done{false};
    error::error_t got = error::error_t::OK;
    {
        std::optional<TA::Hold> hold;
        hold.emplace(*registry);
        ScopedThread leaver{[&] {
                                got  = errorOf(registry->leaveAccess(token.value()));
                                done = true;
                            },
                            [&] { hold.reset(); }};
        WAIT_REACHED(steps, LeaveSlow);
        std::this_thread::sleep_for(kBlockedWindow);
        EXPECT_FALSE(done.load()) << "leaveAccess passed while a registry operation held the registry";
        hold.reset();
        ASSERT_TRUE(waitUntil(done, kReturnLimit)) << "leaveAccess did not return after the registry was released";
    }
    EXPECT_EQ(got, error::error_t::OK) << "err=" << errText(got);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

// leaveAccess with nothing entered also waits, then reports INVALID_STATE and
// leaves the count at 0.
TEST(RegistryGate, LeaveThatWaitedReportsInvalidStateWithoutAnEntry)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());

    std::atomic<bool> done{false};
    error::error_t got = error::error_t::OK;
    {
        std::optional<TA::Hold> hold;
        hold.emplace(*registry);
        ScopedThread leaver{[&] {
                                got  = errorOf(registry->leaveAccess(token.value()));
                                done = true;
                            },
                            [&] { hold.reset(); }};
        WAIT_REACHED(steps, LeaveSlow);
        std::this_thread::sleep_for(kBlockedWindow);
        EXPECT_FALSE(done.load()) << "leaveAccess passed while a registry operation held the registry";
        hold.reset();
        ASSERT_TRUE(waitUntil(done, kReturnLimit)) << "leaveAccess did not return after the registry was released";
    }
    EXPECT_EQ(got, error::error_t::INVALID_STATE) << "err=" << errText(got);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

// A registry operation that had to wait for another one keeps gate calls out
// while its own flag is up, like any other.
TEST(RegistryGate, ASecondRegistryOperationThatWaitedStillKeepsTheGateOut)
{
    STEP_SCOPE(steps);
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());

    std::atomic<bool> second_holds{false};
    std::atomic<bool> second_release{false};
    std::atomic<bool> entered{false};
    std::atomic<bool> left{false};
    error::error_t enter_err = error::error_t::OK;
    error::error_t leave_err = error::error_t::OK;
    std::optional<TA::Hold> first;
    first.emplace(*registry);
    ScopedThread second{[&] {
                            TA::Hold hold{*registry};
                            second_holds = true;
                            while (!second_release.load()) {
                                std::this_thread::sleep_for(1ms);
                            }
                        },
                        [&] {
                            first.reset();
                            second_release = true;
                        }};
    WAIT_REACHED(steps, ManageArrive);
    std::this_thread::sleep_for(kBlockedWindow);  // the second holder is now waiting for the mutex
    EXPECT_FALSE(second_holds.load());
    first.reset();
    ASSERT_TRUE(waitUntil(second_holds, kReturnLimit)) << "the waiting registry operation never ran";
    ScopedThread entrant{[&] {
                             auto e    = enter(*registry, token.value());
                             enter_err = e.has_value() ? error::error_t::OK : e.error();
                             entered   = true;
                             if (e.has_value()) leave_err = errorOf(registry->leaveAccess(token.value()));
                             left = true;
                         },
                         [&] { second_release = true; }};
    std::this_thread::sleep_for(kBlockedWindow);
    EXPECT_FALSE(entered.load()) << "enterAccess passed while the second registry operation held the registry";
    second_release = true;
    second.join();
    ASSERT_TRUE(waitUntil(left, kReturnLimit)) << "the gate call did not return after the registry was released";
    entrant.join();
    EXPECT_EQ(enter_err, error::error_t::OK) << "err=" << errText(enter_err);
    EXPECT_EQ(leave_err, error::error_t::OK) << "err=" << errText(leave_err);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

//--------------------------------------------------------------------------
// Gate calls racing registry operations

// Entrant threads repeat enterAccess / leaveAccess on the current handle of
// one bus. A manager thread closes it (and its whole domain), acquires it
// again, and queries the registry, all the time. Invariants:
// - a successful enterAccess hands out a bus that is alive, and it stays
//   alive until the matching leaveAccess (close never succeeds in between);
// - after a close succeeded, its handle is never admitted again;
// - leaveAccess after a successful enterAccess always succeeds, and the
//   in-flight count ends at 0.
// The run lasts kRunTime and then until a close has succeeded at least once
// (capped), so a slow host makes it longer rather than vacuous.
TEST(RegistryGate, ConcurrentGateCallsAndRegistryOperationsKeepTheInvariants)
{
    STEP_SCOPE(steps);
    constexpr int kEntrants = 3;
    constexpr auto kRunTime = 600ms;
    constexpr auto kRunCap  = 10000ms;
    constexpr uint8_t kDom  = 7;
    constexpr int kKey      = 3;
    constexpr int kOtherKey = 4;
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto first    = acquire(*registry, ledger, kDom, kKey);
    ASSERT_TRUE(first.has_value()) << "err=" << errText(first.error());
#if LHAL_TEST_GATE_STEPS
    steps->check_gate = registry.get();
#endif

    std::atomic<BusHandleToken> current{first.value()};
    std::mutex closed_mutex;
    std::set<uint64_t> closed;  // (slot, generation) of handles whose close succeeded
    const auto idOf = [](const BusHandleToken& t) { return (uint64_t{t.slot} << 32) | t.generation; };
    std::atomic<bool> stop{false};
    std::atomic<long> admitted{0};
    std::atomic<long> refused{0};
    std::atomic<long> closes{0};
    std::atomic<long> domain_closes{0};
    std::atomic<long> busy{0};

    std::vector<std::unique_ptr<ScopedThread>> entrants;
    for (int i = 0; i < kEntrants; ++i) {
        entrants.emplace_back(new ScopedThread{
            [&] {
                while (!stop.load(std::memory_order_relaxed)) {
                    const auto token = current.load();
                    auto e           = enter(*registry, token);
                    if (!e.has_value()) {
                        ++refused;
                        std::this_thread::yield();
                        continue;
                    }
                    ++admitted;
                    {
                        std::lock_guard<std::mutex> lock{ledger.mutex};
                        if (ledger.live.count(e.value()) == 0) {
                            ledger.violations.push_back("enterAccess handed out a destroyed bus");
                            stop = true;
                            return;
                        }
                    }
                    auto* fake = static_cast<GateFakeBus*>(static_cast<i2c::IBus*>(e.value()));
                    ++fake->users;
                    {
                        std::lock_guard<std::mutex> lock{closed_mutex};
                        if (closed.count(idOf(token)) != 0) {
                            ledger.violation(
                                "enterAccess admitted a handle after its "
                                "close succeeded");
                        }
                    }
                    std::this_thread::yield();
                    --fake->users;
                    auto l = registry->leaveAccess(token);
                    if (!l.has_value()) {
                        ledger.violation("leaveAccess failed after a successful enterAccess: " + errText(l.error()));
                    }
                    std::this_thread::yield();
                }
            },
            [&] { stop = true; }});
    }

    {
        ScopedThread manager{[&] {
            const auto start = std::chrono::steady_clock::now();
            for (int round = 0;; ++round) {
                const auto elapsed = std::chrono::steady_clock::now() - start;
                if (elapsed >= kRunCap) break;
                if (elapsed >= kRunTime && closes.load() + domain_closes.load() > 0) break;
                if (stop.load()) break;
                const auto token = current.load();
                // Queries and an unrelated bus also raise the managing flag.
                (void)registry->isLive(token);
                (void)registry->occupiedCount();
                auto other = acquire(*registry, ledger, kDom + 1, kOtherKey);
                if (other.has_value()) (void)registry->close(other.value());

                if (round % 8 == 7) {
                    auto r = registry->closeDomain(kDom);
                    if (!r.has_value()) {
                        if (r.error() != error::error_t::BUSY) {
                            ledger.violation("closeDomain returned " + errText(r.error()));
                        }
                        ++busy;
                        continue;
                    }
                    {
                        std::lock_guard<std::mutex> lock{closed_mutex};
                        closed.insert(idOf(token));
                    }
                    ++domain_closes;
                } else {
                    auto c = registry->close(token);
                    if (!c.has_value()) {
                        if (c.error() != error::error_t::BUSY) {
                            ledger.violation("close returned " + errText(c.error()) + " for the current handle");
                        }
                        ++busy;
                        continue;
                    }
                    {
                        std::lock_guard<std::mutex> lock{closed_mutex};
                        closed.insert(idOf(token));
                    }
                    ++closes;
                }
                auto next = acquire(*registry, ledger, kDom, kKey);
                if (!next.has_value()) {
                    ledger.violation("re-acquire failed: " + errText(next.error()));
                    break;
                }
                current = next.value();
            }
            stop = true;
        }};
    }
    entrants.clear();

    const auto last = current.load();
    EXPECT_TRUE(ledger.violations.empty()) << ledger.violations.front();
    EXPECT_EQ(TA::inflight(*registry, last), 0u);
#if LHAL_TEST_GATE_STEPS
    EXPECT_EQ(steps->unlocked_count_changes.load(), 0) << "a count changed without the short lock";
#endif
    ::testing::Test::RecordProperty("admitted", std::to_string(admitted.load()));
    ::testing::Test::RecordProperty("closes", std::to_string(closes.load() + domain_closes.load()));
    std::printf("RegistryGate race: admitted=%ld refused=%ld closes=%ld domain_closes=%ld busy=%ld\n", admitted.load(),
                refused.load(), closes.load(), domain_closes.load(), busy.load());
    if (closes.load() + domain_closes.load() == 0) {
        std::printf("RegistryGate race: no close succeeded within the cap; only the invariants were checked\n");
    }
    ASSERT_TRUE(registry->close(last).has_value());
}

// Several threads on one bus with no registry operation running: every count
// change is made by the gate itself, so a lost update shows as a failed
// leaveAccess or a count that does not return to 0.
TEST(RegistryGate, ParallelGateCallsOnOneBusKeepTheCountExact)
{
    STEP_SCOPE(steps);
    constexpr int kThreads = 4;
    constexpr int kRounds  = 20000;
    BusLedger ledger;
    auto registry = TA::makeIsolated();
    auto token    = acquire(*registry, ledger, 1, 1);
    ASSERT_TRUE(token.has_value()) << "err=" << errText(token.error());
#if LHAL_TEST_GATE_STEPS
    steps->check_gate = registry.get();
#endif

    std::atomic<long> failures{0};
    std::atomic<bool> go{false};
    {
        std::vector<std::unique_ptr<ScopedThread>> threads;
        for (int i = 0; i < kThreads; ++i) {
            threads.emplace_back(new ScopedThread{[&] {
                                                      while (!go.load()) {
                                                          std::this_thread::yield();
                                                      }
                                                      for (int r = 0; r < kRounds; ++r) {
                                                          auto e = enter(*registry, token.value());
                                                          if (!e.has_value()) {
                                                              ++failures;
                                                              continue;
                                                          }
                                                          if (!registry->leaveAccess(token.value()).has_value()) {
                                                              ++failures;
                                                          }
                                                      }
                                                  },
                                                  [&] { go = true; }});
        }
        go = true;
    }
    EXPECT_EQ(failures.load(), 0);
    EXPECT_EQ(TA::inflight(*registry, token.value()), 0u);
#if LHAL_TEST_GATE_STEPS
    EXPECT_EQ(steps->unlocked_count_changes.load(), 0) << "a count changed without the short lock";
#endif
    ASSERT_TRUE(registry->close(token.value()).has_value());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
