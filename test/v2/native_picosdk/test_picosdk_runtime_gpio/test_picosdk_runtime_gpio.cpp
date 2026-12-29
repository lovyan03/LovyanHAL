// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "support/gtest_watchdog.hpp"
#include "LovyanHAL_v2.hpp"

namespace {

namespace rt   = lhal::v2::runtime;
namespace gpio = lhal::v2::gpio;
using Error    = lhal::v2::error::error_t;

static_assert(LHAL_FRAMEWORK_HAS_PICOSDK == 1, "native_picosdk env must detect picosdk");
static_assert(LHAL_FRAMEWORK_HAS_POSIX == 0, "native_picosdk env must disable posix");
static_assert(LHAL_FRAMEWORK_HAS_BSD_SOCKET == 0, "native_picosdk env must disable bsd socket");
static_assert(LHAL_CONFIG_BUS_REGISTRY_CAPACITY == 16, "picosdk must use MCU bus registry capacity (16)");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK, "picosdk must win RUNTIME");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "picosdk must win RUNTIME_MUTEX");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK,
              "picosdk must win RUNTIME_EVENT");
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB,
              "picosdk must not offer RUNTIME_TASK");
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK, "picosdk must win GPIO");

}  // namespace

TEST(PicoSdkRuntimeTime, ClockAndDelayWrapAndAdvance)
{
    lhal_fake_pico::resetTime();
    EXPECT_EQ(rt::millis(), 0u);
    EXPECT_EQ(rt::micros(), 0u);

    rt::delayUs(250u);
    EXPECT_EQ(rt::micros(), 250u);
    EXPECT_EQ(rt::millis(), 0u);

    rt::delayMs(12u);
    EXPECT_EQ(rt::micros(), 12250u);
    EXPECT_EQ(rt::millis(), 12u);

    rt::yield();
}

TEST(PicoSdkRuntimeTaskId, DistinctPerCoreAndPerTaskOwner)
{
    lhal_fake_pico::clearOwnerIdOverride();
    lhal_fake_pico::setCoreNum(0u);
    void* id0a = rt::currentTaskId();
    void* id0b = rt::currentTaskId();
    ASSERT_NE(id0a, nullptr);
    EXPECT_EQ(id0a, id0b);

    lhal_fake_pico::setCoreNum(1u);
    void* id1a = rt::currentTaskId();
    void* id1b = rt::currentTaskId();
    ASSERT_NE(id1a, nullptr);
    EXPECT_EQ(id1a, id1b);
    EXPECT_NE(id0a, id1a);

    // Distinct task owners on the same core also produce distinct non-null ids.
    lhal_fake_pico::setCoreNum(0u);
    lhal_fake_pico::setOwnerIdOverride(0x1001);
    void* task_a = rt::currentTaskId();
    lhal_fake_pico::setOwnerIdOverride(0x1002);
    void* task_b = rt::currentTaskId();
    ASSERT_NE(task_a, nullptr);
    ASSERT_NE(task_b, nullptr);
    EXPECT_NE(task_a, task_b);

    lhal_fake_pico::clearOwnerIdOverride();
}

TEST(PicoSdkMutex, ContentionTimeoutWrongCoreAndSameCoreDifferentTaskUnlock)
{
    lhal_fake_pico::clearOwnerIdOverride();
    lhal_fake_pico::setCoreNum(0u);
    rt::Mutex mtx;

    // Unlocking an unowned mutex returns INVALID_STATE.
    auto unowned = mtx.unlock();
    ASSERT_FALSE(unowned.has_value());
    EXPECT_EQ(unowned.error(), Error::INVALID_STATE);

    // Core 0 acquires immediately.
    auto locked = mtx.lock(0u);
    ASSERT_TRUE(locked.has_value()) << lhal::v2::error::toString(locked.error());

    // Core 1 contends with try-lock (0 ms) and finite timeout.
    std::atomic<Error> try_err{Error::OK};
    std::atomic<Error> timeout_err{Error::OK};
    std::atomic<Error> wrong_unlock_err{Error::OK};
    std::thread core1([&]() {
        lhal_fake_pico::clearOwnerIdOverride();
        lhal_fake_pico::setCoreNum(1u);
        auto r0 = mtx.lock(0u);
        if (!r0.has_value()) try_err.store(r0.error());

        auto r1 = mtx.lock(15u);
        if (!r1.has_value()) timeout_err.store(r1.error());

        auto u = mtx.unlock();
        if (!u.has_value()) wrong_unlock_err.store(u.error());
    });
    core1.join();

    EXPECT_EQ(try_err.load(), Error::TIMEOUT_ERROR);
    EXPECT_EQ(timeout_err.load(), Error::TIMEOUT_ERROR);
    EXPECT_EQ(wrong_unlock_err.load(), Error::INVALID_STATE);

    // Core 1 blocks until Core 0 releases.
    std::atomic<bool> core1_acquired{false};
    std::thread core1_waiter([&]() {
        lhal_fake_pico::clearOwnerIdOverride();
        lhal_fake_pico::setCoreNum(1u);
        auto r = mtx.lock(500u);
        if (r.has_value()) {
            core1_acquired.store(true);
            (void)mtx.unlock();
        }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_FALSE(core1_acquired.load());

    auto unlocked = mtx.unlock();
    ASSERT_TRUE(unlocked.has_value()) << lhal::v2::error::toString(unlocked.error());
    core1_waiter.join();
    EXPECT_TRUE(core1_acquired.load());

    // Same core, different task owner: task B cannot unlock or steal task A's lock.
    lhal_fake_pico::setCoreNum(0u);
    lhal_fake_pico::setOwnerIdOverride(0x2001);
    auto task_a_lock = mtx.lock(0u);
    ASSERT_TRUE(task_a_lock.has_value()) << lhal::v2::error::toString(task_a_lock.error());

    lhal_fake_pico::setOwnerIdOverride(0x2002);
    auto task_b_try = mtx.lock(0u);
    ASSERT_FALSE(task_b_try.has_value());
    EXPECT_EQ(task_b_try.error(), Error::TIMEOUT_ERROR);

    auto task_b_unlock = mtx.unlock();
    ASSERT_FALSE(task_b_unlock.has_value());
    EXPECT_EQ(task_b_unlock.error(), Error::INVALID_STATE);

    lhal_fake_pico::setOwnerIdOverride(0x2001);
    auto task_a_unlock = mtx.unlock();
    ASSERT_TRUE(task_a_unlock.has_value()) << lhal::v2::error::toString(task_a_unlock.error());
    lhal_fake_pico::clearOwnerIdOverride();

    // Forever wait succeeds once uncontended.
    auto forever = mtx.lock(lhal::v2::types::TIMEOUT_FOREVER);
    ASSERT_TRUE(forever.has_value()) << lhal::v2::error::toString(forever.error());
    ASSERT_TRUE(mtx.unlock().has_value());
}

TEST(PicoSdkEvent, LatchMergeTimeoutAndCrossCoreVisibility)
{
    rt::Event ev;

    // Empty event times out on 0 ms and finite waits.
    auto empty0 = ev.wait(0u);
    ASSERT_FALSE(empty0.has_value());
    EXPECT_EQ(empty0.error(), Error::TIMEOUT_ERROR);

    auto empty_finite = ev.wait(10u);
    ASSERT_FALSE(empty_finite.has_value());
    EXPECT_EQ(empty_finite.error(), Error::TIMEOUT_ERROR);

    // Notify before wait is latched, and repeated notifies merge into one.
    ev.notify();
    ev.notify();
    ev.notify();

    auto first = ev.wait(0u);
    ASSERT_TRUE(first.has_value()) << lhal::v2::error::toString(first.error());
    auto second = ev.wait(0u);
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), Error::TIMEOUT_ERROR);

    // Cross-core notify wakes a waiter and makes preceding writes visible.
    int payload = 0;
    std::thread notifier([&]() {
        lhal_fake_pico::setCoreNum(1u);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        payload = 0x1234;
        ev.notify();
    });

    auto woken = ev.wait(500u);
    notifier.join();
    ASSERT_TRUE(woken.has_value()) << lhal::v2::error::toString(woken.error());
    EXPECT_EQ(payload, 0x1234);

    // TIMEOUT_FOREVER also wakes on notify.
    std::thread forever_notifier([&]() {
        lhal_fake_pico::setCoreNum(1u);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        payload = 0x5678;
        ev.notify();
    });
    auto woken_forever = ev.wait(lhal::v2::types::TIMEOUT_FOREVER);
    forever_notifier.join();
    ASSERT_TRUE(woken_forever.has_value()) << lhal::v2::error::toString(woken_forever.error());
    EXPECT_EQ(payload, 0x5678);
}

TEST(PicoSdkGpio, RangePullsLatchPreservationAndOpenDrain)
{
    lhal_fake_pico::resetGpio();
    const auto* mcu_gpio = gpio::getGPIO_picosdk();
    ASSERT_NE(mcu_gpio, nullptr);
    EXPECT_EQ(mcu_gpio->getPinCount(), NUM_BANK0_GPIOS);
    EXPECT_EQ(mcu_gpio->getPortCount(), 1u);

    auto* port = mcu_gpio->portForPin(5u);
    ASSERT_NE(port, nullptr);
    auto pin = port->getPin(5u);
    ASSERT_TRUE(pin.isValid());

    // Push-pull output mode attaches SIO and drives the latch; pad input is separate.
    auto r = pin.setMode(lhal::v2::types::gpio_mode_t::Output);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(lhal_fake_pico::fakeGpioPins()[5].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].dir_out);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].pull_up);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].pull_down);

    pin.write(true);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].out_level);
    // Pad input is separate from the output latch in the fake.
    lhal_fake_pico::fakeGpioPins()[5].in_level = false;
    EXPECT_FALSE(pin.read());
    lhal_fake_pico::fakeGpioPins()[5].in_level = true;
    EXPECT_TRUE(pin.read());

    // Re-configuring Output while High preserves the output latch without glitching Low.
    r = pin.setMode(lhal::v2::types::gpio_mode_t::Output);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].dir_out);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].out_level);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].saw_low_while_out);

    // Pad settings left by earlier SDK code do not survive a mode change, and
    // a forced output is released before the latch goes low.
    lhal_fake_pico::fakeGpioPins()[5].input_enabled = false;
    lhal_fake_pico::fakeGpioPins()[5].oe_forced     = true;

    // Transitioning from High Output to OutputOpenDrain releases to input before clearing latch.
    r = pin.setMode(lhal::v2::types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].dir_out);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].out_level);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].saw_low_while_out);

    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].input_enabled);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].oe_forced);

    // Input pull-up and pull-down.
    r = pin.setMode(lhal::v2::types::gpio_mode_t::InputPullup);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].dir_out);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].pull_up);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].pull_down);

    r = pin.setMode(lhal::v2::types::gpio_mode_t::InputPulldown);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].dir_out);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].pull_up);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].pull_down);

    // Simultaneous pull-up and pull-down is rejected.
    const auto both_pulls = static_cast<lhal::v2::types::gpio_mode_t>(lhal::v2::types::gpio_mode_bits::pull_up |
                                                                      lhal::v2::types::gpio_mode_bits::pull_down);
    auto bad_pull         = pin.setMode(both_pulls);
    ASSERT_FALSE(bad_pull.has_value());
    EXPECT_EQ(bad_pull.error(), Error::UNSUPPORTED);

    // Open-drain emulation on a fresh pin: starts released (input), low drives
    // output low without a high glitch, high releases back to input.
    auto od_pin = port->getPin(6u);
    r           = od_pin.setMode(lhal::v2::types::gpio_mode_t::OutputOpenDrain);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(lhal_fake_pico::fakeGpioPins()[6].func, GPIO_FUNC_SIO);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[6].dir_out);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[6].out_level);

    od_pin.write(false);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[6].dir_out);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[6].out_level);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[6].saw_high_glitch);

    od_pin.write(true);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[6].dir_out);
    lhal_fake_pico::fakeGpioPins()[6].in_level = true;
    EXPECT_TRUE(od_pin.read());

    // Switching back from open-drain to push-pull restores normal output drive.
    r = od_pin.setMode(lhal::v2::types::gpio_mode_t::Output);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    od_pin.write(true);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[6].dir_out);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[6].out_level);

    // Direct encoded boundary check for out-of-range pins.
    struct ExposedPort : public gpio::Port_picosdk {
        using gpio::Port_picosdk::_readPinEncoded;
        using gpio::Port_picosdk::_setPinModeEncoded;
        using gpio::Port_picosdk::_writePinEncoded;
    };
    ExposedPort raw_port;
    auto oob = raw_port._setPinModeEncoded(NUM_BANK0_GPIOS, lhal::v2::types::gpio_mode_t::Output);
    ASSERT_FALSE(oob.has_value());
    EXPECT_EQ(oob.error(), Error::INVALID_ARGUMENT);
    raw_port._writePinEncoded(NUM_BANK0_GPIOS, true);
    EXPECT_FALSE(raw_port._readPinEncoded(NUM_BANK0_GPIOS));
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
