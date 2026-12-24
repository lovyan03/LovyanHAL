// SPDX-License-Identifier: MIT
// Native gtest for the fixed C-ABI contract (<lhal_if/v2/bus/i2c.{h,hpp}>),
// brand namespace re-exports, pre-START plan validation, close retry token
// preservation, and pure-C direct usage.

#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include <lhal_if/v2/bus/i2c.hpp>

#include <chrono>
#include <cstdint>
#include <thread>
#include <type_traits>

extern "C" int lhal_if_v2_c11_smoke(int16_t pin_scl, int16_t pin_sda, lhal_if_v2_status_t* out_transfer_status);

namespace {

namespace lhal_ns = lhal::v2;
using lhal::v2::error::error_t;

// Verify 1:1 wire parity between lhal_if/v2/common.h and HAL v2 error_t.
static_assert(LHAL_IF_V2_ASYNC_RUNNING == static_cast<int8_t>(error_t::ASYNC_RUNNING));
static_assert(LHAL_IF_V2_OK == static_cast<int8_t>(error_t::OK));
static_assert(LHAL_IF_V2_UNKNOWN_ERROR == static_cast<int8_t>(error_t::UNKNOWN_ERROR));
static_assert(LHAL_IF_V2_TIMEOUT_ERROR == static_cast<int8_t>(error_t::TIMEOUT_ERROR));
static_assert(LHAL_IF_V2_INVALID_ARGUMENT == static_cast<int8_t>(error_t::INVALID_ARGUMENT));
static_assert(LHAL_IF_V2_NOT_IMPLEMENTED == static_cast<int8_t>(error_t::NOT_IMPLEMENTED));
static_assert(LHAL_IF_V2_I2C_BUS_ERROR == static_cast<int8_t>(error_t::I2C_BUS_ERROR));
static_assert(LHAL_IF_V2_I2C_NO_ACK == static_cast<int8_t>(error_t::I2C_NO_ACK));
static_assert(LHAL_IF_V2_BUSY == static_cast<int8_t>(error_t::BUSY));
static_assert(LHAL_IF_V2_IO_ERROR == static_cast<int8_t>(error_t::IO_ERROR));
static_assert(LHAL_IF_V2_CLOSED == static_cast<int8_t>(error_t::CLOSED));
static_assert(LHAL_IF_V2_OUT_OF_RESOURCE == static_cast<int8_t>(error_t::OUT_OF_RESOURCE));
static_assert(LHAL_IF_V2_BUFFER_OVERFLOW == static_cast<int8_t>(error_t::BUFFER_OVERFLOW));
static_assert(LHAL_IF_V2_BUFFER_UNDERFLOW == static_cast<int8_t>(error_t::BUFFER_UNDERFLOW));
static_assert(LHAL_IF_V2_END_OF_STREAM == static_cast<int8_t>(error_t::END_OF_STREAM));
static_assert(LHAL_IF_V2_CHECKSUM_ERROR == static_cast<int8_t>(error_t::CHECKSUM_ERROR));
static_assert(LHAL_IF_V2_PROTOCOL_ERROR == static_cast<int8_t>(error_t::PROTOCOL_ERROR));
static_assert(LHAL_IF_V2_DISCONNECTED == static_cast<int8_t>(error_t::DISCONNECTED));
static_assert(LHAL_IF_V2_REMOTE_FAULT == static_cast<int8_t>(error_t::REMOTE_FAULT));
static_assert(LHAL_IF_V2_UNSUPPORTED == static_cast<int8_t>(error_t::UNSUPPORTED));
static_assert(LHAL_IF_V2_DEVICE_MISMATCH == static_cast<int8_t>(error_t::DEVICE_MISMATCH));
static_assert(LHAL_IF_V2_INVALID_STATE == static_cast<int8_t>(error_t::INVALID_STATE));
static_assert(LHAL_IF_V2_NOT_CONNECTED == static_cast<int8_t>(error_t::NOT_CONNECTED));
static_assert(LHAL_IF_V2_WOULD_BLOCK == static_cast<int8_t>(error_t::WOULD_BLOCK));

// Verify brand namespace re-exports are exact same C++ types.
static_assert(std::is_same_v<lhal::v2::i2c::I2cHandle, lhal_if::v2::I2cHandle>);
static_assert(std::is_same_v<lhal::v2::i2c::I2cDevice, lhal_if::v2::I2cDevice>);
static_assert(std::is_trivially_copyable_v<lhal_if::v2::I2cHandle>);
static_assert(std::is_trivially_copyable_v<lhal_if_v2_i2c_handle_t>);

class LhalIfI2cTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        ASSERT_TRUE(lhal::v2::Lovyan_Hal.begin().has_value());
    }
};

TEST_F(LhalIfI2cTest, ImplicitBusHandleConversionAndGenerationCheck)
{
    auto bus1 = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus1.has_value());

    // Zero-boilerplate handoff via implicit conversion to lhal_if::v2::I2cHandle.
    lhal_if::v2::I2cDevice dev;
    EXPECT_EQ(dev.begin(bus1.value(), 0x44, 400000u), LHAL_IF_V2_OK);
    EXPECT_TRUE(dev.isBound());

    uint8_t rx[2] = {};
    auto st1      = dev.readRegister(0xFD, rx, sizeof(rx));
    EXPECT_NE(st1, LHAL_IF_V2_CLOSED);
    EXPECT_NE(st1, LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_NE(st1, LHAL_IF_V2_UNSUPPORTED);

    uint8_t tx[2] = {0xAA, 0x55};
    auto st_w     = dev.writeRegister(0x10, tx, sizeof(tx));
    EXPECT_NE(st_w, LHAL_IF_V2_CLOSED);
    EXPECT_NE(st_w, LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_NE(st_w, LHAL_IF_V2_UNSUPPORTED);

    // Close invalidates the copied value handle immediately.
    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus1.value()).has_value());
    EXPECT_EQ(dev.readRegister(0xFD, rx, sizeof(rx)), LHAL_IF_V2_CLOSED);

    // Re-acquire same wiring bumps generation; old handle stays CLOSED, new one works.
    auto bus2 = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus2.has_value());
    EXPECT_EQ(dev.readRegister(0xFD, rx, sizeof(rx)), LHAL_IF_V2_CLOSED);

    EXPECT_EQ(dev.begin(bus2.value(), 0x44, 400000u), LHAL_IF_V2_OK);
    auto st2 = dev.readRegister(0xFD, rx, sizeof(rx));
    EXPECT_NE(st2, LHAL_IF_V2_CLOSED);
    EXPECT_NE(st2, LHAL_IF_V2_INVALID_ARGUMENT);

    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus2.value()).has_value());
}

TEST_F(LhalIfI2cTest, PreStartValidationRejectsMalformedAndUnsupportedChains)
{
    auto bus = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus.has_value());
    lhal_if::v2::I2cHandle h = bus.value();

    lhal_if_v2_i2c_target_t tgt{0x44, 0, 0, 400000u, 0};
    uint8_t buf[10] = {};

    // Empty sequence -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_msg_t one{buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE};
    EXPECT_EQ(h.transfer(tgt, &one, 0u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Out-of-range 7-bit address -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_target_t bad_addr7{0x80, 0, 0, 400000u, 0};
    EXPECT_EQ(h.transfer(bad_addr7, &one, 1u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Out-of-range 10-bit address -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_target_t bad_addr10{0x400, 1, 0, 400000u, 0};
    EXPECT_EQ(h.transfer(bad_addr10, &one, 1u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Leading NO_START -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_msg_t lead_ns{buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_START};
    EXPECT_EQ(h.transfer(tgt, &lead_ns, 1u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Trailing NO_STOP -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_msg_t trail_ns{buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP};
    EXPECT_EQ(h.transfer(tgt, &trail_ns, 1u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Mismatched direction with NO_START -> INVALID_ARGUMENT.
    lhal_if_v2_i2c_msg_t mismatch[2] = {
        {buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {buf, 1, LHAL_IF_V2_I2C_FLAG_READ | LHAL_IF_V2_I2C_FLAG_NO_START},
    };
    EXPECT_EQ(h.transfer(tgt, mismatch, 2u), LHAL_IF_V2_INVALID_ARGUMENT);

    // Valid 9-byte continuation WRITE (> 8B prefix cap) -> UNSUPPORTED before START.
    lhal_if_v2_i2c_msg_t long_cont[2] = {
        {buf, 9, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_START},
    };
    EXPECT_EQ(h.transfer(tgt, long_cont, 2u), LHAL_IF_V2_UNSUPPORTED);

    // Valid READ(NO_STOP) + WRITE -> UNSUPPORTED before START.
    lhal_if_v2_i2c_msg_t read_rep[2] = {
        {buf, 1, LHAL_IF_V2_I2C_FLAG_READ | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE},
    };
    EXPECT_EQ(h.transfer(tgt, read_rep, 2u), LHAL_IF_V2_UNSUPPORTED);

    // Single zero-length WRITE -> address probe (not INVALID_ARGUMENT / UNSUPPORTED).
    lhal_if_v2_i2c_msg_t probe_msg{nullptr, 0, LHAL_IF_V2_I2C_FLAG_WRITE};
    auto probe_st = h.transfer(tgt, &probe_msg, 1u);
    EXPECT_NE(probe_st, LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_NE(probe_st, LHAL_IF_V2_UNSUPPORTED);
    EXPECT_NE(probe_st, LHAL_IF_V2_CLOSED);

    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus.value()).has_value());
}

TEST_F(LhalIfI2cTest, ZeroLengthReadAndEmptyDirectionChangeAreUnsupported)
{
    auto bus = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus.has_value());
    lhal_if::v2::I2cHandle h = bus.value();

    lhal_if_v2_i2c_target_t tgt{0x44, 0, 0, 400000u, 0};
    uint8_t buf[4] = {};

    // Single zero-length READ -> UNSUPPORTED before START.
    lhal_if_v2_i2c_msg_t zero_read{buf, 0, LHAL_IF_V2_I2C_FLAG_READ};
    EXPECT_EQ(h.transfer(tgt, &zero_read, 1u), LHAL_IF_V2_UNSUPPORTED);

    // WRITE(NO_STOP, 0B) + READ -> UNSUPPORTED (empty write side).
    lhal_if_v2_i2c_msg_t empty_write_side[2] = {
        {buf, 0, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {buf, 1, LHAL_IF_V2_I2C_FLAG_READ},
    };
    EXPECT_EQ(h.transfer(tgt, empty_write_side, 2u), LHAL_IF_V2_UNSUPPORTED);

    // WRITE(NO_STOP) + READ(0B) -> UNSUPPORTED (empty read side).
    lhal_if_v2_i2c_msg_t empty_read_side[2] = {
        {buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {buf, 0, LHAL_IF_V2_I2C_FLAG_READ},
    };
    EXPECT_EQ(h.transfer(tgt, empty_read_side, 2u), LHAL_IF_V2_UNSUPPORTED);

    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus.value()).has_value());
}

TEST_F(LhalIfI2cTest, ClosePreservesTokenOnBusyAndAllowsRetry)
{
    lhal_if_v2_i2c_bus_config_t cfg{22, 21, 0u};
    lhal_if_v2_i2c_handle_t h{nullptr, nullptr, 0u};
    ASSERT_EQ(lhal_if_v2_i2c_acquire(&cfg, &h), LHAL_IF_V2_OK);
    ASSERT_NE(h.token, 0u);

    // Hold an active Access via C++ MasterAccessor so close() must fail with BUSY.
    auto cpp_bus = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(cpp_bus.has_value());
    lhal::v2::i2c::MasterAccessor holder{cpp_bus.value(), lhal::v2::i2c::MasterAccessConfig{}.setAddress(0x44)};
    ASSERT_TRUE(holder.beginAccess().has_value());

    const uint64_t saved_token = h.token;
    EXPECT_EQ(lhal_if_v2_i2c_close(&h), LHAL_IF_V2_BUSY);
    EXPECT_EQ(h.token, saved_token);  // Must NOT be cleared on retryable failure.

    ASSERT_TRUE(holder.endAccess().has_value());

    // Retry close() now succeeds and clears token.
    EXPECT_EQ(lhal_if_v2_i2c_close(&h), LHAL_IF_V2_OK);
    EXPECT_EQ(h.token, 0u);
    EXPECT_EQ(lhal_if_v2_i2c_close(&h), LHAL_IF_V2_CLOSED);
}

TEST_F(LhalIfI2cTest, LockWaitZeroIsSingleTryLockAttempt)
{
    auto bus = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus.has_value()) << lhal::v2::error::toString(bus.error());
    lhal_if::v2::I2cHandle h = bus.value();

    lhal_if_v2_i2c_target_t tgt{0x44, 0, 0, 400000u, 0u};
    uint8_t buf[1] = {};
    lhal_if_v2_i2c_msg_t msg{buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE};

    // Free bus: the single attempt takes the lock.
    EXPECT_NE(h.transfer(tgt, &msg, 1u), LHAL_IF_V2_TIMEOUT_ERROR);

    // Held bus: lock_wait_us == 0 must give up at once instead of falling
    // back to the provider default (wait indefinitely). A regression hangs
    // here and is reported by the gtest watchdog.
    lhal::v2::i2c::MasterAccessor holder{bus.value(), lhal::v2::i2c::MasterAccessConfig{}.setAddress(0x45)};
    auto held = holder.beginAccess(lhal::v2::bus::WaitFor::us(0));
    ASSERT_TRUE(held.has_value()) << lhal::v2::error::toString(held.error());
    lhal_if_v2_status_t contended = LHAL_IF_V2_OK;
    std::thread worker{[&] { contended = h.transfer(tgt, &msg, 1u); }};
    worker.join();
    EXPECT_EQ(contended, LHAL_IF_V2_TIMEOUT_ERROR);

    auto ended = holder.endAccess();
    ASSERT_TRUE(ended.has_value()) << lhal::v2::error::toString(ended.error());
    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus.value()).has_value());
}

TEST_F(LhalIfI2cTest, LockWaitUint32MaxWaitsUntilBusIsReleased)
{
    auto bus = lhal::v2::Lovyan_Hal.I2C.acquire(lhal::v2::i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(bus.has_value()) << lhal::v2::error::toString(bus.error());
    lhal_if::v2::I2cHandle h = bus.value();

    lhal_if_v2_i2c_target_t tgt{0x44, 0, 0, 400000u, UINT32_MAX};
    uint8_t buf[1] = {};
    lhal_if_v2_i2c_msg_t msg{buf, 1, LHAL_IF_V2_I2C_FLAG_WRITE};

    lhal::v2::i2c::MasterAccessor holder{bus.value(), lhal::v2::i2c::MasterAccessConfig{}.setAddress(0x45)};
    auto held = holder.beginAccess(lhal::v2::bus::WaitFor::us(0));
    ASSERT_TRUE(held.has_value()) << lhal::v2::error::toString(held.error());

    // The waiter outlives the hold; only a longer hold makes this assert easier.
    lhal_if_v2_status_t waited = LHAL_IF_V2_TIMEOUT_ERROR;
    std::thread worker{[&] { waited = h.transfer(tgt, &msg, 1u); }};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto ended = holder.endAccess();
    worker.join();
    ASSERT_TRUE(ended.has_value()) << lhal::v2::error::toString(ended.error());
    EXPECT_NE(waited, LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_NE(waited, LHAL_IF_V2_BUSY);

    // The C++ wrapper binds with the indefinite wait unless told otherwise.
    lhal_if::v2::I2cDevice dev;
    ASSERT_EQ(dev.begin(bus.value(), 0x44, 400000u), LHAL_IF_V2_OK);
    auto held_again = holder.beginAccess(lhal::v2::bus::WaitFor::us(0));
    ASSERT_TRUE(held_again.has_value()) << lhal::v2::error::toString(held_again.error());
    lhal_if_v2_status_t dev_waited = LHAL_IF_V2_TIMEOUT_ERROR;
    std::thread dev_worker{[&] { dev_waited = dev.write(buf, sizeof(buf)); }};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto ended_again = holder.endAccess();
    dev_worker.join();
    ASSERT_TRUE(ended_again.has_value()) << lhal::v2::error::toString(ended_again.error());
    EXPECT_NE(dev_waited, LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_NE(dev_waited, LHAL_IF_V2_BUSY);

    ASSERT_TRUE(lhal::v2::Lovyan_Hal.I2C.close(bus.value()).has_value());
}

TEST_F(LhalIfI2cTest, PureC11ClientSmoke)
{
    lhal_if_v2_status_t transfer_st = LHAL_IF_V2_OK;
    EXPECT_EQ(lhal_if_v2_c11_smoke(22, 21, &transfer_st), 0);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
