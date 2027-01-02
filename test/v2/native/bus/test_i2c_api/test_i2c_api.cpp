// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
// Native gtest for the non-nested I2C access lifecycle and per-I/O status.

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL.hpp>
#include "lhal/v2/variants/frameworks/arduino/detail/begin_result.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/master_stall_limit.hpp"

#include <cstdint>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <new>
#include <type_traits>

namespace {
std::atomic<bool> g_track_allocations{false};
std::atomic<size_t> g_allocation_count{0};
}  // namespace

void* operator new(std::size_t size)
{
    if (g_track_allocations.load(std::memory_order_relaxed)) {
        g_allocation_count.fetch_add(1, std::memory_order_relaxed);
    }
    if (void* ptr = std::malloc(size)) {
        return ptr;
    }
    throw std::bad_alloc{};
}

void operator delete(void* ptr) noexcept
{
    std::free(ptr);
}

void operator delete(void* ptr, std::size_t) noexcept
{
    std::free(ptr);
}

void* operator new[](std::size_t size)
{
    return ::operator new(size);
}

void operator delete[](void* ptr) noexcept
{
    ::operator delete(ptr);
}

void operator delete[](void* ptr, std::size_t) noexcept
{
    ::operator delete(ptr);
}

namespace {

TEST(ArduinoI2CBeginResult, VoidReturnHasNoFailureSignal)
{
    bool called = false;
    EXPECT_TRUE(lhal::v2::variants::frameworks::arduino::detail::invokeBegin([&] { called = true; }));
    EXPECT_TRUE(called);
}

TEST(ArduinoI2CBeginResult, BoolReturnPropagatesSuccessAndFailure)
{
    EXPECT_TRUE(lhal::v2::variants::frameworks::arduino::detail::invokeBegin([] { return true; }));
    EXPECT_FALSE(lhal::v2::variants::frameworks::arduino::detail::invokeBegin([] { return false; }));
}

namespace bus   = lhal::v2::bus;
namespace data  = lhal::v2::data;
namespace error = lhal::v2::error;
namespace i2c   = lhal::v2::i2c;
namespace types = lhal::v2::types;
using lhal::v2::result_t;

class FakeI2cBus : public i2c::IBus {
public:
    result_t<void> lockFor(bus::IAccessor& owner)
    {
        return acquireAccessLock(owner, 0);
    }
    result_t<void> unlockFor(bus::IAccessor& owner)
    {
        return releaseAccessLock(owner);
    }

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return bus::CloseOutcome::success();
    }

    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t, data::Sink* dst,
                                   size_t) override
    {
        auto result = [&]() -> result_t<void> {
            if (fail_transfer) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            context.runtime.ending = bus::EndState::Released;
            ++transfer_calls;
            if (register_io) {
                (dst ? read_desc : write_desc) = desc;
                if (dst) {
                    auto buffer = dst->reserve(1);
                    if (!buffer.has_value()) return lhal::v2::make_unexpected(buffer.error());
                    buffer->data[0] = 0xA5;
                    totals          = {0, 1};
                    return dst->commit(1);
                }
                if (fail_write) return lhal::v2::make_unexpected(error::error_t::I2C_NO_ACK);
                auto buffer = src->peek(1);
                if (!buffer.has_value()) return lhal::v2::make_unexpected(buffer.error());
                written_byte = buffer->data[0];
                totals       = {1, 0};
                return src->advance(1);
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<bus::TransferTotals> {
            if (fail_wait) {
                return lhal::v2::make_unexpected(error::error_t::I2C_NO_ACK);
            }
            return totals;
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }
    bool transferBusyBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return busy;
    }
    result_t<void> beginOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        ++begin_calls;
        observed_generation = context.runtime.generation;
        if (fail_begin) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        return {};
    }
    result_t<void> endOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<void> {
            ++end_calls;
            if (fail_end) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return {};
        }();
        context.runtime.ending       = result.has_value() ? bus::EndState::Released : bus::EndState::Stuck;
        context.runtime.ending_error = result.has_value() ? error::error_t::OK : result.error();
        return result;
    }

public:
    i2c::TransferDesc read_desc{}, write_desc{};
    bool register_io             = false;
    bool fail_write              = false;
    uint8_t written_byte         = 0;
    bool fail_transfer           = false;
    bool fail_wait               = false;
    bool fail_begin              = false;
    bool fail_end                = false;
    bool busy                    = false;
    size_t transfer_calls        = 0;
    size_t begin_calls           = 0;
    size_t end_calls             = 0;
    uint32_t observed_generation = 0;
    bus::TransferTotals totals{1, 2};
};

class InspectableI2cAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;

    bus::OperationContext<i2c::MasterAccessConfig>& context()
    {
        return _context;
    }
};

using I2cContext = bus::OperationContext<i2c::MasterAccessConfig>;
static_assert(!std::is_default_constructible_v<I2cContext>);
static_assert(!std::is_constructible_v<I2cContext, const i2c::MasterAccessConfig&>);
static_assert(!std::is_copy_constructible_v<I2cContext>);
static_assert(!std::is_copy_assignable_v<I2cContext>);
static_assert(!std::is_move_constructible_v<I2cContext>);
static_assert(!std::is_move_assignable_v<I2cContext>);
static_assert(sizeof(I2cContext) <= sizeof(i2c::MasterAccessConfig) + sizeof(bus::OperationRuntime) +
                                        3 * sizeof(void*) + 2 * sizeof(uint32_t));

TEST(I2CCheckedFacade, RejectsInactiveEndedWrongBusAndWrongAccessorContexts)
{
    FakeI2cBus first_bus;
    FakeI2cBus second_bus;
    InspectableI2cAccessor first{first_bus, i2c::MasterAccessConfig{}};
    InspectableI2cAccessor second{first_bus, i2c::MasterAccessConfig{}};

    auto inactive = first_bus.transfer(first.context(), i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(inactive.has_value());
    EXPECT_EQ(inactive.error(), error::error_t::INVALID_STATE);

    // A Context permanently belongs to its constructing Accessor. Even with
    // a current epoch, it cannot register while another Accessor owns the lock.
    first.context().runtime.begin(0, bus::WaitFor::us(0), bus::OperationMode::TxRx);
    ASSERT_TRUE(first_bus.lockFor(second).has_value());
    auto wrong_accessor = first_bus.beginOperation(first.context());
    ASSERT_FALSE(wrong_accessor.has_value());
    EXPECT_EQ(wrong_accessor.error(), error::error_t::INVALID_STATE);
    ASSERT_TRUE(first_bus.unlockFor(second).has_value());

    ASSERT_TRUE(first.beginAccess().has_value());
    auto wrong_bus = second_bus.transfer(first.context(), i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(wrong_bus.has_value());
    EXPECT_EQ(wrong_bus.error(), error::error_t::INVALID_STATE);
    ASSERT_TRUE(first.endAccess().has_value());

    auto ended = first_bus.transfer(first.context(), i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), error::error_t::INVALID_STATE);
}

TEST(I2CCheckedFacade, RejectsOldGenerationAndStillRecoversTheSlotAndLock)
{
    FakeI2cBus bus;
    InspectableI2cAccessor accessor{bus, i2c::MasterAccessConfig{}};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    const auto registered_generation = accessor.context().runtime.generation;
    ++accessor.context().runtime.generation;
    auto stale = bus.transfer(accessor.context(), i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::INVALID_STATE);
    auto ended = accessor.endAccess();
    ASSERT_FALSE(lhal_test_support::resultCompleted(ended));
    EXPECT_EQ(lhal_test_support::resultOperation(ended), error::error_t::INVALID_STATE);
    EXPECT_FALSE(accessor.inAccess());

    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_GT(accessor.context().runtime.generation, registered_generation);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(I2CCheckedFacade, BeginAndEndFailuresDoNotLeaveReusableFalseAuthority)
{
    FakeI2cBus bus;
    InspectableI2cAccessor accessor{bus, i2c::MasterAccessConfig{}};

    bus.fail_begin    = true;
    auto failed_begin = accessor.beginAccess();
    ASSERT_FALSE(failed_begin.has_value());
    EXPECT_EQ(failed_begin.error(), error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.inAccess());

    bus.fail_begin = false;
    ASSERT_TRUE(accessor.beginAccess().has_value());
    bus.fail_end    = true;
    auto failed_end = accessor.endAccess();
    ASSERT_FALSE(lhal_test_support::resultCompleted(failed_end));
    EXPECT_EQ(lhal_test_support::resultError(failed_end), error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.inAccess());

    bus.fail_end = false;
    auto fenced  = accessor.beginAccess();
    ASSERT_FALSE(fenced.has_value());
    EXPECT_EQ(fenced.error(), error::error_t::INVALID_STATE);
}

TEST(I2CMasterAccessor, TransferHotPathDoesNotAllocateOrCopySharedOwner)
{
    auto bus_owner = std::make_shared<FakeI2cBus>();
    i2c::MasterAccessor accessor{bus_owner, i2c::MasterAccessConfig{}};
    const long owner_count = bus_owner.use_count();
    const uint8_t byte[]   = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};
    ASSERT_TRUE(accessor.beginAccess().has_value());

    // Warm any host-runtime one-time initialization before measurement.
    ASSERT_TRUE(accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{}).has_value());
    g_allocation_count.store(0, std::memory_order_relaxed);
    g_track_allocations.store(true, std::memory_order_relaxed);
    bool all_ok = true;
    for (size_t i = 0; i < 32; ++i) {
        all_ok = all_ok && accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{}).has_value();
    }
    g_track_allocations.store(false, std::memory_order_relaxed);

    EXPECT_TRUE(all_ok);
    EXPECT_EQ(g_allocation_count.load(std::memory_order_relaxed), 0u);
    EXPECT_EQ(bus_owner.use_count(), owner_count);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(I2CBusCapabilities, RepeatedSnapshotQueriesDoNotAllocate)
{
    i2c::Bus bus;
    ASSERT_TRUE(
        bus.swapBackend(std::unique_ptr<i2c::IBus>{new FakeI2cBus()}, lhal::v2::bus::WaitForever{}).has_value());
    uint32_t observed = 0;

    // Warm test/runtime infrastructure before observing global operator new.
    (void)bus.capabilities();
    g_allocation_count.store(0, std::memory_order_relaxed);
    g_track_allocations.store(true, std::memory_order_relaxed);
    for (size_t i = 0; i < 1000; ++i) {
        const auto snapshot = bus.capabilities();
        observed ^= snapshot.generation();
        observed ^= snapshot.supports(bus::BusFeature::MasterTransfer) ? 1u : 0u;
    }
    g_track_allocations.store(false, std::memory_order_relaxed);

    EXPECT_EQ(observed, 0u);  // identical values XORed an even number of times
    EXPECT_EQ(g_allocation_count.load(std::memory_order_relaxed), 0u);
}

TEST(I2CMasterAccessor, WaitFailureIsPerIoAndTheSameAccessCanContinue)
{
    FakeI2cBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};

    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_EQ(bus.begin_calls, 1u);
    EXPECT_NE(bus.observed_generation, 0u);
    auto nested = accessor.beginAccess();
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), error::error_t::INVALID_STATE);

    bus.fail_wait = true;
    auto first    = accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(first));
    EXPECT_EQ(lhal_test_support::resultError(first), error::error_t::I2C_NO_ACK);
    EXPECT_EQ(bus.transfer_calls, 1u);
    auto failed_status = accessor.getLastTransferStatus();
    ASSERT_TRUE(failed_status.has_value());
    EXPECT_EQ(failed_status->error, error::error_t::I2C_NO_ACK);
    EXPECT_EQ(failed_status->completion, bus::CompletionLevel::Aborted);

    bus.fail_wait = false;
    auto second   = accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(second));
    EXPECT_EQ(lhal_test_support::resultValuePointer(second)->tx, 1u);
    EXPECT_EQ(lhal_test_support::resultValuePointer(second)->rx, 2u);
    EXPECT_EQ(bus.transfer_calls, 2u);
    auto success_status = accessor.getLastTransferStatus();
    ASSERT_TRUE(success_status.has_value());
    EXPECT_EQ(success_status->completion, bus::CompletionLevel::Complete);
    EXPECT_GT(success_status->transfer_id, failed_status->transfer_id);

    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(bus.end_calls, 1u);
}

TEST(I2CMasterAccessor, PreflightRejectionDoesNotPoisonTheAccess)
{
    FakeI2cBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};

    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};

    ASSERT_TRUE(accessor.beginAccess().has_value());
    bus.fail_transfer = true;
    auto first        = accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_FALSE(lhal_test_support::resultCompleted(first));
    EXPECT_EQ(lhal_test_support::resultError(first), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.transfer_calls, 0u);

    bus.fail_transfer = false;
    auto second       = accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_TRUE(lhal_test_support::resultCompleted(second));
    EXPECT_EQ(bus.transfer_calls, 1u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(I2CMasterAccessor, OutOfRangeAddressIsRejectedBeforeAnyBackend)
{
    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};
    struct Case {
        uint16_t address;
        bool ten_bit;
        bool accepted;
    };
    for (const Case c :
         {Case{0x7F, false, true}, Case{0x80, false, false}, Case{0x3FF, true, true}, Case{0x400, true, false}}) {
        FakeI2cBus bus;
        i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}.setAddress(c.address).setAddressIs10Bit(c.ten_bit)};
        auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        auto transferred = accessor.transfer(i2c::TransferDesc{}, tx, data::DataSpan{});
        EXPECT_EQ(lhal_test_support::resultCompleted(transferred), c.accepted) << c.address;
        if (!c.accepted) {
            EXPECT_EQ(lhal_test_support::resultError(transferred), error::error_t::INVALID_ARGUMENT) << c.address;
        }
        EXPECT_EQ(bus.transfer_calls, c.accepted ? 1u : 0u) << c.address;
        EXPECT_TRUE(accessor.endAccess().has_value());
    }
}

TEST(I2CMasterAccessor, RegisterAddressIsRangeCheckedAsAnUnsignedValue)
{
    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan value{byte, sizeof(byte)};
    {
        FakeI2cBus bus;
        i2c::MasterAccessor wide{bus, i2c::MasterAccessConfig{}.setAddress(0x50).setRegisterAddressBytes(2).setLockWait(
                                          ::lhal::v2::bus::WaitFor::ms(1000))};
        // The upper half of a 2-byte register map stays reachable where `int` is 16 bits wide.
        EXPECT_TRUE(wide.writeRegister(0x8000, value).has_value());
        EXPECT_TRUE(wide.writeRegister(0xFFFF, value).has_value());
        EXPECT_EQ(bus.transfer_calls, 2u);
        auto too_wide = wide.writeRegister(0x10000, value);
        ASSERT_FALSE(too_wide.has_value());
        EXPECT_EQ(too_wide.error(), error::error_t::INVALID_ARGUMENT);
        const int negative_reg = -1;
        auto negative          = wide.readRegister8(static_cast<uint32_t>(negative_reg));
        ASSERT_FALSE(negative.has_value());
        EXPECT_EQ(negative.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(bus.transfer_calls, 2u);
    }
    {
        FakeI2cBus bus;
        i2c::MasterAccessor narrow{
            bus, i2c::MasterAccessConfig{}.setAddress(0x50).setLockWait(::lhal::v2::bus::WaitFor::ms(1000))};
        EXPECT_TRUE(narrow.writeRegister(0xFF, value).has_value());
        auto too_wide = narrow.writeRegister(0x100, value);
        ASSERT_FALSE(too_wide.has_value());
        EXPECT_EQ(too_wide.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(bus.transfer_calls, 1u);
    }
}

TEST(I2CMasterAccessor, ModifyRegisterBorrowsOrOwnsOneAccess)
{
    for (bool borrowed : {false, true}) {
        FakeI2cBus bus;
        bus.register_io = true;
        i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
        if (borrowed) {
            ASSERT_TRUE(accessor.beginAccess().has_value());
        }
        ASSERT_TRUE(accessor.modifyRegister8(0x12, 0x0F, 0x42).has_value());
        for (const auto& desc : {bus.read_desc, bus.write_desc}) {
            EXPECT_EQ(desc.prefix_len, 1u);
            EXPECT_EQ(desc.prefix[0], 0x12u);
        }
        EXPECT_EQ(bus.written_byte, 0xE2);
        EXPECT_EQ(bus.transfer_calls, 2u);
        EXPECT_EQ(bus.begin_calls, 1u);
        EXPECT_EQ(bus.end_calls, borrowed ? 0u : 1u);
        EXPECT_EQ(accessor.inAccess(), borrowed);
        if (borrowed) {
            EXPECT_TRUE(accessor.endAccess().has_value());
        }
    }
}

TEST(I2CMasterAccessor, ModifyRegisterUsesConfiguredAddressWidth)
{
    FakeI2cBus bus;
    bus.register_io = true;
    i2c::MasterAccessor narrow{bus, i2c::MasterAccessConfig{}.setRegisterAddressBytes(1)};
    auto invalid = narrow.modifyRegister8(0x0100u, 0xFF, 0);
    ASSERT_FALSE(invalid.has_value());
    EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.transfer_calls, 0u);
    EXPECT_FALSE(narrow.inAccess());

    i2c::MasterAccessor wide{bus, i2c::MasterAccessConfig{}.setRegisterAddressBytes(2)};
    ASSERT_TRUE(wide.modifyRegister8(0x0123u, 0x0F, 0x42).has_value());
    EXPECT_EQ(bus.transfer_calls, 2u);
    for (const auto& desc : {bus.read_desc, bus.write_desc}) {
        EXPECT_EQ(desc.prefix_len, 2u);
        EXPECT_EQ(desc.prefix[0], 0x01u);
        EXPECT_EQ(desc.prefix[1], 0x23u);
    }
}

TEST(I2CMasterAccessor, ModifyRegisterLeavesBorrowedAccessOpenAfterIoFailure)
{
    for (bool fail_read : {false, true}) {
        FakeI2cBus bus;
        bus.register_io = true;
        bus.fail_wait   = fail_read;
        bus.fail_write  = !fail_read;
        i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
        ASSERT_TRUE(accessor.beginAccess().has_value());
        auto result = accessor.modifyRegister8(0x12, 0x0F, 0x42);
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), error::error_t::I2C_NO_ACK);
        EXPECT_EQ(bus.transfer_calls, fail_read ? 1u : 2u);
        EXPECT_EQ(bus.end_calls, 0u);
        EXPECT_TRUE(accessor.inAccess());
        (void)accessor.endAccess();
    }
}

TEST(I2CMasterAccessor, ModifyRegisterStopsAfterBeginFailure)
{
    FakeI2cBus bus;
    bus.fail_begin = true;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
    auto result = accessor.modifyRegister8(0x12, 0x0F, 0x42);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::IO_ERROR);
    EXPECT_EQ(bus.begin_calls, 1u);
    EXPECT_EQ(bus.transfer_calls, 0u);
    EXPECT_EQ(bus.end_calls, 0u);
}

TEST(I2CMasterAccessor, ModifyRegisterPreservesFirstFailure)
{
    for (unsigned failure : {1u, 2u, 3u}) {
        FakeI2cBus bus;
        bus.register_io = true;
        bus.fail_wait   = failure == 1u;
        bus.fail_write  = failure == 2u;
        bus.fail_end    = true;
        i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
        auto result = accessor.modifyRegister8(0x12, 0x0F, 0x42);
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), failure == 3u ? error::error_t::IO_ERROR : error::error_t::I2C_NO_ACK);
        EXPECT_EQ(bus.transfer_calls, failure == 1u ? 1u : 2u);
        EXPECT_EQ(bus.end_calls, 1u);
        EXPECT_FALSE(accessor.inAccess());
    }
}

TEST(I2CMasterAccessor, InactiveSugarOpensAndClosesOneOperation)
{
    FakeI2cBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
    const uint8_t byte[] = {0x12};

    auto written = accessor.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(written));
    EXPECT_EQ((*lhal_test_support::resultValuePointer(written)), 1u);
    EXPECT_EQ(bus.begin_calls, 1u);
    EXPECT_EQ(bus.end_calls, 1u);
    EXPECT_FALSE(accessor.inAccess());
}

TEST(I2CMasterAccessor, ScopedAccessFinishReportsCleanupAndSugarBorrows)
{
    FakeI2cBus bus;
    i2c::MasterAccessor accessor{bus, i2c::MasterAccessConfig{}};
    const uint8_t byte[] = {0x12};

    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    auto written = accessor.write(data::ConstDataSpan{byte, sizeof(byte)});
    ASSERT_TRUE(lhal_test_support::resultCompleted(written));
    EXPECT_EQ(bus.begin_calls, 1u);
    EXPECT_EQ(bus.end_calls, 0u);
    EXPECT_TRUE(scope.finish().has_value());
    EXPECT_EQ(bus.end_calls, 1u);
    EXPECT_FALSE(scope.has_value());
    auto second_finish = scope.finish();
    ASSERT_FALSE(lhal_test_support::resultCompleted(second_finish));
    EXPECT_EQ(lhal_test_support::resultOperation(second_finish), error::error_t::INVALID_STATE);
}

static_assert(!std::is_default_constructible_v<bus::Wait>);
static_assert(!std::is_constructible_v<bus::Wait, uint32_t>);
static_assert(!std::is_convertible_v<bus::Wait, uint32_t>);
static_assert(std::is_convertible_v<bus::WaitFor, bus::Wait>);
static_assert(std::is_convertible_v<bus::WaitForever, bus::Wait>);
static_assert(std::is_default_constructible_v<i2c::MasterAccessConfig>);
static_assert(!std::is_convertible_v<bus::TransferResult<size_t>, bool>);
static_assert(!std::is_constructible_v<bool, bus::TransferResult<size_t>>);
static_assert(!std::is_convertible_v<bus::TransferResult<void>, bool>);

static_assert(!std::is_constructible_v<bus::ScopedAccess<i2c::MasterAccessor>, i2c::MasterAccessor&, uint32_t>);
static_assert(
    std::is_same_v<decltype(std::declval<bus::ScopedAccess<i2c::MasterAccessor>&>().finish()), result_t<void>>);

template <class Scope, class = void>
struct HasIntegerFinish : std::false_type {};
template <class Scope>
struct HasIntegerFinish<Scope, std::void_t<decltype(std::declval<Scope&>().finish(uint32_t{}))>> : std::true_type {};
template <class Accessor>
constexpr bool typedScopeOnly = !std::is_constructible_v<bus::ScopedAccess<Accessor>, Accessor&, uint32_t> &&
                                !HasIntegerFinish<bus::ScopedAccess<Accessor>>::value;

static_assert(typedScopeOnly<i2c::MasterAccessor>);
static_assert(typedScopeOnly<lhal::v2::spi::MasterAccessor>);
static_assert(typedScopeOnly<lhal::v2::uart::TxAccessor>);
static_assert(typedScopeOnly<lhal::v2::uart::RxAccessor>);
static_assert(typedScopeOnly<lhal::v2::uart::Accessor>);
static_assert(typedScopeOnly<lhal::v2::i2s::TxAccessor>);
static_assert(typedScopeOnly<lhal::v2::i2s::RxAccessor>);
static_assert(typedScopeOnly<lhal::v2::i2s::Accessor>);
static_assert(typedScopeOnly<lhal::v2::pdm::RxAccessor>);
static_assert(!std::is_constructible_v<bus::ScopedAccess<i2c::SlaveAccessor>, i2c::SlaveAccessor&>);
static_assert(!std::is_constructible_v<bus::ScopedAccess<i2c::SlaveRegMapAccessor>, i2c::SlaveRegMapAccessor&>);

template <class T, class = void>
struct HasStage : std::false_type {};
template <class T>
struct HasStage<T, std::void_t<decltype(std::declval<T>().stage())>> : std::true_type {};
template <class T, class = void>
struct CanFold : std::false_type {};
template <class T>
struct CanFold<T, std::void_t<decltype(bus::detail::foldTransferError(std::declval<T>()))>> : std::true_type {};
template <class T, class = void>
struct CanAdapt : std::false_type {};
template <class T>
struct CanAdapt<T, std::void_t<decltype(bus::detail::asTransferResult(std::declval<T>()))>> : std::true_type {};
template <class T, class = void>
struct HasWait : std::false_type {};
template <class T>
struct HasWait<T, std::void_t<decltype(std::declval<T>().wait)>> : std::true_type {};
template <class Bus, class Config, class = void>
struct HasSingleEndOperation : std::false_type {};
template <class Bus, class Config>
struct HasSingleEndOperation<
    Bus, Config,
    std::void_t<decltype(std::declval<Bus&>().endOperation(std::declval<bus::OperationContext<Config>&>()))>>
    : std::true_type {};
static_assert(!HasSingleEndOperation<i2c::ISlaveBus, i2c::SlaveAccessConfig>::value);
static_assert(!HasSingleEndOperation<lhal::v2::spi::ISlaveBus, lhal::v2::spi::SlaveAccessConfig>::value);
template <class Config, class = void>
struct CanMakeUnconfigured : std::false_type {};
template <class Config>
struct CanMakeUnconfigured<Config, std::void_t<decltype(bus::detail::AccessConfigFactory::unconfigured<Config>())>>
    : std::true_type {};
static_assert(!CanMakeUnconfigured<i2c::MasterAccessConfig>::value);
static_assert(!CanMakeUnconfigured<lhal::v2::uart::AccessConfig>::value);
static_assert(!std::is_default_constructible_v<bus::EndResult>);
static_assert(!std::is_default_constructible_v<bus::TransferResult<void>>);
static_assert(!std::is_default_constructible_v<bus::TransferResult<size_t>>);
static_assert(!HasStage<bus::EndResult>::value);
static_assert(HasStage<bus::TransferResult<void>>::value);
static_assert(!CanFold<bus::EndResult>::value);
static_assert(CanFold<bus::TransferResult<void>>::value);
static_assert(!CanAdapt<bus::EndResult>::value);
static_assert(CanAdapt<result_t<void>>::value);
static_assert(!HasWait<i2c::MasterAccessConfig>::value);
static_assert(!HasWait<i2c::SlaveAccessConfig>::value);
static_assert(!HasWait<lhal::v2::spi::SlaveAccessConfig>::value);
static_assert(
    !std::is_constructible_v<bus::ScopedAccess<lhal::v2::spi::SpiSlaveAccessor>, lhal::v2::spi::SpiSlaveAccessor&>);

TEST(BusEndResult, CombinesIndependentChannelFailures)
{
    using E = error::error_t;
    auto tx = bus::EndResult::failure(E::IO_ERROR, bus::EndState::Released);
    auto rx = bus::EndResult::failure(E::TIMEOUT_ERROR, bus::EndState::Stuck, E::TIMEOUT_ERROR);
    for (auto pair : {std::make_pair(tx, rx), std::make_pair(rx, tx)}) {
        auto result = bus::detail::combineEndResults(pair.first, pair.second);
        EXPECT_EQ(lhal_test_support::resultOperation(result), lhal_test_support::resultOperation(pair.first));
        EXPECT_EQ(result.ending(), bus::EndState::Stuck);
        EXPECT_EQ(result.endingError(), E::TIMEOUT_ERROR);
    }
    auto result = bus::detail::combineEndResults(bus::EndResult::released(), rx);
    EXPECT_EQ(result.ending(), bus::EndState::Stuck);
    EXPECT_EQ(result.endingError(), E::TIMEOUT_ERROR);
    EXPECT_EQ(lhal_test_support::resultDescription(result),
              "operation=TIMEOUT_ERROR ending=Stuck endingError=TIMEOUT_ERROR");
    EXPECT_TRUE(bus::EndResult::notRun().completed());
    EXPECT_TRUE(bus::EndResult::released().completed());
    EXPECT_FALSE(bus::EndResult::unknown().completed());
}

TEST(BusEndResult, TerminationErrorsCannotClaimSuccessfulEnding)
{
    using E = error::error_t;
    for (auto ending : {bus::EndState::Released, bus::EndState::NotRun}) {
        auto end      = bus::EndResult::failure(E::OK, ending, E::TIMEOUT_ERROR);
        auto value    = bus::TransferResult<size_t>::success(3u, ending, bus::TransferStage::End, E::TIMEOUT_ERROR);
        auto no_value = bus::TransferResult<void>::success(ending, bus::TransferStage::End, E::TIMEOUT_ERROR);
        auto failed =
            bus::TransferResult<void>::failure(E::IO_ERROR, ending, bus::TransferStage::End, E::TIMEOUT_ERROR);
        EXPECT_EQ(end.ending(), bus::EndState::Stuck);
        EXPECT_FALSE(lhal_test_support::resultCompleted(end));
        EXPECT_FALSE(lhal_test_support::resultCompleted(value));
        EXPECT_FALSE(lhal_test_support::resultCompleted(no_value));
        EXPECT_FALSE(lhal_test_support::resultCompleted(failed));
        EXPECT_EQ(lhal_test_support::resultError(value), E::TIMEOUT_ERROR);
        EXPECT_EQ(lhal_test_support::resultError(no_value), E::TIMEOUT_ERROR);
        EXPECT_EQ(lhal_test_support::resultError(failed), E::IO_ERROR);
    }
}

TEST(BusTransferResult, CompletionAndValueAreIndependent)
{
    using E = error::error_t;
    for (auto ending : {bus::EndState::NotRun, bus::EndState::Released, bus::EndState::Unknown, bus::EndState::Stuck}) {
        const auto result = bus::TransferResult<size_t>::success(size_t{7}, ending);
        EXPECT_EQ(lhal_test_support::resultCompleted(result),
                  ending == bus::EndState::NotRun || ending == bus::EndState::Released);
        ASSERT_NE(lhal_test_support::resultValuePointer(result), nullptr);
        EXPECT_EQ(*lhal_test_support::resultValuePointer(result), 7u);
        const auto failure = bus::TransferResult<size_t>::failure(E::I2C_NO_ACK, ending, bus::TransferStage::Address);
        EXPECT_FALSE(lhal_test_support::resultCompleted(failure));
        EXPECT_EQ(lhal_test_support::resultValuePointer(failure), nullptr);
        EXPECT_EQ(lhal_test_support::resultOperation(failure), E::I2C_NO_ACK);
        EXPECT_EQ(failure.stage(), bus::TransferStage::Address);
    }
}

TEST(BusTransferResult, ErrorFoldingPreservesOperationAndTermination)
{
    using E      = error::error_t;
    auto failure = bus::TransferResult<size_t>::failure(E::I2C_NO_ACK, bus::EndState::Stuck,
                                                        bus::TransferStage::Address, E::IO_ERROR);
    EXPECT_EQ(lhal_test_support::resultError(failure), E::I2C_NO_ACK);
    auto value = bus::TransferResult<size_t>::success(size_t{3}, bus::EndState::Stuck, bus::TransferStage::Terminate,
                                                      E::IO_ERROR);
    EXPECT_EQ(lhal_test_support::resultError(value), E::IO_ERROR);
    auto unknown = bus::TransferResult<void>::success(bus::EndState::Unknown);
    EXPECT_EQ(lhal_test_support::resultError(unknown), E::UNKNOWN_ERROR);
    auto successful = bus::TransferResult<void>::success(bus::EndState::Released);
    EXPECT_EQ(lhal_test_support::resultError(successful), E::OK);
}

TEST(BusTransferResult, NoopCloseCannotEraseEarlierTermination)
{
    using E         = error::error_t;
    const auto noop = bus::EndResult::notRun();
    for (auto ending : {bus::EndState::Unknown, bus::EndState::Stuck}) {
        const auto body =
            bus::TransferResult<size_t>::success(size_t{9}, ending, bus::TransferStage::Terminate, E::IO_ERROR);
        const auto merged = bus::detail::foldTransferResult(body, noop);
        EXPECT_EQ(merged.ending(), ending);
        EXPECT_EQ(lhal_test_support::resultError(merged), E::IO_ERROR);
        ASSERT_NE(lhal_test_support::resultValuePointer(merged), nullptr);
        EXPECT_EQ(*lhal_test_support::resultValuePointer(merged), 9u);
    }
    const auto body  = bus::TransferResult<size_t>::success(size_t{9}, bus::EndState::Released);
    const auto drain = bus::EndResult::failure(E::TIMEOUT_ERROR, bus::EndState::Released);
    auto merged      = bus::detail::foldTransferResult(body, drain);
    EXPECT_EQ(lhal_test_support::resultOperation(merged), E::TIMEOUT_ERROR);
    EXPECT_EQ(lhal_test_support::resultValuePointer(merged), nullptr);
    EXPECT_EQ(merged.stage(), bus::TransferStage::End);
}

TEST(BusTransferResult, LaterEndErrorIsNotLostBehindUnreportedTermination)
{
    using E           = error::error_t;
    const auto body   = bus::TransferResult<size_t>::success(size_t{9}, bus::EndState::Unknown);
    const auto ended  = bus::EndResult::failure(E::OK, bus::EndState::Unknown, E::IO_ERROR);
    const auto merged = bus::detail::foldTransferResult(body, ended);
    EXPECT_EQ(lhal_test_support::resultOperation(merged), E::OK);
    EXPECT_EQ(merged.ending(), bus::EndState::Unknown);
    EXPECT_EQ(merged.stage(), bus::TransferStage::End);
    EXPECT_EQ(lhal_test_support::resultError(merged), E::IO_ERROR);
    ASSERT_NE(lhal_test_support::resultValuePointer(merged), nullptr);
    EXPECT_EQ(*lhal_test_support::resultValuePointer(merged), 9u);
}

TEST(BusTransferResult, DiagnosticStringAndCompactStorage)
{
    const auto result = bus::TransferResult<void>::failure(error::error_t::I2C_NO_ACK, bus::EndState::Released,
                                                           bus::TransferStage::Address);
    EXPECT_EQ(lhal_test_support::resultDescription(result),
              "operation=I2C_NO_ACK ending=Released endingError=OK stage=Address");
    EXPECT_EQ(sizeof(bus::TransferResult<void>), 4u);
    EXPECT_LE(sizeof(bus::TransferResult<size_t>), sizeof(size_t) * 2);
}

class DiagnosticI2cBus : public FakeI2cBus {
public:
    explicit DiagnosticI2cBus(bool dynamic = false) : _dynamic{dynamic}
    {
    }
    result_t<bus::WaitFor> maxStallLimit() const override
    {
        if (_dynamic) {
            return currentLimit();
        }
        return bus::WaitFor::us(uint64_t{1} << 40);
    }
    void degradeBoth()
    {
        recordTimeoutDegradation(true, true);
    }
    static std::atomic<uint32_t> dynamic_us;

protected:
    StallLimitQuery dynamicStallLimitQuery() const override
    {
        return _dynamic ? &currentLimit : nullptr;
    }

private:
    static result_t<bus::WaitFor> currentLimit()
    {
        return bus::WaitFor::us(dynamic_us.load(std::memory_order_relaxed));
    }
    bool _dynamic;
};
std::atomic<uint32_t> DiagnosticI2cBus::dynamic_us{2000};

TEST(I2cStallLimit, FacadeOwnsCounterAndLimitMetadataAcrossBackendLifetimes)
{
    auto facade                         = std::make_shared<i2c::Bus>();
    std::shared_ptr<i2c::IBus> bus_view = facade;
    auto concrete                       = std::make_unique<DiagnosticI2cBus>();
    auto* observer                      = concrete.get();
    auto adopted                        = facade->adoptPortableBackend(std::move(concrete), i2c::IBusConfig{});
    ASSERT_TRUE(adopted.has_value()) << error::toString(adopted.error());
    auto maximum = bus_view->maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), uint64_t{1} << 40);
    EXPECT_EQ(bus_view->timeoutDegradations(), 0u);
    observer->degradeBoth();
    EXPECT_EQ(bus_view->timeoutDegradations(), 1u);
    EXPECT_EQ(observer->timeoutDegradations(), 1u);
    auto closed = facade->close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_EQ(bus_view->timeoutDegradations(), 1u);
    EXPECT_FALSE(bus_view->maxStallLimit().has_value());
    auto dynamic = std::make_unique<DiagnosticI2cBus>(true);
    adopted      = facade->adoptPortableBackend(std::move(dynamic), i2c::IBusConfig{});
    ASSERT_TRUE(adopted.has_value()) << error::toString(adopted.error());
    DiagnosticI2cBus::dynamic_us.store(7000, std::memory_order_relaxed);
    maximum = bus_view->maxStallLimit();
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 7000u);
}

TEST(I2cStallLimit, PreviousSnapshotsRemainReadableWhileBackendCollectsMetadata)
{
    using namespace std::chrono_literals;
    struct PausedBackend : DiagnosticI2cBus {
        mutable std::promise<void> entered;
        std::future<void> resume;
        result_t<bus::WaitFor> maxStallLimit() const override
        {
            entered.set_value();
            resume.wait_for(2s);
            return bus::WaitFor::us(123);
        }
    };
    i2c::Bus facade;
    auto initial = facade.swapBackend(std::make_unique<DiagnosticI2cBus>(), bus::WaitFor::ms(0));
    ASSERT_TRUE(initial.has_value()) << error::toString(initial.error());
    auto previous = facade.capabilities().generation();
    auto backend  = std::make_unique<PausedBackend>();
    auto entered  = backend->entered.get_future();
    std::promise<void> resume;
    backend->resume = resume.get_future();
    auto writer =
        std::async(std::launch::async, [&] { return facade.swapBackend(std::move(backend), bus::WaitFor::ms(100)); });
    ASSERT_EQ(entered.wait_for(1s), std::future_status::ready);
    auto limit      = facade.maxStallLimit();
    auto generation = facade.capabilities().generation();
    resume.set_value();
    auto swapped = writer.get();
    ASSERT_TRUE(swapped.has_value()) << error::toString(swapped.error());
    ASSERT_TRUE(limit.has_value()) << error::toString(limit.error());
    EXPECT_EQ(limit->microseconds(), uint64_t{1} << 40);
    EXPECT_EQ(generation, previous);
}

TEST(I2cStallLimit, ClassicLinearLimitAcceptsEqualityAndRejectsTightening)
{
    namespace stall = i2c::stall_detail;
    const stall::HardwareLimits classic{80000000u, 0xFFFFFu, false};
    auto maximum = stall::maximumWait(classic);
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->microseconds(), 13107u);
    auto omitted = stall::directSetting(classic, stall::defaultRequest(classic));
    ASSERT_TRUE(omitted.has_value()) << error::toString(omitted.error());
    EXPECT_EQ(omitted->register_value, 0xFFFFFu);
    auto equality = stall::directSetting(classic, bus::WaitFor::us(13107));
    ASSERT_TRUE(equality.has_value()) << error::toString(equality.error());
    EXPECT_EQ(equality->effective.microseconds(), 13107u);
    EXPECT_EQ(stall::directSetting(classic, bus::WaitFor::us(13108)).error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(stall::directSetting(classic, bus::WaitFor::us(0)).error(), error::error_t::UNSUPPORTED);
}

TEST(I2cStallLimit, OmittedStallRoundsUpToTheNextExponent)
{
    namespace stall = i2c::stall_detail;
    const stall::HardwareLimits exponential{40000000u, 31, true};
    const auto requested = stall::defaultRequest(exponential);
    ASSERT_TRUE(requested.has_value());
    EXPECT_EQ(requested->microseconds(), 35000u);
    const auto legacy = stall::directSetting(exponential, requested);
    ASSERT_TRUE(legacy.has_value()) << error::toString(legacy.error());
    EXPECT_EQ(legacy->register_value, 21u);
    EXPECT_EQ(legacy->effective.microseconds(), 52428u);
    const auto vendor = stall::vendorSetting(exponential, requested);
    ASSERT_TRUE(vendor.has_value()) << error::toString(vendor.error());
    EXPECT_EQ(vendor->vendor_us, 35000u);
    EXPECT_EQ(vendor->register_value, 21u);
    EXPECT_EQ(vendor->effective.microseconds(), 52428u);
}

TEST(I2cStallLimit, ExponentQuantizationNeverOverflowsVendorArithmetic)
{
    namespace stall = i2c::stall_detail;
    // ESP32-S3/C3/C6: five-bit exponent, 40 MHz source clock.
    const stall::HardwareLimits exponential{40000000u, 31, true};
    auto maximum = stall::vendorSetting(exponential, std::nullopt);
    ASSERT_TRUE(maximum.has_value()) << error::toString(maximum.error());
    EXPECT_EQ(maximum->vendor_us, 53687091u);
    EXPECT_EQ(maximum->register_value, 31u);
    EXPECT_EQ(maximum->effective.microseconds(), 53687091u);
    auto equality = stall::vendorSetting(exponential, maximum->effective);
    ASSERT_TRUE(equality.has_value()) << error::toString(equality.error());
    EXPECT_EQ(equality->register_value, 31u);
    auto default_timer = stall::vendorSetting(exponential, bus::WaitFor::us(2000));
    ASSERT_TRUE(default_timer.has_value()) << error::toString(default_timer.error());
    EXPECT_EQ(default_timer->register_value, 17u);
    EXPECT_EQ(default_timer->effective.microseconds(), 3276u);
    for (auto us : {uint64_t{0}, uint64_t{53687092}, uint64_t{60000000}, UINT64_MAX}) {
        auto rejected = stall::vendorSetting(exponential, bus::WaitFor::us(us));
        ASSERT_FALSE(rejected.has_value());
        EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);
    }
    // At 1 MHz the maximum physical duration is exactly a power of two.
    // The SDK input must be one microsecond lower to avoid exponent 32.
    auto exact_power = stall::vendorSetting({1000000u, 31, true}, bus::WaitFor::us(uint64_t{1} << 31));
    ASSERT_TRUE(exact_power.has_value()) << error::toString(exact_power.error());
    EXPECT_EQ(exact_power->vendor_us, 0x7FFFFFFFu);
    EXPECT_EQ(exact_power->register_value, 31u);
    EXPECT_EQ(exact_power->effective.microseconds(), uint64_t{1} << 31);
}

TEST(I2cStallLimit, FixedEffectiveLimitDistinguishesEqualityDegradationAndUnsupported)
{
    namespace stall = i2c::stall_detail;
    result_t<bus::WaitFor> fixed{bus::WaitFor::us(2000)};
    auto equality = stall::fixedSetting(bus::WaitFor::us(2000), fixed);
    ASSERT_TRUE(equality.has_value()) << error::toString(equality.error());
    EXPECT_FALSE(*equality);
    auto looser = stall::fixedSetting(bus::WaitFor::us(1999), fixed);
    ASSERT_TRUE(looser.has_value()) << error::toString(looser.error());
    EXPECT_TRUE(*looser);
    EXPECT_EQ(stall::fixedSetting(bus::WaitFor::us(2001), fixed).error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(stall::fixedSetting(bus::WaitFor::us(0), fixed).error(), error::error_t::UNSUPPORTED);
    result_t<bus::WaitFor> unknown = lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    EXPECT_EQ(stall::fixedSetting(bus::WaitFor::us(1), unknown).error(), error::error_t::UNSUPPORTED);
    auto omitted = stall::fixedSetting(std::nullopt, unknown);
    ASSERT_TRUE(omitted.has_value()) << error::toString(omitted.error());
    EXPECT_FALSE(*omitted);
}

TEST(BusWait, UnitsRoundUpWithoutBecomingInfinite)
{
    EXPECT_EQ(bus::WaitFor::ms(10).microseconds(), 10000u);
    EXPECT_FALSE(bus::WaitFor::ms(UINT64_MAX).representable());
    EXPECT_EQ(bus::detail::waitMilliseconds(bus::WaitFor::us(1)), 1u);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus::WaitFor::us(1001)), 2u);
    auto too_long = bus::detail::checkedWaitMilliseconds(bus::WaitFor::us(UINT64_MAX));
    ASSERT_FALSE(too_long.has_value());
    EXPECT_EQ(too_long.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(bus::detail::waitMilliseconds(bus::WaitForever{}), UINT32_MAX);
    EXPECT_FALSE(bus::Wait{bus::WaitFor::us(UINT64_MAX)}.forever());
}

TEST(BusWait, UnrepresentableLockWaitIsRejectedBeforeLockOrBackendBegin)
{
    FakeI2cBus backend;
    const uint64_t maximum_ms = UINT32_MAX - uint64_t{1};
    for (bus::Wait wait :
         {bus::Wait{bus::WaitFor::ms(maximum_ms + 1)}, bus::Wait{bus::WaitFor::us(maximum_ms * 1000 + 1)},
          bus::Wait{bus::WaitFor::ms(UINT64_MAX)}}) {
        i2c::MasterAccessConfig cfg;
        cfg.lock_wait = wait;
        i2c::MasterAccessor accessor{backend, cfg};
        auto rejected = accessor.probe();
        EXPECT_EQ(lhal_test_support::resultOperation(rejected), error::error_t::UNSUPPORTED);

        EXPECT_EQ(backend.begin_calls, 0u);
        EXPECT_EQ(backend.transfer_calls, 0u);
    }
    i2c::MasterAccessor maximum{backend, i2c::MasterAccessConfig{}};
    auto accepted = maximum.probe();
    EXPECT_TRUE(lhal_test_support::resultCompleted(accepted)) << lhal_test_support::resultDescription(accepted);
    EXPECT_EQ(backend.begin_calls, 1u);
    EXPECT_EQ(backend.transfer_calls, 1u);
}

TEST(I2cStallLimit, ExpiredPeerAdmissionNeverStartsBackendWire)
{
    FakeI2cBus backend;
    InspectableI2cAccessor accessor{backend, i2c::MasterAccessConfig{}};
    auto begun = accessor.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    // Simulate an already expired receipt budget from a peer.
    accessor.context().runtime.budget = bus::WaitFor::us(1);
    accessor.context().runtime.started_us -= 100000u;
    auto rejected = accessor.probe();
    EXPECT_EQ(lhal_test_support::resultOperation(rejected), error::error_t::TIMEOUT_ERROR);

    EXPECT_EQ(backend.transfer_calls, 0u);
    auto ended = accessor.endAccess();
    EXPECT_TRUE(lhal_test_support::resultCompleted(ended)) << lhal_test_support::resultDescription(ended);
}

TEST(BusWait, ClosingAndTransfersNeverRestartTheBudget)
{
    bus::OperationRuntime runtime;
    runtime.begin(100, bus::WaitFor::us(1000), bus::OperationMode::TxRx);
    EXPECT_EQ(bus::remainingWait(runtime, 400).microseconds(), 700u);
    runtime.beginTransfer();
    runtime.beginClose();
    EXPECT_EQ(runtime.started_us, 100u);
    EXPECT_EQ(runtime.budget.microseconds(), 1000u);
    EXPECT_EQ(bus::remainingWait(runtime, 1100).microseconds(), 0u);
    runtime.begin(UINT64_MAX - 100, bus::WaitFor::us(200), bus::OperationMode::Control);
    EXPECT_EQ(bus::remainingWait(runtime, 49).microseconds(), 50u);
}

TEST(I2CMasterAccessor, MissingConfigurationIsRejectedAfterBinding)
{
    FakeI2cBus backend;
    i2c::MasterAccessor accessor;
    ASSERT_TRUE(accessor.bind(backend).has_value());
#ifdef NDEBUG
    EXPECT_EQ(accessor.beginAccess().error(), error::error_t::INVALID_STATE);
    auto rejected = accessor.probe();
    EXPECT_EQ(lhal_test_support::resultOperation(rejected), error::error_t::INVALID_STATE);

#else
    EXPECT_DEATH((void)accessor.beginAccess(), "no valid configuration");
#endif
    i2c::MasterAccessConfig config{};
    ASSERT_TRUE(accessor.setConfig(config).has_value());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(I2CMasterAccessor, LockOverrideLeavesDefaultAndAddsNoWireDeadline)
{
    FakeI2cBus backend;
    i2c::MasterAccessConfig config{};
    InspectableI2cAccessor accessor{backend, config};
    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::us(17)).has_value());
    EXPECT_TRUE(accessor.context().runtime.budget.forever());
    EXPECT_TRUE(accessor.getConfig().lock_wait.forever());
    const auto start = accessor.context().runtime.started_us;
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(accessor.context().runtime.started_us, start);
    EXPECT_TRUE(accessor.getConfig().lock_wait.forever());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    EXPECT_TRUE(accessor.context().runtime.budget.forever());
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(I2CMasterAccessor, FinishPreservesTheAcquisitionErrorCode)
{
    FakeI2cBus backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    backend.fail_end  = true;
    const auto result = scope.finish();
    EXPECT_FALSE(lhal_test_support::resultCompleted(result));
    EXPECT_EQ(lhal_test_support::resultError(result), error::error_t::IO_ERROR);
    EXPECT_FALSE(scope.has_value());
    EXPECT_EQ(scope.error(), error::error_t::OK);
}

class UnreportedI2cBus : public i2c::IBus {
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>&, const i2c::TransferDesc&,
                                   data::Source*, size_t, data::Sink*, size_t) override
    {
        return {};
    }
};

TEST(I2CMasterAccessor, UnreportedBackendTerminationRemainsUnknown)
{
    UnreportedI2cBus backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    auto result = accessor.probe();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::OK);
    EXPECT_TRUE(scope.finish().has_value());
    EXPECT_TRUE(result.has_value());
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->error, lhal_test_support::resultOperation(result));
}

TEST(I2CMasterAccessor, TemporaryEndFailurePreservesValueAndPerIoStatus)
{
    FakeI2cBus backend;
    backend.fail_end = true;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    const uint8_t payload = 0x12;
    const auto result     = accessor.write(&payload, 1);
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::OK);
    EXPECT_TRUE(result.has_value());
    ASSERT_NE(lhal_test_support::resultValuePointer(result), nullptr);
    EXPECT_EQ(*lhal_test_support::resultValuePointer(result), 1u);
    EXPECT_EQ(lhal_test_support::resultError(result), error::error_t::OK);
    auto next = accessor.write(&payload, 1);
    EXPECT_FALSE(next.has_value());
    EXPECT_EQ(next.error(), error::error_t::INVALID_STATE);
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(status->error, lhal_test_support::resultOperation(result));
    EXPECT_EQ(status->totals.tx, 1u);
}

}  // namespace

class UnreportedTierBI2cBus : public i2c::IBus {
    result_t<void> beginTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&, const i2c::TransferDesc&,
                                        size_t, size_t) override
    {
        return {};
    }
    result_t<void> endTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&, bool) override
    {
        return {};
    }
};
TEST(I2CMasterAccessor, UnreportedTierBTerminationIsUnknown)
{
    UnreportedTierBI2cBus backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    auto result = accessor.probe();
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::OK);
    EXPECT_TRUE(scope.finish().has_value());
    EXPECT_TRUE(result.has_value());
}
TEST(I2CMasterAccessor, ZeroByteRegisterReadHasNoInventedValue)
{
    FakeI2cBus backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    auto result = accessor.readRegister8(0x12);
    EXPECT_EQ(lhal_test_support::resultOperation(result), error::error_t::IO_ERROR);
    EXPECT_EQ(lhal_test_support::resultValuePointer(result), nullptr);
}
TEST(BusEndResult, ConcreteEndingErrorSurvivesGenericMoreSevereEnding)
{
    using E       = error::error_t;
    auto concrete = bus::EndResult::failure(E::OK, bus::EndState::Unknown, E::IO_ERROR);
    auto generic  = bus::EndResult::failure(E::OK, bus::EndState::Stuck, E::UNKNOWN_ERROR);
    for (auto pair : {std::make_pair(concrete, generic), std::make_pair(generic, concrete)}) {
        auto merged = bus::detail::combineEndResults(pair.first, pair.second);
        EXPECT_EQ(merged.ending(), bus::EndState::Stuck);
        EXPECT_EQ(merged.endingError(), E::IO_ERROR);
    }
}
class BeginUnlockFailureAccessor : public i2c::MasterAccessor {
public:
    using i2c::MasterAccessor::MasterAccessor;
    bus::EndState observed      = bus::EndState::NotRun;
    error::error_t ending_error = error::error_t::OK;
    result_t<void> failBoth()
    {
        auto context = makeOperationContext(getConfig());
        auto result  = _beginOperationAccess(
            context, getConfig().lock_wait, bus::OperationMode::Control, [](uint32_t) -> result_t<void> { return {}; },
            []() -> result_t<void> { return lhal::v2::make_unexpected(error::error_t::IO_ERROR); },
            [](auto&) -> result_t<void> { return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT); });
        observed     = context.runtime.ending;
        ending_error = context.runtime.ending_error;
        return result;
    }
};
TEST(I2CMasterAccessor, BeginAndUnlockFailureFenceBusWithStuck)
{
    FakeI2cBus backend;
    BeginUnlockFailureAccessor accessor{backend, i2c::MasterAccessConfig{}};
    auto begun = accessor.failBoth();
    EXPECT_EQ(begun.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(accessor.observed, bus::EndState::Stuck);
    EXPECT_EQ(accessor.ending_error, error::error_t::IO_ERROR);
    EXPECT_EQ(accessor.beginAccess().error(), error::error_t::INVALID_STATE);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    return RUN_ALL_TESTS();
}

TEST(I2cPreviousWaitEnding, FailurePreservesPreviousEndingAndStage)
{
    class BusyFailure : public FakeI2cBus {
    protected:
        bool transferBusyBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
        {
            return true;
        }
        result_t<bus::TransferTotals> waitTransferBackend(
            bus::OperationContext<i2c::MasterAccessConfig>& context) override
        {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::IO_ERROR;
            context.runtime.stage        = bus::TransferStage::End;
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
    } backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    ASSERT_TRUE(accessor.beginAccess().has_value());
    auto transfer = accessor.transfer(i2c::TransferDesc{}, nullptr, 0, nullptr, 0);
    EXPECT_EQ(lhal_test_support::resultOperation(transfer), error::error_t::TIMEOUT_ERROR);
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->stage, bus::TransferStage::End);
    auto ended = accessor.endAccess();
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);
}

namespace {
class ProbeWaitBus : public FakeI2cBus {
public:
    bool no_transfer_deadline = false;
    bus::Wait observed_lock_wait{bus::WaitFor::us(0)};
    uint32_t observed_freq    = 0;
    uint32_t observed_lock_ms = 0;

protected:
    result_t<void> acquireAccessLock(bus::IAccessor& owner, uint32_t timeout_ms) override
    {
        observed_lock_ms = timeout_ms;
        return FakeI2cBus::acquireAccessLock(owner, 0);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<i2c::MasterAccessConfig>& context) override
    {
        observed_lock_wait = context.config.lock_wait;
        observed_freq      = context.config.freq;
        return FakeI2cBus::beginOperationBackend(context);
    }
    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                   const i2c::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override
    {
        no_transfer_deadline = context.runtime.budget.forever();
        return FakeI2cBus::transferBackend(context, desc, src, tx_len, dst, rx_len);
    }
};
}  // namespace
TEST(BusOperationWait, AccessConfigsDefaultToAnUnboundedAcquisition)
{
    using namespace lhal::v2;
    EXPECT_TRUE(i2c::MasterAccessConfig{}.lock_wait.forever());
    EXPECT_TRUE(spi::MasterAccessConfig{}.lock_wait.forever());
    EXPECT_TRUE(uart::AccessConfig{}.lock_wait.forever());
    EXPECT_TRUE(i2s::AccessConfig{}.lock_wait.forever());
    EXPECT_TRUE(pdm::AccessConfig{}.lock_wait.forever());
}
TEST(BusOperationWait, ProbeDefaultsToUnboundedAcquisitionAndAcceptsAnExplicitWait)
{
    ProbeWaitBus backend;
    auto probe = backend.probe(0x44);
    ASSERT_TRUE(probe.has_value()) << error::toString(probe.error());
    EXPECT_TRUE(backend.no_transfer_deadline);
    EXPECT_TRUE(backend.observed_lock_wait.forever());
    EXPECT_EQ(backend.observed_lock_ms, types::TIMEOUT_FOREVER);
    EXPECT_EQ(backend.observed_freq, 100000u);
    auto explicit_wait = backend.probe(0x44, bus::WaitFor::ms(7), 400000);
    ASSERT_TRUE(explicit_wait.has_value()) << error::toString(explicit_wait.error());
    EXPECT_TRUE(backend.no_transfer_deadline);
    EXPECT_EQ(backend.observed_lock_wait.microseconds(), 7000u);
    EXPECT_LE(backend.observed_lock_ms, 7u);
    EXPECT_EQ(backend.observed_freq, 400000u);
    auto explicit_freq = backend.probe(0x44, bus::WaitForever{}, 800000);
    ASSERT_TRUE(explicit_freq.has_value()) << error::toString(explicit_freq.error());
    EXPECT_EQ(backend.observed_lock_ms, types::TIMEOUT_FOREVER);
    EXPECT_EQ(backend.observed_freq, 800000u);
}

TEST(I2CMasterAccessor, DefaultLockWaitSurvivesContentionWithoutSettingWireDeadline)
{
    FakeI2cBus backend;
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor holder{backend, cfg};
    InspectableI2cAccessor contender{backend, cfg};
    auto held = holder.beginAccess();
    ASSERT_TRUE(held.has_value()) << error::toString(held.error());
    std::atomic<bool> finite_done{false}, default_done{false};
    error::error_t finite_error  = error::error_t::OK;
    error::error_t default_error = error::error_t::OK;
    uint64_t started             = 0;
    std::thread other([&] {
        auto finite  = contender.beginAccess(bus::WaitFor::ms(5));
        finite_error = finite.has_value() ? error::error_t::OK : finite.error();
        if (finite.has_value()) (void)contender.endAccess();
        finite_done.store(true);
        auto acquired = contender.beginAccess();
        default_error = acquired.has_value() ? error::error_t::OK : acquired.error();
        if (acquired.has_value()) {
            started = contender.context().runtime.started_us;
            (void)contender.endAccess();
        }
        default_done.store(true);
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!finite_done.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    EXPECT_TRUE(finite_done.load());
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_FALSE(default_done.load());
    const auto release_time = lhal::v2::service::sharedNowUs();
    EXPECT_TRUE(holder.endAccess().has_value());
    other.join();
    EXPECT_EQ(finite_error, error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(default_error, error::error_t::OK);
    EXPECT_GE(started, release_time);
    EXPECT_TRUE(contender.context().runtime.budget.forever());
}

TEST(I2CMasterAccessor, SameTaskCannotReacquireThroughAnotherAccessor)
{
    FakeI2cBus backend;
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor holder{backend, cfg}, contender{backend, cfg};
    auto held = holder.beginAccess();
    ASSERT_TRUE(held.has_value()) << error::toString(held.error());
    const auto start = std::chrono::steady_clock::now();
    auto duplicate   = contender.beginAccess();
    EXPECT_FALSE(duplicate.has_value());
    EXPECT_EQ(duplicate.error(), error::error_t::INVALID_STATE);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(100));
    EXPECT_TRUE(holder.endAccess().has_value());
}

namespace {
class DataThenEndingFaultBus : public i2c::IBus {
public:
    bool fail_ending   = true;
    bool recoverable   = false;
    unsigned transfers = 0, recoveries = 0;

protected:
    bus::CloseOutcome closeBackend() override
    {
        return bus::CloseOutcome::success();
    }

    result_t<void> transferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context, const i2c::TransferDesc&,
                                   data::Source*, size_t, data::Sink* dst, size_t rx_len) override
    {
        ++transfers;
        if (dst != nullptr && rx_len != 0) {
            auto buffer = dst->reserve(1);
            if (!buffer.has_value()) return lhal::v2::make_unexpected(buffer.error());
            buffer->data[0] = 0xA5;
            auto committed  = dst->commit(1);
            if (!committed.has_value()) return committed;
        }
        context.runtime.ending       = fail_ending ? bus::EndState::Stuck : bus::EndState::Released;
        context.runtime.ending_error = fail_ending ? error::error_t::TIMEOUT_ERROR : error::error_t::OK;
        return {};
    }
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>&) override
    {
        return bus::TransferTotals{0, 1};
    }
    result_t<void> recoverAccessBackend(const bus::OperationRuntime&) override
    {
        ++recoveries;
        if (!recoverable) return lhal::v2::make_unexpected(error::error_t::I2C_BUS_ERROR);
        return {};
    }
};
}  // namespace

TEST(I2cOneAxis, TemporaryReadPreservesDataAndEachAccessorRetriesBusRecovery)
{
    DataThenEndingFaultBus backend;
    i2c::MasterAccessConfig cfg{};
    cfg.lock_wait = bus::WaitFor::ms(0);
    i2c::MasterAccessor first_accessor{backend, cfg};
    i2c::MasterAccessor second_accessor{backend, cfg};
    static_assert(std::is_same_v<decltype(first_accessor.readRegister8(0)), result_t<uint8_t>>);
    auto first = first_accessor.readRegister8(0);
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    EXPECT_EQ(first.value(), 0xA5);

    auto next = second_accessor.readRegister8(0);
    ASSERT_FALSE(next.has_value());
    EXPECT_EQ(next.error(), error::error_t::I2C_BUS_ERROR);
    auto still_stuck = first_accessor.readRegister8(0);
    ASSERT_FALSE(still_stuck.has_value());
    EXPECT_EQ(still_stuck.error(), error::error_t::I2C_BUS_ERROR);
    EXPECT_EQ(backend.transfers, 1u);
    EXPECT_EQ(backend.recoveries, 2u);

    backend.fail_ending = false;
    backend.recoverable = true;
    auto recovered      = second_accessor.readRegister8(0);
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    EXPECT_EQ(recovered.value(), 0xA5);
    EXPECT_EQ(backend.transfers, 2u);
    EXPECT_EQ(backend.recoveries, 3u);
    auto later = first_accessor.readRegister8(0);
    ASSERT_TRUE(later.has_value()) << error::toString(later.error());
    EXPECT_EQ(backend.recoveries, 3u);
}

TEST(I2cOneAxis, FinishRetainsAnEarlierEndingFailureAfterARecoveredTransfer)
{
    DataThenEndingFaultBus backend;
    i2c::MasterAccessor accessor{backend, i2c::MasterAccessConfig{}};
    bus::ScopedAccess scope{accessor};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    auto first = accessor.readRegister8(0);
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    backend.fail_ending = false;
    backend.recoverable = true;
    auto second         = accessor.readRegister8(0);
    ASSERT_TRUE(second.has_value()) << error::toString(second.error());
    auto ended = scope.finish();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::TIMEOUT_ERROR);
    auto later = accessor.readRegister8(0);
    EXPECT_TRUE(later.has_value()) << error::toString(later.error());
    EXPECT_EQ(backend.recoveries, 1u);
}

TEST(I2cOneAxis, FacadeForwardsTheExistingRecoveryDispatch)
{
    i2c::Bus facade;
    auto backend   = std::make_unique<DataThenEndingFaultBus>();
    auto* physical = backend.get();
    auto adopted   = facade.adoptBackend(std::move(backend), i2c::LogicalBusConfig{});
    ASSERT_TRUE(adopted.has_value()) << error::toString(adopted.error());
    i2c::MasterAccessor accessor{facade, i2c::MasterAccessConfig{}};
    auto first = accessor.readRegister8(0);
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    physical->fail_ending = false;
    physical->recoverable = true;
    auto second           = accessor.readRegister8(0);
    EXPECT_TRUE(second.has_value()) << error::toString(second.error());
    EXPECT_EQ(physical->recoveries, 1u);
}

TEST(BusDiagnostics, EnumToStringCoversAllPublicEnumerators)
{
    EXPECT_STREQ(types::toString(types::BusKind::Unknown), "Unknown");
    EXPECT_STREQ(types::toString(types::BusKind::I2C), "I2C");
    EXPECT_STREQ(types::toString(types::BusKind::SPI), "SPI");
    EXPECT_STREQ(types::toString(types::BusKind::I2S), "I2S");
    EXPECT_STREQ(types::toString(types::BusKind::UART), "UART");
    EXPECT_STREQ(types::toString(types::BusKind::Pwm), "Pwm");
    EXPECT_STREQ(types::toString(types::BusKind::Gpio), "Gpio");
    EXPECT_STREQ(types::toString(types::BusKind::Adc), "Adc");
    EXPECT_STREQ(types::toString(types::BusKind::Dac), "Dac");
    EXPECT_STREQ(types::toString(types::BusKind::PDM), "PDM");
    EXPECT_STREQ(types::toString(static_cast<types::BusKind>(255)), "Unknown");

    EXPECT_STREQ(types::toString(types::BackendKind::Software), "Software");
    EXPECT_STREQ(types::toString(types::BackendKind::Hardware), "Hardware");
    EXPECT_STREQ(types::toString(static_cast<types::BackendKind>(255)), "Unknown");

    EXPECT_STREQ(bus::toString(bus::CompletionLevel::None), "None");
    EXPECT_STREQ(bus::toString(bus::CompletionLevel::Accepted), "Accepted");
    EXPECT_STREQ(bus::toString(bus::CompletionLevel::Partial), "Partial");
    EXPECT_STREQ(bus::toString(bus::CompletionLevel::Complete), "Complete");
    EXPECT_STREQ(bus::toString(bus::CompletionLevel::Aborted), "Aborted");
    EXPECT_STREQ(bus::toString(static_cast<bus::CompletionLevel>(255)), "Unknown");

    EXPECT_STREQ(bus::toString(bus::TransferStage::Unknown), "Unknown");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Lock), "Lock");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Begin), "Begin");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Address), "Address");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Data), "Data");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Terminate), "Terminate");
    EXPECT_STREQ(bus::toString(bus::TransferStage::Recover), "Recover");
    EXPECT_STREQ(bus::toString(bus::TransferStage::End), "End");
    EXPECT_STREQ(bus::toString(static_cast<bus::TransferStage>(255)), "Unknown");
}

TEST(BusDiagnostics, FacadeMirrorsBackendNameAndLiveEffectiveFrequency)
{
    class NamedFreqBus final : public i2c::IBus {
    public:
        const char* name;
        explicit NamedFreqBus(const char* n) : name{n}
        {
        }
        const char* backendName(void) const override
        {
            return name;
        }
        uint32_t maxFrequency(void) const override
        {
            return 400000u;
        }
        void applyFrequency(uint32_t hz)
        {
            recordEffectiveFrequency(hz);
        }
    };

    i2c::Bus facade;
    EXPECT_STREQ(facade.backendName(), "unknown");
    EXPECT_EQ(facade.effectiveFrequency(), 0u);

    auto backend   = std::make_unique<NamedFreqBus>("mock-hw");
    auto* physical = backend.get();
    ASSERT_TRUE(facade.adoptBackend(std::move(backend), i2c::LogicalBusConfig{}).has_value());
    EXPECT_STREQ(facade.backendName(), "mock-hw");
    EXPECT_EQ(facade.maxFrequency(), 400000u);
    EXPECT_EQ(facade.effectiveFrequency(), 0u);

    physical->applyFrequency(100000u);
    EXPECT_EQ(facade.effectiveFrequency(), 100000u);

    physical->applyFrequency(400000u);
    EXPECT_EQ(facade.effectiveFrequency(), 400000u);

    // Hot-swap detaches the old backend's sink and mirrors the new backend.
    auto second     = std::make_unique<NamedFreqBus>("mock-sw");
    auto* second_pt = second.get();
    second_pt->applyFrequency(50000u);
    ASSERT_TRUE(facade.swapBackend(std::move(second), bus::WaitFor::ms(0)).has_value());
    EXPECT_STREQ(facade.backendName(), "mock-sw");
    EXPECT_EQ(facade.effectiveFrequency(), 50000u);

    second_pt->applyFrequency(200000u);
    EXPECT_EQ(facade.effectiveFrequency(), 200000u);

    ASSERT_TRUE(facade.close().has_value());
    EXPECT_STREQ(facade.backendName(), "unknown");
    EXPECT_EQ(facade.effectiveFrequency(), 0u);
}

TEST(I2cApiPrefixValidation, RejectsPrefixLenExceedingCapacityBeforeBackend)
{
    FakeI2cBus bus;
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x42;
    cfg.freq    = 100000;
    i2c::MasterAccessor dev{bus, cfg};

    auto begun = dev.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());

    i2c::TransferDesc invalid_desc{};
    invalid_desc.prefix_len = i2c::TransferDesc::PREFIX_CAPACITY + 1;
    uint8_t payload[2]      = {0x11, 0x22};
    auto rejected           = dev.transfer(invalid_desc, {payload, sizeof(payload)}, {});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.transfer_calls, 0u);

    i2c::TransferDesc max_desc{};
    max_desc.prefix_len = i2c::TransferDesc::PREFIX_CAPACITY;
    auto ok             = dev.transfer(max_desc, {payload, sizeof(payload)}, {});
    ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
    EXPECT_EQ(bus.transfer_calls, 1u);

    EXPECT_TRUE(dev.endAccess().has_value());
}

TEST(I2cApiNullSpan, RejectsNonEmptyNullSpanInTransferAndSugar)
{
    FakeI2cBus bus;
    i2c::MasterAccessConfig cfg{};
    cfg.address = 0x42;
    cfg.freq    = 100000;
    i2c::MasterAccessor dev{bus, cfg};

    // Outside Access: argument error precedes state check / lock acquisition.
    auto t_tx = dev.transfer({}, data::ConstDataSpan{nullptr, 4}, {});
    ASSERT_FALSE(t_tx.has_value());
    EXPECT_EQ(t_tx.error(), error::error_t::INVALID_ARGUMENT);

    auto t_rx = dev.transfer({}, {}, data::DataSpan{nullptr, 4});
    ASSERT_FALSE(t_rx.has_value());
    EXPECT_EQ(t_rx.error(), error::error_t::INVALID_ARGUMENT);

    auto w = dev.write(data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(w.has_value());
    EXPECT_EQ(w.error(), error::error_t::INVALID_ARGUMENT);

    auto r = dev.read(data::DataSpan{nullptr, 4});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT);

    auto wr = dev.writeRegister(0x10, data::ConstDataSpan{nullptr, 2});
    ASSERT_FALSE(wr.has_value());
    EXPECT_EQ(wr.error(), error::error_t::INVALID_ARGUMENT);

    auto rr = dev.readRegister(0x10, data::DataSpan{nullptr, 2});
    ASSERT_FALSE(rr.has_value());
    EXPECT_EQ(rr.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.transfer_calls, 0u);
}
