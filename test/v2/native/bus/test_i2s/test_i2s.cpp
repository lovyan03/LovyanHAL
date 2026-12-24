#include "support/transfer_result_assert.hpp"
// SPDX-License-Identifier: MIT
#include <LovyanHAL.hpp>
#include <lhal/v2/variants/frameworks/espidf/hal/i2s/i2s.hpp>
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <atomic>
#include <future>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

namespace {

#define ASSERT_RESULT_OK(expr)                                                                 \
    do {                                                                                       \
        auto result_ok = (expr);                                                               \
        ASSERT_TRUE(lhal_test_support::resultCompleted(result_ok))                             \
            << "err=" << lhal::v2::error::toString(lhal_test_support::resultError(result_ok)); \
    } while (false)

TEST(I2sEspIdfPcmPrimitive, CollapsesHwV2PairsToLeftSlot)
{
    const uint8_t physical[] = {0x10, 0x11, 0x20, 0x21, 0x30, 0x31, 0x40, 0x41};
    uint8_t logical[4]       = {};

    const size_t written = lhal::v2::i2s::detail_espidf_i2s::collapseStereo16RxPairsToMonoLeft(logical, physical, 2,
                                                                                               /*hw_version_1=*/false);

    EXPECT_EQ(written, sizeof(logical));
    const uint8_t expected[] = {0x10, 0x11, 0x30, 0x31};
    EXPECT_EQ(0, std::memcmp(logical, expected, sizeof(expected)));
}

TEST(I2sEspIdfPcmPrimitive, CollapsesTransposedHwV1PairsToPhysicalLeftSlot)
{
    // HW v1 DMA order is R,L within each 32-bit word.
    const uint8_t physical[] = {0x20, 0x21, 0x10, 0x11, 0x40, 0x41, 0x30, 0x31};
    uint8_t logical[4]       = {};

    const size_t written = lhal::v2::i2s::detail_espidf_i2s::collapseStereo16RxPairsToMonoLeft(logical, physical, 2,
                                                                                               /*hw_version_1=*/true);

    EXPECT_EQ(written, sizeof(logical));
    const uint8_t expected[] = {0x10, 0x11, 0x30, 0x31};
    EXPECT_EQ(0, std::memcmp(logical, expected, sizeof(expected)));
}

TEST(I2sEspIdfPcmPrimitive, ZeroFramesLeaveDestinationUntouched)
{
    const uint8_t physical[] = {0x10, 0x11, 0x20, 0x21};
    uint8_t logical[]        = {0xA5, 0x5A};

    const size_t written = lhal::v2::i2s::detail_espidf_i2s::collapseStereo16RxPairsToMonoLeft(logical, physical, 0,
                                                                                               /*hw_version_1=*/false);

    EXPECT_EQ(written, 0u);
    EXPECT_EQ(logical[0], 0xA5);
    EXPECT_EQ(logical[1], 0x5A);
}

// -------------------------------------------------------------------------
// Stub I2S bus that records all calls for inspection.
// -------------------------------------------------------------------------
class StubIBus : public lhal::v2::i2s::IBus {
public:
    // The fake uses the same portable kind config as production providers.
    lhal::v2::result_t<void> init(const lhal::v2::i2s::IBusConfig& config)
    {
        _config = config;
        return {};
    }

    lhal::v2::result_t<void> lockFor(lhal::v2::bus::IAccessor& owner, lhal::v2::i2s::Channel channel)
    {
        return lockChannel(owner, channel, 0);
    }

    lhal::v2::result_t<void> unlockFor(lhal::v2::bus::IAccessor& owner, lhal::v2::i2s::Channel channel)
    {
        return unlockChannel(owner, channel);
    }

protected:
    lhal::v2::bus::CloseOutcome closeBackend(void) override
    {
        tx_recorded.clear();
        rx_queue.clear();
        return lhal::v2::bus::CloseOutcome::success();
    }

public:
    lhal::v2::result_t<void> beginOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        last_owner = operationOwner(context);
        ++begin_count;
        lifecycle_order.push_back(context.runtime.mode == lhal::v2::bus::OperationMode::Tx ? 'T' : 'R');
        if (fail_rx_begin && context.runtime.mode == lhal::v2::bus::OperationMode::Rx) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        return {};
    }

    lhal::v2::result_t<void> endOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        auto result = [&]() -> lhal::v2::result_t<void> {
            last_owner = operationOwner(context);
            ++end_count;
            lifecycle_order.push_back(context.runtime.mode == lhal::v2::bus::OperationMode::Tx ? 't' : 'r');
            if (fail_end) {
                return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    lhal::v2::result_t<size_t> writeBackend(lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context,
                                            lhal::v2::data::Source* tx, size_t len) override
    {
        last_owner = operationOwner(context);
        last_cfg   = context.config;
        if (fail_write) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        if (len > max_write) {
            len = max_write;
        }
        size_t done = 0;
        while (tx != nullptr && !tx->eof() && done < len) {
            auto span = tx->peek(len - done);
            if (!span.has_value()) {
                return lhal::v2::make_unexpected(span.error());
            }
            if (span.value().size == 0) {
                break;
            }
            tx_recorded.insert(tx_recorded.end(), span.value().data, span.value().data + span.value().size);
            auto advanced = tx->advance(span.value().size);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
            done += span.value().size;
        }
        call_order.push_back('w');
        return done;
    }

    lhal::v2::result_t<size_t> writableBytesBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        last_owner = operationOwner(context);
        last_cfg   = context.config;
        ++writable_calls;
        return stub_writable;
    }

    lhal::v2::result_t<size_t> readBackend(lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context,
                                           lhal::v2::data::Sink* rx, size_t len) override
    {
        last_owner  = operationOwner(context);
        last_cfg    = context.config;
        size_t done = 0;
        while (rx != nullptr && !rx->closed() && done < len && !rx_queue.empty()) {
            auto span = rx->reserve(len - done);
            if (!span.has_value()) {
                return lhal::v2::make_unexpected(span.error());
            }
            if (span.value().size == 0) {
                break;
            }
            size_t count = span.value().size;
            if (count > rx_queue.size()) {
                count = rx_queue.size();
            }
            for (size_t i = 0; i < count; ++i) {
                span.value().data[i] = rx_queue[i];
            }
            rx_queue.erase(rx_queue.begin(),
                           rx_queue.begin() + static_cast<std::vector<uint8_t>::difference_type>(count));
            auto committed = rx->commit(count);
            if (!committed.has_value()) {
                return lhal::v2::make_unexpected(committed.error());
            }
            done += count;
        }
        call_order.push_back('r');
        return done;
    }

    lhal::v2::result_t<size_t> readableBytesBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        last_owner = operationOwner(context);
        last_cfg   = context.config;
        ++readable_calls;
        return rx_queue.size();
    }

    std::vector<uint8_t> tx_recorded;
    std::vector<uint8_t> rx_queue;
    std::vector<char> call_order;
    std::vector<char> lifecycle_order;
    lhal::v2::bus::IAccessor* last_owner = nullptr;
    lhal::v2::i2s::AccessConfig last_cfg{};
    size_t stub_writable  = 1024;
    size_t begin_count    = 0;
    size_t end_count      = 0;
    size_t writable_calls = 0;
    size_t readable_calls = 0;
    bool fail_rx_begin    = false;
    bool fail_write       = false;
    bool fail_end         = false;
    size_t max_write      = static_cast<size_t>(-1);
};

class InspectableI2sAccessor : public lhal::v2::bus::IAccessor {
public:
    InspectableI2sAccessor(StubIBus& bus, const lhal::v2::i2s::AccessConfig& config = lhal::v2::i2s::AccessConfig{})
        : lhal::v2::bus::IAccessor{bus}, _typed_bus{bus}, _context{makeOperationContext(config)}
    {
    }

    const lhal::v2::i2s::AccessConfig& getConfig() const override
    {
        return _context.config;
    }

    lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context()
    {
        return _context;
    }

    lhal::v2::result_t<void> begin(lhal::v2::bus::OperationMode mode)
    {
        _channel = mode == lhal::v2::bus::OperationMode::Tx ? lhal::v2::i2s::Channel::Tx : lhal::v2::i2s::Channel::Rx;
        return _beginOperationAccess(
            _context, ::lhal::v2::bus::WaitFor::us(0), mode,
            [&](uint32_t) { return _typed_bus.lockFor(*this, _channel); },
            [&] { return _typed_bus.unlockFor(*this, _channel); },
            [&](auto& context) { return _typed_bus.beginOperation(context); });
    }

    lhal::v2::result_t<void> end()
    {
        return _endOperationAccess(
            _context, 0, [&](auto& context) { return _typed_bus.endOperation(context); },
            [&] { return _typed_bus.unlockFor(*this, _channel); });
    }

private:
    StubIBus& _typed_bus;
    lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig> _context;
    lhal::v2::i2s::Channel _channel = lhal::v2::i2s::Channel::Tx;
};

}  // namespace

TEST(I2SCheckedFacade, RejectsInactiveEndedWrongBusAndWrongAccessorContexts)
{
    namespace bus   = lhal::v2::bus;
    namespace error = lhal::v2::error;
    namespace i2s   = lhal::v2::i2s;

    StubIBus first_bus;
    StubIBus second_bus;
    InspectableI2sAccessor tx{first_bus};
    InspectableI2sAccessor rx{first_bus};
    InspectableI2sAccessor other{first_bus};

    auto inactive_write = first_bus.write(tx.context(), nullptr, 0);
    ASSERT_FALSE(inactive_write.has_value());
    EXPECT_EQ(inactive_write.error(), error::error_t::INVALID_STATE);
    auto inactive_writable = first_bus.writableBytes(tx.context());
    ASSERT_FALSE(inactive_writable.has_value());
    EXPECT_EQ(inactive_writable.error(), error::error_t::INVALID_STATE);
    auto inactive_read = first_bus.read(rx.context(), nullptr, 0);
    ASSERT_FALSE(inactive_read.has_value());
    EXPECT_EQ(inactive_read.error(), error::error_t::INVALID_STATE);

    tx.context().runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::Tx);
    ASSERT_RESULT_OK(first_bus.lockFor(other, i2s::Channel::Tx));
    auto wrong_accessor = first_bus.beginOperation(tx.context());
    ASSERT_FALSE(wrong_accessor.has_value());
    EXPECT_EQ(wrong_accessor.error(), error::error_t::INVALID_STATE);
    ASSERT_RESULT_OK(first_bus.unlockFor(other, i2s::Channel::Tx));

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    ASSERT_RESULT_OK(rx.begin(bus::OperationMode::Rx));
    auto wrong_bus_readable = second_bus.readableBytes(rx.context());
    ASSERT_FALSE(wrong_bus_readable.has_value());
    EXPECT_EQ(wrong_bus_readable.error(), error::error_t::INVALID_STATE);
    auto wrong_bus_transfer = second_bus.transfer(tx.context(), rx.context(), nullptr, 0, nullptr, 0);
    ASSERT_FALSE(wrong_bus_transfer.has_value());
    EXPECT_EQ(wrong_bus_transfer.error(), error::error_t::INVALID_STATE);
    ASSERT_RESULT_OK(rx.end());
    ASSERT_RESULT_OK(tx.end());

    auto ended_read = first_bus.read(rx.context(), nullptr, 0);
    ASSERT_FALSE(ended_read.has_value());
    EXPECT_EQ(ended_read.error(), error::error_t::INVALID_STATE);
    EXPECT_TRUE(first_bus.call_order.empty());
    EXPECT_EQ(first_bus.writable_calls, 0u);
    EXPECT_EQ(first_bus.readable_calls, 0u);
}

TEST(I2SCheckedFacade, RejectsCorruptRuntimeAndRecoversBothSlotsAndLocks)
{
    namespace bus   = lhal::v2::bus;
    namespace error = lhal::v2::error;

    StubIBus i2s_bus;
    InspectableI2sAccessor tx{i2s_bus};
    InspectableI2sAccessor rx{i2s_bus};

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    const auto registered_generation = tx.context().runtime.generation;
    ++tx.context().runtime.generation;
    auto stale = i2s_bus.writableBytes(tx.context());
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::INVALID_STATE);
    auto stale_end = tx.end();
    ASSERT_FALSE(stale_end.has_value());
    EXPECT_EQ(stale_end.error(), error::error_t::INVALID_STATE);
    EXPECT_FALSE(tx.inAccess());

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    EXPECT_GT(tx.context().runtime.generation, registered_generation);
    ASSERT_RESULT_OK(rx.begin(bus::OperationMode::Rx));
    rx.context().runtime.mode = bus::OperationMode::Tx;
    auto wrong_mode           = i2s_bus.readableBytes(rx.context());
    ASSERT_FALSE(wrong_mode.has_value());
    EXPECT_EQ(wrong_mode.error(), error::error_t::INVALID_STATE);
    auto wrong_mode_end = rx.end();
    ASSERT_FALSE(wrong_mode_end.has_value());
    EXPECT_EQ(wrong_mode_end.error(), error::error_t::INVALID_STATE);
    EXPECT_FALSE(rx.inAccess());
    ASSERT_RESULT_OK(tx.end());

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    ASSERT_RESULT_OK(rx.begin(bus::OperationMode::Rx));
    auto recovered = i2s_bus.transfer(tx.context(), rx.context(), nullptr, 0, nullptr, 0);
    ASSERT_TRUE(recovered.has_value()) << "err=" << error::toString(recovered.error());
    EXPECT_EQ(recovered->tx, 0u);
    EXPECT_EQ(recovered->rx, 0u);
    ASSERT_RESULT_OK(rx.end());
    ASSERT_RESULT_OK(tx.end());
}

// -------------------------------------------------------------------------
// IBusConfig defaults
// -------------------------------------------------------------------------
TEST(IBusConfig, DefaultCtorSetsI2SKind)
{
    lhal::v2::i2s::IBusConfig cfg;
    EXPECT_EQ(cfg.getBusKind(), lhal::v2::types::bus_kind_t::I2S);
    EXPECT_EQ(cfg.pin_bclk, -1);
    EXPECT_EQ(cfg.pin_ws, -1);
    EXPECT_EQ(cfg.pin_dout, -1);
    EXPECT_EQ(cfg.tx_buffer_size, 8192u);
}

// -------------------------------------------------------------------------
// IBus base defaults fail closed as UNSUPPORTED.
// -------------------------------------------------------------------------
TEST(IBus, BaseDefaultWriteReturnsUnsupported)
{
    lhal::v2::i2s::IBus bus;
    lhal::v2::i2s::TxAccessor accessor{bus, lhal::v2::i2s::AccessConfig{}};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{}};
    auto result = accessor.write(src, 0);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::UNSUPPORTED);
}

TEST(IBus, BaseDefaultWritableBytesReturnsUnsupported)
{
    lhal::v2::i2s::IBus bus;
    lhal::v2::i2s::TxAccessor accessor{bus, lhal::v2::i2s::AccessConfig{}};
    auto result = accessor.writableBytes();
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::UNSUPPORTED);
}

// -------------------------------------------------------------------------
// TxAccessor forwards writes to bus
// -------------------------------------------------------------------------
TEST(TxAccessor, WriteConstDataSpanForwardsTobus)
{
    StubIBus bus;
    lhal::v2::i2s::AccessConfig cfg{};
    cfg.sample_rate_hz = 44100;
    lhal::v2::i2s::TxAccessor acc{bus, cfg};

    const uint8_t payload[] = {0x01, 0x02, 0x03, 0x04};
    auto result             = acc.write(lhal::v2::data::ConstDataSpan{payload, sizeof(payload)});
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(payload));
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.tx_recorded[0], 0x01u);
    EXPECT_EQ(bus.tx_recorded[3], 0x04u);
    EXPECT_EQ(bus.last_owner, &acc);
    EXPECT_EQ(bus.last_cfg.sample_rate_hz, 44100u);
}

TEST(TxAccessor, WriteRawPtrForwardsTobus)
{
    StubIBus bus;
    lhal::v2::i2s::AccessConfig cfg{};
    lhal::v2::i2s::TxAccessor acc{bus, cfg};

    const uint8_t payload[] = {0xAA, 0xBB};
    auto result             = acc.write(payload, sizeof(payload));
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(payload));
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.tx_recorded[0], 0xAAu);
    EXPECT_EQ(bus.tx_recorded[1], 0xBBu);
}

TEST(TxAccessor, WriteSourceForwardsTobus)
{
    StubIBus bus;
    lhal::v2::i2s::AccessConfig cfg{};
    lhal::v2::i2s::TxAccessor acc{bus, cfg};

    const uint8_t payload[] = {0x10, 0x20, 0x30};
    lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}};
    auto result = acc.write(src, sizeof(payload));
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(payload));
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.tx_recorded[1], 0x20u);
}

TEST(TxAccessor, ActiveAccessBorrowsLifecycleAndTracksEachWrite)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};

    ASSERT_RESULT_OK(tx.beginAccess());
    const uint8_t a[] = {0x01, 0x02};
    const uint8_t b[] = {0x03, 0x04, 0x05};
    auto wa           = tx.write(a, sizeof(a));
    ASSERT_TRUE(wa.has_value()) << "err=" << lhal::v2::error::toString(wa.error());
    auto wb = tx.write(b, sizeof(b));
    ASSERT_TRUE(wb.has_value()) << "err=" << lhal::v2::error::toString(wb.error());

    ASSERT_RESULT_OK(tx.endAccess());
    EXPECT_EQ(bus.begin_count, 1u);
    EXPECT_EQ(bus.end_count, 1u);
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->transfer_id, 2u);
    EXPECT_EQ(status->totals.tx, sizeof(b));
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Complete);
}

TEST(TxAccessor, AccessIsNonNestingAndExcludesSameDirection)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};
    lhal::v2::i2s::TxAccessor other{bus, lhal::v2::i2s::AccessConfig{}};

    ASSERT_RESULT_OK(tx.beginAccess());
    auto nested = tx.beginAccess();
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_TRUE(tx.inAccess());

    auto blocked = other.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(blocked.has_value());
    EXPECT_EQ(blocked.error(), lhal::v2::error::error_t::INVALID_STATE);

    ASSERT_RESULT_OK(tx.endAccess());
    EXPECT_FALSE(tx.inAccess());

    ASSERT_RESULT_OK(other.beginAccess(::lhal::v2::bus::WaitFor::ms(0)));
    ASSERT_RESULT_OK(other.endAccess());
}

TEST(I2sAccessor, CombinedAccessOrdersChildrenAndRollsBackRxFailure)
{
    StubIBus bus;
    lhal::v2::i2s::Accessor both{bus, lhal::v2::i2s::AccessConfig{}};
    ASSERT_RESULT_OK(both.beginAccess());
    ASSERT_RESULT_OK(both.endAccess());
    EXPECT_EQ(bus.lifecycle_order, (std::vector<char>{'T', 'R', 'r', 't'}));

    StubIBus failing_bus;
    failing_bus.fail_rx_begin = true;
    lhal::v2::i2s::Accessor failing{failing_bus, lhal::v2::i2s::AccessConfig{}};
    auto begun = failing.beginAccess();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::IO_ERROR);
    EXPECT_FALSE(failing.inAccess());
    EXPECT_EQ(failing_bus.lifecycle_order, (std::vector<char>{'T', 'R', 't'}));
}

TEST(TxAccessor, StandaloneWriteSugarStillWorks)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};

    const uint8_t payload[] = {0xAA, 0xBB};
    auto result             = tx.write(payload, sizeof(payload));
    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result.value(), sizeof(payload));
    EXPECT_FALSE(tx.inAccess());
    EXPECT_EQ(bus.begin_count, 1u);
    EXPECT_EQ(bus.end_count, 1u);
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
}

TEST(TxAccessor, EndFailurePreservesStreamCommitAndAllowsNextAccess)
{
    StubIBus bus;
    bus.fail_end = true;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};
    const uint8_t payload[]          = {0xA0, 0xA1, 0xA2};
    uint8_t scratch[sizeof(payload)] = {};
    lhal::v2::data::StreamSink sink{tx, lhal::v2::data::DataSpan{scratch, sizeof(scratch)}};

    auto reserved = sink.reserve(sizeof(payload));
    ASSERT_TRUE(reserved.has_value());
    std::memcpy(reserved->data, payload, sizeof(payload));
    auto committed = sink.commit(sizeof(payload));
    ASSERT_TRUE(committed.has_value()) << lhal::v2::error::toString(committed.error());
    EXPECT_EQ(bus.tx_recorded, std::vector<uint8_t>(payload, payload + sizeof(payload)));

    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, sizeof(payload));
    EXPECT_EQ(status->error, lhal::v2::error::error_t::OK);
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Complete);

    bus.fail_end         = false;
    const uint8_t next[] = {0xB0};
    auto next_write      = tx.write(next, sizeof(next));
    ASSERT_TRUE(next_write.has_value()) << lhal::v2::error::toString(next_write.error());
    EXPECT_EQ(tx.partialWriteAccepted(), 0u);
}

TEST(TxAccessor, LastTransferStatusDistinguishesPartialAndAborted)
{
    StubIBus bus;
    bus.max_write = 1;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};
    const uint8_t payload[] = {0xAA, 0xBB};
    auto partial            = tx.write(payload, sizeof(payload));
    ASSERT_TRUE(partial.has_value());
    auto partial_status = tx.getLastTransferStatus();
    ASSERT_TRUE(partial_status.has_value());
    EXPECT_EQ(partial_status->completion, lhal::v2::bus::CompletionLevel::Partial);
    EXPECT_EQ(partial_status->totals.tx, 1u);

    bus.fail_write = true;
    auto failed    = tx.write(payload, sizeof(payload));
    ASSERT_FALSE(failed.has_value());
    auto failed_status = tx.getLastTransferStatus();
    ASSERT_TRUE(failed_status.has_value());
    EXPECT_EQ(failed_status->transfer_id, partial_status->transfer_id + 1);
    EXPECT_EQ(failed_status->completion, lhal::v2::bus::CompletionLevel::Aborted);
    EXPECT_EQ(failed_status->error, lhal::v2::error::error_t::IO_ERROR);
}

TEST(I2sAccessor, TxAndRxAccessCanBeActiveIndependently)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};
    lhal::v2::i2s::RxAccessor rx{bus, lhal::v2::i2s::AccessConfig{}};
    ASSERT_RESULT_OK(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)));
    ASSERT_RESULT_OK(rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)));
    EXPECT_TRUE(tx.inAccess());
    EXPECT_TRUE(rx.inAccess());
    ASSERT_RESULT_OK(rx.endAccess());
    ASSERT_RESULT_OK(tx.endAccess());
}

TEST(I2sAccessor, ConcurrentIndependentChannelEndDoesNotCrossReadSlots)
{
    for (size_t iteration = 0; iteration < 64; ++iteration) {
        lhal::v2::i2s::IBus bus;
        lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};
        lhal::v2::i2s::RxAccessor rx{bus, lhal::v2::i2s::AccessConfig{}};
        ASSERT_RESULT_OK(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)));
        ASSERT_RESULT_OK(rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)));

        std::atomic<unsigned> ready{0};
        std::atomic<bool> go{false};
        bool tx_ok = false;
        bool rx_ok = false;
        std::thread tx_end([&] {
            ready.fetch_add(1, std::memory_order_release);
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            tx_ok = tx.endAccess().has_value();
        });
        std::thread rx_end([&] {
            ready.fetch_add(1, std::memory_order_release);
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            rx_ok = rx.endAccess().has_value();
        });
        while (ready.load(std::memory_order_acquire) != 2) {
            std::this_thread::yield();
        }
        go.store(true, std::memory_order_release);
        tx_end.join();
        rx_end.join();
        EXPECT_TRUE(tx_ok);
        EXPECT_TRUE(rx_ok);
    }
}

class ReportingEndI2sBus : public lhal::v2::i2s::IBus {
public:
    lhal::v2::bus::EndState ending        = lhal::v2::bus::EndState::Unknown;
    lhal::v2::error::error_t ending_error = lhal::v2::error::error_t::OK;

protected:
    lhal::v2::result_t<void> endOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        context.runtime.ending       = ending;
        context.runtime.ending_error = ending_error;
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::TIMEOUT_ERROR);
    }
};

TEST(I2sAccessor, EndAccessProjectsOperationAndTerminationToOneError)
{
    namespace bus = lhal::v2::bus;
    namespace i2s = lhal::v2::i2s;
    using E       = lhal::v2::error::error_t;
    for (auto ending : {bus::EndState::Unknown, bus::EndState::Released, bus::EndState::Stuck}) {
        for (auto error : {E::OK, E::IO_ERROR, E::TIMEOUT_ERROR}) {
            ReportingEndI2sBus backend;
            i2s::TxAccessor tx{backend, i2s::AccessConfig{}};
            i2s::RxAccessor rx{backend, i2s::AccessConfig{}};
            backend.ending       = ending;
            backend.ending_error = error;
            ASSERT_RESULT_OK(tx.beginAccess());
            ASSERT_RESULT_OK(rx.beginAccess());
            auto tx_end = tx.endAccess();
            auto rx_end = rx.endAccess();
            for (auto result : {tx_end, rx_end}) {
                ASSERT_FALSE(result.has_value());
                EXPECT_EQ(result.error(), E::TIMEOUT_ERROR);
            }
        }
    }
}

TEST(TxAccessor, EndAccessOutsideAccessIsInvalidState)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor tx{bus, lhal::v2::i2s::AccessConfig{}};

    auto ended = tx.endAccess();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultOperation(ended), lhal::v2::error::error_t::INVALID_STATE);
}

TEST(RxAccessor, ActiveAccessTracksLastReadOnly)
{
    StubIBus bus;
    bus.rx_queue = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4};
    lhal::v2::i2s::RxAccessor rx{bus, lhal::v2::i2s::AccessConfig{}};

    ASSERT_RESULT_OK(rx.beginAccess());
    uint8_t first[2]  = {};
    uint8_t second[3] = {};
    auto ra           = rx.read(first, sizeof(first));
    ASSERT_TRUE(ra.has_value()) << "err=" << lhal::v2::error::toString(ra.error());
    auto rb = rx.read(second, sizeof(second));
    ASSERT_TRUE(rb.has_value()) << "err=" << lhal::v2::error::toString(rb.error());

    ASSERT_RESULT_OK(rx.endAccess());
    auto status = rx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->transfer_id, 2u);
    EXPECT_EQ(status->totals.rx, sizeof(second));
    EXPECT_EQ(first[0], 0xA0);
    EXPECT_EQ(second[2], 0xA4);
}

TEST(RxAccessor, StandaloneReadSugarStillWorks)
{
    StubIBus bus;
    bus.rx_queue = {0x55, 0x66};
    lhal::v2::i2s::RxAccessor rx{bus, lhal::v2::i2s::AccessConfig{}};

    uint8_t dst[2] = {};
    auto result    = rx.read(dst, sizeof(dst));
    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result.value(), sizeof(dst));
    EXPECT_EQ(dst[0], 0x55);
    EXPECT_EQ(dst[1], 0x66);
    EXPECT_FALSE(rx.inAccess());
}

TEST(RxAccessor, EndAccessOutsideAccessIsInvalidState)
{
    StubIBus bus;
    lhal::v2::i2s::RxAccessor rx{bus, lhal::v2::i2s::AccessConfig{}};

    auto ended = rx.endAccess();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultOperation(ended), lhal::v2::error::error_t::INVALID_STATE);
}

TEST(Accessor, WriteAndReadSugarsPublishCombinedLastStatus)
{
    StubIBus bus;
    bus.rx_queue = {0x31, 0x32};
    lhal::v2::i2s::Accessor accessor{bus, lhal::v2::i2s::AccessConfig{}};

    const uint8_t tx[] = {0x11, 0x12, 0x13};
    ASSERT_RESULT_OK(accessor.write(tx, sizeof(tx)));
    auto tx_status = accessor.getLastTransferStatus();
    ASSERT_TRUE(tx_status.has_value());
    EXPECT_EQ(tx_status->totals.tx, sizeof(tx));
    EXPECT_EQ(tx_status->totals.rx, 0u);

    uint8_t rx[2] = {};
    ASSERT_RESULT_OK(accessor.read(rx, sizeof(rx)));
    auto rx_status = accessor.getLastTransferStatus();
    ASSERT_TRUE(rx_status.has_value());
    EXPECT_GT(rx_status->transfer_id, tx_status->transfer_id);
    EXPECT_EQ(rx_status->totals.tx, 0u);
    EXPECT_EQ(rx_status->totals.rx, sizeof(rx));
}

TEST(IBus, DefaultTransferComposesWriteThenRead)
{
    StubIBus bus;
    bus.rx_queue = {0x41, 0x42, 0x43, 0x44};
    lhal::v2::i2s::AccessConfig cfg{};
    cfg.sample_rate_hz = 22050;
    lhal::v2::i2s::Accessor dev{bus, cfg};

    const uint8_t tx[] = {0x90, 0x91};
    uint8_t rx[4]      = {};
    auto result = dev.transfer(lhal::v2::data::ConstDataSpan{tx, sizeof(tx)}, lhal::v2::data::DataSpan{rx, sizeof(rx)});

    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result->tx, sizeof(tx));
    EXPECT_EQ(result->rx, sizeof(rx));
    ASSERT_EQ(bus.call_order.size(), 2u);
    EXPECT_EQ(bus.call_order[0], 'w');
    EXPECT_EQ(bus.call_order[1], 'r');
    EXPECT_EQ(bus.tx_recorded, std::vector<uint8_t>(tx, tx + sizeof(tx)));
    EXPECT_EQ(rx[0], 0x41);
    EXPECT_EQ(rx[3], 0x44);
    EXPECT_EQ(bus.last_cfg.sample_rate_hz, 22050u);
}

// All three write overloads must produce the same byte sequence.
TEST(TxAccessor, WriteOverloadsAreEquivalent)
{
    const uint8_t payload[] = {0xDE, 0xAD};

    // via ConstDataSpan
    {
        StubIBus bus;
        lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};
        acc.write(lhal::v2::data::ConstDataSpan{payload, sizeof(payload)});
        ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
        EXPECT_EQ(bus.tx_recorded[0], 0xDEu);
    }
    // via raw pointer
    {
        StubIBus bus;
        lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};
        acc.write(payload, sizeof(payload));
        ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
        EXPECT_EQ(bus.tx_recorded[0], 0xDEu);
    }
    // via Source
    {
        StubIBus bus;
        lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};
        lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}};
        acc.write(src, sizeof(payload));
        ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
        EXPECT_EQ(bus.tx_recorded[0], 0xDEu);
    }
}

// -------------------------------------------------------------------------
// writableBytes forwarding
// -------------------------------------------------------------------------
TEST(TxAccessor, WritableBytesForwardsTobus)
{
    StubIBus bus;
    bus.stub_writable = 2048;
    lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};

    auto result = acc.writableBytes();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), 2048u);
    EXPECT_EQ(bus.last_owner, &acc);
}

// -------------------------------------------------------------------------
// setConfig rejects inside access, applies outside
// -------------------------------------------------------------------------
TEST(TxAccessor, SetConfigRejectsInsideAccess)
{
    StubIBus bus;
    lhal::v2::i2s::AccessConfig cfg{};
    lhal::v2::i2s::TxAccessor acc{bus, cfg};

    // Acquire the lock explicitly so inAccess() is true.
    ASSERT_TRUE(acc.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    cfg.sample_rate_hz = 48000;
    auto result        = acc.setConfig(cfg);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::INVALID_STATE);
    ASSERT_TRUE(acc.endAccess().has_value());
}

TEST(TxAccessor, SetConfigAppliedOutsideAccess)
{
    StubIBus bus;
    lhal::v2::i2s::AccessConfig cfg{};
    cfg.sample_rate_hz = 44100;
    lhal::v2::i2s::TxAccessor acc{bus, cfg};

    lhal::v2::i2s::AccessConfig new_cfg{};
    new_cfg.sample_rate_hz = 48000;
    ASSERT_TRUE(acc.setConfig(new_cfg).has_value());

    // write so the cfg is forwarded to the stub
    const uint8_t dummy[] = {0};
    acc.write(dummy, sizeof(dummy));
    EXPECT_EQ(bus.last_cfg.sample_rate_hz, 48000u);
}

// -------------------------------------------------------------------------
// Lock ownership: accessor passes itself as owner to the bus
// -------------------------------------------------------------------------
TEST(TxAccessor, WritePassesAccessorAsOwner)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};

    const uint8_t d[] = {0xFF};
    acc.write(d, sizeof(d));
    EXPECT_EQ(bus.last_owner, &acc);
}

// -------------------------------------------------------------------------
// Bus contention: second accessor while first holds access
// -------------------------------------------------------------------------
TEST(IBus, SecondAccessorTimesOutWhileFirstHoldsLock)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor acc1{bus, lhal::v2::i2s::AccessConfig{}};
    lhal::v2::i2s::TxAccessor acc2{bus, lhal::v2::i2s::AccessConfig{}};

    ASSERT_TRUE(acc1.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());

    auto result = acc2.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::INVALID_STATE);

    ASSERT_TRUE(acc1.endAccess().has_value());
}

// -------------------------------------------------------------------------
// getBus returns the same bus object
// -------------------------------------------------------------------------
TEST(TxAccessor, GetIBusReturnsSameBus)
{
    StubIBus bus;
    lhal::v2::i2s::TxAccessor acc{bus, lhal::v2::i2s::AccessConfig{}};
    EXPECT_EQ(&acc.getBus(), &bus);
}

class CompositeBudgetBus : public StubIBus {
public:
    bool rx_wait_forever = false;
    uint64_t tx_start = 0, rx_start = 0;
    lhal::v2::bus::OperationRuntime *tx_runtime = nullptr, *rx_runtime = nullptr;
    void capture()
    {
        ASSERT_NE(tx_runtime, nullptr);
        ASSERT_NE(rx_runtime, nullptr);
        rx_wait_forever = rx_runtime->budget.forever();
        tx_start        = tx_runtime->started_us;
        rx_start        = rx_runtime->started_us;
    }
    lhal::v2::result_t<void> beginOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::i2s::AccessConfig>& context) override
    {
        if (context.runtime.mode == lhal::v2::bus::OperationMode::Rx)
            rx_runtime = &context.runtime;
        else
            tx_runtime = &context.runtime;
        return StubIBus::beginOperationBackend(context);
    }
};

TEST(CompositeAccessBudget, TransferDoesNotSpendAnIoBudgetOnChannelAcquisition)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::i2s;
    CompositeBudgetBus backend;
    backend.rx_queue = {0x42};
    io::AccessConfig tx_cfg{};
    io::AccessConfig rx_cfg{};
    io::Accessor combined{backend, tx_cfg};
    ASSERT_RESULT_OK(combined.rx().setConfig(rx_cfg));
    std::promise<bool> ready;
    auto held = ready.get_future();
    std::promise<void> release;
    auto freed              = release.get_future();
    auto holder             = std::async(std::launch::async, [&] {
        io::TxAccessor owner{backend, tx_cfg};
        auto begun = owner.beginAccess(bus::WaitFor::ms(500));
        ready.set_value(begun.has_value());
        if (!begun.has_value()) {
            return false;
        }
        (void)freed.wait_for(std::chrono::seconds(2));
        return owner.endAccess().has_value();
    });
    const bool holder_ready = held.get();
    std::promise<void> starting;
    auto started  = starting.get_future();
    auto transfer = std::async(std::launch::async, [&] {
        const uint8_t byte = 0x12;
        uint8_t received   = 0;
        lhal::v2::data::MemorySource src{lhal::v2::data::ConstDataSpan{&byte, 1}};
        lhal::v2::data::MemorySink dst{lhal::v2::data::DataSpan{&received, 1}};
        starting.set_value();
        return combined.transfer(src, 1, dst, 1);
    });
    (void)started.wait_for(std::chrono::seconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto released_at = lhal::v2::service::sharedNowUs();
    release.set_value();
    const bool holder_ok = holder.get();
    const auto result    = transfer.get();
    EXPECT_TRUE(holder_ready);
    EXPECT_TRUE(holder_ok);
    ASSERT_TRUE(result.has_value()) << lhal::v2::error::toString(result.error());
    backend.capture();
    EXPECT_TRUE(backend.rx_wait_forever);
    EXPECT_GE(backend.tx_start, released_at);
    EXPECT_LE(backend.tx_start, backend.rx_start);
}

TEST(CompositeAccessBudget, BothChannelsHaveNoLocalIoDeadline)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::i2s;
    CompositeBudgetBus backend;
    io::Accessor accessor{backend, io::AccessConfig{}};
    ASSERT_TRUE(accessor.rx().setConfig(io::AccessConfig{}).has_value());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    backend.capture();
    EXPECT_TRUE(backend.rx_wait_forever);
    EXPECT_LE(backend.tx_start, backend.rx_start);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

TEST(CompositeAccessBudget, OwnRxIsRejectedBeforeWaitingForAnotherTasksTx)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::i2s;
    StubIBus backend;
    io::AccessConfig cfg{};
    io::RxAccessor own_rx{backend, cfg};
    io::Accessor combined{backend, cfg};
    auto rx = own_rx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(rx.has_value()) << lhal::v2::error::toString(rx.error());
    std::promise<bool> ready;
    auto held = ready.get_future();
    std::promise<void> release;
    auto freed              = release.get_future();
    auto holder             = std::async(std::launch::async, [&] {
        io::TxAccessor tx{backend, cfg};
        auto acquired = tx.beginAccess(bus::WaitFor::ms(0));
        ready.set_value(acquired.has_value());
        if (!acquired.has_value()) return false;
        (void)freed.wait_for(std::chrono::seconds(1));
        return tx.endAccess().has_value();
    });
    const bool holder_ready = held.get();
    const auto start        = std::chrono::steady_clock::now();
    auto duplicate          = combined.beginAccess();
    const auto elapsed      = std::chrono::steady_clock::now() - start;
    release.set_value();
    EXPECT_TRUE(holder.get());
    EXPECT_TRUE(own_rx.endAccess().has_value());
    EXPECT_TRUE(holder_ready);
    EXPECT_FALSE(duplicate.has_value());
    EXPECT_EQ(duplicate.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_LT(elapsed, std::chrono::milliseconds(100));
}

TEST(I2sAccessorNullSpan, RejectsNonEmptyNullSpanBeforeAccess)
{
    namespace data  = lhal::v2::data;
    namespace error = lhal::v2::error;
    namespace io    = lhal::v2::i2s;
    StubIBus backend;
    io::AccessConfig cfg{};
    io::Accessor accessor{backend, cfg};

    auto w = accessor.write(data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(w.has_value());
    EXPECT_EQ(w.error(), error::error_t::INVALID_ARGUMENT);

    auto r = accessor.read(data::DataSpan{nullptr, 4});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT);

    auto t_tx = accessor.transfer(data::ConstDataSpan{nullptr, 4}, {});
    ASSERT_FALSE(t_tx.has_value());
    EXPECT_EQ(t_tx.error(), error::error_t::INVALID_ARGUMENT);

    auto t_rx = accessor.transfer({}, data::DataSpan{nullptr, 4});
    ASSERT_FALSE(t_rx.has_value());
    EXPECT_EQ(t_rx.error(), error::error_t::INVALID_ARGUMENT);
}

TEST(I2sAccessor, ZeroLengthTransferRecordsCompleteStatus)
{
    StubIBus bus;
    lhal::v2::i2s::Accessor accessor{bus, lhal::v2::i2s::AccessConfig{}};

    auto result = accessor.transfer(lhal::v2::data::ConstDataSpan{}, lhal::v2::data::DataSpan{});
    ASSERT_TRUE(result.has_value()) << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result->tx, 0u);
    EXPECT_EQ(result->rx, 0u);
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << lhal::v2::error::toString(status.error());
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Complete);
}

TEST(I2sAccessor, NullSpanWriteClearsPreviousAcceptedCount)
{
    StubIBus bus;
    lhal::v2::i2s::Accessor accessor{bus, lhal::v2::i2s::AccessConfig{}};

    const uint8_t payload[] = {0x11, 0x22};
    ASSERT_RESULT_OK(accessor.write(payload, sizeof(payload)));

    auto rejected = accessor.write(lhal::v2::data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(accessor.tx().partialWriteAccepted(), 0u);
}

TEST(I2sAccessor, FailedTxOnlyTransferReportsZeroForUnusedRx)
{
    StubIBus bus;
    bus.rx_queue = {0x31, 0x32};
    lhal::v2::i2s::Accessor accessor{bus, lhal::v2::i2s::AccessConfig{}};

    uint8_t rx[2] = {};
    ASSERT_RESULT_OK(accessor.read(rx, sizeof(rx)));

    bus.fail_write          = true;
    const uint8_t payload[] = {0xAA};
    auto failed =
        accessor.transfer(lhal::v2::data::ConstDataSpan{payload, sizeof(payload)}, lhal::v2::data::DataSpan{});
    ASSERT_FALSE(failed.has_value());
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << lhal::v2::error::toString(status.error());
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Aborted);
    EXPECT_EQ(status->totals.rx, 0u);
}
