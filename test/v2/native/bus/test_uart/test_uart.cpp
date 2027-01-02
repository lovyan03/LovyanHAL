#include "support/transfer_result_assert.hpp"
// SPDX-License-Identifier: MIT
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <atomic>
#include <future>
#include <chrono>
#include <cstring>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

#define ASSERT_RESULT_OK(expr)                                                                 \
    do {                                                                                       \
        auto result_ok = (expr);                                                               \
        ASSERT_TRUE(lhal_test_support::resultCompleted(result_ok))                             \
            << "err=" << lhal::v2::error::toString(lhal_test_support::resultError(result_ok)); \
    } while (false)

class RecordingIBus : public lhal::v2::uart::IBus {
public:
    // The fake uses the same portable kind config as production providers.
    lhal::v2::result_t<void> init(const lhal::v2::uart::IBusConfig& config)
    {
        _config = config;
        return {};
    }

    lhal::v2::result_t<void> lockFor(lhal::v2::bus::IAccessor& owner, lhal::v2::uart::Channel channel)
    {
        return lockChannel(owner, channel, 0);
    }

    lhal::v2::result_t<void> unlockFor(lhal::v2::bus::IAccessor& owner, lhal::v2::uart::Channel channel)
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
        lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context) override
    {
        const bool tx = context.runtime.mode == lhal::v2::bus::OperationMode::Tx;
        lifecycle_order.push_back(tx ? 'T' : 'R');
        if ((tx && fail_begin_tx) || (!tx && fail_begin_rx)) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::BUSY);
        }
        tx ? ++active_tx : ++active_rx;
        return {};
    }

    lhal::v2::result_t<void> endOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context) override
    {
        auto result = [&]() -> lhal::v2::result_t<void> {
            const bool tx = context.runtime.mode == lhal::v2::bus::OperationMode::Tx;
            lifecycle_order.push_back(tx ? 't' : 'r');
            tx ? --active_tx : --active_rx;
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    lhal::v2::result_t<size_t> writeBackend(lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context,
                                            lhal::v2::data::Source* tx, size_t len) override
    {
        last_owner  = operationOwner(context);
        last_cfg    = context.config;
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

    lhal::v2::result_t<size_t> readBackend(lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context,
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
        lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context) override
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
    lhal::v2::uart::AccessConfig last_cfg{};
    int active_tx         = 0;
    int active_rx         = 0;
    size_t readable_calls = 0;
    bool fail_begin_tx    = false;
    bool fail_begin_rx    = false;
};

class InspectableUartAccessor : public lhal::v2::bus::IAccessor {
public:
    InspectableUartAccessor(RecordingIBus& bus,
                            const lhal::v2::uart::AccessConfig& config = lhal::v2::uart::AccessConfig{})
        : lhal::v2::bus::IAccessor{bus}, _typed_bus{bus}, _context{makeOperationContext(config)}
    {
    }

    const lhal::v2::uart::AccessConfig& getConfig() const override
    {
        return _context.config;
    }

    lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context()
    {
        return _context;
    }

    lhal::v2::result_t<void> begin(lhal::v2::bus::OperationMode mode)
    {
        _channel = mode == lhal::v2::bus::OperationMode::Tx ? lhal::v2::uart::Channel::Tx : lhal::v2::uart::Channel::Rx;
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
    RecordingIBus& _typed_bus;
    lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig> _context;
    lhal::v2::uart::Channel _channel = lhal::v2::uart::Channel::Tx;
};

class ScriptedStreamingBus : public lhal::v2::uart::Bus_streaming {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::uart::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    bool fail_first                          = false;
    size_t first_count                       = 3;
    lhal::v2::error::error_t following_error = lhal::v2::error::error_t::TIMEOUT_ERROR;
    size_t write_calls                       = 0;

protected:
    lhal::v2::result_t<size_t> rawWrite(const uint8_t*, size_t len, uint32_t) override
    {
        ++write_calls;
        if (fail_first || write_calls > 1) {
            return lhal::v2::make_unexpected(following_error);
        }
        return std::min(first_count, len);
    }

    lhal::v2::result_t<size_t> rawRead(uint8_t*, size_t, uint32_t) override
    {
        return static_cast<size_t>(0);
    }

    lhal::v2::result_t<size_t> rawReadableBytes() override
    {
        return static_cast<size_t>(0);
    }
};

}  // namespace

TEST(UARTCheckedFacade, RejectsInactiveEndedWrongBusAndWrongAccessorContexts)
{
    namespace bus   = lhal::v2::bus;
    namespace error = lhal::v2::error;
    namespace uart  = lhal::v2::uart;

    RecordingIBus first_bus;
    RecordingIBus second_bus;
    InspectableUartAccessor tx{first_bus};
    InspectableUartAccessor rx{first_bus};
    InspectableUartAccessor other{first_bus};

    auto inactive_write = first_bus.write(tx.context(), nullptr, 0);
    ASSERT_FALSE(inactive_write.has_value());
    EXPECT_EQ(inactive_write.error(), error::error_t::INVALID_STATE);
    auto inactive_read = first_bus.read(rx.context(), nullptr, 0);
    ASSERT_FALSE(inactive_read.has_value());
    EXPECT_EQ(inactive_read.error(), error::error_t::INVALID_STATE);

    tx.context().runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::Tx);
    ASSERT_RESULT_OK(first_bus.lockFor(other, uart::Channel::Tx));
    auto wrong_accessor = first_bus.beginOperation(tx.context());
    ASSERT_FALSE(wrong_accessor.has_value());
    EXPECT_EQ(wrong_accessor.error(), error::error_t::INVALID_STATE);
    ASSERT_RESULT_OK(first_bus.unlockFor(other, uart::Channel::Tx));

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    ASSERT_RESULT_OK(rx.begin(bus::OperationMode::Rx));
    auto wrong_bus_write = second_bus.write(tx.context(), nullptr, 0);
    ASSERT_FALSE(wrong_bus_write.has_value());
    EXPECT_EQ(wrong_bus_write.error(), error::error_t::INVALID_STATE);
    auto wrong_bus_transfer = second_bus.transfer(tx.context(), rx.context(), nullptr, 0, nullptr, 0);
    ASSERT_FALSE(wrong_bus_transfer.has_value());
    EXPECT_EQ(wrong_bus_transfer.error(), error::error_t::INVALID_STATE);
    ASSERT_RESULT_OK(rx.end());
    ASSERT_RESULT_OK(tx.end());

    auto ended_readable = first_bus.readableBytes(rx.context());
    ASSERT_FALSE(ended_readable.has_value());
    EXPECT_EQ(ended_readable.error(), error::error_t::INVALID_STATE);
    EXPECT_TRUE(first_bus.call_order.empty());
    EXPECT_EQ(first_bus.readable_calls, 0u);
}

TEST(UARTCheckedFacade, RejectsCorruptRuntimeAndRecoversBothSlotsAndLocks)
{
    namespace bus   = lhal::v2::bus;
    namespace error = lhal::v2::error;

    RecordingIBus uart_bus;
    InspectableUartAccessor tx{uart_bus};
    InspectableUartAccessor rx{uart_bus};

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    const auto registered_generation = tx.context().runtime.generation;
    ++tx.context().runtime.generation;
    auto stale = uart_bus.write(tx.context(), nullptr, 0);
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
    auto wrong_mode           = uart_bus.readableBytes(rx.context());
    ASSERT_FALSE(wrong_mode.has_value());
    EXPECT_EQ(wrong_mode.error(), error::error_t::INVALID_STATE);
    auto wrong_mode_end = rx.end();
    ASSERT_FALSE(wrong_mode_end.has_value());
    EXPECT_EQ(wrong_mode_end.error(), error::error_t::INVALID_STATE);
    EXPECT_FALSE(rx.inAccess());
    ASSERT_RESULT_OK(tx.end());

    ASSERT_RESULT_OK(tx.begin(bus::OperationMode::Tx));
    ASSERT_RESULT_OK(rx.begin(bus::OperationMode::Rx));
    auto recovered = uart_bus.transfer(tx.context(), rx.context(), nullptr, 0, nullptr, 0);
    ASSERT_TRUE(recovered.has_value()) << "err=" << error::toString(recovered.error());
    EXPECT_EQ(recovered->tx, 0u);
    EXPECT_EQ(recovered->rx, 0u);
    ASSERT_RESULT_OK(rx.end());
    ASSERT_RESULT_OK(tx.end());
}

TEST(BusStreamingWrite, ErrorBeforeProgressPropagatesAndKeepsSource)
{
    ScriptedStreamingBus bus;
    lhal::v2::uart::TxAccessor accessor{bus, lhal::v2::uart::AccessConfig{}};
    bus.fail_first          = true;
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    lhal::v2::data::MemorySource src{payload, sizeof(payload)};

    auto result = accessor.write(src, sizeof(payload));
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    auto remaining = src.peek(sizeof(payload));
    ASSERT_TRUE(remaining.has_value());
    EXPECT_EQ(remaining.value().size, sizeof(payload));
}

TEST(BusStreamingWrite, ErrorAfterProgressReturnsAcceptedPrefix)
{
    ScriptedStreamingBus bus;
    lhal::v2::uart::TxAccessor accessor{bus, lhal::v2::uart::AccessConfig{}};
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6};
    lhal::v2::data::MemorySource src{payload, sizeof(payload)};

    auto result = accessor.write(src, sizeof(payload));
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), 3u);
    EXPECT_EQ(bus.write_calls, 2u);
    auto remaining = src.peek(sizeof(payload));
    ASSERT_TRUE(remaining.has_value());
    ASSERT_EQ(remaining.value().size, 3u);
    EXPECT_EQ(remaining.value().data[0], 4u);
}

TEST(BusStreamingWrite, FullBufferWithoutProgressReturnsTimeout)
{
    ScriptedStreamingBus backend;
    backend.first_count = 0;
    lhal::v2::uart::AccessConfig cfg;
    cfg.lock_wait = lhal::v2::bus::WaitFor::ms(0);
    lhal::v2::uart::TxAccessor tx{backend, cfg};
    const uint8_t byte = 1;
    auto result        = tx.write(&byte, 1);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
}

TEST(IBusConfig, DefaultCtorSetsUARTKind)
{
    lhal::v2::uart::IBusConfig cfg;
    EXPECT_EQ(cfg.getBusKind(), lhal::v2::types::bus_kind_t::UART);
    EXPECT_EQ(cfg.pin_tx, -1);
    EXPECT_EQ(cfg.pin_rx, -1);
    EXPECT_EQ(cfg.rx_buffer_size, 256u);
    EXPECT_EQ(cfg.tx_buffer_size, 0u);
}

static_assert(!std::is_constructible_v<lhal::v2::uart::IBusConfig, int, int>);

TEST(IBusConfig, PinSettersCanChainInEitherOrder)
{
    constexpr lhal::v2::uart::IBusConfig a = lhal::v2::uart::IBusConfig{}.setPinTx(17).setPinRx(16);
    constexpr lhal::v2::uart::IBusConfig b = lhal::v2::uart::IBusConfig{}.setPinRx(16).setPinTx(17);
    EXPECT_EQ(a.pin_tx, 17);
    EXPECT_EQ(a.pin_rx, 16);
    EXPECT_EQ(b.pin_tx, 17);
    EXPECT_EQ(b.pin_rx, 16);
}

TEST(IBusConfig, PinSettersKeepTheKindAndTheOtherDefaults)
{
    constexpr lhal::v2::uart::IBusConfig cfg = lhal::v2::uart::IBusConfig{}.setPinTx(17).setPinRx(16);
    EXPECT_EQ(cfg.getBusKind(), lhal::v2::types::bus_kind_t::UART);
    EXPECT_EQ(cfg.pin_rts, -1);
    EXPECT_EQ(cfg.pin_cts, -1);
    EXPECT_EQ(cfg.rx_buffer_size, 256u);
    EXPECT_EQ(cfg.tx_buffer_size, 0u);
}

TEST(Accessor, WriteConsumesSource)
{
    RecordingIBus bus;
    lhal::v2::uart::AccessConfig cfg{};
    cfg.baud_rate = 921600;
    lhal::v2::uart::Accessor dev{bus, cfg};

    const uint8_t payload[] = {0x11, 0x22, 0x33};
    auto result             = dev.write(payload, sizeof(payload));
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(payload));
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.tx_recorded[0], 0x11);
    EXPECT_EQ(bus.tx_recorded[2], 0x33);
    EXPECT_EQ(bus.last_owner, &dev.tx());
    EXPECT_EQ(bus.last_cfg.baud_rate, 921600u);
}

TEST(TxAccessor, ExplicitAccessIsNonNestedAndWritesBorrowIt)
{
    RecordingIBus bus;
    lhal::v2::uart::TxAccessor tx{bus, lhal::v2::uart::AccessConfig{}};

    ASSERT_RESULT_OK(tx.beginAccess());
    auto nested = tx.beginAccess();
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), lhal::v2::error::error_t::INVALID_STATE);
    const uint8_t a[] = {0x01, 0x02};
    const uint8_t b[] = {0x03, 0x04, 0x05};
    ASSERT_RESULT_OK(tx.write(a, sizeof(a)));
    ASSERT_RESULT_OK(tx.write(b, sizeof(b)));
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T'}));
    ASSERT_RESULT_OK(tx.endAccess());
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T', 't'}));
    EXPECT_EQ(bus.tx_recorded.size(), sizeof(a) + sizeof(b));
}

TEST(TxAccessor, StandaloneWriteSugarStillWorks)
{
    RecordingIBus bus;
    lhal::v2::uart::TxAccessor tx{bus, lhal::v2::uart::AccessConfig{}};

    const uint8_t payload[] = {0xAA, 0xBB};
    auto result             = tx.write(payload, sizeof(payload));
    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result.value(), sizeof(payload));
    EXPECT_FALSE(tx.inAccess());
    ASSERT_EQ(bus.tx_recorded.size(), sizeof(payload));
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T', 't'}));
    auto status = tx.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, sizeof(payload));
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Complete);
}

TEST(TxAccessor, BeginFailureDoesNotReplacePreviousTransferStatus)
{
    RecordingIBus bus;
    lhal::v2::uart::TxAccessor tx{bus, lhal::v2::uart::AccessConfig{}};
    const uint8_t payload[] = {0xAA};
    ASSERT_TRUE(tx.write(payload, sizeof(payload)).has_value());
    auto before = tx.getLastTransferStatus();
    ASSERT_TRUE(before.has_value());

    bus.fail_begin_tx = true;
    auto failed       = tx.write(payload, sizeof(payload));
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), lhal::v2::error::error_t::BUSY);
    auto after = tx.getLastTransferStatus();
    ASSERT_TRUE(after.has_value());
    EXPECT_EQ(after->transfer_id, before->transfer_id);
}

TEST(RxAccessor, ReadUntilIncludesTheDelimiter)
{
    RecordingIBus bus;
    bus.rx_queue = {'O', 'K', '\r', '\n', 'X'};  // 'X' belongs to the next line
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::RxAccessor rx{bus, cfg};

    uint8_t line[16] = {};
    auto r           = rx.readUntil('\n', line, sizeof(line));
    ASSERT_TRUE(r.has_value());
    ASSERT_EQ(r.value(), 4u);
    EXPECT_EQ(line[3], '\n');  // delimiter included: complete-line test works
    EXPECT_EQ(std::memcmp(line, "OK\r\n", 4), 0);
    EXPECT_EQ(bus.rx_queue.size(), 1u);  // the next line's byte was not consumed
}

TEST(RxAccessor, ExplicitAccessBorrowsAndLastStatusIsPerRead)
{
    RecordingIBus bus;
    bus.rx_queue = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4};
    lhal::v2::uart::RxAccessor rx{bus, lhal::v2::uart::AccessConfig{}};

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
    EXPECT_EQ(status->totals.rx, sizeof(second));
    EXPECT_EQ(first[0], 0xA0);
    EXPECT_EQ(second[2], 0xA4);
}

TEST(RxAccessor, StandaloneReadSugarStillWorks)
{
    RecordingIBus bus;
    bus.rx_queue = {0x55, 0x66};
    lhal::v2::uart::RxAccessor rx{bus, lhal::v2::uart::AccessConfig{}};

    uint8_t dst[2] = {};
    auto result    = rx.read(dst, sizeof(dst));
    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result.value(), sizeof(dst));
    EXPECT_EQ(dst[0], 0x55);
    EXPECT_EQ(dst[1], 0x66);
    EXPECT_FALSE(rx.inAccess());
}

TEST(RxAccessor, ReadUntilReturnsThePartialLineOnTimeout)
{
    RecordingIBus bus;
    bus.rx_queue = {'$', 'G', 'P'};  // no delimiter arrives
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::RxAccessor rx{bus, cfg};

    uint8_t line[16] = {};
    auto r           = rx.readUntil('\n', line, sizeof(line));
    ASSERT_TRUE(r.has_value());
    ASSERT_EQ(r.value(), 3u);
    EXPECT_NE(line[2], '\n');  // partial: the last byte is not the delimiter
}

TEST(RxAccessor, ReadUntilStopsAtTheBufferBound)
{
    RecordingIBus bus;
    bus.rx_queue = {'1', '2', '3', '4', '\n'};
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::RxAccessor rx{bus, cfg};

    uint8_t line[3] = {};
    auto r          = rx.readUntil('\n', line, sizeof(line));
    ASSERT_TRUE(r.has_value());
    ASSERT_EQ(r.value(), 3u);
    EXPECT_NE(line[2], '\n');  // full buffer, still no delimiter = partial
}

TEST(Accessor, ReadUntilForwardsToTheRxChannel)
{
    RecordingIBus bus;
    bus.rx_queue = {'A', 'T', '\n'};
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::Accessor dev{bus, cfg};

    uint8_t line[8] = {};
    auto r          = dev.readUntil('\n', line, sizeof(line));
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), 3u);
    EXPECT_EQ(bus.last_owner, &dev.rx());
}

TEST(Accessor, ReadFillsSink)
{
    RecordingIBus bus;
    bus.rx_queue = {0xA0, 0xA1, 0xA2};
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::Accessor dev{bus, cfg};

    uint8_t dst[2] = {};
    auto result    = dev.read(dst, sizeof(dst));
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(dst));
    EXPECT_EQ(dst[0], 0xA0);
    EXPECT_EQ(dst[1], 0xA1);
    ASSERT_EQ(bus.rx_queue.size(), 1u);
    EXPECT_EQ(bus.rx_queue[0], 0xA2);
}

TEST(IBus, DefaultTransferComposesWriteThenRead)
{
    RecordingIBus bus;
    bus.rx_queue = {0xB0, 0xB1, 0xB2};
    lhal::v2::uart::AccessConfig cfg{};
    cfg.baud_rate = 460800;
    lhal::v2::uart::Accessor dev{bus, cfg};

    const uint8_t tx[] = {0x10, 0x11, 0x12, 0x13};
    uint8_t rx[3]      = {};
    auto result = dev.transfer(lhal::v2::data::ConstDataSpan{tx, sizeof(tx)}, lhal::v2::data::DataSpan{rx, sizeof(rx)});

    ASSERT_TRUE(result.has_value()) << "err=" << lhal::v2::error::toString(result.error());
    EXPECT_EQ(result->tx, sizeof(tx));
    EXPECT_EQ(result->rx, sizeof(rx));
    ASSERT_EQ(bus.call_order.size(), 2u);
    EXPECT_EQ(bus.call_order[0], 'w');
    EXPECT_EQ(bus.call_order[1], 'r');
    EXPECT_EQ(bus.tx_recorded, std::vector<uint8_t>(tx, tx + sizeof(tx)));
    EXPECT_EQ(rx[0], 0xB0);
    EXPECT_EQ(rx[2], 0xB2);
    EXPECT_EQ(bus.last_cfg.baud_rate, 460800u);
    auto status = dev.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, sizeof(tx));
    EXPECT_EQ(status->totals.rx, sizeof(rx));
    EXPECT_EQ(status->completion, lhal::v2::bus::CompletionLevel::Complete);
}

TEST(Accessor, ReadableBytesUsesBus)
{
    RecordingIBus bus;
    bus.rx_queue = {1, 2, 3, 4};
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::Accessor dev{bus, cfg};

    auto result = dev.readableBytes();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), 4u);
}

TEST(Accessor, SetConfigRejectsInsideAccess)
{
    RecordingIBus bus;
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::Accessor dev{bus, cfg};

    auto locked = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(locked.has_value());
    cfg.baud_rate = 57600;
    auto result   = dev.setConfig(cfg);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::INVALID_STATE);
    ASSERT_TRUE(dev.endAccess().has_value());
}

TEST(UARTTxRxAccessor, SplitAccessorsUseSeparateChannels)
{
    RecordingIBus bus;
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::TxAccessor tx{bus, cfg};
    lhal::v2::uart::RxAccessor rx{bus, cfg};

    ASSERT_TRUE(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    EXPECT_TRUE(tx.inAccess());
    EXPECT_TRUE(rx.inAccess());

    ASSERT_TRUE(rx.endAccess().has_value());
    ASSERT_TRUE(tx.endAccess().has_value());
}

TEST(IBus, SameChannelContentionTimesOut)
{
    RecordingIBus bus;
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::TxAccessor tx1{bus, cfg};
    lhal::v2::uart::TxAccessor tx2{bus, cfg};
    lhal::v2::uart::RxAccessor rx{bus, cfg};

    ASSERT_TRUE(tx1.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto tx2_result = tx2.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(tx2_result.has_value());
    EXPECT_EQ(tx2_result.error(), lhal::v2::error::error_t::INVALID_STATE);

    auto rx_result = rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(rx_result.has_value());
    ASSERT_TRUE(rx.endAccess().has_value());
    ASSERT_TRUE(tx1.endAccess().has_value());
}

TEST(Accessor, FacadeSessionLocksBothChannels)
{
    RecordingIBus bus;
    lhal::v2::uart::AccessConfig cfg{};
    lhal::v2::uart::Accessor dev{bus, cfg};
    lhal::v2::uart::TxAccessor other_tx{bus, cfg};
    lhal::v2::uart::RxAccessor other_rx{bus, cfg};

    ASSERT_TRUE(dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    EXPECT_TRUE(dev.inAccess());
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T', 'R'}));

    auto nested = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), lhal::v2::error::error_t::INVALID_STATE);

    auto tx_result = other_tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(tx_result.has_value());
    EXPECT_EQ(tx_result.error(), lhal::v2::error::error_t::INVALID_STATE);

    auto rx_result = other_rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(rx_result.has_value());
    EXPECT_EQ(rx_result.error(), lhal::v2::error::error_t::INVALID_STATE);

    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_FALSE(dev.inAccess());
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T', 'R', 'r', 't'}));
}

TEST(IBus, ConcurrentIndependentChannelEndDoesNotCrossReadSlots)
{
    for (size_t iteration = 0; iteration < 64; ++iteration) {
        lhal::v2::uart::IBus bus;
        lhal::v2::uart::TxAccessor tx{bus, lhal::v2::uart::AccessConfig{}};
        lhal::v2::uart::RxAccessor rx{bus, lhal::v2::uart::AccessConfig{}};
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

TEST(Accessor, FacadeBeginRollsBackTxWhenRxBeginFails)
{
    RecordingIBus bus;
    bus.fail_begin_rx = true;
    lhal::v2::uart::Accessor dev{bus, lhal::v2::uart::AccessConfig{}};

    auto begun = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::BUSY);
    EXPECT_FALSE(dev.inAccess());
    EXPECT_EQ(bus.active_tx, 0);
    EXPECT_EQ(bus.active_rx, 0);
    EXPECT_EQ(bus.lifecycle_order, std::vector<char>({'T', 'R', 't'}));
}

TEST(Accessor, ChildAccessIsVisibleAndBlocksFacadeMutation)
{
    RecordingIBus bus;
    lhal::v2::uart::Accessor dev{bus, lhal::v2::uart::AccessConfig{}};
    ASSERT_RESULT_OK(dev.tx().beginAccess(::lhal::v2::bus::WaitFor::ms(0)));
    EXPECT_TRUE(dev.inAccess());

    auto begun = dev.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::INVALID_STATE);
    lhal::v2::uart::AccessConfig cfg{};
    cfg.baud_rate   = 57600;
    auto configured = dev.setConfig(cfg);
    ASSERT_FALSE(configured.has_value());
    EXPECT_EQ(configured.error(), lhal::v2::error::error_t::INVALID_STATE);
    ASSERT_RESULT_OK(dev.tx().endAccess());
}

class CompositeBudgetBus : public RecordingIBus {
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
        lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context) override
    {
        if (context.runtime.mode == lhal::v2::bus::OperationMode::Rx)
            rx_runtime = &context.runtime;
        else
            tx_runtime = &context.runtime;
        return RecordingIBus::beginOperationBackend(context);
    }
};

TEST(CompositeAccessBudget, TransferDoesNotSpendAnIoBudgetOnChannelAcquisition)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::uart;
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
    namespace io  = lhal::v2::uart;
    CompositeBudgetBus backend;
    io::Accessor accessor{backend, io::AccessConfig{}};
    ASSERT_TRUE(accessor.rx().setConfig(io::AccessConfig{}).has_value());
    ASSERT_TRUE(accessor.beginAccess().has_value());
    backend.capture();
    EXPECT_TRUE(backend.rx_wait_forever);
    EXPECT_LE(backend.tx_start, backend.rx_start);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

class RollbackStuckBus : public RecordingIBus {
public:
    bool stuck                 = true;
    unsigned recovery_attempts = 0;

protected:
    lhal::v2::result_t<void> recoverAccessBackend(const lhal::v2::bus::OperationRuntime&) override
    {
        ++recovery_attempts;
        if (stuck) return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
        return {};
    }

    lhal::v2::result_t<void> endOperationBackend(
        lhal::v2::bus::OperationContext<lhal::v2::uart::AccessConfig>& context) override
    {
        if (!stuck) return {};
        context.runtime.ending       = lhal::v2::bus::EndState::Stuck;
        context.runtime.ending_error = lhal::v2::error::error_t::IO_ERROR;
        return {};
    }
};
TEST(CompositeAccessBudget, FailedRollbackRetriesRecoveryBeforeReacquiring)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::uart;
    RollbackStuckBus backend;
    backend.fail_begin_rx = true;
    io::AccessConfig cfg{};
    io::Accessor accessor{backend, cfg};
    EXPECT_EQ(accessor.beginAccess(bus::WaitFor::ms(0)).error(), lhal::v2::error::error_t::BUSY);
    backend.fail_begin_rx = false;
    EXPECT_EQ(accessor.beginAccess(bus::WaitFor::ms(0)).error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(accessor.beginAccess(bus::WaitFor::ms(0)).error(), lhal::v2::error::error_t::INVALID_STATE);
    backend.stuck  = false;
    auto recovered = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(recovered.has_value()) << lhal::v2::error::toString(recovered.error());
    EXPECT_EQ(backend.recovery_attempts, 3u);
    auto ended = accessor.endAccess();
    EXPECT_TRUE(ended.has_value()) << lhal::v2::error::toString(ended.error());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

TEST(TypedIoWait, UnrepresentableWindowRejectsBeforeBackendAndLockIsReusable)
{
    namespace v2 = lhal::v2;
    RecordingIBus backend;
    v2::uart::AccessConfig cfg{};
    cfg.write_timeout = v2::bus::WaitFor::ms(uint64_t{UINT32_MAX});
    v2::uart::TxAccessor tx{backend, cfg};
    const uint8_t value = 0x42;
    auto rejected       = tx.write(&value, 1);
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) {
        EXPECT_EQ(rejected.error(), v2::error::error_t::UNSUPPORTED);
    }
    EXPECT_TRUE(backend.tx_recorded.empty());
    EXPECT_FALSE(tx.inAccess());
    cfg.write_timeout = v2::bus::WaitFor::us(0);
    ASSERT_TRUE(tx.setConfig(cfg).has_value());
    auto accepted = tx.write(&value, 1);
    ASSERT_TRUE(accepted.has_value()) << v2::error::toString(accepted.error());
    EXPECT_EQ(*accepted, 1u);
}

TEST(CompositeAccessBudget, OwnRxIsRejectedBeforeWaitingForAnotherTasksTx)
{
    namespace bus = lhal::v2::bus;
    namespace io  = lhal::v2::uart;
    RecordingIBus backend;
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

TEST(UartAccessorNullSpan, RejectsNonEmptyNullSpanBeforeAccess)
{
    namespace io    = lhal::v2::uart;
    namespace data  = lhal::v2::data;
    namespace error = lhal::v2::error;
    RecordingIBus backend;
    io::AccessConfig cfg{};
    io::Accessor accessor{backend, cfg};

    auto w = accessor.write(data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(w.has_value());
    EXPECT_EQ(w.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(backend.lifecycle_order.empty());

    auto r = accessor.read(data::DataSpan{nullptr, 4});
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(backend.lifecycle_order.empty());

    auto t_tx = accessor.transfer(data::ConstDataSpan{nullptr, 4}, {});
    ASSERT_FALSE(t_tx.has_value());
    EXPECT_EQ(t_tx.error(), error::error_t::INVALID_ARGUMENT);

    auto t_rx = accessor.transfer({}, data::DataSpan{nullptr, 4});
    ASSERT_FALSE(t_rx.has_value());
    EXPECT_EQ(t_rx.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(backend.lifecycle_order.empty());

    auto w0 = accessor.write(data::ConstDataSpan{nullptr, 0});
    ASSERT_TRUE(w0.has_value()) << error::toString(w0.error());
    EXPECT_EQ(w0.value(), 0u);

    auto r0 = accessor.read(data::DataSpan{nullptr, 0});
    ASSERT_TRUE(r0.has_value()) << error::toString(r0.error());
    EXPECT_EQ(r0.value(), 0u);
}
