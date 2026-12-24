// SPDX-License-Identifier: MIT
// ESP-IDF UART backend against the fake driver: byte waits, accepted lengths,
// TX completion at the end of an Access, and line settings.
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>

#include <vector>

#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

// Product sources use the native runtime. Only this backend sees the fake SDK.
#define ESP_PLATFORM 1
#include "lhal/v2/variants/frameworks/espidf/hal/uart/uart.inl"
#undef ESP_PLATFORM

namespace {
namespace bus   = lhal::v2::bus;
namespace error = lhal::v2::error;
namespace uart  = lhal::v2::uart;
using Bytes     = std::vector<uint8_t>;
using lhal_hostharness::uartIo;

template <class T>
error::error_t errorOf(const lhal::v2::result_t<T>& result)
{
    return result.has_value() ? error::error_t::OK : result.error();
}

TickType_t ticksOf(uint32_t ms)
{
    return *lhal::v2::detail::timeoutMsToTicks(ms);
}

class EspidfUart : public ::testing::Test {
protected:
    uart::Bus_espidf backend;

    void SetUp() override
    {
        uartIo = {};
    }
    void init(size_t tx_buffer_size = 0)
    {
        uart::BusConfig cfg;
        cfg.pin_tx         = 17;
        cfg.pin_rx         = 16;
        cfg.tx_buffer_size = tx_buffer_size;
        auto initialized   = backend.init(cfg);
        ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    }
    static uart::AccessConfig waits(bus::Wait first, bus::Wait inter)
    {
        uart::AccessConfig cfg;
        cfg.first_byte_timeout = first;
        cfg.inter_byte_timeout = inter;
        return cfg;
    }
    // Reads up to `len` bytes and returns what arrived.
    Bytes readUpTo(const uart::AccessConfig& cfg, size_t len)
    {
        Bytes buffer(len);
        uart::RxAccessor rx{backend, cfg};
        auto received = rx.read(buffer.data(), buffer.size());
        EXPECT_TRUE(received.has_value()) << error::toString(received.error());
        buffer.resize(received.has_value() ? received.value() : 0);
        return buffer;
    }
};

// ---- RX ----------------------------------------------------------------------

// A packet shorter than the request ends after the inter-byte wait, not after
// another first-byte wait.
TEST_F(EspidfUart, ShortPacketEndsAfterTheInterByteWait)
{
    init();
    uartIo.arrivals = {{4, {1, 2, 3}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(1000), bus::WaitFor::ms(20)), 10), (Bytes{1, 2, 3}));
    EXPECT_EQ(uartIo.elapsed, 4 + ticksOf(20));
}

TEST_F(EspidfUart, InfiniteFirstByteWaitStillReturnsAShortPacket)
{
    init();
    uartIo.arrivals = {{500, {1, 2, 3}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitForever{}, bus::WaitFor::ms(20)), 10), (Bytes{1, 2, 3}));
    EXPECT_FALSE(uartIo.blocked_forever);
}

TEST_F(EspidfUart, BytesWithinTheInterByteWaitJoinTheSameRead)
{
    init();
    uartIo.arrivals = {{0, {1, 2}}, {2, {3}}, {2, {4, 5}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(100), bus::WaitFor::ms(20)), 10), (Bytes{1, 2, 3, 4, 5}));
}

TEST_F(EspidfUart, LongerGapLeavesTheRestForTheNextRead)
{
    init();
    uartIo.arrivals = {{0, {1, 2}}, {ticksOf(20) + 1, {3, 4}}};
    const auto cfg  = waits(bus::WaitFor::ms(1000), bus::WaitFor::ms(20));
    EXPECT_EQ(readUpTo(cfg, 10), (Bytes{1, 2}));
    EXPECT_EQ(readUpTo(cfg, 10), (Bytes{3, 4}));
}

TEST_F(EspidfUart, FullLengthReturnsWithoutFurtherWaiting)
{
    init();
    uartIo.arrivals = {{3, {1, 2, 3, 4}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(1000), bus::WaitFor::ms(20)), 3), (Bytes{1, 2, 3}));
    EXPECT_EQ(uartIo.elapsed, 3u);
    uart::RxAccessor rx{backend, uart::AccessConfig{}};
    auto readable = rx.readableBytes();
    ASSERT_TRUE(readable.has_value()) << error::toString(readable.error());
    EXPECT_EQ(readable.value(), 1u);
}

TEST_F(EspidfUart, SilenceIsAnEmptyReadAfterTheFirstByteWait)
{
    init();
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(50), bus::WaitFor::ms(20)), 4), Bytes{});
    EXPECT_EQ(uartIo.elapsed, ticksOf(50));
}

TEST_F(EspidfUart, ZeroWaitTakesOnlyWhatIsBuffered)
{
    init();
    uartIo.arrivals = {{0, {1, 2}}, {1, {3}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(0), bus::WaitFor::ms(0)), 4), (Bytes{1, 2}));
    EXPECT_EQ(uartIo.elapsed, 0u);
}

// Another task may read the same port directly. Its lock is waited for like
// the first byte.
TEST_F(EspidfUart, ReaderHoldingThePortIsWaitedFor)
{
    init();
    uartIo.rx_mux_held = 2;
    uartIo.arrivals    = {{0, {1, 2, 3}}};
    EXPECT_EQ(readUpTo(waits(bus::WaitFor::ms(100), bus::WaitFor::ms(20)), 3), (Bytes{1, 2, 3}));
    EXPECT_EQ(uartIo.elapsed, 2u);
}

TEST_F(EspidfUart, ReceiveDriverFailureIsAnIoError)
{
    init();
    uart::RxAccessor rx{backend, uart::AccessConfig{}};
    uint8_t byte      = 0;
    uartIo.read_fails = true;
    EXPECT_EQ(errorOf(rx.read(&byte, 1)), error::error_t::IO_ERROR);
    uartIo.len_status = ESP_FAIL;
    EXPECT_EQ(errorOf(rx.readableBytes()), error::error_t::IO_ERROR);
}

// ---- TX ----------------------------------------------------------------------

const Bytes kMessage{10, 11, 12, 13, 14, 15, 16, 17, 18, 19};

uart::AccessConfig writeWait(uint32_t ms)
{
    uart::AccessConfig cfg;
    cfg.write_timeout = bus::WaitFor::ms(ms);
    return cfg;
}

TEST_F(EspidfUart, FifoWriteContinuesAfterShortAndFullFifo)
{
    init();
    uartIo.tx_accept = {4, 0, 0, 3, 0};
    uart::TxAccessor tx{backend, writeWait(1000)};
    auto written = tx.write(kMessage.data(), kMessage.size());
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), kMessage.size());
    EXPECT_EQ(uartIo.tx, kMessage);
    EXPECT_TRUE(uartIo.write_sizes.empty());  // uart_write_bytes has no deadline
}

TEST_F(EspidfUart, FullFifoTimesOutAndAnAcceptedPrefixIsReported)
{
    init();
    uartIo.tx_accept_default = 0;
    uart::TxAccessor tx{backend, writeWait(2)};
    EXPECT_EQ(errorOf(tx.write(kMessage.data(), kMessage.size())), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(uartIo.tx.empty());

    uartIo.tx_accept = {4};
    auto partial     = tx.write(kMessage.data(), kMessage.size());
    ASSERT_TRUE(partial.has_value()) << error::toString(partial.error());
    EXPECT_EQ(partial.value(), 4u);
    EXPECT_EQ(uartIo.tx, Bytes(kMessage.begin(), kMessage.begin() + 4));
}

TEST_F(EspidfUart, TransmitDriverFailureIsAnIoError)
{
    init();
    uartIo.tx_accept = {-1};
    uart::TxAccessor tx{backend, writeWait(1000)};
    EXPECT_EQ(errorOf(tx.write(kMessage.data(), kMessage.size())), error::error_t::IO_ERROR);
}

#if LHAL_TEST_ESP_IDF_MAJOR < 6
// SDK 5 cannot report the free size and its write waits without a deadline.
// A line that empties a full buffer within write_timeout bounds that wait, so
// the buffer is kept filled and the line does not pause between batches.
TEST_F(EspidfUart, BufferedWriteKeepsTheBufferFilledWhenItDrainsInTime)
{
    init(2048);
    const Bytes message(1500, 0x5A);
    auto cfg      = writeWait(100);
    cfg.baud_rate = 1000000;
    uart::TxAccessor tx{backend, cfg};
    ASSERT_TRUE(tx.beginAccess().has_value());
    auto written = tx.write(message.data(), message.size());
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), message.size());
    EXPECT_EQ(uartIo.tx, message);
    EXPECT_TRUE(uartIo.drain_waits.empty());
    EXPECT_TRUE(tx.endAccess().has_value());
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{portMAX_DELAY});
}

// (2048 + 128) bytes of up to 12 bits take 26.1 ms at 1 Mbaud; twice that is required.
TEST_F(EspidfUart, BufferedWriteWaitsForThePreviousBatchWhenTheDrainCouldOutlastTheTimeout)
{
    init(2048);
    for (const uint32_t timeout_ms : {uint32_t{52}, uint32_t{53}}) {
        uartIo.drain_waits.clear();
        auto cfg      = writeWait(timeout_ms);
        cfg.baud_rate = 1000000;
        uart::TxAccessor tx{backend, cfg};
        ASSERT_TRUE(tx.beginAccess().has_value());
        ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
        EXPECT_EQ(uartIo.drain_waits.size(), timeout_ms == 52 ? 1u : 0u) << timeout_ms;
        EXPECT_TRUE(tx.endAccess().has_value());
    }
}

// With CTS the peer can hold the line for any time, and some drivers poll
// without yielding while a full buffer does not move.
TEST_F(EspidfUart, BufferedWriteWithCtsWaitsForThePreviousBatchEvenWithoutADeadline)
{
    uart::BusConfig bus_cfg;
    bus_cfg.pin_tx         = 17;
    bus_cfg.pin_rx         = 16;
    bus_cfg.pin_cts        = 18;
    bus_cfg.tx_buffer_size = 2048;
    ASSERT_TRUE(backend.init(bus_cfg).has_value());
    uart::AccessConfig cfg;
    cfg.write_timeout = bus::WaitForever{};
    uart::TxAccessor tx{backend, cfg};
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{portMAX_DELAY});
    EXPECT_TRUE(tx.endAccess().has_value());
}

// The same holds for a finite wait.
TEST_F(EspidfUart, BufferedWriteWithCtsWaitsForThePreviousBatch)
{
    uart::BusConfig bus_cfg;
    bus_cfg.pin_tx         = 17;
    bus_cfg.pin_rx         = 16;
    bus_cfg.pin_cts        = 18;
    bus_cfg.tx_buffer_size = 2048;
    ASSERT_TRUE(backend.init(bus_cfg).has_value());
    uartIo.drain = {ESP_ERR_TIMEOUT};
    uart::TxAccessor tx{backend, writeWait(1000)};
    ASSERT_TRUE(tx.beginAccess().has_value());
    EXPECT_EQ(errorOf(tx.write(kMessage.data(), kMessage.size())), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{ticksOf(1000)});
    EXPECT_TRUE(uartIo.write_sizes.empty());
    EXPECT_TRUE(tx.endAccess().has_value());
}

// Otherwise each batch waits until the previous one has left, and is small
// enough to be queued without blocking.
TEST_F(EspidfUart, BufferedWriteWaitsForRoomBeforeEachSmallBatch)
{
    init(16);
    uart::TxAccessor tx{backend, writeWait(10)};
    auto begun = tx.beginAccess();
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    auto written = tx.write(kMessage.data(), kMessage.size());
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), kMessage.size());
    EXPECT_EQ(uartIo.tx, kMessage);
    EXPECT_EQ(uartIo.write_sizes, (std::vector<size_t>{4, 4, 2}));
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>(3, ticksOf(10)));
    EXPECT_TRUE(tx.endAccess().has_value());
}

TEST_F(EspidfUart, BufferedWriteWithoutRoomTimesOutBeforeQueueing)
{
    init(16);
    uartIo.drain = {ESP_ERR_TIMEOUT};
    uart::TxAccessor tx{backend, writeWait(10)};
    EXPECT_EQ(errorOf(tx.write(kMessage.data(), kMessage.size())), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(uartIo.write_sizes.empty());
}
#else
// SDK 6 reports the free size: never hand over more than fits, because
// uart_write_bytes blocks without a deadline.
TEST_F(EspidfUart, BufferedWriteNeverExceedsTheFreeSize)
{
    init(16);
    uartIo.tx_free = {4, 0, 0, 5};
    uart::TxAccessor tx{backend, writeWait(1000)};
    auto written = tx.write(kMessage.data(), kMessage.size());
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(written.value(), kMessage.size());
    EXPECT_EQ(uartIo.tx, kMessage);
    EXPECT_EQ(uartIo.write_sizes, (std::vector<size_t>{4, 5, 1}));
}

TEST_F(EspidfUart, BufferedWriteWithoutRoomTimesOutBeforeQueueing)
{
    init(16);
    uartIo.tx_free.assign(1000, 0);
    uart::TxAccessor tx{backend, writeWait(2)};
    EXPECT_EQ(errorOf(tx.write(kMessage.data(), kMessage.size())), error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(uartIo.write_sizes.empty());
}
#endif

// ---- Access end ----------------------------------------------------------------

// Accepted bytes must leave the UART before the channel is released.
TEST_F(EspidfUart, TxEndWaitsForCompletionWithoutADeadline)
{
    init();
    uart::TxAccessor tx{backend, writeWait(50)};
    ASSERT_TRUE(tx.beginAccess(bus::WaitFor::ms(10)).has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
    EXPECT_TRUE(uartIo.drain_waits.empty());
    EXPECT_TRUE(tx.endAccess().has_value());
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{portMAX_DELAY});
}

TEST_F(EspidfUart, RxEndDoesNotWaitForTheTransmitter)
{
    init();
    readUpTo(waits(bus::WaitFor::ms(0), bus::WaitFor::ms(0)), 1);
    EXPECT_TRUE(uartIo.drain_waits.empty());
}

TEST_F(EspidfUart, FailedTxEndIsReportedAndTheNextAccessRecovers)
{
    init();
    uart::TxAccessor tx{backend, uart::AccessConfig{}};
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
    uartIo.drain = {ESP_FAIL, ESP_ERR_TIMEOUT};
    EXPECT_EQ(errorOf(tx.endAccess()), error::error_t::IO_ERROR);

    // Still transmitting: the recovery wait is bounded and the Access does not start.
    uartIo.drain_waits.clear();
    EXPECT_FALSE(tx.beginAccess(bus::WaitFor::ms(50)).has_value());
    ASSERT_EQ(uartIo.drain_waits.size(), 1u);
    EXPECT_GT(uartIo.drain_waits[0], 0u);
    EXPECT_LE(uartIo.drain_waits[0], ticksOf(50));

    auto reopened = tx.beginAccess(bus::WaitFor::ms(50));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_TRUE(tx.endAccess().has_value());
}

// ---- Line settings -------------------------------------------------------------

TEST_F(EspidfUart, LineSettingsReachTheDriverOnce)
{
    init();
    uart::AccessConfig cfg;
    cfg.baud_rate = 9600;
    cfg.data_bits = 7;
    cfg.stop_bits = 2;
    cfg.parity    = uart::parity_t::Even;
    cfg.invert    = true;
    uart::TxAccessor tx{backend, cfg};
    uart::RxAccessor rx{backend, cfg};
    ASSERT_TRUE(tx.beginAccess().has_value());
    ASSERT_TRUE(rx.beginAccess().has_value());
    EXPECT_EQ(uartIo.line_calls, 1u);
    EXPECT_EQ(uartIo.line.baud_rate, 9600);
    EXPECT_EQ(uartIo.line.data_bits, UART_DATA_7_BITS);
    EXPECT_EQ(uartIo.line.stop_bits, UART_STOP_BITS_2);
    EXPECT_EQ(uartIo.line.parity, UART_PARITY_EVEN);
    EXPECT_EQ(uartIo.inverse, static_cast<uint32_t>(UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV));
    EXPECT_EQ(uartIo.pins[0], 17);
    EXPECT_EQ(uartIo.pins[1], 16);
    EXPECT_EQ(uartIo.pins[2], -1);
    EXPECT_EQ(uartIo.pins[3], -1);
    EXPECT_TRUE(rx.endAccess().has_value());
    EXPECT_TRUE(tx.endAccess().has_value());
}

// A change that failed halfway may have left the new baud rate in the
// hardware, so the previous settings must be applied again.
TEST_F(EspidfUart, FailedReconfigurationDoesNotCountAsThePreviousSettings)
{
    init();
    uart::TxAccessor fast{backend, uart::AccessConfig{}.setBaudRate(115200)};
    uart::TxAccessor slow{backend, uart::AccessConfig{}.setBaudRate(9600)};
    ASSERT_TRUE(fast.beginAccess().has_value());
    ASSERT_TRUE(fast.endAccess().has_value());
    uartIo.pin_status = ESP_FAIL;
    EXPECT_EQ(errorOf(slow.beginAccess()), error::error_t::IO_ERROR);
    uartIo.pin_status = ESP_OK;
    auto reopened     = fast.beginAccess();
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_EQ(uartIo.line.baud_rate, 115200);
    EXPECT_TRUE(fast.endAccess().has_value());
}

TEST_F(EspidfUart, OutOfRangeParityIsRejectedBeforeDriverConfig)
{
    init();
    uart::AccessConfig cfg;
    cfg.parity = static_cast<uart::parity_t>(99);
    uart::TxAccessor tx{backend, cfg};
    EXPECT_EQ(errorOf(tx.beginAccess(bus::WaitFor::ms(0))), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(uartIo.line_calls, 0u);
}

TEST_F(EspidfUart, HardwareFlowControlMatchesConfiguredPinsAndFifoThreshold)
{
    struct Case {
        int8_t rts;
        int8_t cts;
        uart_port_t port;
        uart_hw_flowcontrol_t expected_mode;
        uint8_t expected_thresh;
    };
    const Case cases[] = {
        {-1, -1, UART_NUM_0, UART_HW_FLOWCTRL_DISABLE, 0}, {18, -1, UART_NUM_0, UART_HW_FLOWCTRL_RTS, 96},
        {-1, 19, UART_NUM_0, UART_HW_FLOWCTRL_CTS, 0},     {18, 19, UART_NUM_0, UART_HW_FLOWCTRL_CTS_RTS, 96},
        {18, -1, UART_NUM_LP, UART_HW_FLOWCTRL_RTS, 12},
    };
    for (const auto& c : cases) {
        uartIo = {};
        uart::BusConfig bus_cfg;
        bus_cfg.pin_tx  = 17;
        bus_cfg.pin_rx  = 16;
        bus_cfg.pin_rts = c.rts;
        bus_cfg.pin_cts = c.cts;
        auto ok         = backend.init(bus_cfg, lhal::v2::native::managed(uart::NativePort{c.port}));
        ASSERT_TRUE(ok.has_value()) << error::toString(ok.error());
        uart::TxAccessor tx{backend, uart::AccessConfig{}};
        auto begun = tx.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        EXPECT_EQ(uartIo.line.flow_ctrl, c.expected_mode);
        EXPECT_EQ(uartIo.line.rx_flow_ctrl_thresh, c.expected_thresh);
        EXPECT_TRUE(tx.endAccess().has_value());
        ASSERT_TRUE(backend.close().has_value());
    }
}

TEST_F(EspidfUart, CtsTxEndBoundsWaitByWriteTimeoutAndMarksStuckOnTimeout)
{
    uart::BusConfig bus_cfg;
    bus_cfg.pin_tx  = 17;
    bus_cfg.pin_rx  = 16;
    bus_cfg.pin_cts = 19;
    ASSERT_TRUE(backend.init(bus_cfg).has_value());

    // Finite write_timeout bounds uart_wait_tx_done and reports Stuck + TIMEOUT_ERROR.
    uart::TxAccessor finite_tx{backend, writeWait(50)};
    ASSERT_TRUE(finite_tx.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(finite_tx.write(kMessage.data(), kMessage.size()).has_value());
    uartIo.drain = {ESP_ERR_TIMEOUT};
    auto ended   = bus::detail::AccessEnd::finish(finite_tx);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    EXPECT_EQ(ended.endingError(), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(errorOf(bus::detail::accessEndResult(ended)), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{ticksOf(50)});

    // Once CTS releases, the next Access recovers and WaitForever waits indefinitely.
    uartIo.drain_waits.clear();
    uart::AccessConfig forever_cfg;
    forever_cfg.write_timeout = bus::WaitForever{};
    uart::TxAccessor forever_tx{backend, forever_cfg};
    ASSERT_TRUE(forever_tx.beginAccess(bus::WaitFor::ms(50)).has_value());
    uartIo.drain_waits.clear();
    ASSERT_TRUE(forever_tx.endAccess().has_value());
    EXPECT_EQ(uartIo.drain_waits, std::vector<TickType_t>{portMAX_DELAY});
}

TEST_F(EspidfUart, CtsStalledTxRecoversUnderInfiniteWaitKeepingRtsAndRestoringCts)
{
    uart::BusConfig bus_cfg;
    bus_cfg.pin_tx  = 17;
    bus_cfg.pin_rx  = 16;
    bus_cfg.pin_rts = 18;
    bus_cfg.pin_cts = 19;
    ASSERT_TRUE(backend.init(bus_cfg).has_value());

    uart::TxAccessor tx{backend, writeWait(50)};
    ASSERT_TRUE(tx.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());

    // Peer holds CTS deasserted: endAccess times out and marks the bus Stuck.
    uartIo.cts_stalled = true;
    auto ended         = bus::detail::AccessEnd::finish(tx);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    EXPECT_EQ(ended.endingError(), error::error_t::TIMEOUT_ERROR);

    // Next acquisition with WaitForever must still return: recovery suspends
    // only CTS (keeping RTS and its threshold), drains at wire speed, then
    // restores CTS_RTS before returning success.
    uartIo.flow_ctrl_history.clear();
    auto recovered = tx.beginAccess(bus::WaitForever{});
    ASSERT_TRUE(recovered.has_value()) << error::toString(recovered.error());
    EXPECT_FALSE(uartIo.blocked_forever);
    EXPECT_EQ(uartIo.flow_ctrl_history,
              (std::vector<uart_hw_flowcontrol_t>{UART_HW_FLOWCTRL_RTS, UART_HW_FLOWCTRL_CTS_RTS}));
    EXPECT_EQ(uartIo.active_flow_ctrl, UART_HW_FLOWCTRL_CTS_RTS);
    EXPECT_EQ(uartIo.active_rx_thresh, 96u);
    EXPECT_TRUE(tx.endAccess().has_value());
}

TEST_F(EspidfUart, CtsStalledTxRecoversAcrossRepeatedZeroWaitRetriesAndFromRx)
{
    uart::BusConfig bus_cfg;
    bus_cfg.pin_tx  = 17;
    bus_cfg.pin_rx  = 16;
    bus_cfg.pin_rts = 18;
    bus_cfg.pin_cts = 19;
    ASSERT_TRUE(backend.init(bus_cfg).has_value());

    uart::TxAccessor tx{backend, writeWait(50)};
    uart::RxAccessor rx{backend, uart::AccessConfig{}};
    ASSERT_TRUE(tx.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());

    uartIo.cts_stalled               = true;
    uartIo.cts_drain_polls_remaining = 3;
    auto ended                       = bus::detail::AccessEnd::finish(tx);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);

    // First zero-wait retry suspends CTS and returns TIMEOUT_ERROR, leaving CTS suspended.
    EXPECT_EQ(errorOf(tx.beginAccess(bus::WaitFor::ms(0))), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(uartIo.active_flow_ctrl, UART_HW_FLOWCTRL_RTS);

    // Second zero-wait retry via RX sees the line still draining (CTS stays suspended).
    EXPECT_EQ(errorOf(rx.beginAccess(bus::WaitFor::ms(0))), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(uartIo.active_flow_ctrl, UART_HW_FLOWCTRL_RTS);

    // If restoring CTS fails, the Access must fail rather than run without CTS.
    uartIo.flow_ctrl_status = {ESP_FAIL};
    EXPECT_EQ(errorOf(rx.beginAccess(bus::WaitFor::ms(0))), error::error_t::IO_ERROR);
    EXPECT_EQ(uartIo.active_flow_ctrl, UART_HW_FLOWCTRL_RTS);

    // Once restore succeeds, RX recovers and CTS is back to CTS_RTS.
    auto rx_ok = rx.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(rx_ok.has_value()) << error::toString(rx_ok.error());
    EXPECT_EQ(uartIo.active_flow_ctrl, UART_HW_FLOWCTRL_CTS_RTS);
    EXPECT_EQ(uartIo.active_rx_thresh, 96u);
    EXPECT_TRUE(rx.endAccess().has_value());
}

TEST_F(EspidfUart, NoCtsRecoveryNeverCallsSetHwFlowCtrl)
{
    init();
    uart::TxAccessor tx{backend, uart::AccessConfig{}};
    ASSERT_TRUE(tx.beginAccess(bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(tx.write(kMessage.data(), kMessage.size()).has_value());
    uartIo.drain = {ESP_FAIL};
    EXPECT_EQ(errorOf(tx.endAccess()), error::error_t::IO_ERROR);

    auto reopened = tx.beginAccess(bus::WaitFor::ms(50));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    EXPECT_EQ(uartIo.flow_ctrl_calls, 0u);
    EXPECT_TRUE(tx.endAccess().has_value());
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
