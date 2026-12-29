// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "support/gtest_watchdog.hpp"
#include "LovyanHAL_v2.hpp"
#include "lhal/v2/hal/display/strip_session.hpp"

namespace {

namespace spi  = lhal::v2::spi;
namespace data = lhal::v2::data;
using Error    = lhal::v2::error::error_t;

static_assert(LHAL_FRAMEWORK_HAS_PICOSDK == 1, "picosdk must be active");
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_PICOSDK, "picosdk must win SPI");

void resetAllFakes()
{
    lhal_fake_pico::resetGpio();
    lhal_fake_pico::resetSpi();
    lhal_fake_pico::busyWaitCycles() = 0;
    lhal_fake_pico::clockHz()        = 125000000u;
    lhal_fake_pico::resetDma();
}

// Multi-chunk leaseable Source for deterministic deferred-TX testing.
class ScriptedLeaseSource : public data::Source {
public:
    struct Chunk {
        std::vector<uint8_t> bytes;
        bool fail_on_peek = false;
        Error fail_error  = Error::IO_ERROR;
    };

    void addChunk(std::vector<uint8_t> bytes)
    {
        chunks.push_back(Chunk{std::move(bytes), false, Error::OK});
    }

    void addFailChunk(Error err)
    {
        chunks.push_back(Chunk{{}, true, err});
    }

    lhal::v2::result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (chunk_index >= chunks.size()) {
            return data::ConstDataSpan{};
        }
        const auto& c = chunks[chunk_index];
        if (c.fail_on_peek) {
            return lhal::v2::make_unexpected(c.fail_error);
        }
        const size_t rem = c.bytes.size() - offset;
        const size_t n   = rem < max_len ? rem : max_len;
        return data::ConstDataSpan{c.bytes.data() + offset, n};
    }

    lhal::v2::result_t<void> advance(size_t n) override
    {
        offset += n;
        if (chunk_index < chunks.size() && offset >= chunks[chunk_index].bytes.size()) {
            ++chunk_index;
            offset = 0;
        }
        return {};
    }

    bool eof() const override
    {
        return chunk_index >= chunks.size();
    }

    bool closed() const override
    {
        return is_closed;
    }

    bool awaitsRefill() const override
    {
        return !is_closed;
    }

    bool is_closed             = true;
    bool allow_lease           = true;
    size_t max_lendable_chunks = 100;
    size_t lease_acquire_count = 0;
    size_t lease_release_count = 0;
    size_t lease_commit_count  = 0;
    size_t lease_detach_count  = 0;
    size_t active_leases       = 0;
    std::vector<size_t> released_order;

private:
    data::detail::DmaLease acquireDmaLease(size_t max_len) override
    {
        if (!allow_lease || chunk_index >= chunks.size() || chunk_index >= max_lendable_chunks) {
            return {};
        }
        const auto& c = chunks[chunk_index];
        if (c.fail_on_peek || c.bytes.empty()) {
            return {};
        }
        const size_t rem = c.bytes.size() - offset;
        const size_t n   = rem < max_len ? rem : max_len;
        if (n == 0) {
            return {};
        }
        ++lease_acquire_count;
        ++active_leases;
        return data::detail::DmaLease{c.bytes.data() + offset, n};
    }

    void releaseDmaLease(data::detail::DmaLease lease, bool committed) override
    {
        ++lease_release_count;
        if (active_leases > 0) --active_leases;
        released_order.push_back(chunk_index);
        if (committed) {
            ++lease_commit_count;
            (void)advance(lease.len);
        }
    }

    data::detail::DetachedDmaStorage detachDmaLease(data::detail::DmaLease) override
    {
        ++lease_detach_count;
        if (active_leases > 0) --active_leases;
        return {};
    }

    std::vector<Chunk> chunks;
    size_t chunk_index = 0;
    size_t offset      = 0;
};

}  // namespace

TEST(PicoSdkSpi, PinValidationDmaResourceAndDoubleOpen)
{
    resetAllFakes();

    // Valid SPI0 (CLK=2, MOSI=3, MISO=0) and SPI1 (CLK=10, MOSI=11, MISO=8).
    {
        spi::Bus_picosdk bus0;
        auto r0 = bus0.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinMiso(0));
        ASSERT_TRUE(r0.has_value()) << lhal::v2::error::toString(r0.error());
        EXPECT_EQ(bus0.controllerId(), 0);
        EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 1u);
        EXPECT_EQ(lhal_fake_pico::fakeGpioPins()[2].func, GPIO_FUNC_SPI);
        EXPECT_TRUE(bus0.close().has_value());
        EXPECT_EQ(lhal_fake_pico::fakeGpioPins()[2].func, GPIO_FUNC_NULL);
        EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 0u);
    }

    // Missing CLK -> INVALID_ARGUMENT.
    {
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinMosi(3));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::INVALID_ARGUMENT);
        EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 0u);
    }

    // Wrong role (pin 3 is TX, not SCK) -> INVALID_ARGUMENT.
    {
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinClk(3).setPinMosi(3));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::INVALID_ARGUMENT);
    }

    // Cross-controller mismatch (SPI0 CLK=2 + SPI1 MOSI=11) -> INVALID_ARGUMENT.
    {
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(11));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::INVALID_ARGUMENT);
    }

    // Out-of-range pin (30 on 30-pin RP2040) -> INVALID_ARGUMENT.
    {
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinClk(30));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::INVALID_ARGUMENT);
    }

    // Multi-lane D2/D3 or D4..D7 -> UNSUPPORTED.
    {
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinD2(4));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::UNSUPPORTED);
        auto r8 = bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinD4(4));
        ASSERT_FALSE(r8.has_value());
        EXPECT_EQ(r8.error(), Error::UNSUPPORTED);
    }

    // DMA channel exhaustion -> OUT_OF_RESOURCE, no leaks.
    {
        lhal_fake_pico::fakeDma().fail_claim = true;
        spi::Bus_picosdk bus;
        auto r = bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3));
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), Error::OUT_OF_RESOURCE);
        EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 0u);
        lhal_fake_pico::fakeDma().fail_claim = false;
    }

    // Same SPI controller opened with two different pin sets via Hal registry is rejected.
    {
        lhal::v2::Hal hal;
        ASSERT_TRUE(hal.begin().has_value());
        auto b1 = hal.SPI.acquire(spi::BusConfig{}.setPinClk(2).setPinMosi(3));
        ASSERT_TRUE(b1.has_value()) << lhal::v2::error::toString(b1.error());
        auto b2 = hal.SPI.acquire(spi::BusConfig{}.setPinClk(6).setPinMosi(7));
        ASSERT_FALSE(b2.has_value());
        EXPECT_TRUE(hal.SPI.close(*b1).has_value());
        (void)hal.end();
        EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 0u);
    }
}

TEST(PicoSdkSpi, DmaDoneButSpiBusyBlocksDrainAndCsAndDc)
{
    resetAllFakes();
    lhal_fake_pico::fakeDma().auto_step_on_wait = false;

    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinDc(4)).has_value());

    auto acfg = spi::MasterAccessConfig{}.setupWithPinDc(4).setPinCs(5).setFreq(10000000u);
    spi::MasterAccessor dev{bus, acfg};
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].out_level);  // CS asserted Low

    ScriptedLeaseSource src;
    src.addChunk(std::vector<uint8_t>(40u, 0x5Au));

    spi::TransferDesc desc{};
    desc.data_dc_level = 1;
    auto tx            = dev.transfer(desc, &src, 40u, nullptr, 0u);
    ASSERT_TRUE(tx.has_value()) << lhal::v2::error::toString(tx.error());
    EXPECT_EQ(src.active_leases, 1u);
    EXPECT_EQ(src.lease_release_count, 0u);

    // While DMA is busy: busy=true, drained=false, lease still held.
    EXPECT_TRUE(dev.transferBusy());
    auto drained = spi::detail::DeferredTx::poll(dev);
    ASSERT_TRUE(drained.has_value());
    EXPECT_FALSE(*drained);
    EXPECT_EQ(src.lease_release_count, 0u);

    // Complete DMA while leaving SPI peripheral BUSY (FIFO/shift register active).
    lhal_fake_pico::completeDmaChannel(0u, /*keep_spi_busy=*/true);

    // Poll once: DMA finished -> lease released, but SPI is still BUSY so drained MUST stay false!
    drained = spi::detail::DeferredTx::poll(dev);
    ASSERT_TRUE(drained.has_value());
    EXPECT_FALSE(*drained);
    EXPECT_EQ(src.lease_release_count, 1u);
    EXPECT_EQ(src.lease_commit_count, 1u);
    EXPECT_TRUE(dev.transferBusy());
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].out_level);  // CS still Low
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[4].out_level);   // D/C unchanged High

    // Finish SPI shifting -> drained becomes true and RX FIFO / overrun are cleared.
    lhal_fake_pico::finishSpiBusy(0u);
    drained = spi::detail::DeferredTx::poll(dev);
    ASSERT_TRUE(drained.has_value());
    EXPECT_TRUE(*drained);
    EXPECT_FALSE(dev.transferBusy());
    EXPECT_TRUE(lhal_fake_pico::fakeSpiStates()[0].rx_fifo.empty());
    EXPECT_FALSE(lhal_fake_pico::fakeSpiStates()[0].overrun);
    EXPECT_TRUE(lhal_fake_pico::fakeSpiStates()[0].overrun_cleared);

    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].out_level);  // CS deasserted High
}

TEST(PicoSdkSpi, DeferredTxMultiBandLeaseOrderAndErrorPaths)
{
    resetAllFakes();
    lhal_fake_pico::fakeDma().auto_step_on_wait = false;

    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(10000000u)};

    // 1) Multi-band deferred TX: 2 chunks of 32 bytes each, released in order 1x each.
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource src;
    src.addChunk(std::vector<uint8_t>(32u, 0x11u));
    src.addChunk(std::vector<uint8_t>(32u, 0x22u));

    auto r = dev.transfer(spi::TransferDesc{}, &src, 64u, nullptr, 0u);
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(src.lease_acquire_count, 1u);
    EXPECT_EQ(src.lease_release_count, 0u);

    // Finish band 0 -> band 1 automatically starts on poll.
    lhal_fake_pico::completeDmaChannel(0u, /*keep_spi_busy=*/false);
    EXPECT_TRUE(dev.transferBusy());
    EXPECT_EQ(src.lease_release_count, 1u);
    EXPECT_EQ(src.lease_acquire_count, 2u);

    // Finish band 1 -> transfer completes.
    lhal_fake_pico::completeDmaChannel(0u, /*keep_spi_busy=*/false);
    EXPECT_FALSE(dev.transferBusy());
    EXPECT_EQ(src.lease_release_count, 2u);
    EXPECT_EQ(src.lease_commit_count, 2u);
    ASSERT_EQ(src.released_order.size(), 2u);
    EXPECT_EQ(src.released_order[0], 0u);
    EXPECT_EQ(src.released_order[1], 1u);
    ASSERT_EQ(lhal_fake_pico::fakeSpiStates()[0].tx_log.size(), 64u);
    EXPECT_EQ(lhal_fake_pico::fakeSpiStates()[0].tx_log[0], 0x11u);
    EXPECT_EQ(lhal_fake_pico::fakeSpiStates()[0].tx_log[32], 0x22u);
    ASSERT_TRUE(dev.endAccess().has_value());

    // 2) Short EOF Source: requested 80 bytes, Source closes after 36 bytes.
    lhal_fake_pico::fakeDma().auto_step_on_wait = true;
    lhal_fake_pico::fakeDma().leave_spi_busy    = false;
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource short_src;
    short_src.addChunk(std::vector<uint8_t>(36u, 0x33u));
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &short_src, 80u, nullptr, 0u).has_value());
    ASSERT_TRUE(dev.endAccess().has_value());
    auto st = dev.getLastTransferStatus();
    ASSERT_TRUE(st.has_value());
    EXPECT_EQ(st->totals.tx, 36u);

    // 3) Source fails mid-transfer after chunk 0 -> endAccess reports IO_ERROR.
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource fail_src;
    fail_src.addChunk(std::vector<uint8_t>(32u, 0x44u));
    fail_src.addFailChunk(Error::IO_ERROR);
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &fail_src, 64u, nullptr, 0u).has_value());
    auto end_err = dev.endAccess();
    ASSERT_FALSE(end_err.has_value());
    EXPECT_EQ(end_err.error(), Error::IO_ERROR);

    // 4) close() while DMA is active (after Access retires via finishStuck):
    //    RP2350-E5 EN clear -> dma_channel_abort -> RP2040-E13 IRQ clear -> detach.
    lhal_fake_pico::fakeDma().auto_step_on_wait = false;
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource abort_src;
    abort_src.addChunk(std::vector<uint8_t>(48u, 0x55u));
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &abort_src, 48u, nullptr, 0u).has_value());
    EXPECT_TRUE(lhal_fake_pico::fakeDma().ch[0].busy);
    (void)spi::detail::DeferredTx::finishStuck(dev, Error::TIMEOUT_ERROR);
    ASSERT_TRUE(bus.close().has_value());
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].out_level);  // CS released
    EXPECT_TRUE(lhal_fake_pico::fakeDma().ch[0].aborted);
    EXPECT_TRUE(lhal_fake_pico::fakeDma().ch[0].en_cleared_before_abort);
    EXPECT_TRUE(lhal_fake_pico::fakeDma().ch[0].irq0_acked_after_abort);
    EXPECT_EQ(abort_src.lease_detach_count, 1u);
    EXPECT_EQ(lhal_fake_pico::claimedDmaChannelCount(), 0u);
}

TEST(PicoSdkSpi, SyncRxFullDuplexAsymmetricAndNoRxFifoContamination)
{
    resetAllFakes();
    lhal_fake_pico::fakeDma().auto_step_on_wait = true;
    lhal_fake_pico::fakeDma().leave_spi_busy    = false;

    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinMiso(0)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(4000000u)};
    ASSERT_TRUE(dev.beginAccess().has_value());

    // First do a DMA TX that leaves bytes in RX FIFO; completion must drain them.
    ScriptedLeaseSource tx_src;
    tx_src.addChunk(std::vector<uint8_t>(32u, 0xAAu));
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &tx_src, 32u, nullptr, 0u).has_value());
    auto step = spi::detail::DeferredTx::waitStep(dev);
    ASSERT_TRUE(step.has_value());
    EXPECT_FALSE(*step);
    EXPECT_TRUE(lhal_fake_pico::fakeSpiStates()[0].rx_fifo.empty());

    // Now do full-duplex asymmetric transfer: tx=2 bytes, rx=4 bytes.
    lhal_fake_pico::fakeSpiStates()[0].rx_wire = {0x10u, 0x20u, 0x30u, 0x40u};
    const uint8_t tx_buf[2]                    = {0xDEu, 0xADu};
    uint8_t rx_buf[4]{};
    auto res = dev.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx_buf, 2u}, data::DataSpan{rx_buf, 4u});
    ASSERT_TRUE(res.has_value()) << lhal::v2::error::toString(res.error());
    EXPECT_FALSE(lhal_fake_pico::fakeSpiStates()[0].busy);  // SCK is idle before CS / D/C may move
    EXPECT_EQ(res->tx, 2u);
    EXPECT_EQ(res->rx, 4u);
    EXPECT_EQ(rx_buf[0], 0x10u);
    EXPECT_EQ(rx_buf[1], 0x20u);
    EXPECT_EQ(rx_buf[2], 0x30u);
    EXPECT_EQ(rx_buf[3], 0x40u);
    ASSERT_TRUE(dev.endAccess().has_value());

    // Re-opening Access with identical settings skips spi_set_baudrate / spi_set_format.
    const uint32_t baud_calls_before = lhal_fake_pico::fakeSpiStates()[0].set_baud_calls;
    const uint32_t fmt_calls_before  = lhal_fake_pico::fakeSpiStates()[0].set_format_calls;
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_EQ(lhal_fake_pico::fakeSpiStates()[0].set_baud_calls, baud_calls_before);
    EXPECT_EQ(lhal_fake_pico::fakeSpiStates()[0].set_format_calls, fmt_calls_before);
    EXPECT_EQ(bus.effectiveFrequency(), 4000000u);
    ASSERT_TRUE(dev.endAccess().has_value());

    // LSB first -> UNSUPPORTED.
    spi::MasterAccessor lsb_dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setBitOrder(spi::BitOrder::LsbFirst)};
    auto lsb_r = lsb_dev.beginAccess();
    ASSERT_FALSE(lsb_r.has_value());
    EXPECT_EQ(lsb_r.error(), Error::UNSUPPORTED);

    // Frequency exceeding requested -> UNSUPPORTED.
    lhal_fake_pico::fakeSpiStates()[0].force_baud_exceed = true;
    spi::MasterAccessor slow_dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(5000000u)};
    auto slow_r = slow_dev.beginAccess();
    ASSERT_FALSE(slow_r.has_value());
    EXPECT_EQ(slow_r.error(), Error::UNSUPPORTED);

    // The rejected rate reached the controller, so the old one is applied again.
    lhal_fake_pico::fakeSpiStates()[0].force_baud_exceed = false;
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_EQ(lhal_fake_pico::fakeSpiStates()[0].baudrate, 4000000u);
    ASSERT_TRUE(dev.endAccess().has_value());
}

TEST(PicoSdkSpi, ClockSettlesToTheIdleLevelInBothDirections)
{
    resetAllFakes();
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3)).has_value());
    auto& wire           = lhal_fake_pico::fakeSpiStates()[0];
    wire.visible_clk_pin = 2;
    spi::MasterAccessor mode0{bus, spi::MasterAccessConfig{}.setPinCs(5).setSpiMode(spi::Mode::Mode0)};
    spi::MasterAccessor mode3{bus, spi::MasterAccessConfig{}.setPinCs(6).setSpiMode(spi::Mode::Mode3)};
    const struct {
        spi::MasterAccessor* dev;
        size_t settle_bytes;
    } steps[] = {{&mode0, 0u}, {&mode3, 1u}, {&mode3, 1u}, {&mode0, 2u}};
    for (const auto& step : steps) {
        ASSERT_TRUE(step.dev->beginAccess().has_value());
        ASSERT_TRUE(step.dev->endAccess().has_value());
        EXPECT_EQ(wire.tx_log.size(), step.settle_bytes);
    }
    // The settling frames stay inside: a device with CS tied active sees none.
    EXPECT_EQ(wire.wire_bytes, 0u);
    EXPECT_EQ(lhal_fake_pico::fakeGpioPins()[2].func, GPIO_FUNC_SPI);
}

TEST(PicoSdkSpi, FrequencyOutsideTheDividerRange)
{
    resetAllFakes();
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3)).has_value());
    auto& wire = lhal_fake_pico::fakeSpiStates()[0];
    // 125 MHz / (254 * 256) = 1922.4 Hz is the lowest rate.
    spi::MasterAccessor low{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(1910u)};
    auto r = low.beginAccess();
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), Error::UNSUPPORTED);
    EXPECT_EQ(wire.set_baud_calls, 0u);

    spi::MasterAccessor lowest{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(1923u)};
    ASSERT_TRUE(lowest.beginAccess().has_value());
    ASSERT_TRUE(lowest.endAccess().has_value());
    // CS rises half a clock period after the wire is idle.
    EXPECT_GE(lhal_fake_pico::busyWaitCycles(), 125000000u / (2u * 1923u));

    spi::MasterAccessor high{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(200000000u)};
    ASSERT_TRUE(high.beginAccess().has_value());
    EXPECT_EQ(wire.baudrate, 125000000u);
    ASSERT_TRUE(high.endAccess().has_value());
}

TEST(PicoSdkSpi, ClockChangeBetweenAccessesIsFollowed)
{
    resetAllFakes();
    lhal::v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(spi::BusConfig{}.setPinClk(2).setPinMosi(3));
    ASSERT_TRUE(bus.has_value()) << lhal::v2::error::toString(bus.error());
    auto& wire = lhal_fake_pico::fakeSpiStates()[0];
    spi::MasterAccessor dev{*bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(10000u)};
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_EQ(dev.getBus().effectiveFrequency(), 10000u);
    ASSERT_TRUE(dev.endAccess().has_value());
    EXPECT_EQ(wire.set_baud_calls, 1u);
    for (const uint32_t hz : {48000000u, 200000000u}) {
        const auto calls          = wire.set_baud_calls;
        lhal_fake_pico::clockHz() = hz;
        ASSERT_TRUE(dev.beginAccess().has_value());
        ASSERT_TRUE(dev.endAccess().has_value());
        EXPECT_EQ(wire.set_baud_calls, calls + 1u);
    }
    EXPECT_TRUE(hal.SPI.close(*bus).has_value());
}

TEST(PicoSdkSpi, DataCommandLineHoldsForHalfAPeriod)
{
    resetAllFakes();
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinDc(4)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setFreq(100000u).setDcMode(spi::DcMode::Pin)};
    ASSERT_TRUE(dev.beginAccess().has_value());
    spi::TransferDesc command;
    command.command          = 0x2Cu;
    command.command_bytes    = 1;
    command.command_dc_level = 0;
    const uint64_t half      = 125000000u / (2u * 100000u);
    const uint8_t data[2]    = {1u, 2u};
    // D/C falls for the command and rises for the data.
    ASSERT_TRUE(dev.transfer(command, data::ConstDataSpan{data, 2u}, data::DataSpan{}).has_value());
    EXPECT_GE(lhal_fake_pico::busyWaitCycles(), 2u * half);
    // The next command follows data in the same Access.
    lhal_fake_pico::busyWaitCycles() = 0;
    ASSERT_TRUE(dev.transfer(command, data::ConstDataSpan{data, 2u}, data::DataSpan{}).has_value());
    EXPECT_GE(lhal_fake_pico::busyWaitCycles(), 2u * half);
    ASSERT_TRUE(dev.endAccess().has_value());
}

TEST(PicoSdkSpi, RecoverStopsTheWireAndTheBusWorksAgain)
{
    resetAllFakes();
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5)};
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource src;
    src.addChunk(std::vector<uint8_t>(64u, 0x11u));
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &src, 64u, nullptr, 0u).has_value());
    (void)spi::detail::DeferredTx::finishStuck(dev, Error::TIMEOUT_ERROR);
    EXPECT_FALSE(lhal_fake_pico::fakeGpioPins()[5].out_level);

    lhal_fake_pico::busyWaitCycles() = 0;
    const auto recovered             = spi::detail::DeferredTx::recover(dev);
    EXPECT_GT(lhal_fake_pico::busyWaitCycles(), 0u);
    EXPECT_EQ(recovered.ending(), lhal::v2::bus::EndState::Released);
    EXPECT_TRUE(lhal_fake_pico::fakeDma().ch[0].aborted);
    EXPECT_TRUE(lhal_fake_pico::fakeGpioPins()[5].out_level);
    EXPECT_EQ(src.active_leases, 0u);
    ASSERT_TRUE(dev.beginAccess().has_value());
    EXPECT_TRUE(dev.endAccess().has_value());
}

TEST(PicoSdkSpi, HalfDuplexSendsThenReceives)
{
    resetAllFakes();
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3).setPinMiso(0)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5).setDataPath(spi::DataPath::HalfDuplex)};
    ASSERT_TRUE(dev.beginAccess().has_value());
    auto& wire           = lhal_fake_pico::fakeSpiStates()[0];
    const uint8_t cmd[2] = {0x9Fu, 0x01u};
    uint8_t rx[2]{};
    auto r = dev.transfer(spi::TransferDesc{}, data::ConstDataSpan{cmd, 2u}, data::DataSpan{rx, 2u});
    ASSERT_TRUE(r.has_value()) << lhal::v2::error::toString(r.error());
    EXPECT_EQ(wire.tx_log, (std::vector<uint8_t>{0x9Fu, 0x01u, 0xFFu, 0xFFu}));
    EXPECT_FALSE(wire.busy);
    ASSERT_TRUE(dev.endAccess().has_value());
}

TEST(PicoSdkSpi, SourceStillBeingFilledKeepsTheTransferOpen)
{
    resetAllFakes();
    lhal_fake_pico::fakeDma().auto_step_on_wait = true;
    lhal_fake_pico::fakeDma().leave_spi_busy    = false;
    spi::Bus_picosdk bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(2).setPinMosi(3)).has_value());
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}.setPinCs(5)};
    ASSERT_TRUE(dev.beginAccess().has_value());
    for (const size_t len : {size_t{8}, size_t{64}}) {
        ScriptedLeaseSource src;
        src.is_closed = false;
        ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &src, len, nullptr, 0u).has_value());
        EXPECT_TRUE(dev.transferBusy());
        src.addChunk(std::vector<uint8_t>(len, 0x5Au));
        auto step = spi::detail::DeferredTx::waitStep(dev);
        ASSERT_TRUE(step.has_value());
        if (*step) {
            step = spi::detail::DeferredTx::waitStep(dev);
            ASSERT_TRUE(step.has_value());
        }
        EXPECT_FALSE(*step);
    }
    ASSERT_TRUE(dev.endAccess().has_value());

    // A blocking end cannot wait for data that nobody will add.
    ASSERT_TRUE(dev.beginAccess().has_value());
    ScriptedLeaseSource empty;
    empty.is_closed = false;
    ASSERT_TRUE(dev.transfer(spi::TransferDesc{}, &empty, 8u, nullptr, 0u).has_value());
    auto ended = dev.endAccess();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), Error::BUFFER_UNDERFLOW);
}

TEST(PicoSdkSpi, SpiDisplayStripSessionUsesDeferredTx)
{
    resetAllFakes();
    lhal_fake_pico::fakeDma().auto_step_on_wait = true;
    lhal_fake_pico::fakeDma().leave_spi_busy    = false;

    lhal::v2::Hal hal;
    ASSERT_TRUE(hal.begin().has_value());
    auto bus = hal.SPI.acquire(spi::BusConfig{}.setPinClk(2).setPinMosi(3));
    ASSERT_TRUE(bus.has_value()) << lhal::v2::error::toString(bus.error());

    lhal::v2::display::SpiDisplay disp;
    auto cfg = lhal::v2::display::SpiPanelConfig::withDcPin(4, 32u, 16u).setPinCs(5);
    ASSERT_EQ(disp.begin(*bus, cfg), LHAL_IF_V2_OK);

    lhal::v2::display::StripSession strips{disp.handle(), lhal::v2::display::StripSessionConfig{8u, 2u}};
    ASSERT_TRUE(strips.valid());
    EXPECT_EQ(strips.mode(), lhal::v2::display::StripSession::Mode::SpiPipeline);
    ASSERT_EQ(strips.beginFrame(), LHAL_IF_V2_OK);
    size_t strip_count = 0;
    while (auto strip = strips.borrow()) {
        std::memset(strip.data(), 0x7Eu, static_cast<size_t>(strip.view().raw.stride_bytes) * strip.height());
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
        ++strip_count;
    }
    EXPECT_EQ(strip_count, 2u);
    ASSERT_EQ(strips.endFrame(), LHAL_IF_V2_OK);
    ASSERT_EQ(strips.finish(), LHAL_IF_V2_OK);
    EXPECT_GT(lhal_fake_pico::fakeDma().ch[0].start_calls, 0u);
    EXPECT_GT(lhal_fake_pico::fakeSpiStates()[0].tx_log.size(), 0u);

    disp.end();
    EXPECT_TRUE(hal.SPI.close(*bus).has_value());
    (void)hal.end();
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
