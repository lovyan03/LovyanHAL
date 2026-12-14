// SPDX-License-Identifier: MIT
#include "../static_bus_view_contract.hpp"

#include <LovyanHAL.hpp>
#include <lhal/v2/hal/bus/local_backend.hpp>
#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

// i2s::Bus facade + i2s::BusView intern + RX / full-duplex
// tests.
//
// I2S is offered only by the espidf variant (ESP-only), so there is no I2S
// backend on a native build. To exercise the facade + BusView + the RX path on
// the host, this file defines a TEST-LOCAL fake backend (no public surface
// change): it accepts any pins and loops writes into an internal FIFO that
// reads drain (so a TX write followed by an RX read round-trips the bytes).
// Tests focus on facade construction, write / read forwarding, the query API,
// BusView interning by (BCLK, WS, DOUT, DIN), the RxAccessor, full duplex, and
// the role config field.

namespace lhal::v2::i2s {

// Test-only portable provider keeps the production variant landscape
// unchanged while letting BusView acquire run natively.
using FakeBusConfig = IBusConfig;

class FakeBus : public IBus {
public:
    ::lhal::v2::result_t<void> endOperationBackend(
        ::lhal::v2::bus::OperationContext<::lhal::v2::i2s::AccessConfig>& context) override
    {
        context.runtime.ending = ::lhal::v2::bus::EndState::Released;
        return {};
    }

    lhal::v2::result_t<void> init(const FakeBusConfig& cfg)
    {
        if (cfg.pin_bclk < 0 || cfg.pin_ws < 0 || (cfg.pin_dout < 0 && cfg.pin_din < 0)) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
        }
        _config = cfg;  // slice pins/kind for getConfig()
        return {};
    }

    // Drains the source into an internal FIFO and reports the bytes accepted, so
    // the facade's write-forwarding is observable and a later read() returns the
    // same bytes (the loopback used by the full-duplex test).
    lhal::v2::result_t<size_t> writeBackend(bus::OperationContext<AccessConfig>&, data::Source* src,
                                               size_t len) override
    {
        // Mirror the espidf direction guard: writing on an RX-only bus (no DOUT)
        // is not supported, so the wrong-direction guard is exercised here.
        if (_config.pin_dout < 0) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::UNSUPPORTED);
        }
        size_t done = 0;
        if (src != nullptr) {
            while (!src->eof() && done < len) {
                auto span = src->peek(len - done);
                if (!span.has_value() || span.value().size == 0) {
                    break;
                }
                _fifo.insert(_fifo.end(), span.value().data, span.value().data + span.value().size);
                if (!src->advance(span.value().size).has_value()) {
                    break;
                }
                done += span.value().size;
            }
        }
        return done;
    }

    lhal::v2::result_t<size_t> writableBytesBackend(bus::OperationContext<AccessConfig>&) override
    {
        // RX-only bus (no DOUT): nothing is writable (mirrors the espidf guard).
        if (_config.pin_dout < 0) {
            return static_cast<size_t>(0);
        }
        return _config.tx_buffer_size;
    }

    // Pushes up to `len` FIFO bytes into the sink and reports the count drained,
    // so the facade's read-forwarding is observable.
    lhal::v2::result_t<size_t> readBackend(bus::OperationContext<AccessConfig>&, data::Sink* dst,
                                              size_t len) override
    {
        // Mirror the espidf direction guard: reading on a TX-only bus (no DIN)
        // is not supported, so the wrong-direction guard is exercised here.
        if (_config.pin_din < 0) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::UNSUPPORTED);
        }
        size_t done = 0;
        if (dst != nullptr) {
            while (!_fifo.empty() && done < len) {
                auto reserved = dst->reserve(len - done);
                if (!reserved.has_value() || reserved.value().size == 0) {
                    break;
                }
                const size_t take = std::min(reserved.value().size, _fifo.size());
                for (size_t i = 0; i < take; ++i) {
                    reserved.value().data[i] = _fifo[i];
                }
                if (!dst->commit(take).has_value()) {
                    break;
                }
                _fifo.erase(_fifo.begin(), _fifo.begin() + static_cast<std::vector<uint8_t>::difference_type>(take));
                done += take;
            }
        }
        return done;
    }

    lhal::v2::result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>&) override
    {
        // TX-only bus (no DIN): nothing is readable (mirrors the espidf guard).
        if (_config.pin_din < 0) {
            return static_cast<size_t>(0);
        }
        return _fifo.size();
    }

private:
    std::vector<uint8_t> _fifo;
};

result_t<std::unique_ptr<IBus>> makeFakeBackend(const bus::LocalResourceContext&, const IBusConfig& cfg)
{
    std::unique_ptr<FakeBus> backend{new (std::nothrow) FakeBus()};
    if (!backend) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto initialized = backend->init(cfg);
    if (!initialized.has_value()) {
        return lhal::v2::make_unexpected(initialized.error());
    }
    return std::unique_ptr<IBus>{std::move(backend)};
}

result_t<void> initFakeFacade(Bus& facade, const IBusConfig& cfg)
{
    auto backend = makeFakeBackend({}, cfg);
    if (!backend.has_value()) {
        return lhal::v2::make_unexpected(backend.error());
    }
    return facade.adoptPortableBackend(std::move(backend.value()), cfg);
}

struct FakeHal {
    bus::LocalBackend backend;
    bus::LocalPortableProvider<BusTraits> provider{&makeFakeBackend};
    BusView I2S{&backend};

    FakeHal()
    {
        backend.registerPortableProvider(provider);
    }
};

}  // namespace lhal::v2::i2s

namespace {
namespace v2 = lhal::v2;
}

// ---- i2s::Bus facade -----------------------------------------------

TEST(I2sBusFacade, InitWithFakeBackendSucceeds)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;
    cfg.pin_din  = 7;
    auto r       = v2::i2s::initFakeFacade(facade, cfg);
    ASSERT_TRUE(r.has_value());
}

TEST(I2sBusFacade, InitRejectsIncompleteStandardWiring)
{
    const auto expect_invalid = [](v2::i2s::FakeBusConfig cfg) {
        v2::i2s::Bus facade;
        auto r = v2::i2s::initFakeFacade(facade, cfg);
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), v2::error::error_t::INVALID_ARGUMENT) << "err=" << v2::error::toString(r.error());
    };

    v2::i2s::FakeBusConfig missing_bclk;
    missing_bclk.pin_ws   = 5;
    missing_bclk.pin_dout = 6;
    expect_invalid(missing_bclk);

    v2::i2s::FakeBusConfig missing_ws;
    missing_ws.pin_bclk = 4;
    missing_ws.pin_din  = 7;
    missing_ws.role     = v2::i2s::IBusConfig::Role::Slave;
    expect_invalid(missing_ws);

    v2::i2s::FakeBusConfig missing_data;
    missing_data.pin_bclk = 4;
    missing_data.pin_ws   = 5;
    expect_invalid(missing_data);
}

TEST(I2sBusFacade, WriteForwardedToBackend)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    const uint8_t payload[] = {0x01, 0x02, 0x03, 0x04};
    v2::data::MemorySource src{v2::data::ConstDataSpan{payload, sizeof(payload)}};
    v2::i2s::AccessConfig acc{};
    v2::i2s::TxAccessor tx{facade, acc};
    auto r = tx.write(src, sizeof(payload));
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), sizeof(payload));
}

TEST(I2sBusFacade, WritableBytesForwardedToBackend)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk       = 4;
    cfg.pin_ws         = 5;
    cfg.pin_dout       = 6;  // TX wired so writableBytes is meaningful
    cfg.tx_buffer_size = 4096;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::TxAccessor tx{facade, acc};
    auto r = tx.writableBytes();
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), 4096u);
}

TEST(I2sBusFacade, QueryApiBeforeInitReturnsDefaults)
{
    v2::i2s::Bus facade;
    // No backend yet — the base-class safe defaults apply.
    EXPECT_EQ(facade.backendKind(), v2::types::backend_kind_t::Software);
    EXPECT_EQ(facade.controllerId(), -1);
    EXPECT_EQ(facade.maxFrequency(), 0u);
}

// ---- i2s::BusView intern -------------------------------------------

TEST(I2sBusView, SamePinsReturnSameInstance)
{
    v2::i2s::FakeHal hal;

    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 8;
    cfg.pin_ws   = 9;
    cfg.pin_dout = 10;
    cfg.pin_din  = 11;

    auto a = hal.I2S.acquire(cfg);
    ASSERT_TRUE(a.has_value()) << "first acquire should succeed";
    ASSERT_TRUE(a.value()) << "returned shared_ptr must be non-null";

    auto b = hal.I2S.acquire(cfg);
    ASSERT_TRUE(b.has_value()) << "second acquire with same pins should succeed";
    EXPECT_EQ(a.value(), b.value()) << "same wiring -> same interned instance";
}

TEST(I2sBusView, SameIdentityWithDifferentRoleIsRejected)
{
    v2::i2s::FakeHal hal;

    v2::i2s::FakeBusConfig cfg_a;
    cfg_a.pin_bclk = 20;
    cfg_a.pin_ws   = 21;
    cfg_a.pin_dout = 22;
    cfg_a.pin_din  = 23;
    cfg_a.role     = v2::i2s::IBusConfig::Role::Master;

    v2::i2s::FakeBusConfig cfg_b = cfg_a;
    cfg_b.role                   = v2::i2s::IBusConfig::Role::Slave;  // same wiring, different clock ownership

    auto a = hal.I2S.acquire(cfg_a);
    ASSERT_TRUE(a.has_value());

    auto b = hal.I2S.acquire(cfg_b);
    ASSERT_FALSE(b.has_value());
    EXPECT_EQ(b.error(), v2::error::error_t::INVALID_STATE);
}

TEST(I2sBusView, DifferentBclkPinsReturnDistinctInstances)
{
    v2::i2s::FakeHal hal;

    v2::i2s::FakeBusConfig cfg_a;
    cfg_a.pin_bclk = 12;
    cfg_a.pin_ws   = 13;
    cfg_a.pin_dout = 14;
    cfg_a.pin_din  = 15;

    v2::i2s::FakeBusConfig cfg_b;
    cfg_b.pin_bclk = 16;  // different BCLK -> different bus
    cfg_b.pin_ws   = 13;
    cfg_b.pin_dout = 14;
    cfg_b.pin_din  = 15;

    auto a = hal.I2S.acquire(cfg_a);
    auto b = hal.I2S.acquire(cfg_b);
    ASSERT_TRUE(a.has_value());
    ASSERT_TRUE(b.has_value());
    EXPECT_NE(a.value(), b.value()) << "different BCLK -> distinct instances";
}

TEST(I2sBusView, TypedAcquireRejectsIncompleteStandardWiring)
{
    v2::i2s::FakeHal hal;

    const auto expect_invalid = [&hal](v2::i2s::FakeBusConfig cfg) {
        auto r = hal.I2S.acquire(cfg);
        ASSERT_FALSE(r.has_value());
        EXPECT_EQ(r.error(), v2::error::error_t::INVALID_ARGUMENT) << "err=" << v2::error::toString(r.error());
    };

    v2::i2s::FakeBusConfig missing_bclk;
    missing_bclk.pin_ws   = 4;
    missing_bclk.pin_dout = 5;
    expect_invalid(missing_bclk);

    v2::i2s::FakeBusConfig missing_ws;
    missing_ws.pin_bclk = 3;
    missing_ws.pin_din  = 5;
    missing_ws.role     = v2::i2s::IBusConfig::Role::Slave;
    expect_invalid(missing_ws);

    v2::i2s::FakeBusConfig missing_data;
    missing_data.pin_bclk = 3;
    missing_data.pin_ws   = 4;
    expect_invalid(missing_data);
}

TEST(I2sBusView, AcquiredBusReturnsKindI2S)
{
    v2::i2s::FakeHal hal;

    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 17;
    cfg.pin_ws   = 18;
    cfg.pin_dout = 19;
    cfg.pin_din  = 20;

    auto r = hal.I2S.acquire(cfg);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(lhal_test_support::peekBus(r.value())->getBusKind(), v2::types::bus_kind_t::I2S);
}

TEST(I2sBusView, StaticPolicyCommitIsNoop)
{
    v2::i2s::FakeHal hal;
    v2::test::bus_contract::expectStaticCommitSurface(hal.I2S);
}

TEST(I2sBusView, LogicalAcquireSharesPortableBus)
{
    v2::i2s::FakeHal hal;
    v2::i2s::LogicalBusConfig req;
    req.pin_bclk                        = 21;
    req.pin_ws                          = 22;
    req.pin_dout                        = 23;
    v2::i2s::LogicalBusConfig unset_pin = req;
    unset_pin.pin_bclk                  = -1;

    v2::test::bus_contract::expectStaticLogicalAcquireContract<v2::i2s::BusTraits>(hal.I2S, req, unset_pin);
}

TEST(I2sAccessor, InvalidFormatIsRejectedBeforeStartingEitherChannel)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig bus_cfg;
    bus_cfg.pin_bclk = 4;
    bus_cfg.pin_ws   = 5;
    bus_cfg.pin_dout = 6;
    bus_cfg.pin_din  = 7;
    auto initialized = v2::i2s::initFakeFacade(facade, bus_cfg);
    ASSERT_TRUE(initialized.has_value()) << v2::error::toString(initialized.error());

    const auto invalid = v2::i2s::AccessConfig{}.setBitsPerSample(24);
    v2::i2s::Accessor dev{facade, invalid};
    auto begun = dev.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), v2::error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(dev.inAccess());

    auto configured = dev.setConfig(v2::i2s::AccessConfig{}.setChannels(3));
    ASSERT_FALSE(configured.has_value());
    EXPECT_EQ(configured.error(), v2::error::error_t::INVALID_ARGUMENT);
    configured = dev.setConfig(v2::i2s::AccessConfig{}.setChannels(1));
    ASSERT_TRUE(configured.has_value()) << v2::error::toString(configured.error());
    EXPECT_EQ(dev.getConfig().channels, 1u);
}

// A TxAccessor built from the acquire temporary reaches the bus through the
// handle (i2s TxAccessor is also a StreamWriter, so the handle ctor must
// forward through the multiple-inheritance base).
TEST(I2sBusViewHandle, AccessorBuiltFromTheAcquireTemporaryReachesTheBus)
{
    v2::i2s::FakeHal hal;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 8;
    cfg.pin_ws   = 9;
    cfg.pin_dout = 10;
    v2::i2s::AccessConfig acc{};

    // The accessor keeps only the handle; the registry keeps the bus open,
    // and the bus is resolved only while an Access is open.
    v2::i2s::TxAccessor tx{hal.I2S.acquire(cfg).value(), acc};
    ASSERT_TRUE(tx.beginAccess().has_value());
    EXPECT_EQ(tx.getBusConfig().getBusKind(), v2::types::bus_kind_t::I2S);
    EXPECT_TRUE(tx.endAccess().has_value());
}

// ---- i2s::Bus facade RX forward ------------------------------------

TEST(I2sBusFacade, ReadForwardedToBackend)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;  // TX wired to prime the loopback FIFO
    cfg.pin_din  = 7;  // RX wired so the read path is supported
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    // Prime the FIFO via a write, then read it back through the facade.
    const uint8_t payload[] = {0x10, 0x20, 0x30, 0x40};
    v2::data::MemorySource src{v2::data::ConstDataSpan{payload, sizeof(payload)}};
    v2::i2s::AccessConfig acc{};
    v2::i2s::Accessor io{facade, acc};
    ASSERT_TRUE(io.write(src, sizeof(payload)).has_value());

    uint8_t out[sizeof(payload)] = {};
    v2::data::MemorySink sink{v2::data::DataSpan{out, sizeof(out)}};
    auto r = io.read(sink, sizeof(out));
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), sizeof(payload));
    EXPECT_EQ(0, std::memcmp(payload, out, sizeof(payload)));
}

TEST(I2sBusFacade, ReadableBytesForwardedToBackend)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;  // TX wired to prime the loopback FIFO
    cfg.pin_din  = 7;  // RX wired so readableBytes is meaningful
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::Accessor io{facade, acc};
    // Empty FIFO -> 0 readable.
    auto r0 = io.readableBytes();
    ASSERT_TRUE(r0.has_value());
    EXPECT_EQ(r0.value(), 0u);

    const uint8_t payload[] = {0x01, 0x02, 0x03};
    v2::data::MemorySource src{v2::data::ConstDataSpan{payload, sizeof(payload)}};
    ASSERT_TRUE(io.write(src, sizeof(payload)).has_value());

    auto r1 = io.readableBytes();
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(r1.value(), sizeof(payload));
}

// ---- Wrong-direction guards: no lazy channel for the unwired direction ----

// TX-only bus (DOUT wired, DIN = -1): the read path is not supported and the
// readable-bytes query reports zero. On espidf these return BEFORE ensureChannel
// so no RX channel is created as a side effect; the fake mirrors the guard.
TEST(I2sBusFacade, TxOnlyRejectsReadAndReportsZeroReadable)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;
    cfg.pin_din  = -1;  // TX-only wiring
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::RxAccessor rx{facade, acc};
    uint8_t out[4] = {};
    v2::data::MemorySink sink{v2::data::DataSpan{out, sizeof(out)}};
    auto rd = rx.read(sink, sizeof(out));
    ASSERT_FALSE(rd.has_value());
    EXPECT_EQ(rd.error(), v2::error::error_t::UNSUPPORTED);

    auto rb = rx.readableBytes();
    ASSERT_TRUE(rb.has_value());
    EXPECT_EQ(rb.value(), 0u);
}

// RX-only bus (DIN wired, DOUT = -1): the write path is not supported and the
// writable-bytes query reports zero. Mirrors the espidf guard that returns
// BEFORE ensureChannel so no TX channel is created as a side effect.
TEST(I2sBusFacade, RxOnlyRejectsWriteAndReportsZeroWritable)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = -1;  // RX-only wiring
    cfg.pin_din  = 6;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::TxAccessor tx{facade, acc};
    const uint8_t payload[] = {0x01, 0x02, 0x03, 0x04};
    v2::data::MemorySource src{v2::data::ConstDataSpan{payload, sizeof(payload)}};
    auto wr = tx.write(src, sizeof(payload));
    ASSERT_FALSE(wr.has_value());
    EXPECT_EQ(wr.error(), v2::error::error_t::UNSUPPORTED);

    auto wb = tx.writableBytes();
    ASSERT_TRUE(wb.has_value());
    EXPECT_EQ(wb.value(), 0u);
}

// ---- i2s::RxAccessor -----------------------------------------------

TEST(I2sRxAccessor, ReadDrainsBus)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;
    cfg.pin_din  = 7;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    // Prime the FIFO directly through a TX accessor, then drain via RX accessor.
    v2::i2s::TxAccessor tx{facade, acc};
    const uint8_t payload[] = {0xAA, 0xBB, 0xCC, 0xDD};
    ASSERT_TRUE(tx.write(payload, sizeof(payload)).has_value());

    v2::i2s::RxAccessor rx{facade, acc};
    uint8_t out[sizeof(payload)] = {};
    auto r                       = rx.read(out, sizeof(out));
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r.value(), sizeof(payload));
    EXPECT_EQ(0, std::memcmp(payload, out, sizeof(payload)));
}

TEST(I2sRxAccessor, ReadableBytesReportsBuffered)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 4;
    cfg.pin_ws   = 5;
    cfg.pin_dout = 6;
    cfg.pin_din  = 7;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::RxAccessor rx{facade, acc};
    auto empty = rx.readableBytes();
    ASSERT_TRUE(empty.has_value());
    EXPECT_EQ(empty.value(), 0u);

    v2::i2s::TxAccessor tx{facade, acc};
    const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44, 0x55};
    ASSERT_TRUE(tx.write(payload, sizeof(payload)).has_value());

    auto buffered = rx.readableBytes();
    ASSERT_TRUE(buffered.has_value());
    EXPECT_EQ(buffered.value(), sizeof(payload));
}

// An RxAccessor built from the acquire temporary reaches the bus through the
// handle (the handle ctor must forward through the StreamReader
// multiple-inheritance base, like the TX test).
TEST(I2sRxBusViewHandle, AccessorBuiltFromTheAcquireTemporaryReachesTheBus)
{
    v2::i2s::FakeHal hal;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 30;
    cfg.pin_ws   = 31;
    cfg.pin_din  = 32;
    v2::i2s::AccessConfig acc{};

    v2::i2s::RxAccessor rx{hal.I2S.acquire(cfg).value(), acc};
    ASSERT_TRUE(rx.beginAccess().has_value());
    EXPECT_EQ(rx.getBusConfig().getBusKind(), v2::types::bus_kind_t::I2S);
    EXPECT_TRUE(rx.endAccess().has_value());
}

// ---- Full duplex: independent TX / RX channel locks --------------------------

TEST(I2sFullDuplex, WriteThenReadRoundTrips)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 40;
    cfg.pin_ws   = 41;
    cfg.pin_dout = 42;  // full-duplex wiring: both DOUT and DIN
    cfg.pin_din  = 43;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::TxAccessor tx{facade, acc};
    v2::i2s::RxAccessor rx{facade, acc};

    // TX and RX hold independent channel locks: holding the TX window open must
    // not block taking the RX window (a single-mutex bus would deadlock here).
    ASSERT_TRUE(tx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(rx.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value())
        << "RX lock must be independent of the held TX lock";
    ASSERT_TRUE(rx.endAccess().has_value());
    ASSERT_TRUE(tx.endAccess().has_value());

    const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34};
    auto wrote              = tx.write(payload, sizeof(payload));
    ASSERT_TRUE(wrote.has_value());
    EXPECT_EQ(wrote.value(), sizeof(payload));

    uint8_t out[sizeof(payload)] = {};
    auto got                     = rx.read(out, sizeof(out));
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got.value(), sizeof(payload));
    EXPECT_EQ(0, std::memcmp(payload, out, sizeof(payload)));
}

// The bundled Accessor (TX + RX) opens both channels and round-trips.
TEST(I2sFullDuplex, BundledAccessorRoundTrips)
{
    v2::i2s::Bus facade;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 44;
    cfg.pin_ws   = 45;
    cfg.pin_dout = 46;
    cfg.pin_din  = 47;
    ASSERT_TRUE(v2::i2s::initFakeFacade(facade, cfg).has_value());

    v2::i2s::AccessConfig acc{};
    v2::i2s::Accessor dev{facade, acc};

    const uint8_t payload[] = {0x55, 0x66, 0x77, 0x88};
    ASSERT_TRUE(dev.write(payload, sizeof(payload)).has_value());

    uint8_t out[sizeof(payload)] = {};
    auto got                     = dev.read(out, sizeof(out));
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got.value(), sizeof(payload));
    EXPECT_EQ(0, std::memcmp(payload, out, sizeof(payload)));
}

// ---- Role config field -------------------------------------------------------

TEST(I2sRole, RoleRidesOnAcquiredBusConfig)
{
    v2::i2s::FakeHal hal;
    v2::i2s::FakeBusConfig cfg;
    cfg.pin_bclk = 50;
    cfg.pin_ws   = 51;
    cfg.pin_din  = 52;
    cfg.role     = v2::i2s::IBusConfig::Role::Slave;

    auto r = hal.I2S.acquire(cfg);
    ASSERT_TRUE(r.has_value());
    // The acquired bus exposes the role that was set on the config (getConfig()
    // is covariant on i2s::IBus, so role survives the facade's slice to _config).
    EXPECT_EQ(lhal_test_support::peekBus(r.value())->getConfig().role, v2::i2s::IBusConfig::Role::Slave);
}

TEST(I2sRole, DefaultRoleIsMaster)
{
    v2::i2s::IBusConfig cfg;
    EXPECT_EQ(cfg.role, v2::i2s::IBusConfig::Role::Master);
}

// gtest main (PlatformIO collects this via test_filter=v2/native/*).
int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    return RUN_ALL_TESTS();
}
