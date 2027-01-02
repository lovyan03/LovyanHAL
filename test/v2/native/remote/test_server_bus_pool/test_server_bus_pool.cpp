#include "support/transfer_result_assert.hpp"
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL_remote.hpp>
#include <lhal/v2/hal/remote/server_bus_pool.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace {

using namespace lhal::v2;

#define EXPECT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        ASSERT_TRUE(lhal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(lhal_test_support::resultError(m5hal_result)); \
    } while (false)

void expectError(const result_t<void>& r, error::error_t expected)
{
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), expected) << "err=" << error::toString(r.error());
}

template <size_t N>
data::ConstDataSpan spanOf(const std::array<uint8_t, N>& bytes)
{
    return data::ConstDataSpan{bytes.data(), bytes.size()};
}

template <size_t N>
void putI16LE(std::array<uint8_t, N>& out, size_t offset, int16_t value)
{
    const auto v    = static_cast<uint16_t>(value);
    out[offset]     = static_cast<uint8_t>(v & 0xFFu);
    out[offset + 1] = static_cast<uint8_t>(v >> 8);
}

std::array<uint8_t, 11> i2sConfig(int16_t bclk, int16_t ws, int16_t dout, int16_t din, uint8_t role = 0)
{
    std::array<uint8_t, 11> out{};
    putI16LE(out, 0, bclk);
    putI16LE(out, 2, ws);
    putI16LE(out, 4, dout);
    putI16LE(out, 6, din);
    out[8]  = role;
    out[9]  = 8;
    out[10] = 8;
    return out;
}

std::array<uint8_t, 5> pdmConfig(int16_t clk, int16_t din, uint8_t rxkb = 8)
{
    std::array<uint8_t, 5> out{};
    putI16LE(out, 0, clk);
    putI16LE(out, 2, din);
    out[4] = rxkb;
    return out;
}

std::array<uint8_t, 4> i2cConfig(int16_t scl, int16_t sda)
{
    std::array<uint8_t, 4> out{};
    putI16LE(out, 0, scl);
    putI16LE(out, 2, sda);
    return out;
}

std::array<uint8_t, 5> i2cConfigWithExtraByte(int16_t scl, int16_t sda, uint8_t extra)
{
    std::array<uint8_t, 5> out{};
    const auto base = i2cConfig(scl, sda);
    out[0]          = base[0];
    out[1]          = base[1];
    out[2]          = base[2];
    out[3]          = base[3];
    out[4]          = extra;
    return out;
}

size_t usedI2CSlots(const remote::ServerPhysicalBusPool& phys)
{
    size_t count = 0;
    for (const auto& slot : phys.slots) {
        if (slot.used && slot.kind == types::bus_kind_t::I2C) {
            ++count;
        }
    }
    return count;
}

const remote::PhysBusSlot* firstUsedI2CSlot(const remote::ServerPhysicalBusPool& phys)
{
    for (const auto& slot : phys.slots) {
        if (slot.used && slot.kind == types::bus_kind_t::I2C) {
            return &slot;
        }
    }
    return nullptr;
}

const remote::I2CSlot* findI2CBinding(const remote::ServerBusPool& pool, uint8_t bus_id)
{
    for (size_t i = 0; i < remote::kServerBusPoolSlots; ++i) {
        if (pool.i2c[i].used && pool.i2c[i].bus_id == bus_id) {
            return &pool.i2c[i];
        }
    }
    return nullptr;
}

struct ServerCtx {
    explicit ServerCtx(remote::ServerPhysicalBusPool& phys_pool) : server{data::DataSpan{scratch, sizeof(scratch)}}
    {
        pool.server = &server;
        pool.phys   = &phys_pool;
    }

    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server;
    remote::ServerBusPool pool;
};

result_t<void> createI2C(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::I2C, bus_id, pin_config);
}

result_t<void> releaseI2C(ServerCtx& ctx, uint8_t bus_id)
{
    return remote::ServerBusPool::handler(&ctx.pool, false, types::bus_kind_t::I2C, bus_id, {nullptr, 0});
}

result_t<void> createI2S(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::I2S, bus_id, pin_config);
}

result_t<void> createPDM(ServerCtx& ctx, uint8_t bus_id, data::ConstDataSpan pin_config)
{
    return remote::ServerBusPool::handler(&ctx.pool, true, types::bus_kind_t::PDM, bus_id, pin_config);
}

class ServerBusPoolPhysicalSharing : public ::testing::Test {
protected:
    void SetUp() override
    {
        EXPECT_OK_RESULT(Lovyan_Hal.begin());
    }
};

TEST_F(ServerBusPoolPhysicalSharing, SamePinConfigSharesOnePhysicalSlot)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 1, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 1, spanOf(cfg)));

    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 2u);
    ASSERT_NE(findI2CBinding(a.pool, 1), nullptr);
    ASSERT_NE(findI2CBinding(b.pool, 1), nullptr);

    EXPECT_OK_RESULT(releaseI2C(a, 1));
    EXPECT_OK_RESULT(releaseI2C(b, 1));
}

TEST_F(ServerBusPoolPhysicalSharing, ReleaseAllRemovesAdvertisedCapabilities)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    // Create one dynamic bus per kind this environment can create; every
    // kind releaseAll touches must withdraw its advertised capability.
    size_t created = 0;
    EXPECT_OK_RESULT(createI2C(a, 1, spanOf(i2cConfig(22, 21))));
    ++created;
    {
        spi::IBusConfig cfg{};
        cfg.pin_clk  = 18;
        cfg.pin_mosi = 23;
        cfg.pin_miso = 19;
        uint8_t bytes[bus::WireCodec<spi::IBusConfig>::kSize];
        auto encoded = bus::WireCodec<spi::IBusConfig>::encode({bytes, sizeof(bytes)}, cfg);
        ASSERT_TRUE(encoded.has_value());
        SCOPED_TRACE("SPI");
        EXPECT_OK_RESULT(remote::ServerBusPool::handler(&a.pool, true, types::bus_kind_t::SPI, 1,
                                                        data::ConstDataSpan{bytes, encoded.value()}));
        ++created;
    }
    {
        uart::IBusConfig cfg{};
        cfg.pin_tx = 17;
        cfg.pin_rx = 16;
        uint8_t bytes[bus::WireCodec<uart::IBusConfig>::kSize];
        auto encoded = bus::WireCodec<uart::IBusConfig>::encode({bytes, sizeof(bytes)}, cfg);
        ASSERT_TRUE(encoded.has_value());
        SCOPED_TRACE("UART");
        // UART dynamic creation exists only in the ESP-IDF provider
        // build; elsewhere the handler reports UNSUPPORTED and there is
        // no capability to withdraw.
        auto created_uart = remote::ServerBusPool::handler(&a.pool, true, types::bus_kind_t::UART, 1,
                                                           data::ConstDataSpan{bytes, encoded.value()});
        if (created_uart.has_value()) {
            ++created;
        } else {
            EXPECT_EQ(created_uart.error(), error::error_t::UNSUPPORTED);
        }
    }
    {
        SCOPED_TRACE("I2S");
        auto created_i2s = createI2S(a, 1, spanOf(i2sConfig(24, 25, 26, 27)));
        if (created_i2s.has_value()) {
            ++created;
        } else {
            EXPECT_EQ(created_i2s.error(), error::error_t::UNSUPPORTED);
        }
    }
    {
        SCOPED_TRACE("PDM");
        auto created_pdm = createPDM(a, 1, spanOf(pdmConfig(24, 26)));
        if (created_pdm.has_value()) {
            ++created;
        } else {
            EXPECT_EQ(created_pdm.error(), error::error_t::UNSUPPORTED);
        }
    }
    ASSERT_GE(created, 2u);
    ASSERT_EQ(a.server.capabilityCount(), created);
    EXPECT_OK_RESULT(a.pool.releaseAll());
    // The HelloResp source must not keep advertising a released dynamic bus.
    EXPECT_EQ(a.server.capabilityCount(), 0u);
}

TEST_F(ServerBusPoolPhysicalSharing, IndependentConnectionsCanCreateSixI2CBuses)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    for (uint8_t i = 0; i < 6; ++i) {
        const auto cfg = i2cConfig(static_cast<int16_t>(2 * i), static_cast<int16_t>(2 * i + 1));
        EXPECT_OK_RESULT(createI2C(i < 3 ? a : b, i % 3, spanOf(cfg)));
    }
    EXPECT_EQ(usedI2CSlots(phys), 6u);
    EXPECT_OK_RESULT(a.pool.releaseAll());
    EXPECT_OK_RESULT(b.pool.releaseAll());
}

TEST_F(ServerBusPoolPhysicalSharing, WireBindingBlocksEndUntilReleased)
{
    Hal hal;
    EXPECT_OK_RESULT(hal.begin());
    remote::ServerPhysicalBusPool phys{&hal};
    ServerCtx client{phys};
    EXPECT_OK_RESULT(createI2C(client, 0, spanOf(i2cConfig(22, 21))));
    expectError(hal.end(), error::error_t::BUSY);
    EXPECT_OK_RESULT(releaseI2C(client, 0));
    EXPECT_OK_RESULT(hal.end());
}

TEST_F(ServerBusPoolPhysicalSharing, AdoptedBindingSurvivesLastRelease)
{
    // Seed the entry normally published by Arduino adoptI2C with a host bus.
    Hal hal;
    EXPECT_OK_RESULT(hal.begin());
    remote::ServerPhysicalBusPool phys{&hal};
    ServerCtx client{phys};
    const auto cfg = i2cConfig(22, 21);
    auto acquired  = hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(acquired.has_value()) << error::toString(acquired.error());
    auto& entry  = phys.slots[0];
    entry.kind   = types::bus_kind_t::I2C;
    entry.handle = acquired.value().token();
    entry.used = entry.adopted = true;
    std::copy(cfg.begin(), cfg.end(), entry.cfg);
    entry.cfg_len = cfg.size();
    for (unsigned i = 0; i < 2; ++i) {
        EXPECT_OK_RESULT(createI2C(client, 0, spanOf(cfg)));
        EXPECT_EQ(firstUsedI2CSlot(phys)->handle, acquired.value().token());
        EXPECT_OK_RESULT(releaseI2C(client, 0));
        EXPECT_TRUE(entry.used);
        EXPECT_EQ(entry.refcount, 0u);
    }
    EXPECT_OK_RESULT(hal.end());
    EXPECT_OK_RESULT(hal.begin());
    EXPECT_OK_RESULT(createI2C(client, 0, spanOf(cfg)));
    EXPECT_NE(entry.handle, acquired.value().token());
    EXPECT_OK_RESULT(releaseI2C(client, 0));
    EXPECT_OK_RESULT(hal.end());
}

TEST_F(ServerBusPoolPhysicalSharing, SamePinsDifferentConfigBytesAreRejected)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg_a = i2cConfig(22, 21);
    const auto cfg_b = i2cConfigWithExtraByte(22, 21, 0xA5);

    EXPECT_OK_RESULT(createI2C(a, 2, spanOf(cfg_a)));
    expectError(createI2C(b, 2, spanOf(cfg_b)), error::error_t::INVALID_STATE);

    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_EQ(findI2CBinding(b.pool, 2), nullptr);

    EXPECT_OK_RESULT(releaseI2C(a, 2));
}

void expectAccessWorks(i2c::BusHandle handle)
{
    i2c::MasterAccessConfig cfg{};
    i2c::MasterAccessor accessor{handle, cfg};
    EXPECT_OK_RESULT(accessor.beginAccess(bus::WaitFor::ms(0)));
    EXPECT_OK_RESULT(accessor.endAccess());
}

TEST_F(ServerBusPoolPhysicalSharing, LastWireReleaseLeavesAppBusAvailable)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    auto app = phys.hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(app.has_value()) << error::toString(app.error());
    EXPECT_OK_RESULT(createI2C(client, 0, spanOf(i2cConfig(22, 21))));
    EXPECT_OK_RESULT(releaseI2C(client, 0));
    expectAccessWorks(app.value());
    EXPECT_OK_RESULT(phys.hal.I2C.close(app.value()));
}

TEST_F(ServerBusPoolPhysicalSharing, DuplicateWireIdRollbackLeavesAppBusAvailable)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    EXPECT_OK_RESULT(createI2C(client, 0, spanOf(i2cConfig(20, 19))));
    auto app = phys.hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(app.has_value()) << error::toString(app.error());
    expectError(createI2C(client, 0, spanOf(i2cConfig(22, 21))), error::error_t::INVALID_STATE);
    expectAccessWorks(app.value());
    EXPECT_OK_RESULT(phys.hal.I2C.close(app.value()));
    EXPECT_OK_RESULT(releaseI2C(client, 0));
}

TEST_F(ServerBusPoolPhysicalSharing, BusyReleaseReusesAndClosesBusAfterAccessEnds)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    const auto cfg = i2cConfig(22, 21);
    EXPECT_OK_RESULT(createI2C(client, 1, spanOf(cfg)));
    const auto* slot = firstUsedI2CSlot(phys);
    ASSERT_NE(slot, nullptr);
    const auto token = slot->handle;
    i2c::MasterAccessConfig hold_cfg{};
    i2c::MasterAccessor holder{i2c::BusHandle{token}, hold_cfg};
    EXPECT_OK_RESULT(holder.beginAccess(bus::WaitFor::ms(0)));
    expectError(releaseI2C(client, 1), error::error_t::BUSY);
    EXPECT_FALSE(slot->quarantined);
    EXPECT_EQ(slot->refcount, 0u);
    EXPECT_OK_RESULT(holder.endAccess());

    EXPECT_OK_RESULT(createI2C(client, 2, spanOf(cfg)));
    EXPECT_EQ(slot->handle, token);
    EXPECT_OK_RESULT(releaseI2C(client, 2));
    EXPECT_EQ(usedI2CSlots(phys), 0u);
    EXPECT_FALSE(bus::GlobalBusRegistry::instance().contains(token));
}

TEST_F(ServerBusPoolPhysicalSharing, LastReleaseReclaimsAnAlreadyClosedGeneration)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    EXPECT_OK_RESULT(createI2C(client, 1, spanOf(i2cConfig(22, 21))));
    const auto* slot = firstUsedI2CSlot(phys);
    ASSERT_NE(slot, nullptr);
    // Exercise the interval between runner unregistration and physical release.
    client.server.runner().unregisterI2C(1);
    EXPECT_OK_RESULT(phys.hal.I2C.close(i2c::BusHandle{slot->handle}));
    EXPECT_OK_RESULT(releaseI2C(client, 1));
    EXPECT_EQ(usedI2CSlots(phys), 0u);
}

class FailFirstClose : public i2c::IBus {
protected:
    bus::CloseOutcome closeBackend() override
    {
        if (failed) return bus::CloseOutcome::success();
        failed = true;
        return bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
    }

private:
    bool failed = false;
};

void failFirstClose(i2c::BusHandle handle)
{
    auto* facade = dynamic_cast<i2c::Bus*>(lhal_test_support::peekBus(handle));
    ASSERT_NE(facade, nullptr);
    EXPECT_OK_RESULT(facade->swapBackend(std::make_unique<FailFirstClose>(), bus::WaitFor::ms(0)));
}

TEST_F(ServerBusPoolPhysicalSharing, PartialTeardownQuarantinesPoolCreatedBus)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    const auto cfg = i2cConfig(22, 21);
    EXPECT_OK_RESULT(createI2C(client, 1, spanOf(cfg)));
    const auto* slot = firstUsedI2CSlot(phys);
    ASSERT_NE(slot, nullptr);
    i2c::BusHandle handle{slot->handle};
    failFirstClose(handle);
    expectError(releaseI2C(client, 1), error::error_t::IO_ERROR);
    EXPECT_TRUE(slot->quarantined);
    expectError(createI2C(client, 2, spanOf(cfg)), error::error_t::INVALID_STATE);
    EXPECT_EQ(slot->refcount, 0u);
    EXPECT_OK_RESULT(phys.hal.I2C.close(handle));
    EXPECT_OK_RESULT(createI2C(client, 2, spanOf(cfg)));
    EXPECT_OK_RESULT(releaseI2C(client, 2));
}

TEST_F(ServerBusPoolPhysicalSharing, ExternalPartialTeardownRejectsReuseOfBorrowedBus)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx client{phys};
    const auto cfg = i2cConfig(22, 21);
    auto app       = phys.hal.I2C.acquire(i2c::BusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(app.has_value()) << error::toString(app.error());
    EXPECT_OK_RESULT(createI2C(client, 1, spanOf(cfg)));
    EXPECT_OK_RESULT(releaseI2C(client, 1));
    const auto* slot = firstUsedI2CSlot(phys);
    ASSERT_NE(slot, nullptr);
    failFirstClose(app.value());
    expectError(phys.hal.I2C.close(app.value()), error::error_t::IO_ERROR);
    auto& registry = bus::GlobalBusRegistry::instance();
    EXPECT_TRUE(registry.contains(app.value().token()));
    EXPECT_FALSE(registry.isLive(app.value().token()));
    expectError(createI2C(client, 2, spanOf(cfg)), error::error_t::INVALID_STATE);
    EXPECT_EQ(slot->refcount, 0u);
    EXPECT_OK_RESULT(phys.hal.I2C.close(app.value()));
}

TEST_F(ServerBusPoolPhysicalSharing, ReleaseKeepsOtherBindingAndFreesWhenLastReferenceDrops)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 3, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 3, spanOf(cfg)));

    EXPECT_OK_RESULT(releaseI2C(a, 3));
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    ASSERT_NE(findI2CBinding(b.pool, 3), nullptr);
    EXPECT_NE(findI2CBinding(b.pool, 3)->acc, nullptr);

    EXPECT_OK_RESULT(releaseI2C(b, 3));
    EXPECT_EQ(usedI2CSlots(phys), 0u);

    const auto next_cfg = i2cConfig(20, 19);
    EXPECT_OK_RESULT(createI2C(a, 0, spanOf(next_cfg)));
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_OK_RESULT(releaseI2C(a, 0));
}

TEST_F(ServerBusPoolPhysicalSharing, ReleaseAllOnlyDropsThisConnectionReference)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx a{phys};
    ServerCtx b{phys};
    const auto cfg = i2cConfig(22, 21);

    EXPECT_OK_RESULT(createI2C(a, 0, spanOf(cfg)));
    EXPECT_OK_RESULT(createI2C(b, 0, spanOf(cfg)));

    EXPECT_OK_RESULT(a.pool.releaseAll());
    EXPECT_EQ(usedI2CSlots(phys), 1u);
    ASSERT_NE(firstUsedI2CSlot(phys), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(phys)->refcount, 1u);
    EXPECT_EQ(findI2CBinding(a.pool, 0), nullptr);
    ASSERT_NE(findI2CBinding(b.pool, 0), nullptr);
    EXPECT_NE(findI2CBinding(b.pool, 0)->acc, nullptr);

    EXPECT_OK_RESULT(b.pool.releaseAll());
    EXPECT_EQ(usedI2CSlots(phys), 0u);
}

TEST_F(ServerBusPoolPhysicalSharing, I2SBusCreateRejectsIncompleteStandardWiringBeforeBackendSelection)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx ctx{phys};

    const auto missing_bclk = i2sConfig(-1, 25, 26, -1);
    expectError(createI2S(ctx, 0, spanOf(missing_bclk)), error::error_t::INVALID_ARGUMENT);

    const auto missing_ws_slave = i2sConfig(24, -1, -1, 26, 1);
    expectError(createI2S(ctx, 0, spanOf(missing_ws_slave)), error::error_t::INVALID_ARGUMENT);

    const auto missing_data = i2sConfig(24, 25, -1, -1);
    expectError(createI2S(ctx, 0, spanOf(missing_data)), error::error_t::INVALID_ARGUMENT);

    const auto valid_rx_only = i2sConfig(24, 25, -1, 26);
    expectError(createI2S(ctx, 0, spanOf(valid_rx_only)), error::error_t::UNSUPPORTED);
}

TEST(RemoteI2SBusInit, RejectsIncompleteStandardWiringBeforeSessionState)
{
    i2s::Bus_remote bus;
    i2s::BusConfig cfg;
    cfg.pin_ws   = 25;
    cfg.pin_dout = 26;

    auto r = bus.init(cfg);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT) << "err=" << error::toString(r.error());
}

TEST_F(ServerBusPoolPhysicalSharing, PDMBusCreateValidatesIndependentPayloadBeforeBackendSelection)
{
    remote::ServerPhysicalBusPool phys;
    ServerCtx ctx{phys};

    const auto missing_clk = pdmConfig(-1, 26);
    expectError(createPDM(ctx, 0, spanOf(missing_clk)), error::error_t::INVALID_ARGUMENT);

    const auto missing_din = pdmConfig(24, -1);
    expectError(createPDM(ctx, 0, spanOf(missing_din)), error::error_t::INVALID_ARGUMENT);

    const auto valid = pdmConfig(24, 26);
    expectError(createPDM(ctx, 0, spanOf(valid)), error::error_t::UNSUPPORTED);
}

TEST(RemotePDMBusInit, RejectsWiringBeforeSessionAndReportsMissingSessionSeparately)
{
    pdm::Bus_remote bus;
    pdm::BusConfig cfg;
    cfg.pin_din = 26;
    expectError(bus.init(cfg), error::error_t::INVALID_ARGUMENT);

    cfg.pin_clk = 24;
    expectError(bus.init(cfg), error::error_t::INVALID_STATE);
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
