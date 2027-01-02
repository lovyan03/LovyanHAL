// SPDX-License-Identifier: MIT
// Host regression harness for the espidf I2C slave backend's classic-ESP32
// (no clock-stretch) BE flavor register-map ISR fast path
// (lhal/variants/frameworks/espidf/hal/i2c/slave_ll_be.inl, the flavor body
// slave.inl selects under LHAL_ESPIDF_I2C_SLAVE_LL_BE, bound via
// lhal/hal/v2/i2c/slave.hpp's ISlaveBus::bindIsrRegMap). The backend under
// test compiles UNMODIFIED against the same fake IDF header tree as
// ../test_espidf_i2c_slave/, except this env's LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_NO_STRETCH_CAPABILITY
// build flag leaves soc/soc_caps.h's SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE
// undefined, which selects LHAL_ESPIDF_I2C_SLAVE_LL_BE instead of
// LHAL_ESPIDF_I2C_SLAVE_LL -- see ../fakes/README.md.
//
// The LL flavor's harness (../test_espidf_i2c_slave/) exercises the queued and
// RegMap lifecycles under clock stretch. This one additionally pins what differs
// about the BE fast path: the ISR interprets RegMap RX bytes as pointer/register
// data directly and keeps the TX FIFO pre-composed from reg_file/onRead.
// Each TEST scripts fake ISR events (fireIsr(), which pokes the fake
// i2c_dev_t model and synchronously invokes the captured ISR handler) and
// inspects the resulting fake TX/RX FIFO content and hook call counts --
// timing (the microsecond WTR window this fast path exists for) is out of
// this harness's reach (see ../fakes/README.md "Scope and fidelity limits");
// what IS in reach, and is what these tests pin, is that the compose/ingest
// happens INSIDE one ISR pass rather than needing a later task wakeup.
//
// Every scenario opens the regmap Access through Harness's embedded
// beginAccess() (BE has no clock stretch to compose a reply under, so
// beginAccess primes the TX FIFO from reg_file/onRead right there) and then
// drives fake ISR events directly, inspecting the resulting fake TX/RX FIFO
// content, reg_file, and hook call counts.

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <LovyanHAL.hpp>

#include "lhal/v2/hal/bus/bus.inl"
#include "lhal/v2/hal/data/ring.inl"
#include "lhal/v2/hal/data/stream.inl"
#include "lhal/v2/hal/i2c/slave.inl"
#include "lhal/v2/hal/service/service.inl"

#include "lhal/v2/variants/frameworks/espidf/hal/i2c/slave.inl"

#include <esp_intr_alloc.h>
#include <hal/i2c_ll.h>
#include <hal/i2c_types.h>
#include <soc/i2c_struct.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

// This binary does not link the library proper, so there is no default Hal:
// a bus that was given no resources finds none, and no binding is asked for.
namespace lhal::v2::bus {
const LocalResourceContext& defaultLocalResources(void)
{
    static const LocalResourceContext resources{};
    return resources;
}
}  // namespace lhal::v2::bus

namespace {

using lhal::v2::data::DataSpan;
using lhal::v2::i2c::SlaveAccessConfig;
using lhal::v2::i2c::SlaveAccessor;
using lhal::v2::i2c::SlaveBus_espidf;
using lhal::v2::i2c::SlaveBusConfig;
using lhal::v2::i2c::SlaveRegMapAccessor;

i2c_dev_t& fakeHw();

SlaveBusConfig makeConfig()
{
    SlaveBusConfig cfg;
    cfg.pin_scl = 1;
    cfg.pin_sda = 2;
    cfg.address = 0x42;
    // TxUnderrun::Fill is the default already -- BE rejects ::Stretch at
    // init() (no clock stretch to hold a reply compose on), so this is the
    // only legal value here.
    return cfg;
}

TEST(EspidfI2cSlaveBeHostHarness, ExternalBusRejectedBeforeInterruptRegistration)
{
    SlaveBus_espidf bus;
    lhal_hostharness::lastCapturedIntr() = {};
    lhal_hostharness::externalMemory     = &bus;
    auto initialized                      = bus.init(makeConfig());
    lhal_hostharness::externalMemory     = nullptr;
    ASSERT_FALSE(initialized.has_value());
    EXPECT_EQ(initialized.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(lhal_hostharness::lastCapturedIntr().handler, nullptr);
}

TEST(EspidfI2cSlaveBeHostHarness, DefaultQueuedLifecycleStartsFenced)
{
    SlaveBus_espidf bus;
    SlaveBusConfig cfg;
    cfg.pin_scl = 1;
    cfg.pin_sda = 2;
    cfg.address = 0x42;

    auto initialized = bus.init(cfg);
    ASSERT_TRUE(initialized.has_value());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
    EXPECT_EQ(fakeHw().int_ena, 0u);
}

TEST(EspidfI2cSlaveBeHostHarness, InitRejectsNonFillTxUnderrunPolicy)
{
    {
        SlaveBus_espidf bus;
        auto cfg          = makeConfig();
        cfg.tx_underrun   = lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(10));
        const auto result = bus.init(cfg);
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), lhal::v2::error::error_t::UNSUPPORTED);
    }
    {
        SlaveBus_espidf bus;
        auto cfg             = makeConfig();
        cfg.tx_underrun.mode = static_cast<lhal::v2::i2c::TxUnderrun>(0xFF);
        const auto result    = bus.init(cfg);
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), lhal::v2::error::error_t::UNSUPPORTED);
    }
}

// Fake device model access -- see ../test_espidf_i2c_slave/'s identical
// helper for the process-wide-singleton-per-port rationale.
i2c_dev_t& fakeHw()
{
    return lhal_hostharness::i2cDeviceFor(I2C_NUM_0);
}

template <typename Container>
void primeRxFifo(const Container& bytes)
{
    auto& hw = fakeHw();
    for (uint8_t b : bytes) {
        ASSERT_LT(hw.rxfifo_count, i2c_dev_t::kFifoLen);
        hw.rxfifo[hw.rxfifo_count++] = b;
    }
}

// Scripts one fake ISR event -- see ../test_espidf_i2c_slave/'s identical
// helper. `is_read` is accepted for signature parity with that file but the
// BE flavor's handleIsr() never reads hw.slave_rw (no address-match stretch
// to gate on; only RX_WM/TX_WM/STOP drive it).
void fireIsr(uint32_t pending_bits, bool is_read)
{
    auto& hw = fakeHw();
    hw.int_st |= pending_bits;
    hw.slave_rw = is_read ? I2C_SLAVE_READ_BY_MASTER : I2C_SLAVE_WRITE_BY_MASTER;
    lhal_hostharness::fireLastIsr();
}

// Records every onRead/onWrite hook invocation. `reg_file` mirrors the
// Harness's backing store so countingOnRead can return a passthrough value
// (keeping the fast-path TX FIFO content assertions identical to the no-hook
// scenarios), while still counting/capturing every call for the "hook fires
// the expected byte count" scenario.
struct HookCounters {
    int on_read_calls  = 0;
    int on_write_calls = 0;
    std::vector<std::pair<uint8_t, uint8_t>> writes;
    const uint8_t* reg_file = nullptr;
};

uint8_t countingOnRead(uint8_t reg, void* ctx)
{
    auto* counters = static_cast<HookCounters*>(ctx);
    ++counters->on_read_calls;
    return counters->reg_file[reg];
}

void countingOnWrite(uint8_t reg, uint8_t value, void* ctx)
{
    auto* counters = static_cast<HookCounters*>(ctx);
    ++counters->on_write_calls;
    counters->writes.emplace_back(reg, value);
}

// Owns a fresh SlaveBus_espidf, inits it (BE flavor: LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_NO_STRETCH_CAPABILITY
// makes LHAL_ESPIDF_I2C_SLAVE_LL_BE win -- see this file's header comment),
// constructs the SlaveRegMapAccessor, wires the optional hooks (inactive-only,
// so they must be set BEFORE the Access binds), then opens the Access --
// beginAccess() is what binds and primes the TX FIFO from reg_file/onRead
// (BE has no clock stretch to compose a reply under: a read arriving before
// the first write/STOP must find the reply already staged), matching the
// real device fixture's own bus.init() -> accessor construction ->
// beginAccess order (test/v2/hil/i2c_slave/device/i2c_slave.cpp). The
// destructor ends the still-live Access (SlaveRegMapAccessor's own
// destructor calls endAccess() while inAccess()), so tests need no explicit
// teardown call.
struct Harness {
    uint8_t reg_file[256] = {};
    SlaveBus_espidf bus;
    std::unique_ptr<SlaveRegMapAccessor> acc;

    // counters == nullptr: no hooks (fast path serves reg_file directly).
    // counters != nullptr: wires countingOnRead/countingOnWrite in, with
    // counters->reg_file pointed at THIS Harness's own backing store BEFORE
    // beginAccess's prime can call them.
    explicit Harness(HookCounters* counters = nullptr)
    {
        for (int i = 0; i < 256; ++i) {
            reg_file[i] = static_cast<uint8_t>(i);
        }
        auto r = bus.init(makeConfig());
        if (!r.has_value()) {
            ADD_FAILURE() << "bus.init failed: err=" << lhal::v2::error::toString(r.error());
        }
        acc = std::make_unique<SlaveRegMapAccessor>(bus, DataSpan{reg_file, sizeof(reg_file)});
        if (counters != nullptr) {
            counters->reg_file = reg_file;
            auto on_read_set   = acc->setOnRead(&countingOnRead, counters);
            EXPECT_TRUE(on_read_set.has_value()) << "err=" << lhal::v2::error::toString(on_read_set.error());
            auto on_write_set = acc->setOnWrite(&countingOnWrite, counters);
            EXPECT_TRUE(on_write_set.has_value()) << "err=" << lhal::v2::error::toString(on_write_set.error());
        }
        auto begun = acc->startListening();
        if (!begun.has_value()) {
            ADD_FAILURE() << "beginAccess failed: err=" << lhal::v2::error::toString(begun.error());
        }
    }
};

SlaveAccessConfig byteQueueConfig()
{
    SlaveAccessConfig config;
    config.tx_mode = lhal::v2::slave::QueueMode::Byte;
    config.rx_mode = lhal::v2::slave::QueueMode::Byte;
    return config;
}

struct QueueHarness {
    SlaveBus_espidf bus;
    lhal::v2::slave::StaticSlaveQueueStorage<128, 128, 1, 1> queues;
    lhal::v2::i2c::StaticI2cSegmentStorage<1> segments;
    SlaveAccessor acc{bus, queues.tx(), queues.rx(), segments.storage(), byteQueueConfig()};

    QueueHarness()
    {
        auto r = bus.init(makeConfig());
        if (!r.has_value()) ADD_FAILURE() << "bus.init failed: " << lhal::v2::error::toString(r.error());
    }
};

// Expected register-map window starting at `pointer`, `count` bytes, 8-bit
// wrap -- matches reg_file[i] == i (Harness's default content).
std::vector<uint8_t> expectedWindow(uint8_t pointer, size_t count)
{
    std::vector<uint8_t> out(count);
    for (size_t i = 0; i < count; ++i) {
        out[i] = static_cast<uint8_t>(pointer + i);
    }
    return out;
}

}  // namespace

TEST(EspidfI2cSlaveBeQueuedHostHarness, ByteRxAndEndLifecycle)
{
    QueueHarness h;
    const unsigned updates_before_begin = fakeHw().update_count;
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_GT(fakeHw().update_count, updates_before_begin);
    EXPECT_EQ(fakeHw().slave_address, 0x42u);
    const std::array<uint8_t, 3> wire{0x11, 0x22, 0x33};
    primeRxFifo(wire);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    std::array<uint8_t, 3> received{};
    auto read = h.acc.read({received.data(), received.size()});
    ASSERT_TRUE(read.has_value());
    EXPECT_EQ(*read, received.size());
    EXPECT_EQ(received, wire);
    const unsigned updates_before_end = fakeHw().update_count;
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_GT(fakeHw().update_count, updates_before_end);
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, EndAccessRxCommitFailureAccountsDroppedBytesAndBreaksAcceptance)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    const std::array<uint8_t, 3> wire{0x41, 0x42, 0x43};
    primeRxFifo(wire);
    h.bus.testFailNextQueuedRxCommit();

    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, wire.size());
    EXPECT_FALSE(h.acc.startListening().has_value());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, QueuedTxProgressWakesConsumerAfterWritableAdvances)
{
    QueueHarness h;
    std::array<uint8_t, 128> reply{};
    std::iota(reply.begin(), reply.end(), 0);
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(h.acc.writable(), 0u);

    // BE preloads one hardware FIFO. Only observed clock progress may pop
    // caller bytes; the producer wake must follow that visible capacity change.
    // Drive progress before the first wait to pin init-time latch creation.
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TXFIFO_WM_INT_ENA_M, /*is_read=*/true);
    EXPECT_GT(h.acc.writable(), 0u);
    auto woken = h.acc.waitForActivity(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(woken.has_value());
    EXPECT_TRUE(*woken);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, EndFenceCannotBeReopenedByPendingWorker)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(fakeHw().slave_address, 0x42u);
    h.bus.testRunWorkerDuringQueuedEnd();
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
    EXPECT_EQ(fakeHw().int_ena, 0u);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, RegMapBindingIsRejectedDuringQueuedAccess)
{
    QueueHarness h;
    const std::array<uint8_t, 3> reply{0x61, 0x62, 0x63};
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_GE(fakeHw().txfifo_count, reply.size());
    const std::array<uint8_t, 3> queued_prefix{fakeHw().txfifo[0], fakeHw().txfifo[1], fakeHw().txfifo[2]};

    std::array<uint8_t, 256> registers{};
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {registers.data(), registers.size()};
    auto bound       = h.bus.bindIsrRegMap(nullptr, &binding);
    ASSERT_FALSE(bound.has_value());
    EXPECT_EQ(bound.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(queued_prefix.begin(), queued_prefix.end(), fakeHw().txfifo));
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding).has_value());
    h.bus.unbindIsrRegMap(&binding);
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, OwnedBindingDispatchesBeginToRegMapLifecycle)
{
    QueueHarness h;
    std::array<uint8_t, 256> registers{};
    for (size_t i = 0; i < 256u; ++i) {
        registers[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {registers.data(), registers.size()};
    ASSERT_TRUE(h.bus.bindIsrRegMap(&h.acc, &binding).has_value());

    // The bound accessor's beginAccess dispatches to the regmap lifecycle:
    // armed at the real address with the TX FIFO primed from the register map
    // (BE prime -- no stretch to compose under), no worker/bridge involved.
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(fakeHw().slave_address, makeConfig().address);
    EXPECT_FALSE(fakeHw().slave_address_10bit);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x00);

    // endAccess parks and quiesces; the binding itself stays with the caller
    // (unbinding is the accessor's teardown, not the operation's).
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);
    EXPECT_TRUE(h.bus.bindIsrRegMap(&h.acc, &binding).has_value()) << "same-struct re-bind after end";
    h.bus.unbindIsrRegMap(&binding);
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, CapabilitiesDeclareIsrRegMapButNoBackPressure)
{
    SlaveBus_espidf bus;
    SlaveBusConfig cfg;
    cfg.pin_scl = 1;
    cfg.pin_sda = 2;
    cfg.address = 0x42;
    ASSERT_TRUE(bus.init(cfg).has_value());
    auto caps = bus.capabilities();
    EXPECT_FALSE(caps.supports(lhal::v2::bus::BusFeature::SlaveRxBackPressure))
        << "BE has no stretch: overrun drops and must not claim back-pressure";
    EXPECT_TRUE(caps.supports(lhal::v2::bus::BusFeature::IsrRegMap));
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, RegMapAccessorBindsInsideItsOwnAccess)
{
    SlaveBus_espidf bus;
    SlaveBusConfig cfg;
    cfg.pin_scl = 1;
    cfg.pin_sda = 2;
    cfg.address = 0x42;
    ASSERT_TRUE(bus.init(cfg).has_value());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu) << "init parks until an Access arms";

    uint8_t reg_file[256];
    for (int i = 0; i < 256; ++i) {
        reg_file[i] = static_cast<uint8_t>(i);
    }
    SlaveRegMapAccessor acc{bus, DataSpan{reg_file, sizeof(reg_file)}};
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu) << "the construction bind must not arm the comparator";

    ASSERT_TRUE(acc.startListening().has_value());
    EXPECT_TRUE(acc.isListening());
    EXPECT_EQ(fakeHw().slave_address, 0x42u);
    EXPECT_FALSE(fakeHw().slave_address_10bit);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen) << "BE primes at begin";
    EXPECT_EQ(fakeHw().txfifo[0], 0x00);

    // Hook exchange is inactive-only inside an Access.
    auto swap = acc.setOnRead(nullptr, nullptr);
    ASSERT_FALSE(swap.has_value());
    EXPECT_EQ(swap.error(), lhal::v2::error::error_t::INVALID_STATE);

    // One WTR served entirely by the ISR inside the Access.
    primeRxFifo(std::vector<uint8_t>{0x10, 0xAA});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(reg_file[0x10], 0xAA);
    EXPECT_EQ(fakeHw().txfifo[0], 0x10) << "pre-write compose inside the Access";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);

    ASSERT_TRUE(acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_FALSE(acc.isListening());
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_TRUE(fakeHw().slave_address_10bit);

    // The binding was released at end and re-binds for the next Access.
    ASSERT_TRUE(acc.startListening().has_value());
    ASSERT_TRUE(acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, ForeignBindingRefusesByteQueueBegin)
{
    QueueHarness h;
    std::array<uint8_t, 16> file{};
    lhal::v2::i2c::IsrRegMapBinding binding;
    binding.reg_file = {file.data(), file.size()};
    ASSERT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding).has_value());  // standalone: foreign to h.acc

    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::INVALID_STATE);

    // With the binding released the byte-queue lifecycle proceeds normally.
    h.bus.unbindIsrRegMap(&binding);
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, ForeignRegMapBindIsRejectedWhileAnotherBindingIsHeld)
{
    QueueHarness h;
    std::array<uint8_t, 16> file_a{};
    std::array<uint8_t, 16> file_b{};
    lhal::v2::i2c::IsrRegMapBinding binding_a;
    lhal::v2::i2c::IsrRegMapBinding binding_b;
    binding_a.reg_file = {file_a.data(), file_a.size()};
    binding_b.reg_file = {file_b.data(), file_b.size()};

    ASSERT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding_a).has_value());
    auto foreign = h.bus.bindIsrRegMap(nullptr, &binding_b);
    ASSERT_FALSE(foreign.has_value());
    EXPECT_EQ(foreign.error(), lhal::v2::error::error_t::INVALID_STATE);
    // The losing struct was not touched and unbinding it is a no-op that must
    // not rip out the live binding: a re-bind of the live struct still works.
    h.bus.unbindIsrRegMap(&binding_b);
    EXPECT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding_a).has_value());
    h.bus.unbindIsrRegMap(&binding_a);
    EXPECT_TRUE(h.bus.bindIsrRegMap(nullptr, &binding_b).has_value());
    h.bus.unbindIsrRegMap(&binding_b);
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, StuckWorkerEndDeletesTaskDetachesAndKeepsBackendBroken)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(h.acc.startListening().has_value());
    h.bus.testHoldQueuedWorkerSession();
    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
    EXPECT_FALSE(h.acc.startListening().has_value());
    h.bus.testReleaseHeldQueuedWorkerSession();
    ASSERT_TRUE(h.bus.close().has_value());
    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, BeginRollbackStopsStuckWorkerAndDetaches)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    h.bus.testFailNextQueuedBeginWithHeldWorker();
    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::INVALID_STATE);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
    h.bus.testReleaseHeldQueuedWorkerSession();
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, NormalCloseDeletesResponderTaskExactlyOnce)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());
    EXPECT_TRUE(bus.testQueuedProducerTaskPresent());
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(bus.close().has_value());
    EXPECT_FALSE(bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, StalledResponderTaskStopDoesNotDeleteAndQuarantinesUntilRetry)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    ASSERT_TRUE(h.acc.startListening().has_value());
    h.bus.testHoldQueuedWorkerSession();
    h.bus.testStallResponderTaskStop(true);

    auto ended = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_TRUE(h.bus.isBroken());

    h.bus.testReleaseHeldQueuedWorkerSession();

    auto failed_close = h.bus.close();
    ASSERT_FALSE(failed_close.has_value());
    EXPECT_EQ(failed_close.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_FALSE(h.acc.startListening().has_value());

    h.bus.testStallResponderTaskStop(false);
    ASSERT_TRUE(h.bus.close().has_value());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);

    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, BeginRollbackWithStalledResponderTaskDoesNotDeleteAndQuarantinesUntilRetry)
{
    QueueHarness h;
    const uint32_t deleted_before = lhal_hostharness::deletedTaskCount();
    h.bus.testFailNextQueuedBeginWithHeldWorker();
    h.bus.testStallResponderTaskStop(true);

    auto begun = h.acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_TRUE(h.bus.testQueuedEndpointsDetached());
    EXPECT_TRUE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);
    EXPECT_TRUE(h.bus.isBroken());

    h.bus.testReleaseHeldQueuedWorkerSession();
    auto failed_close = h.bus.close();
    ASSERT_FALSE(failed_close.has_value());
    EXPECT_EQ(failed_close.error(), lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before);

    h.bus.testStallResponderTaskStop(false);
    ASSERT_TRUE(h.bus.close().has_value());
    EXPECT_FALSE(h.bus.testQueuedProducerTaskPresent());
    EXPECT_EQ(lhal_hostharness::deletedTaskCount(), deleted_before + 1);

    ASSERT_TRUE(h.bus.init(makeConfig()).has_value());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, FrameOperationIsExplicitlyUnsupported)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());
    lhal::v2::slave::StaticSlaveQueueStorage<128, 128, 1, 1> queues;
    lhal::v2::i2c::StaticI2cSegmentStorage<1> segments;
    SlaveAccessConfig frame_config;
    frame_config.rx_mode = lhal::v2::slave::QueueMode::Frame;
    SlaveAccessor acc{bus, queues.tx(), queues.rx(), segments.storage(), frame_config};
    auto begun = acc.startListening();
    ASSERT_FALSE(begun.has_value());
    EXPECT_EQ(begun.error(), lhal::v2::error::error_t::UNSUPPORTED);
    lhal_hostharness::runCreatedTaskOnNextDelay();
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, TxIsPoppedOnlyAfterStopAndEarlyNackSuffixIsReplayed)
{
    QueueHarness h;
    const std::array<uint8_t, 4> reply{0xA0, 0xA1, 0xA2, 0xA3};
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_TRUE(h.acc.startListening().has_value());
    EXPECT_EQ(h.acc.writable(), 128u - reply.size());
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(reply.begin(), reply.end(), fakeHw().txfifo))
        << std::hex << static_cast<int>(fakeHw().txfifo[0]) << ' ' << static_cast<int>(fakeHw().txfifo[1]) << ' '
        << static_cast<int>(fakeHw().txfifo[2]);

    // Two bytes reached the master and the next byte moved into the shifter
    // before the early NACK. FIFO occupancy alone cannot confirm that third byte.
    fakeHw().txfifo_count = i2c_dev_t::kFifoLen - 3;
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_EQ(h.acc.writable(), 126u);
    EXPECT_EQ(fakeHw().slave_address, 0x42u) << "host worker reload reopens acceptance after resolving suffix";
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0xA2);
    EXPECT_EQ(fakeHw().txfifo[1], 0xA3);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, IdleWriteReplacesFillPreloadBeforeFirstRead)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    ASSERT_EQ(fakeHw().txfifo[0], 0xFFu);
    const std::array<uint8_t, 3> reply{0x51, 0x52, 0x53};
    ASSERT_TRUE(h.acc.write({reply.data(), reply.size()}).has_value());
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(reply.begin(), reply.end(), fakeHw().txfifo))
        << std::hex << static_cast<int>(fakeHw().txfifo[0]) << ' ' << static_cast<int>(fakeHw().txfifo[1]) << ' '
        << static_cast<int>(fakeHw().txfifo[2]);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, true);
    EXPECT_TRUE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, RxOverflowAccountsBytesAndPersistsBrokenFence)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    std::array<uint8_t, i2c_dev_t::kFifoLen> batch{};
    std::iota(batch.begin(), batch.end(), uint8_t{0});
    for (size_t i = 0; i < 8; ++i) {
        primeRxFifo(batch);
        fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    }
    // The first overflow happens before STOP. BE cannot stretch, so it fences
    // new addresses but keeps RX/STOP live to drain and count the remainder of
    // this already-accepted write exactly.
    primeRxFifo(batch);
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, false);
    primeRxFifo(batch);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, false);
    EXPECT_EQ(fakeHw().rxfifo_count, 0u);
    EXPECT_EQ(fakeHw().slave_address, 0x3FFu);
    EXPECT_EQ(h.acc.rxStatus().dropped_bytes, batch.size() * 2);
    EXPECT_FALSE(h.acc.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_FALSE(h.acc.startListening().has_value());
}

TEST(EspidfI2cSlaveBeQueuedHostHarness, BusyEndHardStopsAndKeepsBackendBroken)
{
    QueueHarness h;
    ASSERT_TRUE(h.acc.startListening().has_value());
    fakeHw().bus_busy = true;
    auto ended        = h.acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(ended.completed());
    EXPECT_EQ(lhal::v2::bus::detail::resultError(ended.operation(), ended.ending(), ended.endingError()),
              lhal::v2::error::error_t::TIMEOUT_ERROR);
    EXPECT_FALSE(h.acc.startListening().has_value());
    fakeHw().bus_busy = false;
}

// ---------------------------------------------------------------------------
// 1. WTR-equivalent: the pointer byte's RX_WM ISR pass ingests the pointer
//    AND composes the TX FIFO reply in that SAME fireIsr() call -- no later
//    task wakeup is involved. This one-pass completion is the fast path's
//    entire reason to exist (a repeated-START read follows within
//    microseconds -- far inside the scheduling latency of any task-context
//    reply path, which is why the reply is composed in the ISR at all).
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, PointerByteComposesReplyWithinSameIsrPass)
{
    Harness h;  // beginAccess() has already run: BE primes the TX FIFO at begin.

    primeRxFifo(std::vector<uint8_t>{0x10});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    const auto want = expectedWindow(0x10, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo));

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
}

// ---------------------------------------------------------------------------
// 1b. Pre-write compose: a `[reg][data]` write followed by a repeated-START
//     read must answer with the register value from BEFORE the data byte was
//     applied (the RegMap user contract, same ordering the task-context path
//     pins in SlaveRegMapAccessorWire.SameTransactionWriteThenReadSeesPreWriteValue)
//     while the store still lands in the backing file. The recompose at STOP
//     then serves the post-write value to the NEXT transaction.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, RegMapComposesReplyBeforeApplyingSameTransactionData)
{
    Harness h;
    ASSERT_EQ(h.reg_file[0x10], 0x10);

    // Master writes [0x10, 0xAA] in one FIFO batch: pointer + one data byte.
    primeRxFifo(std::vector<uint8_t>{0x10, 0xAA});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    EXPECT_EQ(h.reg_file[0x10], 0xAA) << "the data byte must still land in the backing store";
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x10)
        << "the reply must be composed from the PRE-write value: a repeated-START read may not observe "
           "the same transaction's data byte";
    const auto want_pre = expectedWindow(0x10, i2c_dev_t::kFifoLen);
    std::vector<uint8_t> got_pre(fakeHw().txfifo, fakeHw().txfifo + i2c_dev_t::kFifoLen);
    EXPECT_EQ(got_pre, want_pre) << "the whole prefill window reflects pre-write register state";

    // STOP: per-transaction state resets and the reply recomposes from the
    // CURRENT backing store -- the next transaction's pure read sees 0xAA.
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0xAA) << "a follow-up transaction reads the post-write value";
}

TEST(EspidfI2cSlaveBeHostHarness, ForcedCloseCompletesCleanupAndAllowsReinit)
{
    using lhal_hostharness::I2cClockEvent;
    lhal_hostharness::resetI2cClockTrace();

    SlaveBus_espidf bus;
    auto init = bus.init(makeConfig());
    ASSERT_TRUE(init.has_value()) << lhal::v2::error::toString(init.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));

    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable}));

    auto reinit = bus.init(makeConfig());
    ASSERT_TRUE(reinit.has_value());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable,
                                          I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));
}

// Reinit no longer preserves a "standalone" fast path (there is none -- the
// engine only binds inside an Access, see SlaveRegMapAccessor::beginAccess).
// What must survive is the ACCESSOR ITSELF: after an Access ends, the bus
// closes/reinits, and the same accessor opens a fresh Access, the engine
// rebinds -- priming from the wire pointer the accessor's OWN binding struct
// still holds (bindIsrRegMap never touches `binding->pointer`, only the
// per-transaction fields) -- and starts a clean per-transaction phase.
TEST(EspidfI2cSlaveBeHostHarness, BeginAccessRecoversAfterBusCloseAndReinit)
{
    Harness h;  // beginAccess() has already run.

    // Leave the transaction mid-flight (no STOP), then end the Access:
    // endAccess unbinds; only then can close() acquire the bus lock (a live
    // Access holds it for the whole beginAccess..endAccess span).
    primeRxFifo(std::vector<uint8_t>{0x33});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.acc->pointer(), 0x33);
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());

    auto closed = h.bus.close();
    ASSERT_TRUE(closed.has_value()) << "err=" << lhal::v2::error::toString(closed.error());
    auto reinitialized = h.bus.init(makeConfig());
    ASSERT_TRUE(reinitialized.has_value()) << "err=" << lhal::v2::error::toString(reinitialized.error());

    // The same accessor's fresh beginAccess rebinds and primes the TX FIFO
    // from the retained wire pointer (0x33), not from fill bytes.
    ASSERT_TRUE(h.acc->startListening().has_value());
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    EXPECT_EQ(fakeHw().txfifo[0], 0x33) << "beginAccess must prime from the retained wire pointer, not fill bytes";

    // The rebind still receives wire writes through the ISR fast path.
    primeRxFifo(std::vector<uint8_t>{0x24, 0xA5});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.reg_file[0x24], 0xA5);
}

TEST(EspidfI2cSlaveBeHostHarness, SuccessfulCloseDisablesClocksInReverseOrder)
{
    using lhal_hostharness::I2cClockEvent;
    lhal_hostharness::resetI2cClockTrace();

    SlaveBus_espidf bus;
    auto init = bus.init(makeConfig());
    ASSERT_TRUE(init.has_value()) << lhal::v2::error::toString(init.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable}));

    lhal_hostharness::runCreatedTaskOnNextDelay();
    auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << lhal::v2::error::toString(closed.error());
    EXPECT_EQ(lhal_hostharness::i2cClockTrace(),
              (std::vector<I2cClockEvent>{I2cClockEvent::BusEnable, I2cClockEvent::ControllerEnable,
                                          I2cClockEvent::ControllerDisable, I2cClockEvent::BusDisable}));
}

// ---------------------------------------------------------------------------
// 2. SPLIT: a register-pointer write, STOP, then a separate pure-read
//    transaction resolves against the pointer the write set -- with NO new
//    RX activity in between. The STOP handler's unconditional rebuild is
//    what serves this (mirrors ESP32_I2C_slave_example's rebuildTxFifo()
//    call at every STOP, not just on RX).
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, SplitReadAfterStopUsesPersistedPointer)
{
    Harness h;

    primeRxFifo(std::vector<uint8_t>{0x30});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP of the write

    // No RX_WM at all for the follow-up pure read -- the STOP rebuild above
    // already composed this window from the persisted pointer.
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    const auto want = expectedWindow(0x30, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo));

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP of the read
}

// ---------------------------------------------------------------------------
// 3. Streaming read past one FIFO load, WITH an 8-bit wrap in the window:
//    successive TX_WM continuations keep auto-incrementing from where the
//    previous fill left off (no gap, no repeat).
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, TxWmContinuationAutoIncrementsAcrossEightBitWrap)
{
    Harness h;
    constexpr uint8_t kPointer = 0xF0;  // 240: the first 32-byte window wraps at 256.

    primeRxFifo(std::vector<uint8_t>{kPointer});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    auto want = expectedWindow(kPointer, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo)) << "first (wrapping) window";

    // Simulate the master having clocked out the whole first FIFO load: the
    // fake TX model tracks queued-not-yet-consumed count only (see
    // fakes/README.md), so emptying it is what "the master read it all"
    // looks like from i2c_ll_get_txfifo_len()'s free-space computation.
    fakeHw().txfifo_count = 0;
    fireIsr(I2C_TXFIFO_WM_INT_ENA_M, /*is_read=*/true);

    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    want = expectedWindow(static_cast<uint8_t>(kPointer + i2c_dev_t::kFifoLen), i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo))
        << "continuation window picks up exactly where the first left off";
}

// ---------------------------------------------------------------------------
// 4. STOP resets pointer-received (not the pointer value itself): the next
//    transaction's first byte is treated as a NEW pointer, not data at the
//    old pointer + accumulated write_offset.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, StopResetsPointerReceivedForNextTransaction)
{
    Harness h;

    primeRxFifo(std::vector<uint8_t>{0x05, 0xAA});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.reg_file[0x05], 0xAA) << "regMapWriteByte applies synchronously, in the ISR pass itself";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP

    primeRxFifo(std::vector<uint8_t>{0xBB});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    // If STOP had NOT reset pointer-received, 0xBB would have been stored as
    // DATA at reg_file[0x05 + 1] = reg_file[0x06] instead of becoming the new
    // pointer -- reg_file[0x06] must stay untouched (still its default == 6).
    EXPECT_EQ(h.reg_file[0x06], 0x06) << "0xBB must be consumed as the NEW pointer, not written as data";
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    const auto want = expectedWindow(0xBB, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo)) << "TX FIFO rebuilt from the NEW pointer 0xBB";

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
}

// ---------------------------------------------------------------------------
// 5. The pointer persists across MULTIPLE transactions with no intervening
//    write (repeat-read), not just across a single STOP gap.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, PointerPersistsAcrossRepeatedPureReads)
{
    Harness h;

    primeRxFifo(std::vector<uint8_t>{0x50});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP of the write

    const auto want = expectedWindow(0x50, i2c_dev_t::kFifoLen);

    // Two more pure-read transactions, neither with any RX activity: each
    // STOP's rebuild must keep composing from the SAME pointer.
    for (int i = 0; i < 2; ++i) {
        ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
        EXPECT_TRUE(std::equal(want.begin(), want.end(), fakeHw().txfifo)) << "iteration " << i;
        fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/true);  // STOP
    }
}

// ---------------------------------------------------------------------------
// 6. onRead/onWrite fire exactly the expected number of times: onWrite once
//    per actual data byte (not the pointer byte), onRead once per byte the
//    ISR composes into the TX FIFO -- including the read-ahead the
//    unconditional rebuild-on-every-RX/STOP costs (documented BE trade-off,
//    not a bug: every rebuild recomposes the WHOLE FIFO from scratch rather
//    than incrementally, matching ESP32_I2C_slave_example's reference).
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, HooksFireExpectedByteCounts)
{
    HookCounters counters;
    Harness h{&counters};
    // Harness's beginAccess() (folded into construction) primes the TX FIFO
    // from reg_file/onRead once via rebuildTxRegMapLocked(), so on_read_calls
    // is already kFifoLen here. Measure DELTAS from this baseline, not
    // absolute counts, so the assertions below pin only the RX-drain/
    // STOP-triggered composition this scenario is actually about.
    const int baseline_reads = counters.on_read_calls;
    EXPECT_EQ(baseline_reads, static_cast<int>(i2c_dev_t::kFifoLen)) << "beginAccess primes the TX FIFO once";

    primeRxFifo(std::vector<uint8_t>{0x20, 0x01, 0x02, 0x03});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    EXPECT_EQ(counters.on_write_calls, 3) << "3 data bytes after the pointer byte";
    const std::vector<std::pair<uint8_t, uint8_t>> want_writes = {{0x20, 0x01}, {0x21, 0x02}, {0x22, 0x03}};
    EXPECT_EQ(counters.writes, want_writes);
    // The RX drain's rebuild composes one full FIFO load (read-ahead cost,
    // even though this is a write transaction -- see the class comment on
    // drainRxRegMapLocked's unconditional rebuild).
    EXPECT_EQ(counters.on_read_calls - baseline_reads, static_cast<int>(i2c_dev_t::kFifoLen));

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP: another full rebuild.
    EXPECT_EQ(counters.on_read_calls - baseline_reads, static_cast<int>(i2c_dev_t::kFifoLen) * 2);
    EXPECT_EQ(counters.on_write_calls, 3) << "STOP does not re-ingest already-applied writes";
}

// ---------------------------------------------------------------------------
// 7. The accessor's pointer() must reflect the fast path's wire-side pointer,
//    not a stale task-context field the ISR fast path never touches.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, AccessorPointerReflectsIsrFastPathPointer)
{
    Harness h;
    EXPECT_EQ(h.acc->pointer(), 0x00) << "no pointer received yet";

    primeRxFifo(std::vector<uint8_t>{0x77});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    EXPECT_EQ(h.acc->pointer(), 0x77) << "pointer() must reflect the ISR fast path's wire-side pointer";

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP
}

// ---------------------------------------------------------------------------
// 8. Binding ownership: while an accessor's Access is live, a LATER
//    accessor's beginAccess is refused (the bus-level Access lock that
//    serializes ALL Access attempts -- regmap or byte-queue -- on one bus
//    is what actually refuses it: a 0-timeout attempt against an already-
//    held lock reports TIMEOUT_ERROR, the same lock-contention outcome any
//    other accessor sees; bindIsrRegMap's own foreign-binding INVALID_STATE
//    guards the separate standalone-bind entry point exercised by
//    ForeignRegMapBindIsRejectedWhileAnotherBindingIsHeld above) and must
//    not disturb the held binding. Once the holder's Access ends, the slot
//    is free for the next accessor.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, HeldBindingRefusesLaterAccessorUntilEndAccess)
{
    SlaveBus_espidf bus;
    ASSERT_TRUE(bus.init(makeConfig()).has_value());

    uint8_t reg_a[256] = {};
    uint8_t reg_b[256] = {};
    for (int i = 0; i < 256; ++i) {
        reg_a[i] = static_cast<uint8_t>(i);
        reg_b[i] = static_cast<uint8_t>(0xFF - i);
    }

    SlaveRegMapAccessor acc_a{bus, DataSpan{reg_a, sizeof(reg_a)}};
    SlaveRegMapAccessor acc_b{bus, DataSpan{reg_b, sizeof(reg_b)}};

    ASSERT_TRUE(acc_a.startListening().has_value());

    // acc_b's beginAccess is refused while acc_a holds the Access lock: the
    // fast path keeps serving acc_a's reg_file.
    auto begun_b = acc_b.startListening();
    ASSERT_FALSE(begun_b.has_value());
    EXPECT_EQ(begun_b.error(), lhal::v2::error::error_t::INVALID_STATE);

    primeRxFifo(std::vector<uint8_t>{0x10});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    ASSERT_EQ(fakeHw().txfifo_count, i2c_dev_t::kFifoLen);
    const auto want_a = expectedWindow(0x10, i2c_dev_t::kFifoLen);
    EXPECT_TRUE(std::equal(want_a.begin(), want_a.end(), fakeHw().txfifo))
        << "fast path must keep serving the holder's reg_file after a refused foreign beginAccess";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP

    // Once acc_a's Access ends, the slot is free: acc_b's beginAccess
    // succeeds and the fast path switches to serving its reg_file.
    ASSERT_TRUE(acc_a.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    ASSERT_TRUE(acc_b.startListening().has_value());
    primeRxFifo(std::vector<uint8_t>{0x10});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    std::vector<uint8_t> want_b(i2c_dev_t::kFifoLen);
    for (size_t i = 0; i < want_b.size(); ++i) {
        want_b[i] = static_cast<uint8_t>(0xFF - static_cast<uint8_t>(0x10 + i));
    }
    EXPECT_TRUE(std::equal(want_b.begin(), want_b.end(), fakeHw().txfifo))
        << "acc_b's beginAccess binds once acc_a's Access has ended";
    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP
    ASSERT_TRUE(acc_b.stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
}

// ---------------------------------------------------------------------------
// 9. A (re)bind resets the binding's per-transaction wire state
//    (pointer_received / write_offset / tx_offset) but leaves `pointer`
//    itself as-is -- the only rebind path left is endAccess() followed by a
//    fresh beginAccess() (hooks are inactive-only and no longer trigger a
//    mid-Access rebind), so a STOP-less mid-transaction end cannot leave a
//    later byte misinterpreted as data at the OLD write offset once the
//    Access reopens.
// ---------------------------------------------------------------------------

TEST(EspidfI2cSlaveBeHostHarness, RebindResetsPerTransactionStateButPointerPersists)
{
    Harness h;  // beginAccess() has already run.

    // Ingest the pointer byte + one data byte mid-transaction (no STOP) --
    // pointer_received and write_offset are now both live on the binding.
    primeRxFifo(std::vector<uint8_t>{0x40, 0xCC});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);
    EXPECT_EQ(h.reg_file[0x40], 0xCC);
    EXPECT_EQ(h.acc->pointer(), 0x40);

    // endAccess()/beginAccess() -- the only rebind path left -- resets the
    // binding's per-transaction fields but leaves `pointer` itself alone.
    ASSERT_TRUE(h.acc->stopListening(lhal::v2::bus::WaitFor::ms(100)).completed());
    EXPECT_EQ(h.acc->pointer(), 0x40) << "pointer persists across the end/begin boundary";
    ASSERT_TRUE(h.acc->startListening().has_value());

    // The next byte is treated as a FRESH pointer, not data at the stale
    // 0x40 + 1 write offset.
    primeRxFifo(std::vector<uint8_t>{0x99});
    fireIsr(I2C_RXFIFO_WM_INT_ENA_M, /*is_read=*/false);

    EXPECT_EQ(h.reg_file[0x41], 0x41) << "0x99 must be consumed as the reset binding's new pointer, not as data";
    EXPECT_EQ(h.acc->pointer(), 0x99);

    fireIsr(I2C_TRANS_COMPLETE_INT_ENA_M, /*is_read=*/false);  // STOP
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
