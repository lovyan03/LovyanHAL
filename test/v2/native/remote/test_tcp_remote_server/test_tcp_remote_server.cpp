// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/gtest_watchdog.hpp"
#include <LovyanHAL_remote.hpp>

#include <string>
#include <lhal/v2/hal/remote/server_handler.hpp>
#include <lhal/v2/variants/frameworks/posix/hal/remote/tcp_connection.hpp>
#include <lhal/v2/variants/frameworks/posix/hal/tcp/tcp.hpp>

#include <sys/socket.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

namespace {

using namespace lhal::v2;
namespace posix_remote = lhal::v2::variants::frameworks::posix::hal::remote;

// Endpoint parsing rejects out-of-range ports before any socket work.
// Regression anchor: the port accumulator only checked 65535 after the
// digit loop, so a long digit string could wrap unsigned long back into
// range and "connect" to an unintended port.
TEST(PosixTcpEndpointParse, RejectsOutOfRangeAndOverflowingPorts)
{
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 50;

    const char* bad_endpoints[] = {
        "127.0.0.1:0",
        "127.0.0.1:65536",
        "127.0.0.1:4294967297",            // wraps 32-bit unsigned long to 1
        "127.0.0.1:18446744073709551617",  // wraps 64-bit unsigned long to 1
    };
    for (const char* ep : bad_endpoints) {
        auto r = posix_remote::PosixTcpConnection::create(ep, cfg);
        ASSERT_FALSE(r.has_value()) << ep;
        EXPECT_EQ(r.error(), error::error_t::INVALID_ARGUMENT) << ep;
    }
}

// The host connection reads with read_timeout_ms = 0: an idle socket
// answers 0 bytes (not an error) without blocking, and bytes already
// received come back from the same call.
TEST(PosixTcpStream, ZeroTimeoutReadReturnsPendingBytesOrNothingAtOnce)
{
    namespace tcp = lhal::v2::variants::frameworks::posix::hal::tcp;
    tcp::TcpListener listener;
    ASSERT_EQ(listener.listen(0, "127.0.0.1"), error::error_t::OK);
    tcp::TcpStream client;
    ASSERT_EQ(client.connect("127.0.0.1", listener.boundPort()), error::error_t::OK);
    tcp::TcpStream server;
    const int fd = listener.accept(1000);
    ASSERT_GE(fd, 0);
    ASSERT_EQ(server.attach(fd), error::error_t::OK);
    client.read_timeout_ms = 0;

    uint8_t rx[8]    = {};
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 200; ++i) {
        auto idle = client.read({rx, sizeof(rx)});
        ASSERT_TRUE(idle.has_value()) << "err=" << error::toString(idle.error());
        EXPECT_EQ(idle.value(), 0u);
    }
    // 200 reads with even a 1 ms wait each would take 200 ms; the old
    // 2 ms wait, 400 ms. Without a wait they take well under a millisecond
    // each, so the bound leaves room for a loaded machine.
    const std::chrono::duration<double, std::milli> idle_time = std::chrono::steady_clock::now() - start;
    EXPECT_LT(idle_time.count(), 200.0);
    EXPECT_TRUE(client.isOpen());

    const uint8_t pat[] = {0x41, 0x42, 0x43};
    auto sent           = server.write({pat, sizeof(pat)});
    ASSERT_TRUE(sent.has_value());
    ASSERT_EQ(sent.value(), sizeof(pat));
    size_t got_total = 0;
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (got_total < sizeof(pat) && std::chrono::steady_clock::now() < until) {
        auto got = client.read({rx + got_total, sizeof(rx) - got_total});
        ASSERT_TRUE(got.has_value()) << "err=" << error::toString(got.error());
        got_total += got.value();
    }
    ASSERT_EQ(got_total, sizeof(pat));
    EXPECT_EQ(::memcmp(rx, pat, sizeof(pat)), 0);
}

#define ASSERT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        ASSERT_TRUE(lhal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(lhal_test_support::resultError(m5hal_result)); \
    } while (false)

#define EXPECT_OK_RESULT(expr)                                                           \
    do {                                                                                 \
        auto m5hal_result = (expr);                                                      \
        EXPECT_TRUE(lhal_test_support::resultCompleted(m5hal_result))                   \
            << "err=" << error::toString(lhal_test_support::resultError(m5hal_result)); \
    } while (false)

class RemoteTestHal : public Hal {
public:
    explicit RemoteTestHal(bus::IHalBackend* backend) : Hal{backend}
    {
    }
};

// The transport seam counts requests rather than emulating a peer. These
// assertions are about requests that must stop before they reach the wire.
class StaticIntentTransportSpy : public bus::IHalBackend {
public:
    uint8_t ownerDomainId(void) const override
    {
        // Never reaches the registry: every acquire stops before transport.
        return 0;
    }
    result_t<void> commitBuses(types::bus_kind_t, bus::Wait) override
    {
        return {};
    }
    result_t<bus::BusHandleToken> acquireBusLogical(types::bus_kind_t, const bus::ResourceKey&,
                                                    const bus::AllocationRequest&) override
    {
        ++requests;
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    unsigned requests = 0;
};

TEST(RemoteLogicalAcquire, StaticKindsRejectUnsupportedIntentsBeforeTransport)
{
    StaticIntentTransportSpy backend;
    RemoteTestHal hal{&backend};
    auto expectRejected = [](auto& view, auto cfg) {
        cfg.intent.forbid = types::backend_caps::HARDWARE;
        auto unsupported  = view.acquire(cfg);
        ASSERT_FALSE(unsupported.has_value());
        EXPECT_EQ(unsupported.error(), error::error_t::UNSUPPORTED);
        cfg.intent.require = types::backend_caps::HARDWARE;
        auto invalid       = view.acquire(cfg);
        ASSERT_FALSE(invalid.has_value());
        EXPECT_EQ(invalid.error(), error::error_t::INVALID_ARGUMENT);
    };
    expectRejected(hal.UART, uart::LogicalBusConfig{});
    expectRejected(hal.I2S, i2s::LogicalBusConfig{});
    expectRejected(hal.PDM, pdm::LogicalBusConfig{});
    EXPECT_EQ(backend.requests, 0u);

    auto valid = hal.UART.acquire(uart::LogicalBusConfig{});
    ASSERT_FALSE(valid.has_value());
    EXPECT_EQ(valid.error(), error::error_t::NOT_CONNECTED);
    EXPECT_EQ(backend.requests, 1u);
}

struct ConnectOutcome {
    std::unique_ptr<posix_remote::PosixTcpConnection> conn;
    error::error_t err = error::error_t::UNKNOWN_ERROR;
};

void peerPollServer(void* ctx)
{
    auto* server = static_cast<remote::BsdTcpRemoteServer*>(ctx);
    (void)server->service();
}

ConnectOutcome connectClient(remote::BsdTcpRemoteServer& server)
{
    char endpoint[64];
    std::snprintf(endpoint, sizeof(endpoint), "127.0.0.1:%u", static_cast<unsigned>(server.boundPort()));

    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = 200;

    std::atomic<bool> done{false};
    std::unique_ptr<posix_remote::PosixTcpConnection> conn;
    error::error_t err = error::error_t::UNKNOWN_ERROR;

    std::thread worker([&]() {
        auto r = posix_remote::PosixTcpConnection::create(endpoint, cfg);
        if (r.has_value()) {
            conn = std::move(r.value());
            err  = error::error_t::OK;
        } else {
            err = r.error();
        }
        done.store(true, std::memory_order_release);
    });

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!done.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < deadline) {
        auto serviced = server.service();
        if (!serviced.has_value()) {
            err = serviced.error();
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    worker.join();

    ConnectOutcome out;
    out.err = err;
    if (conn != nullptr) {
        out.conn = std::move(conn);
        out.conn->session().setPeerPoll(&peerPollServer, &server);
    }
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

const remote::PhysBusSlot* findI2CSlotByRefcount(const remote::ServerPhysicalBusPool& phys, uint8_t refcount)
{
    for (const auto& slot : phys.slots) {
        if (slot.used && slot.kind == types::bus_kind_t::I2C && slot.refcount == refcount) {
            return &slot;
        }
    }
    return nullptr;
}

bool serviceUntil(remote::BsdTcpRemoteServer& server, size_t want_count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        auto r = server.service();
        if (!r.has_value()) {
            return false;
        }
        if (r.value() == want_count) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

bool waitForConnectionCount(remote::BsdTcpRemoteServer& server, size_t want_count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        if (server.connectionCount() == want_count) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

struct SessionPair {
    memory::Allocator& alloc = memory::defaultAllocator();
    uint8_t wire_ab_buf[4096], wire_ba_buf[4096];
    data::RingFIFO wire_ab, wire_ba;
    data::MuxFrameEncoder enc_a{alloc}, enc_b{alloc};
    data::MuxFrameDecoder dec_a{alloc}, dec_b{alloc};

    SessionPair()
    {
        wire_ab.setBuf(wire_ab_buf, sizeof(wire_ab_buf));
        wire_ba.setBuf(wire_ba_buf, sizeof(wire_ba_buf));
    }
};

class RecordingUARTBus : public uart::IBus {
public:
    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override
    {
        context.runtime.ending = bus::EndState::Released;
        return {};
    }

    explicit RecordingUARTBus(size_t max_write) : max_write_per_call{max_write}
    {
    }

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override
    {
        last_cfg = context.config;
        ++write_calls;
        const size_t limit = len < max_write_per_call ? len : max_write_per_call;
        size_t done        = 0;
        while (done < limit && src != nullptr && !src->eof()) {
            auto p = src->peek(limit - done);
            if (!p.has_value()) {
                return lhal::v2::make_unexpected(p.error());
            }
            if (p.value().size == 0) {
                break;
            }
            bytes.insert(bytes.end(), p.value().data, p.value().data + p.value().size);
            auto adv = src->advance(p.value().size);
            if (!adv.has_value()) {
                return lhal::v2::make_unexpected(adv.error());
            }
            done += p.value().size;
        }
        return done;
    }

    size_t max_write_per_call = 0;
    size_t write_calls        = 0;
    uart::AccessConfig last_cfg{};
    std::vector<uint8_t> bytes;
};

class TcpRemoteServerE2E : public ::testing::Test {
protected:
    void SetUp() override
    {
        ASSERT_OK_RESULT(Lovyan_Hal.begin());
        ASSERT_OK_RESULT(server.begin(0, "127.0.0.1"));
        ASSERT_NE(server.boundPort(), 0u);
    }

    void TearDown() override
    {
        server.end();
    }

    ConnectOutcome connectOk()
    {
        auto out = connectClient(server);
        EXPECT_EQ(out.err, error::error_t::OK) << "err=" << error::toString(out.err);
        EXPECT_NE(out.conn, nullptr);
        return out;
    }

    remote::BsdTcpRemoteServer server;
};

class ServerPump {
public:
    explicit ServerPump(remote::BsdTcpRemoteServer& server) : _server{server}, _worker{[this]() { run(); }}
    {
    }

    ~ServerPump()
    {
        _running.store(false, std::memory_order_release);
        _worker.join();
    }

private:
    void run()
    {
        while (_running.load(std::memory_order_acquire)) {
            (void)_server.service();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    remote::BsdTcpRemoteServer& _server;
    std::atomic<bool> _running{true};
    std::thread _worker;
};

TEST_F(TcpRemoteServerE2E, TwoClientsConnectAndReceiveCapabilities)
{
    auto a = connectOk();
    auto b = connectOk();

    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);
    EXPECT_EQ(a.conn->capabilities().proto_ver, remote::kProtocolVersion);
    EXPECT_EQ(b.conn->capabilities().proto_ver, remote::kProtocolVersion);
    EXPECT_TRUE(a.conn->capabilities().supports_bus_create);
    EXPECT_TRUE(b.conn->capabilities().supports_bus_create);
    EXPECT_EQ(server.connectionCount(), 2u);
}

TEST_F(TcpRemoteServerE2E, I2CBusCreatesSharePhysicalSlotsAcrossClients)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);

    RemoteTestHal hal_a{&a.conn->backend()};
    RemoteTestHal hal_b{&b.conn->backend()};

    auto a_bus = hal_a.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(a_bus.has_value()) << "err=" << error::toString(a_bus.error());
    auto b_bus = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(b_bus.has_value()) << "err=" << error::toString(b_bus.error());

    EXPECT_EQ(usedI2CSlots(server.physicalPool()), 1u);
    ASSERT_NE(firstUsedI2CSlot(server.physicalPool()), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 2u);

    auto b_other = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(19).setPinSda(18));
    ASSERT_TRUE(b_other.has_value()) << "err=" << error::toString(b_other.error());
    EXPECT_EQ(usedI2CSlots(server.physicalPool()), 2u);
    EXPECT_NE(findI2CSlotByRefcount(server.physicalPool(), 2), nullptr);
    EXPECT_NE(findI2CSlotByRefcount(server.physicalPool(), 1), nullptr);
}

TEST_F(TcpRemoteServerE2E, TransportDisconnectReleasesLeasesAndKeepsOtherClientAlive)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);

    RemoteTestHal hal_a{&a.conn->backend()};
    RemoteTestHal hal_b{&b.conn->backend()};
    auto a_bus = hal_a.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(a_bus.has_value()) << "err=" << error::toString(a_bus.error());
    auto b_bus = hal_b.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(b_bus.has_value()) << "err=" << error::toString(b_bus.error());
    ASSERT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 2u);

    // A transport close must drop only that connection's bus_id leases —
    // the surviving client keeps its shared physical bus.
    a.conn.reset();
    ASSERT_TRUE(serviceUntil(server, 1));
    ASSERT_NE(firstUsedI2CSlot(server.physicalPool()), nullptr);
    EXPECT_EQ(firstUsedI2CSlot(server.physicalPool())->refcount, 1u);

    EXPECT_OK_RESULT(b.conn->session().ping());
    EXPECT_EQ(server.connectionCount(), 1u);
}

TEST_F(TcpRemoteServerE2E, ThirdClientIsRejectedWhenSlotsAreFull)
{
    auto a = connectOk();
    auto b = connectOk();
    ASSERT_NE(a.conn, nullptr);
    ASSERT_NE(b.conn, nullptr);
    ASSERT_EQ(server.connectionCount(), remote::BsdTcpRemoteServer::kMaxConnections);

    auto c = connectClient(server);
    EXPECT_EQ(c.conn, nullptr);
    EXPECT_NE(c.err, error::error_t::OK) << "err=" << error::toString(c.err);
    EXPECT_EQ(server.connectionCount(), remote::BsdTcpRemoteServer::kMaxConnections);
}

TEST_F(TcpRemoteServerE2E, ConnectionExposesRemoteGpioAfterSubscribeRoundTrip)
{
    // GPIO_remote construction on the client side only survives if HelloResp
    // reports has_gpio=true AND the follow-up GpioSubscribe round trip
    // succeeds (constructGPIO() deletes and nulls the object on either
    // failure). Both require the server's ConnectionWiring to hand the
    // handler a non-null gpio/gpio_group and to register
    // setGpioSubscribeHandler on the runner, so this single check exercises
    // that whole per-connection wiring path over the wire.
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(Lovyan_Hal.Gpio);
            return {};
        },
        nullptr);

    auto a = connectOk();
    ASSERT_NE(a.conn, nullptr);

    EXPECT_TRUE(a.conn->capabilities().has_gpio);
    EXPECT_GT(a.conn->capabilities().gpio_port_count, 0);
    ASSERT_NE(a.conn->gpio(), nullptr);
    EXPECT_EQ(a.conn->gpio()->getPortCount(), 1);
}

// ---- Hal bound to the server over TCP ----------------------------------------

// The device end exposes its GPIO to the clients that connect from here on.
void exposeServerGpio(remote::BsdTcpRemoteServer& server)
{
    server.setConnectionSetupHandler(
        [](void*, remote::Server& srv) -> result_t<void> {
            srv.setGPIOGroup(Lovyan_Hal.Gpio);
            return {};
        },
        nullptr);
}

std::string tcpEndpoint(const remote::BsdTcpRemoteServer& server)
{
    return "tcp:127.0.0.1:" + std::to_string(static_cast<unsigned>(server.boundPort()));
}

remote::DeviceConfig quickDevice(uint32_t response_timeout_ms = 500)
{
    remote::DeviceConfig cfg;
    cfg.response_timeout_ms = response_timeout_ms;
    return cfg;
}

// A pin number without a slot means a pin of the device the Hal talks to:
// the remote device's GPIO is slot 0, and expanders of the application sit
// next to it in the slots above.
TEST_F(TcpRemoteServerE2E, HalRemoteGpioIsSlotZero)
{
    exposeServerGpio(server);
    const gpio::IGPIO* local_gpio = Lovyan_Hal.Gpio.getGPIO(0);
    ASSERT_NE(local_gpio, nullptr);

    ServerPump pump{server};
    Hal hal;
    EXPECT_EQ(lhal_test_support::resultError(hal.Gpio.tryGetPin(0)), error::error_t::NOT_CONNECTED);
    ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice()));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Remote);
    ASSERT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_NE(hal.Gpio.getGPIO(0), local_gpio);

    auto pin = hal.Gpio.tryGetPin(0);
    ASSERT_TRUE(pin.has_value()) << "err=" << error::toString(pin.error());
    auto port = hal.Gpio.getPort(0, 0);
    ASSERT_TRUE(port.has_value()) << "err=" << error::toString(port.error());
    EXPECT_EQ(pin.value().getPort(), port.value().port);

    ASSERT_OK_RESULT(hal.Gpio.addGPIO(local_gpio, 1));
    EXPECT_NE(hal.Gpio.getGPIO(1), hal.Gpio.getGPIO(0));
    ASSERT_OK_RESULT(hal.Gpio.removeGPIO(1));
}

// A device that exposes no GPIO leaves slot 0 empty.
TEST_F(TcpRemoteServerE2E, HalRemoteWithoutGpioLeavesSlotZeroEmpty)
{
    ServerPump pump{server};
    Hal hal;
    ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice()));
    EXPECT_TRUE(remote::hasRemoteConnection(hal));
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(lhal_test_support::resultError(hal.Gpio.tryGetPin(0)), error::error_t::NOT_CONNECTED);
}

// The binding is decided once: no form of begin replaces it, and the domain
// of a remote binding takes no second Hal.
TEST_F(TcpRemoteServerE2E, HalBoundToARemoteDeviceRefusesEveryOtherBegin)
{
    exposeServerGpio(server);
    const auto endpoint = tcpEndpoint(server);

    ServerPump pump{server};
    Hal hal;
    const auto cfg = quickDevice();
    ASSERT_OK_RESULT(remote::connect(hal, endpoint.c_str(), cfg));
    ASSERT_TRUE(remote::hasRemoteConnection(hal));
    auto* backend         = hal.backend();
    auto* session         = remote::session(hal);
    const auto* device_io = hal.Gpio.getGPIO(0);
    ASSERT_NE(backend, nullptr);
    ASSERT_NE(session, nullptr);

    EXPECT_EQ(lhal_test_support::resultError(remote::connect(hal, endpoint.c_str(), cfg)),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(lhal_test_support::resultError(remote::connect(hal, "local")), error::error_t::INVALID_STATE);
    EXPECT_EQ(lhal_test_support::resultError(hal.begin()), error::error_t::INVALID_STATE);

    Hal sharing{hal.resourceDomain()};
    EXPECT_EQ(lhal_test_support::resultError(sharing.begin()), error::error_t::INVALID_STATE);
    EXPECT_EQ(lhal_test_support::resultError(remote::connect(sharing, endpoint.c_str(), cfg)),
              error::error_t::INVALID_STATE);
    EXPECT_EQ(sharing.backend(), nullptr);
    // A local bus cannot be built on the resources of this domain either:
    // the pins its GPIO group resolves are the remote device's.
    {
        i2c::Bus_software software;
        software.bindLocalResources(hal.resourceDomain().localResources());
        EXPECT_EQ(lhal_test_support::resultError(software.init(i2c::BusConfig{}.setPinScl(22).setPinSda(21))),
                  error::error_t::INVALID_STATE);
    }
    // A Hal that never bound has nothing to end, and ends nothing of the other.
    ASSERT_OK_RESULT(sharing.end());

    EXPECT_EQ(hal.backend(), backend);
    EXPECT_EQ(remote::session(hal), session);
    EXPECT_EQ(hal.Gpio.getGPIO(0), device_io);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Remote);
    auto pumped = remote::pump(hal);
    ASSERT_TRUE(pumped.has_value()) << "err=" << error::toString(pumped.error());
}

TEST_F(TcpRemoteServerE2E, HalKeepsRemoteOwnershipSnapshotAfterTransportCloses)
{
    Hal hal;
    {
        ServerPump pump{server};
        ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice(200)));
    }
    ASSERT_TRUE(remote::hasRemoteConnection(hal));
    ASSERT_NE(remote::session(hal), nullptr);

    server.end();
    auto ping = remote::session(hal)->ping();
    EXPECT_FALSE(ping.has_value());
    EXPECT_TRUE(remote::hasRemoteConnection(hal));
}

// end() closes the idle proxies, drops the connection and empties slot 0;
// the same Hal can then be bound to another device, here the local one.
TEST_F(TcpRemoteServerE2E, HalEndClosesProxiesAndAllowsAnotherBegin)
{
    exposeServerGpio(server);
    ServerPump pump{server};
    Hal hal;
    ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice(200)));
    ASSERT_TRUE(remote::hasRemoteConnection(hal));
    ASSERT_EQ(hal.Services.size(), 1u);

    auto old_bus = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
    ASSERT_TRUE(old_bus.has_value()) << "err=" << error::toString(old_bus.error());

    ASSERT_OK_RESULT(hal.end());
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(remote::session(hal), nullptr);
    EXPECT_EQ(hal.Services.size(), 0u);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    EXPECT_EQ(lhal_test_support::resultError(remote::pump(hal)), error::error_t::NOT_CONNECTED);
    EXPECT_EQ(lhal_test_support::resultError(hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21))),
              error::error_t::NOT_CONNECTED);

    auto stale = old_bus.value().probe(0x08, ::lhal::v2::bus::WaitFor::ms(50));
    ASSERT_FALSE(lhal_test_support::resultCompleted(stale));
    EXPECT_EQ(lhal_test_support::resultOperation(stale), error::error_t::CLOSED);

    // Ending again changes nothing.
    ASSERT_OK_RESULT(hal.end());

    ASSERT_OK_RESULT(remote::connect(hal, "local"));
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    EXPECT_EQ(hal.Gpio.getGPIO(0), Lovyan_Hal.Gpio.getGPIO(0));
}

// What the application registered is not taken away: an expander next to
// the device keeps end() from doing anything until it is removed.
TEST_F(TcpRemoteServerE2E, HalEndIsBusyWhileAnExpanderIsRegistered)
{
    exposeServerGpio(server);
    ServerPump pump{server};
    Hal hal;
    ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice()));
    auto* backend = hal.backend();
    ASSERT_OK_RESULT(hal.Gpio.addGPIO(Lovyan_Hal.Gpio.getGPIO(0), 1));

    EXPECT_EQ(lhal_test_support::resultError(hal.end()), error::error_t::BUSY);
    EXPECT_EQ(hal.backend(), backend);
    EXPECT_TRUE(remote::hasRemoteConnection(hal));
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Remote);
    auto pumped = remote::pump(hal);
    ASSERT_TRUE(pumped.has_value()) << "err=" << error::toString(pumped.error());

    ASSERT_OK_RESULT(hal.Gpio.removeGPIO(1));
    ASSERT_OK_RESULT(hal.end());
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
}

#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
// A begin that fails after the transport is up leaves nothing behind: no
// GPIO in slot 0, no service, no binding. The Hal can begin again.
void expectFailedRemoteBeginLeavesNothing(remote::BsdTcpRemoteServer& server, Hal::RemoteAdoptionStep step)
{
    exposeServerGpio(server);
    const auto endpoint = tcpEndpoint(server);
    ServerPump pump{server};
    Hal hal;
    hal.setRemoteAdoptionFault(step, error::error_t::OUT_OF_RESOURCE);
    auto failed = remote::connect(hal, endpoint.c_str(), quickDevice());
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_EQ(remote::session(hal), nullptr);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.Services.size(), 0u);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    auto idle_pass = hal.Services.runOnce();
    ASSERT_TRUE(idle_pass.has_value()) << "err=" << error::toString(idle_pass.error());
    EXPECT_FALSE(idle_pass.value());

    // The fault is consumed: a later clean begin goes through.
    ASSERT_TRUE(waitForConnectionCount(server, 0u));
    ASSERT_OK_RESULT(remote::connect(hal, endpoint.c_str(), quickDevice()));
    EXPECT_TRUE(remote::hasRemoteConnection(hal));
    EXPECT_TRUE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.Services.size(), 1u);
}

TEST_F(TcpRemoteServerE2E, HalBeginThatFailsAtTheGpioLeavesNothingRegistered)
{
    expectFailedRemoteBeginLeavesNothing(server, Hal::RemoteAdoptionStep::AddGpio);
}

TEST_F(TcpRemoteServerE2E, HalBeginThatFailsAtTheServiceLeavesNothingRegistered)
{
    expectFailedRemoteBeginLeavesNothing(server, Hal::RemoteAdoptionStep::AddService);
}

void countWatchEdges(void* ctx, types::gpio_number_t, bool, gpio::GPIOGroup::Edge)
{
    static_cast<std::atomic<int>*>(ctx)->fetch_add(1);
}

// A failed begin takes back only what it added. An expander in slot 1, its
// watch and the sink were there before the attempt, and are still served.
TEST_F(TcpRemoteServerE2E, HalBeginThatFailsAtTheServiceKeepsTheExpanderWatches)
{
    exposeServerGpio(server);
    const auto endpoint = tcpEndpoint(server);
    ServerPump pump{server};
    Hal hal;
    // Use an independent stub GPIO so expander writes never race with the
    // server pump polling the MCU GPIO on its background thread.
    gpio::GPIO_stub expander;
    const auto pin = types::makeGpioNumber(1, 3);
    std::atomic<int> edges{0};
    ASSERT_OK_RESULT(hal.Gpio.addGPIO(&expander, 1));
    hal.Gpio.getPin(pin).write(false);
    ASSERT_OK_RESULT(hal.Gpio.setWatchSink(&countWatchEdges, &edges));
    ASSERT_OK_RESULT(hal.Gpio.watch(pin));
    ASSERT_EQ(hal.Services.size(), 1u);

    hal.setRemoteAdoptionFault(Hal::RemoteAdoptionStep::AddService, error::error_t::OUT_OF_RESOURCE);
    EXPECT_EQ(lhal_test_support::resultError(remote::connect(hal, endpoint.c_str(), quickDevice())),
              error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_TRUE(hal.Gpio.hasGPIO(1));
    EXPECT_EQ(hal.Services.size(), 1u) << "the poll service of the sink";
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);

    hal.Gpio.getPin(pin).write(true);
    for (int i = 0; i < 50 && edges.load() == 0; ++i) {
        (void)hal.Services.runOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(edges.load(), 1) << "the watch of slot 1 and the sink survived the failed begin";

    hal.Gpio.getPin(pin).write(false);
    ASSERT_OK_RESULT(hal.Gpio.setWatchSink(nullptr, nullptr));
    ASSERT_OK_RESULT(hal.Gpio.removeGPIO(1));
}
#endif

// A bus of the remote binding whose teardown result the test chooses.
class ChosenTeardownBus : public i2c::IBus {
public:
    bus::CloseOutcome close_outcome = bus::CloseOutcome::success();
    int* close_calls                = nullptr;

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        ++*close_calls;
        return close_outcome;
    }
};

// end() drops the session only for a peer that did not confirm a release.
// A teardown that failed here, on this side, leaves the session alone and
// the domain in Ending; the peer is still there for the retry.
TEST_F(TcpRemoteServerE2E, HalEndDropsTheSessionOnlyForAnUnconfirmedPeer)
{
    exposeServerGpio(server);
    ServerPump pump{server};
    Hal hal;
    ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice()));
    const uint8_t domain      = hal.backend()->ownerDomainId();
    int close_calls           = 0;
    ChosenTeardownBus* chosen = nullptr;
    const auto key            = bus::ResourceKey::fromPins(types::bus_kind_t::I2C, {40, 41});
    auto filed                = bus::GlobalBusRegistry::instance().acquireOrFind(
        domain, types::bus_kind_t::I2C, bus::BusRole::Master, key, [&]() -> result_t<std::unique_ptr<bus::IBus>> {
            auto made         = std::unique_ptr<ChosenTeardownBus>(new ChosenTeardownBus());
            made->close_calls = &close_calls;
            chosen            = made.get();
            return std::unique_ptr<bus::IBus>(std::move(made));
        });
    ASSERT_TRUE(filed.has_value()) << "err=" << error::toString(filed.error());

    // A local failure: one close, no second pass after dropping anything.
    chosen->close_outcome = bus::CloseOutcome::partialOrUnknown(error::error_t::IO_ERROR);
    EXPECT_EQ(lhal_test_support::resultError(hal.end()), error::error_t::IO_ERROR);
    EXPECT_EQ(close_calls, 1);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);
    EXPECT_TRUE(remote::hasRemoteConnection(hal));

    // The same failure reported as the peer's: the session is dropped and
    // the buses are closed once more, without the peer.
    chosen->close_outcome =
        bus::CloseOutcome::peerUnconfirmed(bus::CloseOutcome::partialOrUnknown(error::error_t::TIMEOUT_ERROR));
    EXPECT_EQ(lhal_test_support::resultError(hal.end()), error::error_t::TIMEOUT_ERROR);
    EXPECT_EQ(close_calls, 3);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Ending);

    chosen->close_outcome = bus::CloseOutcome::success();
    ASSERT_OK_RESULT(hal.end());
    EXPECT_EQ(close_calls, 4);
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(domain), 0u);
}

// A pin kept across end() is never rebound to the next device: its port
// storage stays valid, its session is closed.
TEST_F(TcpRemoteServerE2E, HalPinKeptAcrossEndStaysClosedAndDistinctFromTheNextBinding)
{
    exposeServerGpio(server);
    const auto endpoint = tcpEndpoint(server);

    ServerPump pump{server};
    Hal hal;
    ASSERT_OK_RESULT(remote::connect(hal, endpoint.c_str(), quickDevice()));
    ASSERT_TRUE(hal.Gpio.hasGPIO(0));

    auto old_result = hal.Gpio.tryGetPin(0);
    ASSERT_TRUE(old_result.has_value());
    auto old_pin                = old_result.value();
    auto* old_port              = old_pin.getPort();
    const bool old_cached_level = old_pin.read();
    auto old_port_result        = hal.Gpio.getPort(0, 0);
    ASSERT_TRUE(old_port_result.has_value());
    auto old_port_access          = old_port_result.value();
    const uint32_t old_port_cache = old_port_access.port->readPort();

    ASSERT_OK_RESULT(hal.end());
    ASSERT_TRUE(waitForConnectionCount(server, 0u));
    ASSERT_OK_RESULT(remote::connect(hal, endpoint.c_str(), quickDevice()));
    ASSERT_TRUE(hal.Gpio.hasGPIO(0));
    auto new_result = hal.Gpio.tryGetPin(0);
    ASSERT_TRUE(new_result.has_value());
    EXPECT_NE(new_result.value().getPort(), old_port);
    auto new_port_result = hal.Gpio.getPort(0, 0);
    ASSERT_TRUE(new_port_result.has_value());
    EXPECT_NE(new_port_result.value().port, old_port_access.port);

    // The old pin is not silently rebound to the new device/session.  Its
    // connection is closed, so void operations are no-ops and reads retain
    // the final cache without dereferencing freed connection storage.
    old_pin.write(!old_cached_level);
    auto old_mode = old_pin.setMode(types::GpioMode::Output);
    ASSERT_FALSE(old_mode.has_value());
    EXPECT_EQ(old_mode.error(), error::error_t::CLOSED);
    EXPECT_EQ(old_pin.read(), old_cached_level);
    old_port_access.port->writePort(~old_port_cache, old_port_cache);
    EXPECT_EQ(old_port_access.port->readPort(), old_port_cache);
}

// The peer is gone and cannot confirm that it released its buses. end()
// does not wait for it: the proxies are closed locally, the Hal is unbound
// and can begin again.
TEST_F(TcpRemoteServerE2E, HalEndAfterThePeerIsGoneStillUnbinds)
{
    exposeServerGpio(server);
    Hal hal;
    i2c::BusHandle held;
    {
        ServerPump pump{server};
        ASSERT_OK_RESULT(remote::connect(hal, tcpEndpoint(server).c_str(), quickDevice(200)));
        auto bus = hal.I2C.acquire(i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21));
        ASSERT_TRUE(bus.has_value()) << "err=" << error::toString(bus.error());
        held = bus.value();
    }
    const uint8_t proxy_domain = hal.backend()->ownerDomainId();
    ASSERT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(proxy_domain), 1u);
    server.end();

    ASSERT_OK_RESULT(hal.end());
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Unbound);
    EXPECT_EQ(hal.backend(), nullptr);
    EXPECT_FALSE(remote::hasRemoteConnection(hal));
    EXPECT_FALSE(hal.Gpio.hasGPIO(0));
    EXPECT_EQ(hal.Services.size(), 0u);
    EXPECT_EQ(bus::GlobalBusRegistry::instance().occupiedCount(proxy_domain), 0u);
    auto stale = held.probe(0x08, ::lhal::v2::bus::WaitFor::ms(50));
    EXPECT_EQ(lhal_test_support::resultOperation(stale), error::error_t::CLOSED);

    ASSERT_OK_RESULT(remote::connect(hal, "local"));
    EXPECT_EQ(hal.resourceDomain().binding(), DomainBinding::Local);
    ASSERT_OK_RESULT(hal.end());
}

// A bus built directly resolves its pins through the default Hal. While that
// Hal talks to a remote device the pin numbers are not this MCU's, so the
// bus is refused instead of driving the wrong pins.
TEST_F(TcpRemoteServerE2E, DirectlyBuiltBusIsRefusedWhileTheDefaultHalIsRemote)
{
    // Whatever happens below, the following tests get a local default Hal.
    struct RestoreLocal {
        ~RestoreLocal()
        {
            (void)Lovyan_Hal.end();
            (void)Lovyan_Hal.begin();
        }
    } restore;

    ServerPump pump{server};
    ASSERT_OK_RESULT(Lovyan_Hal.end());
    ASSERT_OK_RESULT(remote::connect(Lovyan_Hal, tcpEndpoint(server).c_str(), quickDevice()));
    ASSERT_EQ(Lovyan_Hal.resourceDomain().binding(), DomainBinding::Remote);

    const auto wiring = i2c::BusConfig{}.setPinScl(22).setPinSda(21);
    {
        i2c::Bus facade;
        EXPECT_EQ(lhal_test_support::resultError(facade.init(wiring)), error::error_t::INVALID_STATE);
        i2c::Bus_software software;
        EXPECT_EQ(lhal_test_support::resultError(software.init(wiring)), error::error_t::INVALID_STATE);
    }

    ASSERT_OK_RESULT(Lovyan_Hal.end());
    ASSERT_OK_RESULT(Lovyan_Hal.begin());
    i2c::Bus_software local;
    ASSERT_OK_RESULT(local.init(wiring));
    ASSERT_OK_RESULT(local.close());
}

TEST(TcpRemoteSpiAccessor, MasterAccessorWithCsDoesNotTouchUnboundLocalGpio)
{
    ASSERT_OK_RESULT(Lovyan_Hal.end());
    struct RestoreDefaultHal {
        ~RestoreDefaultHal()
        {
            (void)Lovyan_Hal.begin();
        }
    } restore;

    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    spi::IBusConfig bus_cfg = spi::IBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19);
    spi::Bus_remote bus{session, 0, bus_cfg};
    EXPECT_FALSE(bus.managesLocalCsPin());

    spi::MasterAccessConfig access_cfg{};
    access_cfg.pin_cs = 5;
    access_cfg.freq   = 1000000;
    spi::MasterAccessor accessor{bus, access_cfg};
    EXPECT_EQ(accessor.getConfig().pin_cs, 5);
}

TEST(TcpRemoteStreamSoak, UartWriteCompletesBeyondCreditDriftWindow)
{
    SessionPair pair;
    remote::RemoteSession session{pair.enc_a, pair.dec_a, pair.wire_ba.source(), pair.wire_ab.sink()};
    remote::RemoteServerAdapter adapter{pair.enc_b, pair.dec_b, pair.wire_ab.source(), pair.wire_ba.sink()};
    remote::RemoteServerHandler handler;
    uint8_t scratch[remote::kMaxScriptSize];
    remote::Server server{data::DataSpan{scratch, sizeof(scratch)}};

    uart::AccessConfig server_cfg{};
    server_cfg.write_timeout = lhal::v2::bus::WaitFor::ms(1000);
    RecordingUARTBus sink{101};
    uart::Accessor server_uart{sink, server_cfg};
    auto reg = server.registerUART(0, server_uart);
    ASSERT_TRUE(reg.has_value()) << "err=" << error::toString(reg.error());

    handler.server = &server;
    adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
    adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);
    session.setPeerPoll(
        [](void* ctx) {
            auto* a = static_cast<remote::RemoteServerAdapter*>(ctx);
            (void)a->service();
        },
        &adapter);

    constexpr size_t kTransferSize = 520 * 1024;
    std::vector<uint8_t> tx_data(kTransferSize);
    for (size_t i = 0; i < tx_data.size(); ++i) {
        tx_data[i] = static_cast<uint8_t>(i & 0xFF);
    }

    data::MemorySource tx_src{tx_data.data(), tx_data.size()};
    uart::IBusConfig bus_cfg;
    uart::Bus_remote bus{session, 0, bus_cfg};
    uart::AccessConfig access_cfg{};
    access_cfg.write_timeout = lhal::v2::bus::WaitFor::ms(1000);
    uart::TxAccessor accessor{bus, access_cfg};

    // 520 KiB crosses the historical ~230 KiB credit-drift window while
    // exercising the real Server pending-stream executor, not a hand-rolled
    // drain harness.
    auto written = accessor.write(tx_src, tx_data.size());

    ASSERT_TRUE(written.has_value()) << "err=" << error::toString(written.error()) << " consumed=" << sink.bytes.size()
                                     << " remaining_src=" << (tx_src.eof() ? 0 : 1);
    EXPECT_EQ(written.value(), tx_data.size());
    EXPECT_TRUE(tx_src.eof());
    EXPECT_GT(sink.write_calls, 1u);
    ASSERT_EQ(sink.bytes.size(), tx_data.size());
    EXPECT_EQ(0, ::memcmp(sink.bytes.data(), tx_data.data(), tx_data.size()));
}

TEST(BsdTcpStreamTest, ConnectErrorStateReconnectAndMultiAddrinfoFallback)
{
    lhal::v2::detail::BsdTcpStream stream;
    EXPECT_EQ(stream.connect("127.0.0.1", 1, 200), error::error_t::IO_ERROR);
    EXPECT_FALSE(stream.isOpen());

    lhal::v2::detail::BsdTcpListener listener;
    ASSERT_EQ(listener.listen(0, "127.0.0.1", 2), error::error_t::OK);
    const uint16_t port = listener.boundPort();
    ASSERT_NE(port, 0u);

    // First connection, then reconnect on the same stream (replaces held socket).
    ASSERT_EQ(stream.connect("127.0.0.1", port, 500), error::error_t::OK);
    EXPECT_TRUE(stream.isOpen());
    const int accepted1 = listener.accept(500);
    ASSERT_GE(accepted1, 0);
    lhal::v2::detail::BsdTcpStream peer1;
    ASSERT_EQ(peer1.attach(accepted1), error::error_t::OK);

    ASSERT_EQ(stream.connect("127.0.0.1", port, 500), error::error_t::OK);
    EXPECT_TRUE(stream.isOpen());
    const int accepted2 = listener.accept(500);
    ASSERT_GE(accepted2, 0);
    lhal::v2::detail::BsdTcpStream peer2;
    ASSERT_EQ(peer2.attach(accepted2), error::error_t::OK);

    // Verify new socket exchanges data cleanly after replacement.
    const uint8_t ping = 0x5A;
    auto wr            = stream.write(data::ConstDataSpan{&ping, 1});
    ASSERT_TRUE(wr.has_value());
    EXPECT_EQ(wr.value(), 1u);
    uint8_t got = 0;
    auto rd     = peer2.read(data::DataSpan{&got, 1});
    ASSERT_TRUE(rd.has_value());
    EXPECT_EQ(rd.value(), 1u);
    EXPECT_EQ(got, ping);
    peer1.close();
    peer2.close();

    // Multi-addrinfo fallback: "localhost" typically tries ::1 before 127.0.0.1.
    ASSERT_EQ(stream.connect("localhost", port, 500), error::error_t::OK);
    EXPECT_TRUE(stream.isOpen());
    const int accepted3 = listener.accept(500);
    ASSERT_GE(accepted3, 0);
    lhal::v2::detail::BsdTcpStream peer3;
    ASSERT_EQ(peer3.attach(accepted3), error::error_t::OK);
    peer3.close();
    stream.close();
    listener.close();
}

// readableBytes() must not answer zero while bytes have arrived
// (stream.hpp contract): consumers size their work from it, so a
// hiding zero (or an error, which they treat the same) throttles
// reception.
class PeekProbeStream : public detail::BsdTcpStream {
public:
    void forceFionreadBroken()
    {
        _fionread_broken = true;
    }
    bool fionreadBroken() const
    {
        return _fionread_broken;
    }
    error::error_t latchedError() const
    {
        return _latched_read_error;
    }
};

struct TcpPair {
    detail::BsdTcpListener listener;
    PeekProbeStream client;
    detail::BsdTcpStream peer;

    bool open()
    {
        if (listener.listen(0, "127.0.0.1") != error::error_t::OK) {
            return false;
        }
        if (client.connect("127.0.0.1", listener.boundPort(), 500) != error::error_t::OK) {
            return false;
        }
        const int fd = listener.accept(500);
        return fd >= 0 && peer.attach(fd) == error::error_t::OK;
    }
};

size_t readableEventually(PeekProbeStream& stream)
{
    for (int i = 0; i < 200; ++i) {
        auto r = stream.readableBytes();
        if (r.has_value() && r.value() > 0) {
            return r.value();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return 0;
}

// Poll until at least `target` bytes are reported, so fragmented
// delivery cannot make a capped-count expectation flaky.
size_t readableAtLeast(PeekProbeStream& stream, size_t target)
{
    size_t seen = 0;
    for (int i = 0; i < 500; ++i) {
        auto r = stream.readableBytes();
        if (r.has_value()) {
            seen = r.value();
            if (seen >= target) {
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return seen;
}

TEST(BsdTcpReadableBytes, ReportsArrivedBytesOnTheIoctlPath)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    const uint8_t pat[] = {0x10, 0x11, 0x12, 0x13, 0x14};
    auto sent           = pair.peer.write({pat, sizeof(pat)});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    EXPECT_EQ(readableEventually(pair.client), sizeof(pat));

    uint8_t got[sizeof(pat)] = {};
    auto rd                  = pair.client.read({got, sizeof(got)});
    ASSERT_TRUE(rd.has_value()) << error::toString(rd.error());
    EXPECT_EQ(rd.value(), sizeof(pat));
    EXPECT_EQ(0, ::memcmp(got, pat, sizeof(pat)));
    auto empty = pair.client.readableBytes();
    ASSERT_TRUE(empty.has_value()) << error::toString(empty.error());
    EXPECT_EQ(empty.value(), 0u);
}

TEST(BsdTcpReadableBytes, PeekFallbackCountsWithoutConsuming)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    pair.client.forceFionreadBroken();

    std::vector<uint8_t> pat(300);
    for (size_t i = 0; i < pat.size(); ++i) {
        pat[i] = static_cast<uint8_t>(i & 0xFF);
    }
    auto sent = pair.peer.write({pat.data(), pat.size()});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    ASSERT_EQ(sent.value(), pat.size());

    // The peek probe is capped at the probe size: a lower bound, not zero.
    EXPECT_EQ(readableAtLeast(pair.client, detail::BsdTcpStream::kPeekProbeSize), detail::BsdTcpStream::kPeekProbeSize);

    // Peeking consumed nothing: every byte is still read back in order.
    std::vector<uint8_t> got(pat.size());
    size_t total = 0;
    while (total < got.size()) {
        auto rd = pair.client.read({got.data() + total, got.size() - total});
        ASSERT_TRUE(rd.has_value()) << error::toString(rd.error());
        ASSERT_GT(rd.value(), 0u);
        total += rd.value();
    }
    EXPECT_EQ(got, pat);
}

TEST(BsdTcpReadableBytes, PeekFallbackPeerCloseStaysOpenUntilRead)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    pair.client.forceFionreadBroken();
    pair.peer.close();
    // Wait until the FIN has actually arrived before peeking at it.
    ASSERT_GT(detail::waitFd(pair.client.nativeHandle(), false, 1000), 0);

    auto r = pair.client.readableBytes();
    ASSERT_TRUE(r.has_value()) << error::toString(r.error());
    EXPECT_EQ(r.value(), 0u);
    EXPECT_TRUE(pair.client.isOpen());
    // The peek recorded the orderly close instead of dropping it.
    EXPECT_EQ(pair.client.latchedError(), error::error_t::CLOSED);

    // The peek saw the orderly close, so the next read reports CLOSED
    // (not an IO_ERROR from a FIN the peek may have consumed).
    uint8_t b = 0;
    auto rd   = pair.client.read({&b, 1});
    ASSERT_FALSE(rd.has_value());
    EXPECT_EQ(rd.error(), error::error_t::CLOSED);
    EXPECT_FALSE(pair.client.isOpen());
}

TEST(BsdTcpReadableBytes, PeekFallbackLatchedCloseSurfacesOnReadableBytes)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    pair.client.forceFionreadBroken();
    pair.peer.close();
    ASSERT_GT(detail::waitFd(pair.client.nativeHandle(), false, 1000), 0);

    auto first = pair.client.readableBytes();
    ASSERT_TRUE(first.has_value()) << error::toString(first.error());
    EXPECT_EQ(first.value(), 0u);
    EXPECT_TRUE(pair.client.isOpen());

    // readableBytes() repeats the record without closing; read() is
    // the call that reports it and closes.
    auto second = pair.client.readableBytes();
    ASSERT_FALSE(second.has_value());
    EXPECT_EQ(second.error(), error::error_t::CLOSED);
    EXPECT_TRUE(pair.client.isOpen());

    uint8_t b = 0;
    auto rd   = pair.client.read({&b, 1});
    ASSERT_FALSE(rd.has_value());
    EXPECT_EQ(rd.error(), error::error_t::CLOSED);
    EXPECT_FALSE(pair.client.isOpen());
}

TEST(BsdTcpReadableBytes, PeekFallbackResetSurfacesAsIoErrorOnRead)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    pair.client.forceFionreadBroken();

    // Closing with a zero linger sends RST instead of FIN.
    struct linger ling {};
    ling.l_onoff  = 1;
    ling.l_linger = 0;
    ASSERT_EQ(::setsockopt(pair.peer.nativeHandle(), SOL_SOCKET, SO_LINGER, &ling, sizeof(ling)), 0);
    pair.peer.close();
    ASSERT_GT(detail::waitFd(pair.client.nativeHandle(), false, 1000), 0);

    auto r = pair.client.readableBytes();
    ASSERT_TRUE(r.has_value()) << error::toString(r.error());
    EXPECT_EQ(r.value(), 0u);
    EXPECT_TRUE(pair.client.isOpen());
    // The peek recorded the reset as a hard error, not a close.
    EXPECT_EQ(pair.client.latchedError(), error::error_t::IO_ERROR);

    // In consumer order: readableBytes() may be called again before
    // read(), and the record must survive that (not degrade into a
    // closed-fd CLOSED).
    auto again = pair.client.readableBytes();
    ASSERT_FALSE(again.has_value());
    EXPECT_EQ(again.error(), error::error_t::IO_ERROR);
    EXPECT_TRUE(pair.client.isOpen());

    // On some OSes the peek clears the pending error, so without the
    // recorded error the next read would misreport this as a close.
    uint8_t b = 0;
    auto rd   = pair.client.read({&b, 1});
    ASSERT_FALSE(rd.has_value());
    EXPECT_EQ(rd.error(), error::error_t::IO_ERROR);
    EXPECT_FALSE(pair.client.isOpen());
}

TEST(BsdTcpReadableBytes, ResetSurfacesAsIoErrorThroughStreamSource)
{
    TcpPair pair;
    ASSERT_TRUE(pair.open());
    pair.client.forceFionreadBroken();

    struct linger ling {};
    ling.l_onoff  = 1;
    ling.l_linger = 0;
    ASSERT_EQ(::setsockopt(pair.peer.nativeHandle(), SOL_SOCKET, SO_LINGER, &ling, sizeof(ling)), 0);
    pair.peer.close();
    ASSERT_GT(detail::waitFd(pair.client.nativeHandle(), false, 1000), 0);

    uint8_t scratch[256];
    data::StreamSource src{pair.client, data::DataSpan{scratch, sizeof(scratch)}};
    // The consumer order the frame pump uses: readyBytes, then peek.
    EXPECT_EQ(data::detail::SourceReadiness::readyBytes(src, sizeof(scratch)), 0u);
    auto peeked = src.peek(sizeof(scratch));
    ASSERT_FALSE(peeked.has_value());
    EXPECT_EQ(peeked.error(), error::error_t::IO_ERROR);
    EXPECT_FALSE(pair.client.isOpen());
}

// The errno table behind the FIONREAD latch. The flow from an actual
// ioctl failure to the latch cannot be driven on a POSIX host, where
// FIONREAD succeeds; only the classification is observable here.
TEST(FionreadUnsupported, ClassifiesUnsupportedErrnos)
{
    EXPECT_TRUE(detail::fionreadUnsupported(ENOSYS));
    EXPECT_TRUE(detail::fionreadUnsupported(EINVAL));
    EXPECT_TRUE(detail::fionreadUnsupported(ENOTTY));
    EXPECT_TRUE(detail::fionreadUnsupported(EOPNOTSUPP));
    EXPECT_FALSE(detail::fionreadUnsupported(EINTR));
    EXPECT_FALSE(detail::fionreadUnsupported(EAGAIN));
    EXPECT_FALSE(detail::fionreadUnsupported(ECONNRESET));
    EXPECT_FALSE(detail::fionreadUnsupported(EPIPE));
    EXPECT_FALSE(detail::fionreadUnsupported(0));
}

TEST(BsdTcpReadableBytes, CloseResetsThePeekFallback)
{
    PeekProbeStream stream;
    stream.forceFionreadBroken();
    EXPECT_TRUE(stream.fionreadBroken());
    stream.close();
    EXPECT_FALSE(stream.fionreadBroken());
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::installBusRegistryCleanup();
    return RUN_ALL_TESTS();
}
