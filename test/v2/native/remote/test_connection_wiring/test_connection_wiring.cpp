// SPDX-License-Identifier: MIT
#include <LovyanHAL_remote.hpp>
#include <gtest/gtest.h>
#include <lhal/v2/hal/remote/server_bus_pool.hpp>
#include <lhal/v2/hal/remote/server_connection_wiring.hpp>
#include <lhal/v2/hal/remote/server_handler.hpp>
#include "support/gtest_watchdog.hpp"

#include <pthread.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace {
namespace v2 = lhal::v2;

struct Connection {
    v2::data::MuxFrameEncoder enc{v2::memory::defaultAllocator()};
    v2::data::MuxFrameDecoder dec{v2::memory::defaultAllocator()};
    v2::data::MemorySource wire_src{v2::data::ConstDataSpan{}};
    uint8_t tx[256];
    v2::data::MemorySink wire_snk{tx, sizeof(tx)};
    uint8_t scratch[v2::remote::kMaxScriptSize];
    v2::remote::Server server{v2::data::DataSpan{scratch, sizeof(scratch)}};
    v2::remote::RemoteServerAdapter adapter{enc, dec, wire_src, wire_snk};
    v2::remote::ServerBusPool pool;
    v2::remote::ServerPhysicalBusPool phys;
    v2::remote::RemoteServerHandler handler;

    void wire()
    {
        v2::remote::ConnectionWiring cfg;
        cfg.phys_pool   = &phys;
        cfg.hello_flags = 0x01;
        v2::remote::wireConnection(server, pool, handler, adapter, cfg);
    }
};

void* idle(void*)
{
    return nullptr;
}
void* wireOnce(void* arg)
{
    static_cast<Connection*>(arg)->wire();
    return nullptr;
}

// Deepest byte touched by a thread running `entry` on a painted stack.
size_t stackUsed(void* (*entry)(void*), void* arg)
{
    constexpr size_t kSize  = 512 * 1024;
    constexpr size_t kAlign = 16 * 1024;
    std::vector<uint8_t> memory(kSize + kAlign, 0xA5);
    auto base = (reinterpret_cast<uintptr_t>(memory.data()) + kAlign - 1) & ~(kAlign - 1);
    auto* low = reinterpret_cast<uint8_t*>(base);
    pthread_attr_t attr;
    EXPECT_EQ(pthread_attr_init(&attr), 0);
    EXPECT_EQ(pthread_attr_setstack(&attr, low, kSize), 0);
    pthread_t thread;
    EXPECT_EQ(pthread_create(&thread, &attr, entry, arg), 0);
    EXPECT_EQ(pthread_join(thread, nullptr), 0);
    pthread_attr_destroy(&attr);
    size_t untouched = 0;
    while (untouched < kSize && low[untouched] == 0xA5) ++untouched;
    return kSize - untouched;
}

}  // namespace

// wireConnection runs on the caller's stack, which on ESP-IDF is the main task
// (3584 bytes by default). The pool and the handler are several KiB each, so
// resetting them must not build a second copy there.
TEST(ConnectionWiring, DoesNotCopyThePoolOrTheHandlerOnTheStack)
{
    auto connection       = std::make_unique<Connection>();
    const size_t baseline = stackUsed(&idle, nullptr);
    const size_t used     = stackUsed(&wireOnce, connection.get());
    const size_t wiring   = used > baseline ? used - baseline : 0;
    EXPECT_LT(wiring, sizeof(v2::remote::RemoteServerHandler)) << "pool=" << sizeof(v2::remote::ServerBusPool);
    EXPECT_LT(wiring, sizeof(v2::remote::ServerBusPool));
}

TEST(ConnectionWiring, RewiringStartsFromTheInitialState)
{
    auto connection = std::make_unique<Connection>();
    connection->wire();
    auto& handler                      = connection->handler;
    handler.gpio_event_seq             = 7;
    handler.gpio_snapshot_count        = 3;
    handler.gpio_subscriptions[0].used = true;
    handler.registerActiveSeq(5);
    connection->wire();
    EXPECT_EQ(handler.gpio_event_seq, 0);
    EXPECT_EQ(handler.gpio_snapshot_count, 0u);
    EXPECT_FALSE(handler.gpio_subscriptions[0].used);
    uint8_t ids[4];
    EXPECT_EQ(handler.encodeActiveSeqs(ids, sizeof(ids)), 0u);
    EXPECT_EQ(handler.server, &connection->server);
    EXPECT_EQ(handler.pool, &connection->pool);
    EXPECT_EQ(connection->pool.server, &connection->server);
    EXPECT_EQ(connection->pool.phys, &connection->phys);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
