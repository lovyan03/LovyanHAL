// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <lhal/lhal_config.hpp>
// Select the real ESP-IDF Temp pool and fallback with the fake capability heap.
#define ESP_PLATFORM 1
#include "lhal/hal/v2/memory/allocator.hpp"
#undef ESP_PLATFORM

#include <LovyanHAL_remote.hpp>

#include "lhal/hal/v2/bus/bus.inl"
#include "lhal/hal/v2/data/mux.inl"
#include "lhal/hal/v2/data/ring.inl"
#include "lhal/hal/v2/data/stream.inl"
#include "lhal/hal/v2/frame/frame.inl"
#include "lhal/hal/v2/remote/credit_notifier.hpp"
#include "lhal/hal/v2/remote/stream_receive_source.hpp"
#include "lhal/hal/v2/spi/spi.inl"

// Keep ESP_PLATFORM local to the backend include. Defining it for the whole
// host TU would select every ESP-IDF framework header, while this harness only
// supplies the SPI master's SDK boundary. espidf_version.hpp is primed first
// so its unrelated global SDK include stays outside this peripheral harness.
#include "lhal/variants/frameworks/espidf/detail/espidf_version.hpp"
#define ESP_IDF_VERSION_VAL(major, minor, patch) ((major) * 10000 + (minor) * 100 + (patch))
#define ESP_IDF_VERSION                          ESP_IDF_VERSION_VAL(5, 4, 0)
#define ESP_PLATFORM                             1
#undef LHAL_ESPIDF_SPI_HAS_MASTER
#define LHAL_ESPIDF_SPI_HAS_MASTER 1
#include "lhal/hal/v2/memory/pool.inl"
#include "lhal/hal/v2/memory/allocator.inl"
#include "lhal/variants/frameworks/espidf/hal/spi/spi.inl"
#undef ESP_PLATFORM
#undef ESP_IDF_VERSION
#undef ESP_IDF_VERSION_VAL

#include <driver/spi_master.h>
#include <esp_memory_utils.h>

#if defined(__SANITIZE_ADDRESS__)
#define LHAL_TEST_LEAK_CHECKER 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define LHAL_TEST_LEAK_CHECKER 1
#endif
#endif
#if defined(LHAL_TEST_LEAK_CHECKER) && __has_include(<sanitizer/lsan_interface.h>)
#include <sanitizer/lsan_interface.h>
#else
#undef LHAL_TEST_LEAK_CHECKER
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// test_build_src=false keeps unrelated framework variants out of this
// peripheral harness. Supply the bootstrap symbols that the generic SPI
// accessor references; the resource context deliberately leaves GPIO
// pin setup inactive, while CS/DC ordering is observed at the fake IDF edge.
namespace lhal::v2::service {
uint64_t sharedNowUs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch())
            .count());
}
}  // namespace lhal::v2::service

namespace lhal::v2::bus {
const LocalResourceContext& defaultLocalResources()
{
    static memory::Allocator allocator;
    static const LocalResourceContext resources{nullptr, nullptr, &allocator, {}};
    return resources;
}
}  // namespace lhal::v2::bus

namespace lhal::v2::memory {
Allocator& defaultAllocator()
{
    return *bus::defaultLocalResources().memory;
}
}  // namespace lhal::v2::memory

namespace lhal::v2::gpio {
Pin GPIOGroup::getPin(types::gpio_number_t) const
{
    return {};
}
result_t<Pin> GPIOGroup::tryGetPin(types::gpio_number_t) const
{
    return Pin{};
}
}  // namespace lhal::v2::gpio

namespace {

namespace bus    = lhal::v2::bus;
namespace data   = lhal::v2::data;
namespace error  = lhal::v2::error;
namespace memory = lhal::v2::memory;
namespace spi    = lhal::v2::spi;
using lhal::v2::result_t;

constexpr size_t dma_chunk = 1280;

size_t callIndex(const std::vector<std::string>& calls, const char* call, size_t occurrence = 1)
{
    size_t observed = 0;
    for (size_t i = 0; i < calls.size(); ++i) {
        if (calls[i] == call && ++observed == occurrence) {
            return i;
        }
    }
    return calls.size();
}

class OrderedSink : public data::Sink {
public:
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        lhal_hostharness::fakeSpiMaster().call_order.emplace_back("sink.reserve");
        if (_lend_active) {
            _overlapped_lend = true;
            return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
        }
        _lend_active = true;
        return data::DataSpan{_bytes.data() + _committed, std::min<size_t>(4, max_len)};
    }

    result_t<void> commit(size_t count) override
    {
        lhal_hostharness::fakeSpiMaster().call_order.emplace_back("sink.commit");
        if (!_lend_active) {
            return m5::stl::make_unexpected(error::error_t::INVALID_STATE);
        }
        _lend_active = false;
        _committed += count;
        return {};
    }

    bool closed() const override
    {
        return false;
    }

    bool overlappedLend() const
    {
        return _overlapped_lend;
    }

    const std::array<uint8_t, 8>& bytes() const
    {
        return _bytes;
    }

private:
    std::array<uint8_t, 8> _bytes{};
    size_t _committed     = 0;
    bool _lend_active     = false;
    bool _overlapped_lend = false;
};

class RejectingSink : public data::MemorySink {
public:
    using MemorySink::MemorySink;

    result_t<void> commit(size_t count) override
    {
        commit_attempt = count;
        return m5::stl::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }

    size_t commit_attempt = 0;
};

spi::IBusConfig busConfig()
{
    spi::IBusConfig config;
    config.pin_clk  = 1;
    config.pin_mosi = 2;
    config.pin_miso = 3;
    return config;
}

spi::MasterAccessConfig accessConfig(uint32_t freq = 1000000)
{
    spi::MasterAccessConfig config{};
    config.pin_cs = 4;
    config.freq   = freq;
    return config;
}

class ProbeBus : public spi::Bus_espidf {
public:
    using Bus_espidf::transferBackend;
    using Bus_espidf::transferBusyBackend;
    using Bus_espidf::waitTransferBackend;
};

class ProbeAccessor : public spi::MasterAccessor {
public:
    ProbeAccessor(ProbeBus& bus, const spi::MasterAccessConfig& access)
        : spi::MasterAccessor{bus, access}, context{makeOperationContext(access)}
    {
    }

    bus::OperationContext<spi::MasterAccessConfig> context;
};

struct Harness {
    ProbeBus bus;
    ProbeAccessor accessor;

    explicit Harness(spi::MasterAccessConfig access = accessConfig(), spi::IBusConfig config = busConfig(),
                     int effective_freq_khz = 0, size_t dma_max_bits = 1u << 18)
        : accessor{bus, access}
    {
        lhal_hostharness::resetSpiMaster();
        auto& driver              = lhal_hostharness::fakeSpiMaster();
        driver.effective_freq_khz = effective_freq_khz;
        driver.dma_max_bits       = dma_max_bits;
        auto initialized          = bus.init(config);
        if (!initialized.has_value()) {
            ADD_FAILURE() << "init err=" << error::toString(initialized.error());
            return;
        }
        auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
        if (!begun.has_value()) {
            ADD_FAILURE() << "beginAccess err=" << error::toString(begun.error());
        }
    }

    ~Harness()
    {
        if (accessor.inAccess()) {
            (void)accessor.endAccess();
        }
    }
};

struct TransferQueryProbe {
    explicit TransferQueryProbe(Harness& harness) : harness{harness}
    {
    }

    bool query()
    {
        if (inside) {
            ++reentries;
            return false;
        }
        inside = true;
        busy.push_back(harness.accessor.transferBusy());
        auto waited = harness.bus.waitTransferBackend(harness.accessor.context);
        wait_errors.push_back(waited.has_value() ? error::error_t::OK : waited.error());
        inside = false;
        return reentries == 0;
    }

    Harness& harness;
    std::vector<bool> busy;
    std::vector<error::error_t> wait_errors;
    size_t reentries = 0;
    bool inside      = false;
};

class QueryingSource : public data::MemorySource {
public:
    QueryingSource(data::ConstDataSpan bytes, TransferQueryProbe& probe) : MemorySource{bytes}, _probe{probe}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (!_probe.query()) {
            return m5::stl::make_unexpected(error::error_t::IO_ERROR);
        }
        return MemorySource::peek(std::min<size_t>(max_len, 1));
    }

private:
    TransferQueryProbe& _probe;
};

class QueryingSink : public data::MemorySink {
public:
    QueryingSink(data::DataSpan bytes, TransferQueryProbe& probe) : MemorySink{bytes}, _probe{probe}
    {
    }

    result_t<void> commit(size_t count) override
    {
        if (!_probe.query()) {
            return m5::stl::make_unexpected(error::error_t::IO_ERROR);
        }
        return MemorySink::commit(count);
    }

private:
    TransferQueryProbe& _probe;
};

class ReenteringSource : public data::MemorySource {
public:
    ReenteringSource(data::ConstDataSpan bytes, Harness& harness, data::ConstDataSpan nested, size_t enter_at,
                     bool direct_backend)
        : MemorySource{bytes},
          _harness{harness},
          _nested{nested},
          _nested_source{nested},
          _enter_at{enter_at},
          _direct_backend{direct_backend}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (++_peeks == _enter_at) {
            if (_direct_backend) {
                auto result  = _harness.bus.transferBackend(_harness.accessor.context, spi::TransferDesc{},
                                                            &_nested_source, _nested.size, nullptr, 0);
                nested_error = m5hal_test_support::resultError(result);
            } else {
                auto result  = _harness.accessor.transfer(spi::TransferDesc{}, _nested, {});
                nested_error = result.has_value() ? error::error_t::OK : result.error();
            }
        }
        return MemorySource::peek(std::min<size_t>(max_len, 1));
    }

    error::error_t nested_error = error::error_t::OK;

private:
    Harness& _harness;
    const data::ConstDataSpan _nested;
    data::MemorySource _nested_source;
    const size_t _enter_at;
    const bool _direct_backend;
    size_t _peeks = 0;
};

void expectNestedTxRejected(size_t enter_at, size_t nested_size, bool direct_backend = false)
{
    const std::array<uint8_t, 8> outer{0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7};
    const std::vector<uint8_t> nested(nested_size, 0xB5);
    Harness harness;
    ReenteringSource source{
        {outer.data(), outer.size()}, harness, {nested.data(), nested.size()}, enter_at, direct_backend};
    auto sent  = harness.accessor.transfer(spi::TransferDesc{}, &source, outer.size(), nullptr, 0);
    auto ended = harness.accessor.endAccess();
    EXPECT_EQ(source.nested_error, error::error_t::BUSY);
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    EXPECT_EQ(sent->tx, outer.size());
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->transfer_id, 1u);
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(status->error, error::error_t::OK);
    EXPECT_EQ(status->totals.tx, outer.size());
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_TRUE(driver.transmitted == std::vector<uint8_t>(outer.begin(), outer.end()));
}

[[gnu::noinline]] void overwriteCallStack()
{
    volatile uint8_t bytes[4096];
    for (auto& byte : bytes) {
        byte = 0xEE;
    }
}

class FinishAttemptSource : public data::MemorySource {
public:
    using MemorySource::MemorySource;

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (auto* scope = std::exchange(guard, nullptr)) {
            auto ended   = scope->finish();
            finish_error = m5hal_test_support::resultError(ended);
        }
        return MemorySource::peek(max_len);
    }

    bus::ScopedAccess<ProbeAccessor>* guard = nullptr;
    error::error_t finish_error             = error::error_t::OK;
};

class RefillableSource : public data::Source {
public:
    explicit RefillableSource(data::ConstDataSpan data) : _data{data}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t count) override
    {
        return _data.subspan(_cursor, std::min(count, available - _cursor));
    }

    result_t<void> advance(size_t count) override
    {
        if (count > available - _cursor) return m5::stl::make_unexpected(error::error_t::INVALID_ARGUMENT);
        _cursor += count;
        return {};
    }

    bool eof() const override
    {
        return _cursor == _data.size;
    }

    size_t available = 0;

private:
    bool awaitsRefill() const override
    {
        return !eof();
    }

    data::ConstDataSpan _data;
    size_t _cursor = 0;
};

}  // namespace

TEST(EspidfSpiMaster, MissingClockPinIsInvalid)
{
    spi::Bus_espidf bus;
    auto result = bus.init(spi::IBusConfig{}.setPinMosi(2));
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), lhal::v2::error::error_t::INVALID_ARGUMENT);
}

TEST(EspidfSpiMaster, BounceIsBorrowedForTheTransferAndReturned)
{
    // begin does not reserve a DMA slab. A copy borrows Temp storage for the
    // queued descriptor and returns it when the driver finishes with it.
    lhal_hostharness::resetSpiMaster();
    auto& allocator = *bus::defaultLocalResources().memory;
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    const auto allocations = lhal_hostharness::alignedHeapAllocations;
    const auto freed       = lhal_hostharness::heapFrees;
    const auto initialized = bus.init(busConfig());
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, allocations);

    memory::TempBuffer reserved{allocator, memory::Allocator::tempPoolSize() - memory::Allocator::tempBlockSize()};
    ASSERT_TRUE(allocator.isTempPoolAllocation(reserved.data()));
    ASSERT_EQ(allocator.freeTempBlocks(), 1u);
    const auto& driver     = lhal_hostharness::fakeSpiMaster();
    const auto descriptors = lhal_hostharness::heapAllocations;
    const auto begun       = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    EXPECT_TRUE(accessor.inAccess());
    // Only the descriptors, from internal DMA-capable heap; no data buffer.
    EXPECT_EQ(lhal_hostharness::heapAllocations, descriptors + 1u);
    EXPECT_EQ(lhal_hostharness::lastHeapCaps, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    EXPECT_EQ(allocator.freeTempBlocks(), 1u);
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, allocations);

    const std::array<uint8_t, 8> tx{};
    const auto sent = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    ASSERT_EQ(driver.queued.size(), 1u);
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(driver.queued.front()->tx_buffer) % 64, 0u);
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, allocations);
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_EQ(allocator.freeTempBlocks(), 1u);
    EXPECT_EQ(lhal_hostharness::heapFrees, freed);

    memory::TempBuffer held{allocator, memory::Allocator::tempBlockSize()};
    ASSERT_EQ(allocator.freeTempBlocks(), 0u);
    const auto again = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    lhal_hostharness::denyDmaHeapAlloc = true;
    const auto rejected                 = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) EXPECT_EQ(rejected.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    const auto closed = bus.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_EQ(lhal_hostharness::heapFrees, freed);
}

TEST(EspidfSpiMaster, DescriptorsWithoutInternalDmaHeapFailTheFirstAccess)
{
    // The driver reads the descriptors from its ISR. Without internal
    // DMA-capable heap the Access fails instead of using other memory.
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    const auto initialized = bus.init(busConfig());
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());

    lhal_hostharness::denyDmaHeapAlloc = true;
    const auto denied                   = accessor.beginAccess(bus::WaitFor::ms(0));
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_EQ(m5hal_test_support::resultError(denied), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(accessor.inAccess());

    const auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
}

TEST(EspidfSpiMaster, TempHeapReallocationPreservesAlignmentAndData)
{
    memory::Allocator allocator;
    constexpr size_t size = memory::Allocator::tempPoolSize() + 1;
    memory::TempBuffer bytes{allocator, size};
    ASSERT_TRUE(bytes);
    EXPECT_FALSE(allocator.isTempPoolAllocation(bytes.data()));
    EXPECT_EQ(lhal_hostharness::lastAlignedHeapCaps, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(bytes.data()) % 64, 0u);
    std::memset(bytes.data(), 0x5a, size);

    ASSERT_TRUE(bytes.reallocate(size + 1));
    EXPECT_EQ(lhal_hostharness::lastAlignedHeapCaps, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(bytes.data()) % 64, 0u);
    const auto* data = static_cast<const uint8_t*>(bytes.data());
    EXPECT_TRUE(std::all_of(data, data + size, [](uint8_t v) { return v == 0x5a; }));

    lhal_hostharness::denyDmaHeapAlloc = true;
    const bool resized                  = bytes.reallocate(size + 2);
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_FALSE(resized);
    EXPECT_EQ(bytes.data(), data);
    EXPECT_EQ(bytes.size(), size + 1);
}

TEST(EspidfSpiMaster, TempPoolUsesAlignedRunsWithCustomBlockSize)
{
    memory::detail::FixedBlockPool<100, 32> pool;
    EXPECT_EQ(lhal_hostharness::lastAlignedHeapCaps, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    EXPECT_EQ(pool.freeSingleBlocks(), 2u);
    void* first  = pool.allocate(100);
    void* second = pool.allocate(100);
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(first) % 64, 0u);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(second) % 64, 0u);
    EXPECT_EQ(pool.allocate(100), nullptr);
    EXPECT_EQ(pool.freeSingleBlocks(), 0u);
    EXPECT_EQ(pool.largestFreeRun(), 0u);
    EXPECT_TRUE(pool.deallocate(second));
    EXPECT_EQ(pool.freeSingleBlocks(), 1u);
    EXPECT_EQ(pool.largestFreeRun(), 16u);
    EXPECT_TRUE(pool.deallocate(first));
    EXPECT_EQ(pool.largestFreeRun(), 32u);
}

TEST(EspidfSpiMaster, MissingTempPoolHasNoReceiveCapacityEvenWithWorkingFallback)
{
    lhal_hostharness::denyDmaHeapAlloc = true;
    memory::Allocator allocator;
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_FALSE(allocator.hasTempPool());
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    memory::TempBuffer bytes{allocator, 1};
    ASSERT_TRUE(bytes);
    EXPECT_FALSE(allocator.isTempPoolAllocation(bytes.data()));
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);

    data::MuxFrameEncoder out{allocator};
    data::MuxFrameDecoder in{allocator};
    EXPECT_EQ(in.createBlockStream(1), nullptr);
    uint8_t granted = 0xff;
    in.setFrameHandler(
        [](void* ctx, const lhal::v2::frame::View& frame) {
            if (frame.kind == lhal::v2::frame::Kind::Credit) *static_cast<uint8_t*>(ctx) = frame.b3;
        },
        &granted);
    lhal::v2::remote::detail::CreditNotifier notifier;
    notifier.pump(out, in);
    auto pumped = in.pump(out.output());
    ASSERT_TRUE(pumped.has_value()) << error::toString(pumped.error());
    EXPECT_EQ(*pumped, 1u);
    EXPECT_EQ(granted, 0u);
}

TEST(EspidfSpiMaster, SourcePeekCanQueryBusyAndWaitWithoutReentry)
{
    Harness harness;
    TransferQueryProbe probe{harness};
    const std::array<uint8_t, 8> tx{0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0};
    QueryingSource source{{tx.data(), tx.size()}, probe};

    auto transferred = harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(transferred.has_value()) << "transfer err=" << error::toString(transferred.error());
    EXPECT_EQ(transferred->tx, tx.size());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_EQ(probe.reentries, 0u);
    EXPECT_EQ(probe.busy, std::vector<bool>(tx.size(), true));
    EXPECT_EQ(probe.wait_errors, std::vector<error::error_t>(tx.size(), error::error_t::BUSY));
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_EQ(driver.queue_attempts, tx.size());
}

TEST(EspidfSpiMaster, NestedTransferFromSourcePeekDuringStart)
{
    expectNestedTxRejected(1, 8);
}

TEST(EspidfSpiMaster, NestedLargeTransferAtSecondPeek)
{
    expectNestedTxRejected(2, 3 * dma_chunk + 5);
}

TEST(EspidfSpiMaster, NestedTransferFromSourcePeekDuringJoin)
{
    expectNestedTxRejected(3, 8);
}

TEST(EspidfSpiMaster, BackendRejectsNestedLargeTransfer)
{
    expectNestedTxRejected(2, 3 * dma_chunk + 5, true);
}

TEST(EspidfSpiMaster, ScopedAccessKeepsOwnershipAfterCallbackFinishIsRejected)
{
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    for (bool finish_explicitly : {false, true}) {
        SCOPED_TRACE(finish_explicitly);
        Harness harness;
        auto ended = harness.accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
        FinishAttemptSource source{tx.data(), tx.size()};
        {
            bus::ScopedAccess guard{harness.accessor, bus::WaitFor::ms(0)};
            ASSERT_TRUE(guard.has_value()) << error::toString(guard.error());
            source.guard = &guard;
            auto sent    = harness.accessor.write(source, tx.size());
            ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
            EXPECT_EQ(source.finish_error, error::error_t::BUSY);
            EXPECT_TRUE(guard.has_value());
            EXPECT_TRUE(harness.accessor.inAccess());
            if (finish_explicitly) {
                auto finished = guard.finish();
                EXPECT_TRUE(finished.has_value()) << error::toString(m5hal_test_support::resultError(finished));
                EXPECT_FALSE(guard.has_value());
            }
        }
        EXPECT_FALSE(harness.accessor.inAccess());
        const auto& driver = lhal_hostharness::fakeSpiMaster();
        EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    }
}

TEST(EspidfSpiMaster, SinkCommitCanQueryBusyAndWaitWithoutReentry)
{
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 8> rx{};
    for (size_t count : {4u, 8u}) {
        SCOPED_TRACE(count);
        TransferQueryProbe probe{harness};
        QueryingSink sink{{rx.data(), count}, probe};
        const uint8_t expected = driver.next_rx_byte;

        auto transferred = harness.accessor.transfer(spi::TransferDesc{}, nullptr, 0, &sink, count);
        EXPECT_EQ(probe.reentries, 0u);
        ASSERT_TRUE(transferred.has_value()) << "transfer err=" << error::toString(transferred.error());
        EXPECT_EQ(transferred->rx, count);
        EXPECT_EQ(probe.busy, (std::vector<bool>{true}));
        EXPECT_EQ(probe.wait_errors, (std::vector<error::error_t>{error::error_t::BUSY}));
        EXPECT_TRUE(std::all_of(rx.begin(), rx.begin() + count, [expected](auto byte) { return byte == expected; }));
        EXPECT_FALSE(harness.accessor.transferBusy());
    }
    EXPECT_EQ(driver.queue_attempts, 1u);
}

TEST(EspidfSpiMaster, FullDuplexCommitsEachLendBeforeReservingTheNext)
{
    // The whole request takes 64 us. The Sink lends 4 bytes at a time.
    Harness harness;
    OrderedSink sink;
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    data::MemorySource source{tx.data(), tx.size()};
    auto result = harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), &sink, tx.size());

    ASSERT_TRUE(result.has_value()) << "transfer err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, tx.size());
    EXPECT_EQ(result->rx, tx.size());
    EXPECT_EQ(sink.bytes(), (std::array<uint8_t, 8>{0x40, 0x40, 0x40, 0x40, 0x41, 0x41, 0x41, 0x41}));
    EXPECT_FALSE(sink.overlappedLend());

    const auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_EQ(driver.max_queued, 1u);
    EXPECT_EQ(callIndex(driver.call_order, "poll_data"), driver.call_order.size());
    const auto first_completion = callIndex(driver.call_order, "complete");
    const auto first_commit     = callIndex(driver.call_order, "sink.commit");
    const auto second_reserve   = callIndex(driver.call_order, "sink.reserve", 2);
    ASSERT_LT(second_reserve, driver.call_order.size());
    EXPECT_LT(first_completion, first_commit);
    EXPECT_LT(first_commit, second_reserve);
}

TEST(EspidfSpiMaster, PollingThresholdUsesEffectiveClock)
{
    Harness harness{accessConfig(4100000), busConfig(), 4000};
    const std::array<uint8_t, 26> tx{};
    auto& driver = lhal_hostharness::fakeSpiMaster();

    // At 4 MHz 24 bytes take 48 us, 25 take 50 us and 26 take 52 us.
    auto short_transfer = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 24}, {});
    ASSERT_TRUE(short_transfer.has_value()) << "transfer err=" << error::toString(short_transfer.error());
    EXPECT_EQ(short_transfer->tx, 24u);
    EXPECT_LT(callIndex(driver.call_order, "poll_data"), driver.call_order.size());
    EXPECT_EQ(driver.queue_attempts, 0u);

    auto boundary = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 25}, {});
    ASSERT_TRUE(boundary.has_value()) << "transfer err=" << error::toString(boundary.error());
    EXPECT_EQ(boundary->tx, 25u);
    EXPECT_EQ(driver.queue_attempts, 1u);

    auto long_transfer = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 26}, {});
    ASSERT_TRUE(long_transfer.has_value()) << "transfer err=" << error::toString(long_transfer.error());
    EXPECT_EQ(long_transfer->tx, 26u);
    EXPECT_EQ(driver.queue_attempts, 2u);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_EQ(driver.tx_lengths, (std::vector<size_t>{24, 25, 26}));
}

TEST(EspidfSpiMaster, ShortFragmentedSourceUsesPollingForEveryLend)
{
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    Harness harness{accessConfig(4000000)};
    TransferQueryProbe probe{harness};
    QueryingSource source{{tx.data(), tx.size()}, probe};
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    auto sent = harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(sent.has_value());
    EXPECT_EQ(sent->tx, tx.size());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(driver.queue_attempts, 0u);
    EXPECT_EQ(driver.tx_lengths, (std::vector<size_t>{1, 1}));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_TRUE(harness.accessor.endAccess().has_value());
}

TEST(EspidfSpiMaster, ShortReceiveAndFullDuplexCompleteWithPolling)
{
    Harness harness;
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    std::array<uint8_t, 4> rx{};
    auto& driver = lhal_hostharness::fakeSpiMaster();

    auto received = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(received.has_value()) << "transfer err=" << error::toString(received.error());
    EXPECT_EQ(received->tx, 0u);
    EXPECT_EQ(received->rx, rx.size());
    EXPECT_EQ(rx, (std::array<uint8_t, 4>{0x40, 0x40, 0x40, 0x40}));

    auto duplex = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_TRUE(duplex.has_value()) << "transfer err=" << error::toString(duplex.error());
    EXPECT_EQ(duplex->tx, tx.size());
    EXPECT_EQ(duplex->rx, rx.size());
    EXPECT_EQ(rx, (std::array<uint8_t, 4>{0x41, 0x41, 0x41, 0x41}));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_LT(callIndex(driver.call_order, "poll_data", 2), driver.call_order.size());
    EXPECT_EQ(driver.queue_attempts, 0u);
}

TEST(EspidfSpiMaster, HalfDuplexReadUsesOnlyRxLengthAndItsWireTime)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi), busConfig().setPinMiso(-1)};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 8> rx{};

    auto polled = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), 4});
    ASSERT_TRUE(polled.has_value()) << "transfer err=" << error::toString(polled.error());
    EXPECT_EQ(polled->rx, 4u);
    EXPECT_LT(callIndex(driver.call_order, "poll_data"), driver.call_order.size());
    EXPECT_EQ(driver.queue_attempts, 0u);

    auto queued = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(queued.has_value()) << "transfer err=" << error::toString(queued.error());
    EXPECT_EQ(queued->rx, rx.size());
    EXPECT_EQ(driver.queue_attempts, 1u);
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{{0, 32}, {0, 64}}));
    EXPECT_EQ(rx, (std::array<uint8_t, 8>{0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41}));
    EXPECT_NE(driver.device_flags & SPI_DEVICE_3WIRE, 0u);
}

TEST(EspidfSpiMaster, HalfDuplexQueuesReceiveAfterTransmitCompletes)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi), busConfig().setPinMiso(-1)};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    std::array<uint8_t, 4> rx{};

    auto transferred = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_TRUE(transferred.has_value()) << "transfer err=" << error::toString(transferred.error());
    EXPECT_EQ(transferred->tx, tx.size());
    EXPECT_EQ(transferred->rx, rx.size());
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{{64, 0}, {0, 32}}));
    EXPECT_EQ(driver.max_queued, 1u);
    ASSERT_LT(callIndex(driver.call_order, "queue", 2), driver.call_order.size());
    EXPECT_LT(callIndex(driver.call_order, "complete"), callIndex(driver.call_order, "queue", 2));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_EQ(rx, (std::array<uint8_t, 4>{0x40, 0x40, 0x40, 0x40}));
}

TEST(EspidfSpiMaster, FullDuplexTxTailWaitsForRxBounce)
{
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    std::array<uint8_t, 4> rx{};

    auto transferred = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_TRUE(transferred.has_value()) << "transfer err=" << error::toString(transferred.error());
    EXPECT_EQ(transferred->tx, tx.size());
    EXPECT_EQ(transferred->rx, rx.size());
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{{32, 32}, {32, 0}}));
    EXPECT_EQ(driver.max_queued, 1u);
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_EQ(rx, (std::array<uint8_t, 4>{0x40, 0x40, 0x40, 0x40}));
}

TEST(EspidfSpiMaster, ReceiveAcrossDmaChunksCommitsEachLend)
{
    constexpr size_t chunk = dma_chunk;
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::vector<uint8_t> rx(2 * chunk + 37);

    auto received = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(received.has_value()) << "transfer err=" << error::toString(received.error());
    EXPECT_EQ(received->tx, 0u);
    EXPECT_EQ(received->rx, rx.size());
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{
                                       {chunk * 8, chunk * 8}, {chunk * 8, chunk * 8}, {37 * 8, 37 * 8}}));
    EXPECT_EQ(driver.max_queued, 1u);
    std::vector<uint8_t> expected(chunk, 0x40);
    expected.resize(2 * chunk, 0x41);
    expected.resize(rx.size(), 0x42);
    EXPECT_EQ(rx, expected);
}

TEST(EspidfSpiMaster, FullDuplexAcrossDmaChunksPreservesBothStreams)
{
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::vector<uint8_t> tx(2 * dma_chunk + 19);
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>(17 * i + i / dma_chunk);
    std::vector<uint8_t> rx(tx.size());

    auto result = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_TRUE(result.has_value()) << error::toString(result.error());
    EXPECT_EQ(result->tx, tx.size());
    EXPECT_EQ(result->rx, rx.size());
    EXPECT_EQ(driver.tx_lengths, (std::vector<size_t>{dma_chunk, dma_chunk, 19}));
    EXPECT_EQ(driver.transmitted, tx);
    EXPECT_EQ(driver.max_queued, 1u);
    std::vector<uint8_t> expected(dma_chunk, 0x40);
    expected.resize(2 * dma_chunk, 0x41);
    expected.resize(rx.size(), 0x42);
    EXPECT_EQ(rx, expected);
}

TEST(EspidfSpiMaster, TxChunksRespectAlignedSdkLimitWithByteRemainders)
{
    constexpr size_t max_bits  = dma_chunk * 8 - 1;
    constexpr size_t sdk_bytes = max_bits / 8;
    constexpr size_t chunk     = 1216;
    Harness harness{accessConfig(), busConfig(), 0, max_bits};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_EQ(driver.bus_max_transfer, dma_chunk);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    std::vector<uint8_t> tx;
    std::vector<size_t> expected_lengths;
    for (size_t count : {chunk, chunk + 1, sdk_bytes, sdk_bytes + 1, 2 * chunk + 19}) {
        SCOPED_TRACE(count);
        const size_t offset = tx.size();
        tx.resize(offset + count);
        for (size_t i = offset; i < tx.size(); ++i) {
            tx[i] = static_cast<uint8_t>(13 * i + 31 * (i / chunk));
        }
        for (size_t remaining = count; remaining > 0;) {
            const size_t length = std::min(remaining, chunk);
            expected_lengths.push_back(length);
            remaining -= length;
        }
        auto sent = harness.accessor.write({tx.data() + offset, count});
        ASSERT_TRUE(sent.has_value()) << "transfer err=" << error::toString(sent.error());
        EXPECT_EQ(*sent, count);
    }
    EXPECT_EQ(driver.tx_lengths, expected_lengths);
    EXPECT_EQ(driver.transmitted, tx);
}

TEST(EspidfSpiMaster, CommitFailureIsAbortedForPollingAndQueue)
{
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 8> rx{};
    for (size_t count : {4u, 8u}) {
        SCOPED_TRACE(count);
        RejectingSink sink{rx.data(), count};
        auto failed = harness.accessor.transfer(spi::TransferDesc{}, nullptr, 0, &sink, count);
        ASSERT_FALSE(failed.has_value());
        EXPECT_EQ(failed.error(), error::error_t::TIMEOUT_ERROR);
        EXPECT_EQ(sink.commit_attempt, count);
        auto status = harness.accessor.getLastTransferStatus();
        ASSERT_TRUE(status.has_value()) << "status err=" << error::toString(status.error());
        EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
        EXPECT_EQ(status->error, error::error_t::TIMEOUT_ERROR);
    }
    EXPECT_LT(callIndex(driver.call_order, "poll_data"), driver.call_order.size());
    EXPECT_EQ(driver.queue_attempts, 1u);
    auto ended = harness.accessor.endAccess();
    EXPECT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
}

TEST(EspidfSpiMaster, PollingFailureLeavesNoOutstandingTransfer)
{
    Harness harness;
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    auto& driver                = lhal_hostharness::fakeSpiMaster();
    driver.next_poll_data_error = ESP_ERR_NO_MEM;

    auto failed = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(harness.accessor.transferBusy());
    EXPECT_TRUE(driver.transmitted.empty());
    EXPECT_EQ(driver.queue_attempts, 0u);

    auto retried = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(retried.has_value()) << "retry err=" << error::toString(retried.error());
    EXPECT_EQ(retried->tx, tx.size());
}

TEST(EspidfSpiMaster, BusyPollReapsAndRefillsTwoSlotQueue)
{
    constexpr size_t chunk_size = dma_chunk;
    std::vector<uint8_t> tx(4 * chunk_size + 37);
    for (size_t i = 0; i < tx.size(); ++i) {
        tx[i] = static_cast<uint8_t>(17 * i + 29 * (i / chunk_size));
    }
    data::MemorySource source{tx.data(), tx.size()};
    Harness harness;
    auto& context = harness.accessor.context;
    auto& driver  = lhal_hostharness::fakeSpiMaster();

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    EXPECT_EQ(driver.queue_capacity, 2u);
    ASSERT_EQ(driver.queued.size(), 2u);
    EXPECT_TRUE(harness.bus.transferBusyBackend(context));
    EXPECT_EQ(driver.queued.size(), 2u);
    EXPECT_TRUE(driver.transmitted.empty());
    EXPECT_EQ(callIndex(driver.call_order, "wait_result"), driver.call_order.size());

    driver.ready = 1;
    EXPECT_TRUE(harness.bus.transferBusyBackend(context));
    EXPECT_EQ(driver.queued.size(), 2u);
    EXPECT_EQ(driver.queue_attempts, 3u);
    EXPECT_EQ(driver.transmitted.size(), chunk_size);

    auto result = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, tx.size());
    EXPECT_EQ(result->rx, 0u);
    EXPECT_EQ(driver.transmitted, tx);
    EXPECT_EQ(driver.tx_lengths,
              (std::vector<size_t>{chunk_size, chunk_size, chunk_size, chunk_size, tx.size() - 4 * chunk_size}));
    EXPECT_EQ(driver.max_queued, 2u);
    EXPECT_LT(callIndex(driver.call_order, "wait_result"), driver.call_order.size());
    EXPECT_FALSE(harness.bus.transferBusyBackend(context));
}

TEST(EspidfSpiMaster, DeferredTxSurvivesEmptyDmaQueueBetweenRefills)
{
    constexpr size_t bytes  = 320 * 240 * 2;
    constexpr size_t refill = 2 * dma_chunk;
    std::vector<uint8_t> tx(bytes);
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>(11 * i + i / dma_chunk);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    spi::TransferDesc desc{};
    desc.command           = 0x2c;
    desc.command_bytes     = 1;
    desc.address           = 0x1234;
    desc.address_bytes     = 2;
    desc.dummy_cycles      = 3;
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");

    auto started = harness.accessor.transfer(desc, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_TRUE(harness.accessor.transferBusy());
    for (size_t offset = 0; offset < tx.size();) {
        offset += std::min(refill, tx.size() - offset);
        source.available = offset;
        ASSERT_TRUE(harness.accessor.transferBusy());
        ASSERT_EQ(driver.queued.size(), 2u);
        driver.ready = driver.queued.size();
        EXPECT_EQ(harness.accessor.transferBusy(), offset != tx.size());
        EXPECT_TRUE(driver.queued.empty());
        EXPECT_EQ(driver.transmitted.size(), offset);
    }
    EXPECT_TRUE(driver.transmitted == tx);
    const auto poll_after = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    EXPECT_EQ(poll_after - poll_before, 3);
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(status->totals.tx, tx.size());
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
}

TEST(EspidfSpiMaster, ExplicitTxReturnsAcceptedUntilPolledToCompletion)
{
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    auto sent    = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(sent.has_value());
    EXPECT_EQ(sent->tx, tx.size());
    EXPECT_EQ(sent->rx, 0u);
    EXPECT_EQ(driver.queued.size(), 1u);
    EXPECT_TRUE(driver.transmitted.empty());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Accepted);
    EXPECT_EQ(status->totals.tx, tx.size());
    EXPECT_TRUE(harness.accessor.transferBusy());

    driver.ready = 1;
    EXPECT_FALSE(harness.accessor.transferBusy());
    auto completed = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(completed.has_value());
    EXPECT_EQ(completed->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(completed->totals.tx, tx.size());
    EXPECT_EQ(completed->transfer_id, status->transfer_id);
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_TRUE(harness.accessor.endAccess().has_value());
}

TEST(EspidfSpiMaster, ConsecutiveSpanTxPreservesPendingSource)
{
    constexpr size_t chunk_size = dma_chunk;
    std::vector<uint8_t> first(2 * chunk_size + 17, 0x52);
    std::fill(first.end() - 17, first.end(), 0x91);
    const std::array<uint8_t, 8> second{8, 9, 10, 11, 12, 13, 14, 15};
    Harness harness;
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    auto started = harness.accessor.transfer(spi::TransferDesc{}, {first.data(), first.size()}, {});
    ASSERT_TRUE(started.has_value());
    ASSERT_EQ(driver.queued.size(), 2u);
    auto next = harness.accessor.transfer(spi::TransferDesc{}, {second.data(), second.size()}, {});
    ASSERT_TRUE(next.has_value());
    EXPECT_EQ(driver.transmitted, first);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    first.insert(first.end(), second.begin(), second.end());
    EXPECT_EQ(driver.transmitted, first);
}

TEST(EspidfSpiMaster, SugarWriteInsideExplicitAccessSurvivesStackReuse)
{
    constexpr size_t chunk_size = dma_chunk;
    std::vector<uint8_t> tx(2 * chunk_size + 64, 0x52);
    std::fill(tx.end() - 64, tx.end(), 0x91);
    Harness harness;
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    auto written       = harness.accessor.write({tx.data(), tx.size()});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(*written, tx.size());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Accepted);
    ASSERT_EQ(driver.queued.size(), 2u);

    // DMA still borrows the Source for the tail after write() returns.
    overwriteCallStack();
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_TRUE(driver.transmitted == tx);
}

TEST(EspidfSpiMaster, CommonLengthTxMatchesExplicitLengths)
{
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    constexpr size_t requested = 16;
    for (bool common_length : {false, true}) {
        SCOPED_TRACE(common_length);
        data::MemorySource source{tx.data(), tx.size()};
        Harness harness;
        auto& driver = lhal_hostharness::fakeSpiMaster();
        const spi::TransferDesc desc{};
        auto sent = common_length ? harness.accessor.transfer(desc, &source, nullptr, requested)
                                  : harness.accessor.transfer(desc, &source, requested, nullptr, 0);
        ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
        EXPECT_EQ(sent->tx, requested);
        EXPECT_EQ(sent->rx, 0u);
        auto accepted = harness.accessor.getLastTransferStatus();
        ASSERT_TRUE(accepted.has_value()) << error::toString(accepted.error());
        EXPECT_EQ(accepted->completion, bus::CompletionLevel::Accepted);

        driver.ready = 1;
        EXPECT_FALSE(harness.accessor.transferBusy());
        auto completed = harness.accessor.getLastTransferStatus();
        ASSERT_TRUE(completed.has_value()) << error::toString(completed.error());
        EXPECT_EQ(completed->completion, bus::CompletionLevel::Complete);
        EXPECT_EQ(completed->totals.tx, tx.size());
        EXPECT_EQ(completed->totals.rx, 0u);
        EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    }
}

TEST(EspidfSpiMaster, CommonLengthRxMatchesExplicitLengthsWithoutMosi)
{
    for (bool common_length : {false, true}) {
        SCOPED_TRACE(common_length);
        std::array<uint8_t, 8> rx{};
        data::MemorySink sink{rx.data(), rx.size()};
        Harness harness{accessConfig(), busConfig().setPinMosi(-1)};
        const spi::TransferDesc desc{};
        auto read = common_length ? harness.accessor.transfer(desc, nullptr, &sink, rx.size())
                                  : harness.accessor.transfer(desc, nullptr, 0, &sink, rx.size());
        ASSERT_TRUE(read.has_value()) << error::toString(read.error());
        EXPECT_EQ(read->tx, 0u);
        EXPECT_EQ(read->rx, rx.size());
        auto completed = harness.accessor.getLastTransferStatus();
        ASSERT_TRUE(completed.has_value()) << error::toString(completed.error());
        EXPECT_EQ(completed->completion, bus::CompletionLevel::Complete);
        EXPECT_EQ(completed->totals.tx, 0u);
        EXPECT_EQ(completed->totals.rx, rx.size());
        EXPECT_TRUE(std::all_of(rx.begin(), rx.end(), [](uint8_t byte) { return byte == 0x40; }));
    }
}

TEST(EspidfSpiMaster, OneShotReadReturnsDataWhenCsReleaseFails)
{
    Harness harness;
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    const uint8_t expected = lhal_hostharness::fakeSpiMaster().next_rx_byte;
    std::array<uint8_t, 4> rx{};
    lhal_hostharness::gpioFailLevelPin = 4;
    lhal_hostharness::gpioFailLevel    = 1;
    auto read                           = harness.accessor.read({rx.data(), rx.size()});
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    auto closed                         = harness.bus.close();

    ASSERT_TRUE(read.has_value()) << error::toString(read.error());
    EXPECT_EQ(*read, rx.size());
    EXPECT_TRUE(std::all_of(rx.begin(), rx.end(), [expected](uint8_t byte) { return byte == expected; }));
    EXPECT_FALSE(harness.accessor.inAccess());
    EXPECT_TRUE(closed.has_value()) << error::toString(m5hal_test_support::resultError(closed));
}

TEST(EspidfSpiMaster, OneShotTxReturnsCompletionError)
{
    const std::array<uint8_t, 8> tx{};
    Harness harness;
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    auto& driver             = lhal_hostharness::fakeSpiMaster();
    driver.next_result_error = ESP_ERR_INVALID_STATE;
    auto sent                = harness.accessor.write({tx.data(), tx.size()});
    ASSERT_FALSE(sent.has_value());
    EXPECT_EQ(sent.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_FALSE(harness.accessor.inAccess());
}

TEST(EspidfSpiMaster, OneShotTxReturnsActualSourceCount)
{
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    data::MemorySource source{tx.data(), tx.size()};
    Harness harness;
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    auto sent = harness.accessor.write(source, 16);
    ASSERT_TRUE(sent.has_value());
    EXPECT_EQ(*sent, tx.size());
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_FALSE(harness.accessor.inAccess());
}

TEST(EspidfSpiMaster, QueueFailureDrainsAcceptedTransactionsAndAllowsRetry)
{
    std::vector<uint8_t> tx(dma_chunk + 8, 0x52);
    Harness harness;
    auto& driver              = lhal_hostharness::fakeSpiMaster();
    driver.fail_queue_attempt = 2;
    auto started              = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(started.has_value());
    EXPECT_EQ(started->tx, tx.size());
    driver.ready = 1;
    EXPECT_FALSE(harness.accessor.transferBusy());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
    EXPECT_EQ(status->error, error::error_t::OUT_OF_RESOURCE);

    auto failed = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 8}, {});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.tx_lengths, (std::vector<size_t>{dma_chunk}));

    auto retried = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 8}, {});
    ASSERT_TRUE(retried.has_value()) << "retry err=" << error::toString(retried.error());
    EXPECT_EQ(retried->tx, 8u);
    EXPECT_TRUE(harness.accessor.endAccess().has_value());
}

TEST(EspidfSpiMaster, FailedReapEndsBusyAndRetainsDescriptorForCleanup)
{
    const std::array<uint8_t, 8> tx{};
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    auto sent    = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    ASSERT_EQ(driver.queued.size(), 1u);

    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.transferBusy());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
    EXPECT_EQ(status->error, error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(driver.queued.size(), 1u);

    driver.result_error_without_descriptor = ESP_OK;
    const auto driver_calls                = driver.call_order.size();
    EXPECT_FALSE(harness.accessor.transferBusy());
    EXPECT_EQ(driver.call_order.size(), driver_calls);
    auto confirmed = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(confirmed.has_value()) << error::toString(confirmed.error());
    EXPECT_EQ(confirmed->completion, bus::CompletionLevel::Aborted);
    EXPECT_EQ(confirmed->transfer_id, status->transfer_id);
    EXPECT_EQ(confirmed->error, status->error);
    auto ended = harness.accessor.endAccess();
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(harness.accessor.inAccess());
    EXPECT_TRUE(driver.queued.empty());

    auto reopened = harness.accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    auto closed = harness.accessor.endAccess();
    EXPECT_TRUE(closed.has_value()) << error::toString(m5hal_test_support::resultError(closed));
}

TEST(EspidfSpiMaster, FirstQueueRejectionIsAbortedAfterAnyMetaPhase)
{
    std::array<spi::TransferDesc, 4> descs{};
    descs[1].command_bytes = 1;
    descs[1].command       = 0x2c;
    descs[2].address_bytes = 1;
    descs[2].address       = 0x81;
    descs[3].dummy_cycles  = 4;

    for (size_t i = 0; i < descs.size(); ++i) {
        SCOPED_TRACE(i);
        Harness harness;
        auto& driver              = lhal_hostharness::fakeSpiMaster();
        driver.fail_queue_attempt = 1;
        const auto poll_before    = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
        const std::array<uint8_t, 8> tx{};

        auto failed = harness.accessor.transfer(descs[i], {tx.data(), tx.size()}, {});
        ASSERT_FALSE(failed.has_value());
        EXPECT_EQ(failed.error(), error::error_t::OUT_OF_RESOURCE);
        EXPECT_EQ(driver.queue_attempts, 1u);
        EXPECT_TRUE(driver.queued.empty());
        const auto poll_after = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
        EXPECT_EQ(poll_after - poll_before, i == 0 ? 0 : 1);

        auto status = harness.accessor.getLastTransferStatus();
        ASSERT_TRUE(status.has_value()) << "status err=" << error::toString(status.error());
        EXPECT_EQ(status->completion, i == 0 ? bus::CompletionLevel::None : bus::CompletionLevel::Aborted);
        EXPECT_EQ(status->error, error::error_t::OUT_OF_RESOURCE);
        auto ended = harness.accessor.endAccess();
        EXPECT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    }
}

TEST(EspidfSpiMaster, DataPinFailureAfterCommandIsAborted)
{
    auto access    = accessConfig();
    access.pin_dc  = 5;
    access.dc_mode = spi::DcMode::Pin;
    Harness harness{access};
    const auto& driver     = lhal_hostharness::fakeSpiMaster();
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x2c;
    desc.data_dc_level = 0;
    const std::array<uint8_t, 8> tx{};

    lhal_hostharness::gpioFailLevelPin = 5;
    lhal_hostharness::gpioFailLevel    = 0;
    auto failed                         = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;

    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(driver.queue_attempts, 0u);
    EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before + 1);
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << "status err=" << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
}

TEST(EspidfSpiMaster, ResultFailureReclaimsDescriptorAndIsReportedOnce)
{
    const std::array<uint8_t, 8> first{0, 1, 2, 3, 4, 5, 6, 7};
    const std::array<uint8_t, 8> second{8, 9, 10, 11, 12, 13, 14, 15};
    std::array<uint8_t, 8> rx{};
    Harness harness;
    auto& driver             = lhal_hostharness::fakeSpiMaster();
    driver.next_result_error = ESP_ERR_INVALID_STATE;
    auto failed = harness.accessor.transfer(spi::TransferDesc{}, {first.data(), first.size()}, {rx.data(), rx.size()});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(rx, (std::array<uint8_t, 8>{}));

    auto retried = harness.accessor.transfer(spi::TransferDesc{}, {second.data(), second.size()}, {});
    ASSERT_TRUE(retried.has_value()) << "retry err=" << error::toString(retried.error());
    EXPECT_EQ(retried->tx, second.size());
    driver.ready = 1;
    EXPECT_FALSE(harness.accessor.transferBusy());
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}));

    driver.next_result_error = ESP_ERR_INVALID_STATE;
    auto sent                = harness.accessor.transfer(spi::TransferDesc{}, {first.data(), first.size()}, {});
    ASSERT_TRUE(sent.has_value());
    auto ended = harness.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_FALSE(harness.accessor.inAccess());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
    EXPECT_EQ(status->error, error::error_t::INVALID_ARGUMENT);
}

TEST(EspidfSpiMaster, RemovalSynchronizesDevicesThatUsedInterrupts)
{
    for (size_t count : {4u, 8u}) {
        SCOPED_TRACE(count);
        Harness harness;
        const std::array<uint8_t, 8> tx{};
        auto sent = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), count}, {});
        ASSERT_TRUE(sent.has_value()) << "transfer err=" << error::toString(sent.error());
        auto ended = harness.accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
        auto closed = harness.bus.close();
        ASSERT_TRUE(closed.has_value()) << "close err=" << error::toString(closed.error());

        const auto& calls  = lhal_hostharness::fakeSpiMaster().call_order;
        const auto removed = callIndex(calls, "spi_bus_remove_device");
        ASSERT_LT(removed, calls.size());
        if (count == 4) {
            EXPECT_EQ(callIndex(calls, "spi_device_acquire_bus"), calls.size());
            EXPECT_EQ(callIndex(calls, "spi_device_release_bus"), calls.size());
        } else {
            const auto acquired = callIndex(calls, "spi_device_acquire_bus");
            const auto released = callIndex(calls, "spi_device_release_bus");
            EXPECT_LT(callIndex(calls, "complete"), acquired);
            EXPECT_LT(acquired, released);
            EXPECT_LT(released, removed);
        }
    }
}

TEST(EspidfSpiMaster, FailedCsReleaseIsEndingFailureAndCloseRetriesThePin)
{
    Harness harness;
    lhal_hostharness::gpioFailLevelPin = 4;
    lhal_hostharness::gpioFailLevel    = 1;
    auto ended                          = harness.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    auto rejected = harness.accessor.beginAccess(bus::WaitFor::ms(0));
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    auto failed_close = harness.bus.close();
    EXPECT_FALSE(failed_close.has_value());
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    EXPECT_TRUE(harness.bus.close().has_value());
}

TEST(EspidfSpiMaster, CloseRetryReleasesHeapOnlyAfterDriverReturnsDescriptor)
{
    Harness harness;
    auto& allocator        = *bus::defaultLocalResources().memory;
    const auto free_before = allocator.freeTempBlocks();
    const auto freed       = lhal_hostharness::heapFrees;

    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    ASSERT_EQ(driver.queued.size(), 1u);
    const auto free_held = allocator.freeTempBlocks();
    EXPECT_LT(free_held, free_before);
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    const auto ended                       = harness.accessor.endAccess();
    const auto failed_close                = harness.bus.close();
    driver.result_error_without_descriptor = ESP_OK;
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(failed_close.has_value());
    EXPECT_EQ(allocator.freeTempBlocks(), free_held);
    EXPECT_EQ(lhal_hostharness::heapFrees, freed);
    EXPECT_EQ(driver.queued.size(), 1u);
    ASSERT_TRUE(harness.bus.close().has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_EQ(allocator.freeTempBlocks(), free_before);
    EXPECT_EQ(lhal_hostharness::heapFrees, freed);
}

TEST(EspidfSpiMaster, EndingWhileDeferredSourceWaitsForRefillReportsUnderflow)
{
    std::vector<uint8_t> tx(4000, 0x33);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness;
    auto started = harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    source.available = 100;
    EXPECT_TRUE(harness.accessor.transferBusy());
    auto ended = harness.accessor.endAccess();
    EXPECT_EQ(m5hal_test_support::resultError(ended), error::error_t::BUFFER_UNDERFLOW);
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Aborted);
    EXPECT_EQ(status->error, error::error_t::BUFFER_UNDERFLOW);
    EXPECT_EQ(lhal_hostharness::fakeSpiMaster().transmitted, std::vector<uint8_t>(100, 0x33));
}

TEST(EspidfSpiMaster, FailedDeferredReapKeepsDescriptorUntilExplicitRecovery)
{
    std::vector<uint8_t> tx(dma_chunk + 3, 0x33);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness;
    auto started = harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << error::toString(started.error());
    source.available = dma_chunk;
    const auto busy  = spi::detail::DeferredTx::poll(harness.accessor);
    ASSERT_TRUE(busy.has_value()) << error::toString(busy.error());
    EXPECT_FALSE(*busy);
    auto& driver = lhal_hostharness::fakeSpiMaster();
    ASSERT_EQ(driver.queued.size(), 1u);
    const auto* descriptor                 = driver.queued.front();
    auto& allocator                        = *bus::defaultLocalResources().memory;
    const auto free_held                   = allocator.freeTempBlocks();
    const auto frees_before                = lhal_hostharness::heapFrees;
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    const auto failed                      = spi::detail::DeferredTx::poll(harness.accessor);
    EXPECT_EQ(m5hal_test_support::resultError(failed), error::error_t::INVALID_ARGUMENT);
    const auto ended = spi::detail::DeferredTx::finishStuck(harness.accessor, error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    EXPECT_EQ(ended.endingError(), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(harness.accessor.inAccess());
    const auto failed_recovery = spi::detail::DeferredTx::recover(harness.accessor);
    EXPECT_EQ(failed_recovery.ending(), bus::EndState::Stuck);
    EXPECT_EQ(failed_recovery.endingError(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(callIndex(driver.call_order, "wait_result"), driver.call_order.size());
    EXPECT_EQ(allocator.freeTempBlocks(), free_held);
    EXPECT_EQ(lhal_hostharness::heapFrees, frees_before);
    EXPECT_EQ(driver.queued.size(), 1u);
    if (!driver.queued.empty()) EXPECT_EQ(driver.queued.front(), descriptor);

    driver.result_error_without_descriptor = ESP_OK;
    driver.ready                           = 1;
    const auto recovered                   = spi::detail::DeferredTx::recover(harness.accessor);
    EXPECT_EQ(recovered.ending(), bus::EndState::Released);
    EXPECT_TRUE(driver.queued.empty());
    const auto closed = harness.bus.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_GT(allocator.freeTempBlocks(), free_held);
    EXPECT_EQ(lhal_hostharness::heapFrees, frees_before);
}

namespace {

namespace frame = lhal::v2::frame;

// Lets DMA read host memory in place for the scope, so TX-only transfers
// from a receive queue take the zero-copy path.
struct DmaCapableScope {
    DmaCapableScope()
    {
        lhal_hostharness::dmaCapableMemory = true;
    }
    ~DmaCapableScope()
    {
        lhal_hostharness::dmaCapableMemory = false;
    }
};

// A receive queue filled the way the remote mux fills it.
struct ReceiveRuns {
    static constexpr uint8_t kStream = 1;

    explicit ReceiveRuns(memory::Allocator& alloc) : decoder{alloc}
    {
        blocks = static_cast<data::BlockSource*>(decoder.createBlockStream(kStream));
    }

    bool push(const std::vector<uint8_t>& bytes)
    {
        for (size_t offset = 0; offset < bytes.size(); offset += frame::kMaxDataPayload) {
            const size_t len = std::min(bytes.size() - offset, frame::kMaxDataPayload);
            uint8_t wire[frame::kMaxFrameSize];
            auto encoded = frame::encodeData({wire, sizeof(wire)}, kStream, {bytes.data() + offset, len});
            if (!encoded.has_value()) return false;
            data::MemorySource input{wire, encoded.value()};
            auto pumped = decoder.pump(input);
            if (!pumped.has_value() || pumped.value() != 1u) return false;
        }
        return true;
    }

    data::MuxFrameDecoder decoder;
    data::BlockSource* blocks = nullptr;
};

std::vector<uint8_t> patternBytes(size_t size, uint8_t salt)
{
    std::vector<uint8_t> bytes(size);
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(7 * i + salt + i / 251);
    }
    return bytes;
}

}  // namespace

TEST(EspidfSpiMaster, ZeroCopyTxQueuesReceiveRunsInWireOrder)
{
    DmaCapableScope dma;
    // An SDK limit below the run size splits the first run across both slots.
    Harness harness{accessConfig(), busConfig(), 0, 640u * 8u};
    auto& context          = harness.accessor.context;
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    auto& alloc            = *bus::defaultLocalResources().memory;
    const auto free_before = alloc.freeTempBlocks();

    // Odd total: a 1260-byte run, then a 253-byte run.
    const auto bytes = patternBytes(6 * frame::kMaxDataPayload + 1, 3);
    ReceiveRuns rx{alloc};
    ASSERT_NE(rx.blocks, nullptr);
    ASSERT_TRUE(rx.push(bytes));
    ASSERT_EQ(rx.blocks->blockCount(), 2u);
    auto front = rx.blocks->peek(1);
    ASSERT_TRUE(front.has_value());
    const auto* run        = front->data;
    const auto free_queued = alloc.freeTempBlocks();

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, rx.blocks, bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 2u);
    EXPECT_EQ(driver.queued[0]->tx_buffer, run);
    EXPECT_EQ(driver.queued[1]->tx_buffer, run + 640);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(driver.queued[1]->tx_buffer) % 64, 0u);
    // The run is sent in place: no bounce is borrowed.
    EXPECT_EQ(alloc.freeTempBlocks(), free_queued);

    auto result = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, bytes.size());
    EXPECT_EQ(driver.transmitted, bytes);
    EXPECT_EQ(driver.tx_lengths, (std::vector<size_t>{640, 620, 253}));
    EXPECT_EQ(rx.blocks->blockCount(), 0u);
    EXPECT_EQ(alloc.freeTempBlocks(), free_before);
}

TEST(EspidfSpiMaster, ZeroCopyQueueFailureLeavesTheRunUnconsumed)
{
    DmaCapableScope dma;
    Harness harness;
    auto& context    = harness.accessor.context;
    auto& driver     = lhal_hostharness::fakeSpiMaster();
    auto& alloc      = *bus::defaultLocalResources().memory;
    const auto bytes = patternBytes(300, 9);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));

    driver.fail_queue_attempt = 1;
    auto failed = harness.bus.transferBackend(context, spi::TransferDesc{}, rx.blocks, bytes.size(), nullptr, 0);
    EXPECT_FALSE(failed.has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(rx.blocks->totalBuffered(), bytes.size());
    auto peeked = rx.blocks->peek(bytes.size());
    ASSERT_TRUE(peeked.has_value());
    ASSERT_EQ(peeked->size, bytes.size());
    EXPECT_TRUE(std::equal(bytes.begin(), bytes.end(), peeked->data));

    auto retried = harness.bus.transferBackend(context, spi::TransferDesc{}, rx.blocks, bytes.size(), nullptr, 0);
    ASSERT_TRUE(retried.has_value()) << "retry err=" << error::toString(retried.error());
    auto result = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(driver.transmitted, bytes);
}

TEST(EspidfSpiMaster, DiscardedReceiveQueueKeepsLentRunsUntilReaped)
{
    DmaCapableScope dma;
    Harness harness;
    auto& context          = harness.accessor.context;
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    auto& alloc            = *bus::defaultLocalResources().memory;
    const auto free_before = alloc.freeTempBlocks();
    const auto bytes       = patternBytes(6 * frame::kMaxDataPayload, 5);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, rx.blocks, bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 2u);

    // A timeout cancels the stream while both runs are with the driver.
    rx.decoder.discardBlockStream(ReceiveRuns::kStream);
    // Anyone may take the free pool blocks now. Lent runs must not be among them.
    std::vector<void*> scribbled;
    lhal_hostharness::denyDmaHeapAlloc = true;
    while (true) {
        void* p = alloc.allocate(memory::Allocator::tempBlockSize(), memory::usage_t::Temp);
        if (p == nullptr) break;
        std::memset(p, 0xee, memory::Allocator::tempBlockSize());
        scribbled.push_back(p);
    }
    lhal_hostharness::denyDmaHeapAlloc = false;

    auto result = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(driver.transmitted, bytes);
    EXPECT_EQ(rx.blocks->blockCount(), 0u);
    for (void* p : scribbled) alloc.deallocate(p);
    rx.decoder.destroyStream(ReceiveRuns::kStream);
    EXPECT_EQ(alloc.freeTempBlocks(), free_before);
}

TEST(EspidfSpiMaster, FailedReapDetachesLeasesBeforeTheSourceIsDestroyed)
{
    DmaCapableScope dma;
    // Both queued leases come from the first run; the second run is unlent.
    Harness harness{accessConfig(), busConfig(), 0, 640u * 8u};
    auto& context    = harness.accessor.context;
    auto& driver     = lhal_hostharness::fakeSpiMaster();
    auto& alloc      = *bus::defaultLocalResources().memory;
    const auto bytes = patternBytes(6 * frame::kMaxDataPayload, 11);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));
    const auto used_before = alloc.usedBlocks();
    auto source = std::make_unique<lhal::v2::remote::detail::StreamReceiveSource>(*rx.blocks, bytes.size());

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, source.get(), bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 2u);

    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    auto failed                            = harness.bus.waitTransferBackend(context);
    EXPECT_FALSE(failed.has_value());
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    // The owner gives up on the stream: ASan reports any later call into it.
    source.reset();
    rx.decoder.destroyStream(ReceiveRuns::kStream);
    // The unlent run is freed with the queue; the lent one stays with the bus.
    EXPECT_EQ(alloc.usedBlocks(), used_before - 1u);
    EXPECT_EQ(driver.queued.size(), 2u);

    driver.result_error_without_descriptor = ESP_OK;
    ASSERT_TRUE(harness.bus.close().has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted, std::vector<uint8_t>(bytes.begin(), bytes.begin() + 1260));
    EXPECT_EQ(alloc.usedBlocks(), used_before - data::BlockSource::kMaxRunBlocks - 1u);
}

TEST(EspidfSpiMaster, PlainBlockSourceEndsNaturallyAfterItsLeases)
{
    DmaCapableScope dma;
    Harness harness;
    auto& context    = harness.accessor.context;
    auto& driver     = lhal_hostharness::fakeSpiMaster();
    auto& alloc      = *bus::defaultLocalResources().memory;
    const auto bytes = patternBytes(300, 13);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));

    // The declared length exceeds the queue. While the only run is on loan
    // the queue is not at its end, and that must not read as a stall.
    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, rx.blocks, 2 * bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 1u);
    auto result = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, bytes.size());
    EXPECT_EQ(driver.transmitted, bytes);
}

TEST(EspidfSpiMaster, HalfDuplexReceiveAfterEarlyTxEndGetsItsBuffer)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi), busConfig().setPinMiso(-1)};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    data::MemorySource source{tx.data(), tx.size()};
    std::array<uint8_t, 64> rx{};
    data::MemorySink sink{rx.data(), rx.size()};

    // The Source ends before the declared TX length, so the RX phase starts
    // while TX is still owed.
    auto result = harness.accessor.transfer(spi::TransferDesc{}, &source, 2 * tx.size(), &sink, rx.size());
    ASSERT_TRUE(result.has_value()) << "transfer err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, tx.size());
    EXPECT_EQ(result->rx, rx.size());
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{{32, 0}, {0, 512}}));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    EXPECT_TRUE(std::all_of(rx.begin(), rx.end(), [](uint8_t v) { return v == 0x40; }));
}

TEST(EspidfSpiMaster, SharedMosiUsesThreeWireOnABusThatWiresMiso)
{
    // MISO is wired (busConfig), yet the device answers on MOSI: the 3-wire
    // flag follows the accessor's data path, not the bus wiring.
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi)};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 4> rx{};

    auto read = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(read.has_value()) << "transfer err=" << error::toString(read.error());
    EXPECT_EQ(read->rx, rx.size());
    EXPECT_NE(driver.device_flags & SPI_DEVICE_3WIRE, 0u);
    EXPECT_NE(driver.device_flags & SPI_DEVICE_HALFDUPLEX, 0u);

    // A full-duplex device on the same bus gets its own device without the
    // flag: the device cache keys on the data path.
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    ASSERT_TRUE(harness.accessor.setConfig(accessConfig()).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000)).has_value());
    auto full = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(full.has_value()) << "transfer err=" << error::toString(full.error());
    EXPECT_EQ(driver.device_flags & SPI_DEVICE_3WIRE, 0u);
    EXPECT_EQ(driver.device_flags & SPI_DEVICE_HALFDUPLEX, 0u);
}

TEST(EspidfSpiMaster, MosiSharedRxIsAdvertisedWheneverMosiIsWired)
{
    // HalfDuplexSharedMosi is a per-device choice, so wiring MISO does not
    // withdraw the feature; only a missing MOSI does.
    {
        Harness harness{};
        auto caps = harness.bus.capabilities();
        EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::FullDuplex));
        EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::MosiSharedRx));
    }
    {
        Harness harness{accessConfig(), busConfig().setPinMiso(-1)};
        auto caps = harness.bus.capabilities();
        EXPECT_FALSE(caps.supports(::lhal::v2::bus::BusFeature::FullDuplex));
        EXPECT_TRUE(caps.supports(::lhal::v2::bus::BusFeature::MosiSharedRx));
    }
    {
        Harness harness{accessConfig(), busConfig().setPinMosi(-1)};
        auto caps = harness.bus.capabilities();
        EXPECT_FALSE(caps.supports(::lhal::v2::bus::BusFeature::MosiSharedRx));
    }
}

TEST(EspidfSpiMaster, PlainHalfDuplexDoesNotFallBackToMosiWithoutMiso)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplex), busConfig().setPinMiso(-1)};
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    std::array<uint8_t, 4> rx{};
    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x0a;

    auto read = harness.accessor.transfer(desc, {}, {rx.data(), rx.size()});
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::UNSUPPORTED);
    // Rejected before the command phase reached the wire.
    EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before);
    EXPECT_EQ(driver.queue_attempts, 0u);
    EXPECT_EQ(driver.device_flags & SPI_DEVICE_3WIRE, 0u);
}

TEST(EspidfSpiMaster, SharedMosiWithoutMosiIsUnsupportedBeforeTheWire)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi), busConfig().setPinMosi(-1)};
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    std::array<uint8_t, 4> rx{};

    auto read = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before);
    EXPECT_EQ(driver.queue_attempts, 0u);
}

TEST(EspidfSpiMaster, DcModeNoneLeavesTheBusDcPinAlone)
{
    // The fake fails a low write on pin 6, so any D/C drive shows as an error.
    constexpr int kBusDc = 6;
    auto bus_config      = busConfig();
    bus_config.pin_dc    = kBusDc;
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    spi::TransferDesc desc{};
    desc.command_bytes    = 1;
    desc.command          = 0x2c;
    desc.command_dc_level = 0;
    desc.data_dc_level    = 1;

    {
        Harness harness{accessConfig(), bus_config};
        lhal_hostharness::gpioFailLevelPin = kBusDc;
        lhal_hostharness::gpioFailLevel    = 0;
        auto sent                           = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
        lhal_hostharness::gpioFailLevelPin = -1;
        lhal_hostharness::gpioFailLevel    = -1;
        ASSERT_TRUE(sent.has_value()) << "transfer err=" << error::toString(sent.error());
        EXPECT_EQ(sent->tx, tx.size());
    }
    {
        // Control: the same transfer under DcMode::Pin does drive the bus pin.
        Harness harness{accessConfig().setDcMode(spi::DcMode::Pin), bus_config};
        lhal_hostharness::gpioFailLevelPin = kBusDc;
        lhal_hostharness::gpioFailLevel    = 0;
        auto sent                           = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
        lhal_hostharness::gpioFailLevelPin = -1;
        lhal_hostharness::gpioFailLevel    = -1;
        EXPECT_FALSE(sent.has_value());
    }
}

TEST(EspidfSpiMaster, DcModePinWithoutAnyDcPinIsUnsupportedBeforeTheWire)
{
    Harness harness{accessConfig().setDcMode(spi::DcMode::Pin)};
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x2c;

    auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
    ASSERT_FALSE(sent.has_value());
    EXPECT_EQ(sent.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before);
    EXPECT_EQ(driver.queue_attempts, 0u);
}

TEST(EspidfSpiMaster, UnimplementedShapesAreUnsupportedBeforeTheWire)
{
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    spi::TransferDesc quad_data{};
    quad_data.command_bytes = 1;
    quad_data.command       = 0x32;
    quad_data.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
    spi::TransferDesc single{};
    single.command_bytes = 1;
    single.command       = 0x2c;

    struct Case {
        spi::MasterAccessConfig access;
        spi::TransferDesc desc;
    };
    const Case cases[] = {
        {accessConfig().setDataPath(spi::DataPath::HalfDuplex), quad_data},
        {accessConfig()
             .setDataPath(spi::DataPath::HalfDuplex)
             .setLineWidths(spi::LaneWidth::Quad, spi::LaneWidth::Quad, spi::LaneWidth::Quad),
         single},
        {accessConfig().setupWithDcBit(), single},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        SCOPED_TRACE(i);
        Harness harness{cases[i].access};
        auto& driver           = lhal_hostharness::fakeSpiMaster();
        const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
        auto sent              = harness.accessor.transfer(cases[i].desc, {tx.data(), tx.size()}, {});
        ASSERT_FALSE(sent.has_value());
        EXPECT_EQ(sent.error(), error::error_t::UNSUPPORTED);
        EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before);
        EXPECT_EQ(driver.queue_attempts, 0u);
    }
}

TEST(EspidfSpiMaster, DummyCyclesUseTheDriverDummyPhase)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi)};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 3> rx{};
    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x2e;
    desc.dummy_cycles  = 8;

    auto read = harness.accessor.transfer(desc, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(read.has_value()) << "transfer err=" << error::toString(read.error());
    EXPECT_EQ(read->rx, rx.size());
    EXPECT_EQ(driver.variable_dummy_bits, (std::vector<uint8_t>{8}));
    // The dummy phase is not a data phase: only the RX data shows up there.
    EXPECT_EQ(driver.data_lengths, (std::vector<std::pair<size_t, size_t>>{{0, 24}}));
}

TEST(EspidfSpiMaster, BeginOperationConfiguresCsAndAccessorDcViaGpioConfig)
{
    lhal_hostharness::gpioConfiguredMask = 0;
    {
        auto cfg = accessConfig().setPinCs(5).setupWithPinDc(15);
        Harness harness{cfg, busConfig().setPinDc(-1)};
        EXPECT_NE(lhal_hostharness::gpioConfiguredMask & (1ULL << 5), 0u);
        EXPECT_NE(lhal_hostharness::gpioConfiguredMask & (1ULL << 15), 0u);
    }
    lhal_hostharness::gpioConfiguredMask = 0;
    {
        auto cfg = accessConfig().setPinCs(5).setPinDc(15).setDcMode(spi::DcMode::None);
        Harness harness{cfg, busConfig().setPinDc(-1)};
        EXPECT_NE(lhal_hostharness::gpioConfiguredMask & (1ULL << 5), 0u);
        EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & (1ULL << 15), 0u);
    }
}

TEST(EspidfSpiMaster, SecondBounceWaitsForTheQueuedChunkWithoutBlocking)
{
    Harness harness;
    auto& context = harness.accessor.context;
    auto& driver  = lhal_hostharness::fakeSpiMaster();
    auto& alloc   = *bus::defaultLocalResources().memory;
    const auto tx = patternBytes(2 * dma_chunk, 17);
    data::MemorySource source{tx.data(), tx.size()};

    // Leave room for exactly one chunk's bounce.
    const size_t chunk_blocks = dma_chunk / memory::Allocator::tempBlockSize();
    memory::TempBuffer reserved{alloc, (alloc.freeTempBlocks() - chunk_blocks) * memory::Allocator::tempBlockSize()};
    ASSERT_TRUE(alloc.isTempPoolAllocation(reserved.data()));
    ASSERT_EQ(alloc.freeTempBlocks(), chunk_blocks);
    lhal_hostharness::denyDmaHeapAlloc = true;

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    EXPECT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    EXPECT_EQ(driver.queued.size(), 1u);
    EXPECT_TRUE(harness.bus.transferBusyBackend(context));
    EXPECT_EQ(driver.queued.size(), 1u);

    driver.ready = 1;
    EXPECT_TRUE(harness.bus.transferBusyBackend(context));
    EXPECT_EQ(driver.queued.size(), 1u);
    EXPECT_EQ(driver.transmitted.size(), dma_chunk);
    // Progress polls never blocked on the driver.
    EXPECT_EQ(callIndex(driver.call_order, "wait_result"), driver.call_order.size());

    auto result                         = harness.bus.waitTransferBackend(context);
    lhal_hostharness::denyDmaHeapAlloc = false;
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(result->tx, tx.size());
    EXPECT_EQ(driver.transmitted, tx);
}

TEST(EspidfSpiMaster, WaitingForInputBorrowsNoBounce)
{
    const auto tx = patternBytes(3 * dma_chunk, 19);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness;
    auto& context          = harness.accessor.context;
    auto& alloc            = *bus::defaultLocalResources().memory;
    const auto free_before = alloc.freeTempBlocks();
    const auto heap_before = lhal_hostharness::alignedHeapAllocations;

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, &source, tx.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    for (int i = 0; i < 3; ++i) {
        EXPECT_TRUE(harness.bus.transferBusyBackend(context));
        EXPECT_EQ(alloc.freeTempBlocks(), free_before);
    }
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, heap_before);
    EXPECT_TRUE(lhal_hostharness::fakeSpiMaster().queued.empty());

    source.available = tx.size();
    auto result      = harness.bus.waitTransferBackend(context);
    ASSERT_TRUE(result.has_value()) << "wait err=" << error::toString(result.error());
    EXPECT_EQ(lhal_hostharness::fakeSpiMaster().transmitted, tx);
}

TEST(RuntimeTaskIdentity, NullSkipsSelfLockAndCloseChecks)
{
    struct UnknownIdentity {
        UnknownIdentity()
        {
            lhal_hostharness::forceNullTaskIdentity = true;
        }
        ~UnknownIdentity()
        {
            lhal_hostharness::forceNullTaskIdentity = false;
        }
    } unknown;
    EXPECT_EQ(::lhal::v2::runtime::currentTaskId(), nullptr);
    Harness harness;
    EXPECT_TRUE(harness.accessor.inAccess());
    if (harness.accessor.inAccess()) {
        spi::MasterAccessor contender{harness.bus, accessConfig()};
        auto busy = contender.beginAccess(bus::WaitFor::ms(0));
        EXPECT_FALSE(busy.has_value());
        if (!busy.has_value()) EXPECT_EQ(busy.error(), error::error_t::TIMEOUT_ERROR);
        auto ended = harness.accessor.endAccess();
        EXPECT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultOperation(ended))
                                       << " ending_error=" << error::toString(m5hal_test_support::resultError(ended));
    }
    auto closed = harness.bus.close();
    EXPECT_TRUE(closed.has_value()) << error::toString(closed.error());
}

namespace {

// A bus destroyed while the driver keeps its descriptors leaves their
// memory to the driver for good. Allocations made in this scope are not
// leak reports.
struct IntendedLeakScope {
    IntendedLeakScope()
    {
#if defined(LHAL_TEST_LEAK_CHECKER)
        __lsan_disable();
#endif
    }
    ~IntendedLeakScope()
    {
#if defined(LHAL_TEST_LEAK_CHECKER)
        __lsan_enable();
#endif
    }
};

// Reads records of kRecord bytes; eof() ends the first record even though
// the queue holds more.
class FirstRecordSource : public data::BlockSource {
public:
    using BlockSource::BlockSource;

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t left = kRecord - _read;
        return BlockSource::peek(max_len < left ? max_len : left);
    }

    result_t<void> advance(size_t n) override
    {
        auto advanced = BlockSource::advance(n);
        if (advanced.has_value()) _read += n;
        return advanced;
    }

    bool eof() const override
    {
        return _read >= kRecord || BlockSource::eof();
    }

    bool closed() const override
    {
        return true;
    }

    static constexpr size_t kRecord = 4;

private:
    size_t _read = 0;
};

}  // namespace

TEST(EspidfSpiMaster, BusLeftWithQueuedDescriptorsKeepsItsBouncePool)
{
    IntendedLeakScope leak;
    lhal_hostharness::resetSpiMaster();
    auto& driver = lhal_hostharness::fakeSpiMaster();
    // A resource domain that the caller destroys right after the bus. The
    // SPI master reads only its allocator: with no CS pin there is no GPIO
    // to set up, and no service runs, so those handles are never used and
    // only mark the context as complete.
    alignas(std::max_align_t) static unsigned char unused_handle[64];
    auto domain        = std::make_shared<memory::Allocator>();
    auto resources     = bus::LocalResourceContext{};
    resources.gpio     = reinterpret_cast<lhal::v2::gpio::GPIOGroup*>(unused_handle);
    resources.services = reinterpret_cast<lhal::v2::service::ServiceRunner*>(unused_handle);
    resources.memory   = domain.get();
    resources.lifetime = domain;
    ASSERT_TRUE(resources.valid());
    auto access   = accessConfig();
    access.pin_cs = -1;
    std::array<uint8_t, 16> tx{};
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>(0xa0 + i);
    data::MemorySource source{tx.data(), tx.size()};
    std::array<uint8_t, 16> rx{};
    data::MemorySink sink{rx.data(), rx.size()};
    {
        ProbeBus bus;
        bus.bindLocalResources(resources);
        const auto initialized = bus.init(busConfig());
        ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());
        ProbeAccessor accessor{bus, access};
        const auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
        ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
        auto started = bus.transferBackend(accessor.context, spi::TransferDesc{}, &source, tx.size(), &sink, rx.size());
        ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
        ASSERT_EQ(driver.queued.size(), 1u);
        EXPECT_TRUE(domain->isTempPoolAllocation(driver.queued.front()->tx_buffer));
        driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        EXPECT_FALSE(bus.waitTransferBackend(accessor.context).has_value());
        (void)accessor.endAccess();
    }
    resources = {};
    domain.reset();

    // The driver still owns the descriptor and keeps using its buffers.
    // ASan reports any access to memory freed with the domain's pool.
    ASSERT_EQ(driver.queued.size(), 1u);
    auto* descriptor = driver.queued.front();
    ASSERT_NE(descriptor->tx_buffer, nullptr);
    ASSERT_NE(descriptor->rx_buffer, nullptr);
    EXPECT_TRUE(std::equal(tx.begin(), tx.end(), static_cast<const uint8_t*>(descriptor->tx_buffer)));
    std::memset(descriptor->rx_buffer, 0x5c, rx.size());
    driver.queued.clear();
}

TEST(EspidfSpiMaster, DetachedRunOutlivesTheReceiveQueueAllocator)
{
    DmaCapableScope dma;
    Harness harness;
    auto& context = harness.accessor.context;
    auto& driver  = lhal_hostharness::fakeSpiMaster();
    // The receive queue has its own allocator, destroyed before the bus
    // gets the descriptor back.
    auto alloc       = std::make_unique<memory::Allocator>();
    auto rx          = std::make_unique<ReceiveRuns>(*alloc);
    const auto bytes = patternBytes(300, 17);
    ASSERT_TRUE(rx->push(bytes));
    auto source = std::make_unique<lhal::v2::remote::detail::StreamReceiveSource>(*rx->blocks, bytes.size());

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, source.get(), bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 1u);
    const auto* sent = static_cast<const uint8_t*>(driver.queued.front()->tx_buffer);
    EXPECT_TRUE(alloc->isTempPoolAllocation(sent));

    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.bus.waitTransferBackend(context).has_value());
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    source.reset();
    rx.reset();
    alloc.reset();
    EXPECT_TRUE(std::equal(bytes.begin(), bytes.end(), sent));

    // The late reap returns the run through the detached owner.
    driver.result_error_without_descriptor = ESP_OK;
    const auto closed                      = harness.bus.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted, bytes);
}

TEST(EspidfSpiMaster, SharedRunIsReturnedOnceTheReapAndTheTailReadAreDone)
{
    // A failed transfer detaches a lease in the middle of a run while the
    // pool is full and there is no fallback heap. The queue and the bus
    // share the run; ASan reports a return before both are done, or twice.
    DmaCapableScope dma;
    Harness harness{accessConfig(), busConfig(), 0, 300u * 8u};
    auto& context = harness.accessor.context;
    auto& driver  = lhal_hostharness::fakeSpiMaster();
    const memory::FallbackOps no_heap{+[](size_t, memory::usage_t) -> void* { return nullptr; }, +[](void*) {}};
    memory::Allocator alloc{no_heap};
    const auto bytes = patternBytes(1000, 23);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));
    ASSERT_EQ(rx.blocks->blockCount(), 1u);
    std::vector<void*> held;
    while (void* block = alloc.allocate(1, memory::usage_t::Temp)) held.push_back(block);
    auto source = std::make_unique<lhal::v2::remote::detail::StreamReceiveSource>(*rx.blocks, bytes.size());

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, source.get(), bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 2u);
    const size_t lent = (driver.queued[0]->length + driver.queued[1]->length) / 8u;
    ASSERT_LT(lent, bytes.size());
    const size_t rest                      = bytes.size() - lent;
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.bus.waitTransferBackend(context).has_value());
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    source.reset();
    // The bytes no descriptor asked for stay queued in the shared run.
    EXPECT_EQ(rx.blocks->totalBuffered(), rest);
    const size_t used = alloc.usedBlocks();

    driver.result_error_without_descriptor = ESP_OK;
    const auto closed                      = harness.bus.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_EQ(driver.transmitted, std::vector<uint8_t>(bytes.begin(), bytes.begin() + lent));
    EXPECT_EQ(alloc.usedBlocks(), used);

    auto tail = rx.blocks->peek(1000);
    ASSERT_TRUE(tail.has_value()) << "err=" << error::toString(tail.error());
    ASSERT_EQ(tail->size, rest);
    EXPECT_TRUE(std::equal(bytes.begin() + lent, bytes.end(), tail->data));
    ASSERT_TRUE(rx.blocks->advance(rest).has_value());
    EXPECT_EQ(alloc.usedBlocks(), held.size());
    for (void* block : held) alloc.deallocate(block);
}

TEST(EspidfSpiMaster, DerivedBlockSourceIsSentThroughItsOwnEof)
{
    DmaCapableScope dma;
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    auto& alloc  = *bus::defaultLocalResources().memory;
    FirstRecordSource records{alloc};
    auto* run = static_cast<uint8_t*>(alloc.allocate(8, memory::usage_t::Temp));
    ASSERT_NE(run, nullptr);
    for (uint8_t i = 0; i < 8; ++i) run[i] = static_cast<uint8_t>(0x10 + i);
    ASSERT_TRUE(records.addBlock(run, 8));

    // The caller asks for more than the record. The copy path stops where
    // eof() says; sending the queue in place would put the next record on
    // the wire.
    auto result = harness.accessor.transfer(spi::TransferDesc{}, &records, 8, nullptr, 0);
    ASSERT_TRUE(result.has_value()) << "transfer err=" << error::toString(result.error());
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(m5hal_test_support::resultError(ended));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{0x10, 0x11, 0x12, 0x13}));
    for (const auto* descriptor : driver.queued) EXPECT_NE(descriptor->tx_buffer, run);
    EXPECT_EQ(records.totalBuffered(), 4u);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
