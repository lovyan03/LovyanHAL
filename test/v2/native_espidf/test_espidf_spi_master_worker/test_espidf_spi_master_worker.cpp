// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"

#include <gtest/gtest.h>
#include "support/gtest_watchdog.hpp"

#include <lhal/lhal_config.hpp>
// Select the real ESP-IDF Temp pool and fallback with the fake capability heap.
#define ESP_PLATFORM 1
#include "lhal/v2/hal/memory/allocator.hpp"
#undef ESP_PLATFORM

#include <LovyanHAL_remote.hpp>

#include "lhal/v2/hal/bus/bus.inl"
#include "lhal/v2/hal/data/mux.inl"
#include "lhal/v2/hal/data/ring.inl"
#include "lhal/v2/hal/data/stream.inl"
#include "lhal/v2/hal/frame/frame.inl"
#include "lhal/v2/hal/remote/credit_notifier.hpp"
#include "lhal/v2/hal/remote/stream_receive_source.hpp"
#include "lhal/v2/hal/spi/spi.inl"

// Keep ESP_PLATFORM local to the backend include. Defining it for the whole
// host TU would select every ESP-IDF framework header, while this harness only
// supplies the SPI master's SDK boundary. espidf_version.hpp is primed first
// so its unrelated global SDK include stays outside this peripheral harness.
#include "lhal/v2/variants/frameworks/espidf/detail/espidf_version.hpp"
#define ESP_IDF_VERSION_VAL(major, minor, patch) ((major) * 10000 + (minor) * 100 + (patch))
#define ESP_IDF_VERSION                          ESP_IDF_VERSION_VAL(5, 4, 0)
#define ESP_PLATFORM                             1
#undef LHAL_ESPIDF_SPI_HAS_MASTER
#define LHAL_ESPIDF_SPI_HAS_MASTER 1
#include "lhal/v2/hal/memory/pool.inl"
#include "lhal/v2/hal/memory/allocator.inl"
#include "lhal/v2/variants/frameworks/espidf/hal/spi/spi.inl"
#include "lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_spi_display.hpp"
#include "lhal/v2/hal/display/strip_session.hpp"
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
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <tuple>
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
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        _lend_active = true;
        return data::DataSpan{_bytes.data() + _committed, std::min<size_t>(4, max_len)};
    }

    result_t<void> commit(size_t count) override
    {
        lhal_hostharness::fakeSpiMaster().call_order.emplace_back("sink.commit");
        if (!_lend_active) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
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
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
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
                     int effective_freq_khz = 0, size_t dma_max_bits = 1u << 18,
                     ::lhal::v2::bus::Wait wait = ::lhal::v2::bus::WaitFor::ms(1000))
        : accessor{bus, access}
    {
        lhal_hostharness::resetSpiMaster();
        lhal_hostharness::gpioLevelTrace = {};
        // Start every bus from pins nobody configured: an output left over
        // from an earlier test would hide a direct write that skipped
        // gpio_config.
        lhal_hostharness::gpioConfiguredMask = 0;
        lhal_hostharness::gpioHighMask       = 0;
        auto& driver                         = lhal_hostharness::fakeSpiMaster();
        driver.effective_freq_khz            = effective_freq_khz;
        driver.dma_max_bits                  = dma_max_bits;
        auto initialized                     = bus.init(config);
        if (!initialized.has_value()) {
            ADD_FAILURE() << "init err=" << error::toString(initialized.error());
            return;
        }
        auto begun = accessor.beginAccess(wait);
        if (!begun.has_value()) {
            ADD_FAILURE() << "beginAccess err=" << error::toString(begun.error());
        }
    }

    ~Harness()
    {
        if (accessor.inAccess()) {
            (void)accessor.endAccess();
        }
        // A full record drops nothing silently: the test that armed it fails.
        EXPECT_FALSE(lhal_hostharness::gpioLevelTrace.overflowed) << "GPIO level trace overflowed";
        // The LL write checks nothing: it must only ever reach an output.
        EXPECT_FALSE(lhal_hostharness::gpioLevelTrace.direct_write_to_unconfigured_pin)
            << "direct GPIO write to a pin that is not a configured output";
        lhal_hostharness::gpioLevelTrace.disarm();
    }
};

// Samples `pin` at every send from now on (see FakeSpiMaster::level_at_send).
inline void watchLevelAtSends(int pin)
{
    auto& driver           = lhal_hostharness::fakeSpiMaster();
    driver.level_watch_pin = pin;
    driver.level_at_send.clear();
}

// Level of the watched pin at each command/address send (`meta` true) or at
// each data send, polled or queued (`meta` false), in wire order.
inline std::vector<int> watchedLevelAtSends(bool meta)
{
    std::vector<int> levels;
    for (const auto& send : lhal_hostharness::fakeSpiMaster().level_at_send) {
        if ((send.first == "meta") == meta) {
            levels.push_back(send.second);
        }
    }
    return levels;
}

// The data went out, and every data send saw the watched pin at `level`.
#define EXPECT_ALL_DATA_SENT_AT_LEVEL(level)                                     \
    do {                                                                         \
        const auto data_levels_ = watchedLevelAtSends(false);                    \
        EXPECT_FALSE(data_levels_.empty()) << "no data send was recorded";       \
        EXPECT_EQ(data_levels_, std::vector<int>(data_levels_.size(), (level))); \
    } while (0)

// One recorded level write: {pin, level, direct}. `direct` is true for the LL
// write and false for the driver call (gpio_set_level).
using PinWrite            = std::tuple<int, uint32_t, bool>;
constexpr bool kDirect    = true;
constexpr bool kViaDriver = false;

// Every level write made while `step` runs, in wire order.
template <class Step>
std::vector<PinWrite> pinWritesDuring(Step&& step)
{
    auto& trace = lhal_hostharness::gpioLevelTrace;
    trace.arm();
    step();
    trace.disarm();
    EXPECT_FALSE(trace.overflowed) << "GPIO level trace overflowed";
    std::vector<PinWrite> writes;
    for (size_t i = 0; i < trace.count; ++i) {
        writes.emplace_back(trace.writes[i].pin, trace.writes[i].level, trace.writes[i].direct);
    }
    return writes;
}

// Levels written to `pin` while `step` runs, in wire order.
template <class Step>
std::vector<uint32_t> levelsWrittenTo(int pin, Step&& step)
{
    std::vector<uint32_t> levels;
    for (const auto& write : pinWritesDuring(step)) {
        if (std::get<0>(write) == pin) {
            levels.push_back(std::get<1>(write));
        }
    }
    return levels;
}

struct TransferQueryProbe {
    explicit TransferQueryProbe(Harness& target) : harness{target}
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
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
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
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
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
                nested_error = lhal_test_support::resultError(result);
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
            finish_error = lhal_test_support::resultError(ended);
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
        if (count > available - _cursor) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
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

TEST(EspidfSpiMaster, PoolBounceReturnsAndFallbackIsReusedUntilClose)
{
    lhal_hostharness::resetSpiMaster();
    // Route fallback frees through the fake capability heap so close is observable.
    memory::Allocator allocator{
        memory::FallbackOps{[](size_t bytes, memory::usage_t) { return memory::detail::allocateEspidfTemp(bytes); },
                            [](void* p) { ::heap_caps_free(p); }}};
    ProbeBus bus;
    // Only the allocator is used with no CS pin and no service.
    alignas(std::max_align_t) static unsigned char unused_handle[64];
    auto resources     = bus::LocalResourceContext{};
    resources.gpio     = reinterpret_cast<lhal::v2::gpio::GPIOGroup*>(unused_handle);
    resources.services = reinterpret_cast<lhal::v2::service::ServiceRunner*>(unused_handle);
    resources.lifetime = std::make_shared<int>(0);
    resources.memory   = &allocator;
    ASSERT_TRUE(resources.valid());
    bus.bindLocalResources(resources);
    auto cfg   = accessConfig();
    cfg.pin_cs = -1;
    ProbeAccessor accessor{bus, cfg};
    ASSERT_TRUE(allocator.hasTempPool());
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_EQ(lhal_hostharness::heapFrees, freed);
    ASSERT_EQ(allocator.freeTempBlocks(), 1u);
    memory::TempBuffer held{allocator, memory::Allocator::tempBlockSize()};
    ASSERT_EQ(allocator.freeTempBlocks(), 0u);
    const auto warm = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(warm.has_value()) << error::toString(warm.error());
    const auto cached = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(cached.has_value()) << error::toString(cached.error());
    ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, allocations + 1);
    const auto again = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(again.has_value()) << error::toString(again.error());
    lhal_hostharness::denyDmaHeapAlloc = true;
    const std::array<uint8_t, 512> large{};
    const auto rejected                = accessor.transfer(spi::TransferDesc{}, {large.data(), large.size()}, {});
    const auto reused                  = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) {
        EXPECT_EQ(rejected.error(), error::error_t::OUT_OF_RESOURCE);
    }
    ASSERT_TRUE(reused.has_value()) << error::toString(reused.error());
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    const auto closed = bus.close();
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    EXPECT_EQ(lhal_hostharness::heapFrees, freed + 1);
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
    const auto denied                  = accessor.beginAccess(bus::WaitFor::ms(0));
    lhal_hostharness::denyDmaHeapAlloc = false;
    EXPECT_EQ(lhal_test_support::resultError(denied), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(accessor.inAccess());

    const auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    const bool resized                 = bytes.reallocate(size + 2);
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

TEST(EspidfSpiMaster, LazyPoolAdvertisesCreditOnlyAfterSuccessfulAllocation)
{
    const auto before = lhal_hostharness::alignedHeapAllocations;
    memory::Allocator allocator;
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, before);
    data::MuxFrameDecoder in{allocator};
    memory::Allocator sender;
    ASSERT_TRUE(sender.hasTempPool());
    lhal_hostharness::denyDmaHeapAlloc = true;
    EXPECT_FALSE(allocator.hasTempPool());
    EXPECT_EQ(allocator.freeTempBlocks(), 0u);
    EXPECT_EQ(allocator.largestFreeRun(), 0u);
    EXPECT_EQ(in.createBlockStream(1), nullptr);
    data::MuxFrameEncoder out{sender};
    uint8_t granted = 0xff;
    in.setFrameHandler(
        [](void* ctx, const lhal::v2::frame::View& frame) {
            if (frame.kind == lhal::v2::frame::Kind::Credit) *static_cast<uint8_t*>(ctx) = frame.b3;
        },
        &granted);
    lhal::v2::remote::detail::CreditNotifier notifier;
    notifier.pump(out, in);
    auto pumped = in.pump(out.output());
    EXPECT_TRUE(pumped.has_value()) << error::toString(pumped.error());
    if (pumped.has_value()) {
        EXPECT_EQ(*pumped, 1u);
    }
    EXPECT_EQ(granted, 0u);

    lhal_hostharness::denyDmaHeapAlloc = false;
    memory::TempBuffer bytes{allocator, 1};
    EXPECT_TRUE(allocator.isTempPoolAllocation(bytes.data()));
    EXPECT_NE(in.createBlockStream(1), nullptr);
    EXPECT_EQ(lhal_hostharness::alignedHeapAllocations, before + 2);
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
        ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
                EXPECT_TRUE(finished.has_value()) << error::toString(lhal_test_support::resultError(finished));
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
    EXPECT_EQ(driver.bus_max_transfer, 32704u);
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
    EXPECT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    EXPECT_EQ(driver.queue_capacity, 6u);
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    const uint8_t expected = lhal_hostharness::fakeSpiMaster().next_rx_byte;
    std::array<uint8_t, 4> rx{};
    lhal_hostharness::gpioFailLevelPin = 4;
    lhal_hostharness::gpioFailLevel    = 1;
    auto read                          = harness.accessor.read({rx.data(), rx.size()});
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    auto closed                        = harness.bus.close();

    ASSERT_TRUE(read.has_value()) << error::toString(read.error());
    EXPECT_EQ(*read, rx.size());
    EXPECT_TRUE(std::all_of(rx.begin(), rx.end(), [expected](uint8_t byte) { return byte == expected; }));
    EXPECT_FALSE(harness.accessor.inAccess());
    EXPECT_TRUE(closed.has_value()) << error::toString(lhal_test_support::resultError(closed));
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
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    EXPECT_FALSE(harness.accessor.inAccess());
    EXPECT_TRUE(driver.queued.empty());

    auto reopened = harness.accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(reopened.has_value()) << error::toString(reopened.error());
    auto closed = harness.accessor.endAccess();
    EXPECT_TRUE(closed.has_value()) << error::toString(lhal_test_support::resultError(closed));
}

TEST(EspidfSpiMaster, TransferAfterFailedReapCollectsTheLeftDescriptorFirst)
{
    // The join after a failed reap reports the error and leaves the
    // descriptor and the failed transfer to the backend. The next transfer
    // that reaches the backend collects them before it starts: its own
    // bytes are counted and it completes.
    const std::array<uint8_t, 8> first{0, 1, 2, 3, 4, 5, 6, 7};
    const std::array<uint8_t, 8> second{8, 9, 10, 11, 12, 13, 14, 15};
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    auto sent    = harness.accessor.transfer(spi::TransferDesc{}, {first.data(), first.size()}, {});
    ASSERT_TRUE(sent.has_value()) << error::toString(sent.error());
    ASSERT_EQ(driver.queued.size(), 1u);
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.transferBusy());
    ASSERT_EQ(driver.queued.size(), 1u);
    driver.result_error_without_descriptor = ESP_OK;

    auto reported = harness.accessor.transfer(spi::TransferDesc{}, {second.data(), second.size()}, {});
    ASSERT_FALSE(reported.has_value());
    EXPECT_EQ(reported.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(driver.queued.size(), 1u);

    auto resent = harness.accessor.transfer(spi::TransferDesc{}, {second.data(), second.size()}, {});
    ASSERT_TRUE(resent.has_value()) << error::toString(resent.error());
    driver.ready = 1;
    EXPECT_FALSE(harness.accessor.transferBusy());
    EXPECT_TRUE(driver.queued.empty());
    auto status = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value()) << error::toString(status.error());
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_EQ(status->error, error::error_t::OK);
    EXPECT_EQ(status->totals.tx, second.size());
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}));
    auto ended = harness.accessor.endAccess();
    EXPECT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
        EXPECT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    }
}

// One Access with a command + data write on a per-device D/C pin: which pin is
// written through which path, and the D/C level each phase is sent with.
void expectDcDirectAndCsThroughTheDriver(int dc)
{
    const auto access = accessConfig().setupWithPinDc(static_cast<::lhal::v2::types::gpio_number_t>(dc));
    const int cs      = access.pin_cs;
    Harness harness{access};
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    {
        // The first transfer switches a per-device D/C pin to output.
        auto sent = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 1}, {});
        ASSERT_TRUE(sent.has_value()) << "prime err=" << error::toString(sent.error());
    }
    EXPECT_NE(lhal_hostharness::gpioConfiguredMask & (1ULL << dc), 0u) << "D/C was not configured as an output";

    const auto& driver     = lhal_hostharness::fakeSpiMaster();
    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    watchLevelAtSends(dc);
    const auto writes = pinWritesDuring([&] {
        auto ended = harness.accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(ended.error());
        auto begun = harness.accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
        ASSERT_TRUE(begun.has_value()) << "begin err=" << error::toString(begun.error());
        auto sent = harness.accessor.writeCommandData(0x2a, {tx.data(), tx.size()});
        ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
        ended = harness.accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(ended.error());
    });

    // CS keeps the driver call, whose result the Access end depends on. D/C,
    // an output this bus configured, takes the LL write.
    const std::vector<PinWrite> expected{
        {cs, 1u, kViaDriver},  // end
        {cs, 0u, kViaDriver},  // begin: select
        {dc, 1u, kDirect},     // begin: D/C idle
        {dc, 0u, kDirect},     // command
        {dc, 1u, kDirect},     // after the command; the data phase adds none
        {cs, 1u, kViaDriver},  // end
    };
    EXPECT_EQ(writes, expected);
    // The order of the writes alone does not place them around the sends:
    // the command must leave with D/C low and the data with D/C high.
    EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{0}));
    EXPECT_ALL_DATA_SENT_AT_LEVEL(1);
    EXPECT_GE(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before + 1);
    EXPECT_NE(lhal_hostharness::gpioHighMask & (1ULL << dc), 0u) << "D/C does not idle high after the Access";
}

TEST(EspidfSpiMaster, ConfiguredDcIsWrittenDirectlyAndCsThroughTheDriver)
{
    expectDcDirectAndCsThroughTheDriver(5);
}

TEST(EspidfSpiMaster, ConfiguredDcAboveGpio31IsWrittenDirectly)
{
    // The configured mark and the fake LL are 64 bits wide: a pin in the
    // upper half must find its own bit, not the one 32 below.
    expectDcDirectAndCsThroughTheDriver(40);
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & (1ULL << 8), 0u);
}

TEST(EspidfSpiMaster, DriverLevelFailureDoesNotReachAConfiguredDcPin)
{
    // A level failure of the driver call used to abort the transfer after the
    // command. The D/C pin of an Access is an output this bus configured, and
    // it is written through the LL, which has no failure: the transfer runs
    // to the end and the pin sees every level of the request.
    constexpr int kDc = 5;
    auto access       = accessConfig();
    access.pin_dc     = kDc;
    access.dc_mode    = spi::DcMode::Pin;
    Harness harness{access};
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x2c;
    desc.data_dc_level = 0;
    const std::array<uint8_t, 8> tx{1, 2, 3, 4, 5, 6, 7, 8};
    {
        // beginOperationBackend() already switched the per-device D/C pin to output.
        auto sent = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 1}, {});
        ASSERT_TRUE(sent.has_value()) << "prime err=" << error::toString(sent.error());
    }

    const auto poll_before = std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit");
    watchLevelAtSends(kDc);
    lhal_hostharness::gpioFailLevelPin = kDc;
    lhal_hostharness::gpioFailLevel    = 0;
    const auto writes                  = pinWritesDuring([&] {
        auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
        ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
        EXPECT_EQ(sent->tx, tx.size());
    });
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;

    EXPECT_EQ(writes, (std::vector<PinWrite>{{kDc, 1u, kDirect}, {kDc, 0u, kDirect}}));
    // The command is the one polled send. It names no D/C level of its own,
    // so it leaves with the idle high; the data leaves with the low it asked
    // for, which is the write the injected failure used to stop.
    EXPECT_EQ(std::count(driver.call_order.begin(), driver.call_order.end(), "polling_transmit"), poll_before + 1);
    EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{1}));
    EXPECT_ALL_DATA_SENT_AT_LEVEL(0);
    auto ended = harness.accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(ended.error());
    ASSERT_GE(driver.transmitted.size(), tx.size());
    EXPECT_TRUE(std::equal(tx.begin(), tx.end(), driver.transmitted.end() - tx.size()));
}

TEST(EspidfSpiMaster, DataAfterCommandDoesNotRewriteTheDcLevelItAlreadyHolds)
{
    constexpr int kDc = 5;
    const auto access = accessConfig().setupWithPinDc(kDc);
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    using Levels = std::vector<uint32_t>;
    // The first transfer on a bus also writes the idle high of a per-device
    // D/C pin. Spend it before the record starts.
    auto prime = [&](Harness& harness) {
        auto sent = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), 1}, {});
        ASSERT_TRUE(sent.has_value()) << "prime err=" << error::toString(sent.error());
        lhal_hostharness::fakeSpiMaster().transmitted.clear();
        watchLevelAtSends(kDc);
    };

    {
        // writeCommandData: D/C goes low for the command and returns high
        // after it. The data phase asks for that same high and adds no write.
        Harness harness{access};
        prime(harness);
        const auto levels = levelsWrittenTo(kDc, [&] {
            auto sent = harness.accessor.writeCommandData(0x2a, {tx.data(), tx.size()});
            ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
            EXPECT_EQ(*sent, tx.size());
        });
        EXPECT_EQ(levels, (Levels{0, 1}));
        EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{0}));
        EXPECT_ALL_DATA_SENT_AT_LEVEL(1);
        EXPECT_EQ(lhal_hostharness::fakeSpiMaster().transmitted, (std::vector<uint8_t>{tx.begin(), tx.end()}));
    }
    {
        // A data phase at the other level is still driven.
        Harness harness{access};
        prime(harness);
        spi::TransferDesc desc{};
        desc.command_bytes    = 1;
        desc.command          = 0x2a;
        desc.command_dc_level = 0;
        desc.data_dc_level    = 0;
        const auto levels     = levelsWrittenTo(kDc, [&] {
            auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
            ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
        });
        EXPECT_EQ(levels, (Levels{0, 1, 0}));
        EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{0}));
        EXPECT_ALL_DATA_SENT_AT_LEVEL(0);
    }
    {
        // With no command phase nothing has written the high yet.
        Harness harness{access};
        prime(harness);
        spi::TransferDesc desc{};
        desc.data_dc_level = 1;
        const auto levels  = levelsWrittenTo(kDc, [&] {
            auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
            ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
        });
        EXPECT_EQ(levels, (Levels{1}));
        EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{}));
        EXPECT_ALL_DATA_SENT_AT_LEVEL(1);
    }
    {
        // An address phase drives D/C again between the command and the data:
        // every write of that path stays.
        Harness harness{access};
        prime(harness);
        spi::TransferDesc desc{};
        desc.command_bytes    = 1;
        desc.command          = 0x2a;
        desc.command_dc_level = 0;
        desc.address_bytes    = 1;
        desc.address          = 0x10;
        desc.address_dc_level = 0;
        desc.data_dc_level    = 1;
        const auto levels     = levelsWrittenTo(kDc, [&] {
            auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
            ASSERT_TRUE(sent.has_value()) << "err=" << error::toString(sent.error());
        });
        EXPECT_EQ(levels, (Levels{0, 1, 0, 1, 1}));
        EXPECT_EQ(watchedLevelAtSends(true), (std::vector<int>{0, 0}));
        EXPECT_ALL_DATA_SENT_AT_LEVEL(1);
    }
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
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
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
        ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    auto ended                         = harness.accessor.endAccess();
    EXPECT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
    auto rejected = harness.accessor.beginAccess(bus::WaitFor::ms(0));
    EXPECT_FALSE(rejected.has_value());
    if (!rejected.has_value()) {
        EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    }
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
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::INVALID_ARGUMENT);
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
    EXPECT_EQ(lhal_test_support::resultError(ended), error::error_t::BUFFER_UNDERFLOW);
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
    EXPECT_EQ(lhal_test_support::resultError(failed), error::error_t::INVALID_ARGUMENT);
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
    if (!driver.queued.empty()) {
        EXPECT_EQ(driver.queued.front(), descriptor);
    }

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
    ASSERT_EQ(driver.queued.size(), 3u);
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
    // All queued leases come from the first run (1260 B); the second run is unlent.
    Harness harness{accessConfig(), busConfig(), 0, 192u * 8u};
    auto& context    = harness.accessor.context;
    auto& driver     = lhal_hostharness::fakeSpiMaster();
    auto& alloc      = *bus::defaultLocalResources().memory;
    const auto bytes = patternBytes(6 * frame::kMaxDataPayload, 11);
    ReceiveRuns rx{alloc};
    ASSERT_TRUE(rx.push(bytes));
    const auto used_before = alloc.usedBlocks();
    auto source            = std::make_unique<lhal::v2::remote::detail::StreamReceiveSource>(*rx.blocks, bytes.size());

    auto started = harness.bus.transferBackend(context, spi::TransferDesc{}, source.get(), bytes.size(), nullptr, 0);
    ASSERT_TRUE(started.has_value()) << "start err=" << error::toString(started.error());
    ASSERT_EQ(driver.queued.size(), 6u);

    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    auto failed                            = harness.bus.waitTransferBackend(context);
    EXPECT_FALSE(failed.has_value());
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    // The owner gives up on the stream: ASan reports any later call into it.
    source.reset();
    rx.decoder.destroyStream(ReceiveRuns::kStream);
    // The unlent run is freed with the queue; the lent one stays with the bus.
    EXPECT_EQ(alloc.usedBlocks(), used_before - 1u);
    EXPECT_EQ(driver.queued.size(), 6u);

    driver.result_error_without_descriptor = ESP_OK;
    ASSERT_TRUE(harness.bus.close().has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted, std::vector<uint8_t>(bytes.begin(), bytes.begin() + 192u * 6u));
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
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
    constexpr int kBusDc = 6;
    auto bus_config      = busConfig();
    bus_config.pin_dc    = kBusDc;
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    spi::TransferDesc desc{};
    desc.command_bytes    = 1;
    desc.command          = 0x2c;
    desc.command_dc_level = 0;
    desc.data_dc_level    = 1;
    using Levels          = std::vector<uint32_t>;
    // Covers the whole Access: its begin, the transfer and its end.
    auto access_levels = [&](Harness& harness) {
        return levelsWrittenTo(kBusDc, [&] {
            auto ended = harness.accessor.endAccess();
            ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(ended.error());
            auto begun = harness.accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(1000));
            ASSERT_TRUE(begun.has_value()) << "begin err=" << error::toString(begun.error());
            auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
            ASSERT_TRUE(sent.has_value()) << "transfer err=" << error::toString(sent.error());
            EXPECT_EQ(sent->tx, tx.size());
            ended = harness.accessor.endAccess();
            ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(ended.error());
        });
    };

    {
        Harness harness{accessConfig(), bus_config};
        EXPECT_EQ(access_levels(harness), Levels{});
    }
    {
        // Control: the same Access under DcMode::Pin does drive the bus pin
        // (idle high at begin, low for the command, high after it).
        Harness harness{accessConfig().setDcMode(spi::DcMode::Pin), bus_config};
        EXPECT_EQ(access_levels(harness), (Levels{1, 0, 1}));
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

TEST(EspidfSpiMaster, TransfersFollowTheConfigurationOfTheirOwnAccess)
{
    // The backend resolves per-Access state (the D/C pin) once, at the
    // begin. Every Access must see its own accessor's configuration: another
    // accessor's in between, a setConfig() between Accesses (one that also
    // recreates the device), and none at all once the Access has ended.
    const auto shared = accessConfig().setDataPath(spi::DataPath::HalfDuplexSharedMosi);
    const auto plain  = accessConfig().setDataPath(spi::DataPath::HalfDuplex);
    Harness harness{shared, busConfig().setPinMiso(-1)};
    ProbeAccessor other{harness.bus, plain};
    std::array<uint8_t, 4> rx{};
    spi::TransferDesc command{};
    command.command_bytes    = 1;
    command.command          = 0x2c;
    command.command_dc_level = 0;
    const auto wait          = ::lhal::v2::bus::WaitFor::ms(1000);

    auto read = [&](spi::MasterAccessor& accessor) {
        return accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    };
    auto shared_read = read(harness.accessor);
    ASSERT_TRUE(shared_read.has_value()) << "shared err=" << error::toString(shared_read.error());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    ASSERT_TRUE(other.beginAccess(wait).has_value());
    auto plain_read = read(other);
    ASSERT_FALSE(plain_read.has_value());
    EXPECT_EQ(plain_read.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(other.endAccess().has_value());

    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    auto shared_again = read(harness.accessor);
    ASSERT_TRUE(shared_again.has_value()) << "shared again err=" << error::toString(shared_again.error());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    // After the Access has ended, the backend refuses a transfer for it.
    auto after_end = harness.bus.transferBackend(harness.accessor.context, spi::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(after_end.has_value());
    EXPECT_EQ(after_end.error(), error::error_t::INVALID_ARGUMENT);

    ASSERT_TRUE(harness.accessor.setConfig(plain).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    auto now_plain = read(harness.accessor);
    ASSERT_FALSE(now_plain.has_value());
    EXPECT_EQ(now_plain.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    // D/C: no pin to drive, then the accessor's own pin.
    ASSERT_TRUE(harness.accessor.setConfig(accessConfig(2000000).setDcMode(spi::DcMode::Pin)).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    auto no_dc = harness.accessor.transfer(command, {}, {});
    ASSERT_FALSE(no_dc.has_value());
    EXPECT_EQ(no_dc.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    ASSERT_TRUE(harness.accessor.setConfig(accessConfig(2000000).setupWithPinDc(5)).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    const auto writes_dc5 = pinWritesDuring([&] {
        auto with_dc = harness.accessor.transfer(command, {}, {});
        ASSERT_TRUE(with_dc.has_value()) << "with D/C 5 err=" << error::toString(with_dc.error());
    });
    EXPECT_EQ(writes_dc5, (std::vector<PinWrite>{{5, 0u, kDirect}, {5, 1u, kDirect}}));
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    // Switching to another D/C pin drives only the new pin and leaves pin 5 untouched.
    ASSERT_TRUE(harness.accessor.setConfig(accessConfig(2000000).setupWithPinDc(6)).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    const auto writes_dc6 = pinWritesDuring([&] {
        auto with_dc = harness.accessor.transfer(command, {}, {});
        ASSERT_TRUE(with_dc.has_value()) << "with D/C 6 err=" << error::toString(with_dc.error());
    });
    EXPECT_EQ(writes_dc6, (std::vector<PinWrite>{{6, 0u, kDirect}, {6, 1u, kDirect}}));
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    // A shared-MOSI read on a recreated device (another clock) works again.
    ASSERT_TRUE(
        harness.accessor.setConfig(accessConfig(4000000).setDataPath(spi::DataPath::HalfDuplexSharedMosi)).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    auto recreated = read(harness.accessor);
    ASSERT_TRUE(recreated.has_value()) << "recreated err=" << error::toString(recreated.error());
}

TEST(EspidfSpiMaster, ReinitUpdatesCachedBusPinAvailabilityFlags)
{
    Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplex), busConfig()};
    std::array<uint8_t, 4> rx{};
    const auto wait = ::lhal::v2::bus::WaitFor::ms(1000);
    auto first      = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_TRUE(first.has_value()) << "first err=" << error::toString(first.error());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    ASSERT_TRUE(harness.bus.close().has_value());
    ASSERT_TRUE(harness.bus.init(busConfig().setPinMiso(-1)).has_value());
    ASSERT_TRUE(harness.accessor.beginAccess(wait).has_value());
    auto after_reinit = harness.accessor.transfer(spi::TransferDesc{}, {}, {rx.data(), rx.size()});
    ASSERT_FALSE(after_reinit.has_value());
    EXPECT_EQ(after_reinit.error(), error::error_t::UNSUPPORTED);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
}

TEST(EspidfSpiMaster, MultiLaneAccessDefaultAllowsSingleLaneOverride)
{
    const std::array<uint8_t, 2> tx{0x12, 0x34};
    Harness harness{accessConfig()
                        .setDataPath(spi::DataPath::HalfDuplex)
                        .setLineWidths(spi::LaneWidth::Quad, spi::LaneWidth::Quad, spi::LaneWidth::Quad)};
    spi::TransferDesc single_override{};
    single_override.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Single);
    auto ok = harness.accessor.transfer(single_override, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(ok.has_value()) << "override err=" << error::toString(ok.error());
    auto rejected = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);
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

TEST(EspidfSpiMaster, QspiBusSupports114TransfersAndRejectsUnsupportedShapes)
{
    auto qcfg = busConfig();
    qcfg.setPinD2(46).setPinD3(45);

    Harness harness{
        accessConfig().setDataPath(spi::DataPath::HalfDuplex).setDcMode(spi::DcMode::None).setFreq(40000000u), qcfg};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    EXPECT_EQ(driver.bus_flags, SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD);
    EXPECT_EQ(driver.bus_quadwp_io_num, 46);
    EXPECT_EQ(driver.bus_quadhd_io_num, 45);

    std::vector<uint8_t> pixels(1500u, 0xABu);
    spi::TransferDesc desc{};
    desc.command_bytes = 1u;
    desc.command       = 0x32u;
    desc.address_bytes = 3u;
    desc.address       = 0x002C00u;
    desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);

    driver.tx_flags.clear();
    auto res = harness.accessor.transfer(desc, {pixels.data(), pixels.size()}, {});
    ASSERT_TRUE(res.has_value()) << "qspi err=" << error::toString(res.error());
    EXPECT_EQ(res->tx, pixels.size());
    // Join the async TX-only transfer so queued data chunks invoke captureSpiMasterData().
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    ASSERT_TRUE(harness.accessor.beginAccess().has_value());
    // cmd (1-line), addr (1-line), then multi-chunk 4-line QIO data (> 1280 B).
    ASSERT_GE(driver.tx_flags.size(), 4u);
    EXPECT_EQ(driver.tx_flags[0] & (SPI_TRANS_MODE_DIO | SPI_TRANS_MODE_QIO), 0u);
    EXPECT_EQ(driver.tx_flags[1] & (SPI_TRANS_MODE_DIO | SPI_TRANS_MODE_QIO), 0u);
    for (size_t i = 2u; i < driver.tx_flags.size(); ++i) {
        EXPECT_NE(driver.tx_flags[i] & SPI_TRANS_MODE_QIO, 0u);
    }

    // Small <= 4 B QIO write also sets SPI_TRANS_MODE_QIO.
    const std::array<uint8_t, 2> tiny{0x12u, 0x34u};
    spi::TransferDesc tiny_desc{};
    tiny_desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
    driver.tx_flags.clear();
    ASSERT_TRUE(harness.accessor.transfer(tiny_desc, {tiny.data(), tiny.size()}, {}).has_value());
    ASSERT_EQ(driver.tx_flags.size(), 1u);
    EXPECT_NE(driver.tx_flags[0] & SPI_TRANS_MODE_QIO, 0u);

    // Octal is rejected before touching the wire.
    spi::TransferDesc octal_desc{};
    octal_desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Octal);
    const auto rejected = harness.accessor.transfer(octal_desc, {tiny.data(), tiny.size()}, {});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);
}

TEST(EspidfSpiMaster, DualNeedsAnOutputCapableMiso)
{
    const std::array<uint8_t, 2> tx{0x12u, 0x34u};
    spi::TransferDesc desc{};
    desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Dual);
    for (const bool input_only : {false, true}) {
        SCOPED_TRACE(input_only);
        lhal_hostharness::gpioInputOnlyMask = input_only ? (uint64_t{1} << busConfig().pin_miso) : 0u;
        Harness harness{accessConfig().setDataPath(spi::DataPath::HalfDuplex)};
        lhal_hostharness::gpioInputOnlyMask = 0u;
        auto& driver                        = lhal_hostharness::fakeSpiMaster();
        driver.tx_flags.clear();
        const auto sent = harness.accessor.transfer(desc, {tx.data(), tx.size()}, {});
        if (input_only) {
            ASSERT_FALSE(sent.has_value());
            EXPECT_EQ(sent.error(), error::error_t::UNSUPPORTED);
            EXPECT_TRUE(driver.tx_flags.empty());
        } else {
            ASSERT_TRUE(sent.has_value());
            ASSERT_EQ(driver.tx_flags.size(), 1u);
            EXPECT_NE(driver.tx_flags[0] & SPI_TRANS_MODE_DIO, 0u);
        }
    }
}

TEST(EspidfSpiMaster, FullDuplexRejectsQuadTransfer)
{
    auto qcfg = busConfig();
    qcfg.setPinD2(46).setPinD3(45);
    Harness harness{accessConfig().setDataPath(spi::DataPath::FullDuplex), qcfg};
    const std::array<uint8_t, 2> tx{0x11u, 0x22u};
    spi::TransferDesc quad{};
    quad.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
    const auto res = harness.accessor.transfer(quad, {tx.data(), tx.size()}, {});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), error::error_t::INVALID_ARGUMENT);

    // A 3-pin bus (without D2/D3) in HalfDuplex mode reports UNSUPPORTED for Quad.
    Harness narrow{accessConfig().setDataPath(spi::DataPath::HalfDuplex).setDcMode(spi::DcMode::None), busConfig()};
    const auto res2 = narrow.accessor.transfer(quad, {tx.data(), tx.size()}, {});
    ASSERT_FALSE(res2.has_value());
    EXPECT_EQ(res2.error(), error::error_t::UNSUPPORTED);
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

TEST(EspidfSpiMaster, BeginSelectsCsThroughGpioConfigOnlyForAPinNotYetAnOutput)
{
    // The begin remembers the CS pin it selected last. Selecting it again
    // skips gpio_config; another pin, or the same pin on a re-initialized
    // bus (whose outputs start over), goes through gpio_config again.
    constexpr int kCsA = 4;
    constexpr int kCsB = 7;
    Harness harness{accessConfig().setPinCs(kCsA)};
    ProbeAccessor other{harness.bus, accessConfig().setPinCs(kCsB)};
    const auto wait = ::lhal::v2::bus::WaitFor::ms(1000);
    auto configured = [&](int pin) {
        return (lhal_hostharness::gpioConfiguredMask & (1ULL << static_cast<unsigned>(pin))) != 0u;
    };
    auto reopen = [&](spi::MasterAccessor& accessor) {
        auto begun = accessor.beginAccess(wait);
        ASSERT_TRUE(begun.has_value()) << "begin err=" << error::toString(begun.error());
        auto ended = accessor.endAccess();
        ASSERT_TRUE(ended.has_value()) << "end err=" << error::toString(lhal_test_support::resultError(ended));
    };
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    ASSERT_TRUE(configured(kCsA));

    // Same pin: the driver level writes only, no gpio_config.
    lhal_hostharness::gpioConfiguredMask = 0;
    reopen(harness.accessor);
    EXPECT_FALSE(configured(kCsA));
    // Another pin is configured, and switching back needs none.
    reopen(other);
    EXPECT_TRUE(configured(kCsB));
    lhal_hostharness::gpioConfiguredMask = 0;
    reopen(harness.accessor);
    reopen(harness.accessor);
    EXPECT_FALSE(configured(kCsA));

    // A closed and re-initialized bus configures its CS again.
    ASSERT_TRUE(harness.bus.close().has_value());
    ASSERT_TRUE(harness.bus.init(busConfig()).has_value());
    reopen(harness.accessor);
    EXPECT_TRUE(configured(kCsA));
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

    auto result                        = harness.bus.waitTransferBackend(context);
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
        if (!busy.has_value()) {
            EXPECT_EQ(busy.error(), error::error_t::TIMEOUT_ERROR);
        }
        auto ended = harness.accessor.endAccess();
        EXPECT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultOperation(ended))
                                       << " ending_error=" << error::toString(lhal_test_support::resultError(ended));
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
    Harness harness{accessConfig(), busConfig(), 0, 128u * 8u};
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
    ASSERT_EQ(driver.queued.size(), 6u);
    size_t lent = 0u;
    for (const auto* q : driver.queued) lent += q->length / 8u;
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
    const auto lent_diff = static_cast<std::ptrdiff_t>(lent);
    EXPECT_EQ(driver.transmitted, std::vector<uint8_t>(bytes.begin(), bytes.begin() + lent_diff));
    EXPECT_EQ(alloc.usedBlocks(), used);

    auto tail = rx.blocks->peek(1000);
    ASSERT_TRUE(tail.has_value()) << "err=" << error::toString(tail.error());
    ASSERT_EQ(tail->size, rest);
    EXPECT_TRUE(std::equal(bytes.begin() + lent_diff, bytes.end(), tail->data));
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
    ASSERT_TRUE(ended.has_value()) << error::toString(lhal_test_support::resultError(ended));
    EXPECT_EQ(driver.transmitted, (std::vector<uint8_t>{0x10, 0x11, 0x12, 0x13}));
    for (const auto* descriptor : driver.queued) EXPECT_NE(descriptor->tx_buffer, run);
    EXPECT_EQ(records.totalBuffered(), 4u);
}

// ---- display::writeRect(..., data::Source&) on PortableSpiDisplay ----------

namespace {

namespace display = lhal::v2::display;

constexpr uint16_t kPanelW = 64;
constexpr uint16_t kPanelH = 200;

/// Endless pattern that fills every request whole. `on_peek(n)` runs before
/// the n-th peek() returns, which for a staged write is the n-th face fill:
/// the end check of writeRect() comes first and is not counted. Use one
/// PixelSource per writeRect().
class PixelSource final : public data::Source {
public:
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        if (end_checked) {
            ++peeks;
            if (on_peek) on_peek(peeks);
            if (peeks == fail_peek) return lhal::v2::make_unexpected(error::error_t::CHECKSUM_ERROR);
        }
        end_checked = true;
        _span.resize(max_len);
        for (size_t i = 0; i < max_len; ++i) _span[i] = at(consumed + i);
        return data::ConstDataSpan{_span.data(), _span.size()};
    }
    result_t<void> advance(size_t n) override
    {
        consumed += n;
        return {};
    }
    bool eof() const override
    {
        return false;
    }

    static uint8_t at(size_t i)
    {
        return static_cast<uint8_t>(7 * i + 3 + i / 251);
    }

    std::function<void(size_t)> on_peek;
    size_t fail_peek = 0;
    size_t peeks     = 0;
    size_t consumed  = 0;
    bool end_checked = false;

private:
    std::vector<uint8_t> _span;
};

/// PortableSpiDisplay on a registered Bus_espidf, past its first Access.
struct PanelHarness {
    explicit PanelHarness(memory::Allocator* staging = nullptr, size_t temp_cap = 4096, size_t dma_max_bytes = 1u << 15)
    {
        lhal_hostharness::resetSpiMaster();
        driver.dma_max_bits = dma_max_bytes * 8u;
        // Only the allocator is used: the pins resolve to nothing in this
        // harness and no service runs.
        alignas(std::max_align_t) static unsigned char unused_handle[64];
        auto resources     = bus::LocalResourceContext{};
        resources.gpio     = reinterpret_cast<lhal::v2::gpio::GPIOGroup*>(unused_handle);
        resources.services = reinterpret_cast<lhal::v2::service::ServiceRunner*>(unused_handle);
        resources.memory   = &alloc;
        resources.lifetime = std::make_shared<int>(0);
        auto made          = bus::GlobalBusRegistry::instance().acquireOrFind(
            1, lhal::v2::types::bus_kind_t::SPI, bus::BusRole::Master,
            bus::ResourceKey::fromPins(lhal::v2::types::bus_kind_t::SPI, {1, 2, 3}),
            [&]() -> result_t<std::unique_ptr<bus::IBus>> {
                auto created = std::make_unique<spi::Bus_espidf>();
                created->bindLocalResources(resources);
                auto initialized = created->init(busConfig());
                if (!initialized.has_value()) return lhal::v2::make_unexpected(initialized.error());
                return std::unique_ptr<bus::IBus>(std::move(created));
            });
        EXPECT_TRUE(made.has_value());
        if (!made.has_value()) return;
        token                              = made.value();
        static constexpr uint8_t no_init[] = {0xFF};
        auto config                        = display::SpiPanelConfig::withDcPin(5, kPanelW, kPanelH).setPinCs(4);
        config.init_cmds                   = no_init;
        config.allocator                   = staging;
        config.temp_alloc_max_bytes        = temp_cap;
        EXPECT_EQ(panel.begin(spi::BusHandle{token}, config), LHAL_IF_V2_OK);
        // The first Access also creates the device and its descriptors.
        EXPECT_EQ(draw(1, 1), LHAL_IF_V2_OK);
        driver.transmitted.clear();
        driver.tx_lengths.clear();
        driver.call_order.clear();
        driver.max_queued     = 0;
        driver.queue_attempts = 0;
        used                  = alloc.usedBlocks();
    }

    ~PanelHarness()
    {
        panel.end();
        if (token.valid()) {
            EXPECT_TRUE(close().has_value());
        }
    }

    result_t<void> close()
    {
        return bus::GlobalBusRegistry::instance().close(std::exchange(token, {}));
    }

    lhal_if_v2_status_t draw(uint16_t w, uint16_t h)
    {
        PixelSource src;
        return draw(src, w, h);
    }
    lhal_if_v2_status_t draw(PixelSource& src, uint16_t w = kPanelW, uint16_t h = kPanelH)
    {
        return display::writeRect(panel.handle(), 0, 0, w, h, lhal_if_v2_pixel_format_rgb565_be(), src);
    }

    /// Transactions that carried a command byte instead of data.
    size_t commands() const
    {
        size_t n = 0;
        for (size_t i = 0; i < driver.call_order.size(); ++i) {
            const bool data_follows = i + 1 < driver.call_order.size() && driver.call_order[i + 1] == "poll_data";
            if (driver.call_order[i] == "polling_transmit" && !data_follows) ++n;
        }
        return n;
    }

    /// One window over the whole panel, then every pixel in order.
    void expectWholePanelSent() const
    {
        std::vector<uint8_t> expected{0, 0, 0, kPanelW - 1, 0, 0, 0, kPanelH - 1};
        for (size_t i = 0; i < kTotal; ++i) expected.push_back(PixelSource::at(i));
        EXPECT_TRUE(driver.transmitted == expected) << "sent " << driver.transmitted.size() << " bytes";
        EXPECT_EQ(commands(), 3u);
        EXPECT_TRUE(driver.queued.empty());
        EXPECT_EQ(alloc.usedBlocks(), used);
    }

    /// Lengths of the pixel transactions.
    std::vector<size_t> pixelLengths() const
    {
        return {driver.tx_lengths.begin() + 2, driver.tx_lengths.end()};
    }

    void expectUsable()
    {
        driver.transmitted.clear();
        driver.tx_lengths.clear();
        driver.call_order.clear();
        PixelSource src;
        EXPECT_EQ(draw(src), LHAL_IF_V2_OK);
        expectWholePanelSent();
    }

    static constexpr size_t kTotal = size_t{kPanelW} * kPanelH * 2u;

    lhal_hostharness::FakeSpiMaster& driver = lhal_hostharness::fakeSpiMaster();
    memory::Allocator& alloc                = *bus::defaultLocalResources().memory;
    bus::BusHandleToken token{};
    display::PortableSpiDisplay panel;
    size_t used = 0;
};

/// Overwrites all free pool blocks, so storage returned too early shows up.
void scribbleFreeBlocks(memory::Allocator& alloc)
{
    std::vector<void*> blocks;
    lhal_hostharness::denyDmaHeapAlloc = true;
    while (void* p = alloc.allocate(memory::Allocator::tempBlockSize(), memory::usage_t::Temp)) {
        std::memset(p, 0xEE, memory::Allocator::tempBlockSize());
        blocks.push_back(p);
    }
    lhal_hostharness::denyDmaHeapAlloc = false;
    for (void* p : blocks) alloc.deallocate(p);
}

/// The queued descriptors still point at the pixels from `offset` on.
void expectQueuedPixels(const lhal_hostharness::FakeSpiMaster& driver, size_t offset)
{
    for (const auto* descriptor : driver.queued) {
        const auto* bytes = static_cast<const uint8_t*>(descriptor->tx_buffer);
        const size_t size = descriptor->length / 8u;
        size_t wrong      = 0;
        for (size_t i = 0; i < size; ++i) wrong += bytes[i] != PixelSource::at(offset + i);
        EXPECT_EQ(wrong, 0u) << "descriptor at offset " << offset;
        offset += size;
    }
}

}  // namespace

TEST(EspidfSpiDisplaySource, TwoFacesKeepBothDescriptorsBusy)
{
    DmaCapableScope dma;
    PanelHarness h;
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectWholePanelSent();
    EXPECT_EQ(h.driver.max_queued, 2u);
    EXPECT_EQ(h.pixelLengths(), (std::vector<size_t>{4096, 4096, 4096, 4096, 4096, 4096, 1024}));
    EXPECT_EQ(src.peeks, 7u);
    EXPECT_EQ(src.consumed, h.kTotal);
}

TEST(EspidfSpiDisplaySource, FaceLargerThanOneTransactionIsLentInParts)
{
    DmaCapableScope dma;
    PanelHarness h{nullptr, 4096, 1280};
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectWholePanelSent();
    const auto lengths = h.pixelLengths();
    ASSERT_GE(lengths.size(), 5u);
    EXPECT_EQ(std::vector<size_t>(lengths.begin(), lengths.begin() + 5),
              (std::vector<size_t>{1280, 1280, 1280, 256, 1280}));
    EXPECT_EQ(src.peeks, 7u);
}

TEST(EspidfSpiDisplaySource, OneFaceIsRefilledAfterItsDmaEnds)
{
    DmaCapableScope dma;
    PanelHarness h;
    const size_t free_bytes = memory::Allocator::tempPoolSize() - h.used * memory::Allocator::tempBlockSize();
    memory::TempBuffer held{h.alloc, free_bytes - 4096};
    ASSERT_TRUE(h.alloc.isTempPoolAllocation(held.data()));
    h.used = h.alloc.usedBlocks();
    PixelSource src;
    src.on_peek = [&](size_t) { EXPECT_TRUE(h.driver.queued.empty()); };

    lhal_hostharness::denyDmaHeapAlloc = true;
    const auto st                      = h.draw(src);
    lhal_hostharness::denyDmaHeapAlloc = false;
    ASSERT_EQ(st, LHAL_IF_V2_OK);
    h.expectWholePanelSent();
    EXPECT_EQ(h.driver.max_queued, 1u);
}

TEST(EspidfSpiDisplaySource, StackStagingIsCopiedNotLent)
{
    DmaCapableScope dma;
    PanelHarness h{nullptr, 0};
    PixelSource src;
    src.on_peek = [&](size_t) {
        for (const auto* descriptor : h.driver.queued) {
            EXPECT_TRUE(h.alloc.isTempPoolAllocation(descriptor->tx_buffer));
        }
    };
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    // Both stack copies return their pool blocks once DMA completes.
    EXPECT_EQ(h.alloc.usedBlocks(), h.used);
    h.panel.end();
    auto closed = h.close();
    ASSERT_TRUE(closed.has_value()) << error::toString(closed.error());
    h.expectWholePanelSent();
    EXPECT_EQ(src.peeks, h.kTotal / 256u);
    EXPECT_EQ(h.driver.max_queued, 2u);
}

TEST(EspidfSpiDisplaySource, StagingDmaCannotReadIsCopied)
{
    PanelHarness h;
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectWholePanelSent();
}

TEST(EspidfSpiDisplaySource, RefusedLeaseBehindAQueuedOneKeepsTheOrder)
{
    // The backend returns a lease it cannot use, then waits for the queued
    // one before it copies the same bytes through peek().
    PanelHarness h{nullptr, 4096, 1280};
    PixelSource src;
    src.on_peek = [](size_t n) { lhal_hostharness::dmaCapableMemory = (n % 3u) != 0u; };
    DmaCapableScope dma;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectWholePanelSent();
}

TEST(EspidfSpiDisplaySource, SourceErrorIsReturnedAfterQueuedFacesAreSent)
{
    DmaCapableScope dma;
    for (const size_t fail_at : {size_t{1}, size_t{2}, size_t{4}}) {
        SCOPED_TRACE(fail_at);
        PanelHarness h;
        PixelSource src;
        src.fail_peek = fail_at;
        EXPECT_EQ(h.draw(src), LHAL_IF_V2_CHECKSUM_ERROR);
        EXPECT_EQ(src.peeks, fail_at);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(h.driver.transmitted.size(), 8u + (fail_at - 1u) * 4096u);
        EXPECT_EQ(h.alloc.usedBlocks(), h.used);
        h.expectUsable();
    }
}

TEST(EspidfSpiDisplaySource, QueueRejectionReturnsEveryFace)
{
    DmaCapableScope dma;
    for (const size_t fail_at : {size_t{1}, size_t{2}, size_t{3}}) {
        SCOPED_TRACE(fail_at);
        PanelHarness h;
        h.driver.fail_queue_attempt = fail_at;
        EXPECT_NE(h.draw(kPanelW, kPanelH), LHAL_IF_V2_OK);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(h.alloc.usedBlocks(), h.used);
        h.expectUsable();
    }
}

TEST(EspidfSpiDisplaySource, DmaErrorWithItsDescriptorReturnsEveryFace)
{
    DmaCapableScope dma;
    for (const size_t dma_max : {size_t{1} << 15, size_t{1280}}) {
        SCOPED_TRACE(dma_max);
        PanelHarness h{nullptr, 4096, dma_max};
        PixelSource src;
        src.on_peek = [&](size_t n) {
            if (n == 2u) h.driver.next_result_error = ESP_ERR_INVALID_STATE;
        };
        EXPECT_NE(h.draw(src), LHAL_IF_V2_OK);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(h.alloc.usedBlocks(), h.used);
        h.expectUsable();
    }
}

TEST(EspidfSpiDisplaySource, FacesStayWithDescriptorsTheDriverKeeps)
{
    DmaCapableScope dma;
    struct Case {
        size_t dma_max;
        size_t peek;  // the reap fails from this fill on
        size_t offset;
        size_t faces_kept;
    };
    // One lease in each face, then two leases in the first face.
    for (const auto& c : {Case{size_t{1} << 15, 2, 0, 2}, Case{1280, 1, 0, 1}}) {
        SCOPED_TRACE(c.dma_max);
        // The staging allocator is gone before the driver lets go.
        auto staging = std::make_unique<memory::Allocator>();
        PanelHarness h{staging.get(), 4096, c.dma_max};
        PixelSource src;
        src.on_peek = [&](size_t n) {
            if (n == c.peek) h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        };
        EXPECT_NE(h.draw(src), LHAL_IF_V2_OK);
        ASSERT_GE(h.driver.queued.size(), 2u);
        EXPECT_LE(staging->usedBlocks(), 2u * (4096u / memory::Allocator::tempBlockSize()));
        EXPECT_GE(staging->usedBlocks(), c.faces_kept * (4096u / memory::Allocator::tempBlockSize()));
        scribbleFreeBlocks(*staging);
        expectQueuedPixels(h.driver, c.offset);

        h.panel.end();
        staging.reset();
        expectQueuedPixels(h.driver, c.offset);
        h.driver.result_error_without_descriptor = ESP_OK;
        // ASan reports a face that is freed twice, or used after its pool.
        const auto closed = h.close();
        EXPECT_TRUE(closed.has_value()) << error::toString(lhal_test_support::resultError(closed));
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(h.alloc.usedBlocks(), h.used);
    }
}

TEST(EspidfSpiDisplaySource, LateReapReturnsTheFacesToTheirAllocator)
{
    DmaCapableScope dma;
    for (const size_t dma_max : {size_t{1} << 15, size_t{1280}}) {
        SCOPED_TRACE(dma_max);
        PanelHarness h{nullptr, 4096, dma_max};
        PixelSource src;
        src.on_peek = [&](size_t n) {
            if (n == 2u) h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        };
        EXPECT_NE(h.draw(src), LHAL_IF_V2_OK);
        EXPECT_FALSE(h.driver.queued.empty());
        EXPECT_GT(h.alloc.usedBlocks(), h.used);
        h.panel.end();
        h.driver.result_error_without_descriptor = ESP_OK;
        EXPECT_TRUE(h.close().has_value());
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(h.alloc.usedBlocks(), h.used);
    }
}

TEST(EspidfSpiDisplaySource, SourceErrorWinsOverAStuckDescriptor)
{
    DmaCapableScope dma;
    PanelHarness h;
    PixelSource src;
    src.fail_peek = 2;
    src.on_peek   = [&](size_t n) {
        if (n == 2u) h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    };
    EXPECT_EQ(h.draw(src), LHAL_IF_V2_CHECKSUM_ERROR);
    EXPECT_EQ(h.driver.queued.size(), 1u);
    h.panel.end();
    h.driver.result_error_without_descriptor = ESP_OK;
    EXPECT_TRUE(h.close().has_value());
    EXPECT_EQ(h.alloc.usedBlocks(), h.used);
}

TEST(EspidfSpiDisplaySource, BatchedDmaWriteRectDrainsQueueBeforeReturnAndReportsCompletionError)
{
    DmaCapableScope dma;
    PanelHarness h;
    auto disp = h.panel.handle();
    ASSERT_TRUE(disp.hasAccessScope());

    // 16x16 RGB565 = 512 bytes, large enough to take the async DMA queue path.
    std::array<uint8_t, 16u * 16u * 2u> px{};
    px.fill(0xA5u);
    const lhal_if::v2::ImageConstView view{px.data(), lhal_if_v2_pixel_format_rgb565_be(), 16u, 16u};

    ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
    const size_t q_before = h.driver.queue_attempts;
    ASSERT_EQ(disp.writeRect(0u, 0u, view, 0u), LHAL_IF_V2_OK);
    // DMA queue path was taken and drained before writeRect() returned.
    EXPECT_GT(h.driver.queue_attempts, q_before);
    EXPECT_TRUE(h.driver.queued.empty());

    // Inject a DMA completion error on the next queued transfer inside the scope.
    h.driver.next_result_error = ESP_ERR_INVALID_ARG;
    const auto err_draw        = disp.writeRect(0u, 0u, view, 0u);
    EXPECT_EQ(err_draw, LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(h.driver.queued.empty());

    // Subsequent draw and outermost endAccess() surface the same completion error.
    EXPECT_EQ(disp.writeRect(0u, 0u, view, 0u), err_draw);
    bool consumed = false;
    EXPECT_EQ(disp.endAccess(&consumed), err_draw);
    EXPECT_TRUE(consumed);
    EXPECT_TRUE(h.driver.queued.empty());

    // Branch where transferBusy() itself joins the completed transfer (ready=1)
    // and surfaces the completion error via getLastTransferStatus() (Aborted).
    ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
    h.driver.ready             = 1u;
    h.driver.next_result_error = ESP_ERR_INVALID_ARG;
    EXPECT_EQ(disp.writeRect(0u, 0u, view, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(h.driver.queued.empty());
    h.driver.ready = 0u;
    consumed       = false;
    EXPECT_EQ(disp.endAccess(&consumed), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(consumed);
    EXPECT_TRUE(h.driver.queued.empty());
    h.expectUsable();
}

TEST(EspidfSpiDisplaySource, BatchedDmaWriteRectFromDrainsQueueAndCallsReaderAcrossDraws)
{
    DmaCapableScope dma;
    PanelHarness h;
    auto disp = h.panel.handle();
    ASSERT_TRUE(disp.hasAccessScope());
    const auto* ext_src =
        static_cast<const lhal_if_v2_display_ext_source_t*>(disp.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    ASSERT_NE(ext_src, nullptr);

    struct CountingReader {
        size_t calls = 0u;
        size_t bytes = 0u;
    } state{};

    const lhal_if_v2_display_pixel_reader_t reader{
        &state,
        [](void* ctx, void* dst, size_t len) -> lhal_if_v2_status_t {
            auto* s = static_cast<CountingReader*>(ctx);
            ++s->calls;
            s->bytes += len;
            std::memset(dst, static_cast<int>(0x40u + (s->calls & 0x3Fu)), len);
            return LHAL_IF_V2_OK;
        },
    };

    // Two 16x16 RGB565 (512 B each) write_rect_from draws inside one Access scope.
    const lhal_if_v2_image_rect_t rect{0u, 0u, 16u, 16u};
    ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
    for (int i = 0; i < 2; ++i) {
        const size_t q_before = h.driver.queue_attempts;
        ASSERT_EQ(ext_src->write_rect_from(disp.raw.ctx, disp.raw.token, &rect, lhal_if_v2_pixel_format_rgb565_be(),
                                           &reader, 0u),
                  LHAL_IF_V2_OK);
        EXPECT_GT(h.driver.queue_attempts, q_before);
        EXPECT_TRUE(h.driver.queued.empty());
    }
    EXPECT_GE(state.calls, 2u);
    EXPECT_EQ(state.bytes, 2u * 16u * 16u * 2u);
    bool consumed = false;
    EXPECT_EQ(disp.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_TRUE(h.driver.queued.empty());
    h.expectUsable();
}

TEST(EspidfSpiDisplaySource, StuckFillRectStageLifetimeAndEmptyDrawContract)
{
    DmaCapableScope dma;
    const auto expect_all_0x5a = [](const lhal_hostharness::FakeSpiMaster& driver) {
        ASSERT_FALSE(driver.queued.empty());
        for (const auto* descriptor : driver.queued) {
            ASSERT_NE(descriptor->tx_buffer, nullptr);
            const auto* bytes  = static_cast<const uint8_t*>(descriptor->tx_buffer);
            const size_t nbyte = descriptor->length / 8u;
            ASSERT_GT(nbyte, 0u);
            for (size_t i = 0; i < nbyte; ++i) {
                EXPECT_EQ(bytes[i], 0x5Au);
            }
        }
    };

    const lhal_if_v2_image_rect_t fill_r{0u, 0u, 16u, 16u};
    const lhal_if_v2_image_rect_t empty_r{0u, 0u, 0u, 0u};
    const std::array<uint8_t, 4> dummy_px{0x11u, 0x22u, 0x33u, 0x44u};
    const lhal_if::v2::ImageConstView empty_view{dummy_px.data(), lhal_if_v2_pixel_format_rgb565_be(), 0u, 0u};

    // Case A & D: Stuck fillRect inside a scope keeps stage alive across
    // consumed endAccess() and empty draws; next outermost beginAccess()
    // recovers the bus, drains queued descriptors, and reclaims the stage.
    {
        auto staging = std::make_unique<memory::Allocator>();
        PanelHarness h{staging.get(), 4096};
        auto disp = h.panel.handle();

        ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        EXPECT_NE(disp.fillRect(fill_r, 0x5A5Au, 0u), LHAL_IF_V2_OK);
        ASSERT_FALSE(h.driver.queued.empty());

        bool consumed = false;
        EXPECT_NE(disp.endAccess(&consumed), LHAL_IF_V2_OK);
        EXPECT_TRUE(consumed);
        EXPECT_GT(staging->usedBlocks(), 0u);
        scribbleFreeBlocks(*staging);
        expect_all_0x5a(h.driver);

        // Case D: While Stuck, empty draws return OK without touching the bus,
        // so queued descriptors remain and empty draw OK does not prove recovery.
        EXPECT_EQ(disp.writeRect(0u, 0u, empty_view, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.fillRect(empty_r, 0x5A5Au, 0u), LHAL_IF_V2_OK);
        EXPECT_FALSE(h.driver.queued.empty());
        EXPECT_GT(staging->usedBlocks(), 0u);

        // Clearing the error allows the next outermost beginAccess() to recover
        // the Stuck descriptors and reclaim the stashed stage.
        h.driver.result_error_without_descriptor = ESP_OK;
        ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(staging->usedBlocks(), 0u);
        consumed = false;
        EXPECT_EQ(disp.endAccess(&consumed), LHAL_IF_V2_OK);
        EXPECT_TRUE(consumed);
        h.panel.end();
        EXPECT_TRUE(h.close().has_value());
    }

    // Case B: Calling panel.end() while Stuck (descriptors still queued and
    // error still active) must NOT free the stashed stage so queued descriptors
    // continue pointing at intact pixels; one lost block is the expected safe side.
    {
        auto staging = std::make_unique<memory::Allocator>();
        PanelHarness h{staging.get(), 4096};
        auto disp = h.panel.handle();

        ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        EXPECT_NE(disp.fillRect(fill_r, 0x5A5Au, 0u), LHAL_IF_V2_OK);
        ASSERT_FALSE(h.driver.queued.empty());

        h.panel.end();
        EXPECT_GT(staging->usedBlocks(), 0u);
        scribbleFreeBlocks(*staging);
        expect_all_0x5a(h.driver);

        h.driver.result_error_without_descriptor = ESP_OK;
        EXPECT_TRUE(h.close().has_value());
        EXPECT_TRUE(h.driver.queued.empty());
        // Intentionally unfreed block remains accounted in staging until staging dies.
        EXPECT_GT(staging->usedBlocks(), 0u);
    }

    // Case C: Stuck fillRect outside a scope also stashes its stage and
    // reclaims it on the next successful non-empty draw.
    {
        auto staging = std::make_unique<memory::Allocator>();
        PanelHarness h{staging.get(), 4096};
        auto disp = h.panel.handle();

        h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        EXPECT_NE(disp.fillRect(fill_r, 0x5A5Au, 0u), LHAL_IF_V2_OK);
        ASSERT_FALSE(h.driver.queued.empty());
        EXPECT_GT(staging->usedBlocks(), 0u);
        scribbleFreeBlocks(*staging);
        expect_all_0x5a(h.driver);

        h.driver.result_error_without_descriptor = ESP_OK;
        const lhal_if_v2_image_rect_t small_r{0u, 0u, 2u, 2u};
        EXPECT_EQ(disp.fillRect(small_r, 0x1234u, 0u), LHAL_IF_V2_OK);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_EQ(staging->usedBlocks(), 0u);
        h.panel.end();
        EXPECT_EQ(staging->usedBlocks(), 0u);
        EXPECT_TRUE(h.close().has_value());
    }

    // Case E: Non-Stuck completion error inside an open scope stashes stage;
    // calling panel.end() while the scope is still open closes the Access
    // cleanly once and reclaims the stashed stage.
    {
        auto staging = std::make_unique<memory::Allocator>();
        PanelHarness h{staging.get(), 4096};
        auto disp = h.panel.handle();

        ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        h.driver.next_result_error = ESP_ERR_INVALID_ARG;
        EXPECT_EQ(disp.fillRect(fill_r, 0x5A5Au, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_TRUE(h.driver.queued.empty());
        EXPECT_GT(staging->usedBlocks(), 0u);

        h.panel.end();
        EXPECT_EQ(staging->usedBlocks(), 0u);
        EXPECT_TRUE(h.close().has_value());
    }
}

TEST(EspidfSpiDisplaySource, BandFallbackWithoutMemoryConsumesNothing)
{
    // A display without the extension, and no memory for a band.
    static size_t writes;
    writes                                        = 0;
    static constexpr lhal_if_v2_display_ops_t ops = {
        [](void*, uint64_t, lhal_if_v2_display_info_t* out) -> lhal_if_v2_status_t {
            *out = {kPanelW, kPanelH, lhal_if_v2_pixel_format_rgb565_be(), 0u, 1u, 1u};
            return LHAL_IF_V2_OK;
        },
        [](void*, uint64_t, uint16_t, uint16_t, const lhal_if_v2_image_const_view_t*, uint32_t) -> lhal_if_v2_status_t {
            ++writes;
            return LHAL_IF_V2_OK;
        },
        nullptr,
        nullptr,
        [](void*, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t, uint32_t) -> lhal_if_v2_status_t {
            return LHAL_IF_V2_OK;
        },
        nullptr,
        nullptr,
        nullptr,
    };
    const display::DisplayHandle handle{lhal_if_v2_display_handle_t{nullptr, &ops, 1u}};
    auto& alloc     = memory::defaultAllocator();
    const auto draw = [&](PixelSource& src) {
        return display::writeRect(handle, 0, 0, kPanelW, kPanelH, lhal_if_v2_pixel_format_rgb565_be(), src);
    };
    {
        const auto used = alloc.usedBlocks();
        memory::TempBuffer held{alloc, alloc.largestFreeRun() * memory::Allocator::tempBlockSize()};
        ASSERT_TRUE(held);
        PixelSource src;
        lhal_hostharness::denyDmaHeapAlloc = true;
        const auto st                      = draw(src);
        lhal_hostharness::denyDmaHeapAlloc = false;
        EXPECT_EQ(st, LHAL_IF_V2_OUT_OF_RESOURCE);
        EXPECT_EQ(src.peeks, 0u);
        EXPECT_EQ(src.consumed, 0u);
        EXPECT_EQ(writes, 0u);
        held.reset();
        EXPECT_EQ(alloc.usedBlocks(), used);
    }
    PixelSource src;
    EXPECT_EQ(draw(src), LHAL_IF_V2_OK);
    EXPECT_EQ(writes, 7u);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}

// ---- EspLcdSpiDisplay ------------------------------------------------------

namespace {

using lhal::v2::variants::frameworks::espidf::display::EspLcdSpiDisplay;

constexpr int kLcdCs = 4;
constexpr int kLcdDc = 5;

struct EspLcdHarness {
    explicit EspLcdHarness(size_t temp_cap = 4096, uint16_t offset_x = 0, uint16_t offset_y = 0)
    {
        base.panel.end();
        auto cfg = display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH)
                       .setPinCs(kLcdCs)
                       .setTempAllocMaxBytes(temp_cap)
                       .setOffset(offset_x, offset_y);
        EXPECT_EQ(panel.begin(spi::BusHandle{base.token}, cfg), LHAL_IF_V2_OK);
        lcd.commands.clear();
        used = base.alloc.usedBlocks();
    }
    ~EspLcdHarness()
    {
        panel.end();
    }
    lhal_if_v2_status_t draw(PixelSource& src, uint16_t x = 0, uint16_t y = 0, uint16_t w = kPanelW,
                             uint16_t h = kPanelH)
    {
        return display::writeRect(panel.handle(), x, y, w, h, lhal_if_v2_pixel_format_rgb565_be(), src);
    }
    /// One window, RAMWR once, the rest without a command, every pixel in order.
    void expectOneWindow(const std::vector<uint8_t>& caset, const std::vector<uint8_t>& raset, size_t total,
                         size_t transfers) const
    {
        ASSERT_EQ(lcd.commands.size(), 2u + transfers);
        EXPECT_EQ(lcd.commands[0].cmd, 0x2A);
        EXPECT_EQ(lcd.commands[0].bytes, caset);
        EXPECT_EQ(lcd.commands[1].cmd, 0x2B);
        EXPECT_EQ(lcd.commands[1].bytes, raset);
        std::vector<uint8_t> sent;
        for (size_t i = 2; i < lcd.commands.size(); ++i) {
            EXPECT_EQ(lcd.commands[i].cmd, i == 2 ? 0x2C : -1);
            sent.insert(sent.end(), lcd.commands[i].bytes.begin(), lcd.commands[i].bytes.end());
        }
        std::vector<uint8_t> expected;
        for (size_t i = 0; i < total; ++i) expected.push_back(PixelSource::at(i));
        EXPECT_TRUE(sent == expected) << "sent " << sent.size() << " bytes";
        EXPECT_EQ(base.alloc.usedBlocks(), used);
    }

    PanelHarness base;
    lhal_hostharness::FakeEspLcd& lcd = lhal_hostharness::fakeEspLcd();
    EspLcdSpiDisplay panel;
    size_t used = 0;
};

}  // namespace

TEST(EspidfEspLcdSpiDisplay, SourceGoesOutAsOneWindow)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    PixelSource src;
    // The face being sent is still in use while the next one is filled.
    size_t filled_while_sending = 0;
    src.on_peek                 = [&](size_t) { filled_while_sending += h.lcd.sending != nullptr; };
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal, 7);
    EXPECT_EQ(filled_while_sending, 6u);
    EXPECT_EQ(h.lcd.max_copies, 0u);
    EXPECT_EQ(h.lcd.collect_calls, 0u);  // each would keep the bus idle between two faces
}

TEST(EspidfEspLcdSpiDisplay, CopiedFacesAreCollectedOneByOne)
{
    EspLcdHarness h;  // faces that DMA cannot read
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal, 7);
    EXPECT_EQ(h.lcd.max_copies, 1u);
    EXPECT_EQ(h.lcd.copies(), 1u);  // the last face stays until the next call

    // Readable by DMA, but a length off the cache line.
    DmaCapableScope dma;
    h.lcd.max_copies = 0;
    h.lcd.commands.clear();
    PixelSource odd;
    ASSERT_EQ(h.draw(odd, 0, 0, 20, 5), LHAL_IF_V2_OK);
    EXPECT_EQ(h.lcd.max_copies, 1u);
    EXPECT_EQ(h.lcd.copies(), 1u);
}

TEST(EspidfEspLcdSpiDisplay, MisalignedFacesAreCollectedOneByOne)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    memory::FallbackOps ops;
    ops.malloc_fn = [](size_t size, memory::usage_t) -> void* {
        auto* p = static_cast<uint8_t*>(std::aligned_alloc(64, (size + 64u + 63u) & ~size_t{63}));
        return p == nullptr ? nullptr : p + 8;
    };
    ops.free_fn = [](void* p) {
        if (p != nullptr) std::free(static_cast<uint8_t*>(p) - 8);
    };
    memory::Allocator off_line{ops};
    memory::TempBuffer pool{off_line, off_line.largestFreeRun() * memory::Allocator::tempBlockSize()};
    auto cfg =
        display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs).setTempAllocMaxBytes(4096u);
    cfg.allocator = &off_line;
    ASSERT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg), LHAL_IF_V2_OK);
    h.lcd.commands.clear();
    h.lcd.max_copies = 0;
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal, 7);
    EXPECT_EQ(h.lcd.max_copies, 1u);
    EXPECT_EQ(h.lcd.copies(), 1u);
    h.panel.end();
    EXPECT_EQ(h.lcd.copies(), 0u);  // ending collects the last one
}

TEST(EspidfEspLcdSpiDisplay, SourceWindowFollowsPositionAndOffset)
{
    DmaCapableScope dma;
    EspLcdHarness h{4096, 250, 34};
    PixelSource src;
    ASSERT_EQ(h.draw(src, 10, 3, 20, 5), LHAL_IF_V2_OK);
    h.expectOneWindow({1, 4, 1, 23}, {0, 37, 0, 41}, 20u * 5u * 2u, 1);
}

TEST(EspidfEspLcdSpiDisplay, SourceWithoutFacesUsesTheStack)
{
    DmaCapableScope dma;
    EspLcdHarness h{0};
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal,
                      PanelHarness::kTotal / 256u);
}

namespace {

/// One window holding `total` bytes that repeat `pixel`, after a fillRect().
void expectFilled(const EspLcdHarness& h, const std::vector<uint8_t>& pixel, size_t total, size_t transfers)
{
    ASSERT_EQ(h.lcd.commands.size(), 2u + transfers);
    EXPECT_EQ(h.lcd.commands[0].cmd, 0x2A);
    EXPECT_EQ(h.lcd.commands[1].cmd, 0x2B);
    std::vector<uint8_t> sent;
    for (size_t i = 2; i < h.lcd.commands.size(); ++i) {
        EXPECT_EQ(h.lcd.commands[i].cmd, i == 2 ? 0x2C : -1);
        sent.insert(sent.end(), h.lcd.commands[i].bytes.begin(), h.lcd.commands[i].bytes.end());
    }
    ASSERT_EQ(sent.size(), total);
    for (size_t i = 0; i < total; ++i) ASSERT_EQ(sent[i], pixel[i % pixel.size()]) << "byte " << i;
    EXPECT_EQ(h.lcd.sending, nullptr);
    EXPECT_LE(h.lcd.copies(), 1u);
    EXPECT_LE(h.lcd.max_copies, 1u);
    EXPECT_EQ(h.base.alloc.usedBlocks(), h.used);
}

}  // namespace

TEST(EspidfEspLcdSpiDisplay, FillGoesOutAsOneWindow)
{
    DmaCapableScope dma;
    EspLcdHarness h{4096, 250, 34};
    ASSERT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, kPanelH}, 0x3412u, 0), LHAL_IF_V2_OK);
    expectFilled(h, {0x12, 0x34}, PanelHarness::kTotal, 7);
    EXPECT_EQ(h.lcd.collect_calls, 0u);

    h.lcd.commands.clear();
    ASSERT_EQ(h.panel.handle().fillRect({10, 3, 20, 5}, 0x3412u, 0), LHAL_IF_V2_OK);
    expectFilled(h, {0x12, 0x34}, 20u * 5u * 2u, 1);
    EXPECT_EQ(h.lcd.commands[0].bytes, (std::vector<uint8_t>{1, 4, 1, 23}));
    EXPECT_EQ(h.lcd.commands[1].bytes, (std::vector<uint8_t>{0, 37, 0, 41}));
}

TEST(EspidfEspLcdSpiDisplay, FillWithoutAnAllocationUsesTheStack)
{
    DmaCapableScope dma;
    EspLcdHarness h{0};
    ASSERT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, kPanelH}, 0x3412u, 0), LHAL_IF_V2_OK);
    expectFilled(h, {0x12, 0x34}, PanelHarness::kTotal, PanelHarness::kTotal / 256u);
}

TEST(EspidfEspLcdSpiDisplay, FillKeepsToOneBusTransferAndWholePixels)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    h.base.driver.dma_max_bits = 1000u * 8u;
    auto cfg                   = display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs);
    cfg.native_format          = lhal_if_v2_pixel_format_rgb888();
    ASSERT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg), LHAL_IF_V2_OK);
    h.lcd.commands.clear();
    ASSERT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, kPanelH}, 0x563412u, 0), LHAL_IF_V2_OK);
    // 1000 bytes come down to 960, a multiple of 64 lines and of 3 bytes.
    expectFilled(h, {0x12, 0x34, 0x56}, size_t{kPanelW} * kPanelH * 3u, 40);
    EXPECT_EQ(h.lcd.collect_calls, 0u);

    // The stack face: 255 bytes hold whole pixels, 256 would not.
    h.panel.end();
    ASSERT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg.setTempAllocMaxBytes(0u)), LHAL_IF_V2_OK);
    h.lcd.commands.clear();
    ASSERT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, 4}, 0x563412u, 0), LHAL_IF_V2_OK);
    expectFilled(h, {0x12, 0x34, 0x56}, size_t{kPanelW} * 4u * 3u, 4);
}

TEST(EspidfEspLcdSpiDisplay, FailedFillLeavesNothingInFlight)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.lcd.fail_color_call = h.lcd.color_calls + 3;
    EXPECT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, kPanelH}, 0x3412u, 0), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(h.lcd.sending, nullptr);
    EXPECT_EQ(h.base.alloc.usedBlocks(), h.used);
    h.lcd.commands.clear();
    ASSERT_EQ(h.panel.handle().fillRect({0, 0, kPanelW, kPanelH}, 0x3412u, 0), LHAL_IF_V2_OK);
    expectFilled(h, {0x12, 0x34}, PanelHarness::kTotal, 7);
}

TEST(EspidfEspLcdSpiDisplay, FailuresLeaveNothingInFlight)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    {
        PixelSource src;
        src.fail_peek = 3;
        EXPECT_EQ(h.draw(src), static_cast<lhal_if_v2_status_t>(error::error_t::CHECKSUM_ERROR));
        EXPECT_EQ(h.lcd.sending, nullptr);
        EXPECT_EQ(h.lcd.copies(), 0u);
        EXPECT_EQ(h.base.alloc.usedBlocks(), h.used);
    }
    {
        PixelSource src;
        h.lcd.fail_color_call = h.lcd.color_calls + 2;
        EXPECT_EQ(h.draw(src), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(h.lcd.sending, nullptr);
        EXPECT_EQ(h.base.alloc.usedBlocks(), h.used);
    }
    h.lcd.commands.clear();
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal, 7);
}

TEST(EspidfEspLcdSpiDisplay, FaceFitsOneBusTransfer)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    h.base.driver.dma_max_bits = 1024u * 8u;
    auto cfg                   = display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs);
    ASSERT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg), LHAL_IF_V2_OK);
    h.lcd.commands.clear();
    PixelSource src;
    ASSERT_EQ(h.draw(src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, PanelHarness::kTotal, 25);
}

namespace {

/// The bus set these pins up before esp_lcd took them and will not do so again.
void expectIdleOutputs()
{
    for (int pin : {kLcdCs, kLcdDc}) {
        EXPECT_NE(lhal_hostharness::gpioConfiguredMask & (1ULL << pin), 0u) << "pin " << pin;
        EXPECT_NE(lhal_hostharness::gpioHighMask & (1ULL << pin), 0u) << "pin " << pin;
    }
}

}  // namespace

TEST(EspidfEspLcdSpiDisplay, EndLeavesCsAndDcAsOutputs)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    expectIdleOutputs();
}

TEST(EspidfEspLcdSpiDisplay, FailedBeginLeavesCsAndDcAsOutputs)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    auto cfg           = display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs);
    h.lcd.fail_next_io = true;
    EXPECT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg), LHAL_IF_V2_IO_ERROR);
    expectIdleOutputs();
}

TEST(EspidfEspLcdSpiDisplay, ThreeBytePixelsAreAccepted)
{
    DmaCapableScope dma;
    EspLcdHarness h;
    h.panel.end();
    const auto fmt    = lhal_if_v2_pixel_format_rgb888();
    auto cfg          = display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs);
    cfg.native_format = fmt;
    ASSERT_EQ(h.panel.begin(spi::BusHandle{h.base.token}, cfg), LHAL_IF_V2_OK);
    h.lcd.commands.clear();
    PixelSource src;
    ASSERT_EQ(display::writeRect(h.panel.handle(), 0, 0, kPanelW, kPanelH, fmt, src), LHAL_IF_V2_OK);
    h.expectOneWindow({0, 0, 0, kPanelW - 1}, {0, 0, 0, kPanelH - 1}, size_t{kPanelW} * kPanelH * 3u, 10);
}

// The HAL drives CS itself, so another device on the host (a driver that does
// not use the HAL) could transmit between our transactions while our CS is
// low. An Access that may wait without bound holds the SDK bus throughout.
TEST(EspidfSpiMaster, UnboundedAccessHoldsSdkBusUntilEnd)
{
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    ASSERT_TRUE(accessor.beginAccess(bus::Wait{bus::WaitForever{}}).has_value());
    EXPECT_TRUE(driver.bus_acquired);
    static const uint8_t bytes[4] = {1, 2, 3, 4};
    ASSERT_TRUE(accessor.write(bytes, sizeof(bytes)).has_value());
    EXPECT_TRUE(driver.bus_acquired);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_FALSE(driver.bus_acquired);

    const auto acquired = callIndex(driver.call_order, "spi_device_acquire_bus");
    const auto released = callIndex(driver.call_order, "spi_device_release_bus");
    ASSERT_LT(acquired, driver.call_order.size());
    ASSERT_LT(released, driver.call_order.size());
    // Taken before the settle and the data, given back after the last one.
    EXPECT_LT(acquired, callIndex(driver.call_order, "polling_transmit"));
    for (size_t i = acquired; i < driver.call_order.size(); ++i) {
        if (driver.call_order[i] == "polling_transmit") {
            EXPECT_LT(i, released);
        }
    }

    // The next Access takes it again, and close can remove the device.
    ASSERT_TRUE(accessor.beginAccess(bus::Wait{bus::WaitForever{}}).has_value());
    EXPECT_TRUE(driver.bus_acquired);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.acquire_count, 2u);
    EXPECT_EQ(driver.release_count, 2u);
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// The SDK only acquires without bound: a bounded Access keeps the
// per-transaction lock instead of gaining an unbounded wait.
TEST(EspidfSpiMaster, BoundedAccessKeepsPerTransactionLock)
{
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    ASSERT_TRUE(accessor.beginAccess(bus::WaitFor::ms(10)).has_value());
    EXPECT_FALSE(driver.bus_acquired);
    static const uint8_t bytes[4] = {1, 2, 3, 4};
    ASSERT_TRUE(accessor.write(bytes, sizeof(bytes)).has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(callIndex(driver.call_order, "spi_device_acquire_bus"), driver.call_order.size());
    EXPECT_EQ(callIndex(driver.call_order, "spi_device_release_bus"), driver.call_order.size());
}

// A CS that cannot be released ends the Access as Stuck, but with nothing
// queued the SDK bus is given back: keeping it until a later begin or close
// could stop the other drivers on the host indefinitely.
TEST(EspidfSpiMaster, StuckCsReleaseStillGivesBackSdkBus)
{
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    ASSERT_TRUE(accessor.beginAccess(bus::Wait{bus::WaitForever{}}).has_value());
    ASSERT_TRUE(driver.bus_acquired);
    lhal_hostharness::gpioFailLevelPin = accessConfig().pin_cs;
    lhal_hostharness::gpioFailLevel    = 1;
    const auto ended                   = accessor.endAccess();
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    EXPECT_FALSE(ended.has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.invalid_release_count, 0u);
    EXPECT_TRUE(bus.close().has_value());
}

namespace {
::lhal::v2::bus::Wait unbounded()
{
    return ::lhal::v2::bus::Wait{::lhal::v2::bus::WaitForever{}};
}
}  // namespace

// Descriptors left with the driver keep the SDK bus: releasing it would let
// another device transmit while they may still run. The recovery at the
// next begin drains them, raises CS, gives the bus back and takes it again.
TEST(EspidfSpiMaster, StuckWithQueuedDescriptorsKeepsSdkBusUntilRecovery)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    ASSERT_TRUE(driver.bus_acquired);
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    ASSERT_EQ(driver.queued.size(), 1u);
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    driver.result_error_without_descriptor = ESP_OK;
    EXPECT_TRUE(driver.bus_acquired);
    EXPECT_EQ(driver.queued.size(), 1u);

    ASSERT_TRUE(harness.accessor.beginAccess(unbounded()).has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_TRUE(driver.bus_acquired);
    EXPECT_EQ(driver.acquire_count, 2u);
    EXPECT_EQ(driver.release_count, 1u);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// close drains what the stuck Access left; a CS that still cannot be raised
// must not keep the SDK bus (nothing is queued any more).
TEST(EspidfSpiMaster, CloseWithStuckCsAfterDrainGivesBackSdkBus)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    driver.result_error_without_descriptor = ESP_OK;
    ASSERT_TRUE(driver.bus_acquired);

    lhal_hostharness::gpioFailLevelPin = accessConfig().pin_cs;
    lhal_hostharness::gpioFailLevel    = 1;
    const auto failed_close            = harness.bus.close();
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    EXPECT_FALSE(failed_close.has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_TRUE(harness.bus.close().has_value());
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// A begin that fails after taking the SDK bus gives it back.
TEST(EspidfSpiMaster, FailedSelectAtBeginGivesBackSdkBus)
{
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    const auto& driver = lhal_hostharness::fakeSpiMaster();

    lhal_hostharness::gpioFailLevelPin = accessConfig().pin_cs;
    lhal_hostharness::gpioFailLevel    = 0;
    const auto begun                   = accessor.beginAccess(unbounded());
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    EXPECT_FALSE(begun.has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.acquire_count, 1u);
    EXPECT_EQ(driver.release_count, 1u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// Removing a device that used interrupts re-acquires the bus to synchronize
// with its ISR: that must come after the Access gave its own hold back.
TEST(EspidfSpiMaster, RemovalAfterUnboundedInterruptAccessReacquiresAfterRelease)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    const auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_FALSE(driver.bus_acquired);
    ASSERT_TRUE(harness.bus.close().has_value());

    const auto& calls  = driver.call_order;
    const auto removed = callIndex(calls, "spi_bus_remove_device");
    ASSERT_LT(removed, calls.size());
    // Access: acquire, release. Removal: acquire, release, remove.
    EXPECT_EQ(driver.acquire_count, 2u);
    EXPECT_EQ(driver.release_count, 2u);
    EXPECT_LT(callIndex(calls, "spi_device_release_bus", 1), callIndex(calls, "spi_device_acquire_bus", 2));
    EXPECT_LT(callIndex(calls, "spi_device_release_bus", 2), removed);
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// A deferred TX retired as stuck (finishStuck) before its input arrived
// leaves nothing queued but bytes still owed. The recovery fails on that
// underflow, yet nothing is with the driver: it gives the SDK bus back.
TEST(EspidfSpiMaster, StuckDeferredUnderflowGivesBackSdkBusOnRecovery)
{
    std::vector<uint8_t> tx(dma_chunk + 3, 0x33);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0).has_value());
    ASSERT_TRUE(driver.queued.empty());
    const auto ended = spi::detail::DeferredTx::finishStuck(harness.accessor, error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(ended.ending(), bus::EndState::Stuck);
    ASSERT_TRUE(driver.bus_acquired);

    const auto failed = spi::detail::DeferredTx::recover(harness.accessor);
    EXPECT_EQ(failed.ending(), bus::EndState::Stuck);
    EXPECT_FALSE(driver.bus_acquired);
    const auto recovered = spi::detail::DeferredTx::recover(harness.accessor);
    EXPECT_EQ(recovered.ending(), bus::EndState::Released);
    EXPECT_FALSE(driver.bus_acquired);
    ASSERT_TRUE(harness.bus.close().has_value());
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// The same state reached by close (a destructor tries teardown only once).
TEST(EspidfSpiMaster, StuckDeferredUnderflowGivesBackSdkBusOnClose)
{
    std::vector<uint8_t> tx(dma_chunk + 3, 0x33);
    RefillableSource source{{tx.data(), tx.size()}};
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, &source, tx.size(), nullptr, 0).has_value());
    (void)spi::detail::DeferredTx::finishStuck(harness.accessor, error::error_t::INVALID_ARGUMENT);
    ASSERT_TRUE(driver.bus_acquired);

    EXPECT_FALSE(harness.bus.close().has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_TRUE(harness.bus.close().has_value());
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// A failed acquisition leaves nothing to give back and does not select CS.
TEST(EspidfSpiMaster, FailedAcquireLeavesNothingToRelease)
{
    lhal_hostharness::resetSpiMaster();
    ProbeBus bus;
    ProbeAccessor accessor{bus, accessConfig()};
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    auto& driver              = lhal_hostharness::fakeSpiMaster();
    driver.next_acquire_error = ESP_ERR_INVALID_STATE;
    const auto begun          = accessor.beginAccess(unbounded());
    EXPECT_FALSE(begun.has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.release_count, 0u);
    EXPECT_NE(lhal_hostharness::gpioHighMask & (1ULL << accessConfig().pin_cs), 0u);
    ASSERT_TRUE(accessor.beginAccess(unbounded()).has_value());
    EXPECT_TRUE(driver.bus_acquired);
    ASSERT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// A bounded Access after an unbounded one stuck with queued descriptors:
// the recovery gives the old hold back and the bounded Access takes none.
TEST(EspidfSpiMaster, BoundedAccessAfterStuckUnboundedDoesNotReacquire)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    driver.result_error_without_descriptor = ESP_OK;
    ASSERT_TRUE(driver.bus_acquired);

    ASSERT_TRUE(harness.accessor.beginAccess(bus::WaitFor::ms(10)).has_value());
    EXPECT_FALSE(driver.bus_acquired);
    EXPECT_EQ(driver.acquire_count, 1u);
    EXPECT_EQ(driver.release_count, 1u);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_EQ(driver.release_count, 1u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

// The recovery at the next begin drains what a stuck Access left; a CS that
// still cannot be raised fails the begin and gives the SDK bus back.
TEST(EspidfSpiMaster, RecoveryWithStuckCsAfterDrainGivesBackSdkBus)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    const std::array<uint8_t, 8> tx{0, 1, 2, 3, 4, 5, 6, 7};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {}).has_value());
    driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
    EXPECT_FALSE(harness.accessor.endAccess().has_value());
    driver.result_error_without_descriptor = ESP_OK;
    ASSERT_TRUE(driver.bus_acquired);

    lhal_hostharness::gpioFailLevelPin = accessConfig().pin_cs;
    lhal_hostharness::gpioFailLevel    = 1;
    const auto failed                  = harness.accessor.beginAccess(unbounded());
    lhal_hostharness::gpioFailLevelPin = -1;
    lhal_hostharness::gpioFailLevel    = -1;
    EXPECT_FALSE(failed.has_value());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_FALSE(driver.bus_acquired);
    ASSERT_TRUE(harness.accessor.beginAccess(unbounded()).has_value());
    EXPECT_TRUE(driver.bus_acquired);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
    EXPECT_EQ(driver.invalid_acquire_count, 0u);
    EXPECT_EQ(driver.invalid_release_count, 0u);
}

TEST(EspidfEspLcdSpiDisplay, AccessScopeSupportFollowsActiveMode)
{
    // Mode::EspLcd exposes NULL begin_access/end_access ops (no bus-holding scope).
    {
        EspLcdHarness h;
        auto disp = h.panel.handle();
        EXPECT_FALSE(disp.hasAccessScope());
        EXPECT_EQ(disp.raw.ops->begin_access, nullptr);
        EXPECT_EQ(disp.raw.ops->end_access, nullptr);
        bool consumed = false;
        EXPECT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.endAccess(&consumed), LHAL_IF_V2_OK);
        EXPECT_TRUE(consumed);
    }
    // Mode::Portable (triggered by custom init_cmds) delegates to PortableSpiDisplay
    // and exposes a real bus-holding Access scope.
    {
        PanelHarness base;
        base.panel.end();
        static constexpr uint8_t kCustomInit[] = {0xFFu};
        auto cfg =
            display::SpiPanelConfig::withDcPin(kLcdDc, kPanelW, kPanelH).setPinCs(kLcdCs).setTempAllocMaxBytes(4096u);
        cfg.init_cmds = kCustomInit;
        EspLcdSpiDisplay panel;
        ASSERT_EQ(panel.begin(spi::BusHandle{base.token}, cfg), LHAL_IF_V2_OK);
        auto disp = panel.handle();
        EXPECT_TRUE(disp.hasAccessScope());
        EXPECT_NE(disp.raw.ops->begin_access, nullptr);
        EXPECT_NE(disp.raw.ops->end_access, nullptr);
        ASSERT_EQ(disp.beginAccess(), LHAL_IF_V2_OK);
        bool consumed = false;
        EXPECT_EQ(disp.endAccess(&consumed), LHAL_IF_V2_OK);
        EXPECT_TRUE(consumed);
        panel.end();
    }
}

static void borrowAfterSpiCompletion(bool fail)
{
    DmaCapableScope dma;
    PanelHarness base;
    base.panel.end();
    static constexpr uint8_t no_init[] = {0xFFu};
    constexpr uint16_t kW              = 8u;
    constexpr uint16_t kH              = 3u;
    auto cfg                           = display::SpiPanelConfig::withDcPin(5, kW, kH).setPinCs(4);
    cfg.init_cmds                      = no_init;
    cfg.native_format                  = lhal_if_v2_pixel_format_rgb565_be();
    cfg.allocator                      = &base.alloc;
    cfg.temp_alloc_max_bytes           = 0u;

    display::PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi::BusHandle{base.token}, cfg), LHAL_IF_V2_OK);

    display::StripSession session{disp.handle(), display::StripSessionConfig{1u, 2u, cfg.native_format}};
    ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);
    ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
    for (unsigned i = 0; i < 2; ++i) {
        auto strip = session.borrow();
        ASSERT_TRUE(strip);
        std::memset(strip.data(), 0, kW * 2u);
        ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
    }

    // All blocks are leased. Only the first transfer is ready to reap.
    ASSERT_GE(base.driver.queued.size(), 2u);
    if (fail) {
        base.driver.next_result_error = ESP_ERR_INVALID_STATE;
    }
    base.driver.ready = 1u;
    base.driver.call_order.clear();
    auto last = session.borrow();
    if (fail) {
        EXPECT_FALSE(last);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_INVALID_ARGUMENT);
        return;
    }
    ASSERT_TRUE(last);
    EXPECT_EQ(last.y(), 2u);
    EXPECT_LT(callIndex(base.driver.call_order, "complete"), base.driver.call_order.size());
    EXPECT_EQ(callIndex(base.driver.call_order, "wait_result"), base.driver.call_order.size());
    std::memset(last.data(), 0, kW * 2u);
    EXPECT_EQ(last.commit(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
}

TEST(EspidfSpiMaster, StripSessionStuckSplitDmaSurvivesSessionDestruction)
{
    DmaCapableScope dma;
    PanelHarness h{nullptr, 0, 64};
    constexpr size_t bytes = kPanelW * 2u;
    {
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 3u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        auto first = session.borrow();
        ASSERT_TRUE(first);
        auto* data = static_cast<uint8_t*>(first.data());
        std::memset(data, 0xAB, bytes);
        ASSERT_EQ(first.commit(), LHAL_IF_V2_OK);
        ASSERT_EQ(h.driver.queued.size(), 2u);
        EXPECT_EQ(h.driver.queued[0]->tx_buffer, data);
        EXPECT_EQ(h.driver.queued[1]->tx_buffer, data + 64);
        // Leave both descriptors with the driver while the next strip is abandoned.
        h.driver.result_error_without_descriptor = ESP_ERR_INVALID_ARG;
        {
            auto dropped = session.borrow();
            ASSERT_TRUE(dropped);
        }
        EXPECT_EQ(session.finish(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    }
    h.panel.end();
    EXPECT_EQ(h.driver.queued.size(), 2u);
    h.driver.result_error_without_descriptor = ESP_OK;
    h.driver.transmitted.clear();
    ASSERT_TRUE(h.close().has_value());
    EXPECT_TRUE(h.driver.queued.empty());
    EXPECT_EQ(h.driver.transmitted, std::vector<uint8_t>(bytes, 0xAB));
    EXPECT_EQ(h.alloc.usedBlocks(), h.used);
}

TEST(EspidfSpiMaster, StripSessionPreservesCompletionErrorWhileOtherDmaDrains)
{
    DmaCapableScope dma;
    for (bool outstanding : {false, true}) {
        PanelHarness h;
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 4u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        for (unsigned i = 0; i < 2; ++i) {
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            std::memset(strip.data(), 0xA5, kPanelW * 2u);
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_GE(h.driver.queued.size(), 2u);
        auto third = session.borrow();
        ASSERT_TRUE(third);
        std::memset(third.data(), 0x5A, kPanelW * 2u);
        // Model a second producer that already owns its strip when DMA fails.
        display::StripSession::Strip fourth;
        if (outstanding) {
            fourth = session.borrow();
            ASSERT_TRUE(fourth);
            std::memset(fourth.data(), 0x33, kPanelW * 2u);
        }
        h.driver.next_result_error = ESP_ERR_INVALID_ARG;
        h.driver.ready             = 1;
        ASSERT_EQ(third.commit(), LHAL_IF_V2_OK);
        if (outstanding) {
            EXPECT_EQ(fourth.commit(), LHAL_IF_V2_INVALID_ARGUMENT);
        } else {
            EXPECT_FALSE(session.borrow());
        }
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_TRUE(h.driver.queued.empty());
    }
}

TEST(EspidfSpiMaster, StripSessionPreservesCompletionErrorAcrossFrames)
{
    DmaCapableScope dma;
    PanelHarness h;
    {
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 4u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 2}), LHAL_IF_V2_OK);
        for (unsigned i = 0; i < 2; ++i) {
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            std::memset(strip.data(), 0xAB, kPanelW * 2u);
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(h.driver.queued.size(), 2u);
        h.driver.next_result_error = ESP_ERR_INVALID_ARG;
        h.driver.ready             = 1u;
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(h.driver.queued.size(), 1u);
        EXPECT_EQ(session.beginFrame(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_TRUE(h.driver.queued.empty());
    }
    EXPECT_EQ(h.alloc.usedBlocks(), h.used);
}

TEST(EspidfSpiMaster, StripSessionRetriesWhenFullFrameQueueMakesProgress)
{
    DmaCapableScope dma;
    for (unsigned ready : {0u, 1u, 5u}) {
        PanelHarness h;
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 5u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);
        for (unsigned i = 0; i < 6; ++i) {
            if (i == 5) {
                // One active transfer, four queued frames. Wait only if
                // polling cannot free a slot.
                ASSERT_EQ(h.driver.queued.size(), 1u);
                h.driver.ready = ready;
                h.driver.call_order.clear();
            }
            ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
            if (i == 5) {
                const auto& calls = h.driver.call_order;
                EXPECT_EQ(std::count(calls.begin(), calls.end(), "wait_result"), ready == 0 ? 1 : 0);
            }
            auto strip = session.borrow();
            ASSERT_TRUE(strip);
            std::memset(strip.data(), static_cast<int>(i), kPanelW * 2u);
            ASSERT_EQ(strip.commit(), LHAL_IF_V2_OK);
            ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        }
        EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
        EXPECT_TRUE(h.driver.queued.empty());
        ASSERT_EQ(h.driver.transmitted.size(), 6u * (8u + kPanelW * 2u));
        for (unsigned i = 0; i < 6; ++i) {
            EXPECT_EQ(h.driver.transmitted[(i + 1) * (8u + kPanelW * 2u) - 1], i);
        }
    }
}

TEST(EspidfSpiMaster, StripSessionBorrowsPolledBlockWithoutWaitingForNextDma)
{
    borrowAfterSpiCompletion(false);
}

TEST(EspidfSpiMaster, StripSessionPreservesPolledDmaError)
{
    borrowAfterSpiCompletion(true);
}

TEST(EspidfSpiMaster, StripSessionSpiPipelineOddHeightOutOfOrderAndFinish)
{
    PanelHarness base;
    base.panel.end();
    static constexpr uint8_t no_init[] = {0xFFu};
    constexpr uint16_t kW              = 8u;
    constexpr uint16_t kH              = 5u;  // odd height, 1-row strips > pool_blocks=3
    auto cfg                           = display::SpiPanelConfig::withDcPin(5, kW, kH).setPinCs(4);
    cfg.init_cmds                      = no_init;
    cfg.native_format                  = lhal_if_v2_pixel_format_rgb565_be();
    cfg.allocator                      = &base.alloc;
    cfg.temp_alloc_max_bytes           = 0u;

    display::PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi::BusHandle{base.token}, cfg), LHAL_IF_V2_OK);

    const auto handle  = disp.handle();
    const auto* stream = static_cast<const display::detail::DeferredStreamExt*>(
        handle.queryExt(display::detail::kPrivateDeferredStreamExtId));
    ASSERT_NE(stream, nullptr);
    {
        display::StripSession legacy{handle, 1u, 3u};
        ASSERT_TRUE(legacy.valid());
        EXPECT_EQ(legacy.mode(), display::StripSession::Mode::GenericWriteRect);
    }
    const display::StripSessionConfig config{1u, 3u, cfg.native_format};
    {
        display::StripSession converted{handle,
                                        display::StripSessionConfig{1u, 3u, lhal_if_v2_pixel_format_rgb565_le()}};
        ASSERT_TRUE(converted.valid());
        EXPECT_EQ(converted.mode(), display::StripSession::Mode::GenericWriteRect);
    }
    display::StripSession session{handle, config};
    ASSERT_TRUE(session.valid());
    EXPECT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);
    EXPECT_EQ(session.stripCount(), kH);

    base.driver.transmitted.clear();
    base.driver.tx_lengths.clear();

    for (unsigned f = 0; f < 2u; ++f) {
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        // Borrow first two strips and commit them out of order (strip 1 before strip 0).
        auto s0 = session.borrow();
        auto s1 = session.borrow();
        ASSERT_TRUE(static_cast<bool>(s0) && static_cast<bool>(s1));
        EXPECT_EQ(s0.y(), 0u);
        EXPECT_EQ(s1.y(), 1u);
        std::memset(s0.data(), static_cast<uint8_t>(0x10u + f), kW * 2u);
        std::memset(s1.data(), static_cast<uint8_t>(0x20u + f), kW * 2u);
        EXPECT_EQ(s1.commit(), LHAL_IF_V2_OK);
        EXPECT_EQ(s0.commit(), LHAL_IF_V2_OK);
        while (auto s = session.borrow()) {
            std::memset(s.data(), static_cast<uint8_t>((s.y() + 1u) * 0x10u + f), kW * 2u);
            EXPECT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    }
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_TRUE(base.driver.queued.empty());
    EXPECT_FALSE(base.driver.bus_acquired);

    // Verify wire order: each frame emits CASET(4B) + PASET(4B) + kH*kW*2 pixel bytes in Y order.
    constexpr size_t kFramePixels = static_cast<size_t>(kH) * kW * 2u;
    constexpr size_t kFrameWire   = 8u + kFramePixels;
    ASSERT_EQ(base.driver.transmitted.size(), 2u * kFrameWire);
    for (unsigned f = 0; f < 2u; ++f) {
        const size_t pix_off = static_cast<size_t>(f) * kFrameWire + 8u;
        for (uint16_t y = 0; y < kH; ++y) {
            const uint8_t expected = static_cast<uint8_t>((y + 1u) * 0x10u + f);
            for (size_t b = 0; b < kW * 2u; ++b) {
                EXPECT_EQ(base.driver.transmitted[pix_off + y * kW * 2u + b], expected)
                    << "frame=" << f << " y=" << y << " b=" << b;
            }
        }
    }
    disp.end();
    const auto raw = handle.raw;
    EXPECT_EQ(handle.queryExt(display::detail::kPrivateDeferredStreamExtId), nullptr);
    EXPECT_EQ(stream->allocator(raw.ctx, raw.token), nullptr);
    EXPECT_FALSE(stream->pumpBusy(raw.ctx, raw.token));
    EXPECT_EQ(stream->lastError(raw.ctx, raw.token), LHAL_IF_V2_CLOSED);
    auto step = stream->waitStep(raw.ctx, raw.token);
    ASSERT_FALSE(step.has_value());
    EXPECT_EQ(step.error(), error::error_t::CLOSED);
    const uint8_t pixel[2]{};
    data::MemorySource source{data::ConstDataSpan{pixel, sizeof(pixel)}};
    EXPECT_EQ(stream->startStream(raw.ctx, raw.token, {0, 0, 1, 1}, source, sizeof(pixel)), LHAL_IF_V2_CLOSED);
    display::StripSession stale{handle, config};
    EXPECT_FALSE(stale.valid());
    EXPECT_EQ(stale.lastError(), LHAL_IF_V2_CLOSED);
}

TEST(EspidfSpiMaster, StripSessionSpiPipelinePartialCommitFinishDoesNotDeadlock)
{
    PanelHarness base;
    base.panel.end();
    static constexpr uint8_t no_init[] = {0xFFu};
    constexpr uint16_t kW              = 8u;
    constexpr uint16_t kH              = 4u;
    auto cfg                           = display::SpiPanelConfig::withDcPin(5, kW, kH).setPinCs(4);
    cfg.init_cmds                      = no_init;
    cfg.native_format                  = lhal_if_v2_pixel_format_rgb565_be();
    cfg.allocator                      = &base.alloc;
    cfg.temp_alloc_max_bytes           = 0u;

    display::PortableSpiDisplay disp;
    ASSERT_EQ(disp.begin(spi::BusHandle{base.token}, cfg), LHAL_IF_V2_OK);

    // Case 1: commit only strip 0, exit loop early, call endFrame() -> finish().
    {
        display::StripSession session{disp, /*strip_rows=*/1u, /*pool_blocks=*/3u};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        auto s0 = session.borrow();
        ASSERT_TRUE(static_cast<bool>(s0));
        std::memset(s0.data(), 0xAA, kW * 2u);
        EXPECT_EQ(s0.commit(), LHAL_IF_V2_OK);
        EXPECT_EQ(session.endFrame(), LHAL_IF_V2_BUFFER_UNDERFLOW);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_BUFFER_UNDERFLOW);
        EXPECT_TRUE(base.driver.queued.empty());
        EXPECT_FALSE(base.driver.bus_acquired);
    }

    // Case 2: commit only strip 0, skip endFrame(), destroy session directly.
    {
        display::StripSession session{disp, /*strip_rows=*/1u, /*pool_blocks=*/3u};
        ASSERT_TRUE(session.valid());
        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        auto s0 = session.borrow();
        ASSERT_TRUE(static_cast<bool>(s0));
        std::memset(s0.data(), 0x55, kW * 2u);
        EXPECT_EQ(s0.commit(), LHAL_IF_V2_OK);
        // Destructor calls finish() and must drain & release bus without hanging.
    }
    EXPECT_TRUE(base.driver.queued.empty());
    EXPECT_FALSE(base.driver.bus_acquired);
    disp.end();
}

TEST(EspidfSpiMaster, DeferredTxWaitStepAdvancesAndCompletes)
{
    Harness harness{accessConfig(), busConfig(), 0, 1u << 18, unbounded()};
    auto& driver = lhal_hostharness::fakeSpiMaster();
    std::array<uint8_t, 64> tx{};
    for (size_t i = 0; i < tx.size(); ++i) tx[i] = static_cast<uint8_t>(i);
    ASSERT_TRUE(harness.accessor.endAccess().has_value());

    bus::EndResult ending = bus::EndResult::notRun();
    ASSERT_TRUE(spi::detail::DeferredTx::begin(harness.accessor, /*deferred_tx=*/true, ending).has_value());
    data::MemorySource src{tx.data(), tx.size()};
    ASSERT_TRUE(harness.accessor.transfer(spi::TransferDesc{}, &src, tx.size(), nullptr, 0u).has_value());

    int steps = 0;
    for (;;) {
        auto stepped = spi::detail::DeferredTx::waitStep(harness.accessor);
        ASSERT_TRUE(stepped.has_value());
        ++steps;
        if (!stepped.value()) {
            break;
        }
        ASSERT_LT(steps, 16);
    }
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted.size(), tx.size());
    ASSERT_TRUE(harness.accessor.endAccess().has_value());
}

namespace {
size_t g_bounded_fallback_live = 0u;
size_t g_bounded_fallback_max  = 2u;

void* boundedFallbackAlloc(size_t size, memory::usage_t)
{
    if (g_bounded_fallback_live >= g_bounded_fallback_max) {
        return nullptr;
    }
    void* p = std::malloc(size);
    if (p != nullptr) {
        ++g_bounded_fallback_live;
    }
    return p;
}

void boundedFallbackFree(void* p)
{
    if (p != nullptr) {
        --g_bounded_fallback_live;
        std::free(p);
    }
}
}  // namespace

TEST(EspidfSpiMaster, FullDuplexFallbackReusesTwoBuffersAcrossSixSlots)
{
    lhal_hostharness::resetSpiMaster();
    auto& driver            = lhal_hostharness::fakeSpiMaster();
    g_bounded_fallback_live = 0u;
    g_bounded_fallback_max  = 2u;

    memory::FallbackOps ops{&boundedFallbackAlloc, &boundedFallbackFree};
    memory::Allocator alloc{ops};
    // Drain the temp pool so every bounce buffer must come from the 2-buffer fallback cap.
    std::vector<void*> held_pool;
    while (void* b = alloc.allocate(1u, memory::usage_t::Temp)) {
        if (g_bounded_fallback_live > 0u) {
            alloc.deallocate(b);
            break;
        }
        held_pool.push_back(b);
    }
    ASSERT_EQ(g_bounded_fallback_live, 0u);

    alignas(std::max_align_t) static unsigned char unused_handle[64];
    auto resources     = bus::LocalResourceContext{};
    resources.gpio     = reinterpret_cast<lhal::v2::gpio::GPIOGroup*>(unused_handle);
    resources.services = reinterpret_cast<lhal::v2::service::ServiceRunner*>(unused_handle);
    resources.memory   = &alloc;
    resources.lifetime = std::make_shared<int>(0);

    ProbeBus bus;
    bus.bindLocalResources(resources);
    ASSERT_TRUE(bus.init(busConfig()).has_value());
    auto acfg   = accessConfig();
    acfg.pin_cs = -1;
    spi::MasterAccessor accessor{bus, acfg};
    ASSERT_TRUE(accessor.beginAccess(unbounded()).has_value());

    // 4 full-duplex chunks of 1280 B (> polling threshold, rotates through slots 0..5)
    // must succeed with at most 2 fallback buffers allocated.
    constexpr size_t kLen = 1280u * 4u;
    std::vector<uint8_t> tx(kLen, 0x3Cu);
    std::vector<uint8_t> rx(kLen, 0x00u);
    const uint8_t first_rx = driver.next_rx_byte;
    auto r                 = accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    EXPECT_TRUE(r.has_value()) << (r.has_value() ? "" : error::toString(r.error()));
    EXPECT_LE(g_bounded_fallback_live, 2u);
    EXPECT_EQ(rx.front(), first_rx);
    EXPECT_EQ(rx.back(), static_cast<uint8_t>(first_rx + 3u));

    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_TRUE(bus.close().has_value());
    EXPECT_EQ(g_bounded_fallback_live, 0u);
    for (void* b : held_pool) alloc.deallocate(b);
}

TEST(EspidfSpiMaster, StripSessionBeginFramePumpsWhenEarlierGenerationQueued)
{
    DmaCapableScope dma;
    PanelHarness h;
    display::StripSession session{h.panel.handle(),
                                  display::StripSessionConfig{1u, 4u, lhal_if_v2_pixel_format_rgb565_be()}};
    ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);

    // Frame A (1 strip) starts immediately and stays active.
    ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
    auto a = session.borrow();
    ASSERT_TRUE(a);
    std::memset(a.data(), 0x11, kPanelW * 2u);
    ASSERT_EQ(a.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.driver.queued.size(), 1u);
    const size_t tx_before = h.driver.transmitted.size();

    // Frame B (1 strip) is committed while A is still active, so B waits unstarted.
    ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
    auto b = session.borrow();
    ASSERT_TRUE(b);
    std::memset(b.data(), 0x22, kPanelW * 2u);
    ASSERT_EQ(b.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.driver.queued.size(), 1u);

    // Complete A; C's beginFrame() has freeBlocks() == 2 and _spi_gen_count == 2 (> 1),
    // so it must pump and start B immediately.
    h.driver.ready = 1u;
    ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
    EXPECT_GT(h.driver.transmitted.size(), tx_before);
    EXPECT_EQ(h.driver.queued.size(), 1u);

    auto c = session.borrow();
    ASSERT_TRUE(c);
    std::memset(c.data(), 0x33, kPanelW * 2u);
    ASSERT_EQ(c.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_TRUE(h.driver.queued.empty());
}

TEST(EspidfSpiMaster, StripSessionBeginFramePumpsWhenActiveStreamHasUnleasedBytes)
{
    DmaCapableScope dma;
    PanelHarness h;
    display::StripSession session{h.panel.handle(),
                                  display::StripSessionConfig{1u, 9u, lhal_if_v2_pixel_format_rgb565_be()}};
    ASSERT_EQ(session.mode(), display::StripSession::Mode::SpiPipeline);

    ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 7}), LHAL_IF_V2_OK);
    for (int i = 0; i < 7; ++i) {
        auto s = session.borrow();
        ASSERT_TRUE(s);
        std::memset(s.data(), 0x40 + i, kPanelW * 2u);
        ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
    }
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    // 6 descriptors fill the SPI queue; the 7th strip stays unleased in StripRing.
    ASSERT_EQ(h.driver.queued.size(), 6u);

    // freeBlocks() == 2 and _spi_gen_count == 1 after beginFrame(), yet !allStreamBytesLeased(),
    // so beginFrame() must pump and refill the 7th strip immediately.
    h.driver.ready = 1u;
    ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
    EXPECT_EQ(h.driver.queued.size(), 6u);

    auto last = session.borrow();
    ASSERT_TRUE(last);
    std::memset(last.data(), 0x77, kPanelW * 2u);
    ASSERT_EQ(last.commit(), LHAL_IF_V2_OK);
    ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
    EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    EXPECT_TRUE(h.driver.queued.empty());
}

TEST(EspidfSpiMaster, StripSessionBeginFrameDefersPumpWhenFreeAndAllLeased)
{
    DmaCapableScope dma;
    {
        PanelHarness h;
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 4u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 2}), LHAL_IF_V2_OK);
        for (int i = 0; i < 2; ++i) {
            auto s = session.borrow();
            ASSERT_TRUE(s);
            std::memset(s.data(), 0x10 + i, kPanelW * 2u);
            ASSERT_EQ(s.commit(), LHAL_IF_V2_OK);
        }
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(h.driver.queued.size(), 2u);

        h.driver.ready = 2u;
        h.driver.call_order.clear();
        ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
        // Deferred: beginFrame() must not poll/reap when >= 2 blocks are free and all bytes are leased.
        EXPECT_EQ(h.driver.queued.size(), 2u);
        EXPECT_EQ(callIndex(h.driver.call_order, "complete"), h.driver.call_order.size());

        auto b = session.borrow();
        ASSERT_TRUE(b);
        std::memset(b.data(), 0x20, kPanelW * 2u);
        ASSERT_EQ(b.commit(), LHAL_IF_V2_OK);
        EXPECT_EQ(h.driver.queued.size(), 1u);
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
    }
    // Non-CLOSED tail error on the previous frame is surfaced on the next commit().
    {
        PanelHarness h;
        display::StripSession session{h.panel.handle(),
                                      display::StripSessionConfig{1u, 4u, lhal_if_v2_pixel_format_rgb565_be()}};
        ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
        auto a = session.borrow();
        ASSERT_TRUE(a);
        std::memset(a.data(), 0x30, kPanelW * 2u);
        ASSERT_EQ(a.commit(), LHAL_IF_V2_OK);
        ASSERT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        ASSERT_EQ(h.driver.queued.size(), 1u);

        h.driver.next_result_error = ESP_ERR_INVALID_ARG;
        h.driver.ready             = 1u;
        ASSERT_EQ(session.beginFrame({0, 0, kPanelW, 1}), LHAL_IF_V2_OK);
        auto b = session.borrow();
        ASSERT_TRUE(b);
        std::memset(b.data(), 0x31, kPanelW * 2u);
        EXPECT_EQ(b.commit(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_INVALID_ARGUMENT);
        EXPECT_TRUE(h.driver.queued.empty());
    }
}

TEST(EspidfSpiMaster, AdvanceTransferSkipsFillQueueWhenRemainingZero)
{
    Harness harness;
    auto& driver = lhal_hostharness::fakeSpiMaster();
    driver.ready = 0u;

    // TX-only transfer above polling threshold: queues DMA with remaining == 0.
    std::vector<uint8_t> tx(1024u, 0xA5u);
    auto r = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(r.has_value());
    ASSERT_EQ(driver.queued.size(), 1u);
    driver.ready = 1u;
    EXPECT_FALSE(harness.accessor.transferBusy());
    EXPECT_TRUE(driver.queued.empty());
    EXPECT_EQ(driver.transmitted.size(), tx.size());

    // Error during collect with remaining == 0 is still reported cleanly.
    driver.ready = 0u;
    auto r2      = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {});
    ASSERT_TRUE(r2.has_value());
    ASSERT_EQ(driver.queued.size(), 1u);
    driver.next_result_error = ESP_ERR_INVALID_ARG;
    driver.ready             = 1u;
    EXPECT_FALSE(harness.accessor.transferBusy());
    auto last = harness.accessor.getLastTransferStatus();
    ASSERT_TRUE(last.has_value());
    EXPECT_EQ(last->error, error::error_t::INVALID_ARGUMENT);

    // Next transfer consumes the deferred completion error first.
    std::vector<uint8_t> rx(tx.size(), 0u);
    driver.next_result_error = ESP_OK;
    driver.ready             = 16u;
    auto r3 = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_FALSE(r3.has_value());
    EXPECT_EQ(r3.error(), error::error_t::INVALID_ARGUMENT);

    // Subsequent TX/RX transfer still completes normally.
    auto r4 = harness.accessor.transfer(spi::TransferDesc{}, {tx.data(), tx.size()}, {rx.data(), rx.size()});
    ASSERT_TRUE(r4.has_value());
    EXPECT_TRUE(harness.accessor.endAccess().has_value());
}

TEST(EspidfSpiMaster, SharedMisoDcPinStaysInputWhenIdleAndReleasesOnEndAccess)
{
    constexpr int kShared         = 35;
    constexpr int kNonSharedDc    = 15;
    const uint64_t shared_bit     = 1ULL << static_cast<unsigned>(kShared);
    const uint64_t non_shared_bit = 1ULL << static_cast<unsigned>(kNonSharedDc);

    // 1. BusConfig with pin_dc == pin_miso must leave the pin as input at init().
    lhal_hostharness::resetSpiMaster();
    lhal_hostharness::gpioLevelTrace     = {};
    lhal_hostharness::gpioConfiguredMask = 0;
    lhal_hostharness::gpioHighMask       = 0;
    struct HookGuard {
        ~HookGuard()
        {
            lhal_hostharness::gpioDirectionHook = nullptr;
        }
    } hook_guard;
    lhal_hostharness::gpioDirectionHook = [](int pin, gpio_mode_t mode) {
        if (pin != kShared) return;
        if (mode == GPIO_MODE_INPUT) {
            lhal_hostharness::fakeSpiMaster().call_order.emplace_back("gpio_set_direction:in");
        } else if (mode == GPIO_MODE_INPUT_OUTPUT) {
            lhal_hostharness::fakeSpiMaster().call_order.emplace_back("gpio_set_direction:inout");
        }
    };
    auto& driver = lhal_hostharness::fakeSpiMaster();
    ProbeBus bus;
    ASSERT_TRUE(bus.init(busConfig().setPinMiso(kShared).setPinDc(kShared)).has_value());
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfigCalledMask & shared_bit, 0u);

    // 2. Active DcMode::Pin Access with unbounded wait holds the SDK bus and
    //    switches the shared pin to output via gpio_set_direction (preserving pulls).
    spi::MasterAccessConfig acc_cfg = accessConfig().setupWithPinDc(kShared);
    ProbeAccessor acc{bus, acc_cfg};
    ASSERT_TRUE(acc.beginAccess(bus::WaitForever{}).has_value());
    EXPECT_NE(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfigCalledMask & shared_bit, 0u);

    spi::TransferDesc desc{};
    desc.command_bytes = 1;
    desc.command       = 0x2C;
    desc.data_dc_level = 1;
    const std::array<uint8_t, 4> tx{1, 2, 3, 4};
    ASSERT_TRUE(acc.transfer(desc, {tx.data(), tx.size()}, {}).has_value());

    // 3. endAccess() restores the shared pin to GPIO_MODE_INPUT strictly before
    //    releasing the SDK bus (prevents dual-core push-pull contention).
    driver.call_order.clear();
    ASSERT_TRUE(acc.endAccess().has_value());
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfigCalledMask & shared_bit, 0u);
    const auto dir_in_idx  = callIndex(driver.call_order, "gpio_set_direction:in");
    const auto release_idx = callIndex(driver.call_order, "spi_device_release_bus");
    ASSERT_LT(dir_in_idx, driver.call_order.size());
    ASSERT_LT(release_idx, driver.call_order.size());
    EXPECT_LT(dir_in_idx, release_idx);

    // 4. A subsequent Access re-configures it to output and releases it again.
    driver.call_order.clear();
    ASSERT_TRUE(acc.beginAccess(bus::WaitForever{}).has_value());
    EXPECT_NE(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfigCalledMask & shared_bit, 0u);
    ASSERT_TRUE(acc.transfer(desc, {tx.data(), tx.size()}, {}).has_value());
    ASSERT_TRUE(acc.endAccess().has_value());
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    EXPECT_LT(callIndex(driver.call_order, "gpio_set_direction:in"),
              callIndex(driver.call_order, "spi_device_release_bus"));
    EXPECT_FALSE(lhal_hostharness::gpioLevelTrace.direct_write_to_unconfigured_pin);

    // 5. A non-shared D/C accessor on the same bus keeps its D/C output
    //    configured across endAccess() while the shared pin stays input.
    spi::MasterAccessConfig non_shared_cfg = accessConfig().setupWithPinDc(kNonSharedDc);
    ProbeAccessor non_shared_acc{bus, non_shared_cfg};
    ASSERT_TRUE(non_shared_acc.beginAccess(bus::WaitForever{}).has_value());
    EXPECT_NE(lhal_hostharness::gpioConfiguredMask & non_shared_bit, 0u);
    EXPECT_NE(lhal_hostharness::gpioConfigCalledMask & non_shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
    ASSERT_TRUE(non_shared_acc.endAccess().has_value());
    EXPECT_NE(lhal_hostharness::gpioConfiguredMask & non_shared_bit, 0u);
    EXPECT_EQ(lhal_hostharness::gpioConfiguredMask & shared_bit, 0u);
}
