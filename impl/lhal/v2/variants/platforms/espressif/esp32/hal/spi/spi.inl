// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_SPI_INL
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_SPI_INL

#include "lhal/v2/variants/platforms/espressif/esp32/hal/spi/spi.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER && LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED && \
    LHAL_CONFIG_PLATFORM_ESP32_SPI

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_intr_alloc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <soc/interrupts.h>
#include <soc/soc.h>
#include <soc/soc_caps.h>
#if defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(REG_SPI_BASE)
// ESP-IDF 5.0 soc/esp32s3/include/soc/spi_reg.h references REG_SPI_BASE(i)
// before soc/soc.h defined it (added in 5.1).
#define REG_SPI_BASE(i) (((i) >= 2) ? (DR_REG_SPI2_BASE + ((i) - 2) * 0x1000) : (0))
#endif
#include <soc/spi_reg.h>
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#if __has_include(<soc/gdma_channel.h>)
#include <soc/gdma_channel.h>
#elif __has_include(<hal/gdma_channel.h>)
#include <hal/gdma_channel.h>
#endif
#if __has_include(<hal/gdma_ll.h>)
#include <hal/gdma_ll.h>
#endif
#include <soc/gdma_reg.h>
#include <soc/gdma_struct.h>
#endif
#if __has_include(<esp_memory_utils.h>)
#include <esp_memory_utils.h>
#define LHAL_ESP32_SPI_DMA_PTR_CHECK 1
#elif __has_include(<soc/soc_memory_types.h>)
#include <soc/soc_memory_types.h>
#define LHAL_ESP32_SPI_DMA_PTR_CHECK 1
#endif
#if __has_include(<hal/gpio_ll.h>)
#include <hal/gpio_ll.h>
#define LHAL_ESP32_SPI_DC_LL_WRITE 1
#endif

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <utility>

namespace lhal::v2::spi {

struct Esp32SpiHwRegs {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    int gdma_ch                    = -1;
    int intr_core                  = -1;
    volatile uint32_t* misc_reg    = nullptr;
    volatile uint32_t* dma_int_ena = nullptr;
    volatile uint32_t* out_conf0   = nullptr;
    volatile uint32_t* out_link    = nullptr;
    volatile uint32_t* out_status  = nullptr;
    volatile uint32_t* out_int_ena = nullptr;
    volatile uint32_t* out_int_raw = nullptr;
    volatile uint32_t* out_int_clr = nullptr;
#elif defined(CONFIG_IDF_TARGET_ESP32)
    int intr_src                       = -1;
    int intr_core                      = -1;
    volatile uint32_t* user1_reg       = nullptr;
    volatile uint32_t* user2_reg       = nullptr;
    volatile uint32_t* pin_reg         = nullptr;
    volatile uint32_t* out_link_reg    = nullptr;
    volatile uint32_t* dma_rstatus_reg = nullptr;
    volatile uint32_t* slave_reg       = nullptr;
#endif
};

namespace {
namespace impl_esp32_spi {

constexpr uint32_t kMaxFifoTxBytes = 64u;
// Bounded spin budgets (CPU cycles at 240 MHz: 2400 ~= 10 us, 2400000 ~= 10 ms).
constexpr uint32_t kMaxIsrSpinCycles  = 2400u;
constexpr uint32_t kMaxTaskSpinCycles = 2400000u;
constexpr uint32_t kMaxQuiesceWaitMs  = 2000u;

inline volatile uint32_t* regPtr(uint32_t addr)
{
    return reinterpret_cast<volatile uint32_t*>(addr);
}

inline uint32_t readCcount()
{
    uint32_t c = 0;
    asm volatile("rsr %0, ccount" : "=a"(c));
    return c;
}

inline bool waitMaskClearBounded(volatile uint32_t* reg, uint32_t mask, uint32_t max_cycles)
{
    if ((*reg & mask) == 0u) {
        return true;
    }
    const uint32_t t0 = readCcount();
    while ((*reg & mask) != 0u) {
        if (static_cast<uint32_t>(readCcount() - t0) >= max_cycles) {
            return false;
        }
    }
    return true;
}

inline error::error_t mapEspErr(::esp_err_t err)
{
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}

inline size_t minSize(size_t a, size_t b)
{
    return a < b ? a : b;
}

inline uint8_t metaByte(uint32_t value, uint8_t index, uint8_t bytes)
{
    const uint8_t shift = static_cast<uint8_t>((bytes - 1u - index) * 8u);
    return static_cast<uint8_t>(value >> shift);
}

inline bool txLeaseIsDmaCapable(const void* ptr, size_t len)
{
#if defined(LHAL_ESP32_SPI_DMA_PTR_CHECK)
    if (ptr == nullptr || len == 0u || !::esp_ptr_dma_capable(ptr)) {
        return false;
    }
    const auto addr = reinterpret_cast<uintptr_t>(ptr);
    return (addr & 3u) == 0u;
#else
    (void)ptr;
    (void)len;
    return false;
#endif
}
#if defined(LHAL_ESP32_SPI_DMA_PTR_CHECK)
#undef LHAL_ESP32_SPI_DMA_PTR_CHECK
#endif

inline result_t<void> setDcLevel(bool configured, types::gpio_number_t dc_pin, int8_t level)
{
    if (level < 0 || dc_pin < 0) return {};
#if defined(LHAL_ESP32_SPI_DC_LL_WRITE)
    if (configured) {
        ::gpio_ll_set_level(&::GPIO, static_cast<::gpio_num_t>(dc_pin), level != 0 ? 1u : 0u);
        return {};
    }
#else
    (void)configured;
#endif
    const auto mapped = mapEspErr(::gpio_set_level(static_cast<::gpio_num_t>(dc_pin), level != 0 ? 1 : 0));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    return {};
}
#if defined(LHAL_ESP32_SPI_DC_LL_WRITE)
#undef LHAL_ESP32_SPI_DC_LL_WRITE
#endif

inline uint32_t freqToClockDiv(uint32_t hz)
{
    // Computed directly from SPI register field macros instead of including
    // <hal/spi_ll.h>, which fails under C++ on ESP-IDF 5.0/5.1 ESP32-S3
    // (FLAG_ATTR expanded inside extern "C").
    const int fapb = APB_CLK_FREQ;
    const int req  = (hz > static_cast<uint32_t>(fapb)) ? fapb : ((hz == 0u) ? 1 : static_cast<int>(hz));
    if (req > ((fapb / 4) * 3)) {
        return SPI_CLK_EQU_SYSCLK;
    }
    constexpr int kMaxPre = static_cast<int>(SPI_CLKDIV_PRE_V) + 1;
    int best_n            = -1;
    int best_pre          = 1;
    int best_err          = 0;
    for (int n = 2; n <= 64; ++n) {
        int pre = ((fapb / n) + (req / 2)) / req;
        if (pre <= 0) {
            pre = 1;
        } else if (pre > kMaxPre) {
            pre = kMaxPre;
        }
        const int eff = fapb / (pre * n);
        const int err = (eff >= req) ? (eff - req) : (req - eff);
        if (best_n == -1 || err <= best_err) {
            best_err = err;
            best_n   = n;
            best_pre = pre;
        }
    }
    int h = (128 * best_n + 127) / 256;
    if (h <= 0) {
        h = 1;
    }
    return (static_cast<uint32_t>(best_pre - 1) << SPI_CLKDIV_PRE_S) |
           (static_cast<uint32_t>(best_n - 1) << SPI_CLKCNT_N_S) | (static_cast<uint32_t>(h - 1) << SPI_CLKCNT_H_S) |
           (static_cast<uint32_t>(best_n - 1) << SPI_CLKCNT_L_S);
}

template <typename StateT>
inline uint32_t cachedFreqToClockDiv(StateT* st, uint32_t hz)
{
    if (st->cached_clk_freq != hz || st->cached_clk_freq == 0u) {
        st->cached_clk_div  = freqToClockDiv(hz);
        st->cached_clk_freq = hz;
    }
    return st->cached_clk_div;
}

#if LHAL_DETAIL_ESP32_SPI_DUAL_CORE
inline bool isCallerPinnedToCore(int want_core)
{
#if defined(CONFIG_FREERTOS_SMP) && CONFIG_FREERTOS_SMP
    const UBaseType_t mask = ::vTaskCoreAffinityGet(nullptr);
    return mask == (static_cast<UBaseType_t>(1u) << want_core);
#elif defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    return ::xTaskGetCoreID(nullptr) == want_core;
#else
    return ::xTaskGetAffinity(nullptr) == want_core;
#endif
}

struct PinnedIntrAllocCtx {
    esp_err_t (*fn)(void*);
    void* arg;
    ::SemaphoreHandle_t done_sem;
    void* pocket;
    esp_err_t err;
};

static void pinnedIntrAllocTask(void* arg)
{
    auto* ctx = static_cast<PinnedIntrAllocCtx*>(arg);
    if (ctx->pocket != nullptr) {
        ::heap_caps_free(ctx->pocket);
        ctx->pocket = nullptr;
    }
    ctx->err = ctx->fn(ctx->arg);
    ::xSemaphoreGive(ctx->done_sem);
    ::vTaskDelete(nullptr);
}

inline esp_err_t runIntrAllocOnCore(int want_core, ::SemaphoreHandle_t done_sem, esp_err_t (*fn)(void*), void* arg)
{
    if (isCallerPinnedToCore(want_core)) {
        return fn(arg);
    }
    // Never run esp_intr_alloc() inside esp_ipc_call_blocking(): on ESP32
    // CONFIG_ESP_IPC_TASK_STACK_SIZE defaults to 1024 B, and intr_alloc.c
    // logs ESP_LOGE (vprintf) when intr == -1, overflowing the IPC stack
    // into the heap. Use a short-lived pinned task with 3072 B stack.
    // Best-effort: reserve a small internal pocket before creating the
    // temporary task and free it inside the task right before esp_intr_alloc()
    // so TLSF is less likely to strand persistent descriptors from a first
    // non-shared allocation behind the task stack/TCB in a small internal DRAM
    // region. On task-creation OOM the pocket is dropped and retried once to
    // preserve availability.
    constexpr size_t kIntrAllocPocketBytes = 256u;
    void* pocket = ::heap_caps_malloc(kIntrAllocPocketBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    (void)::xSemaphoreTake(done_sem, 0);
    PinnedIntrAllocCtx ctx{fn, arg, done_sem, pocket, ESP_FAIL};
    UBaseType_t prio = ::uxTaskPriorityGet(nullptr);
    if (prio < 1u) {
        prio = 1u;
    }
    BaseType_t created =
        ::xTaskCreatePinnedToCore(&pinnedIntrAllocTask, "lhal_intr", 3072u, &ctx, prio, nullptr, want_core);
    if (created != pdPASS && ctx.pocket != nullptr) {
        ::heap_caps_free(ctx.pocket);
        ctx.pocket = nullptr;
        created = ::xTaskCreatePinnedToCore(&pinnedIntrAllocTask, "lhal_intr", 3072u, &ctx, prio, nullptr, want_core);
    }
    if (created != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    (void)::xSemaphoreTake(done_sem, portMAX_DELAY);
    return ctx.err;
}
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include "hw_s3.inl"
#elif defined(CONFIG_IDF_TARGET_ESP32)
#include "hw_esp32.inl"
#endif

}  // namespace impl_esp32_spi
}  // namespace

struct Bus_esp32::RegState {
    static constexpr size_t kSlotCount = 6;
    static constexpr size_t kMaxDescs  = 9;  // ceil(32704 / 4092) = 8, +1 headroom

    struct Slot {
        dma_descriptor_t descs[kMaxDescs]{};
        data::detail::DmaLease lease{};
        data::Source* lease_source = nullptr;
        size_t len                 = 0;
        data::detail::DetachedDmaStorage detached{};
    };

    Slot slots[kSlotCount]{};
    portMUX_TYPE mux           = portMUX_INITIALIZER_UNLOCKED;
    SemaphoreHandle_t done_sem = nullptr;
    intr_handle_t intr         = nullptr;
    uint32_t spi_port          = 0;

    volatile uint32_t* cmd_reg      = nullptr;
    volatile uint32_t* user_reg     = nullptr;
    volatile uint32_t* ctrl_reg     = nullptr;
    volatile uint32_t* clock_reg    = nullptr;
    volatile uint32_t* dma_conf_reg = nullptr;
    volatile uint32_t* dlen_reg     = nullptr;
    volatile uint32_t* w0_reg       = nullptr;
    Esp32SpiHwRegs hw{};

    detail_esp32_spi::FastRingState ring{};
    detail_esp32_spi::SavedSdkRegs saved{};
    detail_esp32_spi::FastStats stats{};

    uint32_t cached_clk_freq = 0u;
    uint32_t cached_clk_div  = 0u;

    data::Source* tx_src = nullptr;
    size_t tx_remaining  = 0;
    bool dma_used        = false;
    bool stream_failed   = false;
    error::error_t err   = error::error_t::OK;
};

namespace {
inline bool launchHwLocked(Bus_esp32::RegState* st, uint32_t max_cycles = impl_esp32_spi::kMaxIsrSpinCycles)
{
    return impl_esp32_spi::launchHwImpl(st, max_cycles);
}
}  // namespace

detail_esp32_spi::FastStats Bus_esp32::fastStats() const
{
    if (_reg == nullptr) {
        return {};
    }
    portENTER_CRITICAL(&_reg->mux);
    const auto copy = _reg->stats;
    portEXIT_CRITICAL(&_reg->mux);
    return copy;
}

void Bus_esp32::resetFastStats()
{
    if (_reg == nullptr) {
        return;
    }
    portENTER_CRITICAL(&_reg->mux);
    _reg->stats = {};
    portEXIT_CRITICAL(&_reg->mux);
}

int Bus_esp32::intrCore() const
{
    if (_reg == nullptr) {
        return -1;
    }
    return _reg->hw.intr_core;
}

size_t Bus_esp32::regStateSize() noexcept
{
    return sizeof(RegState);
}

bool Bus_esp32::_regIdle() const
{
    return _reg == nullptr || _reg->ring.isStreamIdle(_reg->tx_remaining);
}

void Bus_esp32::_regClearStream()
{
    if (_reg == nullptr) {
        return;
    }
    _reg->tx_src         = nullptr;
    _reg->tx_remaining   = 0;
    _reg->stream_failed  = false;
    _reg->err            = error::error_t::OK;
    _reg->ring.tx_stream = false;
}

void Bus_esp32::_regFailStream(error::error_t err)
{
    _regDetachLeases();
    if (_reg != nullptr && !_reg->stream_failed) {
        _reg->stream_failed = true;
        _reg->err           = err;
        _reg->tx_src        = nullptr;
        _reg->tx_remaining  = 0;
    }
}

void Bus_esp32::_regDetachLeases()
{
    if (_reg == nullptr) {
        return;
    }
    auto* st = _reg;
    struct PendingDetach {
        uint32_t seq                 = 0;
        data::Source* lease_source   = nullptr;
        data::detail::DmaLease lease = {};
        data::detail::DetachedDmaStorage detached{};
    };
    PendingDetach pending[RegState::kSlotCount]{};
    size_t count = 0;

    // Snapshot and clear slot lease ownership inside the ISR-shared lock
    // (newest-first per data.hpp contract so shared DMA run storage attaches
    // to the latest lease, whose DMA finishes last), then run detachDmaLease()
    // outside because BlockSource may allocate/memcpy.
    portENTER_CRITICAL(&st->mux);
    uint32_t n = st->ring.inFlightCount();
    if (n > RegState::kSlotCount) {
        n = RegState::kSlotCount;
    }
    while (n-- > 0u) {
        const uint32_t seq = st->ring.reap_head + n;
        auto& slot         = st->slots[seq % RegState::kSlotCount];
        if (slot.lease_source != nullptr) {
            pending[count].seq          = seq;
            pending[count].lease_source = slot.lease_source;
            pending[count].lease        = slot.lease;
            slot.lease_source           = nullptr;
            slot.lease                  = {};
            ++count;
        }
    }
    portEXIT_CRITICAL(&st->mux);

    for (size_t i = 0; i < count; ++i) {
        pending[i].detached = data::detail::SourceZeroCopy::detachDmaLease(*pending[i].lease_source, pending[i].lease);
    }

    if (count == 0u) {
        return;
    }
    portENTER_CRITICAL(&st->mux);
    for (size_t i = 0; i < count; ++i) {
        const uint32_t seq = pending[i].seq;
        const bool in_flight =
            static_cast<int32_t>(seq - st->ring.reap_head) >= 0 && static_cast<int32_t>(st->ring.tail - seq) > 0;
        if (in_flight) {
            auto& slot    = st->slots[seq % RegState::kSlotCount];
            slot.detached = std::move(pending[i].detached);
        }
    }
    portEXIT_CRITICAL(&st->mux);

    for (size_t i = 0; i < count; ++i) {
        pending[i].detached.reclaim();
    }
}

bool Bus_esp32::_regPollHwLocked()
{
    auto* st = _reg;
    if (!st->ring.hw_running) {
        if (st->ring.hw_head != st->ring.tail) {
            st->ring.spin_handoff_pending = false;
            (void)launchHwLocked(st);
            return true;
        }
        return false;
    }
    if ((*st->cmd_reg & SPI_USR) != 0u) {
        return false;
    }
    bool int_was_enabled = false;
    bool eof_raw         = false;
    impl_esp32_spi::readAndClearPollStatus(st->hw, int_was_enabled, eof_raw);
    if (!st->ring.onPollCheck(true, int_was_enabled, eof_raw, st->stats)) {
        return false;
    }
    if (st->ring.hw_head != st->ring.tail) {
        (void)launchHwLocked(st);
    }
    return true;
}

bool Bus_esp32::_regCollect(bool blocking, uint32_t timeout_ms)
{
    if (_reg == nullptr) {
        return false;
    }
    auto* st              = _reg;
    const TickType_t base = ::xTaskGetTickCount();
    const TickType_t span = pdMS_TO_TICKS(timeout_ms);
    portENTER_CRITICAL(&st->mux);
    (void)_regPollHwLocked();
    while (blocking && st->ring.reap_head == st->ring.hw_head &&
           (st->ring.hw_running || st->ring.hw_head != st->ring.tail)) {
        const TickType_t elapsed = ::xTaskGetTickCount() - base;
        if (elapsed >= span) {
            st->ring.waiter = false;
            ++st->stats.wait_timeouts;
            portEXIT_CRITICAL(&st->mux);
            return false;
        }
        const TickType_t rem = span - elapsed;
        if (st->ring.spin_handoff_pending) {
            portEXIT_CRITICAL(&st->mux);
            ::vTaskDelay(1);
            portENTER_CRITICAL(&st->mux);
            (void)_regPollHwLocked();
            continue;
        }
        st->ring.waiter = true;
        impl_esp32_spi::updateIntLocked(st->hw, st->ring);
        portEXIT_CRITICAL(&st->mux);
        if (::xSemaphoreTake(st->done_sem, rem) == pdFALSE) {
            portENTER_CRITICAL(&st->mux);
            st->ring.waiter = false;
            (void)_regPollHwLocked();
            if (st->ring.reap_head == st->ring.hw_head && (st->ring.hw_running || st->ring.hw_head != st->ring.tail)) {
                ++st->stats.wait_timeouts;
                portEXIT_CRITICAL(&st->mux);
                return false;
            }
            continue;
        }
        portENTER_CRITICAL(&st->mux);
        st->ring.waiter = false;
        (void)_regPollHwLocked();
    }
    if (st->ring.reap_head != st->ring.hw_head) {
        auto& slot                           = st->slots[st->ring.reap_head % RegState::kSlotCount];
        data::detail::DmaLease ls            = slot.lease;
        data::Source* src                    = slot.lease_source;
        const size_t len                     = slot.len;
        data::detail::DetachedDmaStorage det = std::move(slot.detached);
        slot.lease_source                    = nullptr;
        slot.lease                           = {};
        slot.len                             = 0;
        slot.detached                        = {};
        ++st->ring.reap_head;
        portEXIT_CRITICAL(&st->mux);

        det.reclaim();
        addTransferTotalsTx(len);
        if (src != nullptr) {
            data::detail::SourceZeroCopy::releaseDmaLease(*src, ls, true);
        }
        return true;
    }
    portEXIT_CRITICAL(&st->mux);
    return false;
}

result_t<void> Bus_esp32::_regFillQueue(bool have_prefetched, data::detail::DmaLease prefetched)
{
    using namespace impl_esp32_spi;
    auto* st = _reg;
    detail::TransferProgressScope progress{advancingTransferRef()};
    bool use_prefetched = have_prefetched;
    while (st->ring.inFlightCount() < RegState::kSlotCount && st->tx_remaining > 0) {
        const size_t cap = minSize(st->tx_remaining, maxZeroCopyChunk());
        if (!use_prefetched && st->tx_src->eof()) {
            st->tx_remaining = 0;
            return {};
        }
        auto lease     = use_prefetched ? prefetched : data::detail::SourceZeroCopy::acquireDmaLease(*st->tx_src, cap);
        use_prefetched = false;
        if (lease.ptr != nullptr && lease.len > 0 && lease.len <= cap && txLeaseIsDmaCapable(lease.ptr, lease.len)) {
#ifdef DMA_DESCRIPTOR_BUFFER_MAX_SIZE_4B_ALIGNED
            constexpr size_t kMaxDesc = DMA_DESCRIPTOR_BUFFER_MAX_SIZE_4B_ALIGNED;
#else
            constexpr size_t kMaxDesc = DMA_DESCRIPTOR_BUFFER_MAX_SIZE & ~static_cast<size_t>(3u);
#endif
            const size_t desc_need = (lease.len + kMaxDesc - 1u) / kMaxDesc;
            if (desc_need == 0u || desc_need > RegState::kMaxDescs) {
                data::detail::SourceZeroCopy::releaseDmaLease(*st->tx_src, lease, false);
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            auto& slot    = st->slots[st->ring.tail % RegState::kSlotCount];
            const auto* p = static_cast<const uint8_t*>(lease.ptr);
            size_t rem    = lease.len;
            for (size_t i = 0; i < desc_need; ++i) {
                const size_t chunk  = (rem > kMaxDesc) ? kMaxDesc : rem;
                auto& d             = slot.descs[i];
                d.dw0.size          = static_cast<uint32_t>(chunk);
                d.dw0.length        = static_cast<uint32_t>(chunk);
                d.dw0.reversed24_27 = 0;
                d.dw0.err_eof       = 0;
                d.dw0.reserved29    = 0;
                d.dw0.suc_eof       = (i + 1u == desc_need) ? 1u : 0u;
                d.dw0.owner         = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
                d.buffer            = const_cast<uint8_t*>(p);
                d.next              = (i + 1u == desc_need) ? nullptr : &slot.descs[i + 1u];
                p += chunk;
                rem -= chunk;
            }
            slot.lease        = lease;
            slot.lease_source = st->tx_src;
            slot.len          = lease.len;
            asm volatile("" ::: "memory");

            portENTER_CRITICAL(&st->mux);
            ++st->ring.tail;
            st->tx_remaining -= lease.len;
            (void)_regPollHwLocked();
            if (!st->ring.hw_running && st->ring.hw_head != st->ring.tail) {
                (void)launchHwLocked(st);
            } else {
                updateIntLocked(st->hw, st->ring);
            }
            portEXIT_CRITICAL(&st->mux);
            continue;
        }
        if (lease.ptr != nullptr) {
            data::detail::SourceZeroCopy::releaseDmaLease(*st->tx_src, lease, false);
        }
        // When DMA is already in flight on a deferred source, skip the empty
        // peek()/awaitsRefill() round-trip and return to let the caller proceed.
        if (lease.ptr == nullptr && (st->ring.inFlightCount() != 0u || st->ring.hw_running) && !st->tx_src->eof() &&
            !st->tx_src->closed() && data::detail::SourceReadiness::awaitsRefill(*st->tx_src)) {
            return {};
        }
        auto peeked = st->tx_src->peek(cap);
        if (!peeked.has_value()) {
            return lhal::v2::make_unexpected(peeked.error());
        }
        const size_t avail = minSize(peeked->size, cap);
        if (avail == 0u) {
            const bool awaits = data::detail::SourceReadiness::awaitsRefill(*st->tx_src);
            switch (detail_esp32_spi::classifyEmptySource(st->tx_src->eof(), st->tx_src->closed(), awaits)) {
                case detail_esp32_spi::EmptyLeaseAction::NaturalEof:
                    st->tx_remaining = 0;
                    return {};
                case detail_esp32_spi::EmptyLeaseAction::AwaitRefill:
                    return {};
                case detail_esp32_spi::EmptyLeaseAction::Underflow:
                    return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
        }
        // Non-DMA bytes (2nd+ chunk or deferred source): wait for in-flight DMA
        // to drain, then push via FIFO without leaving fast mode mid-stream.
        if (st->ring.inFlightCount() != 0u || st->ring.hw_running) {
            return {};
        }
        alignas(4) uint8_t buf[kMaxFifoTxBytes]{};
        const size_t n = minSize(avail, kMaxFifoTxBytes);
        for (size_t i = 0; i < n; ++i) {
            buf[i] = peeked->data[i];
        }
        auto adv = st->tx_src->advance(n);
        if (!adv.has_value()) {
            return lhal::v2::make_unexpected(adv.error());
        }
        if (!waitMaskClearBounded(st->cmd_reg, SPI_USR, kMaxTaskSpinCycles)) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        if (st->dma_used) {
            disableDmaForFifo(st->dma_conf_reg, st->hw);
            st->dma_used = false;
        }
        const size_t nword = (n + 3u) >> 2;
        for (size_t i = 0; i < nword; ++i) {
            uint32_t w = 0u;
            std::memcpy(&w, buf + i * 4u, 4u);
            st->w0_reg[i] = w;
        }
        *st->dlen_reg = static_cast<uint32_t>(n * 8u - 1u);
        if (!triggerFifoStart(st->hw, st->cmd_reg, kMaxTaskSpinCycles)) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        if (!waitMaskClearBounded(st->cmd_reg, SPI_USR, kMaxTaskSpinCycles)) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        st->tx_remaining -= n;
        addTransferTotalsTx(n);
    }
    return {};
}

result_t<void> Bus_esp32::_regAdvanceTransfer()
{
    auto* st = _reg;
    while (st->ring.inFlightCount() != 0u) {
        if (!_regCollect(false)) {
            break;
        }
    }
    if (st->tx_remaining == 0) {
        return {};
    }
    auto filled = _regFillQueue();
    if (!filled.has_value()) {
        _regFailStream(filled.error());
        return filled;
    }
    return {};
}

void Bus_esp32::_regFreeState(bool keep_dma_mem)
{
    if (_reg == nullptr) {
        return;
    }
    auto* st = _reg;
    _reg     = nullptr;
    // Clear ownership under the ISR-shared lock before disabling/freeing the
    // interrupt handle outside the lock.
    portENTER_CRITICAL(&st->mux);
    st->ring.active = false;
    st->ring.waiter = false;
    portEXIT_CRITICAL(&st->mux);
    const bool intr_freed = impl_esp32_spi::freeHwIntr(st);
    if (keep_dma_mem || !intr_freed) {
        // Retain DMA descriptor memory and semaphore when HW DMA or the
        // interrupt handle could not be confirmed stopped/freed.
        return;
    }
    if (st->done_sem != nullptr) {
        ::vSemaphoreDelete(st->done_sem);
        st->done_sem = nullptr;
    }
    st->~RegState();
    ::heap_caps_free(st);
}

result_t<void> Bus_esp32::_regQuiesce(bool final_destroy)
{
    if (_reg == nullptr || !_reg->ring.needsQuiesce(_reg->saved)) {
        return {};
    }
    auto* st = _reg;
    while (st->ring.reap_head != st->ring.tail || st->ring.hw_running) {
        if (!_regCollect(true, impl_esp32_spi::kMaxQuiesceWaitMs)) {
            ++st->stats.quiesce_failures;
            if (detail_esp32_spi::quiesceFailureAction(final_destroy) ==
                detail_esp32_spi::QuiesceFailureAction::AbandonForDestroy) {
                _regDetachLeases();
                portENTER_CRITICAL(&st->mux);
                impl_esp32_spi::quiesceHwDisable(st->hw);
                st->ring.active = false;
                st->ring.waiter = false;
                portEXIT_CRITICAL(&st->mux);
                _regFreeState(/*keep_dma_mem=*/true);
                markAbandonedDma();
            }
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
    }
    portENTER_CRITICAL(&st->mux);
    impl_esp32_spi::quiesceHwDisable(st->hw);
    st->ring.active = false;
    st->ring.waiter = false;
    portEXIT_CRITICAL(&st->mux);
    if (!impl_esp32_spi::disableHwIntr(st)) {
        ++st->stats.quiesce_failures;
        if (detail_esp32_spi::quiesceFailureAction(final_destroy) ==
            detail_esp32_spi::QuiesceFailureAction::AbandonForDestroy) {
            _regFreeState(/*keep_dma_mem=*/true);
            markAbandonedDma();
        }
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    if (st->done_sem != nullptr) {
        (void)::xSemaphoreTake(st->done_sem, 0);
    }
    if (!impl_esp32_spi::waitMaskClearBounded(st->cmd_reg, SPI_USR, impl_esp32_spi::kMaxTaskSpinCycles)) {
        ++st->stats.quiesce_failures;
        if (detail_esp32_spi::quiesceFailureAction(final_destroy) ==
            detail_esp32_spi::QuiesceFailureAction::AbandonForDestroy) {
            _regFreeState(/*keep_dma_mem=*/true);
            markAbandonedDma();
        }
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    const bool restored = impl_esp32_spi::restoreSdkRegs(st);
    if (!restored) {
        ++st->stats.quiesce_failures;
        if (detail_esp32_spi::quiesceFailureAction(final_destroy) ==
            detail_esp32_spi::QuiesceFailureAction::AbandonForDestroy) {
            _regFreeState(/*keep_dma_mem=*/true);
            markAbandonedDma();
        }
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    st->dma_used = false;
    _regClearStream();
    st->ring.resetIndices();
    return {};
}

bool Bus_esp32::_regEligible(const spi::MasterAccessConfig& cfg, const spi::TransferDesc& desc, size_t rx_len) const
{
    // Fall back below kMinFastFreqHz (4 MHz) so slow clocks do not saturate
    // the 10 us bounded ISR spin ceiling and hand off every slot to vTaskDelay.
    if (!sdkBusHeld() || cfg.freq < detail_esp32_spi::kMinFastFreqHz || cfg.data_path == spi::DataPath::FullDuplex ||
        cfg.bit_order != BitOrder::MsbFirst || rx_len != 0u || desc.address_bytes != 0u || desc.dummy_cycles != 0u ||
        desc.command_bytes > 4u) {
        return false;
    }
    const spi::PhaseWidths widths = desc.override_line_widths ? desc.line_widths : cfg.line_widths;
    if (!widths.allSingle()) {
        return false;
    }
    const uint8_t flags = accessUnsupportedFlags();
    if ((flags & kAccessUnsupportedFixed) != 0u) {
        return false;
    }
    return true;
}

result_t<void> Bus_esp32::_regEnterFastPath(const spi::MasterAccessConfig& cfg)
{
    using namespace impl_esp32_spi;
    if (_reg != nullptr && _reg->ring.active) {
        return {};
    }
    if (_reg != nullptr && _reg->saved.valid) {
        auto q = _regQuiesce(/*final_destroy=*/false);
        if (!q.has_value()) {
            return q;
        }
    }
    if (_reg == nullptr) {
        void* raw = ::heap_caps_malloc(sizeof(RegState), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (raw == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        _reg = new (raw) RegState{};
    }
    auto* st = _reg;
    if (!initHwRegs(st, nativeHost())) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if ((*st->ctrl_reg & (SPI_WR_BIT_ORDER | SPI_RD_BIT_ORDER)) != 0u) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (st->done_sem == nullptr) {
        st->done_sem = ::xSemaphoreCreateBinary();
        if (st->done_sem == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
    }
    if (!waitMaskClearBounded(st->cmd_reg, SPI_USR, kMaxTaskSpinCycles)) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    if (st->intr == nullptr) {
        const auto alloc_err = allocHwIntr(st);
        if (error::isError(alloc_err)) {
            return lhal::v2::make_unexpected(alloc_err);
        }
    }
    if (!enterHwFast(st, cfg)) {
        (void)disableHwIntr(st);
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    (void)::xSemaphoreTake(st->done_sem, 0);
    st->ring.resetIndices();
    st->ring.active = true;
    st->dma_used    = false;
    if (!enableHwIntr(st)) {
        st->ring.active = false;
        (void)restoreSdkRegs(st);
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    return {};
}

Bus_esp32::~Bus_esp32()
{
    auto q = _regQuiesce(/*final_destroy=*/true);
    if (!q.has_value()) {
        // markAbandonedDma() is already set; base destructor skips SDK teardown.
        return;
    }
    _regFreeState(/*keep_dma_mem=*/false);
}

bus::CloseOutcome Bus_esp32::teardownBackend(void)
{
    auto q = _regQuiesce(/*final_destroy=*/false);
    if (!q.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(q.error());
    }
    auto outcome = Bus_espidf::teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        _regFreeState(/*keep_dma_mem=*/false);
    }
    return outcome;
}

result_t<void> Bus_esp32::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (abandonedDma()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto q = _regQuiesce(/*final_destroy=*/false);
    if (!q.has_value()) {
        return q;
    }
    return Bus_espidf::beginOperationBackend(context);
}

result_t<void> Bus_esp32::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    auto q = _regQuiesce(/*final_destroy=*/false);
    if (!q.has_value()) {
        return q;
    }
    return Bus_espidf::recoverAccessBackend(runtime);
}

result_t<void> Bus_esp32::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    result_t<void> stream_res{};
    if (_reg != nullptr && _reg->ring.tx_stream) {
        auto waited = waitTransferBackend(context);
        if (!waited.has_value()) {
            stream_res = lhal::v2::make_unexpected(waited.error());
        }
    }
    if (_reg != nullptr && _reg->ring.needsQuiesce(_reg->saved)) {
        auto q = _regQuiesce(/*final_destroy=*/false);
        if (!q.has_value()) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = q.error();
            return q;
        }
    }
    auto base_res = Bus_espidf::endOperationBackend(context);
    if (!stream_res.has_value() && base_res.has_value()) {
        return stream_res;
    }
    return base_res;
}

result_t<void> Bus_esp32::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                          const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                          data::Sink* dst, size_t rx_len)
{
    if (advancingTransfer()) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;

    // Drain any previous direct DMA stream first.
    if (_reg != nullptr && _reg->ring.tx_stream) {
        auto prev = waitTransferBackend(context);
        if (!prev.has_value()) {
            return lhal::v2::make_unexpected(prev.error());
        }
    }

    auto fallback = [&]() -> result_t<void> {
        if (_reg != nullptr) {
            auto q = _regQuiesce(/*final_destroy=*/false);
            if (!q.has_value()) {
                return q;
            }
            ++_reg->stats.sdk_fallback_ops;
        }
        return Bus_espidf::transferBackend(context, desc, src, tx_len, dst, rx_len);
    };

    if (!_regEligible(cfg, desc, rx_len)) {
        return fallback();
    }
    if (!transferCleared()) {
        auto prev = takeTransferResult();
        if (sdkQueuedEmpty()) {
            clearTransfer();
        }
        if (!prev.has_value()) {
            return prev;
        }
    }
    if (!transactionActive() || cfg.freq == 0 || nativeDevice() == nullptr) {
        return fallback();
    }
    const uint8_t flags = accessUnsupportedFlags();
    if ((flags & kAccessNoMosi) != 0u && (tx_len > 0u || desc.command_bytes > 0u)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    // Retry any unfinished register restore before inspecting or modifying
    // SDK device state or re-entering fast path with a fresh snapshot.
    if (_reg != nullptr && !_reg->ring.active && _reg->saved.valid) {
        auto q = _regQuiesce(/*final_destroy=*/false);
        if (!q.has_value()) {
            return q;
        }
    }

    // Ensure SDK device matches config before entering fast path.
    if (!deviceMatches(cfg)) {
        if (_reg != nullptr && _reg->ring.needsQuiesce(_reg->saved)) {
            auto q = _regQuiesce(/*final_destroy=*/false);
            if (!q.has_value()) {
                return q;
            }
        }
        const bool had_sdk_hold = sdkBusHeld();
        auto dev                = ensureSdkDevice(cfg);
        if (!dev.has_value()) {
            return lhal::v2::make_unexpected(dev.error());
        }
        if (had_sdk_hold) {
            auto held = restoreSdkBusHold();
            if (!held.has_value()) {
                return held;
            }
        }
    }
    if (!sdkBusHeld()) {
        return fallback();
    }

    // For non-deferred >64 B transfers, verify DMA eligibility BEFORE sending
    // any command byte on the wire so bounce-only sources fall back cleanly.
    const bool deferred  = src != nullptr && data::detail::SourceReadiness::awaitsRefill(*src);
    bool have_prefetched = false;
    data::detail::DmaLease pre{};
    if (src != nullptr && !deferred && tx_len > impl_esp32_spi::kMaxFifoTxBytes) {
        const size_t cap = impl_esp32_spi::minSize(tx_len, maxZeroCopyChunk());
        pre              = data::detail::SourceZeroCopy::acquireDmaLease(*src, cap);
        if (pre.ptr == nullptr || pre.len == 0u || pre.len > cap ||
            !impl_esp32_spi::txLeaseIsDmaCapable(pre.ptr, pre.len)) {
            if (pre.ptr != nullptr) {
                data::detail::SourceZeroCopy::releaseDmaLease(*src, pre, false);
            }
            return fallback();
        }
        have_prefetched = true;
    }

    auto entered = _regEnterFastPath(cfg);
    if (!entered.has_value()) {
        if (have_prefetched) {
            data::detail::SourceZeroCopy::releaseDmaLease(*src, pre, false);
        }
        if (entered.error() == error::error_t::UNSUPPORTED || entered.error() == error::error_t::OUT_OF_RESOURCE) {
            return fallback();
        }
        return entered;
    }

    auto* st           = _reg;
    const auto dc_pin  = accessDcPin();
    const bool dc_conf = accessDcConfigured();
    const bool has_pdc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    bool meta_sent     = false;
    bool dc_hi_cmd     = false;

    auto release_pre = [&]() {
        if (have_prefetched) {
            data::detail::SourceZeroCopy::releaseDmaLease(*src, pre, false);
            have_prefetched = false;
        }
    };

    auto fail = [&](error::error_t err) -> result_t<void> {
        release_pre();
        if (meta_sent || st->ring.inFlightCount() != 0u || transferTotals().tx != 0u) {
            if (transferOwner() == nullptr) {
                setTransferOwner(owner);
                clearTransferTotals();
            }
            _regFailStream(err);
            failTransfer(err);
            return {};
        }
        _regClearStream();
        clearTransfer();
        return lhal::v2::make_unexpected(err);
    };

    if (!has_pdc && desc.dc_level_valid) {
        auto p = impl_esp32_spi::setDcLevel(dc_conf, dc_pin, desc.dc_level ? 1 : 0);
        if (!p.has_value()) return fail(p.error());
    }

    if (desc.command_bytes > 0u) {
        if (!impl_esp32_spi::waitMaskClearBounded(st->cmd_reg, SPI_USR, impl_esp32_spi::kMaxTaskSpinCycles)) {
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        if (st->dma_used) {
            impl_esp32_spi::disableDmaForFifo(st->dma_conf_reg, st->hw);
            st->dma_used = false;
        }
        auto pc = impl_esp32_spi::setDcLevel(dc_conf, dc_pin, desc.command_dc_level);
        if (!pc.has_value()) return fail(pc.error());
        uint32_t w0 = 0u;
        for (uint8_t i = 0; i < desc.command_bytes; ++i) {
            w0 |= static_cast<uint32_t>(impl_esp32_spi::metaByte(desc.command, i, desc.command_bytes)) << (i * 8u);
        }
        *st->dlen_reg = static_cast<uint32_t>(desc.command_bytes * 8u - 1u);
        *st->w0_reg   = w0;
        if (!impl_esp32_spi::triggerFifoStart(st->hw, st->cmd_reg, impl_esp32_spi::kMaxTaskSpinCycles)) {
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        if (!impl_esp32_spi::waitMaskClearBounded(st->cmd_reg, SPI_USR, impl_esp32_spi::kMaxTaskSpinCycles)) {
            meta_sent = true;
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        meta_sent = true;
        if (has_pdc) {
            auto ph = impl_esp32_spi::setDcLevel(dc_conf, dc_pin, 1);
            if (!ph.has_value()) return fail(ph.error());
            dc_hi_cmd = true;
        }
    }

    if (tx_len == 0u) {
        release_pre();
        ++st->stats.fast_fifo_ops;
        return {};
    }
    if (src == nullptr) {
        return fail(error::error_t::INVALID_ARGUMENT);
    }

    if (!(dc_hi_cmd && desc.data_dc_level > 0)) {
        auto pd = impl_esp32_spi::setDcLevel(dc_conf, dc_pin, desc.data_dc_level);
        if (!pd.has_value()) return fail(pd.error());
    }
    if (has_pdc && desc.data_dc_level < 0) {
        auto pd2 = impl_esp32_spi::setDcLevel(dc_conf, dc_pin, 1);
        if (!pd2.has_value()) return fail(pd2.error());
    }

    if (!deferred && tx_len <= impl_esp32_spi::kMaxFifoTxBytes) {
        alignas(4) uint8_t buf[impl_esp32_spi::kMaxFifoTxBytes]{};
        size_t copied = 0u;
        while (copied < tx_len) {
            if (src->eof()) break;
            auto peeked = src->peek(tx_len - copied);
            if (!peeked.has_value()) return fail(peeked.error());
            const size_t n = impl_esp32_spi::minSize(peeked->size, tx_len - copied);
            if (n == 0u) {
                if (src->closed()) break;
                return fail(error::error_t::BUFFER_UNDERFLOW);
            }
            for (size_t i = 0; i < n; ++i) buf[copied + i] = peeked->data[i];
            auto adv = src->advance(n);
            if (!adv.has_value()) return fail(adv.error());
            copied += n;
        }
        if (copied == 0u) {
            setTransferOwner(owner);
            clearTransferTotals();
            ++st->stats.fast_fifo_ops;
            return {};
        }
        if (!impl_esp32_spi::waitMaskClearBounded(st->cmd_reg, SPI_USR, impl_esp32_spi::kMaxTaskSpinCycles)) {
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        if (st->dma_used) {
            impl_esp32_spi::disableDmaForFifo(st->dma_conf_reg, st->hw);
            st->dma_used = false;
        }
        const size_t nword = (copied + 3u) >> 2;
        for (size_t i = 0; i < nword; ++i) {
            uint32_t w = 0u;
            std::memcpy(&w, buf + i * 4u, 4u);
            st->w0_reg[i] = w;
        }
        *st->dlen_reg = static_cast<uint32_t>(copied * 8u - 1u);
        if (!impl_esp32_spi::triggerFifoStart(st->hw, st->cmd_reg, impl_esp32_spi::kMaxTaskSpinCycles)) {
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        if (!impl_esp32_spi::waitMaskClearBounded(st->cmd_reg, SPI_USR, impl_esp32_spi::kMaxTaskSpinCycles)) {
            meta_sent = true;
            return fail(error::error_t::TIMEOUT_ERROR);
        }
        setTransferOwner(owner);
        clearTransferTotals();
        setTransferTotalsTx(copied);
        ++st->stats.fast_fifo_ops;
        return {};
    }

    setTransferOwner(owner);
    clearTransferTotals();
    st->tx_src         = src;
    st->tx_remaining   = tx_len;
    st->stream_failed  = false;
    st->err            = error::error_t::OK;
    st->ring.tx_stream = true;
    ++st->stats.fast_tx_ops;

    auto filled     = _regFillQueue(have_prefetched, pre);
    have_prefetched = false;
    if (!filled.has_value()) {
        return fail(filled.error());
    }
    return {};
}

result_t<bus::TransferTotals> Bus_esp32::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_reg == nullptr || !_reg->ring.tx_stream) {
        return Bus_espidf::waitTransferBackend(context);
    }
    auto* st    = _reg;
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (advancingTransfer() || (st->ring.inFlightCount() != 0u && transferOwner() != owner)) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    while (st->ring.reap_head != st->ring.tail || st->ring.hw_running || st->tx_remaining != 0u) {
        if (st->ring.reap_head != st->ring.tail || st->ring.hw_running) {
            if (!_regCollect(true)) {
                _regFailStream(error::error_t::TIMEOUT_ERROR);
                return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
        }
        if (st->tx_remaining != 0u && !st->stream_failed) {
            const size_t before_rem = st->tx_remaining;
            auto filled             = _regFillQueue();
            if (!filled.has_value()) {
                _regFailStream(filled.error());
                continue;
            }
            if (st->ring.reap_head == st->ring.tail && !st->ring.hw_running) {
                if (st->tx_remaining == 0u) {
                    break;
                }
                if (st->tx_remaining == before_rem) {
                    _regFailStream(error::error_t::BUFFER_UNDERFLOW);
                    break;
                }
            }
        }
    }
    const auto totals = transferTotals();
    const bool failed = st->stream_failed;
    const auto err    = st->err;
    _regClearStream();
    clearTransfer();
    if (failed) {
        return lhal::v2::make_unexpected(err);
    }
    return totals;
}

bool Bus_esp32::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_reg == nullptr || !_reg->ring.tx_stream) {
        return Bus_espidf::transferBusyBackend(context);
    }
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (transferOwner() != owner) {
        return false;
    }
    if (advancingTransfer()) {
        return true;
    }
    if (_regIdle()) {
        return false;
    }
    return _regAdvanceTransfer().has_value() && !_regIdle();
}

result_t<bool> Bus_esp32::deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_reg == nullptr || !_reg->ring.tx_stream) {
        return Bus_espidf::deferredTxDrainedBackend(context);
    }
    if (advancingTransfer()) {
        return false;
    }
    auto advanced = _regAdvanceTransfer();
    if (!advanced.has_value()) {
        return lhal::v2::make_unexpected(advanced.error());
    }
    return _reg->ring.inFlightCount() == 0u && _reg->tx_remaining == 0u && !_reg->ring.hw_running;
}

result_t<bool> Bus_esp32::waitTransferStepBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_reg == nullptr || !_reg->ring.tx_stream) {
        return Bus_espidf::waitTransferStepBackend(context);
    }
    auto* st    = _reg;
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (transferOwner() != owner) {
        return false;
    }
    if (advancingTransfer()) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (st->ring.inFlightCount() == 0u && st->tx_remaining == 0u && !st->ring.hw_running) {
        return false;
    }
    if (st->ring.inFlightCount() != 0u || st->ring.hw_running) {
        if (!_regCollect(true)) {
            _regFailStream(error::error_t::TIMEOUT_ERROR);
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
    }
    auto advanced = _regAdvanceTransfer();
    if (!advanced.has_value()) {
        return lhal::v2::make_unexpected(advanced.error());
    }
    return st->ring.inFlightCount() != 0u || st->tx_remaining != 0u || st->ring.hw_running;
}

}  // namespace lhal::v2::spi

#endif

#endif
