// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_INL

#include "lhal/v2/variants/frameworks/espidf/hal/spi/spi.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"

#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0)
#include <soc/soc.h>
#endif
// esp_ptr_dma_capable lives in esp_memory_utils.h. Older SDKs publish the
// same inline from soc/soc_memory_types.h. Host builds that substitute the
// driver headers have neither, and keep the bounce path.
#if __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#if __has_include(<esp_memory_utils.h>)
#include <esp_memory_utils.h>
#define LHAL_SPI_TX_DMA_PTR_CHECK 1
#elif __has_include(<soc/soc_memory_types.h>)
#include <soc/soc_memory_types.h>
#define LHAL_SPI_TX_DMA_PTR_CHECK 1
#endif

#include <cstddef>
#include <cstdint>
#include <new>
#include <utility>

namespace lhal::v2::spi {

namespace {
namespace impl_espidf {

// Chunk staging/accounting (DataChunk, prepareChunk, completeChunk, buffer
// index helpers) lives in chunk_pump.hpp — IDF-free so the seam policies it
// encodes are pinned by the native test_espidf_spi_chunk_pump.
using namespace ::lhal::v2::spi::espidf_detail;

// On ESP32 with ESP-IDF 5.5, queueing and waiting added 25–31 us per
// transaction versus polling at 1, 20 and 40 MHz. Allow 50 us of wire time
// before using interrupts, so returning during DMA can repay that overhead.
constexpr uint32_t kMinInterruptWireTimeUs = 50;

error::error_t mapEspErr(::esp_err_t err)
{
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::IO_ERROR);
}

bool txLeaseIsDmaCapable(const void* ptr, size_t len)
{
#if defined(LHAL_SPI_TX_DMA_PTR_CHECK)
    if (ptr == nullptr || len == 0u || !::esp_ptr_dma_capable(ptr)) {
        return false;
    }
    const auto addr = reinterpret_cast<uintptr_t>(ptr);
#if defined(SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE) && SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    // Targets whose internal SRAM sits behind L1 cache (e.g. ESP32-P4) require
    // cache-line (64 B) alignment for both address and length so the SPI driver
    // does not allocate an internal temporary copy buffer.
    return (addr & 63u) == 0u && (len & 63u) == 0u;
#else
    // Word-align TX buffers so older IDF SPI master drivers do not copy into an
    // internal DMA buffer for unaligned addresses.
    return (addr & 3u) == 0u;
#endif
#else
    (void)ptr;
    (void)len;
    return false;
#endif
}
#if defined(LHAL_SPI_TX_DMA_PTR_CHECK)
#undef LHAL_SPI_TX_DMA_PTR_CHECK
#endif

result_t<void> setPinLevel(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    const auto mapped = mapEspErr(::gpio_set_level(static_cast<::gpio_num_t>(pin), level ? 1 : 0));
    if (error::isError(mapped)) return lhal::v2::make_unexpected(mapped);
    return {};
}

result_t<void> setPinOutput(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    if (pin >= 64) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    // Latch the target level before enabling output so CS/DC do not glitch.
    auto pre = setPinLevel(pin, level);
    if (!pre.has_value()) return pre;
    // Use gpio_config rather than gpio_set_direction so pins whose reset IOMUX
    // default is a non-GPIO function (e.g. ESP32 JTAG MTDO on GPIO15) switch
    // to GPIO output.
    ::gpio_config_t io_conf = {};
    io_conf.pin_bit_mask    = 1ULL << static_cast<unsigned>(pin);
    io_conf.mode            = GPIO_MODE_INPUT_OUTPUT;
    io_conf.pull_up_en      = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en    = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type       = GPIO_INTR_DISABLE;
    const auto mapped       = mapEspErr(::gpio_config(&io_conf));
    if (error::isError(mapped)) return lhal::v2::make_unexpected(mapped);
    return setPinLevel(pin, level);
}

result_t<void> setDC(types::gpio_number_t dc_pin, int8_t level)
{
    if (level < 0) return {};
    return setPinLevel(dc_pin, level != 0);
}

uint8_t metaByte(uint32_t value, uint8_t index, uint8_t bytes)
{
    const uint8_t shift = static_cast<uint8_t>((bytes - 1u - index) * 8u);
    return static_cast<uint8_t>(value >> shift);
}

}  // namespace impl_espidf
}  // namespace

void Bus_espidf::_failTransfer(error::error_t err)
{
    // A failed wait can return before the driver relinquishes its descriptors.
    // Later cleanup may reap them, but must not call the caller's Source/Sink,
    // which may be gone by then. Queued leases take their storage along.
    _detachLeases();
    if (_transfer_failed) {
        return;
    }
    _transfer_failed = true;
    _transfer_error  = err;
    _transfer_src    = nullptr;
    _transfer_dst    = nullptr;
    _tx_remaining    = 0;
    _rx_remaining    = 0;
}

void Bus_espidf::_detachLeases()
{
    if (!_dma_slots) {
        return;
    }
    // Newest first: when two queued leases share a run, the later one owns
    // it and frees it after the earlier descriptor has completed.
    for (size_t n = _queued_count; n-- > 0;) {
        auto& slot = _dma_slots->slots[(_queue_head + n) % kDmaSlotCount];
        if (slot.lease_source != nullptr) {
            slot.detached     = data::detail::SourceZeroCopy::detachDmaLease(*slot.lease_source, slot.lease);
            slot.lease_source = nullptr;
            slot.lease        = {};
        }
    }
}

memory::Allocator& Bus_espidf::_bounceAllocator() const
{
    return *localResourceContext().memory;
}

void Bus_espidf::_clearTransfer()
{
    _transfer_src    = nullptr;
    _transfer_dst    = nullptr;
    _tx_remaining    = 0;
    _rx_remaining    = 0;
    _transfer_failed = false;
    _transfer_error  = error::error_t::OK;
    _transfer_owner  = nullptr;
    _transfer_totals.clear();
}

void Bus_espidf::_releaseSlot(size_t index, bool commit_lease)
{
    if (!_dma_slots || index >= kDmaSlotCount) {
        return;
    }
    auto& slots = _dma_slots->slots;
    auto& slot  = slots[index];
    if (slot.lease_source != nullptr) {
        data::detail::SourceZeroCopy::releaseDmaLease(*slot.lease_source, slot.lease, commit_lease);
        slot.lease_source = nullptr;
        slot.lease        = {};
    }
    slot.detached.reclaim();
    auto& bounce = _bounceAllocator();
    if (slot.bounce_buf != nullptr) {
        bounce.deallocate(slot.bounce_buf);
        slot.bounce_buf = nullptr;
    }
    if (espidf_detail::chunkUsesBothBuffers(slot.chunk)) {
        const size_t rx_index =
            static_cast<size_t>(espidf_detail::rxBufferIndexForChunk(slot.chunk, static_cast<int>(index)));
        if (rx_index != index && rx_index < kDmaSlotCount && slots[rx_index].bounce_buf != nullptr) {
            bounce.deallocate(slots[rx_index].bounce_buf);
            slots[rx_index].bounce_buf = nullptr;
        }
    }
    slot.chunk       = {};
    slot.transaction = {};
}

result_t<void> Bus_espidf::_waitForBuffers()
{
    // A queued chunk returns its staging memory when it completes, so the
    // next one is prepared again after that reap. An idle queue has
    // nothing of ours to wait for.
    if (_queued_count != 0) {
        return {};
    }
    return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
}

result_t<void> Bus_espidf::_fillQueue(bool polling)
{
    using namespace impl_espidf;
    detail::TransferProgressScope progress{_advancing_transfer};
    if (!_dma_slots) {
        if (_tx_remaining == 0 && _rx_remaining == 0) {
            return {};
        }
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto& slots      = _dma_slots->slots;
    auto& bounce     = _bounceAllocator();
    auto free_bounce = [&bounce](void* ptr) {
        if (ptr != nullptr) {
            bounce.deallocate(ptr);
        }
    };
    while (_queued_count < kDmaSlotCount && (_tx_remaining != 0 || _rx_remaining != 0)) {
        // Consider a second chunk only if both chunks can use a single
        // buffer each and no Sink borrow is outstanding.
        if (_queued_count != 0 && (_rx_remaining != 0 || !canPrepareNextWhileInFlight(slots[_queue_head].chunk))) {
            return {};
        }
        const size_t index = (_queue_head + _queued_count) % kDmaSlotCount;
        auto& slot         = slots[index];

        const bool want_tx = _transfer_src != nullptr && _tx_remaining > 0;
        const bool want_rx = _transfer_dst != nullptr && _rx_remaining > 0;
        if (want_tx && !want_rx && polling && _tx_remaining <= 4u) {
            auto peeked = _transfer_src->peek(_tx_remaining);
            if (!peeked.has_value()) {
                return lhal::v2::make_unexpected(peeked.error());
            }
            const size_t n = minSize(peeked->size, _tx_remaining);
            if (n > 0u && n <= 4u) {
                alignas(4) uint8_t tx_inline[4] = {};
                for (size_t i = 0; i < n; ++i) {
                    tx_inline[i] = peeked->data[i];
                }
                // Use a local transaction descriptor so the persistent DMA slot
                // never retains a dangling stack pointer.
                ::spi_transaction_t trans = {};
                trans.tx_buffer           = tx_inline;
                trans.length              = n * 8u;
                const auto err            = mapEspErr(::spi_device_polling_transmit(_device, &trans));
                if (error::isError(err)) {
                    return lhal::v2::make_unexpected(err);
                }
                _tx_remaining -= n;
                _transfer_totals.tx += n;
                auto adv = _transfer_src->advance(n);
                if (!adv.has_value()) {
                    return lhal::v2::make_unexpected(adv.error());
                }
                continue;
            }
        }
        if (want_tx && !want_rx) {
            const size_t cap = minSize(_tx_remaining, _max_zero_copy_chunk);
            auto lease       = data::detail::SourceZeroCopy::acquireDmaLease(*_transfer_src, cap);
            if (lease.ptr != nullptr && lease.len > 0 && lease.len <= cap &&
                txLeaseIsDmaCapable(lease.ptr, lease.len)) {
                slot.lease        = lease;
                slot.lease_source = _transfer_src;
                slot.bounce_buf   = nullptr;
                slot.chunk        = espidf_detail::DataChunk{lease.len, 0, {}, false};
                _tx_remaining -= lease.len;
                auto& transaction     = slot.transaction;
                transaction           = {};
                transaction.tx_buffer = lease.ptr;
                transaction.length    = lease.len * 8u;
                const auto status     = polling ? ::spi_device_polling_transmit(_device, &transaction)
                                                : ::spi_device_queue_trans(_device, &transaction, 0);
                const auto err        = mapEspErr(status);
                if (error::isError(err)) {
                    _tx_remaining += lease.len;
                    _releaseSlot(index, false);
                    return lhal::v2::make_unexpected(err);
                }
                if (polling) {
                    _completeChunk(slot);
                    _releaseSlot(index, true);
                    continue;
                }
                _device_used_interrupts = true;
                ++_queued_count;
                continue;
            }
            if (lease.len != 0) {
                data::detail::SourceZeroCopy::releaseDmaLease(*_transfer_src, lease, false);
            }
            // Do not fall through to peek()-based bounce staging while an
            // earlier zero-copy lease is still in flight: peek() reads from the
            // committed cursor, which does not advance until that lease completes.
            if (_queued_count != 0 && slots[_queue_head].lease_source != nullptr) {
                return {};
            }
        }

        // Borrow staging memory only for the lengths this chunk will put on
        // the wire. A chunk that waits for input or ends the transfer takes
        // none, and a half-duplex RX phase that starts early gets its buffer.
        uint8_t* tx_buf = nullptr;
        uint8_t* rx_buf = nullptr;
        auto acquire    = [&](size_t tx_len, size_t rx_len, uint8_t*& tx_stage) {
            if (tx_len != 0) {
                tx_buf = static_cast<uint8_t*>(bounce.allocate(tx_len, memory::usage_t::Temp));
                if (tx_buf == nullptr) {
                    return false;
                }
            }
            if (rx_len != 0) {
                rx_buf = static_cast<uint8_t*>(bounce.allocate(rx_len, memory::usage_t::Temp));
                if (rx_buf == nullptr) {
                    free_bounce(tx_buf);
                    tx_buf = nullptr;
                    return false;
                }
            }
            tx_stage = tx_buf;
            return true;
        };
        auto prepared = prepareChunkWith(_transfer_src, _tx_remaining, _transfer_dst, _rx_remaining, _max_dma_chunk,
                                         _sequential, acquire);
        if (!prepared.has_value()) {
            free_bounce(tx_buf);
            free_bounce(rx_buf);
            return lhal::v2::make_unexpected(prepared.error());
        }
        const auto& chunk = *prepared;
        if (chunk.awaiting_tx) {
            return {};
        }
        if (chunk.awaiting_buffers) {
            return _waitForBuffers();
        }
        if (chunk.tx == 0 && chunk.rx == 0) {
            _tx_remaining = 0;
            _rx_remaining = 0;
            return {};
        }

        // A full-duplex chunk parks its RX buffer on the idle slot.
        slot.bounce_buf = chunk.tx > 0 ? tx_buf : rx_buf;
        if (chunkUsesBothBuffers(chunk)) {
            slots[static_cast<size_t>(rxBufferIndexForChunk(chunk, static_cast<int>(index)))].bounce_buf = rx_buf;
        }

        slot.chunk             = chunk;
        auto& transaction      = slot.transaction;
        transaction            = {};
        transaction.tx_buffer  = tx_buf;
        transaction.rx_buffer  = rx_buf;
        const size_t wire_bits = (chunk.tx > 0 ? chunk.tx : chunk.rx) * 8u;
        // A half-duplex read uses the RX phase alone. A full-duplex read
        // clocks RX during the transaction's length, even without a TX buffer.
        transaction.length   = chunk.tx == 0 && _device_data_path != spi::DataPath::FullDuplex ? 0 : wire_bits;
        transaction.rxlength = chunk.rx * 8u;
        const auto status    = polling ? ::spi_device_polling_transmit(_device, &transaction)
                                       : ::spi_device_queue_trans(_device, &transaction, 0);
        const auto err       = mapEspErr(status);
        if (error::isError(err)) {
            _releaseSlot(index, false);
            return lhal::v2::make_unexpected(err);
        }
        if (polling) {
            _completeChunk(slot);
            _releaseSlot(index, true);
            continue;
        }
        _device_used_interrupts = true;
        ++_queued_count;
    }
    return {};
}

result_t<bool> Bus_espidf::_collectChunk(TickType_t wait)
{
    detail::TransferProgressScope progress{_advancing_transfer};
    ::spi_transaction_t* completed = nullptr;
    const auto status              = ::spi_device_get_trans_result(_device, &completed, wait);
    if (completed == nullptr) {
        if (status == ESP_ERR_TIMEOUT && wait == 0) {
            return false;
        }
        if (status != ESP_OK) {
            return lhal::v2::make_unexpected(impl_espidf::mapEspErr(status));
        }
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }

    const size_t index = _queue_head;
    if (!_dma_slots) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    auto& slot = _dma_slots->slots[index];
    if (completed != &slot.transaction) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    _queue_head = (_queue_head + 1) % kDmaSlotCount;
    --_queued_count;
    // ESP-IDF can return a descriptor along with a DMA failure. Its slot
    // is free, but the received bytes cannot be committed to the Sink.
    // The driver is done with the buffer either way, so the lease is kept.
    if (status == ESP_OK) {
        _completeChunk(slot);
    } else {
        _failTransfer(impl_espidf::mapEspErr(status));
    }
    _releaseSlot(index, true);
    return true;
}

void Bus_espidf::_completeChunk(const DmaSlot& slot)
{
    if (!_transfer_failed) {
        auto result = impl_espidf::completeChunk(_transfer_dst, static_cast<const uint8_t*>(slot.transaction.rx_buffer),
                                                 slot.chunk, _transfer_totals);
        if (!result.has_value()) {
            _failTransfer(result.error());
        }
    }
}

result_t<void> Bus_espidf::_advanceTransfer()
{
    while (_queued_count != 0) {
        auto collected = _collectChunk(0);
        if (!collected.has_value()) {
            _failTransfer(collected.error());
            return lhal::v2::make_unexpected(collected.error());
        }
        if (!*collected) {
            break;
        }
    }
    auto filled = _fillQueue();
    if (!filled.has_value()) {
        _failTransfer(filled.error());
    }
    return {};
}

result_t<void> Bus_espidf::_finishTransfer()
{
    while (true) {
        auto advanced = _advanceTransfer();
        if (!advanced.has_value()) {
            return advanced;
        }
        if (_queued_count == 0) {
            if (_tx_remaining != 0) {
                _failTransfer(error::error_t::BUFFER_UNDERFLOW);
                return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            return {};
        }
        auto collected = _collectChunk(portMAX_DELAY);
        if (!collected.has_value()) {
            _failTransfer(collected.error());
            return lhal::v2::make_unexpected(collected.error());
        }
    }
}

result_t<void> Bus_espidf::_takeTransferResult()
{
    // Report the transfer error once, even if cleanup still owns descriptors.
    auto drained   = _finishTransfer();
    const auto err = std::exchange(_transfer_error, error::error_t::OK);
    if (error::isError(err)) {
        return lhal::v2::make_unexpected(err);
    }
    return drained;
}

void Bus_espidf::DmaSlotsDeleter::operator()(DmaSlots* slots) const
{
    if (slots != nullptr) {
        slots->~DmaSlots();
        ::heap_caps_free(slots);
    }
}

Bus_espidf::~Bus_espidf()
{
    (void)teardownBackend();
    if (_queued_count != 0 && _dma_slots) {
        // The driver still owns descriptors and can read and write them
        // and their buffers. Leave the slot allocation, its bounce buffers
        // and any detached runs to it; the failed teardown already
        // detached leases. Keep the pool behind the bounce buffers
        // allocated even after the resource domain is destroyed.
        if (localResourceContext().memory != nullptr) {
            _dma_slots->bounce_owner = _bounceAllocator().share();
        }
        (void)_dma_slots.release();
        return;
    }
    for (size_t i = 0; i < kDmaSlotCount; ++i) {
        _releaseSlot(i, true);
    }
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    return initBackend(config, SPI2_HOST);
}

result_t<void> Bus_espidf::initBackend(const IBusConfig& config, ::spi_host_device_t host)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    if (config.pin_clk < 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Re-entry tears down the previous backend.
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    _config = config;
    _host   = host;

    ::spi_bus_config_t bus_config = {};
    bus_config.mosi_io_num        = static_cast<int>(_config.pin_mosi);
    bus_config.miso_io_num        = static_cast<int>(_config.pin_miso);
    bus_config.sclk_io_num        = static_cast<int>(_config.pin_clk);
    bus_config.quadwp_io_num      = static_cast<int>(_config.pin_d2);
    bus_config.quadhd_io_num      = static_cast<int>(_config.pin_d3);
    bus_config.data4_io_num       = static_cast<int>(_config.pin_d4);
    bus_config.data5_io_num       = static_cast<int>(_config.pin_d5);
    bus_config.data6_io_num       = static_cast<int>(_config.pin_d6);
    bus_config.data7_io_num       = static_cast<int>(_config.pin_d7);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    bus_config.max_transfer_sz = kMaxZeroCopyChunk;
#else
    bus_config.max_transfer_sz = kMaxDmaChunk;
#endif

    const auto status = ::spi_bus_initialize(_host, &bus_config, SPI_DMA_CH_AUTO);
    auto mapped       = impl_espidf::mapEspErr(status);
    if (error::isError(mapped)) {
        ::lhal::v2::variants::frameworks::espidf::detail::logDriverSetupFailure("spi_bus_initialize", status, mapped);
        (void)resetForInitialization();
        return lhal::v2::make_unexpected(mapped);
    }
    _owns_bus = true;

    if (_config.pin_dc >= 0) {
        auto pin = _setPinOutputCached(_config.pin_dc, true);
        if (!pin.has_value()) {
            (void)resetForInitialization();
            return pin;
        }
    }

    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)resetForInitialization();
        return initialized;
    }
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    auto drained = _finishTransfer();
    if (!drained.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(drained.error());
    }
    _clearTransfer();
    if (_transaction_active) {
        auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
        if (!released.has_value()) return bus::CloseOutcome::partialOrUnknown(released.error());
        _transaction_active = false;
        _active_cs_pin      = -1;
    }

    const auto teardown = detail_espidf_spi::releaseDriver(
        _owns_bus, ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0),
        [this]() {
            auto removed = removeDevice();
            return removed.has_value() ? error::error_t::OK : removed.error();
        },
        [this]() { return impl_espidf::mapEspErr(::spi_bus_free(_host)); });
    if (teardown.bus_released) {
        _owns_bus = false;
    }

    if (error::isError(teardown.error)) {
        return bus::CloseOutcome::partialOrUnknown(teardown.error);
    }
    _configured_out_pins = 0u;
    _last_acc_dc         = -1;
    if (_queued_count == 0) {
        for (size_t i = 0; i < kDmaSlotCount; ++i) {
            _releaseSlot(i, true);
        }
    }
    return bus::CloseOutcome::success();
}

result_t<void> Bus_espidf::resetForInitialization(void)
{
    auto outcome = teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        return {};
    }
    if (outcome.disposition == bus::CloseDisposition::PartialOrUnknown) {
        quarantineLifecycleAfterPartialTeardown();
    }
    return lhal::v2::make_unexpected(outcome.error_code);
}

result_t<void> Bus_espidf::removeDevice(void)
{
    if (_device == nullptr) {
        return {};
    }
    if (_device_used_interrupts) {
        // The ISR can continue to access the device after publishing the
        // last result. Synchronize with its background bus work before removal.
        auto acquired = impl_espidf::mapEspErr(::spi_device_acquire_bus(_device, portMAX_DELAY));
        if (error::isError(acquired)) {
            return lhal::v2::make_unexpected(acquired);
        }
        ::spi_device_release_bus(_device);
    }
    auto mapped = impl_espidf::mapEspErr(::spi_bus_remove_device(_device));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    _device      = nullptr;
    _device_freq = 0;
    recordEffectiveFrequency(0);
    _polling_max_bytes      = 0;
    _device_mode            = Mode::Mode0;
    _device_order           = BitOrder::MsbFirst;
    _device_data_path       = spi::DataPath::FullDuplex;
    _device_used_interrupts = false;
    return {};
}

result_t<bool> Bus_espidf::ensureDevice(const spi::MasterAccessConfig& cfg)
{
    if (_device != nullptr && _device_freq == cfg.freq && _device_mode == cfg.spi_mode &&
        _device_order == cfg.bit_order && _device_data_path == cfg.data_path) {
        return false;
    }

    auto removed = removeDevice();
    if (!removed.has_value()) {
        return lhal::v2::make_unexpected(removed.error());
    }

    ::spi_device_interface_config_t dev_config = {};
    dev_config.clock_speed_hz                  = static_cast<int>(cfg.freq);
    dev_config.mode                            = static_cast<uint8_t>(cfg.spi_mode);
    dev_config.spics_io_num                    = -1;
    dev_config.queue_size                      = kDmaSlotCount;
    // Without this flag ESP-IDF limits the clock to 26.66 MHz.
    dev_config.flags = SPI_DEVICE_NO_DUMMY;
    if (cfg.data_path != spi::DataPath::FullDuplex) {
        dev_config.flags |= SPI_DEVICE_HALFDUPLEX;
    }
    if (cfg.data_path == spi::DataPath::HalfDuplexSharedMosi) {
        // ESP-IDF single-I/O mode routes the MOSI (SPID) signal back as
        // input during the receive phase. The flag is per device, so a
        // MOSI-shared panel and a full-duplex device can share a bus that
        // also wires MISO.
        dev_config.flags |= SPI_DEVICE_3WIRE;
    }
    if (cfg.bit_order == BitOrder::LsbFirst) {
        dev_config.flags |= SPI_DEVICE_BIT_LSBFIRST;
    }

    auto mapped = impl_espidf::mapEspErr(::spi_bus_add_device(_host, &dev_config, &_device));
    if (error::isError(mapped)) {
        _device = nullptr;
        return lhal::v2::make_unexpected(mapped);
    }

    uint32_t effective_freq_hz = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    // For a DMA bus the SDK bounds this by SPI_LL_DMA_MAX_BIT_LEN / 8.
    size_t max_bytes  = 0;
    auto limit_status = impl_espidf::mapEspErr(::spi_bus_get_max_transaction_len(_host, &max_bytes));
    if (error::isError(limit_status)) {
        return lhal::v2::make_unexpected(limit_status);
    }
    // Keep full RX chunks aligned to a cache line on chips such as ESP32-P4.
    // The driver allocates a temporary buffer for an unaligned RX length.
    constexpr size_t kDmaChunkAlignment = 64;
    const size_t chunk_limit            = impl_espidf::minSize(kMaxDmaChunk, max_bytes);
    _max_dma_chunk                      = chunk_limit - chunk_limit % kDmaChunkAlignment;
    if (_max_dma_chunk == 0) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    const size_t zc_limit = impl_espidf::minSize(kMaxZeroCopyChunk, max_bytes);
    _max_zero_copy_chunk  = zc_limit - zc_limit % kDmaChunkAlignment;
    if (_max_zero_copy_chunk == 0) {
        _max_zero_copy_chunk = _max_dma_chunk;
    }
    int freq_khz = 0;
    if (::spi_device_get_actual_freq(_device, &freq_khz) == ESP_OK && freq_khz > 0) {
        effective_freq_hz = static_cast<uint32_t>(freq_khz) * 1000u;
    }
#else
    // Older drivers derive the default SCLK from APB with a 50% duty cycle.
    const int freq_hz = ::spi_get_actual_clock(APB_CLK_FREQ, dev_config.clock_speed_hz, 128);
    if (freq_hz > 0) {
        effective_freq_hz = static_cast<uint32_t>(freq_hz);
    }
#endif
    // Convert the strict wire-time threshold to a byte limit once per clock.
    const auto clock_budget = static_cast<uint64_t>(effective_freq_hz) * impl_espidf::kMinInterruptWireTimeUs;
    _polling_max_bytes      = clock_budget == 0 ? 0 : static_cast<size_t>((clock_budget - 1) / 8000000u);
    _device_freq            = cfg.freq;
    _device_mode            = cfg.spi_mode;
    _device_order           = cfg.bit_order;
    _device_data_path       = cfg.data_path;
    recordEffectiveFrequency(effective_freq_hz);
    return true;
}

result_t<void> Bus_espidf::_setPinOutputCached(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    if (pin >= 64) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    const uint64_t bit = 1ULL << static_cast<unsigned>(pin);
    if ((_configured_out_pins & bit) != 0u) {
        return impl_espidf::setPinLevel(pin, level);
    }
    auto r = impl_espidf::setPinOutput(pin, level);
    if (r.has_value()) {
        _configured_out_pins |= bit;
    }
    return r;
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto& cfg = context.config;
    auto drained    = _finishTransfer();
    if (!drained.has_value()) return drained;
    if (cfg.freq == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!_dma_slots) {
        // Descriptors only; data buffers are borrowed per transaction. The
        // driver reads them from its ISR, so they must stay in internal RAM
        // that remains accessible while the cache is disabled.
        void* raw = ::heap_caps_malloc(sizeof(DmaSlots), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (raw == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        _dma_slots.reset(new (raw) DmaSlots{});
    }

    auto dev = ensureDevice(cfg);
    if (!dev.has_value()) {
        return lhal::v2::make_unexpected(dev.error());
    }
    if (dev.value()) {
        ::spi_transaction_t settle = {};
        settle.length              = 1;
        auto mapped                = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &settle));
        if (error::isError(mapped)) {
            return lhal::v2::make_unexpected(mapped);
        }
    }

    _transaction_active = true;
    _active_cs_pin      = cfg.pin_cs;
    auto selected       = _setPinOutputCached(cfg.pin_cs, false);
    const auto dc_pin   = spi::detail::resolveDcPin(cfg, _config.pin_dc);
    if (selected.has_value() && dc_pin >= 0) selected = _setPinOutputCached(dc_pin, true);
    if (!selected.has_value()) {
        auto released = impl_espidf::setPinLevel(cfg.pin_cs, true);
        if (!released.has_value()) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = released.error();
        } else {
            _transaction_active    = false;
            _active_cs_pin         = -1;
            context.runtime.ending = bus::EndState::Released;
        }
        return selected;
    }
    return {};
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (!_transaction_active) return {};
    auto drained = _finishTransfer();
    if (!drained.has_value()) return drained;
    _clearTransfer();
    // Recover CS only once all driver-owned descriptors have returned.
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) return released;
    _transaction_active = false;
    _active_cs_pin      = -1;
    return {};
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto finished = _takeTransferResult();
    if (_queued_count != 0) {
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = finished.error();
        return {};
    }
    _clearTransfer();
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) {
        // The GPIO driver reported a failed release: retain the pin for close()
        // recovery and keep the failure on the termination axis.
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = released.error();
        return finished;
    }
    _transaction_active    = false;
    _active_cs_pin         = -1;
    context.runtime.ending = bus::EndState::Released;
    return finished;
}

result_t<void> Bus_espidf::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                           const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                           data::Sink* dst, size_t rx_len)
{
    if (_advancing_transfer) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    auto* owner     = &bus::OperationSlot::contextOwner(context);
    const auto& cfg = context.config;
    auto previous   = _takeTransferResult();
    if (_queued_count == 0) {
        _clearTransfer();
    }
    if (!previous.has_value()) {
        return previous;
    }
    if (!_transaction_active || cfg.freq == 0 || _device == nullptr || desc.command_bytes > 4 ||
        desc.address_bytes > 4) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if ((tx_len > 0 || desc.command_bytes > 0 || desc.address_bytes > 0) && _config.pin_mosi < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // Multi-lane phases and the in-band D/C bit are not driven by this
    // variant yet: reject them before the first clock.
    if (spi::detail::unimplementedTransferShape(cfg, desc)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const bool shared_mosi = cfg.data_path == spi::DataPath::HalfDuplexSharedMosi;
    if (shared_mosi ? _config.pin_mosi < 0 : (rx_len > 0 && _config.pin_miso < 0)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const types::gpio_number_t dc_pin = spi::detail::resolveDcPin(cfg, _config.pin_dc);
    if (cfg.dc_mode == spi::DcMode::Pin && dc_pin < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    auto dev = ensureDevice(cfg);
    if (!dev.has_value()) {
        return lhal::v2::make_unexpected(dev.error());
    }

    if (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0 && cfg.pin_dc != _last_acc_dc) {
        auto pin_1 = _setPinOutputCached(cfg.pin_dc, true);
        if (!pin_1.has_value()) return lhal::v2::make_unexpected(pin_1.error());
        _last_acc_dc = cfg.pin_dc;
    }

    const bool has_phase_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_phase_dc && desc.dc_level_valid) {
        auto pin_2 = impl_espidf::setDC(dc_pin, desc.dc_level ? 1 : 0);
        if (!pin_2.has_value()) return lhal::v2::make_unexpected(pin_2.error());
    }

    bool meta_sent = false;
    // Once any part of the request reached the wire, report later errors
    // through completion so the caller can distinguish a partial transfer.
    auto fail = [&](error::error_t err) -> result_t<void> {
        if (meta_sent || _queued_count != 0 || _transfer_totals.tx != 0 || _transfer_totals.rx != 0) {
            _failTransfer(err);
            return {};
        }
        _clearTransfer();
        return lhal::v2::make_unexpected(err);
    };

    if (desc.command_bytes > 0) {
        auto pin_3 = impl_espidf::setDC(dc_pin, desc.command_dc_level);
        if (!pin_3.has_value()) return fail(pin_3.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA;
        trans.length              = desc.command_bytes * 8u;
        for (uint8_t i = 0; i < desc.command_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.command, i, desc.command_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = !error::isError(mapped);
        auto pin_4  = impl_espidf::setDC(dc_pin, 1);
        if (!pin_4.has_value()) return fail(pin_4.error());
        if (error::isError(mapped)) {
            return fail(mapped);
        }
    }

    if (desc.address_bytes > 0) {
        auto pin_5 = impl_espidf::setDC(dc_pin, desc.address_dc_level);
        if (!pin_5.has_value()) return fail(pin_5.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA;
        trans.length              = desc.address_bytes * 8u;
        for (uint8_t i = 0; i < desc.address_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.address, i, desc.address_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = meta_sent || !error::isError(mapped);
        auto pin_6  = impl_espidf::setDC(dc_pin, 1);
        if (!pin_6.has_value()) return fail(pin_6.error());
        if (error::isError(mapped)) {
            return fail(mapped);
        }
    }

    if (desc.dummy_cycles > 0) {
        // Clock the cycles as the driver's dummy phase. A transaction with
        // only `length` set is a data phase, not a dummy phase, and did not
        // give a half-duplex read (such as a panel's RAMRD) its dummy gap.
        ::spi_transaction_ext_t ext = {};
        ext.base.flags              = SPI_TRANS_VARIABLE_DUMMY;
        ext.dummy_bits              = desc.dummy_cycles;
        auto mapped                 = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &ext.base));
        if (error::isError(mapped)) {
            return fail(mapped);
        }
        meta_sent = true;
    }

    if (tx_len == 0 && rx_len == 0) {
        return {};
    }

    auto pin_7 = impl_espidf::setDC(dc_pin, desc.data_dc_level);

    if (!pin_7.has_value()) return fail(pin_7.error());
    if (has_phase_dc && desc.data_dc_level < 0) {
        auto pin_8 = impl_espidf::setDC(dc_pin, 1);
        if (!pin_8.has_value()) return fail(pin_8.error());
    }

    _transfer_owner = owner;
    _transfer_src   = src;
    _transfer_dst   = dst;
    _tx_remaining   = tx_len;
    _rx_remaining   = rx_len;
    _sequential     = cfg.data_path != spi::DataPath::FullDuplex;
    // Full duplex shares clocks. Half duplex budgets both phases, without
    // adding arbitrary caller lengths or multiplying them by the bit rate.
    // A remote refill can leave this request open even with no queued DMA.
    const bool deferred = src != nullptr && data::detail::SourceReadiness::awaitsRefill(*src);
    const bool polling  = !deferred && tx_len <= _polling_max_bytes && rx_len <= _polling_max_bytes &&
                         (cfg.data_path == spi::DataPath::FullDuplex || rx_len <= _polling_max_bytes - tx_len);
    auto filled = _fillQueue(polling);
    if (!filled.has_value()) {
        return fail(filled.error());
    }
    return {};
}

result_t<bus::TransferTotals> Bus_espidf::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_advancing_transfer || (_queued_count != 0 && _transfer_owner != owner)) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    auto finished     = _takeTransferResult();
    const auto totals = _transfer_totals;
    if (_queued_count == 0) {
        _clearTransfer();
    }
    if (!finished.has_value()) {
        return lhal::v2::make_unexpected(finished.error());
    }
    return totals;
}

bool Bus_espidf::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_transfer_owner != owner) {
        return false;
    }
    // Source and Sink callbacks can query progress on the owning Access.
    // A slot is still in use during staging or commit, even with no SDK queue entries.
    if (_advancing_transfer) {
        return true;
    }
    if (_queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0) {
        return false;
    }
    // A failed reap may leave a descriptor owned by the driver. Let the
    // waiter report the error and keep the slot for cleanup to recover.
    return _advanceTransfer().has_value() && (_queued_count != 0 || _tx_remaining != 0 || _rx_remaining != 0);
}

result_t<bool> Bus_espidf::deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>&)
{
    if (_advancing_transfer) return false;
    // A reap error can leave DMA busy. _advanceTransfer detaches the source
    // on that path. Keep driver-owned descriptors for explicit recovery.
    auto advanced = _advanceTransfer();
    if (!advanced.has_value()) return lhal::v2::make_unexpected(advanced.error());
    return _queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0;
}

}  // namespace lhal::v2::spi

#endif

#endif
