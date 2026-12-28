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
// The LL level write, for the D/C pin (see writeConfiguredOutputLevel).
// Without the header D/C keeps going through gpio_set_level.
#if __has_include(<hal/gpio_ll.h>)
#include <hal/gpio_ll.h>
#define LHAL_SPI_DC_DIRECT_WRITE 1
#endif
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0)
#include <soc/soc.h>
#endif
// esp_ptr_dma_capable lives in esp_memory_utils.h. Older SDKs publish the
// same inline from soc/soc_memory_types.h. Host builds that substitute the
// driver headers have neither, and keep the bounce path.
#if __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#if __has_include(<soc/spi_periph.h>) && __has_include(<esp_rom_gpio.h>)
#include <esp_rom_gpio.h>
#include <soc/spi_periph.h>
#define LHAL_SPI_HAS_PERIPH_SIGNAL 1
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

bool laneModeFlags(spi::LaneWidth width, bool has_dual, bool has_quad, uint32_t& out_flags)
{
    switch (width) {
        case spi::LaneWidth::Single:
            out_flags = 0u;
            return true;
        case spi::LaneWidth::Dual:
            if (!has_dual) return false;
            out_flags = SPI_TRANS_MODE_DIO;
            return true;
        case spi::LaneWidth::Quad:
            if (!has_quad) return false;
            out_flags = SPI_TRANS_MODE_QIO;
            return true;
        default:
            return false;
    }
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

// Enable output on a pin shared between MISO and LCD D/C without resetting
// internal pull-up/pull-down configuration (gpio_config() clears pulls on
// every beginAccess()). gpio_set_direction(GPIO_MODE_INPUT_OUTPUT) switches
// IOMUX to PIN_FUNC_GPIO, enables output, and fails on input-only pins.
result_t<void> setPinOutputPreservePull(types::gpio_number_t pin, bool level)
{
    if (pin < 0) return {};
    if (pin >= 64) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    auto pre = setPinLevel(pin, level);
    if (!pre.has_value()) return pre;
    const auto mapped = mapEspErr(::gpio_set_direction(static_cast<::gpio_num_t>(pin), GPIO_MODE_INPUT_OUTPUT));
    if (error::isError(mapped)) return lhal::v2::make_unexpected(mapped);
    return setPinLevel(pin, level);
}

// Restore a pin shared between MISO and LCD D/C (e.g. CoreS3 GPIO 35) back
// to High-Z MISO input before releasing the SDK bus so other host devices
// (e.g. sdspi) can read MISO without push-pull contention. Restoration
// reconnects spiq_in through the GPIO matrix rather than restoring IOMUX
// (shared pins such as CoreS3 GPIO 35 are routed via the GPIO matrix).
void setPinInputForMiso(types::gpio_number_t pin, ::spi_host_device_t host)
{
    if (pin < 0 || pin >= 64) return;
    (void)::gpio_set_direction(static_cast<::gpio_num_t>(pin), GPIO_MODE_INPUT);
#if defined(LHAL_SPI_HAS_PERIPH_SIGNAL) && defined(SOC_SPI_PERIPH_NUM)
    const auto idx = static_cast<size_t>(host);
    if (idx < SOC_SPI_PERIPH_NUM) {
        ::esp_rom_gpio_connect_in_signal(static_cast<uint32_t>(pin), ::spi_periph_signal[idx].spiq_in, false);
    }
#else
    (void)host;
#endif
}
#if defined(LHAL_SPI_HAS_PERIPH_SIGNAL)
#undef LHAL_SPI_HAS_PERIPH_SIGNAL
#endif

// True when this bus instance switched `pin` to output through gpio_config.
bool isConfiguredOutput(uint64_t configured_out_pins, types::gpio_number_t pin)
{
    return pin >= 0 && pin < 64 && ((configured_out_pins >> static_cast<unsigned>(pin)) & 1u) != 0u;
}

#if defined(LHAL_SPI_DC_DIRECT_WRITE)
// Writes the level of a pin for which isConfiguredOutput() holds, through the
// LL: a single LL write (a register store, or the equivalent ROM function on
// the chips whose LL uses one), with no pin check and no result.
//
// gpio_set_level only fails for a pin number that cannot be an output, and
// gpio_config refuses such a pin in output mode. A pin that gpio_config
// accepted as an output therefore cannot make gpio_set_level fail, and the
// check it repeats on every call is all that the LL write leaves out.
void writeConfiguredOutputLevel(types::gpio_number_t pin, bool level)
{
    ::gpio_ll_set_level(&::GPIO, static_cast<::gpio_num_t>(pin), level ? 1u : 0u);
}
#endif

// D/C level for one phase; a negative level leaves the pin alone.
//
// A D/C pin this bus configured as an output is written directly and reports
// no error: the write cannot fail on hardware (see
// writeConfiguredOutputLevel), so D/C no longer has a failure to report there.
// Any other pin keeps the driver call and its result. CS never comes through
// here: a failed CS release must stay visible (it leaves the Access Stuck).
//
// `configured` is isConfiguredOutput() for `dc_pin`, which the caller may
// have worked out once for many writes.
result_t<void> setResolvedDC(bool configured, types::gpio_number_t dc_pin, int8_t level)
{
    if (level < 0) return {};
#if defined(LHAL_SPI_DC_DIRECT_WRITE)
    if (configured) {
        writeConfiguredOutputLevel(dc_pin, level != 0);
        return {};
    }
#else
    (void)configured;
#endif
    return setPinLevel(dc_pin, level != 0);
}

#if defined(LHAL_SPI_DC_DIRECT_WRITE)
#undef LHAL_SPI_DC_DIRECT_WRITE
#endif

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
    _transfer_src        = nullptr;
    _transfer_dst        = nullptr;
    _tx_remaining        = 0;
    _rx_remaining        = 0;
    _transfer_failed     = false;
    _transfer_error      = error::error_t::OK;
    _transfer_owner      = nullptr;
    _transfer_data_flags = 0u;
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
    // Pool blocks back receive credit. Return both halves of a duplex chunk,
    // including a partially staged pair on failure. Never touch a queued peer.
    auto returnPoolBlock = [this](DmaSlot& idle) {
        if (idle.bounce_buf && _bounceAllocator().isTempPoolAllocation(idle.bounce_buf)) {
            _bounceAllocator().deallocate(idle.bounce_buf);
            idle.bounce_buf      = nullptr;
            idle.bounce_capacity = 0;
        }
    };
    returnPoolBlock(slot);
    if (!_queued_count) {
        for (size_t i = 0; i < kDmaSlotCount; ++i) {
            returnPoolBlock(slots[i]);
        }
    }
    slot.chunk       = {};
    slot.transaction = {};
}

result_t<void> Bus_espidf::_waitForBuffers()
{
    // A queued chunk may hold a lease or reusable staging slot, so the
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
    auto& slots  = _dma_slots->slots;
    auto& bounce = _bounceAllocator();
    auto staging = [&](DmaSlot& slot, size_t bytes) {
        if (slot.bounce_capacity < bytes) {
            auto* p = bounce.reallocate(slot.bounce_buf, 0, bytes, memory::usage_t::Temp);
            if (!p) return static_cast<uint8_t*>(nullptr);
            slot.bounce_buf      = p;
            slot.bounce_capacity = bytes;
        }
        return static_cast<uint8_t*>(slot.bounce_buf);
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
                trans.flags               = _transfer_data_flags;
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

                slot.chunk = espidf_detail::DataChunk{lease.len, 0, {}, false};
                _tx_remaining -= lease.len;
                auto& transaction     = slot.transaction;
                transaction           = {};
                transaction.flags     = _transfer_data_flags;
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
            // Do not fall through to peek()-based bounce staging while any
            // zero-copy lease is still in flight: peek() reads from the
            // committed cursor, which does not advance until that lease completes.
            for (size_t i = 0; i < _queued_count; ++i) {
                if (slots[(_queue_head + i) % kDmaSlotCount].lease_source != nullptr) {
                    return {};
                }
            }
        }

        // Bounce-staged chunks stay bounded to 2 in-flight descriptors so they
        // never consume more than two temp-pool blocks at once; only zero-copy
        // DMA leases expand up to kDmaSlotCount.
        if (_queued_count >= 2u) {
            return {};
        }

        // Borrow staging memory only for the lengths this chunk will put on
        // the wire. A chunk that waits for input or ends the transfer takes
        // none, and a half-duplex RX phase that starts early gets its buffer.
        uint8_t* tx_buf = nullptr;
        uint8_t* rx_buf = nullptr;
        auto acquire    = [&](size_t tx_len, size_t rx_len, uint8_t*& tx_stage) {
            // Available fallback buffers on idle slots can follow the rotating
            // queue head so repeated bounce chunks reuse at most 2 fallback
            // buffers across the 6-slot ring. Never move storage that belongs
            // to an in-flight descriptor.
            const size_t other_index = (index + 1u) % kDmaSlotCount;
            auto& other              = slots[other_index];
            auto isSlotInFlight      = [&](size_t s) {
                for (size_t q = 0u; q < _queued_count; ++q) {
                    if ((_queue_head + q) % kDmaSlotCount == s) {
                        return true;
                    }
                }
                return false;
            };
            auto reuseFallback = [&](DmaSlot& target, size_t needed, size_t exclude_a, size_t exclude_b) {
                if (needed == 0u || target.bounce_capacity >= needed) {
                    return;
                }
                for (size_t i = 0; i < kDmaSlotCount; ++i) {
                    if (i == exclude_a || i == exclude_b || isSlotInFlight(i)) {
                        continue;
                    }
                    auto& cand = slots[i];
                    if (cand.bounce_capacity >= needed) {
                        std::swap(target.bounce_buf, cand.bounce_buf);
                        std::swap(target.bounce_capacity, cand.bounce_capacity);
                        return;
                    }
                }
            };
            const size_t first = tx_len ? tx_len : rx_len;
            if (tx_len != 0u && rx_len != 0u) {
                // Full-duplex chunks only run when _queued_count == 0.
                reuseFallback(slot, first, index, other_index);
                reuseFallback(other, rx_len, index, other_index);
            } else {
                reuseFallback(slot, first, index, index);
            }
            if (tx_len != 0) {
                tx_buf = staging(slot, tx_len);
                if (tx_buf == nullptr) {
                    return false;
                }
            }
            if (rx_len != 0) {
                rx_buf = staging(tx_len ? other : slot, rx_len);
                if (rx_buf == nullptr) {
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
            _releaseSlot(index, false);
            return lhal::v2::make_unexpected(prepared.error());
        }
        const auto& chunk = *prepared;
        if (chunk.awaiting_tx) {
            return {};
        }
        if (chunk.awaiting_buffers) {
            _releaseSlot(index, false);
            return _waitForBuffers();
        }
        if (chunk.tx == 0 && chunk.rx == 0) {
            _tx_remaining = 0;
            _rx_remaining = 0;
            return {};
        }

        slot.chunk             = chunk;
        auto& transaction      = slot.transaction;
        transaction            = {};
        transaction.flags      = _transfer_data_flags;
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
    if (_tx_remaining == 0 && _rx_remaining == 0) {
        return {};
    }
    auto filled = _fillQueue();
    if (!filled.has_value()) {
        _failTransfer(filled.error());
    }
    return {};
}

result_t<void> Bus_espidf::_finishTransfer()
{
    // Every Access begin/end and every transfer drains through here, mostly
    // with nothing in flight. With no descriptor queued and no byte left to
    // stage, the loop below would only walk an empty queue: _fillQueue touches
    // neither the Source nor the Sink then, and an empty queue with no TX left
    // is the success exit. Errors and totals stay with the callers.
    if (_queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0) {
        return {};
    }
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
    _bus_pin_flags =
        static_cast<uint8_t>((_config.pin_mosi < 0 ? kAccessNoMosi : 0u) | (_config.pin_miso < 0 ? kAccessNoRx : 0u));
    // Dual drives MISO as an output, so an input-only pin (GPIO34-39 on ESP32) cannot take part.
    const bool has_dual = (_config.pin_mosi >= 0 && _config.pin_miso >= 0 && _config.pin_mosi != _config.pin_miso &&
                           GPIO_IS_VALID_OUTPUT_GPIO(_config.pin_mosi) && GPIO_IS_VALID_OUTPUT_GPIO(_config.pin_miso));
    const bool has_quad = (has_dual && _config.pin_d2 >= 0 && _config.pin_d3 >= 0);
    _bus_lane_caps      = static_cast<uint8_t>((has_dual ? kBusLaneDual : 0u) | (has_quad ? kBusLaneQuad : 0u));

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
    if (has_quad) {
        bus_config.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD;
    }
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

    if (_config.pin_dc >= 0 && _config.pin_dc != _config.pin_miso) {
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
    if (_abandoned_dma) {
        return bus::CloseOutcome::partialOrUnknown(error::error_t::TIMEOUT_ERROR);
    }
    auto drained = _finishTransfer();
    if (_queued_count == 0 && _dma_slots) {
        for (auto& slot : _dma_slots->slots) {
            if (slot.bounce_buf) _bounceAllocator().deallocate(slot.bounce_buf);
            slot.bounce_buf      = nullptr;
            slot.bounce_capacity = 0;
        }
    }
    if (!drained.has_value()) {
        // A transfer cut short with nothing queued (e.g. a deferred TX that
        // ran out of input) leaves nothing with the driver: give the SDK bus
        // back as for a stuck CS. Descriptors still queued keep it.
        if (_queued_count == 0) {
            _releaseSharedMisoDc();
            _releaseSdkBus();
        }
        return bus::CloseOutcome::partialOrUnknown(drained.error());
    }
    _clearTransfer();
    if (_transaction_active) {
        auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
        if (!released.has_value()) {
            // Nothing is queued any more: give the SDK bus back as
            // endOperationBackend does for a stuck CS, so other drivers on
            // the host (and the PM lock) do not wait for a close retry.
            _releaseSharedMisoDc();
            _releaseSdkBus();
            return bus::CloseOutcome::partialOrUnknown(released.error());
        }
        _transaction_active = false;
        _active_cs_pin      = -1;
    }

    _releaseSharedMisoDc();
    _releaseSdkBus();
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
    _configured_out_pins      = 0u;
    _bus_lane_caps            = 0u;
    _ready_cs_pin             = -1;
    _access_dc_pin            = -1;
    _access_dc_configured     = false;
    _access_unsupported_flags = 0u;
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
    // Never re-acquire below while this bus still holds the SDK bus.
    _releaseSdkBus();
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

void Bus_espidf::_releaseSdkBus(void)
{
    if (!_sdk_bus_held) return;
    _sdk_bus_held = false;
    ::spi_device_release_bus(_device);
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
    // From here the device exists: a later failure must remove it again
    // instead of leaking the SDK device handle.
    auto fail_after_add = [this](error::error_t err) -> result_t<bool> {
        (void)removeDevice();
        return lhal::v2::make_unexpected(err);
    };

    uint32_t effective_freq_hz = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    // For a DMA bus the SDK bounds this by SPI_LL_DMA_MAX_BIT_LEN / 8.
    size_t max_bytes  = 0;
    auto limit_status = impl_espidf::mapEspErr(::spi_bus_get_max_transaction_len(_host, &max_bytes));
    if (error::isError(limit_status)) {
        return fail_after_add(limit_status);
    }
    // Keep full RX chunks aligned to a cache line on chips such as ESP32-P4.
    // The driver allocates a temporary buffer for an unaligned RX length.
    constexpr size_t kDmaChunkAlignment = 64;
    const size_t chunk_limit            = impl_espidf::minSize(kMaxDmaChunk, max_bytes);
    _max_dma_chunk                      = chunk_limit - chunk_limit % kDmaChunkAlignment;
    if (_max_dma_chunk == 0) {
        return fail_after_add(error::error_t::IO_ERROR);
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

void Bus_espidf::_releaseSharedMisoDc()
{
    if (_access_dc_pin >= 0 && _access_dc_pin == _config.pin_miso) {
        impl_espidf::setPinInputForMiso(_access_dc_pin, _host);
        if (_access_dc_pin < 64) {
            _configured_out_pins &= ~(1ULL << static_cast<unsigned>(_access_dc_pin));
        }
        _access_dc_configured = false;
        _access_dc_pin        = -1;
    }
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_abandoned_dma) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    const auto& cfg = context.config;
    // The previous Access ended with nothing queued unless it was left
    // Stuck, and the recovery before this begin drained it: the drain below
    // runs only for what is still in flight.
    if (!_transferIdle()) {
        auto drained = _finishTransfer();
        if (!drained.has_value()) return drained;
    }
    if (cfg.freq == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!_dma_slots) {
        // The ISR needs internal descriptors even while the cache is disabled.
        // Bounce buffers are acquired on demand. Pool blocks return on
        // completion and fallback buffers stay with the bus until teardown.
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
    // The HAL drives CS itself (spics_io_num = -1), so the SDK bus lock taken
    // per transaction alone lets another device on this host (a driver that
    // does not go through the HAL, e.g. sdspi) transmit between our
    // transactions while our CS is low, and our device receives those bytes.
    // Hold the SDK bus for the whole Access instead. The SDK only accepts an
    // unbounded acquisition, so this is done only when the Access may wait
    // without bound; a bounded Access keeps the per-transaction lock (and the
    // gap) rather than gaining an unbounded wait.
    if (context.runtime.budget.forever()) {
        auto acquired = impl_espidf::mapEspErr(::spi_device_acquire_bus(_device, portMAX_DELAY));
        if (error::isError(acquired)) {
            return lhal::v2::make_unexpected(acquired);
        }
        _sdk_bus_held = true;
    }
    if (dev.value()) {
        ::spi_transaction_t settle = {};
        // Whole byte: from ESP-IDF v6.0 on, the driver rejects a 1-bit transfer on
        // chips such as ESP32-S3 and ESP32-C3 / C6.
        settle.length = 8;
        auto mapped   = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &settle));
        if (error::isError(mapped)) {
            _releaseSharedMisoDc();
            _releaseSdkBus();
            return lhal::v2::make_unexpected(mapped);
        }
    }

    _transaction_active = true;
    _active_cs_pin      = cfg.pin_cs;
    // The CS of the previous Access is most often this one again, already an output.
    auto selected = cfg.pin_cs == _ready_cs_pin ? impl_espidf::setPinLevel(cfg.pin_cs, false)
                                                : _setPinOutputCached(cfg.pin_cs, false);
    if (selected.has_value()) _ready_cs_pin = cfg.pin_cs;
    const auto dc_pin     = spi::detail::resolveDcPin(cfg, _config.pin_dc);
    _access_dc_pin        = dc_pin;
    _access_dc_configured = false;
    uint8_t unsupported   = _bus_pin_flags;
    if (cfg.data_path == spi::DataPath::HalfDuplexSharedMosi) {
        unsupported &= static_cast<uint8_t>(~kAccessNoRx);
        if ((unsupported & kAccessNoMosi) != 0u) unsupported |= kAccessUnsupportedFixed;
    }
    if (cfg.dc_mode == spi::DcMode::Bit || (dc_pin < 0 && cfg.dc_mode == spi::DcMode::Pin)) {
        unsupported |= kAccessUnsupportedFixed;
    }
    if (!cfg.line_widths.allSingle()) {
        const bool has_dual = (_bus_lane_caps & kBusLaneDual) != 0u;
        const bool has_quad = (_bus_lane_caps & kBusLaneQuad) != 0u;
        uint32_t tmp_flags  = 0u;
        if (cfg.data_path != spi::DataPath::HalfDuplex || cfg.dc_mode == spi::DcMode::Bit ||
            !impl_espidf::laneModeFlags(cfg.line_widths.command, has_dual, has_quad, tmp_flags) ||
            !impl_espidf::laneModeFlags(cfg.line_widths.address, has_dual, has_quad, tmp_flags) ||
            !impl_espidf::laneModeFlags(cfg.line_widths.data, has_dual, has_quad, tmp_flags)) {
            unsupported |= kAccessMultiLaneDefault;
        }
    }
    _access_unsupported_flags = unsupported;
    if (selected.has_value() && dc_pin >= 0) {
        if (impl_espidf::isConfiguredOutput(_configured_out_pins, dc_pin)) {
            selected = impl_espidf::setResolvedDC(true, dc_pin, 1);
        } else if (dc_pin == _config.pin_miso) {
            selected = impl_espidf::setPinOutputPreservePull(dc_pin, true);
            if (selected.has_value() && dc_pin < 64) {
                _configured_out_pins |= (1ULL << static_cast<unsigned>(dc_pin));
            }
        } else {
            selected = _setPinOutputCached(dc_pin, true);
        }
        // Either way the pin is now a configured output, unless the begin fails.
        // Under the same contract as setResolvedDC() (a configured D/C pin does
        // not report driver level errors), transferBackend() no longer re-applies
        // output setup on the first transfer of a per-accessor D/C pin.
        _access_dc_configured = selected.has_value();
    }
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
        // Nothing is queued yet: give the SDK bus back as before (see
        // endOperationBackend for why a stuck CS does not keep it).
        _releaseSharedMisoDc();
        _releaseSdkBus();
        return selected;
    }
    return {};
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (!_transaction_active) return {};
    auto drained = _finishTransfer();
    if (!drained.has_value()) {
        // Same rule as teardownBackend: nothing queued, give the SDK bus back.
        if (_queued_count == 0) {
            _releaseSharedMisoDc();
            _releaseSdkBus();
        }
        return drained;
    }
    _clearTransfer();
    // Recover CS only once all driver-owned descriptors have returned.
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) {
        _releaseSharedMisoDc();
        _releaseSdkBus();
        return released;
    }
    _transaction_active = false;
    _active_cs_pin      = -1;
    _releaseSharedMisoDc();
    _releaseSdkBus();
    return {};
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    // The accessor joins its pending transfer before it ends the Access, and
    // that join collects the result and clears the state. Only a transfer
    // left behind (a failed join, descriptors still queued) is collected here.
    result_t<void> finished{};
    if (!_transferCleared()) {
        finished = _takeTransferResult();
        if (_queued_count != 0) {
            // Descriptors are still with the driver: keep the SDK bus until the
            // recovery drains them and raises CS (recoverAccessBackend).
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = finished.error();
            return {};
        }
        _clearTransfer();
    }
    auto released = impl_espidf::setPinLevel(_active_cs_pin, true);
    if (!released.has_value()) {
        // The GPIO driver reported a failed release: retain the pin for close()
        // recovery and keep the failure on the termination axis. The SDK bus
        // is still given back: nothing is queued, and keeping it until a later
        // begin or close arrives could stop other drivers on this host (and
        // keep the PM lock) indefinitely. This restores the per-transaction
        // locking the bus had before the Access-wide hold.
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = released.error();
        _releaseSharedMisoDc();
        _releaseSdkBus();
        return finished;
    }
    _transaction_active    = false;
    _active_cs_pin         = -1;
    context.runtime.ending = bus::EndState::Released;
    _releaseSharedMisoDc();
    _releaseSdkBus();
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
    // The accessor joins the previous transfer first, which collects its
    // result and clears the state: only what that join left behind is
    // collected here.
    if (!_transferCleared()) {
        auto previous = _takeTransferResult();
        if (_queued_count == 0) {
            _clearTransfer();
        }
        if (!previous.has_value()) {
            return previous;
        }
    }
    if (!_transaction_active || cfg.freq == 0 || _device == nullptr || desc.command_bytes > 4 ||
        desc.address_bytes > 4) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Pin availability, D/C mode and default line widths are fixed for the
    // Access and folded into _access_unsupported_flags at begin.
    if (_access_unsupported_flags != 0u) {
        if ((_access_unsupported_flags & kAccessUnsupportedFixed) != 0u ||
            ((_access_unsupported_flags & kAccessMultiLaneDefault) != 0u && !desc.override_line_widths) ||
            ((_access_unsupported_flags & kAccessNoMosi) != 0u &&
             (tx_len > 0 || desc.command_bytes > 0 || desc.address_bytes > 0)) ||
            ((_access_unsupported_flags & kAccessNoRx) != 0u && rx_len > 0)) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
    }
    const spi::PhaseWidths widths = desc.override_line_widths ? desc.line_widths : cfg.line_widths;
    uint32_t cmd_flags            = 0u;
    uint32_t addr_flags           = 0u;
    uint32_t data_flags           = 0u;
    if (!widths.allSingle()) {
        const bool has_dual = (_bus_lane_caps & kBusLaneDual) != 0u;
        const bool has_quad = (_bus_lane_caps & kBusLaneQuad) != 0u;
        if (cfg.data_path != spi::DataPath::HalfDuplex || cfg.dc_mode == spi::DcMode::Bit ||
            !impl_espidf::laneModeFlags(widths.command, has_dual, has_quad, cmd_flags) ||
            !impl_espidf::laneModeFlags(widths.address, has_dual, has_quad, addr_flags) ||
            !impl_espidf::laneModeFlags(widths.data, has_dual, has_quad, data_flags)) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
    }
    // Resolved by the begin of this Access, which also made it an output.
    const types::gpio_number_t dc_pin = _access_dc_pin;

    const bool held_sdk_bus = _sdk_bus_held;
    auto dev                = ensureDevice(cfg);
    if (!dev.has_value()) {
        return lhal::v2::make_unexpected(dev.error());
    }
    // Recreating the device gives the SDK bus back (removeDevice). The public
    // API does not change the configuration inside an Access, but keep the
    // Access-wide hold if it ever happens.
    if (held_sdk_bus && !_sdk_bus_held) {
        auto acquired = impl_espidf::mapEspErr(::spi_device_acquire_bus(_device, portMAX_DELAY));
        if (error::isError(acquired)) return lhal::v2::make_unexpected(acquired);
        _sdk_bus_held = true;
    }

    const bool has_phase_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_phase_dc && desc.dc_level_valid) {
        auto pin_2 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, desc.dc_level ? 1 : 0);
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

    // True while D/C still holds the High restored after a per-phase
    // command phase. A data phase asking for High then has nothing to write.
    bool dc_high_after_command = false;
    if (desc.command_bytes > 0) {
        auto pin_3 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, desc.command_dc_level);
        if (!pin_3.has_value()) return fail(pin_3.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA | cmd_flags;
        trans.length              = desc.command_bytes * 8u;
        for (uint8_t i = 0; i < desc.command_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.command, i, desc.command_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = !error::isError(mapped);
        if (has_phase_dc) {
            // Restore the data-side High after a per-phase command. With
            // no per-phase level this write is skipped: the legacy
            // dc_level (applied above) must hold through the data phase.
            auto pin_4 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, 1);
            if (!pin_4.has_value()) return fail(pin_4.error());
            dc_high_after_command = true;
        }
        if (error::isError(mapped)) {
            return fail(mapped);
        }
    }

    if (desc.address_bytes > 0) {
        // The address phase drives D/C again: its writes all stay.
        dc_high_after_command = false;
        auto pin_5            = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, desc.address_dc_level);
        if (!pin_5.has_value()) return fail(pin_5.error());
        ::spi_transaction_t trans = {};
        trans.flags               = SPI_TRANS_USE_TXDATA | addr_flags;
        trans.length              = desc.address_bytes * 8u;
        for (uint8_t i = 0; i < desc.address_bytes; ++i) {
            trans.tx_data[i] = impl_espidf::metaByte(desc.address, i, desc.address_bytes);
        }
        auto mapped = impl_espidf::mapEspErr(::spi_device_polling_transmit(_device, &trans));
        meta_sent   = meta_sent || !error::isError(mapped);
        if (has_phase_dc) {
            auto pin_6 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, 1);
            if (!pin_6.has_value()) return fail(pin_6.error());
        }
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

    if (!(dc_high_after_command && desc.data_dc_level > 0)) {
        auto pin_7 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, desc.data_dc_level);
        if (!pin_7.has_value()) return fail(pin_7.error());
    }
    if (has_phase_dc && desc.data_dc_level < 0) {
        auto pin_8 = impl_espidf::setResolvedDC(_access_dc_configured, dc_pin, 1);
        if (!pin_8.has_value()) return fail(pin_8.error());
    }

    _transfer_owner      = owner;
    _transfer_src        = src;
    _transfer_dst        = dst;
    _tx_remaining        = tx_len;
    _rx_remaining        = rx_len;
    _transfer_data_flags = data_flags;
    _sequential          = cfg.data_path != spi::DataPath::FullDuplex;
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

result_t<bool> Bus_espidf::waitTransferStepBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_transfer_owner != owner) {
        return false;
    }
    if (_advancing_transfer) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (_queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0) {
        return false;
    }
    if (_queued_count != 0) {
        auto collected = _collectChunk(portMAX_DELAY);
        if (!collected.has_value()) {
            _failTransfer(collected.error());
            return lhal::v2::make_unexpected(collected.error());
        }
    }
    auto advanced = _advanceTransfer();
    if (!advanced.has_value()) {
        return lhal::v2::make_unexpected(advanced.error());
    }
    return _queued_count != 0 || _tx_remaining != 0 || _rx_remaining != 0;
}

}  // namespace lhal::v2::spi

#endif

#endif
