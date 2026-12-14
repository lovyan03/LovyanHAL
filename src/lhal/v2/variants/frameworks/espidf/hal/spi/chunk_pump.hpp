// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_CHUNK_PUMP_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_CHUNK_PUMP_HPP

#include "../../../../../hal/bus/operation.hpp"
#include "../../../../../hal/data.hpp"
#include "../../../../../hal/error.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

/*!
  Source/Sink chunk pump for the ESP-IDF SPI master backend's double bounce
  buffers. Pure functions over the portable data contracts — no IDF types —
  so the seam policies (spec/design/spi.md §backend 実装 seam) they encode
  stay natively testable: the transactional underflow distinction, the
  full-duplex common clipping, and the lend-paced RX commit with the
  zero-lend degrade.

  The TX bytes are consumed into the bounce buffer at prepare time (staging
  semantics, the same consumption point as the I2C tier-B staging default).
  RX is also paced at prepare time: the Sink lend is retained until the
  corresponding wire chunk completes, so the backend never schedules
  RX-only clocks for bytes the Sink did not offer to accept. A continuing
  TX-only phase still samples MISO physically, as every SPI transmit does,
  but does not expose or account those bytes as requested RX.
 */
namespace lhal::v2::spi {
namespace espidf_detail {

struct DataChunk {
    size_t tx = 0;
    size_t rx = 0;
    data::DataSpan rx_lend{};
    bool awaiting_tx = false;
    // The chunk is sized but its staging buffers are unavailable. Nothing
    // was consumed; prepare it again once memory is returned.
    bool awaiting_buffers = false;
};

inline bool chunkUsesBothBuffers(const DataChunk& chunk)
{
    return chunk.tx > 0 && chunk.rx > 0;
}

inline int rxBufferIndexForChunk(const DataChunk& chunk, int tx_idx)
{
    return chunkUsesBothBuffers(chunk) ? (tx_idx ^ 1) : tx_idx;
}

inline bool canPrepareNextWhileInFlight(const DataChunk& front)
{
    // An RX chunk owns a retained Sink lend until completion. Calling
    // reserve() for the next chunk first would invalidate that borrow.
    return front.rx == 0;
}

inline size_t minSize(size_t a, size_t b)
{
    return a < b ? a : b;
}

/*!
  @brief Stage the next chunk: consume TX bytes into `dma_buf` and schedule
  the paired RX length.

  Full duplex (`sequential == false`) clips the pair to the common TX span,
  RX remainder, and Sink lend so both sides cover the same wire window;
  `sequential` (single-lane half duplex) runs TX chunks first, then RX-only
  chunks. A stalled Source (empty peek while attached) aborts with
  `BUFFER_UNDERFLOW`; a detached Source that ran dry ends the TX side
  naturally and the RX side continues single-sided. A zero Sink lend ends
  only the RX side before any corresponding clocks are emitted.

  `acquire(tx_len, rx_len, tx_stage)` runs once the chunk's final TX and RX
  lengths are known and before any byte is consumed. It provides the
  staging buffers for exactly that pair (TX at `tx_stage`) or returns false,
  which yields `awaiting_buffers` with the Source untouched. A chunk that
  waits for input or ends the transfer never asks for buffers.
 */
template <class AcquireBuffers>
inline result_t<DataChunk> prepareChunkWith(data::Source* src, size_t& tx_remaining, data::Sink* dst,
                                            size_t& rx_remaining, size_t max_len, bool sequential,
                                            AcquireBuffers&& acquire)
{
    data::ConstDataSpan tx_span{};
    bool can_tx = src != nullptr && tx_remaining > 0 && !src->eof();
    if (can_tx) {
        auto peeked = src->peek(minSize(tx_remaining, max_len));
        if (!peeked.has_value()) {
            return lhal::v2::make_unexpected(peeked.error());
        }
        tx_span = peeked.value().first(minSize(tx_remaining, max_len));
        if (tx_span.size == 0) {
            if (!src->closed()) {
                if (rx_remaining == 0 && data::detail::SourceReadiness::awaitsRefill(*src)) {
                    return DataChunk{0, 0, {}, true};
                }
                // Transactional underflow policy: an empty peek from a
                // producer that is still attached is a stall, not a natural
                // short transfer — completing here would put a silently
                // truncated write on the wire and report success.
                return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            can_tx       = false;
            tx_remaining = 0;
        }
    }

    data::DataSpan rx_lend{};
    bool can_rx = dst != nullptr && rx_remaining > 0 && !dst->closed();
    if (!can_rx) {
        rx_remaining = 0;
    }
    // Sequential half duplex must finish the TX phase before asking the Sink:
    // reserve() creates a borrow that must remain valid until this exact
    // chunk's commit, so reserving for a later RX phase here would hold it
    // across unrelated TX chunks.
    if (can_rx && !(can_tx && sequential)) {
        auto reserved = dst->reserve(minSize(rx_remaining, max_len));
        if (!reserved.has_value()) {
            return lhal::v2::make_unexpected(reserved.error());
        }
        rx_lend = reserved.value().first(minSize(rx_remaining, max_len));
        if (rx_lend.size == 0) {
            can_rx       = false;
            rx_remaining = 0;
        }
    } else {
        can_rx = false;
    }

    size_t tx_chunk = 0;
    size_t rx_chunk = 0;
    if (can_tx && can_rx && !sequential) {
        const size_t common = minSize(tx_span.size, rx_lend.size);
        tx_chunk            = common;
        rx_chunk            = common;
    } else if (can_tx) {
        tx_chunk = minSize(tx_span.size, max_len);
    } else if (can_rx) {
        rx_chunk = rx_lend.size;
    }

    if (tx_chunk == 0 && rx_chunk == 0) {
        return DataChunk{};
    }
    uint8_t* dma_buf = nullptr;
    if (!acquire(tx_chunk, rx_chunk, dma_buf) || (tx_chunk > 0 && dma_buf == nullptr)) {
        DataChunk waiting{};
        waiting.awaiting_buffers = true;
        return waiting;
    }

    if (tx_chunk > 0) {
        std::memcpy(dma_buf, tx_span.data, tx_chunk);
        auto advanced = src->advance(tx_chunk);
        if (!advanced.has_value()) {
            return lhal::v2::make_unexpected(advanced.error());
        }
        tx_remaining -= tx_chunk;
    }
    if (rx_chunk > 0) {
        rx_remaining -= rx_chunk;
    }
    return DataChunk{tx_chunk, rx_chunk, rx_lend.first(rx_chunk)};
}

/*! @brief prepareChunkWith() staging TX into a caller-owned `dma_buf` of `max_len` bytes. */
inline result_t<DataChunk> prepareChunk(data::Source* src, size_t& tx_remaining, data::Sink* dst, size_t& rx_remaining,
                                        uint8_t* dma_buf, size_t max_len, bool sequential)
{
    return prepareChunkWith(src, tx_remaining, dst, rx_remaining, max_len, sequential,
                            [dma_buf](size_t, size_t, uint8_t*& tx_stage) {
                                tx_stage = dma_buf;
                                return true;
                            });
}

/*!
  @brief Account a finished chunk and commit its pre-reserved RX lend.

  prepareChunk() bounded the wire RX length to `rx_lend.size`, and no later
  reserve is allowed before this commit because it would invalidate the
  retained borrow. Consequently every byte clocked for RX has a destination
  and completeChunk() never needs to drop or redistribute a chunk tail.
 */
inline result_t<void> completeChunk(data::Sink* dst, const uint8_t* dma_buf, const DataChunk& chunk,
                                    bus::TransferTotals& totals)
{
    if (chunk.tx > 0) {
        totals.tx += chunk.tx;
    }
    if (chunk.rx > 0) {
        if (dst == nullptr || chunk.rx_lend.data == nullptr || chunk.rx_lend.size < chunk.rx) {
            return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        }
        std::memcpy(chunk.rx_lend.data, dma_buf, chunk.rx);
        auto committed = dst->commit(chunk.rx);
        if (!committed.has_value()) {
            return lhal::v2::make_unexpected(committed.error());
        }
        totals.rx += chunk.rx;
    }
    return {};
}

}  // namespace espidf_detail
}  // namespace lhal::v2::spi

#endif
