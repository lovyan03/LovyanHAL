// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_BLOCK_HPP_
#define LHAL_DATA_BLOCK_HPP_

#include "../data.hpp"
#include "../memory/allocator.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace lhal::v2::data {

class MuxFrameDecoder;

// A Source backed by a queue of allocator runs. addBlock() takes one
// caller-owned allocation. Mux payloads are packed into a Temp-pool run so
// a backend can hand that storage to DMA without copying it again.
//
// Each run tracks a read cursor and the bytes lent to DMA after it. Lent
// bytes always form a prefix of the unread stream, so DMA never sends a
// later byte before an earlier one. Bytes on loan cannot be peeked or
// advanced; they leave the queue when the lease is committed.
//
// Lending is opt-in (DmaLending::On). It reads the queued runs directly,
// so it bypasses peek(), advance() and eof(). A derivation that changes
// what those report keeps the default, and a backend copies through the
// overridden methods instead.

class BlockSource : public Source {
public:
    static constexpr size_t kMaxBlocks = 32;
    // A run starts as one pool block and grows by whole blocks up to these
    // limits. Starting small keeps a stream that received one payload from
    // holding pool blocks that the credit grant counted for other streams.
    // The byte limit matches the largest DMA transaction a backend issues,
    // so one lease can cover a whole run.
    static constexpr size_t kMaxRunBlocks = 5;
    static constexpr size_t kMaxRunBytes  = 1280;

    //! Whether a DMA backend may send the queued runs in place.
    enum class DmaLending : uint8_t { Off, On };

    BlockSource() : BlockSource{memory::defaultAllocator()}
    {
    }

    explicit BlockSource(memory::Allocator& alloc, DmaLending lending = DmaLending::Off)
        : _alloc{&alloc}, _lending{lending}
    {
    }

    ~BlockSource()
    {
        // Runs still on loan stay allocated: DMA may still read them. A
        // backend that cannot reclaim its descriptors detaches them first.
        releaseAll();
    }

    BlockSource(const BlockSource&)            = delete;
    BlockSource& operator=(const BlockSource&) = delete;
    BlockSource(BlockSource&&)                 = delete;
    BlockSource& operator=(BlockSource&&)      = delete;

    bool addBlock(uint8_t* block, size_t valid_len)
    {
        if (_count >= kMaxBlocks || block == nullptr || valid_len == 0 || valid_len > UINT16_MAX) {
            return false;
        }
        _blocks[_count] = Block{block, static_cast<uint16_t>(valid_len), static_cast<uint16_t>(valid_len), 0, 0};
        ++_count;
        return true;
    }

    size_t blockCount() const
    {
        return _count;
    }

    //! Monotonic count of consumed (freed) runs over this source's lifetime.
    //! Feeds the credit notifier's "receiver made progress" signal; unlike an
    //! allocator-wide free counter it cannot be advanced by the sender's own
    //! outgoing frames (which would self-trigger an endless Credit loop).
    size_t releasedTotal() const
    {
        return _released_total;
    }

    //! Unread bytes that are not on loan to DMA.
    size_t totalBuffered() const
    {
        size_t total = 0;
        for (size_t i = 0; i < _count; ++i) {
            total += readableBytes(_blocks[i]);
        }
        return total;
    }

    //! Drop every byte that is not on loan. A run with a lease keeps only
    //! the lent bytes and is freed when the lease is released. Lent bytes
    //! returned unused are dropped as well; they never become readable.
    void releaseAll()
    {
        size_t kept = 0;
        for (size_t i = 0; i < _count; ++i) {
            Block block = _blocks[i];
            if (block.leased == 0) {
                freeRun(block);
                continue;
            }
            block.valid     = static_cast<uint16_t>(block.cursor + block.leased);
            block.capacity  = block.valid;
            block.discarded = true;
            _blocks[kept++] = block;
        }
        for (size_t i = kept; i < _count; ++i) {
            _blocks[i] = {};
        }
        _count = kept;
    }

    // ---- Source interface ----

    result_t<ConstDataSpan> peek(size_t max_len) override
    {
        // A new peek ends the previous borrow.
        _front_borrowed = false;
        dropConsumedFront();
        if (_count == 0 || max_len == 0 || _blocks[0].leased != 0) {
            return ConstDataSpan{};
        }
        auto& front     = _blocks[0];
        size_t remain   = front.valid - front.cursor;
        size_t take     = remain < max_len ? remain : max_len;
        _front_borrowed = take != 0;
        return ConstDataSpan{front.data + front.cursor, take};
    }

    result_t<void> advance(size_t N) override
    {
        _front_borrowed = false;
        dropConsumedFront();
        if (N != 0 && _count != 0 && _blocks[0].leased != 0) {
            // peek() reports nothing while the front is on loan, so there
            // is nothing a caller could have consumed.
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        while (N > 0 && _count > 0) {
            auto& front = _blocks[0];
            if (front.leased != 0) {
                break;
            }
            size_t remain = front.valid - front.cursor;
            if (N < remain) {
                front.cursor = static_cast<uint16_t>(front.cursor + N);
                N            = 0;
            } else {
                N -= remain;
                eraseBlock(0);
            }
        }
        return {};
    }

    bool eof() const override
    {
        for (size_t i = 0; i < _count; ++i) {
            if (_blocks[i].leased != 0 || _blocks[i].cursor < _blocks[i].valid) {
                return false;
            }
        }
        return true;
    }

private:
    friend class MuxFrameDecoder;

    struct DeferredAllocatorBinding {};

    // Mux receive queues are read only through this class, so they lend.
    explicit BlockSource(DeferredAllocatorBinding) : _alloc{nullptr}, _lending{DmaLending::On}
    {
    }

    void bindAllocatorOnce(memory::Allocator& alloc)
    {
        LHAL_ASSERT(_alloc == nullptr, "BlockSource allocator may only be bound once");
        if (_alloc == nullptr) {
            _alloc = &alloc;
        }
    }

    // Offsets are 16-bit. A run's usable capacity is clamped to UINT16_MAX
    // even when the allocation behind it is larger.
    struct Block {
        uint8_t* data     = nullptr;
        uint16_t capacity = 0;
        uint16_t valid    = 0;
        uint16_t cursor   = 0;
        uint16_t leased   = 0;  // bytes after cursor on loan to DMA
        // A detached lease still holds this run: freeing it is left to
        // whichever of the two lets go last.
        detail::SharedDmaRun* shared = nullptr;
        // Like `shared`, but no memory was left even for the shared
        // record. DMA may still read the head, so the run is never freed.
        bool pinned = false;
        // releaseAll() dropped this run's unlent bytes. Lent bytes that
        // come back unused are dropped too instead of becoming readable.
        bool discarded = false;
    };

    // DMA may be reading a run that is on loan, shared with a detached
    // lease or pinned. A write next to those bytes could share a cache
    // line with them, and releaseAll() may have cut a lent run down to
    // its lent bytes. A payload for such a tail starts a new run.
    static bool takesAppends(const Block& block)
    {
        return block.leased == 0 && block.shared == nullptr && !block.pinned;
    }

    static size_t readableBytes(const Block& block)
    {
        const size_t taken = static_cast<size_t>(block.cursor) + block.leased;
        return taken >= block.valid ? 0 : static_cast<size_t>(block.valid) - taken;
    }

    static uint16_t clampCapacity(size_t bytes)
    {
        return static_cast<uint16_t>(bytes < UINT16_MAX ? bytes : UINT16_MAX);
    }

    // The bytes on loan still wait for the backend's release, so an empty
    // peek during a lease is a pause rather than the end of the data.
    bool awaitsRefill() const override
    {
        for (size_t i = 0; i < _count; ++i) {
            if (_blocks[i].leased != 0) {
                return true;
            }
        }
        return false;
    }

    // Pack a mux payload onto the tail run, grow that run in the pool, or
    // take a new one-block run. Never waits for space. The bytes stay in
    // pool storage so they count against the credit grant and a DMA lease
    // can use them in place. Returns false when the queue or the pool
    // cannot take the payload; the caller retries the same bytes.
    bool appendPayload(const uint8_t* bytes, size_t len)
    {
        const size_t block_size = memory::Allocator::tempBlockSize();
        if (_alloc == nullptr || bytes == nullptr || len == 0 || len > block_size || len > UINT16_MAX) {
            return false;
        }
        if (_count > 0 && takesAppends(_blocks[_count - 1])) {
            Block& tail = _blocks[_count - 1];
            if (len <= static_cast<size_t>(tail.capacity - tail.valid) || growTail(tail, len)) {
                ::memcpy(tail.data + tail.valid, bytes, len);
                tail.valid = static_cast<uint16_t>(tail.valid + len);
                return true;
            }
        }
        if (_count >= kMaxBlocks || _alloc->largestFreeRun() == 0) {
            return false;
        }
        auto* run = static_cast<uint8_t*>(_alloc->allocate(block_size, memory::usage_t::Temp));
        if (run == nullptr) {
            return false;
        }
        if (!_alloc->isTempPoolAllocation(run)) {
            // A fallback buffer is outside the credit grant. Do not retry
            // in this call: the failed heap attempt may have released pool
            // memory as a side effect, and accepting that on a second try
            // would hide the miss.
            _alloc->deallocate(run);
            return false;
        }
        ::memcpy(run, bytes, len);
        _blocks[_count] = Block{run, clampCapacity(block_size), static_cast<uint16_t>(len), 0, 0};
        ++_count;
        return true;
    }

    // Grow a tail that takes appends by whole pool blocks, in place or by
    // a move within the pool. While a peek() caller holds a span of the
    // front run, that run grows only in place: the span stays valid until
    // the caller's next peek() or advance().
    bool growTail(Block& tail, size_t len)
    {
        const size_t block_size = memory::Allocator::tempBlockSize();
        if (tail.data == nullptr) {
            return false;
        }
        const size_t blocks = (static_cast<size_t>(tail.valid) + len + block_size - 1) / block_size;
        if (blocks > kMaxRunBlocks || blocks > kMaxRunBytes / block_size || blocks * block_size > UINT16_MAX) {
            return false;
        }
        const size_t bytes = blocks * block_size;
        if (_front_borrowed && &tail == &_blocks[0]) {
            if (!_alloc->resizeTempInPlace(tail.data, bytes)) {
                return false;
            }
        } else {
            auto* grown = static_cast<uint8_t*>(_alloc->reallocateInTempPool(tail.data, tail.valid, bytes));
            if (grown == nullptr) {
                return false;
            }
            tail.data = grown;
        }
        tail.capacity = clampCapacity(bytes);
        return true;
    }

    detail::DmaLease acquireDmaLease(size_t max_len) override
    {
        if (_lending != DmaLending::On || max_len == 0) {
            return {};
        }
        // Lend from the first unread byte that is not on loan. Runs before
        // it are fully lent, so the wire order matches the queue order.
        for (size_t i = 0; i < _count; ++i) {
            Block& block        = _blocks[i];
            const size_t unlent = readableBytes(block);
            if (unlent == 0) {
                continue;
            }
            if (block.data == nullptr) {
                return {};
            }
            const size_t take   = unlent < max_len ? unlent : max_len;
            const size_t offset = static_cast<size_t>(block.cursor) + block.leased;
            block.leased        = static_cast<uint16_t>(block.leased + take);
            return detail::DmaLease{block.data + offset, take};
        }
        return {};
    }

    void releaseDmaLease(detail::DmaLease lease, bool committed) override
    {
        if (lease.ptr == nullptr || lease.len == 0 || lease.len > UINT16_MAX) {
            return;
        }
        if (committed) {
            // The oldest lease starts at the front run's cursor.
            if (_count == 0) {
                return;
            }
            Block& front = _blocks[0];
            if (front.data == nullptr || front.data + front.cursor != lease.ptr || front.leased < lease.len) {
                return;
            }
            front.cursor = static_cast<uint16_t>(front.cursor + lease.len);
            front.leased = static_cast<uint16_t>(front.leased - lease.len);
            if (front.leased == 0 && front.cursor >= front.valid) {
                eraseBlock(0);
            }
            return;
        }
        // Only the latest lease returns unused: it ends where lending stops.
        for (size_t i = _count; i-- > 0;) {
            Block& block = _blocks[i];
            if (block.leased == 0) {
                continue;
            }
            const uint8_t* lent_end = block.data + block.cursor + block.leased;
            if (block.leased >= lease.len && lease.ptr + lease.len == lent_end) {
                block.leased = static_cast<uint16_t>(block.leased - lease.len);
                if (block.discarded) {
                    // The caller already dropped these bytes.
                    block.valid = static_cast<uint16_t>(block.cursor + block.leased);
                    if (block.leased == 0) {
                        eraseBlock(i);
                    }
                }
            }
            return;
        }
    }

    // Only the lent bytes leave with the failed transfer. Unlent bytes
    // after them in the same run stay queued: moved to a new allocation,
    // or, without memory for that, left in a run that the queue and the
    // backend share. A run with nothing left to read leaves the queue.
    detail::DetachedDmaStorage detachDmaLease(detail::DmaLease lease) override
    {
        if (lease.ptr == nullptr || lease.len == 0) {
            return {};
        }
        for (size_t i = 0; i < _count; ++i) {
            Block& block            = _blocks[i];
            const uint8_t* lent     = block.data + block.cursor;
            const uint8_t* lent_end = lent + block.leased;
            if (block.leased == 0 || lease.ptr < lent || lease.ptr + lease.len > lent_end) {
                continue;
            }
            const size_t taken = static_cast<size_t>(block.cursor) + block.leased;
            const size_t tail  = block.valid > taken ? block.valid - taken : 0;
            if (block.shared != nullptr) {
                detail::SharedDmaRun* shared = block.shared;
                void* run                    = block.data;
                if (tail == 0) {
                    // The queue's hold goes to the backend.
                    removeBlock(i);
                } else {
                    shared->retain();
                    keepTail(block, taken);
                }
                return detail::DetachedDmaStorage{run, {}, shared};
            }
            if (block.pinned) {
                // The run stays allocated for good; the owner keeps the
                // pool storage alive while DMA may read it.
                if (tail == 0) {
                    removeBlock(i);
                } else {
                    keepTail(block, taken);
                }
                return detail::DetachedDmaStorage{nullptr, _alloc->share()};
            }
            if (tail == 0) {
                detail::DetachedDmaStorage storage{block.data, _alloc->share()};
                removeBlock(i);
                return storage;
            }
            auto* moved = static_cast<uint8_t*>(_alloc->allocate(tail, memory::usage_t::Temp));
            if (moved != nullptr) {
                detail::DetachedDmaStorage storage{block.data, _alloc->share()};
                ::memcpy(moved, block.data + taken, tail);
                const size_t block_size = memory::Allocator::tempBlockSize();
                const size_t capacity =
                    _alloc->isTempPoolAllocation(moved) ? (tail + block_size - 1) / block_size * block_size : tail;
                _blocks[i] = Block{moved, clampCapacity(capacity), static_cast<uint16_t>(tail), 0, 0};
                return storage;
            }
            auto* shared = detail::SharedDmaRun::create(block.data, _alloc->share());
            if (shared != nullptr) {
                shared->retain();
                block.shared = shared;
                keepTail(block, taken);
                return detail::DetachedDmaStorage{block.data, {}, shared};
            }
            block.pinned = true;
            keepTail(block, taken);
            return detail::DetachedDmaStorage{nullptr, _alloc->share()};
        }
        return {};
    }

    // Drop the detached bytes from a run and keep the rest readable.
    static void keepTail(Block& block, size_t taken)
    {
        block.cursor = static_cast<uint16_t>(taken);
        block.leased = 0;
    }

    void dropConsumedFront()
    {
        while (_count > 0 && _blocks[0].leased == 0 && _blocks[0].cursor >= _blocks[0].valid) {
            eraseBlock(0);
        }
    }

    void freeRun(const Block& block)
    {
        if (block.shared != nullptr) {
            if (block.shared->release()) {
                ++_released_total;
            }
            return;
        }
        if (_alloc != nullptr && block.data != nullptr && !block.pinned) {
            _alloc->deallocate(block.data);
            ++_released_total;
        }
    }

    void eraseBlock(size_t index)
    {
        if (index >= _count) {
            return;
        }
        freeRun(_blocks[index]);
        removeBlock(index);
    }

    void removeBlock(size_t index)
    {
        for (size_t i = index + 1; i < _count; ++i) {
            _blocks[i - 1] = _blocks[i];
        }
        _blocks[_count - 1] = {};
        --_count;
    }

    memory::Allocator* _alloc = nullptr;
    DmaLending _lending       = DmaLending::Off;
    Block _blocks[kMaxBlocks] = {};
    size_t _count             = 0;
    size_t _released_total    = 0;
    // peek() lent a span of the front run that the caller may still read.
    bool _front_borrowed = false;
};

}  // namespace lhal::v2::data

#endif
