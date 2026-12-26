// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_HAL_DISPLAY_STRIP_RING_HPP_
#define LHAL_V2_HAL_DISPLAY_STRIP_RING_HPP_

#include "../data.hpp"

#include <algorithm>
#include <atomic>
#include <utility>

namespace lhal::v2::display::detail {

// Producers reserve in order and publish pixels independently through bytes.
// The serialized pump retires a cell only after its last DMA fragment returns.
class StripRing final : public data::Source {
    struct Cell {
        uint8_t* pixels = nullptr;
        std::atomic<size_t> bytes{0};
    };

public:
    static constexpr size_t kMaxBlocks = 16, kMaxPendingStreams = 4;
    class WriteSlot {
        friend class StripRing;
        StripRing* owner = nullptr;
        Cell* cell       = nullptr;
        uint32_t idx     = 0;
        size_t len       = 0;

    public:
        WriteSlot()                            = default;
        WriteSlot(const WriteSlot&)            = delete;
        WriteSlot& operator=(const WriteSlot&) = delete;
        WriteSlot(WriteSlot&& o) noexcept
        {
            *this = std::move(o);
        }
        WriteSlot& operator=(WriteSlot&& o) noexcept
        {
            if (this != &o) {
                if (owner) owner->abort();
                owner = std::exchange(o.owner, nullptr);
                cell  = o.cell;
                idx   = o.idx;
                len   = o.len;
            }
            return *this;
        }
        ~WriteSlot()
        {
            if (owner) owner->abort();
        }
        explicit operator bool() const
        {
            return owner != nullptr;
        }
        uint32_t index() const
        {
            return idx;
        }
        uint8_t* data() const
        {
            return owner ? cell->pixels : nullptr;
        }
        size_t size() const
        {
            return len;
        }
        result_t<void> commit()
        {
            if (!owner) return make_unexpected(error::error_t::INVALID_STATE);
            if (std::exchange(owner, nullptr)->closed()) return make_unexpected(error::error_t::CLOSED);
            cell->bytes.store(len, std::memory_order_release);
            return {};
        }
    };
    StripRing(size_t n, size_t bytes, memory::Allocator& alloc) : pool(alloc), cap(n), capacity(bytes)
    {
        if (!n || n > kMaxBlocks || !bytes) return;
        for (size_t i = 0; i < n; i++) {
            cells[i].pixels = static_cast<uint8_t*>(pool.allocate(bytes, memory::usage_t::PersistentDma));
            if (!cells[i].pixels) return;
        }
        ok = true;
    }
    ~StripRing() override
    {
        for (auto& c : cells)
            if (c.pixels) pool.deallocate(c.pixels);
    }
    bool valid() const
    {
        return ok;
    }
    void abort()
    {
        stopped.store(true, std::memory_order_release);
    }
    bool closed() const override
    {
        return stopped.load(std::memory_order_acquire);
    }
    bool awaitsRefill() const override
    {
        return !closed();
    }
    bool hasPendingWork() const
    {
        return pending || remaining || claimed.load() + base != retired.load();
    }
    size_t freeBlocks() const noexcept
    {
        const auto done = retired.load(std::memory_order_acquire);
        const auto used = static_cast<uint32_t>(base + claimed.load(std::memory_order_relaxed) - done);
        return (used < cap) ? (cap - used) : 0u;
    }
    bool allStreamBytesLeased() const noexcept
    {
        return remaining == leased;
    }
    // Only the frame owner updates the reservation bounds, between producer groups.
    result_t<void> beginStream(size_t total, size_t step)
    {
        if (closed()) return make_unexpected(error::error_t::CLOSED);
        if (!step || step > capacity || !total) return make_unexpected(error::error_t::INVALID_ARGUMENT);
        if (pending >= kMaxPendingStreams || claimed.load() != count) return make_unexpected(error::error_t::BUSY);
        ++pending;
        base += count;
        first = (first + count) % cap;
        // The strip count cannot exceed the 16-bit frame height.
        count  = static_cast<uint32_t>(1 + (total - 1) / step);
        stride = step;
        last   = total - (count - 1) * step;
        claimed.store(0, std::memory_order_relaxed);
        return {};
    }
    result_t<bool> tryBorrow(WriteSlot& out)
    {
        out = WriteSlot{};
        uint32_t i;
        do {
            if (closed()) return make_unexpected(error::error_t::CLOSED);
            // Read the retirement frontier first. Another producer may have
            // claimed and retired our old index while we were preempted.
            const auto done = retired.load(std::memory_order_acquire);
            i               = claimed.load(std::memory_order_relaxed);
            if (i >= count) return true;
            if (uint32_t(base + i - done) >= cap) return false;
        } while (!claimed.compare_exchange_weak(i, i + 1, std::memory_order_relaxed));
        out.owner = this;
        out.cell  = &cells[(first + i) % cap];
        out.idx   = i;
        out.len   = i + 1 == count ? last : stride;
        return true;
    }
    result_t<bool> tryPrepareReadyStream(size_t total)
    {
        if (closed()) return make_unexpected(error::error_t::CLOSED);
        if (remaining || !pending || !cells[head].bytes.load(std::memory_order_acquire)) return false;
        --pending;
        remaining = total;
        return true;
    }
    bool eof() const override
    {
        return !remaining;
    }
    result_t<data::ConstDataSpan> peek(size_t max) override
    {
        if (closed()) return make_unexpected(error::error_t::CLOSED);
        if (leased || !remaining || std::exchange(missed, false)) return data::ConstDataSpan{};
        auto& c        = cells[head];
        const size_t n = c.bytes.load(std::memory_order_acquire);
        if (!n) return data::ConstDataSpan{};
        return data::ConstDataSpan{c.pixels + offset, std::min(max, n - offset)};
    }
    result_t<void> advance(size_t n) override
    {
        if (closed()) return make_unexpected(error::error_t::CLOSED);
        if (leased || n > remaining) return make_unexpected(error::error_t::INVALID_ARGUMENT);
        auto limit = cells[head].bytes.load(std::memory_order_acquire);
        if (n > limit - offset) return make_unexpected(error::error_t::INVALID_ARGUMENT);
        if (n) consume(n);
        return {};
    }

private:
    void consume(size_t n)
    {
        offset += n;
        remaining -= n;
        if (offset == cells[head].bytes.load(std::memory_order_relaxed)) {
            cells[head].bytes.store(0, std::memory_order_relaxed);
            offset = 0;
            head   = (head + 1) % cap;
            retired.store(retired.load(std::memory_order_relaxed) + 1, std::memory_order_release);
        }
    }
    data::detail::DmaLease acquireDmaLease(size_t max) override
    {
        missed = false;
        if (closed() || leased >= remaining) return {};
        size_t skip = offset + leased;
        for (size_t i = 0; i < cap; i++) {
            auto& c           = cells[(head + i) % cap];
            const size_t size = c.bytes.load(std::memory_order_acquire);
            if (!size) break;
            if (skip >= size) {
                skip -= size;
                continue;
            }
            size_t len = std::min({max, size - skip, remaining - leased});
            leased += len;
            return {c.pixels + skip, len};
        }
        // Keep the immediate copy fallback consistent with this empty DMA probe.
        missed = leased == 0;
        return {};
    }
    void releaseDmaLease(data::detail::DmaLease lease, bool sent) override
    {
        leased -= lease.len;
        if (sent) consume(lease.len);
    }
    data::detail::DetachedDmaStorage detachDmaLease(data::detail::DmaLease l) override
    {
        abort();
        for (auto& c : cells)
            if (c.pixels && uintptr_t(l.ptr) - uintptr_t(c.pixels) < capacity) {
                return {std::exchange(c.pixels, nullptr), pool.share()};
            }
        return {};
    }
    memory::Allocator& pool;
    Cell cells[kMaxBlocks];
    const size_t cap, capacity;
    bool ok = false, missed = false;
    // base and retired are wrapping sequence numbers. Use separate cell
    // indices so wrapping also works with a non-power-of-two block count.
    uint32_t count = 0, base = 0, pending = 0;
    size_t first = 0, stride = 0, last = 0;
    std::atomic<bool> stopped{false};
    std::atomic<uint32_t> claimed{0}, retired{0};
    // Only the pump moves the read cursor. Leases are contiguous, issued
    // in order and either completed from the front or rejected at the back.
    size_t remaining = 0, head = 0, offset = 0, leased = 0;
};
}  // namespace lhal::v2::display::detail

#endif  // LHAL_V2_HAL_DISPLAY_STRIP_RING_HPP_
