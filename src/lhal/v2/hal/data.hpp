// SPDX-License-Identifier: MIT
#ifndef LHAL_DATA_HPP_
#define LHAL_DATA_HPP_

#include "./error.hpp"
#include "./memory/allocator.hpp"
#include "./types.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>
#include <utility>

// ============================================================================
// Source / Sink I/O model.
//
// The authoritative spec lives in spec/design/data_io.md. This header only
// declares the abstract bases; concretes live in hal/data/<name>.hpp
// (for example, hal/data/memory.hpp defines `MemorySource` / `MemorySink`).
//
// The parent namespace is `lhal::v2::data`. Following the file/namespace
// alignment convention, derivations live in the same namespace.
// ============================================================================

/*!
  @namespace lhal::v2::data
  @brief Stream I/O abstractions (Source / Sink) and their span wrappers.
 */
namespace lhal::v2::data {

namespace detail {
struct SourceReadiness;
struct SourceZeroCopy;

// Bytes of a Source handed to DMA until the backend releases them.
// The Source keeps ownership; the pointer is valid only until release.
// Leases form a prefix of the unread bytes: they are committed in the
// order they were acquired, and only the latest one can be returned
// uncommitted.
struct DmaLease {
    const uint8_t* ptr = nullptr;
    size_t len         = 0;
};

// A run that a Source and a detached lease both hold: DMA may still read
// its head while the Source keeps unread bytes after it. Whichever side
// lets go last returns the run to its allocator. Created with nothrow new
// so that running out of memory is a result the caller handles.
class SharedDmaRun {
public:
    static SharedDmaRun* create(void* base, memory::AllocatorRef owner)
    {
        return new (std::nothrow) SharedDmaRun{base, std::move(owner)};
    }

    void retain()
    {
        _refs.fetch_add(1, std::memory_order_relaxed);
    }

    //! Drops one holder. Returns true when this call returned the run.
    bool release()
    {
        if (_refs.fetch_sub(1, std::memory_order_acq_rel) != 1) {
            return false;
        }
        _owner.deallocate(_base);
        delete this;
        return true;
    }

private:
    SharedDmaRun(void* base, memory::AllocatorRef owner) : _base{base}, _owner{std::move(owner)}
    {
    }

    void* _base;
    memory::AllocatorRef _owner;
    std::atomic<uint32_t> _refs{1};
};

// Storage that a Source gave up while DMA may still read it. A backend
// that cannot get a descriptor back detaches its leases so the Source can
// be destroyed. The backend then calls reclaim() once the driver returns
// the descriptor, or keeps the storage forever if it never does. `owner`
// keeps the allocator's pool storage alive for as long as the backend
// holds this, even after the Source and its Allocator are destroyed. When
// the Source still reads the same run, `shared` holds it instead and the
// run is returned once both sides are done.
struct DetachedDmaStorage {
    void* base = nullptr;
    memory::AllocatorRef owner;
    SharedDmaRun* shared = nullptr;

    DetachedDmaStorage() = default;
    DetachedDmaStorage(void* run, memory::AllocatorRef run_owner, SharedDmaRun* run_share = nullptr)
        : base{run}, owner{std::move(run_owner)}, shared{run_share}
    {
    }
    DetachedDmaStorage(const DetachedDmaStorage&)            = delete;
    DetachedDmaStorage& operator=(const DetachedDmaStorage&) = delete;
    DetachedDmaStorage(DetachedDmaStorage&& other) noexcept
        : base{other.base}, owner{std::move(other.owner)}, shared{other.shared}
    {
        other.base   = nullptr;
        other.shared = nullptr;
    }
    // The target must be empty: overwriting a held run would keep it
    // allocated for good.
    DetachedDmaStorage& operator=(DetachedDmaStorage&& other) noexcept
    {
        if (this != &other) {
            base         = other.base;
            owner        = std::move(other.owner);
            shared       = other.shared;
            other.base   = nullptr;
            other.shared = nullptr;
        }
        return *this;
    }

    void reclaim()
    {
        if (shared != nullptr) {
            shared->release();
        } else if (base != nullptr) {
            owner.deallocate(base);
        }
        *this = DetachedDmaStorage{};
    }
};
}  // namespace detail

/*!
  @brief Non-owning, read-only `(ptr, size)` wrapper.

  The caller owns the buffer lifetime. A null pointer is valid only when
  `size == 0`.
 */
struct ConstDataSpan {
    const uint8_t* data = nullptr;
    size_t size         = 0;

    constexpr ConstDataSpan() = default;
    constexpr ConstDataSpan(const uint8_t* d, size_t s) : data{d}, size{s}
    {
    }

    constexpr bool empty() const
    {
        return size == 0;
    }
    constexpr const uint8_t* begin() const
    {
        return data;
    }
    constexpr const uint8_t* end() const
    {
        return size == 0 ? data : data + size;
    }
    /*! @brief First `n` bytes (clamped to `size`). */
    constexpr ConstDataSpan first(size_t n) const
    {
        return {data, n < size ? n : size};
    }
    /*! @brief Subrange from `offset`, up to `count` bytes (offset and count both clamped). */
    constexpr ConstDataSpan subspan(size_t offset, size_t count) const
    {
        size_t off = offset < size ? offset : size;
        size_t rem = size - off;
        return {off == 0 ? data : data + off, count < rem ? count : rem};
    }
};

/*!
  @brief Non-owning, mutable `(ptr, size)` wrapper.

  Implicitly converts to `ConstDataSpan`. The caller owns the buffer
  lifetime. A null pointer is valid only when `size == 0`.
 */
struct DataSpan {
    uint8_t* data = nullptr;
    size_t size   = 0;

    constexpr DataSpan() = default;
    constexpr DataSpan(uint8_t* d, size_t s) : data{d}, size{s}
    {
    }
    constexpr operator ConstDataSpan() const
    {
        return {data, size};
    }

    constexpr bool empty() const
    {
        return size == 0;
    }
    constexpr uint8_t* begin() const
    {
        return data;
    }
    constexpr uint8_t* end() const
    {
        return size == 0 ? data : data + size;
    }
    /*! @brief First `n` bytes (clamped to `size`). */
    constexpr DataSpan first(size_t n) const
    {
        return {data, n < size ? n : size};
    }
    /*! @brief Subrange from `offset`, up to `count` bytes (offset and count both clamped). */
    constexpr DataSpan subspan(size_t offset, size_t count) const
    {
        size_t off = offset < size ? offset : size;
        size_t rem = size - off;
        return {off == 0 ? data : data + off, count < rem ? count : rem};
    }
};

/*!
  @brief Abstract base for a streaming data Source (producer side: pulled via peek/advance).

  Contract (see spec/design/data_io.md §Source for the full version):
  - `peek(max_len)` is idempotent and monotonically non-decreasing.
    Repeated calls without an intervening `advance` keep the prefix
    bytes stable and never shrink the size. The pointer may change
    between calls, but the content is consistent.
  - The span returned by `peek` is borrowed until the next `peek` or
    `advance` call.
  - `peek` returning a zero-length span only means "no bytes are
    currently lendable". It may be a temporary no-progress state
    (ring buffer empty, stream idle) or final EOF; callers distinguish
    those with `eof()` / `closed()`.
  - `peek(0)` is a contract violation (`max_len` must be >= 1); the
    behavior is derivation-defined.
  - `closed()` asks whether the PRODUCER side is finished: true means
    the bytes currently peekable are final and nothing will ever be
    appended (TCP half-close semantics — readable leftovers may
    remain). `eof()` == `closed()` AND drained. The default returns
    `eof()` (safe for streaming derivations: false while attached);
    finite derivations override it (`MemorySource` is always closed —
    its content is fixed at construction). Consumers use this to tell
    a retryable short read from one that can never make progress.
  - `advance(N)` is an independent cursor operation, unrelated to the
    presence or size of any prior `peek`. Discarding bytes by repeated
    `advance` is a supported usage.
  - When `advance` is asked to skip past not-yet-arrived data,
    unbounded streaming derivations queue the request and consume it on
    arrival (`StreamSource`); memory-backed derivations drop the excess
    and move to end-of-stream. Bounded FIFO derivations (`RingFIFO`)
    are the documented exception: they reject the over-skip with
    `INVALID_ARGUMENT`, because their consumer can always bound a skip
    by `buffered()` and an excess there is a caller bug, not a
    wait-for-arrival state.

  Error handling (see spec/design/data_io.md §error path):
  - `peek` / `advance` return `expected<..., error_t>`. This is the
    abstract contract; it anticipates future streaming derivations
    (TCP/UDP/network ring buffers, DMA, remote bus, ...) that produce
    real I/O errors. Today's synchronous memory-backed derivations
    (`MemorySource` / `LimitedSource`) do not return errors, but that
    is a property of the derivation, not the abstract contract.
  - Callers MUST check `has_value()` on both APIs. "I know the
    derivation doesn't fail" is not a license to skip the check.
  - Derivation authors MUST document, per derivation, the error
    conditions and the cursor state after an error.
 */
class Source {
public:
    virtual ~Source() = default;

    virtual lhal::v2::result_t<ConstDataSpan> peek(size_t max_len) = 0;
    virtual lhal::v2::result_t<void> advance(size_t N)             = 0;
    virtual bool eof() const                                       = 0;

    /// Producer-side closure (see the contract block above): true when
    /// the currently peekable bytes are final. Default: `eof()`.
    virtual bool closed() const
    {
        return eof();
    }

private:
    // An internal producer can opt into re-polling by a compatible backend.
    friend struct detail::SourceReadiness;
    // An internal producer can lend its unread bytes to DMA. The default
    // Source has no such storage and the backend copies instead.
    friend struct detail::SourceZeroCopy;
    virtual bool awaitsRefill() const
    {
        return false;
    }
    // How much of `max_len` peek() could lend right now without waiting. Most
    // Sources never wait; one that reads a transport reports what has arrived,
    // and a decorator over one passes the question on.
    virtual size_t readyBytes(size_t max_len)
    {
        return max_len;
    }
    virtual detail::DmaLease acquireDmaLease(size_t)
    {
        return {};
    }
    virtual void releaseDmaLease(detail::DmaLease, bool)
    {
    }
    // Hand the lease's storage to the caller and forget the lease. Unread
    // bytes that were never lent stay readable from this Source. When the
    // same storage backs several leases, detach the most recent one first:
    // that call returns the storage, and the earlier ones return nothing
    // because their DMA finishes first.
    virtual detail::DetachedDmaStorage detachDmaLease(detail::DmaLease)
    {
        return {};
    }
};

namespace detail {
struct SourceReadiness {
    static bool awaitsRefill(const Source& source)
    {
        return source.awaitsRefill();
    }
    static size_t readyBytes(Source& source, size_t max_len)
    {
        return source.readyBytes(max_len);
    }
};

struct SourceZeroCopy {
    static DmaLease acquireDmaLease(Source& source, size_t max_len)
    {
        return source.acquireDmaLease(max_len);
    }
    static void releaseDmaLease(Source& source, DmaLease lease, bool committed)
    {
        source.releaseDmaLease(lease, committed);
    }
    static DetachedDmaStorage detachDmaLease(Source& source, DmaLease lease)
    {
        return source.detachDmaLease(lease);
    }
};
}  // namespace detail

/*!
  @brief Abstract base for a streaming data Sink (consumer side: pushed via reserve/commit).

  Contract (see spec/design/data_io.md §Sink for the full version):
  - `reserve(max_len)` is idempotent and monotonically non-decreasing
    (mirrors `Source::peek`).
  - The span returned by `reserve` is borrowed until the next
    `reserve` or `commit` call.
  - `reserve` returning a zero-length span only means "no writable
    bytes are currently lendable". It may be temporary backpressure
    (full ring, congested stream) or final closure; callers
    distinguish those with `closed()`.
  - `reserve(0)` is a contract violation (`max_len` must be >= 1); the
    behavior is derivation-defined.
  - `commit(N)` reports the number of bytes written into the most
    recently reserved span. The caller MUST keep `N <= reserved size`.
  - Contract violations (oversized commit, commit without reserve,
    ...) are implementation-defined and generally undefined behavior.
    Derivations are not required to validate sizes (a debug assert is
    recommended but optional).

  Error handling (see spec/design/data_io.md §error path):
  - `reserve` / `commit` return `expected<..., error_t>`. As with
    `Source`, this is the abstract contract aimed at future streaming
    derivations (network ring buffers, DMA-backed sinks, remote bus,
    ...) that can produce real I/O errors. Today's synchronous
    memory-backed derivations (`MemorySink` / `LimitedSink`) do not
    return errors, but that is again a derivation property.
  - Callers MUST check `has_value()` on both APIs.
  - Derivation authors MUST document the error conditions and the
    post-error cursor state.

  Partial commit (see spec/design/data_io.md §Sink):
  - Most derivations apply `commit(N)` atomically: it either accepts
    all N bytes or (on error) accepts none. But a derivation whose
    `commit` itself performs blocking I/O (`StreamSink`, wrapping a
    transport `write`) can accept a prefix shorter than N before that
    I/O reports an error. `partialCommitAccepted()` exposes that
    prefix length so a caller can advance its own cursor by exactly
    what reached the sink, instead of by 0 (re-sending already-sent
    bytes on the next attempt) or by N (silently dropping the rest).
  - The default (0) is correct for every all-or-nothing derivation: a
    failing `commit()` there accepts nothing, so callers only need to
    query this after an erroring `commit()` on a derivation that
    documents a non-default override.
  - `commitNeverFails()` is a separate optimization promise, stronger
    than atomicity: true means every contract-valid commit accepts all N
    bytes and succeeds. Its conservative default is false. A caller that
    irreversibly consumes upstream bytes may bypass recovery staging only
    when this method returns true.
 */
class Sink {
public:
    virtual ~Sink() = default;

    virtual lhal::v2::result_t<DataSpan> reserve(size_t max_len) = 0;
    virtual lhal::v2::result_t<void> commit(size_t N)            = 0;
    virtual bool closed() const                                  = 0;

    /// True only when every contract-valid `commit()` is guaranteed to
    /// accept all N bytes and return success. Generic sinks default to the
    /// conservative answer so a transport drain can stage bytes before an
    /// irreversible read.
    virtual bool commitNeverFails() const
    {
        return false;
    }

    /// Bytes actually accepted by the most recently *failing* `commit()`
    /// call. See the "Partial commit" contract block above.
    virtual size_t partialCommitAccepted() const
    {
        return 0;
    }
};

}  // namespace lhal::v2::data

#endif
