// SPDX-License-Identifier: MIT
//
// Unified zero-copy strip-rendering session across SPI displays (taskless
// pipelined DMA via StripRing + Bus_espidf) and direct-framebuffer / MIPI-DSI
// displays (zero-allocation back-buffer slices via EXT_DIRECT_FB).
#ifndef LHAL_V2_HAL_DISPLAY_STRIP_SESSION_HPP_
#define LHAL_V2_HAL_DISPLAY_STRIP_SESSION_HPP_

#include "strip_ring.hpp"
#include "../memory/allocator.hpp"
#include "../runtime/runtime.hpp"
#include "deferred_stream.hpp"
#include "spi_display.hpp"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lhal::v2::display {

struct StripSessionConfig {
    uint16_t strip_rows                    = 8u;
    size_t pool_blocks                     = 6u;
    lhal_if_v2_pixel_format_t input_format = nullptr;  // Null selects native pixels.
};

/*!
  @brief Taskless, zero-copy strip-rendering session with identical caller code
  across SPI panels and Direct-Framebuffer (e.g. MIPI-DSI / RGB) panels.

  Usage (1-core sequential or multi-core parallel):
  @code
  display::StripSession session{handle, display::StripSessionConfig{}};
  if (session && session.beginFrame() == LHAL_IF_V2_OK) {
      while (auto strip = session.borrow()) {
          renderStrip(strip.view(), strip.y());
          if (strip.commit() != LHAL_IF_V2_OK) {
              break;
          }
      }
      if (session.endFrame() != LHAL_IF_V2_OK) {
          // handle error (check session.lastError())
      }
  }
  // Before accessing another device on a shared SPI bus (e.g. SD card) or on shutdown:
  (void)session.finish();
  @endcode

  Mode selection:
  - `StripSession{handle, StripSessionConfig{}}` prefers DirectFb, then
    SpiPipeline, then GenericWriteRect. Non-native input uses GenericWriteRect.
  - `StripSession{spi_display, rows, blocks}` uses SpiPipeline on deferred-TX
    buses and GenericWriteRect otherwise.
  - `StripSession{handle, rows, blocks}` selects DirectFb if available and
    GenericWriteRect otherwise, even for a deferred-TX SPI display handle.
  - Adding an explicit format argument to the latter always selects GenericWriteRect.

  Mode behavior:
  - `Mode::SpiPipeline`: `pool_blocks` clamped to `[2, detail::StripRing::kMaxBlocks]`
    (`PersistentDma`). `endFrame()` pumps non-blockingly and keeps the SPI
    Access open for frame-to-frame overlap; call `finish()` to flush the final
    (or single-shot) frame completely to the panel and release CS / SPI bus.
  - `Mode::DirectFb`: `pool_blocks` ignored (0 extra bytes).
    `endFrame()` calls `unlock_fb()` + `flush()` (skips `flush()` on error);
    `finish()` unlocks if still locked.
  - `Mode::GenericWriteRect`: `pool_blocks` clamped to `[1, 2]` on synchronous displays
    and `[1, 4]` on displays advertising `CAP_ASYNC_WRITE` (`Temp`). Submits
    each strip via `writeRect()` (using `WRITE_ASYNC` when `CAP_ASYNC_WRITE`
    and `pool_blocks >= 2`) without holding a cross-frame Access scope.
    `endFrame()` calls `flush()` and waits, except on displays advertising
    `CAP_NO_PRESENT`: there `endFrame()` skips `flush(0)` and leaves the last
    transfers running to overlap the next frame, so tail transfer errors are
    observed on the next `commit()` (when `PendingAsync` remains), on
    `borrow()` once no free slot remains, or on `finish()`. `finish()` always waits.

  Contract & lifetime rules:
  - **Owning task**: `beginFrame()`, `endFrame()`, `finish()`, and
    `~StripSession()` must be called from the task that owns the session.
    `borrow()` and `Strip::commit()` are safe to call from multiple producer
    tasks/cores between `beginFrame()` and `endFrame()` (wait for all worker
    tasks to join and destroy/commit all `Strip` handles before calling
    `endFrame()`, `finish()`, or `~StripSession()`).
  - **Frame state machine**: Call `beginFrame()` -> `borrow()`/`commit()` all
    `stripCount()` strips (holding at most one `Strip` per producer at a time)
    -> `endFrame()`. Calling `beginFrame()` while a frame is already open or
    `endFrame()` when no frame is open returns `LHAL_IF_V2_INVALID_STATE`.
    Ending a frame with unborrowed/uncommitted strips or calling `finish()` /
    destroying the session while a frame is still open (before `endFrame()`)
    records `LHAL_IF_V2_BUFFER_UNDERFLOW` and aborts pending DMA cleanly
    without deadlocking.
  - **Sticky errors**: Any non-OK error is latched in `lastError()` and cannot
    be cleared; after an error, call `finish()` and destroy/recreate the
    `StripSession` to recover. Exception: invalid rectangle arguments passed to
    `beginFrame(rect)` return `LHAL_IF_V2_INVALID_ARGUMENT` without latching a
    sticky error so the caller can retry. `borrow()` returns an empty `Strip`
    (`!strip`) when all strips in the active frame are borrowed, no frame is
    active, or an error is latched (check `lastError()` to distinguish normal
    completion from error). `stripCount()` reports the full-screen strip count.
  - **`Strip::view()` coordinates**: `view().raw.y == 0`,
    `view().raw.height == strip.height()`, and `view().raw.width == strip.width()`.
    In `Mode::SpiPipeline` and `Mode::GenericWriteRect`, `view().raw.x == 0`
    and `view().raw.data` points to the packed strip start. In `Mode::DirectFb`,
    `view().raw.data` points to the start of the framebuffer row and
    `view().raw.x` holds the horizontal pixel offset (`fb.x + strip.x()`).
    The strip's screen-space origin is `(strip.x(), strip.y())`.
 */
class StripSession {
public:
    enum class Mode : uint8_t {
        SpiPipeline,
        DirectFb,
        GenericWriteRect,
    };

    class Strip final {
    public:
        Strip() noexcept = default;
        ~Strip() noexcept
        {
            if (_owner != nullptr) {
                _owner->releaseUncommitted(*this);
                _owner = nullptr;
            }
        }
        Strip(const Strip&)            = delete;
        Strip& operator=(const Strip&) = delete;

        Strip(Strip&& other) noexcept
            : _owner{other._owner},
              _view{other._view},
              _x{other._x},
              _y{other._y},
              _height{other._height},
              _index{other._index},
              _slot{std::move(other._slot)},
              _generic_slot{other._generic_slot}
        {
            other._owner        = nullptr;
            other._view         = {};
            other._x            = 0u;
            other._y            = 0u;
            other._height       = 0u;
            other._index        = 0u;
            other._generic_slot = -1;
        }

        Strip& operator=(Strip&& other) noexcept
        {
            if (this != &other) {
                if (_owner != nullptr) {
                    _owner->releaseUncommitted(*this);
                }
                _owner              = other._owner;
                _view               = other._view;
                _x                  = other._x;
                _y                  = other._y;
                _height             = other._height;
                _index              = other._index;
                _slot               = std::move(other._slot);
                _generic_slot       = other._generic_slot;
                other._owner        = nullptr;
                other._view         = {};
                other._x            = 0u;
                other._y            = 0u;
                other._height       = 0u;
                other._index        = 0u;
                other._generic_slot = -1;
            }
            return *this;
        }

        explicit operator bool() const noexcept
        {
            return _owner != nullptr;
        }

        /// Strip-local image view (`raw.y == 0`, `raw.height == height()`).
        /// Use `x()` / `y()` for the strip's top-left coordinates on the display.
        const lhal_if::v2::ImageView& view() const noexcept
        {
            return _view;
        }

        void* data() const noexcept
        {
            return _view.raw.data;
        }

        uint16_t x() const noexcept
        {
            return _x;
        }

        uint16_t y() const noexcept
        {
            return _y;
        }

        uint16_t width() const noexcept
        {
            return _view.raw.width;
        }

        uint16_t height() const noexcept
        {
            return _height;
        }

        uint16_t index() const noexcept
        {
            return _index;
        }

        [[nodiscard]] lhal_if_v2_status_t commit() noexcept
        {
            if (_owner == nullptr) {
                return LHAL_IF_V2_INVALID_STATE;
            }
            StripSession* owner = _owner;
            _owner              = nullptr;
            return owner->commitStrip(*this);
        }

    private:
        friend class StripSession;

        Strip(StripSession* owner, const lhal_if::v2::ImageView& view, uint16_t x, uint16_t y, uint16_t height,
              uint16_t index, detail::StripRing::WriteSlot&& slot, int8_t generic_slot = -1) noexcept
            : _owner{owner},
              _view{view},
              _x{x},
              _y{y},
              _height{height},
              _index{index},
              _slot{std::move(slot)},
              _generic_slot{generic_slot}
        {
        }

        StripSession* _owner = nullptr;
        lhal_if::v2::ImageView _view{};
        uint16_t _x      = 0u;
        uint16_t _y      = 0u;
        uint16_t _height = 0u;
        uint16_t _index  = 0u;
        detail::StripRing::WriteSlot _slot{};
        int8_t _generic_slot = -1;
    };

    /// Use SpiPipeline on deferred-TX buses, otherwise GenericWriteRect.
    StripSession(PortableSpiDisplay& display, uint16_t strip_rows = 8u, size_t pool_blocks = 6u) noexcept
        : StripSession(display.handle(), StripSessionConfig{strip_rows, pool_blocks})
    {
    }

    /// Preserve the legacy DirectFb or GenericWriteRect selection so a bare
    /// handle never starts holding the SPI bus across frames.
    explicit StripSession(lhal_if::v2::DisplayHandle display, uint16_t strip_rows = 8u,
                          size_t pool_blocks = 6u) noexcept
        : _display{display}
    {
        initCommon(strip_rows, pool_blocks, nullptr, nullptr, Selection::LegacyHandle);
    }

    /// Prefer DirectFb, then SpiPipeline, then GenericWriteRect for native
    /// input. Non-native input always uses GenericWriteRect for conversion.
    StripSession(lhal_if::v2::DisplayHandle display, const StripSessionConfig& cfg) noexcept : _display{display}
    {
        initCommon(cfg.strip_rows, cfg.pool_blocks, cfg.input_format, nullptr, Selection::Automatic);
    }

    /// Preserve the explicit-format overload's writeRect-only contract,
    /// including for native pixels. Use StripSessionConfig for automatic selection.
    StripSession(lhal_if::v2::DisplayHandle display, uint16_t strip_rows, size_t pool_blocks,
                 lhal_if_v2_pixel_format_t input_format, memory::Allocator* allocator = nullptr) noexcept
        : _mode{Mode::GenericWriteRect}, _display{display}
    {
        initCommon(strip_rows, pool_blocks, input_format, allocator, Selection::WriteRectOnly);
    }

    ~StripSession() noexcept
    {
        (void)finish();
        freeGenericBuffers();
    }

    StripSession(const StripSession&)            = delete;
    StripSession& operator=(const StripSession&) = delete;
    StripSession(StripSession&&)                 = delete;
    StripSession& operator=(StripSession&&)      = delete;

    bool valid() const noexcept
    {
        return _valid;
    }

    explicit operator bool() const noexcept
    {
        return valid();
    }

    Mode mode() const noexcept
    {
        return _mode;
    }

    uint16_t width() const noexcept
    {
        return _width;
    }

    uint16_t height() const noexcept
    {
        return _height;
    }

    uint16_t stripRows() const noexcept
    {
        return _strip_rows;
    }

    uint16_t stripCount() const noexcept
    {
        return _num_strips;
    }

    lhal_if_v2_status_t lastError() const noexcept
    {
        return static_cast<lhal_if_v2_status_t>(_sticky_error.load(std::memory_order_acquire));
    }

    /// Begin a new full-display frame. Must be called by the owning task before
    /// producers start calling `borrow()`. On SPI, overlaps with the previous
    /// frame's in-flight tail DMA without waiting for it to drain.
    [[nodiscard]] lhal_if_v2_status_t beginFrame() noexcept
    {
        return beginFrame(lhal_if_v2_image_rect_t{0u, 0u, _width, _height});
    }

    /// Begin a new frame restricted to a dirty sub-rectangle `rect`.
    /// Passing an empty rect (`w == 0 || h == 0`) opens a no-op frame whose
    /// `borrow()` immediately returns empty and `endFrame()` succeeds without
    /// transferring pixels.
    /// Note: on `LHAL_IF_V2_DISPLAY_CAP_DOUBLE_BUFFERED` displays (multi-FB),
    /// each `endFrame()` rotates to a back buffer with undefined contents outside
    /// `rect`; use partial sub-rectangles on single-FB / command displays or
    /// redraw the union of dirty regions across frame buffers.
    [[nodiscard]] lhal_if_v2_status_t beginFrame(const lhal_if_v2_image_rect_t& rect) noexcept
    {
        const lhal_if_v2_status_t cur_err = lastError();
        if (!_valid) {
            return (cur_err != LHAL_IF_V2_OK) ? cur_err : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_INVALID_STATE);
        }
        if (cur_err != LHAL_IF_V2_OK) {
            return cur_err;
        }
        if (_in_frame.load(std::memory_order_acquire)) {
            return recordError(LHAL_IF_V2_INVALID_STATE);
        }
        if (static_cast<uint32_t>(rect.x) + rect.w > _width || static_cast<uint32_t>(rect.y) + rect.h > _height) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (rect.w == 0u || rect.h == 0u) {
            _frame_rect        = rect;
            _frame_row_bytes   = 0u;
            _frame_strips      = 0u;
            _frame_strip_bytes = 0u;
            _frame_bytes_cur   = 0u;
            _next_strip.store(0u, std::memory_order_relaxed);
            _frame_borrowed.store(0u, std::memory_order_relaxed);
            _frame_committed.store(0u, std::memory_order_relaxed);
            _in_frame.store(true, std::memory_order_release);
            return LHAL_IF_V2_OK;
        }
        if ((rect.x % _align_x) != 0u || (rect.w % _align_x) != 0u || (rect.y % _align_y) != 0u ||
            (rect.h % _align_y) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (_mode == Mode::GenericWriteRect && rect.h > _strip_rows && (_strip_rows % _align_y) != 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }

        _frame_rect = rect;
        _frame_borrowed.store(0u, std::memory_order_relaxed);
        _frame_committed.store(0u, std::memory_order_relaxed);

        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(_format, rect.w);
        if (row_bytes == 0u || rect.h > SIZE_MAX / row_bytes) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        _frame_row_bytes   = row_bytes;
        _frame_strips      = static_cast<uint16_t>((static_cast<uint32_t>(rect.h) + _strip_rows - 1u) / _strip_rows);
        _frame_strip_bytes = static_cast<size_t>(row_bytes) * std::min<uint16_t>(_strip_rows, rect.h);
        _frame_bytes_cur   = static_cast<size_t>(row_bytes) * rect.h;

        if (_mode == Mode::DirectFb) {
            const auto* dfb = _display.extDirectFb();
            if (dfb == nullptr || dfb->lock_fb == nullptr || dfb->unlock_fb == nullptr) {
                return recordError(LHAL_IF_V2_UNSUPPORTED);
            }
            lhal_if_v2_image_view_t raw{};
            const lhal_if_v2_status_t st = dfb->lock_fb(_display.raw.ctx, _display.raw.token, &raw, UINT32_MAX);
            if (st != LHAL_IF_V2_OK) {
                return recordError(st);
            }
            _fb_view = lhal_if::v2::ImageView{raw};
            _next_strip.store(0u, std::memory_order_relaxed);
            _fb_locked.store(true, std::memory_order_release);
            _in_frame.store(true, std::memory_order_release);
            return LHAL_IF_V2_OK;
        }

        if (_mode == Mode::GenericWriteRect) {
            _next_strip.store(0u, std::memory_order_relaxed);
            _in_frame.store(true, std::memory_order_release);
            return LHAL_IF_V2_OK;
        }

        // Mode::SpiPipeline
        if (!_access_open) {
            const lhal_if_v2_status_t st = _display.beginAccess();
            if (st != LHAL_IF_V2_OK) {
                return recordError(st);
            }
            _access_open = true;
        }
        for (;;) {
            runtime::MutexGuard lock{_pump_mutex};
            auto begun = _fifo->beginStream(_frame_bytes_cur, _frame_strip_bytes);
            if (begun.has_value()) {
                _in_frame.store(true, std::memory_order_release);
                const size_t pos    = (_spi_gen_head + _spi_gen_count) % kMaxSpiGens;
                _spi_gen_queue[pos] = SpiGen{_frame_rect, _frame_bytes_cur};
                ++_spi_gen_count;
                // Defer reclaiming completed tail DMA when at least two blocks are
                // already free, no earlier unstarted generation is waiting, and the
                // active stream has no unleased bytes left to feed. A non-CLOSED
                // async DMA error from the previous frame is then observed on the
                // first commit() / endFrame() / finish() (detached/CLOSED failures
                // still fail immediately in beginStream() -> recordFifoErrorLocked()).
                if (_spi_gen_count > 1u || _fifo->freeBlocks() < 2u || !_fifo->allStreamBytesLeased()) {
                    pumpSpiLocked();
                }
                return lastError();
            }
            if (begun.error() != error::error_t::BUSY) {
                return recordFifoErrorLocked(begun.error());
            }
            // A poll can free a generation slot or even drain every frame.
            const auto pending = _spi_gen_count;
            pumpSpiLocked();
            if (lastError() != LHAL_IF_V2_OK) {
                return lastError();
            }
            if (_spi_gen_count < pending) continue;
            if (_tx_active) {
                waitSpiStepLocked();
            } else {
                // Previous generation cannot progress (incomplete/stalled).
                return recordError(LHAL_IF_V2_BUSY);
            }
        }
    }

    /// Borrow the next strip in Y order (safe from multiple producer tasks / cores).
    /// Returns an empty Strip (`!strip`) when all strips of the current frame
    /// have been borrowed, no frame is active, or an error has been latched
    /// (inspect `lastError()` to distinguish normal completion from error).
    Strip borrow() noexcept
    {
        if (!_valid || lastError() != LHAL_IF_V2_OK || !_in_frame.load(std::memory_order_acquire)) {
            return Strip{};
        }

        if (_frame_strips == 0u) {
            return Strip{};
        }

        if (_mode == Mode::DirectFb) {
            if (!_fb_locked.load(std::memory_order_acquire)) {
                return Strip{};
            }
            const uint32_t idx = _next_strip.fetch_add(1u, std::memory_order_relaxed);
            if (idx >= _frame_strips) {
                return Strip{};
            }
            const uint16_t y_off = static_cast<uint16_t>(idx * _strip_rows);
            const uint16_t y     = static_cast<uint16_t>(_frame_rect.y + y_off);
            const uint16_t rows  = static_cast<uint16_t>(std::min<uint32_t>(_strip_rows, _frame_rect.h - y_off));
            auto* base           = static_cast<uint8_t*>(_fb_view.raw.data) +
                         static_cast<intptr_t>(_fb_view.raw.y + y) * static_cast<intptr_t>(_fb_view.raw.stride_bytes);
            lhal_if::v2::ImageView slice{
                lhal_if_v2_image_view_t{base, _fb_view.raw.format, _fb_view.raw.stride_bytes, _frame_rect.w, rows,
                                        static_cast<uint16_t>(_fb_view.raw.x + _frame_rect.x), 0u}};
            _frame_borrowed.fetch_add(1u, std::memory_order_relaxed);
            _in_flight.fetch_add(1u, std::memory_order_acq_rel);
            return Strip{
                this, slice, _frame_rect.x, y, rows, static_cast<uint16_t>(idx), detail::StripRing::WriteSlot{}};
        }

        if (_mode == Mode::GenericWriteRect) {
            int8_t gslot = -1;
            uint32_t idx = 0u;
            for (;;) {
                if (lastError() != LHAL_IF_V2_OK || !_in_frame.load(std::memory_order_acquire)) {
                    return Strip{};
                }
                if (_next_strip.load(std::memory_order_relaxed) >= _frame_strips) {
                    return Strip{};
                }
                for (size_t i = 0u; i < _generic_buf_count; ++i) {
                    uint8_t exp = static_cast<uint8_t>(GenericSlotState::Free);
                    if (_generic_state[i].compare_exchange_strong(exp, static_cast<uint8_t>(GenericSlotState::Borrowed),
                                                                  std::memory_order_acq_rel,
                                                                  std::memory_order_acquire)) {
                        const uint32_t cur = _next_strip.fetch_add(1u, std::memory_order_relaxed);
                        if (cur >= _frame_strips || lastError() != LHAL_IF_V2_OK ||
                            !_in_frame.load(std::memory_order_acquire)) {
                            _generic_state[i].store(static_cast<uint8_t>(GenericSlotState::Free),
                                                    std::memory_order_release);
                            return Strip{};
                        }
                        gslot = static_cast<int8_t>(i);
                        idx   = cur;
                        break;
                    }
                }
                if (gslot < 0) {
                    runtime::MutexGuard lock{_pump_mutex};
                    if (lastError() != LHAL_IF_V2_OK || !_in_frame.load(std::memory_order_acquire)) {
                        return Strip{};
                    }
                    if (_next_strip.load(std::memory_order_relaxed) >= _frame_strips) {
                        return Strip{};
                    }
                    for (size_t i = 0u; i < _generic_buf_count; ++i) {
                        uint8_t exp = static_cast<uint8_t>(GenericSlotState::Free);
                        if (_generic_state[i].compare_exchange_strong(
                                exp, static_cast<uint8_t>(GenericSlotState::Borrowed), std::memory_order_acq_rel,
                                std::memory_order_acquire)) {
                            const uint32_t cur = _next_strip.fetch_add(1u, std::memory_order_relaxed);
                            if (cur >= _frame_strips || lastError() != LHAL_IF_V2_OK ||
                                !_in_frame.load(std::memory_order_acquire)) {
                                // An unconsumed cur < _frame_strips only happens when a
                                // sticky error or frame close has already ended the frame.
                                _generic_state[i].store(static_cast<uint8_t>(GenericSlotState::Free),
                                                        std::memory_order_release);
                                return Strip{};
                            }
                            gslot = static_cast<int8_t>(i);
                            idx   = cur;
                            break;
                        }
                    }
                    if (gslot < 0 && _generic_async) {
                        bool has_pending = false;
                        for (size_t i = 0u; i < _generic_buf_count; ++i) {
                            if (_generic_state[i].load(std::memory_order_acquire) ==
                                static_cast<uint8_t>(GenericSlotState::PendingAsync)) {
                                has_pending = true;
                                break;
                            }
                        }
                        if (has_pending) {
                            if (!reclaimGenericLocked(nullptr, UINT32_MAX, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT)) {
                                return Strip{};
                            }
                            continue;
                        }
                    }
                }
                if (gslot >= 0) {
                    break;
                }
                runtime::delayMs(1u);
            }
            const uint16_t y_off = static_cast<uint16_t>(idx * _strip_rows);
            const uint16_t y     = static_cast<uint16_t>(_frame_rect.y + y_off);
            const uint16_t rows  = static_cast<uint16_t>(std::min<uint32_t>(_strip_rows, _frame_rect.h - y_off));
            lhal_if::v2::ImageView slice{
                _generic_bufs[gslot], _format, _frame_rect.w, rows, static_cast<int32_t>(_frame_row_bytes), 0u, 0u};
            _frame_borrowed.fetch_add(1u, std::memory_order_relaxed);
            _in_flight.fetch_add(1u, std::memory_order_acq_rel);
            return Strip{
                this, slice, _frame_rect.x, y, rows, static_cast<uint16_t>(idx), detail::StripRing::WriteSlot{}, gslot};
        }

        // Mode::SpiPipeline
        detail::StripRing::WriteSlot slot{};
        for (;;) {
            // Take a free block without pumping: commit() already pumps for every
            // strip, and the next stream cannot start before its first commit().
            auto borrowed = _fifo->tryBorrow(slot);
            if (borrowed.has_value() && !borrowed.value()) {
                {
                    runtime::MutexGuard lock{_pump_mutex};
                    pumpSpiLocked();
                    if (lastError() != LHAL_IF_V2_OK || !_in_frame.load(std::memory_order_acquire)) {
                        return Strip{};
                    }
                    if (_tx_active) {
                        // Polling may have released a block even while another DMA is in flight.
                        // Claim it before deciding whether to wait for the next completion.
                        borrowed = _fifo->tryBorrow(slot);
                        // A failed transfer can detach the FIFO while DMA is still draining.
                        // Keep the original single wait so any error it reports precedes CLOSED.
                        if (!borrowed.has_value() || !borrowed.value()) {
                            waitSpiStepLocked();
                            pumpSpiLocked();
                        }
                    }
                }
                if (borrowed.has_value() && !borrowed.value()) {
                    borrowed = _fifo->tryBorrow(slot);
                }
            }
            if (!borrowed.has_value()) {
                runtime::MutexGuard lock{_pump_mutex};
                (void)recordFifoErrorLocked(borrowed.error());
                return Strip{};
            }
            if (borrowed.value()) {
                if (!slot) {
                    return Strip{};
                }
                const uint16_t idx   = static_cast<uint16_t>(slot.index());
                const uint16_t y_off = static_cast<uint16_t>(idx * _strip_rows);
                const uint16_t y     = static_cast<uint16_t>(_frame_rect.y + y_off);
                const uint16_t rows  = static_cast<uint16_t>(std::min<uint32_t>(_strip_rows, _frame_rect.h - y_off));
                lhal_if::v2::ImageView slice{
                    slot.data(), _format, _frame_rect.w, rows, static_cast<int32_t>(_frame_row_bytes), 0u, 0u};
                _frame_borrowed.fetch_add(1u, std::memory_order_relaxed);
                _in_flight.fetch_add(1u, std::memory_order_acq_rel);
                return Strip{this, slice, _frame_rect.x, y, rows, idx, std::move(slot)};
            }
            // Another producer may still be rendering the head strip. Let it run.
            runtime::delayMs(1u);
        }
    }

    /// Seal the current frame after all producers have joined and committed all
    /// strips. On SPI, returns immediately without waiting for tail DMA so the
    /// next frame overlaps with tail transmission. The same holds for async
    /// `writeRect()` displays that advertise `CAP_NO_PRESENT`: there `endFrame()`
    /// skips polling `flush(0)`, so call `finish()` to wait for the last
    /// transfers and to collect their errors (also observed on the next
    /// `commit()` when `PendingAsync` remains, or on `borrow()` once no free
    /// slot remains). On Direct-FB,
    /// unlocks and presents the back buffer (skipping `flush()` on error).
    [[nodiscard]] lhal_if_v2_status_t endFrame() noexcept
    {
        if (!_valid) {
            const lhal_if_v2_status_t err = lastError();
            return (err != LHAL_IF_V2_OK) ? err : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_INVALID_STATE);
        }
        if (!_in_frame.exchange(false, std::memory_order_acq_rel)) {
            return (lastError() != LHAL_IF_V2_OK) ? lastError()
                                                  : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_INVALID_STATE);
        }

        // Detect incomplete frames (loop exited early or strips still in flight).
        if (_in_flight.load(std::memory_order_acquire) != 0u ||
            _frame_borrowed.load(std::memory_order_acquire) < _frame_strips ||
            _frame_committed.load(std::memory_order_acquire) < _frame_strips) {
            (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
        }

        if (_frame_strips == 0u) {
            return lastError();
        }

        if (_mode == Mode::DirectFb) {
            if (_fb_locked.exchange(false, std::memory_order_acq_rel)) {
                const auto* dfb               = _display.extDirectFb();
                const lhal_if_v2_status_t ust = dfb->unlock_fb(_display.raw.ctx, _display.raw.token, &_frame_rect);
                if (ust != LHAL_IF_V2_OK) {
                    return recordError(ust);
                }
                if (lastError() == LHAL_IF_V2_OK) {
                    const lhal_if_v2_status_t fst = _display.flush(&_frame_rect);
                    if (fst != LHAL_IF_V2_OK) {
                        return recordError(fst);
                    }
                }
            }
            return lastError();
        }
        if (_mode == Mode::GenericWriteRect) {
            // CAP_NO_PRESENT overlap leaves in-flight strips PendingAsync for
            // reclamation in the next commit()/borrow() or finish(), avoiding a
            // redundant non-blocking flush(0) at every frame boundary.
            if (lastError() == LHAL_IF_V2_OK && !_generic_overlap) {
                runtime::MutexGuard lock{_pump_mutex};
                (void)reclaimGenericLocked(&_frame_rect, UINT32_MAX, LHAL_IF_V2_DISPLAY_FLUSH_NONE);
            }
            return lastError();
        }
        // Mode::SpiPipeline: push any newly ready strips non-blockingly and return.
        runtime::MutexGuard lock{_pump_mutex};
        pumpSpiLocked();
        return lastError();
    }

    /// Drain all pending frames/DMA and release the SPI bus Access / CS (or
    /// unlock Direct-FB). Must be called from the owning task before accessing
    /// another device on the same SPI bus (e.g. SD card) or destroying the session.
    [[nodiscard]] lhal_if_v2_status_t finish() noexcept
    {
        // If called while a frame is still open or strips remain in flight,
        // abort cleanly as BUFFER_UNDERFLOW instead of spinning forever.
        const bool was_in_frame = _in_frame.exchange(false, std::memory_order_acq_rel);
        if (was_in_frame || _in_flight.load(std::memory_order_acquire) != 0u) {
            (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
        }

        if (_mode == Mode::DirectFb) {
            if (_fb_locked.exchange(false, std::memory_order_acq_rel)) {
                const auto* dfb = _display.extDirectFb();
                if (dfb != nullptr && dfb->unlock_fb != nullptr) {
                    (void)dfb->unlock_fb(_display.raw.ctx, _display.raw.token, nullptr);
                }
            }
            return lastError();
        }
        if (_mode == Mode::GenericWriteRect) {
            lhal_if_v2_status_t rv = lastError();
            if (_valid) {
                const uint32_t fflags =
                    (rv == LHAL_IF_V2_OK) ? LHAL_IF_V2_DISPLAY_FLUSH_NONE : LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT;
                const lhal_if_v2_status_t fst = _display.flush(nullptr, UINT32_MAX, fflags);
                if (fst != LHAL_IF_V2_OK) {
                    if (rv == LHAL_IF_V2_OK) {
                        rv = recordError(fst);
                    }
                    // Keep PendingAsync slots marked so freeGenericBuffers() does
                    // not release memory while an async DMA transfer may still
                    // be reading from them.
                    return rv;
                }
                runtime::MutexGuard lock{_pump_mutex};
                for (size_t i = 0u; i < _generic_buf_count; ++i) {
                    if (_generic_state[i].load(std::memory_order_acquire) ==
                        static_cast<uint8_t>(GenericSlotState::PendingAsync)) {
                        _generic_state[i].store(static_cast<uint8_t>(GenericSlotState::Free),
                                                std::memory_order_release);
                    }
                }
            }
            return rv;
        }

        // Mode::SpiPipeline
        if (_valid && _fifo.has_value()) {
            runtime::MutexGuard lock{_pump_mutex};
            while (lastError() == LHAL_IF_V2_OK && (_tx_active || _fifo->hasPendingWork())) {
                pumpSpiLocked();
                if (lastError() != LHAL_IF_V2_OK) {
                    break;
                }
                if (_tx_active) {
                    waitSpiStepLocked();
                } else if (_fifo->hasPendingWork()) {
                    // Pending frame has uncommitted/missing strips: abort to avoid deadlock.
                    (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
                    break;
                }
            }
            if (_tx_active && _stream != nullptr) {
                // On error/abort, StripRing::awaitsRefill() returns false,
                // so draining in-flight descriptors terminates promptly.
                while (_stream->pumpBusy(_display.raw.ctx, _display.raw.token)) {
                    auto step = _stream->waitStep(_display.raw.ctx, _display.raw.token);
                    if (!step.has_value() || !step.value()) {
                        break;
                    }
                }
                _tx_active = false;
            }
            _spi_gen_head  = 0u;
            _spi_gen_count = 0u;
        }
        lhal_if_v2_status_t rv = lastError();
        if (_access_open) {
            const lhal_if_v2_status_t est = _display.endAccess();
            _access_open                  = false;
            if (rv == LHAL_IF_V2_OK && est != LHAL_IF_V2_OK) {
                rv = recordError(est);
            }
        }
        return rv;
    }

private:
    static constexpr size_t kMaxGenericBufs = 4u;

    enum class GenericSlotState : uint8_t {
        Free,
        Borrowed,
        PendingAsync,
    };

    enum class Selection : uint8_t { LegacyHandle, Automatic, WriteRectOnly };

    void initCommon(uint16_t strip_rows, size_t pool_blocks, lhal_if_v2_pixel_format_t input_format,
                    memory::Allocator* generic_alloc, Selection selection) noexcept
    {
        if (!_display.valid() || strip_rows == 0u) {
            _sticky_error.store(LHAL_IF_V2_INVALID_ARGUMENT, std::memory_order_release);
            return;
        }
        lhal_if_v2_display_info_t info{};
        const lhal_if_v2_status_t ist = _display.getInfo(info);
        if (ist != LHAL_IF_V2_OK) {
            _sticky_error.store(ist, std::memory_order_release);
            return;
        }
        const lhal_if_v2_pixel_format_t fmt = (input_format != nullptr) ? input_format : info.native_format;
        if (info.width == 0u || info.height == 0u || fmt == nullptr) {
            _sticky_error.store(LHAL_IF_V2_INVALID_ARGUMENT, std::memory_order_release);
            return;
        }
        const uint32_t row_bytes = lhal_if_v2_pixel_row_bytes(fmt, info.width);
        if (row_bytes == 0u || info.height > SIZE_MAX / row_bytes) {
            _sticky_error.store(LHAL_IF_V2_INVALID_ARGUMENT, std::memory_order_release);
            return;
        }
        // Select by capability so handles retain acceleration. Only writeRect
        // can convert a non-native input format.
        if (selection != Selection::WriteRectOnly && lhal_if_v2_pixel_format_equals(fmt, info.native_format)) {
            if (_display.extDirectFb()) {
                _mode = Mode::DirectFb;
            } else if (selection == Selection::Automatic) {
                _stream = static_cast<const detail::DeferredStreamExt*>(
                    _display.queryExt(detail::kPrivateDeferredStreamExtId));
                if (_stream) _mode = Mode::SpiPipeline;
            }
        }
        _width      = info.width;
        _height     = info.height;
        _align_x    = (info.align_x == 0u) ? 1u : info.align_x;
        _align_y    = (info.align_y == 0u) ? 1u : info.align_y;
        _format     = fmt;
        _row_bytes  = row_bytes;
        _strip_rows = std::min<uint16_t>(strip_rows, _height);
        if (_mode == Mode::GenericWriteRect && _align_y > 1u && _strip_rows < _height) {
            _strip_rows = static_cast<uint16_t>((_strip_rows / _align_y) * _align_y);
            if (_strip_rows == 0u) {
                _sticky_error.store(LHAL_IF_V2_INVALID_ARGUMENT, std::memory_order_release);
                return;
            }
        }
        _num_strips  = static_cast<uint16_t>((static_cast<uint32_t>(_height) + _strip_rows - 1u) / _strip_rows);
        _strip_bytes = static_cast<size_t>(_row_bytes) * _strip_rows;
        _frame_bytes = static_cast<size_t>(_row_bytes) * _height;

        if (_mode == Mode::DirectFb) {
            _valid = true;
            return;
        }

        if (_mode == Mode::SpiPipeline) {
            const size_t nblocks     = std::clamp<size_t>(pool_blocks, 2u, detail::StripRing::kMaxBlocks);
            auto* provider_alloc     = _stream->allocator(_display.raw.ctx, _display.raw.token);
            memory::Allocator& alloc = provider_alloc ? *provider_alloc : memory::defaultAllocator();
            _fifo.emplace(nblocks, _strip_bytes, alloc);
            if (!_fifo->valid()) {
                _sticky_error.store(LHAL_IF_V2_OUT_OF_RESOURCE, std::memory_order_release);
                _fifo.reset();
                return;
            }
            _valid = true;
            return;
        }

        // Mode::GenericWriteRect
        _generic_alloc       = (generic_alloc != nullptr) ? generic_alloc : &memory::defaultAllocator();
        _generic_alloc_ref   = _generic_alloc->share();
        const bool has_async = (info.caps & LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE) != 0u;
        const size_t max_buf = has_async ? kMaxGenericBufs : 2u;
        _generic_buf_count   = std::clamp<size_t>(pool_blocks, 1u, max_buf);
        _generic_async       = has_async && (_generic_buf_count >= 2u);
        _generic_async_depth = 1u;
        if (_generic_async) {
            const auto* aq = static_cast<const detail::PrivateAsyncQueueExt*>(
                _display.queryExt(detail::kPrivateDisplayAsyncQueueExtId));
            if (aq != nullptr && aq->max_pending >= 1u) {
                _generic_async_depth = aq->max_pending;
            }
        }
        _generic_overlap = _generic_async && (info.caps & LHAL_IF_V2_DISPLAY_CAP_NO_PRESENT) != 0u;
        for (size_t i = 0u; i < _generic_buf_count; ++i) {
            _generic_state[i].store(static_cast<uint8_t>(GenericSlotState::Free), std::memory_order_relaxed);
            _generic_bufs[i] = static_cast<uint8_t*>(_generic_alloc->allocate(_strip_bytes, memory::usage_t::Temp));
            if (_generic_bufs[i] == nullptr) {
                freeGenericBuffers();
                _sticky_error.store(LHAL_IF_V2_OUT_OF_RESOURCE, std::memory_order_release);
                return;
            }
        }
        _valid = true;
    }

    void freeGenericBuffers() noexcept
    {
        bool any_pending = false;
        if (_generic_alloc != nullptr) {
            for (size_t i = 0u; i < _generic_buf_count; ++i) {
                if (_generic_bufs[i] == nullptr) {
                    continue;
                }
                if (_generic_state[i].load(std::memory_order_acquire) ==
                    static_cast<uint8_t>(GenericSlotState::PendingAsync)) {
                    any_pending = true;
                    continue;
                }
                if (_generic_alloc_ref) {
                    _generic_alloc_ref.deallocate(_generic_bufs[i]);
                } else {
                    _generic_alloc->deallocate(_generic_bufs[i]);
                }
                _generic_bufs[i] = nullptr;
            }
        }
        _generic_buf_count = 0u;
        if (any_pending) {
            // Retain the backing temp pool for as long as an unconfirmed async
            // DMA transfer may still read from a PendingAsync slot.
            _generic_alloc_ref.leak();
        } else {
            _generic_alloc_ref = memory::AllocatorRef{};
        }
    }

    lhal_if_v2_status_t recordError(lhal_if_v2_status_t st) noexcept
    {
        if (st != LHAL_IF_V2_OK) {
            uint32_t expected = static_cast<uint32_t>(LHAL_IF_V2_OK);
            if (_sticky_error.compare_exchange_strong(expected, static_cast<uint32_t>(st), std::memory_order_acq_rel,
                                                      std::memory_order_acquire)) {
                if (_fifo.has_value()) {
                    _fifo->abort();
                }
            }
        }
        return lastError();
    }

    // Detaching an in-flight block closes the FIFO before the last DMA
    // completion reports the actual transfer error. Only drain on failure.
    lhal_if_v2_status_t recordFifoErrorLocked(error::error_t err) noexcept
    {
        if (err == error::error_t::CLOSED) {
            while (_tx_active && lastError() == LHAL_IF_V2_OK) {
                waitSpiStepLocked();
            }
        }
        return recordError(static_cast<lhal_if_v2_status_t>(err));
    }

    // Must be called with `_pump_mutex` held (Mode::SpiPipeline only).
    void pumpSpiLocked() noexcept
    {
        if (lastError() != LHAL_IF_V2_OK || _stream == nullptr || !_fifo.has_value()) {
            return;
        }
        for (;;) {
            if (_tx_active) {
                if (_stream->pumpBusy(_display.raw.ctx, _display.raw.token)) {
                    return;
                }
                _tx_active                    = false;
                const lhal_if_v2_status_t err = _stream->lastError(_display.raw.ctx, _display.raw.token);
                if (err != LHAL_IF_V2_OK) {
                    (void)recordError(err);
                    return;
                }
            }
            if (_spi_gen_count == 0u) {
                return;
            }
            const SpiGen& next_gen = _spi_gen_queue[_spi_gen_head];
            auto prep              = _fifo->tryPrepareReadyStream(next_gen.bytes);
            if (!prep.has_value()) {
                (void)recordError(static_cast<lhal_if_v2_status_t>(prep.error()));
                return;
            }
            if (!prep.value()) {
                return;
            }
            const SpiGen g = next_gen;
            _spi_gen_head  = (_spi_gen_head + 1u) % kMaxSpiGens;
            --_spi_gen_count;
            const lhal_if_v2_status_t st =
                _stream->startStream(_display.raw.ctx, _display.raw.token, g.rect, *_fifo, g.bytes);
            if (st != LHAL_IF_V2_OK) {
                (void)recordError(st);
                return;
            }
            _tx_active = true;
            // Loop once more to handle synchronous backends that completed inline.
        }
    }

    // Must be called with `_pump_mutex` held and `_tx_active == true`.
    void waitSpiStepLocked() noexcept
    {
        auto stepped = _stream->waitStep(_display.raw.ctx, _display.raw.token);
        if (!stepped.has_value()) {
            _tx_active = false;
            (void)recordError(static_cast<lhal_if_v2_status_t>(stepped.error()));
            return;
        }
        if (!stepped.value()) {
            _tx_active                    = false;
            const lhal_if_v2_status_t err = _stream->lastError(_display.raw.ctx, _display.raw.token);
            if (err != LHAL_IF_V2_OK) {
                (void)recordError(err);
            }
        }
    }

    // Must be called with `_pump_mutex` held (Mode::GenericWriteRect only).
    // Returns true and frees every in-flight strip once flush() confirms that
    // they are done. With `timeout_us == 0` unfinished transfers are not an
    // error: their strips just stay PendingAsync.
    bool reclaimGenericLocked(const lhal_if_v2_image_rect_t* rect, uint32_t timeout_us, uint32_t flags) noexcept
    {
        const lhal_if_v2_status_t st = _display.flush(rect, timeout_us, flags);
        if (st != LHAL_IF_V2_OK) {
            if (timeout_us != 0u || (st != LHAL_IF_V2_BUSY && st != LHAL_IF_V2_TIMEOUT_ERROR)) {
                (void)recordError(st);
            }
            return false;
        }
        for (size_t i = 0u; i < _generic_buf_count; ++i) {
            if (_generic_state[i].load(std::memory_order_acquire) ==
                static_cast<uint8_t>(GenericSlotState::PendingAsync)) {
                _generic_state[i].store(static_cast<uint8_t>(GenericSlotState::Free), std::memory_order_release);
            }
        }
        return true;
    }

    lhal_if_v2_status_t commitStrip(Strip& strip) noexcept
    {
        _frame_committed.fetch_add(1u, std::memory_order_relaxed);
        _in_flight.fetch_sub(1u, std::memory_order_acq_rel);

        if (_mode == Mode::DirectFb) {
            return lastError();
        }
        if (_mode == Mode::GenericWriteRect) {
            lhal_if_v2_status_t st = LHAL_IF_V2_OK;
            {
                runtime::MutexGuard lock{_pump_mutex};
                // Reclaim finished strips before submitting a new one. When the
                // non-blocking poll reports BUSY:
                // - Depth-1 async providers wait before writeRect() when too few
                //   free slots would remain for concurrent producers, avoiding
                //   leaving completed slots stuck in PendingAsync until borrow()
                //   stalls on the newly submitted transfer.
                // - Depth-2+ async providers (via PrivateAsyncQueueExt) allow
                //   multiple strips in flight and only block when no slot is free
                //   or pending count reaches `_generic_async_depth`.
                if (_generic_async && lastError() == LHAL_IF_V2_OK) {
                    size_t pending = 0u;
                    size_t free_n  = 0u;
                    for (size_t i = 0u; i < _generic_buf_count; ++i) {
                        const uint8_t gs = _generic_state[i].load(std::memory_order_acquire);
                        if (gs == static_cast<uint8_t>(GenericSlotState::PendingAsync)) {
                            ++pending;
                        } else if (gs == static_cast<uint8_t>(GenericSlotState::Free)) {
                            ++free_n;
                        }
                    }
                    if (pending > 0u) {
                        const bool reclaimed = reclaimGenericLocked(nullptr, 0u, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT);
                        const bool need_block =
                            (free_n == 0u) || (_generic_async_depth <= 1u
                                                   ? (_generic_buf_count >= 3u && pending >= _generic_buf_count - 2u)
                                                   : (pending >= _generic_async_depth));
                        if (!reclaimed && lastError() == LHAL_IF_V2_OK && need_block) {
                            (void)reclaimGenericLocked(nullptr, UINT32_MAX, LHAL_IF_V2_DISPLAY_FLUSH_NO_PRESENT);
                        }
                    }
                }
                bool write_called = false;
                if (lastError() == LHAL_IF_V2_OK) {
                    const uint32_t wflags =
                        _generic_async ? LHAL_IF_V2_DISPLAY_FLAG_ASYNC : LHAL_IF_V2_DISPLAY_FLAG_NONE;
                    write_called = true;
                    st           = _display.writeRect(strip._x, strip._y, strip._view, wflags);
                    if (st != LHAL_IF_V2_OK) {
                        (void)recordError(st);
                    }
                } else {
                    st = lastError();
                }
                if (strip._generic_slot >= 0 && static_cast<size_t>(strip._generic_slot) < _generic_buf_count) {
                    const bool keep_pending = _generic_async && write_called && st != LHAL_IF_V2_INVALID_ARGUMENT &&
                                              st != LHAL_IF_V2_UNSUPPORTED && st != LHAL_IF_V2_CLOSED;
                    _generic_state[strip._generic_slot].store(
                        static_cast<uint8_t>(keep_pending ? GenericSlotState::PendingAsync : GenericSlotState::Free),
                        std::memory_order_release);
                    strip._generic_slot = -1;
                }
            }
            return st;
        }

        // Publish pixels independently. Each producer still pumps after
        // publishing so a concurrent empty probe cannot strand this strip.
        auto committed = strip._slot.commit();
        runtime::MutexGuard lock{_pump_mutex};
        if (!committed.has_value()) {
            return recordFifoErrorLocked(committed.error());
        }
        pumpSpiLocked();
        return lastError();
    }

    void releaseUncommitted(Strip& strip) noexcept
    {
        _in_flight.fetch_sub(1u, std::memory_order_acq_rel);

        if (_mode == Mode::DirectFb) {
            (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
        } else if (_mode == Mode::GenericWriteRect) {
            // Record BUFFER_UNDERFLOW before releasing the slot to Free so a
            // racing lockless borrow() cannot claim a slot from a failed frame.
            runtime::MutexGuard lock{_pump_mutex};
            (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
            if (strip._generic_slot >= 0 && static_cast<size_t>(strip._generic_slot) < _generic_buf_count) {
                _generic_state[strip._generic_slot].store(static_cast<uint8_t>(GenericSlotState::Free),
                                                          std::memory_order_release);
                strip._generic_slot = -1;
            }
        } else if (_mode == Mode::SpiPipeline) {
            // Record BUFFER_UNDERFLOW before cutting `_slot` so concurrent
            // producers cannot latch CLOSED first.
            runtime::MutexGuard lock{_pump_mutex};
            (void)recordError(LHAL_IF_V2_BUFFER_UNDERFLOW);
            strip._slot = detail::StripRing::WriteSlot{};
        }
    }

    Mode _mode{Mode::GenericWriteRect};
    const detail::DeferredStreamExt* _stream = nullptr;
    lhal_if::v2::DisplayHandle _display{};

    uint16_t _width                   = 0u;
    uint16_t _height                  = 0u;
    uint16_t _align_x                 = 1u;
    uint16_t _align_y                 = 1u;
    lhal_if_v2_pixel_format_t _format = nullptr;
    uint32_t _row_bytes               = 0u;
    uint16_t _strip_rows              = 0u;
    uint16_t _num_strips              = 0u;
    size_t _strip_bytes               = 0u;
    size_t _frame_bytes               = 0u;
    lhal_if_v2_image_rect_t _frame_rect{0u, 0u, 0u, 0u};
    uint32_t _frame_row_bytes = 0u;
    uint16_t _frame_strips    = 0u;
    size_t _frame_strip_bytes = 0u;
    size_t _frame_bytes_cur   = 0u;
    bool _valid               = false;
    bool _access_open         = false;
    bool _tx_active           = false;
    std::atomic<uint32_t> _sticky_error{static_cast<uint32_t>(LHAL_IF_V2_OK)};
    std::atomic<bool> _in_frame{false};
    std::atomic<uint32_t> _in_flight{0u};
    std::atomic<uint32_t> _frame_borrowed{0u};
    std::atomic<uint32_t> _frame_committed{0u};

    // DirectFb state
    lhal_if::v2::ImageView _fb_view{};
    std::atomic<bool> _fb_locked{false};
    std::atomic<uint32_t> _next_strip{0u};

    // SpiPipeline state
    static constexpr size_t kMaxSpiGens = detail::StripRing::kMaxPendingStreams;
    struct SpiGen {
        lhal_if_v2_image_rect_t rect{0u, 0u, 0u, 0u};
        size_t bytes = 0u;
    };
    std::optional<detail::StripRing> _fifo{};
    SpiGen _spi_gen_queue[kMaxSpiGens]{};
    size_t _spi_gen_head  = 0u;
    size_t _spi_gen_count = 0u;
    runtime::Mutex _pump_mutex;

    // GenericWriteRect state
    memory::Allocator* _generic_alloc = nullptr;
    memory::AllocatorRef _generic_alloc_ref{};
    uint8_t* _generic_bufs[kMaxGenericBufs]{};
    std::atomic<uint8_t> _generic_state[kMaxGenericBufs]{};
    size_t _generic_buf_count   = 0u;
    size_t _generic_async_depth = 1u;
    bool _generic_async         = false;
    bool _generic_overlap       = false;  // endFrame() leaves transfers running
};

}  // namespace lhal::v2::display

#endif  // LHAL_V2_HAL_DISPLAY_STRIP_SESSION_HPP_
