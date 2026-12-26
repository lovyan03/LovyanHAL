// SPDX-License-Identifier: MIT
//
// display::writeRect(..., data::Source&): the band fallback on any display,
// the argument checks that must not touch the Source, and the staged
// EXT_SOURCE path of PortableSpiDisplay on a backend that does not use DMA
// leases. The lease path on the ESP-IDF backend is covered by
// native_espidf/test_espidf_spi_master_worker.
#include <LovyanHAL_remote.hpp>
#include <gtest/gtest.h>
#include <lhal/v2/hal/data/waiting_fifo.hpp>
#include <lhal/v2/hal/remote/server_adapter.hpp>
#include <lhal/v2/hal/remote/server_bus_pool.hpp>
#include <lhal/v2/hal/remote/server_handler.hpp>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {
namespace v2 = lhal::v2;

using v2::result_t;
using v2::data::ConstDataSpan;
using v2::data::detail::SourceZeroCopy;
using v2::display::DisplayHandle;
using v2::display::PortableSpiDisplay;
using v2::display::SpiPanelConfig;
using v2::display::detail::StagedReaderSource;

uint8_t patternAt(size_t i)
{
    return static_cast<uint8_t>(i * 7u + i / 251u + 3u);
}

std::vector<uint8_t> patternBytes(size_t size)
{
    std::vector<uint8_t> bytes(size);
    for (size_t i = 0; i < size; ++i) bytes[i] = patternAt(i);
    return bytes;
}

/// Public-API-only Source that generates the pattern. It counts every call,
/// and lends at most `fragment` bytes at a time from a one-span buffer that
/// is scribbled on advance(), so a late use of a span shows up.
class PatternSource final : public v2::data::Source {
public:
    result_t<ConstDataSpan> peek(size_t max_len) override
    {
        ++peeks;
        largest_request = std::max(largest_request, max_len);
        if (consumed >= error_at) return v2::make_unexpected(peek_error);
        if (consumed >= size) return ConstDataSpan{};
        const size_t wanted = over_lend ? fragment : std::min(max_len, fragment);
        const size_t n      = std::min(wanted, std::min(size, error_at) - consumed);
        _span.resize(n);
        for (size_t i = 0; i < n; ++i) _span[i] = patternAt(consumed + i);
        return ConstDataSpan{_span.data(), n};
    }

    result_t<void> advance(size_t n) override
    {
        ++advances;
        if (advances == fail_advance) return v2::make_unexpected(v2::error::error_t::DISCONNECTED);
        consumed += n;
        std::fill(_span.begin(), _span.end(), static_cast<uint8_t>(0xEE));
        return {};
    }

    bool eof() const override
    {
        return consumed >= size;
    }

    size_t touches() const
    {
        return peeks + advances;
    }

    size_t size                   = SIZE_MAX;
    size_t fragment               = SIZE_MAX / 2u;
    size_t error_at               = SIZE_MAX;
    size_t fail_advance           = 0;
    v2::error::error_t peek_error = v2::error::error_t::CHECKSUM_ERROR;
    bool over_lend                = false;
    size_t peeks                  = 0;
    size_t advances               = 0;
    size_t consumed               = 0;
    size_t largest_request        = 0;

private:
    std::vector<uint8_t> _span;
};

/// Display provider that only implements the base ops, with configurable
/// geometry. It checks each write_rect() the way a real provider does.
class BandDisplay {
public:
    struct Band {
        uint16_t y;
        uint16_t rows;
        size_t bytes;
        bool in_pool;
    };

    BandDisplay(uint16_t w, uint16_t h, lhal_if_v2_pixel_format_t fmt, uint16_t align_x = 1, uint16_t align_y = 1)
    {
        info.width         = w;
        info.height        = h;
        info.native_format = fmt;
        info.align_x       = align_x;
        info.align_y       = align_y;
        gram.assign(size_t{lhal_if_v2_pixel_row_bytes(fmt, w)} * h, 0u);
    }

    DisplayHandle handle()
    {
        return DisplayHandle{lhal_if_v2_display_handle_t{this, &kOps, kToken}};
    }

    /// Packed bytes of a byte-multiple-format rectangle in the GRAM.
    std::vector<uint8_t> rectBytes(uint16_t x, uint16_t y, uint16_t w, uint16_t h) const
    {
        const size_t bpx = info.native_format->bytes_per_pixel;
        std::vector<uint8_t> out;
        for (size_t row = y; row < size_t{y} + h; ++row) {
            const auto* p = gram.data() + (row * info.width + x) * bpx;
            out.insert(out.end(), p, p + w * bpx);
        }
        return out;
    }

    static constexpr uint64_t kToken = 77u;

    lhal_if_v2_display_info_t info{};
    std::vector<uint8_t> gram;
    std::vector<Band> bands;
    size_t fail_band                           = SIZE_MAX;
    size_t flushes                             = 0;
    const lhal_if_v2_display_ext_source_t* ext = nullptr;

private:
    static lhal_if_v2_status_t getInfo(void* ctx, uint64_t token, lhal_if_v2_display_info_t* out)
    {
        if (token != kToken) return LHAL_IF_V2_CLOSED;
        *out = static_cast<BandDisplay*>(ctx)->info;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t writeRect(void* ctx, uint64_t, uint16_t x, uint16_t y,
                                         const lhal_if_v2_image_const_view_t* src, uint32_t flags)
    {
        auto& self     = *static_cast<BandDisplay*>(ctx);
        auto& info     = self.info;
        const auto row = lhal_if_v2_pixel_row_bytes(src->format, src->width);
        if (flags != 0u || src->stride_bytes != static_cast<int32_t>(row) || src->x != 0u || src->y != 0u ||
            x % info.align_x != 0 || src->width % info.align_x != 0 || y % info.align_y != 0 ||
            src->height % info.align_y != 0 || x + src->width > info.width || y + src->height > info.height) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self.bands.size() == self.fail_band) return LHAL_IF_V2_TIMEOUT_ERROR;
        self.bands.push_back({y, src->height, size_t{row} * src->height,
                              v2::memory::defaultAllocator().isTempPoolAllocation(src->data)});
        const size_t bpx   = info.native_format->bytes_per_pixel;
        const auto* pixels = static_cast<const uint8_t*>(src->data);
        for (size_t r = 0; r < src->height; ++r) {
            std::memcpy(self.gram.data() + ((y + r) * info.width + x) * bpx, pixels + r * row, row);
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t flush(void* ctx, uint64_t, const lhal_if_v2_image_rect_t*, uint32_t, uint32_t)
    {
        ++static_cast<BandDisplay*>(ctx)->flushes;
        return LHAL_IF_V2_OK;
    }

    static const void* queryExt(void* ctx, uint64_t, uint32_t id)
    {
        return id == LHAL_IF_V2_DISPLAY_EXT_SOURCE ? static_cast<BandDisplay*>(ctx)->ext : nullptr;
    }

    static constexpr lhal_if_v2_display_ops_t kOps = {
        &getInfo, &writeRect, nullptr, nullptr, &flush, &queryExt, nullptr, nullptr,
    };
};

/// Checks that a call gives every default-allocator block back.
class BandLeakCheck {
public:
    ~BandLeakCheck()
    {
        EXPECT_EQ(v2::memory::defaultAllocator().usedBlocks(), _used);
    }

private:
    const size_t _used = v2::memory::defaultAllocator().usedBlocks();
};

/// Decodes CASET / RASET / RAMWR into a GRAM, and keeps the raw order.
class LcdDecoder {
public:
    LcdDecoder(uint16_t w, uint16_t h, size_t bpx) : _w{w}, _h{h}, _bpx{bpx}, gram(size_t{w} * h * bpx)
    {
    }

    void command(uint8_t cmd)
    {
        commands.push_back(cmd);
        _params.clear();
        if (cmd == 0x2Cu) _pos = 0;
    }

    void data(uint8_t value)
    {
        const uint8_t cmd = commands.empty() ? uint8_t{0} : commands.back();
        if (cmd == 0x2Au || cmd == 0x2Bu) {
            _params.push_back(value);
            if (_params.size() == 4u) {
                auto& range = (cmd == 0x2Au) ? _cols : _rows;
                range       = {size_t{_params[0]} << 8 | _params[1], size_t{_params[2]} << 8 | _params[3]};
            }
        } else if (cmd == 0x2Cu) {
            pixels.push_back(value);
            const size_t window_w = _cols.second - _cols.first + 1u;
            const size_t px       = _pos / _bpx;
            const size_t x        = _cols.first + px % window_w;
            const size_t y        = _rows.first + px / window_w;
            if (x < _w && y < _h) gram[(y * _w + x) * _bpx + _pos % _bpx] = value;
            ++_pos;
        }
    }

private:
    size_t _w;
    size_t _h;
    size_t _bpx;
    std::pair<size_t, size_t> _cols{};
    std::pair<size_t, size_t> _rows{};
    std::vector<uint8_t> _params;
    size_t _pos = 0;

public:
    std::vector<uint8_t> commands;
    std::vector<uint8_t> pixels;
    std::vector<uint8_t> gram;
};

/// Hardware-kind bus that pulls through peek() / advance() only, as the
/// Arduino SPI backend does.
class ChunkLcdBus final : public v2::spi::IBus {
public:
    explicit ChunkLcdBus(LcdDecoder& lcd) : _lcd{lcd}
    {
    }

    v2::types::backend_kind_t backendKind(void) const override
    {
        return v2::types::backend_kind_t::Hardware;
    }

    size_t fail_chunk               = SIZE_MAX;
    size_t chunks                   = 0;
    size_t accesses                 = 0;
    size_t open_accesses            = 0;
    bool fail_begin_access          = false;
    bool fail_end_access_busy_once  = false;
    uint8_t fail_command            = 0u;
    v2::error::error_t fail_cmd_err = v2::error::error_t::IO_ERROR;

    size_t max_transfer = SIZE_MAX;  // the rest is dropped, with success reported

protected:
    result_t<void> beginOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
    {
        if (fail_begin_access) return v2::make_unexpected(v2::error::error_t::IO_ERROR);
        ++accesses;
        ++open_accesses;
        return {};
    }
    result_t<void> endOperationBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&) override
    {
        --open_accesses;
        if (fail_end_access_busy_once) {
            fail_end_access_busy_once = false;
            return v2::make_unexpected(v2::error::error_t::BUSY);
        }
        return {};
    }
    result_t<void> beginTransferBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&,
                                        const v2::spi::TransferDesc& desc, size_t, size_t) override
    {
        if (desc.command_bytes == 1u) {
            const uint8_t cmd = static_cast<uint8_t>(desc.command);
            _lcd.command(cmd);
            if (fail_command != 0u && cmd == fail_command) {
                fail_command = 0u;
                return v2::make_unexpected(fail_cmd_err);
            }
        }
        return {};
    }
    result_t<void> transferChunkBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>&, ConstDataSpan tx,
                                        v2::data::DataSpan) override
    {
        if (chunks++ == fail_chunk) return v2::make_unexpected(v2::error::error_t::IO_ERROR);
        for (uint8_t value : tx) _lcd.data(value);
        return {};
    }

    result_t<void> transferBackend(v2::bus::OperationContext<v2::spi::MasterAccessConfig>& context,
                                   const v2::spi::TransferDesc& desc, v2::data::Source* src, size_t tx_len,
                                   v2::data::Sink* dst, size_t rx_len) override
    {
        return IBus::transferBackend(context, desc, src, std::min(tx_len, max_transfer), dst, rx_len);
    }

private:
    LcdDecoder& _lcd;
};

constexpr uint8_t kNoInit[] = {0xFF};

/// PortableSpiDisplay on a ChunkLcdBus.
struct ChunkPanel {
    ChunkPanel(uint16_t w, uint16_t h, lhal_if_v2_pixel_format_t fmt, size_t temp_cap,
               v2::memory::Allocator* allocator = nullptr, int pin_bl = -1)
        : lcd{w, h, fmt->bytes_per_pixel}
    {
        auto& hal      = v2::getLovyan_Hal();
        const auto key = v2::bus::ResourceKey::fromPins(v2::types::bus_kind_t::SPI, {61, 62, 63});
        auto made      = v2::bus::GlobalBusRegistry::instance().acquireOrFind(
            hal.resourceDomain().ownerDomainId(), v2::types::bus_kind_t::SPI, v2::bus::BusRole::Master, key,
            [&]() -> result_t<std::unique_ptr<v2::bus::IBus>> {
                auto created = std::make_unique<ChunkLcdBus>(lcd);
                created->bindLocalResources(hal.resourceDomain().localResources());
                bus = created.get();
                return std::unique_ptr<v2::bus::IBus>(std::move(created));
            });
        EXPECT_TRUE(made.has_value());
        if (!made.has_value()) return;
        token    = v2::spi::BusHandle{made.value()};
        auto cfg = SpiPanelConfig::withDcPin(54, w, h).setPinCs(55).setNativeFormat(fmt);
        if (pin_bl >= 0) {
            cfg.setPinBl(static_cast<v2::types::gpio_number_t>(pin_bl));
        }
        cfg.init_cmds            = kNoInit;
        cfg.temp_alloc_max_bytes = temp_cap;
        cfg.allocator            = allocator;
        EXPECT_EQ(display.begin(token, cfg), LHAL_IF_V2_OK);
    }

    ~ChunkPanel()
    {
        display.end();
        EXPECT_TRUE(v2::getLovyan_Hal().SPI.close(token).has_value());
    }

    const lhal_if_v2_display_ext_source_t* ext()
    {
        return static_cast<const lhal_if_v2_display_ext_source_t*>(
            display.handle().queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    }

    LcdDecoder lcd;
    ChunkLcdBus* bus = nullptr;
    v2::spi::BusHandle token{};
    PortableSpiDisplay display;
};

/// lhal_if_v2_display_pixel_reader_t over the pattern.
struct PatternReader {
    lhal_if_v2_display_pixel_reader_t raw()
    {
        return {this, &PatternReader::read};
    }

    static lhal_if_v2_status_t read(void* ctx, void* dst, size_t len)
    {
        auto& self = *static_cast<PatternReader*>(ctx);
        self.calls.emplace_back(static_cast<uint8_t*>(dst), len);
        if (self.calls.size() == self.fail_call) return self.status;
        for (size_t i = 0; i < len; ++i) static_cast<uint8_t*>(dst)[i] = patternAt(self.pos + i);
        self.pos += len;
        return LHAL_IF_V2_OK;
    }

    std::vector<std::pair<uint8_t*, size_t>> calls;
    size_t pos                 = 0;
    size_t fail_call           = 0;
    lhal_if_v2_status_t status = LHAL_IF_V2_OK;
};

const auto kRgb565 = lhal_if_v2_pixel_format_rgb565_be;
const auto kRgb888 = lhal_if_v2_pixel_format_rgb888;

}  // namespace

// ---- Band fallback ---------------------------------------------------------

TEST(WriteRectSourceBands, AnyFragmentSizeReproducesThePixels)
{
    for (const size_t fragment : {size_t{1}, size_t{3}, size_t{641}, size_t{100000}}) {
        BandLeakCheck leaks;
        BandDisplay disp(330u, 50u, kRgb565());
        PatternSource src;
        src.fragment       = fragment;
        const size_t total = 320u * 41u * 2u;
        ASSERT_EQ(v2::display::writeRect(disp.handle(), 5u, 7u, 320u, 41u, kRgb565(), src), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.rectBytes(5u, 7u, 320u, 41u), patternBytes(total)) << "fragment " << fragment;
        EXPECT_EQ(src.consumed, total);
        EXPECT_LE(src.largest_request, 4096u);
        EXPECT_EQ(disp.flushes, 0u);
        // 6 rows of 640 B fit 4096 B.
        ASSERT_EQ(disp.bands.size(), 7u);
        EXPECT_EQ(disp.bands.front().rows, 6u);
        EXPECT_EQ(disp.bands.back().rows, 5u);
        EXPECT_TRUE(disp.bands.front().in_pool);
    }
}

TEST(WriteRectSourceBands, StopsPeekingAtTheDeclaredSize)
{
    BandLeakCheck leaks;
    BandDisplay disp(16u, 4u, kRgb565());
    PatternSource src;
    src.fragment = 48u;
    ASSERT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_OK);
    EXPECT_EQ(src.peeks, 4u);  // end check, 48 + 48 + 32
    EXPECT_EQ(src.consumed, 128u);
    EXPECT_EQ(src.largest_request, 128u);
}

TEST(WriteRectSourceBands, LongerSpanThanRequestedIsCutToTheRequest)
{
    BandLeakCheck leaks;
    BandDisplay disp(16u, 4u, kRgb565());
    PatternSource src;
    src.over_lend = true;
    src.fragment  = 1000u;
    ASSERT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_OK);
    EXPECT_EQ(src.peeks, 2u);  // end check, pixels
    EXPECT_EQ(src.consumed, 128u);
    EXPECT_EQ(disp.gram, patternBytes(128u));
}

TEST(WriteRectSourceBands, SourceFailuresEndTheCallWithTheirCode)
{
    // Band = 4096 B = 8 rows of 512 B; the failures hit the second band.
    const auto run = [](PatternSource& src, size_t expected_bands) {
        BandLeakCheck leaks;
        BandDisplay disp(256u, 20u, kRgb565());
        const auto st = v2::display::writeRect(disp.handle(), 0u, 0u, 256u, 20u, kRgb565(), src);
        EXPECT_EQ(disp.bands.size(), expected_bands);
        return st;
    };
    {
        PatternSource src;  // ends early, in the middle of a pixel
        src.size = 4097u;
        EXPECT_EQ(run(src, 1u), LHAL_IF_V2_BUFFER_UNDERFLOW);
        EXPECT_EQ(src.peeks, 4u);
    }
    {
        PatternSource src;
        src.error_at = 5000u;
        EXPECT_EQ(run(src, 1u), LHAL_IF_V2_CHECKSUM_ERROR);
        EXPECT_EQ(src.peeks, 4u);
    }
    {
        PatternSource src;
        src.fail_advance = 2u;
        EXPECT_EQ(run(src, 1u), LHAL_IF_V2_DISCONNECTED);
        EXPECT_EQ(src.peeks, 3u);
    }
    {
        PatternSource src;  // an error object without an error code
        src.error_at   = 0u;
        src.peek_error = v2::error::error_t::OK;
        EXPECT_EQ(run(src, 0u), LHAL_IF_V2_IO_ERROR);
    }
}

// Callers test status < 0, so a non-negative code must not leave the call.
TEST(WriteRectSourceBands, NonNegativeSourceErrorIsReportedAsFailure)
{
    class OddErrorSource final : public v2::data::Source {
    public:
        v2::result_t<v2::data::ConstDataSpan> peek(size_t) override
        {
            return v2::make_unexpected(code);
        }
        v2::result_t<void> advance(size_t) override
        {
            return {};
        }
        bool eof() const override
        {
            return false;
        }
        v2::error::error_t code = v2::error::error_t::OK;
    };
    uint8_t pixels[8u * 8u * 2u] = {};
    v2::display::FramebufferDisplay fb;
    ASSERT_EQ(fb.begin(pixels, 8u, 8u, kRgb565()), LHAL_IF_V2_OK);
    for (const auto code : {v2::error::error_t::OK, v2::error::error_t::ASYNC_RUNNING}) {
        OddErrorSource src;
        src.code = code;
        EXPECT_EQ(v2::display::writeRect(fb.handle(), 0u, 0u, 8u, 8u, kRgb565(), src), LHAL_IF_V2_IO_ERROR);
    }
}

// 257 px of 1 bpp take 33 bytes with 7 unused bits at the end of every row.
// The x offset moves the rows across byte boundaries of the framebuffer.
TEST(WriteRectSourceBands, SubBytePixelsKeepTheirRowsAndNeighbours)
{
    constexpr uint16_t kFbW = 272u, kFbH = 127u, kX = 3u, kY = 1u, kRectW = 257u, kRectH = 125u;
    constexpr size_t kRow = 33u, kFbRow = kFbW / 8u;
    std::vector<uint8_t> in(kRow * kRectH);
    for (size_t i = 0; i < in.size(); ++i) {
        in[i] = static_cast<uint8_t>((i * 37u) ^ (i >> 3));
    }
    const auto bit = [](const std::vector<uint8_t>& v, size_t row, size_t y, size_t x) {
        return (v[y * row + x / 8u] >> (7u - x % 8u)) & 1u;
    };
    for (const uint8_t background : {uint8_t{0x00}, uint8_t{0xFF}}) {
        std::vector<uint8_t> fb_mem(kFbRow * kFbH, background);
        v2::display::FramebufferDisplay fb;
        const auto fmt = lhal_if_v2_pixel_format_mono1_msb();
        ASSERT_EQ(fb.begin(fb_mem.data(), kFbW, kFbH, fmt), LHAL_IF_V2_OK);
        v2::data::MemorySource src{v2::data::ConstDataSpan{in.data(), in.size()}};
        ASSERT_EQ(v2::display::writeRect(fb.handle(), kX, kY, kRectW, kRectH, fmt, src), LHAL_IF_V2_OK);
        EXPECT_TRUE(src.eof());
        size_t wrong = 0;
        for (size_t y = 0; y < kFbH; ++y) {
            for (size_t x = 0; x < kFbW; ++x) {
                const bool inside   = x >= kX && x < kX + kRectW && y >= kY && y < kY + kRectH;
                const unsigned want = inside ? bit(in, kRow, y - kY, x - kX) : (background & 1u);
                wrong += (bit(fb_mem, kFbRow, y, x) != want) ? 1u : 0u;
            }
        }
        EXPECT_EQ(wrong, 0u);
    }
}

TEST(WriteRectSourceBands, DisplayFailureStopsTheStreamAndReturnsTheBand)
{
    BandLeakCheck leaks;
    BandDisplay disp(256u, 20u, kRgb565());
    disp.fail_band = 1u;
    PatternSource src;
    EXPECT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 256u, 20u, kRgb565(), src), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(src.consumed, 2u * 4096u);
}

TEST(WriteRectSourceBands, BandsFollowTheVerticalAlignment)
{
    BandLeakCheck leaks;
    // 4096 / 480 = 8 rows, cut to 6 by align_y = 3; 24 bpp, x aligned to 4.
    BandDisplay disp(172u, 30u, kRgb888(), 4u, 3u);
    PatternSource src;
    src.fragment = 7u;
    ASSERT_EQ(v2::display::writeRect(disp.handle(), 4u, 6u, 160u, 21u, kRgb888(), src), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.rectBytes(4u, 6u, 160u, 21u), patternBytes(160u * 21u * 3u));
    std::vector<uint16_t> rows;
    for (const auto& band : disp.bands) rows.push_back(band.rows);
    EXPECT_EQ(rows, (std::vector<uint16_t>{6u, 6u, 6u, 3u}));
}

TEST(WriteRectSourceBands, AlignedRowsWiderThanTheBandAreSentTogether)
{
    for (const uint16_t align_y : {uint16_t{1}, uint16_t{2}}) {
        BandLeakCheck leaks;
        BandDisplay disp(1500u, 4u, kRgb888(), 1u, align_y);  // 4500 B a row
        PatternSource src;
        src.fragment = 1000u;
        ASSERT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 1500u, 4u, kRgb888(), src), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.gram, patternBytes(disp.gram.size()));
        ASSERT_EQ(disp.bands.size(), 4u / align_y);
        for (const auto& band : disp.bands) EXPECT_EQ(band.rows, align_y);
    }
}

TEST(WriteRectSource, RejectedArgumentsNeverTouchTheSource)
{
    struct Case {
        const char* name;
        uint16_t x, y, w, h;
        lhal_if_v2_pixel_format_t fmt;
        lhal_if_v2_status_t expected;
    };
    const std::vector<Case> cases = {
        {"null format", 0, 0, 8, 8, nullptr, LHAL_IF_V2_INVALID_ARGUMENT},
        {"other format", 0, 0, 8, 8, lhal_if_v2_pixel_format_rgb565_le(), LHAL_IF_V2_UNSUPPORTED},
        {"right edge", 12, 0, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"bottom edge", 0, 12, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"x + w wraps 16 bits", 65532, 0, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"y + h wraps 16 bits", 0, 65532, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"x alignment", 2, 0, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"w alignment", 0, 0, 6, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"y alignment", 0, 2, 8, 8, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"h alignment", 0, 0, 8, 6, kRgb565(), LHAL_IF_V2_INVALID_ARGUMENT},
        {"empty width", 0, 0, 0, 8, kRgb565(), LHAL_IF_V2_OK},
        {"empty height", 0, 0, 8, 0, kRgb565(), LHAL_IF_V2_OK},
    };
    BandDisplay disp(16u, 16u, kRgb565(), 4u, 4u);
    for (const auto& c : cases) {
        PatternSource src;
        EXPECT_EQ(v2::display::writeRect(disp.handle(), c.x, c.y, c.w, c.h, c.fmt, src), c.expected) << c.name;
        EXPECT_EQ(src.touches(), 0u) << c.name;
    }
    PatternSource src;
    EXPECT_EQ(v2::display::writeRect(DisplayHandle{}, 0u, 0u, 8u, 8u, kRgb565(), src), LHAL_IF_V2_CLOSED);
    auto stale = disp.handle();
    stale.raw.token++;
    EXPECT_EQ(v2::display::writeRect(stale, 0u, 0u, 8u, 8u, kRgb565(), src), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(src.touches(), 0u);
    EXPECT_TRUE(disp.bands.empty());
}

TEST(WriteRectSource, ExtensionWithoutItsFunctionFallsBackToBands)
{
    static const lhal_if_v2_display_ext_source_t ext{nullptr};
    BandDisplay disp(16u, 16u, kRgb565());
    disp.ext = &ext;
    PatternSource src;
    EXPECT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 16u, 16u, kRgb565(), src), LHAL_IF_V2_OK);
    EXPECT_EQ(disp.bands.size(), 1u);
}

TEST(WriteRectSource, ExtensionTakesTheWholeRectangle)
{
    struct Seen {
        size_t calls;
        uint64_t token;
        lhal_if_v2_image_rect_t rect;
        uint32_t flags;
        std::array<uint8_t, 8> head;
    };
    static Seen seen;
    seen = {};
    static const lhal_if_v2_display_ext_source_t ext{
        [](void*, uint64_t token, const lhal_if_v2_image_rect_t* rect, lhal_if_v2_pixel_format_t,
           const lhal_if_v2_display_pixel_reader_t* reader, uint32_t flags) -> lhal_if_v2_status_t {
            ++seen.calls;
            seen.token    = token;
            seen.rect     = *rect;
            seen.flags    = flags;
            const auto st = reader->read(reader->ctx, seen.head.data(), seen.head.size());
            return st != LHAL_IF_V2_OK ? st : static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_BUSY);
        }};
    BandDisplay disp(16u, 16u, kRgb565());
    disp.ext = &ext;
    PatternSource src;
    src.fragment = 3u;
    // Whatever the provider returns is final: no retry through write_rect().
    EXPECT_EQ(v2::display::writeRect(disp.handle(), 1u, 2u, 3u, 4u, kRgb565(), src), LHAL_IF_V2_BUSY);
    EXPECT_EQ(seen.calls, 1u);
    EXPECT_EQ(seen.token, BandDisplay::kToken);
    EXPECT_EQ(seen.rect.x, 1u);
    EXPECT_EQ(seen.rect.y, 2u);
    EXPECT_EQ(seen.rect.w, 3u);
    EXPECT_EQ(seen.rect.h, 4u);
    EXPECT_EQ(seen.flags, 0u);
    const auto head = patternBytes(8u);
    EXPECT_TRUE(std::equal(head.begin(), head.end(), seen.head.begin()));
    EXPECT_TRUE(disp.bands.empty());
}

// ---- Staged path on a backend without DMA leases ---------------------------

TEST(WriteRectSourceStaged, OneWindowCarriesEveryPixel)
{
    for (const auto fmt : {kRgb565(), kRgb888()}) {
        for (const size_t temp_cap : {size_t{0}, size_t{100}, size_t{500}, size_t{4096}}) {
            ChunkPanel panel(64u, 40u, fmt, temp_cap);
            ASSERT_NE(panel.bus, nullptr);
            ASSERT_NE(panel.ext(), nullptr);
            auto& alloc       = v2::getLovyan_Hal().Memory;
            const auto used   = alloc.usedBlocks();
            const auto before = panel.bus->accesses;
            PatternSource src;
            src.fragment = 11u;
            ASSERT_EQ(v2::display::writeRect(panel.display.handle(), 3u, 2u, 60u, 37u, fmt, src), LHAL_IF_V2_OK);
            const auto expected = patternBytes(size_t{60} * 37u * fmt->bytes_per_pixel);
            EXPECT_EQ(panel.lcd.pixels, expected) << fmt->name << " cap " << temp_cap;
            EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C}));
            // The window starts at the rectangle's corner.
            const size_t corner = (2u * 64u + 3u) * fmt->bytes_per_pixel;
            EXPECT_TRUE(std::equal(expected.begin(), expected.begin() + 60 * fmt->bytes_per_pixel,
                                   panel.lcd.gram.begin() + static_cast<std::ptrdiff_t>(corner)));
            EXPECT_EQ(panel.bus->accesses, before + 1u);
            EXPECT_EQ(panel.bus->open_accesses, 0u);
            EXPECT_EQ(src.consumed, expected.size());
            EXPECT_EQ(alloc.usedBlocks(), used);
        }
    }
}

TEST(WriteRectSourceStaged, ReaderErrorWinsAndTheAccessIsClosed)
{
    ChunkPanel panel(64u, 64u, kRgb565(), 1024u);
    ASSERT_NE(panel.ext(), nullptr);
    auto& alloc     = v2::getLovyan_Hal().Memory;
    const auto used = alloc.usedBlocks();
    const auto h    = panel.display.handle();
    for (const auto status : {LHAL_IF_V2_DISCONNECTED, LHAL_IF_V2_ASYNC_RUNNING}) {
        PatternReader reader;
        reader.fail_call                   = 3u;
        reader.status                      = static_cast<lhal_if_v2_status_t>(status);
        const auto raw                     = reader.raw();
        const lhal_if_v2_image_rect_t rect = {0u, 0u, 64u, 64u};
        const auto want                    = (status < 0) ? status : LHAL_IF_V2_IO_ERROR;
        EXPECT_EQ(panel.ext()->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &raw, 0u), want);
        EXPECT_EQ(reader.calls.size(), 3u);
        EXPECT_EQ(panel.bus->open_accesses, 0u);
        EXPECT_EQ(alloc.usedBlocks(), used);
    }
    // The display is usable again.
    panel.lcd.pixels.clear();
    PatternSource src;
    EXPECT_EQ(v2::display::writeRect(h, 0u, 0u, 64u, 64u, kRgb565(), src), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.pixels, patternBytes(8192u));
}

TEST(WriteRectSourceStaged, TransportErrorIsReturned)
{
    ChunkPanel panel(64u, 64u, kRgb565(), 1024u);
    auto& alloc     = v2::getLovyan_Hal().Memory;
    const auto used = alloc.usedBlocks();
    {
        panel.bus->fail_chunk = panel.bus->chunks + 3u;  // CASET, RASET, one face, then this
        PatternSource src;
        EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 64u, 64u, kRgb565(), src),
                  LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(panel.bus->open_accesses, 0u);
        EXPECT_EQ(alloc.usedBlocks(), used);
        panel.bus->fail_chunk = SIZE_MAX;
    }
    {
        panel.bus->fail_begin_access = true;
        PatternSource src;
        EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 64u, 64u, kRgb565(), src),
                  LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(src.advances, 0u);
        EXPECT_EQ(alloc.usedBlocks(), used);
        panel.bus->fail_begin_access = false;
    }
}

TEST(WriteRectSourceStaged, ShortTransferIsNotSuccess)
{
    ChunkPanel panel(64u, 64u, kRgb565(), 1024u);
    panel.bus->max_transfer = 3000u;
    PatternSource src;
    EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 64u, 64u, kRgb565(), src),
              LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(panel.lcd.pixels.size(), 3000u);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(WriteRectSourceStaged, ExtensionChecksItsOwnArguments)
{
    ChunkPanel panel(16u, 16u, kRgb565(), 1024u);
    const auto* ext = panel.ext();
    ASSERT_NE(ext, nullptr);
    const auto h = panel.display.handle();
    PatternReader reader;
    const auto raw = reader.raw();
    const lhal_if_v2_display_pixel_reader_t none{&reader, nullptr};
    const lhal_if_v2_image_rect_t full    = {0u, 0u, 16u, 16u};
    const lhal_if_v2_image_rect_t empty   = {0u, 0u, 0u, 16u};
    const lhal_if_v2_image_rect_t outside = {1u, 0u, 16u, 16u};
    const auto call = [&](uint64_t token, const lhal_if_v2_image_rect_t* rect, lhal_if_v2_pixel_format_t fmt,
                          const lhal_if_v2_display_pixel_reader_t* from,
                          uint32_t flags) { return ext->write_rect_from(h.raw.ctx, token, rect, fmt, from, flags); };
    EXPECT_EQ(call(h.raw.token + 1u, &full, kRgb565(), &raw, 0u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(call(h.raw.token, nullptr, kRgb565(), &raw, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &full, kRgb565(), nullptr, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &full, kRgb565(), &none, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &full, nullptr, &raw, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &full, kRgb565(), &raw, 1u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &full, kRgb888(), &raw, 0u), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(call(h.raw.token, &outside, kRgb565(), &raw, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(call(h.raw.token, &outside, kRgb888(), &raw, 0u), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(call(h.raw.token, &empty, kRgb565(), &raw, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(reader.calls.empty());
    EXPECT_TRUE(panel.lcd.commands.empty());
}

// ---- Lease bookkeeping of the staged source --------------------------------

TEST(StagedReaderSource, FacesAlternateAndAreRefilledOnlyWhenDone)
{
    v2::memory::Allocator alloc;
    PatternReader reader;
    {
        StagedReaderSource src{reader.raw(), 1000u, 2u, &alloc, 300u};  // faces of 256 B
        auto a = SourceZeroCopy::acquireDmaLease(src, 4096u);
        auto b = SourceZeroCopy::acquireDmaLease(src, 4096u);
        ASSERT_EQ(a.len, 256u);
        ASSERT_EQ(b.len, 256u);
        EXPECT_NE(a.ptr, b.ptr);
        // Both faces are on loan: nothing to lend, and no read into them.
        EXPECT_EQ(SourceZeroCopy::acquireDmaLease(src, 4096u).len, 0u);
        EXPECT_EQ(reader.calls.size(), 2u);
        EXPECT_FALSE(src.advance(1u).has_value());

        SourceZeroCopy::releaseDmaLease(src, a, true);
        auto c = SourceZeroCopy::acquireDmaLease(src, 4096u);
        EXPECT_EQ(c.ptr, a.ptr);
        EXPECT_EQ(c.len, 256u);
        SourceZeroCopy::releaseDmaLease(src, b, true);
        auto d = SourceZeroCopy::acquireDmaLease(src, 4096u);
        EXPECT_EQ(d.len, 1000u - 3u * 256u);
        EXPECT_FALSE(src.eof());
        SourceZeroCopy::releaseDmaLease(src, c, true);
        SourceZeroCopy::releaseDmaLease(src, d, true);
        EXPECT_TRUE(src.eof());
        EXPECT_EQ(reader.pos, 1000u);
        EXPECT_EQ(SourceZeroCopy::acquireDmaLease(src, 4096u).len, 0u);
        EXPECT_EQ(reader.calls.size(), 4u);
    }
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(StagedReaderSource, UnusedLeaseIsServedAgainInOrder)
{
    v2::memory::Allocator alloc;
    PatternReader reader;
    StagedReaderSource src{reader.raw(), 1024u, 2u, &alloc, 256u};
    std::vector<uint8_t> sent;
    const auto expected = patternBytes(1024u);
    auto first          = SourceZeroCopy::acquireDmaLease(src, 100u);
    auto second         = SourceZeroCopy::acquireDmaLease(src, 4096u);
    ASSERT_EQ(first.len, 100u);
    ASSERT_EQ(second.len, 156u);
    EXPECT_EQ(second.ptr, first.ptr + 100);
    SourceZeroCopy::releaseDmaLease(src, second, false);
    sent.insert(sent.end(), first.ptr, first.ptr + first.len);
    SourceZeroCopy::releaseDmaLease(src, first, true);
    while (!src.eof()) {
        // Every other span is offered as a lease first and refused.
        auto refused = SourceZeroCopy::acquireDmaLease(src, 60u);
        SourceZeroCopy::releaseDmaLease(src, refused, false);
        auto span = src.peek(90u);
        ASSERT_TRUE(span.has_value()) << v2::error::toString(span.error());
        ASSERT_NE(span->size, 0u);
        sent.insert(sent.end(), span->begin(), span->end());
        ASSERT_TRUE(src.advance(span->size).has_value());
    }
    EXPECT_EQ(sent, expected);
    EXPECT_EQ(reader.calls.size(), 4u);
}

TEST(StagedReaderSource, FaceSizeCoversWholePixelsAndCacheLines)
{
    v2::memory::Allocator alloc;
    const auto firstRead = [&](size_t total, size_t pixel_bytes, size_t cap) {
        PatternReader reader;
        StagedReaderSource src{reader.raw(), total, pixel_bytes, &alloc, cap};
        EXPECT_TRUE(src.peek(1u).has_value());
        return reader.calls.at(0).second;
    };
    EXPECT_EQ(firstRead(100000u, 2u, 4096u), 4096u);
    EXPECT_EQ(firstRead(100000u, 2u, 4000u), 3968u);
    EXPECT_EQ(firstRead(99999u, 3u, 4096u), 4032u);  // 21 * 192
    EXPECT_EQ(firstRead(1002u, 3u, 4096u), 1002u);   // the whole stream
    EXPECT_EQ(firstRead(99999u, 3u, 0u), 255u);      // stack
    EXPECT_EQ(firstRead(99999u, 3u, 191u), 255u);    // no aligned face fits the cap
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

TEST(StagedReaderSource, StackStagingIsNeverLent)
{
    PatternReader reader;
    StagedReaderSource src{reader.raw(), 1000u, 2u, nullptr, 4096u};
    EXPECT_EQ(SourceZeroCopy::acquireDmaLease(src, 4096u).len, 0u);
    EXPECT_TRUE(reader.calls.empty());
    auto span = src.peek(4096u);
    ASSERT_TRUE(span.has_value());
    EXPECT_EQ(span->size, 256u);
}

TEST(StagedReaderSource, DetachedFaceGoesWithTheNewestLease)
{
    auto alloc = std::make_unique<v2::memory::Allocator>();
    PatternReader reader;
    auto src   = std::make_unique<StagedReaderSource>(reader.raw(), 2048u, size_t{2}, alloc.get(), size_t{512});
    auto older = SourceZeroCopy::acquireDmaLease(*src, 256u);
    auto newer = SourceZeroCopy::acquireDmaLease(*src, 256u);
    ASSERT_EQ(newer.ptr, older.ptr + 256);
    const auto used_one_face = alloc->usedBlocks();

    auto storage = SourceZeroCopy::detachDmaLease(*src, newer);
    EXPECT_EQ(storage.base, older.ptr);
    auto nothing = SourceZeroCopy::detachDmaLease(*src, older);
    EXPECT_EQ(nothing.base, nullptr);
    EXPECT_EQ(nothing.shared, nullptr);
    // The faces may be gone, so the stream ends with an error, not with data.
    EXPECT_EQ(SourceZeroCopy::acquireDmaLease(*src, 256u).len, 0u);
    auto peeked = src->peek(16u);
    ASSERT_FALSE(peeked.has_value());
    EXPECT_EQ(peeked.error(), v2::error::error_t::INVALID_STATE);
    EXPECT_FALSE(src->eof());

    src.reset();
    EXPECT_EQ(alloc->usedBlocks(), used_one_face / 2u);  // only the idle face came back
    // The allocator may go first; the bytes stay valid until reclaim().
    alloc.reset();
    const auto expected = patternBytes(512u);
    EXPECT_TRUE(std::equal(expected.begin(), expected.end(), static_cast<const uint8_t*>(storage.base)));
    storage.reclaim();
    EXPECT_EQ(storage.base, nullptr);
}

TEST(StagedReaderSource, FaceStillOnLoanIsNotFreed)
{
    // No backend should leave a lease behind. If one does, DMA may still read
    // the face, so the source gives up the memory instead of freeing it.
    v2::memory::Allocator alloc;
    PatternReader reader;
    auto src       = std::make_unique<StagedReaderSource>(reader.raw(), 1024u, size_t{2}, &alloc, size_t{512});
    const auto all = alloc.usedBlocks();
    auto lease     = SourceZeroCopy::acquireDmaLease(*src, 512u);
    ASSERT_EQ(lease.len, 512u);
    src.reset();
    EXPECT_EQ(alloc.usedBlocks(), all / 2u);
    EXPECT_TRUE(alloc.isTempPoolAllocation(lease.ptr));
    alloc.deallocate(reader.calls.at(0).first);
}

TEST(StagedReaderSource, OlderLeaseCompletesAfterTheNewerIsDetached)
{
    // The descriptor that reports a DMA error is returned after the ones
    // behind it were detached.
    v2::memory::Allocator alloc;
    PatternReader reader;
    {
        StagedReaderSource src{reader.raw(), 2048u, 2u, &alloc, 512u};
        auto older   = SourceZeroCopy::acquireDmaLease(src, 512u);
        auto newer   = SourceZeroCopy::acquireDmaLease(src, 512u);
        auto storage = SourceZeroCopy::detachDmaLease(src, newer);
        EXPECT_EQ(storage.base, newer.ptr);
        SourceZeroCopy::releaseDmaLease(src, older, true);
        storage.reclaim();
    }
    EXPECT_EQ(alloc.usedBlocks(), 0u);
}

// ---- Real software SPI, local and behind a remote session ------------------

namespace {

/// Expander port wired to an LCD: samples MOSI on the rising clock edge
/// while CS is low (SPI mode 0), with D/C telling commands from data.
class LcdPort final : public v2::gpio::IPort {
public:
    enum : uint8_t { kClk, kMosi, kDc, kCs, kPins };

    explicit LcdPort(LcdDecoder& lcd) : _lcd{lcd}
    {
    }

protected:
    void _writePinEncoded(uint32_t pin, bool level) override
    {
        const bool rising = level && !_level[pin];
        _level[pin]       = level;
        if (_level[kCs]) {
            _bits = 0;
            return;
        }
        if (pin != kClk || !rising) return;
        _shift = static_cast<uint8_t>(_shift * 2u + (_level[kMosi] ? 1u : 0u));
        if (++_bits != 8) return;
        _bits = 0;
        if (_level[kDc]) {
            _lcd.data(_shift);
        } else {
            _lcd.command(_shift);
        }
    }
    bool _readPinEncoded(uint32_t pin) override
    {
        return _level[pin];
    }
    result_t<void> _setPinModeEncoded(uint32_t, v2::types::gpio_mode_t) override
    {
        return {};
    }
    v2::types::gpio_local_pin_t _toLocalPin(uint32_t pin) const override
    {
        return static_cast<v2::types::gpio_local_pin_t>(pin);
    }
    uint32_t _fromLocalPin(v2::types::gpio_local_pin_t pin) const override
    {
        return pin;
    }

private:
    LcdDecoder& _lcd;
    std::array<bool, kPins> _level{false, false, true, true};
    uint8_t _shift = 0;
    int _bits      = 0;
};

class LcdGpio final : public v2::gpio::IGPIO {
public:
    explicit LcdGpio(LcdDecoder& lcd) : _port{lcd}
    {
    }
    v2::gpio::IPort* portForPin(v2::types::gpio_local_pin_t) const override
    {
        return &_port;
    }
    v2::gpio::IPort* getPort(uint8_t) const override
    {
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return LcdPort::kPins;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }

private:
    mutable LcdPort _port;
};

constexpr v2::types::gpio_slot_t kLcdSlot = 1;

constexpr v2::types::gpio_number_t lcdPin(uint8_t pin)
{
    return v2::types::makeGpioNumber(kLcdSlot, pin);
}

constexpr uint16_t kLcdW = 70u;
constexpr uint16_t kLcdH = 44u;

/// Draws `w` x `h` pixels, in `bands` windows, on the SPI LCD wired to
/// `lcdPin()` through `hal`.
void drawThroughBands(v2::Hal& hal, LcdDecoder& lcd, uint16_t w, uint16_t h, size_t bands)
{
    v2::spi::BusConfig pins;
    pins.pin_clk  = lcdPin(LcdPort::kClk);
    pins.pin_mosi = lcdPin(LcdPort::kMosi);
    auto bus      = hal.SPI.acquire(pins);
    ASSERT_TRUE(bus.has_value()) << v2::error::toString(bus.error());
    auto cfg      = SpiPanelConfig::withDcPin(lcdPin(LcdPort::kDc), kLcdW, kLcdH).setPinCs(lcdPin(LcdPort::kCs));
    cfg.init_cmds = kNoInit;
    {
        PortableSpiDisplay disp;
        ASSERT_EQ(disp.begin(bus.value(), cfg), LHAL_IF_V2_OK);
        EXPECT_EQ(disp.handle().queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE), nullptr);
        EXPECT_NE(disp.handle().extTransform(), nullptr);
        PatternSource src;
        src.fragment = 5u;
        EXPECT_EQ(v2::display::writeRect(disp.handle(), 2u, 1u, w, h, kRgb565(), src), LHAL_IF_V2_OK);
        const auto expected = patternBytes(size_t{w} * h * 2u);
        EXPECT_EQ(lcd.pixels, expected);
        EXPECT_EQ(lcd.commands.size(), 3u * bands);
        for (size_t row = 0; row < h; ++row) {
            const auto* sent  = expected.data() + row * w * 2u;
            const auto* shown = lcd.gram.data() + ((row + 1u) * kLcdW + 2u) * 2u;
            ASSERT_EQ(std::memcmp(sent, shown, w * 2u), 0) << "row " << row;
        }
    }
    EXPECT_TRUE(hal.SPI.close(bus.value()).has_value());
}

class BytePipe final : public v2::data::StreamReader, public v2::data::StreamWriter {
public:
    result_t<size_t> read(v2::data::DataSpan dst) override
    {
        std::lock_guard<std::mutex> lock{_mutex};
        const size_t n = std::min(dst.size, _bytes.size());
        for (size_t i = 0; i < n; ++i) {
            dst.data[i] = _bytes.front();
            _bytes.pop_front();
        }
        return n;
    }
    result_t<size_t> readableBytes(void) override
    {
        std::lock_guard<std::mutex> lock{_mutex};
        return _bytes.size();
    }
    result_t<size_t> write(ConstDataSpan src) override
    {
        std::lock_guard<std::mutex> lock{_mutex};
        _bytes.insert(_bytes.end(), src.begin(), src.end());
        return src.size;
    }

private:
    std::mutex _mutex;
    std::deque<uint8_t> _bytes;
};

}  // namespace

TEST(WriteRectSourceBands, SoftwareSpiHasNoExtensionAndDrawsThePixels)
{
    LcdDecoder lcd{kLcdW, kLcdH, 2u};
    LcdGpio gpio{lcd};
    v2::ResourceDomain domain;
    v2::Hal hal{domain};
    ASSERT_TRUE(hal.begin().has_value());
    ASSERT_TRUE(hal.Gpio.addGPIO(&gpio, kLcdSlot).has_value());
    drawThroughBands(hal, lcd, 64u, 40u, 2u);
    EXPECT_TRUE(hal.Gpio.removeGPIO(kLcdSlot).has_value());
    EXPECT_TRUE(hal.end().has_value());
}

TEST(WriteRectSourceBands, RemoteSpiHasNoExtensionAndDrawsThePixels)
{
    namespace remote = v2::remote;
    LcdDecoder lcd{kLcdW, kLcdH, 2u};
    LcdGpio gpio{lcd};
    BytePipe c2s;
    BytePipe s2c;
    v2::ResourceDomain server_domain;
    v2::Hal server_hal{server_domain};
    ASSERT_TRUE(server_hal.begin().has_value());
    ASSERT_TRUE(server_hal.Gpio.addGPIO(&gpio, kLcdSlot).has_value());
    {
        std::vector<uint8_t> scratch(remote::kMaxScriptSize);
        remote::Server server{v2::data::DataSpan{scratch.data(), scratch.size()}};
        remote::ServerPhysicalBusPool phys{&server_hal};
        remote::ServerBusPool pool{};
        pool.server = &server;
        pool.phys   = &phys;
        server.setBusCreateHandler(&remote::ServerBusPool::handler, &pool);
        remote::RemoteServerHandler handler{};
        handler.server             = &server;
        handler.pool               = &pool;
        handler.advertise_liveness = true;
        std::vector<uint8_t> rx(4096u);
        std::vector<uint8_t> tx(4096u);
        v2::data::StreamSource wire_in{c2s, v2::data::DataSpan{rx.data(), rx.size()}};
        v2::data::StreamSink wire_out{s2c, v2::data::DataSpan{tx.data(), tx.size()}};
        v2::data::MuxFrameEncoder encoder;
        v2::data::MuxFrameDecoder decoder;
        remote::RemoteServerAdapter adapter{encoder, decoder, wire_in, wire_out};
        adapter.setHandler(&remote::RemoteServerHandler::handler, &handler);
        adapter.setPollHandler(&remote::RemoteServerHandler::poll, &handler);

        std::atomic<bool> stop{false};
        std::thread service([&] {
            while (!stop.load(std::memory_order_acquire)) {
                auto served = adapter.service();
                if (!served.has_value()) break;
                if (served.value() == 0) std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        });
        {
            v2::ResourceDomain client_domain;
            v2::Hal client{client_domain};
            remote::DeviceConfig device{};
            device.response_timeout_ms = 5000;
            const auto connected       = remote::connect(client, s2c, c2s, device);
            EXPECT_TRUE(connected.has_value());
            if (connected.has_value()) {
                // A server on software SPI takes one short frame per transfer,
                // so the rectangle stays below remote::kMaxAtomicSPITx.
                static_assert(12u * 9u * 2u <= remote::kMaxAtomicSPITx);
                drawThroughBands(client, lcd, 12u, 9u, 1u);
                EXPECT_TRUE(client.end().has_value());
            }
        }
        stop.store(true, std::memory_order_release);
        service.join();
        pool.releaseAll();
    }
    EXPECT_TRUE(server_hal.Gpio.removeGPIO(kLcdSlot).has_value());
    EXPECT_TRUE(server_hal.end().has_value());
}

// ---- End of the Source ------------------------------------------------------

TEST(WriteRectSourceEnd, EndedSourceIsTheEndAndTouchesNoBus)
{
    ChunkPanel panel{16u, 4u, kRgb565(), 4096u};
    const size_t accesses = panel.bus->accesses;
    PatternSource src;
    src.size = 128u;
    ASSERT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_OK);
    const size_t drawn = panel.bus->accesses;
    EXPECT_GT(drawn, accesses);
    EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 16u, 4u, kRgb565(), src),
              LHAL_IF_V2_END_OF_STREAM);
    EXPECT_EQ(panel.bus->accesses, drawn);
}

TEST(WriteRectSourceEnd, EmptyButOpenSourceIsAnUnderflow)
{
    class IdleSource final : public v2::data::Source {
    public:
        result_t<ConstDataSpan> peek(size_t) override
        {
            return ConstDataSpan{};
        }
        result_t<void> advance(size_t) override
        {
            return {};
        }
        bool eof() const override
        {
            return false;
        }
    } src;
    BandDisplay disp(16u, 4u, kRgb565());
    EXPECT_EQ(v2::display::writeRect(disp.handle(), 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_TRUE(disp.bands.empty());
}

TEST(WriteRectSourceEnd, EndReportedInsideTheRectangleIsAnUnderflow)
{
    BandDisplay bands(16u, 4u, kRgb565());
    ChunkPanel panel{16u, 4u, kRgb565(), 4096u};
    for (const DisplayHandle handle : {bands.handle(), panel.display.handle()}) {
        PatternSource src;
        src.error_at   = 50u;
        src.peek_error = v2::error::error_t::END_OF_STREAM;
        EXPECT_EQ(v2::display::writeRect(handle, 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_BUFFER_UNDERFLOW);
        // Nothing left from the start: now it is the end.
        EXPECT_EQ(v2::display::writeRect(handle, 0u, 0u, 16u, 4u, kRgb565(), src), LHAL_IF_V2_END_OF_STREAM);
    }
}

TEST(WriteRectSourceFifo, DrawsEveryFrameAndTellsHowTheStreamEnded)
{
    constexpr size_t kFrame = 128u;
    struct Case {
        size_t sent;
        size_t total;
        bool close;
        lhal_if_v2_status_t status;
    };
    constexpr size_t kOpen = v2::data::WaitingFIFO::kUnlimited;
    const Case cases[]     = {
        {3u * kFrame, kOpen, true, LHAL_IF_V2_END_OF_STREAM},
        {3u * kFrame, 3u * kFrame, false, LHAL_IF_V2_END_OF_STREAM},
        {2u * kFrame + 50u, kOpen, true, LHAL_IF_V2_BUFFER_UNDERFLOW},
        {2u * kFrame + 50u, kOpen, false, LHAL_IF_V2_BUFFER_UNDERFLOW},
        {2u * kFrame, 3u * kFrame, false, LHAL_IF_V2_BUFFER_UNDERFLOW},
        {2u * kFrame, kOpen, false, LHAL_IF_V2_BUFFER_UNDERFLOW},  // gave up between frames
    };
    for (const Case& c : cases) {
        ChunkPanel panel{16u, 4u, kRgb565(), 4096u};
        panel.lcd.pixels.clear();
        uint8_t buf[48];
        v2::data::WaitingFIFO fifo{buf, sizeof(buf), 20000u, c.total};
        std::thread producer{[&] {
            auto out = fifo.writer();
            for (size_t i = 0; i < c.sent; ++i) {
                const uint8_t byte = patternAt(i);
                ASSERT_TRUE(out.write(&byte, 1).has_value());
            }
            if (c.close) out.close();
        }};
        size_t frames = 0;
        lhal_if_v2_status_t status;
        {
            auto in = fifo.reader();
            while ((status = v2::display::writeRect(panel.display.handle(), 0u, 0u, 16u, 4u, kRgb565(), in)) ==
                   LHAL_IF_V2_OK) {
                ++frames;
            }
        }
        producer.join();
        EXPECT_EQ(status, c.status) << "sent " << c.sent << " total " << c.total;
        EXPECT_EQ(frames, c.sent / kFrame);
        ASSERT_GE(panel.lcd.pixels.size(), frames * kFrame);
        panel.lcd.pixels.resize(frames * kFrame);
        EXPECT_EQ(panel.lcd.pixels, patternBytes(frames * kFrame));
    }
}

TEST(WriteRectSourceFifo, WaitingForTheFirstPixelsDoesNotHoldTheBus)
{
    ChunkPanel panel{16u, 4u, kRgb565(), 4096u};
    const size_t accesses = panel.bus->accesses;
    uint8_t buf[128];
    v2::data::WaitingFIFO fifo{buf, sizeof(buf), 50u};
    auto out = fifo.writer();
    auto in  = fifo.reader();
    EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 16u, 4u, kRgb565(), in), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(panel.bus->accesses, accesses);
    // Once the rectangle has started, the wait happens with the bus held.
    ASSERT_TRUE(out.write("ab", 2).has_value());
    EXPECT_EQ(v2::display::writeRect(panel.display.handle(), 0u, 0u, 16u, 4u, kRgb565(), in), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_GT(panel.bus->accesses, accesses);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, BatchedAccessOpensOnceAcrossDrawsAndRestoresOutside)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();
    EXPECT_TRUE(h.hasAccessScope());
    const size_t base_acc = panel.bus->accesses;

    const std::array<uint8_t, 8> px_a{0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    const lhal_if::v2::ImageConstView view_a{px_a.data(), kRgb565(), 2u, 2u};

    // Outside any scope: every draw opens and closes its own Access.
    ASSERT_EQ(h.writeRect(0u, 0u, view_a), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(2u, 0u, view_a), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, base_acc + 2u);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Inside a scope: multiple draws, fillRect, write_rect_from, flush, readRect
    // and transform/power extensions all share one SPI Access.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, base_acc + 3u);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    ASSERT_EQ(h.writeRect(0u, 0u, view_a), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(2u, 0u, view_a), LHAL_IF_V2_OK);
    const lhal_if_v2_image_rect_t fill_r{4u, 0u, 2u, 2u};
    ASSERT_EQ(h.fillRect(fill_r, 0xABCDu), LHAL_IF_V2_OK);

    const std::array<uint8_t, 8> src_bytes{0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18};
    v2::data::MemorySource mem_src{ConstDataSpan{src_bytes.data(), src_bytes.size()}};
    ASSERT_EQ(v2::display::writeRect(h, 6u, 0u, 2u, 2u, kRgb565(), mem_src), LHAL_IF_V2_OK);

    EXPECT_EQ(h.flush(), LHAL_IF_V2_OK);

    ASSERT_NE(h.extTransform(), nullptr);
    EXPECT_EQ(h.extTransform()->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_OK);
    ASSERT_NE(h.extPower(), nullptr);
    EXPECT_EQ(h.extPower()->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);

    EXPECT_EQ(panel.bus->accesses, base_acc + 3u);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    ASSERT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Verify pixels written inside the scope landed in GRAM.
    EXPECT_EQ(panel.lcd.gram[0], 0x11u);
    EXPECT_EQ(panel.lcd.gram[1], 0x22u);
    EXPECT_EQ(panel.lcd.gram[8], 0xCDu);
    EXPECT_EQ(panel.lcd.gram[9], 0xABu);
    EXPECT_EQ(panel.lcd.gram[12], 0xA1u);
    EXPECT_EQ(panel.lcd.gram[13], 0xB2u);

    // Back outside the scope: next draw opens its own Access again.
    ASSERT_EQ(h.writeRect(0u, 2u, view_a), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, base_acc + 4u);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, NestedAccessCountsAndRejectsExcessEnd)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();
    EXPECT_TRUE(h.hasAccessScope());
    const size_t base_acc = panel.bus->accesses;

    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_INVALID_STATE);

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, base_acc + 1u);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_INVALID_STATE);

    // DisplayAccessGuard releases on finish() and does not double-end in dtor.
    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        ASSERT_TRUE(guard.ok());
        EXPECT_EQ(panel.bus->open_accesses, 1u);
        EXPECT_EQ(guard.finish(), LHAL_IF_V2_OK);
        EXPECT_EQ(panel.bus->open_accesses, 0u);
    }
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, ErrorInsideScopeSticksUntilEndAccessAndRecovers)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    const std::array<uint8_t, 8> px{1, 2, 3, 4, 5, 6, 7, 8};
    const lhal_if::v2::ImageConstView view{px.data(), kRgb565(), 2u, 2u};

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.bus->fail_chunk = panel.bus->chunks;
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    // Subsequent calls inside the broken scope carry the first error without
    // issuing further bus chunks (including empty rects, readRect, extensions,
    // flush, and nested beginAccess).
    const size_t chunks_after_fail = panel.bus->chunks;
    const size_t cmds_after_fail   = panel.lcd.commands.size();
    panel.bus->fail_chunk          = SIZE_MAX;
    EXPECT_EQ(h.writeRect(2u, 0u, view), LHAL_IF_V2_IO_ERROR);
    const lhal_if::v2::ImageConstView empty_view{px.data(), kRgb565(), 0u, 0u};
    EXPECT_EQ(h.writeRect(0u, 0u, empty_view), LHAL_IF_V2_IO_ERROR);
    const lhal_if_v2_image_rect_t r{0u, 0u, 2u, 2u};
    EXPECT_EQ(h.fillRect(r, 0x1234u), LHAL_IF_V2_IO_ERROR);
    const lhal_if_v2_image_rect_t empty_r{0u, 0u, 0u, 0u};
    EXPECT_EQ(h.fillRect(empty_r, 0x1234u), LHAL_IF_V2_IO_ERROR);
    uint8_t rx_buf[8]{};
    lhal_if::v2::ImageView rx_view{rx_buf, kRgb565(), 2u, 2u};
    EXPECT_EQ(h.readRect(0u, 0u, rx_view), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(h.beginAccess(), LHAL_IF_V2_IO_ERROR);
    ASSERT_NE(h.extTransform(), nullptr);
    EXPECT_EQ(h.extTransform()->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_IO_ERROR);
    uint32_t tf = 0xDEADBEEFu;
    EXPECT_EQ(h.extTransform()->get_transform(h.raw.ctx, h.raw.token, &tf), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(tf, 0xDEADBEEFu);
    ASSERT_NE(h.extPower(), nullptr);
    EXPECT_EQ(h.extPower()->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(h.extPower()->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 65535u), LHAL_IF_V2_IO_ERROR);
    // get_info() remains usable even when the scope has a sticky error.
    lhal_if_v2_display_info_t info{};
    EXPECT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->chunks, chunks_after_fail);
    EXPECT_EQ(panel.lcd.commands.size(), cmds_after_fail);

    // Outermost endAccess() releases the SPI Access and reports the first error.
    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_IO_ERROR);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Depth-2 scope: inner end pops with OK + consumed=true; outer end returns sticky.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.bus->fail_chunk = panel.bus->chunks;
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_IO_ERROR);
    panel.bus->fail_chunk = SIZE_MAX;
    consumed              = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_IO_ERROR);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Argument error inside a healthy scope is latched too (e.g. out-of-bounds fillRect).
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    const lhal_if_v2_image_rect_t oob{10u, 0u, 2u, 2u};
    EXPECT_EQ(h.fillRect(oob, 0x1234u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.writeRect(0u, 0u, empty_view), LHAL_IF_V2_INVALID_ARGUMENT);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Invalid flush flags inside a healthy scope also latch as the first error.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(nullptr, UINT32_MAX, 1u << 1), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_INVALID_ARGUMENT);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Unsupported pixel format in writeRect latches as the first error.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    const std::array<uint8_t, 12> rgb888{};
    const lhal_if::v2::ImageConstView bad_fmt_view{rgb888.data(), lhal_if_v2_pixel_format_rgb888(), 2u, 2u};
    EXPECT_EQ(h.writeRect(0u, 0u, bad_fmt_view), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_UNSUPPORTED);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // readRect returning UNSUPPORTED inside a healthy scope latches as the first error.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(h.readRect(0u, 0u, rx_view), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_UNSUPPORTED);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // A fresh scope afterwards succeeds cleanly.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_OK);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, StickyErrorBlocksSetBrightnessSideEffect)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u, nullptr, 19};
    auto h = panel.display.handle();
    ASSERT_NE(h.extPower(), nullptr);

    // Set backlight OFF outside the scope and observe its pin state.
    ASSERT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    auto* gpio = v2::getLovyan_Hal().resourceDomain().localResources().gpio;
    ASSERT_NE(gpio, nullptr);
    auto pin_before = gpio->tryGetPin(19);
    ASSERT_TRUE(pin_before.has_value());
    const auto level_before = pin_before->read();

    const std::array<uint8_t, 8> px{1, 2, 3, 4, 5, 6, 7, 8};
    const lhal_if::v2::ImageConstView view{px.data(), kRgb565(), 2u, 2u};

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.bus->fail_chunk = panel.bus->chunks;
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_IO_ERROR);
    panel.bus->fail_chunk = SIZE_MAX;

    EXPECT_EQ(h.extPower()->set_brightness(h.raw.ctx, h.raw.token, 65535u), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(pin_before->read(), level_before);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_IO_ERROR);
}

TEST(PortableSpiDisplayAccess, GuardReleasesOwnershipWhenStickyErrorClosesScopeAndDoesNotCloseNextScope)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    v2::spi::MasterAccessConfig other_cfg{};
    other_cfg.setPinCs(56).setFreq(1000000u);
    v2::spi::MasterAccessor other{panel.token, other_cfg};

    const std::array<uint8_t, 8> px{1, 2, 3, 4, 5, 6, 7, 8};
    const lhal_if::v2::ImageConstView view{px.data(), kRgb565(), 2u, 2u};

    bool scope_b_open = false;
    {
        lhal_if::v2::DisplayAccessGuard guard_a{h};
        ASSERT_TRUE(guard_a.ok());
        panel.bus->fail_chunk = panel.bus->chunks;
        EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_IO_ERROR);
        panel.bus->fail_chunk = SIZE_MAX;

        // Closing guard A returns the sticky error AND releases ownership.
        EXPECT_EQ(guard_a.finish(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(panel.bus->open_accesses, 0u);

        // Open a new scope B on the same handle while guard A is still alive.
        ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
        scope_b_open = true;
        EXPECT_EQ(panel.bus->open_accesses, 1u);

        // Repeating finish() on guard A keeps the first error and does not touch scope B.
        EXPECT_EQ(guard_a.finish(), LHAL_IF_V2_IO_ERROR);
        EXPECT_EQ(panel.bus->open_accesses, 1u);
    }
    // Destroying guard A did not close scope B: another Accessor is still excluded.
    ASSERT_TRUE(scope_b_open);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    auto r = other.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), v2::error::error_t::INVALID_STATE);

    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
    auto r2 = other.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(r2.has_value());
    ASSERT_TRUE(other.endAccess().has_value());
}

TEST(PortableSpiDisplayAccess, SameTaskOtherAccessorDuringScopeGetsInvalidState)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    v2::spi::MasterAccessConfig other_cfg{};
    other_cfg.setPinCs(56).setFreq(1000000u);
    v2::spi::MasterAccessor other{panel.token, other_cfg};

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    auto r = other.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), v2::error::error_t::INVALID_STATE);

    ASSERT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    auto r2 = other.beginAccess(v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(r2.has_value()) << v2::error::toString(r2.error());
    ASSERT_TRUE(other.endAccess().has_value());
}

TEST(PortableSpiDisplayAccess, EndAccessBusyFromCallbackKeepsScopeOpenUntilClosed)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    struct CallbackReader {
        lhal_if::v2::DisplayAccessGuard* guard = nullptr;
        lhal_if::v2::DisplayHandle handle{};
        lhal_if_v2_status_t reentrant_end_status = LHAL_IF_V2_OK;
        bool raw_consumed                        = true;
        bool called                              = false;
    } state{nullptr, h};

    const lhal_if_v2_display_pixel_reader_t reader{
        &state,
        [](void* ctx, void* dst, size_t len) -> lhal_if_v2_status_t {
            auto* s = static_cast<CallbackReader*>(ctx);
            if (!s->called) {
                s->called = true;
                // Raw endAccess() reports BUSY with consumed == false.
                EXPECT_EQ(s->handle.endAccess(&s->raw_consumed), LHAL_IF_V2_BUSY);
                // Guard::finish() also sees BUSY (unconsumed) and retains ownership.
                s->reentrant_end_status = s->guard->finish();
            }
            std::memset(dst, 0x5A, len);
            return LHAL_IF_V2_OK;
        },
    };

    const auto* ext_src =
        static_cast<const lhal_if_v2_display_ext_source_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    ASSERT_NE(ext_src, nullptr);
    const lhal_if_v2_image_rect_t rect{0u, 0u, 2u, 2u};

    {
        lhal_if::v2::DisplayAccessGuard guard{h};
        ASSERT_TRUE(guard.ok());
        state.guard = &guard;
        ASSERT_EQ(ext_src->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &reader, 0u), LHAL_IF_V2_OK);
        EXPECT_TRUE(state.called);
        EXPECT_FALSE(state.raw_consumed);
        EXPECT_EQ(state.reentrant_end_status, LHAL_IF_V2_BUSY);
        EXPECT_EQ(panel.bus->open_accesses, 1u);
        // Guard still owns the scope and closes it cleanly on exit (dtor).
    }
    EXPECT_EQ(panel.bus->open_accesses, 0u);
    bool consumed = true;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(consumed);
}

TEST(PortableSpiDisplayAccess, ReentrantBusyInCallbackIsNotLatchedAsStickyError)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    const std::array<uint8_t, 8> px{1, 2, 3, 4, 5, 6, 7, 8};
    const lhal_if::v2::ImageConstView view{px.data(), kRgb565(), 2u, 2u};

    struct ReentrantState {
        lhal_if::v2::DisplayHandle handle;
        const lhal_if::v2::ImageConstView* view;
        lhal_if_v2_status_t write_rv     = LHAL_IF_V2_OK;
        lhal_if_v2_status_t transform_rv = LHAL_IF_V2_OK;
        bool called                      = false;
    } state{h, &view};

    const lhal_if_v2_display_pixel_reader_t reader{
        &state,
        [](void* ctx, void* dst, size_t len) -> lhal_if_v2_status_t {
            auto* s = static_cast<ReentrantState*>(ctx);
            if (!s->called) {
                s->called       = true;
                s->write_rv     = s->handle.writeRect(0u, 0u, *s->view);
                s->transform_rv = s->handle.extTransform()->set_transform(s->handle.raw.ctx, s->handle.raw.token,
                                                                          LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X);
            }
            std::memset(dst, 0x3C, len);
            return LHAL_IF_V2_OK;
        },
    };

    const auto* ext_src =
        static_cast<const lhal_if_v2_display_ext_source_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    ASSERT_NE(ext_src, nullptr);
    const lhal_if_v2_image_rect_t rect{0u, 0u, 2u, 2u};

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(ext_src->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &reader, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(state.called);
    EXPECT_EQ(state.write_rv, LHAL_IF_V2_BUSY);
    EXPECT_EQ(state.transform_rv, LHAL_IF_V2_BUSY);

    // BUSY was not latched: subsequent draws, transform, flush, and endAccess succeed.
    EXPECT_EQ(h.writeRect(2u, 0u, view), LHAL_IF_V2_OK);
    EXPECT_EQ(h.extTransform()->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_OK);
    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, RawCDisplayOpsAccessCallsWorkAndValidateTokenAndConsumed)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    const lhal_if_v2_display_handle_t raw = panel.display.handle().raw;
    ASSERT_NE(raw.ops, nullptr);
    ASSERT_NE(raw.ops->begin_access, nullptr);
    ASSERT_NE(raw.ops->end_access, nullptr);

    // Invalid tokens return CLOSED and set *out_consumed = 0.
    uint8_t consumed = 1u;
    EXPECT_EQ(raw.ops->begin_access(raw.ctx, 0u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(raw.ops->end_access(raw.ctx, raw.token + 1u, &consumed), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(consumed, 0u);

    // Excess end_access returns INVALID_STATE with *out_consumed = 0.
    consumed = 1u;
    EXPECT_EQ(raw.ops->end_access(raw.ctx, raw.token, &consumed), LHAL_IF_V2_INVALID_STATE);
    EXPECT_EQ(consumed, 0u);

    // Nested begin/end via raw C ops (both non-NULL and NULL out_consumed).
    ASSERT_EQ(raw.ops->begin_access(raw.ctx, raw.token), LHAL_IF_V2_OK);
    ASSERT_EQ(raw.ops->begin_access(raw.ctx, raw.token), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    consumed = 0u;
    EXPECT_EQ(raw.ops->end_access(raw.ctx, raw.token, &consumed), LHAL_IF_V2_OK);
    EXPECT_EQ(consumed, 1u);
    EXPECT_EQ(panel.bus->open_accesses, 1u);

    EXPECT_EQ(raw.ops->end_access(raw.ctx, raw.token, nullptr), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, ExtWriteRectFromReaderErrorAndShortReadStickInScope)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();
    const auto* ext_src =
        static_cast<const lhal_if_v2_display_ext_source_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
    ASSERT_NE(ext_src, nullptr);
    const lhal_if_v2_image_rect_t rect{0u, 0u, 2u, 2u};
    const std::array<uint8_t, 8> px{1, 2, 3, 4, 5, 6, 7, 8};
    const lhal_if::v2::ImageConstView view{px.data(), kRgb565(), 2u, 2u};

    // Case 1: reader error sticks as the exact status returned by the draw.
    const lhal_if_v2_display_pixel_reader_t err_reader{
        nullptr,
        [](void*, void*, size_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_TIMEOUT_ERROR; },
    };
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(ext_src->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &err_reader, 0u),
              LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_TIMEOUT_ERROR);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Case 2: short read (BUFFER_UNDERFLOW) sticks identically.
    const lhal_if_v2_display_pixel_reader_t short_reader{
        nullptr,
        [](void*, void*, size_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_BUFFER_UNDERFLOW; },
    };
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(ext_src->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &short_reader, 0u),
              LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_BUFFER_UNDERFLOW);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Case 3: reader returning BUSY is NOT latched as sticky (even though peek
    // converts it to IO_ERROR for the bus transfer); subsequent draws, flush,
    // and endAccess succeed cleanly.
    const lhal_if_v2_display_pixel_reader_t busy_reader{
        nullptr,
        [](void*, void*, size_t) -> lhal_if_v2_status_t { return LHAL_IF_V2_BUSY; },
    };
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(ext_src->write_rect_from(h.raw.ctx, h.raw.token, &rect, kRgb565(), &busy_reader, 0u), LHAL_IF_V2_BUSY);
    EXPECT_EQ(h.writeRect(0u, 0u, view), LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_OK);
    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, EndAccessClosingWithBusyStillConsumesAndGuardDoesNotCloseNextScope)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    // Case 1: manual endAccess() where the backend closed the Access yet returned BUSY.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    const size_t acc_before              = panel.bus->accesses;
    panel.bus->fail_end_access_busy_once = true;
    bool consumed                        = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_BUSY);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Next beginAccess() actually acquires a fresh Access on the bus.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, acc_before + 1u);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Case 2: DisplayAccessGuard observing a closing BUSY releases ownership so
    // destroying the old guard does not close a subsequently opened scope.
    {
        lhal_if::v2::DisplayAccessGuard guard_a{h};
        ASSERT_TRUE(guard_a.ok());
        const size_t acc_a                   = panel.bus->accesses;
        panel.bus->fail_end_access_busy_once = true;
        EXPECT_EQ(guard_a.finish(), LHAL_IF_V2_BUSY);
        EXPECT_EQ(panel.bus->open_accesses, 0u);

        ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
        EXPECT_EQ(panel.bus->accesses, acc_a + 1u);
        EXPECT_EQ(panel.bus->open_accesses, 1u);
    }
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, FailedFillRectInScopeReclaimsStagingAllocationOnEndAccess)
{
    auto& alloc            = v2::memory::defaultAllocator();
    const size_t base_used = alloc.usedBlocks();
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u, &alloc};
    auto h = panel.display.handle();

    const lhal_if_v2_image_rect_t rect{0u, 0u, 8u, 4u};
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    // Fail the pixel chunk inside fillRect so drainInScope reports Aborted.
    panel.bus->fail_chunk = panel.bus->chunks + 2u;
    EXPECT_EQ(h.fillRect(rect, 0x1234u), LHAL_IF_V2_IO_ERROR);
    panel.bus->fail_chunk = SIZE_MAX;

    // Outermost endAccess() succeeds on the bus and frees the deferred staging block.
    bool consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_IO_ERROR);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
    EXPECT_EQ(alloc.usedBlocks(), base_used);
}

TEST(PortableSpiDisplayAccess, OutermostBeginAccessFailureLeavesDepthZeroAndRecovers)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u};
    auto h = panel.display.handle();

    panel.bus->fail_begin_access = true;
    EXPECT_EQ(h.beginAccess(), LHAL_IF_V2_IO_ERROR);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    bool consumed = true;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(consumed);

    panel.bus->fail_begin_access = false;
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    consumed = false;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, EndWhileScopeOpenClosesAccessOnceAndReclaimsDeferredStage)
{
    auto& alloc            = v2::memory::defaultAllocator();
    const size_t base_used = alloc.usedBlocks();
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u, &alloc};
    auto h = panel.display.handle();

    const lhal_if_v2_image_rect_t rect{0u, 0u, 8u, 4u};
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 1u);
    panel.bus->fail_chunk = panel.bus->chunks + 2u;
    EXPECT_EQ(h.fillRect(rect, 0x1234u), LHAL_IF_V2_IO_ERROR);
    panel.bus->fail_chunk = SIZE_MAX;

    // Calling end() while the scope is still open closes the bus Access cleanly
    // once and leaves no leaked staging allocations.
    panel.display.end();
    EXPECT_EQ(panel.bus->open_accesses, 0u);
    EXPECT_EQ(alloc.usedBlocks(), base_used);

    // Old handle token is now invalidated.
    bool consumed = true;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_CLOSED);
    EXPECT_FALSE(consumed);
}

TEST(PortableSpiDisplayAccess, EndWithNestedScopeResetsTheCountForTheNextSession)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
    auto h = panel.display.handle();
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.display.end();
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    auto cfg      = SpiPanelConfig::withDcPin(54, 8u, 4u).setPinCs(55).setNativeFormat(kRgb565());
    cfg.init_cmds = kNoInit;
    ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
    h = panel.display.handle();
    // No level survives from the previous session.
    bool consumed = true;
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_INVALID_STATE);
    EXPECT_FALSE(consumed);
    const size_t accesses = panel.bus->accesses;
    EXPECT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->accesses, accesses + 1u);
    EXPECT_EQ(h.endAccess(&consumed), LHAL_IF_V2_OK);
    EXPECT_TRUE(consumed);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayAccess, FlagAsyncWriteRectAdvertisesCapAndFlushesInScope)
{
    ChunkPanel panel{8u, 4u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
    auto h = panel.display.handle();

    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_NE(info.caps & LHAL_IF_V2_DISPLAY_CAP_ASYNC_WRITE, 0u);

    auto px0 = patternBytes(8u * 2u * 2u);
    auto px1 = patternBytes(8u * 2u * 2u);
    lhal_if::v2::ImageConstView v0{px0.data(), kRgb565(), 8u, 2u};
    lhal_if::v2::ImageConstView v1{px1.data(), kRgb565(), 8u, 2u};

    // Outside Access scope: accepted and completed synchronously.
    EXPECT_EQ(h.writeRect(0u, 0u, v0, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);

    // Inside Access scope: back-to-back async writes + flush + endAccess.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(h.writeRect(0u, 0u, v0, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(h.writeRect(0u, 2u, v1, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.bus->open_accesses, 0u);
}

TEST(PortableSpiDisplayWindowCache, DefaultDisabledAlwaysEmitsCasetAndRaset)
{
    ChunkPanel panel{16u, 8u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
    auto h  = panel.display.handle();
    auto px = patternBytes(8u * 4u * 2u);
    lhal_if::v2::ImageConstView v{px.data(), kRgb565(), 8u, 4u};

    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(2u, 1u, v), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(2u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C, 0x2A, 0x2B, 0x2C}));
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
}

TEST(PortableSpiDisplayWindowCache, PerAxisOmitsMatchingAxesOnlyInsideAccessWithOffset)
{
    auto run_scenario = [](v2::display::WindowCache mode, std::vector<uint8_t>& out_cmds,
                           std::vector<uint8_t>& out_gram, bool outside_access_cmds) {
        ChunkPanel panel{16u, 12u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
        auto cfg                 = SpiPanelConfig::withDcPin(54, 12u, 8u).setPinCs(55).setNativeFormat(kRgb565());
        cfg.init_cmds            = kNoInit;
        cfg.temp_alloc_max_bytes = 4096u;
        cfg.offset_x             = 2u;
        cfg.offset_y             = 3u;
        cfg.window_cache         = mode;
        ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
        auto h = panel.display.handle();

        auto px1 = patternBytes(4u * 2u * 2u);
        auto px2 = patternBytes(4u * 2u * 2u);
        for (auto& b : px2) b = static_cast<uint8_t>(b ^ 0x5Au);
        lhal_if::v2::ImageConstView v1{px1.data(), kRgb565(), 4u, 2u};
        lhal_if::v2::ImageConstView v2{px2.data(), kRgb565(), 4u, 2u};

        if (outside_access_cmds) {
            panel.lcd.commands.clear();
            ASSERT_EQ(h.writeRect(1u, 1u, v1), LHAL_IF_V2_OK);
            ASSERT_EQ(h.writeRect(1u, 1u, v2), LHAL_IF_V2_OK);
            out_cmds = panel.lcd.commands;
            out_gram = panel.lcd.gram;
            return;
        }

        ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
        panel.lcd.commands.clear();
        // 1. Initial window: CASET + RASET + RAMWR
        ASSERT_EQ(h.writeRect(1u, 1u, v1), LHAL_IF_V2_OK);
        // 2. Identical rect: RAMWR only
        ASSERT_EQ(h.writeRect(1u, 1u, v2), LHAL_IF_V2_OK);
        // 3. Same X, changed Y: RASET + RAMWR
        ASSERT_EQ(h.writeRect(1u, 4u, v1), LHAL_IF_V2_OK);
        // 4. Changed X, same Y: CASET + RAMWR
        ASSERT_EQ(h.writeRect(5u, 4u, v2), LHAL_IF_V2_OK);
        // 5. Both changed: CASET + RASET + RAMWR
        ASSERT_EQ(h.writeRect(0u, 0u, v1), LHAL_IF_V2_OK);
        EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);

        out_cmds = panel.lcd.commands;
        out_gram = panel.lcd.gram;
    };

    std::vector<uint8_t> dis_cmds, dis_gram, per_cmds, per_gram, out_cmds, out_gram;
    run_scenario(v2::display::WindowCache::Disabled, dis_cmds, dis_gram, false);
    run_scenario(v2::display::WindowCache::PerAxis, per_cmds, per_gram, false);
    run_scenario(v2::display::WindowCache::PerAxis, out_cmds, out_gram, true);

    EXPECT_EQ(per_cmds, (std::vector<uint8_t>{
                            0x2A,
                            0x2B,
                            0x2C,
                            0x2C,
                            0x2B,
                            0x2C,
                            0x2A,
                            0x2C,
                            0x2A,
                            0x2B,
                            0x2C,
                        }));
    EXPECT_EQ(per_gram, dis_gram);
    EXPECT_EQ(out_cmds, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C, 0x2A, 0x2B, 0x2C}));
}

TEST(PortableSpiDisplayWindowCache, InvalidatesOnAccessBoundaryControlCommandsAndRestart)
{
    ChunkPanel panel{16u, 8u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
    auto cfg      = SpiPanelConfig::withDcPin(54, 16u, 8u).setPinCs(55).setNativeFormat(kRgb565());
    cfg.init_cmds = kNoInit;
    cfg.setWindowCache(v2::display::WindowCache::PerAxis);
    ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
    auto h = panel.display.handle();

    auto px = patternBytes(4u * 2u * 2u);
    lhal_if::v2::ImageConstView v{px.data(), kRgb565(), 4u, 2u};
    const auto* tr =
        static_cast<const lhal_if_v2_display_ext_transform_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_TRANSFORM));
    const auto* pwr = static_cast<const lhal_if_v2_display_ext_power_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_POWER));
    ASSERT_NE(tr, nullptr);
    ASSERT_NE(pwr, nullptr);

    // Nested Access keeps cache across inner close, invalidates across outer close.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    ASSERT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C, 0x2C}));

    // setTransform (success) invalidates cache.
    panel.lcd.commands.clear();
    ASSERT_EQ(tr->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x36, 0x2A, 0x2B, 0x2C}));

    // setTransform (failure via BUSY) also invalidates before sending.
    panel.bus->fail_command = 0x36u;
    panel.bus->fail_cmd_err = v2::error::error_t::BUSY;
    panel.lcd.commands.clear();
    EXPECT_EQ(tr->set_transform(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_BUSY);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x36, 0x2A, 0x2B, 0x2C}));

    // setSleep invalidates cache.
    panel.lcd.commands.clear();
    ASSERT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x10, 0x2A, 0x2B, 0x2C}));

    // setPower invalidates cache.
    panel.lcd.commands.clear();
    ASSERT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x29, 0x2A, 0x2B, 0x2C}));

    // Outer endAccess -> beginAccess invalidates cache.
    ASSERT_EQ(h.endAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C}));

    // end() -> begin() invalidates cache.
    panel.display.end();
    ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
    h = panel.display.handle();
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C}));
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
}

TEST(PortableSpiDisplayWindowCache, FailureAfterPartialAxisSendForcesFullResend)
{
    ChunkPanel panel{16u, 8u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
    auto cfg      = SpiPanelConfig::withDcPin(54, 16u, 8u).setPinCs(55).setNativeFormat(kRgb565());
    cfg.init_cmds = kNoInit;
    cfg.setWindowCache(v2::display::WindowCache::PerAxis);
    ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
    auto h  = panel.display.handle();
    auto px = patternBytes(4u * 2u * 2u);
    lhal_if::v2::ImageConstView v{px.data(), kRgb565(), 4u, 2u};

    // Non-sticky BUSY on RASET after CASET succeeded must still re-send both axes.
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    ASSERT_EQ(h.writeRect(1u, 1u, v), LHAL_IF_V2_OK);
    panel.bus->fail_command = 0x2Bu;
    panel.bus->fail_cmd_err = v2::error::error_t::BUSY;
    panel.lcd.commands.clear();
    EXPECT_EQ(h.writeRect(3u, 2u, v), LHAL_IF_V2_BUSY);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B}));

    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(3u, 2u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C}));

    // Sticky IO_ERROR on RASET: after recovery, next Access re-sends both axes.
    panel.bus->fail_command = 0x2Bu;
    panel.bus->fail_cmd_err = v2::error::error_t::IO_ERROR;
    EXPECT_EQ(h.writeRect(5u, 4u, v), LHAL_IF_V2_IO_ERROR);
    ASSERT_EQ(h.endAccess(), LHAL_IF_V2_IO_ERROR);
    ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
    panel.lcd.commands.clear();
    ASSERT_EQ(h.writeRect(5u, 4u, v), LHAL_IF_V2_OK);
    EXPECT_EQ(panel.lcd.commands, (std::vector<uint8_t>{0x2A, 0x2B, 0x2C}));
    EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
}

TEST(PortableSpiDisplayWindowCache, MixedDrawingPathsMatchDisabledGram)
{
    auto run_mixed = [](v2::display::WindowCache mode, std::vector<uint8_t>& out_gram) {
        ChunkPanel panel{16u, 8u, kRgb565(), 4096u, &v2::memory::defaultAllocator()};
        auto cfg                 = SpiPanelConfig::withDcPin(54, 16u, 8u).setPinCs(55).setNativeFormat(kRgb565());
        cfg.init_cmds            = kNoInit;
        cfg.temp_alloc_max_bytes = 4096u;
        cfg.setWindowCache(mode);
        ASSERT_EQ(panel.display.begin(panel.token, cfg), LHAL_IF_V2_OK);
        auto h = panel.display.handle();

        auto full_px = patternBytes(16u * 4u * 2u);
        lhal_if::v2::ImageConstView tight{full_px.data(), kRgb565(), 8u, 4u};
        lhal_if::v2::ImageConstView strided{full_px.data(), kRgb565(), 6u, 3u, 16u * 2, 2u, 1u};

        ASSERT_EQ(h.beginAccess(), LHAL_IF_V2_OK);
        ASSERT_EQ(h.writeRect(0u, 0u, tight, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
        const lhal_if_v2_image_rect_t r_same{0u, 0u, 8u, 4u};
        ASSERT_EQ(h.fillRect(r_same, 0x1234u), LHAL_IF_V2_OK);
        ASSERT_EQ(h.writeRect(4u, 2u, strided), LHAL_IF_V2_OK);

        // Source extension on the same rect.
        const auto* ext =
            static_cast<const lhal_if_v2_display_ext_source_t*>(h.queryExt(LHAL_IF_V2_DISPLAY_EXT_SOURCE));
        ASSERT_NE(ext, nullptr);
        PatternReader reader;
        const auto raw = reader.raw();
        const lhal_if_v2_image_rect_t r_src{4u, 2u, 6u, 3u};
        ASSERT_EQ(ext->write_rect_from(h.raw.ctx, h.raw.token, &r_src, kRgb565(), &raw, 0u), LHAL_IF_V2_OK);

        // BlockFIFO writeRect on the same rect.
        v2::data::BlockFIFO fifo{2u, 64u, 500u};
        ASSERT_TRUE(fifo.valid());
        auto fifo_px = patternBytes(6u * 3u * 2u);
        ASSERT_TRUE(fifo.beginStream(fifo_px.size()).has_value());
        auto slot = fifo.borrow();
        ASSERT_TRUE(slot.has_value() && static_cast<bool>(*slot));
        std::memcpy(slot->data(), fifo_px.data(), fifo_px.size());
        ASSERT_TRUE(slot->commit().has_value());
        ASSERT_EQ(panel.display.writeRect(4u, 2u, 6u, 3u, kRgb565(), fifo.reader()), LHAL_IF_V2_OK);

        EXPECT_EQ(h.endAccess(), LHAL_IF_V2_OK);
        out_gram = panel.lcd.gram;
    };

    std::vector<uint8_t> dis_gram, per_gram;
    run_mixed(v2::display::WindowCache::Disabled, dis_gram);
    run_mixed(v2::display::WindowCache::PerAxis, per_gram);
    EXPECT_EQ(per_gram, dis_gram);
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
