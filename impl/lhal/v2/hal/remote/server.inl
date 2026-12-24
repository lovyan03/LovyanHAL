// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_INL_
#define LHAL_REMOTE_SERVER_INL_

#include "lhal/v2/hal/remote/server.hpp"
#include "lhal/v2/hal/remote/bus_capabilities_wire.hpp"

#include "lhal/v2/hal/bytecode/bytecode_internal.hpp"
#include "lhal/v2/hal/diag.hpp"

#include <string.h>

namespace lhal::v2::remote {

using remote_error_t = lhal::v2::error::error_t;

namespace detail {

using bus::wire::getU32;
using bus::wire::putU32;

}  // namespace detail

// ---- Server -----------------------------------------------------------------

void Server::checkScratch()
{
    LHAL_ASSERT(_scratch.data != nullptr && _scratch.size >= kMaxScriptSize,
                "Server: response_scratch must hold at least kMaxScriptSize (%u) bytes",
                static_cast<unsigned>(kMaxScriptSize));
    if (_scratch.data == nullptr || _scratch.size < kMaxScriptSize) {
        _scratch = data::DataSpan{};
    }
}

void Server::initRunnerHooks()
{
    static_assert(detail::kBusCapabilitiesWireMaxKnownRecordSize <=
                  bytecode::BytecodeRunner::kMaxBusCapabilitiesRecordSize);
    _runner.setIntervalCap(accessWaitLimit());
    _runner.setStreamTransferHandler(&streamTransferThunk, this);
    _runner.setBusCapabilitiesEncoder(
        [](void*, const bus::BusCapabilities& caps, data::DataSpan out, std::optional<bus::WaitFor> stall)
            -> result_t<size_t> { return detail::encodeBusCapabilitiesWire(caps, out, stall); },
        nullptr);
    _runner.setCapabilityRxCeiling(_config.max_transfer_rx < kMaxTransferRx ? _config.max_transfer_rx
                                                                            : static_cast<uint32_t>(kMaxTransferRx));
}

void Server::beginFrameRequest(uint8_t seq, data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
{
    _current_seq            = seq;
    _current_enc            = &enc;
    _current_dec            = &dec;
    _in_frame_request       = true;
    _defer_current_response = false;
}

void Server::endFrameRequest()
{
    _current_enc            = nullptr;
    _current_dec            = nullptr;
    _in_frame_request       = false;
    _defer_current_response = false;
}

result_t<void> Server::recordCapability(types::bus_kind_t kind, uint8_t bus_id)
{
    // Idempotent: re-registering the same (kind, bus_id) pair is a no-op success
    // so that Server::register* can be called multiple times without exhausting
    // kMaxEntries (e.g. on reconnect).
    for (size_t i = 0; i < _cap_count; ++i) {
        if (_caps[i].kind == kind && _caps[i].bus_id == bus_id) {
            auto capabilities = _runner.busCapabilities(kind, bus_id);
            if (!capabilities.has_value()) {
                return lhal::v2::make_unexpected(capabilities.error());
            }
            _caps[i].capabilities = capabilities.value();
            return {};
        }
    }
    if (_cap_count >= Capabilities::kMaxEntries) {
        return lhal::v2::make_unexpected(remote_error_t::OUT_OF_RESOURCE);
    }
    auto capabilities = _runner.busCapabilities(kind, bus_id);
    if (!capabilities.has_value()) {
        return lhal::v2::make_unexpected(capabilities.error());
    }
    _caps[_cap_count].kind         = kind;
    _caps[_cap_count].bus_id       = bus_id;
    _caps[_cap_count].capabilities = capabilities.value();
    ++_cap_count;
    return {};
}

void Server::removeCapability(types::bus_kind_t kind, uint8_t bus_id)
{
    for (size_t i = 0; i < _cap_count; ++i) {
        if (_caps[i].kind == kind && _caps[i].bus_id == bus_id) {
            _caps[i] = _caps[--_cap_count];
            break;
        }
    }
}

void Server::setBusCreateHandler(bus_create_app_fn_t fn, void* ctx)
{
    _bus_create_app_fn  = fn;
    _bus_create_app_ctx = ctx;
    _runner.setBusCreateHandler(&busCreateThunk, this);
    _runner.setGpioAllowlistHandler(&gpioAllowlistThunk, this);
}

result_t<void> Server::busCreateThunk(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                      data::ConstDataSpan pin_config)
{
    return static_cast<Server*>(ctx)->handleBusCreate(create, kind, bus_id, pin_config);
}

result_t<void> Server::handleBusCreate(bool create, types::bus_kind_t kind, uint8_t bus_id,
                                       data::ConstDataSpan pin_config)
{
    if (!create) {
        for (size_t i = 0; i < kMaxPendingStreams; ++i) {
            if (_pending_streams[i].active && kind == _pending_streams[i].kind &&
                bus_id == _pending_streams[i].bus_id) {
                return lhal::v2::make_unexpected(remote_error_t::BUSY);
            }
        }
    }
    if (_bus_create_app_fn == nullptr) {
        return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);
    }
    auto r = _bus_create_app_fn(_bus_create_app_ctx, create, kind, bus_id, pin_config);
    if (!r.has_value()) {
        return r;
    }
    if (create) {
        auto recorded = recordCapability(kind, bus_id);
        if (!recorded.has_value()) {
            // The application-side create already committed. Compensate it
            // before reporting the capability-registration failure so a
            // failed request cannot retain a hidden binding or pool slot.
            auto released = _bus_create_app_fn(_bus_create_app_ctx, false, kind, bus_id, data::ConstDataSpan{});
            if (!released.has_value()) {
                return released;
            }
            return recorded;
        }
        return {};
    }
    removeCapability(kind, bus_id);
    return {};
}

result_t<void> Server::gpioAllowlistThunk(void* ctx, const types::gpio_number_t* pins, size_t count)
{
    return static_cast<Server*>(ctx)->handleGpioAllowlist(pins, count);
}

// The generic runner exposes this optional opcode, but the standard Server
// cannot own an application-specific physical GPIO provider. Applications
// must configure GPIOGroup directly; the standard handler rejects allowlist
// construction until an ownership-safe provider API exists.
result_t<void> Server::handleGpioAllowlist(const types::gpio_number_t* pins, size_t count)
{
    (void)pins;
    (void)count;
    return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);
}

result_t<void> Server::streamTransferThunk(void* ctx, const bytecode::BytecodeRunner::StreamTransferDesc& desc)
{
    return static_cast<Server*>(ctx)->handleStreamTransfer(desc);
}

uint32_t Server::i2cBufferedTxLimit(uint8_t bus_id) const
{
    uint32_t limit = _config.max_i2c_stream_tx;
    if (auto caps = _runner.busCapabilities(types::bus_kind_t::I2C, bus_id); caps.has_value()) {
        if (auto max_tx = caps->limit(bus::BusLimit::MaxAtomicTxBytes); max_tx.has_value() && *max_tx < limit) {
            limit = *max_tx;
        }
    }
    return limit;
}

void Server::releasePendingBuffer(PendingStreamTransfer& stream)
{
    if (stream.buffered_tx != nullptr) {
        _allocator->deallocate(stream.buffered_tx);
        stream.buffered_tx      = nullptr;
        stream.buffered_tx_size = 0;
    }
}

result_t<void> Server::handleStreamTransfer(const bytecode::BytecodeRunner::StreamTransferDesc& desc)
{
    if (!_runner.hasBinding(desc.kind, desc.bus_id)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!_in_frame_request || _current_enc == nullptr || _current_dec == nullptr) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto interval = _runner.pendingInterval(desc.kind, desc.bus_id);
    if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
    const bool admission_wait_immediate = !interval->forever() && interval->microseconds() == 0;
    if (desc.meta.size > sizeof(_pending_streams[0].meta)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }

    if (desc.tx_len == 0 && desc.rx_len == 0) {
        size_t actual_tx = 0;
        size_t actual_rx = 0;
        return _runner.streamTransferChunk(desc.kind, desc.bus_id, desc.meta, data::ConstDataSpan{}, data::DataSpan{},
                                           actual_tx, actual_rx);
    }

    size_t free_slot = kMaxPendingStreams;
    for (size_t i = 0; i < kMaxPendingStreams; ++i) {
        const auto& s = _pending_streams[i];
        if (!s.active) {
            if (free_slot == kMaxPendingStreams) {
                free_slot = i;
            }
            continue;
        }
        if (s.stream_id == desc.stream_id) {
            return lhal::v2::make_unexpected(remote_error_t::BUSY);
        }
        if (s.kind == desc.kind && _runner.sharesPhysicalBus(s.kind, s.bus_id, desc.bus_id)) {
            return lhal::v2::make_unexpected(remote_error_t::BUSY);
        }
    }
    if (free_slot == kMaxPendingStreams) {
        return lhal::v2::make_unexpected(remote_error_t::BUSY);
    }
    const bool spi_tx = desc.kind == types::bus_kind_t::SPI;
    const bool i2c_tx = desc.kind == types::bus_kind_t::I2C;
    if ((spi_tx || i2c_tx) && (desc.tx_len == 0 || desc.rx_len != 0)) {
        return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);
    }
    if ((spi_tx || i2c_tx) && _current_dec->source(desc.stream_id) != nullptr) {
        return lhal::v2::make_unexpected(remote_error_t::BUSY);
    }
    data::Source* rx_src = nullptr;
    if (desc.tx_len > 0) {
        rx_src = _current_dec->createBlockStream(desc.stream_id);
        if (rx_src == nullptr) {
            return lhal::v2::make_unexpected(remote_error_t::OUT_OF_RESOURCE);
        }
    }

    auto& stream         = _pending_streams[free_slot];
    stream               = PendingStreamTransfer{};
    stream.active        = true;
    stream.seq           = _current_seq;
    stream.script_offset = _runner.lastOffset();
    stream.kind          = desc.kind;
    stream.bus_id        = desc.bus_id;
    stream.stream_id     = desc.stream_id;
    stream.tx_len        = desc.tx_len;
    stream.rx_len        = desc.rx_len;
    stream.rx_src        = rx_src;
    stream.dec           = desc.tx_len > 0 ? _current_dec : nullptr;
    if (desc.kind == types::bus_kind_t::I2S && desc.tx_len != 0) {
        auto timeout = _runner.i2sWriteTimeout(desc.bus_id);
        if (!timeout.has_value()) {
            abortPendingStreamSlot(stream);
            return lhal::v2::make_unexpected(timeout.error());
        }
        stream.i2s_write_timeout = *timeout;
    }
    if (spi_tx) {
        stream.mode = PendingStreamTransfer::Mode::SpiStream;
        // This ID was unused, so createBlockStream made a BlockSource.
        // Its temporary EOF must not finish the SPI transfer mid-request.
        stream.receive_source.emplace(*static_cast<data::BlockSource*>(rx_src), desc.tx_len);
        auto started =
            _runner.startSpiStream(desc.bus_id, desc.meta, *stream.receive_source, desc.tx_len, stream.owns_access);
        if (!started.has_value()) {
            abortPendingStreamSlot(stream);
            return lhal::v2::make_unexpected(started.error());
        }
        stream.spi_accessor = *started;
    } else if (i2c_tx) {
        auto* i2c_acc = _runner.i2cStreamAccessor(desc.bus_id);
        if (i2c_acc == nullptr) {
            abortPendingStreamSlot(stream);
            return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);
        }
        auto support = i2c::detail::StreamTx::requireSupport(*i2c_acc);
        if (support.has_value()) {
            stream.mode = PendingStreamTransfer::Mode::I2cStream;
            stream.receive_source.emplace(*static_cast<data::BlockSource*>(rx_src), desc.tx_len);
            auto started =
                _runner.startI2cStream(desc.bus_id, desc.meta, *stream.receive_source, desc.tx_len, stream.owns_access);
            if (!started.has_value()) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(started.error());
            }
            stream.i2c_accessor = *started;
        } else if (support.error() != remote_error_t::UNSUPPORTED) {
            abortPendingStreamSlot(stream);
            return lhal::v2::make_unexpected(support.error());
        } else {
            if (!i2c_acc->getConfig().configured()) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
            }
            if (desc.meta.size == 0 || desc.meta.data == nullptr) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(remote_error_t::PROTOCOL_ERROR);
            }
            const uint8_t prefix_len = desc.meta.data[0];
            if (prefix_len > i2c::TransferDesc::PREFIX_CAPACITY ||
                desc.meta.size != static_cast<size_t>(1u) + prefix_len) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(remote_error_t::PROTOCOL_ERROR);
            }
            if (static_cast<uint64_t>(prefix_len) + desc.tx_len > i2cBufferedTxLimit(desc.bus_id)) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);
            }
            // Allocate from Persistent so the staging buffer does not compete
            // with BlockSource's temp pool for incoming Data frames.
            auto* buf = static_cast<uint8_t*>(_allocator->allocate(desc.tx_len, memory::usage_t::Persistent));
            if (buf == nullptr) {
                abortPendingStreamSlot(stream);
                return lhal::v2::make_unexpected(remote_error_t::OUT_OF_RESOURCE);
            }
            stream.mode                     = PendingStreamTransfer::Mode::I2cBuffered;
            stream.buffered_tx              = buf;
            stream.buffered_tx_size         = desc.tx_len;
            stream.has_admission_receipt    = _runner.hasPendingInterval(desc.kind, desc.bus_id);
            stream.admission_wait_immediate = admission_wait_immediate;
            stream.admission_runtime.begin(service::sharedNowUs(), *interval, stream.admission_runtime.mode);
            stream.meta_size = desc.meta.size;
            ::memcpy(stream.meta, desc.meta.data, desc.meta.size);
        }
    } else {
        stream.has_admission_receipt    = _runner.hasPendingInterval(desc.kind, desc.bus_id);
        stream.admission_wait_immediate = admission_wait_immediate;
        stream.admission_runtime.begin(service::sharedNowUs(), *interval, stream.admission_runtime.mode);
        if (desc.meta.size != 0) {
            stream.meta_size = desc.meta.size;
            ::memcpy(stream.meta, desc.meta.data, desc.meta.size);
        }
    }
    _last_deferred_slot     = free_slot;
    _defer_current_response = true;
    return {};
}

result_t<void> Server::writeDeferredResponse(data::MuxFrameEncoder& enc, const PendingStreamTransfer& stream)
{
    if ((stream.seq & 0x80) != 0) {
        return {};
    }
    uint8_t resp_buf[frame::kMaxPayload];
    data::MemorySink resp_sink{resp_buf, sizeof(resp_buf)};
    ResponseEncoder resp;
    uint8_t totals[8];
    detail::putU32(totals, static_cast<uint32_t>(stream.tx_consumed));
    detail::putU32(totals + 4, static_cast<uint32_t>(stream.rx_produced));
    auto r = resp.addStore(kDefaultStoreId, {totals, sizeof(totals)});
    if (r.has_value()) {
        r = resp.encode(resp_sink, stream.status, stream.script_offset, &stream.outcome);
    }
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    if (auto queued = enc.writeFrame(frame::Kind::Response, stream.seq, {resp_buf, resp_sink.written()});
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    return {};
}

void Server::cancelPendingSpiInput(PendingStreamTransfer& stream)
{
    // Stop new submissions, then drop the queued bytes. Bytes already lent
    // to DMA stay allocated until the backend reaps or detaches them, so the
    // Source and the mux queue must outlive the join below.
    stream.receive_source->close(false);
    stream.dec->discardBlockStream(stream.stream_id);
}

void Server::finishPendingSpi(PendingStreamTransfer& stream, remote_error_t status, remote_error_t drain_error)
{
    if (error::isError(status) || error::isError(drain_error)) {
        cancelPendingSpiInput(stream);
    } else {
        stream.receive_source->close();
    }
    auto transfer       = stream.spi_accessor->getLastTransferStatus();
    const bool complete = transfer.has_value() && transfer->completion == bus::CompletionLevel::Complete;
    auto ended          = bus::EndResult::notRun();
    // Join with the Source and mux queue still alive. endAccess releases CS
    // after the backend has reclaimed its queued DMA descriptors. Successful
    // streams can leave a peer-owned Access open for its next operation.
    if (stream.owns_access || error::isError(status) || error::isError(drain_error) || !complete ||
        transfer->totals.tx != stream.tx_len) {
        ended    = _runner.finishSpiStream(stream.bus_id, *stream.spi_accessor, drain_error);
        transfer = stream.spi_accessor->getLastTransferStatus();
    }
    stream.tx_consumed = 0;
    if (transfer.has_value() && transfer->completion == bus::CompletionLevel::Complete) {
        stream.tx_consumed = transfer->totals.tx;
    }
    if (!error::isError(status)) {
        if (transfer.has_value() && error::isError(transfer->error)) {
            status = transfer->error;
        } else if (error::isError(ended.operation())) {
            status = ended.operation();
        } else if (stream.tx_consumed != stream.tx_len) {
            status = remote_error_t::BUFFER_UNDERFLOW;
        }
    }
    stream.status = status;
    stream.outcome =
        bus::TransferResult<void>::failure(status, ended.ending(), bus::TransferStage::Data, ended.endingError());
    stream.spi_accessor = nullptr;
    // A join that could not reclaim every descriptor failed the transfer,
    // and the backend detached its leases at that point. The Source is no
    // longer referenced either way.
    stream.receive_source.reset();
}

void Server::finishPendingI2c(PendingStreamTransfer& stream, remote_error_t status)
{
    // Close the source without discarding the mux queue yet: software I2C holds
    // a peeked span pointer until its current chunk finishes and STOP completes.
    // The caller destroys the mux stream right after finishI2cStream returns.
    stream.receive_source->close(!error::isError(status));
    auto ended         = _runner.finishI2cStream(*stream.i2c_accessor, stream.owns_access);
    auto transfer      = stream.i2c_accessor->getLastTransferStatus();
    stream.tx_consumed = 0;
    if (transfer.has_value() && transfer->completion == bus::CompletionLevel::Complete) {
        stream.tx_consumed = transfer->totals.tx;
    }
    if (!error::isError(status)) {
        if (transfer.has_value() && error::isError(transfer->error)) {
            status = transfer->error;
        } else if (error::isError(ended.operation())) {
            status = ended.operation();
        } else if (stream.tx_consumed != stream.tx_len) {
            status = remote_error_t::BUFFER_UNDERFLOW;
        }
    }
    const auto stage    = transfer.has_value() ? transfer->stage : bus::TransferStage::Data;
    stream.status       = status;
    stream.outcome      = bus::TransferResult<void>::failure(status, ended.ending(), stage, ended.endingError());
    stream.i2c_accessor = nullptr;
    stream.receive_source.reset();
}

result_t<void> Server::completePendingStream(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc,
                                             remote_error_t status, remote_error_t drain_error)
{
    if (!stream.active) return {};
    if (stream.spi_accessor != nullptr) {
        finishPendingSpi(stream, status, drain_error);
    } else if (stream.i2c_accessor != nullptr) {
        finishPendingI2c(stream, status);
    } else {
        const bool i2c_buffered_unexecuted =
            stream.mode == PendingStreamTransfer::Mode::I2cBuffered && stream.buffered_tx != nullptr;
        releasePendingBuffer(stream);
        if (i2c_buffered_unexecuted && error::isError(status)) {
            stream.tx_consumed = 0;
            stream.status      = status;
            stream.outcome     = bus::TransferResult<void>::failure(status, bus::EndState::NotRun);
        } else {
            stream.status = status;
            if (error::isError(status) && status != bus::detail::foldTransferError(stream.outcome)) {
                stream.outcome = bus::TransferResult<void>::failure(
                    status, stream.outcome.ending(), stream.outcome.stage(), stream.outcome.endingError());
            }
        }
    }
    if (stream.dec != nullptr) {
        stream.dec->destroyStream(stream.stream_id);
        stream.dec    = nullptr;
        stream.rx_src = nullptr;
    }
    // A UART TX timeout after a confirmed prefix may finish as short success.
    if (status == remote_error_t::OK && stream.tx_consumed != 0 &&
        stream.outcome.operation() == remote_error_t::TIMEOUT_ERROR) {
        stream.outcome = bus::TransferResult<void>::failure(remote_error_t::OK, stream.outcome.ending(),
                                                            stream.outcome.stage(), stream.outcome.endingError());
    }
    stream.response_pending = true;
    return flushPendingStreamResponse(stream, enc);
}

result_t<void> Server::flushPendingStreamResponse(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc)
{
    if ((stream.seq & 0x80) == 0 && !data::detail::hasMuxOutputRoom(enc.output())) return {};
    const uint8_t done_seq = stream.seq;
    auto sent              = writeDeferredResponse(enc, stream);
    if (sent.has_value()) {
        if ((done_seq & 0x80) == 0 && _completed_deferred_count < kMaxPendingStreams) {
            _completed_deferred_seqs[_completed_deferred_count++] = done_seq;
        }
        abortPendingStreamSlot(stream);
    }
    return sent;
}

void Server::abortPendingStreamSlot(PendingStreamTransfer& stream)
{
    if (!stream.active) {
        return;
    }
    if (stream.spi_accessor != nullptr) {
        finishPendingSpi(stream, remote_error_t::CLOSED);
    } else if (stream.i2c_accessor != nullptr) {
        finishPendingI2c(stream, remote_error_t::CLOSED);
    }
    releasePendingBuffer(stream);
    if (stream.dec != nullptr) {
        stream.dec->destroyStream(stream.stream_id);
    }
    stream = PendingStreamTransfer{};
}

void Server::abortPendingStream()
{
    for (size_t i = 0; i < kMaxPendingStreams; ++i) {
        abortPendingStreamSlot(_pending_streams[i]);
    }
    _completed_deferred_count = 0;
    _last_deferred_slot       = kMaxPendingStreams;
    _defer_current_response   = false;
}

Server::~Server()
{
    abortPendingStream();
}

result_t<void> Server::poll(data::MuxFrameEncoder& enc, uint32_t now_ms)
{
    size_t active_count = 0;
    for (size_t i = 0; i < kMaxPendingStreams; ++i) {
        if (_pending_streams[i].active) {
            ++active_count;
        }
    }
    if (active_count == 0) {
        return {};
    }
    const bool multiple_active = active_count > 1;
    const size_t start         = _pending_poll_cursor % kMaxPendingStreams;
    _pending_poll_cursor       = (start + 1u) % kMaxPendingStreams;
    for (size_t offset = 0; offset < kMaxPendingStreams; ++offset) {
        const size_t idx = (start + offset) % kMaxPendingStreams;
        if (!_pending_streams[idx].active) {
            continue;
        }
        auto r = pollPendingStreamSlot(_pending_streams[idx], enc, now_ms, multiple_active);
        if (!r.has_value()) {
            return r;
        }
    }
    return {};
}

result_t<void> Server::pollPendingStreamSlot(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc, uint32_t now_ms,
                                             bool multiple_active)
{
    if (!stream.active) {
        return {};
    }
    if (stream.response_pending) return flushPendingStreamResponse(stream, enc);
    if (!stream.has_progress_time) {
        stream.last_progress_ms  = now_ms;
        stream.has_progress_time = true;
    }
    auto waitForProgress = [&]() -> result_t<void> {
        if (stream.has_i2s_stall_start && !stream.i2s_write_timeout.forever()) return {};
        const uint32_t idle_ms = now_ms - stream.last_progress_ms;
        if (idle_ms <= _pending_stream_timeout_ms) return {};
        LHAL_DIAG("stream timeout bus_id=%u stream_id=%u elapsed_ms=%u limit_ms=%u",
                  static_cast<unsigned>(stream.bus_id), static_cast<unsigned>(stream.stream_id),
                  static_cast<unsigned>(idle_ms), static_cast<unsigned>(_pending_stream_timeout_ms));
        if (stream.spi_accessor != nullptr) {
            cancelPendingSpiInput(stream);
            stream.draining = true;
            stream.status   = remote_error_t::TIMEOUT_ERROR;
            return {};
        }
        if (stream.i2c_accessor != nullptr) {
            // Do not discardBlockStream() here: software I2C may still be
            // clocking out a peeked span. Closing the source makes it emit STOP
            // cleanly, and destroyStream() releases the blocks once drained.
            stream.receive_source->close(false);
            stream.draining = true;
            stream.status   = remote_error_t::TIMEOUT_ERROR;
            return {};
        }
        return completePendingStream(stream, enc, remote_error_t::TIMEOUT_ERROR);
    };
    if (stream.mode == PendingStreamTransfer::Mode::SpiStream) {
        auto drained = spi::detail::DeferredTx::poll(*stream.spi_accessor);
        if (!drained.has_value()) {
            return completePendingStream(stream, enc, stream.status, drained.error());
        }
        if (*drained) {
            return completePendingStream(stream, enc, stream.status);
        }
        if (stream.draining) {
            return {};
        }
        // Bytes queued for DMA count as progress when they are queued, as
        // staged copies do, and again when their descriptor comes back.
        // Completion moves bytes from on loan to consumed and leaves the
        // handed-over total unchanged, so watch both.
        const auto consumed    = stream.receive_source->consumed();
        const auto handed_over = stream.receive_source->handedOver();
        if (consumed > stream.tx_consumed || handed_over > stream.spi_handed_over) {
            stream.last_progress_ms = now_ms;
        }
        stream.tx_consumed     = consumed;
        stream.spi_handed_over = handed_over;
        return waitForProgress();
    }
    if (stream.mode == PendingStreamTransfer::Mode::I2cStream) {
        auto state = i2c::detail::StreamTx::poll(*stream.i2c_accessor);
        if (!state.has_value()) {
            const auto err = error::isError(stream.status) ? stream.status : state.error();
            return completePendingStream(stream, enc, err);
        }
        if (*state == i2c::detail::StreamTxPollState::Drained) {
            return completePendingStream(stream, enc, stream.status);
        }
        if (stream.draining) {
            return {};
        }
        const auto consumed = stream.receive_source->consumed();
        if (*state == i2c::detail::StreamTxPollState::Active || consumed > stream.tx_consumed) {
            stream.last_progress_ms = now_ms;
            stream.tx_consumed      = consumed;
        }
        return waitForProgress();
    }
    if (stream.mode == PendingStreamTransfer::Mode::I2cBuffered) {
        while (stream.tx_consumed < stream.tx_len) {
            if (stream.has_admission_receipt) {
                const auto rem = bus::remainingWait(stream.admission_runtime, service::sharedNowUs());
                if (!rem.forever() && rem.microseconds() == 0 && !stream.admission_wait_immediate) {
                    return completePendingStream(stream, enc, remote_error_t::TIMEOUT_ERROR);
                }
            }
            if (stream.rx_src == nullptr) {
                return completePendingStream(stream, enc, remote_error_t::INVALID_STATE);
            }
            const size_t remaining_tx = static_cast<size_t>(stream.tx_len) - stream.tx_consumed;
            auto p                    = stream.rx_src->peek(remaining_tx);
            if (!p.has_value()) {
                return completePendingStream(stream, enc, p.error());
            }
            if (p.value().size == 0) {
                return waitForProgress();
            }
            const size_t n = p.value().size < remaining_tx ? p.value().size : remaining_tx;
            ::memcpy(stream.buffered_tx + stream.tx_consumed, p.value().data, n);
            auto adv = stream.rx_src->advance(n);
            if (!adv.has_value()) {
                return completePendingStream(stream, enc, adv.error());
            }
            stream.tx_consumed += n;
            stream.last_progress_ms = now_ms;
        }
        const auto admission_wait = bus::remainingWait(stream.admission_runtime, service::sharedNowUs());
        if (!admission_wait.forever() && admission_wait.microseconds() == 0 && !stream.admission_wait_immediate) {
            return completePendingStream(stream, enc, remote_error_t::TIMEOUT_ERROR);
        }
        size_t actual_tx = 0;
        auto r           = _runner.executeI2cBufferedStream(
            stream.bus_id, pendingMeta(stream), data::ConstDataSpan{stream.buffered_tx, stream.tx_len}, admission_wait,
            stream.has_admission_receipt, stream.admission_wait_immediate, actual_tx);
        stream.outcome = _runner.executionOutcome(r.has_value() ? remote_error_t::OK : r.error());
        releasePendingBuffer(stream);
        stream.tx_consumed = actual_tx;
        return completePendingStream(stream, enc, r.has_value() ? remote_error_t::OK : r.error());
    }
    bus::Wait initial_wait = bus::WaitForever{};
    if (stream.tx_consumed == 0 && stream.rx_produced == 0) {
        initial_wait = bus::remainingWait(stream.admission_runtime, service::sharedNowUs());
        if (!initial_wait.forever() && initial_wait.microseconds() == 0 && !stream.admission_wait_immediate) {
            return completePendingStream(stream, enc, remote_error_t::TIMEOUT_ERROR);
        }
    }
    size_t chunks_this_poll = 0;
    while (stream.tx_consumed < stream.tx_len || stream.rx_produced < stream.rx_len) {
        data::ConstDataSpan tx_chunk{};
        const bool need_tx = stream.tx_consumed < stream.tx_len;
        if (need_tx) {
            if (stream.rx_src == nullptr) {
                return completePendingStream(stream, enc, remote_error_t::INVALID_STATE);
            }
            const size_t remaining_tx = static_cast<size_t>(stream.tx_len) - stream.tx_consumed;
            const size_t max_tx       = remaining_tx < frame::kMaxDataPayload ? remaining_tx : frame::kMaxDataPayload;
            auto p                    = stream.rx_src->peek(max_tx);
            if (!p.has_value()) {
                return completePendingStream(stream, enc, p.error());
            }
            if (p.value().size == 0) {
                return waitForProgress();
            }
            tx_chunk = p.value();
        }

        uint8_t rx_buf[frame::kMaxDataPayload];
        const size_t remaining_rx =
            stream.rx_len > stream.rx_produced ? static_cast<size_t>(stream.rx_len) - stream.rx_produced : 0;
        // UART transfer() is ordered write-then-read. Keeping RX empty
        // until all TX bytes have been accepted preserves that contract
        // even though the stream protocol chunks large requests.
        const size_t want_rx = (stream.kind == types::bus_kind_t::UART && need_tx)
                                   ? 0
                                   : (remaining_rx < sizeof(rx_buf) ? remaining_rx : sizeof(rx_buf));
        if (want_rx != 0 && !data::detail::hasMuxOutputRoom(enc.output())) {
            return waitForProgress();
        }
        size_t actual_tx   = 0;
        size_t actual_rx   = 0;
        const bool started = stream.tx_consumed != 0 || stream.rx_produced != 0;
        // After admission, chunk-to-chunk waiting shares the stream's
        // existing progress timeout rather than revisiting the start wait.
        const uint32_t idle_ms = now_ms - stream.last_progress_ms;
        const bus::Wait continuation_wait{
            bus::WaitFor::ms(idle_ms < _pending_stream_timeout_ms ? _pending_stream_timeout_ms - idle_ms : 1)};
        const bus::Wait* chunk_wait = started ? &continuation_wait : &initial_wait;
        const bool i2s_nb_tx        = (multiple_active || stream.has_i2s_stall_start) &&
                               stream.kind == types::bus_kind_t::I2S && need_tx && want_rx == 0;
        result_t<void> r;
        if (stream.kind == types::bus_kind_t::UART && !need_tx && stream.rx_produced != 0) {
            r = _runner.uartReadContinuationChunk(stream.bus_id, data::DataSpan{rx_buf, want_rx}, actual_rx, chunk_wait,
                                                  !started && stream.admission_wait_immediate);
        } else if (i2s_nb_tx) {
            r = _runner.i2sWriteNonBlockingChunk(stream.bus_id, tx_chunk, actual_tx, chunk_wait,
                                                 !started && stream.admission_wait_immediate);
        } else {
            r = _runner.streamTransferChunk(stream.kind, stream.bus_id, pendingMeta(stream), tx_chunk,
                                            data::DataSpan{rx_buf, want_rx}, actual_tx, actual_rx, chunk_wait,
                                            !started && stream.admission_wait_immediate);
        }
        stream.outcome = _runner.executionOutcome(r.has_value() ? remote_error_t::OK : r.error());
        const auto observed_end =
            bus::detail::observedEnd(remote_error_t::OK, stream.outcome.ending(), stream.outcome.endingError());
        const bool ending_failed = !bus::detail::accessEndResult(observed_end).has_value();
        if (i2s_nb_tx && !r.has_value() && r.error() == remote_error_t::TIMEOUT_ERROR) {
            // DMA is full (possibly after accepting a partial chunk): advance
            // any accepted bytes and yield immediately without blocking the
            // shared wire task so other streams (e.g. SPI LCD) and Credit
            // updates keep running at full speed.
            if (actual_tx > tx_chunk.size) {
                return completePendingStream(stream, enc, remote_error_t::IO_ERROR);
            }
            if (actual_tx != 0) {
                auto adv = stream.rx_src->advance(actual_tx);
                if (!adv.has_value()) {
                    return completePendingStream(stream, enc, adv.error());
                }
                stream.tx_consumed += actual_tx;
                stream.last_progress_ms    = now_ms;
                stream.has_i2s_stall_start = false;
            }
            if (ending_failed) return completePendingStream(stream, enc, r.error());
            if (actual_tx == 0 && !stream.i2s_write_timeout.forever()) {
                if (!stream.has_i2s_stall_start) {
                    stream.i2s_stall_start_ms  = now_ms;
                    stream.has_i2s_stall_start = true;
                }
                const uint32_t stalled_ms = now_ms - stream.i2s_stall_start_ms;
                if (stalled_ms >= bus::detail::waitMilliseconds(stream.i2s_write_timeout)) {
                    return completePendingStream(stream, enc, remote_error_t::TIMEOUT_ERROR);
                }
            }
            if (stream.tx_consumed == stream.tx_len && stream.rx_produced == stream.rx_len) break;
            return waitForProgress();
        }
        if (!r.has_value() && r.error() == remote_error_t::TIMEOUT_ERROR && stream.kind == types::bus_kind_t::UART &&
            need_tx && stream.tx_consumed != 0) {
            return completePendingStream(stream, enc, remote_error_t::OK);
        }
        if (actual_tx > tx_chunk.size || actual_rx > want_rx) {
            return completePendingStream(stream, enc, remote_error_t::IO_ERROR);
        }
        if (actual_rx != 0) {
            if (auto queued = enc.writeFrame(frame::Kind::Data, stream.stream_id, {rx_buf, actual_rx});
                !queued.has_value()) {
                return completePendingStream(stream, enc, queued.error());
            }
            stream.rx_produced += actual_rx;
            stream.last_progress_ms = now_ms;
        }
        if (need_tx && actual_tx != 0) {
            auto adv = stream.rx_src->advance(actual_tx);
            if (!adv.has_value()) {
                return completePendingStream(stream, enc, adv.error());
            }
            stream.tx_consumed += actual_tx;
            stream.last_progress_ms    = now_ms;
            stream.has_i2s_stall_start = false;
        }

        // The chunk's accepted counts were accounted above even on an
        // operation error: completing here reports them in the totals
        // instead of silently dropping this chunk's progress.
        if (!r.has_value() && error::isError(stream.outcome.operation())) {
            return completePendingStream(stream, enc, r.error());
        }
        if (!r.has_value()) return completePendingStream(stream, enc, r.error());
        if (ending_failed) {
            // Preserve the accepted counts and return the peer's ending.
            // Starting another chunk could reuse a bus that failed to close.
            return completePendingStream(stream, enc, remote_error_t::OK);
        }

        // A short receive, including zero on I/O timeout, completes RX.
        // Retain the actual count and let any remaining TX finish.
        if (want_rx != 0 && actual_rx < want_rx) {
            stream.rx_len = static_cast<uint32_t>(stream.rx_produced);
        }
        if (stream.tx_consumed == stream.tx_len && stream.rx_produced == stream.rx_len) {
            break;
        }
        // Yield after a bounded batch when multiple streams share the link so
        // concurrent streams interleave fairly without starving realtime sinks.
        // Received data also yields: the caller sends what is queued so far
        // while the next bytes are read, instead of reading a full queue first.
        // A lone stream hands over a larger batch: four frames slowed down
        // TCP, and filling the whole queue leaves a UART wire idle.
        constexpr size_t kSharedBatchChunks = 4;
        constexpr size_t kLoneRxBatchChunks = 6;
        const size_t batch_chunks           = multiple_active ? kSharedBatchChunks : kLoneRxBatchChunks;
        if ((multiple_active || want_rx != 0) && ++chunks_this_poll >= batch_chunks) {
            return {};
        }
        // UART TX stays ordered before RX, even across Data frames.
        if (stream.kind == types::bus_kind_t::UART) {
            if (stream.tx_consumed >= stream.tx_len && stream.rx_produced < stream.rx_len) {
                return {};
            }
        }
        if (actual_tx == 0) {
            if (actual_rx == 0) {
                return waitForProgress();
            }
            if (need_tx) {
                return {};
            }
            continue;
        }
        if (need_tx) {
            if (stream.tx_consumed >= stream.tx_len && stream.rx_produced < stream.rx_len) {
                return {};
            }
        }
    }

    if (stream.tx_consumed >= stream.tx_len && stream.rx_produced >= stream.rx_len) {
        return completePendingStream(stream, enc, stream.status);
    }
    return {};
}

namespace {
struct RunnerRegistrationRollback {
    bytecode::BytecodeRunner* runner = nullptr;
    types::bus_kind_t kind           = types::bus_kind_t::Unknown;
    uint8_t bus_id                   = 0;

    ~RunnerRegistrationRollback()
    {
        if (runner == nullptr) {
            return;
        }
        switch (kind) {
            case types::bus_kind_t::I2C:
                runner->unregisterI2C(bus_id);
                break;
            case types::bus_kind_t::SPI:
                runner->unregisterSPI(bus_id);
                break;
            case types::bus_kind_t::UART:
                runner->unregisterUART(bus_id);
                break;
            case types::bus_kind_t::I2S:
                runner->unregisterI2S(bus_id);
                break;
            case types::bus_kind_t::PDM:
                runner->unregisterPDM(bus_id);
                break;
            default:
                break;
        }
    }
    void dismiss(void)
    {
        runner = nullptr;
    }
};
}  // namespace

result_t<void> Server::registerI2C(uint8_t bus_id, i2c::MasterAccessor& acc)
{
    if (!acc.getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto r = _runner.registerI2C(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::I2C, bus_id};
    auto cap = recordCapability(types::bus_kind_t::I2C, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerSPI(uint8_t bus_id, spi::MasterAccessor& acc)
{
    if (!acc.getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    auto r = _runner.registerSPI(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::SPI, bus_id};
    auto cap = recordCapability(types::bus_kind_t::SPI, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerUART(uint8_t bus_id, uart::Accessor& acc)
{
    if (!(acc.tx().getConfig().ioWaitsRepresentable() && acc.rx().getConfig().ioWaitsRepresentable()))
        return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.tx().getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!acc.rx().getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().first_byte_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().first_byte_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().inter_byte_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().inter_byte_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().write_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().write_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerUART(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::UART, bus_id};
    auto cap = recordCapability(types::bus_kind_t::UART, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerUART(uint8_t bus_id, uart::TxAccessor& acc)
{
    const auto& cfg = acc.getConfig();
    if (!cfg.ioWaitsRepresentable()) return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!cfg.configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
        bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerUART(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::UART, bus_id};
    auto cap = recordCapability(types::bus_kind_t::UART, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerUART(uint8_t bus_id, uart::RxAccessor& acc)
{
    const auto& cfg = acc.getConfig();
    if (!cfg.ioWaitsRepresentable()) return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!cfg.configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    // An RX-only binding never writes, so only the receive waits are bounded.
    if ((!bus::detail::waitFitsMilliseconds(cfg.first_byte_timeout) ||
         bus::detail::waitMilliseconds(cfg.first_byte_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(cfg.inter_byte_timeout) ||
         bus::detail::waitMilliseconds(cfg.inter_byte_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerUART(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::UART, bus_id};
    auto cap = recordCapability(types::bus_kind_t::UART, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::Accessor& acc)
{
    if (!(acc.tx().getConfig().ioWaitsRepresentable() && acc.rx().getConfig().ioWaitsRepresentable()))
        return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.tx().getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if (!acc.rx().getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms) ||
        (!bus::detail::waitFitsMilliseconds(acc.rx().getConfig().read_timeout) ||
         bus::detail::waitMilliseconds(acc.rx().getConfig().read_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::I2S, bus_id};
    auto cap = recordCapability(types::bus_kind_t::I2S, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::TxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.write_timeout) ||
         bus::detail::waitMilliseconds(cfg.write_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::I2S, bus_id};
    auto cap = recordCapability(types::bus_kind_t::I2S, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerI2S(uint8_t bus_id, i2s::RxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    const auto& cfg = acc.getConfig();
    if ((!bus::detail::waitFitsMilliseconds(cfg.read_timeout) ||
         bus::detail::waitMilliseconds(cfg.read_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerI2S(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::I2S, bus_id};
    auto cap = recordCapability(types::bus_kind_t::I2S, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

result_t<void> Server::registerPDM(uint8_t bus_id, pdm::RxAccessor& acc)
{
    if (!(acc.getConfig().ioWaitsRepresentable())) return lhal::v2::make_unexpected(remote_error_t::UNSUPPORTED);

    if (!acc.getConfig().configured()) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_STATE);
    }
    if ((!bus::detail::waitFitsMilliseconds(acc.getConfig().read_timeout) ||
         bus::detail::waitMilliseconds(acc.getConfig().read_timeout) > _config.max_bus_timeout_ms)) {
        return lhal::v2::make_unexpected(remote_error_t::INVALID_ARGUMENT);
    }
    auto r = _runner.registerPDM(bus_id, acc);
    if (!r.has_value()) {
        return r;
    }
    RunnerRegistrationRollback rollback{&_runner, types::bus_kind_t::PDM, bus_id};
    auto cap = recordCapability(types::bus_kind_t::PDM, bus_id);
    if (cap.has_value()) {
        rollback.dismiss();
    }
    return cap;
}

remote_error_t Server::prescan(data::ConstDataSpan script, size_t& offset) const
{
    // One pass over the length-prefixed instructions. Only the execution-
    // policy checks live here (delay budget, bus timeouts); malformed
    // scripts fall through so the runner reports them with its own,
    // more precise error and offset.
    size_t at            = 0;
    uint64_t delay_total = 0;
    bool stream_must_end = false;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            break;  // terminator or malformed -> the runner decides
        }
        const size_t instr_at = at;
        at += lv.consumed;
        if (lv.value > script.size - at) {
            break;  // truncated -> the runner reports it
        }
        const uint8_t opcode = script.data[at];
        const data::ConstDataSpan payload{script.data + at + 1, lv.value - 1};
        at += lv.value;

        if (stream_must_end) {
            LHAL_DIAG("script rejected offset=%zu reason=stream-not-terminal", instr_at);
            offset = instr_at;
            return remote_error_t::INVALID_ARGUMENT;
        }
        types::bus_kind_t target_kind = types::bus_kind_t::Unknown;
        uint8_t target_bus_id         = 0;
        if (bytecode::detail::extractOpcodeBusTarget(opcode, payload, target_kind, target_bus_id)) {
            for (size_t i = 0; i < kMaxPendingStreams; ++i) {
                const auto& s = _pending_streams[i];
                if (s.active && target_kind == s.kind && _runner.sharesPhysicalBus(s.kind, s.bus_id, target_bus_id)) {
                    offset = instr_at;
                    return remote_error_t::BUSY;
                }
            }
        }

        uint64_t add_us = 0;
        if (bytecode::detail::extractOpcodeMaxDelayUs(opcode, payload, add_us)) {
            const uint64_t limit_us = static_cast<uint64_t>(_config.max_delay_ms) * 1000ULL;
            if (add_us > limit_us || delay_total > limit_us - add_us) {
                LHAL_DIAG("script rejected offset=%zu reason=delay-budget delay_total_us=%llu limit_ms=%u", instr_at,
                          static_cast<unsigned long long>(delay_total), static_cast<unsigned>(_config.max_delay_ms));
                offset = instr_at;
                return remote_error_t::INVALID_ARGUMENT;
            }
            delay_total += add_us;
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusConfigure)) {
            if (payload.size >= 2) {
                const data::ConstDataSpan cfg{payload.data + 2, payload.size - 2};
                bool exceeded = false;
                switch (static_cast<types::bus_kind_t>(payload.data[0])) {
                    case types::bus_kind_t::I2C:
                        // Stall tolerance is independent of the server's
                        // interval ceiling. The selected backend validates H.
                        break;
                    case types::bus_kind_t::UART:
                        exceeded = bus::WireCodec<uart::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    case types::bus_kind_t::I2S:
                        exceeded = bus::WireCodec<i2s::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    case types::bus_kind_t::PDM:
                        exceeded = bus::WireCodec<pdm::AccessConfig>::timeoutsExceed(cfg, _config.max_bus_timeout_ms);
                        break;
                    // SPI carries no access interval in its wire configuration;
                    // the server operator supplies that budget.
                    default:
                        break;
                }
                if (exceeded) {
                    LHAL_DIAG("script rejected offset=%zu reason=bus-timeout kind=%u", instr_at,
                              static_cast<unsigned>(payload.data[0]));
                    offset = instr_at;
                    return remote_error_t::INVALID_ARGUMENT;
                }
            }
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusTransfer)) {
            // payload: [kind:1][bus_id:1][store_id:1][rx_len:LenVar]...
            // (mirrors BytecodeRunner::opBusTransfer). Cap the up-front rx
            // allocation a wire message can request. When the data is stored
            // for the response, also cap it to the response frame capacity
            // before any non-idempotent bus read can run.
            if (payload.size > 3) {
                const bool stores_rx = payload.data[2] != bytecode::kDiscardStoreId;
                const auto rx_len    = bytecode::decodeLenVar(data::ConstDataSpan{payload.data + 3, payload.size - 3});
                const auto limit =
                    (stores_rx && _config.max_transfer_rx > kMaxTransferRx) ? kMaxTransferRx : _config.max_transfer_rx;
                if (rx_len.valid && rx_len.consumed != 0 && rx_len.value > limit) {
                    LHAL_DIAG("script rejected offset=%zu reason=transfer-rx-limit rx_len=%u limit=%u", instr_at,
                              static_cast<unsigned>(rx_len.value), static_cast<unsigned>(limit));
                    offset = instr_at;
                    return remote_error_t::INVALID_ARGUMENT;
                }
            }
        } else if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusStreamTransfer)) {
            // payload: [kind:1][bus_id:1][stream_id:1][meta_size:1][tx_len:4LE][rx_len:4LE][meta]
            // SPI TX preserves the command and CS scope only with a backend
            // that can resume one transfer as the decoder receives more Data.
            if (payload.size >= 12) {
                const auto kind   = static_cast<types::bus_kind_t>(payload.data[0]);
                const auto tx_len = detail::getU32(payload.data + 4);
                const auto rx_len = detail::getU32(payload.data + 8);
                if ((tx_len != 0 || rx_len != 0) && kind == types::bus_kind_t::I2C) {
                    auto* accessor = _runner.i2cStreamAccessor(payload.data[1]);
                    if (tx_len == 0 || rx_len != 0 || accessor == nullptr) {
                        offset = instr_at;
                        return remote_error_t::UNSUPPORTED;
                    }
                    auto support = i2c::detail::StreamTx::requireSupport(*accessor);
                    if (!support.has_value() && support.error() != remote_error_t::UNSUPPORTED) {
                        offset = instr_at;
                        return support.error();
                    }
                    if (!support.has_value()) {
                        const uint8_t meta_size = payload.data[3];
                        if (payload.size >= static_cast<size_t>(12u) + meta_size && meta_size >= 1u) {
                            const uint8_t prefix_len = payload.data[12];
                            if (prefix_len <= i2c::TransferDesc::PREFIX_CAPACITY &&
                                meta_size == static_cast<size_t>(1u) + prefix_len) {
                                if (static_cast<uint64_t>(prefix_len) + tx_len > i2cBufferedTxLimit(payload.data[1])) {
                                    offset = instr_at;
                                    return remote_error_t::UNSUPPORTED;
                                }
                            }
                        }
                    }
                }
                if ((tx_len != 0 || rx_len != 0) && kind == types::bus_kind_t::SPI) {
                    // requireSupport resolves a handle-bound accessor through
                    // the registry gate; a bus closed meanwhile is unsupported.
                    auto* accessor = _runner.spiStreamAccessor(payload.data[1]);
                    if (rx_len != 0 || accessor == nullptr ||
                        !spi::detail::DeferredTx::requireSupport(*accessor).has_value()) {
                        offset = instr_at;
                        return remote_error_t::UNSUPPORTED;
                    }
                }
            }
            // Any stream transfer that defers the response (tx or rx
            // pending) must be the script's last instruction: the deferred
            // The deferred Response is finalized from stream state, so stores
            // produced by a later instruction would be silently dropped.
            if ((payload.size >= 8 && detail::getU32(payload.data + 4) > 0) ||
                (payload.size >= 12 && detail::getU32(payload.data + 8) > 0)) {
                stream_must_end = true;
            }
        }
    }
    return remote_error_t::OK;
}

bool Server::scriptUsesStream(data::ConstDataSpan script)
{
    size_t at = 0;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            return false;
        }
        at += lv.consumed;
        if (lv.value > script.size - at) {
            return false;
        }
        const uint8_t opcode = script.data[at];
        at += lv.value;
        if (opcode == static_cast<uint8_t>(bytecode::OpCode::BusStreamTransfer)) {
            return true;
        }
    }
    return false;
}

bool Server::scriptRequiresWireSync(data::ConstDataSpan script)
{
    size_t at = 0;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            return false;
        }
        at += lv.consumed;
        if (lv.value > script.size - at) {
            return false;
        }
        const uint8_t opcode = script.data[at];
        at += lv.value;
        using bytecode::OpCode;
        const auto op = static_cast<OpCode>(opcode);
        // Bus lifecycle and explicit Begin/End must execute on the wire task:
        // they may create, release, acquire, or unlock task-owned resources.
        if (op == OpCode::BusCreate || op == OpCode::BusRelease || op == OpCode::BusStreamTransfer ||
            op == OpCode::BusAccessBegin || op == OpCode::BusAccessEnd || op == OpCode::GpioSubscribe ||
            op == OpCode::GpioUnsubscribe || op == OpCode::GpioSetMode || op == OpCode::GpioAllowlist) {
            return true;
        }
    }
    return false;
}

bool Server::shouldRunOnWireThread(data::ConstDataSpan script) const
{
    if (scriptRequiresWireSync(script)) {
        return true;
    }
    // Any bus-targeting opcode aimed at a bus that currently holds an
    // explicit transaction opened on the wire thread must also run on the wire
    // thread so it shares the same mutex-owning task. The same applies to a
    // different bus_id resolving to that physical bus: dispatching it to a
    // worker would queue it on the physical bus lock while the wire thread
    // waits for outstanding work before it can run the End (AB-BA cycle,
    // broken only by the request access-wait cap). Other buses stay free to run
    // concurrently on worker tasks.
    size_t at = 0;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            return false;
        }
        at += lv.consumed;
        if (lv.value > script.size - at) {
            return false;
        }
        const uint8_t opcode = script.data[at];
        const data::ConstDataSpan payload{script.data + at + 1, lv.value - 1};
        at += lv.value;
        types::bus_kind_t kind = types::bus_kind_t::Unknown;
        uint8_t id             = 0;
        if (bytecode::detail::extractOpcodeBusTarget(opcode, payload, kind, id)) {
            if (_runner.hasOpenTransactionOnSharedBus(kind, id)) {
                return true;
            }
        }
    }
    return false;
}

uint32_t Server::scriptOrderKey(data::ConstDataSpan script) const
{
    size_t at = 0;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0 || lv.value > script.size - at - lv.consumed) {
            return 0;
        }
        at += lv.consumed;
        const uint8_t opcode = script.data[at];
        const data::ConstDataSpan payload{script.data + at + 1, lv.value - 1};
        at += lv.value;
        types::bus_kind_t kind = types::bus_kind_t::Unknown;
        uint8_t id             = 0;
        if (bytecode::detail::extractOpcodeBusTarget(opcode, payload, kind, id)) {
            const uint32_t mask = _runner.sharingSlotMask(kind, id);
            if (mask == 0) {
                return 0;
            }
            uint32_t canonical = 0;
            while ((mask & (uint32_t{1} << canonical)) == 0) {
                ++canonical;
            }
            return canonical + 1;
        }
    }
    return 0;
}

result_t<void> Server::lockExclusive()
{
    auto locked = _server_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return locked;
    }

    if (_active_concurrent_execs.load(std::memory_order_acquire) == 0) {
        return {};  // Already exclusive while holding the admission mutex.
    }

    // Close worker admission before waiting, then release the server mutex so
    // admitted workers can publish recovery state and retire. New workers see
    // the waiter count while holding this mutex and take the serialized path.
    _exclusive_waiters.fetch_add(1, std::memory_order_acq_rel);
    auto unlocked = _server_mutex.unlock();
    if (!unlocked.has_value()) {
        _exclusive_waiters.fetch_sub(1, std::memory_order_acq_rel);
        return unlocked;
    }
    while (_active_concurrent_execs.load(std::memory_order_acquire) != 0) {
        runtime::delayMs(1);
    }
    locked = _server_mutex.lock(types::TIMEOUT_FOREVER);
    _exclusive_waiters.fetch_sub(1, std::memory_order_acq_rel);
    return locked;
}

void Server::unlockExclusive()
{
    (void)_server_mutex.unlock();
}

Server::ExecOutcome Server::execute(data::ConstDataSpan script, bus::Wait request_wait, uint64_t request_received_us)
{
    ExecOutcome out;
    out.status = prescan(script, out.offset);
    if (error::isError(out.status)) {
        return out;
    }
    out.ran = true;
    _runner.setRequestWait(request_wait, request_received_us);
    auto r     = _runner.run(script);
    out.status = r.has_value() ? remote_error_t::OK : r.error();
    return out;
}

result_t<remote_error_t> Server::processScript(data::ConstDataSpan script, data::Sink& dst)
{
    return processScript(script, dst, bus::Wait{accessWaitLimit()});
}

result_t<remote_error_t> Server::processScript(data::ConstDataSpan script, data::Sink& dst, bus::Wait request_wait)
{
    return processScript(script, dst, request_wait, service::sharedNowUs());
}

result_t<remote_error_t> Server::processScript(data::ConstDataSpan script, data::Sink& dst, bus::Wait request_wait,
                                               uint64_t request_received_us)
{
    const ExecOutcome outcome = execute(script, request_wait, request_received_us);
    if (_in_frame_request && _defer_current_response) {
        if (error::isError(outcome.status) && _last_deferred_slot < kMaxPendingStreams &&
            _pending_streams[_last_deferred_slot].active && _current_enc != nullptr) {
            auto c = completePendingStream(_pending_streams[_last_deferred_slot], *_current_enc, outcome.status);
            if (!c.has_value()) {
                return lhal::v2::make_unexpected(c.error());
            }
        }
        // The stream owns this request's terminal response even on error.
        return outcome.status;
    }
    if (outcome.ran) {
        auto w = _runner.writeResponse(dst, outcome.status);
        if (!w.has_value()) {
            return lhal::v2::make_unexpected(w.error());
        }
    } else {
        // Rejected before execution: a minimal response record carries
        // the policy error and the offending instruction's offset.
        ResponseEncoder enc;
        const auto rejected = bus::TransferResult<void>::failure(outcome.status, bus::EndState::NotRun);
        auto e              = enc.encode(dst, outcome.status, outcome.offset, &rejected);
        if (!e.has_value()) {
            return lhal::v2::make_unexpected(e.error());
        }
    }
    return outcome.status;
}

result_t<remote_error_t> Server::processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst)
{
    return processScriptConcurrent(script, dst, bus::Wait{accessWaitLimit()});
}

result_t<remote_error_t> Server::processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst,
                                                         bus::Wait request_wait)
{
    return processScriptConcurrent(script, dst, request_wait, service::sharedNowUs());
}

result_t<remote_error_t> Server::processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst,
                                                         bus::Wait request_wait, uint64_t request_received_us)
{
    // Inspect whether this script targets a single registered bus with pure
    // transfer/configure instructions (no global BusCreate/Release/GPIO/
    // explicit Begin/End/StreamTransfer). Such scripts run concurrently on a
    // worker-local BytecodeRunner serialized only per physical bus slot.
    types::bus_kind_t target_kind = types::bus_kind_t::Unknown;
    uint8_t target_bus_id         = 0;
    bool has_target               = false;
    bool concurrent_safe          = true;
    size_t at                     = 0;
    while (at < script.size) {
        const auto lv = bytecode::decodeLenVar(data::ConstDataSpan{script.data + at, script.size - at});
        if (lv.consumed == 0 || !lv.valid || lv.value == 0) {
            break;
        }
        at += lv.consumed;
        if (lv.value > script.size - at) {
            concurrent_safe = false;
            break;
        }
        const uint8_t opcode = script.data[at];
        const data::ConstDataSpan payload{script.data + at + 1, lv.value - 1};
        at += lv.value;

        using bytecode::OpCode;
        const auto op = static_cast<OpCode>(opcode);
        if (op == OpCode::BusConfigure || op == OpCode::BusTransfer) {
            if (payload.size < 2) {
                concurrent_safe = false;
                break;
            }
            const auto kind  = static_cast<types::bus_kind_t>(payload.data[0]);
            const uint8_t id = payload.data[1];
            if (!has_target) {
                target_kind   = kind;
                target_bus_id = id;
                has_target    = true;
            } else if (target_kind != kind || target_bus_id != id) {
                concurrent_safe = false;
                break;
            }
        } else if (op == OpCode::DelayMs || op == OpCode::DelayUs) {
            // Explicit delays are side-effect-free with respect to shared server state.
        } else {
            concurrent_safe = false;
            break;
        }
    }

    if (!concurrent_safe || !has_target) {
        auto locked = lockExclusive();
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        struct UnlockGuard {
            Server* self;
            ~UnlockGuard()
            {
                self->unlockExclusive();
            }
        } guard{this};
        return processScript(script, dst, request_wait, request_received_us);
    }

    int slot           = -1;
    uint32_t slot_mask = 0;
    bytecode::BytecodeRunner local_runner{*_allocator};
    size_t reject_offset     = 0;
    remote_error_t pre_error = remote_error_t::OK;
    bool registered_exec     = false;
    {
        auto b_locked = _server_mutex.lock(types::TIMEOUT_FOREVER);
        if (!b_locked.has_value()) {
            return lhal::v2::make_unexpected(b_locked.error());
        }
        runtime::ScopedUnlock b_unlock{_server_mutex};
        if (_exclusive_waiters.load(std::memory_order_acquire) != 0) {
            concurrent_safe = false;
        } else {
            slot = _runner.findBindingSlot(target_kind, target_bus_id);
        }
        if (concurrent_safe && slot < 0) {
            // Unregistered bus: let the serialized path report the exact error.
            concurrent_safe = false;
        } else if (concurrent_safe) {
            pre_error = prescan(script, reject_offset);
            if (!error::isError(pre_error)) {
                slot_mask = _runner.sharingSlotMask(target_kind, target_bus_id);
                local_runner.borrowBindingsFrom(_runner);
                // Pin concurrent execution count BEFORE releasing _server_mutex
                // so any concurrent BusRelease/resetConnection waits for us.
                _active_concurrent_execs.fetch_add(1, std::memory_order_acq_rel);
                registered_exec = true;
            }
        }
    }

    if (!concurrent_safe) {
        auto locked = lockExclusive();
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        struct UnlockGuard {
            Server* self;
            ~UnlockGuard()
            {
                self->unlockExclusive();
            }
        } guard{this};
        return processScript(script, dst, request_wait, request_received_us);
    }

    if (error::isError(pre_error)) {
        ResponseEncoder enc;
        const auto rejected = bus::TransferResult<void>::failure(pre_error, bus::EndState::NotRun);
        auto e              = enc.encode(dst, pre_error, reject_offset, &rejected);
        if (!e.has_value()) {
            return lhal::v2::make_unexpected(e.error());
        }
        return pre_error;
    }

    struct ActiveExecGuard {
        std::atomic<uint32_t>& counter;
        bool active;
        ~ActiveExecGuard()
        {
            if (active) {
                counter.fetch_sub(1, std::memory_order_acq_rel);
            }
        }
    } exec_guard{_active_concurrent_execs, registered_exec};

    // Serialize accessors targeting the same physical bus: bindings that
    // resolve to it under different bus_ids share one accessor/bus object,
    // so per-slot locking alone would let their scripts interleave on it.
    // Lock every sharing slot in ascending index order (a global order, so
    // two workers can never wait on each other); distinct buses (e.g.
    // I2S + SPI + I2C) still run fully in parallel.
    struct SlotLocks {
        Server* self;
        uint32_t held = 0;
        result_t<void> lockAll(uint32_t mask)
        {
            for (size_t i = 0; i < bytecode::BytecodeRunner::kMaxBindingSlots; ++i) {
                if ((mask & (uint32_t{1} << i)) == 0) {
                    continue;
                }
                auto locked = self->_bus_slot_mutexes[i].lock(types::TIMEOUT_FOREVER);
                if (!locked.has_value()) {
                    release();
                    return locked;
                }
                held |= uint32_t{1} << i;
            }
            return {};
        }
        void release()
        {
            for (size_t i = bytecode::BytecodeRunner::kMaxBindingSlots; i-- > 0;) {
                if ((held & (uint32_t{1} << i)) != 0) {
                    (void)self->_bus_slot_mutexes[i].unlock();
                }
            }
            held = 0;
        }
        ~SlotLocks()
        {
            release();
        }
    } slot_locks{this};
    // slot_mask always contains the target slot itself; the fallback keeps
    // the previous single-slot behavior if that invariant is ever broken.
    auto slots_locked = slot_locks.lockAll(slot_mask != 0 ? slot_mask : (uint32_t{1} << static_cast<size_t>(slot)));
    if (!slots_locked.has_value()) {
        return lhal::v2::make_unexpected(slots_locked.error());
    }

    local_runner.setRequestWait(request_wait, request_received_us);
    auto ran               = local_runner.run(script);
    const auto exec_status = ran.has_value() ? remote_error_t::OK : ran.error();
    {
        // Hand the worker's SPI recovery flag back to the primary runner
        // before releasing the slot locks: an implicit begin that ended
        // Stuck must remain recoverable by a later explicit End, which
        // runs on the primary runner.
        auto b_locked = _server_mutex.lock(types::TIMEOUT_FOREVER);
        if (b_locked.has_value()) {
            _runner.adoptRecoveryStateFrom(local_runner, target_kind, target_bus_id);
            (void)_server_mutex.unlock();
        }
    }
    auto written = local_runner.writeResponse(dst, exec_status);
    if (!written.has_value()) {
        return lhal::v2::make_unexpected(written.error());
    }
    return exec_status;
}

}  // namespace lhal::v2::remote

#endif
