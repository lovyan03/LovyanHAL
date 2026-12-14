// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_SESSION_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_SESSION_INL_

#include "lhal/v2/variants/frameworks/remote/session.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"
#include "lhal/v2/variants/frameworks/_checker.hpp"

#include "lhal/v2/hal/bytecode/bytecode_internal.hpp"
#include "lhal/v2/hal/remote/wire_drain.hpp"
#include "lhal/v2/hal/runtime/runtime.hpp"

#include <algorithm>
#include <cstring>

namespace lhal::v2::remote {

namespace {

result_t<size_t> encodeRequestEnvelope(data::ConstDataSpan script, const bus::Wait* admission, data::DataSpan out)
{
    if ((script.size != 0 && script.data == nullptr) || out.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const bool has_wait   = admission != nullptr && !admission->forever();
    const size_t overhead = has_wait ? 5 : 1;
    if (admission != nullptr && !admission->representable()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (out.size < overhead || script.size > out.size - overhead) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    out.data[0] = has_wait ? kReqFlagHasWait : 0;
    size_t at   = 1;
    if (has_wait) {
        const uint64_t requested = admission->microseconds();
        const uint32_t wait_us   = requested > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(requested);
        out.data[at++]           = static_cast<uint8_t>(wait_us);
        out.data[at++]           = static_cast<uint8_t>(wait_us >> 8);
        out.data[at++]           = static_cast<uint8_t>(wait_us >> 16);
        out.data[at++]           = static_cast<uint8_t>(wait_us >> 24);
    }
    if (script.size != 0) {
        ::memcpy(out.data + at, script.data, script.size);
    }
    return at + script.size;
}

}  // namespace

RemoteSession::RemoteSession(data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec, data::Source& wire_rx,
                             data::Sink& wire_tx)
    : _enc{&enc},
      _dec{&dec},
      _wire_rx{&wire_rx},
      _wire_tx{&wire_tx},
      _session_handle{std::make_shared<RemoteSessionHandle>()}
{
    if (_session_handle && _session_handle->valid()) {
        _session_handle->bind(*this, [](void* s) { static_cast<RemoteSession*>(s)->abortAllInflight(); });
    } else {
        _session_handle.reset();
    }
    _dec->setFrameHandler(frameHandlerThunk, this);
    _dec->setStaleDataObserver(staleDataThunk, this);
}

RemoteSession::~RemoteSession()
{
    // The constructor handed the decoder a raw `this`. The decoder is owned by
    // the caller and can outlive this session in a hand-composed low-level
    // setup, so leaving the registration in place would let a later pump()
    // call into freed storage. Clearing is conditional on still being the
    // registered context, which keeps a successor session's registration.
    if (_dec != nullptr) {
        (void)_dec->clearFrameHandler(this);
        (void)_dec->clearStaleDataObserver(this);
    }
    if (_session_handle) {
        (void)_session_handle->close();
    }
}

result_t<void> RemoteSession::request(data::ConstDataSpan script)
{
    return request(script, nullptr);
}

result_t<void> RemoteSession::request(data::ConstDataSpan script, bus::Wait admission)
{
    return request(script, nullptr, nullptr, 0, &admission);
}

result_t<void> RemoteSession::runScript(data::ConstDataSpan script, const ScriptRunConfig& config)
{
    if (script.size != 0 && script.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    constexpr size_t kMaxChunkSize = frame::kMaxPayload - 1;  // Request flags occupy one byte.
    const uint64_t delay_limit_us  = static_cast<uint64_t>(config.max_remote_delay_ms) * 1000ULL;

    auto process = [&](bool execute) -> result_t<void> {
        size_t chunk_start      = 0;
        size_t chunk_size       = 0;
        uint64_t chunk_delay_us = 0;
        uint8_t spi_access_depth[bytecode::kMaxBusBindings]{};

        auto spiAccessOpen = [&]() {
            for (uint8_t depth : spi_access_depth) {
                if (depth != 0) return true;
            }
            return false;
        };

        auto flush = [&]() -> result_t<void> {
            if (chunk_size == 0) return {};
            if (execute) {
                auto sent = request({script.data + chunk_start, chunk_size});
                if (!sent.has_value()) return lhal::v2::make_unexpected(sent.error());
                auto checked = checkResponse();
                if (!checked.has_value()) return lhal::v2::make_unexpected(checked.error());
            }
            chunk_size     = 0;
            chunk_delay_us = 0;
            return {};
        };

        size_t at = 0;
        while (at < script.size) {
            const auto length = bytecode::decodeLenVar({script.data + at, script.size - at});
            if (!length.valid) return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            if (length.consumed == 0) return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            if (length.value == 0) {
                // Match BytecodeRunner: an explicit terminator ends execution;
                // bytes after it are outside this script.
                break;
            }
            if (length.value > script.size - at - length.consumed) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }

            const size_t instruction_size = length.consumed + length.value;
            if (instruction_size > kMaxChunkSize) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            const uint8_t opcode = script.data[at + length.consumed];
            const data::ConstDataSpan payload{script.data + at + length.consumed + 1, length.value - 1};

            uint64_t instruction_delay_us = 0;
            const bool has_delay  = bytecode::detail::extractOpcodeMaxDelayUs(opcode, payload, instruction_delay_us);
            const bool host_delay = has_delay && static_cast<bytecode::OpCode>(opcode) == bytecode::OpCode::DelayMs &&
                                    instruction_delay_us > delay_limit_us;
            if (host_delay) {
                if (spiAccessOpen()) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
                auto flushed = flush();
                if (!flushed.has_value()) return flushed;
                if (execute) {
                    const uint32_t delay_ms = static_cast<uint32_t>(instruction_delay_us / 1000ULL);
                    if (config.delay_fn != nullptr) {
                        config.delay_fn(delay_ms);
                    } else {
                        lhal::v2::runtime::delayMs(delay_ms);
                    }
                }
                at += instruction_size;
                chunk_start = at;
                continue;
            }
            if (has_delay && instruction_delay_us > delay_limit_us) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }

            const bool split_for_size  = chunk_size > kMaxChunkSize - instruction_size;
            const bool split_for_delay = has_delay && chunk_delay_us > delay_limit_us - instruction_delay_us;
            if (split_for_size || split_for_delay) {
                if (spiAccessOpen()) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
                auto flushed = flush();
                if (!flushed.has_value()) return flushed;
                chunk_start = at;
            }

            chunk_size += instruction_size;
            if (has_delay) chunk_delay_us += instruction_delay_us;
            if (payload.size >= 2 && static_cast<types::bus_kind_t>(payload.data[0]) == types::bus_kind_t::SPI &&
                payload.data[1] < bytecode::kMaxBusBindings) {
                auto& depth = spi_access_depth[payload.data[1]];
                if (static_cast<bytecode::OpCode>(opcode) == bytecode::OpCode::BusAccessBegin) {
                    ++depth;
                } else if (static_cast<bytecode::OpCode>(opcode) == bytecode::OpCode::BusAccessEnd && depth != 0) {
                    --depth;
                }
            }
            at += instruction_size;
        }
        if (spiAccessOpen()) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        return flush();
    };

    auto validated = process(false);
    if (!validated.has_value()) return validated;
    return process(true);
}

result_t<void> RemoteSession::request(data::ConstDataSpan script, uint8_t* out_seq)
{
    return request(script, out_seq, nullptr);
}

result_t<void> RemoteSession::request(data::ConstDataSpan script, uint8_t* out_seq, const data::LimitedSource* activity,
                                      uint32_t total_timeout_ms, const bus::Wait* admission)
{
    _last_request_enqueued = false;
    uint8_t request_buf[frame::kMaxPayload];
    auto request_size = encodeRequestEnvelope(script, admission, {request_buf, sizeof(request_buf)});
    if (!request_size.has_value()) return lhal::v2::make_unexpected(request_size.error());
    uint8_t seq = nextSeq();
    if (out_seq != nullptr) {
        *out_seq = seq;
    }
    const uint32_t enqueued_ping_gen = _ping_gen;
    if (auto queued = _enc->writeFrame(frame::Kind::Request, seq, {request_buf, request_size.value()});
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    _last_request_enqueued = true;
    auto flushed           = flushTx();
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    return awaitResponse(seq, frame::Kind::Response, activity, enqueued_ping_gen, total_timeout_ms);
}

void RemoteSession::abortAllInflight(error::error_t err)
{
    _aborted.store(true, std::memory_order_release);
    if (!_wire_mutex.lock(types::TIMEOUT_FOREVER).has_value()) {
        return;
    }
    for (size_t i = 0; i < kMaxInflight; ++i) {
        if (_slots[i].active && !_slots[i].done) {
            _slots[i].got_error = true;
            _slots[i].error     = err;
            _slots[i].done      = true;
        }
    }
    (void)_wire_mutex.unlock();
}

void RemoteSession::releaseSlotLocked(size_t idx)
{
    if (idx < kMaxInflight) {
        _slots[idx].active = false;
    }
    bool any_active = false;
    for (size_t i = 0; i < kMaxInflight; ++i) {
        if (_slots[i].active) {
            any_active = true;
            break;
        }
    }
    if (!any_active) {
        _concurrent_liveness_init = false;
        _liveness_ping_active     = false;
        _got_liveness_pong        = false;
    }
}

result_t<size_t> RemoteSession::requestConcurrent(data::ConstDataSpan script, data::DataSpan resp_out,
                                                  uint32_t timeout_ms, uint8_t* out_seq, bool* out_enqueued,
                                                  const data::LimitedSource* activity, const bus::Wait* admission)
{
    if (out_enqueued != nullptr) {
        *out_enqueued = false;
    }
    uint8_t request_buf[frame::kMaxPayload];
    auto request_size = encodeRequestEnvelope(script, admission, {request_buf, sizeof(request_buf)});
    if (!request_size.has_value()) return lhal::v2::make_unexpected(request_size.error());
    const uint32_t session_timeout  = _config.response_timeout_ms != 0 ? _config.response_timeout_ms : uint32_t{2000};
    const uint32_t call_timeout     = timeout_ms != 0 ? timeout_ms : session_timeout;
    const uint32_t ping_interval_ms = session_timeout > 1 ? session_timeout / 2u : uint32_t{1};
    const uint32_t start_ms         = static_cast<uint32_t>(lhal::v2::runtime::millis());
    size_t tx_remaining             = activity != nullptr ? activity->remaining() : 0;

    // Step 1: allocate an inflight slot and enqueue Request under _wire_mutex.
    size_t slot_idx = kMaxInflight;
    uint8_t seq     = 0;
    for (;;) {
        if (_aborted.load(std::memory_order_acquire)) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        if (static_cast<uint32_t>(lhal::v2::runtime::millis()) - start_ms > call_timeout) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        auto locked = _wire_mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        if (_aborted.load(std::memory_order_acquire)) {
            (void)_wire_mutex.unlock();
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        const size_t limit =
            _peer_max_inflight >= 1 && _peer_max_inflight < kMaxInflight ? _peer_max_inflight : kMaxInflight;
        for (size_t i = 0; i < limit; ++i) {
            if (!_slots[i].active) {
                slot_idx = i;
                break;
            }
        }
        if (slot_idx < kMaxInflight) {
            seq = nextSeq();
            if (out_seq != nullptr) {
                *out_seq = seq;
            }
            auto& slot             = _slots[slot_idx];
            slot                   = InflightSlot{};
            slot.active            = true;
            slot.seq               = seq;
            slot.enqueued_ping_gen = _ping_gen;
            slot.last_liveness_ms  = static_cast<uint32_t>(lhal::v2::runtime::millis());
            auto queued            = _enc->writeFrame(frame::Kind::Request, seq, {request_buf, request_size.value()});
            if (!queued.has_value()) {
                releaseSlotLocked(slot_idx);
                if (queued.error() == error::error_t::BUFFER_OVERFLOW ||
                    queued.error() == error::error_t::OUT_OF_RESOURCE) {
                    slot_idx = kMaxInflight;
                    (void)pumpWireOnce();
                    if (_peer_poll != nullptr) {
                        _peer_poll(_peer_ctx);
                        (void)pumpWireOnce();
                    }
                    (void)_wire_mutex.unlock();
                    idleWait();
                    continue;
                }
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(queued.error());
            }
            if (out_enqueued != nullptr) {
                *out_enqueued = true;
            }
            if (!_concurrent_liveness_init) {
                const uint32_t now        = static_cast<uint32_t>(lhal::v2::runtime::millis());
                _last_concurrent_ping_ms  = now;
                _concurrent_liveness_init = true;
            }
            auto flushed = flushTx();
            if (!flushed.has_value()) {
                releaseSlotLocked(slot_idx);
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(flushed.error());
            }
            (void)_wire_mutex.unlock();
            break;
        }
        // All slots occupied: pump once cooperatively to drain completions, then retry.
        (void)pumpWireOnce();
        if (_peer_poll != nullptr) {
            _peer_poll(_peer_ctx);
            (void)pumpWireOnce();
        }
        (void)_wire_mutex.unlock();
        idleWait();
    }

    // Step 2: cooperative pump loop until our slot completes.
    for (;;) {
        auto locked = _wire_mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        auto& slot = _slots[slot_idx];
        if (!slot.done && _aborted.load(std::memory_order_acquire)) {
            slot.got_error = true;
            slot.error     = error::error_t::CLOSED;
            slot.done      = true;
        }
        if (slot.done) {
            const bool err       = slot.got_error;
            const auto err_code  = slot.error;
            const size_t out_len = slot.resp_len;
            if (!err && out_len > 0) {
                if (resp_out.data == nullptr || resp_out.size < out_len) {
                    releaseSlotLocked(slot_idx);
                    (void)_wire_mutex.unlock();
                    return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
                }
                ::memcpy(resp_out.data, slot.resp_buf, out_len);
            }
            releaseSlotLocked(slot_idx);
            (void)_wire_mutex.unlock();
            if (err) {
                return lhal::v2::make_unexpected(err_code);
            }
            return out_len;
        }

        const uint32_t now = static_cast<uint32_t>(lhal::v2::runtime::millis());
        if (activity != nullptr && tx_remaining != activity->remaining()) {
            tx_remaining          = activity->remaining();
            slot.last_liveness_ms = now;
        }
        if (_peer_liveness) {
            if (_liveness_ping_active && now - _last_concurrent_ping_ms >= session_timeout) {
                _liveness_ping_active = false;
            }
            // Silence (no Pong and no stream progress) is detected on the
            // session bound alone, tolerating one lost Pong: a Ping is
            // sent at most one interval after the last Pong, its Pong is
            // due one session timeout later, and the retry Ping's Pong one
            // more session timeout after that. call_timeout only caps the
            // whole call below.
            if (static_cast<uint64_t>(now - slot.last_liveness_ms) >
                static_cast<uint64_t>(ping_interval_ms) + 2ull * session_timeout) {
                slot.got_error = true;
                slot.error     = error::error_t::TIMEOUT_ERROR;
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            if (now - start_ms > std::max(session_timeout, call_timeout)) {
                slot.got_error = true;
                slot.error     = error::error_t::TIMEOUT_ERROR;
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            if (!_liveness_ping_active && now - _last_concurrent_ping_ms >= ping_interval_ms) {
                const uint8_t pseq = nextSeq();
                if (_enc->writeFrame(frame::Kind::Ping, pseq, {}).has_value()) {
                    _liveness_ping_active    = true;
                    _liveness_ping_seq       = pseq;
                    _liveness_ping_gen       = ++_ping_gen;
                    _last_concurrent_ping_ms = now;
                }
            }
        } else if (now - start_ms > call_timeout) {
            slot.got_error = true;
            slot.error     = error::error_t::TIMEOUT_ERROR;
            slot.done      = true;
            (void)_wire_mutex.unlock();
            continue;
        }

        auto pumped = pumpWireOnce();
        if (!pumped.has_value()) {
            slot.got_error = true;
            slot.error     = pumped.error();
            slot.done      = true;
            (void)_wire_mutex.unlock();
            continue;
        }
        bool progressed = pumped.value();
        if (_peer_poll != nullptr) {
            _peer_poll(_peer_ctx);
            pumped = pumpWireOnce();
            if (!pumped.has_value()) {
                slot.got_error = true;
                slot.error     = pumped.error();
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            progressed = true;
        }

        if (_peer_liveness && _got_liveness_pong) {
            _got_liveness_pong     = false;
            const uint32_t pong_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
            for (size_t i = 0; i < kMaxInflight; ++i) {
                auto& s = _slots[i];
                if (!s.active || s.done) continue;
                s.last_liveness_ms = pong_ms;
                if (static_cast<int32_t>(_liveness_pong_gen - s.enqueued_ping_gen) > 0) {
                    bool still_active = false;
                    for (size_t j = 0; j < _liveness_pong_len; ++j) {
                        if (_liveness_pong_buf[j] == s.seq) {
                            still_active = true;
                            break;
                        }
                    }
                    if (!still_active) {
                        s.got_error = true;
                        s.error     = error::error_t::IO_ERROR;
                        s.done      = true;
                    }
                }
            }
        }
        if (activity != nullptr && tx_remaining != activity->remaining()) {
            tx_remaining          = activity->remaining();
            slot.last_liveness_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
        }
        const bool now_done = slot.done;
        (void)_wire_mutex.unlock();
        if (!now_done && !progressed) {
            idleWait();
        }
    }
}

result_t<void> RemoteSession::requestNoResponse(data::ConstDataSpan script)
{
    uint8_t request_buf[frame::kMaxPayload];
    auto request_size = encodeRequestEnvelope(script, nullptr, {request_buf, sizeof(request_buf)});
    if (!request_size.has_value()) return lhal::v2::make_unexpected(request_size.error());
    uint8_t seq = nextSeq();
    if (auto queued = _enc->writeFrame(frame::Kind::Request, seq | 0x80, {request_buf, request_size.value()});
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    // No response is expected for this frame, so nothing else in this
    // session would naturally read the wire afterward. A transport that
    // coalesces small writes only flushes on its own read path, so a
    // bare flushTx() can leave these bytes sitting in that buffer
    // indefinitely. Pump once to force the same flush-before-read the
    // read path already performs.
    return pumpWire();
}

result_t<void> RemoteSession::hello()
{
    _event_protocol_error = false;
    uint8_t seq           = nextSeq();
    if (auto queued = _enc->writeFrame(frame::Kind::HelloReq, seq, {}); !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    // The peer may have restarted and counts its consumed Data from zero
    // again. Re-anchor on the next acknowledged Credit; the server sends one
    // in answer to HelloReq. The server re-anchors on HelloReq too, so send
    // our Credit again after it whether or not anything changed: if the
    // last one was lost, the server would otherwise stay at zero.
    _enc->resyncRemoteCredit();
    _credit.readvertise();
    ++_config_generation;
    auto flushed = flushTx();
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    auto resp          = awaitResponse(seq, frame::Kind::HelloResp);
    _peer_wait_outcome = false;
    _peer_liveness     = false;
    _peer_concurrent   = false;
    _peer_max_workers  = 1;
    _peer_max_inflight = 1;
    if (resp.has_value()) {
        auto caps = detail::decodeHelloCaps(lastResponse());
        if (!caps.has_value()) return lhal::v2::make_unexpected(caps.error());
        _peer_interval_limit_ms = caps->server_max_interval_ms;
        _peer_wait_outcome      = true;
        _peer_liveness          = caps->supports_liveness;
        _peer_concurrent        = caps->supports_concurrent;
        _peer_max_workers       = caps->max_workers;
        _peer_max_inflight      = caps->max_inflight;
        // A fresh session handshake supersedes any in-flight timeout
        // resync state from the previous connection.
        _liveness_ping_active = false;
        _got_liveness_pong    = false;
        _aborted.store(false, std::memory_order_release);
        clearAllQuarantine();
    }
    return resp;
}

result_t<void> RemoteSession::ping()
{
    uint8_t seq = nextSeq();
    if (auto queued = _enc->writeFrame(frame::Kind::Ping, seq, {}); !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    auto flushed = flushTx();
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    return awaitResponse(seq, frame::Kind::Pong);
}

result_t<void> RemoteSession::reset()
{
    uint8_t seq = nextSeq();
    if (auto queued = _enc->writeFrame(frame::Kind::Control, seq, {}); !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    // Reset is fire-and-forget: the host API does not wait for the
    // device's reset Response (spec/design/remote.md §Control), so a
    // successful pumpWire() here only proves the local reset frame left
    // the encoder queue — it says nothing about whether the device has
    // received it, let alone finished any transfer that was still active.
    // Quarantine entries are therefore left untouched; they can only be
    // released by their own terminal-frame match, insurance timer, or a
    // subsequent successful hello() (see quarantineStream()).
    return pumpWire();
}

result_t<size_t> RemoteSession::poll(size_t max_msgs)
{
    (void)max_msgs;
    auto pumped = pumpWire();
    if (!pumped.has_value()) {
        return lhal::v2::make_unexpected(pumped.error());
    }
    if (_peer_poll != nullptr) {
        _peer_poll(_peer_ctx);
    }
    pumped = pumpWire();
    if (!pumped.has_value()) {
        return lhal::v2::make_unexpected(pumped.error());
    }
    return _rx_count;
}

uint8_t RemoteSession::attachStream(data::Source* tx, data::Sink* rx)
{
    uint8_t id = allocateStreamId();
    if (id == 0xFF) {
        return 0xFF;
    }
    if (tx != nullptr) {
        _enc->attach(id, *tx);
    }
    if (rx != nullptr) {
        _dec->setSink(id, *rx);
    }
    return id;
}

void RemoteSession::detachStream(uint8_t stream_id)
{
    if (stream_id >= kMaxStreams) {
        return;
    }
    _enc->detach(stream_id);
    _dec->clearSink(stream_id);
    _stream_used &= ~(1u << stream_id);
    _stream_quarantined &= ~(1u << stream_id);
}

result_t<size_t> RemoteSession::requestStreamConcurrent(
    stream_encode_fn_t encode_fn, void* encode_ctx, data::Source* tx, data::Sink* rx, data::DataSpan resp_out,
    uint32_t timeout_ms, uint8_t* out_seq, bool* out_enqueued, const data::LimitedSource* activity,
    const bus::OperationRuntime* admission, types::bus_kind_t target_kind, uint8_t target_bus_id, bool* out_target_busy)
{
    if (out_enqueued != nullptr) {
        *out_enqueued = false;
    }
    if (out_target_busy != nullptr) {
        *out_target_busy = false;
    }
    if (encode_fn == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const uint32_t session_timeout  = _config.response_timeout_ms != 0 ? _config.response_timeout_ms : uint32_t{2000};
    const uint32_t call_timeout     = timeout_ms != 0 ? timeout_ms : session_timeout;
    const uint32_t ping_interval_ms = session_timeout > 1 ? session_timeout / 2u : uint32_t{1};
    const uint32_t start_ms         = static_cast<uint32_t>(lhal::v2::runtime::millis());
    size_t tx_remaining             = activity != nullptr ? activity->remaining() : 0;

    // Step 1: atomically allocate slot + stream_id, enqueue Request BEFORE
    // attaching tx/rx so no peer thread can pump Data frames ahead of Request.
    size_t slot_idx   = kMaxInflight;
    uint8_t seq       = 0;
    uint8_t stream_id = 0xFF;
    uint8_t script_buf[frame::kMaxPayload];
    for (;;) {
        if (_aborted.load(std::memory_order_acquire)) {
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        if (static_cast<uint32_t>(lhal::v2::runtime::millis()) - start_ms > call_timeout) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        auto locked = _wire_mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        if (_aborted.load(std::memory_order_acquire)) {
            (void)_wire_mutex.unlock();
            return lhal::v2::make_unexpected(error::error_t::CLOSED);
        }
        const size_t limit =
            _peer_max_inflight >= 1 && _peer_max_inflight < kMaxInflight ? _peer_max_inflight : kMaxInflight;
        bool target_busy = false;
        for (size_t i = 0; i < limit; ++i) {
            const auto& active_slot = _slots[i];
            if (target_kind != types::bus_kind_t::Unknown && active_slot.active &&
                active_slot.target_kind == target_kind && active_slot.target_bus_id == target_bus_id) {
                target_busy = true;
                break;
            }
        }
        slot_idx = kMaxInflight;
        if (target_busy) {
            if (out_target_busy != nullptr) {
                *out_target_busy = true;
            }
            (void)_wire_mutex.unlock();
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        for (size_t i = 0; i < limit; ++i) {
            if (!_slots[i].active) {
                slot_idx = i;
                break;
            }
        }
        bus::Wait request_wait{bus::WaitForever{}};
        if (admission != nullptr) {
            const auto now       = service::sharedNowUs();
            const auto remaining = bus::remainingWait(*admission, now);
            if (detail::admissionExpired(*admission, remaining, now)) {
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            request_wait = remaining;
        }
        if (slot_idx < kMaxInflight) {
            stream_id = allocateStreamId();
            if (stream_id == 0xFF) {
                slot_idx = kMaxInflight;
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            auto encoded = encode_fn(encode_ctx, stream_id, {script_buf, sizeof(script_buf)});
            if (!encoded.has_value() || encoded.value() > frame::kMaxPayload) {
                detachStream(stream_id);
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(encoded.has_value() ? error::error_t::INVALID_ARGUMENT
                                                                     : encoded.error());
            }
            seq = nextSeq();
            if (out_seq != nullptr) {
                *out_seq = seq;
            }
            auto& slot             = _slots[slot_idx];
            slot                   = InflightSlot{};
            slot.active            = true;
            slot.seq               = seq;
            slot.enqueued_ping_gen = _ping_gen;
            slot.last_liveness_ms  = static_cast<uint32_t>(lhal::v2::runtime::millis());
            slot.target_kind       = target_kind;
            slot.target_bus_id     = target_bus_id;
            uint8_t request_buf[frame::kMaxPayload];
            auto request_size =
                encodeRequestEnvelope({script_buf, encoded.value()}, admission != nullptr ? &request_wait : nullptr,
                                      {request_buf, sizeof(request_buf)});
            if (!request_size.has_value()) {
                releaseSlotLocked(slot_idx);
                detachStream(stream_id);
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(request_size.error());
            }
            auto queued = _enc->writeFrame(frame::Kind::Request, seq, {request_buf, request_size.value()});
            if (!queued.has_value()) {
                releaseSlotLocked(slot_idx);
                detachStream(stream_id);
                if (queued.error() == error::error_t::BUFFER_OVERFLOW ||
                    queued.error() == error::error_t::OUT_OF_RESOURCE) {
                    slot_idx  = kMaxInflight;
                    stream_id = 0xFF;
                    (void)pumpWireOnce();
                    if (_peer_poll != nullptr) {
                        _peer_poll(_peer_ctx);
                        (void)pumpWireOnce();
                    }
                    (void)_wire_mutex.unlock();
                    idleWait();
                    continue;
                }
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(queued.error());
            }
            // Request is now queued ahead of any Data frames; safe to attach.
            if (tx != nullptr) {
                _enc->attach(stream_id, *tx);
            }
            if (rx != nullptr) {
                _dec->setSink(stream_id, *rx);
            }
            if (out_enqueued != nullptr) {
                *out_enqueued = true;
            }
            if (!_concurrent_liveness_init) {
                const uint32_t now        = static_cast<uint32_t>(lhal::v2::runtime::millis());
                _last_concurrent_ping_ms  = now;
                _concurrent_liveness_init = true;
            }
            auto flushed = flushTx();
            if (!flushed.has_value()) {
                quarantineStream(stream_id, seq);
                releaseSlotLocked(slot_idx);
                (void)_wire_mutex.unlock();
                return lhal::v2::make_unexpected(flushed.error());
            }
            (void)_wire_mutex.unlock();
            break;
        }
        (void)pumpWireOnce();
        if (_peer_poll != nullptr) {
            _peer_poll(_peer_ctx);
            (void)pumpWireOnce();
        }
        (void)_wire_mutex.unlock();
        idleWait();
    }

    // Step 2: cooperative pump loop until our slot completes.
    for (;;) {
        auto locked = _wire_mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        auto& slot = _slots[slot_idx];
        if (!slot.done && _aborted.load(std::memory_order_acquire)) {
            slot.got_error = true;
            slot.error     = error::error_t::CLOSED;
            slot.done      = true;
        }
        if (slot.done) {
            const bool err           = slot.got_error;
            const auto err_code      = slot.error;
            const size_t out_len     = slot.resp_len;
            const bool terminal_seen = slot.terminal_seen;
            if (err && !terminal_seen) {
                quarantineStream(stream_id, seq);
            } else {
                // A terminal frame for this seq already passed on the
                // FIFO wire: no Data for this stream can still arrive.
                detachStream(stream_id);
            }
            if (!err && out_len > 0) {
                if (resp_out.data == nullptr || resp_out.size < out_len) {
                    releaseSlotLocked(slot_idx);
                    (void)_wire_mutex.unlock();
                    return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
                }
                ::memcpy(resp_out.data, slot.resp_buf, out_len);
            }
            releaseSlotLocked(slot_idx);
            (void)_wire_mutex.unlock();
            if (err) {
                return lhal::v2::make_unexpected(err_code);
            }
            return out_len;
        }

        const uint32_t now = static_cast<uint32_t>(lhal::v2::runtime::millis());
        if (activity != nullptr && tx_remaining != activity->remaining()) {
            tx_remaining          = activity->remaining();
            slot.last_liveness_ms = now;
        }
        if (_peer_liveness) {
            if (_liveness_ping_active && now - _last_concurrent_ping_ms >= session_timeout) {
                _liveness_ping_active = false;
            }
            // Silence detection uses the session bound alone (see
            // requestConcurrent); call_timeout only caps the whole call.
            if (static_cast<uint64_t>(now - slot.last_liveness_ms) >
                static_cast<uint64_t>(ping_interval_ms) + 2ull * session_timeout) {
                slot.got_error = true;
                slot.error     = error::error_t::TIMEOUT_ERROR;
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            if (now - start_ms > std::max(session_timeout, call_timeout)) {
                slot.got_error = true;
                slot.error     = error::error_t::TIMEOUT_ERROR;
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            if (!_liveness_ping_active && now - _last_concurrent_ping_ms >= ping_interval_ms) {
                const uint8_t pseq = nextSeq();
                if (_enc->writeFrame(frame::Kind::Ping, pseq, {}).has_value()) {
                    _liveness_ping_active    = true;
                    _liveness_ping_seq       = pseq;
                    _liveness_ping_gen       = ++_ping_gen;
                    _last_concurrent_ping_ms = now;
                }
            }
        } else if (now - start_ms > call_timeout) {
            slot.got_error = true;
            slot.error     = error::error_t::TIMEOUT_ERROR;
            slot.done      = true;
            (void)_wire_mutex.unlock();
            continue;
        }

        auto pumped = pumpWireOnce();
        if (!pumped.has_value()) {
            slot.got_error = true;
            slot.error     = pumped.error();
            slot.done      = true;
            (void)_wire_mutex.unlock();
            continue;
        }
        bool progressed = pumped.value();
        if (_peer_poll != nullptr) {
            _peer_poll(_peer_ctx);
            pumped = pumpWireOnce();
            if (!pumped.has_value()) {
                slot.got_error = true;
                slot.error     = pumped.error();
                slot.done      = true;
                (void)_wire_mutex.unlock();
                continue;
            }
            progressed = true;
        }

        if (_peer_liveness && _got_liveness_pong) {
            _got_liveness_pong     = false;
            const uint32_t pong_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
            for (size_t i = 0; i < kMaxInflight; ++i) {
                auto& s = _slots[i];
                if (!s.active || s.done) continue;
                s.last_liveness_ms = pong_ms;
                if (static_cast<int32_t>(_liveness_pong_gen - s.enqueued_ping_gen) > 0) {
                    bool still_active = false;
                    for (size_t j = 0; j < _liveness_pong_len; ++j) {
                        if (_liveness_pong_buf[j] == s.seq) {
                            still_active = true;
                            break;
                        }
                    }
                    if (!still_active) {
                        s.got_error = true;
                        s.error     = error::error_t::IO_ERROR;
                        s.done      = true;
                    }
                }
            }
        }
        if (activity != nullptr && tx_remaining != activity->remaining()) {
            tx_remaining          = activity->remaining();
            slot.last_liveness_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
        }
        const bool now_done = slot.done;
        (void)_wire_mutex.unlock();
        if (!now_done && !progressed) {
            idleWait();
        }
    }
}

void RemoteSession::quarantineStream(uint8_t stream_id, uint8_t seq)
{
    if (stream_id >= kMaxStreams) {
        return;
    }
    if (_last_awaited_seq_valid && seq == _last_awaited_seq && _last_awaited_terminal) {
        // The terminal frame for this request already passed through
        // onFrame: on the FIFO wire no Data for this stream can still be
        // in flight, so the id is reusable at once instead of waiting
        // out the insurance timer.
        detachStream(stream_id);
        return;
    }
    _enc->detach(stream_id);
    _dec->clearSink(stream_id);
    // _stream_used stays set — the id remains unavailable to
    // allocateStreamId() until this entry is released.
    _stream_quarantined |= (1u << stream_id);
    _quarantine[stream_id].seq      = seq;
    _quarantine[stream_id].start_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
}

result_t<void> RemoteSession::checkResponse()
{
    auto resp = lastResponse();
    // An empty or malformed response is a protocol violation, never success.
    return detail::decodeResponseStatus(resp);
}

uint8_t RemoteSession::allocateStreamId()
{
    sweepExpiredQuarantine();
    for (uint8_t i = 0; i < kMaxStreams; ++i) {
        if ((_stream_used & (1u << i)) == 0) {
            _stream_used |= (1u << i);
            return i;
        }
    }
    return 0xFF;
}

void RemoteSession::releaseQuarantineForSeq(uint8_t seq)
{
    for (uint8_t i = 0; i < kMaxStreams; ++i) {
        if ((_stream_quarantined & (1u << i)) != 0 && _quarantine[i].seq == seq) {
            _stream_quarantined &= ~(1u << i);
            _stream_used &= ~(1u << i);
        }
    }
}

void RemoteSession::sweepExpiredQuarantine()
{
    if (_stream_quarantined == 0) {
        return;
    }
    const uint32_t now = static_cast<uint32_t>(lhal::v2::runtime::millis());
    for (uint8_t i = 0; i < kMaxStreams; ++i) {
        if ((_stream_quarantined & (1u << i)) == 0) {
            continue;
        }
        // Same wraparound-safe unsigned-subtraction idiom as
        // awaitResponse()'s timeout check.
        if (static_cast<uint32_t>(now - _quarantine[i].start_ms) >= _config.stream_quarantine_ms) {
            _stream_quarantined &= ~(1u << i);
            _stream_used &= ~(1u << i);
        }
    }
}

void RemoteSession::clearAllQuarantine()
{
    _stream_used &= ~_stream_quarantined;
    _stream_quarantined = 0;
}

result_t<void> RemoteSession::pumpWire()
{
    auto pumped = pumpWireOnce();
    if (!pumped.has_value()) {
        return lhal::v2::make_unexpected(pumped.error());
    }
    return {};
}

result_t<bool> RemoteSession::pumpWireOnce()
{
    // Frames already queued (a Reset, a Request) go out first, and the read
    // right after them pushes them past a transport that holds writes
    // until its next read. Only then do the stream sources get encoded:
    // a source that fails cannot hold the queued frames back, and Data is
    // encoded against the credit the peer advertised in this read, not an
    // older count.
    _sent_after_read = false;
    auto queued      = drainTx();
    if (!queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    const size_t rx_before = _dec->receiveProgressTotal();
    auto decoded           = _dec->pump(*_wire_rx);
    if (!decoded.has_value()) {
        _event_protocol_error = false;
        return lhal::v2::make_unexpected(decoded.error());
    }
    if (_event_protocol_error) {
        _event_protocol_error = false;
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    _rx_count = decoded.value();
    sendCreditIfChanged();
    // Sends the Credit just queued and the Data the credit allows.
    auto sent = flushTxProgress();
    if (!sent.has_value()) {
        return lhal::v2::make_unexpected(sent.error());
    }
    _sent_after_read = sent.value();
    // A frame split across reads, or a payload a Sink took only in part,
    // completes no frame but is still progress.
    const bool received = _rx_count > 0 || _dec->receiveProgressTotal() != rx_before;
    return queued.value().accepted_bytes > 0 || received || sent.value();
}

result_t<void> RemoteSession::flushTx()
{
    auto flushed = flushTxProgress();
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    return {};
}

result_t<bool> RemoteSession::flushTxProgress()
{
    auto encoded = _enc->pump();
    if (!encoded.has_value()) {
        return lhal::v2::make_unexpected(encoded.error());
    }
    auto drained = drainTx();
    if (!drained.has_value()) {
        return lhal::v2::make_unexpected(drained.error());
    }
    return encoded.value() > 0 || drained.value().accepted_bytes > 0;
}

void RemoteSession::idleWait()
{
    _idle_waits.fetch_add(1, std::memory_order_relaxed);
#if LHAL_V2_SELECTED_VARIANT_RUNTIME != LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#if LHAL_FRAMEWORK_HAS_POSIX
    // A host thread sleeps briefly: long enough not to spin a core, short
    // next to one frame time at the usual baud rates.
    runtime::delayUs(200);
#else
    // On an RTOS a microsecond delay busy-waits; a 1 ms delay yields to
    // other tasks instead.
    runtime::delayMs(1);
#endif
#else
    lhal::v2::runtime::delayMs(1);
#endif
}

result_t<remote::detail::DrainProgress> RemoteSession::drainTx()
{
    return remote::detail::drainToSink(_enc->output(), *_wire_tx);
}

void RemoteSession::sendCreditIfChanged()
{
    _credit.pump(*_enc, *_dec);
}

result_t<void> RemoteSession::awaitResponse(uint8_t seq, frame::Kind want_kind, const data::LimitedSource* activity,
                                            uint32_t enqueued_ping_gen, uint32_t total_timeout_ms)
{
    _got_response           = false;
    _got_error              = false;
    _got_liveness_pong      = false;
    _awaiting_seq           = seq;
    _awaiting_active        = true;
    _awaiting_kind          = want_kind;
    _last_awaited_seq       = seq;
    _last_awaited_terminal  = false;
    _last_awaited_seq_valid = want_kind == frame::Kind::Response;
    struct ClearAwaiting {
        bool& active;
        ~ClearAwaiting()
        {
            active = false;
        }
    } clear_awaiting{_awaiting_active};
    const bool use_liveness         = _peer_liveness && want_kind == frame::Kind::Response;
    uint32_t last_progress          = static_cast<uint32_t>(lhal::v2::runtime::millis());
    const uint32_t start_ms         = last_progress;
    uint32_t last_ping_sent_ms      = last_progress;
    const uint32_t ping_interval_ms = _config.response_timeout_ms > 1 ? _config.response_timeout_ms / 2u : uint32_t{1};
    // Whole-call cap, independent of the silence deadline below: Pong or
    // stream progress refresh last_progress but never extend this bound.
    const uint32_t total_limit_ms =
        total_timeout_ms != 0 ? std::max(total_timeout_ms, _config.response_timeout_ms) : uint32_t{0};
    size_t tx_remaining = activity != nullptr ? activity->remaining() : 0;
    for (;;) {
        const uint32_t now = static_cast<uint32_t>(lhal::v2::runtime::millis());
        if (total_limit_ms != 0 && now - start_ms > total_limit_ms) {
            if (use_liveness) {
                _liveness_ping_active = false;
            }
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        // Silence deadline: one lost Pong is tolerated, so a liveness
        // peer gets one ping interval plus two response timeouts from the
        // last Pong (or stream progress) before the call fails.
        const uint64_t silence_limit_ms =
            use_liveness ? static_cast<uint64_t>(ping_interval_ms) + 2ull * _config.response_timeout_ms
                         : static_cast<uint64_t>(_config.response_timeout_ms);
        if (static_cast<uint64_t>(now - last_progress) > silence_limit_ms) {
            if (use_liveness) {
                _liveness_ping_active = false;
            }
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        if (use_liveness && _liveness_ping_active && now - last_ping_sent_ms >= _config.response_timeout_ms) {
            // This Ping's Pong is overdue; let the retry Ping below go
            // out instead of wedging monitoring for the rest of the call.
            _liveness_ping_active = false;
        }
        if (use_liveness && !_liveness_ping_active && now - last_ping_sent_ms >= ping_interval_ms) {
            const uint8_t pseq = nextSeq();
            if (_enc->writeFrame(frame::Kind::Ping, pseq, {}).has_value()) {
                _liveness_ping_active = true;
                _liveness_ping_seq    = pseq;
                _liveness_ping_gen    = ++_ping_gen;
                last_ping_sent_ms     = now;
            }
        }
        auto pumped = pumpWireOnce();
        if (!pumped.has_value()) {
            return lhal::v2::make_unexpected(pumped.error());
        }
        bool progressed = pumped.value();
        if (_peer_poll != nullptr) {
            // In-process peer: let it answer, then collect the answer in
            // the same iteration.
            _peer_poll(_peer_ctx);
            pumped = pumpWireOnce();
            if (!pumped.has_value()) {
                return lhal::v2::make_unexpected(pumped.error());
            }
            progressed = true;
        }
        if (_got_response || _got_error) {
            if (_sent_after_read) {
                // The pass that read the answer wrote again after its read
                // (a Credit, Data the answer's Credit released). One more
                // pass reads once more, which pushes those bytes past a
                // transport that holds writes until its next read.
                pumped = pumpWireOnce();
                if (!pumped.has_value()) {
                    return lhal::v2::make_unexpected(pumped.error());
                }
            }
            if (_got_response) {
                return {};
            }
            return lhal::v2::make_unexpected(_last_error);
        }
        if (use_liveness && _got_liveness_pong) {
            _got_liveness_pong = false;
            last_progress      = static_cast<uint32_t>(lhal::v2::runtime::millis());
            if (static_cast<int32_t>(_liveness_pong_gen - enqueued_ping_gen) > 0) {
                bool still_active = false;
                for (size_t i = 0; i < _liveness_pong_len; ++i) {
                    if (_liveness_pong_buf[i] == seq) {
                        still_active = true;
                        break;
                    }
                }
                if (!still_active) {
                    // Peer processed a Ping enqueued after this Request and no
                    // longer holds seq, nor did a terminal frame precede the
                    // Pong: request or response was lost (ambiguous outcome).
                    return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
                }
            }
        }
        if (activity != nullptr && tx_remaining != activity->remaining()) {
            tx_remaining  = activity->remaining();
            last_progress = static_cast<uint32_t>(lhal::v2::runtime::millis());
        }
        if (!progressed) {
            // Neither side moved. The host transports read without waiting,
            // so pause briefly instead of spinning on an empty wire.
            idleWait();
        }
    }
}

void RemoteSession::frameHandlerThunk(void* ctx, const frame::View& view)
{
    static_cast<RemoteSession*>(ctx)->onFrame(view);
}

void RemoteSession::staleDataThunk(void* ctx, uint8_t stream_id)
{
    static_cast<RemoteSession*>(ctx)->onStaleData(stream_id);
}

void RemoteSession::onStaleData(uint8_t stream_id)
{
    // Only meaningful for a stream_id currently in quarantine — a Data
    // frame the decoder had nowhere to route for any other id (e.g. a
    // tx-only transfer's rx side, which legitimately has no Sink) is not
    // evidence of anything and must not perturb the quarantine table.
    if (stream_id >= kMaxStreams || (_stream_quarantined & (1u << stream_id)) == 0) {
        return;
    }
    // Mirrors the server's own inactivity semantics (see
    // Config::stream_quarantine_ms): the peer is still producing for this
    // id, so the insurance timer must not expire out from under it.
    _quarantine[stream_id].start_ms = static_cast<uint32_t>(lhal::v2::runtime::millis());
}

void RemoteSession::onFrame(const frame::View& view)
{
    // A quarantined stream_id is released by the first Response/Control
    // this session observes that carries the same seq as the request that
    // triggered the quarantine (the wire is FIFO, so no more Data for that
    // id can still be in flight once its terminal frame has arrived). This
    // must fire regardless of whether `view` matches the *current*
    // awaitResponse() target — both a mismatched frame seen while awaiting
    // a later request, and a frame seen only via poll() with no pending
    // await, are valid release points.
    if (_stream_quarantined != 0 && (view.kind == frame::Kind::Response || view.kind == frame::Kind::Control)) {
        releaseQuarantineForSeq(view.b3);
    }
    switch (view.kind) {
        case frame::Kind::Response:
            for (size_t i = 0; i < kMaxInflight; ++i) {
                auto& s = _slots[i];
                if (s.active && !s.done && s.seq == view.b3) {
                    s.terminal_seen = true;
                    if (view.payload.size <= sizeof(s.resp_buf)) {
                        s.resp_len = view.payload.size;
                        if (view.payload.size > 0) {
                            ::memcpy(s.resp_buf, view.payload.data, view.payload.size);
                        }
                        s.done = true;
                    }
                    return;
                }
            }
            if (_awaiting_active && view.b3 == _awaiting_seq && view.kind == _awaiting_kind) {
                _last_awaited_terminal = true;
                if (view.payload.size <= sizeof(_resp_buf)) {
                    _resp_len = view.payload.size;
                    if (view.payload.size > 0) {
                        ::memcpy(_resp_buf, view.payload.data, view.payload.size);
                    }
                    _got_response = true;
                }
            }
            break;
        case frame::Kind::HelloResp:
            if (_awaiting_active && view.b3 == _awaiting_seq && view.kind == _awaiting_kind) {
                if (view.payload.size <= sizeof(_resp_buf)) {
                    _resp_len = view.payload.size;
                    if (view.payload.size > 0) {
                        ::memcpy(_resp_buf, view.payload.data, view.payload.size);
                    }
                    _got_response = true;
                }
            }
            break;
        case frame::Kind::Pong:
            if (_liveness_ping_active && view.b3 == _liveness_ping_seq) {
                _liveness_ping_active = false;
                _got_liveness_pong    = true;
                _liveness_pong_gen    = _liveness_ping_gen;
                _liveness_pong_len    = std::min(view.payload.size, sizeof(_liveness_pong_buf));
                if (_liveness_pong_len > 0) {
                    ::memcpy(_liveness_pong_buf, view.payload.data, _liveness_pong_len);
                }
            }
            if (_awaiting_active && view.b3 == _awaiting_seq && view.kind == _awaiting_kind) {
                if (view.payload.size <= sizeof(_resp_buf)) {
                    _resp_len = view.payload.size;
                    if (view.payload.size > 0) {
                        ::memcpy(_resp_buf, view.payload.data, view.payload.size);
                    }
                    _got_response = true;
                }
            }
            break;
        case frame::Kind::Control:
            if (view.payload.size >= 1) {
                // Only the request this terminal frame belongs to may
                // adopt its error: a foreign seq's Control arriving in
                // the same pump batch must not rewrite the awaited
                // request's _last_error.
                const auto mapped = mapRemoteError(static_cast<int8_t>(view.payload.data[0]));
                for (size_t i = 0; i < kMaxInflight; ++i) {
                    auto& s = _slots[i];
                    if (s.active && !s.done && s.seq == view.b3) {
                        s.got_error     = true;
                        s.error         = mapped;
                        s.terminal_seen = true;
                        s.done          = true;
                        return;
                    }
                }
                if (_awaiting_active && view.b3 == _awaiting_seq) {
                    _last_error            = mapped;
                    _got_error             = true;
                    _last_awaited_terminal = true;
                }
            }
            break;
        case frame::Kind::Event:
            if (!EventDecoder::decode(view.payload, nullptr, nullptr).has_value()) {
                _event_protocol_error = true;
                break;
            }
            if (_event_fn != nullptr) {
                _event_fn(_event_ctx, view.b3, view.payload);
            }
            break;
        case frame::Kind::Credit:
            detail::applyCredit(*_enc, view);
            break;
        default:
            break;
    }
}

}  // namespace lhal::v2::remote

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_SESSION_INL_
