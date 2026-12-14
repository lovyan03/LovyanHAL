// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_HANDLER_INL_
#define LHAL_REMOTE_SERVER_HANDLER_INL_

#include <lhal/v2/hal/runtime/runtime.hpp>
#include "lhal/v2/hal/remote/server_handler.hpp"

#include "lhal/v2/hal/diag.hpp"

#include <cstring>

namespace lhal::v2::remote {

result_t<void> RemoteServerHandler::resetConnection()
{
    if (_workers != nullptr && _workers->running()) {
        _epoch = _workers->advanceEpoch();
    }
    clearActiveSeqs();
    if (server != nullptr) {
        const bool need_lock = _workers != nullptr && _workers->running();
        if (need_lock) {
            auto locked = lockWireExclusive();
            if (!locked.has_value()) {
                return lhal::v2::make_unexpected(locked.error());
            }
            server->abortPendingStream();
            result_t<void> released = pool != nullptr ? pool->releaseAll() : result_t<void>{};
            server->unlockExclusive();
            return released;
        }
        server->abortPendingStream();
    }
    if (pool != nullptr) {
        return pool->releaseAll();
    }
    return {};
}

// Keep Hello's temporary capability buffers off the Request stack, which
// also holds the active bus transfer and its driver call chain.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#elif defined(_MSC_VER)
__declspec(noinline)
#endif
result_t<void>
RemoteServerHandler::handleHello(uint8_t seq, data::MuxFrameEncoder& enc)
{
    LHAL_DIAG("hello reset gpio=%d pool=%d", gpio != nullptr, pool != nullptr);
    if (!workerWorkOutstanding()) {
        _pending_reset_after_epoch = false;
        (void)resetConnection();
    } else {
        // Defer pool->releaseAll() until queued and active work from the old
        // epoch returns so we never free a bus before it observes cancellation.
        _pending_reset_after_epoch = true;
    }
    clearGpioSubscriptions();
    clearGpioMonitorMasks();
    clearGpioSnapshot();

    // HelloResp: [proto_ver][flags][n]([bus_kind][bus_id])*n [gpio_port][gpio_pin:u16]?
    // (spec/design/remote.md §hello). n mirrors the server's statically
    // registered bus capabilities; the host decodes with decodeHelloCaps.
    // Worst-case fixed section: [ver][flags][n] + 2 bytes per
    // capability + [gpio_port][gpio_pin:u16]. The extension envelope
    // below is bounds-checked dynamically; this section is not.
    static_assert(3 + 2 * Capabilities::kMaxEntries + 3 <= frame::kMaxPayload,
                  "HelloResp fixed section must fit kMaxPayload at kMaxEntries capabilities");
    uint8_t hello_body[frame::kMaxPayload];
    // The structured extension flag is owned by the encoder below; do not
    // let an application advertise it without the corresponding body.
    uint8_t flags = static_cast<uint8_t>(hello_flags & ~(kHelloFlagBusCapabilities | kHelloFlagWaitAndOutcome));
    if (pool != nullptr) {
        flags |= kHelloFlagBusCreate;
    }
    if (gpio != nullptr) {
        flags |= kHelloFlagGpio;
    }
    hello_body[0] = kProtocolVersion;
    hello_body[1] = flags;

    size_t cap_count = server != nullptr ? server->capabilityCount() : 0;
    if (cap_count > Capabilities::kMaxEntries) {
        cap_count = Capabilities::kMaxEntries;
    }
    hello_body[2]    = static_cast<uint8_t>(cap_count);
    size_t hello_len = 3;
    for (size_t i = 0; i < cap_count; ++i) {
        const auto entry          = server->capabilityAt(i);
        hello_body[hello_len]     = static_cast<uint8_t>(entry.kind);
        hello_body[hello_len + 1] = entry.bus_id;
        hello_len += 2;
    }
    if (gpio != nullptr) {
        uint16_t pin_cnt          = gpio->getPinCount();
        hello_body[hello_len]     = gpio->getPortCount();
        hello_body[hello_len + 1] = static_cast<uint8_t>(pin_cnt & 0xFFu);
        hello_body[hello_len + 2] = static_cast<uint8_t>((pin_cnt >> 8) & 0xFFu);
        hello_len += 3;
    }

    // Protocol 3 always carries the server interval ceiling. Keep
    // this required TLV even if optional instance records do not fit.
    const size_t envelope_len_pos = hello_len++;
    if (server != nullptr) {
        hello_body[hello_len++] = kHelloExtensionWaitAndOutcome;
        hello_body[hello_len++] = 4;
        detail::bus_capabilities_wire::putU32LE(hello_body + hello_len,
                                                bus::detail::waitMilliseconds(server->accessWaitLimit()));
        hello_len += 4;
        flags |= kHelloFlagWaitAndOutcome;
    }
    if ((worker_count >= 1 || advertise_liveness) && hello_len + 5 <= sizeof(hello_body) &&
        hello_len + 5 - envelope_len_pos - 1 <= 255) {
        const uint8_t reported_workers  = worker_count >= 1 ? worker_count : uint8_t{1};
        const uint8_t reported_inflight = max_inflight >= 1 ? max_inflight : uint8_t{1};
        uint8_t liveness_flags          = kLivenessFlagSeqList;
        if (reported_workers >= 2 || reported_inflight >= 2) {
            liveness_flags |= kLivenessFlagConcurrent;
        }
        hello_body[hello_len++] = kHelloExtensionLiveness;
        hello_body[hello_len++] = 3;
        hello_body[hello_len++] = liveness_flags;
        hello_body[hello_len++] = reported_workers;
        hello_body[hello_len++] = reported_inflight;
    }
    const size_t capability_start = hello_len;
    if (cap_count != 0 && hello_len + 3 <= sizeof(hello_body)) {
        hello_body[hello_len++]  = kHelloExtensionBusCapabilities;
        const size_t tlv_len_pos = hello_len++;
        hello_body[hello_len++]  = static_cast<uint8_t>(cap_count);
        bool encoded_all         = true;
        for (size_t i = 0; i < cap_count; ++i) {
            const auto entry = server->capabilityAt(i);
            uint8_t record[detail::kBusCapabilitiesWireMaxKnownRecordSize];
            auto encoded =
                detail::encodeBusCapabilitiesWire(entry.capabilities, {record, sizeof(record)}, entry.i2c_stall_limit);
            if (!encoded.has_value() || encoded.value() > 255 || encoded.value() + 3 > sizeof(hello_body) - hello_len) {
                encoded_all = false;
                break;
            }
            hello_body[hello_len++] = static_cast<uint8_t>(entry.kind);
            hello_body[hello_len++] = entry.bus_id;
            hello_body[hello_len++] = static_cast<uint8_t>(encoded.value());
            ::memcpy(hello_body + hello_len, record, encoded.value());
            hello_len += encoded.value();
        }
        const size_t tlv_len = hello_len - tlv_len_pos - 1;
        if (!encoded_all || tlv_len > 255 || hello_len - envelope_len_pos - 1 > 255) {
            hello_len = capability_start;
        } else {
            hello_body[tlv_len_pos] = static_cast<uint8_t>(tlv_len);
            flags |= kHelloFlagBusCapabilities;
        }
    }
    hello_body[envelope_len_pos] = static_cast<uint8_t>(hello_len - envelope_len_pos - 1);
    hello_body[1]                = flags;
    if (auto queued = enc.writeFrame(frame::Kind::HelloResp, seq, {hello_body, hello_len}); !queued.has_value()) {
        LHAL_DIAG("hello response dropped, encoder full seq=%u", static_cast<unsigned>(seq));
        return lhal::v2::make_unexpected(queued.error());
    }
    return {};
}

result_t<void> RemoteServerHandler::handler(void* ctx, frame::Kind kind, uint8_t seq, data::ConstDataSpan payload,
                                            data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec)
{
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr) {
        return writeError(enc, seq, error::error_t::INVALID_STATE);
    }

    switch (kind) {
        case frame::Kind::Control:
            // Reset is fire-and-forget per spec/design/remote.md §Control:
            // "host API は応答を待たない" — the host never reads this Response
            // or otherwise observes whether a restart actually happened, so a
            // platform that cannot restart itself writing this same success
            // Response and simply not restarting is within contract (already
            // the case for posix hosts, which have never called esp_restart
            // here either; RP2040/SAMD51 now share that same behavior).
            if (!enc.writeFrame(frame::Kind::Response, seq, {}).has_value()) {
                // Fire-and-forget (see above): the host never reads this
                // Response, so a saturated encoder only costs a breadcrumb.
                LHAL_DIAG("control response dropped, encoder full seq=%u", static_cast<unsigned>(seq));
            }
#if defined(ESP_PLATFORM)
            // ESPIDF and arduino-esp32 both resolve to ESP_PLATFORM here;
            // other Arduino cores (RP2040 / SAMD51) have no FreeRTOS/esp_restart
            // and fall through to the plain `return {}` below, same as posix.
            vTaskDelay(pdMS_TO_TICKS(50));
            LHAL_DIAG("restart requested seq=%u", static_cast<unsigned>(seq));
            esp_restart();
#endif
            return {};

        case frame::Kind::Ping: {
            uint8_t active_seqs[128];
            const size_t n = h->encodeActiveSeqs(active_seqs, sizeof(active_seqs));
            if (auto queued = enc.writeFrame(frame::Kind::Pong, seq, {active_seqs, n}); !queued.has_value()) {
                LHAL_DIAG("pong dropped, encoder full seq=%u", static_cast<unsigned>(seq));
                return lhal::v2::make_unexpected(queued.error());
            }
            return {};
        }

        case frame::Kind::HelloReq:
            if (h->_workers != nullptr && h->_workers->running()) {
                h->_epoch = h->_workers->advanceEpoch();
            } else {
                ++h->_epoch;
            }
            h->clearActiveSeqs();
            return h->handleHello(seq, enc);

        case frame::Kind::Request: {
            if (h->server == nullptr) {
                return writeError(enc, seq, error::error_t::INVALID_STATE);
            }
            const bool wants_response = (seq & 0x80) == 0;
            auto rejectRequest        = [&](error::error_t code) -> result_t<void> {
                if (!wants_response) {
                    return {};
                }
                const auto response = h->server->_scratch.first(frame::kMaxPayload);
                data::MemorySink sink{response};
                ResponseEncoder response_encoder;
                const auto outcome = bus::TransferResult<void>::failure(code, bus::EndState::NotRun);
                auto encoded       = response_encoder.encode(sink, code, 0, &outcome);
                if (!encoded.has_value()) {
                    return lhal::v2::make_unexpected(encoded.error());
                }
                return enc.writeFrame(frame::Kind::Response, seq, {response.data, sink.written()});
            };
            if (payload.size < 1 || payload.data == nullptr) {
                return rejectRequest(error::error_t::PROTOCOL_ERROR);
            }
            const uint8_t request_flags = payload.data[0];
            if ((request_flags & static_cast<uint8_t>(~kReqFlagHasWait)) != 0) {
                return rejectRequest(error::error_t::PROTOCOL_ERROR);
            }
            size_t envelope_size = 1;
            bus::Wait request_wait{h->server->accessWaitLimit()};
            if ((request_flags & kReqFlagHasWait) != 0) {
                if (payload.size < 5) {
                    return rejectRequest(error::error_t::PROTOCOL_ERROR);
                }
                uint32_t wait_us =
                    static_cast<uint32_t>(payload.data[1]) | (static_cast<uint32_t>(payload.data[2]) << 8) |
                    (static_cast<uint32_t>(payload.data[3]) << 16) | (static_cast<uint32_t>(payload.data[4]) << 24);
                const uint64_t limit_us = h->server->accessWaitLimit().microseconds();
                if (wait_us > limit_us) {
                    wait_us = static_cast<uint32_t>(limit_us);
                }
                request_wait  = bus::Wait{bus::WaitFor::us(wait_us)};
                envelope_size = 5;
            }
            const data::ConstDataSpan script{payload.data + envelope_size, payload.size - envelope_size};
            const uint64_t request_received_us = service::sharedNowUs();
            // A reset deferred by Hello must land before this session's
            // first request registers its seq, enqueues worker work, or
            // creates a bus: resetConnection() releases every dynamic bus
            // and clears active seqs, so running it later (from poll)
            // would destroy resources this session already owns.
            if (auto reset = h->applyPendingReset(); !reset.has_value()) {
                if (wants_response) {
                    return writeError(enc, seq, reset.error());
                }
                return {};
            }
            if (wants_response) {
                h->registerActiveSeq(seq);
            }
            if (h->_workers != nullptr && h->_workers->running() && !h->server->shouldRunOnWireThread(script)) {
                auto queued =
                    h->_workers->enqueuePayload(h->_epoch, seq, wants_response, script, request_wait.microseconds(),
                                                request_received_us, h->server->scriptOrderKey(script));
                if (!queued.has_value()) {
                    if (wants_response) {
                        auto err_sent = writeError(enc, seq, queued.error());
                        // Unregister regardless: the work item was never
                        // accepted, so keeping seq active would stall host.
                        h->unregisterActiveSeq(seq);
                        return err_sent;
                    }
                    return {};
                }
                return {};
            }
            const bool need_server_lock = h->_workers != nullptr && h->_workers->running();
            if (need_server_lock) {
                auto locked = h->lockWireExclusive();
                if (!locked.has_value()) {
                    if (wants_response) {
                        h->unregisterActiveSeq(seq);
                        return writeError(enc, seq, locked.error());
                    }
                    return {};
                }
            }
            struct ServerUnlockGuard {
                Server* srv;
                bool active;
                ~ServerUnlockGuard()
                {
                    if (active) srv->unlockExclusive();
                }
            } server_unlock{h->server, need_server_lock};
            h->clearGpioSnapshot();
            h->server->beginFrameRequest(seq, enc, dec);
            // The caller provides response storage so the bus runs without
            // a frame-sized buffer on its task stack.
            const auto scratch = h->server->_scratch.first(frame::kMaxPayload);
            data::MemorySink resp_sink{scratch};
            auto status         = h->server->processScript(script, resp_sink, request_wait, request_received_us);
            const bool deferred = h->server->responseDeferred();
            h->server->endFrameRequest();

            if (status.has_value() && (deferred || !wants_response)) {
                // A deferred terminal Response owns the final encoder slot.
                // Its snapshot remains best-effort and must not consume that
                // reservation. Fire-and-forget requests have no such frame.
                const bool response_slot_available = enc.output().blockCount() + 1 < data::BlockSource::kMaxBlocks;
                auto snapshot =
                    (!deferred || response_slot_available) ? h->writeGpioSnapshotEvent(enc) : result_t<void>{};
                h->clearGpioSnapshot();
                // Best-effort in this branch too: whether the response
                // is deferred or was never requested (NORESP), failing
                // the whole handler for a snapshot write would let the
                // adapter latch the error and suppress the rest of the
                // pump batch even though the script itself succeeded.
                (void)snapshot;
            } else if (!status.has_value()) {
                h->clearGpioSnapshot();
            }

            if (deferred) {
                return {};
            }
            if (!wants_response) {
                return {};
            }
            if (!status.has_value()) {
                auto err_sent = writeError(enc, seq, status.error());
                // Unregister even when the error frame could not be
                // written: this synchronous attempt is the only one, and
                // keeping the seq active would make every later Pong
                // vouch for a response that will never arrive.
                h->unregisterActiveSeq(seq);
                return err_sent;
            }
            auto response = h->writeGpioSnapshotThenResponse(enc, seq, {scratch.data, resp_sink.written()});
            h->clearGpioSnapshot();
            h->unregisterActiveSeq(seq);
            return response;
        }

        default:
            return {};
    }
}

result_t<void> RemoteServerHandler::gpioSubscribe(void* ctx, bool subscribe, const types::gpio_number_t* pins,
                                                  size_t count)
{
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr || h->gpio_group == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (count == 0) {
        if (!subscribe) {
            h->clearGpioSubscriptions();
        }
        return {};
    }

    if (!subscribe) {
        for (size_t i = 0; i < count; ++i) {
            h->removeGpioSubscription(pins[i]);
        }
        return {};
    }

    PendingGpioBit new_bits[kMaxGpioSubscriptions];
    size_t needed_bits  = 0;
    size_t needed_ports = 0;
    for (size_t i = 0; i < count; ++i) {
        GpioPinRef ref;
        if (!h->resolveGpioPin(pins[i], ref)) {
            continue;
        }
        auto* sub = h->findGpioSubscription(ref.slot, ref.port_index);
        if (sub != nullptr && (sub->subscribed_mask & ref.bit_mask) != 0) {
            continue;
        }
        if (h->hasPendingGpioBit(new_bits, needed_bits, ref.slot, ref.port_index, ref.bit_mask)) {
            continue;
        }
        if (needed_bits >= kMaxGpioSubscriptions) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        if (sub == nullptr && !h->hasPendingGpioPort(new_bits, needed_bits, ref.slot, ref.port_index)) {
            ++needed_ports;
        }
        new_bits[needed_bits++] = PendingGpioBit{ref.slot, ref.port_index, ref.bit_mask};
    }
    if (needed_bits > h->freeGpioSubscriptionCount() || needed_ports > h->freeGpioSubscriptionPortCount()) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    for (size_t i = 0; i < count; ++i) {
        GpioPinRef ref;
        if (!h->resolveGpioPin(pins[i], ref)) {
            continue;
        }
        auto* sub     = h->findGpioSubscription(ref.slot, ref.port_index);
        uint32_t now  = 0;
        bool have_now = false;
        if (sub == nullptr) {
            now      = ref.pa.port->readPort() & ~ref.pa.deny_mask;
            have_now = true;
            sub      = h->firstFreeGpioSubscription();
            if (sub != nullptr) {
                sub->slot            = ref.slot;
                sub->port_index      = ref.port_index;
                sub->subscribed_mask = 0;
                sub->last_value      = now;
                sub->used            = true;
            }
        }
        if (sub == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        const uint32_t new_mask = ref.bit_mask & ~sub->subscribed_mask;
        if (!have_now) {
            now = ref.pa.port->readPort() & ~ref.pa.deny_mask;
        }
        if (new_mask != 0) {
            sub->last_value = (sub->last_value & ~new_mask) | (now & new_mask);
            sub->subscribed_mask |= ref.bit_mask;
        }
        auto snap = h->appendGpioSnapshot(ref.pin, (now & ref.bit_mask) != 0);
        if (!snap.has_value()) {
            return lhal::v2::make_unexpected(snap.error());
        }
    }
    return {};
}

result_t<void> RemoteServerHandler::gpioModeSet(void* ctx, types::gpio_number_t pin, types::gpio_mode_t mode)
{
    (void)mode;
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    types::gpio_slot_t slot = 0;
    uint8_t port_index      = 0;
    uint32_t bit_mask       = 0;
    if (!h->decodeGpioPin(pin, slot, port_index, bit_mask)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    auto* mon = h->findGpioMonitorMask(slot, port_index);
    if (mon == nullptr) {
        mon = h->firstFreeGpioMonitorMask();
        if (mon == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        mon->slot       = slot;
        mon->port_index = port_index;
        mon->mask       = 0;
        mon->used       = true;
    }
    mon->mask |= bit_mask;
    return {};
}

void RemoteServerHandler::gpioPinsClaimed(void* ctx, const types::gpio_number_t* pins, size_t count)
{
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr || (pins == nullptr && count != 0)) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        types::gpio_slot_t slot = 0;
        uint8_t port_index      = 0;
        uint32_t bit_mask       = 0;
        if (!h->decodeGpioPin(pins[i], slot, port_index, bit_mask)) {
            continue;
        }
        auto* mon = h->findGpioMonitorMask(slot, port_index);
        if (mon == nullptr) {
            continue;
        }
        mon->mask &= ~bit_mask;
        if (mon->mask == 0) {
            *mon = GpioMonitorMask{};
        }
    }
}

result_t<void> RemoteServerHandler::startWorkers(uint8_t count, uint8_t inflight, uint32_t stack_bytes)
{
    if (count == 0) {
        stopWorkers();
        return {};
    }
    if (!RemoteServerWorkerPool::isSupported()) {
        worker_count = 0;
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_workers == nullptr) {
        _workers = std::make_unique<RemoteServerWorkerPool>();
    }
    auto started = _workers->start(count, &RemoteServerHandler::executeWorkThunk, this, stack_bytes);
    if (!started.has_value()) {
        _workers.reset();
        worker_count = 0;
        return started;
    }
    worker_count = count;
    max_inflight = inflight >= 1 ? inflight : uint8_t{1};
    _epoch       = _workers->epoch();
    return {};
}

void RemoteServerHandler::stopWorkers()
{
    if (_workers != nullptr) {
        _workers->stop();
        _workers.reset();
    }
    worker_count               = 0;
    _pending_reset_after_epoch = false;
    clearActiveSeqs();
}

bool RemoteServerHandler::workerWorkOutstanding() const
{
    return _workers != nullptr && _workers->running() && _workers->outstandingWorkCount() != 0;
}

result_t<void> RemoteServerHandler::applyPendingReset()
{
    if (!_pending_reset_after_epoch) {
        return {};
    }
    // Clear first: resetConnection() already advanced the epoch and cleared
    // active seqs even if taking the wire lock then fails, so retrying on
    // the next request could not restore the old session either way.
    _pending_reset_after_epoch = false;
    return resetConnection();
}

result_t<void> RemoteServerHandler::lockWireExclusive()
{
    if (server == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Do not hold Server::_server_mutex here. A queued worker may need that
    // mutex in processScriptConcurrent's serialized fallback before it can
    // finish and leave this fence.
    while (workerWorkOutstanding()) {
        runtime::delayMs(1);
    }
    // The adapter dispatches frame handlers serially on its wire task, which
    // is the only enqueue producer. No new worker item can enter between the
    // zero observation above and acquiring the Server lock here.
    return server->lockExclusive();
}

void RemoteServerHandler::executeWorkThunk(void* ctx, uint8_t, const RemoteServerWorkerPool::WorkItem& work,
                                           RemoteServerWorkerPool::DoneItem& done)
{
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr || h->server == nullptr || h->_workers == nullptr) {
        done.status = error::error_t::INVALID_STATE;
        return;
    }
    if (work.epoch != h->_workers->epoch()) {
        done.wants_response = false;
        return;
    }
    data::MemorySink resp_sink{done.resp, sizeof(done.resp)};
    auto status = h->server->processScriptConcurrent({work.payload, work.payload_len}, resp_sink,
                                                     bus::Wait{bus::WaitFor::us(work.wait_us)}, work.received_us);
    if (work.epoch != h->_workers->epoch()) {
        done.wants_response = false;
        return;
    }
    if (!status.has_value()) {
        done.status = status.error();
    } else {
        done.status   = error::error_t::OK;
        done.resp_len = resp_sink.written();
    }
}

result_t<void> RemoteServerHandler::drainWorkerCompletions(data::MuxFrameEncoder& enc)
{
    if (_workers == nullptr || !_workers->running()) {
        return {};
    }
    while (const auto* done = _workers->peekDone()) {
        if (done->epoch != _epoch || !done->wants_response) {
            _workers->consumeDone();
            continue;
        }
        if (enc.output().blockCount() + 1 >= data::BlockSource::kMaxBlocks) {
            break;
        }
        result_t<void> sent;
        if (error::isError(done->status)) {
            sent = writeError(enc, done->seq, done->status);
        } else {
            sent = enc.writeFrame(frame::Kind::Response, done->seq, {done->resp, done->resp_len});
        }
        if (!sent.has_value()) {
            return sent;
        }
        const uint8_t seq = done->seq;
        _workers->consumeDone();
        unregisterActiveSeq(seq);
    }
    return {};
}

result_t<void> RemoteServerHandler::poll(void* ctx, data::MuxFrameEncoder& enc)
{
    auto* h = static_cast<RemoteServerHandler*>(ctx);
    if (h == nullptr) {
        return {};
    }
    if (h->_pending_reset_after_epoch && !h->workerWorkOutstanding()) {
        (void)h->applyPendingReset();
    }
    auto drained = h->drainWorkerCompletions(enc);
    if (!drained.has_value()) {
        return lhal::v2::make_unexpected(drained.error());
    }
    const bool workers_on = h->_workers != nullptr && h->_workers->running();
    // While a Hello reset is still deferred, pending streams belong to the
    // old session: do not service them, or their deferred Response would
    // be emitted into the new session. New streams cannot exist yet
    // because the Request path applies the pending reset first.
    if (h->server != nullptr && !h->_pending_reset_after_epoch &&
        (!workers_on || h->server->hasPendingStreams() || h->server->hasCompletedDeferredSeq())) {
        if (workers_on) {
            auto locked = h->server->lockExclusive();
            if (!locked.has_value()) {
                return lhal::v2::make_unexpected(locked.error());
            }
        }
        struct PollUnlockGuard {
            Server* srv;
            bool active;
            ~PollUnlockGuard()
            {
                if (active) srv->unlockExclusive();
            }
        } poll_unlock{h->server, workers_on};
        auto stream      = h->server->poll(enc, static_cast<uint32_t>(lhal::v2::runtime::millis()));
        uint8_t done_seq = 0;
        while (h->server->takeCompletedDeferredSeq(done_seq)) {
            h->unregisterActiveSeq(done_seq);
        }
        if (!stream.has_value()) {
            return lhal::v2::make_unexpected(stream.error());
        }
        if (h->server->hasPendingStreams()) {
            // Best-effort GPIO events yield while a request still owes its
            // terminal Response.
            return {};
        }
    }
    if (h->gpio_group == nullptr) {
        return {};
    }

    types::gpio_number_t changed_pins[kMaxGpioSubscriptions];
    bool changed_levels[kMaxGpioSubscriptions];
    GpioSubscription* changed_subs[kMaxGpioSubscriptionPorts];
    uint32_t changed_values[kMaxGpioSubscriptionPorts];
    size_t changed_count     = 0;
    size_t changed_sub_count = 0;

    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        auto& sub = h->gpio_subscriptions[i];
        if (!sub.used || sub.subscribed_mask == 0) {
            continue;
        }
        auto pa = h->gpio_group->getPort(sub.slot, sub.port_index);
        if (!pa.has_value()) {
            sub = GpioSubscription{};
            continue;
        }
        const uint32_t value        = pa.value().port->readPort() & ~pa.value().deny_mask;
        auto* mon                   = h->findGpioMonitorMask(sub.slot, sub.port_index);
        const uint32_t monitor_mask = mon != nullptr ? mon->mask : 0;
        const uint32_t changed_mask = (value ^ sub.last_value) & sub.subscribed_mask & monitor_mask;
        if (changed_mask == 0) {
            sub.last_value = value;
            continue;
        }
        if (changed_sub_count >= kMaxGpioSubscriptionPorts) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        changed_subs[changed_sub_count]     = &sub;
        changed_values[changed_sub_count++] = value;
        for (uint8_t bit = 0; bit < 32; ++bit) {
            const uint32_t mask = 1u << bit;
            if ((changed_mask & mask) == 0) {
                continue;
            }
            if (changed_count >= kMaxGpioSubscriptions) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
            const gpio::IGPIO* device_gpio = h->gpio_group->getGPIO(sub.slot);
            types::gpio_local_pin_t local;
            if (device_gpio == nullptr || !device_gpio->localPinForLocation(sub.port_index, bit, &local)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            changed_pins[changed_count]   = types::makeGpioNumber(sub.slot, local);
            changed_levels[changed_count] = (value & mask) != 0;
            ++changed_count;
        }
    }

    if (changed_count == 0) {
        return {};
    }

    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    auto r = EventEncoder::gpioState(script, changed_pins, changed_levels, changed_count);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    if (auto queued = enc.writeFrame(frame::Kind::Event, h->gpio_event_seq, {script_buf, script.written()});
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    ++h->gpio_event_seq;
    for (size_t i = 0; i < changed_sub_count; ++i) {
        changed_subs[i]->last_value = changed_values[i];
    }
    return {};
}

void RemoteServerHandler::clearGpioSubscriptions()
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        gpio_subscriptions[i] = GpioSubscription{};
    }
    gpio_event_seq = 0;
}

void RemoteServerHandler::clearGpioMonitorMasks()
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        gpio_monitor_masks[i] = GpioMonitorMask{};
    }
}

void RemoteServerHandler::clearGpioSnapshot()
{
    gpio_snapshot_count = 0;
}

result_t<void> RemoteServerHandler::appendGpioSnapshot(types::gpio_number_t pin, bool level)
{
    for (size_t i = 0; i < gpio_snapshot_count; ++i) {
        if (gpio_snapshot_pins[i] == pin) {
            gpio_snapshot_levels[i] = level;
            return {};
        }
    }
    if (gpio_snapshot_count >= kMaxGpioSubscriptions) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    gpio_snapshot_pins[gpio_snapshot_count]   = pin;
    gpio_snapshot_levels[gpio_snapshot_count] = level;
    ++gpio_snapshot_count;
    return {};
}

result_t<void> RemoteServerHandler::writeGpioSnapshotEvent(data::MuxFrameEncoder& enc)
{
    if (gpio_snapshot_count == 0) {
        return {};
    }
    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    auto r = EventEncoder::gpioState(script, gpio_snapshot_pins, gpio_snapshot_levels, gpio_snapshot_count);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    if (auto queued = enc.writeFrame(frame::Kind::Event, gpio_event_seq, {script_buf, script.written()});
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    ++gpio_event_seq;
    return {};
}

result_t<void> RemoteServerHandler::writeGpioSnapshotThenResponse(data::MuxFrameEncoder& enc, uint8_t seq,
                                                                  data::ConstDataSpan response)
{
    if (gpio_snapshot_count == 0) {
        if (auto queued = enc.writeFrame(frame::Kind::Response, seq, response); !queued.has_value()) {
            return lhal::v2::make_unexpected(queued.error());
        }
        return {};
    }

    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    auto r = EventEncoder::gpioState(script, gpio_snapshot_pins, gpio_snapshot_levels, gpio_snapshot_count);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }

    bool event_written = false;
    if (auto queued =
            enc.writeFrameWithOptionalPrefix(frame::Kind::Event, gpio_event_seq, {script_buf, script.written()},
                                             frame::Kind::Response, seq, response, &event_written);
        !queued.has_value()) {
        return lhal::v2::make_unexpected(queued.error());
    }
    if (event_written) {
        ++gpio_event_seq;
    }
    return {};
}

bool RemoteServerHandler::resolveGpioPin(types::gpio_number_t pin, GpioPinRef& ref)
{
    if (pin < 0 || gpio_group == nullptr) {
        return false;
    }
    auto resolved = gpio_group->tryGetPin(pin);
    if (!resolved.has_value()) {
        return false;
    }
    ref.pin                        = pin;
    ref.slot                       = types::extractSlot(pin);
    ref.local                      = types::extractLocalPin(pin);
    const gpio::IGPIO* device_gpio = gpio_group->getGPIO(ref.slot);
    if (device_gpio == nullptr) {
        return false;
    }
    gpio::IGPIO::PinLocation location;
    if (!device_gpio->tryLocatePin(ref.local, &location)) {
        return false;
    }
    ref.port_index = location.port_index;
    ref.bit_mask   = 1u << location.bit_index;
    auto pa        = gpio_group->getPort(ref.slot, ref.port_index);
    if (!pa.has_value()) {
        return false;
    }
    ref.pa = pa.value();
    return true;
}

bool RemoteServerHandler::decodeGpioPin(types::gpio_number_t pin, types::gpio_slot_t& slot, uint8_t& port_index,
                                        uint32_t& bit_mask) const
{
    if (pin < 0 || gpio_group == nullptr) {
        return false;
    }
    const auto local               = types::extractLocalPin(pin);
    slot                           = types::extractSlot(pin);
    const gpio::IGPIO* device_gpio = gpio_group->getGPIO(slot);
    gpio::IGPIO::PinLocation location;
    if (device_gpio == nullptr || !device_gpio->tryLocatePin(local, &location)) {
        return false;
    }
    port_index = location.port_index;
    bit_mask   = 1u << location.bit_index;
    return true;
}

RemoteServerHandler::GpioSubscription* RemoteServerHandler::findGpioSubscription(types::gpio_slot_t slot,
                                                                                 uint8_t port_index)
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (gpio_subscriptions[i].used && gpio_subscriptions[i].slot == slot &&
            gpio_subscriptions[i].port_index == port_index) {
            return &gpio_subscriptions[i];
        }
    }
    return nullptr;
}

RemoteServerHandler::GpioSubscription* RemoteServerHandler::firstFreeGpioSubscription()
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (!gpio_subscriptions[i].used) {
            return &gpio_subscriptions[i];
        }
    }
    return nullptr;
}

RemoteServerHandler::GpioMonitorMask* RemoteServerHandler::findGpioMonitorMask(types::gpio_slot_t slot,
                                                                               uint8_t port_index)
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (gpio_monitor_masks[i].used && gpio_monitor_masks[i].slot == slot &&
            gpio_monitor_masks[i].port_index == port_index) {
            return &gpio_monitor_masks[i];
        }
    }
    return nullptr;
}

RemoteServerHandler::GpioMonitorMask* RemoteServerHandler::firstFreeGpioMonitorMask()
{
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (!gpio_monitor_masks[i].used) {
            return &gpio_monitor_masks[i];
        }
    }
    return nullptr;
}

size_t RemoteServerHandler::freeGpioSubscriptionCount() const
{
    return kMaxGpioSubscriptions - subscribedGpioBitCount();
}

size_t RemoteServerHandler::freeGpioSubscriptionPortCount() const
{
    size_t count = 0;
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (!gpio_subscriptions[i].used) {
            ++count;
        }
    }
    return count;
}

size_t RemoteServerHandler::subscribedGpioBitCount() const
{
    size_t count = 0;
    for (size_t i = 0; i < kMaxGpioSubscriptionPorts; ++i) {
        if (gpio_subscriptions[i].used) {
            count += countBits(gpio_subscriptions[i].subscribed_mask);
        }
    }
    return count;
}

void RemoteServerHandler::removeGpioSubscription(types::gpio_number_t pin)
{
    types::gpio_slot_t slot = 0;
    uint8_t port_index      = 0;
    uint32_t bit_mask       = 0;
    if (!decodeGpioPin(pin, slot, port_index, bit_mask)) {
        return;
    }
    auto* sub = findGpioSubscription(slot, port_index);
    if (sub != nullptr) {
        sub->subscribed_mask &= ~bit_mask;
        if (sub->subscribed_mask == 0) {
            *sub = GpioSubscription{};
        }
    }
}

bool RemoteServerHandler::hasPendingGpioBit(const PendingGpioBit* bits, size_t count, types::gpio_slot_t slot,
                                            uint8_t port_index, uint32_t bit_mask)
{
    for (size_t i = 0; i < count; ++i) {
        if (bits[i].slot == slot && bits[i].port_index == port_index && bits[i].bit_mask == bit_mask) {
            return true;
        }
    }
    return false;
}

bool RemoteServerHandler::hasPendingGpioPort(const PendingGpioBit* bits, size_t count, types::gpio_slot_t slot,
                                             uint8_t port_index)
{
    for (size_t i = 0; i < count; ++i) {
        if (bits[i].slot == slot && bits[i].port_index == port_index) {
            return true;
        }
    }
    return false;
}

size_t RemoteServerHandler::countBits(uint32_t value)
{
    size_t count = 0;
    while (value != 0) {
        value &= value - 1u;
        ++count;
    }
    return count;
}

result_t<void> RemoteServerHandler::writeError(data::MuxFrameEncoder& enc, uint8_t seq, error::error_t code)
{
    int8_t err = static_cast<int8_t>(code);
    LHAL_DIAG("protocol error seq=%u code=%d", static_cast<unsigned>(seq), static_cast<int>(code));
    if (auto queued = enc.writeFrame(frame::Kind::Control, seq, {reinterpret_cast<const uint8_t*>(&err), 1});
        !queued.has_value()) {
        // Without this breadcrumb an encoder-full drop here is
        // indistinguishable from an ordinary client timeout.
        LHAL_DIAG("error report dropped, encoder full seq=%u", static_cast<unsigned>(seq));
        return lhal::v2::make_unexpected(queued.error());
    }
    return {};
}

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_HANDLER_INL_
