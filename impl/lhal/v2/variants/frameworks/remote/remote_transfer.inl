// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_

#include "lhal/v2/variants/frameworks/remote/remote_transfer.hpp"

#include "lhal/v2/hal/data/limited.hpp"
#include "lhal/v2/hal/data/memory.hpp"
#include "lhal/v2/hal/remote/remote.hpp"
#include "lhal/v2/hal/runtime/runtime.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"

#include <algorithm>

#include <optional>

namespace lhal::v2::remote {

namespace detail {

inline result_t<void> gatherAtomicSource(data::Source* src, size_t len, data::DataSpan dst)
{
    if (len == 0) {
        return {};
    }
    if (src == nullptr || dst.data == nullptr || dst.size < len) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    size_t at = 0;
    while (at < len) {
        auto peeked = src->peek(len - at);
        if (!peeked.has_value()) {
            if (at > 0 && peeked.error() == error::error_t::WOULD_BLOCK) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            return lhal::v2::make_unexpected(peeked.error());
        }
        const size_t n = std::min(peeked->size, len - at);
        if (n == 0) {
            // Once bytes have been advanced from src, returning WOULD_BLOCK
            // would let a caller retry with the prefix already lost.
            if (at > 0 || src->closed() || src->eof()) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
            }
            return lhal::v2::make_unexpected(error::error_t::WOULD_BLOCK);
        }
        ::memcpy(dst.data + at, peeked->data, n);
        auto advanced = src->advance(n);
        if (!advanced.has_value()) {
            return lhal::v2::make_unexpected(advanced.error());
        }
        at += n;
    }
    return {};
}

inline result_t<void> scatterAtomicResult(data::ConstDataSpan src, data::Sink* dst)
{
    if (src.size == 0) {
        return {};
    }
    if (dst == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    size_t at = 0;
    while (at < src.size) {
        auto reserved = dst->reserve(src.size - at);
        if (!reserved.has_value()) {
            return lhal::v2::make_unexpected(reserved.error());
        }
        const size_t n = std::min(reserved->size, src.size - at);
        if (n == 0) {
            return lhal::v2::make_unexpected(dst->closed() ? error::error_t::CLOSED : error::error_t::BUFFER_OVERFLOW);
        }
        ::memcpy(reserved->data, src.data + at, n);
        auto committed  = dst->commit(n);
        size_t accepted = committed.has_value() ? n : std::min(n, dst->partialCommitAccepted());
        at += accepted;
        if (!committed.has_value()) {
            return lhal::v2::make_unexpected(committed.error());
        }
    }
    return {};
}

inline result_t<void> sendPendingConfig(RemoteSession& session, types::bus_kind_t kind, uint8_t bus_id,
                                        data::ConstDataSpan cfg_bytes, RemoteConfigCache* cache,
                                        bus::OperationRuntime* interval)
{
    const data::ConstDataSpan pending = cache == nullptr ? cfg_bytes : cache->pending(&session, cfg_bytes);
    if (pending.size == 0) {
        return {};
    }
    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto encoded = enc.configure(kind, bus_id, pending);
    if (encoded.has_value()) {
        encoded = enc.end();
    }
    if (!encoded.has_value()) {
        return lhal::v2::make_unexpected(encoded.error());
    }
    bus::Wait admission{bus::WaitForever{}};
    if (interval != nullptr) {
        const auto now = service::sharedNowUs();
        admission      = bus::remainingWait(*interval, now);
        if (admissionExpired(*interval, admission, now)) {
            interval->ending = bus::EndState::NotRun;
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
    }
    auto requested = interval != nullptr ? session.request({script_buf, script.written()}, admission)
                                         : session.request({script_buf, script.written()});
    if (interval != nullptr && session.lastRequestEnqueued()) interval->noteRequestEnqueued();
    if (!requested.has_value()) {
        if (cache != nullptr) {
            cache->invalidate();
        }
        return lhal::v2::make_unexpected(requested.error());
    }
    auto decoded = decodeResponseStatus(session.lastResponse());
    if (!decoded.has_value()) {
        if (cache != nullptr) {
            cache->invalidate();
        }
        return lhal::v2::make_unexpected(decoded.error());
    }
    if (cache != nullptr) {
        cache->rememberSent(&session, pending);
    }
    return {};
}

template <typename Desc>
result_t<bus::TransferTotals> remoteAtomicTransferWireImpl(
    const std::shared_ptr<RemoteSessionHandle>& handle, types::bus_kind_t kind, uint8_t bus_id,
    data::ConstDataSpan cfg_bytes, const Desc& desc, data::Source* src, size_t tx_len, size_t tx_limit, data::Sink* dst,
    size_t rx_len, uint32_t timeout_ms, RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    if (!handle) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    if (tx_len > tx_limit || rx_len > kMaxTransferRx) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if ((tx_len != 0 && src == nullptr) || (rx_len != 0 && dst == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    auto remaining = [&]() -> bus::Wait {
        if (interval != nullptr) return bus::remainingWait(*interval, service::sharedNowUs());
        if (timeout_ms == types::TIMEOUT_FOREVER) return bus::WaitForever{};
        return bus::WaitFor::ms(timeout_ms);
    };
    auto admission = remaining();
    if (!admission.forever() && admission.microseconds() == 0)
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    if (!bus::detail::waitFitsMilliseconds(admission)) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    const auto lock_ms = interval == nullptr ? bus::detail::waitMilliseconds(admission) : localRequestLockMs(*interval);

    // Stage 2 concurrent fast path: when the peer supports liveness + multiple
    // inflight requests and the bus config is already synchronized, execute
    // under a shared ConcurrentLease without serializing other buses.
    {
        RemoteSessionHandle::ConcurrentLease concurrent{*handle, lock_ms};
        if (concurrent) {
            RemoteSession& session   = concurrent.session();
            const bool config_synced = config_cache != nullptr && config_cache->pending(&session, cfg_bytes).size == 0;
            if (session.peerSupportsLiveness() && session.peerSupportsConcurrent() && session.peerMaxInflight() >= 2 &&
                config_synced) {
                if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                uint8_t tx_buf[kMaxAtomicI2CTxBase];
                auto gathered = gatherAtomicSource(src, tx_len, {tx_buf, sizeof(tx_buf)});
                if (!gathered.has_value()) {
                    return lhal::v2::make_unexpected(gathered.error());
                }
                uint8_t script_buf[kMaxScriptSize];
                data::MemorySink script{script_buf, sizeof(script_buf)};
                bytecode::BytecodeEncoder enc{script};
                const auto current = remaining();
                if (!current.forever() && current.microseconds() == 0) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                auto encoded = enc.transfer(bus_id, desc, {tx_buf, tx_len}, rx_len, kDefaultStoreId);
                if (encoded.has_value()) encoded = enc.end();
                if (!encoded.has_value()) {
                    return lhal::v2::make_unexpected(encoded.error());
                }
                if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                uint8_t resp_buf[frame::kMaxPayload];
                bool enqueued  = false;
                auto requested = session.requestConcurrent({script_buf, script.written()}, {resp_buf, sizeof(resp_buf)},
                                                           session.getConfig().response_timeout_ms, nullptr, &enqueued,
                                                           nullptr, &current);
                if (interval != nullptr && enqueued) {
                    interval->noteRequestEnqueued();
                    interval->ending = bus::EndState::Unknown;
                }
                if (!requested.has_value()) {
                    config_cache->invalidate();
                    return lhal::v2::make_unexpected(requested.error());
                }
                ResponseDecoder response;
                auto decoded = response.decode({resp_buf, requested.value()});
                if (!decoded.has_value()) {
                    config_cache->invalidate();
                    return lhal::v2::make_unexpected(decoded.error());
                }
                if (!response.outcomeReported() || !response.statusReported()) {
                    config_cache->invalidate();
                    return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
                }
                const auto& outcome = response.reportedOutcome();
                if (interval != nullptr) {
                    interval->ending       = outcome.ending();
                    interval->ending_error = outcome.endingError();
                    interval->stage        = outcome.stage();
                }
                if (error::isError(outcome.operation())) return lhal::v2::make_unexpected(outcome.operation());
                const auto received = response.storedData(kDefaultStoreId);
                if (received.size > rx_len) {
                    config_cache->invalidate();
                    return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
                }
                if (received.size > 0) {
                    auto wrote = scatterAtomicResult(received, dst);
                    if (!wrote.has_value()) return lhal::v2::make_unexpected(wrote.error());
                }
                return bus::TransferTotals{tx_len, received.size};
            }
        }
    }

    const auto fallback_lock_ms =
        interval == nullptr ? bus::detail::waitMilliseconds(remaining()) : detail::localRequestLockMs(*interval);
    RemoteSessionHandle::Lease lease{*handle, fallback_lock_ms};
    if (!lease) {
        return lhal::v2::make_unexpected(lease.error());
    }

    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }

    uint8_t tx_buf[kMaxAtomicI2CTxBase];
    auto gathered = gatherAtomicSource(src, tx_len, {tx_buf, sizeof(tx_buf)});
    if (!gathered.has_value()) {
        return lhal::v2::make_unexpected(gathered.error());
    }

    RemoteSession& session                = lease.session();
    const RemoteSession::Config saved_cfg = session.getConfig();
    RemoteSession::Config transfer_cfg    = saved_cfg;
    auto first_timeout                    = remoteIntervalResponseTimeoutMs(remaining(), session.peerIntervalLimitMs());
    if (!first_timeout.has_value()) return lhal::v2::make_unexpected(first_timeout.error());
    transfer_cfg.response_timeout_ms = *first_timeout;
    session.setConfig(transfer_cfg);

    auto configured = sendPendingConfig(session, kind, bus_id, cfg_bytes, config_cache, interval);
    if (!configured.has_value()) {
        session.setConfig(saved_cfg);
        return lhal::v2::make_unexpected(configured.error());
    }

    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    const auto current = remaining();
    if (!current.forever() && current.microseconds() == 0) {
        session.setConfig(saved_cfg);
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto response_timeout = remoteIntervalResponseTimeoutMs(current, session.peerIntervalLimitMs());
    if (!response_timeout.has_value()) {
        session.setConfig(saved_cfg);
        return lhal::v2::make_unexpected(response_timeout.error());
    }
    if (session.peerSupportsLiveness()) {
        // Liveness-capable peers report round-trip health and active seqs at
        // the session layer; do not add bus-computed wire_ms ceilings.
        transfer_cfg.response_timeout_ms = saved_cfg.response_timeout_ms;
    } else {
        transfer_cfg.response_timeout_ms =
            interval == nullptr ? *response_timeout
                                : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
    }
    session.setConfig(transfer_cfg);
    auto encoded = enc.transfer(bus_id, desc, {tx_buf, tx_len}, rx_len, kDefaultStoreId);
    if (encoded.has_value()) {
        encoded = enc.end();
    }
    if (!encoded.has_value()) {
        session.setConfig(saved_cfg);
        return lhal::v2::make_unexpected(encoded.error());
    }

    if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
        session.setConfig(saved_cfg);
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    if (interval != nullptr) interval->ending = bus::EndState::Unknown;
    auto requested = session.request({script_buf, script.written()}, current);
    if (interval != nullptr && session.lastRequestEnqueued()) {
        interval->noteRequestEnqueued();
    }
    ResponseDecoder response;
    auto decoded = response.decode(session.lastResponse());
    session.setConfig(saved_cfg);
    if (!requested.has_value()) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return lhal::v2::make_unexpected(requested.error());
    }
    if (!decoded.has_value()) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return lhal::v2::make_unexpected(decoded.error());
    }

    if (!response.outcomeReported() || !response.statusReported()) {
        if (config_cache != nullptr) config_cache->invalidate();
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const auto& outcome = response.reportedOutcome();
    if (interval != nullptr) {
        interval->ending       = outcome.ending();
        interval->ending_error = outcome.endingError();
        interval->stage        = outcome.stage();
    }
    if (error::isError(outcome.operation())) return lhal::v2::make_unexpected(outcome.operation());

    const auto received = response.storedData(kDefaultStoreId);
    if (received.size > rx_len) {
        if (config_cache != nullptr) {
            config_cache->invalidate();
        }
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    auto scattered = scatterAtomicResult(received, dst);
    if (!scattered.has_value()) {
        return lhal::v2::make_unexpected(scattered.error());
    }
    return bus::TransferTotals{tx_len, received.size};
}

}  // namespace detail

result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const i2c::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    if (desc.prefix_len > i2c::TransferDesc::PREFIX_CAPACITY || desc.prefix_len > kMaxAtomicI2CTxBase) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return detail::remoteAtomicTransferWireImpl(handle, types::bus_kind_t::I2C, bus_id, cfg_bytes, desc, src, tx_len,
                                                kMaxAtomicI2CTxBase - desc.prefix_len, dst, rx_len, timeout_ms,
                                                config_cache, interval);
}

result_t<bus::TransferTotals> remoteAtomicTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                       uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                       const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                       RemoteConfigCache* config_cache, bus::OperationRuntime* interval)
{
    return detail::remoteAtomicTransferWireImpl(handle, types::bus_kind_t::SPI, bus_id, cfg_bytes, desc, src, tx_len,
                                                kMaxAtomicSPITx, dst, rx_len, timeout_ms, config_cache, interval);
}

struct ChunkProgress {
    bool peer_confirmed = false;
    bus::TransferTotals totals{};
};

static result_t<bus::TransferTotals> remoteTransferWireChunk(
    const std::shared_ptr<RemoteSessionHandle>& handle, types::bus_kind_t kind, uint8_t bus_id,
    data::ConstDataSpan cfg_bytes, data::ConstDataSpan meta, data::Source* src, size_t tx_len, data::Sink* dst,
    size_t rx_len, uint32_t timeout_ms, RemoteConfigCache* config_cache, bus::OperationRuntime* interval,
    ChunkProgress* progress = nullptr)
{
    if (!handle) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    if (tx_len > 0xFFFFFFFFu || rx_len > 0xFFFFFFFFu) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    data::LimitedSource limited_src{src, tx_len};
    data::Source* attach_src = nullptr;
    if (tx_len > 0) {
        attach_src = &limited_src;
    }
    class CountingSink final : public data::Sink {
    public:
        explicit CountingSink(data::Sink* inner) : _inner{inner}
        {
        }
        result_t<data::DataSpan> reserve(size_t max_len) override
        {
            return _inner->reserve(max_len);
        }
        result_t<void> commit(size_t n) override
        {
            auto r                = _inner->commit(n);
            const size_t accepted = r.has_value() ? n : _inner->partialCommitAccepted();
            committed += accepted;
            if (accepted != 0) last_rx_ms = static_cast<uint32_t>(runtime::millis());
            // The decoder retries what is left of a failed commit. With
            // nothing left there is no retry to report the failure again.
            if (!r.has_value() && accepted >= n) unretried_error = r.error();
            return r;
        }
        size_t partialCommitAccepted() const override
        {
            return _inner->partialCommitAccepted();
        }
        bool closed() const override
        {
            return _inner->closed();
        }
        bool commitNeverFails() const override
        {
            return _inner->commitNeverFails();
        }
        size_t committed = 0;
        std::optional<uint32_t> last_rx_ms;
        error::error_t unretried_error = error::error_t::OK;

    private:
        data::Sink* _inner = nullptr;
    };
    CountingSink counting_dst{dst};
    data::Sink* attach_dst = nullptr;
    if (rx_len > 0 && dst != nullptr) {
        attach_dst = &counting_dst;
    }
    const auto* last_rx_ms = attach_dst ? &counting_dst.last_rx_ms : nullptr;

    auto remaining = [&]() -> bus::Wait {
        if (interval != nullptr) return bus::remainingWait(*interval, service::sharedNowUs());
        if (timeout_ms == types::TIMEOUT_FOREVER) return bus::WaitForever{};
        return bus::WaitFor::ms(timeout_ms);
    };
    const auto admission = remaining();
    if (!admission.forever() && admission.microseconds() == 0)
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    if (!bus::detail::waitFitsMilliseconds(admission)) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    const auto fallback_lock_ms =
        interval == nullptr ? bus::detail::waitMilliseconds(remaining()) : detail::localRequestLockMs(*interval);

    const bool spi_tx   = kind == types::bus_kind_t::SPI && tx_len != 0 && rx_len == 0;
    const bool i2c_tx   = kind == types::bus_kind_t::I2C && tx_len != 0 && rx_len == 0;
    const bool paced_tx = spi_tx || i2c_tx;

    auto record_local_rx = [&]() {
        if (progress != nullptr) {
            progress->totals.rx = counting_dst.committed;
        }
    };

    // Stage 3 host cooperative stream path: when the peer supports liveness +
    // multiple inflight requests and bus config is already synchronized, run
    // the stream under a shared ConcurrentLease so other threads (e.g. I2C
    // sensors) can interleave Request packets between 255-byte Data frames
    // instead of blocking for the entire stream duration.
    uint8_t concurrent_resp_buf[frame::kMaxPayload];
    data::ConstDataSpan response_payload{};
    data::ConstDataSpan pending_cfg{};
    bool used_concurrent_stream = false;
    bool enqueued               = false;
    result_t<void> req{};

    std::optional<RemoteSessionHandle::ConcurrentLease> concurrent_lease;
    {
        concurrent_lease.emplace(*handle, fallback_lock_ms);
        if (*concurrent_lease) {
            RemoteSession* session = &concurrent_lease->session();
            const bool config_synced =
                config_cache == nullptr ? cfg_bytes.size == 0 : config_cache->pending(session, cfg_bytes).size == 0;
            if (session->peerSupportsLiveness() && session->peerSupportsConcurrent() &&
                session->peerMaxInflight() >= 2 && config_synced) {
                used_concurrent_stream = true;
                if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                const RemoteSession::Config saved_cfg = session->getConfig();
                auto response_timeout =
                    detail::remoteIntervalResponseTimeoutMs(remaining(), session->peerIntervalLimitMs());
                if (!response_timeout.has_value()) {
                    return lhal::v2::make_unexpected(response_timeout.error());
                }
                uint32_t call_timeout_ms =
                    interval == nullptr
                        ? *response_timeout
                        : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
                if (paced_tx) {
                    call_timeout_ms =
                        detail::clampBelowForever(std::max(call_timeout_ms, saved_cfg.stream_quarantine_ms));
                }

                struct EncodeCtx {
                    types::bus_kind_t kind;
                    uint8_t bus_id;
                    size_t tx_len;
                    size_t rx_len;
                    data::ConstDataSpan meta;
                } encode_ctx{kind, bus_id, tx_len, rx_len, meta};

                auto encode_fn = [](void* raw, uint8_t sid, data::DataSpan out) -> result_t<size_t> {
                    const auto* c = static_cast<const EncodeCtx*>(raw);
                    data::MemorySink script{out.data, out.size};
                    bytecode::BytecodeEncoder enc{script};
                    result_t<void> r = enc.streamTransfer(c->kind, c->bus_id, sid, static_cast<uint32_t>(c->tx_len),
                                                          static_cast<uint32_t>(c->rx_len), c->meta);
                    if (r.has_value()) {
                        r = enc.end();
                    }
                    if (!r.has_value()) {
                        return lhal::v2::make_unexpected(r.error());
                    }
                    return script.written();
                };

                if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
                    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                }
                uint8_t seq      = 0;
                bool target_busy = false;
                auto creq        = session->requestStreamConcurrent(
                    encode_fn, &encode_ctx, attach_src, attach_dst, {concurrent_resp_buf, sizeof(concurrent_resp_buf)},
                    call_timeout_ms, &seq, &enqueued, paced_tx ? &limited_src : nullptr, interval, kind, bus_id,
                    &target_busy, last_rx_ms);
                if (interval != nullptr && enqueued) {
                    interval->ending = bus::EndState::Unknown;
                    interval->noteRequestEnqueued();
                }
                if (creq.has_value()) {
                    response_payload = {concurrent_resp_buf, creq.value()};
                } else if (target_busy) {
                    used_concurrent_stream = false;
                } else {
                    req = lhal::v2::make_unexpected(creq.error());
                }
            }
        }
    }
    if (!used_concurrent_stream) {
        concurrent_lease.reset();
    }

    auto uncertain = [&](error::error_t err) -> result_t<bus::TransferTotals> {
        record_local_rx();
        if (enqueued && config_cache != nullptr) {
            config_cache->invalidate();
        }
        if (spi_tx && enqueued) {
            // The peer may already have ended the enclosing Access. Keep
            // End available, but fence further data until it is resolved.
            if (interval != nullptr) {
                interval->peer_end = bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, err);
            }
        }
        return lhal::v2::make_unexpected(err);
    };

    // Keep the session and its configuration generation stable through response parsing and cache updates.
    std::optional<RemoteSessionHandle::Lease> exclusive_lease;
    if (!used_concurrent_stream) {
        // Recompute the lock budget now: fallback_lock_ms was taken
        // before the concurrent attempt, and reusing that relative
        // duration would grant the exclusive wait a second full budget
        // on top of whatever the concurrent attempt already consumed.
        const auto exclusive_lock_ms =
            interval == nullptr ? bus::detail::waitMilliseconds(remaining()) : detail::localRequestLockMs(*interval);
        exclusive_lease.emplace(*handle, exclusive_lock_ms);
        if (!*exclusive_lease) {
            return lhal::v2::make_unexpected(exclusive_lease->error());
        }
        RemoteSession* session  = &exclusive_lease->session();
        const uint8_t stream_id = session->attachStream(attach_src, attach_dst);
        if (stream_id == 0xFF) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }

        uint8_t script_buf[kMaxScriptSize];
        data::MemorySink script{script_buf, sizeof(script_buf)};
        bytecode::BytecodeEncoder enc{script};

        pending_cfg = config_cache == nullptr ? cfg_bytes : config_cache->pending(session, cfg_bytes);
        result_t<void> r;
        if (pending_cfg.size != 0) {
            r = enc.configure(kind, bus_id, pending_cfg);
        }
        if (r.has_value()) {
            r = enc.streamTransfer(kind, bus_id, stream_id, static_cast<uint32_t>(tx_len),
                                   static_cast<uint32_t>(rx_len), meta);
        }
        if (r.has_value()) {
            r = enc.end();
        }
        if (!r.has_value()) {
            session->detachStream(stream_id);
            return lhal::v2::make_unexpected(r.error());
        }

        if (interval != nullptr && bus::queueWaitExpired(*interval, service::sharedNowUs())) {
            session->detachStream(stream_id);
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        if (const auto left = remaining(); !left.forever() && left.microseconds() == 0) {
            session->detachStream(stream_id);
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        const RemoteSession::Config saved_cfg = session->getConfig();
        RemoteSession::Config transfer_cfg    = saved_cfg;
        auto response_timeout = detail::remoteIntervalResponseTimeoutMs(remaining(), session->peerIntervalLimitMs());
        if (!response_timeout.has_value()) {
            session->detachStream(stream_id);
            return lhal::v2::make_unexpected(response_timeout.error());
        }
        // The wire estimate restarts when this stream accepts more RX bytes.
        // For a liveness peer it must not widen the session response
        // timeout: the monitoring Ping cadence and silence detection stay
        // on the saved session value, and the estimate is passed as a
        // separate call budget. Non-liveness peers keep the legacy
        // single-timeout behavior.
        uint32_t total_timeout_ms = 0;
        if (session->peerSupportsLiveness()) {
            transfer_cfg.response_timeout_ms = saved_cfg.response_timeout_ms;
            total_timeout_ms                 = interval == nullptr
                                                   ? *response_timeout
                                                   : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
            if (paced_tx) {
                total_timeout_ms =
                    detail::clampBelowForever(std::max(total_timeout_ms, saved_cfg.stream_quarantine_ms));
            }
        } else {
            transfer_cfg.response_timeout_ms =
                interval == nullptr
                    ? *response_timeout
                    : detail::clampBelowForever(detail::saturatingAddU32(*response_timeout, timeout_ms));
            if (paced_tx) {
                // Let the peer's stream-idle timer finish cleanup even when the
                // caller's Source runs out. The paced request extends this budget
                // while it is still writing Data into the transport.
                transfer_cfg.response_timeout_ms = detail::clampBelowForever(
                    std::max(transfer_cfg.response_timeout_ms, saved_cfg.stream_quarantine_ms));
            }
        }
        session->setConfig(transfer_cfg);

        uint8_t seq = 0;
        if (interval != nullptr) interval->ending = bus::EndState::Unknown;
        const auto request_wait = remaining();
        req      = session->request({script_buf, script.written()}, &seq, paced_tx ? &limited_src : nullptr,
                                    total_timeout_ms, &request_wait, last_rx_ms);
        enqueued = session->lastRequestEnqueued();
        if (interval != nullptr && enqueued) interval->noteRequestEnqueued();
        // Any failure after the Request frame left the local encoder queue
        // (session->lastRequestEnqueued()) is ambiguous, not just a response
        // timeout: a post-enqueue pump error (e.g. a wire read failure while
        // awaiting the Response) looks identical to the device from a timeout —
        // the script may already be executing or the Data stream still open —
        // so it gets the same treatment. Only a failure *before* enqueue (the
        // script never left this host) is provably safe to free immediately.
        // Success also means a terminal frame was observed, so detach is safe
        // there too. See RemoteSession::quarantineStream() /
        // spec/design/remote.md §timeout / resync.
        if (!req.has_value() && enqueued) {
            session->quarantineStream(stream_id, seq);
        } else {
            session->detachStream(stream_id);
        }
        session->setConfig(saved_cfg);
        if (req.has_value()) {
            const auto last = session->lastResponse();
            if (last.size <= sizeof(concurrent_resp_buf)) {
                if (last.size > 0) ::memcpy(concurrent_resp_buf, last.data, last.size);
                response_payload = {concurrent_resp_buf, last.size};
            } else {
                req = lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
        }
    }
    if (!req.has_value()) {
        if (!spi_tx && config_cache != nullptr) {
            config_cache->invalidate();
        }
        return uncertain(req.error());
    }
    ResponseDecoder response;
    auto chk = response.decode(response_payload);
    if (!chk.has_value()) return uncertain(chk.error());
    if (!response.outcomeReported() || !response.statusReported()) return uncertain(error::error_t::PROTOCOL_ERROR);
    const auto& outcome = response.reportedOutcome();
    if (interval != nullptr) {
        interval->ending       = outcome.ending();
        interval->ending_error = outcome.endingError();
        interval->stage        = outcome.stage();
        // Streaming peers close their own Access for each request. Retain
        // that cleanup failure until the client closes its logical Access.
        const auto ended = bus::detail::observedEnd(error::error_t::OK, outcome.ending(), outcome.endingError());
        if (!bus::detail::accessEndResult(ended).has_value()) {
            interval->peer_end = bus::detail::combineEndResults(interval->peer_end, ended);
        }
    }
    // Older peers may report cleanup as a script error and omit the received
    // data or totals. Their error remains authoritative for that response.
    const auto status    = response.reportedStatus();
    const auto operation = interval == nullptr                   ? bus::detail::foldTransferError(outcome)
                           : error::isError(outcome.operation()) ? outcome.operation()
                                                                 : status;
    const auto stored    = response.storedData(kDefaultStoreId);
    auto totals          = detail::decodeStreamTotals(stored, {tx_len, rx_len}, !error::isError(operation));
    if (!totals.has_value()) {
        record_local_rx();
        if (config_cache != nullptr) config_cache->invalidate();
        if (spi_tx && outcome.ending() == bus::EndState::Unknown) return uncertain(totals.error());
        return totals;
    }
    if (progress != nullptr) {
        if (stored.size == 8) {
            progress->peer_confirmed = true;
            progress->totals.tx      = totals->tx;
            progress->totals.rx      = error::isError(operation) ? counting_dst.committed : totals->rx;
        } else {
            progress->totals.rx = counting_dst.committed;
        }
    }
    if (!error::isError(operation) && rx_len != 0 && dst != nullptr && totals->rx != counting_dst.committed) {
        // The peer reports a different RX count than what actually
        // arrived into the caller's sink: a Data frame was lost or
        // corrupted in transit (the terminal Response is a separate
        // frame and can survive). Reporting success here would hand the
        // caller a buffer with a silent hole.
        record_local_rx();
        return uncertain(error::error_t::PROTOCOL_ERROR);
    }
    if (error::isError(operation)) {
        if (spi_tx && outcome.ending() == bus::EndState::Unknown) return uncertain(operation);
        // Prescan rejects the whole script; the enclosing SPI Access still
        // has the configuration confirmed by its Begin.
        const bool rejected_in_prescan = spi_tx && pending_cfg.size == 0 && operation == error::error_t::UNSUPPORTED &&
                                         outcome.ending() == bus::EndState::NotRun;
        if (config_cache != nullptr && !rejected_in_prescan) config_cache->invalidate();
        return lhal::v2::make_unexpected(operation);
    }
    if (pending_cfg.size != 0 && config_cache != nullptr && exclusive_lease) {
        config_cache->rememberSent(&exclusive_lease->session(), pending_cfg);
    }
    if (error::isError(counting_dst.unretried_error)) {
        // The peer completed the transfer, but the caller's Sink did not.
        return lhal::v2::make_unexpected(counting_dst.unretried_error);
    }
    return totals;
}

result_t<bus::TransferTotals> remoteTransferWire(const std::shared_ptr<RemoteSessionHandle>& handle,
                                                 types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan cfg_bytes,
                                                 data::ConstDataSpan meta, data::Source* src, size_t tx_len,
                                                 data::Sink* dst, size_t rx_len, uint32_t timeout_ms,
                                                 RemoteConfigCache* config_cache, bus::OperationRuntime* interval,
                                                 bus::TransferTotals* confirmed_totals)
{
    if (kind != types::bus_kind_t::UART || tx_len == 0) {
        ChunkProgress progress{};
        auto r = remoteTransferWireChunk(handle, kind, bus_id, cfg_bytes, meta, src, tx_len, dst, rx_len, timeout_ms,
                                         config_cache, interval, &progress);
        if (confirmed_totals != nullptr) {
            *confirmed_totals = r.has_value() ? *r : progress.totals;
        }
        return r;
    }
    if (!handle) return lhal::v2::make_unexpected(error::error_t::CLOSED);
    if (src == nullptr || tx_len > UINT32_MAX || rx_len > UINT32_MAX)
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);

    // The mux consumes its Source once Data is framed, ahead of physical
    // acceptance. Offer one stable peek span at a time and advance the
    // caller's Source only by the count acknowledged by the peer.
    bus::TransferTotals totals{};
    bool source_exhausted = false;
    bool short_write      = false;
    while (totals.tx < tx_len) {
        const auto left = tx_len - totals.tx;
        auto peeked     = src->peek(left);
        if (!peeked.has_value()) {
            if (confirmed_totals != nullptr) *confirmed_totals = totals;
            return lhal::v2::make_unexpected(peeked.error());
        }
        const auto span = peeked->first(left);
        if (span.size == 0) {
            source_exhausted = true;
            break;
        }
        data::MemorySource staged{span};
        const auto want_rx = span.size == left ? rx_len : 0;
        ChunkProgress progress{};
        auto sent = remoteTransferWireChunk(handle, kind, bus_id, cfg_bytes, meta, &staged, span.size, dst, want_rx,
                                            timeout_ms, config_cache, interval, &progress);
        if (sent.has_value()) {
            progress.peer_confirmed = true;
            progress.totals         = *sent;
        }
        totals.tx += progress.totals.tx;
        totals.rx += progress.totals.rx;
        if (interval != nullptr) interval->transfer_progress = totals.tx;
        if (progress.peer_confirmed && progress.totals.tx != 0) {
            auto advanced = src->advance(progress.totals.tx);
            if (!advanced.has_value()) {
                if (confirmed_totals != nullptr) *confirmed_totals = totals;
                return lhal::v2::make_unexpected(advanced.error());
            }
        }
        if (!sent.has_value()) {
            if (sent.error() == error::error_t::TIMEOUT_ERROR && progress.peer_confirmed && totals.tx != 0) break;
            if (confirmed_totals != nullptr) *confirmed_totals = totals;
            return lhal::v2::make_unexpected(sent.error());
        }
        if (sent->tx < span.size) {
            short_write = true;
        }
        if (sent->tx < span.size || (interval != nullptr && (interval->ending == bus::EndState::Stuck ||
                                                             error::isError(interval->ending_error))))
            break;
    }
    // RX rides only the final TX span above, so a source that runs dry
    // (or a short accepted write) before that span would skip the read
    // entirely. The common UART transfer still reads after a short
    // write; mirror it with one RX-only chunk for the remainder.
    const bool ending_stuck =
        interval != nullptr && (interval->ending == bus::EndState::Stuck || error::isError(interval->ending_error));
    if ((source_exhausted || short_write) && !ending_stuck && totals.rx < rx_len) {
        ChunkProgress progress{};
        data::MemorySource empty{data::ConstDataSpan{}};
        auto rx_only = remoteTransferWireChunk(handle, kind, bus_id, cfg_bytes, meta, &empty, 0, dst,
                                               rx_len - totals.rx, timeout_ms, config_cache, interval, &progress);
        totals.rx += progress.totals.rx;
        if (!rx_only.has_value()) {
            if (confirmed_totals != nullptr) *confirmed_totals = totals;
            return lhal::v2::make_unexpected(rx_only.error());
        }
    }
    if (confirmed_totals != nullptr) *confirmed_totals = totals;
    return totals;
}

result_t<bus::TransferTotals> remoteTransferWire(RemoteSession* session, types::bus_kind_t kind, uint8_t bus_id,
                                                 data::ConstDataSpan cfg_bytes, data::ConstDataSpan meta,
                                                 data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                                 uint32_t timeout_ms, RemoteConfigCache* config_cache,
                                                 bus::OperationRuntime* interval, bus::TransferTotals* confirmed_totals)
{
    if (session == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto handle = makeBorrowedSessionHandle(*session);
    if (!handle) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    return remoteTransferWire(handle, kind, bus_id, cfg_bytes, meta, src, tx_len, dst, rx_len, timeout_ms, config_cache,
                              interval, confirmed_totals);
}

}  // namespace lhal::v2::remote

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_REMOTE_TRANSFER_INL_
