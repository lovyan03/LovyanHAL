// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_DETAIL_HELPERS_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_DETAIL_HELPERS_HPP_

#include "../../../hal/bytecode/bytecode.hpp"
#include "../../../hal/data/memory.hpp"
#include "../../../hal/remote/remote.hpp"
#include "../../../hal/remote/bus_capabilities_wire.hpp"

#include <cstddef>
#include <cstdint>

namespace lhal::v2::remote {
namespace detail {

inline bool admissionExpired(const bus::OperationRuntime& runtime, bus::Wait remaining, uint64_t now_us)
{
    const auto& budget        = runtime.budget;
    const bool budget_expired = budget.representable() && !budget.forever() && budget.microseconds() != 0 &&
                                remaining.representable() && remaining.microseconds() == 0;
    return bus::queueWaitExpired(runtime, now_us) || budget_expired;
}

inline result_t<bus::TransferTotals> decodeStreamTotals(data::ConstDataSpan stored,
                                                        const bus::TransferTotals& requested, bool succeeded)
{
    if (stored.size != 8 || stored.data == nullptr) {
        // Inline empty transfers and execution failures may omit the record.
        if (succeeded && (requested.tx != 0 || requested.rx != 0)) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        return bus::TransferTotals{};
    }
    const bus::TransferTotals totals{bus_capabilities_wire::getU32LE(stored.data),
                                     bus_capabilities_wire::getU32LE(stored.data + 4)};
    if (totals.tx > requested.tx || totals.rx > requested.rx) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    return totals;
}

inline uint8_t remoteKindIndex(types::bus_kind_t kind)
{
    switch (kind) {
        case types::bus_kind_t::I2C:
            return 0;
        case types::bus_kind_t::SPI:
            return 1;
        case types::bus_kind_t::I2S:
            return 2;
        case types::bus_kind_t::UART:
            return 3;
        case types::bus_kind_t::PDM:
            return 4;
        default:
            return 0xFF;
    }
}

inline result_t<Capabilities> decodeHelloCaps(data::ConstDataSpan resp)
{
    Capabilities caps;
    if (resp.size == 0) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    if (resp.data == nullptr || resp.size < 3) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.proto_ver = resp.data[0];
    if (caps.proto_ver != kProtocolVersion) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const uint8_t flags        = resp.data[1];
    caps.supports_wait_outcome = (flags & kHelloFlagWaitAndOutcome) != 0;
    if (!caps.supports_wait_outcome) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    caps.has_gpio             = (flags & kHelloFlagGpio) != 0;
    caps.supports_bus_create  = (flags & kHelloFlagBusCreate) != 0;
    caps.has_bus_capabilities = (flags & kHelloFlagBusCapabilities) != 0;
    const size_t n            = resp.data[2];
    if (n > Capabilities::kMaxEntries || resp.size < 3 + n * 2) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    caps.bus_count = n;
    for (size_t i = 0; i < n; ++i) {
        caps.buses[i].kind   = static_cast<types::bus_kind_t>(resp.data[3 + i * 2]);
        caps.buses[i].bus_id = resp.data[4 + i * 2];
    }
    size_t tail_off = 3 + n * 2;
    if (caps.has_gpio) {
        if (resp.size < tail_off + 3) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        caps.gpio_port_count = resp.data[tail_off];
        caps.gpio_pin_count =
            static_cast<uint16_t>(static_cast<uint16_t>(resp.data[tail_off + 1]) |
                                  static_cast<uint16_t>(static_cast<uint16_t>(resp.data[tail_off + 2]) << 8));
        tail_off += 3;
    }
    if (resp.size <= tail_off) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const size_t envelope_size = resp.data[tail_off++];
    if (envelope_size > resp.size - tail_off) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const size_t envelope_end = tail_off + envelope_size;
    bool seen[Capabilities::kMaxEntries]{};
    bool seen_wait     = false;
    bool seen_liveness = false;
    while (tail_off < envelope_end) {
        if (envelope_end - tail_off < 2) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        const uint8_t tag = resp.data[tail_off++];
        const size_t len  = resp.data[tail_off++];
        if (len > envelope_end - tail_off) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        const size_t tlv_end = tail_off + len;
        if (tag == kHelloExtensionWaitAndOutcome) {
            if (seen_wait || len != 4) return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            caps.server_max_interval_ms = bus_capabilities_wire::getU32LE(resp.data + tail_off);
            if (caps.server_max_interval_ms == types::TIMEOUT_FOREVER)
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            seen_wait = true;
            tail_off  = tlv_end;
            continue;
        }
        if (tag == kHelloExtensionLiveness) {
            if (seen_liveness || len < 3) return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            const uint8_t liveness_flags = resp.data[tail_off];
            const uint8_t workers        = resp.data[tail_off + 1];
            const uint8_t inflight       = resp.data[tail_off + 2];
            if ((liveness_flags & kLivenessFlagSeqList) != 0 && workers >= 1 && inflight >= 1) {
                caps.supports_liveness   = true;
                caps.supports_concurrent = (liveness_flags & kLivenessFlagConcurrent) != 0;
                caps.max_workers         = workers;
                caps.max_inflight        = inflight;
            }
            seen_liveness = true;
            tail_off      = tlv_end;
            continue;
        }
        if (tag != kHelloExtensionBusCapabilities) {
            tail_off = tlv_end;
            continue;
        }
        if (tail_off >= tlv_end) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        const size_t count = resp.data[tail_off++];
        if (count > Capabilities::kMaxEntries) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        for (size_t i = 0; i < count; ++i) {
            if (tlv_end - tail_off < 3) {
                return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            }
            const auto kind       = static_cast<types::bus_kind_t>(resp.data[tail_off++]);
            const uint8_t bus_id  = resp.data[tail_off++];
            const size_t rec_size = resp.data[tail_off++];
            if (rec_size > tlv_end - tail_off) {
                return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
            }
            size_t entry_index = caps.bus_count;
            for (size_t j = 0; j < caps.bus_count; ++j) {
                if (caps.buses[j].kind == kind && caps.buses[j].bus_id == bus_id) {
                    entry_index = j;
                    break;
                }
            }
            std::optional<bus::WaitFor> stall;
            auto decoded = decodeBusCapabilitiesWire({resp.data + tail_off, rec_size}, &stall);
            if (entry_index < caps.bus_count) {
                if (seen[entry_index]) {
                    return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
                }
                seen[entry_index] = true;
                if (decoded.has_value()) {
                    caps.buses[entry_index].capabilities    = decoded.value();
                    caps.buses[entry_index].i2c_stall_limit = stall;
                } else if (decoded.error() != error::error_t::UNSUPPORTED) {
                    return lhal::v2::make_unexpected(decoded.error());
                }
            } else if (!decoded.has_value() && decoded.error() != error::error_t::UNSUPPORTED) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            tail_off += rec_size;
        }
        if (tail_off != tlv_end) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
    }
    if (!seen_wait || envelope_end != resp.size) return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    return caps;
}

inline bus::OperationRuntime combinedRemoteInterval(const bus::OperationRuntime& tx, const bus::OperationRuntime& rx,
                                                    bool have_tx, bool have_rx)
{
    if (!have_rx) return tx;
    if (!have_tx) return rx;
    bus::OperationRuntime interval;
    const auto now = service::sharedNowUs();
    interval.begin(now, bus::detail::shorterWait(bus::remainingWait(tx, now), bus::remainingWait(rx, now)),
                   bus::OperationMode::TxRx);
    const auto& queue = bus::detail::shorterWait(bus::remainingQueueWait(tx, now), bus::remainingQueueWait(rx, now)) ==
                                bus::remainingQueueWait(tx, now)
                            ? tx
                            : rx;
    interval.limitQueueWait(queue.queue_started_us, queue.queue_wait);
    return interval;
}
inline uint32_t localRequestLockMs(const bus::OperationRuntime& runtime)
{
    const auto now = service::sharedNowUs();
    return bus::detail::waitMilliseconds(
        bus::detail::shorterWait(bus::remainingWait(runtime, now), bus::remainingQueueWait(runtime, now)));
}
inline void copyRemoteOutcome(const bus::OperationRuntime& from, bus::OperationRuntime& to)
{
    to.ending       = from.ending;
    to.ending_error = from.ending_error;
    to.stage        = from.stage;
}

inline result_t<void> decodeResponseOutcome(data::ConstDataSpan response, bus::OperationRuntime& runtime,
                                            bool* authoritative = nullptr)
{
    if (authoritative != nullptr) *authoritative = false;
    ResponseDecoder decoder;
    auto decoded = decoder.decode(response);
    if (!decoded.has_value()) return lhal::v2::make_unexpected(decoded.error());
    if (!decoder.statusReported() || !decoder.outcomeReported())
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    if (authoritative != nullptr) *authoritative = true;
    const auto& outcome  = decoder.reportedOutcome();
    runtime.ending       = outcome.ending();
    runtime.ending_error = outcome.endingError();
    runtime.stage        = outcome.stage();
    if (error::isError(outcome.operation())) return lhal::v2::make_unexpected(outcome.operation());
    return {};
}

inline result_t<void> decodeResponseStatus(data::ConstDataSpan resp, ResponseDecoder* decoder = nullptr)
{
    ResponseDecoder local_decoder;
    ResponseDecoder& r = decoder != nullptr ? *decoder : local_decoder;
    auto run           = r.decode(resp);
    if (!run.has_value()) {
        return lhal::v2::make_unexpected(run.error());
    }
    if (!r.statusReported()) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const auto status = r.reportedStatus();
    if (error::isError(status)) {
        return lhal::v2::make_unexpected(status);
    }
    return {};
}

}  // namespace detail
}  // namespace lhal::v2::remote

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_DETAIL_HELPERS_HPP_
