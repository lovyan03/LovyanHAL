// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_MESSAGE_CODEC_HPP_
#define LHAL_REMOTE_MESSAGE_CODEC_HPP_

#include "error_mapping.hpp"
#include "../bytecode/bytecode.hpp"
#include "../bus/wire_codec.hpp"
#include "../frame/frame.hpp"
#include <cstring>

namespace lhal::v2::remote {

constexpr uint8_t kRespFlagHasOutcome = 0x01;
constexpr uint8_t kEventGpioState     = 0x01;

namespace detail {
struct ResponseStore {
    uint8_t id{};
    data::ConstDataSpan bytes{};
};

inline bool responseOffsetFits(size_t offset)
{
    if constexpr (sizeof(size_t) > sizeof(uint32_t)) {
        return offset <= static_cast<size_t>(UINT32_MAX);
    }
    return true;
}

inline bool validOutcome(error::error_t operation, bus::EndState ending, error::error_t ending_error,
                         bus::TransferStage stage)
{
    return knownMessageStatus(operation) && knownMessageStatus(ending_error) && ending <= bus::EndState::Stuck &&
           stage <= bus::TransferStage::End && (ending_error == error::error_t::OK || ending >= bus::EndState::Unknown);
}

inline bool readLength(bus::wire::FieldReader& reader, size_t& value)
{
    auto len = bytecode::decodeLenVar({reader.p, reader.n});
    if (!len.valid || !len.consumed) return false;
    reader.p += len.consumed;
    reader.n -= len.consumed;
    value = len.value;
    return true;
}

inline result_t<data::DataSpan> reserveMessage(data::Sink& dst, size_t size)
{
    if (size > frame::kMaxPayload) return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
    auto span = dst.reserve(size);
    if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
    if (span->size < size || span->data == nullptr) {
        return lhal::v2::make_unexpected(dst.closed() ? error::error_t::CLOSED : error::error_t::BUFFER_OVERFLOW);
    }
    return *span;
}
}  // namespace detail

/*! @brief Borrow store data until encode() commits the complete response. */
class ResponseEncoder {
public:
    result_t<void> addStore(uint8_t id, data::ConstDataSpan bytes)
    {
        if (bytes.size && !bytes.data) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        if (_count == bytecode::kMaxStoreSlots || bytes.size > frame::kMaxPayload)
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        for (size_t i = 0; i < _count; ++i) {
            if (_stores[i].id == id) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        _stores[_count++] = {id, bytes};
        return {};
    }

    result_t<void> encode(data::Sink& dst, error::error_t status, size_t offset,
                          const bus::TransferResult<void>* outcome = nullptr) const
    {
        if (!detail::knownMessageStatus(status) ||
            (status != error::error_t::OK && !detail::responseOffsetFits(offset)) ||
            (outcome &&
             !detail::validOutcome(outcome->operation(), outcome->ending(), outcome->endingError(), outcome->stage())))
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        size_t size = 3 + (outcome ? 4 : 0);
        if (status != error::error_t::OK) size += bytecode::detail::lenVarSize(static_cast<uint32_t>(offset));
        for (size_t i = 0; i < _count; ++i) {
            // Every store fits one frame and its length therefore fits a single LenVar byte.
            size += 2 + _stores[i].bytes.size;
        }
        auto span = detail::reserveMessage(dst, size);
        if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
        auto* p = span->data;
        *p++    = static_cast<uint8_t>(status);
        *p++    = outcome ? kRespFlagHasOutcome : 0;
        if (status != error::error_t::OK) p += bytecode::detail::encodeLenVar(p, static_cast<uint32_t>(offset));
        if (outcome) {
            *p++ = static_cast<uint8_t>(outcome->operation());
            *p++ = static_cast<uint8_t>(outcome->ending());
            *p++ = static_cast<uint8_t>(outcome->endingError());
            *p++ = static_cast<uint8_t>(outcome->stage());
        }
        *p++ = _count;
        for (size_t i = 0; i < _count; ++i) {
            const auto& store = _stores[i];
            *p++              = store.id;
            *p++              = static_cast<uint8_t>(store.bytes.size);
            if (store.bytes.size) std::memcpy(p, store.bytes.data, store.bytes.size);
            p += store.bytes.size;
        }
        return dst.commit(size);
    }

private:
    detail::ResponseStore _stores[bytecode::kMaxStoreSlots]{};
    uint8_t _count{};
};

/*! @brief Store spans borrow the input frame, which must outlive their use. */
class ResponseDecoder {
public:
    result_t<void> decode(data::ConstDataSpan src)
    {
        *this = {};
        bus::wire::FieldReader r{src};
        uint8_t raw, flags, count = 0;
        const auto invalid = [this]() -> result_t<void> {
            *this = {};
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        };
        if (src.size > frame::kMaxPayload || !r.u8(raw) || !r.u8(flags) || (flags & ~kRespFlagHasOutcome))
            return invalid();
        _status = mapRemoteError(static_cast<int8_t>(raw));
        if (_status != error::error_t::OK && !detail::readLength(r, _offset)) return invalid();
        if (flags & kRespFlagHasOutcome) {
            if (r.n < 4) return invalid();
            const auto operation    = static_cast<error::error_t>(static_cast<int8_t>(r.p[0]));
            const auto ending       = static_cast<bus::EndState>(r.p[1]);
            const auto ending_error = static_cast<error::error_t>(static_cast<int8_t>(r.p[2]));
            const auto stage        = static_cast<bus::TransferStage>(r.p[3]);
            if (!detail::validOutcome(operation, ending, ending_error, stage)) return invalid();
            _outcome = bus::TransferResult<void>::failure(operation, ending, stage, ending_error);
            r.p += 4;
            r.n -= 4;
        }
        if (!r.u8(count) || count > bytecode::kMaxStoreSlots) return invalid();
        for (size_t i = 0; i < count; ++i) {
            uint8_t id;
            size_t length;
            if (!r.u8(id) || !detail::readLength(r, length) || length > r.n) return invalid();
            for (size_t j = 0; j < i; ++j) {
                if (_stores[j].id == id) return invalid();
            }
            _stores[i] = {id, {r.p, length}};
            r.p += length;
            r.n -= length;
        }
        if (r.n) return invalid();
        _count       = count;
        _has_outcome = (flags & kRespFlagHasOutcome) != 0;
        _valid       = true;
        return {};
    }
    bool statusReported() const
    {
        return _valid;
    }
    error::error_t reportedStatus() const
    {
        return _valid ? _status : error::error_t::PROTOCOL_ERROR;
    }
    size_t reportedOffset() const
    {
        return _valid ? _offset : 0;
    }
    bool outcomeReported() const
    {
        return _has_outcome;
    }
    const bus::TransferResult<void>& reportedOutcome() const
    {
        return _outcome;
    }
    data::ConstDataSpan storedData(uint8_t id) const
    {
        for (size_t i = 0; i < _count; ++i) {
            if (_stores[i].id == id) return _stores[i].bytes;
        }
        return {};
    }

private:
    detail::ResponseStore _stores[bytecode::kMaxStoreSlots]{};
    size_t _offset{};
    error::error_t _status{};
    bus::TransferResult<void> _outcome = bus::TransferResult<void>::success(bus::EndState::NotRun);
    uint8_t _count{};
    bool _valid{};
    bool _has_outcome{};
};

class EventEncoder {
public:
    static result_t<void> gpioState(data::Sink& dst, const types::gpio_number_t* pins, const bool* levels, size_t count)
    {
        if (count > (frame::kMaxPayload - 2) / 3) return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        if (count && (!pins || !levels)) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        const auto size = 2 + 3 * count;
        auto span       = detail::reserveMessage(dst, size);
        if (!span.has_value()) return lhal::v2::make_unexpected(span.error());
        auto* p = span->data;
        *p++    = kEventGpioState;
        *p++    = static_cast<uint8_t>(count);
        for (size_t i = 0; i < count; ++i) {
            bus::wire::putU16(p, static_cast<uint16_t>(pins[i]));
            p[2] = levels[i] ? 1 : 0;
            p += 3;
        }
        return dst.commit(size);
    }
};

class EventDecoder {
public:
    using gpio_event_fn_t = void (*)(void*, types::gpio_number_t, bool);
    static result_t<void> decode(data::ConstDataSpan src, gpio_event_fn_t handler, void* ctx)
    {
        const auto invalid = lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        if (!src.data || !src.size || src.size > frame::kMaxPayload) return invalid;
        if (src.data[0] != kEventGpioState) return {};
        if (src.size < 2 || src.size != 2u + 3u * src.data[1]) return invalid;
        for (size_t i = 4; i < src.size; i += 3) {
            if (src.data[i] > 1) return invalid;
        }
        if (handler) {
            for (size_t i = 2; i < src.size; i += 3) {
                handler(ctx, static_cast<types::gpio_number_t>(bus::wire::getU16(src.data + i)), src.data[i + 2] != 0);
            }
        }
        return {};
    }
};

}  // namespace lhal::v2::remote
#endif
