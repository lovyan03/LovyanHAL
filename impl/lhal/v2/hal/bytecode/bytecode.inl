// SPDX-License-Identifier: MIT
#ifndef LHAL_BYTECODE_BYTECODE_INL_
#define LHAL_BYTECODE_BYTECODE_INL_

#include <lhal/v2/hal/runtime/runtime.hpp>
#include "lhal/v2/hal/bytecode/bytecode_internal.hpp"

#include <string.h>
#include <algorithm>

namespace lhal::v2::bytecode {

namespace {
using error_t = lhal::v2::error::error_t;

using bus::wire::FieldReader;
using bus::wire::putU16;
using bus::wire::putU32;
using bus::wire::putU64;

using detail::beginBoundAccess;
using detail::beginSpiAccess;
using detail::checkedAdd;
using detail::checkedPayload;
using detail::decodeMeta;
using detail::encodeVarU32;
using detail::finishSpiTransaction;
using detail::requireAccessor;
using detail::takeInterval;
using detail::transferWithEnding;
using detail::varU32Size;

// ---- transfer meta ----------------------------------------------------------

using detail::kSPIMetaSize;

size_t i2cMetaSize(const i2c::TransferDesc& desc)
{
    return 1 + desc.prefix_len;
}

void encodeMeta(uint8_t* dst, const i2c::TransferDesc& desc)
{
    dst[0] = desc.prefix_len;
    ::memcpy(dst + 1, desc.prefix, desc.prefix_len);
}

void encodeMeta(uint8_t* dst, const spi::TransferDesc& desc)
{
    detail::encodeSpiMeta(dst, desc);
}

// Grow a peek until it can lend `need` bytes. Returns BUFFER_UNDERFLOW
// when two consecutive peeks make no progress: a truncated script, a
// scratch smaller than the instruction, or a stream that stayed silent
// for a whole timeout period (StreamSource::peek blocks for the missing
// bytes up to the reader's timeouts, so byte gaps don't trip this).
result_t<data::ConstDataSpan> peekAtLeast(data::Source& src, size_t need)
{
    size_t prev = static_cast<size_t>(-1);
    for (;;) {
        auto peeked = src.peek(need);
        if (!peeked.has_value()) {
            return lhal::v2::make_unexpected(peeked.error());
        }
        if (peeked.value().size >= need) {
            return peeked.value();
        }
        if (peeked.value().size == prev) {
            return lhal::v2::make_unexpected(error_t::BUFFER_UNDERFLOW);
        }
        prev = peeked.value().size;
    }
}

uint64_t saturatingAddU64(uint64_t a, uint64_t b)
{
    return (UINT64_MAX - a < b) ? UINT64_MAX : (a + b);
}

uint32_t readBigEndianU32(const uint8_t* src, uint8_t bytes)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < bytes; ++i) {
        v = (v << 8) | src[i];
    }
    return v;
}

}  // namespace

namespace detail {

bool decodeMeta(data::ConstDataSpan src, i2c::TransferDesc& desc)
{
    FieldReader r{src};
    if (!r.u8(desc.prefix_len) || desc.prefix_len > i2c::TransferDesc::PREFIX_CAPACITY || r.n < desc.prefix_len) {
        return false;
    }
    ::memcpy(desc.prefix, r.p, desc.prefix_len);
    return true;
}

bool decodeMeta(data::ConstDataSpan src, spi::TransferDesc& desc)
{
    if (src.size < kSPIMetaSize) {
        return false;
    }
    FieldReader r{src};
    uint8_t flags = 0, cmd_dc = 0, addr_dc = 0, data_dc = 0;
    (void)r.u8(flags);
    (void)r.u8(cmd_dc);
    (void)r.u8(addr_dc);
    (void)r.u8(data_dc);
    (void)r.u32(desc.command);
    (void)r.u32(desc.address);
    (void)r.u8(desc.command_bytes);
    (void)r.u8(desc.address_bytes);
    (void)r.u8(desc.dummy_cycles);
    uint8_t widths = 0;
    (void)r.u8(widths);
    desc.override_line_widths = (widths & 0x80) != 0;
    desc.line_widths.command  = static_cast<spi::LaneWidth>(widths & 0x03);
    desc.line_widths.address  = static_cast<spi::LaneWidth>((widths >> 2) & 0x03);
    desc.line_widths.data     = static_cast<spi::LaneWidth>((widths >> 4) & 0x03);
    desc.dc_level_valid       = (flags & 0x01) != 0;
    desc.dc_level             = (flags & 0x02) != 0;
    desc.command_dc_level     = static_cast<int8_t>(cmd_dc);
    desc.address_dc_level     = static_cast<int8_t>(addr_dc);
    desc.data_dc_level        = static_cast<int8_t>(data_dc);
    return true;
}

}  // namespace detail

void detail::encodeSpiMeta(uint8_t* dst, const spi::TransferDesc& desc)
{
    dst[0] = static_cast<uint8_t>((desc.dc_level_valid ? 0x01 : 0x00) | (desc.dc_level ? 0x02 : 0x00));
    dst[1] = static_cast<uint8_t>(desc.command_dc_level);
    dst[2] = static_cast<uint8_t>(desc.address_dc_level);
    dst[3] = static_cast<uint8_t>(desc.data_dc_level);
    putU32(dst + 4, desc.command);
    putU32(dst + 8, desc.address);
    dst[12] = desc.command_bytes;
    dst[13] = desc.address_bytes;
    dst[14] = desc.dummy_cycles;
    dst[15] = static_cast<uint8_t>((desc.override_line_widths ? 0x80 : 0x00) |
                                   (static_cast<uint8_t>(desc.line_widths.command) & 0x03) |
                                   ((static_cast<uint8_t>(desc.line_widths.address) & 0x03) << 2) |
                                   ((static_cast<uint8_t>(desc.line_widths.data) & 0x03) << 4));
}

// ---- BytecodeEncoder --------------------------------------------------------

result_t<data::DataSpan> BytecodeEncoder::beginInstruction(OpCode opcode, size_t payload_size)
{
    // The length field includes the opcode and is encoded as u32. Reject both
    // host-size overflow and values that only fit size_t on a 64-bit host.
    constexpr size_t kMaxPayloadSize = static_cast<size_t>(UINT32_MAX) - 1;
    if (payload_size > kMaxPayloadSize || payload_size > static_cast<size_t>(-1) - 6) {
        LHAL_ASSERT(false, "bytecode instruction length exceeds the u32 wire limit");
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const size_t size_field  = 1 + payload_size;
    const uint32_t wire_size = static_cast<uint32_t>(size_field);
    const size_t prefix      = detail::lenVarSize(wire_size);
    const size_t total       = prefix + size_field;
    auto reserved            = _sink->reserve(total);
    if (!reserved.has_value()) {
        return lhal::v2::make_unexpected(reserved.error());
    }
    if (reserved.value().size < total) {
        return lhal::v2::make_unexpected(_sink->closed() ? error_t::CLOSED : error_t::BUFFER_OVERFLOW);
    }
    uint8_t* p = reserved.value().data;
    detail::encodeLenVar(p, wire_size);
    p[prefix]   = static_cast<uint8_t>(opcode);
    _instr_size = total;
    return data::DataSpan{p + prefix + 1, payload_size};
}

result_t<void> BytecodeEncoder::emit(void)
{
    return _sink->commit(_instr_size);
}

result_t<void> BytecodeEncoder::delayMs(uint32_t ms)
{
    const size_t width = varU32Size(ms);
    auto payload       = beginInstruction(OpCode::DelayMs, width);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    encodeVarU32(payload.value().data, ms, width);
    return emit();
}

result_t<void> BytecodeEncoder::delayUs(uint32_t us)
{
    const size_t width = varU32Size(us);
    auto payload       = beginInstruction(OpCode::DelayUs, width);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    encodeVarU32(payload.value().data, us, width);
    return emit();
}

result_t<void> BytecodeEncoder::i2cMaskedWrite(uint8_t bus_id, data::ConstDataSpan reg, uint8_t mask, uint8_t value)
{
    if (bus_id >= kMaxBusBindings || reg.data == nullptr || reg.size == 0 || reg.size > 2 || mask == 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload = beginInstruction(OpCode::I2cMaskedWrite, 4 + reg.size);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = bus_id;
    p[1]       = static_cast<uint8_t>(reg.size);
    ::memcpy(p + 2, reg.data, reg.size);
    p[2 + reg.size] = mask;
    p[3 + reg.size] = value;
    return emit();
}

result_t<void> BytecodeEncoder::i2cWaitReady(uint8_t bus_id, uint32_t timeout_us, uint32_t interval_us)
{
    if (bus_id >= kMaxBusBindings || interval_us == 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload = beginInstruction(OpCode::I2cWaitReady, 9);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = bus_id;
    putU32(p + 1, timeout_us);
    putU32(p + 5, interval_us);
    return emit();
}

result_t<void> BytecodeEncoder::spiWriteCmdList(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs,
                                                data::ConstDataSpan entries)
{
    if (bus_id >= kMaxBusBindings || cmd_bytes > 4 || addr_bytes > 4 ||
        (entries.data == nullptr && entries.size != 0)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = checkedPayload(2, entries.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::SpiWriteCmdList, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = bus_id;
    p[1]       = static_cast<uint8_t>((cmd_bytes & 0x07u) | ((addr_bytes & 0x07u) << 3) | (keep_cs ? 0x40u : 0x00u));
    if (entries.size != 0) {
        ::memcpy(p + 2, entries.data, entries.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::configure(uint8_t bus_id, const i2c::MasterAccessConfig& cfg)
{
    if (cfg.stall_limit && !cfg.stall_limit->representable()) return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    auto payload = beginInstruction(OpCode::BusConfigure, 2 + bus::WireCodec<i2c::MasterAccessConfig>::kSize);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::I2C);
    p[1]       = bus_id;
    bus::WireCodec<i2c::MasterAccessConfig>::encode(p + 2, cfg);
    return emit();
}

result_t<void> BytecodeEncoder::configure(uint8_t bus_id, const spi::MasterAccessConfig& cfg)
{
    if (!spi::detail::validAccessConfig(cfg)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload = beginInstruction(OpCode::BusConfigure, 2 + bus::WireCodec<spi::MasterAccessConfig>::kSize);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::SPI);
    p[1]       = bus_id;
    bus::WireCodec<spi::MasterAccessConfig>::encode(p + 2, cfg);
    return emit();
}

result_t<void> BytecodeEncoder::configure(uint8_t bus_id, const uart::AccessConfig& cfg)
{
    if (!cfg.ioWaitsRepresentable()) return lhal::v2::make_unexpected(error_t::UNSUPPORTED);

    auto payload = beginInstruction(OpCode::BusConfigure, 2 + bus::WireCodec<uart::AccessConfig>::kSize);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::UART);
    p[1]       = bus_id;
    bus::WireCodec<uart::AccessConfig>::encode(p + 2, cfg);
    return emit();
}

result_t<void> BytecodeEncoder::configure(types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan cfg_bytes)
{
    if (cfg_bytes.data == nullptr && cfg_bytes.size != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = checkedAdd(static_cast<size_t>(2), cfg_bytes.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::BusConfigure, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(kind);
    p[1]       = bus_id;
    if (cfg_bytes.size != 0) {
        ::memcpy(p + 2, cfg_bytes.data, cfg_bytes.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::configure(uint8_t bus_id, const i2s::AccessConfig& cfg)
{
    if (!cfg.ioWaitsRepresentable()) return lhal::v2::make_unexpected(error_t::UNSUPPORTED);

    auto payload = beginInstruction(OpCode::BusConfigure, 2 + bus::WireCodec<i2s::AccessConfig>::kSize);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::I2S);
    p[1]       = bus_id;
    bus::WireCodec<i2s::AccessConfig>::encode(p + 2, cfg);
    return emit();
}

result_t<void> BytecodeEncoder::configure(uint8_t bus_id, const pdm::AccessConfig& cfg)
{
    if (!cfg.ioWaitsRepresentable()) return lhal::v2::make_unexpected(error_t::UNSUPPORTED);

    auto payload = beginInstruction(OpCode::BusConfigure, 2 + bus::WireCodec<pdm::AccessConfig>::kSize);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::PDM);
    p[1]       = bus_id;
    bus::WireCodec<pdm::AccessConfig>::encode(p + 2, cfg);
    return emit();
}

result_t<void> BytecodeEncoder::transfer(uint8_t bus_id, const i2c::TransferDesc& desc, data::ConstDataSpan src,
                                         size_t rx_len, uint8_t store_id)
{
    if (rx_len > UINT32_MAX) {
        LHAL_ASSERT(false, "I2C rx_len exceeds the u32 wire limit");
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    if (desc.prefix_len > i2c::TransferDesc::PREFIX_CAPACITY || (src.data == nullptr && src.size != 0)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const uint32_t wire_rx_len = static_cast<uint32_t>(rx_len);
    const size_t meta_size     = i2cMetaSize(desc);
    auto payload_size          = checkedPayload(3 + detail::lenVarSize(wire_rx_len) + 1, meta_size, src.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::BusTransfer, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::I2C);
    p[1]       = bus_id;
    p[2]       = store_id;
    size_t at  = 3 + detail::encodeLenVar(p + 3, wire_rx_len);
    p[at++]    = static_cast<uint8_t>(meta_size);
    encodeMeta(p + at, desc);
    at += meta_size;
    if (src.size != 0) {
        ::memcpy(p + at, src.data, src.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::transfer(uint8_t bus_id, const spi::TransferDesc& desc, data::ConstDataSpan src,
                                         size_t rx_len, uint8_t store_id)
{
    if (rx_len > UINT32_MAX) {
        LHAL_ASSERT(false, "SPI rx_len exceeds the u32 wire limit");
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    if (src.data == nullptr && src.size != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    // The meta packs each width into 2 bits; an out-of-range value would be
    // masked into a different, valid width instead of reaching the server's
    // structural check.
    if (desc.override_line_widths && !spi::detail::validLaneWidths(desc.line_widths)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const uint32_t wire_rx_len = static_cast<uint32_t>(rx_len);
    auto payload_size          = checkedPayload(3 + detail::lenVarSize(wire_rx_len) + 1, kSPIMetaSize, src.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::BusTransfer, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::SPI);
    p[1]       = bus_id;
    p[2]       = store_id;
    size_t at  = 3 + detail::encodeLenVar(p + 3, wire_rx_len);
    p[at++]    = static_cast<uint8_t>(kSPIMetaSize);
    encodeMeta(p + at, desc);
    at += kSPIMetaSize;
    if (src.size != 0) {
        ::memcpy(p + at, src.data, src.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::uartTransfer(uint8_t bus_id, data::ConstDataSpan src, size_t rx_len, uint8_t store_id)
{
    if (rx_len > UINT32_MAX) {
        LHAL_ASSERT(false, "UART rx_len exceeds the u32 wire limit");
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    if (src.data == nullptr && src.size != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const uint32_t wire_rx_len = static_cast<uint32_t>(rx_len);
    auto payload_size          = checkedPayload(3 + detail::lenVarSize(wire_rx_len) + 1, src.size);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::BusTransfer, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(types::bus_kind_t::UART);
    p[1]       = bus_id;
    p[2]       = store_id;
    size_t at  = 3 + detail::encodeLenVar(p + 3, wire_rx_len);
    p[at++]    = 0;  // no meta
    if (src.size != 0) {
        ::memcpy(p + at, src.data, src.size);
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioSetMode(types::gpio_mode_t mode, const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto pin_bytes = checkedAdd(count, count);
    if (!pin_bytes.has_value()) {
        return lhal::v2::make_unexpected(pin_bytes.error());
    }
    auto payload_size = checkedPayload(1, pin_bytes.value());
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioSetMode, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(mode);
    for (size_t i = 0; i < count; ++i) {
        putU16(p + 1 + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioWriteHigh(const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = checkedAdd(count, count);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioWriteHigh, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    for (size_t i = 0; i < count; ++i) {
        putU16(payload.value().data + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioWriteLow(const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto payload_size = checkedAdd(count, count);
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioWriteLow, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    for (size_t i = 0; i < count; ++i) {
        putU16(payload.value().data + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioRead(uint8_t store_id, const types::gpio_number_t* pins, size_t count)
{
    if (pins == nullptr && count != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    auto pin_bytes = checkedAdd(count, count);
    if (!pin_bytes.has_value()) {
        return lhal::v2::make_unexpected(pin_bytes.error());
    }
    auto payload_size = checkedPayload(1, pin_bytes.value());
    if (!payload_size.has_value()) {
        return lhal::v2::make_unexpected(payload_size.error());
    }
    auto payload = beginInstruction(OpCode::GpioRead, payload_size.value());
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = store_id;
    for (size_t i = 0; i < count; ++i) {
        putU16(p + 1 + i * 2, static_cast<uint16_t>(pins[i]));
    }
    return emit();
}

result_t<void> BytecodeEncoder::gpioPortRead(uint8_t store_id, types::gpio_slot_t slot, uint8_t port_index)
{
    auto payload = beginInstruction(OpCode::GpioPortRead, 3);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = store_id;
    p[1]       = static_cast<uint8_t>(slot);
    p[2]       = port_index;
    return emit();
}

result_t<void> BytecodeEncoder::gpioPortWrite(types::gpio_slot_t slot, uint8_t port_index, uint32_t set_mask,
                                              uint32_t clear_mask)
{
    auto payload = beginInstruction(OpCode::GpioPortWrite, 10);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    uint8_t* p = payload.value().data;
    p[0]       = static_cast<uint8_t>(slot);
    p[1]       = port_index;
    putU32(p + 2, set_mask);
    putU32(p + 6, clear_mask);
    return emit();
}

result_t<void> BytecodeEncoder::busAccessBegin(types::bus_kind_t kind, uint8_t bus_id)
{
    auto payload = beginInstruction(OpCode::BusAccessBegin, 2);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    payload.value().data[0] = static_cast<uint8_t>(kind);
    payload.value().data[1] = bus_id;
    return emit();
}

result_t<void> BytecodeEncoder::busAccessEnd(types::bus_kind_t kind, uint8_t bus_id)
{
    auto payload = beginInstruction(OpCode::BusAccessEnd, 2);
    if (!payload.has_value()) {
        return lhal::v2::make_unexpected(payload.error());
    }
    payload.value().data[0] = static_cast<uint8_t>(kind);
    payload.value().data[1] = bus_id;
    return emit();
}

result_t<void> BytecodeEncoder::end(void)
{
    auto reserved = _sink->reserve(1);
    if (!reserved.has_value()) {
        return lhal::v2::make_unexpected(reserved.error());
    }
    if (reserved.value().size < 1) {
        return lhal::v2::make_unexpected(_sink->closed() ? error_t::CLOSED : error_t::BUFFER_OVERFLOW);
    }
    reserved.value().data[0] = 0x00;  // LenVar 0 = terminator
    return _sink->commit(1);
}

// ---- BytecodeRunner ---------------------------------------------------------

namespace detail {
error_t endResultWireError(const bus::EndResult& result)
{
    const auto projected = bus::detail::accessEndResult(result);
    if (!projected.has_value()) return projected.error();
    return error_t::OK;
}
}  // namespace detail

namespace {

using RunnerBusBinding = detail::RunnerBusBinding;

result_t<void> i2cConfigure(RunnerBusBinding& binding, data::ConstDataSpan cfg_bytes)
{
    auto* acc = static_cast<i2c::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    i2c::MasterAccessConfig cfg = acc->getConfig();
    auto decoded                = bus::WireCodec<i2c::MasterAccessConfig>::decode(cfg_bytes, cfg);
    if (!decoded.has_value()) {
        return decoded;
    }
    return acc->setConfig(cfg);
}

result_t<void> spiConfigure(RunnerBusBinding& binding, data::ConstDataSpan cfg_bytes)
{
    auto* acc = static_cast<spi::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    spi::MasterAccessConfig cfg = acc->getConfig();
    bus::WireCodec<spi::MasterAccessConfig>::decodePrefix(cfg_bytes, cfg);
    return acc->setConfig(cfg);
}

result_t<void> uartConfigure(RunnerBusBinding& binding, data::ConstDataSpan cfg_bytes)
{
    // The combined registration also records its two directions, so one
    // path serves the combined and the one-direction bindings.
    auto* tx = static_cast<uart::TxAccessor*>(binding.tx);
    auto* rx = static_cast<uart::RxAccessor*>(binding.rx);
    if (tx == nullptr && rx == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    // Pre-check both directions before either setConfig() runs, so a
    // one-sided update that could not be rolled back cannot happen.
    if ((tx != nullptr && tx->inAccess()) || (rx != nullptr && rx->inAccess())) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    uart::AccessConfig tx_original{};
    if (tx != nullptr) {
        tx_original = tx->getConfig();
        auto tx_cfg = tx_original;
        bus::WireCodec<uart::AccessConfig>::decodePrefix(cfg_bytes, tx_cfg);
        auto configured = tx->setConfig(tx_cfg);
        if (!configured.has_value()) {
            return configured;
        }
    }
    if (rx != nullptr) {
        auto rx_cfg = rx->getConfig();
        bus::WireCodec<uart::AccessConfig>::decodePrefix(cfg_bytes, rx_cfg);
        auto rx_configured = rx->setConfig(rx_cfg);
        if (!rx_configured.has_value()) {
            // Keep the pair atomic: a failed RX apply must not leave TX
            // running with the new configuration alone.
            if (tx != nullptr) {
                (void)tx->setConfig(tx_original);
            }
            return rx_configured;
        }
    }
    return {};
}

result_t<void> i2sConfigure(RunnerBusBinding& binding, data::ConstDataSpan cfg_bytes)
{
    auto* tx = static_cast<i2s::TxAccessor*>(binding.tx);
    auto* rx = static_cast<i2s::RxAccessor*>(binding.rx);
    if (tx == nullptr && rx == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    // Each direction owns its configuration and acquisition wait. Decode
    // and pre-validate BOTH directions before applying either, so a
    // one-sided update that could not be rolled back cannot happen.
    auto valid_format = [](const i2s::AccessConfig& cfg) {
        return cfg.bits_per_sample == 16 && (cfg.channels == 1 || cfg.channels == 2);
    };
    i2s::AccessConfig tx_cfg{};
    i2s::AccessConfig rx_cfg{};
    if (tx != nullptr) {
        if (tx->inAccess()) {
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        }
        tx_cfg = tx->getConfig();
        bus::WireCodec<i2s::AccessConfig>::decodePrefix(cfg_bytes, tx_cfg);
        if (!valid_format(tx_cfg)) {
            return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
        }
    }
    if (rx != nullptr) {
        if (rx->inAccess()) {
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        }
        rx_cfg = rx->getConfig();
        bus::WireCodec<i2s::AccessConfig>::decodePrefix(cfg_bytes, rx_cfg);
        if (!valid_format(rx_cfg)) {
            return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
        }
    }
    i2s::AccessConfig tx_original{};
    bool tx_applied = false;
    if (tx != nullptr) {
        tx_original = tx->getConfig();
        auto s      = tx->setConfig(tx_cfg);
        if (!s.has_value()) {
            return s;
        }
        tx_applied = true;
    }
    if (rx != nullptr) {
        auto s = rx->setConfig(rx_cfg);
        if (!s.has_value()) {
            if (tx_applied) {
                (void)tx->setConfig(tx_original);
            }
            return s;
        }
    }
    return {};
}

result_t<void> pdmConfigure(RunnerBusBinding& binding, data::ConstDataSpan cfg_bytes)
{
    auto* rx = static_cast<pdm::RxAccessor*>(binding.rx);
    auto ok  = requireAccessor(rx);
    if (!ok.has_value()) {
        return ok;
    }
    pdm::AccessConfig cfg = rx->getConfig();
    bus::WireCodec<pdm::AccessConfig>::decodePrefix(cfg_bytes, cfg);
    return rx->setConfig(cfg);
}

template <class T>
void captureOutcome(RunnerBusBinding& binding, const bus::TransferResult<T>& result)
{
    binding.has_outcome = true;
    binding.outcome =
        bus::TransferResult<void>::failure(result.operation(), result.ending(), result.stage(), result.endingError());
}

}  // namespace

namespace detail {

// An expired receipt interval is refused here (unless the request asked for
// an immediate attempt), so callers do not test the returned wait again.
result_t<bus::Wait> takeInterval(RunnerBusBinding& binding, bus::Wait fallback, bool consume)
{
    if (binding.has_pending_interval) {
        if (consume && !binding.require_pending_interval) binding.has_pending_interval = false;
        auto remaining = bus::remainingWait(binding.pending_interval, service::sharedNowUs());
        if (!remaining.forever() && remaining.microseconds() == 0 && !binding.request_wait_immediate) {
            return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
        }
        return remaining;
    }
    if (binding.require_pending_interval) return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    return fallback;
}

result_t<void> beginSpiAccess(RunnerBusBinding& binding, spi::MasterAccessor& accessor, bus::Wait wait,
                              bool has_receipt, bool deferred_tx, bool immediate)
{
    auto ending = bus::EndResult::notRun();
    auto begun  = [&]() {
        if (!has_receipt) return spi::detail::DeferredTx::begin(accessor, deferred_tx, ending);
        if (immediate) return spi::detail::DeferredTx::begin(accessor, deferred_tx, ending, bus::WaitFor::us(0));
        bus::OperationRuntime receipt;
        receipt.begin(service::sharedNowUs(), wait, bus::OperationMode::TxRx);
        bus::detail::ScopedReceiptInterval guard{accessor, receipt};
        return spi::detail::DeferredTx::begin(accessor, deferred_tx, ending);
    }();
    if (begun.has_value()) {
        binding.spi_recovery_pending = false;
    } else {
        if (ending.ending() == bus::EndState::Stuck) binding.spi_recovery_pending = true;
        captureOutcome(binding, bus::TransferResult<void>::failure(begun.error(), ending.ending(),
                                                                   bus::TransferStage::Begin, ending.endingError()));
    }
    return begun;
}

// The transfer wire result has one ending error slot. A separate close
// operation error can travel there as Unknown, without claiming the wire
// is stuck merely because an operation (such as TX drain) failed.
bus::TransferResult<void> transferWithEnding(error_t operation, const bus::EndResult& ended, bus::TransferStage stage)
{
    if (ended.endingError() == error_t::OK && ended.operation() != error_t::OK) {
        const auto state = ended.ending() == bus::EndState::Stuck ? bus::EndState::Stuck : bus::EndState::Unknown;
        return bus::TransferResult<void>::failure(operation, state, stage,
                                                  bus::detail::accessFailureCode(ended.operation()));
    }
    return bus::TransferResult<void>::failure(operation, ended.ending(), stage, ended.endingError());
}

bus::EndResult finishSpiTransaction(RunnerBusBinding& binding, spi::MasterAccessor& accessor, error_t drain_error)
{
    auto ended = bus::EndResult::notRun();
    if (error::isError(drain_error)) {
        ended = spi::detail::DeferredTx::finishStuck(accessor, drain_error);
    } else if (accessor.inAccess()) {
        ended = bus::detail::AccessEnd::finish(accessor);
    } else {
        ended = spi::detail::DeferredTx::recover(accessor);
    }
    // Force-ending a stream also closes its enclosing protocol transaction.
    // Retain the depth if an explicit End must retry a failed wire release.
    binding.spi_recovery_pending = ended.ending() == bus::EndState::Stuck;
    if (!binding.spi_recovery_pending) {
        binding.protocol_transaction_depth = 0;
    }
    return ended;
}

}  // namespace detail

namespace {

// A nonempty inline receive without a store uses a bounded sink. Keep
// one bus transaction even when it spans many reservations.
class DiscardSink final : public data::Sink {
public:
    explicit DiscardSink(size_t remaining) : remaining_{remaining}
    {
    }
    result_t<data::DataSpan> reserve(size_t max_len) override
    {
        lent_ = std::min(std::min(max_len, remaining_), sizeof(bytes_));
        return data::DataSpan{bytes_, lent_};
    }
    result_t<void> commit(size_t n) override
    {
        if (n > lent_) return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
        remaining_ -= n;
        lent_ = 0;
        return {};
    }
    bool closed() const override
    {
        return remaining_ == 0;
    }

private:
    uint8_t bytes_[64];
    size_t remaining_, lent_ = 0;
};
template <class A, class Desc>
result_t<bus::TransferTotals> transferInline(A& acc, const Desc& desc, data::ConstDataSpan src, data::DataSpan dst)
{
    if (dst.data || !dst.size) {
        if constexpr (std::is_same_v<A, spi::MasterAccessor>)
            return spi::detail::TransferCompletion::transfer(acc, desc, src, dst);
        else
            return acc.transfer(desc, src, dst);
    }
    // RX transfers join before returning, including on SPI.
    data::MemorySource tx{src};
    DiscardSink sink{dst.size};
    return acc.transfer(desc, src.size ? &tx : nullptr, src.size, &sink, dst.size);
}
template <class A>
result_t<bus::TransferTotals> transferInline(A& acc, data::ConstDataSpan src, data::DataSpan dst)
{
    if (dst.data || !dst.size) return acc.transfer(src, dst);
    data::MemorySource tx{src};
    DiscardSink sink{dst.size};
    return acc.transfer(tx, src.size, sink, dst.size);
}
template <class A>
result_t<size_t> readInline(A& acc, data::DataSpan dst)
{
    if (dst.data || !dst.size) return acc.read(dst);
    DiscardSink sink{dst.size};
    return acc.read(sink, dst.size);
}

result_t<void> i2cTransfer(RunnerBusBinding& binding, data::ConstDataSpan meta, data::ConstDataSpan src,
                           data::DataSpan dst, size_t& actual_tx_len, size_t& actual_rx_len)
{
    auto* acc = static_cast<i2c::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    i2c::TransferDesc desc;
    if (!decodeMeta(meta, desc)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const bool borrowed = acc->inAccess();
    result_t<void> begin{};
    if (!borrowed) {
        const bool has_receipt_interval = binding.has_pending_interval;
        auto interval                   = takeInterval(binding, bus::WaitForever{});
        if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
        begin = beginBoundAccess(*acc, *interval, has_receipt_interval, binding.request_wait_immediate);
    }
    if (!begin.has_value()) {
        return lhal::v2::make_unexpected(begin.error());
    }
    auto result = transferInline(*acc, desc, src, dst);
    auto ended  = i2c::detail::TransferOutcomeObserver::ending(*acc);
    if (!borrowed) ended = bus::detail::AccessEnd::finish(*acc);
    const auto status = acc->getLastTransferStatus();
    const auto stage  = status.has_value() ? status->stage : bus::TransferStage::Unknown;
    captureOutcome(binding, transferWithEnding(result.has_value() ? error_t::OK : result.error(), ended, stage));
    if (!result.has_value()) return lhal::v2::make_unexpected(result.error());
    actual_tx_len = result->tx;
    actual_rx_len = result->rx;
    return {};
}

result_t<void> spiTransfer(RunnerBusBinding& binding, data::ConstDataSpan meta, data::ConstDataSpan src,
                           data::DataSpan dst, size_t& actual_tx_len, size_t& actual_rx_len)
{
    auto* acc = static_cast<spi::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    spi::TransferDesc desc;
    if (!decodeMeta(meta, desc)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const bool borrowed = acc->inAccess();
    if (!borrowed && binding.protocol_transaction_depth != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    const bool has_receipt_interval = binding.has_pending_interval;
    auto interval                   = takeInterval(binding, bus::WaitForever{});
    if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
    if (!borrowed) {
        auto begun =
            beginSpiAccess(binding, *acc, *interval, has_receipt_interval, false, binding.request_wait_immediate);
        if (!begun.has_value()) return begun;
    }
    // The request frame owns these inline bytes, even under a borrowed Access.
    auto result = transferInline(*acc, desc, src, dst);
    auto end    = bus::EndResult::notRun();
    if (!borrowed) {
        end = bus::detail::AccessEnd::finish(*acc);
    }
    captureOutcome(
        binding, transferWithEnding(result.has_value() ? error_t::OK : result.error(), end, bus::TransferStage::Data));
    if (!result.has_value()) return lhal::v2::make_unexpected(result.error());
    actual_tx_len = result->tx;
    actual_rx_len = result->rx;
    return {};
}

template <class Accessor, class Fn>
auto streamAccess(RunnerBusBinding& binding, Accessor& accessor, Fn fn) -> decltype(fn())
{
    const bool borrowed = accessor.inAccess();
    if (!borrowed) {
        // A deferred stream keeps the same receipt-time interval across all
        // chunks. Each physical access receives its freshly measured remainder.
        auto wait = takeInterval(binding, bus::WaitForever{}, false);
        if (!wait.has_value()) return lhal::v2::make_unexpected(wait.error());
        auto begun = beginBoundAccess(accessor, *wait, binding.has_pending_interval, binding.request_wait_immediate);
        if (!begun.has_value()) return lhal::v2::make_unexpected(begun.error());
    }
    auto result          = fn();
    auto end             = borrowed ? bus::EndResult::notRun() : bus::detail::AccessEnd::finish(accessor);
    const auto operation = result.has_value() ? error_t::OK : result.error();
    captureOutcome(binding, transferWithEnding(operation, end, bus::TransferStage::Data));
    return result;
}

result_t<void> uartTransfer(RunnerBusBinding& binding, data::ConstDataSpan, data::ConstDataSpan src, data::DataSpan dst,
                            size_t& actual_tx_len, size_t& actual_rx_len)
{
    auto* acc = static_cast<uart::Accessor*>(binding.main);
    auto* tx  = static_cast<uart::TxAccessor*>(binding.tx);
    auto* rx  = static_cast<uart::RxAccessor*>(binding.rx);
    if (tx == nullptr && rx == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if ((tx != nullptr && !tx->getConfig().configured()) || (rx != nullptr && !rx->getConfig().configured()))
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    if (acc != nullptr) {
        auto transferred = streamAccess(binding, *acc, [&] {
            auto r = transferInline(*acc, src, dst);
            if (r.has_value()) {
                actual_tx_len = std::min(r->tx, src.size);
                actual_rx_len = std::min(r->rx, dst.size);
            }
            return r;
        });
        if (!transferred.has_value()) return lhal::v2::make_unexpected(transferred.error());
        return {};
    }
    // One-direction binding: reject the missing direction before any I/O.
    if ((src.size != 0 && tx == nullptr) || (dst.size != 0 && rx == nullptr)) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    actual_tx_len = 0;
    actual_rx_len = 0;
    if (src.size == 0 && dst.size == 0) {
        // An empty transfer still opens and closes one access, as it does on
        // a combined binding, so the request deadline and the bus state are
        // checked instead of reporting success unconditionally.
        const auto idle = []() -> result_t<size_t> { return size_t{0}; };
        auto opened     = tx != nullptr ? streamAccess(binding, *tx, idle) : streamAccess(binding, *rx, idle);
        if (!opened.has_value()) return lhal::v2::make_unexpected(opened.error());
        return {};
    }
    if (src.size != 0) {
        auto written = streamAccess(binding, *tx, [&] {
            auto r = tx->write(src);
            // A failed write may still have put bytes on the wire.
            actual_tx_len = std::min(r.has_value() ? *r : tx->partialWriteAccepted(), src.size);
            return r;
        });
        if (!written.has_value()) return lhal::v2::make_unexpected(written.error());
    }
    if (dst.size != 0) {
        auto got = streamAccess(binding, *rx, [&] {
            auto r = readInline(*rx, dst);
            if (r.has_value()) actual_rx_len = std::min(*r, dst.size);
            return r;
        });
        if (!got.has_value()) return lhal::v2::make_unexpected(got.error());
    }
    return {};
}

result_t<void> spiBeginTransaction(RunnerBusBinding& binding)
{
    auto* acc = static_cast<spi::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (binding.protocol_transaction_depth == ~uint32_t{0}) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    if (binding.protocol_transaction_depth != 0) {
        if (!acc->inAccess()) return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        ++binding.protocol_transaction_depth;
        return {};
    }
    const bool has_receipt_interval = binding.has_pending_interval;
    auto interval                   = takeInterval(binding, bus::WaitForever{});
    if (!interval.has_value()) return lhal::v2::make_unexpected(interval.error());
    auto begun = beginSpiAccess(binding, *acc, *interval, has_receipt_interval, false, binding.request_wait_immediate);
    if (begun.has_value()) {
        binding.protocol_transaction_depth = 1;
    }
    return begun;
}

result_t<void> spiEndTransaction(RunnerBusBinding& binding)
{
    auto* acc = static_cast<spi::MasterAccessor*>(binding.main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (binding.protocol_transaction_depth == 0 && !binding.spi_recovery_pending) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (binding.protocol_transaction_depth > 1) {
        --binding.protocol_transaction_depth;
        return {};
    }
    auto end = finishSpiTransaction(binding, *acc);
    // An explicit close must not report a positive, unfinished operation as
    // a successful peer outcome. Preserve its separate termination metadata.
    auto operation = end.operation();
    if (operation != error_t::OK) operation = bus::detail::accessFailureCode(operation);
    captureOutcome(binding, bus::TransferResult<void>::failure(operation, end.ending(), bus::TransferStage::End,
                                                               end.endingError()));
    const auto folded = detail::endResultWireError(end);
    if (folded != error_t::OK) {
        return lhal::v2::make_unexpected(folded);
    }
    return {};
}

const detail::RunnerBusOps kI2COps = {i2cConfigure, i2cTransfer, nullptr, nullptr};

const detail::RunnerBusOps kSPIOps = {spiConfigure, spiTransfer, spiBeginTransaction, spiEndTransaction};

const detail::RunnerBusOps kUARTOps = {uartConfigure, uartTransfer, nullptr, nullptr};

result_t<void> i2sTransfer(RunnerBusBinding& binding, data::ConstDataSpan, data::ConstDataSpan src, data::DataSpan dst,
                           size_t& actual_tx_len, size_t& actual_rx_len)
{
    auto* acc = static_cast<i2s::Accessor*>(binding.main);
    auto* tx  = static_cast<i2s::TxAccessor*>(binding.tx);
    auto* rx  = static_cast<i2s::RxAccessor*>(binding.rx);
    if (tx == nullptr && rx == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if ((acc != nullptr && !acc->getConfig().configured()) || (tx != nullptr && !tx->getConfig().configured()) ||
        (rx != nullptr && !rx->getConfig().configured())) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    actual_tx_len = 0;
    actual_rx_len = 0;
    if (acc != nullptr) {
        auto transferred = streamAccess(binding, *acc, [&] {
            const auto before = acc->getLastTransferStatus();
            auto r            = transferInline(*acc, src, dst);
            if (r.has_value()) {
                actual_tx_len = std::min(r->tx, src.size);
                actual_rx_len = std::min(r->rx, dst.size);
            } else {
                auto status = acc->getLastTransferStatus();
                if (status.has_value() && (!before.has_value() || status->transfer_id != before->transfer_id)) {
                    actual_tx_len = std::min(status->totals.tx, src.size);
                    actual_rx_len = std::min(status->totals.rx, dst.size);
                }
            }
            return r;
        });
        if (!transferred.has_value()) {
            return lhal::v2::make_unexpected(transferred.error());
        }
        actual_tx_len = transferred->tx <= src.size ? transferred->tx : src.size;
        actual_rx_len = transferred->rx <= dst.size ? transferred->rx : dst.size;
        return {};
    }
    if (src.size != 0) {
        if (tx == nullptr) {
            return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
        }
        auto written = streamAccess(binding, *tx, [&] {
            auto r        = tx->write(src);
            actual_tx_len = r.has_value() ? std::min(*r, src.size) : std::min(tx->partialWriteAccepted(), src.size);
            return r;
        });
        if (!written.has_value()) {
            return lhal::v2::make_unexpected(written.error());
        }
        actual_tx_len = written.value() <= src.size ? written.value() : src.size;
    }
    if (dst.size != 0) {
        if (rx == nullptr) {
            return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
        }
        auto got = streamAccess(binding, *rx, [&] {
            const auto before = rx->getLastTransferStatus();
            auto r            = readInline(*rx, dst);
            if (r.has_value()) {
                actual_rx_len = std::min(*r, dst.size);
            } else {
                auto status = rx->getLastTransferStatus();
                if (status.has_value() && (!before.has_value() || status->transfer_id != before->transfer_id)) {
                    actual_rx_len = std::min(status->totals.rx, dst.size);
                }
            }
            return r;
        });
        if (!got.has_value()) {
            return lhal::v2::make_unexpected(got.error());
        }
        actual_rx_len = got.value() <= dst.size ? got.value() : dst.size;
    }
    return {};
}

const detail::RunnerBusOps kI2SOps = {i2sConfigure, i2sTransfer, nullptr, nullptr};

result_t<void> pdmTransfer(RunnerBusBinding& binding, data::ConstDataSpan, data::ConstDataSpan src, data::DataSpan dst,
                           size_t& actual_tx_len, size_t& actual_rx_len)
{
    auto* rx = static_cast<pdm::RxAccessor*>(binding.rx);
    if (rx == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (!rx->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (src.size != 0) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    actual_tx_len = 0;
    auto got      = streamAccess(binding, *rx, [&] {
        auto r = readInline(*rx, dst);
        if (r.has_value()) actual_rx_len = std::min(*r, dst.size);
        return r;
    });
    if (!got.has_value()) {
        return lhal::v2::make_unexpected(got.error());
    }
    actual_rx_len = got.value() <= dst.size ? got.value() : dst.size;
    return {};
}

const detail::RunnerBusOps kPDMOps = {pdmConfigure, pdmTransfer, nullptr, nullptr};

}  // namespace

bool BytecodeRunner::hasBinding(types::bus_kind_t kind, uint8_t bus_id) const
{
    return binding(kind, bus_id) != nullptr;
}

result_t<bus::WaitFor> BytecodeRunner::i2cMaxStallLimit(uint8_t bus_id) const
{
    const auto* registered = binding(types::bus_kind_t::I2C, bus_id);
    if (registered == nullptr || registered->bus == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    return static_cast<const i2c::IBus*>(registered->bus)->maxStallLimit();
}

result_t<bus::BusCapabilities> BytecodeRunner::busCapabilities(types::bus_kind_t kind, uint8_t bus_id) const
{
    const auto* registered = binding(kind, bus_id);
    if (registered == nullptr || registered->bus == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto capabilities = registered->bus->capabilities();
    bus::detail::BusCapabilitiesBuilder builder{capabilities};

    // A physical streaming bus can support both directions while the exposed
    // binding is deliberately Tx-only or Rx-only. Advertise the reachable
    // accessor surface, not the wider provider object behind it.
    if (kind == types::bus_kind_t::UART || kind == types::bus_kind_t::I2S || kind == types::bus_kind_t::PDM) {
        if (registered->tx == nullptr) {
            builder.enable(bus::BusFeature::Transmit, false).clearLimit(bus::BusLimit::MaxAtomicTxBytes);
        }
        if (registered->rx == nullptr) {
            builder.enable(bus::BusFeature::Receive, false).clearLimit(bus::BusLimit::MaxAtomicRxBytes);
        }
        if (registered->tx == nullptr || registered->rx == nullptr) {
            builder.enable(bus::BusFeature::FullDuplex, false);
        }
    }

    capabilities = builder.build();
    if (_has_capability_rx_ceiling && capabilities.supports(bus::BusFeature::Receive)) {
        auto provider_limit = capabilities.limit(bus::BusLimit::MaxAtomicRxBytes);
        builder.setLimit(bus::BusLimit::MaxAtomicRxBytes,
                         provider_limit.has_value() && provider_limit.value() < _capability_rx_ceiling
                             ? provider_limit.value()
                             : _capability_rx_ceiling);
    }
    return builder.build();
}

bus::TransferResult<void> BytecodeRunner::executionOutcome(error_t status) const
{
    if (!_has_execution_outcome) return bus::TransferResult<void>::failure(status, bus::EndState::NotRun);
    if (error::isError(status) && status != bus::detail::foldTransferError(_execution_outcome)) {
        return bus::TransferResult<void>::failure(status, _execution_outcome.ending(), _execution_outcome.stage(),
                                                  _execution_outcome.endingError());
    }
    return _execution_outcome;
}

detail::RunnerBusBinding* BytecodeRunner::binding(types::bus_kind_t kind, uint8_t bus_id)
{
    for (size_t i = 0; i < kMaxBindingSlots; ++i) {
        if (_bindings[i].matches(kind, bus_id)) {
            return &_bindings[i];
        }
    }
    return nullptr;
}

const detail::RunnerBusBinding* BytecodeRunner::binding(types::bus_kind_t kind, uint8_t bus_id) const
{
    for (size_t i = 0; i < kMaxBindingSlots; ++i) {
        if (_bindings[i].matches(kind, bus_id)) {
            return &_bindings[i];
        }
    }
    return nullptr;
}

namespace {

// The bus an accessor is bound to, for a binding that outlives any Access.
struct BindingBus {
    bus::IBus* bus = nullptr;
    // Valid when `bus` is kept open by a wire reference the caller now owns.
    bus::BusHandleToken pin = {};
};

void releaseBindingPin(const bus::BusHandleToken& pin)
{
    if (pin.valid()) {
        auto released = bus::GlobalBusRegistry::instance().releaseWireRef(pin);
        LHAL_ASSERT(released.has_value(), "binding pin was not counted");
        (void)released;
    }
}

// A reference-bound accessor names its bus directly (the caller keeps it
// alive, as before). A handle-bound accessor resolves its bus only inside an
// Access, so the binding takes a wire reference instead: the registry then
// refuses to close the bus while it is registered, which keeps the pointer
// valid for capability queries made outside any Access.
template <class Accessor>
result_t<BindingBus> resolveBindingBus(Accessor& accessor)
{
    BindingBus resolved;
    const auto handle = accessor.handle();
    if (!handle.valid()) {
        if (!accessor.isBound()) {
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        }
        resolved.bus = &accessor.getBus();
        return resolved;
    }
    auto& registry = bus::GlobalBusRegistry::instance();
    const auto pin = handle.token();
    auto retained  = registry.retainWireRef(pin);
    if (!retained.has_value()) {
        return lhal::v2::make_unexpected(retained.error());
    }
    auto entered = registry.enterAccess(pin, handle.kKind, handle.kRole);
    if (!entered.has_value()) {
        releaseBindingPin(pin);
        return lhal::v2::make_unexpected(entered.error());
    }
    resolved.bus = entered.value();
    resolved.pin = pin;
    auto left    = registry.leaveAccess(pin);
    LHAL_ASSERT(left.has_value(), "registry access gate was not entered by this registration");
    (void)left;
    return resolved;
}

template <class CombinedAccessor>
result_t<BindingBus> resolveCombinedBindingBus(CombinedAccessor& accessor)
{
    auto& tx = accessor.tx();
    auto& rx = accessor.rx();
    if (!tx.isBound() || !rx.isBound()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    const auto tx_handle = tx.handle();
    const auto rx_handle = rx.handle();
    if (tx_handle.valid() || rx_handle.valid()) {
        if (!tx_handle.valid() || !rx_handle.valid() || !(tx_handle == rx_handle)) {
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        }
        return resolveBindingBus(tx);
    }
    auto* tx_bus = &tx.getBus();
    auto* rx_bus = &rx.getBus();
    if (tx_bus != rx_bus) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    BindingBus resolved;
    resolved.bus = tx_bus;
    return resolved;
}

}  // namespace

BytecodeRunner::~BytecodeRunner()
{
    // Accessors may already be gone: only the registry references are dropped.
    for (auto& slot : _bindings) {
        if (slot.registered()) {
            releaseBindingPin(slot.pin);
            slot.pin = {};
        }
    }
}

result_t<void> BytecodeRunner::registerBinding(types::bus_kind_t kind, uint8_t bus_id, const detail::RunnerBusOps& ops,
                                               void* main, void* tx, void* rx, bus::IBus* physical_bus,
                                               bus::BusHandleToken pin)
{
    error_t refused                = error_t::OK;
    detail::RunnerBusBinding* slot = nullptr;
    if (bus_id >= kMaxBusBindings || ops.configure == nullptr || physical_bus == nullptr ||
        (main == nullptr && tx == nullptr && rx == nullptr)) {
        refused = error_t::INVALID_ARGUMENT;
    } else if (binding(kind, bus_id) != nullptr) {
        refused = error_t::INVALID_STATE;
    } else if ([&] {
                   // One accessor object may back only one binding: two
                   // slots naming it would share its config/access state
                   // while looking like independent buses (unregistering
                   // one would drop the other's live configuration).
                   for (const auto& other : _bindings) {
                       if (!other.registered()) {
                           continue;
                       }
                       if ((main != nullptr && main == other.main) || (tx != nullptr && tx == other.tx) ||
                           (rx != nullptr && rx == other.rx)) {
                           return true;
                       }
                   }
                   return false;
               }()) {
        refused = error_t::INVALID_STATE;
    } else {
        for (size_t i = 0; i < kMaxBindingSlots; ++i) {
            if (!_bindings[i].registered()) {
                slot = &_bindings[i];
                break;
            }
        }
        if (slot == nullptr) {
            refused = error_t::OUT_OF_RESOURCE;
        }
    }
    if (refused != error_t::OK) {
        releaseBindingPin(pin);
        return lhal::v2::make_unexpected(refused);
    }
    slot->kind                     = kind;
    slot->bus_id                   = bus_id;
    slot->main                     = main;
    slot->tx                       = tx;
    slot->rx                       = rx;
    slot->bus                      = physical_bus;
    slot->pin                      = pin;
    slot->ops                      = &ops;
    slot->require_pending_interval = _request_wait.has_value();
    slot->request_wait_immediate   = _request_wait_immediate;
    if (_request_wait.has_value()) {
        slot->pending_interval.begin(_request_received_us, *_request_wait, bus::OperationMode::Control);
        slot->has_pending_interval = true;
    }
    return {};
}

void BytecodeRunner::unregisterBinding(types::bus_kind_t kind, uint8_t bus_id)
{
    auto* slot = binding(kind, bus_id);
    if (slot == nullptr) {
        return;
    }
    if ((slot->protocol_transaction_depth != 0 || slot->spi_recovery_pending) &&
        slot->ops->end_transaction != nullptr) {
        slot->protocol_transaction_depth = 1;
        (void)slot->ops->end_transaction(*slot);
    }
    releaseBindingPin(slot->pin);
    slot->clear();
}

result_t<void> BytecodeRunner::registerI2C(uint8_t bus_id, i2c::MasterAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::I2C, bus_id, kI2COps, &acc, nullptr, nullptr, resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerSPI(uint8_t bus_id, spi::MasterAccessor& acc)
{
    for (const auto& slot : _bindings) {
        if (slot.kind == types::bus_kind_t::SPI && slot.main == &acc) {
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
        }
    }
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::SPI, bus_id, kSPIOps, &acc, nullptr, nullptr, resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerUART(uint8_t bus_id, uart::Accessor& acc)
{
    auto resolved = resolveCombinedBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::UART, bus_id, kUARTOps, &acc, &acc.tx(), &acc.rx(), resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerUART(uint8_t bus_id, uart::TxAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::UART, bus_id, kUARTOps, nullptr, &acc, nullptr, resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerUART(uint8_t bus_id, uart::RxAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::UART, bus_id, kUARTOps, nullptr, nullptr, &acc, resolved.value().bus,
                           resolved.value().pin);
}

void BytecodeRunner::unregisterI2C(uint8_t bus_id)
{
    unregisterBinding(types::bus_kind_t::I2C, bus_id);
}

void BytecodeRunner::unregisterSPI(uint8_t bus_id)
{
    unregisterBinding(types::bus_kind_t::SPI, bus_id);
}

void BytecodeRunner::unregisterUART(uint8_t bus_id)
{
    unregisterBinding(types::bus_kind_t::UART, bus_id);
}

result_t<void> BytecodeRunner::registerI2S(uint8_t bus_id, i2s::Accessor& acc)
{
    auto resolved = resolveCombinedBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::I2S, bus_id, kI2SOps, &acc, &acc.tx(), &acc.rx(), resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerI2S(uint8_t bus_id, i2s::TxAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::I2S, bus_id, kI2SOps, nullptr, &acc, nullptr, resolved.value().bus,
                           resolved.value().pin);
}

result_t<void> BytecodeRunner::registerI2S(uint8_t bus_id, i2s::RxAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::I2S, bus_id, kI2SOps, nullptr, nullptr, &acc, resolved.value().bus,
                           resolved.value().pin);
}

void BytecodeRunner::unregisterI2S(uint8_t bus_id)
{
    unregisterBinding(types::bus_kind_t::I2S, bus_id);
}

result_t<void> BytecodeRunner::registerPDM(uint8_t bus_id, pdm::RxAccessor& acc)
{
    auto resolved = resolveBindingBus(acc);
    if (!resolved.has_value()) {
        return lhal::v2::make_unexpected(resolved.error());
    }
    return registerBinding(types::bus_kind_t::PDM, bus_id, kPDMOps, nullptr, nullptr, &acc, resolved.value().bus,
                           resolved.value().pin);
}

void BytecodeRunner::unregisterPDM(uint8_t bus_id)
{
    unregisterBinding(types::bus_kind_t::PDM, bus_id);
}

result_t<void> BytecodeRunner::opBusStreamTransfer(data::ConstDataSpan payload)
{
    if (payload.size < 12) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    StreamTransferDesc desc;
    desc.kind         = static_cast<types::bus_kind_t>(payload.data[0]);
    desc.bus_id       = payload.data[1];
    desc.stream_id    = payload.data[2];
    uint8_t meta_size = payload.data[3];
    desc.tx_len       = static_cast<uint32_t>(payload.data[4]) | (static_cast<uint32_t>(payload.data[5]) << 8) |
                  (static_cast<uint32_t>(payload.data[6]) << 16) | (static_cast<uint32_t>(payload.data[7]) << 24);
    desc.rx_len = static_cast<uint32_t>(payload.data[8]) | (static_cast<uint32_t>(payload.data[9]) << 8) |
                  (static_cast<uint32_t>(payload.data[10]) << 16) | (static_cast<uint32_t>(payload.data[11]) << 24);
    if (meta_size > payload.size - 12) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    desc.meta = {payload.data + 12, meta_size};
    if (_stream_transfer_fn == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    return _stream_transfer_fn(_stream_transfer_ctx, desc);
}

result_t<void> BytecodeRunner::opBusCreate(data::ConstDataSpan payload)
{
    if (payload.size < 3) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_bus_create_fn == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    const auto kind        = static_cast<types::bus_kind_t>(payload.data[0]);
    const uint8_t bid      = payload.data[1];
    const uint8_t store_id = payload.data[2];
    data::ConstDataSpan pin_config{payload.data + 3, payload.size - 3};
    auto created = _bus_create_fn(_bus_create_ctx, true, kind, bid, pin_config);
    if (!created.has_value() || store_id == kDiscardStoreId) {
        return created;
    }
    // A legacy or custom lifecycle handler may create a resource without
    // registering an accessor in this runner. Preserve that v1 success shape:
    // An empty capability slot means "capability unreported" to the host.
    if (!hasBinding(kind, bid) || _bus_caps_encode_fn == nullptr) {
        return {};
    }
    auto rollback = [&](error_t original_error) -> result_t<void> {
        auto released = _bus_create_fn(_bus_create_ctx, false, kind, bid, data::ConstDataSpan{});
        if (!released.has_value()) {
            return lhal::v2::make_unexpected(released.error());
        }
        return lhal::v2::make_unexpected(original_error);
    };
    auto capabilities = busCapabilities(kind, bid);
    if (!capabilities.has_value()) {
        return rollback(capabilities.error());
    }
    uint8_t record[kMaxBusCapabilitiesRecordSize];
    std::optional<bus::WaitFor> stall;
    if (kind == types::bus_kind_t::I2C) {
        auto maximum = i2cMaxStallLimit(bid);
        if (maximum.has_value()) stall = *maximum;
    }
    auto encoded = _bus_caps_encode_fn(_bus_caps_encode_ctx, capabilities.value(), {record, sizeof(record)}, stall);
    if (!encoded.has_value()) {
        return rollback(encoded.error());
    }
    if (encoded.value() > sizeof(record)) {
        return rollback(error_t::PROTOCOL_ERROR);
    }
    auto allocated = allocStore(store_id, encoded.value());
    if (!allocated.has_value()) {
        return rollback(allocated.error());
    }
    if (encoded.value() > 0) {
        ::memcpy(allocated.value()->buf.data(), record, encoded.value());
    }
    allocated.value()->len = encoded.value();
    return {};
}

result_t<void> BytecodeRunner::opBusRelease(data::ConstDataSpan payload)
{
    if (payload.size < 2) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_bus_create_fn == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    const auto kind   = static_cast<types::bus_kind_t>(payload.data[0]);
    const uint8_t bid = payload.data[1];
    return _bus_create_fn(_bus_create_ctx, false, kind, bid, data::ConstDataSpan{nullptr, 0});
}

result_t<void> BytecodeRunner::opGpioAllowlist(data::ConstDataSpan payload)
{
    if ((payload.size % 2) != 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_gpio_allowlist_fn == nullptr) {
        return {};
    }
    const size_t count = payload.size / 2;
    types::gpio_number_t local_pins[16];
    types::gpio_number_t* pins = local_pins;
    memory::TempBuffer storage;
    if (count > sizeof(local_pins) / sizeof(local_pins[0])) {
        storage = memory::TempBuffer{*_alloc, payload.size};
        if (!storage) return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
        pins = static_cast<types::gpio_number_t*>(storage.data());
    }
    for (size_t i = 0; i < count; ++i) {
        pins[i] = static_cast<types::gpio_number_t>(bus::wire::getU16(payload.data + i * 2));
    }
    return _gpio_allowlist_fn(_gpio_allowlist_ctx, pins, count);
}

result_t<void> BytecodeRunner::opGpioPortRead(data::ConstDataSpan payload)
{
    if (_gpio_group == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    FieldReader r{payload};
    uint8_t store_id = kDiscardStoreId, slot_u8 = 0, port_index = 0;
    if (!r.u8(store_id) || !r.u8(slot_u8) || !r.u8(port_index)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    auto pa = _gpio_group->getPort(static_cast<types::gpio_slot_t>(slot_u8), port_index);
    if (!pa.has_value()) {
        return lhal::v2::make_unexpected(pa.error());
    }
    uint32_t val = pa.value().port->readPort() & ~pa.value().deny_mask;
    if (store_id != kDiscardStoreId) {
        auto allocated = allocStore(store_id, 4);
        if (!allocated.has_value()) {
            return lhal::v2::make_unexpected(allocated.error());
        }
        auto* buf              = static_cast<uint8_t*>(allocated.value()->buf.data());
        buf[0]                 = static_cast<uint8_t>(val);
        buf[1]                 = static_cast<uint8_t>(val >> 8);
        buf[2]                 = static_cast<uint8_t>(val >> 16);
        buf[3]                 = static_cast<uint8_t>(val >> 24);
        allocated.value()->len = 4;
    }
    return {};
}

result_t<void> BytecodeRunner::opGpioPortWrite(data::ConstDataSpan payload)
{
    if (_gpio_group == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    FieldReader r{payload};
    uint8_t slot_u8 = 0, port_index = 0;
    uint32_t set_mask = 0, clear_mask = 0;
    if (!r.u8(slot_u8) || !r.u8(port_index) || !r.u32(set_mask) || !r.u32(clear_mask)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    auto pa = _gpio_group->getPort(static_cast<types::gpio_slot_t>(slot_u8), port_index);
    if (!pa.has_value()) {
        return lhal::v2::make_unexpected(pa.error());
    }
    set_mask &= ~pa.value().deny_mask;
    clear_mask &= ~pa.value().deny_mask;
    pa.value().port->writePort(set_mask, clear_mask);
    return {};
}

data::ConstDataSpan BytecodeRunner::storedData(uint8_t store_id) const
{
    for (const auto& slot : _slots) {
        if (store_id != kDiscardStoreId && slot.id == store_id) {
            return {static_cast<const uint8_t*>(slot.buf.data()), slot.len};
        }
    }
    return {};
}

size_t BytecodeRunner::storedCount(void) const
{
    size_t count = 0;
    for (const auto& slot : _slots) {
        count += (slot.id != kDiscardStoreId) ? 1 : 0;
    }
    return count;
}

uint8_t BytecodeRunner::storedIdAt(size_t index) const
{
    for (const auto& slot : _slots) {
        if (slot.id == kDiscardStoreId) {
            continue;
        }
        if (index == 0) {
            return slot.id;
        }
        --index;
    }
    return kDiscardStoreId;
}

void BytecodeRunner::clearStored(void)
{
    for (auto& slot : _slots) {
        // Pool blocks back receive credit. Cache only fallback storage across runs.
        if (slot.buf && _alloc->isTempPoolAllocation(slot.buf.data())) slot.buf.reset();
        slot.id  = kDiscardStoreId;
        slot.len = 0;
    }
}

result_t<BytecodeRunner::Slot*> BytecodeRunner::allocStore(uint8_t store_id, size_t size)
{
    Slot* free_slot = nullptr;
    Slot* target    = nullptr;
    for (auto& slot : _slots) {
        if (slot.id == store_id) {
            target = &slot;
            break;
        }
        if (slot.id == kDiscardStoreId && free_slot == nullptr) {
            free_slot = &slot;
        }
    }
    if (target == nullptr) {
        target = free_slot;
    }
    if (target == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    if (size > target->buf.size()) {
        target->buf = memory::TempBuffer{*_alloc, size};
        if (size != 0 && target->buf.data() == nullptr) {
            target->id  = kDiscardStoreId;
            target->len = 0;
            return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
        }
    }
    target->id  = store_id;
    target->len = 0;
    return target;
}

result_t<size_t> BytecodeRunner::run(data::ConstDataSpan script)
{
    data::MemorySource source{script};
    return run(source);
}

void BytecodeRunner::setRequestWait(bus::Wait wait)
{
    setRequestWait(wait, service::sharedNowUs());
}

void BytecodeRunner::setRequestWait(bus::Wait wait, uint64_t received_us)
{
    if (_interval_cap.has_value()) {
        wait = bus::detail::shorterWait(wait, bus::Wait{*_interval_cap});
    }
    _request_wait           = wait;
    _request_received_us    = received_us;
    _request_wait_immediate = !wait.forever() && wait.microseconds() == 0;
    for (auto& slot : _bindings) {
        if (!slot.registered()) continue;
        slot.require_pending_interval = true;
        slot.request_wait_immediate   = _request_wait_immediate;
        slot.pending_interval.begin(_request_received_us, wait, bus::OperationMode::Control);
        slot.has_pending_interval = true;
    }
}

result_t<size_t> BytecodeRunner::run(data::Source& script)
{
    clearStored();
    _has_execution_outcome = false;
    _execution_outcome     = bus::TransferResult<void>::success(bus::EndState::NotRun);
    return runLoop(script);
}

result_t<size_t> BytecodeRunner::runLoop(data::Source& script)
{
    _last_offset     = 0;
    _unknown_skipped = 0;

    size_t offset = 0;
    for (;;) {
        // Ask for a single byte first: most LenVars are the 1-byte form,
        // and requesting more would make a StreamSource block a whole
        // timeout when the next instruction is already buffered but
        // shorter than the request. Wider LenVars grow below.
        auto head = script.peek(1);
        if (!head.has_value()) {
            return lhal::v2::make_unexpected(head.error());
        }
        if (head.value().size == 0) {
            break;  // clean end at end-of-input
        }
        auto prefix = decodeLenVar(head.value());
        if (!prefix.valid) {
            _last_offset = offset;
            return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
        }
        if (prefix.consumed == 0) {
            // 3- or 5-byte LenVar split across the current peek.
            const size_t need = (head.value().data[0] == 0xFD) ? 3 : 5;
            auto grown        = peekAtLeast(script, need);
            if (!grown.has_value()) {
                _last_offset = offset;
                return lhal::v2::make_unexpected(grown.error());
            }
            prefix = decodeLenVar(grown.value());
        }
        if (prefix.value == 0) {
            auto advanced = script.advance(prefix.consumed);
            if (!advanced.has_value()) {
                return lhal::v2::make_unexpected(advanced.error());
            }
            offset += prefix.consumed;
            break;  // explicit terminator
        }
        // Reject sizes that would wrap `need` on 32-bit targets (a hostile
        // u32 LenVar like FE FF FF FF FF would otherwise alias to a tiny
        // value and read past the peeked span).
        if (prefix.value > static_cast<size_t>(-1) - prefix.consumed) {
            _last_offset = offset;
            return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
        }

        const size_t need = prefix.consumed + prefix.value;
        auto instruction  = peekAtLeast(script, need);
        if (!instruction.has_value()) {
            _last_offset = offset;
            return lhal::v2::make_unexpected(instruction.error());
        }
        const uint8_t opcode = instruction.value().data[prefix.consumed];
        const data::ConstDataSpan payload{instruction.value().data + prefix.consumed + 1, prefix.value - 1};

        _last_offset = offset;
        auto status  = dispatch(opcode, payload);
        if (!status.has_value()) {
            return lhal::v2::make_unexpected(status.error());
        }
        auto advanced = script.advance(need);
        if (!advanced.has_value()) {
            return lhal::v2::make_unexpected(advanced.error());
        }
        offset += need;
    }
    return offset;
}

result_t<void> BytecodeRunner::dispatch(uint8_t opcode, data::ConstDataSpan payload)
{
    switch (static_cast<OpCode>(opcode)) {
        case OpCode::DelayMs:
            return opDelay(payload);
        case OpCode::DelayUs:
            return opDelayUs(payload);
        case OpCode::I2cMaskedWrite:
            return opI2cMaskedWrite(payload);
        case OpCode::I2cWaitReady:
            return opI2cWaitReady(payload);
        case OpCode::SpiWriteCmdList:
            return opSpiWriteCmdList(payload);
        case OpCode::BusConfigure:
            return opBusConfigure(payload);
        case OpCode::BusTransfer:
            return opBusTransfer(payload);
        case OpCode::BusStreamTransfer:
            return opBusStreamTransfer(payload);
        case OpCode::GpioSetMode:
        case OpCode::GpioWriteHigh:
        case OpCode::GpioWriteLow:
        case OpCode::GpioRead:
            return opGpio(opcode, payload);
        case OpCode::GpioSubscribe:
        case OpCode::GpioUnsubscribe:
            return opGpioSubscribe(opcode, payload);
        case OpCode::GpioAllowlist:
            return opGpioAllowlist(payload);
        case OpCode::GpioPortRead:
            return opGpioPortRead(payload);
        case OpCode::GpioPortWrite:
            return opGpioPortWrite(payload);
        case OpCode::BusCreate:
            return opBusCreate(payload);
        case OpCode::BusRelease:
            return opBusRelease(payload);
        case OpCode::BusAccessBegin:
            return opBusAccessBegin(payload);
        case OpCode::BusAccessEnd:
            return opBusAccessEnd(payload);
        default:
            if (_opcode_ext_fn != nullptr) {
                auto ext = _opcode_ext_fn(_opcode_ext_ctx, opcode, payload);
                if (!ext.has_value()) {
                    return lhal::v2::make_unexpected(ext.error());
                }
                if (ext.value() == ExtensionStatus::Handled) {
                    return {};
                }
            }
            if (opcode & kCriticalOpcodeBit) {
                return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
            }
            ++_unknown_skipped;
            return {};
    }
}

result_t<void> BytecodeRunner::opDelay(data::ConstDataSpan payload)
{
    uint32_t ms = 0;
    if (!detail::decodeVarU32(payload, ms)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_delay_fn != nullptr) {
        _delay_fn(ms);
    } else {
        lhal::v2::runtime::delayMs(ms);
    }
    return {};
}

result_t<void> BytecodeRunner::opDelayUs(data::ConstDataSpan payload)
{
    uint32_t us = 0;
    if (!detail::decodeVarU32(payload, us)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_delay_us_fn != nullptr) {
        _delay_us_fn(us);
    } else {
        lhal::v2::runtime::delayUs(us);
    }
    return {};
}

bool BytecodeRunner::hasAnyOpenTransaction() const
{
    for (size_t i = 0; i < kMaxBindingSlots; ++i) {
        if (_bindings[i].registered() && _bindings[i].protocol_transaction_depth > 0) {
            return true;
        }
    }
    return false;
}

result_t<void> BytecodeRunner::opI2cMaskedWrite(data::ConstDataSpan payload)
{
    if (payload.data == nullptr || payload.size < 5) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const uint8_t bus_id  = payload.data[0];
    const uint8_t reg_len = payload.data[1];
    if (bus_id >= kMaxBusBindings || reg_len == 0 || reg_len > 2 || payload.size != 4u + reg_len) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const uint8_t mask  = payload.data[2 + reg_len];
    const uint8_t value = payload.data[3 + reg_len];
    if (mask == 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    auto* slot = binding(types::bus_kind_t::I2C, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto* acc = static_cast<i2c::MasterAccessor*>(slot->main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }

    const bool borrowed = acc->inAccess();
    if (!borrowed) {
        const bool has_receipt = slot->has_pending_interval;
        auto interval          = takeInterval(*slot, bus::WaitForever{});
        if (!interval.has_value()) {
            return lhal::v2::make_unexpected(interval.error());
        }
        auto begun = beginBoundAccess(*acc, *interval, has_receipt, slot->request_wait_immediate);
        if (!begun.has_value()) {
            _has_execution_outcome = true;
            _execution_outcome     = bus::TransferResult<void>::failure(begun.error(), bus::EndState::NotRun);
            return lhal::v2::make_unexpected(begun.error());
        }
    }

    i2c::TransferDesc desc{};
    desc.prefix_len = reg_len;
    ::memcpy(desc.prefix, payload.data + 2, reg_len);

    uint8_t old_val = 0;
    auto rd         = acc->transfer(desc, {}, {&old_val, 1});
    if (!rd.has_value()) {
        auto ended = i2c::detail::TransferOutcomeObserver::ending(*acc);
        if (!borrowed) ended = bus::detail::AccessEnd::finish(*acc);
        const auto status      = acc->getLastTransferStatus();
        const auto stage       = status.has_value() ? status->stage : bus::TransferStage::Unknown;
        _has_execution_outcome = true;
        _execution_outcome     = transferWithEnding(rd.error(), ended, stage);
        return lhal::v2::make_unexpected(rd.error());
    }

    const uint8_t new_val = static_cast<uint8_t>((old_val & static_cast<uint8_t>(~mask)) | (value & mask));
    auto wr               = acc->transfer(desc, {&new_val, 1}, {});
    auto ended            = i2c::detail::TransferOutcomeObserver::ending(*acc);
    if (!borrowed) ended = bus::detail::AccessEnd::finish(*acc);
    const auto status      = acc->getLastTransferStatus();
    const auto stage       = status.has_value() ? status->stage : bus::TransferStage::Unknown;
    _has_execution_outcome = true;
    _execution_outcome     = transferWithEnding(wr.has_value() ? error_t::OK : wr.error(), ended, stage);
    if (!wr.has_value()) {
        return lhal::v2::make_unexpected(wr.error());
    }
    return {};
}

result_t<bool> BytecodeRunner::probeI2cAckOnce(uint8_t bus_id)
{
    auto* slot = binding(types::bus_kind_t::I2C, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto* acc = static_cast<i2c::MasterAccessor*>(slot->main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return lhal::v2::make_unexpected(ok.error());
    }
    if (!acc->getConfig().configured() || acc->inAccess()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }

    const bool has_receipt = slot->has_pending_interval;
    auto interval          = takeInterval(*slot, bus::WaitForever{}, false);
    if (!interval.has_value()) {
        return lhal::v2::make_unexpected(interval.error());
    }
    auto begun = beginBoundAccess(*acc, *interval, has_receipt, slot->request_wait_immediate);
    if (!begun.has_value()) {
        _has_execution_outcome = true;
        _execution_outcome     = bus::TransferResult<void>::failure(begun.error(), bus::EndState::NotRun);
        return lhal::v2::make_unexpected(begun.error());
    }
    i2c::TransferDesc empty_desc{};
    auto res               = acc->transfer(empty_desc, {}, {});
    auto ended             = bus::detail::AccessEnd::finish(*acc);
    const auto status      = acc->getLastTransferStatus();
    const auto stage       = status.has_value() ? status->stage : bus::TransferStage::Unknown;
    _has_execution_outcome = true;
    _execution_outcome     = transferWithEnding(res.has_value() ? error_t::OK : res.error(), ended, stage);
    if (res.has_value()) {
        return true;
    }
    if (res.error() == error_t::I2C_NO_ACK) {
        return false;
    }
    return lhal::v2::make_unexpected(res.error());
}

result_t<void> BytecodeRunner::opI2cWaitReady(data::ConstDataSpan payload)
{
    FieldReader r{payload};
    uint8_t bus_id       = 0;
    uint32_t timeout_us  = 0;
    uint32_t interval_us = 0;
    if (!r.u8(bus_id) || !r.u32(timeout_us) || !r.u32(interval_us) || r.n != 0 || bus_id >= kMaxBusBindings ||
        interval_us == 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_interval_cap && timeout_us > _interval_cap->microseconds()) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const uint64_t started  = service::sharedNowUs();
    const uint64_t deadline = saturatingAddU64(started, timeout_us);
    for (;;) {
        auto probed = probeI2cAckOnce(bus_id);
        if (!probed.has_value()) {
            return lhal::v2::make_unexpected(probed.error());
        }
        if (probed.value()) {
            return {};
        }
        const uint64_t now = service::sharedNowUs();
        if (now >= deadline) {
            return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
        }
        const uint64_t rem  = deadline - now;
        const uint64_t wait = rem < interval_us ? rem : interval_us;
        const uint32_t ms   = static_cast<uint32_t>(wait / 1000u);
        const uint32_t us   = static_cast<uint32_t>(wait % 1000u);
        if (ms > 0) {
            if (_delay_fn != nullptr) {
                _delay_fn(ms);
            } else {
                lhal::v2::runtime::delayMs(ms);
            }
        }
        if (us > 0) {
            if (_delay_us_fn != nullptr) {
                _delay_us_fn(us);
            } else {
                lhal::v2::runtime::delayUs(us);
            }
        }
    }
}

result_t<void> BytecodeRunner::opSpiWriteCmdList(data::ConstDataSpan payload)
{
    if (payload.data == nullptr || payload.size < 2) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const uint8_t bus_id     = payload.data[0];
    const uint8_t flags      = payload.data[1];
    const uint8_t cmd_bytes  = static_cast<uint8_t>(flags & 0x07u);
    const uint8_t addr_bytes = static_cast<uint8_t>((flags >> 3) & 0x07u);
    const bool keep_cs       = (flags & 0x40u) != 0;
    const bool reserved      = (flags & 0x80u) != 0;
    if (bus_id >= kMaxBusBindings || cmd_bytes > 4 || addr_bytes > 4 || reserved) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const size_t min_entry = static_cast<size_t>(cmd_bytes) + static_cast<size_t>(addr_bytes);

    // Pre-validate every entry boundary before touching the SPI bus.
    const uint8_t* p = payload.data + 2;
    size_t rem       = payload.size - 2;
    while (rem > 0) {
        const LenVar lv = decodeLenVar({p, rem});
        if (!lv.valid || lv.consumed == 0) {
            return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
        }
        p += lv.consumed;
        rem -= lv.consumed;
        if (lv.value == 0) {
            if (rem != 0) {
                return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
            }
            break;
        }
        if (lv.value < min_entry || rem < lv.value) {
            return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
        }
        p += lv.value;
        rem -= lv.value;
    }

    auto* slot = binding(types::bus_kind_t::SPI, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    auto* acc = static_cast<spi::MasterAccessor*>(slot->main);
    auto ok   = requireAccessor(acc);
    if (!ok.has_value()) {
        return ok;
    }
    if (!acc->getConfig().configured()) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    const bool borrowed = acc->inAccess();
    if (!borrowed && slot->protocol_transaction_depth != 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }

    const bool has_receipt = slot->has_pending_interval;
    auto interval          = takeInterval(*slot, bus::WaitForever{});
    if (!interval.has_value()) {
        return lhal::v2::make_unexpected(interval.error());
    }

    bus::OperationRuntime list_budget{};
    if (has_receipt) {
        list_budget.begin(service::sharedNowUs(), *interval, bus::OperationMode::TxRx);
    }

    bool held_access = false;
    if (keep_cs && !borrowed) {
        auto begun = beginSpiAccess(*slot, *acc, *interval, has_receipt, false, slot->request_wait_immediate);
        if (!begun.has_value()) {
            _has_execution_outcome = true;
            _execution_outcome     = slot->outcome;
            return begun;
        }
        held_access = true;
    }

    p   = payload.data + 2;
    rem = payload.size - 2;
    while (rem > 0) {
        const LenVar lv = decodeLenVar({p, rem});
        p += lv.consumed;
        rem -= lv.consumed;
        if (lv.value == 0) {
            break;
        }
        const uint8_t* entry = p;
        const size_t elen    = lv.value;
        p += elen;
        rem -= elen;

        spi::TransferDesc desc{};
        desc.command_bytes = cmd_bytes;
        desc.address_bytes = addr_bytes;
        if (cmd_bytes > 0) {
            desc.command          = readBigEndianU32(entry, cmd_bytes);
            desc.command_dc_level = 0;
            desc.address_dc_level = 1;
            desc.data_dc_level    = 1;
        }
        if (addr_bytes > 0) {
            desc.address = readBigEndianU32(entry + cmd_bytes, addr_bytes);
        }
        const data::ConstDataSpan tx{entry + min_entry, elen - min_entry};

        if (has_receipt) {
            const auto step_wait = bus::remainingWait(list_budget, service::sharedNowUs());
            if (!step_wait.forever() && step_wait.microseconds() == 0 && !slot->request_wait_immediate) {
                auto end = bus::EndResult::notRun();
                if (held_access) {
                    end         = bus::detail::AccessEnd::finish(*acc);
                    held_access = false;
                }
                _has_execution_outcome = true;
                _execution_outcome     = transferWithEnding(error_t::TIMEOUT_ERROR, end, bus::TransferStage::Begin);
                return lhal::v2::make_unexpected(error_t::TIMEOUT_ERROR);
            }
            if (!borrowed && !held_access) {
                auto begun = beginSpiAccess(*slot, *acc, step_wait, has_receipt, false, slot->request_wait_immediate);
                if (!begun.has_value()) {
                    _has_execution_outcome = true;
                    _execution_outcome     = slot->outcome;
                    return begun;
                }
            }
        } else if (!borrowed && !held_access) {
            auto begun = beginSpiAccess(*slot, *acc, *interval, false, false);
            if (!begun.has_value()) {
                _has_execution_outcome = true;
                _execution_outcome     = slot->outcome;
                return begun;
            }
        }

        auto result = spi::detail::TransferCompletion::transfer(*acc, desc, tx, {});
        auto end    = bus::EndResult::notRun();
        if (!borrowed && !held_access) {
            end = bus::detail::AccessEnd::finish(*acc);
        } else if (!result.has_value() && held_access) {
            end         = bus::detail::AccessEnd::finish(*acc);
            held_access = false;
        }
        _has_execution_outcome = true;
        _execution_outcome =
            transferWithEnding(result.has_value() ? error_t::OK : result.error(), end, bus::TransferStage::Data);
        if (!result.has_value()) {
            return lhal::v2::make_unexpected(result.error());
        }
    }

    if (held_access) {
        auto end               = bus::detail::AccessEnd::finish(*acc);
        _has_execution_outcome = true;
        _execution_outcome     = transferWithEnding(error_t::OK, end, bus::TransferStage::End);
        const auto folded      = detail::endResultWireError(end);
        if (folded != error_t::OK) {
            return lhal::v2::make_unexpected(folded);
        }
    }
    return {};
}

void BytecodeRunner::start(BytecodeExecution& exec, data::ConstDataSpan script)
{
    clearStored();
    _has_execution_outcome = false;
    _execution_outcome     = bus::TransferResult<void>::success(bus::EndState::NotRun);
    _last_offset           = 0;
    _unknown_skipped       = 0;
    exec.script_           = script;
    exec.offset_           = 0;
    exec.next_offset_      = 0;
    exec.wait_kind_        = BytecodeExecution::WaitKind::None;
    exec.deadline_us_      = 0;
    exec.next_probe_us_    = 0;
    exec.interval_us_      = 0;
    exec.wait_bus_id_      = 0;
    exec.active_           = true;
}

StepResult BytecodeRunner::step(BytecodeExecution& exec, uint64_t now_us)
{
    auto fail = [&](error_t err) -> StepResult {
        exec.wait_kind_ = BytecodeExecution::WaitKind::None;
        exec.active_    = false;
        return StepResult{StepState::Error, err, 0, exec.offset_};
    };

    if (!exec.active_) {
        return StepResult{StepState::Done, error_t::OK, 0, exec.offset_};
    }

    // Resume an in-progress timed wait first.
    if (exec.wait_kind_ == BytecodeExecution::WaitKind::Delay) {
        if (now_us < exec.deadline_us_) {
            return StepResult{StepState::Pending, error_t::OK, exec.deadline_us_ - now_us, exec.offset_};
        }
        exec.offset_    = exec.next_offset_;
        exec.wait_kind_ = BytecodeExecution::WaitKind::None;
    } else if (exec.wait_kind_ == BytecodeExecution::WaitKind::I2cWaitReady) {
        if (now_us < exec.next_probe_us_) {
            return StepResult{StepState::Pending, error_t::OK, exec.next_probe_us_ - now_us, exec.offset_};
        }
        auto probed = probeI2cAckOnce(exec.wait_bus_id_);
        if (!probed.has_value()) {
            return fail(probed.error());
        }
        if (probed.value()) {
            exec.offset_    = exec.next_offset_;
            exec.wait_kind_ = BytecodeExecution::WaitKind::None;
        } else {
            if (now_us >= exec.deadline_us_) {
                return fail(error_t::TIMEOUT_ERROR);
            }
            const uint64_t next = saturatingAddU64(now_us, exec.interval_us_);
            exec.next_probe_us_ = next < exec.deadline_us_ ? next : exec.deadline_us_;
            return StepResult{StepState::Pending, error_t::OK, exec.next_probe_us_ - now_us, exec.offset_};
        }
    }

    // Advance instructions until Done, Error, or a timed Pending yield.
    for (;;) {
        if (exec.offset_ >= exec.script_.size) {
            exec.active_ = false;
            return StepResult{StepState::Done, error_t::OK, 0, exec.offset_};
        }
        const auto instruction = nextInstruction({exec.script_.data + exec.offset_, exec.script_.size - exec.offset_});
        if (instruction.status == InstructionStatus::Malformed) {
            _last_offset = exec.offset_;
            return fail(error_t::PROTOCOL_ERROR);
        }
        if (instruction.status == InstructionStatus::Truncated) {
            _last_offset = exec.offset_;
            return fail(error_t::BUFFER_UNDERFLOW);
        }
        if (instruction.status == InstructionStatus::End) {
            exec.offset_ += instruction.size;
            exec.active_ = false;
            return StepResult{StepState::Done, error_t::OK, 0, exec.offset_};
        }
        const size_t need                 = instruction.size;
        const uint8_t opcode              = instruction.opcode;
        const data::ConstDataSpan payload = instruction.payload;
        _last_offset                      = exec.offset_;

        if (static_cast<OpCode>(opcode) == OpCode::DelayMs || static_cast<OpCode>(opcode) == OpCode::DelayUs) {
            uint32_t raw = 0;
            if (!detail::decodeVarU32(payload, raw)) {
                return fail(error_t::PROTOCOL_ERROR);
            }
            if (hasAnyOpenTransaction()) {
                return fail(error_t::INVALID_STATE);
            }
            const uint64_t dur_us =
                (static_cast<OpCode>(opcode) == OpCode::DelayMs) ? (static_cast<uint64_t>(raw) * 1000ULL) : raw;
            if (dur_us == 0) {
                exec.offset_ += need;
                continue;
            }
            exec.next_offset_ = exec.offset_ + need;
            exec.wait_kind_   = BytecodeExecution::WaitKind::Delay;
            exec.deadline_us_ = saturatingAddU64(now_us, dur_us);
            return StepResult{StepState::Pending, error_t::OK, dur_us, exec.offset_};
        }

        if (static_cast<OpCode>(opcode) == OpCode::I2cWaitReady) {
            FieldReader r{payload};
            uint8_t bus_id       = 0;
            uint32_t timeout_us  = 0;
            uint32_t interval_us = 0;
            if (!r.u8(bus_id) || !r.u32(timeout_us) || !r.u32(interval_us) || r.n != 0 || bus_id >= kMaxBusBindings ||
                interval_us == 0) {
                return fail(error_t::PROTOCOL_ERROR);
            }
            if (_interval_cap && timeout_us > _interval_cap->microseconds()) {
                return fail(error_t::INVALID_ARGUMENT);
            }
            if (hasAnyOpenTransaction()) {
                return fail(error_t::INVALID_STATE);
            }
            auto probed = probeI2cAckOnce(bus_id);
            if (!probed.has_value()) {
                return fail(probed.error());
            }
            if (probed.value()) {
                exec.offset_ += need;
                continue;
            }
            if (timeout_us == 0) {
                return fail(error_t::TIMEOUT_ERROR);
            }
            exec.next_offset_   = exec.offset_ + need;
            exec.wait_kind_     = BytecodeExecution::WaitKind::I2cWaitReady;
            exec.wait_bus_id_   = bus_id;
            exec.interval_us_   = interval_us;
            exec.deadline_us_   = saturatingAddU64(now_us, timeout_us);
            const uint64_t next = saturatingAddU64(now_us, interval_us);
            exec.next_probe_us_ = next < exec.deadline_us_ ? next : exec.deadline_us_;
            return StepResult{StepState::Pending, error_t::OK, exec.next_probe_us_ - now_us, exec.offset_};
        }

        auto status = dispatch(opcode, payload);
        if (!status.has_value()) {
            return fail(status.error());
        }
        exec.offset_ += need;
    }
}

result_t<void> BytecodeRunner::opBusConfigure(data::ConstDataSpan payload)
{
    FieldReader r{payload};
    uint8_t kind = 0, bus_id = 0;
    if (!r.u8(kind) || !r.u8(bus_id) || bus_id >= kMaxBusBindings) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const data::ConstDataSpan cfg_bytes{r.p, r.n};
    const auto bus_kind = static_cast<types::bus_kind_t>(kind);
    auto* slot          = binding(bus_kind, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (slot->ops->configure == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    return slot->ops->configure(*slot, cfg_bytes);
}

result_t<void> BytecodeRunner::opBusTransfer(data::ConstDataSpan payload)
{
    FieldReader r{payload};
    uint8_t kind = 0, bus_id = 0, store_id = 0;
    if (!r.u8(kind) || !r.u8(bus_id) || !r.u8(store_id) || bus_id >= kMaxBusBindings) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    auto rx_len_var = decodeLenVar({r.p, r.n});
    if (!rx_len_var.valid || rx_len_var.consumed == 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    r.p += rx_len_var.consumed;
    r.n -= rx_len_var.consumed;
    const size_t rx_len = rx_len_var.value;

    uint8_t meta_size = 0;
    if (!r.u8(meta_size) || r.n < meta_size) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const data::ConstDataSpan meta{r.p, meta_size};
    const data::ConstDataSpan src{r.p + meta_size, r.n - meta_size};

    // Reject before allocating: rx_len is a wire value of up to u32.
    const auto bus_kind = static_cast<types::bus_kind_t>(kind);
    auto* bus           = binding(bus_kind, bus_id);
    if (bus == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (bus->ops->transfer == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }

    // A null destination with a positive length selects the discard sink.
    Slot* slot      = nullptr;
    uint8_t* rx_ptr = nullptr;
    if (rx_len > 0 && store_id != kDiscardStoreId) {
        auto allocated = allocStore(store_id, rx_len);
        if (!allocated.has_value()) {
            return lhal::v2::make_unexpected(allocated.error());
        }
        slot   = allocated.value();
        rx_ptr = static_cast<uint8_t*>(slot->buf.data());
    }
    const data::DataSpan dst{rx_ptr, rx_len};

    size_t actual_tx_len   = 0;
    size_t actual_rx_len   = 0;
    bus->has_outcome       = false;
    auto result            = bus->ops->transfer(*bus, meta, src, dst, actual_tx_len, actual_rx_len);
    _has_execution_outcome = true;
    _execution_outcome     = bus->has_outcome
                                 ? bus->outcome
                                 : bus::TransferResult<void>::failure(result.has_value() ? error_t::OK : result.error(),
                                                                  bus::EndState::NotRun);
    // Clamp to the allocated dst before recording the store length (same
    // guard as streamTransferChunk): a backend over-reporting actual_rx_len
    // must not make the slot claim bytes beyond its buffer — a later
    // Response encoding would otherwise read out of bounds.
    if (actual_rx_len > dst.size) {
        actual_rx_len = dst.size;
    }
    if (slot != nullptr) {
        slot->len = actual_rx_len;
    }
    if (!result.has_value()) return lhal::v2::make_unexpected(result.error());
    return {};
}

result_t<void> BytecodeRunner::opGpio(uint8_t opcode, data::ConstDataSpan payload)
{
    if (_gpio_group == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    FieldReader r{payload};
    uint8_t mode = 0, store_id = kDiscardStoreId;
    const auto op = static_cast<OpCode>(opcode);
    if (op == OpCode::GpioSetMode && !r.u8(mode)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (op == OpCode::GpioRead && !r.u8(store_id)) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if ((r.n % 2) != 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const size_t count = r.n / 2;

    Slot* slot = nullptr;
    if (op == OpCode::GpioRead && store_id != kDiscardStoreId) {
        auto allocated = allocStore(store_id, (count + 7) / 8);
        if (!allocated.has_value()) {
            return lhal::v2::make_unexpected(allocated.error());
        }
        slot = allocated.value();
        if (slot->buf.size() > 0) {
            ::memset(slot->buf.data(), 0, slot->buf.size());
        }
    }

    for (size_t i = 0; i < count; ++i) {
        int16_t num = 0;
        (void)r.i16(num);
        auto pin = _gpio_group->tryGetPin(static_cast<types::gpio_number_t>(num));
        if (!pin.has_value()) {
            return lhal::v2::make_unexpected(pin.error());
        }
        switch (op) {
            case OpCode::GpioSetMode: {
                auto configured = pin.value().setMode(static_cast<types::gpio_mode_t>(mode));
                if (!configured.has_value()) {
                    return configured;
                }
                if (_gpio_mode_fn != nullptr) {
                    auto mode_set = _gpio_mode_fn(_gpio_mode_ctx, static_cast<types::gpio_number_t>(num),
                                                  static_cast<types::gpio_mode_t>(mode));
                    if (!mode_set.has_value()) {
                        return lhal::v2::make_unexpected(mode_set.error());
                    }
                }
                break;
            }
            case OpCode::GpioWriteHigh:
                pin.value().writeHigh();
                break;
            case OpCode::GpioWriteLow:
                pin.value().writeLow();
                break;
            case OpCode::GpioRead:
            default:
                if (slot != nullptr && pin.value().read()) {
                    static_cast<uint8_t*>(slot->buf.data())[i / 8] |= static_cast<uint8_t>(1u << (i % 8));
                }
                break;
        }
    }
    if (slot != nullptr) {
        slot->len = (count + 7) / 8;
    }
    return {};
}

result_t<void> BytecodeRunner::opGpioSubscribe(uint8_t opcode, data::ConstDataSpan payload)
{
    if ((payload.size % 2) != 0) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    if (_gpio_subscribe_fn == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    const bool subscribe = (static_cast<OpCode>(opcode) == OpCode::GpioSubscribe);
    if (payload.size == 0) {
        // Empty payload: unsubscribe all (pins=nullptr, count=0)
        return _gpio_subscribe_fn(_gpio_subscribe_ctx, subscribe, nullptr, 0);
    }
    // Decode the whole pin list and hand it to the handler in ONE call,
    // so the handler can apply all-or-nothing semantics (a per-pin loop
    // here would leave a prefix subscribed when a later pin fails). One
    // remote message bounds the payload (BODY <= 238 bytes), so the
    // stack list stays small; larger hand-built scripts are rejected.
    const size_t count         = payload.size / 2;
    constexpr size_t kMaxBatch = 120;
    if (count > kMaxBatch) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    types::gpio_number_t pins[kMaxBatch];
    for (size_t i = 0; i < count; ++i) {
        const uint16_t raw = static_cast<uint16_t>(static_cast<uint16_t>(payload.data[i * 2]) |
                                                   (static_cast<uint16_t>(payload.data[i * 2 + 1]) << 8));
        pins[i]            = static_cast<types::gpio_number_t>(raw);
    }
    return _gpio_subscribe_fn(_gpio_subscribe_ctx, subscribe, pins, count);
}

result_t<void> BytecodeRunner::opBusAccessBegin(data::ConstDataSpan payload)
{
    FieldReader r{payload};
    uint8_t kind = 0, bus_id = 0;
    if (!r.u8(kind) || !r.u8(bus_id) || bus_id >= kMaxBusBindings) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const auto bus_kind = static_cast<types::bus_kind_t>(kind);
    auto* slot          = binding(bus_kind, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (slot->ops->begin_transaction == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    slot->has_outcome = false;
    auto begun        = slot->ops->begin_transaction(*slot);
    if (slot->has_outcome) {
        _has_execution_outcome = true;
        _execution_outcome     = slot->outcome;
    }
    return begun;
}

result_t<void> BytecodeRunner::opBusAccessEnd(data::ConstDataSpan payload)
{
    FieldReader r{payload};
    uint8_t kind = 0, bus_id = 0;
    if (!r.u8(kind) || !r.u8(bus_id) || bus_id >= kMaxBusBindings) {
        return lhal::v2::make_unexpected(error_t::PROTOCOL_ERROR);
    }
    const auto bus_kind = static_cast<types::bus_kind_t>(kind);
    auto* slot          = binding(bus_kind, bus_id);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (slot->ops->end_transaction == nullptr) {
        return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
    }
    slot->has_outcome      = false;
    auto ended             = slot->ops->end_transaction(*slot);
    _has_execution_outcome = true;
    _execution_outcome     = slot->has_outcome
                                 ? slot->outcome
                                 : bus::TransferResult<void>::failure(ended.has_value() ? error_t::OK : ended.error(),
                                                                  bus::EndState::NotRun);
    return ended;
}

}  // namespace lhal::v2::bytecode

#endif
