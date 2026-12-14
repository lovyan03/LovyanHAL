// SPDX-License-Identifier: MIT
#ifndef LHAL_BYTECODE_BYTECODE_CONSTEXPR_HPP_
#define LHAL_BYTECODE_BYTECODE_CONSTEXPR_HPP_

#include "bytecode.hpp"

#include <array>
#include <stddef.h>
#include <stdint.h>

// =============================================================================
// Opt-in C++17 constexpr ROM script builder for LHAL v2 bytecode.
//
// Builds exact-size `std::array<uint8_t, N>` bytecode scripts placed directly
// in flash / `.rodata` with zero runtime encoding overhead.
//
// Example (ST7789 init with inline delay auto-grouped into SpiWriteCmdList):
//   namespace bc = lhal::v2::bytecode::cx;
//   static constexpr auto kInit = bc::makeScript(
//       bc::spiSeq(0,
//           bc::cmd(0xB7, 0x35),
//           bc::cmd(0xD0, 0xA4, 0xA1),
//           bc::cmd(0x11),
//           bc::delayMs<130>(),
//           bc::cmd(0x38),
//           bc::cmd(0x29)));
// =============================================================================

namespace lhal::v2::bytecode::cx {

template <size_t N>
struct Chunk {
    static constexpr size_t kSize = N;
    std::array<uint8_t, N> bytes{};

    constexpr const uint8_t* data() const
    {
        return bytes.data();
    }
    constexpr size_t size() const
    {
        return N;
    }
    constexpr data::ConstDataSpan span() const
    {
        return data::ConstDataSpan{bytes.data(), N};
    }
};

namespace detail {

using bytecode::detail::encodeLenVar;
using bytecode::detail::encodeVarU32;
using bytecode::detail::lenVarSize;
using bytecode::detail::varU32Size;

template <size_t A, size_t B>
constexpr Chunk<A + B> concat2(const Chunk<A>& a, const Chunk<B>& b)
{
    Chunk<A + B> out{};
    for (size_t i = 0; i < A; ++i) out.bytes[i] = a.bytes[i];
    for (size_t i = 0; i < B; ++i) out.bytes[A + i] = b.bytes[i];
    return out;
}

constexpr Chunk<0> concat()
{
    return Chunk<0>{};
}

template <size_t A>
constexpr Chunk<A> concat(const Chunk<A>& a)
{
    return a;
}

template <size_t A, size_t B, typename... Rest>
constexpr auto concat(const Chunk<A>& a, const Chunk<B>& b, const Rest&... rest)
{
    return concat(concat2(a, b), rest...);
}

template <size_t PayloadSize>
constexpr auto wrapInstruction(OpCode opcode, const std::array<uint8_t, PayloadSize>& payload)
{
    static_assert(PayloadSize < UINT32_MAX, "Instruction must fit in a wire length");
    constexpr size_t kSizeField = 1 + PayloadSize;
    constexpr size_t kPrefix    = lenVarSize(kSizeField);
    Chunk<kPrefix + kSizeField> out{};
    encodeLenVar(out.bytes.data(), kSizeField);
    out.bytes[kPrefix] = static_cast<uint8_t>(opcode);
    for (size_t i = 0; i < PayloadSize; ++i) {
        out.bytes[kPrefix + 1 + i] = payload[i];
    }
    return out;
}

}  // namespace detail

// ---- Delay ------------------------------------------------------------------

template <uint32_t Ms>
constexpr auto delayMs()
{
    constexpr size_t kW = detail::varU32Size(Ms);
    std::array<uint8_t, kW> p{};
    detail::encodeVarU32(p.data(), Ms, kW);
    return detail::wrapInstruction(OpCode::DelayMs, p);
}

template <uint32_t Us>
constexpr auto delayUs()
{
    constexpr size_t kW = detail::varU32Size(Us);
    std::array<uint8_t, kW> p{};
    detail::encodeVarU32(p.data(), Us, kW);
    return detail::wrapInstruction(OpCode::DelayUs, p);
}

constexpr auto delayMs8(uint8_t ms)
{
    return detail::wrapInstruction(OpCode::DelayMs, std::array<uint8_t, 1>{ms});
}

constexpr auto delayUs8(uint8_t us)
{
    return detail::wrapInstruction(OpCode::DelayUs, std::array<uint8_t, 1>{us});
}

// ---- GPIO -------------------------------------------------------------------

template <typename... Pins>
constexpr auto gpioSetMode(types::gpio_mode_t mode, Pins... pins)
{
    constexpr size_t kCount = sizeof...(Pins);
    const std::array<types::gpio_number_t, kCount> list{static_cast<types::gpio_number_t>(pins)...};
    std::array<uint8_t, 1 + kCount * 2> p{};
    p[0] = static_cast<uint8_t>(mode);
    for (size_t i = 0; i < kCount; ++i) {
        const uint16_t raw = static_cast<uint16_t>(list[i]);
        p[1 + i * 2]       = static_cast<uint8_t>(raw & 0xFFu);
        p[2 + i * 2]       = static_cast<uint8_t>((raw >> 8) & 0xFFu);
    }
    return detail::wrapInstruction(OpCode::GpioSetMode, p);
}

template <typename... Pins>
constexpr auto gpioWriteHigh(Pins... pins)
{
    constexpr size_t kCount = sizeof...(Pins);
    const std::array<types::gpio_number_t, kCount> list{static_cast<types::gpio_number_t>(pins)...};
    std::array<uint8_t, kCount * 2> p{};
    for (size_t i = 0; i < kCount; ++i) {
        const uint16_t raw = static_cast<uint16_t>(list[i]);
        p[i * 2]           = static_cast<uint8_t>(raw & 0xFFu);
        p[i * 2 + 1]       = static_cast<uint8_t>((raw >> 8) & 0xFFu);
    }
    return detail::wrapInstruction(OpCode::GpioWriteHigh, p);
}

template <typename... Pins>
constexpr auto gpioWriteLow(Pins... pins)
{
    constexpr size_t kCount = sizeof...(Pins);
    const std::array<types::gpio_number_t, kCount> list{static_cast<types::gpio_number_t>(pins)...};
    std::array<uint8_t, kCount * 2> p{};
    for (size_t i = 0; i < kCount; ++i) {
        const uint16_t raw = static_cast<uint16_t>(list[i]);
        p[i * 2]           = static_cast<uint8_t>(raw & 0xFFu);
        p[i * 2 + 1]       = static_cast<uint8_t>((raw >> 8) & 0xFFu);
    }
    return detail::wrapInstruction(OpCode::GpioWriteLow, p);
}

// ---- I2C --------------------------------------------------------------------

constexpr auto i2cWrite8(uint8_t bus_id, uint8_t reg, uint8_t value)
{
    // BusTransfer: [kind=I2C][bus_id][store_id=0xFF][rx_len=0][meta_size=2][prefix_len=1][reg][tx=value]
    return detail::wrapInstruction(OpCode::BusTransfer,
                                   std::array<uint8_t, 8>{static_cast<uint8_t>(types::bus_kind_t::I2C), bus_id,
                                                          kDiscardStoreId, 0, 2, 1, reg, value});
}

constexpr auto i2cWrite16Le(uint8_t bus_id, uint8_t reg, uint16_t value)
{
    return detail::wrapInstruction(
        OpCode::BusTransfer,
        std::array<uint8_t, 9>{static_cast<uint8_t>(types::bus_kind_t::I2C), bus_id, kDiscardStoreId, 0, 2, 1, reg,
                               static_cast<uint8_t>(value & 0xFFu), static_cast<uint8_t>((value >> 8) & 0xFFu)});
}

constexpr auto i2cMaskedWrite8(uint8_t bus_id, uint8_t reg, uint8_t mask, uint8_t value)
{
    return detail::wrapInstruction(OpCode::I2cMaskedWrite, std::array<uint8_t, 5>{bus_id, 1, reg, mask, value});
}

constexpr auto i2cMaskedWrite16(uint8_t bus_id, uint8_t reg_hi, uint8_t reg_lo, uint8_t mask, uint8_t value)
{
    return detail::wrapInstruction(OpCode::I2cMaskedWrite,
                                   std::array<uint8_t, 6>{bus_id, 2, reg_hi, reg_lo, mask, value});
}

constexpr auto i2cBitOn(uint8_t bus_id, uint8_t reg, uint8_t bits)
{
    return i2cMaskedWrite8(bus_id, reg, bits, bits);
}

constexpr auto i2cBitOff(uint8_t bus_id, uint8_t reg, uint8_t bits)
{
    return i2cMaskedWrite8(bus_id, reg, bits, 0);
}

constexpr auto i2cWaitReady(uint8_t bus_id, uint32_t timeout_us, uint32_t interval_us = 1000)
{
    return detail::wrapInstruction(OpCode::I2cWaitReady, std::array<uint8_t, 9>{
                                                             bus_id,
                                                             static_cast<uint8_t>(timeout_us & 0xFFu),
                                                             static_cast<uint8_t>((timeout_us >> 8) & 0xFFu),
                                                             static_cast<uint8_t>((timeout_us >> 16) & 0xFFu),
                                                             static_cast<uint8_t>((timeout_us >> 24) & 0xFFu),
                                                             static_cast<uint8_t>(interval_us & 0xFFu),
                                                             static_cast<uint8_t>((interval_us >> 8) & 0xFFu),
                                                             static_cast<uint8_t>((interval_us >> 16) & 0xFFu),
                                                             static_cast<uint8_t>((interval_us >> 24) & 0xFFu),
                                                         });
}

// ---- SPI Command List / Auto-Grouped Sequence -------------------------------

template <size_t EntrySize>
struct SpiEntry {
    static constexpr size_t kSize = EntrySize;
    std::array<uint8_t, EntrySize> bytes{};
};

/*!
  @brief Encode one SPI entry `[len:LenVar][bytes...]` (command + address + data).
 */
template <typename... Bytes>
constexpr auto cmd(Bytes... bytes)
{
    constexpr size_t kLen    = sizeof...(Bytes);
    constexpr size_t kPrefix = detail::lenVarSize(kLen);
    static_assert(kLen > 0 && kLen <= UINT32_MAX, "SPI entry must have a nonzero wire length");
    const std::array<uint8_t, kLen> raw{static_cast<uint8_t>(bytes)...};
    SpiEntry<kPrefix + kLen> out{};
    detail::encodeLenVar(out.bytes.data(), kLen);
    for (size_t i = 0; i < kLen; ++i) {
        out.bytes[kPrefix + i] = raw[i];
    }
    return out;
}

namespace detail {

template <size_t N>
constexpr auto emitSpiBatch(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs,
                            const Chunk<N>& entries)
{
    // Payload: [bus_id][flags][entries...][0x00]
    // Out-of-range cmd_bytes / addr_bytes (> 4) sets reserved bit7 (0x80) so the
    // runner deterministically rejects it with PROTOCOL_ERROR instead of silently
    // masking to a different transfer shape.
    std::array<uint8_t, 2 + N + 1> p{};
    p[0] = bus_id;
    p[1] = (cmd_bytes > 4 || addr_bytes > 4)
               ? static_cast<uint8_t>(0x80u)
               : static_cast<uint8_t>((cmd_bytes & 0x07u) | ((addr_bytes & 0x07u) << 3) | (keep_cs ? 0x40u : 0x00u));
    for (size_t i = 0; i < N; ++i) {
        p[2 + i] = entries.bytes[i];
    }
    p[2 + N] = 0x00u;  // batch terminator
    return wrapInstruction(OpCode::SpiWriteCmdList, p);
}

// Forward declaration for mutual recursion between SpiEntry and Chunk overloads.
template <size_t AccN, size_t ChunkN, typename... Rest>
constexpr auto spiSeqFold(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs, const Chunk<AccN>& acc,
                          const Chunk<ChunkN>& instr, const Rest&... rest);

// Base case: end of spiSeq items.
template <size_t AccN>
constexpr auto spiSeqFold(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs, const Chunk<AccN>& acc)
{
    if constexpr (AccN == 0) {
        return Chunk<0>{};
    } else {
        return emitSpiBatch(bus_id, cmd_bytes, addr_bytes, keep_cs, acc);
    }
}

// Next item is an SpiEntry -> append into current batch accumulator.
template <size_t AccN, size_t EntryN, typename... Rest>
constexpr auto spiSeqFold(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs, const Chunk<AccN>& acc,
                          const SpiEntry<EntryN>& entry, const Rest&... rest)
{
    Chunk<EntryN> entry_chunk{entry.bytes};
    return spiSeqFold(bus_id, cmd_bytes, addr_bytes, keep_cs, concat2(acc, entry_chunk), rest...);
}

// Next item is a regular instruction Chunk (e.g. delayMs / delayUs / gpio*) ->
// flush accumulated SPI entries as one SpiWriteCmdList, emit the chunk, continue.
template <size_t AccN, size_t ChunkN, typename... Rest>
constexpr auto spiSeqFold(uint8_t bus_id, uint8_t cmd_bytes, uint8_t addr_bytes, bool keep_cs, const Chunk<AccN>& acc,
                          const Chunk<ChunkN>& instr, const Rest&... rest)
{
    if constexpr (AccN == 0) {
        return concat2(instr, spiSeqFold(bus_id, cmd_bytes, addr_bytes, keep_cs, Chunk<0>{}, rest...));
    } else {
        return concat(emitSpiBatch(bus_id, cmd_bytes, addr_bytes, keep_cs, acc), instr,
                      spiSeqFold(bus_id, cmd_bytes, addr_bytes, keep_cs, Chunk<0>{}, rest...));
    }
}

}  // namespace detail

/*!
  @brief Build an SPI sequence that auto-groups adjacent `cmd(...)` entries into
         `SpiWriteCmdList` instructions and splits cleanly on inline `delayMs<>()`,
         `delayUs<>()`, or other instructions.
 */
template <typename... Items>
constexpr auto spiSeq(uint8_t bus_id, const Items&... items)
{
    return detail::spiSeqFold(bus_id, 1, 0, false, Chunk<0>{}, items...);
}

template <uint8_t CmdBytes, uint8_t AddrBytes = 0, bool KeepCs = false, typename... Items>
constexpr auto spiSeqEx(uint8_t bus_id, const Items&... items)
{
    static_assert(CmdBytes <= 4 && AddrBytes <= 4, "cmd_bytes and addr_bytes must be 0..4");
    return detail::spiSeqFold(bus_id, CmdBytes, AddrBytes, KeepCs, Chunk<0>{}, items...);
}

// ---- Script finalizer -------------------------------------------------------

/*!
  @brief Concatenate instruction chunks and append the explicit `0x00` script terminator.
 */
template <typename... Chunks>
constexpr auto makeScript(const Chunks&... chunks)
{
    return detail::concat2(detail::concat(chunks...), Chunk<1>{{0x00u}});
}

}  // namespace lhal::v2::bytecode::cx

#endif
