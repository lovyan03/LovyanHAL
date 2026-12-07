// SPDX-License-Identifier: MIT
#ifndef LHAL_BYTECODE_BYTECODE_WIRE_HPP_
#define LHAL_BYTECODE_BYTECODE_WIRE_HPP_

#include "../data.hpp"

#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::bytecode {

/*!
  @brief Decoded little-endian length prefix.

  `consumed == 0` means `src` is too short to decode; `valid == false`
  means the reserved marker byte (0xFF) was encountered.
 */
struct LenVar {
    size_t value    = 0;
    size_t consumed = 0;
    bool valid      = true;
};

constexpr LenVar decodeLenVar(data::ConstDataSpan src)
{
    LenVar out;
    if (src.data == nullptr || src.size < 1) return out;
    const uint8_t head = src.data[0];
    if (head <= 0xFCu) {
        out.value    = head;
        out.consumed = 1;
        return out;
    }
    if (head == 0xFFu) {
        out.valid = false;
        return out;
    }
    if (head == 0xFDu) {
        if (src.size < 3) return out;
        out.value    = static_cast<size_t>(src.data[1]) | (static_cast<size_t>(src.data[2]) << 8);
        out.consumed = 3;
        return out;
    }
    if (src.size < 5) return out;
    out.value = static_cast<size_t>(src.data[1]) | (static_cast<size_t>(src.data[2]) << 8) |
                (static_cast<size_t>(src.data[3]) << 16) | (static_cast<size_t>(src.data[4]) << 24);
    out.consumed = 5;
    return out;
}

namespace detail {

constexpr size_t lenVarSize(uint32_t value)
{
    return value <= 0xFCu ? 1 : (value <= 0xFFFFu ? 3 : 5);
}

constexpr size_t encodeLenVar(uint8_t* dst, uint32_t value)
{
    if (value <= 0xFCu) {
        dst[0] = static_cast<uint8_t>(value);
        return 1;
    }
    if (value <= 0xFFFFu) {
        dst[0] = 0xFDu;
        dst[1] = static_cast<uint8_t>(value);
        dst[2] = static_cast<uint8_t>(value >> 8);
        return 3;
    }
    dst[0] = 0xFEu;
    dst[1] = static_cast<uint8_t>(value);
    dst[2] = static_cast<uint8_t>(value >> 8);
    dst[3] = static_cast<uint8_t>(value >> 16);
    dst[4] = static_cast<uint8_t>(value >> 24);
    return 5;
}

constexpr size_t varU32Size(uint32_t value)
{
    return value <= 0xFFu ? 1 : (value <= 0xFFFFu ? 2 : (value <= 0xFFFFFFu ? 3 : 4));
}

constexpr void encodeVarU32(uint8_t* dst, uint32_t value, size_t width)
{
    for (size_t i = 0; i < width; ++i) {
        dst[i] = static_cast<uint8_t>(value >> (i * 8));
    }
}

constexpr bool decodeVarU32(data::ConstDataSpan src, uint32_t& out)
{
    if (src.data == nullptr || src.size == 0 || src.size > 4) return false;
    uint32_t value = 0;
    for (size_t i = 0; i < src.size; ++i) {
        value |= static_cast<uint32_t>(src.data[i]) << (i * 8);
    }
    out = value;
    return true;
}

}  // namespace detail
}  // namespace lhal::v2::bytecode

#endif  // LHAL_BYTECODE_BYTECODE_WIRE_HPP_
