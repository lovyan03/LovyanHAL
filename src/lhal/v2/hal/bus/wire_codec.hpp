// SPDX-License-Identifier: MIT
#ifndef LHAL_BUS_WIRE_CODEC_HPP_
#define LHAL_BUS_WIRE_CODEC_HPP_

#include "../data.hpp"
#include "wait.hpp"

namespace lhal::v2::bus {

// Config codecs live next to the types they serialize. Access acquisition
// waits and other local state remain in the caller's configuration.
template <class Config>
struct WireCodec;

namespace wire {

// Little-endian field helpers shared by every wire format of the library.
// constexpr so that codecs can also be checked at compile time.

constexpr void putU16(uint8_t* dst, uint16_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFF);
    dst[1] = static_cast<uint8_t>(v >> 8);
}

constexpr void putI16(uint8_t* p, int16_t value)
{
    putU16(p, static_cast<uint16_t>(value));
}

constexpr uint16_t getU16(const uint8_t* p)
{
    // Widen to unsigned first: where `int` is 16 bits wide, shifting the
    // promoted byte into the sign bit would be undefined.
    return static_cast<uint16_t>(static_cast<unsigned>(p[0]) | (static_cast<unsigned>(p[1]) << 8));
}

constexpr int16_t getI16(const uint8_t* p)
{
    return static_cast<int16_t>(getU16(p));
}

template <size_t Unit>
constexpr uint8_t bufferUnits(size_t value)
{
    const size_t units = (value + Unit - 1) / Unit;
    return units > 255 ? 255 : static_cast<uint8_t>(units);
}

constexpr void putU32(uint8_t* dst, uint32_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFF);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

constexpr void putU64(uint8_t* dst, uint64_t value)
{
    for (unsigned shift = 0; shift < 64; shift += 8) dst[shift / 8] = static_cast<uint8_t>(value >> shift);
}

constexpr uint32_t getU32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

constexpr bool u32FieldExceeds(data::ConstDataSpan src, size_t offset, uint32_t limit)
{
    return src.data != nullptr && offset <= src.size && src.size - offset >= 4 && getU32(src.data + offset) > limit;
}

// A failed read leaves the cursor and output unchanged.
struct FieldReader {
    const uint8_t* p = nullptr;
    size_t n         = 0;

    explicit FieldReader(data::ConstDataSpan src) : p{src.data}, n{src.data != nullptr ? src.size : 0}
    {
    }

    bool u8(uint8_t& v)
    {
        if (n < 1) {
            return false;
        }
        v = p[0];
        p += 1;
        n -= 1;
        return true;
    }
    bool u16(uint16_t& v)
    {
        if (n < 2) {
            return false;
        }
        v = getU16(p);
        p += 2;
        n -= 2;
        return true;
    }
    bool u32(uint32_t& v)
    {
        if (n < 4) {
            return false;
        }
        v = getU32(p);
        p += 4;
        n -= 4;
        return true;
    }
    bool u32(bus::Wait& wait)
    {
        uint32_t milliseconds;
        if (!u32(milliseconds)) return false;
        wait = milliseconds == types::TIMEOUT_FOREVER ? bus::Wait{bus::WaitForever{}}
                                                      : bus::Wait{bus::WaitFor::ms(milliseconds)};
        return true;
    }
    bool u64(uint64_t& v)
    {
        if (n < 8) return false;
        v = 0;
        for (unsigned shift = 0; shift < 64; shift += 8) v |= uint64_t{p[shift / 8]} << shift;
        p += 8;
        n -= 8;
        return true;
    }
    bool i16(int16_t& v)
    {
        uint16_t raw = 0;
        if (!u16(raw)) {
            return false;
        }
        v = static_cast<int16_t>(raw);
        return true;
    }
    bool boolean(bool& v)
    {
        uint8_t raw = 0;
        if (!u8(raw)) {
            return false;
        }
        v = raw != 0;
        return true;
    }
};

}  // namespace wire
}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_WIRE_CODEC_HPP_
