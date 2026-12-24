// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_NATIVE_ARDUINO_FAKE_ARDUINO_H_
#define LHAL_TEST_NATIVE_ARDUINO_FAKE_ARDUINO_H_

#include <cstddef>
#include <cstdint>

inline constexpr uint8_t NUM_DIGITAL_PINS = 20;
inline constexpr uint8_t INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2, INPUT_PULLDOWN = 3;
inline constexpr uint8_t LOW = 0, HIGH = 1;
inline constexpr uint8_t LSBFIRST = 0, MSBFIRST = 1;

namespace lhal_hostharness {
inline uint8_t gpioMode[NUM_DIGITAL_PINS]{};
inline uint8_t gpioLatch[NUM_DIGITAL_PINS]{};
inline bool enabledHighOutput                             = false;
inline void (*onDigitalWrite)(uint8_t pin, uint8_t level) = nullptr;
// Virtual clock: only delay() moves it.
inline uint32_t nowMs = 0;
}  // namespace lhal_hostharness
inline void pinMode(uint8_t pin, uint8_t mode)
{
    using namespace lhal_hostharness;
    if (mode == OUTPUT && gpioLatch[pin] == HIGH) enabledHighOutput = true;
    gpioMode[pin] = mode;
}
inline void digitalWrite(uint8_t pin, uint8_t level)
{
    using namespace lhal_hostharness;
    if (gpioMode[pin] == OUTPUT && level == HIGH) enabledHighOutput = true;
    gpioLatch[pin] = level;
    if (onDigitalWrite != nullptr) onDigitalWrite(pin, level);
}
inline int digitalRead(uint8_t pin)
{
    using namespace lhal_hostharness;
    return gpioMode[pin] == INPUT ? HIGH : gpioLatch[pin];
}
inline uint32_t millis()
{
    return lhal_hostharness::nowMs;
}
inline void delay(uint32_t ms)
{
    lhal_hostharness::nowMs += ms;
}

class Print {
public:
    virtual ~Print()                   = default;
    virtual size_t write(uint8_t byte) = 0;
    virtual size_t write(const uint8_t* data, size_t size)
    {
        size_t done = 0;
        while (done < size && write(data[done]) == 1) ++done;
        return done;
    }
#if !defined(LHAL_TEST_STREAM_WITHOUT_SPACE_QUERY)
    // As in the cores: 0 also means "not reported, a write may block".
    virtual int availableForWrite()
    {
        return 0;
    }
#endif
    virtual void flush()
    {
    }
};

class Stream : public Print {
public:
    virtual int available() = 0;
    virtual int read()      = 0;
    virtual int peek()      = 0;
};

class HardwareSerial : public Stream {
public:
    virtual explicit operator bool() const = 0;
    virtual int availableForWrite()        = 0;
};

#endif
