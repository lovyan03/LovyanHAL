// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_NATIVE_ARDUINO_FAKE_SPI_H_
#define LHAL_TEST_NATIVE_ARDUINO_FAKE_SPI_H_

#include <Arduino.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

inline constexpr uint8_t SPI_MODE0 = 0, SPI_MODE1 = 1, SPI_MODE2 = 2, SPI_MODE3 = 3;

struct SPISettings {
    SPISettings(uint32_t clock_hz, uint8_t bit_order, uint8_t data_mode)
        : clock{clock_hz}, order{bit_order}, mode{data_mode}
    {
    }
    uint32_t clock;
    uint8_t order;
    uint8_t mode;
};

// Records every call in order as text; digitalWrite events join the same log.
// Received bytes come from `rx` (0x00 once empty).
class SPIClass {
public:
    std::string log;
    std::deque<uint8_t> rx;
    bool begin_succeeds = true;

#if defined(LHAL_TEST_ARDUINO_SPI_ESP32)
    bool begin(int sck = -1, int miso = -1, int mosi = -1, int ss = -1)
    {
        add("begin(" + std::to_string(sck) + "," + std::to_string(miso) + "," + std::to_string(mosi) + "," +
            std::to_string(ss) + ")");
        return begin_succeeds;
    }
    void transferBits(uint32_t, uint32_t*, uint8_t bits)
    {
        add("bits" + std::to_string(bits));
    }
    void transferBytes(const uint8_t* data, uint8_t* out, uint32_t size)
    {
        for (uint32_t i = 0; i < size; ++i) {
            const uint8_t received = exchange(data != nullptr ? data[i] : 0xFF);
            if (out != nullptr) out[i] = received;
        }
    }
    void writeBytes(const uint8_t* data, uint32_t size)
    {
        transferBytes(data, nullptr, size);
    }
#else
    void begin()
    {
        add("begin");
    }
#endif
    void end()
    {
        add("end");
    }
    void beginTransaction(SPISettings settings)
    {
        add("open(" + std::to_string(settings.clock) + (settings.order == MSBFIRST ? ",M," : ",L,") +
            std::to_string(settings.mode) + ")");
    }
    void endTransaction()
    {
        add("close");
    }
    uint8_t transfer(uint8_t data)
    {
        return exchange(data);
    }
    void add(const std::string& entry)
    {
        log += (log.empty() ? "" : " ") + entry;
    }

private:
    uint8_t exchange(uint8_t data)
    {
        static const char* digits = "0123456789ABCDEF";
        add(std::string{digits[data >> 4], digits[data & 15]});
        if (rx.empty()) return 0;
        const uint8_t received = rx.front();
        rx.pop_front();
        return received;
    }
};

inline SPIClass SPI;

#endif
