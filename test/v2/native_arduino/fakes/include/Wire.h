// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_NATIVE_ARDUINO_FAKE_WIRE_H_
#define LHAL_TEST_NATIVE_ARDUINO_FAKE_WIRE_H_

#include <cstddef>
#include <cstdint>

// Arduino-ESP32's public Wire surface used by the lhal Arduino I2C backend.
class TwoWire {
public:
    bool begin();
    bool begin(int sda_pin, int scl_pin, uint32_t frequency = 0);
    bool end();
    bool setClock(uint32_t frequency);
#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
    void setTimeOut(uint16_t timeout_ms);
    uint16_t getTimeOut() const
    {
        return _timeout_ms;
    }
#endif
    void beginTransmission(uint8_t address);
    size_t write(const uint8_t* data, size_t size);
    uint8_t endTransmission(bool send_stop = true);
    size_t requestFrom(uint8_t address, size_t size, bool send_stop);
    int read();

#if !defined(LHAL_TEST_NO_WIRE_TIMEOUT)
private:
    uint16_t _timeout_ms = 50;
#endif
};

extern TwoWire Wire;

#endif
