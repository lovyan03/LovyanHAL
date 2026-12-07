// SPDX-License-Identifier: MIT
#include <LovyanHAL.hpp>

namespace v2 = lhal::v2;

void checkCommunicationApi(v2::i2c::IBus& bus, v2::i2c::MasterAccessor& i2c, v2::spi::MasterAccessConfig& master,
                           v2::spi::SlaveBusConfig& slave, v2::uart::RxAccessor& uart,
                           v2::slave::FrameSourceView& frames)
{
#if defined(LHAL_CHECK_I2C_PROBE_INTEGER_WAIT)
    bus.probe(0x42, 20);
#elif defined(LHAL_CHECK_I2C_REGISTER8_WIDE_VALUE)
    i2c.writeRegister8(0x00, uint16_t{0x12});
#elif defined(LHAL_CHECK_I2C_REGISTER16BE_WIDE_VALUE)
    i2c.writeRegister16BE(0x00, uint64_t{0x12});
#elif defined(LHAL_CHECK_I2C_REGISTER16LE_WIDE_VALUE)
    i2c.writeRegister16LE(0x00, uint64_t{0x12});
#elif defined(LHAL_CHECK_I2C_REGISTER32BE_WIDE_VALUE)
    i2c.writeRegister32BE(0x00, uint64_t{0x12});
#elif defined(LHAL_CHECK_I2C_REGISTER32LE_WIDE_VALUE)
    i2c.writeRegister32LE(0x00, uint64_t{0x12});
#elif defined(LHAL_CHECK_I2C_REGISTER_EXPLICIT_VALUE_TYPE)
    i2c.writeRegister16BE<uint8_t>(0x00, uint16_t{0x1234});
#elif defined(LHAL_CHECK_I2C_REGISTER_EMPTY_BRACES)
    i2c.writeRegister(0x00, {});
#elif defined(LHAL_CHECK_I2C_REGISTER_BOOL_VALUE)
    i2c.writeRegister8(0x00, true);
#elif defined(LHAL_CHECK_SPI_MASTER_INTEGER_MODE)
    master.setSpiMode(0);
#elif defined(LHAL_CHECK_SPI_MASTER_INTEGER_ORDER)
    master.setBitOrder(0);
#elif defined(LHAL_CHECK_SPI_SLAVE_INTEGER_MODE)
    slave.setSpiMode(0);
#elif defined(LHAL_CHECK_SPI_SLAVE_INTEGER_ORDER)
    slave.setBitOrder(0);
#elif defined(LHAL_CHECK_I2C_UNCHECKED_READ)
    i2c.readRegister8(0x00);
#elif defined(LHAL_CHECK_UART_UNCHECKED_READ_UNTIL)
    uart.readUntil(0, nullptr, 0);
#elif defined(LHAL_CHECK_SLAVE_UNCHECKED_PEEK_FRAME)
    frames.peekFrame();
#else
    bus.probe(0x42);
    bus.probe(0x42, v2::bus::WaitFor::ms(20), 400000);
    i2c.probe();
    i2c.writeRegister8(0x00, 0x1C);
    uint8_t value = 0x1C;
    i2c.writeRegister8(0x00, value);
    i2c.writeRegister8(0x00, 0x1Cu);
    i2c.writeRegister8(0x00, 0x1234u & 0xFF);
    i2c.writeRegister8(0x00, 'M');
    i2c.writeRegister32BE(0x00, 3000000000U);
    i2c.writeRegister(0x00, v2::data::ConstDataSpan{});
    (void)i2c.readRegister8(0x00);
    master.setSpiMode(v2::spi::Mode::Mode0).setBitOrder(v2::spi::BitOrder::MsbFirst);
    slave.setSpiMode(v2::spi::Mode::Mode3).setBitOrder(v2::spi::BitOrder::LsbFirst);
#endif
}
