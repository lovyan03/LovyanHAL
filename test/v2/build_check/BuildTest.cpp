// SPDX-License-Identifier: MIT
// =============================================================================
// M5HAL — BuildTest
//
// CI build verification: exercises public API types and functions so that
// a successful compile proves the API surface has not broken. This file
// is NOT a runnable example — see HowToUse/ for working tutorials.
//
// Build:
//   pio run -e BuildTest_esp32
//   pio run -e BuildTest_esp32s3
//   pio run -e BuildTest_host       (POSIX native)
// The same file is included by the official ESP-IDF and SPRESENSE CI wrappers.
// =============================================================================

#include <LovyanHAL_remote.hpp>
#include <lhal/hal/v2/data/limited.hpp>
#include <lhal/hal/v2/data/ring.hpp>

#include <type_traits>

namespace lhal_ns = lhal::v2;

// ---------------------------------------------------------------------------
// Error and result types
// ---------------------------------------------------------------------------
static void checkErrorAndResult()
{
    lhal::v2::error::error_t ok       = lhal::v2::error::error_t::OK;
    lhal::v2::error::error_t timeout  = lhal::v2::error::error_t::TIMEOUT_ERROR;
    lhal::v2::error::error_t invalid  = lhal::v2::error::error_t::INVALID_ARGUMENT;
    lhal::v2::error::error_t missing  = lhal::v2::error::error_t::NOT_IMPLEMENTED;
    lhal::v2::error::error_t busy     = lhal::v2::error::error_t::BUSY;
    lhal::v2::error::error_t io       = lhal::v2::error::error_t::IO_ERROR;
    lhal::v2::error::error_t closed   = lhal::v2::error::error_t::CLOSED;
    lhal::v2::error::error_t resource = lhal::v2::error::error_t::OUT_OF_RESOURCE;
    lhal::v2::error::error_t overflow = lhal::v2::error::error_t::BUFFER_OVERFLOW;

    (void)lhal::v2::error::isOk(ok);
    (void)lhal::v2::error::isError(timeout);
    (void)lhal::v2::error::toString(invalid);
    (void)missing;
    (void)busy;
    (void)io;
    (void)closed;
    (void)resource;
    (void)overflow;

    lhal::v2::result_t<int> ok_val{42};
    (void)ok_val.has_value();
    (void)ok_val.value();
    (void)static_cast<bool>(ok_val);
    int deref = *ok_val;
    (void)deref;

    lhal::v2::result_t<int> err_val = m5::stl::make_unexpected(timeout);
    (void)err_val.has_value();
    (void)err_val.error();
    (void)static_cast<bool>(err_val);

    lhal::v2::result_t<void> ok_void{};
    (void)ok_void.has_value();
    (void)static_cast<bool>(ok_void);

    lhal::v2::result_t<void> err_void = m5::stl::make_unexpected(invalid);
    (void)err_void.has_value();
    (void)err_void.error();
}

// ---------------------------------------------------------------------------
// Bus base types
// ---------------------------------------------------------------------------
static void checkBusBase()
{
    (void)sizeof(lhal::v2::bus::IBusConfig);
    (void)sizeof(lhal::v2::bus::ITransferDesc);
    (void)sizeof(lhal::v2::bus::IAccessConfig);
    (void)sizeof(lhal::v2::bus::IAccessor);
    (void)sizeof(lhal::v2::bus::IBus);
    (void)sizeof(lhal::v2::bus::BusCapabilities);
    (void)lhal::v2::bus::BusFeature::MasterTransfer;
    (void)lhal::v2::bus::BusLimit::MaxAtomicTxBytes;
    lhal::v2::bus::TransferTotals totals;
    totals.tx = 1;
    totals.rx = 2;
    lhal::v2::bus::TransferTotals other;
    other.tx = 3;
    other.rx = 4;
    totals.add(other);
    totals.clear();
    (void)totals;

    lhal::v2::bus::IBus* bus           = nullptr;
    lhal::v2::bus::IAccessor* accessor = nullptr;
    if (false) {
        (void)bus->getConfig();
        (void)bus->getBusKind();
        (void)bus->backendKind();
        (void)bus->controllerId();
        (void)bus->maxFrequency();
        (void)bus->backendGeneration();
        const auto caps = bus->capabilities();
        (void)caps.supports(lhal::v2::bus::BusFeature::Transmit);
        (void)caps.limit(lhal::v2::bus::BusLimit::MaxFrequencyHz);
        (void)caps.generation();

        (void)accessor->getConfig();
        (void)accessor->getBusKind();
        (void)accessor->isBound();
        (void)accessor->getBus();
        (void)accessor->getBusConfig();
        (void)accessor->inAccess();
    }
}

// ---------------------------------------------------------------------------
// Allocation intent and bus views
// ---------------------------------------------------------------------------
static void checkAllocationAndBusViews()
{
    lhal::v2::types::AllocationIntent auto_intent   = lhal::v2::bus::automatic();
    lhal::v2::types::AllocationIntent require_hw    = lhal::v2::bus::requireHardware();
    lhal::v2::types::AllocationIntent prefer_hw     = lhal::v2::bus::preferHardware();
    lhal::v2::types::AllocationIntent software_only = lhal::v2::bus::software();
    lhal::v2::types::AllocationIntent require_ctl   = lhal::v2::bus::requireController(0);
    lhal::v2::types::AllocationIntent prefer_ctl    = lhal::v2::bus::preferController(1);

    (void)auto_intent.valid();
    (void)require_hw.valid();
    (void)prefer_hw.valid();
    (void)software_only.valid();
    (void)require_ctl.valid();
    (void)prefer_ctl.valid();
    (void)lhal::v2::types::ControllerMode::Any;
    (void)lhal::v2::types::ControllerMode::Prefer;
    (void)lhal::v2::types::ControllerMode::Require;
    (void)lhal::v2::types::BackendKind::Software;
    (void)lhal::v2::types::BackendKind::Hardware;

    lhal::v2::i2c::BusView i2c_view;
    lhal::v2::spi::BusView spi_view;
    lhal::v2::uart::BusView uart_view;
    lhal::v2::i2s::BusView i2s_view;
    lhal::v2::pdm::BusView pdm_view;
    (void)i2c_view;
    (void)spi_view;
    (void)uart_view;
    (void)i2s_view;
    (void)pdm_view;

    lhal::v2::i2c::LogicalBusConfig i2c_log =
        lhal::v2::i2c::LogicalBusConfig{}.setPinScl(22).setPinSda(21).setIntent(require_hw);
    lhal::v2::spi::LogicalBusConfig spi_log =
        lhal::v2::spi::LogicalBusConfig{}.setPinClk(18).setPinMosi(23).setPinMiso(19).setIntent(prefer_hw);
    lhal::v2::uart::LogicalBusConfig uart_log =
        lhal::v2::uart::LogicalBusConfig{}.setPinTx(17).setPinRx(16).setIntent(auto_intent);
    lhal::v2::i2s::LogicalBusConfig i2s_log =
        lhal::v2::i2s::LogicalBusConfig{}.setPinBclk(26).setPinWs(25).setPinDout(22).setPinDin(21).setIntent(
            software_only);
    lhal::v2::pdm::LogicalBusConfig pdm_log =
        lhal::v2::pdm::LogicalBusConfig{}.setPinClk(0).setPinDin(34).setIntent(require_hw);
    (void)i2c_log.pin_scl;
    (void)spi_log.pin_clk;
    (void)uart_log.pin_tx;
    (void)i2s_log.pin_bclk;
    (void)pdm_log.pin_clk;

    if (false) {
        auto i2c_bus = i2c_view.acquire(i2c_log);
        (void)i2c_view.close(i2c_bus.value());
        (void)i2c_view.commitBuses(lhal::v2::bus::WaitForever{});
        (void)i2c_view.hardwareInUse();

        auto spi_bus = spi_view.acquire(spi_log);
        (void)spi_view.close(spi_bus.value());
        (void)spi_view.commitBuses(lhal::v2::bus::WaitForever{});
        (void)spi_view.hardwareInUse();

        auto uart_bus = uart_view.acquire(uart_log);
        (void)uart_view.close(uart_bus.value());
        (void)uart_view.commitBuses(lhal::v2::bus::WaitForever{});
        (void)uart_view.hardwareInUse();

        auto i2s_bus = i2s_view.acquire(i2s_log);
        (void)i2s_view.close(i2s_bus.value());
        (void)i2s_view.commitBuses(lhal::v2::bus::WaitForever{});
        (void)i2s_view.hardwareInUse();

        auto pdm_bus = pdm_view.acquire(pdm_log);
        (void)pdm_view.close(pdm_bus.value());
        (void)pdm_view.commitBuses(lhal::v2::bus::WaitForever{});
        (void)pdm_view.hardwareInUse();
    }
}

// ---------------------------------------------------------------------------
// I2C types
// ---------------------------------------------------------------------------
static void checkI2C()
{
    (void)sizeof(lhal::v2::i2c::IBus);
    (void)sizeof(lhal::v2::i2c::IBusConfig);
    (void)sizeof(lhal::v2::i2c::BusConfig);
    (void)sizeof(lhal::v2::i2c::LogicalBusConfig);
    (void)sizeof(lhal::v2::i2c::MasterAccessConfig);
    (void)sizeof(lhal::v2::i2c::MasterAccessor);
    (void)sizeof(lhal::v2::i2c::TransferDesc);

    lhal::v2::i2c::IBusConfig bus_cfg = lhal::v2::i2c::IBusConfig{}.setPinScl(22).setPinSda(21);
    (void)bus_cfg.pin_scl;
    (void)bus_cfg.pin_sda;
    (void)bus_cfg.getBusKind();

    auto acc_cfg = lhal::v2::i2c::MasterAccessConfig{}
                       .setFreq(400000)
                       .setStallLimit(::lhal::v2::bus::WaitFor::ms(10))
                       .setAddress(0x3C)
                       .setAddressIs10Bit(false)
                       .setRegisterAddressBytes(1)
                       .setUseRestart(true);
    (void)acc_cfg.getBusKind();

    lhal::v2::i2c::TransferDesc no_prefix;
    lhal::v2::i2c::TransferDesc reg8{uint8_t{0x12}};
    lhal::v2::i2c::TransferDesc reg16{uint16_t{0x1234}};
    lhal::v2::i2c::TransferDesc bytes2{uint8_t{0x01}, uint8_t{0x02}};
    lhal::v2::i2c::TransferDesc bytes3{uint8_t{0x01}, uint8_t{0x02}, uint8_t{0x03}};
    lhal::v2::i2c::TransferDesc bytes4{uint8_t{0x01}, uint8_t{0x02}, uint8_t{0x03}, uint8_t{0x04}};
    (void)no_prefix.prefix_len;
    (void)reg8.prefix[0];
    (void)reg16.prefix_len;
    (void)bytes2.prefix_len;
    (void)bytes3.prefix_len;
    (void)bytes4.prefix_len;

    lhal::v2::i2c::MasterAccessor accessor;
    lhal::v2::i2c::MasterAccessor configured{acc_cfg};
    (void)accessor;
    (void)configured;

    lhal::v2::i2c::IBus* bus = nullptr;
    uint8_t buf[4]        = {};
    lhal::v2::data::MemorySource src{buf, sizeof(buf)};
    lhal::v2::data::MemorySink dst{buf, sizeof(buf)};
    if (false) {
        (void)bus->probe(0x3C);
        (void)bus->probe(0x3C, lhal::v2::bus::WaitFor::ms(10), 400000);

        (void)accessor.bind(*bus);
        (void)accessor.getConfig();
        (void)accessor.getBus();
        (void)accessor.setConfig(acc_cfg);
        (void)accessor.beginAccess();
        (void)accessor.transfer(no_prefix, lhal::v2::data::ConstDataSpan{buf, sizeof(buf)},
                                lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.transfer(no_prefix, &src, sizeof(buf), &dst, sizeof(buf));
        (void)accessor.endAccess();
        (void)accessor.transferBusy();
        (void)accessor.getLastTransferStatus();
        (void)accessor.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.write(src, sizeof(buf));
        (void)accessor.write(buf, sizeof(buf));
        (void)accessor.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.read(dst, sizeof(buf));
        (void)accessor.read(buf, sizeof(buf));
        (void)accessor.writeRegister(0x12, lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.writeRegister8(0x12, uint8_t{0x34});
        (void)accessor.writeRegister16BE(0x12, uint16_t{0x34});
        (void)accessor.writeRegister16LE(0x12, uint16_t{0x34});
        (void)accessor.writeRegister32BE(0x12, uint32_t{0x34});
        (void)accessor.writeRegister32LE(0x12, uint32_t{0x34});
        (void)accessor.writeRegister(0x12, buf, sizeof(buf));
        (void)accessor.writeRegister(0x12, src, sizeof(buf));
        (void)accessor.readRegister(0x12, lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.readRegister(0x12, buf, sizeof(buf));
        (void)accessor.readRegister8(0x12);
        (void)accessor.readRegister16BE(0x12);
        (void)accessor.readRegister16LE(0x12);
        (void)accessor.readRegister32BE(0x12);
        (void)accessor.readRegister32LE(0x12);
        (void)accessor.readRegister(0x12, dst, sizeof(buf));
        (void)accessor.probe();
    }
}

// ---------------------------------------------------------------------------
// SPI types
// ---------------------------------------------------------------------------
static void checkSPI()
{
    (void)sizeof(lhal::v2::spi::IBus);
    (void)sizeof(lhal::v2::spi::IBusConfig);
    (void)sizeof(lhal::v2::spi::BusConfig);
    (void)sizeof(lhal::v2::spi::LogicalBusConfig);
    (void)sizeof(lhal::v2::spi::MasterAccessConfig);
    (void)sizeof(lhal::v2::spi::MasterAccessor);
    (void)sizeof(lhal::v2::spi::TransferDesc);

    auto bus_cfg = lhal::v2::spi::IBusConfig{}
                       .setPinClk(18)
                       .setPinMosi(23)
                       .setPinMiso(19)
                       .setPinDc(27)
                       .setPinD2(2)
                       .setPinD3(4)
                       .setPinD4(12)
                       .setPinD5(13)
                       .setPinD6(14)
                       .setPinD7(15);
    (void)bus_cfg.pin_clk;
    (void)bus_cfg.pin_mosi;
    (void)bus_cfg.pin_miso;
    (void)bus_cfg.getBusKind();

    lhal::v2::spi::IBusConfig write_only_cfg = lhal::v2::spi::IBusConfig{}.setPinClk(18).setPinMosi(23);
    (void)write_only_cfg.pin_miso;

    auto acc_cfg = lhal::v2::spi::MasterAccessConfig{}
                       .setPinCs(5)
                       .setPinDc(27)
                       .setFreq(40000000)
                       .setDataPath(lhal::v2::spi::DataPath::FullDuplex)
                       .setDcMode(lhal::v2::spi::DcMode::Pin)
                       .setLineWidths(lhal::v2::spi::PhaseWidths{})
                       .setSpiMode(lhal::v2::spi::Mode::Mode0)
                       .setBitOrder(lhal::v2::spi::BitOrder::MsbFirst)
                       .setCommandBits(8)
                       .setAddressBits(24)
                       .setReadDummyCycles(8)
                       .setWriteDummyCycles(0);
    (void)lhal::v2::spi::MasterAccessConfig{}
        .setSpiMode(lhal::v2::spi::Mode::Mode1)
        .setSpiMode(lhal::v2::spi::Mode::Mode2)
        .setSpiMode(lhal::v2::spi::Mode::Mode3)
        .setBitOrder(lhal::v2::spi::BitOrder::LsbFirst);
    (void)acc_cfg.setupWithPinDc(27);
    (void)acc_cfg.setupWithDcBit();
    (void)acc_cfg.getBusKind();
    (void)lhal::v2::spi::MasterAccessConfig{}
        .setDataPath(lhal::v2::spi::DataPath::HalfDuplex)
        .setDataPath(lhal::v2::spi::DataPath::HalfDuplexSharedMosi)
        .setDcMode(lhal::v2::spi::DcMode::None)
        .setDcMode(lhal::v2::spi::DcMode::Bit)
        .setLineWidths(lhal::v2::spi::LaneWidth::Single, lhal::v2::spi::LaneWidth::Dual, lhal::v2::spi::LaneWidth::Quad)
        .setLineWidths(lhal::v2::spi::LaneWidth::Octal, lhal::v2::spi::LaneWidth::Octal, lhal::v2::spi::LaneWidth::Octal);

    lhal::v2::spi::TransferDesc desc;
    desc.dc_level_valid   = true;
    desc.dc_level         = false;
    desc.command          = 0x9F;
    desc.address          = 0x123456;
    desc.command_bytes    = 1;
    desc.address_bytes    = 3;
    desc.dummy_cycles     = 8;
    desc.command_dc_level = 0;
    desc.address_dc_level = 1;
    desc.data_dc_level    = 1;
    desc.setLineWidths(lhal::v2::spi::LaneWidth::Single, lhal::v2::spi::LaneWidth::Single, lhal::v2::spi::LaneWidth::Quad)
        .setLineWidths(lhal::v2::spi::PhaseWidths{});
    (void)desc.override_line_widths;
    (void)desc.line_widths.allSingle();
    (void)desc;

    lhal::v2::spi::MasterAccessor accessor;
    lhal::v2::spi::MasterAccessor configured{acc_cfg};
    (void)accessor;
    (void)configured;

    lhal::v2::spi::IBus* bus = nullptr;
    uint8_t buf[4]        = {};
    lhal::v2::data::MemorySource src{buf, sizeof(buf)};
    lhal::v2::data::MemorySink dst{buf, sizeof(buf)};
    using Operation = lhal::v2::bus::OperationContext<lhal::v2::spi::MasterAccessConfig>;
    static_assert(!std::is_default_constructible<Operation>::value, "OperationContext is an Accessor-owned capability");
    static_assert(!std::is_constructible<Operation, const lhal::v2::spi::MasterAccessConfig&>::value,
                  "OperationContext cannot be externally constructed from config");
    static_assert(!std::is_copy_constructible<Operation>::value, "OperationContext authority must not be copied");
    if (false) {
        (void)accessor.bind(*bus);
        (void)accessor.getConfig();
        (void)accessor.getBus();
        (void)accessor.setConfig(acc_cfg);
        (void)accessor.beginAccess();
        (void)accessor.transfer(desc, lhal::v2::data::ConstDataSpan{buf, sizeof(buf)},
                                lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.transfer(desc, &src, sizeof(buf), &dst, sizeof(buf));
        (void)accessor.transfer(desc, &src, &dst, sizeof(buf));
        (void)accessor.endAccess();
        (void)accessor.transferBusy();
        (void)accessor.getLastTransferStatus();
        (void)accessor.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.write(src, sizeof(buf));
        (void)accessor.write(buf, sizeof(buf));
        (void)accessor.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.read(dst, sizeof(buf));
        (void)accessor.read(buf, sizeof(buf));
        (void)accessor.writeCommand(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.writeCommand(uint32_t{0x2A});
        (void)accessor.writeCommandAddress(uint32_t{0x2A}, uint32_t{0x010203});
        (void)accessor.writeCommandData(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.writeCommandData(uint32_t{0x2C}, lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.writeCommandData(uint32_t{0x2C}, src, sizeof(buf));
        (void)accessor.writeCommandAddressData(uint32_t{0x2C}, uint32_t{0x010203},
                                               lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.writeCommandAddressData(uint32_t{0x2C}, uint32_t{0x010203}, src, sizeof(buf));
        (void)accessor.readCommandData(uint32_t{0x0A}, lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.readCommandData(uint32_t{0x0A}, dst, sizeof(buf));
        (void)accessor.readCommandAddressData(uint32_t{0x0B}, uint32_t{0x010203},
                                              lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.readCommandAddressData(uint32_t{0x0B}, uint32_t{0x010203}, dst, sizeof(buf));
        (void)accessor.sendDummyClock(8);
        lhal::v2::bus::ScopedAccess access_scope{accessor};
        (void)access_scope.has_value();
        (void)access_scope.error();
    }
}

// ---------------------------------------------------------------------------
// UART types
// ---------------------------------------------------------------------------
static void checkUART()
{
    (void)sizeof(lhal::v2::uart::IBus);
    (void)sizeof(lhal::v2::uart::IBusConfig);
    (void)sizeof(lhal::v2::uart::BusConfig);
    (void)sizeof(lhal::v2::uart::LogicalBusConfig);
    (void)sizeof(lhal::v2::uart::AccessConfig);
    (void)sizeof(lhal::v2::uart::TxAccessor);
    (void)sizeof(lhal::v2::uart::RxAccessor);
    (void)sizeof(lhal::v2::uart::Accessor);

    auto bus_cfg = lhal::v2::uart::IBusConfig{}
                       .setPinTx(17)
                       .setPinRx(16)
                       .setPinRts(4)
                       .setPinCts(5)
                       .setRxBufferSize(512)
                       .setTxBufferSize(256);
    (void)bus_cfg.pin_tx;
    (void)bus_cfg.pin_rx;
    (void)bus_cfg.getBusKind();

    auto acc_cfg = lhal::v2::uart::AccessConfig{}
                       .setBaudRate(115200)
                       .setFirstByteTimeout(lhal::v2::bus::WaitFor::ms(100))
                       .setInterByteTimeout(lhal::v2::bus::WaitFor::ms(20))
                       .setWriteTimeout(lhal::v2::bus::WaitFor::ms(1000))
                       .setDataBits(8)
                       .setStopBits(1)
                       .setParity(lhal::v2::uart::parity_t::None)
                       .setInvert(false);
    (void)acc_cfg.getBusKind();
    (void)lhal::v2::uart::parity_t::Even;
    (void)lhal::v2::uart::parity_t::Odd;
    (void)lhal::v2::uart::Channel::None;
    (void)lhal::v2::uart::Channel::Tx;
    (void)lhal::v2::uart::Channel::Rx;
    (void)lhal::v2::uart::Channel::TxRx;
    (void)lhal::v2::uart::hasChannel(lhal::v2::uart::Channel::TxRx, lhal::v2::uart::Channel::Tx);

    lhal::v2::uart::TxAccessor tx;
    lhal::v2::uart::RxAccessor rx;
    lhal::v2::uart::Accessor accessor;
    lhal::v2::uart::TxAccessor tx_cfg{acc_cfg};
    lhal::v2::uart::RxAccessor rx_cfg{acc_cfg};
    lhal::v2::uart::Accessor accessor_cfg{acc_cfg};
    (void)tx;
    (void)rx;
    (void)accessor;
    (void)tx_cfg;
    (void)rx_cfg;
    (void)accessor_cfg;

    lhal::v2::uart::IBus* bus = nullptr;
    uint8_t buf[4]         = {};
    lhal::v2::data::MemorySource src{buf, sizeof(buf)};
    lhal::v2::data::MemorySink dst{buf, sizeof(buf)};
    if (false) {
        (void)tx.bind(*bus);
        (void)tx.getConfig();
        (void)tx.getBus();
        (void)tx.setConfig(acc_cfg);
        (void)tx.beginAccess();
        (void)tx.endAccess();
        (void)tx.inAccess();
        (void)tx.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)tx.write(src, sizeof(buf));
        (void)tx.write(buf, sizeof(buf));

        (void)rx.bind(*bus);
        (void)rx.getConfig();
        (void)rx.getBus();
        (void)rx.setConfig(acc_cfg);
        (void)rx.beginAccess();
        (void)rx.endAccess();
        (void)rx.inAccess();
        (void)rx.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)rx.read(dst, sizeof(buf));
        (void)rx.read(buf, sizeof(buf));
        (void)rx.readUntil('\n', buf, sizeof(buf));
        (void)rx.readableBytes();

        (void)accessor.bind(*bus);
        (void)accessor.getConfig();
        (void)accessor.getBus();
        (void)accessor.tx();
        (void)accessor.rx();
        (void)accessor.setConfig(acc_cfg);
        (void)accessor.beginAccess();
        (void)accessor.endAccess();
        (void)accessor.inAccess();
        (void)accessor.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.write(src, sizeof(buf));
        (void)accessor.write(buf, sizeof(buf));
        (void)accessor.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.read(dst, sizeof(buf));
        (void)accessor.read(buf, sizeof(buf));
        (void)accessor.readUntil('\n', buf, sizeof(buf));
        (void)accessor.readableBytes();
    }
}

// ---------------------------------------------------------------------------
// I2S types
// ---------------------------------------------------------------------------
static void checkI2S()
{
    (void)sizeof(lhal::v2::i2s::IBus);
    (void)sizeof(lhal::v2::i2s::IBusConfig);
    (void)sizeof(lhal::v2::i2s::LogicalBusConfig);
    (void)sizeof(lhal::v2::i2s::AccessConfig);
    (void)sizeof(lhal::v2::i2s::TxAccessor);
    (void)sizeof(lhal::v2::i2s::RxAccessor);
    (void)sizeof(lhal::v2::i2s::Accessor);

    lhal::v2::i2s::IBusConfig tx_cfg = lhal::v2::i2s::IBusConfig{}.setPinBclk(26).setPinWs(25).setPinDout(22);
    lhal::v2::i2s::IBusConfig rx_cfg = lhal::v2::i2s::IBusConfig{}.setPinBclk(26).setPinWs(25).setPinDin(21);
    auto duplex_cfg               = lhal::v2::i2s::IBusConfig{}
                          .setPinBclk(26)
                          .setPinWs(25)
                          .setPinDout(22)
                          .setPinDin(21)
                          .setPinMclk(0)
                          .setTxBufferSize(4096)
                          .setRxBufferSize(4096)
                          .setRole(lhal::v2::i2s::IBusConfig::Role::Master);
    (void)tx_cfg.pin_dout;
    (void)rx_cfg.pin_din;
    (void)duplex_cfg.pin_bclk;
    (void)duplex_cfg.getBusKind();
    (void)lhal::v2::i2s::IBusConfig::Role::Slave;

    auto acc_cfg = lhal::v2::i2s::AccessConfig{}
                       .setSampleRateHz(48000)
                       .setWriteTimeout(lhal::v2::bus::WaitFor::ms(100))
                       .setReadTimeout(lhal::v2::bus::WaitFor::ms(100))
                       .setBitsPerSample(16)
                       .setChannels(2);
    (void)acc_cfg.getBusKind();
    (void)lhal::v2::i2s::Channel::None;
    (void)lhal::v2::i2s::Channel::Tx;
    (void)lhal::v2::i2s::Channel::Rx;
    (void)lhal::v2::i2s::Channel::TxRx;
    (void)lhal::v2::i2s::hasChannel(lhal::v2::i2s::Channel::TxRx, lhal::v2::i2s::Channel::Rx);

    lhal::v2::i2s::TxAccessor tx;
    lhal::v2::i2s::RxAccessor rx;
    lhal::v2::i2s::Accessor accessor;
    lhal::v2::i2s::TxAccessor tx_acc_cfg{acc_cfg};
    lhal::v2::i2s::RxAccessor rx_acc_cfg{acc_cfg};
    lhal::v2::i2s::Accessor accessor_cfg{acc_cfg};
    (void)tx;
    (void)rx;
    (void)accessor;
    (void)tx_acc_cfg;
    (void)rx_acc_cfg;
    (void)accessor_cfg;

    lhal::v2::i2s::IBus* bus = nullptr;
    uint8_t buf[8]        = {};
    lhal::v2::data::MemorySource src{buf, sizeof(buf)};
    lhal::v2::data::MemorySink dst{buf, sizeof(buf)};
    if (false) {
        (void)tx.bind(*bus);
        (void)tx.getConfig();
        (void)tx.getBus();
        (void)tx.setConfig(acc_cfg);
        (void)tx.beginAccess();
        (void)tx.endAccess();
        (void)tx.inAccess();
        (void)tx.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)tx.write(src, sizeof(buf));
        (void)tx.write(buf, sizeof(buf));
        (void)tx.writableBytes();

        (void)rx.bind(*bus);
        (void)rx.getConfig();
        (void)rx.getBus();
        (void)rx.setConfig(acc_cfg);
        (void)rx.beginAccess();
        (void)rx.endAccess();
        (void)rx.inAccess();
        (void)rx.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)rx.read(dst, sizeof(buf));
        (void)rx.read(buf, sizeof(buf));
        (void)rx.readableBytes();

        (void)accessor.bind(*bus);
        (void)accessor.getConfig();
        (void)accessor.getBus();
        (void)accessor.tx();
        (void)accessor.rx();
        (void)accessor.setConfig(acc_cfg);
        (void)accessor.beginAccess();
        (void)accessor.endAccess();
        (void)accessor.inAccess();
        (void)accessor.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)accessor.write(src, sizeof(buf));
        (void)accessor.write(buf, sizeof(buf));
        (void)accessor.writableBytes();
        (void)accessor.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)accessor.read(dst, sizeof(buf));
        (void)accessor.read(buf, sizeof(buf));
        (void)accessor.readableBytes();
    }
}

// ---------------------------------------------------------------------------
// PDM types
// ---------------------------------------------------------------------------
static void checkPDM()
{
    (void)sizeof(lhal::v2::pdm::IBus);
    (void)sizeof(lhal::v2::pdm::IBusConfig);
    (void)sizeof(lhal::v2::pdm::LogicalBusConfig);
    (void)sizeof(lhal::v2::pdm::AccessConfig);
    (void)sizeof(lhal::v2::pdm::RxAccessor);

    auto bus_cfg = lhal::v2::pdm::IBusConfig{}.setPinClk(0).setPinDin(34).setRxBufferSize(8192);
    (void)bus_cfg.pin_clk;
    (void)bus_cfg.pin_din;
    (void)bus_cfg.getBusKind();

    auto acc_cfg = lhal::v2::pdm::AccessConfig{}
                       .setSampleRateHz(16000)
                       .setReadTimeout(lhal::v2::bus::WaitFor::ms(100))
                       .setBitsPerSample(16)
                       .setChannels(1);
    (void)acc_cfg.getBusKind();

    lhal::v2::pdm::RxAccessor rx;
    lhal::v2::pdm::RxAccessor configured{acc_cfg};
    (void)rx;
    (void)configured;

    lhal::v2::pdm::IBus* bus = nullptr;
    uint8_t buf[8]        = {};
    lhal::v2::data::MemorySink dst{buf, sizeof(buf)};
    if (false) {
        (void)rx.bind(*bus);
        (void)rx.getConfig();
        (void)rx.getBus();
        (void)rx.setConfig(acc_cfg);
        (void)rx.beginAccess();
        (void)rx.endAccess();
        (void)rx.inAccess();
        (void)rx.getLastTransferStatus();
        (void)rx.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)rx.read(dst, sizeof(buf));
        (void)rx.read(buf, sizeof(buf));
        (void)rx.readableBytes();
    }
}

// ---------------------------------------------------------------------------
// GPIO types
// ---------------------------------------------------------------------------
static void checkGPIO()
{
    (void)sizeof(lhal::v2::gpio::IGPIO);
    (void)sizeof(lhal::v2::gpio::IPort);
    (void)sizeof(lhal::v2::gpio::GPIOGroup);
    (void)sizeof(lhal::v2::gpio::GPIOGroup::PortAccess);
    (void)sizeof(lhal::v2::gpio::Pin);

    lhal::v2::gpio::Pin pin;
    (void)pin.isValid();
    (void)pin.getPort();

    lhal::v2::types::gpio_number_t gpio_num = lhal::v2::types::makeGpioNumber(1, 2);
    (void)lhal::v2::types::extractSlot(gpio_num);
    (void)lhal::v2::types::extractLocalPin(gpio_num);
    (void)lhal::v2::types::GpioMode::Input;
    (void)lhal::v2::types::GpioMode::Output;
    (void)lhal::v2::types::GpioMode::OutputOpenDrain;
    (void)lhal::v2::types::GpioMode::InputPullup;
    (void)lhal::v2::types::GpioMode::InputPulldown;
    (void)lhal::v2::types::GpioMode::OutputOpenDrainPullup;
    (void)lhal::v2::types::gpio_mode_bits::output;
    (void)lhal::v2::types::gpio_mode_bits::open_drain;
    (void)lhal::v2::types::gpio_mode_bits::pull_up;
    (void)lhal::v2::types::gpio_mode_bits::pull_down;

    lhal::v2::gpio::GPIOGroup group;
    lhal::v2::gpio::IGPIO* gpio = nullptr;
    lhal::v2::gpio::IPort* port = nullptr;
    lhal::v2::gpio::IGPIO::PinLocation location{};
    lhal::v2::types::gpio_local_pin_t local_pin{};
    lhal::v2::gpio::GPIOGroup::PortAccess access{port, 0};
    (void)location;
    (void)local_pin;
    (void)access.port;
    (void)access.deny_mask;

    if (false) {
        (void)group.addGPIO(gpio, 1);
        (void)group.removeGPIO(1);
        (void)group.hasExpander();
        (void)group.getGPIO(0);
        (void)group.hasGPIO(0);
        (void)group.setDenyMask(0, 0, 0);
        (void)group.getPort(0, 0);
        (void)group.isValid(gpio_num);
        (void)group.tryGetPin(gpio_num);
        (void)group.getPin(gpio_num);

        (void)gpio->portForPin(0);
        (void)gpio->getPort(0);
        (void)gpio->locatePin(0);
        (void)gpio->tryLocatePin(0, &location);
        (void)gpio->localPinForLocation(0, 0, &local_pin);
        (void)gpio->getPinCount();
        (void)gpio->getPortCount();
        (void)gpio->isValid(0);
        (void)gpio->getPin(0);

        port->write(0, true);
        port->writeHigh(0);
        port->writeLow(0);
        (void)port->read(0);
        (void)port->setMode(0, lhal::v2::types::gpio_mode_t::Output);
        (void)port->getPin(0);
        (void)port->readPort();
        port->writePort(0x01, 0x02);

        pin.write(true);
        pin.writeHigh();
        pin.writeLow();
        (void)pin.read();
        (void)pin.setMode(lhal::v2::types::gpio_mode_t::Input);
        (void)pin.getLocalPin();
    }
}

// ---------------------------------------------------------------------------
// Data / memory types
// ---------------------------------------------------------------------------
static void checkData()
{
    (void)sizeof(lhal::v2::data::Source);
    (void)sizeof(lhal::v2::data::Sink);
    (void)sizeof(lhal::v2::data::MemorySource);
    (void)sizeof(lhal::v2::data::MemorySink);
    (void)sizeof(lhal::v2::data::LimitedSource);
    (void)sizeof(lhal::v2::data::LimitedSink);
    (void)sizeof(lhal::v2::data::RingFIFO);
    (void)sizeof(lhal::v2::data::ConstDataSpan);
    (void)sizeof(lhal::v2::data::DataSpan);
    (void)sizeof(lhal::v2::data::StreamReader);
    (void)sizeof(lhal::v2::data::StreamWriter);
    (void)sizeof(lhal::v2::data::StreamSource);
    (void)sizeof(lhal::v2::data::StreamSink);
    (void)sizeof(lhal::v2::data::MuxFrameEncoder);
    (void)sizeof(lhal::v2::data::MuxFrameDecoder);

    uint8_t buf[16] = {};
    lhal::v2::data::ConstDataSpan const_span{buf, sizeof(buf)};
    lhal::v2::data::DataSpan span{buf, sizeof(buf)};
    (void)const_span.empty();
    (void)const_span.begin();
    (void)const_span.end();
    (void)const_span.first(4);
    (void)const_span.subspan(1, 4);
    (void)span.empty();
    (void)span.begin();
    (void)span.end();
    (void)span.first(4);
    (void)span.subspan(1, 4);

    lhal::v2::data::MemorySource mem_src{const_span};
    lhal::v2::data::MemorySource mem_src_raw{buf, sizeof(buf)};
    lhal::v2::data::MemorySink mem_sink{span};
    lhal::v2::data::MemorySink mem_sink_raw{buf, sizeof(buf)};
    lhal::v2::data::LimitedSource limited_src{mem_src, 4};
    lhal::v2::data::LimitedSource null_limited_src{static_cast<lhal::v2::data::Source*>(nullptr), 0};
    lhal::v2::data::LimitedSink limited_sink{mem_sink, 4};
    lhal::v2::data::LimitedSink null_limited_sink{static_cast<lhal::v2::data::Sink*>(nullptr), 0};
    lhal::v2::data::RingFIFO ring{buf, sizeof(buf)};
    lhal::v2::data::StreamSource stream_src{static_cast<lhal::v2::data::StreamReader*>(nullptr), span};
    lhal::v2::data::StreamSink stream_sink{static_cast<lhal::v2::data::StreamWriter*>(nullptr), span};
    (void)mem_src_raw;
    (void)mem_sink_raw;
    (void)null_limited_src;
    (void)null_limited_sink;
    (void)stream_src;
    (void)stream_sink;

    (void)mem_src.peek(4);
    (void)mem_src.advance(1);
    (void)mem_src.eof();
    (void)mem_src.closed();
    (void)mem_sink.reserve(4);
    (void)mem_sink.commit(1);
    (void)mem_sink.closed();
    (void)mem_sink.written();
    (void)mem_sink.capacity();
    (void)mem_sink.remaining();
    (void)limited_src.peek(4);
    (void)limited_src.advance(1);
    (void)limited_src.eof();
    (void)limited_src.closed();
    (void)limited_src.remaining();
    (void)limited_sink.reserve(4);
    (void)limited_sink.commit(1);
    (void)limited_sink.closed();
    (void)limited_sink.remaining();
    (void)ring.buffered();
    (void)ring.free();
    (void)ring.capacity();
    ring.reset();
    ring.setBuf(buf, sizeof(buf));
    (void)ring.source();
    (void)ring.sink();

    lhal::v2::data::MuxFrameEncoder mux_encoder{lhal::v2::memory::defaultAllocator()};
    lhal::v2::data::MuxFrameDecoder mux_decoder{lhal::v2::memory::defaultAllocator()};
    lhal::v2::data::MuxFrameEncoder default_mux_encoder;
    lhal::v2::data::MuxFrameDecoder default_mux_decoder;
    lhal::v2::data::BlockSource default_blocks;
    lhal::v2::data::BlockSource custom_blocks{lhal::v2::memory::defaultAllocator()};
    (void)default_mux_encoder.allocator();
    (void)default_mux_decoder.allocator();
    (void)default_blocks.blockCount();
    (void)custom_blocks.blockCount();
    (void)mux_encoder.attach(1, mem_src);
    (void)mux_encoder.stream(1);
    (void)mux_encoder.pump();
    lhal::v2::result_t<void> mux_frame = mux_encoder.writeFrame(lhal::v2::frame::Kind::Ping, 0);
    lhal::v2::result_t<void> mux_prefixed =
        mux_encoder.writeFrameWithOptionalPrefix(lhal::v2::frame::Kind::Event, 0, {}, lhal::v2::frame::Kind::Response, 0, {});
    lhal::v2::result_t<void> mux_delimiter = mux_encoder.writeDelimiter();
    (void)mux_frame;
    (void)mux_prefixed;
    (void)mux_delimiter;
    (void)mux_encoder.output();
    mux_encoder.detach(1);
    mux_encoder.releaseAll();
    mux_decoder.setFrameHandler(nullptr, nullptr);
    (void)mux_decoder.createStream(1, buf, sizeof(buf));
    (void)mux_decoder.source(1);
    (void)mux_decoder.setSink(2, mem_sink);
    mux_decoder.clearSink(2);
    (void)mux_decoder.pump(mem_src);
    mux_decoder.destroyStream(1);
    mux_decoder.releaseAll();
    (void)lhal::v2::data::MuxFrameEncoder::kMaxStreams;
    (void)lhal::v2::data::MuxFrameDecoder::kMaxStreams;
}

// ---------------------------------------------------------------------------
// Bytecode types
// ---------------------------------------------------------------------------
static void checkBytecode()
{
    (void)sizeof(lhal::v2::bytecode::BytecodeEncoder);
    (void)sizeof(lhal::v2::bytecode::BytecodeRunner);
    (void)sizeof(lhal::v2::bytecode::LenVar);
    (void)sizeof(lhal::v2::bytecode::detail::RunnerBusOps);
    (void)sizeof(lhal::v2::bytecode::detail::RunnerBusBinding);

    (void)lhal::v2::bytecode::OpCode::DelayMs;
    (void)lhal::v2::bytecode::OpCode::BusConfigure;
    (void)lhal::v2::bytecode::OpCode::BusTransfer;
    (void)lhal::v2::bytecode::OpCode::GpioSetMode;
    (void)lhal::v2::bytecode::OpCode::GpioWriteHigh;
    (void)lhal::v2::bytecode::OpCode::GpioWriteLow;
    (void)lhal::v2::bytecode::OpCode::GpioRead;
    (void)lhal::v2::bytecode::OpCode::GpioSubscribe;
    (void)lhal::v2::bytecode::OpCode::GpioUnsubscribe;
    (void)lhal::v2::bytecode::OpCode::GpioAllowlist;
    (void)lhal::v2::bytecode::OpCode::GpioPortRead;
    (void)lhal::v2::bytecode::OpCode::GpioPortWrite;
    (void)lhal::v2::bytecode::OpCode::BusCreate;
    (void)lhal::v2::bytecode::OpCode::BusRelease;
    (void)lhal::v2::bytecode::OpCode::BusAccessBegin;
    (void)lhal::v2::bytecode::OpCode::BusAccessEnd;

    (void)lhal::v2::bytecode::kCriticalOpcodeBit;
    (void)lhal::v2::bytecode::kDiscardStoreId;
    (void)lhal::v2::bytecode::kMaxStoreSlots;
    (void)lhal::v2::bytecode::kMaxBusBindings;
    (void)lhal::v2::bytecode::kI2CConfigSize;
    (void)lhal::v2::bytecode::kSPIConfigSize;
    (void)lhal::v2::bytecode::kUARTConfigSize;
    (void)lhal::v2::bytecode::kI2SConfigSize;
    (void)lhal::v2::bytecode::kPDMConfigSize;
    (void)lhal::v2::bytecode::kI2CConfigStallOffset;
    (void)lhal::v2::bytecode::kUARTConfigFirstByteTimeoutOffset;
    (void)lhal::v2::bytecode::kUARTConfigInterByteTimeoutOffset;
    (void)lhal::v2::bytecode::kUARTConfigWriteTimeoutOffset;
    (void)lhal::v2::bytecode::kI2SConfigWriteTimeoutOffset;
    (void)lhal::v2::bytecode::kI2SConfigReadTimeoutOffset;
    (void)lhal::v2::bytecode::kPDMConfigReadTimeoutOffset;

    uint8_t buf[256] = {};
    lhal::v2::data::MemorySink sink{buf, sizeof(buf)};
    lhal::v2::bytecode::BytecodeEncoder enc{sink};
    lhal::v2::bytecode::BytecodeRunner runner;
    lhal::v2::bytecode::LenVar len = lhal::v2::bytecode::decodeLenVar(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
    (void)len.value;
    (void)len.consumed;
    (void)len.valid;

    lhal::v2::i2c::MasterAccessConfig i2c_cfg{};
    lhal::v2::spi::MasterAccessConfig spi_cfg{};
    lhal::v2::uart::AccessConfig uart_cfg{};
    lhal::v2::i2s::AccessConfig i2s_cfg{};
    lhal::v2::pdm::AccessConfig pdm_cfg{};
    lhal::v2::i2c::TransferDesc i2c_desc;
    lhal::v2::spi::TransferDesc spi_desc;
    lhal::v2::types::gpio_number_t pins[2] = {1, 2};
    if (false) {
        (void)enc.delayMs(1);
        (void)enc.configure(0, i2c_cfg);
        (void)enc.configure(0, spi_cfg);
        (void)enc.configure(0, uart_cfg);
        (void)enc.i2sConfig(0, i2s_cfg);
        (void)enc.pdmConfig(0, pdm_cfg);
        (void)enc.transfer(0, i2c_desc, lhal::v2::data::ConstDataSpan{buf, 1}, 1);
        (void)enc.transfer(0, spi_desc, lhal::v2::data::ConstDataSpan{buf, 1}, 1);
        (void)enc.uartTransfer(0, lhal::v2::data::ConstDataSpan{buf, 1}, 1);
        (void)enc.gpioSetMode(lhal::v2::types::gpio_mode_t::Output, pins, 2);
        (void)enc.gpioWriteHigh(pins, 2);
        (void)enc.gpioWriteLow(pins, 2);
        (void)enc.gpioRead(0, pins, 2);
        (void)enc.gpioPortRead(0, 0, 0);
        (void)enc.gpioPortWrite(0, 0, 1, 2);
        (void)enc.gpioSubscribe(pins, 2);
        (void)enc.gpioUnsubscribe(pins, 2);
        (void)enc.busCreate(lhal::v2::types::bus_kind_t::I2C, 0, 0, lhal::v2::data::ConstDataSpan{buf, 2});
        (void)enc.busRelease(lhal::v2::types::bus_kind_t::I2C, 0);
        (void)enc.busAccessBegin(lhal::v2::types::bus_kind_t::SPI, 0);
        (void)enc.busAccessEnd(lhal::v2::types::bus_kind_t::SPI, 0);
        (void)enc.end();

        (void)runner.run(lhal::v2::data::ConstDataSpan{buf, 0});
        (void)runner.storedData(0);
        (void)runner.storedCount();
        (void)runner.storedIdAt(0);
        runner.clearStored();
        (void)runner.lastOffset();
        (void)runner.unknownSkipped();

        lhal::v2::remote::ResponseEncoder response_encoder;
        (void)response_encoder.addStore(0, lhal::v2::data::ConstDataSpan{buf, 1});
        (void)response_encoder.encode(sink, lhal::v2::error::error_t::OK, 0);
        lhal::v2::remote::ResponseDecoder response_decoder;
        (void)response_decoder.decode(lhal::v2::data::ConstDataSpan{buf, 0});
        (void)response_decoder.storedData(0);
    }
}

// ---------------------------------------------------------------------------
// Frame types
// ---------------------------------------------------------------------------
static void checkFrame()
{
    (void)sizeof(lhal::v2::frame::View);
    (void)sizeof(lhal::v2::frame::DecodeResult);
    (void)sizeof(lhal::v2::frame::FrameReader);
    (void)sizeof(lhal::v2::frame::FrameWriter);

    (void)lhal::v2::frame::Kind::Padding;
    (void)lhal::v2::frame::Kind::Data;
    (void)lhal::v2::frame::Kind::Credit;
    (void)lhal::v2::frame::Kind::Checkpoint;
    (void)lhal::v2::frame::Kind::Control;
    (void)lhal::v2::frame::Kind::Request;
    (void)lhal::v2::frame::Kind::Response;
    (void)lhal::v2::frame::Kind::HelloReq;
    (void)lhal::v2::frame::Kind::HelloResp;
    (void)lhal::v2::frame::Kind::Ping;
    (void)lhal::v2::frame::Kind::Pong;
    (void)lhal::v2::frame::Kind::Event;
    (void)lhal::v2::frame::Kind::Delimiter;
    (void)lhal::v2::frame::DecodeStatus::Ok;
    (void)lhal::v2::frame::DecodeStatus::NeedMore;
    (void)lhal::v2::frame::DecodeStatus::Padding;
    (void)lhal::v2::frame::DecodeStatus::InvalidPrefix;
    (void)lhal::v2::frame::DecodeStatus::InvalidSize;
    (void)lhal::v2::frame::DecodeStatus::InvalidCheck;
    (void)lhal::v2::frame::kPrefixSize;
    (void)lhal::v2::frame::kCheckSize;
    (void)lhal::v2::frame::kHeaderSize;
    (void)lhal::v2::frame::kPayloadOffset;
    (void)lhal::v2::frame::kB3Offset;
    (void)lhal::v2::frame::kMaxPayload;
    (void)lhal::v2::frame::kMaxLen;
    (void)lhal::v2::frame::kMaxFrameSize;
    (void)lhal::v2::frame::kMaxDataPayload;
    (void)lhal::v2::frame::kMinCheckedLen;
    (void)lhal::v2::frame::isCheckedKind(lhal::v2::frame::Kind::Data);
    (void)lhal::v2::frame::isKnownKind(static_cast<uint8_t>(lhal::v2::frame::Kind::Data));
    (void)lhal::v2::frame::checkedFrameWireSize(1);

    uint8_t buf[300] = {};
    lhal::v2::data::DataSpan dst{buf, sizeof(buf)};
    lhal::v2::data::ConstDataSpan body{buf, 1};
    lhal::v2::frame::View view;
    lhal::v2::frame::DecodeResult decoded;
    decoded.status   = lhal::v2::frame::DecodeStatus::NeedMore;
    decoded.consumed = 0;
    (void)view.kind;
    (void)view.b3;
    (void)view.check;
    (void)view.payload;
    (void)view.has_check;
    (void)decoded;
    (void)lhal::v2::frame::isDelimiter(body);
    (void)lhal::v2::frame::crc8AtmUpdate(0, 0);
    (void)lhal::v2::frame::check8(2, static_cast<uint8_t>(lhal::v2::frame::Kind::Data));
    (void)lhal::v2::frame::decode(body, view);
    (void)lhal::v2::frame::encodeDelimiter(dst);
    (void)lhal::v2::frame::encodeChecked(dst, lhal::v2::frame::Kind::Data, 0, body);
    (void)lhal::v2::frame::encodeData(dst, 0, body);

    lhal::v2::data::MemorySource src{body};
    lhal::v2::data::MemorySink sink{dst};
    lhal::v2::frame::FrameReader reader{src};
    lhal::v2::frame::FrameWriter writer{sink};
    if (false) {
        (void)reader.next(view);
        (void)writer.writeDelimiter();
        (void)writer.writeChecked(lhal::v2::frame::Kind::Data, 0, body);
        (void)writer.writeData(0, body);
    }
}

// ---------------------------------------------------------------------------
// Remote types
// ---------------------------------------------------------------------------
static void checkRemote()
{
    (void)sizeof(lhal::v2::remote::Server);
    (void)sizeof(lhal::v2::remote::Server::Config);
    (void)sizeof(lhal::v2::remote::RemoteSession);
    (void)sizeof(lhal::v2::remote::RemoteSession::Config);
    (void)sizeof(lhal::v2::remote::RemoteServerAdapter);
    (void)sizeof(lhal::v2::remote::DeviceConfig);
    (void)sizeof(lhal::v2::remote::Capabilities);
    (void)sizeof(lhal::v2::remote::Capabilities::BusEntry);
    (void)sizeof(lhal::v2::remote::RemoteWireService);

    (void)lhal::v2::remote::kProtocolVersion;
    (void)lhal::v2::remote::kMaxScriptSize;
    (void)lhal::v2::remote::kMaxTransferRx;
    (void)lhal::v2::remote::kDefaultStoreId;
    (void)lhal::v2::remote::kRemoteTimeoutMarginMs;
    (void)lhal::v2::remote::mapRemoteError(0);

    lhal::v2::remote::DeviceConfig dev_cfg;
    dev_cfg.baud_rate           = 3000000;
    dev_cfg.response_timeout_ms = 2000;
    dev_cfg.on_progress         = nullptr;
    dev_cfg.progress_ctx        = nullptr;
    (void)dev_cfg;

    lhal::v2::remote::Capabilities caps;
    caps.proto_ver           = lhal::v2::remote::kProtocolVersion;
    caps.has_gpio            = true;
    caps.supports_bus_create = true;
    caps.bus_count           = 0;
    caps.gpio_port_count     = 1;
    caps.gpio_pin_count      = 40;
    caps.buses[0].kind       = lhal::v2::types::bus_kind_t::I2C;
    caps.buses[0].bus_id     = 0;
    (void)caps;

    lhal::v2::remote::Server::Config server_cfg;
    server_cfg.max_delay_ms       = 10;
    server_cfg.max_bus_timeout_ms = 100;
    server_cfg.max_transfer_rx    = lhal::v2::remote::kMaxTransferRx;
    (void)server_cfg;

    lhal::v2::remote::RemoteSession::Config session_cfg;
    session_cfg.response_timeout_ms = 1000;
    (void)session_cfg;
}

// ---------------------------------------------------------------------------
// Memory allocator
// ---------------------------------------------------------------------------
static void checkMemory()
{
    (void)sizeof(lhal::v2::memory::usage_t);
    (void)sizeof(lhal::v2::memory::Allocator);
    (void)sizeof(lhal::v2::memory::TempBuffer);
    (void)lhal::v2::memory::usage_t::Temp;
    (void)lhal::v2::memory::usage_t::Persistent;
    (void)lhal::v2::memory::usage_t::PersistentSlow;

    lhal::v2::memory::Allocator allocator;
    lhal::v2::memory::FallbackOps fallback_ops;
    lhal::v2::memory::FallbackOps fallback_pair{nullptr, nullptr};
    lhal::v2::memory::FallbackOps fallback_triple{nullptr, nullptr, nullptr};
    lhal::v2::memory::Allocator custom_allocator{fallback_ops};
    (void)fallback_ops.valid();
    (void)fallback_pair.valid();
    (void)fallback_triple.valid();
    (void)custom_allocator.usedBlocks();
    (void)allocator.usedBlocks();
    (void)allocator.largestFreeRun();
    (void)lhal::v2::memory::Allocator::tempBlockSize();
    (void)lhal::v2::memory::Allocator::tempBlockCount();
    (void)lhal::v2::memory::Allocator::tempPoolSize();

    lhal::v2::memory::TempBuffer empty;
    (void)empty.data();
    (void)empty.size();
    (void)static_cast<bool>(empty);
    (void)empty.release();
    empty.reset();

    if (false) {
        void* ptr = allocator.allocate(16, lhal::v2::memory::usage_t::Temp);
        (void)allocator.reallocate(ptr, 16, 32, lhal::v2::memory::usage_t::Persistent);
        allocator.deallocate(ptr);
        lhal::v2::memory::TempBuffer temp{allocator, 16};
        (void)temp.reallocate(32);
        temp.reset();
        (void)temp.release();

        (void)lhal::v2::memory::defaultAllocator();
        (void)lhal::v2::memory::alloc_temp(16);
        (void)lhal::v2::memory::alloc(16);
        (void)lhal::v2::memory::alloc_psram(16);
        lhal::v2::memory::free(nullptr);
    }
}

// ---------------------------------------------------------------------------
// Service types
// ---------------------------------------------------------------------------
static void checkService()
{
    (void)sizeof(lhal::v2::service::ServiceResult);
    (void)sizeof(lhal::v2::service::ServicePoll);
    (void)sizeof(lhal::v2::service::ServiceContext);
    (void)sizeof(lhal::v2::service::IService);
    (void)sizeof(lhal::v2::service::ServiceRunner);
    (void)sizeof(lhal::v2::service::tick_nsec_t);
    (void)sizeof(lhal::v2::service::fast_tick_t);

    (void)lhal::v2::service::ServiceResult::Idle;
    (void)lhal::v2::service::ServiceResult::Progress;
    (void)lhal::v2::service::ServiceResult::Done;
    (void)lhal::v2::service::ServiceResult::Error;
    (void)lhal::v2::service::kMaxComparableDelayTicks;
    (void)lhal::v2::service::elapsedTicks(10, 5);
    (void)lhal::v2::service::hasReached(10, 5);
    (void)lhal::v2::service::fastTickToNsec(10, 1000000);
    (void)lhal::v2::service::nsecToFastTickCeil(1000, 1000000);
    (void)lhal::v2::service::fastTickFrequencyHz();
    (void)lhal::v2::service::defaultNowTick();
#if !LHAL_V2_TARGET_IS_PC
    (void)lhal::v2::service::fastTick();
#endif

    lhal::v2::service::ServiceContext ctx{1, 2};
    (void)ctx.elapsed;
    (void)ctx.local_tick;
    (void)lhal::v2::service::fastTickDomain();
    (void)lhal::v2::service::sharedNowUs();
    lhal::v2::service::ServicePoll idle;
    lhal::v2::service::ServicePoll progress{lhal::v2::service::ServiceResult::Progress};
    lhal::v2::service::ServicePoll due{lhal::v2::service::ServiceResult::Idle, 100};
    (void)idle.result;
    (void)idle.next_due_delta;
    (void)progress;
    (void)due;
    (void)(idle == lhal::v2::service::ServiceResult::Idle);
    (void)(idle != lhal::v2::service::ServiceResult::Done);

    lhal::v2::service::ServiceRunner runner;
    (void)runner.size();
    (void)runner.capacity();
    (void)runner.autoRunActive();
    if (false) {
        lhal::v2::runtime::Task task;
        (void)task.start(nullptr, nullptr);
        task.join();
        (void)task.joinable();

        (void)runner.runOnce(ctx);
        (void)runner.runOnce();
        (void)runner.startAutoRun();
        (void)runner.stopAutoRun();
        (void)runner.clear();
    }
}

// ---------------------------------------------------------------------------
// Slave bus types
// ---------------------------------------------------------------------------
static void checkSlaveTypes()
{
    (void)sizeof(lhal::v2::i2c::TxUnderrun);
    (void)sizeof(lhal::v2::i2c::SlaveBusConfig);
    (void)sizeof(lhal::v2::i2c::SlaveLineDriver);
    (void)sizeof(lhal::v2::i2c::ISlaveBus);
    (void)sizeof(lhal::v2::i2c::SlaveAccessConfig);
    (void)sizeof(lhal::v2::i2c::SlaveAccessor);
    (void)sizeof(lhal::v2::i2c::SlaveRegMapAccessor);
    (void)sizeof(lhal::v2::spi::SlaveBusConfig);
    (void)sizeof(lhal::v2::spi::SlaveAccessConfig);
    (void)sizeof(lhal::v2::spi::ISlaveBus);
    (void)sizeof(lhal::v2::spi::SpiSlaveAccessor);

    auto i2c_cfg = lhal::v2::i2c::SlaveBusConfig{}
                       .setPinScl(22)
                       .setPinSda(21)
                       .setAddress(0x42)
                       .setAddressIs10Bit(false)
                       .setTxUnderrun(lhal::v2::i2c::TxUnderrunPolicy::fill(0xFF));
    (void)i2c_cfg.getBusKind();
    (void)lhal::v2::i2c::TxUnderrunPolicy::stretchThenFill(lhal::v2::bus::WaitFor::ms(100), 0xFF);

    auto spi_cfg = lhal::v2::spi::SlaveBusConfig{}
                       .setPinClk(18)
                       .setPinMosi(23)
                       .setPinMiso(19)
                       .setPinCs(5)
                       .setSpiMode(lhal::v2::spi::Mode::Mode0)
                       .setBitOrder(lhal::v2::spi::BitOrder::MsbFirst)
                       .setController(-1)
                       .setTxFillByte(0);
    (void)spi_cfg.getBusKind();

    lhal::v2::i2c::ISlaveBus* i2c_bus = nullptr;
    lhal::v2::spi::ISlaveBus* spi_bus = nullptr;
    uint8_t buf[8]                 = {};
    if (false) {
        (void)i2c_bus->init(i2c_cfg);
        (void)i2c_bus->service();
        (void)i2c_bus->waitForActivity(nullptr, lhal::v2::bus::WaitFor::ms(1));

        lhal::v2::slave::StaticSlaveQueueStorage<8, 8, 2, 2> i2c_storage;
        lhal::v2::i2c::StaticI2cSegmentStorage<2> i2c_segments;
        lhal::v2::i2c::SlaveAccessConfig i2c_access_cfg;
        lhal::v2::i2c::SlaveAccessor i2c_queue_acc{*i2c_bus, i2c_storage.tx(), i2c_storage.rx(), i2c_segments.storage(),
                                                i2c_access_cfg};
        (void)i2c_queue_acc.getConfig();
        (void)i2c_queue_acc.getBus();
        (void)i2c_queue_acc.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)i2c_queue_acc.startListening();
        (void)i2c_queue_acc.isListening();
        (void)i2c_queue_acc.waitForActivity(lhal::v2::bus::WaitFor::ms(1));
        (void)i2c_queue_acc.dispatchEvents();
        (void)i2c_queue_acc.acknowledgeEvents(lhal::v2::slave::SlaveEvent::FrameCompleted);
        (void)i2c_queue_acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
        (void)i2c_queue_acc.read(lhal::v2::data::DataSpan{buf, sizeof(buf)});
        (void)i2c_queue_acc.clearRx();

        lhal::v2::i2c::SlaveRegMapAccessor reg_map{*i2c_bus, lhal::v2::data::DataSpan{buf, sizeof(buf)}};
        (void)reg_map.getRegister(0);
        reg_map.setRegister(0, 1);
        (void)reg_map.pointer();
        (void)reg_map.setOnRead(nullptr, nullptr);
        (void)reg_map.setOnWrite(nullptr, nullptr);
        (void)reg_map.startListening();
        (void)reg_map.isListening();
        (void)reg_map.stopListening(lhal::v2::bus::WaitFor::ms(0));
        reg_map.beginExchange();
        reg_map.ingest(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)reg_map.composeReply(lhal::v2::data::DataSpan{buf, sizeof(buf)}, 0);

        (void)spi_bus->init(spi_cfg);

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER
        lhal::v2::spi::Bus_espidf direct_bus;
        lhal::v2::spi::BusConfig direct_cfg;
        (void)direct_bus.init(direct_cfg);
        (void)direct_bus.close();
#endif

        lhal::v2::slave::StaticSlaveQueueStorage<8, 8, 2, 2> spi_storage;
        auto spi_access_cfg = lhal::v2::spi::SlaveAccessConfig{}.setTransactionBytes(sizeof(buf));
        lhal::v2::spi::SpiSlaveAccessor spi_acc{*spi_bus, spi_storage.tx(), spi_storage.rx(), spi_access_cfg};
        (void)spi_acc.getConfig();
        (void)spi_acc.getBus();
        (void)spi_acc.write(lhal::v2::data::ConstDataSpan{buf, sizeof(buf)});
        (void)spi_acc.startListening();
        (void)spi_acc.isListening();
        (void)spi_acc.dispatchEvents();
        (void)spi_acc.acknowledgeEvents(lhal::v2::slave::SlaveEvent::FrameCompleted);
        (void)spi_acc.stopListening(lhal::v2::bus::WaitFor::ms(0));
        (void)spi_acc.rxFrames().peekFrame();
        (void)spi_acc.clearRx();
    }
}

// ---------------------------------------------------------------------------
// Hal facade
// ---------------------------------------------------------------------------
static void checkHal()
{
    (void)sizeof(lhal::v2::Hal);
    (void)sizeof(lhal::v2::HalCore);

    lhal::v2::Hal hal;
    lhal::v2::ResourceDomain default_domain;
    lhal::v2::ResourceDomain fallback_domain{lhal::v2::memory::FallbackOps{}};
    lhal::v2::Hal domain_hal{default_domain};
    (void)fallback_domain.memory();
    (void)domain_hal.backend();
    (void)hal.Gpio;
    (void)hal.Services;
    (void)hal.Memory;
    (void)hal.I2C;
    (void)hal.SPI;
    (void)hal.UART;
    (void)hal.I2S;
    (void)hal.PDM;
    (void)hal.backend();
    (void)lhal::v2::remote::hasRemoteConnection(hal);
    (void)hal.resourceDomain().binding();
    (void)lhal::v2::DomainBinding::Unbound;
    (void)lhal::v2::DomainBinding::Local;
    (void)lhal::v2::DomainBinding::Remote;
    (void)lhal::v2::DomainBinding::Ending;
    (void)lhal::v2::getLovyan_Hal();
    (void)lhal::v2::Lovyan_Hal;

    lhal::v2::remote::DeviceConfig remote_cfg;
    if (false) {
        (void)hal.begin();
        (void)lhal::v2::remote::connect(hal, nullptr);
        (void)lhal::v2::remote::connect(hal, "local", remote_cfg);
        (void)hal.end();
        (void)lhal::v2::remote::pump(hal);
        (void)lhal::v2::remote::session(hal);
        (void)lhal::v2::remote::capabilities(hal);
    }
}

// ---------------------------------------------------------------------------
// Entry point (not intended to run — compile check only)
// ---------------------------------------------------------------------------
#if defined(ARDUINO)
void setup()
{
    checkErrorAndResult();
    checkBusBase();
    checkAllocationAndBusViews();
    checkHal();
    checkI2C();
    checkSPI();
    checkUART();
    checkI2S();
    checkPDM();
    checkGPIO();
    checkData();
    checkBytecode();
    checkFrame();
    checkRemote();
    checkMemory();
    checkService();
    checkSlaveTypes();
}
void loop()
{
}
#elif defined(ESP_PLATFORM)
extern "C" void app_main()
{
    checkErrorAndResult();
    checkBusBase();
    checkAllocationAndBusViews();
    checkHal();
    checkI2C();
    checkSPI();
    checkUART();
    checkI2S();
    checkPDM();
    checkGPIO();
    checkData();
    checkBytecode();
    checkFrame();
    checkRemote();
    checkMemory();
    checkService();
    checkSlaveTypes();
}
#else
int main()
{
    checkErrorAndResult();
    checkBusBase();
    checkAllocationAndBusViews();
    checkHal();
    checkI2C();
    checkSPI();
    checkUART();
    checkI2S();
    checkPDM();
    checkGPIO();
    checkData();
    checkBytecode();
    checkFrame();
    checkRemote();
    checkMemory();
    checkService();
    checkSlaveTypes();
    return 0;
}
#endif
