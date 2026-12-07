// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <LovyanHAL.hpp>
#include "support/gtest_watchdog.hpp"

#include <array>

namespace {
namespace v2 = lhal::v2;
using v2::bus::WaitFor;
using v2::bus::WaitForever;
using v2::bus::WireCodec;
using v2::error::error_t;

template <class Config, size_t N>
void checkWire(const Config& source, const uint8_t (&expected)[N], Config& decoded)
{
    using Codec = WireCodec<Config>;
    static_assert(N == Codec::kSize, "Wire format size changed");
    std::array<uint8_t, N + 1> bytes{};
    bytes.back() = 0xA5;
    if constexpr (std::is_base_of_v<v2::bus::IBusConfig, Config>) {
        const auto short_output = Codec::encode({bytes.data(), N - 1}, source);
        ASSERT_FALSE(short_output.has_value());
        EXPECT_EQ(short_output.error(), error_t::BUFFER_OVERFLOW);
        const auto encoded = Codec::encode({bytes.data(), N}, source);
        ASSERT_TRUE(encoded.has_value()) << v2::error::toString(encoded.error());
        EXPECT_EQ(*encoded, N);
    } else {
        decoded.lock_wait = WaitFor::ms(7);
        Codec::encode(bytes.data(), source);
    }
    for (size_t i = 0; i < N; ++i) {
        EXPECT_EQ(bytes[i], expected[i]) << "byte " << i;
    }
    EXPECT_EQ(bytes.back(), 0xA5);

    constexpr auto short_error =
        std::is_base_of_v<v2::bus::IBusConfig, Config> ? error_t::INVALID_ARGUMENT : error_t::PROTOCOL_ERROR;
    for (size_t length = 0; length < N; ++length) {
        const auto short_input = Codec::decode({bytes.data(), length}, decoded);
        ASSERT_FALSE(short_input.has_value()) << "input size " << length;
        EXPECT_EQ(short_input.error(), short_error);
    }
    const auto null_input = Codec::decode({nullptr, N}, decoded);
    ASSERT_FALSE(null_input.has_value());
    EXPECT_EQ(null_input.error(), short_error);
    const auto success = Codec::decode({bytes.data(), bytes.size()}, decoded);
    ASSERT_TRUE(success.has_value()) << v2::error::toString(success.error());
    if constexpr (std::is_base_of_v<v2::bus::IWaitAccessConfig, Config>) {
        EXPECT_EQ(decoded.lock_wait, WaitFor::ms(7));
    }
}

TEST(WireCodec, I2cAccess)
{
    v2::i2c::MasterAccessConfig cfg;
    cfg.freq                   = UINT32_MAX;
    cfg.stall_limit            = WaitFor::us(0x0807060504030201);
    cfg.address                = 0x03FE;
    cfg.address_is_10bit       = true;
    cfg.register_address_bytes = 2;
    cfg.use_restart            = false;
    const uint8_t expected[]   = {0xFF, 0xFF, 0xFF, 0xFF, 1, 2, 3, 4, 5, 6, 7, 8, 0xFE, 3, 5, 2};
    v2::i2c::MasterAccessConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.freq, cfg.freq);
    ASSERT_TRUE(decoded.stall_limit.has_value());
    EXPECT_EQ(decoded.stall_limit->microseconds(), cfg.stall_limit->microseconds());
    EXPECT_EQ(decoded.address, cfg.address);
    EXPECT_EQ(decoded.address_is_10bit, cfg.address_is_10bit);
    EXPECT_EQ(decoded.use_restart, cfg.use_restart);
    EXPECT_EQ(decoded.register_address_bytes, cfg.register_address_bytes);

    using Codec = WireCodec<v2::i2c::MasterAccessConfig>;
    uint8_t bytes[Codec::kSize]{};
    cfg.stall_limit = WaitFor::us(0);
    Codec::encode(bytes, cfg);
    auto r = Codec::decode({bytes, sizeof(bytes)}, decoded);
    ASSERT_TRUE(r.has_value()) << v2::error::toString(r.error());
    ASSERT_TRUE(decoded.stall_limit.has_value());
    EXPECT_EQ(decoded.stall_limit->microseconds(), 0u);
    cfg.stall_limit.reset();
    Codec::encode(bytes, cfg);
    r = Codec::decode({bytes, sizeof(bytes)}, decoded);
    ASSERT_TRUE(r.has_value()) << v2::error::toString(r.error());
    EXPECT_FALSE(decoded.stall_limit.has_value());

    bytes[14] |= 0x80;
    decoded.freq = 500;
    r            = Codec::decode({bytes, sizeof(bytes)}, decoded);
    ASSERT_FALSE(r.has_value());
    EXPECT_EQ(r.error(), error_t::PROTOCOL_ERROR);
    EXPECT_EQ(decoded.freq, 500u);
}

TEST(WireCodec, SpiAccess)
{
    v2::spi::MasterAccessConfig cfg;
    cfg.pin_cs             = 123;
    cfg.pin_dc             = 302;
    cfg.freq               = 0x01020304;
    cfg.data_path          = v2::spi::DataPath::HalfDuplex;
    cfg.dc_mode            = v2::spi::DcMode::Pin;
    cfg.line_widths        = {v2::spi::LaneWidth::Single, v2::spi::LaneWidth::Quad, v2::spi::LaneWidth::Octal};
    cfg.spi_mode           = v2::spi::Mode::Mode3;
    cfg.bit_order          = v2::spi::BitOrder::LsbFirst;
    cfg.command_bits       = 1;
    cfg.address_bits       = 32;
    cfg.read_dummy_cycles  = 255;
    cfg.write_dummy_cycles = 17;
    // dst[8] = cmd 0 | addr 2<<2 | data 3<<4 | dc 1<<6; dst[9] = mode 3 | LSB 0x04 | path 1<<3.
    const uint8_t expected[] = {123, 0, 46, 1, 4, 3, 2, 1, 120, 15, 1, 32, 255, 17};
    v2::spi::MasterAccessConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_cs, cfg.pin_cs);
    EXPECT_EQ(decoded.pin_dc, cfg.pin_dc);
    EXPECT_EQ(decoded.freq, cfg.freq);
    EXPECT_EQ(decoded.data_path, cfg.data_path);
    EXPECT_EQ(decoded.dc_mode, cfg.dc_mode);
    EXPECT_EQ(decoded.line_widths, cfg.line_widths);
    EXPECT_EQ(static_cast<int>(decoded.spi_mode), static_cast<int>(cfg.spi_mode));
    EXPECT_EQ(static_cast<int>(decoded.bit_order), static_cast<int>(cfg.bit_order));
    EXPECT_EQ(decoded.command_bits, cfg.command_bits);
    EXPECT_EQ(decoded.address_bits, cfg.address_bits);
    EXPECT_EQ(decoded.read_dummy_cycles, cfg.read_dummy_cycles);
    EXPECT_EQ(decoded.write_dummy_cycles, cfg.write_dummy_cycles);

    using Codec = WireCodec<v2::spi::MasterAccessConfig>;
    uint8_t bytes[Codec::kSize]{};
    cfg.pin_cs             = -1;
    cfg.pin_dc             = -1;
    cfg.write_dummy_cycles = 42;
    Codec::encode(bytes, cfg);
    Codec::decodePrefix({bytes, sizeof(bytes) - 1}, decoded);
    EXPECT_EQ(decoded.pin_cs, 123);
    EXPECT_EQ(decoded.pin_dc, 302);
    EXPECT_EQ(decoded.write_dummy_cycles, 17);
}

TEST(WireCodec, SpiPrefixEndingAfterTheShapeByteAppliesTheShape)
{
    using Config = v2::spi::MasterAccessConfig;
    using Codec  = WireCodec<Config>;
    const auto source =
        Config{}
            .setPinCs(17)
            .setPinDc(18)
            .setFreq(4000000)
            .setDcMode(v2::spi::DcMode::Pin)
            .setLineWidths(v2::spi::LaneWidth::Single, v2::spi::LaneWidth::Quad, v2::spi::LaneWidth::Octal)
            .setDataPath(v2::spi::DataPath::HalfDuplex)
            .setSpiMode(v2::spi::Mode::Mode3);
    uint8_t bytes[Codec::kSize]{};
    Codec::encode(bytes, source);

    // 2 B: pin_cs only; 4 B: pin_cs + pin_dc; 8 B: pin_cs + pin_dc + freq (shape untouched).
    Config decoded_2 = Config{}.setPinCs(5).setPinDc(6).setFreq(1000000);
    Codec::decodePrefix({bytes, 2}, decoded_2);
    EXPECT_EQ(decoded_2.pin_cs, 17);
    EXPECT_EQ(decoded_2.pin_dc, 6);
    EXPECT_EQ(decoded_2.freq, 1000000u);

    Config decoded_4 = Config{}.setPinCs(5).setPinDc(6).setFreq(1000000);
    Codec::decodePrefix({bytes, 4}, decoded_4);
    EXPECT_EQ(decoded_4.pin_cs, 17);
    EXPECT_EQ(decoded_4.pin_dc, 18);
    EXPECT_EQ(decoded_4.freq, 1000000u);

    Config decoded_8 = Config{}.setPinCs(5).setPinDc(6).setFreq(1000000);
    Codec::decodePrefix({bytes, 8}, decoded_8);
    EXPECT_EQ(decoded_8.pin_cs, 17);
    EXPECT_EQ(decoded_8.pin_dc, 18);
    EXPECT_EQ(decoded_8.freq, 4000000u);
    EXPECT_EQ(decoded_8.dc_mode, v2::spi::DcMode::None);

    // Bytes 0..8 (pins, freq, shape) are present; byte 9 (mode, bit order,
    // data path) is not, so those keep the candidate's values.
    Config decoded = Config{}.setPinCs(5).setPinDc(6);
    Codec::decodePrefix({bytes, 9}, decoded);
    EXPECT_EQ(decoded.pin_cs, 17);
    EXPECT_EQ(decoded.pin_dc, 18);
    EXPECT_EQ(decoded.freq, 4000000u);
    EXPECT_EQ(decoded.dc_mode, v2::spi::DcMode::Pin);
    EXPECT_EQ(decoded.line_widths, source.line_widths);
    EXPECT_EQ(decoded.data_path, v2::spi::DataPath::FullDuplex);
    EXPECT_EQ(decoded.spi_mode, v2::spi::Mode::Mode0);

    // An undefined D/C value (3) in the shape byte reaches the candidate and
    // the structural check rejects it.
    bytes[8] = static_cast<uint8_t>(3u << 6);
    Config undefined_dc;
    Codec::decodePrefix({bytes, 9}, undefined_dc);
    EXPECT_EQ(static_cast<uint8_t>(undefined_dc.dc_mode), 3u);
    EXPECT_FALSE(v2::spi::detail::validAccessConfig(undefined_dc));
}

TEST(WireCodec, SpiModeAndBitOrderKeepTheirWireValues)
{
    using Config                         = v2::spi::MasterAccessConfig;
    using Codec                          = WireCodec<Config>;
    constexpr v2::spi::Mode modes[]      = {v2::spi::Mode::Mode0, v2::spi::Mode::Mode1, v2::spi::Mode::Mode2,
                                            v2::spi::Mode::Mode3};
    constexpr v2::spi::BitOrder orders[] = {v2::spi::BitOrder::MsbFirst, v2::spi::BitOrder::LsbFirst};
    for (uint8_t order = 0; order < 2; ++order) {
        for (uint8_t mode = 0; mode < 4; ++mode) {
            const auto cfg = Config{}.setSpiMode(modes[mode]).setBitOrder(orders[order]);
            uint8_t bytes[Codec::kSize]{};
            Codec::encode(bytes, cfg);
            EXPECT_EQ(bytes[9], mode | (order << 2));
            Config decoded;
            auto result = Codec::decode({bytes, sizeof(bytes)}, decoded);
            ASSERT_TRUE(result.has_value()) << v2::error::toString(result.error());
            EXPECT_EQ(decoded.spi_mode, modes[mode]);
            EXPECT_EQ(decoded.bit_order, orders[order]);
        }
    }
}

TEST(WireCodec, UartAccess)
{
    v2::uart::AccessConfig cfg;
    cfg.baud_rate            = 0x01020304;
    cfg.first_byte_timeout   = WaitFor::ms(0);
    cfg.inter_byte_timeout   = WaitFor::ms(UINT32_MAX - 1);
    cfg.write_timeout        = WaitForever{};
    cfg.data_bits            = 7;
    cfg.stop_bits            = 2;
    cfg.parity               = v2::uart::Parity::Odd;
    cfg.invert               = true;
    const uint8_t expected[] = {4, 3, 2, 1, 0, 0, 0, 0, 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 7, 2, 2, 1};
    v2::uart::AccessConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.baud_rate, cfg.baud_rate);
    EXPECT_EQ(decoded.first_byte_timeout, cfg.first_byte_timeout);
    EXPECT_EQ(decoded.inter_byte_timeout, cfg.inter_byte_timeout);
    EXPECT_EQ(decoded.write_timeout, cfg.write_timeout);
    EXPECT_EQ(decoded.data_bits, cfg.data_bits);
    EXPECT_EQ(decoded.stop_bits, cfg.stop_bits);
    EXPECT_EQ(decoded.parity, cfg.parity);
    EXPECT_EQ(decoded.invert, cfg.invert);

    using Codec = WireCodec<v2::uart::AccessConfig>;
    EXPECT_FALSE(Codec::timeoutsExceed({expected, 11}, 0));
    EXPECT_TRUE(Codec::timeoutsExceed({expected, 12}, 0));
    EXPECT_FALSE(Codec::timeoutsExceed({expected, 15}, UINT32_MAX - 1));
    EXPECT_TRUE(Codec::timeoutsExceed({expected, 16}, UINT32_MAX - 1));
}

TEST(WireCodec, I2sAccess)
{
    v2::i2s::AccessConfig cfg;
    cfg.sample_rate_hz       = 48000;
    cfg.write_timeout        = WaitFor::ms(0x01234567);
    cfg.read_timeout         = WaitForever{};
    cfg.bits_per_sample      = 16;
    cfg.channels             = 1;
    const uint8_t expected[] = {0x80, 0xBB, 0, 0, 0x67, 0x45, 0x23, 1, 16, 1, 0xFF, 0xFF, 0xFF, 0xFF};
    v2::i2s::AccessConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.sample_rate_hz, cfg.sample_rate_hz);
    EXPECT_EQ(decoded.write_timeout, cfg.write_timeout);
    EXPECT_EQ(decoded.read_timeout, cfg.read_timeout);
    EXPECT_EQ(decoded.bits_per_sample, cfg.bits_per_sample);
    EXPECT_EQ(decoded.channels, cfg.channels);

    using Codec = WireCodec<v2::i2s::AccessConfig>;
    EXPECT_FALSE(Codec::timeoutsExceed({expected, 13}, 0x01234567));
    EXPECT_TRUE(Codec::timeoutsExceed({expected, 14}, 0x01234567));
    decoded.read_timeout = WaitFor::ms(12);
    Codec::decodePrefix({expected, 13}, decoded);
    EXPECT_EQ(decoded.read_timeout, WaitFor::ms(12));
}

TEST(WireCodec, PdmAccess)
{
    v2::pdm::AccessConfig cfg;
    cfg.sample_rate_hz       = 48000;
    cfg.read_timeout         = WaitFor::ms(UINT32_MAX - 1);
    const uint8_t expected[] = {0x80, 0xBB, 0, 0, 0xFE, 0xFF, 0xFF, 0xFF, 16, 1};
    v2::pdm::AccessConfig decoded;
    decoded.bits_per_sample = 0;
    decoded.channels        = 0;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.sample_rate_hz, cfg.sample_rate_hz);
    EXPECT_EQ(decoded.read_timeout, cfg.read_timeout);
    EXPECT_EQ(decoded.bits_per_sample, cfg.bits_per_sample);
    EXPECT_EQ(decoded.channels, cfg.channels);

    using Codec = WireCodec<v2::pdm::AccessConfig>;
    EXPECT_FALSE(Codec::timeoutsExceed({expected, 7}, 0));
    EXPECT_TRUE(Codec::timeoutsExceed({expected, 8}, 0));
}

TEST(WireCodec, I2cBusCreate)
{
    v2::i2c::IBusConfig cfg  = v2::i2c::IBusConfig{}.setPinScl(302).setPinSda(17);
    const uint8_t expected[] = {46, 1, 17, 0};
    v2::i2c::IBusConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_scl, cfg.pin_scl);
    EXPECT_EQ(decoded.pin_sda, cfg.pin_sda);
}

TEST(WireCodec, SpiBusCreate)
{
    v2::spi::IBusConfig cfg  = v2::spi::IBusConfig{}.setPinClk(302).setPinMosi(5);
    const uint8_t expected[] = {46, 1, 5, 0, 0xFF, 0xFF};
    v2::spi::IBusConfig decoded;
    decoded.pin_dc   = 88;
    decoded.pin_miso = 19;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_clk, cfg.pin_clk);
    EXPECT_EQ(decoded.pin_mosi, cfg.pin_mosi);
    EXPECT_EQ(decoded.pin_miso, cfg.pin_miso);
    EXPECT_EQ(decoded.pin_dc, 88);
}

TEST(WireCodec, UartBusCreate)
{
    v2::uart::IBusConfig cfg = v2::uart::IBusConfig{}.setPinTx(302).setPinRx(23);
    cfg.rx_buffer_size       = 255 * 256;
    const uint8_t expected[] = {46, 1, 23, 0, 0, 255, 0};
    v2::uart::IBusConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_tx, cfg.pin_tx);
    EXPECT_EQ(decoded.pin_rx, cfg.pin_rx);
    EXPECT_EQ(decoded.rx_buffer_size, cfg.rx_buffer_size);
    EXPECT_EQ(decoded.tx_buffer_size, cfg.tx_buffer_size);

    using Codec = WireCodec<v2::uart::IBusConfig>;
    uint8_t bytes[Codec::kSize]{};
    cfg.tx_buffer_size = 257;
    const auto encoded = Codec::encode({bytes, sizeof(bytes)}, cfg, 2);
    ASSERT_TRUE(encoded.has_value()) << v2::error::toString(encoded.error());
    EXPECT_EQ(bytes[4], 2);
    EXPECT_EQ(bytes[6], 2);
    uint8_t port = 0;
    const auto r = Codec::decode({bytes, sizeof(bytes)}, decoded, &port);
    ASSERT_TRUE(r.has_value()) << v2::error::toString(r.error());
    EXPECT_EQ(port, 2);
    EXPECT_EQ(decoded.tx_buffer_size, 512u);
}

TEST(WireCodec, I2sBusCreate)
{
    v2::i2s::IBusConfig cfg  = v2::i2s::IBusConfig{}.setPinBclk(302).setPinWs(23).setPinDin(57);
    cfg.role                 = v2::i2s::IBusConfig::Role::Slave;
    cfg.tx_buffer_size       = 0;
    cfg.rx_buffer_size       = 255 * 1024;
    const uint8_t expected[] = {46, 1, 23, 0, 0xFF, 0xFF, 57, 0, 1, 0, 255};
    v2::i2s::IBusConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_bclk, cfg.pin_bclk);
    EXPECT_EQ(decoded.pin_ws, cfg.pin_ws);
    EXPECT_EQ(decoded.pin_dout, cfg.pin_dout);
    EXPECT_EQ(decoded.pin_din, cfg.pin_din);
    EXPECT_EQ(decoded.role, cfg.role);
    EXPECT_EQ(decoded.tx_buffer_size, cfg.tx_buffer_size);
    EXPECT_EQ(decoded.rx_buffer_size, cfg.rx_buffer_size);
}

TEST(WireCodec, PdmBusCreate)
{
    v2::pdm::IBusConfig cfg  = v2::pdm::IBusConfig{}.setPinClk(302).setPinDin(23);
    cfg.rx_buffer_size       = 1024;
    const uint8_t expected[] = {46, 1, 23, 0, 1};
    v2::pdm::IBusConfig decoded;
    checkWire(cfg, expected, decoded);
    EXPECT_EQ(decoded.pin_clk, cfg.pin_clk);
    EXPECT_EQ(decoded.pin_din, cfg.pin_din);
    EXPECT_EQ(decoded.rx_buffer_size, cfg.rx_buffer_size);
}
}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    return RUN_ALL_TESTS();
}
