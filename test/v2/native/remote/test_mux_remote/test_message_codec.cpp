// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <lhal/v2/hal/remote/remote.hpp>
#include <lhal/v2/hal/remote/runner_access.hpp>
#include <algorithm>
#include <array>
#include <initializer_list>

namespace {
using namespace lhal::v2;
using Error = error::error_t;

TEST(BytecodeGpioAllowlist, DecodesLittleEndianPinNumbersBeforeInvokingHook)
{
    bytecode::BytecodeRunner runner;
    std::array<types::gpio_number_t, 124> pins{};
    remote::detail::RunnerAccess::setGpioAllowlistHandler(
        runner,
        [](void* ctx, const types::gpio_number_t* values, size_t count) -> result_t<void> {
            auto& seen = *static_cast<decltype(pins)*>(ctx);
            if (count != seen.size()) return lhal::v2::make_unexpected(Error::INVALID_ARGUMENT);
            std::copy_n(values, count, seen.begin());
            return {};
        },
        &pins);
    std::array<uint8_t, 251> script{};
    script[0] = 249;
    script[1] = 0x4a;
    for (size_t i = 0; i < pins.size(); ++i) {
        script[2 + 2 * i] = static_cast<uint8_t>(i);
        script[3 + 2 * i] = 3;
    }
    ASSERT_TRUE(runner.run({script.data(), script.size()}).has_value());
    EXPECT_EQ(pins.front(), 0x0300);
    EXPECT_EQ(pins.back(), 0x037b);
    const uint8_t odd[]{2, 0x4a, 0x12, 0};
    EXPECT_EQ(runner.run({odd, sizeof(odd)}).error(), Error::PROTOCOL_ERROR);
}

TEST(RemoteMessageCodec, ErrorResponseCarriesBothAxesAndBorrowsStoreBytes)
{
    uint8_t frame_bytes[40]{};
    uint8_t data_bytes[] = {0xa5, 0x5a};
    data::MemorySink sink{frame_bytes, sizeof(frame_bytes)};
    remote::ResponseEncoder encoder;
    ASSERT_TRUE(encoder.addStore(42, {data_bytes, sizeof(data_bytes)}).has_value());
    auto outcome = bus::TransferResult<void>::failure(Error::I2C_NO_ACK, bus::EndState::Unknown,
                                                      bus::TransferStage::End, Error::IO_ERROR);
    ASSERT_TRUE(encoder.encode(sink, Error::I2C_NO_ACK, 0x1234, &outcome).has_value());
    const uint8_t expected[] = {static_cast<uint8_t>(Error::I2C_NO_ACK),
                                1,
                                0xfd,
                                0x34,
                                0x12,
                                static_cast<uint8_t>(Error::I2C_NO_ACK),
                                static_cast<uint8_t>(bus::EndState::Unknown),
                                static_cast<uint8_t>(Error::IO_ERROR),
                                static_cast<uint8_t>(bus::TransferStage::End),
                                1,
                                42,
                                2,
                                0xa5,
                                0x5a};
    ASSERT_EQ(sink.written(), sizeof(expected));
    EXPECT_EQ(0, std::memcmp(frame_bytes, expected, sizeof(expected)));
    remote::ResponseDecoder decoder;
    ASSERT_TRUE(decoder.decode({frame_bytes, sink.written()}).has_value());
    EXPECT_EQ(decoder.reportedStatus(), Error::I2C_NO_ACK);
    EXPECT_EQ(decoder.reportedOffset(), 0x1234u);
    EXPECT_TRUE(decoder.outcomeReported());
    EXPECT_EQ(decoder.reportedOutcome().stage(), bus::TransferStage::End);
    EXPECT_EQ(decoder.reportedOutcome().endingError(), Error::IO_ERROR);
    EXPECT_EQ(decoder.storedData(42).data, frame_bytes + sizeof(expected) - 2);
    EXPECT_EQ(decoder.storedData(42).size, 2u);
    EXPECT_EQ(decoder.storedData(1).data, nullptr);
    for (size_t n = 0; n < sizeof(expected); ++n) {
        auto r = decoder.decode({expected, n});
        ASSERT_FALSE(r.has_value()) << n;
        EXPECT_EQ(r.error(), Error::PROTOCOL_ERROR);
        EXPECT_FALSE(decoder.statusReported());
        EXPECT_FALSE(decoder.outcomeReported());
        EXPECT_EQ(decoder.reportedOutcome().ending(), bus::EndState::NotRun);
        EXPECT_EQ(decoder.storedData(42).data, nullptr);
    }
}

TEST(RemoteMessageCodec, RejectsMalformedResponseFields)
{
    auto reject = [](std::initializer_list<uint8_t> wire) {
        remote::ResponseDecoder decoder;
        auto result = decoder.decode({wire.begin(), wire.size()});
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), Error::PROTOCOL_ERROR);
    };
    reject({0, 2, 0});           // Reserved flag.
    reject({0xff, 0, 0xff, 0});  // Reserved LenVar marker.
    reject({0, 1, 0x80, 0, 0, 0, 0});
    reject({0, 1, 0, 4, 0, 0, 0});
    reject({0, 1, 0, 2, 0x80, 0, 0});
    reject({0, 1, 0, 0, 0, 0xff, 0});
    reject({0, 0, 9});
    reject({0, 0, 1, 4, 0xfe, 0xff, 0xff, 0xff, 0xff});
    reject({0, 0, 2, 4, 0, 4, 0});
    reject({0, 0, 0, 0});
}

TEST(RemoteMessageCodec, UnknownResponseStatusMapsToRemoteFault)
{
    for (const uint8_t status : {uint8_t{0x80}, uint8_t{0x7f}}) {
        const uint8_t wire[] = {status, 0, 0, 0};
        remote::ResponseDecoder decoder;
        auto decoded = decoder.decode({wire, sizeof(wire)});
        ASSERT_TRUE(decoded.has_value()) << "err=" << error::toString(decoded.error());
        EXPECT_EQ(decoder.reportedStatus(), Error::REMOTE_FAULT);
        EXPECT_EQ(decoder.reportedOffset(), 0u);
    }
}

TEST(RemoteMessageCodec, EightSlotsAndMaximumFrameAreAccepted)
{
    uint8_t frame_bytes[frame::kMaxPayload]{};
    remote::ResponseEncoder slots;
    for (uint8_t i = 0; i < 8; ++i) ASSERT_TRUE(slots.addStore(i, {}).has_value());
    EXPECT_EQ(slots.addStore(8, {}).error(), Error::BUFFER_OVERFLOW);
    data::MemorySink sink{frame_bytes, sizeof(frame_bytes)};
    ASSERT_TRUE(slots.encode(sink, Error::OK, 0).has_value());
    remote::ResponseDecoder decoded;
    ASSERT_TRUE(decoded.decode({frame_bytes, sink.written()}).has_value());
    EXPECT_FALSE(decoded.outcomeReported());
    EXPECT_NE(decoded.storedData(7).data, nullptr);

    remote::ResponseEncoder full;
    uint8_t bytes[remote::kMaxTransferRx]{};
    ASSERT_TRUE(full.addStore(9, {bytes, sizeof(bytes)}).has_value());
    auto end = bus::TransferResult<void>::failure(Error::I2C_NO_ACK, bus::EndState::Released);
    data::MemorySink too_small{frame_bytes, sizeof(frame_bytes) - 1};
    EXPECT_EQ(full.encode(too_small, Error::I2C_NO_ACK, 250, &end).error(), Error::BUFFER_OVERFLOW);
    EXPECT_EQ(too_small.written(), 0u);
    data::MemorySink exact{frame_bytes, sizeof(frame_bytes)};
    ASSERT_TRUE(full.encode(exact, Error::I2C_NO_ACK, 250, &end).has_value());
    EXPECT_EQ(exact.written(), sizeof(frame_bytes));
    ASSERT_TRUE(decoded.decode({frame_bytes, sizeof(frame_bytes)}).has_value());
    EXPECT_EQ(decoded.storedData(9).size, sizeof(bytes));
    EXPECT_EQ(full.encode(exact, Error::OK, 0).error(), Error::CLOSED);
}

TEST(RemoteMessageCodec, ValidatesWholeEventBeforeDeliveringAnyPin)
{
    types::gpio_number_t pins[] = {0x1234, 0x5678};
    bool levels[]               = {true, false};
    uint8_t wire[8]{};
    data::MemorySink sink{wire, sizeof(wire)};
    ASSERT_TRUE(remote::EventEncoder::gpioState(sink, pins, levels, 2).has_value());
    const uint8_t expected[] = {1, 2, 0x34, 0x12, 1, 0x78, 0x56, 0};
    ASSERT_EQ(std::memcmp(wire, expected, sizeof(expected)), 0);
    size_t called = 0;
    auto handler  = [](void* ctx, types::gpio_number_t pin, bool level) {
        size_t& count = *static_cast<size_t*>(ctx);
        EXPECT_EQ(pin, count == 0 ? 0x1234 : 0x5678);
        EXPECT_EQ(level, count == 0);
        ++count;
    };
    ASSERT_TRUE(remote::EventDecoder::decode({wire, sizeof(wire)}, handler, &called).has_value());
    EXPECT_EQ(called, 2u);
    called  = 0;
    wire[7] = 2;
    EXPECT_EQ(remote::EventDecoder::decode({wire, sizeof(wire)}, handler, &called).error(), Error::PROTOCOL_ERROR);
    for (size_t n = 0; n < sizeof(wire); ++n)
        EXPECT_EQ(remote::EventDecoder::decode({wire, n}, handler, &called).error(), Error::PROTOCOL_ERROR);
    wire[0] = 0xff;
    EXPECT_TRUE(remote::EventDecoder::decode({wire, sizeof(wire)}, handler, &called).has_value());
    EXPECT_EQ(called, 0u);
    data::MemorySink short_sink{wire, 7};
    EXPECT_EQ(remote::EventEncoder::gpioState(short_sink, pins, levels, 2).error(), Error::BUFFER_OVERFLOW);
    EXPECT_EQ(short_sink.written(), 0u);
}
}  // namespace
