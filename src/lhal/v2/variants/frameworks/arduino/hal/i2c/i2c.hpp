// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_I2C_I2C_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_I2C_I2C_HPP

#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/hal_backend.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/i2c/i2c.hpp"
#include <atomic>

#if __has_include(<Arduino.h>)
#include <Arduino.h>
#include <Wire.h>
#endif

#if defined(ARDUINO)

namespace lhal::v2::i2c {

namespace arduino_i2c_capability_detail {

template <class Wire, class = void>
struct HasTimeout : std::false_type {};
template <class Wire>
struct HasTimeout<Wire, std::void_t<decltype(std::declval<Wire&>().setTimeOut(uint16_t{}))>> : std::true_type {};
template <class Wire, class = void>
struct HasGetTimeout : std::false_type {};
template <class Wire>
struct HasGetTimeout<Wire, std::void_t<decltype(std::declval<Wire&>().getTimeOut())>> : std::true_type {};

// TwoWire has no portable runtime capacity query. Use each supported core's
// published default, and stay conservative on an unknown core. Cores with
// setBufferSize() are normalized to this value during init, so a short local
// write cannot strand a core-internal transaction lock.
constexpr size_t wireTxBufferLength()
{
#if defined(I2C_BUFFER_LENGTH)
    return I2C_BUFFER_LENGTH;
#elif (defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350)) && defined(WIRE_BUFFER_SIZE)
    return WIRE_BUFFER_SIZE;
#elif (defined(ARDUINO_ARCH_STM32) || defined(ARDUINO_ARCH_SPRESENSE)) && defined(BUFFER_LENGTH)
    return BUFFER_LENGTH;
#elif defined(ARDUINO_ARCH_SAMD) && defined(__SAMD51__)
    return 256u;
#elif defined(ARDUINO_ARCH_NRF52) && defined(ARDUINO_NRF52_ADAFRUIT) && defined(SERIAL_BUFFER_SIZE)
    return SERIAL_BUFFER_SIZE;
#else
    return 32u;
#endif
}

constexpr size_t wireRxBufferLength()
{
#if defined(ARDUINO_ARCH_SAMD) && defined(__SAMD51__)
    // The Wire ring holds 256 bytes, but requestFrom() returns uint8_t.
    return 255u;
#else
    return wireTxBufferLength();
#endif
}

static_assert(wireTxBufferLength() > 0, "Arduino Wire TX buffer length must be nonzero");
static_assert(wireRxBufferLength() > 0, "Arduino Wire RX buffer length must be nonzero");

}  // namespace arduino_i2c_capability_detail

// I2C bus that delegates to the Arduino default TwoWire instance.
class Bus_arduino : public i2c::IBus {
public:
    ~Bus_arduino() override
    {
        (void)teardown();
    }

    result_t<void> close(void)
    {
        return i2c::IBus::close();
    }

    result_t<void> init(const IBusConfig& config);
    result_t<void> init(const IBusConfig& config, native::Borrowed<::TwoWire> policy);
    /*! @brief The object `init(config)` begins: the framework's default instance, or none when the
               core was built without it (see `bus::portableNativeIdentity`). */
    static bus::NativeIdentity portableNativeIdentity(const IBusConfig& config);

    types::backend_kind_t backendKind(void) const override
    {
        return types::backend_kind_t::Hardware;
    }
    const char* backendName(void) const override
    {
        return "arduino";
    }
    bus::BusCapabilities capabilities(void) const override
    {
        auto builder = bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()};
        return builder.enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::MasterProbe)
            .setLimit(bus::BusLimit::MaxAtomicTxBytes, static_cast<uint32_t>(txBufferCapacity()))
            .setLimit(bus::BusLimit::MaxAtomicRxBytes, static_cast<uint32_t>(rxBufferCapacity()))
            .build();
    }

    result_t<bus::WaitFor> maxStallLimit() const override;

    ::TwoWire* nativeHandle() const
    {
        return _wire;
    }

private:
    template <class Policy>
    friend struct NativeProvider;

    result_t<void> adoptBorrowedNative(::TwoWire& wire, const IBusConfig& config);
    result_t<void> teardown(void);

protected:
    result_t<void> recoverAccessBackend(const bus::OperationRuntime& runtime) override;
    // Tier-C implementation of the staged backend seam. The base validates
    // and stages the complete Source before this hook touches TwoWire, so an
    // aborted transfer cannot flush a partial local TX buffer onto the wire.
    result_t<void> beginTransferBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                        const i2c::TransferDesc& desc, size_t tx_total, size_t rx_total) override;
    result_t<void> transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                             const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                             data::ConstDataSpan tx, data::DataSpan rx) override;
    bool splitPrefixSupportedBackend(void) const override;
    bus::CloseOutcome closeBackend(void) override;

private:
    size_t txBufferCapacity() const;
    size_t rxBufferCapacity() const;

    result_t<void> prepareWire(const i2c::MasterAccessConfig& cfg, uint32_t stall_register);
    result_t<bus::WaitFor> fixedStallLimit(bool empty_transfer) const;
    bool linesIdle() const;
    result_t<void> confirmBusIdle();
    result_t<void> recoverWireAfterFault(error::error_t fault);
    uint32_t _stall_source_hz = 0;
    ::TwoWire* _wire          = nullptr;
    std::atomic<bool> _owns_wire{false};
    bool _rebuild_pending = false;
    std::atomic<size_t> _borrowed_capacity{0};
    uint32_t _last_freq             = 0;  // 0 sentinel: no setClock call has been made yet
    uint32_t _last_timeout_ms       = 0;
    bool _timeout_applied           = false;
    uint32_t _last_stretch_limit_us = 0;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_arduino(const bus::LocalResourceContext& resources,
                                                                   const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_arduino, IBusConfig>(resources, config);
}

template <>
struct NativeProvider<native::Borrowed<::TwoWire>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, native::Borrowed<::TwoWire>,
                                                 bool* created = nullptr);
};

}  // namespace lhal::v2::i2c

#endif

#endif
