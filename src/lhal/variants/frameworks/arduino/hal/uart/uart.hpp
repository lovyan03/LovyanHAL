// SPDX-License-Identifier: MIT
#ifndef LHAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_HPP
#define LHAL_VARIANTS_FRAMEWORKS_ARDUINO_HAL_UART_UART_HPP

#include "../../../../../hal/v2/bus/bus.hpp"
#include "../../../../../hal/v2/bus/hal_backend.hpp"
#include "../../../../../hal/v2/bus/portable_factory.hpp"
#include "../../../../../hal/v2/uart/bus_streaming.hpp"
#include "../../../../../hal/v2/uart/uart.hpp"

#if __has_include(<Arduino.h>)
#include <Arduino.h>
#endif

#if defined(ARDUINO)

namespace lhal::v2::uart {

class Bus_arduino : public uart::Bus_streaming {
public:
    ~Bus_arduino() override
    {
        (void)teardown();
    }

    result_t<void> close(void)
    {
        return uart::IBus::close();
    }

    result_t<void> init(const IBusConfig& config, native::Borrowed<::HardwareSerial> policy);
    result_t<void> init(const IBusConfig& config, native::Borrowed<::Stream> policy);

    types::backend_kind_t backendKind(void) const override
    {
        return _hw_serial ? types::backend_kind_t::Hardware : types::backend_kind_t::Software;
    }
    const char* backendName(void) const override
    {
        return "arduino";
    }

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override;
    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override;

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override;
    result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                 size_t len) override;
    result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context) override;

public:
    ::Stream* nativeStream() const
    {
        return _serial;
    }

    /*! @brief Reconfiguration-skip count. Borrowed Arduino UARTs always report zero. */
    uint32_t reconfigSkips();

protected:
    result_t<size_t> rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms) override;
    result_t<size_t> rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms) override;
    result_t<size_t> rawReadableBytes() override;

private:
    template <class Policy>
    friend struct NativeProvider;

    static result_t<bus::BusHandleToken> acquireBorrowed(bus::IHalBackend& backend, const IBusConfig& config,
                                                         ::Stream& stream, bool hardware_serial, uint16_t provider);
    result_t<void> initBorrowedDirect(const IBusConfig& config, ::Stream& stream, bool hardware_serial);
    result_t<void> adoptBorrowedNative(::Stream& stream, bool hardware_serial, const IBusConfig& config);
    result_t<void> teardown(void);

protected:
    bus::CloseOutcome closeBackend(void) override;

private:
    ::Stream* _serial = nullptr;
    bool _hw_serial   = false;
    runtime::Mutex _state_mutex;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_arduino(const bus::LocalResourceContext&, const IBusConfig&)
{
    return m5::stl::make_unexpected(error::error_t::UNSUPPORTED);
}

template <>
struct NativeProvider<native::Borrowed<::HardwareSerial>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&,
                                                 native::Borrowed<::HardwareSerial>);
};

template <>
struct NativeProvider<native::Borrowed<::Stream>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, native::Borrowed<::Stream>);
};

}  // namespace lhal::v2::uart

#endif

#endif
