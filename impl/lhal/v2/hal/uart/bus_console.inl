// SPDX-License-Identifier: MIT
#ifndef LHAL_UART_BUS_CONSOLE_INL_
#define LHAL_UART_BUS_CONSOLE_INL_

#include "lhal/v2/hal/uart/bus_console.hpp"

#include <new>

#if defined(ESP_PLATFORM)
#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/uart/read_available.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/uart/usb_cdc.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/uart/usb_jtag.hpp"

#include <driver/uart.h>
#elif !defined(_WIN32) && !defined(ARDUINO) && !LHAL_FRAMEWORK_HAS_PICOSDK
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <unistd.h>
#endif

namespace lhal::v2::uart {

result_t<void> Bus_console::init(FILE* in, FILE* out)
{
#if defined(_WIN32) || ((defined(ARDUINO) || LHAL_FRAMEWORK_HAS_PICOSDK) && !defined(ESP_PLATFORM))
    (void)in;
    (void)out;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#else
    // No pin of the local device is resolved here, so this bus does not wait
    // for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto closed = teardownBackend();
    if (closed.disposition != bus::CloseDisposition::Success) {
        return lhal::v2::make_unexpected(closed.error_code);
    }

    if (in == nullptr || out == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    _file_in  = in;
    _file_out = out;
    _fd_in    = fileno(in);
    _fd_out   = fileno(out);
    if (_fd_in < 0 || _fd_out < 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

#if defined(ESP_PLATFORM)
    // Runtime auto-detection. When TinyUSB CDC is enabled, try OTG CDC
    // first (USB-JTAG driver install can succeed even when the phy is in
    // OTG mode, producing a silent dead path). Otherwise try USB-JTAG first.
#if defined(SOC_USB_OTG_SUPPORTED) && SOC_USB_OTG_SUPPORTED && defined(CONFIG_TINYUSB_CDC_ENABLED) && \
    CONFIG_TINYUSB_CDC_ENABLED && __has_include(<tinyusb.h>)
    {
        std::unique_ptr<Bus_espidf_usb_cdc> cdc{new (std::nothrow) Bus_espidf_usb_cdc()};
        if (cdc != nullptr && cdc->init().has_value()) {
            _delegate  = std::move(cdc);
            _transport = Transport::Delegate;
        }
    }
#endif
#if defined(CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED) && CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
    if (_transport == Transport::None) {
        std::unique_ptr<Bus_espidf_usb_jtag> jtag{new (std::nothrow) Bus_espidf_usb_jtag()};
        if (jtag != nullptr &&
            jtag->initWithBufferSizes(/*rx=*/1024, /*tx=*/1024, /*attach_existing=*/true).has_value()) {
            _delegate  = std::move(jtag);
            _transport = Transport::Delegate;
        }
    }
#endif
    if (_transport == Transport::None) {
        const uart_port_t port = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
        if (!uart_is_driver_installed(port)) {
            const auto installed = uart_driver_install(port, 256, 0, 0, nullptr, 0);
            if (installed != ESP_OK) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            _uart_fifo_only = true;
        }
        _transport = Transport::Uart;
    }
#else
    _transport = Transport::Posix;
#endif

    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardownBackend();
        return initialized;
    }
    return {};
#endif
}

bus::CloseOutcome Bus_console::teardownBackend(void)
{
    if (_transport == Transport::None) {
        resetReadDrainState();
        return bus::CloseOutcome::success();
    }

    if (_delegate != nullptr) {
        auto closed = closeOwnedBackend(*_delegate);
        if (closed.disposition != bus::CloseDisposition::Success) {
            return closed;
        }
        _delegate.reset();
    }
#if defined(ESP_PLATFORM)
    _uart_fifo_only = false;
#endif
    _file_in   = nullptr;
    _file_out  = nullptr;
    _fd_in     = -1;
    _fd_out    = -1;
    _transport = Transport::None;
    resetReadDrainState();
    return bus::CloseOutcome::success();
}

bus::CloseOutcome Bus_console::closeBackend(void)
{
    return teardownBackend();
}

result_t<void> Bus_console::beginOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    return _delegate != nullptr ? beginOperationOn(*_delegate, context) : Bus_streaming::beginOperationBackend(context);
}

result_t<void> Bus_console::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    if (_delegate != nullptr) return recoverAccessOn(*_delegate, runtime);
#if defined(ESP_PLATFORM)
    if (_transport == Transport::Uart) {
        const auto status = ::uart_wait_tx_done(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM), portMAX_DELAY);
        if (status != ESP_OK) {
            return lhal::v2::make_unexpected(status == ESP_ERR_TIMEOUT ? error::error_t::TIMEOUT_ERROR
                                                                       : error::error_t::IO_ERROR);
        }
        return {};
    }
#endif
    return Bus_streaming::recoverAccessBackend(runtime);
}

result_t<void> Bus_console::endOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    if (_delegate != nullptr) {
        return endOperationOn(*_delegate, context);
    }
#if defined(ESP_PLATFORM)
    if (_transport == Transport::Uart && context.runtime.mode == bus::OperationMode::Tx) {
        const auto status = ::uart_wait_tx_done(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM), portMAX_DELAY);
        if (status != ESP_OK) {
            const auto err = status == ESP_ERR_TIMEOUT ? error::error_t::TIMEOUT_ERROR : error::error_t::IO_ERROR;
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = err;
            return lhal::v2::make_unexpected(err);
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    }
#endif
    auto ended = Bus_streaming::endOperationBackend(context);
    // Direct console writes retain no transaction or deferred output here.
    if (ended.has_value()) {
        context.runtime.ending = bus::EndState::NotRun;
    }
    return ended;
}

result_t<size_t> Bus_console::writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len)
{
    return _delegate != nullptr ? writeOn(*_delegate, context, src, len)
                                : Bus_streaming::writeBackend(context, src, len);
}

result_t<size_t> Bus_console::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    return _delegate != nullptr ? readOn(*_delegate, context, dst, len) : Bus_streaming::readBackend(context, dst, len);
}

result_t<size_t> Bus_console::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    return _delegate != nullptr ? readableBytesOn(*_delegate, context) : Bus_streaming::readableBytesBackend(context);
}

result_t<size_t> Bus_console::rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    if (_transport == Transport::None) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if defined(ESP_PLATFORM)
    switch (_transport) {
        case Transport::Uart: {
            const uart_port_t port = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
            if (_uart_fifo_only) {
                const uint32_t start = runtime::millis();
                const auto batch     = static_cast<uint32_t>(std::min<size_t>(len, UINT32_MAX));
                do {
                    const int written = uart_tx_chars(port, reinterpret_cast<const char*>(data), batch);
                    if (written < 0) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
                    if (written > 0) return static_cast<size_t>(written);
                    if (bus::remainingTimeout(start, timeout_ms, runtime::millis()) == 0) break;
                    runtime::delayMs(1);
                } while (bus::remainingTimeout(start, timeout_ms, runtime::millis()) != 0);
                return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
            }
            auto ticks = ::lhal::v2::detail::timeoutMsToTicks(timeout_ms);
            if (!ticks.has_value()) return lhal::v2::make_unexpected(ticks.error());
            const auto status = ::uart_wait_tx_done(port, *ticks);
            if (status != ESP_OK)
                return lhal::v2::make_unexpected(status == ESP_ERR_TIMEOUT ? error::error_t::TIMEOUT_ERROR
                                                                           : error::error_t::IO_ERROR);
                // The native console's buffer configuration belongs to its owner.
                // An idle (just-drained) port has room for one FIFO of bytes
                // without guessing its ring-buffer capacity, so write a
                // FIFO-sized chunk per drain wait instead of a single byte.
#if defined(UART_HW_FIFO_LEN)
            const size_t fifo_len = static_cast<size_t>(UART_HW_FIFO_LEN(port));
#elif defined(SOC_UART_FIFO_LEN)
            const size_t fifo_len = static_cast<size_t>(SOC_UART_FIFO_LEN);
#else
            const size_t fifo_len = 128;
#endif
            len = std::min<size_t>(len, fifo_len);
            // Acceptance and physical drain have different retry boundaries.
            // Report accepted bytes here; Access end reports the drain outcome.
            const int n = uart_write_bytes(port, data, len);
            if (n < 0) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            return (n > 0) ? static_cast<size_t>(n) : static_cast<size_t>(0);
        }
        default:
            return static_cast<size_t>(0);
    }
#elif !defined(_WIN32) && !defined(ARDUINO) && !LHAL_FRAMEWORK_HAS_PICOSDK
    // Borrowed stdio has no deadline API; changing shared FILE/fd state needs a separate ownership contract.
    (void)timeout_ms;
    if (len == 0) {
        return size_t{0};
    }
    ::clearerr(_file_out);
    const size_t done = ::fwrite(data, 1, len, _file_out);
    const bool failed = ::ferror(_file_out) != 0;
    // A buffered stream accepts the bytes first and fails only here, with no
    // way to tell how many of them got out.
    const bool flushed = ::fflush(_file_out) == 0;
    if (failed || !flushed) {
        ::clearerr(_file_out);  // The next write must not inherit this failure.
    }
    if (!flushed || (failed && done == 0)) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    return done;
#else
    (void)data;
    (void)len;
    (void)timeout_ms;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#endif
}

result_t<size_t> Bus_console::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    if (_transport == Transport::None) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if defined(ESP_PLATFORM)
    switch (_transport) {
        case Transport::Uart: {
            auto converted_ticks = ::lhal::v2::detail::timeoutMsToTicks(timeout_ms);
            if (!converted_ticks.has_value()) {
                return lhal::v2::make_unexpected(converted_ticks.error());
            }
            const uart_port_t port = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
            const int n            = impl_espidf::readAvailable(port, buf, len, *converted_ticks);
            // The console may have another reader; losing the wait to it is an
            // ordinary timeout. A missing driver is not.
            if (n < 0 && !uart_is_driver_installed(port)) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return (n > 0) ? static_cast<size_t>(n) : static_cast<size_t>(0);
        }
        default:
            return static_cast<size_t>(0);
    }
#elif !defined(_WIN32) && !defined(ARDUINO) && !LHAL_FRAMEWORK_HAS_PICOSDK
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(_fd_in, &fds);
    struct timeval tv;
    tv.tv_sec  = static_cast<time_t>(timeout_ms / 1000);
    tv.tv_usec = static_cast<suseconds_t>((timeout_ms % 1000) * 1000);
    int ready  = ::select(_fd_in + 1, &fds, nullptr, nullptr, &tv);
    if (ready < 0) {
        if (errno == EINTR) {
            return static_cast<size_t>(0);
        }
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    if (ready == 0) {
        return static_cast<size_t>(0);
    }
    ssize_t n = ::read(_fd_in, buf, len);
    if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            return static_cast<size_t>(0);
        }
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    return static_cast<size_t>(n);
#else
    (void)buf;
    (void)len;
    (void)timeout_ms;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#endif
}

result_t<size_t> Bus_console::rawReadableBytes()
{
    if (_transport == Transport::None) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if defined(ESP_PLATFORM)
    switch (_transport) {
        case Transport::Uart: {
            size_t available       = 0;
            const uart_port_t port = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
            if (uart_get_buffered_data_len(port, &available) != ESP_OK) {
                return static_cast<size_t>(0);
            }
            return available;
        }
        default:
            return static_cast<size_t>(0);
    }
#elif !defined(_WIN32) && !defined(ARDUINO) && !LHAL_FRAMEWORK_HAS_PICOSDK
    int avail = 0;
    if (::ioctl(_fd_in, FIONREAD, &avail) != 0 || avail < 0) {
        return static_cast<size_t>(0);
    }
    return static_cast<size_t>(avail);
#else
    return static_cast<size_t>(0);
#endif
}

}  // namespace lhal::v2::uart

#endif  // LHAL_UART_BUS_CONSOLE_INL_
