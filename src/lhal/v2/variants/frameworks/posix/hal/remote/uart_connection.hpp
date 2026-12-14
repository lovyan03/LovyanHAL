// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_UART_CONNECTION_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_REMOTE_UART_CONNECTION_HPP

#include "../uart/uart.hpp"
#include "connection_core.hpp"

#include <cstdint>
#include <new>

#if LHAL_FRAMEWORK_HAS_POSIX

#include <termios.h>
#include <unistd.h>

namespace lhal::v2::variants::frameworks::posix::hal::remote {

namespace lhal_v2 = ::lhal::v2;

class PosixUartConnection : public lhal::v2::remote::RemoteConnectionState {
public:
    static lhal::v2::result_t<PosixUartConnection*> create(const char* port, const lhal::v2::remote::DeviceConfig& cfg)
    {
        auto* connection = new (std::nothrow) PosixUartConnection(cfg.baud_rate);
        if (connection == nullptr) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::OUT_OF_RESOURCE);
        }
        auto result = connection->connectAndHandshake(port, cfg);
        if (!result.has_value()) {
            const auto error = result.error();
            delete connection;
            return lhal::v2::make_unexpected(error);
        }
        return connection;
    }

    ~PosixUartConnection() override
    {
        LHAL_DIAG("uart connection teardown");
        _core.close();
        (void)_bus.close();
    }

    lhal::v2::remote::RemoteSession& session() override
    {
        return _core.session();
    }

    std::shared_ptr<lhal::v2::remote::RemoteSessionHandle> sessionHandle() override
    {
        return _core.sessionHandle();
    }

    lhal::v2::remote::RemoteBackend& backend() override
    {
        return _core.backend();
    }

    const lhal::v2::remote::Capabilities& capabilities() const override
    {
        return _core.capabilities();
    }

    const lhal::v2::gpio::IGPIO* gpio() const override
    {
        return _core.gpio();
    }

    std::unique_ptr<lhal::v2::remote::RemoteGpioOwner> releaseGpioOwnership() override
    {
        return _core.releaseGpioOwnership();
    }

    lhal::v2::service::IService* service() override
    {
        return _core.service();
    }

    void bindGpioEvents(lhal::v2::gpio::GPIOGroup& group, lhal::v2::types::gpio_slot_t slot) override
    {
        _core.bindGpioEvents(group, slot);
    }

private:
    explicit PosixUartConnection(uint32_t baud)
        : _uart_cfg{makeUartConfig(baud)}, _rx{_bus, _uart_cfg}, _tx{_bus, _uart_cfg}, _core{*this, _rx, _tx, "uart"}
    {
    }

    lhal::v2::result_t<void> connectAndHandshake(const char* port, const lhal::v2::remote::DeviceConfig& cfg)
    {
        auto init =
            _bus.init(lhal::v2::uart::BusConfig{},
                      lhal::v2::native::managed(lhal::v2::uart::NativePath{port}, lhal::v2::uart::NativeOptions{4096}));
        if (!init.has_value()) {
            return lhal::v2::make_unexpected(init.error());
        }
        LHAL_DIAG("uart open ok port=%s baud=%u", port, static_cast<unsigned>(_uart_cfg.baud_rate));

        ::usleep(500 * 1000);
        (void)::tcflush(_bus.nativeHandle(), TCIOFLUSH);
        return _core.initialize(cfg);
    }

    static lhal::v2::uart::AccessConfig makeUartConfig(uint32_t baud)
    {
        lhal::v2::uart::AccessConfig cfg = lhal::v2::uart::AccessConfig{};
        cfg.baud_rate                    = baud;
        // Reads never wait: the session pump returns to sending as soon as
        // the receive buffer is empty, and sleeps only when neither side
        // moved (RemoteSession::awaitResponse()). A 2 ms wait here was paid
        // on every empty poll and after every short Credit frame.
        cfg.first_byte_timeout = lhal::v2::bus::WaitFor::ms(0);
        cfg.inter_byte_timeout = lhal::v2::bus::WaitFor::ms(0);
        cfg.write_timeout      = lhal::v2::bus::WaitFor::ms(1000);
        return cfg;
    }

    lhal::v2::uart::Bus_posix _bus;
    lhal::v2::uart::AccessConfig _uart_cfg = lhal::v2::uart::AccessConfig{};
    lhal::v2::uart::RxAccessor _rx;
    lhal::v2::uart::TxAccessor _tx;
    PosixRemoteConnectionCore _core;
};

}  // namespace lhal::v2::variants::frameworks::posix::hal::remote

#endif  // LHAL_FRAMEWORK_HAS_POSIX

#endif
