// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_UART_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_UART_HPP

#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/hal_backend.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/uart/bus_streaming.hpp"
#include "../../../../../hal/uart/uart.hpp"

#if defined(ESP_PLATFORM)
#include <driver/uart.h>
#include <esp_err.h>
#endif

#if defined(ESP_PLATFORM)

namespace lhal::v2::uart {

/*!
  @brief ESP-IDF UART controller selection.

  `DefaultHal.UART.acquire(cfg, native::managed(uart::NativePort{UART_NUM_1}))`
  installs the driver on that controller with the pins of `cfg`; the HAL
  owns the driver and deletes it when the bus is closed. The portable
  `acquire(cfg)` always uses `UART_NUM_0`.
 */
struct NativePort {
    ::uart_port_t value = UART_NUM_0;
};

class Bus_espidf : public uart::Bus_streaming {
public:
    ~Bus_espidf() override
    {
        (void)teardownBackend();
    }

    result_t<void> init(const IBusConfig& config);
    result_t<void> init(const IBusConfig& config, native::Managed<NativePort> policy);
    /*! @brief The controller `init(config)` installs its driver on (see `bus::portableNativeIdentity`). */
    static bus::NativeIdentity portableNativeIdentity(const IBusConfig& config);
    result_t<void> close(void)
    {
        return bus::IBus::close();
    }

    types::backend_kind_t backendKind(void) const override
    {
        return types::backend_kind_t::Hardware;
    }
    const char* backendName(void) const override
    {
        return "espidf";
    }
    int8_t controllerId(void) const override
    {
        return static_cast<int8_t>(_port);
    }

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override;
    result_t<void> recoverAccessBackend(const bus::OperationRuntime& runtime) override;
    result_t<void> endOperationBackend(bus::OperationContext<uart::AccessConfig>& context) override;

    result_t<size_t> writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                  size_t len) override;
    result_t<size_t> readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                 size_t len) override;
    result_t<size_t> readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context) override;

public:
    ::uart_port_t nativePort() const
    {
        return _port;
    }

    /*! @brief Reconfiguration-skip count (diagnostic only); see spec/design/uart.md §state mutex. */
    uint32_t reconfigSkips();

protected:
    bus::CloseOutcome closeBackend(void) override
    {
        return teardownBackend();
    }

    result_t<size_t> rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms) override;
    result_t<size_t> rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms) override;
    result_t<size_t> rawReadableBytes() override;

private:
    template <class Policy>
    friend struct NativeProvider;

    result_t<void> initWithPort(const IBusConfig& config, ::uart_port_t port);
    bus::CloseOutcome teardownBackend(void);

    // Reconfiguration quiescence gate (spec/design/uart.md): `owner`/`entered`
    // identify the calling accessor and the channel it already holds so a
    // config change different from `_applied_cfg` can be gated through
    // `uart::IBus::tryAcquireOppositeChannel`. The first apply on a fresh
    // bus (`!_configured`) skips the gate.
    result_t<void> applyConfig(bus::IAccessor* owner, Channel entered, const uart::AccessConfig& cfg,
                               uint32_t timeout_ms);
    // Actual ESP-IDF apply; assumes `_state_mutex` is already held.
    result_t<void> applyConfigLocked(const uart::AccessConfig& cfg);
    // Whether a full TX buffer is certain to be sent within `timeout_ms`.
    bool _txBufferDrainsWithin(uint32_t timeout_ms) const;

    ::uart_port_t _port             = UART_NUM_0;
    bool _installed                 = false;
    bool _configured                = false;
    bool _cts_suspended             = false;
    uart::AccessConfig _applied_cfg = makeUnconfiguredAccessConfig<uart::AccessConfig>();
    // Leaf mutex (see uart::IBus class comment) guarding
    // _installed/_configured/_applied_cfg against concurrent TX/RX access.
    runtime::Mutex _state_mutex;
    uint32_t _reconfig_skips = 0;  // rejected reconfigures (opposite channel busy); read via reconfigSkips()
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_espidf(const bus::LocalResourceContext& resources,
                                                                  const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_espidf, IBusConfig>(resources, config);
}

/*! @brief Port policy: a HAL-managed driver on the named controller. */
template <>
struct NativeProvider<native::Managed<NativePort>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, native::Managed<NativePort>,
                                                 bool* created = nullptr);
};

}  // namespace lhal::v2::uart

#endif

#endif
