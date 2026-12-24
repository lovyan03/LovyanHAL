// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_UART_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_UART_UART_INL

#include "lhal/v2/variants/frameworks/espidf/hal/uart/uart.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/uart/error.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/uart/read_available.hpp"

#if defined(ESP_PLATFORM)

#include <esp_err.h>
#include <esp_idf_version.h>
#include <freertos/FreeRTOS.h>

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/resource_domain.hpp"
#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"

#include <cstdlib>
#include <memory>
#include <new>
#include <tuple>
#include <utility>

namespace lhal::v2::uart {

namespace impl_espidf {

inline ::uart_word_length_t wordLength(uint8_t data_bits)
{
    switch (data_bits) {
        case 5:
            return UART_DATA_5_BITS;
        case 6:
            return UART_DATA_6_BITS;
        case 7:
            return UART_DATA_7_BITS;
        case 8:
        default:
            return UART_DATA_8_BITS;
    }
}

inline ::uart_stop_bits_t stopBits(uint8_t stop_bits)
{
    return stop_bits == 2 ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
}

inline bool validParity(uart::parity_t p)
{
    return p == uart::parity_t::None || p == uart::parity_t::Even || p == uart::parity_t::Odd;
}

inline ::uart_parity_t parity(uart::parity_t p)
{
    switch (p) {
        case uart::parity_t::Even:
            return UART_PARITY_EVEN;
        case uart::parity_t::Odd:
            return UART_PARITY_ODD;
        case uart::parity_t::None:
        default:
            return UART_PARITY_DISABLE;
    }
}

inline ::uart_hw_flowcontrol_t flowControl(const IBusConfig& cfg)
{
    if (cfg.pin_rts >= 0 && cfg.pin_cts >= 0) {
        return UART_HW_FLOWCTRL_CTS_RTS;
    }
    if (cfg.pin_rts >= 0) {
        return UART_HW_FLOWCTRL_RTS;
    }
    if (cfg.pin_cts >= 0) {
        return UART_HW_FLOWCTRL_CTS;
    }
    return UART_HW_FLOWCTRL_DISABLE;
}

inline uint8_t rxFlowCtrlThresh(::uart_port_t port)
{
#if defined(UART_HW_FIFO_LEN)
    const size_t fifo_len = static_cast<size_t>(UART_HW_FIFO_LEN(port));
#elif defined(SOC_UART_FIFO_LEN)
    (void)port;
    const size_t fifo_len = static_cast<size_t>(SOC_UART_FIFO_LEN);
#else
    (void)port;
    const size_t fifo_len = 128;
#endif
    // Keep a quarter of the FIFO for what the peer still sends after RTS: the
    // rest of its own FIFO may follow. On the 128-byte FIFO this stays above
    // the 64-byte interrupt threshold, so RTS drops only when reading stalls.
    return static_cast<uint8_t>(fifo_len - fifo_len / 4u);
}

inline bool sameConfig(const uart::AccessConfig& lhs, const uart::AccessConfig& rhs)
{
    return lhs.baud_rate == rhs.baud_rate && lhs.data_bits == rhs.data_bits && lhs.stop_bits == rhs.stop_bits &&
           lhs.parity == rhs.parity && lhs.invert == rhs.invert;
}

inline result_t<::TickType_t> ticks(uint32_t timeout_ms)
{
    return ::lhal::v2::detail::timeoutMsToTicks(timeout_ms);
}

}  // namespace impl_espidf

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    return initWithPort(config, UART_NUM_0);
}

result_t<void> Bus_espidf::init(const IBusConfig& config, native::Managed<NativePort> policy)
{
    auto arguments = std::move(policy).arguments();
    return initWithPort(config, std::get<0>(arguments).value);
}

result_t<void> Bus_espidf::initWithPort(const IBusConfig& config, ::uart_port_t new_port)
{
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }

    if (new_port < UART_NUM_0 || new_port >= UART_NUM_MAX) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Re-init: tear down the previous driver while `_port` still names the
    // OLD port (otherwise `uart_driver_install` fails on the already-
    // installed port and the old driver leaks). teardownBackend() takes its own
    // `_state_mutex` critical section below; do not nest another one around
    // it (the mutex is non-recursive).
    if (_installed) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return lhal::v2::make_unexpected(closed.error_code);
        }
    }

    esp_err_t status   = ESP_OK;
    const auto install = [&]() -> result_t<void> {
        auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock state_unlock{_state_mutex};

        _config = config;
        _port   = new_port;

        const int rx_size = static_cast<int>(_config.rx_buffer_size == 0 ? 256 : _config.rx_buffer_size);
        const int tx_size = static_cast<int>(_config.tx_buffer_size);
        status            = ::uart_driver_install(_port, rx_size, tx_size, 0, nullptr, 0);
        auto mapped       = impl_espidf::mapEspErr(status);
        if (error::isError(mapped)) {
            return lhal::v2::make_unexpected(mapped);
        }
        // Fire the rx interrupt earlier than the driver default (~100/128 bytes).
        // At multi-Mbaud rates the default leaves the ISR less than ~100 us of
        // headroom before the hardware FIFO overflows; concurrent DMA interrupt
        // load (e.g. I2S) was observed to trip that on hardware, leaving rx
        // stalled. Half-full doubles the margin at negligible interrupt cost.
        // (Threshold-only setters: uart_intr_config would overwrite the whole
        // interrupt enable mask and break the driver's tx handling.)
        (void)::uart_set_rx_full_threshold(_port, 64);
        _installed     = true;
        _configured    = false;
        _cts_suspended = false;
        return {};
    }();
    // A synchronous log handler may take _state_mutex to read diagnostics.
    if (!install.has_value()) {
        if (status != ESP_OK) {
            ::lhal::v2::variants::frameworks::espidf::detail::logDriverSetupFailure("uart_driver_install", status,
                                                                                    install.error());
        }
        return install;
    }

    auto initialized = markInitializationSucceeded(false);
    if (!initialized) {
        (void)teardownBackend();
        return initialized;
    }
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return bus::CloseOutcome::noMutation(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};

    if (_installed) {
        // Transactional teardown: clear flags only after the ESP-IDF
        // delete succeeds (see i2c gen4). On error keep _installed set so the
        // dtor / a retry can delete the driver.
        auto mapped = impl_espidf::mapEspErr(::uart_driver_delete(_port));
        if (error::isError(mapped)) {
            return bus::CloseOutcome::noMutation(mapped);
        }
        _installed     = false;
        _configured    = false;
        _cts_suspended = false;
    }
    resetReadDrainState();
    return bus::CloseOutcome::success();
}

namespace {
namespace impl_espidf_port {

constexpr uint16_t kProvider = 0x0401;

// The controller number is the native resource: one driver per port. The
// portable path (UART0) and the port policy must name a port the same way.
bus::NativeIdentity portIdentity(::uart_port_t port)
{
    return bus::NativeIdentity::single(bus::NativeIdentityKind::PlatformResource, static_cast<uint64_t>(port));
}

}  // namespace impl_espidf_port
}  // namespace

bus::NativeIdentity Bus_espidf::portableNativeIdentity(const IBusConfig& config)
{
    (void)config;
    // init(config) installs the driver on UART0.
    return impl_espidf_port::portIdentity(UART_NUM_0);
}

result_t<bus::BusHandleToken> NativeProvider<native::Managed<NativePort>>::acquire(bus::IHalBackend& backend,
                                                                                   const IBusConfig& cfg,
                                                                                   native::Managed<NativePort> policy,
                                                                                   bool* created)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        // A remote backend has no local controller to install a driver on.
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto arguments           = std::move(policy).arguments();
    const ::uart_port_t port = std::get<0>(arguments).value;
    if (port < UART_NUM_0 || port >= UART_NUM_MAX || BusTraits::nativeWiring(cfg) == bus::NativeWiring::Invalid) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto claimed = domain->claimNative(impl_espidf_port::portIdentity(port));
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus; the
    // registry then keeps it until the slot of that bus is empty again.
    bus::NativeClaim claim = std::move(claimed.value());
    auto key = bus::detail::nativePrimaryKey<BusTraits>(cfg, claim.token(), bus::NativeIdentityKind::PlatformResource);
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    bus::BindingDescriptor binding;
    binding.provider    = impl_espidf_port::kProvider;
    binding.ownership   = bus::Ownership::Managed;
    binding.native_kind = bus::NativeBindingKind::Native;
    binding.native      = claim.token();
    binding.config_primary =
        static_cast<uint16_t>(cfg.pin_tx) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_rx)) << 16u);
    binding.config_secondary =
        static_cast<uint16_t>(cfg.pin_rts) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_cts)) << 16u);

    auto acquired = bus::detail::acquireInBackendDomain(
        backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() {
            return bus::makeNativeFacade<Bus, Bus_espidf, IBus, IBusConfig>(
                backend.localResources(), cfg, [&](Bus_espidf& concrete) { return concrete.initWithPort(cfg, port); });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

uint32_t Bus_espidf::reconfigSkips()
{
    if (!_state_mutex.lock(types::TIMEOUT_FOREVER).has_value()) {
        return 0;
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    return _reconfig_skips;
}

result_t<void> Bus_espidf::beginOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    const Channel entered = context.runtime.mode == bus::OperationMode::Tx ? Channel::Tx : Channel::Rx;
    return applyConfig(operationOwner(context), entered, context.config,
                       bus::remainingTimeout(context.runtime, service::sharedNowUs()));
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    if (_config.pin_cts < 0) {
        const auto wait = bus::remainingTimeout(runtime, service::sharedNowUs());
        auto ticks      = ::lhal::v2::detail::timeoutMsToTicks(wait);
        if (!ticks.has_value()) return lhal::v2::make_unexpected(ticks.error());
        const auto drained = impl_espidf::mapEspErr(::uart_wait_tx_done(_port, *ticks));
        if (error::isError(drained)) return lhal::v2::make_unexpected(drained);
        return {};
    }

    // The deadline of the stalled write has already expired, and the driver
    // cannot drop what it still queues. Suspend only CTS (RTS and its threshold
    // stay) so those bytes leave at wire speed whether or not the peer takes
    // them, then restore flow control before letting any Access proceed.
    const auto full_flow     = impl_espidf::flowControl(_config);
    const auto rts_only_flow = _config.pin_rts >= 0 ? UART_HW_FLOWCTRL_RTS : UART_HW_FLOWCTRL_DISABLE;
    const uint8_t rts_thresh = _config.pin_rts >= 0 ? impl_espidf::rxFlowCtrlThresh(_port) : uint8_t{0};

    {
        auto locked = _state_mutex.lock(bus::remainingTimeout(runtime, service::sharedNowUs()));
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock state_unlock{_state_mutex};
        if (!_installed) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        const esp_err_t probe = ::uart_wait_tx_done(_port, 0);
        if (probe == ESP_OK) {
            if (_cts_suspended) {
                const auto restored = impl_espidf::mapEspErr(::uart_set_hw_flow_ctrl(_port, full_flow, rts_thresh));
                if (error::isError(restored)) {
                    return lhal::v2::make_unexpected(restored);
                }
                _cts_suspended = false;
            }
            return {};
        }
        if (probe != ESP_ERR_TIMEOUT) {
            return lhal::v2::make_unexpected(impl_espidf::mapEspErr(probe));
        }
        if (!_cts_suspended) {
            const auto suspended = impl_espidf::mapEspErr(::uart_set_hw_flow_ctrl(_port, rts_only_flow, rts_thresh));
            if (error::isError(suspended)) {
                return lhal::v2::make_unexpected(suspended);
            }
            _cts_suspended = true;
        }
    }

    const auto wait = bus::remainingTimeout(runtime, service::sharedNowUs());
    auto ticks      = ::lhal::v2::detail::timeoutMsToTicks(wait);
    if (!ticks.has_value()) {
        return lhal::v2::make_unexpected(ticks.error());
    }
    const auto drained = impl_espidf::mapEspErr(::uart_wait_tx_done(_port, *ticks));
    if (error::isError(drained)) {
        // Leave CTS suspended so the remaining bytes continue draining in the
        // background and a later retry (even with a 0 ms budget) can recover.
        return lhal::v2::make_unexpected(drained);
    }

    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    if (!_installed) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (_cts_suspended) {
        const auto restored = impl_espidf::mapEspErr(::uart_set_hw_flow_ctrl(_port, full_flow, rts_thresh));
        if (error::isError(restored)) {
            return lhal::v2::make_unexpected(restored);
        }
        _cts_suspended = false;
    }
    return {};
}

result_t<void> Bus_espidf::endOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    if (context.runtime.mode != bus::OperationMode::Tx) {
        context.runtime.ending = bus::EndState::NotRun;
        return {};
    }

    // Keep ownership until the accepted bytes leave the UART. The Access
    // start budget cannot cancel them or allow a reconfiguration mid-frame.
    // When hardware CTS flow control is wired, a stalled peer can hold TX
    // indefinitely; bound the drain wait by write_timeout in that case.
    ::TickType_t wait_ticks = portMAX_DELAY;
    if (_config.pin_cts >= 0) {
        auto converted = impl_espidf::ticks(bus::detail::waitMilliseconds(context.config.write_timeout));
        if (!converted.has_value()) {
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = converted.error();
            return lhal::v2::make_unexpected(converted.error());
        }
        wait_ticks = *converted;
    }
    const auto drained = impl_espidf::mapEspErr(::uart_wait_tx_done(_port, wait_ticks));
    if (error::isError(drained)) {
        context.runtime.ending       = bus::EndState::Stuck;
        context.runtime.ending_error = drained;
        return lhal::v2::make_unexpected(drained);
    }
    context.runtime.ending = bus::EndState::Released;
    return {};
}

result_t<void> Bus_espidf::applyConfig(bus::IAccessor* owner, Channel entered, const uart::AccessConfig& cfg,
                                       uint32_t timeout_ms)
{
    const char* reason = nullptr;
    unsigned skips     = 0;
    auto result        = [&]() -> result_t<void> {
        auto locked = _state_mutex.lock(timeout_ms);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock state_unlock{_state_mutex};

        if (!_installed || cfg.baud_rate == 0 || cfg.data_bits < 5 || cfg.data_bits > 8 ||
            (cfg.stop_bits != 1 && cfg.stop_bits != 2) || !impl_espidf::validParity(cfg.parity)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (!_configured) {
            // First apply on a fresh driver install: no other owner can be
            // mid-transfer yet (spec/design/uart.md), so no quiescence gate.
            return applyConfigLocked(cfg);
        }
        if (impl_espidf::sameConfig(_applied_cfg, cfg)) {
            return {};
        }

        if (owner == nullptr) {
            // The public beginOperation path checks the owner before dispatch.
            // Internal reconfiguration still needs it to prove quiescence.
            skips  = ++_reconfig_skips;
            reason = "no accessor identity";
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }

        // Reconfigure: apply only when the opposite channel is quiescent for
        // `owner` (spec/design/uart.md; IBus::tryAcquireOppositeChannel is the
        // sanctioned exception to the channel-lock -> state-mutex ordering).
        auto& ibus = static_cast<IBus&>(owner->getBus());
        auto grant = ibus.tryAcquireOppositeChannel(owner, entered);
        if (!grant.granted) {
            skips  = ++_reconfig_skips;
            reason = "opposite channel busy";
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        auto applied = applyConfigLocked(cfg);
        ibus.releaseOppositeChannel(owner, grant);
        return applied;
    }();
    if (reason != nullptr) {
        LHAL_DIAG("uart reconfig rejected: %s (skips=%u)", reason, skips);
    }
    (void)skips;
    return result;
}

result_t<void> Bus_espidf::applyConfigLocked(const uart::AccessConfig& cfg)
{
    ::uart_config_t native_cfg = {};
    native_cfg.baud_rate       = static_cast<int>(cfg.baud_rate);
    native_cfg.data_bits       = impl_espidf::wordLength(cfg.data_bits);
    native_cfg.parity          = impl_espidf::parity(cfg.parity);
    native_cfg.stop_bits       = impl_espidf::stopBits(cfg.stop_bits);
    native_cfg.flow_ctrl       = impl_espidf::flowControl(_config);
    if (_config.pin_rts >= 0) {
        native_cfg.rx_flow_ctrl_thresh = impl_espidf::rxFlowCtrlThresh(_port);
    }
#if defined(UART_SCLK_DEFAULT)
    native_cfg.source_clk = UART_SCLK_DEFAULT;
#endif

    // A failure below leaves the hardware with a mix of old and new settings,
    // so neither may be taken as applied until all of them are. Both channels
    // are quiescent here, which the first-apply path relies on.
    _configured = false;
    auto mapped = impl_espidf::mapEspErr(::uart_param_config(_port, &native_cfg));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    mapped =
        impl_espidf::mapEspErr(::uart_set_pin(_port, static_cast<int>(_config.pin_tx), static_cast<int>(_config.pin_rx),
                                              static_cast<int>(_config.pin_rts), static_cast<int>(_config.pin_cts)));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    mapped = impl_espidf::mapEspErr(
        ::uart_set_line_inverse(_port, cfg.invert ? UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV : 0));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }

    _applied_cfg   = cfg;
    _configured    = true;
    _cts_suspended = false;
    return {};
}

bool Bus_espidf::_txBufferDrainsWithin(uint32_t timeout_ms) const
{
    if (_config.pin_cts >= 0 || _applied_cfg.baud_rate == 0) return false;
    if (timeout_ms == types::TIMEOUT_FOREVER) return true;
    // Start, 8 data, parity and 2 stop bits at most. The hardware FIFO holds
    // up to 128 bytes that have already left the buffer.
    constexpr uint64_t kMaxBitsPerByte = 12;
    const uint64_t bytes               = static_cast<uint64_t>(_config.tx_buffer_size) + 128u;
    // Twice the line time: the driver's item headers, and moments when the
    // transmit interrupt is held off (e.g. flash writes), add to it.
    return 2u * bytes * kMaxBitsPerByte * 1000u < static_cast<uint64_t>(timeout_ms) * _applied_cfg.baud_rate;
}

result_t<size_t> Bus_espidf::rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    if (len == 0) return size_t{0};
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
    if (_config.tx_buffer_size != 0) {
        // Older SDKs neither bound the wait inside uart_write_bytes nor
        // report how much it would take without waiting. Without CTS the
        // line never stops, so that wait ends by the time a full buffer has
        // been sent. Only when this could outlast write_timeout, wait for
        // the previous batch first: a small batch then fits including the
        // driver's event headers and alignment.
        if (!_txBufferDrainsWithin(timeout_ms)) {
            auto converted = impl_espidf::ticks(timeout_ms);
            if (!converted.has_value()) return lhal::v2::make_unexpected(converted.error());
            const auto status = impl_espidf::mapEspErr(::uart_wait_tx_done(_port, *converted));
            if (error::isError(status)) return lhal::v2::make_unexpected(status);
        }
        const size_t batch = std::min(len, std::max<size_t>(1, _config.tx_buffer_size / 4));
        const int written  = ::uart_write_bytes(_port, data, batch);
        if (written < 0) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        return static_cast<size_t>(written);
    }
#endif

    const uint32_t started_ms = runtime::millis();
    do {
        int written = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        if (_config.tx_buffer_size != 0) {
            size_t available  = 0;
            const auto status = impl_espidf::mapEspErr(::uart_get_tx_buffer_free_size(_port, &available));
            if (error::isError(status)) return lhal::v2::make_unexpected(status);
            if (available != 0) written = ::uart_write_bytes(_port, data, std::min(available, len));
        } else
#endif
        {
            const auto batch = static_cast<uint32_t>(std::min<size_t>(len, UINT32_MAX));
            written          = ::uart_tx_chars(_port, reinterpret_cast<const char*>(data), batch);
        }
        if (written < 0) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        if (written > 0) return static_cast<size_t>(written);
        if (bus::remainingTimeout(started_ms, timeout_ms, runtime::millis()) == 0) break;
        runtime::delayMs(1);
    } while (bus::remainingTimeout(started_ms, timeout_ms, runtime::millis()) != 0);
    return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
}

result_t<size_t> Bus_espidf::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    auto converted_ticks = impl_espidf::ticks(timeout_ms);
    if (!converted_ticks.has_value()) {
        return lhal::v2::make_unexpected(converted_ticks.error());
    }
    const int rd = impl_espidf::readAvailable(_port, buf, len, *converted_ticks);
    if (rd < 0) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    return static_cast<size_t>(rd);
}

result_t<size_t> Bus_espidf::rawReadableBytes()
{
    size_t size = 0;
    auto mapped = impl_espidf::mapEspErr(::uart_get_buffered_data_len(_port, &size));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    return size;
}

result_t<size_t> Bus_espidf::writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                          size_t len)
{
    auto result = Bus_streaming::writeBackend(context, src, len);
    return result;
}

result_t<size_t> Bus_espidf::readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst,
                                         size_t len)
{
    return Bus_streaming::readBackend(context, dst, len);
}

result_t<size_t> Bus_espidf::readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    return Bus_streaming::readableBytesBackend(context);
}

}  // namespace lhal::v2::uart

#endif

#endif
