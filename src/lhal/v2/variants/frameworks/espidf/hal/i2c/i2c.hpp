// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_I2C_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_I2C_HPP

#include "../../detail/espidf_version.hpp"
#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/hal_backend.hpp"
#include "../../../../../hal/bus/local_backend.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/i2c/i2c.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER

#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
#include <driver/i2c_master.h>
#elif LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
#include <driver/i2c.h>
#endif

// LP_I2C pool support: IOMUX pad macros for the fixed-pin chips (C5/C6) and
// the RTC/LP GPIO membership check for the matrix chip (P4).
// Both are guarded by __has_include rather than a chip list, matching the
// codebase's existing optional-dependency convention (see
// espidf/hal/i2c/slave.hpp).
#if LHAL_ESPIDF_I2C_LP_POOL
#if __has_include(<hal/i2c_ll.h>)
#include <hal/i2c_ll.h>
#endif
#if __has_include(<driver/rtc_io.h>)
#include <driver/rtc_io.h>
#endif
#endif

namespace lhal::v2::i2c {

#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
namespace detail_espidf_i2c {
// ESP-IDF gen5 documents -1 as automatic selection among free HP ports.
inline constexpr int8_t kPortableControllerAuto = -1;
}  // namespace detail_espidf_i2c

/*! @brief Caller-owned ESP-IDF v5 master-bus handle. */
struct NativeMasterBus {
    ::i2c_master_bus_handle_t value = nullptr;

    constexpr explicit NativeMasterBus(::i2c_master_bus_handle_t handle) : value{handle}
    {
    }
};
#endif

#if LHAL_ESPIDF_I2C_LP_POOL
// True once `controller` is an LP_I2C port index. ESP-IDF numbers LP
// instances after all HP instances in the combined SOC_I2C_NUM count (see
// hardwareControllerCountForI2C below), so a simple threshold suffices.
inline bool isLowPowerControllerForI2C(int8_t controller)
{
    return controller >= static_cast<int8_t>(SOC_HP_I2C_NUM);
}
#endif

// ESP-IDF I2C bus. The public Bus_espidf type is stable inside the espidf
// variant; ESP-IDF driver generation differences live in gen4/gen5 backend
// implementations selected by detail/espidf_version.hpp.
class Bus_espidf : public i2c::IBus {
public:
    ~Bus_espidf() override
    {
        (void)teardownBackend();
    }

    result_t<void> init(const IBusConfig& config);
    result_t<void> close(void)
    {
        return bus::IBus::close();
    }

    // This backend drives a dedicated ESP-IDF I2C peripheral. The
    // controller pool assigns the port through the provider-private init
    // helper; the query API reports it so the resolver's incumbency check and a
    // holder watching for a downgrade both see the live state.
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
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
        return static_cast<int8_t>(_controller_port);
#else
        return static_cast<int8_t>(_port);
#endif
    }
    uint32_t maxFrequency(void) const override
    {
#if LHAL_ESPIDF_I2C_LP_POOL
        if (isLowPowerControllerForI2C(controllerId())) {
            // Hardware measurement on an LP_I2C-capable chip: LP_I2C
            // sustains 400 kHz (probe/read/write all verified). Still
            // respect a LOWER fail-safe ceiling if one is configured (see
            // master_clock_limit.hpp; 0 there means "no declared ceiling").
            constexpr uint32_t kLpMeasuredMaxHz = 400000u;
            if (LHAL_CONFIG_I2C_MASTER_MAX_CLOCK_HZ != 0 && LHAL_CONFIG_I2C_MASTER_MAX_CLOCK_HZ < kLpMeasuredMaxHz) {
                return LHAL_CONFIG_I2C_MASTER_MAX_CLOCK_HZ;
            }
            return kLpMeasuredMaxHz;
        }
#endif
        // The fail-safe master ceiling (master_clock_limit.hpp). 0 there means
        // "no declared ceiling", which matches the base default.
        return LHAL_CONFIG_I2C_MASTER_MAX_CLOCK_HZ;
    }
    result_t<bus::WaitFor> maxStallLimit() const override;

    bus::BusCapabilities capabilities(void) const override
    {
        auto builder = bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()};
        builder.enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit)
            .enable(bus::BusFeature::Receive)
            .enable(bus::BusFeature::MasterProbe);
#if !LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
        builder.enable(bus::BusFeature::MasterStallLimitConfigurable, maxStallLimit().has_value());
#elif LHAL_DETAIL_ESPIDF_VERSION_HAS_I2C_DEVICE_SCL_WAIT_(ESP_IDF_VERSION)
        builder.enable(bus::BusFeature::MasterStallLimitConfigurable, _stall_source_hz != 0);
#endif
#if LHAL_ESPIDF_I2C_LP_POOL
        builder.enable(bus::BusFeature::LowPowerBackend, isLowPowerControllerForI2C(controllerId()));
#endif
        return builder.build();
    }

#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
    result_t<void> adoptBorrowedNative(::i2c_master_bus_handle_t bus_handle, const IBusConfig& config);
    ::i2c_master_bus_handle_t nativeHandle() const
    {
        return _bus_handle;
    }
#endif
#if !LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 && LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
    ::i2c_port_t nativePort() const
    {
        return _port;
    }
#endif

protected:
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 || LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
    result_t<void> recoverAccessBackend(const bus::OperationRuntime& runtime) override;
#endif
    // Tier-C (contiguous) implementation of the staged backend seam: the
    // base drains Source/Sink, stages fragments, and hands whole spans
    // over (see spec/design/i2c.md §backend 実装 seam). Totals come from
    // the base seam; this backend keeps no transfer bookkeeping of its own.
    result_t<void> transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                             const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                             data::ConstDataSpan tx, data::DataSpan rx) override;
    bool splitPrefixSupportedBackend(void) const override;
    bus::CloseOutcome closeBackend(void) override
    {
        return teardownBackend();
    }

private:
    bus::CloseOutcome teardownBackend(void);
    friend i2c::IBus* makeHardwareBackendForI2C(const bus::LocalResourceContext&, const i2c::LogicalBusConfig&, int8_t);
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
    result_t<void> initBackend(const IBusConfig& config, int8_t controller, bool recovering = false);
    error::error_t attachBorrowedNative(::i2c_master_bus_handle_t bus_handle);
    result_t<void> ensureDevice(const i2c::MasterAccessConfig& cfg, uint32_t scl_wait_us);
    result_t<void> removeDevice(void);
    result_t<void> recoverBusAfterWireFault(error::error_t mapped);
    bool linesIdle() const;
    result_t<void> waitLinesIdle();
    result_t<void> confirmBusIdle();
    result_t<void> settleAfterReset();

    ::i2c_master_bus_handle_t _bus_handle = nullptr;
    ::i2c_master_dev_handle_t _dev_handle = nullptr;
    bool _owns_bus                        = false;
    // This instance holds _controller_port in the shared master/slave port ledger.
    bool _port_claimed = false;
    // A read did not finish, and the driver may still hold its position.
    bool _read_unfinished = false;
    // Wire-fault recovery released the bus but could not rebuild it (e.g.
    // transient NO_MEM). The next Access retries the rebuild before I/O.
    int8_t _rebuild_port       = -1;
    uint16_t _dev_addr         = 0;
    uint32_t _dev_freq         = 0;
    uint32_t _dev_scl_wait_us  = 0;
    uint32_t _stall_source_hz  = 0;
    bool _dev_address_is_10bit = false;
    // The configured port (gen5 takes it via i2c_master_bus_config_t but keeps
    // no member); cached so controllerId() reports the pool's assignment.
    int _controller_port = -1;
#elif LHAL_ESPIDF_I2C_HAS_MASTER_GEN4
    result_t<void> initBackend(const IBusConfig& config, int8_t controller, bool recovering = false);
    bool linesIdle() const;
    result_t<void> confirmBusIdle();
    result_t<void> recoverBusAfterWireFault();
    ::i2c_port_t _port = I2C_NUM_0;
    bool _installed    = false;
    // This instance holds _port in the shared master/slave port ledger.
    bool _port_claimed    = false;
    bool _rebuild_pending = false;
    // Last frequency pushed through i2c_param_config; skips the
    // re-config on every transfer when unchanged (0 = none applied).
    uint32_t _applied_freq        = 0;
    uint32_t _applied_scl_timeout = 0;
#endif
#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
#endif
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_espidf(const bus::LocalResourceContext& resources,
                                                                  const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_espidf, IBusConfig>(resources, config);
}

// hardware backend factory. Builds a Bus_espidf for a logical
// request, binding the leased controller index to the ESP-IDF I2C port. This is
// the only code that knows about the ESP-IDF controller number, so the
// kind-generic BusView / pool stay variant-agnostic. HalCore wires this into
// i2c::BusView when this variant provides hardware I2C
// (LHAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_ below).
inline i2c::IBus* makeHardwareBackendForI2C(const bus::LocalResourceContext& resources,
                                            const i2c::LogicalBusConfig& logical, int8_t controller)
{
    auto* backend = new (std::nothrow) Bus_espidf();
    if (backend == nullptr) {
        return nullptr;
    }
    backend->bindLocalResources(resources);
    IBusConfig cfg;
    cfg.pin_scl = logical.pin_scl;
    cfg.pin_sda = logical.pin_sda;
    auto r      = backend->initBackend(cfg, controller);
    if (!r.has_value()) {
        delete backend;
        return nullptr;
    }
    return backend;
}

// Silicon budget for I2C on this SoC. On chips with an LP_I2C (C5/C6/P4),
// SOC_I2C_NUM counts HP+LP combined. When the LP pool is active
// (LHAL_ESPIDF_I2C_LP_POOL) the full combined count IS the silicon budget:
// the LP instance is opt-in-only (see controllerTopologyForI2C below), so
// the eligibility filter -- not a smaller capacity -- keeps automatic
// allocation off it. When the LP pool is NOT active (older IDF, or
// gen4/legacy), the pool must only ever hand out HP controllers: LP_I2C is
// master-only, pin-fixed, and needs an LP clock source, so it cannot serve
// an arbitrary-pin request (ESP-IDF's own port auto-select skips it for the
// same reason) -- SOC_HP_I2C_NUM is the HP-only count on those chips; older
// targets/IDF versions expose only SOC_I2C_NUM, which there means HP count.
inline uint8_t hardwareControllerCountForI2C(void)
{
#if LHAL_ESPIDF_I2C_LP_POOL
    return static_cast<uint8_t>(SOC_I2C_NUM);
#elif defined(SOC_HP_I2C_NUM)
    return static_cast<uint8_t>(SOC_HP_I2C_NUM);
#elif defined(SOC_I2C_NUM)
    return static_cast<uint8_t>(SOC_I2C_NUM);
#else
    return 2;
#endif
}

#if LHAL_ESPIDF_I2C_LP_POOL

// Per-controller capability bitmask: every HP controller offers plain
// HARDWARE; the LP_I2C instance additionally offers the opt-in LOW_POWER
// bit, so it never lands under a plain requireHardware()/automatic()
// request (see IAllocationKind::optInCaps).
inline types::backend_caps_t hardwareControllerCapsForI2C(int8_t controller)
{
    return isLowPowerControllerForI2C(controller) ? (caps::HARDWARE | caps::LOW_POWER) : caps::HARDWARE;
}

#if !defined(SOC_LP_GPIO_MATRIX_SUPPORTED) || !SOC_LP_GPIO_MATRIX_SUPPORTED

// Fixed-pin LP_I2C target (C5/C6, a single-element pin domain): the LP
// instance's SDA/SCL are hard-wired to one IOMUX pad pair -- there is no LP
// GPIO matrix to route through.
inline result_t<void> completeLogicalForI2C(LogicalBusConfig& cfg)
{
    if ((cfg.intent.require & caps::LOW_POWER) == 0) {
        // Only requireLowPower() triggers pin auto-fill. A plain
        // preferLowPower() may still fall back to a plain hardware
        // controller at commit time, but this identity is fixed NOW (before
        // that fallback is decided), so filling it in here would be wrong
        // for the fallback case.
        return {};
    }
#if defined(LP_I2C_SDA_IOMUX_PAD) && defined(LP_I2C_SCL_IOMUX_PAD)
    if (cfg.pin_scl < 0 && cfg.pin_sda < 0) {
        cfg.pin_scl = LP_I2C_SCL_IOMUX_PAD;
        cfg.pin_sda = LP_I2C_SDA_IOMUX_PAD;
        return {};
    }
    if (cfg.pin_scl != LP_I2C_SCL_IOMUX_PAD || cfg.pin_sda != LP_I2C_SDA_IOMUX_PAD) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#endif
    return {};
}

inline bool pinsAllowedForI2C(const LogicalBusConfig& cfg, int8_t controller)
{
    if (!isLowPowerControllerForI2C(controller)) {
        return true;
    }
#if defined(LP_I2C_SDA_IOMUX_PAD) && defined(LP_I2C_SCL_IOMUX_PAD)
    return cfg.pin_scl == LP_I2C_SCL_IOMUX_PAD && cfg.pin_sda == LP_I2C_SDA_IOMUX_PAD;
#else
    // hal/i2c_ll.h was not available at compile time (unexpected: every
    // chip that defines SOC_LP_I2C_SUPPORTED without the GPIO matrix ships
    // these pads) -- fail closed rather than silently accepting any wiring.
    (void)cfg;
    return false;
#endif
}

#else  // SOC_LP_GPIO_MATRIX_SUPPORTED: matrix chip (P4)

// GPIO-matrix LP_I2C target (P4, a multi-element pin domain): SDA/SCL may be
// any RTC/LP GPIO, so there is nothing to auto-fill -- only membership is
// enforced. The logical acquire path rejects any pins still omitted before
// creating the bus identity.
inline result_t<void> completeLogicalForI2C(LogicalBusConfig& cfg)
{
    if ((cfg.intent.require & caps::LOW_POWER) == 0) {
        return {};
    }
    if (cfg.pin_scl < 0 || cfg.pin_sda < 0) {
        return {};
    }
#if __has_include(<driver/rtc_io.h>)
    if (!::rtc_gpio_is_valid_gpio(static_cast<::gpio_num_t>(cfg.pin_scl)) ||
        !::rtc_gpio_is_valid_gpio(static_cast<::gpio_num_t>(cfg.pin_sda))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#endif
    return {};
}

inline bool pinsAllowedForI2C(const LogicalBusConfig& cfg, int8_t controller)
{
    if (!isLowPowerControllerForI2C(controller)) {
        return true;
    }
#if __has_include(<driver/rtc_io.h>)
    return ::rtc_gpio_is_valid_gpio(static_cast<::gpio_num_t>(cfg.pin_scl)) &&
           ::rtc_gpio_is_valid_gpio(static_cast<::gpio_num_t>(cfg.pin_sda));
#else
    // driver/rtc_io.h was not available at compile time (unexpected: it
    // ships with esp_driver_gpio, an LHAL dependency on every target) --
    // fail closed rather than silently accepting any wiring.
    (void)cfg;
    return false;
#endif
}

#endif  // SOC_LP_GPIO_MATRIX_SUPPORTED

// Non-uniform controller topology: wires the LP_I2C caps / opt-in bit /
// pin-domain hooks above into the shared `LocalKindAdapter<BusTraits>`.
inline bus::LocalKindAdapter<i2c::BusTraits>::Topology controllerTopologyForI2C(void)
{
    bus::LocalKindAdapter<i2c::BusTraits>::Topology topo;
    topo.controller_caps = &hardwareControllerCapsForI2C;
    topo.opt_in          = caps::LOW_POWER;
    topo.pins_allowed    = &pinsAllowedForI2C;
    return topo;
}

#else  // !LHAL_ESPIDF_I2C_LP_POOL

// No LP pool on this build (older IDF, gen4/legacy, or no LP_I2C on this
// SoC): the default Topology{} reproduces the original uniform behaviour
// exactly (see LocalKindAdapter<Traits>::Topology).
inline bus::LocalKindAdapter<i2c::BusTraits>::Topology controllerTopologyForI2C(void)
{
    return {};
}

#endif  // LHAL_ESPIDF_I2C_LP_POOL

// Tells HalCore that this build has a poolable hardware I2C backend, so the
// I2C BusView is wired with the hardware factory + controller pool.
#define LHAL_DETAIL_I2C_HAS_HARDWARE_BACKEND_ 1

#if LHAL_ESPIDF_I2C_HAS_MASTER_GEN5
template <>
struct NativeProvider<native::Borrowed<NativeMasterBus>> {
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&,
                                                 native::Borrowed<NativeMasterBus>, bool* created = nullptr);
};
#endif

}  // namespace lhal::v2::i2c

#endif

#endif
