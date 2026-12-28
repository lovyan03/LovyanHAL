// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SPI_HPP

#include "../../detail/espidf_version.hpp"
#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/hal_backend.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/memory/allocator.hpp"
#include "../../../../../hal/spi/spi.hpp"

namespace lhal::v2::spi::detail_espidf_spi {

// Primitive-only mapping seam kept outside the ESP_PLATFORM guard so native
// tests can fix the controller/host boundary without faking the ESP-IDF driver.
constexpr bool hostOrdinalForController(int8_t controller, uint8_t controller_count, int first_host, int& host)
{
    if (controller < 0 || static_cast<uint8_t>(controller) >= controller_count) {
        return false;
    }
    host = first_host + controller;
    return true;
}

constexpr bool controllerForHostOrdinal(int host, uint8_t controller_count, int first_host, int8_t& controller)
{
    const int index = host - first_host;
    if (index < 0 || index >= static_cast<int>(controller_count)) {
        return false;
    }
    controller = static_cast<int8_t>(index);
    return true;
}

constexpr bool slaveHostOrdinal(int8_t controller, uint8_t controller_count, int first_host, int& host)
{
    if (controller == -1) {
        if (controller_count == 0) {
            return false;
        }
        host = first_host;
        return true;
    }
    return hostOrdinalForController(controller, controller_count, first_host, host);
}

struct ReleaseDriverResult {
    error::error_t error;
    bool bus_released;
};

template <typename RemoveDevice, typename FreeBus>
ReleaseDriverResult releaseDriver(bool owns_bus, bool bus_free_releases_on_error, RemoveDevice remove_device,
                                  FreeBus free_bus)
{
    auto err = remove_device();
    if (error::isError(err)) {
        return {err, false};
    }
    if (owns_bus) {
        err = free_bus();
        if (error::isError(err)) {
            if (!bus_free_releases_on_error) {
                return {err, false};
            }
            // Arduino-core 2.x's embedded ESP-IDF 4.4 frees the bus even when
            // a registered destroy callback fails. Report completion so the
            // facade does not retain an already-freed backend.
            return {error::error_t::OK, true};
        }
    }
    return {error::error_t::OK, owns_bus};
}

}  // namespace lhal::v2::spi::detail_espidf_spi

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER

#include "chunk_pump.hpp"

#include <cstddef>
#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>

namespace lhal::v2::spi {

// Silicon budget for general-purpose SPI on this SoC. SOC_SPI_PERIPH_NUM counts
// every SPI peripheral including SPI1 (the flash/PSRAM controller), which is not
// a general-purpose host, so the pool budget excludes it (classic ESP32:
// SOC_SPI_PERIPH_NUM = 3 -> SPI2 + SPI3 = 2). When the headers do not expose the
// macro a conservative 2 is used.
inline uint8_t hardwareControllerCountForSPI(void)
{
#if defined(SOC_SPI_PERIPH_NUM)
    return SOC_SPI_PERIPH_NUM > 1 ? static_cast<uint8_t>(SOC_SPI_PERIPH_NUM - 1) : 1;
#else
    return 2;
#endif
}

namespace detail_espidf_spi {

inline bool hostForController(int8_t controller, ::spi_host_device_t& host)
{
    int ordinal = 0;
    if (!hostOrdinalForController(controller, hardwareControllerCountForSPI(), static_cast<int>(SPI2_HOST), ordinal)) {
        return false;
    }
    host = static_cast<::spi_host_device_t>(ordinal);
    return true;
}

inline bool controllerForHost(::spi_host_device_t host, int8_t& controller)
{
    return controllerForHostOrdinal(static_cast<int>(host), hardwareControllerCountForSPI(),
                                    static_cast<int>(SPI2_HOST), controller);
}

inline bool hostForSlaveController(int8_t controller, ::spi_host_device_t& host)
{
    int ordinal = 0;
    if (!slaveHostOrdinal(controller, hardwareControllerCountForSPI(), static_cast<int>(SPI2_HOST), ordinal)) {
        return false;
    }
    host = static_cast<::spi_host_device_t>(ordinal);
    return true;
}

}  // namespace detail_espidf_spi

namespace detail_espidf_spi {

// Hardware backend factory helper parameterized by backend type so the
// variant-selected concrete bus (Bus_espidf or a platform subclass such as
// Bus_esp32) is chosen by the single makeHardwareBackendForSPI() definition
// included after the variant scan completes.
template <typename BusT>
inline spi::IBus* makeHardwareBackendForSPIImpl(const bus::LocalResourceContext& resources,
                                                const spi::LogicalBusConfig& logical, int8_t controller)
{
    ::spi_host_device_t host;
    if (!hostForController(controller, host)) {
        return nullptr;
    }
    auto* backend = new (std::nothrow) BusT();
    if (backend == nullptr) {
        return nullptr;
    }
    backend->bindLocalResources(resources);
    IBusConfig cfg;
    cfg.pin_clk  = logical.pin_clk;
    cfg.pin_mosi = logical.pin_mosi;
    cfg.pin_miso = logical.pin_miso;
    cfg.pin_d2   = logical.pin_d2;
    cfg.pin_d3   = logical.pin_d3;
    auto r       = backend->initBackend(cfg, host);
    if (!r.has_value()) {
        delete backend;
        return nullptr;
    }
    return backend;
}

}  // namespace detail_espidf_spi

// ESP-IDF SPI master bus. CS and D/C are managed by LHAL so the shared
// MasterAccessor transaction semantics match the Arduino and software
// variants. Driver-generation differences stay behind detail/espidf_version.hpp
// and backend includes.
class Bus_espidf : public spi::IBus {
public:
    ~Bus_espidf() override;

    result_t<void> init(const IBusConfig& config);
    result_t<void> close(void)
    {
        return bus::IBus::close();
    }

    // This backend drives a dedicated ESP-IDF SPI host. The controller
    // pool assigns the host through the provider-private init helper; the
    // query API reports it as a zero-based controller index so the resolver's
    // incumbency check and a holder watching for a downgrade both see the live
    // state. The index axis is the generic-host axis (SPI2_HOST -> 0,
    // SPI3_HOST -> 1), excluding SPI1 (flash), to match the budget reported by
    // hardwareControllerCountForSPI().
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
        int8_t controller = -1;
        return detail_espidf_spi::controllerForHost(_host, controller) ? controller : -1;
    }
    uint32_t maxFrequency(void) const override
    {
        // ESP32-family SPI master peripheral ceiling (80 MHz). Declares the
        // capability so a holder can notice a drop after a downgrade to
        // software, without depending on a SoC-specific macro.
        return 80000000u;
    }
    bus::BusCapabilities capabilities(void) const override
    {
        const bool has_mosi = _config.pin_mosi >= 0;
        const bool has_miso = _config.pin_miso >= 0;
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit, has_mosi)
            .enable(bus::BusFeature::Receive, has_miso || has_mosi)
            .enable(bus::BusFeature::FullDuplex, has_mosi && has_miso)
            // A MOSI-shared receive is chosen per device (DataPath::HalfDuplexSharedMosi),
            // so a bus that also wires MISO still offers it.
            .enable(bus::BusFeature::MosiSharedRx, has_mosi)
            .build();
    }

    ::spi_host_device_t nativeHost() const
    {
        return _host;
    }
    /*! @brief The SDK device of the most recent Access (nullptr before the first Access).

        A different access configuration recreates the device when the next
        Access begins, so do not keep the handle across Accesses.
        While an Access that may wait without bound is open, this bus holds
        the SDK bus with `spi_device_acquire_bus()` on this device. Do not
        acquire it yourself and then open an Access on this bus: the second
        acquisition never returns. */
    ::spi_device_handle_t nativeDevice() const
    {
        return _device;
    }

protected:
    bool supportsDeferredTx() const override
    {
        return _config.pin_mosi >= 0;
    }

    virtual bus::CloseOutcome teardownBackend(void);
    bus::CloseOutcome closeBackend(void) override
    {
        return teardownBackend();
    }
    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<void> recoverAccessBackend(const bus::OperationRuntime& runtime) override;
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override;
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<bool> waitTransferStepBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;

    // Minimal seams for derived platform backends (e.g. Bus_esp32) so they
    // share single Access/CS/SDK-bus ownership without duplicating Bus_espidf.
    static constexpr uint8_t kAccessUnsupportedFixed = 1u << 0;
    static constexpr uint8_t kAccessMultiLaneDefault = 1u << 1;
    static constexpr uint8_t kAccessNoMosi           = 1u << 2;
    static constexpr uint8_t kAccessNoRx             = 1u << 3;
    static constexpr uint8_t kBusLaneDual            = 1u << 0;
    static constexpr uint8_t kBusLaneQuad            = 1u << 1;

    bool sdkBusHeld() const
    {
        return _sdk_bus_held;
    }
    bool transactionActive() const
    {
        return _transaction_active;
    }
    bool advancingTransfer() const
    {
        return _advancing_transfer;
    }
    bool& advancingTransferRef()
    {
        return _advancing_transfer;
    }
    types::gpio_number_t accessDcPin() const
    {
        return _access_dc_pin;
    }
    bool accessDcConfigured() const
    {
        return _access_dc_configured;
    }
    uint8_t accessUnsupportedFlags() const
    {
        return _access_unsupported_flags;
    }
    size_t maxZeroCopyChunk() const
    {
        return _max_zero_copy_chunk;
    }
    bool transferCleared() const
    {
        return _transferCleared();
    }
    bool sdkQueuedEmpty() const
    {
        return _queued_count == 0;
    }
    bus::IAccessor* transferOwner() const
    {
        return _transfer_owner;
    }
    void setTransferOwner(bus::IAccessor* owner)
    {
        _transfer_owner = owner;
    }
    void setTransferTotalsTx(size_t tx)
    {
        _transfer_totals.tx = tx;
    }
    void addTransferTotalsTx(size_t tx)
    {
        _transfer_totals.tx += tx;
    }
    bus::TransferTotals transferTotals() const
    {
        return _transfer_totals;
    }
    void clearTransferTotals()
    {
        _transfer_totals.clear();
    }
    void failTransfer(error::error_t err)
    {
        _failTransfer(err);
    }
    void clearTransfer()
    {
        _clearTransfer();
    }
    result_t<void> takeTransferResult()
    {
        return _takeTransferResult();
    }
    result_t<bool> ensureSdkDevice(const spi::MasterAccessConfig& cfg)
    {
        return ensureDevice(cfg);
    }
    bool deviceMatches(const spi::MasterAccessConfig& cfg) const
    {
        return _device != nullptr && _device_freq == cfg.freq && _device_mode == cfg.spi_mode &&
               _device_order == cfg.bit_order && _device_data_path == cfg.data_path;
    }
    result_t<void> restoreSdkBusHold()
    {
        if (_device != nullptr && !_sdk_bus_held) {
            const auto err = ::spi_device_acquire_bus(_device, portMAX_DELAY);
            if (err != ESP_OK) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            _sdk_bus_held = true;
        }
        return {};
    }
    void markAbandonedDma()
    {
        _abandoned_dma = true;
    }
    bool abandonedDma() const
    {
        return _abandoned_dma;
    }

private:
    result_t<void> initBackend(const IBusConfig& config, ::spi_host_device_t host);
    template <typename BusT>
    friend spi::IBus* detail_espidf_spi::makeHardwareBackendForSPIImpl(const bus::LocalResourceContext&,
                                                                       const spi::LogicalBusConfig&, int8_t);
    result_t<void> resetForInitialization(void);
    result_t<void> _fillQueue(bool polling = false);
    result_t<bool> _collectChunk(TickType_t wait);
    result_t<void> _advanceTransfer();
    result_t<void> _finishTransfer();
    result_t<void> _takeTransferResult();
    void _failTransfer(error::error_t err);
    void _clearTransfer();
    // Nothing queued and no byte left to stage: _finishTransfer() has nothing to drain.
    bool _transferIdle() const
    {
        return _queued_count == 0 && _tx_remaining == 0 && _rx_remaining == 0;
    }
    // Idle and no transfer state left: exactly what _clearTransfer() leaves.
    // A transfer sets its owner together with its Source and Sink, and its
    // totals only grow while it has chunks to stage; both are reset only by
    // _clearTransfer(), which every caller runs with an empty queue. An
    // error is recorded only with the failed flag, which only
    // _clearTransfer() resets. So no owner and no failure also mean no
    // Source, Sink, totals or error, and _takeTransferResult() followed by
    // _clearTransfer() would change nothing.
    bool _transferCleared() const
    {
        return _transferIdle() && _transfer_owner == nullptr && !_transfer_failed;
    }
    // true = the device was (re)created (SCK idle level may need settling).
    result_t<bool> ensureDevice(const spi::MasterAccessConfig& cfg);
    result_t<void> removeDevice(void);
    // Gives back the SDK bus held for the current Access (no-op if not held).
    void _releaseSdkBus(void);
    result_t<void> _setPinOutputCached(types::gpio_number_t pin, bool level);
    // Restores a D/C pin shared with MISO back to High-Z input before releasing
    // the SDK bus so other host devices (e.g. sdspi) can read MISO.
    void _releaseSharedMisoDc();

    ::spi_host_device_t _host     = SPI2_HOST;
    ::spi_device_handle_t _device = nullptr;
    // Bitmask of GPIO pins already switched to output via gpio_config() on this
    // bus instance; avoids repeating gpio_config() on every beginOperationBackend().
    // Contract: CS/DC pins managed by this bus must not be reconfigured to
    // non-output modes externally while the bus stays open (reset on teardown).
    uint64_t _configured_out_pins = 0u;
    // The CS pin the last begin selected, an output in _configured_out_pins
    // (-1 = none; a negative CS pin is left alone either way). Reset with it.
    types::gpio_number_t _ready_cs_pin  = -1;
    bool _owns_bus                      = false;
    bool _transaction_active            = false;
    types::gpio_number_t _active_cs_pin = -1;
    uint32_t _device_freq               = 0;
    size_t _polling_max_bytes           = 0;
    Mode _device_mode                   = Mode::Mode0;
    BitOrder _device_order              = BitOrder::MsbFirst;
    spi::DataPath _device_data_path     = spi::DataPath::FullDuplex;
    bool _device_used_interrupts        = false;
    // The SDK bus is held from beginOperationBackend to the end of the
    // Access (only when the Access may wait without bound).
    bool _sdk_bus_held = false;
    // Per-Access state computed by beginOperationBackend() from the access
    // configuration and bus pins, valid for the open Access only:
    // - _access_dc_pin: resolved D/C pin (-1 = none)
    // - _access_dc_configured: whether begin made it a configured output
    // - _access_unsupported_flags: bitmask of static UNSUPPORTED conditions
    //   for transferBackend() (0 when the Access has single-lane defaults,
    //   usable MOSI/MISO and a valid D/C pin if DcMode::Pin).
    // Pin availability flags fixed at initBackend() (kAccessNoMosi | kAccessNoRx).
    uint8_t _bus_pin_flags              = 0u;
    uint8_t _bus_lane_caps              = 0u;
    uint32_t _transfer_data_flags       = 0u;
    types::gpio_number_t _access_dc_pin = -1;
    bool _access_dc_configured          = false;
    uint8_t _access_unsupported_flags   = 0u;
    // Set by a derived backend when direct DMA could not be quiesced during
    // destruction; prevents base teardown/re-init from blocking on SDK
    // queues, toggling CS, removing the device, or freeing the shared host.
    bool _abandoned_dma = false;

    // Up to kDmaSlotCount zero-copy TX DMA leases may be queued concurrently;
    // bounce-staged chunks stay bounded to 2 in-flight slots. A full-duplex
    // chunk borrows a second slot's bounce for RX and keeps the Sink's single
    // outstanding lend. TX-only DMA-capable runs pass the source pointer
    // through with no bounce and can therefore use larger zero-copy DMA chunks
    // up to kMaxZeroCopyChunk (32767 & ~63 = 32704: strictly below the 18-bit
    // length field boundary).
    static constexpr size_t kMaxDmaChunk      = 1280;
    static constexpr size_t kMaxZeroCopyChunk = 32704;
    static constexpr size_t kDmaSlotCount     = 6;
    struct DmaSlot {
        ::spi_transaction_t transaction{};
        espidf_detail::DataChunk chunk{};
        void* bounce_buf       = nullptr;
        size_t bounce_capacity = 0;
        data::detail::DmaLease lease{};
        data::Source* lease_source = nullptr;
        // Storage of a lease the Source gave up after a failed transfer.
        data::detail::DetachedDmaStorage detached{};
    };
    // The driver keeps pointers to these descriptors until it returns them.
    // They live in their own internal DMA-capable allocation so that a bus
    // destroyed with descriptors still queued can leave them, and every
    // buffer they reference, to the driver.
    struct DmaSlots {
        DmaSlot slots[kDmaSlotCount];
        // Set only when the bus leaves queued descriptors to the driver:
        // keeps the pool behind their bounce buffers allocated after the
        // resource domain is gone. Detached runs carry their own owner.
        memory::AllocatorRef bounce_owner;
    };
    struct DmaSlotsDeleter {
        void operator()(DmaSlots* slots) const;
    };
    void _completeChunk(const DmaSlot& slot);
    void _releaseSlot(size_t index, bool commit_lease);
    void _detachLeases();
    result_t<void> _waitForBuffers();
    memory::Allocator& _bounceAllocator() const;

    // Allocated by the first Access and kept for the bus lifetime. Bounce
    // storage comes from the bus's resource domain and DMA leases from the
    // Source. Only fallback bounce storage is cached across transactions.
    std::unique_ptr<DmaSlots, DmaSlotsDeleter> _dma_slots;
    size_t _max_dma_chunk          = kMaxDmaChunk;
    size_t _max_zero_copy_chunk    = kMaxDmaChunk;
    size_t _queue_head             = 0;
    size_t _queued_count           = 0;
    data::Source* _transfer_src    = nullptr;
    data::Sink* _transfer_dst      = nullptr;
    size_t _tx_remaining           = 0;
    size_t _rx_remaining           = 0;
    bool _sequential               = false;
    bool _advancing_transfer       = false;
    bool _transfer_failed          = false;
    error::error_t _transfer_error = error::error_t::OK;
    bus::TransferTotals _transfer_totals{};
    bus::IAccessor* _transfer_owner = nullptr;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_espidf(const bus::LocalResourceContext& resources,
                                                                  const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_espidf, IBusConfig>(resources, config);
}

// hardware backend factory. Forward-declared here; the single definition lives
// in hardware_factory.hpp and is included after variant scanning completes so
// LHAL_V2_SELECTED_VARIANT_SPI selects either Bus_espidf or a platform
// subclass (e.g. Bus_esp32). HalCore wires this into spi::BusView when this
// variant provides hardware SPI (LHAL_DETAIL_SPI_HAS_HARDWARE_BACKEND_ below).
inline spi::IBus* makeHardwareBackendForSPI(const bus::LocalResourceContext& resources,
                                            const spi::LogicalBusConfig& logical, int8_t controller);

// Tells HalCore that this build has a poolable hardware SPI backend, so the
// SPI BusView is wired with the hardware factory + controller pool.
#define LHAL_DETAIL_SPI_HAS_HARDWARE_BACKEND_ 1

}  // namespace lhal::v2::spi

#endif

#endif
