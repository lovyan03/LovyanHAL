// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_HPP

// SPI master backend for standalone Raspberry Pi Pico SDK (RP2040 / RP2350).
// Uses one polling-driven TX DMA channel per bus (no interrupts, no core 1)
// and falls back to synchronous FIFO transfers for RX, full-duplex, short TX,
// and non-leaseable Sources.
// Authoritative spec: spec/design/spi.md, spec/design/variants.md.

#include "../../../../../hal/bus/bus.hpp"
#include "../../../../../hal/bus/portable_factory.hpp"
#include "../../../../../hal/spi/spi.hpp"

#if LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/spi.h>

namespace lhal::v2::spi {

// Change the system or peripheral clock only while no Access is open: the
// divider is checked when an Access begins.
class Bus_picosdk : public spi::IBus {
public:
    // Minimum TX-only payload length to use DMA instead of synchronous FIFO
    // polling. Heuristic placeholder — not measured on RP2040/RP2350 hardware yet.
    static constexpr size_t kMinDmaTxBytes = 32;

    ~Bus_picosdk() override
    {
        (void)teardown();
    }

    result_t<void> close(void)
    {
        return spi::IBus::close();
    }

    result_t<void> init(const IBusConfig& config);

    /*! @brief Controller identity for portable acquire: prevents opening the
               same hardware SPI peripheral (spi0 / spi1) twice with different pins. */
    static bus::NativeIdentity portableNativeIdentity(const IBusConfig& config);

    types::backend_kind_t backendKind(void) const override
    {
        return types::backend_kind_t::Hardware;
    }

    const char* backendName(void) const override
    {
        return "picosdk";
    }

    int8_t controllerId(void) const override
    {
        return _spi_index;
    }

    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::MasterTransfer)
            .enable(bus::BusFeature::Transmit, _config.pin_mosi >= 0)
            .enable(bus::BusFeature::Receive, _config.pin_miso >= 0)
            .enable(bus::BusFeature::FullDuplex, _config.pin_mosi >= 0 && _config.pin_miso >= 0)
            .build();
    }

    ::spi_inst_t* nativeHandle(void) const
    {
        return _spi;
    }

protected:
    bool supportsDeferredTx(void) const override
    {
        return true;
    }

    bus::CloseOutcome closeBackend(void) override;
    result_t<void> recoverAccessBackend(const bus::OperationRuntime& runtime) override;
    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* src, size_t tx_len, data::Sink* dst,
                                   size_t rx_len) override;
    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    // Never fails: a DMA channel that has stopped has let go of the Source, so
    // the caller has no reason to give the Access up with a lease in flight.
    result_t<bool> deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;
    result_t<bool> waitTransferStepBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override;

private:
    result_t<void> teardown(void);
    void _abandonTransfer(void);
    void _abortDmaAndDrain(void);
    void _waitHalfPeriod(void) const;
    void _setDc(types::gpio_number_t dc_pin, int8_t level);
    void _releaseCs(void);
    void _settleClockIdle(bool idle_high);
    void _drainSpiBlocking(void);
    bool _pollSpiDrained(void);
    void _startDmaWithLease(data::Source* src, data::detail::DmaLease lease);
    void _releaseActiveLease(bool commit);
    void _detachActiveLease(void);
    void _failTransfer(error::error_t err);
    void _clearTransfer(void);
    bool _isBusy(void) const;
    void _pollProgress(void);
    result_t<void> _drainNextSourceChunk(bool allow_block);
    result_t<bus::TransferTotals> _waitTransferInternal(void);
    result_t<void> _transferSync(data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len, bool sequential);
    result_t<void> _sendMetaPhases(const MasterAccessConfig& cfg, const TransferDesc& desc);

    ::spi_inst_t* _spi                  = nullptr;
    int8_t _spi_index                   = -1;
    int _dma_channel                    = -1;
    uint32_t _applied_freq              = 0;
    uint32_t _applied_clk_peri          = 0;  // the application may change it between Accesses
    Mode _applied_mode                  = Mode::Mode0;
    bool _config_applied                = false;
    types::gpio_number_t _active_cs_pin = -1;     // CS of the open Access
    bool _clk_idle_high                 = false;  // SCK level the last clocked mode left behind

    const void* _transfer_owner = nullptr;
    data::Source* _transfer_src = nullptr;
    size_t _tx_remaining        = 0;
    bus::TransferTotals _transfer_totals{};
    bool _transfer_active          = false;
    bool _transfer_failed          = false;
    error::error_t _transfer_error = error::error_t::OK;
    bool _dma_active               = false;
    bool _spi_drain_pending        = false;
    bool _advancing                = false;

    data::Source* _lease_source = nullptr;
    data::detail::DmaLease _lease{};
    data::detail::DetachedDmaStorage _detached{};
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_picosdk(const bus::LocalResourceContext& resources,
                                                                   const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_picosdk, IBusConfig>(resources, config);
}

}  // namespace lhal::v2::spi

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_HPP
