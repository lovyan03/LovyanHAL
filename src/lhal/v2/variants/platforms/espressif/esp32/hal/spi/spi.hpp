// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_SPI_HPP
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_SPI_HPP

#include "config.hpp"
#include "fast_state.hpp"
#include "../../../../../frameworks/espidf/hal/spi/spi.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_SPI_HAS_MASTER && LHAL_DETAIL_ESP32_SPI_TARGET_SUPPORTED && \
    LHAL_CONFIG_PLATFORM_ESP32_SPI

namespace lhal::v2::spi {

// ESP32-family direct-register TX fast path layered over Bus_espidf:
// - ESP32-S3: GDMA OUT_TOTAL_EOF interrupt (non-IRAM, Core 1 on dual-core).
// - ESP32 classic (dual-core only): SPI_TRANS_DONE / ETS_SPI*_INTR_SOURCE
//   (non-IRAM, Core 1 preferred with Core 0 fallback on ESP_ERR_NOT_FOUND).
// Inherits Bus_espidf so Access ownership, CS lifecycle, SDK device handling,
// and sdspi coexistence (spi_device_acquire_bus) remain single-owner.
// Unsupported modes (full-duplex, RX, LSB-first, addr/dummy phases, non-DMA
// >64 B sources, non-bounded Access, <4 MHz) cleanly quiesce and fall back to
// Bus_espidf.
class Bus_esp32 final : public Bus_espidf {
public:
    struct RegState;

    ~Bus_esp32() override;

    const char* backendName(void) const override
    {
        return "esp32";
    }

    detail_esp32_spi::FastStats fastStats() const;
    void resetFastStats();
    int intrCore() const;
    static size_t regStateSize() noexcept;

protected:
    bus::CloseOutcome teardownBackend(void) override;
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

private:
    bool _regEligible(const spi::MasterAccessConfig& cfg, const spi::TransferDesc& desc, size_t rx_len) const;
    result_t<void> _regEnterFastPath(const spi::MasterAccessConfig& cfg);
    result_t<void> _regQuiesce(bool final_destroy);
    result_t<void> _regFillQueue(bool have_prefetched = false, data::detail::DmaLease prefetched = {});
    bool _regCollect(bool blocking, uint32_t timeout_ms = 2000u);
    void _regDetachLeases();
    bool _regPollHwLocked();
    result_t<void> _regAdvanceTransfer();
    void _regClearStream();
    void _regFailStream(error::error_t err);
    bool _regIdle() const;
    void _regFreeState(bool keep_dma_mem);

    RegState* _reg = nullptr;
};

inline result_t<std::unique_ptr<IBus>> makePortableBackend_esp32(const bus::LocalResourceContext& resources,
                                                                 const IBusConfig& config)
{
    return bus::makePortableBackend<IBus, Bus_esp32, IBusConfig>(resources, config);
}

}  // namespace lhal::v2::spi

#endif

#endif
