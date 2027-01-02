// SPDX-License-Identifier: MIT
// ESP32 classic (dual-core) SPI_TRANS_DONE low-level helpers for Bus_esp32.
// Included inside namespace lhal::v2::spi::impl_esp32_spi from spi.inl.
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_HW_ESP32_INL
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_HW_ESP32_INL

// On ESP32 classic SPI_SLAVE_REG: bit 4 = trans_done (R/W, SDK init writes 1
// via spi_ll_set_int_stat), bit 9 = trans_inten. Never R-M-W while SPI_USR==1.
constexpr uint32_t kSpiTransIntEn = (1u << 9);
constexpr uint32_t kDmaBase       = SPI_OUT_EOF_MODE | SPI_OUTDSCR_BURST_EN | SPI_OUT_DATA_BURST_EN;
constexpr uint32_t kDmaRst        = SPI_OUT_RST | SPI_IN_RST | SPI_AHBM_RST | SPI_AHBM_FIFO_RST;
// SPI_DMA_RSTATUS_REG (SPI_DMA_OUT_STATUS) is exposed as a raw 32-bit field in
// ESP-IDF's ESP32 soc/spi_reg.h without named subfields. Empirically on ESP32
// rev 3 (matching ESP32-S2 SPI_DMA_OUTSTATUS_REG), bit 31 reads 1 after DMA
// reset (0x80000000) and clears to 0 once the AHB DMA master prefetches
// descriptor 0 into the TX out-FIFO.
constexpr uint32_t kDmaOutFifoEmpty = (1u << 31);

template <typename StateT>
inline bool initHwRegs(StateT* st, ::spi_host_device_t host)
{
    if (st->hw.intr_src >= 0) {
        return true;
    }
    if (host == SPI2_HOST) {
        st->hw.intr_src = ETS_SPI2_INTR_SOURCE;
    } else if (host == SPI3_HOST) {
        st->hw.intr_src = ETS_SPI3_INTR_SOURCE;
    } else {
        return false;
    }
    st->spi_port           = static_cast<uint32_t>(host) + 1u;
    st->cmd_reg            = regPtr(SPI_CMD_REG(st->spi_port));
    st->user_reg           = regPtr(SPI_USER_REG(st->spi_port));
    st->ctrl_reg           = regPtr(SPI_CTRL_REG(st->spi_port));
    st->clock_reg          = regPtr(SPI_CLOCK_REG(st->spi_port));
    st->dma_conf_reg       = regPtr(SPI_DMA_CONF_REG(st->spi_port));
    st->dlen_reg           = regPtr(SPI_MOSI_DLEN_REG(st->spi_port));
    st->w0_reg             = regPtr(SPI_W0_REG(st->spi_port));
    st->hw.user1_reg       = regPtr(SPI_USER1_REG(st->spi_port));
    st->hw.user2_reg       = regPtr(SPI_USER2_REG(st->spi_port));
    st->hw.pin_reg         = regPtr(SPI_PIN_REG(st->spi_port));
    st->hw.out_link_reg    = regPtr(SPI_DMA_OUT_LINK_REG(st->spi_port));
    st->hw.dma_rstatus_reg = regPtr(SPI_DMA_RSTATUS_REG(st->spi_port));
    st->hw.slave_reg       = regPtr(SPI_SLAVE_REG(st->spi_port));
    return true;
}

// Interrupt enable is armed atomically per DMA launch in SPI_SLAVE_REG.
inline void updateIntLocked(Esp32SpiHwRegs&, const detail_esp32_spi::FastRingState&)
{
}

inline void quiesceHwDisable(Esp32SpiHwRegs& hw)
{
    *hw.slave_reg = 0u;
}

template <typename StateT>
inline bool launchHwImpl(StateT* st, uint32_t max_cycles)
{
    auto& slot = st->slots[st->ring.hw_head % StateT::kSlotCount];
    if (!waitMaskClearBounded(st->cmd_reg, SPI_USR, max_cycles)) {
        st->ring.spin_handoff_pending = true;
        ++st->stats.spin_handoffs;
        return false;
    }
    *st->dma_conf_reg    = kDmaBase | kDmaRst;
    *st->dma_conf_reg    = kDmaBase;
    *st->hw.out_link_reg = SPI_OUTLINK_START | (reinterpret_cast<uintptr_t>(slot.descs) & 0xFFFFFu);
    st->dma_used         = true;
    *st->dlen_reg        = static_cast<uint32_t>(slot.len * 8u - 1u);
    // Wait briefly (capped to kMaxIsrSpinCycles ~= 10 us at 240 MHz) for AHB DMA
    // to populate the TX out-FIFO before asserting SPI_USR; starting SPI_USR while
    // the out-FIFO is still empty shifts/corrupts the leading bytes of the burst.
    // Fail-open on timeout so an unexpected silicon/config behavior of the
    // header-undocumented bit 31 can never stall transmission or starve ticks.
    (void)waitMaskClearBounded(st->hw.dma_rstatus_reg, kDmaOutFifoEmpty, kMaxIsrSpinCycles);
    // Atomic store while idle: clears trans_done=0 and arms trans_inten=1 (no R-M-W).
    *st->hw.slave_reg   = kSpiTransIntEn;
    *st->cmd_reg        = SPI_USR;
    st->ring.hw_running = true;
    ++st->stats.dma_launches;
    return true;
}

inline void readAndClearPollStatus(Esp32SpiHwRegs& hw, bool& int_was_enabled, bool& eof_raw)
{
    const uint32_t slave = *hw.slave_reg;
    int_was_enabled      = (slave & kSpiTransIntEn) != 0u;
    eof_raw              = (slave & SPI_TRANS_DONE) != 0u;
    *hw.slave_reg        = 0u;
}

inline void disableDmaForFifo(volatile uint32_t* dma_conf_reg, Esp32SpiHwRegs& hw)
{
    *hw.out_link_reg = 0u;
    *dma_conf_reg    = 0u;
}

inline bool triggerFifoStart(Esp32SpiHwRegs& hw, volatile uint32_t* cmd_reg, uint32_t)
{
    // Atomic store while idle: keep trans_inten=0 so CPU FIFO ops never fire ISR.
    *hw.slave_reg = 0u;
    *cmd_reg      = SPI_USR;
    return true;
}

// Intentionally NOT marked IRAM_ATTR (allocated with ESP_INTR_FLAG_INTRDISABLED).
// ESP-IDF masks non-IRAM interrupts via esp_intr_noniram_disable() during
// Flash cache-disabled sections; internal-RAM-only DMA leases stay coherent.
template <typename StateT>
static void regHwIsr(void* arg)
{
    auto* st       = static_cast<StateT*>(arg);
    BaseType_t hpw = pdFALSE;
    portENTER_CRITICAL_ISR(&st->mux);
    // Never touch SPI_SLAVE_REG unless this bus owns an active running slot
    // whose TRANS_DONE bit is set.
    if (!st->ring.active || !st->ring.hw_running || (*st->hw.slave_reg & SPI_TRANS_DONE) == 0u) {
        portEXIT_CRITICAL_ISR(&st->mux);
        return;
    }
    // Wait for SPI_USR to clear before atomically clearing trans_done and
    // trans_inten so we obey the no-write-while-SPI_USR contract and still
    // silence the level interrupt before returning (including on handoff).
    const bool usr_cleared = waitMaskClearBounded(st->cmd_reg, SPI_USR, kMaxIsrSpinCycles);
    *st->hw.slave_reg      = 0u;
    const auto action      = st->ring.onIsrEntry(true, usr_cleared, st->stats);
    if (action == detail_esp32_spi::IsrAction::AdvanceComplete) {
        if (st->ring.hw_head != st->ring.tail) {
            (void)launchHwImpl(st, kMaxIsrSpinCycles);
        }
    }
    if (st->ring.waiter) {
        st->ring.waiter = false;
        ::xSemaphoreGiveFromISR(st->done_sem, &hpw);
    }
    portEXIT_CRITICAL_ISR(&st->mux);
    if (hpw) {
        portYIELD_FROM_ISR();
    }
}

template <typename StateT>
static esp_err_t allocIntrFn(void* arg)
{
    auto* st = static_cast<StateT*>(arg);
    return ::esp_intr_alloc(st->hw.intr_src, ESP_INTR_FLAG_INTRDISABLED, &regHwIsr<StateT>, st, &st->intr);
}

template <typename StateT>
inline error::error_t allocHwIntr(StateT* st)
{
    // Prefer Core 1 (avoids spi_master on Core 0). Retry Core 0 ONLY on
    // ESP_ERR_NOT_FOUND (e.g. spi_master initialized on Core 1).
    esp_err_t err = runIntrAllocOnCore(1, st->done_sem, &allocIntrFn<StateT>, st);
    if (err == ESP_ERR_NOT_FOUND) {
        err = runIntrAllocOnCore(0, st->done_sem, &allocIntrFn<StateT>, st);
    }
    if (err != ESP_OK || st->intr == nullptr) {
        return (err == ESP_ERR_NOT_FOUND || err == ESP_ERR_NO_MEM) ? error::error_t::OUT_OF_RESOURCE
                                                                   : error::error_t::UNSUPPORTED;
    }
    st->hw.intr_core = ::esp_intr_get_cpu(st->intr);
    return error::error_t::OK;
}

template <typename StateT>
inline bool enableHwIntr(StateT* st)
{
    // External matrix sources (ETS_SPI*_INTR_SOURCE >= 0) are safe to
    // enable/disable directly from any core (intr_alloc.c routes via matrix).
    return st->intr == nullptr || ::esp_intr_enable(st->intr) == ESP_OK;
}

template <typename StateT>
inline bool disableHwIntr(StateT* st)
{
    return st->intr == nullptr || ::esp_intr_disable(st->intr) == ESP_OK;
}

template <typename StateT>
inline bool freeHwIntr(StateT* st)
{
    if (st->intr == nullptr) {
        return true;
    }
    // Call esp_intr_free directly so we never nest inside an outer IPC callback
    // (esp_intr_free internally IPCs to vector_desc->cpu when required).
    if (::esp_intr_disable(st->intr) != ESP_OK) {
        return false;
    }
    if (::esp_intr_free(st->intr) != ESP_OK) {
        return false;
    }
    st->intr         = nullptr;
    st->hw.intr_core = -1;
    return true;
}

template <typename StateT>
inline void saveSdkRegs(StateT* st)
{
    st->saved.spi_user     = *st->user_reg;
    st->saved.spi_user1    = *st->hw.user1_reg;
    st->saved.spi_user2    = *st->hw.user2_reg;
    st->saved.spi_misc     = *st->hw.pin_reg;
    st->saved.spi_clock    = *st->clock_reg;
    st->saved.spi_dma_conf = *st->dma_conf_reg & ~kDmaRst;
    st->saved.spi_slave    = *st->hw.slave_reg;
    st->saved.valid        = true;
}

template <typename StateT>
inline bool restoreSdkRegs(StateT* st)
{
    if (!st->saved.valid) {
        return true;
    }
    *st->hw.out_link_reg = 0u;
    *st->dma_conf_reg    = st->saved.spi_dma_conf;
    *st->user_reg        = st->saved.spi_user;
    *st->hw.user1_reg    = st->saved.spi_user1;
    *st->hw.user2_reg    = st->saved.spi_user2;
    *st->hw.pin_reg      = st->saved.spi_misc;
    *st->clock_reg       = st->saved.spi_clock;
    // ESP-IDF spi_hal_init sets trans_done=1 in SW so enabling the SDK
    // interrupt kicks spi_intr immediately (spi_ll_usr_is_done checks it).
    *st->hw.slave_reg = st->saved.spi_slave | SPI_TRANS_DONE;
    st->saved.valid   = false;
    return true;
}

template <typename StateT>
inline bool enterHwFast(StateT* st, const spi::MasterAccessConfig& cfg)
{
    saveSdkRegs(st);
    const uint32_t user =
        SPI_USR_MOSI | ((cfg.spi_mode == Mode::Mode1 || cfg.spi_mode == Mode::Mode2) ? SPI_CK_OUT_EDGE : 0u);
    const uint32_t pin =
        ((static_cast<uint8_t>(cfg.spi_mode) & 2u) ? SPI_CK_IDLE_EDGE : 0u) | SPI_CS0_DIS | SPI_CS1_DIS | SPI_CS2_DIS;
    const uint32_t clkdiv = cachedFreqToClockDiv(st, cfg.freq);
    *st->user_reg         = user;
    *st->hw.user1_reg     = 0u;
    *st->hw.user2_reg     = 0u;
    *st->hw.pin_reg       = pin;
    *st->clock_reg        = clkdiv;
    *st->hw.out_link_reg  = 0u;
    // Clear any stale trans_done and trans_inten BEFORE enabling Core 1/0 ISR.
    *st->hw.slave_reg = 0u;
    return true;
}

#endif
