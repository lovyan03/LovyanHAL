// SPDX-License-Identifier: MIT
// ESP32-S3 GDMA TX low-level helpers for Bus_esp32.
// Included inside namespace lhal::v2::spi::impl_esp32_spi from spi.inl.
#ifndef LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_HW_S3_INL
#define LHAL_V2_VARIANTS_PLATFORMS_ESPRESSIF_ESP32_HAL_SPI_HW_S3_INL

constexpr uint32_t kDmaAfifoResetMask = SPI_DMA_AFIFO_RST | SPI_BUF_AFIFO_RST | SPI_RX_AFIFO_RST;

inline int searchGdmaOutCh(int peri_sel)
{
    constexpr size_t kStride = sizeof(GDMA.channel[0]);
#if defined(SOC_GDMA_PAIRS_PER_GROUP_MAX)
    constexpr int kGdmaPairs = SOC_GDMA_PAIRS_PER_GROUP_MAX;
#elif defined(SOC_GDMA_PAIRS_PER_GROUP)
    constexpr int kGdmaPairs = SOC_GDMA_PAIRS_PER_GROUP;
#elif defined(GDMA_LL_AHB_PAIRS_PER_GROUP)
    constexpr int kGdmaPairs = GDMA_LL_AHB_PAIRS_PER_GROUP;
#else
    constexpr int kGdmaPairs = 0;
#endif
    static_assert(kGdmaPairs > 0, "Unknown GDMA pair count for ESP32-S3");
    for (int i = 0; i < kGdmaPairs; ++i) {
        const uint32_t sel =
            *regPtr(GDMA_OUT_PERI_SEL_CH0_REG + static_cast<size_t>(i) * kStride) & GDMA_PERI_OUT_SEL_CH0_M;
        if (sel == static_cast<uint32_t>(peri_sel)) {
            return i;
        }
    }
    return -1;
}

template <typename StateT>
inline bool initHwRegs(StateT* st, ::spi_host_device_t host)
{
    if (st->hw.gdma_ch >= 0) {
        return true;
    }
    const int peri = (host == SPI3_HOST) ? SOC_GDMA_TRIG_PERIPH_SPI3 : SOC_GDMA_TRIG_PERIPH_SPI2;
    st->hw.gdma_ch = searchGdmaOutCh(peri);
    if (st->hw.gdma_ch < 0) {
        return false;
    }
    st->spi_port             = static_cast<uint32_t>(host) + 1u;
    st->cmd_reg              = regPtr(SPI_CMD_REG(st->spi_port));
    st->user_reg             = regPtr(SPI_USER_REG(st->spi_port));
    st->ctrl_reg             = regPtr(SPI_CTRL_REG(st->spi_port));
    st->clock_reg            = regPtr(SPI_CLOCK_REG(st->spi_port));
    st->dma_conf_reg         = regPtr(SPI_DMA_CONF_REG(st->spi_port));
    st->dlen_reg             = regPtr(SPI_MS_DLEN_REG(st->spi_port));
    st->w0_reg               = regPtr(SPI_W0_REG(st->spi_port));
    st->hw.misc_reg          = regPtr(SPI_MISC_REG(st->spi_port));
    st->hw.dma_int_ena       = regPtr(SPI_DMA_INT_ENA_REG(st->spi_port));
    constexpr size_t kStride = sizeof(GDMA.channel[0]);
    const size_t off         = static_cast<size_t>(st->hw.gdma_ch) * kStride;
    st->hw.out_conf0         = regPtr(GDMA_OUT_CONF0_CH0_REG + off);
    st->hw.out_link          = regPtr(GDMA_OUT_LINK_CH0_REG + off);
    st->hw.out_status        = regPtr(GDMA_OUTFIFO_STATUS_CH0_REG + off);
    st->hw.out_int_ena       = regPtr(GDMA_OUT_INT_ENA_CH0_REG + off);
    st->hw.out_int_raw       = regPtr(GDMA_OUT_INT_RAW_CH0_REG + off);
    st->hw.out_int_clr       = regPtr(GDMA_OUT_INT_CLR_CH0_REG + off);
    return true;
}

inline void updateIntLocked(Esp32SpiHwRegs& hw, const detail_esp32_spi::FastRingState& ring)
{
    *hw.out_int_ena = ring.needInterrupt() ? GDMA_OUT_TOTAL_EOF_CH0_INT_ENA : 0u;
}

inline void quiesceHwDisable(Esp32SpiHwRegs& hw)
{
    *hw.out_int_ena = 0u;
    *hw.out_int_clr = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;
}

inline bool applyConfigBounded(volatile uint32_t* cmd_reg, uint32_t max_cycles)
{
    *cmd_reg = SPI_UPDATE;
    return waitMaskClearBounded(cmd_reg, SPI_UPDATE, max_cycles);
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
    *st->hw.out_int_ena = 0u;
    *st->hw.out_int_clr = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;

    const uint32_t c0_base = (*st->hw.out_conf0 | GDMA_OUT_EOF_MODE_CH0) & ~static_cast<uint32_t>(GDMA_OUT_RST_CH0);
    *st->hw.out_conf0      = c0_base | GDMA_OUT_RST_CH0;
    *st->hw.out_conf0      = c0_base;

    *st->dma_conf_reg = 0u;
    *st->dma_conf_reg = kDmaAfifoResetMask;

    *st->hw.out_link  = GDMA_OUTLINK_START_CH0 | (reinterpret_cast<uintptr_t>(slot.descs) & 0xFFFFFu);
    *st->dma_conf_reg = SPI_DMA_TX_ENA;
    st->dma_used      = true;

    *st->dlen_reg = static_cast<uint32_t>(slot.len * 8u - 1u);
#if defined(GDMA_OUTFIFO_EMPTY_L3_CH0)
    const uint32_t empty_mask = GDMA_OUTFIFO_EMPTY_L3_CH0;
#else
    const uint32_t empty_mask = GDMA_OUTFIFO_EMPTY_CH0;
#endif
    if (!waitMaskClearBounded(st->hw.out_status, empty_mask, max_cycles)) {
        st->ring.spin_handoff_pending = true;
        ++st->stats.spin_handoffs;
        return false;
    }
    if (!applyConfigBounded(st->cmd_reg, max_cycles)) {
        st->ring.spin_handoff_pending = true;
        ++st->stats.spin_handoffs;
        return false;
    }
    *st->cmd_reg        = SPI_USR;
    st->ring.hw_running = true;
    ++st->stats.dma_launches;
    updateIntLocked(st->hw, st->ring);
    return true;
}

inline void readAndClearPollStatus(Esp32SpiHwRegs& hw, bool& int_was_enabled, bool& eof_raw)
{
    int_was_enabled = (*hw.out_int_ena & GDMA_OUT_TOTAL_EOF_CH0_INT_ENA) != 0u;
    eof_raw         = (*hw.out_int_raw & GDMA_OUT_TOTAL_EOF_CH0_INT_RAW) != 0u;
    *hw.out_int_ena = 0u;
    *hw.out_int_clr = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;
}

inline void disableDmaForFifo(volatile uint32_t* dma_conf_reg, Esp32SpiHwRegs&)
{
    *dma_conf_reg = 0u;
}

inline bool triggerFifoStart(Esp32SpiHwRegs&, volatile uint32_t* cmd_reg, uint32_t max_cycles)
{
    if (!applyConfigBounded(cmd_reg, max_cycles)) {
        return false;
    }
    *cmd_reg = SPI_USR;
    return true;
}

// Intentionally NOT marked IRAM_ATTR (allocated with flags = 0).
// ESP-IDF masks non-IRAM interrupts via esp_intr_noniram_disable() during
// Flash cache-disabled sections; internal-RAM-only DMA leases stay coherent.
template <typename StateT>
static void regHwIsr(void* arg)
{
    auto* st       = static_cast<StateT*>(arg);
    BaseType_t hpw = pdFALSE;
    portENTER_CRITICAL_ISR(&st->mux);
    const bool eof_raw = (*st->hw.out_int_raw & GDMA_OUT_TOTAL_EOF_CH0_INT_RAW) != 0u;
    if (!eof_raw || !st->ring.active || !st->ring.hw_running) {
        portEXIT_CRITICAL_ISR(&st->mux);
        return;
    }
    *st->hw.out_int_ena    = 0u;
    *st->hw.out_int_clr    = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;
    const bool usr_cleared = waitMaskClearBounded(st->cmd_reg, SPI_USR, kMaxIsrSpinCycles);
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
    auto* st      = static_cast<StateT*>(arg);
    const int src = ETS_DMA_OUT_CH0_INTR_SOURCE + st->hw.gdma_ch;
    return ::esp_intr_alloc(src, 0, &regHwIsr<StateT>, st, &st->intr);
}

template <typename StateT>
inline error::error_t allocHwIntr(StateT* st)
{
#if LHAL_DETAIL_ESP32_SPI_DUAL_CORE
    const int want_core = SOC_CPU_CORES_NUM - 1;
    const esp_err_t err = runIntrAllocOnCore(want_core, st->done_sem, &allocIntrFn<StateT>, st);
#else
    const esp_err_t err = allocIntrFn<StateT>(st);
#endif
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
    (void)::esp_intr_disable(st->intr);
    const esp_err_t err = ::esp_intr_free(st->intr);
    if (err != ESP_OK) {
        return false;
    }
    st->intr         = nullptr;
    st->hw.intr_core = -1;
    return true;
}

template <typename StateT>
inline void saveSdkRegs(StateT* st)
{
    st->saved.spi_user         = *st->user_reg;
    st->saved.spi_misc         = *st->hw.misc_reg;
    st->saved.spi_clock        = *st->clock_reg;
    st->saved.spi_dma_conf     = *st->dma_conf_reg & ~kDmaAfifoResetMask;
    st->saved.spi_dma_int_ena  = *st->hw.dma_int_ena;
    st->saved.gdma_out_conf0   = *st->hw.out_conf0 & ~static_cast<uint32_t>(GDMA_OUT_RST_CH0);
    st->saved.gdma_out_int_ena = *st->hw.out_int_ena;
    st->saved.gdma_out_link    = *st->hw.out_link & ~static_cast<uint32_t>(GDMA_OUTLINK_START_CH0);
    st->saved.valid            = true;
}

template <typename StateT>
inline bool restoreSdkRegs(StateT* st)
{
    if (!st->saved.valid) {
        return true;
    }
    *st->hw.out_int_ena = st->saved.gdma_out_int_ena;
    *st->hw.out_int_clr = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;
    *st->hw.out_link    = st->saved.gdma_out_link;
    *st->hw.out_conf0   = st->saved.gdma_out_conf0;
    *st->dma_conf_reg   = st->saved.spi_dma_conf;
    *st->user_reg       = st->saved.spi_user;
    *st->hw.misc_reg    = st->saved.spi_misc;
    *st->clock_reg      = st->saved.spi_clock;
    *st->hw.dma_int_ena = st->saved.spi_dma_int_ena;
    *st->cmd_reg        = SPI_UPDATE;
    const bool ok       = waitMaskClearBounded(st->cmd_reg, SPI_UPDATE, kMaxTaskSpinCycles);
    if (ok) {
        st->saved.valid = false;
    }
    return ok;
}

template <typename StateT>
inline bool enterHwFast(StateT* st, const spi::MasterAccessConfig& cfg)
{
    saveSdkRegs(st);
    const uint32_t user =
        SPI_USR_MOSI | ((cfg.spi_mode == Mode::Mode1 || cfg.spi_mode == Mode::Mode2) ? SPI_CK_OUT_EDGE : 0u);
    const uint32_t misc = ((static_cast<uint8_t>(cfg.spi_mode) & 2u) ? SPI_CK_IDLE_EDGE : 0u) | SPI_CS0_DIS |
                          SPI_CS1_DIS | SPI_CS2_DIS | SPI_CS3_DIS | SPI_CS4_DIS | SPI_CS5_DIS;
    const uint32_t clkdiv = cachedFreqToClockDiv(st, cfg.freq);
    *st->user_reg         = user;
    *st->hw.misc_reg      = misc;
    *st->clock_reg        = clkdiv;
    *st->dma_conf_reg     = 0u;
    *st->hw.dma_int_ena   = 0u;
    *st->cmd_reg          = SPI_UPDATE;
    if (!waitMaskClearBounded(st->cmd_reg, SPI_UPDATE, kMaxTaskSpinCycles)) {
        (void)restoreSdkRegs(st);
        return false;
    }
    *st->hw.out_conf0   = (*st->hw.out_conf0 | GDMA_OUT_EOF_MODE_CH0) & ~static_cast<uint32_t>(GDMA_OUT_RST_CH0);
    *st->hw.out_int_ena = 0u;
    *st->hw.out_int_clr = GDMA_OUT_TOTAL_EOF_CH0_INT_CLR;
    return true;
}

#endif
