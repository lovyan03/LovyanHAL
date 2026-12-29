// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_HARDWARE_DMA_H_
#define LHAL_TEST_FAKE_HARDWARE_DMA_H_

#include <cstddef>
#include <cstdint>

#include "hardware/spi.h"

#ifndef NUM_DMA_CHANNELS
#define NUM_DMA_CHANNELS 12u
#endif

#ifndef DMA_CH0_CTRL_TRIG_EN_BITS
#define DMA_CH0_CTRL_TRIG_EN_BITS 0x00000001u
#endif

enum dma_channel_transfer_size_t {
    DMA_SIZE_8  = 0,
    DMA_SIZE_16 = 1,
    DMA_SIZE_32 = 2,
};

struct dma_channel_config {
    uint32_t ctrl                    = DMA_CH0_CTRL_TRIG_EN_BITS;
    unsigned int dreq                = 0;
    bool read_incr                   = false;
    bool write_incr                  = false;
    dma_channel_transfer_size_t size = DMA_SIZE_8;
};

struct dma_channel_hw_t {
    uint32_t al1_ctrl = 0;
};

inline void hw_clear_bits(uint32_t* addr, uint32_t mask)
{
    *addr &= ~mask;
}

namespace lhal_fake_pico {

struct FakeDmaChannel {
    bool claimed                 = false;
    bool busy                    = false;
    bool aborted                 = false;
    bool en_cleared_before_abort = false;
    bool irq0_acked_after_abort  = false;
    dma_channel_hw_t hw{};
    dma_channel_config cfg{};
    const uint8_t* read_addr = nullptr;
    uint32_t count           = 0;
    unsigned int spi_idx     = 0;
    uint32_t start_calls     = 0;
};

struct FakeDmaController {
    FakeDmaChannel ch[NUM_DMA_CHANNELS]{};
    bool fail_claim        = false;
    bool auto_step_on_wait = true;
    bool leave_spi_busy    = false;
};

inline FakeDmaController& fakeDma()
{
    static FakeDmaController s_dma{};
    return s_dma;
}

inline void resetDma()
{
    fakeDma() = FakeDmaController{};
}

inline unsigned int claimedDmaChannelCount()
{
    unsigned int n = 0;
    for (unsigned int i = 0; i < NUM_DMA_CHANNELS; ++i) {
        if (fakeDma().ch[i].claimed) ++n;
    }
    return n;
}

// Advance one in-flight DMA transfer to completion. Copies all bytes into the
// target SPI's tx_log and rx_fifo (generating overrun on >8 bytes, like real
// PL022), and optionally leaves spi->busy=true so tests can observe the
// DMA-done-but-SPI-busy window.
inline void completeDmaChannel(unsigned int channel, bool keep_spi_busy)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& c = fakeDma().ch[channel];
    if (!c.busy) return;
    auto& spi = fakeSpiStates()[c.spi_idx];
    for (uint32_t i = 0; i < c.count; ++i) {
        spi.pushTxByte(c.read_addr[i], true);
    }
    spi.busy = keep_spi_busy;
    c.busy   = false;
}

}  // namespace lhal_fake_pico

inline int dma_claim_unused_channel(bool required)
{
    (void)required;
    auto& d = lhal_fake_pico::fakeDma();
    if (d.fail_claim) return -1;
    for (unsigned int i = 0; i < NUM_DMA_CHANNELS; ++i) {
        if (!d.ch[i].claimed) {
            d.ch[i].claimed = true;
            return static_cast<int>(i);
        }
    }
    return -1;
}

inline void dma_channel_unclaim(unsigned int channel)
{
    if (channel < NUM_DMA_CHANNELS) {
        lhal_fake_pico::fakeDma().ch[channel].claimed = false;
    }
}

inline dma_channel_hw_t* dma_channel_hw_addr(unsigned int channel)
{
    return &lhal_fake_pico::fakeDma().ch[channel < NUM_DMA_CHANNELS ? channel : 0u].hw;
}

inline dma_channel_config dma_channel_get_default_config(unsigned int channel)
{
    (void)channel;
    return dma_channel_config{};
}

inline void channel_config_set_transfer_data_size(dma_channel_config* c, dma_channel_transfer_size_t size)
{
    c->size = size;
}

inline void channel_config_set_read_increment(dma_channel_config* c, bool incr)
{
    c->read_incr = incr;
}

inline void channel_config_set_write_increment(dma_channel_config* c, bool incr)
{
    c->write_incr = incr;
}

inline void channel_config_set_dreq(dma_channel_config* c, unsigned int dreq)
{
    c->dreq = dreq;
}

inline void dma_channel_configure(unsigned int channel, const dma_channel_config* config, volatile void* write_addr,
                                  const volatile void* read_addr, uint32_t transfer_count, bool trigger)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& c       = lhal_fake_pico::fakeDma().ch[channel];
    c.cfg         = *config;
    c.hw.al1_ctrl = config->ctrl;
    c.read_addr   = reinterpret_cast<const uint8_t*>(const_cast<const void*>(read_addr));
    c.count       = transfer_count;
    c.spi_idx     = (config->dreq == DREQ_SPI1_TX || config->dreq == DREQ_SPI1_RX) ? 1u : 0u;
    (void)write_addr;
    if (trigger) {
        c.busy = true;
        ++c.start_calls;
        lhal_fake_pico::fakeSpiStates()[c.spi_idx].busy = true;
    }
}

inline bool dma_channel_is_busy(unsigned int channel)
{
    if (channel >= NUM_DMA_CHANNELS) return false;
    return lhal_fake_pico::fakeDma().ch[channel].busy;
}

inline void dma_channel_wait_for_finish_blocking(unsigned int channel)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& d = lhal_fake_pico::fakeDma();
    if (d.ch[channel].busy && d.auto_step_on_wait) {
        lhal_fake_pico::completeDmaChannel(channel, d.leave_spi_busy);
    }
}

inline void dma_channel_abort(unsigned int channel)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& c                                         = lhal_fake_pico::fakeDma().ch[channel];
    c.en_cleared_before_abort                       = (c.hw.al1_ctrl & DMA_CH0_CTRL_TRIG_EN_BITS) == 0u;
    c.aborted                                       = true;
    c.busy                                          = false;
    lhal_fake_pico::fakeSpiStates()[c.spi_idx].busy = false;
}

inline void dma_channel_acknowledge_irq0(unsigned int channel)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& c = lhal_fake_pico::fakeDma().ch[channel];
    if (c.aborted) {
        c.irq0_acked_after_abort = true;
    }
}

inline void dma_channel_cleanup(unsigned int channel)
{
    if (channel >= NUM_DMA_CHANNELS) return;
    auto& c       = lhal_fake_pico::fakeDma().ch[channel];
    c.hw.al1_ctrl = 0;
    c.busy        = false;
}

#endif  // LHAL_TEST_FAKE_HARDWARE_DMA_H_
