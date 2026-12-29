// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_HARDWARE_SPI_H_
#define LHAL_TEST_FAKE_HARDWARE_SPI_H_

#include <cstddef>
#include <hardware/gpio.h>

#include <cstdint>
#include <deque>
#include <vector>

#include "pico/time.h"

#ifndef NUM_SPIS
#define NUM_SPIS 2
#endif

#ifndef DREQ_SPI0_TX
#define DREQ_SPI0_TX 16u
#define DREQ_SPI0_RX 17u
#define DREQ_SPI1_TX 18u
#define DREQ_SPI1_RX 19u
#endif

#ifndef SPI_SSPICR_RORIC_BITS
#define SPI_SSPICR_RORIC_BITS 0x00000001u
#endif

enum spi_cpol_t {
    SPI_CPOL_0 = 0,
    SPI_CPOL_1 = 1,
};

enum spi_cpha_t {
    SPI_CPHA_0 = 0,
    SPI_CPHA_1 = 1,
};

enum spi_order_t {
    SPI_LSB_FIRST = 0,
    SPI_MSB_FIRST = 1,
};

struct spi_hw_t;

namespace lhal_fake_pico {

struct FakeSpiState {
    bool initialized          = false;
    uint32_t baudrate         = 0;
    uint32_t baud_at_first_tx = 0;
    uint32_t set_baud_calls   = 0;
    uint32_t set_format_calls = 0;
    spi_cpol_t cpol           = SPI_CPOL_0;
    spi_cpha_t cpha           = SPI_CPHA_0;
    bool busy                 = false;
    bool overrun              = false;
    bool overrun_cleared      = false;
    bool force_baud_exceed    = false;
    bool auto_finish_busy     = true;
    uint32_t busy_polls       = 0;
    int visible_clk_pin       = -1;  // when set, wire_bytes counts what this pin shows
    int dc_pin                = -1;  // when set, tx_dc_log records (byte, dc_level)
    size_t wire_bytes         = 0;
    uint32_t tail_polls       = 0;  // polls until the clock tail after a read ends
    struct SpiByte {
        uint8_t value = 0u;
        bool dc       = false;
    };
    using SpiTxHook   = void (*)(uint8_t value, bool dc);
    SpiTxHook tx_hook = nullptr;
    std::vector<uint8_t> tx_log;
    std::vector<SpiByte> tx_dc_log;
    std::deque<uint8_t> rx_wire;
    std::deque<uint8_t> rx_fifo;

    void pushTxByte(uint8_t b, bool leave_in_rx_fifo)
    {
        if (tx_log.empty()) baud_at_first_tx = baudrate;
        tx_log.push_back(b);
        if (dc_pin >= 0 && static_cast<unsigned int>(dc_pin) < NUM_BANK0_GPIOS) {
            const bool dc = fakeGpioPins()[dc_pin].out_level;
            tx_dc_log.push_back({b, dc});
            if (tx_hook != nullptr) {
                tx_hook(b, dc);
            }
        }
        if (visible_clk_pin >= 0 && fakeGpioPins()[visible_clk_pin].func == GPIO_FUNC_SPI) ++wire_bytes;
        uint8_t rx = 0xA5u;
        if (!rx_wire.empty()) {
            rx = rx_wire.front();
            rx_wire.pop_front();
        }
        if (leave_in_rx_fifo) {
            if (rx_fifo.size() < 8u) {
                rx_fifo.push_back(rx);
            } else {
                overrun = true;
            }
        }
    }
};

inline FakeSpiState* fakeSpiStates()
{
    static FakeSpiState s_states[NUM_SPIS]{};
    return s_states;
}

inline void resetSpi()
{
    auto* st = fakeSpiStates();
    for (unsigned int i = 0; i < NUM_SPIS; ++i) {
        st[i] = FakeSpiState{};
    }
}

inline void finishSpiBusy(unsigned int idx)
{
    if (idx < NUM_SPIS) {
        fakeSpiStates()[idx].busy = false;
    }
}

struct FakeSpiDrReg {
    unsigned int idx = 0;
    FakeSpiDrReg& operator=(uint32_t v)
    {
        auto& st = fakeSpiStates()[idx];
        st.pushTxByte(static_cast<uint8_t>(v & 0xFFu), true);
        return *this;
    }
    operator uint32_t() const
    {
        auto& st = fakeSpiStates()[idx];
        if (st.rx_fifo.empty()) return 0u;
        const uint8_t v = st.rx_fifo.front();
        st.rx_fifo.pop_front();
        return v;
    }
};

struct FakeSpiIcrReg {
    unsigned int idx = 0;
    FakeSpiIcrReg& operator=(uint32_t v)
    {
        if ((v & SPI_SSPICR_RORIC_BITS) != 0u) {
            auto& st           = fakeSpiStates()[idx];
            st.overrun         = false;
            st.overrun_cleared = true;
        }
        return *this;
    }
};

}  // namespace lhal_fake_pico

struct spi_hw_t {
    lhal_fake_pico::FakeSpiDrReg dr;
    lhal_fake_pico::FakeSpiIcrReg icr;
};

struct spi_inst_t {
    unsigned int idx;
    spi_hw_t hw;
};

inline spi_inst_t* lhal_fake_spi_instances()
{
    static spi_inst_t s_inst[NUM_SPIS] = {
        {0u, {{0u}, {0u}}},
        {1u, {{1u}, {1u}}},
    };
    return s_inst;
}

#define spi0 (&lhal_fake_spi_instances()[0])
#define spi1 (&lhal_fake_spi_instances()[1])

inline spi_inst_t* spi_get_instance(unsigned int num)
{
    return &lhal_fake_spi_instances()[num < NUM_SPIS ? num : 0u];
}

inline spi_hw_t* spi_get_hw(spi_inst_t* spi)
{
    return &spi->hw;
}

inline unsigned int spi_get_dreq(spi_inst_t* spi, bool is_tx)
{
    return DREQ_SPI0_TX + spi->idx * 2u + (is_tx ? 0u : 1u);
}

inline unsigned int spi_init(spi_inst_t* spi, unsigned int baudrate)
{
    auto& st       = lhal_fake_pico::fakeSpiStates()[spi->idx];
    st.initialized = true;
    st.baudrate    = baudrate;
    st.busy        = false;
    st.overrun     = false;
    st.rx_fifo.clear();
    return baudrate;
}

inline void spi_deinit(spi_inst_t* spi)
{
    auto& st       = lhal_fake_pico::fakeSpiStates()[spi->idx];
    st.initialized = false;
    st.busy        = false;
}

inline unsigned int spi_set_baudrate(spi_inst_t* spi, unsigned int baudrate)
{
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    ++st.set_baud_calls;
    if (st.force_baud_exceed) {
        st.baudrate = baudrate + 1000u;
    } else {
        st.baudrate = baudrate;
    }
    return st.baudrate;
}

inline void spi_set_format(spi_inst_t* spi, unsigned int data_bits, spi_cpol_t cpol, spi_cpha_t cpha, spi_order_t order)
{
    (void)data_bits;
    (void)order;
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    ++st.set_format_calls;
    st.cpol = cpol;
    st.cpha = cpha;
}

inline bool spi_is_readable(const spi_inst_t* spi)
{
    return !lhal_fake_pico::fakeSpiStates()[spi->idx].rx_fifo.empty();
}

inline bool spi_is_busy(const spi_inst_t* spi)
{
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    ++st.busy_polls;
    if (st.tail_polls != 0u && --st.tail_polls == 0u) st.busy = false;
    return st.busy;
}

inline int spi_write_blocking(spi_inst_t* spi, const uint8_t* src, size_t len)
{
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    for (size_t i = 0; i < len; ++i) {
        st.pushTxByte(src[i], false);
    }
    st.rx_fifo.clear();
    st.overrun         = false;
    st.overrun_cleared = true;
    st.busy            = false;
    return static_cast<int>(len);
}

inline int spi_write_read_blocking(spi_inst_t* spi, const uint8_t* src, uint8_t* dst, size_t len)
{
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    for (size_t i = 0; i < len; ++i) {
        st.tx_log.push_back(src[i]);
        if (!st.rx_fifo.empty()) {
            // Leftover RX FIFO bytes would corrupt this read if not drained!
            dst[i] = st.rx_fifo.front();
            st.rx_fifo.pop_front();
        } else if (!st.rx_wire.empty()) {
            dst[i] = st.rx_wire.front();
            st.rx_wire.pop_front();
        } else {
            dst[i] = 0xFFu;
        }
    }
    // As the SDK: returns before SCK is back at its idle level.
    st.busy       = true;
    st.tail_polls = 2u;
    return static_cast<int>(len);
}

inline int spi_read_blocking(spi_inst_t* spi, uint8_t repeated_tx_data, uint8_t* dst, size_t len)
{
    auto& st = lhal_fake_pico::fakeSpiStates()[spi->idx];
    for (size_t i = 0; i < len; ++i) {
        st.tx_log.push_back(repeated_tx_data);
        if (!st.rx_fifo.empty()) {
            dst[i] = st.rx_fifo.front();
            st.rx_fifo.pop_front();
        } else if (!st.rx_wire.empty()) {
            dst[i] = st.rx_wire.front();
            st.rx_wire.pop_front();
        } else {
            dst[i] = 0xFFu;
        }
    }
    // As the SDK: returns before SCK is back at its idle level.
    st.busy       = true;
    st.tail_polls = 2u;
    return static_cast<int>(len);
}

#endif  // LHAL_TEST_FAKE_HARDWARE_SPI_H_
