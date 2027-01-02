// SPDX-License-Identifier: MIT
#pragma once

#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

enum spi_host_device_t : int { SPI1_HOST = 0, SPI2_HOST = 1, SPI3_HOST = 2 };

constexpr int SPI_DMA_CH_AUTO              = 3;
constexpr uint32_t SPI_DEVICE_BIT_LSBFIRST = (1u << 0) | (1u << 1);
constexpr uint32_t SPI_DEVICE_3WIRE        = 1u << 2;
constexpr uint32_t SPI_DEVICE_HALFDUPLEX   = 1u << 4;
constexpr uint32_t SPI_DEVICE_NO_DUMMY     = 1u << 6;
constexpr uint32_t SPI_TRANS_MODE_DIO      = 1u << 0;
constexpr uint32_t SPI_TRANS_MODE_QIO      = 1u << 1;
constexpr uint32_t SPI_TRANS_USE_TXDATA    = 1u << 3;
// Same bit as the SDK: the transaction is the `base` of a spi_transaction_ext_t
// and the driver reads `dummy_bits` from the extension.
constexpr uint32_t SPI_TRANS_VARIABLE_DUMMY = 1u << 7;
constexpr uint32_t SPICOMMON_BUSFLAG_MASTER = 1u << 1;
constexpr uint32_t SPICOMMON_BUSFLAG_QUAD   = 1u << 3;

struct spi_bus_config_t {
    int mosi_io_num;
    int miso_io_num;
    int sclk_io_num;
    int quadwp_io_num;
    int quadhd_io_num;
    int data4_io_num;
    int data5_io_num;
    int data6_io_num;
    int data7_io_num;
    bool data_io_default_level;
    int max_transfer_sz;
    uint32_t flags;
    int isr_cpu_id;
    int intr_flags;
};

struct spi_transaction_t;
using transaction_cb_t = void (*)(spi_transaction_t*);

struct spi_device_interface_config_t {
    uint8_t command_bits;
    uint8_t address_bits;
    uint8_t dummy_bits;
    uint8_t mode;
    int clock_source;
    uint16_t duty_cycle_pos;
    uint16_t cs_ena_pretrans;
    uint8_t cs_ena_posttrans;
    int clock_speed_hz;
    int input_delay_ns;
    int sample_point;
    int spics_io_num;
    uint32_t flags;
    int queue_size;
    transaction_cb_t pre_cb;
    transaction_cb_t post_cb;
};

struct spi_transaction_t {
    uint32_t flags;
    uint16_t cmd;
    uint64_t addr;
    size_t length;
    size_t rxlength;
    uint32_t override_freq_hz;
    void* user;
    union {
        const void* tx_buffer;
        uint8_t tx_data[4];
    };
    union {
        void* rx_buffer;
        uint8_t rx_data[4];
    };
};

struct spi_transaction_ext_t {
    spi_transaction_t base;
    uint8_t command_bits;
    uint8_t address_bits;
    uint8_t dummy_bits;
};

struct spi_device_t {};
using spi_device_handle_t = spi_device_t*;

namespace lhal_hostharness {

struct FakeSpiMaster {
    bool bus_initialized            = false;
    bool device_added               = false;
    bool bus_acquired               = false;
    bool half_duplex_both_supported = false;
    uint32_t device_flags           = 0;
    uint32_t bus_flags              = 0;
    int bus_quadwp_io_num           = -1;
    int bus_quadhd_io_num           = -1;
    std::vector<uint32_t> tx_flags;
    size_t bus_max_transfer                   = 0;
    size_t dma_max_bits                       = 1u << 18;
    size_t queue_capacity                     = 0;
    size_t max_queued                         = 0;
    size_t ready                              = 0;
    size_t queue_attempts                     = 0;
    size_t fail_queue_attempt                 = 0;
    esp_err_t next_result_error               = ESP_OK;
    esp_err_t result_error_without_descriptor = ESP_OK;
    esp_err_t next_poll_data_error            = ESP_OK;
    int configured_freq_khz                   = 0;
    int effective_freq_khz                    = 0;
    uint8_t next_rx_byte                      = 0x40;
    std::vector<spi_transaction_t*> queued;
    std::vector<size_t> tx_lengths;
    std::vector<std::pair<size_t, size_t>> data_lengths;
    std::vector<uint8_t> transmitted;
    std::vector<uint8_t> variable_dummy_bits;  ///< dummy_bits of each SPI_TRANS_VARIABLE_DUMMY transaction.
    std::vector<std::string> call_order;
    /// GPIO sampled at every send (-1: none). Point it at the D/C pin to see
    /// which level each phase went out with.
    int level_watch_pin = -1;
    /// One entry per send while a pin is watched: {"meta" | "poll_data" |
    /// "queue", level of the watched pin at that moment}. "meta" is a polled
    /// command or address phase (SPI_TRANS_USE_TXDATA).
    std::vector<std::pair<std::string, int>> level_at_send;
    size_t acquire_count         = 0;
    size_t release_count         = 0;
    size_t invalid_acquire_count = 0;  ///< Acquired while held (the SDK would never return) or otherwise invalidly.
    size_t invalid_release_count = 0;  ///< Released while not held, with transactions queued, or without a device.
    esp_err_t next_acquire_error = ESP_OK;  ///< Returned once by the next spi_device_acquire_bus.
};

inline FakeSpiMaster& fakeSpiMaster()
{
    static FakeSpiMaster state;
    return state;
}

inline void resetSpiMaster()
{
    fakeSpiMaster()      = {};
    gpioConfigCalledMask = 0;
    gpioDirectionHook    = nullptr;
}

inline bool validSpiMasterLengths(const FakeSpiMaster& state, const spi_transaction_t& transaction)
{
    if (transaction.length > state.dma_max_bits || transaction.rxlength > state.dma_max_bits) {
        return false;
    }
    // ESP-IDF v6.0 and later reject this on several chips (SPI_LL_TX_MINI_EXTRA_BITS == 2).
    if (transaction.length % 8u == 1u) {
        return false;
    }
    if ((state.device_flags & SPI_DEVICE_HALFDUPLEX) != 0) {
        return state.half_duplex_both_supported || transaction.length == 0 || transaction.rxlength == 0;
    }
    return transaction.rxlength <= transaction.length;
}

// Samples the watched pin as the wire would see it when this send starts.
// Both GPIO write paths of the fake (driver call and LL) keep gpioHighMask.
inline void recordLevelAtSend(FakeSpiMaster& state, const char* kind)
{
    const int pin = state.level_watch_pin;
    if (pin < 0 || pin >= 64) {
        return;
    }
    state.level_at_send.emplace_back(kind, static_cast<int>((gpioHighMask >> static_cast<unsigned>(pin)) & 1u));
}

inline void captureSpiMasterData(FakeSpiMaster& state, const spi_transaction_t& transaction)
{
    state.data_lengths.emplace_back(transaction.length, transaction.rxlength);
    state.tx_flags.push_back(transaction.flags);
    if (transaction.tx_buffer != nullptr) {
        auto* bytes       = static_cast<const uint8_t*>(transaction.tx_buffer);
        const size_t size = transaction.length / 8u;
        state.tx_lengths.push_back(size);
        state.transmitted.insert(state.transmitted.end(), bytes, bytes + size);
    }
    if (transaction.rx_buffer != nullptr) {
        std::memset(transaction.rx_buffer, state.next_rx_byte++, transaction.rxlength / 8u);
    }
}

}  // namespace lhal_hostharness

inline esp_err_t spi_bus_initialize(spi_host_device_t, const spi_bus_config_t* config, int)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (state.bus_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    state.bus_initialized   = true;
    state.bus_max_transfer  = static_cast<size_t>(config->max_transfer_sz);
    state.bus_flags         = config->flags;
    state.bus_quadwp_io_num = config->quadwp_io_num;
    state.bus_quadhd_io_num = config->quadhd_io_num;
    state.call_order.emplace_back("spi_bus_initialize");
    return ESP_OK;
}

inline esp_err_t spi_bus_free(spi_host_device_t)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (!state.bus_initialized || state.device_added) {
        return ESP_ERR_INVALID_STATE;
    }
    state.bus_initialized = false;
    state.call_order.emplace_back("spi_bus_free");
    return ESP_OK;
}

inline esp_err_t spi_bus_add_device(spi_host_device_t, const spi_device_interface_config_t* config,
                                    spi_device_handle_t* out_handle)
{
    static spi_device_t device;
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (!state.bus_initialized || state.device_added || out_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    state.device_added        = true;
    state.device_flags        = config->flags;
    state.queue_capacity      = static_cast<size_t>(config->queue_size);
    state.configured_freq_khz = config->clock_speed_hz / 1000;
    *out_handle               = &device;
    state.call_order.emplace_back("spi_bus_add_device");
    return ESP_OK;
}

inline esp_err_t spi_bus_remove_device(spi_device_handle_t)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (!state.device_added || state.bus_acquired || !state.queued.empty()) {
        return ESP_ERR_INVALID_STATE;
    }
    state.device_added = false;
    state.call_order.emplace_back("spi_bus_remove_device");
    return ESP_OK;
}

inline esp_err_t spi_device_acquire_bus(spi_device_handle_t device, TickType_t wait)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (state.next_acquire_error != ESP_OK) {
        const auto err           = state.next_acquire_error;
        state.next_acquire_error = ESP_OK;
        return err;
    }
    if (device == nullptr || !state.device_added || state.bus_acquired || !state.queued.empty() ||
        wait != portMAX_DELAY) {
        ++state.invalid_acquire_count;
        return ESP_ERR_INVALID_ARG;
    }
    ++state.acquire_count;
    state.bus_acquired = true;
    state.call_order.emplace_back("spi_device_acquire_bus");
    return ESP_OK;
}

inline void spi_device_release_bus(spi_device_handle_t device)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (device == nullptr || !state.device_added || !state.bus_acquired || !state.queued.empty())
        ++state.invalid_release_count;
    ++state.release_count;
    state.bus_acquired = false;
    state.call_order.emplace_back("spi_device_release_bus");
}

inline esp_err_t spi_bus_get_max_transaction_len(spi_host_device_t, size_t* max_bytes)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (!state.device_added || max_bytes == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    *max_bytes = std::min(state.bus_max_transfer, state.dma_max_bits / 8u);
    return ESP_OK;
}

inline esp_err_t spi_device_get_actual_freq(spi_device_handle_t device, int* freq_khz)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (device == nullptr || !state.device_added || freq_khz == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    *freq_khz = state.effective_freq_khz != 0 ? state.effective_freq_khz : state.configured_freq_khz;
    return ESP_OK;
}

inline esp_err_t spi_device_queue_trans(spi_device_handle_t device, spi_transaction_t* transaction, TickType_t)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (device == nullptr || !state.device_added || transaction == nullptr ||
        !lhal_hostharness::validSpiMasterLengths(state, *transaction)) {
        return ESP_ERR_INVALID_ARG;
    }
    ++state.queue_attempts;
    if (state.queue_attempts == state.fail_queue_attempt) {
        return ESP_ERR_NO_MEM;
    }
    if (state.queued.size() == state.queue_capacity) {
        return ESP_ERR_TIMEOUT;
    }
    if (std::find(state.queued.begin(), state.queued.end(), transaction) != state.queued.end()) {
        return ESP_ERR_INVALID_STATE;
    }
    state.queued.push_back(transaction);
    state.max_queued = std::max(state.max_queued, state.queued.size());
    state.call_order.emplace_back("queue");
    lhal_hostharness::recordLevelAtSend(state, "queue");
    return ESP_OK;
}

inline esp_err_t spi_device_get_trans_result(spi_device_handle_t device, spi_transaction_t** out, TickType_t wait)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (device == nullptr || !state.device_added || out == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    state.call_order.emplace_back(wait == 0 ? "poll_result" : "wait_result");
    if (state.result_error_without_descriptor != ESP_OK) {
        return state.result_error_without_descriptor;
    }
    if (state.queued.empty() || (wait == 0 && state.ready == 0)) {
        return ESP_ERR_TIMEOUT;
    }
    if (state.ready != 0) {
        --state.ready;
    }
    auto* completed = state.queued.front();
    state.queued.erase(state.queued.begin());
    // Inspect the TX buffer at completion, while the driver still owns its
    // descriptor. Premature slot reuse must corrupt the captured byte stream.
    lhal_hostharness::captureSpiMasterData(state, *completed);
    *out = completed;
    state.call_order.emplace_back("complete");
    return std::exchange(state.next_result_error, ESP_OK);
}

inline esp_err_t spi_device_polling_transmit(spi_device_handle_t device, spi_transaction_t* transaction)
{
    auto& state = lhal_hostharness::fakeSpiMaster();
    if (device == nullptr || !state.device_added || transaction == nullptr || !state.queued.empty()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!lhal_hostharness::validSpiMasterLengths(state, *transaction)) {
        return ESP_ERR_INVALID_ARG;
    }
    state.call_order.emplace_back("polling_transmit");
    if ((transaction->flags & SPI_TRANS_USE_TXDATA) != 0) {
        state.tx_flags.push_back(transaction->flags);
        lhal_hostharness::recordLevelAtSend(state, "meta");
    }
    if ((transaction->flags & SPI_TRANS_VARIABLE_DUMMY) != 0) {
        const auto* ext = reinterpret_cast<const spi_transaction_ext_t*>(transaction);
        state.variable_dummy_bits.push_back(ext->dummy_bits);
    }
    if ((transaction->flags & SPI_TRANS_USE_TXDATA) == 0 &&
        (transaction->tx_buffer != nullptr || transaction->rx_buffer != nullptr)) {
        state.call_order.emplace_back("poll_data");
        if (state.next_poll_data_error != ESP_OK) {
            auto err                   = state.next_poll_data_error;
            state.next_poll_data_error = ESP_OK;
            return err;
        }
        lhal_hostharness::recordLevelAtSend(state, "poll_data");
        lhal_hostharness::captureSpiMasterData(state, *transaction);
    }
    return ESP_OK;
}
