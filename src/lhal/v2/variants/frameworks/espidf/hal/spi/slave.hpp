// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_HPP

#include "../../detail/espidf_version.hpp"
#include "../../../../../hal/memory/allocator.hpp"
#include "../../../../../hal/spi/slave.hpp"
#include "spi.hpp"

// SPI slave is full-duplex on every ESP32-family SoC (driver/spi_slave.h), so
// unlike the I2C slave there is no per-SoC backend split. The half-duplex
// register-map model (spi_slave_hd, HW v2 only) is intentionally out of scope.
// Floor ESP-IDF 5.5: stopDriver() needs spi_slave_disable(), which the
// release-v5.4 branch does not declare yet (measured on its latest patch); an
// earlier 5.4 floor broke every 5.4 build.
#if defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS) && __has_include(<driver/spi_slave.h>) && \
    __has_include(<esp_private/spi_slave_internal.h>)
#define LHAL_ESPIDF_SPI_HAS_SLAVE 1
#elif defined(ESP_PLATFORM) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0) && \
    __has_include(<driver/spi_slave.h>) && __has_include(<esp_private/spi_slave_internal.h>)
#define LHAL_ESPIDF_SPI_HAS_SLAVE 1
#else
#define LHAL_ESPIDF_SPI_HAS_SLAVE 0
#endif

#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_SPI_SLAVE_HOST_HARNESS)) && LHAL_ESPIDF_SPI_HAS_SLAVE

#include <atomic>
#include <driver/spi_slave.h>
#include <soc/soc_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::spi {

/*! @brief ESP-IDF full-duplex SPI slave with an Access-scoped receive worker.

  init() owns only configuration and bounce-buffer preparation. beginOperation()
  starts the peripheral and a fixed one-descriptor worker; endOperation() stops
  requeueing and disables new wire acceptance during bounded close cleanup.
  When CS is idle it resets and frees the driver queue, so an unclocked
  descriptor cannot outlive its storage. An in-flight CS-low close reports
  UNSUPPORTED and defers queue cleanup to a later close. Queue/event updates happen
  in worker task context. The ESP-IDF ISR callback only wakes that worker.
 */
class SpiSlaveBus_espidf : public spi::ISlaveBus {
public:
    // DMA-capable bounce-buffer capacity (per direction).
    //
    // 32767, not 32768: the transfer length lives in an 18-bit register field
    // that stores (bit_num - 1) on this chip family. The exact maximum boundary
    // has corrupted transfers on ESP32-S3 hardware while 32767 bytes is clean.
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    static constexpr size_t kDescriptorAlignment = memory::detail::kTempAlignment;
#else
    static constexpr size_t kDescriptorAlignment = 1;
#endif
    static constexpr size_t kBounceCapacity = 32767 & ~(kDescriptorAlignment - 1);

    SpiSlaveBus_espidf() = default;
    ~SpiSlaveBus_espidf() override
    {
        if (teardownBackend().disposition != bus::CloseDisposition::Success) {
            abandonDriverOwnedStorage();
        }
    }

    result_t<void> init(const spi::SlaveBusConfig& cfg) override;
    result_t<void> close(void)
    {
        return bus::IBus::close();
    }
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
        return _config.controller;
    }
    bus::BusCapabilities capabilities(void) const override
    {
        return bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()}
            .enable(bus::BusFeature::SlaveByteTx)
            .enable(bus::BusFeature::SlaveByteRx)
            .enable(bus::BusFeature::SlaveFrameTx)
            .enable(bus::BusFeature::SlaveFrameRx)
            .setLimit(bus::BusLimit::MaxSlaveTransactionBytes, static_cast<uint32_t>(kBounceCapacity))
            .build();
    }

    bool isBroken(void) const override
    {
        return bus::IBus::isBroken() || _driver_broken.load(std::memory_order_acquire);
    }

protected:
    bus::WaitFor _slavePreparationWait() const override
    {
        // 100 ms allows worker scheduling and the first driver queue operation,
        // matching the scheduler allowance for stopping the worker during an abort.
        return bus::WaitFor::ms(100);
    }

    result_t<void> beginOperationBackend(bus::OperationContext<spi::SlaveAccessConfig>& context) override;
    bus::EndResult endOperationBackend(bus::OperationContext<spi::SlaveAccessConfig>& context,
                                       const bus::OperationRuntime& close_budget) override;
    bus::CloseOutcome closeBackend(void) override
    {
        return teardownBackend();
    }

private:
    bus::CloseOutcome teardownBackend(void);
    result_t<void> resetForInitialization(void);
    static constexpr size_t descriptorBytes(size_t bytes)
    {
        return (bytes + kDescriptorAlignment - 1) & ~(kDescriptorAlignment - 1);
    }

    static constexpr size_t kBounceStorageCapacity = (kBounceCapacity + 3u) & ~size_t{3u};
    static constexpr uint32_t kAbortWorkerGraceMs  = 100;

    enum class WorkerState : uint8_t { Stopped, Starting, Running, Failed };

    struct OperationState {
        std::atomic<uint32_t> gate{uint32_t{1} << 31};
        std::atomic<TaskHandle_t> worker{nullptr};
        std::atomic<bool> transaction_completed{false};
        ::spi_slave_transaction_t transaction{};
        ::spi_host_device_t _host{};
        uint8_t* tx_bounce = nullptr;
        uint8_t* rx_bounce = nullptr;
        uint8_t fill_byte  = 0;
        std::atomic<uint32_t> accessor_gate{0};
        bool _tx_frame_queued    = false;
        size_t _tx_payload_bytes = 0;
        size_t _tx_frame_bytes   = 0;
        uint32_t _frame_id       = 0;

        std::atomic<WorkerState> _worker_state{WorkerState::Stopped};
        std::atomic<bool> _accepting{false};
        std::atomic<error::error_t> _worker_error{error::error_t::OK};

        spi::SlaveAccessConfig _access_config{};
        uint32_t _generation = 0;
        std::atomic<SpiSlaveAccessor*> _accessor{nullptr};
        void workerLoop();
        error::error_t prepareAndQueue();
        error::error_t completeTransaction();
        void publish(slave::SlaveEvent events);
        SpiSlaveAccessor* borrowAccessor();
        void returnAccessor();
    };

    static void workerEntry(void* arg);
    static void postTransaction(::spi_slave_transaction_t* transaction);
    void detachAccessor();
    void closeCallbackGate();
    bool waitForCallbackDrain(uint32_t timeout_ms);
    error::error_t abortOperation();
    bool deleteStoppedWorker();
    bool waitForWorkerStop(uint32_t timeout_ms);
    error::error_t stopDriver();
    void abandonDriverOwnedStorage();

    ::spi_host_device_t _host = SPI2_HOST;
    bool _configured          = false;
    bool _driver_active       = false;
    bool _driver_enabled      = false;
    std::atomic<bool> _driver_broken{false};

    struct BounceDeleter {
        void operator()(uint8_t* storage) const;
    };
    std::unique_ptr<uint8_t, BounceDeleter> _tx_bounce;
    std::unique_ptr<uint8_t, BounceDeleter> _rx_bounce;

    // Exactly one descriptor is outstanding. It and both buffers outlive the
    // driver queue even when the master never asserts CS.
    OperationState* _callback_state               = nullptr;
    uint32_t _frame_id                            = 0;
    TaskHandle_t _worker_task                     = nullptr;
    static constexpr uint32_t kCallbackGateClosed = uint32_t{1} << 31;
    static constexpr uint32_t kCallbackGateCount  = ~kCallbackGateClosed;
};

// The slave backend is constructed directly and is not part of the pooled
// hardware-controller facade.

}  // namespace lhal::v2::spi

#endif  // ESP_PLATFORM || host harness

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_SPI_SLAVE_HPP
