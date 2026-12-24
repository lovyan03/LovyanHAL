// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_SPI_SLAVE_HPP_
#define LHAL_HAL_V2_SPI_SLAVE_HPP_

#include "types.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/global_registry.hpp"
#include "../error.hpp"
#include "../service/service.hpp"
#include "../slave/event.hpp"
#include "../slave/queue.hpp"
#include "../types.hpp"

#include <stddef.h>
#include <stdint.h>
#include <utility>

namespace lhal::v2::spi {

class SpiSlaveAccessor;

using SlaveBusHandle = bus::TypedBusHandle<types::bus_kind_t::SPI, bus::BusRole::Slave>;

struct SlaveBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_clk  = -1;
    types::gpio_number_t pin_mosi = -1;
    types::gpio_number_t pin_miso = -1;
    types::gpio_number_t pin_cs   = -1;
    Mode spi_mode                 = Mode::Mode0;
    BitOrder bit_order            = BitOrder::MsbFirst;
    int8_t controller             = -1;
    uint8_t tx_fill_byte          = 0x00;

    constexpr SlaveBusConfig() : bus::IBusConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the clock pin. */
    constexpr SlaveBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the MOSI pin. */
    constexpr SlaveBusConfig& setPinMosi(types::gpio_number_t value) &
    {
        pin_mosi = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinMosi(types::gpio_number_t value) &&
    {
        return std::move(setPinMosi(value));
    }

    /*! @brief Set the MISO pin. */
    constexpr SlaveBusConfig& setPinMiso(types::gpio_number_t value) &
    {
        pin_miso = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinMiso(types::gpio_number_t value) &&
    {
        return std::move(setPinMiso(value));
    }

    /*! @brief Set the chip-select pin. */
    constexpr SlaveBusConfig& setPinCs(types::gpio_number_t value) &
    {
        pin_cs = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setPinCs(types::gpio_number_t value) &&
    {
        return std::move(setPinCs(value));
    }

    /*! @brief Set the SPI clock polarity and phase mode. */
    constexpr SlaveBusConfig& setSpiMode(Mode value) &
    {
        spi_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setSpiMode(Mode value) &&
    {
        return std::move(setSpiMode(value));
    }

    /*! @brief Set the SPI bit transmission order. */
    constexpr SlaveBusConfig& setBitOrder(BitOrder value) &
    {
        bit_order = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setBitOrder(BitOrder value) &&
    {
        return std::move(setBitOrder(value));
    }

    /*! @brief Set the hardware controller index. */
    constexpr SlaveBusConfig& setController(int8_t value) &
    {
        controller = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setController(int8_t value) &&
    {
        return std::move(setController(value));
    }

    /*! @brief Set the slave TX fill byte. */
    constexpr SlaveBusConfig& setTxFillByte(uint8_t value) &
    {
        tx_fill_byte = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveBusConfig setTxFillByte(uint8_t value) &&
    {
        return std::move(setTxFillByte(value));
    }
};

struct SlaveAccessConfig : public bus::IAccessConfig {
    uint32_t transaction_bytes = 4096;
    slave::QueueMode tx_mode   = slave::QueueMode::Byte;
    slave::QueueMode rx_mode   = slave::QueueMode::Frame;

    constexpr SlaveAccessConfig() : bus::IAccessConfig{types::bus_kind_t::SPI}
    {
    }

    /*! @brief Set the maximum SPI slave transaction size in bytes. */
    constexpr SlaveAccessConfig& setTransactionBytes(uint32_t value) &
    {
        transaction_bytes = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveAccessConfig setTransactionBytes(uint32_t value) &&
    {
        return std::move(setTransactionBytes(value));
    }

    /*! @brief Set the slave TX queue mode. */
    constexpr SlaveAccessConfig& setTxMode(slave::QueueMode value) &
    {
        tx_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveAccessConfig setTxMode(slave::QueueMode value) &&
    {
        return std::move(setTxMode(value));
    }

    /*! @brief Set the slave RX queue mode. */
    constexpr SlaveAccessConfig& setRxMode(slave::QueueMode value) &
    {
        rx_mode = value;
        return *this;
    }

    /*! @overload */
    constexpr SlaveAccessConfig setRxMode(slave::QueueMode value) &&
    {
        return std::move(setRxMode(value));
    }
};

struct ISlaveBus : public bus::IBus {
    bus::BusRole busRole(void) const override
    {
        return bus::BusRole::Slave;
    }
    const SlaveBusConfig& getConfig() const override
    {
        return _config;
    }

    virtual result_t<void> init(const SlaveBusConfig& cfg) = 0;
    result_t<void> beginOperation(bus::OperationContext<SlaveAccessConfig>& context)
    {
        if (!detail::validModeAndBitOrder(_config.spi_mode, _config.bit_order)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        auto registered = _operation_slot.registerContext(context, this, _lock_owner);
        if (!registered.has_value()) {
            return registered;
        }
        auto begun = beginOperationBackend(context);
        if (!begun.has_value()) {
            _operation_slot.invalidate(context);
        }
        return begun;
    }
    bus::EndResult endOperation(bus::OperationContext<SlaveAccessConfig>& context,
                                const bus::OperationRuntime& close_budget)
    {
        if (!_operation_slot.valid(context, this, _lock_owner)) {
            if (_operation_slot.registered(context, this)) {
                if (_operation_slot.restoreRegisteredRuntime(context, this, _lock_owner)) {
                    (void)endOperationBackend(context, close_budget);
                }
                _operation_slot.invalidate(context);
            }
            return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
        }
        auto ended = endOperationBackend(context, close_budget);
        _operation_slot.invalidate(context);
        return ended;
    }

protected:
    virtual result_t<void> beginOperationBackend(bus::OperationContext<SlaveAccessConfig>& context)
    {
        (void)context;
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    virtual bus::EndResult endOperationBackend(bus::OperationContext<SlaveAccessConfig>& context,
                                               const bus::OperationRuntime& close_budget)
    {
        (void)close_budget;
        (void)context;
        return bus::EndResult::failure(error::error_t::UNSUPPORTED, bus::EndState::NotRun);
    }
    bus::IAccessor& operationOwner(bus::OperationContext<SlaveAccessConfig>& context)
    {
        return bus::OperationSlot::contextOwner(context);
    }

    SlaveBusConfig _config;
    bus::OperationSlot _operation_slot;
};

/*!
  @brief Long-lived SPI slave endpoint backed by caller-owned SPSC queues.

  `startListening()` starts accepting CS-delimited master transactions and
  `stopListening(frame_grace)` stops the peripheral before releasing the bus.
  Local queue I/O is non-blocking and remains available while inactive, allowing
  TX preload and post-stop RX drain. One application task owns both local queue
  endpoints; backend ISR/task code owns the opposite endpoints.
 */
class SpiSlaveAccessor : public bus::IAccessor {
public:
    SpiSlaveAccessor(ISlaveBus& bus, slave::QueueStorage<> tx_storage, slave::QueueStorage<> rx_storage,
                     const SlaveAccessConfig& config = {});
    SpiSlaveAccessor(SlaveBusHandle bus, slave::QueueStorage<> tx_storage, slave::QueueStorage<> rx_storage,
                     const SlaveAccessConfig& config = {});
    ~SpiSlaveAccessor();
    SpiSlaveAccessor(const SpiSlaveAccessor&)            = delete;
    SpiSlaveAccessor& operator=(const SpiSlaveAccessor&) = delete;

    [[nodiscard]] result_t<void> bind(SlaveBusHandle bus);
    [[nodiscard]] result_t<void> unbind();

    const SlaveAccessConfig& getConfig() const override;
    [[nodiscard]] result_t<void> setConfig(const SlaveAccessConfig& config);
    ISlaveBus& getBus() const;

    /*! @brief Start reception without waiting for a contending lock (returns BUSY if contended). */
    [[nodiscard]] result_t<void> startListening();
    /*! @brief Stop reception, waiting up to `frame_grace` for an in-flight master transaction. */
    bus::EndResult stopListening(bus::Wait frame_grace);
    bool isListening() const;

    result_t<size_t> write(data::ConstDataSpan src);
    [[nodiscard]] result_t<size_t> read(data::DataSpan dst);
    [[nodiscard]] size_t readable() const;
    [[nodiscard]] size_t writable() const;

    slave::FrameSinkView txFrames();
    slave::FrameSourceView rxFrames();
    result_t<void> clearTx();
    result_t<void> clearRx();
    slave::QueueStatus txStatus() const;
    slave::QueueStatus rxStatus() const;
    slave::QueueStatus clearTxStatus();
    slave::QueueStatus clearRxStatus();

    result_t<void> setEventCallback(slave::SlaveEventCallback callback, void* user);
    result_t<void> dispatchEvents();
    result_t<void> acknowledgeEvents(slave::SlaveEvent events);
    service::IService& eventService();

    // Backend endpoint. Applications should use the byte/frame views above.
    slave::SlaveQueue& backendTxQueue();
    slave::SlaveQueue& backendRxQueue();
    slave::SlaveEventEndpoint& backendEvents();

private:
    void initQueues(slave::QueueStorage<> tx_storage, slave::QueueStorage<> rx_storage,
                    const SlaveAccessConfig& config);
    result_t<void> _startListeningLocked();
    static slave::SlaveEventInfo probeEventLevel(void* user, uint32_t generation);

    bus::OperationContext<SlaveAccessConfig> context_;
    slave::SlaveQueue tx_queue_{};
    slave::SlaveQueue rx_queue_{};
    slave::SlaveEventEndpoint events_{};
    error::error_t queue_bind_error_ = error::error_t::OK;
};

/// Same spelling as `i2c::SlaveAccessor`; `SpiSlaveAccessor` stays valid.
using SlaveAccessor = SpiSlaveAccessor;

}  // namespace lhal::v2::spi

#include "slave.inl"

#endif  // LHAL_HAL_V2_SPI_SLAVE_HPP_
