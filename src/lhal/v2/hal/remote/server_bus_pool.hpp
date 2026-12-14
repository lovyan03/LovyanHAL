// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_BUS_POOL_HPP_
#define LHAL_REMOTE_SERVER_BUS_POOL_HPP_

#include "remote.hpp"

#ifndef LHAL_CONFIG_REMOTE_SERVER_BUS_MAX
#define LHAL_CONFIG_REMOTE_SERVER_BUS_MAX 16
#endif
static_assert(LHAL_CONFIG_REMOTE_SERVER_BUS_MAX >= 1 && LHAL_CONFIG_REMOTE_SERVER_BUS_MAX <= 254,
              "LHAL_CONFIG_REMOTE_SERVER_BUS_MAX must be within 1..254");

namespace lhal::v2 {
class Hal;
}

// arduino-esp32 only (see server_bus_pool.inl's HAS_ARDUINO_PROVIDER_):
// other Arduino cores (RP2040 / SAMD51) declare SPIClass inside their own
// `arduino::` namespace, not the global namespace — a bare forward-declare
// here would create a spurious, incompatible global ::SPIClass distinct
// from the real type once <SPI.h> is included elsewhere in the same TU.
#if defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO && defined(ESP_PLATFORM)
class TwoWire;
class SPIClass;
#endif

namespace lhal::v2::remote {

using error_t = error::error_t;

static constexpr size_t kServerBusPoolSlots = bytecode::kMaxBusBindings;
static constexpr size_t kServerPinConfigMax = 16;

using pins_claimed_fn_t = void (*)(void* ctx, const types::gpio_number_t* pins, size_t count);

// ---- physical pool ----------------------------------------------------------

struct PhysBusSlot {
    types::bus_kind_t kind = types::bus_kind_t::Unknown;
    bus::BusHandleToken handle{};
    uint8_t refcount = 0;
    bool used        = false;
    bool quarantined = false;  ///< Diagnostic snapshot from the last release/retry; registry is authoritative.
    bool adopted     = false;
    uint8_t cfg[kServerPinConfigMax]{};
    uint8_t cfg_len = 0;
};

struct ServerPhysicalBusPool {
    //! The target Hal must be bound locally before servicing requests and outlive the pool.
    //! A null target selects the default Hal. Last wire release closes only a pool-created bus.
    //! End the Hal or close the handle explicitly to retire an adopted or quarantined bus.
    //! With the Arduino portable provider, dynamic creation uses the default Wire and SPI once each.
    //! Register additional initialized controllers with adoptI2C or adoptSPI.
    explicit ServerPhysicalBusPool(Hal* target = nullptr);
    ServerPhysicalBusPool(const ServerPhysicalBusPool&)            = delete;
    ServerPhysicalBusPool& operator=(const ServerPhysicalBusPool&) = delete;

    Hal& hal;
    PhysBusSlot slots[LHAL_CONFIG_REMOTE_SERVER_BUS_MAX]{};

#if defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO && defined(ESP_PLATFORM)
    //! Register an externally initialized TwoWire with its physical pin claim.
    //! The pool borrows it only; pin setup and begin/end stay with the caller.
    result_t<void> adoptI2C(::TwoWire& wire, types::gpio_number_t scl, types::gpio_number_t sda);
    result_t<void> adoptSPI(::SPIClass& spi, types::gpio_number_t clk, types::gpio_number_t mosi,
                            types::gpio_number_t miso);
#endif
};

// ---- I2C pool ---------------------------------------------------------------

struct I2CSlot : private bus::detail::AccessConfigSeed {
    bool used                       = false;
    uint8_t bus_id                  = 0;
    uint8_t phys                    = bus::BusHandleToken::kInvalidSlot;
    i2c::MasterAccessConfig acc_cfg = makeUnconfiguredAccessConfig<i2c::MasterAccessConfig>();
    alignas(i2c::MasterAccessor) uint8_t acc_buf[sizeof(i2c::MasterAccessor)];
    i2c::MasterAccessor* acc = nullptr;
};

result_t<void> createI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx);

result_t<void> releaseI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                          bytecode::BytecodeRunner& runner);

// ---- SPI pool ---------------------------------------------------------------

struct SPISlot : private bus::detail::AccessConfigSeed {
    bool used                       = false;
    uint8_t bus_id                  = 0;
    uint8_t phys                    = bus::BusHandleToken::kInvalidSlot;
    spi::MasterAccessConfig acc_cfg = makeUnconfiguredAccessConfig<spi::MasterAccessConfig>();
    alignas(spi::MasterAccessor) uint8_t acc_buf[sizeof(spi::MasterAccessor)];
    spi::MasterAccessor* acc = nullptr;
};

result_t<void> createSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx);

result_t<void> releaseSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                          bytecode::BytecodeRunner& runner);

// ---- UART pool --------------------------------------------------------------

struct UARTSlot : private bus::detail::AccessConfigSeed {
    bool used                  = false;
    uint8_t bus_id             = 0;
    uint8_t phys               = bus::BusHandleToken::kInvalidSlot;
    uart::AccessConfig acc_cfg = makeUnconfiguredAccessConfig<uart::AccessConfig>();
    alignas(uart::Accessor) uint8_t acc_buf[sizeof(uart::Accessor)];
    uart::Accessor* acc = nullptr;
};

result_t<void> createUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                          Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx);

result_t<void> releaseUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                           bytecode::BytecodeRunner& runner);

// ---- I2S pool ---------------------------------------------------------------

struct I2SSlot : private bus::detail::AccessConfigSeed {
    bool used                 = false;
    uint8_t bus_id            = 0;
    uint8_t phys              = bus::BusHandleToken::kInvalidSlot;
    i2s::AccessConfig acc_cfg = makeUnconfiguredAccessConfig<i2s::AccessConfig>();
    alignas(i2s::Accessor) uint8_t acc_buf[sizeof(i2s::Accessor)];
    alignas(i2s::TxAccessor) uint8_t tx_buf[sizeof(i2s::TxAccessor)];
    alignas(i2s::RxAccessor) uint8_t rx_buf[sizeof(i2s::RxAccessor)];
    i2s::Accessor* acc  = nullptr;
    i2s::TxAccessor* tx = nullptr;
    i2s::RxAccessor* rx = nullptr;
};

result_t<void> createI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx);

result_t<void> releaseI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                          bytecode::BytecodeRunner& runner);

// ---- PDM pool ---------------------------------------------------------------

struct PDMSlot : private bus::detail::AccessConfigSeed {
    bool used                 = false;
    uint8_t bus_id            = 0;
    uint8_t phys              = bus::BusHandleToken::kInvalidSlot;
    pdm::AccessConfig acc_cfg = makeUnconfiguredAccessConfig<pdm::AccessConfig>();
    alignas(pdm::RxAccessor) uint8_t rx_buf[sizeof(pdm::RxAccessor)];
    pdm::RxAccessor* rx = nullptr;
};

result_t<void> createPDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx);
result_t<void> releasePDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                          bytecode::BytecodeRunner& runner);

// ---- unified pool -----------------------------------------------------------

struct ServerBusPool {
    I2CSlot i2c[kServerBusPoolSlots];
    SPISlot spi[kServerBusPoolSlots];
    UARTSlot uart[kServerBusPoolSlots];
    I2SSlot i2s[kServerBusPoolSlots];
    PDMSlot pdm[kServerBusPoolSlots];
    Server* server                    = nullptr;
    ServerPhysicalBusPool* phys       = nullptr;
    pins_claimed_fn_t pins_claimed_fn = nullptr;
    void* pins_claimed_ctx            = nullptr;

    result_t<void> releaseAll();
    spi::MasterAccessor* findSPIAccessor(uint8_t bus_id) const;
    static result_t<void> handler(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                  data::ConstDataSpan pin_config);
};

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_BUS_POOL_HPP_
