// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_BUS_POOL_INL_
#define LHAL_REMOTE_SERVER_BUS_POOL_INL_

#include "lhal/v2/hal/remote/server_bus_pool.hpp"

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/hal_core.hpp"

#include <cstring>
#include <new>

// Arduino only counts as an active bus provider when it is
// arduino-esp32: this remote server implementation assumes ESP-IDF-family
// SPI/Wire APIs underneath the Arduino surface. Other Arduino cores (RP2040 /
// SAMD51, see _checker.hpp's variant allowlist) fall through to the
// "!HAS_ACTIVE_PROVIDER_" paths below instead.
#if ((defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO) && defined(ESP_PLATFORM)) || \
    (defined(LHAL_FRAMEWORK_HAS_ESPIDF) && LHAL_FRAMEWORK_HAS_ESPIDF) ||                              \
    (defined(LHAL_FRAMEWORK_HAS_POSIX) && LHAL_FRAMEWORK_HAS_POSIX)
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_ 1
#else
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_ 0
#endif

#if defined(LHAL_FRAMEWORK_HAS_ARDUINO) && LHAL_FRAMEWORK_HAS_ARDUINO && defined(ESP_PLATFORM)
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_ 1
#else
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_ 0
#endif

#if defined(LHAL_FRAMEWORK_HAS_ESPIDF) && LHAL_FRAMEWORK_HAS_ESPIDF
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ 1
#else
#define LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ 0
#endif

namespace lhal::v2::remote {

namespace detail {

template <class Config, class... WireFields>
result_t<void> decodePinConfig(data::ConstDataSpan pin_config, Config& cfg, WireFields... fields)
{
    if (pin_config.size > kServerPinConfigMax) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    return bus::WireCodec<Config>::decode(pin_config, cfg, fields...);
}

// Registration rejects accessor waits above the server's access cap,
// so the fixed defaults stamped on dynamically created accessors must
// be clamped to it: with a cap below the default, every first creation
// would otherwise be refused by our own default values.
inline bus::WaitFor cappedAccessorWait(Server& server, uint32_t default_ms)
{
    const bus::WaitFor want  = bus::WaitFor::ms(default_ms);
    const bus::WaitFor limit = server.accessWaitLimit();
    if (!limit.representable()) {
        return want;
    }
    return limit.microseconds() < want.microseconds() ? limit : want;
}

template <typename Slot>
Slot* findFreeBinding(Slot* slots)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (!slots[i].used) {
            return &slots[i];
        }
    }
    return nullptr;
}

bool sameConfigBytes(const uint8_t* cfg, uint8_t cfg_len, data::ConstDataSpan pin_config)
{
    if (cfg_len != pin_config.size) {
        return false;
    }
    if (cfg_len == 0) {
        return true;
    }
    return ::memcmp(cfg, pin_config.data, cfg_len) == 0;
}

void appendClaimedPin(types::gpio_number_t* pins, size_t& count, types::gpio_number_t pin)
{
    if (pin < 0) {
        return;
    }
    pins[count++] = pin;
}

void notifyPinsClaimed(pins_claimed_fn_t fn, void* ctx, const types::gpio_number_t* pins, size_t count)
{
    if (fn != nullptr && count != 0) {
        fn(ctx, pins, count);
    }
}

// A wire ID belongs to one connection; the shared pool tracks how many such
// bindings use each wiring. The registry owns the backend and guards its lifetime.
result_t<void> closeSlotHandle(Hal& hal, types::bus_kind_t kind, bus::BusHandleToken handle)
{
    switch (kind) {
        case types::bus_kind_t::I2C:
            return hal.I2C.close(i2c::BusHandle{handle});
        case types::bus_kind_t::SPI:
            return hal.SPI.close(spi::BusHandle{handle});
        case types::bus_kind_t::UART:
            return hal.UART.close(uart::BusHandle{handle});
        case types::bus_kind_t::I2S:
            return hal.I2S.close(i2s::BusHandle{handle});
        case types::bus_kind_t::PDM:
            return hal.PDM.close(pdm::BusHandle{handle});
        default:
            return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
}

template <class Traits, class Acquire>
result_t<uint8_t> acquirePhysical(ServerPhysicalBusPool& pool, const typename Traits::IBusConfig& cfg,
                                  data::ConstDataSpan bytes, Acquire acquire, bool adopt = false)
{
    if (bytes.data == nullptr || bytes.size > kServerPinConfigMax) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    const auto key         = Traits::identityFromConfig(cfg);
    PhysBusSlot* free_slot = nullptr;
    auto& registry         = bus::GlobalBusRegistry::instance();
    for (auto& slot : pool.slots) {
        // end() or an explicit local close may retire an idle adopted or
        // quarantined bus. A new generation must never inherit its metadata.
        if (slot.used && !slot.refcount && !registry.contains(slot.handle)) {
            slot = {};
        }
        if (!slot.used) {
            if (!free_slot) free_slot = &slot;
            continue;
        }
        if (slot.kind == Traits::KIND) {
            typename Traits::IBusConfig previous;
            if (bus::WireCodec<typename Traits::IBusConfig>::decode({slot.cfg, slot.cfg_len}, previous).has_value() &&
                (Traits::identityFromConfig(previous) == key)) {
                if (!adopt && !slot.adopted && !slot.refcount && registry.isLive(slot.handle) &&
                    !sameConfigBytes(slot.cfg, slot.cfg_len, bytes)) {
                    // Different config bytes on the same pins: try retiring
                    // the idle BUSY-leftover bus before declaring a conflict.
                    auto closed = closeSlotHandle(pool.hal, slot.kind, slot.handle);
                    if (closed.has_value() || !registry.contains(slot.handle)) {
                        slot = {};
                        if (!free_slot) free_slot = &slot;
                        continue;
                    }
                    slot.quarantined = !registry.isLive(slot.handle);
                    return lhal::v2::make_unexpected(error_t::INVALID_STATE);
                }
                if (adopt || !registry.isLive(slot.handle) || !sameConfigBytes(slot.cfg, slot.cfg_len, bytes)) {
                    return lhal::v2::make_unexpected(error_t::INVALID_STATE);
                }
                if (slot.refcount == UINT8_MAX) return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
                slot.quarantined = false;
                ++slot.refcount;
                return static_cast<uint8_t>(&slot - pool.slots);
            }
        }
        // Not a reuse hit: if this is an idle pool-owned bus whose earlier
        // release hit BUSY, retry closing it now so it does not keep holding a
        // slot or fixed native claim (e.g. Arduino Wire/SPI) against new pins.
        if (!slot.refcount && !slot.adopted && registry.isLive(slot.handle)) {
            auto closed = closeSlotHandle(pool.hal, slot.kind, slot.handle);
            if (closed.has_value() || !registry.contains(slot.handle)) {
                slot = {};
                if (!free_slot) free_slot = &slot;
            } else {
                slot.quarantined = !registry.isLive(slot.handle);
            }
        }
    }
    if (!free_slot) return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    bool created = false;
    auto handle  = acquire(created);
    if (!handle.has_value()) return lhal::v2::make_unexpected(handle.error());
    free_slot->handle   = handle.value().token();
    free_slot->kind     = Traits::KIND;
    free_slot->adopted  = adopt || !created;
    free_slot->refcount = adopt ? 0 : 1;
    free_slot->used     = true;
    ::memcpy(free_slot->cfg, bytes.data, bytes.size);
    free_slot->cfg_len = static_cast<uint8_t>(bytes.size);
    return static_cast<uint8_t>(free_slot - pool.slots);
}

template <class View>
result_t<void> releasePhysical(ServerPhysicalBusPool& pool, uint8_t index, View& view)
{
    // Statically registered accessors have no physical pool lease to release.
    if (index == bus::BusHandleToken::kInvalidSlot) return {};
    if (index >= LHAL_CONFIG_REMOTE_SERVER_BUS_MAX) return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    auto& slot = pool.slots[index];
    if (!slot.used || !slot.refcount) return {};
    if (slot.kind != View::KIND) return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    if (--slot.refcount || slot.adopted) return {};
    auto closed = view.close(typename View::BusHandle{slot.handle});
    if (!closed.has_value()) {
        // A refusal before teardown leaves a live bus available for retry.
        // A backend can also report BUSY or CLOSED after a partial teardown.
        auto& registry = bus::GlobalBusRegistry::instance();
        if (registry.contains(slot.handle)) {
            slot.quarantined = !registry.isLive(slot.handle);
            return closed;
        }
        if (closed.error() == error_t::CLOSED) closed = {};
    }
    slot = {};
    return closed;
}

#if LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
result_t<uart::BusHandle> acquireUARTBus(Hal& hal, uart::BusConfig cfg, uint8_t port, bool& created)
{
    if (!cfg.rx_buffer_size) cfg.rx_buffer_size = 2048;
    if (!cfg.tx_buffer_size) cfg.tx_buffer_size = 512;
    auto acquire = [&](uint8_t candidate) {
        return bus::detail::PoolBusAcquisition::acquire(
            hal.UART, cfg, created, native::managed(uart::NativePort{static_cast<::uart_port_t>(candidate)}));
    };
    // A zero port on the wire means automatic selection. Prefer spare
    // controllers before using the port normally reserved for the console.
    if (port != 0) return acquire(port);
    for (uint8_t candidate : {1, 2}) {
        auto handle = acquire(candidate);
        if (handle.has_value()) return handle;
    }
    return acquire(0);
}
#endif

}  // namespace detail

ServerPhysicalBusPool::ServerPhysicalBusPool(Hal* target) : hal{target ? *target : getDefaultHal()}
{
}

#if LHAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
result_t<void> ServerPhysicalBusPool::adoptI2C(::TwoWire& wire, types::gpio_number_t scl, types::gpio_number_t sda)
{
    const auto cfg = i2c::BusConfig{}.setPinScl(scl).setPinSda(sda);
    using Codec    = bus::WireCodec<i2c::IBusConfig>;
    uint8_t bytes[Codec::kSize];
    auto encoded = Codec::encode({bytes, sizeof(bytes)}, cfg);
    if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
    auto slot = detail::acquirePhysical<i2c::BusTraits>(
        *this, cfg, {bytes, sizeof(bytes)}, [&](bool&) { return hal.I2C.acquire(cfg, native::borrowed(wire)); }, true);
    if (!slot.has_value()) return lhal::v2::make_unexpected(slot.error());
    return {};
}

result_t<void> ServerPhysicalBusPool::adoptSPI(::SPIClass& spi, types::gpio_number_t clk, types::gpio_number_t mosi,
                                               types::gpio_number_t miso)
{
    const auto cfg = spi::BusConfig{}.setPinClk(clk).setPinMosi(mosi).setPinMiso(miso);
    using Codec    = bus::WireCodec<spi::IBusConfig>;
    uint8_t bytes[Codec::kSize];
    auto encoded = Codec::encode({bytes, sizeof(bytes)}, cfg);
    if (!encoded.has_value()) return lhal::v2::make_unexpected(encoded.error());
    auto slot = detail::acquirePhysical<spi::BusTraits>(
        *this, cfg, {bytes, sizeof(bytes)}, [&](bool&) { return hal.SPI.acquire(cfg, native::borrowed(spi)); }, true);
    if (!slot.has_value()) return lhal::v2::make_unexpected(slot.error());
    return {};
}

#endif

result_t<void> createI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !LHAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
#else
    i2c::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    if (cfg.pin_scl < 0 || cfg.pin_sda < 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    I2CSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    const auto scl = cfg.pin_scl;
    const auto sda = cfg.pin_sda;

    auto phys_index = detail::acquirePhysical<i2c::BusTraits>(phys, cfg, pin_config, [&](bool& created) {
        return bus::detail::PoolBusAcquisition::acquire(phys.hal.I2C, cfg, created);
    });
    if (!phys_index.has_value()) {
        return lhal::v2::make_unexpected(phys_index.error());
    }

    slot->acc_cfg = i2c::MasterAccessConfig{};
    slot->acc =
        new (slot->acc_buf) i2c::MasterAccessor{i2c::BusHandle{phys.slots[phys_index.value()].handle}, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerI2C(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~MasterAccessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = bus::BusHandleToken::kInvalidSlot;
        (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.I2C);
        return reg;
    }
    types::gpio_number_t claimed[2];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, scl);
    detail::appendClaimedPin(claimed, claimed_count, sda);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseI2C(I2CSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const uint8_t phys_index = slots[i].phys;
            runner.unregisterI2C(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~MasterAccessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = bus::BusHandleToken::kInvalidSlot;
            slots[i].used = false;
            return detail::releasePhysical(phys, phys_index, phys.hal.I2C);
        }
    }
    return {};
}

// ---- SPI pool ---------------------------------------------------------------

result_t<void> createSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !LHAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
#else
    spi::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    if (cfg.pin_clk < 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    SPISlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    const auto clk  = cfg.pin_clk;
    const auto mosi = cfg.pin_mosi;
    const auto miso = cfg.pin_miso;

    auto phys_index = detail::acquirePhysical<spi::BusTraits>(phys, cfg, pin_config, [&](bool& created) {
        return bus::detail::PoolBusAcquisition::acquire(phys.hal.SPI, cfg, created);
    });
    if (!phys_index.has_value()) {
        return lhal::v2::make_unexpected(phys_index.error());
    }

    // Default server-side accessor config; per-request admission waits are
    // supplied by the Request envelope (kReqFlagHasWait) at execution time.
    slot->acc_cfg        = spi::MasterAccessConfig{};
    slot->acc_cfg.pin_cs = -1;
    slot->acc_cfg.freq   = 1000000;
    slot->acc =
        new (slot->acc_buf) spi::MasterAccessor{spi::BusHandle{phys.slots[phys_index.value()].handle}, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerSPI(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~MasterAccessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = bus::BusHandleToken::kInvalidSlot;
        (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.SPI);
        return reg;
    }
    types::gpio_number_t claimed[3];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, clk);
    detail::appendClaimedPin(claimed, claimed_count, mosi);
    detail::appendClaimedPin(claimed, claimed_count, miso);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseSPI(SPISlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const uint8_t phys_index = slots[i].phys;
            runner.unregisterSPI(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~MasterAccessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = bus::BusHandleToken::kInvalidSlot;
            slots[i].used = false;
            return detail::releasePhysical(phys, phys_index, phys.hal.SPI);
        }
    }
    return {};
}

// ---- UART pool --------------------------------------------------------------

result_t<void> createUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                          Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
#if !LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)pin_config;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
#else
    uart::IBusConfig cfg;
    uint8_t port = 0;
    auto valid   = detail::decodePinConfig(pin_config, cfg, &port);
    if (!valid.has_value()) {
        return valid;
    }
    UARTSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    const auto tx = cfg.pin_tx;
    const auto rx = cfg.pin_rx;

    auto phys_index = detail::acquirePhysical<uart::BusTraits>(
        phys, cfg, pin_config, [&](bool& created) { return detail::acquireUARTBus(phys.hal, cfg, port, created); });
    if (!phys_index.has_value()) {
        return lhal::v2::make_unexpected(phys_index.error());
    }

    // Default server-side accessor config; per-request admission waits are
    // supplied by the Request envelope (kReqFlagHasWait) at execution time.
    slot->acc_cfg                    = uart::AccessConfig{};
    slot->acc_cfg.baud_rate          = 115200;
    slot->acc_cfg.first_byte_timeout = detail::cappedAccessorWait(server, 100);
    slot->acc_cfg.inter_byte_timeout = detail::cappedAccessorWait(server, 5);
    slot->acc_cfg.write_timeout      = detail::cappedAccessorWait(server, 200);
    slot->acc =
        new (slot->acc_buf) uart::Accessor{uart::BusHandle{phys.slots[phys_index.value()].handle}, slot->acc_cfg};
    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;

    auto reg = server.registerUART(bus_id, *slot->acc);
    if (!reg.has_value()) {
        slot->acc->~Accessor();
        slot->acc  = nullptr;
        slot->used = false;
        slot->phys = bus::BusHandleToken::kInvalidSlot;
        (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.UART);
        return reg;
    }
    types::gpio_number_t claimed[2];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, tx);
    detail::appendClaimedPin(claimed, claimed_count, rx);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseUART(UARTSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id,
                           bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const uint8_t phys_index = slots[i].phys;
            runner.unregisterUART(bus_id);
            if (slots[i].acc != nullptr) {
                slots[i].acc->~Accessor();
                slots[i].acc = nullptr;
            }
            slots[i].phys = bus::BusHandleToken::kInvalidSlot;
            slots[i].used = false;
            return detail::releasePhysical(phys, phys_index, phys.hal.UART);
        }
    }
    return {};
}

// ---- I2S pool ---------------------------------------------------------------

result_t<void> createI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
    i2s::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    const auto bclk = cfg.pin_bclk;
    const auto ws   = cfg.pin_ws;
    const auto dout = cfg.pin_dout;
    const auto din  = cfg.pin_din;
    if (bclk < 0 || ws < 0 || (dout < 0 && din < 0)) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }

#if !LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ || !defined(LHAL_ESPIDF_I2S_HAS_STD) || !LHAL_ESPIDF_I2S_HAS_STD
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
#else
    I2SSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }

    auto phys_index = detail::acquirePhysical<i2s::BusTraits>(phys, cfg, pin_config, [&](bool& created) {
        if (!cfg.rx_buffer_size) cfg.rx_buffer_size = 8192;
        if (!cfg.tx_buffer_size) cfg.tx_buffer_size = 8192;
        return bus::detail::PoolBusAcquisition::acquire(phys.hal.I2S, cfg, created);
    });
    if (!phys_index.has_value()) {
        return lhal::v2::make_unexpected(phys_index.error());
    }

    // Fallback stream parameters. The remote I2S proxy sends BusConfigure in the
    // same script immediately before each BusStreamTransfer, so caller
    // AccessConfig values override these defaults for real transfers.
    // Default server-side accessor config; per-request admission waits are
    // supplied by the Request envelope (kReqFlagHasWait) at execution time.
    slot->acc_cfg                 = i2s::AccessConfig{};
    slot->acc_cfg.sample_rate_hz  = 16000;
    slot->acc_cfg.bits_per_sample = 16;
    slot->acc_cfg.channels        = 2;
    slot->acc_cfg.write_timeout   = detail::cappedAccessorWait(server, 200);
    slot->acc_cfg.read_timeout    = detail::cappedAccessorWait(server, 200);

    const auto bus = i2s::BusHandle{phys.slots[phys_index.value()].handle};
    if (dout >= 0 && din >= 0) {
        slot->acc = new (slot->acc_buf) i2s::Accessor{bus, slot->acc_cfg};
        auto reg  = server.registerI2S(bus_id, *slot->acc);
        if (!reg.has_value()) {
            slot->acc->~Accessor();
            slot->acc = nullptr;
            (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.I2S);
            return reg;
        }
    } else if (dout >= 0) {
        slot->tx = new (slot->tx_buf) i2s::TxAccessor{bus, slot->acc_cfg};
        auto reg = server.registerI2S(bus_id, *slot->tx);
        if (!reg.has_value()) {
            slot->tx->~TxAccessor();
            slot->tx = nullptr;
            (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.I2S);
            return reg;
        }
    } else if (din >= 0) {
        slot->rx = new (slot->rx_buf) i2s::RxAccessor{bus, slot->acc_cfg};
        auto reg = server.registerI2S(bus_id, *slot->rx);
        if (!reg.has_value()) {
            slot->rx->~RxAccessor();
            slot->rx = nullptr;
            (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.I2S);
            return reg;
        }
    }

    slot->bus_id = bus_id;
    slot->phys   = phys_index.value();
    slot->used   = true;
    types::gpio_number_t claimed[4];
    size_t claimed_count = 0;
    detail::appendClaimedPin(claimed, claimed_count, bclk);
    detail::appendClaimedPin(claimed, claimed_count, ws);
    detail::appendClaimedPin(claimed, claimed_count, dout);
    detail::appendClaimedPin(claimed, claimed_count, din);
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, claimed_count);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releaseI2S(I2SSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const uint8_t phys_index = slots[i].phys;
            runner.unregisterI2S(bus_id);
            if (slots[i].acc) {
                slots[i].acc->~Accessor();
                slots[i].acc = nullptr;
            } else if (slots[i].tx) {
                slots[i].tx->~TxAccessor();
                slots[i].tx = nullptr;
            }
            if (slots[i].rx) {
                slots[i].rx->~RxAccessor();
                slots[i].rx = nullptr;
            }
            slots[i].phys = bus::BusHandleToken::kInvalidSlot;
            slots[i].used = false;
            return detail::releasePhysical(phys, phys_index, phys.hal.I2S);
        }
    }
    return {};
}

result_t<void> createPDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, data::ConstDataSpan pin_config,
                         Server& server, pins_claimed_fn_t pins_claimed_fn, void* pins_claimed_ctx)
{
    pdm::IBusConfig cfg;
    auto valid = detail::decodePinConfig(pin_config, cfg);
    if (!valid.has_value()) {
        return valid;
    }
    const auto clk = cfg.pin_clk;
    const auto din = cfg.pin_din;
    if (clk < 0 || din < 0) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
#if !LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_ || !defined(LHAL_ESPIDF_PDM_HAS_RX_PCM) || \
    !LHAL_ESPIDF_PDM_HAS_RX_PCM
    (void)slots;
    (void)phys;
    (void)bus_id;
    (void)server;
    (void)pins_claimed_fn;
    (void)pins_claimed_ctx;
    return lhal::v2::make_unexpected(error_t::UNSUPPORTED);
#else
    PDMSlot* slot = detail::findFreeBinding(slots);
    if (slot == nullptr) {
        return lhal::v2::make_unexpected(error_t::OUT_OF_RESOURCE);
    }
    auto phys_index = detail::acquirePhysical<pdm::BusTraits>(phys, cfg, pin_config, [&](bool& created) {
        if (!cfg.rx_buffer_size) cfg.rx_buffer_size = 8192;
        return bus::detail::PoolBusAcquisition::acquire(phys.hal.PDM, cfg, created);
    });
    if (!phys_index.has_value()) {
        return lhal::v2::make_unexpected(phys_index.error());
    }
    // Default server-side accessor config; per-request admission waits are
    // supplied by the Request envelope (kReqFlagHasWait) at execution time.
    slot->acc_cfg                 = pdm::AccessConfig{};
    slot->acc_cfg.sample_rate_hz  = 16000;
    slot->acc_cfg.bits_per_sample = 16;
    slot->acc_cfg.channels        = 1;
    slot->acc_cfg.read_timeout    = lhal::v2::bus::WaitFor::ms(200);
    const auto bus                = pdm::BusHandle{phys.slots[phys_index.value()].handle};
    slot->rx                      = new (slot->rx_buf) pdm::RxAccessor{bus, slot->acc_cfg};
    auto registered               = server.registerPDM(bus_id, *slot->rx);
    if (!registered.has_value()) {
        slot->rx->~RxAccessor();
        slot->rx = nullptr;
        (void)detail::releasePhysical(phys, phys_index.value(), phys.hal.PDM);
        return registered;
    }
    slot->bus_id                         = bus_id;
    slot->phys                           = phys_index.value();
    slot->used                           = true;
    const types::gpio_number_t claimed[] = {clk, din};
    detail::notifyPinsClaimed(pins_claimed_fn, pins_claimed_ctx, claimed, 2);
    return {};
#endif
}

//! Tear the logical binding down and report what the physical release did.
//!
//! The binding-local teardown (runner unregister, accessor destruction) always
//! completes: those are this pool's own objects and leaking them helps nobody.
//! Only the physical release can fail, and its error is returned so the peer is
//! not told a bus went away while its native resource is still held. Releasing
//! a bus_id that is not bound stays a success -- release is idempotent on the
//! wire.
result_t<void> releasePDM(PDMSlot* slots, ServerPhysicalBusPool& phys, uint8_t bus_id, bytecode::BytecodeRunner& runner)
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (slots[i].used && slots[i].bus_id == bus_id) {
            const uint8_t phys_index = slots[i].phys;
            runner.unregisterPDM(bus_id);
            slots[i].rx->~RxAccessor();
            slots[i].rx   = nullptr;
            slots[i].phys = bus::BusHandleToken::kInvalidSlot;
            slots[i].used = false;
            return detail::releasePhysical(phys, phys_index, phys.hal.PDM);
        }
    }
    return {};
}

//! Release every binding this pool holds, then report the first failure.
//!
//! Disconnect teardown must visit all of them, so a failing release never
//! short-circuits the sweep; the diagnosis is carried out instead of dropped.
//! A partial teardown keeps the physical bus quarantined across connections.
//! An Access that blocked close leaves the live bus available to a later connection.
result_t<void> ServerBusPool::releaseAll()
{
    if (server == nullptr || phys == nullptr) {
        return {};
    }
    auto& runner         = server->runner();
    result_t<void> first = {};
    auto keepFirst       = [&first](const result_t<void>& r) {
        if (!r.has_value() && first.has_value()) {
            first = lhal::v2::make_unexpected(r.error());
        }
    };
    // Every release below tears its logical binding down unconditionally
    // (only the physical release can fail), so the advertised capability
    // is withdrawn for each visited slot as well: a later HelloResp must
    // never offer a dynamic bus this pool no longer holds.
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (i2c[i].used) {
            const uint8_t bus_id = i2c[i].bus_id;
            keepFirst(releaseI2C(i2c, *phys, bus_id, runner));
            server->removeCapability(types::bus_kind_t::I2C, bus_id);
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (spi[i].used) {
            const uint8_t bus_id = spi[i].bus_id;
            keepFirst(releaseSPI(spi, *phys, bus_id, runner));
            server->removeCapability(types::bus_kind_t::SPI, bus_id);
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (uart[i].used) {
            const uint8_t bus_id = uart[i].bus_id;
            keepFirst(releaseUART(uart, *phys, bus_id, runner));
            server->removeCapability(types::bus_kind_t::UART, bus_id);
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (i2s[i].used) {
            const uint8_t bus_id = i2s[i].bus_id;
            keepFirst(releaseI2S(i2s, *phys, bus_id, runner));
            server->removeCapability(types::bus_kind_t::I2S, bus_id);
        }
    }
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (pdm[i].used) {
            const uint8_t bus_id = pdm[i].bus_id;
            keepFirst(releasePDM(pdm, *phys, bus_id, runner));
            server->removeCapability(types::bus_kind_t::PDM, bus_id);
        }
    }
    return first;
}

spi::MasterAccessor* ServerBusPool::findSPIAccessor(uint8_t bus_id) const
{
    for (size_t i = 0; i < kServerBusPoolSlots; ++i) {
        if (spi[i].used && spi[i].bus_id == bus_id) {
            return spi[i].acc;
        }
    }
    return nullptr;
}

result_t<void> ServerBusPool::handler(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                      data::ConstDataSpan pin_config)
{
    auto* pool = static_cast<ServerBusPool*>(ctx);
    if (pool == nullptr || pool->server == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    if (pool->phys == nullptr) {
        return lhal::v2::make_unexpected(error_t::INVALID_STATE);
    }
    LHAL_DIAG("bus %s kind=%u bus_id=%u", create ? "create" : "release", static_cast<unsigned>(kind),
              static_cast<unsigned>(bus_id));
    if (create && bus_id >= bytecode::kMaxBusBindings) {
        return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
    if (create) {
        switch (kind) {
            case types::bus_kind_t::I2C:
                return createI2C(pool->i2c, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::SPI:
                return createSPI(pool->spi, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::UART:
                return createUART(pool->uart, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                  pool->pins_claimed_ctx);
            case types::bus_kind_t::I2S:
                return createI2S(pool->i2s, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            case types::bus_kind_t::PDM:
                return createPDM(pool->pdm, *pool->phys, bus_id, pin_config, *pool->server, pool->pins_claimed_fn,
                                 pool->pins_claimed_ctx);
            default:
                return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
        }
    }
    auto& runner = pool->server->runner();
    switch (kind) {
        case types::bus_kind_t::I2C:
            return releaseI2C(pool->i2c, *pool->phys, bus_id, runner);
        case types::bus_kind_t::SPI:
            return releaseSPI(pool->spi, *pool->phys, bus_id, runner);
        case types::bus_kind_t::UART:
            return releaseUART(pool->uart, *pool->phys, bus_id, runner);
        case types::bus_kind_t::I2S:
            return releaseI2S(pool->i2s, *pool->phys, bus_id, runner);
        case types::bus_kind_t::PDM:
            return releasePDM(pool->pdm, *pool->phys, bus_id, runner);
        default:
            // Match the create path: a kind this build does not know is a
            // malformed request, not a release that quietly succeeded.
            return lhal::v2::make_unexpected(error_t::INVALID_ARGUMENT);
    }
}

}  // namespace lhal::v2::remote

#undef LHAL_REMOTE_SERVER_BUS_POOL_HAS_ESPIDF_PROVIDER_
#undef LHAL_REMOTE_SERVER_BUS_POOL_HAS_ARDUINO_PROVIDER_
#undef LHAL_REMOTE_SERVER_BUS_POOL_HAS_ACTIVE_PROVIDER_

#endif  // LHAL_REMOTE_SERVER_BUS_POOL_INL_
