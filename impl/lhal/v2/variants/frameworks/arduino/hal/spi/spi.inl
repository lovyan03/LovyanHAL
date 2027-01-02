// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_SPI_SPI_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_HAL_SPI_SPI_INL

#include "lhal/v2/variants/frameworks/arduino/hal/spi/spi.hpp"
#include "lhal/v2/variants/frameworks/arduino/detail/begin_result.hpp"
#include "lhal/v2/hal/resource_domain.hpp"

#include <cstddef>
#include <cstdint>
#include <new>

#if defined(ARDUINO)

namespace lhal::v2::spi {

namespace {
namespace impl_arduino {

constexpr uint16_t kNativeProvider = 0x0201;

// The identity of an SPIClass object in a domain: the portable path (the
// default SPI) and the borrowed path must name one object the same way.
bus::NativeIdentity spiIdentity(::SPIClass& spi)
{
    return bus::NativeIdentity::single(bus::NativeIdentityKind::ObjectAddress,
                                       static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&spi)));
}

bus::BindingDescriptor makeNativeBinding(const IBusConfig& cfg, bus::NativeToken token)
{
    bus::BindingDescriptor binding;
    binding.provider    = kNativeProvider;
    binding.ownership   = bus::Ownership::Borrowed;
    binding.native_kind = bus::NativeBindingKind::Native;
    binding.native      = token;
    binding.config_primary =
        static_cast<uint16_t>(cfg.pin_clk) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_mosi)) << 16u);
    binding.config_secondary =
        static_cast<uint16_t>(cfg.pin_miso) | (static_cast<uint32_t>(static_cast<uint16_t>(cfg.pin_dc)) << 16u);
    return binding;
}

// Return type deduced: MSBFIRST/LSBFIRST are plain int constants on
// arduino-esp32 but a `BitOrder` enum on arduino-pico (RP2040) — SPISettings'
// constructor expects whichever type the core actually declared.
auto spiBitOrder(BitOrder order)
{
    return (order == BitOrder::MsbFirst) ? MSBFIRST : LSBFIRST;
}

// Same rationale as spiBitOrder() above: SPI_MODEn's type varies by core.
auto spiDataMode(Mode mode)
{
    switch (mode) {
        case Mode::Mode0:
            return SPI_MODE0;
        case Mode::Mode1:
            return SPI_MODE1;
        case Mode::Mode2:
            return SPI_MODE2;
        case Mode::Mode3:
        default:
            return SPI_MODE3;
    }
}

void setPinLevel(types::gpio_number_t pin, bool level)
{
    if (pin >= 0) {
        digitalWrite(static_cast<uint8_t>(pin), level ? HIGH : LOW);
    }
}

void setPinOutput(types::gpio_number_t pin, bool level)
{
    if (pin >= 0) {
        pinMode(static_cast<uint8_t>(pin), OUTPUT);
        digitalWrite(static_cast<uint8_t>(pin), level ? HIGH : LOW);
    }
}

void setDC(types::gpio_number_t dc_pin, int8_t level)
{
    if (level >= 0 && dc_pin >= 0) {
        setPinLevel(dc_pin, level != 0);
    }
}

uint8_t metaByte(uint32_t value, uint8_t remaining)
{
    const uint8_t shift = static_cast<uint8_t>((remaining - 1u) * 8u);
    return static_cast<uint8_t>(value >> shift);
}

result_t<void> transferByte(::SPIClass& spi, uint8_t tx_byte, uint8_t* rx_byte)
{
    const uint8_t value = spi.transfer(tx_byte);
    if (rx_byte != nullptr) {
        *rx_byte = value;
    }
    return {};
}

result_t<void> sendMeta(::SPIClass& spi, uint32_t value, uint8_t bytes)
{
    if (bytes > 4) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    while (bytes > 0) {
        auto result = transferByte(spi, metaByte(value, bytes), nullptr);
        if (!result.has_value()) {
            return result;
        }
        --bytes;
    }
    return {};
}

result_t<void> sendDummy(::SPIClass& spi, uint8_t cycles)
{
    if (cycles == 0) {
        return {};
    }
#if defined(ESP_PLATFORM)
    // The arduino-esp32 SPIClass (whole ESP32 family) can clock an arbitrary bit
    // count, so honor sub-byte dummy directly (see the dummy_cycles portability
    // note in lhal/v2/hal/spi/spi.hpp). We are already inside `#if defined(ARDUINO)`,
    // so ESP_PLATFORM here means arduino-esp32. transferBits sends 1..32 bits per
    // call; loop for larger counts. MOSI is don't-care during dummy, driven high
    // (0xFFFFFFFF) to match the byte path. `out == nullptr` is safe (guarded in
    // esp32-hal-spi spiTransferBitsNL).
    uint16_t remaining = cycles;
    while (remaining > 0) {
        const uint8_t n = (remaining > 32) ? 32 : static_cast<uint8_t>(remaining);
        spi.transferBits(0xFFFFFFFF, nullptr, n);
        remaining -= n;
    }
    return {};
#else
    // Portable Arduino SPIClass clocks whole bytes only; beginTransferBackend
    // has already refused sub-byte counts.
    for (uint8_t i = 0; i < (cycles >> 3); ++i) {
        auto result = transferByte(spi, 0xFF, nullptr);
        if (!result.has_value()) {
            return result;
        }
    }
    return {};
#endif
}

result_t<void> transferChunk(::SPIClass& spi, data::ConstDataSpan tx_span, data::DataSpan rx_span)
{
#if defined(ESP_PLATFORM)
    // arduino-esp32 SPIClass extensions: separate tx/rx buffers in one call.
    const size_t common = (tx_span.size < rx_span.size) ? tx_span.size : rx_span.size;
    if (common > 0) {
        spi.transferBytes(tx_span.data, rx_span.data, static_cast<uint32_t>(common));
    }
    if (tx_span.size > common) {
        spi.writeBytes(tx_span.data + common, static_cast<uint32_t>(tx_span.size - common));
    }
    if (rx_span.size > common) {
        spi.transferBytes(nullptr, rx_span.data + common, static_cast<uint32_t>(rx_span.size - common));
    }
#else
    // Portable Arduino SPIClass exposes only transfer(uint8_t) (one byte,
    // simultaneous tx+rx) and transfer(void*, size_t) (in-place, same
    // buffer for tx and rx). Neither fits separate/differently-sized tx
    // and rx spans, so fall back to a byte loop through transferByte().
    const size_t common = (tx_span.size < rx_span.size) ? tx_span.size : rx_span.size;
    for (size_t i = 0; i < common; ++i) {
        auto result = transferByte(spi, tx_span.data[i], &rx_span.data[i]);
        if (!result.has_value()) {
            return result;
        }
    }
    for (size_t i = common; i < tx_span.size; ++i) {
        auto result = transferByte(spi, tx_span.data[i], nullptr);
        if (!result.has_value()) {
            return result;
        }
    }
    for (size_t i = common; i < rx_span.size; ++i) {
        auto result = transferByte(spi, 0xFF, &rx_span.data[i]);
        if (!result.has_value()) {
            return result;
        }
    }
#endif
    return {};
}

}  // namespace impl_arduino
}  // namespace

result_t<void> Bus_arduino::adoptBorrowedNative(::SPIClass& spi, const IBusConfig& config)
{
    // The borrowed object was set up by its owner: no pin of the local device
    // is resolved here, so this entry does not wait for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    _config = config;
    if (_config.pin_dc >= 0) {
        impl_arduino::setPinOutput(_config.pin_dc, true);
    }
    _spi             = &spi;
    _owns_spi        = false;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        _spi = nullptr;
        return initialized;
    }
    return {};
}

bus::NativeIdentity Bus_arduino::portableNativeIdentity(const IBusConfig& config)
{
    (void)config;
#if (defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)) && (defined(NO_GLOBAL_INSTANCES) || defined(NO_GLOBAL_SPI))
    return {};
#else
    // init(config) below always begins the default SPI.
    return impl_arduino::spiIdentity(SPI);
#endif
}

result_t<void> Bus_arduino::init(const IBusConfig& config)
{
#if (defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)) && (defined(NO_GLOBAL_INSTANCES) || defined(NO_GLOBAL_SPI))
    // The application can still pass its own native object to the explicit overload.
    (void)config;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#else
    if (config.pin_clk < 0 && (config.pin_mosi >= 0 || config.pin_miso >= 0)) {
        // The board-default route requires all three pin fields to be unset.
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if !defined(ESP_PLATFORM)
    // Portable SPIClass only guarantees begin() with the board's default bus
    // pins. Do not silently ignore a requested wiring assignment.
    if (config.pin_clk >= 0 || config.pin_miso >= 0 || config.pin_mosi >= 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#endif
    auto init_allowed = checkInitialization(false);
    if (!init_allowed.has_value()) {
        return lhal::v2::make_unexpected(init_allowed.error());
    }
    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }
    auto* spi  = &SPI;
    bool began = false;
    using ::lhal::v2::variants::frameworks::arduino::detail::invokeBegin;

#if defined(ESP_PLATFORM)
    // arduino-esp32 SPIClass::begin(sck, miso, mosi, ss) is an Espressif
    // extension; no other supported Arduino core (see _checker.hpp) has a
    // matching overload — pins are fixed per SPIClass instance there.
    const int clk  = static_cast<int>(config.pin_clk);
    const int miso = static_cast<int>(config.pin_miso);
    const int mosi = static_cast<int>(config.pin_mosi);
    if (config.pin_clk >= 0 || config.pin_miso >= 0 || config.pin_mosi >= 0) {
        began = invokeBegin([&] { return spi->begin(clk, miso, mosi, -1); });
    } else {
        began = invokeBegin([&] { return spi->begin(); });
    }
#else
    // The preflight above limits this path to the SPIClass instance's board
    // default SCK/MISO/MOSI assignment.
    began = invokeBegin([&] { return spi->begin(); });
#endif
    if (!began) {
        spi->end();
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    _config = config;
    if (_config.pin_dc >= 0) {
        impl_arduino::setPinOutput(_config.pin_dc, true);
    }

    _spi             = spi;
    _owns_spi        = true;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
#endif
}

result_t<void> Bus_arduino::init(const IBusConfig& config, native::Borrowed<::SPIClass> policy)
{
    // Delegate to adoptBorrowedNative so a failed initialization rolls
    // the borrowed pointer back instead of leaving it installed.
    return adoptBorrowedNative(policy.resource(), config);
}

result_t<void> Bus_arduino::teardown(void)
{
    if (_spi && _owns_spi) {
        _spi->end();
    }
    _spi         = nullptr;
    _owns_spi    = false;
    _last_acc_dc = -1;  // The pin may serve something else until the next init.
    return {};
}

bus::CloseOutcome Bus_arduino::closeBackend(void)
{
    auto closed = teardown();
    if (!closed.has_value()) {
        return bus::CloseOutcome::noMutation(closed.error());
    }
    return bus::CloseOutcome::success();
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<::SPIClass>>::acquire(bus::IHalBackend& backend,
                                                                                    const IBusConfig& cfg,
                                                                                    native::Borrowed<::SPIClass> policy,
                                                                                    bool* created)
{
    const auto* domain = backend.localResourceDomain();
    if (domain == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    // One pin of a required pair (or a similar partial wiring) is a caller
    // error; reject it before looking at the native object.
    if (BusTraits::nativeWiring(cfg) == bus::NativeWiring::Invalid) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto claimed = domain->claimNative(impl_arduino::spiIdentity(policy.resource()));
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus.
    bus::NativeClaim claim = std::move(claimed.value());
    auto key = bus::detail::nativePrimaryKey<BusTraits>(cfg, claim.token(), bus::NativeIdentityKind::ObjectAddress);
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    const auto binding = impl_arduino::makeNativeBinding(cfg, claim.token());
    auto acquired      = bus::detail::acquireInBackendDomain(
        backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() {
            return bus::makeNativeFacade<Bus, Bus_arduino, IBus, IBusConfig>(
                backend.localResources(), cfg,
                [&](Bus_arduino& concrete) { return concrete.adoptBorrowedNative(policy.resource(), cfg); });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

result_t<void> Bus_arduino::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto& cfg = context.config;
    if (_spi == nullptr || cfg.freq == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    _spi->beginTransaction(
        ::SPISettings(cfg.freq, impl_arduino::spiBitOrder(cfg.bit_order), impl_arduino::spiDataMode(cfg.spi_mode)));
    impl_arduino::setPinOutput(cfg.pin_cs, false);
    impl_arduino::setDC(spi::detail::resolveDcPin(cfg, _config.pin_dc), 1);
    return {};
}

result_t<void> Bus_arduino::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto& cfg = context.config;
    impl_arduino::setPinLevel(cfg.pin_cs, true);
    if (_spi != nullptr) {
        _spi->endTransaction();
    }
    context.runtime.ending = bus::EndState::Released;
    return {};
}

result_t<void> Bus_arduino::beginTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                                 const spi::TransferDesc& desc, size_t tx_total, size_t rx_total)
{
    const auto& cfg = context.config;
    // Pre-flight rejections stay ahead of any wire contact (the sync-error
    // duty of the seam). This variant drives a single-lane MOSI/MISO pair
    // through SPIClass. Multi-lane phases and the in-band D/C bit are not
    // implemented, and SPIClass cannot turn MOSI around for a shared-MOSI
    // receive: always reject those. Half duplex shares the full-duplex
    // wire shape as long as a transfer carries data in only ONE direction
    // (the command/address meta phase is already sent sequentially — the DC
    // demos rely on that); what cannot be honored is half-duplex with data
    // DECLARED in both directions, which full-duplex clocking would corrupt
    // (the declared totals gate here, so a both-ways declaration is rejected
    // even when the Source turns out to be empty).
    if (spi::detail::unimplementedTransferShape(cfg, desc) || cfg.data_path == spi::DataPath::HalfDuplexSharedMosi ||
        (cfg.data_path == spi::DataPath::HalfDuplex && tx_total > 0 && rx_total > 0)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (_spi == nullptr || desc.command_bytes > 4 || desc.address_bytes > 4) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#if !defined(ESP_PLATFORM)
    // Portable SPIClass clocks whole bytes only. Refuse a sub-byte count here,
    // before the command and address phases are on the wire.
    if ((desc.dummy_cycles & 0x07) != 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#endif
    if (rx_total > 0 && !supportsReceive()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if ((tx_total > 0 || desc.command_bytes > 0 || desc.address_bytes > 0) && !supportsTransmit()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    // D/C is driven only under DcMode::Pin. A non-negative accessor pin_dc
    // beats the bus-level default. The override pin is switched to output
    // once and cached (the bus-level pin was set up in init()).
    const types::gpio_number_t dc_pin = spi::detail::resolveDcPin(cfg, _config.pin_dc);
    if (cfg.dc_mode == spi::DcMode::Pin && dc_pin < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (cfg.dc_mode == spi::DcMode::Pin && cfg.pin_dc >= 0 && cfg.pin_dc != _last_acc_dc) {
        impl_arduino::setPinOutput(cfg.pin_dc, true);
        _last_acc_dc = cfg.pin_dc;
    }

    const bool has_phase_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_phase_dc && desc.dc_level_valid) {
        impl_arduino::setDC(dc_pin, desc.dc_level ? 1 : 0);
    }

    impl_arduino::setDC(dc_pin, desc.command_dc_level);
    auto meta = impl_arduino::sendMeta(*_spi, desc.command, desc.command_bytes);
    if (!meta.has_value()) {
        return lhal::v2::make_unexpected(meta.error());
    }

    impl_arduino::setDC(dc_pin, desc.address_dc_level);
    meta = impl_arduino::sendMeta(*_spi, desc.address, desc.address_bytes);
    if (!meta.has_value()) {
        return lhal::v2::make_unexpected(meta.error());
    }

    auto dummy = impl_arduino::sendDummy(*_spi, desc.dummy_cycles);
    if (!dummy.has_value()) {
        return lhal::v2::make_unexpected(dummy.error());
    }

    impl_arduino::setDC(dc_pin, desc.data_dc_level);
    if (has_phase_dc && desc.data_dc_level < 0) {
        impl_arduino::setDC(dc_pin, 1);
    }
    return {};
}

result_t<void> Bus_arduino::transferChunkBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                                 data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk)
{
    (void)context;
    return impl_arduino::transferChunk(*_spi, tx_chunk, rx_chunk);
}

}  // namespace lhal::v2::spi

#endif

#endif
