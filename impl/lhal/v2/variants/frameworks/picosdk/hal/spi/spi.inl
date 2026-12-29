// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_INL

#include "lhal/v2/variants/frameworks/picosdk/hal/spi/spi.hpp"

#if LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::spi {

namespace {
namespace impl_picosdk {

constexpr uint32_t kDefaultInitBaud = 1000000u;

// RP2040 (GPIO 0..29) and RP2350A/B (GPIO 0..47) GPIO_FUNC_SPI (F1) pin map.
// Source: Pico SDK 2.3.1 src/rp2_common/hardware_gpio/include/hardware/gpio.h
// (Function Select Table, lines 71-160).
// Every valid bank0 pin repeats the same 4-pin role pattern per 8-pin group:
//   (pin & 3): 0 = RX (MISO), 1 = CSn, 2 = SCK (CLK), 3 = TX (MOSI)
//   ((pin >> 3) & 1): 0 = SPI0 (0..7, 16..23, 32..39), 1 = SPI1 (8..15, 24..31, 40..47)
enum class PinRole : uint8_t { Rx = 0, Cs = 1, Sck = 2, Tx = 3 };

int8_t spiIndexForPin(types::gpio_number_t pin, PinRole expected_role)
{
    if (pin < 0 || pin >= static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
        return -1;
    }
    const auto u = static_cast<unsigned int>(pin);
    if ((u & 3u) != static_cast<unsigned int>(expected_role)) {
        return -1;
    }
    return static_cast<int8_t>((u >> 3u) & 1u);
}

int8_t resolveSpiIndex(const IBusConfig& cfg)
{
    const int8_t clk_idx = spiIndexForPin(cfg.pin_clk, PinRole::Sck);
    if (clk_idx < 0) {
        return -1;
    }
    if (cfg.pin_mosi >= 0 && spiIndexForPin(cfg.pin_mosi, PinRole::Tx) != clk_idx) {
        return -1;
    }
    if (cfg.pin_miso >= 0 && spiIndexForPin(cfg.pin_miso, PinRole::Rx) != clk_idx) {
        return -1;
    }
    return clk_idx;
}

bool hasMultiLanePins(const IBusConfig& cfg)
{
    return cfg.pin_d2 >= 0 || cfg.pin_d3 >= 0 || cfg.pin_d4 >= 0 || cfg.pin_d5 >= 0 || cfg.pin_d6 >= 0 ||
           cfg.pin_d7 >= 0;
}

void setPinOutputLevel(types::gpio_number_t pin, bool level)
{
    if (pin < 0 || pin >= static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
        return;
    }
    const auto u = static_cast<unsigned int>(pin);
    ::gpio_put(u, level);
    ::gpio_set_dir(u, true);
    if (::gpio_get_function(u) != GPIO_FUNC_SIO) {
        ::gpio_set_function(u, GPIO_FUNC_SIO);
    }
}

void setPinLevel(types::gpio_number_t pin, bool level)
{
    if (pin >= 0 && pin < static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
        ::gpio_put(static_cast<unsigned int>(pin), level);
    }
}

void drainRxAndClearOverrun(::spi_inst_t* spi)
{
    while (::spi_is_readable(spi)) {
        (void)static_cast<uint32_t>(::spi_get_hw(spi)->dr);
    }
    ::spi_get_hw(spi)->icr = SPI_SSPICR_RORIC_BITS;
}

// The SDK read functions return at the last sample edge, before SCK is back at
// its idle level. CS and D/C must not move until then.
void waitWireIdle(::spi_inst_t* spi)
{
    while (::spi_is_busy(spi)) {
        ::tight_loop_contents();
    }
}

uint8_t metaByte(uint32_t value, uint8_t remaining)
{
    return static_cast<uint8_t>(value >> static_cast<uint8_t>((remaining - 1u) * 8u));
}

}  // namespace impl_picosdk
}  // namespace

bus::NativeIdentity Bus_picosdk::portableNativeIdentity(const IBusConfig& config)
{
    if (impl_picosdk::hasMultiLanePins(config)) {
        return {};
    }
    const int8_t idx = impl_picosdk::resolveSpiIndex(config);
    if (idx < 0) {
        return {};
    }
    return bus::NativeIdentity::single(bus::NativeIdentityKind::PlatformResource, static_cast<uint64_t>(idx));
}

result_t<void> Bus_picosdk::init(const IBusConfig& config)
{
    if (!initializationAllowed(false)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (impl_picosdk::hasMultiLanePins(config)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const int8_t spi_idx = impl_picosdk::resolveSpiIndex(config);
    if (spi_idx < 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (config.pin_dc >= static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    auto reset = teardown();
    if (!reset.has_value()) {
        return reset;
    }

    const int ch = ::dma_claim_unused_channel(false);
    if (ch < 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }

    ::spi_inst_t* spi = ::spi_get_instance(static_cast<unsigned int>(spi_idx));
    (void)::spi_init(spi, impl_picosdk::kDefaultInitBaud);

    if (config.pin_dc >= 0) {
        impl_picosdk::setPinOutputLevel(config.pin_dc, true);
    }
    ::gpio_set_function(static_cast<unsigned int>(config.pin_clk), GPIO_FUNC_SPI);
    if (config.pin_mosi >= 0) {
        ::gpio_set_function(static_cast<unsigned int>(config.pin_mosi), GPIO_FUNC_SPI);
    }
    if (config.pin_miso >= 0) {
        ::gpio_set_function(static_cast<unsigned int>(config.pin_miso), GPIO_FUNC_SPI);
    }

    _spi            = spi;
    _spi_index      = spi_idx;
    _dma_channel    = ch;
    _config         = config;
    _applied_freq   = 0;
    _config_applied = false;

    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardown();
        return initialized;
    }
    return {};
}

result_t<void> Bus_picosdk::teardown(void)
{
    _abandonTransfer();
    _releaseCs();  // still low after an Access that was given up
    if (_dma_channel >= 0) {
        ::dma_channel_cleanup(static_cast<unsigned int>(_dma_channel));
        ::dma_channel_unclaim(static_cast<unsigned int>(_dma_channel));
        _dma_channel = -1;
    }
    if (_spi != nullptr) {
        // Let go of the pins: left on GPIO_FUNC_SPI they would follow the
        // controller when it is opened again on other pins.
        for (const auto pin : {_config.pin_clk, _config.pin_mosi, _config.pin_miso}) {
            if (pin >= 0) {
                ::gpio_deinit(static_cast<unsigned int>(pin));
            }
        }
        ::spi_deinit(_spi);
        _spi = nullptr;
    }
    _spi_index = -1;
    recordEffectiveFrequency(0);
    _applied_freq   = 0;
    _config_applied = false;
    _clk_idle_high  = false;
    return {};
}

bus::CloseOutcome Bus_picosdk::closeBackend(void)
{
    (void)teardown();
    return bus::CloseOutcome::success();
}

// Stops the wire without calling the Source back for data: it may be gone.
void Bus_picosdk::_abandonTransfer(void)
{
    _detachActiveLease();
    _abortDmaAndDrain();
    _detached.reclaim();
    _clearTransfer();
}

result_t<void> Bus_picosdk::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (_spi == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    _abandonTransfer();
    _releaseCs();
    return {};
}

void Bus_picosdk::_waitHalfPeriod(void) const
{
    const uint32_t freq = effectiveFrequency();
    if (freq != 0u) {
        ::busy_wait_at_least_cycles(::clock_get_hz(clk_sys) / (2u * freq) + 1u);
    }
}

// The device samples D/C with the last bit of the phase before: hold it for
// half a period. A write that changes nothing costs no wait.
void Bus_picosdk::_setDc(types::gpio_number_t dc_pin, int8_t level)
{
    if (level < 0 || dc_pin < 0 || ::gpio_get_out_level(static_cast<unsigned int>(dc_pin)) == (level != 0)) {
        return;
    }
    _waitHalfPeriod();
    impl_picosdk::setPinLevel(dc_pin, level != 0);
}

void Bus_picosdk::_releaseCs(void)
{
    if (_active_cs_pin >= 0) {
        // SCK rests at its idle level for half a period before CS goes up.
        _waitHalfPeriod();
        impl_picosdk::setPinLevel(_active_cs_pin, true);
        _active_cs_pin = -1;
    }
}

// PL022 moves SCK to a new idle level only when it clocks a frame. Hold the
// pin at that level meanwhile, so that a device whose CS is tied active does
// not see the frame as data.
void Bus_picosdk::_settleClockIdle(bool idle_high)
{
    const auto clk          = static_cast<unsigned int>(_config.pin_clk);
    const uint8_t idle_byte = 0xFFu;
    impl_picosdk::setPinOutputLevel(_config.pin_clk, idle_high);
    (void)::spi_write_blocking(_spi, &idle_byte, 1u);
    ::gpio_set_function(clk, GPIO_FUNC_SPI);
    _clk_idle_high = idle_high;
}

void Bus_picosdk::_abortDmaAndDrain(void)
{
    if (_dma_active && _dma_channel >= 0) {
        const auto ch = static_cast<unsigned int>(_dma_channel);
        // RP2350-E5: clear channel EN before aborting to prevent re-trigger.
        ::hw_clear_bits(&::dma_channel_hw_addr(ch)->al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        ::dma_channel_abort(ch);
        // RP2040-E13: clear any spurious completion IRQ latched by abort.
        ::dma_channel_acknowledge_irq0(ch);
        _dma_active = false;
    }
    if (_spi != nullptr && _spi_drain_pending) {
        _drainSpiBlocking();
    }
}

void Bus_picosdk::_drainSpiBlocking(void)
{
    if (_spi == nullptr) {
        _spi_drain_pending = false;
        return;
    }
    while (::spi_is_readable(_spi)) {
        (void)static_cast<uint32_t>(::spi_get_hw(_spi)->dr);
    }
    while (::spi_is_busy(_spi)) {
        ::tight_loop_contents();
    }
    impl_picosdk::drainRxAndClearOverrun(_spi);
    _spi_drain_pending = false;
}

bool Bus_picosdk::_pollSpiDrained(void)
{
    if (!_spi_drain_pending || _spi == nullptr) {
        _spi_drain_pending = false;
        return true;
    }
    while (::spi_is_readable(_spi)) {
        (void)static_cast<uint32_t>(::spi_get_hw(_spi)->dr);
    }
    if (::spi_is_busy(_spi)) {
        return false;
    }
    impl_picosdk::drainRxAndClearOverrun(_spi);
    _spi_drain_pending = false;
    return true;
}

void Bus_picosdk::_startDmaWithLease(data::Source* src, data::detail::DmaLease lease)
{
    _lease_source = src;
    _lease        = lease;
    const auto ch = static_cast<unsigned int>(_dma_channel);
    auto dma_cfg  = ::dma_channel_get_default_config(ch);
    ::channel_config_set_transfer_data_size(&dma_cfg, DMA_SIZE_8);
    ::channel_config_set_read_increment(&dma_cfg, true);
    ::channel_config_set_write_increment(&dma_cfg, false);
    ::channel_config_set_dreq(&dma_cfg, ::spi_get_dreq(_spi, true));
    ::dma_channel_configure(ch, &dma_cfg, &::spi_get_hw(_spi)->dr, lease.ptr, static_cast<uint32_t>(lease.len), true);
    _dma_active        = true;
    _spi_drain_pending = true;
}

void Bus_picosdk::_releaseActiveLease(bool commit)
{
    if (_lease_source != nullptr) {
        auto* src     = _lease_source;
        const auto l  = _lease;
        _lease_source = nullptr;
        _lease        = {};
        data::detail::SourceZeroCopy::releaseDmaLease(*src, l, commit);
    }
    _detached.reclaim();
}

void Bus_picosdk::_detachActiveLease(void)
{
    if (_lease_source != nullptr) {
        _detached     = data::detail::SourceZeroCopy::detachDmaLease(*_lease_source, _lease);
        _lease_source = nullptr;
        _lease        = {};
    }
}

void Bus_picosdk::_failTransfer(error::error_t err)
{
    _detachActiveLease();
    if (!_transfer_failed) {
        _transfer_failed = true;
        _transfer_error  = err;
    }
    _transfer_src = nullptr;
    _tx_remaining = 0;
}

void Bus_picosdk::_clearTransfer(void)
{
    _transfer_owner    = nullptr;
    _transfer_src      = nullptr;
    _tx_remaining      = 0;
    _transfer_active   = false;
    _transfer_failed   = false;
    _transfer_error    = error::error_t::OK;
    _dma_active        = false;
    _spi_drain_pending = false;
    _transfer_totals.clear();
}

bool Bus_picosdk::_isBusy(void) const
{
    return _dma_active || _spi_drain_pending || (!_transfer_failed && _tx_remaining > 0);
}

result_t<void> Bus_picosdk::beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    if (_spi == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    const auto& cfg = context.config;
    if (cfg.bit_order == BitOrder::LsbFirst || cfg.data_path == DataPath::HalfDuplexSharedMosi ||
        cfg.dc_mode == DcMode::Bit || !cfg.line_widths.allSingle()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (cfg.pin_cs >= static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const auto dc_pin = detail::resolveDcPin(cfg, _config.pin_dc);
    if (cfg.dc_mode == DcMode::Pin) {
        if (dc_pin < 0) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        if (dc_pin >= static_cast<types::gpio_number_t>(NUM_BANK0_GPIOS)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
    }

    // Apply baudrate and CPOL/CPHA before asserting CS so no mode-change edge
    // leaks into the active CS window (spec/design/spi.md).
    const uint32_t req_freq    = (cfg.freq > 0u) ? cfg.freq : impl_picosdk::kDefaultInitBaud;
    const uint32_t clk_peri_hz = ::clock_get_hz(clk_peri);
    if (!_config_applied || _applied_clk_peri != clk_peri_hz || _applied_freq != req_freq ||
        _applied_mode != cfg.spi_mode) {
        // spi_set_baudrate() programs an invalid divider outside this range
        // (prescale 2..254, post-divide 1..256) and reports success.
        if (static_cast<uint64_t>(req_freq) * 254u * 256u <= clk_peri_hz) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        _config_applied       = false;  // A rejected rate has already replaced the applied one.
        const uint32_t actual = ::spi_set_baudrate(_spi, std::min(req_freq, clk_peri_hz));
        if (cfg.freq > 0u && actual > cfg.freq) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        const auto cpol = (cfg.spi_mode == Mode::Mode2 || cfg.spi_mode == Mode::Mode3) ? SPI_CPOL_1 : SPI_CPOL_0;
        const auto cpha = (cfg.spi_mode == Mode::Mode1 || cfg.spi_mode == Mode::Mode3) ? SPI_CPHA_1 : SPI_CPHA_0;
        ::spi_set_format(_spi, 8u, cpol, cpha, SPI_MSB_FIRST);
        const bool idle_high = cpol == SPI_CPOL_1;
        if (idle_high != _clk_idle_high) {
            _settleClockIdle(idle_high);
        }
        recordEffectiveFrequency(actual);
        _applied_clk_peri = clk_peri_hz;
        _applied_freq     = req_freq;
        _applied_mode     = cfg.spi_mode;
        _config_applied   = true;
    }

    if (dc_pin >= 0) {
        impl_picosdk::setPinOutputLevel(dc_pin, true);
    }
    if (cfg.pin_cs >= 0) {
        impl_picosdk::setPinOutputLevel(cfg.pin_cs, false);
    }
    _active_cs_pin = cfg.pin_cs;
    return {};
}

result_t<void> Bus_picosdk::endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    result_t<void> result{};
    if (_transfer_active || _dma_active || _spi_drain_pending) {
        auto waited = _waitTransferInternal();
        if (!waited.has_value()) {
            result = lhal::v2::make_unexpected(waited.error());
        }
    }
    if (_spi != nullptr && _spi_drain_pending) {
        _drainSpiBlocking();
    }
    _releaseCs();
    // Nothing is left on the wire even when the transfer failed.
    context.runtime.ending = bus::EndState::Released;
    return result;
}

result_t<void> Bus_picosdk::_sendMetaPhases(const MasterAccessConfig& cfg, const TransferDesc& desc)
{
    const auto dc_pin    = detail::resolveDcPin(cfg, _config.pin_dc);
    const bool has_ph_dc = desc.command_dc_level >= 0 || desc.address_dc_level >= 0 || desc.data_dc_level >= 0;
    if (!has_ph_dc && desc.dc_level_valid) {
        _setDc(dc_pin, desc.dc_level ? 1 : 0);
    }
    if (desc.command_bytes > 0u) {
        if (desc.command_dc_level >= 0) {
            _setDc(dc_pin, desc.command_dc_level);
        }
        uint8_t buf[4]{};
        for (uint8_t i = 0; i < desc.command_bytes; ++i) {
            buf[i] = impl_picosdk::metaByte(desc.command, static_cast<uint8_t>(desc.command_bytes - i));
        }
        (void)::spi_write_blocking(_spi, buf, desc.command_bytes);
    }
    if (desc.address_bytes > 0u) {
        if (desc.address_dc_level >= 0) {
            _setDc(dc_pin, desc.address_dc_level);
        }
        uint8_t buf[4]{};
        for (uint8_t i = 0; i < desc.address_bytes; ++i) {
            buf[i] = impl_picosdk::metaByte(desc.address, static_cast<uint8_t>(desc.address_bytes - i));
        }
        (void)::spi_write_blocking(_spi, buf, desc.address_bytes);
    }
    if (desc.dummy_cycles > 0u) {
        uint8_t rem = static_cast<uint8_t>(desc.dummy_cycles >> 3u);
        uint8_t ff[8]{0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
        while (rem > 0u) {
            const uint8_t n = (rem > sizeof(ff)) ? static_cast<uint8_t>(sizeof(ff)) : rem;
            (void)::spi_write_blocking(_spi, ff, n);
            rem = static_cast<uint8_t>(rem - n);
        }
    }
    if (has_ph_dc) {
        _setDc(dc_pin, desc.data_dc_level >= 0 ? desc.data_dc_level : 1);
    }
    return {};
}

result_t<void> Bus_picosdk::_transferSync(data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len,
                                          bool sequential)
{
    size_t tx_rem = tx_len;
    size_t rx_rem = rx_len;
    while (tx_rem > 0u || rx_rem > 0u) {
        data::ConstDataSpan tx_span{};
        if (tx_rem > 0u) {
            auto p = src->peek(tx_rem);
            if (!p.has_value()) {
                return lhal::v2::make_unexpected(p.error());
            }
            if (p->size == 0u) {
                if (src->closed()) {
                    tx_rem = 0u;
                    if (rx_rem == 0u) {
                        break;
                    }
                } else {
                    return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
                }
            } else {
                tx_span = p->first(tx_rem);
            }
        }
        data::DataSpan rx_span{};
        if (rx_rem > 0u && !(sequential && tx_rem > 0u)) {
            auto r = dst->reserve(rx_rem);
            if (!r.has_value()) {
                return lhal::v2::make_unexpected(r.error());
            }
            if (r->size == 0u) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
            rx_span = r->first(rx_rem);
        }

        const size_t common = std::min(tx_span.size, rx_span.size);
        if (common > 0u) {
            (void)::spi_write_read_blocking(_spi, tx_span.data, rx_span.data, common);
            impl_picosdk::waitWireIdle(_spi);
            auto adv = src->advance(common);
            if (!adv.has_value()) {
                return adv;
            }
            auto com = dst->commit(common);
            if (!com.has_value()) {
                return com;
            }
            _transfer_totals.tx += common;
            _transfer_totals.rx += common;
            tx_rem -= common;
            rx_rem -= common;
        } else if (tx_span.size > 0u) {
            (void)::spi_write_blocking(_spi, tx_span.data, tx_span.size);
            auto adv = src->advance(tx_span.size);
            if (!adv.has_value()) {
                return adv;
            }
            _transfer_totals.tx += tx_span.size;
            tx_rem -= tx_span.size;
        } else if (rx_span.size > 0u) {
            (void)::spi_read_blocking(_spi, 0xFFu, rx_span.data, rx_span.size);
            impl_picosdk::waitWireIdle(_spi);
            auto com = dst->commit(rx_span.size);
            if (!com.has_value()) {
                return com;
            }
            _transfer_totals.rx += rx_span.size;
            rx_rem -= rx_span.size;
        }
    }
    return {};
}

result_t<void> Bus_picosdk::transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                            const spi::TransferDesc& desc, data::Source* src, size_t tx_len,
                                            data::Sink* dst, size_t rx_len)
{
    if (_spi == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (_transfer_active || _dma_active || _spi_drain_pending) {
        auto prev = _waitTransferInternal();
        if (!prev.has_value()) {
            return lhal::v2::make_unexpected(prev.error());
        }
    }

    const auto& cfg = context.config;
    if (detail::unimplementedTransferShape(cfg, desc) || cfg.bit_order == BitOrder::LsbFirst ||
        cfg.data_path == DataPath::HalfDuplexSharedMosi) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (desc.command_bytes > 4u || desc.address_bytes > 4u || (desc.dummy_cycles & 7u) != 0u) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if ((tx_len > 0u && src == nullptr) || (rx_len > 0u && dst == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if ((desc.command_bytes > 0u || desc.address_bytes > 0u || tx_len > 0u) && _config.pin_mosi < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (rx_len > 0u && _config.pin_miso < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (cfg.dc_mode == DcMode::Pin && detail::resolveDcPin(cfg, _config.pin_dc) < 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    _clearTransfer();
    _transfer_owner = &bus::OperationSlot::contextOwner(context);

    auto meta = _sendMetaPhases(cfg, desc);
    if (!meta.has_value()) {
        return meta;
    }

    if (tx_len == 0u && rx_len == 0u) {
        return {};
    }

    // TX-only payloads above the threshold attempt zero-copy DMA streaming. A
    // Source that is still being filled stays open however short it is: the
    // progress calls pick up its data later.
    if (rx_len == 0u && (tx_len >= kMinDmaTxBytes || data::detail::SourceReadiness::awaitsRefill(*src))) {
        _transfer_src    = src;
        _tx_remaining    = tx_len;
        _transfer_active = true;
        auto started     = _drainNextSourceChunk(false);
        if (!started.has_value()) {
            _clearTransfer();
        }
        return started;
    }

    return _transferSync(src, tx_len, dst, rx_len, cfg.data_path == DataPath::HalfDuplex);
}

result_t<void> Bus_picosdk::_drainNextSourceChunk(bool allow_block)
{
    while (!_dma_active && !_transfer_failed && _tx_remaining > 0u && _transfer_src != nullptr) {
        const auto lease = data::detail::SourceZeroCopy::acquireDmaLease(*_transfer_src, _tx_remaining);
        if (lease.ptr != nullptr && lease.len > 0u && lease.len <= _tx_remaining) {
            _startDmaWithLease(_transfer_src, lease);
            return {};
        }
        if (lease.len != 0u) {
            data::detail::SourceZeroCopy::releaseDmaLease(*_transfer_src, lease, false);
        }

        if (!allow_block && data::detail::SourceReadiness::awaitsRefill(*_transfer_src) &&
            data::detail::SourceReadiness::readyBytes(*_transfer_src, _tx_remaining) == 0u &&
            !_transfer_src->closed()) {
            return {};
        }

        auto peeked = _transfer_src->peek(_tx_remaining);
        if (!peeked.has_value()) {
            _failTransfer(peeked.error());
            return lhal::v2::make_unexpected(peeked.error());
        }
        if (peeked->size == 0u) {
            if (_transfer_src->closed()) {
                _tx_remaining = 0u;
                return {};
            }
            if (!allow_block && data::detail::SourceReadiness::awaitsRefill(*_transfer_src)) {
                return {};
            }
            _failTransfer(error::error_t::BUFFER_UNDERFLOW);
            return lhal::v2::make_unexpected(error::error_t::BUFFER_UNDERFLOW);
        }

        const auto chunk = peeked->first(_tx_remaining);
        (void)::spi_write_blocking(_spi, chunk.data, chunk.size);
        _spi_drain_pending = false;
        auto adv           = _transfer_src->advance(chunk.size);
        if (!adv.has_value()) {
            _failTransfer(adv.error());
            return adv;
        }
        _transfer_totals.tx += chunk.size;
        _tx_remaining -= chunk.size;
    }
    return {};
}

void Bus_picosdk::_pollProgress(void)
{
    if (_advancing) {
        return;
    }
    detail::TransferProgressScope scope{_advancing};

    if (_dma_active) {
        if (::dma_channel_is_busy(static_cast<unsigned int>(_dma_channel))) {
            return;
        }
        _dma_active = false;
        _transfer_totals.tx += _lease.len;
        _tx_remaining -= _lease.len;
        _releaseActiveLease(true);
    }

    if (!_transfer_failed && _tx_remaining > 0u && _transfer_src != nullptr) {
        (void)_drainNextSourceChunk(false);
    }

    if (!_dma_active && (_tx_remaining == 0u || _transfer_failed) && _spi_drain_pending) {
        (void)_pollSpiDrained();
    }
}

result_t<bus::TransferTotals> Bus_picosdk::_waitTransferInternal(void)
{
    while (_isBusy()) {
        if (_dma_active) {
            ::dma_channel_wait_for_finish_blocking(static_cast<unsigned int>(_dma_channel));
            _dma_active = false;
            _transfer_totals.tx += _lease.len;
            _tx_remaining -= _lease.len;
            _releaseActiveLease(true);
        }
        if (!_transfer_failed && _tx_remaining > 0u && _transfer_src != nullptr) {
            (void)_drainNextSourceChunk(true);
        }
        if (!_dma_active && (_tx_remaining == 0u || _transfer_failed) && _spi_drain_pending) {
            _drainSpiBlocking();
        }
    }

    const bool failed       = _transfer_failed;
    const auto err          = _transfer_error;
    const auto final_totals = _transfer_totals;
    _clearTransfer();
    if (failed) {
        return lhal::v2::make_unexpected(err);
    }
    return final_totals;
}

result_t<bus::TransferTotals> Bus_picosdk::waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_advancing || (_transfer_active && _transfer_owner != owner)) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    return _waitTransferInternal();
}

bool Bus_picosdk::transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_transfer_owner != owner) {
        return false;
    }
    if (_advancing) {
        return true;
    }
    if (!_transfer_active) {
        return false;
    }
    _pollProgress();
    return _isBusy();
}

result_t<bool> Bus_picosdk::deferredTxDrainedBackend(bus::OperationContext<spi::MasterAccessConfig>&)
{
    if (_advancing) {
        return false;
    }
    _pollProgress();
    return !_isBusy();
}

result_t<bool> Bus_picosdk::waitTransferStepBackend(bus::OperationContext<spi::MasterAccessConfig>& context)
{
    const auto* owner = &bus::OperationSlot::contextOwner(context);
    if (_transfer_owner != owner) {
        return false;
    }
    if (_advancing) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (!_transfer_active) {
        return false;
    }
    if (_dma_active) {
        ::dma_channel_wait_for_finish_blocking(static_cast<unsigned int>(_dma_channel));
    }
    _pollProgress();
    if (!_dma_active && (_tx_remaining == 0u || _transfer_failed) && _spi_drain_pending) {
        _drainSpiBlocking();
    }
    return _isBusy();
}

}  // namespace lhal::v2::spi

#endif  // LHAL_FRAMEWORK_HAS_PICOSDK && !LHAL_FRAMEWORK_HAS_ARDUINO

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_PICOSDK_HAL_SPI_SPI_INL
