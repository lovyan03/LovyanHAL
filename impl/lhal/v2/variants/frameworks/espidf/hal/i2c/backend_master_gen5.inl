// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN5_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN5_INL

#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/i2c.hpp"

#if defined(ESP_PLATFORM) && LHAL_ESPIDF_I2C_HAS_MASTER_GEN5

#include "backend_master_write_buffer.inl"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/detail/port_ledger.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/master_stall_limit.hpp"
#include <hal/i2c_ll.h>
#if __has_include(<esp_clk_tree.h>)
#include <esp_clk_tree.h>
#endif

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"

#include <driver/gpio.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
// The SCL timer's register representation is SoC-specific. Keep the target
// selection explicit even when FreeRTOS.h already included sdkconfig.h.
#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#include <climits>
#include <cstdint>

#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"

// i2c_master_multi_buffer_transmit exists from IDF v5.4. The gen5 window
// below that (5.2/5.3, where the bus-device driver already exists) has no
// automated build lane — the CI matrices pin v5.0 / 5.5 / 6.x and only the
// manual `local-ci.sh idf-matrix` covers it — so every use of the capability
// goes through this ONE macro: two hand-written version tests can drift
// apart, and a drift between the split-prefix declaration and the
// multi-buffer call would otherwise drop a split write's payload silently.
#define LHAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0))

namespace lhal::v2::i2c {

namespace {
namespace impl_espidf_gen5 {

// The shared write-buffer helper stays in the variant namespace
// (backend_master_write_buffer.inl); this TU-local alias keeps the
// `detail::` spelling working in the backend implementation below.
namespace detail = ::lhal::v2::variants::frameworks::espidf::hal::i2c::detail;

stall_detail::HardwareLimits stallLimits(uint32_t source_hz)
{
#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S2)
    return {source_hz, I2C_LL_MAX_TIMEOUT, false};
#else
    return {source_hz, I2C_LL_MAX_TIMEOUT, true};
#endif
}

error::error_t mapEspErr(::esp_err_t err)
{
    switch (err) {
        case ESP_ERR_INVALID_STATE:
        case ESP_ERR_INVALID_RESPONSE:
            // The gen5 sync driver returns one code for ANY transfer that did
            // not reach DONE: a NACK, an SCL timeout, arbitration loss or an
            // abort. It is ESP_ERR_INVALID_STATE on v5.x and
            // ESP_ERR_INVALID_RESPONSE on v6.x, where the driver comment names
            // only the NACK. Taking that for I2C_NO_ACK left a stalled bus
            // without recovery, and the next probe crashed. I2C_BUS_ERROR is
            // the closest truthful class the return code allows.
            return error::error_t::I2C_BUS_ERROR;
        case ESP_ERR_NOT_FOUND:  // only from i2c_master_probe()
            return error::error_t::I2C_NO_ACK;
        default:
            return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err,
                                                                                     error::error_t::I2C_BUS_ERROR);
    }
}

::i2c_addr_bit_len_t addressBitLen(bool address_is_10bit)
{
#if SOC_I2C_SUPPORT_10BIT_ADDR
    return address_is_10bit ? I2C_ADDR_BIT_LEN_10 : I2C_ADDR_BIT_LEN_7;
#else
    // I2C_ADDR_BIT_LEN_10 is gated behind SOC_I2C_SUPPORT_10BIT_ADDR (absent on
    // targets without 10-bit support, and on esp32 IDF patches before it was
    // backported: v5.2.4 / v5.3.3 / v5.4.1). ensureDevice() rejects a 10-bit
    // request up front when the cap is missing, so we only reach 7-bit here.
    (void)address_is_10bit;
    return I2C_ADDR_BIT_LEN_7;
#endif
}

bool isValidAddress(const i2c::MasterAccessConfig& cfg)
{
    return cfg.address_is_10bit ? (cfg.address <= 0x03FFu) : (cfg.address <= 0x007Fu);
}

// The vendor accepts a per-transaction budget in signed milliseconds.
// Its internal mutex and event waits can each consume that budget.
result_t<int> transactionTimeoutMs(uint32_t timeout_ms)
{
    auto phase_budget = ::lhal::v2::detail::timeoutMsWithTickPhase(timeout_ms);
    if (!phase_budget.has_value()) {
        return lhal::v2::make_unexpected(phase_budget.error());
    }
    const uint32_t with_phase = *phase_budget;
    if (with_phase > static_cast<uint32_t>(INT_MAX)) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto converted = ::lhal::v2::detail::vendorMsToTicksFloor(static_cast<uint32_t>(with_phase));
    if (!converted.has_value() || pdMS_TO_TICKS(static_cast<uint32_t>(with_phase)) != *converted) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return static_cast<int>(with_phase);
}

result_t<uint32_t> completionBudgetMs(size_t prefix, size_t tx, size_t rx, uint32_t frequency, uint64_t stall_us)
{
    constexpr uint64_t kMarginUs = 20000;
    constexpr uint64_t kMaxUs    = static_cast<uint64_t>(INT_MAX) * 1000;
    // Allow three address bytes for a 10-bit repeated read, plus START,
    // repeated START and STOP or the two distinct START/STOP pairs.
    const uint64_t pulse_us   = stall_us + (1000000ull + frequency - 1) / frequency;
    const uint64_t max_pulses = (kMaxUs - kMarginUs) / pulse_us;
    uint64_t pulses           = 31;
    for (auto bytes : {prefix, tx, rx}) {
        if (pulses > max_pulses || bytes > (max_pulses - pulses) / 9) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        pulses += static_cast<uint64_t>(bytes) * 9;
    }
    return static_cast<uint32_t>((pulses * pulse_us + kMarginUs + 999) / 1000);
}

struct TransferTiming {
    uint32_t scl_wait_us;
    uint32_t completion_budget_ms;
    int vendor_timeout_ms;
    bool stall_degraded;
};

// Drop the timing calculation's temporaries before entering the blocking
// driver, whose stack also needs room for the task context saved on a wait.
__attribute__((noinline)) result_t<TransferTiming> prepareTransferTiming(const MasterAccessConfig& cfg,
                                                                         uint32_t stall_source_hz,
                                                                         bool independent_probe, size_t prefix_size,
                                                                         size_t tx_size, size_t rx_size)
{
    const bool is_probe  = prefix_size == 0 && tx_size == 0 && rx_size == 0;
    const auto limits    = stallLimits(stall_source_hz);
    uint32_t scl_wait_us = 0;
    // Borrowed handles hide the source rate. Bound SDK-default timers with
    // room for upward register quantization on supported controllers.
    uint64_t effective_stall_us = is_probe ? 40000u : 4000u;
    bool stall_degraded         = false;
    if (is_probe) {
        if (cfg.address_is_10bit) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        // IDF v5.5 esp_driver_i2c/i2c_master.c:1312 sets a fixed 20000 us
        // SCL timer for probe, independently of per-device scl_wait_us.
        // Independent probes have no stall setting. Ordinary empty data
        // transfers must compare an explicit request with that fixed timer,
        // including the classic ESP32 register's truncation.
        auto fixed = stall_detail::fixedVendorWait(limits, 20000);
        if (fixed.has_value()) effective_stall_us = fixed->microseconds();
        if (!independent_probe) {
            auto compared = stall_detail::fixedSetting(cfg.stall_limit, fixed);
            if (!compared.has_value()) {
                return lhal::v2::make_unexpected(compared.error());
            }
            stall_degraded = *compared;
        }
    } else if (stall_source_hz == 0) {
        // A borrowed handle hides its clock. Omission keeps the SDK's
        // effective default; an explicit guarantee cannot be established.
        if (cfg.stall_limit) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
    } else {
#if LHAL_DETAIL_ESPIDF_VERSION_HAS_I2C_DEVICE_SCL_WAIT_(ESP_IDF_VERSION)
        const auto requested = cfg.stall_limit ? cfg.stall_limit : stall_detail::defaultRequest(limits);
        auto setting         = stall_detail::vendorSetting(limits, requested);
        if (!setting.has_value()) {
            return lhal::v2::make_unexpected(setting.error());
        }
        scl_wait_us        = setting->vendor_us;
        effective_stall_us = setting->effective.microseconds();
#else
        auto fixed = stall_detail::fixedVendorWait(limits, 2000);
        if (fixed.has_value()) effective_stall_us = fixed->microseconds();
        auto compared = stall_detail::fixedSetting(cfg.stall_limit, fixed);
        if (!compared.has_value()) {
            return lhal::v2::make_unexpected(compared.error());
        }
        stall_degraded = *compared;
#endif
    }
    const uint32_t wire_hz = is_probe ? 100000u : clampMasterClockHz(cfg.freq);
    auto budget            = completionBudgetMs(prefix_size, tx_size, rx_size, wire_hz, effective_stall_us);
    if (!budget.has_value()) return lhal::v2::make_unexpected(budget.error());
    auto timeout = transactionTimeoutMs(*budget);
    if (!timeout.has_value()) return lhal::v2::make_unexpected(timeout.error());
    return TransferTiming{scl_wait_us, *budget, *timeout, stall_degraded};
}

inline int8_t hpControllerCount()
{
#if defined(SOC_HP_I2C_NUM)
    return static_cast<int8_t>(SOC_HP_I2C_NUM);
#elif defined(SOC_I2C_NUM)
    return static_cast<int8_t>(SOC_I2C_NUM);
#else
    return 1;
#endif
}

inline int8_t resolvePortOf(::i2c_master_bus_handle_t handle)
{
#if LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_
    if (handle == nullptr) {
        return -1;
    }
    const int8_t count = hpControllerCount();
    for (int8_t p = 0; p < count; ++p) {
        ::i2c_master_bus_handle_t probed = nullptr;
        if (::i2c_master_get_bus_handle(static_cast<::i2c_port_t>(p), &probed) == ESP_OK && probed == handle) {
            return p;
        }
    }
#else
    // No public handle-to-port query on this ESP-IDF line (5.3.x); the
    // port stays unresolved and callers treat -1 as "unknown".
    (void)handle;
#endif
    return -1;
}

/// Clock a target that was cut off in the middle of a read until it lets go of SDA, then end its
/// transaction. Call it while no controller owns the pins.
///
/// The clocks of i2c_master_bus_reset() are not enough. They are lost while something still holds
/// SCL low, and on an ESP32-S3 an AXP2101 sometimes kept SDA low even after a run with SCL free.
/// Clocked here, it let go within eight clocks every time.
inline void releaseSdaByClock(::gpio_num_t scl, ::gpio_num_t sda)
{
    // An LP port leaves the digital input of its pins off, which would read as low.
    // gpio_input_enable() is not public before ESP-IDF 5.4.
    (void)::gpio_set_direction(scl, GPIO_MODE_INPUT);
    (void)::gpio_set_direction(sda, GPIO_MODE_INPUT);
    // With SCL held low nothing can be clocked; the next recovery tries again.
    if (::gpio_get_level(sda) != 0 || ::gpio_get_level(scl) == 0) return;

    constexpr uint32_t kHalfPeriodUs = 5;  // 100 kHz
    constexpr int kMaxClocks         = 9;  // Eight data bits and the ACK, which stays high here.
    for (const auto pin : {scl, sda}) {
        (void)::gpio_set_level(pin, 1);
        ::gpio_config_t cfg = {};
        cfg.pin_bit_mask    = 1ULL << static_cast<unsigned>(pin);
        cfg.mode            = GPIO_MODE_INPUT_OUTPUT_OD;
        cfg.pull_up_en      = GPIO_PULLUP_ENABLE;
        (void)::gpio_config(&cfg);
    }
    runtime::delayUs(kHalfPeriodUs);
    for (int i = 0; i < kMaxClocks && ::gpio_get_level(sda) == 0; ++i) {
        (void)::gpio_set_level(scl, 0);
        runtime::delayUs(kHalfPeriodUs);
        (void)::gpio_set_level(scl, 1);
        runtime::delayUs(kHalfPeriodUs);
        if (::gpio_get_level(scl) == 0) return;  // Somebody holds it low now: no clock, no STOP.
    }
    if (::gpio_get_level(sda) == 0) return;
    // The high bit may be data. START and STOP with SCL kept high end the read in any case.
    (void)::gpio_set_level(sda, 0);
    runtime::delayUs(kHalfPeriodUs);
    (void)::gpio_set_level(sda, 1);
    runtime::delayUs(kHalfPeriodUs);
}
}  // namespace impl_espidf_gen5
}  // namespace

result_t<bus::WaitFor> Bus_espidf::maxStallLimit() const
{
    const auto limits = impl_espidf_gen5::stallLimits(_stall_source_hz);
#if LHAL_DETAIL_ESPIDF_VERSION_HAS_I2C_DEVICE_SCL_WAIT_(ESP_IDF_VERSION)
    auto setting = stall_detail::vendorSetting(limits, std::nullopt);
    if (!setting.has_value()) {
        return lhal::v2::make_unexpected(setting.error());
    }
    return setting->effective;
#else
    return stall_detail::fixedVendorWait(limits, 2000);
#endif
}

error::error_t Bus_espidf::attachBorrowedNative(::i2c_master_bus_handle_t bus_handle)
{
    // The borrowed handle was set up by its owner: no pin of the local device
    // is resolved here, so this entry does not wait for a Hal to be bound.
    if (!initializationAllowed(false)) {
        return error::error_t::INVALID_STATE;
    }
    if (bus_handle == nullptr) {
        return error::error_t::INVALID_ARGUMENT;
    }
    if (_bus_handle != nullptr) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return closed.error_code;
        }
    }
    _bus_handle      = bus_handle;
    _read_unfinished = false;
    _owns_bus        = false;
    _controller_port = impl_espidf_gen5::resolvePortOf(bus_handle);
    // The public borrowed handle does not expose its selected source clock.
    _stall_source_hz = 0;
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardownBackend();
        return initialized.error();
    }
    return error::error_t::OK;
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    // The portable config deliberately has no controller field, so this
    // path picks any free HP controller itself instead of delegating to
    // the SDK's auto-select: the SDK ledger does not know the direct-LL
    // slave, and a slave claiming a port on another task at the same
    // moment could otherwise be handed the very port the SDK is about
    // to choose. initBackend claims the candidate port in the shared
    // ledger before creating the bus; a BUSY from that claim (or from an
    // occupied port) means "try the next HP port", not a hard failure.
    const int8_t hp_count = impl_espidf_gen5::hpControllerCount();
    if (_owns_bus && _controller_port >= 0 && _controller_port < hp_count) {
        return initBackend(config, static_cast<int8_t>(_controller_port));
    }
    for (int8_t p = 0; p < hp_count; ++p) {
        auto created = initBackend(config, p);
        if (created.has_value() || created.error() != error::error_t::BUSY) {
            return created;
        }
    }
    return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
}

result_t<void> Bus_espidf::initBackend(const IBusConfig& config, int8_t controller, bool recovering)
{
    if (recovering) {
        if (!initializationAllowed(false)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
    } else {
        auto init_allowed = checkInitialization(false);
        if (!init_allowed.has_value()) {
            return lhal::v2::make_unexpected(init_allowed.error());
        }
    }
    if (config.pin_scl < 0 || config.pin_sda < 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (controller < 0) return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    const bool reuse_port = _port_claimed && _controller_port == controller;
    if (!reuse_port && !detail_espidf_i2c_slave::tryClaimPort(controller)) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
#if LHAL_DETAIL_ESPIDF_I2C_HAS_GET_BUS_HANDLE_
    ::i2c_master_bus_handle_t existing = nullptr;
    if (!reuse_port && ::i2c_master_get_bus_handle(static_cast<::i2c_port_t>(controller), &existing) == ESP_OK &&
        existing) {
        detail_espidf_i2c_slave::releasePort(controller);
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
#endif
    const auto previous_clock = _stall_source_hz;
    if (reuse_port) {
        // Keep the HAL reservation across a same-port SDK reconfiguration.
        _port_claimed = false;
        auto closed   = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            _port_claimed = true;
            return lhal::v2::make_unexpected(closed.error_code);
        }
    }
    ::i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port                  = controller;
    bus_config.scl_io_num                = static_cast<::gpio_num_t>(config.pin_scl);
    bus_config.sda_io_num                = static_cast<::gpio_num_t>(config.pin_sda);
#if LHAL_ESPIDF_I2C_LP_POOL
    // clk_source / lp_source_clk share a union (driver/i2c_master.h): an
    // LP_I2C port needs the LP source clock, and assigning the HP member
    // here would just be reinterpreting the same bits under the wrong name
    // for that port -- so branch on which member to set instead of always
    // assigning clk_source.
    if (isLowPowerControllerForI2C(controller)) {
        bus_config.lp_source_clk = LP_I2C_SCLK_DEFAULT;
    } else {
        bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    }
#else
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
#endif
    bus_config.glitch_ignore_cnt = 7;
    // Keep the gen5 master in ESP-IDF's synchronous mode. Setting
    // trans_queue_depth > 0 switches the bus to the experimental async queue
    // path; that path is not compatible with i2c_master_probe(), reports bus
    // errors only through callbacks, and constrains async use to one active
    // device per bus. LHAL therefore keeps hardware I2C synchronous and
    // reserves ServiceRunner-driven async for software I2C and other backends
    // whose state machine is fully owned by LHAL.
    bus_config.trans_queue_depth = 0;
    // enable_internal_pullup applies uniformly regardless of HP vs. LP port
    // (i2c_master.c: `pull_up_enable = bus_config->flags.enable_internal_pullup`
    // is the same assignment either way; ESP-IDF v5.5.3 checked) -- no LP-
    // specific branch needed here. Hardware measurement on an LP_I2C-capable
    // chip confirms LP_I2C works with this flag set as-is.
    bus_config.flags.enable_internal_pullup = 1;

    // Covers a rebuild inside a recovery and one that a failed rebuild left for the next access.
    if (recovering && _bus_handle == nullptr) {
        impl_espidf_gen5::releaseSdaByClock(bus_config.scl_io_num, bus_config.sda_io_num);
    }
    ::i2c_master_bus_handle_t created = nullptr;
    auto err                          = ::i2c_new_master_bus(&bus_config, &created);
    if (err != ESP_OK) {
        if (reuse_port) {
            // The SDK cannot configure two handles for this port. Restore its
            // previous pins under the same reservation if replacement failed.
            bus_config.scl_io_num = static_cast<::gpio_num_t>(_config.pin_scl);
            bus_config.sda_io_num = static_cast<::gpio_num_t>(_config.pin_sda);
            if (::i2c_new_master_bus(&bus_config, &_bus_handle) == ESP_OK) {
                _controller_port = controller;
                _owns_bus        = true;
                _port_claimed    = true;
                _stall_source_hz = previous_clock;
            } else {
                _rebuild_port = controller;
            }
        }
        if (!_port_claimed || _controller_port != controller) detail_espidf_i2c_slave::releasePort(controller);
        // During explicit-port allocation INVALID_STATE / NOT_FOUND denote a port
        // already acquired by an SDK client. Wire operations use a different mapping.
        auto mapped = (err == ESP_ERR_INVALID_STATE || err == ESP_ERR_NOT_FOUND) ? error::error_t::BUSY
                                                                                 : impl_espidf_gen5::mapEspErr(err);
        ::lhal::v2::variants::frameworks::espidf::detail::logDriverSetupFailure("i2c_new_master_bus", err, mapped);
        return lhal::v2::make_unexpected(mapped);
    }
    if (_bus_handle != nullptr) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            (void)::i2c_del_master_bus(created);
            detail_espidf_i2c_slave::releasePort(controller);
            return lhal::v2::make_unexpected(closed.error_code);
        }
    }
    _bus_handle      = created;
    _read_unfinished = false;
    _port_claimed    = true;
    _controller_port = controller;
    _config          = config;
    _owns_bus        = true;
    _rebuild_port    = -1;
    _stall_source_hz = 0;
#if __has_include(<esp_clk_tree.h>)
    // Same source and precision as i2c_select_periph_clock() in
    // esp_driver_i2c/i2c_common.c; the union also carries an LP source.
    if (::esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(bus_config.clk_source),
                                       ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &_stall_source_hz) != ESP_OK) {
        _stall_source_hz = 0;
    }
#endif
    // Only public initialization resets lifecycle state. A rebuilt driver
    // still needs idle verification before recovery can clear the wire fault.
    if (recovering) return {};
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)teardownBackend();
        return initialized;
    }
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    auto removed = removeDevice();
    if (!removed.has_value()) {
        return bus::CloseOutcome::partialOrUnknown(removed.error());
    }

    if (_bus_handle != nullptr && _owns_bus) {
        // Transactional teardown: clear the handle/ownership only after
        // the ESP-IDF delete succeeds (see gen4). On error keep them set so the
        // dtor / a retry can free the bus, and a swap keeps a usable old backend.
        auto mapped = impl_espidf_gen5::mapEspErr(::i2c_del_master_bus(_bus_handle));
        if (error::isError(mapped)) {
            return bus::CloseOutcome::partialOrUnknown(mapped);
        }
        if (_port_claimed) {
            detail_espidf_i2c_slave::releasePort(static_cast<int8_t>(_controller_port));
            _port_claimed = false;
        }
        _bus_handle      = nullptr;
        _owns_bus        = false;
        _controller_port = -1;
        _rebuild_port    = -1;
        _stall_source_hz = 0;
        recordEffectiveFrequency(0);
        return bus::CloseOutcome::success();
    }
    if (_port_claimed) {
        detail_espidf_i2c_slave::releasePort(static_cast<int8_t>(_controller_port));
        _port_claimed = false;
    }
    _bus_handle      = nullptr;
    _owns_bus        = false;
    _controller_port = -1;
    _rebuild_port    = -1;
    _stall_source_hz = 0;
    recordEffectiveFrequency(0);
    return bus::CloseOutcome::success();
}

result_t<void> Bus_espidf::removeDevice(void)
{
    if (_dev_handle == nullptr) {
        return {};
    }

    auto mapped = impl_espidf_gen5::mapEspErr(::i2c_master_bus_rm_device(_dev_handle));
    if (error::isError(mapped)) {
        return lhal::v2::make_unexpected(mapped);
    }
    _dev_handle           = nullptr;
    _dev_addr             = 0;
    _dev_freq             = 0;
    _dev_scl_wait_us      = 0;
    _dev_address_is_10bit = false;
    recordEffectiveFrequency(0);
    return {};
}

// A wire-level fault (SCL-stretch timeout / bus error; NACK excluded, the
// driver drives a STOP for that case on its own) leaves residue in three
// places, each needing its own recovery step:
//  1. The wire may hold an unterminated transaction: the gen5 software-timeout
//     path only marks driver state and defers the FSM reset / clear-bus to the
//     *next* transaction, during which a listening slave keeps shifting in
//     whatever appears on the wire as continued transaction data. Reset (STOP +
//     clear pulses) immediately instead of leaving that window open.
//  2. i2c_master_bus_reset() is a hardware-FSM reset only -- the driver's
//     software state survives it. On SOC_I2C_STOP_INDEPENDENT targets (classic
//     ESP32) the gen5 driver never clears its contains_read flag once a read
//     ran, so after a fault burst every completion interrupt still re-enters
//     the driver's receive handler, which dereferences the current operation's
//     data pointer without a NULL guard -- measured on hardware as a
//     deterministic StoreProhibited (EXCVADDR=0) when a stretch-timeout burst
//     races transaction teardown. Rebuilding the bus is the only
//     application-level way to reset that state, so rebuild owned buses.
//  3. Idle/settle phases use independent finite recovery limits.
//     Just before the rebuild, releaseSdaByClock() tries to free a target that still
//     holds SDA.
//  4. The clear pulses of i2c_master_bus_reset() may leave a target in the
//     middle of a byte. A GT911 then ignores the next address, whatever the
//     delay, and since ESP-IDF 5.x cannot tell a NACK from a bus error, that
//     failure would start another recovery: the target never came back. One
//     empty START / address / STOP to a reserved address resynchronizes it.
// A known reset/rebuild/idle failure is returned to the caller as Stuck.
result_t<void> Bus_espidf::recoverBusAfterWireFault(error::error_t mapped)
{
    if (mapped != error::error_t::TIMEOUT_ERROR && mapped != error::error_t::I2C_BUS_ERROR) {
        return {};
    }
    if (_bus_handle == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Reset errors describe recovery itself; INVALID_STATE here is not the
    // ambiguous transaction status that the wire mapper translates to BUS_ERROR.
    const auto reset_err = ::i2c_master_bus_reset(_bus_handle);
    auto reset           = ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(
        reset_err, error::error_t::I2C_BUS_ERROR, error::error_t::INVALID_STATE);
    if (error::isError(reset)) {
        LHAL_LOGE("i2c", "i2c_master_bus_reset failed: esp_err=0x%x (%s)", static_cast<unsigned>(reset_err),
                  error::toString(reset));
        return lhal::v2::make_unexpected(reset);
    }
    if (_owns_bus) {
        // Keep the resolved controller port across rebuild so controllerId()
        // stays consistent (if another caller grabs that port in the window,
        // rebuild fails and stays pending rather than silently migrating).
        const auto config    = _config;
        const int controller = _controller_port;
        auto closed          = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            LHAL_LOGE("i2c", "i2c recovery teardown failed: %s", error::toString(closed.error_code));
            return lhal::v2::make_unexpected(closed.error_code);
        }
        auto rebuilt = initBackend(config, static_cast<int8_t>(controller), true);
        if (!rebuilt.has_value()) {
            _rebuild_port = static_cast<int8_t>(controller);
            return lhal::v2::make_unexpected(rebuilt.error());
        }
    }
    auto settled = settleAfterReset();
    if (!settled.has_value()) {
        LHAL_LOGE("i2c", "i2c recovery settle failed: %s", error::toString(settled.error()));
    }
    return settled;
}

// Step 4 above, for every path that ends a reset or a rebuild.
result_t<void> Bus_espidf::settleAfterReset()
{
    auto idle = confirmBusIdle();
    if (!idle.has_value()) return idle;
    constexpr uint16_t kReservedAddress = 0x7F;
    constexpr uint32_t kResyncTimeoutMs = 10;
    if (!_owns_bus) {
#if LHAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER
        // A borrowed bus is not rebuilt, so the driver still holds the position of an unfinished
        // read, and the interrupt of a later i2c_master_probe() can store through a null
        // pointer. A device transfer resets that position. An empty write does it, and puts the
        // same START / address / STOP on the wire.
        i2c::MasterAccessConfig cfg{};
        cfg.address  = kReservedAddress;
        cfg.freq     = 100000u;
        auto ensured = ensureDevice(cfg, kResyncTimeoutMs * 1000u);
        if (!ensured.has_value()) return ensured;
        const auto wait = impl_espidf_gen5::transactionTimeoutMs(kResyncTimeoutMs);
        if (!wait.has_value()) return lhal::v2::make_unexpected(wait.error());
        uint8_t unused = 0;
        ::i2c_master_transmit_multi_buffer_info_t none[1]{};
        none[0].write_buffer = &unused;
        none[0].buffer_size  = 0;
        const auto sent      = ::i2c_master_multi_buffer_transmit(_dev_handle, none, 1, *wait);
        auto removed         = removeDevice();
        if (!removed.has_value()) return removed;
            // No device answers here, so the expected result is the code of a transfer that started
            // and did not finish. Any other error came before the driver reset the position. On 5.x
            // a failed clear-bus before the start has the same code; the reset that just succeeded
            // makes that unlikely.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        constexpr ::esp_err_t kUnfinished = ESP_ERR_INVALID_RESPONSE;
#else
        constexpr ::esp_err_t kUnfinished = ESP_ERR_INVALID_STATE;
#endif
        if (sent != ESP_OK && sent != kUnfinished) {
            return lhal::v2::make_unexpected(impl_espidf_gen5::mapEspErr(sent));
        }
        _read_unfinished = false;
        return confirmBusIdle();
#else
        // ESP-IDF 5.3 keeps the position across transfers: sending anything here could itself
        // run into the null pointer.
        _read_unfinished = false;
        return {};
#endif
    }

    const auto timeout = impl_espidf_gen5::transactionTimeoutMs(kResyncTimeoutMs);
    if (!timeout.has_value()) return lhal::v2::make_unexpected(timeout.error());
    const auto mapped = impl_espidf_gen5::mapEspErr(::i2c_master_probe(_bus_handle, kReservedAddress, *timeout));
    // With or without an ACK the probe ended with STOP.
    if (!error::isError(mapped) || mapped == error::error_t::I2C_NO_ACK) return {};
    // Otherwise the controller may still be in the middle of it, even with both lines high, and
    // the driver has already dropped its timeout state. Let the next access recover again.
    return lhal::v2::make_unexpected(mapped);
}

bool Bus_espidf::linesIdle() const
{
    if (_config.pin_scl < 0 || _config.pin_sda < 0) return true;
    return ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_scl)) != 0 &&
           ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_sda)) != 0;
}

result_t<void> Bus_espidf::waitLinesIdle()
{
    if (linesIdle()) return {};
    constexpr uint32_t kIdleWaitBudgetUs = 15000;
    constexpr uint32_t kIdlePollStepUs   = 50;
    const uint64_t idle_started          = service::sharedNowUs();
    while (!linesIdle()) {
        if (service::sharedNowUs() - idle_started >= kIdleWaitBudgetUs) {
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        }
        runtime::yield();
        runtime::delayUs(kIdlePollStepUs);
    }
    return {};
}

result_t<void> Bus_espidf::confirmBusIdle()
{
    constexpr uint32_t kSettleUs = 2000;
    auto idle                    = waitLinesIdle();
    if (!idle.has_value()) return idle;
    runtime::delayUs(kSettleUs);
    return {};
}

result_t<void> Bus_espidf::ensureDevice(const i2c::MasterAccessConfig& cfg, uint32_t scl_wait_us)
{
#if !SOC_I2C_SUPPORT_10BIT_ADDR
    if (cfg.address_is_10bit) {
        // This target's I2C peripheral does not expose 10-bit addressing.
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#endif
    bool clamped        = false;
    const uint32_t freq = clampMasterClockHz(cfg.freq, &clamped);
    if (_dev_handle != nullptr && _dev_addr == cfg.address && _dev_freq == freq && _dev_scl_wait_us == scl_wait_us &&
        _dev_address_is_10bit == cfg.address_is_10bit) {
        return {};
    }
    if (clamped) {
        LHAL_LOGW("i2c", "I2C master clock %u Hz exceeds the peripheral ceiling; clamped to %u Hz",
                  static_cast<unsigned>(cfg.freq), static_cast<unsigned>(freq));
    }

    auto removed = removeDevice();
    if (!removed.has_value()) {
        return lhal::v2::make_unexpected(removed.error());
    }

    ::i2c_device_config_t dev_config = {};
    dev_config.dev_addr_length       = impl_espidf_gen5::addressBitLen(cfg.address_is_10bit);
    dev_config.device_address        = cfg.address;
    dev_config.scl_speed_hz          = freq;
#if LHAL_DETAIL_ESPIDF_VERSION_HAS_I2C_DEVICE_SCL_WAIT_(ESP_IDF_VERSION)
    dev_config.scl_wait_us = scl_wait_us;
#endif

    auto err    = ::i2c_master_bus_add_device(_bus_handle, &dev_config, &_dev_handle);
    auto mapped = impl_espidf_gen5::mapEspErr(err);
    if (error::isError(mapped)) {
        _dev_handle = nullptr;
        return lhal::v2::make_unexpected(mapped);
    }

    _dev_addr             = cfg.address;
    _dev_freq             = freq;
    _dev_scl_wait_us      = scl_wait_us;
    _dev_address_is_10bit = cfg.address_is_10bit;
    recordEffectiveFrequency(freq);

    return {};
}

bool Bus_espidf::splitPrefixSupportedBackend(void) const
{
#if LHAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER
    // i2c_master_multi_buffer_transmit chains raw buffers after ADDR|W,
    // so the base may deliver the prefix span unmerged and the dominant
    // register-write path stays copy-free.
    return true;
#else
    return false;
#endif
}

result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    if (_bus_handle != nullptr) return recoverBusAfterWireFault(error::error_t::I2C_BUS_ERROR);
    if (_rebuild_port < 0) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);

    const auto config = _config;
    auto rebuilt      = initBackend(config, _rebuild_port, true);
    if (!rebuilt.has_value()) return rebuilt;
    return settleAfterReset();
}

result_t<void> Bus_espidf::transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                     const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                                     data::ConstDataSpan tx, data::DataSpan rx)
{
    context.runtime.ending = bus::EndState::NotRun;
    const auto& cfg        = context.config;
    if (_bus_handle == nullptr) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    if (cfg.freq == 0 || !impl_espidf_gen5::isValidAddress(cfg)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const bool have_tx = prefix.size != 0 || tx.size != 0;
    const bool have_rx = rx.size != 0;
    const auto timing  = impl_espidf_gen5::prepareTransferTiming(cfg, _stall_source_hz, desc.isIndependentProbe(),
                                                                 prefix.size, tx.size, rx.size);
    if (!timing.has_value()) return lhal::v2::make_unexpected(timing.error());
    bool started = false;
    auto runWire = [&](auto&& call) -> result_t<void> {
        if (!started && bus::remainingTimeout(context.runtime, service::sharedNowUs()) == 0)
            return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
        started = true;
        recordTimeoutDegradation(false, timing->stall_degraded);
        context.runtime.ending     = bus::EndState::Unknown;
        const auto wire_started_us = service::sharedNowUs();
        const ::esp_err_t wire_err = call(timing->vendor_timeout_ms);
        const auto mapped          = impl_espidf_gen5::mapEspErr(wire_err);
        _read_unfinished           = wire_err != ESP_OK && (have_rx || _read_unfinished);
        if (error::isError(mapped)) {
            const bool recover = mapped == error::error_t::TIMEOUT_ERROR || mapped == error::error_t::I2C_BUS_ERROR;
            // The SDK can report the same status for a wire stall and for
            // its own wait expiring. Only a fault at or beyond this full
            // completion budget indicates the SDK watchdog was reached.
            const bool sdk_expired = recover && service::sharedNowUs() - wire_started_us >=
                                                    static_cast<uint64_t>(timing->completion_budget_ms) * 1000;
            auto recovered = recoverBusAfterWireFault(mapped);
            if (!recovered.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = recovered.error();
                context.runtime.stage        = bus::TransferStage::Recover;
            } else if (recover || mapped == error::error_t::I2C_NO_ACK || waitLinesIdle().has_value()) {
                // ESP_ERR_NOT_FOUND (I2C_NO_ACK from probe) already completes STOP
                // in the driver; checking gpio_get_level there would false-trip on
                // targets whose GPIO input register does not mirror I2C pull-ups
                // (e.g. QEMU or LP_I2C).
                context.runtime.ending = bus::EndState::Released;
            } else {
                auto forced = recoverBusAfterWireFault(error::error_t::I2C_BUS_ERROR);
                if (!forced.has_value()) {
                    context.runtime.ending       = bus::EndState::Stuck;
                    context.runtime.ending_error = forced.error();
                    context.runtime.stage        = bus::TransferStage::Recover;
                } else {
                    context.runtime.ending = bus::EndState::Released;
                }
            }
            return lhal::v2::make_unexpected(sdk_expired ? error::error_t::IO_ERROR : mapped);
        }
        if (!_owns_bus) {
            // A borrowed bus may have been created with
            // trans_queue_depth > 0, where the calls above return ESP_OK
            // once the transaction is queued, with our buffers still
            // referenced by the driver. There is no public query for
            // that mode, so wait for the queue to drain on every
            // borrowed transfer: on a synchronous bus this is a no-op
            // (nothing is inflight), and on an async bus it keeps the
            // Released ending honest. The borrowing contract still
            // requires a synchronous bus -- in async mode the SDK
            // reports wire errors only through callbacks this backend
            // does not register, so an error after queueing cannot be
            // surfaced here.
            const auto waited =
                impl_espidf_gen5::mapEspErr(::i2c_master_bus_wait_all_done(_bus_handle, timing->vendor_timeout_ms));
            if (error::isError(waited)) {
                _read_unfinished = have_rx || _read_unfinished;
                auto recovered   = recoverBusAfterWireFault(waited);
                if (!recovered.has_value()) {
                    context.runtime.ending       = bus::EndState::Stuck;
                    context.runtime.ending_error = recovered.error();
                    context.runtime.stage        = bus::TransferStage::Recover;
                } else {
                    context.runtime.ending = bus::EndState::Released;
                }
                return lhal::v2::make_unexpected(waited);
            }
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    };
    if (!have_tx && !have_rx) {
        auto removed = removeDevice();
        if (!removed.has_value()) {
            return lhal::v2::make_unexpected(removed.error());
        }
        if (_read_unfinished) {
            // The driver keeps the position of an unfinished read, and i2c_master_probe() does not
            // reset it: its interrupt would follow a null pointer. Whatever the read reported,
            // clear the position first, or do not call the driver at all.
            auto recovered = recoverBusAfterWireFault(error::error_t::I2C_BUS_ERROR);
            if (!recovered.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = recovered.error();
                context.runtime.stage        = bus::TransferStage::Recover;
                return recovered;
            }
        }
        return runWire([&](int timeout) { return ::i2c_master_probe(_bus_handle, cfg.address, timeout); });
    }
    auto ensured = ensureDevice(cfg, timing->scl_wait_us);
    if (!ensured.has_value()) {
        return ensured;
    }
    if (!have_rx) {
#if LHAL_ESPIDF_I2C_GEN5_HAS_MULTI_BUFFER
        if (prefix.size > 0 && tx.size > 0) {
            ::i2c_master_transmit_multi_buffer_info_t buffers[2]{};
            buffers[0].write_buffer = const_cast<uint8_t*>(prefix.data);
            buffers[0].buffer_size  = prefix.size;
            buffers[1].write_buffer = const_cast<uint8_t*>(tx.data);
            buffers[1].buffer_size  = tx.size;
            return runWire(
                [&](int timeout) { return ::i2c_master_multi_buffer_transmit(_dev_handle, buffers, 2, timeout); });
        }
#else
        if (prefix.size > 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
#endif
        const auto only = prefix.size > 0 ? prefix : tx;
        return runWire([&](int timeout) { return ::i2c_master_transmit(_dev_handle, only.data, only.size, timeout); });
    }
    if (!have_tx) {
        return runWire([&](int timeout) { return ::i2c_master_receive(_dev_handle, rx.data, rx.size, timeout); });
    }
    data::ConstDataSpan tx_all = prefix.size > 0 ? prefix : tx;
    impl_espidf_gen5::detail::TempWriteBuffer merged;
    if (prefix.size > 0 && tx.size > 0) {
        data::MemorySource payload{tx};
        auto built = merged.build(prefix, &payload, tx.size);
        if (!built.has_value()) {
            return lhal::v2::make_unexpected(built.error());
        }
        tx_all = {merged.data(), merged.size()};
    }
    if (cfg.use_restart) {
        return runWire([&](int timeout) {
            return ::i2c_master_transmit_receive(_dev_handle, tx_all.data, tx_all.size, rx.data, rx.size, timeout);
        });
    }
    auto written =
        runWire([&](int timeout) { return ::i2c_master_transmit(_dev_handle, tx_all.data, tx_all.size, timeout); });
    if (!written.has_value()) {
        return written;
    }
    return runWire([&](int timeout) { return ::i2c_master_receive(_dev_handle, rx.data, rx.size, timeout); });
}

}  // namespace lhal::v2::i2c

#endif

#endif
