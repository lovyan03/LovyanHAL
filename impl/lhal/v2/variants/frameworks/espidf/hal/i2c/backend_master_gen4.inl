// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN4_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_GEN4_INL

#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/i2c.hpp"

#if defined(ESP_PLATFORM) && !LHAL_ESPIDF_I2C_HAS_MASTER_GEN5 && LHAL_ESPIDF_I2C_HAS_MASTER_GEN4

#include "lhal/v2/variants/frameworks/espidf/detail/esp_err_map.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/detail/port_ledger.hpp"
#include "lhal/v2/variants/frameworks/espidf/hal/i2c/master_stall_limit.hpp"
#include "backend_master_sda_release.inl"
#include <soc/i2c_reg.h>
#if __has_include(<soc/soc.h>)
#include <soc/soc.h>
#endif
#if __has_include(<esp_private/esp_clk.h>)
#include <esp_private/esp_clk.h>
#endif

#include <driver/gpio.h>
#include <esp_err.h>

#include <cstdint>

#include "lhal/v2/variants/frameworks/freertos/hal/runtime/time.hpp"

namespace lhal::v2::i2c {

namespace {
namespace impl_espidf_gen4 {

error::error_t mapEspErr(::esp_err_t err)
{
    // The command-link driver reports a NACKed transfer as plain ESP_FAIL.
    if (err == ESP_FAIL) {
        return error::error_t::I2C_NO_ACK;
    }
    return ::lhal::v2::variants::frameworks::espidf::detail::mapEspErrCommon(err, error::error_t::I2C_BUS_ERROR);
}

stall_detail::HardwareLimits stallLimits()
{
    // The legacy driver's clk_flags=0 selects its first available source:
    // APB, then XTAL, then RTC/ref tick. Match its runtime source-clock queries; retain older SDK constant fallbacks.
    // IDF v4.4/v5.5 driver/i2c*.c: i2c_get_clk_src()/s_get_clk_src().
    uint32_t source_hz = 0;
#if __has_include(<esp_private/esp_clk.h>) && SOC_I2C_SUPPORT_APB
    source_hz = static_cast<uint32_t>(::esp_clk_apb_freq());
#elif __has_include(<esp_private/esp_clk.h>) && SOC_I2C_SUPPORT_XTAL
    source_hz = static_cast<uint32_t>(::esp_clk_xtal_freq());
#elif SOC_I2C_SUPPORT_APB && defined(APB_CLK_FREQ)
    source_hz = APB_CLK_FREQ;
#elif SOC_I2C_SUPPORT_XTAL && defined(XTAL_CLK_FREQ)
    source_hz = XTAL_CLK_FREQ;
#endif
    // Legacy SoCs use both REG_V and VALUE_V for the same exponent width.
    // Register spelling does not determine linear versus exponent encoding.
#if defined(I2C_TIME_OUT_REG_V)
    constexpr uint32_t maximum = I2C_TIME_OUT_REG_V;
#elif defined(I2C_TIME_OUT_VALUE_V)
    constexpr uint32_t maximum = I2C_TIME_OUT_VALUE_V;
#else
#error "Legacy I2C timeout register metadata is unavailable."
#endif
#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S2)
    return {source_hz, maximum, false};
#else
    return {source_hz, maximum, true};
#endif
}

}  // namespace impl_espidf_gen4
}  // namespace

result_t<bus::WaitFor> Bus_espidf::maxStallLimit() const
{
    return stall_detail::maximumWait(impl_espidf_gen4::stallLimits());
}

result_t<void> Bus_espidf::init(const IBusConfig& config)
{
    return initBackend(config, static_cast<int8_t>(I2C_NUM_0));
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
    if (!::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::isValidOutputMcuPin(config.pin_scl) ||
        !::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::isValidOutputMcuPin(config.pin_sda)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Tear down the previous driver while `_port` still names the OLD port;
    // adopting the new config first would delete the wrong driver and
    // leak the old one.
    if (_installed) {
        auto closed = teardownBackend();
        if (closed.disposition != bus::CloseDisposition::Success) {
            return lhal::v2::make_unexpected(closed.error_code);
        }
    }
    _config = config;
    _port   = static_cast<::i2c_port_t>(controller);

    if (!detail_espidf_i2c_slave::tryClaimPort(controller)) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    _port_claimed = true;

    ::i2c_config_t conf   = {};
    conf.mode             = I2C_MODE_MASTER;
    conf.sda_io_num       = static_cast<int>(_config.pin_sda);
    conf.scl_io_num       = static_cast<int>(_config.pin_scl);
    conf.sda_pullup_en    = true;
    conf.scl_pullup_en    = true;
    conf.master.clk_speed = 100000;
    conf.clk_flags        = 0;

    ::esp_err_t status    = ESP_OK;
    error::error_t mapped = error::error_t::OK;
    const char* failed_fn = nullptr;
    {
        ::lhal::v2::variants::frameworks::espidf::hal::i2c::detail::ScopedSdaReleaseGuard sda_guard;
        sda_guard.release(_config.pin_scl, _config.pin_sda);
        status = ::i2c_param_config(_port, &conf);
        mapped = impl_espidf_gen4::mapEspErr(status);
        if (error::isError(mapped)) {
            failed_fn = "i2c_param_config";
        } else {
            status = ::i2c_driver_install(_port, I2C_MODE_MASTER, 0, 0, 0);
            mapped = impl_espidf_gen4::mapEspErr(status);
            if (error::isError(mapped)) {
                // Known legacy IDF limitation: public API provides no undo for
                // i2c_hw_enable() or non-symmetric input routes installed by
                // i2c_param_config(); sda_guard still restores the pin mux.
                failed_fn = "i2c_driver_install";
            } else {
                sda_guard.dismiss();
            }
        }
    }
    if (failed_fn != nullptr) {
        ::lhal::v2::variants::frameworks::espidf::detail::logDriverSetupFailure(failed_fn, status, mapped);
        detail_espidf_i2c_slave::releasePort(static_cast<int8_t>(_port));
        _port_claimed = false;
        return lhal::v2::make_unexpected(mapped);
    }
    _installed    = true;
    _applied_freq = conf.master.clk_speed;
    recordEffectiveFrequency(_applied_freq);
    // Replace the ten SCL periods installed by i2c_param_config with the
    // same default we use for transfers without an explicit stall limit.
    const auto limits  = impl_espidf_gen4::stallLimits();
    const auto setting = stall_detail::directSetting(limits, stall_detail::defaultRequest(limits));
    if (!setting.has_value()) {
        (void)teardownBackend();
        return lhal::v2::make_unexpected(setting.error());
    }
    mapped = impl_espidf_gen4::mapEspErr(::i2c_set_timeout(_port, static_cast<int>(setting->register_value)));
    if (error::isError(mapped)) {
        (void)teardownBackend();
        return lhal::v2::make_unexpected(mapped);
    }
    _applied_scl_timeout = setting->register_value;
    if (!recovering) {
        auto initialized = markInitializationSucceeded(false);
        if (!initialized.has_value()) {
            (void)teardownBackend();
            return initialized;
        }
    }
    _rebuild_pending = false;
    return {};
}

bus::CloseOutcome Bus_espidf::teardownBackend(void)
{
    if (_installed) {
        // Transactional teardown: clear ownership flags only AFTER the
        // ESP-IDF free succeeds. i2c_driver_delete returns an error on bad args /
        // wrong state without having freed the driver, so on error we keep
        // _installed set -- the dtor (or a retried close) can try again, and a
        // swap that aborts on this error keeps a usable old backend instead of a
        // half-torn-down one.
        auto mapped = impl_espidf_gen4::mapEspErr(::i2c_driver_delete(_port));
        if (error::isError(mapped)) {
            return bus::CloseOutcome::noMutation(mapped);
        }
        _installed           = false;
        _rebuild_pending     = false;
        _applied_freq        = 0;
        _applied_scl_timeout = 0;
        recordEffectiveFrequency(0);
    }
    if (_port_claimed) {
        detail_espidf_i2c_slave::releasePort(static_cast<int8_t>(_port));
        _port_claimed = false;
    }
    return bus::CloseOutcome::success();
}

bool Bus_espidf::linesIdle() const
{
    if (_config.pin_scl < 0 || _config.pin_sda < 0) return true;
    return ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_scl)) != 0 &&
           ::gpio_get_level(static_cast<::gpio_num_t>(_config.pin_sda)) != 0;
}

result_t<void> Bus_espidf::confirmBusIdle()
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

result_t<void> Bus_espidf::recoverBusAfterWireFault()
{
    if (!_installed) {
        if (!_rebuild_pending) return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        const auto config = _config;
        auto rebuilt      = initBackend(config, static_cast<int8_t>(_port), true);
        if (!rebuilt.has_value()) {
            _rebuild_pending = true;
            return rebuilt;
        }
        return confirmBusIdle();
    }
    // Wait briefly for an in-flight STOP or transient stretch before tearing
    // down and rebuilding the driver.
    if (confirmBusIdle().has_value()) return {};
    (void)::i2c_reset_tx_fifo(_port);
    (void)::i2c_reset_rx_fifo(_port);
    if (linesIdle()) return {};
    const auto config     = _config;
    const auto controller = static_cast<int8_t>(_port);
    auto closed           = teardownBackend();
    if (closed.disposition != bus::CloseDisposition::Success) {
        LHAL_LOGE("i2c", "gen4 recovery teardown failed: %s", error::toString(closed.error_code));
        return lhal::v2::make_unexpected(closed.error_code);
    }
    auto rebuilt = initBackend(config, controller, true);
    if (!rebuilt.has_value()) {
        _rebuild_pending = true;
        return lhal::v2::make_unexpected(rebuilt.error());
    }
    auto idle = confirmBusIdle();
    if (!idle.has_value()) {
        LHAL_LOGE("i2c", "gen4 recovery idle check failed: %s", error::toString(idle.error()));
    }
    return idle;
}

// This backend does not rely on the legacy driver's own timeout handling to
// leave the bus idle: every wire fault, a timeout included, is followed by
// recoverBusAfterWireFault(), both from the transfer path and from here.
result_t<void> Bus_espidf::recoverAccessBackend(const bus::OperationRuntime&)
{
    return recoverBusAfterWireFault();
}

bool Bus_espidf::splitPrefixSupportedBackend(void) const
{
    // The legacy convenience APIs (i2c_master_write_to_device & co.) take a
    // single buffer, so let the base merge the prefix into one contiguous tx.
    return false;
}

result_t<void> Bus_espidf::transferContiguousBackend(bus::OperationContext<i2c::MasterAccessConfig>& context,
                                                     const i2c::TransferDesc& desc, data::ConstDataSpan prefix,
                                                     data::ConstDataSpan tx, data::DataSpan rx)
{
    context.runtime.ending = bus::EndState::NotRun;
    const auto& cfg        = context.config;
    if (!_installed) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (cfg.freq == 0 || cfg.address > (cfg.address_is_10bit ? 0x03FFu : 0x007Fu) || prefix.size != 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (cfg.address_is_10bit) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const auto limits = impl_espidf_gen4::stallLimits();
    auto requested    = desc.isIndependentProbe() ? std::nullopt : cfg.stall_limit;
    if (!requested) {
        requested = stall_detail::defaultRequest(limits);
    }
    const auto setting = stall_detail::directSetting(limits, requested);
    if (!setting.has_value()) {
        return lhal::v2::make_unexpected(setting.error());
    }
    bool clamped        = false;
    const uint32_t freq = clampMasterClockHz(cfg.freq, &clamped);
    if (freq != _applied_freq) {
        if (clamped) {
            LHAL_LOGW("i2c", "I2C master clock %u Hz exceeds the peripheral ceiling; clamped to %u Hz",
                      static_cast<unsigned>(cfg.freq), static_cast<unsigned>(freq));
        }
        ::i2c_config_t conf{};
        conf.mode             = I2C_MODE_MASTER;
        conf.sda_io_num       = static_cast<int>(_config.pin_sda);
        conf.scl_io_num       = static_cast<int>(_config.pin_scl);
        conf.sda_pullup_en    = true;
        conf.scl_pullup_en    = true;
        conf.master.clk_speed = freq;
        auto mapped           = impl_espidf_gen4::mapEspErr(::i2c_param_config(_port, &conf));
        if (error::isError(mapped)) {
            return lhal::v2::make_unexpected(mapped);
        }
        _applied_freq        = freq;
        _applied_scl_timeout = 0;
        recordEffectiveFrequency(_applied_freq);
    }
    if (_applied_scl_timeout != setting->register_value) {
        auto mapped = impl_espidf_gen4::mapEspErr(::i2c_set_timeout(_port, static_cast<int>(setting->register_value)));
        if (error::isError(mapped)) {
            return lhal::v2::make_unexpected(mapped);
        }
        _applied_scl_timeout = setting->register_value;
    }
    const auto remaining = bus::remainingWait(context.runtime, service::sharedNowUs());
    if (!remaining.forever() && remaining.microseconds() == 0) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto runWire = [&](auto&& call) -> result_t<void> {
        // The driver still limits SCL stalls and detects loss of command
        // interrupts. Its caller's start budget must not end queued I/O.
        context.runtime.ending = bus::EndState::Unknown;
        auto mapped            = impl_espidf_gen4::mapEspErr(call(portMAX_DELAY));
        if (error::isError(mapped)) {
            auto recovered = recoverBusAfterWireFault();
            if (!recovered.has_value()) {
                context.runtime.ending       = bus::EndState::Stuck;
                context.runtime.ending_error = recovered.error();
                context.runtime.stage        = bus::TransferStage::Recover;
            } else {
                context.runtime.ending = bus::EndState::Released;
            }
            return lhal::v2::make_unexpected(mapped);
        }
        context.runtime.ending = bus::EndState::Released;
        return {};
    };
    const bool have_tx = tx.size > 0;
    const bool have_rx = rx.size > 0;
    if (!have_tx && !have_rx) {
        auto cmd = ::i2c_cmd_link_create();
        if (cmd == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
        auto build_err = ::i2c_master_start(cmd);
        if (build_err == ESP_OK) {
            build_err = ::i2c_master_write_byte(cmd, static_cast<uint8_t>((cfg.address << 1) | I2C_MASTER_WRITE), true);
        }
        if (build_err == ESP_OK) {
            build_err = ::i2c_master_stop(cmd);
        }
        if (build_err != ESP_OK) {
            ::i2c_cmd_link_delete(cmd);
            return lhal::v2::make_unexpected(impl_espidf_gen4::mapEspErr(build_err));
        }
        auto result = runWire([&](auto ticks) { return ::i2c_master_cmd_begin(_port, cmd, ticks); });
        ::i2c_cmd_link_delete(cmd);
        return result;
    }
    if (!have_rx) {
        return runWire([&](auto ticks) {
            return ::i2c_master_write_to_device(_port, static_cast<uint8_t>(cfg.address), tx.data, tx.size, ticks);
        });
    }
    if (have_tx && cfg.use_restart) {
        return runWire([&](auto ticks) {
            return ::i2c_master_write_read_device(_port, static_cast<uint8_t>(cfg.address), tx.data, tx.size, rx.data,
                                                  rx.size, ticks);
        });
    }
    if (have_tx) {
        auto written = runWire([&](auto ticks) {
            return ::i2c_master_write_to_device(_port, static_cast<uint8_t>(cfg.address), tx.data, tx.size, ticks);
        });
        if (!written.has_value()) {
            return written;
        }
    }
    return runWire([&](auto ticks) {
        return ::i2c_master_read_from_device(_port, static_cast<uint8_t>(cfg.address), rx.data, rx.size, ticks);
    });
}

}  // namespace lhal::v2::i2c

#endif

#endif
