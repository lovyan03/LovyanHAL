// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_SDA_RELEASE_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_SDA_RELEASE_INL

#if defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)

#include "lhal/v2/hal/runtime/runtime.hpp"
#include "lhal/v2/hal/types.hpp"

#include <driver/gpio.h>

#if __has_include(<soc/soc_caps.h>) && __has_include(<soc/gpio_reg.h>) && __has_include(<soc/gpio_struct.h>) && \
    __has_include(<soc/gpio_periph.h>) && __has_include(<soc/io_mux_reg.h>)
#include "lhal/v2/variants/platforms/espressif/esp32/hal/gpio/pin_backup.hpp"
#define LHAL_ESPIDF_I2C_HAS_PIN_BACKUP 1
#else
// Host fake builds do not provide all ESP-IDF soc register headers; fall back
// to running without PinBackup on those builds.
#define LHAL_ESPIDF_I2C_HAS_PIN_BACKUP 0
#endif

namespace lhal::v2::variants::frameworks::espidf::hal::i2c::detail {

/// True when `pin` refers to an MCU (slot 0) output-capable GPIO within both
/// chip bounds and the 64-bit `gpio_config_t::pin_bit_mask` width.
inline bool isValidOutputMcuPin(::lhal::v2::types::gpio_number_t pin)
{
    if (pin < 0 || ::lhal::v2::types::extractSlot(pin) != 0) {
        return false;
    }
    const int raw = static_cast<int>(::lhal::v2::types::extractLocalPin(pin));
#if defined(SOC_GPIO_PIN_COUNT)
    if (raw >= SOC_GPIO_PIN_COUNT) {
        return false;
    }
#endif
    if (raw >= 64) {
        return false;
    }
#if defined(GPIO_IS_VALID_OUTPUT_GPIO)
    if (!GPIO_IS_VALID_OUTPUT_GPIO(static_cast<::gpio_num_t>(raw))) {
        return false;
    }
#endif
    return true;
}

/// Clock a target that was cut off in the middle of a read until it lets go of SDA, then end its
/// transaction. Call it while no controller owns the pins.
///
/// The clocks of i2c_master_bus_reset() are not enough. They are lost while something still holds
/// SCL low, and on an ESP32-S3 an AXP2101 sometimes kept SDA low even after a run with SCL free.
/// Clocked here, it let go within eight clocks every time.
inline void releaseSdaByClock(::gpio_num_t scl, ::gpio_num_t sda)
{
    const int s = static_cast<int>(scl);
    const int d = static_cast<int>(sda);
    if (s < 0 || d < 0 || s >= 64 || d >= 64) return;
#if defined(SOC_GPIO_PIN_COUNT)
    if (s >= SOC_GPIO_PIN_COUNT || d >= SOC_GPIO_PIN_COUNT) return;
#endif
    // An LP port leaves the digital input of its pins off, which would read as low.
    // gpio_input_enable() is not public before ESP-IDF 5.4.
    (void)::gpio_set_direction(scl, GPIO_MODE_INPUT);
    (void)::gpio_set_direction(sda, GPIO_MODE_INPUT);
    // Enable internal pull-ups before sampling so floating lines do not trigger false recovery clocks.
    (void)::gpio_set_pull_mode(scl, GPIO_PULLUP_ONLY);
    (void)::gpio_set_pull_mode(sda, GPIO_PULLUP_ONLY);
    ::lhal::v2::runtime::delayUs(5);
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
    ::lhal::v2::runtime::delayUs(kHalfPeriodUs);
    for (int i = 0; i < kMaxClocks && ::gpio_get_level(sda) == 0; ++i) {
        (void)::gpio_set_level(scl, 0);
        ::lhal::v2::runtime::delayUs(kHalfPeriodUs);
        (void)::gpio_set_level(scl, 1);
        ::lhal::v2::runtime::delayUs(kHalfPeriodUs);
        if (::gpio_get_level(scl) == 0) return;  // Somebody holds it low now: no clock, no STOP.
    }
    if (::gpio_get_level(sda) == 0 || ::gpio_get_level(scl) == 0) return;
    // The high bit may be data. START and STOP with SCL kept high end the read in any case.
    (void)::gpio_set_level(sda, 0);
    ::lhal::v2::runtime::delayUs(kHalfPeriodUs);
    (void)::gpio_set_level(sda, 1);
    ::lhal::v2::runtime::delayUs(kHalfPeriodUs);
}

/// Saves SCL/SDA routing state (not the GPIO output latch) before releaseSdaByClock() and restores it on scope exit
/// unless dismiss() is called after the peripheral driver successfully takes the pins.
class ScopedSdaReleaseGuard {
public:
    ScopedSdaReleaseGuard()                                        = default;
    ScopedSdaReleaseGuard(const ScopedSdaReleaseGuard&)            = delete;
    ScopedSdaReleaseGuard& operator=(const ScopedSdaReleaseGuard&) = delete;
    ScopedSdaReleaseGuard(ScopedSdaReleaseGuard&&)                 = delete;
    ScopedSdaReleaseGuard& operator=(ScopedSdaReleaseGuard&&)      = delete;

    void release(::lhal::v2::types::gpio_number_t scl, ::lhal::v2::types::gpio_number_t sda)
    {
        if (!isValidOutputMcuPin(scl) || !isValidOutputMcuPin(sda)) {
            return;
        }
#if LHAL_ESPIDF_I2C_HAS_PIN_BACKUP
        _scl_backup = ::lhal::v2::gpio::ScopedPinBackup{scl};
        _sda_backup = ::lhal::v2::gpio::ScopedPinBackup{sda};
#endif
        releaseSdaByClock(static_cast<::gpio_num_t>(scl), static_cast<::gpio_num_t>(sda));
    }

    void dismiss()
    {
#if LHAL_ESPIDF_I2C_HAS_PIN_BACKUP
        _scl_backup.dismiss();
        _sda_backup.dismiss();
#endif
    }

private:
#if LHAL_ESPIDF_I2C_HAS_PIN_BACKUP
    ::lhal::v2::gpio::ScopedPinBackup _scl_backup{};
    ::lhal::v2::gpio::ScopedPinBackup _sda_backup{};
#endif
};

}  // namespace lhal::v2::variants::frameworks::espidf::hal::i2c::detail

#endif  // defined(ESP_PLATFORM) && __has_include(<driver/gpio.h>)

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_BACKEND_MASTER_SDA_RELEASE_INL
