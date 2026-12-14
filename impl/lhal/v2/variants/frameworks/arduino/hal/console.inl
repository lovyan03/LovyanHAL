// SPDX-License-Identifier: MIT
#include "lhal/v2/variants/frameworks/arduino/hal/console.hpp"

#include <type_traits>

// Some core headers advertise a monitor port even when its object is removed.
#if ((defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP8266)) &&                                              \
     (defined(NO_GLOBAL_INSTANCES) || defined(NO_GLOBAL_SERIAL))) ||                                          \
    (defined(ARDUINO_ARCH_NRF52) && !defined(NRF52832_XXAA) && !defined(USE_TINYUSB)) ||                      \
    (defined(ARDUINO_ARCH_RP2040) && defined(NO_USB)) || (defined(ARDUINO_ARCH_STM32) && !defined(Serial)) || \
    (defined(ARDUINO_ARCH_SPRESENSE) && !defined(CONFIG_CXD56_UART1) && !defined(CONFIG_CXD56_UART2))
#define LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL 0
#else
#define LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL 1
#endif

namespace lhal::v2::console::detail {

#if LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL
template <class Port>
result_t<void> beginSerial(Port& port)
{
#if defined(ESP_PLATFORM) && defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    if constexpr (!std::is_same_v<Port, HardwareSerial>) {
        // ESP's CDC ports return -1 without an RX queue. This check does
        // not require a connected USB host.
        if (port.available() < 0) port.begin();
        if (port.available() < 0) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
        return {};
    }
#elif defined(ARDUINO_ARCH_RENESAS_UNO) && defined(NO_USB)
    // Revisit this fallback when supporting UNO R4 WiFi, whose default build defines NO_USB.
    // The UART's bool conversion is always true, even before begin().
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#elif defined(ARDUINO_ARCH_SAMD)
    if constexpr (std::is_base_of_v<Uart, Port>) {
        // SAMD's hardware UART does not expose its started state.
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#elif defined(ARDUINO_ARCH_STM32) && defined(VIRTIOCON)
    if constexpr (std::is_same_v<Port, VirtIOSerial>) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
#endif

    // These USB cores provide an idempotent begin. Do not use a connection
    // check to determine whether their Serial object was initialized.
#if defined(ARDUINO_ARCH_RP2040) || (defined(ARDUINO_ARCH_RENESAS_UNO) && !defined(NO_USB)) || \
    (defined(ARDUINO_ARCH_NRF52) && !defined(NRF52832_XXAA) && defined(USE_TINYUSB))
    port.begin(115200);
    return {};
#elif defined(ARDUINO_ARCH_STM32) && defined(USBCON) && defined(USBD_USE_CDC)
    if constexpr (std::is_same_v<Port, std::remove_reference_t<decltype(SerialUSB)> >) {
        port.begin(115200);
        return {};
    }
#elif defined(SERIAL_PORT_USBVIRTUAL) && !defined(ARDUINO_ARCH_NRF52)
    if constexpr (std::is_same_v<Port, std::remove_reference_t<decltype(SERIAL_PORT_USBVIRTUAL)> >) {
        port.begin(115200);
        return {};
    }
#endif

    if (!port) port.begin(115200);
    if (!port) return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    return {};
}
#endif

result_t<void> beginDefault()
{
#if LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL
    return beginSerial(Serial);
#else
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
#endif
}

bool writePrint(const uint8_t* bytes, size_t size, void* context)
{
    return static_cast<Print*>(context)->write(bytes, size) == size;
}

bool writeDefault(const uint8_t* bytes, size_t size, void*)
{
#if LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL
    return writePrint(bytes, size, static_cast<Print*>(&Serial));
#else
    (void)bytes;
    (void)size;
    return false;
#endif
}

}  // namespace lhal::v2::console::detail

#undef LHAL_DETAIL_ARDUINO_CONSOLE_HAS_SERIAL
