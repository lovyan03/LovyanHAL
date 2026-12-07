// SPDX-License-Identifier: MIT
// Compile-only fixture: each kind can select an exact participating provider.
// The choices deliberately bypass earlier offers where the host matrix has one.
#define LHAL_CONFIG_REMOTE_VARIANT        1
#define LHAL_CONFIG_VARIANT_RUNTIME       LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#define LHAL_CONFIG_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#define LHAL_CONFIG_VARIANT_RUNTIME_TASK  LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#define LHAL_CONFIG_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#define LHAL_CONFIG_VARIANT_GPIO          LHAL_V2_VARIANT_ID_FRAMEWORK_STUB
#define LHAL_CONFIG_VARIANT_I2C           LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#define LHAL_CONFIG_VARIANT_SPI           LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#define LHAL_CONFIG_VARIANT_I2S           LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#define LHAL_CONFIG_VARIANT_PDM           LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#define LHAL_CONFIG_VARIANT_UART          LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE
#include <LovyanHAL.hpp>

#include <type_traits>

static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_MUTEX == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_TASK == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_RUNTIME_EVENT == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_GPIO == LHAL_V2_VARIANT_ID_FRAMEWORK_STUB);
static_assert(LHAL_V2_SELECTED_VARIANT_I2C == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE);
static_assert(LHAL_V2_SELECTED_VARIANT_SPI == LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE);
static_assert(LHAL_V2_SELECTED_VARIANT_I2S == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE);
static_assert(LHAL_V2_SELECTED_VARIANT_PDM == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE);
static_assert(LHAL_V2_SELECTED_VARIANT_UART == LHAL_V2_VARIANT_ID_FRAMEWORK_REMOTE);

static_assert(
    std::is_same<::lhal::v2::runtime::Mutex, ::lhal::variants::frameworks::stub::hal::v2::runtime::Mutex>::value);
static_assert(
    std::is_same<::lhal::v2::runtime::Task, ::lhal::variants::frameworks::stub::hal::v2::runtime::Task>::value);
static_assert(
    std::is_same<::lhal::v2::runtime::Event, ::lhal::variants::frameworks::stub::hal::v2::runtime::Event>::value);
static_assert(std::is_same<::lhal::v2::gpio::Port, ::lhal::v2::gpio::Port_stub>::value);
static_assert(std::is_same<::lhal::v2::gpio::GPIO, ::lhal::v2::gpio::GPIO_stub>::value);
static_assert(std::is_same<::lhal::v2::i2c::BusConfig, ::lhal::v2::i2c::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::spi::BusConfig, ::lhal::v2::spi::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::i2s::BusConfig, ::lhal::v2::i2s::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::pdm::BusConfig, ::lhal::v2::pdm::IBusConfig>::value);
static_assert(std::is_same<::lhal::v2::uart::BusConfig, ::lhal::v2::uart::IBusConfig>::value);
