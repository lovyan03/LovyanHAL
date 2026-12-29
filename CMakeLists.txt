cmake_minimum_required(VERSION 3.16.0)

# ESP-IDF component manifest (standalone non-IDF host CMake is not supported).
if(COMMAND idf_component_register)
    if("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_GREATER_EQUAL "5.3")
        set(lhal_gpio_req esp_driver_gpio)
        set(lhal_spi_req esp_driver_spi)
        set(lhal_uart_req esp_driver_uart)
        set(lhal_i2s_req esp_driver_i2s)
        set(lhal_i2c_req esp_driver_i2c driver)
    else()
        set(lhal_gpio_req driver)
        set(lhal_i2c_req driver)
        set(lhal_spi_req driver)
        set(lhal_uart_req driver)
        set(lhal_i2s_req driver)
    endif()

    idf_build_get_property(lhal_component_targets __COMPONENT_TARGETS)
    if("___idf_espressif__arduino-esp32" IN_LIST lhal_component_targets)
        set(lhal_arduino_req espressif__arduino-esp32)
    elseif("___idf_arduino-esp32" IN_LIST lhal_component_targets)
        set(lhal_arduino_req arduino-esp32)
    elseif("___idf_arduino" IN_LIST lhal_component_targets)
        set(lhal_arduino_req arduino)
    else()
        set(lhal_arduino_req "")
    endif()

    if("___idf_espressif__esp_tinyusb" IN_LIST lhal_component_targets)
        set(lhal_tinyusb_req espressif__esp_tinyusb)
    elseif("___idf_esp_tinyusb" IN_LIST lhal_component_targets)
        set(lhal_tinyusb_req esp_tinyusb)
    else()
        set(lhal_tinyusb_req "")
    endif()

    if("___idf_esp_driver_usb_serial_jtag" IN_LIST lhal_component_targets)
        set(lhal_usb_jtag_req esp_driver_usb_serial_jtag)
    else()
        set(lhal_usb_jtag_req "")
    endif()

    if("___idf_esp_driver_ledc" IN_LIST lhal_component_targets)
        set(lhal_ledc_req esp_driver_ledc)
    else()
        set(lhal_ledc_req "")
    endif()

    set(lhal_display_req "")
    # Exposing esp_lcd also changes the default SPI display implementation.
    idf_build_get_property(lhal_idf_target IDF_TARGET)
    if(lhal_idf_target STREQUAL "esp32p4")
        foreach(dep esp_lcd esp_driver_ppa esp_mm esp_hw_support)
            if("___idf_${dep}" IN_LIST lhal_component_targets)
                list(APPEND lhal_display_req ${dep})
            endif()
        endforeach()
    endif()

    idf_component_register(
        SRCS
            "src/lovyan_hal/v2/core.cpp"
            "src/lovyan_hal/v2/peripherals.cpp"
            "src/lovyan_hal/v2/bytecode.cpp"
            "src/lovyan_hal/v2/remote.cpp"
        INCLUDE_DIRS "src"
        PRIV_INCLUDE_DIRS "impl"
        REQUIRES esp_timer ${lhal_gpio_req} ${lhal_i2c_req} ${lhal_spi_req} ${lhal_uart_req} ${lhal_i2s_req} ${lhal_arduino_req} ${lhal_tinyusb_req} ${lhal_usb_jtag_req} ${lhal_ledc_req} ${lhal_display_req}
    )
    target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
elseif(TARGET pico_stdlib)
    if(DEFINED PICO_PLATFORM AND PICO_PLATFORM STREQUAL "host")
        message(FATAL_ERROR "LovyanHAL does not support Pico SDK host platform (PICO_PLATFORM=host)")
    endif()
    add_library(lovyan_hal STATIC
        "src/lovyan_hal/v2/core.cpp"
        "src/lovyan_hal/v2/peripherals.cpp"
        "src/lovyan_hal/v2/bytecode.cpp"
        "src/lovyan_hal/v2/remote.cpp"
    )
    target_include_directories(lovyan_hal
        PUBLIC "${CMAKE_CURRENT_LIST_DIR}/src"
        PRIVATE "${CMAKE_CURRENT_LIST_DIR}/impl"
    )
    target_compile_features(lovyan_hal PUBLIC cxx_std_17)
    target_link_libraries(lovyan_hal PUBLIC
        pico_stdlib
        pico_sync
        hardware_clocks
        hardware_dma
        hardware_gpio
        hardware_pwm
        hardware_spi
        hardware_sync
    )
elseif((DEFINED PICO_SDK_PATH OR DEFINED ENV{PICO_SDK_PATH}) AND NOT DEFINED ENV{IDF_PATH})
    message(FATAL_ERROR "LovyanHAL: call pico_sdk_init() before add_subdirectory(LovyanHAL)")
else()
    include($ENV{IDF_PATH}/tools/cmake/project.cmake)
    project(LovyanHAL)
endif()
