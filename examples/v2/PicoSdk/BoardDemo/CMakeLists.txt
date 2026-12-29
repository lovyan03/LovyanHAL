cmake_minimum_required(VERSION 3.16.0)

# The SDK would choose "pico" by itself, which is neither of the boards.
if(NOT PICO_BOARD AND DEFINED ENV{PICO_BOARD})
    set(PICO_BOARD "$ENV{PICO_BOARD}")
endif()
if(NOT PICO_BOARD MATCHES "^(pico2|pimoroni_picosystem)$")
    message(FATAL_ERROR
        "Choose the board: -DPICO_BOARD=pico2 (Waveshare RP2350-Touch-LCD-2) or -DPICO_BOARD=pimoroni_picosystem")
endif()

if(DEFINED PICO_SDK_PATH)
    include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
elseif(DEFINED ENV{PICO_SDK_PATH})
    include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
else()
    message(FATAL_ERROR "Set PICO_SDK_PATH via -DPICO_SDK_PATH=... or environment variable")
endif()

project(lovyanhal_board_demo C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

pico_sdk_init()

get_filename_component(LOVYANHAL_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
add_subdirectory("${LOVYANHAL_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/lovyan_hal")

add_executable(lovyanhal_board_demo main.cpp)
if(PICO_BOARD STREQUAL "pimoroni_picosystem")
    target_compile_definitions(lovyanhal_board_demo PRIVATE LHAL_BOARD_PICOSYSTEM=1)
else()
    target_compile_definitions(lovyanhal_board_demo PRIVATE LHAL_BOARD_RP2350_TOUCH_LCD_2=1)
endif()
target_compile_options(lovyanhal_board_demo PRIVATE -Wall -Wextra)
target_link_libraries(lovyanhal_board_demo PRIVATE lovyan_hal pico_stdlib)
pico_add_extra_outputs(lovyanhal_board_demo)
