cmake_minimum_required(VERSION 3.16.0)

if(DEFINED PICO_SDK_PATH)
    include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
elseif(DEFINED ENV{PICO_SDK_PATH})
    include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
else()
    message(FATAL_ERROR "Set PICO_SDK_PATH via -DPICO_SDK_PATH=... or environment variable")
endif()

project(lovyanhal_pico_sdk_build C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

pico_sdk_init()

get_filename_component(LOVYANHAL_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
add_subdirectory("${LOVYANHAL_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/lovyan_hal")

add_executable(lovyanhal_build_test
    "${LOVYANHAL_ROOT}/examples/v2/Test/build_test/BuildTest.cpp"
)

target_compile_options(lovyan_hal PRIVATE -Wall -Wextra)
target_compile_options(lovyanhal_build_test PRIVATE -Wall -Wextra)

target_link_libraries(lovyanhal_build_test PRIVATE
    lovyan_hal
    pico_stdlib
)
