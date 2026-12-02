cmake_minimum_required(VERSION 3.13)

if (NOT DEFINED PICO_SDK_PATH)
    if (DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
    else()
        message(FATAL_ERROR "Set PICO_SDK_PATH or pass -DPICO_SDK_PATH=<pico-sdk>")
    endif()
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(pio_i2c_testbench C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# pico-examples' per-directory CMakeLists assume these come from its root
# CMakeLists. Define them here so the example builds unmodified.
function(example_auto_set_url TARGET)
endfunction()
if (NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico2)
endif()

# The unmodified pico-examples target.
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../pico-examples/pio/i2c i2c)
