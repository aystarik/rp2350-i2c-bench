cmake_minimum_required(VERSION 3.13)

if (NOT DEFINED PICO_SDK_PATH)
    if (DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
    else()
        message(FATAL_ERROR "Set PICO_SDK_PATH or pass -DPICO_SDK_PATH=<pico-sdk>")
    endif()
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(i2c_bench_fw C CXX ASM)
# Eight DMA bus instances need ~4.3 KB; the default 2 KB stack overflows into .bss.
# Keep the vector table in flash: the emulator's VTOR handling is not complete and
# the RAM-table path faults writing 0xE000ED08 before main's first printf.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
# Feeds the linker script, so it must precede pico_sdk_init(). Set afterwards it is
# silently ignored and the 2 KB default is used; SCRATCH_Y caps it at 8 KB.
set(PICO_STACK_SIZE 8192)
pico_sdk_init()

if (NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico2)
endif()

# pico-examples' i2c_bus_scan, retargeted to the bench pin map (GPIO 4/5,
# PIO1). The original example stays untouched in third_party/pico-examples.
add_executable(i2c_bus_scan_bench
    i2c_bus_scan.c
    pio_i2c.c
)
pico_generate_pio_header(i2c_bus_scan_bench ${CMAKE_CURRENT_LIST_DIR}/../pico-examples/pio/i2c/i2c.pio)
target_include_directories(i2c_bus_scan_bench PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(i2c_bus_scan_bench
    pico_stdlib
    hardware_pio
    hardware_i2c
)
pico_enable_stdio_uart(i2c_bus_scan_bench 1)
pico_enable_stdio_usb(i2c_bus_scan_bench 0)
pico_add_extra_outputs(i2c_bus_scan_bench)

add_executable(cmis_read_bench
    cmis_read.c
    pio_i2c.c
)
pico_generate_pio_header(cmis_read_bench ${CMAKE_CURRENT_LIST_DIR}/../pico-examples/pio/i2c/i2c.pio)
target_include_directories(cmis_read_bench PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(cmis_read_bench
    pico_stdlib
    hardware_pio
    hardware_i2c
)
pico_enable_stdio_uart(cmis_read_bench 1)
pico_enable_stdio_usb(cmis_read_bench 0)
pico_add_extra_outputs(cmis_read_bench)

add_executable(two_core_probe
    two_core_probe.c
)
target_link_libraries(two_core_probe
    pico_stdlib
    pico_multicore
)
pico_enable_stdio_uart(two_core_probe 1)
pico_enable_stdio_usb(two_core_probe 0)
pico_add_extra_outputs(two_core_probe)

add_executable(i2c_cli
    i2c_cli.c
    pio_i2c.c
    bus_sched.c
)
pico_generate_pio_header(i2c_cli ${CMAKE_CURRENT_LIST_DIR}/../pico-examples/pio/i2c/i2c.pio)
target_include_directories(i2c_cli PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(i2c_cli
    pico_stdlib
    pico_multicore
    hardware_pio
    hardware_i2c
)
pico_enable_stdio_uart(i2c_cli 1)
pico_enable_stdio_usb(i2c_cli 0)
pico_add_extra_outputs(i2c_cli)

# pico-examples' i2c/bus_scan, on the bench's hardware I2C0 pins. Used as the
# oracle for the hardware-I2C path: if this cannot see a device the bench model is
# at fault, not the firmware under test.
add_executable(hw_scan hw_scan.c)
target_link_libraries(hw_scan pico_stdlib hardware_i2c)
pico_enable_stdio_uart(hw_scan 1)
pico_enable_stdio_usb(hw_scan 0)
pico_add_extra_outputs(hw_scan)

# DMA-driven parallel PIO I2C: the CPU never touches the data path.
# dma_scan alone needs a larger stack: eight PioI2cDmaBus instances are ~540 bytes
# each. Scoped to this target -- applying it globally changed i2c_cli's memory map
# and broke two OOB tests that had been passing.
add_executable(dma_scan
    dma_scan.cpp
)
# The emulator runs with the FPU disabled, and any FPU instruction faults the core.
# `-mgeneral-regs-only` forbids the compiler from using it at all, including the
# vectorised `vldr`/`vstr` pairs it emits to zero-initialise the bus's buffers --
# those were the remaining 30 VFP instructions and the reason startup died while
# constructing the array.

# Test whether the SVC trap is an assert: build without them.
option(DMA_SCAN_NDEBUG "Build dma_scan with assertions disabled" OFF)
if (DMA_SCAN_NDEBUG)
    target_compile_options(dma_scan PRIVATE -DNDEBUG)
endif()
pico_generate_pio_header(dma_scan ${CMAKE_CURRENT_LIST_DIR}/../pico-examples/pio/i2c/i2c.pio)
target_include_directories(dma_scan PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(dma_scan
    pico_stdlib
    hardware_pio
    hardware_dma
    hardware_irq
    hardware_clocks
)
pico_enable_stdio_uart(dma_scan 1)
pico_enable_stdio_usb(dma_scan 0)
pico_add_extra_outputs(dma_scan)










