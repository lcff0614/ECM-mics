cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD ecm_mic CACHE STRING "Board type")
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/../common/boards)

include(pico_sdk_import.cmake)

project(ecm_mic_hwtest C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ecm_mic_hwtest src/main.c)

pico_generate_pio_header(ecm_mic_hwtest ${CMAKE_CURRENT_LIST_DIR}/../common/i2s.pio)

target_link_libraries(ecm_mic_hwtest
    pico_stdlib
    pico_multicore
    pico_unique_id
    hardware_pio
    hardware_i2c
    hardware_adc
    hardware_flash
    hardware_clocks
)

target_compile_options(ecm_mic_hwtest PRIVATE -Wall -Wextra -Wno-unused-parameter)

pico_set_program_name(ecm_mic_hwtest "ECM mic hardware test")
pico_set_program_version(ecm_mic_hwtest "1.4")

pico_enable_stdio_usb(ecm_mic_hwtest 1)
pico_enable_stdio_uart(ecm_mic_hwtest 0)

pico_add_extra_outputs(ecm_mic_hwtest)
