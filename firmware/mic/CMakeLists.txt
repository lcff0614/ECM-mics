cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD ecm_mic CACHE STRING "Board type")
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/../common/boards)

include(pico_sdk_import.cmake)

project(ecm_mic C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ecm_mic
    src/main.c
    src/audio_io.c
    src/codec.c
    src/settings.c
    src/usb_audio.c
    src/usb_descriptors.c
    src/usb_log.c
    src/crash.c
    src/quirk_os_guessing.c
    src/dsp.c
    src/webcfg.c
)

target_include_directories(ecm_mic PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)

pico_generate_pio_header(ecm_mic ${CMAKE_CURRENT_LIST_DIR}/../common/i2s.pio)

target_link_libraries(ecm_mic
    pico_stdlib
    pico_multicore
    pico_unique_id
    hardware_pio
    hardware_i2c
    hardware_flash
    hardware_clocks
    hardware_watchdog
    hardware_irq
    hardware_vreg
    tinyusb_device
)

target_compile_options(ecm_mic PRIVATE -Wall -Wextra -Wno-unused-parameter)

pico_set_program_name(ecm_mic "ECM Desktop Mic")
pico_set_program_version(ecm_mic "2.2")

pico_enable_stdio_usb(ecm_mic 0)
pico_enable_stdio_uart(ecm_mic 0)

pico_add_extra_outputs(ecm_mic)
