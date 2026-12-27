/*
 * Board definition for the ECM desktop mic main board (PCB1, RP2354A).
 * SPDX-License-Identifier: BSD-3-Clause
 */
// NOTE: THIS HEADER IS ALSO INCLUDED BY ASSEMBLER SO
//       SHOULD ONLY CONSIST OF PREPROCESSOR DIRECTIVES

#ifndef _BOARDS_ECM_MIC_H
#define _BOARDS_ECM_MIC_H

pico_board_cmake_set(PICO_PLATFORM, rp2350)

#define ECM_MIC_BOARD

// RP2354A = RP2350A die + 2 MB in-package flash on the QSPI bus
#define PICO_RP2350A 1

// 12 MHz crystal (Y1)
#ifndef XOSC_HZ
#define XOSC_HZ 12000000u
#endif
#ifndef PICO_XOSC_STARTUP_DELAY_MULTIPLIER
#define PICO_XOSC_STARTUP_DELAY_MULTIPLIER 64
#endif

// No UART console on this board (USB CDC is used instead)
#define PICO_DEFAULT_UART_NONE 1

// --- I2C (TLV320ADC5120 + TPA6130A2) ---
#define PICO_DEFAULT_I2C 0
#define PICO_DEFAULT_I2C_SDA_PIN 0
#define PICO_DEFAULT_I2C_SCL_PIN 1

// --- FLASH ---
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1
#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif

pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)
#ifndef PICO_RP2350_A2_SUPPORTED
#define PICO_RP2350_A2_SUPPORTED 1
#endif

#endif
