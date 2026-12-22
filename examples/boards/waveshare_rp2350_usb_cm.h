// Waveshare RP2350-USB-CM, SKU 34953. This header is also read by CMake and asm.
#pragma once

pico_board_cmake_set(PICO_PLATFORM, rp2350)
#define WAVESHARE_RP2350_USB_CM 1
#define PICO_RP2350A 1
pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)
#ifndef PICO_RP2350_A2_SUPPORTED
#define PICO_RP2350_A2_SUPPORTED 1
#endif

// W25Q16JV, 12 MHz crystal.
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1
#define PICO_FLASH_SPI_CLKDIV 4
pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif
