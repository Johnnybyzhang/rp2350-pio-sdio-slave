#pragma once
#include <stdint.h>
enum { HELLO_SECTORS = 256 };
void hello_sector(uint32_t lba, uint8_t data[512]);
