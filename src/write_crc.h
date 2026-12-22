#pragma once
#include <stdint.h>

// Advance four interleaved CRC16s by eight SD clocks at a time. Each
// nibble is one bit per lane. A byte contributes independently by XOR.
extern uint64_t sd_crc4_table[4][256];
extern uint16_t sd_crc1_table[256];

static inline void write_crc_init(void) {
    for (unsigned byte = 0; byte < 256; ++byte) {
        for (unsigned k = 0; k < 4; ++k) {
            uint64_t v = (uint64_t)byte << (32 + 8 * k);
            for (int i = 0; i < 8; ++i) {
                uint64_t top = v >> 60;
                v = (v << 4) ^ (top << 48) ^ (top << 20) ^ top;
            }
            sd_crc4_table[k][byte] = v;
        }
    }
}

static inline uint64_t crc4_word(uint64_t crc, uint32_t v) {
    v ^= crc >> 32;
    return (crc << 32) ^ sd_crc4_table[0][v & 255] ^ sd_crc4_table[1][(v >> 8) & 255] ^
           sd_crc4_table[2][(v >> 16) & 255] ^ sd_crc4_table[3][v >> 24];
}

static inline uint16_t crc1_word(uint16_t crc, uint32_t v) {
    for (int shift = 24; shift >= 0; shift -= 8)
        crc = (crc << 8) ^ sd_crc1_table[((crc >> 8) ^ (v >> shift)) & 255];
    return crc;
}
