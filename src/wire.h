#pragma once
#include "sd_internal.h"

static inline uint32_t response_control(unsigned index, const reply_t *r) {
    // Preload one start bit, launch it on the last turnaround edge.
    unsigned delay = (index == 2 || index == 41) ? 3 : 0;
    return (delay << 27) | (r->len * 8u - 2u);
}

static inline uint32_t response_word(const reply_t *r, unsigned i) {
    unsigned left = r->len - i;
    uint32_t w = (uint32_t)r->bytes[i] << 24;
    if (left >= 2) w |= (uint32_t)r->bytes[i + 1] << 16;
    if (left >= 4) w |= (uint32_t)r->bytes[i + 2] << 8 | r->bytes[i + 3];
    return w;
}

// sniff_write compares 18 bits against the 17-bit CRC/end trailer.
// The extra high bit forces rejection when CMD25 passes the last sector.
static inline uint32_t sniff_control(uint16_t crc, bool invalid_sector) {
    uint32_t key = ((uint32_t)invalid_sector << 17) | ((uint32_t)crc << 1) | 1u;
    // MSB first: reject (0 101 1 0), accept (0 010 1 0), two spare bits.
    return (key << 14) | (0x16u << 8) | (0x0au << 2);
}
