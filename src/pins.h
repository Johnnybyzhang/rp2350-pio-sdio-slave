#pragma once

#include "sd_internal.h"

static inline bool sd_resolve_pins(sd_device_pins *p, bool io, unsigned count) {
    if (!p->clk && !p->cmd && !p->dat0 && !p->dat1 && !p->dat3)
        *p = (sd_device_pins)SD_DEVICE_DEFAULT_PINS;

#if SD_ONE_BIT
    if (!io) p->dat1 = SD_PIN_UNUSED;
    const int signals[] = {p->clk, p->cmd, p->dat0, p->dat1, p->dat3};
#else
    if (io || (unsigned)p->dat0 >= count) return false;
    p->dat1 = p->dat0 + 1;
    p->dat3 = p->dat0 + 3;
    const int signals[] = {p->clk, p->cmd, p->dat0, p->dat1, p->dat0 + 2, p->dat3};
#endif
    uint64_t used = 0;
    for (unsigned i = 0; i < sizeof signals / sizeof signals[0]; ++i) {
        int pin = signals[i];
        if (i >= 3 && pin == SD_PIN_UNUSED) continue;
        if ((unsigned)pin >= count || (used & (UINT64_C(1) << pin))) return false;
        used |= UINT64_C(1) << pin;
    }
    return true;
}

// Each PIO sees GP0..31 or GP16..47. Preserve its current base when either fits.
static inline int sd_pio_base(int clk, int first, int last, int current) {
    bool low = clk < 16 || first < 16;
    bool high = clk >= 32 || last >= 32;
    if (low && high) return -1;
    return low ? 0 : high ? 16 : current;
}

// Replace only the index of WAIT GPIO. WAIT PIN, polarity, delay and side-set
// all survive, including the final WAIT PIN 0 that checks DAT0 after a write.
static inline void sd_patch_clock(uint16_t *dst, const uint16_t *src, unsigned len, unsigned clk) {
    for (unsigned i = 0; i < len; ++i) {
        uint16_t op = src[i];
        if ((op & 0xe060u) == 0x2000u) op = (op & ~31u) | (clk & 31u);
        dst[i] = op;
    }
}
