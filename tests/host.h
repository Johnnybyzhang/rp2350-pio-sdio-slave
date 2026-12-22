#pragma once

#include "sd_internal.h"

// Samples after the command pack CMD in bit 0 and DAT0..3 in bits 1..4.
void exchange(const uint8_t cmd[6], uint8_t *samples, unsigned count);

typedef struct {
    unsigned index, max_gap, blocks, width, sector;
    const char *error;
} result_t;

bool host_init(result_t *result);
bool host_functions(result_t *result);
bool host_reads(result_t *result, unsigned width);
