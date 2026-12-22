#include "sd_device.h"
#include "volume.h"
#include "hardware/clocks.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include <string.h>

static uint8_t disk[HELLO_SECTORS][512];

static bool read_sector(void *ctx, uint32_t lba, uint8_t data[512]) {
    (void)ctx;
    memcpy(data, disk[lba], 512);
    return true;
}

static bool write_sector(void *ctx, uint32_t lba, const uint8_t data[512]) {
    (void)ctx;
    memcpy(disk[lba], data, 512);
    return true;
}

static bool erase(void *ctx, uint32_t first, uint32_t last) {
    (void)ctx;
    memset(&disk[first], 0, (last - first + 1) * 512);
    return true;
}

int main(void) {
#if SD_EXPERIMENTAL_WIDE
    const unsigned clock_khz = 180000;
#else
    const unsigned clock_khz = 150000;
#endif
    if (!set_sys_clock_khz(clock_khz, false)) panic("System clock");

    for (uint32_t i = 0; i < HELLO_SECTORS; ++i) hello_sector(i, disk[i]);
    const sd_device_config config = {
        .pins = SD_DEVICE_DEFAULT_PINS,
        .sectors = HELLO_SECTORS,
        .read = read_sector,
        .write = write_sector,
        .erase = erase,
        .serial = 1,
    };
    if (!sd_device_init(&config)) panic("SD configuration");
    multicore_launch_core1(sd_device_run);
    for (;;) tight_loop_contents();
}
