#include "sd_device.h"
#include "hardware/clocks.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

// Function 1 is RAM. Write a nonzero byte at offset 1 to request an interrupt.
static uint8_t registers[4096];

int main(void) {
    if (!set_sys_clock_khz(150000, false)) panic("System clock");
    const sd_device_config config = {
        .pins = SD_DEVICE_DEFAULT_PINS,
        .registers = registers,
        .register_bytes = sizeof registers,
        .vendor_id = 0xffff, // Example IDs
        .device_id = 1,
    };
    if (!sd_device_init(&config)) panic("SDIO configuration");
    multicore_launch_core1(sd_device_run);

    for (;;) {
        uint8_t request = __atomic_load_n(&registers[1], __ATOMIC_ACQUIRE);
        sd_device_set_irq(request != 0);
        sleep_ms(1);
    }
}
