#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Use physical GPIO numbers. Only DAT1 and DAT3 can be omitted.
#define SD_PIN_UNUSED (-1)
typedef struct {
    int clk, cmd, dat0;
    int dat1; // SDIO interrupt, ignored for one-bit memory
    int dat3; // Card-detect pull-up
} sd_device_pins;

// CLK, CMD, DAT0, DAT1, DAT3. Four-bit mode derives DAT1..3 from DAT0.
#if defined(SD_EXPERIMENTAL_WIDE) && SD_EXPERIMENTAL_WIDE
#define SD_DEVICE_DEFAULT_PINS {1, 0, 2, 3, 5}
#else
#define SD_DEVICE_DEFAULT_PINS {1, 4, 2, 3, 5}
#endif

// Enable memory, SDIO or both. The configuration is copied at initialization.
// Keep the context and register array alive until reset.
typedef struct {
    void *context;

    // Memory capacity in 512-byte sectors. Zero disables memory.
    // SDSC supports k * 2^(m+2) sectors for k = 1..4096 and m = 0..7.
    // SDHC/SDXC require more than 4194304 sectors in multiples of 1024.
    uint32_t sectors;

    // Callbacks run synchronously on the bus core. Keep them short and RAM-safe.
    // Return true on success. The data buffer is valid only during the call.
    // A write token acknowledges the wire CRC before the callback commits data.
    bool (*read)(void *context, uint32_t lba, uint8_t data[512]);
    bool (*write)(void *context, uint32_t lba, const uint8_t data[512]); // NULL for read-only
    bool (*erase)(void *context, uint32_t first, uint32_t last); // Inclusive, requires write

    // SDIO function 1. Supply 1..131072 bytes or leave both fields zero.
    // Use atomic byte accesses when sharing registers between cores.
    // Fixed-address transfers repeatedly access the same byte.
    uint8_t *registers;
    uint32_t register_bytes;
    uint16_t vendor_id, device_id;
    uint32_t serial; // Memory card serial number

    // All zero selects SD_DEVICE_DEFAULT_PINS. In a custom map, 0 means GP0.
    sd_device_pins pins;

    // Advisory CSD TMP_WRITE_PROTECT. Write callbacks remain enabled.
    bool temporary_write_protect;
    // Called on the bus core after the memory block's end bit has been sent.
    void (*read_complete)(void *context, uint32_t lba);
    // Use 2 mA instead of 4 mA on one-bit DAT0. Wide mode always uses 2 mA.
    bool dat0_drive_2ma;
} sd_device_config;

typedef struct {
    uint32_t commands, last_cmd, bad_crc, sent, stops, heartbeat;
    uint32_t writes, rejected, sniffed, crc16, errors;
    // Last command CRC failure, in wire order. The trailer and expected
    // byte both include the end bit. Only meaningful when bad_crc != 0.
    uint32_t bad_cmd_arg;
    uint8_t bad_cmd_header, bad_cmd_trailer, expected_trailer, preceding_cmd;
    // Valid CMD0 frames. Watch the delta after enumeration to spot a
    // reader restarting the bus while the application still sees good I/O.
    uint32_t resets;
} sd_device_stats;

// One instance per chip. Returns false for invalid settings or a clock mismatch.
bool sd_device_init(const sd_device_config *config);

// Start on a dedicated core after initialization. Never returns.
void sd_device_run(void);

// Request or release the active-low DAT1 interrupt, gated by host enables.
void sd_device_set_irq(bool asserted);

// Read independent counters from the application core.
sd_device_stats sd_device_status(void);

#ifdef __cplusplus
}
#endif
