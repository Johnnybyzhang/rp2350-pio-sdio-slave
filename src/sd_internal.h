#pragma once

#include "sd_device.h"
#include <stddef.h>
#include <stdint.h>

#ifndef SD_EXPERIMENTAL_WIDE
#define SD_EXPERIMENTAL_WIDE 0
#endif
#define SD_ONE_BIT (!SD_EXPERIMENTAL_WIDE)
#ifndef SD_DIRECT_CLK
#define SD_DIRECT_CLK 0
#endif

// Native SD device. All byte strings are in wire order.
enum {
    // Launch delays are in PIO cycles.
    CARD_MHZ = SD_ONE_BIT ? 150 : 180,
    CMD_DELAY = SD_ONE_BIT ? 0 : 1,
    DAT_DELAY = SD_ONE_BIT ? 0 : 1,
    SD_NEXT_READ_CYCLES = 24 * CARD_MHZ / 25,
    SD_RCA = 1,
    SD_BLOCK = 512,
    SD_PACKET_WORDS = 1 + (512 * 8 + 18 * 4 + 31) / 32,
};
enum sd_state { IDLE, READY, IDENT, STBY, TRAN, DATA, RCV, PRG, DIS, INACTIVE };
// CMD6 encodes unsupported function groups in the result index.
enum content {
    NONE,
    SECTOR,
    IO_DATA,
    WRITE_COUNT,
    SCR,
    STATUS,
    SWITCH,
    CONTENT_COUNT = SWITCH + 64
};

typedef struct {
    enum sd_state state;
    bool app;
    bool multi;
    bool cd_pull;
    uint8_t width;
    unsigned sector, written, erase_first, erase_last;
    bool have_start, have_end, io_transfer, io_increment;
    unsigned length, blocks, io_address, function;
    uint32_t errors;
} card_t;

typedef struct {
    uint8_t bytes[17];
    uint8_t len;
    enum content data;
    bool stop, erase;
} reply_t;

// First word is the PIO loop count (symbols - 1). Followed by start,
// payload, CRC per lane and end, left-aligned for a left-shifting OSR.
typedef struct {
    uint32_t words[SD_PACKET_WORDS];
    unsigned count;
} packet_t;

extern sd_device_config sd_config;
bool sd_configure(const sd_device_config *config);
void sd_prepare(void);
void sd_reset(card_t *card);

uint8_t sd_crc7(const uint8_t *src, size_t len);
uint16_t sd_crc16(const uint8_t *src, size_t len);
void sd_command(card_t *card, const uint8_t cmd[6], reply_t *reply);

void sd_short_reply(reply_t *r, uint8_t idx, uint32_t arg);
size_t sd_payload(enum content kind, unsigned width, uint8_t *dest);
void sd_pack(packet_t *pkt, const uint8_t *data, size_t len, unsigned width);

// One-bit TX consumes a 31-bit loop count, then the low zero as the
// start bit. The payload can go straight from memory into a BSWAP DMA.
static inline uint32_t sd_read_control(unsigned len) { return (len * 8u + 17u) << 1; }
// Append residual byte CRC, CRC16 and end. Buffer has one spare word.
unsigned sd_read_tail(uint8_t *bytes, unsigned len, uint16_t crc);

void sd_io_reset(void);
bool sd_io_interrupt(void);
void sd_io_command(card_t *c, unsigned n, uint32_t arg, reply_t *r);
void sd_io_copy(card_t *c, uint8_t *buffer, bool write);
