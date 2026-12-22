#include "volume.h"
#include "host.h"
#include <string.h>

enum { CAPTURE_BYTES = 20480 };
static uint8_t capture[CAPTURE_BYTES];

static unsigned cmd_bit(unsigned pos) { return capture[pos] & 1; }

static bool fail(result_t *r, const char *why) {
    r->error = why;
    return false;
}

// Check wire data and line CRCs independently of the card's packer.
static bool decode(result_t *r, unsigned *pos, unsigned count, enum content part) {
    uint8_t buffer[SD_BLOCK];
    unsigned width = r->width;
    unsigned size = sd_payload(part, width, buffer);
    if (part == SECTOR) hello_sector(r->sector, buffer);
    unsigned mask = (1u << width) - 1;
    unsigned i = *pos;
    while (i < count && ((capture[i] >> 1) & mask) == mask) i++;
    if (i + 18 + 8 * size / width > count) return fail(r, "missing/truncated data");
    if ((capture[i++] >> 1) & mask) return fail(r, "data start");
    uint16_t crc[4] = {0};
    for (unsigned j = 0; j < size; ++j) {
        uint8_t received = 0;
        for (unsigned k = 0; k < 8; k += width) {
            unsigned sym = (capture[i++] >> 1) & mask;
            received = (received << width) | sym;
            for (unsigned d = 0; d < width; ++d) {
                unsigned feedback = ((sym >> d) ^ (crc[d] >> 15)) & 1;
                crc[d] <<= 1;
                if (feedback) crc[d] ^= 0x1021;
            }
        }
        if (received != buffer[j]) {
            return fail(r, "payload mismatch");
        }
    }
    for (int bit = 15; bit >= 0; --bit) {
        unsigned sym = capture[i++] >> 1;
        for (unsigned d = 0; d < width; ++d)
            if (((sym >> d) ^ (crc[d] >> bit)) & 1) return fail(r, "data CRC16");
    }
    if (((capture[i++] >> 1) & mask) != mask) return fail(r, "data end");
    *pos = i;
    r->blocks++;
    return true;
}

static bool send(result_t *r, unsigned index, uint32_t arg, enum content data, uint32_t *value) {
    uint8_t cmd[6] = {0x40 | index, arg >> 24, arg >> 16, arg >> 8, arg};
    cmd[5] = sd_crc7(cmd, 5);
    r->index = index;
    unsigned count = data == NONE ? 256 : (index == 18 ? CAPTURE_BYTES : 10240);
    exchange(cmd, capture, count);
    if (index == 0) return true;
    unsigned i = 0;
    while (i < count && cmd_bit(i)) i++;
    if (i >= count) return fail(r, "no response");
    if (i > r->max_gap) r->max_gap = i;
    bool long_resp = index == 2 || index == 9 || index == 10;
    if ((index == 2 || index == 41) ? (i != 5) : (i < 2 || i > 64)) return fail(r, "response gap");
    unsigned len = long_resp ? 17 : 6;
    uint8_t response[17] = {0};
    for (unsigned j = 0; j < len * 8; ++j) response[j / 8] = (response[j / 8] << 1) | cmd_bit(i++);
    if (response[0] != ((long_resp || index == 41) ? 63 : index)) return fail(r, "response header");
    uint8_t crc =
        long_resp ? sd_crc7(response + 1, 15) : (index == 41 ? 255 : sd_crc7(response, 5));
    if (response[len - 1] != crc) return fail(r, "response CRC7");
    uint32_t status = (uint32_t)response[1] << 24 | (uint32_t)response[2] << 16 |
                      (uint32_t)response[3] << 8 | response[4];
    if (value) *value = status;
    if (!long_resp && index != 41 && index != 8 && index != 3 && (status & 0xfff80000u))
        return fail(r, "R1 error");
    if (index == 55 && !(status & 0x20)) return fail(r, "APP_CMD flag missing");
    if (data && !decode(r, &i, count, data)) return false;
    if (index == 18) r->sector++;
    if (index == 18 && !decode(r, &i, count, SECTOR)) return false;
    return true;
}

bool host_init(result_t *r) {
    *r = (result_t){.width = 1};
    // Idle clocks, also drain an interrupted transaction from a previous run.
    const uint8_t idle[6] = {255, 255, 255, 255, 255, 255};
    exchange(idle, capture, 256);
    uint32_t arg;
    if (!send(r, 0, 0, NONE, NULL) || !send(r, 8, 0x1aa, NONE, &arg)) return false;
    if (arg != 0x1aa) return fail(r, "CMD8 echo");
    if (!send(r, 55, 0, NONE, NULL) || !send(r, 41, 0x40ff8000, NONE, &arg)) return false;
    if ((arg & 0xc0ff8000) != 0x80ff8000) return fail(r, "SDSC OCR");
    if (!send(r, 2, 0, NONE, NULL) || !send(r, 3, 0, NONE, &arg)) return false;
    if ((arg >> 16) != SD_RCA) return fail(r, "RCA");
    return send(r, 9, SD_RCA << 16, NONE, NULL) && send(r, 7, SD_RCA << 16, NONE, NULL) &&
           send(r, 16, SD_BLOCK, NONE, NULL) && send(r, 55, SD_RCA << 16, NONE, NULL) &&
           send(r, 42, 0, NONE, NULL) && send(r, 55, SD_RCA << 16, NONE, NULL) &&
           send(r, 51, 0, SCR, NULL);
}

bool host_functions(result_t *r) {
    // Plain CMD6, without CMD55. Check and attempt High Speed, then
    // explicitly select Default Speed. Each reply carries 512 data bits.
    return send(r, 6, 0x00fffff1, SWITCH + 1, NULL) && send(r, 6, 0x80fffff1, SWITCH + 1, NULL) &&
           send(r, 6, 0x80fffff0, SWITCH, NULL);
}

bool host_reads(result_t *r, unsigned width) {
    if (r->width != width) {
        if (!send(r, 55, SD_RCA << 16, NONE, NULL) || !send(r, 6, width == 4 ? 2 : 0, NONE, NULL))
            return false;
        r->width = width;
    }
    if (!send(r, 55, SD_RCA << 16, NONE, NULL) || !send(r, 13, 0, STATUS, NULL)) return false;
    const unsigned sectors[] = {0, 1, 2, 3, 4, 5, HELLO_SECTORS - 1};
    for (unsigned i = 0; i < sizeof(sectors) / sizeof(*sectors); ++i) {
        r->sector = sectors[i];
        if (!send(r, 17, r->sector * SD_BLOCK, SECTOR, NULL)) return false;
    }
    r->sector = 0;
    return send(r, 18, 0, SECTOR, NULL) && send(r, 12, 0, NONE, NULL) &&
           send(r, 13, SD_RCA << 16, NONE, NULL);
}
