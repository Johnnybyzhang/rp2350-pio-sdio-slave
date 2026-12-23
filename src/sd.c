#include "sd_internal.h"
#if SD_EXPERIMENTAL_WIDE
#include "write_crc.h"
#endif

#include <string.h>
#include <assert.h>

// The command path has only 64 host clocks to start most responses.
// Keep CRC7 table driven and build the long registers at startup.
static uint8_t crc_table[256], cid[16], csd[16];
enum { TRAN_READY = (TRAN << 9) | (1u << 8) };
static uint8_t ready_crc[26]; // ordinary R1 replies through CMD25

uint8_t sd_crc7(const uint8_t *src, size_t len) {
    uint8_t reg = 0;
    while (len--) reg = crc_table[reg ^ *src++];
    return reg | 1u; // CRC in bits 7..1, SD end bit in bit 0
}

static uint16_t crc_bit(uint16_t crc, unsigned bit) {
    return (uint16_t)((crc << 1) ^ (((crc >> 15) ^ bit) & 1u ? 0x1021 : 0));
}

uint16_t sd_crc16(const uint8_t *src, size_t len) {
    uint16_t crc = 0;
    while (len--) {
        uint8_t v = *src++;
        for (int i = 7; i >= 0; --i) crc = crc_bit(crc, v >> i);
    }
    return crc;
}

static void field(uint8_t *reg, int hi, int lo, uint32_t value) {
    for (int i = lo; i <= hi; ++i, value >>= 1) reg[15 - i / 8] |= (value & 1u) << (i % 8);
}

sd_device_config sd_config;
static unsigned multiplier;
#define HIGH_CAPACITY (sd_config.sectors > 4194304u)

bool sd_configure(const sd_device_config *cfg) {
    if (!cfg || (!cfg->sectors && !cfg->registers) || (!!cfg->registers != !!cfg->register_bytes) ||
        cfg->register_bytes > 131072 || (cfg->sectors && !cfg->read) || (cfg->erase && !cfg->write))
        return false;
    unsigned n = cfg->sectors, m = 0;
    if (n > 4194304u) {
        if (n % 1024) return false;
    } else if (n) {
        while (m < 7 && n > (4096u << (m + 2))) ++m;
        if (n % (4u << m) || n > (4096u << (m + 2))) return false;
    }
    multiplier = m;
    sd_config = *cfg;
    sd_prepare();
    return true;
}

#if SD_EXPERIMENTAL_WIDE
uint64_t sd_crc4_table[4][256];
#endif
uint16_t sd_crc1_table[256];
void sd_prepare(void) {
#if SD_EXPERIMENTAL_WIDE
    write_crc_init();
#endif
    for (unsigned i = 0; i < 256; i++) {
        uint8_t v = i;
        for (unsigned j = 0; j < 8; j++) v = (uint8_t)((v << 1) ^ ((v & 128) ? 0x12 : 0));
        crc_table[i] = v;
        uint8_t b = i;
        sd_crc1_table[i] = sd_crc16(&b, 1);
    }
    // A reader can abandon a write before it sends any data if R1 is late.
    // Move the common response CRC calculation out of that turnaround.
    for (unsigned n = 0; n < sizeof ready_crc; ++n) {
        const uint8_t header[] = {n, 0, 0, TRAN_READY >> 8, 0};
        ready_crc[n] = sd_crc7(header, sizeof header);
    }
    const uint8_t id[15] = {0xfe, 'R', 'P', 'S', 'D', 'M', 'E', 'M', 0x10, 0, 0, 0, 0, 0x01, 0xa1};
    memcpy(cid, id, 15);
    field(cid, 55, 24, sd_config.serial);
    cid[15] = sd_crc7(cid, 15);
    memset(csd, 0, sizeof(csd));
    field(csd, 119, 112, 0x2e); // TAAC 2 ms
    field(csd, 103, 96, 0x32);  // default speed, 25 MHz ceiling
    field(csd, 95, 84,
          0x505 | (sd_config.write ? 16 : 0) |
              (sd_config.erase ? 32 : 0)); // basic, block read/write, app, switch
    field(csd, 83, 80, 9);                 // READ_BL_LEN
    if (HIGH_CAPACITY) {
        field(csd, 127, 126, 1);
        field(csd, 69, 48, sd_config.sectors / 1024 - 1);
        field(csd, 119, 112, 0x0e);
    } else if (sd_config.sectors) {
        field(csd, 73, 62, (sd_config.sectors >> (multiplier + 2)) - 1);
        field(csd, 49, 47, multiplier);
    }
    field(csd, 13, 13, !sd_config.write);
    field(csd, 12, 12, sd_config.temporary_write_protect);
    field(csd, 46, 46, 1);
    field(csd, 45, 39, 0x7f);
    field(csd, 28, 26, 2);
    field(csd, 25, 22, 9);
    csd[15] = sd_crc7(csd, 15);
}

void sd_reset(card_t *c) {
    *c = (card_t){.width = 1, .state = IDLE, .cd_pull = true, .length = SD_BLOCK};
    sd_io_reset();
}

void sd_short_reply(reply_t *r, uint8_t idx, uint32_t arg) {
    r->len = 6;
    r->bytes[0] = idx;
    r->bytes[1] = arg >> 24;
    r->bytes[2] = arg >> 16;
    r->bytes[3] = arg >> 8;
    r->bytes[4] = arg;
    if (arg == TRAN_READY && idx < sizeof ready_crc)
        r->bytes[5] = ready_crc[idx];
    else
        r->bytes[5] = idx == 63 ? 0xff : sd_crc7(r->bytes, 5);
}

static inline uint32_t address_error(uint32_t arg, uint32_t lba) {
    if (lba >= sd_config.sectors) return 1u << 31;
    if (!HIGH_CAPACITY && arg % SD_BLOCK) return 1u << 30;
    return 0;
}

static void long_reply(reply_t *r, const uint8_t reg[16]) {
    r->len = 17;
    r->bytes[0] = 63;
    memcpy(r->bytes + 1, reg, 16);
}

void sd_command(card_t *c, const uint8_t cmd[6], reply_t *r) {
    r->len = 0;
    r->data = NONE;
    r->stop = r->erase = false;
    if ((cmd[0] & 0xc0) != 0x40 || sd_crc7(cmd, 5) != cmd[5]) return;
    unsigned n = cmd[0] & 63;
    uint32_t arg = (uint32_t)cmd[1] << 24 | (uint32_t)cmd[2] << 16 | (uint32_t)cmd[3] << 8 | cmd[4];
    bool app = c->app;
    c->app = false;
    uint32_t status = (c->state << 9) | (1u << 8);
    const uint32_t illegal = 1u << 22;
    const uint32_t rca = SD_RCA << 16;
    if (c->state == INACTIVE) return;
    // Hosts poll status around every transfer. Keep these turnarounds
    // short even while the other core is busy. ACMD13 has a data phase
    // and must leave the pending CMD13 error bits alone.
    if (!app && n == 13 && c->state >= STBY && arg == rca) {
        sd_short_reply(r, n, status | c->errors);
        c->errors = 0;
        return;
    }
    if (!app && n == 12 && (c->state == DATA || c->state == RCV || c->state == TRAN)) {
        c->multi = c->io_transfer = false;
        c->state = TRAN;
        r->stop = true;
        sd_short_reply(r, n, status);
        return;
    }
    // Resolve the four memory transfers before the identification, I/O
    // and application command dispatch. A pending CMD55 still wins.
    if (c->state == TRAN && !app && (n == 17 || n == 18 || n == 24 || n == 25)) {
        bool write = n >= 24;
        uint32_t lba = HIGH_CAPACITY ? arg : arg >> 9;
        uint32_t error = sd_config.sectors ? address_error(arg, lba) : illegal;
        if (!error && write && !sd_config.write) error = 1u << 26;
        if (!error) {
            c->sector = lba;
            c->length = SD_BLOCK;
            c->io_transfer = false;
            c->multi = n == 18 || n == 25;
            c->state = write ? RCV : DATA;
            if (write)
                c->written = 0;
            else
                r->data = SECTOR;
        }
        sd_short_reply(r, n, TRAN_READY | error);
        return;
    }
    if (!n) {
        sd_reset(c);
        r->stop = true;
        return;
    }
    if (sd_config.registers && (n == 5 || n == 52 || n == 53)) {
        sd_io_command(c, n, arg, r);
        return;
    }
    if (n == 15 && arg == rca && c->state >= STBY) {
        c->state = INACTIVE;
        c->multi = c->io_transfer = false;
        r->stop = true;
        return;
    }
    if (n == 55 && sd_config.sectors) {
        if ((c->state == IDLE && arg == 0) ||
            ((c->state == STBY || c->state == TRAN) && arg == rca)) {
            c->app = true;
            sd_short_reply(r, n, status | 0x20);
        }
        return;
    }
    if (app) {
        if (n == 41 && c->state == IDLE) {
            // 3.3 V only. A legacy host cannot select block addressing.
            uint32_t ocr = 0x00ff8000;
            if ((arg & ocr) && (!HIGH_CAPACITY || (arg & (1u << 30)))) {
                c->state = READY;
                ocr |= HIGH_CAPACITY ? 0xc0000000u : 0x80000000u;
            }
            sd_short_reply(r, 63, ocr);
        } else if (c->state == TRAN) {
            status |= 0x20;
            if (n == 22)
                r->data = WRITE_COUNT;
            else if (n == 23) { /* Pre-erase hint, no pre-erase required. */
            } else if (n == 51)
                r->data = SCR;
            else if (n == 13)
                r->data = STATUS;
            else if (n == 6 && (arg == 0 || (SD_EXPERIMENTAL_WIDE && arg == 2)))
                c->width = arg ? 4 : 1;
            else if (n == 42 && arg <= 1)
                c->cd_pull = arg != 0;
            else
                status |= illegal;
            sd_short_reply(r, n, status);
        }
        return;
    }
    if (n == 8 && sd_config.sectors && c->state == IDLE && ((arg >> 8) & 15) == 1) {
        sd_short_reply(r, n, arg & 0xfff);
    } else if (n == 2 && sd_config.sectors && c->state == READY) {
        long_reply(r, cid);
        c->state = IDENT;
    } else if (n == 3 && (c->state == IDENT || c->state == STBY ||
                          (!sd_config.sectors && c->state == READY))) {
        sd_short_reply(r, n, rca | status);
        c->state = STBY;
    } else if (sd_config.sectors && (n == 9 || n == 10) && c->state == STBY && arg == rca) {
        long_reply(r, n == 9 ? csd : cid);
    } else if (n == 7 && c->state >= STBY) {
        if (arg == rca) {
            sd_short_reply(r, n, status);
            c->state = TRAN;
        } else {
            c->state = STBY; // deselect, no reply
        }
        c->multi = c->io_transfer = false;
        r->stop = true;
    } else if (c->state == TRAN) {
        if (!sd_config.sectors) {
            sd_short_reply(r, n, status | illegal);
            return;
        }
        switch (n) {
        case 6: {
            // Mode 0 (check) and Mode 1 (switch) have the same result
            // when function 0 is the only supported selection.
            unsigned invalid = 0;
            for (unsigned group = 0; group < 6; ++group) {
                unsigned fn = (arg >> (group * 4)) & 15;
                if (fn != 0 && fn != 15) invalid |= 1u << group;
            }
            r->data = SWITCH + invalid;
            break;
        }
        case 16:
            if (arg != SD_BLOCK) status |= 1u << 29;
            break;
        case 38:
            if (!sd_config.erase)
                status |= illegal;
            else if (!c->have_start || !c->have_end)
                status |= 1u << 28;
            else
                r->erase = true;
            c->have_start = c->have_end = false;
            break;
        case 32:
        case 33: {
            uint32_t lba = HIGH_CAPACITY ? arg : arg >> 9;
            if (n == 32) c->have_start = false;
            c->have_end = false;
            uint32_t error = address_error(arg, lba);
            if (error)
                status |= error;
            else if (!sd_config.erase)
                status |= illegal;
            else if (n == 32) {
                c->erase_first = lba;
                c->have_start = true;
            } else if (!c->have_start || lba < c->erase_first)
                status |= 1u << 28;
            else {
                c->erase_last = lba;
                c->have_end = true;
            }
            break;
        }
        default: status |= illegal; break;
        }
        sd_short_reply(r, n, status);
    }
}

size_t sd_payload(enum content kind, unsigned width, uint8_t *b) {
    memset(b, 0, SD_BLOCK);
    if (kind >= SWITCH && kind < CONTENT_COUNT) {
        unsigned invalid = kind - SWITCH;
        b[1] = invalid ? 0 : 100;
        for (unsigned group = 0; group < 6; ++group) {
            b[13 - 2 * group] = 1; // only default function supported
            if (invalid & (1u << group)) b[16 - group / 2] |= 15u << (4 * (group & 1));
        }
        return 64;
    }
    switch (kind) {
    case SCR:
        b[0] = 2;
        b[1] = SD_ONE_BIT ? 1 : 5;
        return 8;
    case STATUS: b[0] = width == 4 ? 0x80 : 0; return 64;
    default: break;
    }
    return SD_BLOCK;
}

static void put_symbol(packet_t *pkt, unsigned pos, unsigned width, unsigned bits) {
    unsigned shift = 32 - width - pos % 32;
    pkt->words[1 + pos / 32] |= (bits & ((1u << width) - 1)) << shift;
}

unsigned sd_read_tail(uint8_t *bytes, unsigned len, uint16_t crc) {
    // The sniffer sees complete words only. CMD53 may end with 1..3 bytes.
    for (unsigned i = len & ~3u; i < len; ++i)
        crc = (crc << 8) ^ sd_crc1_table[(crc >> 8) ^ bytes[i]];
    bytes[len] = crc >> 8;
    bytes[len + 1] = crc;
    bytes[len + 2] = 0x80;
    return (len + 6u) / 4;
}

void sd_pack(packet_t *pkt, const uint8_t *data, size_t len, unsigned width) {
    memset(pkt, 0, sizeof(*pkt));
    if (width == 1) {
        uint16_t sum = 0;
        uint32_t carry = 0;
        size_t j = 0;
        for (; j + 4 <= len; j += 4) {
            uint32_t word;
            memcpy(&word, data + j, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
            word = __builtin_bswap32(word);
#endif
            pkt->words[1 + j / 4] = carry | (word >> 1);
            carry = word << 31;
            for (unsigned k = 0; k < 4; k++)
                sum = (sum << 8) ^ sd_crc1_table[(sum >> 8) ^ data[j + k]];
        }
        pkt->words[1 + j / 4] = carry;
        unsigned pos = 1 + j * 8;
        for (; j < len; j++, pos += 8) {
            // The remaining 0..3 bytes always fit in this word.
            put_symbol(pkt, pos, 8, data[j]);
            sum = (sum << 8) ^ sd_crc1_table[(sum >> 8) ^ data[j]];
        }
        for (int i = 15; i >= 0; i--) put_symbol(pkt, pos++, 1, (sum >> i) & 1);
        put_symbol(pkt, pos, 1, 1);
        pkt->words[0] = pos;
        pkt->count = 1 + (pos + 32) / 32;
        return;
    }
#if SD_EXPERIMENTAL_WIDE
    // The four-lane memory payloads are all multiples of a word.
    // Pack eight clocks at a time to reduce the delay servicing CMD12.
    assert(width == 4 && !(len % 4));
    uint64_t crc = 0;
    uint32_t carry = 0;
    unsigned out = 1;
    for (size_t j = 0; j < len; j += 4) {
        uint32_t v;
        memcpy(&v, data + j, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        v = __builtin_bswap32(v);
#endif
        crc = crc4_word(crc, v);
        pkt->words[out++] = carry | (v >> 4);
        carry = v << 28;
    }
    pkt->words[out++] = carry | (uint32_t)(crc >> 36);
    pkt->words[out++] = (uint32_t)(crc >> 4);
    pkt->words[out++] = ((uint32_t)crc << 28) | 0x0f000000;
    pkt->words[0] = len * 2 + 17;
    pkt->count = out;
#endif
}
