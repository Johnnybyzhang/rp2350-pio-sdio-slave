// Exercise assembled card instructions with ideal edges and available FIFO space.
#include "volume.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "wire.h"
#include "pins.h"
#include "host.h"
#define PICO_NO_HARDWARE 1
#include "card.pio.h"

_Static_assert(cmd_rx_pio_version == 1, "Test with RP2350 card instructions");
_Static_assert(cmd_rx_wrap + cmd_tx_wrap + 2 <= 32 && data_tx_wrap < data_write_wrap &&
                   data_write_wrap < 32 && data_tx_wrap < sniff_write_wrap && sniff_write_wrap < 32,
               "Card programs must fit with a PIO1 overlay");

typedef struct {
    const uint16_t *code;
    unsigned wrap_target, wrap, pc, x, y, out, oe, width, remaining, used;
    uint32_t osr, isr;
    const uint32_t *tx;
    unsigned len;
    uint32_t *rx;
    unsigned received;
    bool irq_wait, writing;
    unsigned delay;
} sm_t;

static sm_t rx, tx, dat;
#if SD_ONE_BIT
#define WRITE_CODE sniff_write_program_instructions
#define WRITE_WRAP sniff_write_wrap
#define WRITE_TARGET sniff_write_wrap_target
#else
#define WRITE_CODE data_write_program_instructions
#define WRITE_WRAP data_write_wrap
#define WRITE_TARGET data_write_wrap_target
#endif
static sd_device_pins layout;
static unsigned cmd_base, dat_base;
static uint16_t dat_code[WRITE_WRAP + 1], write_code[WRITE_WRAP + 1];
static uint16_t read_code[data_tx_wrap + 1];
static unsigned flags;
static card_t card;
enum { INIT_KHZ = 250, READER_KHZ = 24946, TARGET_KHZ = 25000 };
static unsigned rate_khz;
static enum { CLEAN, BAD_SINGLE, BAD_MULTI } fault;

static void step(sm_t *s, uint64_t bus) {
    if (s->delay) {
        s->delay--;
        return;
    }
    unsigned instr = s->code[s->pc], arg = (instr >> 5) & 7, n = instr & 31;
    unsigned next = s->pc == s->wrap ? s->wrap_target : s->pc + 1;
    unsigned mask = (1u << s->width) - 1;
    unsigned pins = bus >> (s == &dat ? layout.dat0 : layout.cmd);
    if (SD_ONE_BIT && s->writing && (instr & 0x1000)) {
        s->oe = (instr >> 11) & 1; // optional side-set controls DAT0 direction
        instr &= ~0x1800u;
    }
    switch (instr >> 13) {
    case 0:
        assert(arg == 1 || arg == 2 || arg == 4 || arg == 5 || arg == 6);
        if ((arg == 2 && s->x-- != 0) || (arg == 4 && s->y-- != 0) || (arg == 5 && s->x != s->y) ||
            (arg == 6 && (pins & 1)) || (arg == 1 && !s->x))
            next = n;
        break;
    case 1: {
        unsigned pin = n + (s == &dat ? dat_base : cmd_base);
        if (instr & 0x60) {
            assert(s->writing && !n && (instr & 0x60) == 32);
            pin = layout.dat0;
        } else {
            assert(pin == (unsigned)layout.clk);
        }
        if (((bus >> pin) & 1) != ((instr >> 7) & 1)) return;
        break;
    }
    case 2:
        assert(arg == 0 || arg == 3);
        s->isr = (s->isr << n) | (arg == 3 ? 0 : pins & ((1u << n) - 1));
        s->used += n;
        if (s->used == 32) {
            assert((s == &rx && s->received < 2) || (s->writing && s->received < 130));
            s->rx[s->received++] = s->isr;
            s->used = s->isr = 0;
        }
        break;
    case 3: {
        if (!s->remaining) {
            if (!s->len) return;
            s->osr = *s->tx++;
            s->len--;
            s->remaining = 32;
        }
        if (!n) n = 32;
        unsigned bits = s->osr >> (32 - n);
        s->osr = n == 32 ? 0 : s->osr << n;
        s->remaining = n >= s->remaining ? 0 : s->remaining - n;
        if (SD_EXPERIMENTAL_WIDE && s->writing && s->remaining <= 27)
            s->remaining = 0; // autopull after five bits
        switch (arg) {
        case 0: s->out = bits & mask; break;
        case 1: s->x = bits; break;
        case 2: s->y = bits; break;
        case 3: break;
        case 4: s->oe = bits & mask; break;
        default: assert(0);
        }
        break;
    }
    case 4:
        assert(instr == 0x8020 && s->writing && s->received < 131); // PUSH
        s->rx[s->received++] = s->isr;
        s->used = s->isr = 0;
        break;
    case 5:
        if (instr == 0xa022)
            s->x = s->y;
        else if (instr == 0xa026)
            s->x = s->isr;
        else if (instr == 0xa027)
            s->x = s->osr;
        else if (instr == 0xa0cb) {
            s->isr = UINT32_MAX;
            s->used = 0;
        } else if (instr == 0xa02e)
            s->x = ~s->isr;
        else if (instr == 0xa0f1) {
            s->osr = 0;
            for (unsigned i = 0; i < 32; i++) s->osr = (s->osr << 1) | ((s->x >> i) & 1);
            s->remaining = 32;
        } else
            assert((instr & ~0x1f00u) == 0xa042); // NOP
        break;
    case 6:
        if (instr & 64)
            flags &= ~(1u << n);
        else if (!s->irq_wait) {
            flags |= 1u << n;
            s->irq_wait = true;
            return;
        } else if (flags & (1u << n))
            return;
        else
            s->irq_wait = false;
        break;
    case 7:
        if (arg == 0)
            s->out = n & mask;
        else if (arg == 1)
            s->x = n;
        else if (arg == 2)
            s->y = n;
        else if (arg == 4)
            s->oe = n & mask;
        else
            assert(0);
        break;
    default: assert(0);
    }
    s->delay = (instr >> 8) & 31;
    s->pc = next;
}

static void data_start(enum content part) {
    assert(dat.width == card.width && !dat.oe && !dat.len);
    static packet_t p;
    uint8_t bytes[SD_BLOCK];
    size_t n = sd_payload(part, card.width, bytes);
    if (part == SECTOR) hello_sector(card.sector, bytes);
#if SD_ONE_BIT
    // Model the DMA sniffer on whole words, then the CPU's final FIFO writes.
    p.words[0] = sd_read_control(n);
    memcpy(p.words + 1, bytes, n);
    unsigned words = sd_read_tail((uint8_t *)(p.words + 1), n, sd_crc16(bytes, n & ~3u));
    p.count = 1 + words;
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    for (unsigned i = 1; i < p.count; ++i) p.words[i] = __builtin_bswap32(p.words[i]);
#endif
#else
    sd_pack(&p, bytes, n, card.width);
#endif
    // Inject a CRC error on a single read or the second block of a stream.
    if ((fault == BAD_SINGLE && part == SECTOR && !card.multi) ||
        (fault == BAD_MULTI && card.multi && card.sector == 1))
        p.words[1 + SD_BLOCK * 8 / 32] ^= 0x08000000;
    assert(p.count <= SD_PACKET_WORDS);
    dat.tx = p.words;
    dat.len = p.count;
}

static void reset_dat(void) {
    // Stopping a stream preserves the configured pin and instruction widths.
    dat = (sm_t){.code = dat_code, .wrap = data_tx_wrap, .width = dat.width};
    flags &= ~2u;
}

// Advance one RP2350 cycle. Fractional periods alternate between adjacent ticks.
static bool toggle(unsigned *phase, unsigned khz) {
    *phase += 2 * khz;
    if (*phase < CARD_MHZ * 1000) return false;
    *phase -= CARD_MHZ * 1000;
    return true;
}

void exchange(const uint8_t cmd[6], uint8_t *samples, unsigned count) {
    static uint64_t hist[2];
    static uint32_t in[2], out[6];
    static enum content pending;
    rx.rx = in;
    unsigned phase = 0, wait = 0, edges = 0;
    bool clk = false;
    while (edges < 48 + count) {
        bool driving = edges < 48 && cmd[0] != 0xff;
        assert(!(driving && tx.oe));
        assert(!dat.oe || dat.oe == (1u << card.width) - 1);
        unsigned cmd_pin = driving ? (cmd[edges / 8] >> (7 - edges % 8)) & 1 : tx.oe ? tx.out : 1;
        unsigned lanes = (dat.out & dat.oe) | (~dat.oe & (SD_ONE_BIT ? 1u : 15u));
        uint64_t bus = ((uint64_t)cmd_pin << layout.cmd) | ((uint64_t)clk << layout.clk) |
                       ((uint64_t)lanes << layout.dat0);
        uint64_t pins = hist[0];
        if (SD_DIRECT_CLK) {
            uint64_t clock_mask = UINT64_C(1) << layout.clk;
            pins = (pins & ~clock_mask) | (bus & clock_mask);
        }
        hist[0] = hist[1];
        hist[1] = bus;
        if (toggle(&phase, rate_khz)) {
            clk = !clk;
            if (clk && edges >= 48) samples[edges - 48] = (lanes << 1) | cmd_pin;
            if (!clk) edges++;
        }
        step(&rx, pins);
        step(&tx, pins);
        step(&dat, pins);
        if ((flags & 1) && rx.received == 2) {
            if (++wait == 160) { // illustrative software response time in system cycles
                wait = rx.received = 0;
                uint32_t a = in[0], b = in[1];
                uint8_t rec[] = {a >> 8, a, b >> 24, b >> 16, b >> 8, b};
                assert(!memcmp(cmd, rec, 6));
                reply_t reply;
                sd_command(&card, rec, &reply);
                if (reply.stop) reset_dat();
                if (reply.data && dat.width != card.width) {
                    assert(!dat.oe && !dat.len && !dat.remaining && dat.pc == 0);
                    dat.width = card.width;
                    dat_code[data_tx_offset_symbol] = 0x6000u | card.width; // OUT PINS, n
                }
                pending = reply.data;
                if (reply.len) {
                    out[0] = response_control(rec[0] & 63, &reply);
                    for (unsigned j = 0; j < reply.len; j += 4)
                        out[1 + j / 4] = response_word(&reply, j);
                    tx.tx = out;
                    tx.len = 1 + (reply.len + 3) / 4;
                } else
                    flags &= ~1u;
            }
        }
        if (!(flags & 1) && pending) {
            data_start(pending);
            pending = NONE;
        }
        if (flags & 2) {
            flags &= ~2u;
            if (card.multi && ++card.sector < HELLO_SECTORS)
                data_start(SECTOR);
            else
                card.state = TRAN;
        }
    }
}

// Restore the write overlay, then exercise consecutive blocks and malformed ends.
static void write_test(unsigned width, unsigned khz) {
    memcpy(dat_code, write_code, sizeof read_code);
    assert(!memcmp(dat_code, write_code, sizeof dat_code));
#if SD_EXPERIMENTAL_WIDE
    dat_code[data_write_offset_sample] = dat_code[data_write_offset_last] = 0x4000 | width;
    if (width == 4) dat_code[data_write_offset_partial] = 0xa042;
#endif
    uint32_t count = SD_BLOCK * 8 / width + 15, received[131];
    dat = (sm_t){.code = dat_code,
                 .writing = true,
                 .width = 1,
                 .wrap = WRITE_WRAP,
                 .wrap_target = WRITE_TARGET,
                 .tx = &count,
                 .len = 1,
                 .rx = received};
    unsigned mask = (1u << width) - 1;
    for (unsigned block = 0; block < (SD_ONE_BIT ? 19 : 2 + width); block++) {
        // Good CRC token from the CPU on each malformed end. Only the
        // state machine can turn this into an on-wire rejection.
        unsigned bad_lane = block >= 2 && block < 2 + width ? 1u << (block - 2) : 0;
        if (block >= 2) {
            dat = (sm_t){.code = dat_code,
                         .writing = true,
                         .width = 1,
                         .wrap = WRITE_WRAP,
                         .wrap_target = WRITE_TARGET,
                         .tx = &count,
                         .len = 1,
                         .rx = received};
        }
        uint8_t payload[SD_BLOCK];
        for (unsigned i = 0; i < SD_BLOCK; i++) payload[i] = (i * 73) ^ (i >> 3) ^ block;
        packet_t packet;
        sd_pack(&packet, payload, SD_BLOCK, width);
        uint32_t token = block ? 0xb0000000 : 0x50000000;
        uint32_t cpu_token = bad_lane ? 0x50000000 : token;
        if (SD_ONE_BIT) {
            // Reuse the live SM for the second block. Exercise a low end,
            // all 16 CRC bit positions, and an invalid sector with good CRC.
            cpu_token = sniff_control(sd_crc16(payload, SD_BLOCK), block == 18);
            if (block == 1 || (block >= 3 && block < 18))
                packet.words[1 + SD_BLOCK / 4] ^= 1u << (block == 1 ? 30 : 32 - block);
        }
        unsigned offset = packet.words[0] * width;
        packet.words[1 + offset / 32] ^= bad_lane << (32 - width - offset % 32);
        unsigned symbol = 0, end = packet.words[0],
                 words = SD_ONE_BIT   ? 129
                         : width == 1 ? 130
                                      : 131;
        dat.received = 0;
        bool supplied = false, clk = false;
        unsigned phase = 0;
        uint64_t idle = (uint64_t)mask << layout.dat0;
        uint64_t hist[2] = {idle, idle};
        uint64_t clock_mask = UINT64_C(1) << layout.clk;
        for (unsigned tick = 0; tick < 40000 && symbol <= end + 32; tick++) {
            unsigned lanes = dat.oe ? (mask & ~1u) | dat.out : mask;
            if (symbol <= end) {
                assert(!dat.oe);
                unsigned pos = symbol * width;
                lanes = (packet.words[1 + pos / 32] >> (32 - width - pos % 32)) & mask;
            }
            uint64_t pins = ((uint64_t)lanes << layout.dat0) | ((uint64_t)clk << layout.clk);
            if (tick >= 20 && toggle(&phase, khz)) {
                clk = !clk;
                if (!clk)
                    symbol++;
                else if (symbol <= end + 2)
                    assert(!dat.oe);
                else {
                    unsigned bit = symbol - end - 3;
                    unsigned expected = bit >= 1 && bit <= 5 ? (token >> (32 - bit)) & 1 : 0;
                    assert(dat.oe == 1 && dat.out == expected);
                }
            }
            // The one-bit write image takes CLK directly. DAT0 still
            // passes through both synchronizer stages.
            uint64_t inputs = hist[0];
            if (SD_ONE_BIT) inputs = (inputs & ~clock_mask) | (pins & clock_mask);
            step(&dat, inputs);
            hist[0] = hist[1];
            hist[1] = pins;
            if (SD_ONE_BIT && dat.received == 128 && !supplied && symbol >= end - 4) {
                // Supply the expected CRC late in the wire CRC field.
                assert(!dat.len);
                dat.tx = &cpu_token;
                dat.len = 1;
                supplied = true;
            } else if (SD_EXPERIMENTAL_WIDE && dat.received == words - 1 && !supplied) {
                supplied = true;
                // Autopull the CPU token before PIO validates the end.
                dat.osr = cpu_token;
                dat.remaining = 32;
            }
        }
        assert(flags == 4 && symbol == end + 33 && dat.received == words && !dat.len);
        for (unsigned i = 0; i < words - 1; i++) {
            uint32_t word = (packet.words[i + 1] << width) | (packet.words[i + 2] >> (32 - width));
            if (width == 1 && i == SD_BLOCK / 4) word >>= 16;
            assert(received[i] == word);
        }
        if (SD_ONE_BIT) {
            assert(received[128] == ((packet.words[129] >> 14) & 0x1ffffu));
            assert((received[128] == dat.y) == (block == 0));
        } else
            assert(received[words - 1] == ~bad_lane && dat.y == count);
        assert(dat.oe && !dat.out);
        flags = 0;
        if (SD_ONE_BIT && !block) {
            dat.tx = &count;
            dat.len = 1;
        } else
            dat.tx = NULL;
        unsigned driven_high = 0;
        for (unsigned i = 0; i < 16; i++) {
            step(&dat, idle);
            if (dat.oe && dat.out) ++driven_high;
        }
        assert(driven_high == (SD_ONE_BIT ? 2u : 0u));
        if (SD_ONE_BIT && block) {
            // On rejection the CPU withholds the next count. The USB
            // reader can clock one more full block before it sends CMD12.
            // The idle writer must neither capture it nor drive a token.
            assert(dat.pc == WRITE_TARGET && !dat.oe && !dat.irq_wait);
            if (block == 1) {
                sd_pack(&packet, payload, SD_BLOCK, 1);
                clk = false;
                for (unsigned bit = 0; bit <= end + 8;) {
                    unsigned level = bit > end ? 1 : (packet.words[1 + bit / 32] >> (31 - bit % 32)) & 1;
                    step(&dat, (clk ? clock_mask : 0) | ((uint64_t)level << layout.dat0));
                    assert(!dat.oe && !flags && dat.received == words && dat.pc == WRITE_TARGET);
                    if (toggle(&phase, khz)) {
                        clk = !clk;
                        if (!clk) bit++;
                    }
                }
            }
            dat.tx = &count;
            dat.len = 1;
            step(&dat, idle);
        }
        assert(!dat.oe && !dat.irq_wait && dat.x == count);
    }
}

#if SD_ONE_BIT
// End a block and issue CMD12 after the short gap seen on the reader.
// The main loop must see the first FIFO word before it fetches another
// sector. The second word arrives only after the full stop command.
static void stop_window(void) {
    const unsigned period = CARD_MHZ / 25;
    const uint8_t stop[6] = {0x4c, 0, 0, 0, 0, 0x61};
    const uint64_t clock = UINT64_C(1) << layout.clk;
    const uint64_t idle = UINT64_C(1) << layout.cmd;
    sm_t saved = rx;
    for (unsigned gap = 1; gap <= 6; ++gap) {
        for (unsigned skew = 0; skew < period; ++skew) {
            uint32_t words[2] = {0};
            rx = saved;
            rx.rx = words;
            flags = 0;
            uint64_t hist[2] = {idle, idle};
            for (unsigned tick = 0; tick < 68 * period; tick++) {
                unsigned pos = tick / period;
                unsigned bit = pos - (8 + gap);
                bool high = bit >= 48 || ((stop[bit / 8] >> (7 - bit % 8)) & 1);
                uint64_t bus = (high ? idle : 0) | (tick % period >= period / 2 ? clock : 0);
                uint64_t input = hist[0];
                if (SD_DIRECT_CLK) input = (input & ~clock) | (bus & clock);
                step(&rx, input);
                hist[0] = hist[1];
                hist[1] = bus;
                if (tick == 8 * period + SD_NEXT_READ_CYCLES + skew) {
                    assert(rx.received == 1 && rx.pc >= cmd_rx_offset_frame);
                    assert(!(flags & 1));
                }
            }
            assert(rx.received == 2 && (flags & 1));
            assert(words[0] == 0x4c00 && words[1] == 0x61);
        }
    }
    rx = saved;
    flags = 0;
}
#endif

static int test_layout(sd_device_pins map, bool all_rates) {
    layout = map;
    cmd_base = sd_pio_base(map.clk, map.cmd, map.cmd, 0);
    dat_base = sd_pio_base(map.clk, map.dat0, map.dat0, 0);
    assert(cmd_base <= 16 && dat_base <= 16);
    printf("CLK GP%d, CMD GP%d, DAT0 GP%d\n", map.clk, map.cmd, map.dat0);
    flags = 0;
    fault = CLEAN;
    const unsigned max_width = SD_ONE_BIT ? 1 : 4;
    sd_config.sectors = HELLO_SECTORS;
    sd_prepare();
    sd_reset(&card);
    uint16_t rx_code[cmd_rx_wrap + 1], cmd_code[cmd_tx_wrap + 1];
    sd_patch_clock(rx_code, cmd_rx_program_instructions, cmd_rx_wrap + 1, map.clk - cmd_base);
    sd_patch_clock(cmd_code, cmd_tx_program_instructions, cmd_tx_wrap + 1, map.clk - cmd_base);
    if (SD_DIRECT_CLK) {
        rx_code[cmd_rx_offset_detect] |= 1u << 8;
        rx_code[cmd_rx_offset_sample] |= 1u << 8;
    }
    rx = (sm_t){.code = rx_code, .wrap = cmd_rx_wrap, .width = 1, .osr = 46};
#if SD_ONE_BIT
    stop_window();
#endif
    cmd_code[cmd_tx_offset_start] |= CMD_DELAY << 8;
    cmd_code[cmd_tx_offset_launch] |= CMD_DELAY << 8;
    cmd_code[cmd_tx_offset_release] |= CMD_DELAY << 8;
    tx = (sm_t){.code = cmd_code, .wrap = cmd_tx_wrap, .width = 1, .out = 1};
    sd_patch_clock(write_code, WRITE_CODE, WRITE_WRAP + 1, map.clk - dat_base);
    sd_patch_clock(read_code, data_tx_program_instructions, data_tx_wrap + 1, map.clk - dat_base);
    memcpy(dat_code, write_code, sizeof dat_code);
    for (unsigned width = 1; width <= max_width; width *= 4) {
        if (SD_ONE_BIT) {
            memcpy(dat_code, read_code, sizeof read_code);
            write_test(width, READER_KHZ);
        }
        memcpy(dat_code, read_code, sizeof read_code);
        write_test(width, TARGET_KHZ);
    }
    puts("PASS PIO1 read/write overlay, CRC tokens, malformed ends, busy and rearm");
    memcpy(dat_code, read_code, sizeof read_code);
    dat_code[data_tx_offset_launch] |= DAT_DELAY << 8;
    if (SD_ONE_BIT) dat_code[data_tx_offset_count] = 0x603f; // OUT X, 31
    assert(dat_code[data_tx_offset_symbol] == 0x6001);
    dat.width = 1;
    reset_dat();
    result_t r;
    const unsigned rates[] = {INIT_KHZ, 500, 1250, 2500, 3125, 6250, 12500, READER_KHZ, TARGET_KHZ};
    const unsigned rate_count = sizeof rates / sizeof rates[0];
    unsigned first = all_rates ? 0 : rate_count - 1;
    for (unsigned j = first; j < rate_count; j++) {
        rate_khz = INIT_KHZ;
        bool ok = host_init(&r);
        rate_khz = rates[j];
        if (!ok || !host_functions(&r) || !host_reads(&r, 1) || !host_reads(&r, max_width) ||
            !host_reads(&r, 1)) {
            fprintf(stderr, "sim %u/%u CMD%u %s gap=%u\n", CARD_MHZ, rate_khz, r.index, r.error,
                    r.max_gap);
            return 1;
        }
        assert(r.blocks == 34 && !card.cd_pull);
    }
    // Reset during a live stream at the highest supported width. The next SCR uses only DAT0.
    assert(host_reads(&r, max_width));
    uint8_t read_multi[] = {0x40 | 18, 0, 0, 0, 0, 0};
    read_multi[5] = sd_crc7(read_multi, 5);
    uint8_t scratch[256];
    exchange(read_multi, scratch, 256);
    assert(card.multi && dat.oe == (1u << max_width) - 1);
    const uint8_t reset[] = {0x40, 0, 0, 0, 0, 0x95};
    exchange(reset, scratch, 256);
    assert(!dat.oe && !dat.len && card.width == 1);
    rate_khz = INIT_KHZ;
    assert(host_init(&r));
    rate_khz = TARGET_KHZ;
    assert(host_reads(&r, max_width) && host_reads(&r, 1));
    puts("PASS CMD0 during CMD18 and data state machine reuse");
    fault = BAD_SINGLE;
    assert(!host_reads(&r, 1) && r.index == 17 && !strcmp(r.error, "data CRC16"));
    fault = BAD_MULTI;
    unsigned before = r.blocks;
    assert(!host_reads(&r, max_width) && r.index == 18 && !strcmp(r.error, "data CRC16"));
    assert(r.blocks == before + 9); // status, seven sectors, first multi-block sector
    printf("PASS PIO instruction model through %u kHz, CMD12 and injected CMD17/CMD18 CRC faults\n",
           TARGET_KHZ);
    return 0;
}

int main(void) {
    sd_device_pins defaults = {0};
#if SD_EXPERIMENTAL_WIDE
    assert(!sd_resolve_pins(&defaults, true, 30));
    assert(sd_resolve_pins(&defaults, false, 30));
    assert(defaults.clk == 1 && defaults.cmd == 0 && defaults.dat0 == 2 &&
           defaults.dat1 == 3 && defaults.dat3 == 5);
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 2, 3, 5}, false, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 0, 27, 3, 5}, false, 30));
#else
    assert(sd_resolve_pins(&defaults, true, 30));
    assert(defaults.clk == 1 && defaults.cmd == 4 && defaults.dat0 == 2 &&
           defaults.dat1 == 3 && defaults.dat3 == 5);
    sd_device_pins memory = SD_DEVICE_DEFAULT_PINS;
    assert(sd_resolve_pins(&memory, false, 30) && memory.dat1 == SD_PIN_UNUSED);
    assert(!sd_resolve_pins(&(sd_device_pins){1, 1, 2, 3, 5}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 2, 2, 5}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 2, 3, 1}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){-1, 4, 2, 3, 5}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 30, 3, 5}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 2, -2, 5}, true, 30));
    assert(!sd_resolve_pins(&(sd_device_pins){1, 4, 2, 3, 48}, true, 48));
#endif
    assert(sd_pio_base(15, 32, 32, 0) < 0 && sd_pio_base(32, 15, 15, 16) < 0);
    assert(sd_pio_base(16, 31, 31, 16) == 16 && sd_pio_base(16, 31, 31, 0) == 0);
    if (test_layout(defaults, true)) return 1;

    sd_device_pins maps[] = {
#if SD_EXPERIMENTAL_WIDE
        {0, 27, 23, 24, 26},
        {20, 4, 44, 45, 47},
        {16, 47, 0, 1, 3},
        {47, 32, 28, 29, 31},
#else
        {1, 0, 2, 3, 5},
        {0, 27, 29, SD_PIN_UNUSED, SD_PIN_UNUSED},
        {20, 4, 47, 32, 0},
        {16, 47, 0, 1, 2},
        {47, 32, 31, 0, 1},
#endif
    };
    for (unsigned i = 0; i < sizeof maps / sizeof maps[0]; ++i) {
        assert(sd_resolve_pins(&maps[i], SD_ONE_BIT, i ? 48 : 30));
        if (test_layout(maps[i], false)) return 1;
    }
    return 0;
}
