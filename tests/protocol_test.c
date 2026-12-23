#include "volume.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sd_internal.h"
#include "write_crc.h"

static bool read_block(void *ctx, uint32_t lba, uint8_t *b) {
    (void)ctx;
    hello_sector(lba, b);
    return true;
}
static bool write_block(void *ctx, uint32_t lba, const uint8_t *b) {
    (void)ctx;
    (void)lba;
    (void)b;
    return true;
}
static card_t card;
static reply_t reply;

static uint32_t command(unsigned index, uint32_t arg, unsigned length) {
    uint8_t cmd[6] = {0x40 | index, arg >> 24, arg >> 16, arg >> 8, arg};
    cmd[5] = sd_crc7(cmd, 5);
    sd_command(&card, cmd, &reply);
    assert(reply.len == length);
    if (!length) return 0;
    const uint8_t *b = reply.bytes;
    if (length == 17) {
        assert(b[0] == 63 && b[16] == sd_crc7(b + 1, 15));
    } else if (index == 41 || index == 5) {
        assert(b[0] == 63 && b[5] == 255);
    } else {
        assert(index == b[0] && b[5] == sd_crc7(b, 5));
    }
    return ((uint32_t)b[1] << 24) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 8) | b[4];
}

static void test_state(void) {
    sd_reset(&card);
    const uint8_t invalid[6] = {0x48, 0, 0, 1, 0xaa, 0x85};
    sd_command(&card, invalid, &reply);
    assert(reply.len == 0 && card.state == IDLE);
    command(0, 0, 0);
    command(17, 0, 0);
    command(5, 0, 0);
    assert(command(8, 0x1aa, 6) == 0x1aa);
    command(41, 0, 0);
    assert(command(55, 0, 6) & 0x20);
    assert(command(41, 0, 6) == 0xff8000);
    assert(card.state == IDLE);
    command(55, 0, 6);
    assert(command(41, 0x41ff8000, 6) == 0x80ff8000);
    command(2, 0, 17);
    assert(memcmp(reply.bytes + 4, "SDMEM", 5) == 0);
    assert(command(3, 0, 6) >> 16 == SD_RCA);
    command(9, 0, 0);
    command(9, SD_RCA << 16, 17);
    const uint8_t *reg = &reply.bytes[1];
    unsigned size = ((reg[6] & 3) << 10) | reg[7] << 2 | (reg[8] >> 6);
    unsigned mult = ((reg[9] & 3) << 1) | reg[10] >> 7;
    assert((reg[0] >> 6) == 0 && !(reg[14] & 0x30) && (reg[5] & 1));
    assert(((size + 1) << (mult + 2 + (reg[5] & 15))) == SD_BLOCK * HELLO_SECTORS);
    command(7, SD_RCA << 16, 6);
    assert(command(16, 128, 6) & (1u << 29));
    assert(command(17, 7, 6) & (1u << 30));
    assert(command(17, SD_BLOCK * HELLO_SECTORS, 6) & (1u << 31));
    assert(command(24, 1, 6) & (1u << 30));
    assert(command(25, SD_BLOCK * HELLO_SECTORS, 6) & (1u << 31));
    for (unsigned n = 24; n <= 25; ++n) {
        assert(!(command(n, 6 * SD_BLOCK, 6) & (1u << 26)));
        assert(card.state == RCV && card.sector == 6 && card.multi == (n == 25));
        command(12, 0, 6);
        assert(reply.stop && !card.multi);
    }
    assert(card.state == TRAN && reply.data == NONE);
    for (unsigned mode = 0; mode < 2; ++mode) {
        for (unsigned mask = 0; mask < 64; ++mask) {
            uint32_t arg = mode << 31, expected = 0;
            for (unsigned group = 0; group < 6; ++group) {
                bool invalid = mask & (1u << group);
                arg |= (invalid ? 1u : 15u) << (group * 4);
                if (invalid) expected |= 15u << (group * 4);
            }
            command(6, arg, 6);
            uint8_t status[SD_BLOCK];
            assert(card.width == 1 && reply.data == SWITCH + mask);
            assert(sd_payload(reply.data, 1, status) == 64);
            assert(status[0] == 0 && status[1] == (mask ? 0 : 100));
            assert(status[12] == 0 && status[13] == 1);
            assert((unsigned)(status[14] << 16 | status[15] << 8 | status[16]) == expected);
        }
    }
    command(55, SD_RCA << 16, 6);
    command(51, 0, 6);
    uint8_t scr[SD_BLOCK];
    assert(reply.data == SCR && sd_payload(SCR, 1, scr) == 8);
    assert(scr[1] == (SD_ONE_BIT ? 1 : 5));
    command(55, SD_RCA << 16, 6);
    uint32_t result = command(6, 2, 6);
    assert(!!(result & (1u << 22)) == SD_ONE_BIT);
    assert(card.width == (SD_ONE_BIT ? 1 : 4) && reply.data == NONE);
    command(55, SD_RCA << 16, 6);
    command(13, 0, 6);
    assert(reply.data == STATUS);
    command(18, SD_BLOCK, 6);
    assert(reply.data == SECTOR && card.multi && card.sector == 1);
    command(12, 0, 6);
    assert(reply.stop && card.state == TRAN && !card.multi);
    command(7, 0, 0);
    assert(card.state == STBY);
    command(0, 0, 0);
    assert(card.state == IDLE && card.width == 1);
}

static void test_sdsc_write_protect(void) {
    for (unsigned ro = 0; ro <= 1; ro++) {
        sd_device_config cfg = {.read = read_block,
                                .write = write_block,
                                .sectors = 512,
                                .temporary_write_protect = ro};
        assert(sd_configure(&cfg));
        sd_reset(&card);
        command(55, 0, 6);
        assert(command(41, 0xff8000, 6) == 0x80ff8000);
        command(2, 0, 17);
        command(3, 0, 6);
        command(9, SD_RCA << 16, 17);
        const uint8_t *csd = reply.bytes + 1;
        assert((((csd[6] & 3) << 10) | csd[7] << 2 | csd[8] >> 6) == 127);
        assert(!(csd[9] & 3) && !(csd[10] & 128));
        assert((csd[14] & 0x30) == ro * 16);
        command(7, SD_RCA << 16, 6);
        assert(!(command(24, 0x3fe00, 6) & (1u << 26)));
        assert(card.state == RCV && card.sector == 511);
        command(12, 0, 6);
        assert(command(24, 0x40000, 6) & (1u << 31));
    }
    puts("PASS 512-sector SDSC, advisory write protection and last block");
}

static void test_block_dispatch(void) {
    for (unsigned n = 0; n < 64; ++n) {
        for (unsigned err = 0; err <= 1; ++err) {
            sd_short_reply(&reply, n, 0x900u | (err << 26));
            assert(reply.len == 6 && reply.bytes[0] == n);
            assert(reply.bytes[5] == (n == 63 ? 255 : sd_crc7(reply.bytes, 5)));
        }
    }
    const unsigned ops[] = {17, 18, 24, 25};
    for (unsigned hc = 0; hc < 2; ++hc) {
        unsigned sectors = hc ? 8388608 : 512, step = hc ? 1 : SD_BLOCK;
        sd_device_config cfg = {.read = read_block, .write = write_block, .sectors = sectors};
        assert(sd_configure(&cfg));
        for (unsigned i = 0; i < 4; ++i) {
            unsigned n = ops[i];
            sd_reset(&card);
            command(n, 0, 0); // not selected
            assert(card.state == IDLE);
            card.state = TRAN;
            command(55, SD_RCA << 16, 6);
            assert(command(n, 0, 6) == (0x920u | (1u << 22)));
            assert(!card.app && card.state == TRAN && reply.data == NONE);
            uint8_t bad[] = {0x40 | n, 0, 0, 0, 0, 0};
            bad[5] = sd_crc7(bad, 5) ^ 2;
            sd_command(&card, bad, &reply);
            assert(!reply.len && card.state == TRAN && reply.data == NONE);
            assert(command(n, step * sectors, 6) == (0x900u | (1u << 31)));
            if (!hc) assert(command(n, 511, 6) == (0x900u | (1u << 30)));
            assert(card.state == TRAN && !card.multi && reply.data == NONE);
            assert(command(n, step * (sectors - 1), 6) == 0x900u);
            assert(card.state == (n >= 24 ? RCV : DATA));
            assert(reply.data == (n >= 24 ? NONE : SECTOR));
            assert(!card.io_transfer && card.multi == (n == 18 || n == 25));
            assert(card.length == SD_BLOCK && card.sector == sectors - 1);
            command(12, 0, 6);
            assert(reply.stop && card.state == TRAN && !card.multi);
        }
    }
    puts("PASS R1 trailers, memory command selection, app prefix, bad CRC and addressing");
}

static void test_status_and_stop(void) {
    const uint32_t rca = SD_RCA << 16, error = 1u << 19, illegal = 1u << 22;
    sd_reset(&card);
    card.state = TRAN;
    card.errors = error;
    uint8_t bad[] = {0x4d, 0, SD_RCA, 0, 0, 0};
    bad[5] = sd_crc7(bad, 5) ^ 2;
    sd_command(&card, bad, &reply);
    assert(!reply.len && card.errors == error);
    assert(command(13, 0, 6) == (0x900u | illegal));
    command(55, rca, 6);
    assert(command(13, rca, 6) == 0x920u && reply.data == STATUS);
    assert(card.errors == error && !card.app);
    assert(command(13, rca, 6) == (0x900u | error) && reply.data == NONE);
    assert(command(13, rca, 6) == 0x900u && card.errors == 0);
    command(55, rca, 6);
    assert(command(12, 0, 6) == (0x920u | illegal) && !reply.stop);
    for (unsigned state = TRAN; state <= RCV; ++state) {
        card.state = state;
        card.io_transfer = card.multi = true;
        assert(command(12, 0, 6) == ((state << 9) | 0x100u));
        assert(reply.stop && card.state == TRAN && !card.multi && !card.io_transfer);
    }
    card.state = INACTIVE;
    command(13, rca, 0);
    command(12, 0, 0);
    assert(!reply.stop && card.state == INACTIVE);
    puts("PASS CMD13 errors, ACMD13 data, CMD12 status and inactive card");
}

static void test_profiles(void) {
    sd_device_config cfg = {.read = read_block};
    assert(!sd_configure(NULL) && !sd_configure(&cfg));
    cfg.sectors = 257;
    assert(!sd_configure(&cfg));
    cfg.sectors = 8388609;
    assert(!sd_configure(&cfg));
    cfg.sectors = 134217728;
    cfg.serial = 0xdeadbeee;
    assert(sd_configure(&cfg));
    sd_reset(&card);
    command(55, 0, 6);
    assert(command(41, 0xff8000, 6) == 0xff8000 && card.state == IDLE);
    command(55, 0, 6);
    assert(command(41, 0x40ff8000, 6) == 0xc0ff8000);
    command(2, 0, 17);
    assert(!memcmp(reply.bytes + 10, "\xde\xad\xbe\xee", 4));
    command(3, 0, 6);
    command(9, 1u << 16, 17);
    const uint8_t *b = reply.bytes;
    unsigned size = ((b[8] & 63) << 16) | (b[9] << 8) | b[10];
    assert(b[1] >> 6 == 1 && (size + 1) * 1024 == cfg.sectors && (b[15] & 32));
    command(7, 1u << 16, 6);
    assert(command(24, 0, 6) & (1u << 26));
    assert(command(17, cfg.sectors, 6) & (1u << 31));
    command(17, cfg.sectors - 1, 6);
    assert(card.sector == cfg.sectors - 1 && card.state == DATA);
    command(12, 0, 6);
    command(15, 1u << 16, 0);
    command(0, 0, 0);
    assert(card.state == INACTIVE);

    uint8_t regs[512] = {0};
    cfg = (sd_device_config){.registers = regs};
    assert(!sd_configure(&cfg));
    cfg.register_bytes = 131073;
    assert(!sd_configure(&cfg));
    cfg.register_bytes = sizeof regs;
    assert(sd_configure(&cfg));
    sd_reset(&card);
    assert(command(5, 0, 6) == 0x10ff8000);
    assert(command(5, 0xff8000, 6) == 0x90ff8000);
    command(3, 0, 6);
    command(7, 1u << 16, 6);
    assert(command(52, 1u << 28, 6) == 0x1800); // disabled
    assert(command(52, 2u << 28, 6) == 0x1200); // no function 2
    assert(command(52, 0x88000402, 6) == 0x1002);
    assert(command(53, 0x14000200, 6) == 0x1100); // increment past end
    assert(command(53, 0x1c000000, 6) == 0x1100); // indefinite block count
    assert(command(53, 0x94000000, 6) == 0x1000 && card.length == 512);
    assert(command(52, 0x80000c01, 6) == 0x1001 && reply.stop && card.state == TRAN);
    assert(command(52, 0x9803feab, 6) == 0x10ab && regs[511] == 0xab);
    assert(command(52, 0x10040000, 6) == 0x1100);
    sd_device_set_irq(true);
    assert(!sd_io_interrupt());
    command(52, 0x88000803, 6);
    assert(sd_io_interrupt());
    command(52, 0x80000c08, 6);
    assert(!sd_io_interrupt());
    puts("PASS memory and I/O profiles, bounds, abort and interrupt masking");
}

static void test_combo(void) {
    uint8_t registers[32] = {0};
    const sd_device_config config = {
        .read = read_block,
        .sectors = HELLO_SECTORS,
        .registers = registers,
        .register_bytes = sizeof registers,
    };
    assert(sd_configure(&config));
    sd_reset(&card);
    assert(command(5, 0xff8000, 6) == 0x98ff8000);
    command(55, 0, 6);
    assert(command(41, 0xff8000, 6) == 0x80ff8000);
    command(2, 0, 17);
    command(3, 0, 6);
    command(7, SD_RCA << 16, 6);
    command(52, 0x88000402, 6);

    // Write three bytes at offset 1, then repeat the last byte at a fixed address.
    uint8_t bytes[] = {1, 2, 3};
    assert(command(53, 0x94000203, 6) == 0x1000 && card.state == RCV);
    sd_io_copy(&card, bytes, true);
    assert(!memcmp(registers + 1, bytes, sizeof bytes));
    command(12, 0, 6);
    assert(command(53, 0x10000603, 6) == 0x1000 && reply.data == IO_DATA);
    sd_io_copy(&card, bytes, false);
    assert(bytes[0] == 3 && bytes[1] == 3 && bytes[2] == 3);
    command(12, 0, 6);
    command(17, SD_BLOCK, 6);
    assert(reply.data == SECTOR && card.sector == 1 && card.length == SD_BLOCK);
    puts("PASS combo card memory and CMD53 register transfers");
}

static void test_packets(void) {
    uint8_t payload[512];
    for (unsigned i = 0; i < 512; i++) payload[i] = i * 73 + 11;
    for (unsigned n = 1; n <= 512; n++) {
        packet_t pkt;
        sd_pack(&pkt, payload, n, 1);
        uint16_t crc = sd_crc16(payload, n);
        // Check the DMA/CPU split independently of the software packer.
        uint8_t wire[516];
        memset(wire, 0xa5, sizeof wire);
        memcpy(wire, payload, n);
        unsigned full = n / 4;
        unsigned count = sd_read_tail(wire, n, sd_crc16(payload, full * 4));
        assert(sd_read_control(n) == pkt.words[0] * 2);
        assert(count == (n * 8 + 17 + 31) / 32 && count >= full + 1 && count <= full + 2);
        assert(!memcmp(wire, payload, n));
        assert(wire[n] == crc >> 8 && wire[n + 1] == (uint8_t)crc && wire[n + 2] == 0x80);
        assert(wire[n + 3] == 0xa5);
        assert(pkt.words[0] == 8 * n + 17 && pkt.count == 1 + (8 * n + 49) / 32);
        for (unsigned pos = 0; pos <= pkt.words[0]; pos++) {
            unsigned bit = (pkt.words[1 + pos / 32] >> (31 - pos % 32)) & 1;
            if (!pos)
                assert(!bit);
            else if (pos <= 8 * n)
                assert(bit == ((payload[(pos - 1) / 8] >> ((8 - pos) % 8)) & 1u));
            else if (pos <= 8 * n + 16)
                assert(bit == ((crc >> (8 * n + 16 - pos)) & 1u));
            else
                assert(bit);
        }
    }
    puts("PASS one-bit wire packets for every length from 1 to 512");
}

int main(int argc, char **argv) {
    assert(argc == 2);
    _Static_assert(CARD_MHZ == (SD_ONE_BIT ? 150 : 180), "fixed card clock");
    assert(sd_configure(
        &(sd_device_config){.read = read_block, .write = write_block, .sectors = HELLO_SECTORS}));
    assert(sd_crc7((const uint8_t[]){0x40, 0, 0, 0, 0}, 5) == 0x95);
    assert(sd_crc7((const uint8_t[]){0x48, 0, 0, 1, 0xaa}, 5) == 0x87);
    assert(sd_crc16((const uint8_t *)"123456789", 9) == 0x31c3);
    uint8_t b[512];
    memset(b, 0xff, sizeof b);
    assert(sd_crc16(b, 512) == 0x7fa1);
    test_state();
    test_profiles();
    test_sdsc_write_protect();
    test_block_dispatch();
    test_status_and_stop();
    if (SD_ONE_BIT) test_combo();
    test_packets();
#if SD_EXPERIMENTAL_WIDE
    for (unsigned k = 0; k < 32; ++k) {
        uint16_t narrow = 0;
        uint64_t wide = 0;
        for (unsigned j = 0; j < sizeof b; j += 4) {
            uint32_t word = (j + 1u) * 0x91e10da5u ^ (k * 0x108421u);
            for (int i = 0; i < 4; ++i) b[j + i] = word >> (24 - 8 * i);
            narrow = crc1_word(narrow, word);
            wide = crc4_word(wide, word);
        }
        assert(narrow == sd_crc16(b, sizeof b));
        packet_t pkt;
        sd_pack(&pkt, b, sizeof b, 4);
        uint64_t packed = ((uint64_t)pkt.words[129] << 36) | ((uint64_t)pkt.words[130] << 4) |
                          (pkt.words[131] >> 28);
        assert(wide == packed);
        // Independent bitwise reference for the shared four-lane table.
        for (unsigned lane = 0; lane < 4; lane++) {
            uint8_t bits[128] = {0};
            for (unsigned bit = 0; bit < 1024; bit++) {
                unsigned shift = lane + (bit % 2 ? 0 : 4);
                bits[bit / 8] |= ((b[bit / 2] >> shift) & 1u) << (7 - bit % 8);
            }
            uint16_t check = sd_crc16(bits, sizeof bits);
            for (unsigned bit = 0; bit < 16; bit++)
                assert(((packed >> (bit * 4 + lane)) & 1u) == ((check >> bit) & 1u));
        }
    }
    puts("PASS streaming 1/4-bit write CRCs");
#endif
    FILE *f = fopen(argv[1], "wb");
    assert(f);
    for (unsigned i = 0; i < HELLO_SECTORS; i++) {
        hello_sector(i, b);
        assert(fwrite(b, 1, 512, f) == 512);
    }
    assert(fclose(f) == 0);
    puts("PASS SD command states, register fields, errors, CRC vectors and disk export");
}
