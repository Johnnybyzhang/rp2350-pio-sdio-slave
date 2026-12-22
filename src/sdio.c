// One vendor-specific function. CCCR, FBR and CIS reside in function 0.
#include "sd_internal.h"
#include <stdatomic.h>

static uint8_t enabled, interrupt_mask, bus;
static uint16_t sizes[2];
static atomic_bool pending;

void sd_device_set_irq(bool asserted) { atomic_store(&pending, asserted); }

bool sd_io_interrupt(void) { return enabled && interrupt_mask == 3 && atomic_load(&pending); }

// Common and function 1 CIS tuples. The host reads these through function 0.
static uint8_t common[] = {
    0x20, 4, 0, 0, 0, 0,       // Manufacturer and device IDs filled at reset
    0x21, 2, 0x0c, 0,          // Function identification
    0x22, 4, 0, 0, 2, 0x32,    // Function 0, 512-byte blocks, 25 MHz
    0xff,
};
static const uint8_t function[] = {
    0x21, 2, 0x0c, 0,
    0x22, 42, 1,               // Function extension data starts at byte 6
    [6 + 13] = 2,              // Maximum block size, 0x0200
    [6 + 14] = 0xff,
    [6 + 15] = 0xff,
    [6 + 28] = 10,
    [6 + 42] = 0xff,
};

void sd_io_reset(void) {
    enabled = interrupt_mask = bus = 0;
    atomic_store(&pending, false);
    sizes[0] = sizes[1] = 512;
    common[2] = sd_config.vendor_id;
    common[3] = sd_config.vendor_id >> 8;
    common[4] = sd_config.device_id;
    common[5] = sd_config.device_id >> 8;
}

static uint8_t reg_read(unsigned a) {
    if (a >= 0x1000 && a < 0x1000 + sizeof common) return common[a - 0x1000];
    if (a >= 0x1100 && a < 0x1100 + sizeof function) return function[a - 0x1100];
    switch (a) {
    case 0: return 0x22; // SDIO 2.00, CCCR 1.20
    case 1: return 2;
    case 2:
    case 3: return enabled;
    case 4: return interrupt_mask;
    case 5: return enabled && atomic_load(&pending) ? 2 : 0;
    case 7: return bus;
    case 8: return 2; // multiple blocks
    case 0x0a: return 0x10;
    case 0x10:
    case 0x110: return sizes[a >> 8];
    case 0x11:
    case 0x111: return sizes[a >> 8] >> 8;
    case 0x100: return 0x0f;
    case 0x101: return 0xff;
    case 0x10a: return 0x11;
    default: return 0;
    }
}

static void reg_write(unsigned a, unsigned v) {
    switch (a) {
    case 2: enabled = v & 2; break;
    case 4: interrupt_mask = v & 3; break;
    case 6:
        if (v & 8) sd_io_reset();
        break;
    case 7: bus = v & 0x80; break; // one-bit only
    case 0x10:
    case 0x110: sizes[a >> 8] = (sizes[a >> 8] & 0xff00) | v; break;
    case 0x11:
    case 0x111: sizes[a >> 8] = (sizes[a >> 8] & 255) | (v << 8); break;
    }
}

void sd_io_copy(card_t *c, uint8_t *data, bool write) {
    unsigned a = c->io_address;
    for (unsigned i = 0; i < c->length; i++) {
        if (!c->function)
            data[i] = reg_read(a);
        else if (write)
            __atomic_store_n(&sd_config.registers[a], data[i], __ATOMIC_RELEASE);
        else
            data[i] = __atomic_load_n(&sd_config.registers[a], __ATOMIC_ACQUIRE);
        if (c->io_increment) ++a;
    }
}

void sd_io_command(card_t *c, unsigned n, uint32_t arg, reply_t *r) {
    if (n == 5) {
        if (c->state != IDLE && c->state != READY) return;
        uint32_t ocr = 0x00ff8000u;
        bool ready = (arg & ocr) != 0;
        if (ready && !sd_config.sectors) c->state = READY;
        sd_short_reply(
            r, 63, ocr | 0x10000000u | (sd_config.sectors ? 1u << 27 : 0) | (ready ? 1u << 31 : 0));
        return;
    }
    bool write = arg >> 31, flag = (arg >> 27) & 1;
    unsigned f = (arg >> 28) & 7, a = (arg >> 9) & 0x1ffff;
    bool inc = arg & (1u << 26);
    uint8_t v = arg;
    unsigned status = 0x10;
    bool abort = n == 52 && !f && write && a == 6 && ((v & 8) || (v & 7) == 1);
    if (abort && c->io_transfer) {
        c->multi = c->io_transfer = false;
        c->state = TRAN;
        r->stop = true;
    }
    if (c->state != TRAN && !(n == 52 && !f && a == 6)) return;
    unsigned limit = f ? sd_config.register_bytes : 131072;
    if (f > 1)
        status |= 2;
    else if (a >= limit)
        status |= 1;
    else if (f && !enabled)
        status |= 8;
    else if (n == 52) {
        if (write) {
            if (f)
                __atomic_store_n(&sd_config.registers[a], v, __ATOMIC_RELEASE);
            else
                reg_write(a, v);
        }
        if (!write || flag)
            v = f ? __atomic_load_n(&sd_config.registers[a], __ATOMIC_ACQUIRE) : reg_read(a);
    } else {
        unsigned count = arg & 511;
        unsigned len = flag ? sizes[f] : (count ? count : 512);
        unsigned blocks = flag ? count : 1;
        if (!len || len > 512 || !blocks || (inc && len * blocks > limit - a))
            status |= 1;
        else if (write && !f)
            status |= 8;
        else {
            c->function = f;
            c->io_address = a;
            c->io_increment = inc;
            c->length = len;
            c->blocks = blocks;
            c->io_transfer = true;
            c->multi = blocks > 1;
            c->state = write ? RCV : DATA;
            if (!write) r->data = IO_DATA;
        }
        v = 0;
    }
    sd_short_reply(r, n, (status << 8) | v);
}
