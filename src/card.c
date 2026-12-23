#include "card.pio.h"
#include "wire.h"
#include "pins.h"
#if SD_EXPERIMENTAL_WIDE
#include "write_crc.h"
#endif

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

#include <stdatomic.h>
#include <string.h>

enum { RX = 0, TX = 1, DAT_SM = 0 };
_Static_assert(data_tx_wrap < data_write_wrap && data_write_wrap < 32 &&
                   data_tx_wrap < sniff_write_wrap && sniff_write_wrap < 32,
               "Reserve the larger data program in PIO1");

#if SD_ONE_BIT
static uint32_t read_words[SD_BLOCK / 4 + 1];
static unsigned read_pending;
#else
static packet_t packet;
#endif
static atomic_uint errors;
enum direction { READING, WRITING };
static pio_sm_config read_config[2], write_config;
static enum direction loaded;
static unsigned loaded_width;
static int channel;
static dma_channel_config dma_cfg, rx_cfg;
static atomic_uint commands, last_cmd, sent, bad_crc, stops, heartbeat, resets;

// Publish diagnostic bytes only on the error path. Keep the command
// turnaround and the write CRC deadline independent of USB reporting.
static atomic_uint bad_arg, bad_details;
static sd_device_pins pins;
static uint16_t read_image[data_tx_wrap + 1], write_image[data_tx_wrap + 1];
#if SD_ONE_BIT && !SD_DIRECT_CLK
static uint32_t clock_mask;
#endif

static uint load_program(PIO pio, const pio_program_t *source) {
    // The SDK relocates JMP and translates physical WAIT GPIO indices to
    // the selected PIO window when copying the program to instruction RAM.
    pio_program_t program = *source;
    uint16_t code[32];
    sd_patch_clock(code, source->instructions, source->length, pins.clk);
    if (source == &cmd_rx_program && SD_DIRECT_CLK) {
        // Match the DAT0 writer. Wait one extra tick before looking at
        // synchronized CMD, both for the start bit and the following bits.
        code[cmd_rx_offset_detect] |= pio_encode_delay(1);
        code[cmd_rx_offset_sample] |= pio_encode_delay(1);
    }
    if (source == &cmd_tx_program) {
        code[cmd_tx_offset_start] |= pio_encode_delay(CMD_DELAY);
        code[cmd_tx_offset_launch] |= pio_encode_delay(CMD_DELAY);
        code[cmd_tx_offset_release] |= pio_encode_delay(CMD_DELAY);
    }
    program.instructions = code;
    program.used_gpio_ranges = 1u << (pins.clk / 16);
    return pio_add_program(pio, &program);
}

static void setup_signal(PIO pio, uint pin, enum gpio_drive_strength drive) {
    pio_gpio_init(pio, pin);
    gpio_pull_up(pin);
    gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(pin, drive);
}

static uint setup_bus(void) {
    pio_gpio_init(pio0, pins.clk);
    gpio_pull_down(pins.clk);
    setup_signal(pio0, pins.cmd, GPIO_DRIVE_STRENGTH_2MA);
#if SD_ONE_BIT
    // Fast, clean CLK edges are required. Hysteresis affects both PIOs.
    gpio_set_input_hysteresis_enabled(pins.clk, false);
    setup_signal(pio1, pins.dat0, sd_config.dat0_drive_2ma ? GPIO_DRIVE_STRENGTH_2MA
                                                          : GPIO_DRIVE_STRENGTH_4MA);
    if (pins.dat1 >= 0) {
        gpio_init(pins.dat1);
        gpio_pull_up(pins.dat1);
        gpio_put(pins.dat1, false);
    }
    if (pins.dat3 >= 0) {
        gpio_init(pins.dat3);
        gpio_pull_up(pins.dat3);
    }
#else
    for (int pin = pins.dat0; pin <= pins.dat3; ++pin)
        setup_signal(pio1, pin, GPIO_DRIVE_STRENGTH_2MA);
#endif
#if SD_DIRECT_CLK
    // Only CLK bypasses the input flops. The two PIO blocks may use
    // different GPIO windows. CMD and DAT0 remain synchronized.
    hw_set_bits(&pio0->input_sync_bypass, 1u << (pins.clk - pio_get_gpio_base(pio0)));
    hw_set_bits(&pio1->input_sync_bypass, 1u << (pins.clk - pio_get_gpio_base(pio1)));
#endif
    pio_sm_claim(pio0, RX);
    pio_sm_claim(pio0, TX);
    pio_sm_claim(pio1, DAT_SM);
    uint rx = load_program(pio0, &cmd_rx_program);
    uint tx = load_program(pio0, &cmd_tx_program);
    pio_sm_config c = cmd_rx_program_get_default_config(rx);
    sm_config_set_in_pins(&c, pins.cmd);
    sm_config_set_jmp_pin(&c, pins.cmd);
    sm_config_set_in_shift(&c, false, true, 32);
    pio_sm_init(pio0, RX, rx, &c);
    pio_sm_put(pio0, RX, 46);
    pio_sm_exec(pio0, RX, pio_encode_pull(false, true));

    c = cmd_tx_program_get_default_config(tx);
    sm_config_set_set_pins(&c, pins.cmd, 1);
    sm_config_set_out_pins(&c, pins.cmd, 1);
    sm_config_set_out_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    pio_sm_init(pio0, TX, tx, &c);
    uint64_t cmd_mask = UINT64_C(1) << pins.cmd;
    pio_sm_set_pins_with_mask64(pio0, TX, cmd_mask, cmd_mask);
    pio_sm_set_consecutive_pindirs(pio0, TX, pins.cmd, 1, false);

    // Both images have .origin 0, so their jumps are already absolute.
    // Reserve the larger footprint once. The write tail stays resident.
#if SD_ONE_BIT
    const pio_program_t *writer = &sniff_write_program;
    write_config = sniff_write_program_get_default_config(0);
    sm_config_set_sideset_pins(&write_config, pins.dat0);
#else
    const pio_program_t *writer = &data_write_program;
    write_config = data_write_program_get_default_config(0);
#endif
    load_program(pio1, writer);
    // Direction changes copy these prefixes directly, bypassing SDK relocation.
    uint clk = pins.clk - pio_get_gpio_base(pio1);
#if SD_ONE_BIT && !SD_DIRECT_CLK
    clock_mask = 1u << clk;
#endif
    sd_patch_clock(read_image, data_tx_program_instructions, data_tx_wrap + 1, clk);
    sd_patch_clock(write_image, writer->instructions, data_tx_wrap + 1, clk);
    read_image[data_tx_offset_launch] |= pio_encode_delay(DAT_DELAY);
#if SD_ONE_BIT
    read_image[data_tx_offset_count] = pio_encode_out(pio_x, 31);
#endif
    loaded = WRITING;
    sm_config_set_jmp_pin(&write_config, pins.dat0);
    sm_config_set_in_pins(&write_config, pins.dat0);
    sm_config_set_in_shift(&write_config, false, true, 32);
    sm_config_set_set_pins(&write_config, pins.dat0, 1);
    sm_config_set_out_pins(&write_config, pins.dat0, 1);
    sm_config_set_out_shift(&write_config, false, true, SD_ONE_BIT ? 32 : 5);
    pio_sm_init(pio1, DAT_SM, 0, &write_config);
    pio_sm_set_consecutive_pindirs(pio1, DAT_SM, pins.dat0, SD_ONE_BIT ? 1 : 4, false);
    for (unsigned wide = 0; wide < (SD_ONE_BIT ? 1u : 2u); ++wide) {
        unsigned width = wide ? 4 : 1;
        c = data_tx_program_get_default_config(0);
        sm_config_set_out_pins(&c, pins.dat0, width);
        sm_config_set_set_pins(&c, pins.dat0, width);
        sm_config_set_out_shift(&c, false, true, 32);
        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
        read_config[wide] = c;
    }
    channel = dma_claim_unused_channel(true);
    dma_cfg = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&dma_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&dma_cfg, true);
    channel_config_set_write_increment(&dma_cfg, false);
    channel_config_set_dreq(&dma_cfg, pio_get_dreq(pio1, DAT_SM, true));
    rx_cfg = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    channel_config_set_bswap(&rx_cfg, true);
    channel_config_set_dreq(&rx_cfg, pio_get_dreq(pio1, DAT_SM, false));
#if SD_ONE_BIT
    // The card is half-duplex. Both directions use the same CRC16 engine.
    dma_sniffer_disable();
    dma_sniffer_enable(channel, DMA_SNIFF_CTRL_CALC_VALUE_CRC16, false);
    channel_config_set_bswap(&dma_cfg, true);
    channel_config_set_sniff_enable(&dma_cfg, true);
    channel_config_set_sniff_enable(&rx_cfg, true);
#endif
    pio_interrupt_clear(pio0, 0);
    pio_interrupt_clear(pio1, 1);
    pio_interrupt_clear(pio1, 2);
    pio_set_sm_mask_enabled(pio0, 3, true);
    return rx + cmd_rx_offset_frame;
}

static inline void send_response(unsigned index, const reply_t *r) {
    // 5-clock identification turnaround, otherwise at least 2 clocks.
    pio0->txf[TX] = response_control(index, r);
    if (r->len == 6) {
        pio0->txf[TX] = response_word(r, 0);
        pio0->txf[TX] = response_word(r, 4);
        return;
    }
    for (unsigned i = 0; i < r->len; i += 4) pio0->txf[TX] = response_word(r, i);
}

// Called while the command response is on the wire, never during a block.
// Same-direction commands at the same width resume at the stalled OUT.
static void select_data(enum direction dir, unsigned width) {
    if (loaded == dir && loaded_width == width) return;
    pio_sm_set_enabled(pio1, DAT_SM, false);
#if SD_ONE_BIT
    // RX BSWAP already puts byte zero in the low byte. For TX the FIFO
    // needs MSB first, so cancel that swap for the sniffer alone.
    dma_sniffer_set_byte_swap_enabled(dir == READING);
#endif
#if SD_ONE_BIT && !SD_DIRECT_CLK
    // Bypass CLK only on the DAT PIO, selected with SM0 disabled. Keep CMD, DAT0
    // and the read program on synchronized inputs.
    if (dir == WRITING)
        hw_set_bits(&pio1->input_sync_bypass, clock_mask);
    else
        hw_clear_bits(&pio1->input_sync_bypass, clock_mask);
#endif
    if (loaded != dir) {
        const uint16_t *image = dir == WRITING ? write_image : read_image;
        for (unsigned i = 0; i <= data_tx_wrap; ++i) pio1->instr_mem[i] = image[i];
    }
    if (dir == WRITING) {
#if SD_EXPERIMENTAL_WIDE
        pio1->instr_mem[data_write_offset_sample] = pio_encode_in(pio_pins, width);
        pio1->instr_mem[data_write_offset_last] = pio_encode_in(pio_pins, width);
        pio1->instr_mem[data_write_offset_partial] =
            width == 1 ? pio_encode_push(false, true) : pio_encode_nop();
#endif
        pio_sm_init(pio1, DAT_SM, 0, &write_config);
        pio_sm_exec(pio1, DAT_SM, pio_encode_set(pio_pins, 0)); // preload status start
    } else {
        pio1->instr_mem[data_tx_offset_symbol] = pio_encode_out(pio_pins, width);
        pio_sm_init(pio1, DAT_SM, 0, &read_config[width == 4]);
    }
    loaded = dir;
    loaded_width = width;
    pio_sm_set_enabled(pio1, DAT_SM, true);
}

static void stop_data(bool read_stop) {
    pio_sm_set_enabled(pio1, DAT_SM, false);
    dma_channel_abort(channel);
#if SD_ONE_BIT
    // CMD12 can cut a speculative block short on a zero. Keep the last
    // symbol stable during the DMA abort, then drive idle before releasing
    // DAT0. SET changes only the latch, never re-enabling an idle output.
    if (read_stop) pio_sm_exec(pio1, DAT_SM, pio_encode_set(pio_pins, 1));
    read_pending = 0;
#else
    (void)read_stop;
#endif
    pio_sm_set_consecutive_pindirs(pio1, DAT_SM, pins.dat0, SD_ONE_BIT ? 1 : 4, false);
    pio_sm_clear_fifos(pio1, DAT_SM);
    pio_sm_restart(pio1, DAT_SM);
    pio_sm_exec(pio1, DAT_SM, pio_encode_jmp(0));
    pio_interrupt_clear(pio1, 1);
    pio_interrupt_clear(pio1, 2);
    pio_sm_set_enabled(pio1, DAT_SM, true);
}

static bool advance(card_t *c) {
    if (c->io_transfer) {
        if (c->io_increment) c->io_address += c->length;
        return --c->blocks != 0;
    }
    // Keep listening after the last valid CMD25 block until CMD12.
    // The receive path rejects an extra block without touching the backend.
    return c->multi && (++c->sector < sd_config.sectors || c->state == RCV);
}

#if SD_ONE_BIT
static atomic_uint sniffed, last_sniff_crc;
#endif

static atomic_uint writes, rejected;

// The half-duplex DMA channel stops at the payload boundary. Its live
// count decrements on completed SRAM writes. CRC and end stay in the FIFO.
enum { BLOCK_WORDS = SD_BLOCK / 4 };
static uint32_t block[BLOCK_WORDS];

static void arm_payload(const card_t *card) {
    // Left-pad with zero bits in ISR. Zero seed means this does not change
    // the CRC. Every DMA transfer still ends exactly before the CRC field.
    unsigned padding = (-card->length) & 3u;
    if (padding) pio_sm_exec(pio1, DAT_SM, pio_encode_in(pio_null, padding * 8));
#if SD_ONE_BIT
    pio_sm_put(pio1, DAT_SM, card->length * 8 + 16 - 1);
    dma_sniffer_set_data_accumulator(0); // fresh seed for every CMD25 block too
#endif
    dma_channel_configure(channel, &rx_cfg, block, &pio1->rxf[DAT_SM], (card->length + 3) / 4,
                          true);
}

static inline uint32_t remaining_words(void) {
    return dma_channel_hw_addr(channel)->transfer_count;
}

static inline uint32_t payload_word(unsigned i) {
    while (remaining_words() >= BLOCK_WORDS - i) tight_loop_contents();
    return __builtin_bswap32(((volatile uint32_t *)block)[i]);
}

static inline uint32_t next_word(void) {
    while (pio_sm_is_rx_fifo_empty(pio1, DAT_SM)) tight_loop_contents();
    return pio1->rxf[DAT_SM];
}

static __attribute__((noinline)) void receive_block(card_t *card) {
    uint32_t mismatch = !card->io_transfer && card->sector >= sd_config.sectors;
    uint32_t check;
#if SD_ONE_BIT
    while (dma_channel_is_busy(channel)) tight_loop_contents();
    check = (uint16_t)dma_sniffer_get_data_accumulator();
    // Feed the comparison and both tokens during the 16 CRC clocks.
    pio1->txf[DAT_SM] = sniff_control(check, mismatch);
    uint32_t error = mismatch | (next_word() ^ ((check << 1) | 1u));
#else
    if (card->width == 4) {
        uint64_t crc = 0;
        for (unsigned i = 0; i < BLOCK_WORDS; ++i) crc = crc4_word(crc, payload_word(i));
        mismatch |= next_word() ^ (uint32_t)(crc >> 32);
        check = (uint32_t)crc;
    } else {
        uint16_t crc = 0;
        for (unsigned i = 0; i < BLOCK_WORDS; ++i) crc = crc1_word(crc, payload_word(i));
        check = crc;
    }
    // Queue the token on the final CRC word. PIO independently overrides
    // it on a bad end, keeping the end FIFO read off the turnaround path.
    mismatch |= next_word() ^ check;
    pio1->txf[DAT_SM] = mismatch ? 0xb0000000u : 0x50000000u;
    uint32_t error = mismatch | ~next_word();
#endif
    while (!pio_interrupt_get(pio1, 2)) tight_loop_contents();
#if SD_ONE_BIT
    last_sniff_crc = check;
    ++sniffed;
#endif
    bool more = false;
    if (!error) {
        uint8_t *data = (uint8_t *)block + ((-card->length) & 3u);
        if (card->io_transfer)
            sd_io_copy(card, data, true);
        else if (!sd_config.write(sd_config.context, card->sector, data)) {
            card->errors |= 1u << 19;
            ++errors;
            error = 1;
        } else
            ++card->written;
        if (!error) {
            ++writes;
            more = advance(card);
        }
    } else
        ++rejected;
    if (more) {
        // RX waits for the status driver to release DAT0 before rearming.
        arm_payload(card);
    } else {
        card->multi = card->io_transfer = false;
        card->state = TRAN;
#if SD_EXPERIMENTAL_WIDE
        // The wide writer reuses Y and must be reset to fetch a new count.
        stop_data(false);
        return;
#endif
    }
    // On the last narrow block the SM releases busy and stalls on OUT X.
    // Resetting it here would skip the high end of the busy indication.
    pio_interrupt_clear(pio1, 2);
}

#if SD_ONE_BIT
static inline void finish_read(void) {
    // The joined FIFO still holds up to eight words. Do not wait for
    // space here. The host can stop CLK or issue CMD12 at any time.
    if (dma_channel_is_busy(channel) || pio_sm_get_tx_fifo_level(pio1, DAT_SM) > 6) return;
    unsigned len = read_pending;
    uint16_t crc = (uint16_t)dma_sniffer_get_data_accumulator();
    unsigned n = sd_read_tail((uint8_t *)read_words, len, crc);
    for (unsigned i = len / 4; i < n; ++i)
        pio1->txf[DAT_SM] = __builtin_bswap32(read_words[i]);
    read_pending = 0;
}
#endif

static bool start_data(card_t *card, enum content part) {
#if SD_ONE_BIT
    uint8_t *bytes = (uint8_t *)read_words;
#else
    static uint8_t bytes[SD_BLOCK];
#endif
    size_t length = card->length;
    if (part == SECTOR) {
        if (!sd_config.read(sd_config.context, card->sector, bytes)) {
            card->errors |= 1u << 19;
            ++errors;
            card->multi = false;
            card->state = TRAN;
            return false;
        }
    } else if (part == IO_DATA) {
        sd_io_copy(card, bytes, false);
    } else if (part == WRITE_COUNT) {
        uint32_t count = __builtin_bswap32(card->written);
        memcpy(bytes, &count, 4);
        length = 4;
    } else
        length = sd_payload(part, card->width, bytes);
#if SD_ONE_BIT
    // Queue the start and payload together, including for very short IO
    // transfers. Preparing the CRC synchronously here can delay CMD12.
    pio_sm_set_enabled(pio1, DAT_SM, false);
    pio_sm_put(pio1, DAT_SM, sd_read_control(length));
    read_pending = length;
    dma_sniffer_set_data_accumulator(0);
    if (length >= 4)
        dma_channel_configure(channel, &dma_cfg, &pio1->txf[DAT_SM], read_words, length / 4, true);
    else
        finish_read();
    pio_sm_set_enabled(pio1, DAT_SM, true);
#else
    sd_pack(&packet, bytes, length, card->width);
    dma_channel_configure(channel, &dma_cfg, &pio1->txf[DAT_SM], packet.words, packet.count, true);
#endif
    return true;
}

bool sd_device_init(const sd_device_config *config) {
    if (!config || clock_get_hz(clk_sys) != CARD_MHZ * 1000000u) return false;
    sd_device_pins map = config->pins;
    if (!sd_resolve_pins(&map, config->registers != NULL, NUM_BANK0_GPIOS)) return false;
    int old0 = pio_get_gpio_base(pio0), old1 = pio_get_gpio_base(pio1);
    int base0 = sd_pio_base(map.clk, map.cmd, map.cmd, old0);
    int base1 = sd_pio_base(map.clk, map.dat0, SD_ONE_BIT ? map.dat0 : map.dat3, old1);
    if (base0 < 0 || base1 < 0) return false;
#if !PICO_PIO_USE_GPIO_BASE
    if (base0 || base1) return false;
#endif
    if (!sd_configure(config)) return false;
    if (base0 != old0 && pio_set_gpio_base(pio0, base0) < 0) return false;
    if (base1 != old1 && pio_set_gpio_base(pio1, base1) < 0) {
        if (base0 != old0) pio_set_gpio_base(pio0, old0);
        return false;
    }
    pins = map;
    return true;
}

sd_device_stats sd_device_status(void) {
    uint32_t details = bad_details;
    return (sd_device_stats){
        .bad_cmd_arg = bad_arg,
        .bad_cmd_header = details >> 24,
        .bad_cmd_trailer = details >> 16,
        .expected_trailer = details >> 8,
        .preceding_cmd = details,
        .commands = commands,
        .last_cmd = last_cmd,
        .bad_crc = bad_crc,
        .sent = sent,
        .stops = stops,
        .resets = resets,
        .heartbeat = heartbeat,
        .writes = writes,
        .rejected = rejected,
        .errors = errors,
#if SD_ONE_BIT
        .sniffed = sniffed,
        .crc16 = last_sniff_crc,
#endif
    };
}

void sd_device_run(void) {
    card_t card;
    sd_reset(&card);
    const uint command_frame = setup_bus();
    save_and_disable_interrupts(); // This core services the bus exclusively.
    enum { NO_READ, SENDING, NEXT_BLOCK } stream = NO_READ;
    bool memory_read = false;
    unsigned read_lba = 0;
    unsigned ticks = 0;
    for (;;) {
        if (pio_sm_get_rx_fifo_level(pio0, RX) >= 2) {
            uint32_t a = pio0->rxf[RX], b = pio0->rxf[RX];
            uint8_t cmd[6] = {a >> 8, a, b >> 24, b >> 16, b >> 8, b};
            uint8_t index = cmd[0] & 63;
            reply_t reply;
            bool pull = card.cd_pull;
            bool receiving = card.state == RCV;
            sd_command(&card, cmd, &reply);
            // RX waits on IRQ0. A response fits completely in the joined FIFO.
            if (reply.len)
                send_response(index, &reply);
            else {
                pio_interrupt_clear(pio0, 0);
                uint8_t expected = sd_crc7(cmd, 5);
                if (expected != cmd[5]) {
                    bad_arg = (a << 24) | (b >> 8);
                    bad_details = ((uint32_t)cmd[0] << 24) | ((uint32_t)cmd[5] << 16) |
                                  ((uint32_t)expected << 8) | last_cmd;
                    ++bad_crc;
                } else if (cmd[0] == 0x40)
                    ++resets;
            }
            if (pins.dat3 >= 0 && card.cd_pull != pull)
                gpio_set_pulls(pins.dat3, card.cd_pull, false);
            if (reply.stop && stream != NO_READ) {
                if (stream == SENDING && pio_interrupt_get(pio1, 1)) {
                    sent++;
                    if (memory_read && sd_config.read_complete)
                        sd_config.read_complete(sd_config.context, read_lba);
                }
                stop_data(index == 12 && stream == SENDING);
                stream = NO_READ;
                stops++;
            }
            if (receiving && reply.stop) stop_data(false);
            if (!receiving && card.state == RCV) {
                select_data(WRITING, card.width);
                arm_payload(&card);
#if SD_EXPERIMENTAL_WIDE
                pio_sm_put(pio1, DAT_SM, SD_BLOCK * 8 / card.width + 16 - 1);
#endif
            }
            if (reply.erase) {
                // R1b busy is independent of a data write token.
                pio_sm_set_enabled(pio1, DAT_SM, false);
                pio_sm_set_pins_with_mask64(pio1, DAT_SM, 0, UINT64_C(1) << pins.dat0);
                while (pio_interrupt_get(pio0, 0)) tight_loop_contents();
                pio_sm_set_consecutive_pindirs(pio1, DAT_SM, pins.dat0, 1, true);
                if (!sd_config.erase(sd_config.context, card.erase_first, card.erase_last)) {
                    card.errors |= 1u << 19;
                    ++errors;
                }
                pio_sm_set_consecutive_pindirs(pio1, DAT_SM, pins.dat0, 1, false);
                pio_sm_set_enabled(pio1, DAT_SM, true);
            }
            commands++;
            last_cmd = index;
            if (reply.data != NONE) {
                select_data(READING, card.width);
                // Response TX clears IRQ0 on its last rising edge.
                while (pio_interrupt_get(pio0, 0)) tight_loop_contents();
                memory_read = reply.data == SECTOR;
                read_lba = card.sector;
                stream = start_data(&card, reply.data) ? SENDING : NO_READ;
            }
        }
        if (card.state == RCV) {
            // Once armed, only service DMA and a possible stop command.
            // At 25 MHz the CRC field allows 96 CPU ticks for the token.
            if (SD_ONE_BIT ? !dma_channel_is_busy(channel) : remaining_words() < BLOCK_WORDS)
                receive_block(&card);
            continue;
        }
#if SD_ONE_BIT
        if (read_pending) finish_read();
#endif
        if (stream == SENDING && pio_interrupt_get(pio1, 1)) {
            pio_interrupt_clear(pio1, 1);
            sent++;
            if (memory_read && sd_config.read_complete)
                sd_config.read_complete(sd_config.context, read_lba);
            if (card.multi && advance(&card)) {
                read_lba = card.sector;
                // A CMD12 starting five clocks after the end bit has
                // pushed its first 16 bits by the end of this window at
                // 25 MHz. Never wait on the host to provide more clocks.
                if (memory_read && !pio_sm_get_rx_fifo_level(pio0, RX))
                    busy_wait_at_least_cycles(SD_NEXT_READ_CYCLES);
                stream = NEXT_BLOCK;
            } else {
                stream = NO_READ;
                if (card.state == DATA) card.state = TRAN;
                card.multi = card.io_transfer = false;
            }
        }
        // A reader may start CMD12 only a few clocks after the end bit.
        // Once RX has seen a start bit, let it finish the command before
        // calling the application to prepare another sector. The PC stays
        // at or above 'frame' until the command is handled, even if CLK stops.
        if (stream == NEXT_BLOCK && pio_sm_get_pc(pio0, RX) < command_frame &&
            !pio_sm_get_rx_fifo_level(pio0, RX))
            stream = start_data(&card, card.io_transfer ? IO_DATA : SECTOR) ? SENDING : NO_READ;
        if (sd_config.registers && pins.dat1 >= 0 && !(ticks & 15u)) {
            bool active = card.state >= TRAN && card.state <= RCV && sd_io_interrupt();
            gpio_set_dir(pins.dat1, active);
        }
        if (++ticks == 16384) {
            heartbeat++;
            ticks = 0;
        }
    }
}
