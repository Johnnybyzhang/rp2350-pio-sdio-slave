# rp2350-pio-sdio-slave

Turn an RP2350 into an SD memory card, an SDIO peripheral, or a combo card. The host supplies the clock. PIO handles the bus and DMA moves data between the pins and RAM.

The default build runs at 150 MHz and targets **one-bit native SD at 3.3 V, up to 25 MHz**. SPI, High Speed and UHS-I are unsupported.

## Examples

- [Hello world](examples/hello/main.c) exposes a writable 128 KiB FAT12 disk containing `HELLO.HTM`. Resetting the board restores the disk.
- [SDIO](examples/sdio/main.c) exposes 4 KiB of function 1 registers over CMD52 and CMD53. Once the host enables interrupts, writing a nonzero byte to offset 1 asserts DAT1. Writing zero releases it.

Set `PICO_SDK_PATH` to a Pico SDK checkout (tested with 2.2.0). Build with CMake and the Arm toolchain.

```sh
cmake -S . -B build -DPICO_BOARD=pico2 -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

Flash either `build/examples/hello.uf2` or `build/examples/sdio.uf2` to the matching board. For the Waveshare RP2350-USB-CM, set `-DPICO_BOARD=waveshare_rp2350_usb_cm` instead.

## Integration

Place this directory in your project as `rp2350-pio-sdio-slave`. After `pico_sdk_init()`, link your application to `sd_device`.

```cmake
add_subdirectory(rp2350-pio-sdio-slave)
add_executable(my_app main.c)
target_link_libraries(my_app PRIVATE sd_device pico_stdlib pico_multicore)
pico_set_binary_type(my_app copy_to_ram)
pico_add_extra_outputs(my_app)
```

Set the system clock to 150 MHz before calling `sd_device_init()`. Launch `sd_device_run` on a dedicated core. It disables interrupts on that core and runs until reset.

In [sd_device_config](include/sd_device.h), supply sector callbacks for memory, a byte array for SDIO, or both for a combo card. Memory callbacks always use 512-byte sectors, including for byte-addressed SDSC cards. SDHC and SDXC use block addressing. The application supplies the storage and filesystem.

SDIO supports one vendor-specific function, fixed or incrementing addresses and finite transfers with blocks up to 512 bytes. Hosts can read the CCCR, FBR and CIS through function 0.

## GPIO configuration

One-bit mode allows independent CLK, CMD and DAT0 pins. They can be in any order, with gaps. Omit `.pins` from `sd_device_config` to use these defaults.

| Signal | One-bit | Experimental four-bit |
| --- | --- | --- |
| CLK | GP1 | GP1 |
| CMD | GP4 | GP0 |
| DAT0 | GP2 | GP2 |
| DAT1 | GP3 (SDIO interrupt) | GP3 |
| DAT2 | Unused | GP4 |
| DAT3 | GP5 (card detect) | GP5 |

To change the wiring, replace `.pins = SD_DEVICE_DEFAULT_PINS` in either example with a complete pin map. Use GPIO numbers, including 0 for GP0.

```c
.pins = {
    .clk = 10, .cmd = 11, .dat0 = 15,
    .dat1 = SD_PIN_UNUSED, .dat3 = 20,
},
```

Set DAT1 to an interrupt pin for SDIO or use `SD_PIN_UNUSED` for polling. Memory-only mode leaves DAT1 alone. Set DAT3 to `SD_PIN_UNUSED` if the board handles card detection.

`sd_device_init()` rejects duplicate active pins, out-of-range GPIOs and incompatible PIO ranges. On RP2350B, CLK and CMD must fit together in GP0–31 or GP16–47. CLK and DAT0 must also fit together in one of those ranges. The library selects the range for each PIO independently.

## Hardware

Reserve PIO0 SM0–1 and IRQ flag 0 for commands, PIO1 SM0 and IRQ flags 1–2 for data, one DMA channel and the DMA sniffer. The data state machine shares instruction space between reads and writes.

**Clock routing.** At 25 MHz the default build has six system cycles per SD bit. The one-bit build disables CLK input hysteresis and bypasses the PIO1 CLK synchronizer during writes. Keep CLK short, route it over a continuous ground plane and avoid long parallel runs with CMD or DAT0. Check setup and hold on the intended host, especially the first status bit after a rejected write. Timing margin and slot power sequencing require validation on the final board.

Four-bit memory support is **experimental and untested**. Enable it with `-DSD_EXPERIMENTAL_WIDE=ON`. DAT0–3 must be consecutive in a single PIO range with CLK. Only `.dat0` sets their placement. This mode runs at 180 MHz and uses software CRC. SDIO and combo mode require the default build.

![RP2350 SD bus eye diagrams for DAT0 and CMD at the reader socket](docs/sd-bus-eyes.png)

*Hardware tested with a GL3224 USB card reader.*

## Tests

After building, run `./tests/run.sh` with a native C compiler to check the one-bit protocol, CRCs and assembled PIO instructions with default and remapped GPIOs. Use `SANITIZE=1 ./tests/run.sh` for address and undefined behavior checks.

## License

[MIT](LICENSE) © 2026 Johnnybyzhang
