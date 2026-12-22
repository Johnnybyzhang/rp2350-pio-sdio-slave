#include "volume.h"
#include <string.h>

static const char page[] =
    "<!doctype html>\n<html lang=en><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width, initial-scale=1'>"
    "<title>Hello, world!</title><style>body{background:#122333;color:#e6eee8;"
    "font:1.25rem system-ui;margin:15vh 10vw}h1{color:#84ebc3;font-size:clamp(2rem,7vw,6rem)}"
    "</style><h1>Hello, world!</h1><p>This page came from an RP2350 over native SD.</p></html>\n";
_Static_assert(sizeof page <= 512, "one cluster");

void hello_sector(uint32_t lba, uint8_t b[512]) {
    memset(b, 0, 512);
    switch (lba) {
    case 0: // FAT12 boot sector, one sector per cluster
        memcpy(b, "\xeb\x3c\x90MSDOS5.0", 11);
        b[12] = 2;
        b[13] = 1;
        b[14] = 1;
        b[16] = 2;
        b[17] = 32;
        b[20] = 1;
        b[21] = 0xf8;
        b[22] = 1;
        b[24] = 1;
        b[26] = 1;
        b[38] = 0x29;
        b[39] = 1;
        memcpy(b + 43, "HELLO      FAT12   ", 19);
        b[510] = 0x55;
        b[511] = 0xaa;
        break;
    case 1:
    case 2: // Identical FATs, cluster 2 contains the entire file
        b[0] = 0xf8;
        b[1] = b[2] = b[3] = 0xff;
        b[4] = 0x0f;
        break;
    case 3: // Root directory, volume label followed by HELLO.HTM
        memcpy(b, "HELLO      ", 11);
        b[11] = 8;
        memcpy(b + 32, "HELLO   HTM", 11);
        b[43] = 0x20;
        b[56] = 0x21;
        b[57] = 0x5c;
        b[58] = 2;
        b[60] = (sizeof page - 1) & 255;
        b[61] = (sizeof page - 1) >> 8;
        break;
    case 5: memcpy(b, page, sizeof page - 1); break;
    }
}
