#!/bin/sh
# Pass the directory containing the Pico SDK's generated card.pio.h.
set -eu
cd "$(dirname "$0")/.."
build=${1:-build}
if [ ! -f "$build/card.pio.h" ]; then
    echo "Build the library first to generate $build/card.pio.h" >&2
    exit 1
fi
out="$build/tests"
mkdir -p "$out"
set -- -std=c11 -O2 -g -Wall -Wextra -Werror -Isrc -Iinclude -Iexamples/hello "-I$build"
if grep -qs "^SD_EXPERIMENTAL_WIDE:BOOL=ON$" "$build/CMakeCache.txt"; then
    set -- "$@" -DSD_EXPERIMENTAL_WIDE=1
fi
if grep -qs "^SD_DIRECT_CLK:BOOL=ON$" "$build/CMakeCache.txt"; then
    set -- "$@" -DSD_DIRECT_CLK=1
fi
if [ "${SANITIZE:-0}" = 1 ]; then
    set -- "$@" -fsanitize=address,undefined -fno-omit-frame-pointer
fi
"${CC:-cc}" "$@" tests/protocol_test.c src/sd.c src/sdio.c examples/hello/volume.c -o "$out/protocol"
"$out/protocol" "$out/default.img"
"${CC:-cc}" "$@" tests/pio_test.c tests/host.c src/sd.c src/sdio.c examples/hello/volume.c -o "$out/pio"
"$out/pio"
if command -v fsck.fat >/dev/null; then fsck.fat -vn "$out/default.img"; fi
