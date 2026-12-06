#!/usr/bin/env bash
# The boot stand-in (bootstub.S) for 0x08000000: assembled, linked, flat,
# padded to the 32 KB of the Seplos bootloader's pages with erased flash.
#
#   emulator/bootstub/build.sh [OUT_DIR]    (default: emulator/bootstub/build)
#
# Needs GNU binutils for arm-none-eabi (as, ld, objcopy). Prints the .bin.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$HERE/build}"
mkdir -p "$OUT"
arm-none-eabi-as -mcpu=cortex-m3 -mthumb -o "$OUT/bootstub.o" "$HERE/bootstub.S"
arm-none-eabi-ld -nostdlib -Ttext=0x08000000 -e reset -o "$OUT/bootstub.elf" "$OUT/bootstub.o"
arm-none-eabi-objcopy -O binary "$OUT/bootstub.elf" "$OUT/bootstub.raw"
python3 - "$OUT/bootstub.raw" "$OUT/bootstub.bin" <<'PY'
import sys
raw = open(sys.argv[1], "rb").read()
if len(raw) != 0x1C2C:      # up to the end of the window; stage 0 follows
    raise SystemExit(f"bootstub: {len(raw)} bytes, not up to 0x08001C2C")
open(sys.argv[2], "wb").write(raw + b"\xFF" * (0x8000 - len(raw)))
PY
rm -f "$OUT/bootstub.raw"
echo "$OUT/bootstub.bin"
