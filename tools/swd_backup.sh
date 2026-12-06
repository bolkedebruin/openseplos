#!/bin/sh
# Back up the whole flash of a Seplos BMS (STM32F105VC) over SWD before any
# experiment: bootloader (0x08000000-0x08007FFF), application, bootloader
# marker page 0x0803D000 and the config pages 0x0803E000/0x0803F000.
#
#   tools/swd_backup.sh [outdir] [--compare firmware.ehex]
#
# Needs an ST-Link (or any probe-rs probe) on the board's SWD pads
# (SWDIO, SWCLK, GND; NRST helps). Do this with the pack disconnected from
# charger and loads: attaching halts the MCU, so protection stops running
# while the probe is connected.
#
# Read-out protection: if RDP is set (option byte != 0xA5) the flash cannot
# be read, and *unlocking it mass-erases everything, the Seplos bootloader
# included*. The script then stops: do not unlock without a plan, there would
# be no way back to the original firmware (we have no bootloader image).
#
# Restore later (only from a backup made by this script):
#   probe-rs download --chip STM32F105VC --binary-format bin \
#       --base-address 0x08000000 <outdir>/flash.bin
set -eu
CHIP=STM32F105VC
OUT=${1:-seplos-backup-$(date +%Y%m%d-%H%M%S)}
case "$OUT" in --*) OUT=seplos-backup-$(date +%Y%m%d-%H%M%S) ;; esac
COMPARE=""
while [ $# -gt 0 ]; do
    [ "$1" = "--compare" ] && COMPARE=$2 && shift
    shift
done
mkdir -p "$OUT"
PR="probe-rs read --chip $CHIP --protocol swd --non-interactive"

echo "== probe"
probe-rs list

echo "== option bytes (0x1FFFF800)"
$PR b8 0x1FFFF800 16 | tee "$OUT/option_bytes.txt"
RDP=$(awk '{print $1}' "$OUT/option_bytes.txt")
if [ "$RDP" != "a5" ] && [ "$RDP" != "A5" ]; then
    echo "!! read-out protection is ON (RDP byte $RDP, unprotected = a5)."
    echo "!! Flash cannot be read. Unlocking would mass-erase the bootloader too."
    echo "!! Stopping here; nothing was changed."
    exit 2
fi

echo "== chip: flash size (0x1FFFF7E0, KiB), unique ID (0x1FFFF7E8), DBGMCU_IDCODE"
{
    echo "flash_kib: $($PR b16 0x1FFFF7E0 1)"
    echo "uid: $($PR b32 0x1FFFF7E8 3)"
    echo "idcode: $($PR b32 0xE0042000 1)"
} | tee "$OUT/chip.txt"

echo "== flash 0x08000000, 256 KiB"
$PR -o "$OUT/flash.bin" -f bin b32 0x08000000 65536
SIZE=$(wc -c < "$OUT/flash.bin" | tr -d ' ')
[ "$SIZE" = 262144 ] || { echo "!! expected 262144 bytes, got $SIZE"; exit 1; }

python3 - "$OUT" "$COMPARE" <<'PY'
import hashlib, os, sys
out, compare = sys.argv[1], sys.argv[2]
img = open(os.path.join(out, "flash.bin"), "rb").read()
base = 0x08000000

def used(a, b):
    return sum(1 for x in img[a - base:b - base] if x != 0xFF)

# Intel HEX of the whole flash (blank records skipped)
lines, upper = [], None
for a in range(base, base + len(img), 16):
    chunk = img[a - base:a - base + 16]
    if chunk == b"\xFF" * 16:
        continue
    if a >> 16 != upper:
        upper = a >> 16
        r = bytes([2, 0, 0, 4]) + upper.to_bytes(2, "big")
        lines.append(":" + (r + bytes([(-sum(r)) & 0xFF])).hex().upper())
    r = bytes([16]) + (a & 0xFFFF).to_bytes(2, "big") + b"\x00" + chunk
    lines.append(":" + (r + bytes([(-sum(r)) & 0xFF])).hex().upper())
lines.append(":00000001FF")
open(os.path.join(out, "flash.hex"), "w").write("\n".join(lines) + "\n")

regions = [
    ("bootloader", 0x08000000, 0x08008000),
    ("application", 0x08008000, 0x0803D000),
    ("marker 0x0803D000", 0x0803D000, 0x0803D800),
    ("config 0x0803E000", 0x0803E000, 0x0803F000),
    ("secondary 0x0803F000", 0x0803F000, 0x08040000),
]
with open(os.path.join(out, "summary.txt"), "w") as f:
    f.write(f"sha256 {hashlib.sha256(img).hexdigest()}\n")
    for name, a, b in regions:
        line = f"{name:22} {a:#010x}-{b:#010x}: {used(a, b):6d} programmed bytes"
        print(line)
        f.write(line + "\n")
    marker = img[0x0803D000 - base:0x0803D000 - base + 16]
    line = f"marker page first bytes: {marker.hex()}"
    print(line)
    f.write(line + "\n")
    if compare:
        ref, upper = {}, 0
        for l in open(compare, errors="replace"):
            l = l.strip()
            if not l.startswith(":"):
                continue
            b = bytes.fromhex(l[1:])
            if b[3] == 4:
                upper = int.from_bytes(b[4:6], "big") << 16
            elif b[3] == 0:
                a = upper + int.from_bytes(b[1:3], "big")
                for i, x in enumerate(b[4:4 + b[0]]):
                    ref[a + i] = x
        diff = sum(1 for a, x in ref.items() if img[a - base] != x)
        line = f"compare {os.path.basename(compare)}: {len(ref)} bytes, {diff} differ"
        print(line)
        f.write(line + "\n")
PY
echo "== backup in $OUT/ (flash.bin, flash.hex, option_bytes.txt, chip.txt, summary.txt)"
