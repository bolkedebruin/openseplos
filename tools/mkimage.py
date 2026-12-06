#!/usr/bin/env python3
"""The Rust firmware ELF as an update image for the Seplos bootloader
(UpdateBMS / tools fake_updater.py), checked. stdlib + arm-none-eabi-objcopy.

    python3 tools/mkimage.py target/thumbv7m-none-eabi/debug/openseplos out.ehex

Always through a flat binary (objcopy -O binary): the bootloader writes each
data packet at ADR x 16 (ADR = address >> 4), and fake_updater/UpdateBMS start
a new packet after every gap in a hex file. A direct `objcopy -O ihex` of the
ELF has a gap wherever two sections do not touch (e.g. .rodata ending 4 bytes
before the 8-aligned .data initialisers), and a packet starting there would
be written up to 15 bytes too low: silently corrupt .data. The flat binary
has no gaps (filled with 0xFF), padded to 16 bytes.

Checks: image at 0x08008000, below the marker page 0x0803D000; initial SP in
RAM and at most 0x2000FFE0 (the bootloader pops 16 bytes from it,
`memory.x`); reset vector inside the image and Thumb. Prints size, SHA-256
and the CRC-32 of the image.

Trailer (bootloader/DESIGN.md, bootimage::app::Trailer): 32 bytes after the
image, so the Rust bootloader checks end to end at WFG that what was built
is what is in flash: magic "OSTR", format 1, kind 1 (application), the
image's length and CRC-32, the board id, flags, base 0x08008000, and the
trailer's own CRC-32. Flag bit 0 (the application confirms a good start in
BKP DR42, so the bootloader counts failed starts) is set only when the ELF
defines the symbol OSBL_CONFIRMS_BOOT. The Seplos bootloader writes the
trailer like any other data and ignores it. --no-trailer leaves it out.

Trailer claim (bootimage::app::claimed_trailer): with the trailer, the two
reserved vector-table words 7 and 8 (+0x1C, +0x20; never read by the core,
0 in every Cortex-M image and in C V1.43l/V1.5D) become "OSTR" and the
trailer's address, inside the CRC. The Rust bootloader (1.1.0) then
refuses a download that claims a trailer and does not end with it (a
truncated image); older bootloaders and the Seplos one ignore the words.
Test builds: an ELF built with crash-test, wd-stall-test or no-power-off
defines OSBL_TEST_FEATURES (src/platform/boot.rs); it is refused unless
--allow-test-build (the no-power-off diagnostics were such builds, flashed
on purpose).

The installer image (cargo build-fw --release --features stage0-install;
the ELF defines OSBL_INSTALLER): a whole OpenSeplos firmware with the
one-time install of the Rust bootloader's stage 0. Made only with
--installer, and only into a file whose name contains "installer"
(osbl.py pack names it openseplos-installer-<version>.ehex); --installer
with any other ELF is refused too. It is flashed once by
tools/install_openseplos.py and replaced by the normal image right after
the install: never an image to run on a pack.
Output: Intel HEX with CRLF lines, as the
.ehex files UpdateBMS uses. Keep the ELF of every image you flash: the log
(tools/rust_log.py) is decoded with it.
"""
import hashlib
import os
import struct
import subprocess
import sys
import tempfile
import zlib

BASE = 0x08008000
LIMIT = 0x0803D000


def ihex(data, base):
    lines, upper = [], None
    for off in range(0, len(data), 16):
        addr = base + off
        if addr >> 16 != upper:
            upper = addr >> 16
            rec = bytes([2, 0, 0, 4]) + struct.pack(">H", upper)
            lines.append(rec)
        chunk = data[off:off + 16]
        lines.append(bytes([len(chunk)]) + struct.pack(">H", addr & 0xFFFF) + b"\0" + chunk)
    lines.append(bytes([0, 0, 0, 1]))
    out = []
    for rec in lines:
        out.append(":" + rec.hex().upper() + f"{(-sum(rec)) & 0xFF:02X}")
    return ("\r\n".join(out) + "\r\n").encode()


BOARD_ID = 0x04184820
# OSBL_TEST_FEATURES bits (src/platform/boot.rs).
TEST_FEATURES = ["crash-test", "wd-stall-test", "stage0-install (before the installer image)", "no-power-off"]
FLAG_CONFIRMS_BOOT = 1


def trailer(img, flags):
    b = struct.pack("<IHBBIIIII", 0x5254534F, 1, 1, 0, len(img), zlib.crc32(img) & 0xFFFFFFFF, BOARD_ID, flags, BASE)
    return b + struct.pack("<I", zlib.crc32(b) & 0xFFFFFFFF)


def main():
    args = [a for a in sys.argv[1:] if a not in ("--no-trailer", "--allow-test-build", "--installer")]
    if len(args) != 2:
        sys.exit(__doc__)
    elf, out = args
    with tempfile.TemporaryDirectory() as d:
        binf = os.path.join(d, "app.bin")
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, binf], check=True)
        img = bytearray(open(binf, "rb").read())
    # objcopy -O binary starts at the lowest loaded section: must be the vector table.
    nm = subprocess.run(["arm-none-eabi-nm", elf], capture_output=True, text=True, check=True).stdout
    syms = {l.split()[2]: int(l.split()[0], 16) for l in nm.splitlines() if len(l.split()) == 3}
    start = syms.get("__vector_table", BASE)
    if start != BASE:
        sys.exit(f"vector table at 0x{start:08X}, not 0x{BASE:08X}")
    if "OSBL_TEST_FEATURES" in syms:
        at = syms["OSBL_TEST_FEATURES"] - BASE
        bits = img[at] if 0 <= at < len(img) else 0xFF
        names = [n for k, n in enumerate(TEST_FEATURES) if bits >> k & 1] or [f"0x{bits:02X}"]
        if "--allow-test-build" not in sys.argv:
            sys.exit(f"{elf}: a test build ({', '.join(names)}): not an image for a pack "
                     f"(--allow-test-build to make one anyway)")
        print(f"WARNING: a test build ({', '.join(names)}), allowed by --allow-test-build")
    installer = "OSBL_INSTALLER" in syms
    if installer != ("--installer" in sys.argv):
        sys.exit(f"{elf}: the installer image (feature stage0-install): make it with --installer"
                 if installer else f"{elf}: --installer, but this is not the installer build (feature stage0-install)")
    if installer and "installer" not in os.path.basename(out).lower():
        sys.exit(f"{out}: the installer image's file name must say 'installer' (it is a one-time image)")
    img += b"\xFF" * (-len(img) % 16)
    end = BASE + len(img)
    if end > LIMIT:
        sys.exit(f"image ends at 0x{end:08X}, past the marker page 0x{LIMIT:08X}")
    sp, reset = struct.unpack_from("<II", img, 0)
    if not (0x20000000 < sp <= 0x2000FFE0):
        sys.exit(f"initial SP 0x{sp:08X}: not in RAM or above 0x2000FFE0 (memory.x)")
    if not (reset & 1 and BASE <= reset - 1 < end):
        sys.exit(f"reset vector 0x{reset:08X} not a Thumb address in the image")
    tail = b""
    if "--no-trailer" not in sys.argv:
        if img[0x1C:0x24] != bytes(8):
            sys.exit("vector-table words 7-8 (reserved) are not 0: no room for the trailer claim")
        struct.pack_into("<II", img, 0x1C, 0x5254534F, end)
        flags = FLAG_CONFIRMS_BOOT if "OSBL_CONFIRMS_BOOT" in syms else 0
        tail = trailer(bytes(img), flags)
        if end + len(tail) > LIMIT:
            sys.exit(f"image and trailer end past the marker page 0x{LIMIT:08X}")
    open(out, "wb").write(ihex(bytes(img) + tail, BASE))
    print(f"{out}: 0x{BASE:08X}-0x{end:08X} ({len(img)} bytes, {len(img) * 100 // (LIMIT - BASE)} % of the app area), "
          f"SP 0x{sp:08X}, reset 0x{reset:08X}")
    print(f"  image SHA-256 {hashlib.sha256(img).hexdigest()}, CRC-32 0x{zlib.crc32(img):08X}")
    if installer:
        print("  THE INSTALLER IMAGE: flash it once with tools/install_openseplos.py, which replaces it with the normal image")
    if tail:
        print(f"  trailer at 0x{end:08X} (32 bytes, claimed at +0x1C): flags 0x{struct.unpack_from('<I', tail, 20)[0]:X}"
              + (" (confirms its starts)" if "OSBL_CONFIRMS_BOOT" in syms else ""))


if __name__ == "__main__":
    main()
