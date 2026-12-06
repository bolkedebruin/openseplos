#!/usr/bin/env python3
"""Add a boot window to the Seplos bootloader (bootwin.S).

    python3 tools/seplos_bl/patch.py firmware/seplos_bootloader.bin out.bin [--window-ms N]

--window-ms N (default 1000) is for emulator tests only: the emulator's
SysTick runs far slower than 1 kHz (the unicorn fork counts translated
blocks, not instructions), so a 1000-tick window takes very long there. On
the chip SysTick is a true 1 kHz (the bootloader's SystemCoreClock 48 MHz /
1000, 0x080002FC). Never flash a build with another window.

Only this exact bootloader is accepted (SHA-256 below), the call it replaces
is checked, and the new code goes into blank flash. The output is the whole
32 KB bootloader region; the report names the two 2 KB pages that differ:

- page 0x08001000: one BL at 0x080017AA (4 bytes) -- needs a page erase and
  a rewrite of the whole page on the board (the only step that can brick it);
- page 0x08001800: new code from 0x08001C00 into erased (0xFF) flash -- no
  erase needed.

Emulator: seplos_emu.py --seplos-bootloader out.bin. Nothing here writes to
a board.
"""
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

BASE = 0x08000000
SIZE = 0x8000
SHA256 = "6c90b8fa4a3366f29891f61cace1be68eebedb490a21182f71e2f1c3f21650d3"
SITE = 0x080017AA          # main: bl 0x080002A8 (marker check and jump)
SITE_ORIG = bytes.fromhex("fef77dfd")
CODE_AT = 0x08001C00       # blank from 0x08001A2C
SYMS = {"BL_FRAMES": 0x08000580, "BL_OTHER": 0x08001714, "BL_START_APP": 0x080002A8}
PAGE = 0x800


def bl(src, dst):
    """Thumb-2 BL (T1) at src to dst."""
    off = dst - (src + 4)
    if off & 1 or not -(1 << 24) <= off < (1 << 24):
        raise ValueError("branch out of range")
    s = (off >> 24) & 1
    i1, i2 = (off >> 23) & 1, (off >> 22) & 1
    j1, j2 = (~i1 ^ s) & 1, (~i2 ^ s) & 1
    return struct.pack("<HH", 0xF000 | (s << 10) | ((off >> 12) & 0x3FF),
                       0xD000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7FF))


def assemble(window_ms):
    here = os.path.dirname(os.path.abspath(__file__))
    with tempfile.TemporaryDirectory() as d:
        o, elf, binf = (os.path.join(d, n) for n in ("w.o", "w.elf", "w.bin"))
        subprocess.run(["arm-none-eabi-as", "-mcpu=cortex-m3", "-mthumb", f"--defsym=WINDOW_MS={window_ms}", "-o", o,
                        os.path.join(here, "bootwin.S")], check=True)
        syms = [f"--defsym={k}=0x{v | 1:08X}" for k, v in SYMS.items()]
        ld = subprocess.run(["arm-none-eabi-ld", f"-Ttext=0x{CODE_AT:08X}", "-e", "window", *syms,
                             "-o", elf, o], capture_output=True, text=True)
        for line in ld.stderr.splitlines():
            if "Forcing branch to absolute symbol" not in line:  # intended: Thumb code
                print(line, file=sys.stderr)
        ld.check_returncode()
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "-j", ".text", elf, binf], check=True)
        nm = subprocess.run(["arm-none-eabi-nm", elf], check=True, capture_output=True, text=True).stdout
        addr = {l.split()[2]: int(l.split()[0], 16) for l in nm.splitlines() if len(l.split()) == 3}
        dis = subprocess.run(["arm-none-eabi-objdump", "-d", elf], check=True, capture_output=True, text=True).stdout
        return open(binf, "rb").read(), addr["window"], dis


def main():
    args = sys.argv[1:]
    window_ms = 1000
    if "--window-ms" in args:
        i = args.index("--window-ms")
        window_ms = int(args[i + 1])
        del args[i:i + 2]
    if len(args) != 2 or not 1 <= window_ms <= 4095:
        sys.exit(__doc__)
    sys.argv[1:] = args
    img = bytearray(open(sys.argv[1], "rb").read())
    if len(img) != SIZE or hashlib.sha256(img).hexdigest() != SHA256:
        sys.exit("not the Seplos bootloader this patch was written for (firmware/seplos_bootloader.bin)")
    if img[SITE - BASE:SITE - BASE + 4] != SITE_ORIG:
        sys.exit(f"0x{SITE:08X}: expected bl 0x080002A8")
    code, window, dis = assemble(window_ms)
    if window != CODE_AT:
        sys.exit(f"window at 0x{window:08X}?")
    for k, v in SYMS.items():  # every call resolved to the bootloader's routine
        if f"{v:x} " not in dis and f"{v:x} <" not in dis:
            sys.exit(f"{k} 0x{v:08X} not referenced")
    lo, hi = CODE_AT - BASE, CODE_AT - BASE + len(code)
    if any(b != 0xFF for b in img[lo:hi]):
        sys.exit("target area not blank")
    img[lo:hi] = code
    img[SITE - BASE:SITE - BASE + 4] = bl(SITE, window)
    orig = open(sys.argv[1], "rb").read()
    changed = sorted({(i // PAGE) * PAGE + BASE for i in range(SIZE) if img[i] != orig[i]})
    open(sys.argv[2], "wb").write(img)
    print(f"window {window_ms} ms at 0x{window:08X}, {len(code)} bytes; bl at 0x{SITE:08X} -> window"
          + ("" if window_ms == 1000 else "   ** TEST BUILD: emulator only, never flash **"))
    for p in changed:
        o = p - BASE
        need_erase = any(orig[i] != 0xFF and img[i] != orig[i] for i in range(o, o + PAGE))
        n = sum(1 for i in range(o, o + PAGE) if img[i] != orig[i])
        print(f"  page 0x{p:08X}: {n} bytes differ, {'ERASE + rewrite' if need_erase else 'program into blank flash only'}")
    print(f"{sys.argv[2]}: SHA-256 {hashlib.sha256(img).hexdigest()}")


if __name__ == "__main__":
    main()
