#!/usr/bin/env python3
"""Patch the C firmware V1.5D: Modbus 0x1519 = 0xA55A enters the STM32 ROM
bootloader (system memory 0x1FFFB000; CAN2 on the inverter CAN port), and
read-only diagnostics (diag.S): 0x1519 = 0xC000+i selects a memory window
(flash incl. the Seplos bootloader, ROM/option bytes, RAM, a register
snapshot) that FC04 0x8000+ reads; 0x1519 = 0xA55B seeds RAM/BKP and
resets, to see what survives the Seplos bootloader. peek.py is the PC side.

    python3 tools/c_rombl/patch.py "48200_APP_V1.5D[20251118].ehex" out.ehex [--bl-window BIN]

--bl-window BIN: also build in the boot-window installer (blwrite.S) for
this patched bootloader (tools/seplos_bl/patch.py output; it must differ
from firmware/seplos_bootloader.bin only in the window page 0x08001000 and
the code area from 0x08001C00). Host side: tools/seplos_bl/install.py.

Only this exact image is accepted (SHA-256 of its flash bytes below), and
the original instructions at the three hook points are checked before they
are replaced. The new code (rombl.S, assembled with arm-none-eabi-as/ld)
goes right after the image (0x08020AE8: the second scatter-load region
starts there but is zero-init, 0x08015EBC, and never reads it), so the hex
stays contiguous: UpdateBMS packs data bytes in file order and would not
notice an address gap.

Flash the result like any Seplos update (UpdateBMS, or
emulator/bridge/fake_updater.py). Trigger: FC10 0x1519 = 0xA55A, sent
like UpdateBMS's 0x55AA frame (see can_boot.py --enter).
"""
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

BASE = 0x08008000
END = 0x08020AE8
ENTRY = 0x08008151  # Intel HEX start record of the original
SHA256 = "e86f9a73e848c39a90ea8dace5366a699be2cb3b94a98acceaca006dca41a0eb"

# (address, original bytes, what it is)
SITE_A = (0x08012F66, bytes.fromhex("84f8f260b7e6"), "strb.w r6,[r4,#0xF2]; b.n 0x08012CDC")
SITE_TST = (0x08013DD4, bytes.fromhex("10f0010f"), "tst.w r0,#1")
SITE_B = (0x08013DEA, bytes.fromhex("a4f8fb50"), "strh.w r5,[r4,#0xFB]")
SITE_R = (0x080126EC, bytes.fromhex("022084f8f200"), "movs r0,#2; strb.w r0,[r4,#0xF2] (FC04 unknown group)")
RET = {"RET_A": 0x08012CDC, "RET_B_RESET": 0x08013DEE, "RET_B_CONT": 0x08013E0C, "RET_R": 0x080126F2}
# C V1.5D's StdPeriph flash routines (blwrite.S calls them).
BLW_CALLS = {"FLASH_UNLOCK": 0x0800C898, "FLASH_CLEARFLAG": 0x0800C7B0,
             "FLASH_ERASEPAGE": 0x0800C7BC, "FLASH_PROGRAMWORD": 0x0800C838}


def parse_hex(path):
    mem, upper = {}, 0
    for n, line in enumerate(open(path), 1):
        line = line.strip()
        if not line.startswith(":"):
            continue
        b = bytes.fromhex(line[1:])
        if sum(b) & 0xFF:
            sys.exit(f"{path}:{n}: bad checksum")
        cnt, addr, typ = b[0], (b[1] << 8) | b[2], b[3]
        data = b[4:4 + cnt]
        if typ == 0:
            for i, x in enumerate(data):
                mem[upper + addr + i] = x
        elif typ == 4:
            upper = int.from_bytes(data, "big") << 16
    if not mem:
        sys.exit(f"{path}: no data records")
    lo, hi = min(mem), max(mem) + 1
    if lo != BASE or len(mem) != hi - lo:
        sys.exit(f"{path}: not one contiguous image from 0x{BASE:08X}")
    return bytearray(mem[a] for a in range(lo, hi))


def write_hex(path, img, entry):
    rec = lambda typ, addr, data: ":" + (bytes([len(data), addr >> 8, addr & 0xFF, typ]) + data
                                         + bytes([(-sum(bytes([len(data), addr >> 8, addr & 0xFF, typ]) + data)) & 0xFF])).hex().upper()
    out, upper = [], None
    for off in range(0, len(img), 16):
        a = BASE + off
        if a >> 16 != upper:
            upper = a >> 16
            out.append(rec(4, 0, upper.to_bytes(2, "big")))
        out.append(rec(0, a & 0xFFFF, bytes(img[off:off + 16])))
    out.append(rec(5, 0, entry.to_bytes(4, "big")))
    out.append(rec(1, 0, b""))
    open(path, "w").write("\r\n".join(out) + "\r\n")


def b_w(src, dst):
    """Thumb-2 B.W (T4) at src to dst."""
    off = dst - (src + 4)
    if off & 1 or not -(1 << 24) <= off < (1 << 24):
        raise ValueError("branch out of range")
    s = (off >> 24) & 1
    i1, i2 = (off >> 23) & 1, (off >> 22) & 1
    j1, j2 = (~i1 ^ s) & 1, (~i2 ^ s) & 1
    hw1 = 0xF000 | (s << 10) | ((off >> 12) & 0x3FF)
    hw2 = 0x9000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7FF)
    return struct.pack("<HH", hw1, hw2)


def gen_inc():
    import diag_regs as D
    out = [f".equ {k}, 0x{getattr(D, k):08X}" for k in ("STATE", "SNAP", "SEED_LO", "SEED_HI", "SEED_STEP", "SEED_TAG", "BKP_TAG")]
    out += [f".equ NWIN, {len(D.WINDOWS)}", ".balign 4", "wtab:"]
    out += [f"    .word 0x{base:08X}, 0x{size:X}    @ {name}" for name, base, size in D.WINDOWS]
    out += ["regs:"] + [f"    .word 0x{a:08X}    @ {n}" for n, a in D.REGS] + ["    .word 0"]
    return "\n".join(out) + "\n"


BL_ORIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "firmware", "seplos_bootloader.bin")
BL_SHA256 = "6c90b8fa4a3366f29891f61cace1be68eebedb490a21182f71e2f1c3f21650d3"
BLW_PAGE, BLW_CODE = 0x08001000, 0x08001C00


def fnv(data, h=0x811C9DC5):
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def gen_blw(d, bl_window):
    """blw_gen.inc and the three images for blwrite.S (BLW_PRESENT 0 without
    --bl-window)."""
    if not bl_window:
        open(os.path.join(d, "blw_gen.inc"), "w").write(
            ".equ BLW_PRESENT, 0\n.equ BLW_PAGE, 0\n.equ BLW_CODE, 0\n.equ BLW_CODE_LEN, 4\n.equ BLW_REST_HASH, 0\n")
        return None
    orig = open(BL_ORIG, "rb").read()
    new = open(bl_window, "rb").read()
    if hashlib.sha256(orig).hexdigest() != BL_SHA256 or len(new) != 0x8000:
        sys.exit("firmware/seplos_bootloader.bin or the --bl-window image is not what this was written for")
    po, co = BLW_PAGE - 0x08000000, BLW_CODE - 0x08000000
    end = co + len(new[co:co + 0x400].rstrip(b"\xff"))
    end = co + ((end - co + 3) & ~3)
    outside = [i for i in range(0x8000) if new[i] != orig[i] and not (po <= i < po + 0x800 or co <= i < end)]
    if outside or any(b != 0xFF for b in orig[co:end]) or end == co:
        sys.exit("--bl-window image changes more than the window page and the code area")
    open(os.path.join(d, "blw_new_page.bin"), "wb").write(new[po:po + 0x800])
    open(os.path.join(d, "blw_orig_page.bin"), "wb").write(orig[po:po + 0x800])
    open(os.path.join(d, "blw_code.bin"), "wb").write(new[co:end])
    rest = fnv(orig[end:], fnv(orig[po + 0x800:co], fnv(orig[:po])))
    open(os.path.join(d, "blw_gen.inc"), "w").write(
        f".equ BLW_PRESENT, 1\n.equ BLW_PAGE, 0x{BLW_PAGE:08X}\n.equ BLW_CODE, 0x{BLW_CODE:08X}\n"
        f".equ BLW_CODE_LEN, {end - co}\n.equ BLW_REST_HASH, 0x{rest:08X}\n")
    return {"new_sha": hashlib.sha256(new).hexdigest(), "code_len": end - co, "rest": rest}


def assemble(at, bl_window=None):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    with tempfile.TemporaryDirectory() as d:
        open(os.path.join(d, "diag_gen.inc"), "w").write(gen_inc())
        blw = gen_blw(d, bl_window)
        objs = []
        for name in ("rombl", "diag", "blwrite"):
            o = os.path.join(d, name + ".o")
            subprocess.run(["arm-none-eabi-as", "-mcpu=cortex-m3", "-mthumb", "-I", d, "-o", o,
                            os.path.join(here, name + ".S")], check=True)
            objs.append(o)
        elf = os.path.join(d, "r.elf")
        syms = [f"--defsym={k}=0x{v | 1:08X}" for k, v in {**RET, **BLW_CALLS}.items()]
        # ld warns "Forcing branch to absolute symbol in Thumb mode" for the
        # RET_* branches: intended (they are Thumb code in the C image).
        ld = subprocess.run(["arm-none-eabi-ld", f"-Ttext=0x{at:08X}", "-e", "hook_a", *syms, "-o", elf, *objs],
                            capture_output=True, text=True)
        for line in ld.stderr.splitlines():
            if "Forcing branch to absolute symbol" not in line:
                print(line, file=sys.stderr)
        ld.check_returncode()
        nm = subprocess.run(["arm-none-eabi-nm", elf], check=True, capture_output=True, text=True).stdout
        addr = {l.split()[2]: int(l.split()[0], 16) for l in nm.splitlines() if len(l.split()) == 3}
        binf = os.path.join(d, "r.bin")
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "-j", ".text", elf, binf], check=True)
        dis = subprocess.run(["arm-none-eabi-objdump", "-d", elf], check=True, capture_output=True, text=True).stdout
        return open(binf, "rb").read(), addr, dis, blw


def main():
    args = sys.argv[1:]
    bl_window = None
    if "--bl-window" in args:
        i = args.index("--bl-window")
        bl_window = args[i + 1]
        del args[i:i + 2]
    if len(args) != 2:
        sys.exit(__doc__)
    sys.argv[1:] = args
    img = parse_hex(sys.argv[1])
    if hashlib.sha256(img).hexdigest() != SHA256 or BASE + len(img) != END:
        sys.exit("not the V1.5D[20251118] image this patch was written for")
    for a, orig, what in (SITE_A, SITE_TST, SITE_B, SITE_R):
        if img[a - BASE:a - BASE + len(orig)] != orig:
            sys.exit(f"0x{a:08X}: expected {what}")
    code, addr, dis, blw = assemble(END, bl_window)
    hook_a, hook_b, hook_r = addr["hook_a"], addr["hook_b"], addr["hook_r"]
    for name, a in (("hook_a", hook_a), ("hook_b", hook_b), ("hook_r", hook_r)):
        if a & 1 or not END <= a < END + len(code):
            sys.exit(f"{name} at 0x{a:08X}?")
    for k, v in {**RET, **(BLW_CALLS if blw else {})}.items():  # the linker resolved the targets
        if f"{v:x} " not in dis and f"0x{v:x}" not in dis and f"{v:x} <" not in dis:
            sys.exit(f"{k} 0x{v:08X} not referenced in the assembled code")
    img[SITE_A[0] - BASE:SITE_A[0] - BASE + 6] = b_w(SITE_A[0], hook_a) + bytes.fromhex("00bf")  # + nop
    img[SITE_TST[0] - BASE:SITE_TST[0] - BASE + 4] = bytes.fromhex("10f0070f")  # tst.w r0,#7
    img[SITE_B[0] - BASE:SITE_B[0] - BASE + 4] = b_w(SITE_B[0], hook_b)
    img[SITE_R[0] - BASE:SITE_R[0] - BASE + 6] = b_w(SITE_R[0], hook_r) + bytes.fromhex("00bf")  # + nop
    img += code
    img += b"\xFF" * (-len(img) % 4)
    write_hex(sys.argv[2], img, ENTRY)
    print(f"hook_a 0x{hook_a:08X}, hook_b 0x{hook_b:08X}, hook_r 0x{hook_r:08X}, {len(code)} bytes of new code")
    print(f"{sys.argv[2]}: 0x{BASE:08X}..0x{BASE + len(img):08X}, flash SHA-256 {hashlib.sha256(img).hexdigest()}")
    if blw:
        print(f"boot-window installer: bootloader after install SHA-256 {blw['new_sha']}, "
              f"code {blw['code_len']} bytes, untouched-part hash 0x{blw['rest']:08X}")


if __name__ == "__main__":
    main()
