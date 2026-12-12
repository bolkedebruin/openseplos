#!/usr/bin/env python3
"""The OpenSeplos bootloader's images (bootloader/DESIGN.md). stdlib +
arm-none-eabi-objcopy/nm. Formats as bootimage (the Rust crate is the
reference; `cargo run -p bootimage --example inspect` checks any file this
writes).

    osbl.py build [--out DIR]
        cargo-builds stage 0 and the bootloader for both slots, checks the
        ELFs (addresses, sizes, no panic path in stage 0, RAM inside the
        Seplos bootloader's 0x20000000-0x2000197F) and writes
        DIR/stage0.bin, DIR/slot_a.bin, DIR/slot_b.bin (image + 32-byte
        trailer: the files the update channel sends) and the ELFs.
        Default DIR: target/osbl.

    osbl.py region --out region.bin [--dir DIR] [--slots a|ab|none] [--no-stage0]
                   [--pack-addr N] [--window-bin BIN] [--keep-window]
        The 32 KB bootloader region, as the zero-erase install leaves it:
        the boot-window bootloader (tools/seplos_bl/patch.py output, SHA
        ece138ee..., made here from firmware/seplos_bootloader.bin unless
        --window-bin), its bcc and pop zeroed (--keep-window: not), stage 0,
        slot A committed with seq 1 (and B with seq 2 for --slots ab), the
        pack address in each record page's log.

    osbl.py flash --region region.bin --app APP --out flash.bin
                  [--marker osbl|boot|erased|osbl+boot]
        A whole 256 KB flash file (seplos_emu --flash-file): the region,
        the application (ELF, Intel HEX or .ehex) at 0x08008000 and the
        marker page: osbl = word 0 zeroed low half (0x424F0000, the
        installed state) + the AppRecord; boot = "BOOT" only (Seplos);
        erased = blank (download mode asked for); osbl+boot = "BOOT" +
        AppRecord (install step s5 done, s6 not).

    osbl.py install-ops [--dir DIR] [--pack-addr N] [--json F] [--stock]
        The zero-erase install as an ordered list of half-word programs
        (address, value), from the boot-window bootloader (--stock: from
        the stock Seplos bootloader, firmware/seplos_bootloader.bin) to the
        installed state: what the installer image writes
        (bootimage::install, the reference), and what `states` walks.

    osbl.py states --app APP --out-dir D [--partial] [--stock]
        One flash file per install step boundary (and, with --partial, the
        zero-writes on the boot path half done in every bit pattern
        class), for booting each in the emulator.

    osbl.py pack [--out DIR] [--no-build] [--normal-elf E --installer-elf E] [--board B]
        The installer pack for other owners (tools/install_openseplos.py):
        builds the normal image and the installer image (cargo build-fw
        --release, and with --features stage0-install; env without
        DEFMT_LOG), the bootloader (build), and writes DIR (default
        target/openseplos-installer/): both .ehex images, slot_a.bin,
        slot_b.bin, stage0.bin, the driver and blupdate.py, the ELFs (elf/,
        for the log), manifest.json, README.md and SHA256SUMS. The images
        are named openseplos[-installer]-<version>-<build>[-v10]; the version
        (Cargo.toml) and the bootloader's are in manifest.json and at the
        top of README.md. --board "48200 V10" / "48100" builds (or names,
        with --no-build) that board's images (--features v10 /
        board-48100, src/board.rs); the default is "48200 V11". No Seplos
        bytes: the installer identifies the Seplos bootloader by CRC and
        patches it on the pack.
"""
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
FLASH_BASE, FLASH_SIZE, PAGE = 0x08000000, 0x40000, 0x800
REGION_SIZE = 0x8000
WINDOW_SHA = "ece138eef80fa2903fcd7fbd6e0c6b0ecf4931547f660ff56c6ff97f538a1a89"
WINDOW_BCC, WINDOW_POP = 0x08001C20, 0x08001C26
BCC_ORIG, POP_ORIG = 0xD3F3, 0xBD10
STAGE0, STAGE0_END = 0x08001C2C, 0x08002000
SLOT = {"a": 0x08002000, "b": 0x08004800}
RECORD = {"a": 0x08007000, "b": 0x08007800}
SLOT_SIZE = 10 * 1024
APP_BASE, APP_END = 0x08008000, 0x0803D000
MARKER, APP_RECORD = 0x0803D000, 0x0803D020
BOOT = 0x424F4F54
BOARD_ID = 0x04184820
REC_TRIAL, REC_CONFIRM, REC_PACK_LOG = 0x20, 0x22, 0x40
BL_RAM_END = 0x20001980
TRIPLE = "thumbv7m-none-eabi"


def crc32(b):
    return zlib.crc32(b) & 0xFFFFFFFF


def trailer(kind, length, crc, flags, base):
    """bootimage::app::Trailer (kind 1 app, 2 bootloader)."""
    b = struct.pack("<IHBBIIIII", 0x5254534F, 1, kind, 0, length, crc, BOARD_ID, flags, base)
    return b + struct.pack("<I", crc32(b))


def commit(slot_idx, seq, length, crc, version):
    """bootimage::slot::SlotCommit."""
    b = struct.pack("<IHBBIIIII", 0x4342534F, 1, slot_idx, 0, seq, length, crc, BOARD_ID, version)
    return b + struct.pack("<I", crc32(b))


def app_record(source, length, crc, flags):
    """bootimage::app::AppRecord (source 1 trailer, 2 written, 3 installer)."""
    b = struct.pack("<IHBBIIIII", 0x5041534F, 1, source, 0, length, crc, BOARD_ID, flags, 0xFFFFFFFF)
    return b + struct.pack("<I", crc32(b))


def crc8(b):
    c = 0
    for x in b:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def pack_entry(addr):
    """bootimage::pack::encode: [0x5A, addr, !addr, CRC-8/SMBUS of the three]."""
    e = bytes([0x5A, addr, addr ^ 0xFF])
    return e + bytes([crc8(e)])


def parse_trailer(b):
    if len(b) != 32 or struct.unpack_from("<I", b)[0] != 0x5254534F:
        return None
    if crc32(b[:28]) != struct.unpack_from("<I", b, 28)[0]:
        raise SystemExit("trailer magic present but damaged")
    _, _, kind, _, length, crc, board, flags, base = struct.unpack_from("<IHBBIIIII", b)
    return dict(kind=kind, len=length, crc=crc, board=board, flags=flags, base=base)


def run(*cmd, **kw):
    return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout


def symbols(elf):
    out = {}
    for line in run("arm-none-eabi-nm", elf).splitlines():
        p = line.split()
        if len(p) == 3:
            out[p[2]] = int(p[0], 16)
    return out


def sections(elf):
    """name -> (vma, lma, size) of the allocated sections."""
    out = {}
    for line in run("arm-none-eabi-objdump", "-h", elf).splitlines():
        p = line.split()
        if len(p) >= 6 and p[0].isdigit():
            out[p[1]] = (int(p[3], 16), int(p[4], 16), int(p[2], 16))
    return out


def flat(elf):
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, "x.bin")
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, f], check=True)
        return open(f, "rb").read()


def cargo_build(features=()):
    cmd = ["cargo", "build", "-p", "openseplos-bl", "--release", "--target", TRIPLE]
    if features:
        cmd += ["--features", ",".join(features)]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stderr)
        raise SystemExit("cargo build failed")
    return os.path.join(ROOT, "target", TRIPLE, "release")


def check_stage0(elf):
    sec, sym = sections(elf), symbols(elf)
    text = sec[".text"]
    if text[0] != STAGE0 or text[0] + text[2] > STAGE0_END:
        raise SystemExit(f"stage 0 .text at 0x{text[0]:08X}+{text[2]}: not inside 0x{STAGE0:08X}-0x{STAGE0_END:08X}")
    for s in (".data", ".bss"):
        if sec.get(s, (0, 0, 0))[2]:
            raise SystemExit(f"stage 0 has a {s} section")
    bad = [n for n in sym if "panic" in n or "unwind" in n]
    if bad:
        raise SystemExit(f"stage 0 links a panic path: {bad[:3]}")
    if sym.get("stage0_entry", 0) & ~1 != STAGE0:
        raise SystemExit("stage0_entry is not at 0x08001C2C")
    return text[2]


def check_slot(elf, slot):
    sec, sym = sections(elf), symbols(elf)
    base = SLOT[slot]
    if sec[".vector_table"][0] != base:
        raise SystemExit(f"slot {slot}: vector table at 0x{sec['.vector_table'][0]:08X}, not 0x{base:08X}")
    if sym.get("OSBL_HEADER") != base + 0x40:
        raise SystemExit(f"slot {slot}: header not at +0x40")
    for name, (vma, lma, size) in sec.items():
        if name in (".data", ".bss") and size and not (0x20000000 <= vma and vma + size <= BL_RAM_END):
            raise SystemExit(f"slot {slot}: {name} 0x{vma:08X}+{size} outside the Seplos bootloader's RAM")
    if sym.get("_stack_top") != BL_RAM_END:
        raise SystemExit(f"slot {slot}: stack top 0x{sym.get('_stack_top', 0):08X}")
    img = flat(elf)
    if len(img) % 4:
        img += b"\xFF" * (-len(img) % 4)
    if len(img) + 32 > SLOT_SIZE:
        raise SystemExit(f"slot {slot}: {len(img)} bytes + trailer > {SLOT_SIZE}")
    sp, reset = struct.unpack_from("<II", img)
    if sp != BL_RAM_END or not (reset & 1 and base + 0x60 <= reset - 1 < base + len(img)):
        raise SystemExit(f"slot {slot}: vectors SP 0x{sp:08X} reset 0x{reset:08X}")
    version = struct.unpack_from("<I", img, 0x40 + 16)[0]
    return img, version


def build(out):
    os.makedirs(out, exist_ok=True)
    rel = cargo_build()
    s0 = os.path.join(rel, "stage0")
    n = check_stage0(s0)
    code = flat(s0)
    open(os.path.join(out, "stage0.bin"), "wb").write(code)
    open(os.path.join(out, "stage0.elf"), "wb").write(open(s0, "rb").read())
    report = [f"stage0: {n} of {STAGE0_END - STAGE0} bytes at 0x{STAGE0:08X}, SHA-256 {hashlib.sha256(code).hexdigest()[:16]}"]
    for slot, feats in (("a", ()), ("b", ("slot-b",))):
        rel = cargo_build(feats)
        elf = os.path.join(rel, "openseplos-bl")
        img, version = check_slot(elf, slot)
        t = trailer(2, len(img), crc32(img), 0, SLOT[slot])
        open(os.path.join(out, f"slot_{slot}.bin"), "wb").write(img + t)
        open(os.path.join(out, f"slot_{slot}.elf"), "wb").write(open(elf, "rb").read())
        report.append(f"slot {slot}: {len(img)} + 32 of {SLOT_SIZE} bytes at 0x{SLOT[slot]:08X}, "
                      f"version 0x{version:06X}, CRC-32 0x{crc32(img):08X}")
    print("\n".join(report))


def slot_file(d, slot):
    b = open(os.path.join(d, f"slot_{slot}.bin"), "rb").read()
    t = parse_trailer(b[-32:])
    if not t or t["kind"] != 2 or t["base"] != SLOT[slot] or t["len"] != len(b) - 32 or crc32(b[:-32]) != t["crc"]:
        raise SystemExit(f"slot_{slot}.bin: no valid bootloader trailer for slot {slot}")
    return b, t


def window_image(path=None):
    if path:
        img = open(path, "rb").read()
    else:
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "w.bin")
            run(sys.executable, os.path.join(ROOT, "tools", "seplos_bl", "patch.py"),
                os.path.join(ROOT, "firmware", "seplos_bootloader.bin"), p)
            img = open(p, "rb").read()
    if hashlib.sha256(img).hexdigest() != WINDOW_SHA:
        raise SystemExit("not the boot-window bootloader (SHA ece138ee...)")
    return bytearray(img)


def hw_at(img, addr, base=FLASH_BASE):
    return struct.unpack_from("<H", img, addr - base)[0]


def put(img, addr, data, base=FLASH_BASE):
    o = addr - base
    img[o:o + len(data)] = data


# The landing pad in the erased gap before the window (0x08001A2C-0x08001BFF):
# a half-done zero-write of the window's bcc (0xD3F3) can leave a bne/bcc
# taken backwards to any of 0x08001B24 + 2*s (s a subset of 0x73's bits),
# all in 0x08001B24-0x08001BEA. A nop sled from there runs into the
# window's own exit: bl 0x080002A8 (the marker check and jump), then the
# window's pop (0x08001C26).
PAD = 0x08001B24
PAD_BL = 0x08001BF8


def thumb_bl(src, dst):
    off = dst - (src + 4)
    s = (off >> 24) & 1
    i1, i2 = (off >> 23) & 1, (off >> 22) & 1
    j1, j2 = (~i1 ^ s) & 1, (~i2 ^ s) & 1
    return struct.pack("<HH", 0xF000 | (s << 10) | ((off >> 12) & 0x3FF), 0xD000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7FF))


def landing_pad():
    sled = b"\x00\xBF" * ((PAD_BL - PAD) // 2)
    b_pop = struct.pack("<H", 0xE000 | (((WINDOW_POP - (PAD_BL + 4 + 4)) >> 1) & 0x7FF))
    return sled + thumb_bl(PAD_BL, 0x080002A8) + b_pop


def install_ops(d, pack_addr=0, slots="a"):
    """The zero-erase install: [(step, addr, halfword)] in order."""
    ops = []

    def prog(step, addr, data):
        if len(data) % 2:
            data = data + b"\xFF"
        for k in range(0, len(data), 2):
            v = data[k] | data[k + 1] << 8
            if v != 0xFFFF:
                ops.append((step, addr + k, v))

    prog("s1 landing pad", PAD, landing_pad())
    prog("s1 stage 0", STAGE0, open(os.path.join(d, "stage0.bin"), "rb").read())
    for k, s in enumerate(slots):
        b, t = slot_file(d, s)
        version = struct.unpack_from("<I", b, 0x40 + 16)[0]
        prog(f"s2 slot {s} image", SLOT[s], b)
        prog(f"s2 slot {s} pack log", RECORD[s] + REC_PACK_LOG, pack_entry(pack_addr))
        prog(f"s2 slot {s} commit", RECORD[s], commit(k, k + 1, t["len"], t["crc"], version))
    ops.append(("s3 window bcc", WINDOW_BCC, 0x0000))
    ops.append(("s4 window pop", WINDOW_POP, 0x0000))
    return ops


# The stock variant (bootimage::install, the reference): the trampoline
# where the slide through the zeroed data arrives, the window written with
# its bcc and pop zeroed, the data behind the Seplos download loop and its
# closing branch zeroed.
STOCK_SHA = "6c90b8fa4a3366f29891f61cace1be68eebedb490a21182f71e2f1c3f21650d3"
WINDOW = 0x08001C00
TRAMPOLINE = 0x08001A2C
STOCK_DATA, STOCK_DATA_END = 0x080017C4, 0x080019DC
LOOP_BRANCH = 0x080017BE


def trampoline():
    t = TRAMPOLINE
    a = thumb_bl(t, WINDOW)
    b = thumb_bl(t + 6, 0x08000580)
    c = thumb_bl(t + 12, 0x08001714)
    d = thumb_bl(t + 16, 0x08000390)
    return a + struct.pack("<H", 0x4804) + b + struct.pack("<H", 0x4803) + c + d + struct.pack("<HHI", 0xE7F6, 0xBF00, 0x2000002C)


def stock_image():
    img = open(os.path.join(ROOT, "firmware", "seplos_bootloader.bin"), "rb").read()
    if hashlib.sha256(img).hexdigest() != STOCK_SHA:
        raise SystemExit("firmware/seplos_bootloader.bin is not the stock Seplos bootloader")
    return bytearray(img)


def stock_install_ops(d, pack_addr=0):
    """The install from the stock Seplos bootloader: [(step, addr, halfword)]."""
    stock = stock_image()
    win = window_image(None)
    ops = []

    def prog(step, addr, data):
        if len(data) % 2:
            data = data + b"\xFF"
        for k in range(0, len(data), 2):
            v = data[k] | data[k + 1] << 8
            if v != 0xFFFF:
                ops.append((step, addr + k, v))

    window = bytearray(win[WINDOW - FLASH_BASE:STAGE0 - FLASH_BASE])
    window[WINDOW_BCC - WINDOW:WINDOW_BCC - WINDOW + 2] = b"\0\0"
    window[WINDOW_POP - WINDOW:WINDOW_POP - WINDOW + 2] = b"\0\0"
    prog("s1 landing pad", PAD, landing_pad())
    prog("s1 trampoline", TRAMPOLINE, trampoline())
    prog("s1 window", WINDOW, bytes(window))
    prog("s1 stage 0", STAGE0, open(os.path.join(d, "stage0.bin"), "rb").read())
    b, t = slot_file(d, "a")
    version = struct.unpack_from("<I", b, 0x40 + 16)[0]
    prog("s2 slot a image", SLOT["a"], b)
    prog("s2 slot a pack log", RECORD["a"] + REC_PACK_LOG, pack_entry(pack_addr))
    prog("s2 slot a commit", RECORD["a"], commit(0, 1, t["len"], t["crc"], version))
    for a in range(STOCK_DATA, STOCK_DATA_END, 2):
        if hw_at(stock, a):
            ops.append(("s7 stock data", a, 0))
    ops.append(("s8 loop branch", LOOP_BRANCH, 0))
    return ops


def region(args):
    d = args.get("--dir", os.path.join(ROOT, "target", "osbl"))
    img = window_image(args.get("--window-bin"))
    if hw_at(img, WINDOW_BCC) != BCC_ORIG or hw_at(img, WINDOW_POP) != POP_ORIG:
        raise SystemExit("window code not as expected")
    slots = args.get("--slots", "a")
    slots = "" if slots == "none" else slots
    for step, addr, v in install_ops(d, int(args.get("--pack-addr", "0"), 0), slots):
        if step.startswith("s1") and "--no-stage0" in args:
            continue
        if step.startswith(("s3", "s4")) and "--keep-window" in args:
            continue
        put(img, addr, struct.pack("<H", v))
    open(args["--out"], "wb").write(img)
    print(f"{args['--out']}: SHA-256 {hashlib.sha256(img).hexdigest()}")


def parse_hex(path):
    mem, base = {}, 0
    for line in open(path, encoding="ascii", errors="replace"):
        line = line.strip()
        if not line.startswith(":"):
            continue
        b = bytes.fromhex(line[1:])
        n, addr, typ, data = b[0], int.from_bytes(b[1:3], "big"), b[3], b[4:4 + b[0]]
        if typ == 0:
            for i, x in enumerate(data):
                mem[base + addr + i] = x
        elif typ == 4:
            base = int.from_bytes(data, "big") << 16
        elif typ == 2:
            base = int.from_bytes(data, "big") << 4
    return mem


def app_image(path):
    """The application's bytes from 0x08008000 (ELF via objcopy, else hex)."""
    head = open(path, "rb").read(4)
    if head == b"\x7fELF":
        return flat(path)
    mem = parse_hex(path)
    lo, hi = min(mem), max(mem) + 1
    if lo != APP_BASE:
        raise SystemExit(f"{path}: starts at 0x{lo:08X}")
    img = bytearray(b"\xFF" * (hi - lo))
    for a, x in mem.items():
        img[a - lo] = x
    return bytes(img)


def record_for(app):
    """The AppRecord an installer writes for an application in flash."""
    t = parse_trailer(app[-32:]) if len(app) > 64 else None
    if t:
        if t["kind"] != 1 or t["base"] != APP_BASE or t["len"] != len(app) - 32 or crc32(app[:-32]) != t["crc"]:
            raise SystemExit("application trailer does not match the image")
        return app_record(1, t["len"], t["crc"], t["flags"])
    return app_record(3, len(app), crc32(app), 0)


def flash(args):
    reg = open(args["--region"], "rb").read()
    app = app_image(args["--app"])
    img = bytearray(b"\xFF" * FLASH_SIZE)
    img[:REGION_SIZE] = reg
    put(img, APP_BASE, app)
    marker = args.get("--marker", "osbl")
    if marker in ("boot", "osbl+boot"):
        put(img, MARKER, struct.pack("<I", BOOT))
    if marker == "osbl":
        put(img, MARKER, struct.pack("<I", 0x424F0000))
    if marker in ("osbl", "osbl+boot"):
        put(img, APP_RECORD, record_for(app))
    open(args["--out"], "wb").write(img)
    print(f"{args['--out']}: app {len(app)} bytes, marker {marker}")


def states(args):
    """Flash files for every step boundary of the zero-erase install."""
    d = args.get("--dir", os.path.join(ROOT, "target", "osbl"))
    out = args["--out-dir"]
    os.makedirs(out, exist_ok=True)
    app = app_image(args["--app"])
    base = bytearray(b"\xFF" * FLASH_SIZE)
    stock = "--stock" in args
    base[:REGION_SIZE] = stock_image() if stock else window_image(args.get("--window-bin"))
    put(base, APP_BASE, app)
    put(base, MARKER, struct.pack("<I", BOOT))
    ops = (stock_install_ops if stock else install_ops)(d, int(args.get("--pack-addr", "0"), 0))
    rec = record_for(app)
    for k in range(0, len(rec), 2):
        ops.append(("s5 app record", APP_RECORD + k, rec[k] | rec[k + 1] << 8))
    ops.append(("s6 marker switch", MARKER, 0x0000))
    cur, files, prev = bytearray(base), [], None
    marks = {}
    for i, (step, addr, v) in enumerate(ops):
        if step != prev:
            marks[f"{i:05d}_before_{step.replace(' ', '_')}"] = bytes(cur)
            prev = step
        old = hw_at(cur, addr)
        if not (old == 0xFFFF or v == 0):
            raise SystemExit(f"op {i} {step}: 0x{v:04X} over 0x{old:04X} at 0x{addr:08X} (not allowed)")
        put(cur, addr, struct.pack("<H", v))
    marks[f"{len(ops):05d}_installed"] = bytes(cur)
    if "--partial" in args:
        # The zero-writes half done: every subset of the 1-bits of the
        # half-word still set is a possible result. Write the distinct
        # instructions (bcc: 2^11, pop: 2^7, BOOT low half: 2^9 values).
        for step, addr in ((("s8", LOOP_BRANCH), ("s6", MARKER)) if stock else
                           (("s3", WINDOW_BCC), ("s4", WINDOW_POP), ("s6", MARKER))):
            pre = marks[[k for k in marks if f"before_{step}" in k][0]]
            orig = hw_at(pre, addr)
            bits = [b for b in range(16) if orig >> b & 1]
            for m in range(1, 1 << len(bits)):
                v = orig
                for j, b in enumerate(bits):
                    if m >> j & 1:
                        v &= ~(1 << b)
                if v == 0:
                    continue
                img = bytearray(pre)
                put(img, addr, struct.pack("<H", v))
                marks[f"partial_{step}_{v:04x}"] = bytes(img)
    for name, data in marks.items():
        p = os.path.join(out, name + ".bin")
        open(p, "wb").write(data)
        files.append(p)
    json.dump([[s, a, v] for s, a, v in ops], open(os.path.join(out, "ops.json"), "w"))
    print(f"{len(ops)} half-word programs; {len(files)} flash files in {out}")


def git_build_id():
    """build.rs's FW_BUILD_ID: the short commit, '+' for a changed tree."""
    rev = subprocess.run(["git", "rev-parse", "--short=7", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "diff", "--quiet", "HEAD", "--", "src", "Cargo.toml", "memory.x"], cwd=ROOT).returncode != 0
    return (rev or "nogit") + ("+" if dirty else "")


def fw_version():
    """The `openseplos` package version in Cargo.toml (the firmware's
    FW_VERSION_STR): the one source of the version."""
    import re
    text = open(os.path.join(ROOT, "Cargo.toml")).read()
    pkg = text[text.index("[package]"):]
    m = re.search(r'^version\s*=\s*"([^"]+)"', pkg, re.M)
    if not m:
        raise SystemExit("Cargo.toml: no [package] version")
    return m.group(1)


def build_fw(features=()):
    env = {k: v for k, v in os.environ.items() if k != "DEFMT_LOG"}
    cmd = ["cargo", "build-fw", "--release"] + (["--features", ",".join(features)] if features else [])
    r = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stderr)
        raise SystemExit("cargo build-fw failed")
    return os.path.join(ROOT, "target", "thumbv7m-none-eabi", "release", "openseplos")


def pack(args):
    """The installer pack (module docs)."""
    import shutil
    out = args.get("--out", os.path.join(ROOT, "target", "openseplos-installer"))
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(os.path.join(out, "elf"))
    build_id = git_build_id()
    if build_id.endswith("+"):
        print("WARNING: the tree has changes: the images are not a commit's (build id with '+')")
    version = fw_version()
    elfs = {}
    board = args.get("--board", "48200 V11")
    feature = {"48200 V11": (), "48200 V10": ("v10",), "48100": ("board-48100",)}
    if board not in feature:
        raise SystemExit(f"--board {board!r}: one of {', '.join(map(repr, feature))} (src/board.rs)")
    v10 = feature[board]
    tag = f"{version}-{build_id}" + {"48200 V11": "", "48200 V10": "-v10", "48100": "-48100"}[board]
    for name, feats, opt in (("normal", v10, "--normal-elf"), ("installer", ("stage0-install",) + v10, "--installer-elf")):
        if opt in args:
            src = args[opt]
        elif "--no-build" in args:
            raise SystemExit(f"--no-build needs {opt}")
        else:
            src = build_fw(feats)
        dst = os.path.join(out, "elf", f"openseplos{'-installer' if name == 'installer' else ''}-{tag}.elf")
        shutil.copyfile(src, dst)
        elfs[name] = dst
    mk = os.path.join(ROOT, "tools", "mkimage.py")
    images = {}
    for name, extra in (("normal", []), ("installer", ["--installer"])):
        img = os.path.join(out, f"openseplos{'-installer' if name == 'installer' else ''}-{tag}.ehex")
        r = subprocess.run([sys.executable, mk, elfs[name], img] + extra, capture_output=True, text=True)
        if r.returncode:
            sys.stderr.write(r.stdout + r.stderr)
            raise SystemExit(f"mkimage ({name}) failed")
        images[name] = img
    bl = os.path.join(ROOT, "target", "osbl")
    if "--no-build" not in args:
        build(bl)
    for f in ("slot_a.bin", "slot_b.bin", "stage0.bin"):
        shutil.copyfile(os.path.join(bl, f), os.path.join(out, f))
    for f in ("slot_a.elf", "slot_b.elf", "stage0.elf"):
        shutil.copyfile(os.path.join(bl, f), os.path.join(out, "elf", f))
    for f in ("install_openseplos.py", "blupdate.py"):
        shutil.copyfile(os.path.join(ROOT, "tools", f), os.path.join(out, f))
    s0 = open(os.path.join(out, "stage0.bin"), "rb").read()
    ver = lambda f: struct.unpack_from("<I", open(os.path.join(out, f), "rb").read(), 0x40 + 16)[0]
    bl_version = f"{ver('slot_a.bin') >> 16}.{ver('slot_a.bin') >> 8 & 0xFF}.{ver('slot_a.bin') & 0xFF}"
    readme = open(os.path.join(HERE, "pack_readme.md")).read()
    title, rest = readme.split("\n", 1)
    open(os.path.join(out, "README.md"), "w").write(
        f"{title}\n\nOpenSeplos {version} (build {build_id}), OpenSeplos bootloader {bl_version}, "
        f"for the {board} board.\n{rest}")
    manifest = {"version": version, "build": build_id, "board": board,
                "normal": os.path.basename(images["normal"]),
                "installer": os.path.basename(images["installer"]),
                "stage0": {"len": len(s0), "crc32": f"{crc32(s0):08X}"},
                "bootloader_version": bl_version,
                "made": __import__("time").strftime("%Y-%m-%d")}
    json.dump(manifest, open(os.path.join(out, "manifest.json"), "w"), indent=1)
    sums = []
    for root, _, files in os.walk(out):
        for f in sorted(files):
            p = os.path.join(root, f)
            sums.append(f"{hashlib.sha256(open(p, 'rb').read()).hexdigest()}  {os.path.relpath(p, out)}")
    open(os.path.join(out, "SHA256SUMS"), "w").write("\n".join(sorted(sums, key=lambda l: l[66:])) + "\n")
    for p in sorted(os.listdir(out)):
        print(f"  {p}")
    print(f"{out}: the installer pack, OpenSeplos {version} (build {build_id}), bootloader {bl_version}")


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    cmd, rest = a[0], a[1:]
    args = {}
    i = 0
    while i < len(rest):
        if rest[i].startswith("--") and i + 1 < len(rest) and not rest[i + 1].startswith("--"):
            args[rest[i]] = rest[i + 1]
            i += 2
        else:
            args[rest[i]] = True
            i += 1
    if cmd == "build":
        build(args.get("--out", os.path.join(ROOT, "target", "osbl")))
    elif cmd == "region":
        region(args)
    elif cmd == "flash":
        flash(args)
    elif cmd == "install-ops":
        ops = (stock_install_ops if "--stock" in args else install_ops)(
            args.get("--dir", os.path.join(ROOT, "target", "osbl")), int(args.get("--pack-addr", "0"), 0))
        if "--json" in args:
            json.dump([[s, a, v] for s, a, v in ops], open(args["--json"], "w"))
        steps = {}
        for s, _, _ in ops:
            steps[s] = steps.get(s, 0) + 1
        for s, n in steps.items():
            print(f"{s}: {n} half-words")
    elif cmd == "states":
        states(args)
    elif cmd == "pack":
        pack(args)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
