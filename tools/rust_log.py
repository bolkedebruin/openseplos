#!/usr/bin/env python3
"""Read the Rust firmware's log and crash record over Modbus (src/platform/debug_log.rs,
src/platform/crash.rs): FC04 0x8000 header, 0x9000 ring. stdlib only (+ defmt-print to
decode).

    rust_log.py --serial /dev/ttyUSB0                       # header + crash record
    rust_log.py --serial /dev/ttyUSB0 --elf openseplos      # + the whole ring, decoded
    rust_log.py --serial /dev/ttyUSB0 --elf openseplos -f   # then follow new lines
    rust_log.py --tcp 9900 ...                              # emulator (emu_bridge --bridge)
    --raw FILE: also write the ring bytes (defmt frames) to FILE
    --baud 115200: a pack's UART4 at 115200 (0xA008); --addr N: a pack in a
    bank (its bank address 1-16; `osettings.py --scan` lists them)

The ELF must be the one of the running build: the header's build id
(git commit, '+' = changed tree) is printed for that, after the version
(FC04 0xA00C, since 2.0.0): "OpenSeplos 2.0.0 (build a2ccc70)". Reading never removes
anything; batlog can keep polling, but stop it for a serial port it holds.
"""
import os
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "c_rombl"))
import peek  # noqa: E402

HEADER_WORDS = 50
RING_WORD = 0x1000  # 0x9000 - 0x8000
KINDS = {0: None, 1: "panic", 2: "HardFault", 3: "unhandled interrupt"}
CSR = [(31, "low power"), (30, "window watchdog"), (29, "independent watchdog"),
       (28, "software"), (27, "power-on"), (26, "NRST pin")]


def header(b):
    raw = b.read(0, HEADER_WORDS)
    w = struct.unpack(f">{HEADER_WORDS}H", raw)
    u32 = lambda i: (w[i] << 16) | w[i + 1]
    h = {"format": w[0], "head": u32(1), "size": w[3], "boots": u32(4), "csr": u32(6),
         "build": raw[16:24].decode("ascii", "replace").strip()}
    c = [u32(12 + 2 * i) for i in range(11)]
    h["crash"] = dict(zip(["kind", "boot", "pc", "lr", "xpsr", "cfsr", "hfsr", "bfar", "mmfar", "line", "irqn"], c))
    h["crash"]["file"] = raw[2 * 34:2 * 50].split(b"\0")[0].decode("ascii", "replace")
    return h


def version(b):
    """FC04 0xA00C x 4 (REGISTERS.md): "2.2.1 48200-v11", "2.3.0-pre 48100"
    (the build's board, from the flags), or None (a build before 2.0.0 reads 0; a link error is
    not fatal here)."""
    try:
        major, minor, patch, flags = struct.unpack(">4H", b.read(0x200C, 4))
    except (TimeoutError, PermissionError):
        return None
    if (major, minor, patch) == (0, 0, 0):
        return None
    board = (('48100-v10' if flags & 2 else '48100-v11') if flags & 4 else '48200-v10' if flags & 2 else '48200-v11')
    return f"{major}.{minor}.{patch}" + ("-pre" if flags & 1 else "") + " " + board


def firmware_text(ver, build):
    """'OpenSeplos 2.0.0 (build a2ccc70)', or 'build a2ccc70' without a version."""
    return f"OpenSeplos {ver} (build {build})" if ver else f"build {build}"


def show(h):
    causes = [n for bit, n in CSR if h["csr"] & (1 << bit)] or ["?"]
    print(f"{firmware_text(h.get('version'), h['build'])}, start #{h['boots']}, reset cause {', '.join(causes)} (RCC_CSR 0x{h['csr']:08X}), "
          f"log {h['head']} bytes written, ring {h['size']}", file=sys.stderr)
    c = h["crash"]
    kind = KINDS.get(c["kind"], f"kind {c['kind']}")
    if not kind:
        print("no crash record", file=sys.stderr)
        return
    when = "the previous run" if c["boot"] + 1 == h["boots"] else f"start #{c['boot']}"
    if c["kind"] == 1:
        detail = f"at ...{c['file']}:{c['line']}"
    elif c["kind"] == 2:
        detail = (f"pc 0x{c['pc']:08X} lr 0x{c['lr']:08X} xpsr 0x{c['xpsr']:08X} cfsr 0x{c['cfsr']:08X} "
                  f"hfsr 0x{c['hfsr']:08X} bfar 0x{c['bfar']:08X} mmfar 0x{c['mmfar']:08X} "
                  f"(arm-none-eabi-addr2line -e <elf> 0x{c['pc']:08X})")
    else:
        detail = f"irq {c['irqn'] - (1 << 32) if c['irqn'] >= 1 << 31 else c['irqn']}"
    print(f"CRASH in {when}: {kind} {detail}", file=sys.stderr)


def ring_bytes(b, size, start, end):
    """Bytes [start, end) of the log (absolute positions, at most `size`)."""
    out = bytearray()
    pos = start
    while pos < end:
        off = pos % size
        woff = off & ~1
        data = b.read(RING_WORD + woff // 2, min(200, size - woff) // 2)
        chunk = data[off - woff:]
        take = min(len(chunk), end - pos)
        out += chunk[:take]
        pos += take
    return bytes(out)


def main():
    a = sys.argv[1:]
    link = peek.link_args(a)
    if link is None:
        sys.exit(__doc__)
    b = peek.Bms(link)
    for _ in range(20):
        try:
            h = header(b)
            break
        except (TimeoutError, PermissionError):
            time.sleep(0.5)
    else:
        sys.exit("no log header: not the Rust firmware (C answers exception 2), or not answering")
    if h["format"] != 1:
        sys.exit(f"unknown log format {h['format']}")
    h["version"] = version(b)
    show(h)
    elf = a[a.index("--elf") + 1] if "--elf" in a else None
    raw = open(a[a.index("--raw") + 1], "wb") if "--raw" in a else None
    if not elf and not raw:
        return
    dec = subprocess.Popen(["defmt-print", "-e", elf], stdin=subprocess.PIPE) if elf else None

    def emit(data):
        if raw:
            raw.write(data)
            raw.flush()
        if dec:
            dec.stdin.write(data)
            dec.stdin.flush()

    size, head = h["size"], h["head"]
    pos = max(0, head - size)
    if pos:
        # Drop the partial frame at the cut: from the first 0x00 on.
        first = ring_bytes(b, size, pos, head)
        cut = first.find(b"\0")
        emit(first[cut + 1:] if cut >= 0 else b"")
    else:
        emit(ring_bytes(b, size, 0, head))
    pos = head
    while "-f" in a:
        time.sleep(1.0)
        try:
            h2 = header(b)
        except (TimeoutError, PermissionError):
            continue
        new = h2["head"]
        if h2["boots"] != h["boots"]:
            print(f"--- BMS restarted (start #{h2['boots']}) ---", file=sys.stderr)
            h2["version"] = version(b)
            show(h2)
            h = h2
        if new - pos > size:
            print(f"--- {new - pos - size} bytes lost (reader too slow) ---", file=sys.stderr)
            pos = new - size
        if new > pos:
            emit(ring_bytes(b, size, pos, new))
            pos = new
    if dec:
        dec.stdin.close()
        dec.wait()


if __name__ == "__main__":
    main()
