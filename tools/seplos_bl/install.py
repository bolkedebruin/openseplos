#!/usr/bin/env python3
"""Install the boot window into the Seplos bootloader, from the running
diagnostic C build with the installer (tools/c_rombl/patch.py --bl-window),
over Modbus on RS485-1. stdlib only.

    install.py --serial /dev/ttyUSB0 check   --expect bl_win.bin
    install.py --serial /dev/ttyUSB0 install --expect bl_win.bin
    install.py --serial /dev/ttyUSB0 restore --expect bl_win.bin   # original page back
    install.py --serial /dev/ttyUSB0 reset   --expect bl_win.bin   # only if verified
    install.py --tcp 9900 ...                                      # emulator bridge

--expect is the boot-window bootloader the C build was made with
(tools/seplos_bl/patch.py output). The verdict never rests on the device's
status alone: the whole 32 KB bootloader is read back over the diag window
and compared on this side with the original (firmware/seplos_bootloader.bin)
and with --expect. `reset` refuses unless it is exactly one of the two.

Stop batlog first: it polls the same port.
"""
import hashlib
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "c_rombl"))
import peek  # noqa: E402

ORIG = os.path.join(HERE, "..", "..", "firmware", "seplos_bootloader.bin")
STATUS = {1: "queued", 2: "code area programmed", 4: "INSTALLED", 5: "already installed",
          6: "original page written back", 0xE0: "no installer in this C build",
          0xE1: "refused: the bootloader is not the expected one",
          0xE2: "code area could not be programmed (window page untouched)",
          0xE3: "new page failed 3 times; original page written back",
          0xEF: "NEITHER the new NOR the original page verifies"}
FINAL = {4, 5, 6, 0xE0, 0xE1, 0xE2, 0xE3, 0xEF}


def read_bootloader(b):
    return b.window(0, 0x8000)


def read_status(b):
    if not b.cmd(0xC005):  # the RAM window
        raise RuntimeError("cannot select the RAM window")
    raw = b.read((0x2000F010 - 0x20000000) // 2, 12)
    st, attempts, h, fst, page, code = struct.unpack("<6I", raw)
    return {"status": st, "attempts": attempts, "hash": h, "flash": fst, "page": page, "code": code}


def classify(bl, orig, new):
    if bl == orig:
        return "original"
    if bl == new:
        return "boot window (expected)"
    # original page with the new code already in the blank area: still boots as the original
    co, n = 0x1C00, len(new[0x1C00:0x2000].rstrip(b"\xff"))
    if bl[:co] + bl[co + n:] == orig[:co] + orig[co + n:] and bl[co:co + n] == new[co:co + n]:
        return "original (new code present, unused)"
    diff = [i for i in range(0x8000) if bl[i] != orig[i]]
    return f"UNKNOWN: {len(diff)} bytes differ from the original, first at 0x{0x08000000 + diff[0]:08X}"


def wait_final(b, secs=60):
    t0 = time.time()
    while time.time() - t0 < secs:
        s = read_status(b)
        if s["status"] in FINAL:
            return s
        time.sleep(0.5)
    return read_status(b)


def main():
    a = sys.argv[1:]
    if len(a) < 5 or a[0] not in ("--serial", "--tcp") or "--expect" not in a:
        sys.exit(__doc__)
    link = peek.Serial(a[1]) if a[0] == "--serial" else peek.Tcp(int(a[1]))
    action = a[2]
    new = open(a[a.index("--expect") + 1], "rb").read()
    orig = open(ORIG, "rb").read()
    b = peek.Bms(link)
    for _ in range(20):  # the BMS may still be starting (boot window, C's start-up)
        if b.cmd(0xC000):
            break
    else:
        sys.exit("the diagnostic C build does not answer")
    bl = read_bootloader(b)
    state = classify(bl, orig, new)
    print(f"bootloader now: {state} (SHA-256 {hashlib.sha256(bl).hexdigest()[:16]}...)", flush=True)
    if action == "check":
        print("status word:", read_status(b))
        return
    if action in ("install", "restore"):
        if state.startswith("UNKNOWN") and action == "install":
            print("the device decides from its own check; it repairs only a broken window page", flush=True)
        value = 0xB001 if action == "install" else 0xB003
        if not b.cmd(value):
            sys.exit("no echo: not the installer build?")
        s = wait_final(b)
        print(f"device: {STATUS.get(s['status'], hex(s['status']))} "
              f"(attempts {s['attempts']}, last flash status {s['flash']}, page state {s['page']}, code state {s['code']})",
              flush=True)
        before = bl
        bl = read_bootloader(b)
        state = classify(bl, orig, new)
        print(f"bootloader read back: {state}", flush=True)
        if "--save" in a:
            open(a[a.index("--save") + 1], "wb").write(bl)
        if state == "boot window (expected)" or state.startswith("original"):
            print("verified: safe to reset or power-cycle", flush=True)
        elif bl == before:
            print("nothing was written: the bootloader is exactly as before (not one this tool knows)", flush=True)
            sys.exit(1)
        else:
            print("!!! DO NOT RESET OR POWER OFF THE BMS: the bootloader changed and is neither the original "
                  "nor the expected one. Run install or restore again. !!!", flush=True)
            sys.exit(2)
        return
    if action == "reset":
        if not (state == "boot window (expected)" or state.startswith("original")):
            sys.exit("refusing to reset: the bootloader is not verified")
        print("reset:", "sent" if b.cmd(0xB002) else "no echo", flush=True)
        return
    sys.exit(__doc__)


if __name__ == "__main__":
    main()
