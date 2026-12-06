#!/usr/bin/env python3
"""The clone flash probe of the running OpenSeplos firmware (Modbus 0xB080,
src/platform/flash_probe.rs; bootloader/DESIGN.md "Before any hardware
step"): the checks on the scratch page 0x0803C800, on command only.

    flashprobe.py --serial /dev/ttyUSB0 run       # unlock, start, wait, print the results
    flashprobe.py --serial /dev/ttyUSB0 status    # the last results (and BKP at this start)
    flashprobe.py --serial /dev/ttyUSB0 reset     # Modbus 0x1518 "System Reset" (for check 7)
    flashprobe.py --tcp 9900 ...                  # the emulator's UART4 bridge

Link: --baud 115200 for UART4 at 115200; --addr N for a pack in a bank.
Stdlib only (termios, via blupdate.py's links). Stop batlog first for a
serial port it holds.

Check 7 (BKP across a reset): after `run`, `reset` (or power the pack off
and on) and, once it answers again, `status`: "BKP DR1 at this start"
shows whether the marker survived, with RCC_CSR of that start.
"""
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blupdate as B  # noqa: E402

UNLOCK, START, STATUS, N = 0xB080, 0xB082, 0xB090, 0x2F
KEY = (0x5052, 0x4F42)
START_VALUE = 0x5354
MARKER = 0x50B1
STATES = ["idle", "unlocked", "requested", "running", "done", "failed"]
ERRORS = ["none", "bad key", "wrong state", "preconditions", "the running image reaches the scratch page",
          "the page did not read erased at the end", "unlock timed out", "the bootloader channel is writing"]
OPS = ["1 erase", "2 program 0xA55A into erased flash", "3 program 0x0000 over 0xA55A",
       "4a program 0x1234 into erased flash", "4b program 0x4321 over 0x1234", "8 erase again"]


def sr_text(sr):
    names = [(0, "BSY"), (2, "PGERR"), (4, "WRPRTERR"), (5, "EOP")]
    return "+".join(n for b, n in names if sr >> b & 1) or "-"


def cr_text(cr):
    names = [(0, "PG"), (1, "PER"), (6, "STRT"), (7, "LOCK")]
    return "+".join(n for b, n in names if cr >> b & 1) or "-"


def results(link):
    w = struct.unpack(f">{N}H", B.read_regs(link, STATUS, N))
    u32 = lambda i: w[i] << 16 | w[i + 1]
    r = {"state": w[0], "error": w[1], "failing": w[2], "image_end": u32(3), "step": w[5],
         "ops": [{"us": u32(6 + 5 * k), "sr": w[8 + 5 * k], "cr": w[9 + 5 * k], "value": w[10 + 5 * k]}
                 for k in range(6)],
         "systick": {"seen": w[0x24], "first": u32(0x25), "between": u32(0x27), "restored": w[0x29],
                     "csr_before": w[0x2A]},
         "bkp_at_start": w[0x2B], "csr_at_start": u32(0x2C), "bkp_written": w[0x2E]}
    return r


def show(r):
    p = print
    st = STATES[r["state"]] if r["state"] < len(STATES) else r["state"]
    err = ERRORS[r["error"]] if r["error"] < len(ERRORS) else r["error"]
    p(f"probe: {st}, last check {r['step']}, error: {err}"
      + (f" ({B.bits_text(r['failing'], B.PRECONDITIONS)})" if r["failing"] else "")
      + (f"; running image ends at 0x{r['image_end']:08X}" if r["image_end"] else ""))
    p(f"BKP DR1 at this start: 0x{r['bkp_at_start']:04X} "
      f"({'the marker survived' if r['bkp_at_start'] == MARKER else 'no marker'}), "
      f"RCC_CSR 0x{r['csr_at_start']:08X} ({csr_text(r['csr_at_start'])})")
    if r["step"] == 0:
        return
    expect = {1: 0x0000, 2: 0x0000, 3: 0x1234, 4: 0x1234}
    for k, o in enumerate(r["ops"]):
        if k == 5 and r["step"] < 8:
            break
        v = o["value"]
        if k in (0, 5):
            what = "page erased" if v == 0xFFFF else f"NOT erased from offset 0x{v:03X}"
        else:
            what = f"reads 0x{v:04X}"
        p(f"  check {OPS[k]}: {o['us']} us, SR {sr_text(o['sr'])}, CR {cr_text(o['cr'])}, {what}")
    z, o4 = r["ops"][2], r["ops"][4]
    p(f"  => 0x0000 over a programmed half-word: {'OK, reads 0x0000' if z['value'] == 0 else 'FAILS'}"
      f"{', with PGERR' if z['sr'] & 4 else ', no PGERR'} (the zero-erase install needs: reads 0x0000)")
    p(f"  => 0x4321 over 0x1234: {'unchanged' if o4['value'] == 0x1234 else 'CHANGED to 0x%04X' % o4['value']}"
      f"{', PGERR' if o4['sr'] & 4 else ', no PGERR'} (RM0008: PGERR, unchanged)")
    s = r["systick"]
    if r["step"] >= 6:
        p(f"  check 6 SysTick COUNTFLAG with PRIMASK set: seen {s['seen']} of 2 (poll loops {s['first']} "
          f"then {s['between']}), registers restored: {'yes' if s['restored'] else 'NO'}")
    if r["step"] >= 7:
        p(f"  check 7 BKP DR1 written 0x{MARKER:04X}, reads 0x{r['bkp_written']:04X}: reset the pack and run "
          f"`status` to see whether it survives")


def csr_text(v):
    flags = [(26, "pin"), (27, "POR/PDR"), (28, "software"), (29, "IWDG"), (30, "WWDG"), (31, "low-power")]
    return ", ".join(n for b, n in flags if v >> b & 1) or "none"


def run(link, wait_s=20.0):
    B.write_regs(link, UNLOCK, B.words(*KEY))
    try:
        B.write_regs(link, START, B.words(START_VALUE))
    except B.Exc:
        r = results(link)
        show(r)
        sys.exit("refused")
    t0 = time.time()
    while time.time() - t0 < wait_s:
        time.sleep(0.3)
        try:
            r = results(link)
        except TimeoutError:
            continue
        if r["state"] in (4, 5):
            show(r)
            return r
    sys.exit("the probe did not finish")


def main():
    a = sys.argv[1:]
    opt = lambda k, d=None: a[a.index(k) + 1] if k in a else d
    B.ADDR = int(opt("--addr", "0"), 0)
    if "--serial" in a:
        link = B.Serial(opt("--serial"), int(opt("--baud", "19200")))
    elif "--tcp" in a:
        link = B.Tcp(int(opt("--tcp")))
    else:
        sys.exit(__doc__)
    cmd = a[-1] if a and a[-1] in ("run", "status", "reset") else "status"
    if cmd == "run":
        run(link)
    elif cmd == "reset":
        B.write_regs(link, 0x1518, B.words(0x55AA))
        print("reset sent (0x1518): the pack answers again in a few seconds")
    else:
        show(results(link))


if __name__ == "__main__":
    main()
