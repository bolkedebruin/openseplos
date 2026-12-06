#!/usr/bin/env python3
"""Check fake_updater.py's serial mode against the emulated bootloader over
a pseudo-terminal, without hardware:

    python3 test_serial_updater.py firmware.ehex
"""
import os
import subprocess
import sys
import threading
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bootloader_emu import Bootloader, parse_hex  # noqa: E402
from fake_updater import ENTER_BOOT, ENTER_BOOT_ACK, modbus_crc  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def fake_bms(fd, state, stop):
    """App until 0x1519, then the emulated bootloader, then the app again."""
    buf = b""
    while not stop.is_set():
        try:
            d = os.read(fd, 4096)
        except OSError:
            time.sleep(0.01)
            continue
        buf += d
        while True:
            if state["mode"] == "app":
                if buf.startswith(ENTER_BOOT):
                    os.write(fd, ENTER_BOOT_ACK)
                    state["mode"] = "boot"
                    buf = buf[len(ENTER_BOOT):]
                    continue
                q = bytes([0, 4, 0x17, 0, 0, 0x33])
                if buf.startswith(q + modbus_crc(q)):
                    ident = b"XZH-ElecTech Co.,Ltd".ljust(0x66, b"\0")
                    r = bytes([0, 4, 0x66]) + ident
                    os.write(fd, r + modbus_crc(r))
                    buf = buf[8:]
                    continue
                q = bytes([0, 4, 0x10, 0, 0, 0x12])
                if buf.startswith(q + modbus_crc(q)):
                    r = bytes([0, 4, 0x24]) + bytes(0x24)
                    os.write(fd, r + modbus_crc(r))
                    buf = buf[8:]
                    continue
                if b"\r\r\r\r" in buf:  # a bootloader frame: the app ignores it
                    buf = buf[buf.index(b"\r\r\r\r") + 4:]
                    continue
                if buf.startswith(b"~") and b"\r" in buf:
                    buf = buf[buf.index(b"\r") + 1:]
                    continue
                if len(buf) >= 8 and buf[0] == 0 and not buf.startswith(ENTER_BOOT[:8]):
                    buf = buf[8:]  # some other Modbus request: not for this fake
                    continue
                break
            # bootloader: frames are complete by length
            if state.get("deaf_boot"):              # a bootloader that never answers
                state["rfl_seen"] = state.get("rfl_seen", 0) + buf.count(b"RFL")
                buf = b""
                break
            if buf.startswith(b"~") and b"\r" in buf:
                buf = buf[buf.index(b"\r") + 1:]
                continue
            if len(buf) < 17:
                break
            n = int.from_bytes(buf[7:9], "big")
            if len(buf) < 17 + n:
                break
            frame, buf = buf[:17 + n], buf[17 + n:]
            if frame[4:7] == b"WFE":
                state["wfe"] = state.get("wfe", 0) + 1
            r = state["boot"].feed(frame)
            if r and frame[4:7] == b"WFD" and state.get("garble_wfd") and not state.get("garbled_once"):
                state["garbled_once"] = True                 # another pack's window answers once
                r = r[:12] + bytes([r[12] ^ 0x5A]) + r[13:]
            if r and state.get("garble_rfl") and frame[4:7] == b"RFL":
                r = r[:12] + bytes([r[12] ^ 0x5A]) + r[13:]   # two bootloaders at once
            if r:
                os.write(fd, r)
            if state["boot"].done:
                state["mode"] = "app"
                state["updated"] = True


def run(args, start_mode, path, **extra):
    master, slave = os.openpty()
    tty.setraw(master)
    state = {"mode": start_mode, "boot": Bootloader(), "updated": False, **extra}
    if start_mode == "boot":
        state["boot"].erased = False
    stop = threading.Event()
    os.set_blocking(master, False)
    t = threading.Thread(target=fake_bms, args=(master, state, stop), daemon=True)
    t.start()
    dev = os.ttyname(slave)
    cmd = [sys.executable, os.path.join(HERE, "fake_updater.py")] + ([path] if path else []) + ["--serial", dev] + args
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    stop.set()
    return p, state


def main():
    path = sys.argv[1]
    ok = True

    # The boot-window hazard on a shared bus: RFL-sending modes need --single-pack.
    for opt in (["--probe"], ["--catch", "5"], ["--watch-boot", "3", "--enter-bootloader"]):
        p, st = run(opt, "app", None if opt == ["--probe"] else path)
        refused = p.returncode != 0 and "--single-pack" in (p.stderr + p.stdout)
        print(f"{opt[0]} without --single-pack refused:", refused)
        ok &= refused and st["mode"] == "app"

    p, st = run(["--probe", "--single-pack"], "app", None)
    print("probe on a running app:", p.returncode, p.stdout.strip().splitlines()[-1])
    ok &= p.returncode == 1 and st["mode"] == "app"

    p, st = run([], "app", path)
    print("update without --enter-bootloader:", p.returncode, (p.stderr or p.stdout).strip().splitlines()[-1])
    ok &= p.returncode != 0 and st["mode"] == "app" and not st["updated"]

    p, st = run(["--enter-bootloader", "--verify", "--watch-boot", "3", "--single-pack",
                 "--log", "/tmp/fake_updater_test.log"], "app", path)
    print("update with --enter-bootloader:", p.returncode)
    print("   " + "\n   ".join(p.stdout.strip().splitlines()[-6:]))
    mem = parse_hex(path)
    img = st["boot"].image
    same = all(img[a - 0x08000000] == b for a, b in mem.items())
    print("   image written identical to the file:", same)
    ok &= p.returncode == 0 and st["updated"] and same and "0x1700 identity" in p.stdout and "application Modbus" in p.stdout

    p, st = run(["--single-pack"], "boot", path)
    print("update of a pack already in the bootloader:", p.returncode, p.stdout.strip().splitlines()[-1])
    ok &= p.returncode == 0 and st["updated"]

    # One garbled WFD answer (another pack's boot window): retried, the update completes.
    p, st = run(["--enter-bootloader"], "app", path, garble_wfd=True)
    print("one garbled WFD answer: exit", p.returncode, "updated", st["updated"])
    ok &= p.returncode == 0 and st["updated"] and "again" in p.stdout

    # Garbled RFL answers (two bootloaders at once): no WFE, an explanation.
    p, st = run(["--enter-bootloader"], "app", path, garble_rfl=True)
    print("garbled RFL answers: exit", p.returncode, "WFE sent:", st.get("wfe", 0))
    ok &= p.returncode != 0 and "garbled RFL answers" in (p.stderr + p.stdout) and not st.get("wfe")

    # A bootloader that never answers: RFL only within the window after the
    # echo (2 s, 1 s of it after the restart frame's pause: a few RFLs).
    t0 = time.time()
    p, st = run(["--enter-bootloader"], "app", path, deaf_boot=True)
    took = time.time() - t0
    print(f"silent bootloader: exit {p.returncode} after {took:.1f} s, {st.get('rfl_seen', 0)} RFL sent")
    ok &= p.returncode != 0 and "window" in (p.stderr + p.stdout) and 1 <= st.get("rfl_seen", 0) <= 4 \
        and took < 10

    # --app-baud: 0x1519 and --verify at the application's speed, the
    # bootloader at --baud (a pty has no wire: the log's switches are checked).
    log = "/tmp/fake_updater_test_baud.log"
    if os.path.exists(log):
        os.remove(log)
    p, st = run(["--enter-bootloader", "--app-baud", "115200", "--verify", "--log", log], "app", path)
    notes = [x.split("--", 1)[1].strip() for x in open(log) if " -- baud " in x]
    print("update with --app-baud 115200:", p.returncode, "speed switches", notes)
    ok &= p.returncode == 0 and st["updated"] and "0x1700 identity" in p.stdout \
        and notes == ["baud 115200", "baud 19200", "baud 115200"]

    print("ALL OK" if ok else "FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
