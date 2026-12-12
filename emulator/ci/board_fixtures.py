#!/usr/bin/env python3
"""The four board fixtures (boards/*.json: 48100 / 48200, V10 / V11) against
the firmwares that run on them: the current each one reports for the same
current through the shunt.

    python3 emulator/ci/board_fixtures.py [--elf ELF] [--out DIR]
                                          [--only BOARD[,BOARD..]] [--jobs N]

Every run starts through the Seplos bootloader (firmware/seplos_bootloader.bin,
as on the board) with --board, and the battery scenario "reading" of
ci/board_battery.json: idle, +40 A, -40 A, idle. ci/fault_probe.py reads
FC04 0x1000 (the pack current, 0x1001, signed 10 mA) every 200 ms; the
median over the last 5 s of each step is compared with the expected
reading: the true current times the run's factor (EXPECT below), within
2 % + 0.3 A.

Firmwares: the OpenSeplos ELF on every board, and Seplos's builds from
firmware/ (local only, never in the repository; firmware/README.md). A
local run fails without them; CI (CI set) has none and runs OpenSeplos
only, directly from its vector table.

Needs: the engine and the venv (emulator/README.md), the release ELF
(cargo build-fw --release).
"""
import argparse
import json
import os
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

EMU = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.dirname(EMU)
CI = os.path.join(EMU, "ci")
BATTERY = os.path.join(CI, "board_battery.json")
FW = os.path.join(ROOT, "firmware")
SEPLOS_BL = os.environ.get("SEPLOS_BOOTLOADER") or os.path.join(FW, "seplos_bootloader.bin")
sys.path.insert(0, EMU)
import board as boards  # noqa: E402

# The scenario's steps (ci/board_battery.json) and the true current, A
STEPS = [("idle", 0.0), ("charge 40 A", 40.0), ("discharge 40 A", -40.0), ("rest", 0.0)]
STOP_MS = 40000
WINDOW_MS = 5000

# Seplos's builds in firmware/: file, the emulator's profile (FW_IMAGES)
SEPLOS = {
    "48100 V1.18b V10": ("48100_APP_V1.18b_V10.ehex", "c-48100-v1.18b-v10"),
    "48100 V1.30g V11": ("48100_APP_V1.30g_V11.ehex", "c-48100-v1.30g-v11"),
    "48100 V1.5D": ("48100_APP_V1.5D.ehex", "c-48100-v1.5d"),
    "48200 V1.18b V10": ("48200_APP_V1.18b_V10.ehex", "c-48200-v1.18b-v10"),
    "48200 V1.30g V11": ("48200_APP_V1.30g_V11.ehex", "c-48200-v1.30g-v11"),
    "48200 V1.43l": ("48200_APP_V1.43l.hex", "c-v1.43l"),
    "48200 V1.50D \"V10\"": ("48200_APP_V1.50D_V10.ehex", "c-48200-v1.50d-v10"),
    "48200 V1.5D": ("48200_APP_V1.5D.ehex", "c-v1.5d"),
}

# (board, firmware): the factor between the reported and the true current.
# 1.0 = reads true. A build whose divisor is not the board's reads
# board.divisor / build divisor times the true current.
EXPECT = {
    # Each board's own builds, and the single 48100 build on both 48100s
    ("48100-v10", "48100 V1.18b V10"): 1.0,
    ("48100-v10", "48100 V1.5D"): 1.0,
    ("48100-v11", "48100 V1.30g V11"): 1.0,
    ("48100-v11", "48100 V1.5D"): 1.0,
    ("48200-v10", "48200 V1.18b V10"): 1.0,
    ("48200-v11", "48200 V1.30g V11"): 1.0,
    ("48200-v11", "48200 V1.43l"): 1.0,
    ("48200-v11", "48200 V1.5D"): 1.0,
    # Seplos's "double current": a 48200 V10 under a /5000 build, the file
    # labelled "V10" of 2025-11-18 included (TODO.md, "Board variants")
    ("48200-v10", "48200 V1.5D"): 2.0,
    ("48200-v10", "48200 V1.50D \"V10\""): 2.0,
    # OpenSeplos divides by 5000 on every board: true on a 48200 V11 only,
    # until the board profile (TODO.md, "A board profile with automatic
    # detection"); then these become 1.0
    ("48100-v10", "OpenSeplos"): 2.0,
    ("48100-v11", "OpenSeplos"): 2.0,
    ("48200-v10", "OpenSeplos"): 2.0,
    ("48200-v11", "OpenSeplos"): 1.0,
}


class Fail(Exception):
    pass


def readings(ev_path):
    """(t, current A) of every FC04 0x1000 answer."""
    out, steps = [], []
    for line in open(ev_path):
        e = json.loads(line)
        if e["k"] == "step":
            steps.append((e["t"], e["label"]))
        elif e["k"] == "mb" and e.get("fc") == 4 and e.get("reg") == 0x1000 and e.get("d"):
            d = bytes.fromhex(e["d"])
            out.append((e["t"], int.from_bytes(d[2:4], "big", signed=True) / 100))
    return out, steps


def run_one(board, fw, path, a, out, env):
    name = f"{board}__{fw}".replace(" ", "_").replace('"', "")
    ev, log = os.path.join(out, f"{name}.jsonl"), os.path.join(out, f"{name}.log")
    for p in (ev, os.path.join(out, f"{name}.eeprom"), os.path.join(out, f"{name}.eeprom.ble.json")):
        if os.path.exists(p):
            os.remove(p)
    cmd = ["uv", "run", "--project", EMU, "--no-sync", os.path.join(CI, "fault_probe.py"),
           "--events", ev, path, "-v", "--board", board,
           "--eeprom", os.path.join(out, f"{name}.eeprom"),
           "--scenario-file", BATTERY, "--scenario", "reading", "--stop-ms", str(STOP_MS)]
    if a.seplos_bl:
        cmd += ["--seplos-bootloader", SEPLOS_BL]
    t0 = time.time()
    want = EXPECT[(board, fw)]
    if fw in SEPLOS and SEPLOS[fw][1] in boards.load(board)["seplos_builds"] and want != 1.0:
        return board, fw, 0.0, False, f"FAIL  {fw} is in {board}'s seplos_builds but EXPECT says {want:g}x"
    try:
        with open(log, "w") as f:
            subprocess.run(cmd, cwd=out, env=env, stdout=f, stderr=subprocess.STDOUT,
                           timeout=a.timeout, check=True)
        if fw in SEPLOS:
            profile = SEPLOS[fw][1]
            if f"Firmware profile: {profile} " not in open(log).read():
                raise Fail(f"not the image of profile {profile}")
        rd, steps = readings(ev)
        if len(steps) != len(STEPS):
            raise Fail(f"{len(steps)} scenario steps, not {len(STEPS)}")
        got = []
        for i, (label, amps) in enumerate(STEPS):
            end = steps[i + 1][0] if i + 1 < len(steps) else STOP_MS
            vals = [v for t, v in rd if end - WINDOW_MS <= t < end]
            if len(vals) < 10:
                raise Fail(f"{label}: {len(vals)} Modbus answers")
            m = statistics.median(vals)
            exp = amps * want
            if abs(m - exp) > 0.02 * abs(exp) + 0.3:
                raise Fail(f"{label}: reads {m:+.2f} A, expected {exp:+.2f} A ({want:g} x {amps:+g} A)")
            got.append(f"{m:+.2f}")
        res = f"ok    {want:g}x: " + " / ".join(got) + " A"
        ok = True
    except Fail as e:
        res, ok = f"FAIL  {e}", False
    except Exception as e:      # noqa: BLE001 - report every run
        res, ok = f"FAIL  {type(e).__name__}: {e}", False
    return board, fw, time.time() - t0, ok, res


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--elf", default=os.path.join(ROOT, "target", "thumbv7m-none-eabi", "release", "openseplos"))
    ap.add_argument("--out", default=None, help="keep the logs here (default: a temporary directory, "
                                                "kept when a run fails)")
    ap.add_argument("--only", default=None, help="comma-separated boards")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--timeout", type=float, default=600, help="wall seconds per run")
    a = ap.parse_args()
    ci = bool(os.environ.get("CI"))
    if not os.path.exists(a.elf):
        sys.exit(f"missing {a.elf} (cargo build-fw --release)")
    a.elf = os.path.abspath(a.elf)
    a.seplos_bl = os.path.exists(SEPLOS_BL)
    missing = [] if a.seplos_bl else [SEPLOS_BL]
    missing += [os.path.join(FW, f) for f, _ in SEPLOS.values() if not os.path.exists(os.path.join(FW, f))]
    if missing and not ci:
        sys.exit("missing (firmware/README.md; local runs need them, only CI skips): " + ", ".join(missing))
    names = boards.names()
    for n in names:
        boards.load(n)      # each board file against the schema
    sel = a.only.split(",") if a.only else names
    jobs = []
    for board in sel:
        if board not in names:
            sys.exit(f"unknown board {board}: {', '.join(names)}")
        for (b, fw) in EXPECT:
            if b != board:
                continue
            if fw == "OpenSeplos":
                jobs.append((board, fw, a.elf))
            elif os.path.exists(os.path.join(FW, SEPLOS[fw][0])):
                jobs.append((board, fw, os.path.join(FW, SEPLOS[fw][0])))
    out = os.path.abspath(a.out) if a.out else tempfile.mkdtemp(prefix="board_fixtures.")
    os.makedirs(out, exist_ok=True)
    env = dict(os.environ)
    failed = 0
    with ThreadPoolExecutor(max_workers=a.jobs) as pool:
        for board, fw, dt, ok, res in pool.map(lambda j: run_one(*j, a, out, env), jobs):
            failed += not ok
            print(f"{board:10s} {fw:22s} {dt:6.1f} s  {res}", flush=True)
    if ci and missing:
        print("SKIP (CI): without " + ", ".join(os.path.basename(m) for m in missing))
    print(f"logs: {out}")
    if not a.out and not failed:
        shutil.rmtree(out, ignore_errors=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
