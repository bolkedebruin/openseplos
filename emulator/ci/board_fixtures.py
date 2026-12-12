#!/usr/bin/env python3
"""The four board fixtures (boards/*.json: 48100 / 48200, V10 / V11) against
the firmwares that run on them: the current each one reports for the same
current through the shunt.

    python3 emulator/ci/board_fixtures.py [--elf ELF] [--elf-48200-v10 ELF] [--elf-48100-v11 ELF]
                                          [--elf-48100-v10 ELF] [--out DIR]
                                          [--only BOARD[,BOARD..]] [--jobs N]
                                          [--summary FILE]

Every run starts through the Seplos bootloader (firmware/seplos_bootloader.bin,
as on the board) with --board, the development pack's config page
(testdata/pack_config_page.bin: 16S, 290 Ah, charge and discharge request
180 A) and the battery scenario "reading" of ci/board_battery.json: idle,
+40 A, -40 A, idle. Two checks:

  - The current: ci/fault_probe.py reads FC04 0x1000 (the pack current,
    0x1001, signed 10 mA) every 200 ms; the median over the last 5 s of
    each step is compared with the expected reading: the true current
    times the run's factor (EXPECT below), within 2 % + 0.3 A.
  - The limits: the emulator's --board-limits check (seplos_emu.py) on
    every CAN 0x351: CCL at most the board's max_charge_current_a and the
    configured 180 A, DCL at most its rated_current_a and 180 A. A build
    made for the board must never break them, nor any run not in BREACH;
    the runs in BREACH must (a build for a 200 A board on a 100 A board,
    asking for the configured 180 A; Seplos's 48100 builds, which pass the
    configured discharge request to DCL unclamped). The emulator's default ends a run at the breach (exit
    code 4); here it runs on (--board-limits warn) so the current is
    measured too, and the test fails instead.

Firmwares: OpenSeplos's four builds on every board (48200-v11, the
default; 48200-v10; 48100-v11; 48100-v10; src/board.rs), and
Seplos's builds from firmware/ (local only, never in the repository;
firmware/README.md). A local run fails without them; CI (CI set) has none
and runs OpenSeplos only, directly from its vector table. --summary
appends the matrix as a Markdown table (CI: the job summary).

Needs: the engine and the venv (emulator/README.md), the four release ELFs:
    cargo build-fw --release
    cargo build-fw --release --features board-48200-v10 --target-dir target/48200-v10
    cargo build-fw --release --features board-48100-v11 --target-dir target/48100-v11
    cargo build-fw --release --features board-48100-v10 --target-dir target/48100-v10

The 48100 builds differ only in the gain they use without a calibration
page; LOST_PAGE runs them on a 48100 V10 whose page is gone (erased): the
48100-v10 build reads true, the 48100-v11 build 1.6x.
"""
import argparse
import json
import os
import re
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
CONFIG_PAGE = os.path.join(ROOT, "testdata", "pack_config_page.bin")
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
    # OpenSeplos's default build divides by 5000: true on a 48200 V11 only.
    # The 48100s need the board profile (TODO.md, "A board profile with
    # automatic detection"); then these become 1.0
    ("48100-v10", "OpenSeplos 48200-v11"): 2.0,
    ("48100-v11", "OpenSeplos 48200-v11"): 2.0,
    ("48200-v10", "OpenSeplos 48200-v11"): 2.0,
    ("48200-v11", "OpenSeplos 48200-v11"): 1.0,
    # OpenSeplos's V10 build divides by 10000: true on a 48200 V10, half on
    # a V11. On the 48100s the current reads true too (the same divisor),
    # but the rest of the build is the 48200's (200 A): not a 48100 build
    ("48100-v10", "OpenSeplos 48200-v10"): 1.0,
    ("48100-v11", "OpenSeplos 48200-v10"): 1.0,
    ("48200-v10", "OpenSeplos 48200-v10"): 1.0,
    ("48200-v11", "OpenSeplos 48200-v10"): 0.5,
    # OpenSeplos's 48100 builds divide by 10000 (the gain is the board's
    # calibration): true on both 48100s and, by the same divisor, on a
    # 48200 V10 (where they ask for at most 100 A), half on a 48200 V11
    ("48100-v10", "OpenSeplos 48100-v11"): 1.0,
    ("48100-v11", "OpenSeplos 48100-v11"): 1.0,
    ("48200-v10", "OpenSeplos 48100-v11"): 1.0,
    ("48200-v11", "OpenSeplos 48100-v11"): 0.5,
    ("48100-v10", "OpenSeplos 48100-v10"): 1.0,
    ("48100-v11", "OpenSeplos 48100-v10"): 1.0,
    ("48200-v10", "OpenSeplos 48100-v10"): 1.0,
    ("48200-v11", "OpenSeplos 48100-v10"): 0.5,
}
OPENSEPLOS = ("OpenSeplos 48200-v11", "OpenSeplos 48200-v10", "OpenSeplos 48100-v11", "OpenSeplos 48100-v10")
# The board each OpenSeplos build is made for (src/board.rs)
OPENSEPLOS_FOR = {f"OpenSeplos {b}": (b,) for b in ("48200-v11", "48200-v10", "48100-v11", "48100-v10")}
# The calibration page lost (--cal-page erased) on a 48100 V10: the build's
# default gain applies (48100-v10 6250 reads true, 48100-v11 10000 1.6x).
LOST_PAGE = {("48100-v10", "OpenSeplos 48100-v10"): 1.0, ("48100-v10", "OpenSeplos 48100-v11"): 1.6}

# (board, firmware) runs whose CAN 0x351 asks for more than the board
# allows (the emulator's "BOARD LIMIT"), and why. Every other run must stay
# within the board and the config; an OpenSeplos build made for the board
# never may.
_FOR_200A = "a build for the 200 A board asks the 100 A board for the configured 180 A (CCL and DCL)"
_SEPLOS_DCL = ("Seplos's 48100 builds send the configured discharge request as DCL unclamped "
               "(180 A on a 100 A board); their CCL stays within the 100 A curve")
BREACH = {
    ("48100-v10", "OpenSeplos 48200-v11"): _FOR_200A,
    ("48100-v11", "OpenSeplos 48200-v11"): _FOR_200A,
    ("48100-v10", "OpenSeplos 48200-v10"): _FOR_200A,
    ("48100-v11", "OpenSeplos 48200-v10"): _FOR_200A,
    ("48100-v10", "48100 V1.18b V10"): _SEPLOS_DCL,
    ("48100-v10", "48100 V1.5D"): _SEPLOS_DCL,
    ("48100-v11", "48100 V1.30g V11"): _SEPLOS_DCL,
    ("48100-v11", "48100 V1.5D"): _SEPLOS_DCL,
}


class Fail(Exception):
    pass


def readings(ev_path):
    """(t, current A) of every FC04 0x1000 answer, the scenario's steps, and
    the highest CCL and DCL (A) of CAN 0x351."""
    out, steps, ccl, dcl = [], [], 0, 0
    for line in open(ev_path):
        e = json.loads(line)
        if e["k"] == "step":
            steps.append((e["t"], e["label"]))
        elif e["k"] == "mb" and e.get("fc") == 4 and e.get("reg") == 0x1000 and e.get("d"):
            d = bytes.fromhex(e["d"])
            out.append((e["t"], int.from_bytes(d[2:4], "big", signed=True) / 100))
        elif e["k"] == "can" and e.get("id") == 0x351:
            d = bytes.fromhex(e["d"])
            ccl = max(ccl, int.from_bytes(d[2:4], "little") / 10)
            dcl = max(dcl, int.from_bytes(d[4:6], "little") / 10)
    return out, steps, ccl, dcl


def run_one(board, fw, path, a, out, env, lost=False):
    """One run; lost: the board's calibration page erased (LOST_PAGE)."""
    name = f"{board}__{fw}".replace(" ", "_").replace('"', "") + ("__lost_page" if lost else "")
    ev, log = os.path.join(out, f"{name}.jsonl"), os.path.join(out, f"{name}.log")
    for p in (ev, os.path.join(out, f"{name}.eeprom"), os.path.join(out, f"{name}.eeprom.ble.json")):
        if os.path.exists(p):
            os.remove(p)
    cmd = ["uv", "run", "--project", EMU, "--no-sync", os.path.join(CI, "fault_probe.py"),
           "--events", ev, path, "-v", "--board", board,
           "--eeprom", os.path.join(out, f"{name}.eeprom"),
           "--cfg-page", CONFIG_PAGE, "--board-limits", "warn",
           "--scenario-file", BATTERY, "--scenario", "reading", "--stop-ms", str(STOP_MS)]
    if a.seplos_bl:
        cmd += ["--seplos-bootloader", SEPLOS_BL]
    if lost:
        cmd += ["--cal-page", "erased"]
    t0 = time.time()
    want = LOST_PAGE[(board, fw)] if lost else EXPECT[(board, fw)]
    info = {"factor": want, "amps": None, "ccl": None, "dcl": None, "breach": None}
    if not lost and made_for(fw, board) and (want != 1.0 or (fw in OPENSEPLOS and (board, fw) in BREACH)):
        return board, fw, 0.0, False, f"FAIL  {fw} is made for {board} but EXPECT / BREACH say otherwise", info
    try:
        with open(log, "w") as f:
            subprocess.run(cmd, cwd=out, env=env, stdout=f, stderr=subprocess.STDOUT,
                           timeout=a.timeout, check=True)
        text = open(log).read()
        if fw in SEPLOS:
            profile = SEPLOS[fw][1]
            if f"Firmware profile: {profile} " not in text:
                raise Fail(f"not the image of profile {profile}")
        rd, steps, info["ccl"], info["dcl"] = readings(ev)
        m = re.search(r"BOARD LIMIT: (.*)", text)
        info["breach"] = m.group(1) if m else None
        if info["breach"] and (board, fw) not in BREACH:
            raise Fail(f"BOARD LIMIT: {info['breach']}")
        if not info["breach"] and (board, fw) in BREACH:
            raise Fail(f"no BOARD LIMIT (CCL {info['ccl']:g} A, DCL {info['dcl']:g} A), expected one")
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
            if amps > 0:
                info["amps"] = m
        res = (f"ok    {want:g}x: " + " / ".join(got) + f" A; CCL {info['ccl']:g} A, DCL {info['dcl']:g} A"
               + ("; BOARD LIMIT (expected)" if info["breach"] else ""))
        ok = True
    except Fail as e:
        res, ok = f"FAIL  {e}", False
    except Exception as e:      # noqa: BLE001 - report every run
        res, ok = f"FAIL  {type(e).__name__}: {e}", False
    return board, fw, time.time() - t0, ok, res, info


def made_for(fw, board):
    """The build is made for the board: OpenSeplos's for the 48200 V11 and
    V10 (src/board.rs), Seplos's as the board's seplos_builds say."""
    if fw in OPENSEPLOS:
        return board in OPENSEPLOS_FOR[fw]
    return SEPLOS[fw][1] in boards.load(board)["seplos_builds"]


def write_summary(path, boards_, firmwares, results):
    """The matrix, firmware x board: the +40 A step's reading and its factor
    (1x = true), the highest CCL / DCL on CAN 0x351, and whether that is
    the expected one."""
    with open(path, "a") as f:
        f.write("### Board fixtures: the current each firmware reads (+40 A through the shunt) "
                "and the most it asks for (CCL / DCL; configured 180 A)\n\n")
        f.write("| Firmware | " + " | ".join(boards_) + " |\n")
        f.write("|---|" + "---|" * len(boards_) + "\n")
        for fw in firmwares:
            cells = []
            for b in boards_:
                if (b, fw) not in results:
                    cells.append("")
                    continue
                ok, res, info = results[(b, fw)]
                mark = "" if made_for(fw, b) else " ⚠"
                if ok:
                    lim = f"{info['ccl']:g} / {info['dcl']:g} A" + (" 🛑" if info["breach"] else "")
                    cells.append(f"{info['amps']:+.2f} A ({info['factor']:g}×), {lim}{mark}")
                else:
                    cells.append("❌ " + res[6:].replace("|", "/"))
            f.write(f"| {fw} | " + " | ".join(cells) + " |\n")
        f.write("\n1× reads the true current. 🛑 CCL or DCL above the board's current (the "
                "emulator's BOARD LIMIT). ⚠ a build not made for that board (a cross-flash), "
                "as expected. ❌ not the expected result.\n\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--elf", default=os.path.join(ROOT, "target", "thumbv7m-none-eabi", "release", "openseplos"))
    ap.add_argument("--out", default=None, help="keep the logs here (default: a temporary directory, "
                                                "kept when a run fails)")
    ap.add_argument("--elf-48200-v10", default=os.path.join(ROOT, "target", "48200-v10", "thumbv7m-none-eabi", "release", "openseplos"),
                    help="the --features board-48200-v10 build")
    for b in ("48100-v11", "48100-v10"):
        ap.add_argument(f"--elf-{b}", default=os.path.join(ROOT, "target", b, "thumbv7m-none-eabi", "release", "openseplos"),
                        help=f"the --features board-{b} build")
    ap.add_argument("--summary", default=None, help="append the matrix to FILE as Markdown")
    ap.add_argument("--only", default=None, help="comma-separated boards")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--timeout", type=float, default=600, help="wall seconds per run")
    a = ap.parse_args()
    ci = bool(os.environ.get("CI"))
    if not os.path.exists(a.elf):
        sys.exit(f"missing {a.elf} (cargo build-fw --release)")
    if not os.path.exists(a.elf_48200_v10):
        sys.exit(f"missing {a.elf_48200_v10} (cargo build-fw --release --features board-48200-v10 --target-dir target/48200-v10)")
    for b, e in (("48100-v11", a.elf_48100_v11), ("48100-v10", a.elf_48100_v10)):
        if not os.path.exists(e):
            sys.exit(f"missing {e} (cargo build-fw --release --features board-{b} --target-dir target/{b})")
    elfs = {"OpenSeplos 48200-v11": os.path.abspath(a.elf), "OpenSeplos 48200-v10": os.path.abspath(a.elf_48200_v10),
            "OpenSeplos 48100-v11": os.path.abspath(a.elf_48100_v11),
            "OpenSeplos 48100-v10": os.path.abspath(a.elf_48100_v10)}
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
            if fw in OPENSEPLOS:
                jobs.append((board, fw, elfs[fw]))
            elif os.path.exists(os.path.join(FW, SEPLOS[fw][0])):
                jobs.append((board, fw, os.path.join(FW, SEPLOS[fw][0])))
        jobs += [(board, fw, elfs[fw], True) for (b, fw) in LOST_PAGE if b == board]
    out = os.path.abspath(a.out) if a.out else tempfile.mkdtemp(prefix="board_fixtures.")
    os.makedirs(out, exist_ok=True)
    # the engine: LIBUNICORN_PATH, or the one emulator/engine/build.sh built (CI)
    env = dict(os.environ, LIBUNICORN_PATH=os.environ.get("LIBUNICORN_PATH", os.path.join(EMU, "engine", "build", "lib")))
    failed = 0
    results, lost_results = {}, {}
    with ThreadPoolExecutor(max_workers=a.jobs) as pool:
        for j, (board, fw, dt, ok, res, info) in zip(jobs, pool.map(
                lambda j: run_one(*j[:3], a, out, env, lost=len(j) > 3), jobs)):
            failed += not ok
            lost = len(j) > 3
            (lost_results if lost else results)[(board, fw)] = (ok, res, info)
            print(f"{board:10s} {fw + (' (page lost)' if lost else ''):33s} {dt:6.1f} s  {res}", flush=True)
    if a.summary:
        write_summary(a.summary, sel, [fw for fw in [*OPENSEPLOS, *SEPLOS]
                                       if any((b, fw) in results for b in sel)], results)
        if lost_results:
            with open(a.summary, "a") as f:
                f.write("**The calibration page lost** (erased; the build's default gain applies):\n\n"
                        "| Board | Firmware | Reads (+40 A) |\n|---|---|---|\n")
                for (b, fw), (ok, res, info) in sorted(lost_results.items()):
                    cell = f"{info['amps']:+.2f} A ({info['factor']:g}×)" if ok else "❌ " + res[6:]
                    f.write(f"| {b} | {fw} | {cell} |\n")
                f.write("\n")
    if ci and missing:
        print("SKIP (CI): without " + ", ".join(os.path.basename(m) for m in missing))
    print(f"logs: {out}")
    if not a.out and not failed:
        shutil.rmtree(out, ignore_errors=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
