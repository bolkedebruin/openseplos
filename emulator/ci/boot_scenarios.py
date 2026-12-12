#!/usr/bin/env python3
"""The boot and update paths in the emulator, without any Seplos binary:
pass/fail checks for CI (and for a developer before a flash).

    python3 emulator/ci/boot_scenarios.py [--elf ELF] [--osbl DIR] [--out DIR]
                                          [--only NAME[,NAME..]] [--keep]

Scenarios (each a fresh emulator process, its own flash and EEPROM files):

  direct    the application started directly from its vector table (no
            boot image): it boots, sends its CAN frames
  stub      the boot stand-in with marker "BOOT": the application with the
            Seplos contract; the same CAN frames as `direct`
  stage0    the installed state (emulator/bootstub/mkflash.py): stand-in ->
            window -> stage 0 -> slot A -> application
  download  an application download through the Rust bootloader:
            bridge/fwupdate.py --enter-bootloader --verify over the
            bridge's TCP port (0x1519, reset, stage 0, slot A's download
            mode, RFL/WFE/WFD/WFG, the new application answers 0x1700)
  slot      slot B written through the running firmware: tools/blupdate.py
            --tcp send (after slot A has confirmed its start), then the next
            power-on starts slot B
  seplos    local only: the application through firmware/seplos_bootloader.bin
            (from your own board, or SEPLOS_BOOTLOADER=path).
            Required on a local run: absent, it fails. Skipped only in CI
            (CI set, as GitHub Actions does), which has no Seplos binaries.

Needs: the engine and the venv (emulator/README.md), the release ELF
(cargo build-fw --release), the bootloader images (python3
tools/osbl/osbl.py build), GNU binutils for arm-none-eabi, defmt-print on
PATH (the firmware's log, decoded).
"""
import argparse
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time

EMU = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.dirname(EMU)
STUB = os.path.join(EMU, "bootstub", "build", "bootstub.bin")
SEPLOS_BL = os.environ.get("SEPLOS_BOOTLOADER") or os.path.join(ROOT, "firmware", "seplos_bootloader.bin")


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Run:
    def __init__(self, args, out):
        self.a, self.out = args, out
        self.env = dict(os.environ, PYTHONUNBUFFERED="1",
                        LIBUNICORN_PATH=os.environ.get("LIBUNICORN_PATH",
                                                       os.path.join(EMU, "engine", "build", "lib")))

    def path(self, name):
        return os.path.join(self.out, name)

    def emu_cmd(self, name, extra, bridge=None):
        script = [os.path.join(EMU, "bridge", "emu_bridge.py")] if bridge else [os.path.join(EMU, "seplos_emu.py")]
        cmd = ["uv", "run", "--project", EMU, "--no-sync"] + script + [self.a.elf, "-v",
               "--eeprom", self.path(f"{name}.eeprom")] + extra
        if bridge:
            cmd += ["--bridge", f"127.0.0.1:{bridge}"]
        return cmd

    def emulate(self, name, extra, stop_ms):
        """One run to stop_ms of guest time; its output."""
        cmd = self.emu_cmd(name, extra + ["--stop-ms", str(stop_ms)])
        with open(self.path(f"{name}.log"), "w") as log:
            subprocess.run(cmd, cwd=self.out, env=self.env, stdout=log, stderr=subprocess.STDOUT,
                           timeout=self.a.timeout, check=True)
        return open(self.path(f"{name}.log")).read()

    def flash(self, name, *extra):
        f = self.path(f"{name}.flash")
        subprocess.run([sys.executable, os.path.join(EMU, "bootstub", "mkflash.py"), "--app", self.ehex,
                        "--out", f, "--dir", self.a.osbl, *extra], check=True, stdout=subprocess.DEVNULL)
        return f

    @property
    def ehex(self):
        e = self.path("app.ehex")
        if not os.path.exists(e):
            subprocess.run([sys.executable, os.path.join(ROOT, "tools", "mkimage.py"), self.a.elf, e],
                           check=True, stdout=subprocess.DEVNULL)
        return e


def can_frames(log):
    return re.findall(r"CAN TX CAN2: (ID=0x[0-9A-F]+ \[\d\] [0-9a-f]*)", log)


def boots(log):
    return re.findall(r"seplos_emu: boot: (.+?) at ([\d.]+) ms", log)


def expect(cond, what):
    if not cond:
        raise AssertionError(what)


# ------------------------------------------------------------- scenarios ---

def sc_direct(r):
    log = r.emulate("direct", [], 15000)
    expect("the application starts directly" in log, "no direct-start line")
    expect("OpenSeplos" in log and "Start-up complete" in log, "the application did not start up")
    r.direct_can = can_frames(log)
    expect(len(r.direct_can) > 100, f"only {len(r.direct_can)} CAN frames")
    return f"{len(r.direct_can)} CAN frames in 15 s"


def sc_stub(r):
    log = r.emulate("stub", ["--seplos-bootloader", STUB, "--trace-boot"], 15000)
    expect('marker word "BOOT"' in log, "the stand-in did not see BOOT")
    expect([b for b, _ in boots(log)][-1:] == ["app"], f"boot path {boots(log)}")
    can = can_frames(log)
    if getattr(r, "direct_can", None):
        n = min(len(can), len(r.direct_can)) - 2
        expect(can[:n] == r.direct_can[:n], "CAN frames differ from the direct start")
    return f"app at {boots(log)[-1][1]} ms, {len(can)} CAN frames (as direct)"


def sc_stage0(r):
    f = r.flash("stage0")
    log = r.emulate("stage0", ["--seplos-bootloader", STUB, "--flash-file", f, "--trace-boot"], 15000)
    path = [b for b, _ in boots(log)]
    expect(path[-3:] == ["stage 0", "slot A", "app"], f"boot path {path}")
    expect("started by the Rust bootloader in slot 0" in log, "the app did not see the Rust bootloader")
    expect(len(can_frames(log)) > 100, "too few CAN frames")
    return " > ".join(f"{'stand-in' if b == 'Seplos bootloader' else b} {t} ms" for b, t in boots(log))


def bridged(r, name, flash, port, stop_ms):
    cmd = r.emu_cmd(name, ["--seplos-bootloader", STUB, "--flash-file", flash, "--trace-boot",
                           "--stop-ms", str(stop_ms)], bridge=port)
    log = open(r.path(f"{name}.log"), "w")
    return subprocess.Popen(cmd, cwd=r.out, env=r.env, stdout=log, stderr=subprocess.STDOUT)


def stop(p):
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            p.kill()


def sc_download(r):
    f = r.flash("download")
    port = free_port()
    emu = bridged(r, "download", f, port, 600000)
    up = None
    try:
        # Slot A is freshly installed (tried, not confirmed): a reset before
        # the application confirms it (60 s healthy) fails its trial by
        # design (bootloader/DESIGN.md, "The trial"), and stage 0 falls back
        # to the Seplos download mode, which the stand-in does not model. A
        # real pack's slot is confirmed; wait for that state, as sc_slot does.
        t_end = time.time() + r.a.timeout
        while "bootloader slot 0 confirmed" not in open(r.path("download.log")).read():
            expect(time.time() < t_end and emu.poll() is None, "slot A never confirmed its start")
            time.sleep(1)
        with open(r.path("download.updater.log"), "w") as ulog:
            up = subprocess.Popen([sys.executable, os.path.join(EMU, "bridge", "fwupdate.py"), r.ehex,
                                   "--port", str(port), "--enter-bootloader", "--verify"],
                                  stdout=ulog, stderr=subprocess.STDOUT, env=r.env)
            rc = up.wait(r.a.timeout)
    finally:
        if up:
            up.kill()
        stop(emu)
    ulog = open(r.path("download.updater.log")).read()
    log = open(r.path("download.log")).read()
    expect(rc == 0, f"fwupdate exit {rc}: {ulog[-400:]}")
    expect("WFG -> B" in ulog and "0x1700 identity:" in ulog, "no WFG or no 0x1700 answer after it")
    path = [b for b, _ in boots(log)]
    expect(path.count("slot A") >= 2 and path[-1] == "app", f"boot path {path}")
    wfd = re.search(r"WFD x (\d+)", ulog)
    return f"{wfd.group(1) if wfd else '?'} WFD, new app at {boots(log)[-1][1]} ms, 0x1700 answered"


def sc_slot(r):
    f = r.flash("slot")
    port = free_port()
    emu = bridged(r, "slot", f, port, 600000)
    out = []
    try:
        t_end = time.time() + r.a.timeout
        while "bootloader slot 0 confirmed" not in open(r.path("slot.log")).read():
            expect(time.time() < t_end and emu.poll() is None, "slot A never confirmed its start")
            time.sleep(1)
        imgs = [os.path.join(r.a.osbl, "slot_a.bin"), os.path.join(r.a.osbl, "slot_b.bin")]
        for _ in range(20):
            p = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "blupdate.py"), "--tcp", str(port),
                                "send", *imgs], capture_output=True, text=True, timeout=r.a.timeout)
            out.append(p.stdout + p.stderr)
            if p.returncode == 0:
                break
            time.sleep(3)
    finally:
        stop(emu)
    text = "".join(out)
    open(r.path("slot.blupdate.log"), "w").write(text)
    expect("verified: slot B = the file" in text, f"blupdate: {text[-400:]}")
    log = r.emulate("slot.next", ["--seplos-bootloader", STUB, "--flash-file", f, "--trace-boot"], 3000)
    path = [b for b, _ in boots(log)]
    expect(path[-3:] == ["stage 0", "slot B", "app"], f"next power-on: {path}")
    return "slot B written and verified; next power-on: stage 0 > slot B > app"


def sc_seplos(r):
    if not os.path.exists(SEPLOS_BL):
        if os.environ.get("CI"):
            return None
        raise RuntimeError(f"no {SEPLOS_BL}: put the Seplos bootloader there (local runs always "
                           "run it; firmware/README.md) or set SEPLOS_BOOTLOADER")
    log = r.emulate("seplos", ["--seplos-bootloader", SEPLOS_BL, "--trace-boot"], 15000)
    expect([b for b, _ in boots(log)][-1:] == ["app"], f"boot path {boots(log)}")
    return f"app at {boots(log)[-1][1]} ms, {len(can_frames(log))} CAN frames"


SCENARIOS = [("direct", sc_direct), ("stub", sc_stub), ("stage0", sc_stage0),
             ("download", sc_download), ("slot", sc_slot), ("seplos", sc_seplos)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--elf", default=os.path.join(ROOT, "target", "thumbv7m-none-eabi", "release", "openseplos"))
    ap.add_argument("--osbl", default=os.path.join(ROOT, "target", "osbl"), help="tools/osbl/osbl.py build's output")
    ap.add_argument("--out", default=None, help="keep the logs and files here (default: a temporary directory)")
    ap.add_argument("--only", default=None, help="comma-separated scenario names")
    ap.add_argument("--timeout", type=float, default=600, help="wall seconds per step")
    a = ap.parse_args()
    a.elf = os.path.abspath(a.elf)
    a.osbl = os.path.abspath(a.osbl)
    for p in (a.elf, os.path.join(a.osbl, "slot_a.bin")):
        if not os.path.exists(p):
            sys.exit(f"missing {p} (cargo build-fw --release; python3 tools/osbl/osbl.py build)")
    if not shutil.which("defmt-print"):
        sys.exit("defmt-print not on PATH (cargo install defmt-print --version 1.0.0 --locked): "
                 "the checks read the firmware's decoded log")
    subprocess.run([os.path.join(EMU, "bootstub", "build.sh")], check=True, stdout=subprocess.DEVNULL)
    out = os.path.abspath(a.out) if a.out else tempfile.mkdtemp(prefix="boot_scenarios.")
    os.makedirs(out, exist_ok=True)
    r = Run(a, out)
    only = set(a.only.split(",")) if a.only else None
    failed = 0
    for name, fn in SCENARIOS:
        if only and name not in only:
            continue
        t0 = time.time()
        try:
            res = fn(r)
            status = "SKIP (CI: no firmware/seplos_bootloader.bin)" if res is None else f"ok    {res}"
        except Exception as e:      # noqa: BLE001 - report every scenario
            status = f"FAIL  {e}"
            failed += 1
        print(f"{name:9s} {time.time() - t0:6.1f} s  {status}", flush=True)
    print(f"logs: {out}")
    if not a.out and not failed:
        shutil.rmtree(out, ignore_errors=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
