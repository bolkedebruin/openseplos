#!/usr/bin/env python3
"""A whole 256 KB flash file (seplos_emu --flash-file) with the boot stand-in
in place of the Seplos bootloader: the OpenSeplos bootloader's path without
any Seplos bytes, for the emulator and CI.

    mkflash.py --app APP --out flash.bin [--dir DIR] [--slots a|ab|none]
               [--no-stage0] [--keep-window] [--pack-addr N]
               [--marker osbl|boot|erased|osbl+boot] [--stub BIN]
               [--region-out region.bin]

The 32 KB region as `tools/osbl/osbl.py region` makes it, with the
stand-in (emulator/bootstub/build/bootstub.bin, built when missing, or
--stub) in place of the boot-window bootloader: the zero-erase install
(osbl.py install_ops) applied to it: the landing pad and stage 0 (s1; not
with --no-stage0), the slots from DIR (default target/osbl, `python3
tools/osbl/osbl.py build`) with their commit records and pack log (s2), the
window's two zero-writes (s3, s4; not with --keep-window). Then osbl.py
`flash`: the application at 0x08008000 and the marker page (default osbl:
word 0 not "BOOT" plus the AppRecord, the installed state).

Run it with the stand-in at 0x08000000 too, so the emulator starts from it:

    seplos_emu.py APP --seplos-bootloader emulator/bootstub/build/bootstub.bin \\
        --flash-file flash.bin [--trace-boot]
"""
import argparse
import importlib.util
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))


def osbl():
    spec = importlib.util.spec_from_file_location("osbl", os.path.join(ROOT, "tools", "osbl", "osbl.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def stub_image(path):
    if path is None:
        path = os.path.join(HERE, "build", "bootstub.bin")
        if not os.path.exists(path) or os.path.getmtime(path) < os.path.getmtime(os.path.join(HERE, "bootstub.S")):
            subprocess.run([os.path.join(HERE, "build.sh")], check=True, stdout=subprocess.DEVNULL)
    img = open(path, "rb").read()
    if len(img) != 0x8000 or b"OpenSeplos boot stand-in" not in img[:0x400]:
        raise SystemExit(f"{path}: not the boot stand-in (32 KB)")
    return bytearray(img)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--app", required=True, help="the application: ELF, Intel HEX or .ehex")
    ap.add_argument("--out", required=True, help="the flash file to write")
    ap.add_argument("--dir", default=os.path.join(ROOT, "target", "osbl"), help="osbl.py build's output")
    ap.add_argument("--slots", default="a", choices=["a", "ab", "none"])
    ap.add_argument("--no-stage0", action="store_true", help="no landing pad and stage 0 (s1)")
    ap.add_argument("--keep-window", action="store_true",
                    help="the window's pop not zeroed (s3, s4): marker not \"BOOT\" -> the download loop")
    ap.add_argument("--pack-addr", default="0")
    ap.add_argument("--marker", default="osbl", choices=["osbl", "boot", "erased", "osbl+boot"])
    ap.add_argument("--stub", default=None, help="the stand-in image (default: built from bootstub.S)")
    ap.add_argument("--region-out", default=None, help="also write the 32 KB region here")
    a = ap.parse_args()

    ob = osbl()
    img = stub_image(a.stub)
    slots = "" if a.slots == "none" else a.slots
    for step, addr, v in ob.install_ops(a.dir, int(a.pack_addr, 0), slots):
        if step.startswith("s1") and a.no_stage0 or step.startswith(("s3", "s4")) and a.keep_window:
            continue
        old = ob.hw_at(img, addr)
        if not (old == 0xFFFF or v == 0):       # as the flash allows it
            raise SystemExit(f"{step}: 0x{v:04X} over 0x{old:04X} at 0x{addr:08X}")
        ob.put(img, addr, struct.pack("<H", v))
    with tempfile.TemporaryDirectory() as d:
        region = a.region_out or os.path.join(d, "region.bin")
        open(region, "wb").write(img)
        ob.flash({"--region": region, "--app": a.app, "--out": a.out, "--marker": a.marker})


if __name__ == "__main__":
    sys.exit(main())
