#!/usr/bin/env python3
"""Replay every Modbus request Seplos BMS-Studio V2.0.0.1 can send against
the C firmware (V1.43l) and the Rust port in the emulator, and diff replies.

The request catalog comes from the decompiled app (DevBMSStudio.exe,
`DevBMSStudio.Common.GetRTUFrameClass`) and its register database
(`BMS/ProtocolRtu.dat`, tables PIA/PIB/PIC/SPA/SFA/SCA/PCT). Method names in
the comments below are the app's.

Each firmware runs in seplos_emu with its PC UART bridged to a TCP socket
(emu_bridge.py); this script is the TCP server and plays the PC tool, on
UART4 (RS485 #1, the PC port) for both:
  C    48200_APP_V1.43l.hex
  Rust target ELF
Both start as on the board, through the real Seplos bootloader
(firmware/seplos_bootloader.bin, --seplos-bootloader), after every reset
too: it leaves PRIMASK set, SysTick running and its 48 MHz PLL on, and then
starts the application (emu_bridge logs BOOTJUMP with that state).

Phases (each in a fresh emulator so writes can't leak into reads):
  read     every read the app performs (no side effects)
  write    parameter / name / SN / clock / protocol writes, each followed by
           the read the app does afterwards
  control  System Control buttons (0x1510-0x151B), one fresh emulator per
           button, followed by a 0x1000/0x1200 status read

Timing: every wait is in the emulator's guest time (emu_bridge
--clock-file), the same for both firmwares, so they are compared at the
same firmware time whatever the emulator's speed. Each emulator gets its
first request at START_MS of guest time; then every request has a slot of
REPLY_MS on a fixed schedule (sent at its start, the reply awaited inside
it), and the plans' settles move the schedule by guest seconds, so request
k goes out at the same guest time for both firmwares however fast either
answers. Wall-clock limits are only a safety net.
Each emulator starts from an empty EEPROM file of its own. A firmware reset
(System Reset) re-executes the emulator: the driver accepts its new
connection, waits START_MS again and sends the request the reset cut off.

Usage:
  tools/app_parity.py [--phase read|write|control|all] [--only SUBSTR]
                      [--rust ELF] [--c HEX] [--json OUT]
                      [--start-ms MS] [--reply-ms MS] [--rust-baud 115200]

--rust-baud 115200: the Rust firmware's UART4 at 115200 (its EEPROM setting,
Modbus 0xA008, seeded in its EEPROM file; the bridge's --host-baud), C at
19200 as always. The replies are compared as at 19200; the 0xA000 reads
differ by design only in 0xA008, which no BMS-Studio request reads.

Needs: emulator/ (seplos_emu.py + .venv, emulator/README.md), the engine
emulator/engine/build.sh builds (LIBUNICORN_PATH), emulator/bridge/emu_bridge.py,
and from your own board (not in the repository): firmware/seplos_bootloader.bin
and the C image firmware/48200_APP_V1.43l.hex (--c). Override with
SEPLOS_EMU_DIR, LIBUNICORN_PATH, SEPLOS_BRIDGE_PY.
"""

import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EMU_DIR = os.environ.get("SEPLOS_EMU_DIR", f"{REPO}/emulator")
UNICORN = os.environ.get("LIBUNICORN_PATH", f"{EMU_DIR}/engine/build/lib")
BRIDGE = os.environ.get("SEPLOS_BRIDGE_PY", f"{EMU_DIR}/bridge/emu_bridge.py")
C_HEX = f"{REPO}/firmware/48200_APP_V1.43l.hex"
RUST_ELF = f"{REPO}/target/thumbv7m-none-eabi/debug/openseplos"
BOOTLOADER = f"{REPO}/firmware/seplos_bootloader.bin"

ADDR = 0  # pack address (DIP switches) in the emulator, for both firmwares

# Guest time (ms), see the module docstring
START_MS = 10000   # first request of every emulator (start-up done)
REPLY_MS = 500     # request slot: the reply is awaited within it
READY_MS = 500     # reply wait of a ready probe
WALL_S = 900       # safety net for any single wait, wall seconds

# ---------------------------------------------------------------- frames ----


def crc16(b: bytes) -> bytes:
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])


def rd(fc, reg, n, addr=ADDR):
    return bytes([addr, fc, reg >> 8, reg & 0xFF, n >> 8, n & 0xFF])


def wr(fc, reg, n, data: bytes, addr=ADDR):
    return bytes([addr, fc, reg >> 8, reg & 0xFF, n >> 8, n & 0xFF, len(data)]) + data


def u16be(v):
    return bytes([(v >> 8) & 0xFF, v & 0xFF])


def ascii_pad(s, n):
    return s.encode()[:n].ljust(n, b"\0")


def clock(y, mo, d, h, mi, s):
    # ReqSetBoardTimeFrame: year LE, month, day, hour, min, sec, 0xFF
    return bytes([y & 0xFF, y >> 8, mo, d, h, mi, s, 0xFF])


# Register lists from ProtocolRtu.dat (SPA = 0x1300 ints, SFA = 0x1400 bits)
SPA = sorted(int(a, 16) for a in (
    "1300 1301 1302 1303 1304 1305 1306 1307 1308 1309 130A 130B 130C 130D 130E 130F "
    "1310 1311 1312 1313 1314 1315 1316 1317 1318 1319 131A 131B 131C 131D 131E 131F "
    "1320 1321 1322 1323 1324 1325 1326 1327 1328 1329 132A 132B 132C 132D 132E 132F "
    "1330 1331 1332 1333 1334 1335 1336 1337 1338 1339 133A 133B 133C 133D 133E 133F "
    "1340 1341 1342 1343 1344 1345 1346 1347 1348 1349 134A 134B 134C 134D 134E 134F "
    "1350 1351 1352 1353 1354 1355 1356 1357 1358 1359 135A 135B 135C 135D 135E 135F "
    "1360 1361 1362 1363 1364 1365 1366 1367 1368 1369").split())
SFA = sorted(int(a, 16) for a in (
    "1400 1401 1402 1403 1404 1405 1406 1407 1408 1409 140A 140B 140C 140D 140E 140F "
    "1410 1411 1412 1413 1414 1415 1416 1417 1418 1419 141A 141B 141C 141D 141E 141F "
    "1420 1421 1422 1423 1424 1425 1426 1427 1428 1429 142A 142B 142C 142D 142E 142F "
    "1430 1431 1432 1433 1434 1435 1436 1437 1438 1439 143A 143B 143C 143D 143E 143F "
    "1440 1441 1442 1443 1444 1445 1446 1447 1448 1449 144A 144B 144C 144D 144E 144F").split())

STATUS = [("status PIA 0x1000", rd(4, 0x1000, 18)), ("status PIC 0x1200", rd(1, 0x1200, 144))]

READS = [
    # Link-up: ReqManuFactureFrame(pack) for each pack, then PreLinkOn
    ("link: identity 0x1700 n=51", rd(4, 0x1700, 51)),
    ("link: identity @0xE0 (ABU mode)", rd(4, 0x1700, 51, addr=0xE0)),
    ("link: cell count 0x1301 n=1", rd(4, 0x1301, 1)),
    # Polling: ReqPackInfoA/B/C
    ("poll: PIA 0x1000 n=18", rd(4, 0x1000, 18)),
    ("poll: PIB 0x1100 n=26", rd(4, 0x1100, 26)),
    ("poll: PIC 0x1200 n=144", rd(1, 0x1200, 144)),
    # Parameter Management: ReqIntParameterFrame / ReqBitParameterFrame / ReqDeviceNamesFrame
    ("params: SPA 0x1300 n=106", rd(4, 0x1300, 106)),
    ("params: SFA 0x1400 n=80", rd(1, 0x1400, 80)),
    ("params: part model 0x170A n=10", rd(4, 0x170A, 10)),
    # Other Settings: GetRTUS_NFrame, ReqPCSControlFrame
    ("other: BMS-SN 0x1715 n=15", rd(4, 0x1715, 15)),
    ("other: PACK-SN 0x1724 n=15", rd(4, 0x1724, 15)),
    ("other: PCS info 0x1800 n=35", rd(4, 0x1800, 35)),
    # Switch Control: ReqReadBoardTimeFrame
    ("switch: clock 0x1500 n=4", rd(4, 0x1500, 4)),
    # History Data: ReqHIAFrame(First/Next) - the count field is a command
    ("history: first 0x1600 n=0x55AA", rd(4, 0x1600, 0x55AA)),
    ("history: next 0x1600 n=0xAA55", rd(4, 0x1600, 0xAA55)),
]
# Per-item refresh: ReqSingleIntParamFrame / ReqSingleBitParamFrame
READS += [(f"params: single int 0x{a:04X}", rd(4, a, 1)) for a in SPA]
READS += [(f"params: single bit 0x{a:04X}", rd(1, a, 1)) for a in SFA]

WRITES = [
    # SetSingleIntParamFrame: cell count (0x1301) to its current value 16
    ("set int 0x1301 = 16", wr(16, 0x1301, 1, u16be(16))),
    ("  readback 0x1301", rd(4, 0x1301, 1)),
    # SetSingleBitParamFrame: one function switch
    ("set bit 0x1400 = 1", wr(15, 0x1400, 1, b"\x01")),
    ("  readback 0x1400", rd(1, 0x1400, 1)),
    # SetDeviceNamesFrame
    ("set part model 0x170A", wr(16, 0x170A, 10, ascii_pad("RUST-TEST-MODEL", 20))),
    ("  readback 0x170A", rd(4, 0x170A, 10)),
    # SetRTUS_NFrame
    ("set BMS-SN 0x1715", wr(16, 0x1715, 15, ascii_pad("BMSSN1234567890", 30))),
    ("  readback 0x1715", rd(4, 0x1715, 15)),
    ("set PACK-SN 0x1724", wr(16, 0x1724, 15, ascii_pad("PACKSN987654321", 30))),
    ("  readback 0x1724", rd(4, 0x1724, 15)),
    # ReqSetBoardTimeFrame (Set / Synchronize Time)
    ("set clock 0x1500", wr(16, 0x1500, 4, clock(2026, 11, 23, 9, 30, 0))),
    ("  readback 0x1500", rd(4, 0x1500, 4)),
    # ReqSetScheduleRecordFrame (Timing Record Start, interval 100)
    ("timing record start 0x1504", wr(16, 0x1504, 9,
        clock(2026, 11, 22, 16, 36, 31) + clock(2026, 11, 23, 16, 36, 31) + bytes([100, 0]))),
    ("timing record stop 0x1504", wr(16, 0x1504, 9,
        clock(2026, 11, 22, 16, 36, 31) + clock(2026, 11, 23, 16, 36, 31) + bytes([0, 0]))),
    # ReqAdjustFrame: zero calibration (attribute "Other" -> 0x55AA)
    ("calibrate zero 0x150D", wr(16, 0x150D, 1, u16be(0x55AA))),
    # SetPCSProtocolFrame: protocol 0 (Pylon CAN, the current one)
    ("set PCS protocol 0x1800 = 0", wr(16, 0x1800, 1, u16be(0))),
    ("  readback 0x1800", rd(4, 0x1800, 35)),
    # SetAllIntParamsFrame / SetAllBitParamsFrame ("Set all" on Parameter
    # Management) are replayed with the values just read, see run_phase().
]

# SetTeleCtrlFrame: SCA ControlInfo rows. OnOff -> 0x55AA, OffOn -> 0xAA55,
# Simple -> 0x55AA. Names are the app's (English captions, typos kept).
CONTROLS = [
    ("Discharging FETs Off", 0x1510, 0x55AA),
    ("Discharging FETs On", 0x1510, 0xAA55),
    ("Charging FETs Off", 0x1511, 0x55AA),
    ("Current Limit FETs Off", 0x1512, 0x55AA),
    ("Precharging FETs On (hidden)", 0x1513, 0xAA55),
    ("Heater FETs On", 0x1514, 0xAA55),
    ("Charging FETs On", 0x1515, 0xAA55),
    ("Running Data Clear", 0x1516, 0x55AA),
    ("System Power Off", 0x1517, 0x55AA),
    ("System Reset", 0x1518, 0x55AA),
    ("Parameter Reset", 0x151B, 0x55AA),
]

# ------------------------------------------------------------- emulator ----


class Lost(Exception):
    """The emulator's connection dropped: a firmware reset re-executes it."""


def settings_record(uart4_baud):
    """OpenSeplos's settings record (src/storage/settings.rs, EEPROM 88):
    the defaults with this UART4 baud (byte 6 bits 6-7: 0 19200, 1 115200)."""
    r = bytearray(b"ST\x01\x0f\x00\x00\x00")
    r[6] = {19200: 0, 115200: 1}[uart4_baud] << 6
    chk = 0x5A
    for x in r:
        chk ^= x
    return bytes(r) + bytes([chk])


class Emu:
    def __init__(self, fw, uart, port, log, tmp, baud=19200):
        self.clock = os.path.join(tmp, f"clock_{port}")
        eeprom = os.path.join(tmp, f"eeprom_{port}.bin")
        for p in (self.clock, eeprom):
            if os.path.exists(p):
                os.remove(p)
        extra = []
        if baud != 19200:
            # The Rust firmware's UART4 at this baud: its setting in the
            # EEPROM, and the bridge's host side at the same rate.
            img = bytearray(0x10000)
            img[88:96] = settings_record(baud)
            open(eeprom, "wb").write(img)
            extra = ["--host-baud", str(baud)]
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(1)
        env = dict(os.environ, LIBUNICORN_PATH=UNICORN)
        self.proc = subprocess.Popen(
            ["uv", "run", "--no-sync", BRIDGE, fw, "--bridge", f"127.0.0.1:{port}", "--uart", uart,
             "--clock-file", self.clock, "--eeprom", eeprom, "--seplos-bootloader", BOOTLOADER] + extra,
            cwd=EMU_DIR, env=env, stdout=log, stderr=subprocess.STDOUT)
        self.sock = None
        self.epoch = None
        self.resets = 0
        self._accept()

    def _read_clock(self):
        try:
            ms, epoch = open(self.clock).read().split()
            return int(ms), epoch
        except (OSError, ValueError):
            return None, None

    def _accept(self):
        """Take the emulator's (next) connection and its clock epoch."""
        old = self.epoch
        if self.sock:
            self.sock.close()
        # Short accept timeouts, so an emulator that died (a bad path, a
        # Python error) ends the run at once instead of after WALL_S. A reset
        # is not an exit: emu_bridge re-executes itself in the same process.
        self.srv.settimeout(0.5)
        t0 = time.time()
        while True:
            try:
                self.sock, _ = self.srv.accept()
                break
            except socket.timeout:
                self._check_alive()
                if time.time() - t0 > WALL_S:
                    raise TimeoutError("the emulator did not connect")
        self.sock.settimeout(0.02)
        t0 = time.time()
        while time.time() - t0 < WALL_S:
            ms, epoch = self._read_clock()
            if epoch is not None and epoch != old:
                self.epoch = epoch
                return
            self._check_alive()
            time.sleep(0.005)
        raise TimeoutError("no guest clock from the emulator")

    def _check_alive(self):
        rc = self.proc.poll()
        if rc is not None:
            raise RuntimeError(f"the emulator exited with {rc} before connecting (its output: --log)")

    def guest_ms(self):
        """Guest time of this connection's emulator process; Lost once it
        has restarted (the clock file then carries a new epoch)."""
        ms, epoch = self._read_clock()
        if epoch != self.epoch:
            raise Lost()
        return ms

    def settle(self, ms):
        """Wait `ms` of guest time."""
        t_end, t0 = self.guest_ms() + ms, time.time()
        while self.guest_ms() < t_end and time.time() - t0 < WALL_S:
            time.sleep(0.005)

    def xfer(self, frame: bytes, reply_ms=None) -> bytes:
        """Send a frame; the reply, waiting up to reply_ms (default REPLY_MS)
        of guest time. Raises Lost when the connection drops (a reset)."""
        reply_ms = REPLY_MS if reply_ms is None else reply_ms
        frame = frame + crc16(frame)
        try:
            while True:
                d = self.sock.recv(4096)
                if not d:
                    raise Lost()
        except (socket.timeout, BlockingIOError):
            pass
        except OSError as e:
            raise Lost() from e
        try:
            self.sock.sendall(frame)
        except OSError as e:
            raise Lost() from e
        buf, g0, t0 = b"", self.guest_ms(), time.time()
        while self.guest_ms() - g0 < reply_ms and time.time() - t0 < WALL_S:
            try:
                d = self.sock.recv(4096)
                if not d:
                    raise Lost()
                buf += d
            except socket.timeout:
                pass
            except OSError as e:
                raise Lost() from e
            if len(buf) >= 5 and crc16(buf[:-2]) == buf[-2:]:
                time.sleep(0.05)  # catch trailing bytes
                try:
                    buf += self.sock.recv(4096)
                except (socket.timeout, BlockingIOError):
                    pass
                except OSError:
                    pass
                break
        return buf

    def wait_ready(self):
        """An answer to a 0x1000 read (probed from START_MS - 2 s), then
        guest time START_MS: the schedule starts there for both firmwares
        (later only for one that is not answering yet)."""
        self.settle(max(0, START_MS - 2000 - self.guest_ms()))
        t0 = time.time()
        while time.time() - t0 < WALL_S:
            if self.xfer(rd(4, 0x1000, 18), reply_ms=READY_MS):
                self.settle(max(0, START_MS - self.guest_ms()))
                return True
        return False

    def reconnect(self):
        """After a reset: the restarted emulator's connection, ready."""
        self.resets += 1
        self._accept()
        return self.wait_ready()

    def close(self):
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        if self.sock:
            self.sock.close()
        self.srv.close()


# ---------------------------------------------------------------- decode ----


def describe(req: bytes, rsp: bytes) -> str:
    if not rsp:
        return "NO REPLY"
    if crc16(rsp[:-2]) != rsp[-2:]:
        return f"BAD CRC {rsp.hex()}"
    if rsp[1] & 0x80:
        return {1: "EXC 01 illegal function", 2: "EXC 02 illegal address",
                3: "EXC 03 illegal value", 0x81: "EXC 81 no history"}.get(rsp[2], f"EXC {rsp[2]:02X}")
    if rsp[1] in (1, 4):
        return f"{rsp[2]} B {rsp[3:-2].hex()}"
    return f"ack {rsp[2:-2].hex()}"


def run_phase(name, fw, uart, port, steps, log, baud=19200):
    tmp = tempfile.mkdtemp(prefix="app_parity_")
    emu = Emu(fw, uart, port, log, tmp, baud)
    out = []
    try:
        try:
            ready = emu.wait_ready()
        except Lost:
            ready = emu.reconnect()
        if not ready:
            return [(n, f.hex() if isinstance(f, bytes) else "", "EMULATOR NOT READY") for n, f in steps]
        at = emu.guest_ms()  # the schedule (guest ms)
        for n, f in steps:
            if isinstance(f, (int, float)):
                at += f * 1000
                continue
            if callable(f):
                f = f(out)
            rsp = b""
            for attempt in (0, 1):
                try:
                    emu.settle(max(0, at - emu.guest_ms()))
                    rsp = emu.xfer(f, reply_ms=REPLY_MS)
                    break
                except Lost:
                    # A reset: the restarted firmware, at START_MS of its
                    # new boot, gets the request the reset cut off
                    emu.reconnect()
                    at = emu.guest_ms()
            at += REPLY_MS
            out.append((n, f.hex(), describe(f, rsp)))
    finally:
        emu.close()
        shutil.rmtree(tmp, ignore_errors=True)
    return out


def set_all_steps():
    """Set-all frames built from the values the firmware itself reported."""
    def spa_from_read(out):
        r = next(x for x in out if x[0] == "  read all SPA")[2]
        data = bytes.fromhex(r.split(" B ")[1]) if " B " in r else bytes(212)
        return wr(16, 0x1300, 106, data)

    def sfa_from_read(out):
        r = next(x for x in out if x[0] == "  read all SFA")[2]
        data = bytes.fromhex(r.split(" B ")[1]) if " B " in r else bytes(10)
        return wr(15, 0x1400, 80, data)

    return [("  read all SPA", rd(4, 0x1300, 106)), ("set all int params 0x1300 n=106", spa_from_read),
            ("  read all SFA", rd(1, 0x1400, 80)), ("set all bit params 0x1400 n=80", sfa_from_read),
            ("  readback SPA", rd(4, 0x1300, 106))]


# 0x1000 word names (ProtocolRtu.dat PIA, English captions)
PIA_NAMES = ["Battery voltage", "Current", "Remaining capacity", "Total capacity",
             "Total discharge capacity", "SOC", "SOH", "Cycle", "Avg cell voltage",
             "Avg cell temp", "Max cell voltage", "Min cell voltage", "Max cell temp",
             "Min cell temp", "System events", "Max discharge current",
             "Max charge current", "Extern voltage"]


def _payload(r):
    return bytes.fromhex(r.split(" B ")[1]) if " B " in r else None


def effect(rows):
    """What a control command changed: 0x1000 words and 0x1200 bits."""
    d = {n: r for n, _, r in rows}
    out = []
    for key, kind in (("PIA 0x1000", "w"), ("PIC 0x1200", "b")):
        a, b = _payload(d.get(f"before status {key}", "")), _payload(d.get(f"after status {key}", ""))
        if a is None or b is None:
            out.append(f"{key}: no reply")
            continue
        if kind == "w":
            for i in range(0, min(len(a), len(b)), 2):
                if a[i:i + 2] != b[i:i + 2]:
                    out.append(f"{PIA_NAMES[i // 2]} {int.from_bytes(a[i:i+2], 'big')}->{int.from_bytes(b[i:i+2], 'big')}")
        else:
            for i in range(min(len(a), len(b))):
                if a[i] != b[i]:
                    out.append(f"0x12{i * 8:02X} byte {i}: {a[i]:02x}->{b[i]:02x}")
    return "; ".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", default="read", choices=["read", "write", "control", "all"])
    ap.add_argument("--only", help="only steps whose name contains this")
    ap.add_argument("--rust", default=RUST_ELF)
    ap.add_argument("--c", default=C_HEX)
    ap.add_argument("--json")
    ap.add_argument("--log", default="/dev/null", help="emulator output")
    ap.add_argument("--diff-only", action="store_true")
    ap.add_argument("--start-ms", type=int, default=START_MS, help="guest ms of the first request")
    ap.add_argument("--reply-ms", type=int, default=REPLY_MS, help="guest ms of a request slot")
    ap.add_argument("--rust-baud", type=int, default=19200, choices=[19200, 115200],
                    help="the Rust firmware's UART4 baud (its EEPROM setting, 0xA008); C stays at 19200")
    a = ap.parse_args()
    # The emulators run in EMU_DIR: a path relative to here would not resolve.
    for k in ("rust", "c"):
        p = os.path.abspath(getattr(a, k))
        if not os.path.isfile(p):
            ap.error(f"--{k}: no such file: {p}")
        setattr(a, k, p)
    globals().update(START_MS=a.start_ms, REPLY_MS=a.reply_ms)

    plans = []  # (label, steps)
    if a.phase in ("read", "all"):
        plans.append(("read", READS))
    if a.phase in ("write", "all"):
        plans.append(("write", WRITES + set_all_steps()))
    if a.phase in ("control", "all"):
        for n, reg, val in CONTROLS:
            plans.append((f"control {n}",
                          [("boot settle", 10.0)]
                          + [("before " + x, f) for x, f in STATUS]
                          + [(f"{n} 0x{reg:04X}={val:04X}", wr(16, reg, 1, u16be(val))), ("settle", 3.0)]
                          + [("after " + x, f) for x, f in STATUS]))
    if a.only:
        plans = [(l, st if a.only in l else [s for s in st if a.only in s[0]]) for l, st in plans]
        plans = [p for p in plans if p[1]]

    log = open(a.log, "ab")
    results, ndiff, nsame = [], 0, 0
    for label, steps in plans:
        print(f"== {label} ({len(steps)} requests)", flush=True)
        c = run_phase(label, a.c, "uart4", 9701, steps, log)
        r = run_phase(label, a.rust, "uart4", 9702, steps, log, a.rust_baud)
        for (n, req, cr), (_, _, rr) in zip(c, r):
            same = cr == rr
            nsame += same
            ndiff += not same
            results.append({"phase": label, "name": n, "request": req, "c": cr, "rust": rr, "same": same})
            if same and a.diff_only:
                continue
            mark = "  ok  " if same else " DIFF "
            print(f"{mark}{n}")
            if not same:
                print(f"        C    {cr}")
                print(f"        Rust {rr}")
        if label.startswith("control "):
            ce, re_ = effect(c), effect(r)
            ok = ce == re_
            print(f"  {'ok  ' if ok else 'DIFF'} effect")
            if not ok:
                print(f"        C    {ce or 'no change'}")
                print(f"        Rust {re_ or 'no change'}")
            results.append({"phase": label, "name": "effect", "c": ce, "rust": re_, "same": ok})
    print(f"\n{nsame} same, {ndiff} different")
    if a.json:
        json.dump(results, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    sys.exit(main())
