#!/usr/bin/env python3
"""The firmware's protections in the emulator, pass/fail: battery scenarios
(scenarios.py) and injected sensor, bus and wiring faults, each checked
from outside the firmware, as an inverter, a PC tool and a meter on the
gate pins would see it.

    python3 emulator/ci/fault_scenarios.py [--elf ELF] [--out DIR]
                                           [--only NAME[,NAME..]] [--jobs N]
                                           [--timeout S] [--list]

Each scenario is one emulator process (ci/fault_probe.py around
seplos_emu.py; its own EEPROM, direct start, --fet-current) with the
config page ci/fault_config.json: the firmware's factory defaults
(src/config/defaults.rs), checked byte for byte first. What is checked:

  - the MOSFET gates: PA10 discharge, PA11 charge, PE13 current limiter,
    PD0 precharge (src/outputs/mosfet_drive.rs);
  - the status bits over Modbus, FC01 0x1200 = runtime+0x58..0x69
    (src/config/status_bits.rs; src/comms/modbus/REGISTERS.md);
  - the CAN frames to the inverter: 0x351 (CVL, CCL, DCL), Victron 0x35A
    (alarm / warning pairs, src/comms/can/victron.rs), Pylon 0x359/0x35C
    (src/comms/can/pylon.rs);
  - the firmware's log (defmt, decoded by the emulator with defmt-print);
  - timing, in guest ms since power-on: a protection within its
    configured delay plus a margin, the release where the firmware
    releases.

Thresholds and delays are the factory config's (cfg+0xNN below) and the
firmware's constants; each check names its source.

Needs: the engine and the venv (emulator/README.md), the release ELF
(cargo build-fw --release, with patches/apply.sh applied), defmt-print on
PATH.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

EMU = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.dirname(EMU)
CI = os.path.join(EMU, "ci")
CONFIG = os.path.join(CI, "fault_config.json")
# Battery scenarios beyond scenarios.py's built-in ones (--scenario-file)
BATTERY = os.path.join(CI, "fault_battery.json")

# ------------------------------------------------------------ the bits ---
# runtime+0x58.. as FC01 0x1200 returns them (src/config/status_bits.rs)
V_CELL_HIGH, V_CELL_OV, V_CELL_LOW, V_CELL_UV = 0x01, 0x02, 0x04, 0x08
V_PROTECTIONS = 0x02 | 0x08 | 0x20 | 0x80
T_CHG_HIGH, T_CHG_OT, T_CHG_LOW, T_CHG_UT = 0x01, 0x02, 0x04, 0x08
T_DSG_HIGH, T_DSG_OT, T_DSG_LOW, T_DSG_UT = 0x10, 0x20, 0x40, 0x80
T_PROTECTIONS = 0x02 | 0x08 | 0x20 | 0x80
A_MOSFET_HIGH, A_MOSFET_OT = 0x10, 0x20
A_PROTECTIONS = 0x02 | 0x08 | 0x20
I_CHG_HIGH, I_CHG_OC, I_DSG_HIGH, I_DSG_OC = 0x0001, 0x0002, 0x0008, 0x0010
I_DSG_OC2, I_SHORT = 0x0020, 0x0040
I_PROTECTIONS = 0x0002 | 0x0004 | 0x0010 | 0x0020 | 0x0040 | 0x0100 | 0x0200 | 0x0400 | 0x0800
S_SOC_LOW_PROT, S_CELL_DIFF_HIGH = 0x08, 0x10
M_DSG_FET, M_CHG_FET, M_LIM_FET = 0x01, 0x02, 0x04
M_CHG_FORCED_OFF, M_DSG_FORCED_OFF, M_STARTUP = 0x10, 0x20, 0x40
B_BALANCING = 0x01
F_NTC, F_AFE, F_WIRE_BREAK = 0x01, 0x02, 0x20

# Victron 0x35A items (pair numbers, src/comms/can/victron.rs `Item`)
VIC_HIGH_CELL_V, VIC_LOW_V, VIC_HIGH_T, VIC_LOW_T = 1, 2, 3, 4
VIC_HIGH_CHG_T, VIC_LOW_CHG_T, VIC_HIGH_DSG_I, VIC_HIGH_CHG_I = 5, 6, 7, 8
VIC_SHORT, VIC_INTERNAL, VIC_IMBALANCE = 10, 11, 12
VIC_ITEMS = (1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 12)
# Pylon 0x359 warning bits, 0x35C request bits (src/comms/can/pylon.rs)
PYL_LOW_VOLTAGE = 1 << 2
PYL_CHARGE_ENABLE, PYL_DISCHARGE_ENABLE = 0x80, 0x40

# The start-up window: both MOSFETs forced off until it is over
# (src/power/key.rs, rt+0x67 bit6), the discharge FET after its precharge;
# about 2.9 s in the emulator. Baseline checks start here.
STARTUP_MS = 3500


class Fail(AssertionError):
    pass


def expect(cond, what):
    if not cond:
        raise Fail(what)


# ------------------------------------------------------------- the trace ---

class Trace:
    """A finished run: the probe's events and the firmware's log lines."""

    def __init__(self, events, log):
        self.pins, self.coils, self.can, self.steps = {}, [], [], {}
        self.faults, self.afe_bal, self.mb_none, self.mb_total = {}, [], 0, 0
        self.keepalives = []
        self.end = 0.0
        for line in open(events):
            e = json.loads(line)
            t, k = e["t"], e["k"]
            self.end = max(self.end, t)
            if k == "pin":
                self.pins.setdefault(e["pin"], []).append((t, e["v"]))
            elif k == "mb":
                self.mb_total += 1
                if e["d"] is None:
                    self.mb_none += 1
                elif e["fc"] == 1:
                    self.coils.append((t, coil_fields(bytes.fromhex(e["d"]))))
            elif k == "can":
                self.can.append((t, e["id"], bytes.fromhex(e["d"])))
            elif k == "step":
                self.steps[e["i"]] = t
            elif k == "fault":
                self.faults.setdefault(e["name"], []).append(t)
            elif k == "afe_bal":
                self.afe_bal.append((t, e["reg"], e["v"]))
            elif k == "keepalive":
                self.keepalives.append(t)
        # the firmware's log: "RTT: <s> <LEVEL> <text>" (defmt-print, the
        # firmware's own clock, which runs on the guest clock)
        self.logs = []
        for line in open(log, errors="replace"):
            m = re.search(r"RTT: (\d+\.\d+) (TRACE|DEBUG|INFO|WARN|ERROR) +(.*)", line)
            if m:
                self.logs.append((float(m.group(1)) * 1000, m.group(2), m.group(3).rstrip()))

    # pins
    def pin(self, name, t):
        """The pin's level at t (the last change at or before t)."""
        v = 0
        for tc, vc in self.pins.get(name, []):
            if tc > t:
                break
            v = vc
        return v

    def pin_edge(self, name, v, after, before=None):
        """The first time after `after` the pin goes to v (or is v at `after`)."""
        if self.pin(name, after) == v:
            return after
        for tc, vc in self.pins.get(name, []):
            if tc > after and vc == v and (before is None or tc <= before):
                return tc
        return None

    def pin_steady(self, name, v, start, end):
        """The pin is v all through [start, end]."""
        return self.pin(name, start) == v and not any(
            start < tc <= end and vc != v for tc, vc in self.pins.get(name, []))

    def charge_path(self, t):
        return self.pin("PA11", t) or self.pin("PE13", t)

    # Modbus status bits
    def coil_first(self, pred, after, before=None):
        for t, c in self.coils:
            if t >= after and (before is None or t <= before) and pred(c):
                return t
        return None

    def coils_in(self, start, end):
        return [c for t, c in self.coils if start <= t <= end]

    # CAN
    def frames(self, fid, start=0.0, end=None):
        return [(t, d) for t, i, d in self.can if i == fid and t >= start and (end is None or t <= end)]

    def frame_first(self, fid, pred, after, before=None):
        for t, d in self.frames(fid, after, before):
            if pred(d):
                return t
        return None

    # log
    def log_first(self, pattern, after=0.0, levels=None):
        for t, lv, msg in self.logs:
            if t >= after and (levels is None or lv in levels) and re.search(pattern, msg):
                return t
        return None

    def log_lines(self, levels, start=0.0, end=None):
        return [(t, lv, m) for t, lv, m in self.logs
                if lv in levels and t >= start and (end is None or t <= end)]


def coil_fields(b):
    """FC01 0x1200 x 144: runtime+0x58..0x69 (src/config/types.rs)."""
    return dict(cell_low=b[0] | b[1] << 8, cell_high=b[2] | b[3] << 8, bal_mask=b[6] | b[7] << 8,
                state=b[8], v=b[9], t=b[10], a=b[11], i=b[12] | b[13] << 8, soc=b[14],
                mos=b[15], bal=b[16], fail=b[17])


def limits(d):
    """0x351: CVL, CCL, DCL (0.1 V, 0.1 A, 0.1 A; src/comms/can/frames.rs)."""
    return (int.from_bytes(d[0:2], "little"), int.from_bytes(d[2:4], "little"),
            int.from_bytes(d[4:6], "little"))


def vic(d, item, warning=False):
    """Victron 0x35A pair `item`: 1 = active, 2 = ok (src/comms/can/victron.rs)."""
    half = d[4:8] if warning else d[0:4]
    return (half[item // 4] >> (item % 4 * 2)) & 3


def vic_alarm(item):
    return lambda d: vic(d, item) == 1


def ms(t):
    return f"{t / 1000:.2f} s" if t is not None else "never"


# ------------------------------------------------------------ the checks ---

def no_protection(tr, start, end, allow_mos=0):
    """No protection, failure or forced-off MOSFET between start and end."""
    for c in tr.coils_in(start, end):
        expect(c["v"] & V_PROTECTIONS == 0, f"voltage protection 0x{c['v']:02X}")
        expect(c["t"] & T_PROTECTIONS == 0, f"temperature protection 0x{c['t']:02X}")
        expect(c["a"] & A_PROTECTIONS == 0, f"ambient/MOSFET protection 0x{c['a']:02X}")
        expect(c["i"] & I_PROTECTIONS == 0, f"current protection 0x{c['i']:04X}")
        expect(c["soc"] & S_SOC_LOW_PROT == 0, "SOC low protection")
        expect(c["fail"] == 0, f"failure 0x{c['fail']:02X}")
        expect(c["mos"] & (M_CHG_FORCED_OFF | M_DSG_FORCED_OFF) & ~allow_mos == 0,
               f"MOSFET forced off, rt+0x67 0x{c['mos']:02X}")


def no_vic_alarm(tr, start, end):
    for t, d in tr.frames(0x35A, start, end):
        for item in VIC_ITEMS:
            expect(vic(d, item) != 1, f"Victron 0x35A alarm pair {item} at {ms(t)}: {d.hex()}")


# The pins' events have the time of the GPIO write (ci/fault_probe.py), to
# the us. One pass of the pin driver writes PE13 before PA11, as C does
# (src/outputs/mosfet_drive.rs apply, C 0x0801058C): from the limiter back
# to the charge FET both are low for the 1-2 us between the two writes.
# The charge path is judged after the driver's writes have settled.
SETTLE_MS = 0.05


def fets_on(tr, start, end):
    """The discharge FET and the charge path (PA11, or PE13: the passive
    limiter, cfg+0xDA bit7) closed all through [start, end]."""
    expect(tr.pin_steady("PA10", 1, start, end), f"PA10 (discharge) not on through {ms(start)}..{ms(end)}")
    for tc, _ in [(start, None)] + tr.pins.get("PA11", []) + tr.pins.get("PE13", []):
        if start <= tc <= end:
            expect(tr.charge_path(tc + SETTLE_MS), f"charge path (PA11/PE13) open at {ms(tc)}")


def started(tr):
    """The start-up window ends and both FETs close (src/power/key.rs;
    src/outputs/mosfet_drive.rs: the discharge FET after its precharge)."""
    t = tr.coil_first(lambda c: c["mos"] & M_STARTUP, 0)
    expect(t is not None and t < STARTUP_MS, f"start-up complete at {ms(t)}")
    expect(tr.pin("PA10", STARTUP_MS) and tr.charge_path(STARTUP_MS), "FETs not on after start-up")
    expect(tr.mb_none <= 3, f"{tr.mb_none} of {tr.mb_total} Modbus requests unanswered")


def quiet_log(tr, start, end=None, allow=None):
    bad = [(t, lv, m) for t, lv, m in tr.log_lines(("WARN", "ERROR"), start, end)
           if not (allow and re.search(allow, m))]
    expect(not bad, f"log: {bad[0][1]} {bad[0][2]!r} at {ms(bad[0][0])}" if bad else "")


def baseline(tr, sc):
    """No protection anywhere: a normal pack in the scenario's range."""
    started(tr)
    no_protection(tr, STARTUP_MS, tr.end)
    fets_on(tr, STARTUP_MS, tr.end)
    no_vic_alarm(tr, STARTUP_MS, tr.end)
    for t, d in tr.frames(0x351, STARTUP_MS):
        expect(limits(d)[2] > 0, f"0x351 DCL 0 at {ms(t)}")
    quiet_log(tr, 0)
    n = len(tr.frames(0x351, STARTUP_MS))
    return f"no protection, FETs on, {n} x 0x351, {len(tr.coils)} status reads"


def chk_cell_ov(tr, sc):
    """Cell OV: cfg+0x1A 3650 mV, no delay counter (src/alarms/voltage.rs);
    the charge FET forced off (src/protection/faults.rs); released below
    cfg+0x18 3400 mV."""
    started(tr)
    s1, s2, s4 = tr.steps[1], tr.steps[2], tr.steps[4]
    # step 1, cell 4 at 3650 mV: the high alarm (> cfg+0x16 3500), no protection
    t = tr.coil_first(lambda c: c["v"] & V_CELL_HIGH and c["cell_high"] == 1 << 3, s1, s2)
    expect(t is not None, "no cell-high alarm for cell 4 at 3650 mV")
    no_protection(tr, STARTUP_MS, s2)
    # step 2, 3750 mV: OV protection, charge FET off, discharge FET on
    t_off = tr.pin_edge("PA11", 0, s2)
    expect(t_off is not None and t_off - s2 <= 1000, f"PA11 off {ms(t_off)} after OV at {ms(s2)}")
    expect(not tr.pin("PE13", t_off + 1), "PE13 on during OV")
    t_bit = tr.coil_first(lambda c: c["v"] & V_CELL_OV and c["mos"] & M_CHG_FORCED_OFF, s2)
    expect(t_bit is not None and t_bit - s2 <= 1500, f"OV bit / charge forced off at {ms(t_bit)}")
    expect(tr.pin_steady("PA10", 1, STARTUP_MS, tr.end), "PA10 (discharge) switched during OV")
    t_can = tr.frame_first(0x35A, vic_alarm(VIC_HIGH_CELL_V), s2)
    expect(t_can is not None and t_can - s2 <= 2500, f"0x35A HighCellVoltage alarm at {ms(t_can)}")
    for t, d in tr.frames(0x351, t_bit, s4):
        expect(limits(d)[1] == 0, f"0x351 CCL {limits(d)[1]} during OV at {ms(t)}")
    # step 3, 3600 mV: above the release, stays off
    expect(tr.pin_steady("PA11", 0, t_off, s4), "PA11 back on above cfg+0x18")
    # step 4, all at 3350 mV: released
    t_on = tr.pin_edge("PA11", 1, s4)
    expect(t_on is not None, "PA11 not back on below cfg+0x18")
    t_clr = tr.coil_first(lambda c: not c["v"] & V_CELL_OV and not c["mos"] & M_CHG_FORCED_OFF, s4)
    expect(t_clr is not None, "OV protection not released")
    expect(tr.frame_first(0x35A, lambda d: vic(d, VIC_HIGH_CELL_V) == 2, t_clr) is not None,
           "0x35A HighCellVoltage not back to ok")
    no_failure(tr)
    return f"PA11 off {t_off - s2:.0f} ms after 3750 mV, on again {ms(t_on - s4)} after 3350 mV"


def no_failure(tr, start=0.0):
    for t, c in tr.coils:
        if t >= start:
            expect(c["fail"] == 0, f"failure 0x{c['fail']:02X} at {ms(t)}")


def chk_cell_uv(tr, sc):
    """Cell UV: below cfg+0x22 2700 mV, no delay (src/alarms/voltage.rs);
    the discharge FET forced off; latched (cfg+0xDC bit4 clear) until a
    charge current (runtime+0x6F bit1 releases 0x61 bits 0x88)."""
    started(tr)
    s1, s2, s4 = tr.steps[1], tr.steps[2], tr.steps[4]
    t = tr.coil_first(lambda c: c["v"] & V_CELL_LOW and c["cell_low"] == 1 << 5, s1, s2)
    expect(t is not None, "no cell-low alarm (< cfg+0x1E 2900 mV) for cell 6")
    no_protection(tr, STARTUP_MS, s2)
    t_off = tr.pin_edge("PA10", 0, s2)
    expect(t_off is not None and t_off - s2 <= 1000, f"PA10 off at {ms(t_off)}, UV at {ms(s2)}")
    t_bit = tr.coil_first(lambda c: c["v"] & V_CELL_UV and c["mos"] & M_DSG_FORCED_OFF, s2)
    expect(t_bit is not None and t_bit - s2 <= 1500, f"UV bit at {ms(t_bit)}")
    expect(tr.charge_path(t_off + 100), "charge FET off during UV")
    if sc.get("protocol") == "pylon":
        return chk_uv_pylon(tr, s1, s2, s4, t_bit)
    t_can = tr.frame_first(0x35A, vic_alarm(VIC_LOW_V), s2)
    expect(t_can is not None and t_can - s2 <= 2500, f"0x35A LowVoltage alarm at {ms(t_can)}")
    for t, d in tr.frames(0x351, t_bit, s4):
        expect(limits(d)[2] == 0, f"0x351 DCL {limits(d)[2]} during UV at {ms(t)}")
    # step 3, 2600 mV at rest: latched
    expect(tr.pin_steady("PA10", 0, t_off, s4), "PA10 back on without a charge current")
    expect(all(c["v"] & V_CELL_UV for c in tr.coils_in(t_bit, s4)), "UV released without a charge current")
    # step 4, charging at 20 A: the charge direction (1 A for 10 ticks)
    # releases it, the discharge FET closes after its precharge
    t_on = tr.pin_edge("PA10", 1, s4)
    expect(t_on is not None and t_on - s4 <= 3000, f"PA10 on at {ms(t_on)} after the charge at {ms(s4)}")
    no_failure(tr)
    return f"PA10 off {t_off - s2:.0f} ms after 2400 mV, latched at rest, on {ms(t_on - s4)} into a charge"


def chk_uv_pylon(tr, s1, s2, s4, t_bit):
    """Pylon: 0x359 LowVoltage warning (cell low alarm), 0x35C discharge
    enable cleared with DCL 0 (src/comms/can/pylon.rs)."""
    t = tr.frame_first(0x359, lambda d: int.from_bytes(d[2:4], "little") & PYL_LOW_VOLTAGE, s1)
    expect(t is not None and t < s2 + 1000, f"0x359 LowVoltage warning at {ms(t)}")
    t_dis = tr.frame_first(0x35C, lambda d: not d[0] & PYL_DISCHARGE_ENABLE, s1)
    expect(t_dis is not None and t_dis - t_bit <= 2000, f"0x35C discharge enable cleared at {ms(t_dis)}")
    for t, d in tr.frames(0x35C, t_bit + 1000, s4):
        expect(not d[0] & PYL_DISCHARGE_ENABLE, f"0x35C discharge enabled during UV at {ms(t)}")
        expect(d[0] & PYL_CHARGE_ENABLE, f"0x35C charge disabled during UV at {ms(t)}")
    t_back = tr.frame_first(0x35C, lambda d: d[0] & PYL_DISCHARGE_ENABLE, s4)
    expect(t_back is not None, "0x35C discharge enable not back after the charge")
    return f"0x359 LowVoltage, 0x35C discharge disabled {ms(t_dis - s2)} after UV, back {ms(t_back - s4)} into a charge"


def oc_check(tr, sc, charge):
    """Over-current: cfg+0x2E 110 A / cfg+0x3A -110 A for more than
    cfg+0x30 / cfg+0x3C = 100 ticks (10.1 s) of the filtered current (20
    samples, src/measure/current.rs), src/alarms/current.rs; auto-release
    after cfg+0x46 = 600 ticks (60.1 s). The alarm (cfg+0x2C 105 A /
    cfg+0x38 -105 A) has no delay."""
    started(tr)
    s1 = tr.steps[1]
    fet, other = ("PA11", "PA10") if charge else ("PA10", "PA11")
    alarm, prot = (I_CHG_HIGH, I_CHG_OC) if charge else (I_DSG_HIGH, I_DSG_OC)
    t = tr.coil_first(lambda c: c["i"] & alarm, s1)
    expect(t is not None and t - s1 <= 2500, f"current alarm at {ms(t)}, 150 A from {ms(s1)}")
    if charge:
        # the passive limiter (cfg+0xDA bit7): at >= cfg+0x4C 100 A for
        # more than cfg+0x4E 10 ticks, charge through PE13 (mosfet_drive)
        t_lim = tr.pin_edge("PE13", 1, s1)
        expect(t_lim is not None and t_lim - s1 <= 3500 and not tr.pin("PA11", t_lim + 1),
               f"limiter (PE13) at {ms(t_lim)}")
    # the protection opens the whole charge path (PA11 and PE13) / PA10
    t_off = tr.pin_edge("PE13", 0, t_lim + 1) if charge else tr.pin_edge("PA10", 0, s1)
    label = "the charge path (PA11, PE13)" if charge else "PA10"
    expect(t_off is not None and 10100 <= t_off - s1 <= 12600,
           f"{label} off {ms(t_off - s1 if t_off else None)} after 150 A (expected 10.1-12.6 s)")
    expect(not (tr.charge_path(t_off + 1) if charge else tr.pin("PA10", t_off + 1)), f"{label} not off")
    t_bit = tr.coil_first(lambda c: c["i"] & prot, s1)
    expect(t_bit is not None and abs(t_bit - t_off) <= 600, f"OC protection bit at {ms(t_bit)}")
    expect(tr.pin_steady(other, 1, STARTUP_MS, tr.end), f"{other} switched during the over-current")
    item, lim = (VIC_HIGH_CHG_I, 1) if charge else (VIC_HIGH_DSG_I, 2)
    t_can = tr.frame_first(0x35A, vic_alarm(item), t_off - 100)
    expect(t_can is not None and t_can - t_off <= 1500, f"0x35A current alarm at {ms(t_can)}")
    t0 = tr.frame_first(0x351, lambda d: limits(d)[lim] == 0, t_off - 100)
    expect(t0 is not None and t0 - t_off <= 1500, f"0x351 {'CCL' if charge else 'DCL'} 0 at {ms(t0)}")
    t_on = tr.pin_edge(fet, 1, t_off + 1)
    expect(t_on is not None and 59500 <= t_on - t_off <= 61500,
           f"{fet} on again {ms(t_on - t_off if t_on else None)} after the trip (cfg+0x46: 60.1 s)")
    no_failure(tr)
    return f"{label} off {ms(t_off - s1)} after 150 A, {fet} on {ms(t_on - t_off)} later (auto-release)"


def chk_short_circuit(tr, sc):
    """The built-in short_circuit (-500 A; the current sense reads at most
    -320 A, src/protection/fast_oc.rs): the 1 ms secondary discharge OC,
    below cfg+0x3E -250 A for more than cfg+0x40 300 ms of the 100 ms
    samples, cuts PA10 itself (runtime+0x64 bit5); released after cfg+0x46
    (60.1 s, src/alarms/current.rs)."""
    started(tr)
    s1 = tr.steps[1]
    t_off = tr.pin_edge("PA10", 0, s1)
    expect(t_off is not None and 300 <= t_off - s1 <= 700, f"PA10 off {ms(t_off and t_off - s1)} after -500 A")
    t_bit = tr.coil_first(lambda c: c["i"] & I_DSG_OC2 and c["mos"] & M_DSG_FORCED_OFF, s1)
    expect(t_bit is not None and t_bit - t_off <= 500, f"secondary discharge OC bit at {ms(t_bit)}")
    expect(tr.pin_steady("PA11", 1, STARTUP_MS, tr.end), "PA11 switched")
    t_can = tr.frame_first(0x35A, vic_alarm(VIC_HIGH_DSG_I), t_off)
    expect(t_can is not None and t_can - t_off <= 1500, f"0x35A HighDischargeCurrent alarm at {ms(t_can)}")
    t_on = tr.pin_edge("PA10", 1, t_off + 1)
    expect(t_on is not None and 59500 <= t_on - t_off <= 61500, f"PA10 on {ms(t_on and t_on - t_off)} after the trip")
    no_failure(tr)
    return f"PA10 off {t_off - s1:.0f} ms after -500 A, released after {ms(t_on - t_off)}"


def chk_output_short(tr, sc):
    """An output short (fault "short"): the PA9 comparator's interrupt
    (src/outputs/mosfet_drive.rs, ShortCircuitIrq). Within 10 s of a
    completed precharge it is a short circuit at once (debounce cfg+0x56
    1000 us); later the handler goes back to precharge (PA10 low, PD0 high)
    and the precharge finds the output below 10 % at its step 2: a short
    circuit too. Runtime+0x64 bit6, released after cfg+0x46 (60.1 s)."""
    started(tr)
    t0 = tr.faults["short"][0]
    window = sc["window"]
    t_off = tr.pin_edge("PA10", 0, t0)
    bound = 10 if window else 2
    expect(t_off is not None and t_off - t0 <= bound, f"PA10 off {ms(t_off and t_off - t0)} after the short")
    if window:
        expect(not tr.pin("PD0", t_off + 0.5), "PD0 on: a precharge retry inside the window")
    else:
        expect(tr.pin("PD0", t_off + 0.5), "no precharge retry (PD0) outside the window")
        t_pd0 = tr.pin_edge("PD0", 0, t_off + 1)
        expect(t_pd0 is not None and t_pd0 - t_off <= 500, f"precharge did not end at its step 2 ({ms(t_pd0)})")
    t_bit = tr.coil_first(lambda c: c["i"] & I_SHORT and not c["mos"] & M_DSG_FET, t0)
    expect(t_bit is not None and t_bit - t0 <= 1000, f"short-circuit bit at {ms(t_bit)}")
    t_can = tr.frame_first(0x35A, vic_alarm(VIC_SHORT), t0)
    expect(t_can is not None and t_can - t0 <= 1500, f"0x35A ShortCircuit alarm at {ms(t_can)}")
    expect(tr.pin_steady("PA11", 1, STARTUP_MS, tr.end), "PA11 switched")
    t_on = tr.pin_edge("PA10", 1, t_off + 1)
    expect(t_on is not None and 59000 <= t_on - t0 <= 61500, f"PA10 on {ms(t_on and t_on - t0)} after the short")
    no_failure(tr)
    return (f"PA10 off {t_off - t0:.1f} ms after the short ({'inside' if window else 'outside'} "
            f"the 10 s window), released after {ms(t_on - t0)}")


TEMP_MS = 4500   # 40-sample means of 100 ms samples (src/measure/temp_filter.rs) + margin


def chk_high_temp(tr, sc):
    """65 °C: charge OT (> cfg+0x64 55 °C) and discharge OT (> cfg+0x74
    60 °C), no delay counters (src/alarms/temperature.rs) after the 4 s
    mean; released below cfg+0x62 50 °C / cfg+0x72 55 °C (35 °C)."""
    started(tr)
    s2, s3 = tr.steps[2], tr.steps[3]
    no_protection(tr, STARTUP_MS, s2)
    t_c = tr.pin_edge("PA11", 0, s2)
    t_d = tr.pin_edge("PA10", 0, s2)
    expect(t_c is not None and t_c - s2 <= TEMP_MS, f"PA11 off at {ms(t_c)}, 65 °C at {ms(s2)}")
    expect(t_d is not None and t_d - s2 <= TEMP_MS, f"PA10 off at {ms(t_d)}")
    expect(tr.coil_first(lambda c: c["t"] & T_CHG_OT and c["t"] & T_DSG_OT, s2, s3) is not None,
           "charge / discharge OT bits")
    expect(tr.frame_first(0x35A, lambda d: vic(d, VIC_HIGH_CHG_T) == 1 and vic(d, VIC_HIGH_T) == 1, s2, s3)
           is not None, "0x35A HighChargeTemperature / HighTemperature alarms")
    expect(tr.frame_first(0x351, lambda d: limits(d)[1:] == (0, 0), s2, s3) is not None, "0x351 CCL/DCL 0")
    t_on_d, t_on_c = tr.pin_edge("PA10", 1, s3), tr.pin_edge("PA11", 1, s3)
    expect(t_on_d is not None and t_on_d - s3 <= TEMP_MS, f"PA10 on at {ms(t_on_d)}, 35 °C at {ms(s3)}")
    expect(t_on_c is not None and t_on_c - s3 <= TEMP_MS, f"PA11 on at {ms(t_on_c)}")
    t_clr = tr.coil_first(lambda c: c["t"] & T_PROTECTIONS == 0 and not c["mos"] & 0x30, s3)
    expect(t_clr is not None, "temperature protections not released")
    no_failure(tr)
    return (f"PA11 off {ms(t_c - s2)}, PA10 off {ms(t_d - s2)} after 65 °C; "
            f"on {ms(t_on_c - s3)} / {ms(t_on_d - s3)} after 35 °C")


def chk_low_temp(tr, sc):
    """-12 °C: charge UT (< cfg+0x6C -10 °C, and OpenSeplos's 0 °C floor,
    src/alarms/temperature.rs) blocks charging; discharge UT
    (< cfg+0x7C -15 °C) is not reached, discharging stays allowed
    (src/alarms/temperature.rs); released above cfg+0x6A 0 °C (10 °C)."""
    started(tr)
    s2, s3 = tr.steps[2], tr.steps[3]
    no_protection(tr, STARTUP_MS, s2)
    t_c = tr.pin_edge("PA11", 0, s2)
    expect(t_c is not None and t_c - s2 <= TEMP_MS, f"PA11 off at {ms(t_c)}, -12 °C at {ms(s2)}")
    expect(tr.pin_steady("PA10", 1, STARTUP_MS, tr.end), "PA10 (discharge) switched at -12 °C")
    expect(tr.coil_first(lambda c: c["t"] & T_CHG_UT and c["mos"] & M_CHG_FORCED_OFF, s2, s3) is not None,
           "charge UT bit")
    expect(not any(c["t"] & T_DSG_UT or c["mos"] & M_DSG_FORCED_OFF for c in tr.coils_in(STARTUP_MS, tr.end)),
           "discharge UT or the discharge FET forced off")
    expect(tr.frame_first(0x35A, vic_alarm(VIC_LOW_CHG_T), s2, s3) is not None, "0x35A LowChargeTemperature alarm")
    expect(tr.frame_first(0x351, lambda d: limits(d)[1] == 0, s2, s3) is not None, "0x351 CCL 0")
    t_on = tr.pin_edge("PA11", 1, s3)
    expect(t_on is not None and t_on - s3 <= TEMP_MS, f"PA11 on at {ms(t_on)}, 10 °C at {ms(s3)}")
    no_failure(tr)
    return f"PA11 off {ms(t_c - s2)} after -12 °C, PA10 on throughout, PA11 on {ms(t_on - s3)} after 10 °C"


def chk_offset_charge(tr, sc):
    """A 3 A charge that the current sense reads as a 4 A discharge (an
    offset of -7 A): the pack state is discharging (src/protection/faults.rs
    update_charge_state). Seplos keeps the charge MOSFET on then, also in the
    start-up window, and a discharge current releases the cell OV protection
    every pass, so the charge went on into a cell at 3700 mV. OpenSeplos
    (src/IMPROVEMENTS.md 48): the charge MOSFET stays off in the start-up
    window; the OV protection holds while the cell is above cfg+0x1A 3650 mV
    and forces the charge MOSFET off in the discharging state too; below it
    the discharge current releases it."""
    started(tr)
    t_start = tr.coil_first(lambda c: c["mos"] & M_STARTUP, 0)
    t_c1 = tr.pin_edge("PA11", 1, 0)
    expect(t_c1 is not None and t_c1 >= t_start - 250, f"PA11 on at {ms(t_c1)}, start-up complete at {ms(t_start)}")
    t_dsg = tr.coil_first(lambda c: c["state"] == 0x01, 0)
    expect(t_dsg is not None and t_dsg < tr.steps[1], "the pack state never discharging (the offset)")
    s1, s2 = tr.steps[1], tr.steps[2]
    # the cell filter's step limit at a few A (src/measure/cell_filter.rs):
    # 300 mV take about 6 s
    t_off = tr.pin_edge("PA11", 0, s1)
    expect(t_off is not None and t_off - s1 <= 8000, f"PA11 off at {ms(t_off)}, cell 4 at 3700 mV at {ms(s1)}")
    expect(not tr.pin("PE13", t_off + 1), "PE13 on during OV")
    expect(tr.pin_steady("PA11", 0, t_off, s2), "PA11 back on while cell 4 is above the OV protection")
    t_bit = tr.coil_first(lambda c: c["v"] & V_CELL_OV and c["mos"] & M_CHG_FORCED_OFF and c["state"] == 0x01, s1, s2)
    expect(t_bit is not None, "no OV protection with the charge forced off in the discharging state")
    for t, d in tr.frames(0x351, t_bit + 1000, s2):
        expect(limits(d)[1] == 0, f"0x351 CCL {limits(d)[1]} during OV at {ms(t)}")
    t_on = tr.pin_edge("PA11", 1, s2)
    expect(t_on is not None and t_on - s2 <= 8000, f"PA11 not back on below 3650 mV (at {ms(t_on)})")
    no_failure(tr)
    return f"PA11 first on {ms(t_c1 - t_start)} after start-up, off {ms(t_off - s1)} after 3700 mV, on {ms(t_on - s2)} after 3600 mV"


def chk_stuck_cell(tr, sc):
    """Cell 5's reading frozen while the others move 40 mV: the
    break-line failure (0x69 bit5, src/alarms/current.rs, STUCK_MOVE_MV 20
    mV) after FAIL_DELAY (51 passes, 5.1 s); every failure opens both
    MOSFETs and sets CCL/DCL 0. Cleared when the reading moves again.
    Seplos has no such check (src/IMPROVEMENTS.md 49)."""
    started(tr)
    s1 = tr.steps[1]
    f0, f1 = tr.faults[sc["faults"][0]["name"]]
    no_protection(tr, STARTUP_MS, s1)
    t_d, t_c = tr.pin_edge("PA10", 0, s1), tr.pin_edge("PA11", 0, s1)
    expect(t_d is not None and 4800 <= t_d - s1 <= 6200, f"PA10 off at {ms(t_d)}, cells moved at {ms(s1)}")
    # discharging, the charge FET stays on for the discharge current's sake
    # until it stopped and the state is idle (src/IMPROVEMENTS.md 37)
    expect(t_c is not None and 0 <= t_c - t_d <= 3500, f"PA11 off at {ms(t_c)}, PA10 at {ms(t_d)}")
    t_bit = tr.coil_first(lambda c: c["fail"] & F_WIRE_BREAK, s1)
    expect(t_bit is not None and abs(t_bit - t_d) <= 500, f"break-line failure bit at {ms(t_bit)}")
    expect(tr.frame_first(0x35A, vic_alarm(VIC_INTERNAL), t_bit) is not None, "0x35A InternalFailure alarm")
    t0 = tr.frame_first(0x351, lambda d: limits(d)[1:] == (0, 0), t_bit)
    expect(t0 is not None and t0 < f1, f"0x351 CCL/DCL 0 at {ms(t0)}")
    expect(tr.pin_steady("PA10", 0, t_d, f1), "PA10 back on while frozen")
    t_clr = tr.coil_first(lambda c: c["fail"] == 0, f1)
    expect(t_clr is not None and t_clr - f1 <= 1000, f"failure not cleared after the reading moved ({ms(t_clr)})")
    t_on = tr.pin_edge("PA10", 1, f1)
    expect(t_on is not None and t_on - f1 <= 2000, f"PA10 on at {ms(t_on)}, reading back at {ms(f1)}")
    return f"FETs off {ms(t_d - s1)} after the cells moved, on {ms(t_on - f1)} after the reading did"


def chk_cold_charge(tr, sc):
    """A 30 A charge that goes on whatever the CCL says (the scenario's
    current, gated only by the MOSFETs) into cells at -5 °C: the factory
    config's charge UT protection is -10 °C, so Seplos charges. OpenSeplos's
    floor (src/alarms/temperature.rs, src/IMPROVEMENTS.md 50): charge UT
    below 0 °C, the charge MOSFET off; held at +1 °C, released above 2 °C."""
    started(tr)
    s1, s2, s3 = tr.steps[1], tr.steps[2], tr.steps[3]
    no_protection(tr, STARTUP_MS, s1)
    t_c = tr.pin_edge("PA11", 0, s1)
    expect(t_c is not None and t_c - s1 <= TEMP_MS, f"PA11 off at {ms(t_c)}, -5 °C at {ms(s1)}")
    expect(not tr.pin("PE13", t_c + 1), "PE13 (limiter) on below 0 °C")
    expect(tr.coil_first(lambda c: c["t"] & T_CHG_UT and c["mos"] & M_CHG_FORCED_OFF, s1, s2) is not None,
           "charge UT bit")
    expect(tr.frame_first(0x35A, vic_alarm(VIC_LOW_CHG_T), s1, s2) is not None, "0x35A LowChargeTemperature alarm")
    expect(tr.frame_first(0x351, lambda d: limits(d)[1] == 0, s1, s2) is not None, "0x351 CCL 0")
    expect(not any(c["t"] & T_DSG_UT or c["mos"] & M_DSG_FORCED_OFF for c in tr.coils_in(STARTUP_MS, tr.end)),
           "discharge UT or the discharge FET forced off")
    expect(not tr.charge_path(s3 - 1) and tr.pin_steady("PA11", 0, t_c, s3), "the charge path back on at +1 °C")
    t_on = tr.pin_edge("PA11", 1, s3)
    expect(t_on is not None and t_on - s3 <= TEMP_MS, f"PA11 on at {ms(t_on)}, +3 °C at {ms(s3)}")
    no_failure(tr)
    return f"PA11 off {ms(t_c - s1)} after -5 °C, held at +1 °C, on {ms(t_on - s3)} after +3 °C"


def chk_imbalance(tr, sc):
    """Balancing (src/outputs/balance.rs): a cell above cfg+0xA0 3400 mV
    and more than cfg+0xA4 30 mV above the lowest, skipping the two cells
    after a chosen one. Severe step: cells 1 (3500) and 2 (3450) qualify;
    cell 2 is next to cell 1: mask 0x0001, written to the AFE's BALANCEL
    (0x42) / BALANCEH (0x41). Spread 600 mV > cfg+0xC6 500 mV: the
    cell-difference alarm. No step above 3400 mV elsewhere: no balancing."""
    started(tr)
    s2, s3 = tr.steps[2], tr.steps[3]
    expect(all(c["bal_mask"] == 0 for c in tr.coils_in(0, s2)), "balancing before the severe step")
    w = [(t, r, v) for t, r, v in tr.afe_bal if s2 <= t <= s3]
    lo = next(((t, v) for t, r, v in w if r == 0x42), None)
    hi = next(((t, v) for t, r, v in w if r == 0x41), None)
    expect(lo and lo[1] == 0x01 and lo[0] - s2 <= 1000, f"AFE BALANCEL write {lo}")
    expect(hi and hi[1] == 0x00, f"AFE BALANCEH write {hi}")
    expect(any(c["bal_mask"] == 0x0001 and c["bal"] & B_BALANCING for c in tr.coils_in(s2, s3)),
           "runtime+0x5E mask 0x0001 with balancing on")
    expect(all(c["bal_mask"] in (0, 1) for _, c in tr.coils), "a cell other than cell 1 balanced")
    expect(tr.coil_first(lambda c: c["soc"] & S_CELL_DIFF_HIGH, s2, s3) is not None, "cell-difference alarm")
    expect(tr.frame_first(0x35A, lambda d: vic(d, VIC_IMBALANCE, warning=True) == 1, s2) is not None,
           "0x35A CellImbalance warning")
    t_stop = next((t for t, r, v in tr.afe_bal if t > s3 and r == 0x42 and v == 0), None)
    expect(t_stop is not None, "balancing did not stop after the severe step")
    no_protection(tr, STARTUP_MS, tr.end)
    fets_on(tr, STARTUP_MS, tr.end)
    return f"cell 1 balanced {lo[0] - s2:.0f} ms into the severe step, stopped {ms(t_stop - s3)} after it"


def chk_afe_burst(tr, sc):
    """An AFE burst shorter than 2 s: each read retries every 1 ms until 2 s
    (src/measure/afe.rs read_cells, WATCH_TIMEOUT_MS): nothing stops."""
    baseline(tr, sc)
    name = sc["faults"][0]["name"]
    expect(name in tr.faults, "fault never injected")
    return f"{name} for 1 s: no warning, no stale voltages, FETs on"


def chk_afe_outage(tr, sc):
    """No good AFE read for 2 s (src/measure/afe.rs AfeWatch): a restart and
    the cell voltages stale, CCL/DCL 0 (src/comms/can/limits.rs gate_limits)
    until the next good read; the MOSFETs stay as they are."""
    started(tr)
    f0, f1 = tr.faults[sc["faults"][0]["name"]]
    t_read = tr.log_first(r"AFE cell read failed: CrcError", f0, ("WARN",))
    t_stale = tr.log_first(r"AFE: cell voltages frozen", f0, ("WARN",))
    expect(t_read is not None, "no 'AFE cell read failed: CrcError' warning")
    expect(t_stale is not None and 2000 <= t_stale - f0 <= 2600, f"stale at {ms(t_stale)}, fault from {ms(f0)}")
    expect(tr.log_first(r"AFE: no good read for 2 s, restarting at CONF", f0) is not None, "no restart")
    t0 = tr.frame_first(0x351, lambda d: limits(d)[1:] == (0, 0), f0)
    expect(t0 is not None and t0 - t_stale <= 1100, f"0x351 CCL/DCL 0 at {ms(t0)}")
    t_back = tr.log_first(r"AFE: cell voltages back", f1, ("INFO",))
    expect(t_back is not None and t_back - f1 <= 1000, f"'cell voltages back' at {ms(t_back)}")
    t_lim = tr.frame_first(0x351, lambda d: limits(d)[1] > 0 and limits(d)[2] > 0, t_back)
    expect(t_lim is not None and t_lim - t_back <= 1100, f"0x351 limits back at {ms(t_lim)}")
    fets_on(tr, STARTUP_MS, tr.end)
    no_protection(tr, STARTUP_MS, tr.end)
    return f"stale after {ms(t_stale - f0)}, CCL/DCL 0, back {ms(t_lim - f1)} after the AFE answers"


def chk_afe_fault(tr, sc):
    """The AFE silent for good: ten restarts of 2 s, then the AFE fault
    (runtime+0xDC bit4, src/measure/afe_task.rs), failure 0x69 bit1 after
    51 passes (FAIL_DELAY, src/alarms/current.rs); every failure forces both
    MOSFETs off (src/protection/faults.rs). Kept until a reset."""
    started(tr)
    f0 = tr.faults["afe_nack"][0]
    t_fault = tr.log_first(r"^AFE fault", f0, ("ERROR",))
    expect(t_fault is not None and 20000 <= t_fault - f0 <= 22500, f"AFE fault at {ms(t_fault)}, from {ms(f0)}")
    t_d, t_c = tr.pin_edge("PA10", 0, f0), tr.pin_edge("PA11", 0, f0)
    expect(t_d is not None and 5000 <= t_d - t_fault <= 5700, f"PA10 off at {ms(t_d)}")
    expect(t_c is not None and abs(t_c - t_d) <= 1, f"PA11 off at {ms(t_c)}")
    t_bit = tr.coil_first(lambda c: c["fail"] & F_AFE, f0)
    expect(t_bit is not None and abs(t_bit - t_d) <= 500, f"AFE failure bit at {ms(t_bit)}")
    expect(tr.frame_first(0x35A, vic_alarm(VIC_INTERNAL), t_bit) is not None, "0x35A InternalFailure alarm")
    expect(tr.pin_steady("PA10", 0, t_d, tr.end) and tr.pin_steady("PA11", 0, t_c, tr.end), "FETs back on")
    return f"AFE fault {ms(t_fault - f0)} into the outage, FETs off {ms(t_d - t_fault)} after it"


def chk_ntc(tr, sc):
    """An open or shorted NTC reads +125 °C (src/measure/ntc.rs); its mean
    of 40 samples passes 120 °C, out of range (src/measure/temp_filter.rs),
    with the 38th sample from 25-28 °C (3.8 s), and 51 passes later
    (FAIL_DELAY, 5.1 s) the NTC failure (0x69 bit0, src/alarms/current.rs);
    the over-temperature protections open both FETs before that. The
    failure clears with the sensor back; the FETs close below the
    releases."""
    started(tr)
    name = sc["faults"][0]["name"]
    f0, f1 = tr.faults[name]
    t_d, t_c = tr.pin_edge("PA10", 0, f0), tr.pin_edge("PA11", 0, f0)
    expect(t_d is not None and t_d - f0 <= TEMP_MS, f"PA10 off at {ms(t_d)}, fault from {ms(f0)}")
    expect(t_c is not None and t_c - f0 <= TEMP_MS, f"PA11 off at {ms(t_c)}")
    bits = sc["bits"]
    expect(tr.coil_first(lambda c: c[bits[0]] & bits[1] == bits[1], f0, f1) is not None,
           f"over-temperature bits {bits}")
    t_f = tr.coil_first(lambda c: c["fail"] & F_NTC, f0)
    # 8.7 s: the first sample at 125 °C up to a pass (100 ms) earlier, by
    # where the ADC task's read falls against the BMS pass (it moves with
    # the passes' instruction count in the emulator)
    expect(t_f is not None and 8700 <= t_f - f0 <= 9600, f"NTC failure {ms(t_f and t_f - f0)} after the fault "
           "(expected 3.8 s + 5.1 s)")
    expect(tr.frame_first(0x35A, vic_alarm(VIC_INTERNAL), t_f) is not None, "0x35A InternalFailure alarm")
    t_fc = tr.coil_first(lambda c: not c["fail"] & F_NTC, f1)
    expect(t_fc is not None and t_fc - f1 <= 1000, f"NTC failure cleared at {ms(t_fc)}")
    t_on = tr.pin_edge("PA10", 1, f1)
    expect(t_on is not None and t_on - f1 <= 4000 + TEMP_MS and tr.charge_path(t_on + 1000),
           f"FETs on at {ms(t_on)}, sensor back at {ms(f1)}")
    return f"FETs off {ms(t_d - f0)}, NTC failure {ms(t_f - f0)} after the fault; on {ms(t_on - f1)} after it"


def chk_current_sense(tr, sc):
    """The current sense silent (src/measure/fuel_gauge_task.rs): after
    GAUGE_FAIL_CYCLES (10) failed 100 ms cycles the current is lost, both
    FETs open with failure 0x69 bit1 (src/bms_task.rs); back after
    GAUGE_RECOVER_CYCLES (10) good ones."""
    started(tr)
    f0, f1 = tr.faults["fg_nack"]
    t_err = tr.log_first(r"current sense: no read for 10 cycles", f0, ("ERROR",))
    expect(t_err is not None and 800 <= t_err - f0 <= 1500, f"'current lost' at {ms(t_err)}, fault at {ms(f0)}")
    t_d, t_c = tr.pin_edge("PA10", 0, f0), tr.pin_edge("PA11", 0, f0)
    expect(t_d is not None and 0 <= t_d - t_err <= 300 and t_c is not None and abs(t_c - t_d) <= 1,
           f"FETs off at {ms(t_d)} / {ms(t_c)}")
    expect(tr.coil_first(lambda c: c["fail"] & F_AFE, t_err, f1) is not None, "failure bit1")
    t0 = tr.frame_first(0x351, lambda d: limits(d)[1:] == (0, 0), t_err)
    expect(t0 is not None and t0 < f1, f"0x351 CCL/DCL 0 at {ms(t0)}")
    t_back = tr.log_first(r"current sense: reads back", f1, ("WARN",))
    expect(t_back is not None and 900 <= t_back - f1 <= 1500, f"'reads back' at {ms(t_back)}")
    t_on = tr.pin_edge("PA10", 1, t_back)
    expect(t_on is not None and t_on - t_back <= 600 and tr.charge_path(t_on), f"FETs on at {ms(t_on)}")
    expect(tr.coil_first(lambda c: c["fail"] == 0, t_back) is not None, "failure not cleared")
    return f"current lost {ms(t_err - f0)} into the fault, FETs off, back {ms(t_on - f1)} after it"


def chk_keepalive(tr, sc):
    """The inverter's keepalive (0x305) stops: 600 s later (InverterFeedback
    keepalive_timeout_ms, src/config/types.rs) the comm loss, and DVCC halves
    CCL and DCL (src/charge/dvcc.rs)."""
    started(tr)
    expect(tr.keepalives, "no keepalive sent")
    first, last = tr.keepalives[0], tr.keepalives[-1]
    # The first keepalive: the inverter counts as connected, the standby
    # time waits (power::shutdown, IMPROVEMENTS.md 54).
    t_conn = tr.log_first(r"CAN: inverter connected \(keepalive\)", 0, ("INFO",))
    expect(t_conn is not None and 0 <= t_conn - first <= 1500, f"'inverter connected' at {ms(t_conn)}")
    t_lost = tr.log_first(r"CAN: inverter keepalive lost \(count=1\)", 0, ("WARN",))
    expect(t_lost is not None and 600000 <= t_lost - last <= 601500, f"keepalive lost at {ms(t_lost)}")
    before = [limits(d) for t, d in tr.frames(0x351, t_lost - 30000, t_lost)]
    expect(before and all(l[1] == 800 and l[2] == 800 for l in before), f"limits before the loss {before[-1:]}")
    t_half = tr.frame_first(0x351, lambda d: limits(d)[1:] == (400, 400), t_lost)
    expect(t_half is not None and t_half - t_lost <= 1100, f"CCL/DCL 40 A at {ms(t_half)}")
    no_protection(tr, STARTUP_MS, tr.end)
    fets_on(tr, STARTUP_MS, tr.end)
    return f"connected {ms(t_conn - first)} after the first keepalive, comm loss {ms(t_lost - last)} after the last, CCL/DCL 80 -> 40 A"


def chk_oc_charge(tr, sc):
    return oc_check(tr, sc, True)


def chk_oc_discharge(tr, sc):
    return oc_check(tr, sc, False)


def fault(name, t_from, t_to=None):
    f = {"name": name, "from": t_from}
    if t_to is not None:
        f["to"] = t_to
    return f


# name, battery scenario (scenarios.py), guest ms, check, what, options
SCENARIOS = [
    dict(name="keepalive_loss", scenario="idle", stop=640000, check=chk_keepalive, keepalive=(3000, 15000),
         what="the inverter's keepalive stops: comm loss after 600 s, CCL/DCL halved"),
    dict(name="idle", scenario="idle", stop=20000, check=baseline, what="baseline: no protection"),
    dict(name="charge", scenario="charge", stop=28000, check=baseline, what="baseline: no protection"),
    dict(name="discharge", scenario="discharge", stop=28000, check=baseline, what="baseline: no protection"),
    dict(name="full_cycle", scenario="full_cycle", stop=36000, check=baseline, what="baseline: no protection"),
    dict(name="cell_ov", scenario="cell_ov", stop=26000, check=chk_cell_ov,
         what="cell OV: charge FET off, released below 3400 mV"),
    dict(name="cell_uv", scenario="cell_uv", stop=26000, check=chk_cell_uv,
         what="cell UV: discharge FET off, latched, released by a charge current"),
    dict(name="cell_uv_pylon", scenario="cell_uv", stop=26000, check=chk_cell_uv, protocol="pylon",
         what="cell UV on Pylon: 0x359 LowVoltage, 0x35C discharge enable"),
    dict(name="overcurrent_charge", scenario="overcurrent_charge", stop=85000, check=chk_oc_charge,
         what="150 A charge: limiter, charge FET off after 10.1 s, auto-release after 60 s"),
    dict(name="overcurrent_discharge", scenario="overcurrent_discharge", stop=85000, check=chk_oc_discharge,
         what="150 A discharge: discharge FET off after 10.1 s, auto-release after 60 s"),
    dict(name="short_circuit", scenario="short_circuit", stop=75000, check=chk_short_circuit,
         what="-500 A: secondary discharge OC cuts PA10 after 300 ms"),
    dict(name="output_short", scenario="idle", stop=75000, check=chk_output_short, window=True,
         faults=[fault("short", 5000, 7000)], what="output short within 10 s of a precharge: PA9 interrupt"),
    dict(name="output_short_precharge", scenario="idle", stop=90000, check=chk_output_short, window=False,
         faults=[fault("short", 20000, 22000)], what="output short later: back to precharge, which finds it"),
    dict(name="high_temp", scenario="high_temp", stop=25000, check=chk_high_temp,
         what="65 °C: both FETs off, released at 35 °C"),
    dict(name="low_temp", scenario="low_temp", stop=25000, check=chk_low_temp,
         what="-12 °C: charging blocked, discharging allowed"),
    dict(name="offset_charge", scenario="offset_charge", stop=24000, check=chk_offset_charge,
         faults=[fault("fg_offset:-700", 0)],
         what="3 A charge read as a 4 A discharge, cell 4 at 3700 mV: charge FET off, OV held"),
    dict(name="stuck_cell", scenario="stuck_cell", stop=30000, check=chk_stuck_cell,
         faults=[fault("afe_stuck:4", 6000, 22000)],
         what="cell 5's reading frozen, the others move 40 mV: break-line failure, both FETs off"),
    dict(name="cold_charge", scenario="cold_charge", stop=34000, check=chk_cold_charge,
         what="30 A charge ignoring CCL at -5 °C (config UT -10 °C): charging blocked below 0 °C"),
    dict(name="imbalance", scenario="imbalance", stop=25000, check=chk_imbalance,
         what="balancing: cell 1 only, written to the AFE"),
    dict(name="afe_nack_burst", scenario="idle", stop=15000, check=chk_afe_burst,
         faults=[fault("afe_nack", 8000, 9000)], what="AFE NACK for 1 s: retried, nothing stops"),
    dict(name="afe_crc_burst", scenario="idle", stop=15000, check=chk_afe_burst,
         faults=[fault("afe_crc", 8000, 9000)], what="AFE CRC errors for 1 s: retried, nothing stops"),
    dict(name="afe_outage", scenario="idle", stop=20000, check=chk_afe_outage,
         faults=[fault("afe_crc", 8000, 11500)], what="AFE CRC errors for 3.5 s: stale, CCL/DCL 0, back"),
    dict(name="afe_fault", scenario="idle", stop=45000, check=chk_afe_fault,
         faults=[fault("afe_nack", 8000)], what="AFE gone: AFE fault, failure, both FETs off"),
    dict(name="ntc_open", scenario="idle", stop=30000, check=chk_ntc, bits=("t", T_CHG_OT | T_DSG_OT),
         faults=[fault("ntc_open:0", 8000, 18000)], what="cell NTC 1 open: OT, NTC failure, cleared"),
    dict(name="ntc_short", scenario="idle", stop=30000, check=chk_ntc, bits=("a", A_MOSFET_OT),
         faults=[fault("ntc_short:5", 8000, 18000)], what="power NTC shorted: MOSFET OT, NTC failure, cleared"),
    dict(name="current_sense_lost", scenario="discharge", stop=20000, check=chk_current_sense,
         faults=[fault("fg_nack", 8000, 12000)], what="current sense NACK for 4 s: both FETs off, back"),
]


# ------------------------------------------------------------- running ---

def factory_page():
    """C_FACTORY_PRIMARY of src/config/defaults.rs, 0xE0 bytes."""
    src = open(os.path.join(ROOT, "src", "config", "defaults.rs")).read()
    body = re.search(r"C_FACTORY_PRIMARY: \[u8; 0xE0\] = \[(.*?)\];", src, re.S).group(1)
    return bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body))


def check_config(env):
    """The config page the emulator writes for ci/fault_config.json is the
    factory page, all but the protocol entry (cfg+0xD0, set per scenario)."""
    out = subprocess.run(["uv", "run", "--project", EMU, "--no-sync", os.path.join(CI, "fault_probe.py"),
                          "--print-config", CONFIG], env=env, capture_output=True, text=True, check=True)
    page = bytes.fromhex(out.stdout.strip().splitlines()[-1])[:0xE0]
    want = factory_page()
    diff = [f"0x{o:02X}" for o in range(0, 0xE0, 2) if o != 0xD0 and page[o:o + 2] != want[o:o + 2]]
    if diff:
        sys.exit(f"ci/fault_config.json is not the factory page (src/config/defaults.rs) at {', '.join(diff)}")


def run_one(sc, a, out, env):
    name = sc["name"]
    ev, log = os.path.join(out, f"{name}.jsonl"), os.path.join(out, f"{name}.log")
    for p in (ev, os.path.join(out, f"{name}.eeprom"), os.path.join(out, f"{name}.eeprom.ble.json")):
        if os.path.exists(p):
            os.remove(p)
    cmd = ["uv", "run", "--project", EMU, "--no-sync", os.path.join(CI, "fault_probe.py"),
           "--events", ev, "--faults", json.dumps(sc.get("faults", []))]
    if sc.get("keepalive"):
        cmd += ["--keepalive", "%d:%d" % sc["keepalive"]]
    cmd += [a.elf, "-v", "--eeprom", os.path.join(out, f"{name}.eeprom"), "--config", CONFIG,
            "--fet-current", "-p", sc.get("protocol", "victron"), "--scenario-file", BATTERY,
            "--scenario", sc["scenario"],
            "--stop-ms", str(sc["stop"])]
    t0 = time.time()
    try:
        with open(log, "w") as f:
            subprocess.run(cmd, cwd=out, env=env, stdout=f, stderr=subprocess.STDOUT,
                           timeout=a.timeout, check=True)
        tr = Trace(ev, log)
        expect(tr.end >= sc["stop"] - 250, f"the run ended at {ms(tr.end)}, not {ms(sc['stop'])}")
        res = "ok    " + sc["check"](tr, sc)
        ok = True
    except Fail as e:
        res, ok = f"FAIL  {e}", False
    except Exception as e:      # noqa: BLE001 - report every scenario
        res, ok = f"FAIL  {type(e).__name__}: {e}", False
    return name, time.time() - t0, ok, res


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--elf", default=os.path.join(ROOT, "target", "thumbv7m-none-eabi", "release", "openseplos"))
    ap.add_argument("--out", default=None, help="keep the logs here (default: a temporary directory, "
                                                "kept when a scenario fails)")
    ap.add_argument("--only", default=None, help="comma-separated scenario names")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2, help="scenarios run in parallel")
    ap.add_argument("--timeout", type=float, default=900, help="wall seconds per scenario")
    ap.add_argument("--list", action="store_true", help="list the scenarios")
    a = ap.parse_args()
    if a.list:
        for sc in SCENARIOS:
            print(f"{sc['name']:24s} {sc['scenario']:22s} {sc['stop'] / 1000:5.0f} s  {sc['what']}")
        return 0
    a.elf = os.path.abspath(a.elf)
    if not os.path.exists(a.elf):
        sys.exit(f"missing {a.elf} (cargo build-fw --release)")
    if not shutil.which("defmt-print"):
        sys.exit("defmt-print not on PATH (cargo install defmt-print --version 1.0.0 --locked): "
                 "the checks read the firmware's decoded log")
    only = set(a.only.split(",")) if a.only else None
    todo = [sc for sc in SCENARIOS if not only or sc["name"] in only]
    if only and len(todo) != len(only):
        sys.exit(f"unknown scenario(s): {', '.join(sorted(only - {sc['name'] for sc in todo}))}")
    env = dict(os.environ, PYTHONUNBUFFERED="1",
               LIBUNICORN_PATH=os.environ.get("LIBUNICORN_PATH", os.path.join(EMU, "engine", "build", "lib")))
    check_config(env)
    out = os.path.abspath(a.out) if a.out else tempfile.mkdtemp(prefix="fault_scenarios.")
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    failed = 0
    with ThreadPoolExecutor(max_workers=max(1, a.jobs)) as pool:
        for name, secs, ok, res in pool.map(lambda sc: run_one(sc, a, out, env), todo):
            failed += not ok
            print(f"{name:24s} {secs:6.1f} s  {res}", flush=True)
    print(f"{len(todo) - failed}/{len(todo)} passed in {time.time() - t0:.0f} s; logs: {out}")
    if not a.out and not failed:
        shutil.rmtree(out, ignore_errors=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
