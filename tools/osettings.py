#!/usr/bin/env python3
"""OpenSeplos settings and status over Modbus (FC04 / FC10 0xA000; not in C,
which answers exception 2). REGISTERS.md, "OpenSeplos settings and status".

    osettings.py --serial /dev/ttyUSB0                      # show
    osettings.py --serial /dev/ttyUSB0 --request-days 15    # set (0 = never, at most 365)
    osettings.py --serial /dev/ttyUSB0 --request-now        # ask the inverter for a full charge now
    osettings.py --serial /dev/ttyUSB0 --request-stop       # stop a manual trigger
    osettings.py --serial /dev/ttyUSB0 --learned            # + what the SOC learned (0xA040), the state
                                                            #   of health (0xA050) and its parts (0xA0C0:
                                                            #   the plateau step, the model, the resistance
                                                            #   growth) and balancing learned per pack (0xA100)
    osettings.py --serial /dev/ttyUSB0 --in-service 2024-11-30   # when the pack went into service (0xA0DE;
                                                            #   the SOH's calendar model; "none" clears it)
    osettings.py --serial /dev/ttyUSB0 --bank on|off        # bank mode (0xA006) on RS485, from the next start
    osettings.py --serial /dev/ttyUSB0 --bank can           # bank mode on CAN: a bank-can build only (a
                                                            #   build carries one link; the other's: no reply)
    osettings.py --serial /dev/ttyUSB0 --uart4-baud 115200  # UART4's baud (0xA008), from the next start
    osettings.py --serial /dev/ttyUSB0 --scan               # the packs of a bank on this bus (1-16)
    osettings.py --serial /dev/ttyUSB0 --bank on|rs485 [--bank-slots 16]
                                                            # bank mode on RS485 #1 (UART4, shared with
                                                            # the PC), at the UART4 baud. Banks should run
                                                            # at 115200 (--uart4-baud 115200); at 19200 set
                                                            # --bank-slots to the development pack count (16 slots:
                                                            # takeover ~3 s, 8: 1.1 s timeout, 4: 1.0 s);
                                                            # a fast takeover matters only where several
                                                            # packs reach the inverter (src/bank/DESIGN.md)
    osettings.py --serial /dev/ttyUSB0 --ccl                # the charge current limit and its limiters (0xA060)
    osettings.py --serial /dev/ttyUSB0 --ir-mode auto|off|compensated|sop   # what replaces the backstop on the raw voltage (0xA009)
    osettings.py --serial /dev/ttyUSB0 --cold-limit on|off  # the cold C-rate limit (0xA00A)
    osettings.py --serial /dev/ttyUSB0 --reset-resistance   # forget the learned resistances (0xA00B),
                                                            #   e.g. after a busbar repair
    osettings.py --tcp 9702 ...                             # the emulator's UART4 bridge

Link: --baud 115200 for a pack whose UART4 runs at 115200 (19200 by
default); --addr N for a pack in a bank (bank mode answers only its bank
address 1-16, never 0). Safe mode always answers at 19200, address 0.

With bank mode running it also shows the bank status (0xA010) and the
system block (0xA030); --request-days then goes to the bank's master and
reaches every pack (its result in "last write").

Stdlib only (peek.Serial uses termios: no pyserial needed). Stop
batlog first for a serial port it holds.
"""
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "c_rombl"))
import peek  # noqa: E402

BASE = 0xA000
MAX_DAYS = 365


def read(link, addr, n, tries=4):
    q = bytes([peek.ADDR, 4]) + struct.pack(">HH", addr, n)
    for _ in range(tries):
        r = link.xfer(q + peek.crc16(q), 5 + 2 * n)
        if len(r) >= 5 and r[1] == 0x84:
            raise PermissionError(f"exception {r[2]}: not OpenSeplos, or an older build")
        if len(r) == 5 + 2 * n and r[1] == 4 and r[2] == 2 * n and peek.crc16(r[:-2]) == r[-2:]:
            return struct.unpack(f">{n}H", r[3:-2])
    raise TimeoutError(f"no valid reply for 0x{addr:04X} n={n}")


def write(link, addr, value, tries=3):
    q = bytes([peek.ADDR, 0x10]) + struct.pack(">HHBH", addr, 1, 2, value)
    for _ in range(tries):
        r = link.xfer(q + peek.crc16(q), 8)
        if len(r) >= 5 and r[1] == 0x90:
            raise PermissionError(f"exception {r[2]}")
        if r[:6] == q[:6] and r[6:8] == peek.crc16(r[:6]):
            return
    raise TimeoutError("no reply (a value out of bounds gets none: exception 3 is not sent)")


MANUAL_REQUEST = BASE + 3


PHASES = {0: "bulk", 1: "absorption", 2: "float", 0xFFFF: "not running"}
REASONS = {0: "none yet", 1: "balanced", 2: "absorption time", 3: "cell stop", 4: "tail current",
           5: "top-cell tail", 0xFFFF: "-"}


def firmware_version(link):
    """'OpenSeplos 2.0.0 (build a2ccc70)': the version (0xA00C x 4, since
    2.0.0; older builds read 0) and the build id of the log header (0x8008)."""
    try:
        major, minor, patch, flags = read(link, BASE + 0xC, 4)
    except PermissionError:
        return None
    try:
        build = struct.pack(">4H", *read(link, 0x8008, 4)).decode("ascii", "replace").strip("\0 ")
    except (PermissionError, TimeoutError):
        build = "?"
    if (major, minor, patch) == (0, 0, 0):
        return f"OpenSeplos before 2.0.0 (build {build})"
    # flags: bit 0 a pre-release, bit 1 a V10 board's build, bit 2 a 48100
    # build (both: 48100-v10; neither: 48200-v11) (src/board.rs)
    board = (('48100-v10' if flags & 2 else '48100-v11') if flags & 4 else '48200-v10' if flags & 2 else '48200-v11')
    return f"OpenSeplos {major}.{minor}.{patch}{'-pre' if flags & 1 else ''} {board} (build {build})"


def show(link):
    fw = firmware_version(link)
    if fw:
        print(f"firmware: {fw}")
    phase = reason = manual = None
    for n in (6, 4, 3):  # older builds have fewer registers
        try:
            w = read(link, BASE, n)
            break
        except PermissionError:
            continue
    days, since, active = w[:3]
    if n >= 4:
        manual = w[3]
    if n >= 6:
        phase, reason = w[4], w[5]
    print(f"full-charge request after: {days} days" + (" (never)" if days == 0 else ""))
    print(f"since the last full charge (or the first start): {'not known yet' if since == 0xFFFF else f'{since} days'}")
    print(f"request now: {'yes' if active else 'no'}")
    if manual is not None:
        print(f"manual trigger: {'started (until the full charge ends)' if manual else 'no'}")
    if phase is not None:
        print(f"DVCC phase: {PHASES.get(phase, phase)}, last float: {REASONS.get(reason, reason)}")
    try:
        inv = read(link, BASE + 0x2A, 1)[0]  # 0 in older builds
        state = "connected (the standby time waits)" if inv & 1 else ("gone" if inv & 2 else "not heard since the start")
        print(f"inverter on CAN: {state}")
    except PermissionError:
        pass


BANK_MODE = BASE + 6
UART4_BAUD = BASE + 8
BANK_STATUS = BASE + 0x10
ROLES = {0: "off (single pack)", 1: "listening", 2: "follower", 3: "candidate", 4: "master"}
WRITES = {0: "none", 1: "pending", 2: "done", 3: "superseded", 4: "rejected", 5: "timeout", 6: "busy"}
FIELDS = ["version", "inverter protocol", "full-charge request days", "absorption cell mV", "float cell mV",
          "longest absorption min", "float after balanced s", "tail current 0.1 A", "top-cell target mV",
          "bank CCL cap 0.1 A", "bank DCL cap 0.1 A", "flags", "limiter current A"]


LINKS = ["CAN", "RS485 #1 (UART4)", "reserved (RS485 #2, not built)"]


def bank_mode_text(mode, slots):
    if not mode & 1:
        return "off"
    link = mode >> 1 & 3
    if link == 0:
        return "on, CAN"
    return f"on, {LINKS[link] if link < 3 else link} at the UART4 baud, {(slots & 0x3F) or 16} slots"


def show_bank(link):
    try:
        mode, slots = read(link, BANK_MODE, 2)
        w = read(link, BANK_STATUS, 0x2D)
    except PermissionError:  # a build before bank mode (exception 02)
        return
    print(f"bank mode (from the next start): {bank_mode_text(mode, slots)}; running: {ROLES.get(w[0], w[0])}")
    if w[0] == 0:
        return
    u32 = lambda i: w[i] << 16 | w[i + 1]
    name = w[2] << 48 | w[3] << 32 | w[4] << 16 | w[5]
    addr = "none yet" if w[1] == 0 else "none free" if w[1] == 0xFE else str(w[1])
    print(f"  address {addr}, NAME {name:016x}, master {w[6] or 'none'}, packs online {w[7]}, offline {w[8]}")
    flags = [f for b, f in enumerate(["block replaced by the master's", "duplicate NAME", "unsynced",
                                      "cannot claim", "protocol change waits", "hears the inverter"]) if w[15] >> b & 1]
    print(f"  block: system {u32(13):08x}, epoch {u32(9)}, CRC {u32(11):08x}; flags: {', '.join(flags) or 'none'}; "
          f"last write: {WRITES.get(w[16], w[16])}")
    print(f"  bank: CVL {w[17] / 100:.2f} V, CCL {w[18] / 10:.1f} A, DCL {w[19] / 10:.1f} A, SOC {w[20] / 10:.1f} %")
    alarms = [a for b, a in enumerate(["no address free", "duplicate NAME", "bank member for this run only",
                                       "charge limit 0: all on the limiter, limiter current not set",
                                       "UART4 only unreadable for 5 min: baud mismatch?"]) if w[21] >> b & 1]
    print(f"  alarms: {', '.join(alarms) or 'none'}")
    if w[22]:
        st = ["active", "error-passive", "bus-off", "blocked (jammed)"][w[23] & 3]
        print(f"  link: {LINKS[w[22]] if w[22] < 3 else w[22]}, {st}, echo {'heard' if w[23] >> 8 else 'not heard'}, "
              f"errors {w[24]}, collisions {w[25]}")
    print("  system block: " + ", ".join(f"{n} {v}" for n, v in zip(FIELDS, w[0x20:0x2D])))


def show_uart4(link):
    try:
        b = read(link, UART4_BAUD, 1)[0] * 100
    except PermissionError:  # a build before the setting (exception 02)
        return
    print(f"UART4 baud (from the next start; safe mode 19200): {b}")


def scan(link):
    """Bank addresses 1-16: role, NAME (0xA010..0xA015), one try each."""
    found = 0
    for addr in range(1, 17):
        peek.ADDR = addr
        try:
            w = read(link, BANK_STATUS, 6, tries=1)
        except (TimeoutError, PermissionError):
            continue
        found += 1
        name = w[2] << 48 | w[3] << 32 | w[4] << 16 | w[5]
        print(f"address {addr}: {ROLES.get(w[0], w[0])}, NAME {name:016x}")
    print(f"{found} pack(s) answer on this bus")


LEARNED = 0xA100
UNKNOWN = 0x8000
SOC_LEARNED = 0xA040
RESTORED = {0: "not yet", 1: "no record, defaults", 2: "learned values only (not a clean restart)", 3: "all (clean restart)"}


def show_soc_learned(link):
    try:
        w = read(link, SOC_LEARNED, 0x10)
    except PermissionError:  # a build before the SOC learning (exception 02)
        print("SOC learning: not in this build")
        return
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    print(f"SOC learned (format {w[0]}), restored at this start: {RESTORED.get(w[15], w[15])}")
    last = "none yet" if w[3] == UNKNOWN else \
        f"{s16(w[3])} mA, the count {s16(w[4]) / 100:+.2f} Ah off after {w[5] / 10:.1f} h"
    print(f"  standby drain counted: {w[1]} mA ({w[2]} estimates); last estimate: {last}")
    if w[6]:
        print(f"  since the last full sync: {w[7] / 10:.1f} h, counted {s16(w[8]) / 100:+.2f} Ah, discharged {w[9]} Ah")
    else:
        print("  since the last full sync: no interval (waits for the next full sync)")
    anchor = "none" if w[12] == 0xFFFF else f"{w[12] / 10:.1f} % ({'full' if w[12] == 1000 else 'rest'}), {s16(w[13]) / 100:+.2f} Ah counted since"
    cap = f", the last {w[11] / 100:.2f} Ah" if w[11] else ""
    print(f"  capacity estimates: {w[10]}{cap}; last anchor: {anchor}")


SOH = 0xA050
SOH_SOURCES = {0: "model (cycles and calendar; nothing measured yet)", 1: "anchor estimates (measured capacity)",
               2: "plateau step and anchor estimates (Q_low + Q_top)"}
SOH_RESTORED = {0: "EEPROM read failed (nothing saved this run)", 1: "no record (nothing learned yet)",
                2: "record restored", 3: "record for another rated capacity (not used)"}


def show_soh(link):
    try:
        w = read(link, SOH, 0x10)
    except PermissionError:  # a build before the measured SOH (exception 02)
        print("state of health: C's model in this build (no 0xA050)")
        return
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    print(f"state of health (format {w[0]}): {w[1] / 10:.1f} %, from the {SOH_SOURCES.get(w[2], w[2])}; "
          f"start: {SOH_RESTORED.get(w[15], w[15])}")
    measured = f"{w[4] / 10:.1f} %" if w[4] else "not yet"
    # The cycles: 0x1007, equivalent full cycles (0x1004: the discharge
    # counter, 10 Ah); 0xA05C, which held them too, reads 0.
    p = read(link, 0x1004, 4)
    print(f"  cycle model {w[3] / 10:.1f} % at {p[3]} cycles (equivalent full: {p[0] * 10} Ah discharged); "
          f"measured {measured}")
    median = f"{w[5] / 100:.2f} Ah" if w[5] else "none"
    print(f"  anchor estimates (span-weighted median of {w[7]}): {median}; {w[6]} qualified estimates, "
          f"{w[8]} not (temperature)")
    if w[9]:
        age = "age not known" if w[11] == 0xFFFF else f"{w[11]} days ago"
        print(f"  last qualified estimate: {w[9] / 100:.2f} Ah, coldest {s16(w[10]) / 10:.1f} °C in its span, {age}")


SOH_PARTS = 0xA0C0
IN_SERVICE = SOH_PARTS + 0x1E
RUN_PHASES = {0: "none", 1: "armed (a full charge with a tail)", 2: "binning", 3: "step found, confirming"}
LEVELS = {0: "model only", 1: "measured, stale or scattered", 2: "measured, recent and consistent",
          3: "step and anchors agree within 3 %"}
FLAGS = {4: "step and anchors > 5 % apart", 5: "no step result in 90 days", 6: "resistance growth >= 130 %",
         7: "a cell's resistance rising", 8: "features record not restored"}


def day_text(d):
    import datetime
    return (datetime.date(2000, 1, 1) + datetime.timedelta(days=d)).isoformat()


def show_soh_parts(link):
    try:
        w = read(link, SOH_PARTS, 0x30)
    except PermissionError:  # a build before the step and the growth (exception 02)
        print("  SOH parts (0xA0C0): not in this build")
        return
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    ah = lambda v: f"{v / 100:.1f} Ah" if v else "none"
    conf = w[0x1D]
    flags = [t for b, t in FLAGS.items() if conf >> b & 1]
    print(f"  confidence {conf:#06x}: {LEVELS.get(conf & 3)}" + (f"; {', '.join(flags)}" if flags else ""))
    print(f"  capacity target {ah(w[1])} = Q_low {ah(w[4])} "
          f"({'prior' if w[4] and not w[5] else f'{w[5]} calibrations'}) + median Q_top {ah(w[2])} ({w[3]} kept)")
    if w[6]:
        age = "?" if w[0xA] == 0xFFFF else f"{w[0xA]} days ago"
        print(f"  last Q_top {ah(w[6])} ({ah(w[7])} at 25 °C), {s16(w[8]) / 10:.1f} °C, {w[9] / 10:.1f} A, {age}")
    print(f"  step runs: {w[0xB]} completed, {w[0xC]} aborted; since the start: recharge {w[0xD]}, "
          f"temperature {w[0xE]}, 72 h {w[0xF]}, no step {w[0x10]}; now {RUN_PHASES.get(w[0x11], w[0x11])}"
          + (f" at {w[0x12] / 10:.1f} %" if w[0x11] else ""))
    print(f"  anchor estimates (weighted median) {ah(w[0x13])}")
    since = f", in service since {day_text(w[0x1E])}" if w[0x1E] else ""
    print(f"  model {w[0x14] / 10:.1f} %: calendar -{w[0x15] / 10:.1f} % ({w[0x17]} effective days{since}), "
          f"cycles -{w[0x16] / 10:.1f} %")
    if w[0x18]:
        print(f"  resistance growth {w[0x18] / 10:.1f} % (band {5 * w[0x19]}-{5 * w[0x19] + 5} °C: "
              f"{w[0x1A]} µΩ, baseline {w[0x1B]} µΩ)")
    else:
        print("  resistance growth: none yet (no band Active with a baseline and 9 windows since)")
    bands = [f"{5 * k}-{5 * k + 5} °C {w[0x20 + k] / 10:.1f} % of {w[0x28 + k]} µΩ" for k in range(8) if w[0x28 + k]]
    if bands:
        print("  baselines: " + "; ".join(bands))
    if w[0x1C]:
        print(f"  cells with a rising relative resistance: {w[0x1C]}")


def show_learned(link):
    w = read(link, LEARNED, 0x50)
    n = w[1]
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    print(f"balancing learned per pack (format {w[0]}): {n} cells, {w[2]} resistance windows, "
          f"{w[3]} knee charges, {w[4]} pairs")
    print(f"  balance current: {f'{w[5]} mA' if w[5] else 'not known yet'}")
    epoch = w[6] << 16 | w[7]
    print(f"  last knee charge: {'none' if epoch == 0 else f'RTC {epoch} s since 2000'}")
    cell = lambda base, f: " ".join(f(w[base + c]) for c in range(n))
    print("  relative resistance (mΩ):", cell(0x10, lambda v: "-" if v == UNKNOWN else f"{s16(v) / 1000:.3f}"))
    print("  last knee lag (Ah):      ", cell(0x20, lambda v: "-" if v == 0xFFFF else f"{v / 1000:.2f}"))
    print("  bleed minutes since:     ", cell(0x30, str))
    print("  relative leakage (µA):   ", cell(0x40, lambda v: "-" if v == UNKNOWN else str(s16(v))))
    if w[9]:
        print(f"  average cell resistance: {w[8]} windows, the last {w[9] / 1000:.3f} mΩ at {s16(w[0xA]) / 10:.1f} °C")
    try:
        b = read(link, LEARNED + 0x50, 0x10)
    except PermissionError:  # a build before the temperature bands (exception 02)
        return
    bands = [f"{'<5' if k == 0 else '>=35' if k == 7 else f'{5 * k}-{5 * k + 5}'} °C {b[k] / 1000:.3f} mΩ ({b[8 + k]})"
             for k in range(8) if b[k]]
    print("  per temperature band:   ", ", ".join(bands) if bands else "none yet")


IR_MODE = BASE + 9
CCL = 0xA060
IR_MODES = ["auto", "off", "compensated", "sop"]
BINDING = ["configured current", "OVP taper", "temperature window", "SOC taper", "GX lost", "backstop (raw)",
           "backstop (compensated)", "state of power", "cold limit", "hard stop", "ramp",
           "top-cell curve"]
STATES = ["learning", "active", "rejected", "?"]


def show_ccl(link):
    try:
        w = read(link, CCL, 0x48)
    except PermissionError:  # a build before 2026-12-06 (exception 02)
        print("charge current limit: not in this build")
        return
    if w[0] != 1:
        print("charge current limit: DVCC not running")
        return
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    a = lambda v: "-" if v == 0xFFFF else f"{v / 10:.1f} A"
    print(f"CCL sent {a(w[1])}, target {a(w[2])}, set by {BINDING[w[3]] if w[3] < len(BINDING) else w[3]}")
    print(f"  limiters: configured {a(w[4])}, OVP taper {a(w[5])}, temperature {a(w[6])}, SOC {a(w[7])}, GX {a(w[8])}")
    print(f"  backstop raw {a(w[9])}, compensated {a(w[10])} (cell {w[0x11]}, -{w[0x12]} mV), "
          f"state of power {a(w[11])} (cell {w[0x13] or '-'}), cold {a(w[12])}")
    band = "-" if w[14] == 0xFFFF else f"{5 * w[14]}-{5 * w[14] + 5} °C"
    print(f"  in force: {['backstop (raw)', 'compensated', 'state of power', 'both'][w[13] & 3]}; band {band}, "
          f"R {w[15]}-{w[16]} µΩ; V_rc {s16(w[0x14]) / 10:.1f} mV, still to come {s16(w[0x15]) / 10:.1f} mV")
    print(f"  modes set: IR {IR_MODES[w[0x24]] if w[0x24] < 4 else w[0x24]}, cold limit {'on' if w[0x25] == 0 else 'off'}")
    bands = [f"{5 * k}-{5 * k + 5}: {STATES[w[0x16] >> 2 * k & 3]} {w[0x26 + k]}±{w[0x40 + k]} µΩ"
             + (f" (reasons {w[0x17 + k // 4] >> 4 * (k % 4) & 0xF:#x})" if w[0x17 + k // 4] >> 4 * (k % 4) & 0xF else "")
             for k in range(8) if w[0x26 + k] or w[0x16] >> 2 * k & 3]
    print("  bands:", "; ".join(bands) or "none yet")
    cells = [f"{c + 1}:{STATES[w[0x19 + c // 8] >> 2 * (c % 8) & 3][0]}"
             + (f"/{w[0x1B + c // 4] >> 4 * (c % 4) & 0xF:#x}" if w[0x1B + c // 4] >> 4 * (c % 4) & 0xF else "")
             for c in range(16)]
    print("  cells:", " ".join(cells))
    print(f"  anomalies {w[0x1F]:#x}; windows dropped: paused {w[0x20]}, bleeding {w[0x21]}, trend {w[0x22]}, "
          f"range {w[0x23]}")


def main():
    a = sys.argv[1:]
    link = peek.link_args(a)
    if link is None:
        sys.exit(__doc__)
    if "--scan" in a:
        scan(link)
        return
    if "--request-days" in a:
        days = int(a[a.index("--request-days") + 1])
        if not 0 <= days <= MAX_DAYS:
            sys.exit(f"--request-days: 0 (never) .. {MAX_DAYS}")
        write(link, BASE, days)
        print(f"set: {days}")
    if "--request-now" in a or "--request-stop" in a:
        on = "--request-now" in a
        write(link, MANUAL_REQUEST, int(on))
        print("manual trigger:", "started" if on else "stopped")
        import time
        time.sleep(1.5)  # the CAN task takes it within a second
    if "--bank" in a:
        on = a[a.index("--bank") + 1]
        if on not in ("on", "off", "can", "rs485"):
            sys.exit("--bank on|off|can|rs485")
        # "on": the default build's link (RS485); CAN only in a bank-can build.
        mode = {"off": 0, "on": 0b011, "can": 1, "rs485": 0b011}[on]
        if mode == 0b011:
            slots = int(a[a.index("--bank-slots") + 1]) if "--bank-slots" in a else 0
            if not (slots == 0 or 2 <= slots <= 16):
                sys.exit("--bank-slots: 2-16 (every pack of the bank the same)")
            write(link, BANK_MODE + 1, slots)
        try:
            write(link, BANK_MODE, mode)
        except (TimeoutError, PermissionError):
            sys.exit(f"--bank {on}: refused or no reply; a build takes only its own link (default RS485: "
                     "--bank on; a bank-can build: --bank can)")
        print(f"bank mode {bank_mode_text(mode, read(link, BANK_MODE + 1, 1)[0])} from the next start")
    if "--uart4-baud" in a:
        b = int(a[a.index("--uart4-baud") + 1])
        if b not in (19200, 115200):
            sys.exit("--uart4-baud 19200|115200")
        write(link, UART4_BAUD, b // 100)
        print(f"UART4 at {b} from the next start: talk to it with --baud {b} then (safe mode stays at 19200)")
    if "--ir-mode" in a:
        m = a[a.index("--ir-mode") + 1]
        if m not in IR_MODES:
            sys.exit("--ir-mode " + "|".join(IR_MODES))
        write(link, IR_MODE, IR_MODES.index(m))
        print(f"IR mode: {m}")
    if "--cold-limit" in a:
        m = a[a.index("--cold-limit") + 1]
        if m not in ("on", "off"):
            sys.exit("--cold-limit on|off")
        write(link, IR_MODE + 1, int(m == "off"))
        print(f"cold limit: {m}")
    if "--in-service" in a:
        v = a[a.index("--in-service") + 1]
        import datetime
        days = 0 if v == "none" else (datetime.date.fromisoformat(v) - datetime.date(2000, 1, 1)).days
        if not 0 <= days <= 36524:
            sys.exit("--in-service YYYY-MM-DD (2000-2099) or none")
        write(link, IN_SERVICE, days)
        print(f"in service since: {v} (the SOH task takes it within a second; not taken if after today by the RTC)")
    if "--reset-resistance" in a:
        write(link, IR_MODE + 2, 1)
        print("learned resistances forgotten: every band and cell learns again")
    show(link)
    if "--ccl" in a or "--ir-mode" in a or "--cold-limit" in a:
        show_ccl(link)
    show_bank(link)
    show_uart4(link)
    if "--learned" in a:
        show_soc_learned(link)
        show_soh(link)
        show_soh_parts(link)
        show_learned(link)


if __name__ == "__main__":
    main()
