"""Seplos BMS -> Home Assistant over MQTT discovery, from batlog's Modbus polls.

batlog polls FC04 0x1000 / 0x1100 and FC01 0x1200 every second. This decodes
them (openseplos src/comms/modbus/REGISTERS.md, the runtime struct offsets in
src/config/types.rs, bit names from src/alarms/mod.rs, protection/faults.rs,
balance.rs) and publishes one JSON state every HA_PERIOD_S (and at once when
an alarm, protection, FET or balancing bit changes) to <BASE>/state. The
entities come from retained discovery configs under <HA_PREFIX>/...: per-cell
voltages, temperatures, pack values, balancing (which cells), alarms and
protections, MOSFETs, the GX's DVCC limits (from batlog's Victron topics),
and the Rust firmware's own log and crash record (FC04 0x8000 / 0x9000,
src/platform/debug_log.rs), decoded with defmt-print and the ELF of the running build
(ELF_DIR/<dir containing the build id>/openseplos.elf, or first-rust.elf (older name) for
builds from before the rename).
"""

import glob
import json
import os
import struct
import subprocess
import threading
import time
from datetime import datetime, timedelta, timezone

HA_PREFIX = os.environ.get("HA_PREFIX", "homeassistant")
BASE = os.environ.get("HA_BASE", "seplos_bms")
HA_PERIOD_S = float(os.environ.get("HA_PERIOD_S", "10"))
ELF_DIR = os.environ.get("ELF_DIR", "/elf")
LOG_LINES = 40
DEBUG_LINES = 20

# runtime byte (0x58 + i) -> bit names; "a" alarm (warning), "p" protection
# or failure (problem).
FLAGS = {
    0x61: [("cell high voltage", "a"), ("cell over-voltage", "p"), ("cell low voltage", "a"),
           ("cell under-voltage", "p"), ("pack high voltage", "a"), ("pack over-voltage", "p"),
           ("pack low voltage", "a"), ("pack under-voltage", "p")],
    0x62: [("charge temp high", "a"), ("charge over-temperature", "p"), ("charge temp low", "a"),
           ("charge under-temperature", "p"), ("discharge temp high", "a"),
           ("discharge over-temperature", "p"), ("discharge temp low", "a"),
           ("discharge under-temperature", "p")],
    0x63: [("ambient temp high", "a"), ("ambient over-temperature", "p"), ("ambient temp low", "a"),
           ("ambient under-temperature", "p"), ("MOSFET temp high", "a"),
           ("MOSFET over-temperature", "p"), ("cell heating (low temp)", "a"), None],
    0x64: [("charge current high", "a"), ("charge over-current", "p"),
           ("secondary charge over-current", "p"), ("discharge current high", "a"),
           ("discharge over-current", "p"), ("secondary discharge over-current", "p"),
           ("short circuit", "p"), None],
    0x65: [("short-circuit lock", "p"), ("reverse current", "p"),
           ("secondary charge over-current lock", "p"), ("secondary discharge over-current lock", "p"),
           None, None, ("current zero point not calibrated", "a"), None],
    0x66: [None, None, ("SOC low", "a"), ("SOC low protection", "p"), ("cell difference high", "a"),
           None, None, None],
    0x69: [("NTC failure", "p"), ("AFE failure", "p"), ("charge MOSFET failure", "p"),
           ("discharge MOSFET failure", "p"), ("cell difference failure", "p"),
           ("cell wire break", "p"), ("key failure", "p"), ("aerosol alarm", "p")],
}
CSR = [(31, "low power"), (30, "window watchdog"), (29, "independent watchdog"),
       (28, "software"), (27, "power-on"), (26, "reset pin")]
CRASH = {1: "panic", 2: "HardFault", 3: "unhandled interrupt"}


def k2c(v):
    return round((v - 2731) / 10, 1)


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def bits(mask, n=16):
    return [i + 1 for i in range(n) if mask >> i & 1]


class FwLog:
    """Follows the Rust firmware's log ring (FC04 0x8000 header, 0x9000 ring)."""

    def __init__(self, writer):
        self.w = writer
        self.pos = None
        self.boots = None
        self.build = None
        self.header = None
        self.lines = []
        self.debug_lines = []  # DEBUG lines apart (the Modbus port counts)
        self.dec = None
        self.dec_build = None
        self.lock = threading.Lock()
        self.new_start = False

    def _decoder(self, build):
        if self.dec_build == build and self.dec and self.dec.poll() is None:
            return self.dec
        if self.dec:
            try:
                self.dec.stdin.close()
            except OSError:
                pass
        self.dec, self.dec_build = None, build
        bid = build.rstrip("+ ")
        elfs = sorted(e for name in ("openseplos.elf", "first-rust.elf")
                      for e in glob.glob(os.path.join(ELF_DIR, f"*{bid}*", name)))
        if not bid or not elfs:
            self.w.write({"ev": "fwlog-no-elf", "build": build})
            return None
        self.dec = subprocess.Popen(
            ["defmt-print", "-e", elfs[-1], "--log-format", "{t} {L} {s}"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        threading.Thread(target=self._read, args=(self.dec,), daemon=True).start()
        return self.dec

    def _read(self, p):
        for raw in p.stdout:
            line = raw.decode("utf-8", "replace").rstrip()
            if not line or "CrcMismatch" in line:
                continue
            self.w.write({"ev": "fwlog", "line": line})
            with self.lock:
                if " DEBUG " in line[:40]:
                    self.debug_lines = (self.debug_lines + [line])[-DEBUG_LINES:]
                else:
                    self.lines = (self.lines + [line])[-LOG_LINES:]

    def poll(self, read):
        """read(word, n) -> bytes, as peek.Bms.read (FC04 0x8000 + word)."""
        try:
            raw = read(0, 50)
        except Exception:
            self.header = None  # C firmware (exception 2) or no answer
            return
        w = struct.unpack(">50H", raw)
        u32 = lambda i: (w[i] << 16) | w[i + 1]
        if w[0] != 1:
            return
        head, size, boots, csr = u32(1), w[3], u32(4), u32(6)
        build = raw[16:24].decode("ascii", "replace").strip("\0 ")
        c = [u32(12 + 2 * i) for i in range(11)]
        crash = None
        if c[0] in CRASH:
            f = raw[68:100].split(b"\0")[0].decode("ascii", "replace")
            crash = {"kind": CRASH[c[0]], "start": c[1], "pc": f"0x{c[2]:08X}", "lr": f"0x{c[3]:08X}",
                     "cfsr": f"0x{c[5]:08X}", "file": f, "line": c[9], "irq": c[10]}
        self.new_start = self.boots is not None and boots != self.boots
        self.boots, self.build = boots, build
        self.header = {"build": build, "starts": boots, "head": head,
                       "reset_cause": ", ".join(n for b, n in CSR if csr >> b & 1) or "?",
                       "crash": crash, "crash_in_last_run": bool(crash and c[1] + 1 == boots)}
        if self.pos is None or head < self.pos:
            # First read, or the ring was re-initialised (power-off): from the
            # oldest byte, skipping the frame the ring cut.
            start = max(0, head - size)
            data = self._ring(read, size, start, head)
            if start:
                cut = data.find(b"\0")
                data = data[cut + 1:] if cut >= 0 else b""
        else:
            start = max(self.pos, head - size)
            data = self._ring(read, size, start, head)
        self.pos = head
        if data:
            self.w.write({"ev": "fwraw", "build": build, "b": data.hex()})
            dec = self._decoder(build)
            if dec:
                try:
                    dec.stdin.write(data)
                    dec.stdin.flush()
                except OSError:
                    self.dec = None

    @staticmethod
    def _ring(read, size, start, end):
        out, pos = bytearray(), start
        while pos < end:
            off = pos % size
            woff = off & ~1
            chunk = read(0x1000 + woff // 2, min(200, size - woff) // 2)[off - woff:]
            take = min(len(chunk), end - pos)
            out += chunk[:take]
            pos += take
        return bytes(out)

    def state(self):
        with self.lock:
            lines, debug = list(self.lines), list(self.debug_lines)
        h = self.header
        return {"fw": "openseplos" if h else "c-or-none", "fw_build": h["build"] if h else None,
                "fw_starts": h["starts"] if h else None, "fw_reset_cause": h["reset_cause"] if h else None,
                "fw_crash": h["crash"] if h else None,
                "fw_crash_text": (f"{h['crash']['kind']} at {h['crash']['file']}:{h['crash']['line']}"
                                  if h and h["crash"] and h["crash"]["kind"] == "panic"
                                  else f"{h['crash']['kind']} pc {h['crash']['pc']}" if h and h["crash"]
                                  else "none"),
                "fw_crash_in_last_run": h["crash_in_last_run"] if h else False,
                "fw_log_last": lines[-1][:250] if lines else None, "fw_log": lines,
                "fw_log_debug_last": debug[-1][:250] if debug else None, "fw_log_debug": debug}


DVCC_PHASES = {0: "bulk", 1: "absorption", 2: "float"}  # 0xFFFF: DVCC not running
FLOAT_REASONS = {0: "none yet", 1: "balanced", 2: "absorption time", 3: "cell stop", 4: "tail current",
                 5: "top-cell tail"}


# The time zone the BMS clock runs in (BMS-Studio sets the PC's wall
# time; a new pack may still have the factory's), e.g. Europe/Amsterdam.
# Unset: this container's time zone.
BMS_TZ = os.environ.get("BMS_TZ")


def rtc_iso(secs):
    """RTC seconds since 2000 (the BMS clock, wall time) as an ISO
    timestamp in `BMS_TZ`; None for 0."""
    if not secs:
        return None
    naive = datetime(2000, 1, 1) + timedelta(seconds=secs)
    if BMS_TZ:
        from zoneinfo import ZoneInfo
        return naive.replace(tzinfo=ZoneInfo(BMS_TZ)).isoformat()
    return datetime.fromtimestamp(time.mktime(naive.timetuple()), timezone.utc).isoformat()


T_BAND_C = 5


def learned_bands(w):
    """FC04 0xA150 x 0x10: the average cell's resistance per 5 degC band
    (outputs::balance_learn::t_band; the first and last bands are open)."""
    name = lambda k: f"<{T_BAND_C * (k + 1)}" if k == 0 else f">={T_BAND_C * k}" if k == 7 else f"{T_BAND_C * k}-{T_BAND_C * (k + 1)}"
    return dict(learn_r_abs_bands={name(k): round(w[k] / 1000, 3) for k in range(8) if w[k]},
                learn_r_abs_band_windows={name(k): w[8 + k] for k in range(8) if w[k]},
                learn_r_abs_band_list=[round(v / 1000, 3) if v else None for v in w[:8]])


def r_abs_now(s):
    """The learned average cell resistance for the pack's temperature now."""
    bands, t = s.get("learn_r_abs_band_list"), s.get("temp_avg")
    if not bands or t is None:
        return None
    return bands[min(max(int(t // T_BAND_C), 0), 7)]


def soc_learned(w):
    """FC04 0xA040 x 0x10 (soc::learn, REGISTERS.md "SOC learned"): the
    standby drain the SOC count adds, learned at full syncs, and the
    capacity learning's estimates. 0x8000 in an i16 field: none."""
    if w[0] != 1:
        return {}
    i16 = lambda v: None if v == 0x8000 else s16(v)
    est, err = i16(w[3]), i16(w[4])
    return dict(soc_drain_ma=w[1], soc_drain_estimates=w[2], soc_drain_last_ma=est,
                soc_sync_error_ah=None if err is None else round(err / 100, 2),
                soc_last_interval_h=round(w[5] / 10, 1) if w[2] else None,
                soc_interval_open=bool(w[6]), soc_interval_h=round(w[7] / 10, 1) if w[6] else None,
                soc_interval_charge_ah=round(s16(w[8]) / 100, 2) if w[6] else None,
                soc_interval_discharge_ah=w[9] if w[6] else None,
                soc_capacity_estimates=w[10], soc_capacity_last_ah=round(w[11] / 100, 2) if w[11] else None)


SOH_SOURCES = {0: "model", 1: "anchor estimates", 2: "plateau step"}


def soh(w):
    """FC04 0xA050 x 0x10 (soc::soh, REGISTERS.md "State of health"): where
    the SOH comes from, the measured capacity (the median of the qualified
    capacity estimates), the estimates."""
    if w[0] != 1:
        return {}
    return dict(soh_source=SOH_SOURCES.get(w[2]), soh_cycle_model=w[3] / 10,
                soh_measured=w[4] / 10 if w[4] else None,
                soh_capacity_ah=round(w[5] / 100, 2) if w[5] else None,
                soh_estimates=w[6], soh_estimates_median=w[7], soh_estimates_cold=w[8],
                soh_last_ah=round(w[9] / 100, 2) if w[9] else None,
                soh_last_temp=None if w[10] == 0x8000 else s16(w[10]) / 10,
                soh_last_age_d=None if w[11] == 0xFFFF else w[11])


SOH_LEVELS = {0: "model only", 1: "stale or scattered", 2: "consistent", 3: "two sources agree"}


def soh_parts(w):
    """FC04 0xA0C0 x 0x30 (soc::soh::Report::part, REGISTERS.md "State of
    health: its parts"): the plateau step, Q_low, the model, the resistance
    growth, the confidence."""
    if w[0] != 1:
        return {}
    ah = lambda v: round(v / 100, 2) if v else None
    c = w[0x1D]
    return dict(soh_target_ah=ah(w[1]), soh_top_median_ah=ah(w[2]), soh_top_n=w[3],
                soh_q_low_ah=ah(w[4]), soh_q_low_n=w[5] if w[4] else None,
                soh_top_last_ah=ah(w[6]), soh_top_last_25c_ah=ah(w[7]),
                soh_top_last_temp=None if w[8] == 0x8000 else s16(w[8]) / 10,
                soh_top_last_a=w[9] / 10 if w[6] else None,
                soh_top_last_age_d=None if w[0xA] == 0xFFFF else w[0xA],
                soh_steps_done=w[0xB], soh_steps_aborted=w[0xC],
                soh_model=w[0x14] / 10, soh_calendar=w[0x15] / 10, soh_cycle_loss=w[0x16] / 10,
                soh_age_days=w[0x17],
                soh_r_growth=w[0x18] / 10 if w[0x18] else None,
                soh_r_band=None if w[0x19] == 0xFFFF else f"{5 * w[0x19]}-{5 * w[0x19] + 5} °C",
                soh_r_now=w[0x1A] or None, soh_r_base=w[0x1B] or None, soh_r_rising_cells=w[0x1C],
                soh_confidence=SOH_LEVELS.get(c & 3), soh_confidence_word=c,
                soh_in_service=w[0x1E] or None)


def learned(w):
    """FC04 0xA100 x 0x50 (outputs::balance_learn): the state keys."""
    if w[0] != 1:
        return {}
    n = min(w[1], 16)
    r = [None if v == 0x8000 else round(s16(v) / 1000, 3) for v in w[0x10:0x10 + n]]
    lag = [None if v == 0xFFFF else round(v / 1000, 2) for v in w[0x20:0x20 + n]]
    bleed = list(w[0x30:0x30 + n])
    leak = [None if v == 0x8000 else s16(v) for v in w[0x40:0x40 + n]]
    known = lambda xs: [x for x in xs if x is not None]
    spread = lambda xs: round(max(known(xs)) - min(known(xs)), 3) if known(xs) else None
    crossed = [i + 1 for i, x in sorted(enumerate(lag), key=lambda e: (e[1] is None, e[1])) if x is not None]
    return dict(learn_r_windows=w[2], learn_charges=w[3], learn_pairs=w[4], learn_balance_ma=w[5] or None,
                learn_last_charge=rtc_iso(w[6] << 16 | w[7]),
                learn_r_abs_windows=w[8], learn_r_abs_last=round(w[9] / 1000, 3) if w[9] else None,
                learn_r_abs_last_temp=round(s16(w[0xA]) / 10, 1) if w[9] else None,
                learn_r_cells=r, learn_r_spread=spread(r),
                learn_lag_cells=lag, learn_lag_max=max(known(lag)) if known(lag) else None,
                learn_lag_order=crossed,
                learn_bleed_cells=bleed, learn_bleed_total=sum(bleed),
                learn_leak_cells=leak, learn_leak_spread=spread(leak))


CCL_BINDING = ["configured current", "OVP taper", "temperature window", "SOC taper", "GX lost", "backstop (raw)",
               "backstop (compensated)", "state of power", "cold limit", "hard stop", "ramp",
               "regulated absorption (C/25)"]
CCL_MODES = ["backstop (raw)", "compensated", "state of power", "compensated + state of power"]
IR_MODE_SET = ["auto", "off", "compensated only", "state of power only"]
R_STATES = ["learning", "active", "rejected", "?"]
BAND_REASONS = [(1, "out of range"), (2, "inconsistent windows"), (4, "changed fast"), (8, "above the colder band")]
CELL_REASONS = [(1, "out of range"), (8, "resistance rising")]
CCL_KEYS = ("ccl_sent", "ccl_target", "ccl_limiter", "ccl_max", "ccl_ovp", "ccl_temperature", "ccl_c_raw",
            "ccl_c_comp", "ccl_sop", "ccl_cold", "ccl_mode", "ccl_mode_set", "ccl_cold_set", "ccl_band",
            "ccl_r_lo", "ccl_r_hi", "ccl_comp_cell", "ccl_comp_mv", "ccl_sop_cell", "ccl_vrc_mv", "ccl_pending_mv",
            "ccl_bands", "ccl_learning", "ccl_cells", "ccl_anomaly", "ccl_anomalies", "ccl_rising",
            "ccl_rejected", "ccl_rejected_total")


def ccl(w):
    """FC04 0xA060 x 0x48 (charge::ccl::report, REGISTERS.md "Charge current
    limit"): the CCL and its limiters (A; None = no limit / not in force),
    the resistance in use and its learning state per band and cell."""
    if w[0] != 1:
        return {k: None for k in CCL_KEYS}  # DVCC not running
    a = lambda v: None if v == 0xFFFF else round(v / 10, 1)
    name = lambda k: f"{5 * k}-{5 * k + 5} °C"
    reasons = lambda bits, table: [t for b, t in table if bits & b]
    bands, learning, anomalies = {}, [], []
    for k in range(8):
        st = w[0x16] >> 2 * k & 3
        why = w[0x17 + k // 4] >> 4 * (k % 4) & 0xF
        if w[0x26 + k] or st or why:
            bands[name(k)] = {"state": R_STATES[st], "r_mohm": round(w[0x26 + k] / 1000, 3) if w[0x26 + k] else None,
                              "spread_mohm": round(w[0x40 + k] / 1000, 3) if w[0x40 + k] else None,
                              "reasons": reasons(why, BAND_REASONS)}
            learning.append(f"{name(k)} {R_STATES[st]}")
            anomalies += [f"band {name(k)}: {t}" for t in reasons(why, BAND_REASONS)]
    cells, rising = {}, []
    for c in range(16):
        st = w[0x19 + c // 8] >> 2 * (c % 8) & 3
        why = w[0x1B + c // 4] >> 4 * (c % 4) & 0xF
        base = w[0x2E + c]
        cells[c + 1] = {"state": R_STATES[st], "reasons": reasons(why, CELL_REASONS),
                        "baseline_mohm": None if base == 0x8000 else round(s16(base) / 1000, 3)}
        anomalies += [f"cell {c + 1}: {t}" for t in reasons(why, CELL_REASONS)]
        if why & 8:
            rising.append(c + 1)
    rej = dict(zip(("paused", "bleeding", "trend", "range"), w[0x20:0x24]))
    return dict(
        ccl_sent=a(w[1]), ccl_target=a(w[2]),
        ccl_limiter=CCL_BINDING[w[3]] if w[3] < len(CCL_BINDING) else str(w[3]),
        ccl_max=a(w[4]), ccl_ovp=a(w[5]), ccl_temperature=a(w[6]), ccl_c_raw=a(w[9]), ccl_c_comp=a(w[10]),
        ccl_sop=a(w[11]), ccl_cold=a(w[12]), ccl_mode=CCL_MODES[w[13] & 3],
        ccl_mode_set=IR_MODE_SET[w[0x24]] if w[0x24] < 4 else str(w[0x24]),
        ccl_cold_set="on" if w[0x25] == 0 else "off",
        ccl_band=None if w[14] == 0xFFFF else name(w[14]),
        ccl_r_lo=round(w[15] / 1000, 3) if w[15] else None, ccl_r_hi=round(w[16] / 1000, 3) if w[16] else None,
        ccl_comp_cell=w[0x11] or None, ccl_comp_mv=w[0x12], ccl_sop_cell=w[0x13] or None,
        ccl_vrc_mv=round(s16(w[0x14]) / 10, 1), ccl_pending_mv=round(s16(w[0x15]) / 10, 1),
        ccl_bands=bands, ccl_learning=", ".join(learning) or "nothing yet", ccl_cells=cells,
        ccl_anomaly=bool(w[0x1F]), ccl_anomalies=anomalies,
        ccl_rising=", ".join(f"cell {c}" for c in rising) or "none",
        ccl_rejected=rej, ccl_rejected_total=sum(rej.values()))


class BmsHa:
    def __init__(self, client, writer):
        self.c = client
        self.w = writer
        self.s = {}
        self.flags_key = None
        self.last_pub = 0.0
        self.last_ok = 0.0
        self.online = None
        self.serial = None
        self.gx = {}
        self.fw = FwLog(writer)

    # ---- decoding -------------------------------------------------------
    def on_reply(self, fc, reg, n, r):
        if fc == 4 and reg == 0xA00C and len(r) >= 5 and r[1] == 0x84:
            # Not OpenSeplos (C: exception 02): no version.
            if crc16(r[:-2]) == r[-2:]:
                self.set_fw_version(None)
            return
        if fc == 4 and reg == 0xA060 and len(r) >= 5 and r[1] == 0x84:
            # A build without the block (exception 02): unknown in HA. Only
            # a reply that passes its CRC (a corrupt frame wiped them).
            if crc16(r[:-2]) == r[-2:]:
                self.s.update({k: None for k in CCL_KEYS})
            return
        if len(r) < 5 or r[1] != fc or r[2] != len(r) - 5:
            return
        if crc16(r[:-2]) != r[-2:]:
            return
        d = r[3:-2]
        s = self.s
        if fc == 4 and reg == 0x1000 and n == 18:
            w = struct.unpack(">18H", d)
            s.update(pack_voltage=w[0] / 100, current=s16(w[1]) / 100,
                     remaining_ah=w[2] / 100, full_ah=w[3] / 100, total_discharge_ah=w[4] * 10,
                     soc=w[5] / 10, soh=w[6] / 10, cycles=w[7], cell_avg=w[8] / 1000,
                     temp_avg=k2c(w[9]), cell_max=w[10] / 1000, cell_min=w[11] / 1000,
                     temp_max=k2c(w[12]), temp_min=k2c(w[13]), dcl_bms=s16(w[15]), ccl_bms=w[16])
            s["power"] = round(s["pack_voltage"] * s["current"])
            s["learn_r_abs_now"] = r_abs_now(s)
            s["cell_spread_mv"] = w[10] - w[11]
            self.last_ok = time.time()
        elif fc == 4 and reg == 0x1100 and n == 26:
            w = struct.unpack(">26H", d)
            for i in range(16):
                s[f"cell_{i + 1}"] = w[i] / 1000
            for i in range(4):
                s[f"temp_cell_{i + 1}"] = k2c(w[16 + i])
            s["temp_ambient"], s["temp_mosfet"] = k2c(w[24]), k2c(w[25])
            hi = max(range(16), key=lambda i: w[i])
            lo = min(range(16), key=lambda i: w[i])
            s["cell_max_no"], s["cell_min_no"] = hi + 1, lo + 1
        elif fc == 1 and reg == 0x1200 and n == 144 and len(d) == 18:
            b = lambda off: d[off - 0x58]
            bal_mask = b(0x5E) | b(0x5F) << 8
            st = b(0x60)
            mos = b(0x67)
            bal = b(0x68)
            alarms, prots = [], []
            for off, names in FLAGS.items():
                for i, nm in enumerate(names):
                    if nm and b(off) >> i & 1:
                        (alarms if nm[1] == "a" else prots).append(nm[0])
            s.update(
                cells_low=bits(b(0x58) | b(0x59) << 8), cells_high=bits(b(0x5A) | b(0x5B) << 8),
                balancing_cells=bits(bal_mask), balancing_count=bin(bal_mask).count("1"),
                balancing=bool(bal & 0x01), balancing_idle=bool(bal & 0x02),
                # rt+0x68 bit5 (status_bits::balance::SPREAD_HIGH): the spread
                # passed the opening difference (cfg+0xA2) and cells are above
                # the start voltage: balancing may run (while charging) until
                # none is more than the stop difference above the lowest. Not
                # a block (before 2026-11-28 it was shown as "spread above
                # limit" under balancing_blocked).
                balancing_open=bool(bal & 0x20),
                balancing_blocked=("static time used up" if bal & 0x04 else
                                   "temperature" if bal & 0x08 else None),
                state=("discharging" if st & 0x01 else "charging" if st & 0x02 else
                       "standby" if st & 0x10 else "off" if st & 0x20 else f"0x{st:02X}"),
                fet_discharge=bool(mos & 0x01), fet_charge=bool(mos & 0x02),
                fet_limiter=bool(mos & 0x04), fet_heater=bool(mos & 0x08),
                charge_blocked=bool(mos & 0x10), discharge_blocked=bool(mos & 0x20),
                startup_done=bool(mos & 0x40),
                alarms=alarms, protections=prots, alarm=bool(alarms), protection=bool(prots),
                alarms_text=", ".join(alarms) or "none", protections_text=", ".join(prots) or "none",
                flags_raw=d.hex())
            key = (tuple(alarms), tuple(prots), mos & 0x3F, bal & 0x01, bal_mask)
            if key != self.flags_key:
                self.flags_key = key
                self.last_pub = 0.0  # publish at once
        elif fc == 4 and reg == 0xA000 and 3 <= n <= 6 and len(d) == 2 * n:
            # OpenSeplos settings and status (REGISTERS.md); 0xA003 (the
            # manual full-charge trigger), 0xA004/0xA005 (DVCC phase, float reason)
            # since 2026-11-28.
            w = struct.unpack(f">{n}H", d)
            days, since, active = w[:3]
            s.update(full_charge_request_days=days, days_since_full=None if since == 0xFFFF else since,
                     full_charge_request=bool(active))
            if n >= 4:
                s.update(full_charge_request_by_hand=bool(w[3]))
            if n >= 6:
                s.update(dvcc_phase=DVCC_PHASES.get(w[4]), dvcc_float_reason=FLOAT_REASONS.get(w[5]))
        elif fc == 4 and reg == 0xA00C and n == 4 and len(d) == 8:
            # The firmware version (REGISTERS.md, since 2.0.0; older builds
            # read 0): major, minor, patch, flags (bit 0 pre-release, bit 1
            # a V10 board's build, bit 2 a 48100 build; both 48100-v10, neither 48200-v11).
            major, minor, patch, flags = struct.unpack(">4H", d)
            board = (('48100-v10' if flags & 2 else '48100-v11') if flags & 4 else '48200-v10' if flags & 2 else '48200-v11')
            self.set_fw_version(f"{major}.{minor}.{patch}{'-pre' if flags & 1 else ''} {board}"
                                if (major, minor, patch) != (0, 0, 0) else None)
        elif fc == 4 and reg == 0xA100 and n == 0x50 and len(d) == 160:
            s.update(learned(struct.unpack(">80H", d)))
        elif fc == 4 and reg == 0xA060 and n == 0x48 and len(d) == 0x90:
            s.update(ccl(struct.unpack(">72H", d)))
        elif fc == 4 and reg == 0xA040 and n == 0x10 and len(d) == 32:
            s.update(soc_learned(struct.unpack(">16H", d)))
        elif fc == 4 and reg == 0xA050 and n == 0x10 and len(d) == 32:
            s.update(soh(struct.unpack(">16H", d)))
        elif fc == 4 and reg == 0xA0C0 and n == 0x30 and len(d) == 0x60:
            s.update(soh_parts(struct.unpack(">48H", d)))
        elif fc == 4 and reg == 0xA150 and n == 0x10 and len(d) == 32:
            s.update(learned_bands(struct.unpack(">16H", d)))
            s["learn_r_abs_now"] = r_abs_now(s)
        elif fc == 4 and reg == 0x1700 and len(d) >= 100:
            self.serial = d[40:72].split(b"\0")[0].decode("ascii", "replace").strip() or None

    def set_fw_version(self, v):
        if v != self.s.get("fw_version"):
            self.s["fw_version"] = v
            self.discovery()  # sw_version
            self.last_pub = 0.0

    def on_gx(self, key, v):
        m = {"battery/512/Info/MaxChargeVoltage": "gx_cvl", "battery/512/Info/MaxChargeCurrent": "gx_ccl",
             "battery/512/Info/MaxDischargeCurrent": "gx_dcl", "vebus/275/Mode": "gx_vebus_mode",
             "battery/512/Soc": "gx_soc", "battery/512/FirmwareVersion": "gx_fw_version"}
        if key in m:
            self.gx[m[key]] = v

    # ---- publishing -----------------------------------------------------
    def discovery(self):
        dev = {"identifiers": [BASE], "name": "Seplos BMS",
               "manufacturer": "Seplos / OpenSeplos", "model": "BMS 3.0 48200 (V11)"}
        if self.serial:
            # Not before 0x1700 is read: HA rejects the whole config for a
            # null serial_number.
            dev["serial_number"] = self.serial
        if self.fw.header:
            # OpenSeplos: the version (FC04 0xA00C, "2.0.0"; before 2.0.0
            # the GX's 0x35F, e.g. 512 = 2.0), the build from the log
            # header: "OpenSeplos 2.0.0 (build a2ccc70)".
            v = self.gx.get("gx_fw_version")
            ver = (f" {self.s['fw_version']}" if self.s.get("fw_version") else
                   f" {int(v) >> 8}.{int(v) & 0xFF}" if isinstance(v, (int, float)) and v else "")
            dev["sw_version"] = f"OpenSeplos{ver} (build {self.fw.header['build']})"
        else:
            dev["sw_version"] = "Seplos C firmware"
        st = f"{BASE}/state"
        av = [{"topic": f"{BASE}/availability"}]

        def pub(comp, oid, name, **kw):
            cfg = {"name": name, "unique_id": f"{BASE}_{oid}", "default_entity_id": f"{comp}.{BASE}_{oid}",
                   "state_topic": st, "availability": av, "device": dev,
                   "value_template": kw.pop("vt", f"{{{{ value_json.{oid} }}}}")}
            cfg.update(kw)
            self.c.publish(f"{HA_PREFIX}/{comp}/{BASE}/{oid}/config", json.dumps(cfg), retain=True)

        V = dict(device_class="voltage", unit_of_measurement="V", state_class="measurement")
        for i in range(1, 17):
            pub("sensor", f"cell_{i}", f"Cell {i}", suggested_display_precision=3, **V)
        pub("sensor", "pack_voltage", "Pack voltage", suggested_display_precision=2, **V)
        pub("sensor", "cell_max", "Highest cell", suggested_display_precision=3, **V)
        pub("sensor", "cell_min", "Lowest cell", suggested_display_precision=3, **V)
        pub("sensor", "cell_avg", "Average cell", suggested_display_precision=3, **V)
        pub("sensor", "cell_spread_mv", "Cell spread", unit_of_measurement="mV", state_class="measurement",
            icon="mdi:arrow-expand-vertical")
        pub("sensor", "cell_max_no", "Highest cell number", icon="mdi:numeric")
        pub("sensor", "cell_min_no", "Lowest cell number", icon="mdi:numeric")
        pub("sensor", "current", "Current", device_class="current", unit_of_measurement="A",
            state_class="measurement", suggested_display_precision=2)
        pub("sensor", "power", "Power", device_class="power", unit_of_measurement="W", state_class="measurement")
        pub("sensor", "soc", "State of charge", device_class="battery", unit_of_measurement="%",
            state_class="measurement")
        pub("sensor", "soh", "State of health", unit_of_measurement="%", state_class="measurement",
            icon="mdi:battery-heart-variant")
        pub("sensor", "remaining_ah", "Remaining capacity", unit_of_measurement="Ah", state_class="measurement",
            icon="mdi:battery-50")
        pub("sensor", "full_ah", "Full capacity", unit_of_measurement="Ah", icon="mdi:battery")
        pub("sensor", "cycles", "Cycles", state_class="total_increasing", icon="mdi:battery-sync")
        pub("sensor", "total_discharge_ah", "Total discharged", unit_of_measurement="Ah",
            state_class="total_increasing", icon="mdi:battery-arrow-down")
        T = dict(device_class="temperature", unit_of_measurement="°C", state_class="measurement")
        for i in range(1, 5):
            pub("sensor", f"temp_cell_{i}", f"Cell temperature {i}", **T)
        pub("sensor", "temp_ambient", "Ambient temperature", **T)
        pub("sensor", "temp_mosfet", "MOSFET temperature", **T)
        pub("sensor", "ccl_bms", "Charge current limit (BMS)", device_class="current", unit_of_measurement="A")
        pub("sensor", "dcl_bms", "Discharge current limit (BMS)", device_class="current", unit_of_measurement="A")
        for k, n, u in (("gx_cvl", "GX charge voltage limit", "V"), ("gx_ccl", "GX charge current limit", "A"),
                        ("gx_dcl", "GX discharge current limit", "A")):
            pub("sensor", k, n, unit_of_measurement=u, state_class="measurement",
                device_class="voltage" if u == "V" else "current")
        pub("sensor", "state", "State", icon="mdi:battery-charging")
        pub("sensor", "balancing_count", "Cells balancing", icon="mdi:scale-balance",
            json_attributes_topic=st,
            json_attributes_template="{{ {'cells': value_json.balancing_cells, "
                                     "'blocked': value_json.balancing_blocked, "
                                     "'open': value_json.balancing_open} | tojson }}")
        pub("sensor", "alarms_text", "Alarms", icon="mdi:alert",
            json_attributes_topic=st,
            json_attributes_template="{{ {'alarms': value_json.alarms, 'cells_high': value_json.cells_high, "
                                     "'cells_low': value_json.cells_low} | tojson }}")
        pub("sensor", "protections_text", "Protections", icon="mdi:shield-alert",
            json_attributes_topic=st,
            json_attributes_template="{{ {'protections': value_json.protections} | tojson }}")
        B = lambda k, n, **kw: pub("binary_sensor", k, n, payload_on=True, payload_off=False,
                                   vt=f"{{{{ value_json.{k} }}}}", **kw)
        B("balancing", "Balancing", icon="mdi:scale-balance")
        B("alarm", "Alarm", device_class="problem")
        B("protection", "Protection active", device_class="problem")
        B("fet_charge", "Charge MOSFET", device_class="power")
        B("fet_discharge", "Discharge MOSFET", device_class="power")
        B("charge_blocked", "Charging blocked", device_class="problem")
        B("discharge_blocked", "Discharging blocked", device_class="problem")
        B("fet_heater", "Heater", device_class="heat")
        # OpenSeplos settings / status (FC04 0xA000) and balancing learned per
        # pack (FC04 0xA100); unknown until read (C firmware: never).
        O = lambda k: f"{{{{ value_json.{k} | default(none) }}}}"
        pub("sensor", "full_charge_request_days", "Full-charge request after", unit_of_measurement="d",
            icon="mdi:calendar-refresh", vt=O("full_charge_request_days"))
        pub("sensor", "days_since_full", "Days since full charge", unit_of_measurement="d",
            state_class="measurement", icon="mdi:battery-clock", vt=O("days_since_full"))
        pub("binary_sensor", "full_charge_request", "Full-charge request", payload_on=True, payload_off=False,
            icon="mdi:battery-arrow-up", vt=O("full_charge_request"))
        pub("binary_sensor", "full_charge_request_by_hand", "Full-charge manual trigger", payload_on=True,
            payload_off=False, icon="mdi:gesture-tap-button", vt=O("full_charge_request_by_hand"))
        pub("sensor", "dvcc_phase", "DVCC phase", icon="mdi:battery-sync", vt=O("dvcc_phase"))
        pub("binary_sensor", "balancing_open", "Balancing open (spread above the opening difference)",
            payload_on=True, payload_off=False, icon="mdi:scale-unbalanced", vt=O("balancing_open"))
        pub("sensor", "dvcc_float_reason", "Last float reason", icon="mdi:battery-check",
            vt=O("dvcc_float_reason"))
        pub("sensor", "learn_balance_ma", "Balance current (learned)", device_class="current",
            unit_of_measurement="mA", state_class="measurement", vt=O("learn_balance_ma"))
        pub("sensor", "learn_charges", "Knee charges seen", state_class="total_increasing",
            icon="mdi:chart-bell-curve-cumulative", vt=O("learn_charges"))
        pub("sensor", "learn_pairs", "Knee charge pairs", icon="mdi:counter", entity_category="diagnostic",
            vt=O("learn_pairs"))
        pub("sensor", "learn_r_windows", "Resistance windows", icon="mdi:counter", entity_category="diagnostic",
            vt=O("learn_r_windows"))
        pub("sensor", "learn_last_charge", "Last knee charge", device_class="timestamp", vt=O("learn_last_charge"))
        # The average cell's resistance (absolute), per 5 degC band.
        pub("sensor", "learn_r_abs_now", "Cell resistance at this temperature (learned)", unit_of_measurement="mΩ",
            state_class="measurement", icon="mdi:omega", suggested_display_precision=3, vt=O("learn_r_abs_now"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'bands': value_json.learn_r_abs_bands | default({}), "
                                     "'windows': value_json.learn_r_abs_band_windows | default({})} | tojson }}")
        pub("sensor", "learn_r_abs_last", "Cell resistance, last window", unit_of_measurement="mΩ",
            state_class="measurement", icon="mdi:omega", suggested_display_precision=3, vt=O("learn_r_abs_last"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'temperature': value_json.learn_r_abs_last_temp | default(none)} | tojson }}")
        pub("sensor", "learn_r_abs_windows", "Cell resistance windows", icon="mdi:counter",
            entity_category="diagnostic", vt=O("learn_r_abs_windows"))
        cells = lambda k: dict(json_attributes_topic=st,
                               json_attributes_template=f"{{{{ {{'cells': value_json.{k} | default([])}} | tojson }}}}")
        pub("sensor", "learn_r_spread", "Cell resistance spread", unit_of_measurement="mΩ",
            state_class="measurement", icon="mdi:omega", suggested_display_precision=3,
            vt=O("learn_r_spread"), **cells("learn_r_cells"))
        pub("sensor", "learn_lag_max", "Knee lag, last charge", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:sort-numeric-ascending", suggested_display_precision=2,
            vt=O("learn_lag_max"), json_attributes_topic=st,
            json_attributes_template="{{ {'cells': value_json.learn_lag_cells | default([]), "
                                     "'order': value_json.learn_lag_order | default([])} | tojson }}")
        pub("sensor", "learn_bleed_total", "Bleed since knee charge", unit_of_measurement="min",
            state_class="measurement", icon="mdi:water-outline", vt=O("learn_bleed_total"),
            **cells("learn_bleed_cells"))
        pub("sensor", "learn_leak_spread", "Leakage spread", unit_of_measurement="µA",
            state_class="measurement", icon="mdi:water-alert-outline", vt=O("learn_leak_spread"),
            **cells("learn_leak_cells"))
        # What the SOC estimator learned (FC04 0xA040): the standby drain it
        # counts (50 mA until the first full-to-full interval), the error the
        # last full sync showed, the open interval, the capacity estimates.
        pub("sensor", "soc_drain_ma", "Standby drain (learned)", device_class="current", unit_of_measurement="mA",
            state_class="measurement", icon="mdi:battery-minus-outline", vt=O("soc_drain_ma"))
        pub("sensor", "soc_drain_estimates", "Standby drain estimates", state_class="total_increasing",
            icon="mdi:counter", vt=O("soc_drain_estimates"))
        pub("sensor", "soc_drain_last_ma", "Standby drain, last estimate", device_class="current",
            unit_of_measurement="mA", state_class="measurement", icon="mdi:battery-minus-outline",
            vt=O("soc_drain_last_ma"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'interval_h': value_json.soc_last_interval_h | default(none)} | tojson }}")
        pub("sensor", "soc_sync_error_ah", "SOC error at the last full sync", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:delta", suggested_display_precision=2, vt=O("soc_sync_error_ah"))
        pub("binary_sensor", "soc_interval_open", "SOC learning interval open", payload_on=True,
            payload_off=False, icon="mdi:timer-sand", vt=O("soc_interval_open"))
        pub("sensor", "soc_interval_h", "SOC learning interval", unit_of_measurement="h", state_class="measurement",
            icon="mdi:timer-outline", entity_category="diagnostic", vt=O("soc_interval_h"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'charge_ah': value_json.soc_interval_charge_ah | default(none), "
                                     "'discharge_ah': value_json.soc_interval_discharge_ah | default(none)} | tojson }}")
        pub("sensor", "soc_capacity_estimates", "Capacity estimates", state_class="total_increasing",
            icon="mdi:counter", vt=O("soc_capacity_estimates"))
        pub("sensor", "soc_capacity_last_ah", "Capacity, last estimate", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:battery-high", suggested_display_precision=1,
            vt=O("soc_capacity_last_ah"))
        # The state of health (FC04 0xA050): where the SOH comes from (the
        # cycle model until three qualified capacity estimates), the
        # measured capacity (their median), the estimates.
        pub("sensor", "soh_source", "SOH source", icon="mdi:battery-heart-variant", vt=O("soh_source"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'cycle_model': value_json.soh_cycle_model | default(none), "
                                     "'measured': value_json.soh_measured | default(none), "
                                     "'cycles': value_json.cycles | default(none)} | tojson }}")
        pub("sensor", "soh_capacity_ah", "Capacity, measured", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:battery-check", suggested_display_precision=1,
            vt=O("soh_capacity_ah"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'estimates_in_median': value_json.soh_estimates_median | default(none), "
                                     "'last_ah': value_json.soh_last_ah | default(none), "
                                     "'last_coldest_c': value_json.soh_last_temp | default(none), "
                                     "'last_age_days': value_json.soh_last_age_d | default(none)} | tojson }}")
        pub("sensor", "soh_estimates", "SOH capacity estimates", state_class="total_increasing",
            icon="mdi:counter", vt=O("soh_estimates"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'not_qualified_temperature': value_json.soh_estimates_cold "
                                     "| default(none)} | tojson }}")
        # The state of health's parts (FC04 0xA0C0): how sure it is, the
        # capacity it moves toward (its source: "SOH source" above, now also
        # "plateau step"), the last plateau-step result, the resistance
        # growth, the model.
        pub("sensor", "soh_confidence", "SOH confidence", icon="mdi:check-decagram", vt=O("soh_confidence"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'word': value_json.soh_confidence_word | default(none), "
                                     "'steps_completed': value_json.soh_steps_done | default(none), "
                                     "'steps_aborted': value_json.soh_steps_aborted | default(none)} | tojson }}")
        pub("sensor", "soh_target_ah", "Capacity target", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:battery-sync", suggested_display_precision=1,
            vt=O("soh_target_ah"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'source': value_json.soh_source | default(none), "
                                     "'q_low_ah': value_json.soh_q_low_ah | default(none), "
                                     "'q_low_calibrations': value_json.soh_q_low_n | default(none), "
                                     "'q_top_median_ah': value_json.soh_top_median_ah | default(none), "
                                     "'q_top_kept': value_json.soh_top_n | default(none)} | tojson }}")
        pub("sensor", "soh_top_last_25c_ah", "Plateau step Q_top", unit_of_measurement="Ah",
            state_class="measurement", icon="mdi:stairs-down", suggested_display_precision=1,
            vt=O("soh_top_last_25c_ah"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'as_measured_ah': value_json.soh_top_last_ah | default(none), "
                                     "'temperature_c': value_json.soh_top_last_temp | default(none), "
                                     "'current_a': value_json.soh_top_last_a | default(none), "
                                     "'age_days': value_json.soh_top_last_age_d | default(none)} | tojson }}")
        pub("sensor", "soh_r_growth", "Resistance growth", unit_of_measurement="%",
            state_class="measurement", icon="mdi:omega", suggested_display_precision=1,
            vt=O("soh_r_growth"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'band': value_json.soh_r_band | default(none), "
                                     "'now_uohm': value_json.soh_r_now | default(none), "
                                     "'baseline_uohm': value_json.soh_r_base | default(none), "
                                     "'cells_rising': value_json.soh_r_rising_cells | default(none)} | tojson }}")
        pub("sensor", "soh_model", "SOH model", unit_of_measurement="%", state_class="measurement",
            icon="mdi:chart-bell-curve", suggested_display_precision=1, vt=O("soh_model"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'calendar_loss': value_json.soh_calendar | default(none), "
                                     "'cycle_loss': value_json.soh_cycle_loss | default(none), "
                                     "'effective_age_days': value_json.soh_age_days | default(none), "
                                     "'in_service_day': value_json.soh_in_service | default(none)} | tojson }}")
        # "Equivalent full cycles" (0xA05C) retired: the cycle count
        # ("Cycles", 0x1007) is the same number since the firmware counts
        # equivalent full cycles; an empty retained config removes it.
        self.c.publish(f"{HA_PREFIX}/sensor/{BASE}/equivalent_cycles/config", "", retain=True)
        # The charge current limit and its limiters (FC04 0xA060,
        # charge::ccl): None = no limit / not in force; unknown with a
        # build without the block.
        A = dict(device_class="current", unit_of_measurement="A", state_class="measurement",
                 suggested_display_precision=1)
        pub("sensor", "ccl_sent", "CCL", icon="mdi:current-dc", vt=O("ccl_sent"), **A,
            json_attributes_topic=st,
            json_attributes_template="{{ {'target': value_json.ccl_target | default(none), "
                                     "'configured': value_json.ccl_max | default(none), "
                                     "'ovp_taper': value_json.ccl_ovp | default(none), "
                                     "'temperature_window': value_json.ccl_temperature | default(none)} | tojson }}")
        for k, n in (("ccl_c_raw", "CCL (backstop)"), ("ccl_c_comp", "CCL (compensated)"),
                     ("ccl_sop", "CCL (state of power)"), ("ccl_cold", "CCL (cold limit)")):
            pub("sensor", k, n, icon="mdi:current-dc", vt=O(k), **A)
        pub("sensor", "ccl_limiter", "CCL limiter", icon="mdi:car-speed-limiter", vt=O("ccl_limiter"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'compensated_cell': value_json.ccl_comp_cell | default(none), "
                                     "'correction_mv': value_json.ccl_comp_mv | default(none), "
                                     "'state_of_power_cell': value_json.ccl_sop_cell | default(none)} | tojson }}")
        pub("sensor", "ccl_mode", "Charge limit mode", icon="mdi:tune-variant", vt=O("ccl_mode"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'ir_mode_set': value_json.ccl_mode_set | default(none), "
                                     "'cold_limit': value_json.ccl_cold_set | default(none)} | tojson }}")
        pub("sensor", "ccl_r_lo", "Cell resistance used", unit_of_measurement="mΩ", state_class="measurement",
            icon="mdi:omega", suggested_display_precision=3, vt=O("ccl_r_lo"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'high': value_json.ccl_r_hi | default(none), "
                                     "'band': value_json.ccl_band | default(none)} | tojson }}")
        pub("sensor", "ccl_comp_mv", "IR correction", unit_of_measurement="mV", state_class="measurement",
            icon="mdi:arrow-collapse-down", vt=O("ccl_comp_mv"))
        pub("sensor", "ccl_pending_mv", "Polarization to come", unit_of_measurement="mV", state_class="measurement",
            icon="mdi:sine-wave", entity_category="diagnostic", vt=O("ccl_pending_mv"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'v_rc_mv': value_json.ccl_vrc_mv | default(none)} | tojson }}")
        pub("sensor", "ccl_learning", "Resistance learning", icon="mdi:school-outline", vt=O("ccl_learning"),
            json_attributes_topic=st,
            json_attributes_template="{{ {'bands': value_json.ccl_bands | default({}), "
                                     "'cells': value_json.ccl_cells | default({})} | tojson }}")
        pub("binary_sensor", "ccl_anomaly", "Resistance learning anomaly", payload_on=True, payload_off=False,
            device_class="problem", vt=O("ccl_anomaly"), json_attributes_topic=st,
            json_attributes_template="{{ {'anomalies': value_json.ccl_anomalies | default([])} | tojson }}")
        pub("sensor", "ccl_rising", "Cell resistance rising", icon="mdi:trending-up", vt=O("ccl_rising"))
        pub("sensor", "ccl_rejected_total", "Resistance windows dropped", icon="mdi:counter",
            entity_category="diagnostic", vt=O("ccl_rejected_total"), json_attributes_topic=st,
            json_attributes_template="{{ (value_json.ccl_rejected | default({})) | tojson }}")
        pub("sensor", "fw_version", "Firmware version", icon="mdi:chip", entity_category="diagnostic",
            vt=O("fw_version"))
        pub("sensor", "fw_build", "Firmware build", icon="mdi:chip", entity_category="diagnostic")
        pub("sensor", "fw_starts", "Firmware starts", icon="mdi:restart", entity_category="diagnostic",
            state_class="total_increasing")
        pub("sensor", "fw_reset_cause", "Last reset cause", icon="mdi:restart-alert", entity_category="diagnostic")
        pub("sensor", "fw_crash_text", "Last crash", icon="mdi:bug", entity_category="diagnostic",
            json_attributes_topic=st, json_attributes_template="{{ (value_json.fw_crash or {}) | tojson }}")
        B("fw_crash_in_last_run", "Crashed in the last run", device_class="problem", entity_category="diagnostic")
        pub("sensor", "fw_log_last", "Firmware log", icon="mdi:text-box-outline", entity_category="diagnostic",
            json_attributes_topic=st, json_attributes_template="{{ {'lines': value_json.fw_log} | tojson }}")
        pub("sensor", "fw_log_debug_last", "Firmware log (debug)", icon="mdi:text-box-search-outline",
            entity_category="diagnostic", json_attributes_topic=st,
            json_attributes_template="{{ {'lines': value_json.fw_log_debug | default([])} | tojson }}")

    def tick(self, fw_read=None):
        now = time.time()
        online = now - self.last_ok < 30
        if online != self.online:
            self.online = online
            self.c.publish(f"{BASE}/availability", "online" if online else "offline", retain=True)
        if fw_read:
            had = self.fw.header
            self.fw.poll(fw_read)
            if bool(had) != bool(self.fw.header) or self.fw.new_start:
                self.discovery()  # sw_version
                self.last_pub = 0.0
        if online and now - self.last_pub >= HA_PERIOD_S:
            self.last_pub = now
            out = dict(self.s)
            out.update(self.gx)
            out.update(self.fw.state())
            self.c.publish(f"{BASE}/state", json.dumps(out))


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])
