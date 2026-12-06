#!/usr/bin/env python3
"""Balancing analysis from batlog recordings (any Seplos 3.0 pack).

Reads batlog JSON lines (plain or .gz): the BMS polls FC04 0x1000 (pack),
FC04 0x1100 (cells, temperatures) and FC01 0x1200 (status bits, balancing
mask). Cell count and capacity come from the data; nothing is fitted to
one pack. Reports:

  1. Per-cell resistance (cell + its connections) relative to the cell
     average: what makes a cell look fuller or emptier under current.
  2. Cell order at the top knee: during each charge that reaches
     --knee mV, when each cell crosses it, and the charge (Ah) that flowed
     between the first cell and each other cell, i.e. how far each cell was
     ahead, with the voltages compensated for (1).
  3. Balancing: seconds each cell was bled, per day.
  4. Rest: cell deviations from the mean after --rest-min minutes below
     1 A (OCV spread), by voltage band.

usage: balance_analysis.py LOG [LOG ...] [--knee 3450] [--json out.json]

Also: --ha EXPORT.jsonl.gz, a GX history export (battery/512/... topics) for
the long-term top-of-charge spread per day (10 mV resolution).
"""
import argparse
import gzip
import json
import math
import statistics
import struct
import sys
from collections import defaultdict
from datetime import datetime, timezone


def open_any(p):
    return gzip.open(p, "rt") if p.endswith(".gz") else open(p)


def load(paths):
    """Per-poll samples, time ordered: dict(t, i, v, soc, full, cells[], mask, state)."""
    pack, cells, bits = {}, {}, {}
    for p in paths:
        with open_any(p) as f:
            for line in f:
                if '"q":"0004100000' not in line and '"q":"00041100' not in line and '"q":"00011200' not in line:
                    continue
                try:
                    o = json.loads(line)
                    r = bytes.fromhex(o["r"])
                except (ValueError, KeyError):
                    continue
                if len(r) < 5 or r[2] != len(r) - 5:
                    continue
                d, t, q = r[3:-2], o["t"], o["q"]
                if q.startswith("00041000") and len(d) == 36:
                    w = struct.unpack(">18H", d)
                    pack[round(t)] = (s16(w[1]) / 100, w[0] / 100, w[5] / 10, w[3] / 100)
                elif q.startswith("00041100") and len(d) == 52:
                    w = struct.unpack(">26H", d)
                    cells[round(t)] = list(w[:16])
                elif q.startswith("00011200") and len(d) == 18:
                    bits[round(t)] = (d[0x5E - 0x58] | d[0x5F - 0x58] << 8, d[0x60 - 0x58])
    out = []
    for t in sorted(cells):
        p = pack.get(t) or pack.get(t - 1) or pack.get(t + 1)
        b = bits.get(t) or bits.get(t - 1) or bits.get(t + 1)
        if not p:
            continue
        c = [x for x in cells[t] if x > 0]
        out.append(dict(t=t, i=p[0], v=p[1], soc=p[2], full=p[3], cells=c,
                        mask=b[0] if b else 0, state=b[1] if b else 0))
    return out


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def day(t):
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%d")


def relative_resistance(s, window=600, min_range=20.0):
    """Per cell: its resistance minus the cells' average (mOhm), the part
    that makes one cell look fuller or emptier than another under current.
    In windows of `window` s on the plateau (all cells below 3400 mV) with
    at least `min_range` A of current swing, the slope of (cell - mean of
    cells) against current; median over the windows. The OCV differences
    between cells are nearly constant within a window and drop out."""
    n = len(s[0]["cells"])
    per = [[] for _ in range(n)]
    k = 0
    while k < len(s):
        j = k
        while j < len(s) and s[j]["t"] - s[k]["t"] < window:
            j += 1
        w = [x for x in s[k:j] if len(x["cells"]) == n and max(x["cells"]) < 3400]
        k = j
        if len(w) < window // 2:
            continue
        cur = [x["i"] for x in w]
        if max(cur) - min(cur) < min_range:
            continue
        mi = statistics.mean(cur)
        sxx = sum((i - mi) ** 2 for i in cur)
        for c in range(n):
            dev = [x["cells"][c] - sum(x["cells"]) / n for x in w]
            md = statistics.mean(dev)
            per[c].append(sum((i - mi) * (d - md) for i, d in zip(cur, dev)) / sxx)
    return [(statistics.median(p) if p else None, len(p)) for p in per]


def knee_crossings(s, r_mohm, knee):
    """For each charge (current > 2 A) that takes the highest cell past
    `knee` mV: per cell the Ah charged after the first cell crossed until
    this one did (IR-compensated voltages; None if it never did within the
    charge)."""
    out = []
    k = 0
    n = len(s[0]["cells"])
    r = [x or 0.0 for x, _ in r_mohm]
    while k < len(s):
        if s[k]["i"] > 2 and knee - 60 <= max(s[k]["cells"]) < knee - 20:
            start = k
            while k < len(s) and s[k]["i"] > -2 and (k == start or s[k]["t"] - s[k - 1]["t"] < 30):
                k += 1
            seg = s[start:k]
            ah = 0.0
            first, cross, ahs = None, [None] * n, [None] * n
            peak = 0
            for j, x in enumerate(seg):
                if j:
                    ah += x["i"] * (x["t"] - seg[j - 1]["t"]) / 3600
                if len(x["cells"]) != n:
                    continue
                comp = [x["cells"][c] - x["i"] * r[c] for c in range(n)]
                peak = max(peak, max(x["cells"]))
                for c in range(n):
                    if cross[c] is None and comp[c] >= knee:
                        cross[c], ahs[c] = x["t"], ah
                        if first is None:
                            first = ah
            if first is not None:
                out.append(dict(start=seg[0]["t"], end=seg[-1]["t"], peak_mv=peak,
                                lead_ah=[None if a is None else round(a - first, 2) for a in ahs],
                                i_at_first=round(next(x["i"] for x in seg if x["t"] == min(t for t in cross if t)), 1)))
        else:
            k += 1
    return out


def balancing(s):
    per_day = defaultdict(lambda: [0] * 16)
    for j in range(1, len(s)):
        dt = min(s[j]["t"] - s[j - 1]["t"], 5)
        m = s[j]["mask"]
        for c in range(16):
            if m >> c & 1:
                per_day[day(s[j]["t"])][c] += dt
    return dict(per_day)


def rest_spread(s, rest_min):
    """Deviation of each cell from the mean at rest, after rest_min minutes
    below 1 A, sampled once per rest period, by mean-voltage band."""
    out = []
    k = 0
    while k < len(s):
        if abs(s[k]["i"]) < 1:
            start = k
            k += 1
            while k < len(s) and abs(s[k]["i"]) < 1 and s[k]["t"] - s[k - 1]["t"] < 30:
                k += 1
            if s[k - 1]["t"] - s[start]["t"] >= rest_min * 60:
                x = s[k - 1]
                m = statistics.mean(x["cells"])
                out.append(dict(t=x["t"], rest_min=round((x["t"] - s[start]["t"]) / 60),
                                mean_mv=round(m), dev_mv=[round(v - m, 1) for v in x["cells"]]))
        else:
            k += 1
    return out


def ha_top_spread(path, knee_v):
    """Per day: highest MaxCellVoltage and the spread (Max - Min cell) at
    that moment, from a GX history export."""
    mx, mn = {}, {}
    best = {}
    with open_any(path) as f:
        for line in f:
            if "CellVoltage" not in line:
                continue
            o = json.loads(line)
            if o["m"].endswith("MaxCellVoltage"):
                mx = (o["t"], o["v"])
            elif o["m"].endswith("MinCellVoltage"):
                mn = (o["t"], o["v"])
            else:
                continue
            if not mx or not mn or abs(mx[0] - mn[0]) > 60 or mx[1] is None or mn[1] is None:
                continue
            d = day(mx[0])
            if mx[1] >= knee_v and (d not in best or mx[1] >= best[d][0]):
                best[d] = (mx[1], round((mx[1] - mn[1]) * 1000))
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="*")
    ap.add_argument("--knee", type=int, default=3450, help="top knee, mV (LFP)")
    ap.add_argument("--rest-min", type=int, default=30)
    ap.add_argument("--ha", help="GX history export for the long-term top spread")
    ap.add_argument("--json")
    a = ap.parse_args()
    res = {}
    if a.logs:
        t0 = __import__("time").time()
        s = load(a.logs)
        print(f"(parsed in {__import__('time').time() - t0:.0f} s)", file=sys.stderr)
        if not s:
            sys.exit("no BMS polls found")
        n = len(s[0]["cells"])
        print(f"{len(s)} samples, {day(s[0]['t'])} .. {day(s[-1]['t'])}, {n} cells, "
              f"full {s[-1]['full']} Ah")
        print(f"current {min(x['i'] for x in s):.1f} .. {max(x['i'] for x in s):.1f} A, "
              f"highest cell {max(max(x['cells']) for x in s)} mV, SOC {min(x['soc'] for x in s)}..{max(x['soc'] for x in s)} %")

        print("\n1. Resistance per cell relative to the cell average (mOhm, cell +")
        print("   connections; regression in 10 min windows on the plateau):")
        rr = relative_resistance(s)
        res["relative_resistance_mohm"] = rr
        print("   " + "  ".join(f"{c + 1}:{x:+.3f}" if x is not None else f"{c + 1}:-" for c, (x, k) in enumerate(rr))
              + f"  ({rr[0][1]} windows)")
        rv = [x for x, _ in rr if x is not None]
        if rv:
            print(f"   spread {max(rv) - min(rv):.3f} mOhm -> {(max(rv) - min(rv)) * 100:.0f} mV between cells at 100 A")
        # The knee is judged with the relative resistance (the common part
        # shifts all cells alike).
        kc = knee_crossings(s, rr, a.knee)
        res["knee"] = kc
        print(f"\n2. Charges past the knee ({a.knee} mV, IR-compensated): {len(kc)}")
        for e in kc:
            lead = e["lead_ah"]
            order = sorted((x, c + 1) for c, x in enumerate(lead) if x is not None)
            never = [c + 1 for c, x in enumerate(lead) if x is None]
            print(f"   {datetime.fromtimestamp(e['start'], timezone.utc):%m-%d %H:%M} peak {e['peak_mv']} mV, "
                  f"I {e['i_at_first']} A at the first crossing: "
                  + ", ".join(f"c{c}+{x:.2f}" for x, c in order) + " Ah"
                  + (f" ... never: {never}" if never else ""))

        b = balancing(s)
        res["balancing_s"] = b
        print("\n3. Balancing, hours per cell per day:")
        for d, v in sorted(b.items()):
            print(f"   {d}: " + " ".join(f"{c + 1}:{x / 3600:.1f}" for c, x in enumerate(v) if x))

        rs = rest_spread(s, a.rest_min)
        res["rest"] = rs
        print(f"\n4. Rest (>= {a.rest_min} min below 1 A), deviation from the mean (mV):")
        for e in rs:
            hi = max(range(n), key=lambda c: e["dev_mv"][c])
            lo = min(range(n), key=lambda c: e["dev_mv"][c])
            print(f"   {datetime.fromtimestamp(e['t'], timezone.utc):%m-%d %H:%M} after {e['rest_min']} min, "
                  f"mean {e['mean_mv']} mV: high c{hi + 1} {e['dev_mv'][hi]:+.1f}, low c{lo + 1} {e['dev_mv'][lo]:+.1f}, "
                  f"stdev {statistics.pstdev(e['dev_mv']):.1f}")
    if a.ha:
        hs = ha_top_spread(a.ha, a.knee / 1000)
        res["ha_top_spread"] = hs
        print(f"\n5. Days with a cell at or above {a.knee} mV (GX export): {len(hs)}")
        for d, (v, sp) in sorted(hs.items()):
            print(f"   {d}: top cell {v:.2f} V, spread {sp} mV")
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
