"""The PC tools against an RS485 bank on their bus (can_scenario --pc with
--rs485 on UART4): what the bank does to them, from the bus log and the
tools' reports.

    from pc_report import analyse; analyse(bus_log, rep["pc"])

- per tool: requests, failures and late answers (over `late_ms`), each
  failure with the gap since that tool's previous request (a first request
  after a silence is the one a bank that learns periodic pollers cannot
  foresee);
- bank bursts colliding with PC frames: garbled bursts with a PC tool and
  a pack sending bank frames among their senders; collisions between PC
  frames and a pack's other bytes (its Modbus answers, its bootloader's)
  apart;
- line share: busy time of bank bursts and of PC traffic (tools and the
  packs' Modbus answers), in % of the run;
- an update (the updater's phases): bank bursts on the line from its
  bank-quiet broadcast (or 0x1519) to WFG, and the updated pack (the one
  reset by 0x1519) back with a bank burst after WFG.

A pack's bytes are a bank burst when they start with 0x00 (bank::link::
rs485 at ea1a98a: a 0x00 and COBS frames) or with a byte 248-255 (the
reserved first byte announced for later builds); a Modbus answer starts
with the pack's address (1-16).
"""

import json
from collections import defaultdict


def _load(path):
    bursts, events = [], []
    with open(path) as f:
        for line in f:
            e = json.loads(line)
            if e.get("bus") == "rs485":
                bursts.append(e)
            elif "ev" in e:
                events.append(e)
    return bursts, events


def _is_bank(d):
    return bool(d) and (d[0] == 0 or d[0] >= 248)


def _own(e):
    """{sender: its bytes} of a burst."""
    if e.get("datas"):
        return {n: bytes.fromhex(h) for n, h in e["datas"].items()}
    return {e["tx"][0]: bytes.fromhex(e["data"])} if e.get("tx") else {}


def analyse(path, pc, late_ms=200.0):
    bursts, events = _load(path)
    tools = set(pc)
    end = max((e["end"] for e in bursts), default=1)
    busy = {"bank": 0, "pc": 0}
    coll = {"bank_vs_pc": [], "pc_vs_modbus": 0, "bank_vs_bank": 0}
    bank_bursts = []                                    # (t, sender)
    for e in bursts:
        own = _own(e)
        bank = {n for n, d in own.items() if n not in tools and _is_bank(d)}
        pcs = {n for n in own if n in tools}
        modbus = {n for n, d in own.items() if n not in tools and not _is_bank(d)}
        span = e["end"] - e["t"]
        if bank and not (pcs or modbus):
            busy["bank"] += span
        elif (pcs or modbus) and not bank:
            busy["pc"] += span
        else:                                           # both: split by bytes
            nb = sum(len(own[n]) for n in bank)
            nall = max(1, sum(len(d) for d in own.values()))
            busy["bank"] += span * nb // nall
            busy["pc"] += span - span * nb // nall
        for n in bank:
            bank_bursts.append((e["t"], n))
        if e.get("garbled"):
            if bank and pcs:
                coll["bank_vs_pc"].append({"ms": round(e["t"] / 1e6, 1), "pc": sorted(pcs),
                                           "bank": sorted(bank)})
            elif pcs and modbus:
                coll["pc_vs_modbus"] += 1
            elif len(bank) > 1:
                coll["bank_vs_bank"] += 1

    per_tool = {}
    for name, r in sorted(pc.items()):
        if "requests" not in r:
            continue
        rows = r.get("all") or []                       # [t_ms, req, status, lat_ms]
        d = {"requests": r["requests"], "success": r["success"], "by_status": r["by_status"],
             "lat_ms": r["lat_ms"], "late": 0, "failures": []}
        prev = None
        for t, req, status, lat in rows:
            if status == "ok" and lat is not None and lat > late_ms:
                d["late"] += 1
            if status not in ("ok", "exception") and len(d["failures"]) < 20:
                d["failures"].append({"ms": t, "req": req, "status": status,
                                      "gap_ms": round(t - prev, 1) if prev is not None else None})
            prev = t
        per_tool[name] = d

    upd = None
    for name, r in pc.items():
        ph = r.get("phases")
        if not ph:
            continue
        t0 = next((t for t, w in ph if w.startswith("bank quiet") or w.startswith("0x1519 sent")), None)
        wfg = next((t for t, w in ph if w.startswith("WFG")), None)
        if t0 is None:
            continue
        t0n = int(t0 * 1e9)
        resets = [e for e in events if e["ev"] == "reset" and e["t"] >= t0n]
        target = resets[0]["node"] if resets else None
        u = {"tool": name, "from_ms": round(t0 * 1e3, 1), "wfg_ms": round(wfg * 1e3, 1) if wfg else None,
             "target": target, "result": r.get("result")}
        until = wfg if wfg is not None else ph[-1][0]   # WFG, else the last step it got to
        wn = int(until * 1e9)
        during = [(t, n) for t, n in bank_bursts if t0n <= t < wn]
        u["bank_bursts_during"] = len(during)
        u["bank_senders_during"] = sorted({n for _, n in during})
        if wfg is not None:
            back = [t for t, n in bank_bursts if n == target and t >= wn]
            u["target_back_ms"] = round((back[0] - wn) / 1e6, 1) if back else None
        upd = u
    return {"tools": per_tool,
            "collisions": {"bank_vs_pc": len(coll["bank_vs_pc"]), "bank_vs_pc_first": coll["bank_vs_pc"][:10],
                           "pc_vs_modbus": coll["pc_vs_modbus"], "bank_vs_bank": coll["bank_vs_bank"]},
            "line_pct": {k: round(100 * v / end, 2) for k, v in busy.items()},
            "update": upd}


def print_report(r):
    print(f"== PC tools on the bank's bus: line bank {r['line_pct']['bank']}%, PC {r['line_pct']['pc']}%; "
          f"collisions bank/PC {r['collisions']['bank_vs_pc']}, PC/a pack's answers "
          f"{r['collisions']['pc_vs_modbus']}, bank/bank {r['collisions']['bank_vs_bank']}")
    for c in r["collisions"]["bank_vs_pc_first"][:5]:
        print(f"     {c['ms']:10.1f} ms {c['pc']} x {c['bank']}")
    for name, d in r["tools"].items():
        print(f"   {name}: {d['requests']} requests, success {d['success']}, {d['by_status']}, "
              f"{d['late']} late, latency {d['lat_ms']}")
        for f in d["failures"][:6]:
            print(f"     {f['ms']:10.1f} ms {f['req']}: {f['status']} (previous request {f['gap_ms']} ms before)")
    u = r.get("update")
    if u:
        print(f"   update by {u['tool']} of {u['target']}: from {u['from_ms']} ms, WFG {u['wfg_ms']} ms, "
              f"{u['result']}; bank bursts meanwhile {u.get('bank_bursts_during')} "
              f"{u.get('bank_senders_during')}; {u['target']} back {u.get('target_back_ms')} ms after WFG")
