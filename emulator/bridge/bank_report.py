#!/usr/bin/env python3
"""The bank protocol's view of a CAN hub bus log (src/bank,
DESIGN.md): who claimed which address, who was master when, how long the
bank had none or two, the gap in inverter frames, settings convergence,
bus load. Everything comes from the frames on the bus, so it measures what
the firmware did, not what it logged.

    bank_report.py OUT/bus.jsonl [--kill A@20000 ...] [--write-at MS]

The private frames (29-bit, ID bit 28 set):
    bits 27..24 type (0 claim, 1 heartbeat, 2 write, 3 ack, 4 block request,
    5 status page, 6 block), 23..16 aux, 15..8 NAME bits 0..7, 7..0 source.
Heartbeat byte 0: bits 0-1 role (1 follower, 2 master, 3 settled master),
bit 2 INV, bit 3 eligible, bit 6 UNSYNCED, bit 7 CONFIG_FLAG; byte 1 the
master it follows. Status page 4 (CONFIG): epoch u32, CRC u32.

An RS485 bank (bank::link::rs485; the hub's RS485 bus,
rs485_bus.py): the private frames travel in bursts on the RS485 line, the
inverter's stay on each pack's own CAN2. A frame on the wire is COBS(ID
u32 LE, 8 data bytes, Modbus CRC-16 LE over those 12) and a 0x00; a burst
is a 0x00 and 1-6 frames of one sender. Every block of a burst's bytes
(as the receivers got them) that decodes with a good CRC and a private ID
counts as that frame, sent by the burst's sender (in a garbled burst, by
the sender whose own bytes held it), so the same metrics follow. Then
the inverter frames count only when they reached the inverter ("inv" or
"gx" among the receivers: only the inverter pack's CAN segment), the
segments for two masters are the RS485 bus's (rs485_partition, rs485_cut),
the bus load is the RS485 line's, and the report adds the line's bursts,
the garbled ones (collisions: two senders; jams: noise, a stuck
transceiver) and the frames lost in them.
"""

import argparse
import json
import struct
from collections import defaultdict

PRIVATE = 1 << 28
HB_TIMEOUT_NS = 1_000_000_000       # a pack silent this long is offline (CAN's PACK_TIMEOUT)
INVERTER_IDS = range(0x350, 0x380)
# The frames the simulator's GX counts as keepalives (examples/bank_sim.rs gx_rx):
# its "failover gap at the GX" is the longest gap between two of them.
GX_KEEPALIVES = (0x351, 0x355, 0x356, 0x357, 0x359, 0x35A)
KIND = {0: "claim", 1: "heartbeat", 2: "write", 3: "ack", 4: "block_req", 5: "status", 6: "block"}


def load(path):
    """CAN frame attempts, events, RS485 bursts."""
    frames, events, bursts = [], [], []
    with open(path) as f:
        for line in f:
            e = json.loads(line)
            if e.get("bus") == "rs485":
                bursts.append(e)
            else:
                (frames if "res" in e else events).append(e)
    return frames, events, bursts


def segments_at(events, rs485=False):
    """[(t, groups or None, cut boards)] from the CAN partition/heal events,
    or the RS485 bus's (rs485_partition/heal/cut/reconnect)."""
    out = [(0, None, frozenset())]
    pre = "rs485_" if rs485 else ""
    for e in events:
        _, g, cut = out[-1]
        if e["ev"] == pre + "partition":
            out.append((e["t"], [set(x) for x in e["groups"]], cut))
        elif e["ev"] == pre + "heal":
            out.append((e["t"], None, cut))
        elif rs485 and e["ev"] in ("rs485_cut", "rs485_reconnect"):
            out.append((e["t"], g, cut | {e["node"]} if e["ev"] == "rs485_cut" else cut - {e["node"]}))
    return out


def seg_of(segs, t, node):
    groups, cut = None, frozenset()
    for tt, g, c in segs:
        if tt <= t:
            groups, cut = g, c
    if node in cut:
        return "cut:" + node
    if not groups:
        return 0
    for i, g in enumerate(groups):
        if node in g:
            return i
    return len(groups)


# ------------------------------------------------------------ RS485 ----

def crc16_modbus(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def cobs_frame(chunk):
    """One COBS block (no delimiters) -> (id, data) of a private frame with
    a good CRC, or None (bank::link::rs485::decode)."""
    if len(chunk) != 15:
        return None
    raw, i = bytearray(), 0
    while i < len(chunk):
        code = chunk[i]
        if code == 0 or i + code > len(chunk):
            return None
        raw += chunk[i + 1:i + code]
        i += code
        if i < len(chunk):
            raw.append(0)
    if len(raw) != 14 or crc16_modbus(raw[:12]) != raw[12] | raw[13] << 8:
        return None
    fid = int.from_bytes(raw[:4], "little")
    if fid > 0x1FFFFFFF or not fid & PRIVATE or (fid >> 24 & 0xF) > 6:
        return None
    return fid, bytes(raw[4:12])


MARK = 0xFA     # bank-rs485 520d06c+: every frame is MARK, COBS (15 bytes), 0x00


def burst_blocks(data):
    """The frames in a burst's bytes: [(first byte, end byte, id, data)],
    and how many blocks did not decode. A frame is MARK 0xFA, 15 COBS bytes
    and a 0x00 (bank-rs485 520d06c and later: no leading 0x00), or, in the
    earlier format, 15 COBS bytes and a 0x00 after a leading 0x00."""
    out, bad, i = [], 0, 0
    while i < len(data):
        j = data.find(b"\0", i)
        j = len(data) if j < 0 else j
        if j > i:
            block = data[i:j]
            if len(block) == 16 and block[0] == MARK:
                block = block[1:]
            f = cobs_frame(block)
            if f is None:
                bad += 1
            else:
                out.append((i, j + 1, *f))
        i = j + 1
    return out, bad


def rs485_frames(bursts):
    """Each frame that made it through the RS485 line, as the CAN log's
    entries (res "ok", ext), with its sender and its time on the wire;
    and the line's numbers."""
    frames = []
    st = {"bursts": len(bursts), "garbled": 0, "collisions": 0, "jammed": 0, "frames": 0,
          "frames_lost": 0, "bad_blocks": 0, "first_collision_ms": None, "per_node": defaultdict(
              lambda: {"bursts": 0, "frames": 0, "garbled": 0, "collisions": 0, "frames_lost": 0})}
    for e in bursts:
        data = bytes.fromhex(e["data"])
        per_byte = (e["end"] - e["t"]) / max(1, len(data))
        blocks, bad = burst_blocks(data)
        st["bad_blocks"] += bad
        heard = {(fid, d) for _, _, fid, d in blocks}
        own = {n: bytes.fromhex(h) for n, h in e.get("datas", {}).items()} or \
            ({e["tx"][0]: data} if e["tx"] else {})
        if e["garbled"]:
            st["garbled"] += 1
            if len(e["tx"]) > 1:
                st["collisions"] += 1
                if st["first_collision_ms"] is None:
                    st["first_collision_ms"] = round(e["t"] / 1e6, 1)
            if e.get("jam"):
                st["jammed"] += 1
        for n, raw in own.items():
            pn = st["per_node"][n]
            pn["bursts"] += 1
            pn["garbled"] += e["garbled"]
            pn["collisions"] += e["garbled"] and len(e["tx"]) > 1
            for a, b, fid, d in burst_blocks(raw)[0]:
                if (fid, d) not in heard:
                    pn["frames_lost"] += 1
                    st["frames_lost"] += 1
                    continue
                pn["frames"] += 1
                st["frames"] += 1
                frames.append({"t": e["t"] + round(a * per_byte), "end": e["t"] + round(b * per_byte),
                               "ext": True, "rtr": False, "dlc": 8, "id": fid, "data": d.hex(),
                               "tx": [n], "res": "ok", "rs485": True, "seg": e["seg"]})
    st["per_node"] = {k: v for k, v in sorted(st["per_node"].items())}
    return frames, st


def analyse(path, kills=(), write_at=(), quiet_after=None):
    frames, events, bursts = load(path)
    rs485 = bool(bursts) or any(e.get("uart_bus") for e in events if e["ev"] == "join")
    rs_frames, rs_stats = rs485_frames(bursts)
    can_frames = frames
    if rs485:
        # The private frames come from the RS485 line; CAN2 carries the
        # inverter's, which count when they reached it.
        inverters = {"inv", "gx"}
        frames = [e for e in frames if not e["ext"] or not e["id"] & PRIVATE] + rs_frames
        frames.sort(key=lambda e: e["t"])
    ok = [e for e in frames if e["res"] == "ok"]
    t_end = max([e["end"] for e in frames] + [e["end"] for e in bursts], default=0)
    segs = segments_at(events, rs485)
    gone = defaultdict(list)            # node -> times it left (kill/reset/leave)
    for e in events:
        if e["ev"] in ("kill", "leave", "reset") and "node" in e:
            gone[e["node"]].append(e["t"])

    addr = {}                           # node -> address now
    addr_changes = defaultdict(list)    # node -> [(t, addr)]
    first_claim = {}
    hb = defaultdict(list)              # node -> [(t, role, flags, master)]
    cfg = defaultdict(list)             # node -> [(t, epoch, crc)]
    inv_tx = []                         # (t_end, node, id)
    blocks = []                         # (t_end, node)
    block0 = []                         # (t_end, node, data): frame 0 of a block
    kinds = defaultdict(int)
    for e in ok:
        if not e["ext"]:
            if e["id"] in INVERTER_IDS and (not rs485 or inverters & set(e.get("rx", []))):
                for n in e["tx"]:
                    if n not in ("inv", "gx", "inj"):
                        inv_tx.append((e["end"], n, e["id"]))
            continue
        if not e["id"] & PRIVATE:
            continue
        kind = e["id"] >> 24 & 0xF
        aux, src = e["id"] >> 16 & 0xFF, e["id"] & 0xFF
        d = bytes.fromhex(e["data"])
        kinds[KIND.get(kind, kind)] += 1
        for n in e["tx"]:
            if kind == 0:
                first_claim.setdefault(n, e["t"])
            if src != 0xFE and addr.get(n) != src:
                addr[n] = src
                addr_changes[n].append((e["t"], src))
            if kind == 1:
                hb[n].append((e["end"], d[0] & 3, d[0], d[1]))
            elif kind == 5 and aux & 7 == 4:
                cfg[n].append((e["end"],) + struct.unpack("<II", d[:8]))
            elif kind == 6:
                blocks.append((e["end"], n))
                if aux & 7 == 0:
                    block0.append((e["end"], n, e["data"]))

    nodes = sorted(set(addr) | set(hb))
    # PACK_TIMEOUT is 5 heartbeat periods: 1 s on CAN, up to 2.1 s on RS485
    # (bank::link::rs485::Params: the period grows with the slots at low
    # baud). The period: the median between a pack's heartbeats.
    gaps = sorted(b[0] - a[0] for n in hb for a, b in zip(hb[n], hb[n][1:]))
    hb_timeout = max(HB_TIMEOUT_NS, 5 * gaps[len(gaps) // 2]) if gaps else HB_TIMEOUT_NS

    def master_intervals(n):
        """[(start, end)] while node n's heartbeats say master."""
        iv, start, last = [], None, None
        leaves = sorted(gone.get(n, []))
        for t, role, _, _ in hb[n]:
            # A gap of more than the timeout, or a kill/reset in between,
            # ends an interval at the last heartbeat (or the leave).
            if start is not None:
                cut = next((x for x in leaves if last < x <= t), None)
                if cut is not None or t - last > hb_timeout:
                    iv.append((start, cut if cut is not None else last))
                    start = None
            if role >= 2 and start is None:
                start = t
            elif role < 2 and start is not None:
                iv.append((start, t))
                start = None
            last = t
        if start is not None:
            cut = next((x for x in leaves if x > last), None)
            iv.append((start, cut if cut is not None else min(t_end, last + hb_timeout)))
        return iv

    masters = {n: master_intervals(n) for n in nodes}

    # Sweep: count masters per segment over time.
    marks = []
    for n, iv in masters.items():
        for a, b in iv:
            marks.append((a, 1, n))
            marks.append((b, -1, n))
    # A heal (or a split) changes who shares a segment: evaluate there too.
    marks += [(s[0], 0, None) for s in segs[1:]]
    marks.sort(key=lambda m: (m[0], m[1]))
    live = set()
    two = []                            # (start, end, nodes) with 2+ masters in one segment
    none = []                           # (start, end) with no master anywhere
    cur_two, cur_none = None, (0, None)
    last_t = 0
    for t, d, n in marks:
        if t > last_t:
            by_seg = defaultdict(set)
            for m in live:
                by_seg[seg_of(segs, last_t, m)].add(m)
            if any(len(v) > 1 for v in by_seg.values()):
                if cur_two is None:
                    cur_two = (last_t, sorted(live))
            elif cur_two is not None:
                two.append((cur_two[0], last_t, cur_two[1]))
                cur_two = None
            if not live:
                if cur_none is None:
                    cur_none = (last_t, None)
            elif cur_none is not None:
                none.append((cur_none[0], last_t))
                cur_none = None
        if n is not None:
            (live.add if d > 0 else live.discard)(n)
        last_t = t
    if cur_two is not None:
        two.append((cur_two[0], last_t, cur_two[1]))

    def ms(x):
        return None if x is None else round(x / 1e6, 1)

    # What the bus saw of each two-master window: from the later master's
    # first master heartbeat to the last inverter frame of the other one
    # (a heartbeat-based window runs to the yielding master's next
    # heartbeat, up to a period after it actually yielded).
    def inverter_overlap(a, b, ns):
        starts = {n: min((x for x, y in masters[n] if x <= b and y >= a), default=None) for n in ns}
        if len(ns) < 2 or None in starts.values():
            return None
        # From the later master's start, or the window's (a heal).
        later = max(ns, key=lambda n: starts[n])
        t0 = max(starts[later], a)
        # The master that yields: the one whose interval ends first.
        ends = {n: max((y for x, y in masters[n] if x <= b and y >= a), default=b) for n in ns}
        loser = min(ns, key=lambda n: ends[n])
        last = max((t for t, n, i in inv_tx if n == loser and t0 <= t <= b), default=None)
        return 0.0 if last is None else ms(last - t0)

    # The first master of the run (cold start), and per kill: the
    # takeover and the gap in inverter frames.
    first_master = min(((iv[0][0], n) for n, iv in masters.items() if iv), default=(None, None))
    kill_rep = []
    for name, at_ms in kills:
        at = int(at_ms * 1e6)
        was = any(a <= at <= b + 1 for a, b in masters.get(name, []))
        new = min(((a, n) for n, iv in masters.items() if n != name for a, b in iv if a >= at - 1),
                  default=(None, None))
        # A follower killed: no takeover; did the master stay (5 s on)?
        holder = next((n for n, iv in masters.items() if n != name for a, b in iv if a <= at <= b), None)
        kept = holder is not None and any(a <= at and b >= min(t_end, at + 5_000_000_000)
                                          for a, b in masters[holder])
        if not was:
            new = (None, None)
        inv_after = [t for t, n, i in inv_tx if t >= at and n != name]
        before = [t for t, n, i in inv_tx if t < at]
        gap = (inv_after[0] - before[-1]) if inv_after and before else None
        def id_gap(ids):
            # After the kill only frames of the others count: a frame of the
            # killed node already on the bus still completes.
            after = [t for t, n, i in inv_tx if i in ids and t >= at and n != name]
            before = [t for t, n, i in inv_tx if i in ids and t < at]
            return ms(after[0] - before[-1]) if after and before else None
        kill_rep.append({
            "kill": f"{name}@{at_ms:g}", "was_master": was, "new_master": new[1],
            "master_at_kill": holder if not was else name, "master_kept": kept if not was else None,
            "takeover_ms": ms(new[0] - at) if new[0] is not None else None,
            "inverter_gap_ms": ms(gap),
            "gx_gap_ms": id_gap(GX_KEEPALIVES),
            "gap_0x351_ms": id_gap((0x351,)),
        })

    # Inverter frames sent by a node that was not master then (the
    # heartbeat role at that moment).
    def role_at(n, t):
        r = None
        for tt, role, _, _ in hb[n]:
            if tt > t:
                break
            r = role
        return r
    stray = [(t, n, i) for t, n, i in inv_tx if (role_at(n, t) or 0) < 2]

    # Settings, per write: the master's first BLOCK broadcast after it (frame
    # 0 names the new block: epoch, CRC), the end of that broadcast (every
    # follower that received it holds the block then), and each pack's
    # first CONFIG page with that block (pages come every 2 s per pack).
    conv = []
    for w_ms in write_at or ():
        w = int(w_ms * 1e6)
        f0 = next(((t, n, d) for t, n, d in block0 if t >= w), None)
        if f0 is None:
            conv.append({"write_ms": w_ms, "broadcast": None})
            continue
        t0, master, d = f0
        target = struct.unpack("<II", bytes.fromhex(d)[:8])
        burst = [t for t, n in blocks if n == master and t0 <= t <= t0 + 50_000_000]
        alive = [n for n in nodes if not any(w < x <= t0 for x in gone.get(n, []))]
        seen = {n: next((t for t, ep, crc in cfg[n] if t >= t0 and (ep, crc) == target), None) for n in alive}
        conv.append({
            "write_ms": w_ms, "master": master,
            "block": {"epoch": target[0], "crc": f"{target[1]:08x}"},
            "first_block_frame_ms": ms(t0 - w),
            "broadcast_end_ms": ms(max(burst) - w),
            "all_config_pages_ms": ms(max(seen.values()) - w) if all(seen.values()) else None,
            "per_node_config_page_ms": {n: ms(t - w) if t else None for n, t in seen.items()},
        })
    # Bus load: every attempt's time on the wire (RS485: every burst's, per
    # segment, the busiest segment).
    seg_busy, seg_sec = defaultdict(int), defaultdict(int)
    for e in (bursts if rs485 else frames):
        k = (e.get("seg", 0), e.get("cut")) if rs485 else 0
        seg_busy[k] += e["end"] - e["t"]
        t = e["t"]
        while t < e["end"]:             # a long burst (a jam) over several seconds
            nxt = min(e["end"], (t // 1_000_000_000 + 1) * 1_000_000_000)
            seg_sec[(k, t // 1_000_000_000)] += nxt - t
            t = nxt
    busy = max(seg_busy.values(), default=0)
    sec = defaultdict(int)
    for (_, second), v in seg_sec.items():
        sec[second] = max(sec[second], v)
    # The busiest whole second after the start-up (5 s: boards power on
    # with phases, and a board alone on the bus retries unacknowledged).
    secs = [v for k, v in sec.items() if k >= 5 and k * 1e9 + 1e9 <= t_end]

    final_hb = {n: hb[n][-1] for n in nodes if hb[n]}
    rep = {
        "nodes": {n: {"address": addr.get(n), "address_changes": len(addr_changes[n]),
                      "addresses": [a for _, a in addr_changes[n]],
                      "first_claim_ms": ms(first_claim.get(n)),
                      "address_settled_ms": ms(addr_changes[n][-1][0]) if addr_changes[n] else None,
                      "master_ms": round(sum(b - a for a, b in masters[n]) / 1e6, 1),
                      "times_master": len(masters[n]),
                      "role_end": final_hb[n][1] if n in final_hb else None,
                      "config_flag_end": bool(final_hb[n][2] & 0x80) if n in final_hb else None,
                      "unsynced_end": bool(final_hb[n][2] & 0x40) if n in final_hb else None,
                      "config_end": (lambda c: {"epoch": c[1], "crc": f"{c[2]:08x}"})(cfg[n][-1])
                      if cfg[n] else None}
                  for n in nodes},
        "addresses_unique_end": len({addr[n] for n in nodes if n in addr}) == len([n for n in nodes if n in addr]),
        "first_master": {"node": first_master[1], "at_ms": ms(first_master[0])},
        "two_master_windows": [{"from_ms": ms(a), "ms": ms(b - a), "nodes": ns,
                                "inverter_overlap_ms": inverter_overlap(a, b, ns)} for a, b, ns in two],
        "two_master_longest_ms": ms(max((b - a for a, b, _ in two), default=0)),
        "two_master_inverter_overlap_longest_ms": max((inverter_overlap(a, b, ns) or 0 for a, b, ns in two),
                                                      default=0),
        "no_master_windows": [{"from_ms": ms(a), "ms": ms(b - a)} for a, b in none if b - a > 0],
        "kills": kill_rep,
        "stray_inverter_frames": len(stray),
        "stray_first": [{"t_ms": ms(t), "node": n, "id": f"{i:03X}"} for t, n, i in stray[:5]],
        "settings": conv,
        "bus_load_pct": round(100 * busy / t_end, 2) if t_end else None,
        "bus_load_peak_pct": round(100 * max(secs) / 1e9, 2) if secs else None,
        "private_frames": dict(kinds),
        "heartbeat_timeout_ms": ms(hb_timeout),
    }
    if rs485:
        rep["rs485"] = rs_stats
        can_busy = sum(e["end"] - e["t"] for e in can_frames)
        rep["can_load_pct"] = round(100 * can_busy / t_end, 2) if t_end else None
    return rep


def print_report(rep):
    print("\n== bank ==")
    for n, d in rep["nodes"].items():
        print(f"  {n:4s} addr {d['address']!s:>4} (changes {d['address_changes']}, {d['addresses']}), "
              f"claim {d['first_claim_ms']} ms, settled {d['address_settled_ms']} ms; master {d['times_master']}x "
              f"{d['master_ms']} ms; end role {d['role_end']} flag {d['config_flag_end']} unsynced "
              f"{d['unsynced_end']} block {d['config_end']}")
    fm = rep["first_master"]
    print(f"  addresses unique at the end: {rep['addresses_unique_end']}; first master {fm['node']} "
          f"at {fm['at_ms']} ms")
    print(f"  two-master windows: {len(rep['two_master_windows'])}, longest {rep['two_master_longest_ms']} ms "
          f"by heartbeats, {rep['two_master_inverter_overlap_longest_ms']} ms of inverter frames from both")
    for w in rep["two_master_windows"][:5]:
        print(f"    {w}")
    nm = [w for w in rep["no_master_windows"] if w["from_ms"] > (fm["at_ms"] or 0)]
    print(f"  no-master windows after the first master: {len(nm)}" +
          (f", longest {max(w['ms'] for w in nm)} ms" if nm else ""))
    for k in rep["kills"]:
        who = (f"new master {k['new_master']} after {k['takeover_ms']} ms" if k["was_master"] else
               f"master {k.get('master_at_kill')} kept {k.get('master_kept')}")
        print(f"  kill {k['kill']}: was master {k['was_master']}, {who}; gap: inverter frames "
              f"{k['inverter_gap_ms']} ms, GX keepalives {k['gx_gap_ms']} ms, 0x351 {k['gap_0x351_ms']} ms")
    print(f"  inverter frames from a non-master: {rep['stray_inverter_frames']} {rep['stray_first']}")
    for c in rep["settings"] or ():
        print(f"  write @{c['write_ms']:g} ms: {c}")
    print(f"  bus load {rep['bus_load_pct']} % (busiest second {rep['bus_load_peak_pct']} %); "
          f"private frames {rep['private_frames']}")
    r = rep.get("rs485")
    if r:
        print(f"  RS485: {r['bursts']} bursts, {r['garbled']} garbled ({r['collisions']} collisions, "
              f"{r['jammed']} jammed, first collision {r['first_collision_ms']} ms), frames {r['frames']} "
              f"through, {r['frames_lost']} lost, {r['bad_blocks']} blocks undecodable; CAN load "
              f"{rep['can_load_pct']} %")
        for n, d in r["per_node"].items():
            print(f"    {n:4s} bursts {d['bursts']:5d} frames {d['frames']:5d} lost {d['frames_lost']:4d} "
                  f"garbled {d['garbled']:4d} collisions {d['collisions']:4d}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("log")
    ap.add_argument("--kill", action="append", default=[], metavar="NAME@MS")
    ap.add_argument("--write-at", action="append", type=float, default=[], metavar="MS")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    kills = [(s.partition("@")[0], float(s.partition("@")[2])) for s in a.kill]
    rep = analyse(a.log, kills, a.write_at)
    print_report(rep)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=1)


if __name__ == "__main__":
    main()
