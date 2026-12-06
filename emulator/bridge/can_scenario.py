#!/usr/bin/env python3
"""Scenario runner for the lock-step CAN hub (can_hub.py): N emulated BMS
boards through the real Seplos bootloader on one bus, with timed kills,
restarts, partitions and injected frames; writes the bus log and measures it.

    can_scenario.py --nodes 2 --duration-ms 60000 --out runs/two
    can_scenario.py --nodes 3 --kill A@20000 --restart A@25000 --reset B@28000 \\
        --partition "30000 A B,C" --heal 40000 --out runs/three
    can_scenario.py --nodes 1 --virtual gxsim \\
        --every "5000:30000:1000 gxsim:305#0000000000000000" \\
        --peek "A@4900:0x20000000:16" --peek "A@31000:0x20000000:16"
    can_scenario.py --nodes 1 --mode realtime --gx 127.0.0.1:2900 ...

Each node: <emulator>/seplos_emu.py FW --seplos-bootloader BL -p PROTO with
its own EEPROM and BLE state (OUT/<name>.bin, .ble.json), its own UID
(--uid, "OSPK" + index), and by default its own battery (cell voltage
3320 mV + 5 mV per node, its share of a 10 A-per-pack charge: 10.4, 9.6,
10.8, 9.2 ... A), so the frames of two boards differ as they would. --node-args NAME="..." adds emulator options.

Clocks: every board gets a crystal error (+-50 ppm) and a power-on phase
([0, --phase-max-ms)), drawn from --seed and its name (can_hub_client
BoardClock, --can-seed). Boards with identical clocks boot in perfect
phase, as no two real boards do; --seed 0 gives exactly that (0 ppm, no
phase). A pack bank on one breaker powers up within milliseconds
(--phase-max-ms 5); packs switched on by hand, seconds apart.

Bank mode (src/bank, the pack-to-pack protocol): --bank seeds
every node's EEPROM with the OpenSeplos settings record with bank mode on
(EEPROM 88, `storage::settings`), so the firmware starts in bank mode;
--bank-record NAME=SYSID:EPOCH[:ADDR][:FIELD=VALUE,...] also seeds that
node's bank record (`storage::bank_store`: a saved address and system
block, e.g. a pack that comes from another bank). --inverter
START:STOP adds a virtual inverter ("inv") sending 0x305 and 0x307 once a
second; --hear "MS NAME[,NAME]" lets only those hear it from MS on (the
others are muted for "inv"; "all" unmutes). --modbus-write "MS NAME REG VALUE" and
--modbus-read "MS NAME REG COUNT" talk Modbus to a node's PC port (UART4,
FC10 / FC04 at the pack address 0); the answers are in the report. With
--bank the report adds the bank's view of the bus log (bank_report.py).

An RS485 bank: --rs485 BAUD (19200, 38400, 57600, 115200) seeds the
settings record's bank byte with the RS485 link on --rs485-port (usart2,
RS485 #2, default; uart4, RS485 #1) at that baud and --slots N (0 = 16,
the default), starts every board with --uart-bus on the hub's RS485 bus
(rs485_bus.py; --rs485-echo off: transceivers that do not hear
themselves), and wires CAN as an RS485 bank is wired: every pack's CAN2
on its own segment, the inverter (the virtual "inv", or the GX) on one
pack's: --inverter-on NAME[@MS] (repeat it to move the cable during the
run; without it, the first pack's). Modbus stays on UART4 (pack address
0) with the bank on USART2; with the bank on UART4 it goes to USART2, the
LCD's Modbus slave 0xE0. The hub's quantum defaults to at most one byte
time (RS485_QUANTUM_US): a board hears another's first byte up to a
quantum after it ended, and the link's listen-before-talk has two bytes
between one turn's last start and the next turn's window, so a longer
quantum lets a turn start over a burst it would have heard (a collision
the hardware would not have). --at "MS COMMAND" runs any hub command then
(rs485_partition A,B C,D | rs485_heal | rs485_noise MS [SEG] |
rs485_stuck NAME MS | rs485_cut NAME | rs485_reconnect NAME, ...).

The PC port on a shared RS485 bus: --pc-bus [BAUD] (default 19200) puts
every board's UART4 (RS485 #1, the Modbus slave at its address; bank mode
off) on the hub's RS485 bus in the wire model (every node at its own baud,
the line bit by bit: rs485_bus.py, uart_line.py), as packs chained on
their internal RJ45 ports are, with the PC on the top pack. --pc SPEC[@MS]
adds a PC tool there from MS on (pc_nodes.make): batlog[:addr=0], studio
[:addrs=0+1,period=S,scan=1,baud=..], updater[:app_baud=115200,addr=0,
image=FILE] (default image: the first firmware's .ehex beside its ELF);
each one's success rate, latencies and failures are in the report. With
--rs485 BAUD --rs485-port uart4 the tools share the bank's bus.
--rs485-model picks the bus model (default: wire with --pc-bus, else the
cluster model).

The pack chain: --chain wires PD3-PD6 between neighbours (pack_chain.py,
emulator gpio_chain.py: every board gets seplos_emu --chain), packs from
the top in node order or --chain-order B,A,C; --chain-break "MS A-B" /
--chain-plug "MS A-B" pull and plug a cable; a killed board is an
unpowered pack (--chain-unpowered clamp|float: its pin 4).

Measures (also in OUT/report.json):
  - per node: frames sent, unacknowledged attempts, collisions, the highest
    TEC, bus-off events;
  - per inverter frame id (0x350..0x37F): senders, frames, collisions, the
    longest gap between two good frames; "conflicting" when two nodes send
    the id with different data (two masters);
  - the longest gap between any two good inverter frames (what the GX
    sees), overall and after each kill;
  - same-id collisions: count, ids, first time.
"""

import argparse
import json
import os
import random
import shlex
import struct
import sys
import zlib
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import can_hub  # noqa: E402

# The repository: emulator/bridge/ is two levels below it.
EMU_DIR = os.environ.get("SEPLOS_EMU_DIR", os.path.dirname(HERE))
REPO = os.path.dirname(EMU_DIR)
UNICORN = os.environ.get("LIBUNICORN_PATH", os.path.join(EMU_DIR, "engine", "build", "lib"))
DEFAULT_FW = os.environ.get("SEPLOS_FW", os.path.join(REPO, "target", "thumbv7m-none-eabi", "release", "openseplos"))
# The image at 0x08000000: the real Seplos bootloader when you have it
# (firmware/seplos_bootloader.bin, from your own board; not in the repo),
# else the boot stand-in (emulator/bootstub/build.sh), else none (the
# application starts directly).
BOOTLOADER = next((p for p in (os.environ.get("SEPLOS_BOOTLOADER"),
                               os.path.join(REPO, "firmware", "seplos_bootloader.bin"),
                               os.path.join(EMU_DIR, "bootstub", "build", "bootstub.bin"))
                   if p and os.path.exists(p)), None)
INVERTER_IDS = range(0x350, 0x380)


# storage::settings, storage::bank_store, bank::sysconfig.
SETTINGS_AT = 88
BANK_SLOTS = (5 * 128 + 80, 6 * 128 + 80)
BLOCK_DEFAULTS = [2, 5, 15, 3650, 3375, 120, 300, 0, 0, 0, 0, 1, 0]   # layout 2: 13 fields


RS485_BAUDS = (19200, 38400, 57600, 115200)       # the bank byte's bits 3-4
# The hub's quantum per RS485 baud (us): at most one byte time (10 bits).
RS485_QUANTUM_US = {19200: 500, 38400: 250, 57600: 170, 115200: 80}


def bank_byte(rs485_baud=None, port="usart2", layout="shared"):
    """storage::settings, the bank byte: bit 0 on; bits 1-2 the link.
    layout "shared" (bank-rs485 ea1a98a and later): 1 = RS485 on UART4,
    shared with Modbus at the UART4 baud (byte 6 bits 6-7); "old" (031bc60):
    1 = RS485 on USART2, 2 = on UART4, bits 3-4 the RS485 baud."""
    if not rs485_baud:
        return 1
    if layout == "shared":
        return 0b011
    return 1 | (1 if port == "usart2" else 2) << 1 | RS485_BAUDS.index(rs485_baud) << 3


def settings_record(days=15, bank=True, bank_byte=1, slots=0, uart4=19200):
    """storage::settings (the layout decided 2026-12-01): byte 5 bit 0 bank
    mode, bits 1-2 the transport, 3-7 reserved; byte 6 bits 0-5 the slots
    (0x3F), bits 6-7 the UART4 baud (0 = 19200, 1 = 115200)."""
    b6 = ((slots & 0x3F) if bank else 0) | (1 if uart4 == 115200 else 0) << 6
    r = bytearray(b"ST" + bytes([1]) + struct.pack("<H", days)
                  + bytes([bank_byte if bank else 0, b6]))
    c = 0x5A
    for b in r:
        c ^= b
    return bytes(r) + bytes([c])


def bank_record(spec, seq=1):
    """SYSID:EPOCH[:ADDR][:FIELD=VALUE,...] -> the 46-byte bank record (version 2)."""
    parts = spec.split(":")
    sysid, epoch = int(parts[0], 0), int(parts[1], 0)
    addr = int(parts[2], 0) if len(parts) > 2 and parts[2] and "=" not in parts[2] else 0
    fields = list(BLOCK_DEFAULTS)
    for p in parts[2:]:
        for kv in filter(None, p.split(",")):
            if "=" in kv:
                k, v = kv.split("=")
                fields[int(k)] = int(v, 0)
    r = b"BK" + bytes([2, addr]) + struct.pack("<III", seq, sysid, epoch) + struct.pack(f"<{len(fields)}H", *fields)
    return r + struct.pack("<I", zlib.crc32(r))


def seed_eeprom(path, bank_spec=None, bank=1, slots=0, uart4=19200, bank_on=True):
    data = bytearray(0x10000)
    if os.path.exists(path):
        with open(path, "rb") as f:
            d = f.read(0x10000)
            data[:len(d)] = d
    rec = settings_record(bank=bank_on, bank_byte=bank, slots=slots, uart4=uart4)
    data[SETTINGS_AT:SETTINGS_AT + len(rec)] = rec
    if bank_spec:
        b = bank_record(bank_spec)
        data[BANK_SLOTS[0]:BANK_SLOTS[0] + len(b)] = b
    with open(path, "wb") as f:
        f.write(data)


def modbus_crc(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return struct.pack("<H", c)


def modbus_write(reg, value, slave=0):
    f = bytes([slave, 0x10]) + struct.pack(">HHBH", reg, 1, 2, value)
    return f + modbus_crc(f)


def modbus_read(reg, count, slave=0):
    f = bytes([slave, 0x04]) + struct.pack(">HH", reg, count)
    return f + modbus_crc(f)


def modbus_decode(b):
    if len(b) < 5:
        return {"raw": b.hex()}
    if b[1] & 0x80:
        return {"exception": b[2]}
    if b[1] == 0x04:
        n = b[2] // 2
        return {"words": list(struct.unpack(f">{n}H", b[3:3 + 2 * n]))}
    if b[1] == 0x10:
        return {"written": struct.unpack(">HH", b[2:6])}
    return {"raw": b.hex()}


def at_spec(s):
    name, _, ms = s.partition("@")
    return name, float(ms)


def node_cmd(a, i, name, out):
    fw = a.fw[i] if i < len(a.fw) else a.fw[-1]
    cmd = [f"{EMU_DIR}/.venv/bin/python", f"{EMU_DIR}/seplos_emu.py", os.path.abspath(fw),
           *(["--seplos-bootloader", a.bootloader] if a.bootloader else []), "-p", a.protocol,
           "--eeprom", f"{out}/{name}.bin", "--ble-state", f"{out}/{name}.ble.json",
           "--uid", (b"OSPK".hex() + f"{i + 1:016X}")]
    if not a.same_battery:
        share = 40 * (i // 2 + 1) * (1 if i % 2 == 0 else -1)      # 10 mA units
        cmd += ["--current", str(1000 + share), "--cell-voltage", str(3320 + 5 * i)]
    if a.seed:
        board_seed = random.Random(f"{a.seed}/{name}").getrandbits(31)
        cmd += ["--can-seed", str(board_seed), "--can-phase-max-ms", str(a.phase_max_ms)]
    if a.rs485:
        cmd += ["--uart-bus", a.rs485_port.upper()]
    elif a.pc_bus:
        cmd += ["--uart-bus", "UART4"]
    if a.chain:
        cmd += ["--chain"]
    cmd += shlex.split(a.extra.get(name, ""))
    return cmd


def analyse(log_path, kills):
    frames, events = [], []
    with open(log_path) as f:
        for line in f:
            e = json.loads(line)
            if e.get("bus") == "rs485" or e.get("ev") == "chain":
                continue            # bank_report reads the RS485 bursts; chain: chain_report
            (frames if "res" in e else events).append(e)
    per_node = defaultdict(lambda: {"ok": 0, "noack": 0, "collisions": 0, "tec_max": 0, "busoff": 0})
    per_id = defaultdict(lambda: {"senders": set(), "ok": 0, "collisions": 0, "data": defaultdict(set),
                                  "gap_ms_max": 0.0, "last": None})
    coll = []
    inv_times = []
    for e in frames:
        for n, tec in e.get("tec", {}).items():
            per_node[n]["tec_max"] = max(per_node[n]["tec_max"], tec)
        if e["ext"]:
            idk = f"{e['id']:08X}"
        else:
            idk = f"{e['id']:03X}"
        if e["res"] == "ok":
            for n in e["tx"]:
                per_node[n]["ok"] += 1
                per_id[idk]["senders"].add(n)
                per_id[idk]["data"][e["data"]].add(n)
            d = per_id[idk]
            d["ok"] += 1
            if d["last"] is not None:
                d["gap_ms_max"] = max(d["gap_ms_max"], (e["end"] - d["last"]) / 1e6)
            d["last"] = e["end"]
            if not e["ext"] and e["id"] in INVERTER_IDS and any(n != "gx" for n in e["tx"]):
                inv_times.append(e["end"])
        elif e["res"] == "noack":
            for n in e["tx"]:
                per_node[n]["noack"] += 1
        elif e["res"] == "collision":
            for n in e["tx"]:
                per_node[n]["collisions"] += 1
            per_id[idk]["collisions"] += 1
            coll.append(e)
    for e in events:
        if e["ev"] == "busoff":
            per_node[e["node"]]["busoff"] += 1

    # Near misses: two nodes requesting the same id close together. Within
    # one bit of an idle bus they start together (a collision if the data
    # differ); later, the second waits for the first frame.
    req = defaultdict(lambda: defaultdict(list))
    for e in frames:
        # Only the transmitters' requests are for this id (an arbitration
        # loser's request time is for its own frame).
        for n, t in e.get("req", {}).items():
            if n in e["tx"]:
                req[e["id"]][n].append(t)
    bit = 2000
    near = {"within_1_bit": 0, "within_10_bits": 0, "within_100_bits": 0, "closest_us": None,
            "closest": None}
    seen = set()
    for i, per in req.items():
        names = sorted(per)
        for x in range(len(names)):
            for y in range(x + 1, len(names)):
                tb = sorted(set(per[names[y]]))
                import bisect
                for t in sorted(set(per[names[x]])):
                    k = bisect.bisect_left(tb, t)
                    for u in tb[max(0, k - 1):k + 1]:
                        if (i, t, u) in seen:
                            continue
                        seen.add((i, t, u))
                        dt = abs(u - t)
                        near["within_1_bit"] += dt < bit
                        near["within_10_bits"] += dt < 10 * bit
                        near["within_100_bits"] += dt < 100 * bit
                        if near["closest_us"] is None or dt / 1e3 < near["closest_us"]:
                            near["closest_us"] = dt / 1e3
                            near["closest"] = {"id": f"{i:03X}", "t_s": t / 1e9, "nodes": [names[x], names[y]]}

    def max_gap(times, after=0):
        ts = [t for t in times if t >= after]
        return max((b - a for a, b in zip(ts, ts[1:])), default=0) / 1e6

    ids = {}
    for k, d in sorted(per_id.items()):
        senders = sorted(d["senders"])
        conflicting = len(senders) > 1 and len(d["data"]) > 1 and any(
            len(v) == 1 for v in d["data"].values())
        ids[k] = {"senders": senders, "ok": d["ok"], "collisions": d["collisions"],
                  "gap_ms_max": round(d["gap_ms_max"], 3), "conflicting": conflicting}
    rep = {
        "nodes": {k: dict(v) for k, v in sorted(per_node.items())},
        "ids": ids,
        "collisions": {"count": len(coll), "ids": sorted({f"{e['id']:03X}" for e in coll}),
                       "first_ms": coll[0]["t"] / 1e6 if coll else None,
                       "first": coll[0] if coll else None},
        "inverter_gap_ms_max": round(max_gap(inv_times), 3),
        "near_misses": near,
        "inverter_gap_after_kill_ms": {f"{n}@{ms:g}": round(max_gap(inv_times, int(ms * 1e6)), 3)
                                       for n, ms in kills},
        "events": [e for e in events if e["ev"] not in ("join",)][:200],
        "events_all": [e for e in events if e["ev"] == "join"],
    }
    return rep


def chain_report(log_path, chain):
    """The chain's events in the bus log: own-drive changes per board and
    pin, each board's last drives, the cables."""
    changes, last = defaultdict(lambda: defaultdict(int)), defaultdict(dict)
    with open(log_path) as f:
        for line in f:
            if '"chain' not in line:
                continue
            e = json.loads(line)
            if e.get("ev") == "chain":
                changes[e["node"]][f"PD{e['pin']}"] += 1
                last[e["node"]][f"PD{e['pin']}"] = e["drive"]
    return {"order": chain.order, "changes": {n: dict(v) for n, v in sorted(changes.items())},
            "last": dict(last), "plugged": {f"{x}-{y}": v for (x, y), v in chain.plugged.items()}}


def print_pc(pcs):
    for name, r in sorted(pcs.items()):
        lat = r.get("lat_ms") or {}
        if r.get("requests") is not None:
            print(f"== PC tool {name} ({r['what']}): {r['requests']} requests, success {r['success']}, "
                  f"{r['by_status']}, latency p50 {lat.get('p50')} p95 {lat.get('p95')} max {lat.get('max')} ms"
                  f"{'' if r['result'] in (None, 'ok', 'stopped') else ', ' + r['result']}")
            for x in r.get("failures", [])[:5]:
                print(f"     {x['t'] / 1e6:10.1f} ms {x['req']}: {x['status']} ({len(x['r']) // 2} bytes)")
        else:
            print(f"== PC tool {name} ({r['what']}): {r['result'] or 'running'}")
        for t, what in r.get("phases", []):
            print(f"     {t * 1e3:10.1f} ms {what}")


def print_report(rep, peeks):
    clocks = [e for e in rep["events_all"] if e["ev"] == "join" and not e.get("virtual")]
    if clocks:
        print("\n== board clocks ==")
        for e in clocks:
            print(f"  {e['node']:6s} {e.get('skew_ppm', 0):+8.3f} ppm, on the bus at "
                  f"{e['t'] / 1e6:10.3f} ms")
    print("\n== nodes ==")
    for n, d in rep["nodes"].items():
        print(f"  {n:6s} ok {d['ok']:6d}  noack {d['noack']:6d}  collisions {d['collisions']:5d}"
              f"  TEC max {d['tec_max']:3d}  bus-off {d['busoff']}")
    print("== inverter ids (good frames, senders, longest gap) ==")
    for k, d in rep["ids"].items():
        flag = "  CONFLICTING (two masters)" if d["conflicting"] else ""
        cl = f", {d['collisions']} collisions" if d["collisions"] else ""
        print(f"  {k}: {d['ok']:5d} from {','.join(d['senders'])}, gap {d['gap_ms_max']:.1f} ms{cl}{flag}")
    c = rep["collisions"]
    print(f"== same-id collisions: {c['count']}" + (f", ids {c['ids']}, first at {c['first_ms']:.3f} ms"
                                                    if c["count"] else ""))
    if c["first"]:
        print(f"   first: {json.dumps(c['first'], sort_keys=True)}")
    nm = rep["near_misses"]
    if nm["closest"]:
        print(f"== same-id requests from two nodes: {nm['within_1_bit']} within 1 bit, "
              f"{nm['within_10_bits']} within 10, {nm['within_100_bits']} within 100; closest "
              f"{nm['closest_us']:.3f} us ({nm['closest']['id']} at {nm['closest']['t_s']:.3f} s)")
    print(f"== longest gap between inverter frames: {rep['inverter_gap_ms_max']:.1f} ms")
    for k, v in rep["inverter_gap_after_kill_ms"].items():
        print(f"   after kill {k}: {v:.1f} ms")
    ev = [e for e in rep["events"] if e["ev"] not in ("passive", "active")]
    if ev:
        print("== events ==")
        for e in ev[:40]:
            print("  ", json.dumps(e, sort_keys=True))
    if peeks:
        print("== peeks ==")
        for p in peeks:
            print(f"  {p['node']} @ {p['ms']:.0f} ms  0x{p['addr']:08X}: {p['hex']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--nodes", type=int, default=2)
    ap.add_argument("--fw", action="append", default=[], help="firmware per node (the last repeats)")
    ap.add_argument("--protocol", "-p", default="sma", help="seplos_emu -p (sma = Victron for OpenSeplos)")
    ap.add_argument("--same-battery", action="store_true", help="identical battery on every node")
    ap.add_argument("--seed", type=int, default=1,
                    help="draws each board's crystal error and power-on phase (0: ideal clocks, "
                         "all boards in phase)")
    ap.add_argument("--phase-max-ms", type=float, default=1000.0,
                    help="power-on phases are drawn from [0, this)")
    ap.add_argument("--node-args", action="append", default=[], metavar='NAME="ARGS"')
    ap.add_argument("--start", action="append", default=[], metavar="NAME@MS",
                    help="start this node later (default: all at 0)")
    ap.add_argument("--kill", action="append", default=[], metavar="NAME@MS")
    ap.add_argument("--restart", action="append", default=[], metavar="NAME@MS",
                    help="kill and start again: a power cycle (EEPROM kept)")
    ap.add_argument("--reset", action="append", default=[], metavar="NAME@MS",
                    help="pull the node's reset pin: a system reset (RAM, RTC, EEPROM kept)")
    ap.add_argument("--partition", action="append", default=[], metavar='"MS A,B C"')
    ap.add_argument("--heal", action="append", default=[], type=float, metavar="MS")
    ap.add_argument("--inject", action="append", default=[], metavar='"MS [NAME:]ID#DATA"')
    ap.add_argument("--every", action="append", default=[], metavar='"START:STOP:PERIOD [NAME:]ID#DATA"')
    ap.add_argument("--virtual", default="", help="scripted nodes from the start: NAME,NAME")
    ap.add_argument("--peek", action="append", default=[], metavar="NAME@MS:ADDR:LEN")
    ap.add_argument("--duration-ms", type=float, default=30000)
    ap.add_argument("--mode", choices=["fast", "realtime"], default="fast")
    ap.add_argument("--quantum-us", type=int, default=None,
                    help="the hub's quantum (default 1000; with --rs485 at most a byte time)")
    ap.add_argument("--gx", default=None, metavar="HOST:PORT")
    ap.add_argument("--bank", action="store_true", help="bank mode on in every node's EEPROM")
    ap.add_argument("--bank-record", action="append", default=[], metavar="NAME=SYSID:EPOCH[:ADDR][:F=V,..]")
    ap.add_argument("--inverter", default=None, metavar="START:STOP",
                    help="a virtual inverter 'inv' sending 0x305 and 0x307 once a second (ms)")
    ap.add_argument("--hear", action="append", default=[], metavar='"MS NAME"',
                    help="from MS on only NAME hears the virtual inverter")
    ap.add_argument("--kill-master", action="append", default=[], type=float, metavar="MS",
                    help="kill the node whose heartbeat last said master (bank mode)")
    ap.add_argument("--restart-killed", type=float, default=None, metavar="MS",
                    help="power a node killed by --kill-master on again this much later")
    ap.add_argument("--reset-master", action="append", default=[], type=float, metavar="MS",
                    help="reset (NRST) the node whose heartbeat last said master (bank mode)")
    ap.add_argument("--modbus-write", action="append", default=[], metavar='"MS NAME REG VALUE"')
    ap.add_argument("--modbus-read", action="append", default=[], metavar='"MS NAME REG COUNT"')
    ap.add_argument("--gx-dump", action="append", default=[], type=float, metavar="MS",
                    help="with --gx: dump the GX's battery and system services at this bus time "
                         "(venus/venus_gx.sh dump, in a thread) to OUT/gx_<MS>.txt")
    ap.add_argument("--rs485", type=int, default=None, choices=RS485_BAUDS, metavar="BAUD",
                    help="an RS485 bank at this baud (with --bank): the settings record's link, "
                         "every board's UART on the hub's RS485 bus, CAN wired per pack")
    ap.add_argument("--rs485-port", choices=["usart2", "uart4"], default="usart2",
                    help="--rs485-layout old only (the shared layout is UART4)")
    ap.add_argument("--rs485-layout", choices=["shared", "old"], default="shared",
                    help="the settings record of an RS485 bank: shared (bank-rs485 ea1a98a+: on UART4 "
                         "with Modbus, at the UART4 baud, 19200 or 115200) or old (031bc60: USART2 or "
                         "UART4, its own baud)")
    ap.add_argument("--bootloader", default=BOOTLOADER,
                    help="the image for 0x08000000 (default: firmware/seplos_bootloader.bin if present, "
                         "else the boot stand-in emulator/bootstub/build/bootstub.bin if built, else "
                         "none: the application starts directly; e.g. the boot-window build of "
                         "tools/seplos_bl/patch.py)")
    ap.add_argument("--slots", type=int, default=0, help="the RS485 bank's slots (0 = 16, 2-16)")
    ap.add_argument("--rs485-echo", choices=["on", "off"], default=None,
                    help="the boards' transceivers hear themselves (default off: the hardware most "
                         "likely has no echo)")
    ap.add_argument("--inverter-on", action="append", default=[], metavar="NAME[@MS]",
                    help="RS485 bank: the inverter's CAN cable on this pack's CAN2 (from MS)")
    ap.add_argument("--at", action="append", default=[], metavar='"MS COMMAND"',
                    help="a hub command at this bus time (e.g. rs485_noise 2000)")
    ap.add_argument("--pc-bus", type=int, nargs="?", const=19200, default=None, metavar="BAUD",
                    help="every board's UART4 (the PC port, bank off) on the hub's RS485 bus "
                         "(wire model) with the PC tools; BAUD the bus's nominal (19200)")
    ap.add_argument("--pc", action="append", default=[], metavar="SPEC[@MS]",
                    help="a PC tool on the RS485 bus from MS on (pc_nodes.make): batlog[:addr=0], "
                         "studio[:addrs=0+1,period=S,scan=1], updater[:app_baud=115200,image=F]")
    ap.add_argument("--image", default=None, help="the updater's .ehex (default: beside --fw)")
    ap.add_argument("--rs485-model", choices=["cluster", "wire"], default=None,
                    help="the RS485 bus model (default wire: per-node baud, the line bit by bit; "
                         "cluster: one baud, overlaps as random garbage)")
    ap.add_argument("--rs485-flip", type=float, default=0.0, metavar="P",
                    help="wire model: line noise, each receiver's bit samples flip with probability P")
    ap.add_argument("--power-back", type=float, default=None, metavar="MS",
                    help="a board whose power a flash cut ended (seplos_emu --flash-cut) is powered "
                         "on again MS later")
    ap.add_argument("--uart4-baud", action="append", default=[], metavar="[NAME=]BAUD",
                    help="the settings record's UART4 baud (bank-modbus builds: 19200, 115200), "
                         "for every board or one")
    ap.add_argument("--chain", action="store_true", help="PD3-PD6 wired between neighbours")
    ap.add_argument("--chain-order", default=None, metavar="A,B,C", help="packs from the top")
    ap.add_argument("--chain-break", action="append", default=[], metavar='"MS A-B"')
    ap.add_argument("--chain-plug", action="append", default=[], metavar='"MS A-B"')
    ap.add_argument("--chain-noise", action="append", default=[], metavar='"MS A-B DUR_MS [RATE [LO HI]]"',
                    help="random lows (LO-HI ms, 1-3 default) on the A-B pin-4 line from MS for DUR_MS "
                         "(RATE per second, 20 default)")
    ap.add_argument("--chain-unpowered", choices=["clamp", "float", "isolated"], default="clamp",
                    help="an unpowered pack's pin 4: clamped low, floating; isolated: its "
                         "grounds too (no common ground: its flags go)")
    ap.add_argument("--out", default="can_run")
    a = ap.parse_args()
    if a.rs485 and not a.bank:
        ap.error("--rs485 needs --bank")
    if a.rs485 and a.rs485_layout == "shared":
        if a.rs485 not in (19200, 115200):
            ap.error("--rs485-layout shared: the UART4 baud is 19200 or 115200")
        a.rs485_port = "uart4"
    if a.pc_bus and a.rs485:
        ap.error("--pc-bus is the PC port without a bank; with --rs485 use --rs485-port uart4")
    if a.pc and not (a.pc_bus or (a.rs485 and a.rs485_port == "uart4")):
        ap.error("--pc needs the PC port's bus: --pc-bus, or --rs485 BAUD --rs485-port uart4")
    if a.rs485_model is None:
        a.rs485_model = "wire"
    if a.rs485_echo is None:
        a.rs485_echo = "off"            # the transceivers almost certainly do not echo
    if a.quantum_us is None:
        # At most a byte time of the fastest node on the RS485 bus (rs485_bus.quantum_us):
        # the bus's baud, the boards' UART4 settings, the PC tools'.
        import pc_nodes
        import rs485_bus
        bauds = [a.rs485, a.pc_bus] + [int(x.rpartition("=")[2]) for x in a.uart4_baud] \
            + [b for s in a.pc for b in pc_nodes.spec_bauds(s.rpartition("@")[0] if "@" in s else s)]
        a.quantum_us = rs485_bus.quantum_us(bauds) if (a.rs485 or a.pc_bus) else 1000
    a.fw = a.fw or [DEFAULT_FW]
    if a.image is None:
        img = os.path.splitext(a.fw[0])[0] + ".ehex"
        a.image = img if os.path.exists(img) else None
    a.extra = dict(x.split("=", 1) for x in a.node_args)
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        if f.endswith((".bin", ".ble.json", ".log", ".jsonl")):
            os.remove(os.path.join(out, f))

    hub = can_hub.Hub(a.quantum_us, mode=a.mode, log_path=f"{out}/bus.jsonl",
                      rs485_baud=a.rs485 or a.pc_bus, rs485_echo=a.rs485_echo == "on",
                      rs485_seed=a.seed, rs485_model=a.rs485_model, rs485_flip=a.rs485_flip)
    # Unbuffered: a node killed at the end (or a restarted one) keeps its log.
    env = dict(os.environ, LIBUNICORN_PATH=UNICORN, PYTHONUNBUFFERED="1")
    hub.power_back_ms = a.power_back
    names = [chr(ord("A") + i) if i < 26 else f"N{i}" for i in range(a.nodes)]
    if a.chain:
        hub.set_chain(a.chain_order.split(",") if a.chain_order else names, a.chain_unpowered)
        for spec in a.chain_break + a.chain_plug:
            ms, pair = spec.split()
            x, y = pair.split("-")
            hub.at(float(ms), f"{'chain_break' if spec in a.chain_break else 'chain_plug'} {x} {y}")
        for spec in a.chain_noise:
            ms, pair, *rest = spec.split()
            x, y = pair.split("-")
            hub.at(float(ms), f"chain_noise {x} {y} {' '.join(rest)}")
    uart4 = {}
    for x in a.uart4_baud:
        who, _, baud = x.rpartition("=")
        for name in (who.split(",") if who else names):
            uart4[name] = int(baud)
    if a.bank:
        recs = dict(x.split("=", 1) for x in a.bank_record)
        shared = a.rs485 and a.rs485_layout == "shared"
        for name in names:
            seed_eeprom(f"{out}/{name}.bin", recs.get(name), bank_byte(a.rs485, a.rs485_port, a.rs485_layout),
                        a.slots, uart4=a.rs485 if shared else uart4.get(name, 19200))
    elif uart4:
        for name in uart4:
            seed_eeprom(f"{out}/{name}.bin", uart4=uart4[name], bank_on=False)
    replies = []
    hub.uart_cbs.append(lambda hb, node, t, data: replies.append(
        {"node": node, "ms": t / 1e6, "hex": data.hex(), **modbus_decode(data)}))
    later = dict(at_spec(s) for s in a.start)
    for i, name in enumerate(names):
        cmd = node_cmd(a, i, name, out)
        if name in later:
            hub.specs[name] = {"argv": cmd, "env": env, "cwd": EMU_DIR, "log": f"{out}/{name}.log"}
            hub.at(later[name], f"restart {name}")
        else:
            hub.spawn(name, cmd, env=env, cwd=EMU_DIR, log=f"{out}/{name}.log")
    pcs = []
    if a.pc:
        import pc_nodes
        for spec in a.pc:
            body, _, at = spec.rpartition("@")
            if not body or not at.replace(".", "").isdigit():
                body, at = spec, "0"
            pcs.append(hub.add_pc(pc_nodes.make(body, start_ns=int(float(at) * 1e6), image=a.image)))
    for v in filter(None, a.virtual.split(",")):
        hub.add_virtual(v)
    if a.gx:
        h, _, p = a.gx.rpartition(":")
        hub.attach_gx(h, int(p))
    kills = [at_spec(s) for s in a.kill]
    for name, ms in kills:
        hub.at(ms, f"kill {name}")
    for name, ms in map(at_spec, a.restart):
        hub.at(ms, f"restart {name}")
    for name, ms in map(at_spec, a.reset):
        hub.at(ms, f"reset {name}")
    for spec in a.partition:
        ms, groups = spec.split(None, 1)
        hub.at(float(ms), f"partition {groups}")
    for ms in a.heal:
        hub.at(ms, "heal")
    for spec in a.inject:
        ms, fr = spec.split(None, 1)
        hub.at(float(ms), f"inject {fr}")
    for spec in a.every:
        rng, fr = spec.split(None, 1)
        t0, t1, per = (float(x) for x in rng.split(":"))
        t = t0
        while t < t1:
            hub.at(t, f"inject {fr}")
            t += per
    if a.inverter:
        t0, t1 = (float(x) for x in a.inverter.split(":"))
        hub.add_virtual("inv")
        t = t0
        while t < t1:
            hub.at(t, "inject inv:305#0000000000000000")
            hub.at(t + 20, "inject inv:307#1234040000000000")
            t += 1000
    if a.rs485:
        # Every pack's CAN2 on its own segment, the inverter (and the GX)
        # on one pack's; moved by later --inverter-on NAME@MS.
        moves = [at_spec(x) if "@" in x else (x, 0.0) for x in a.inverter_on] or [(names[0], 0.0)]
        for who, ms in moves:
            groups = [f"{who},inv,gx"] + [n for n in names if n != who]
            hub.at(ms, f"partition {' '.join(groups)}")
    for spec in a.at:
        ms, cmd = spec.split(None, 1)
        hub.at(float(ms), cmd)
    for spec in a.hear:
        ms, who = spec.split()
        others = [n for n in names if n not in who.split(",")]
        hub.at(float(ms), f"mute inv {','.join(others)}" if who != "all" and others else "unmute inv")
    def master_now():
        """The node whose last heartbeat on the bus (flushed so far) said master."""
        import bank_report
        who = None
        with open(f"{out}/bus.jsonl") as f:
            for line in f:
                e = json.loads(line)
                fs = bank_report.rs485_frames([e])[0] if e.get("bus") == "rs485" else [e]
                for x in fs:
                    if x.get("res") == "ok" and x["ext"] and x["id"] >> 24 == 0x11 \
                            and int(x["data"][:2], 16) & 3 >= 2:
                        who = x["tx"][0]
        return who

    def act_on_master(cmd, ms):
        def act(hb):
            who = master_now()
            hub.say(f"{cmd}-master at {ms:g} ms: {who}")
            if who:
                if cmd == "kill":
                    kills.append((who, ms))
                    if a.restart_killed is not None:
                        hub.at(ms + a.restart_killed, f"restart {who}")
                hub.command(f"{cmd} {who}")
        return lambda: act(hub)
    for ms in a.kill_master:
        hub.at(ms, act_on_master("kill", ms))
    for ms in a.reset_master:
        hub.at(ms, act_on_master("reset", ms))
    # The PC port (UART4) at pack address 0, or the LCD's slave on USART2
    # when the bank's RS485 link has UART4 (can_hub_client moves "uart").
    slave = 0xE0 if a.rs485 and a.rs485_port == "uart4" else 0
    for spec in a.modbus_write:
        ms, who, reg, val = spec.split()
        hub.at(float(ms), f"uart {who} {modbus_write(int(reg, 0), int(val, 0), slave).hex()}")
    for spec in a.modbus_read:
        ms, who, reg, cnt = spec.split()
        hub.at(float(ms), f"uart {who} {modbus_read(int(reg, 0), int(cnt, 0), slave).hex()}")
    dumps = []
    for ms in a.gx_dump:
        def dump(ms=ms):
            import subprocess
            import threading

            def run():
                path = f"{out}/gx_{ms:g}.txt"
                with open(path, "w") as f:
                    for svc in ("com.victronenergy.battery.socketcan_can0", "com.victronenergy.system"):
                        f.write(f"== {svc}\n")
                        f.flush()
                        subprocess.run([f"{HERE}/venus/venus_gx.sh", "dump", svc], stdout=f,
                                       stderr=subprocess.STDOUT)
            t = threading.Thread(target=run, daemon=False)
            t.start()
            dumps.append(t)
        hub.at(ms, dump)
    peeks = []
    for spec in a.peek:
        who, addr, ln = spec.rsplit(":", 2)
        name, ms = at_spec(who)

        def cb(hb, node, t, data, addr=int(addr, 0)):
            peeks.append({"node": node, "ms": t / 1e6, "addr": addr, "hex": data.hex(" ")})
        hub.peek(name, int(addr, 0), int(ln, 0), ms, cb)

    try:
        hub.run(a.duration_ms)
    except KeyboardInterrupt:
        hub.finish()
    for t in dumps:
        t.join()
    rep = analyse(f"{out}/bus.jsonl", kills)
    rep["peeks"] = peeks
    rep["modbus"] = replies
    if a.bank:
        import bank_report
        writes = [float(x.split()[0]) for x in a.modbus_write]
        rep["bank"] = bank_report.analyse(f"{out}/bus.jsonl", kills, writes)
    rep["hub"] = dict(hub.stats, overshoot_ms_max={n.name: n.overshoot_max / 1e6 for n in hub.nodes.values()
                                                   if isinstance(n, can_hub.EmuNode)})
    rep["pc"] = {n.name: n.report() for n in pcs}
    if pcs and a.bank:
        import pc_report
        rep["pc_bank"] = pc_report.analyse(f"{out}/bus.jsonl", rep["pc"])
    if hub.chain:
        rep["chain"] = chain_report(f"{out}/bus.jsonl", hub.chain)
    if hub.rs485:
        rep["hub"]["rs485"] = dict(hub.rs485.stats, baud=hub.rs485.baud, echo=hub.rs485.echo,
                                   model=hub.rs485.model,
                                   dropped={n.name: getattr(n, "ubus_drop", 0) for n in hub.nodes.values()
                                            if isinstance(n, can_hub.EmuNode)})
    # The controllers' own view: frames stored in a FIFO, rejected by the
    # filters, lost to overruns, not taken (no clock, not in normal mode).
    rep["controller_rx"] = {n.name: getattr(n, "rx_stats", None) for n in hub.nodes.values()
                            if isinstance(n, can_hub.EmuNode)}
    # End of a frame -> entry of the firmware's CAN handler (can_hub_client).
    rep["irq_latency_us"] = {
        n.name: {k: {"n": v[0], "max": v[1] / 1e3, "mean": v[2] / v[0] / 1e3 if v[0] else None,
                     "pend_max": v[3] / 1e3 if len(v) > 3 else None,
                     "firmware_max": v[4] / 1e3 if len(v) > 4 else None}
                 for k, v in n.lat.items()}
        for n in hub.nodes.values() if isinstance(n, can_hub.EmuNode) and getattr(n, "lat", None)}
    with open(f"{out}/report.json", "w") as f:
        json.dump(rep, f, indent=1, sort_keys=True, default=list)
    print_report(rep, peeks)
    if replies:
        print("== Modbus answers ==")
        for r in replies:
            print(f"  {r['node']} @ {r['ms']:.0f} ms: " + json.dumps({k: v for k, v in r.items() if k not in ('node', 'ms', 'hex')}))
    if a.bank:
        import bank_report
        bank_report.print_report(rep["bank"])
    print_pc(rep["pc"])
    if "pc_bank" in rep:
        import pc_report
        pc_report.print_report(rep["pc_bank"])
    if "chain" in rep:
        c = rep["chain"]
        print(f"== chain {c['order']}: own-drive changes {c['changes']}, cables {c['plugged']}")
        for n, d in sorted(c["last"].items()):
            print(f"   {n}: last drives {d}")
    print("== CAN2 receive (controller): " + ", ".join(
        f"{k}: {v}" for k, v in sorted(rep["controller_rx"].items())))
    for name, d in sorted(rep["irq_latency_us"].items()):
        print(f"== {name} interrupt latency, end of frame -> handler: " + ", ".join(
            f"{k} n={v['n']} max {v['max']:.1f} us mean {v['mean'] or 0:.1f} us (end -> pended max "
            f"{v['pend_max'] or 0:.1f}, pended -> handler max {v['firmware_max'] or 0:.1f})"
            for k, v in d.items()))
    print(f"\nbus log {out}/bus.jsonl, report {out}/report.json, node logs {out}/<node>.log")


if __name__ == "__main__":
    main()
