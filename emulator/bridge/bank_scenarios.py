#!/usr/bin/env python3
"""The bank protocol's emulator scenarios (TODO.md, multi-pack
test plan, layer 2): N boards with OpenSeplos in bank mode on the lock-step
CAN hub (can_scenario.py --bank), fast mode, each scenario in its own
directory, and a summary against the simulator's numbers.

    bank_scenarios.py --fw openseplos.elf --out runs/bank [--only kill-4] [--jobs 2] [--seeds 1,2,3]

Bank mode comes from each board's EEPROM, seeded before it starts
(can_scenario.py --bank: the settings record with the bank bit). The
inverter is a virtual node ("inv", 0x305/0x307 once a second); --hear
mutes it for all packs but the named ones (their controllers still
acknowledge), so one pack "hears the inverter". Measured from the bus
log by bank_report.py.

Scenarios:
  size-N          N packs (2, 3, 4, 8, 16) from a cold start: unique
                  addresses, one master, bus load
  hear-rotate     4 packs, the inverter heard by A, then B, C, D in turn:
                  the pack that hears it becomes master (pre-emption)
  kill-N          N packs (2, 3, 4, 8), the master killed at 20 s and the
                  new one at 40 s (the first comes back at 30 s): takeover
                  time and the gap in the frames the GX counts
  reboot-split    4 packs: the master reset (NRST) at 20 s, a pack at 30 s;
                  a bus split A,B (with the inverter) | C,D at 40 s, healed
                  at 55 s
  write           4 packs, A master (only it hears the inverter): a Modbus
                  write on C at 20 s (0xA000 = 30 days), a bank CCL cap
                  written on D at 30 s; status read on every pack after each
  join-stale      4 packs: D off from 10 s, a write at 15 s, D back at 25 s
                  with its old block
  join-foreign    3 packs, then D at 25 s with a block of another bank
                  (another system id, epoch 1000): D takes the bank's and
                  raises the flag
  single          1 pack in bank mode: master of itself
  charge, charge-off  1 pack charging, bank mode on and off: the same 0x351
  dvcc-write      3 packs, the absorption voltage written on a follower
  protocol-write  3 packs, BMS-Studio's protocol write (0x1800) on a follower
  unreadable      a pack whose EEPROM does not answer at start-up joins a
                  bank (a member for the run); -alone: no bank, single pack
  seventeen       17 packs: the last cannot claim an address
  limiter         3 packs, one charging on its current limiter

With --rs485 BAUD the RS485 bank's set instead (can_scenario.py --rs485:
the bank's link on USART2 at BAUD, 16 slots unless --slots; every pack's
CAN2 on its own segment, the inverter on A's unless moved; the hub's
quantum at most a byte time, can_scenario.RS485_QUANTUM_US):
  rs485-size-N      N packs (2, 3, 4, 8, 16) from a cold start
  rs485-breaker-8   8 packs powering up within 5 ms (one breaker)
  rs485-kill-N      N packs (2, 3, 4, 8): a follower killed at 20 s (back
                    at 30 s); the inverter moved from A to B at 40 s and
                    the master (A, not the inverter's pack any more) killed
                    at 40.5 s, before B can pre-empt (back at 50.5 s); B,
                    the inverter's pack, killed at 60 s (the inverter loses
                    the battery; the bank keeps one master)
  rs485-split       4 packs: the RS485 bus split A,B | C,D at 25 s, healed
                    at 40 s
  rs485-write       4 packs: 0xA000 = 30 written on C (a follower) at 20 s,
                    0xA010 read on every pack at 30 s
  rs485-join-stale  4 packs: D off from 10 s, a write on B at 15 s, D back
                    at 25 s with its old block; read at 40 s
  rs485-noise       4 packs: 2 s of noise at 20 s, then 50 ms every 3 s
  rs485-stuck       4 packs: C's transceiver stuck sending 3 s at 20 s,
                    then the master's (A) at 35 s
  rs485-echo-off    4 packs whose transceivers do not hear themselves: a
                    cold start and the master killed at 25 s
  rs485-pc          4 packs, addresses pinned 1-4 (the bank on the PC's
                    bus: the shared layout, or --rs485-port uart4): batlog
                    polling addresses 1-4 every second from the start, a
                    BMS-Studio burst on pack 2 at 23.7 s; pc_report
  rs485-pc-one      the same with batlog polling pack 1 only
  rs485-studio      the BMS-Studio burst alone (no batlog: two PC masters
                    collide with each other, whatever the bank does)
  rs485-pc-8        8 packs, batlog (main 4ed6bfa) on 1-8: the first and
                    one other each second, 0.2 s apart
  rs485-pc-8-all    8 packs, batlog polling all of them every second
                    (bank-rs485 predicts it starves the bank at 19200)
  rs485-update      4 packs, addresses pinned: an UpdateBMS session on pack
                    3 (C) at 30 s, 0x1519 at the bank's baud after the
                    bank-quiet broadcast, the bootloader at 19200; the bank's
                    bursts meanwhile, C back after WFG (pc_report)
  rs485-update-restart  rs485-update with B updated and C power-cycled at
                    60 s, mid-transfer (with --window-bootloader: the
                    boot-window bootloader, as on the real pack)
  rs485-chain-3     3 packs with the chain wired (--chain): the B-C cable,
                    RS485 and chain wires together, pulled at 25 s and
                    plugged at 35 s (chain positions in the nodes' logs)
  rs485-chain-8     8 packs with the chain from a cold start (chain-wire:
                    the positions should become the addresses)
  rs485-chain-cut   4 packs, the B-C chain wires broken from the start, the
                    RS485 pair whole: two tops on one bus (positions must be
                    ignored)
  rs485-kill-16     16 packs, the master killed at 15 s
  rs485-echo-on     rs485-echo-off with transceivers that hear themselves
                    (echo off is the default since 2026-12-01)

PC tools and the chain on any scenario: --pc SPEC[@MS] (repeatable) adds a
PC tool to every scenario's bus (can_scenario.py --pc; needs the PC's bus:
--rs485 with --rs485-port uart4), so the bank's effect on batlog,
BMS-Studio and UpdateBMS shows as their failures in the summary; --chain
wires PD3-PD6 between neighbours in every scenario (can_scenario.py
--chain, pack_chain.py). The chain's own set (--chain-set):
  chain-N           N packs (2, 3, 8) wired port to port from a cold start
  chain-break       4 packs: the B-C cable pulled at 25 s, plugged at 40 s
  chain-unpowered   4 packs: B off at 25 s (an unpowered pack in the
                    middle, common ground: its flags stay), back at 40 s
  chain-unpowered-isolated  the same without a common ground (its flags go)
"""

import argparse
import concurrent.futures as cf
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
STATUS = "0xA010 0x2D"          # bank status and the system block (13 fields)


def reads(ms, names):
    return [x for n in names for x in ("--modbus-read", f"{ms} {n} {STATUS}")]


def scenarios():
    s = {}
    for n in (2, 3, 4, 8, 16):
        s[f"size-{n}"] = (n, 40000, ["--inverter", "0:40000"] + reads(35000, ["A"]))
    s["hear-rotate"] = (4, 100000, ["--inverter", "0:100000", "--hear", "0 A", "--hear", "25000 B",
                                    "--hear", "50000 C", "--hear", "75000 D"])
    for n in (2, 3, 4, 8):
        s[f"kill-{n}"] = (n, 60000, ["--inverter", "0:60000", "--kill-master", "20000",
                                     "--kill-master", "40000", "--restart-killed", "10000"])
    s["reboot-split"] = (4, 80000, ["--inverter", "0:80000", "--reset-master", "20000", "--reset", "C@30000",
                                    "--partition", "40000 A,B,inv C,D", "--heal", "55000"])
    names4 = ["A", "B", "C", "D"]
    s["write"] = (4, 45000, ["--inverter", "0:45000", "--hear", "0 A",
                             "--modbus-write", "20000 C 0xA000 30", "--modbus-write", "30000 D 0xA039 1000"]
                  + reads(25000, names4) + reads(40000, names4))
    s["join-stale"] = (4, 45000, ["--inverter", "0:45000", "--hear", "0 A", "--kill", "D@10000",
                                  "--modbus-write", "15000 B 0xA000 30", "--restart", "D@25000"]
                       + reads(40000, names4))
    s["join-foreign"] = (4, 45000, ["--inverter", "0:45000", "--hear", "0 A", "--start", "D@25000",
                                    "--bank-record", "D=0xF00D:1000:2=99",
                                    "--modbus-write", "15000 B 0xA000 30"] + reads(40000, names4))
    s["single"] = (1, 30000, ["--inverter", "0:30000"] + reads(25000, ["A"]))
    # One pack charging (the emulator's "charge" scenario), bank mode on
    # and off ("-off": no --bank): the same CVL/CCL/DCL in 0x351.
    for k in ("", "-off"):
        s[f"charge{k}"] = (1, 40000, ["--inverter", "0:40000", "--seed", "0", "--node-args", "A=-s charge"])
    names3 = ["A", "B", "C"]
    # A write of the absorption voltage on a follower: every pack's DVCC.
    s["dvcc-write"] = (3, 40000, ["--inverter", "0:40000", "--hear", "0 A",
                                  "--modbus-write", "20000 C 0xA033 3400"] + reads(35000, names3))
    # BMS-Studio's protocol write (0x1800) on a follower: the bank's
    # protocol, cfg+0xD0 (0x1368) on every pack; the master keeps Victron
    # until it is killed, the next master runs Pylon.
    s["protocol-write"] = (3, 45000, ["--inverter", "0:45000", "--hear", "0 A",
                                      "--modbus-write", "15000 C 0x1800 0", "--kill-master", "30000"]
                           + reads(25000, names3)
                           + [x for n in names3 for x in ("--modbus-read", f"25500 {n} 0x1368 1")])
    # The settings record unreadable at start-up (EEPROM dead 2 s): with a
    # bank on the bus, a member for this run; alone, a single pack.
    s["unreadable"] = (4, 40000, ["--inverter", "0:40000", "--hear", "0 A", "--start", "D@15000",
                                  "--node-args", "D=--eeprom-dead-ms 2000"] + reads(35000, ["A", "D"]))
    s["unreadable-alone"] = (1, 20000, ["--inverter", "0:20000", "--node-args", "A=--eeprom-dead-ms 2000"]
                             + reads(15000, ["A"]))
    # Three packs, C charging at 100 A on its current limiter: the bank's
    # CCL is 2 x the full packs' minimum with the limiter current 0, then
    # + min(10 A, ...) once 0xA03C = 10 is written.
    s["limiter"] = (3, 35000, ["--inverter", "0:35000", "--hear", "0 A", "--node-args", "C=-s charge",
                               "--modbus-write", "20000 B 0xA03C 10"] + reads(17000, names3) + reads(32000, names3))
    # A 17th pack: no address free.
    s["seventeen"] = (17, 25000, ["--inverter", "0:25000", "--start", "Q@8000"] + reads(22000, ["A", "Q"]))
    return s


RS485_BAUDS = (19200, 38400, 57600, 115200)


def pinned(n, sysid=0x5EED):
    """Bank records with addresses 1..n (A = 1): the PC tools know where to ask."""
    return [x for i in range(n) for x in ("--bank-record", f"{chr(65 + i)}={sysid:#x}:1:{i + 1}")]


def rs485_scenarios(baud=19200, window_bl=None):
    s = {}
    names = lambda n: [chr(ord("A") + i) for i in range(n)]    # noqa: E731
    for n in (2, 3, 4, 8, 16):
        s[f"rs485-size-{n}"] = (n, 30000, ["--inverter", "0:30000"] + reads(28000, names(n)[:4]))
    s["rs485-breaker-8"] = (8, 30000, ["--inverter", "0:30000", "--phase-max-ms", "5"]
                            + reads(28000, names(4)))
    for n in (2, 3, 4, 8):
        last = names(n)[-1]
        s[f"rs485-kill-{n}"] = (n, 75000, [
            "--inverter", "0:75000", "--inverter-on", "A", "--kill", f"{last}@20000",
            "--restart", f"{last}@30000", "--inverter-on", "B@40000", "--kill-master", "40500",
            "--restart-killed", "10000", "--kill", "B@60000"] + reads(72000, [x for x in names(n) if x != "B"][:4]))
    n4 = names(4)
    s["rs485-split"] = (4, 55000, ["--inverter", "0:55000", "--at", "25000 rs485_partition A,B C,D",
                                   "--at", "40000 rs485_heal"] + reads(37000, n4) + reads(52000, n4))
    s["rs485-write"] = (4, 35000, ["--inverter", "0:35000", "--modbus-write", "20000 C 0xA000 30"]
                        + reads(30000, n4))
    s["rs485-join-stale"] = (4, 45000, ["--inverter", "0:45000", "--kill", "D@10000",
                                        "--modbus-write", "15000 B 0xA000 30", "--restart", "D@25000"]
                             + reads(40000, n4))
    noise = ["--at", "20000 rs485_noise 2000"] + [x for t in range(30000, 46000, 3000)
                                                  for x in ("--at", f"{t} rs485_noise 50")]
    s["rs485-noise"] = (4, 50000, ["--inverter", "0:50000"] + noise + reads(48000, n4))
    s["rs485-stuck"] = (4, 50000, ["--inverter", "0:50000", "--at", "20000 rs485_stuck C 3000",
                                   "--at", "35000 rs485_stuck A 3000"] + reads(48000, n4))
    s["rs485-echo-off"] = (4, 45000, ["--inverter", "0:45000", "--rs485-echo", "off",
                                      "--kill-master", "25000"] + reads(42000, n4[:3]))
    s["rs485-echo-on"] = (4, 45000, ["--inverter", "0:45000", "--rs485-echo", "on",
                                     "--kill-master", "25000"] + reads(42000, names(4)[:3]))
    s["rs485-pc"] = (4, 45000, ["--inverter", "0:45000"] + pinned(4)
                     + ["--pc", f"batlog:addr=1-4,baud={baud}@0", "--pc", f"studio:addrs=2,baud={baud}@23700"]
                     + reads(43000, names(4)))
    s["rs485-pc-one"] = (4, 45000, ["--inverter", "0:45000"] + pinned(4)
                         + ["--pc", f"batlog:addr=1,baud={baud}@0", "--pc", f"studio:addrs=2,baud={baud}@23700"]
                         + reads(43000, names(4)))
    s["rs485-studio"] = (4, 45000, ["--inverter", "0:45000"] + pinned(4)
                         + ["--pc", f"studio:addrs=2,baud={baud}@23700"] + reads(43000, names(4)))
    s["rs485-pc-8"] = (8, 45000, ["--inverter", "0:45000"] + pinned(8)
                       + ["--pc", f"batlog:addr=1-8,baud={baud}@0"] + reads(43000, names(4)))
    s["rs485-pc-8-all"] = (8, 45000, ["--inverter", "0:45000"] + pinned(8)
                           + ["--pc", f"batlog:addr=1-8,mode=all,baud={baud}@0"] + reads(43000, names(4)))
    # An UpdateBMS session on C at the bank's baud, the bank kept quiet by its
    # broadcast; batlog stopped first (two masters during an update are fatal).
    s["rs485-update"] = (4, 200000, ["--inverter", "0:200000"] + pinned(4)
                         + ["--pc", f"updater:addr=3,quiet=1,app_baud={baud}@30000"]
                         + reads(195000, names(4)))
    # The same with pack C power-cycled mid-transfer (B updated): with the
    # boot-window bootloader (--window-bootloader) C's window answers B's
    # frames (README, "Bank updates: known hazards", (a)).
    s["rs485-update-restart"] = (4, 200000, ["--inverter", "0:200000"] + pinned(4)
                                 + ["--pc", f"updater:addr=2,quiet=1,app_baud={baud}@30000",
                                    "--restart", "C@60000"]
                                 + (["--bootloader", window_bl] if window_bl else [])
                                 + reads(195000, names(4)))
    # The chain driver and the RS485 link together (main 44805bc+): 3 packs
    # wired port to port, the B-C cable (RS485 and the chain wires: one
    # cable) pulled at 25 s and plugged again at 35 s.
    s["rs485-chain-3"] = (3, 50000, ["--inverter", "0:50000", "--chain",
                                     "--chain-break", "25000 B-C", "--at", "25000 rs485_partition A,B C",
                                     "--chain-plug", "35000 B-C", "--at", "35000 rs485_heal"]
                          + reads(48000, names(3)))
    # chain-wire (positions used by the claim and election): a cold start
    # of 8 packs wired port to port (positions should become the addresses),
    # and a chain cut at boot with the RS485 pair whole (the chain wires of
    # B-C broken: two tops, A and C, on one bus: positions must be ignored).
    s["rs485-chain-8"] = (8, 40000, ["--inverter", "0:40000", "--chain"] + reads(38000, names(8)))
    s["rs485-chain-cut"] = (4, 40000, ["--inverter", "0:40000", "--chain", "--chain-break", "0 B-C"]
                            + reads(38000, names(4)))
    # chain-wire, the rest of bank-rs485's checks: no inverter (the master
    # should be the top); the chain position goes first only after a
    # power-on: bank records with other addresses (A 4, B 7, C 2, D 1), B's
    # first start as after a software reset (it should keep 7, the others
    # take their positions 1, 3, 4); then a reset of C and a power cycle of
    # D in the running bank (both keep their addresses).
    s["rs485-chain-noinv"] = (8, 40000, ["--chain"] + reads(38000, names(8)))
    s["rs485-chain-reset"] = (4, 50000, [
        "--inverter", "0:50000", "--chain",
        "--bank-record", "A=0x5eed:1:4", "--bank-record", "B=0x5eed:1:7",
        "--bank-record", "C=0x5eed:1:2", "--bank-record", "D=0x5eed:1:1",
        "--node-args", "B=--reset-csr 0x14000000",
        "--reset", "C@20000", "--restart", "D@30000"] + reads(47000, n4))
    s["rs485-kill-16"] = (16, 30000, ["--inverter", "0:30000", "--kill-master", "15000"]
                          + reads(28000, names(4)))
    return s


def chain_scenarios():
    s = {}
    for n in (2, 3, 8):
        s[f"chain-{n}"] = (n, 30000, ["--chain"])
    s["chain-break"] = (4, 55000, ["--chain", "--chain-break", "25000 B-C", "--chain-plug", "40000 B-C"])
    s["chain-unpowered"] = (4, 55000, ["--chain", "--kill", "B@25000", "--restart", "B@40000"])
    s["chain-unpowered-isolated"] = (4, 55000, ["--chain", "--chain-unpowered", "isolated",
                                                "--kill", "B@25000", "--restart", "B@40000"])
    return s


def run(name, spec, a, seed):
    n, ms, extra = spec
    out = os.path.join(a.out, f"{name}-s{seed}" if len(a.seeds) > 1 else name)
    bank = [] if name.endswith("-off") and not name.startswith("rs485-") else ["--bank"]
    if a.rs485:
        bank += ["--rs485", str(a.rs485), "--slots", str(a.slots), "--rs485-port", a.rs485_port]
        if a.rs485_model:
            bank += ["--rs485-model", a.rs485_model]
        bank += ["--rs485-layout", a.rs485_layout]
    if a.bootloader:
        bank += ["--bootloader", a.bootloader]
        if a.quantum_us:
            bank += ["--quantum-us", str(a.quantum_us)]
    for spec_pc in a.pc:
        bank += ["--pc", spec_pc]
    if a.chain and "--chain" not in extra:
        bank += ["--chain"]
    cmd = [sys.executable, os.path.join(HERE, "can_scenario.py"), "--nodes", str(n), "--fw", a.fw,
           "--protocol", a.protocol, "--seed", str(seed), "--duration-ms", str(ms),
           "--out", out] + bank + extra
    with open(out + ".out", "w") as f:
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
    try:
        with open(os.path.join(out, "report.json")) as f:
            rep = json.load(f)
    except (OSError, ValueError):
        rep = None
    return name, seed, r.returncode, rep, out


def summary(name, seed, rep):
    b = rep.get("bank")
    if b is None:
        return f"{name:13s} s{seed} (bank mode off) collisions {rep['collisions']['count']}"
    nodes = b["nodes"]
    masters_end = [k for k, d in nodes.items() if (d["role_end"] or 0) >= 2]
    line = (f"{name:13s} s{seed} addr unique {b['addresses_unique_end']}, first master "
            f"{b['first_master']['node']}@{b['first_master']['at_ms']} ms, masters at end {masters_end}, "
            f"2-master {len(b['two_master_windows'])}x max {b['two_master_longest_ms']} ms, "
            f"stray {b['stray_inverter_frames']}, load {b['bus_load_pct']}% (peak {b['bus_load_peak_pct']}%), "
            f"collisions {rep['collisions']['count']}")
    for k in b["kills"]:
        who = (f"-> {k['new_master']} in {k['takeover_ms']} ms" if k["was_master"] else
               f"(a follower; master {k.get('master_at_kill')} kept {k.get('master_kept')})")
        line += (f"\n{'':17s}kill {k['kill']} {who}, GX gap "
                 f"{k['gx_gap_ms']} ms (0x351 {k['gap_0x351_ms']} ms)")
    rs = b.get("rs485")
    if rs:
        line += (f"\n{'':17s}RS485: {rs['bursts']} bursts, {rs['garbled']} garbled ({rs['collisions']} "
                 f"collisions, {rs['jammed']} jammed), {rs['frames_lost']} frames lost; CAN load "
                 f"{b['can_load_pct']}%; no-master windows "
                 f"{[w['ms'] for w in b['no_master_windows'] if w['from_ms'] > (b['first_master']['at_ms'] or 0)]}")
    for st in b["settings"] or ():
        line += (f"\n{'':17s}write @{st['write_ms']:g}: first BLOCK frame {st.get('first_block_frame_ms')} ms, "
                 f"broadcast done {st.get('broadcast_end_ms')} ms, every CONFIG page {st.get('all_config_pages_ms')} "
                 f"ms, block {st.get('block')}")
    for tool, r in sorted((rep.get("pc") or {}).items()):
        lat = r.get("lat_ms") or {}
        line += (f"\n{'':17s}PC {tool}: {r.get('requests')} requests, success {r.get('success')} "
                 f"{r.get('by_status')}, p50 {lat.get('p50')} max {lat.get('max')} ms"
                 + (f", {r['result']}" if r.get("result") not in (None, "ok", "stopped") else "")
                 + "".join(f"; {p[1]} @{p[0]:g} s" for p in r.get("phases", [])[-2:]))
    pb = rep.get("pc_bank")
    if pb:
        c, u = pb["collisions"], pb.get("update")
        line += (f"\n{'':17s}PC on the bus: line bank {pb['line_pct']['bank']}% PC {pb['line_pct']['pc']}%, "
                 f"collisions bank/PC {c['bank_vs_pc']}, PC/pack answers {c['pc_vs_modbus']}; "
                 + ", ".join(f"{n} {d['success']} ({d['late']} late, failures after gaps "
                             f"{[f['gap_ms'] for f in d['failures'][:4]]} ms)" for n, d in pb["tools"].items()))
        if u:
            line += (f"\n{'':17s}update of {u['target']}: {u['result']}, WFG {u['wfg_ms']} ms, bank bursts "
                     f"meanwhile {u['bank_bursts_during']} {u['bank_senders_during']}, back "
                     f"{u.get('target_back_ms')} ms after WFG")
    ch = rep.get("chain")
    if ch:
        line += f"\n{'':17s}chain {ch['order']}: own-drive changes {ch['changes']}, cables {ch['plugged']}"
    for m in rep.get("modbus", []):
        w = m.get("words")
        if w and len(w) >= 0x20:
            line += (f"\n{'':17s}{m['node']}@{m['ms']:.0f}: role {w[0]} addr {w[1]} master {w[6]} online {w[7]} "
                     f"offline {w[8]} epoch {w[9] << 16 | w[10]} crc {w[11] << 16 | w[12]:08x} sys "
                     f"{w[13] << 16 | w[14]:08x} flags {w[15]:#x} write {w[16]} CVL {w[17]} CCL {w[18]} "
                     f"DCL {w[19]} SOC {w[20]} alarms {w[21]:#x} proto {w[0x21]} absorption {w[0x23]} "
                     f"days {w[0x22]} ccl-cap {w[0x29]}" + (f" limiter {w[0x2C]} A" if len(w) > 0x2C else "")
                     + f" link {w[0x17]:#x} errors {w[0x18]} collisions {w[0x19]}")
        elif "written" in m or "exception" in m:
            line += f"\n{'':17s}{m['node']}@{m['ms']:.0f}: {m}"
    return line


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--fw", required=True)
    ap.add_argument("--out", default="runs/bank")
    ap.add_argument("--protocol", default="sma")
    ap.add_argument("--only", default=None, help="comma-separated scenario names")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--seeds", default="1")
    ap.add_argument("--rs485", type=int, default=None, choices=RS485_BAUDS,
                    help="the RS485 bank's scenarios at this baud")
    ap.add_argument("--slots", type=int, default=0, help="RS485: the bank's slots (0 = 16)")
    ap.add_argument("--rs485-port", choices=["usart2", "uart4"], default="usart2",
                    help="RS485: the bank's port (uart4: the PC's bus, for --pc)")
    ap.add_argument("--rs485-model", choices=["cluster", "wire"], default=None,
                    help="RS485: the bus model (can_scenario's default: wire, echo off)")
    ap.add_argument("--rs485-layout", choices=["shared", "old"], default="shared",
                    help="RS485: the settings layout (shared: bank-rs485 ea1a98a+, the bank on UART4 "
                         "with Modbus; old: 031bc60)")
    ap.add_argument("--bootloader", default=None, help="the Seplos bootloader image for every board")
    ap.add_argument("--window-bootloader", default=None,
                    help="the boot-window bootloader for rs485-update-restart (tools/seplos_bl/patch.py)")
    ap.add_argument("--pc", action="append", default=[], metavar="SPEC[@MS]",
                    help="a PC tool in every scenario (can_scenario.py --pc)")
    ap.add_argument("--chain", action="store_true", help="the pack chain wired in every scenario")
    ap.add_argument("--chain-set", action="store_true", help="the chain's own scenarios")
    ap.add_argument("--quantum-us", type=int, default=None,
                    help="RS485: the hub's quantum (default: can_scenario's, a byte time)")
    a = ap.parse_args()
    a.fw = os.path.abspath(a.fw)
    a.out = os.path.abspath(a.out)
    a.seeds = [int(x) for x in a.seeds.split(",")]
    os.makedirs(a.out, exist_ok=True)
    sc = chain_scenarios() if a.chain_set else rs485_scenarios(a.rs485, a.window_bootloader) if a.rs485 \
        else scenarios()
    names = a.only.split(",") if a.only else list(sc)
    jobs = [(n, sc[n], seed) for n in names for seed in a.seeds]
    results = []
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for name, seed, rc, rep, out in ex.map(lambda j: run(j[0], j[1], a, j[2]), jobs):
            if rep is None:
                print(f"{name} s{seed}: FAILED (exit {rc}), see {out}.out", flush=True)
                continue
            results.append((name, seed, rep))
            print(summary(name, seed, rep), flush=True)
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump({f"{n}-s{s}": r["bank"] for n, s, r in results if "bank" in r}, f, indent=1)


if __name__ == "__main__":
    main()
