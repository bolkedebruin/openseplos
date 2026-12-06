#!/usr/bin/env python3
"""Lock-step CAN hub: several seplos_emu instances, scripted nodes and the
virtual Victron GX on one virtual CAN bus, on one bus timeline.

Why here and not in the emulator: seplos_emu models one board, its bxCAN
controllers included (emulator bxcan.py, can_hub_client.py). Everything
outside the board -- the cable, the other nodes, the GX -- lives in this
repo, as emu_bridge (the PC port) and venus/ (the GX) do. The two sides
share only the line protocol in can_hub_client.py.

Stepping. Bus time is in ns, in quanta of --quantum-us (default 1000). For
each quantum [T0, T1):
  1. every emulator node gets "run until T1" with the outcomes that became
     visible by T0, runs its firmware to T1 (its guest clock: the engine's
     instruction clock, the same for every node) and reports its transmit
     requests and aborts with their guest times;
  2. the hub serialises all requests of the quantum on the bus: a frame
     takes its bit-stuffed length at the bit rate, the frames pending when
     the bus goes idle arbitrate bit by bit (lower id wins; an extended
     frame loses to a standard frame with the same base id, a remote frame
     to a data frame), requests within one bit of a start of frame join it;
  3. the outcomes (sent, arbitration lost, errors, received frames, error
     counters) are delivered at the first boundary at or after the frame's
     end: a node sees them up to one quantum late, never early.
A WFE/WFI fast-forward can carry a node past T1; its next run then starts at
once. Nothing depends on wall time in --mode fast, so the same nodes and
actions give a byte-identical bus log. --mode realtime paces the quanta to
the wall clock (the GX's battery timeout is wall time).

The bus (CAN 2.0, ISO 11898-1 fault confinement):
  - a frame completes only if another node acknowledged it: an active node
    on the bus, in normal mode, not silent, not bus-off, at the bus's bit
    rate. Alone, a node gets acknowledge errors (TEC + 8, not above 128: an
    error-passive transmitter is not counted for those) and retries;
  - two nodes sending the same arbitration field with different data: the
    one sending recessive at the first differing bit sees a bit error; an
    error-active node destroys the frame with an error flag: every
    transmitter TEC + 8, receivers REC + 1, both retry (the two-masters
    hazard). An error-passive node only drops out; the other carries on.
    TEC > 255: bus-off; recovery after 128 x 11 recessive bits (ABOM, or
    after the firmware leaves init mode);
  - error-passive transmitters wait 8 more bit times (suspend transmission).
Identical frames from several nodes are one frame on the wire.

Partitions: `partition A,B C` splits the bus into segments that do not hear
each other (unnamed nodes form one more segment); `heal` joins them.

The bus log (--log, JSON lines, one per frame attempt or event):
  {"t": ns, "end": ns, "seg": n, "tx": [...], "id": .., "ext": .., "rtr": ..,
   "dlc": .., "data": .., "res": "ok"|"noack"|"collision", "rx": [...],
   "alst": [...], "bit": n, "datas": {...}, "tec": {...},
   "req": {node: when each contender requested its frame (an arbitration
           loser's request is for its own, other frame)}}
  {"t": ns, "ev": "join"|"leave"|"reset"|"kill"|"busoff"|"recover"|
   "passive"|"active"|"partition"|"heal"|"deaf", "node": ...}

Nodes:
  - emulator instances: seplos_emu ... --can-hub HOST:PORT --can-node NAME,
    started by the hub (--node NAME=CMD, can_scenario.py) or by hand
    (--expect NAME). A firmware reset re-executes the emulator: its guest
    clock restarts at 0, and the hub puts that 0 at the bus time of the
    reset. Killing and restarting a node happen at quantum boundaries.
  - scripted frames: `inject [NAME:]ID#DATA` (node "inj" by default), an
    active node that acknowledges like any other;
  - the virtual GX (--gx HOST:PORT, venus/can_tcp.py, --mode realtime
    only): its frames go on the bus, every frame on the bus goes to it, in
    the cansend line format (3 hex digits = standard, 8 = extended).

Usage:
    can_hub.py --listen 127.0.0.1:2950 --expect A,B [--mode fast|realtime]
               [--node NAME=CMD]... [--gx 127.0.0.1:2900] [--log bus.jsonl]
               [--script FILE] [--control PORT] [--duration-ms MS]
Script lines: "<bus ms> <command>", commands as on the control port:
    inject [NAME:]ID#DATA | partition A,B C,D | heal | kill NAME |
    restart NAME | reset NAME (its NRST pin) | stop |
    uart NAME HEX (bytes into the node's PC port, UART4: a Modbus request;
      its answer is logged as {"ev": "uart", "node": NAME, "data": HEX}) |
    mute SRC A,B (A's and B's firmware no longer get what SRC sends; their
      controllers still acknowledge it, as a filter would: e.g. the
      inverter heard by one pack only) | unmute SRC

The RS485 bus (--rs485-baud BAUD [--rs485-echo off], rs485_bus.py): the
boards started with --uart-bus (seplos_emu, can_hub_client UartBus) also
share a half-duplex multi-drop RS485 line, on the same quanta: a byte
takes 10 bits at the baud, a board's bytes go on the wire from the guest
time it handed them over, back to back; overlapping bytes of two senders
are garbage for every receiver, the senders' echo included; echo on by
default (off: a board does not hear its own bytes unless garbled); no ACK;
the line idle one byte time after the last byte. What a board's receiver
gets reaches it with the run of the quantum after the bytes' end
("ubus_rx", "ubus_idle"): keep --quantum-us at most a byte time (bank
link: one turn's last start is two bytes before the next turn's window,
whose board must have heard the first byte by then). Its own segments
and faults, apart from CAN's:
    rs485_partition A,B C,D | rs485_heal | rs485_cut NAME (one board on
    its own) | rs485_reconnect NAME | rs485_noise MS [SEG|NAME] (garbage on
    a segment's wire, default every segment) | rs485_stuck NAME MS (its
    transceiver drives garbage)
The bus log gets a line per burst (activity between idle lines):
  {"t": ns, "end": ns, "bus": "rs485", "seg": n (-1 with "cut": NAME),
   "tx": [senders], "data": hex (what a receiver got), "garbled": bool,
   "jam": [noise, stuck:NAME], "datas": {sender: hex} (garbled or several
   senders)}
and events "rs485_partition", "rs485_heal", "rs485_cut", "rs485_reconnect",
"rs485_noise", "rs485_stuck", "rs485_baud" (a board's UART at another
baud than the bus: logged, not modelled).

--rs485-model wire (rs485_bus.py, uart_line.py): every node at its own
baud (a board's from its UART, "ubaud"; a PC tool's from its link), the
line bit by bit (a wired AND, as the boards' automatic-direction
transceivers make it), each receiver decoding it at its own baud: a node at
another baud hears garbage. The model for the PC port's bus.

PC tools on the RS485 bus (--pc SPEC, pc_nodes.py; add_pc): batlog, a
BMS-Studio read burst, an UpdateBMS session (fake_updater.py's code), on
bus time; each reports its requests' success and latencies (status, and
the runner's report).

The pack chain (--chain A,B,C from the top, pack_chain.py; boards with
seplos_emu --chain): PD3-PD6 on the RJ45 wires between neighbours, a
board's pin changes reaching its neighbour a quantum later; commands
    chain_break A B | chain_plug A B (the cable between neighbours) |
    chain_noise A B MS [RATE_HZ [LO_MS HI_MS]] (random lows, 1-3 ms by default,
      on their pin-4 line)
and log events "chain" (a board's own drive on a chain pin), "chain_break",
"chain_plug". A killed board is an unpowered pack (--chain-unpowered
clamp|float: its pin 4).
"""

import argparse
import json
import os
import queue
import shlex
import socket
import subprocess
import sys
import threading
import time

import pack_chain
import rs485_bus

LEC_NONE, LEC_STUFF, LEC_FORM, LEC_ACK, LEC_BIT1, LEC_BIT0 = 0, 1, 2, 3, 4, 5
EFF = 0x80000000


# ------------------------------------------------------------- frames ----

class Frame:
    """The same fields and JSON form as the emulator's bxcan.Frame."""
    __slots__ = ("id", "ext", "rtr", "dlc", "data")

    def __init__(self, id, data=b"", ext=False, rtr=False, dlc=None):
        self.id = id & (0x1FFFFFFF if ext else 0x7FF)
        self.ext, self.rtr = bool(ext), bool(rtr)
        self.dlc = len(data) if dlc is None else dlc & 0xF
        n = min(self.dlc, 8)
        self.data = b"" if rtr else bytes(data[:n]).ljust(n, b"\0")

    @classmethod
    def from_json(cls, d):
        return cls(d["id"], bytes.fromhex(d.get("data", "")), ext=d.get("ext", False),
                   rtr=d.get("rtr", False), dlc=d.get("dlc"))

    def to_json(self):
        return {"id": self.id, "ext": self.ext, "rtr": self.rtr, "dlc": self.dlc,
                "data": self.data.hex()}

    def line(self):
        i = f"{self.id:08X}" if self.ext else f"{self.id:03X}"
        return f"{i}#R{self.dlc or ''}" if self.rtr else f"{i}#{self.data.hex()}"

    @classmethod
    def from_line(cls, s):
        i, _, d = s.strip().partition("#")
        ext = len(i) > 3
        if d[:1] in ("R", "r"):
            return cls(int(i, 16), ext=ext, rtr=True, dlc=int(d[1:], 16) if d[1:] else 0)
        return cls(int(i, 16), bytes.fromhex(d), ext=ext)

    def __repr__(self):
        return self.line()


def _bits(v, n):
    return [(v >> (n - 1 - i)) & 1 for i in range(n)]


def crc15(bits):
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def raw_bits(f):
    """Start of frame to the end of the CRC sequence, before stuffing."""
    if f.ext:
        b = [0] + _bits(f.id >> 18, 11) + [1, 1] + _bits(f.id & 0x3FFFF, 18) + [int(f.rtr), 0, 0]
    else:
        b = [0] + _bits(f.id, 11) + [int(f.rtr), 0, 0]
    b += _bits(f.dlc, 4)
    for byte in f.data:
        b += _bits(byte, 8)
    return b + _bits(crc15(b), 15)


def stuffed_index(bits):
    """For each raw bit its index in the stuffed stream; and the stuffed
    length (a complement bit after five equal bits)."""
    idx, out, run, last = [], 0, 0, None
    for b in bits:
        idx.append(out)
        out += 1
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out += 1            # the stuff bit
            last, run = 1 - b, 1
    return idx, out


def arb_end(f):
    """Raw index of the last bit of the arbitration field (the RTR bit)."""
    return 32 if f.ext else 12


def arb_key(f):
    if f.ext:
        return (f.id >> 18) << 21 | 1 << 20 | 1 << 19 | (f.id & 0x3FFFF) << 1 | int(f.rtr)
    return f.id << 21 | int(f.rtr) << 20


# The parts of a frame after the CRC: CRC delimiter, ACK slot, ACK
# delimiter, end of frame; between frames the intermission.
TAIL_BITS, IFS_BITS = 1 + 1 + 1 + 7, 3
ERROR_FLAGS_BITS, ERROR_DELIM_BITS, SUSPEND_BITS = 12, 8, 8   # flag + echo
RECOVERY_BITS = 128 * 11


# --------------------------------------------------------------- nodes ----

class Req:
    """One transmit request: an emulator mailbox, or a scripted frame."""
    __slots__ = ("mb", "seq", "t", "frame", "tgt", "bits", "abort", "event", "busy_until")

    def __init__(self, mb, seq, t, frame, tgt=False):
        self.mb, self.seq, self.t, self.frame, self.tgt = mb, seq, t, frame, tgt
        self.bits = None
        self.abort = False      # aborted while on the bus: no retry
        self.event = None       # the outcome event of the attempt on the bus
        self.busy_until = 0


class Node:
    kind = "virtual"

    def __init__(self, name, ack=True):
        self.name = name
        self.ack = ack
        self.alive = True
        self.offset = 0
        self.tec = self.rec = 0
        self.boff = False
        self.boff_at = None
        self.recover_at = None
        self.lec = LEC_NONE
        self.queue = {}             # key -> Req
        self.suspend_until = 0
        self.outbox = []            # [deliver_at, order, event]
        self.mode_base = "normal"
        self.modes = []             # [(bus ns, mode)] not yet folded into mode_base
        self.params = {"bit_ns": None, "silent": False, "loopback": False, "nart": False,
                       "txfp": False, "abom": True, "ttcm": False}
        self.err = None             # the error state to deliver, with lec_err / rose
        self.peeks = []
        self.uart_out = None        # hex for the PC port, sent with the next run
        self.ubus_rx = []           # RS485: [[t, hex]] and [t] for the next run
        self.ubus_idle = []

    # -- state at a time --------------------------------------------------
    def mode_at(self, t):
        m = self.mode_base
        for tt, mm in self.modes:
            if tt > t:
                break
            m = mm
        return m

    def next_normal(self, t):
        """Earliest time >= t in normal mode, or None."""
        if self.mode_at(t) == "normal":
            return t
        for tt, mm in self.modes:
            if tt > t and mm == "normal":
                return tt
        return None

    def passive(self):
        return self.tec > 127 or self.rec > 127

    def bit_ok(self, bit):
        b = self.params.get("bit_ns")
        return b is None or abs(b - bit) * 100 <= bit

    def on_bus(self, t, bit):
        return (self.alive and not self.boff and self.bit_ok(bit) and self.mode_at(t) == "normal"
                and not self.params.get("loopback"))

    def best(self, t_sof):
        """The request this node would send at t_sof (requested before it):
        by identifier, then mailbox (bxCAN TXFP=0); by request order (TXFP=1)."""
        rs = [r for r in self.queue.values() if r.t <= t_sof and r.busy_until <= t_sof]
        if not rs:
            return None
        if self.params.get("txfp"):
            return min(rs, key=lambda r: r.seq)
        return min(rs, key=lambda r: (arb_key(r.frame), r.mb if r.mb is not None else 0, r.seq))

    def earliest(self):
        rs = [max(r.t, r.busy_until) for r in self.queue.values()]
        return min(rs) if rs else None


class EmuNode(Node):
    kind = "emu"

    def __init__(self, name, conn, rf, hello):
        super().__init__(name)
        self.conn, self.rf, self.hello = conn, rf, hello
        self.proc = None
        self.first = True
        self.reset_pending = False
        self.overshoot_max = 0

    def send(self, obj):
        self.conn.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    def recv(self):
        line = self.rf.readline()
        return json.loads(line) if line else None

    def close(self):
        try:
            self.conn.close()
        except OSError:
            pass


class GxLink:
    """The virtual GX: venus/can_tcp.py over TCP, cansend lines both ways."""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.settimeout(None)
        self.inq = queue.Queue()
        self.lines_in = 0
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while True:
            try:
                d = self.sock.recv(4096)
            except OSError:
                return
            if not d:
                return
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    self.inq.put(Frame.from_line(line.decode()))
                    self.lines_in += 1
                except ValueError:
                    pass

    def send(self, frame):
        self.sock.sendall((frame.line() + "\n").encode())


# ----------------------------------------------------------------- hub ----

class Hub:
    def __init__(self, quantum_us=1000, bitrate=500_000, mode="fast", log_path=None,
                 listen="127.0.0.1:0", speed=1.0, quiet=False, rs485_baud=None, rs485_echo=True,
                 rs485_seed=0, rs485_model="cluster", rs485_flip=0.0):
        self.q = quantum_us * 1000
        self.rs485 = rs485_bus.Rs485Bus(rs485_baud, rs485_echo, rs485_seed, model=rs485_model,
                                        flip=rs485_flip) if rs485_baud else None
        self.power_back_ms = None   # after a flash cut (exit code 3): power on again (ms)
        self.pcs = {}               # PC tools on the RS485 bus (pc_nodes.PcNode)
        self.chain = None           # pack_chain.Chain (set_chain)
        self._qwarned = set()
        self.bit = 10 ** 9 // bitrate
        self.mode = mode
        self.speed = speed
        self.nodes = {}
        self.t = 0
        self.groups = None
        self.seg_free = {}
        self.actions = []           # (t, order, fn, text)
        self._order = 0
        self.specs = {}             # name -> (argv, env, cwd, log)
        self.logf = open(log_path, "w") if log_path else None
        self._logbuf = []
        self.quiet = quiet
        self.gx = None
        self.control = queue.Queue()
        self.stats = {"lag_ms_max": 0.0, "quanta": 0}
        self.stopped = False
        self.mute = {}              # sender -> receivers that do not hear it
        self.uart_cbs = []          # cb(hub, node, bus_ns, bytes) for UART4 answers
        host, _, port = listen.rpartition(":")
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host or "127.0.0.1", int(port)))
        self.srv.listen(16)
        self.addr = "%s:%d" % self.srv.getsockname()
        self.hellos = queue.Queue()
        threading.Thread(target=self._accept_loop, daemon=True).start()
        self._seq = 0

    def say(self, msg):
        if not self.quiet:
            print(f"[hub {self.t / 1e6:10.3f} ms] {msg}", file=sys.stderr, flush=True)

    # -- connections --------------------------------------------------------
    def _accept_loop(self):
        while True:
            try:
                conn, _ = self.srv.accept()
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            rf = conn.makefile("rb")
            try:
                conn.settimeout(30)
                hello = json.loads(rf.readline())
                conn.settimeout(None)
            except (OSError, ValueError):
                conn.close()
                continue
            self.hellos.put((conn, rf, hello))

    def _await_hello(self, name, timeout=300.0, reset=None):
        """Block until node `name` says hello (others are queued again)."""
        deadline = time.monotonic() + timeout
        other = []
        try:
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                try:
                    conn, rf, hello = self.hellos.get(timeout=min(left, 1.0))
                except queue.Empty:
                    spec = self.specs.get(name)
                    p = getattr(self.nodes.get(name), "proc", None) or (spec and spec.get("proc"))
                    if p is not None and p.poll() is not None:
                        return None     # the process died before connecting
                    continue
                if hello.get("node") == name and (reset is None or bool(hello.get("reset")) == reset):
                    return conn, rf, hello
                other.append((conn, rf, hello))
        finally:
            for o in other:
                self.hellos.put(o)

    def _join(self, conn, rf, hello, offset):
        name = hello["node"]
        n = EmuNode(name, conn, rf, hello)
        # A board that powers on `phase` after its start (can_hub_client
        # BoardClock): its guest time 0 is that much later.
        n.offset = offset + int(hello.get("phase", 0))
        n.mode_base = "sleep"       # bxCAN after reset
        old = self.nodes.get(name)
        if old is not None and old.alive:
            old.alive = False
            old.close()
        spec = self.specs.get(name)
        if spec and spec.get("proc"):
            n.proc = spec["proc"]
        self.nodes[name] = n
        clock = {k: hello[k] for k in ("skew_ppm", "phase") if hello.get(k)}
        if self.rs485 and hello.get("uart_bus"):
            self.rs485.join(name, n.offset)
            if self.rs485.model == "wire":
                self.rs485.set_baud(name, None, n.offset)    # until its UART reports one
            clock["uart_bus"] = hello["uart_bus"]
        if self.chain and hello.get("chain"):
            self.chain.join(name, n.offset)
            clock["chain"] = True
        self._event(n.offset, "join", name, **clock)
        self.say(f"{name}: pid {hello.get('pid')}")
        return n

    def expect(self, names, timeout=300.0):
        for name in names:
            got = self._await_hello(name, timeout)
            if got is None:
                raise SystemExit(f"node {name} did not connect")
            self._join(*got, offset=self.t)

    def spawn(self, name, argv, env=None, cwd=None, log=None):
        """Start an emulator node and wait for it (at the current boundary)."""
        cmd = list(argv) + ["--can-hub", self.addr, "--can-node", name]
        out = open(log, "ab") if log else subprocess.DEVNULL
        p = subprocess.Popen(cmd, env=env, cwd=cwd, stdout=out, stderr=subprocess.STDOUT)
        self.specs[name] = {"argv": list(argv), "env": env, "cwd": cwd, "log": log, "proc": p}
        got = self._await_hello(name)
        if got is None:
            raise SystemExit(f"node {name} did not start (see {log})")
        n = self._join(*got, offset=self.t)
        n.proc = p
        return n

    def add_pc(self, node):
        """A PC tool on the RS485 bus (pc_nodes.PcNode), from now."""
        if self.rs485 is None:
            raise SystemExit(f"{node.name}: a PC tool needs the RS485 bus (--rs485-baud)")
        self.pcs[node.name] = node
        self.rs485.join(node.name, self.t, baud=node.baud, echo=node.echo)
        self._event(self.t, "join", node.name, pc=node.what)
        self._check_quantum(node.name, node.baud, self.t)
        return node

    def _check_quantum(self, name, baud, t):
        """The RS485 bus needs a quantum of at most a byte time of every
        node's baud (rs485_bus.quantum_us): logged once per node when not."""
        if not baud or name in self._qwarned:
            return
        need = rs485_bus.quantum_us([baud])
        if need * 1000 < self.q:
            self._qwarned.add(name)
            self._event(t, "rs485_quantum", name, baud=baud, quantum_us=self.q // 1000, need_us=need)

    def set_chain(self, order, unpowered="clamp"):
        """The pack chain, packs from the top (pack_chain.py)."""
        self.chain = pack_chain.Chain(order, latency_ns=self.q, unpowered=unpowered)
        return self.chain

    def add_virtual(self, name, ack=True):
        n = Node(name, ack=ack)
        self.nodes[name] = n
        self._event(self.t, "join", name, virtual=True)
        return n

    def attach_gx(self, host, port):
        if self.mode != "realtime":
            raise SystemExit("the GX needs --mode realtime (its battery timeout is wall time)")
        self.gx = GxLink(host, port)
        n = self.add_virtual("gx")
        n.kind = "gx"
        return n

    # -- actions --------------------------------------------------------------
    def at(self, t_ms, what):
        """Schedule a command (control-port syntax, or a callable) at bus
        time t_ms; it runs at the first quantum boundary at or after it."""
        self._order += 1
        self.actions.append((int(t_ms * 1e6), self._order, what))
        self.actions.sort(key=lambda a: (a[0], a[1]))

    def command(self, text):
        """Run a command now (at a quantum boundary)."""
        w = shlex.split(text)
        if not w:
            return
        c, a = w[0], w[1:]
        if c == "inject":
            for spec in a:
                name, _, fl = spec.rpartition(":")
                self.inject(Frame.from_line(fl), name or "inj")
        elif c == "partition":
            self.partition([g.split(",") for g in a])
        elif c == "heal":
            self.partition(None)
        elif c == "kill":
            for name in a:
                self.kill(name)
        elif c == "restart":
            for name in a:
                self.restart(name)
        elif c == "reset":          # the node's reset pin (NRST): a system reset
            for name in a:
                n = self.nodes.get(name)
                if isinstance(n, EmuNode) and n.alive:
                    n.pin_reset = True
        elif c == "uart" and len(a) == 2:
            n = self.nodes.get(a[0])
            if isinstance(n, EmuNode) and n.alive:
                n.uart_out = (n.uart_out or "") + a[1]
                self._event(self.t, "uart_out", n.name, data=a[1])
        elif c == "mute" and len(a) == 2:
            self.mute[a[0]] = set(a[1].split(","))
            self._event(self.t, "mute", a[0], receivers=sorted(self.mute[a[0]]))
        elif c == "unmute" and a:
            self.mute.pop(a[0], None)
            self._event(self.t, "unmute", a[0])
        elif c.startswith("rs485_"):
            self.rs485_command(c, a)
        elif c in ("chain_break", "chain_plug") and len(a) == 2 and self.chain:
            self.chain.set_plugged(a[0], a[1], c == "chain_plug", self.t)
        elif c == "chain_noise" and len(a) >= 3 and self.chain:
            self.chain.noise(a[0], a[1], self.t, float(a[2]), *(float(x) for x in a[3:6]))
        elif c == "stop":
            self.stopped = True
        elif c == "status":
            self.say(self.status())
        else:
            self.say(f"unknown command {text!r}")

    def rs485_command(self, c, a):
        bus = self.rs485
        if bus is None:
            self.say(f"{c}: no RS485 bus (--rs485-baud)")
            return
        t = self.t
        if c == "rs485_partition":
            groups = [g.split(",") for g in a]
            bus.partition(t, groups)
            named = {x for g in groups for x in g}
            rest = sorted(set(bus.rx) - named)
            self._event(t, "rs485_partition", None,
                        groups=[sorted(g) for g in groups] + ([rest] if rest else []))
        elif c == "rs485_heal":
            bus.partition(t, None)
            self._event(t, "rs485_heal", None)
        elif c in ("rs485_cut", "rs485_reconnect") and a:
            for name in a:
                bus.cut(t, name, on=c == "rs485_cut")
                self._event(t, c, name)
        elif c == "rs485_noise" and a:
            ms = float(a[0])
            segs = bus.segments_now(t, [n for n, r in bus.rx.items() if r.alive] or list(bus.rx))
            if len(a) > 1:
                want = a[1]
                if want.isdigit():
                    segs = {k: v for k, v in segs.items() if k == int(want)}
                else:
                    k = bus.segment(want, t)
                    segs = {k: segs.get(k, [want])}
            for k, members in segs.items():
                bus.noise(t, ms, members[0])
                self._event(t, "rs485_noise", None, ms=ms, segment=k if isinstance(k, int) else -1,
                            boards=members)
        elif c == "rs485_stuck" and len(a) == 2:
            bus.stuck(t, float(a[1]), a[0])
            self._event(t, "rs485_stuck", a[0], ms=float(a[1]))
        else:
            self.say(f"unknown command {c} {' '.join(a)}")

    def inject(self, frame, name="inj", t=None):
        n = self.nodes.get(name) or self.add_virtual(name)
        self._seq += 1
        n.queue[("v", self._seq)] = Req(None, self._seq, self.t if t is None else t, frame)

    def partition(self, groups):
        if groups:
            named = {x for g in groups for x in g}
            rest = sorted(set(self.nodes) - named)
            self.groups = [sorted(g) for g in groups] + ([rest] if rest else [])
            self._event(self.t, "partition", None, groups=self.groups)
        else:
            self.groups = None
            self._event(self.t, "heal", None)
        free = max(self.seg_free.values(), default=0)
        self.seg_free = {k: free for k in range(len(self.groups or [0]))}

    def kill(self, name):
        n = self.nodes.get(name)
        if n is None or not n.alive:
            return
        p = getattr(n, "proc", None)
        if p is not None and p.poll() is None:
            p.kill()
            p.wait()
        self._leave(n, "kill")

    def restart(self, name):
        spec = self.specs.get(name)
        if spec is None:
            self.say(f"restart {name}: not started by the hub")
            return
        self.kill(name)
        self.spawn(name, spec["argv"], spec["env"], spec["cwd"], spec["log"])

    def _leave(self, n, why):
        n.alive = False
        n.queue.clear()
        if self.rs485:
            self.rs485.leave(n.name, self.t)
        if self.chain:
            self.chain.leave(n.name, self.t)
        n.ubus_rx, n.ubus_idle = [], []
        if isinstance(n, EmuNode):
            n.close()
        # A board whose emulator ended by itself with exit code 3 had its
        # power cut by a flash cut (seplos_emu --flash-cut): "cut", and with
        # power_back_ms it is powered on again that much later.
        p = getattr(n, "proc", None)
        if why == "leave" and p is not None:
            try:
                code = p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                code = None
            if code == 3:
                why = "cut"
                if self.power_back_ms is not None and n.name in self.specs:
                    self.at(self.t / 1e6 + self.power_back_ms, f"restart {n.name}")
        self._event(self.t, why, n.name)

    # -- the log ----------------------------------------------------------------
    def _event(self, t, ev, node, **kw):
        e = {"t": t, "ev": ev}
        if node is not None:
            e["node"] = node
        e.update(kw)
        self._logbuf.append(e)
        if ev not in ("join",) or not self.quiet:
            self.say(f"{ev} {node or ''} {json.dumps(kw, sort_keys=True) if kw else ''}")

    def _flush_log(self):
        if self._logbuf and self.logf:
            self._logbuf.sort(key=lambda e: (e["t"], e.get("seg", -1), "ev" in e))
            for e in self._logbuf:
                self.logf.write(json.dumps(e, sort_keys=True, separators=(",", ":")) + "\n")
            self.logf.flush()
        self._logbuf = []

    def status(self):
        parts = []
        for n in sorted(self.nodes.values(), key=lambda n: n.name):
            parts.append(f"{n.name}:{'up' if n.alive else 'down'} tec={n.tec} rec={n.rec}"
                         f"{' BUSOFF' if n.boff else ''} q={len(n.queue)}")
        if self.rs485:
            parts.append(f"rs485 {self.rs485.stats}")
        for name, pc in sorted(self.pcs.items()):
            r = pc.report()
            parts.append(f"{name}: {r.get('requests', '-')} requests, success {r.get('success')}, "
                         f"{r.get('result') or 'running'}")
        return " | ".join(parts)

    # -- stepping ---------------------------------------------------------------
    def run(self, duration_ms=None):
        end = None if duration_ms is None else int(duration_ms * 1e6)
        self._wall0 = time.monotonic()
        while not self.stopped and (end is None or self.t < end):
            self.step()
        self.finish()

    def finish(self):
        for pc in self.pcs.values():
            pc.stop()
        for n in self.nodes.values():
            if isinstance(n, EmuNode) and n.alive:
                try:
                    n.send({"t": "stop"})
                except OSError:
                    pass
                n.close()
        for n in self.nodes.values():
            p = getattr(n, "proc", None)
            if p is not None:
                try:
                    p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
        self._flush_log()
        if self.logf:
            self.logf.close()
            self.logf = None

    def step(self):
        T0, T1 = self.t, self.t + self.q
        while self.actions and self.actions[0][0] <= T0:
            _, _, what = self.actions.pop(0)
            what() if callable(what) else self.command(what)
        while not self.control.empty():
            self.command(self.control.get())
        if self.chain and self.chain.noises:
            self.chain.tick(T0, T1)
        while not self.hellos.empty():          # nodes started by hand
            conn, rf, hello = self.hellos.get()
            self._join(conn, rf, hello, offset=T0)
        if self.mode == "realtime":
            target = self._wall0 + T0 / 1e9 / self.speed
            now = time.monotonic()
            if target > now:
                time.sleep(target - now)
            else:
                self.stats["lag_ms_max"] = max(self.stats["lag_ms_max"], (now - target) * 1e3)
        emus = [n for n in self._sorted() if isinstance(n, EmuNode) and n.alive]
        for n in emus:
            self._send_run(n, T0, T1)
        for n in emus:
            self._collect(n, T0, T1)
        if self.rs485:
            for name, pc in sorted(self.pcs.items()):
                for t, data, baud in pc.advance(T0, T1):
                    self.rs485.add_tx(name, t, data, baud=baud)
                    self._check_quantum(name, baud, t)
                self.rs485.set_baud(name, pc.baud, T1)
            self._rs485_step(T1)
        if self.chain:
            self._logbuf.extend(self.chain.log)
            self.chain.log = []
        if self.gx:
            gx = self.nodes["gx"]
            while not self.gx.inq.empty():
                self._seq += 1
                gx.queue[("v", self._seq)] = Req(None, self._seq, T0, self.gx.inq.get())
        self._simulate(T0, T1)
        self._deliver_virtual(T1)
        self._fold_modes(T1)
        self._flush_log()
        self.stats["quanta"] += 1
        self.t = T1

    def _sorted(self):
        return [self.nodes[k] for k in sorted(self.nodes)]

    def _take_events(self, n, upto):
        """Outbox events visible at `upto`, merged per mailbox request."""
        due = [e for e in n.outbox if e[0] <= upto]
        n.outbox = [e for e in n.outbox if e[0] > upto]
        due.sort(key=lambda e: (e[0], e[1]))
        out, txi, err = [], {}, None
        for _, _, ev in due:
            k = ev["k"]
            if k == "tx":
                key = (ev["mb"], ev["seq"])
                if key in txi:
                    # The later attempt wins; ALST/TERR stay set (until the
                    # firmware clears RQCP), "ok" stays from the last attempt.
                    m = out[txi[key]]
                    alst, terr = m.get("alst") or ev.get("alst"), m.get("terr") or ev.get("terr")
                    m.update(ev)
                    if alst:
                        m["alst"] = True
                    if terr:
                        m["terr"] = True
                else:
                    txi[key] = len(out)
                    out.append(dict(ev))
            elif k == "err":
                if err is None:
                    err = dict(ev)
                else:
                    lec_err = err.get("lec_err") or ev.get("lec_err")
                    rose = sorted(set(err.get("rose", [])) | set(ev.get("rose", [])))
                    err = dict(ev, lec_err=lec_err, rose=rose)
            else:
                out.append(ev)
        if err is not None:
            out.append(err)
        return out

    def _send_run(self, n, T0, T1, offset=False):
        msg = {"t": "run", "until": T1, "events": self._take_events(n, T0)}
        if n.first or offset:
            msg["offset"] = n.offset
            n.first = False
        if n.peeks:
            msg["peek"] = [p[:2] for p in n.peeks]
        if getattr(n, "pin_reset", False):
            msg["reset"] = True
            n.pin_reset = False
        if n.uart_out:
            msg["uart"] = n.uart_out
            n.uart_out = None
        if n.ubus_rx:
            msg["ubus_rx"], n.ubus_rx = n.ubus_rx, []
        if n.ubus_idle:
            msg["ubus_idle"], n.ubus_idle = n.ubus_idle, []
        if self.chain:
            pins = self.chain.take(n.name, T1)
            if pins:
                msg["pins_in"] = pins
        n.send(msg)

    def _rs485_step(self, T):
        """Every board has run to T: what is final on the RS485 bus goes
        to the receivers with their next run, the bursts to the log."""
        out, log = self.rs485.finalize(T)
        for name, evs in out.items():
            pc = self.pcs.get(name)
            if pc is not None:
                for kind, x in evs:
                    if kind == "rx":
                        pc.deliver(x[-1][0], bytes(v for _, v in x))
                continue
            n = self.nodes.get(name)
            if n is None or not n.alive:
                continue
            for kind, x in evs:
                if kind == "rx":
                    n.ubus_rx.append([x[0][0], bytes(v for _, v in x).hex()])
                else:
                    n.ubus_idle.append(x)
        self._logbuf.extend(log)

    def peek(self, name, addr, length, at_ms, cb):
        """Read guest memory of a node at the end of the quantum that starts
        at the boundary at/after at_ms: cb(hub, name, bus_ns, bytes)."""
        def act():
            n = self.nodes.get(name)
            if n is not None and n.alive and isinstance(n, EmuNode):
                n.peeks.append([addr, length, cb])
        self.at(at_ms, act)

    def _collect(self, n, T0, T1):
        while True:
            try:
                msg = n.recv()
            except (OSError, ValueError):
                msg = None
            if msg is None:
                self._leave(n, "leave")
                return
            if msg["t"] == "done":
                self._absorb(n, msg, T0)
                if n.offset < T1:          # (not before its power-on phase)
                    n.overshoot_max = max(n.overshoot_max, msg["now"] + n.offset - T1)
                if n.peeks and "peek" in msg:
                    for (addr, length, cb), (_, hx) in zip(n.peeks, msg["peek"]):
                        cb(self, n.name, T1, bytes.fromhex(hx))
                    n.peeks = []
                if msg.get("uart"):
                    self._event(T1, "uart", n.name, data=msg["uart"])
                    for cb in self.uart_cbs:
                        cb(self, n.name, T1, bytes.fromhex(msg["uart"]))
                return
            if msg["t"] == "reset":
                at = n.offset + msg["at"]
                self._absorb(n, msg, T0)
                n.queue.clear()
                n.tec = n.rec = 0
                n.boff = False
                n.modes = [m for m in n.modes if m[0] < at] + [(at, "sleep")]
                n.outbox = []
                if self.rs485:
                    self.rs485.reset_node(n.name, at)
                    if self.rs485.model == "wire":
                        self.rs485.set_baud(n.name, None, at)    # its UART starts over
                n.ubus_rx, n.ubus_idle = [], []
                self._event(at, "reset", n.name, cause=msg.get("cause"))
                n.close()
                got = self._await_hello(n.name, reset=True)
                if got is None:
                    self._leave(n, "leave")
                    return
                n.conn, n.rf, n.hello = got
                n.offset = at
                if self.chain and got[2].get("chain"):
                    self.chain.join(n.name, at)                 # its pins start over
                self._send_run(n, T0, T1, offset=True)
                continue
            raise RuntimeError(f"node {n.name}: unexpected {msg!r}")

    def _absorb(self, n, msg, T0):
        off = n.offset
        n.params = {k: msg[k] for k in ("txfp", "nart", "abom", "silent", "loopback", "bit_ns", "ttcm")
                    if k in msg}
        if "rx_stats" in msg:
            n.rx_stats = msg["rx_stats"]
        if self.rs485:
            b = msg.get("ubaud")
            if "ubaud" in msg and self.rs485.model == "wire":
                self.rs485.set_baud(n.name, b, T0)              # before its bytes of this quantum
                self._event(T0, "rs485_baud", n.name, baud=b)
            if "ubaud" in msg:
                self._check_quantum(n.name, b, T0)
            for t, hx in msg.get("ubus", []):
                self.rs485.add_tx(n.name, t + off, bytes.fromhex(hx))
            if "ubus_drop" in msg:
                n.ubus_drop = msg["ubus_drop"]
            if "ubaud" in msg and self.rs485.model != "wire" and b \
                    and abs(b - self.rs485.baud) * 50 > self.rs485.baud:
                self._event(T0, "rs485_baud", n.name, baud=b, bus=self.rs485.baud)
        if self.chain and msg.get("pins"):
            self.chain.report(n.name, msg["pins"], off)
        if "lat" in msg:
            n.lat = msg["lat"]
        for t in msg.get("resets", []):
            n.queue.clear()
            n.tec = n.rec = 0
            n.boff = False
            self._event(t + off, "reset", n.name, cause="controller")
        for t, m in msg.get("modes", []):
            prev = n.mode_at(t + off)
            n.modes.append((t + off, m))
            n.modes.sort(key=lambda x: x[0])
            if prev != "normal" and m == "normal" and n.boff and not n.params.get("abom") \
                    and n.recover_at is None and t + off >= (n.boff_at or 0):
                n.recover_at = t + off + RECOVERY_BITS * self.bit
        for r in msg.get("tx", []):
            n.queue[(r["mb"],)] = Req(r["mb"], r["seq"], r["t"] + off, Frame.from_json(r), r.get("tgt"))
        for o in msg.get("ops", []):
            r = n.queue.get((o["mb"],))
            if r is None or r.seq != o["seq"]:
                continue
            if r.event is not None and r.busy_until > T0:
                r.abort = True              # on the bus: ends after this attempt
                if r.event.get("state") == "pending":
                    r.event["state"] = "empty"
                    n.queue.pop((o["mb"],), None)
            else:
                n.queue.pop((o["mb"],), None)   # withdrawn for this quantum
        live = {(mb, seq) for mb, seq in msg.get("pending", [])}
        for k, r in list(n.queue.items()):
            if (r.mb, r.seq) not in live and r.event is None:
                n.queue.pop(k)
        # A node in normal mode at another bit rate neither hears nor is heard.
        if msg.get("mode") == "normal":
            deaf = not n.bit_ok(self.bit)
            if deaf != getattr(n, "deaf", False):
                n.deaf = deaf
                self._event(T0, "deaf" if deaf else "hears", n.name, bit_ns=n.params.get("bit_ns"))

    def _fold_modes(self, upto):
        for n in self.nodes.values():
            keep = []
            for t, m in n.modes:
                if t <= upto:
                    n.mode_base = m
                else:
                    keep.append((t, m))
            n.modes = keep

    def _segments(self):
        live = [n for n in self._sorted()]
        if not self.groups:
            return [(0, live)]
        out = []
        for i, g in enumerate(self.groups):
            out.append((i, [self.nodes[x] for x in g if x in self.nodes]))
        named = {x for g in self.groups for x in g}
        extra = [n for n in live if n.name not in named]
        if extra:
            out[-1][1].extend(extra)
        return out

    # -- the bus ---------------------------------------------------------------
    def _simulate(self, T0, T1):
        for key, members in self._segments():
            self._sim_segment(key, members, T0, T1)

    def _recover(self, n, t):
        if n.boff and n.recover_at is not None and n.recover_at <= t:
            at = n.recover_at
            n.boff = False
            n.tec = n.rec = 0
            n.recover_at = None
            # Recovery counts 11 recessive bits with LEC = bit-dominant error.
            self._err(n, at, lec=LEC_BIT0, lec_err=True)
            self._event(at, "recover", n.name)

    def _start_time(self, n, t):
        """Earliest start of frame >= t for node n, or None."""
        if not n.alive or n.params.get("silent") or n.params.get("loopback") or not n.bit_ok(self.bit):
            return None
        e = n.earliest()
        if e is None:
            return None
        s = max(t, e, n.suspend_until)
        if n.boff:
            if n.recover_at is None:
                return None
            s = max(s, n.recover_at)
        for _ in range(8):
            s2 = n.next_normal(s)
            if s2 is None:
                return None
            if s2 == s:
                return s
            s = s2
        return s

    def _sim_segment(self, key, members, T0, T1):
        t = max(self.seg_free.get(key, 0), T0)
        bit = self.bit
        while t < T1:
            for n in members:
                self._recover(n, t)
            starts = [(s, n) for n in members if (s := self._start_time(n, t)) is not None]
            if not starts:
                break
            sof = min(s for s, _ in starts)
            if sof >= T1:
                break
            for n in members:
                self._recover(n, sof)
            cont = []
            for s, n in starts:
                if s < sof + bit:
                    r = n.best(sof + bit - 1)
                    if r is not None:
                        cont.append((n, r))
            if not cont:
                t = sof + bit
                continue
            t = self._attempt(key, members, cont, sof, T1)
            self.seg_free[key] = t
        self.seg_free[key] = max(self.seg_free.get(key, 0), t if t >= T1 else T1)

    def _frame_on_wire(self, n, r, sof):
        """The frame as sent: with TTCM and TGT, TIME replaces data bytes 6-7."""
        f = r.frame
        if r.tgt and n.params.get("ttcm") and f.dlc == 8 and not f.rtr:
            tm = ((sof - n.offset) // max(1, n.params.get("bit_ns") or self.bit)) & 0xFFFF
            f = Frame(f.id, f.data[:6] + bytes([tm >> 8, tm & 0xFF]), ext=f.ext, dlc=8)
        return f

    def _attempt(self, key, members, cont, sof, T1):
        """One start of frame: arbitration, then success, no acknowledge or
        a collision. Returns the time the bus is free again."""
        bit = self.bit
        wires = []
        for n, r in cont:
            f = self._frame_on_wire(n, r, sof)
            wires.append((n, r, f, raw_bits(f)))
        rem = list(wires)
        alst, pdrop = [], []
        err_u = None
        while len(rem) > 1:
            L = min(len(w[3]) for w in rem)
            u = next((i for i in range(L) if len({w[3][i] for w in rem}) > 1), None)
            if u is None:
                break
            ones = [w for w in rem if w[3][u]]
            zeros = [w for w in rem if not w[3][u]]
            arb = [w for w in ones if u <= arb_end(w[2])]
            biterr = [w for w in ones if u > arb_end(w[2])]
            alst += arb
            rem = [w for w in rem if w not in arb]
            if biterr:
                if any(not w[0].passive() for w in biterr):
                    err_u = u       # rem: everyone still sending at bit u
                    break
                pdrop += [(w, u) for w in biterr]
                rem = [w for w in rem if w not in biterr]
        busy = {w[0].name for w in wires}
        receivers = [m for m in members if m.name not in busy and m.on_bus(sof, bit)]
        receivers += [w[0] for w in alst if w[0].on_bus(sof, bit)]
        # Receivers whose firmware does not get the sender's frames (`mute`):
        # their controller still acknowledges them, as a filter would.
        deaf_to = set().union(*(self.mute.get(w[0].name, set()) for w in wires)) if self.mute else set()
        dropped = {w[0].name for w, _ in pdrop}
        f0 = rem[0][2]
        sidx, slen = stuffed_index(rem[0][3])
        entry = {"t": sof, "seg": key, "id": f0.id, "ext": f0.ext, "rtr": f0.rtr, "dlc": f0.dlc,
                 "data": f0.data.hex(), "req": {w[0].name: w[1].t for w in wires}}
        if alst:
            entry["alst"] = sorted(w[0].name for w in alst)

        # Arbitration losers: ALST, they retry (or end, NART).
        for w in alst:
            self._tx_result(w[0], w[1], sof, sof + bit, ok=False, alst=True, T1=T1)

        if err_u is not None:
            # An active error flag at bit err_u: the frame is destroyed.
            losers = rem
            end = sof + (sidx[err_u] + 1 + ERROR_FLAGS_BITS + ERROR_DELIM_BITS) * bit
            for w in losers:
                self._tx_error(w[0], LEC_BIT1, end)
                self._tx_result(w[0], w[1], sof, end, ok=False, terr=True, T1=T1)
            for w, u in pdrop:
                self._tx_error(w[0], LEC_BIT1, end)
                self._tx_result(w[0], w[1], sof, end, ok=False, terr=True, T1=T1)
            for m in receivers:
                if m.name not in dropped:
                    self._rx_error(m, end)
            entry.update(end=end, res="collision", bit=err_u,
                         tx=sorted(w[0].name for w in losers),
                         datas={w[0].name: w[2].data.hex() for w in losers},
                         tec={w[0].name: w[0].tec for w in losers})
            free = end + IFS_BITS * bit
            for w in losers + [x for x, _ in pdrop]:
                if w[0].passive():
                    w[0].suspend_until = max(w[0].suspend_until, free + SUSPEND_BITS * bit)
            self._logbuf.append(entry)
            return free

        # Passive nodes that saw a bit error and dropped out.
        tx_end_noack = sof + (slen + 2 + 6 + ERROR_DELIM_BITS) * bit
        for w, u in pdrop:
            self._tx_error(w[0], LEC_BIT1, sof + (sidx[u] + 1) * bit)
            self._tx_result(w[0], w[1], sof, sof + (sidx[u] + 1) * bit, ok=False, terr=True, T1=T1)
        txs = [w[0] for w in rem]
        ackers = [m for m in receivers if m.name not in dropped and not m.params.get("silent")
                  and (m.ack if m.kind != "emu" else True)]
        if ackers:
            end = sof + (slen + TAIL_BITS) * bit
            for w in rem:
                self._tx_ok(w[0], end)
                self._tx_result(w[0], w[1], sof, end, ok=True, T1=T1)
            rx = [m for m in receivers if m.name not in dropped]
            for m in rx:
                self._rx_ok(m, end)
                if m.name not in deaf_to:
                    self._deliver(m, f0, sof, end)
            entry.update(end=end, res="ok", tx=sorted(n.name for n in txs),
                         rx=sorted(m.name for m in rx))
            if pdrop:
                entry["dropped"] = sorted(dropped)
            free = end + IFS_BITS * bit
        else:
            end = tx_end_noack
            passive_tx = all(n.passive() for n in txs)
            for w in rem:
                self._tx_error(w[0], LEC_ACK, end, ack_error=True)
                self._tx_result(w[0], w[1], sof, end, ok=False, terr=True, T1=T1)
            for m in receivers:                 # silent listeners
                if m.name in dropped:
                    continue
                if passive_tx:                  # a passive error flag: frame valid
                    self._rx_ok(m, end)
                    self._deliver(m, f0, sof, end)
                else:
                    self._rx_error(m, end)
            entry.update(end=end, res="noack", tx=sorted(n.name for n in txs),
                         tec={n.name: n.tec for n in txs})
            free = end + IFS_BITS * bit
        for n in txs + [w[0] for w, _ in pdrop]:
            if n.passive():
                n.suspend_until = max(n.suspend_until, free + SUSPEND_BITS * bit)
        self._logbuf.append(entry)
        return free

    # -- outcomes ---------------------------------------------------------------
    def _push(self, n, at, ev):
        self._seq += 1
        n.outbox.append([at, self._seq, ev])

    def _tx_result(self, n, r, sof, end, ok, T1, alst=False, terr=False):
        """The outcome of one attempt of request r, visible at `end`."""
        r.busy_until = end + IFS_BITS * self.bit
        if n.kind != "emu":
            if ok:
                n.queue.pop(("v", r.seq), None)
            return
        nart = n.params.get("nart")
        done = ok or nart or r.abort
        ev = {"k": "tx", "mb": r.mb, "seq": r.seq, "state": "empty" if done else "pending",
              "ok": ok, "t": sof, "end": end}   # bus time: the node converts "t"
        if alst:
            ev["alst"] = True
        if terr:
            ev["terr"] = True
        if end > T1 and not alst:
            # On the bus at the boundary: the node sees the mailbox busy.
            self._push(n, sof, {"k": "tx", "mb": r.mb, "seq": r.seq, "state": "tx"})
            r.event = ev
        else:
            r.event = None
        self._push(n, end, ev)
        if done:
            n.queue.pop((r.mb,), None)

    def _deliver(self, m, f, sof, end):
        if m.kind == "emu":
            self._push(m, end, {"k": "rx", "t": sof, "end": end, **f.to_json()})
        elif m.kind == "gx":
            self._push(m, end, {"k": "rx", "frame": f})

    def _deliver_virtual(self, upto):
        for n in self._sorted():
            if n.kind == "emu":
                continue
            due = sorted((e for e in n.outbox if e[0] <= upto), key=lambda e: (e[0], e[1]))
            n.outbox = [e for e in n.outbox if e[0] > upto]
            if n.kind == "gx" and self.gx:
                for _, _, ev in due:
                    if ev["k"] == "rx":
                        try:
                            self.gx.send(ev["frame"])
                        except OSError as e:
                            self.say(f"GX link: {e}")
                            self.gx = None
                            break

    def _err(self, n, at, lec=None, lec_err=False, rose=()):
        if lec is not None:
            n.lec = lec
        if n.kind == "emu":
            self._push(n, at, {"k": "err", "tec": n.tec, "rec": n.rec, "boff": n.boff,
                               "lec": n.lec, "lec_err": lec_err, "rose": sorted(rose)})

    def _counters(self, n, at, before):
        ewg0, epv0, boff0 = before
        rose = set()
        ewg, epv = n.tec >= 96 or n.rec >= 96, n.tec > 127 or n.rec > 127
        if ewg and not ewg0:
            rose.add("ewg")
        if epv and not epv0:
            rose.add("epv")
            self._event(at, "passive", n.name, tec=n.tec, rec=n.rec)
        if epv0 and not epv:
            self._event(at, "active", n.name, tec=n.tec, rec=n.rec)
        if n.tec > 255 and not boff0:
            n.boff = True
            n.boff_at = at
            n.recover_at = at + RECOVERY_BITS * self.bit if n.params.get("abom", True) else None
            rose.add("boff")
            self._event(at, "busoff", n.name, tec=n.tec)
        return rose

    def _state(self, n):
        return (n.tec >= 96 or n.rec >= 96, n.tec > 127 or n.rec > 127, n.boff)

    def _tx_error(self, n, lec, at, ack_error=False):
        before = self._state(n)
        if not (ack_error and n.passive()):
            n.tec += 8
        self._err(n, at, lec=lec, lec_err=True, rose=self._counters(n, at, before))

    def _tx_ok(self, n, at):
        before, old = self._state(n), (n.tec, n.lec)
        n.tec = max(0, n.tec - 1)
        rose = self._counters(n, at, before)
        if (n.tec, LEC_NONE) != old:
            self._err(n, at, lec=LEC_NONE, rose=rose)

    def _rx_error(self, n, at):
        before = self._state(n)
        n.rec = min(255, n.rec + 1)
        self._err(n, at, lec=LEC_STUFF, lec_err=True, rose=self._counters(n, at, before))

    def _rx_ok(self, n, at):
        """A frame received without error: REC - 1, or back to 120 from
        error passive (ISO 11898-1 allows 119..127)."""
        before, old = self._state(n), (n.rec, n.lec)
        if 1 <= n.rec <= 127:
            n.rec -= 1
        elif n.rec > 127:
            n.rec = 120
        rose = self._counters(n, at, before)
        if (n.rec, LEC_NONE) != old:
            self._err(n, at, lec=LEC_NONE, rose=rose)


# ----------------------------------------------------------------- CLI ----

def control_server(hub, port):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(4)

    def serve(conn):
        f = conn.makefile("r")
        for line in f:
            hub.control.put(line.strip())
            if line.strip() == "status":
                time.sleep(0.2)
                conn.sendall((hub.status() + "\n").encode())
        conn.close()

    def loop():
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=serve, args=(conn,), daemon=True).start()
    threading.Thread(target=loop, daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--listen", default="127.0.0.1:2950")
    ap.add_argument("--expect", default="", help="emulator nodes started by hand: NAME,NAME")
    ap.add_argument("--node", action="append", default=[], metavar="NAME=CMD",
                    help="start an emulator node (CMD gets --can-hub/--can-node appended)")
    ap.add_argument("--cwd", default=None, help="working directory of --node commands")
    ap.add_argument("--virtual", default="", help="scripted nodes present from the start (they "
                    "acknowledge frames): NAME,NAME")
    ap.add_argument("--mode", choices=["fast", "realtime"], default="fast")
    ap.add_argument("--speed", type=float, default=1.0, help="realtime: guest seconds per wall second")
    ap.add_argument("--quantum-us", type=int, default=None,
                    help="default 1000; with an RS485 bus at most a byte time of its fastest node")
    ap.add_argument("--bitrate", type=int, default=500_000)
    ap.add_argument("--gx", default=None, metavar="HOST:PORT", help="venus/can_tcp.py (realtime)")
    ap.add_argument("--log", default=None, help="bus log, JSON lines")
    ap.add_argument("--script", default=None, help='lines "<bus ms> <command>"')
    ap.add_argument("--control", type=int, default=None, metavar="PORT")
    ap.add_argument("--duration-ms", type=float, default=None)
    ap.add_argument("--rs485-baud", type=int, default=None,
                    help="an RS485 bus for the boards started with --uart-bus (rs485_bus.py)")
    ap.add_argument("--rs485-model", choices=["cluster", "wire"], default="wire",
                    help="wire: every node at its own baud, the line bit by bit (uart_line.py)")
    ap.add_argument("--rs485-flip", type=float, default=0.0, metavar="P",
                    help="wire model: each receiver's bit samples flip with probability P")
    ap.add_argument("--pc", action="append", default=[], metavar="SPEC",
                    help="a PC tool on the RS485 bus (pc_nodes.make): batlog[:addr=0,..], "
                         "studio[:..], updater:image=FILE[,app_baud=115200,..]")
    ap.add_argument("--chain", default=None, metavar="A,B,C",
                    help="the pack chain, packs from the top (boards with seplos_emu --chain)")
    ap.add_argument("--chain-unpowered", choices=["clamp", "float", "isolated"], default="clamp")
    ap.add_argument("--rs485-echo", choices=["on", "off"], default=None,
                    help="off: a transceiver does not hear its own bytes")
    a = ap.parse_args()

    if a.quantum_us is None:
        import pc_nodes
        a.quantum_us = rs485_bus.quantum_us([a.rs485_baud] + [b for s in a.pc for b in pc_nodes.spec_bauds(s)]) \
            if a.rs485_baud else 1000
    hub = Hub(a.quantum_us, a.bitrate, a.mode, a.log, a.listen, a.speed,
              rs485_baud=a.rs485_baud,
              rs485_echo=(a.rs485_echo or "off") == "on",
              rs485_model=a.rs485_model,
              rs485_flip=a.rs485_flip)
    hub.say(f"listening on {hub.addr}, {a.mode}, quantum {a.quantum_us} us, {a.bitrate} bit/s")
    if a.chain:
        hub.set_chain(a.chain.split(","), a.chain_unpowered)
    if a.pc:
        import pc_nodes
        for spec in a.pc:
            hub.add_pc(pc_nodes.make(spec))
    for spec in a.node:
        name, _, cmd = spec.partition("=")
        hub.spawn(name, shlex.split(cmd), cwd=a.cwd, log=f"{name}.log")
    if a.expect:
        hub.expect([x for x in a.expect.split(",") if x])
    for name in filter(None, a.virtual.split(",")):
        hub.add_virtual(name)
    if a.gx:
        h, _, p = a.gx.rpartition(":")
        hub.attach_gx(h, int(p))
    if a.script:
        for line in open(a.script):
            w = line.strip().split(None, 1)
            if len(w) == 2 and not w[0].startswith("#"):
                hub.at(float(w[0]), w[1])
    if a.control:
        control_server(hub, a.control)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: setattr(hub, "stopped", True))
    signal.signal(signal.SIGINT, lambda *_: setattr(hub, "stopped", True))
    hub.run(a.duration_ms)
    hub.say(f"done: {hub.stats}")


if __name__ == "__main__":
    main()
