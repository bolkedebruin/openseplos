"""seplos_emu's side of the lock-step CAN hub (`--can-hub HOST:PORT`).

The hub (bridge/can_hub.py) owns the bus: arbitration, the
acknowledge, collisions and error counters, partitions. This node runs its
firmware in quanta of guest time and stops at each boundary:

    hub  -> node  {"t": "run", "offset": ns, "until": ns, "events": [...]}
    node -> hub   {"t": "done", "now": ns, <bxcan report>}
    hub  -> node  {"t": "run", "until": ns, "events": [...]}  ...  {"t": "stop"}

JSON, one object per line, over TCP. The hub's times are bus time (ns);
this node's guest time 0 is bus time `offset`. The first message, after
{"t": "hello", "node": NAME, "reset": bool}, is the first "run": it carries
the offset. `events` are the hub's outcomes of the previous quantum
(bxcan.BxCan.apply: frames sent, arbitration lost, errors, frames received)
and apply at the start of this one; the report (bxcan.BxCan.take_report)
holds the requests, aborts, mode changes and error state of the quantum
that ended, with their guest times. A "run" may ask for guest memory,
"peek": [[addr, len], ...]; the "done" that ends that quantum carries it,
"peek": [[addr, hex], ...] (the scenario runner reads firmware state so).

A "run" may carry "uart": hex, bytes for the PC port (UART4, RS485 #1:
the Modbus slave at the pack address), pushed into its receive path at
the start of that quantum, followed by an idle line (as emu_bridge does
for the PC tool); while such an exchange is open, every "done" carries
the bytes the firmware sent on UART4 in that quantum, "uart": hex (the
scenario runner's Modbus reads and writes).

A "run" with "reset": true pulls the node's reset pin (NRST) at the start
of that quantum. A system reset (that, SYSRESETREQ, IWDG, WWDG) re-executes
the emulator, whose
guest clock starts again at 0: the node first sends {"t": "reset", "at": ns},
and the new process says hello with "reset": true; the hub then puts its
new guest time 0 at that bus time. Nothing else of the bus changes.

The quantum boundary is exact: a busy CPU's batch ends there, and a WFE/WFI
that sleeps stops there too (the engine's wake deadline, armed at every
boundary), so the outcomes of the last quantum -- frames received, frames
sent -- reach the controller, and pend its interrupts, at that guest time:
at most one quantum after the frame's end. An engine without the deadline
fast-forwards a sleep to the next timer event, up to ~33 ms past the
boundary for OpenSeplos (the report's "now"); the outcomes then arrive that
late.

Interrupt latency (the report's "lat"): for a frame whose arrival raises
the controller's RX0 line (FMPIE0 set, FIFO 0 empty) or whose completion
raises the TX line (TMEIE set, no RQCP pending), the bus time from the end
of the frame to the entry of the firmware's CAN2_RX0 / CAN2_TX handler,
in two parts: end of frame -> interrupt pended (the hub's delivery, at most
one quantum) and pended -> handler (the firmware: masked sections, other
handlers). Per kind: [count, max total, sum total, max pend, max firmware]
in ns.

The board's clock (BoardClock): its crystal can be off by `skew_ppm` and it
can power on `phase` after the bus time the hub gives it (--can-skew-ppm,
--can-phase-ms, or both drawn from --can-seed). Guest time is what the
firmware counts at its nominal 48 MHz; every time on the wire is bus time,
converted here: a crystal 50 ppm fast runs 1.00005 guest seconds per bus
second. 0 ppm and no phase (the default) convert nothing.

The RS485 bus (--uart-bus USART2|UART4, UartBus): that UART is on the
hub's multi-drop RS485 bus (can_hub.py, rs485_bus.py), which models the
wire: the byte timing at the baud, collisions, the echo, idle lines. The
engine's UART sends instantly (TXE and TC always 1; a memory-to-peripheral
DMA transfer runs completely when its channel is enabled, into a TX FIFO
without timestamps), so this node stamps the bytes itself: a write hook on
the TX DMA channel's CNDTR and CCR records the guest time of each transfer
start and its length, and after every batch the TX FIFO is popped and each
transfer's bytes get its time (bytes without a recorded transfer, the
batch's end). Every "done" carries them, "ubus": [[t_ns, hex], ...]
(node-relative bus ns, like the CAN report). The hub sends what the
board's receiver hears, "ubus_rx": [[t_ns, hex], ...] (t: the end of the
entry's first byte) and "ubus_idle": [t_ns, ...] (the line idle for a
byte after the last one), bus time; they arrive with the run of the
quantum after the bytes' end (the hub cannot know a byte before every
board has run past it), are pushed at that quantum's start in order, and
what follows an idle line keeps its distance to it, up to 1 ms (two
bursts never merge into one read). Bytes reach the firmware only while its receiver is
on (UE, RE) and its RX DMA channel armed (or RXNEIE without DMA); else
they are lost, as an overrun would lose them ("ubus_drop" counts them).
A polled receiver (on, neither) gets one byte per byte time at its baud,
the batch ending at each, and only while DR is empty (RXNE clear): a
polling loop that keeps up reads every byte, one that does not loses the
bytes that find DR full (an overrun; the engine sets no ORE).
The PC port's Modbus exchange ("uart") stays on UART4, or moves to USART2
(the LCD's Modbus slave, 0xE0) when the bus is UART4.

The pack chain (--chain, gpio_chain.ChainPins): PD3-PD6 on the wires to the
neighbouring packs. Every "done" carries the board's own pin drives that
changed, "pins": [[t_ns, pin, drive], ...] (node-relative bus ns; the first
one its power-on state at 0); the hub sends what the far end of each wire
does, "pins_in": [[t_ns, pin, drive or null], ...] (bus time, a quantum
after the neighbour's change), and the batch ends at each change so it
lands at its time: the pin's level, and an EXTI edge if one is armed.
"""

import json
import os
import random
import socket
import struct

import bxcan

SKEW_MAX_PPM = 50.0       # a board crystal: +-50 ppm over temperature and age
UART4_BASE = 0x40004C00   # the PC port (RS485 #1)
USART2_BASE = 0x40004400  # RS485 #2 (the LCD's bus)
UART_QUANTA = 200         # an exchange stays open this many quanta after its last byte
PHASE_MAX_MS = 1000.0     # power-on spread drawn by --can-seed

# The RS485 bus UARTs and their DMA channels (RM0008 13.3.7): (DMA base, channel).
UART_BUS = {
    "USART2": {"base": USART2_BASE, "tx_dma": (0x40020000, 7), "rx_dma": (0x40020000, 6)},
    "UART4": {"base": UART4_BASE, "tx_dma": (0x40020400, 5), "rx_dma": (0x40020400, 3)},
}
U_SR, U_DR, U_CR1, U_CR3 = 0x00, 0x04, 0x0C, 0x14
CR1_UE, CR1_RE, CR1_RXNEIE = 1 << 13, 1 << 2, 1 << 5
SR_RXNE = 1 << 5
CR3_DMAR = 1 << 6
DMA_EN = 1
IDLE_KEEP_NS = 1_000_000  # UartBus.schedule: the most of a gap after an idle line kept


def dma_channel_regs(base, ch):
    """CCR, CNDTR, CPAR of DMA channel `ch` (1-based)."""
    ccr = base + 0x08 + 20 * (ch - 1)
    return ccr, ccr + 4, ccr + 8


class UartBus:
    """A board UART on the hub's RS485 bus (module docs). `uc` the engine,
    `now_ns()` the node-relative bus time, `baud()` the baud the firmware
    set (or None)."""

    def __init__(self, uc, name, now_ns, baud=None):
        cfg = UART_BUS[name]
        self.uc, self.name, self.base = uc, name, cfg["base"]
        self.now_ns, self.baud_fn = now_ns, baud
        self.tx_ccr, self.tx_cndtr, _ = dma_channel_regs(*cfg["tx_dma"])
        self.rx_ccr, self.rx_cndtr, self.rx_cpar = dma_channel_regs(*cfg["rx_dma"])
        self._ccr = 0           # the TX channel's CCR as last written
        self._cnt = 0           # and its CNDTR
        self.writes = []        # [(t_ns, count)]: transfers started since the last collect
        self.tx = []            # [[t_ns, hex]] for the next "done"
        self.pending = []       # [[at_abs_ns, kind, data]] RX events not pushed yet, in order
        self._last = None       # (at_abs_ns, t_abs_ns, kind) of the last event scheduled
        self.dropped = 0
        self._dropped_rep = 0
        self.pushed = 0
        self._baud_rep = None

    def install(self):
        """The write hook on the TX DMA channel (its page is MMIO already:
        no cost for other stores)."""
        from unicorn import UC_HOOK_MEM_WRITE
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._dma_write, begin=self.tx_ccr, end=self.tx_cndtr + 3)

    def _dma_write(self, uc, access, addr, size, value, user_data):
        if addr == self.tx_cndtr:
            self._cnt = value & 0xFFFF
        elif addr == self.tx_ccr:
            if value & DMA_EN and not self._ccr & DMA_EN:
                self.writes.append((self.now_ns(), self._cnt))
            self._ccr = value

    # -- transmit ---------------------------------------------------------------
    def collect(self):
        """After a batch: what the firmware sent, each transfer's bytes at
        its start, the rest at now."""
        out = b""
        while True:
            d = self.uc.ctl_uart_tx_pop(self.base, 4096)
            if not d:
                break
            out += bytes(d)
        writes, self.writes = self.writes, []
        if not out:
            return
        i = 0
        for t, n in writes:
            if i >= len(out) or n <= 0:
                continue
            self.tx.append([t, out[i:i + n].hex()])
            i += n
        if i < len(out):
            self.tx.append([self.now_ns(), out[i:].hex()])

    def report(self):
        """For "done": the bytes sent, the baud when it changed, the bytes
        lost when that count changed."""
        r = {}
        if self.tx:
            r["ubus"], self.tx = self.tx, []
        if self.baud_fn is not None:
            b = self.baud_fn()
            b = round(b) if b else None
            if b != self._baud_rep:
                r["ubaud"] = self._baud_rep = b
        if self.dropped != self._dropped_rep:
            r["ubus_drop"] = self._dropped_rep = self.dropped
        return r

    # -- receive ----------------------------------------------------------------
    def schedule(self, rx, idle, now_abs):
        """A run's bytes and idle lines (bus ns): pushed from now on, in
        order; after an idle line the next event keeps its distance to it,
        up to IDLE_KEEP_NS (so the firmware takes the burst before the next
        one starts; a longer distance is not kept, or one late idle line
        would delay every burst after it)."""
        evs = [(t, 0, bytes.fromhex(h)) for t, h in rx] + [(t, 1, None) for t in idle]
        evs.sort(key=lambda e: (e[0], e[1]))
        for t, kind, data in evs:
            if self._last is None:
                at = now_abs
            else:
                last_at, last_t, last_kind = self._last
                keep = min(t - last_t, IDLE_KEEP_NS) if last_kind == 1 else 0
                at = max(now_abs, last_at + keep)
            self.pending.append([at, kind, data])
            self._last = (at, t, kind)

    def deliver(self, now_abs):
        """Pushes the events due; returns when the next one is (bus ns) or None."""
        while self.pending and self.pending[0][0] <= now_abs:
            at, kind, data = self.pending.pop(0)
            if kind == 0:
                if len(data) > 1 and self._polled():
                    self._push(data[:1])
                    self._requeue(at, data[1:])
                else:
                    self._push(data)
            else:
                self.uc.ctl_uart_set_idle(self.base)
        return self.pending[0][0] if self.pending else None

    def _polled(self):
        """A receiver that polls RXNE (on, no RX DMA, no RXNEIE)."""
        cr1 = self._reg(self.base + U_CR1)
        return (cr1 & (CR1_UE | CR1_RE) == CR1_UE | CR1_RE and not cr1 & CR1_RXNEIE
                and not self._reg(self.base + U_CR3) & CR3_DMAR)

    def _requeue(self, at, rest):
        """A polled receiver gets a byte per byte time (the batch ends at
        each, so a polling loop reads it before the next): the rest of an
        entry one byte time later, the events after it moved as far."""
        b = self.baud_fn() if self.baud_fn else None
        if not b:
            self.dropped += len(rest)
            return
        t = at + int(10e9 / b)
        self.pending.insert(0, [t, 0, rest])
        for ev in self.pending[1:]:
            if ev[0] >= t:
                break
            ev[0] = t

    def _reg(self, addr):
        return struct.unpack("<I", bytes(self.uc.mem_read(addr, 4)))[0]

    def rx_room(self):
        """How many bytes the receiver takes now: its RX DMA channel's
        count when armed; all (the FIFO) for an interrupt-driven receiver;
        for a polled one (no RXNEIE, no DMA) one byte while DR is empty
        (RXNE clear; else the byte is lost, an overrun); 0 with the
        receiver off or the DMA not armed (an overrun)."""
        cr1 = self._reg(self.base + U_CR1)
        if cr1 & (CR1_UE | CR1_RE) != CR1_UE | CR1_RE:
            return 0
        if self._reg(self.base + U_CR3) & CR3_DMAR:
            if self._reg(self.rx_ccr) & DMA_EN and self._reg(self.rx_cpar) == self.base + U_DR:
                return self._reg(self.rx_cndtr) & 0xFFFF
            return 0
        if cr1 & CR1_RXNEIE:
            return 4096
        return 0 if self._reg(self.base + U_SR) & SR_RXNE else 1

    def _push(self, data):
        n = min(len(data), self.rx_room())
        if n:
            self.uc.ctl_uart_rx_push(self.base, data[:n])
            self.pushed += n
        self.dropped += len(data) - n


class BoardClock:
    """A board's crystal against bus time. Integer arithmetic (ppb), so a
    run repeats exactly."""

    def __init__(self, skew_ppm=0.0, phase_ns=0):
        self.ppb = round(skew_ppm * 1000)
        self.skew_ppm = self.ppb / 1000
        self.phase_ns = int(phase_ns)

    @classmethod
    def from_seed(cls, seed, skew_ppm=None, phase_ms=None, phase_max_ms=PHASE_MAX_MS):
        """Skew uniform in +-50 ppm, power-on phase uniform in
        [0, phase_max_ms); a value given explicitly is kept."""
        rng = random.Random(seed)
        skew = rng.uniform(-SKEW_MAX_PPM, SKEW_MAX_PPM)
        phase = rng.uniform(0, phase_max_ms)
        return cls(skew if skew_ppm is None else skew_ppm,
                   round(1e6 * (phase if phase_ms is None else phase_ms)))

    def to_bus(self, guest_ns):
        """Guest ns since guest time 0 -> bus ns since that moment."""
        return guest_ns * 1_000_000_000 // (1_000_000_000 + self.ppb)

    def to_guest(self, bus_ns, ceil=False):
        n = bus_ns * (1_000_000_000 + self.ppb)
        return -(-n // 1_000_000_000) if ceil else n // 1_000_000_000

    def __repr__(self):
        return f"{self.skew_ppm:+.3f} ppm, phase {self.phase_ns / 1e6:.3f} ms"


class HubClient:
    def __init__(self, emu, addr, node, can, clock=None, uart_bus=None, uart_baud=None, chain=None):
        self.emu = emu
        self.node = node
        self.can = can
        self.clock = clock or BoardClock()
        self.chain = chain        # gpio_chain.ChainPins (--chain)
        if chain is not None:
            chain.now_ns = self.node_ns
        # The RS485 bus UART, and the port of the Modbus exchange ("uart").
        self.ubus = UartBus(emu.uc, uart_bus, self.node_ns, uart_baud) if uart_bus else None
        self.modbus_base = USART2_BASE if uart_bus == "UART4" else UART4_BASE
        host, _, port = addr.rpartition(":")
        self.sock = socket.create_connection((host or "127.0.0.1", int(port)))
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.rf = self.sock.makefile("rb")
        reset = os.environ.pop("SEPLOS_CAN_HUB_RESET", None) is not None
        # The power-on phase only at power-on: a reset keeps the bus time.
        hello = {"t": "hello", "node": node, "reset": reset, "pid": os.getpid(),
                 "cpu_hz": emu.cpu_freq, "skew_ppm": self.clock.skew_ppm,
                 "phase": 0 if reset else self.clock.phase_ns}
        if uart_bus:
            hello["uart_bus"] = uart_bus
        if chain is not None:
            hello["chain"] = True
        self._send(hello)
        self.until = None
        self.offset = 0
        self.peek = None
        if self.ubus:
            self.ubus.install()
        self.uart_open = 0        # quanta left in which the Modbus port's output is reported
        self.pin_reset = False
        self.stopped = False
        self.lat = {"rx": [0, 0, 0, 0, 0], "tx": [0, 0, 0, 0, 0]}
        self._wait = {"rx": None, "tx": None}              # end of the frame awaited
        self._hook_handlers()
        try:
            emu.uc.ctl_wake_deadline()
            self.deadline = True
        except Exception:             # an older engine or binding
            self.deadline = False
            import logging
            logging.getLogger("seplos_emu").warning(
                "CAN hub: the engine has no wake deadline: a sleeping board runs past the "
                "quantum boundary and gets its CAN interrupts late")
        can.bus = self
        msg = self._recv()
        self.offset = msg.get("offset", 0)
        self._run(msg)

    # -- wire ---------------------------------------------------------------
    def _send(self, obj):
        self.sock.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    def _recv(self):
        line = self.rf.readline()
        if not line:
            return {"t": "stop", "why": "hub closed the connection"}
        return json.loads(line)

    # -- interrupt latency ----------------------------------------------------
    def _hook_handlers(self):
        """Code hooks on the firmware's CAN TX and RX0 handlers (from its
        vector table), if they have their own (not the default handler)."""
        try:
            from unicorn import UC_HOOK_CODE
            irqs = {"tx": self.can.irqs[0], "rx": self.can.irqs[1]}
            # The application's table (after the 32 KB Seplos bootloader), if
            # there is one: initial SP in RAM, reset vector in flash.
            app = 0x08008000
            sp, rv = struct.unpack("<II", bytes(self.emu.uc.mem_read(app, 8)))
            base = app if 0x20000000 <= sp <= 0x20010000 and 0x08008000 <= rv < 0x08040000 \
                else self.emu.vtor
            vec = struct.unpack("<100I", bytes(self.emu.uc.mem_read(base, 4 * 100)))
        except Exception:
            return
        common = max(set(vec[16:]), key=vec[16:].count)     # the default handler
        for kind, exc in irqs.items():
            h = vec[exc] & ~1
            if vec[exc] and vec[exc] != common and 0x08000000 <= h < 0x08040000:
                self.emu.uc.hook_add(UC_HOOK_CODE, lambda uc, a, sz, ud, k=kind: self._entered(k),
                                     begin=h, end=h)

    def _entered(self, kind):
        w = self._wait[kind]
        if w is None:
            return
        self._wait[kind] = None
        end, pended = w
        now = self.offset + self.node_ns()
        st = self.lat[kind]
        st[0] += 1
        st[1] = max(st[1], now - end)
        st[2] += now - end
        st[3] = max(st[3], pended - end)
        st[4] = max(st[4], now - pended)

    def _apply(self, events):
        can = self.can
        for ev in events:
            k = ev["k"]
            if k == "rx" and "end" in ev and self._wait["rx"] is None:
                arm = bool(can.ier & bxcan.FMPIE0) and not can.fifo[0]
                n0 = len(can.fifo[0])
                can.apply([ev])
                if arm and len(can.fifo[0]) > n0:
                    self._wait["rx"] = (ev["end"], self.offset + self.node_ns())
            elif k == "tx" and ev.get("state") == "empty" and "end" in ev and self._wait["tx"] is None:
                rq = bxcan.RQCP | bxcan.RQCP << 8 | bxcan.RQCP << 16
                arm = bool(can.ier & bxcan.TMEIE) and not can.tsr_flags & rq
                can.apply([ev])
                if arm and can.tsr_flags & rq:
                    self._wait["tx"] = (ev["end"], self.offset + self.node_ns())
            else:
                can.apply([ev])

    # -- time ---------------------------------------------------------------
    def _cycles(self):
        return self.emu._engine_clock()

    def node_ns(self):
        """Now, in bus ns since this node's guest time 0."""
        return self.clock.to_bus(self._cycles() * 1_000_000_000 // self.emu.cpu_freq)

    def _report(self):
        """The controller's report with its guest times in bus time."""
        r = self.can.take_report()
        if self.clock.ppb:
            b = self.clock.to_bus
            for x in r["tx"] + r["ops"]:
                x["t"] = b(x["t"])
            r["modes"] = [[b(t), m] for t, m in r["modes"]]
            r["resets"] = [b(t) for t in r["resets"]]
        return r

    def _run(self, msg):
        if msg.get("t") != "run":
            self.stopped = True
            self.emu._quit = True
            return
        if "offset" in msg:
            self.offset = msg["offset"]
        until_guest = self.clock.to_guest(msg["until"] - self.offset, ceil=True)
        self.until = -(-until_guest * self.emu.cpu_freq // 1_000_000_000)   # in cycles, ceil
        self.peek = msg.get("peek")
        if msg.get("uart"):
            self.emu.uc.ctl_uart_rx_push(self.modbus_base, bytes.fromhex(msg["uart"]))
            self.emu.uc.ctl_uart_set_idle(self.modbus_base)
            self.uart_open = UART_QUANTA
        if self.ubus and (msg.get("ubus_rx") or msg.get("ubus_idle")):
            self.ubus.schedule(msg.get("ubus_rx", []), msg.get("ubus_idle", []),
                               self.offset + self.node_ns())
        if self.chain is not None and msg.get("pins_in"):
            self.chain.schedule(msg["pins_in"])
        if msg.get("reset"):
            self.pin_reset = True   # acted on before the next instruction
        events = msg.get("events") or []
        for ev in events:
            if "t" in ev:
                ev["t"] = self.clock.to_guest(ev["t"] - self.offset)
        if events:
            self._apply(events)

    # -- the run loop ---------------------------------------------------------
    def before_batch(self, batch):
        """Instructions for the next batch, so it ends at the quantum
        boundary; at the boundary first report and wait for the hub. None:
        the hub ended the run."""
        while not self.stopped:
            if self.pin_reset:
                self.pin_reset = False
                self.emu._system_reset(cause=type(self.emu.rcc).PINRSTF)   # re-executes
            if self.ubus:
                self.ubus.collect()     # after every batch: the bus UART's bytes
            if self._cycles() < self.until:
                break
            done = {"t": "done", "now": self.node_ns(), "lat": self.lat, **self._report()}
            if self.ubus:
                done.update(self.ubus.report())
            if self.chain is not None:
                done.update(self.chain.report())
            if self.uart_open:
                self.uart_open -= 1
                out = self.emu.uc.ctl_uart_tx_pop(self.modbus_base)
                if out:
                    done["uart"] = bytes(out).hex()
                    self.uart_open = UART_QUANTA
            if self.peek:
                done["peek"] = [[a, bytes(self.emu.uc.mem_read(a, n)).hex()] for a, n in self.peek]
            self._send(done)
            self._run(self._recv())
        if self.stopped:
            return None
        stop = self.until
        if self.ubus:
            # The bus's bytes and idle lines due now; the batch ends at the next.
            nxt = self.ubus.deliver(self.offset + self.node_ns())
            if nxt is not None:
                stop = min(stop, max(self._cycles() + 1, self._bus_to_cycles(nxt)))
        if self.chain is not None:
            # The far ends of the chain's wires that change now; the batch
            # ends at the next change.
            nxt = self.chain.deliver(self.offset + self.node_ns())
            if nxt is not None:
                stop = min(stop, max(self._cycles() + 1, self._bus_to_cycles(nxt)))
        if self.deadline:
            # A sleep (WFE/WFI) stops at the boundary: one-shot, so each batch.
            self.emu.uc.ctl_set_wake_deadline(stop)
        rem = stop - self._cycles()
        return max(1, min(batch, -(-rem // self.emu.CPI)))

    def _bus_to_cycles(self, t_abs):
        """A bus time (ns) as this node's guest cycles, rounded up."""
        g = self.clock.to_guest(t_abs - self.offset, ceil=True)
        return -(-g * self.emu.cpu_freq // 1_000_000_000)

    def reset(self, cause):
        """Before the system reset re-executes the emulator."""
        if self.stopped:
            return
        rep = self._report()
        if self.ubus:
            self.ubus.collect()
            rep.update(self.ubus.report())
        if self.chain is not None:
            rep.update(self.chain.report())
        try:
            self._send({"t": "reset", "at": self.node_ns(), "cause": cause, **rep})
        except OSError:
            pass
        os.environ["SEPLOS_CAN_HUB_RESET"] = "1"
        self.sock.close()
        self.stopped = True
