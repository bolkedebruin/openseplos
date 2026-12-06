"""The RS485 bus of the lock-step hub (can_hub.py): a half-duplex
multi-drop line at one baud, for boards whose UART is on it (seplos_emu
--uart-bus, emulator can_hub_client.py UartBus), on the hub's quanta.

The wire:
  - a byte takes 10 bits (8N1) at the baud. A board's bytes go on the wire
    from the guest time it handed them over (the engine's UART sends
    instantly; the node stamps each DMA transfer's start), back to back: a
    board's later bytes wait for its earlier ones;
  - bytes of different senders that overlap in time garble each other: for
    every receiver, the senders' echo included, a cluster of overlapping
    bytes (connected in time) becomes round(span / byte) bytes of garbage
    spread over its span, the same for everyone (seeded by the cluster); a
    byte nobody overlaps
    arrives intact at its end. No arbitration, no ACK;
  - echo: each transceiver hears its own bytes (on by default). Without it a
    board does not receive its own bytes unless an overlap garbled them;
  - idle line: one byte time after the last byte a receiver got, when no
    byte starts within that time (a UART's IDLE flag needs a byte first).

Lock-step: once every board has run to T, every transmission that starts
before T is known, so a cluster that ends by T and an idle line due by T
are final; they go to the boards with the run that starts at T (up to one
quantum after the byte's end, never early). `finalize(T)` returns them
and the bus log's bursts (a burst: activity on a segment between idle
lines, final once its idle line is).

Faults (bus time ns, at quantum boundaries): `partition`/`heal` (segments
that do not hear each other, unnamed boards forming one more, as CAN's),
`cut` / `reconnect` (one board on its own: it hears only itself), `noise`
(garbage on a segment's wire), `stuck` (a board's transceiver driving
garbage), `leave` (a board killed: what it had not sent never goes out, a
byte on the wire is cut off: garbage), `reset_node` (a firmware reset: its
UART stops sending).

The wire model (`model="wire"`, uart_line.py): every node at its own baud
(`set_baud`; a PC tool's transfers carry theirs), and the line bit by bit:
auto-direction transceivers drive only the 0 bits, so overlapping
transmissions are a wired AND, and every receiver decodes the line with its
own UART at its own baud: a node at another baud hears garbage (a 19200
bootloader on a 115200 application's bytes), a collision gives what the
bits make of it, framing errors included. Echo off: a transceiver's
receiver is off while its own driver sends a 0, so a sender hears only the
others' 0s within its own 1s. The byte arrives at its stop bit's sample,
the idle line a frame of 1s after its stop bit. A receiver whose UART has
no baud yet hears nothing. Faults as above; noise and a stuck transceiver
drive random bytes at the bus baud.
"""

import bisect
import random

import uart_line

# A byte on the wire: [start, seq, end, sender, attach, value, jam, logged].
# `attach` is the board whose segment the byte is on (the sender itself, or
# the board a jam is attached to); `jam` bytes are garbage whatever happens.
S, SEQ, E, SND, ATT, VAL, JAM, LOG = range(8)
DRV = 8                 # the wire model: its uart_line.Drive


def quantum_us(bauds, cap_us=1000):
    """The hub's quantum for an RS485 bus whose nodes run at these bauds: at
    most one byte time (10 bits) of the fastest, so a node hears another's
    first byte before a byte time has passed (a listen-before-talk with two
    bytes of margin needs it: a longer quantum makes collisions the hardware
    would not have); 500 us at 19200, 80 us at 115200."""
    known = {19200: 500, 38400: 250, 57600: 170, 115200: 80}
    out = cap_us
    for b in bauds:
        if b:
            out = min(out, known.get(b, int(10 * 1e6 / b)))
    return out


class _Rx:
    """A receiver's state: what it has had, its idle line."""
    __slots__ = ("upto", "last_end", "idle_due", "alive")

    def __init__(self, t):
        self.upto = t           # every byte it hears that ends by this is done
        self.last_end = None    # the end of the last byte it got
        self.idle_due = False   # an idle line follows that byte
        self.alive = True


class Rs485Bus:
    def __init__(self, baud, echo=True, seed=0, model="cluster", flip=0.0):
        self.baud = baud
        self.byte_ns = round(10 * 1e9 / baud)
        self.echo = echo
        self.seed = seed
        if model not in ("cluster", "wire"):
            raise ValueError(f"RS485 model {model!r}")
        self.model = model
        self.flip = flip                # the wire model: P(a receiver's sample flips)
        self.bauds = {}                 # board -> its UART's baud (wire model)
        self.line = uart_line.Line()
        self.recv = {}                  # board -> uart_line.Receiver (wire model)
        self.history = [(0, None, frozenset())]     # (t, groups, cut boards)
        self.rx = {}                                # board -> _Rx
        self.free = {}                              # board -> its wire free at
        self.bytes = []                             # sorted by (start, seq)
        self.jams = []                              # dicts: name, attach, next, end
        self._seq = 0
        self._segc = {}                 # (board, t) -> segment, until the topology changes
        self._log_T = 0                 # the T of the last _log
        self._max_len = self.byte_ns    # the longest byte on the wire
        self.stats = {"bursts": 0, "garbled": 0, "bytes": 0, "busy_ns": 0}

    # -- boards ----------------------------------------------------------------
    def join(self, name, t, baud=None, echo=None):
        """A node on the bus from t; the wire model: its UART's baud and its
        transceiver's echo (default the bus's: the boards')."""
        self.rx[name] = _Rx(t)
        self.free[name] = t
        if baud is not None:
            self.bauds[name] = baud
        if self.model == "wire":
            self.recv[name] = uart_line.Receiver(
                self.line, name, self.bauds.get(name) or self.baud,
                echo=self.echo if echo is None else echo, noise=self.flip,
                seed=self.seed, t=t, hears=lambda d, n=name: self._hears(n, d))

    def set_baud(self, name, baud, t):
        """The board's UART at `baud` from t (None: not set up, hears
        nothing). The wire model only; the cluster model has one baud."""
        if self.bauds.get(name) == baud:
            return
        self.bauds[name] = baud
        r = self.recv.get(name)
        if r is not None and baud:
            r.baud, r.tf, r.idle_from, r._fe_at = baud, None, None, None   # a frame in progress is lost
            r.x = max(r.x, t - 1)

    def leave(self, name, t):
        """Killed at t: its bytes after t never go out, a byte on the wire
        at t is cut off; its stuck transceiver stops; it hears nothing."""
        self._stop_sending(name, t)
        for j in self.jams:
            if j["kind"] == "stuck" and j["attach"] == name:
                j["end"] = min(j["end"], t)
        if name in self.rx:
            self.rx[name].alive = False

    def reset_node(self, name, t):
        """A firmware reset at t: the UART stops sending (the receiver goes
        on: the new firmware gets the bus once its UART is armed)."""
        self._stop_sending(name, t)

    def _stop_sending(self, name, t):
        keep = []
        for b in self.bytes:
            if b[SND] == name and b[S] >= t:
                continue
            if b[SND] == name and b[S] < t < b[E]:
                b[JAM] = True
                if len(b) > DRV:
                    b[DRV].e = t        # the line goes idle where it stopped
            keep.append(b)
        self.bytes = keep
        if self.model == "wire":
            gone = [d for d in self.line.drives if d.who == name and d.s >= t]
            if gone:
                self.line.drives = [d for d in self.line.drives if not (d.who == name and d.s >= t)]
                self.line._starts = [d.s for d in self.line.drives]
        if name in self.free:
            self.free[name] = t

    def add_tx(self, name, t, data, baud=None):
        """A board hands bytes over at t: on the wire back to back from t,
        after its earlier ones (the wire model: at `baud`, else the board's,
        else the bus's)."""
        s = max(t, self.free.get(name, t))
        if self.model == "wire":
            baud = baud or self.bauds.get(name) or self.baud
            for v in data:
                d = uart_line.Drive(s, baud, v, name)
                self.line.add(d)
                self._add([s, 0, d.e, name, name, v, False, False, d])
                s = d.e
        else:
            for v in data:
                self._add([s, 0, s + self.byte_ns, name, name, v, False, False])
                s += self.byte_ns
        self.free[name] = s
        self.stats["bytes"] += len(data)

    def _seg(self, name, t):
        """segment(), cached: the topology only changes by _set, which
        clears the cache (a change may concern bytes already queued)."""
        k = (name, t)
        v = self._segc.get(k)
        if v is None:
            if len(self._segc) > 200_000:
                self._segc.clear()
            v = self._segc[k] = self.segment(name, t)
        return v

    def _add(self, b):
        self._max_len = max(self._max_len, b[E] - b[S])
        self._seq += 1
        b[SEQ] = self._seq
        bisect.insort(self.bytes, b, key=lambda x: (x[S], x[SEQ]))

    # -- topology ----------------------------------------------------------------
    def _set(self, t, groups=None, cut=None, keep_groups=False):
        self._segc.clear()
        _, g0, c0 = self.history[-1]
        g = g0 if keep_groups else groups
        self.history.append((t, g, frozenset(c0 if cut is None else cut)))

    def partition(self, t, groups):
        self._set(t, [frozenset(g) for g in groups] if groups else None,
                  cut=self.history[-1][2])

    def cut(self, t, name, on=True):
        c = set(self.history[-1][2])
        (c.add if on else c.discard)(name)
        self._set(t, cut=c, keep_groups=True)

    def state_at(self, t):
        i = bisect.bisect_right(self.history, t, key=lambda h: h[0]) - 1
        return self.history[max(0, i)]

    def segment(self, name, t, state=None):
        """The segment key of a board at t: ("cut", name), or the index of
        its group (unnamed boards: one more)."""
        _, groups, cut = state or self.state_at(t)
        if name in cut:
            return ("cut", name)
        if not groups:
            return 0
        for i, g in enumerate(groups):
            if name in g:
                return i
        return len(groups)

    def segments_now(self, t, boards):
        """{segment key: [boards]} at t, for the boards given."""
        st = self.state_at(t)
        out = {}
        for n in sorted(boards):
            out.setdefault(self.segment(n, t, st), []).append(n)
        return out

    # -- jams ------------------------------------------------------------------------
    def noise(self, t, ms, attach, label="noise"):
        """Garbage on the wire of `attach`'s segment from t for ms."""
        self.jams.append({"kind": "noise", "name": label, "attach": attach, "next": t,
                          "end": t + int(ms * 1e6)})

    def stuck(self, t, ms, name):
        """`name`'s transceiver drives garbage from t for ms."""
        self.jams.append({"kind": "stuck", "name": f"stuck:{name}", "attach": name, "next": t,
                          "end": t + int(ms * 1e6)})

    def _jam_bytes(self, T):
        for j in self.jams:
            if j["next"] >= j["end"] or j["next"] >= T:
                continue
            rng = random.Random(f"{self.seed}:{j['name']}:{j['next']}")
            while j["next"] < min(T, j["end"]):
                s = j["next"]
                v = rng.randrange(256)
                if self.model == "wire":
                    d = uart_line.Drive(s, self.baud, v, j["name"], att=j["attach"])
                    self.line.add(d)
                    self._add([s, 0, d.e, j["name"], j["attach"], v, True, False, d])
                    j["next"] = d.e
                else:
                    self._add([s, 0, s + self.byte_ns, j["name"], j["attach"], v, True, False])
                    j["next"] = s + self.byte_ns
        self.jams = [j for j in self.jams if j["next"] < j["end"]]

    # -- what arrives ------------------------------------------------------------
    @staticmethod
    def _clusters(bs):
        """Bytes sorted by start -> [[start, end, [bytes]]], overlapping ones joined."""
        out = []
        for b in bs:
            if out and b[S] < out[-1][1]:
                c = out[-1]
                c[1] = max(c[1], b[E])
                c[2].append(b)
            else:
                out.append([b[S], b[E], [b]])
        return out

    def _garbage(self, cl):
        cs, ce, members = cl
        n = max(1, round((ce - cs) / self.byte_ns))
        rng = random.Random(f"{self.seed}:{cs}:{ce}:" + ",".join(f"{b[SND]}/{b[S]}/{b[VAL]}" for b in members))
        # n bytes over the cluster's span: the last one ends with it.
        return [(cs + (i + 1) * (ce - cs) // n, rng.randrange(256)) for i in range(n)]

    def _wire_data(self, cl):
        """The wire model's log of a garbled cluster: the line as a
        listener at its first sender's baud decodes it."""
        drs = [b[DRV] for b in cl[2]]
        line = uart_line.Line()
        for d in drs:
            line.add(d)
        r = uart_line.Receiver(line, "~log", drs[0].baud, echo=True, t=cl[0])
        return [e[2] for e in r.run(cl[1] + 12 * uart_line.NS // drs[0].baud) if e[0] == "rx"]

    @staticmethod
    def _clean(cl):
        return len(cl[2]) == 1 and not cl[2][0][JAM]

    def _heard(self, cl, name):
        """What `name` receives of a final cluster: [(end, value)]."""
        if self._clean(cl):
            b = cl[2][0]
            if b[SND] == name and not self.echo:
                return []
            return [(b[E], b[VAL])]
        return self._garbage(cl)

    def _hears(self, name, d):
        """The wire model: does `name` hear this byte (its segment)?"""
        return self._seg(d.att, d.s) == self._seg(name, d.s)

    def _finalize_wire(self, T):
        out = {}
        for name, st in self.rx.items():
            r = self.recv.get(name)
            if not st.alive or r is None:
                continue
            if not self.bauds.get(name, self.baud):
                r.tf, r.idle_from, r._fe_at, r.x = None, None, None, T - 1   # no UART: hears nothing
                st.upto = T
                continue
            ev = []
            for e in r.run(T):
                if e[0] == "idle":
                    ev.append(("idle", e[1]))
                    continue
                self.stats["fe"] = self.stats.get("fe", 0) + e[3]
                if ev and ev[-1][0] == "rx":
                    ev[-1][1].append((e[1], e[2]))
                else:
                    ev.append(("rx", [(e[1], e[2])]))
            st.upto = r.x if r.tf is None else r.tf
            if ev:
                out[name] = ev
        return out

    def finalize(self, T):
        """Everything final by T: ({board: [("rx", [(end, value)]) |
        ("idle", t)]}, [bus log entries])."""
        self._jam_bytes(T)
        if self.model == "wire":
            k = bisect.bisect_left(self.bytes, T, key=lambda x: x[S])
            window = self.bytes[:k]
            out = self._finalize_wire(T)
            log = self._log(window, T, self._seg)
            upto = min((st.upto for st in self.rx.values() if st.alive), default=T)
            self.bytes = [b for b in self.bytes if not (b[LOG] and b[E] <= upto)]
            self.line.drop_before(min(upto, T) - self.line.max_ns)
            return out, log
        k = bisect.bisect_left(self.bytes, T, key=lambda x: x[S])
        window = self.bytes[:k]
        B = self.byte_ns
        seg = self._seg

        out = {}
        for name, st in self.rx.items():
            if not st.alive:
                continue
            cand = [b for b in window if b[E] > st.upto and seg(b[ATT], b[S]) == seg(name, b[S])]
            ev = []
            first_open = None
            for cl in self._clusters(cand):
                if cl[1] > T:
                    first_open = cl
                    break
                st.upto = max(st.upto, cl[1])
                items = self._heard(cl, name)
                if not items:
                    continue
                if st.idle_due and cl[0] >= st.last_end + B:
                    ev.append(("idle", st.last_end + B))
                    ev.append(("rx", list(items)))
                elif ev and ev[-1][0] == "rx":
                    ev[-1][1].extend(items)         # the same burst
                else:
                    ev.append(("rx", list(items)))
                st.last_end = items[-1][0]
                st.idle_due = True
            st.upto = max(st.upto, first_open[0] if first_open else T)
            if st.idle_due and st.last_end + B <= T and (first_open is None or first_open[0] >= st.last_end + B):
                ev.append(("idle", st.last_end + B))
                st.idle_due = False
            if ev:
                out[name] = ev
        log = self._log(window, T, seg)
        # Done with: logged, and every live receiver past it.
        upto = min((st.upto for st in self.rx.values() if st.alive), default=T)
        self.bytes = [b for b in self.bytes if not (b[LOG] and b[E] <= upto)]
        return out, log

    def _may_end(self, b):
        """Can a burst end with byte b: no byte on its segment runs past its
        end or starts within a byte time after it?"""
        e, B, key = b[E], self.byte_ns, self._seg(b[ATT], b[S])
        k = bisect.bisect_left(self.bytes, e, key=lambda x: x[S])
        for x in self.bytes[k:]:
            if x[S] >= e + B:
                break
            if self._seg(x[ATT], x[S]) == key:
                return False
        for x in reversed(self.bytes[max(0, k - 64):k]):
            if x[S] <= e - self._max_len:
                break
            if x is not b and x[E] > e and self._seg(x[ATT], x[S]) == key:
                return False
        return True

    def _log(self, window, T, seg):
        """The bursts of each segment that are final by T."""
        B = self.byte_ns
        # A burst becomes final once T passes its end + B: only if an
        # unlogged byte ends in (last T - B, T - B] can one have (a long
        # burst would otherwise be scanned again every quantum).
        lo, hi = self._log_T - B, T - B
        self._log_T = T
        i = bisect.bisect_left(window, lo - self._max_len, key=lambda x: x[S])
        j = bisect.bisect_right(window, hi, key=lambda x: x[S])
        if not any(not b[LOG] and lo < b[E] <= hi and self._may_end(b) for b in window[i:j]):
            return []
        groups = {}
        for b in window:
            if not b[LOG]:
                groups.setdefault(seg(b[ATT], b[S]), []).append(b)
        entries = []
        for key, bs in groups.items():
            cls = self._clusters(bs)
            i = 0
            while i < len(cls):
                j = i
                while j + 1 < len(cls) and cls[j + 1][0] < cls[j][1] + B:
                    j += 1
                end = cls[j][1]
                nxt = cls[j + 1][0] if j + 1 < len(cls) else None
                if end > T or (nxt is None and end + B > T):
                    break               # the burst may go on
                entries.append(self._entry(key, cls[i:j + 1]))
                for c in cls[i:j + 1]:
                    for b in c[2]:
                        b[LOG] = True
                i = j + 1
        return entries

    def _entry(self, key, cls):
        data, garbled, senders, jams, raw = [], False, set(), set(), {}
        for cl in cls:
            if self._clean(cl):
                data.append(cl[2][0][VAL])
            elif self.model == "wire":
                garbled = True
                data += self._wire_data(cl)
            else:
                garbled = True
                data += [v for _, v in self._garbage(cl)]
            for b in cl[2]:
                if b[SND] != b[ATT]:        # noise, a stuck transceiver
                    jams.add(b[SND])
                else:
                    senders.add(b[SND])
                    raw.setdefault(b[SND], []).append(b)
        e = {"t": cls[0][0], "end": cls[-1][1], "bus": "rs485",
             "seg": key if isinstance(key, int) else -1,
             "tx": sorted(senders), "data": bytes(data).hex(), "garbled": garbled}
        if not isinstance(key, int):
            e["cut"] = key[1]
        if jams:
            e["jam"] = sorted(jams)
        if garbled or len(raw) > 1:
            e["datas"] = {n: bytes(b[VAL] for b in sorted(bs, key=lambda x: x[S])).hex()
                          for n, bs in sorted(raw.items())}
        if self.model == "wire":
            bauds = {n: bs[0][DRV].baud for n, bs in raw.items()}
            if any(b != self.baud for b in bauds.values()):
                e["bauds"] = dict(sorted(bauds.items()))
        self.stats["bursts"] += 1
        self.stats["garbled"] += garbled
        self.stats["busy_ns"] += e["end"] - e["t"]
        return e
