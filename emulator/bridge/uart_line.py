"""An RS485 line bit by bit, and a UART receiver on it at its own baud.

What a receiver makes of the bytes on the wire when they are not simply
its own baud's bytes one at a time: bytes at another baud (the Seplos
bootloader's 19200 against an application at 115200), and overlapping
transmissions.

The line. The Seplos boards' transceivers turn their driver on by
themselves (no DE pin): the common circuit drives only the 0 bits and
leaves the 1s to the bus bias, with the receiver off while its own driver
is on. So the line is a wired AND: it is 0 when any transmitter sends a 0
bit (a start bit, a data 0), else 1 (idle, data 1, stop). Two senders in the
same bit slot with the same bit agree; a 1 against a 0 loses, as on CAN.
A receiver does not hear its own 0 bits (echo off, the default): its line
is the others' AND, read as 1 while its own driver is on. With echo on (a
transceiver whose receiver stays on) it hears the whole line.

A byte is 8N1: a start bit 0, 8 data bits LSB first, a stop bit 1; its bit
k spans [s + k * 1e9 // baud, s + (k + 1) * 1e9 // baud) ns (integer, so a
run repeats exactly).

The receiver (STM32 USART, 16x oversampling, reduced to centre samples): a
falling edge of its line starts a frame; the start bit is sampled at half a
bit (a 1 there is a false start: back to idle); data bits at 1.5 .. 8.5
bits, the stop bit at 9.5. The byte is complete at the stop sample (RXNE);
a 0 there is a framing error (the byte is still delivered; FE). The next
frame needs a new falling edge after the stop sample. The IDLE line: a
whole frame (10 bits) of 1s after the end of the stop bit, with a byte
received since the last one (after a framing error, from when the line is
back at 1: a byte with FE sets RXNE too, so its IDLE follows).

Lock-step: a sample at time t is final once every transmission that starts
before t is known; `Receiver.run(T)` decodes what is final by T and keeps
its state for the next call.
"""

import bisect
import random

FRAME_BITS = 10           # 8N1
NS = 1_000_000_000


def edge(s, k, baud):
    """Start of bit k of a byte that starts at s (ns)."""
    return s + (k * NS) // baud


def bit_of(value, k):
    """Bit k of an 8N1 frame: 0 start, 1..8 data LSB first, 9 stop."""
    if k == 0:
        return 0
    if k <= 8:
        return (value >> (k - 1)) & 1
    return 1


class Drive:
    """One byte on the wire; `att` the board whose segment it is on (the
    sender, or the board a jam is attached to). `e` is the frame's end, or
    the moment the sender was cut off (the line is idle after it)."""
    __slots__ = ("s", "e", "baud", "value", "who", "att")

    def __init__(self, s, baud, value, who, att=None):
        self.s, self.baud, self.value, self.who = s, baud, value, who
        self.att = who if att is None else att
        self.e = edge(s, FRAME_BITS, baud)

    def bit_at(self, t):
        """Its bit at t, or None outside the byte."""
        if not self.s <= t < self.e:
            return None
        k = ((t - self.s) * self.baud) // NS
        while k > 0 and edge(self.s, k, self.baud) > t:
            k -= 1
        while k < FRAME_BITS - 1 and edge(self.s, k + 1, self.baud) <= t:
            k += 1
        return bit_of(self.value, k)

    def falls(self):
        """Times at which this byte starts driving a 0 (from 1 or idle)."""
        out, prev = [], 1
        for k in range(FRAME_BITS):
            b = bit_of(self.value, k)
            if b == 0 and prev == 1:
                out.append(edge(self.s, k, self.baud))
            prev = b
        return [c for c in out if c < self.e]

    def __repr__(self):
        return f"Drive({self.who} {self.value:02X} @{self.s} {self.baud})"


class Line:
    """The bytes on one segment's wire, sorted by start."""

    def __init__(self):
        self.drives = []
        self._starts = []
        self.max_ns = 0

    def add(self, d):
        i = bisect.bisect_right(self._starts, d.s)
        self.drives.insert(i, d)
        self._starts.insert(i, d.s)
        self.max_ns = max(self.max_ns, d.e - d.s)

    def overlapping(self, t0, t1):
        """Drives with some part in [t0, t1)."""
        i = bisect.bisect_left(self._starts, t0 - self.max_ns)
        j = bisect.bisect_left(self._starts, t1)
        return [d for d in self.drives[i:j] if d.e > t0]

    def drop_before(self, t):
        """Forget bytes that ended before t."""
        keep = [d for d in self.drives if d.e > t]
        self.drives = keep
        self._starts = [d.s for d in keep]


class Receiver:
    """A UART receiver at `baud` on a Line, as node `me` (module docs)."""

    def __init__(self, line, me, baud, echo=False, noise=0.0, seed=0, t=0, hears=None):
        self.line, self.me, self.baud, self.echo = line, me, baud, echo
        self.hears = hears      # hears(drive): on its segment (None: every drive)
        self.noise, self.seed = noise, seed
        self.x = t - 1          # look for a falling edge after this
        self.tf = None          # the start edge of the frame being received
        self.idle_from = None   # end of the last stop bit, while an IDLE is due
        self._fe_at = None      # a framing error's stop sample: the line is low
        self.fe = 0

    def level(self, t):
        own0 = other0 = False
        for d in self.line.overlapping(t, t + 1):
            if self.hears is not None and d.who != self.me and not self.hears(d):
                continue
            b = d.bit_at(t)
            if b == 0:
                if d.who == self.me:
                    own0 = True
                else:
                    other0 = True
        if self.echo:
            return 0 if own0 or other0 else 1
        return 0 if other0 and not own0 else 1

    def _sample(self, t):
        v = self.level(t)
        if self.noise and random.Random(f"{self.seed}:{self.me}:{t}").random() < self.noise:
            v ^= 1
        return v

    def _next_rise(self, after, upto):
        """The first time in [after, upto) this receiver's line is 1 (after
        a framing error), or None."""
        if self.level(after) == 1:
            return after
        cand = set()
        for d in self.line.overlapping(after, upto):
            for k in range(1, FRAME_BITS + 1):
                c = edge(d.s, k, d.baud)
                if after < c < upto:
                    cand.add(c)
            if after < d.e < upto:
                cand.add(d.e)
        for c in sorted(cand):
            if self.level(c) == 1:
                return c
        return None

    def _next_fall(self, after, upto):
        """The first falling edge of this receiver's line in (after, upto)."""
        cand = set()
        for d in self.line.overlapping(after, upto):
            if self.hears is not None and d.who != self.me and not self.hears(d):
                continue
            for c in d.falls():
                if after < c < upto:
                    cand.add(c)
            # Echo off: its own driver turning off is an edge if others are 0.
            if not self.echo and d.who == self.me:
                for k in range(1, FRAME_BITS):
                    c = edge(d.s, k, d.baud)
                    if after < c < upto and bit_of(d.value, k - 1) == 0 and bit_of(d.value, k) == 1:
                        cand.add(c)
                if after < d.e < upto:
                    cand.add(d.e)
        for c in sorted(cand):
            if self.level(c - 1) == 1 and self.level(c) == 0:
                return c
        return None

    def run(self, T):
        """Decodes what is final by T: [("rx", t, value, framing_error) |
        ("idle", t)], in time order."""
        out = []
        half = NS // (2 * self.baud)
        while True:
            if self.tf is None and self._fe_at is not None:
                up = self._next_rise(self._fe_at, T)
                if up is None:
                    return out                      # still low: not final yet
                self._fe_at, self.idle_from = None, up
            if self.tf is None:
                tf = self._next_fall(self.x, T)
                if self.idle_from is not None:
                    due = edge(self.idle_from, FRAME_BITS, self.baud)
                    if (tf is None or tf >= due) and due <= T:
                        out.append(("idle", due))
                        self.idle_from = None
                if tf is None:
                    self.x = max(self.x, T - 1)
                    return out
                self.tf = tf
            tf = self.tf
            samples = [tf + ((2 * i + 1) * NS) // (2 * self.baud) for i in range(FRAME_BITS)]
            if samples[0] >= T:
                return out
            if self._sample(samples[0]) == 1:        # a false start
                self.tf, self.x = None, samples[0]
                continue
            if samples[-1] >= T:
                return out                          # the rest is not final yet
            v = 0
            for i in range(8):
                v |= self._sample(samples[1 + i]) << i
            stop = self._sample(samples[-1])
            out.append(("rx", samples[-1], v, stop == 0))
            self.fe += stop == 0
            self.tf, self.x = None, samples[-1]
            if stop:
                self.idle_from = samples[-1] + half
            else:                                   # the line back at 1 first
                self.idle_from = None
                self._fe_at = samples[-1]


def decode(drives, me, baud, echo=False, upto=None):
    """Everything a receiver gets of these bytes (a test helper)."""
    line = Line()
    for d in drives:
        line.add(d)
    end = upto if upto is not None else max(d.e for d in drives) + 30 * NS // baud
    r = Receiver(line, me, baud, echo=echo)
    return r.run(end)
