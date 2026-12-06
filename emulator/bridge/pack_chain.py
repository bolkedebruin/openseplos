"""The pack chain's wires between neighbouring boards, for the hub
(can_hub.py --chain A,B,C; boards with seplos_emu --chain, emulator
gpio_chain.py).

Seplos 3.0 packs in parallel: the PC on the top pack's middle port, then a
straight RJ45 cable from each pack's right port to the next pack's middle
port. `order` lists the packs from the top. Between pack k and k+1 the cable
carries (the RS485 pins aside):
  - pin 3: k's ground -> k+1's PD6 ("a pack above me");
  - pin 6: k+1's ground -> k's PD5 ("a pack below me");
  - pin 4: k's PD4 <-> k+1's PD3, one line (C's address pulses).
The flags are grounds: they stay while a neighbour is unpowered (packs in
parallel share the battery negative). Pin 4 of an unpowered board is
"clamp" (pulled low through its protection diodes into a dead supply;
--chain-unpowered float: high impedance). --chain-unpowered isolated: an
unpowered pack's ground is not common either, so all its wires go. A
cable that is not plugged ("break") takes all three wires away.

Timing: a board reports its own pin drives with their guest times ("pins");
the far end of each wire sees a change one `latency` later (the hub's
quantum: a change inside quantum [T0, T1) reaches the neighbour inside
[T1, T2), so pulse widths are kept exactly). Plugging, pulling a cable,
powering a board off happen at a quantum boundary and reach both ends
there.

Each board's far ends go out with its runs, "pins_in": [[t, pin, drive or
None]] (gpio_chain.ChainPins.schedule), each one with the run of the
quantum it falls in (`take(n, T1)`): a change queued for later (a board's
power-on phase, a pin change landing in the next quantum) can still be
revised. A topology change at t (a cable, a board powered on or off) voids
whatever was queued after t for the pins it concerns. Line noise
(`noise`): random short lows on a cable's pin-4 line (each 1-3 ms, at a
rate per second, seeded), seen by both ends; a real change of the far end
during a glitch ends the glitch early. The log gets
{"ev": "chain", "node", "pin", "drive"} for each own-drive change of a
board and "chain_break" / "chain_plug" events.
"""

import random

PINS = (3, 4, 5, 6)


class Chain:
    def __init__(self, order, latency_ns, unpowered="clamp"):
        self.order = list(order)
        self.latency = latency_ns
        self.unpowered = unpowered
        self.plugged = {(a, b): True for a, b in zip(self.order, self.order[1:])}
        self.own = {n: {p: "float" for p in PINS} for n in self.order}
        self.alive = {n: False for n in self.order}
        self.on_at = {}                 # board -> its power-on time (nothing before)
        self.taken = {n: {p: None for p in PINS} for n in self.order}  # in force at the board
        self.queue = {n: {p: [] for p in PINS} for n in self.order}    # [(t, far end)] not sent
        self.noises = []                # dicts: upper, lower, end, next, rng, rate, lo, hi
        self.log = []

    # -- topology ---------------------------------------------------------------
    def above(self, n):
        i = self.order.index(n)
        return self.order[i - 1] if i > 0 and self.plugged[(self.order[i - 1], n)] else None

    def below(self, n):
        i = self.order.index(n)
        return self.order[i + 1] if i + 1 < len(self.order) and self.plugged[(n, self.order[i + 1])] \
            else None

    def far_end(self, n, pin):
        """What is on the other end of board n's pin now."""
        iso = self.unpowered == "isolated"
        if pin in (5, 6):
            other = self.above(n) if pin == 6 else self.below(n)
            return "gnd" if other and (self.alive[other] or not iso) else None
        other, opin = (self.above(n), 4) if pin == 3 else (self.below(n), 3)
        if other is None:
            return None
        if self.alive[other]:
            return self.own[other][opin]
        return None if iso else self.unpowered

    def _put(self, n, p, t, e):
        """The far end of n's pin p is e from t on: what was queued from t
        on was computed before this change and goes."""
        t = max(t, self.on_at.get(n, t))
        q = self.queue[n][p]
        q[:] = [x for x in q if x[0] < t]
        prev = q[-1][1] if q else self.taken[n][p]
        if e != prev:
            q.append((t, e))

    def _refresh(self, names, t):
        """Queue far-end changes of these boards at bus time t."""
        for n in names:
            if n is None or not self.alive[n]:
                continue
            for p in PINS:
                self._put(n, p, t, self.far_end(n, p))

    # -- the hub's events ---------------------------------------------------------
    def join(self, n, t):
        """Board n powers on (or restarts after a reset) at t: its pins are
        floating inputs, it is told every far end at once."""
        if n not in self.alive:
            return
        self.alive[n] = True
        self.on_at[n] = t
        self.own[n] = {p: "float" for p in PINS}
        self.taken[n] = {p: None for p in PINS}     # a new process: it gets the whole state
        self.queue[n] = {p: [] for p in PINS}
        self._refresh([n], t)
        self._refresh([self._nb(n, -1), self._nb(n, 1)], t)

    def leave(self, n, t):
        """Board n powered off (killed) at t."""
        if n not in self.alive or not self.alive[n]:
            return
        self.alive[n] = False
        self.queue[n] = {p: [] for p in PINS}
        self._refresh([self._nb(n, -1), self._nb(n, 1)], t)

    def report(self, n, changes, offset):
        """A board's own drives that changed: [[t, pin, drive]] (node time)."""
        if n not in self.alive:
            return
        for t, p, d in changes:
            tb = t + offset
            if self.own[n].get(p) == d:
                continue
            self.own[n][p] = d
            self.log.append({"t": tb, "ev": "chain", "node": n, "pin": p, "drive": d})
            nb, nbp = (self.above(n), 4) if p == 3 else (self.below(n), 3) if p == 4 else (None, 0)
            if nb is not None and self.alive[nb]:
                self._put(nb, nbp, tb + self.latency, self.far_end(nb, nbp))

    def set_plugged(self, a, b, plugged, t):
        key = (a, b) if (a, b) in self.plugged else (b, a)
        if key not in self.plugged:
            raise ValueError(f"{a} and {b} are not neighbours in the chain {self.order}")
        if self.plugged[key] == plugged:
            return
        self.plugged[key] = plugged
        self.log.append({"t": t, "ev": "chain_plug" if plugged else "chain_break", "node": key[0],
                         "below": key[1]})
        self._refresh(list(key), t)

    def noise(self, a, b, t, ms, rate_hz=20.0, lo_ms=1.0, hi_ms=3.0, seed=0):
        """Random lows on the pin-4 line between neighbours a and b, from t
        for ms: glitches of lo_ms..hi_ms at rate_hz on average."""
        key = (a, b) if (a, b) in self.plugged else (b, a)
        if key not in self.plugged:
            raise ValueError(f"{a} and {b} are not neighbours in the chain {self.order}")
        rng = random.Random(f"{seed}:{key}:{t}")
        self.noises.append({"upper": key[0], "lower": key[1], "end": t + int(ms * 1e6),
                            "next": t + int(rng.expovariate(rate_hz) * 1e9), "rng": rng,
                            "rate": rate_hz, "lo": lo_ms, "hi": hi_ms})
        self.log.append({"t": t, "ev": "chain_noise", "node": key[0], "below": key[1], "ms": ms,
                         "rate_hz": rate_hz})

    def tick(self, T0, T1):
        """Queue the glitches that start in [T0, T1) (before the boards'
        runs of that quantum)."""
        for z in self.noises:
            while z["next"] < min(T1, z["end"]):
                s = max(z["next"], T0)
                e = s + int(z["rng"].uniform(z["lo"], z["hi"]) * 1e6)
                if self.plugged[(z["upper"], z["lower"])]:
                    for n, p in ((z["upper"], 4), (z["lower"], 3)):
                        if self.alive[n]:
                            self._put(n, p, s, "od0")
                            self._put(n, p, e, self.far_end(n, p))
                z["next"] = e + int(z["rng"].expovariate(z["rate"]) * 1e9)
        self.noises = [z for z in self.noises if z["next"] < z["end"]]

    def take(self, n, upto=None):
        """Board n's far-end changes before `upto` (its next quantum's end;
        None: all), [[t, pin, far end]] in time order."""
        out = []
        for p, q in self.queue.get(n, {}).items():
            now = [x for x in q if upto is None or x[0] < upto]
            if now:
                q[:] = q[len(now):]
                self.taken[n][p] = now[-1][1]
                out += [[t, p, e] for t, e in now]
        return sorted(out, key=lambda x: (x[0], x[1]))

    def _nb(self, n, d):
        i = self.order.index(n) + d
        if not 0 <= i < len(self.order):
            return None
        a, b = (self.order[i], n) if d < 0 else (n, self.order[i])
        return self.order[i] if self.plugged[(a, b)] else None

    def state(self):
        return {"order": self.order, "plugged": {f"{a}-{b}": v for (a, b), v in self.plugged.items()},
                "own": self.own, "alive": self.alive}
