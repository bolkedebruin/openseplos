"""The pack chain's pins on a board (seplos_emu --chain, with --can-hub).

Seplos 3.0 packs in parallel are chained by straight RJ45 cables from one
pack's right port to the next pack's middle port (the PC on the top pack's
middle port). Besides RS485 (pins 1/2, 7/8) the cable carries, between pack
k (above) and pack k+1 (below):
  - pin 3: k's ground (its right port) to k+1's PD6: "a pack above me";
  - pin 6: k+1's ground (its middle port) to k's PD5: "a pack below me";
  - pin 4: k's PD4 and k+1's PD3, one line: C's address pulses (the master
    pulses PD4 low, each slave measures the width on PD3 with EXTI3 and
    passes n + 1 on through PD4, EXTI4: src/main.rs).

This module is the board's side: the levels its PD3-PD6 read, from its own
pin configuration and what the hub (bridge/pack_chain.py) says is
on the other end of each wire, and the edges they make on EXTI lines 3-6.
The hub relays each board's own pin drive to its neighbours.

A pin's drive (STM32F1 CRL: MODE, CNF; ODR selects pull-up/-down):
"float", "pu", "pd" (inputs), "pp0"/"pp1" (push-pull output),
"od0"/"od1" (open drain), "af" (alternate function: taken as push-pull
high); on the wire's far end also "gnd" (a ground pin), "clamp" (an
unpowered board's pin, pulled low through its protection diode) and None
(no wire: no cable, or a broken one).

A wire's level: 0 if any end drives low (pp0, od0, gnd, clamp), else 1 if
one drives high (pp1, af) or pulls up, else 0 if one pulls down, else 1 (a
floating line reads high). A push-pull high against a low end is
contention: counted, and the low end wins.

Edges: a change of a pin's level (its own write or the far end's) sets the
EXTI pending bit when AFIO EXTICR maps that line to port D and RTSR/FTSR
asks for the edge; the emulator's EXTI model drives the NVIC line (EXTI3,
EXTI4, EXTI9_5) as a level, PR & IMR (without one, the interrupt is
pended at the edge when IMR has it).
"""

PINS = (3, 4, 5, 6)
PORT_D = 3                                  # AFIO EXTICR's code for port D
EXTI_IRQ = {3: 9, 4: 10, 5: 23, 6: 23}     # EXTI3, EXTI4, EXTI9_5
EXTI_IMR, EXTI_RTSR, EXTI_FTSR, EXTI_PR = 0x00, 0x08, 0x0C, 0x14
GPIO_CRL, GPIO_ODR = 0x00, 0x0C
LOW = ("pp0", "od0", "gnd", "clamp")


def drive_of(crl, odr, pin):
    """A pin's own drive from CRL (pins 0-7) and ODR."""
    cfg = (crl >> (4 * pin)) & 0xF
    mode, cnf = cfg & 3, cfg >> 2
    v = (odr >> pin) & 1
    if mode == 0:
        if cnf == 2:
            return "pu" if v else "pd"
        return "float"                      # analog, floating, reserved
    if cnf & 2:
        return "af"
    return ("od" if cnf & 1 else "pp") + str(v)


def resolve(ends):
    """A wire's level and whether it has contention."""
    ends = [e for e in ends if e is not None]
    low = any(e in LOW for e in ends)
    high = any(e in ("pp1", "af") for e in ends)
    if low:
        return 0, high
    if high or "pu" in ends:
        return 1, False
    if "pd" in ends:
        return 0, False
    return 1, False


class ChainPins:
    """PD3-PD6 of one board. `gpio` the port D model (regs), `exti`/`afio`
    the EXTI and AFIO models (regs), `pend(exc)` the NVIC, `now_ns()` the
    node-relative bus time (set by the hub client)."""

    def __init__(self, gpio, exti, afio, pend, now_ns=None):
        self.gpio, self.exti, self.afio, self.pend = gpio, exti, afio, pend
        self.now_ns = now_ns or (lambda: 0)
        self.ext = {p: None for p in PINS}  # the far end of each wire
        self.own = {p: self._own(p) for p in PINS}
        self.level = {p: resolve([self.own[p]])[0] for p in PINS}
        # [[t, pin, drive]] for the hub; first the state at power-on (time 0).
        self.changes = [[0, p, self.own[p]] for p in PINS]
        self.reported = dict(self.own)
        self.pending = []                   # [[t_abs, pin, ext]] from the hub
        self.edges = {p: 0 for p in PINS}
        self.irqs = 0
        self.contention = 0

    def _own(self, p):
        return drive_of(self.gpio.regs[GPIO_CRL], self.gpio.regs[GPIO_ODR], p)

    # -- the GPIO model's hooks ----------------------------------------------
    def idr(self, idr):
        """Port D's IDR with PD3-PD6 read from their wires."""
        for p in PINS:
            idr = (idr & ~(1 << p)) | (self.level[p] << p)
        return idr

    def on_write(self):
        """After a write to a port D register."""
        t = None
        for p in PINS:
            d = self._own(p)
            if d != self.own[p]:
                self.own[p] = d
                if d != self.reported[p]:
                    t = self.now_ns() if t is None else t
                    self.changes.append([t, p, d])
                    self.reported[p] = d
        self._update()

    # -- the hub --------------------------------------------------------------
    def report(self):
        """For "done": the own drives that changed since the last report."""
        if not self.changes:
            return {}
        out, self.changes = self.changes, []
        return {"pins": out}

    def schedule(self, items):
        """[[t_abs, pin, ext]]: the far end of a wire changes at t."""
        self.pending.extend(items)
        self.pending.sort(key=lambda x: x[0])

    def deliver(self, now_abs):
        """Applies the changes due; returns when the next one is (or None)."""
        changed = False
        while self.pending and self.pending[0][0] <= now_abs:
            _, p, e = self.pending.pop(0)
            if self.ext.get(p, 0) != e:
                self.ext[p] = e
                changed = True
        if changed:
            self._update()
        return self.pending[0][0] if self.pending else None

    # -- levels and edges -------------------------------------------------------
    def _update(self):
        for p in PINS:
            lv, cont = resolve([self.own[p], self.ext[p]])
            self.contention += cont
            if lv != self.level[p]:
                self.level[p] = lv
                self.edges[p] += 1
                self._edge(p, lv)

    def _edge(self, line, rising):
        cr = self.afio.regs[0x08 + 4 * (line // 4)]
        if (cr >> (4 * (line % 4))) & 0xF != PORT_D:
            return
        if getattr(self.exti, "set_level", None) is not None:
            # The EXTI model drives the NVIC line (PR & IMR, a level).
            if self.exti.edge(line, rising):
                self.irqs += 1
            return
        trig = self.exti.regs[EXTI_RTSR if rising else EXTI_FTSR]
        if not (trig >> line) & 1:
            return
        self.exti.regs[EXTI_PR] |= 1 << line
        if (self.exti.regs[EXTI_IMR] >> line) & 1:
            self.irqs += 1
            self.pend(16 + EXTI_IRQ[line])

    def stats(self):
        return {"edges": dict(self.edges), "irqs": self.irqs, "contention": self.contention,
                "level": dict(self.level), "own": dict(self.own), "ext": dict(self.ext)}
