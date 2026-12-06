"""gpio_chain.ChainPins against RM0008 GPIO/EXTI behaviour, without the engine.

    python3 -m unittest test_gpio_chain -v
"""
import unittest
from collections import defaultdict

from gpio_chain import ChainPins, drive_of, resolve


class Regs:
    def __init__(self, **kw):
        self.regs = defaultdict(int, kw)


def board():
    gpio = Regs()
    gpio.regs[0x00] = 0x44444444            # CRL at reset: floating inputs
    exti, afio = Regs(), Regs()
    pends = []
    c = ChainPins(gpio, exti, afio, pends.append, now_ns=lambda: 1234)
    return c, gpio, exti, afio, pends


def set_pin(gpio, pin, cfg, odr=None):
    crl = gpio.regs[0x00] & ~(0xF << (4 * pin))
    gpio.regs[0x00] = crl | cfg << (4 * pin)
    if odr is not None:
        gpio.regs[0x0C] = (gpio.regs[0x0C] & ~(1 << pin)) | odr << pin


class Drives(unittest.TestCase):
    def test_drive_of(self):
        self.assertEqual(drive_of(0x4 << 12, 0, 3), "float")
        self.assertEqual(drive_of(0x8 << 12, 1 << 3, 3), "pu")
        self.assertEqual(drive_of(0x8 << 12, 0, 3), "pd")
        self.assertEqual(drive_of(0x3 << 16, 0, 4), "pp0")          # output 50 MHz push-pull
        self.assertEqual(drive_of(0x7 << 16, 1 << 4, 4), "od1")     # open drain, released
        self.assertEqual(drive_of(0xB << 16, 0, 4), "af")

    def test_resolve(self):
        self.assertEqual(resolve(["pu", "od0"]), (0, False))
        self.assertEqual(resolve(["pu", "od1"]), (1, False))
        self.assertEqual(resolve(["pp1", "od0"]), (0, True))        # contention: low wins
        self.assertEqual(resolve(["float", None]), (1, False))      # a floating line reads high
        self.assertEqual(resolve(["pd", "float"]), (0, False))
        self.assertEqual(resolve(["pu", "gnd"]), (0, False))
        self.assertEqual(resolve(["pu", "clamp"]), (0, False))


class Pins(unittest.TestCase):
    def test_power_on_report(self):
        c, *_ = board()
        self.assertEqual(c.report()["pins"], [[0, p, "float"] for p in (3, 4, 5, 6)])
        self.assertEqual(c.report(), {})

    def test_idr_from_wires(self):
        c, gpio, *_ = board()
        set_pin(gpio, 6, 0x8, 1)                # PD6 pull-up input
        c.on_write()
        self.assertEqual(c.idr(0) >> 6 & 1, 1)  # nothing on the wire
        c.schedule([[100, 6, "gnd"]])            # a pack above me: its ground
        self.assertIsNone(c.deliver(100))
        self.assertEqual(c.idr(0xFFFF) >> 6 & 1, 0)
        c.schedule([[200, 6, None]])             # the cable pulled
        c.deliver(200)
        self.assertEqual(c.idr(0) >> 6 & 1, 1)

    def test_own_writes_reported_with_time(self):
        c, gpio, *_ = board()
        c.report()
        set_pin(gpio, 4, 0x7, 0)                # PD4 open drain, low
        c.on_write()
        self.assertEqual(c.report(), {"pins": [[1234, 4, "od0"]]})
        c.on_write()                            # no change: nothing new
        self.assertEqual(c.report(), {})

    def test_pending_in_order_and_next(self):
        c, *_ = board()
        c.schedule([[300, 3, "od0"], [100, 3, "pu"]])
        self.assertEqual(c.deliver(50), 100)
        self.assertEqual(c.deliver(100), 300)
        self.assertEqual(c.ext[3], "pu")
        self.assertIsNone(c.deliver(300))
        self.assertEqual(c.ext[3], "od0")


class Exti(unittest.TestCase):
    def arm(self, afio, exti, line, rising=False, falling=True, imr=True):
        afio.regs[0x08 + 4 * (line // 4)] |= 3 << (4 * (line % 4))     # port D
        if rising:
            exti.regs[0x08] |= 1 << line
        if falling:
            exti.regs[0x0C] |= 1 << line
        if imr:
            exti.regs[0x00] |= 1 << line

    def test_falling_edge_pends_exti3(self):
        c, gpio, exti, afio, pends = board()
        set_pin(gpio, 3, 0x8, 1)                # PD3 pull-up
        c.on_write()
        self.arm(afio, exti, 3)
        c.schedule([[10, 3, "od0"], [5_000_010, 3, "od1"]])     # a 5 ms low pulse
        c.deliver(10)
        self.assertEqual(pends, [16 + 9])
        self.assertEqual(exti.regs[0x14], 1 << 3)
        c.deliver(5_000_010)                    # rising: not armed
        self.assertEqual(pends, [16 + 9])
        self.assertEqual(c.edges[3], 2)

    def test_not_mapped_to_port_d(self):
        c, gpio, exti, afio, pends = board()
        exti.regs[0x0C] = 1 << 4
        exti.regs[0x00] = 1 << 4                # EXTICR2 line 4 still port A
        c.schedule([[1, 4, "gnd"]])
        c.deliver(1)
        self.assertEqual(pends, [])
        self.assertEqual(exti.regs[0x14], 0)

    def test_own_write_makes_an_edge_too(self):
        c, gpio, exti, afio, pends = board()
        self.arm(afio, exti, 4)
        set_pin(gpio, 4, 0x7, 0)                # drive own PD4 low
        c.on_write()
        self.assertEqual(pends, [16 + 10])

    def test_pending_without_imr(self):
        c, gpio, exti, afio, pends = board()
        self.arm(afio, exti, 5, imr=False)
        c.schedule([[1, 5, "gnd"]])
        c.deliver(1)
        self.assertEqual(pends, [])
        self.assertEqual(exti.regs[0x14], 1 << 5)

    def test_exti9_5_for_pd6(self):
        c, gpio, exti, afio, pends = board()
        self.arm(afio, exti, 6)
        c.schedule([[1, 6, "gnd"]])
        c.deliver(1)
        self.assertEqual(pends, [16 + 23])


if __name__ == "__main__":
    unittest.main()


class ExtiLevels(unittest.TestCase):
    """The emulator's EXTI model (seplos_emu.EXTI) with the NVIC lines as
    levels (PR & IMR), driven by the chain's edges."""

    def setUp(self):
        from seplos_emu import EXTI
        self.levels = []
        self.exti = EXTI(set_level=lambda exc, high: self.levels.append((exc, high)))
        self.gpio = Regs()
        self.gpio.regs[0x00] = 0x44444444
        self.afio = Regs()
        self.c = ChainPins(self.gpio, self.exti, self.afio, lambda exc: self.fail("pulse"),
                           now_ns=lambda: 0)
        set_pin(self.gpio, 3, 0x8, 1)
        set_pin(self.gpio, 5, 0x8, 1)
        set_pin(self.gpio, 6, 0x8, 1)
        self.c.on_write()
        for line in (3, 5, 6):
            self.afio.regs[0x08 + 4 * (line // 4)] |= 3 << (4 * (line % 4))
        self.exti.write(0x0C, 4, 1 << 3 | 1 << 5 | 1 << 6)           # FTSR

    def test_line_follows_pr_and_imr(self):
        e = self.exti
        e.write(0x00, 4, 1 << 3)                                      # IMR line 3
        self.c.schedule([[10, 3, "od0"]])
        self.c.deliver(10)
        self.assertEqual(self.levels, [(16 + 9, True)])               # EXTI3 high
        self.assertEqual(self.c.irqs, 1)
        e.write(0x14, 4, 1 << 3)                                      # PR cleared
        self.assertEqual(self.levels, [(16 + 9, True), (16 + 9, False)])

    def test_pending_with_imr_clear_interrupts_when_unmasked(self):
        e = self.exti
        self.c.schedule([[10, 3, "od0"]])
        self.c.deliver(10)
        self.assertEqual(e.regs[0x14], 1 << 3)                        # pending, masked
        self.assertEqual(self.levels, [])
        e.write(0x00, 4, 1 << 3)
        self.assertEqual(self.levels, [(16 + 9, True)])

    def test_exti9_5_is_the_or_of_its_lines(self):
        e = self.exti
        e.write(0x00, 4, 1 << 5 | 1 << 6)
        self.c.schedule([[10, 5, "od0"], [20, 6, "od0"]])
        self.c.deliver(20)
        self.assertEqual(self.levels, [(16 + 23, True)])              # once
        e.write(0x14, 4, 1 << 5)
        self.assertEqual(self.levels, [(16 + 23, True)])              # line 6 still pending
        e.write(0x14, 4, 1 << 6)
        self.assertEqual(self.levels, [(16 + 23, True), (16 + 23, False)])

    def test_swier(self):
        e = self.exti
        e.write(0x10, 4, 1 << 0)                                      # masked: no PR
        self.assertEqual(e.regs[0x14], 0)
        e.write(0x10, 4, 0)
        e.write(0x00, 4, 1 << 0)
        e.write(0x10, 4, 1 << 0)
        self.assertEqual(self.levels, [(16 + 6, True)])               # EXTI0
        e.write(0x14, 4, 1 << 0)                                      # clears PR and SWIER
        self.assertEqual(e.regs[0x10], 0)
        self.assertEqual(self.levels[-1], (16 + 6, False))
