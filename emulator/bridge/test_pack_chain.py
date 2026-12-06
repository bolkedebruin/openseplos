"""pack_chain.Chain: the wires between neighbouring packs, without emulators.

    python3 -m unittest test_pack_chain -v
"""
import unittest

from pack_chain import Chain

MS = 1_000_000


def chain(n=3, **kw):
    c = Chain([chr(65 + i) for i in range(n)], latency_ns=MS, **kw)
    for x in c.order:
        c.join(x, 0)
    return c


def far(c, n):
    return {p: e for _, p, e in sorted(c.take(n))}


class Flags(unittest.TestCase):
    def test_power_on_state(self):
        c = chain()
        # No wire is the client's start (None): only the wires present are sent.
        self.assertEqual(far(c, "A"), {4: "float", 5: "gnd"})                      # top: a pack below
        self.assertEqual(far(c, "B"), {3: "float", 4: "float", 5: "gnd", 6: "gnd"})
        self.assertEqual(far(c, "C"), {3: "float", 6: "gnd"})                      # bottom

    def test_unpowered_keeps_flags_clamps_pin4(self):
        c = chain()
        for x in c.order:
            c.take(x)
        c.leave("B", 5 * MS)
        self.assertEqual(c.take("A"), [[5 * MS, 4, "clamp"]])
        self.assertEqual(c.take("C"), [[5 * MS, 3, "clamp"]])     # the flags stay (grounds)
        c.join("B", 9 * MS)
        self.assertEqual(c.take("A"), [[9 * MS, 4, "float"]])
        self.assertEqual(sorted(c.take("B")), [[9 * MS, 3, "float"], [9 * MS, 4, "float"],
                                               [9 * MS, 5, "gnd"], [9 * MS, 6, "gnd"]])

    def test_float_option(self):
        c = chain(unpowered="float")
        for x in c.order:
            c.take(x)
        c.leave("A", MS)
        self.assertEqual(c.take("B"), [])                         # float -> float: no change

    def test_isolated(self):
        c = chain(unpowered="isolated")
        for x in c.order:
            c.take(x)
        c.leave("B", MS)
        self.assertEqual(sorted(c.take("A")), [[MS, 4, None], [MS, 5, None]])
        self.assertEqual(sorted(c.take("C")), [[MS, 3, None], [MS, 6, None]])

    def test_break_and_plug(self):
        c = chain()
        for x in c.order:
            c.take(x)
        c.set_plugged("B", "C", False, 7 * MS)
        self.assertEqual(sorted(c.take("B")), [[7 * MS, 4, None], [7 * MS, 5, None]])
        self.assertEqual(sorted(c.take("C")), [[7 * MS, 3, None], [7 * MS, 6, None]])
        c.set_plugged("C", "B", True, 8 * MS)
        self.assertEqual(sorted(c.take("C")), [[8 * MS, 3, "float"], [8 * MS, 6, "gnd"]])
        with self.assertRaises(ValueError):
            c.set_plugged("A", "C", False, 0)


class Order(unittest.TestCase):
    def test_break_before_power_on(self):
        # Boards power on after a phase (A at 3 ms, B at 5 ms); the cable is
        # pulled at 0: neither ever sees the flags (bank-chain's repro).
        c = Chain(["A", "B"], latency_ns=MS)
        c.join("A", 3 * MS)
        c.join("B", 5 * MS)
        c.set_plugged("A", "B", False, 0)
        self.assertEqual(c.take("A", MS), [])                     # nothing before power-on
        self.assertEqual(far(c, "A"), {})
        self.assertEqual(far(c, "B"), {})

    def test_late_item_held_until_its_quantum(self):
        c = chain(2)
        for x in c.order:
            c.take(x)
        c.report("A", [[100, 4, "od0"]], offset=0)               # B sees it at MS + 100
        self.assertEqual(c.take("B", MS), [])                     # not in [.., MS)
        c.set_plugged("A", "B", False, MS)                        # pulled at MS: never arrives
        self.assertEqual(sorted(c.take("B", 2 * MS)), [[MS, 3, None], [MS, 6, None]])

    def test_change_before_the_break_still_arrives(self):
        c = chain(2)
        for x in c.order:
            c.take(x)
        c.report("A", [[100, 4, "od0"]], offset=0)
        self.assertEqual(c.take("B", 2 * MS), [[MS + 100, 3, "od0"]])
        c.set_plugged("A", "B", False, 2 * MS)
        self.assertEqual(sorted(c.take("B", 3 * MS)), [[2 * MS, 3, None], [2 * MS, 6, None]])


class Noise(unittest.TestCase):
    def test_glitches_on_both_ends(self):
        c = chain(3)
        for x in c.order:
            c.take(x)
        c.noise("A", "B", 0, 1000, rate_hz=20, seed=1)
        got = {"A": [], "B": [], "C": []}
        for k in range(1200):
            c.tick(k * MS, (k + 1) * MS)
            for n in got:
                got[n] += c.take(n, (k + 1) * MS)
        lows = [x for x in got["A"] if x[2] == "od0"]
        self.assertTrue(10 < len(lows) < 40, len(lows))            # about 20 in a second
        self.assertTrue(all(x[1] == 4 for x in got["A"]))          # A's pin 4, B's pin 3
        self.assertEqual([x[0] for x in got["A"]], [x[0] for x in got["B"]])
        self.assertEqual(got["C"], [])
        widths = [b[0] - a[0] for a, b in zip(got["A"][::2], got["A"][1::2])]
        self.assertTrue(all(MS <= w <= 3 * MS for w in widths), widths[:5])
        self.assertEqual(got["A"][-1][2], "float")                  # the line released at the end


class Pulses(unittest.TestCase):
    def test_pulse_reaches_the_pack_below_a_quantum_later(self):
        c = chain()
        for x in c.order:
            c.take(x)
        # A drives its PD4 low for 5 ms (C's master pulse), B's PD3 sees it.
        c.report("A", [[100, 4, "od0"], [100 + 5 * MS, 4, "od1"]], offset=10 * MS)
        got = c.take("B")
        self.assertEqual(got, [[10 * MS + 100 + MS, 3, "od0"], [15 * MS + 100 + MS, 3, "od1"]])
        self.assertEqual(got[1][0] - got[0][0], 5 * MS)            # the width is kept
        self.assertEqual(c.take("C"), [])
        self.assertEqual([e["drive"] for e in c.log], ["od0", "od1"])

    def test_pd3_goes_up(self):
        c = chain()
        for x in c.order:
            c.take(x)
        c.report("C", [[0, 3, "pp0"]], offset=0)
        self.assertEqual(c.take("B"), [[MS, 4, "pp0"]])

    def test_flag_pins_do_not_travel(self):
        c = chain()
        for x in c.order:
            c.take(x)
        c.report("B", [[0, 5, "pu"], [0, 6, "pu"]], offset=0)
        self.assertEqual(c.take("A") + c.take("C"), [])

    def test_no_report_without_change(self):
        c = chain()
        for x in c.order:
            c.take(x)
        c.report("A", [[0, 4, "float"]], offset=0)
        self.assertEqual(c.take("B"), [])
        self.assertEqual(c.log, [])


if __name__ == "__main__":
    unittest.main()
