"""rs485_bus's wire model (model="wire", uart_line.py): every node at its
own baud, the line bit by bit, without emulators.

    python3 -m unittest test_rs485_wire -v
"""
import unittest

import rs485_bus
from uart_line import NS

MSG = bytes([0x01, 0x04, 0x10, 0x00, 0x00, 0x12, 0x71, 0x07])


def bus(baud=19200, echo=False, nodes="ABC", bauds=None):
    b = rs485_bus.Rs485Bus(baud, echo=echo, model="wire")
    for n in nodes:
        b.join(n, 0, baud=(bauds or {}).get(n, baud))
    return b


def run(b, until_ns, step_ns=None):
    """finalize every step (one quantum) up to until: {node: [(t, v)]},
    {node: [idle t]}, log."""
    rx, idle, log = {}, {}, []
    T = step_ns or until_ns
    while True:
        out, lg = b.finalize(T)
        log += lg
        for n, evs in out.items():
            for k, x in evs:
                if k == "rx":
                    rx.setdefault(n, []).extend(x)
                else:
                    idle.setdefault(n, []).append(x)
        if T >= until_ns:
            return rx, idle, log
        T = min(until_ns, T + (step_ns or until_ns))


def data(items):
    return bytes(v for _, v in items)


class Wire(unittest.TestCase):
    def test_clean_at_the_stop_sample_and_idle(self):
        b = bus()
        b.add_tx("A", 1000, MSG)
        rx, idle, log = run(b, 20 * 10**6)
        self.assertEqual(data(rx["B"]), MSG)
        self.assertEqual(data(rx["C"]), MSG)
        self.assertNotIn("A", rx)                               # no echo
        self.assertEqual(rx["B"][0][0], 1000 + 19 * NS // (2 * 19200))
        end = 1000 + len(MSG) * 10 * NS // 19200
        self.assertEqual(len(idle["B"]), 1)
        self.assertGreater(idle["B"][0], end)
        self.assertEqual([(e["tx"], e["data"], e["garbled"]) for e in log], [(["A"], MSG.hex(), False)])

    def test_echo_on(self):
        b = bus(echo=True)
        b.add_tx("A", 0, MSG)
        rx, _, _ = run(b, 20 * 10**6)
        self.assertEqual(data(rx["A"]), MSG)

    def test_another_baud_hears_garbage(self):
        b = bus(bauds={"A": 115200, "B": 19200, "C": 115200})
        b.add_tx("A", 0, MSG)
        rx, _, log = run(b, 20 * 10**6)
        self.assertEqual(data(rx["C"]), MSG)                    # same baud: clean
        self.assertNotEqual(data(rx.get("B", [])), MSG)         # 19200: garbage
        self.assertGreater(b.stats.get("fe", 0), 0)
        self.assertEqual(log[0]["bauds"], {"A": 115200})

    def test_a_tool_transfer_carries_its_baud(self):
        b = bus()
        b.add_tx("A", 0, MSG, baud=115200)                     # e.g. the updater at the app's speed
        rx, _, _ = run(b, 20 * 10**6)
        self.assertNotEqual(data(rx.get("B", [])), MSG)

    def test_collision_is_a_wired_and(self):
        b = bus()
        b.add_tx("A", 0, b"\x5A")
        b.add_tx("B", 0, b"\x0F")                               # same bit slots
        rx, _, log = run(b, 5 * 10**6)
        self.assertEqual(data(rx["C"]), bytes([0x5A & 0x0F]))
        self.assertTrue(log[0]["garbled"])
        self.assertEqual(log[0]["datas"], {"A": "5a", "B": "0f"})
        self.assertEqual(log[0]["data"], "0a")                  # the line, decoded
        # Echo off: a sender hears the other's 0s inside its own 1s. A's
        # line by bit slot (start, d0..d7, stop): 1 1 1 1 1 0 1 0 1 1 (its own
        # 0s blanked), so its UART starts at d4 and reads 1 0 1 1 1 1 1 1.
        self.assertEqual(data(rx["A"]), b"\xFD")

    def test_out_of_phase_collision_garbles(self):
        b = bus()
        b.add_tx("A", 0, MSG)
        b.add_tx("B", 3 * NS // 19200, MSG)
        rx, _, _ = run(b, 20 * 10**6)
        self.assertNotEqual(data(rx["C"]), MSG)

    def test_quantum_does_not_change_the_result(self):
        def go(step):
            b = bus(bauds={"A": 19200, "B": 19200, "C": 115200})
            b.add_tx("A", 0, MSG)
            b.add_tx("C", 2_000_000, MSG)
            b.add_tx("B", 2_100_000, b"\xAA\x55")
            return run(b, 30 * 10**6, step)[:2]
        self.assertEqual(go(None), go(100_000))
        self.assertEqual(go(None), go(500_000))

    def test_partition(self):
        b = bus()
        b.partition(0, [["A", "B"], ["C"]])
        b.add_tx("A", 0, MSG)
        rx, _, _ = run(b, 20 * 10**6)
        self.assertEqual(data(rx["B"]), MSG)
        self.assertNotIn("C", rx)

    def test_killed_mid_byte(self):
        b = bus()
        b.add_tx("A", 0, MSG)
        b.leave("A", 3 * 10 * NS // 19200 + 4 * NS // 19200)     # in the 4th byte
        rx, _, log = run(b, 20 * 10**6)
        self.assertEqual(data(rx["B"])[:3], MSG[:3])
        self.assertLessEqual(len(rx["B"]), 4)

    def test_no_uart_hears_nothing_then_a_baud(self):
        b = bus()
        b.set_baud("B", None, 0)
        b.add_tx("A", 0, MSG)
        rx, _, _ = run(b, 10 * 10**6)
        self.assertNotIn("B", rx)
        b.set_baud("B", 19200, 10 * 10**6)
        b.add_tx("A", 11 * 10**6, MSG)
        rx, _, _ = run(b, 30 * 10**6)
        self.assertEqual(data(rx["B"]), MSG)

    def test_idle_after_garbage_then_a_clean_frame(self):
        # 19200 bytes heard at 115200 (framing errors), a gap, then a frame
        # at 115200: an idle line between them, so the firmware gets the
        # garbage and the frame as two chunks (a byte with FE sets RXNE).
        b = bus(bauds={"A": 19200, "B": 115200, "C": 115200})
        b.add_tx("A", 0, MSG)
        gap = len(MSG) * 10 * NS // 19200 + 3_000_000
        b.add_tx("C", gap, MSG)
        evs = []
        T = 0
        while T < gap + 5_000_000:
            T += 100_000
            out, _ = b.finalize(T)
            evs += out.get("B", [])
        chunks, cur = [], b""                   # what the firmware gets between idle lines
        for k, x in evs:
            if k == "idle":
                chunks.append(cur)
                cur = b""
            else:
                cur += data(x)
        self.assertEqual(chunks[-1], MSG)                         # the clean frame: its own chunk
        self.assertGreater(len(chunks), 1)
        self.assertTrue(all(MSG not in c for c in chunks[:-1]))   # the garbage before it

    def test_bit_errors(self):
        b = rs485_bus.Rs485Bus(19200, model="wire", flip=0.02, seed=7)
        for n in "AB":
            b.join(n, 0)
        b.add_tx("A", 0, MSG * 20)
        rx, _, _ = run(b, 200 * 10**6)
        got = data(rx["B"])
        self.assertNotEqual(got, MSG * 20)                      # some bits flipped
        same = sum(x == y for x, y in zip(got, MSG * 20))
        self.assertGreater(same, len(MSG) * 20 // 2)            # most bytes intact

    def test_deterministic(self):
        def go():
            b = bus(bauds={"A": 115200, "B": 19200, "C": 19200})
            b.add_tx("A", 0, MSG * 3)
            b.add_tx("B", 1_000_000, MSG)
            b.noise(2_000_000, 1, "C")
            return run(b, 30 * 10**6, 250_000)
        self.assertEqual(go(), go())


if __name__ == "__main__":
    unittest.main()
