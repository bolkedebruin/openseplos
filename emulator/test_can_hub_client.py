"""can_hub_client.BoardClock: a board's crystal error and power-on phase;
UartBus: the board's side of the hub's RS485 bus.

    .venv/bin/python -m unittest test_can_hub_client -v
"""
import struct
import unittest

from can_hub_client import (BoardClock, PHASE_MAX_MS, SKEW_MAX_PPM, UartBus, USART2_BASE,
                            CR1_UE, CR1_RE, CR1_RXNEIE, CR3_DMAR, DMA_EN, dma_channel_regs)


class Clock(unittest.TestCase):
    def test_ideal_clock_converts_nothing(self):
        c = BoardClock()
        for t in (0, 1, 999_999, 123_456_789_012):
            self.assertEqual(c.to_bus(t), t)
            self.assertEqual(c.to_guest(t), t)
            self.assertEqual(c.to_guest(t, ceil=True), t)

    def test_fast_crystal_runs_more_guest_time(self):
        c = BoardClock(50.0)
        self.assertEqual(c.to_guest(1_000_000_000), 1_000_050_000)     # 1 s on the bus
        self.assertEqual(c.to_bus(1_000_050_000), 1_000_000_000)
        slow = BoardClock(-50.0)
        self.assertEqual(slow.to_guest(1_000_000_000), 999_950_000)

    def test_round_trip_within_a_nanosecond(self):
        c = BoardClock(-37.125)
        for t in (0, 7, 1_000_003, 987_654_321_123):
            self.assertLessEqual(abs(c.to_bus(c.to_guest(t)) - t), 1)
            self.assertGreaterEqual(c.to_guest(t, ceil=True), c.to_guest(t))

    def test_seeded(self):
        a, b = BoardClock.from_seed(7), BoardClock.from_seed(7)
        self.assertEqual((a.ppb, a.phase_ns), (b.ppb, b.phase_ns))
        self.assertNotEqual(a.ppb, BoardClock.from_seed(8).ppb)
        for seed in range(200):
            c = BoardClock.from_seed(seed, phase_max_ms=5)
            self.assertLessEqual(abs(c.skew_ppm), SKEW_MAX_PPM)
            self.assertTrue(0 <= c.phase_ns < 5_000_000)
        self.assertTrue(0 <= BoardClock.from_seed(3).phase_ns < PHASE_MAX_MS * 1e6)

    def test_explicit_values_win_over_the_seed(self):
        c = BoardClock.from_seed(7, skew_ppm=12.5, phase_ms=3)
        self.assertEqual((c.skew_ppm, c.phase_ns), (12.5, 3_000_000))



class FakeUc:
    """The engine calls UartBus makes: a TX FIFO, the pushes, MMIO reads."""

    def __init__(self):
        self.txq = b""
        self.events = []
        self.regs = {}

    def ctl_uart_tx_pop(self, base, n=256):
        d, self.txq = self.txq[:n], self.txq[n:]
        return d

    def ctl_uart_rx_push(self, base, data):
        self.events.append(("rx", bytes(data)))

    def ctl_uart_set_idle(self, base):
        self.events.append(("idle",))

    def mem_read(self, addr, n):
        return struct.pack("<I", self.regs.get(addr, 0))[:n]

    def hook_add(self, *a, **k):
        pass


def armed(uc, count=128):
    """USART2 on, its RX DMA (DMA1 channel 6) armed for `count` bytes."""
    ccr, cndtr, cpar = dma_channel_regs(0x40020000, 6)
    uc.regs.update({USART2_BASE + 0x0C: CR1_UE | CR1_RE, USART2_BASE + 0x14: CR3_DMAR,
                    ccr: DMA_EN | 0x80, cndtr: count, cpar: USART2_BASE + 4})


class Bus(unittest.TestCase):
    def setUp(self):
        self.uc = FakeUc()
        self.now = 0
        self.bus = UartBus(self.uc, "USART2", lambda: self.now, baud=lambda: 19200.4)
        self.tx_ccr, self.tx_cndtr, _ = dma_channel_regs(0x40020000, 7)

    def dma_write(self, t, data):
        """The firmware starts a TX DMA transfer at t: CNDTR, CCR without
        and then with EN (embassy's order); the engine sends it at once."""
        self.now = t
        self.bus._dma_write(None, 0, self.tx_cndtr, 4, len(data), None)
        self.bus._dma_write(None, 0, self.tx_ccr, 4, 0x92, None)
        self.bus._dma_write(None, 0, self.tx_ccr, 4, 0x93, None)
        self.uc.txq += data

    def test_each_transfer_gets_its_start_time(self):
        self.dma_write(1000, b"\x00abc")
        self.dma_write(5000, b"\x00de")
        self.uc.txq += b"zz"             # no transfer seen: the batch's end
        self.now = 9000
        self.bus.collect()
        self.assertEqual(self.bus.report()["ubus"],
                         [[1000, "00616263"], [5000, "006465"], [9000, "7a7a"]])
        self.assertNotIn("ubus", self.bus.report())

    def test_reenabling_without_a_disable_is_not_a_new_transfer(self):
        self.dma_write(1000, b"ab")
        self.bus._dma_write(None, 0, self.tx_ccr, 4, 0x93, None)    # EN again, no edge
        self.now = 2000
        self.bus.collect()
        self.assertEqual(self.bus.tx, [[1000, "6162"]])

    def test_baud_and_drops_reported_when_they_change(self):
        r = self.bus.report()
        self.assertEqual(r["ubaud"], 19200)
        self.assertNotIn("ubaud", self.bus.report())
        self.bus._push(b"xyz")              # receiver off: lost
        self.assertEqual(self.bus.report()["ubus_drop"], 3)
        self.assertNotIn("ubus_drop", self.bus.report())

    def test_bytes_reach_an_armed_receiver_only(self):
        self.bus._push(b"ab")
        self.assertEqual(self.uc.events, [])
        armed(self.uc, count=3)
        self.bus._push(b"cdef")             # the DMA takes 3, the rest overruns
        self.assertEqual(self.uc.events, [("rx", b"cde")])
        self.assertEqual(self.bus.dropped, 3)
        # Interrupt-driven reception (no DMAR): the FIFO takes it.
        self.uc.regs[USART2_BASE + 0x14] = 0
        self.uc.regs[USART2_BASE + 0x0C] = CR1_UE | CR1_RE | CR1_RXNEIE
        self.bus._push(b"g")
        self.assertEqual(self.uc.events[-1], ("rx", b"g"))

    def test_a_run_is_pushed_at_its_start_and_bursts_stay_apart(self):
        armed(self.uc)
        # Bytes and an idle line of the last quantum, then the next burst
        # 300 us after the idle line (a jam's restart): at the run's start
        # (10 ms) the first burst and its idle line, the second 300 us later.
        self.bus.schedule([[9_100_000, "0011"], [9_700_000, "22"]], [9_400_000], 10_000_000)
        self.assertEqual(self.bus.deliver(10_000_000), 10_300_000)
        self.assertEqual(self.uc.events, [("rx", b"\x00\x11"), ("idle",)])
        self.assertEqual(self.bus.deliver(10_299_999), 10_300_000)
        self.assertIsNone(self.bus.deliver(10_300_000))
        self.assertEqual(self.uc.events[-1], ("rx", b"\x22"))

    def test_late_events_keep_their_order_across_runs(self):
        armed(self.uc)
        self.bus.schedule([[0, "aa"]], [500_000], 1_000_000)
        self.bus.schedule([[1_400_000, "bb"]], [], 1_100_000)
        # The idle line at 1.0 ms; "bb" came 0.9 ms after it: at 1.9 ms,
        # though its run began at 1.1 ms.
        self.assertEqual(self.bus.deliver(1_100_000), 1_900_000)
        self.assertEqual(self.uc.events, [("rx", b"\xaa"), ("idle",)])
        self.bus.deliver(1_900_000)
        self.assertEqual(self.uc.events[-1], ("rx", b"\xbb"))


    def test_a_late_idle_line_does_not_delay_the_next_burst(self):
        armed(self.uc)
        # An idle line delivered 0.9 ms late; the next burst 200 ms later
        # arrives with its own run (0.1 ms late), not 0.9 ms late again.
        self.bus.schedule([[0, "aa"]], [100_000], 1_000_000)
        self.bus.deliver(1_000_000)
        self.bus.schedule([[200_000_000, "bb"]], [], 200_100_000)
        self.assertIsNone(self.bus.deliver(200_100_000))
        self.assertEqual(self.uc.events[-1], ("rx", b"\xbb"))


if __name__ == "__main__":
    unittest.main()
