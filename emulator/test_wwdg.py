"""The window watchdog's early wakeup line (seplos_emu.WWDG) as a level.

    .venv/bin/python -m unittest test_wwdg -v
"""
import unittest

from seplos_emu import WWDG, WWDG_IRQn


class EarlyWakeup(unittest.TestCase):
    def setUp(self):
        self.t = [0.0]
        self.levels = []
        self.w = WWDG(now=lambda: self.t[0], pclk1=lambda: 24_000_000, clock_on=lambda: True,
                      set_level=lambda exc, high: self.levels.append((exc, high)))

    def test_ewif_and_ewi_drive_the_line(self):
        w = self.w
        w.write(0x04, 4, 1 << 9 | 0x7F)                   # CFR: EWI, window 0x7F
        w.write(0x00, 4, 0x80 | 0x7F)                     # WDGA, T = 0x7F
        self.assertIsNone(w.poll())
        self.t[0] = 0x3F * 4096 / 24e6                    # down to 0x40
        self.assertIsNone(w.poll())                       # no pulse: the line
        self.assertEqual(self.levels, [(16 + WWDG_IRQn, True)])
        w.write(0x08, 4, 0)                               # EWIF cleared
        self.assertEqual(self.levels, [(16 + WWDG_IRQn, True), (16 + WWDG_IRQn, False)])

    def test_without_set_level_a_pulse(self):
        w = WWDG(now=lambda: self.t[0], pclk1=lambda: 24_000_000, clock_on=lambda: True)
        w.write(0x04, 4, 1 << 9 | 0x7F)
        w.write(0x00, 4, 0x80 | 0x7F)
        self.t[0] = 0x3F * 4096 / 24e6
        self.assertEqual(w.poll(), "ewi")


if __name__ == "__main__":
    unittest.main()
