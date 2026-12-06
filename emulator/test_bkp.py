"""The backup registers (seplos_emu.BKP) and PWR_CR.DBP, without the CPU.

    .venv/bin/python -m unittest test_bkp -v
"""
import unittest

from seplos_emu import BKP, PWR, RCC


class Bkp(unittest.TestCase):
    def setUp(self):
        self.rcc, self.pwr = RCC(), PWR()
        self.bkp = BKP(self.rcc, self.pwr)

    def enable(self, clock=True, dbp=True):
        self.rcc.write(RCC.APB1ENR, 4, (BKP.BKPEN | 1 << 28) if clock else 0)
        self.pwr.write(PWR.CR, 4, PWR.DBP if dbp else 0)

    def test_writes_need_dbp_and_the_clock(self):
        self.enable(clock=True, dbp=False)
        self.bkp.write(0xB4, 2, 0xB001)                  # DR40
        self.assertEqual(self.bkp.read(0xB4, 2), 0)
        self.enable(clock=False, dbp=True)
        self.bkp.write(0xB4, 2, 0xB001)
        self.enable()
        self.assertEqual(self.bkp.read(0xB4, 2), 0)
        self.bkp.write(0xB4, 2, 0xB001)
        self.assertEqual(self.bkp.read(0xB4, 4), 0xB001)
        self.assertEqual(self.bkp.nonzero(), {"DR40": 0xB001})

    def test_reads_without_the_clock_are_zero(self):
        self.enable()
        self.bkp.write(0x04, 4, 0x1234)                   # DR1
        self.enable(clock=False)
        self.assertEqual(self.bkp.read(0x04, 4), 0)
        self.enable()
        self.assertEqual(self.bkp.read(0x04, 4), 0x1234)

    def test_data_registers_are_16_bits(self):
        self.enable()
        self.bkp.write(0xBC, 4, 0xDEADBC01)               # DR42
        self.assertEqual(self.bkp.read(0xBC, 4), 0xBC01)
        self.assertEqual(self.bkp.nonzero(), {"DR42": 0xBC01})
        self.bkp.write(0xBD, 1, 0xFF)                     # its high byte alone
        self.assertEqual(self.bkp.read(0xBC, 4), 0xFF01)

    def test_store_callback_and_load(self):
        seen = []
        self.bkp.on_store = lambda off, b: seen.append((off, b))
        self.enable()
        self.bkp.write(0xB0, 4, 0xFA01)                   # DR39
        self.assertEqual(seen, [(0xB0, b"\x01\xFA\x00\x00")])
        other = BKP(self.rcc, self.pwr)
        other.load(bytes(self.bkp.data))
        self.assertEqual(other.nonzero(), {"DR39": 0xFA01})


if __name__ == "__main__":
    unittest.main()
