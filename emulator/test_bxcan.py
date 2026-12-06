"""bxcan.py against RM0008 chapter 24 (bxCAN), without the emulator.

    .venv/bin/python -m unittest test_bxcan -v
"""
import unittest

import bxcan as b
from bxcan import BxCan, Filters, Frame


class Nvic:
    def __init__(self):
        self.pended = []
        self.act = set()

    def pend(self, exc):
        self.pended.append(exc)

    def active(self, exc):
        return exc in self.act


def pair(bus=False, can1_clock=True):
    """CAN1 and CAN2 sharing CAN1's filters, as on the F105. `bus`: a hub
    port is attached (frames wait for the bus instead of completing)."""
    nv = Nvic()
    t = [0]
    fl = Filters()
    clk = {"can1": can1_clock, "can2": True}
    c1 = BxCan("CAN1", b.CAN1_IRQS, fl, own_filters=True, pend=nv.pend, active=nv.active,
               clocked=lambda: clk["can1"], filter_clock=lambda: clk["can1"], now_ns=lambda: t[0])
    c2 = BxCan("CAN2", b.CAN2_IRQS, fl, can2=True, pend=nv.pend, active=nv.active,
               clocked=lambda: clk["can2"], filter_clock=lambda: clk["can1"], now_ns=lambda: t[0])
    if bus:
        c1.bus = c2.bus = object()
    return c1, c2, nv, t, clk


def rd(c, off):
    return c.read(off, 4)


def wr(c, off, v):
    c.write(off, 4, v)


def accept_all(c1, bank=14, fifo=0):
    """OpenSeplos's can2_accept_all: bank 14, 32-bit mask 0, FIFO 0."""
    wr(c1, b.FMR, (bank << 8) | 1)
    wr(c1, b.FA1R, 0)
    wr(c1, b.FS1R, 1 << bank)
    wr(c1, b.FB + 8 * bank, 0)
    wr(c1, b.FB + 8 * bank + 4, 0)
    wr(c1, b.FFA1R, fifo << bank)
    wr(c1, b.FA1R, 1 << bank)
    wr(c1, b.FMR, bank << 8)


def normal(c):
    wr(c, b.MCR, 0)          # SLEEP=0, INRQ=0: normal mode


def load(c, n, f, txrq=True):
    dl, dh = f.data_regs()
    wr(c, b.TX_MB + 16 * n + 4, f.dlc)
    wr(c, b.TX_MB + 16 * n + 8, dl)
    wr(c, b.TX_MB + 16 * n + 12, dh)
    wr(c, b.TX_MB + 16 * n, f.id_reg() | (b.TXRQ if txrq else 0))


class ResetValues(unittest.TestCase):
    def test_reset_values(self):
        c1, c2, *_ = pair()
        self.assertEqual(rd(c2, b.MCR), 0x0001_0002)
        self.assertEqual(rd(c2, b.MSR), 0x0000_0C02)      # SLAK, SAMP, RX
        self.assertEqual(rd(c2, b.TSR), 0x1C00_0000)
        self.assertEqual(rd(c2, b.RF0R), 0)
        self.assertEqual(rd(c2, b.IER), 0)
        self.assertEqual(rd(c2, b.ESR), 0)
        self.assertEqual(rd(c2, b.BTR), 0x0123_0000)
        self.assertEqual(rd(c1, b.FMR), 0x2A1C_0E01)      # FINIT, CAN2SB=14

    def test_can2_has_no_filter_registers(self):
        c1, c2, *_ = pair()
        wr(c2, b.FMR, 0)
        wr(c2, b.FA1R, 0xFFFF)
        self.assertEqual(rd(c2, b.FMR), 0)
        self.assertEqual(rd(c2, b.FA1R), 0)
        self.assertEqual(rd(c1, b.FMR) & 1, 1)               # CAN1's untouched

    def test_unclocked_controller(self):
        c1, c2, nv, t, clk = pair()
        clk["can2"] = False
        wr(c2, b.MCR, 0)
        self.assertEqual(rd(c2, b.MCR), 0)                   # reads 0
        clk["can2"] = True
        self.assertEqual(rd(c2, b.MCR), 0x0001_0002)         # write was lost

    def test_rcc_reset(self):
        c1, c2, *_ = pair()
        accept_all(c1)
        normal(c2)
        c1.rcc_reset()
        self.assertEqual(rd(c1, b.FMR), 0x2A1C_0E01)
        self.assertEqual(rd(c1, b.FA1R), 0)
        self.assertEqual(rd(c2, b.MCR) & b.SLEEP, 0)          # CAN2 kept


class Modes(unittest.TestCase):
    """RM0008 Figure 222: sleep -> init needs INRQ & !SLEEP, -> normal needs
    !INRQ & !SLEEP; both set: no change."""

    def test_transitions(self):
        _, c, *_ = pair()
        wr(c, b.MCR, b.INRQ)
        self.assertEqual(rd(c, b.MSR) & 3, b.INAK)
        wr(c, b.MCR, b.INRQ | b.SLEEP)                       # no transition
        self.assertEqual(rd(c, b.MSR) & 3, b.INAK)
        wr(c, b.MCR, b.SLEEP)
        self.assertEqual(rd(c, b.MSR) & 3, b.SLAK)
        wr(c, b.MCR, 0)
        self.assertEqual(rd(c, b.MSR) & 3, 0)

    def test_btr_only_in_init(self):
        _, c, *_ = pair()
        wr(c, b.BTR, 0x001C0002)
        self.assertEqual(rd(c, b.BTR), 0x0123_0000)
        wr(c, b.MCR, b.INRQ)
        wr(c, b.BTR, 0x001C0002)
        self.assertEqual(rd(c, b.BTR), 0x001C0002)

    def test_bit_rate(self):
        _, c, *_ = pair()
        wr(c, b.MCR, b.INRQ)
        wr(c, b.BTR, 0x001C0002)        # OpenSeplos: BRP 3, 13 + 2 tq, 24 MHz
        self.assertEqual(c.bit_ns(), 2000)
        wr(c, b.BTR, 0x00320005)        # C V1.43l: BRP 6, 3 + 4 tq
        self.assertEqual(c.bit_ns(), 2000)

    def test_slaki(self):
        _, c, nv, *_ = pair()
        wr(c, b.IER, b.SLKIE)
        normal(c)
        wr(c, b.MCR, b.SLEEP)
        self.assertTrue(rd(c, b.MSR) & b.SLAKI)
        self.assertIn(16 + 66, nv.pended)                     # CAN2_SCE
        wr(c, b.MCR, 0)
        self.assertFalse(rd(c, b.MSR) & b.SLAKI)              # cleared with SLAK

    def test_software_master_reset(self):
        _, c, *_ = pair()
        normal(c)
        wr(c, b.IER, 0xFF)
        wr(c, b.MCR, b.MCR_RESET)
        self.assertEqual(rd(c, b.MCR), 0x0001_0002)
        self.assertEqual(rd(c, b.IER), 0)


class FilterBanks(unittest.TestCase):
    def setUp(self):
        self.c1, self.c2, self.nv, self.t, self.clk = pair()
        normal(self.c1)
        normal(self.c2)

    def test_accept_all_on_can2(self):
        accept_all(self.c1)
        self.assertEqual(self.c2.receive(Frame(0x305, b"\1")), (0, 0))
        self.assertEqual(self.c2.receive(Frame(0x18FF5001, b"", ext=True)), (0, 0))
        self.assertIsNone(self.c1.receive(Frame(0x305)))       # bank 14 is CAN2's

    def test_finit_blocks_reception(self):
        accept_all(self.c1)
        wr(self.c1, b.FMR, (14 << 8) | 1)
        self.assertIsNone(self.c2.receive(Frame(0x305)))

    def test_no_filter_no_reception(self):
        # C V1.43l: CAN1 never set up, FA1R = 0.
        self.assertIsNone(self.c2.receive(Frame(0x305)))

    def test_can1_unclocked(self):
        accept_all(self.c1)
        self.clk["can1"] = False
        self.assertIsNone(self.c2.receive(Frame(0x305)))

    def test_write_rules(self):
        f = self.c1
        wr(f, b.FMR, 14 << 8)                                  # FINIT = 0
        wr(f, b.FM1R, 1)
        wr(f, b.FS1R, 1)
        self.assertEqual((rd(f, b.FM1R), rd(f, b.FS1R)), (0, 0))  # init mode only
        wr(f, b.FA1R, 1)
        wr(f, b.FB, 0x1234)                                    # active bank, FINIT 0
        self.assertEqual(rd(f, b.FB), 0)
        wr(f, b.FA1R, 0)
        wr(f, b.FB, 0x1234)                                    # inactive: writable
        self.assertEqual(rd(f, b.FB), 0x1234)

    def _bank(self, bank, fr1, fr2, scale32, listm, fifo=0):
        f = self.c1
        wr(f, b.FMR, (14 << 8) | 1)
        wr(f, b.FS1R, (rd(f, b.FS1R) & ~(1 << bank)) | (scale32 << bank))
        wr(f, b.FM1R, (rd(f, b.FM1R) & ~(1 << bank)) | (listm << bank))
        wr(f, b.FFA1R, (rd(f, b.FFA1R) & ~(1 << bank)) | (fifo << bank))
        wr(f, b.FB + 8 * bank, fr1)
        wr(f, b.FB + 8 * bank + 4, fr2)
        wr(f, b.FA1R, rd(f, b.FA1R) | 1 << bank)
        wr(f, b.FMR, 14 << 8)

    def test_32bit_mask_standard(self):
        # Accept 0x300..0x30F standard data frames only (IDE and RTR checked).
        self._bank(14, 0x300 << 21, (0x7F0 << 21) | b.IDE_BIT | b.RTR_BIT, 1, 0)
        self.assertEqual(self.c2.receive(Frame(0x305)), (0, 0))
        self.assertIsNone(self.c2.receive(Frame(0x315)))
        self.assertIsNone(self.c2.receive(Frame(0x305, rtr=True)))
        self.assertIsNone(self.c2.receive(Frame(0x305 << 18, ext=True)))

    def test_32bit_list_extended(self):
        a, z = Frame(0x18FF5001, ext=True), Frame(0x18FF5002, ext=True)
        self._bank(15, a.id_reg(), z.id_reg(), 1, 1)
        # Bank 14 (inactive, 16-bit mask after reset) holds numbers 0 and 1.
        self.assertEqual(self.c2.receive(a), (0, 2))
        self.assertEqual(self.c2.receive(z), (0, 3))
        self.assertIsNone(self.c2.receive(Frame(0x18FF5003, ext=True)))

    def test_16bit_list_and_numbering(self):
        # Bank 14: 32-bit mask (FIFO 0, number 0); bank 15: 16-bit list in
        # FIFO 1 (numbers 0..3); bank 16: 16-bit mask in FIFO 0 (numbers 1, 2).
        self._bank(14, 0x7FF << 21, 0xFFFFFFFE, 1, 0, fifo=0)   # only 0x7FF
        ids = [0x351, 0x355, 0x356, 0x35A]
        img = [i << 5 for i in ids]
        self._bank(15, img[0] | img[1] << 16, img[2] | img[3] << 16, 0, 1, fifo=1)
        # 16-bit mask: id 0x370, mask on STID[10:4] and IDE: 0x370..0x37F std
        self._bank(16, (0x370 << 5) | ((0x7F0 << 5) | 8) << 16, 0xFFFF0000 | 0xFFFF, 0, 0, fifo=0)
        self.assertEqual(self.c2.receive(Frame(0x356)), (1, 2))
        self.assertEqual(self.c2.receive(Frame(0x35A)), (1, 3))
        self.assertEqual(self.c2.receive(Frame(0x37C)), (0, 1))
        self.assertIsNone(self.c2.receive(Frame(0x37C << 18, ext=True)))

    def test_inactive_banks_count_in_numbering(self):
        self._bank(14, 0, 0, 1, 1)                     # 32-bit list: numbers 0, 1
        wr(self.c1, b.FMR, (14 << 8) | 1)
        wr(self.c1, b.FA1R, 0)                         # ...inactive
        wr(self.c1, b.FMR, 14 << 8)
        self._bank(15, 0, 0, 1, 0)                     # 32-bit mask: number 2
        self.assertEqual(self.c2.receive(Frame(0x123)), (0, 2))

    def test_priority_list_beats_mask(self):
        # Bank 14 mask (accept all, number 0), bank 15 list with 0x305 (1, 2):
        # the list filter wins although its number is higher.
        self._bank(14, 0, 0, 1, 0)
        self._bank(15, 0x305 << 21, 0x306 << 21, 1, 1)
        self.assertEqual(self.c2.receive(Frame(0x305)), (0, 1))
        self.assertEqual(self.c2.receive(Frame(0x400)), (0, 0))

    def test_priority_32_beats_16(self):
        self._bank(14, (0x305 << 5) | (0x305 << 5) << 16, 0, 0, 1)   # 16-bit list: 0..3
        self._bank(15, 0x305 << 21, 0xFFFFFFFE, 1, 0)               # 32-bit mask: 4
        self.assertEqual(self.c2.receive(Frame(0x305)), (0, 4))

    def test_can2sb_split(self):
        self._bank(3, 0, 0, 1, 0)                      # bank 3: CAN1's
        # Banks 0..2 (16-bit mask after reset) hold numbers 0..5.
        self.assertEqual(self.c1.receive(Frame(0x305)), (0, 6))
        self.assertIsNone(self.c2.receive(Frame(0x305)))
        wr(self.c1, b.FMR, (2 << 8) | 1)               # CAN2SB = 2: bank 3 is CAN2's
        wr(self.c1, b.FMR, 2 << 8)
        self.assertIsNone(self.c1.receive(Frame(0x305)))
        self.assertEqual(self.c2.receive(Frame(0x305)), (0, 2))


class ReceiveFifo(unittest.TestCase):
    def setUp(self):
        self.c1, self.c2, self.nv, self.t, _ = pair()
        accept_all(self.c1)
        normal(self.c2)

    def test_output_mailbox_and_release(self):
        c = self.c2
        c.receive(Frame(0x305, bytes(range(1, 9))))
        c.receive(Frame(0x18FF5001, b"\xAA", ext=True))
        self.assertEqual(rd(c, b.RF0R) & 3, 2)
        self.assertEqual(rd(c, b.RX_MB), 0x305 << 21)
        self.assertEqual(rd(c, b.RX_MB + 4) & 0xFF0F, 8)             # DLC 8, FMI 0
        self.assertEqual(rd(c, b.RX_MB + 8), 0x04030201)
        self.assertEqual(rd(c, b.RX_MB + 12), 0x08070605)
        wr(c, b.RF0R, b.RFOM)
        self.assertEqual(rd(c, b.RF0R) & 3, 1)
        self.assertEqual(rd(c, b.RX_MB), (0x18FF5001 << 3) | b.IDE_BIT)
        self.assertEqual(rd(c, b.RX_MB + 4) & 0xF, 1)
        wr(c, b.RF0R, b.RFOM)
        wr(c, b.RF0R, b.RFOM)                                        # empty: no effect
        self.assertEqual(rd(c, b.RF0R), 0)

    def test_remote_frame(self):
        self.c2.receive(Frame(0x305, rtr=True, dlc=2))
        self.assertEqual(rd(self.c2, b.RX_MB), (0x305 << 21) | b.RTR_BIT)
        self.assertEqual(rd(self.c2, b.RX_MB + 4) & 0xF, 2)

    def test_full_and_overrun_overwrites_last(self):
        c = self.c2
        for i in range(3):
            c.receive(Frame(0x100 + i))
        self.assertEqual(rd(c, b.RF0R), 3 | b.FULL)
        c.receive(Frame(0x200))
        self.assertEqual(rd(c, b.RF0R), 3 | b.FULL | b.FOVR)
        wr(c, b.RF0R, b.RFOM)
        wr(c, b.RF0R, b.RFOM)
        self.assertEqual(rd(c, b.RX_MB) >> 21, 0x200)               # replaced 0x102
        wr(c, b.RF0R, b.FULL | b.FOVR)                              # rc_w1
        self.assertEqual(rd(c, b.RF0R), 1)

    def test_locked_fifo_discards_new(self):
        c = self.c2
        wr(c, b.MCR, b.RFLM)
        for i in range(4):
            c.receive(Frame(0x100 + i))
        for _ in range(2):
            wr(c, b.RF0R, b.RFOM)
        self.assertEqual(rd(c, b.RX_MB) >> 21, 0x102)

    def test_only_in_normal_mode(self):
        c = self.c2
        wr(c, b.MCR, b.INRQ)
        self.assertIsNone(c.receive(Frame(0x305)))
        wr(c, b.MCR, b.SLEEP)
        self.assertIsNone(c.receive(Frame(0x305)))
        self.assertTrue(rd(c, b.MSR) & b.WKUI)                      # SOF seen asleep
        wr(c, b.MCR, b.SLEEP | b.AWUM)
        c.receive(Frame(0x305))                                      # wakes, lost
        self.assertEqual(rd(c, b.MSR) & 3, 0)
        self.assertEqual(rd(c, b.MCR) & b.SLEEP, 0)
        self.assertEqual(rd(c, b.RF0R), 0)
        self.assertEqual(c.receive(Frame(0x305)), (0, 0))

    def test_time_stamp(self):
        c = self.c2
        wr(c, b.MCR, b.INRQ | b.TTCM)
        wr(c, b.BTR, 0x001C0002)
        wr(c, b.MCR, b.TTCM)
        c.receive(Frame(0x305), t_ns=2000 * 70000)                  # 70000 bit times
        self.assertEqual(rd(c, b.RX_MB + 4) >> 16, 70000 & 0xFFFF)


class Interrupts(unittest.TestCase):
    def setUp(self):
        self.c1, self.c2, self.nv, self.t, _ = pair(bus=True)
        accept_all(self.c1)
        normal(self.c2)

    def test_fmpie_pends_rx0_and_repends_after_handler(self):
        c, nv = self.c2, self.nv
        wr(c, b.IER, b.FMPIE0)
        nv.pended.clear()
        c.receive(Frame(0x305))
        self.assertEqual(nv.pended, [16 + 64])                       # CAN2_RX0
        nv.pended.clear()
        nv.act.add(16 + 64)                                          # handler running
        c.receive(Frame(0x306))
        self.assertEqual(nv.pended, [])
        nv.act.clear()                                               # it returned, FMP 2
        c.tick()
        self.assertEqual(nv.pended, [16 + 64])                       # level: again
        nv.pended.clear()
        wr(c, b.RF0R, b.RFOM)                                        # FMP 1: still high
        self.assertEqual(nv.pended, [16 + 64])
        nv.pended.clear()
        wr(c, b.RF0R, b.RFOM)                                        # FMP 0: low
        c.tick()
        self.assertEqual(nv.pended, [])

    def test_fifo1_full_and_overrun_lines(self):
        c = self.c2
        wr(self.c1, b.FMR, (14 << 8) | 1)
        wr(self.c1, b.FFA1R, 1 << 14)
        wr(self.c1, b.FMR, 14 << 8)
        wr(c, b.IER, b.FFIE1)
        for i in range(3):
            c.receive(Frame(0x100 + i))
        self.assertEqual(c.lines(), (False, False, True, False))
        wr(c, b.RF1R, b.FULL)
        wr(c, b.IER, b.FOVIE1)
        self.assertEqual(c.lines(), (False, False, False, False))
        c.receive(Frame(0x200))
        self.assertEqual(c.lines(), (False, False, True, False))

    def test_tx_line_on_rqcp(self):
        c, nv = self.c2, self.nv
        wr(c, b.IER, b.TMEIE)
        load(c, 0, Frame(0x351, b"\1\2"))
        nv.pended.clear()
        c.apply([{"k": "tx", "mb": 0, "seq": 1, "state": "empty", "ok": True, "t": 0}])
        self.assertEqual(nv.pended, [16 + 63])                       # CAN2_TX
        wr(c, b.TSR, b.RQCP)
        self.assertEqual(c.lines()[0], False)

    def test_error_interrupt(self):
        c, nv = self.c2, self.nv
        wr(c, b.IER, b.ERRIE | b.BOFIE)                              # C V1.43l's IER
        c.apply([{"k": "err", "tec": 8, "rec": 0, "boff": False, "lec": b.LEC_ACK, "lec_err": True}])
        self.assertFalse(rd(c, b.MSR) & b.ERRI)                      # LECIE off
        nv.pended.clear()
        c.apply([{"k": "err", "tec": 256, "rec": 0, "boff": True, "lec": b.LEC_BIT1,
                  "lec_err": True, "rose": ["boff"]}])
        self.assertTrue(rd(c, b.MSR) & b.ERRI)
        self.assertEqual(nv.pended, [16 + 66])                       # CAN2_SCE
        esr = rd(c, b.ESR)
        self.assertEqual(esr & 7, 7)                                 # EWGF EPVF BOFF
        self.assertEqual((esr >> 4) & 7, b.LEC_BIT1)
        self.assertEqual(esr >> 16, 0)                               # TEC 256: 8 bits, REC 0
        wr(c, b.MSR, b.ERRI)
        self.assertEqual(c.lines()[3], False)

    def test_error_passive_flags(self):
        c = self.c2
        c.apply([{"k": "err", "tec": 128, "rec": 5, "boff": False}])
        self.assertEqual(rd(c, b.ESR) & 7, 3)                        # EWGF, EPVF
        self.assertEqual(rd(c, b.ESR) >> 16, 128 | 5 << 8)


class Levels(unittest.TestCase):
    """With set_level (the emulator): each line driven when it changes."""

    def setUp(self):
        self.c1, self.c2, self.nv, self.t, _ = pair(bus=True)
        self.levels = []
        for c in (self.c1, self.c2):
            c.set_level = lambda exc, high: self.levels.append((exc, high))
        accept_all(self.c1)
        normal(self.c2)

    def test_rx0_high_while_fmp_and_low_after(self):
        c = self.c2
        wr(c, b.IER, b.FMPIE0)
        c.receive(Frame(0x305))
        c.receive(Frame(0x306))
        c.tick()
        self.assertEqual(self.levels, [(16 + 64, True)])             # once, it stays high
        wr(c, b.RF0R, b.RFOM)
        self.assertEqual(self.levels, [(16 + 64, True)])             # FMP 1
        wr(c, b.RF0R, b.RFOM)
        self.assertEqual(self.levels, [(16 + 64, True), (16 + 64, False)])
        self.assertEqual(self.nv.pended, [])                         # no pulses

    def test_enable_over_a_set_flag_raises_the_line(self):
        c = self.c2
        c.receive(Frame(0x305))
        self.assertEqual(self.levels, [])
        wr(c, b.IER, b.FMPIE0)
        self.assertEqual(self.levels, [(16 + 64, True)])

    def test_rcc_reset_drops_the_lines(self):
        c = self.c2
        wr(c, b.IER, b.FMPIE0)
        c.receive(Frame(0x305))
        c.rcc_reset()
        self.assertEqual(self.levels, [(16 + 64, True), (16 + 64, False)])


class Transmit(unittest.TestCase):
    def test_legacy_completes_at_once(self):
        _, c, nv, *_ = pair()
        normal(c)
        wr(c, b.IER, b.TMEIE)
        load(c, 0, Frame(0x351, b"\x11\x22"))
        load(c, 0, Frame(0x18FF5001, b"\x33", ext=True))
        self.assertEqual(c.tx_log, [(0x351, b"\x11\x22"), (0x18FF5001, b"\x33")])
        self.assertEqual(rd(c, b.TSR), 0x1C00_0000)                  # as before bxcan.py
        self.assertEqual(rd(c, b.TX_MB) & b.TXRQ, 0)
        self.assertEqual(nv.pended, [])                              # no TX interrupt

    def test_c_stdperiph_sequence_logs_once(self):
        # CAN_Transmit: TIR &= TXRQ; TIR |= id; TDTR; TDLR; TDHR; TIR |= TXRQ
        _, c, *_ = pair()
        normal(c)
        for fid in (0x35A, 0x351):
            wr(c, b.TX_MB, rd(c, b.TX_MB) & b.TXRQ)
            wr(c, b.TX_MB, rd(c, b.TX_MB) | fid << 21)
            wr(c, b.TX_MB + 4, 8)
            wr(c, b.TX_MB + 8, 0x02AAAAAA)
            wr(c, b.TX_MB + 12, 0x0AAAAAAA)
            wr(c, b.TX_MB, rd(c, b.TX_MB) | b.TXRQ)
        self.assertEqual([i for i, _ in c.tx_log], [0x35A, 0x351])

    def test_pending_mailbox(self):
        _, c, *_ = pair(bus=True)
        normal(c)
        load(c, 0, Frame(0x351, b"\1"))
        tsr = rd(c, b.TSR)
        self.assertEqual(tsr >> 26 & 7, 0b110)                       # TME1, TME2
        self.assertEqual(tsr >> 24 & 3, 1)                           # CODE: mailbox 1
        self.assertEqual(rd(c, b.TX_MB) & b.TXRQ, 1)
        wr(c, b.TX_MB + 8, 0xDEAD)                                   # write-protected
        self.assertEqual(rd(c, b.TX_MB + 8), 1)
        rep = c.take_report()
        self.assertEqual(rep["tx"][0]["id"], 0x351)
        self.assertEqual(rep["pending"], [[0, 1]])
        self.assertEqual(c.take_report()["tx"], [])

    def test_code_and_low_when_all_pending(self):
        _, c, *_ = pair(bus=True)
        normal(c)
        load(c, 0, Frame(0x100))
        load(c, 1, Frame(0x300))
        load(c, 2, Frame(0x200))
        tsr = rd(c, b.TSR)
        self.assertEqual(tsr >> 26 & 7, 0)
        self.assertEqual(tsr >> 24 & 3, 1)                           # lowest priority: 0x300
        self.assertEqual(tsr >> 29, 0b010)                           # LOW1
        wr(c, b.MCR, b.TXFP)                                         # FIFO order: latest
        self.assertEqual(rd(c, b.TSR) >> 24 & 3, 2)

    def test_success(self):
        _, c, *_ = pair(bus=True)
        normal(c)
        load(c, 1, Frame(0x355, b"\1\2"))
        c.apply([{"k": "tx", "mb": 1, "seq": 1, "state": "empty", "ok": True, "t": 0}])
        tsr = rd(c, b.TSR)
        self.assertEqual(tsr >> 8 & 0xF, b.RQCP | b.TXOK)
        self.assertEqual(tsr >> 26 & 7, 7)
        self.assertEqual(c.tx_log, [(0x355, b"\1\2")])
        wr(c, b.TSR, b.RQCP << 8)
        self.assertEqual(rd(c, b.TSR) >> 8 & 0xF, 0)

    def test_retry_after_arbitration_loss_and_error(self):
        _, c, *_ = pair(bus=True)
        normal(c)
        load(c, 0, Frame(0x356))
        c.apply([{"k": "tx", "mb": 0, "seq": 1, "state": "pending", "ok": False,
                  "alst": True, "terr": True}])
        tsr = rd(c, b.TSR)
        self.assertEqual(tsr & 0xF, b.ALST | b.TERR)                 # no RQCP, no TXOK
        self.assertEqual(tsr >> 26 & 1, 0)                           # still pending
        self.assertEqual(c.tx_log, [])

    def test_nart_one_shot_failure(self):
        _, c, *_ = pair(bus=True)
        wr(c, b.MCR, b.NART)
        load(c, 0, Frame(0x356))
        c.apply([{"k": "tx", "mb": 0, "seq": 1, "state": "empty", "ok": False, "terr": True}])
        self.assertEqual(rd(c, b.TSR) & 0xF, b.RQCP | b.TERR)
        self.assertEqual(rd(c, b.TSR) >> 26 & 1, 1)

    def test_abort(self):
        _, c, *_ = pair(bus=True)
        normal(c)
        load(c, 0, Frame(0x351))
        load(c, 1, Frame(0x355))
        c.apply([{"k": "tx", "mb": 1, "seq": 2, "state": "tx"}])     # 0x355 on the bus
        wr(c, b.TSR, b.ABRQ | b.ABRQ << 8)
        tsr = rd(c, b.TSR)
        self.assertEqual(tsr & 0xFF, b.RQCP)                         # 0: aborted at once
        self.assertEqual(tsr >> 8 & 0xFF, b.ABRQ)                    # 1: waits for the bus
        ops = c.take_report()["ops"]
        self.assertEqual([(o["mb"], o["seq"]) for o in ops], [(0, 1), (1, 2)])
        c.apply([{"k": "tx", "mb": 1, "seq": 2, "state": "empty", "ok": True, "t": 0}])
        self.assertEqual(rd(c, b.TSR) >> 8 & 0xFF, b.RQCP | b.TXOK)
        # A stale outcome (mailbox 0 was aborted) is ignored.
        c.apply([{"k": "tx", "mb": 0, "seq": 1, "state": "empty", "ok": True, "t": 0}])
        self.assertEqual([i for i, _ in c.tx_log], [0x355])

    def test_loopback(self):
        c1, c, *_ = pair(bus=True)
        accept_all(c1)
        wr(c, b.MCR, b.INRQ)
        wr(c, b.BTR, b.LBKM | 0x001C0002)
        normal(c)
        load(c, 0, Frame(0x123, b"\x42"))
        self.assertEqual(rd(c, b.TSR) & 3, b.RQCP | b.TXOK)          # no ACK needed
        self.assertEqual(rd(c, b.RF0R) & 3, 1)
        self.assertEqual(c.take_report()["tx"], [])                  # not on the bus
        self.assertIsNone(c.receive(Frame(0x124)))                   # RX pin ignored

    def test_silent_reported(self):
        _, c, *_ = pair(bus=True)
        wr(c, b.MCR, b.INRQ)
        wr(c, b.BTR, b.SILM | 0x001C0002)
        self.assertTrue(c.take_report()["silent"])

    def test_tx_time_stamp(self):
        _, c, *_ = pair(bus=True)
        wr(c, b.MCR, b.INRQ | b.TTCM)
        wr(c, b.BTR, 0x001C0002)
        wr(c, b.MCR, b.TTCM)
        load(c, 0, Frame(0x351, bytes(8)))
        c.apply([{"k": "tx", "mb": 0, "seq": 1, "state": "empty", "ok": True, "t": 2000 * 1234}])
        self.assertEqual(rd(c, b.TX_MB + 4) >> 16, 1234)


class Frames(unittest.TestCase):
    def test_lines(self):
        for s in ("351#0102", "18FF5001#aa", "305#", "123#R", "123#R8", "00000005#"):
            f = Frame.from_line(s)
            self.assertEqual(Frame.from_line(f.line()), f)
        self.assertTrue(Frame.from_line("00000005#").ext)
        self.assertEqual(Frame(0x5, ext=True).line(), "00000005#")

    def test_arbitration_order(self):
        k = b.arb_key
        self.assertLess(k(Frame(0x100)), k(Frame(0x101)))
        self.assertLess(k(Frame(0x305)), k(Frame(0x305 << 18, ext=True)))   # std beats ext
        self.assertLess(k(Frame(0x305, rtr=True)), k(Frame(0x305 << 18, ext=True)))
        self.assertLess(k(Frame(0x305)), k(Frame(0x305, rtr=True)))         # data beats remote
        self.assertLess(k(Frame(0x304 << 18 | 0x3FFFF, ext=True)), k(Frame(0x305)))

    def test_dlc_above_8(self):
        f = Frame.from_regs(0x351 << 21, 15, 0x04030201, 0x08070605)
        self.assertEqual((f.dlc, len(f.data)), (15, 8))


if __name__ == "__main__":
    unittest.main()
