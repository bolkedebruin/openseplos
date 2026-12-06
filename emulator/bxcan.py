"""bxCAN, the CAN controllers of the STM32F105 (RM0008 chapter 24), for
seplos_emu.

One BxCan per controller: CAN1 at 0x40006400, CAN2 at 0x40006800. The 28
filter banks are CAN1's (`Filters`, CAN1 + 0x200..0x31F); CAN1_FMR.CAN2SB
gives the banks from CAN2SB on to CAN2. CAN2's own filter registers do not
exist: they read 0 and ignore writes. Filtering needs CAN1's clock, so a
firmware that does not clock CAN1 (C V1.43l) receives nothing on CAN2.

What is modelled (RM0008 section in brackets):
  - operating modes: sleep (after reset), initialization, normal; INAK/SLAK,
    SLAKI, WKUI, AWUM, the software master reset MCR.RESET, and the RCC
    reset (APB1RSTR) [24.4, 24.9.2];
  - three transmit mailboxes: TXRQ, the write protection of a pending
    mailbox, abort (ABRQ), TSR.RQCP/TXOK/ALST/TERR, TME, CODE, LOW, and the
    priority (TXFP) [24.7.1];
  - two receive FIFOs of three mailboxes: FMP, FULL, FOVR, RFOM, the lock
    mode (RFLM), the output mailbox RIxR/RDTxR (DLC, FMI, TIME)/RDLxR/RDHxR
    [24.7.5];
  - the filter banks: FINIT, mask and list modes, 16- and 32-bit scale,
    FIFO assignment, activation, the write rules, the filter numbering
    (FMI) and the priority rules [24.7.4];
  - standard and extended identifiers, remote frames;
  - the four interrupt lines per controller (TX, RX0, RX1, SCE) from IER
    (TMEIE, FMPIEx, FFIEx, FOVIEx, ERRIE with EWGIE/EPVIE/BOFIE/LECIE, WKUIE,
    SLKIE) [24.8], pended through the fork's NVIC as level interrupts: a
    line still high after its handler is pended again;
  - the error state: TEC, REC, LEC, EWGF, EPVF, BOFF [24.7.6];
  - TTCM: the 16-bit bit-time counter in RDTxR/TDTxR.TIME;
  - loop-back (LBKM) and silent (SILM) modes [24.5].

The bus. A controller is either:
  - not on a bus (the default: seplos_emu without --can-hub): a frame is
    complete the moment the firmware requests it (logged "CAN TX"), TSR stays
    at its reset value (all mailboxes empty, never RQCP), so there is never a
    TX interrupt: the emulator's behaviour before this model, kept so that
    existing runs and their CAN logs are unchanged. Frames can still be
    handed to receive() (emu_bridge --can, tests).
  - on a bus (`bus` set, can_hub_client.py, --can-hub): a request is kept
    pending with its guest time; at each quantum boundary the requests go to
    the hub (take_report) and the hub's outcomes come back (apply):
    transmitted, arbitration lost, bus errors and error counters, frames
    received. A frame completes only when another node acknowledged it.

Everything here is pure Python with callables for the outside world (the
NVIC, the RCC clock and reset state, the guest clock), so test_bxcan.py runs
it without the emulator.
"""

import logging
import struct
from collections import deque

log = logging.getLogger("seplos_emu")

# Register offsets (RM0008 24.9.5)
MCR, MSR, TSR, RF0R, RF1R, IER, ESR, BTR = range(0x00, 0x20, 4)
TX_MB = 0x180       # 3 transmit mailboxes of 0x10: TIxR, TDTxR, TDLxR, TDHxR
RX_MB = 0x1B0       # 2 FIFO output mailboxes of 0x10: RIxR, RDTxR, RDLxR, RDHxR
FMR, FM1R, FS1R, FFA1R, FA1R = 0x200, 0x204, 0x20C, 0x214, 0x21C
FB = 0x240          # filter bank i: FiR1 at FB + 8 i, FiR2 at FB + 8 i + 4
NBANKS = 28

# MCR
INRQ, SLEEP, TXFP, RFLM, NART, AWUM, ABOM, TTCM = (1 << b for b in range(8))
MCR_RESET, DBF = 1 << 15, 1 << 16
MCR_MASK = 0xFF | DBF
MCR_RESET_VALUE = SLEEP | DBF                     # 0x0001_0002
# MSR
INAK, SLAK, ERRI, WKUI, SLAKI = 1, 2, 4, 8, 16
SAMP, RXPIN = 1 << 10, 1 << 11
# TSR, per mailbox at bit 8 * n
RQCP, TXOK, ALST, TERR, ABRQ = 1, 2, 4, 8, 0x80
TSR_RESET_VALUE = 0x1C00_0000                     # TME0..2, CODE 0
# RFxR
FULL, FOVR, RFOM = 1 << 3, 1 << 4, 1 << 5
# IER
TMEIE, FMPIE0, FFIE0, FOVIE0, FMPIE1, FFIE1, FOVIE1 = (1 << b for b in range(7))
EWGIE, EPVIE, BOFIE, LECIE, ERRIE = 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 15
WKUIE, SLKIE = 1 << 16, 1 << 17
IER_MASK = 0x7F | EWGIE | EPVIE | BOFIE | LECIE | ERRIE | WKUIE | SLKIE
# ESR last error codes
LEC_NONE, LEC_STUFF, LEC_FORM, LEC_ACK, LEC_BIT1, LEC_BIT0, LEC_CRC, LEC_SW = range(8)
# BTR
LBKM, SILM = 1 << 30, 1 << 31
BTR_MASK = 0xC37F_03FF
BTR_RESET_VALUE = 0x0123_0000
# TIxR / RIxR
TXRQ, RTR_BIT, IDE_BIT = 1, 2, 4
# TDTxR
TGT = 1 << 8

# STM32F105 IRQ numbers (RM0008 Table 61): TX, RX0, RX1, SCE
CAN1_IRQS = (19, 20, 21, 22)
CAN2_IRQS = (63, 64, 65, 66)
# RCC_APB1ENR / APB1RSTR bits
CAN1_RCC_BIT, CAN2_RCC_BIT = 25, 26


class Frame:
    """A CAN frame: 11- or 29-bit id, data (0..8 bytes), the DLC as sent
    (0..15; above 8 the frame still carries 8 bytes), remote flag."""
    __slots__ = ("id", "ext", "rtr", "dlc", "data")

    def __init__(self, id, data=b"", ext=False, rtr=False, dlc=None):
        self.id = id & (0x1FFFFFFF if ext else 0x7FF)
        self.ext = bool(ext)
        self.rtr = bool(rtr)
        self.dlc = len(data) if dlc is None else dlc & 0xF
        self.data = b"" if rtr else bytes(data[:min(self.dlc, 8)]).ljust(min(self.dlc, 8), b"\0")

    def id_reg(self):
        """The identifier as TIxR/RIxR hold it (bits 31:1)."""
        if self.ext:
            return (self.id << 3) | IDE_BIT | (RTR_BIT if self.rtr else 0)
        return (self.id << 21) | (RTR_BIT if self.rtr else 0)

    @classmethod
    def from_regs(cls, ir, dtr, dlr, dhr):
        ext = bool(ir & IDE_BIT)
        fid = (ir >> 3) & 0x1FFFFFFF if ext else (ir >> 21) & 0x7FF
        dlc = dtr & 0xF
        data = struct.pack("<II", dlr & 0xFFFFFFFF, dhr & 0xFFFFFFFF)
        return cls(fid, data, ext=ext, rtr=bool(ir & RTR_BIT), dlc=dlc)

    def data_regs(self):
        """(DLR, DHR) as the mailbox registers hold the data."""
        return struct.unpack("<II", self.data.ljust(8, b"\0"))

    # The hub's wire format (JSON) and the cansend line format.
    def to_json(self):
        return {"id": self.id, "ext": self.ext, "rtr": self.rtr, "dlc": self.dlc,
                "data": self.data.hex()}

    @classmethod
    def from_json(cls, d):
        return cls(d["id"], bytes.fromhex(d.get("data", "")), ext=d.get("ext", False),
                   rtr=d.get("rtr", False), dlc=d.get("dlc"))

    def line(self):
        """cansend format: 3 hex digits = standard, 8 = extended; R = remote."""
        i = f"{self.id:08X}" if self.ext else f"{self.id:03X}"
        if self.rtr:
            return f"{i}#R{self.dlc if self.dlc else ''}"
        return f"{i}#{self.data.hex()}"

    @classmethod
    def from_line(cls, s):
        i, _, d = s.strip().partition("#")
        ext = len(i) > 3
        if d.upper().startswith("R"):
            n = d[1:]
            return cls(int(i, 16), ext=ext, rtr=True, dlc=int(n, 16) if n else 0)
        return cls(int(i, 16), bytes.fromhex(d), ext=ext)

    def __eq__(self, o):
        return isinstance(o, Frame) and (self.id, self.ext, self.rtr, self.dlc, self.data) == \
            (o.id, o.ext, o.rtr, o.dlc, o.data)

    def __hash__(self):
        return hash((self.id, self.ext, self.rtr, self.dlc, self.data))

    def __repr__(self):
        return f"Frame({self.line()})"


def image32(f):
    """A frame's identifier in the 32-bit filter layout: STID[10:0] EXID[17:0]
    IDE RTR 0 (RM0008 Figure 229)."""
    return f.id_reg()


def image16(f):
    """A frame's identifier in the 16-bit filter layout: STID[10:0] RTR IDE
    EXID[17:15]."""
    if f.ext:
        return ((f.id >> 18) << 5) | (int(f.rtr) << 4) | 8 | ((f.id >> 15) & 7)
    return (f.id << 5) | (int(f.rtr) << 4)


class Filters:
    """The filter banks, in CAN1's register block (RM0008 24.7.4, 24.9.4)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.finit = 1
        self.can2sb = 14
        self.fm1r = self.fs1r = self.ffa1r = self.fa1r = 0
        self.fr = [[0, 0] for _ in range(NBANKS)]

    def read(self, off):
        if off == FMR:
            return 0x2A1C_0000 | (self.can2sb << 8) | self.finit
        if off == FM1R:
            return self.fm1r
        if off == FS1R:
            return self.fs1r
        if off == FFA1R:
            return self.ffa1r
        if off == FA1R:
            return self.fa1r
        if FB <= off < FB + 8 * NBANKS:
            return self.fr[(off - FB) // 8][(off - FB) // 4 & 1]
        return 0

    def write(self, off, v):
        bits = (1 << NBANKS) - 1
        if off == FMR:
            self.finit = v & 1
            self.can2sb = (v >> 8) & 0x3F
        elif off in (FM1R, FS1R, FFA1R):
            if self.finit:      # these change only in filter init mode
                setattr(self, {FM1R: "fm1r", FS1R: "fs1r", FFA1R: "ffa1r"}[off], v & bits)
        elif off == FA1R:
            self.fa1r = v & bits
        elif FB <= off < FB + 8 * NBANKS:
            bank = (off - FB) // 8
            # A bank's registers change only while it is inactive or in
            # filter init mode.
            if self.finit or not (self.fa1r >> bank & 1):
                self.fr[bank][(off - FB) // 4 & 1] = v & 0xFFFFFFFF

    def banks(self, can2):
        """The banks of CAN1 (0..CAN2SB-1) or CAN2 (CAN2SB..27)."""
        sb = min(self.can2sb, NBANKS)
        return range(sb, NBANKS) if can2 else range(0, sb)

    def match(self, frame, can2):
        """(FIFO, FMI) of the filter that takes the frame, or None. Filter
        numbers run per FIFO over the CAN's banks, active or not; a 32-bit
        filter beats a 16-bit one, list beats mask, then the lower number
        (RM0008 Figure 230, "Filter priority rules")."""
        if self.finit:
            return None         # reception is off while the filters are set up
        img32, img16 = image32(frame) & ~1, image16(frame)
        nxt = [0, 0]
        best = None
        for b in self.banks(can2):
            fifo = self.ffa1r >> b & 1
            scale32 = self.fs1r >> b & 1
            listm = self.fm1r >> b & 1
            r1, r2 = self.fr[b]
            first = nxt[fifo]
            if scale32:
                nxt[fifo] += 2 if listm else 1
                hits = ([0] if (img32 ^ r1) & r2 & ~1 == 0 else []) if not listm else \
                    [k for k, r in enumerate((r1, r2)) if img32 == r & ~1]
            else:
                nxt[fifo] += 4 if listm else 2
                if listm:
                    ids = (r1 & 0xFFFF, r1 >> 16, r2 & 0xFFFF, r2 >> 16)
                    hits = [k for k, i in enumerate(ids) if img16 == i]
                else:
                    hits = [k for k, r in enumerate((r1, r2))
                            if (img16 ^ (r & 0xFFFF)) & (r >> 16) == 0]
            if not (self.fa1r >> b & 1) or not hits:
                continue
            fmi = first + hits[0]
            key = (not scale32, not listm, fmi, fifo)
            if best is None or key < best[0]:
                best = (key, fifo, fmi)
        return None if best is None else (best[1], best[2])


class Mailbox:
    __slots__ = ("tir", "tdtr", "tdlr", "tdhr", "state", "seq", "abrq", "t_req")

    def __init__(self):
        self.tir = self.tdtr = self.tdlr = self.tdhr = 0
        self.state = "empty"    # "pending" (waiting for the bus), "tx" (on the bus)
        self.seq = 0
        self.abrq = False
        self.t_req = 0

    def frame(self):
        return Frame.from_regs(self.tir, self.tdtr, self.tdlr, self.tdhr)


class BxCan:
    """One bxCAN controller. `irqs`: its (TX, RX0, RX1, SCE) IRQ numbers.

    Callables (all optional, for the emulator or a test):
      set_level(exc, level)  drive the interrupt line of exception `exc`
                      (16 + IRQ) in the NVIC, as the chip: high while flag
                      AND enable (the fork's ctl_nvic_set_level: pended at
                      the rising edge and again at the handler's return
                      while high). Without it, pulses:
      pend(exc)       pend exception `exc` in the NVIC
      active(exc)     True while that exception is active (its handler runs)
      clocked()       the controller's RCC clock is on (APB1ENR)
      filter_clock()  CAN1's clock is on (the filter banks)
      pclk1()         APB1 clock in Hz (the bit timing)
      now_ns()        guest time in ns
    """

    def __init__(self, name, irqs, filters=None, own_filters=False, can2=False,
                 pend=None, active=None, clocked=None, filter_clock=None,
                 pclk1=None, now_ns=None, set_level=None):
        self.name = name
        self.size = 0x400
        self.irqs = tuple(16 + i for i in irqs)
        self.filters = filters
        self.own_filters = own_filters
        self.can2 = can2
        self.pend = pend or (lambda exc: None)
        self.active = active or (lambda exc: False)
        self.set_level = set_level
        self._levels = [False] * 4  # the lines as last driven (set_level)
        self.clocked = clocked or (lambda: True)
        self.filter_clock = filter_clock or (lambda: True)
        self.pclk1 = pclk1 or (lambda: 24_000_000)
        self.now_ns = now_ns or (lambda: 0)
        self.bus = None         # the hub port (can_hub_client.HubClient) or None
        self.tx_log = []        # (id, data) of every frame sent, as before
        # What became of the frames that reached the controller: stored in
        # a FIFO, rejected by the filters (or FINIT), lost to an overrun, or
        # not taken at all (no clock, not in normal mode, loop-back).
        self.rx_stats = {"fifo": 0, "filtered": 0, "overrun": 0, "off": 0}
        self._seq = 0
        self.reset()

    # ------------------------------------------------------------ state ----

    def reset(self):
        """Hardware reset values (RCC reset, MCR.RESET, power on). The filter
        banks are CAN1's registers: an RCC reset of CAN1 resets them too
        (rcc_reset), MCR.RESET does not."""
        self.mcr = MCR_RESET_VALUE
        self.mode = "sleep"
        self.msr_flags = 0                  # ERRI, WKUI, SLAKI
        self.tsr_flags = 0                  # RQCP/TXOK/ALST/TERR at bit 8 n
        self.mb = [Mailbox() for _ in range(3)]
        self.fifo = [deque(), deque()]
        self.rf_flags = [0, 0]              # FULL, FOVR
        self.ier = 0
        self.tec = self.rec = 0
        self.lec = LEC_NONE
        self.boff = False
        self.btr = BTR_RESET_VALUE
        self._last_out = [None, None]       # last FIFO output mailbox read
        # For the hub: mode changes, requests and aborts since the last report.
        self.modes = []
        self.tx_req = []
        self.ops = []
        self.resets = []

    def rcc_reset(self):
        """APB1RSTR: back to reset values, the filter banks with CAN1."""
        if self.bus is not None:
            self.resets.append(self.now_ns())
        self.reset()
        if self.own_filters and self.filters is not None:
            self.filters.reset()
        self.modes.append((self.now_ns(), self.mode))
        self.update_irqs()                  # IER 0: every line low

    @property
    def legacy(self):
        return self.bus is None

    def bit_ns(self):
        """Nominal bit time from BTR and PCLK1 (RM0008 24.7.7)."""
        brp = (self.btr & 0x3FF) + 1
        ts1 = ((self.btr >> 16) & 0xF) + 1
        ts2 = ((self.btr >> 20) & 0x7) + 1
        return round(1e9 * brp * (1 + ts1 + ts2) / self.pclk1())

    def timer(self, t_ns):
        """TTCM: the 16-bit counter of bit times (0 without TTCM)."""
        if not self.mcr & TTCM:
            return 0
        return (t_ns // max(1, self.bit_ns())) & 0xFFFF

    # -------------------------------------------------------- registers ----

    def read(self, offset, size):
        if not self.clocked():
            return 0
        v = self._read32(offset & ~3)
        return v >> (8 * (offset & 3))

    def _read32(self, off):
        if off == MCR:
            return self.mcr
        if off == MSR:
            return (self.msr_flags | (INAK if self.mode == "init" else 0)
                    | (SLAK if self.mode == "sleep" else 0) | SAMP | RXPIN)
        if off == TSR:
            return TSR_RESET_VALUE if self.legacy else self._tsr()
        if off in (RF0R, RF1R):
            n = (off - RF0R) // 4
            return len(self.fifo[n]) | self.rf_flags[n]
        if off == IER:
            return self.ier
        if off == ESR:
            return ((self.tec >= 96 or self.rec >= 96) | (self.tec > 127 or self.rec > 127) << 1
                    | self.boff << 2 | self.lec << 4 | (self.tec & 0xFF) << 16
                    | (self.rec & 0xFF) << 24)
        if off == BTR:
            return self.btr
        if TX_MB <= off < TX_MB + 0x30:
            m = self.mb[(off - TX_MB) >> 4]
            r = (off >> 2) & 3
            if r == 0:
                return (m.tir & ~TXRQ) | (TXRQ if m.state != "empty" else 0)
            return (m.tdtr, m.tdlr, m.tdhr)[r - 1]
        if RX_MB <= off < RX_MB + 0x20:
            n = (off - RX_MB) >> 4
            out = self.fifo[n][0] if self.fifo[n] else None
            if out is None:
                return 0
            f, fmi, time = out
            r = (off >> 2) & 3
            if r == 0:
                return f.id_reg()
            if r == 1:
                return f.dlc | fmi << 8 | time << 16
            return f.data_regs()[r - 2]
        if FMR <= off < FB + 8 * NBANKS:
            return self.filters.read(off) if self.own_filters and self.filters else 0
        return 0

    def write(self, offset, size, value):
        if not self.clocked():
            return
        off = offset & ~3
        if size < 4:  # a byte/halfword store: merge into the word
            sh = 8 * (offset & 3)
            m = ((1 << (8 * size)) - 1) << sh
            value = (self._read32(off) & ~m) | ((value << sh) & m)
        value &= 0xFFFFFFFF
        if off == MCR:
            self._write_mcr(value)
        elif off == MSR:
            self.msr_flags &= ~(value & (ERRI | WKUI | SLAKI))
        elif off == TSR:
            if not self.legacy:
                self._write_tsr(value)
        elif off in (RF0R, RF1R):
            n = (off - RF0R) // 4
            self.rf_flags[n] &= ~(value & (FULL | FOVR))
            if value & RFOM and self.fifo[n]:
                self.fifo[n].popleft()
        elif off == IER:
            self.ier = value & IER_MASK
        elif off == ESR:
            self.lec = (value >> 4) & 7      # LEC is software-writable
        elif off == BTR:
            if self.mode == "init":         # BTR changes in init mode only
                self.btr = value & BTR_MASK
        elif TX_MB <= off < TX_MB + 0x30:
            self._write_mailbox((off - TX_MB) >> 4, (off >> 2) & 3, value)
        elif FMR <= off < FB + 8 * NBANKS:
            if self.own_filters and self.filters:
                self.filters.write(off, value)
        self.update_irqs()

    def _write_mcr(self, v):
        if v & MCR_RESET:
            # Software master reset: reset values, sleep mode (RESET reads 0).
            if self.bus is not None:
                self.resets.append(self.now_ns())
            self.reset()
            self.modes.append((self.now_ns(), self.mode))
            return
        self.mcr = v & MCR_MASK
        inrq, sleep = v & INRQ, v & SLEEP
        new = self.mode
        if inrq and not sleep:
            new = "init"
        elif sleep and not inrq:
            new = "sleep"
        elif not sleep and not inrq:
            new = "normal"      # after 11 recessive bits: at once here
        # (INRQ and SLEEP both set: no transition, RM0008 Figure 222.)
        if new != self.mode:
            self._set_mode(new)

    def _set_mode(self, new):
        old, self.mode = self.mode, new
        if new == "sleep" and self.ier & SLKIE:
            self.msr_flags |= SLAKI
        if old == "sleep":
            self.msr_flags &= ~SLAKI        # cleared with SLAK
        self.modes.append((self.now_ns(), new))

    # ------------------------------------------------------------ TX side --

    def _write_mailbox(self, n, r, v):
        m = self.mb[n]
        if m.state != "empty":
            return                  # a pending mailbox is write-protected
        if r == 0:
            m.tir = v & ~TXRQ
            if v & TXRQ:
                self._request(n)
        elif r == 1:
            m.tdtr = (m.tdtr & 0xFFFF0000) | (v & (0xF | TGT))  # TIME is read-only
        elif r == 2:
            m.tdlr = v
        else:
            m.tdhr = v

    def _request(self, n):
        m = self.mb[n]
        if self.legacy:
            # No bus: the frame is sent the moment it is requested; the
            # mailbox stays empty (the emulator's model before bxcan.py).
            self._log_tx(TX_MB + 0x10 * n)
            if self.btr & LBKM:
                self.receive(m.frame(), self.now_ns(), own=True)
            return
        self._seq += 1
        m.state, m.seq, m.abrq, m.t_req = "pending", self._seq, False, self.now_ns()
        if self.btr & LBKM:
            # Loop-back: the frame comes back to this controller and counts
            # as sent, whatever the bus does (no acknowledge needed). It does
            # not go to the hub.
            self._complete(n, ok=True, t=m.t_req)
            self.receive(m.frame(), m.t_req, own=True)
            return
        f = m.frame()
        self.tx_req.append({"mb": n, "seq": m.seq, "t": m.t_req, "tgt": bool(m.tdtr & TGT),
                            **f.to_json()})

    def _complete(self, n, ok, t=None):
        """Mailbox n is empty again: sent (ok) or failed / aborted."""
        m = self.mb[n]
        sh = 8 * n
        if ok:
            self.tsr_flags |= TXOK << sh
            if self.mcr & TTCM and t is not None:
                m.tdtr = (m.tdtr & 0xFFFF) | self.timer(t) << 16
            self._log_tx(TX_MB + 0x10 * n)
        else:
            self.tsr_flags &= ~(TXOK << sh)
        self.tsr_flags |= RQCP << sh
        m.state, m.abrq = "empty", False

    def _write_tsr(self, v):
        for n in range(3):
            sh = 8 * n
            if v & (RQCP << sh):        # clears RQCP, TXOK, ALST, TERR
                self.tsr_flags &= ~((RQCP | TXOK | ALST | TERR) << sh)
            if v & (ABRQ << sh):
                m = self.mb[n]
                if m.state == "pending":
                    self.ops.append({"op": "abort", "mb": n, "seq": m.seq, "t": self.now_ns()})
                    self._complete(n, ok=False)
                elif m.state == "tx":
                    # On the bus: ends after this attempt (no retry).
                    m.abrq = True
                    self.ops.append({"op": "abort", "mb": n, "seq": m.seq, "t": self.now_ns()})

    def _prio(self, n):
        """Transmit priority of a pending mailbox (lower goes first): by
        identifier, then mailbox number (TXFP=0); by request order (TXFP=1)."""
        m = self.mb[n]
        if self.mcr & TXFP:
            return (m.seq,)
        return (arb_key(m.frame()), n)

    def _tsr(self):
        v = self.tsr_flags
        empty = [n for n in range(3) if self.mb[n].state == "empty"]
        busy = [n for n in range(3) if self.mb[n].state != "empty"]
        for n in empty:
            v |= 1 << (26 + n)              # TMEn
        for n in busy:
            if self.mb[n].abrq:
                v |= ABRQ << (8 * n)
        lowest = max(busy, key=self._prio) if busy else None
        if len(busy) > 1:
            v |= 1 << (29 + lowest)          # LOWn
        code = empty[0] if empty else lowest
        return v | code << 24

    def _log_tx(self, tir_offset):
        """A frame went out: log it (the "CAN TX" line and tx_log, as the
        emulator always did; emu_bridge --can hooks this)."""
        m = self.mb[(tir_offset - TX_MB) >> 4]
        f = m.frame()
        self.tx_log.append((f.id, f.data))
        log.info(f"  CAN TX {self.name}: ID=0x{f.id:03X} [{f.dlc}] {f.data.hex()}")

    # ------------------------------------------------------------ RX side --

    def receive(self, frame, t_ns=None, own=False):
        """A frame on the bus reached this controller (start of frame at
        t_ns): through the filters into a FIFO. Returns the (FIFO, FMI) or
        None. `own`: the controller's own frame in loop-back mode."""
        if not self.clocked() or not self.filter_clock():
            self.rx_stats["off"] += 1
            return None
        if self.mode == "sleep":
            self.rx_stats["off"] += 1
            self.msr_flags |= WKUI          # a start of frame while asleep
            if self.mcr & AWUM:
                self.mcr &= ~SLEEP
                self._set_mode("normal")    # wakes up; this frame is lost
            self.update_irqs()
            return None
        if self.mode != "normal" or self.btr & LBKM and not own:
            self.rx_stats["off"] += 1       # (loop-back: the RX pin is ignored)
            return None
        hit = self.filters.match(frame, self.can2) if self.filters is not None else None
        if hit is None:
            self.rx_stats["filtered"] += 1
            return None
        fifo, fmi = hit
        entry = (frame, fmi, self.timer(self.now_ns() if t_ns is None else t_ns))
        q = self.fifo[fifo]
        if len(q) < 3:
            q.append(entry)
            self.rx_stats["fifo"] += 1
            if len(q) == 3:
                self.rf_flags[fifo] |= FULL
        else:
            self.rf_flags[fifo] |= FOVR
            self.rx_stats["overrun"] += 1
            if not self.mcr & RFLM:
                q[-1] = entry               # the last message is overwritten
        self.update_irqs()
        return hit

    # ------------------------------------------------------- interrupts ----

    def lines(self):
        """Levels of the (TX, RX0, RX1, SCE) interrupt lines."""
        ier = self.ier
        tx = bool(ier & TMEIE and self.tsr_flags & (RQCP | RQCP << 8 | RQCP << 16))
        rx = []
        for n, (fmp, ff, fov) in enumerate(((FMPIE0, FFIE0, FOVIE0), (FMPIE1, FFIE1, FOVIE1))):
            rx.append(bool(ier & fmp and self.fifo[n] or ier & ff and self.rf_flags[n] & FULL
                           or ier & fov and self.rf_flags[n] & FOVR))
        f = self.msr_flags
        sce = bool(ier & ERRIE and f & ERRI or ier & WKUIE and f & WKUI or ier & SLKIE and f & SLAKI)
        return (tx, rx[0], rx[1], sce)

    def update_irqs(self):
        """With set_level: drive each line that changed. Without: pend every
        line that is high, unless its handler is running (a level interrupt
        pends again when its handler returns: tick() does it at the next
        batch)."""
        if self.set_level is not None:
            for k, (exc, high) in enumerate(zip(self.irqs, self.lines())):
                if high != self._levels[k]:
                    self._levels[k] = high
                    self.set_level(exc, high)
            return
        for exc, high in zip(self.irqs, self.lines()):
            if high and not self.active(exc):
                self.pend(exc)

    def tick(self):
        self.update_irqs()

    # ---------------------------------------------------------- the hub ----

    def params(self):
        return {"txfp": bool(self.mcr & TXFP), "nart": bool(self.mcr & NART),
                "abom": bool(self.mcr & ABOM), "silent": bool(self.btr & SILM),
                "loopback": bool(self.btr & LBKM), "bit_ns": self.bit_ns(),
                "ttcm": bool(self.mcr & TTCM), "clocked": bool(self.clocked())}

    def take_report(self):
        """What the hub needs for the quantum that just ended: requests,
        aborts, mode changes, resets (node time, ns), the error state."""
        r = {"mode": self.mode, "modes": self.modes, "tx": self.tx_req, "ops": self.ops,
             "resets": self.resets, "tec": self.tec, "rec": self.rec, "boff": self.boff,
             "pending": [[n, m.seq] for n, m in enumerate(self.mb) if m.state != "empty"],
             "rx_stats": dict(self.rx_stats),
             **self.params()}
        self.modes, self.tx_req, self.ops, self.resets = [], [], [], []
        return r

    def apply(self, events):
        """The hub's outcomes for the last quantum, in time order (node time):
          {"k": "tx", "mb", "seq", "state": "empty"|"pending"|"tx",
           "ok": last attempt sent, "alst", "terr": seen this quantum, "t"}
          {"k": "rx", "t", frame fields}
          {"k": "err", "tec", "rec", "boff", "lec", "lec_err": an error with
           LEC was detected, "rose": ["ewg", "epv", "boff"]}"""
        for ev in events:
            k = ev["k"]
            if k == "tx":
                n = ev["mb"]
                m = self.mb[n]
                if m.state == "empty" or m.seq != ev["seq"]:
                    continue                # aborted or reset meanwhile
                sh = 8 * n
                if ev.get("alst"):
                    self.tsr_flags |= ALST << sh
                if ev.get("terr"):
                    self.tsr_flags |= TERR << sh
                if ev["state"] == "empty":
                    self._complete(n, ok=ev["ok"], t=ev.get("t"))
                else:
                    if "ok" in ev and not ev["ok"]:
                        self.tsr_flags &= ~(TXOK << sh)
                    m.state = ev["state"]
            elif k == "rx":
                self.receive(Frame.from_json(ev), ev.get("t"))
            elif k == "err":
                self.tec, self.rec, self.boff = ev["tec"], ev["rec"], ev["boff"]
                if "lec" in ev:
                    self.lec = ev["lec"]
                rose = set(ev.get("rose", ()))
                if (ev.get("lec_err") and self.ier & LECIE or "ewg" in rose and self.ier & EWGIE
                        or "epv" in rose and self.ier & EPVIE or "boff" in rose and self.ier & BOFIE):
                    self.msr_flags |= ERRI
        self.update_irqs()


def arb_key(f):
    """Arbitration order of a frame (lower wins): the bits of the
    arbitration field, dominant 0 first. Standard: ID[10:0] RTR IDE=0;
    extended: ID[28:18] SRR=1 IDE=1 ID[17:0] RTR. A standard frame beats an
    extended one with the same base ID; a data frame beats a remote one."""
    if f.ext:
        return (f.id >> 18) << 21 | 1 << 20 | 1 << 19 | (f.id & 0x3FFFF) << 1 | int(f.rtr)
    return f.id << 21 | int(f.rtr) << 20
