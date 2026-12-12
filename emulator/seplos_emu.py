#!/usr/bin/env python3
"""
Seplos BMS 48200 V1.43l Firmware Emulator
STM32F103VC (ARM Cortex-M3) using Unicorn Engine (QEMU CPU core)

Emulates the STM32F103VC peripherals required by the Seplos BMS firmware:
  RCC, Flash, GPIO (A-E), DMA, ADC, I2C (bit-bang), USART/UART, CAN, Timers,
  SysTick, NVIC, SCB, AFIO, EXTI

Provides a simulated 8-cell LiFePO4 battery pack with configurable
cell voltages, temperatures, and current.

Usage (the patched engine and the venv: README.md):
    uv run --no-sync seplos_emu.py <firmware: ELF, Intel HEX or .ehex> [--trace] [--verbose]
"""

import struct
import sys
import os
import json
import time
import argparse
import logging
from pathlib import Path
from collections import defaultdict

from display import CLIDisplay, LEDBarTracker, read_bms_telemetry, DisplayBusMaster, RTTReader, DefmtDecoder
from scenarios import ScenarioRunner
from recorder import Recorder
from gdbstub import GDBStub
from lcd_client import LcdClient
from ble_module import BleModule
import bxcan
import board as boards

from unicorn import *
from unicorn.arm_const import *

log = logging.getLogger("seplos_emu")

# =============================================================================
# STM32F103VC Memory Map
# =============================================================================
FLASH_BASE      = 0x08000000
FLASH_SIZE      = 0x00040000   # 256KB
SRAM_BASE       = 0x20000000
SRAM_SIZE       = 0x00010000   # 64KB SRAM (0x20000000-0x2000FFFF) — V1.5D needs full range
PERIPH_BASE     = 0x40000000
PERIPH_SIZE     = 0x00100000   # Map full 1MB peripheral space to avoid UC_ERR_MAP
SCS_BASE        = 0xE0000000
SCS_SIZE        = 0x00100000

# Peripheral base addresses
TIM2_BASE       = 0x40000000
TIM3_BASE       = 0x40000400
TIM4_BASE       = 0x40000800
USART2_BASE     = 0x40004400
USART3_BASE     = 0x40004800
UART4_BASE      = 0x40004C00
BKP_BASE        = 0x40006C00      # the backup registers: DR1-DR10, RTCCR, CR, CSR, DR11-DR42
BKP_SIZE        = 0xC0
BD_SIZE         = BKP_SIZE + 4    # the backup domain as saved: BKP, then RCC_BDCR
PWR_BASE        = 0x40007000
# SCB CPUID profiles (--cpuid)
CPUIDS = {"clone": 0x410FC241, "f105": 0x412FC231}
UART5_BASE      = 0x40005000
I2C1_BASE       = 0x40005400
I2C2_BASE       = 0x40005800
CAN1_BASE       = 0x40006400
CAN2_BASE       = 0x40006800
AFIO_BASE       = 0x40010000
EXTI_BASE       = 0x40010400
GPIOA_BASE      = 0x40010800
GPIOB_BASE      = 0x40010C00
GPIOC_BASE      = 0x40011000
GPIOD_BASE      = 0x40011400
GPIOE_BASE      = 0x40011800
ADC1_BASE       = 0x40012400
ADC2_BASE       = 0x40012800
TIM1_BASE       = 0x40012C00
SPI1_BASE       = 0x40013000
USART1_BASE     = 0x40013800
DMA1_BASE       = 0x40020000
DMA2_BASE       = 0x40020400
RCC_BASE        = 0x40021000
FLASH_IF_BASE   = 0x40022000
IWDG_BASE       = 0x40003000
WWDG_BASE       = 0x40002C00
WWDG_IRQn       = 0

# Known RAM addresses (from Ghidra analysis)
BMS_CONFIG_ADDR     = 0x200032D0
BMS_RUNTIME_ADDR    = 0x200033C0
EEPROM_DATA_ADDR    = 0x200033B4
COULOMB_STATE_ADDR  = 0x200000A8
AFE_CONTEXT_ADDR    = 0x20003E87  # R5 in main loop; +0x194=init_complete

# IRQ numbers (STM32F103)
TIM2_IRQn       = 28
TIM3_IRQn       = 29
USART1_IRQn     = 37
USART2_IRQn     = 38
USART3_IRQn     = 39
UART4_IRQn      = 52
SPI1_IRQn       = 35
CAN1_RX0_IRQn   = 20

# =============================================================================
# Peripheral Models
# =============================================================================

class Peripheral:
    """Base peripheral with register storage."""
    def __init__(self, name, size=0x400):
        self.name = name
        self.size = size
        self.regs = defaultdict(int)

    def read(self, offset, size):
        off = offset & ~3
        val = self.regs[off]
        return val

    def write(self, offset, size, value):
        self.regs[offset & ~3] = value

    def tick(self):
        pass


class RCC(Peripheral):
    """Reset and Clock Control — auto-sets ready bits when oscillators enabled."""
    # Register offsets
    CR      = 0x00
    CFGR    = 0x04
    CIR     = 0x08
    APB2RSTR= 0x0C
    APB1RSTR= 0x10
    AHBENR  = 0x14
    APB2ENR = 0x18
    APB1ENR = 0x1C
    BDCR    = 0x20
    CSR     = 0x24
    CFGR2   = 0x2C  # connectivity line (firmware writes it)

    HSE_HZ = 8_000_000  # the board's crystal
    HSI_HZ = 8_000_000
    # CSR reset flags: LPWR, WWDG, IWDG, SFT, POR, PIN (bits 31..26); RMVF
    RMVF = 1 << 24
    PINRSTF, PORRSTF, SFTRSTF, IWDGRSTF, WWDGRSTF = 1 << 26, 1 << 27, 1 << 28, 1 << 29, 1 << 30
    RESET_FLAGS = 0xFC000000

    def __init__(self, reset_flags=None):
        super().__init__("RCC", 0x30)
        self.regs[self.CR] = 0x00000083  # HSI on + ready + default trim
        # The reset that started this run: power-on unless a system reset
        # (SYSRESETREQ, IWDG) re-executed the emulator. NRST goes low on
        # every reset source, so PINRSTF comes with each.
        self.regs[self.CSR] = (self.PORRSTF | self.PINRSTF) if reset_flags is None else reset_flags
        self.lsi_forced = False  # a started IWDG keeps the LSI on
        # (register, bits set) on an APBxRSTR write: models whose peripheral
        # goes back to reset values (bxcan: CAN1, CAN2)
        self.on_reset = []
        self.on_bdrst = []      # callbacks: RCC_BDCR.BDRST resets the backup domain
        self.on_bdcr = []       # callbacks(value) after a BDCR write (the VBAT file)

    # Ready bit for each oscillator enable bit (CR).
    _READY = ((0, 1), (16, 17), (24, 25), (26, 27), (28, 29))

    def _sws(self):
        return (self.regs.get(self.CFGR, 0) >> 2) & 3

    def _pll_uses_hse(self):
        return self.regs.get(self.CFGR, 0) >> 16 & 1

    def write(self, offset, size, value):
        """The connectivity-line write rules that matter for firmware that
        takes over a running clock tree (the Seplos bootloader leaves its
        48 MHz PLL on, see src/platform/boot.rs reset_core_state):
        - a ready bit follows its enable bit (oscillators start at once);
        - the PLL, and the HSE feeding the system clock, cannot be switched
          off while they are the system clock (RM0008 7.3.1);
        - PLLSRC/PLLXTPRE/PLLMUL and PREDIV1/PREDIV1SRC only change while
          the PLL is off, PREDIV2 while PLL2 and PLL3 are off, PLL2MUL /
          PLL3MUL while that PLL is off (RM0008 7.3.2, 7.3.12);
        - the clock switch (SW -> SWS) only happens to a ready source.
        """
        off = offset & ~3
        old = self.regs.get(off, 0)
        if off == self.CR:
            sws = self._sws()
            if sws == 2:
                value |= 1 << 24  # PLL is the system clock: stays on
                cfgr2 = self.regs.get(self.CFGR2, 0)
                if self._pll_uses_hse():
                    value |= 1 << 16  # ...and its HSE
                    if cfgr2 >> 16 & 1:
                        value |= 1 << 26  # ...and PLL2 behind PREDIV1
            elif sws == 1:
                value |= 1 << 16
            for on, rdy in self._READY:
                value = value | (1 << rdy) if value >> on & 1 else value & ~(1 << rdy)
            self.regs[off] = value
        elif off == self.CFGR:
            if self.regs.get(self.CR, 0) >> 24 & 1:  # PLL on: keep its config
                value = (value & ~0x3F0000) | (old & 0x3F0000)
            cr = self.regs.get(self.CR, 0)
            sw = value & 0x3
            ready = {0: cr >> 1 & 1, 1: cr >> 17 & 1, 2: cr >> 25 & 1}.get(sw, 0)
            sws = sw if ready else (old >> 2) & 3
            self.regs[off] = (value & ~0xC) | (sws << 2)
        elif off == self.CFGR2:
            cr = self.regs.get(self.CR, 0)
            keep = 0
            if cr >> 24 & 1:
                keep |= 0x1000F  # PREDIV1, PREDIV1SRC
            if cr >> 26 & 1 or cr >> 28 & 1:
                keep |= 0xF0  # PREDIV2
            if cr >> 26 & 1:
                keep |= 0xF00  # PLL2MUL
            if cr >> 28 & 1:
                keep |= 0xF000  # PLL3MUL
            self.regs[off] = (value & ~keep) | (old & keep)
        elif off == self.BDCR:
            self.regs[off] = value
            # Auto-ready: LSE ready when enabled
            if value & (1 << 0):  self.regs[off] |= (1 << 1)   # LSERDY
            if value & (1 << 16) and not old & (1 << 16):        # BDRST: the backup domain resets
                for cb in self.on_bdrst:
                    cb()
            for cb in self.on_bdcr:
                cb(self.regs[off])
        elif off == self.CSR:
            # Reset flags (bits 26-31) are set by resets only and cleared by
            # RMVF (bit 24); LSIRDY follows LSION (or a running IWDG).
            flags = 0 if value & self.RMVF else old & self.RESET_FLAGS
            lsi = 1 if value & 1 or self.lsi_forced else 0
            self.regs[off] = flags | (value & 1) | (lsi << 1)
        else:
            if off in (self.APB1RSTR, self.APB2RSTR):
                for cb in self.on_reset:
                    cb(off, value & ~old)
            self.regs[off] = value


def rcc_clocks(rcc):
    """(SYSCLK, HCLK, PCLK1, PCLK2) in Hz from the RCC model's registers
    (connectivity line; the Seplos board's crystal is 8 MHz)."""
    cr, cfgr, cfgr2 = (rcc.regs.get(o, 0) for o in (RCC.CR, RCC.CFGR, RCC.CFGR2))
    sws = (cfgr >> 2) & 3
    if sws == 1:
        sysclk = RCC.HSE_HZ
    elif sws == 2:
        if cfgr >> 16 & 1:  # PLLSRC: PREDIV1
            src = RCC.HSE_HZ
            if cfgr2 >> 16 & 1:  # PREDIV1SRC: PLL2
                m2 = (cfgr2 >> 8) & 0xF
                src = src / (((cfgr2 >> 4) & 0xF) + 1) * (20 if m2 == 15 else m2 + 2)
            src /= (cfgr2 & 0xF) + 1
        else:
            src = RCC.HSI_HZ / 2
        m = (cfgr >> 18) & 0xF
        sysclk = src * (6.5 if m == 13 else m + 2)
    else:
        sysclk = RCC.HSI_HZ
    hpre = (cfgr >> 4) & 0xF
    hclk = sysclk / ((2, 4, 8, 16, 64, 128, 256, 512)[hpre - 8] if hpre >= 8 else 1)
    apb = lambda p: hclk / (1 << (p - 3) if p >= 4 else 1)
    return sysclk, hclk, apb((cfgr >> 8) & 7), apb((cfgr >> 11) & 7)


# UART -> (APB bus 1 or 2)
UART_APB = {0x40013800: 2, 0x40004400: 1, 0x40004800: 1, 0x40004C00: 1, 0x40005000: 1}


UART_BUS_BASES = {"USART2": USART2_BASE, "UART4": UART4_BASE}


def uart_baud(emu, base):
    """The baud rate the firmware actually set on a UART (BRR and the
    emulated clock tree), or None while the UART is not set up."""
    import struct as _st
    brr = _st.unpack("<I", bytes(emu.uc.mem_read(base + 0x08, 4)))[0] & 0xFFFF
    if not brr:
        return None
    _, _, p1, p2 = rcc_clocks(emu.rcc)
    return (p2 if UART_APB.get(base) == 2 else p1) / brr


class FlashInterface(Peripheral):
    """Flash controller. By default every operation completes at once and
    the controller never reports busy (as before). Opt-in, for bootloader
    and update tests (all off by default, so runs stay as they were):

    - timing ("typ" / "max"): a page erase takes 20 / 40 ms, a half-word
      program 52.5 / 70 us (STM32F105 datasheet); SR.BSY is set for that
      long on the guest clock and EOP at its end;
    - zero_ok=False: programming 0x0000 over a non-erased half-word is
      refused too (RM0008 allows it; a clone may not);
    - a flash file (attach_file): the whole 256 KB flash, memory-mapped and
      updated at every erase and program, so a power cycle (a new process)
      starts from what the flash holds, even after a kill;
    - an operation log and cuts: every erase and half-word program is
      operation n (from 1 since power-on); cut=(n, kind, point) ends the
      power (kind "power": the process exits with the flash as left) or
      resets the chip ("reset") at operation n, at its start, middle, end
      or a random point (seeded): a partial erase leaves a random subset of
      the page's half-words erased, a partial program some of the bits it
      clears still at 1.
    """
    TIMING = {"typ": (20_000_000, 52_500), "max": (40_000_000, 70_000)}   # ns: erase, program
    BSY = 1 << 0
    LOCK = 1 << 7
    KEY1, KEY2 = 0x45670123, 0xCDEF89AB
    ACR  = 0x00
    KEYR = 0x04
    SR   = 0x0C
    CR   = 0x10

    AR   = 0x14
    PG, PER, MER, STRT = 1 << 0, 1 << 1, 1 << 2, 1 << 6
    EOP, WRPRTERR, PGERR = 1 << 5, 1 << 4, 1 << 2
    # SEPLOS_FLASH_FAULT (tests of firmware flash writers), comma-separated:
    #   erase_once@ADDR    the first erase of that page does nothing
    #   erase_always@ADDR  no erase of that page ever works
    #   program_once@ADDR  the first halfword programmed there is wrong

    def __init__(self):
        super().__init__("FLASH_IF", 0x20)
        self.regs[self.SR] = 0  # BSY=0 (not busy)
        # FLASH_CR.LOCK (RM0008 3.3.3): set at reset, cleared by KEY1 then
        # KEY2 in FLASH_KEYR, set again by writing it; CR ignores writes
        # while it is set. A wrong key sequence locks the FPEC and CR until
        # the next reset (hard_lock) and is a bus error (on_bus_error: the
        # emulator pends a HardFault).
        self.regs[self.CR] = self.LOCK
        self._key1 = False
        self.hard_lock = False
        self.on_bus_error = None
        self._undo_hooks = {}   # page -> read hook: a rejected store undone before the next load
        self.uc = None          # set by SeplosEmulator: erases need the memory
        self.on_erase = []      # callbacks(page) after a page erase
        self.faults = []
        for f in filter(None, os.environ.get("SEPLOS_FLASH_FAULT", "").split(",")):
            kind, _, addr = f.partition("@")
            self.faults.append([kind, int(addr, 0)])
        self._restore = []      # (addr, old bytes) of rejected program writes
        self.timing = None      # "typ" / "max": BSY on the guest clock
        self.zero_ok = True     # 0x0000 over any half-word (RM0008)
        self.now_ns = None      # guest ns (the engine clock), for timing and the log
        self.busy_until = 0
        self.mirror = None      # mmap of the flash file
        self.ops = 0            # erase / half-word program operations since power-on
        self.t_base = 0         # guest ns before this process (system resets re-execute)
        self.oplog = None       # file: one line per operation
        self.cut = None         # (n, kind, point, seed)
        self.on_cut = None      # callback(kind): ends the power or resets

    def attach_file(self, path, uc, fresh_image):
        """The flash file: loaded into the flash when it exists, else written
        from the flash as loaded; then memory-mapped and kept up to date."""
        import mmap
        size = 0x40000
        if os.path.exists(path) and os.path.getsize(path) == size:
            with open(path, "rb") as f:
                data = f.read()
            uc.mem_write(0x08000000, data)
            uc.mem_write(0x00000000, data)
            print(f"seplos_emu: flash file {path}: flash loaded from it", flush=True)
        else:
            with open(path, "wb") as f:
                f.write(bytes(uc.mem_read(0x08000000, size)))
            print(f"seplos_emu: flash file {path}: created from the image", flush=True)
        self._ff = open(path, "r+b")
        self.mirror = mmap.mmap(self._ff.fileno(), size)

    def _mirror(self, addr, data):
        if self.mirror is not None and 0x08000000 <= addr < 0x08040000:
            o = addr - 0x08000000
            self.mirror[o:o + len(data)] = data

    def _now(self):
        """Guest ns since power-on (t_base: the time before the system resets
        that re-executed this process)."""
        return self.t_base + (self.now_ns() if self.now_ns else 0)

    def _op(self, kind, addr, value):
        """Count an operation and log it; returns its cut point, or None."""
        self.ops += 1
        if self.oplog is not None:
            self.oplog.write(f"{self.ops} {self._now()} {kind} 0x{addr:08X} 0x{value:04X}\n")
            self.oplog.flush()
        if self.cut and self.cut[0] == self.ops:
            return self.cut[2]
        return None

    def _partial(self, point, n):
        """How many of n steps a cut at `point` leaves done, and the RNG."""
        import random
        rng = random.Random(f"{self.cut[3]}:{self.ops}")
        if point == "start":
            return 0, rng
        if point == "end":
            return n, rng
        if point == "mid":
            return n // 2, rng
        return rng.randrange(n + 1), rng

    def _do_cut(self):
        kind = self.cut[1]
        log.warning(f"FLASH CUT at operation {self.ops}: {kind}")
        if self.mirror is not None:
            self.mirror.flush()
        if self.on_cut:
            self.on_cut(kind)

    def _bus_error(self, why):
        log.warning(f"FLASH: {why}: bus error")
        if self.on_bus_error:
            self.on_bus_error()

    def write(self, offset, size, value):
        off = offset & ~3
        if off == self.KEYR:
            if not self.regs[self.CR] & self.LOCK:
                return                          # unlocked: no effect
            if not self.hard_lock and not self._key1 and value == self.KEY1:
                self._key1 = True
            elif not self.hard_lock and self._key1 and value == self.KEY2:
                self._key1 = False
                self.regs[self.CR] &= ~self.LOCK
            else:
                self._key1 = False
                if not self.hard_lock:
                    self.hard_lock = True
                    self._bus_error(f"wrong key sequence (0x{value:08X}): the FPEC and FLASH_CR "
                                    "locked until the next reset")
                else:
                    self._bus_error("FLASH_KEYR written while locked by a wrong key sequence")
            return
        if off == self.CR and self.regs[self.CR] & self.LOCK:
            return                              # locked: CR keeps its value
        if off == self.SR:
            # Write-1-to-clear for error bits
            self.regs[off] &= ~(value & 0x34)
        elif off == self.CR and value & self.STRT and value & (self.PER | self.MER):
            # Erase at once, then as the hardware: STRT clears, EOP sets.
            # (Keeping STRT set made the next read-modify-write of CR erase
            # again -- the page just programmed -- which the Seplos
            # bootloader's WFD loop does: 0x08000830.)
            pages = ([self.regs.get(self.AR, 0) & ~0x7FF] if value & self.PER
                     else range(0x08000000, 0x08040000, 0x800))
            cut = None
            for page in pages:
                cut = self._op("erase", page, 0xFFFF)
                fault = next((f for f in self.faults if f[0].startswith("erase") and f[1] == page), None)
                if fault:
                    log.warning(f"FLASH FAULT: erase of 0x{page:08X} did nothing ({fault[0]})")
                    if fault[0] == "erase_once":
                        self.faults.remove(fault)
                    continue
                if cut is not None and self.cut[1] == "power":
                    # A partial erase: a random subset of the page's half-words.
                    done, rng = self._partial(cut, 0x400)
                    if self.uc is not None:
                        old = bytearray(self.uc.mem_read(page, 0x800))
                        for k in rng.sample(range(0x400), done):
                            old[2 * k:2 * k + 2] = b"\xFF\xFF"
                        self.uc.mem_write(page, bytes(old))
                        self.uc.mem_write(page - 0x08000000, bytes(old))
                        self._mirror(page, bytes(old))
                    self._do_cut()
                    return
                if self.uc is not None and 0x08000000 <= page < 0x08040000:
                    self.uc.mem_write(page, b"\xFF" * 0x800)
                    self.uc.mem_write(page - 0x08000000, b"\xFF" * 0x800)  # boot alias
                    self._mirror(page, b"\xFF" * 0x800)
                for cb in self.on_erase:
                    cb(page)
                if cut is not None:
                    self._do_cut()                      # a reset after the erase
                    return
            self.regs[off] = value & ~self.STRT
            if self.timing:
                self.busy_until = self._now() + self.TIMING[self.timing][0] * len(pages)
                self.regs[self.SR] = self.regs.get(self.SR, 0) & ~self.EOP   # EOP at the end
            else:
                self.regs[self.SR] = self.regs.get(self.SR, 0) | self.EOP
        else:
            self.regs[off] = value

    def read(self, offset, size):
        off = offset & ~3
        if off == self.SR:
            # EOP and the error flags as set; BSY while an operation runs
            # (with timing), EOP once it has ended.
            sr = self.regs.get(self.SR, 0) & (self.EOP | self.WRPRTERR | self.PGERR)
            if self.timing and self.busy_until:
                if self._now() < self.busy_until:
                    return sr | self.BSY
                self.busy_until = 0
                self.regs[self.SR] = self.regs.get(self.SR, 0) | self.EOP
                sr |= self.EOP
            return sr
        return self.regs[off]

    def flash_store(self, uc, addr, size, value):
        """A store into main flash (UC_HOOK_MEM_WRITE, before it happens).
        As the chip: only with CR.PG, in halfwords, onto erased (0xFFFF)
        halfwords or as 0x0000; otherwise PGERR and the flash keeps its old
        content (restored right after the store, see restore_rejected)."""
        old = bytes(uc.mem_read(addr, size))
        new = value.to_bytes(8, "little")[:size]
        pg = self.regs.get(self.CR, 0) & self.PG
        ok = bool(pg) and size in (2, 4)
        if ok:
            for k in range(0, size, 2):
                o, n = old[k] | old[k + 1] << 8, new[k] | new[k + 1] << 8
                if o != 0xFFFF and (n != 0 or not self.zero_ok):
                    ok = False
        if ok and (self.oplog is not None or self.cut or self.timing or self.mirror is not None):
            if self._program_ops(uc, addr, old, new):
                return
        fault = next((f for f in self.faults if f[0] == "program_once" and addr <= f[1] < addr + size), None)
        if ok and fault:
            self.faults.remove(fault)
            log.warning(f"FLASH FAULT: program at 0x{fault[1]:08X} stored a wrong value")
            bad = bytearray(new)
            bad[fault[1] - addr] ^= 0x5A
            self._restore.append((addr, bytes(bad)))
            self._undo_before_next_read(addr)
            self._mirror(addr, bytes(bad))
        elif not ok:
            log.warning(f"flash store 0x{addr:08X} size {size} rejected "
                        f"({'no PG' if not pg else 'not erased'}): PGERR, flash unchanged")
            self.regs[self.SR] = self.regs.get(self.SR, 0) | self.PGERR
            self._restore.append((addr, old))
            self._undo_before_next_read(addr)

    def _program_ops(self, uc, addr, old, new):
        """The bookkeeping of an accepted program: an operation per half-word,
        the mirror, BSY; a cut at one of them. True when the store must not
        stand as written (a partial program: the result goes in afterwards,
        as a rejected store's old content does)."""
        result = bytearray(new)
        cut_now = False
        for k in range(0, len(new), 2):
            hw = new[k] | new[k + 1] << 8
            point = self._op("program", addr + k, hw)
            if point is not None:
                if self.cut[1] == "power":
                    # A partial program: some bits it clears are still 1.
                    o = old[k] | old[k + 1] << 8
                    clears = [b for b in range(16) if o >> b & 1 and not hw >> b & 1]
                    done, rng = self._partial(point, len(clears))
                    left = set(clears) - set(rng.sample(clears, done))
                    v = hw | sum(1 << b for b in left)
                    result[k:k + 2] = bytes([v & 0xFF, v >> 8])
                    result[k + 2:] = old[k + 2:]        # the rest not reached
                cut_now = True
                break
        self._mirror(addr, bytes(result))
        if cut_now:
            # The store has not happened yet (the hook runs before it): the
            # chip's content as the cut leaves it, for a reset's flash dump.
            uc.mem_write(addr, bytes(result))
            if 0x08000000 <= addr < 0x08040000:
                uc.mem_write(addr - 0x08000000, bytes(result))
        if self.timing:
            self.busy_until = self._now() + self.TIMING[self.timing][1] * (len(new) // 2)
            self.regs[self.SR] = self.regs.get(self.SR, 0) & ~self.EOP
        if cut_now:
            if bytes(result) != bytes(new):
                self._restore.append((addr, bytes(result)))
                self._undo_before_next_read(addr)
            self._do_cut()
            return True
        return False

    def _undo_before_next_read(self, addr):
        """A rejected (or partial) store in the application area, which the
        static read hooks do not cover: a read hook on its page undoes it
        before the next load there and removes itself."""
        uc = self.uc
        if uc is None or not hasattr(uc, "hook_add") or not 0x08008000 <= addr < 0x0803D000:
            return
        page = addr & ~0x7FF
        if page in self._undo_hooks:
            return
        from unicorn import UC_HOOK_MEM_READ

        def hit(uc, access, a, size, value, _ud):
            if self._restore:
                self.restore_rejected(uc)
            h = self._undo_hooks.pop(page, None)
            if h is not None:
                uc.hook_del(h)
        self._undo_hooks[page] = uc.hook_add(UC_HOOK_MEM_READ, hit, begin=page, end=page + 0x7FF)

    def restore_rejected(self, uc):
        """Undo stores flash_store rejected (the store has happened by now)."""
        while self._restore:
            addr, data = self._restore.pop(0)
            uc.mem_write(addr, data)
            if 0x08000000 <= addr < 0x08040000:
                uc.mem_write(addr - 0x08000000, data)


class PWR(Peripheral):
    """The power controller: plain registers (as the backing memory was);
    CR.DBP (bit 8) gates the backup domain's writes (BKP)."""
    CR, CSR = 0x00, 0x04
    DBP = 1 << 8

    def __init__(self):
        super().__init__("PWR", 0x400)

    @property
    def dbp(self):
        return bool(self.regs.get(self.CR, 0) & self.DBP)


class BKP(Peripheral):
    """The backup registers (RM0008 ch. 6), connectivity line: DR1-DR10 at
    0x04-0x28, RTCCR 0x2C, CR 0x30, CSR 0x34, DR11-DR42 at 0x40-0xBC; the
    data registers are 16 bits. As the chip: a write needs the backup
    domain's write access (PWR_CR.DBP) and the peripheral's clock
    (RCC_APB1ENR.BKPEN), else it is ignored (logged once per start); a
    read without the clock gives 0. The content survives a system reset
    (SeplosEmulator saves and restores it), is cleared at power-on unless
    VBAT keeps it (--vbat), and by RCC_BDCR.BDRST."""
    BKPEN = 1 << 27

    def __init__(self, rcc, pwr):
        super().__init__("BKP", 0x400)
        self.rcc, self.pwr = rcc, pwr
        self.data = bytearray(BKP_SIZE)
        self.on_store = None        # callback(offset, bytes): the VBAT file
        self._warned = False

    @staticmethod
    def _mask(off):
        if 0x04 <= off <= 0x28 or 0x40 <= off <= 0xBC:
            return 0xFFFF           # DRx
        return {0x2C: 0x3FF, 0x30: 0x3, 0x34: 0x3}.get(off, 0)

    def _clocked(self):
        return bool(self.rcc.regs.get(RCC.APB1ENR, 0) & self.BKPEN)

    def read(self, offset, size):
        off = offset & ~3
        if off >= BKP_SIZE or not self._clocked():
            return 0
        v = int.from_bytes(self.data[off:off + 4], "little")
        return v >> (8 * (offset & 3))

    def write(self, offset, size, value):
        off = offset & ~3
        if off >= BKP_SIZE:
            return
        if not (self._clocked() and self.pwr.dbp):
            if not self._warned:
                self._warned = True
                why = " and ".join(x for x, ok in (("BKPEN", self._clocked()), ("DBP", self.pwr.dbp)) if not ok)
                log.warning(f"BKP+0x{off:02X} write 0x{value:X} ignored: no {why} (logged once)")
            return
        if size < 4:
            sh = 8 * (offset & 3)
            old = int.from_bytes(self.data[off:off + 4], "little")
            m = ((1 << (8 * size)) - 1) << sh
            value = (old & ~m) | ((value << sh) & m)
        b = (value & self._mask(off)).to_bytes(4, "little")
        self.data[off:off + 4] = b
        if self.on_store:
            self.on_store(off, b)

    def load(self, data):
        self.data[:] = bytes(data[:BKP_SIZE]).ljust(BKP_SIZE, b"\0")

    def nonzero(self):
        """{"DRn": value} of the data registers that are not 0."""
        out = {}
        for n in range(1, 43):
            off = 4 * n if n <= 10 else 0x40 + 4 * (n - 11)
            v = int.from_bytes(self.data[off:off + 2], "little")
            if v:
                out[f"DR{n}"] = v
        return out


class IWDG(Peripheral):
    """STM32F1 independent watchdog at 0x40003000: KR, PR, RLR, SR.

    On the LSI (40 kHz) of the guest clock (now(), seconds). KR 0xCCCC
    starts it (it cannot be stopped again, and keeps the LSI on), 0xAAAA
    reloads the counter from RLR, 0x5555 opens PR/RLR for writing until any
    other key. The counter starts from 0xFFF unless reloaded first; it runs
    out 4 * 2^PR * (count + 1) / 40 kHz after the start or the last reload
    (expired()), and then the chip resets. A PR or RLR write sets PVU / RVU
    in SR for the 5 LSI periods the update takes (RM0008 19.4).
    """
    KR, PR, RLR, SR = 0x00, 0x04, 0x08, 0x0C
    LSI_HZ = 40000

    def __init__(self, now, rcc=None):
        super().__init__("IWDG", 0x10)
        self.now = now
        self.rcc = rcc
        self.regs[self.RLR] = 0xFFF
        self.started = False
        self.unlocked = False
        self.load = 0xFFF        # counter value at the start / last reload
        self.deadline = None     # guest time it runs out
        self._busy = [0.0, 0.0]  # PVU, RVU end times

    def timeout_s(self):
        return 4 * (1 << min(self.regs[self.PR] & 7, 6)) * (self.load + 1) / self.LSI_HZ

    def _restart_count(self):
        if self.started:
            self.deadline = self.now() + self.timeout_s()

    def read(self, offset, size):
        off = offset & ~3
        if off == self.SR:
            t = self.now()
            return (1 if t < self._busy[0] else 0) | (2 if t < self._busy[1] else 0)
        if off == self.KR:
            return 0
        return self.regs[off]

    def write(self, offset, size, value):
        off = offset & ~3
        v = value & 0xFFFF
        if off == self.KR:
            self.unlocked = v == 0x5555
            if v == 0xAAAA:
                self.load = self.regs[self.RLR] & 0xFFF
                self._restart_count()
            elif v == 0xCCCC and not self.started:
                self.started = True
                if self.rcc is not None:
                    self.rcc.lsi_forced = True
                    self.rcc.regs[RCC.CSR] |= 1 << 1  # LSIRDY
                self._restart_count()
                log.info(f"IWDG started: timeout {self.timeout_s() * 1000:.0f} ms")
        elif off in (self.PR, self.RLR):
            if self.unlocked:
                self.regs[off] = v & (7 if off == self.PR else 0xFFF)
                self._busy[0 if off == self.PR else 1] = self.now() + 5 / self.LSI_HZ
        else:
            self.regs[off] = value

    def expired(self):
        return self.deadline is not None and self.now() >= self.deadline


class WWDG(Peripheral):
    """STM32F1 window watchdog at 0x40002C00 (RM0008 20): CR (T[6:0],
    WDGA bit7), CFR (W[6:0], WDGTB bits 8:7, EWI bit9), SR (EWIF bit0).

    Its clock is PCLK1 (pclk1(), from the RCC configuration the firmware
    set) and runs only with RCC_APB1ENR WWDGEN (bit 11; writes are ignored
    without it). With WDGA set the counter T counts down at
    PCLK1 / 4096 / 2^WDGTB on the guest clock (now(), seconds); WDGA cannot
    be cleared by software. A reset (poll() returns "reset") comes when T6
    clears (0x40 -> 0x3F) or when CR is written while the counter is above
    W (a refresh outside the window); with EWI the counter reaching 0x40 sets
    EWIF and pends WWDG_IRQn (poll() returns "ewi" once per pass).
    """
    CR, CFR, SR = 0x00, 0x04, 0x08

    def __init__(self, now, pclk1, clock_on, set_level=None):
        super().__init__("WWDG", 0x0C)
        self.now, self.pclk1, self.clock_on = now, pclk1, clock_on
        self.set_level = set_level      # the NVIC line: EWIF & EWI, as on the chip
        self._level = False
        self.regs[self.CR] = 0x7F
        self.regs[self.CFR] = 0x7F
        self.enabled = False
        self.t0, self.c0 = now(), 0x7F  # counter c0 at guest time t0
        self.ewi_done = False
        self.reset_now = False

    def _rate(self):
        return self.pclk1() / (4096 << ((self.regs[self.CFR] >> 7) & 3))

    def counter(self):
        if not self.enabled:
            return self.c0
        return self.c0 - int((self.now() - self.t0) * self._rate())

    def _rebase(self, c):
        self.t0, self.c0 = self.now(), c

    def read(self, offset, size):
        off = offset & ~3
        if off == self.CR:
            return (0x80 if self.enabled else 0) | (max(self.counter(), 0) & 0x7F)
        return self.regs[off]

    def write(self, offset, size, value):
        if not self.clock_on():
            return
        off = offset & ~3
        if off == self.CR:
            if self.enabled and self.counter() > (self.regs[self.CFR] & 0x7F):
                self.reset_now = True  # refreshed outside the window
            if value & 0x80:
                self.enabled = True
            self._rebase(value & 0x7F)
            self.ewi_done = False
            if self.enabled and not value & 0x40:
                self.reset_now = True  # T6 written as 0
        elif off == self.CFR:
            self._rebase(self.counter())
            self.regs[off] = value & 0x3FF
        elif off == self.SR:
            self.regs[off] = self.regs[off] & value & 1  # EWIF: write 0 clears
        else:
            self.regs[off] = value
        self.update_line()

    def update_line(self):
        if self.set_level is None:
            return
        high = bool(self.regs[self.SR] & 1 and self.regs[self.CFR] & (1 << 9))
        if high != self._level:
            self._level = high
            self.set_level(16 + WWDG_IRQn, high)

    def poll(self):
        """Called every batch: None, "ewi" or "reset"."""
        if self.reset_now:
            return "reset"
        if not self.enabled or not self.clock_on():
            if self.enabled:
                self._rebase(self.counter())  # no clock: the counter stops
            return None
        c = self.counter()
        if c <= 0x40 and not self.ewi_done and self.regs[self.CFR] & (1 << 9):
            # The interrupt can only be pended between batches (0.42 ms of
            # guest time, 2.5 counts at WDGTB 0): the count is held at 0x40
            # until then, so the handler keeps the one count the chip gives it.
            self.ewi_done = True
            self.regs[self.SR] |= 1
            self._rebase(0x40)
            if self.set_level is not None:
                self.update_line()          # the line, not a pulse
                return None
            return "ewi"
        if c < 0x40:
            return "reset"
        return None


class I2CBus:
    """GPIO-level I2C bus model.

    Watches SDA/SCL pin changes on a GPIO port and emulates I2C slave
    devices. Tracks the I2C protocol state machine (START, address,
    data, ACK, STOP) and drives the SDA line via the GPIO IDR register
    to respond with data from attached slave devices.
    """

    # I2C states
    IDLE = 0
    ADDR = 1       # Receiving address byte
    ADDR_ACK = 2   # Sending ACK for address
    DATA_WR = 3    # Receiving data from master
    DATA_WR_ACK = 4
    DATA_RD = 5    # Sending data to master
    DATA_RD_ACK = 6

    def __init__(self, name, sda_bit, scl_bit):
        self.name = name
        self.sda_bit = sda_bit  # e.g., 0x04 for PE2
        self.scl_bit = scl_bit  # e.g., 0x08 for PE3
        self.slaves = {}        # addr -> I2CSlave
        self.state = self.IDLE
        self.bit_count = 0
        self.shift_reg = 0
        self.active_slave = None
        self.is_read = False
        self.prev_sda = 1
        self.prev_scl = 1
        self._first_update = True
        self.slave_sda = 1      # What the slave drives on SDA

    def is_active(self):
        """True if an I2C transaction is in progress (between START and STOP)."""
        return self.state != self.IDLE

    def attach(self, addr, slave):
        """Attach a slave device at the given 7-bit I2C address."""
        self.slaves[addr] = slave

    def update(self, odr):
        """Called when GPIO ODR changes. Tracks SDA/SCL transitions."""
        sda = 1 if (odr & self.sda_bit) else 0
        scl = 1 if (odr & self.scl_bit) else 0

        # Sync prev state on first call to avoid false transitions
        # from the gap between I2C bus init (prev=1,1) and GPIO init (ODR=0)
        if self._first_update:
            self._first_update = False
            self.prev_sda = sda
            self.prev_scl = scl
            return

        # Detect START: SDA falls while SCL is already high
        # (require prev_scl==1 so simultaneous SDA+SCL changes
        #  are treated as clock edges, not false START/STOP)
        if self.prev_sda == 1 and sda == 0 and scl == 1 and self.prev_scl == 1:
            self.state = self.ADDR
            self.bit_count = 0
            self.shift_reg = 0
            self.slave_sda = 1

        # Detect STOP: SDA rises while SCL is already high
        elif self.prev_sda == 0 and sda == 1 and scl == 1 and self.prev_scl == 1:
            if self.active_slave:
                self.active_slave.i2c_stop()
            self.state = self.IDLE
            self.active_slave = None
            self.slave_sda = 1

        # SCL rising edge: clock data
        elif self.prev_scl == 0 and scl == 1:
            self._on_scl_rise(sda)

        # SCL falling edge: set up response data
        elif self.prev_scl == 1 and scl == 0:
            self._on_scl_fall()

        self.prev_sda = sda
        self.prev_scl = scl

    # Extra states for the ACK clock cycle (each ACK spans a full SCL cycle)
    ADDR_ACK_RISE = 7    # Addr ACK driven, waiting for SCL rise+fall
    DATA_WR_ACK_RISE = 8 # Write ACK driven, waiting for SCL rise+fall
    DATA_RD_ACK_RISE = 9 # Read ACK: master ACK/NACK sampled on rise, wait for fall

    def _on_scl_rise(self, sda):
        """SCL rising edge — sample data bit from master, or clock ACK."""
        if self.state == self.ADDR:
            self.shift_reg = (self.shift_reg << 1) | sda
            self.bit_count += 1
            if self.bit_count == 8:
                addr7 = self.shift_reg >> 1
                self.is_read = bool(self.shift_reg & 1)
                self.active_slave = self.slaves.get(addr7)
                # A slave that returns False does not acknowledge its
                # address (an EEPROM in its write cycle): no ACK, as if absent.
                if self.active_slave and self.active_slave.i2c_start(self.is_read) is False:
                    self.active_slave = None
                self.state = self.ADDR_ACK  # Wait for SCL fall before ACK

        elif self.state == self.ADDR_ACK_RISE:
            pass  # ACK is being driven, firmware reads IDR now. Stay in this state.

        elif self.state == self.DATA_WR:
            self.shift_reg = (self.shift_reg << 1) | sda
            self.bit_count += 1
            if self.bit_count == 8:
                if self.active_slave:
                    self.active_slave.i2c_write(self.shift_reg & 0xFF)
                self.state = self.DATA_WR_ACK  # Wait for SCL fall before ACK

        elif self.state == self.DATA_WR_ACK_RISE:
            pass  # ACK is being driven, firmware reads IDR now.

        elif self.state == self.DATA_RD_ACK_RISE:
            pass  # Waiting for ACK fall to start next byte output.

        elif self.state == self.DATA_RD_ACK:
            # Master sends ACK (sda=0) or NACK (sda=1)
            if sda == 0:
                # ACK — load next byte, but wait for fall to start outputting
                self.bit_count = 0
                if self.active_slave:
                    self.shift_reg = self.active_slave.i2c_read()
                else:
                    self.shift_reg = 0xFF
                self.state = self.DATA_RD_ACK_RISE  # Wait for ACK fall
            else:
                self.state = self.IDLE

    def _on_scl_fall(self):
        """SCL falling edge — drive ACK or set up next data phase."""
        if self.state == self.ADDR_ACK:
            # 8th bit SCL fell. Drive ACK for the upcoming ACK clock cycle.
            self.slave_sda = 0 if self.active_slave else 1
            self.state = self.ADDR_ACK_RISE  # Wait for ACK clock rise+fall

        elif self.state == self.ADDR_ACK_RISE:
            # ACK clock cycle complete. Advance to next phase.
            self.bit_count = 0
            self.shift_reg = 0
            if self.active_slave and self.is_read:
                # Load first byte and output bit7. The master's read loop
                # starts with BRR=8 (SCL low, no edge since SCL already low)
                # then BSRR=8 (SCL high — master samples here).
                # The next real SCL fall (second loop iter) triggers DATA_RD
                # which outputs bit6. So bit7 is output HERE and bit_count
                # stays at 0 — the DATA_RD fall will increment to 1 and
                # output bit6 (not bit7 again) because the fall is triggered
                # by the SECOND loop iteration's BRR=8 (SCL was high).
                self.shift_reg = self.active_slave.i2c_read()
                self.state = self.DATA_RD
                self.slave_sda = (self.shift_reg >> 7) & 1
                self.bit_count = 1  # bit7 already output here
            elif self.active_slave:
                self.state = self.DATA_WR
                self.slave_sda = 1
            else:
                self.state = self.IDLE
                self.slave_sda = 1

        elif self.state == self.DATA_WR_ACK:
            # 8th bit SCL fell. Drive ACK.
            self.slave_sda = 0 if self.active_slave else 1
            self.state = self.DATA_WR_ACK_RISE

        elif self.state == self.DATA_WR_ACK_RISE:
            # ACK clock cycle complete. Ready for next byte.
            self.bit_count = 0
            self.shift_reg = 0
            self.state = self.DATA_WR
            self.slave_sda = 1

        elif self.state == self.DATA_RD_ACK_RISE:
            # ACK cycle complete.
            self.state = self.DATA_RD
            self.slave_sda = (self.shift_reg >> 7) & 1
            self.bit_count = 1  # bit7 already output here

        elif self.state == self.DATA_RD:
            # bit_count: 1=bit6, 2=bit5, ..., 7=bit0, 8=no more data
            idx = 7 - self.bit_count
            bit = (self.shift_reg >> max(0, idx)) & 1 if idx >= 0 else 0
            self.slave_sda = bit
            self.bit_count += 1
            if self.bit_count >= 9:
                # 9 not 8: bit_count starts at 1 after ACK_RISE fall
                # (bit7 output on ACK fall, DATA_RD outputs bits 6..0 = 8 falls)
                self.state = self.DATA_RD_ACK
                self.slave_sda = 1

        elif self.state in (self.ADDR, self.DATA_WR):
            self.slave_sda = 1

        else:
            self.slave_sda = 1


class I2CSlave:
    """Base class for I2C slave devices."""
    def i2c_start(self, is_read):
        """Address phase matched. Return False to not acknowledge."""
        pass
    def i2c_stop(self):
        pass
    def i2c_write(self, byte):
        pass
    def i2c_read(self):
        return 0xFF


class I2CEEPROM(I2CSlave):
    """24C512-class serial EEPROM on I2C bus 1 (PE2/PE3, 7-bit address
    0x50): 64 KB, two address bytes (A15..A0), 128-byte pages.

    As the chip (e.g. AT24C512C, 24LC512 datasheets):
    - Page write: data bytes after the two address bytes go to the page
      buffer; the low 7 address bits count up and roll over inside the page,
      so a write that runs past the end of its page wraps to the start of
      that same page (it does not carry on into the next one). The bytes are
      written at the STOP, which starts the write cycle.
    - Write cycle: for write_cycle_s after that STOP the chip does not
      acknowledge its address (the master polls for the ACK, or waits).
      Timed on the guest clock (now(), seconds); 0 = no busy time.
    - Reads: the address counter runs over the whole array and wraps from
      0xFFFF to 0x0000 (sequential and current-address reads).
    A write across a page boundary, or an access while the write cycle runs,
    would be a firmware bug on the board: each is logged once per call site
    (site()) and counted in self.stats / self.reports.
    """
    SIZE = 0x10000
    PAGE = 128

    def __init__(self, store, now=None, write_cycle_s=0.0, site=None, trace=None, dead_s=0.0):
        self.store = store  # EEPROMStore instance (SIZE bytes)
        self.now = now
        # A chip that does not answer at all until this guest time (a
        # fault test: --eeprom-dead-ms).
        self.dead_s = dead_s if now else 0.0
        self.write_cycle_s = write_cycle_s if now else 0.0
        self.site = site or (lambda: "?")      # short: the report key
        self.trace = trace or (lambda: "")     # longer: logged once per key
        self.addr_buf = []
        self.addr = 0
        self.reading = False
        self.wstart = 0
        self.wbuf = []          # page buffer: (address, byte) in order
        self.busy_until = None  # guest time the write cycle ends
        self.last_stop = None   # guest time of the last write's STOP
        self.stats = {"writes": 0, "bytes_written": 0, "reads": 0, "bytes_read": 0,
                      "page_wraps": 0, "busy_nacks": 0, "early_accesses": 0}
        self.reports = {}       # (kind, site) -> [count, detail, stack]
        # SEPLOS_EEPROM_TRACE=1: log every transaction (address, length, site)
        self.log_tx = bool(os.environ.get("SEPLOS_EEPROM_TRACE"))
        self._rstart = None
        self._rcount = 0

    def _report(self, kind, detail):
        key = (kind, self.site())
        r = self.reports.get(key)
        if r is None:
            self.reports[key] = [1, detail, self.trace()]
            log.warning(f"EEPROM: {kind} at {key[1]}: {detail} (stack: {self.reports[key][2]})")
        else:
            r[0] += 1

    def i2c_start(self, is_read):
        if self.dead_s and self.now() < self.dead_s:
            self.stats["dead_nacks"] = self.stats.get("dead_nacks", 0) + 1
            return False
        if self.last_stop is not None and self.now is not None:
            since = self.now() - self.last_stop
            if since < 0.005:
                # Earlier than a 24C512's 5 ms write cycle (counted with or
                # without the busy model, so a run without it still shows it)
                self.stats["early_accesses"] += 1
                self._report("access during the write cycle",
                             f"{since * 1000:.2f} ms after a write's STOP")
            if self.busy_until is not None and self.now() < self.busy_until:
                self.stats["busy_nacks"] += 1
                return False
            self.busy_until = None
        self.reading = is_read
        if is_read:
            self.stats["reads"] += 1
            self._rstart, self._rcount = self.addr, 0
        else:
            self.addr_buf = []
            self.wbuf = []
        return True

    def i2c_stop(self):
        if not self.reading and self.wbuf:
            n = len(self.wbuf)
            if (self.wstart % self.PAGE) + n > self.PAGE:
                self.stats["page_wraps"] += 1
                self._report("page write past its page boundary",
                             f"{n} bytes from 0x{self.wstart:04X}: wrapped to 0x{self.wstart & ~(self.PAGE - 1):04X}")
            for a, b in self.wbuf:
                self.store.write(a, bytes([b]))
            self.stats["writes"] += 1
            self.stats["bytes_written"] += n
            if self.log_tx:
                log.info(f"EEPROM write 0x{self.wstart:04X} [{n}] {self.site()}")
            if self.now is not None:
                self.last_stop = self.now()
                if self.write_cycle_s:
                    self.busy_until = self.last_stop + self.write_cycle_s
        elif self.reading and self.log_tx and self._rstart is not None:
            log.info(f"EEPROM read 0x{self._rstart:04X} [{self._rcount}] {self.site()}")
        self._rstart = None
        self.addr_buf = []
        self.wbuf = []

    def i2c_write(self, byte):
        if len(self.addr_buf) < 2:
            self.addr_buf.append(byte)
            if len(self.addr_buf) == 2:
                self.addr = ((self.addr_buf[0] << 8) | self.addr_buf[1]) % self.SIZE
                self.wstart = self.addr
        else:
            # Data byte: into the page buffer; the counter rolls over in the page
            self.wbuf.append((self.addr, byte))
            page = self.addr & ~(self.PAGE - 1)
            self.addr = page | ((self.addr + 1) & (self.PAGE - 1))

    def i2c_read(self):
        data = self.store.read(self.addr, 1)
        self.addr = (self.addr + 1) % self.SIZE
        self.stats["bytes_read"] += 1
        self._rcount += 1
        return data[0]


class I2CRTC(I2CSlave):
    """RTC I2C slave (8-bit register addressing), SD2405AL-type.

    The clock runs on the guest clock (now(), seconds): regs 0x00-0x06
    (sec, min, hour, weekday, day, month, year; BCD, hour bit7 = 24 h mode)
    count up from the time last written (or set by --rtc-time) when a read
    begins, as the chip's counter would have. A time that does not decode
    (e.g. all zero before the firmware sets one) stands still.
    """
    def __init__(self, store, now=None):
        self.store = store  # RTCStore instance
        self.now = now
        self.reg_addr = 0
        self.addr_set = False
        self._read_count = 0  # bytes read in current transaction
        self._time_written = False
        self._base = (bytes(store.read(0, 7)), now() if now else 0.0)

    @staticmethod
    def _decode(regs):
        import datetime
        b = lambda v: (v >> 4) * 10 + (v & 0xF)
        try:
            return datetime.datetime(2000 + b(regs[6]), b(regs[5] & 0x1F), b(regs[4] & 0x3F),
                                     b(regs[2] & 0x3F), b(regs[1] & 0x7F), b(regs[0] & 0x7F))
        except ValueError:
            return None

    def _tick(self):
        """Bring the time registers to the guest clock."""
        if self.now is None:
            return
        regs, t0 = self._base
        start = self._decode(regs)
        if start is None:
            return
        import datetime
        t = start + datetime.timedelta(seconds=int(self.now() - t0))
        bcd = lambda v: (v // 10) << 4 | v % 10
        wd = (regs[3] + (t.date() - start.date()).days) % 7
        self.store.write(0, bytes([bcd(t.second), bcd(t.minute), (regs[2] & 0x80) | bcd(t.hour),
                                   wd, bcd(t.day), bcd(t.month), bcd(t.year % 100)]))

    def i2c_start(self, is_read):
        log.debug(f"I2C RTC: start is_read={is_read} reg_addr=0x{self.reg_addr:02X}")
        if is_read:
            self._read_count = 0
            self._tick()
        else:
            self.addr_set = False

    def i2c_stop(self):
        if self._read_count > 0:
            log.debug(f"I2C RTC: read {self._read_count} bytes from reg 0x{(self.reg_addr - self._read_count) & 0xFF:02X}")
        self._read_count = 0
        if self._time_written:
            # A new time: it counts from now
            self._time_written = False
            self._base = (bytes(self.store.read(0, 7)), self.now() if self.now else 0.0)

    # SD2405AL-type write protect: registers 0x00..0x1F (time and the user
    # SRAM 0x14..0x1F) take writes only while WRTC1 (CTR2 0x10 bit7) and
    # WRTC2/WRTC3 (CTR1 0x0F bits 2 and 7) are all set; the control
    # registers themselves are always writable. A locked write is
    # acknowledged and dropped (the datasheet does not say otherwise).
    dropped_writes = 0

    def _unlocked(self):
        ctr1 = self.store.read(0x0F, 1)[0]
        ctr2 = self.store.read(0x10, 1)[0]
        return bool(ctr2 & 0x80) and (ctr1 & 0x84) == 0x84

    def i2c_write(self, byte):
        if not self.addr_set:
            self.reg_addr = byte
            self.addr_set = True
        else:
            r = self.reg_addr
            if r in (0x0F, 0x10) or r > 0x1F or self._unlocked():
                if r <= 0x06 and not self._time_written:
                    self._tick()  # the registers not written keep counting
                    self._time_written = True
                self.store.write(r, bytes([byte]))
            else:
                I2CRTC.dropped_writes += 1
                if I2CRTC.dropped_writes <= 5 or I2CRTC.dropped_writes % 100 == 0:
                    log.warning(f"I2C RTC: write to reg 0x{r:02X} while write-protected: dropped "
                                f"({I2CRTC.dropped_writes} so far)")
            self.reg_addr = (self.reg_addr + 1) & 0xFF

    def i2c_read(self):
        data = self.store.read(self.reg_addr, 1)
        val = data[0]
        if self._read_count < 20:
            log.debug(f"I2C RTC: read[{self._read_count}] reg=0x{self.reg_addr:02X} val=0x{val:02X}")
        self._read_count += 1
        self.reg_addr = (self.reg_addr + 1) & 0xFF
        return val


class I2CAFE(I2CSlave):
    """AFE (Analog Front End) I2C slave — battery cell voltage/temp measurement chip.

    I2C address 0x1A on GPIOC bus 2 (PC1=SDA, PC2=SCL).
    Protocol: write [reg_addr, byte_count] then repeated-start read [data..., crc8].
    The firmware's afe_cell_read_state_machine reads cell ADC data via this interface.

    Key registers:
      0x00 (read 2): device ID — return [0x10, 0x10] for init
      0x70 (read 3): ADC status — byte[1] bit 0x10 = conversion ready
      0x4E (read 32): cell ADC data — 16 big-endian u16 values
                      cell_mv = raw * 5 / 32, so raw = cell_mv * 32 / 5
    """

    # Standard CRC-8 polynomial 0x07 table (SH367309 / Sinowealth AFE)
    _CRC8_TABLE = None

    @classmethod
    def _init_crc_table(cls):
        if cls._CRC8_TABLE is not None:
            return
        table = [0] * 256
        for i in range(256):
            crc = i
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
            table[i] = crc
        cls._CRC8_TABLE = table

    def __init__(self, battery):
        self.battery = battery
        self._init_crc_table()
        self.reg_addr = 0
        self.byte_count = 0
        self.write_phase = 0  # 0=reg_addr, 1=byte_count_or_data, 2+=data/crc
        self.read_buf = []
        self.read_idx = 0

    def _crc8(self, data):
        crc = 0
        for b in data:
            crc = self._CRC8_TABLE[b ^ crc]
        return crc

    def i2c_start(self, is_read):
        if is_read:
            self._build_read_response()
            self.read_idx = 0
            log.debug(f"I2C AFE: read reg=0x{self.reg_addr:02X} n={self.byte_count} → {len(self.read_buf)}B")
        else:
            self.write_phase = 0

    def i2c_stop(self):
        pass

    def i2c_write(self, byte):
        if self.write_phase == 0:
            self.reg_addr = byte
            self.write_phase = 1
        elif self.write_phase == 1:
            self.byte_count = byte
            self.write_phase = 2
        # Further writes are data+CRC for write commands (ACK all)

    def i2c_read(self):
        if self.read_idx < len(self.read_buf):
            val = self.read_buf[self.read_idx]
            self.read_idx += 1
            return val
        return 0xFF

    def _build_read_response(self):
        """Build response data + CRC8 for the current register read."""
        reg = self.reg_addr
        n = self.byte_count
        data = []

        if reg == 0x00 and n == 2:
            # Device ID — both bytes 0x10 for successful init
            data = [0x10, 0x10]

        elif reg == 0x70 and n == 3:
            # ADC status — byte[1] bit 0x10 = conversion complete
            data = [0x00, 0x10, 0x00]

        elif reg == 0x4E and n == 0x20:
            # Cell ADC data: 16 cells as big-endian u16
            # Firmware converts: cell_mv = raw * 5 / 32
            bat = self.battery
            for i in range(16):
                mv = bat.cell_voltages[i % len(bat.cell_voltages)]
                raw = min(0x7FFF, mv * 32 // 5)
                data.extend([(raw >> 8) & 0xFF, raw & 0xFF])

        elif reg == 0x30 and n == 0x0C:
            # Temperature ADC data: 6 channels as big-endian u16
            # Channels: 0-3=NTC cell temps, 4=MOSFET, 5=ambient
            # ADC values: ~2048 at 25°C (NTC characteristic)
            adc_vals = self.battery.get_adc_values()
            for i in range(6):
                v = adc_vals[i] if i < len(adc_vals) else 0
                data.extend([(v >> 8) & 0xFF, v & 0xFF])

        else:
            # Unknown register — return zeros
            data = [0x00] * max(1, n)

        # CRC8 over [write_addr, reg_addr, byte_count, read_addr] + data
        crc_frame = bytes([0x34, reg, n, 0x35]) + bytes(data)
        crc = self._crc8(crc_frame)
        self.read_buf = data + [crc]


class GPIO(Peripheral):
    """GPIO port model with I2C bus support."""
    CRL  = 0x00
    CRH  = 0x04
    IDR  = 0x08
    ODR  = 0x0C
    BSRR = 0x10
    BRR  = 0x14
    LCKR = 0x18

    def __init__(self, name, default_idr=0):
        super().__init__(name, 0x1C)
        self.regs[self.CRL] = 0x44444444
        self.regs[self.CRH] = 0x44444444
        self.regs[self.IDR] = default_idr
        self.regs[self.ODR] = 0
        self.i2c_buses = []  # Attached I2C buses (multiple per port OK)
        self.chain = None    # gpio_chain.ChainPins (port D, --chain)

    def read(self, offset, size):
        off = offset & ~3
        if off == self.IDR:
            idr = self.regs[self.IDR] | self.regs[self.ODR]
            if self.chain is not None:
                idr = self.chain.idr(idr)
            # I2C is open-drain: SDA is low if EITHER master OR slave pulls low.
            # Only clear SDA bit if slave drives it low. If slave releases (high),
            # the bus level follows the master's ODR (pull-up or driven).
            for bus in self.i2c_buses:
                if not bus.slave_sda:
                    idr &= ~bus.sda_bit  # Slave pulls low → bus low
                # If slave_sda=1 (released), bus follows master ODR (already in idr)
            return idr
        return self.regs[off]

    def write(self, offset, size, value):
        self._write(offset, size, value)
        if self.chain is not None:
            self.chain.on_write()

    def _write(self, offset, size, value):
        off = offset & ~3
        if off == self.BSRR:
            self.regs[self.ODR] |= (value & 0xFFFF)
            self.regs[self.ODR] &= ~((value >> 16) & 0xFFFF)
        elif off == self.BRR:
            self.regs[self.ODR] &= ~(value & 0xFFFF)
        elif off == self.IDR:
            pass
        else:
            self.regs[off] = value
            return  # No I2C update for non-pin registers

        # Notify I2C buses when their SDA or SCL pins change.
        # Check both BSRR lower half (set bits) and upper half (clear bits),
        # plus BRR (clear bits) against the I2C pin mask.
        odr = self.regs[self.ODR]
        for bus in self.i2c_buses:
            mask = bus.sda_bit | bus.scl_bit
            affected = (value & mask) | ((value >> 16) & mask)
            if affected:
                bus.update(odr)


class I2CFuelGauge(I2CSlave):
    """Fuel gauge I2C slave — provides pack current and voltage readings.

    I2C address 0x40 on GPIOC bus 3 (PC7=SCL, PC8=SDA).
    Protocol: write [reg_addr], repeated-start read [MSB, LSB].
    The firmware's read_adc_channels() reads:
      Register 1: raw current (i16, scaled by calibration factor)
      Register 2: raw voltage (u16, scaled to mV)
    """

    scale = 1.0     # --fg-scale (set on the class by main)

    def __init__(self, battery, gate=None):
        self.battery = battery
        # --fet-current: gate(current) -> the current that flows through
        # the MOSFETs as the firmware drives them (SeplosEmulator.fet_current)
        self.gate = gate
        self.reg_addr = 0
        self.read_buf = []
        self.read_idx = 0

    def i2c_start(self, is_read):
        if is_read:
            self._build_response()
            self.read_idx = 0

    def i2c_stop(self):
        pass

    def i2c_write(self, byte):
        self.reg_addr = byte

    def i2c_read(self):
        if self.read_idx < len(self.read_buf):
            val = self.read_buf[self.read_idx]
            self.read_idx += 1
            return val
        return 0xFF

    def _build_response(self):
        """Build 16-bit big-endian response for the requested register."""
        reg = self.reg_addr
        if reg == 1:
            # Current reading: firmware applies calibration factor + offset.
            # read_adc_channels does: result = (cal_factor * (raw - offset)) / 5000
            # With default cal_factor=5000 and offset=0, raw passes through.
            # Pack current is in 10mA units; return as signed i16.
            raw = self.battery.pack_current  # 10mA units
            if self.gate:
                raw = self.gate(raw)
            # --fg-scale: gauge counts per 10 mA that flow (the board's
            # sense element; 1.0 = one count per 10 mA)
            raw = round(raw * self.scale)
            raw = max(-32000, min(32000, raw))
            val = raw & 0xFFFF
        elif reg == 2:
            # Voltage reading: firmware does raw * 0x7D / 100 → mV
            # So raw = mV * 100 / 0x7D (125)
            # Pack voltage in 10mV units from battery model
            pack_mv = sum(self.battery.cell_voltages)
            raw = (pack_mv * 100) // 125
            val = raw & 0xFFFF
        else:
            val = 0
        self.read_buf = [(val >> 8) & 0xFF, val & 0xFF]  # big-endian


class ADC(Peripheral):
    """ADC model — returns simulated analog values.

    Also handles DMA transfer status via CR2 self-clearing bits:
    the firmware uses CR2 bits 2 (CAL) and 3 (RSTCAL) as DMA
    half-transfer and transfer-complete flags. On real hardware
    these are self-clearing (hardware clears them when done).
    """
    SR   = 0x00
    CR1  = 0x04
    CR2  = 0x08
    SMPR1= 0x0C
    SMPR2= 0x10
    SQR1 = 0x2C
    SQR2 = 0x30
    SQR3 = 0x34
    DR   = 0x4C

    def __init__(self, name, battery):
        super().__init__(name, 0x50)
        self.battery = battery
        self._scan_idx = 0  # Current position in scan sequence
        self._uc = None
        self._base = 0

    def set_uc(self, uc, base_addr):
        """Provide Unicorn reference for syncing registers from backing memory.
        Needed because JIT fast-path may bypass UC_HOOK_MEM_WRITE."""
        self._uc = uc
        self._base = base_addr

    def _sync_regs(self):
        """Sync key registers from Unicorn backing memory into self.regs.
        Called before DMA transfers to ensure we see the firmware's latest writes."""
        if self._uc:
            import struct
            for off in (self.CR1, self.CR2, self.SQR1, self.SQR3):
                try:
                    data = bytes(self._uc.mem_read(self._base + off, 4))
                    self.regs[off] = struct.unpack('<I', data)[0]
                except Exception:
                    pass

    def _get_scan_length(self):
        """Number of channels in scan sequence (L+1 from SQR1 bits [23:20])."""
        return ((self.regs.get(self.SQR1, 0) >> 20) & 0xF) + 1

    def _get_scan_channel(self, pos):
        """Get ADC channel number for scan sequence position pos."""
        if pos < 6:
            return (self.regs.get(self.SQR3, 0) >> (pos * 5)) & 0x1F
        elif pos < 12:
            return (self.regs.get(self.SQR2, 0) >> ((pos - 6) * 5)) & 0x1F
        else:
            return (self.regs.get(self.SQR1, 0) >> ((pos - 12) * 5 + 4)) & 0x1F

    def read(self, offset, size):
        off = offset & ~3
        if off == self.SR:
            return 0x12  # EOC=1, STRT=1 — conversion always "complete"
        if off == self.CR2:
            return self.regs.get(off, 0)
        if off == self.DR:
            # Sync key registers from backing memory — firmware writes
            # may bypass UC_HOOK_MEM_WRITE due to JIT TLB fast-path.
            self._sync_regs()
            cr1 = self.regs.get(self.CR1, 0)
            vals = self.battery.get_adc_values()
            if cr1 & (1 << 8):  # SCAN mode — cycle through configured sequence
                scan_len = self._get_scan_length()
                ch = self._get_scan_channel(self._scan_idx % scan_len)
                self._scan_idx = (self._scan_idx + 1) % scan_len
            else:
                # No scan mode detected (or JIT bypassed CR1 write) —
                # round-robin through all channels as fallback.
                ch = self._scan_idx % len(vals)
                self._scan_idx = (self._scan_idx + 1) % len(vals)
            v = vals[ch] if ch < len(vals) else 0
            return v
        return self.regs.get(off, 0)

    def write(self, offset, size, value):
        off = offset & ~3
        if off == self.CR2:
            # Bits 2 (CAL), 3 (RSTCAL), and 22 (SWSTART) self-clear on real HW.
            # Clear immediately (conversion completes instantly in emulator).
            # Reset scan position on SWSTART (new scan cycle).
            if value & (1 << 22):
                self._scan_idx = 0
            self.regs[off] = value & ~((1 << 22) | 0x0C)
        else:
            self.regs[off] = value


class USART(Peripheral):
    """USART/UART model — always ready to transmit, buffers received data."""
    SR   = 0x00
    DR   = 0x04
    BRR  = 0x08
    CR1  = 0x0C
    CR2  = 0x10
    CR3  = 0x14

    def __init__(self, name, log_tx=False):
        super().__init__(name, 0x1C)
        self.tx_buf = bytearray()
        self.rx_buf = bytearray()
        self.log_tx = log_tx
        self._tx_frame = bytearray()
        self._tx_idle_count = 0

    def read(self, offset, size):
        off = offset & ~3
        if off == self.SR:
            sr = (1 << 7) | (1 << 6)  # TXE=1, TC=1 (always ready)
            if self.rx_buf:
                sr |= (1 << 5)  # RXNE=1
            # Include IDLE flag (set by DMA poll, cleared on SR+DR read)
            sr |= self.regs.get(self.SR, 0) & (1 << 4)
            return sr
        if off == self.DR:
            # Reading DR clears IDLE flag (STM32F1 v1 behavior)
            self.regs[self.SR] = self.regs.get(self.SR, 0) & ~(1 << 4)
            # Pop from rx_buf on any DR read with data present.  STM32F1
            # hardware always returns+consumes the byte on DR read.  The
            # _dma_reading gate used to restrict pops to poll_rx_dma only,
            # but the LCD on UART5 is interrupt-driven (not DMA): its ISR
            # calls usart_read_data() directly and expected the byte to
            # disappear.  Always popping matches real hardware and works
            # for both DMA and IRQ paths.
            if self.rx_buf:
                return self.rx_buf.pop(0)
            return 0
        return self.regs[off]

    def write(self, offset, size, value):
        off = offset & ~3
        if off == self.DR:
            byte_val = value & 0xFF
            self.tx_buf.append(byte_val)
            self._tx_frame.append(byte_val)
            self._tx_idle_count = 0
        else:
            self.regs[off] = value

    def tick(self):
        """Called periodically to detect end-of-frame and log."""
        if self._tx_frame:
            self._tx_idle_count += 1
            if self._tx_idle_count > 3:  # Frame complete after idle
                if self.log_tx:
                    self._log_frame()
                self._tx_frame.clear()

    def _log_frame(self):
        """Log a completed TX frame."""
        data = self._tx_frame
        hex_str = data.hex()
        ascii_str = ''.join(chr(b) if 32 <= b < 127 else '.' for b in data)
        log.info(f"  TX {self.name} [{len(data)}B]: {hex_str[:80]}"
                 f"{'...' if len(hex_str) > 80 else ''}")
        if any(32 <= b < 127 for b in data):
            log.info(f"     ASCII: {ascii_str[:80]}")


class SPI(Peripheral):
    """SPI peripheral stub (unused — AFE uses I2C bit-bang on PC1/PC2)."""
    CR1  = 0x00
    CR2  = 0x04
    SR   = 0x08
    DR   = 0x0C

    def __init__(self, name, battery):
        super().__init__(name, 0x10)
        self.battery = battery
        self.rx_data = []

    def read(self, offset, size):
        off = offset & ~3
        if off == self.SR:
            sr = (1 << 1)  # TXE=1 (TX empty, ready)
            if self.rx_data:
                sr |= (1 << 0)  # RXNE=1
            return sr
        if off == self.DR:
            if self.rx_data:
                return self.rx_data.pop(0)
            return 0
        return self.regs[off]

    def write(self, offset, size, value):
        off = offset & ~3
        if off == self.DR:
            # Stub: append dummy byte (AFE uses I2C, not SPI)
            self.rx_data.append(0x00)
        else:
            self.regs[off] = value


# The CAN controllers: bxcan.py (RM0008 chapter 24). `CAN` stays the name
# other code uses (display, emu_bridge's --can hook on CAN._log_tx).
CAN = bxcan.BxCan


class EXTI(Peripheral):
    """External interrupt controller (RM0008 10.2). A line's pending bit
    (PR) is set by its selected edge (a pin model calls edge()) or by
    SWIER; it is cleared by writing 1 to PR, which clears SWIER's bit too.
    The NVIC lines are levels, as on the chip: EXTI0-4 each PR & IMR of its
    line, EXTI9_5 and EXTI15_10 the OR over theirs (set_level, the fork's
    ctl_nvic_set_level: a PR left set while IMR was clear interrupts when
    IMR is set; a handler that does not clear PR runs again)."""
    IMR  = 0x00
    EMR  = 0x04
    RTSR = 0x08
    FTSR = 0x0C
    SWIER= 0x10
    PR   = 0x14
    # NVIC IRQ of each group of lines (STM32F105, RM0008 Table 61)
    GROUPS = ((6, 1 << 0), (7, 1 << 1), (8, 1 << 2), (9, 1 << 3), (10, 1 << 4),
              (23, 0x03E0), (40, 0xFC00))

    def __init__(self, set_level=None):
        super().__init__("EXTI", 0x18)
        self.set_level = set_level
        self._levels = [False] * len(self.GROUPS)

    def write(self, offset, size, value):
        off = offset & ~3
        if off == self.PR:
            value &= 0xFFFFF
            self.regs[off] &= ~value            # write 1 to clear
            self.regs[self.SWIER] &= ~value
        elif off == self.SWIER:
            # 0 -> 1 sets the pending bit when the line's interrupt is unmasked
            rise = value & ~self.regs[off] & 0xFFFFF
            self.regs[off] = value & 0xFFFFF
            self.regs[self.PR] |= rise & self.regs[self.IMR]
        else:
            self.regs[off] = value & 0xFFFFF
        self.update()

    def edge(self, line, rising):
        """A selected edge on `line`: PR when RTSR/FTSR asks for it. True
        when the line's interrupt is unmasked (an interrupt request)."""
        if not (self.regs[self.RTSR if rising else self.FTSR] >> line) & 1:
            return False
        self.regs[self.PR] |= 1 << line
        self.update()
        return bool((self.regs[self.IMR] >> line) & 1)

    def update(self):
        if self.set_level is None:
            return
        pr = self.regs[self.PR] & self.regs[self.IMR]
        for k, (irq, mask) in enumerate(self.GROUPS):
            high = bool(pr & mask)
            if high != self._levels[k]:
                self._levels[k] = high
                self.set_level(16 + irq, high)


class AFIO(Peripheral):
    """Alternate function I/O."""
    def __init__(self):
        super().__init__("AFIO", 0x20)


# =============================================================================
# Battery Model
# =============================================================================

class BatteryModel:
    """Simulated 8-cell LiFePO4 battery pack."""
    def __init__(self):
        self.cell_count = 8
        # LiFePO4 nominal voltages in mV
        self.cell_voltages = [3320, 3318, 3322, 3315, 3325, 3310, 3319, 3321]
        # Temperatures in 0.1°C (25.0°C = 250)
        self.cell_temps = [250, 252, 248, 251]
        self.mosfet_temp = 280   # 28.0°C
        self.ambient_temp = 245  # 24.5°C
        # Current in 10mA units (positive = charge, negative = discharge)
        self.pack_current = 0
        self.soc_permille = 800  # 80.0%
        self.cycle_count = 42

    @property
    def pack_voltage(self):
        """Pack voltage in 10mV units."""
        return sum(self.cell_voltages) // 10

    def get_adc_values(self):
        """Return 7-channel ADC readings (12-bit, 0-4095).
        Channels: 0-3=NTC temps, 4=MOSFET temp, 5=ambient, 6=pack voltage ref
        """
        def temp_to_adc(temp_01c):
            # NTC 10kΩ B3950 via voltage divider with 10kΩ reference.
            # C firmware path: ADC → R_raw = ADC*10000/(4095-ADC) → R_table = R_raw/10
            # → NTC table lookup → deci-Celsius.
            # Inverse: temp → R_table (from NTC table) → ADC.
            # NTC_TABLE: 181 entries, index 0=-55°C .. 180=+125°C, 1°C steps.
            NTC = [58936,54891,51168,47738,44575,41655,38956,36459,34147,
                   32005,30018,28174,26460,24866,23383,22002,20715,19514,
                   18393,17347,16368,15453,14597,13795,13044,12339,11678,
                   11057,10475, 9927, 9412, 8928, 8472, 8042, 7638, 7256,
                    6897, 6557, 6237, 5934, 5649, 5379, 5123, 4882, 4653,
                    4436, 4231, 4037, 3853, 3679, 3513, 3356, 3207, 3065,
                    2931, 2803, 2682, 2566, 2456, 2352, 2252, 2158, 2068,
                    1982, 1900, 1825, 1748, 1677, 1609, 1545, 1483, 1424,
                    1368, 1315, 1263, 1214, 1168, 1123, 1080, 1039, 1000,
                     963,  927,  892,  859,  828,  798,  769,  741,  714,
                     689,  664,  641,  618,  597,  576,  556,  537,  519,
                     501,  484,  468,  452,  437,  422,  409,  395,  382,
                     370,  358,  346,  335,  324,  314,  304,  295,  286,
                     277,  268,  260,  252,  244,  237,  230,  223,  216,
                     210,  204,  198,  192,  186,  181,  176,  171,  166,
                     161,  156,  152,  148,  144,  140,  136,  132,  128,
                     125,  122,  118,  115,  112,  109,  106,  103,  101,
                      98,   95,   93,   91,   88,   86,   84,   82,   80,
                      78,   76,   74,   72,   70,   69,   67,   65,   64,
                      62,   61,   59,   58,   57,   55,   54,   53,   51,
                      50]
            # temp_01c is deci-Celsius (250 = 25.0°C)
            idx_f = (temp_01c + 550) / 10.0  # table index (fractional)
            idx = max(0, min(179, int(idx_f)))
            frac = idx_f - idx
            # Interpolate resistance between table entries
            r_lo = NTC[idx]
            r_hi = NTC[min(idx + 1, 180)]
            r_table = r_lo + (r_hi - r_lo) * frac
            # Voltage divider: ADC = R_table * 10 * 4095 / (R_table * 10 + 10000)
            r_raw = r_table * 10
            adc = int(r_raw * 4095 / (r_raw + 10000))
            return max(0, min(4095, adc))

        def voltage_to_adc(pack_mv):
            # Pack voltage divider: process_adc_readings scales by
            # adc_to_voltage_scale_factor (0x108EA) >> 12 to get mV.
            # 0x108EA >> 12 = 264. So adc * 264 ≈ pack_mv.
            # Reverse: adc = pack_mv / 264. Typical: 53000mV / 264 ≈ 200.
            return max(0, min(4095, pack_mv // 264))

        return [
            temp_to_adc(self.cell_temps[0]),
            temp_to_adc(self.cell_temps[1]),
            temp_to_adc(self.cell_temps[2]),
            temp_to_adc(self.cell_temps[3]),
            temp_to_adc(self.mosfet_temp),
            temp_to_adc(self.ambient_temp),
            voltage_to_adc(sum(self.cell_voltages)),
        ]


# =============================================================================
# EEPROM / Flash Config Store
# =============================================================================

FLASH_CONFIG_ADDR    = 0x0803E000  # bms_config_t in flash (228 bytes + checksum)
FLASH_CONFIG2_ADDR   = 0x0803F000  # secondary config (148 bytes + checksum)
RTC_REG_CONFIG_ADDR  = 0x14        # RTC register offset for eeprom_data_t

# =============================================================================
# Firmware profiles
# =============================================================================
# The PC port link (UART4, RS485 #1): none by default, as on a board with no
# PC on it. emu_bridge sets this to its TCP link (the name is from when it
# was the display's Modbus master); it is called as (usart, display, uc,
# ctx_addr=0, slave_addr=0, uart_mode=False) once the firmware has booted
# and polled every batch.
ModbusDisplayLink = None

# Some hooks and patches in this emulator were written for one firmware: code
# hooks at C V1.43l function addresses, RAM addresses found by scanning for
# the C compiler's instruction patterns, the spin-wait breaker. They must not
# act on any other image (the Rust port, the real hardware has no hooks), so
# each one is gated on the profile of the loaded application image.
#
# The profile is found by the SHA-256 of the application's bytes in the
# emulated flash right after loading (and after a SEPLOS_RESTORE), so it
# follows the code that actually runs, whatever the file format. An image
# that matches none of these is "none": no firmware-specific hooks at all.
# --fw-profile (or SEPLOS_FW_PROFILE) forces a profile.
#   name: (flash address, length, sha256 of those bytes)
FW_IMAGES = {
    "c-v1.43l": (0x08008000, 93048,
                 "c99855cc3c6e7709610d23fb996d9d66e2dfe0a2b6958070cb1db49a2d4071b6"),
    "c-v1.5d": (0x08008000, 101096,
                "e86f9a73e848c39a90ea8dace5366a699be2cb3b94a98acceaca006dca41a0eb"),
    # Seplos's other BMS 3.0 builds (the 48100 board, the V10 boards): the C
    # heuristics (the RAM address scan: the display, the BLE module's and
    # the bridge's pack address) work on them; no fixed-address hooks.
    "c-48100-v1.18b-v10": (0x08008000, 84572,
                           "db92a2ea3e1f0e35ad9adab2ddd39ea7883454cf791016534c2037f6d93628fa"),
    "c-48100-v1.30g-v11": (0x08008000, 84572,
                           "2c8b26f61867223137f138f2998c214de091717e66c213967031f7d0e6bcaacd"),
    "c-48100-v1.5d": (0x08008000, 101092,
                      "433d21cca0a3c2296907aec12331d940d7f2cd49244b6dd81a445e85cd0a551f"),
    "c-48200-v1.18b-v10": (0x08008000, 84572,
                           "8bafe9d652b20db8501591438e5cd4c4c8f20945fd20f94690cfcffe0f5dddb2"),
    "c-48200-v1.30g-v11": (0x08008000, 84576,
                           "466f4ab028ab2813de3f73efb9380913017ce35745ec9af99947c822a7976d9d"),
    "c-48200-v1.50d-v10": (0x08008000, 93304,
                           "866229faac3220c8e02c2437a118050be2dc45384fd6b8bf84a98fccfeac8d32"),
}
FW_PROFILES = ("auto",) + tuple(FW_IMAGES) + ("none",)
# Profiles that get the C-firmware heuristics (RAM addresses found by C
# instruction patterns, the spin-wait breaker): any known C image. The hooks
# at fixed C V1.43l addresses need "c-v1.43l".
C_PROFILES = tuple(FW_IMAGES)

# The boot stand-in (emulator/bootstub/bootstub.S): its signature in the
# first KB and its download loop (where the Seplos download mode would run).
BOOT_STUB_SIGNATURE = b"OpenSeplos boot stand-in"
BOOT_STUB_DOWNLOAD = 0x08000340

# Instructions after reset (bootloader included) at which the emulator
# looks for the C image's RAM addresses (they only read). Peripherals and
# attached devices run from reset. It replaces a block hook's count of
# 500 000 translated-block bytes; 220 000 is batch 22.
MAIN_LOOP_INSNS = 220_000

# The SysTick delay_ms wait loop of the Seplos bootloader (0x08000574),
# C V1.43l (0x0800AF1C) and V1.5D (0x0800B2B0): ldrb r0,[r1,#4]; cmp r0,#0;
# beq .-4, waiting for the SysTick handler to set the flag at R1+4. The
# spin-wait breaker sets it. (Not in the Rust port.)
DELAY_POLL = struct.pack('<HHH', 0x7908, 0x2800, 0xD0FC)

# Write-cycle time of the EEPROM model (I2CEEPROM, guest ms; a 24C512's
# t_WR is 5 ms max). 0 = no busy time; --eeprom-write-cycle sets it. The
# default is 5 ms only with an engine that reports the guest clock
# (ctl_guest_cycles): without the WFI/WFE fast-forward the guest clock runs
# behind a sleeping firmware, and the Rust port's 10 ms wait after a write
# (persist_task, embassy Timer) is 1.3-2.5 ms of it, so the chip would still
# be busy -- a NACK that would not happen on the board. Both firmwares are
# fine with 5 ms of their own time: C's writes are seconds apart, Rust waits
# 10 ms.
EEPROM_WRITE_CYCLE_MS = 5.0

# SYSCLK of the board as both firmwares (and the Seplos bootloader) set it
# up: the 48 MHz PLL (CLAUDE.md; C V1.43l rcc_system_clock_init).
SYSCLK_HZ = 48_000_000


class EEPROMStore:
    """File-backed EEPROM contents: 64 KB, the board's 24C512-class part
    (I2CEEPROM). It was 32 KB, which folded the upper half of both
    firmwares' history ring (0x200 slots x 128 bytes) onto the lower half."""

    def __init__(self, filepath, size=0x10000):
        self.filepath = filepath
        self.size = size
        self.data = bytearray(size)
        self.dirty = False
        if os.path.exists(filepath):
            with open(filepath, 'rb') as f:
                d = f.read(size)
                self.data[:len(d)] = d
            log.info(f"Loaded EEPROM from {filepath} ({len(d)} bytes)")

    def read(self, addr, length):
        addr = addr % self.size
        end = min(addr + length, self.size)
        return bytes(self.data[addr:end])

    def write(self, addr, data):
        addr = addr % self.size
        self.data[addr:addr + len(data)] = data
        self.dirty = True

    def save(self):
        if self.dirty:
            with open(self.filepath, 'wb') as f:
                f.write(self.data)
            self.dirty = False
            log.info(f"Saved EEPROM to {self.filepath}")


class RTCStore:
    """Emulated RTC SRAM registers (256 bytes). Holds eeprom_data_t at reg 0x14."""

    def __init__(self):
        self.regs = bytearray(256)

    def read(self, reg_addr, length):
        return bytes(self.regs[reg_addr:reg_addr + length])

    def write(self, reg_addr, data):
        self.regs[reg_addr:reg_addr + len(data)] = data

    def init_eeprom_data(self, history_count, history_head,
                         full_capacity_wh, remaining_wh, cycle_count):
        """Write a valid eeprom_data_t at register 0x14.

        Verified from disassembly of read_eeprom_data_from_rtc (0x08009058)
        and compute_capacity_parameters (0x0800A894):
          [0-1]  history record count (C 0x200033B4+0; read by 0x080176AC,
                 written by 0x08015468). Not the SOC: C recomputes SOC
                 from remaining / full.
          [2-3]  history head (next slot)
          [4-5]  full_charge_capacity_wh — validated: must be > 0
          [6-7]  remaining_capacity_wh — validated: must be <= [4-5]
          [8-9]  cycle_count (i16)
          [10]   reserved
          [11]   magic sentinel = 0xA5

        compute_capacity_parameters reads:
          eeprom+4 → full_cap → runtime+6, config+0xB2
          eeprom+6 → remaining → runtime+4, config+0xB4
          soc = remaining * 1000 / full_cap
        """
        record = struct.pack('<HHHHhBB',
            history_count,          # [0-1]
            history_head,           # [2-3]
            full_capacity_wh,       # [4-5] full charge capacity
            remaining_wh,           # [6-7] remaining capacity
            cycle_count,            # [8-9]
            0x00,                   # [10] reserved
            0xA5)                   # [11] magic sentinel
        self.write(RTC_REG_CONFIG_ADDR, record)


# Protocol table mapped from Seplos website order (1-indexed) to
# firmware table (0-indexed). Website: seplos.com/how-to-determine-
# if-an-inverter-can-communicate-with-seplos-bms.html
CAN_PROTOCOLS = [
    # CAN 500K protocols (firmware indices 0-7)
    "pylon",            #  0 = website  1: Pylontech CAN-Bus (V1.3)
    "growatt",          #  1 = website  2: Growatt BMS CAN-Bus (V1.05)
    "growatt_lv",       #  2 = website  3: Growatt low voltage (V1.01)
    "goodwe",           #  3 = website  4: Goodwe (V1.5)
    "sofar",            #  4 = website  5: Sofar Solar (V1.0)
    "sma",              #  5 = website  6: SMA (V2.0)
    "pylontech_hv",     #  6 = Pylontech HV (IDs 0x0A0-0x0C1)
    "studer",           #  7 = website  8: Studer Innotec (V1.03)
    # RS485 9600 protocols (firmware indices 8-15)
    "luxpower",         #  8 = website 12: Luxpowertek (V1.0)
    "voltronic",        #  9 = website 24: Voltronic RS485 (V1.0)
    "deye_rs485",       # 10 = website 28: Deye RS485 (V1.0)
    "seplos_v2",        # 11 = website 27: Pylontech RS485 (V3.5)
    "seplos_v1",        # 12 = website  –: Seplos ASCII protocol
    "xzh_lcd",          # 13 = XZH-LCD Voltronic 485 display (19200 baud RS485)
    "schneider",        # 14 = website  –: Schneider
    "growatt_spf",      # 15 = website 26: Growatt SPF RS485 (V2.01)
    # More CAN protocols (firmware indices 16-20)
    "tbb",              # 16 = website 14: TBB CAN (V1.02) — extended IDs, 100K baud
    "fox_ess",          # 17 = website  –: Fox ESS RS485
    "egs_ei",           # 18 = website  –: EGS/EI RS485
    "goodwe_hv",        # 19 = website  –: Goodwe HV CAN
    "pylon_alt",        # 20 = website  –: Pylon alternate
    # V1.5D adds:
    "afore",            # 21 = website 20: Afore CAN
    "solark",           # 22 = website 13: Sol-Ark CAN
    "didu",             # 23 = website  –: DIDU CAN
]
CAN_PROTOCOL_MAP = {name: idx for idx, name in enumerate(CAN_PROTOCOLS)}
# Entry 5 is the Victron protocol in both firmwares (src/comms/can/victron.rs,
# VICTRON_PROTOCOL_INDEX); "sma" is the website's name for it.
CAN_PROTOCOL_MAP["victron"] = 5


def build_flash_config(cfg_json):
    """Build a 256-byte bms_config_t flash block from JSON config values.
    Returns bytes with checksum at offset 0xE0."""
    prot = cfg_json.get("protection", {})
    bat = cfg_json.get("battery", {})

    buf = bytearray(256)

    # bms_config_t fields — map JSON keys to flash offsets
    # Defaults match a real Seplos BMS16S200A-SP05B LiFePO4 pack
    ncells = bat.get('cells_in_series', 16)
    cap_ah = bat.get('rated_capacity_ah', 200)
    nom_v = ncells * 3200  # nominal pack voltage mV

    # Field layout verified against firmware factory defaults at 0x0801E5D4.
    # NOTE: +0x00 is temp_sensor_count, NOT battery_type.
    field_map = [
        # Battery basics
        ('battery', 'temp_sensor_count', 0x00, 4),
        ('battery', 'cells_in_series', 0x02, ncells),
        # Pack voltage protection (10mV units, matching rt+0x00 pack_voltage)
        ('protection', 'pack_ov_alarm_10mv', 0x04, ncells * 340),
        ('protection', 'pack_ov_alarm_release_10mv', 0x06, ncells * 350),
        ('protection', 'pack_ov_alarm2_10mv', 0x08, ncells * 340),
        ('protection', 'pack_ov_protection_10mv', 0x0A, ncells * 360),
        ('protection', 'pack_uv_alarm_10mv', 0x0C, ncells * 300),
        ('protection', 'pack_uv_alarm_release_10mv', 0x0E, ncells * 290),
        ('protection', 'pack_uv_alarm2_10mv', 0x10, ncells * 300),
        ('protection', 'pack_uv_protection_10mv', 0x12, ncells * 270),
        # Cell voltage protection (mV)
        ('protection', 'cell_ov_alarm_mv', 0x14, 3400),
        ('protection', 'cell_ov_alarm_release_mv', 0x16, 3500),
        ('protection', 'cell_ov_alarm2_mv', 0x18, 3400),
        ('protection', 'cell_ov_threshold_mv', 0x1A, 3650),
        ('protection', 'cell_uv_alarm_mv', 0x1C, 3100),
        ('protection', 'cell_uv_alarm_release_mv', 0x1E, 2900),
        ('protection', 'cell_uv_alarm2_mv', 0x20, 3100),
        ('protection', 'cell_uv_threshold_mv', 0x22, 2700),
        # Delta voltage / balance
        ('protection', 'vdiff_protection_mv', 0x24, 2000),
        ('protection', 'vdiff_alarm_mv', 0x26, 200),
        ('protection', 'vdiff_alarm_release_mv', 0x28, 100),
        # Over-current thresholds (10mA units, signed for discharge)
        ('protection', 'charge_oc_alarm_10ma', 0x2A, 103),
        ('protection', 'charge_oc_threshold_10ma', 0x2C, 105),
        ('protection', 'charge_oc2_threshold_10ma', 0x2E, 110),
        ('protection', 'charge_oc_release_10ma', 0x30, 100),
        ('protection', 'discharge_oc_alarm_10ma', 0x32, 200),
        ('protection', 'discharge_oc_threshold_10ma', 0x34, 300),
        ('protection', 'discharge_oc2_threshold_s16', 0x36, -103),
        ('protection', 'discharge_oc3_threshold_s16', 0x38, -105),
        ('protection', 'discharge_oc4_threshold_s16', 0x3A, -110),
        ('protection', 'discharge_oc_release_10ma', 0x3C, 100),
        ('protection', 'short_circuit_threshold_s16', 0x3E, -250),
        ('protection', 'short_circuit_recovery_10ma', 0x40, 300),
        ('protection', 'short_circuit_threshold2_s16', 0x42, -300),
        # Timing
        ('protection', 'oc_alarm_delay', 0x44, 106),
        ('protection', 'oc_protection_delay', 0x46, 600),
        ('protection', 'precharge_step_count', 0x48, 5),
        # Balance
        ('protection', 'balance_start_voltage_mv', 0x4A, 3000),
        ('protection', 'balance_delay', 0x4C, 100),
        ('protection', 'balance_period', 0x4E, 10),
        ('protection', 'balance_stop_voltage_mv', 0x50, 3500),
        ('protection', 'balance_threshold_mv', 0x52, 3400),
        # SOC limits
        ('protection', 'soc_low_alarm_permille', 0x54, 1500),
        ('protection', 'soc_low_release_permille', 0x56, 1000),
        ('protection', 'soc_low_protection_permille', 0x58, 800),
        ('protection', 'soc_correction_temp', 0x5A, 200),
        ('protection', 'soc_balance_vdiff', 0x5C, 30),
        # Temperature limits (Kelvin × 10: 2731 = 0°C, 3231 = 50°C)
        ('protection', 'charge_temp_high_alarm', 0x5E, 3201),
        ('protection', 'charge_temp_high_alarm_release', 0x60, 3231),
        ('protection', 'charge_temp_high_protection', 0x62, 3231),
        ('protection', 'charge_temp_high_prot_release', 0x64, 3281),
        ('protection', 'charge_temp_low_alarm', 0x66, 2781),
        ('protection', 'charge_temp_low_alarm_release', 0x68, 2751),
        ('protection', 'charge_temp_low_protection', 0x6A, 2731),
        ('protection', 'charge_temp_low_prot_release', 0x6C, 2631),
        ('protection', 'discharge_temp_high_alarm', 0x6E, 3231),
        ('protection', 'discharge_temp_high_alarm_release', 0x70, 3281),
        ('protection', 'discharge_temp_high_protection', 0x72, 3281),
        ('protection', 'discharge_temp_high_prot_release', 0x74, 3331),
        ('protection', 'discharge_temp_low_alarm', 0x76, 2761),
        ('protection', 'discharge_temp_low_alarm_release', 0x78, 2631),
        ('protection', 'discharge_temp_low_protection', 0x7A, 2731),
        ('protection', 'discharge_temp_low_prot_release', 0x7C, 2581),
        # Heating/MOSFET temperature thresholds (Kelvin × 10)
        ('protection', 'heat_temp_alarm1', 0x7E, 3201),
        ('protection', 'heat_temp_alarm1_release', 0x80, 3231),
        ('protection', 'heat_temp_alarm2', 0x82, 3281),
        ('protection', 'heat_temp_alarm2_release', 0x84, 3331),
        ('protection', 'heat_temp_low1', 0x86, 2761),
        ('protection', 'heat_temp_low1_release', 0x88, 2731),
        ('protection', 'heat_temp_low2', 0x8A, 2731),
        ('protection', 'heat_temp_low2_release', 0x8C, 2631),
        ('protection', 'mosfet_temp_alarm', 0x8E, 3581),
        ('protection', 'mosfet_temp_alarm_release', 0x90, 3631),
        ('protection', 'mosfet_temp_protection', 0x92, 3581),
        ('protection', 'mosfet_temp_prot_release', 0x94, 3831),
        ('protection', 'ambient_temp_alarm', 0x96, 2831),
        ('protection', 'ambient_temp_release', 0x98, 2731),
        # Balance / capacity
        ('protection', 'balance_voltage_mv', 0x9A, 3231),
        ('protection', 'balance_release_mv', 0x9C, 2731),
        ('battery', 'balance_count', 0x9E, 10),
        ('protection', 'cell_ov_protection_mv', 0xA0, 3400),
        ('protection', 'balance_vdiff', 0xA2, 50),
        ('protection', 'balance_config', 0xA4, 30),
        # SOC / capacity
        ('protection', 'soc_correction_value', 0xA6, 960),
        ('protection', 'soc_high_limit', 0xA8, 150),
        ('protection', 'soc_low_limit', 0xAA, 100),
        ('protection', 'soc_reserve', 0xAC, 70),
        ('protection', 'soc_min', 0xAE, 50),
        # Capacity: rated and charge capacity in Ah×100
        ('battery', 'rated_capacity_ah100', 0xB0, cap_ah * 100),
        ('battery', 'charge_capacity_ah100', 0xB2, cap_ah * 100),
        ('battery', 'current_limit_10ma', 0xB4, 10000),   # 100A
        # Comm/protocol
        ('battery', 'protocol_group', 0xB6, 48),
        ('battery', 'comm_timeout', 0xB8, 60),
        ('battery', 'comm_retry', 0xBA, 240),
        # More config
        ('battery', 'config_bc', 0xBC, 10),
        ('battery', 'config_be', 0xBE, 7),
        ('battery', 'battery_type', 0xC0, 0),  # 0=LiFePO4
        ('battery', 'config_c2', 0xC2, 13),
        # Current derating
        ('protection', 'current_compensation_factor', 0xC6, 500),
        ('protection', 'current_compensation_threshold', 0xC8, 300),
        ('protection', 'charge_voltage_limit_mv', 0xCA, ncells * 360),
        ('protection', 'charge_limit_permille', 0xCC, 80),
        ('protection', 'discharge_limit_permille_neg', 0xCE, -80),
        ('battery', 'protocol_index', 0xD0, 0),
        ('battery', 'config_d2', 0xD2, 8),
    ]
    for section, key, offset, default in field_map:
        val = cfg_json.get(section, {}).get(key, default)
        struct.pack_into('<H', buf, offset, val & 0xFFFF)

    # Flag bytes (0xD4-0xDC): from factory defaults
    buf[0xD4] = cfg_json.get("flag_d4", 0xFF)
    buf[0xD5] = cfg_json.get("flag_d5", 0xFF)
    buf[0xD6] = cfg_json.get("flag_d6", 0x3F)
    buf[0xD7] = cfg_json.get("flag_d7", 0x01)
    buf[0xD8] = cfg_json.get("flag_d8", 0x7B)
    buf[0xD9] = cfg_json.get("flag_d9", 0x23)
    buf[0xDA] = cfg_json.get("flag_da", 0x9B)
    buf[0xDB] = cfg_json.get("flag_db", 0x0F)
    buf[0xDC] = cfg_json.get("flag_dc", 0x03)
    # cfg+0xDD, the failure switches (src/config/switches.rs `failure`): 0
    # (all off) unless set; the factory default is 0x6F.
    buf[0xDD] = cfg_json.get("flag_dd", 0x00)

    # NOTE: Firmware version is NOT in the config struct.
    # It's embedded in the firmware binary itself and reported via Modbus.
    # Config+0x1E is cell_uv_alarm_release_mv, not firmware version.

    # CAN protocol selection at offset 0xD0
    proto = cfg_json.get("can_protocol", "pylon")
    if isinstance(proto, str):
        proto_idx = CAN_PROTOCOL_MAP.get(proto.lower(), 20)  # default: pylon
    else:
        proto_idx = int(proto) % len(CAN_PROTOCOLS)
    struct.pack_into('<H', buf, 0xD0, proto_idx)

    # Checksum at offset 0xE0: ~sum - 1 of 32-bit words (0x38 = 56 words = 0xE0 bytes)
    # flash_checksum_calculate sums word_count u32s, returns ~sum - 1
    acc = 0
    for i in range(0, 0xE0, 4):
        acc = (acc + struct.unpack_from('<I', buf, i)[0]) & 0xFFFFFFFF
    cksum = (~acc - 1) & 0xFFFFFFFF
    struct.pack_into('<I', buf, 0xE0, cksum)

    return bytes(buf)


def load_bms_config(config_path):
    """Load BMS config from JSON file. Returns dict."""
    if config_path and os.path.exists(config_path):
        with open(config_path) as f:
            cfg = json.load(f)
        log.info(f"Loaded config from {config_path}")
        return cfg
    return {}


# =============================================================================
# Firmware Loaders (Intel HEX + ELF, no external dependencies)
# =============================================================================

def parse_intel_hex(filename):
    """Parse Intel HEX file, return list of (address, data) segments."""
    segments = {}
    ext_addr = 0
    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line[0] != ':':
                continue
            byte_count = int(line[1:3], 16)
            address = int(line[3:7], 16)
            record_type = int(line[7:9], 16)

            if record_type == 0x04:  # Extended linear address
                ext_addr = int(line[9:13], 16) << 16
            elif record_type == 0x00:  # Data
                full_addr = ext_addr + address
                data = bytes(int(line[9 + i*2:11 + i*2], 16) for i in range(byte_count))
                segments[full_addr] = data
            elif record_type == 0x01:  # EOF
                break

    # Merge contiguous segments
    merged = []
    if not segments:
        return merged
    addrs = sorted(segments.keys())
    cur_addr = addrs[0]
    cur_data = bytearray(segments[cur_addr])
    for addr in addrs[1:]:
        if addr == cur_addr + len(cur_data):
            cur_data.extend(segments[addr])
        else:
            merged.append((cur_addr, bytes(cur_data)))
            cur_addr = addr
            cur_data = bytearray(segments[addr])
    merged.append((cur_addr, bytes(cur_data)))
    return merged


def parse_elf(filename):
    """Parse ELF file, return list of (address, data) loadable segments.

    Minimal ELF parser for ARM 32-bit (no external dependencies).
    Only loads PT_LOAD segments with non-zero filesz into memory.
    """
    with open(filename, 'rb') as f:
        # ELF header
        e_ident = f.read(16)
        if e_ident[:4] != b'\x7fELF':
            raise ValueError("Not an ELF file")
        ei_class = e_ident[4]  # 1=32-bit, 2=64-bit
        ei_data = e_ident[5]   # 1=LE, 2=BE
        if ei_class != 1 or ei_data != 1:
            raise ValueError("Expected 32-bit little-endian ELF")

        hdr = f.read(36)  # rest of ELF header (after e_ident)
        e_type, e_machine = struct.unpack_from('<HH', hdr, 0)
        e_entry = struct.unpack_from('<I', hdr, 8)[0]
        e_phoff = struct.unpack_from('<I', hdr, 12)[0]
        e_phentsize = struct.unpack_from('<H', hdr, 26)[0]
        e_phnum = struct.unpack_from('<H', hdr, 28)[0]

        # Read program headers
        segments = []
        for i in range(e_phnum):
            f.seek(e_phoff + i * e_phentsize)
            phdr = f.read(e_phentsize)
            p_type = struct.unpack_from('<I', phdr, 0)[0]
            p_offset = struct.unpack_from('<I', phdr, 4)[0]
            p_vaddr = struct.unpack_from('<I', phdr, 8)[0]
            p_paddr = struct.unpack_from('<I', phdr, 12)[0]
            p_filesz = struct.unpack_from('<I', phdr, 16)[0]
            p_memsz = struct.unpack_from('<I', phdr, 20)[0]

            # PT_LOAD = 1, only load segments with data
            if p_type == 1 and p_filesz > 0:
                f.seek(p_offset)
                data = f.read(p_filesz)
                segments.append((p_vaddr, data))
                # If LMA differs from VMA (e.g. .data in RAM copied from
                # flash by startup code), also place data at the LMA so
                # the Cortex-M Reset handler can copy it to VMA.
                if p_paddr != p_vaddr:
                    segments.append((p_paddr, data))
                    log.info(f"ELF segment: 0x{p_vaddr:08X} ({p_filesz} bytes, "
                             f"memsz={p_memsz}, LMA=0x{p_paddr:08X})")
                else:
                    log.info(f"ELF segment: 0x{p_vaddr:08X} ({p_filesz} bytes, "
                             f"memsz={p_memsz})")

    log.info(f"ELF entry point: 0x{e_entry:08X}")
    return segments


def load_firmware(filename):
    """Auto-detect firmware format (Intel HEX, ELF, or raw binary) and load."""
    with open(filename, 'rb') as f:
        magic = f.read(4)

    if magic[:4] == b'\x7fELF':
        log.info(f"Loading ELF: {filename}")
        return parse_elf(filename)
    elif magic[0:1] == b':':
        log.info(f"Loading Intel HEX: {filename}")
        return parse_intel_hex(filename)
    else:
        # Try as Intel HEX (text file with ':' lines)
        try:
            with open(filename, 'r') as f:
                first_line = f.readline().strip()
                if first_line.startswith(':'):
                    log.info(f"Loading Intel HEX: {filename}")
                    return parse_intel_hex(filename)
        except UnicodeDecodeError:
            pass
        raise ValueError(f"Unknown firmware format: {filename}")


# =============================================================================
# Main Emulator
# =============================================================================

class SeplosEmulator:
    """STM32F103VC emulator for Seplos BMS firmware."""

    stop_ms = None      # --stop-ms (set on the class by main, as vbat_path)
    board = None        # --board: a board (board.py, the repository's boards/*.json; None: the defaults below)
    board_limits = "error"  # --board-limits error|warn|off
    board_violation = None  # the first limit the firmware broke (--board-limits error ends the run)
    cal_gain = 5000     # --cal-gain: the calibration page's current gain
    cal_offset = 0      # --cal-offset: its current offset
    cal_page = "emu"    # --cal-page emu|erased|FILE
    cfg_page = "emu"    # --cfg-page emu|erased|FILE

    def __init__(self, hex_file, trace=False, verbose=False, config_path=None,
                 bootloader=None, marker=True, fw_profile=None, flash=None):
        self.flash_opts = flash or {}   # --flash-file/-timing/-log/-cut/-zero-overwrite
        self.trace = trace
        self.verbose = verbose
        self.config_path = config_path
        self.firmware_path = hex_file  # Needed for defmt decoding (ELF path)
        self.bms_config = load_bms_config(config_path)
        if self.board:
            # --board: the factory's default capacity (cfg+0xB0/0xB2), when
            # the --config sets none
            self.bms_config.setdefault("battery", {}).setdefault("rated_capacity_ah", self.board["rated_capacity_ah"])
        self.battery = BatteryModel()
        self._periph_shadow = {}  # Fallback storage for unregistered MMIO reads
        self.display = CLIDisplay()
        self.gdb = None  # Set externally if --gdb is used
        self.scenario_runner = ScenarioRunner(self.battery)
        self.recorder = Recorder()
        self.modbus_link = None  # Set after boot: the PC port link (ModbusDisplayLink)
        self.display_bus = None  # Set after boot: the LCD on USART2 (DisplayBusMaster)
        self.lcd_link = None     # Set after boot: Seplos V2 ASCII LCD over UART5
        self.ble_module = None   # Set in main(): the BLE module on USART3
        self.tick_count = 0
        # Instructions executed: BATCH_SIZE per completed batch (an upper
        # bound for a batch a WFI or a stop ends early).
        self.insn_count = 0
        self.vtor = 0x08008000  # App vector table (after 32KB bootloader)
        # --seplos-bootloader: an image for 0x08000000 (the real Seplos
        # bootloader, firmware/seplos_bootloader.bin from your own board; or the
        # boot stand-in, emulator/bootstub) at 0x08000000 starts the app, as on
        # the board; marker = the "BOOT" word at 0x0803D000 (else it stays in
        # download mode). SEPLOS_RESTORE: flash/RAM kept over a system reset.
        self.bootloader = bootloader
        self.marker = marker
        # The UART5 ASCII LCD client (LcdClient): --uart5-lcd
        self.uart5_lcd = False
        # 24C512 write-cycle time (I2CEEPROM): --eeprom-write-cycle; None =
        # EEPROM_WRITE_CYCLE_MS with an engine guest clock, else 0
        self.eeprom_write_cycle_ms = None
        self.restored = False
        self.booted = False
        self.main_loop_entered = False

        # The guest clock: CPU cycles at SYSCLK, as the firmware's timers
        # count them. Scenario steps, the recorder, the display and
        # emu_bridge's emu_ms (vcycles * 1000 // cpu_freq) all
        # run on it (guest_ms), the same for every image.
        #   - An engine that reports its clock (Uc.ctl_guest_cycles: executed
        #     instructions x tick_scale plus the WFI/WFE fast-forward, the
        #     clock behind the fork's TIM4): that value, read per batch.
        #   - Otherwise BATCH_SIZE x CPI per completed batch: exact for a
        #     firmware that does not sleep (C V1.43l), but it misses the
        #     fast-forward, so a firmware that idles in WFE with TIM4 running
        #     (the Rust port) sees its own time run ahead of it (about 8x).
        # It used to be the second kind at 72 MHz: 1.5x slow on top of that.
        self.vcycles = 0
        self.CPI = 2              # cycles per instruction (= the TIM4 tick_scale)
        self.cpu_freq = SYSCLK_HZ
        self._engine_clock = None  # set in _setup_hooks when the engine has one

        # Spin-wait / delay loop breaker state
        self._prev_pc = 0
        self._stuck_count = 0

        # Create Unicorn instance: ARM Thumb + M-profile mode.
        # MCLASS enables Cortex-M specific instructions (MRS PRIMASK, DSB, etc.)
        # needed by Rust's cortex-m runtime. Exception return (EXC_RETURN) is
        # handled via our trampoline at 0xFFFFF000 + code hook.
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        # STM32F103 is Cortex-M3 (ARMv7-M, no security extensions).
        try:
            self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
        except Exception:
            pass

        # Set up memory regions
        self._setup_memory()

        # Load firmware
        self._load_firmware(hex_file)
        self.fw_profile = self._detect_fw_profile(
            fw_profile or os.environ.get("SEPLOS_FW_PROFILE") or "auto")

        # Set up peripheral models
        self._setup_peripherals()

        # Register C-side DMA and UART MMIO models.  These use uc_mmio_map
        # internally and take precedence over the mem_map backing RAM for
        # their address ranges.  The Python USART objects are kept alive
        # for peripherals that still use them (USART2, UART5, etc.).
        self.uc.ctl_dma_setup(DMA1_BASE, 7, 27, 0)
        # STM32F105 (connectivity line): DMA2 channels 4 and 5 have their own
        # IRQs (59, 60); 0 = no shared ch4/5 IRQ (that is the F103-HD layout).
        self.uc.ctl_dma_setup(DMA2_BASE, 5, 72, 0)
        # USART2 (RS485 #2) — Modbus for BOTH firmwares (C V1.43l per
        # rs485_2_uart_irq_handler; Rust per main.rs migration).
        # USART2 = STM32F103 NVIC IRQ 38, v7m exception = IRQ + 16 = 54.
        self.uc.ctl_uart_setup(USART2_BASE, 54)
        # UART5 (RS485 LCD bus) — STM32F103 has NO DMA on UART5, so this
        # is a pure interrupt-driven peripheral.  IRQ 53 → exc 69.
        # Embassy's BufferedUart relies on RXNE / TXE / IDLE / TC re-pending
        # at instruction boundaries; the C UART model now does that via
        # uart_update_irq() so the per-byte ISR pattern works without a
        # Python-side hook re-pending each tick.
        self.uc.ctl_uart_setup(UART5_BASE, 69)
        # UART4 (RS485 #1) — the PC / parallel-pack Modbus port in C V1.43l.
        # Its IRQ handler (0x08014E5C) feeds each RXNE byte to the frame
        # parser with ctx 0x20000594, which accepts frames addressed to the
        # DIP-switch address (0x200033C0+0x70). USART2's ctx (0x20000695)
        # only accepts address 0xE0, so the Seplos PC tool must talk to
        # UART4. Interrupt-driven RX like UART5; IRQ 52 -> exc 68.
        self.uc.ctl_uart_setup(UART4_BASE, 16 + UART4_IRQn)
        # USART3 — the BLE module (both firmwares: C V1.43l 0x08009AC4,
        # OpenSeplos comms::ble). Interrupt-driven RX (embassy BufferedUart
        # in Rust); IRQ 39 -> exc 55. The module model is ble_module.py.
        self.uc.ctl_uart_setup(USART3_BASE, 16 + USART3_IRQn)
        # ADC1 uses exception 34 (IRQ 18, shared with ADC2 on STM32F103).
        # The C model serves DR reads from an internal sample table, so
        # stm32_dma.c's uc_mem_read on ADC1.DR gets live values instead
        # of stale RAM — the regression that stuck all temperatures at
        # the +125 C NTC-table ceiling.
        self.uc.ctl_adc_setup(ADC1_BASE, 34)
        log.info("C-side DMA1/DMA2/USART2/USART3/UART4/UART5/ADC1 MMIO models registered")

        # Set up hooks
        self._setup_hooks()
        self._setup_boot_stub()

        # Activate the fork's C hardware timer on TIM4 so the Embassy
        # time driver (Rust firmware) gets IRQ 30 pended at JIT speed.
        # exc_num = 16 + IRQ 30 = 46.  tick_scale=2 roughly matches
        # Cortex-M3 CPI.  The C firmware doesn't touch TIM4 so this
        # is a no-op when it's disabled (CR1.CEN = 0).
        try:
            self.uc.ctl_timer_setup(TIM4_BASE, 46, self.CPI)
            log.info("C hardware timer bound to TIM4 (exc=46)")
        except Exception as e:
            log.warning(f"ctl_timer_setup failed: {e}")
        # TIM2 and TIM3 on the same engine clock: C V1.43l's 1 ms tick is TIM2
        # (PSC 47, ARR 999), 48000 cycles. The engine needs more than one
        # timer (the engine's series from "Wake deadline" on, the ones with the wake
        # deadline): an older one would give TIM4 away to the second call.
        try:
            self.uc.ctl_wake_deadline()
        except (AttributeError, UcError):
            raise SystemExit("this engine has one hardware timer only: seplos_emu needs "
                             "the engine built by emulator/engine/build.sh (TIM2/TIM3 next to TIM4)")
        self.uc.ctl_timer_setup(TIM2_BASE, 16 + TIM2_IRQn, self.CPI)
        self.uc.ctl_timer_setup(TIM3_BASE, 16 + TIM3_IRQn, self.CPI)
        log.info("TIM2 (exc=44) and TIM3 (exc=45) on the engine clock")

        # Read vector table
        sp_data = bytes(self.uc.mem_read(self.vtor, 4))
        pc_data = bytes(self.uc.mem_read(self.vtor + 4, 4))
        self.initial_sp = struct.unpack('<I', sp_data)[0]
        self.initial_pc = struct.unpack('<I', pc_data)[0]
        log.info(f"Vector table at 0x{self.vtor:08X}")
        log.info(f"  Initial SP: 0x{self.initial_sp:08X}")
        log.info(f"  Reset vector: 0x{self.initial_pc:08X}")

    # ----- Memory Setup -----

    def _setup_memory(self):
        # STM32 boot alias: address 0x00000000 maps to flash (0x08000000)
        # The Cortex-M3 CPU reads initial SP and reset vector from addr 0.
        self.uc.mem_map(0x00000000, FLASH_SIZE, UC_PROT_ALL)
        # Flash: RWX (firmware reads + flash programming writes)
        self.uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
        # SRAM
        self.uc.mem_map(SRAM_BASE, SRAM_SIZE, UC_PROT_ALL)
        # Peripheral region — split around C MMIO sub-regions.
        # MMIO callbacks fire on EVERY CPU access regardless of JIT TLB
        # state; mem_map regions may have writes bypassed by the fast-path.
        # C-side models (GPIO, UART4, DMA1, DMA2) use uc_mmio_map which
        # requires the address range NOT be covered by an existing mem_map.
        #
        # Layout (holes left for C MMIO registered later):
        #   [0x40000000, 0x40004400)  mem_map — TIM2, TIM3, TIM4
        #   [0x40004400, 0x40004800)  (reserved for C USART2 MMIO — Modbus)
        #   [0x40004800, 0x40004C00)  (reserved for C USART3 MMIO — BLE)
        #   [0x40004C00, 0x40005000)  (reserved for C UART4 MMIO)
        #   [0x40005000, 0x40005400)  (reserved for C UART5 MMIO)
        #   [0x40005400, 0x40010800)  mem_map — I2C, CAN, AFIO, EXTI
        #   [0x40010800, 0x40011C00)  MMIO — GPIOA-E (5 ports x 0x400)
        #   [0x40011C00, 0x40012400)  mem_map — (gap)
        #   [0x40012400, 0x40012800)  (reserved for C ADC1 MMIO)
        #   [0x40012800, 0x40020000)  mem_map — ADC2, TIM1, SPI, USART1
        #   [0x40020000, 0x40020800)  (reserved for C DMA1+DMA2 MMIO)
        #   [0x40020800, 0x40100000)  mem_map — RCC, FLASH_IF, etc.
        USART2_MMIO_BASE = 0x40004400
        USART2_MMIO_SIZE = 0x400
        UART5_MMIO_BASE  = 0x40005000
        UART5_MMIO_SIZE  = 0x400
        GPIO_MMIO_BASE  = 0x40010800
        GPIO_MMIO_SIZE  = 0x1400  # 5 ports (A-E), 0x400 each
        ADC1_MMIO_BASE  = 0x40012400
        ADC1_MMIO_SIZE  = 0x400
        DMA_MMIO_BASE   = 0x40020000
        DMA_MMIO_SIZE   = 0x800   # DMA1 (0x400) + DMA2 (0x400)

        # [0x40000000, 0x40004400) — before USART2
        self.uc.mem_map(PERIPH_BASE, USART2_MMIO_BASE - PERIPH_BASE, UC_PROT_ALL)
        # [0x40004800, 0x40005400) — USART3, UART4, UART5: all C-modelled
        # [0x40005400, 0x40010800) — I2C, CAN, AFIO, EXTI
        self.uc.mem_map(UART5_MMIO_BASE + UART5_MMIO_SIZE,
                        GPIO_MMIO_BASE - (UART5_MMIO_BASE + UART5_MMIO_SIZE),
                        UC_PROT_ALL)
        # [0x40011C00, 0x40012400)
        self.uc.mem_map(GPIO_MMIO_BASE + GPIO_MMIO_SIZE,
                        ADC1_MMIO_BASE - (GPIO_MMIO_BASE + GPIO_MMIO_SIZE),
                        UC_PROT_ALL)
        # [0x40012800, 0x40020000)
        self.uc.mem_map(ADC1_MMIO_BASE + ADC1_MMIO_SIZE,
                        DMA_MMIO_BASE - (ADC1_MMIO_BASE + ADC1_MMIO_SIZE),
                        UC_PROT_ALL)
        # [0x40020800, 0x40100000)
        self.uc.mem_map(DMA_MMIO_BASE + DMA_MMIO_SIZE,
                        PERIPH_BASE + PERIPH_SIZE - (DMA_MMIO_BASE + DMA_MMIO_SIZE),
                        UC_PROT_ALL)

        # GPIO MMIO — callbacks delegate to the GPIO model
        self._gpio_mmio_base = GPIO_MMIO_BASE
        self.uc.mmio_map(GPIO_MMIO_BASE, GPIO_MMIO_SIZE,
                         self._gpio_mmio_read, None,
                         self._gpio_mmio_write, None)
        # System Control Space — split around the NVIC/SCB/SysTick
        # sub-region at 0xE000E000 (4 KB) which is owned by the Unicorn
        # fork's C-side NVIC MMIO.  uc_mem_map and uc_mmio_map are
        # mutually exclusive on the same address, so we map the two PPB
        # halves that flank the NVIC and let the C NVIC own the middle
        # page.
        #
        # Layout:
        #   [0xE0000000, 0xE000DFFF]  mem_map — ITM, DWT, FPB (unused,
        #                              reads/writes go to backing RAM)
        #   [0xE000E000, 0xE000EFFF]  C NVIC MMIO (registered by
        #                              cortex_m3_initfn via
        #                              uc_mmio_map_noinit)
        #   [0xE000F000, 0xE00FFFFF]  mem_map — PPB reserved
        self.uc.mem_map(SCS_BASE, 0xE000, UC_PROT_ALL)
        self.uc.mem_map(0xE000F000, SCS_SIZE - 0xF000, UC_PROT_ALL)
        # DBGMCU_IDCODE as the real board reads it (2026-11-25 board dump):
        # DEV_ID 0x418 (STM32F105/107), REV_ID 0x2104.
        self.uc.mem_write(0xE0042000, struct.pack('<I', 0x21040418))
        # SCB CPUID (the engine's NVIC, settable since the series' "CPUID settable";
        # its default is the clone's): --cpuid clone (0x410FC241, a
        # Cortex-M4 r0p1, the real board), f105 (0x412FC231, a genuine
        # STM32F105's Cortex-M3 r2p1) or a value. Only the register changes,
        # not the CPU model.
        cpuid = getattr(self, "cpuid", None)
        if cpuid is not None:
            if not hasattr(self.uc, "ctl_set_nvic_cpuid"):
                raise SystemExit("--cpuid needs the engine's CPUID ctl (emulator/engine/build.sh)")
            self.uc.ctl_set_nvic_cpuid(cpuid)
        # --clone-timer-ug: the timers' UG sets UIF even with CR1.URS, as the
        # real board's clone MCU does (an STM32 does not). Seen on the pack
        # 2026-12-02: OpenSeplos's embassy time driver ran 65 536 ticks ahead
        # ("time driver: now - TIM4 CNT = 65537 ticks"). Off by default.
        if getattr(self, "clone_timer_ug", False):
            if not hasattr(self.uc, "ctl_set_timer_ug_sets_uif"):
                raise SystemExit("--clone-timer-ug needs the engine's UG ctl (UC_CTL_TIMER_UG_SETS_UIF, emulator/engine/build.sh)")
            self.uc.ctl_set_timer_ug_sets_uif(True)
        # STM32 system memory (OTP, factory calibration, unique ID)
        # 0x1FFF0000-0x1FFFFFFF — firmware reads ADC calibration from here
        self.uc.mem_map(0x1FFF0000, 0x10000, UC_PROT_READ)
        # Provide a realistic VREFINT calibration value at 0x1FFFF7BA
        # and temp sensor cal at 0x1FFFF7B8 (typical STM32F103 values)
        self.uc.mem_write(0x1FFFF7B8, struct.pack('<HH', 1721, 1298))  # TS_CAL1, VREFINT_CAL
        # Flash size register at 0x1FFFF7E0
        self.uc.mem_write(0x1FFFF7E0, struct.pack('<H', 256))  # 256KB flash
        # Unique device ID at 0x1FFFF7E8 (12 bytes, from config)
        uid_str = self.bms_config.get("device", {}).get("uid", "SEPLOS-EMU-01")
        uid_bytes = uid_str.encode('utf-8')[:12].ljust(12, b'\x00')
        self.uc.mem_write(0x1FFFF7E8, uid_bytes)

        # EXC_RETURN trampoline: map 16 bytes at 0xFFFFFFF0 so that
        # Cortex-M3 exception return (BX to 0xFFFFFFFx) doesn't fault.
        # Contains infinite loops; our fetch hook handles the actual return.
        self.uc.mem_map(0xFFFFF000, 0x1000, UC_PROT_ALL)
        # Fill with infinite loop instructions (Thumb: B . = 0xE7FE)
        self.uc.mem_write(0xFFFFF000, b'\xfe\xe7' * 0x800)

    def _load_firmware(self, hex_file):
        segments = load_firmware(hex_file)
        total = 0
        for addr, data in segments:
            try:
                self.uc.mem_write(addr, data)
                total += len(data)
                log.info(f"Loaded {len(data)} bytes at 0x{addr:08X}-0x{addr+len(data)-1:08X}")
                # Mirror flash content to boot alias at address 0
                if FLASH_BASE <= addr < FLASH_BASE + FLASH_SIZE:
                    alias_addr = addr - FLASH_BASE
                    self.uc.mem_write(alias_addr, data)
            except UcError as e:
                log.warning(f"Could not write {len(data)} bytes at 0x{addr:08X}: {e}")
        # Copy the app vector table to address 0 so the Cortex-M3 boot
        # sequence (which reads SP/PC from 0x00000000) finds valid
        # vectors.  On real hardware the Seplos bootloader occupies
        # 0x00000000-0x00007FFF and provides a vector table for the
        # pre-VTOR-write window; we mirror the app table instead since
        # the emulator has no bootloader stage.  1 KB (256 slots)
        # covers Rust cortex-m-rt's full __INTERRUPTS table (240 slots
        # + 16 system) as well as the C firmware's shorter table.
        #
        # After Reset, both the C V1.43l firmware (via CMSIS
        # SystemInit) and the Rust Embassy firmware (via cortex-m-rt's
        # `set-vtor` cargo feature) write VTOR = 0x08008000 as their
        # first act, so all subsequent exception vector loads come
        # from 0x08008000 regardless of this mirror.  The mirror only
        # matters for the instants between hardware reset and the
        # first VTOR write.
        vt = bytes(self.uc.mem_read(self.vtor, 0x400))
        self.uc.mem_write(0x00000000, vt)

        if self.bootloader:
            bl = open(self.bootloader, "rb").read()[:0x8000]
            self.uc.mem_write(FLASH_BASE, bl)
            self.uc.mem_write(0x00000000, bl)  # boot alias (BOOT0 low)
            page = (b"TOOB" + b"\xff" * 0x7FC) if self.marker else b"\xff" * 0x800
            self.uc.mem_write(0x0803D000, page)
            self.uc.mem_write(0x0003D000, page)
            self.vtor = FLASH_BASE  # reset fetches from the bootloader
            log.info(f"Boot image {self.bootloader} at 0x08000000, "
                     f"marker {'BOOT' if self.marker else 'erased (download mode)'}")
        else:
            print("seplos_emu: no boot image (--seplos-bootloader): the application starts directly "
                  "from its vector table at 0x08008000 (reset state: HSI clock, SysTick off, "
                  "PRIMASK clear)", flush=True)
        restore = os.environ.pop("SEPLOS_RESTORE", None)
        self.restore_dir = restore
        if restore:
            flash = open(os.path.join(restore, "flash.bin"), "rb").read()
            self.uc.mem_write(FLASH_BASE, flash)
            if self.bootloader:
                self.uc.mem_write(0x00000000, flash)
            else:  # no bootloader stage: the app's table at 0, as above
                self.uc.mem_write(0x00000000, flash[0x8000:0x8400])
            self.uc.mem_write(SRAM_BASE, open(os.path.join(restore, "ram.bin"), "rb").read())
            bkp = os.path.join(restore, "bkp.bin")
            if os.path.exists(bkp):     # the backup domain survives a system reset
                with open(bkp, "rb") as f:
                    self._restore_bkp = f.read()        # into the model (_setup_peripherals)
            self.restored = True
            log.info(f"System reset: flash and RAM restored from {restore}")

        log.info(f"Total firmware: {total} bytes")

        # Look up key symbols from ELF (Rust firmware)
        self._resolve_elf_symbols(hex_file)

    def _setup_boot_stub(self):
        """The boot stand-in (emulator/bootstub) at 0x08000000, from
        --seplos-bootloader or a flash file: say which path it takes."""
        head = bytes(self.uc.mem_read(FLASH_BASE, 0x400))
        if BOOT_STUB_SIGNATURE not in head:
            return
        marker = struct.unpack("<I", bytes(self.uc.mem_read(0x0803D000, 4)))[0]
        pop = struct.unpack("<H", bytes(self.uc.mem_read(0x08001C26, 2)))[0]
        print("seplos_emu: boot stand-in at 0x08000000 (not the Seplos bootloader): marker word "
              + ("\"BOOT\": the application with the Seplos contract" if marker == 0x424F4F54 else
                 f"0x{marker:08X}: " + ("the window falls through into stage 0" if pop == 0 else
                                        "the window returns: download loop (idle)")),
              flush=True)
        said = []

        def download(uc, addr, size, _ud):
            if not said:
                said.append(1)
                log.warning(f"Boot stand-in: download loop at {self.since_power_on_ms():.1f} ms: the "
                            "Seplos download mode is not modelled, the board idles")
        self.uc.hook_add(UC_HOOK_CODE, download, begin=BOOT_STUB_DOWNLOAD, end=BOOT_STUB_DOWNLOAD)

    def _detect_fw_profile(self, requested):
        """The firmware profile (see FW_IMAGES): `requested` unless "auto",
        else the known image whose SHA-256 matches the flash contents, else
        None (no firmware-specific hooks)."""
        import hashlib
        if requested not in FW_PROFILES:
            raise ValueError(f"fw profile {requested!r}: one of {', '.join(FW_PROFILES)}")
        found = None
        for name, (addr, length, digest) in FW_IMAGES.items():
            if hashlib.sha256(bytes(self.uc.mem_read(addr, length))).hexdigest() == digest:
                found = name
                break
        profile = found if requested == "auto" else (None if requested == "none" else requested)
        log.info(f"Firmware profile: {profile or 'none (no firmware-specific hooks)'}"
                 f" ({'auto, image ' + (found or 'unknown') if requested == 'auto' else 'forced; image ' + (found or 'unknown')})")
        return profile

    @property
    def c_image(self):
        """A known C image: the C-firmware heuristics apply (C_PROFILES)."""
        return self.fw_profile in C_PROFILES

    def _resolve_elf_symbols(self, path):
        """Find BMS_RUNTIME address from ELF symbol table (pyelftools)."""
        self._elf_path = path
        if not path.endswith(('.elf', '')) or path.endswith('.hex'):
            return
        try:
            from elftools.elf.elffile import ELFFile
        except ImportError:
            return
        try:
            with open(path, 'rb') as f:
                if f.read(4) != b'\x7fELF':
                    return
                f.seek(0)
                elf = ELFFile(f)
                symtab = elf.get_section_by_name('.symtab')
                if not symtab:
                    return
                for sym in symtab.iter_symbols():
                    if 'BMS_RUNTIME' in sym.name and sym['st_value'] >= 0x20000000:
                        self._rt_addr = sym['st_value']
                        log.info(f"ELF symbol BMS_RUNTIME @ 0x{self._rt_addr:08X}")
                    if sym.name == 'LCD_MARKERS' and sym['st_value'] >= 0x20000000:
                        self._lcd_markers_addr = sym['st_value']
                        log.info(f"ELF symbol LCD_MARKERS @ 0x{self._lcd_markers_addr:08X}")
        except Exception as e:
            log.debug(f"ELF symbol lookup failed: {e}")

    # ----- Peripheral Setup -----

    def _setup_peripherals(self):
        # Guest ns before this process: system resets re-execute it.
        self.t0_ns = int(os.environ.pop("SEPLOS_T0_NS", "0"))
        rf = os.environ.pop("SEPLOS_RESET_CSR", None)  # set by _system_reset
        if rf is None:      # --reset-csr: the first start as after that reset
            rf = getattr(self, "start_csr", None)
        self.rcc = RCC(reset_flags=int(rf, 0) if rf else None)
        self.flash_if = FlashInterface()
        self.flash_if.uc = self.uc
        # A wrong flash key sequence is a bus error: a HardFault (no BusFault
        # enable modelled), taken at the next block.
        self.flash_if.on_bus_error = lambda: self.uc.ctl_nvic_set_pending(3)
        fo = self.flash_opts
        if fo:
            fi = self.flash_if
            fi.now_ns = lambda: (self._engine_clock() if self._engine_clock else self.vcycles) \
                * 1_000_000_000 // self.cpu_freq
            fi.timing = fo.get("timing")
            fi.zero_ok = fo.get("zero_ok", True)
            # The operations are counted from power-on: a system reset (this
            # process re-executed) carries the count on.
            fi.ops = int(os.environ.pop("SEPLOS_FLASH_OPS", "0"))
            fi.t_base = self.t0_ns
            if fo.get("log"):
                fi.oplog = open(fo["log"], "a")
                fi.oplog.write("# system reset\n" if self.restore_dir else "# power-on\n")

            # What runs: every VTOR write, logged (the slot a bootloader starts).
            def _vtor(uc, access, addr, size, value, _ud):
                print(f"seplos_emu: VTOR <- 0x{value & 0xFFFFFFFF:08X} at {self.since_power_on_ms():.3f} ms",
                      flush=True)
            self.uc.hook_add(UC_HOOK_MEM_WRITE, _vtor, begin=0xE000ED08, end=0xE000ED0B)
            if fo.get("file"):
                fi.attach_file(fo["file"], self.uc, None)
            if fo.get("cut"):
                done = fo["file"] + ".cut" if fo.get("file") else None
                if done and os.path.exists(done):
                    log.info(f"flash cut {fo['cut']}: done before ({done}), not again")
                else:
                    n, kind, point = fo["cut"]
                    fi.cut = (n, kind, point, fo.get("seed", 0))

                    def on_cut(kind, done=done):
                        if done:
                            open(done, "w").write(f"{fi.ops} {kind}\n")
                        self._final_console()
                        self._print_bkp("at the cut")
                        if kind == "power":
                            if hasattr(self, "eeprom"):
                                self.eeprom.save()      # the EEPROM keeps what it holds
                            log.warning("power cut: the board is off (the flash file keeps its content)")
                            for f in (sys.stdout, sys.stderr):
                                f.flush()
                            os._exit(3)
                        self._system_reset(cause=RCC.SFTRSTF)
                    fi.on_cut = on_cut

        # Flash stores: the hook runs before the store and cannot block it,
        # so a rejected store is undone afterwards, before the firmware can
        # read the address back: read hooks on the areas firmware writes
        # (bootloader pages, marker and config pages; a read hook runs
        # before the load) and the end of every batch. (Stopping emulation
        # from the write hook re-executes the store: an endless loop.)
        def _flash_store(uc, access, addr, size, value, _ud):
            self.flash_if.flash_store(uc, addr, size, value)

        def _flash_read(uc, access, addr, size, value, _ud):
            if self.flash_if._restore:
                self.flash_if.restore_rejected(uc)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, _flash_store, begin=FLASH_BASE, end=FLASH_BASE + FLASH_SIZE - 1)
        self.uc.hook_add(UC_HOOK_MEM_READ, _flash_read, begin=FLASH_BASE, end=FLASH_BASE + 0x7FFF)
        self.uc.hook_add(UC_HOOK_MEM_READ, _flash_read, begin=0x0803D000, end=FLASH_BASE + FLASH_SIZE - 1)
        # The backup domain: the backup registers (BKP) and RCC_BDCR (the RTC
        # clock source, LSE; firmware that finds RTCSEL not as it wants it
        # resets the domain, embassy-stm32's RCC init: BDRST). Kept over a
        # system reset (restored here), cleared at power-on unless VBAT keeps
        # it (--vbat F: a memory-mapped file, BKP then BDCR, updated at every
        # accepted write, so a kill keeps it too); BDRST clears it.
        self.pwr = PWR()
        self.bkp = BKP(self.rcc, self.pwr)

        def load_bd(b):
            self.bkp.load(b[:BKP_SIZE])
            if len(b) >= BD_SIZE:
                self.rcc.regs[RCC.BDCR] = int.from_bytes(b[BKP_SIZE:BD_SIZE], "little")

        restored = getattr(self, "_restore_bkp", None)
        if restored is not None:
            load_bd(restored)
        vbat = getattr(self, "vbat_path", None)
        if vbat:
            import mmap
            if not os.path.exists(vbat) or os.path.getsize(vbat) != BD_SIZE:
                with open(vbat, "wb") as f:
                    f.write(self.backup_domain())
            elif restored is None:          # power-on with VBAT
                with open(vbat, "rb") as f:
                    load_bd(f.read())
            self._vbat_f = open(vbat, "r+b")
            self._vbat = mmap.mmap(self._vbat_f.fileno(), BD_SIZE)
            self._vbat[:] = self.backup_domain()

            def _bkp_store(off, b):
                self._vbat[off:off + len(b)] = b
            self.bkp.on_store = _bkp_store

            def _bdcr(value):
                self._vbat[BKP_SIZE:BD_SIZE] = value.to_bytes(4, "little")
            self.rcc.on_bdcr.append(_bdcr)

        def _bdrst():
            self.bkp.load(bytes(BKP_SIZE))
            if vbat:
                self._vbat[:BKP_SIZE] = bytes(BKP_SIZE)
            log.info("RCC_BDCR.BDRST: backup registers cleared")
        self.rcc.on_bdrst.append(_bdrst)
        self.afio = AFIO()
        self.exti = EXTI(set_level=getattr(self.uc, "ctl_nvic_set_level", None))
        self.iwdg = IWDG(now=lambda: self.vcycles / self.cpu_freq, rcc=self.rcc)
        self.wwdg = WWDG(now=lambda: self.vcycles / self.cpu_freq,
                         pclk1=lambda: rcc_clocks(self.rcc)[2],
                         clock_on=lambda: bool(self.rcc.regs.get(RCC.APB1ENR, 0) & (1 << 11)),
                         set_level=getattr(self.uc, "ctl_nvic_set_level", None))

        # GPIO: GPIOC gets pull-ups on pins 1,2 (I2C SDA/SCL for bus test)
        self.gpio = {
            'A': GPIO("GPIOA"),
            'B': GPIO("GPIOB"),
            'C': GPIO("GPIOC", default_idr=0x0006),  # Bus2: PC1=SDA, PC2=SCL pull-ups
            # PD5/PD6 high: the AFE chip-detect inputs C V1.43l's
            # afe_chipdetect_state_machine reads (keeps it idle).
            'D': GPIO("GPIOD", default_idr=0x0060),
            # PE2/PE3: bus 1 (SDA/SCL) pull-ups. PE8: power button (active
            # low) released, as its pull-up holds it; without this a firmware
            # that leaves ODR bit8 clear sees a held button and powers off
            # after the 2.5 s long press (C V1.43l 0x0800F2D4).
            'E': GPIO("GPIOE", default_idr=0x010C),
        }

        # I2C buses: attach to GPIO ports with reference to Unicorn for
        # dynamic delay patching (delays patched during I2C, restored after)
        # Bus 1 (GPIOE): PE2=SDA(0x04), PE3=SCL(0x08) — RTC + EEPROM
        self.i2c_bus1 = I2CBus("I2C_BUS1", sda_bit=0x04, scl_bit=0x08)
        self.gpio['E'].i2c_buses.append(self.i2c_bus1)
        # Bus 2 (GPIOC): PC1=SDA(0x02), PC2=SCL(0x04) — AFE I2C (addr 0x1A)
        self.i2c_bus2 = I2CBus("I2C_BUS2", sda_bit=0x02, scl_bit=0x04)
        self.gpio['C'].i2c_buses.append(self.i2c_bus2)
        # Bus 3 (GPIOC): PC8=SDA(0x100), PC7=SCL(0x80) — Fuel gauge (addr 0x40)
        self.i2c_bus3 = I2CBus("I2C_BUS3", sda_bit=0x100, scl_bit=0x80)  # PC8=SDA, PC7=SCL
        self.gpio['C'].i2c_buses.append(self.i2c_bus3)

        # DMA1 and DMA2: the engine's models (ctl_dma_setup). (The Python
        # DMA class, unused since 36a9e03, is gone.)

        # ADC1 is handled by the C-side MMIO model (ctl_adc_setup +
        # ctl_adc_push_samples below).  ADC2 stays in Python to accept
        # DUALMOD init writes the C firmware makes via HAL — they're
        # no-ops in our model but should not fault.
        self.adc2 = ADC("ADC2", self.battery)

        self.spi1 = SPI("SPI1", self.battery)

        # TIM2, TIM3, TIM4: the engine's timers (set up in __init__). TIM1:
        # neither firmware uses it, plain RAM.

        self.usart1 = USART("USART1", log_tx=True)   # (unused on this board)
        self.usart2 = USART("USART2", log_tx=True)   # RS485 #2 — Modbus (C MMIO)
        # USART3 (BLE) is C-modelled, like UART4 and UART5: no Python
        # instance. Its peer is self.ble_module (ble_module.py).
        self.uart4 = USART("UART4", log_tx=True)     # RS485 #1 — parallel BMS (C firmware)
        # UART5 is C-modelled (ctl_uart_setup at UART5_BASE=0x40005000) —
        # no Python USART instance needed.  We keep this stub so other
        # code (if any) can reference self.uart5 without crashing, but
        # its rx_buf/tx_buf are not the source of truth: the C model's
        # internal FIFO is.  Use ctl_uart_rx_push / ctl_uart_tx_pop /
        # ctl_uart_set_idle to interact with UART5.
        self.uart5 = USART("UART5_stub")             # vestigial — see comment

        # CAN1 and CAN2 (bxcan.py). The filter banks are CAN1's; CAN2 needs
        # CAN1's clock to receive. Interrupts go through the fork's NVIC.
        def apb1(bit):
            return lambda: bool(self.rcc.regs.get(RCC.APB1ENR, 0) >> bit & 1)
        self.can_filters = bxcan.Filters()
        can_io = dict(pend=self.uc.ctl_nvic_set_pending, active=self._nvic_active,
                      set_level=getattr(self.uc, "ctl_nvic_set_level", None),
                      filter_clock=apb1(bxcan.CAN1_RCC_BIT), now_ns=self.guest_ns,
                      pclk1=lambda: rcc_clocks(self.rcc)[2])
        self.can1 = CAN("CAN1", bxcan.CAN1_IRQS, self.can_filters, own_filters=True,
                        clocked=apb1(bxcan.CAN1_RCC_BIT), **can_io)
        self.can2 = CAN("CAN2", bxcan.CAN2_IRQS, self.can_filters, can2=True,
                        clocked=apb1(bxcan.CAN2_RCC_BIT), **can_io)
        if self.board and self.board_limits != "off":
            self._watch_board_limits()

        def can_rcc_reset(reg, bits):
            if reg == RCC.APB1RSTR:
                for bit, can in ((bxcan.CAN1_RCC_BIT, self.can1), (bxcan.CAN2_RCC_BIT, self.can2)):
                    if bits >> bit & 1:
                        can.rcc_reset()
        self.rcc.on_reset.append(can_rcc_reset)
        self.can_hub = None     # can_hub_client.HubClient with --can-hub

        self.i2c1 = Peripheral("I2C1", 0x24)
        self.i2c2 = Peripheral("I2C2", 0x24)

        # Peripheral address map: (base, peripheral)
        # NOTE: DMA1, DMA2, USART2, ADC1, and TIM4 are managed by
        # C-side MMIO models and MUST NOT appear here — Python hooks
        # still fire for mmio_map regions and would double-handle the
        # register accesses, breaking Modbus byte delivery.  The Modbus
        # bridge populates `self.usart2.tx_buf` directly from
        # `ctl_uart_tx_pop()` so display can still render Modbus TX
        # frames without periph_map participation.
        # UART4 (RS485 #1 parallel-BMS bus per C firmware) stays on the
        # Python side because neither firmware actively drives it after
        # the USART2 migration and any future UART4 work benefits from
        # having the Python USART model available.
        self.periph_map = [
            # USART3_BASE, UART4_BASE and UART5_BASE are owned by the C UART
            # MMIO model — do NOT add them here: the Python periph hook would
            # race the C callback (its read hook writes the Python model's
            # value back, which the C model takes as a register write: an SR
            # read cleared IDLE, a DR read sent a 0x00).
            (I2C1_BASE,    self.i2c1),
            (I2C2_BASE,    self.i2c2),
            (CAN1_BASE,    self.can1),
            (CAN2_BASE,    self.can2),
            (AFIO_BASE,    self.afio),
            (EXTI_BASE,    self.exti),
            (GPIOA_BASE,   self.gpio['A']),
            (GPIOB_BASE,   self.gpio['B']),
            (GPIOC_BASE,   self.gpio['C']),
            (GPIOD_BASE,   self.gpio['D']),
            (GPIOE_BASE,   self.gpio['E']),
            (ADC2_BASE,    self.adc2),
            (SPI1_BASE,    self.spi1),
            (USART1_BASE,  self.usart1),
            (RCC_BASE,     self.rcc),
            (FLASH_IF_BASE, self.flash_if),
            (IWDG_BASE,    self.iwdg),
            (WWDG_BASE,    self.wwdg),
            (BKP_BASE,     self.bkp),
            (PWR_BASE,     self.pwr),
        ]
        # Sort by base address for binary search
        self.periph_map.sort(key=lambda x: x[0])
        # 1 KB page -> (base, peripheral): every model starts on its own
        # 0x400 boundary and is at most 0x400 long, so a page holds one.
        self._periph_pages = {}
        for base, periph in self.periph_map:
            for page in range(base & ~0x3FF, base + periph.size, 0x400):
                assert page not in self._periph_pages, f"two models in page 0x{page:08X}"
                self._periph_pages[page] = (base, periph)

    def _find_peripheral(self, addr):
        """Find peripheral model for a given address."""
        hit = self._periph_pages.get(addr & ~0x3FF)
        if hit is not None and hit[0] <= addr < hit[0] + hit[1].size:
            return hit[1], addr - hit[0]
        return None, 0

    # ----- Hooks -----

    def _setup_hooks(self):
        # Peripheral I/O is handled by mmio_map (set up in _setup_memory).

        # Peripheral I/O hooks: one pair over the whole region. (One pair per
        # model would spare the Python calls for registers without one --
        # TIM4, the C-modelled UARTs/ADC1/DMA -- but the engine walks the
        # whole UC_HOOK_MEM_READ/WRITE list on every load and store, and with
        # 20 pairs C V1.43l ran 20% slower.)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_periph_read,
                         begin=PERIPH_BASE, end=PERIPH_BASE + PERIPH_SIZE - 1)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_periph_write,
                         begin=PERIPH_BASE, end=PERIPH_BASE + PERIPH_SIZE - 1)
        if getattr(self, "trace_boot", False):
            self._setup_trace_boot()

        # The SCS region outside the NVIC sub-page (ITM/DWT/FPB at
        # 0xE0000000-0xE000DFFF and reserved PPB at 0xE000F000+) is
        # mem_mapped in _setup_memory as plain RAM — no hooks needed.
        # The NVIC/SysTick/SCB sub-page at 0xE000E000 is owned by the
        # Unicorn fork's C NVIC MMIO via uc_mmio_map_noinit, installed
        # from cortex_m3_initfn.

        # Unmapped memory fetch — fallback for unexpected addresses
        self.uc.hook_add(UC_HOOK_MEM_FETCH_UNMAPPED, self._on_fetch_unmapped)

        # Unmapped/invalid memory access — provide defaults
        self.uc.hook_add(UC_HOOK_MEM_READ_UNMAPPED, self._on_mem_unmapped)
        self.uc.hook_add(UC_HOOK_MEM_WRITE_UNMAPPED, self._on_mem_unmapped)
        self.uc.hook_add(UC_HOOK_MEM_WRITE_PROT, self._on_mem_unmapped)
        self.uc.hook_add(UC_HOOK_MEM_READ_PROT, self._on_mem_unmapped)

        # No UC_HOOK_BLOCK: it was a Python call per translated block (26 M
        # per minute) only to count instructions for the main-loop
        # detection, which the run loop now does per batch (MAIN_LOOP_INSNS).

        # The engine's guest clock, if it has one (see vcycles).
        self._engine_clock = getattr(self.uc, "ctl_guest_cycles", None)
        log.info("Guest clock: " + ("the engine's (ctl_guest_cycles)" if self._engine_clock else
                 f"{self.CPI} cycles per instruction, no WFI/WFE fast-forward "
                 f"(the engine has no ctl_guest_cycles)") + f", {self.cpu_freq / 1e6:.0f} MHz")

    def _attach_devices(self):
        """What is wired to the board from power-on: the PC port link (if
        emu_bridge set one), the LCD on the display bus, the UART5 LCD."""
        # The PC port link, if emu_bridge set one (UART4).
        if ModbusDisplayLink is not None:
            self.modbus_link = ModbusDisplayLink(
                self.usart2, self.display, self.uc,
                ctx_addr=0, slave_addr=0, uart_mode=False)
        # The LCD on the display bus (USART2, slave 0xE0), when the config
        # says there is one (+0xDC bit1 "LCD display"), the same for every
        # image. It replaces a Modbus master that wrote C's requests into
        # its RAM (uart_context_t) and sent the Rust port one USART2 request
        # to 0x01.
        # Not with an RS485 bus run by the CAN hub (--uart-bus): on USART2
        # it would talk into the bank's turns and eat its bytes; with the bus
        # on UART4 the hub's Modbus exchange moves to USART2 (can_hub_client).
        bus = getattr(self, 'uart_bus', None)
        if bus and self.uc.mem_read(FLASH_CONFIG_ADDR + 0xDC, 1)[0] & 0x02:
            log.info(f"LCD on the display bus not attached: {bus} is on the CAN hub's RS485 bus"
                     + (", USART2 carries the hub's Modbus exchange" if bus == "UART4" else ""))
        elif self.uc.mem_read(FLASH_CONFIG_ADDR + 0xDC, 1)[0] & 0x02:
            self.display_bus = DisplayBusMaster(
                self.uc, USART2_BASE, self.display,
                now=lambda: self.vcycles / self.cpu_freq,
                baud=lambda: uart_baud(self, USART2_BASE))
            log.info("LCD on the display bus: Modbus master on USART2, slave 0xE0, "
                     f"{1 / DisplayBusMaster.PERIOD_S:.1f} requests/s")
        # A Seplos V2 ASCII LCD master on UART5 (the inverter RS485 port),
        # only when asked (--uart5-lcd): the user's pack has none there, and
        # with a CAN protocol entry both firmwares keep UART5 off. Works
        # against C V1.43l (lcd_uart5_irq_handler 0x08014ec0); BMS slave
        # address 0x12 (lcd_seplos_dispatch_command).
        if not self.uart5_lcd:
            return
        self.lcd_link = LcdClient(
            self.uc, self.display,
            bms_addr=0x12,
        )
        # Seed display fields so the TUI has keys to render even
        # before the first request cycle completes.
        self.display.seplos_lcd_status = 'starting'
        self.display.seplos_lcd_last_cmd = None
        self.display.seplos_lcd_last_tx = b''
        self.display.seplos_lcd_last_rx = b''
        self.display.seplos_lcd_telemetry = {}
        self.display.seplos_lcd_version = {}
        self.display.seplos_lcd_config = {}
        self.display.seplos_lcd_stats = {
            'requests': 0, 'responses': 0,
            'errors': 0, 'timeouts': 0,
        }
        log.info("Seplos V2 LCD master → UART5 (19200 baud, BMS addr 0x12)")

    def _at_delay_poll(self, pc):
        """The PC is in the SysTick delay_ms wait loop (DELAY_POLL)."""
        for start in (pc, pc - 2, pc - 4):
            try:
                if bytes(self.uc.mem_read(start, len(DELAY_POLL))) == DELAY_POLL:
                    return True
            except UcError:
                pass
        return False

    def _call_site(self):
        """PC and LR, for reports of firmware behaviour."""
        return (f"PC=0x{self.uc.reg_read(UC_ARM_REG_PC):08X} "
                f"LR=0x{self.uc.reg_read(UC_ARM_REG_LR):08X}")

    def _code_on_stack(self, words=96, limit=8):
        """Return-address candidates on the stack (odd words in flash code),
        innermost first: a rough backtrace for a report."""
        try:
            sp = self.uc.reg_read(UC_ARM_REG_SP)
            raw = bytes(self.uc.mem_read(sp, min(words * 4, SRAM_BASE + SRAM_SIZE - sp)))
        except (UcError, ValueError):
            return ""
        out = []
        for (w,) in struct.iter_unpack('<I', raw[:len(raw) & ~3]):
            if w & 1 and FLASH_BASE + 0x8000 <= w < FLASH_BASE + FLASH_SIZE:
                out.append(f"0x{w & ~1:08X}")
                if len(out) >= limit:
                    break
        return " ".join(out)

    def guest_ms(self):
        """Guest time in ms since reset (see vcycles)."""
        return self.vcycles * 1000 // self.cpu_freq

    def backup_domain(self):
        """BKP's registers, then RCC_BDCR: what a system reset or VBAT keeps."""
        return bytes(self.bkp.data) + (self.rcc.regs.get(RCC.BDCR, 0) & 0xFFFFFFFF).to_bytes(4, "little")

    def _print_bkp(self, when):
        """The backup registers that are not 0 (with the bootloader-test
        options: --flash-*, --vbat, --trace-boot), for the sweep's verdict."""
        if self.flash_opts or getattr(self, "vbat_path", None) or getattr(self, "trace_boot", False):
            regs = " ".join(f"{k}=0x{v:04X}" for k, v in self.bkp.nonzero().items()) or "all 0"
            print(f"seplos_emu: BKP {when} ({self.since_power_on_ms():.3f} ms): {regs}", flush=True)

    def since_power_on_ms(self):
        """Guest ms since power-on (over system resets)."""
        return (self.t0_ns + self.guest_ns()) / 1e6

    def _setup_trace_boot(self):
        """--trace-boot: the first entry into each region of the flash per
        start, printed with the time since power-on and the PC. One block
        hook per region, removed at its first hit (no cost after boot)."""
        regions = [("Seplos bootloader", 0x08000000, 0x08001C2B), ("stage 0", 0x08001C2C, 0x08001FFF),
                   ("slot A", 0x08002000, 0x080047FF), ("slot B", 0x08004800, 0x08006FFF),
                   ("record pages", 0x08007000, 0x08007FFF), ("app", 0x08008000, 0x0803CFFF)]
        regions += [(f"{n} (boot alias)", lo - FLASH_BASE, hi - FLASH_BASE)
                    for n, lo, hi in regions if hi < 0x08008000]
        self._boot_hooks = {}

        def hit(uc, addr, size, name):
            print(f"seplos_emu: boot: {name} at {self.since_power_on_ms():.3f} ms (pc 0x{addr:08X})",
                  flush=True)
            h = self._boot_hooks.pop(name, None)
            if h is not None:
                uc.hook_del(h)
        for name, lo, hi in regions:
            self._boot_hooks[name] = self.uc.hook_add(UC_HOOK_BLOCK, hit, name, begin=lo, end=hi)

    def guest_ns(self):
        """Guest time in ns since reset, exact (the engine's clock at the
        current TB) where the engine has one."""
        clock = self._engine_clock
        return (clock() if clock else self.vcycles) * 1_000_000_000 // self.cpu_freq

    def _nvic_active(self, exc):
        """Exception `exc` (16 + IRQ) is active: its handler runs (NVIC_IABR)."""
        irq = exc - 16
        v = struct.unpack('<I', bytes(self.uc.mem_read(0xE000E300 + 4 * (irq // 32), 4)))[0]
        return bool(v >> (irq % 32) & 1)

    def _gpio_mmio_read(self, uc, offset, size, user_data):
        """MMIO read callback for GPIO ports (GPIOA-E at 0x40010800)."""
        address = self._gpio_mmio_base + offset
        periph, poff = self._find_peripheral(address)
        if periph:
            return periph.read(poff, size)
        return 0

    def _gpio_mmio_write(self, uc, offset, size, value, user_data):
        """MMIO write callback for GPIO ports (GPIOA-E at 0x40010800).

        This fires reliably on every write because MMIO bypasses the
        Unicorn JIT TLB fast-path that causes UC_HOOK_MEM_WRITE to be
        missed on Cortex-M3.  Critical for I2C bit-bang detection."""
        address = self._gpio_mmio_base + offset
        periph, poff = self._find_peripheral(address)
        if periph:
            periph.write(poff, size, value)
            if self.trace:
                log.debug(f"  W {periph.name}+0x{poff:02X} [{size}] = 0x{value:08X}")

    def _mmio_periph_read(self, uc, offset, size, user_data):
        """MMIO read callback for peripheral region."""
        address = PERIPH_BASE + offset
        periph, poff = self._find_peripheral(address)
        if periph:
            val = periph.read(poff, size)
            if self.trace:
                log.debug(f"  R {periph.name}+0x{poff:02X} [{size}] = 0x{val:08X}")
            return val
        # Unregistered peripheral — return last written value (like RAM)
        return self._periph_shadow.get(offset & ~3, 0)

    def _mmio_periph_write(self, uc, offset, size, value, user_data):
        """MMIO write callback for peripheral region."""
        address = PERIPH_BASE + offset
        periph, poff = self._find_peripheral(address)
        if periph:
            periph.write(poff, size, value)
            if self.trace:
                log.debug(f"  W {periph.name}+0x{poff:02X} [{size}] = 0x{value:08X}")
        else:
            # Store for unregistered peripherals (read-back)
            self._periph_shadow[offset & ~3] = value

    def fet_current(self, current):
        """--fet-current: the scenario's pack current (10 mA, + = charge) as
        it flows through the MOSFETs the firmware drives
        (src/outputs/mosfet_drive.rs): a charge current needs the charge FET
        (PA11) or the current limiter (PE13) on, a discharge current the
        discharge FET (PA10) or the precharge FET (PD0); otherwise 0. The
        other direction's FET may be off (its body diode conducts). The
        limiter's and the precharge resistor's own limits are not modelled."""
        def on(port, pin):
            r = self.gpio[port].regs
            cr = r.get(0, 0) | (r.get(4, 0) << 32)
            return (cr >> (4 * pin)) & 3 != 0 and (r.get(0xC, 0) >> pin) & 1
        if current > 0 and not (on("A", 11) or on("E", 13)):
            return 0
        if current < 0 and not (on("A", 10) or on("D", 0)):
            return 0
        return current

    def pack_address(self):
        """The firmware's pack address (runtime + 0x70): the Modbus slave
        address of UART4 and of the BLE link."""
        rt = getattr(self, '_rt_addr', BMS_RUNTIME_ADDR)
        return self.uc.mem_read(rt + 0x70, 1)[0]

    def _on_periph_read(self, uc, access, address, size, value, user_data):
        # Skip hook when raw memory reads are in progress (e.g. diagnostic).
        # Without this guard, the hook reads from the empty Python dict and
        # overwrites the backing memory with 0.
        if getattr(self, '_raw_mem_read', False):
            return True  # Don't overwrite backing memory with Python dict values
        periph, offset = self._find_peripheral(address)
        if periph:
            val = periph.read(offset, size)
            # Write the value so the CPU reads it
            if size == 4:
                uc.mem_write(address, struct.pack('<I', val & 0xFFFFFFFF))
            elif size == 2:
                uc.mem_write(address, struct.pack('<H', val & 0xFFFF))
            elif size == 1:
                uc.mem_write(address, struct.pack('<B', val & 0xFF))
            if self.trace:
                log.debug(f"  R {periph.name}+0x{offset:02X} [{size}] = 0x{val:08X}")
        return True

    def _on_periph_write(self, uc, access, address, size, value, user_data):
        periph, offset = self._find_peripheral(address)
        if periph:
            periph.write(offset, size, value)
            if self.trace:
                log.debug(f"  W {periph.name}+0x{offset:02X} [{size}] = 0x{value:08X}")
        return True

    def _on_fetch_unmapped(self, uc, access, address, size, value, user_data):
        """Handle fetch from unmapped memory."""
        log.error(f"FETCH from unmapped address 0x{address:08X} "
                  f"(PC=0x{uc.reg_read(UC_ARM_REG_PC):08X})")
        return False

    def _on_mem_unmapped(self, uc, access, address, size, value, user_data):
        """Handle unmapped memory access — provide default values."""
        if self.trace:
            access_type = "READ" if access in (UC_MEM_READ_UNMAPPED, UC_MEM_READ_PROT) else "WRITE"
            pc = uc.reg_read(UC_ARM_REG_PC)
            log.warning(f"Unmapped {access_type} at 0x{address:08X} size={size} "
                        f"(PC=0x{pc:08X})")
        return True

    # ----- Cortex-M3 Exception Handling -----

    def _run_isr_irq(self, irq_num):
        """Pend an external IRQ via the fork's C NVIC.  The C NVIC
        consults its own ISER/priority state and takes the exception
        on the next TB boundary inside `emu_start` — no manual frame
        push, no Python gatekeeping.  Safe to call from any context;
        pending a masked or already-active exception is idempotent.
        """
        self.uc.ctl_nvic_set_pending(16 + irq_num)

    # ----- The board's limits -----

    def _watch_board_limits(self):
        """--board: every CAN 0x351 the firmware sends (CVL, CCL, DCL in
        0.1 V / 0.1 A, little-endian; Pylon and Victron alike) must ask for
        no more than the board allows and the config page says: CCL at
        most the board's max_charge_current_a and the configured charge
        request (cfg+0xCC, A), DCL at most its rated_current_a and the
        configured discharge request (cfg+0xCE, A, stored negative). A
        configured 0 bounds nothing. The first breach is logged ("BOARD
        LIMIT") and, with --board-limits error (the default), ends the run
        with exit code 4."""
        can = self.can2
        orig = can._log_tx
        b = self.board

        def log_tx(tir_offset):
            orig(tir_offset)
            fid, data = can.tx_log[-1]
            if fid != 0x351 or len(data) < 6:
                return
            ccl = int.from_bytes(bytes(data[2:4]), "little")
            dcl = int.from_bytes(bytes(data[4:6]), "little")
            cfg = bytes(self.uc.mem_read(FLASH_CONFIG_ADDR + 0xCC, 4))
            chg_cfg = int.from_bytes(cfg[0:2], "little")
            dsg_cfg = abs(int.from_bytes(cfg[2:4], "little", signed=True))
            breaches = []
            for what, got, board_a, cfg_a, key in (
                    ("CCL", ccl, b["max_charge_current_a"], chg_cfg, "max_charge_current_a"),
                    ("DCL", dcl, b["rated_current_a"], dsg_cfg, "rated_current_a")):
                if got > board_a * 10:
                    breaches.append(f"{what} {got / 10:g} A above the board's {board_a} A ({b['name']} {key})")
                if 0 < cfg_a < 0xFFFF and got > cfg_a * 10:
                    breaches.append(f"{what} {got / 10:g} A above the configured {cfg_a} A")
            if breaches and not self.board_violation:
                self.board_violation = f"t={self.since_power_on_ms():.0f} ms: " + "; ".join(breaches)
                log.error(f"BOARD LIMIT: {self.board_violation}")

        can._log_tx = log_tx

    # ----- Battery Data Injection -----

    def _detect_firmware_addrs(self):
        """Auto-detect all firmware-version-specific RAM addresses.

        Scans the firmware binary for distinctive instruction patterns
        to locate key data structures. No hardcoded addresses needed.
        """
        try:
            flash = bytes(self.uc.mem_read(FLASH_BASE, FLASH_SIZE))
        except Exception:
            log.warning("Could not read flash for address detection")
            return

        def find_ptr_near(pattern, reg_code, search_range=300):
            """Find a SRAM pointer loaded via LDR Rn,[PC,#imm] near pattern."""
            for i in range(len(flash) - len(pattern)):
                if flash[i:i+len(pattern)] != pattern:
                    continue
                for j in range(max(0, i - search_range), i, 2):
                    hw = struct.unpack_from('<H', flash, j)[0]
                    if (hw >> 8) == reg_code:
                        imm = (hw & 0xFF) * 4
                        pc_al = ((FLASH_BASE + j) + 4) & ~3
                        ptr_off = (pc_al + imm) - FLASH_BASE
                        if 0 <= ptr_off + 4 <= len(flash):
                            val = struct.unpack_from('<I', flash, ptr_off)[0]
                            if SRAM_BASE <= val < SRAM_BASE + SRAM_SIZE:
                                return val, ptr_off
                return None, None
            return None, None

        # 1. bms_runtime: LDRB.W R0,[R4,#0xDC] = F894 00DC
        rt, rt_pool = find_ptr_near(
            bytes([0x94, 0xF8, 0xDC, 0x00]), 0x4C)
        if rt:
            self._rt_addr = rt
            log.info(f"  bms_runtime = 0x{rt:08X}")

            # 2. bms_config: at rt_pool - 4 in main's literal pool
            if rt_pool and rt_pool >= 4:
                cfg = struct.unpack_from('<I', flash, rt_pool - 4)[0]
                if SRAM_BASE <= cfg < SRAM_BASE + SRAM_SIZE:
                    self._cfg_addr = cfg
                    log.info(f"  bms_config  = 0x{cfg:08X}")

            # 3. afe_context: at rt_pool - 8 in main's literal pool
            if rt_pool and rt_pool >= 8:
                afe = struct.unpack_from('<I', flash, rt_pool - 8)[0]
                if SRAM_BASE <= afe < SRAM_BASE + SRAM_SIZE:
                    self._afe_context_addr = afe
                    log.info(f"  afe_context = 0x{afe:08X}")

        # 4. calib_table: near bms_config in process_cell_voltages pool
        cfg_val = getattr(self, '_cfg_addr', BMS_CONFIG_ADDR)
        cfg_needle = struct.pack('<I', cfg_val)
        for i in range(len(flash) - 12):
            if flash[i:i+4] == cfg_needle:
                v = struct.unpack_from('<I', flash, i + 8)[0]
                if SRAM_BASE + 0x800 <= v < SRAM_BASE + SRAM_SIZE:
                    self._calib_addr = v
                    log.info(f"  calib_table = 0x{v:08X}")
                    break

        # 6. Shared telemetry buffer: near CAN extended ID 0x30100
        telem_id = struct.pack('<I', 0x00030100)
        for i in range(len(flash) - 4):
            if flash[i:i+4] == telem_id:
                for k in range(-40, 0, 4):
                    if 0 <= i + k < len(flash) - 4:
                        v = struct.unpack_from('<I', flash, i + k)[0]
                        if SRAM_BASE + 0x3000 <= v < SRAM_BASE + SRAM_SIZE:
                            self._telem_buf_addr = v
                            log.info(f"  telem_buf   = 0x{v:08X}")
                            break
                break

        # 8. USART2 LCD context: look for LDRB.W Rx,[Ry,#0xBD] near TST Rx,#0x02
        #    The LDR Ry,[PC,#imm] just before loads the context pointer.
        #    Pattern: LDR R4,[PC+imm] ... LDRB.W R0,[R4,#0xBD] (F894 00BD)
        pat_lcd = bytes([0x94, 0xF8, 0xBD, 0x00])  # LDRB.W R0,[R4,#0xBD]
        for j in range(0, len(flash) - 4):
            if flash[j:j+4] == pat_lcd:
                # Search backwards for LDR R4,[PC,#imm] (01001100 = 0x4Cxx)
                for k in range(j - 2, max(0, j - 40), -2):
                    hw = struct.unpack_from('<H', flash, k)[0]
                    if (hw >> 8) == 0x4C:  # LDR R4,[PC,#imm]
                        imm = (hw & 0xFF) * 4
                        pc_al = ((FLASH_BASE + k) + 4) & ~3
                        ptr_off = (pc_al + imm) - FLASH_BASE
                        if 0 <= ptr_off + 4 <= len(flash):
                            val = struct.unpack_from('<I', flash, ptr_off)[0]
                            if SRAM_BASE <= val < SRAM_BASE + 0x8000:
                                self._usart2_lcd_ctx = val
                                log.info(f"  usart2_lcd  = 0x{val:08X}")
                                break
                if hasattr(self, '_usart2_lcd_ctx'):
                    break

    def _init_isr_state(self):
        """Initialize global RAM state required by ISR handlers.

        The SysTick and TIM2 ISR handlers access numerous global variables
        via computed branches and state machines. These must be initialized
        to safe values before ISR injection can begin.

        Addresses are found by scanning the firmware binary, not hardcoded.
        """
        uc = self.uc

        # Auto-detect all firmware-specific RAM addresses. The patterns are
        # the C compiler's code for C data structures: C images only (on
        # another image a match would be some unrelated literal, and the
        # write below would land in its RAM).
        if self.c_image:
            self._detect_firmware_addrs()

        # (A pre-set of C's CAN state counter to 4900 of 5000 used to be
        # written here: C's first CAN frame came some 5 s early. C now waits
        # its own time, as on the board and as the Rust port does.)

        log.info("ISR global state initialized")

    # bms_runtime_state_t field offsets (for display/telemetry readback)
    class RT:
        PACK_VOLTAGE          = 0x00   # u16, 10mV — computed by firmware
        PACK_CURRENT          = 0x02   # i16, 10mA — computed by firmware
        CYCLE_COUNT           = 0x08   # u16 — discharge cycle count (persistent)
        CHARGE_VOLTAGE_LIMIT  = 0x14   # u16, 10mV
        CAN_CHARGE_LIMIT      = 0x18   # u16, 10mA — read by CAN telemetry protocols
        CAN_DISCHARGE_LIMIT   = 0x1A   # u16, 10mA — read by CAN telemetry protocols
        CELL_VOLTAGE_AVG      = 0x1C   # u16, mV
        COMPUTED_DCHG_LIMIT   = 0x1E   # u16 — written by compute_charge_discharge_limits
        COMPUTED_CHG_LIMIT    = 0x20   # u16 — written by compute_charge_discharge_limits
        CELL_VOLTAGES         = 0x24   # u16[16], mV — all 16 cells contiguous (0x24..0x43)
        CHARGE_DISCHARGE_STATE = 0x60  # u8, bit0=dchg bit1=chg
        MOSFET_CONTROL        = 0x67   # u8, bit1=CHG bit2=DCHG bit4=force_off bit5=precharge
        CHARGE_STATE          = 0x8D   # u8, charge state byte
        RAW_CURRENT_ADC       = 0x98   # i16, 10mA — filter input
        RAW_CELL_VOLTAGES     = 0x9E   # u16[16], mV — process_cell_voltages input
        NTC_TEMPERATURES      = 0xBE   # i16[4], Kelvin×10
        MOSFET_TEMPERATURE    = 0xCE   # i16, Kelvin×10
        AMBIENT_TEMPERATURE   = 0xD0   # i16, Kelvin×10
        TASK_FLAGS            = 0xDC   # u8, bit5=fast bit6=ADC bit7=slow

    # bms_config_t field offsets
    class CFG:
        BATTERY_TYPE          = 0x00   # u16
        CELLS_IN_SERIES       = 0x02   # u16
        RATED_CAPACITY_AH     = 0x9E   # u16
        CHARGE_CAPACITY_AH    = 0xB6   # u16
        CHARGE_CURRENT_LIMIT  = 0xCC   # u16, 10mA
        DISCHARGE_CURRENT_LIMIT = 0xCE # u16, 10mA

    # afe_context_t field offsets
    class AFE:
        DATA_READY            = 0x193  # u8
        INIT_COMPLETE         = 0x194  # u8

    # ----- Status Display -----

    def _update_display(self):
        """Update display backend with current BMS state."""
        d = self.display

        # Update timing
        d.vtime_ms = self.guest_ms()
        d.wall_time = time.time() - self._start_time

        # MCU memory state
        try:
            d.sp = self.uc.reg_read(UC_ARM_REG_SP)
            # SRAM usage: scan from top of SRAM downward to find highest used byte
            # This is expensive, so only do it every ~10 updates
            if not hasattr(self, '_sram_scan_counter'):
                self._sram_scan_counter = 0
            self._sram_scan_counter += 1
            if self._sram_scan_counter % 10 == 1:
                # Quick scan: check 1KB blocks from top down
                sram_top = SRAM_BASE + SRAM_SIZE
                used = SRAM_SIZE
                for offset in range(SRAM_SIZE - 1024, 0, -1024):
                    block = bytes(self.uc.mem_read(SRAM_BASE + offset, 1024))
                    if block != b'\x00' * 1024:
                        used = offset + 1024
                        break
                else:
                    used = 0
                self._sram_used_cache = used
            d.sram_used = getattr(self, '_sram_used_cache', 0)
        except Exception:
            d.sp = 0
            d.sram_used = 0

        # LED bar from GPIO state
        if not hasattr(self, '_led_tracker'):
            self._led_tracker = LEDBarTracker(self.gpio)
        d.update_leds(self._led_tracker.update())

        # BMS telemetry (display only): for a C image read directly from RAM;
        # otherwise the display bus master's replies populate the display
        # (DisplayBusMaster, via _handle_response) -- RAM only without one.
        rt = getattr(self, '_rt_addr', BMS_RUNTIME_ADDR)
        if self.c_image or self.display_bus is None:
            telem = read_bms_telemetry(self.uc, rt)
            if telem:
                d.pack_v = telem['pack_v']
                d.pack_i = telem['pack_i']
                d.soc = telem['soc']
                d.faults = telem['faults']
                d.mosfet = telem['mosfet']
                d.flags = telem['flags']
                d.cells = telem['cells']
                d.temps = telem['temps']
        else:
            # Rust firmware: read temperatures from runtime struct (same
            # as original firmware — temps come from ADC/AFE, not Modbus).
            try:
                ntc = bytes(self.uc.mem_read(rt + 0xBE, 8))
                mos_amb = bytes(self.uc.mem_read(rt + 0xCE, 4))
                temps = []
                for i in range(4):
                    kt = struct.unpack_from('<h', ntc, i * 2)[0]
                    if kt > 0:
                        temps.append((kt - 2731) / 10.0)
                mos_t = struct.unpack_from('<h', mos_amb, 0)[0]
                amb_t = struct.unpack_from('<h', mos_amb, 2)[0]
                if mos_t > 0:
                    temps.append((mos_t - 2731) / 10.0)
                if amb_t > 0:
                    temps.append((amb_t - 2731) / 10.0)
                if temps:
                    d.temps = temps
            except Exception:
                pass

        # --- Column 1: Injected values (scenario / battery model) ---
        bat = self.battery
        d.injected_cells = list(bat.cell_voltages)
        d.injected_current = bat.pack_current
        d.injected_soc = bat.soc_permille
        d.injected_temps = {
            'cell': list(bat.cell_temps),
            'mosfet': bat.mosfet_temp,
            'ambient': bat.ambient_temp,
        }
        # Scenario label
        sr = self.scenario_runner
        if sr.active:
            step = sr.active
            d.scenario_label = getattr(step, 'active_label', str(step))
        else:
            d.scenario_label = 'Idle'
        # EEPROM state
        if hasattr(self, 'rtc_store'):
            try:
                raw = self.rtc_store.read(0x14, 12)
                if len(raw) >= 12 and raw[11] == 0xA5:
                    # Layout: [0:2]=soc(u16), [2:4]=charge(u16),
                    # [4:6]=full_cap_wh(u16), [6:8]=remaining_wh(u16),
                    # [8:10]=cycle_count(u16), [10]=reserved, [11]=magic
                    soc = struct.unpack_from('<H', raw, 0)[0]
                    full = struct.unpack_from('<H', raw, 4)[0]
                    rem = struct.unpack_from('<H', raw, 6)[0]
                    cyc = struct.unpack_from('<H', raw, 8)[0]
                    d.eeprom_state = {
                        'soc_stored': soc,
                        'remaining_wh': rem,
                        'full_capacity_wh': full,
                        'cycle_count': cyc,
                    }
            except Exception:
                pass
        # Config snapshot — read from flash (works for both original and Rust firmware)
        try:
            cfg_raw = bytes(self.uc.mem_read(FLASH_CONFIG_ADDR, 0xE0))
            d.config_snapshot = {
                'battery_type': struct.unpack_from('<H', cfg_raw, 0xC0)[0],
                'cells_in_series': struct.unpack_from('<H', cfg_raw, 0x02)[0],
                'cell_ov_threshold': struct.unpack_from('<H', cfg_raw, 0x1A)[0],
                'cell_uv_threshold': struct.unpack_from('<H', cfg_raw, 0x22)[0],
                'rated_capacity_ah': struct.unpack_from('<H', cfg_raw, 0xB0)[0] // 100,
                'protocol_index': struct.unpack_from('<H', cfg_raw, 0xD0)[0],
                'capacity_scale': getattr(self, 'capacity_scale', 1.0),
            }
        except Exception:
            pass

        # --- CAN frames + decode ---
        if not hasattr(self, '_can_decoder'):
            from display import PylonCANDecoder
            self._can_decoder = PylonCANDecoder()
        # Feed the decoder with frames emitted since the LAST display
        # update so no frame gets skipped.  Rust's Pylon V1.3 task cycles
        # 7 frames per second; a fixed tail window smaller than the full
        # cycle would miss state-0 (0x351) or state-1 (0x355) whenever
        # the display samples mid-cycle.
        for _, periph in self.periph_map:
            if isinstance(periph, CAN) and periph.tx_log:
                last_len = getattr(periph, '_tui_tx_cursor', 0)
                new_frames = periph.tx_log[last_len:]
                periph._tui_tx_cursor = len(periph.tx_log)
                for can_id, data in new_frames:
                    d.update_can_frame(periph.name, can_id, data)
                    self._can_decoder.feed(can_id, data)
        d.can_decoded = dict(self._can_decoder.decoded)

        # UART frames
        for _, periph in self.periph_map:
            if isinstance(periph, USART) and periph.tx_buf:
                d.update_uart_frame(periph.name, bytes(periph.tx_buf))

        # RTT/defmt console output
        if not hasattr(self, '_rtt_reader'):
            self._rtt_reader = RTTReader()
        if not hasattr(self, '_defmt_decoder'):
            from display import DefmtDecoder
            self._defmt_decoder = DefmtDecoder(self.firmware_path)
        rtt = self._rtt_reader
        if not rtt.control_block_addr:
            rtt.find_control_block(self.uc)
        if rtt.control_block_addr:
            raw = rtt.read(self.uc)
        else:
            raw = b''
        # Drain the defmt decoder (output may arrive after feed)
        decoder = self._defmt_decoder
        if hasattr(d, 'console_lines'):
            if decoder._proc:
                # defmt firmware: feed raw data and drain decoded lines
                defmt_lines = decoder.feed(raw)
                if defmt_lines:
                    d.console_lines.extend(defmt_lines)
            elif raw:
                # No defmt decoder: plain-text RTT fallback
                try:
                    text = raw.decode('utf-8', errors='replace').strip()
                    if text:
                        for line in text.split('\n'):
                            d.console_lines.append(line)
                except Exception:
                    d.console_lines.append(f"[RTT {len(raw)}B] {raw[:20].hex()}")

        d.render()

        # Record snapshot
        if self.recorder._started:
            vtime_ms = self.guest_ms()
            can_frames = []
            for _, periph in self.periph_map:
                if isinstance(periph, CAN):
                    can_frames.extend(periph.tx_log[-3:])
            self.recorder.snapshot(vtime_ms, self.battery, d, can_frames)

    # ----- Run -----

    def _push_adc_samples(self):
        """Refresh the C-side ADC1 sample table from the battery model.

        The C ADC model serves samples by sequence POSITION (not by
        SQR-programmed channel number) because firmware uses dual
        ADC + continuous conversion + circular DMA — complex features
        we do not emulate.  We supply samples in the order firmware's
        DMA reads them per scan, which matches the C firmware
        ``process_adc_readings`` buffer layout at 0x08008b98:

            pos 0 -> ntc_temperatures[0] (cell 0 NTC)
            pos 1 -> ntc_temperatures[1] (cell 1 NTC)
            pos 2 -> ntc_temperatures[2] (cell 2 NTC)
            pos 3 -> ntc_temperatures[3] (cell 3 NTC)
            pos 4 -> mosfet_temp
            pos 5 -> ambient_temp
            pos 6 -> battery_voltage (pack voltage divider)
        """
        try:
            vals = self.battery.get_adc_values()
            # vals is already in firmware sequence order:
            # [NTC0, NTC1, NTC2, NTC3, MOSFET, AMBIENT, PACK_V]
            self.uc.ctl_adc_push_samples(ADC1_BASE, list(vals))
        except Exception as e:
            log.debug(f"ctl_adc_push_samples: {e}")

    def run(self):
        """Main emulation loop."""
        uc = self.uc

        # Set initial state from vector table
        uc.reg_write(UC_ARM_REG_SP, self.initial_sp)
        # xPSR: T-bit (bit 24) MUST be set for Thumb mode execution
        uc.reg_write(UC_ARM_REG_XPSR, 1 << 24)
        pc = self.initial_pc & ~1  # Clear thumb bit for address
        uc.reg_write(UC_ARM_REG_PC, pc)

        # ----- Write flash config to 0x0803E000 -----
        # flash_config_verify_and_restore reads bms_config_t from here.
        flash_cfg = build_flash_config(self.bms_config)
        if self.cfg_page == "erased":
            # --cfg-page erased: the firmware finds no config and uses
            # (and writes) its own built-in defaults
            flash_cfg = b"\xff" * len(flash_cfg)
        elif self.cfg_page != "emu":
            # --cfg-page FILE: a raw config page (e.g. another board's, as
            # its firmware left it)
            flash_cfg = open(self.cfg_page, "rb").read()
        if not self.restored:  # after a system reset the flash is the firmware's
            uc.mem_write(FLASH_CONFIG_ADDR, flash_cfg)
            uc.mem_write(FLASH_CONFIG_ADDR - FLASH_BASE, flash_cfg)

        # ----- Write config2 (calibration) to 0x0803F000 -----
        # 37 words: 16 cell calibration (5000 each) + current cal + checksum.
        # read_adc_channels uses config2+0x20 (current offset) and
        # config2+0x22 (current cal_factor). With cal=5000, offset=0:
        # result = (5000 * raw) / 5000 = raw (pass-through).
        cfg2 = bytearray(0x94)  # 148 bytes = 37 words
        for i in range(16):
            struct.pack_into('<H', cfg2, i * 2, 5000)  # cell calibration
        struct.pack_into('<H', cfg2, 0x20, self.cal_offset & 0xFFFF)  # current offset (--cal-offset, 0)
        struct.pack_into('<H', cfg2, 0x22, self.cal_gain)   # current cal_factor (--cal-gain; 5000 = unity for /5000)
        # Product identity (Modbus FC04 0x1700 = cfg2[0x28:0x8E], raw ASCII),
        # as in V1.43l's built-in defaults at 0x0801E540. The Seplos PC tool
        # reads this block first when scanning for a BMS.
        cfg2[0x28:0x28 + 20] = b"XZH-ElecTech Co.,Ltd"           # manufacturer
        cfg2[0x3C:0x3C + 17] = b"XZH16S100A-TEST01"              # model
        if self.board and "model" in self.board["calibration"]:
            # --board: the factory's model string
            cfg2[0x3C:0x50] = self.board["calibration"]["model"].encode().ljust(20, b"\0")
        cfg2[0x50:0x50 + 22] = b"1500000000000000000000"         # serial
        # Checksum: ~sum - 1 of first 36 words, stored at word 36 (offset 0x90)
        checksum = 0
        for i in range(36):
            checksum = (checksum + struct.unpack_from('<I', cfg2, i * 4)[0]) & 0xFFFFFFFF
        struct.pack_into('<I', cfg2, 0x90, (~checksum - 1) & 0xFFFFFFFF)
        if self.cal_page == "erased":
            # --cal-page erased: the firmware's own calibration defaults
            cfg2 = bytearray(b"\xff" * len(cfg2))
        elif self.cal_page != "emu":
            # --cal-page FILE: a raw calibration page (0x94 bytes)
            cfg2 = bytearray(open(self.cal_page, "rb").read())
        if not self.restored:
            uc.mem_write(FLASH_CONFIG2_ADDR, bytes(cfg2))
            uc.mem_write(FLASH_CONFIG2_ADDR - FLASH_BASE, bytes(cfg2))

        # Startup banner (CLI only — TUI replaces self.display before run())
        fc = flash_cfg
        chem = "LFP" if struct.unpack_from('<H', fc, 0xC0)[0] == 0 else "Li-ion"
        self._startup_info = (
            f"Starting Seplos BMS emulation...\n"
            f"  SP   = 0x{self.initial_sp:08X}\n"
            f"  PC   = 0x{pc:08X}\n"
            f"  VTOR = 0x{self.vtor:08X}\n"
            f"  Config: {struct.unpack_from('<H', fc, 0x02)[0]}S {chem}  "
            f"{struct.unpack_from('<H', fc, 0xB0)[0]//100}Ah  "
            f"Ilim {struct.unpack_from('<H', fc, 0xB4)[0]/100:.0f}A  "
            f"OVP {struct.unpack_from('<H', fc, 0x1A)[0]}mV  "
            f"UVP {struct.unpack_from('<H', fc, 0x22)[0]}mV\n"
            f"  Battery: {self.battery.cell_count} cells  "
            f"{self.battery.cell_voltages} mV\n"
        )
        if isinstance(self.display, CLIDisplay):
            print(self._startup_info)
        else:
            # TUI mode — send to console widget
            for line in self._startup_info.strip().split('\n'):
                self.display.console_lines.append(line)

        # (C's I2C bus-timing delay functions used to be patched to BX LR
        # here. They now run, as the Rust port's do: the bit-bang I2C models
        # take any timing, and C's transfers last as on the board.)

        # ----- Attach I2C slave devices to GPIO buses -----
        if hasattr(self, 'eeprom'):
            if self.eeprom_write_cycle_ms is None:
                self.eeprom_write_cycle_ms = EEPROM_WRITE_CYCLE_MS if self._engine_clock else 0.0
            elif self.eeprom_write_cycle_ms and not self._engine_clock:
                log.warning("EEPROM write cycle on a guest clock without the WFI/WFE fast-forward: "
                            "a firmware that sleeps through its wait sees the chip busy too long")
            twr = self.eeprom_write_cycle_ms / 1000.0
            self.eeprom_chip = I2CEEPROM(self.eeprom, now=lambda: self.vcycles / self.cpu_freq,
                                         write_cycle_s=twr, site=self._call_site,
                                         trace=self._code_on_stack,
                                         dead_s=getattr(self, "eeprom_dead_ms", 0.0) / 1000.0)
            if self.eeprom_chip.dead_s:
                log.info(f"EEPROM does not answer until {self.eeprom_chip.dead_s * 1000:g} ms guest time")
            self.i2c_bus1.attach(0x50, self.eeprom_chip)
            log.info(f"Attached 24C512 EEPROM (0x50) to I2C Bus 1 (GPIOE), "
                     f"write cycle {self.eeprom_write_cycle_ms:g} ms guest time")
        if hasattr(self, 'rtc_store'):
            self.rtc_chip = I2CRTC(self.rtc_store, now=lambda: self.vcycles / self.cpu_freq)
            self.i2c_bus1.attach(0x32, self.rtc_chip)
            log.info("Attached RTC (0x32) to I2C Bus 1 (GPIOE)")

        # Attach AFE chip to I2C Bus 2 (GPIOC, address 0x1A)
        self.afe_slave = I2CAFE(self.battery)
        self.i2c_bus2.attach(0x1A, self.afe_slave)
        log.info("Attached AFE (0x1A) to I2C Bus 2 (GPIOC)")

        # Attach fuel gauge to I2C Bus 3 (GPIOC, address 0x40)
        self.fuel_gauge = I2CFuelGauge(self.battery,
                                       gate=self.fet_current if getattr(self, "fet_gating", False) else None)
        self.i2c_bus3.attach(0x40, self.fuel_gauge)
        log.info("Attached Fuel Gauge (0x40) to I2C Bus 3 (GPIOC)")

        # Boot progress logging at C V1.43l function addresses: one code hook
        # per address, only on that image (FW_IMAGES). It used to be a single
        # UC_HOOK_CODE over every instruction, removed only once all the
        # milestones were seen -- never on another image, so a Rust image
        # paid a Python call per instruction for its whole run.
        self._boot_milestones = {
            0x08019E40: "main()",
            0x08009C24: "system_init()",
            0x08014A7C: "rcc_system_clock_init()",
            0x080101E0: "led_bar_gpio_init()",
            0x0800F664: "gpio_init_all_peripherals()",
            0x080086E4: "afe_chip_init()",
            0x08012BD4: "rtc_init_and_validate()",
            0x08012C20: "after read_eeprom_data_from_rtc()",
            0x0800907C: "validation check",
            0x08010E84: "flash_config_verify_and_restore()",
            0x0801448C: "apply_config_changes()",
            0x0800A894: "compute_capacity_parameters()",
            0x0800A934: "compute_current_capacity()",
            0x0801A1E8: "lcd_and_uart_peripheral_init()",
            0x08013F88: "systick_timer_init()",
            0x08008B88: "adc_subsystem_init()",
            0x08014170: "exti_gpio_init() [0x14170]",
            0x08014220: "exti_gpio_init() [0x14220]",
            0x0800FC68: "i2c_eeprom_init()",
            0x0800FD60: "spi_lcd_gpio_init()",
            0x0800FF38: "can_and_rs485_init()",
            0x0800FECC: "rs485_timer_disable()",
            0x080104BC: "can2_and_rs485_2_init()",
            0x08009A0C: "ble_gpio_and_uart_init()",
            0x08019E50: "==> main loop body",
        }
        self._seen_milestones = set()
        def _milestone_hook(uc_, addr, size, user_data):
            if addr in self._boot_milestones and addr not in self._seen_milestones:
                self._seen_milestones.add(addr)
                label = self._boot_milestones[addr]
                log.info(f"  BOOT: {label}")
                # Dump EEPROM data at key points
                if addr in (0x0800A894, 0x0801448C, 0x08010E84, 0x08009058, 0x08012C20):
                    try:
                        ee = bytes(uc_.mem_read(0x200033B4, 12))
                        full = struct.unpack_from('<H', ee, 4)[0]
                        rem = struct.unpack_from('<H', ee, 6)[0]
                        log.info(f"    eeprom_data: full={full} rem={rem} raw={ee.hex()}")
                    except Exception:
                        pass
                # Enable I2C read tracing after rtc_init starts
                if addr == 0x08012BD4:  # rtc_init_and_validate
                    self._i2c_boot_trace = True
                    log.info("    [I2C boot trace enabled]")
                # Dump stack at validation check in read_eeprom_data_from_rtc
                if addr == 0x0800907C:
                    sp = uc_.reg_read(UC_ARM_REG_SP)
                    local = bytes(uc_.mem_read(sp, 12))
                    magic = local[11]
                    full = struct.unpack_from('<H', local, 4)[0]
                    rem = struct.unpack_from('<H', local, 6)[0]
                    buf = bytes(uc_.mem_read(0x2000413A, 12))
                    log.info(f"    VALIDATION: stack={local.hex()} magic=0x{magic:02X} full={full} rem={rem}")
                    log.info(f"    BLE_RX_BUF: {buf.hex()}")
                # One-shot: each milestone's hook goes once it has been seen.
                h = self._milestone_hook_handles.pop(addr, None)
                if h is not None:
                    uc_.hook_del(h)
                if not self._milestone_hook_handles:
                    log.info("  Boot milestones complete, code hooks removed")
        self._milestone_hook_handles = {}
        if self.fw_profile == "c-v1.43l":
            for a in self._boot_milestones:
                self._milestone_hook_handles[a] = uc.hook_add(
                    UC_HOOK_CODE, _milestone_hook, begin=a, end=a)

        # [LCD-TX] Instrumentation for embassy BufferedUart<UART5> TX stalls.
        # Gated on TRACE_LCD_TX=1. The addresses are from one Rust build (the
        # UART5 LCD port, now in attic/): never on a C image.
        # Answers:
        #  (1) how many times UART5 ISR is entered per burst,
        #  (2) CR1.TXEIE state on each entry,
        #  (3) whether each ISR entry actually writes DR.
        if os.environ.get('TRACE_LCD_TX') and not self.c_image:
            # Real State struct layout (Rust reordered fields — not source order!):
            #   BUFFERED_STATE @ 0x20000048
            #   +0x00: rx_buf  RingBuffer {buf, len, start, end} (16B)
            #   +0x10: tx_buf  RingBuffer {buf@+0x10, len@+0x14, start@+0x18, end@+0x1C} (16B)
            #   +0x20: rx_waker (AtomicWaker, 8B)
            #   +0x28: tx_waker (AtomicWaker, 8B)
            #   +0x30: eager_reads (AtomicUsize, 4B)
            #   +0x34: tx_done  (AtomicBool)
            #   +0x35: tx_rx_refcount (AtomicU8)
            #   +0x36: half_duplex_readback (AtomicBool)
            # Evidence: on_interrupt at 0x0801190e — `add sl, #16` passed to
            # pop_slice (tx path), bare sl to push_slice (rx path),
            # `strb [sl, #52]` for tx_done, `ldrb [sl, #54]` for half_duplex.
            BS = 0x20000048
            TX_BUF_BUF   = BS + 0x10  # 0x20000058 AtomicPtr
            TX_BUF_LEN   = BS + 0x14  # 0x2000005C
            TX_BUF_START = BS + 0x18  # 0x20000060
            TX_BUF_END   = BS + 0x1C  # 0x20000064
            RX_BUF_BUF   = BS + 0x00
            RX_BUF_LEN   = BS + 0x04
            TX_DONE      = BS + 0x34  # 0x2000007C AtomicBool
            self._lcd_tx_isr_n = [0]
            self._lcd_tx_on_int_n = [0]
            self._lcd_tx_dr_writes = [0]
            self._lcd_tx_push_n = [0]

            def _snap_state(uc_):
                try:
                    return bytes(uc_.mem_read(BS, 64))
                except Exception:
                    return b''

            def _fmt_state(blob):
                if len(blob) < 64:
                    return "(read-fail)"
                # Show tx_buf (16B at +0x10) and tx_done/refs at +0x34
                import struct as _s
                rxb, rxl, rxs, rxe = _s.unpack_from('<IIII', blob, 0x00)
                txb, txl, txs, txe = _s.unpack_from('<IIII', blob, 0x10)
                tx_done = blob[0x34]
                rc      = blob[0x35]
                hdup    = blob[0x36]
                return (f"rx[buf=0x{rxb:08X} len={rxl} s={rxs} e={rxe}] "
                        f"tx[buf=0x{txb:08X} len={txl} s={txs} e={txe}] "
                        f"tx_done={tx_done} rc={rc} hdup={hdup}")

            def _lcd_tx_isr_entry(uc_, addr, sz, ud):
                self._lcd_tx_isr_n[0] += 1
                n = self._lcd_tx_isr_n[0]
                try:
                    mr = lambda a: int.from_bytes(uc_.mem_read(a, 4), 'little')
                    cr1 = mr(0x4000500C) & 0xFFFF
                    sr  = mr(0x40005000) & 0xFFFF
                    txeie = bool(cr1 & (1 << 7))
                    blob = _snap_state(uc_)
                except Exception as e:
                    print(f"[LCD-TX] ISR#{n} read-fail: {e}", flush=True)
                    return
                print(f"[LCD-TX] ISR#{n} CR1=0x{cr1:04X} TXEIE={int(txeie)} SR=0x{sr:04X} {_fmt_state(blob)}", flush=True)
                print(f"[LCD-TX]   state[0x48..0x88] = {blob.hex()}", flush=True)

            def _lcd_tx_on_int_entry(uc_, addr, sz, ud):
                self._lcd_tx_on_int_n[0] += 1
                print(f"[LCD-TX] on_interrupt#{self._lcd_tx_on_int_n[0]} (trampoline->embassy ok)", flush=True)

            def _lcd_tx_dr_write(uc_, access, address, size, value, ud):
                self._lcd_tx_dr_writes[0] += 1
                isr_n = self._lcd_tx_isr_n[0]
                print(f"[LCD-TX] DR<-0x{value & 0xFF:02X} (ISR#{isr_n}, DR-write#{self._lcd_tx_dr_writes[0]})", flush=True)

            def _lcd_tx_push_done(uc_, addr, sz, ud):
                # push_done entry: r0 = &Writer = &&RingBuffer; *r0 = RingBuffer ptr
                # r1 = nbytes pushed
                try:
                    r0 = uc_.reg_read(UC_ARM_REG_R0)
                    r1 = uc_.reg_read(UC_ARM_REG_R1)
                    rb_ptr = int.from_bytes(uc_.mem_read(r0, 4), 'little')
                except Exception as e:
                    print(f"[LCD-TX] push_done read-fail: {e}", flush=True)
                    return
                # Only log pushes into tx_buf (0x20000058) of UART5 BUFFERED_STATE
                if rb_ptr == TX_BUF_BUF:
                    self._lcd_tx_push_n[0] += 1
                    n = self._lcd_tx_push_n[0]
                    try:
                        e = int.from_bytes(uc_.mem_read(TX_BUF_END, 4), 'little')
                        s = int.from_bytes(uc_.mem_read(TX_BUF_START, 4), 'little')
                    except Exception:
                        s = e = -1
                    print(f"[LCD-TX] TX push_done#{n} n={r1} -> tx_buf.end={e} start={s}", flush=True)

            # UART5 trampoline entry (what NVIC dispatches to)
            uc.hook_add(UC_HOOK_CODE, _lcd_tx_isr_entry,
                        begin=0x0800a590, end=0x0800a591)
            # embassy on_interrupt entry (tail-called from trampoline)
            uc.hook_add(UC_HOOK_CODE, _lcd_tx_on_int_entry,
                        begin=0x0801190e, end=0x0801190f)
            # UART5 DR writes (MMIO)
            uc.hook_add(UC_HOOK_MEM_WRITE, _lcd_tx_dr_write,
                        begin=0x40005004, end=0x40005007)
            # AtomicRingBuffer::Writer::push_done — producer commits end advance
            uc.hook_add(UC_HOOK_CODE, _lcd_tx_push_done,
                        begin=0x08013c18, end=0x08013c19)

            # --- TX-path instruction markers inside on_interrupt (0x0801190e) ---
            # Because UART5 MMIO is owned by the fork's C UART model,
            # UC_HOOK_MEM_WRITE over 0x40005000-0x400053FF does NOT fire on
            # CPU stores — we have to probe via UC_HOOK_CODE at the exact
            # instructions that perform the TX-path effects.
            #
            # Addresses (see disassembly of 0x0801190e..0x08011a90):
            #   0x080119e8 ldr r0,[r4,#0]         ; sr_txe_check (TXE test; bmi -> TX body)
            #   0x08011a28 add.w r0,sl,#16        ; TX-body entry (prep pop_slice arg)
            #   0x08011a30 bl  pop_slice          ; pop_slice_call
            #   0x08011a36 cbz r1, 8011a84        ; branch if empty; fallthrough = empty_check_taken_true
            #   0x08011a38 orr r2,r2,#0x80 ...    ; set_txeie (writes CR1|0x80 @ [r4,#12])
            #   0x08011a3c str r2,[r4,#12]        ;  -- commit set_txeie
            #   0x08011a6a strb r0,[r4,#4]        ; write_dr (USART_DR @ 0x40005004)
            #   0x08011a6e bl  pop_done           ; after DR write (for SP/reg dump)
            #   0x08011a84 bic.w r0,r2,#0x80 ...  ; clear_txeie branch target
            #   0x08011a88 str r0,[r4,#12]        ;  -- commit clear_txeie
            def _mk_lcd_hit(label):
                def _h(uc_, addr, sz, ud):
                    try:
                        mr = lambda a: int.from_bytes(uc_.mem_read(a, 4), 'little')
                        cr1 = mr(0x4000500C) & 0xFFFF
                        sr  = mr(0x40005000) & 0xFFFF
                    except Exception:
                        cr1 = sr = -1
                    extra = ""
                    try:
                        if label == 'pop_slice_call':
                            r0 = uc_.reg_read(UC_ARM_REG_R0)
                            extra = f" pop_slice(&writer=0x{r0:08X})"
                        elif label == 'empty_check_taken_true':
                            r0 = uc_.reg_read(UC_ARM_REG_R0)
                            r1 = uc_.reg_read(UC_ARM_REG_R1)
                            extra = f" pop_slice->(ptr=0x{r0:08X}, len={r1})"
                        elif label == 'set_txeie':
                            r2 = uc_.reg_read(UC_ARM_REG_R2)
                            extra = f" new_cr1=0x{r2 & 0xFFFF:04X}"
                        elif label == 'clear_txeie':
                            r0 = uc_.reg_read(UC_ARM_REG_R0)
                            extra = f" new_cr1=0x{r0 & 0xFFFF:04X}"
                        elif label == 'write_dr':
                            r0 = uc_.reg_read(UC_ARM_REG_R0)
                            extra = f" byte=0x{r0 & 0xFF:02X}"
                        elif label == 'post_write_dr':
                            sp = uc_.reg_read(UC_ARM_REG_SP)
                            r0 = uc_.reg_read(UC_ARM_REG_R0)
                            r1 = uc_.reg_read(UC_ARM_REG_R1)
                            extra = f" sp=0x{sp:08X} r0=0x{r0:08X} r1=0x{r1:08X}"
                    except Exception:
                        pass
                    print(f"[LCD-TX] hit {label} ISR#{self._lcd_tx_isr_n[0]} CR1=0x{cr1:04X} SR=0x{sr:04X}{extra}", flush=True)
                return _h

            _lcd_markers = [
                (0x080119e8, 'sr_txe_check'),
                (0x08011a28, 'tx_body_entry'),
                (0x08011a30, 'pop_slice_call'),
                (0x08011a38, 'empty_check_taken_true'),
                (0x08011a3c, 'set_txeie'),
                (0x08011a6a, 'write_dr'),
                (0x08011a6e, 'post_write_dr'),
                (0x08011a88, 'clear_txeie'),
            ]
            for _addr, _lbl in _lcd_markers:
                uc.hook_add(UC_HOOK_CODE, _mk_lcd_hit(_lbl),
                            begin=_addr, end=_addr + 1)

            # Catch-all: any instruction in the on_interrupt range
            self._lcd_tx_range_first = [None]
            self._lcd_tx_range_last = [None]
            self._lcd_tx_range_count = [0]
            def _lcd_range(uc_, addr, sz, ud):
                self._lcd_tx_range_count[0] += 1
                if self._lcd_tx_range_first[0] is None:
                    self._lcd_tx_range_first[0] = addr
                    print(f"[LCD-TX] range FIRST pc=0x{addr:08X}", flush=True)
                self._lcd_tx_range_last[0] = addr
                # Log EVERY PC in on_interrupt TX branch (0x080119dc..0x08011a90)
                if 0x080119dc <= addr <= 0x08011a90:
                    print(f"[LCD-TX] pc=0x{addr:08X} cnt={self._lcd_tx_range_count[0]}", flush=True)

            def _probe_e8(uc_, addr, sz, ud):
                try:
                    r0 = uc_.reg_read(UC_ARM_REG_R0)
                    r4 = uc_.reg_read(UC_ARM_REG_R4)
                    r6 = uc_.reg_read(UC_ARM_REG_R6)
                    cpsr = uc_.reg_read(UC_ARM_REG_CPSR)
                    n = (cpsr >> 31) & 1
                    z = (cpsr >> 30) & 1
                    sr_now = int.from_bytes(uc_.mem_read(0x40005000, 4), 'little') & 0xFFFF
                except Exception:
                    r0=r4=r6=sr_now=cpsr=n=z=-1
                print(f"[LCD-TX] PROBE pc=0x{addr:08X} r0=0x{r0:08X} r4=0x{r4:08X} r6=0x{r6:08X} N={n} Z={z} cpsr=0x{cpsr:08X} SR-now=0x{sr_now:04X}", flush=True)
            uc.hook_add(UC_HOOK_CODE, _probe_e8, begin=0x080119e8, end=0x080119e9)
            uc.hook_add(UC_HOOK_CODE, _probe_e8, begin=0x080119ea, end=0x080119eb)
            uc.hook_add(UC_HOOK_CODE, _probe_e8, begin=0x080119ec, end=0x080119ed)
            uc.hook_add(UC_HOOK_CODE, _probe_e8, begin=0x08011a28, end=0x08011a29)
            uc.hook_add(UC_HOOK_CODE, _probe_e8, begin=0x08011a30, end=0x08011a31)
            uc.hook_add(UC_HOOK_CODE, _lcd_range,
                        begin=0x08011990, end=0x08011a90)

            log.info("[LCD-TX] instrumentation installed (ISR=0x0800a590, on_int=0x0801190e, DR=0x40005004, push_done=0x08013c18, +8 TX-path markers)")

        # --- Interrupt handling via patched Unicorn ---
        # The Unicorn fork's C NVIC, SysTick and hardware timer pend and
        # dispatch Cortex-M exceptions entirely inside emu_start() — zero
        # Python overhead per interrupt.  Peripherals pend via
        # uc.ctl_nvic_set_pending(exc_num); the fork takes the exception
        # at the next TB boundary and returns via do_v7m_exception_exit.
        if not hasattr(uc, 'ctl_nvic_set_pending'):
            log.error("Unicorn fork with C NVIC support required.")
            log.error("Build it with emulator/engine/build.sh, then (in emulator/)")
            log.error("  LIBUNICORN_PATH=$PWD/engine/build/lib uv sync")
            log.error("and run with LIBUNICORN_PATH set the same way (see emulator/README.md).")
            raise SystemExit(1)
        log.info("Using Unicorn fork with native Cortex-M3 NVIC dispatch")

        # [UART5-WR-PROBE] Python-side hook on UART5 MMIO region.  If the
        # guest emits writes to DR/CR1 but these don't show up in the C
        # MMIO callback (TRACE_UART_WR), we have a JIT fast-path bypass.
        if os.environ.get('TRACE_UART5_PY'):
            self._uart5_py_writes = [0]
            self._uart5_py_log = []
            def _uart5_py_wr(uc_, access, address, size, value, ud):
                pc = uc_.reg_read(UC_ARM_REG_PC)
                self._uart5_py_writes[0] += 1
                off = address - 0x40005000
                msg = f"[UART5-PY-WR] PC=0x{pc:08X} off=0x{off:02X} size={size} val=0x{value:08X}"
                print(msg, flush=True)
                self._uart5_py_log.append((pc, off, size, value))
                return True
            uc.hook_add(UC_HOOK_MEM_WRITE, _uart5_py_wr,
                        begin=0x40005000, end=0x40005400)
            log.info("[UART5-PY] mem-write hook installed on 0x40005000..0x40005400")

        self._attach_devices()

        # --can-hub: CAN2 on the lock-step bus of bridge/can_hub.py.
        # Guest time 0 is now; the hub says where that is on the bus.
        if getattr(self, 'can_hub_addr', None):
            if not self._engine_clock:
                raise SystemExit("--can-hub needs the engine's guest clock (ctl_guest_cycles)")
            from can_hub_client import HubClient
            bus = getattr(self, 'uart_bus', None)
            chain = None
            if getattr(self, 'chain', False):
                # --chain: PD3-PD6 on the pack chain's wires (gpio_chain.py).
                from gpio_chain import ChainPins
                chain = ChainPins(self.gpio['D'], self.exti, self.afio, self.uc.ctl_nvic_set_pending)
                self.gpio['D'].chain = chain
            self.can_hub = HubClient(self, self.can_hub_addr, self.can_node, self.can2,
                                     clock=getattr(self, 'can_clock', None), uart_bus=bus,
                                     uart_baud=(lambda b=UART_BUS_BASES.get(bus): uart_baud(self, b))
                                     if bus else None, chain=chain)

        start_time = time.time()
        self._start_time = time.time()
        batch = 0
        consecutive_errors = 0
        BATCH_SIZE = 10000  # Balance: large enough to avoid splitting LDREX/STREX
                             # CAS loops across emu_start boundaries (interrupt
                             # dispatch clears exclusive monitor), small enough
                             # for responsive Modbus DMA inject timing
        last_status_cycles = 0
        STATUS_INTERVAL_CYCLES = self.cpu_freq  # Every second of guest time

        try:
            _wfe_consecutive = 0
            while not getattr(self, '_quit', False):
                wfe_skipped = False
                try:
                    # Refresh ADC1 sample table from the battery model so
                    # C-DMA reads on ADC1.DR return live values.
                    self._push_adc_samples()

                    # On the CAN hub a batch ends at the quantum boundary,
                    # where the node waits for the other nodes (lock-step).
                    count = BATCH_SIZE
                    if self.can_hub:
                        count = self.can_hub.before_batch(BATCH_SIZE)
                        if count is None:   # the hub ended the run
                            break
                    pc = uc.reg_read(UC_ARM_REG_PC)
                    uc.emu_start(pc | 1, 0xFFFFFFFF, timeout=0, count=count)
                    if self.flash_if._restore:
                        self.flash_if.restore_rejected(uc)
                    if uc.ctl_nvic_sysresetreq():
                        self._system_reset()
                    _wfe_consecutive = 0
                    batch += 1
                    consecutive_errors = 0
                    # Embassy timer monitor — check period + calc_now
                    if batch in (1, 2, 5, 10, 50):
                        _period = struct.unpack('<I', bytes(uc.mem_read(0x20000048, 4)))[0]
                        _cnt = struct.unpack('<H', bytes(uc.mem_read(0x40000824, 2)))[0]
                        _sr = struct.unpack('<I', bytes(uc.mem_read(0x40000810, 4)))[0]
                        _m = bytes(uc.mem_read(0x2000BFF0, 1))[0]
                        _now = (_period << 15) + (_cnt ^ ((_period & 1) << 15))
                        _xpsr = uc.reg_read(UC_ARM_REG_XPSR) & 0x1FF
                        log.info(f"B{batch}: period={_period} cnt={_cnt} now={_now} SR=0x{_sr:X} marker=0x{_m:02X} exc={_xpsr}")
                except UcError as e:
                    pc = uc.reg_read(UC_ARM_REG_PC)
                    lr = uc.reg_read(UC_ARM_REG_LR)

                    if e.errno == UC_ERR_FETCH_UNMAPPED:
                        consecutive_errors += 1
                    elif e.errno == UC_ERR_INSN_INVALID:
                        # WFE (0xBF20) / WFI (0xBF30): the fork's HELPER(wfe)
                        # fast-forwards to the next hardware-timer event, but
                        # if the decoder still rejects the opcode we just
                        # step over it and let the C NVIC take any pending
                        # exceptions at the next TB boundary.
                        for check_pc in (pc, pc - 2):
                            try:
                                insn = struct.unpack('<H', bytes(uc.mem_read(check_pc, 2)))[0]
                            except Exception:
                                continue
                            if insn in (0xBF20, 0xBF30):
                                uc.reg_write(UC_ARM_REG_PC, check_pc + 2)
                                consecutive_errors = 0
                                wfe_skipped = True
                                _wfe_consecutive += 1
                                # WFE/WFI means the firmware has entered
                                # its idle loop — treat as main loop entry
                                if not self.main_loop_entered:
                                    self.main_loop_entered = True
                                    log.info(f"=== Main loop entered "
                                             f"(WFE at 0x{check_pc:08X}, "
                                             f"{self.insn_count:,} insns) ===")
                                # Yield to signal handlers periodically so
                                # Ctrl+C works in the WFE tight loop
                                if _wfe_consecutive >= 1000:
                                    _wfe_consecutive = 0
                                    time.sleep(0.001)
                                break
                        if not wfe_skipped:
                            # UDF and other undefined opcodes: on the chip a
                            # UsageFault, escalated to HardFault (UsageFault
                            # is disabled after reset). Pend HardFault (3)
                            # once per PC; the fork takes it at the next TB
                            # with the faulting PC stacked. Firmware crash
                            # handlers (src/platform/crash.rs) are tested
                            # this way.
                            if getattr(self, "_fault_pc", None) != pc:
                                self._fault_pc = pc
                                log.warning(f"undefined instruction at PC=0x{pc:08X}: HardFault")
                                uc.ctl_nvic_set_pending(3)
                                continue
                            if self.verbose:
                                log.warning(f"Invalid insn at PC=0x{pc:08X}")
                            consecutive_errors += 1
                    elif e.errno in (UC_ERR_EXCEPTION, UC_ERR_MAP,
                                     UC_ERR_READ_UNMAPPED, UC_ERR_WRITE_UNMAPPED):
                        if self.verbose:
                            log.warning(f"CPU error ({e}) at PC=0x{pc:08X} LR=0x{lr:08X}")
                        consecutive_errors += 1
                    else:
                        log.error(f"Emulation error at PC=0x{pc:08X}: {e}")
                        self._dump_regs()
                        break

                    if consecutive_errors > 200:
                        log.error(f"Too many consecutive errors at PC=0x{pc:08X}")
                        self._dump_regs()
                        break
                    # WFE/WFI: fall through to tick processing so virtual
                    # time advances and display/ISR logic runs.
                    if not wfe_skipped:
                        continue

                # --- GDB breakpoint / step check ---
                if self.gdb and self.gdb.connected:
                    pc = uc.reg_read(UC_ARM_REG_PC)
                    if self.gdb.check_breakpoint(pc):
                        self.gdb.notify_stopped()
                        self.gdb.wait_for_resume()

                # --- Guest clock (see vcycles) ---
                if self._engine_clock:
                    self.vcycles = self._engine_clock()
                else:
                    self.vcycles += BATCH_SIZE * self.CPI
                self.tick_count += 1
                self.insn_count += count
                if self.board_violation and self.board_limits == "error":
                    log.error(f"--board-limits: stopping: {self.board_violation}")
                    break
                if self.stop_ms is not None and self.since_power_on_ms() >= self.stop_ms:
                    log.warning(f"--stop-ms: {self.since_power_on_ms():.0f} ms of guest time "
                                f"since power-on, stopping")
                    break
                ww = self.wwdg.poll()
                if ww == "ewi":
                    self._run_isr_irq(WWDG_IRQn)
                elif ww == "reset":
                    log.warning(f"WWDG: counter {self.wwdg.counter():#04x} (guest {self.guest_ms()} ms): "
                                f"window watchdog reset")
                    self._system_reset(cause=RCC.WWDGRSTF)
                if self.iwdg.expired():
                    log.warning(f"IWDG: not reloaded for {self.iwdg.timeout_s() * 1000:.0f} ms "
                                f"(guest {self.guest_ms()} ms): watchdog reset")
                    self._system_reset(cause=RCC.IWDGRSTF)

                # Main-loop detection, the same for every image: once
                # MAIN_LOOP_INSNS instructions have run (bootloader
                # included), the C image's RAM addresses are looked up.
                if not self.main_loop_entered and self.insn_count >= MAIN_LOOP_INSNS:
                    self.main_loop_entered = True
                    log.info(f"=== Main loop entered "
                             f"(guest {self.guest_ms()} ms, {self.insn_count:,} insns) ===")

                # --- Spin-wait breaker ---
                # SysTick delay_ms flag poll (DELAY_POLL): PC stuck, flag=0 -> set
                # it to 1. It stands in for SysTick, which the engine does model
                # but counts in translated blocks, so a delay spent in that
                # 3-instruction loop runs far slower than guest time: without the
                # breaker the bootloader's delay (batch 4) does not end within
                # 12000 batches, for any image. With an engine that reports
                # its guest clock (ctl_guest_cycles) SysTick runs on that
                # instruction clock, the delays end on time, and the breaker is
                # off: the firmware waits as on the board.
                # It acts only on the code it was written for: the Seplos
                # bootloader (the same for every image; its SysTick delay_ms
                # polls a flag at 0x08000574) and C images (the same delay_ms
                # idiom, V1.43l 0x0800AF1C). Elsewhere -- the Rust port -- it
                # wrote 1 to R1+4 wherever R1 pointed whenever the PC sat in
                # one spot at three batch ends (82b7d4f: inside
                # one_ms_task's future), or jumped the PC to a BX LR.
                cur_pc = uc.reg_read(UC_ARM_REG_PC)
                if abs(cur_pc - self._prev_pc) < 8:
                    self._stuck_count += 1
                    if self._stuck_count >= 3 and (self._engine_clock or not (
                            self.c_image or FLASH_BASE <= cur_pc < FLASH_BASE + 0x8000)):
                        self._stuck_count = 0
                    elif self._stuck_count >= 3:
                        # (A second action, "PC stuck during an I2C transaction:
                        # jump to the next BX LR", is gone with the delay
                        # patching: it never fired on the patched code, and on
                        # C's own I2C delay loops it skipped their ADD SP,#4.)
                        if self._at_delay_poll(cur_pc):
                            # SRAM flag poll: set the polled byte to 1. Only
                            # in the delay_ms loop itself (DELAY_POLL): three
                            # batch ends near one PC also happen by chance in
                            # ordinary code, and C V1.43l then got rt+0x04
                            # (remaining capacity) set to 1, 12 times in 20000
                            # batches (PC 0x0801173E, R1 = rt).
                            r1 = uc.reg_read(UC_ARM_REG_R1)
                            flag_addr = r1 + 4
                            if SRAM_BASE <= flag_addr < SRAM_BASE + SRAM_SIZE:
                                uc.mem_write(flag_addr, b'\x01')
                        self._stuck_count = 0
                else:
                    self._stuck_count = 0
                self._prev_pc = cur_pc

                # Tick UART models for TX frame detection
                for _, periph in self.periph_map:
                    if hasattr(periph, 'tick'):
                        periph.tick()

                # The BLE module answers from power-up: the firmware starts
                # its AT sequence before the main loop is reached.
                if self.ble_module:
                    self.ble_module.poll()

                # DMA IRQs: the C-side DMA models pend IRQs directly via
                # the NVIC — no Python dispatch needed for DMA1/DMA2.


                # At the main-loop detection: only what reads the firmware (the
                # C-image RAM address detection). Everything else below runs
                # from reset, as the board's peripherals and attached devices
                # do: TIM2 interrupts once the firmware enables it, the LCD
                # polls from power-on (its bytes are lost while USART2 is
                # not set up), the PC port link and the display update.
                if self.main_loop_entered and not self.booted:
                    self.booted = True
                    log.info("=== Boot complete, entering main loop ===")
                    self._init_isr_state()

                # --- AFE MOSFET current sense (GPIOD PD5/PD6) ---
                # Leave both high (idle). The afe_chipdetect_state_machine sets
                # rt+0x70=0 (standalone mode) which keeps the telemetry
                # buffer filled by process_modbus_and_standalone_reporting.
                # The Pylon CAN2 protocol runs from TIM2 and reads
                # the telemetry buffer — it works in standalone mode.
                # Setting PD5 low would trigger multi-pack mode (rt+0x70=1)
                # which disables the buffer fill, breaking CAN data.

                # Update display (every 200 ticks for responsive UI)
                if self.tick_count % 200 == 0:
                    self._update_display()

                # TIM2/TIM3 (C's 1 ms tick), like TIM4 and SysTick, run in the
                # engine on the guest clock and pend their own interrupts.

                # TIM4 (Embassy time driver) is pended entirely by the
                # Unicorn C timer peripheral via the NVIC — Python no
                # longer dispatches TIM4 ISRs directly.  See uc_priv.h
                # uc_timer_advance() and qemu/hw/intc/armv7m_nvic.c.

                # The PC port link (emu_bridge) and the LCD on the display bus
                if self.modbus_link:
                    self.modbus_link.poll()
                if self.display_bus:
                    self.display_bus.poll()

                # Install ISR entry counters once, if we have the addresses
                # (TRACE_LCD_MEM=1; fixed addresses from the same Rust build
                # as TRACE_LCD_TX: never on a C image)
                if os.environ.get('TRACE_LCD_MEM') and not self.c_image and self.booted \
                        and not hasattr(self, '_isr_hooks_installed'):
                    self._isr_hooks_installed = True
                    self._uart5_isr_hits = [0]
                    self._usart2_isr_hits = [0]
                    # Hook pop_slice entry to log r0 (the Reader ptr).  The
                    # Reader's first word is the RingBuffer ptr; for TX that
                    # should be state+0x10=0x20000058, for RX state+0=0x20000048.
                    def _pop_slice_entry(uc_, addr, sz, ud):
                        r0 = uc_.reg_read(UC_ARM_REG_R0)
                        ring_ptr = int.from_bytes(uc_.mem_read(r0, 4), 'little')
                        log.info(f"[pop_slice call] r0=0x{r0:08X} *r0=0x{ring_ptr:08X}")
                    self.uc.hook_add(UC_HOOK_CODE, _pop_slice_entry,
                                     begin=0x08013b96, end=0x08013b97)
                    # Also hook TX branch of on_interrupt (0x8011a28)
                    def _tx_branch_entry(uc_, addr, sz, ud):
                        sl = uc_.reg_read(UC_ARM_REG_R10)
                        log.info(f"[TX branch] sl(state)=0x{sl:08X} — should call pop_slice on tx_buf (state+0x10)")
                    self.uc.hook_add(UC_HOOK_CODE, _tx_branch_entry,
                                     begin=0x08011a28, end=0x08011a29)
                    # Hook right after the initial SR read at 0x8011918
                    # (the insn is `ldr r6, [r0, #0]`, 2 bytes → next PC = 0x801191a)
                    def _post_sr_read(uc_, addr, sz, ud):
                        r6 = uc_.reg_read(UC_ARM_REG_R6)
                        r0 = uc_.reg_read(UC_ARM_REG_R0)
                        log.info(f"[on_int entry] regs_base=0x{r0:08X} SR=0x{r6:08X}")
                    self.uc.hook_add(UC_HOOK_CODE, _post_sr_read,
                                     begin=0x0801191a, end=0x0801191b)
                    # Hook just before the TXE branch at 0x80119ec
                    def _pre_txe_check(uc_, addr, sz, ud):
                        r6 = uc_.reg_read(UC_ARM_REG_R6)
                        r0 = uc_.reg_read(UC_ARM_REG_R0)
                        log.info(f"[pre TXE bmi] r6(sr_cached)=0x{r6:08X} r0(sr_fresh_shifted)=0x{r0:08X}")
                    self.uc.hook_add(UC_HOOK_CODE, _pre_txe_check,
                                     begin=0x080119ec, end=0x080119ed)
                    self._ispr_writes = []
                    self_ref2 = self
                    def _on_ispr_write(uc_, access, address, size, value, ud):
                        log.info(f"ISPR write: 0x{address:08X} size={size} val=0x{value:08X}")
                        self_ref2._ispr_writes.append((address, size, value))
                    # Hook writes to NVIC ISPR region (0xE000E200-0xE000E23F)
                    self.uc.hook_add(UC_HOOK_MEM_WRITE, _on_ispr_write,
                                     begin=0xE000E200, end=0xE000E240)
                    # Also hook the two inlined Interrupt::pend sites in
                    # BufferedUartTx::write's poll_fn — the MEM_WRITE hook
                    # above may not fire for C-owned NVIC MMIO.  Insn is
                    # `str r0, [r1, r2]` at 0x800b916 / 0x800ba3a.
                    def _pend_site(uc_, addr, sz, ud):
                        r0 = uc_.reg_read(UC_ARM_REG_R0)  # value written (1<<bit)
                        r1 = uc_.reg_read(UC_ARM_REG_R1)  # ISPR reg offset (0,4,...)
                        r2 = uc_.reg_read(UC_ARM_REG_R2)  # 0xE000E200 base
                        ispr_addr = (r1 + r2) & 0xFFFFFFFF
                        bit = (r0.bit_length() - 1) if r0 else -1
                        irq = ((ispr_addr - 0xE000E200) // 4) * 32 + bit
                        log.info(f"[pend@0x{addr:08X}] *0x{ispr_addr:08X} = 0x{r0:08X} → IRQ {irq}")
                    self.uc.hook_add(UC_HOOK_CODE, _pend_site,
                                     begin=0x0800b916, end=0x0800b917)
                    self.uc.hook_add(UC_HOOK_CODE, _pend_site,
                                     begin=0x0800ba3a, end=0x0800ba3b)
                    self_ref = self
                    def _mk_counter(slot):
                        def _cb(uc_, a, sz, ud):
                            slot[0] += 1
                        return _cb
                    try:
                        from elftools.elf.elffile import ELFFile
                        with open(self._elf_path, 'rb') as fh:
                            e = ELFFile(fh)
                            st = e.get_section_by_name('.symtab')
                            for s in st.iter_symbols():
                                if s.name == 'UART5':
                                    addr = s['st_value'] & ~1
                                    # Hook only the first insn — counts unique ISR entries.
                                    self.uc.hook_add(UC_HOOK_CODE,
                                        _mk_counter(self._uart5_isr_hits),
                                        begin=addr, end=addr + 1)
                                    log.info(f"UART5 ISR hook @ 0x{addr:08X}")
                                if s.name == 'USART2':
                                    addr = s['st_value'] & ~1
                                    self.uc.hook_add(UC_HOOK_CODE,
                                        _mk_counter(self._usart2_isr_hits),
                                        begin=addr, end=addr + 1)
                                    log.info(f"USART2 ISR hook @ 0x{addr:08X}")
                    except Exception as ex:
                        log.warning(f"ISR hook setup failed: {ex}")

                # Poll LCD task markers (via ELF symbol) + NVIC state
                if os.environ.get('TRACE_LCD_MEM') and self.tick_count % 50 == 0:
                    try:
                        mr = lambda a: int.from_bytes(self.uc.mem_read(a, 4), 'little')
                        base = getattr(self, '_lcd_markers_addr', None)
                        if base:
                            magic    = mr(base + 0)
                            hb       = mr(base + 4)
                            rx_cnt   = mr(base + 8)
                            last_byte = mr(base + 12)
                            frames   = mr(base + 16)
                            tx_cnt   = mr(base + 20)
                            tx_len   = mr(base + 24)
                        else:
                            magic = hb = rx_cnt = last_byte = frames = tx_cnt = tx_len = 0
                        iser1 = mr(0xE000E104)
                        ispr1 = mr(0xE000E204)
                        iabr1 = mr(0xE000E304)
                        # UART5 is C-modelled; read SR/CR1 via MMIO.
                        uart5_sr  = mr(0x40005000)
                        uart5_cr1 = mr(0x4000500C)
                        uart5_rx_bytes = 0  # C model owns the FIFO; size not exposed
                        uart5_tx_bytes = 0  # idem
                        u5 = self._uart5_isr_hits[0] if hasattr(self, '_uart5_isr_hits') else '-'
                        u2 = self._usart2_isr_hits[0] if hasattr(self, '_usart2_isr_hits') else '-'
                        # Embassy BUFFERED_STATE @ 0x20000048, tx_buf RingBuffer @ +0x10
                        # (state+0x10): buf, len, start, end (each 4B, offsets 0/4/8/12)
                        tx_ring_buf   = mr(0x20000058)
                        tx_ring_len   = mr(0x2000005C)
                        tx_ring_start = mr(0x20000060)
                        tx_ring_end   = mr(0x20000064)
                        log.info(f"[lcd mem tick={self.tick_count}] hb={hb} rx={rx_cnt} frames={frames} tx=0x{tx_cnt:05X} tx_len={tx_len} | CR1=0x{uart5_cr1:04X} SR=0x{uart5_sr:02X} py_tx={uart5_tx_bytes} | UART5 en={bool(iser1&(1<<21))} u5_isr={u5} | tx_ring buf=0x{tx_ring_buf:08X} len={tx_ring_len} start={tx_ring_start} end={tx_ring_end}")
                    except Exception as e:
                        log.info(f"[lcd mem] read failed: {e}")

                # Poll Seplos V2 LCD master over UART5 (Python-backed
                # USART model; IRQ 53 pended per byte for C firmware
                # lcd_uart5_irq_handler).
                if self.lcd_link:
                    self.lcd_link.poll()

                # Tick scenario runner (updates battery model), on guest time
                if self.tick_count % 10 == 0:
                    label = self.scenario_runner.tick(self.guest_ms())
                    if label:
                        self.display.scenario_label = label

                # Save recording incrementally every 2000 ticks
                if self.recorder._started and self.tick_count % 2000 == 0:
                    self.recorder.stop()
                    self.recorder._started = True
                if self.vcycles - last_status_cycles >= STATUS_INTERVAL_CYCLES:
                    last_status_cycles = self.vcycles
                    if hasattr(self, 'eeprom'):
                        self.eeprom.save()

        except (KeyboardInterrupt, SystemExit):
            pass

        # Stop emulation before any cleanup to prevent JIT use-after-free
        # on Apple Silicon (uc_close frees JIT memory while thread may still execute)
        try:
            self.uc.emu_stop()
        except Exception:
            pass

        if isinstance(self.display, CLIDisplay):
            self.display._last_render = 0.0  # the last status and RTT lines, unthrottled
        self._update_display()
        self._print_bkp("at the end")
        self.recorder.stop()
        if hasattr(self, 'eeprom'):
            self.eeprom.save()
        chip = getattr(self, 'eeprom_chip', None)
        if chip is not None:
            log.info(f"EEPROM: {chip.stats}")
            for (kind, site), (n, detail, stack) in chip.reports.items():
                log.warning(f"EEPROM: {n}x {kind} at {site}: {detail} (stack: {stack})")

    def _final_console(self):
        """The firmware's last log lines before the process ends abruptly (a
        flash cut): the RTT buffer read and the defmt decoder drained to its
        end, then the display rendered unthrottled."""
        try:
            if isinstance(self.display, CLIDisplay):
                self.display._last_render = 0.0
            self._update_display()
            dec = getattr(self, "_defmt_decoder", None)
            d = self.display
            if dec is not None and dec._proc and hasattr(d, "console_lines"):
                dec._proc.stdin.close()
                os.set_blocking(dec._proc.stdout.fileno(), True)
                rest = dec._buf + dec._proc.stdout.read()
                dec._buf = b""
                d.console_lines.extend(l.decode("utf-8", errors="replace").rstrip()
                                       for l in rest.split(b"\n") if l.strip())
                dec._proc = None
                if isinstance(d, CLIDisplay):
                    d._last_render = 0.0
                d.render()
        except Exception as e:
            log.debug(f"final console: {e}")

    def _system_reset(self, cause=RCC.SFTRSTF):
        """A system reset -- AIRCR.SYSRESETREQ (the fork stops emulation and
        flags it) or the IWDG running out: reset like the chip -- every
        peripheral and the CPU back to reset, flash, RAM (it keeps its
        contents through a reset), the EEPROM and the RTC chip kept -- by
        re-executing this process with the same command line. RCC_CSR keeps
        its reset flags and gains `cause` and PINRSTF."""
        os.environ["SEPLOS_RESET_CSR"] = hex(
            (self.rcc.regs.get(RCC.CSR, 0) & RCC.RESET_FLAGS) | cause | RCC.PINRSTF)
        os.environ["SEPLOS_T0_NS"] = str(self.t0_ns + self.guest_ns())   # time since power-on
        if self.flash_opts:  # the flash operations count on from power-on
            os.environ["SEPLOS_FLASH_OPS"] = str(self.flash_if.ops)
        import tempfile
        d = tempfile.mkdtemp(prefix="seplos_reset_")
        open(os.path.join(d, "flash.bin"), "wb").write(bytes(self.uc.mem_read(FLASH_BASE, FLASH_SIZE)))
        open(os.path.join(d, "ram.bin"), "wb").write(bytes(self.uc.mem_read(SRAM_BASE, SRAM_SIZE)))
        open(os.path.join(d, "bkp.bin"), "wb").write(self.backup_domain())
        if hasattr(self, "eeprom"):
            self.eeprom.save()
        rtc = getattr(self, "rtc_chip", None)
        if rtc is not None:  # the chip keeps its time and SRAM over an MCU reset
            rtc._tick()
            open(os.path.join(d, "rtc.bin"), "wb").write(bytes(self.rtc_store.regs))
        try:
            self.uc.emu_stop()
        except Exception:
            pass
        what = {RCC.IWDGRSTF: "IWDG timeout", RCC.WWDGRSTF: "WWDG reset",
                RCC.PINRSTF: "reset pin"}.get(cause, "SYSRESETREQ")
        if self.can_hub:  # the node restarts at this bus time (can_hub_client)
            self.can_hub.reset(what)
        log.warning(f"{what} at {self.tick_count} ticks: system reset (flash, RAM, EEPROM kept in {d})")
        for f in (sys.stdout, sys.stderr):
            f.flush()
        os.environ["SEPLOS_RESTORE"] = d
        os.execv(sys.executable, sys.orig_argv)

    def _dump_regs(self):
        """Dump CPU registers."""
        uc = self.uc
        regs = {
            'R0': UC_ARM_REG_R0, 'R1': UC_ARM_REG_R1,
            'R2': UC_ARM_REG_R2, 'R3': UC_ARM_REG_R3,
            'R4': UC_ARM_REG_R4, 'R5': UC_ARM_REG_R5,
            'R6': UC_ARM_REG_R6, 'R7': UC_ARM_REG_R7,
            'R8': UC_ARM_REG_R8, 'R9': UC_ARM_REG_R9,
            'R10': UC_ARM_REG_R10, 'R11': UC_ARM_REG_R11,
            'R12': UC_ARM_REG_R12,
            'SP': UC_ARM_REG_SP, 'LR': UC_ARM_REG_LR,
            'PC': UC_ARM_REG_PC, 'xPSR': UC_ARM_REG_XPSR,
        }
        print("\nCPU Registers:")
        for name, reg in regs.items():
            val = uc.reg_read(reg)
            print(f"  {name:4s} = 0x{val:08X}", end='')
            if name in ('R3', 'R7', 'R11'):
                print()
        print()


# =============================================================================
# Entry Point
# =============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Seplos BMS 48200 Firmware Emulator (STM32F103VC)")
    parser.add_argument("firmware", help="Firmware file (ELF, Intel HEX, or .ehex)")
    parser.add_argument("--config", "-c", default="bms_config.json",
                        help="BMS config JSON file (default: bms_config.json)")
    parser.add_argument("--eeprom", default="eeprom.bin",
                        help="EEPROM backing file (default: eeprom.bin)")
    parser.add_argument("--rtc-time", default=None, metavar="'YYYY-MM-DD HH:MM:SS'",
                        help="RTC chip time at start (it runs on the guest clock; default: "
                             "unset, so the firmware writes its default time)")
    parser.add_argument("--protocol", "-p", default=None,
                        choices=list(CAN_PROTOCOL_MAP),
                        help="CAN inverter protocol (overrides config; victron = sma, entry 5)")
    parser.add_argument("--tui", action="store_true",
                        help="Rich terminal UI (requires textual)")
    parser.add_argument("--scenario", "-s", default=None,
                        help="Run a test scenario (e.g., charge, discharge, cell_ov)")
    parser.add_argument("--scenario-file", default=None,
                        help="Load scenarios from JSON file")
    parser.add_argument("--list-scenarios", action="store_true",
                        help="List available scenarios and exit")
    parser.add_argument("--record", action="store_true",
                        help="Record BMS behavior to recordings/ (CSV + JSON)")
    parser.add_argument("--gdb", type=int, default=None, metavar="PORT",
                        help="Enable GDB stub on TCP port (e.g., --gdb 1234)")
    parser.add_argument("--trace", action="store_true",
                        help="Log all peripheral register accesses")
    parser.add_argument("--verbose", "-v", action="store_true",
                        help="Verbose output")
    parser.add_argument("--capacity-scale", type=float, default=1.0,
                        help="Scale EEPROM capacity (lower = faster SOC changes, e.g., 0.01)")
    parser.add_argument("--cell-voltage", type=int, default=None,
                        help="Override all cell voltages (mV)")
    parser.add_argument("--current", type=int, default=None,
                        help="Override pack current (10mA units, neg=discharge)")
    parser.add_argument("--soc", type=int, default=None,
                        help="Override initial SOC (permille 0-1000)")
    parser.add_argument("--seplos-bootloader", default=None, metavar="BIN",
                        help="An image for 0x08000000 that starts the application: the real Seplos "
                             "bootloader (firmware/seplos_bootloader.bin, from your own board) or the "
                             "boot stand-in (emulator/bootstub/build.sh). Without it the application "
                             "starts directly from its vector table")
    parser.add_argument("--no-ble", action="store_true",
                        help="No BLE module on USART3: the firmware's AT commands go unanswered")
    parser.add_argument("--ble-quirks", action="store_true",
                        help="BLE module with one missed reply, one PARA ERR and one refused set "
                             "(the firmware's retry paths; the refused set needs --ble-fresh, since "
                             "a configured module gets no set commands)")
    parser.add_argument("--ble-state", default=None, metavar="FILE",
                        help="The BLE module's settings (its flash), JSON; default <eeprom>.ble.json. "
                             "Without the file the module starts as configured by the firmware before")
    parser.add_argument("--ble-fresh", action="store_true",
                        help="BLE module fresh from the factory (the firmware then sets all five settings)")
    parser.add_argument("--no-marker", action="store_true",
                        help="With --seplos-bootloader: no \"BOOT\" marker at 0x0803D000, "
                             "so the bootloader stays in download mode")
    parser.add_argument("--eeprom-write-cycle", type=float, default=None, metavar="MS",
                        help="EEPROM write-cycle time in guest ms: after a write's STOP the "
                             f"chip NACKs its address this long (default {EEPROM_WRITE_CYCLE_MS:g} "
                             "with an engine guest clock, else 0; 0 = off)")
    parser.add_argument("--eeprom-dead-ms", type=float, default=0.0, metavar="MS",
                        help="Fault test: the EEPROM NACKs its address from power-on until this guest time")
    parser.add_argument("--uart5-lcd", action="store_true",
                        help="Attach a Seplos V2 ASCII LCD master to UART5 (the inverter RS485 "
                             "port; the board has none there by default)")
    parser.add_argument("--fw-profile", default=None, choices=FW_PROFILES,
                        help="Which firmware's specific hooks to install (default: auto, by "
                             "the image's SHA-256, see FW_IMAGES; none = no hooks; also "
                             "SEPLOS_FW_PROFILE)")
    parser.add_argument("--uid", default=None, metavar="HEX",
                        help="The MCU's 96-bit unique ID at 0x1FFFF7E8 (24 hex digits, first "
                             "byte first; fewer are padded with zeros). Default: device.uid "
                             "of the config")
    parser.add_argument("--can-hub", default=None, metavar="HOST:PORT",
                        help="Put CAN2 on the lock-step CAN bus of bridge/can_hub.py: "
                             "frames complete only when another node acknowledges them, "
                             "frames of the other nodes are received (can_hub_client.py)")
    parser.add_argument("--can-node", default=None, metavar="NAME",
                        help="This node's name on the CAN hub (default: the --uid, else the "
                             "--eeprom file name)")
    parser.add_argument("--can-skew-ppm", type=float, default=None, metavar="PPM",
                        help="CAN hub: this board's crystal error (default 0; with --can-seed "
                             "drawn from +-50 ppm)")
    parser.add_argument("--can-phase-ms", type=float, default=None, metavar="MS",
                        help="CAN hub: the board powers on this long after its start on the bus "
                             "(default 0; with --can-seed drawn from [0, --can-phase-max-ms))")
    parser.add_argument("--can-seed", type=int, default=None, metavar="N",
                        help="CAN hub: draw the skew and phase not given from this seed")
    parser.add_argument("--can-phase-max-ms", type=float, default=1000.0, metavar="MS",
                        help="CAN hub: range of the phase drawn by --can-seed (default 1000)")
    parser.add_argument("--uart-bus", default=None, choices=["USART2", "UART4"],
                        help="CAN hub: this UART is on the hub's RS485 bus (the bank's RS485 "
                             "link): its bytes go on the bus with their guest times, the bus's "
                             "bytes and idle lines come back (can_hub_client.py UartBus)")
    parser.add_argument("--flash-file", default=None, metavar="F",
                        help="the whole 256 KB flash in F: loaded at power-on when it exists (else "
                             "written from the image), kept up to date at every erase and program "
                             "(memory-mapped: a kill keeps it)")
    parser.add_argument("--flash-timing", choices=["typ", "max"], default=None,
                        help="page erase 20/40 ms, half-word program 52.5/70 us: FLASH_SR.BSY on "
                             "the guest clock (default: instant, as before)")
    parser.add_argument("--flash-zero-overwrite", choices=["on", "off"], default="on",
                        help="off: programming 0x0000 over a non-erased half-word is refused too "
                             "(RM0008 allows it)")
    parser.add_argument("--flash-log", default=None, metavar="F",
                        help="append one line per flash operation (n, guest ns, erase/program, "
                             "address, value) to F")
    parser.add_argument("--flash-cut", default=None, metavar="N[:power|reset][:start|mid|end|rand]",
                        help="at flash operation N since power-on: end the power (the process "
                             "exits, exit code 3) or reset; with --flash-file once only (F.cut)")
    parser.add_argument("--trace-boot", action="store_true",
                        help="print the first entry into each flash region per start (Seplos "
                             "bootloader, stage 0, slot A/B, app) with the time since power-on")
    parser.add_argument("--cpuid", default="clone", metavar="clone|f105|HEX",
                        help="SCB CPUID: clone = 0x410FC241 (Cortex-M4 r0p1, the real board, default), "
                             "f105 = 0x412FC231 (a genuine STM32F105's Cortex-M3 r2p1), or a value")
    parser.add_argument("--clone-timer-ug", action="store_true",
                        help="the timers' UG sets UIF even with CR1.URS set, as the real board's "
                             "clone MCU does (a genuine STM32 sets none)")
    parser.add_argument("--reset-csr", default=None, metavar="HEX",
                        help="start as after a reset with these RCC_CSR flags instead of a power-on "
                             "(e.g. 0x14000000: SFTRSTF|PINRSTF, a software reset; RAM starts "
                             "cleared all the same)")
    parser.add_argument("--vbat", default=None, metavar="F",
                        help="a battery on VBAT: the backup registers (BKP) kept in F over power "
                             "cycles (without it they are cleared at power-on; a system reset "
                             "always keeps them)")
    parser.add_argument("--flash-cut-seed", type=int, default=0,
                        help="the seed of a cut's random point and partial operation")
    parser.add_argument("--stop-ms", type=float, default=None, metavar="MS",
                        help="End the run (exit code 0) once MS ms of guest time have passed "
                             "since power-on (over system resets): a fixed-length run for tests and CI")
    parser.add_argument("--fet-current", action="store_true",
                        help="The scenario's current flows only through the MOSFETs the firmware has on "
                             "(charge: PA11 or PE13, discharge: PA10 or PD0); otherwise the current "
                             "sense reads 0, as on a pack whose FETs opened")
    parser.add_argument("--board", default=None, metavar="NAME|FILE",
                        help="The board: a name in boards/ (%s) or a JSON file "
                             "(boards/board.schema.json): its current sense (--fg-scale), its factory "
                             "calibration (--cal-gain, --cal-offset, model string) and default capacity "
                             "(when --config sets none). "
                             "Without it: --fg-scale 1, --cal-gain 5000 (reads true on a /5000 build)"
                             % ", ".join(boards.names()))
    parser.add_argument("--board-limits", choices=("error", "warn", "off"), default="error",
                        help="With --board: CAN 0x351's CCL above the board's max_charge_current_a or the "
                             "configured charge request, or its DCL above the rated current or the configured "
                             "discharge request: error (log \"BOARD LIMIT\", end the run, exit code 4; the "
                             "default), warn (log only), off")
    parser.add_argument("--fg-scale", type=float, default=None, metavar="F",
                        help="Fuel gauge: raw current counts per 10 mA that flow (default 1.0, or "
                             "the --board's)")
    parser.add_argument("--cal-gain", type=int, default=None, metavar="N",
                        help="Calibration page (0x0803F000) current gain at +0x22 (default 5000: "
                             "unity for a /5000 build; or the --board's)")
    parser.add_argument("--cal-offset", type=int, default=None, metavar="N",
                        help="Calibration page current offset at +0x20 (default 0)")
    parser.add_argument("--cal-page", default="emu", metavar="emu|erased|FILE",
                        help="The calibration page 0x0803F000: emu (built here, --cal-gain/--cal-offset), "
                             "erased (the firmware's own defaults), or a raw page from FILE")
    parser.add_argument("--cfg-page", default="emu", metavar="emu|erased|FILE",
                        help="The config page 0x0803E000: emu (from --config), erased (the firmware's "
                             "own defaults), or a raw page from FILE")
    parser.add_argument("--chain", action="store_true",
                        help="CAN hub: PD3-PD6 on the pack chain's wires (the RJ45 pins 3, 4, 6 "
                             "between neighbours, the hub's pack_chain.py; gpio_chain.py)")
    args = parser.parse_args()

    level = logging.DEBUG if args.trace else (logging.INFO if args.verbose else logging.WARNING)
    logging.basicConfig(level=level, format="%(name)s: %(message)s")

    flash = {}
    if args.flash_file:
        flash["file"] = args.flash_file
    if args.flash_timing:
        flash["timing"] = args.flash_timing
    if args.flash_zero_overwrite == "off":
        flash["zero_ok"] = False
    if args.flash_log:
        flash["log"] = args.flash_log
    if args.flash_cut:
        parts = args.flash_cut.split(":")
        kind = next((p for p in parts[1:] if p in ("power", "reset")), "power")
        point = next((p for p in parts[1:] if p in ("start", "mid", "end", "rand")), "rand")
        flash["cut"] = (int(parts[0]), kind, point)
        flash["seed"] = args.flash_cut_seed
    SeplosEmulator.vbat_path = args.vbat
    SeplosEmulator.trace_boot = args.trace_boot
    SeplosEmulator.cpuid = CPUIDS.get(args.cpuid) if args.cpuid in CPUIDS else int(args.cpuid, 0)
    SeplosEmulator.start_csr = args.reset_csr
    SeplosEmulator.stop_ms = args.stop_ms
    SeplosEmulator.clone_timer_ug = args.clone_timer_ug
    SeplosEmulator.fet_gating = args.fet_current
    try:
        board = boards.load(args.board) if args.board else None
    except ValueError as e:
        parser.error(str(e))
    SeplosEmulator.board = board
    SeplosEmulator.board_limits = args.board_limits
    cal = board["calibration"] if board else {}
    SeplosEmulator.cal_gain = args.cal_gain if args.cal_gain is not None else cal.get("current_gain", 5000)
    SeplosEmulator.cal_offset = args.cal_offset if args.cal_offset is not None else cal.get("current_offset", 0)
    SeplosEmulator.cal_page = args.cal_page
    SeplosEmulator.cfg_page = args.cfg_page
    I2CFuelGauge.scale = (args.fg_scale if args.fg_scale is not None
                          else board["current_sense"]["counts_per_10ma"] if board else 1.0)
    emu = SeplosEmulator(args.firmware, trace=args.trace, verbose=args.verbose,
                         config_path=args.config, bootloader=args.seplos_bootloader,
                         marker=not args.no_marker, fw_profile=args.fw_profile, flash=flash)

    if args.uid is not None:
        uid = bytes.fromhex(args.uid)
        if len(uid) > 12:
            parser.error("--uid: at most 12 bytes (24 hex digits)")
        emu.uc.mem_write(0x1FFFF7E8, uid.ljust(12, b'\x00'))
    emu.can_hub_addr = args.can_hub
    if args.uart_bus and not args.can_hub:
        parser.error("--uart-bus needs --can-hub")
    emu.uart_bus = args.uart_bus
    if args.chain and not args.can_hub:
        parser.error("--chain needs --can-hub")
    emu.chain = args.chain
    if args.can_hub:
        from can_hub_client import BoardClock
        if args.can_seed is not None:
            emu.can_clock = BoardClock.from_seed(args.can_seed, args.can_skew_ppm, args.can_phase_ms,
                                                 args.can_phase_max_ms)
        else:
            emu.can_clock = BoardClock(args.can_skew_ppm or 0.0, round(1e6 * (args.can_phase_ms or 0)))
    emu.can_node = args.can_node or args.uid or os.path.splitext(os.path.basename(args.eeprom))[0]

    # Apply JSON config to battery model
    bat_cfg = emu.bms_config.get("battery", {})
    if "cell_voltages_mv" in bat_cfg:
        emu.battery.cell_voltages = bat_cfg["cell_voltages_mv"]
    if "cell_temps_01c" in bat_cfg:
        emu.battery.cell_temps = bat_cfg["cell_temps_01c"]
    if "mosfet_temp_01c" in bat_cfg:
        emu.battery.mosfet_temp = bat_cfg["mosfet_temp_01c"]
    if "ambient_temp_01c" in bat_cfg:
        emu.battery.ambient_temp = bat_cfg["ambient_temp_01c"]
    if "cells_in_series" in bat_cfg:
        emu.battery.cell_count = bat_cfg["cells_in_series"]
    if "pack_current_10ma" in bat_cfg:
        emu.battery.pack_current = bat_cfg["pack_current_10ma"]
    if "soc_permille" in bat_cfg:
        emu.battery.soc_permille = bat_cfg["soc_permille"]
    if "cycle_count" in bat_cfg:
        emu.battery.cycle_count = bat_cfg["cycle_count"]

    # Sync battery model cell count with flash config if not overridden
    # cells_in_series defaults to 16 in flash config
    flash_cells = bat_cfg.get("cells_in_series", emu.bms_config.get("battery", {}).get("cells_in_series", 16))
    if flash_cells > 0 and "cells_in_series" not in bat_cfg:
        emu.battery.cell_count = flash_cells
        # Extend cell voltages to match by repeating the pattern
        base = emu.battery.cell_voltages
        while len(emu.battery.cell_voltages) < flash_cells:
            emu.battery.cell_voltages.extend(base)
        emu.battery.cell_voltages = emu.battery.cell_voltages[:flash_cells]

    # CLI overrides take precedence
    if args.cell_voltage is not None:
        emu.battery.cell_voltages = [args.cell_voltage] * emu.battery.cell_count
    if args.current is not None:
        emu.battery.pack_current = args.current
    if args.soc is not None:
        emu.battery.soc_permille = args.soc
    if args.protocol is not None:
        emu.bms_config["can_protocol"] = args.protocol

    # The BLE module on USART3, with the Seplos app behind it (ble_module.py).
    if not args.no_ble:
        emu.ble_module = BleModule(emu.uc, emu.gpio, emu.pack_address, quirks=args.ble_quirks,
                                   state_path=args.ble_state or args.eeprom + ".ble.json",
                                   fresh=args.ble_fresh)

    # Set up EEPROM store
    emu.eeprom = EEPROMStore(args.eeprom)
    if args.eeprom_write_cycle is not None:
        emu.eeprom_write_cycle_ms = args.eeprom_write_cycle
    emu.eeprom_dead_ms = args.eeprom_dead_ms
    emu.uart5_lcd = args.uart5_lcd

    # Set up RTC store with initial eeprom_data_t
    emu.rtc_store = RTCStore()
    ee_cfg = emu.bms_config.get("eeprom", {})
    # Full capacity: 16S × 200Ah × 3.2V_nom = 10240 Wh
    # Scale capacity for faster SOC changes in emulation
    cap_scale = args.capacity_scale
    full_cap_wh = int(ee_cfg.get("full_capacity_wh", 10240) * cap_scale)
    full_cap_wh = max(1, full_cap_wh)  # must be > 0 for EEPROM validation
    remaining_wh = int(ee_cfg.get("remaining_capacity_wh",
                                   emu.battery.soc_permille * 10240 // 1000) * cap_scale)
    remaining_wh = min(remaining_wh, full_cap_wh)  # must be <= full_cap
    if cap_scale != 1.0:
        log.info(f"Capacity scale {cap_scale}x: full_cap={full_cap_wh}Wh (real: 10240Wh)")
    emu.rtc_store.init_eeprom_data(
        history_count=ee_cfg.get("history_count", 0),
        history_head=ee_cfg.get("history_head", 0),
        full_capacity_wh=full_cap_wh,
        remaining_wh=remaining_wh,
        cycle_count=ee_cfg.get("cycle_count", emu.battery.cycle_count))
    emu.capacity_scale = cap_scale
    if args.rtc_time:
        import datetime
        t = datetime.datetime.strptime(args.rtc_time, "%Y-%m-%d %H:%M:%S")
        bcd = lambda v: (v // 10) << 4 | v % 10
        emu.rtc_store.regs[0:7] = bytes(bcd(v) for v in (
            t.second, t.minute, t.hour, t.isoweekday() % 7, t.day, t.month, t.year % 100))
        log.info(f"RTC time: {t}")
    if emu.restore_dir and os.path.exists(os.path.join(emu.restore_dir, "rtc.bin")):
        # After a system reset: the RTC chip as it was (time, SRAM)
        emu.rtc_store.regs[:] = open(os.path.join(emu.restore_dir, "rtc.bin"), "rb").read()
        log.info("System reset: RTC chip restored")

    # Load custom scenarios
    if args.scenario_file:
        emu.scenario_runner.load_file(args.scenario_file)

    # List scenarios
    if args.list_scenarios:
        print("Available scenarios:")
        for name, desc in emu.scenario_runner.list():
            print(f"  {name:24s} {desc}")
        return

    # Start scenario (begins at 3 s guest time)
    if args.scenario:
        emu.scenario_runner.start(args.scenario, 3000)

    # Start recording
    if args.record:
        emu.recorder.start(
            firmware_name=args.firmware,
            scenario_name=args.scenario or "idle",
            protocol=args.protocol or "default")

    # Handle SIGTERM/SIGINT gracefully — set a flag and stop emulation.
    # Cannot raise KeyboardInterrupt from signal handler because it may
    # fire inside a Unicorn ctypes callback where exceptions are ignored.
    import signal
    emu._quit = False
    def _signal_exit(sig, frame):
        emu._quit = True
        if hasattr(emu, 'uc'):
            try:
                emu.uc.emu_stop()
            except Exception:
                pass
    signal.signal(signal.SIGTERM, _signal_exit)
    signal.signal(signal.SIGINT, _signal_exit)

    # Start GDB stub if requested
    if args.gdb:
        emu.gdb = GDBStub(emu.uc, port=args.gdb)
        emu.gdb.start()

    # TUI mode: run emulator in background thread, TUI on main thread
    if args.tui:
        from tui import TUIDisplay, BMS_TUI
        import threading
        tui_display = TUIDisplay()
        emu.display = tui_display
        app = BMS_TUI(tui_display)
        emu_thread = threading.Thread(target=emu.run, daemon=True)
        emu_thread.start()
        app.run()
        emu.eeprom.save()
    else:
        emu.run()
        emu.eeprom.save()

    if emu.gdb:
        emu.gdb.stop()
    if emu.board_violation and emu.board_limits == "error":
        sys.exit(4)


if __name__ == "__main__":
    main()
