#!/usr/bin/env python3
"""PC side of the diagnostic C build (patch.py, diag.S): read the BMS's flash,
ROM, option bytes, RAM and registers over Modbus on RS485-1. stdlib only.

    peek.py --serial /dev/ttyUSB0 info              # chip, protection, watchdog, ...
    peek.py --serial /dev/ttyUSB0 dump OUT          # OUT.flash (256 KB), .sysmem, .ram, .regs.json
    peek.py --serial /dev/ttyUSB0 seed              # seed RAM + BKP, the BMS resets (~1 s off)
    peek.py --serial /dev/ttyUSB0 check             # after seed: what survived the Seplos bootloader
    peek.py --tcp 9900 info ...                     # emulator: listen for emu_bridge --bridge

Stop batlog first: it polls the same port. Everything here only reads,
except seed (RAM above C's own, BKP_DR1..42, then C's normal reset).
"""
import json
import os
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diag_regs as D  # noqa: E402

ADDR = 0  # as UpdateBMS


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c.to_bytes(2, "little")


def link_args(argv):
    """The link options the OpenSeplos tools share: --serial DEV | --tcp PORT,
    --baud N (serial only; OpenSeplos's UART4 setting 0xA008: 19200 or
    115200), --addr N (the Modbus address: 0 a single pack, 1-16 a pack in
    a bank). Sets ADDR; returns the link, or None without --serial/--tcp."""
    global ADDR
    if "--addr" in argv:
        ADDR = int(argv[argv.index("--addr") + 1], 0)
    baud = int(argv[argv.index("--baud") + 1]) if "--baud" in argv else 19200
    if "--serial" in argv:
        return Serial(argv[argv.index("--serial") + 1], baud)
    if "--tcp" in argv:
        return Tcp(int(argv[argv.index("--tcp") + 1]))
    return None


class Serial:
    def __init__(self, dev, baud=19200):
        import termios
        self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = {19200: termios.B19200, 115200: termios.B115200}[baud]
        a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.termios = termios

    def xfer(self, frame, want, timeout=1.0):
        import select
        self.termios.tcflush(self.fd, self.termios.TCIFLUSH)
        os.write(self.fd, frame)
        buf, t0 = b"", time.time()
        while time.time() - t0 < timeout and len(buf) < want:
            r, _, _ = select.select([self.fd], [], [], 0.02)
            if r:
                buf += os.read(self.fd, 512)
        return buf


class Tcp:
    def __init__(self, port):
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(1)
        self.s, _ = srv.accept()
        self.s.settimeout(0.05)

    def xfer(self, frame, want, timeout=3.0):
        try:
            while self.s.recv(4096):
                pass
        except socket.timeout:
            pass
        self.s.sendall(frame)
        buf, t0 = b"", time.time()
        while time.time() - t0 < timeout and len(buf) < want:
            try:
                d = self.s.recv(4096)
                if not d:
                    break
                buf += d
            except socket.timeout:
                pass
        return buf


class Bms:
    def __init__(self, link):
        self.link = link

    def cmd(self, value, tries=3):
        """FC10 0x1519 = value; True on the echo."""
        q = bytes([ADDR, 0x10, 0x15, 0x19, 0, 1, 2, value >> 8, value & 0xFF])
        for _ in range(tries):
            r = self.link.xfer(q + crc16(q), 8)
            if r[:6] == bytes([ADDR, 0x10, 0x15, 0x19, 0, 1]) and r[6:8] == crc16(r[:6]):
                return True
        return False

    def read(self, word, n, tries=4):
        q = bytes([ADDR, 4]) + struct.pack(">HH", 0x8000 + word, n)
        for _ in range(tries):
            r = self.link.xfer(q + crc16(q), 5 + 2 * n)
            if len(r) >= 5 and r[1] == 0x84:
                raise PermissionError(f"exception {r[2]} at word 0x{word:X}")
            if len(r) == 5 + 2 * n and r[1] == 4 and r[2] == 2 * n and crc16(r[:-2]) == r[-2:]:
                return r[3:-2]
        raise TimeoutError(f"no valid reply for word 0x{word:X} n={n}")

    def window(self, idx, size=None, progress=None):
        name, base, wsize = D.WINDOWS[idx]
        if not self.cmd(0xC000 + idx):
            raise RuntimeError(f"select window {name}: no echo (not the diagnostic build?)")
        size = size or wsize
        out, t0 = bytearray(), time.time()
        while len(out) < size:
            n = min(100, (size - len(out)) // 2)
            out += self.read(len(out) // 2, n)
            if progress and len(out) % 0x1000 == 0:
                print(f"  {name} 0x{base + len(out):08X} {len(out) * 100 // size} % ({time.time() - t0:.0f} s)", flush=True)
        return bytes(out)

    def regs(self):
        raw = self.window(len(D.WINDOWS) - 1)
        return {n: struct.unpack_from("<I", raw, 4 * i)[0] for i, (n, _) in enumerate(D.REGS)}


def describe(r, sysmem_head):
    p = lambda *a: print(*a)
    cpuid = r["SCB_CPUID"]
    p(f"CPUID 0x{cpuid:08X}: Cortex-M{(cpuid >> 4) & 0xF} r{(cpuid >> 20) & 0xF}p{cpuid & 0xF}"
      f" ({'STM32F105/107: r1p1' if cpuid == 0x411FC231 else 'NOT the STM32F1 r1p1 core -- clone?'})")
    p(f"DBGMCU_IDCODE 0x{r['DBGMCU_IDCODE']:08X} (0 is normal without a debugger on F1)")
    p(f"flash size {r['FLASH_SIZE_KB'] & 0xFFFF} KB, UID {r['UID0']:08X}-{r['UID1']:08X}-{r['UID2']:08X}")
    rv = struct.unpack_from("<I", sysmem_head, 4)[0]
    vers = {0x1FFFE945: "V2.0", 0x1FFFE9A1: "V2.1", 0x1FFFE9C1: "V2.2"}
    p(f"ROM reset vector 0x{rv:08X}: {vers.get(rv, 'unknown (not an ST F105 ROM?)')}")
    obr, wrpr = r["FLASH_OBR"], r["FLASH_WRPR"]
    p(f"FLASH_OBR 0x{obr:08X}: read-out protection {'ON' if obr & 2 else 'off'}, "
      f"watchdog {'SOFTWARE' if obr & 4 else 'HARDWARE (runs from reset!)'}, "
      f"nRST_STOP {obr >> 3 & 1}, nRST_STDBY {obr >> 4 & 1}, data {obr >> 10 & 0xFF:02X} {obr >> 18 & 0xFF:02X}")
    # Connectivity line: bit k < 31 protects 2 KB pages 2k, 2k+1; bit 31 pages 62-127.
    prot = [f"{2 * k}-{2 * k + 1}" if k < 31 else "62-127" for k in range(32) if not wrpr >> k & 1]
    p(f"FLASH_WRPR 0x{wrpr:08X}: write-protected 2 KB pages {', '.join(prot) or 'none'}")
    csr = r["RCC_CSR"]
    flags = [n for b, n in ((26, "pin"), (27, "POR/PDR"), (28, "software"), (29, "IWDG"), (30, "WWDG"), (31, "low-power")) if csr >> b & 1]
    p(f"RCC_CSR 0x{csr:08X}: reset flags since they were last cleared: {', '.join(flags) or 'none'}")
    pr = r["IWDG_PR"] & 7
    p(f"IWDG PR {pr} (/{4 << pr}), RLR {r['IWDG_RLR'] & 0xFFF}: timeout ~{(4 << pr) * ((r['IWDG_RLR'] & 0xFFF) + 1) / 40:.0f} ms at 40 kHz LSI")
    p(f"clocks: RCC_CR 0x{r['RCC_CR']:08X} CFGR 0x{r['RCC_CFGR']:08X} CFGR2 0x{r['RCC_CFGR2']:08X}, FLASH_ACR 0x{r['FLASH_ACR']:02X}")
    p(f"AFIO_MAPR 0x{r['AFIO_MAPR']:08X} (CAN2 remap {r['AFIO_MAPR'] >> 22 & 1}, SWJ {r['AFIO_MAPR'] >> 24 & 7})")
    p("CAN filter block: CAN1 FMR 0x%08X FA1R 0x%08X | CAN2's copy (0x40006A00) FMR 0x%08X FA1R 0x%08X"
      % (r["CAN1_FMR"], r["CAN1_FA1R"], r["CAN2_FMR"], r["CAN2_FA1R"]))
    p("CAN2 MCR 0x%08X MSR 0x%08X BTR 0x%08X ESR 0x%08X" % (r["CAN2_MCR"], r["CAN2_MSR"], r["CAN2_BTR"], r["CAN2_ESR"]))
    for u in ("USART1", "USART2", "USART3", "UART4", "UART5"):
        brr = r[f"{u}_BRR"] & 0xFFFF
        clk = 72e6 if u == "USART1" else 36e6
        p(f"{u}: CR1 0x{r[f'{u}_CR1']:04X} BRR 0x{brr:04X}" + (f" = {clk / brr:.0f} baud at {clk / 1e6:.0f} MHz" if brr else ""))
    for port in "ABCDE":
        p(f"GPIO{port}: CRL {r[f'GPIO{port}_CRL']:08X} CRH {r[f'GPIO{port}_CRH']:08X} "
          f"IDR {r[f'GPIO{port}_IDR'] & 0xFFFF:016b} ODR {r[f'GPIO{port}_ODR'] & 0xFFFF:016b}  (bit 15 left)")
    bkp = [r[f"BKP_DR{k}"] & 0xFFFF for k in range(1, 43)]
    p(f"BKP_DR1..42: {'all zero' if not any(bkp) else ' '.join(f'{v:04X}' for v in bkp)}")
    p(f"SCB VTOR 0x{r['SCB_VTOR']:08X} CFSR 0x{r['SCB_CFSR']:08X} HFSR 0x{r['SCB_HFSR']:08X}")


def main():
    a = sys.argv[1:]
    if len(a) < 3 or a[0] not in ("--serial", "--tcp"):
        sys.exit(__doc__)
    link = Serial(a[1]) if a[0] == "--serial" else Tcp(int(a[1]))
    cmd = a[2:]
    b = Bms(link)
    if cmd[0] == "info":
        r = b.regs()
        describe(r, b.window(4, 16))
    elif cmd[0] == "dump":
        out = cmd[1]
        r = b.regs()
        json.dump({k: f"0x{v:08X}" for k, v in r.items()}, open(out + ".regs.json", "w"), indent=1)
        sysmem = b.window(4, progress=True)
        open(out + ".sysmem", "wb").write(sysmem)
        describe(r, sysmem)
        flash = b"".join(b.window(i, progress=True) for i in range(4))
        open(out + ".flash", "wb").write(flash)
        open(out + ".ram", "wb").write(b.window(5, progress=True))
        import hashlib
        print(f"{out}.flash: SHA-256 {hashlib.sha256(flash).hexdigest()}; Seplos bootloader SP 0x{struct.unpack_from('<I', flash, 0)[0]:08X},"
              f" reset 0x{struct.unpack_from('<I', flash, 4)[0]:08X}")
    elif cmd[0] == "seed":
        if not b.cmd(0xA55B):
            sys.exit("no echo: not the diagnostic build?")
        print("seeded; the BMS resets in about half a second (as after a Modbus reset)")
    elif cmd[0] == "check":
        ram = b.window(5, progress=True)
        r = b.regs()
        kept, lost = [], []
        for addr in range(D.SEED_LO, D.SEED_HI, D.SEED_STEP):
            want = D.SEED_TAG | (addr >> 8) & 0xFFFF
            (kept if struct.unpack_from("<I", ram, addr - 0x20000000)[0] == want else lost).append(addr)
        runs = []
        for x in lost:
            if runs and x == runs[-1][1] + D.SEED_STEP:
                runs[-1][1] = x
            else:
                runs.append([x, x])
        print(f"RAM 0x{D.SEED_LO:08X}-0x{D.SEED_HI:08X}: {len(kept)} of {len(kept) + len(lost)} seeded words survived")
        for lo, hi in runs:
            print(f"  overwritten: 0x{lo:08X}..0x{hi + 3:08X}")
        bkp = [r[f"BKP_DR{k}"] & 0xFFFF for k in range(1, 43)]
        ok = sum(1 for k, v in enumerate(bkp, 1) if v == D.BKP_TAG | k)
        print(f"BKP_DR1..42: {ok} of 42 kept" + ("" if ok == 42 else f" ({' '.join(f'{v:04X}' for v in bkp)})"))
        mb = ram[0xFFE0:0x10000]
        print(f"mailbox 0x2000FFE0: {mb[:16].hex()} | 0x2000FFF0: {mb[16:].hex()} ({mb[16:21]!r})")
        csr = r["RCC_CSR"]
        print(f"RCC_CSR 0x{csr:08X}")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
