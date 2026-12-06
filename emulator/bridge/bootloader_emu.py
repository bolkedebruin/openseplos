"""Emulated Seplos bootloader, BMS side of the UpdateBMS "Online Upgrade".

We do not have the real bootloader (flash 0x08000000-0x08007FFF); this
implements the protocol UpdateBMS.exe speaks (decompiled
BootLoader/MainWindow.xaml.cs, BootDataFrame.cs) so a firmware update can be
run end to end against the emulator.

Sequence (PC side):
  1. Modbus FC10 0x1519 = 0x55AA (`00 10 15 19 00 01 02 55 AA 52 27`); the
     *application* firmware echoes it and resets into the bootloader. The
     bridge forwards this one to the firmware and switches to this class
     once the echo went back.
  2. ASCII "~26004645..." restart frame (fallback for old firmware); ignored.
  3. [WFM / WFS]  pick master / slave pack (only with "device affirm")
  4. RFL          packet size -> reply data = u16 BE (real bootloader: 2048)
  5. WFE          enable / erase flash
  6. WFD x N      data packets: ADR = (address & 0xFFFFF) >> 4, LEN = bytes
  7. WFG          start the new firmware (we program the marker page
                  0x0803D000 here: the real bootloader must do something
                  equivalent, since the application erases it to get back)

Frames both ways:
  "::::" CID1 CID2 CID3 LEN(u16 BE) ADR(u16 BE) DATA CHK(u16 BE) "\\r\\r\\r\\r"
  CHK = two's complement of the byte sum of CID1..DATA.
Replies repeat CID1/CID2 with CID3 'B' (ok) or 'N' + one error byte
(1 CRC, 2 read/write check, 3 length, 4 command, 5 format, 6 data invalid).

Not in UpdateBMS (our own, for checking): RFD reads flash back, request
DATA = u16 BE length, reply 'D' with the bytes at 0x08000000 + ADR*16.
"""

import logging

log = logging.getLogger("bridge")

FLASH_BASE = 0x08000000
FLASH_SIZE = 0x40000          # 256 KiB, STM32F105VC
APP_START = 0x08008000        # after the 32 KiB bootloader
APP_END = 0x0803E000          # config pages 0x0803E000/0x0803F000 stay
MARKER = 0x0803D000           # "application valid" page (erased by app 0x1519)
MARKER_VALUE = b"\xA5\x5A\xA5\x5A"  # real content unknown: any programmed value
PACKET = 2048  # the real bootloader answers RFL with 2048 (2026-11-24)
SOI, EOI = b"::::", b"\r\r\r\r"


def checksum(body: bytes) -> int:
    return (-sum(body)) & 0xFFFF


def build(cid1, cid2, cid3, data=b"", adr=0) -> bytes:
    body = bytes([ord(cid1), ord(cid2), ord(cid3)]) + len(data).to_bytes(2, "big") \
        + adr.to_bytes(2, "big") + data
    return SOI + body + checksum(body).to_bytes(2, "big") + EOI


def parse_hex(path):
    """Intel HEX (.hex / .ehex) -> {address: byte}."""
    mem, base = {}, 0
    for line in open(path, encoding="ascii", errors="replace"):
        line = line.strip()
        if not line.startswith(":"):
            continue
        b = bytes.fromhex(line[1:])
        n, addr, typ, data = b[0], int.from_bytes(b[1:3], "big"), b[3], b[4:4 + b[0]]
        if typ == 0:
            for i, x in enumerate(data):
                mem[base + addr + i] = x
        elif typ == 4:
            base = int.from_bytes(data, "big") << 16
        elif typ == 2:
            base = int.from_bytes(data, "big") << 4
    return mem


def write_hex(path, image: bytearray, start=APP_START, end=APP_END):
    """Write the used part of the app region as Intel HEX (trailing 0xFF cut)."""
    last = end
    while last > start and image[last - 1 - FLASH_BASE] == 0xFF:
        last -= 1
    out, upper = [], None

    def rec(n, addr, typ, data):
        b = bytes([n]) + addr.to_bytes(2, "big") + bytes([typ]) + data
        return ":" + (b + bytes([(-sum(b)) & 0xFF])).hex().upper()

    for a in range(start, last, 16):
        chunk = bytes(image[a - FLASH_BASE:min(a + 16, last) - FLASH_BASE])
        if chunk == b"\xFF" * len(chunk):
            continue  # erased: no record needed
        if a >> 16 != upper:
            upper = a >> 16
            out.append(rec(2, 0, 4, upper.to_bytes(2, "big")))
        out.append(rec(len(chunk), a & 0xFFFF, 0, chunk))
    out.append(":00000001FF")
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")
    return sum(1 for a in range(start, last) if image[a - FLASH_BASE] != 0xFF)


class Bootloader:
    def __init__(self, seed_hex=None):
        self.image = bytearray(b"\xFF" * FLASH_SIZE)
        if seed_hex:
            for a, x in parse_hex(seed_hex).items():
                if FLASH_BASE <= a < FLASH_BASE + FLASH_SIZE:
                    self.image[a - FLASH_BASE] = x
        self.erased = False
        self.packets = 0
        self.bytes = 0
        self.done = False
        self.written = []  # (address, length)

    def feed(self, frame: bytes):
        """One complete frame from the PC -> reply bytes (or None)."""
        if frame.startswith(b"~"):
            log.info("BOOT  ignoring ASCII frame %s", frame[:20])
            return None
        if not (frame.startswith(SOI) and frame.endswith(EOI)) or len(frame) < 17:
            log.warning("BOOT  bad frame %s", frame.hex())
            return None
        c1, c2, c3 = chr(frame[4]), chr(frame[5]), chr(frame[6])
        n = int.from_bytes(frame[7:9], "big")
        adr = int.from_bytes(frame[9:11], "big")
        data = frame[11:11 + n]
        chk = int.from_bytes(frame[11 + n:13 + n], "big")
        if len(data) != n or 17 + n != len(frame):
            return build(c1, c2, "N", b"\x03")
        if chk != checksum(frame[4:11 + n]):
            return build(c1, c2, "N", b"\x01")
        cmd = c1 + c2 + c3
        if cmd == "RFL":
            log.info("BOOT  RFL -> packet size %d", PACKET)
            return build("R", "F", "B", PACKET.to_bytes(2, "big"))
        if cmd == "REL":
            return build("R", "E", "B", PACKET.to_bytes(2, "big"))
        if cmd in ("WFM", "WFS"):
            log.info("BOOT  %s (%s pack)", cmd, "master" if c3 == "M" else "slave")
            return build("W", "F", "B")
        if cmd == "WFE":
            self.image[APP_START - FLASH_BASE:APP_END - FLASH_BASE] = b"\xFF" * (APP_END - APP_START)
            self.erased = True
            log.info("BOOT  WFE: erased 0x%08X-0x%08X", APP_START, APP_END)
            return build("W", "F", "B")
        if cmd == "WFD":
            addr = FLASH_BASE + adr * 16
            if not self.erased or addr < APP_START or addr + n > APP_END:
                log.warning("BOOT  WFD 0x%08X+%d refused", addr, n)
                return build("W", "F", "N", b"\x06")
            self.image[addr - FLASH_BASE:addr - FLASH_BASE + n] = data
            self.packets += 1
            self.bytes += n
            self.written.append((addr, n))
            if self.packets % 20 == 1:
                log.info("BOOT  WFD #%d 0x%08X %d B", self.packets, addr, n)
            return build("W", "F", "B")
        if cmd == "WED":
            log.info("BOOT  WED %d B (EEPROM, ignored)", n)
            return build("W", "E", "B")
        if cmd == "WFG":
            self.image[MARKER - FLASH_BASE:MARKER - FLASH_BASE + 4] = MARKER_VALUE
            self.done = True
            log.info("BOOT  WFG: %d packets, %d bytes written", self.packets, self.bytes)
            return build("W", "F", "B")
        if cmd == "RFD":  # our read-back, not in UpdateBMS
            length = int.from_bytes(data[:2], "big") if n >= 2 else 0
            addr = FLASH_BASE + adr * 16
            chunk = bytes(self.image[addr - FLASH_BASE:addr - FLASH_BASE + length])
            return build("R", "F", "D", chunk, adr)
        log.warning("BOOT  unknown command %s", cmd)
        return build(c1, c2, "N", b"\x04")
