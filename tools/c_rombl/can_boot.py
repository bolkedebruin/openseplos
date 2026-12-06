#!/usr/bin/env python3
"""STM32 ROM bootloader over CAN (ST AN3154), read-only, for the BMS's
inverter CAN port (CAN2 remapped PB5/PB6, 125 kbit/s, 11-bit IDs).

    # 1. into the ROM bootloader (patched C V1.5D, see patch.py), over RS485-1:
    python3 can_boot.py --enter /dev/ttyUSB0
    # 2. talk to it (python-can; unplug the GX first, it runs 500 kbit/s):
    python3 can_boot.py --interface socketcan --channel can0 --info
    python3 can_boot.py --interface socketcan --channel can0 --dump flash.bin
    python3 can_boot.py --interface socketcan --channel can0 --go 0x08000000

--enter PORT   send Modbus FC10 0x1519 = 0xA55A (19200 8N1, address 0, as
               UpdateBMS sends 0x1519 = 0x55AA) and check the echo. The
               BMS then stops protecting: FETs off until it leaves the ROM.
--info         sync, Get, Get Version/RDP, Get ID, option bytes, the ROM's
               reset vector (AN2606 Table 32: bootloader version).
--dump FILE    whole flash 0x08000000-0x0803FFFF (256 KB, Seplos bootloader,
               application, marker and config pages) plus FILE.opt (option
               bytes) and FILE.sysmem (the ROM itself, 18 KB).
--go ADDR      leave the ROM: jump to ADDR (0x08000000 = through the Seplos
               bootloader into C, as after a reset).
--selftest     run --info/--dump against a simulated device on python-can's
               virtual bus.

Only Get (0x00), Get Version (0x01), Get ID (0x02), Read Memory (0x11) and
Go (0x21) exist here. Write, Erase, Write/Readout Protect and Unprotect are
deliberately not implemented: Readout Unprotect (0x92) mass-erases the whole
flash, Seplos bootloader and config included. If read-out protection is on,
Read Memory is NACKed and that is the end of it.

AN3154 leaves a few details open; this client does what its message lists
show and checks the result: the host starts with a frame on ID 0x79 (the
sync byte "is in the RX identifier") and waits for a 0x79; Read Memory sends
N-1 (N <= 256 bytes come back in frames of up to 8 on ID 0x11, then an ACK).
The first --dump read is checked against the known V1.5D vector table at
0x08008000, so a wrong byte count shows up at once.
"""
import struct
import sys
import time

ACK, NACK = 0x79, 0x1F
PID_F105 = 0x418  # connectivity line
ROM_VERSIONS = {0x1FFFE945: "V2.0", 0x1FFFE9A1: "V2.1", 0x1FFFE9C1: "V2.2"}
V15D_VECTORS = bytes.fromhex("b84b002051810008")  # 0x08008000: SP, reset


def arg(name, default=None):
    a = sys.argv
    return a[a.index(name) + 1] if name in a and a.index(name) + 1 < len(a) else default


class Boot:
    def __init__(self, bus, timeout=1.0):
        self.bus, self.timeout = bus, timeout

    def send(self, cid, data=b""):
        import can
        self.bus.send(can.Message(arbitration_id=cid, data=data, is_extended_id=False))

    def recv(self, timeout=None):
        m = self.bus.recv(self.timeout if timeout is None else timeout)
        if m is None:
            raise TimeoutError("no answer")
        return m

    def ack(self, what):
        m = self.recv()
        if m.dlc < 1 or m.data[0] not in (ACK, NACK):
            raise RuntimeError(f"{what}: expected ACK/NACK, got id 0x{m.arbitration_id:X} {bytes(m.data).hex()}")
        if m.data[0] == NACK:
            raise PermissionError(f"{what}: NACK")

    def sync(self, tries=10):
        for _ in range(tries):
            self.send(0x79)
            try:
                m = self.recv(0.5)
            except TimeoutError:
                continue
            # ACK: synced now. NACK: synced by an earlier run, and 0x79 is
            # no command (AN3154 NACKs unknown ones).
            if m.dlc >= 1 and m.data[0] in (ACK, NACK):
                while True:  # drop anything still queued
                    try:
                        self.recv(0.1)
                    except TimeoutError:
                        return
        raise TimeoutError("no sync: is the BMS in the ROM bootloader, the GX unplugged, the bus terminated?")

    def get(self):
        self.send(0x00)
        self.ack("Get")
        n = self.recv().data[0]
        body = [self.recv().data[0] for _ in range(n + 1)]
        return body[0], body[1:]

    def get_version(self):
        self.send(0x01)
        self.ack("Get Version")
        ver = self.recv().data[0]
        opt = bytes(self.recv().data)
        self.ack("Get Version end")
        return ver, opt

    def get_id(self):
        self.send(0x02)
        self.ack("Get ID")
        pid = int.from_bytes(bytes(self.recv().data), "big")
        self.ack("Get ID end")
        return pid

    def read(self, addr, n):
        assert 1 <= n <= 256
        self.send(0x11, struct.pack(">IB", addr, n - 1))
        self.ack(f"Read 0x{addr:08X}")
        out = bytearray()
        while len(out) < n:
            m = self.recv()
            if m.arbitration_id != 0x11:
                raise RuntimeError(f"Read: frame on id 0x{m.arbitration_id:X}")
            out += bytes(m.data)
        if len(out) != n:
            raise RuntimeError(f"Read 0x{addr:08X}: {len(out)} bytes for {n}")
        self.ack(f"Read 0x{addr:08X} end")
        return bytes(out)

    def read_range(self, addr, size, progress=True):
        out = bytearray()
        t0 = time.time()
        while len(out) < size:
            k = min(256, size - len(out))
            out += self.read(addr + len(out), k)
            if progress and len(out) % 0x2000 == 0:
                print(f"  0x{addr + len(out):08X} ({len(out) * 100 // size} %, {time.time() - t0:.0f} s)", flush=True)
        return bytes(out)

    def go(self, addr):
        self.send(0x21, struct.pack(">I", addr))
        self.ack(f"Go 0x{addr:08X}")


def info(b):
    b.sync()
    ver, cmds = b.get()
    print(f"bootloader protocol 0x{ver:02X}, commands {' '.join(f'{c:02X}' for c in cmds)}")
    v, opt = b.get_version()
    print(f"Get Version: 0x{v:02X}, option bytes {opt.hex()}")
    pid = b.get_id()
    print(f"PID 0x{pid:03X}{' (STM32F105/107)' if pid == PID_F105 else ' -- NOT an STM32F105/107'}")
    try:
        ob = b.read(0x1FFFF800, 16)
        rdp = ob[0]
        print(f"option bytes {ob.hex()}: RDP 0x{rdp:02X} -> read-out protection {'OFF' if rdp == 0xA5 else 'ON'}")
    except PermissionError:
        print("option bytes: NACK -> read-out protection is ON; nothing can be read")
        return False
    rv = struct.unpack("<I", b.read(0x1FFFB004, 4))[0]
    print(f"ROM reset vector 0x{rv:08X}: {ROM_VERSIONS.get(rv, 'unknown')}")
    return True


def dump(b, path):
    if not info(b):
        sys.exit(1)
    head = b.read(0x08008000, 8)
    if head != V15D_VECTORS:
        sys.exit(f"0x08008000 reads {head.hex()}, expected the V1.5D vectors {V15D_VECTORS.hex()}: stop")
    print("0x08008000 matches the V1.5D vector table: reads are right")
    flash = b.read_range(0x08000000, 0x40000)
    open(path, "wb").write(flash)
    open(path + ".opt", "wb").write(b.read(0x1FFFF800, 16))
    open(path + ".sysmem", "wb").write(b.read_range(0x1FFFB000, 0x4800, progress=False))
    import hashlib
    print(f"{path}: 256 KB, SHA-256 {hashlib.sha256(flash).hexdigest()}")
    print(f"  Seplos bootloader 0x08000000-0x08007FFF: {'blank' if flash[:0x8000] == b'\xff' * 0x8000 else 'present'}")


def enter(port):
    import os
    import termios
    q = bytes([0, 0x10, 0x15, 0x19, 0, 1, 2, 0xA5, 0x5A])
    c = 0xFFFF
    for x in q:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    q += bytes([c & 0xFF, c >> 8])
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    t = termios.tcgetattr(fd)
    t[0] = t[1] = t[3] = 0
    t[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    t[4] = t[5] = termios.B19200
    t[6][termios.VMIN], t[6][termios.VTIME] = 0, 5
    termios.tcsetattr(fd, termios.TCSANOW, t)
    termios.tcflush(fd, termios.TCIOFLUSH)
    os.write(fd, q)
    r, t0 = b"", time.time()
    while time.time() - t0 < 1.0 and len(r) < 8:
        r += os.read(fd, 64)
    os.close(fd)
    want = bytes([0, 0x10, 0x15, 0x19, 0, 1, 0xD5, 0xD3])
    if r[:8] == want:
        print("echo OK: the BMS jumps into the ROM bootloader in about half a second (FETs off)")
    elif not r:
        sys.exit("no reply: not the patched firmware, or not a genuine STM32 ROM (the patch refuses then)")
    else:
        sys.exit(f"unexpected reply {r.hex()}")


def selftest():
    """--info and --dump against a simulated device on the virtual bus."""
    import threading
    import can
    flash = bytearray(b"\xff" * 0x40000)
    flash[0x8000:0x8008] = V15D_VECTORS
    flash[0x1234] = 0x42
    mem = {0x08000000: flash, 0x1FFFF800: bytearray(b"\xa5\x5a" + b"\xff" * 14),
           0x1FFFB000: bytearray(struct.pack("<II", 0x20001000, 0x1FFFE9C1) + b"\xfe\xe7" * 0x23FC)}
    dev = can.Bus(interface="virtual", channel="t", receive_own_messages=False)
    host = can.Bus(interface="virtual", channel="t", receive_own_messages=False)
    out = lambda i, d: dev.send(can.Message(arbitration_id=i, data=bytes(d), is_extended_id=False))
    stop = threading.Event()

    def rd(a, n):
        for base, m in mem.items():
            if base <= a and a + n <= base + len(m):
                return bytes(m[a - base:a - base + n])
        return None

    def device():
        synced = False
        while not stop.is_set():
            m = dev.recv(0.1)
            if m is None:
                continue
            i, d = m.arbitration_id, bytes(m.data)
            if not synced:
                synced = True
                out(0x79, [ACK])
                continue
            if i == 0x79:
                out(0x79, [NACK])
            elif i == 0x00:
                cmds = [0x00, 0x01, 0x02, 0x03, 0x11, 0x21, 0x31, 0x43, 0x63, 0x73, 0x82, 0x92]
                out(0, [ACK]); out(0, [len(cmds)]); out(0, [0x20])
                for c in cmds:
                    out(0, [c])
            elif i == 0x01:
                out(1, [ACK]); out(1, [0x20]); out(1, [0, 0]); out(1, [ACK])
            elif i == 0x02:
                out(2, [ACK]); out(2, [0x04, 0x18]); out(2, [ACK])
            elif i == 0x11:
                a, n = struct.unpack(">IB", d)
                data = rd(a, n + 1)
                if data is None:
                    out(0x11, [NACK]); continue
                out(0x11, [ACK])
                for k in range(0, len(data), 8):
                    out(0x11, data[k:k + 8])
                out(0x11, [ACK])
            elif i == 0x21:
                out(0x21, [ACK])

    th = threading.Thread(target=device, daemon=True)
    th.start()
    import tempfile, os
    b = Boot(host)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "flash.bin")
        dump(b, p)
        got = open(p, "rb").read()
        assert got == bytes(flash), "dump differs from the simulated flash"
        Boot(host).sync()  # a second run: the device NACKs the sync
        b.go(0x08000000)
    stop.set()
    th.join()
    dev.shutdown()
    host.shutdown()
    print("selftest OK")


def main():
    if "--selftest" in sys.argv:
        return selftest()
    if arg("--enter"):
        return enter(arg("--enter"))
    import can
    bus = can.Bus(interface=arg("--interface", "socketcan"), channel=arg("--channel", "can0"), bitrate=125000)
    b = Boot(bus)
    try:
        if "--info" in sys.argv:
            info(b)
        elif arg("--dump"):
            dump(b, arg("--dump"))
        elif arg("--go"):
            b.sync()
            b.go(int(arg("--go"), 0))
            print("Go: ACK, the BMS leaves the ROM bootloader")
        else:
            sys.exit(__doc__)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
